# =============================================================================
# ORIGIN: NEW. Nothing from the old project.
#   The old UI called the motors directly. With ROS 2 the UI only talks to the
#   rest of the system through topics, and this file is that connection.
# =============================================================================
"""ROS 2 side of the UI.

Runs an rclpy node in a background thread so the Qt window never freezes.
The Qt side reads the latest values (and short histories for the plots)
through RosBridge.snapshot(), and sends commands with the publish_* methods.

Topics used (see hand_driver/README.md and TH_tactile_control):
    subscribes  /tactile/force, /tactile/slip_magnitude, /tactile/target_force,
                /tactile/slip_detected, /tactile/actuator_command,
                /tactile/force_error, /tactile/slip_baseline,
                /hand/joint_states, /hand/finger_state,
                /hand/driver_status
    publishes   /hand/grasp_command, /hand/preshape, /tactile/grasp_mode,
                /sim/slip_event
"""

import threading
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)

from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, Float32MultiArray, Int32, Int32MultiArray, String

from hand_driver.hand_layout import DIGITS, GRASP_MODES


# Topics that carry one value per finger, and the key they are stored under.
FINGER_TOPICS = {
    "/tactile/force": ("force", Float32MultiArray, qos_profile_sensor_data),
    "/tactile/slip_magnitude": ("slip", Float32MultiArray, qos_profile_sensor_data),
    "/tactile/target_force": ("target", Float32MultiArray, 10),
    "/tactile/slip_detected": ("slip_detected", Int32MultiArray, 10),
    "/tactile/actuator_command": ("command", Float32MultiArray, 10),
    "/tactile/force_error": ("error", Float32MultiArray, 10),
    "/hand/finger_state": ("state", Int32MultiArray, 10),
    # ROB5: loaded slip baseline from grasp_control_node (0 outside a grasp),
    # drawn as a dashed line in the slip plot.
    "/tactile/slip_baseline": ("slip_baseline", Float32MultiArray, 10),
}

# Keys that also keep a time history for the plots.
PLOTTED = ("force", "target", "slip", "slip_baseline", "command")  # ROB5: + slip_baseline


class RosBridge(Node):
    """ROS node owned by the UI. All public methods are safe to call from Qt."""

    def __init__(self, history_seconds=10.0):
        super().__init__("hand_ui_node")
        self.history_seconds = history_seconds
        self._lock = threading.Lock()
        self._start = time.monotonic()

        self._latest = {key: [0.0] * 5 for key, _, _ in FINGER_TOPICS.values()}
        self._latest["state"] = [0] * 5
        self._last_seen = {key: 0.0 for key in self._latest}
        self._history = {key: deque() for key in PLOTTED}
        self._joints = [0.0] * len(DIGITS)
        self._joints_seen = 0.0
        self._status = "Waiting for hand_driver_node..."
        self._grasp_mode = 1
        self._ur = {}
        for topic, key, typ in [("/ur/tcp_pose", "tcp", Float64MultiArray),
                                ("/ur/joint_positions", "joints", Float64MultiArray),
                                ("/ur/status", "status", String),
                                ("/ur/command_result", "result", String)]:
            self.create_subscription(typ, topic, lambda msg, k=key: self._on_ur(k, msg), 10)
        self._ur_ip = self.create_publisher(String, "/ur/robot_ip", 10)
        self._ur_disconnect = self.create_publisher(Empty, "/ur/disconnect", 10)
        self._ur_resume = self.create_publisher(Empty, "/ur/resume_control", 10)
        self._ur_stop = self.create_publisher(Empty, "/ur/stop", 10)
        self._ur_l = self.create_publisher(Float64MultiArray, "/ur/moveL_command", 10)
        self._ur_j = self.create_publisher(Float64MultiArray, "/ur/moveJ_command", 10)

        for topic, (key, msg_type, qos) in FINGER_TOPICS.items():
            self.create_subscription(
                msg_type, topic, lambda msg, k=key: self._on_array(k, msg), qos)
        self.create_subscription(JointState, "/hand/joint_states", self._on_joints, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/hand/driver_status", self._on_status, latched)

        self._command_pub = self.create_publisher(String, "/hand/grasp_command", 10)
        self._preshape_pub = self.create_publisher(Float32MultiArray, "/hand/preshape", 10)
        self._mode_pub = self.create_publisher(Int32, "/tactile/grasp_mode", 10)
        self._slip_pub = self.create_publisher(Empty, "/sim/slip_event", 10)

        # grasp_control_node and hand_driver_node only hear the grasp mode when
        # it is published. Repeating it every second means a node that starts
        # after the UI still gets the right mode (both ignore repeats).
        self.create_timer(1.0, self._republish_mode)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._thread = threading.Thread(target=self._spin, daemon=True)

    # Thread --------------------------------------------------------------

    def start(self):
        self._thread.start()

    def _spin(self):
        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass

    def stop(self):
        self._executor.shutdown()
        self._thread.join()
        self.destroy_node()

    # Callbacks (ROS thread) ----------------------------------------------

    def _on_ur(self, key, msg):
        with self._lock:
            self._ur[key] = (msg.data if isinstance(msg.data, str) else list(msg.data), self._now())

    def publish_ur_ip(self, ip):
        with self._lock:
            self._ur.clear()
        self._ur_ip.publish(String(data=ip))

    def publish_ur_disconnect(self):
        with self._lock:
            self._ur.clear()
        self._ur_disconnect.publish(Empty())

    def publish_ur_resume(self):
        self._ur_resume.publish(Empty())

    def publish_ur_stop(self):
        self._ur_stop.publish(Empty())

    def publish_ur_move(self, kind, values, speed, acceleration):
        pub = self._ur_l if kind == "Cartesian" else self._ur_j
        pub.publish(Float64MultiArray(data=[*values, speed, acceleration]))

    def _now(self):
        return time.monotonic() - self._start

    def _on_array(self, key, msg):
        if len(msg.data) != 5:
            return
        values = list(msg.data)
        now = self._now()
        with self._lock:
            self._latest[key] = values
            self._last_seen[key] = now
            if key in self._history:
                history = self._history[key]
                history.append((now, values))
                while history and history[0][0] < now - self.history_seconds:
                    history.popleft()

    def _on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        with self._lock:
            self._joints = [float(positions.get(d, 0.0)) for d in DIGITS]
            self._joints_seen = self._now()

    def _on_status(self, msg):
        with self._lock:
            self._status = msg.data

    def _republish_mode(self):
        self._mode_pub.publish(Int32(data=self._grasp_mode))

    # Public API (Qt thread) ----------------------------------------------

    def snapshot(self):
        """Copy of everything the UI shows, taken under the lock."""
        with self._lock:
            now = self._now()
            return {
                "now": now,
                "ur": {k: (v, now-t) for k, (v,t) in self._ur.items()},
                "latest": {k: list(v) for k, v in self._latest.items()},
                "age": {k: now - t if t else None for k, t in self._last_seen.items()},
                "history": {k: list(v) for k, v in self._history.items()},
                "joints": list(self._joints),
                "joints_age": now - self._joints_seen if self._joints_seen else None,
                "status": self._status,
                "grasp_mode": self._grasp_mode,
            }

    def publish_grasp_command(self, command):
        """'close', 'open', 'estop' or 'enable' (see hand_driver_node)."""
        self._command_pub.publish(String(data=command))

    def publish_preshape(self, positions):
        """positions: {digit_name: 0..1}. Missing digits keep their last value."""
        with self._lock:
            current = dict(zip(DIGITS, self._joints))
        current.update({k: float(v) for k, v in positions.items() if k in DIGITS})
        values = [max(0.0, min(1.0, current[d])) for d in DIGITS]
        self._preshape_pub.publish(Float32MultiArray(data=values))

    def publish_grasp_mode(self, mode):
        if mode in GRASP_MODES:
            self._grasp_mode = mode
            self._mode_pub.publish(Int32(data=mode))

    def publish_slip_event(self):
        """Only does something when tactile_sim_node is running."""
        self._slip_pub.publish(Empty())
