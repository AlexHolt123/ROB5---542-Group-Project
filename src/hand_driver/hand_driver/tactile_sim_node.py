# =============================================================================
# ORIGIN: NEW - written for ROB5. Nothing from the old project.
#   Topic names, message types and QoS match our own
#   TH_sensor_input/Tactile_Processing_Node.py so the real controller nodes
#   cannot tell the difference.
# =============================================================================
"""Fake tactile sensors for testing without the hand and the Pico.

Replaces pico_serial_node + tactile_processing_node in simulation. It reads the
finger positions from hand_driver_node and pretends there is a soft object
between the fingers:

    force = stiffness * (position - contact_position)   when position > contact_position

Slip is simulated when the average force of the fingers in contact is lower
than required_force (the object is too heavy for the grip). Publishing to
/sim/slip_event makes the object slip for a short moment, like someone pulling
on the cable.

Publishes (same topics and types as tactile_processing_node):
    /tactile/force           Float32MultiArray[5]  [N]
    /tactile/slip_magnitude  Float32MultiArray[5]
"""

import random
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float32MultiArray

from hand_driver.hand_driver_node import TACTILE_DIGITS


class TactileSimNode(Node):

    def __init__(self):
        super().__init__("tactile_sim_node")

        # Position (0..1) where each finger touches the object.
        # Order: Thumb, Index, Middle, Ring, Pinky.
        self.contact_position = list(self.declare_parameter(
            "contact_position", [0.45, 0.50, 0.55, 0.55, 0.60]).value)
        self.stiffness = self.declare_parameter("stiffness", 40.0).value  # N per unit
        self.required_force = self.declare_parameter("required_force", 1.5).value  # N
        self.force_noise = self.declare_parameter("force_noise", 0.03).value  # N
        self.slip_level = self.declare_parameter("slip_level", 60.0).value
        self.slip_baseline = self.declare_parameter("slip_baseline", 3.0).value
        self.slip_event_duration = self.declare_parameter("slip_event_duration", 0.4).value
        rate = self.declare_parameter("rate_hz", 200.0).value

        self.positions = {d: 0.0 for d in TACTILE_DIGITS}
        self.slip_event_until = 0.0

        self.create_subscription(JointState, "/hand/joint_states", self._on_joints, 10)
        self.create_subscription(Empty, "/sim/slip_event", self._on_slip_event, 10)
        self.force_pub = self.create_publisher(
            Float32MultiArray, "/tactile/force", qos_profile_sensor_data)
        self.slip_pub = self.create_publisher(
            Float32MultiArray, "/tactile/slip_magnitude", qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self._publish)

        self.get_logger().info("Simulated tactile sensors started.")

    def _on_joints(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in self.positions:
                self.positions[name] = position

    def _on_slip_event(self, _msg):
        self.slip_event_until = time.monotonic() + self.slip_event_duration
        self.get_logger().info("Simulated slip event")

    def _publish(self):
        forces = []
        for i, digit in enumerate(TACTILE_DIGITS):
            depth = self.positions[digit] - self.contact_position[i]
            force = self.stiffness * depth if depth > 0.0 else 0.0
            force += random.gauss(0.0, self.force_noise)
            forces.append(max(0.0, force))

        in_contact = [f for f in forces if f > 0.4]
        weak_grip = bool(in_contact) and (
            sum(in_contact) / len(in_contact) < self.required_force)
        event = time.monotonic() < self.slip_event_until
        slipping = bool(in_contact) and (weak_grip or event)

        slips = []
        for force in forces:
            level = self.slip_level if (slipping and force > 0.4) else self.slip_baseline
            slips.append(max(0.0, level + random.gauss(0.0, 2.0)))

        self.force_pub.publish(Float32MultiArray(data=[float(f) for f in forces]))
        self.slip_pub.publish(Float32MultiArray(data=[float(s) for s in slips]))


def main(args=None):
    rclpy.init(args=args)
    node = TactileSimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
