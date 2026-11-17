# =============================================================================
# ORIGIN: NEW
#   Blocks based on the old project (andersbloch09/RoboticHand) are
#   wrapped in ">>> FROM OLD PROJECT" / "<<< END FROM OLD PROJECT" comments.
#   Motor names and grasp modes are imported from hand_layout.py.
#   Everything else in this file is new.
# =============================================================================
"""ROS 2 node that owns the 7 Dynamixel motors of the hand.

This is the "Actuator Interface" (Step 9B) from the TH_tactile_control README.

Inputs
    /tactile/actuator_command  Float32MultiArray[5]  from force_controller_node
    /tactile/target_force      Float32MultiArray[5]  from grasp_control_node
                               (> 0 means the finger has contact)
    /tactile/grasp_mode        Int32                 which fingers take part
    /hand/grasp_command        String                "close" | "open" |
                                                     "estop" | "enable"
    /hand/preshape             Float32MultiArray[7]  start positions 0..1

Outputs
    /hand/joint_states         sensor_msgs/JointState  7 motors, positions 0..1
    /hand/finger_state         Int32MultiArray[5]      see tactile_digit.py
    /hand/driver_status        String                  human readable status

Finger order in all [5] arrays: Thumb, Index, Middle, Ring, Pinky
(same as TH_tactile_control).
Motor order in all [7] arrays: see DIGITS in hand_layout.py.
"""

import json
import os
import time
import types

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, Int32, Int32MultiArray, String

from hand_driver.hand_layout import DIGITS, FINGER_NAMES, GRASP_MODES, TACTILE_DIGITS
from hand_driver.motors import SimMotor, set_goal_current
from hand_driver.tactile_digit import (
    DigitSettings, TactileDigit, APPROACH, FORCE,
)


# Motor names, finger order and grasp modes are shared with tactile_sim_node
# and hand_ui, so they live in hand_layout.py.

# >>> FROM OLD PROJECT: motor_config.py, MotorConfig.DEFAULT_CONFIG
# Same IDs; keys renamed from "finger_0_flexion" to "finger_0" etc.
DEFAULT_MOTOR_IDS = {
    "finger_0": 4,
    "finger_1": 0,
    "finger_2": 5,
    "finger_3": 2,
    "thumb_flexion": 1,
    "thumb_abduction": 6,
    "index_abduction": 3,
}
# <<< END FROM OLD PROJECT


class HandDriverNode(Node):

    def __init__(self):
        super().__init__("hand_driver_node")

        # Parameters ------------------------------------------------------
        self.sim = self.declare_parameter("sim", False).value
        self.port = self.declare_parameter("port", "/dev/ttyUSB0").value
        # 9600 is what the old Controller used. It is slow (see README).
        self.baud = self.declare_parameter("baud", 9600).value
        self.rate_hz = self.declare_parameter("rate_hz", 20.0).value
        self.read_effort = self.declare_parameter("read_effort", False).value
        # Max motor speed/acceleration for big jumps (open, calibration, preview).
        # 0 = no limit. Grasping is gradual anyway (approach_speed/force_speed).
        self.profile_velocity = int(self.declare_parameter("profile_velocity", 0).value)
        self.profile_acceleration = int(self.declare_parameter("profile_acceleration", 0).value)
        # Calibration: how hard and how long each digit may close (see calibration.py).
        self.calibration_torque_nm = float(self.declare_parameter("calibration_torque_nm", 0.28).value)
        self.calibration_timeout = float(self.declare_parameter("calibration_timeout", 6.0).value)
        cal_default = os.path.expanduser("~/.ros/hand_calibration.json")
        self.calibration_file = os.path.expanduser(
            self.declare_parameter("calibration_file", cal_default).value)

        self.motor_ids = {
            d: self.declare_parameter(f"motor_ids.{d}", i).value
            for d, i in DEFAULT_MOTOR_IDS.items()
        }

        defaults = DigitSettings()
        self.settings = DigitSettings(**{
            field: float(self.declare_parameter(field, getattr(defaults, field)).value)
            for field in defaults.__dataclass_fields__
        })
        self.grasp_mode = int(self.declare_parameter("grasp_mode", 1).value)
        self.keyframe_alignment_gain = max(
            0.0,
            float(self.declare_parameter("keyframe_alignment_gain", 1.0).value),
        )
        self.keyframe_alignment_limit = max(
            0.0,
            float(self.declare_parameter("keyframe_alignment_limit", 0.10).value),
        )
        self.keyframe_thumb_scale = max(
            0.0,
            min(1.0, float(
                self.declare_parameter("keyframe_thumb_scale", 0.2).value
            )),
        )
        self.keyframe_index_delay = max(
            0.0,
            float(self.declare_parameter("keyframe_index_delay", 0.01).value),
        )

        # Status publisher first, so startup problems are visible in the UI.
        latched = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, "/hand/driver_status", latched)

        # Motors and calibration -----------------------------------------
        self.controller = None
        if self.sim:
            self.motors = {d: SimMotor(self.motor_ids[d], start_position=1000)
                           for d in DIGITS}
            self.calibration = {d: {"start": 1000, "min": 3000, "max": 1000}
                                for d in DIGITS}
        else:
            self.motors = self._connect_hardware()
            self.calibration = self._calibrate()
        self._setup_motors()

        # State -----------------------------------------------------------
        measured = self._read_positions()
        self.preshape = {d: measured[d] for d in DIGITS}
        self.digits = []
        for name, digit in zip(FINGER_NAMES, TACTILE_DIGITS):
            tactile = TactileDigit(name, self.settings)
            tactile.set_preshape(self.preshape[digit])
            tactile.reset(measured[digit])
            self.digits.append(tactile)
        self.last_goal_ticks = {d: None for d in DIGITS}
        self.last_torque = {d: None for d in DIGITS}
        self.target_force = [0.0] * 5
        self.actuator_command = [0.0] * 5
        self.command_time = 0.0
        self.estopped = False
        self.keyframe_targets = None
        self.keyframe_alignment_reference = None
        self.keyframe_index_goal = None
        self.keyframe_index_goal_time = None
        self.manual_thumb_override = False

        # ROS interfaces --------------------------------------------------
        self.create_subscription(Float32MultiArray, "/tactile/actuator_command",
                                 self._on_command, 10)
        self.create_subscription(Float32MultiArray, "/tactile/target_force",
                                 self._on_target, 10)
        self.create_subscription(Int32, "/tactile/grasp_mode", self._on_mode, 10)
        self.create_subscription(String, "/hand/grasp_command", self._on_grasp_command, 10)
        self.create_subscription(Float32MultiArray, "/hand/preshape", self._on_preshape, 10)
        self.create_subscription(String, "/hand/preshape_manual_override",
                                 self._on_manual_preshape_override, 10)

        self.joint_pub = self.create_publisher(JointState, "/hand/joint_states", 10)
        self.state_pub = self.create_publisher(Int32MultiArray, "/hand/finger_state", 10)

        self.period = 1.0 / self.rate_hz
        self.last_step = time.monotonic()
        self.create_timer(self.period, self._control_loop)

        mode = "SIMULATION" if self.sim else f"HARDWARE {self.port} @ {self.baud}"
        self._set_status(f"READY ({mode})")

    # Setup ---------------------------------------------------------------

    def _connect_hardware(self):
        """Open the serial port and find motors with the old Controller class.

        NEW wrapper code. The actual serial work is done by the old project's
        legacy/controller.py (copied unchanged).
        """
        from hand_driver.legacy.controller import Controller
        self._set_status(f"Connecting to motors on {self.port}...")
        try:
            controller = Controller(n_motors=len(DIGITS), port=self.port,
                                    baud_rate=self.baud)
        except (SystemExit, Exception) as error:  # noqa: BLE001
            # The old Controller calls sys.exit() when it finds no motors, and the
            # Dynamixel SDK raises an exception when the port does not exist.
            reason = "" if isinstance(error, SystemExit) else f" ({error})"
            self._set_status(f"ERROR: could not open motors on {self.port}{reason}")
            raise RuntimeError(
                f"Could not connect to Dynamixel motors on {self.port}{reason}. "
                f"Is the U2D2/USB cable plugged in and the 12 V supply on? "
                f"Use motors:=sim to run without motors.") from None
        self.controller = controller
        missing = [d for d in DIGITS if self.motor_ids[d] not in controller.motors]
        if missing:
            ids = {d: self.motor_ids[d] for d in missing}
            self._set_status(f"ERROR: motors not found: {ids}")
            raise RuntimeError(f"Motors not found: {ids}")
        return {d: controller.motors[self.motor_ids[d]] for d in DIGITS}

    def _calibrate(self):
        """Load calibration, or run the old Calibrator if no file exists.

        NEW wrapper code. The calibration itself is the old project's
        legacy/calibrator.py (copied unchanged).
        """
        from hand_driver.legacy import calibrator as legacy_calibrator
        from hand_driver.legacy.finger import Finger
        from hand_driver.legacy.thumb import ThumbDOF

        # NEW: the old code always used "calibration.json" in the current folder.
        legacy_calibrator.CALIBRATION_FILE = self.calibration_file
        os.makedirs(os.path.dirname(self.calibration_file), exist_ok=True)

        # >>> FROM OLD PROJECT: hand.py, Hand.__init__
        # Builds the same Finger/ThumbDOF objects with the same settings
        # (base_step=120, stall_threshold=2, stall_time=0.1). The old Hand class
        # itself is not copied because hand.py imports synergy.py, which is
        # missing from the old repo. The old Calibrator only needs these fields.
        def finger(d):
            return Finger(self.motors[d], base_step=120, stall_threshold=2, stall_time=0.1)

        def thumb_dof(d):
            return ThumbDOF(self.motors[d], base_step=120, stall_threshold=2, stall_time=0.1)

        hand = types.SimpleNamespace(
            fingers={f"finger_{i}": finger(f"finger_{i}") for i in range(4)},
            thumb=types.SimpleNamespace(flexion=thumb_dof("thumb_flexion"),
                                        abduction=thumb_dof("thumb_abduction")),
            index_abduction=finger("index_abduction"),
        )
        # <<< END FROM OLD PROJECT

        if not os.path.exists(self.calibration_file):
            self._set_status("CALIBRATING - hand must start fully open")
        # NEW: closes to the limit like the old code, but does not unwind the
        # tendon looking for an "open" limit (see calibration.py).
        from hand_driver.calibration import TendonSafeCalibrator
        calibrator = TendonSafeCalibrator(
            hand, velocity=self.profile_velocity,
            timeout_per_digit=self.calibration_timeout,
            torque_nm=self.calibration_torque_nm)
        calibrator.calibrate_if_needed()
        with open(self.calibration_file) as f:
            return json.load(f)

    def _setup_motors(self):
        """Put every motor in current-based position mode."""
        s = self.settings
        ceiling = max(s.preshape_torque_nm, s.approach_torque_nm, s.force_torque_nm)
        for motor in self.motors.values():
            # >>> FROM OLD PROJECT: calibrator.py, Calibrator._move_to_limit
            # (same calls as motion.py, MotionPlayer._ensure_position_mode, plus
            # torque_disable first because Current_Limit is an EEPROM register).
            # Changed: the limit is our highest current limit instead of the
            # fixed 0.28 / 0.25 Nm.
            motor.torque_disable()
            motor.set_current_based_position_mode()
            motor.set_torque_limit(ceiling)  # EEPROM hard ceiling
            motor.torque_enable()
            # <<< END FROM OLD PROJECT
            set_goal_current(motor, s.preshape_torque_nm)  # NEW
            # NEW: limit speed and acceleration so the tendon never goes slack.
            motor.write_control_table("Profile_Acceleration", self.profile_acceleration)
            motor.write_control_table("Profile_Velocity", self.profile_velocity)

    # Position conversion --------------------------------------------------

    def _to_norm(self, digit, ticks):
        """NEW: inverse of _to_ticks (encoder ticks -> 0..1)."""
        cal = self.calibration[digit]
        span = cal["min"] - cal["start"]
        if span == 0:
            return 0.0
        return (ticks - cal["start"]) / span

    def _to_ticks(self, digit, norm):
        """Normalized position 0..1 -> encoder ticks."""
        # >>> FROM OLD PROJECT: motion.py, MotionPlayer._apply_position
        # Same formula and the same 0 = open ("start"), 1 = closed ("min").
        cal = self.calibration[digit]
        norm = max(0.0, min(1.0, norm))
        return int(cal["start"] + (cal["min"] - cal["start"]) * norm)
        # <<< END FROM OLD PROJECT

    def _read_positions(self):
        return {d: self._to_norm(d, self.motors[d].get_position()) for d in DIGITS}

    # Callbacks -----------------------------------------------------------

    def _on_command(self, msg):
        if len(msg.data) == 5:
            self.actuator_command = list(msg.data)
            self.command_time = time.monotonic()

    def _on_target(self, msg):
        if len(msg.data) == 5:
            self.target_force = list(msg.data)

    def _on_mode(self, msg):
        if msg.data in GRASP_MODES and msg.data != self.grasp_mode:
            self.grasp_mode = msg.data
            self.keyframe_alignment_reference = None
            self.get_logger().info(f"Grasp mode {self.grasp_mode}: "
                                   f"fingers {self._active_names()}")

    def _on_preshape(self, msg):
        if len(msg.data) != len(DIGITS):
            self.get_logger().warning(f"/hand/preshape needs {len(DIGITS)} values")
            return
        measured = self._read_positions()
        targets = {
            digit: max(0.0, min(1.0, float(value)))
            for digit, value in zip(DIGITS, msg.data)
        }
        new_sequence = (
            self.keyframe_targets is not None
            and abs(measured["finger_0"] - self.keyframe_targets["finger_0"]) <= 0.03
            and abs(measured["thumb_flexion"] - self.keyframe_targets["thumb_flexion"]) <= 0.03
            and (
                abs(targets["finger_0"] - self.keyframe_targets["finger_0"]) > 0.03
                or abs(targets["thumb_flexion"] - self.keyframe_targets["thumb_flexion"]) > 0.03
            )
        )
        if new_sequence:
            self.keyframe_alignment_reference = None
        if self.keyframe_alignment_reference is None:
            self.keyframe_alignment_reference = {
                "index_start": measured["finger_0"],
                "thumb_start": measured["thumb_flexion"],
            }
        self.keyframe_targets = targets
        self.keyframe_alignment_reference.update({
            "index_target": targets["finger_0"],
            "thumb_target": targets["thumb_flexion"],
        })
        for digit, value in zip(DIGITS, msg.data):
            self.preshape[digit] = max(0.0, min(1.0, float(value)))
        for tactile, digit in zip(self.digits, TACTILE_DIGITS):
            tactile.set_preshape(self.preshape[digit])

    def _on_manual_preshape_override(self, msg):
        if msg.data == "thumb_flexion":
            self.manual_thumb_override = True

    def _on_grasp_command(self, msg):
        command = msg.data.strip().lower()
        measured = self._read_positions()
        if command == "estop":
            for motor in self.motors.values():
                motor.torque_disable()
            for tactile, digit in zip(self.digits, TACTILE_DIGITS):
                tactile.reset(measured[digit])
            self.estopped = True
            self.manual_thumb_override = False
            self._set_status("ESTOP - motors limp. Send 'enable' to continue")
        elif command == "enable":
            # Hold where the fingers are now, then continue normally.
            for digit in DIGITS:
                self.preshape[digit] = measured[digit]
            for tactile, digit in zip(self.digits, TACTILE_DIGITS):
                tactile.set_preshape(measured[digit])
                tactile.reset(measured[digit])
            self.last_goal_ticks = {d: None for d in DIGITS}
            for motor in self.motors.values():
                motor.torque_enable()
            self.estopped = False
            self._set_status("READY")
        elif self.estopped:
            self.get_logger().warning(f"Ignoring '{command}' while in ESTOP")
        elif command == "close":
            self.manual_thumb_override = False
            for i in GRASP_MODES[self.grasp_mode]["active_fingers"]:
                self.digits[i].close(measured[TACTILE_DIGITS[i]])
            self.get_logger().info(f"Closing {self._active_names()}")
        elif command == "open":
            self.manual_thumb_override = False
            for tactile in self.digits:
                tactile.open()
        else:
            self.get_logger().warning(f"Unknown grasp command '{command}'")

    # Control loop --------------------------------------------------------

    def _control_loop(self):
        start = time.monotonic()
        dt = start - self.last_step
        self.last_step = start

        if self.sim:
            for motor in self.motors.values():
                motor.advance(dt)

        measured = self._read_positions()

        if not self.estopped:
            active = GRASP_MODES[self.grasp_mode]["active_fingers"]
            command_age = start - self.command_time
            goals, torques = {}, {}
            for i, (tactile, digit) in enumerate(zip(self.digits, TACTILE_DIGITS)):
                if i not in active and tactile.state in (APPROACH, FORCE):
                    tactile.open()  # Finger left the grasp mode.
                goals[digit], torques[digit] = tactile.step(
                    dt, measured[digit], self.target_force[i],
                    self.actuator_command[i], command_age)
            self._apply_keyframe_alignment(goals, measured)
            for digit in ("thumb_abduction", "index_abduction"):
                goals[digit] = self.preshape[digit]
                torques[digit] = self.settings.preshape_torque_nm
            self._write(goals, torques)

        self._publish(measured)

        elapsed = time.monotonic() - start
        if elapsed > self.period:
            self.get_logger().warning(
                f"Control loop took {elapsed * 1000:.0f} ms (> {self.period * 1000:.0f} ms). "
                f"Lower rate_hz or raise the motor baud rate.",
                throttle_duration_sec=5.0)

    def _apply_keyframe_alignment(self, goals, measured):
        """Synchronize thumb and index while a pinch keyframe is playing."""
        if self.manual_thumb_override:
            goals["thumb_flexion"] = self.preshape["thumb_flexion"]
            return

        if self.grasp_mode != 1 or self.keyframe_alignment_reference is None:
            return

        index_tactile = self.digits[1]
        thumb_tactile = self.digits[0]
        if index_tactile.state not in (0, 3) or thumb_tactile.state not in (0, 3):
            return

        reference = self.keyframe_alignment_reference
        index_delta = reference["index_target"] - reference["index_start"]
        if abs(index_delta) < 1e-6:
            return
        if self.keyframe_thumb_scale < 1e-6:
            return

        progress = (
            measured["finger_0"] - reference["index_start"]
        ) / index_delta
        progress = max(0.0, min(1.0, progress))
        desired_thumb = (
            reference["thumb_start"]
            + progress
            * self.keyframe_thumb_scale
            * index_delta
        )
        correction = desired_thumb - measured["thumb_flexion"]
        correction = max(
            -self.keyframe_alignment_limit,
            min(self.keyframe_alignment_limit, correction),
        )
        goals["thumb_flexion"] = max(
            0.0,
            min(1.0, measured["thumb_flexion"]
                + self.keyframe_alignment_gain * correction),
        )

        # Delay only the index goal by 10 ms so the thumb starts moving first.
        # This does not cap index speed or hold it back once the delay expires.
        now = time.monotonic()
        if self.keyframe_index_goal != goals["finger_0"]:
            self.keyframe_index_goal = goals["finger_0"]
            self.keyframe_index_goal_time = now
        if (
            self.keyframe_index_goal_time is not None
            and now - self.keyframe_index_goal_time < self.keyframe_index_delay
        ):
            goals["finger_0"] = measured["finger_0"]

    def _write(self, goals, torques):
        """Only send what changed, to save time on the serial bus."""
        for digit in DIGITS:
            motor = self.motors[digit]
            ticks = self._to_ticks(digit, goals[digit])
            if ticks != self.last_goal_ticks[digit]:
                motor.set_position(ticks)
                self.last_goal_ticks[digit] = ticks
            if torques[digit] != self.last_torque[digit]:
                set_goal_current(motor, torques[digit])
                self.last_torque[digit] = torques[digit]

    def _publish(self, measured):
        joints = JointState()
        joints.header.stamp = self.get_clock().now().to_msg()
        joints.name = list(DIGITS)
        joints.position = [float(measured[d]) for d in DIGITS]
        if self.read_effort and not self.sim:
            joints.effort = [float(self.motors[d].get_torque() or 0.0) for d in DIGITS]
        self.joint_pub.publish(joints)

        states = Int32MultiArray()
        states.data = [int(t.state) for t in self.digits]
        self.state_pub.publish(states)

    # Helpers -------------------------------------------------------------

    def _active_names(self):
        return [FINGER_NAMES[i] for i in GRASP_MODES[self.grasp_mode]["active_fingers"]]

    def _set_status(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def shutdown(self):
        """Open the hand and close the serial port."""
        # >>> FROM OLD PROJECT: main.py, RoboticHandDemo.cleanup
        # Same idea: open all digits, then close the port. Changed: positions
        # are sent directly instead of via hand.open_all() + hand.update().
        try:
            for digit in DIGITS:
                self.motors[digit].set_position(self._to_ticks(digit, 0.0))
        except Exception as error:  # noqa: BLE001 - best effort on shutdown
            self.get_logger().warning(f"Could not open hand on shutdown: {error}")
        if self.controller is not None and self.controller.port_Handler is not None:
            self.controller.port_Handler.closePort()
        # <<< END FROM OLD PROJECT


def main(args=None):
    rclpy.init(args=args)
    try:
        node = HandDriverNode()
    except RuntimeError as error:
        # Startup problem (e.g. motors not connected): one clear line, no traceback.
        rclpy.logging.get_logger("hand_driver_node").error(str(error))
        rclpy.shutdown()
        raise SystemExit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
