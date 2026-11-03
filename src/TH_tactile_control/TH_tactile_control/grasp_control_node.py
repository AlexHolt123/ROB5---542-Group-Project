import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32, Int32MultiArray


class GraspControlNode(Node):

    def __init__(self):
        super().__init__("grasp_control_node")

        # Finger Configuration
        self.finger_names = [
            "Thumb",
            "Index",
            "Middle",
            "Ring",
            "Pinky",
        ]

        self.grasp_modes = {
            1: {
                "name": "Cable Pinch",
                "active_fingers": [0, 1],
            },
            2: {
                "name": "Can Palm Grasp",
                "active_fingers": [0, 1, 2, 3, 4],
            },
            3: {
                "name": "Can Fingertip Grasp",
                "active_fingers": [0, 1, 2, 3, 4],
            },
        }

        self.grasp_mode = 1

        # Contact Detection
        self.contact_on_threshold = 0.80
        self.contact_off_threshold = 0.40

        # Slip Detection
        # These are now relative to the loaded piezo baseline.
        self.slip_on_threshold = 30.0
        self.slip_off_threshold = 15.0

        # Loaded Piezo Baseline
        self.baseline_settle_time = 0.25
        self.baseline_calibration_time = 0.35

        # Slow adaptation to changes in normal pressure.
        self.baseline_adaptation_tau = 2.0

        # Adaptive Force Control
        self.force_increment = 0.25
        self.force_decrement = 0.10
        self.learning_margin = 0.10
        self.max_target_force = 6.0

        self.increase_cooldown = 0.50
        self.release_delay = 1.0
        self.decrease_cooldown = 0.50

        # Input Values
        self.force = [0.0] * 5
        self.slip_magnitude = [0.0] * 5

        # Contact State
        self.contact_detected = [False] * 5
        self.contact_reference_force = [0.0] * 5

        # Slip State
        self.slip_detected = [False] * 5
        self.relative_slip = [0.0] * 5
        self.grasp_slip_active = False

        # Loaded Baseline State
        self.loaded_baseline = [0.0] * 5
        self.baseline_ready = [False] * 5
        self.baseline_start_time = [None] * 5
        self.baseline_sum = [0.0] * 5
        self.baseline_count = [0] * 5
        self.baseline_last_update = [None] * 5

        self.had_active_contact = False

        # Adaptive Force State
        self.target_force = [0.0] * 5
        self.learned_min_force = [0.0] * 5
        self.searching_minimum = [False] * 5

        self.last_increase_time = [0.0] * 5
        self.last_decrease_time = [0.0] * 5
        self.last_slip_time = [0.0] * 5

        # Subscribers
        self.create_subscription(
            Float32MultiArray,
            "/tactile/force",
            self.force_callback,
            10,
        )

        self.create_subscription(
            Float32MultiArray,
            "/tactile/slip_magnitude",
            self.slip_callback,
            10,
        )

        self.create_subscription(
            Int32,
            "/tactile/grasp_mode",
            self.mode_callback,
            10,
        )

        # Publishers
        self.target_force_pub = self.create_publisher(
            Float32MultiArray,
            "/tactile/target_force",
            10,
        )

        self.slip_detected_pub = self.create_publisher(
            Int32MultiArray,
            "/tactile/slip_detected",
            10,
        )

        # Diagnostic Publishers
        self.relative_slip_pub = self.create_publisher(
            Float32MultiArray,
            "/tactile/slip_relative",
            10,
        )

        self.loaded_baseline_pub = self.create_publisher(
            Float32MultiArray,
            "/tactile/slip_baseline",
            10,
        )

        self.get_logger().info(
            f"Grasp controller started in mode "
            f"{self.grasp_mode}: "
            f"{self.grasp_modes[self.grasp_mode]['name']}"
        )

    # Input Callbacks

    def force_callback(self, msg):
        if len(msg.data) != 5:
            return

        self.force = [float(value) for value in msg.data]
        self.control_step()

    def slip_callback(self, msg):
        if len(msg.data) != 5:
            return

        self.slip_magnitude = [
            float(value)
            for value in msg.data
        ]

    def mode_callback(self, msg):
        mode = int(msg.data)

        if mode not in self.grasp_modes:
            self.get_logger().warning(
                f"Unknown grasp mode {mode}"
            )
            return

        if mode == self.grasp_mode:
            return

        self.grasp_mode = mode
        self.reset_grasp_state()

        self.get_logger().info(
            f"Grasp mode changed to "
            f"{self.grasp_modes[mode]['name']}"
        )

    # Reset Functions

    def reset_force_state(self, finger):
        self.contact_detected[finger] = False
        self.contact_reference_force[finger] = 0.0

        self.target_force[finger] = 0.0
        self.learned_min_force[finger] = 0.0
        self.searching_minimum[finger] = False

        self.last_increase_time[finger] = 0.0
        self.last_decrease_time[finger] = 0.0
        self.last_slip_time[finger] = 0.0

    def reset_baseline_state(self, finger, now=None):
        self.loaded_baseline[finger] = 0.0
        self.baseline_ready[finger] = False

        self.baseline_sum[finger] = 0.0
        self.baseline_count[finger] = 0

        self.baseline_last_update[finger] = None

        self.relative_slip[finger] = 0.0
        self.slip_detected[finger] = False

        self.baseline_start_time[finger] = now

    def reset_grasp_state(self):
        for finger in range(5):
            self.reset_force_state(finger)
            self.reset_baseline_state(finger)

        self.grasp_slip_active = False
        self.had_active_contact = False

    # Loaded Piezo Baseline

    def update_loaded_baseline(self, finger, now):
        piezo = self.slip_magnitude[finger]

        if self.baseline_start_time[finger] is None:
            self.baseline_start_time[finger] = now

        elapsed = (
            now
            - self.baseline_start_time[finger]
        )

        # Settling Period
        if elapsed < self.baseline_settle_time:
            self.relative_slip[finger] = 0.0
            self.slip_detected[finger] = False
            return

        calibration_end = (
            self.baseline_settle_time
            + self.baseline_calibration_time
        )

        # Loaded Baseline Calibration
        if elapsed < calibration_end:
            self.baseline_sum[finger] += piezo
            self.baseline_count[finger] += 1

            self.relative_slip[finger] = 0.0
            self.slip_detected[finger] = False

            return

        # Finish Calibration
        if not self.baseline_ready[finger]:

            if self.baseline_count[finger] > 0:
                baseline = (
                    self.baseline_sum[finger]
                    / self.baseline_count[finger]
                )
            else:
                baseline = piezo

            self.loaded_baseline[finger] = baseline
            self.baseline_ready[finger] = True
            self.baseline_last_update[finger] = now

            self.relative_slip[finger] = 0.0
            self.slip_detected[finger] = False

            self.get_logger().info(
                f"{self.finger_names[finger]} "
                f"loaded piezo baseline: "
                f"{baseline:.2f}"
            )

            return

        # Relative Slip
        baseline = self.loaded_baseline[finger]

        difference = piezo - baseline

        self.relative_slip[finger] = max(
            0.0,
            difference,
        )

        # Slip Hysteresis
        if not self.slip_detected[finger]:

            if (
                self.relative_slip[finger]
                >= self.slip_on_threshold
            ):
                self.slip_detected[finger] = True

        else:

            if (
                self.relative_slip[finger]
                <= self.slip_off_threshold
            ):
                self.slip_detected[finger] = False

        # Slow Baseline Adaptation
        last_update = self.baseline_last_update[finger]

        if last_update is None:
            dt = 0.0
        else:
            dt = max(
                0.0,
                now - last_update,
            )

        self.baseline_last_update[finger] = now

        if (
            not self.slip_detected[finger]
            and dt > 0.0
        ):

            alpha = 1.0 - math.exp(
                -dt
                / self.baseline_adaptation_tau
            )

            # Always allow baseline to move downward.
            #
            # Allow upward adaptation only when the
            # difference is still below the slip threshold.
            if (
                difference <= 0.0
                or difference
                < self.slip_on_threshold
            ):
                self.loaded_baseline[finger] += (
                    alpha
                    * difference
                )

    # Main Controller

    def control_step(self):
        now = time.monotonic()

        active_fingers = self.grasp_modes[
            self.grasp_mode
        ]["active_fingers"]

        active_set = set(active_fingers)

        new_contact = [False] * 5
        lost_contact = [False] * 5

        # Contact Detection
        for finger in range(5):

            if finger not in active_set:
                self.reset_force_state(finger)
                self.reset_baseline_state(finger)
                continue

            force = self.force[finger]

            if not self.contact_detected[finger]:

                if force >= self.contact_on_threshold:

                    self.contact_detected[finger] = True

                    self.contact_reference_force[
                        finger
                    ] = force

                    self.learned_min_force[
                        finger
                    ] = force

                    self.target_force[
                        finger
                    ] = force

                    self.searching_minimum[
                        finger
                    ] = False

                    new_contact[finger] = True

            else:

                if force <= self.contact_off_threshold:

                    lost_contact[finger] = True
                    self.reset_force_state(finger)

        any_active_contact = any(
            self.contact_detected[finger]
            for finger in active_fingers
        )

        # First Contact In Grasp
        if (
            any_active_contact
            and not self.had_active_contact
        ):
            for finger in active_fingers:
                self.reset_baseline_state(
                    finger,
                    now,
                )

        # Individual Contact Change
        for finger in active_fingers:

            if (
                new_contact[finger]
                or lost_contact[finger]
            ):
                self.reset_baseline_state(
                    finger,
                    now,
                )

        self.had_active_contact = any_active_contact

        # Slip Detection
        if not any_active_contact:

            for finger in active_fingers:
                self.reset_baseline_state(finger)

        else:

            for finger in active_fingers:
                self.update_loaded_baseline(
                    finger,
                    now,
                )

        active_slip_sources = [
            finger
            for finger in active_fingers
            if self.slip_detected[finger]
        ]

        grasp_slip = bool(
            active_slip_sources
        )

        new_grasp_slip = (
            grasp_slip
            and not self.grasp_slip_active
        )

        slip_just_cleared = (
            not grasp_slip
            and self.grasp_slip_active
        )

        # Learn Minimum Force
        if new_grasp_slip:

            for finger in active_fingers:

                if not self.contact_detected[finger]:
                    continue

                if self.searching_minimum[finger]:

                    candidate = min(
                        self.max_target_force,
                        self.target_force[finger]
                        + self.learning_margin,
                    )

                    self.learned_min_force[
                        finger
                    ] = max(
                        self.learned_min_force[
                            finger
                        ],
                        candidate,
                    )

                    self.searching_minimum[
                        finger
                    ] = False

                    self.get_logger().info(
                        f"{self.finger_names[finger]} "
                        f"learned minimum: "
                        f"{self.learned_min_force[finger]:.2f} N"
                    )

        # Increase Target During Slip
        if grasp_slip:

            for finger in active_fingers:

                if not self.contact_detected[finger]:
                    continue

                if (
                    now
                    - self.last_increase_time[finger]
                    >= self.increase_cooldown
                ):

                    self.target_force[finger] = min(
                        self.max_target_force,
                        self.target_force[finger]
                        + self.force_increment,
                    )

                    self.last_increase_time[
                        finger
                    ] = now

        # Slip Has Stopped
        if slip_just_cleared:

            for finger in active_fingers:

                if self.contact_detected[finger]:
                    self.last_slip_time[
                        finger
                    ] = now

        # Reduce Toward Learned Minimum
        if not grasp_slip:

            for finger in active_fingers:

                if not self.contact_detected[finger]:
                    continue

                if (
                    now
                    - self.last_slip_time[finger]
                    < self.release_delay
                ):
                    continue

                if (
                    now
                    - self.last_decrease_time[finger]
                    < self.decrease_cooldown
                ):
                    continue

                if (
                    self.target_force[finger]
                    > self.learned_min_force[finger]
                ):

                    self.target_force[finger] = max(
                        self.learned_min_force[finger],
                        self.target_force[finger]
                        - self.force_decrement,
                    )

                    self.last_decrease_time[
                        finger
                    ] = now

                    self.searching_minimum[
                        finger
                    ] = True

        self.grasp_slip_active = grasp_slip

        self.publish_outputs()

    # Publishing

    def publish_outputs(self):

        target_msg = Float32MultiArray()

        target_msg.data = [
            float(value)
            for value in self.target_force
        ]

        self.target_force_pub.publish(
            target_msg
        )

        slip_msg = Int32MultiArray()

        slip_msg.data = [
            int(value)
            for value in self.slip_detected
        ]

        self.slip_detected_pub.publish(
            slip_msg
        )

        relative_msg = Float32MultiArray()

        relative_msg.data = [
            float(value)
            for value in self.relative_slip
        ]

        self.relative_slip_pub.publish(
            relative_msg
        )

        baseline_msg = Float32MultiArray()

        baseline_msg.data = [
            float(value)
            for value in self.loaded_baseline
        ]

        self.loaded_baseline_pub.publish(
            baseline_msg
        )


def main(args=None):
    rclpy.init(args=args)

    node = GraspControlNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()