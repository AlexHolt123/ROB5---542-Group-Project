import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Float32MultiArray
from std_msgs.msg import Int32
from std_msgs.msg import Int32MultiArray
from std_msgs.msg import String


class GraspControlNode(Node):

    # The thumb sensor is piezo-only: it can detect slip, but its force
    # reading is not a valid contact/force-feedback measurement.
    THUMB = 0
    FORCE_FEEDBACK_FINGERS = (1, 2, 3, 4)

    def __init__(self):
        super().__init__("grasp_control_node")

        # Finger Configuration

        self.sensor_names = [
            "Thumb",
            "Index",
            "Middle",
            "Ring",
            "Pinky",
        ]

        # ROB5 hand_ui CHANGE: "force_source" / "slip_source"
        # Which sensor each finger uses, if it is not its own.
        # Cable Pinch: only the index tip has a force sensor (FSR) and only
        # the thumb tip has a slip sensor (piezo); the other two sensors sit
        # on another joint and never touch the cable. In a pinch both
        # fingers press on the same cable, so the index FSR measures the
        # grip force of both fingers, and the thumb piezo sees the slip of
        # both. So both fingers use index force (1) and thumb slip (0).
        # Fingers not listed use their own sensors (as before).

        self.grasp_modes = {
            1: {
                "name": "Cable Pinch",
                "active_fingers": [0, 1],
                "force_source": {0: 1, 1: 1},
                "slip_source": {0: 0, 1: 0},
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

        self.contact_on_threshold = 0.40
        self.contact_off_threshold = 0.10

        # ROB5 hand_ui CHANGE: Force Dropout
        # The FSR often reads ~0 for a while during a grasp (the cable moves
        # off the sensor), and comes back later. Below contact_off_threshold
        # the finger is now in "dropout": the grasp, its target force and the
        # slip baseline are KEPT, slip detection keeps running (it only uses
        # the piezo), and force_controller_node holds the position instead
        # of regulating on a force it cannot measure. Contact only counts as
        # lost after dropout_timeout seconds without force, or at once when
        # "open" / "estop" is sent on /hand/grasp_command.

        self.dropout_timeout = 3.0

        # ROB5 hand_ui CHANGE: a new contact can only start after "close".
        # Otherwise the FSR, still pressed for a moment while the fingers
        # open after "open", would start a new grasp that the dropout logic
        # then keeps alive for dropout_timeout seconds.
        self.grasp_armed = True

        # Slip Detection

        # These thresholds are now relative to the loaded piezo baseline.
        self.slip_on_threshold = 20.0
        self.slip_off_threshold = 15.0

        # Loaded Piezo Baseline

        # Ignore the initial compression transient after contact.
        self.baseline_settle_time = 0.25

        # Time used to calculate the loaded baseline.
        self.baseline_calibration_time = 0.40

        # How slowly the baseline follows normal pressure changes.
        self.baseline_adaptation_tau = 2.0

        # Target Force Control

        self.force_increment = 0.10
        self.force_decrement = 0.10

        self.learning_margin = 0.10

        self.max_target_force = 6.0

        self.increase_cooldown = 0.50
        self.release_delay = 1.0
        self.decrease_cooldown = 0.50

        # Latest Sensor Values

        self.latest_force = None
        self.latest_slip = None

        # Contact State

        self.contact_detected = [
            False,
            False,
            False,
            False,
            False,
        ]

        self.contact_reference_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        # Slip State

        self.slip_detected = [
            False,
            False,
            False,
            False,
            False,
        ]

        self.relative_slip = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        self.grasp_slip_active = False

        # Loaded Baseline State

        self.loaded_baseline = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        self.baseline_ready = [
            False,
            False,
            False,
            False,
            False,
        ]

        self.baseline_start_time = [
            None,
            None,
            None,
            None,
            None,
        ]

        self.baseline_sum = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        self.baseline_count = [
            0,
            0,
            0,
            0,
            0,
        ]

        self.baseline_last_update = [
            None,
            None,
            None,
            None,
            None,
        ]

        self.grasp_contact_active = False

        # Adaptive Force State

        self.target_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        self.learned_min_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        self.searching_minimum = [
            False,
            False,
            False,
            False,
            False,
        ]

        # Timing State

        self.last_increase_time = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        self.last_decrease_time = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        self.last_slip_time = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        # ROB5 hand_ui CHANGE: time the force dropped below
        # contact_off_threshold (None = force OK)
        self.dropout_since = [
            None,
            None,
            None,
            None,
            None,
        ]

        # ROS2 Subscribers

        self.force_subscription = self.create_subscription(
            Float32MultiArray,
            "/tactile/force",
            self.force_callback,
            qos_profile_sensor_data,
        )

        self.slip_subscription = self.create_subscription(
            Float32MultiArray,
            "/tactile/slip_magnitude",
            self.slip_callback,
            qos_profile_sensor_data,
        )

        self.mode_subscription = self.create_subscription(
            Int32,
            "/tactile/grasp_mode",
            self.mode_callback,
            10,
        )

        # ROB5 hand_ui CHANGE: "open" / "estop" end the grasp at once
        self.command_subscription = self.create_subscription(
            String,
            "/hand/grasp_command",
            self.command_callback,
            10,
        )

        # ROS2 Publishers

        self.target_force_publisher = self.create_publisher(
            Float32MultiArray,
            "/tactile/target_force",
            10,
        )

        self.slip_detected_publisher = self.create_publisher(
            Int32MultiArray,
            "/tactile/slip_detected",
            10,
        )

        # Diagnostic Publishers

        self.slip_relative_publisher = self.create_publisher(
            Float32MultiArray,
            "/tactile/slip_relative",
            10,
        )

        self.slip_baseline_publisher = self.create_publisher(
            Float32MultiArray,
            "/tactile/slip_baseline",
            10,
        )

        # ROB5 hand_ui CHANGE: 1 = finger in force dropout (see dropout_timeout)
        self.force_dropout_publisher = self.create_publisher(
            Int32MultiArray,
            "/tactile/force_dropout",
            10,
        )

        # ROB5 hand_ui CHANGE: the force each finger is controlled with,
        # after force_source (see grasp_modes). force_controller_node uses
        # this instead of /tactile/force.

        self.grasp_force_publisher = self.create_publisher(
            Float32MultiArray,
            "/tactile/grasp_force",
            10,
        )

        # Control Loop

        self.control_timer = self.create_timer(
            0.02,
            self.control_loop,
        )

        self.get_logger().info(
            "Loaded-baseline grasp controller started. "
            f"Mode {self.grasp_mode}: "
            f"{self.grasp_modes[self.grasp_mode]['name']}"
        )

    # Force Callback

    def force_callback(self, msg):

        if len(msg.data) != 5:
            self.get_logger().warning(
                f"Expected 5 force values, "
                f"received {len(msg.data)}"
            )
            return

        self.latest_force = list(msg.data)

    # Slip Callback

    def slip_callback(self, msg):

        if len(msg.data) != 5:
            self.get_logger().warning(
                f"Expected 5 slip values, "
                f"received {len(msg.data)}"
            )
            return

        self.latest_slip = list(msg.data)

    # Grasp Mode Callback

    def mode_callback(self, msg):

        new_mode = int(msg.data)

        if new_mode not in self.grasp_modes:
            self.get_logger().warning(
                f"Invalid grasp mode: {new_mode}"
            )
            return

        if new_mode == self.grasp_mode:
            return

        self.grasp_mode = new_mode

        self.reset_grasp_state()

        self.get_logger().info(
            f"Grasp mode changed to "
            f"{new_mode}: "
            f"{self.grasp_modes[new_mode]['name']}"
        )

    # ROB5 hand_ui CHANGE: Grasp Command

    def command_callback(self, msg):

        if msg.data == "close":

            self.grasp_armed = True

        elif msg.data in ("open", "estop"):

            if any(self.contact_detected):

                self.get_logger().info(
                    f"'{msg.data}' received: ending grasp."
                )

            self.grasp_armed = False

            self.reset_grasp_state()

    # Time

    def get_time(self):

        return (
            self.get_clock()
            .now()
            .nanoseconds
            / 1_000_000_000.0
        )

    # ROB5 hand_ui CHANGE: Sensor Sources

    def sensor_source(self, finger, kind):

        # kind is "force_source" or "slip_source"

        sources = self.grasp_modes[
            self.grasp_mode
        ].get(kind, {})

        return sources.get(finger, finger)


    def grasp_force(self):

        # Measured force per finger, taken from its force_source

        return [
            self.latest_force[
                self.sensor_source(finger, "force_source")
            ]
            for finger in range(5)
        ]


    # Reset Force State

    def reset_force_state(self, finger):

        self.contact_detected[finger] = False

        self.contact_reference_force[finger] = 0.0

        self.target_force[finger] = 0.0

        self.learned_min_force[finger] = 0.0

        self.searching_minimum[finger] = False

        self.last_increase_time[finger] = 0.0

        self.last_decrease_time[finger] = 0.0

        self.last_slip_time[finger] = 0.0

        self.dropout_since[finger] = None  # ROB5 hand_ui CHANGE

    # Reset Baseline State

    def reset_baseline_state(
        self,
        finger,
        start_time=None,
    ):

        self.loaded_baseline[finger] = 0.0

        self.baseline_ready[finger] = False

        self.baseline_start_time[finger] = start_time

        self.baseline_sum[finger] = 0.0

        self.baseline_count[finger] = 0

        self.baseline_last_update[finger] = None

        self.relative_slip[finger] = 0.0

        self.slip_detected[finger] = False

    # Reset Entire Grasp

    def reset_grasp_state(self):

        for finger in range(5):

            self.reset_force_state(finger)

            self.reset_baseline_state(finger)

        self.grasp_slip_active = False

        self.grasp_contact_active = False

    # Update Loaded Baseline

    def update_loaded_baseline(
        self,
        finger,
        current_time,
    ):

        # ROB5 hand_ui CHANGE: slip_source (was latest_slip[finger])
        piezo_value = self.latest_slip[
            self.sensor_source(finger, "slip_source")
        ]

        if self.baseline_start_time[finger] is None:

            self.baseline_start_time[
                finger
            ] = current_time

        elapsed = (
            current_time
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

        # Baseline Calibration

        if elapsed < calibration_end:

            self.baseline_sum[
                finger
            ] += piezo_value

            self.baseline_count[
                finger
            ] += 1

            self.relative_slip[finger] = 0.0

            self.slip_detected[finger] = False

            return

        # Finish Baseline Calibration

        if not self.baseline_ready[finger]:

            if self.baseline_count[finger] > 0:

                baseline = (
                    self.baseline_sum[finger]
                    / self.baseline_count[finger]
                )

            else:

                baseline = piezo_value

            self.loaded_baseline[
                finger
            ] = baseline

            self.baseline_ready[
                finger
            ] = True

            self.baseline_last_update[
                finger
            ] = current_time

            self.relative_slip[
                finger
            ] = 0.0

            self.slip_detected[
                finger
            ] = False

            self.get_logger().info(
                f"{self.sensor_names[finger]} "
                f"loaded piezo baseline ready: "
                f"{baseline:.1f}"
            )

            return

        # Relative Slip

        difference = (
            piezo_value
            - self.loaded_baseline[finger]
        )

        self.relative_slip[finger] = max(
            0.0,
            difference,
        )

        # Slip Starts

        if not self.slip_detected[finger]:

            if (
                self.relative_slip[finger]
                >= self.slip_on_threshold
            ):

                self.slip_detected[
                    finger
                ] = True

                self.get_logger().warning(
                    f"Slip detected: "
                    f"{self.sensor_names[finger]} | "
                    f"Piezo: {piezo_value:.1f} | "
                    f"Baseline: "
                    f"{self.loaded_baseline[finger]:.1f} | "
                    f"Relative: "
                    f"{self.relative_slip[finger]:.1f}"
                )

        # Slip Stops

        else:

            if (
                self.relative_slip[finger]
                <= self.slip_off_threshold
            ):

                self.slip_detected[
                    finger
                ] = False

                self.get_logger().info(
                    f"Slip cleared: "
                    f"{self.sensor_names[finger]} | "
                    f"Relative: "
                    f"{self.relative_slip[finger]:.1f}"
                )

        # Slow Baseline Adaptation

        last_update = (
            self.baseline_last_update[finger]
        )

        if last_update is None:

            dt = 0.0

        else:

            dt = max(
                0.0,
                current_time - last_update,
            )

        self.baseline_last_update[
            finger
        ] = current_time

        if (
            not self.slip_detected[finger]
            and dt > 0.0
        ):

            alpha = (
                1.0
                - math.exp(
                    -dt
                    / self.baseline_adaptation_tau
                )
            )

            # Downward changes are always allowed.
            #
            # Upward changes are allowed only while
            # still below the slip threshold.

            if (
                difference <= 0.0
                or difference
                < self.slip_on_threshold
            ):

                self.loaded_baseline[
                    finger
                ] += (
                    alpha
                    * difference
                )

    # Control Loop

    def control_loop(self):

        if self.latest_force is None:
            return

        if self.latest_slip is None:
            return

        current_time = self.get_time()

        active_fingers = (
            self.grasp_modes[
                self.grasp_mode
            ]["active_fingers"]
        )

        active_set = set(
            active_fingers
        )
        force_feedback_fingers = [
            finger
            for finger in active_fingers
            if finger in self.FORCE_FEEDBACK_FINGERS
        ]
        slip_fingers = (
            [self.THUMB]
            if self.grasp_mode == 1
            else active_fingers
        )

        # Contact Detection

        for finger in range(5):

            if finger not in active_set:

                if self.contact_detected[finger]:

                    self.get_logger().info(
                        f"{self.sensor_names[finger]} "
                        f"removed from active grasp"
                    )

                self.reset_force_state(
                    finger
                )

                self.reset_baseline_state(
                    finger
                )

                continue

            # ROB5 hand_ui CHANGE: force_source (was latest_force[finger])
            measured_force = (
                self.latest_force[
                    self.sensor_source(finger, "force_source")
                ]
            )

            if finger == self.THUMB:
                # Thumb has no usable FSR. Its contact/force state is
                # represented by the force-feedback fingers below.
                self.reset_force_state(finger)
                continue

            if self.contact_detected[finger]:

                # ROB5 hand_ui CHANGE: a force dropout keeps the contact
                # for up to dropout_timeout seconds (see __init__).
                force_ok = (
                    measured_force
                    > self.contact_off_threshold
                )

                if force_ok:

                    if self.dropout_since[finger] is not None:

                        self.get_logger().info(
                            f"Force back: "
                            f"{self.sensor_names[finger]} | "
                            f"{measured_force:.2f} N after "
                            f"{current_time - self.dropout_since[finger]:.1f} s"
                        )

                        self.dropout_since[finger] = None

                    contact = True

                else:

                    if self.dropout_since[finger] is None:

                        self.dropout_since[finger] = current_time

                        self.get_logger().info(
                            f"Force dropout: "
                            f"{self.sensor_names[finger]} | "
                            f"holding grasp for up to "
                            f"{self.dropout_timeout:.1f} s"
                        )

                    contact = (
                        current_time - self.dropout_since[finger]
                        < self.dropout_timeout
                    )

            else:

                contact = (
                    measured_force
                    >= self.contact_on_threshold
                )

            # Contact Starts

            if (
                contact
                and not self.contact_detected[finger]
                and self.grasp_armed  # ROB5 hand_ui CHANGE
            ):

                self.contact_detected[
                    finger
                ] = True

                reference_force = min(
                    measured_force,
                    self.max_target_force,
                )

                self.contact_reference_force[
                    finger
                ] = reference_force

                self.learned_min_force[
                    finger
                ] = reference_force

                self.target_force[
                    finger
                ] = reference_force

                self.searching_minimum[
                    finger
                ] = False

                self.last_slip_time[
                    finger
                ] = current_time

                self.get_logger().info(
                    f"Contact detected: "
                    f"{self.sensor_names[finger]} | "
                    f"Measured force: "
                    f"{measured_force:.2f} N | "
                    f"Target: "
                    f"{reference_force:.2f} N"
                )

            # Contact Lost

            elif (
                not contact
                and self.contact_detected[finger]
            ):

                self.get_logger().info(
                    f"Contact lost: "
                    f"{self.sensor_names[finger]} "
                    f"(no force for {self.dropout_timeout:.1f} s)"
                )

                self.reset_force_state(
                    finger
                )

        # Grasp Contact

        any_active_contact = any(
            self.contact_detected[finger]
            for finger in active_fingers
        )

        # Start Loaded Baseline Calibration

        if (
            any_active_contact
            and not self.grasp_contact_active
        ):

            self.get_logger().info(
                "Grasp contact detected. "
                "Starting loaded piezo baseline calibration."
            )

            for finger in active_fingers:

                self.reset_baseline_state(
                    finger,
                    current_time,
                )

        # Grasp Released

        if (
            not any_active_contact
            and self.grasp_contact_active
        ):

            self.get_logger().info(
                "Grasp contact released. "
                "Resetting loaded piezo baselines."
            )

            for finger in active_fingers:

                self.reset_baseline_state(
                    finger
                )

        self.grasp_contact_active = (
            any_active_contact
        )

        # Slip Detection

        if any_active_contact:

            for finger in active_fingers:

                self.update_loaded_baseline(
                    finger,
                    current_time,
                )

        else:

            for finger in active_fingers:

                self.relative_slip[
                    finger
                ] = 0.0

                self.slip_detected[
                    finger
                ] = False

        # Grasp-Level Slip

        active_slip_sources = [
            finger
            for finger in slip_fingers
            if self.slip_detected[finger]
        ]

        grasp_slip = (
            len(active_slip_sources) > 0
        )

        new_grasp_slip = (
            grasp_slip
            and not self.grasp_slip_active
        )

        slip_just_cleared = (
            not grasp_slip
            and self.grasp_slip_active
        )

        # Learn New Minimum

        if new_grasp_slip:

            for finger in force_feedback_fingers:

                if not self.contact_detected[
                    finger
                ]:
                    continue

                if self.searching_minimum[
                    finger
                ]:

                    previous_minimum = (
                        self.learned_min_force[
                            finger
                        ]
                    )

                    candidate_minimum = (
                        self.target_force[finger]
                        + self.learning_margin
                    )

                    candidate_minimum = min(
                        candidate_minimum,
                        self.max_target_force,
                    )

                    self.learned_min_force[
                        finger
                    ] = max(
                        previous_minimum,
                        candidate_minimum,
                    )

                    self.searching_minimum[
                        finger
                    ] = False

                    if (
                        self.learned_min_force[
                            finger
                        ]
                        > previous_minimum
                    ):

                        self.get_logger().info(
                            f"Learned new minimum "
                            f"for "
                            f"{self.sensor_names[finger]}: "
                            f"{previous_minimum:.2f} N "
                            f"-> "
                            f"{self.learned_min_force[finger]:.2f} N"
                        )

        # Increase Force During Slip

        if grasp_slip:

            for finger in force_feedback_fingers:

                if not self.contact_detected[
                    finger
                ]:
                    continue

                self.last_slip_time[
                    finger
                ] = current_time

                time_since_increase = (
                    current_time
                    - self.last_increase_time[
                        finger
                    ]
                )

                if (
                    time_since_increase
                    >= self.increase_cooldown
                ):

                    previous_target = (
                        self.target_force[
                            finger
                        ]
                    )

                    self.target_force[
                        finger
                    ] = min(
                        self.max_target_force,
                        previous_target
                        + self.force_increment,
                    )

                    self.last_increase_time[
                        finger
                    ] = current_time

                    if (
                        self.target_force[
                            finger
                        ]
                        > previous_target
                    ):

                        self.get_logger().info(
                            f"Increasing "
                            f"{self.sensor_names[finger]} "
                            f"target force: "
                            f"{previous_target:.2f} N "
                            f"-> "
                            f"{self.target_force[finger]:.2f} N"
                        )

        # Slip Cleared

        if slip_just_cleared:

            for finger in force_feedback_fingers:

                if self.contact_detected[
                    finger
                ]:

                    self.last_slip_time[
                        finger
                    ] = current_time

        # Reduce Target Force

        if not grasp_slip:

            for finger in active_fingers:

                if not self.contact_detected[
                    finger
                ]:
                    continue

                # ROB5 hand_ui CHANGE: do not lower the target while the
                # force cannot be measured
                if self.dropout_since[finger] is not None:
                    continue

                time_since_slip = (
                    current_time
                    - self.last_slip_time[
                        finger
                    ]
                )

                time_since_decrease = (
                    current_time
                    - self.last_decrease_time[
                        finger
                    ]
                )

                if (
                    time_since_slip
                    < self.release_delay
                ):
                    continue

                if (
                    time_since_decrease
                    < self.decrease_cooldown
                ):
                    continue

                minimum_target = (
                    self.learned_min_force[
                        finger
                    ]
                )

                previous_target = (
                    self.target_force[
                        finger
                    ]
                )

                new_target = max(
                    minimum_target,
                    previous_target
                    - self.force_decrement,
                )

                self.target_force[
                    finger
                ] = new_target

                self.last_decrease_time[
                    finger
                ] = current_time

                if (
                    new_target
                    < previous_target
                ):

                    self.searching_minimum[
                        finger
                    ] = True

                    self.get_logger().info(
                        f"Reducing "
                        f"{self.sensor_names[finger]} "
                        f"target force: "
                        f"{previous_target:.2f} N "
                        f"-> "
                        f"{new_target:.2f} N | "
                        f"Minimum: "
                        f"{minimum_target:.2f} N"
                    )

        self.grasp_slip_active = (
            grasp_slip
        )

        # The thumb is an actuator and slip sensor, not a force-feedback
        # channel. Give it a positive target while any force-sensing active
        # finger is in contact so the hand driver's thumb enters FORCE.
        thumb_target = max(
            (
                self.target_force[finger]
                for finger in force_feedback_fingers
                if self.contact_detected[finger]
            ),
            default=0.0,
        )
        self.target_force[self.THUMB] = thumb_target

        self.publish_outputs()

    # Publish Outputs

    def publish_outputs(self):

        target_message = (
            Float32MultiArray()
        )

        target_message.data = [
            float(value)
            for value
            in self.target_force
        ]

        self.target_force_publisher.publish(
            target_message
        )

        slip_message = (
            Int32MultiArray()
        )

        slip_message.data = [
            1 if value else 0
            for value
            in self.slip_detected
        ]

        self.slip_detected_publisher.publish(
            slip_message
        )

        relative_message = (
            Float32MultiArray()
        )

        relative_message.data = [
            float(value)
            for value
            in self.relative_slip
        ]

        self.slip_relative_publisher.publish(
            relative_message
        )

        baseline_message = (
            Float32MultiArray()
        )

        baseline_message.data = [
            float(value)
            for value
            in self.loaded_baseline
        ]

        self.slip_baseline_publisher.publish(
            baseline_message
        )

        # ROB5 hand_ui CHANGE
        dropout_message = (
            Int32MultiArray()
        )

        dropout_message.data = [
            1 if since is not None else 0
            for since
            in self.dropout_since
        ]

        self.force_dropout_publisher.publish(
            dropout_message
        )

        # ROB5 hand_ui CHANGE
        grasp_force_message = (
            Float32MultiArray()
        )

        grasp_force_message.data = [
            float(value)
            for value
            in self.grasp_force()
        ]

        self.grasp_force_publisher.publish(
            grasp_force_message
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