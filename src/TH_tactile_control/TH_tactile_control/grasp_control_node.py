# Adjusts commanded grasp force from contact, slip, and selected grasp mode.
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Float32MultiArray
from std_msgs.msg import Int32MultiArray
from std_msgs.msg import Int32


class GraspControlNode(Node):

    def __init__(self):

        super().__init__(
            "grasp_control_node"
        )


        # Controller Parameters

        self.contact_on_threshold = 0.80
        self.contact_off_threshold = 0.40

        self.slip_on_threshold = 30.0
        self.slip_off_threshold = 15.0

        self.force_increment = 0.25
        self.force_decrement = 0.10
        self.learning_margin = 0.10

        self.max_target_force = 6.0

        self.increase_cooldown = 0.50
        self.release_delay = 1.0
        self.decrease_cooldown = 0.50


        # Finger Order

        self.sensor_names = [
            "Thumb",
            "Index",
            "Middle",
            "Ring",
            "Pinky"
        ]


        # Grasp Modes

        # Mode 1:
        # Cable pinch using Thumb and Index.
        #
        # Mode 2:
        # Can grasp against the palm.
        # All five fingers participate.
        #
        # Mode 3:
        # Can grasp using fingertips only.
        # All five fingers participate.

        self.grasp_modes = {
            1: {
                "name": "Cable Pinch",
                "active_fingers": [0, 1]
            },

            2: {
                "name": "Can Palm Grasp",
                "active_fingers": [0, 1, 2, 3, 4]
            },

            3: {
                "name": "Can Fingertip Grasp",
                "active_fingers": [0, 1, 2, 3, 4]
            }
        }


        # Default Grasp Mode

        self.grasp_mode = 1


        # Latest Input Values

        self.latest_force = None
        self.latest_slip = None


        # Contact State

        self.contact_detected = [
            False,
            False,
            False,
            False,
            False
        ]


        # Piezo Slip State

        self.slip_detected = [
            False,
            False,
            False,
            False,
            False
        ]


        # Force Control Slip State

        self.control_slip_active = [
            False,
            False,
            False,
            False,
            False
        ]


        # Force State

        self.target_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        self.contact_reference_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        self.learned_min_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        self.searching_minimum = [
            False,
            False,
            False,
            False,
            False
        ]


        # Timing Memory

        self.last_increase_time = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        self.last_decrease_time = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        self.last_slip_time = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]


        # ROS2 Subscribers

        self.force_subscription = (
            self.create_subscription(
                Float32MultiArray,
                "/tactile/force",
                self.force_callback,
                qos_profile_sensor_data
            )
        )

        self.slip_subscription = (
            self.create_subscription(
                Float32MultiArray,
                "/tactile/slip_magnitude",
                self.slip_callback,
                qos_profile_sensor_data
            )
        )

        self.grasp_mode_subscription = (
            self.create_subscription(
                Int32,
                "/tactile/grasp_mode",
                self.grasp_mode_callback,
                10
            )
        )


        # ROS2 Publishers

        self.target_force_publisher = (
            self.create_publisher(
                Float32MultiArray,
                "/tactile/target_force",
                10
            )
        )

        self.slip_detected_publisher = (
            self.create_publisher(
                Int32MultiArray,
                "/tactile/slip_detected",
                10
            )
        )


        # Control Loop

        self.control_timer = (
            self.create_timer(
                0.02,
                self.control_loop
            )
        )


        self.get_logger().info(
            "Adaptive grasp-mode target-force controller started."
        )

        self.get_logger().info(
            f"Current grasp mode: "
            f"{self.grasp_mode} - "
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

        self.latest_force = list(
            msg.data
        )


    # Slip Callback

    def slip_callback(self, msg):

        if len(msg.data) != 5:

            self.get_logger().warning(
                f"Expected 5 slip values, "
                f"received {len(msg.data)}"
            )

            return

        self.latest_slip = list(
            msg.data
        )


    # Grasp Mode Callback

    def grasp_mode_callback(self, msg):

        new_mode = int(
            msg.data
        )


        if new_mode not in self.grasp_modes:

            self.get_logger().warning(
                f"Invalid grasp mode: {new_mode}"
            )

            return


        if new_mode == self.grasp_mode:
            return


        previous_mode = (
            self.grasp_mode
        )


        self.grasp_mode = (
            new_mode
        )


        # Reset all adaptive states when changing grasp.

        self.reset_grasp_state()


        self.get_logger().info(
            f"Grasp mode changed: "
            f"{previous_mode} - "
            f"{self.grasp_modes[previous_mode]['name']} "
            f"-> "
            f"{new_mode} - "
            f"{self.grasp_modes[new_mode]['name']}"
        )


    # Reset Finger Force State

    def reset_force_state(self, finger):

        self.contact_detected[
            finger
        ] = False

        self.control_slip_active[
            finger
        ] = False

        self.searching_minimum[
            finger
        ] = False

        self.contact_reference_force[
            finger
        ] = 0.0

        self.learned_min_force[
            finger
        ] = 0.0

        self.target_force[
            finger
        ] = 0.0


    # Reset Complete Grasp State

    def reset_grasp_state(self):

        for finger in range(5):

            self.reset_force_state(
                finger
            )

            self.slip_detected[
                finger
            ] = False

            self.last_increase_time[
                finger
            ] = 0.0

            self.last_decrease_time[
                finger
            ] = 0.0

            self.last_slip_time[
                finger
            ] = 0.0


    # Control Loop

    def control_loop(self):

        if self.latest_force is None:
            return

        if self.latest_slip is None:
            return


        current_time = (
            self.get_clock()
            .now()
            .nanoseconds
            / 1_000_000_000.0
        )


        active_fingers = (
            self.grasp_modes[
                self.grasp_mode
            ][
                "active_fingers"
            ]
        )

        grasp_name = (
            self.grasp_modes[
                self.grasp_mode
            ][
                "name"
            ]
        )


        # Contact Detection

        for finger in range(5):

            # Inactive fingers are completely ignored.

            if finger not in active_fingers:

                self.reset_force_state(
                    finger
                )

                self.slip_detected[
                    finger
                ] = False

                continue


            measured_force = (
                self.latest_force[
                    finger
                ]
            )


            if self.contact_detected[
                finger
            ]:

                contact = (
                    measured_force
                    > self.contact_off_threshold
                )

            else:

                contact = (
                    measured_force
                    >= self.contact_on_threshold
                )


            # Contact Starts

            if (
                contact
                and not self.contact_detected[
                    finger
                ]
            ):

                self.contact_detected[
                    finger
                ] = True


                reference_force = min(
                    measured_force,
                    self.max_target_force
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

                self.control_slip_active[
                    finger
                ] = False

                self.last_slip_time[
                    finger
                ] = current_time


                self.get_logger().info(
                    f"Contact detected: "
                    f"{self.sensor_names[finger]} | "
                    f"Grasp: {grasp_name} | "
                    f"Measured force: "
                    f"{measured_force:.2f} N | "
                    f"Target force: "
                    f"{self.target_force[finger]:.2f} N | "
                    f"Learned minimum: "
                    f"{self.learned_min_force[finger]:.2f} N"
                )


            # Contact Lost

            elif not contact:

                if self.contact_detected[
                    finger
                ]:

                    self.get_logger().info(
                        f"Contact lost: "
                        f"{self.sensor_names[finger]} | "
                        f"Measured: "
                        f"{measured_force:.2f} N"
                    )


                self.reset_force_state(
                    finger
                )


        # Check For Active Grasp Contact

        any_active_contact = any(
            self.contact_detected[
                finger
            ]
            for finger
            in active_fingers
        )


        # Slip Detection

        for slip_finger in range(5):

            # Ignore piezo sensors that are not
            # part of the selected grasp.

            if slip_finger not in active_fingers:

                self.slip_detected[
                    slip_finger
                ] = False

                continue


            # Ignore residual piezo signals if none
            # of the active FSR sensors have contact.

            if not any_active_contact:

                self.slip_detected[
                    slip_finger
                ] = False

                continue


            slip_magnitude = (
                self.latest_slip[
                    slip_finger
                ]
            )


            # Slip Starts

            if not self.slip_detected[
                slip_finger
            ]:

                if (
                    slip_magnitude
                    >= self.slip_on_threshold
                ):

                    self.slip_detected[
                        slip_finger
                    ] = True


                    self.get_logger().warning(
                        f"Slip sensor active: "
                        f"{self.sensor_names[slip_finger]} | "
                        f"Grasp: {grasp_name} | "
                        f"Slip: "
                        f"{slip_magnitude:.1f}"
                    )


            # Slip Stops

            else:

                if (
                    slip_magnitude
                    <= self.slip_off_threshold
                ):

                    self.slip_detected[
                        slip_finger
                    ] = False


                    self.get_logger().info(
                        f"Slip sensor cleared: "
                        f"{self.sensor_names[slip_finger]} | "
                        f"Slip: "
                        f"{slip_magnitude:.1f}"
                    )


        # Grasp Level Slip State

        active_slip_sources = [
            finger
            for finger
            in active_fingers
            if self.slip_detected[
                finger
            ]
        ]


        grasp_slip = (
            len(
                active_slip_sources
            )
            > 0
        )


        # Adaptive Force Control

        for force_finger in active_fingers:

            # Only fingers with FSR contact
            # receive adaptive force targets.

            if not self.contact_detected[
                force_finger
            ]:

                continue


            measured_force = (
                self.latest_force[
                    force_finger
                ]
            )


            # New Slip Event

            if (
                grasp_slip
                and not self.control_slip_active[
                    force_finger
                ]
            ):

                self.control_slip_active[
                    force_finger
                ] = True


                # Learn New Minimum

                if self.searching_minimum[
                    force_finger
                ]:

                    previous_minimum = (
                        self.learned_min_force[
                            force_finger
                        ]
                    )


                    candidate_minimum = (
                        self.target_force[
                            force_finger
                        ]
                        + self.learning_margin
                    )


                    candidate_minimum = min(
                        candidate_minimum,
                        self.max_target_force
                    )


                    self.learned_min_force[
                        force_finger
                    ] = max(
                        self.learned_min_force[
                            force_finger
                        ],
                        candidate_minimum
                    )


                    if (
                        self.learned_min_force[
                            force_finger
                        ]
                        > previous_minimum
                    ):

                        self.get_logger().info(
                            f"Learned new minimum "
                            f"for "
                            f"{self.sensor_names[force_finger]}: "
                            f"{previous_minimum:.2f} N "
                            f"-> "
                            f"{self.learned_min_force[force_finger]:.2f} N"
                        )


                self.searching_minimum[
                    force_finger
                ] = False


                source_names = ", ".join(
                    self.sensor_names[
                        finger
                    ]
                    for finger
                    in active_slip_sources
                )


                self.get_logger().warning(
                    f"Slip affecting "
                    f"{self.sensor_names[force_finger]} | "
                    f"Grasp: {grasp_name} | "
                    f"Source(s): "
                    f"{source_names} | "
                    f"Measured force: "
                    f"{measured_force:.2f} N | "
                    f"Target: "
                    f"{self.target_force[force_finger]:.2f} N"
                )


            # Slip Active

            if grasp_slip:

                self.control_slip_active[
                    force_finger
                ] = True

                self.last_slip_time[
                    force_finger
                ] = current_time


                time_since_increase = (
                    current_time
                    - self.last_increase_time[
                        force_finger
                    ]
                )


                if (
                    time_since_increase
                    >= self.increase_cooldown
                ):

                    previous_target = (
                        self.target_force[
                            force_finger
                        ]
                    )


                    self.target_force[
                        force_finger
                    ] = min(
                        self.max_target_force,
                        self.target_force[
                            force_finger
                        ]
                        + self.force_increment
                    )


                    self.last_increase_time[
                        force_finger
                    ] = current_time


                    if (
                        self.target_force[
                            force_finger
                        ]
                        > previous_target
                    ):

                        self.get_logger().info(
                            f"Increasing "
                            f"{self.sensor_names[force_finger]} "
                            f"target force: "
                            f"{previous_target:.2f} N "
                            f"-> "
                            f"{self.target_force[force_finger]:.2f} N"
                        )


            # Slip Stopped

            else:

                if self.control_slip_active[
                    force_finger
                ]:

                    self.control_slip_active[
                        force_finger
                    ] = False

                    self.last_slip_time[
                        force_finger
                    ] = current_time


                    self.get_logger().info(
                        f"Slip no longer affecting "
                        f"{self.sensor_names[force_finger]} | "
                        f"Measured force: "
                        f"{measured_force:.2f} N | "
                        f"Target: "
                        f"{self.target_force[force_finger]:.2f} N | "
                        f"Learned minimum: "
                        f"{self.learned_min_force[force_finger]:.2f} N"
                    )


                time_since_slip = (
                    current_time
                    - self.last_slip_time[
                        force_finger
                    ]
                )


                time_since_decrease = (
                    current_time
                    - self.last_decrease_time[
                        force_finger
                    ]
                )


                if (
                    time_since_slip
                    >= self.release_delay
                    and
                    time_since_decrease
                    >= self.decrease_cooldown
                ):

                    previous_target = (
                        self.target_force[
                            force_finger
                        ]
                    )


                    minimum_target = (
                        self.learned_min_force[
                            force_finger
                        ]
                    )


                    self.target_force[
                        force_finger
                    ] = max(
                        minimum_target,
                        self.target_force[
                            force_finger
                        ]
                        - self.force_decrement
                    )


                    self.last_decrease_time[
                        force_finger
                    ] = current_time


                    if (
                        self.target_force[
                            force_finger
                        ]
                        < previous_target
                    ):

                        self.searching_minimum[
                            force_finger
                        ] = True


                        self.get_logger().info(
                            f"Reducing "
                            f"{self.sensor_names[force_finger]} "
                            f"target force: "
                            f"{previous_target:.2f} N "
                            f"-> "
                            f"{self.target_force[force_finger]:.2f} N | "
                            f"Minimum: "
                            f"{minimum_target:.2f} N"
                        )


        # Publish Target Force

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


        # Publish Slip State

        slip_message = (
            Int32MultiArray()
        )

        slip_message.data = [
            1 if detected else 0
            for detected
            in self.slip_detected
        ]

        self.slip_detected_publisher.publish(
            slip_message
        )


# ROS2 Main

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