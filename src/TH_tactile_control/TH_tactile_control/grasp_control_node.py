import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Float32MultiArray
from std_msgs.msg import Int32MultiArray


class GraspControlNode(Node):

    def __init__(self):

        super().__init__(
            "grasp_control_node"
        )


        # ========================================
        # CONTACT DETECTION
        # ========================================

        # Current simulation:
        #
        # No contact ≈ 300
        # Contact    ≈ 1300

        self.contact_threshold = 600.0


        # ========================================
        # SLIP DETECTION
        # ========================================

        # Hysteresis:
        #
        # Slip starts above 30
        # Slip ends below 15

        self.slip_on_threshold = 30.0
        self.slip_off_threshold = 15.0


        # ========================================
        # GRIP SETTINGS
        # ========================================

        # Normalized grip command:
        #
        # 0.0 = minimum
        # 1.0 = maximum

        self.initial_grip = 0.30

        self.max_grip = 1.00


        # Amount added whenever slip requires
        # additional grip.

        self.grip_increment = 0.05


        # Amount removed when the grasp has
        # become stable again.

        self.grip_decrement = 0.01


        # ========================================
        # TIMING SETTINGS
        # ========================================

        # Grip can increase once every 0.2 s.

        self.increase_cooldown = 0.20


        # After slip stops, wait before reducing
        # the grip again.

        self.release_delay = 0.50


        # Grip can decrease once every 0.2 s.

        self.decrease_cooldown = 0.20


        # ========================================
        # SENSOR ORDER
        # ========================================

        # Processed tactile topics use:
        #
        # 0 Palm
        # 1 Thumb
        # 2 Index
        # 3 Middle
        # 4 Ring
        # 5 Pinky

        self.sensor_names = [
            "Palm",
            "Thumb",
            "Index",
            "Middle",
            "Ring",
            "Pinky"
        ]


        # ========================================
        # LATEST SENSOR VALUES
        # ========================================

        self.latest_force = None
        self.latest_slip = None


        # ========================================
        # CONTACT STATE
        # ========================================

        self.contact_detected = [
            False,
            False,
            False,
            False,
            False,
            False
        ]


        # ========================================
        # SLIP STATE
        # ========================================

        self.slip_detected = [
            False,
            False,
            False,
            False,
            False,
            False
        ]


        # ========================================
        # GRIP COMMAND
        # ========================================

        # Palm currently has no actuator.
        #
        # Five fingers start at initial grip.

        self.grip_command = [
            0.0,
            self.initial_grip,
            self.initial_grip,
            self.initial_grip,
            self.initial_grip,
            self.initial_grip
        ]


        # ========================================
        # TIMING MEMORY
        # ========================================

        self.last_increase_time = [
            0.0,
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
            0.0,
            0.0
        ]


        self.last_slip_time = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]


        # ========================================
        # ROS2 SUBSCRIBERS
        # ========================================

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


        # ========================================
        # ROS2 PUBLISHERS
        # ========================================

        self.grip_publisher = (
            self.create_publisher(
                Float32MultiArray,
                "/tactile/grip_command",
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


        # ========================================
        # CONTROL LOOP
        # ========================================

        # Tactile sensors = 500 Hz
        #
        # Grasp controller = 50 Hz

        self.control_timer = (
            self.create_timer(
                0.02,
                self.control_loop
            )
        )


        self.get_logger().info(
            "Grasp controller started."
        )


    # ============================================
    # FORCE CALLBACK
    # ============================================

    def force_callback(self, msg):

        if len(msg.data) != 6:

            self.get_logger().warning(
                f"Expected 6 force values, "
                f"received {len(msg.data)}"
            )

            return


        self.latest_force = list(
            msg.data
        )


    # ============================================
    # SLIP CALLBACK
    # ============================================

    def slip_callback(self, msg):

        if len(msg.data) != 6:

            self.get_logger().warning(
                f"Expected 6 slip values, "
                f"received {len(msg.data)}"
            )

            return


        self.latest_slip = list(
            msg.data
        )


    # ============================================
    # CONTROL LOOP
    # ============================================

    def control_loop(self):

        # Wait until both topics have produced
        # their first message.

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


        # ========================================
        # PROCESS ALL SIX SENSOR REGIONS
        # ========================================

        for i in range(6):

            force = self.latest_force[i]
            slip = self.latest_slip[i]


            # ====================================
            # CONTACT DETECTION
            # ====================================

            contact = (
                force
                >= self.contact_threshold
            )


            # Detect beginning of contact

            if (
                contact
                and not self.contact_detected[i]
            ):

                self.contact_detected[i] = True

                # Start release timer from the
                # beginning of contact.

                self.last_slip_time[i] = (
                    current_time
                )

                self.get_logger().info(
                    f"Contact detected: "
                    f"{self.sensor_names[i]} | "
                    f"Force: {force:.1f}"
                )


            # ====================================
            # NO CONTACT
            # ====================================

            if not contact:

                # Only print when contact is
                # actually lost.

                if self.contact_detected[i]:

                    self.get_logger().info(
                        f"Contact lost: "
                        f"{self.sensor_names[i]}"
                    )


                self.contact_detected[i] = False

                self.slip_detected[i] = False


                # --------------------------------
                # RESET GRIP
                # --------------------------------

                # Palm has no actuator.

                if i > 0:

                    if (
                        self.grip_command[i]
                        != self.initial_grip
                    ):

                        self.get_logger().info(
                            f"Resetting "
                            f"{self.sensor_names[i]} "
                            f"grip: "
                            f"{self.grip_command[i]:.2f} "
                            f"-> "
                            f"{self.initial_grip:.2f}"
                        )


                    self.grip_command[i] = (
                        self.initial_grip
                    )


                # Nothing else to do for this
                # sensor if there is no contact.

                continue


            # ====================================
            # SLIP DETECTION
            # ====================================

            # ------------------------------------
            # SLIP START
            # ------------------------------------

            if not self.slip_detected[i]:

                if (
                    slip
                    >= self.slip_on_threshold
                ):

                    self.slip_detected[i] = True

                    self.last_slip_time[i] = (
                        current_time
                    )

                    self.get_logger().warning(
                        f"Slip detected: "
                        f"{self.sensor_names[i]} | "
                        f"Force: {force:.1f} | "
                        f"Slip: {slip:.1f}"
                    )


            # ------------------------------------
            # SLIP CURRENTLY ACTIVE
            # ------------------------------------

            else:

                # Keep updating this while slip
                # remains active.

                self.last_slip_time[i] = (
                    current_time
                )


                # --------------------------------
                # SLIP STOP
                # --------------------------------

                if (
                    slip
                    <= self.slip_off_threshold
                ):

                    self.slip_detected[i] = False

                    self.last_slip_time[i] = (
                        current_time
                    )

                    self.get_logger().info(
                        f"Slip stopped: "
                        f"{self.sensor_names[i]} | "
                        f"Slip: {slip:.1f}"
                    )


            # ====================================
            # INCREASE GRIP DURING SLIP
            # ====================================

            # Palm = index 0.
            #
            # We currently don't command an
            # actuator for the palm.

            if (
                i > 0
                and self.slip_detected[i]
            ):

                time_since_increase = (
                    current_time
                    - self.last_increase_time[i]
                )


                if (
                    time_since_increase
                    >= self.increase_cooldown
                ):

                    previous_grip = (
                        self.grip_command[i]
                    )


                    self.grip_command[i] = min(
                        self.max_grip,
                        self.grip_command[i]
                        + self.grip_increment
                    )


                    self.last_increase_time[i] = (
                        current_time
                    )


                    if (
                        self.grip_command[i]
                        > previous_grip
                    ):

                        self.get_logger().info(
                            f"Increasing "
                            f"{self.sensor_names[i]} "
                            f"grip: "
                            f"{previous_grip:.2f} "
                            f"-> "
                            f"{self.grip_command[i]:.2f}"
                        )


            # ====================================
            # REDUCE GRIP AFTER SLIP
            # ====================================

            elif (
                i > 0
                and contact
                and not self.slip_detected[i]
            ):

                time_since_slip = (
                    current_time
                    - self.last_slip_time[i]
                )


                time_since_decrease = (
                    current_time
                    - self.last_decrease_time[i]
                )


                if (
                    time_since_slip
                    >= self.release_delay
                    and
                    time_since_decrease
                    >= self.decrease_cooldown
                ):

                    previous_grip = (
                        self.grip_command[i]
                    )


                    self.grip_command[i] = max(
                        self.initial_grip,
                        self.grip_command[i]
                        - self.grip_decrement
                    )


                    self.last_decrease_time[i] = (
                        current_time
                    )


                    if (
                        self.grip_command[i]
                        < previous_grip
                    ):

                        self.get_logger().info(
                            f"Reducing "
                            f"{self.sensor_names[i]} "
                            f"grip: "
                            f"{previous_grip:.2f} "
                            f"-> "
                            f"{self.grip_command[i]:.2f}"
                        )


        # ========================================
        # PUBLISH GRIP COMMAND
        # ========================================

        grip_message = Float32MultiArray()

        grip_message.data = [
            float(value)
            for value in self.grip_command
        ]


        self.grip_publisher.publish(
            grip_message
        )


        # ========================================
        # PUBLISH SLIP STATE
        # ========================================

        slip_message = Int32MultiArray()

        slip_message.data = [
            1 if detected else 0
            for detected
            in self.slip_detected
        ]


        self.slip_detected_publisher.publish(
            slip_message
        )


# ================================================
# ROS2 MAIN
# ================================================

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