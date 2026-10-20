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
        # SETTINGS
        # ========================================

        # Raw FSR signal threshold.
        #
        # Current simulation:
        # no contact ≈ 300
        # contact    ≈ 1300

        self.contact_threshold = 600.0


        # Slip hysteresis thresholds

        self.slip_on_threshold = 30.0
        self.slip_off_threshold = 15.0


        # ========================================
        # GRIP CONTROL
        # ========================================

        # Normalized command:
        #
        # 0.0 = minimum command
        # 1.0 = maximum command

        self.initial_grip = 0.30
        self.grip_increment = 0.05
        self.max_grip = 1.00


        # Don't increase grip every 20 ms.
        #
        # At most one increase every 0.2 seconds.

        self.increase_cooldown = 0.20


        # ========================================
        # SENSOR ORDER
        # ========================================

        # Same ordering as processed tactile topics:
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
        # LATEST SENSOR DATA
        # ========================================

        self.latest_force = None
        self.latest_slip = None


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

        # Palm has no actuator command in this
        # simple controller, so index 0 = 0.
        #
        # Fingers start at initial_grip.

        self.grip_command = [
            0.0,
            self.initial_grip,
            self.initial_grip,
            self.initial_grip,
            self.initial_grip,
            self.initial_grip
        ]


        # ========================================
        # COOLDOWN MEMORY
        # ========================================

        self.last_increase_time = [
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

        # Sensor input = 500 Hz
        # Controller = 50 Hz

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

        # Wait until both sensor types
        # have produced data.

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
        # CHECK ALL SIX SENSOR REGIONS
        # ========================================

        for i in range(6):

            force = self.latest_force[i]
            slip = self.latest_slip[i]


            # ------------------------------------
            # CONTACT DETECTION
            # ------------------------------------

            contact = (
                force
                >= self.contact_threshold
            )


            # ------------------------------------
            # SLIP DETECTION WITH HYSTERESIS
            # ------------------------------------

            if not contact:

                self.slip_detected[i] = False


            elif not self.slip_detected[i]:

                if (
                    slip
                    >= self.slip_on_threshold
                ):

                    self.slip_detected[i] = True

                    self.get_logger().warning(
                        f"Slip detected: "
                        f"{self.sensor_names[i]} | "
                        f"Force: {force:.1f} | "
                        f"Slip: {slip:.1f}"
                    )


            else:

                if (
                    slip
                    <= self.slip_off_threshold
                ):

                    self.slip_detected[i] = False

                    self.get_logger().info(
                        f"Slip stopped: "
                        f"{self.sensor_names[i]}"
                    )


            # ------------------------------------
            # INCREASE GRIP
            # ------------------------------------

            # Palm is index 0 and currently does
            # not correspond to an actuator.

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