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

        # TEMPORARY ADC units.
        #
        # Current simulation:
        # no contact ≈ 300
        # contact    ≈ 1300

        self.contact_threshold = 600.0


        # ========================================
        # SLIP DETECTION
        # ========================================

        # Hysteresis:
        #
        # Slip starts above this value
        self.slip_on_threshold = 30.0

        # Slip stops below this value
        self.slip_off_threshold = 15.0


        # ========================================
        # TARGET FORCE SETTINGS
        # ========================================

        # TEMPORARY ADC units.
        #
        # Later these values will be expressed
        # in Newtons after FSR calibration.

        self.force_increment = 100.0

        self.force_decrement = 25.0

        self.max_target_force = 3000.0


        # ========================================
        # TIMING
        # ========================================

        # During slip, target force can increase
        # once every 0.5 seconds.

        self.increase_cooldown = 0.50


        # After slip stops, wait before trying
        # to reduce the target force again.

        self.release_delay = 1.0


        # Target force can decrease once every
        # 0.5 seconds.

        self.decrease_cooldown = 0.50


        # ========================================
        # SENSOR ORDER
        # ========================================

        # Index in all tactile arrays:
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
        # TARGET FORCE
        # ========================================

        # Palm currently has no actuator.
        #
        # Fingers have no requested force until
        # contact is detected.

        self.target_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]


        # ========================================
        # CONTACT REFERENCE FORCE
        # ========================================

        # Stores the force measured when contact
        # was first established.
        #
        # This becomes the minimum target force
        # while the object remains in contact.

        self.contact_reference_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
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

        # Desired force for each sensor region.

        self.target_force_publisher = (
            self.create_publisher(
                Float32MultiArray,
                "/tactile/target_force",
                10
            )
        )


        # Slip state:
        #
        # 0 = no slip
        # 1 = slip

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

        # Tactile data arrives around 500 Hz.
        #
        # Grasp adaptation runs at 50 Hz.

        self.control_timer = (
            self.create_timer(
                0.02,
                self.control_loop
            )
        )


        self.get_logger().info(
            "Adaptive target-force controller started."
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

        # Wait for both topics.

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
        # PROCESS ALL SENSOR REGIONS
        # ========================================

        for i in range(6):

            measured_force = (
                self.latest_force[i]
            )

            slip_magnitude = (
                self.latest_slip[i]
            )


            # ====================================
            # CONTACT DETECTION
            # ====================================

            contact = (
                measured_force
                >= self.contact_threshold
            )


            # ====================================
            # CONTACT START
            # ====================================

            if (
                contact
                and not self.contact_detected[i]
            ):

                self.contact_detected[i] = True


                # --------------------------------
                # STORE INITIAL CONTACT FORCE
                # --------------------------------

                self.contact_reference_force[i] = (
                    measured_force
                )


                # --------------------------------
                # INITIAL TARGET FORCE
                # --------------------------------

                # Palm currently has no actuator.

                if i > 0:

                    self.target_force[i] = (
                        measured_force
                    )


                self.last_slip_time[i] = (
                    current_time
                )


                self.get_logger().info(
                    f"Contact detected: "
                    f"{self.sensor_names[i]} | "
                    f"Measured force: "
                    f"{measured_force:.1f} | "
                    f"Target force: "
                    f"{self.target_force[i]:.1f}"
                )


            # ====================================
            # CONTACT LOST
            # ====================================

            if not contact:

                if self.contact_detected[i]:

                    self.get_logger().info(
                        f"Contact lost: "
                        f"{self.sensor_names[i]}"
                    )


                self.contact_detected[i] = False

                self.slip_detected[i] = False


                self.contact_reference_force[i] = (
                    0.0
                )


                # No object means no requested
                # gripping force.

                if i > 0:

                    self.target_force[i] = 0.0


                continue


            # ====================================
            # SLIP START
            # ====================================

            if not self.slip_detected[i]:

                if (
                    slip_magnitude
                    >= self.slip_on_threshold
                ):

                    self.slip_detected[i] = True

                    self.last_slip_time[i] = (
                        current_time
                    )


                    self.get_logger().warning(
                        f"Slip detected: "
                        f"{self.sensor_names[i]} | "
                        f"Measured force: "
                        f"{measured_force:.1f} | "
                        f"Slip: "
                        f"{slip_magnitude:.1f}"
                    )


            # ====================================
            # SLIP CURRENTLY ACTIVE
            # ====================================

            else:

                self.last_slip_time[i] = (
                    current_time
                )


                # --------------------------------
                # SLIP STOPPED
                # --------------------------------

                if (
                    slip_magnitude
                    <= self.slip_off_threshold
                ):

                    self.slip_detected[i] = False

                    self.last_slip_time[i] = (
                        current_time
                    )


                    self.get_logger().info(
                        f"Slip stopped: "
                        f"{self.sensor_names[i]} | "
                        f"Slip: "
                        f"{slip_magnitude:.1f}"
                    )


            # ====================================
            # INCREASE TARGET FORCE
            # ====================================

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

                    previous_target = (
                        self.target_force[i]
                    )


                    # --------------------------------
                    # IMPORTANT
                    # --------------------------------
                    #
                    # The current measured force is
                    # the force that failed to stop
                    # the slip.
                    #
                    # Therefore the new target should
                    # always be ABOVE both:
                    #
                    # current target
                    # and
                    # current measured force.

                    base_force = max(
                        self.target_force[i],
                        measured_force
                    )


                    self.target_force[i] = min(
                        self.max_target_force,
                        base_force
                        + self.force_increment
                    )


                    self.last_increase_time[i] = (
                        current_time
                    )


                    if (
                        self.target_force[i]
                        > previous_target
                    ):

                        self.get_logger().info(
                            f"Increasing "
                            f"{self.sensor_names[i]} "
                            f"target force: "
                            f"{previous_target:.1f} "
                            f"-> "
                            f"{self.target_force[i]:.1f}"
                        )


            # ====================================
            # REDUCE TARGET FORCE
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

                    previous_target = (
                        self.target_force[i]
                    )


                    # Never reduce below the
                    # force that originally
                    # established contact.

                    minimum_target = (
                        self.contact_reference_force[i]
                    )


                    self.target_force[i] = max(
                        minimum_target,
                        self.target_force[i]
                        - self.force_decrement
                    )


                    self.last_decrease_time[i] = (
                        current_time
                    )


                    if (
                        self.target_force[i]
                        < previous_target
                    ):

                        self.get_logger().info(
                            f"Reducing "
                            f"{self.sensor_names[i]} "
                            f"target force: "
                            f"{previous_target:.1f} "
                            f"-> "
                            f"{self.target_force[i]:.1f}"
                        )


        # ========================================
        # PUBLISH TARGET FORCE
        # ========================================

        target_message = (
            Float32MultiArray()
        )


        target_message.data = [
            float(value)
            for value in self.target_force
        ]


        self.target_force_publisher.publish(
            target_message
        )


        # ========================================
        # PUBLISH SLIP STATE
        # ========================================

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