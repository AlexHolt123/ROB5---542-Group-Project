# Adjusts the commanded grasp force from contact and slip feedback.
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


        # Contact detection thresholds and state.

        # TEMPORARY ADC units.

        # Current simulation:
        # no contact ≈ 300
        # contact    ≈ 1300

        self.contact_on_threshold = 0.8
        self.contact_off_threshold = 0.4


        # Slip detection thresholds and hysteresis state.

        # Hysteresis:

        # Slip starts above this value
        self.slip_on_threshold = 30.0

        # Slip stops below this value
        self.slip_off_threshold = 15.0


        # Target force limits and adjustment steps.

        # TEMPORARY ADC units.

        # Later these values will be expressed
        # in Newtons after FSR calibration.

        self.force_increment = 0.25

        self.force_decrement = 0.1

        self.learning_margian = 0.1

        self.max_target_force = 6.0


        # Cooldowns prevent noisy sensor readings from causing rapid changes.

        # During slip, target force can increase
        # once every 0.5 seconds.

        self.increase_cooldown = 0.50


        # After slip stops, wait before trying
        # to reduce the target force again.

        self.release_delay = 1.0


        # Target force can decrease once every
        # 0.5 seconds.

        self.decrease_cooldown = 0.50


        # Sensor order shared by incoming tactile arrays and outgoing commands.

        # Index in all tactile arrays:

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


        # Most recent messages received from the sensor pipeline.

        self.latest_force = None

        self.latest_slip = None


        # Per-sensor contact state retained between timer callbacks.

        self.contact_detected = [
            False,
            False,
            False,
            False,
            False,
            False
        ]


        # Per-sensor slip state retained between timer callbacks.

        self.slip_detected = [
            False,
            False,
            False,
            False,
            False,
            False
        ]


        self.target_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]



        # Contact Reference Force

        self.contact_reference_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        #Learned Minimun Force N

        self.learned_min_force = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]

        #Minimum force Search State

        self.searching_minimum = [
            False,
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



        # ROS2 Subcribers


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



        # ROS2 Publishers


        # Desired force for each sensor region.

        self.target_force_publisher = (
            self.create_publisher(
                Float32MultiArray,
                "/tactile/target_force",
                10
            )
        )


        # Slip state:

        self.slip_detected_publisher = (
            self.create_publisher(
                Int32MultiArray,
                "/tactile/slip_detected",
                10
            )
        )



        # Control Loop


        # Tactile data arrives around 500 Hz.

        # Grasp adaptation runs at 50 Hz.

        self.control_timer = (
            self.create_timer(
                0.02,
                self.control_loop
            )
        )


        self.get_logger().info(
            "Adaptive target-force(Newton) controller started."
        )



    # Force Callback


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



    # Slip Callback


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



    # Control Loop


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



        # Process all Sensor Regions 


        for i in range(6):

            measured_force = (
                self.latest_force[i]
            )

            slip_magnitude = (
                self.latest_slip[i]
            )



            # Contact Detection

            if self.contact_detected[i]:

                contact = (measured_force > self.contact_off_threshold)

            else:
                
                contact = (measured_force >= self.contact_on_threshold)



            # Contact Starts


            if (
                contact
                and not self.contact_detected[i]
            ):

                self.contact_detected[i] = True

                reference_force = min(measured_force, self.max_target_force)



                # Store Initail Contact Force


                self.contact_reference_force[i] = (
                    reference_force
                )

                #Start learned minimum

                self.learned_min_force[i] = (reference_force)

                if i > 0:

                    self.target_force[i] = (
                        reference_force
                    )

                self.searching_minimum[i] = False


                self.last_slip_time[i] = (
                    current_time
                )


                self.get_logger().info(
                    f"Contact detected: "
                    f"{self.sensor_names[i]} | "
                    f"Measured force: "
                    f"{measured_force:.2f} N | "
                    f"Target force: "
                    f"{self.target_force[i]:.2f} N"
                    f"Learned minimun "
                    f"{self.learned_min_force[i]:.2f} N"
                )



            # Contact Lost


            if not contact:

                if self.contact_detected[i]:

                    self.get_logger().info(
                        f"Contact lost: "
                        f"{self.sensor_names[i]} | "
                        f"Measured: "
                        f"{measured_force:.2f} N"
                    )


                self.contact_detected[i] = False

                self.slip_detected[i] = False

                self.searching_minimum[i] = False

                
                self.contact_reference_force[i] = (0.0)

                self.learned_min_force[i] = (0.0)


                # No object means no requested
                # gripping force.

                if i > 0:

                    self.target_force[i] = 0.0


                continue



            # Slip Starts


            if not self.slip_detected[i]:

                if (
                    slip_magnitude
                    >= self.slip_on_threshold
                ):

                    self.slip_detected[i] = True

                    if ( i > 0 and self.searching_minimum[i]):

                        previous_minimum = (self.learned_min_force[i])

                        candidate_minimum = (self.target_force[i] + self.learning_margian)

                        candidate_minimum = min(candidate_minimum, self.max_target_force)

                        self.learned_min_force[i] = max(self.learned_min_force[i], candidate_minimum)

                        if (self.learned_min_force[i] > previous_minimum):

                            self.get_logger().info(
                                f"Learned new minimum "
                                f"for "
                                f"{self.sensor_names[i]}: "
                                f"{previous_minimum:.2f} N "
                                f"-> "
                                f"{self.learned_min_force[i]:.2f} N"
                               )

                    self.searching_minimum[i] = False

                    self.last_slip_time[i] = (
                        current_time
                    )


                    self.get_logger().warning(
                        f"Slip detected: "
                        f"{self.sensor_names[i]} | "
                        f"Measured force: "
                        f"{measured_force:.2f} | "
                        f"Slip: "
                        f"{slip_magnitude:.1f}"
                    )



            # Slip Active


            else:

                self.last_slip_time[i] = (
                    current_time
                )



                # Slip Stopped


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
                        f"Force "
                        f"{measured_force:.2f} N | "
                        f"Slip: "
                        f"{slip_magnitude:.1f}"
                    )



            # Increase Target Force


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


                    self.target_force[i] = min(
                        self.max_target_force,
                        self.target_force[i]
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
                            f"Target force: "
                            f"{previous_target:.1f} N "
                            f"-> "
                            f"{self.target_force[i]:.1f} N"
                        )



            # Reduce Target Force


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


                    minimum_target = (
                        self.learned_min_force[i]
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

                        self.searching_minimum[i] = True

                        self.get_logger().info(
                            f"Reducing "
                            f"{self.sensor_names[i]} "
                            f"target force: "
                            f"{previous_target:.1f} N "
                            f"-> "
                            f"{self.target_force[i]:.1f} N | "
                            f"Minimum: "
                            f"{minimum_target:.2f} N"
                        )



        # Publish Target Force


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