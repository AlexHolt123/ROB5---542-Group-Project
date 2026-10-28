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

        self.contact_on_threshold = 0.8
        self.contact_off_threshold = 0.4


        # Slip detection thresholds and hysteresis state.

        # Hysteresis:

        # Slip starts above this value
        self.slip_on_threshold = 30.0

        # Slip stops below this value
        self.slip_off_threshold = 15.0


        # Target force limits and adjustment steps.

        self.force_increment = 0.25

        self.force_decrement = 0.1

        self.learning_margian = 0.1

        self.max_target_force = 6.0


        # Cooldowns prevent noisy sensor readings from causing rapid changes.


        self.increase_cooldown = 0.50

        # After slip stops, wait before trying
        # to reduce the target force again.

        self.release_delay = 1.0

        # Target force can decrease once every
        # 0.5 seconds.

        self.decrease_cooldown = 0.50


        # Sensor order shared by incoming tactile arrays and outgoing commands.

        self.sensor_names = [
            "Thumb",
            "Index",
            "Middle",
            "Ring",
            "Pinky"
        ]

        self.neighbors = {
            0: [0,1],
            1: [0,1,2],
            2: [1,2,3],
            3: [2,3,4],
            4: [3,4],
        }


        # Most recent messages received from the sensor pipeline.

        self.latest_force = None

        self.latest_slip = None


        # Per-sensor contact state retained between timer callbacks.

        self.contact_detected = [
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
            False
        ]


        self.target_force = [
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
            0.0
        ]

        #Learned Minimun Force N

        self.learned_min_force = [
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

        self.control_slip_active = [
            False,
            False,
            False,
            False,
            False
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
            "Adaptive neighbor-based target-force(Newton) controller started."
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


        for i in range(5):

            measured_force = (
                self.latest_force[i]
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

                self.target_force[i] = (reference_force)

                self.searching_minimum[i] = False

                self.control_slip_active[i] = False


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
                    f"Learned minimum "
                    f"{self.learned_min_force[i]:.2f} N"
                )



            # Contact Lost


            elif not contact:

                if self.contact_detected[i]:

                    self.get_logger().info(
                        f"Contact lost: "
                        f"{self.sensor_names[i]} | "
                        f"Measured: "
                        f"{measured_force:.2f} N"
                    )


                self.contact_detected[i] = False

                self.searching_minimum[i] = False

                self.control_slip_active[i] = False

                
                self.contact_reference_force[i] = (0.0)

                self.learned_min_force[i] = (0.0)

                self.target_force[i] = 0.0

                continue



            # Slip Starts

            for slip_finger in range(5):

                slip_magnitude = (self.latest_slip[slip_finger])

                linked_contacts = [
                    force_finger
                    for force_finger
                    in self.neighbors[slip_finger]
                    if self.contact_detected[force_finger]
                ]

                if not linked_contacts:

                    self.slip_detected[
                        slip_finger
                    ] = False

                    continue

            

                if not self.slip_detected[slip_finger]:

                    if (
                        slip_magnitude >= self.slip_on_threshold
                    ):

                        self.slip_detected[slip_finger] = True

                        contact_names = ",".join(
                            self.sensor_names[index]
                            for index
                            in linked_contacts
                        )

                        self.get_logger().warning(
                            f"Slip sensor active: "
                            f"{self.sensor_names[slip_finger]} | "
                            f"Slip: "
                            f"{slip_magnitude:.1f} | "
                            f"Linked contact(s): "
                            f"{contact_names}"
                        )
                else:
                        if (slip_magnitude <= self.slip_off_threshold):
                            self.slip_detected[
                                slip_finger
                            ] = False

                            self.get_logger().info(
                                f"Slip sensor cleared: "
                                f"{self.sensor_names[slip_finger]} | "
                                f"Slip: "
                                f"{slip_magnitude:.1f}"
                            )
            for force_finger in range(5):

                        if not self.contact_detected[force_finger]:

                            continue

                        measured_force = (
                            self.latest_force[force_finger]
                        )

                        active_slip_sources = [
                            slip_finger
                            for slip_finger
                            in self.neighbors[force_finger]
                            in self.slip_detected[slip_finger]   
                        ]

                        relevant_slip = (
                            len(active_slip_sources) > 0
                        )

                        if (
                            relevant_slip and not self.control_slip_active[force_finger]
                        ):
                            self.control_slip_active[
                                force_finger
                            ] = True



                            if self.searching_minimum[force_finger]:

                                previous_minimum = (self.learned_min_force[force_finger])

                                candidate_minimum = (self.target_force[force_finger] + self.learning_margian)

                                candidate_minimum = min(candidate_minimum, self.max_target_force)

                                self.learned_min_force[force_finger] = max(self.learned_min_force[force_finger], candidate_minimum)

                                if (self.learned_min_force[force_finger] > previous_minimum):

                                    self.get_logger().info(
                                        f"Learned new minimum "
                                        f"for "
                                        f"{self.sensor_names[force_finger]}: "
                                        f"{previous_minimum:.2f} N "
                                        f"-> "
                                        f"{self.learned_min_force[force_finger]:.2f} N"
                                    )

                            self.searching_minimum[force_finger] = False

                            source_names = ",".joing(
                                self.sensor_names[index]
                                for index
                                in active_slip_sources
                            )


                            self.get_logger().warning(
                                f"Slip affecting: "
                                f"{self.sensor_names[force_finger]} | "
                                f"Source(s): "
                                f"{source_names} | "
                                f"Measured force: "
                                f"{measured_force:.2f} N | "
                                f"Target: "
                                f"{self.target_force[force_finger]:.2f} N"
                            )

                        if relevant_slip:

                            self.control_slip_active[force_finger] = True

                            self.last_slip_time[force_finger] = current_time

                            time_since_increase = (
                                current_time - self.last_increase_time[force_finger]
                            ) 

                            if (time_since_increase >= self.increase_cooldown):

                                previous_target = (self.target_force[force_finger])

                                self.target_froce[force_finger] = min(self.max_target_force, self.target_force[force_finger])

                                self.last_increase_time[force_finger] = current_time

                                if (self.target_force[force_finger] > previous_target):

                                    self.get_logger().info(
                                        f"Increasing "
                                        f"{self.sensor_names[force_finger]} "
                                    f"target force: "
                                    f"{previous_target:.2f} N "
                                    f"-> "
                                    f"{self.target_force[force_finger]:.2f} N"
                                    )






                            # Slip Active


                            else:

                                if self.control_slip_active[force_finger]:

                                    self.control_slip_active[force_finger] = False
                                    self.last_slip_time[force_finger] = current_time

                                    self.get_logger().info(
                                        f"Slip  no longer affecting "
                                        f"{self.sensor_names[force_finger]} | "
                                        f"Measured force: "
                                        f"{measured_force:.2f} N | "
                                        f"Target: "
                                        f"{self.target_force[force_finger]:.2f} N | "
                                        f"Learned minimum "
                                        f"{self.learned_min_force[force_finger]:.2f} N"
                                    ) 

                                time_since_slip = (
                                    current_time - self.last_slip_time[force_finger]
                                )

                                time_since_decrease = (
                                    current_time - self.last_decrease_time[force_finger]
                                )

                                if (time_since_slip >= self.release_delay and time_since_decrease >= self.decrease_cooldown):

                                    previous_target = self.target_force[force_finger]

                                    minimum_target = self.learned_min_force[force_finger]

                                    self.target_force[force_finger] = max(minimum_target, self.target_force[force_finger] - self.force_decrement)

                                    self.last_decrease_time[force_finger] = current_time

                                    if self.target_force[force_finger] < previous_target:

                                        self.searching_minimum[force_finger] = True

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