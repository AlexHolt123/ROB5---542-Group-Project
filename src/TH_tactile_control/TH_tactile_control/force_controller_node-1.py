
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from std_msgs.msg import Int32
from std_msgs.msg import Int32MultiArray


class ForceControllerNode(Node): 

    THUMB = 0
    INDEX = 1

    def __init__(self):

        super().__init__("force_controller_node")

        #Finger Order

        self.sensor_names = [
            "Thumb",
            "Index",
            "Middle",
            "Ring",
            "Pinky"
        ]


        #Controller Settings

        #We are using a P-Controller 

        self.kp = 0.4

        self.force_deadband = 0.05

        self.max_command = 1.0

        # The thumb follows force-feedback fingers but needs less travel to
        # keep the pinch cable aligned.
        self.thumb_command_scale = float(
            self.declare_parameter("thumb_command_scale", 0.1).value
        )
        self.thumb_command_scale = max(
            0.0,
            min(1.0, self.thumb_command_scale),
        )
        self.thumb_alignment_gain = float(
            self.declare_parameter("thumb_alignment_gain", 2.0).value
        )
        self.thumb_alignment_limit = float(
            self.declare_parameter("thumb_alignment_limit", 0.15).value
        )
        self.thumb_alignment_gain = max(0.0, self.thumb_alignment_gain)
        self.thumb_alignment_limit = max(0.0, self.thumb_alignment_limit)

        #Input Watchdog

        self.watchdog_timeout = 0.25

        # ROB5 hand_ui CHANGE: Force Dropout
        # While grasp_control_node reports a force dropout for a finger
        # (/tactile/force_dropout), its FSR reads ~0, so the force error
        # would be meaningless and the P-controller would squeeze harder and
        # harder. Instead the command is 0 (the finger holds its position).
        # Slip still raises the target force in grasp_control_node; each
        # raise during a dropout gives one short closing step here instead:
        # command dropout_step_command for dropout_step_time seconds
        # (hand_driver: goal += command x force_speed x time, i.e. about
        # 0.5 x 0.5 x 0.1 = 0.025 of the finger's travel per step), at most
        # dropout_max_steps per dropout. The motor current limit
        # (force_torque_nm) still caps how hard the finger can press.
        self.dropout_step_command = float(
            self.declare_parameter("dropout_step_command", 0.5).value
        )
        self.dropout_step_time = float(
            self.declare_parameter("dropout_step_time", 0.10).value
        )
        self.dropout_max_steps = int(
            self.declare_parameter("dropout_max_steps", 5).value
        )

        #Latest Input Values

        self.latest_target_force = None
        self.latest_measured_force = None
        self.last_target_time = None
        self.last_force_time = None
        self.latest_joint_positions = None
        self.latest_finger_states = None
        self.grasp_mode = 1
        self.thumb_alignment_reference = None

        # ROB5 hand_ui CHANGE: force dropout state per finger
        self.force_dropout = [0, 0, 0, 0, 0]
        self.previous_target = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.step_until = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.steps_taken = [0, 0, 0, 0, 0]

        #Output Values


        self.force_error = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]


        self.actuator_command = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        ]


        #ROS2 Subcribers

        self.target_subscription = (
            self.create_subscription(
                Float32MultiArray,
                "/tactile/target_force",
                self.target_callback,
                qos_profile_sensor_data
            )
        )


        # ROB5 hand_ui CHANGE: was "/tactile/force". grasp_control_node
        # publishes the force each finger should be controlled with (in Cable
        # Pinch both thumb and index use the index FSR, see force_source).
        self.force_subscription = (
            self.create_subscription(
                Float32MultiArray,
                "/tactile/grasp_force",
                self.force_callback,
                qos_profile_sensor_data
            )
        )

        self.joint_subscription = self.create_subscription(
            JointState,
            "/hand/joint_states",
            self.joint_callback,
            10,
        )

        self.state_subscription = self.create_subscription(
            Int32MultiArray,
            "/hand/finger_state",
            self.state_callback,
            10,
        )

        self.mode_subscription = self.create_subscription(
            Int32,
            "/tactile/grasp_mode",
            self.mode_callback,
            10,
        )

        # ROB5 hand_ui CHANGE
        self.dropout_subscription = self.create_subscription(
            Int32MultiArray,
            "/tactile/force_dropout",
            self.dropout_callback,
            10,
        )

        #ROS2 Publishers

        self.command_publisher = (
            self.create_publisher(
                Float32MultiArray,
                "/tactile/actuator_command",
                10
            )
        )


        self.error_publisher = (
            self.create_publisher(
                Float32MultiArray,
                "/tactile/force_error",
                10
            )
        )

        #Control Loop

        self.control_frequency = 50.0

        self.control_timer = (
            self.create_timer(
                1.0 / self.control_frequency, self.control_loop
            )
        )


        self.last_debug_time = 0.0

        self.debug_interval = 0.50


        self.get_logger().info(
            "Closed-loop force controller started."
        )

    #Target Callback 

    def target_callback(self, msg):

        if len(msg.data) != 5:

            self.get_logger().warning(
                f"Expected 5 target force values, "
                f"received {len(msg.data)}"
            )

            return


        self.latest_target_force = list(
            msg.data
        )


        self.last_target_time = (
            self.get_clock()
            .now()
            .nanoseconds
            / 1_000_000_000.0
        )

    #Force Callback

    def force_callback(self, msg):

        if len(msg.data) != 5:

            self.get_logger().warning(
                f"Expected 5 measured force values, "
                f"received {len(msg.data)}"
            )

            return


        self.latest_measured_force = list(
            msg.data
        )


        self.last_force_time = (
            self.get_clock()
            .now()
            .nanoseconds
            / 1_000_000_000.0
        )

    def joint_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if "thumb_flexion" in positions and "finger_0" in positions:
            self.latest_joint_positions = positions

    def state_callback(self, msg):
        if len(msg.data) == 5:
            self.latest_finger_states = list(msg.data)

    def dropout_callback(self, msg):
        if len(msg.data) == 5:
            self.force_dropout = list(msg.data)

    def mode_callback(self, msg):
        self.grasp_mode = int(msg.data)
        if self.grasp_mode != 1:
            self.thumb_alignment_reference = None

    #Clamp

    def clamp(self, value, minimum, maximum):

        return max(minimum, min(maximum, value))

    #Control Loop

    def control_loop(self):

        current_time = (
            self.get_clock()
            .now()
            .nanoseconds
            / 1_000_000_000.0
        )

        #Wait for Input Data

        if self.latest_target_force is None:
            return

        if self.latest_measured_force is None:
            return

        #Watchdog


        if self.last_target_time is None:
            return

        if self.last_force_time is None:
            return


        target_age = (
            current_time
            - self.last_target_time
        )


        force_age = (
            current_time
            - self.last_force_time
        )


        if (
            target_age > self.watchdog_timeout
            or
            force_age > self.watchdog_timeout
        ):

            self.actuator_command = [
                0.0,
                0.0,
                0.0,
                0.0,
                0.0
            ]


            self.publish_outputs()

            return


        #Force Control


        commands = [0.0] * 5

        for i in range(5):

            if i == self.THUMB:
                # The thumb has no force-feedback measurement.
                self.force_error[i] = 0.0
                continue

            target_force = (
                self.latest_target_force[i]
            )

            measured_force = (
                self.latest_measured_force[i]
            )

            #No Active Grasp

            if target_force <= 0.0:

                self.force_error[i] = 0.0

                commands[i] = 0.0

                # ROB5 hand_ui CHANGE
                self.previous_target[i] = 0.0
                self.steps_taken[i] = 0
                self.step_until[i] = 0.0

                continue

            # ROB5 hand_ui CHANGE: Force Dropout (see __init__)
            target_raised = (
                target_force > self.previous_target[i] + 1e-6
                and self.previous_target[i] > 0.0
            )
            self.previous_target[i] = target_force

            if self.force_dropout[i]:

                self.force_error[i] = 0.0

                if (
                    target_raised
                    and self.steps_taken[i] < self.dropout_max_steps
                ):
                    self.steps_taken[i] += 1
                    self.step_until[i] = (
                        current_time + self.dropout_step_time
                    )
                    self.get_logger().info(
                        f"{self.sensor_names[i]}: slip during force "
                        f"dropout -> closing step "
                        f"{self.steps_taken[i]}/{self.dropout_max_steps}"
                    )

                commands[i] = (
                    self.dropout_step_command
                    if current_time < self.step_until[i]
                    else 0.0
                )

                continue

            self.steps_taken[i] = 0
            self.step_until[i] = 0.0

            #Force Error

            error = (
                target_force
                - measured_force
            )


            self.force_error[i] = (
                error
            )

            #Deadband

            if (
                abs(error)
                <= self.force_deadband
            ):

                command = 0.0

            #Proportional Control

            else:

                command= (self.kp * error)

            #Command Saturation

            command = self.clamp(
                command,
                -self.max_command,
                self.max_command
            )


            commands[i] = (
                command
            )

        # The thumb has no force sensor. It follows the strongest active
        # force-feedback command; its piezo signal is handled by the grasp
        # controller as a slip source.
        if self.latest_target_force[self.THUMB] > 0.0:
            feedback_commands = [
                commands[i]
                for i in range(1, 5)
                if self.latest_target_force[i] > 0.0
            ]
            if feedback_commands:
                reference_command = (
                    max(feedback_commands)
                    if max(feedback_commands) > 0.0
                    else min(feedback_commands)
                )
                commands[self.THUMB] = (
                    reference_command * self.thumb_command_scale
                )
                if self.grasp_mode == 1:
                    commands[self.THUMB] += self.alignment_correction()
                commands[self.THUMB] = self.clamp(
                    commands[self.THUMB],
                    -self.max_command,
                    self.max_command,
                )

        self.actuator_command = commands

        #Publish

        self.publish_outputs()

    def alignment_correction(self):
        """Return a bounded thumb correction for active pinch alignment."""
        if self.latest_joint_positions is None:
            self.thumb_alignment_reference = None
            return 0.0

        if self.grasp_mode != 1:
            self.thumb_alignment_reference = None
            return 0.0

        if self.latest_finger_states is None:
            self.thumb_alignment_reference = None
            return 0.0

        index_state = self.latest_finger_states[self.INDEX]
        if index_state not in (1, 2):
            self.thumb_alignment_reference = None
            return 0.0

        thumb_position = self.latest_joint_positions["thumb_flexion"]
        index_position = self.latest_joint_positions["finger_0"]

        if self.thumb_alignment_reference is None:
            self.thumb_alignment_reference = (
                thumb_position,
                index_position,
            )
            return 0.0

        thumb_start, index_start = self.thumb_alignment_reference
        desired_thumb = (
            thumb_start
            + self.thumb_command_scale * (index_position - index_start)
        )
        error = desired_thumb - thumb_position
        correction = self.thumb_alignment_gain * error
        return self.clamp(
            correction,
            -self.thumb_alignment_limit,
            self.thumb_alignment_limit,
        )

        #Debug

        if (
            current_time
            - self.last_debug_time
            >= self.debug_interval
        ):

            self.last_debug_time = (
                current_time
            )

            for i in range(5):


                target = (
                    self.latest_target_force[i]
                )

                measured = (
                    self.latest_measured_force[i]
                )

                error = (
                    self.force_error[i]
                )

                command = (
                    self.actuator_command[i]
                )


                if target > 0.0:

                    self.get_logger().info(
                        f"{self.sensor_names[i]} | "
                        f"Target: {target:.2f} N | "
                        f"Measured: {measured:.2f} N | "
                        f"Error: {error:+.2f} N | "
                        f"Command: {command:+.2f}"
                    )

    #Publish Outputs

    def publish_outputs(self):

        #Actuator Command

        command_message = (
            Float32MultiArray()
        )


        command_message.data = [
            float(value)
            for value
            in self.actuator_command
        ]


        self.command_publisher.publish(
            command_message
        )

        #Force Error

        error_message = (
            Float32MultiArray()
        )


        error_message.data = [
            float(value)
            for value
            in self.force_error
        ]


        self.error_publisher.publish(
            error_message
        )


#Main

def main(args=None):

    rclpy.init(args=args)

    node = ForceControllerNode()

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




            
