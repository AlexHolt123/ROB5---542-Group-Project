import numpy as np
import ipaddress
from rtde_control import RTDEControlInterface as RTDEControl
from rtde_receive import RTDEReceiveInterface as RTDEReceive

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String, Float64MultiArray

MAX_LINEAR_VELOCITY = 0.25 # m/s
MAX_LINEAR_ACCELERATION = 0.5 # m/s²
MAX_JOINT_VELOCITY = 1.0 # rad/s
MAX_JOINT_ACCELERATION = 1.0 # rad/s²

class URControl:
    def __init__(self):
        self.rtde_c = None
        self.rtde_r = None
        self.robot_ip = None

    def connect(self, robot_ip):
        """Connect to the UR robot using RTDE."""
        # Validate the IP address
        try:
            ipaddress.ip_address(robot_ip)
        except ValueError as error:
            raise ValueError(f"Invalid IP-address: {robot_ip}") from error

        # Create RTDE connections
        try:
            rtde_c = RTDEControl(robot_ip)
            rtde_r = RTDEReceive(robot_ip)
        except Exception as error:
            raise RuntimeError(f"Failed to create RTDE connections: {error}") from error

        self.robot_ip = robot_ip
        self.rtde_c = rtde_c
        self.rtde_r = rtde_r

    def disconnect(self):
        """Disconnect from the UR robot."""
        if self.rtde_c is not None:
            try:
                self.rtde_c.disconnect()
            except Exception as error:
                print(f"Warning: could not disconnect control: {error}")

        if self.rtde_r is not None:
            try:
                self.rtde_r.disconnect()
            except Exception as error:
                print(f"Warning: could not disconnect receive: {error}")

        self.rtde_c = None
        self.rtde_r = None
        self.robot_ip = None

    def get_current_position(self):
        """Get the current position of the robot's tool center point (TCP)."""
        if self.rtde_r is None:
            raise RuntimeError("RTDEReceive interface is not initialized. Call connect() first.")
        return self.rtde_r.getActualTCPPose()

    def get_current_joint_positions(self):
        """Get the current joint positions of the robot."""
        if self.rtde_r is None:
            raise RuntimeError("RTDEReceive interface is not initialized. Call connect() first.")
        return self.rtde_r.getActualQ()

    def stop_robot(self):
        """Stop the robot's motion."""
        if self.rtde_c is None:
            raise RuntimeError("RTDEControl interface is not initialized. Call connect() first.")
        self.jog_stop()
        self.rtde_c.stopL(1.0)
        self.rtde_c.stopJ(1.0)
        return True

    def move_l(self, position, speed, acceleration, asynchronous=False):
        """Move the robot linearly to a specified position."""
        if self.rtde_c is None:
            raise RuntimeError("RTDEControl interface is not initialized. Call connect() first.")

        if not isinstance(position, (list, tuple, np.ndarray)):
            raise TypeError("TCP position must be a list, tuple or numpy array.")
        if len(position) != 6:
            raise ValueError("TCP position must contain exactly 6 values: (x, y, z, rx, ry, rz)")

        for value in position:
            if not isinstance(value, (int, float)):
                raise ValueError("All position values must be numeric (int or float).")
            if not np.isfinite(value):
                raise ValueError("All position values must be finite numbers.")

        if speed <= 0 or acceleration <= 0:
            raise ValueError("Speed and acceleration must be positive values.")
        
        return self.rtde_c.moveL(position, speed, acceleration, asynchronous)

    def move_j(self, joint_positions, speed, acceleration, asynchronous=False):
        """Move the robot to specified joint positions."""
        if self.rtde_c is None:
            raise RuntimeError("RTDEControl interface is not initialized. Call connect() first.")

        if not isinstance(joint_positions, (list, tuple, np.ndarray)):
            raise TypeError("Joint positions must be a list, tuple or numpy array.")
        if len(joint_positions) != 6:
            raise ValueError("Joint positions must contain exactly 6 values: (q1, q2, q3, q4, q5, q6)")
        
        for value in joint_positions:
            if not isinstance(value, (int, float)):
                raise ValueError("All joint position values must be numeric (int or float).")
            if not np.isfinite(value):
                raise ValueError("All joint position values must be finite numbers.")
        
        if speed <= 0 or acceleration <= 0:
            raise ValueError("Speed and acceleration must be positive values.")
        
        return self.rtde_c.moveJ(joint_positions, speed, acceleration, asynchronous)

    def jog_start(self, speed_vector):
        """Start jogging of the robot in a specified direction."""
        if self.rtde_c is None:
            raise RuntimeError("RTDEControl interface is not initialized. Call connect() first.")

        if not isinstance(speed_vector, (list, tuple, np.ndarray)):
            raise TypeError("Speed vector must be a list, tuple or numpy array.")
        if len(speed_vector) != 6:
            raise ValueError("Speed vector must contain exactly 6 values: (vx, vy, vz, wx, wy, wz)")

        for value in speed_vector:
            if not isinstance(value, (int, float)):
                raise ValueError("All speed vector values must be numeric (int or float).")
            if not np.isfinite(value):
                raise ValueError("All speed vector values must be finite numbers.")

        return self.rtde_c.jogStart(speed_vector)

    def jog_stop(self):
        """Stop jogging of the robot."""
        if self.rtde_c is None:
            raise RuntimeError("RTDEControl interface is not initialized. Call connect() first.")
        return self.rtde_c.jogStop()


class UI_to_UR(Node):
    """ROS 2 adapter for the robot-independent URControl class."""

    def __init__(self):
        super().__init__("ur_control_node")
        self.robot = URControl()
        self.create_subscription(String, "/ur/robot_ip", self.robot_ip_callback, 10)
        self.create_subscription(Empty, "/ur/stop", self.stop_callback, 10)
        self.get_logger().info("UR control node started. Waiting for /ur/robot_ip.")
        self.create_subscription(Float64MultiArray, "/ur/moveL_command", self.move_l_callback, 10)
        self.create_subscription(Float64MultiArray, "/ur/moveJ_command", self.move_j_callback, 10)
        self.create_subscription(Float64MultiArray, "/ur/jog_command", self.jog_callback, 10)

    def robot_ip_callback(self, message):
        robot_ip = message.data.strip()
        try:
            if self.robot.rtde_c is not None or self.robot.rtde_r is not None:
                self.robot.disconnect()
            self.robot.connect(robot_ip)
            self.get_logger().info(f"Connected to UR robot at {robot_ip}.")
        except Exception as error:
            self.get_logger().error(f"Could not connect to UR robot at {robot_ip}: {error}")

    def stop_callback(self, message):
        try:
            self.robot.stop_robot()
            self.get_logger().info("Jog and robot stopped.")

        except RuntimeError as error:
            self.get_logger().error(f"Could not stop the UR robot: {error}")

    def move_l_callback(self, message):
        try:
            if len(message.data) != 8:
                raise ValueError("moveL requires 8 values: [x, y, z, rx, ry, rz, speed, acceleration]")

            position = [float(value) for value in message.data[:6]]
            speed_override = float(message.data[6])
            acceleration_override = float(message.data[7])
        except (TypeError, ValueError) as error:
            self.get_logger().error(f"Invalid moveL message: {error}")
            return

        try:
            speed = MAX_LINEAR_VELOCITY * speed_override
            acceleration = MAX_LINEAR_ACCELERATION * acceleration_override
            success = self.robot.move_l(position, speed=speed, acceleration=acceleration, asynchronous=True)
            if not success:
                raise RuntimeError("moveL was rejected by RTDE.")
            self.get_logger().info(f"moveL command sent: position={position}, "f"speed={speed}, acceleration={acceleration}")
        except (RuntimeError, TypeError, ValueError) as error:
            self.get_logger().error(f"Could not execute moveL: {error}")
        
    def move_j_callback(self, message):
        try:
            if len(message.data) != 8:
                raise ValueError("moveJ requires 8 values: [J1, J2, J3, J4, J5, J6, speed, acceleration]")

            joint_positions = [float(value) for value in message.data[:6]]
            speed_override = float(message.data[6])
            acceleration_override = float(message.data[7])
        except (TypeError, ValueError) as error:
            self.get_logger().error(f"Invalid moveJ message: {error}")
            return

        try:
            speed = MAX_JOINT_VELOCITY * speed_override
            acceleration = MAX_JOINT_ACCELERATION * acceleration_override
            success = self.robot.move_j(joint_positions, speed=speed, acceleration=acceleration, asynchronous=True)
            if not success:
                raise RuntimeError("moveJ was rejected by RTDE.")
            self.get_logger().info(f"moveJ command sent: joints={joint_positions}, "f"speed={speed}, acceleration={acceleration}")
        except (RuntimeError, TypeError, ValueError) as error:
            self.get_logger().error(f"Could not execute moveJ: {error}")

    def jog_callback(self, message):
        try:
            if len(message.data) != 6:
                raise ValueError("jog requires 6 values: [vx, vy, vz, wx, wy, wz]")

            speed_vector = [float(value) for value in message.data]

        except (TypeError, ValueError) as error:
            self.get_logger().error(f"Invalid jog message: {error}")
            return

        try:
            success = self.robot.jog_start(speed_vector)
            if not success:
                raise RuntimeError("jogStart was rejected by RTDE.")
            self.get_logger().info(f"Jog started: speed_vector={speed_vector}")

        except (RuntimeError, TypeError, ValueError) as error:
            self.get_logger().error(f"Could not start jog: {error}")

    def destroy_node(self):
        if self.robot is not None:
            try:
                self.robot.stop_robot()
            except Exception as error:
                print(f"Warning: could not stop robot: {error}")

            self.robot.disconnect()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UI_to_UR()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()