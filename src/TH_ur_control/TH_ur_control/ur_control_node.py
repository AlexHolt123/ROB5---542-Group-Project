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
        self.motion_type = None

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
                raise RuntimeError(f"Could not disconnect control: {error}") from error

        if self.rtde_r is not None:
            try:
                self.rtde_r.disconnect()
            except Exception as error:
                raise RuntimeError(f"Could not disconnect receive: {error}") from error

        self.rtde_c = None
        self.rtde_r = None
        self.robot_ip = None
        self.motion_type = None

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
        if self.motion_type == "L":
            return self.rtde_c.stopL(1.0)
        if self.motion_type == "J":
            return self.rtde_c.stopJ(1.0)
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
        
        self.motion_type = "L"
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
        
        self.motion_type = "J"
        return self.rtde_c.moveJ(joint_positions, speed, acceleration, asynchronous)


class UI_to_UR(Node):
    """ROS 2 adapter for the robot-independent URControl class."""

    def __init__(self):
        super().__init__("ur_control_node")
        self.robot = URControl()
        self.tcp_pub = self.create_publisher(Float64MultiArray, "/ur/tcp_pose", 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, "/ur/joint_positions", 10)
        self.status_pub = self.create_publisher(String, "/ur/status", 10)
        self.result_pub = self.create_publisher(String, "/ur/command_result", 10)
        self.create_timer(0.1, self.publish_state)
        self.create_subscription(String, "/ur/robot_ip", self.robot_ip_callback, 10)
        self.create_subscription(Empty, "/ur/disconnect", self.disconnect_callback, 10)
        self.create_subscription(Empty, "/ur/stop", self.stop_callback, 10)
        self.create_subscription(Empty, "/ur/resume_control", self.resume_callback, 10)
        self.get_logger().info("UR control node started. Waiting for /ur/robot_ip.")
        self.create_subscription(Float64MultiArray, "/ur/moveL_command", self.move_l_callback, 10)
        self.create_subscription(Float64MultiArray, "/ur/moveJ_command", self.move_j_callback, 10)

    def robot_status(self):
        r, c = self.robot.rtde_r, self.robot.rtde_c
        if r is None and c is None:
            return "DISCONNECTED"
        if not (r is not None and r.isConnected()):
            return "NOT_READY: RTDE Receive disconnected"
        if r.getRobotMode() != 7 or r.getSafetyMode() not in (1, 2):
            return "NOT_READY: robot mode or safety mode"
        if not (c is not None and c.isConnected()):
            return "NOT_READY: RTDE Control disconnected"
        if not c.isProgramRunning():
            return "TEACHING"
        if self.robot.motion_type is not None:
            if c.getAsyncOperationProgress() >= 0:
                return "MOVING"
            self.robot.motion_type = None
        return "READY"

    def publish_state(self):
        try:
            r = self.robot.rtde_r
            if r is not None and r.isConnected():
                self.tcp_pub.publish(Float64MultiArray(data=list(r.getActualTCPPose())))
                self.joint_pub.publish(Float64MultiArray(data=list(r.getActualQ())))
            self.status_pub.publish(String(data=self.robot_status()))
        except Exception as error:
            self.status_pub.publish(String(data=f"NOT_READY: {error}"))

    def resume_callback(self, message):
        try:
            if self.robot_status() != "TEACHING":
                raise RuntimeError("Resume requires TEACHING status")
            r, c = self.robot.rtde_r, self.robot.rtde_c
            if any(abs(v) > 0.01 for v in r.getActualQd()):
                raise RuntimeError("Robot must be stationary before resuming control")
            if not c.reuploadScript():
                raise RuntimeError("RTDE script upload failed")
            self.robot.motion_type = None
            self.result_pub.publish(String(data="Control script uploaded; waiting for READY"))
        except Exception as error:
            self.result_pub.publish(String(data=f"Resume failed: {error}"))
            self.get_logger().error(f"Resume failed: {error}")
        self.publish_state()

    def robot_ip_callback(self, message):
        robot_ip = message.data.strip()
        try:
            if self.robot.rtde_c is not None or self.robot.rtde_r is not None:
                raise RuntimeError("Disconnect the current robot before connecting again")
            self.robot.connect(robot_ip)
            self.get_logger().info(f"Connected to UR robot at {robot_ip}.")
        except Exception as error:
            self.result_pub.publish(String(data=f"Connection failed: {error}"))
            self.get_logger().error(f"Could not connect to UR robot at {robot_ip}: {error}")

    def disconnect_callback(self, message):
        try:
            if self.robot.rtde_c is not None and self.robot.stop_robot() is False:
                raise RuntimeError("Stop rejected by RTDE; connection retained")
            self.robot.disconnect()
            self.status_pub.publish(String(data="DISCONNECTED"))
            self.result_pub.publish(String(data="Disconnected from robot"))
        except Exception as error:
            self.result_pub.publish(String(data=f"Disconnect failed: {error}"))
            self.get_logger().error(f"Disconnect failed: {error}")

    def stop_callback(self, message):
        try:
            if self.robot.stop_robot() is False:
                raise RuntimeError("Stop rejected by RTDE")
            self.result_pub.publish(String(data="Stop command processed"))
            self.get_logger().info("Stop command processed.")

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
            if not (0 < speed_override <= 1 and 0 < acceleration_override <= 1):
                raise ValueError("Overrides must be in (0, 1]")
            r, c = self.robot.rtde_r, self.robot.rtde_c
            if self.robot_status() != "READY":
                raise RuntimeError("Robot not ready")
            speed = MAX_LINEAR_VELOCITY * speed_override
            acceleration = MAX_LINEAR_ACCELERATION * acceleration_override
            success = self.robot.move_l(position, speed=speed, acceleration=acceleration, asynchronous=True)
            if not success:
                raise RuntimeError("moveL was rejected by RTDE.")
            self.result_pub.publish(String(data="moveL accepted (not completion)"))
            self.get_logger().info(f"moveL command sent: position={position}, "f"speed={speed}, acceleration={acceleration}")
        except (RuntimeError, TypeError, ValueError) as error:
            self.result_pub.publish(String(data=f"moveL rejected: {error}"))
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
            if not (0 < speed_override <= 1 and 0 < acceleration_override <= 1):
                raise ValueError("Overrides must be in (0, 1]")
            r, c = self.robot.rtde_r, self.robot.rtde_c
            if self.robot_status() != "READY":
                raise RuntimeError("Robot not ready")
            speed = MAX_JOINT_VELOCITY * speed_override
            acceleration = MAX_JOINT_ACCELERATION * acceleration_override
            success = self.robot.move_j(joint_positions, speed=speed, acceleration=acceleration, asynchronous=True)
            if not success:
                raise RuntimeError("moveJ was rejected by RTDE.")
            self.result_pub.publish(String(data="moveJ accepted (not completion)"))
            self.get_logger().info(f"moveJ command sent: joints={joint_positions}, "f"speed={speed}, acceleration={acceleration}")
        except (RuntimeError, TypeError, ValueError) as error:
            self.result_pub.publish(String(data=f"moveJ rejected: {error}"))
            self.get_logger().error(f"Could not execute moveJ: {error}")

    def destroy_node(self):
        if self.robot is not None:
            try:
                self.robot.stop_robot()
            except Exception as error:
                print(f"Warning: could not stop robot: {error}")

            try:
                self.robot.disconnect()
            except Exception as error:
                self.get_logger().error(f"Shutdown disconnect failed: {error}")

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
        if rclpy.ok():
            rclpy.shutdown()