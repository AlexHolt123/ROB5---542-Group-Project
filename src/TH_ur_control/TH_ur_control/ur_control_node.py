import numpy as np
import ipaddress
from rtde_control import RTDEControlInterface as RTDEControl
from rtde_receive import RTDEReceiveInterface as RTDEReceive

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
                self.rtde_c.jogStop()
                self.rtde_c.stopL(1.0)
                self.rtde_c.stopJ(1.0)
            except Exception as error:
                print(f"Warning: could not stop robot before disconnect: {error}")
            finally:
                self.rtde_c.disconnect()

        if self.rtde_r is not None:
            self.rtde_r.disconnect()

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
        self.rtde_c.jogStop()
        self.rtde_c.stopL(1.0)
        self.rtde_c.stopJ(1.0)
        return True

    def move_l(self, position, speed=0.25, acceleration=0.5, asynchronous=False):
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

    def move_j(self, joint_positions, speed=0.25, acceleration=0.5, asynchronous=False):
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