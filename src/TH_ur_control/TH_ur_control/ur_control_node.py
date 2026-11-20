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
        rtde_c = RTDEControl(robot_ip)
        rtde_r = RTDEReceive(robot_ip)

        self.robot_ip = robot_ip
        self.rtde_c = rtde_c
        self.rtde_r = rtde_r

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