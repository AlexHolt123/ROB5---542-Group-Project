import numpy as np
from rtde_control import RTDEControlInterface as RTDEControl
from rtde_receive import RTDEReceiveInterface as RTDEReceive

robot_ip = "192.168.56.101"

rtde_c = RTDEControl(robot_ip)
rtde_r = RTDEReceive(robot_ip)

