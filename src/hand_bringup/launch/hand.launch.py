# =============================================================================
# ORIGIN: NEW
#   Nothing from the old project (it had no ROS). Starts the nodes from
#   TH_raspberry_pi, TH_sensor_input, TH_tactile_control, hand_driver and
#   hand_ui with one command.
# =============================================================================
"""Start the whole tactile hand system.

    ros2 launch hand_bringup hand.launch.py                       # all simulated
    ros2 launch hand_bringup hand.launch.py sensors:=real         # real sensors, simulated motors
    ros2 launch hand_bringup hand.launch.py sensors:=real motors:=real   # everything real
    ros2 launch hand_bringup hand.launch.py ui:=false             # without the window

Arguments
    sensors  sim  -> tactile_sim_node (fake force/slip from the finger positions)
             real -> pico_serial_node + tactile_processing_node (Pico on /dev/ttyACM0)
    motors   sim  -> hand_driver_node with sim:=true (no Dynamixel motors needed)
             real -> hand_driver_node talking to the motors (settings from driver_params)
    ui       true/false -> hand_ui_node
    driver_params  YAML file for hand_driver_node
                   (default: hand_driver/config/hand_driver.yaml)

Always started: grasp_control_node and force_controller_node (TH_tactile_control).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    sensors = LaunchConfiguration("sensors").perform(context).lower()
    motors = LaunchConfiguration("motors").perform(context).lower()
    ui = LaunchConfiguration("ui").perform(context).lower() in ("true", "1", "yes")
    driver_params = LaunchConfiguration("driver_params").perform(context)

    for name, value in (("sensors", sensors), ("motors", motors)):
        if value not in ("sim", "real"):
            raise RuntimeError(f"{name}:={value} is not valid, use {name}:=sim or {name}:=real")

    actions = [LogInfo(msg=f"Tactile hand: sensors={sensors}, motors={motors}, ui={ui}")]

    # 1. Sensors -> /tactile/force, /tactile/slip_magnitude
    if sensors == "real":
        actions += [
            Node(package="TH_raspberry_pi", executable="pico_serial_node",
                 name="pico_serial_node", output="screen"),
            Node(package="TH_sensor_input", executable="tactile_processing_node",
                 name="tactile_processing_node", output="screen"),
        ]
    else:
        actions.append(
            Node(package="hand_driver", executable="tactile_sim_node",
                 name="tactile_sim_node", output="screen"))

    # 2. Tactile controller -> /tactile/target_force, /tactile/actuator_command
    actions += [
        Node(package="TH_tactile_control", executable="grasp_control_node",
             name="grasp_control_node", output="screen"),
        Node(package="TH_tactile_control", executable="force_controller_node",
             name="force_controller_node", output="screen"),
    ]

    # 3. Motors. The YAML file is loaded first, then sim is set from 'motors',
    #    so the launch argument always wins over the file.
    actions.append(
        Node(package="hand_driver", executable="hand_driver_node",
             name="hand_driver_node", output="screen",
             parameters=[driver_params, {"sim": motors == "sim"}]))

    # 4. Window. The "Simulate slip" button only makes sense with sim sensors.
    if ui:
        actions.append(
            Node(package="hand_ui", executable="hand_ui_node",
                 name="hand_ui_node", output="screen",
                 parameters=[{"show_sim_tools": sensors == "sim"}]))

    if LaunchConfiguration("ur").perform(context).lower() in ("true", "1", "yes"):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("TH_ur_control"),
                         "launch", "ur.launch.py"))))

    return actions


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("hand_driver"), "config", "hand_driver.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("sensors", default_value="sim",
                              description="sim or real tactile sensors"),
        DeclareLaunchArgument("motors", default_value="sim",
                              description="sim or real Dynamixel motors"),
        DeclareLaunchArgument("ui", default_value="true",
                              description="start the hand_ui window"),
        DeclareLaunchArgument("driver_params", default_value=default_params,
                              description="parameter file for hand_driver_node"),
        DeclareLaunchArgument("ur", default_value="true",
                              description="start UR control node"),
        OpaqueFunction(function=_nodes),
    ])
