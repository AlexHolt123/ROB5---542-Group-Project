from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='TH_ur_control', executable='ur_control_node',
             name='ur_control_node', output='screen'),
    ])
