"""Start the simulator and the patrol controller together.

    ros2 launch patrol_robot patrol.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("patrol_robot"), "config", "patrol.yaml")
    return LaunchDescription([
        Node(package="patrol_robot", executable="sim_node", name="sim_node",
             parameters=[params], output="screen"),
        Node(package="patrol_robot", executable="patrol_node", name="patrol_node",
             parameters=[params], output="screen"),
    ])
