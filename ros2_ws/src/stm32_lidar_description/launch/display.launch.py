import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    description_share = get_package_share_directory("stm32_lidar_description")
    urdf_file = os.path.join(description_share, "urdf", "robot.urdf")

    with open(urdf_file, "r", encoding="utf-8") as urdf:
        robot_description = urdf.read()

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
        ),
    ])
