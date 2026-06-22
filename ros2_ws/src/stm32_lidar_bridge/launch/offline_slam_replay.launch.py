import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bridge_share = get_package_share_directory("stm32_lidar_bridge")
    description_share = get_package_share_directory("stm32_lidar_description")
    with open(os.path.join(description_share, "urdf", "robot.urdf"), encoding="utf-8") as urdf:
        robot_description = urdf.read()

    return LaunchDescription([
        DeclareLaunchArgument("csv_path"),
        DeclareLaunchArgument("rate", default_value="10.0"),
        DeclareLaunchArgument("range_max", default_value="6.0"),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        # ponytail: fixed pose is enough for a single stationary replay; add recorded odometry for motion.
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            arguments=["0", "0", "0", "0", "0", "0", "odom", "base_link"],
        ),
        Node(
            package="slam_toolbox", executable="async_slam_toolbox_node",
            name="slam_toolbox", output="screen",
            parameters=[os.path.join(bridge_share, "config", "slam_toolbox.yaml")],
        ),
        Node(
            package="stm32_lidar_bridge", executable="replay_scan_csv.py",
            arguments=[LaunchConfiguration("csv_path"), "--topic", "/scan", "--frame-id", "laser",
                       "--rate", LaunchConfiguration("rate"), "--range-max", LaunchConfiguration("range_max"),
                       "--startup-delay", "2", "--once"],
            output="screen",
        ),
    ])
