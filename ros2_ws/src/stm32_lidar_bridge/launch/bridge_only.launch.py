from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("esp8266_ip", default_value="192.168.0.200"),
        DeclareLaunchArgument("esp8266_port", default_value="8080"),
        DeclareLaunchArgument("scan_angle_invert", default_value="true"),
        DeclareLaunchArgument("scan_angle_offset_deg", default_value="0.0"),
        DeclareLaunchArgument("scan_deskew_enabled", default_value="true"),
        DeclareLaunchArgument("scan_deskew_max_correction_deg", default_value="45.0"),
        DeclareLaunchArgument("odom_yaw_sign", default_value="-1.0"),
        DeclareLaunchArgument("odom_yaw_offset_deg", default_value="0.0"),

        Node(
            package="stm32_lidar_bridge",
            executable="stm32_tcp_bridge_node",
            name="stm32_bridge",
            output="screen",
            parameters=[{
                "esp8266_ip": LaunchConfiguration("esp8266_ip"),
                "esp8266_port": ParameterValue(LaunchConfiguration("esp8266_port"), value_type=int),
                "scan_rate_hz": 10,
                "imu_rate_hz": 100,
                "frame_id_base": "base_link",
                "frame_id_scan": "laser",
                "frame_id_imu": "imu_link",
                "scan_angle_min_deg": -180.0,
                "scan_angle_max_deg": 180.0,
                "scan_angle_offset_deg": ParameterValue(LaunchConfiguration("scan_angle_offset_deg"), value_type=float),
                "scan_angle_invert": ParameterValue(LaunchConfiguration("scan_angle_invert"), value_type=bool),
                "scan_deskew_enabled": ParameterValue(LaunchConfiguration("scan_deskew_enabled"), value_type=bool),
                "scan_deskew_max_correction_deg": ParameterValue(
                    LaunchConfiguration("scan_deskew_max_correction_deg"), value_type=float),
                "scan_stale_timeout_sec": 0.30,
                "publish_static_tf": True,
                "publish_odom_tf": True,
                "odom_yaw_sign": ParameterValue(LaunchConfiguration("odom_yaw_sign"), value_type=float),
                "odom_yaw_offset_deg": ParameterValue(LaunchConfiguration("odom_yaw_offset_deg"), value_type=float),
                "odom_tf_rate_hz": 30,
                "forward_cmd_vel": False,
            }],
        ),
    ])
