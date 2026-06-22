import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bridge_share = get_package_share_directory("stm32_lidar_bridge")
    description_share = get_package_share_directory("stm32_lidar_description")

    config_dir = os.path.join(bridge_share, "config")
    params_file = os.path.join(config_dir, "nav2_params.yaml")
    slam_config = os.path.join(config_dir, "slam_toolbox.yaml")
    cartographer_config_dir = config_dir
    cartographer_config = "cartographer.lua"
    rviz_config = os.path.join(config_dir, "slam_nav2.rviz")
    urdf_file = os.path.join(description_share, "urdf", "robot.urdf")

    with open(urdf_file, "r", encoding="utf-8") as urdf:
        robot_description = urdf.read()

    nav2_launch = os.path.join(
        get_package_share_directory("nav2_bringup"),
        "launch",
        "navigation_launch.py",
    )

    return LaunchDescription([
        DeclareLaunchArgument("esp8266_ip", default_value="192.168.0.200"),
        DeclareLaunchArgument("esp8266_port", default_value="8080"),
        DeclareLaunchArgument("use_cartographer", default_value="true"),
        DeclareLaunchArgument("use_slam", default_value="false"),
        DeclareLaunchArgument("use_rf2o", default_value="false"),
        DeclareLaunchArgument("use_scan_deskew", default_value="true"),
        DeclareLaunchArgument("use_slam_supervisor", default_value="false"),
        DeclareLaunchArgument("use_robot_trail", default_value="true"),
        DeclareLaunchArgument("use_navigation_logger", default_value="true"),
        DeclareLaunchArgument("enable_simple_explorer", default_value="false"),
        DeclareLaunchArgument("use_nav2", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("closest_obstacle_csv_path", default_value="logs/closest_obstacle.csv"),
        DeclareLaunchArgument("raw_scan_topic", default_value="/scan_raw"),
        DeclareLaunchArgument("deskewed_scan_topic", default_value="/scan"),
        DeclareLaunchArgument("firmware_odom_topic", default_value="/firmware/odom"),
        DeclareLaunchArgument("bridge_publish_odom_tf", default_value="false"),
        DeclareLaunchArgument("bridge_publish_firmware_odom", default_value="true"),
        DeclareLaunchArgument("bridge_forward_cmd_vel", default_value="false"),
        DeclareLaunchArgument("scan_angle_invert", default_value="true"),
        DeclareLaunchArgument("scan_angle_offset_deg", default_value="0.0"),
        DeclareLaunchArgument("scan_deskew_enabled", default_value="false"),
        DeclareLaunchArgument("scan_deskew_max_correction_deg", default_value="45.0"),
        DeclareLaunchArgument("deskew_use_imu", default_value="true"),
        DeclareLaunchArgument("deskew_imu_weight", default_value="0.7"),
        DeclareLaunchArgument("deskew_imu_angular_z_sign", default_value="1.0"),
        DeclareLaunchArgument("deskew_imu_angular_z_bias", default_value="0.0"),
        DeclareLaunchArgument("fused_odom_imu_angular_z_sign", default_value="1.0"),
        DeclareLaunchArgument("fused_odom_imu_angular_z_bias", default_value="0.0"),
        DeclareLaunchArgument("odom_yaw_sign", default_value="-1.0"),
        DeclareLaunchArgument("odom_yaw_offset_deg", default_value="0.0"),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "robot_description": robot_description,
            }],
        ),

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
                "scan_topic": LaunchConfiguration("raw_scan_topic"),
                "frame_id_base": "base_link",
                "frame_id_scan": "laser",
                "frame_id_imu": "imu_link",
                "scan_angle_min_deg": -180.0,
                "scan_angle_max_deg": 180.0,
                "scan_angle_offset_deg": ParameterValue(LaunchConfiguration("scan_angle_offset_deg"), value_type=float),
                "scan_angle_invert": ParameterValue(LaunchConfiguration("scan_angle_invert"), value_type=bool),
                "range_min_m": 0.05,
                "range_max_m": 7.0,
                "scan_deskew_enabled": ParameterValue(LaunchConfiguration("scan_deskew_enabled"), value_type=bool),
                "scan_deskew_max_correction_deg": ParameterValue(
                    LaunchConfiguration("scan_deskew_max_correction_deg"), value_type=float),
                "scan_stale_timeout_sec": 0.30,
                "publish_static_tf": False,
                "publish_odom_tf": ParameterValue(LaunchConfiguration("bridge_publish_odom_tf"), value_type=bool),
                "publish_firmware_odom": ParameterValue(LaunchConfiguration("bridge_publish_firmware_odom"), value_type=bool),
                "firmware_odom_topic": LaunchConfiguration("firmware_odom_topic"),
                "odom_yaw_sign": ParameterValue(LaunchConfiguration("odom_yaw_sign"), value_type=float),
                "odom_yaw_offset_deg": ParameterValue(LaunchConfiguration("odom_yaw_offset_deg"), value_type=float),
                "odom_tf_rate_hz": 30,
                "forward_cmd_vel": ParameterValue(LaunchConfiguration("bridge_forward_cmd_vel"), value_type=bool),
            }],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_rf2o")),
            package="rf2o_laser_odometry",
            executable="rf2o_laser_odometry_node",
            name="rf2o_laser_odometry",
            output="screen",
            parameters=[{
                "laser_scan_topic": LaunchConfiguration("raw_scan_topic"),
                "odom_topic": "/rf2o/odom",
                "publish_tf": False,
                "base_frame_id": "base_link",
                "odom_frame_id": "odom",
                "init_pose_from_topic": "",
                "freq": 20.0,
            }],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_rf2o")),
            package="stm32_lidar_bridge",
            executable="imu_fused_odom_node",
            name="imu_fused_odom",
            output="screen",
            parameters=[{
                "rf2o_odom_topic": "/rf2o/odom",
                "imu_topic": "/imu/data",
                "odom_topic": "/odom",
                "publish_tf": True,
                "base_frame_id": "base_link",
                "odom_frame_id": "odom",
                "imu_angular_z_sign": ParameterValue(
                    LaunchConfiguration("fused_odom_imu_angular_z_sign"), value_type=float),
                "imu_angular_z_bias": ParameterValue(
                    LaunchConfiguration("fused_odom_imu_angular_z_bias"), value_type=float),
                "max_imu_dt_sec": 0.1,
            }],
        ),

        Node(
            package="stm32_lidar_bridge",
            executable="scan_deskew_node",
            name="scan_deskew",
            output="screen",
            parameters=[{
                "input_scan_topic": LaunchConfiguration("raw_scan_topic"),
                "output_scan_topic": LaunchConfiguration("deskewed_scan_topic"),
                "odom_topic": "/odom",
                "imu_topic": "/imu/data",
                "enabled": ParameterValue(LaunchConfiguration("use_scan_deskew"), value_type=bool),
                "max_odom_age_sec": 0.5,
                "max_imu_age_sec": 0.25,
                "max_correction_rad": 0.8,
                "fallback_scan_time_sec": 0.1,
                "reference_time": "middle",
                "use_twist_angular_velocity": True,
                "use_imu_angular_velocity": ParameterValue(LaunchConfiguration("deskew_use_imu"), value_type=bool),
                "imu_weight": ParameterValue(LaunchConfiguration("deskew_imu_weight"), value_type=float),
                "imu_angular_z_sign": ParameterValue(LaunchConfiguration("deskew_imu_angular_z_sign"), value_type=float),
                "imu_angular_z_bias": ParameterValue(LaunchConfiguration("deskew_imu_angular_z_bias"), value_type=float),
                "max_imu_angular_z_rad_s": 5.0,
                "quality_filter_enabled": True,
                "min_valid_points": 60,
                "max_valid_count_jump_ratio": 2.5,
                "near_range_m": 0.12,
                "max_near_ratio": 0.35,
            }],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_slam")),
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[slam_config, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_cartographer")),
            package="cartographer_ros",
            executable="cartographer_node",
            name="cartographer_node",
            output="screen",
            arguments=[
                "-configuration_directory", cartographer_config_dir,
                "-configuration_basename", cartographer_config,
            ],
            remappings=[("scan", LaunchConfiguration("deskewed_scan_topic"))],
            parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_cartographer")),
            package="cartographer_ros",
            executable="cartographer_occupancy_grid_node",
            name="cartographer_occupancy_grid_node",
            output="screen",
            arguments=["-resolution", "0.05", "-publish_period_sec", "0.5"],
            parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_slam_supervisor")),
            package="stm32_lidar_bridge",
            executable="slam_supervisor_node",
            name="slam_supervisor",
            output="screen",
            parameters=[{
                "scan_topic": LaunchConfiguration("deskewed_scan_topic"),
                "odom_topic": "/odom",
                "map_topic": "/map",
                "command_topic": "/slam/command",
                "status_topic": "/slam/status",
                "pose_topic": "/slam/pose",
                "trajectory_topic": "/slam/trajectory",
                "cmd_vel_topic": "/cmd_vel",
                "enable_simple_explorer": ParameterValue(
                    LaunchConfiguration("enable_simple_explorer"), value_type=bool),
            }],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_robot_trail")),
            package="stm32_lidar_bridge",
            executable="tf_path_node",
            name="tf_path",
            output="screen",
            parameters=[{
                "map_frame": "map",
                "base_frame": "base_link",
                "path_topic": "/slam/trajectory",
                "rate_hz": 10.0,
                "min_distance_m": 0.03,
                "max_poses": 2000,
            }],
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_navigation_logger")),
            package="stm32_lidar_bridge",
            executable="navigation_metrics_logger.py",
            name="navigation_metrics_logger",
            output="screen",
            parameters=[{
                "scan_topic": LaunchConfiguration("deskewed_scan_topic"),
                "csv_path": LaunchConfiguration("closest_obstacle_csv_path"),
            }],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            condition=IfCondition(LaunchConfiguration("use_nav2")),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "params_file": params_file,
                "autostart": "true",
            }.items(),
        ),

        Node(
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        ),
    ])
