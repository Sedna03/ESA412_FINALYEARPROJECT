# STM32 LiDAR ROS 2 Bridge

This package connects a ROS 2 Humble computer to the existing STM32/ESP8266 telemetry stream without changing the firmware.

## Topics

- Publishes `/scan` as `sensor_msgs/msg/LaserScan` from corrected YDLIDAR X3 packets (`0xAA 0x55`).
- Publishes `/imu/data` as `sensor_msgs/msg/Imu` from `IMU,seq,roll,pitch,yaw,status` ASCII telemetry.
- Publishes `/odom` as `nav_msgs/msg/Odometry` from `POSE,...` lines or binary robot-state packets (`0xAC 0x52`).
- Publishes `/occupancy_grid` as `nav_msgs/msg/OccupancyGrid` from full (`0xAC 0x5E`) and delta (`0xAC 0x5F`) grid packets.
- Subscribes to `/cmd_vel`; forwarding is disabled by default because the current firmware command set does not define autonomous motor velocity control.
- `rf2o_laser_odometry` estimates `/odom` from consecutive 2D LiDAR scans.
- `slam_toolbox` maintains the host-side `/map` and performs scan matching / loop closure.
- `slam_supervisor_node` publishes `/slam/status`, `/slam/pose`, `/slam/trajectory`, accepts `/slam/command`, and can run a small obstacle-avoidance explorer when explicitly enabled.
- `navigation_metrics_logger.py` publishes the nearest valid scan range on `/closest_obstacle_distance`, shows it as `/closest_obstacle_marker` in RViz2, and appends `stamp_sec,closest_obstacle_m` to CSV.

## Build

From this repository root on the ROS 2 machine:

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select stm32_lidar_description rf2o_laser_odometry stm32_lidar_bridge
source install/setup.bash
```

## Run

Connect the ROS 2 computer to the ESP8266 AP (`STM32_LIDAR_MAP`) and launch:

```bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py esp8266_ip:=192.168.0.200
```

Exploration is off by default. To allow the simple local explorer to publish `/cmd_vel`:

```bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py esp8266_ip:=192.168.0.200 enable_simple_explorer:=true
ros2 topic pub --once /slam/command std_msgs/msg/String "{data: 'START'}"
```

Only forward `/cmd_vel` to hardware after a bench safety check:

```bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py esp8266_ip:=192.168.0.200 bridge_forward_cmd_vel:=true
```

Nav2 path planning stays off unless requested:

```bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py esp8266_ip:=192.168.0.200 use_nav2:=true bridge_forward_cmd_vel:=false
```

Bridge-only testing:

```bash
ros2 launch stm32_lidar_bridge bridge_only.launch.py esp8266_ip:=192.168.0.200
```

Useful checks:

```bash
ros2 topic hz /scan
ros2 topic echo /imu/data --once
ros2 topic echo /occupancy_grid --once
ros2 topic echo /slam/status --once
ros2 topic echo /slam/trajectory --once
ros2 run tf2_tools view_frames
```

Replay a recorded CSV (`angle_deg,range_m`, blank lines split scans):

```bash
ros2 run stm32_lidar_bridge replay_scan_csv.py scans.csv --topic /scan_raw
ros2 run stm32_lidar_bridge replay_scan_csv.py --self-test
```

## Offline SLAM Replay

This needs no STM32 or network connection. It reuses the CSV format above, publishes it once on `/scan`, and runs the existing SLAM Toolbox configuration with a fixed `odom -> base_link` transform.

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select stm32_lidar_description stm32_lidar_bridge
source install/setup.bash
ros2 run stm32_lidar_bridge replay_scan_csv.py --self-test
ros2 launch stm32_lidar_bridge offline_slam_replay.launch.py csv_path:=/absolute/path/to/scans.csv
```

After `replay_scan_csv` reports completion, save the map from a second terminal (source `install/setup.bash` there too):

```bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f maps/offline_map
```

This creates `maps/offline_map.pgm` and `maps/offline_map.yaml`. Keep the launch running until saving finishes.

Limitations: this is a stationary replay, so it produces an occupancy map in one fixed pose; it does not reconstruct movement from scans. For a moving recording, replay matching `/odom` or RF2O data and replace the fixed transform.

## Closest-obstacle slice

No firmware change is needed: the existing bridge already publishes `/scan`.

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select stm32_lidar_bridge
source install/setup.bash

# Terminal 1: existing scan bridge
ros2 launch stm32_lidar_bridge bridge_only.launch.py esp8266_ip:=192.168.0.200

# Terminal 2: nearest range topic, RViz text marker, and CSV log
ros2 run stm32_lidar_bridge navigation_metrics_logger.py --ros-args \
  -p scan_topic:=/scan -p csv_path:=logs/closest_obstacle.csv
```

Open RViz2 and add a **Marker** display for `/closest_obstacle_marker` (the supplied `slam_nav2.rviz` already has it). Inspect the numeric topic with `ros2 topic echo /closest_obstacle_distance`. The full `slam_nav2.launch.py` starts this node by default; override its output with `closest_obstacle_csv_path:=/path/to/closest_obstacle.csv`.

## SLAM Commands

Publish commands as strings:

```bash
ros2 topic pub --once /slam/command std_msgs/msg/String "{data: 'PAUSE'}"
```

Accepted commands: `START`, `EXPLORE`, `PAUSE`, `STOP`, `RESET_MAP`, `SAVE_MAP`, `E_STOP`, `RESET_ESTOP`.

`RESET_MAP` clears the supervisor trajectory only. Use SLAM Toolbox services for full graph/map reset and map serialization.

Save the current ROS map:

```bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f maps/my_map
```

Use SLAM Toolbox serialization for `.posegraph` files when running `use_slam:=true`; use Cartographer `.pbstream` export when running `use_cartographer:=true`.

## What Runs Where

- STM32: YDLIDAR packet parsing, filtering, IMU yaw/tilt telemetry, static/dynamic occupancy-grid streaming, SD map export, safety command reception.
- Host ROS 2: RF2O scan-matching odometry, scan deskew using odom/IMU angular velocity, SLAM Toolbox global map and loop closure, Nav2 configs, SLAM status/trajectory/optional simple explorer.
- Web app: existing firmware map/pose visualization plus `SLAM_STATUS` / `SLAM_POSE` display when those ASCII lines are forwarded into the stream.

Known limitations: no onboard graph SLAM, no proven flight autonomy, no default motor command forwarding, and the simple explorer is obstacle avoidance only, not a full frontier planner.

## Tuning Notes

- The bridge assumes firmware-side LiDAR angle correction is already applied. Do not add a second web/ROS angular offset unless the firmware correction changes.
- `range_min_m` and `range_max_m` default to `0.20` and `6.0`, matching the current firmware filter.
- `scan_stale_timeout_sec` defaults to `0.30`, so the bridge fills packet gaps without smearing obstacles too much while the robot rotates.
- `/scan` is published with reliable QoS so RViz2 and Nav2 Humble subscribers can connect without reliability-policy warnings.
- `publish_static_tf` is disabled in `slam_nav2.launch.py` because `robot_state_publisher` provides the URDF static frames there. It remains enabled in `bridge_only.launch.py`.
- SLAM Toolbox uses `/scan`, `odom`, `base_link`, and `map`. If loop closure is unstable, reduce robot speed and increase `minimum_travel_distance` in `config/slam_toolbox.yaml`.
- Nav2 publishes velocity commands on `/cmd_vel`, but firmware-side velocity-command handling is still an optional future enhancement.

## Troubleshooting

- If the bridge repeatedly reconnects, verify the PC can reach `192.168.0.200:8080`.
- If RViz shows scans but no map, check `ros2 run tf2_ros tf2_echo base_link laser` and confirm SLAM Toolbox is running.
- If Nav2 cannot plan, set an initial pose in RViz, confirm `/map` exists, and verify `/scan` has valid ranges.
