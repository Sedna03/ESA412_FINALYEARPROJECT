# FYP_V4 SLAM launch report

## What this project runs

The STM32 streams LiDAR, IMU, robot-state, and occupancy-grid data over UART. The ESP8266 forwards that byte stream over TCP. A ROS 2 Humble host turns it into ROS topics, estimates motion, and builds the map.

```mermaid
flowchart LR
  L["YDLIDAR + IMU"] --> S["STM32 firmware"]
  S -->|"UART 460800"| E["ESP8266"]
  E -->|"TCP :8080"| B["ROS TCP bridge"]
  B --> R["/scan_raw"]
  R --> C["/scan (deskew off)"]
  C --> M["Cartographer scan matching"]
  M -->|"/map, map → base_link"| V["RViz2 / saved map"]
```

The ROS workspace is `ros2_ws`. The launch package is `stm32_lidar_bridge`; it also starts the robot URDF publisher and RViz2. The host must run Linux with ROS 2 Humble (the commands below are Bash commands), not the Windows PlatformIO shell.

## One-time setup on the ROS 2 host

Copy/clone this folder to the ROS computer first. Run these commands from the repository root there:

```bash
cd /mnt/c/Users/ziyya/Documents/PlatformIO/Projects/FYP_V4/ros2_ws  # WSL workspace
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select stm32_lidar_description rf2o_laser_odometry stm32_lidar_bridge
source install/setup.bash
```

The launch file requires the ROS packages `slam_toolbox`, `cartographer_ros`, `nav2_bringup`, `nav2_map_server`, `rviz2`, and `robot_state_publisher`. Install any missing package with the matching Humble package, for example:

```bash
sudo apt update
sudo apt install ros-humble-slam-toolbox ros-humble-cartographer-ros ros-humble-navigation2 ros-humble-nav2-bringup
```

Run `source /opt/ros/humble/setup.bash && source /mnt/c/Users/ziyya/Documents/PlatformIO/Projects/FYP_V4/ros2_ws/install/setup.bash` in **every new WSL ROS terminal**.

## Hardware and network checks

1. Power the STM32, LiDAR, IMU, and ESP8266; make sure the LiDAR is spinning.
2. Connect the ROS computer to the ESP8266 network, or put both on the same router network.
3. Find the ESP8266 address. In hotspot fallback mode it is normally `192.168.4.1`; in router mode it is the router-assigned DHCP address. Check `http://<ESP_IP>/status` and confirm `bytes_from_stm32_uart` increases.
4. The ROS bridge uses TCP port `8080`. Port `8081` is WebSocket for the browser app, not the ROS bridge.

The ESP8266 expects 3.3 V UART logic and `460800` baud from the STM32. Its Wi-Fi setup page is `esp8266_wifi_bridge/setup.html`; open it in Chrome/Edge, connect by USB, and use `460800` baud.

## Launch Cartographer (recommended tested configuration)

The tested configuration is the pure-LiDAR Cartographer pattern used by the repository reference: no RF2O, no external odometry, and no deskew. Cartographer scan-matches `/scan` and publishes `map → base_link` directly.

```bash
cd /mnt/c/Users/ziyya/Documents/PlatformIO/Projects/FYP_V4/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py \
  esp8266_ip:=<ESP_IP> \
  use_cartographer:=true use_slam:=false use_rf2o:=false \
  use_scan_deskew:=false use_slam_supervisor:=false
```

Replace `<ESP_IP>` with the actual ESP8266 address. RViz2 starts by default. Drive slowly around a closed loop with good static features; do not rotate rapidly while mapping.

### Deskew and experimental paths

Keep `use_scan_deskew:=false`. The bridge creates `/scan` from buffered bins rather than true per-beam timestamps, so deskew applies the gyro correction to the wrong beam times and visibly distorts walls.

The bare command below also starts Cartographer, because its launch defaults are `use_cartographer:=true` and `use_slam:=false`:

```bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py esp8266_ip:=<ESP_IP>
```

Use only one map engine per launch. The SLAM Toolbox/RF2O/IMU path remains experimental and is not the current mapping configuration.

## Verify before mapping

Run these in a second sourced ROS terminal. A good map needs valid scans and the Cartographer transform chain.

```bash
ros2 topic hz /scan
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_tools view_frames
ros2 node list
```

Expected transform chain:

```text
map → base_link → laser
               └→ imu_link
```

Expect `/scan`, `/map`, `cartographer_node`, and `cartographer_occupancy_grid_node`. If RViz shows scans but no map, check `map → base_link` and `base_link → laser` first.

## Save, inspect, and stop

Save the current ROS occupancy map while the SLAM launch remains running:

```bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f maps/my_map
```

This creates `maps/my_map.pgm` and `maps/my_map.yaml`. Cartographer serializes maps separately; inspect its services if that is required:

```bash
ros2 service list | grep cartographer
```

Stop the launch with `Ctrl+C`. Do not enable hardware velocity forwarding unless it has passed a bench safety test:

```bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py \
  esp8266_ip:=<ESP_IP> bridge_forward_cmd_vel:=true
```

The optional supervisor only publishes an obstacle-avoidance `/cmd_vel`; it is not a full autonomous explorer. It is disabled unless `use_slam_supervisor:=true`. Its commands are:

```bash
ros2 topic pub --once /slam/command std_msgs/msg/String "{data: 'START'}"
ros2 topic pub --once /slam/command std_msgs/msg/String "{data: 'PAUSE'}"
ros2 topic pub --once /slam/command std_msgs/msg/String "{data: 'E_STOP'}"
ros2 topic pub --once /slam/command std_msgs/msg/String "{data: 'RESET_ESTOP'}"
```

Enable its local obstacle-avoidance motion only with both explicit flags and only after confirming `/cmd_vel` is safe:

```bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py \
  esp8266_ip:=<ESP_IP> use_slam_supervisor:=true \
  enable_simple_explorer:=true bridge_forward_cmd_vel:=true
```

## Component roles

| Component | Role |
| --- | --- |
| Root `src/` + `platformio.ini` | STM32 firmware: parses LiDAR, sends IMU/pose/grid telemetry, applies existing filtering. |
| `esp8266_wifi_bridge/` | Separate ESP8266 firmware: UART-to-TCP (`8080`) and UART-to-WebSocket (`8081`) bridge. |
| `stm32_tcp_bridge_node` | Decodes `0xAA 0x55` LiDAR and telemetry packets into `/scan_raw`, `/imu/data`, `/firmware/odom`, and `/occupancy_grid`. |
| `scan_deskew_node` | Optional deskew node; kept disabled because this bridge has no true per-beam timestamps. |
| `rf2o_laser_odometry_node` | Optional scan odometry; not used by the tested Cartographer configuration. |
| `imu_fused_odom_node` | Optional RF2O/IMU odometry; not used by the tested Cartographer configuration. |
| `robot_state_publisher` + `robot.urdf` | Publishes fixed `base_link → laser` and `base_link → imu_link` transforms. |
| `slam_toolbox` | Alternative 2D map engine; its current RF2O/IMU path is unvalidated. |
| `cartographer_ros` | Tested pure-LiDAR map engine; scan matches `/scan` and publishes the map/robot transform. |
| `LidarMapping/` | Browser visualizer; useful for telemetry debugging, but it is not the ROS SLAM engine. |

## Firmware commands

Flash only when firmware needs changing; it is not part of every SLAM run.

```powershell
# STM32 firmware (from this repository root)
pio run -e fyp_v2 -t upload

# ESP8266 bridge firmware
cd esp8266_wifi_bridge
pio run -e nodemcuv2 -t upload
```

## Offline replay and browser diagnostics

The offline replay is a sensor/SLAM configuration test, not a moving-robot map: it uses a fixed `odom → base_link` transform. Its CSV format is `angle_deg,range_m`, with blank lines separating scans.

```bash
cd /mnt/c/Users/ziyya/Documents/PlatformIO/Projects/FYP_V4/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run stm32_lidar_bridge replay_scan_csv.py --self-test
ros2 launch stm32_lidar_bridge offline_slam_replay.launch.py csv_path:=/absolute/path/to/scans.csv
ros2 run nav2_map_server map_saver_cli -f maps/offline_map
```

For the browser viewer:

```powershell
cd LidarMapping
py -m http.server 8080
```

Open `http://localhost:8080`, then select Wi-Fi TCP Bridge and use `<ESP_IP>:8081`. It observes the stream; it does not launch ROS SLAM.

## Quick fault guide

| Symptom | Check/fix |
| --- | --- |
| TCP reconnect loop | Verify the ROS host can reach `<ESP_IP>:8080`; check the ESP status page and Wi-Fi network. |
| `/scan` absent | Verify the LiDAR spins, `bytes_from_stm32_uart` grows, then run `ros2 topic hz /scan_raw`. |
| Scans visible but no map | Confirm `/scan` arrives and `base_link → laser` exists; Cartographer creates `map → base_link` only after matching usable scans. |
| Map bends/duplicates while turning | Keep `use_scan_deskew:=false`, reduce yaw rate, and check scan direction (`scan_angle_invert`) only if left/right are mirrored. |
| Fast rotation smears walls | A buffered 2D scan spans multiple headings; slow the turn. Do not enable deskew until true per-beam timestamps are available. |
| Nav2 cannot plan | It is off by default. Add `use_nav2:=true`, set an initial pose in RViz, then verify `/map` and transforms. |

## Authoritative project files

- `ros2_ws/src/stm32_lidar_bridge/launch/slam_nav2.launch.py` — launch arguments and defaults.
- `ros2_ws/src/stm32_lidar_bridge/config/slam_toolbox.yaml` — SLAM Toolbox tuning (5 cm map resolution, loop closure enabled).
- `ros2_ws/src/stm32_lidar_bridge/config/cartographer.lua` — Cartographer tuning.
- `ros2_ws/src/stm32_lidar_bridge/README.md` — package-level commands and protocol notes.
- `esp8266_wifi_bridge/README.md` — Wi-Fi bridge setup/wiring.
