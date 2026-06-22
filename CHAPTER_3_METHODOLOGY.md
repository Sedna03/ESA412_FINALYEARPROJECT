# Chapter 3: Methodology

## 3.1 Introduction

This chapter describes the methodology used to develop and verify the Final Year Project system titled "Autonomous Drone in GPS-denied Environment using LiDAR (SLAM)". The methodology is based on the implementation found in the project folder. The implemented system focuses on LiDAR data acquisition, embedded scan processing, occupancy grid mapping, pose-supported map insertion, map transmission, web-based visualization, SD card map export, and a host-side ROS 2 SLAM pipeline. The codebase does not implement closed-loop autonomous flight control or tested drone motor autonomy. Therefore, flight autonomy remains a limitation or future extension rather than a completed outcome.

The implemented navigation-support pipeline consists of a YDLIDAR X3 scan source, an STM32 Nucleo G474RE firmware layer, optional MPU6050 attitude sensing, an ESP8266 Wi-Fi bridge, a browser-based visualization application, SD card map saving, and a ROS 2 workspace for host-side SLAM. The embedded firmware performs packet parsing, checksum validation, angle correction, filtering, occupancy-grid insertion, telemetry generation, and binary packet streaming. The host performs RF2O scan-matching odometry, SLAM Toolbox mapping and loop closure, Nav2-compatible planning configuration, and SLAM status supervision. The web application receives telemetry over USB serial or WebSocket and displays the live LiDAR scan, occupancy grid, robot pose, trajectory, IMU orientation, SLAM status lines when forwarded, and map-save status.

## 3.2 System Overview

The system architecture follows a sensor-to-map data pipeline. The LiDAR produces polar range measurements. The STM32 receives and validates the raw scan packets, transforms accepted scan points into map coordinates using the current pose estimate, updates an occupancy grid, and transmits both raw/corrected scan packets and map packets to a host computer. The host computer displays the data through a browser interface or, in the ROS 2 workspace, republishes the data as ROS topics.

```mermaid
flowchart LR
    L["YDLIDAR X3"] -->|"UART, 115200 baud, YDLIDAR packets"| S["STM32 Nucleo G474RE firmware"]
    I["MPU6050 IMU"] -->|"I2C, 100 Hz configured samples"| S
    S -->|"USB Serial, 230400 baud"| W["Web app using Web Serial"]
    S -->|"UART, 460800 baud"| E["ESP8266 raw Wi-Fi bridge"]
    E -->|"TCP :8080 or WebSocket :8081"| W
    S -->|"SPI2"| SD["SD card map export"]
    E -->|"TCP :8080"| R["ROS 2 bridge node"]
    R -->|"LaserScan, IMU, firmware map"| RF["RF2O odometry + scan deskew"]
    RF --> ST["SLAM Toolbox map + loop closure"]
    ST --> N["Nav2 configs + SLAM supervisor"]
```

The main implemented data flow is:

1. The STM32 starts the LiDAR by sending command `A5 60`.
2. LiDAR frames beginning with `0xAA 0x55` are received on the STM32 LiDAR UART.
3. The STM32 parser verifies packet length, sample count, and checksum.
4. Valid distance and angle samples are corrected, filtered, and inserted into an occupancy map.
5. The firmware streams corrected LiDAR packets, occupancy grid packets, pose packets, scan overlay packets, and ASCII telemetry over USB and/or the ESP8266 bridge.
6. The web app parses both binary packets and ASCII telemetry, then renders LiDAR points, grid cells, robot pose, trajectory, IMU attitude, and SD status.

The embedded implementation should be classified as LiDAR occupancy mapping with pose support. The ROS 2 implementation should be classified as host-side 2D LiDAR SLAM and navigation support. It is not an onboard autonomous flight stack because the code does not contain flight-control loops, waypoint navigation, motor mixing for a drone, or flight-tested path-following control. Firmware-side `/cmd_vel` forwarding is disabled by default and should only be enabled after bench safety testing.

## 3.3 Hardware Configuration

Table 3.1 lists the hardware components identified from the firmware, configuration files, and project notes.

**Table 3.1: Hardware components and functions**

| Component | Function in implemented system | Evidence in code |
|---|---|---|
| YDLIDAR X3 | 2D range sensor used for indoor GPS-denied mapping | YDLIDAR-style `0xAA 0x55` packet parser in `src/main.cpp` |
| STM32 Nucleo G474RE | Main embedded controller for LiDAR parsing, filtering, mapping, telemetry, and SD commands | `platformio.ini` board `nucleo_g474re` |
| MPU6050 IMU | Roll, pitch, yaw estimation for heading support and tilt rejection | `src/imu.cpp`, `include/imu.h` |
| ESP8266 / NodeMCU bridge | Wireless bridge between STM32 UART and TCP/WebSocket clients | `esp8266_wifi_bridge/src/main.cpp` |
| SD card module | Optional map export storage using PGM and YAML files | `src/MapStorage.cpp`, `include/MapStorage.h` |
| Host computer / browser | Web Serial or WebSocket visualization and manual command interface | `LidarMapping/app.js`, `LidarMapping/index.html` |

The STM32 pin usage found in the firmware is summarized in Table 3.2.

**Table 3.2: Implemented wiring and communication interfaces**

| Interface | Pins / configuration | Purpose |
|---|---:|---|
| LiDAR UART | `LidarSerial(PC11, PC10)`, 115200 baud | Receive YDLIDAR packets and send start/stop commands |
| USB serial console | 230400 baud | Debug, binary output, ASCII telemetry, command input |
| ESP8266 UART | `EspSerial(PD2, PC12)`, 460800 baud in current build flags | Raw binary/text stream to Wi-Fi bridge |
| ESP enable | `PC3` | Enables ESP module at boot |
| IMU I2C | `PC_9` SDA, `PC_8` SCL | MPU6050 attitude sensing |
| SD card SPI2 | `PB12` CS, `PB13` SCK, `PB14` MISO, `PB15` MOSI | PGM/YAML map export |
| LiDAR motor PWM / control test | `PA8`, 20 kHz PWM | Motor/pin control support in firmware |

The SD card support is implemented but initialized on demand in the current build path. The setup code calls `mapStorageInit()` only when `ENABLE_SD_INIT` is defined, and this build flag is not present in `platformio.ini`. However, the save, test-write, and list commands attempt to initialize the SD card if it is not already mounted.

## 3.4 Software Architecture

The codebase is divided into embedded firmware, Wi-Fi bridge firmware, browser visualization, and ROS 2 integration. Table 3.3 lists the major software modules and their roles.

**Table 3.3: Software modules and roles**

| Module | Role |
|---|---|
| `src/main.cpp` | Main STM32 firmware: UART parsing, LiDAR command, filtering, static/tiled map insertion, telemetry, command handling |
| `src/dynamic_occupancy_grid.cpp` and `include/dynamic_occupancy_grid.h` | 60 x 60 log-odds grid support with Bresenham free-ray clearing and speckle removal |
| `src/bresenham.cpp` | Generic Bresenham line traversal |
| `src/imu.cpp` and `src/madgwick.cpp` | MPU6050 calibration, sensor conversion, Madgwick AHRS, smoothed roll/pitch/yaw |
| `src/MapStorage.cpp` | SD card initialization, queued chunked saving, PGM/YAML export, SD diagnostics |
| `esp8266_wifi_bridge/src/main.cpp` | ESP8266 raw UART-to-TCP/WebSocket bridge and Wi-Fi configuration |
| `LidarMapping/app.js` | Browser receiver, binary/ASCII parser, UI state, serial/WebSocket commands |
| `LidarMapping/occupancyGrid.js` | Browser-side full grid, delta grid, and dynamic tile packet parsing |
| `LidarMapping/gridRenderer.js` | Canvas rendering of occupancy grid, pose arrow, trajectory, and scan overlay |
| `ros2_ws/src/stm32_lidar_bridge` | Optional ROS 2 TCP bridge publishing `/scan`, `/imu/data`, `/odom`, and `/occupancy_grid` |

The current PlatformIO build flags enable USB output, Wi-Fi output, binary output, USB debug, Wi-Fi debug, and the raw ESP8266 UART bridge. Because `ENABLE_ESP8266_RAW_UART_BRIDGE=1`, the active firmware path writes binary and ASCII telemetry directly to `EspSerial` at 460800 baud. The older AT-command `Esp01WifiDriver` remains in the repository but is not the selected Wi-Fi path in the current build.

```mermaid
flowchart TD
    A["Read LiDAR UART bytes"] --> B["Find 0xAA 0x55 header"]
    B --> C["Compute expected length from LSN"]
    C --> D["Validate YDLIDAR checksum"]
    D -->|valid| E["Extract angle and distance samples"]
    D -->|invalid| R["Resync parser and count error"]
    E --> F["Apply angle correction and filtering"]
    F --> G["Use IMU roll/pitch for scan confidence"]
    G --> H["Insert scan into selected map mode"]
    H --> I["Send corrected LiDAR, grid, pose, IMU, and status telemetry"]
    I --> J["Web app or ROS bridge parsing and visualization"]
```

## 3.5 LiDAR Data Acquisition

The LiDAR data acquisition is implemented in the STM32 firmware using `HardwareSerial LidarSerial(PC11, PC10)` at 115200 baud. At startup, the firmware sends the LiDAR scan-start command `A5 60`, and the command handler also provides `s` and `x` console commands to send start (`A5 60`) and stop (`A5 65`) commands.

The firmware expects YDLIDAR-style packet frames with the following structure:

**Table 3.4: YDLIDAR packet structure used by firmware**

| Field | Size | Implementation detail |
|---|---:|---|
| Header | 2 bytes | `0xAA 0x55` |
| CT | 1 byte | Packet type; bit 0 identifies zero/frequency packet |
| LSN | 1 byte | Number of samples; rejected if zero or oversized |
| FSA | 2 bytes | First sample angle, decoded as `(FSA >> 1) / 64` deg |
| LSA | 2 bytes | Last sample angle, decoded as `(LSA >> 1) / 64` deg |
| CS | 2 bytes | 16-bit YDLIDAR checksum |
| Samples | `2 x LSN` bytes | Distance only, because `LIDAR_HAS_INTENSITY=false` |

The distance sample is decoded as:

```text
distance_mm = raw_sample / 4
distance_m  = distance_mm / 1000
```

The sample angle is interpolated between the first and last packet angles:

```text
angle_i = start_angle + span * i / (LSN - 1)
```

If the end angle is smaller than the start angle, 360 deg is added to handle wrap-around. The firmware applies a LiDAR mounting offset of 175 deg using `ApplyLidarAngleCorrection()`. Angle inversion is compiled as `false` in the current firmware.

## 3.6 Packet Parsing and Data Validation

The packet parser is implemented as a three-state machine:

1. `WAIT_AA`: wait for byte `0xAA`.
2. `WAIT_55`: confirm the second header byte `0x55`.
3. `READ_REST`: read the remaining bytes once the packet length is known.

The expected packet length is calculated as:

```text
packet_length = 10 + sample_bytes_per_point * LSN
```

Since `LIDAR_HAS_INTENSITY=false`, `sample_bytes_per_point` is 2. Packets are rejected if `LSN=0`, the expected length exceeds the buffer, the parser over-runs the expected length, or the checksum fails.

The YDLIDAR checksum is recalculated in firmware by XORing:

1. The 16-bit header word,
2. FSA,
3. LSA,
4. `(LSN << 8) | CT`,
5. Each distance sample word.

The recalculated checksum must match the received checksum field. Failed checksums increment diagnostic counters and trigger parser resynchronization. The resynchronization function searches the buffer for the next plausible `0xAA 0x55` header and includes a sample-count sanity check to reduce false synchronization on distance data that happens to contain the same byte pattern.

The browser parser repeats packet validation. It checks packet length, sample count, angular span, checksum, maximum range, and excessive invalid-sample ratio. The web parser drops corrupted LiDAR packets and increments parser error counters rather than plotting questionable data.

## 3.7 Scan Processing and Filtering

The firmware implements lightweight filtering suitable for microcontroller execution. The key parameters are listed in Table 3.5.

**Table 3.5: Key filtering and mapping parameters**

| Parameter | Implemented value | Purpose |
|---|---:|---|
| LiDAR maximum range | 8.0 m in firmware | Reject non-physical or unreliable long returns |
| LiDAR minimum accepted distance | Zero is invalid; positive values are allowed | Avoid no-return samples |
| Angle correction | 175 deg mount offset | Align LiDAR frame to robot/map frame |
| Angle bin size | 1 deg | Enables low-cost per-angle filtering |
| Median filter | Enabled, 3 samples per 1 deg bin | Reduces salt-and-pepper distance noise |
| Moving average filter | Present flag, disabled | Not active in current build |
| Near-field jump rejection | >1.5 m jump when either return is <=3.0 m | Suppresses sudden near-range discontinuities |
| Far jump bypass | >1.5 m jump is not rejected if both returns are far | Prevents over-rejection of distant walls |
| Tilt warning | 5 deg roll or pitch | Applies low-confidence grid updates |
| Tilt rejection | 8 deg roll or pitch | Skips scan insertion |
| Static speckle removal | Every 2 s | Removes isolated weak occupied cells |
| Occupancy decay | Every 15 s | Moves stale evidence toward unknown |

The median filter stores the last three distance measurements for each 1 deg bin. Once three samples are available, the middle value is used. This reduces isolated distance spikes before map insertion. The outgoing corrected LiDAR packet also applies the median value if a raw sample differs from the bin median by more than 10 percent, which improves display stability.

Jump rejection compares the current accepted distance in a bin against the previous accepted distance. If either measurement is within 3 m and the jump exceeds 1.5 m, the endpoint is skipped for mapping. This prevents a single near-field spike from creating a false occupied cell. For far returns, the firmware counts the jump as bypassed rather than rejecting it, because distant walls can naturally produce larger measurement gaps.

The IMU roll and pitch are used for scan confidence. If roll or pitch exceeds the reject threshold, the scan is not inserted. If either exceeds the warning threshold but remains below the reject threshold, the scan is inserted with weaker occupancy/free updates. This protects the 2D map from invalid horizontal-scan assumptions during strong tilt.

## 3.8 Occupancy Grid Mapping

The project contains three occupancy-grid implementations or modes. They must be distinguished carefully.

### 3.8.1 Static Local Occupancy Grid

The static grid is a 60 x 60 cell array with 0.10 m resolution, covering approximately 6 m x 6 m. The LiDAR origin is located at cell `(30, 30)`. Cells are stored as unsigned 8-bit confidence values:

| Cell value range | Meaning in web display |
|---:|---|
| `<= 90` | Free |
| `91` to `134` | Unknown or weak evidence |
| `>= 135` | Occupied |

The static grid is initialized to 127, which represents unknown. For each valid LiDAR endpoint, the firmware converts the endpoint from polar coordinates to world coordinates using the current robot pose. It then uses a Bresenham-style ray trace from the robot cell to the endpoint cell. Interior cells are decremented toward free, and the endpoint cell is incremented toward occupied. A hit-confirmation counter exists, although the current threshold is 1, meaning a valid endpoint can immediately receive the full occupied update. Weak scans caused by tilt warning use smaller occupied increments.

The static grid supports:

- Full grid transmission with packet marker `0xAC 0x5E`,
- Delta transmission with marker `0xAC 0x5F`,
- Dirty-cell tracking,
- Periodic confidence decay toward unknown,
- Periodic isolated speckle removal.

### 3.8.2 Dynamic Tiled Occupancy Map

The active default dynamic mapping path uses tiled log-odds storage. Each tile is 64 x 64 cells at 0.10 m per cell, so one tile covers 6.4 m x 6.4 m. The firmware keeps an active tile window and allocates tiles as the robot pose moves. The active tile window is updated when the robot moves sufficiently and crosses tile boundaries. Bounds telemetry is transmitted using `MAP_INFO`, and the web app reconstructs a larger dynamic map by combining received tile packets.

Tile cells use signed log-odds values:

| Log-odds value | Meaning |
|---:|---|
| `<= -5` | Free |
| `-4` to `1` | Unknown or weak evidence |
| `>= 2` | Occupied |

For each accepted point in dynamic mode:

1. The LiDAR point is transformed to world coordinates using robot x, y, and yaw.
2. A free-space ray is inserted from the robot pose to the endpoint. To reduce load, this is performed every third inserted point using `FREE_RAY_STRIDE=3`.
3. The endpoint cell is marked occupied using log-odds.
4. For far returns at or above 3 m, neighboring endpoint inflation may be applied.
5. Consecutive far endpoints with a gap below 0.85 m may be stitched with an occupied segment, limited to 10 cells.
6. Updated tiles are marked dirty and streamed to the web app using packet marker `0xAC 0x54`.

This dynamic tiled map is expandable in the sense that new tile coordinates are allocated and transmitted as the pose moves. It is not full SLAM because it does not estimate translational pose from scan matching inside the firmware, does not perform loop closure, and does not optimize a pose graph.

### 3.8.3 60 x 60 Dynamic Log-Odds Module

The files `dynamic_occupancy_grid.cpp/h` implement a separate 60 x 60 signed log-odds grid with Bresenham ray tracing, hit confirmation, clamping from -20 to +20, and speckle removal. This module is implemented in the repository and initialized by the firmware, but the active dynamic mapping path in `src/main.cpp` inserts scans into the tiled map. Therefore, the 60 x 60 `occ_grid` module is best described as implemented support code, while the current runtime dynamic-map stream is tile based.

```mermaid
flowchart TD
    A["Accepted LiDAR point"] --> B["Polar to local Cartesian"]
    B --> C["Apply robot pose x, y, yaw"]
    C --> D["World endpoint"]
    D --> E["World to grid or tile cell"]
    E --> F["Ray trace from robot cell"]
    F --> G["Interior cells: free evidence"]
    G --> H["Endpoint: occupied evidence"]
    H --> I["Decay and speckle filtering over time"]
    I --> J["Transmit full grid, delta grid, or tile packet"]
```

## 3.9 Pose Estimation and IMU Integration

The firmware stores robot pose as x position, y position, map heading, and display heading. Translational pose is not automatically estimated from LiDAR or IMU in the STM32 firmware. Instead, x and y remain at the initialized value unless manually changed using commands such as:

- `POSE_SET,x,y,yaw_deg`,
- `POSE_MOVE,forward_m,strafe_m,yaw_delta_deg`,
- `POSE_RESET`.

In manual pose mode, the user physically moves or rotates the platform and sends the corresponding pose command. This allows mapping with known poses and is suitable for validating scan insertion independently of odometry drift.

Yaw can be sourced from one of three modes:

| Mode | Function |
|---|---|
| Static yaw | Used in static mapping mode |
| Manual yaw | Used with manual pose commands |
| IMU yaw | Default for dynamic mapping |

The IMU path uses an MPU6050 configured for 100 Hz sampling. The firmware performs a 500-sample stationary calibration, subtracts gyro and accelerometer bias, rejects extreme gyro spikes, and applies a Madgwick AHRS filter. The smoothed yaw is offset by -180 deg and then used as the map heading when IMU yaw mode is active. A yaw deadband of 1 deg and smoothing coefficient of 0.2 are applied to reduce jitter.

Roll and pitch are not used to correct individual LiDAR beams. They are used to classify scan confidence. If roll or pitch exceeds the warning threshold, the scan is inserted with weak updates. If roll or pitch exceeds the reject threshold, the scan is not inserted. This is appropriate for a horizontal 2D LiDAR mounted on an aerial platform, because strong tilt can cause the scan plane to intersect floors, ceilings, or irrelevant obstacles.

The main limitation is that IMU yaw is integrated for heading stabilization and scan rotation only. It does not provide drift-free translational odometry, and the firmware does not implement scan matching. Thus, map consistency during translation depends on manually supplied pose updates or external odometry/ROS processing.

## 3.10 Web-Based Visualization

The web application in `LidarMapping` provides three main views:

1. LiDAR point view,
2. Occupancy grid view,
3. IMU orientation/graph view.

The app can connect through USB Web Serial or Wi-Fi WebSocket. In USB mode, the default selected baud rate is 230400. In Wi-Fi mode, the browser connects to a WebSocket endpoint such as `ws://localhost:8081` or directly to the ESP8266 WebSocket server at port 8081. The ESP8266 firmware also exposes a TCP server on port 8080 and an HTTP status page.

**Table 3.6: Implemented telemetry and visualization packets**

| Packet / line | Source | Purpose |
|---|---|---|
| `0xAA 0x55` | STM32 corrected LiDAR stream | Live LiDAR points |
| `0xAC 0x5E` | STM32 | Full occupancy grid |
| `0xAC 0x5F` | STM32 | Static grid dirty-cell delta |
| `0xAC 0x54` | STM32 | Dynamic occupancy tile |
| `0xAC 0x52` | STM32 | Robot pose and trajectory |
| `0xAC 0x53` | STM32 | Global scan overlay points |
| `MODE,...` | STM32 ASCII telemetry | Mapping and yaw mode |
| `POSE,...` | STM32 ASCII telemetry | Pose display and fallback pose state |
| `IMU,...` | STM32 ASCII telemetry | Roll, pitch, yaw, gyro telemetry |
| `SCAN_STATUS,...` | STM32 ASCII telemetry | Accepted, low-confidence, or tilt-rejected scans |
| `MAP_INFO,...` | STM32 ASCII telemetry | Dynamic map size and origin |
| `SD_STATUS,...`, `ACK,...`, `ERR,...` | STM32 ASCII telemetry | SD save state |

The browser parser processes both binary packets and printable ASCII lines from the same byte stream. It verifies XOR checksums on `0xAC` packets and YDLIDAR checksums on LiDAR packets. The grid renderer draws free, occupied, and unknown cells on a canvas, together with the robot pose arrow, trajectory points, and LiDAR scan overlay. This visualization is part of the methodology because it allows immediate verification of packet integrity, scan orientation, pose alignment, wall consistency, and map-save commands.

Some user-interface controls for LiDAR filter settings exist in `index.html`, but no corresponding firmware command handler was found for changing those filter constants at runtime. Therefore, the filter controls should be treated as partially implemented UI, while the firmware-side filtering itself is implemented with compile-time constants and internal variables.

## 3.11 Map Saving and Data Output

Map saving is implemented through the `SAVE_MAP` command. When the command is received, the firmware builds a 60 x 60 snapshot around the current robot pose. For the active tiled map, this snapshot is read from the tile cells surrounding the robot. The snapshot is queued for SD card writing rather than blocking the main loop with a full save in one step.

The SD writer produces a binary PGM file and a YAML metadata file. Files are named sequentially as `MAP_0001.PGM`, `MAP_0001.YAML`, and so on. The PGM header includes comments for mapping mode, cell size, origin, and pose. The YAML file includes:

- image filename,
- resolution,
- origin,
- map width and height,
- robot pose,
- mapping mode,
- occupied/free/unknown cell counts,
- occupied and free thresholds,
- negate flag.

The implemented PGM conversion is:

| Snapshot value | Meaning | PGM byte written |
|---:|---|---:|
| `0` | Occupied | `0` |
| `255` | Free | `254` |
| Other, normalized to `128` | Unknown | `205` |

The map-saving state machine writes data in 128-byte chunks, tracks chunk count and chunk timing, uses a 15 s timeout, and throttles repeated saves to avoid loop starvation. This design is suitable for embedded use because LiDAR parsing and telemetry can continue while map saving progresses over multiple loop iterations.

The saved PGM/YAML output can be used for thesis figures, map quality comparisons, and ROS-compatible map inspection. However, saved-map correctness must still be validated experimentally by comparing the file with the web visualization and the physical room layout.

## 3.12 Experimental Setup

The experimental methodology should verify the system in stages before attempting any moving-platform mapping test. Table 3.7 gives the recommended procedure based on the implemented software.

**Table 3.7: Test procedure and expected observations**

| Test stage | Procedure | Expected observation |
|---|---|---|
| Sensor verification | Power LiDAR, start STM32 firmware, connect web app by USB serial, observe LiDAR point view | Nonzero packet rate, valid distances, low checksum error rate |
| Packet validation | Monitor `PERF`, `LIDAR_PIPE`, packet counters, parser errors | Valid packets increase; checksum and malformed packet counters remain low |
| IMU verification | Keep IMU stationary at boot; observe calibration and `IMU` telemetry | Calibration completes, roll/pitch/yaw update, status `OK` |
| Tilt threshold test | Manually tilt the platform beyond 5 deg and 8 deg | Low-confidence or rejected scan status appears |
| Static mapping test | Select static mapping, clear map, place LiDAR near known walls/objects | Free space appears along beams; endpoints accumulate as occupied |
| Dynamic manual pose test | Use `MANUAL_POSE_MODE`, physically move/rotate platform, send `POSE_MOVE` or `POSE_SET` | Map remains aligned if physical movement matches commanded pose |
| IMU yaw test | Use `IMU_YAW_MODE`, rotate platform in place | Pose arrow and scan insertion rotate consistently |
| Wi-Fi bridge test | Connect STM32 to ESP8266 bridge, connect web app through WebSocket | Same binary/ASCII stream appears wirelessly |
| SD save test | Send `SAVE_MAP`, then list SD files or inspect card | PGM/YAML pair is created with correct metadata |
| Optional ROS test | Run ROS 2 bridge-only launch and echo topics | `/scan`, `/imu/data`, `/odom`, `/occupancy_grid` are published |

The controlled indoor environment should be a GPS-denied room or corridor with simple, measurable geometry. Before mapping, the LiDAR should be mounted horizontally and rigidly. A tape measure can be used to record wall distances and object positions. During manual-pose tests, each physical displacement should be matched by the corresponding `POSE_MOVE` command. During yaw tests, rotations such as 90 deg increments are preferred because map alignment errors are easier to identify.

```mermaid
flowchart TD
    A["Bench power and wiring check"] --> B["LiDAR packet acquisition test"]
    B --> C["IMU calibration and telemetry test"]
    C --> D["USB serial visualization test"]
    D --> E["Wi-Fi bridge visualization test"]
    E --> F["Static occupancy grid mapping"]
    F --> G["Manual pose dynamic mapping"]
    G --> H["IMU yaw rotation test"]
    H --> I["Save PGM/YAML map"]
    I --> J["Compare map with physical layout"]
```

## 3.13 Validation Procedure

Validation should be based on measurable evidence rather than general claims of successful autonomy. The following methods are consistent with the implemented system.

### 3.13.1 Packet and Stream Validation

The LiDAR stream should be validated by recording packet counters, checksum errors, malformed headers, resynchronization events, transmitted packet builds, and web parser errors. A valid test run should show stable packet reception and low error rates relative to accepted packets. If error rates increase during Wi-Fi operation but not USB operation, the communication path should be investigated separately from the LiDAR sensor.

### 3.13.2 Wall and Geometry Validation

The mapped room should be compared against a measured floor plan. Validation criteria include:

- Wall lines should appear at approximately correct distances from the LiDAR origin.
- Straight walls should remain approximately straight in the grid.
- Free-space cells should appear between the robot and obstacle endpoints.
- Isolated occupied cells should be limited by filtering and speckle removal.
- Repeated scans of the same static scene should increase wall consistency rather than scatter.

### 3.13.3 Pose and Yaw Validation

For manual pose tests, the physical movement should match the commanded pose update. The map should remain aligned after forward, backward, lateral, and rotation steps. For IMU yaw tests, the robot pose arrow and the mapped wall orientation should rotate consistently. Drift should be reported if the same wall appears in multiple displaced positions after rotation or movement.

### 3.13.4 Tilt Rejection Validation

The tilt rejection method should be validated by gently tilting the platform past the warning and rejection thresholds. The expected result is a transition from accepted scans to low-confidence scans and then to rejected scans. This prevents invalid tilted scans from corrupting the 2D occupancy grid.

### 3.13.5 Saved Map Validation

After `SAVE_MAP`, the PGM image should be opened and compared with the live web occupancy grid. The YAML file should be checked for correct resolution, origin, map size, pose, and mapping mode. The saved occupied, free, and unknown cell counts provide a simple consistency check against the visual map.

No final mapping accuracy or autonomous navigation success should be claimed unless these validation results are collected and reported.

## 3.14 Safety, Cost, and Sustainability Considerations

Safety was addressed by keeping the methodology at bench and controlled indoor testing level. The LiDAR should be handled as an active laser-based range sensor: the aperture should not be viewed directly at close range, and the sensor should be mounted securely to prevent rotating parts or cables from becoming loose. Electrical testing should use common ground between modules, correct voltage levels for STM32 and ESP8266 interfaces, strain relief on UART and SD wiring, and current-limited power where possible.

The project uses comparatively low-cost and lightweight components: YDLIDAR X3, STM32 Nucleo G474RE, MPU6050, ESP8266, and an SD card module. The embedded mapping algorithms are intentionally lightweight, using fixed-size arrays, simple filtering, Bresenham ray tracing, and tile-based map transmission instead of computationally expensive onboard graph optimization. This is appropriate for a micro-UAV research context, where mass, electrical power, and processor headroom are constrained.

Sustainability considerations include using reusable software tools, saving maps in open PGM/YAML formats, and avoiding unnecessary high-power sensors for indoor mapping. The web visualization avoids specialized proprietary software, while the ROS 2 bridge provides a path to reuse existing robotics tools for later validation.

## 3.15 Summary

The implemented methodology combines LiDAR packet acquisition, embedded packet validation, scan filtering, pose-supported occupancy mapping, wireless/USB telemetry, web visualization, and optional map saving. The STM32 firmware validates YDLIDAR packets, applies LiDAR angle correction, filters range data, rejects tilted scans, inserts points into static or tiled occupancy maps, and transmits map/pose/IMU telemetry. The web application verifies and renders the telemetry, while the SD module saves maps as PGM/YAML files.

The completed implementation supports GPS-denied LiDAR mapping experiments, visualization, and host-side 2D LiDAR SLAM. It partially supports pose-aware embedded dynamic mapping through manual pose and IMU yaw, while ROS 2 provides RF2O scan-matching odometry, SLAM Toolbox loop closure, trajectory/status reporting, and optional simple obstacle-avoidance exploration. It does not yet implement full autonomous drone flight, onboard graph SLAM, or flight-tested autonomous velocity control. These functions should be presented as future work unless separate experimental evidence is added.

## Figure Suggestions

| Figure | Suggested content |
|---|---|
| Figure 3.1 | Overall system architecture showing LiDAR, STM32, IMU, ESP8266, web app, SD card, and optional ROS 2 path |
| Figure 3.2 | LiDAR packet processing flowchart from `0xAA 0x55` reception to checksum validation |
| Figure 3.3 | Occupancy grid mapping flowchart showing ray tracing, free-space update, endpoint update, decay, and speckle removal |
| Figure 3.4 | Experimental setup photo showing LiDAR mounting, STM32 wiring, ESP8266, IMU, and SD module |
| Figure 3.5 | Web app screenshot showing LiDAR points, occupancy grid, pose arrow, trajectory, and IMU telemetry |
| Figure 3.6 | Example saved PGM map and corresponding YAML metadata |

## Evidence Checklist

| Methodology claim | Implementation evidence |
|---|---|
| STM32 Nucleo G474RE target and serial build settings | `platformio.ini` |
| LiDAR UART on PC11/PC10 at 115200 baud | `src/main.cpp`, `LidarSerial`, `LIDAR_BAUD` |
| USB serial console at 230400 baud | `src/main.cpp`, `CONSOLE_BAUD`; `platformio.ini`, `monitor_speed` |
| Raw ESP8266 bridge at 460800 baud in current build | `platformio.ini`, `ENABLE_ESP8266_RAW_UART_BRIDGE`, `ESP8266_BRIDGE_BAUD`; `src/main.cpp`, `EspSerial` |
| ESP8266 TCP/WebSocket bridge | `esp8266_wifi_bridge/src/main.cpp`, `TCP_PORT`, `WS_PORT`, UART forwarding |
| YDLIDAR packet state machine and checksum validation | `src/main.cpp`, `ReadLidarRaw()`, `ResyncPacketBuffer()` |
| Distance and angle extraction | `src/main.cpp`, `SampleLidarDistanceMm()`, `SampleLidarAngleDeg()` |
| LiDAR angle correction | `src/main.cpp`, `ApplyLidarAngleCorrection()`, `LIDAR_MOUNT_OFFSET_DEG` |
| Median filtering and jump rejection | `src/main.cpp`, `binSamples`, `MEDIAN_FILTER_ENABLE`, `MAX_DISTANCE_JUMP_M` |
| Tilt warning and rejection | `src/main.cpp`, `tiltWarnDeg`, `tiltRejectDeg`, `SCAN_REJECTED_TILT` |
| MPU6050 calibration and Madgwick AHRS | `src/imu.cpp`, `imu_init()`, `perform_calibration()`, `imu_read()`; `src/madgwick.cpp` |
| Static 60 x 60 occupancy grid | `src/main.cpp`, `STATIC_GRID_SIZE`, `StaticGridMarkRay()` |
| Tiled dynamic occupancy map | `src/main.cpp`, `OccupancyTile`, `InsertDynamicScanIntoTiles()`, `BuildTilePacket()` |
| 60 x 60 dynamic log-odds support module | `src/dynamic_occupancy_grid.cpp/h`, `grid_update_scan()`, `grid_raytrace_free()` |
| Bresenham ray tracing | `src/bresenham.cpp`; static inline implementation in `StaticGridMarkRay()` and `MarkFreeRay()` |
| Grid packet protocol | `src/main.cpp`, `BuildStaticGridPacket()`, `BuildGridDeltaPacket()`, `BuildTilePacket()`, `BuildRobotPacket()`, `SendScanOverlayPacket()` |
| Web parsing of grid, tile, delta, pose, and scan overlay packets | `LidarMapping/app.js`, `parseBuffer()` and packet handlers; `LidarMapping/occupancyGrid.js`; `LidarMapping/robotState.js` |
| Canvas grid rendering with pose and trajectory | `LidarMapping/gridRenderer.js` |
| Web Serial and WebSocket connection modes | `LidarMapping/app.js`, `connectViaUSB()`, `connectViaWiFi()`; `LidarMapping/index.html` |
| SD map saving as PGM/YAML | `src/MapStorage.cpp`, `mapStorageRequestSave()`, `mapStorageProcessPendingSave()`, `saveMapPGM()`, `saveMapYAML()` |
| ROS 2 TCP bridge | `ros2_ws/src/stm32_lidar_bridge/src/stm32_tcp_bridge_node.cpp`; `ros2_ws/src/stm32_lidar_bridge/README.md` |
| ROS 2 scan-matching SLAM and navigation support | `ros2_ws/src/rf2o_laser_odometry`, `ros2_ws/src/stm32_lidar_bridge/src/scan_deskew_node.cpp`, `src/slam_supervisor_node.cpp`, `launch/slam_nav2.launch.py`, `config/slam_toolbox.yaml`, `config/nav2_params.yaml` |
| Fresh build not verified in this audit | `pio` and `platformio` commands were not available in the shell; existing `.pio/build` artifacts were present |
