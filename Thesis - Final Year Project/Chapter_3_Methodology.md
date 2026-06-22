# CHAPTER 3: METHODOLOGY

## 3.1 Introduction

This chapter describes the methodology used to develop and evaluate the LiDAR-based mapping and localisation support system for the project *Autonomous Drone in GPS-Denied Environments Using LiDAR (SLAM)*. The work follows an experimental engineering approach: the sensing and mapping pipeline is built in stages, each stage is tested independently, and the integrated system is then assessed in controlled GPS-denied environments.

The project uses a lightweight two-dimensional (2D) LiDAR arrangement because it provides direct geometric range measurements without depending on satellite signals or ambient illumination. This is appropriate for the indoor and obstructed environments considered in this study, where GPS may be unavailable and camera-based systems may be affected by poor lighting or weak visual texture. A 2D LiDAR does, however, observe only one horizontal scan plane. Consequently, the proposed system uses inertial measurements to monitor roll and pitch, and it treats excessive platform tilt as a condition that can reduce scan confidence.

The implemented system should be distinguished from a complete autonomous drone. The embedded implementation acquires LiDAR data, validates packets, filters scan points, updates an occupancy grid using a supplied pose, transmits telemetry, displays the map, and saves map data. Full graph-based SLAM, loop closure, path planning, and flight-control command forwarding are available only as optional host-side ROS 2 extensions and are not assumed to be completed by the embedded firmware. This scope ensures that the methodology and subsequent results report only functions that can be verified.

## 3.2 Research Design

The methodology is organised into five stages:

1. **Subsystem verification** - verify the LiDAR, IMU, microcontroller, communication link, and storage path separately.
2. **Embedded scan processing** - receive LiDAR frames, validate their integrity, convert accepted measurements to metric points, and reject measurements outside the configured quality limits.
3. **Pose-supported occupancy mapping** - transform scan points from the sensor frame into the map frame and update free and occupied cells in a 2D occupancy grid.
4. **Visualisation and optional host-side SLAM** - stream the resulting data to a browser application and, where required, republish the scan and IMU data through ROS 2 for RF2O odometry and SLAM Toolbox.
5. **Controlled validation** - assess data integrity, map consistency, repeatability, tilt sensitivity, communication reliability, and map export using defined test cases.

This staged method prevents an error in one subsystem from being misinterpreted as a mapping or localisation failure. For example, the raw LiDAR scan is first checked using the sensor viewer before the STM32 mapping pipeline is evaluated. Similarly, the browser map is checked against the streamed packet data before any optional ROS 2 SLAM result is interpreted.

## 3.3 System Architecture

Figure 3.1 should show the complete data path. The YDLIDAR X3 produces 360-degree polar range measurements. The STM32 Nucleo-G474RE receives the serial frames, performs validation and filtering, and produces map and telemetry packets. The MPU6050 supplies roll, pitch, yaw, and angular-rate information for tilt monitoring. An ESP8266 bridge forwards telemetry over Wi-Fi, while USB serial remains available for direct development and testing. A web application displays live scan points, the occupancy grid, the pose, the trajectory, IMU data, and communication diagnostics. The STM32 can also save an occupancy-grid snapshot to an SD card as a PGM image and YAML metadata file. An optional ROS 2 computer receives the same telemetry for scan-matching odometry and SLAM processing.

```text
YDLIDAR X3 --> STM32 Nucleo-G474RE --> USB serial --> Browser visualiser
                   |       |                    \
                   |       +--> SD card           --> ESP8266 --> Wi-Fi --> Browser / ROS 2
                   |
                   +<-- MPU6050 IMU

Optional ROS 2 path: /scan + /imu/data + /odom --> RF2O --> SLAM Toolbox --> /map
```

*Figure 3.1: Proposed LiDAR-based mapping and optional host-side SLAM architecture.*

### 3.3.1 Hardware Components

| Component | Function in the methodology |
|---|---|
| YDLIDAR X3 | Generates 2D angle-and-range scan measurements of the surrounding environment. |
| STM32 Nucleo-G474RE | Performs packet parsing, filtering, coordinate transformation, occupancy-grid updating, and telemetry generation. |
| MPU6050 | Provides accelerometer and gyroscope data; a Madgwick filter estimates attitude for tilt monitoring. |
| ESP8266 | Bridges STM32 telemetry to the Wi-Fi network for browser and ROS 2 access. |
| Host computer | Runs the browser visualiser and, when enabled, the ROS 2 mapping pipeline. |
| SD card module | Stores an occupancy-grid snapshot and map metadata for later inspection. |

The STM32 firmware is configured for a 6 m by 6 m embedded occupancy grid at 0.10 m resolution, giving a 60 by 60 cell representation. The browser visualiser may use a separately configurable display grid; this affects presentation only and does not alter the embedded mapping logic.

### 3.3.2 Software Components

The embedded firmware is written for the Arduino framework on the STM32 platform. It includes LiDAR packet parsing, an MPU6050 driver, Madgwick attitude estimation, 2D pose handling, occupancy-grid functions, binary telemetry generation, and SD-card export. The browser application uses the Web Serial API or WebSocket transport to display the live sensor stream and diagnostics.

The optional ROS 2 Humble path publishes corrected LiDAR packets as `/scan`, IMU telemetry as `/imu/data`, pose data as `/odom`, and occupancy-grid packets as `/occupancy_grid`. RF2O estimates laser odometry from successive scans, while SLAM Toolbox can perform scan matching and loop closure to produce `/map`. Motor command forwarding is disabled by default; therefore, this optional path is used for mapping and evaluation rather than as evidence of autonomous flight.

## 3.4 LiDAR Acquisition and Scan Validation

Before embedded integration, the YDLIDAR X3 is connected to a laptop and inspected with the manufacturer viewer. The scan pattern, angular coverage, range response, and stability are observed while static targets are placed at known approximate positions. This initial step confirms that the sensor and its power or serial connection are functioning before errors are attributed to the mapping software.

During operation, the STM32 starts scanning and receives LiDAR frames identified by the `0xAA 0x55` header. For each frame, the parser verifies the packet length, sample count, and checksum. Frames that fail validation are discarded and counted as checksum errors. Valid samples are decoded into angle-distance pairs, corrected using the LiDAR packet geometry, and subjected to range filtering. The ROS 2 bridge uses the same corrected data and applies a nominal usable range of 0.20 m to 6.0 m.

The data-quality indicators recorded during testing are packet rate, point rate, invalid-packet count, checksum-error percentage, and stale-scan events. The browser presents a stream-health indicator using the following packet-corruption thresholds:

| Corruption rate | Stream condition |
|---|---|
| Less than 2% | Healthy |
| 2% to 8% | Warning |
| Greater than 8% | Unreliable |

This validation is necessary because range sensors can produce spurious returns, and an invalid range frame should not be allowed to create false obstacles in the map [2].

## 3.5 Pose and Attitude Handling

Each LiDAR measurement is initially expressed in the sensor frame by

$$
x_s = r\cos\theta, \qquad y_s = r\sin\theta
$$

where $r$ is the measured range and $\theta$ is the corrected scan angle. For a 2D pose $(x_r, y_r, \psi)$, the point is transformed to the map frame by

$$
\begin{bmatrix}x_m\\y_m\end{bmatrix} =
\begin{bmatrix}x_r\\y_r\end{bmatrix} +
\begin{bmatrix}\cos\psi & -\sin\psi\\ \sin\psi & \cos\psi\end{bmatrix}
\begin{bmatrix}x_s\\y_s\end{bmatrix}.
$$

The firmware represents the pose as position in metres and yaw in radians. The pose may be reset, set manually for test purposes, or updated from an available odometry source. This embedded pose support makes map insertion possible; it does not itself provide full localisation. In the host-side configuration, RF2O may estimate motion from consecutive scans and SLAM Toolbox may use the resulting odometry and scan data for global mapping [1].

The MPU6050 is sampled at 100 Hz and its accelerometer and gyroscope readings are fused by a Madgwick orientation filter. Roll and pitch are monitored because the scan plane of a 2D LiDAR can move away from horizontal during aerial motion. The firmware identifies a tilt warning at 5 degrees and rejects low-confidence scan updates at 8 degrees. This is a practical data-quality measure, not a replacement for full six-degree-of-freedom scan deskewing. The optional ROS 2 pipeline can use IMU and odometry information for scan deskewing when that pipeline is enabled [4].

## 3.6 Occupancy-Grid Mapping

The environment is represented as a discrete occupancy grid. Each cell begins in an unknown state and is updated from LiDAR observations. For a valid ray, cells from the LiDAR origin to the measured endpoint are treated as free space, while the endpoint is treated as occupied. A Bresenham ray-tracing procedure is used to identify the cells traversed by each ray. This representation is widely used for range-sensor mapping because it can incrementally combine uncertain observations into a spatial model [2].

The embedded grid uses log-odds-style confidence updates. Free cells receive a negative update and occupied endpoints receive a positive update, with values clamped within configured limits. A hit-confirmation grid records endpoint observations so isolated returns are not immediately treated as persistent obstacles. Periodic confidence decay moves stale cells towards the unknown value, while a local speckle-removal pass clears weak isolated occupied cells. These measures reduce the chance that noise, a transient reflection, or a moving object will remain as a false obstacle.

The following mapping sequence is repeated for each accepted scan:

1. Decode and filter the angle-distance samples.
2. Check the current scan-confidence state using the measured tilt.
3. Transform each accepted point from sensor coordinates to map coordinates using the current pose and yaw.
4. Convert the LiDAR origin and point endpoint to grid cells.
5. Ray-trace from the origin to the endpoint and update traversed cells as free.
6. Apply an occupied update to the endpoint when the hit-confirmation condition is satisfied.
7. Apply periodic decay and speckle removal before transmitting the updated grid.

The resulting map is an occupancy representation suitable for obstacle interpretation and visual inspection. It should not be described as a globally corrected SLAM map unless the host-side scan matching and loop-closure pipeline has been enabled and evaluated [1], [3].

## 3.7 Communication, Visualisation, and Map Storage

The STM32 publishes corrected scan information, pose information, IMU telemetry, scan status, and occupancy-grid data. Grid information is sent as full-grid or delta-grid binary packets with a checksum. Sending delta updates reduces bandwidth after an initial grid synchronisation. The ESP8266 forwards the stream through a TCP/WebSocket bridge for wireless access; USB serial provides a direct fallback path.

The web application is used as the primary real-time diagnostic interface. It displays raw LiDAR points, occupancy cells classified as free, occupied, or unknown, the pose arrow, trajectory history, IMU orientation, packet statistics, communication errors, and map-save status. The application also allows the user to reset the visual view and export the displayed grid as a PNG image. These functions provide observable evidence of the system state during experiments.

When a map save is requested, the firmware captures a consistent grid snapshot and queues a chunked SD-card write. The output consists of a binary PGM occupancy map and a YAML metadata file containing grid dimensions, resolution, origin, pose, yaw, and mapping mode. Chunked writing is used so that storage activity does not monopolise the main scan-processing loop. A successful save is verified by the reported SD status and by reading the resulting files from the card.

## 3.8 Experimental Procedure and Evaluation Criteria

Tests are performed in controlled indoor or obstructed environments where GPS is deliberately not used. Obstacles with measurable geometry, such as walls, boxes, and corridor boundaries, are placed within the LiDAR range. A tape measure is used to record reference distances and approximate obstacle positions where quantitative comparison is required. Each test is repeated at least three times under the same setup to assess repeatability.

| Test | Procedure | Evidence / metric |
|---|---|---|
| LiDAR baseline | Scan static targets at known approximate distances before embedded mapping. | Visible scan coverage; measured-versus-displayed range error. |
| Packet integrity | Run the sensor stream for a fixed interval through USB and Wi-Fi. | Packet rate, checksum-error percentage, disconnects, stale scans. |
| Static mapping | Place the sensor at a fixed pose in a room with known walls and obstacles. | Agreement between occupied cells and observed obstacle locations; false-obstacle count. |
| Pose-supported mapping | Move the platform through a known path while supplying pose or odometry. | Continuity of walls and obstacle placement; visible trajectory consistency. |
| Tilt sensitivity | Repeat a static scene at controlled roll/pitch angles below and above the configured thresholds. | Warning/rejection status and change in map artefacts. |
| Repeatability | Repeat the same scan path at least three times. | Similarity of obstacle placement and stability of diagnostic metrics. |
| Storage and display | Save the map and export the browser visualisation. | Valid PGM/YAML files, successful SD status, and readable PNG. |
| Optional ROS 2 SLAM | Run RF2O and SLAM Toolbox only after the sensor stream is stable. | `/scan`, `/odom`, `/map`, and trajectory availability; loop-closure behaviour if exercised. |

For fixed-pose tests, map quality is assessed by checking whether major boundaries and obstacles appear in their expected relative positions and whether false occupied cells persist after filtering. For moving tests, the primary measure is consistency: repeated observations of the same physical boundary should align rather than forming multiple displaced walls. If a ground-truth path or measured reference points are available, positional error can be reported as the Euclidean distance between the estimated and reference coordinates:

$$
e_p = \sqrt{(x_e-x_g)^2+(y_e-y_g)^2}.
$$

The test report should state the map resolution, pose source, platform motion, environmental layout, distance travelled, number of repetitions, and any packet-loss or tilt events. This information is required to make the Chapter 4 results reproducible and to separate sensing limitations from localisation limitations.

## 3.9 Chapter Summary

This chapter presented a staged methodology for a LiDAR-based GPS-denied mapping system. The approach verifies the sensor and communication path first, processes and validates LiDAR frames on the STM32, uses attitude-aware pose-supported occupancy-grid insertion, and provides browser, SD-card, and optional ROS 2 interfaces for inspection and evaluation. The next chapter reports the observed performance using the stated test cases and does not infer autonomous-flight capability from mapping results alone.

## References

[1] H. Durrant-Whyte and T. Bailey, “Simultaneous localization and mapping: Part I,” *IEEE Robotics & Automation Magazine*, vol. 13, no. 2, pp. 99-110, 2006.

[2] S. Thrun, W. Burgard, and D. Fox, *Probabilistic Robotics*. Cambridge, MA: MIT Press, 2005.

[3] J. C. Ho, S. K. Phang, and H. K. Mun, “2-D UAV navigation solution with LIDAR sensor under GPS-denied environment,” *Journal of Physics: Conference Series*, 2021, doi: 10.1088/1742-6596/2120/1/012026.

[4] S. O. H. Madgwick, “An efficient orientation filter for inertial and inertial/magnetic sensor arrays,” University of Bristol, Internal Report, 2010.
