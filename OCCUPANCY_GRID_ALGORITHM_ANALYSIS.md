# Occupancy Grid Algorithm Analysis Report

## 1. Executive Summary
The current occupancy grid mapping system in the **FYP_V2** codebase is a multi-mode mapping solution designed for the STM32 Nucleo G474RE. It primarily implements **Mapping with Known Poses** (or assumed static pose) rather than full SLAM. The system uses a dual-grid approach: a lightweight 60×60 **Static Grid** for local obstacle avoidance and a more complex **Tiled Log-Odds Grid** for larger area mapping. Raycasting is performed using a standard Bresenham implementation, and measurements are filtered using a 3-point median filter on distance per angle bin. The system is well-suited for STM32 real-time use due to its efficient memory management and decimated update cycles.

## 2. Scope and Ignored Files
- **Analysed Codebase**: `FYP_V2` (firmware and web application).
- **Ignored Files**: All files in `FYP_V1` and unrelated assets.
- **Key Files Audited**:
    - Firmware: `main.cpp`, `dynamic_occupancy_grid.cpp/h`, `bresenham.cpp/h`, `MapStorage.cpp/h`.
    - Web App: `occupancyGrid.js`, `gridRenderer.js`, `app.js`.

## 3. Occupancy Grid Files and Functions

| File | Purpose | Key Functions |
|---|---|---|
| `main.cpp` | Orchestrates mapping pipeline, filtering, and transmission. | `UpdateOccupancyGridFromLidarPacket`, `StaticGridMarkRay`, `SendGridPacket` |
| `dynamic_occupancy_grid.cpp` | Implements core grid logic and world-to-grid conversions. | `grid_update_scan`, `lidar_point_to_world`, `world_to_grid` |
| `bresenham.cpp` | Generic line tracing algorithm. | `bresenham_line` |
| `MapStorage.cpp` | Handles SD card saving in PGM/YAML format. | `mapStorageRequestSave`, `saveMapPGM`, `saveMapYAML` |
| `occupancyGrid.js` | Web-side grid representation and binary parser. | `parseFromPacket`, `parseDeltaFromPacket` |
| `gridRenderer.js` | Canvas-based rendering of the occupancy grid. | `render`, `updateOccupancyLayer` |

## 4. End-to-End Mapping Pipeline
1.  **YDLidar Packet**: Received via `LidarSerial` (UART) in `ReadLidarRaw`.
2.  **Packet Parsing**: `WAIT_AA` -> `WAIT_55` -> `READ_REST` state machine validates checksum and extracts `lsn` (point count).
3.  **Correction**: `ApplyLidarAngleCorrection` adjusts for physical mounting offset (175°).
4.  **Filtering**:
    - **Median Filter**: 3-point median on distance per 1° angle bin (`binSamples`).
    - **Range Validation**: Points outside 0.2m - 6.0m are rejected.
    - **Tilt Rejection**: IMU data (Roll/Pitch) checked against `tiltRejectDeg` (8°).
5.  **Coordinate Conversion**:
    - `lidar_point_to_world`: Polar $(r, \theta)$ to Cartesian $(x, y)$ using robot pose.
    - `world_to_grid`: Cartesian $(x, y)$ to cell indices $(gx, gy)$ with 0.1m resolution.
6.  **Raycasting**: `grid_raytrace_free` (Dynamic) or `StaticGridMarkRay` (Static) marks cells between robot and hit point.
7.  **Grid Update**:
    - **Free Cells**: Decremented by `GRID_FREE_UPDATE_NORMAL` (-3) or `TILE_FREE_UPDATE` (-1).
    - **Occupied Cells**: Incremented by `GRID_OCC_UPDATE_NORMAL` (+8) or `TILE_OCCUPIED_UPDATE` (+3).
8.  **Transmission**:
    - **Full Grid**: Sent as `0xAC 0x5E` (Static) or `0xAC 0x54` (Tile) binary packets.
    - **Delta Grid**: Sent as `0xAC 0x5F` (changed cells only) every 100ms.
9.  **Rendering**: Web app `gridRenderer.js` draws the grid on a canvas using a 3-color palette (Free/Occupied/Unknown).
10. **SD Saving**: Snapshot taken via `mapStorageRequestSave` and written to SD card as P5 PGM + YAML metadata.

## 5. Grid Geometry and Coordinate System
- **Resolution**: 0.10 m/cell (Fixed for both Static and Tile systems).
- **Static Grid**: 60×60 cells (6.0m × 6.0m). Origin at index (30, 30).
- **Tiled Grid**: 64×64 cells per tile. 3×3 active window (192×192 cells total).
- **Coordinate System**:
    - Standard Cartesian: +X Forward, +Y Left.
    - Angle Zero: Points along +X axis.
    - Yaw: Counter-clockwise positive.
- **LiDAR Placement**: Placed at the grid center in `STATIC_MAPPING_MODE`. In `DYNAMIC_MAPPING_MODE`, robot pose defines center.

## 6. Cell State and Confidence Model
The system uses a **Log-Odds** inspired confidence model:
- **Unknown**: Initial value (0 in Dynamic, 127 in Static).
- **Free**: Negative values (Dynamic) or values < 127 (Static).
- **Occupied**: Positive values (Dynamic) or values > 127 (Static).
- **Saturation**: Clamped at [-100, 100] in `dynamic_occupancy_grid.cpp` and [-20, 20] for Tiles.
- **Thresholds for Transmission/Rendering**:
    - **Web App**: `v >= 180` (Occupied), `v < 100` (Free), else Unknown.
    - **PGM Saving**: Normalizes values to 0 (Occupied), 255 (Free), 128 (Unknown).

## 7. Raycasting and Bresenham Update Logic
- **Algorithm**: Standard Bresenham line tracing.
- **Start Cell**: Robot/LiDAR current grid position.
- **End Cell**: Calculated hit point $(gx, gy)$.
- **Logic**:
    - All cells along the ray *excluding* the endpoint are updated as **Free**.
    - The endpoint cell is updated as **Occupied**.
- **Edge Handling**: Rays exceeding map boundaries are clamped to the nearest edge cell in `grid_update_scan`.

### Worked Example:
- **LiDAR**: Position (0, 0), Yaw 0°.
- **Reading**: Distance 1.0m, Angle 0°.
- **Resolution**: 0.1m.
- **Calculations**:
    - Hit World: $(1.0, 0.0)$.
    - Hit Grid: $(30 + 1.0/0.1, 30 + 0) = (40, 30)$.
    - **Cells (31, 30) to (39, 30)**: Marked FREE (-3 confidence).
    - **Cell (40, 30)**: Marked OCCUPIED (+8 confidence).

## 8. Static Grid, Dynamic Grid, and Tiled Grid Comparison

| Grid Type | Size | Resolution | Memory Use | Update Function | Transmission | Active? | Risk |
|---|---|---|---|---|---|---|---|
| **Static** | 60×60 | 0.10 m | ~3.6 KB | `StaticGridMarkRay` | Full + Delta | Yes | Small area (6m) |
| **Dynamic** | 60×60 | 0.10 m | ~3.6 KB | `grid_update_scan` | Full (0x5E) | Yes | Redundant with Tiles |
| **Tiled** | 192×192 | 0.10 m | ~36.8 KB | `UpdateTileCell` | Tile (0x54) | Yes | Higher CPU load |

## 9. Filtering Effects on Occupancy Mapping
- **Median Filter**: Effectively removes "salt and pepper" noise from distance readings, preventing "flickering" free space updates.
- **Range Filter (0.2m - 6.0m)**: Prevents self-collision mapping (0.2m) and unreliable far-field noise (6.0m).
- **Tilt Rejection**: Crucial for drones. Rejects scans during aggressive maneuvers to prevent floor/ceiling being mapped as obstacles.
- **Decimation**: `STATIC_MAP_UPDATE_DECIMATION = 2` reduces CPU load by only updating the grid every 2nd point.

## 10. IMU and Pose Usage
- **Pose Source**: Manual (`MANUAL_POSE_MODE`) or assumed static. No odometry integration found for autonomous movement.
- **IMU Integration**:
    - **Roll/Pitch**: Used for tilt rejection.
    - **Yaw**: Used in `IMU_YAW_MODE` to rotate the scan relative to world.
- **Classification**: **Lidar-centered Occupancy Mapping with IMU-stabilized Orientation**. Not SLAM (no loop closure, no scan matching, no graph optimization).

## 11. Grid Packet Transmission and Web Rendering
- **Full Packet (0xAC 0x5E)**: Marker(2), Width(2), Height(2), Res(4), OriginX(4), OriginY(4), Data(W*H), Checksum(1).
- **Delta Packet (0xAC 0x5F)**: Marker(2), Seq(4), Count(2), [X, Y, Val] * Count, Checksum(1).
- **Web Rendering**: Uses an offscreen canvas (`occupancyCanvas`) to cache grid state. Updates only changed cells (Diffing logic in `updateOccupancyDiff`).

## 12. SD Card PGM/YAML Map Saving
- **Format**: P5 PGM (Binary) + YAML metadata.
- **Consistency**: Saved map uses a snapshot of the `staticGrid` or `occ_grid` (based on mode). Values are normalized to 3 states (0/128/255).
- **Axis Inversion**: PGM writes row-by-row. YAML specifies origin at the bottom-left corner equivalent to ROS convention.

## 13. Algorithm Correctness Assessment
- **Angle Correction**: Correctly applied at 175° offset in firmware.
- **Raycasting**: Correctly handles interior vs. endpoint updates.
- **Memory**: Safe usage of `int8_t` for confidence.
- **Potential Issues**:
    - **Double Mapping**: `StaticGrid` and `activeTiles` are both updated in some modes, increasing CPU latency.
    - **Hardcoded Resolution**: 0.1m is hardcoded; changing it requires recompilation.
    - **Lack of Odometry**: Without odometry, "Dynamic Mapping" is just static mapping that follows the robot's manually set pose.

## 14. Performance and STM32 Suitability
- **Memory**: Total grid memory < 50KB. G474 has 128KB, so this is safe.
- **CPU**: Raycasting for ~360 points per scan at 5-10Hz is manageable for a 170MHz Cortex-M4.
- **Bottlenecks**:
    - **SD Saving**: Saving a 60x60 grid is fast (~3.6KB), but YAML file open/close adds latency.
    - **UART/WiFi**: Sending a full 3.6KB grid every 500ms at 230400 baud uses ~15% bandwidth.

## 15. Validation Test Plan

| Test | Objective | Setup | Expected Result |
|---|---|---|---|
| **Wall Sweep** | Verify ray clearing. | Place drone 1m from wall. | Solid wall line + clear free space between. |
| **Corner Test** | Geometry check. | Place drone in room corner. | 90° corner rendered correctly. |
| **Tilt Test** | Filter check. | Tilt drone > 8°. | Grid updates should pause. |
| **Persistence** | Decay check. | Place obstacle, then remove. | Obstacle should fade away after ~15s. |
| **SD Match** | Save check. | Map a box, save to SD. | PGM file should look identical to Web UI. |

## 16. FYP Thesis Wording Guidance
### Recommended Wording:
- "The system implements a **probabilistic occupancy grid mapping algorithm** using a log-odds confidence model."
- "Orientation estimation is enhanced via **IMU yaw-stabilization**, allowing for mapping in environments where magnetic interference is low."
- "A **ray-casting engine based on the Bresenham algorithm** is used to clear free space and update obstacle confidence."

### Terms to Avoid:
- **"Full SLAM"**: Use "Lidar-based Mapping" instead.
- **"Autonomous Navigation"**: The current system relies on external pose updates.
- **"Real-time Loop Closure"**: Not implemented.

## 17. Prioritized Issues and Risks
1.  **Medium**: **Redundant Grid Logic**. Both `StaticGrid` and `activeTiles` are being updated in `main.cpp`, which may cause performance jitter.
2.  **Low**: **Hardcoded Resolution**. Moving to 0.05m or 0.2m requires multiple file edits.
3.  **Low**: **Decay Rate**. 15 seconds might be too fast for slow-moving drones, erasing real walls.

## 18. Recommended Next Actions
1.  **Instrumentation**: Measure `maxLoopTimeUs` during active mapping and SD saving to confirm real-time headroom.
2.  **Consolidation**: Choose either `StaticGrid` or `activeTiles` for the final version to reduce complexity.
3.  **Odometry Integration**: Implement basic wheel odometry or IMU-based dead reckoning to move beyond "Static Mapping."

## 19. Evidence Index
- **Grid Update Logic**: `main.cpp:1670` -> `dynamic_occupancy_grid.cpp:106`
- **Raycasting Implementation**: `bresenham.cpp:3`
- **Filtering Logic**: `main.cpp:1596-1614`
- **SD PGM Format**: `MapStorage.cpp:476`
- **Web UI Logic**: `app.js:1102`
- **Grid Resolution**: `dynamic_occupancy_grid.h:9` (0.10f)
