# Occupancy Grid Implementation Explanation

This document explains how the Occupancy Grid works in the `FYP_V2` codebase. The occupancy grid is the core component that allows the robot to build a 2D map of its environment using LiDAR data.

## 1. Data Representation

The grid is represented as a 2D array of signed 8-bit integers (`int8_t`).

- **Location**: `src/dynamic_occupancy_grid.cpp` and `include/dynamic_occupancy_grid.h`.
- **Variable**: `int8_t occ_grid[GRID_H][GRID_W]` (60x60).
- **Physical Scale**:
    - **Resolution**: 10cm per cell (`MAP_RES_M = 0.10f`).
    - **Total Size**: 6 meters x 6 meters (`MAP_SIZE_M = 6.0f`).
- **Cell Values**:
    - `0`: Unknown (unexplored area).
    - **Positive Values**: Occupied (higher means more confident). Max is `100`.
    - **Negative Values**: Free space (lower means more confident). Min is `-100`.

## 2. Coordinate Systems

Mapping involves converting between three coordinate systems:

1.  **LiDAR Coordinates (Polar)**: Distance (`distance_m`) and Angle (`angle_rad`) relative to the robot's sensor.
2.  **World Coordinates (Cartesian)**: (x, y) in meters, relative to the map's origin. The robot's position is tracked as `Pose2D (x, y, yaw)`.
3.  **Grid Coordinates (Indices)**: Integer indices `(gx, gy)` from `0` to `59`.

### Transformation Logic
- **Polar to World**: 
  Calculated in `lidar_point_to_world()`. It applies the robot's current rotation (`yaw`) and position `(x, y)` to the relative LiDAR point.
- **World to Grid**: 
  Calculated in `world_to_grid()`. The map is centered, so `(0,0)` in the world corresponds to the middle of the grid `(30, 30)`.
  ```cpp
  const float halfMap = MAP_SIZE_M * 0.5f;
  const float gridX = (x_m + halfMap) / MAP_RES_M;
  const float gridY = (y_m + halfMap) / MAP_RES_M;
  ```

## 3. Update Mechanism (The "Mapping" Process)

The grid is updated in `grid_update_scan()` every time a LiDAR packet is processed.

### Step 1: Ray-casting (Free Space Marking)
For every LiDAR hit, the algorithm assumes the space between the robot and that hit point must be empty.
- It uses the **Bresenham's Line Algorithm** (`grid_raytrace_free`) to find every grid cell along the path of the LiDAR beam.
- Each cell along this path is updated with a negative value (e.g., `-3`), increasing our confidence that the area is free.

### Step 2: Hit Marking (Obstacle Marking)
- The specific cell where the LiDAR beam reflected back is updated with a positive value (e.g., `+8`), increasing our confidence that an obstacle exists there.

### Step 3: Evidence Accumulation (Robustness)
Unlike a "hit/miss" map, this system uses **Log-Odds** or **Evidence Accumulation**:
- A single noisy LiDAR point won't immediately create a permanent obstacle.
- It takes multiple hits to reach a high "Occupied" confidence.
- Moving obstacles (like people walking) will be "cleared out" of the map because subsequent scans will mark those previously occupied cells as "free" during the ray-casting step.

## 4. Confidence Levels

The system supports different update strengths based on the scan's quality (`ScanConfidence`):
- **Normal**: Hit `+8`, Free `-3`.
- **Weak**: Hit `+3`, Free `-1` (used when the sensor data is less reliable).

## 5. Transmission and Visualization

When the grid is sent to the Web/Android app (in `main.cpp`):
- The signed `int8_t` values are converted to a simpler 2-bit or 1-byte representation for the UI.
- Values above a threshold (e.g., `> 10`) are rendered as **Occupied** (Black).
- Values below a threshold (e.g., `< -10`) are rendered as **Free** (White).
- Values near `0` are rendered as **Unknown** (Gray).

## Summary Table

| Feature | Value |
| :--- | :--- |
| **Grid Dimensions** | 60 x 60 cells |
| **Cell Size** | 10 cm |
| **Total Coverage** | 6m x 6m |
| **Value Range** | -100 to +100 |
