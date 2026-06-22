# Occupancy Grid Protocol Specification

This document defines the binary packet formats for transmitting occupancy grid and robot state data from STM32 to the web app, plus the host-side SLAM ASCII status lines.

## Overview

The protocol uses two packet types:
1. **Occupancy Grid Packet** (0xAC 0x5D) - Transmits 2D grid map data
2. **Robot State Packet** (0xAC 0x52) - Transmits robot position, heading, and trajectory

Both packets use little-endian byte order for multi-byte values.

---

## Occupancy Grid Packet (0xAC 0x5D)

Transmits a 2D occupancy grid representing the environment map.

### Packet Structure

```
Byte 0-1:     0xAC 0x5D              (Packet marker)
Byte 2-3:     Width (uint16_le)      Width of grid in cells
Byte 4-5:     Height (uint16_le)     Height of grid in cells
Byte 6-9:     Resolution (float32)   Resolution in meters per cell
Byte 10-13:   Origin X (float32)     World X coordinate of grid origin in meters
Byte 14-17:   Origin Y (float32)     World Y coordinate of grid origin in meters
Byte 18+:     Cell Data              (width * height) bytes of occupancy values
Byte N-1:     Checksum (uint8)       XOR checksum of all bytes before this
```

### Cell Occupancy Values

Each cell is represented by one byte:

| Value | Meaning | Color in UI |
|-------|---------|------------|
| 0     | Unknown/unmapped | Grey |
| 1     | Free/traversable | White |
| 2     | Occupied/obstacle | Black |

### Coordinate System

- **Grid Origin**: The world coordinates (originX, originY) represent the center of the cell at grid position (0, 0)
- **Positive X**: Points to the right
- **Positive Y**: Points upward (in world coordinates)
- **Grid indexing**: Cell at grid position (gx, gy) has:
  - World X = originX + gx * resolution
  - World Y = originY + gy * resolution

### Example Packet (5x5 grid, 10cm/cell)

```
Marker:     AC 5D
Width:      05 00           (5 cells)
Height:     05 00           (5 cells)
Resolution: CD CC 4C 3D     (0.1 meters, float32 LE)
Origin X:   00 00 00 00     (0.0 meters)
Origin Y:   00 00 00 00     (0.0 meters)
Cell Data:  01 01 02 01 01  (25 bytes: mostly free with one obstacle)
            01 02 02 02 01
            01 02 02 02 01
            01 01 02 01 01
            01 01 01 01 01
Checksum:   XX              (XOR of all previous bytes)
```

### Transmission Recommendations

- Send at 5-10 Hz update rate for real-time navigation
- Consider delta updates for large grids to reduce bandwidth
- Include checksum for data integrity validation
- Timestamp data on STM32 for debugging

---

## Robot State Packet (0xAC 0x52)

Transmits the robot's current position, heading, and trajectory history.

### Packet Structure

```
Byte 0-1:     0xAC 0x52              (Packet marker)
Byte 2-5:     Position X (float32)   Robot X coordinate in meters
Byte 6-9:     Position Y (float32)   Robot Y coordinate in meters
Byte 10-13:   Heading (float32)      Robot heading in degrees (0-360)
Byte 14-17:   Display heading (float32) Arrow-only heading in degrees
Byte 18-19:   Traj Count (uint16_le) Number of trajectory points (N)
Byte 20+:     Trajectory Data        (N * 8) bytes of trajectory points
              Per point: X (float32), Y (float32) in meters
Byte M-1:     Checksum (uint8)       XOR checksum of all bytes before this
```

### Heading Convention

- **0°**: Positive X direction (right)
- **90°**: Positive Y direction (up)
- **180°**: Negative X direction (left)
- **270°**: Negative Y direction (down)

### Trajectory

The trajectory is a history of previous robot positions. The web app can visualize this as a path:
- Each point is stored as (x, y) in world coordinates
- Points should be in chronological order (oldest first)
- Maximum trajectory length depends on bandwidth constraints (typically 50-200 points)

### Example Packet (robot at 1.5, 2.0; heading 45°; 3 trajectory points)

```
Marker:       AC 52
Position X:   00 00 C0 3F  (1.5, float32 LE)
Position Y:   00 00 00 40  (2.0, float32 LE)
Heading:      CD CC 34 42  (45.0, float32 LE)
Display Hdg:  CD CC 34 42  (45.0, float32 LE)
Traj Count:   03 00        (3 points)
Trajectory:
  Point 1 X:  00 00 A0 3F  (1.25)
  Point 1 Y:  00 00 80 3F  (1.0)
  Point 2 X:  00 00 B0 3F  (1.375)
  Point 2 Y:  00 00 A0 3F  (1.25)
  Point 3 X:  00 00 C0 3F  (1.5)
  Point 3 Y:  00 00 C0 3F  (1.5)
Checksum:     XX
```

---

## Host SLAM ASCII Lines

The ROS 2 host pipeline publishes these printable lines on `/slam/status`. If a bridge forwards them to the web stream, `app.js` updates the SLAM cards and robot pose/trajectory.

```text
SLAM_STATUS,<TRACKING|LOST_NO_SCAN|LOST_NO_ODOM>,mode=<MANUAL|EXPLORING|PAUSED|E_STOP>,loop=SLAM_TOOLBOX,map_updates=<n>,map_cells=<n>,front_m=<m>
SLAM_POSE,<stamp>,<x_m>,<y_m>,<yaw_deg>,RF2O
SLAM_ACK,<message>
```

Commands accepted by the ROS 2 supervisor on `/slam/command` are:

```text
START
EXPLORE
PAUSE
STOP
RESET_MAP
SAVE_MAP
E_STOP
RESET_ESTOP
```

The web buttons emit `SLAM_START`, `SLAM_PAUSE`, `SLAM_STOP`, `SLAM_RESET_MAP`, `SLAM_SAVE_MAP`, and `SLAM_E_STOP`; the ROS supervisor accepts the optional `SLAM_` prefix.

---

## Checksum Calculation

Both packets use an XOR checksum for simple error detection:

### Algorithm

```
checksum = 0x00
for each byte B in packet (excluding checksum byte itself):
    checksum ^= B
append checksum byte to packet
```

### Example (C-like pseudocode)

```c
uint8_t calculateChecksum(const uint8_t* buf, size_t length) {
    uint8_t checksum = 0;
    for (size_t i = 0; i < length; i++) {
        checksum ^= buf[i];
    }
    return checksum;
}
```

### JavaScript Implementation

```javascript
function calculateChecksum(buf) {
    let checksum = 0;
    for (let i = 0; i < buf.length; i++) {
        checksum ^= buf[i];
    }
    return checksum;
}
```

---

## Integration on STM32

### Occupancy Grid Computation

1. Maintain a 2D array representing the grid
2. Update occupancy values based on LIDAR scans using ray-casting:
   - Mark cells as FREE along ray path from robot to detection
   - Mark cell as OCCUPIED at detection endpoint
3. Periodically send grid packet at fixed interval (5-10 Hz)

### Robot State Tracking

1. Maintain current (x, y, heading)
2. Update from odometry or SLAM algorithm
3. Maintain circular buffer of last N trajectory points
4. Send robot state packet with trajectory at same rate as grid

### Example STM32 Code Structure

```cpp
// Grid state
OccupancyGrid grid(100, 100, 0.05, -2.5, -2.5); // 100x100 cells, 5cm/cell
RobotState robotState(0, 0, 0);

// Main loop
void loop() {
    // Update grid from LIDAR data
    updateOccupancyGridFromLidar(grid, lidarData);
    
    // Update robot pose
    updateRobotPose(robotState, odometry);
    
    // Send grid packet
    if (shouldSendGrid()) {
        uint8_t packet[MAX_PACKET_SIZE];
        int length = gridToPacket(grid, packet);
        Serial.write(packet, length);
    }
    
    // Send robot state packet
    if (shouldSendRobotState()) {
        uint8_t packet[MAX_PACKET_SIZE];
        int length = robotStateToPacket(robotState, packet);
        Serial.write(packet, length);
    }
}
```

---

## Performance Considerations

### Bandwidth Calculations

For a 100×100 grid at 10 Hz:
- Grid packet: ~10.2 kB/s (10,000 cells + 18 bytes header)
- Robot state (20-point trajectory): ~8.4 kB per packet

Total: ~8-10 kB/s for both streams, acceptable at 115200 baud.

### Optimization Strategies

1. **Delta Grid Updates**: Only send changed cells
2. **Compression**: Use run-length encoding for homogeneous regions
3. **Adaptive Rate**: Reduce update rate if grid hasn't changed significantly
4. **Grid Downsampling**: Send coarser grid when zoomed out in UI

---

## Backward Compatibility

- Packet markers (0xAC 0x5D, 0xAC 0x52) are unique
- Web app parser gracefully handles unknown packet types
- Can extend with new markers without breaking existing code
- Checksum is optional validation (parser continues on mismatch)

---

## References

- LIDAR data: YDLidar AA55 packets with checksum
- Coordinate system: ROS standard (X right, Y up, Z out)
- Occupancy grid: OccGrid from ROS Nav Stack
