# LidarMapping

Live browser mapping for YDLIDAR serial data using Web Serial API.

## Features

- Connect to serial port directly from browser
- AA55 packet parsing with checksum verification
- Real-time 2D point cloud rendering
- Packets/s, points/s, checksum error stats
- In-app event log (connect/disconnect/errors/actions)
- Preset baud selector: 9600, 57600, 115200, 230400
- One-click Reset View and canvas PNG export
- Point history retention slider (1 to 10 seconds)
- Legend show/hide toggle
- Persistent stream health badge (Green/Yellow/Red)
- Packet corruption percentage trend (rolling 10-second baseline)
- Disconnect confirmation dialog

### Occupancy Grid Visualization (NEW)

- **Tabbed Views**: Toggle between LIDAR Points and Occupancy Grid
- **Grid Display**: Visualize occupancy cells (free, occupied, unknown)
- **Robot Pose**: Show robot position and heading arrow on grid
- **Trajectory**: Display robot path history
- **Configurable Parameters**: Grid width/height, resolution, origin (persisted to localStorage)
- **View Controls**: Mouse wheel zoom, click-drag pan, reset view button
- **Binary Protocol**: Receives grid (0xAC 0x5D) and robot state (0xAC 0x52) packets from STM32
- **PNG Export**: Save grid visualization to PNG file

### Host SLAM Visualization

- Shows `SLAM_STATUS` state, mode, and loop-closure backend when those ASCII lines are forwarded into the browser stream.
- Parses `SLAM_POSE,stamp,x,y,yaw,RF2O` and draws the estimated pose/trajectory using the existing grid renderer.
- Provides SLAM command buttons: start, pause, stop, reset map, save map, and emergency stop.

The browser still works without ROS 2. Firmware pose/grid packets remain the fallback/debug path.

## Run

Web Serial requires a secure context (`https://` or `http://localhost`).

From this folder, run one of:

```powershell
python -m http.server 8080
```

or

```powershell
py -m http.server 8080
```

Then open:

`http://localhost:8080`

## Browser

Use Google Chrome or Microsoft Edge (latest).

## Controls

- Connect and Disconnect control serial session state.
- Freeze pauses live point updates while keeping serial stream open.
- Reset View restores default view transform (does not clear points).
- Export PNG saves the current map canvas frame.
- History slider changes point retention window in real time.
- Show Legend toggles the fresh/older point key.
- Baud selector is locked while connected.

## Keyboard Shortcuts

- Ctrl+Shift+C: Connect
- Ctrl+Shift+D: Disconnect (with confirmation when connected)
- Ctrl+Shift+R: Reset View

Shortcuts are ignored while typing in an input/select field.

## Diagnostics

- Stream health badge uses checksum corruption rate thresholds:
	- Green: less than 2%
	- Yellow: 2% to 8%
	- Red: above 8%
- Corruption trend displays rolling per-second corruption percentages for the last 10 seconds.
- Event log timestamps key app actions and connection/runtime failures.

## STM32 side

- Keep lidar motor spinning fast enough
- Lidar UART stream should be connected to PC11/PC10 firmware path
- Typical baud: 115200

## ROS 2 SLAM side

Run the host pipeline from `ros2_ws`:

```bash
ros2 launch stm32_lidar_bridge slam_nav2.launch.py esp8266_ip:=192.168.4.1
```

The host performs RF2O scan-matching odometry and SLAM Toolbox mapping. STM32 stays responsible for reliable sensor streaming and map export.
