# WiFi Connection Guide for LiDAR Mapping App

This guide explains how to connect the LiDAR mapping web app via WiFi using the ESP-01 WiFi module on the STM32 microcontroller.

## Architecture Overview

```
STM32 Nucleo G474RE (ESP-01 AP Mode)
        ↓
    TCP Server (192.168.4.1:8080)
        ↓
TCP-WebSocket Bridge (localhost:8081)
        ↓
    Web App Browser (localhost:3000 or file://)
```

## Prerequisites

1. **STM32 Firmware**: Must have WiFi support compiled with `ENABLE_WIFI_OUTPUT=1`
   - ESP-01 runs as AP with SSID: `STM32_LIDAR_MAP`
   - TCP server on port 8080
   
2. **Python 3.8+** with websockets library:
   ```bash
   pip install websockets
   ```

3. **Computer on WiFi Network**: Connected to `STM32_LIDAR_MAP` AP (or ethernet for local bridge)

## Setup Steps

### Step 1: Connect Computer to STM32 WiFi AP

1. Open your WiFi settings
2. Find and connect to: `STM32_LIDAR_MAP`
3. Password: `12345678` (defined in firmware)
4. Verify connection: IP should be in `192.168.4.x` range

### Step 2: Run TCP-to-WebSocket Bridge

The bridge converts TCP data from ESP-01 to WebSocket for browser compatibility.

```bash
cd FYP_V2/LidarMapping

# Run with default settings (ESP @ 192.168.4.1:8080, WebSocket @ localhost:8081)
python tcp_websocket_bridge.py

# Or with custom settings:
python tcp_websocket_bridge.py --esp-host 192.168.4.1 --esp-port 8080 --ws-port 8081
```

You should see output like:
```
2026-05-07 14:23:45 - INFO - TCP-WebSocket Bridge starting
2026-05-07 14:23:45 - INFO -   ESP-01 TCP: 192.168.4.1:8080
2026-05-07 14:23:45 - INFO -   WebSocket: 0.0.0.0:8081
2026-05-07 14:23:45 - INFO -   Web App: ws://localhost:8081
2026-05-07 14:23:45 - INFO - WebSocket server listening on 0.0.0.0:8081
```

### Step 3: Open Web App and Configure WiFi Connection

1. Open `index.html` in web browser (or run local dev server)
2. In the connection controls, select:
   - **Connection Mode**: WiFi (TCP Bridge)
   - **WiFi Host:Port**: `localhost:8081` (or your bridge server IP:port)
3. Click **Connect**

The app should show:
- Status: "Connected to WiFi bridge at localhost:8081"
- Live LiDAR data streaming from ESP-01

## Troubleshooting

### "WiFi connection error" or fails to connect

1. **Verify bridge is running**:
   ```bash
   python tcp_websocket_bridge.py
   ```
   Should show "WebSocket server listening on 0.0.0.0:8081"

2. **Verify ESP-01 TCP server is accessible**:
   ```bash
   # From command line (after connecting to STM32_LIDAR_MAP network)
   telnet 192.168.4.1 8080
   # Should connect without error
   ```

3. **Check firewall**: Ensure port 8081 is not blocked

4. **Verify WiFi connection**: Make sure computer is connected to `STM32_LIDAR_MAP`

### "No data received" or frozen display

1. **Check STM32 firmware**: Verify WiFi output is enabled
   - Firmware build flags: `-DENABLE_WIFI_OUTPUT=1`
   - Check STM32 USB debug output for ESP-01 initialization

2. **Verify LiDAR is running**: Check that you see data in USB Serial Monitor first

3. **Bridge logs**: Check bridge terminal for messages about forwarding data

### Slow or intermittent data

1. **WiFi signal**: Move closer to router/STM32
2. **WiFi interference**: Try different WiFi channel
3. **TCP buffer**: Bridge should have 4KB buffer; check logs for warnings

## Connection Modes

### USB Serial (Original)
- Use Web Serial API (Chrome, Edge, Opera)
- Direct serial port connection (requires serial driver)
- Supports 230400 baud
- Most reliable, lowest latency

### WiFi (New)
- Uses TCP bridge to convert to WebSocket
- Works in any modern browser (no serial driver needed)
- WiFi range limited to AP coverage
- Slightly higher latency (~50-100ms)

## Performance Notes

- **USB**: ~50-100 packets/sec, 1-2ms latency
- **WiFi**: ~40-80 packets/sec, 50-150ms latency
- **Packet format**: Identical for both (same binary protocol)

## Packet Format

Both USB and WiFi streams transmit identical packet formats:

- **Occupancy Grid** (0xAC 0x5D): 60×60 grid with resolution/origin
- **Robot State** (0xAC 0x52): x/y/yaw + trajectory points
- **Telemetry** (ASCII): POSE, IMU, SCAN_STATUS, MODE, GRID_UPDATE, PERF

## Advanced: Custom WebSocket Bridge Endpoints

If you need multiple simultaneous connections or a different network layout:

```bash
# Run bridge on a different machine in your network
python tcp_websocket_bridge.py --ws-port 8081

# From web app on different computer:
# WiFi Host:Port = 192.168.1.100:8081
```

## Reverse Connection (Phone/Tablet)

To connect from a mobile device on the same WiFi network:

1. Start TCP bridge on desktop: `python tcp_websocket_bridge.py`
2. Find desktop IP on network (e.g., `192.168.1.50`)
3. On mobile device, open web app
4. Set WiFi Host:Port to: `192.168.1.50:8081`
5. Click Connect

## Future Enhancements

- Direct ESP-01 WebSocket support (requires firmware mod)
- HTTPS/WSS with certificates
- Multi-client support with load balancing
- Data compression for lower bandwidth
- Mobile app with native TCP support

## Support & Debugging

Enable debug logging:
```bash
# With verbose WebSocket logging
python -c "import logging; logging.basicConfig(level=logging.DEBUG)" && python tcp_websocket_bridge.py
```

Check if packets are flowing:
```bash
# Monitor bridge traffic
tcpdump -i wlan0 'port 8080 or port 8081'
```

## License

Same as main LiDAR mapping project.
