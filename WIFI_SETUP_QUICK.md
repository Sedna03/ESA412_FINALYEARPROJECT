# Quick WiFi Connection Setup

## To use WiFi mode in the LiDAR Mapping web app:

### 1. Connect to STM32 WiFi Network
- WiFi SSID: `STM32_LIDAR_MAP`
- Password: `12345678`
- Auto-assigned IP: `192.168.4.x`

### 2. Start TCP-WebSocket Bridge
```bash
cd LidarMapping
pip install websockets  # If not already installed
python tcp_websocket_bridge.py
```

Expected output:
```
INFO - WebSocket server listening on 0.0.0.0:8081
```

### 3. Open Web App
- Open `LidarMapping/index.html` in browser
- Select "WiFi (TCP Bridge)" in Connection Mode dropdown
- WiFi Host:Port field shows: `localhost:8081` (default)
- Click "Connect"

### Troubleshooting
- **Can't connect?** Make sure bridge is running and you're on `STM32_LIDAR_MAP` network
- **No data?** Check STM32 is powered on and LiDAR is running
- **Slow?** WiFi latency is normal; USB mode is faster

## For USB Mode (Original)
- Select "USB Serial" in Connection Mode
- Choose baud rate (default: 230400)
- Click "Connect" and select serial port

## File Structure
- `app.js` - Web app logic with WiFi support
- `index.html` - UI with connection mode selector
- `tcp_websocket_bridge.py` - Bridge script (run this for WiFi mode)
- `WIFI_CONNECTION_GUIDE.md` - Detailed WiFi documentation

See `WIFI_CONNECTION_GUIDE.md` for detailed instructions and troubleshooting.
