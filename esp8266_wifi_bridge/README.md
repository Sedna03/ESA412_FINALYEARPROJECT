# ESP8266 WiFi Bridge

This is separate firmware for the ESP8266. The STM32 code remains in the root
`src` folder.

By default, the ESP8266 tries the saved router WiFi settings. If no valid
settings exist, or router connection fails, it falls back to its own hotspot so
it remains reachable.

Initial router defaults are:

- SSID: `Raspberry Pi`
- Password: `03061312087`

It reads the STM32 byte stream from UART and forwards the same bytes to the
laptop over:

- TCP server: port `8080`
- WebSocket server: port `8081`
- HTTP status page: port `80`

## USB WiFi Setup Page

Open `setup.html` in Chrome or Edge, connect the ESP8266 over USB, and click
`Connect USB`.

The setup page talks to the ESP8266 using Web Serial at `460800` baud. It can:

- switch between router mode and hotspot mode
- edit hotspot SSID, password, and channel
- scan nearby router WiFi networks
- save settings to EEPROM
- apply settings immediately or reboot the ESP8266

Keep the STM32 quiet or disconnected while changing settings so setup commands
do not mix with the LiDAR UART stream.

Manual serial commands use the `CFG:` prefix:

```text
CFG:GET
CFG:SCAN
CFG:SAVE {"mode":"ap","apSsid":"STM32_LIDAR_MAP","apPassword":"12345678","apChannel":5}
CFG:SAVE {"mode":"sta","staSsid":"Your Router","staPassword":"Your Password"}
CFG:APPLY
CFG:REBOOT
```

Passwords are stored on the ESP8266 but are not echoed back by the setup page or
`CFG:GET`.

## Wiring

Use 3.3 V logic only.

| STM32 | ESP8266 |
| --- | --- |
| STM32 TX to ESP data input | ESP RX0 / GPIO3 |
| STM32 RX from ESP commands | ESP TX0 / GPIO1 |
| GND | GND |
| 3.3 V supply | 3.3 V / EN / CH_PD |

The STM32-to-ESP UART speed in this ESP firmware is `460800`.

## Build and Upload

From this folder:

```powershell
cd C:\Users\ziyya\Documents\PlatformIO\Projects\FYP_V3\esp8266_wifi_bridge
pio run -t upload
```

If your board is not a NodeMCU, edit `board = nodemcuv2` in `platformio.ini`.

## Connect From Laptop

Connect the laptop to the same `Raspberry Pi` WiFi network.

### Option A: Use the Web App Directly

Open `LidarMapping/index.html`, select `WiFi (TCP Bridge)`, and set:

```text
WiFi Host:Port = <ESP8266_IP>:8081
```

The app uses WebSocket, so it will connect to:

```text
ws://<ESP8266_IP>:8081
```

### Option B: Keep Using the Python Bridge

```powershell
cd C:\Users\ziyya\Documents\PlatformIO\Projects\FYP_V3\LidarMapping
python tcp_websocket_bridge.py --esp-host <ESP8266_IP> --esp-port 8080 --ws-port 8081
```

Then keep the web app set to:

```text
WiFi Host:Port = localhost:8081
```

## Finding the ESP8266 IP

Because `Serial` is used for the STM32 data link, this firmware does not print
debug text on the main UART except for explicit `CFG:` setup command responses.
Find the IP from the router/hotspot client list, reserve an IP for the ESP8266
MAC address, or use `setup.html` and `CFG:GET`.

The built-in LED turns on while disconnected and turns off after WiFi connects.

Open this page in a browser to confirm whether the ESP8266 is receiving bytes
from the STM32 UART:

```text
http://<ESP8266_IP>/status
```

The important counters are:

- `bytes_from_stm32_uart`: must increase when STM32 is streaming.
- `active_ws_clients`: should become `1` when the web app is connected directly.
- `bytes_to_websocket`: must increase when data is forwarded to the web app.
- `bytes_to_stm32_uart`: must increase when the web app sends commands such as `g1`.
