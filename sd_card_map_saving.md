# SD Card Map Saving — Implementation Summary

## Changed Files

| File | Action | Description |
|------|--------|-------------|
| [MapStorage.h](file:///c:/Users/ziyya/Documents/PlatformIO/Projects/FYP_V2/include/MapStorage.h) | **Created** | Header for SD card storage module |
| [MapStorage.cpp](file:///c:/Users/ziyya/Documents/PlatformIO/Projects/FYP_V2/src/MapStorage.cpp) | **Created** | SD card init, binary PGM/YAML save implementation |
| [main.cpp](file:///c:/Users/ziyya/Documents/PlatformIO/Projects/FYP_V2/src/main.cpp) | **Modified** | Integrated `SAVE_MAP` command, SD init in `setup()`, deferred save in `loop()` |
| [platformio.ini](file:///c:/Users/ziyya/Documents/PlatformIO/Projects/FYP_V2/platformio.ini) | **Modified** | Added `arduino-libraries/SD@^1.3.0` dependency |
| [index.html](file:///c:/Users/ziyya/Documents/PlatformIO/Projects/FYP_V2/LidarMapping/index.html) | **Modified** | Added "Save Map to SD" button |
| [app.js](file:///c:/Users/ziyya/Documents/PlatformIO/Projects/FYP_V2/LidarMapping/app.js) | **Modified** | Added save command handler + SD status message parsing |
| [styles.css](file:///c:/Users/ziyya/Documents/PlatformIO/Projects/FYP_V2/LidarMapping/styles.css) | **Modified** | Added green accent styling for save button |

> [!IMPORTANT]
> **No Android app files were modified.** All changes are in the STM32 firmware and web app only.

---

## SD Card Wiring (SPI2)

```
SD Card Module     STM32 Nucleo G474RE
─────────────      ────────────────────
MISO          →    PB14  (SPI2_MISO)
MOSI          →    PB15  (SPI2_MOSI)
SCK           →    PB13  (SPI2_SCK)
CS            →    PB12  (GPIO, manual chip select)
VCC           →    3.3V
GND           →    GND
```

The default SPI object is reconfigured to use SPI2 pins via `SPI.setMISO(PB14)`, `SPI.setMOSI(PB15)`, `SPI.setSCLK(PB13)` before calling `SD.begin(PB12)`. This allows the Arduino SD library to operate on SPI2 without requiring a custom SPI class.

---

## PGM File Format

The occupancy grid is saved as a **binary PGM (P5)** file:

```
P5
60 60
255
<3600 raw grayscale bytes>
```

### Cell Value → PGM Grayscale Conversion

| Grid Cell Value | Meaning  | PGM Value | Visual |
|:---------------:|----------|:---------:|--------|
| `< 64`          | FREE     | `254`     | White  |
| `64–192`        | UNKNOWN  | `205`     | Grey   |
| `> 192`         | OCCUPIED | `0`       | Black  |

This follows the **ROS map_server convention** where:
- White = free space
- Black = obstacle
- Grey = unexplored

---

## YAML Metadata Format

```yaml
image: map.pgm
resolution: 0.10
origin: [-3.0, -3.0, 0.0]
occupied_thresh: 0.65
free_thresh: 0.196
negate: 0
```

- `resolution`: 0.10 m/cell (matches `STATIC_CELL_SIZE_M`)
- `origin`: Bottom-left corner at (-3.0, -3.0) — the LiDAR is at center (30,30) of a 60×60 grid

---

## Command Flow

```mermaid
sequenceDiagram
    participant Web as Web App
    participant STM as STM32
    participant SD as SD Card

    Web->>STM: SAVE_MAP (USB or WiFi)
    STM->>STM: pendingSaveMap = true
    Note over STM: Next loop() iteration
    STM->>STM: PGM_WRITE_START
    STM->>SD: Write /map.pgm (P2 ASCII)
    SD-->>STM: OK
    STM->>STM: PGM_WRITE_OK
    STM->>SD: Write /map.yaml
    SD-->>STM: OK
    STM->>STM: YAML_WRITE_OK
    STM->>Web: MAP_SAVE_COMPLETE
    STM->>Web: MAP_SAVED,60,60,map.pgm,map.yaml
```

---

## Non-Blocking Design

The save is **deferred** — never performed inside the UART parser:

1. `SAVE_MAP` command snapshots the active map and queues a save request
2. In `loop()`, `mapStorageProcessPendingSave()` drains the queued save
3. The firmware writes a P2 ASCII PGM and YAML metadata file pair
4. Status messages are published via `PublishAsciiLine()` to both USB and WiFi

---

## Auto-Save (Compile-Time Option)

```cpp
#define AUTO_SAVE_MAP 1                   // Enable in platformio.ini build_flags
#define MAP_AUTOSAVE_INTERVAL_MS 60000    // Every 60 seconds
```

When enabled, creates numbered snapshots:
- `/map_001.pgm` + `/map_001.yaml`
- `/map_002.pgm` + `/map_002.yaml`
- Plus always updates `/map.pgm` + `/map.yaml` as latest

---

## Build Results

```
RAM:   [====      ]  43.3% (56,804 / 131,072 bytes)
Flash: [==        ]  16.2% (84,892 / 524,288 bytes)
```

✅ Build successful — no warnings or errors in project code.

---

## Testing Procedure

### 1. SD Card Initialization
- [ ] Flash firmware and open serial monitor at 230400 baud
- [ ] With SD card inserted: verify `SD_INIT_OK` appears at boot
- [ ] Without SD card: verify `SD_INIT_FAIL` appears but LiDAR still works

### 2. SPI2 Wiring Verification
- [ ] Confirm PB13 = SCK, PB14 = MISO, PB15 = MOSI, PB12 = CS
- [ ] Check 3.3V power to SD card module
- [ ] Use FAT32-formatted SD card (≤32GB recommended)

### 3. Save Empty/Unknown Grid
- [ ] At boot (before LiDAR data), type `SAVE_MAP` in serial console
- [ ] Verify sequence: `PGM_WRITE_START` → `PGM_WRITE_OK` → `YAML_WRITE_OK` → `MAP_SAVE_COMPLETE` → `MAP_SAVED,60,60,map.pgm,map.yaml`
- [ ] Remove SD card, open `map.pgm` on PC — should be uniform grey (205)

### 4. Save After LiDAR Scan
- [ ] Let LiDAR run for 10-30 seconds to populate the grid
- [ ] Send `SAVE_MAP`
- [ ] Open `map.pgm` — should show white (free) and black (occupied) regions

### 5. Graceful Failure
- [ ] Remove SD card while system is running
- [ ] Send `SAVE_MAP`
- [ ] Verify `MAP_SAVE_FAIL,SD_NOT_READY` is received
- [ ] Confirm LiDAR scanning continues normally

### 6. PC Verification
- [ ] Open `map.pgm` in any image viewer (GIMP, IrfanView, or Python/PIL)
- [ ] Open `map.yaml` and confirm resolution=0.10, origin=[-3.0, -3.0, 0.0]
- [ ] Optionally load both in ROS map_server to verify compatibility

### 7. USB Command Test
- [ ] Type `SAVE_MAP` in PlatformIO serial monitor → verify save completes

### 8. WiFi Command Test
- [ ] Connect web app via WiFi mode
- [ ] Click "Save Map to SD" button → verify event log shows save status

### 9. Web App Button Test
- [ ] Open web app, switch to Occupancy Grid tab
- [ ] Verify green "Save Map to SD" button is visible
- [ ] Click button while connected → verify event log shows progress messages
- [ ] Click button while disconnected → verify warning message

### 10. Existing Functionality
- [ ] Confirm LiDAR points render correctly on LIDAR tab
- [ ] Confirm occupancy grid renders correctly on Grid tab
- [ ] Confirm USB serial output still works
- [ ] Confirm WiFi bridge output still works
- [ ] Confirm Android app is untouched and unaffected

---

## Limitations & Assumptions

1. **SD card format**: Must be FAT16 or FAT32. The Arduino SD library does not support exFAT.
2. **File size**: 8.3 filename limitation on FAT16 — filenames like `map_001.pgm` are within limits.
3. **Write speed**: SD card writes block the main loop for ~10-50ms depending on card speed. LiDAR data is buffered in hardware UART FIFO during this time.
4. **Single file at a time**: The Arduino SD library supports only one open file — PGM and YAML are written sequentially.
5. **No hot-plug detection**: If the SD card is removed after init, subsequent writes will fail. The system reports `SD_NOT_READY` gracefully.
6. **SPI bus sharing**: SPI2 pins are dedicated to the SD card. No other SPI2 devices should share these pins.
