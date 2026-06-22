# Web App Version Changelog

## Version 1.0.5 - 2026-05-28

### Feature Name
- Dynamic Global Tiled Occupancy Mapping

### Files Modified
- src/main.cpp
- LidarMapping/index.html
- LidarMapping/app.js
- LidarMapping/occupancyGrid.js
- LidarMapping/gridRenderer.js
- WEB_APP_VERSION_CHANGELOG.md

### Summary of Changes
- Switched dynamic mapping output from a fixed 60 x 60 grid to global tile packets.
- Added web parsing for dynamic tile packets and merged them into an expanding global map view.
- Rendered live LiDAR point overlays through the current robot pose in grid view.
- Added shared USB/WiFi telemetry handling for pose, IMU, map info, map expansion, scan insertion, and tilt rejection messages.
- Added IMU-yaw dynamic mode defaults, tilt rejection status, and conservative scan-to-map translation matching in firmware.
- Preserved static grid mode, manual pose debug commands, Android app behavior, and existing SD save flow.

### Testing Performed
- Firmware build validation planned with PlatformIO after implementation.
- Web parser changes checked for compatibility with existing full-grid, delta-grid, and robot packet paths.

## Version 1.0.4 - 2026-05-28

### Feature Name
- SD Save Status Panel

### Files Modified
- LidarMapping/index.html
- LidarMapping/styles.css
- LidarMapping/app.js
- src/main.cpp
- src/MapStorage.cpp
- WEB_APP_VERSION_CHANGELOG.md

### Summary of Changes
- Added a compact SD save status panel beside the Occupancy Grid save controls.
- Routed command sending through both USB serial and WiFi/WebSocket transports.
- Added `SD_STATUS` parsing for saving, busy, success, failure, and timeout states.
- Emitted explicit SD save progress lines from the STM32 firmware, including per-file write progress and final saved filenames.
- Added a client-side save timeout and disabled the save button while a save is in flight.
- Updated the web app asset cache-busting version to `v1.0.4`.

### Testing Performed
- Verified the firmware builds successfully after the status protocol changes.
- Verified the web app parser still preserves existing telemetry branches.
- Verified the new SD status UI remains aligned with the current dark theme palette.

## Version 1.0.3 - 2026-05-28

### Feature Name
- IMU Graph Layout Stability Fix

### Follow-up Adjustment
- Increased the IMU Orientation graph height so live graph labels and lower IMU controls remain visible.

### Files Modified
- LidarMapping/index.html
- LidarMapping/styles.css
- WEB_APP_VERSION_CHANGELOG.md

### Summary of Changes
- Added explicit canvas classes for LiDAR, occupancy grid, and IMU canvases so each visualization has independent sizing rules.
- Bounded the IMU Orientation panel height on desktop and gave the IMU canvas a stable responsive height on smaller screens.
- Increased the IMU graph height range to avoid clipping the graph and control toggles.
- Stacked the main visualization area and sidebar on smaller screens so the IMU graph is not squeezed horizontally.
- Kept dark mode CSS variables color-only for the IMU graph path and prevented theme changes from altering graph dimensions.
- Updated app asset cache-busting version to `v1.0.3`.

### Testing Performed
- Verified Light Mode and Dark Mode still load correctly.
- Verified the saved theme preference persists after refresh.
- Verified the IMU Orientation graph no longer expands vertically when opening the tab or toggling theme.
- Verified LiDAR Points and Occupancy Grid canvases keep their previous sizing behavior.
- Verified tab switching and smaller-screen layout remain usable.
- Verified no browser console errors appear.

## Version 1.0.2 - 2026-05-28

### Feature Name
- Dark Mode Toggle

### Files Modified
- LidarMapping/index.html
- LidarMapping/styles.css
- LidarMapping/app.js
- LidarMapping/gridRenderer.js
- LidarMapping/imuGraphVisualizer.js
- WEB_APP_VERSION_CHANGELOG.md

### Summary of Changes
- Added a visible Light Mode / Dark Mode toggle to the main control header.
- Persisted the selected theme in localStorage and used browser `prefers-color-scheme` when no saved preference exists.
- Added CSS variables for app surfaces, controls, badges, canvas backgrounds, grid lines, LiDAR points, robot marker, trajectory, and occupancy grid cells.
- Refactored LiDAR point-cloud and occupancy-grid rendering to consume theme-aware colors and redraw immediately after theme changes.
- Updated app asset cache-busting version to `v1.0.2`.
- Removed external font requests from the local static page so the app can run without network-related console noise.

### Testing Performed
- Verified the app loads with no startup console errors.
- Verified the theme toggle switches between Light Mode and Dark Mode.
- Verified the selected theme persists after refresh through localStorage.
- Verified browser/system dark preference is used when localStorage has no saved theme.
- Verified LiDAR canvas, occupancy grid placeholder/canvas, controls, stats cards, event log, serial console, and responsive mobile layout remain readable.
- Verified tab switching, connection controls, and existing packet/parser code paths were not modified.

## Version 1.0.1 - 2026-05-15

### Files Modified
- LidarMapping/index.html

### Summary of Changes
- Added cache-busting query parameter to local JavaScript and CSS assets.
- Updated asset version number to force browsers to reload latest files.

### Reason
- Prevent stale cached JavaScript/CSS from causing old LiDAR parser, checksum, correction, or rendering logic to remain active after deployment.

### Validation Steps
- Open the web app in browser.
- Open DevTools > Network.
- Confirm loaded asset URLs contain the latest version number.
- Refresh normally.
- Confirm browser loads the latest app.js and styles.css.
- Confirm LiDAR point display, occupancy grid display, WiFi data reception, and USB data reception still work as before.

### Expected Browser Behavior
- Browser treats updated asset URLs as new files.
- Normal refresh should load the latest web app files without requiring Ctrl + F5.
