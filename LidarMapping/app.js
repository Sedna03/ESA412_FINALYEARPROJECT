const THEME_STORAGE_KEY = "lidarMappingTheme";
const savedInitialTheme = localStorage.getItem(THEME_STORAGE_KEY);
const systemInitialTheme = window.matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light";
document.documentElement.dataset.theme = savedInitialTheme || systemInitialTheme;

const connectBtn = document.getElementById("connectBtn");
const disconnectBtn = document.getElementById("disconnectBtn");
const freezeBtn = document.getElementById("freezeBtn");
const resetViewBtn = document.getElementById("resetViewBtn");
const exportPngBtn = document.getElementById("exportPngBtn");
const baudSelect = document.getElementById("baudSelect");
const historySlider = document.getElementById("historySlider");
const historyValue = document.getElementById("historyValue");
const legendToggle = document.getElementById("legendToggle");
const themeToggleBtn = document.getElementById("themeToggleBtn");
const themeToggleText = document.getElementById("themeToggleText");
const themeIcon = themeToggleBtn?.querySelector(".theme-icon");

// WiFi connection UI elements
const connectionModeSelect = document.getElementById("connectionModeSelect");
const usbSettings = document.getElementById("usbSettings");
const wifiSettings = document.getElementById("wifiSettings");
const wifiHostInput = document.getElementById("wifiHostInput");

// Import occupancy grid modules
import { OccupancyGrid } from "./occupancyGrid.js";
import { RobotState } from "./robotState.js";
import { GridRenderer } from "./gridRenderer.js?v=1.0.9";
import { GridConfig } from "./gridConfig.js";
import { IMUGraphVisualizer } from "./imuGraphVisualizer.js";

const statusText = document.getElementById("statusText");
const mappingModeText = document.getElementById("mappingModeText");
const yawModeText = document.getElementById("yawModeText");
const packetsText = document.getElementById("packetsText");
const errorsText = document.getElementById("errorsText");
const pointsText = document.getElementById("pointsText");
const angleText = document.getElementById("angleText");
const distanceText = document.getElementById("distanceText");
const poseXText = document.getElementById("poseXText");
const poseYText = document.getElementById("poseYText");
const poseYawText = document.getElementById("poseYawText");
const slamStatusText = document.getElementById("slamStatusText");
const slamModeText = document.getElementById("slamModeText");
const slamLoopText = document.getElementById("slamLoopText");
const imuRollText = document.getElementById("imuRollText");
const imuPitchText = document.getElementById("imuPitchText");
const imuYawText = document.getElementById("imuYawText");
const scanStatusText = document.getElementById("scanStatusText");
const scanCountsText = document.getElementById("scanCountsText");
const gridUpdateSeqText = document.getElementById("gridUpdateSeqText");
const healthBadge = document.getElementById("healthBadge");
const corruptionText = document.getElementById("corruptionText");
const corruptionTrend = document.getElementById("corruptionTrend");
const gridRateText = document.getElementById("gridRateText");
const gridTimeText = document.getElementById("gridTimeText");
const gridSizeText = document.getElementById("gridSizeText");
const gridCellsText = document.getElementById("gridCellsText");
const renderFpsText = document.getElementById("renderFpsText");
const renderTimeText = document.getElementById("renderTimeText");
const eventLogList = document.getElementById("eventLogList");

const canvas = document.getElementById("mapCanvas");
const ctx = canvas.getContext("2d");
const legend = document.querySelector(".legend");
const disconnectDialog = document.getElementById("disconnectDialog");

const EVENT_LOG_LIMIT = 200;
const CORRUPTION_TREND_LIMIT = 10;
const HEALTH_GREEN_MAX = 2;
const HEALTH_YELLOW_MAX = 8;
const MAX_RANGE_MM = 8000;
const MONITOR_LOG_LIMIT = 180;
const GRID_RENDER_MAX_FPS = 10;
const GRID_RENDER_INTERVAL_MS = 1000 / GRID_RENDER_MAX_FPS;
const UI_REFRESH_INTERVAL_MS = 1000;
const MONITOR_FLUSH_INTERVAL_MS = 300;
const CHECKSUM_DEBUG = false;
const intensityToggle = document.getElementById("intensityToggle");
const ROBOT_ARROW_DISPLAY_OFFSET_DEG = 0;
// Correction ownership:
// - LiDAR packet angles are already corrected in STM32 BuildCorrectedLidarPacket().
// - Robot heading packets are already corrected in STM32 SyncYawSource().
// Keep both web offsets at zero to avoid applying either correction twice.
const WEB_LIDAR_PACKET_OFFSET_DEG = 0;
const WEB_IMU_PACKET_OFFSET_DEG = 0;
const SCAN_POINTS_FRAME = "global";
const SCAN53_MAX_POINTS = 120;
const SCAN53_OVERLAY_MAX_HISTORY_POINTS = 2000;
const SCAN53_MIN_PACKET_BYTES = 28;
const ROBOT_HEADING_STALE_MS = 1000;
const ROBOT_HEADING_DEADBAND_DEG = 0.75;
const ROBOT_HEADING_SMOOTH_ALPHA = 0.2;

let port = null;
let reader = null;
let running = false;
let streamFrozen = false;
let frozenAtMs = 0;

// WiFi connection variables
let websocket = null;
let connectionMode = "usb"; // "usb" or "wifi"
let wifiBuffer = new Uint8Array(0);
let wsPackets = 0;

let pointHistoryMs = 3000;

let viewScale = 1;
let viewOffsetX = 0;
let viewOffsetY = 0;

let rxBuffer = [];
let pendingPacketStartMs = null;
let lastLidarPacketTime = null;
let lastGridPacketTime = null;
let lastImuPacketTime = null;
let lastPosePacketTime = null;
let lastValidPacketTime = null;
let lastByteReceivedTime = null;
let bytesReceivedThisSecond = 0;
let bytesReceivedPerSec = 0;
let droppedBytesCount = 0;

let packetsPerSec = 0;
let errorsPerSec = 0;
let pointsPerSec = 0;
let lastStatsTick = performance.now();

let latestAngle = null;
let latestDistance = null;
let asciiLineBuffer = "";
let sweepTargetAngleDeg = null;
let sweepDisplayAngleDeg = null;
let lastRenderMs = performance.now();
let lastCorruptionPercent = null;
const corruptionTrendValues = [];
const pendingMonitorLines = [];

let gridPacketsReceived = 0;
let robotPacketsReceived = 0;
let gridChecksumErrors = 0;
let gridPacketsPerSec = 0;
let gridRenderDirty = true;
let gridInteractionActive = false;
let lastGridRenderMs = 0;
let renderFramesThisSecond = 0;
let renderTimeAccumMs = 0;
let renderSamplesThisSecond = 0;
let renderFps = 0;
let avgRenderTimeMs = 0;
let lidarPacketsReceived = 0;
let parserErrors = 0;
let parserResyncCount = 0;
let scan53RxCount = 0;
let scan53DropCount = 0;
let imuRxCount = 0;
let poseRxCount = 0;
let droppedFrames = 0;
let webRxBytes = 0;
let webValidPackets = 0;
let renderedPoints = 0;
let lidarPacketBuildsFromFw = 0;
let lidarTxAttemptsFromFw = 0;
let lidarTxSuccessFromFw = 0;
let lidarTxFailFromFw = 0;
let rawHexLogBudget = 5;
let actualGridIntervalMs = 0;
let actualRobotIntervalMs = 0;
let actualStatusIntervalMs = 0;
let lastGridPacketArriveMs = 0;
let lastRobotPacketArriveMs = 0;
let lastStatusArriveMs = 0;
let lastUiRefreshMs = performance.now();
let lastMonitorFlushMs = performance.now();
let currentMappingMode = "STATIC";
let currentYawMode = "STATIC";
let currentPose = { x: 0, y: 0, yawDeg: 0, seq: 0 };
let currentSlamStatus = { state: "OFFLINE", mode: "MANUAL", loop: "-", mapUpdates: 0 };
let currentImu = { roll: 0, pitch: 0, yaw: 0, status: "ERR", seq: 0 };
let latestImuSample = null;
let lastImuRxMs = 0;
let imuRateHz = 0;
let currentRobotHeading = { yawDeg: 0, source: "NONE", lastUpdateMs: 0 };
let displayRobotYawDeg = 0;
let displayRobotYawValid = false;
let lastPoseHeadingUpdateMs = 0;
let lastImuHeadingUpdateMs = 0;
let currentScanStatus = { status: "-", accepted: 0, low: 0, rejected: 0, seq: 0 };
let currentGridSeq = 0;
let currentSdStatus = {
  state: "READY",
  detail: "Ready",
  fileText: "",
  timestampText: "",
  seq: 0,
  pending: false,
};
let sdSaveTimeoutId = null;

const points = [];
let currentScanOverlayPoints = [];
const scanOverlayPointByCell = new Map();
let lastScan53RxMs = 0;
let lastScan53Seq = 0;

let currentTheme = "light";
let currentThemeColors = {};


// Grid and robot state
let currentGrid = null;
let currentRobotState = null;
let localGridBuffer = null; // local copy of occupancy grid for delta updates
const dynamicTiles = new Map();
let dynamicMapInfo = null;
let lastReceivedDeltaSeq = -1; // sequence number of last received delta packet (-1 = no delta yet)
let gridViewActive = false;
let gridConfig = new GridConfig();

// Delta grid packet counters
let gridDeltaPacketsReceived = 0;
let gridDeltaPacketsPerSec = 0;
let gridDeltaCellsPerSec = 0;
let gridDeltaSequenceMiss = 0;
let gridDeltaResyncCount = 0;

// Grid canvas and renderer
const gridCanvas = document.getElementById("gridCanvas");
const gridRenderer = new GridRenderer(gridCanvas);
const gridHoverInfo = document.getElementById("gridHoverInfo");

// Tab elements
const tabLidarBtn = document.getElementById("tabLidarBtn");
const tabGridBtn = document.getElementById("tabGridBtn");
const lidarViewerWrap = document.getElementById("lidarViewerWrap");
const gridViewerWrap = document.getElementById("gridViewerWrap");
const tabImuBtn = document.getElementById("tabImuBtn");
const imuViewerWrap = document.getElementById("imuViewerWrap");
const imuCanvas = document.getElementById("imuCanvas");
const imuGraphPauseBtn = document.getElementById("imuGraphPauseBtn");
const imuGraphClearBtn = document.getElementById("imuGraphClearBtn");
const imuRecalBtn = document.getElementById("imuRecalBtn");
const imuCalStatusText = document.getElementById("imuCalStatusText");
const imuCalResultValue = document.getElementById("imuCalResultValue");
const imuGraphWindowSelect = document.getElementById("imuGraphWindowSelect");
const imuShowRoll = document.getElementById("imuShowRoll");
const imuShowPitch = document.getElementById("imuShowPitch");
const imuShowYaw = document.getElementById("imuShowYaw");
let imuVisualizer = null;
let imuViewActive = false;

// Console elements
const consoleInput = document.getElementById("consoleInput");
const consoleSendBtn = document.getElementById("consoleSendBtn");
const serialMonitor = document.getElementById("serialMonitor");
const perfMetrics = document.getElementById("perfMetrics");

// Grid control elements
const gridWidthInput = document.getElementById("gridWidthInput");
const gridHeightInput = document.getElementById("gridHeightInput");
const gridResolutionInput = document.getElementById("gridResolutionInput");
const gridOriginXInput = document.getElementById("gridOriginXInput");
const gridOriginYInput = document.getElementById("gridOriginYInput");
const gridAutoZoomCheck = document.getElementById("gridAutoZoomCheck");
const tiltWarnInput = document.getElementById("tiltWarnInput");
const tiltRejectInput = document.getElementById("tiltRejectInput");
const gridResetViewBtn = document.getElementById("gridResetViewBtn");
const gridExportPngBtn = document.getElementById("gridExportPngBtn");
const modeStaticBtn = document.getElementById("modeStaticBtn");
const modeDynamicBtn = document.getElementById("modeDynamicBtn");
const manualYawBtn = document.getElementById("manualYawBtn");
const imuYawBtn = document.getElementById("imuYawBtn");
const poseResetBtn = document.getElementById("poseResetBtn");
const mapClearBtn = document.getElementById("mapClearBtn");
const requestGridBtn = document.getElementById("requestGridBtn");
const setTiltBtn = document.getElementById("setTiltBtn");
const saveMapSdBtn = document.getElementById("saveMapSdBtn");
const slamStartBtn = document.getElementById("slamStartBtn");
const slamPauseBtn = document.getElementById("slamPauseBtn");
const slamStopBtn = document.getElementById("slamStopBtn");
const slamResetBtn = document.getElementById("slamResetBtn");
const slamSaveBtn = document.getElementById("slamSaveBtn");
const slamEstopBtn = document.getElementById("slamEstopBtn");
const sdStatusText = document.getElementById("sdStatusText");
const sdStatusDetailText = document.getElementById("sdStatusDetailText");
const sdStatusTimestampText = document.getElementById("sdStatusTimestampText");
const sdStatusFileText = document.getElementById("sdStatusFileText");
const sdStatusBar = document.getElementById("sdStatusBar");
const sdStatusPanel = document.getElementById("sdStatusPanel");
const robotHeadingValue = document.getElementById("robotHeadingValue");
const robotHeadingSourceValue = document.getElementById("robotHeadingSourceValue");
const robotYawOffsetValue = document.getElementById("robotYawOffsetValue");
const robotHeadingStaleValue = document.getElementById("robotHeadingStaleValue");

const SD_SAVE_TIMEOUT_MS = 15000;

function setStatus(text) {
  statusText.textContent = text;
}

function clearSdSaveTimeout() {
  if (sdSaveTimeoutId != null) {
    clearTimeout(sdSaveTimeoutId);
    sdSaveTimeoutId = null;
  }
}

function getSdStatusTimestamp() {
  return new Date().toLocaleTimeString([], {
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
    hour12: false,
  });
}

function syncSdSaveUi() {
  if (sdStatusText) sdStatusText.textContent = currentSdStatus.detail || currentSdStatus.state;
  if (sdStatusDetailText) sdStatusDetailText.textContent = currentSdStatus.detail || "-";
  if (sdStatusTimestampText) sdStatusTimestampText.textContent = currentSdStatus.timestampText || "-";
  if (sdStatusFileText) sdStatusFileText.textContent = currentSdStatus.fileText || "-";
  if (sdStatusBar) {
    sdStatusBar.className = `sd-status-bar sd-status-${String(currentSdStatus.state || "unknown").toLowerCase()}`;
    sdStatusBar.style.width = currentSdStatus.pending ? "70%" : "100%";
  }
  if (sdStatusPanel) {
    sdStatusPanel.className = `sd-status-panel sd-panel-${String(currentSdStatus.state || "unknown").toLowerCase()}`;
  }
  if (saveMapSdBtn) {
    saveMapSdBtn.disabled = !isConnected() || currentSdStatus.pending;
    saveMapSdBtn.setAttribute("aria-busy", String(currentSdStatus.pending));
  }
}

function setSdSaveStatus(state, detail, { fileText = "", pending = false, seq = null } = {}) {
  currentSdStatus = {
    state: state || "UNKNOWN",
    detail: detail || state || "Unknown",
    fileText,
    timestampText: getSdStatusTimestamp(),
    seq: Number(seq) || 0,
    pending,
  };
  syncSdSaveUi();
}

function startSdSaveTimeout() {
  clearSdSaveTimeout();
  sdSaveTimeoutId = window.setTimeout(() => {
    setSdSaveStatus("FAILED", "Save timeout - no response from STM32", { pending: false });
    logEvent("error", "Save timeout - no response from STM32");
  }, SD_SAVE_TIMEOUT_MS);
}

async function requestSdStatus() {
  await sendSerialCommand("SD_STATUS\n");
}

async function requestSaveMapToSd() {
  if (!isConnected()) {
    logEvent("error", "Not connected to a device");
    return;
  }

  if (currentSdStatus.pending) {
    return;
  }

  setSdSaveStatus("SAVING", "Saving map to SD...", { pending: true });
  const sent = await sendSerialCommand("SAVE_MAP\n");
  if (!sent) {
    clearSdSaveTimeout();
    setSdSaveStatus("FAILED", "Failed to send SAVE_MAP command", { pending: false });
    logEvent("error", "Failed to send SAVE_MAP command");
    return;
  }

  startSdSaveTimeout();
}

function getCssVar(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

function withAlpha(color, alpha) {
  if (color.startsWith("#")) {
    const hex = color.slice(1);
    const fullHex = hex.length === 3
      ? hex.split("").map((char) => char + char).join("")
      : hex.padEnd(6, "0").slice(0, 6);
    const r = Number.parseInt(fullHex.slice(0, 2), 16);
    const g = Number.parseInt(fullHex.slice(2, 4), 16);
    const b = Number.parseInt(fullHex.slice(4, 6), 16);
    return `rgba(${r}, ${g}, ${b}, ${alpha})`;
  }

  const rgbMatch = color.match(/^rgb\(([^)]+)\)$/);
  if (rgbMatch) {
    return `rgba(${rgbMatch[1]}, ${alpha})`;
  }

  return color;
}

function readThemeColors() {
  return {
    canvasBg: getCssVar("--canvas-bg"),
    gridLine: getCssVar("--grid-line"),
    gridAxis: getCssVar("--grid-axis"),
    canvasLabelBg: getCssVar("--canvas-label-bg"),
    canvasLabelText: getCssVar("--canvas-label-text"),
    lidarPoint: getCssVar("--lidar-point"),
    lidarStalePoint: getCssVar("--lidar-stale-point"),
    robotMarker: getCssVar("--robot-marker"),
    trajectory: getCssVar("--trajectory"),
    freeCell: getCssVar("--free-cell"),
    occupiedCell: getCssVar("--occupied-cell"),
    unknownCell: getCssVar("--unknown-cell"),
  };
}

function syncThemeToggleUi(theme) {
  if (!themeToggleBtn || !themeToggleText || !themeIcon) return;

  const isDark = theme === "dark";
  themeToggleBtn.setAttribute("aria-pressed", String(isDark));
  themeToggleBtn.setAttribute("aria-label", isDark ? "Switch to Light Mode" : "Switch to Dark Mode");
  themeToggleText.textContent = isDark ? "Dark Mode" : "Light Mode";
  themeIcon.textContent = isDark ? "DK" : "LT";
}

function applyTheme(theme, { persist = false, announce = false } = {}) {
  currentTheme = theme === "dark" ? "dark" : "light";
  document.documentElement.dataset.theme = currentTheme;

  if (persist) {
    localStorage.setItem(THEME_STORAGE_KEY, currentTheme);
  }

  currentThemeColors = readThemeColors();
  gridRenderer?.setTheme?.({
    background: currentThemeColors.canvasBg,
    gridLine: currentThemeColors.gridLine,
    axis: currentThemeColors.gridAxis,
    labelBackground: currentThemeColors.canvasLabelBg,
    labelText: currentThemeColors.canvasLabelText,
    free: currentThemeColors.freeCell,
    occupied: currentThemeColors.occupiedCell,
    unknown: currentThemeColors.unknownCell,
    robot: currentThemeColors.robotMarker,
    trajectory: currentThemeColors.trajectory,
    lidarPoint: currentThemeColors.lidarPoint,
  });
  imuVisualizer?.setTheme?.({
    background: currentThemeColors.canvasBg,
    grid: withAlpha(currentThemeColors.gridLine, 0.5),
    axis: withAlpha(currentThemeColors.gridAxis, 0.8),
    text: getCssVar("--text"),
    mutedText: getCssVar("--muted-text"),
    panel: currentThemeColors.canvasLabelBg,
  });
  syncThemeToggleUi(currentTheme);
  requestGridRender(true);

  if (announce) {
    logEvent("info", `${currentTheme === "dark" ? "Dark" : "Light"} mode enabled`);
  }
}

function toggleTheme() {
  applyTheme(currentTheme === "dark" ? "light" : "dark", { persist: true, announce: true });
}

function getClockStamp() {
  return new Date().toLocaleTimeString([], {
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
    hour12: false,
  });
}

function logEvent(level, message) {
  if (!eventLogList) return;

  const empty = eventLogList.querySelector(".event-log-empty");
  if (empty) {
    empty.remove();
  }

  const item = document.createElement("li");
  item.className = `event-log-item level-${level}`;

  const stamp = document.createElement("span");
  stamp.className = "event-time";
  stamp.textContent = getClockStamp();

  const levelNode = document.createElement("span");
  levelNode.className = "event-level";
  levelNode.textContent = level.toUpperCase();

  const msg = document.createElement("span");
  msg.className = "event-message";
  msg.textContent = message;

  item.append(stamp, levelNode, msg);
  eventLogList.prepend(item);

  while (eventLogList.children.length > EVENT_LOG_LIMIT) {
    eventLogList.lastElementChild?.remove();
  }
}

function isConnected() {
  return running || Boolean(port) || (websocket && websocket.readyState === WebSocket.OPEN);
}

function syncConnectionUi() {
  const connected = isConnected();
  connectBtn.disabled = connected;
  disconnectBtn.disabled = !connected;
  freezeBtn.disabled = !connected;
  baudSelect.disabled = connected;
  if (saveMapSdBtn) {
    saveMapSdBtn.disabled = !connected || currentSdStatus.pending;
  }
}

function syncFreezeUi() {
  freezeBtn.textContent = streamFrozen ? "Resume" : "Freeze";
  freezeBtn.setAttribute("aria-pressed", String(streamFrozen));
}

function prunePoints(now = performance.now()) {
  let removeCount = 0;
  for (let i = 0; i < points.length; i++) {
    if (now - points[i].t > pointHistoryMs) {
      removeCount++;
    } else {
      break;
    }
  }
  if (removeCount > 0) {
    points.splice(0, removeCount);
  }
}

function getScanOverlayCellKey(point) {
  if (currentGrid && Number.isFinite(currentGrid.resolution) && currentGrid.resolution > 0) {
    const cellX = Math.floor((point.x - currentGrid.originX) / currentGrid.resolution);
    const cellY = Math.floor((point.y - currentGrid.originY) / currentGrid.resolution);
    return `${cellX},${cellY}`;
  }
  return `${point.x.toFixed(2)},${point.y.toFixed(2)}`;
}

function rebuildScanOverlayArray() {
  currentScanOverlayPoints = Array.from(scanOverlayPointByCell.values());
}

function clearScanOverlayPoints() {
  scanOverlayPointByCell.clear();
  currentScanOverlayPoints = [];
}

function clearGridState(reason = "Map cleared") {
  currentGrid = null;
  localGridBuffer = null;
  dynamicTiles.clear();
  dynamicMapInfo = null;
  clearScanOverlayPoints();
  lastReceivedDeltaSeq = -1;
  gridDeltaPacketsReceived = 0;
  gridDeltaSequenceMiss = 0;
  gridDeltaResyncCount = 0;
  if (gridCellsText) gridCellsText.textContent = "U:0 F:0 O:0";
  if (gridSizeText) gridSizeText.textContent = "-";
  hideGridHoverInfo();
  gridRenderer.markDirty();
  requestGridRender(true);
  setStatus(reason);
}

function hideGridHoverInfo() {
  if (gridHoverInfo) {
    gridHoverInfo.hidden = true;
  }
}

function cellLabel(value) {
  if (value === 1) return "Free";
  if (value === 2) return "Occupied";
  return "Unknown";
}

function updateGridHoverInfo(event) {
  if (!gridHoverInfo || !gridViewActive || !currentGrid || !currentRobotState) {
    hideGridHoverInfo();
    return;
  }

  const rect = gridCanvas.getBoundingClientRect();
  if (rect.width <= 0 || rect.height <= 0) {
    hideGridHoverInfo();
    return;
  }

  const canvasX = (event.clientX - rect.left) * (gridCanvas.width / rect.width);
  const canvasY = (event.clientY - rect.top) * (gridCanvas.height / rect.height);
  const layout = gridRenderer.getLayout(currentGrid);
  const anchor = gridRenderer.getViewportAnchor(currentGrid, currentRobotState);
  if (!anchor || !Number.isFinite(layout.scalePxPerMeter) || layout.scalePxPerMeter <= 0) {
    hideGridHoverInfo();
    return;
  }

  const worldX = anchor.worldX + ((canvasX - layout.cx) / layout.scalePxPerMeter);
  const worldY = anchor.worldY - ((canvasY - layout.cy) / layout.scalePxPerMeter);
  const cellX = Math.floor((worldX - currentGrid.originX) / currentGrid.resolution);
  const cellY = Math.floor((worldY - currentGrid.originY) / currentGrid.resolution);
  if (cellX < 0 || cellY < 0 || cellX >= currentGrid.width || cellY >= currentGrid.height) {
    hideGridHoverInfo();
    return;
  }

  const centerX = currentGrid.originX + (cellX + 0.5) * currentGrid.resolution;
  const centerY = currentGrid.originY + (cellY + 0.5) * currentGrid.resolution;
  const dx = centerX - currentRobotState.x;
  const dy = centerY - currentRobotState.y;
  const distanceM = Math.hypot(dx, dy);
  const value = currentGrid.cellData[(cellY * currentGrid.width) + cellX] || 0;

  gridHoverInfo.innerHTML =
    `Cell ${cellX}, ${cellY}<br>` +
    `${cellLabel(value)}<br>` +
    `Distance ${distanceM.toFixed(2)} m`;
  gridHoverInfo.hidden = false;

  const wrapRect = gridViewerWrap.getBoundingClientRect();
  const gap = 12;
  const left = Math.min(
    Math.max(event.clientX - wrapRect.left + gap, 8),
    Math.max(8, wrapRect.width - gridHoverInfo.offsetWidth - 8)
  );
  const top = Math.min(
    Math.max(event.clientY - wrapRect.top - gridHoverInfo.offsetHeight - gap, 8),
    Math.max(8, wrapRect.height - gridHoverInfo.offsetHeight - 8)
  );
  gridHoverInfo.style.left = `${left}px`;
  gridHoverInfo.style.top = `${top}px`;
}

function addPersistentScanOverlayPoints(overlay) {
  for (const point of overlay) {
    scanOverlayPointByCell.set(getScanOverlayCellKey(point), point);
  }

  while (scanOverlayPointByCell.size > SCAN53_OVERLAY_MAX_HISTORY_POINTS) {
    const oldestKey = scanOverlayPointByCell.keys().next().value;
    scanOverlayPointByCell.delete(oldestKey);
  }

  rebuildScanOverlayArray();
}

function syncLegendUi() {
  if (!legend) return;
  legend.hidden = !legendToggle.checked;
}

function setHistorySeconds(seconds) {
  const clamped = Math.min(10, Math.max(1, Number(seconds) || 3));
  pointHistoryMs = clamped * 1000;
  historyValue.textContent = `${clamped}s`;
  prunePoints();
}

function setHealthBadge(healthText, className) {
  healthBadge.textContent = healthText;
  healthBadge.className = `health ${className}`;
}

function computeHealth(corruptionPercent, sampleCount) {
  if (sampleCount <= 0 || corruptionPercent == null) {
    return { label: "UNKNOWN", className: "health-unknown" };
  }
  if (corruptionPercent < HEALTH_GREEN_MAX) {
    return { label: "GREEN", className: "health-green" };
  }
  if (corruptionPercent <= HEALTH_YELLOW_MAX) {
    return { label: "YELLOW", className: "health-yellow" };
  }
  return { label: "RED", className: "health-red" };
}

function renderCorruptionTrend() {
  if (!corruptionTrend) return;
  corruptionTrend.replaceChildren();

  const values = corruptionTrendValues.slice(-CORRUPTION_TREND_LIMIT);
  for (const value of values) {
    const bar = document.createElement("span");
    bar.className = "trend-bar";
    if (value == null) {
      bar.style.height = "8%";
      bar.classList.add("trend-empty");
    } else {
      bar.style.height = `${Math.max(8, Math.min(100, value))}%`;
      if (value < HEALTH_GREEN_MAX) {
        bar.classList.add("trend-green");
      } else if (value <= HEALTH_YELLOW_MAX) {
        bar.classList.add("trend-yellow");
      } else {
        bar.classList.add("trend-red");
      }
    }
    corruptionTrend.append(bar);
  }
}

function pushCorruptionSample(value) {
  corruptionTrendValues.push(value);
  while (corruptionTrendValues.length > CORRUPTION_TREND_LIMIT) {
    corruptionTrendValues.shift();
  }
  renderCorruptionTrend();
}

function resetView() {
  viewScale = 1;
  viewOffsetX = 0;
  viewOffsetY = 0;
  if (sweepTargetAngleDeg != null) {
    sweepDisplayAngleDeg = sweepTargetAngleDeg;
  }
  logEvent("info", "View reset to defaults");
}

  function syncGridCanvasSize() {
    const width = Math.max(1, Math.floor(gridCanvas.clientWidth || gridCanvas.width));
    const height = Math.max(1, Math.floor(gridCanvas.clientHeight || gridCanvas.height));
    let resized = false;

    if (gridCanvas.width !== width) {
      gridCanvas.width = width;
      resized = true;
    }
    if (gridCanvas.height !== height) {
      gridCanvas.height = height;
      resized = true;
    }

    if (resized) {
      gridRenderer.markDirty();
      gridRenderDirty = true;
    }

    return resized;
  }

  function requestGridRender(force = false) {
    gridRenderDirty = true;
    if (force) {
      lastGridRenderMs = 0;
    }
  }

function normalizeDegrees(value) {
  if (!Number.isFinite(value)) {
    return 0;
  }

  return ((value % 360) + 360) % 360;
}

function stabilizeYawDeg(nextYawDeg) {
  const normalizedNext = normalizeDegrees(nextYawDeg);
  if (!displayRobotYawValid) {
    displayRobotYawDeg = normalizedNext;
    displayRobotYawValid = true;
    return displayRobotYawDeg;
  }

  const delta = shortestAngleDeltaDeg(displayRobotYawDeg, normalizedNext);
  if (Math.abs(delta) < ROBOT_HEADING_DEADBAND_DEG) {
    return displayRobotYawDeg;
  }

  displayRobotYawDeg = normalizeDegrees(displayRobotYawDeg + delta * ROBOT_HEADING_SMOOTH_ALPHA);
  return displayRobotYawDeg;
}

function getRobotHeadingAgeMs(nowMs = performance.now()) {
  return currentRobotHeading.lastUpdateMs > 0 ? nowMs - currentRobotHeading.lastUpdateMs : Number.POSITIVE_INFINITY;
}

function updateRobotHeadingUi(nowMs = performance.now()) {
  const yawDeg = normalizeDegrees(currentRobotHeading.yawDeg);
  const ageMs = getRobotHeadingAgeMs(nowMs);
  const stale = ageMs > ROBOT_HEADING_STALE_MS;

  if (robotHeadingValue) {
    robotHeadingValue.textContent = `${yawDeg.toFixed(1)}°`;
  }
  if (robotHeadingSourceValue) {
    robotHeadingSourceValue.textContent = currentRobotHeading.source || "NONE";
  }
  if (robotYawOffsetValue) {
    robotYawOffsetValue.textContent = `${ROBOT_ARROW_DISPLAY_OFFSET_DEG.toFixed(1)}°`;
  }
  if (robotHeadingStaleValue) {
    robotHeadingStaleValue.textContent = stale ? "Heading stale" : "Updating";
    robotHeadingStaleValue.dataset.state = stale ? "stale" : "live";
  }
}

function syncCurrentRobotStateHeading(headingDeg, source, nowMs = performance.now()) {
  const mapHeadingDeg = normalizeDegrees(headingDeg);
  const displayHeadingDeg = normalizeDegrees(mapHeadingDeg + ROBOT_ARROW_DISPLAY_OFFSET_DEG);
  const normalizedHeadingDeg = stabilizeYawDeg(displayHeadingDeg);

  currentRobotHeading = {
    yawDeg: normalizedHeadingDeg,
    source,
    lastUpdateMs: nowMs,
  };

  if (currentRobotState) {
    currentRobotState.headingDeg = normalizedHeadingDeg;
    currentRobotState.mapHeadingDeg = mapHeadingDeg;
    currentRobotState.rawHeadingDeg = headingDeg;
    currentRobotState.imuYawOffsetDeg = WEB_IMU_PACKET_OFFSET_DEG;
    currentRobotState.yawSource = source;
    currentRobotState.lastUpdateMs = nowMs;
  }

  updateRobotHeadingUi(nowMs);
}

function syncLatestRobotHeading(nowMs = performance.now()) {
  if (lastPoseHeadingUpdateMs > 0) {
    syncCurrentRobotStateHeading(currentPose.yawDeg, "POSE", lastPoseHeadingUpdateMs);
    return;
  }

  if (lastImuHeadingUpdateMs > 0) {
    syncCurrentRobotStateHeading(currentImu.yaw, "IMU", lastImuHeadingUpdateMs);
  }
}

function syncCurrentRobotStatePosition(x, y) {
  if (!currentRobotState) {
    currentRobotState = new RobotState(x, y, currentRobotHeading.yawDeg, []);
  }

  currentRobotState.x = x;
  currentRobotState.y = y;
  currentRobotState.yawSource = currentRobotHeading.source;
  currentRobotState.lastUpdateMs = currentRobotHeading.lastUpdateMs;
  currentRobotState.yawOffsetDeg = ROBOT_ARROW_DISPLAY_OFFSET_DEG;
  currentRobotState.poseValid = true;
  appendTrajectoryPoint(x, y);
}

function appendTrajectoryPoint(x, y) {
  if (!currentRobotState || !Number.isFinite(x) || !Number.isFinite(y)) return;
  const trajectory = currentRobotState.trajectory || [];
  const last = trajectory[trajectory.length - 1];
  if (!last || Math.hypot(last.x - x, last.y - y) >= 0.03) {
    trajectory.push({ x, y });
    if (trajectory.length > 2000) {
      trajectory.splice(0, 500);
    }
  }
  currentRobotState.trajectory = trajectory;
}

function syncSlamStatusUi() {
  if (slamStatusText) slamStatusText.textContent = currentSlamStatus.state || "OFFLINE";
  if (slamModeText) slamModeText.textContent = currentSlamStatus.mode || "MANUAL";
  if (slamLoopText) slamLoopText.textContent = currentSlamStatus.loop || "-";
}

function getPoseCellCoordinates(x, y) {
  if (!Number.isFinite(x) || !Number.isFinite(y)) {
    return null;
  }

  const sourceGrid = currentGrid;
  if (sourceGrid && Number.isFinite(sourceGrid.resolution) && sourceGrid.resolution > 0) {
    const cell = sourceGrid.worldToGrid(x, y);
    return { cellX: cell.gridX, cellY: cell.gridY };
  }

  const cfg = gridConfig.getConfig();
  if (Number.isFinite(cfg.cellResolution) && cfg.cellResolution > 0) {
    return {
      cellX: Math.round((x - cfg.originX) / cfg.cellResolution),
      cellY: Math.round((y - cfg.originY) / cfg.cellResolution),
    };
  }

  return null;
}

  async function sendSerialCommand(cmdStr) {
    try {
      if (connectionMode === "wifi") {
        if (!websocket || websocket.readyState !== WebSocket.OPEN) {
          logEvent("error", "WiFi command send failed: not connected");
          return false;
        }

        websocket.send(cmdStr);
        logEvent("info", `Sent command: ${cmdStr.trim()}`);
        return true;
      }

      if (!port || !port.writable) {
        logEvent("error", "USB command send failed: port not writable");
        return false;
      }

      const writer = port.writable.getWriter();
      try {
        const data = new TextEncoder().encode(cmdStr);
        await writer.write(data);
        logEvent("info", `Sent command: ${cmdStr.trim()}`);
        return true;
      } finally {
        writer.releaseLock();
      }
    } catch (err) {
      logEvent("error", `Failed to send command: ${err.message}`);
      return false;
    }
  }

function parseTelemetryLine(line) {
  if (typeof line !== "string" || line.length === 0) {
    return false;
  }

  if (line.startsWith("[LIDAR_PIPE]")) {
    const parseField = (name) => {
      const m = line.match(new RegExp(`${name}=([0-9]+)`));
      return m ? Number(m[1]) || 0 : 0;
    };
    lidarPacketBuildsFromFw = parseField("packet_builds");
    lidarTxAttemptsFromFw = parseField("tx_attempts");
    lidarTxSuccessFromFw = parseField("tx_success");
    lidarTxFailFromFw = parseField("tx_fail");
    return true;
  }

  const parts = line.split(",");
  if (parts.length < 2) {
    return false;
  }

  const tag = parts[0];

  if (tag === "MODE" && parts.length >= 3) {
    currentMappingMode = parts[1];
    currentYawMode = parts[2];
    if (mappingModeText) mappingModeText.textContent = currentMappingMode;
    if (yawModeText) yawModeText.textContent = currentYawMode;
    if (currentMappingMode === "DYNAMIC") {
      setStatus(currentImu.status === "OK" ? "Dynamic mapping active" : "Waiting for pose/IMU data");
    }
    return true;
  }

  if (tag === "SLAM_STATUS" && parts.length >= 2) {
    const values = {};
    for (const part of parts.slice(2)) {
      const splitAt = part.indexOf("=");
      if (splitAt > 0) {
        values[part.slice(0, splitAt)] = part.slice(splitAt + 1);
      }
    }
    currentSlamStatus = {
      state: parts[1] || "UNKNOWN",
      mode: values.mode || currentSlamStatus.mode || "MANUAL",
      loop: values.loop || currentSlamStatus.loop || "-",
      mapUpdates: Number(values.map_updates) || currentSlamStatus.mapUpdates || 0,
    };
    syncSlamStatusUi();
    return true;
  }

  if (tag === "SLAM_ACK" && parts.length >= 2) {
    logEvent("info", `SLAM ${parts.slice(1).join(",")}`);
    return true;
  }

  if (tag === "SLAM_POSE" && parts.length >= 5) {
    const nowMs = performance.now();
    const x = Number(parts[2]);
    const y = Number(parts[3]);
    const yawDeg = Number(parts[4]);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(yawDeg)) {
      return true;
    }
    currentPose = { seq: Number(parts[1]) || currentPose.seq, x, y, yawDeg };
    currentRobotHeading = {
      yawDeg: normalizeDegrees(yawDeg + ROBOT_ARROW_DISPLAY_OFFSET_DEG),
      source: parts[5] || "SLAM",
      lastUpdateMs: nowMs,
    };
    syncCurrentRobotStatePosition(x, y);
    if (currentRobotState) {
      currentRobotState.headingDeg = currentRobotHeading.yawDeg;
      currentRobotState.displayHeadingDeg = currentRobotHeading.yawDeg;
      currentRobotState.mapHeadingDeg = normalizeDegrees(yawDeg);
      currentRobotState.rawHeadingDeg = yawDeg;
      currentRobotState.yawSource = currentRobotHeading.source;
      currentRobotState.lastUpdateMs = nowMs;
    }
    if (poseXText) poseXText.textContent = `${x.toFixed(3)} m`;
    if (poseYText) poseYText.textContent = `${y.toFixed(3)} m`;
    if (poseYawText) poseYawText.textContent = `${yawDeg.toFixed(1)} deg`;
    if (gridViewActive && currentGrid) requestGridRender();
    return true;
  }

  if (tag === "POSE" && parts.length >= 5) {
    const nowMs = performance.now();
    poseRxCount += 1;
    lastPosePacketTime = Date.now();
    if (lastStatusArriveMs > 0) {
      actualStatusIntervalMs = nowMs - lastStatusArriveMs;
    }
    lastStatusArriveMs = nowMs;
    const seq = Number(parts[1]) || 0;
    const x = Number(parts[2]);
    const y = Number(parts[3]);
    const yawDeg = Number(parts[4]);
    const displayYawDeg = Number(parts[5]);
    const hasDisplayYaw = Number.isFinite(displayYawDeg);

    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(yawDeg)) {
      if (currentRobotState) {
        currentRobotState.poseValid = false;
      }
      logEvent("warn", `ROBOT_POSE_INVALID, x=${parts[2]}, y=${parts[3]}, yaw=${parts[4]}`);
      return true;
    }

    const poseCell = getPoseCellCoordinates(x, y);
    if (poseCell) {
      logEvent("info", `ROBOT_POSE_RX, ${seq}, ${x.toFixed(3)}, ${y.toFixed(3)}, ${yawDeg.toFixed(1)}, ${poseCell.cellX}, ${poseCell.cellY}`);
    } else {
      logEvent("info", `ROBOT_POSE_RX, ${seq}, ${x.toFixed(3)}, ${y.toFixed(3)}, ${yawDeg.toFixed(1)}, NA, NA`);
    }
    currentPose = {
      seq,
      x,
      y,
      yawDeg,
    };
    lastPoseHeadingUpdateMs = nowMs;
    syncCurrentRobotStatePosition(currentPose.x, currentPose.y);
    if (currentRobotState) {
      currentRobotState.mapHeadingDeg = normalizeDegrees(currentPose.yawDeg);
      currentRobotState.rawHeadingDeg = currentPose.yawDeg;
    }
    if (hasDisplayYaw || nowMs - lastRobotPacketArriveMs > ROBOT_HEADING_STALE_MS) {
      const displayHeadingDeg = normalizeDegrees((hasDisplayYaw ? displayYawDeg : currentPose.yawDeg) + ROBOT_ARROW_DISPLAY_OFFSET_DEG);
      const stabilizedHeadingDeg = stabilizeYawDeg(displayHeadingDeg);
      currentRobotHeading = {
        yawDeg: stabilizedHeadingDeg,
        source: "POSE",
        lastUpdateMs: nowMs,
      };
      if (currentRobotState) {
        currentRobotState.headingDeg = stabilizedHeadingDeg;
        currentRobotState.displayHeadingDeg = displayHeadingDeg;
        currentRobotState.yawSource = "POSE";
        currentRobotState.lastUpdateMs = nowMs;
        currentRobotState.yawOffsetDeg = ROBOT_ARROW_DISPLAY_OFFSET_DEG;
      }
      updateRobotHeadingUi(nowMs);
    }
    if (poseXText) poseXText.textContent = `${currentPose.x.toFixed(3)} m`;
    if (poseYText) poseYText.textContent = `${currentPose.y.toFixed(3)} m`;
    if (poseYawText) poseYawText.textContent = `${currentPose.yawDeg.toFixed(1)} deg`;
    if (gridViewActive && currentGrid) {
      requestGridRender();
    }
    return true;
  }

  if (tag === "IMU" && parts.length >= 6) {
    const nowMs = performance.now();
    lastImuPacketTime = Date.now();
    imuRxCount += 1;
    if (lastStatusArriveMs > 0) {
      actualStatusIntervalMs = nowMs - lastStatusArriveMs;
    }
    lastStatusArriveMs = nowMs;
    currentImu = {
      seq: Number(parts[1]) || 0,
      roll: Number(parts[2]) || 0,
      pitch: Number(parts[3]) || 0,
      yaw: Number(parts[4]) || 0,
      status: parts[5] || "ERR",
    };
    if (imuRollText) imuRollText.textContent = `${currentImu.roll.toFixed(1)} deg`;
    if (imuPitchText) imuPitchText.textContent = `${currentImu.pitch.toFixed(1)} deg`;
    if (imuYawText) imuYawText.textContent = `${currentImu.yaw.toFixed(1)} deg`;
    lastImuHeadingUpdateMs = nowMs;
    syncLatestRobotHeading(nowMs);
       if (imuVisualizer) {
         imuVisualizer.updateData(currentImu.roll, currentImu.pitch, currentImu.yaw);
       }
       const imuRollValue = document.getElementById("imuRollValue");
       const imuPitchValue = document.getElementById("imuPitchValue");
       const imuYawValue = document.getElementById("imuYawValue");
       const imuStatusValue = document.getElementById("imuStatusValue");
       if (imuRollValue) imuRollValue.textContent = `${currentImu.roll.toFixed(1)}°`;
       if (imuPitchValue) imuPitchValue.textContent = `${currentImu.pitch.toFixed(1)}°`;
       if (imuYawValue) imuYawValue.textContent = `${currentImu.yaw.toFixed(1)}°`;
       if (imuStatusValue) imuStatusValue.textContent = currentImu.status === "OK" ? "OK" : "ERROR";
    return true;
  }

  // IMU calibration telemetry
  if (tag === "IMU_CAL_START") {
    let samples = null;
    if (parts.length >= 2) {
      const m = String(parts[1]).match(/samples=(\d+)/);
      if (m) samples = Number(m[1]);
    }
    if (imuCalStatusText) imuCalStatusText.textContent = samples ? `Calibrating (${samples} samples)` : "Calibrating";
    if (imuRecalBtn) {
      imuRecalBtn.disabled = true;
      imuRecalBtn.textContent = "Calibrating...";
    }
    logEvent("info", "IMU calibration started");
    return true;
  }

  if (tag === "IMU_CAL_DONE") {
    // Expect: IMU_CAL_DONE,gx_dps,gy_dps,gz_dps,accelBiasX,accelBiasY,accelBiasZ
    if (parts.length >= 7) {
      const gx = Number(parts[1]).toFixed(4);
      const gy = Number(parts[2]).toFixed(4);
      const gz = Number(parts[3]).toFixed(4);
      const ax = Number(parts[4]).toFixed(4);
      const ay = Number(parts[5]).toFixed(4);
      const az = Number(parts[6]).toFixed(4);
      if (imuCalResultValue) imuCalResultValue.textContent = `Gyro(dps): ${gx}, ${gy}, ${gz}; Accel(ms²): ${ax}, ${ay}, ${az}`;
    } else {
      if (imuCalResultValue) imuCalResultValue.textContent = "Done";
    }
    if (imuCalStatusText) imuCalStatusText.textContent = "Calibration complete";
    if (imuRecalBtn) {
      imuRecalBtn.disabled = false;
      imuRecalBtn.textContent = "Recalibrate IMU";
    }
    logEvent("info", "IMU calibration finished");
    return true;
  }

  if (tag === "IMU_STATIONARY_TEST") {
    // Expect: IMU_STATIONARY_TEST,PASS|FAIL,gx,gy,gz,accel_mag
    const result = parts.length >= 2 ? parts[1] : "UNKNOWN";
    const gx = parts.length >= 3 ? Number(parts[2]).toFixed(4) : "-";
    const gy = parts.length >= 4 ? Number(parts[3]).toFixed(4) : "-";
    const gz = parts.length >= 5 ? Number(parts[4]).toFixed(4) : "-";
    const accelMag = parts.length >= 6 ? Number(parts[5]).toFixed(4) : "-";
    if (imuCalStatusText) imuCalStatusText.textContent = `Stationary test: ${result}`;
    if (imuCalResultValue) imuCalResultValue.textContent = `gyro(dps): ${gx}, ${gy}, ${gz}; | accel_mag: ${accelMag}`;
    if (imuRecalBtn) {
      imuRecalBtn.disabled = false;
      imuRecalBtn.textContent = "Recalibrate IMU";
    }
    logEvent(result === "PASS" ? "info" : "warn", `IMU stationary test: ${result}`);
    return true;
  }

  if (tag === "SCAN_STATUS" && parts.length >= 6) {
    currentScanStatus = {
      seq: Number(parts[1]) || 0,
      status: parts[2] || "-",
      accepted: Number(parts[3]) || 0,
      low: Number(parts[4]) || 0,
      rejected: Number(parts[5]) || 0,
    };
    if (scanStatusText) scanStatusText.textContent = currentScanStatus.status;
    if (scanCountsText) {
      scanCountsText.textContent = `A:${currentScanStatus.accepted} L:${currentScanStatus.low} R:${currentScanStatus.rejected}`;
    }
    if (currentScanStatus.status === "REJECTED_TILT") {
      setStatus("Scan rejected due to tilt");
    } else if (currentMappingMode === "DYNAMIC") {
      setStatus("Dynamic mapping active");
    }
    return true;
  }

  if (tag === "SD_STATUS" && parts.length >= 3) {
    let seq = 0;
    let state = parts[1] || "UNKNOWN";
    let detail = parts[2] || state;
    let fileText = "";

    if (/^\d+$/.test(parts[1] || "")) {
      seq = Number(parts[1]) || 0;
      state = parts[2] || "UNKNOWN";
      detail = parts[3] || state;
      if (parts.length >= 6) {
        fileText = `${parts[4]}, ${parts[5]}`;
      } else if (parts.length === 5) {
        fileText = parts[4];
      }
    } else if (parts.length >= 4) {
      detail = parts[2] || state;
      if (parts.length >= 5) {
        fileText = `${parts[3]}, ${parts[4]}`;
      } else {
        fileText = parts[3] || "";
      }
    }

    const normalizedState = String(state).toUpperCase();
    const pending = normalizedState === "SAVING";
    clearSdSaveTimeout();
    setSdSaveStatus(normalizedState, detail, { fileText, pending, seq });
    if (pending) {
      startSdSaveTimeout();
    } else if (normalizedState === "SAVED" || normalizedState === "FAILED" || normalizedState === "READY" || normalizedState === "BUSY") {
      currentSdStatus.pending = false;
      syncSdSaveUi();
    }
    return true;
  }

  if (tag === "ACK" && parts.length >= 4 && parts[1] === "SAVE_MAP" && parts[2] === "QUEUED") {
    clearSdSaveTimeout();
    setSdSaveStatus("SAVING", "Saving map to SD...", { fileText: parts[3] || "", pending: true });
    startSdSaveTimeout();
    return true;
  }

  if (tag === "ERR" && parts.length >= 3 && parts[1] === "SAVE_MAP") {
    clearSdSaveTimeout();
    const reasonMap = {
      NO_MAP_DATA: "Failed to save map - no map data",
      SAVE_BUSY: "SD card busy",
      OPEN_FAILED: "Failed to save map - file open error",
      WRITE_FAILED: "Failed to save map - write error",
      TIMEOUT: "Save timeout",
    };
    const reason = reasonMap[parts[2]] || `Failed to save map - ${parts[2]}`;
    setSdSaveStatus("FAILED", reason, { pending: false });
    return true;
  }

  if (tag === "GRID_UPDATE" && parts.length >= 5) {
    const nowMs = performance.now();
    if (lastGridPacketArriveMs > 0) {
      actualGridIntervalMs = nowMs - lastGridPacketArriveMs;
    }
    lastGridPacketArriveMs = nowMs;
    currentGridSeq = Number(parts[1]) || 0;
    if (gridUpdateSeqText) gridUpdateSeqText.textContent = String(currentGridSeq);
    if (gridSizeText) gridSizeText.textContent = `${parts[2]} x ${parts[3]}`;
    return true;
  }

  if (tag === "MAP_INFO" && parts.length >= 6) {
    dynamicMapInfo = {
      width: Number(parts[1]) || 0,
      height: Number(parts[2]) || 0,
      originX: Number(parts[3]) || 0,
      originY: Number(parts[4]) || 0,
      resolution: Number(parts[5]) || 0.1,
    };
    if (gridSizeText) gridSizeText.textContent = `${dynamicMapInfo.width} x ${dynamicMapInfo.height}`;
    setStatus(currentMappingMode === "DYNAMIC" ? "Dynamic mapping active" : "Map metadata received");
    if (currentMappingMode === "DYNAMIC") {
      rebuildDynamicGridFromTiles();
      requestGridRender();
    }
    return true;
  }

  if (tag === "MAP_EXPAND" && parts.length >= 7) {
    setStatus("Map expanded");
    logEvent("info", `Map expanded: ${parts[1]}x${parts[2]} -> ${parts[3]}x${parts[4]}`);
    return true;
  }

  if (tag === "MAP_RESET") {
    clearGridState("Map cleared");
    logEvent("info", "Map reset received");
    return true;
  }

  if (tag === "SCAN_INSERT" && parts.length >= 5) {
    if (currentMappingMode === "DYNAMIC") {
      setStatus("Dynamic mapping active");
    }
    return true;
  }

  if (tag === "SCAN_REJECTED_TILT" && parts.length >= 3) {
    setStatus("Scan rejected due to tilt");
    logEvent("warn", `Scan rejected due to tilt: roll=${parts[1]} pitch=${parts[2]}`);
    return true;
  }

  if (tag === "LIDAR_PIPE" && parts.length >= 8) {
    const parseValue = (part) => {
      const fields = part.split("=");
      return Number(fields[1] || 0) || 0;
    };
    lidarPacketBuildsFromFw = parseValue(parts[4]);
    lidarTxAttemptsFromFw = parseValue(parts[5]);
    lidarTxSuccessFromFw = parseValue(parts[6]);
    lidarTxFailFromFw = parseValue(parts[7]);
    return true;
  }

  return false;
}

  function switchToLidarView() {
    gridViewActive = false;
    gridInteractionActive = false;
    tabLidarBtn.classList.add("tab-active");
    tabGridBtn.classList.remove("tab-active");
      tabImuBtn.classList.remove("tab-active");
    lidarViewerWrap.style.display = "";
    gridViewerWrap.style.display = "none";
      imuViewerWrap.style.display = "none";
      imuViewActive = false;
    gridRenderDirty = true;
    logEvent("info", "Switched to LIDAR view");
  }

  function switchToGridView() {
    // Switch to occupancy-grid mode and request STM32 to enable continuous grid streaming
    if (!gridViewActive) {
      // Send 'g1' to enable binary grid streaming and send immediately
      sendSerialCommand("g1\n");
      logEvent("info", "Enabled grid streaming (500ms packets)");
    }
    gridViewActive = true;
    gridInteractionActive = false;
    tabLidarBtn.classList.remove("tab-active");
    tabGridBtn.classList.add("tab-active");
      tabImuBtn.classList.remove("tab-active");
    lidarViewerWrap.style.display = "none";
    gridViewerWrap.style.display = "flex";
      imuViewerWrap.style.display = "none";
      imuViewActive = false;
    try {
      ctx.clearRect(0, 0, canvas.width, canvas.height);
    } catch (e) {
      // ignore if canvas not ready
    }
    syncGridCanvasSize();
    requestGridRender(true);
    logEvent("info", "Switched to Grid view - grid streaming enabled");
  }

  function ensureImuVisualizer() {
    if (imuVisualizer || !imuCanvas) {
      return;
    }

    imuVisualizer = new IMUGraphVisualizer(imuCanvas, {
      timeWindowMs: Number(imuGraphWindowSelect?.value) * 1000 || 20000,
    });
    imuVisualizer.setTheme?.({
      background: currentThemeColors.canvasBg,
      grid: withAlpha(currentThemeColors.gridLine, 0.5),
      axis: withAlpha(currentThemeColors.gridAxis, 0.8),
      text: getCssVar("--text"),
      mutedText: getCssVar("--muted-text"),
      panel: currentThemeColors.canvasLabelBg,
    });
    imuVisualizer.setVisibility({
      roll: imuShowRoll ? imuShowRoll.checked : true,
      pitch: imuShowPitch ? imuShowPitch.checked : true,
      yaw: imuShowYaw ? imuShowYaw.checked : true,
    });
    syncImuPauseUi();
    logEvent("info", "IMU graph initialized");
  }

  function switchToImuView() {
    gridViewActive = false;
    imuViewActive = true;
    tabLidarBtn.classList.remove("tab-active");
    tabGridBtn.classList.remove("tab-active");
    tabImuBtn.classList.add("tab-active");
    lidarViewerWrap.style.display = "none";
    gridViewerWrap.style.display = "none";
    imuViewerWrap.style.display = "flex";
    ensureImuVisualizer();
    logEvent("info", "Switched to IMU view");
  }

    if (imuRecalBtn) {
      imuRecalBtn.addEventListener("click", async () => {
        if (!isConnected()) {
          logEvent("error", "Not connected to device");
          return;
        }
        const confirmed = confirm("Keep the IMU stationary and start recalibration?");
        if (!confirmed) return;
        imuRecalBtn.disabled = true;
        imuRecalBtn.textContent = "Recalibrating...";
        const sent = await sendSerialCommand("IMU_RECALIBRATE\n");
        if (!sent) {
          logEvent("error", "Failed to send IMU_RECALIBRATE command");
          imuRecalBtn.disabled = false;
          imuRecalBtn.textContent = "Recalibrate IMU";
          return;
        }
        logEvent("info", "IMU recalibration command sent; monitor serial for progress");
        // Re-enable after a conservative timeout (calibration takes ~1s-2s)
        setTimeout(() => {
          imuRecalBtn.disabled = false;
          imuRecalBtn.textContent = "Recalibrate IMU";
        }, 4000);
      });
    }

  function addMonitorOutput(text, type = "output") {
    pendingMonitorLines.push({ text, type, timestamp: Date.now() });
  }

  function flushMonitorOutput() {
    if (!serialMonitor || pendingMonitorLines.length === 0) {
      return;
    }

    const fragment = document.createDocumentFragment();
    for (let i = 0; i < pendingMonitorLines.length; i++) {
      const entry = pendingMonitorLines[i];
      const line = document.createElement("div");
      line.className = `monitor-line ${entry.type}`;
      line.textContent = `[${new Date(entry.timestamp).toLocaleTimeString()}] ${entry.text}`;
      fragment.appendChild(line);
    }

    pendingMonitorLines.length = 0;
    serialMonitor.appendChild(fragment);

    while (serialMonitor.children.length > MONITOR_LOG_LIMIT) {
      serialMonitor.removeChild(serialMonitor.firstElementChild);
    }

    serialMonitor.scrollTop = serialMonitor.scrollHeight;
  }

  function sendConsoleCommand() {
    const cmd = consoleInput.value.trim();
    if (!cmd) return;
    
    if (!isConnected()) {
      addMonitorOutput("Not connected to serial device", "error");
      return;
    }

    addMonitorOutput(`> ${cmd}`, "output");
    sendSerialCommand(cmd + "\n");
    consoleInput.value = "";
    consoleInput.focus();
  }

  function sendPoseMove(forwardM, strafeM, yawDeltaDeg) {
    sendSerialCommand(`POSE_MOVE,${forwardM.toFixed(2)},${strafeM.toFixed(2)},${yawDeltaDeg.toFixed(1)}\n`);
  }

  function sendPoseReset() {
    sendSerialCommand("POSE_RESET\n");
  }

  function sendModeCommand(command) {
    sendSerialCommand(`${command}\n`);
  }

  function sendTiltLimits() {
    const warn = Number(tiltWarnInput?.value) || 5;
    const reject = Number(tiltRejectInput?.value) || 8;
    sendSerialCommand(`SET_TILT_LIMITS,${warn.toFixed(1)},${reject.toFixed(1)}\n`);
  }

  function requestGrid() {
    sendSerialCommand("REQUEST_GRID\n");
  }

  function sendSlamCommand(command) {
    sendSerialCommand(`SLAM_${command}\n`);
  }

  // Grid configuration management
  function loadGridConfigToUI() {
    const cfg = gridConfig.getConfig();
    gridWidthInput.value = cfg.gridWidth;
    gridHeightInput.value = cfg.gridHeight;
    gridResolutionInput.value = cfg.cellResolution * 100; // Convert to cm
    gridOriginXInput.value = cfg.originX;
    gridOriginYInput.value = cfg.originY;
    gridAutoZoomCheck.checked = cfg.autoZoom;
  }

  function saveGridConfigFromUI() {
    gridConfig.updateConfig({
      gridWidth: Number(gridWidthInput.value) || 10,
      gridHeight: Number(gridHeightInput.value) || 10,
      cellResolution: (Number(gridResolutionInput.value) || 5) / 100, // Convert from cm
      originX: Number(gridOriginXInput.value) || 0,
      originY: Number(gridOriginYInput.value) || 0,
      autoZoom: gridAutoZoomCheck.checked,
    });

      requestGridRender(true);
      logEvent("info", "Grid config updated");
  }

  // Grid rendering
  function renderGrid() {
    gridRenderer.render(currentGrid, currentRobotState, currentScanOverlayPoints);
  }

  // Export grid view as PNG
  function exportGridPng() {
    const filename = `occupancy-grid-${getTimestampName()}.png`;

    if (gridCanvas.toBlob) {
      gridCanvas.toBlob((blob) => {
        if (!blob) {
          logEvent("error", "Grid PNG export failed");
          return;
        }
        const url = URL.createObjectURL(blob);
        const link = document.createElement("a");
        link.href = url;
        link.download = filename;
        link.click();
        URL.revokeObjectURL(url);
        logEvent("info", `Grid PNG exported (${filename})`);
      }, "image/png");
      return;
    }

    const link = document.createElement("a");
    link.href = gridCanvas.toDataURL("image/png");
    link.download = filename;
    link.click();
    logEvent("info", `Grid PNG exported (${filename})`);
  }

function getTimestampName() {
  const now = new Date();
  const y = String(now.getFullYear());
  const m = String(now.getMonth() + 1).padStart(2, "0");
  const d = String(now.getDate()).padStart(2, "0");
  const hh = String(now.getHours()).padStart(2, "0");
  const mm = String(now.getMinutes()).padStart(2, "0");
  const ss = String(now.getSeconds()).padStart(2, "0");
  return `${y}${m}${d}-${hh}${mm}${ss}`;
}

function exportPng() {
  const filename = `lidar-scan-${getTimestampName()}.png`;

  if (canvas.toBlob) {
    canvas.toBlob((blob) => {
      if (!blob) {
        logEvent("error", "PNG export failed");
        return;
      }
      const url = URL.createObjectURL(blob);
      const link = document.createElement("a");
      link.href = url;
      link.download = filename;
      link.click();
      URL.revokeObjectURL(url);
      logEvent("info", `PNG exported (${filename})`);
    }, "image/png");
    return;
  }

  const link = document.createElement("a");
  link.href = canvas.toDataURL("image/png");
  link.download = filename;
  link.click();
  logEvent("info", `PNG exported (${filename})`);
}

function isEditableElement(target) {
  if (!(target instanceof HTMLElement)) return false;
  return target.matches("input, textarea, select, [contenteditable='true']");
}

function handleShortcuts(event) {
  if (!event.ctrlKey || !event.shiftKey || event.altKey || event.metaKey) return;
  if (isEditableElement(event.target)) return;

  const code = event.code;
  if (code === "KeyC") {
    event.preventDefault();
    connect();
    return;
  }
  if (code === "KeyD") {
    event.preventDefault();
    disconnectWithConfirmation();
    return;
  }
  if (code === "KeyR") {
    event.preventDefault();
    resetView();
  }
}

function handlePoseKeys(event) {
  if (event.ctrlKey || event.altKey || event.metaKey) return;
  if (isEditableElement(event.target)) return;

  const code = event.code;
  if (code === "KeyW") {
    event.preventDefault();
    sendPoseMove(0.10, 0.0, 0.0);
  } else if (code === "KeyS") {
    event.preventDefault();
    sendPoseMove(-0.10, 0.0, 0.0);
  } else if (code === "KeyQ") {
    event.preventDefault();
    sendPoseMove(0.0, -0.10, 0.0);
  } else if (code === "KeyE") {
    event.preventDefault();
    sendPoseMove(0.0, 0.10, 0.0);
  } else if (code === "KeyA") {
    event.preventDefault();
    sendPoseMove(0.0, 0.0, 5.0);
  } else if (code === "KeyD") {
    event.preventDefault();
    sendPoseMove(0.0, 0.0, -5.0);
  } else if (code === "KeyR") {
    event.preventDefault();
    sendPoseReset();
  }
}

function resetTransientState() {
  rxBuffer = [];
  lastLidarPacketTime = null;
  lastGridPacketTime = null;
  lastImuPacketTime = null;
  lastPosePacketTime = null;
  lastByteReceivedTime = null;
  lastValidPacketTime = Date.now();
  bytesReceivedThisSecond = 0;
  bytesReceivedPerSec = 0;
  droppedBytesCount = 0;
  asciiLineBuffer = "";
  clearSdSaveTimeout();

  points.length = 0;
  clearScanOverlayPoints();
  latestAngle = null;
  latestDistance = null;
  sweepTargetAngleDeg = null;
  sweepDisplayAngleDeg = null;

  packetsPerSec = 0;
  errorsPerSec = 0;
  pointsPerSec = 0;
  lastCorruptionPercent = null;

  corruptionTrendValues.length = 0;
  renderCorruptionTrend();
  corruptionText.textContent = "-";

  streamFrozen = false;
  syncFreezeUi();

  // Clear grid and robot state
  currentGrid = null;
  currentRobotState = null;
  dynamicTiles.clear();
  dynamicMapInfo = null;
  gridRenderer.resetView();
  
  // Reset grid packet counters
  gridPacketsReceived = 0;
  robotPacketsReceived = 0;
  gridChecksumErrors = 0;
  lidarPacketsReceived = 0;
  parserErrors = 0;
  droppedFrames = 0;
  webRxBytes = 0;
  webValidPackets = 0;
  renderedPoints = 0;
  lidarPacketBuildsFromFw = 0;
  lidarTxAttemptsFromFw = 0;
  lidarTxSuccessFromFw = 0;
  lidarTxFailFromFw = 0;
  rawHexLogBudget = 5;
  actualGridIntervalMs = 0;
  actualRobotIntervalMs = 0;
  actualStatusIntervalMs = 0;
  lastGridPacketArriveMs = 0;
  lastRobotPacketArriveMs = 0;
  lastStatusArriveMs = 0;
  lastGridPacketTime = null;
  gridPacketsPerSec = 0;
  currentMappingMode = "STATIC";
  currentYawMode = "STATIC";
  currentPose = { x: 0, y: 0, yawDeg: 0, seq: 0 };
  currentImu = { roll: 0, pitch: 0, yaw: 0, status: "ERR", seq: 0 };
  currentRobotHeading = { yawDeg: 0, source: "NONE", lastUpdateMs: 0 };
  displayRobotYawDeg = 0;
  displayRobotYawValid = false;
  lastPoseHeadingUpdateMs = 0;
  lastImuHeadingUpdateMs = 0;
  currentScanStatus = { status: "-", accepted: 0, low: 0, rejected: 0, seq: 0 };
  currentGridSeq = 0;
  currentSdStatus = {
    state: isConnected() ? "READY" : "UNKNOWN",
    detail: isConnected() ? "Ready" : "Unknown",
    fileText: "",
    timestampText: getSdStatusTimestamp(),
    seq: 0,
    pending: false,
  };

  if (gridRateText) gridRateText.textContent = "0";
  if (gridTimeText) gridTimeText.textContent = "-";
  if (gridSizeText) gridSizeText.textContent = "-";
  if (gridCellsText) gridCellsText.textContent = "-";
  if (mappingModeText) mappingModeText.textContent = currentMappingMode;
  if (yawModeText) yawModeText.textContent = currentYawMode;
  if (poseXText) poseXText.textContent = "0.000 m";
  if (poseYText) poseYText.textContent = "0.000 m";
  if (poseYawText) poseYawText.textContent = "0.0 deg";
  if (imuRollText) imuRollText.textContent = "0.0 deg";
  if (imuPitchText) imuPitchText.textContent = "0.0 deg";
  if (imuYawText) imuYawText.textContent = "0.0 deg";
  updateRobotHeadingUi();
  if (scanStatusText) scanStatusText.textContent = "-";
  if (scanCountsText) scanCountsText.textContent = "A:0 L:0 R:0";
  if (gridUpdateSeqText) gridUpdateSeqText.textContent = "0";
  gridRenderDirty = true;
  gridInteractionActive = false;
  lastGridRenderMs = 0;
  syncSdSaveUi();
}

async function askDisconnectConfirmation() {
  if (!isConnected()) return false;

  if (!disconnectDialog || typeof disconnectDialog.showModal !== "function") {
    return window.confirm("Disconnect from the serial stream?");
  }

  return new Promise((resolve) => {
    const onClose = () => {
      disconnectDialog.removeEventListener("close", onClose);
      resolve(disconnectDialog.returnValue === "confirm");
    };
    disconnectDialog.addEventListener("close", onClose, { once: true });
    disconnectDialog.showModal();
  });
}

function littleEndian16(lo, hi) {
  return lo | (hi << 8);
}

function littleEndian32At(buf, offset) {
  return (buf[offset] | (buf[offset + 1] << 8) | (buf[offset + 2] << 16) | (buf[offset + 3] << 24)) >>> 0;
}

function littleEndianFloat32At(buf, offset) {
  const view = new DataView(buf.buffer, buf.byteOffset + offset, 4);
  return view.getFloat32(0, true);
}

function normalizeAngleDeg(angleDeg) {
  let a = angleDeg % 360;
  if (a < 0) a += 360;
  return a;
}

function shortestAngleDeltaDeg(fromDeg, toDeg) {
  let delta = normalizeAngleDeg(toDeg) - normalizeAngleDeg(fromDeg);
  if (delta > 180) delta -= 360;
  if (delta < -180) delta += 360;
  return delta;
}

function getCurrentPointPoseSnapshot() {
  if (
    currentRobotState &&
    Number.isFinite(currentRobotState.x) &&
    Number.isFinite(currentRobotState.y)
  ) {
    return {
      x: currentRobotState.x,
      y: currentRobotState.y,
      yawDeg: normalizeDegrees(
        Number.isFinite(currentRobotState.mapHeadingDeg)
          ? currentRobotState.mapHeadingDeg
          : currentRobotState.headingDeg
      ),
      source: currentRobotState.yawSource || "ROBOT_STATE",
      timestamp: currentRobotState.lastUpdateMs || performance.now(),
    };
  }

  if (
    currentPose &&
    Number.isFinite(currentPose.x) &&
    Number.isFinite(currentPose.y) &&
    Number.isFinite(currentPose.yawDeg)
  ) {
    return {
      x: currentPose.x,
      y: currentPose.y,
      yawDeg: normalizeDegrees(currentPose.yawDeg),
      source: "POSE",
      timestamp: lastPoseHeadingUpdateMs || performance.now(),
    };
  }

  return null;
}

function decodeDistanceMm(buf, index, hasIntensity) {
  if (hasIntensity) {
    const base = 10 + index * 3;
    const raw = littleEndian16(buf[base + 1], buf[base + 2]);
    return raw / 4;
  }
  const base = 10 + index * 2;
  const raw = littleEndian16(buf[base], buf[base + 1]);
  return raw / 4;
}

function verifyChecksum(buf, length) {
  if (length < 10) return { valid: false, expected: 0, actual: 0 };
  const ct = buf[2];
  const lsn = buf[3];
  
  // Requirement 2: Correctly handle sync bit (0x01) vs intensity
  // In YDLidar protocol (X series), bit 0 is the Zero Packet flag, not intensity.
  const hasIntensity = false; 

  let checksum = littleEndian16(buf[0], buf[1]);
  const fsa = littleEndian16(buf[4], buf[5]);
  const lsa = littleEndian16(buf[6], buf[7]);
  const cs = littleEndian16(buf[8], buf[9]);

  checksum ^= fsa;
  checksum ^= lsa;
  checksum ^= ((lsn << 8) | ct);

  if (hasIntensity) {
    for (let i = 0; i < lsn; i += 1) {
      const base = 10 + i * 3;
      checksum ^= buf[base];
      checksum ^= littleEndian16(buf[base + 1], buf[base + 2]);
    }
  } else {
    for (let i = 0; i < lsn; i += 1) {
      const base = 10 + i * 2;
      checksum ^= littleEndian16(buf[base], buf[base + 1]);
    }
  }

  return {
    valid: (checksum & 0xffff) === cs,
    expected: cs,
    actual: checksum & 0xffff,
  };
}

function bytesToHex(buf, length, maxBytes = 32) {
  const n = Math.min(length, maxBytes);
  const parts = [];
  for (let i = 0; i < n; i += 1) {
    parts.push(buf[i].toString(16).padStart(2, "0"));
  }
  return parts.join(" ");
}

function handlePacket(buf, length) {
  lastLidarPacketTime = Date.now();
  lidarPacketsReceived += 1;
  const ct = buf[2];
  const lsn = buf[3];
  
  // Requirement 2: Correct Zero-Packet Handling
  const isZeroPacket = (ct & 0x01) !== 0;
  if (isZeroPacket) {
    const scanFreq = (ct >> 1) / 10;
    // We extract frequency but do not plot these points as measurement data
  }

  // Requirement 3: Structural Validation (LSN Sanity)
  if (lsn < 1 || lsn > 64) {
    errorsPerSec += 1;
    parserErrors += 1;
    return;
  }

  // Consistent with verifyChecksum
  const hasIntensity = false;

  const checksum = verifyChecksum(buf, length);
  if (!checksum.valid) {
    errorsPerSec += 1;
    parserErrors += 1;
    logEvent("warn", `LIDAR checksum mismatch (dropped) type=0x${ct.toString(16)} exp=0x${checksum.expected.toString(16)} act=0x${checksum.actual.toString(16)}`);
    return;
  }

  packetsPerSec += 1;
  webValidPackets += 1;
  if (gridViewActive && currentGrid) {
    requestGridRender();
  }

  const fsaRaw = littleEndian16(buf[4], buf[5]);
  const lsaRaw = littleEndian16(buf[6], buf[7]);
  const startDeg = (fsaRaw >> 1) / 64;
  const endDeg = (lsaRaw >> 1) / 64;

  // 1. Angular Sector Sanity Checks
  if (startDeg < 0 || startDeg >= 360 || endDeg < 0 || endDeg >= 360) {
    errorsPerSec += 1;
    parserErrors += 1;
    return;
  }
  let span = endDeg - startDeg;
  if (span < 0) span += 360;
  if (span <= 0 || span > 90.0) {
    errorsPerSec += 1;
    parserErrors += 1;
    return;
  }

  // 4. Strengthen Structural Validation (80% noise heuristic)
  if (lsn > 1 && !isZeroPacket) {
    let invalidCount = 0;
    for (let i = 0; i < lsn; i++) {
      const d = decodeDistanceMm(buf, i, hasIntensity);
      if (d <= 0 || d > MAX_RANGE_MM) {
        invalidCount++;
      }
    }
    if (invalidCount / lsn > 0.8) {
      errorsPerSec += 1;
      parserErrors += 1;
      // Optionally log this as telemetry noise
      if (Math.random() < 0.05) {
        logEvent("warn", `Rejected packet as telemetry noise (invalid ratio: ${(invalidCount/lsn).toFixed(2)})`);
      }
      return;
    }
  }

  const now = performance.now();
  const pointPose = getCurrentPointPoseSnapshot();
  for (let i = 0; i < lsn; i += 1) {
    // Requirement 2: Do not push Zero Packet points into history
    if (isZeroPacket) continue;

    const ratio = lsn <= 1 ? 0 : i / (lsn - 1);
    let angleDeg = startDeg + span * ratio;
    
    const distanceMm = decodeDistanceMm(buf, i, hasIntensity);
    // 2. Minimum Distance Filtering (zero remains invalid; positive sub-200 mm points are allowed)
    if (distanceMm <= 0 || distanceMm > MAX_RANGE_MM) continue;

    // NOTE: Angle correction is intentionally NOT applied here.
    // The STM32 firmware already applies ApplyLidarAngleCorrection() (angle offset + optional
    // inversion) before transmitting the corrected LiDAR packet over both USB and WiFi.
    // Applying any additional tangent/offset/geometry correction here would cause double
    // correction, making the web app display different geometry than the STM32 occupancy grid.
    // The web app is a viewer only - it must display exactly what STM32 sends.
    // Normalization only (no geometry modification):
    angleDeg = normalizeAngleDeg(angleDeg);

    if (!streamFrozen) {
      points.push({
        t: now,
        poseX: pointPose ? pointPose.x : null,
        poseY: pointPose ? pointPose.y : null,
        poseYawDeg: pointPose ? pointPose.yawDeg : null,
        poseSource: pointPose ? pointPose.source : "NONE",
        poseTimestamp: pointPose ? pointPose.timestamp : null,
        rawAngleDeg: angleDeg,
        lidarOffsetDeg: WEB_LIDAR_PACKET_OFFSET_DEG,
        angleDeg,
        distanceMm,
      });
      latestAngle = angleDeg;
      latestDistance = distanceMm;
      sweepTargetAngleDeg = angleDeg;
      if (sweepDisplayAngleDeg == null) {
        sweepDisplayAngleDeg = angleDeg;
      }
    }
    pointsPerSec += 1;
  }

  prunePoints(now);
}

function handleGridPacket(buf, length) {
  // Parse occupancy grid packet (0xAC 0x5D / 0x5E - full grid)
  try {
    const grid = OccupancyGrid.parseFromPacket(buf, length);
    if (grid) {
      currentGrid = grid;
      localGridBuffer = new Uint8Array(grid.cellData); // snapshot for local edits
      gridPacketsReceived++;
      gridPacketsPerSec++;
      lastGridPacketTime = Date.now();
      lastReceivedDeltaSeq = -1; // reset sequence on full grid
      gridDeltaResyncCount++;
      requestGridRender();
      
      // Count cell occupancy distribution for diagnostics
      let unknownCount = 0, freeCount = 0, occupiedCount = 0;
      for (let i = 0; i < grid.cellData.length; i++) {
        const val = grid.cellData[i];
        if (val === 0) unknownCount++;
        else if (val === 1) freeCount++;
        else if (val === 2) occupiedCount++;
      }
      
      // Log only every 10 packets to avoid spam
      if (gridPacketsReceived % 10 === 0 || gridPacketsReceived <= 3) {
        logEvent("info", `Grid packet #${gridPacketsReceived}: ${grid.width}x${grid.height}@${(grid.resolution * 100).toFixed(0)}cm | Unknown:${unknownCount} Free:${freeCount} Occupied:${occupiedCount}`);
      }

      if (gridSizeText) {
        gridSizeText.textContent = `${grid.width} x ${grid.height}`;
      }
      if (gridCellsText) {
        gridCellsText.textContent = `U:${unknownCount} F:${freeCount} O:${occupiedCount}`;
      }
    } else {
      gridChecksumErrors++;
      parserErrors += 1;
      logEvent("warn", "Failed to parse grid packet (checksum error)");
    }
  } catch (err) {
    gridChecksumErrors++;
    parserErrors += 1;
    logEvent("error", `Grid packet parse error: ${err.message}`);
  }
}

function rebuildDynamicGridFromTiles() {
  if (dynamicTiles.size === 0 && !dynamicMapInfo) {
    return;
  }

  let width, height, resolution, originX, originY;
  let minTileX = 0;
  let minTileY = 0;
  let tileWidth = 64;
  let tileHeight = 64;

  if (dynamicMapInfo) {
    width = dynamicMapInfo.width;
    height = dynamicMapInfo.height;
    resolution = dynamicMapInfo.resolution;
    originX = dynamicMapInfo.originX;
    originY = dynamicMapInfo.originY;
  } else {
    minTileX = Infinity;
    let maxTileX = -Infinity;
    minTileY = Infinity;
    let maxTileY = -Infinity;
    resolution = 0.1;

    for (const tile of dynamicTiles.values()) {
      minTileX = Math.min(minTileX, tile.tileX);
      maxTileX = Math.max(maxTileX, tile.tileX);
      minTileY = Math.min(minTileY, tile.tileY);
      maxTileY = Math.max(maxTileY, tile.tileY);
      tileWidth = tile.width;
      tileHeight = tile.height;
      resolution = tile.resolution;
    }

    width = (maxTileX - minTileX + 1) * tileWidth;
    height = (maxTileY - minTileY + 1) * tileHeight;
    originX = minTileX * tileWidth * resolution;
    originY = minTileY * tileHeight * resolution;
  }

  const cells = new Uint8Array(width * height);

  for (const tile of dynamicTiles.values()) {
    let offsetX, offsetY;
    if (dynamicMapInfo) {
      const tileWorldX = tile.tileX * tile.width * tile.resolution;
      const tileWorldY = tile.tileY * tile.height * tile.resolution;
      offsetX = Math.round((tileWorldX - originX) / resolution);
      offsetY = Math.round((tileWorldY - originY) / resolution);
    } else {
      // Fallback uses tile-relative offsets inside the reconstructed tile bounds.
      offsetX = (tile.tileX - minTileX) * tileWidth;
      offsetY = (tile.tileY - minTileY) * tileHeight;
    }

    for (let y = 0; y < tile.height; y++) {
      const targetY = offsetY + y;
      if (targetY < 0 || targetY >= height) {
        continue;
      }
      const srcBase = y * tile.width;
      const dstBase = targetY * width + offsetX;
      
      // Copy only if within bounds
      if (offsetX >= 0 && offsetX + tile.width <= width) {
        cells.set(tile.cellData.subarray(srcBase, srcBase + tile.width), dstBase);
      } else {
        // Safe element-by-element copy to handle partial out-of-bounds tiles
        for (let x = 0; x < tile.width; x++) {
          const targetX = offsetX + x;
          if (targetX >= 0 && targetX < width) {
            cells[dstBase + x] = tile.cellData[srcBase + x];
          }
        }
      }
    }
  }

  currentGrid = new OccupancyGrid(width, height, resolution, originX, originY, cells);
  localGridBuffer = new Uint8Array(cells);
  if (gridSizeText) gridSizeText.textContent = `${width} x ${height}`;
  if (gridCellsText) {
    let unknown = 0;
    let free = 0;
    let occupied = 0;
    for (const value of cells) {
      if (value === 1) free++;
      else if (value === 2) occupied++;
      else unknown++;
    }
    gridCellsText.textContent = `U:${unknown} F:${free} O:${occupied}`;
  }
}

function handleTilePacket(buf, length) {
  try {
    const tile = OccupancyGrid.parseTileFromPacket(buf, length);
    if (!tile) {
      gridChecksumErrors++;
      parserErrors += 1;
      logEvent("warn", "Failed to parse dynamic tile packet");
      return;
    }

    dynamicTiles.set(`${tile.tileX},${tile.tileY}`, tile);
    rebuildDynamicGridFromTiles();
    gridPacketsReceived++;
    gridPacketsPerSec++;
    lastGridPacketTime = Date.now();
    requestGridRender();

    if (gridPacketsReceived % 10 === 0 || gridPacketsReceived <= 3) {
      logEvent("info", `Tile packet #${gridPacketsReceived}: tile=(${tile.tileX},${tile.tileY}) ${tile.width}x${tile.height}`);
    }
  } catch (err) {
    gridChecksumErrors++;
    parserErrors += 1;
    logEvent("error", `Tile packet parse error: ${err.message}`);
  }
}

function handleGridDeltaPacket(buf, length) {
  // Parse delta grid packet (0xAC 0x5F - changed cells only)
  try {
    const delta = OccupancyGrid.parseDeltaFromPacket(buf, length);
    if (delta) {
      // Check for missing sequence numbers
      if (lastReceivedDeltaSeq >= 0) {
        const expectedSeq = (lastReceivedDeltaSeq + 1) & 0xFFFFFFFF; // wrap at 32-bit boundary
        if (delta.sequence !== expectedSeq) {
          gridDeltaSequenceMiss++;
          logEvent("warn", `Delta grid sequence gap: expected ${expectedSeq}, got ${delta.sequence}`);
        }
      }
      lastReceivedDeltaSeq = delta.sequence;
      lastGridPacketTime = Date.now();

      // Apply delta changes directly to currentGrid.cellData
      // Map raw 0-255 values through the same threshold as full grid:
      //   >= 135 -> OCCUPIED (2), <= 90 -> FREE (1), else -> UNKNOWN (0)
      if (currentGrid && delta.cellCount > 0) {
        for (const change of delta.changes) {
          const idx = change.y * currentGrid.width + change.x;
          if (idx >= 0 && idx < currentGrid.cellData.length) {
            const v = change.value;
            if (v >= 135) currentGrid.cellData[idx] = 2;       // occupied
            else if (v <= 90) currentGrid.cellData[idx] = 1;   // confidently free
            else currentGrid.cellData[idx] = 0;                // unknown / weakly occupied
          }
        }
        // Also update localGridBuffer for consistency
        if (localGridBuffer) {
          for (const change of delta.changes) {
            const idx = change.y * currentGrid.width + change.x;
            if (idx >= 0 && idx < localGridBuffer.length) {
              const v = change.value;
              if (v >= 135) localGridBuffer[idx] = 2;
              else if (v <= 90) localGridBuffer[idx] = 1;
              else localGridBuffer[idx] = 0;
            }
          }
        }
      }

      gridDeltaPacketsReceived++;
      gridDeltaPacketsPerSec++;
      gridDeltaCellsPerSec += delta.cellCount;
      requestGridRender();

      // Log occasionally
      if (gridDeltaPacketsReceived % 50 === 0 || gridDeltaPacketsReceived <= 3) {
        logEvent("info", `Delta grid packet #${gridDeltaPacketsReceived}: seq=${delta.sequence} cells=${delta.cellCount}`);
      }
    } else {
      gridChecksumErrors++;
      parserErrors += 1;
      logEvent("warn", "Failed to parse delta grid packet (checksum error)");
    }
  } catch (err) {
    gridChecksumErrors++;
    parserErrors += 1;
    logEvent("error", `Delta grid packet parse error: ${err.message}`);
  }
}

function handleRobotStatePacket(buf, length) {
  // Parse robot state packet (0xAC 0x52)
  try {
    const nowMs = performance.now();
    if (lastRobotPacketArriveMs > 0) {
      actualRobotIntervalMs = nowMs - lastRobotPacketArriveMs;
    }
    lastRobotPacketArriveMs = nowMs;
    const robotState = RobotState.parseFromPacket(buf, length);
    if (robotState) {
      lastPosePacketTime = Date.now();
      const mapHeadingDeg = normalizeDegrees(robotState.headingDeg);
      const displayHeadingDeg = normalizeDegrees(robotState.displayHeadingDeg + ROBOT_ARROW_DISPLAY_OFFSET_DEG);
      const stabilizedHeadingDeg = stabilizeYawDeg(displayHeadingDeg);
      robotState.headingDeg = stabilizedHeadingDeg;
      robotState.mapHeadingDeg = mapHeadingDeg;
      robotState.rawHeadingDeg = mapHeadingDeg;
      robotState.imuYawOffsetDeg = WEB_IMU_PACKET_OFFSET_DEG;
      robotState.yawSource = "POSE";
      robotState.lastUpdateMs = nowMs;
      robotState.yawOffsetDeg = ROBOT_ARROW_DISPLAY_OFFSET_DEG;
      robotState.poseValid = true;
      currentRobotState = robotState;
      currentRobotHeading = {
        yawDeg: stabilizedHeadingDeg,
        source: "POSE",
        lastUpdateMs: nowMs,
      };
      currentPose = {
        seq: currentPose.seq,
        x: robotState.x,
        y: robotState.y,
        yawDeg: mapHeadingDeg,
      };
      lastPoseHeadingUpdateMs = nowMs;
      updateRobotHeadingUi(nowMs);
      if (robotPacketsReceived % 10 === 0 || robotPacketsReceived <= 2) {
        const robotCell = getPoseCellCoordinates(robotState.x, robotState.y);
        if (robotCell) {
          logEvent("info", `ROBOT_POSE_RX, binary, ${robotState.x.toFixed(3)}, ${robotState.y.toFixed(3)}, ${robotState.headingDeg.toFixed(1)}, ${robotCell.cellX}, ${robotCell.cellY}`);
        }
      }
      robotPacketsReceived++;
      if (gridViewActive && currentGrid) {
        requestGridRender();
      }
      // Log occasionally to avoid spam
      if (robotPacketsReceived % 10 === 0 || robotPacketsReceived <= 2) {
        logEvent("info", `Robot packet #${robotPacketsReceived}: pos=(${robotState.x.toFixed(2)}, ${robotState.y.toFixed(2)}) heading=${robotState.headingDeg.toFixed(0)}° traj=${robotState.trajectory.length}`);
      }
    } else {
      parserErrors += 1;
      logEvent("warn", "Failed to parse robot state packet");
    }
  } catch (err) {
    parserErrors += 1;
    logEvent("error", `Robot packet parse error: ${err.message}`);
  }
}

function handleScanOverlayPacket(buf, length) {
  try {
    if (length < 28 || buf[0] !== 0xac || buf[1] !== 0x53) {
      parserErrors += 1;
      return;
    }

    let checksum = 0;
    for (let i = 0; i < length - 1; i += 1) {
      checksum ^= buf[i];
    }
    if (checksum !== buf[length - 1]) {
      parserErrors += 1;
      logEvent("warn", "Scan overlay packet checksum mismatch");
      return;
    }

    const seq = littleEndian32At(buf, 4);
    const count = littleEndian16(buf[12], buf[13]);
    const expectedLength = 28 + count * 8;
    if (count > SCAN53_MAX_POINTS || length !== expectedLength) {
      parserErrors += 1;
      logEvent("warn", `Scan overlay packet length mismatch seq=${seq} count=${count} length=${length} expected=${expectedLength}`);
      return;
    }

    const robotX = littleEndianFloat32At(buf, 15);
    const robotY = littleEndianFloat32At(buf, 19);
    const robotYawDeg = normalizeDegrees(littleEndianFloat32At(buf, 23));
    const overlay = [];
    let offset = 27;
    const now = performance.now();
    for (let i = 0; i < count; i += 1) {
      const x = littleEndianFloat32At(buf, offset);
      const y = littleEndianFloat32At(buf, offset + 4);
      offset += 8;
      if (!Number.isFinite(x) || !Number.isFinite(y)) {
        continue;
      }
      overlay.push({
        t: now,
        frame: SCAN_POINTS_FRAME,
        x,
        y,
        poseX: robotX,
        poseY: robotY,
        poseYawDeg: robotYawDeg,
        poseSource: "SCAN_OVERLAY_PACKET",
        sequence: seq,
      });
    }

    lastScan53RxMs = now;
    addPersistentScanOverlayPoints(overlay);
    if (gridViewActive && currentGrid) {
      requestGridRender();
    }
  } catch (err) {
    parserErrors += 1;
    logEvent("error", `Scan overlay packet parse error: ${err.message}`);
  }
}

function verifyXorChecksum(buf, length) {
  if (length < 3) return false;
  let checksum = 0;
  for (let i = 0; i < length - 1; i++) {
    checksum ^= buf[i];
  }
  return checksum === buf[length - 1];
}

function parseBuffer() {
  while (rxBuffer.length >= 2) {
    const b0 = rxBuffer[0];
    const b1 = rxBuffer[1];
    
    let expectedLen = 0;
    let isLidar = false;
    let isRobot = false;
    let isGrid = false;
    let isDelta = false;
    let isTile = false;
    let isOverlay = false;

    if (b0 === 0xAA && b1 === 0x55) {
      isLidar = true;
      if (rxBuffer.length < 10) {
        expectedLen = 10;
      } else {
        const ct = rxBuffer[2];
        const lsn = rxBuffer[3];
        const bytesPerPoint = 2; 
        expectedLen = 10 + bytesPerPoint * lsn;

        if (lsn === 0 || lsn > 64) {
          rxBuffer.shift();
          droppedBytesCount++;
          parserErrors++;
          parserResyncCount++;
          pendingPacketStartMs = null;
          continue;
        }
      }
    } else if (b0 === 0xAC) {
      if (b1 === 0x52) { // Robot state
        isRobot = true;
        if (rxBuffer.length < 20) {
          expectedLen = 20;
        } else {
          const trajCount = rxBuffer[18] | (rxBuffer[19] << 8);
          if (trajCount > 100) {
            rxBuffer.shift();
            droppedBytesCount++;
            parserErrors++;
            parserResyncCount++;
            pendingPacketStartMs = null;
            continue;
          }
          expectedLen = 20 + trajCount * 8 + 1;
        }
      } else if (b1 === 0x5D || b1 === 0x5E) { // Occupancy grid
        isGrid = true;
        if (rxBuffer.length < 6) {
          expectedLen = 6;
        } else {
          const width = rxBuffer[2] | (rxBuffer[3] << 8);
          const height = rxBuffer[4] | (rxBuffer[5] << 8);
          if (width === 0 || height === 0 || width > 200 || height > 200) {
            rxBuffer.shift();
            droppedBytesCount++;
            parserErrors++;
            parserResyncCount++;
            pendingPacketStartMs = null;
            continue;
          }
          expectedLen = 18 + (width * height) + 1;
        }
      } else if (b1 === 0x5F) { // Delta grid
        isDelta = true;
        if (rxBuffer.length < 8) {
          expectedLen = 8;
        } else {
          const cellCount = rxBuffer[6] | (rxBuffer[7] << 8);
          if (cellCount === 0 || cellCount > 1000) {
            rxBuffer.shift();
            droppedBytesCount++;
            parserErrors++;
            parserResyncCount++;
            pendingPacketStartMs = null;
            continue;
          }
          expectedLen = 8 + (cellCount * 3) + 1;
        }
      } else if (b1 === 0x54) { // Dynamic occupancy tile
        isTile = true;
        if (rxBuffer.length < 8) {
          expectedLen = 8;
        } else {
          const width = rxBuffer[6];
          const height = rxBuffer[7];
          if (width === 0 || height === 0 || width > 100 || height > 100) {
            rxBuffer.shift();
            droppedBytesCount++;
            parserErrors++;
            parserResyncCount++;
            pendingPacketStartMs = null;
            continue;
          }
          expectedLen = 12 + (width * height) + 1;
        }
      } else if (b1 === 0x53) { // Scan overlay
        isOverlay = true;
        if (rxBuffer.length < 4) {
          expectedLen = 4;
        } else {
          expectedLen = rxBuffer[2] | (rxBuffer[3] << 8);
          if (expectedLen < 28 || expectedLen > 2000) {
            rxBuffer.shift();
            droppedBytesCount++;
            parserErrors++;
            parserResyncCount++;
            pendingPacketStartMs = null;
            continue;
          }
        }
      } else {
        rxBuffer.shift();
        droppedBytesCount++;
        pendingPacketStartMs = null;
        continue;
      }
    } else {
      rxBuffer.shift();
      droppedBytesCount++;
      pendingPacketStartMs = null;
      continue;
    }

    if (rxBuffer.length < expectedLen) {
      const now = performance.now();
      if (pendingPacketStartMs === null) {
        pendingPacketStartMs = now;
      }
      const timeoutMs = Math.max(300, expectedLen * 0.1);
      if (now - pendingPacketStartMs > timeoutMs) {
        rxBuffer.shift();
        droppedBytesCount++;
        parserErrors++;
        parserResyncCount++;
        pendingPacketStartMs = null;
        continue;
      }
      break;
    }

    pendingPacketStartMs = null;
    const packetBytes = new Uint8Array(rxBuffer.slice(0, expectedLen));

    if (isLidar) {
      const checksum = verifyChecksum(packetBytes, expectedLen);
      if (checksum.valid) {
        lastValidPacketTime = Date.now();
        try {
          handlePacket(packetBytes, expectedLen);
        } catch (err) {
          logEvent("error", `LiDAR packet process error: ${err.message}`);
        }
        rxBuffer.splice(0, expectedLen);
      } else {
        rxBuffer.shift();
        droppedBytesCount++;
        errorsPerSec++;
        parserErrors++;
        parserResyncCount++;
      }
    } else {
      if (verifyXorChecksum(packetBytes, expectedLen)) {
        lastValidPacketTime = Date.now();
        try {
          if (isRobot) handleRobotStatePacket(packetBytes, expectedLen);
          else if (isGrid) handleGridPacket(packetBytes, expectedLen);
          else if (isDelta) handleGridDeltaPacket(packetBytes, expectedLen);
          else if (isTile) handleTilePacket(packetBytes, expectedLen);
          else if (isOverlay) handleScanOverlayPacket(packetBytes, expectedLen);
        } catch (err) {
          logEvent("error", `Telemetry packet process error: ${err.message}`);
        }
        rxBuffer.splice(0, expectedLen);
      } else {
        rxBuffer.shift();
        droppedBytesCount++;
        parserErrors++;
        parserResyncCount++;
      }
    }
  }
}

function processSingleAsciiByte(b) {
  // Handle newlines as line terminators
  if (b === 0x0a) { // \n
    const line = asciiLineBuffer.trim();
    if (line.length > 0) {
      if (parseTelemetryLine(line)) {
        // Successfully parsed structured telemetry
      }
      addMonitorOutput(line, "output");
    }
    asciiLineBuffer = "";
  } else if (b === 0x0d) {
    // Ignore \r (carriage return)
  } else if ((b >= 0x20 && b <= 0x7e) || b === 0x09) {
    // Accumulate printable ASCII characters and tabs
    asciiLineBuffer += String.fromCharCode(b);
    // Safety: prevent buffer overflow from noise
    if (asciiLineBuffer.length > 2048) {
      asciiLineBuffer = "";
    }
  } else {
    // Non-printable byte encountered. 
    // This usually means we are inside a binary packet.
    // If we were in the middle of an ASCII line, it's likely corrupted.
    if (asciiLineBuffer.length > 0) {
      asciiLineBuffer = "";
    }
  }
}

function processChunk(value) {
  if (!value || value.length === 0) return;

  webRxBytes += value.length;
  bytesReceivedThisSecond += value.length;
  lastByteReceivedTime = Date.now();

  if (rawHexLogBudget > 0) {
    rawHexLogBudget -= 1;
    logEvent("info", `RX first32 len=${value.length} hex=${bytesToHex(value, value.length)}`);
  }

  // Dual-stream parsing: every byte is processed by both the binary state machine 
  // and the ASCII accumulator.
  for (let i = 0; i < value.length; i++) {
    const b = value[i];
    rxBuffer.push(b);
    processSingleAsciiByte(b);
  }

  if (rxBuffer.length > 8192) {
    const origLen = rxBuffer.length;
    rxBuffer = rxBuffer.slice(-2048);
    droppedBytesCount += (origLen - rxBuffer.length);
    parserResyncCount++;
    logEvent("warn", `Parser buffer overflow protected: sliced ${origLen} down to ${rxBuffer.length} bytes.`);
  }

  try {
    parseBuffer();
  } catch (err) {
    logEvent("error", `Parser error: ${err.message}`);
  }
}

function formatRingLabel(mm) {
  if (mm >= 1000) {
    return `${(mm / 1000).toFixed(1)} m`;
  }
  return `${Math.round(mm)} mm`;
}

function buildRingsMm(dynamicRangeMm) {
  const targetRingCount = 6;
  const rawStep = dynamicRangeMm / targetRingCount;
  const stepMm = Math.max(200, Math.ceil(rawStep / 100) * 100);
  const rings = [];

  for (let rMm = stepMm; rMm <= dynamicRangeMm; rMm += stepMm) {
    rings.push(rMm);
  }

  if (rings.length === 0 || rings[rings.length - 1] < dynamicRangeMm * 0.9) {
    rings.push(dynamicRangeMm);
  }

  return rings;
}

function drawGrid(cx, cy, scalePxPerMm, dynamicRangeMm) {
  ctx.strokeStyle = currentThemeColors.gridLine;
  ctx.lineWidth = 1;
  const ringsMm = buildRingsMm(dynamicRangeMm);
  const labelAngle = (-35 * Math.PI) / 180;

  for (const rMm of ringsMm) {
    const r = rMm * scalePxPerMm;
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.stroke();

    const lx = cx + Math.cos(labelAngle) * r;
    const ly = cy + Math.sin(labelAngle) * r;
    const label = formatRingLabel(rMm);

    ctx.font = "12px 'Segoe UI', sans-serif";
    const textW = ctx.measureText(label).width;
    ctx.fillStyle = currentThemeColors.canvasLabelBg;
    ctx.fillRect(lx - textW / 2 - 4, ly - 10, textW + 8, 16);
    ctx.fillStyle = currentThemeColors.canvasLabelText;
    ctx.fillText(label, lx - textW / 2, ly + 2);
  }

  ctx.strokeStyle = currentThemeColors.gridAxis;
  ctx.beginPath();
  ctx.moveTo(cx, 20);
  ctx.lineTo(cx, canvas.height - 20);
  ctx.moveTo(20, cy);
  ctx.lineTo(canvas.width - 20, cy);
  ctx.stroke();
}

function render() {
  const w = canvas.width;
  const h = canvas.height;
  const cx = w / 2 + viewOffsetX;
  const cy = h / 2 + viewOffsetY;
  const maxRadiusPx = Math.min(w, h) * 0.46 * viewScale;

  let maxSeenMm = 0;
  let renderedPointCount = 0;
  for (const p of points) {
    if (p.distanceMm > maxSeenMm) {
      maxSeenMm = p.distanceMm;
    }
  }

  const dynamicRangeMm = Math.min(MAX_RANGE_MM, Math.max(600, maxSeenMm * 1.25 || MAX_RANGE_MM));
  const scalePxPerMm = maxRadiusPx / dynamicRangeMm;

  ctx.fillStyle = currentThemeColors.canvasBg;
  ctx.fillRect(0, 0, w, h);
  drawGrid(cx, cy, scalePxPerMm, dynamicRangeMm);

  const now = performance.now();
  prunePoints(now);
  const dtMs = Math.min(120, Math.max(0, now - lastRenderMs));
  lastRenderMs = now;

  if (sweepDisplayAngleDeg == null) {
    if (sweepTargetAngleDeg != null) {
      sweepDisplayAngleDeg = sweepTargetAngleDeg;
    }
  } else {
    // 1. Time-based continuous rotation (e.g., 360 degrees per 1.5 seconds)
    const angularSpeedDegPerSec = 360 / 1.5; 
    let stepDeg = (angularSpeedDegPerSec * dtMs) / 1000.0;

    // 2. Optional soft synchronization with actual LiDAR packets
    if (sweepTargetAngleDeg != null) {
      // Find the forward difference to the target angle
      let forwardDiff = normalizeAngleDeg(sweepTargetAngleDeg - sweepDisplayAngleDeg);
      
      // If the target is just ahead of us, speed up slightly.
      // If the target is far ahead (or behind us), slow down slightly.
      if (forwardDiff < 180) {
        stepDeg *= 1.05; // speed up up to 5%
      } else {
        stepDeg *= 0.95; // slow down up to 5%
      }
    }

    sweepDisplayAngleDeg = normalizeAngleDeg(sweepDisplayAngleDeg + stepDeg);
  }

  for (const p of points) {
    const a = (p.angleDeg * Math.PI) / 180;
    const r = p.distanceMm * scalePxPerMm;
    const x = cx + Math.cos(a) * r;
    const y = cy + Math.sin(a) * r;

    const ageBase = streamFrozen ? frozenAtMs : now;
    const age = ageBase - p.t;
    const alpha = Math.max(0.15, 1 - age / pointHistoryMs);
    const pointColor = age < 700 ? currentThemeColors.lidarPoint : currentThemeColors.lidarStalePoint;
    ctx.fillStyle = withAlpha(pointColor, alpha);
    ctx.fillRect(x - 1.5, y - 1.5, 4, 4);
    renderedPointCount += 1;
  }
  renderedPoints = renderedPointCount;

  if (sweepDisplayAngleDeg != null) {
    const sweepRad = (sweepDisplayAngleDeg * Math.PI) / 180;
    const sweepX = cx + Math.cos(sweepRad) * maxRadiusPx;
    const sweepY = cy + Math.sin(sweepRad) * maxRadiusPx;

    ctx.save();
    ctx.strokeStyle = withAlpha(currentThemeColors.lidarPoint, 0.95);
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(sweepX, sweepY);
    ctx.stroke();

    ctx.fillStyle = withAlpha(currentThemeColors.lidarPoint, 0.95);
    ctx.beginPath();
    ctx.arc(cx, cy, 2.2, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }
}

function updateStatsUi() {
  bytesReceivedPerSec = bytesReceivedThisSecond;
  bytesReceivedThisSecond = 0;

  const totalFrames = packetsPerSec + errorsPerSec;
  const corruptionPercent = totalFrames > 0 ? (errorsPerSec * 100) / totalFrames : null;
  lastCorruptionPercent = corruptionPercent;

  packetsText.textContent = String(packetsPerSec);
  errorsText.textContent = String(errorsPerSec);
  pointsText.textContent = String(pointsPerSec);
  angleText.textContent = latestAngle == null ? "-" : `${latestAngle.toFixed(1)} deg`;
  distanceText.textContent = latestDistance == null ? "-" : `${latestDistance.toFixed(1)} mm`;

  if (corruptionPercent == null) {
    corruptionText.textContent = "No packet sample";
  } else {
    corruptionText.textContent = `${corruptionPercent.toFixed(1)}%`;
  }

  if (gridRateText) {
    gridRateText.textContent = String(gridPacketsPerSec);
  }
  if (gridTimeText) {
    gridTimeText.textContent = lastGridPacketTime ? new Date(lastGridPacketTime).toLocaleTimeString() : "-";
  }
  if (renderFpsText) {
    renderFpsText.textContent = String(renderFps);
  }
  if (renderTimeText) {
    renderTimeText.textContent = `${avgRenderTimeMs.toFixed(1)} ms`;
  }
  updateRobotHeadingUi();

  const now = performance.now();
  const uiDtMs = now - lastUiRefreshMs;
  const uiDtSec = uiDtMs / 1000;
  imuRateHz = uiDtSec > 0 ? Math.round(imuRxCount / uiDtSec) : 0;

  if (imuFilterRateText) {
    imuFilterRateText.textContent = `${imuRateHz} Hz`;
  }
  const imuFilterHzValue = document.getElementById("imuFilterHzValue");
  if (imuFilterHzValue) {
    imuFilterHzValue.textContent = `${imuRateHz} Hz`;
  }

  const nowMs = Date.now();
  const diagLidarAge = document.getElementById("diagLidarAge");
  const diagGridAge = document.getElementById("diagGridAge");
  const diagImuAge = document.getElementById("diagImuAge");
  const diagPoseAge = document.getElementById("diagPoseAge");
  const diagParserResyncs = document.getElementById("diagParserResyncs");
  const diagDroppedBytes = document.getElementById("diagDroppedBytes");
  const diagBufferSize = document.getElementById("diagBufferSize");
  const diagMessageBanner = document.getElementById("diagMessageBanner");

  // Stream heartbeat recovery check
  if (isConnected() && lastByteReceivedTime !== null && (nowMs - lastByteReceivedTime < 2000)) {
    if (lastValidPacketTime !== null && (nowMs - lastValidPacketTime > 2000)) {
      const oldLen = rxBuffer.length;
      rxBuffer = [];
      pendingPacketStartMs = null;
      parserResyncCount++;
      // Set to nowMs to avoid firing warning repetitively
      lastValidPacketTime = nowMs;
      logEvent("warn", `Stream recovery reset: bytes arriving but no valid packets parsed for 2s. Cleared parser buffer of ${oldLen} bytes.`);
    }
  }

  const diagRawBytesRate = document.getElementById("diagRawBytesRate");
  const diagReadLoop = document.getElementById("diagReadLoop");
  const diagBaudRate = document.getElementById("diagBaudRate");

  if (diagLidarAge) diagLidarAge.textContent = lastLidarPacketTime ? `${((nowMs - lastLidarPacketTime) / 1000).toFixed(1)}s` : "-";
  if (diagGridAge) diagGridAge.textContent = lastGridPacketTime ? `${((nowMs - lastGridPacketTime) / 1000).toFixed(1)}s` : "-";
  if (diagImuAge) diagImuAge.textContent = lastImuPacketTime ? `${((nowMs - lastImuPacketTime) / 1000).toFixed(1)}s` : "-";
  if (diagPoseAge) diagPoseAge.textContent = lastPosePacketTime ? `${((nowMs - lastPosePacketTime) / 1000).toFixed(1)}s` : "-";
  if (diagParserResyncs) diagParserResyncs.textContent = String(parserResyncCount);
  if (diagDroppedBytes) diagDroppedBytes.textContent = String(droppedBytesCount);
  if (diagBufferSize) diagBufferSize.textContent = `${rxBuffer.length} B`;
  if (diagRawBytesRate) diagRawBytesRate.textContent = `${bytesReceivedPerSec} B/s`;
  if (diagReadLoop) diagReadLoop.textContent = running ? "Running" : "Stopped";
  if (diagBaudRate) {
    if (connectionMode === "usb") {
      diagBaudRate.textContent = baudSelect ? `${baudSelect.value} bps` : "230400 bps";
    } else {
      diagBaudRate.textContent = "WiFi (TCP)";
    }
  }

  if (diagMessageBanner) {
    if (!isConnected()) {
      diagMessageBanner.textContent = "Disconnected";
      diagMessageBanner.className = "diag-message-banner state-unknown";
    } else {
      const byteAge = lastByteReceivedTime ? (nowMs - lastByteReceivedTime) : null;
      if (byteAge === null) {
        diagMessageBanner.textContent = "Connecting...";
        diagMessageBanner.className = "diag-message-banner state-unknown";
      } else if (byteAge > 3000) {
        diagMessageBanner.textContent = "No data received";
        diagMessageBanner.className = "diag-message-banner state-error";
      } else if (byteAge > 1000) {
        diagMessageBanner.textContent = "Stream stalled";
        diagMessageBanner.className = "diag-message-banner state-warn";
      } else if (corruptionPercent !== null && corruptionPercent > HEALTH_YELLOW_MAX) {
        diagMessageBanner.textContent = `High corruption (${corruptionPercent.toFixed(1)}%)`;
        diagMessageBanner.className = "diag-message-banner state-error";
      } else if (corruptionPercent !== null && corruptionPercent > HEALTH_GREEN_MAX) {
        diagMessageBanner.textContent = `Minor corruption (${corruptionPercent.toFixed(1)}%)`;
        diagMessageBanner.className = "diag-message-banner state-warn";
      } else if (lastLidarPacketTime && nowMs - lastLidarPacketTime > 2000) {
        diagMessageBanner.textContent = "LiDAR stream stalled";
        diagMessageBanner.className = "diag-message-banner state-warn";
      } else {
        diagMessageBanner.textContent = "Healthy stream";
        diagMessageBanner.className = "diag-message-banner state-ok";
      }
    }
  }

  if (perfMetrics) {
    perfMetrics.textContent = `fps:${renderFps} render_ms:${avgRenderTimeMs.toFixed(1)} grid_packets_received:${gridPacketsReceived} lidar_packets_received:${lidarPacketsReceived} parser_errors:${parserErrors} dropped_frames:${droppedFrames} point_history_size:${points.length} rendered_points:${renderedPoints} web_rx_bytes:${webRxBytes} web_valid_packets:${webValidPackets} fw_packet_builds:${lidarPacketBuildsFromFw} fw_tx_attempts:${lidarTxAttemptsFromFw} fw_tx_success:${lidarTxSuccessFromFw} fw_tx_fail:${lidarTxFailFromFw} console_log_size:${serialMonitor ? serialMonitor.children.length : 0} grid_interval_ms:${actualGridIntervalMs.toFixed(1)} robot_interval_ms:${actualRobotIntervalMs.toFixed(1)} status_interval_ms:${actualStatusIntervalMs.toFixed(1)}`;
  }

  pushCorruptionSample(corruptionPercent);
  const health = computeHealth(corruptionPercent, totalFrames);
  setHealthBadge(health.label, health.className);

  packetsPerSec = 0;
  errorsPerSec = 0;
  pointsPerSec = 0;
  gridPacketsPerSec = 0;
  imuRxCount = 0;
  renderFramesThisSecond = 0;
  renderTimeAccumMs = 0;
  renderSamplesThisSecond = 0;
  renderFps = 0;
  avgRenderTimeMs = 0;
  droppedFrames = 0;
}

async function startReading() {
  if (!port?.readable) return;

  running = true;
  syncConnectionUi();
  while (running && port.readable) {
    reader = port.readable.getReader();
    try {
      while (running) {
        const { value, done } = await reader.read();
        if (done) break;
        if (!value) continue;
        processChunk(value);
      }
    } catch (err) {
      setStatus(`Read error: ${err.message}`);
      logEvent("error", `Read error: ${err.message}`);
      break;
    } finally {
      if (reader) {
        reader.releaseLock();
      }
      reader = null;
    }
  }
}

async function connect() {
  if (isConnected()) {
    return;
  }

  if (connectionMode === "wifi") {
    await connectViaWiFi();
  } else {
    await connectViaUSB();
  }
}

async function connectViaWiFi() {
  const hostPort = wifiHostInput.value.trim();
  if (!hostPort) {
    setStatus("WiFi host:port not specified");
    logEvent("error", "WiFi host:port not specified");
    return;
  }

  try {
    setStatus(`Connecting to WiFi bridge at ${hostPort}...`);
    const wsUrl = `ws://${hostPort}`;
    websocket = new WebSocket(wsUrl);

    websocket.binaryType = "arraybuffer";

    websocket.onopen = () => {
      running = true;
      setStatus(`Connected to WiFi bridge at ${hostPort}`);
      logEvent("info", `Connected to WiFi bridge at ${hostPort}`);
      syncConnectionUi();
      syncFreezeUi();
      currentSdStatus = {
        state: "READY",
        detail: "Ready",
        fileText: "",
        timestampText: getSdStatusTimestamp(),
        seq: 0,
        pending: false,
      };
      syncSdSaveUi();
      void requestSdStatus();
      window.setTimeout(() => {
        if (websocket && websocket.readyState === WebSocket.OPEN) {
          void sendSerialCommand("g1\n");
          void sendSerialCommand("REQUEST_GRID\n");
        }
      }, 250);
    };

    websocket.onmessage = async (event) => {
      if (!running) return;

      if (typeof event.data === "string") {
        processAsciiChunk(new TextEncoder().encode(event.data));
        return;
      }

      let view = null;
      if (event.data instanceof ArrayBuffer) {
        view = new Uint8Array(event.data);
      } else if (ArrayBuffer.isView(event.data)) {
        view = new Uint8Array(event.data.buffer, event.data.byteOffset, event.data.byteLength);
      } else if (event.data instanceof Blob) {
        const buffer = await event.data.arrayBuffer();
        view = new Uint8Array(buffer);
      }

      if (view) {
        // Diagnostics: log a hex snippet and count packets
        try {
          wsPackets = (wsPackets || 0) + 1;
        } catch (e) {
          wsPackets = 1;
        }
        const hexSnippet = Array.from(view.slice(0, 16)).map(b => b.toString(16).padStart(2, '0')).join(' ');
        console.log(`WS RX len=${view.length} pkt=${wsPackets} hex=${hexSnippet}${view.length>16? '...' : ''}`);

        processChunk(view);
      }
    };

    websocket.onerror = (err) => {
      setStatus(`WiFi connection error`);
      logEvent("error", `WiFi connection error: ${err}`);
    };

    websocket.onclose = () => {
      running = false;
      websocket = null;
      resetTransientState();
      syncConnectionUi();
      setStatus("WiFi disconnected");
      logEvent("info", "WiFi disconnected");
    };
  } catch (err) {
    setStatus(`WiFi connect failed: ${err.message}`);
    logEvent("error", `WiFi connect failed: ${err.message}`);
    websocket = null;
    syncConnectionUi();
  }
}

async function connectViaUSB() {
  if (!("serial" in navigator)) {
    setStatus("Web Serial not supported in this browser.");
    logEvent("error", "Web Serial not supported in this browser");
    return;
  }

  try {
    setStatus("Requesting port...");
    port = await navigator.serial.requestPort();

    const baudRate = Number(baudSelect.value) || 115200;
    await port.open({ baudRate, dataBits: 8, stopBits: 1, parity: "none", flowControl: "none" });

    setStatus(`Connected @ ${baudRate}`);
    logEvent("info", `Connected @ ${baudRate}`);
    syncConnectionUi();
    syncFreezeUi();
    currentSdStatus = {
      state: "READY",
      detail: "Ready",
      fileText: "",
      timestampText: getSdStatusTimestamp(),
      seq: 0,
      pending: false,
    };
    syncSdSaveUi();
    void requestSdStatus();

    void startReading();
  } catch (err) {
    setStatus(`Connect failed: ${err.message}`);
    logEvent("error", `Connect failed: ${err.message}`);
    port = null;
    syncConnectionUi();
  }
}


async function disconnect() {
  if (!isConnected()) {
    return;
  }

  running = false;

  try {
    if (connectionMode === "wifi" && websocket) {
      websocket.close();
    } else {
      if (reader) {
        await reader.cancel();
      }
      if (port) {
        await port.close();
      }
    }
  } catch (err) {
    setStatus(`Disconnect warning: ${err.message}`);
    logEvent("warn", `Disconnect warning: ${err.message}`);
  } finally {
    port = null;
    reader = null;
    websocket = null;
    resetTransientState();
    syncConnectionUi();
    setStatus("Disconnected");
    logEvent("info", "Disconnected");
  }
}

async function disconnectWithConfirmation() {
  if (!isConnected()) {
    return;
  }
  const confirmed = await askDisconnectConfirmation();
  if (!confirmed) {
    logEvent("info", "Disconnect canceled");
    return;
  }
  await disconnect();
}

function toggleFreeze() {
  if (!isConnected()) {
    return;
  }
  streamFrozen = !streamFrozen;
  if (streamFrozen) {
    frozenAtMs = performance.now();
  }
  syncFreezeUi();
  logEvent("info", streamFrozen ? "Scan frozen" : "Scan resumed");
}

function handleHistoryChange() {
  setHistorySeconds(historySlider.value);
  logEvent("info", `History window set to ${historySlider.value}s`);
}

function initTrend() {
  for (let i = 0; i < CORRUPTION_TREND_LIMIT; i += 1) {
    pushCorruptionSample(null);
  }
}

function handleConnectionModeChange() {
  connectionMode = connectionModeSelect.value;
  if (connectionMode === "usb") {
    usbSettings.style.display = "";
    wifiSettings.style.display = "none";
  } else {
    usbSettings.style.display = "none";
    wifiSettings.style.display = "";
  }
  logEvent("info", `Connection mode: ${connectionMode.toUpperCase()}`);
}

connectBtn.addEventListener("click", connect);
disconnectBtn.addEventListener("click", () => {
  void disconnectWithConfirmation();
});
connectionModeSelect.addEventListener("change", handleConnectionModeChange);
freezeBtn.addEventListener("click", toggleFreeze);
resetViewBtn.addEventListener("click", resetView);
exportPngBtn.addEventListener("click", exportPng);
historySlider.addEventListener("input", handleHistoryChange);
legendToggle.addEventListener("change", syncLegendUi);
themeToggleBtn?.addEventListener("click", toggleTheme);
window.addEventListener("keydown", handleShortcuts);
window.addEventListener("keydown", handlePoseKeys);

window.matchMedia("(prefers-color-scheme: dark)").addEventListener("change", (event) => {
  if (localStorage.getItem(THEME_STORAGE_KEY)) return;
  applyTheme(event.matches ? "dark" : "light");
});

// Tab switching event listeners
tabLidarBtn.addEventListener("click", switchToLidarView);
tabGridBtn.addEventListener("click", switchToGridView);
tabImuBtn.addEventListener("click", switchToImuView);

function syncImuGraphSettings() {
  if (!imuVisualizer) return;

  const windowSeconds = Number(imuGraphWindowSelect?.value) || 20;
  imuVisualizer.setTimeWindowSeconds(windowSeconds);
  imuVisualizer.setVisibility({
    roll: imuShowRoll ? imuShowRoll.checked : true,
    pitch: imuShowPitch ? imuShowPitch.checked : true,
    yaw: imuShowYaw ? imuShowYaw.checked : true,
  });
}

function syncImuPauseUi() {
  if (!imuGraphPauseBtn) return;
  const paused = Boolean(imuVisualizer?.paused);
  imuGraphPauseBtn.textContent = paused ? "Resume" : "Pause";
  imuGraphPauseBtn.setAttribute("aria-pressed", String(paused));
}

// Console event listeners
consoleSendBtn.addEventListener("click", sendConsoleCommand);
consoleInput.addEventListener("keypress", (e) => {
  if (e.key === "Enter") {
    sendConsoleCommand();
  }
});
modeStaticBtn.addEventListener("click", () => sendModeCommand("MODE_STATIC"));
modeDynamicBtn.addEventListener("click", () => sendModeCommand("MODE_DYNAMIC"));
manualYawBtn.addEventListener("click", () => sendModeCommand("YAW_MODE_MANUAL"));
imuYawBtn.addEventListener("click", () => sendModeCommand("IMU_YAW_MODE"));
poseResetBtn.addEventListener("click", sendPoseReset);
mapClearBtn.addEventListener("click", () => {
  clearGridState("Map clear requested");
  sendModeCommand("MAP_CLEAR");
});
requestGridBtn.addEventListener("click", requestGrid);
saveMapSdBtn?.addEventListener("click", () => {
  void requestSaveMapToSd();
});
slamStartBtn?.addEventListener("click", () => sendSlamCommand("START"));
slamPauseBtn?.addEventListener("click", () => sendSlamCommand("PAUSE"));
slamStopBtn?.addEventListener("click", () => sendSlamCommand("STOP"));
slamResetBtn?.addEventListener("click", () => sendSlamCommand("RESET_MAP"));
slamSaveBtn?.addEventListener("click", () => sendSlamCommand("SAVE_MAP"));
slamEstopBtn?.addEventListener("click", () => sendSlamCommand("E_STOP"));
setTiltBtn.addEventListener("click", sendTiltLimits);

// IMU graph control listeners (optional UI)
imuGraphPauseBtn?.addEventListener("click", () => {
  if (!imuVisualizer) return;
  imuVisualizer.togglePaused();
  syncImuPauseUi();
  logEvent("info", imuVisualizer.paused ? "IMU graph paused" : "IMU graph resumed");
});

imuGraphClearBtn?.addEventListener("click", () => {
  imuVisualizer?.clear();
  logEvent("info", "IMU graph cleared");
});

imuGraphWindowSelect?.addEventListener("change", () => {
  syncImuGraphSettings();
  logEvent("info", `IMU graph window set to ${imuGraphWindowSelect.value}s`);
});

imuShowRoll?.addEventListener("change", syncImuGraphSettings);
imuShowPitch?.addEventListener("change", syncImuGraphSettings);
imuShowYaw?.addEventListener("change", syncImuGraphSettings);

// Grid control event listeners
gridWidthInput.addEventListener("input", saveGridConfigFromUI);
gridHeightInput.addEventListener("input", saveGridConfigFromUI);
gridResolutionInput.addEventListener("input", saveGridConfigFromUI);
gridOriginXInput.addEventListener("input", saveGridConfigFromUI);
gridOriginYInput.addEventListener("input", saveGridConfigFromUI);
gridAutoZoomCheck.addEventListener("change", saveGridConfigFromUI);
gridResetViewBtn.addEventListener("click", () => {
  gridRenderer.resetView();
  requestGridRender(true);
  logEvent("info", "Grid view reset");
});
gridExportPngBtn.addEventListener("click", exportGridPng);

// Grid canvas mouse wheel zoom
gridCanvas.addEventListener("wheel", (e) => {
  if (!gridViewActive) return;
  e.preventDefault();
  const scaleFactor = e.deltaY > 0 ? 0.9 : 1.1;
  gridRenderer.zoom(scaleFactor, e.clientX, e.clientY);
  requestGridRender(true);
});

// Grid canvas mouse drag pan
let gridDragStart = null;
gridCanvas.addEventListener("mousedown", (e) => {
  if (!gridViewActive) return;
  gridDragStart = { x: e.clientX, y: e.clientY };
  gridInteractionActive = true;
});
document.addEventListener("mousemove", (e) => {
  if (!gridViewActive || !gridDragStart) return;
  const deltaX = e.clientX - gridDragStart.x;
  const deltaY = e.clientY - gridDragStart.y;
  gridRenderer.pan(deltaX, deltaY);
  gridDragStart = { x: e.clientX, y: e.clientY };
  requestGridRender();
  updateGridHoverInfo(e);
});
document.addEventListener("mouseup", () => {
  gridDragStart = null;
  gridInteractionActive = false;
});

gridCanvas.addEventListener("mousemove", updateGridHoverInfo);
gridCanvas.addEventListener("mouseleave", hideGridHoverInfo);

window.addEventListener("resize", () => {
  if (!gridViewActive) return;
  syncGridCanvasSize();
  requestGridRender(true);
});

setHistorySeconds(historySlider.value);
syncLegendUi();
syncConnectionUi();
syncFreezeUi();
syncImuPauseUi();
setHealthBadge("UNKNOWN", "health-unknown");
initTrend();
applyTheme(document.documentElement.dataset.theme || systemInitialTheme);
updateRobotHeadingUi();
syncSlamStatusUi();
logEvent("info", "Application ready");

// Initialize serial monitor
addMonitorOutput("Serial Monitor Ready", "info");
addMonitorOutput("Commands: h=help, g1=enable binary grid stream, g?=status, g0=disable grid, s=start, x=stop", "info");

// Initialize grid configuration UI
loadGridConfigToUI();
switchToLidarView();
ensureImuVisualizer();

function animationLoop(now) {
  if (gridViewActive) {
    const shouldRenderGrid =
      gridInteractionActive ||
      (gridRenderDirty && (gridInteractionActive || now - lastGridRenderMs >= GRID_RENDER_INTERVAL_MS));

    if (shouldRenderGrid) {
      const renderStart = performance.now();
      renderGrid();
      const renderElapsed = performance.now() - renderStart;
      renderFramesThisSecond += 1;
      renderTimeAccumMs += renderElapsed;
      renderSamplesThisSecond += 1;
      lastGridRenderMs = now;
      gridRenderDirty = false;
    } else if (gridRenderDirty) {
      droppedFrames += 1;
    }
  } else if (!imuViewActive) {
    const renderStart = performance.now();
    render();
    const renderElapsed = performance.now() - renderStart;
    renderFramesThisSecond += 1;
    renderTimeAccumMs += renderElapsed;
    renderSamplesThisSecond += 1;
  }

  if (now - lastUiRefreshMs >= UI_REFRESH_INTERVAL_MS) {
    renderFps = renderFramesThisSecond;
    avgRenderTimeMs = renderSamplesThisSecond > 0 ? (renderTimeAccumMs / renderSamplesThisSecond) : 0;
    updateStatsUi();
    lastUiRefreshMs = now;
  }

  if (now - lastMonitorFlushMs >= MONITOR_FLUSH_INTERVAL_MS) {
    flushMonitorOutput();
    lastMonitorFlushMs = now;
  }

  requestAnimationFrame(animationLoop);
}

requestAnimationFrame(animationLoop);
setStatus("Idle");
console.log("app.js has successfully loaded and reached the end of the script!");
