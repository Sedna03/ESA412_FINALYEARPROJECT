#include <Arduino.h>
#include <cmath>
#include <cstdlib>
#include <cstring>

#ifndef ENABLE_USB_OUTPUT
#define ENABLE_USB_OUTPUT 1
#endif

#ifndef ENABLE_WIFI_OUTPUT
#define ENABLE_WIFI_OUTPUT 1
#endif

#ifndef ENABLE_WIFI_BINARY
#define ENABLE_WIFI_BINARY ENABLE_WIFI_OUTPUT
#endif

#ifndef ENABLE_USB_DEBUG
#define ENABLE_USB_DEBUG 1
#endif

#ifndef FORCE_STATIONARY_POSE_TEST
#define FORCE_STATIONARY_POSE_TEST 0
#endif

#ifndef ENABLE_USB_BINARY_OUTPUT
#define ENABLE_USB_BINARY_OUTPUT 1
#endif

#ifndef ENABLE_WIFI_DEBUG
#define ENABLE_WIFI_DEBUG 1
#endif

#ifndef ENABLE_ESP8266_RAW_UART_BRIDGE
#define ENABLE_ESP8266_RAW_UART_BRIDGE 0
#endif

#ifndef ESP8266_BRIDGE_BAUD
#define ESP8266_BRIDGE_BAUD 115200
#endif

#include "dynamic_occupancy_grid.h" 
#include "occupancy_encoding.h"
#include "MapStorage.h"
#include "imu.h"

#if ENABLE_WIFI_OUTPUT && !ENABLE_ESP8266_RAW_UART_BRIDGE
#include "esp01_wifi_driver.h"
#endif

extern "C" char* sbrk(int incr);

// ============================================================================
// CONFIDENCE-BASED OCCUPANCY GRID MAPPING
// ============================================================================
// This implementation treats the grid as a local LiDAR-centered obstacle map.
// Each cell stores a signed confidence score instead of hard (0-3) values:
//   -127 = very confident FREE (open space)
//      0 = UNKNOWN (no information)
//   +127 = very confident OCCUPIED (obstacle)
//
// When transmitting to the receiver, confidence is converted to 0-3:
//   0 = UNKNOWN (confidence near 0)
//   1 = FREE    (confidence < threshold)
//   2 = OCCUPIED (confidence > threshold)
//
// Benefits:
// - Gradual updates: one contradictory measurement doesn't erase prior beliefs
// - Distance filtering: noisy close/far measurements are rejected
// - Angle calibration: can fix if LiDAR is rotated or mirrored
// - Decay mechanism: old unmaintained obstacles fade away
// - Confidence-based: strong obstacles resist being marked as free

HardwareSerial LidarSerial(PC11, PC10);

#if ENABLE_WIFI_OUTPUT
namespace {
HardwareSerial EspSerial(PD2, PC12);
#if !ENABLE_ESP8266_RAW_UART_BRIDGE
Esp01WifiDriver wifiDriver(EspSerial);
#endif
}  // namespace
#endif

static constexpr uint32_t CONSOLE_BAUD = 230400;
static constexpr uint32_t LIDAR_BAUD = 115200;
static constexpr uint32_t PERF_SEND_INTERVAL_MS = 1000;
static constexpr uint32_t HEARTBEAT_PERIOD_MS = 1000;
static constexpr uint32_t GRID_SEND_INTERVAL_MS = 500; // full grid every 500ms (for initialization/resync)
static constexpr uint32_t GRID_DELTA_SEND_INTERVAL_MS = 100; // delta packets every 100ms (changed cells only)
static constexpr uint32_t ROBOT_SEND_INTERVAL_MS = 50;
static constexpr uint32_t STATUS_SEND_INTERVAL_MS = 200;
static constexpr uint32_t IMU_READ_INTERVAL_MS = 10; // MPU6050 is configured for 100 Hz samples
static constexpr uint32_t GRID_DECAY_PERIOD_MS = 15000;
static constexpr uint32_t WIFI_TX_TEST_INTERVAL_MS = 1000;
static constexpr uint8_t MOTOR_PWM_PIN = PA8;
static constexpr uint8_t MOTOR_PWM_VALUE = 8;
static constexpr uint32_t MOTOR_PWM_FREQ_HZ = 20000;
static constexpr uint16_t MAX_SAMPLE_BYTES = 1024;
static constexpr uint16_t MAX_PACKET_SIZE = 512;

// ============================================================================
// TILE-BASED OCCUPANCY MAP CONFIGURATION
// ============================================================================
static constexpr uint16_t TILE_SIZE_CELLS = 64U;
static constexpr float TILE_CELL_SIZE_M = 0.10f;
static constexpr float TILE_WORLD_SIZE_M = static_cast<float>(TILE_SIZE_CELLS) * TILE_CELL_SIZE_M;
static constexpr float TILE_COORD_OFFSET_M = 0.0f; // With a 2x2 active window, world (0,0) sits on the center tile boundary.
// Dynamic tile coordinate system convention:
// global cell index 0 corresponds to world -TILE_COORD_OFFSET_M.
static constexpr uint8_t ACTIVE_TILE_DIM = 2U;
static constexpr int16_t ACTIVE_TILE_MIN_OFFSET = -1;
static constexpr int16_t ACTIVE_TILE_MAX_OFFSET = 0;
static constexpr uint8_t ACTIVE_TILE_COUNT = 16U;
static constexpr uint16_t TILE_CELL_COUNT = static_cast<uint16_t>(TILE_SIZE_CELLS) * static_cast<uint16_t>(TILE_SIZE_CELLS);
static constexpr uint16_t TILE_PACKET_HEADER_SIZE = 12U;
static constexpr uint16_t TILE_PACKET_MAX_SIZE = static_cast<uint16_t>(TILE_PACKET_HEADER_SIZE + TILE_CELL_COUNT + 1U);
static constexpr float TRAJECTORY_RECORD_MIN_MOVE_M = 0.05f;
static constexpr uint32_t POSE_DEBUG_INTERVAL_MS = 1000U;
static constexpr uint32_t MAP_INSERT_DEBUG_INTERVAL_MS = 1000U;
static constexpr float POSE_YAW_DEADBAND_DEG = 1.0f;
static constexpr float POSE_YAW_SMOOTH_ALPHA = 0.2f;
static constexpr float POSE_TRANSLATION_DEADBAND_M = 0.01f;

// Distance filtering: keep positive returns up to the configured LiDAR ceiling.
// Zero remains treated as no-return/invalid by the packet and mapping paths.
static constexpr float LIDAR_MIN_DISTANCE_M = 0.0f;
static constexpr float LIDAR_MAX_DISTANCE_M = 8.0f; 
static constexpr bool LIDAR_HAS_INTENSITY = false; 
// Noise limiting constants (configurable)
static constexpr float MIN_VALID_DISTANCE_M = 0.0f;
static constexpr float MAX_VALID_DISTANCE_M = 8.0f;
static constexpr float MIN_VALID_ANGLE_DEG = 0.0f;
static constexpr float MAX_VALID_ANGLE_DEG = 360.0f;
static constexpr float MAX_DISTANCE_JUMP_M = 1.5f; // reject near-field jumps larger than this
static constexpr float JUMP_FILTER_MAX_RANGE_M = 3.0f; // do not reject far wall returns by jump
static constexpr uint8_t MIN_QUALITY = 5; // minimal intensity when present

// ============================================================================

// Filtering toggles (runtime adjustable variables)
static bool FILTER_ENABLE = true;
static bool MEDIAN_FILTER_ENABLE = true;
static bool MOVING_AVG_FILTER_ENABLE = false;

// Angle binning for lightweight filtering
static constexpr float FILTER_ANGLE_BIN_DEG = 1.0f; // degrees per bin
static constexpr uint16_t FILTER_BIN_COUNT = static_cast<uint16_t>(360U / 1U);
// Per-bin storage: last 3 samples (in mm)
static uint16_t binSamples[FILTER_BIN_COUNT][3];
static uint8_t binSamplePos[FILTER_BIN_COUNT] = {0};
static uint8_t binSampleCount[FILTER_BIN_COUNT] = {0};
static uint16_t binLastAccepted[FILTER_BIN_COUNT] = {0};

// Correction ownership:
// - LiDAR mounting calibration is applied exactly once in firmware by
//   ApplyLidarAngleCorrection(), before map insertion and before corrected
//   LiDAR packets are sent to the web app.
// - IMU yaw calibration is applied exactly once in firmware by
//   ApplyYawCorrection(), before map insertion and robot heading packets.
// The web app treats both LiDAR packet angles and robot yaw packets as already
// corrected and must not reapply these offsets.
// LiDAR mounting calibration: rotates scan angles into the robot body frame.
static constexpr float LIDAR_MOUNT_OFFSET_DEG = 175.0f;
static constexpr bool LIDAR_ANGLE_INVERT = false;
// Map projection convention: the IMU heading currently increases in the
// opposite direction from the LiDAR polar angle frame. Use -1 so a pure robot
// rotation cancels the scan-angle change and fixed obstacles stay fixed in the
// occupancy map. If a future IMU/LiDAR calibration makes both frames CCW, set
// this back to +1.
static constexpr float MAP_YAW_SIGN = -1.0f;

// Log-odds updates for tiled occupancy mapping
static constexpr int8_t TILE_UNKNOWN = GRID_LOG_UNKNOWN;
static constexpr int8_t TILE_FREE_UPDATE = GRID_LOG_FREE_UPDATE;
static constexpr int8_t TILE_OCCUPIED_UPDATE = GRID_LOG_OCC_UPDATE;
static constexpr int8_t TILE_MIN_LOG_ODDS = GRID_LOG_MIN;
static constexpr int8_t TILE_MAX_LOG_ODDS = GRID_LOG_MAX;
static constexpr bool FAST_ENDPOINT_ONLY_MAPPING = false;
static constexpr uint8_t FREE_RAY_STRIDE = 3U;
static constexpr int8_t FAST_HIT_INFLATION_RADIUS_CELLS = 1;
static constexpr uint8_t FREE_RAY_ENDPOINT_GAP_CELLS = 2U;
static constexpr float HIT_INFLATION_MIN_DISTANCE_M = 3.0f;
static constexpr float FAR_STITCH_MIN_DISTANCE_M = 3.0f;
static constexpr float FAR_STITCH_MAX_ENDPOINT_GAP_M = 0.85f;
static constexpr uint8_t FAR_STITCH_MAX_CELLS = 10U;

static constexpr uint8_t GRID_MAX_TRAJECTORY_POINTS = 24U;
static constexpr uint16_t ROBOT_PACKET_MAX_SIZE = static_cast<uint16_t>(21U + (8U * GRID_MAX_TRAJECTORY_POINTS));
static constexpr uint8_t SCAN_OVERLAY_MARKER_B = 0x53U;
static constexpr uint8_t SCAN_OVERLAY_FRAME_GLOBAL = 1U;
static constexpr uint32_t SCAN53_SEND_INTERVAL_MS = 100U;
static constexpr uint8_t SCAN_OVERLAY_MAX_POINTS = 120U;
static constexpr uint16_t SCAN_OVERLAY_HEADER_SIZE = 27U;
static constexpr uint16_t SCAN_OVERLAY_PACKET_MAX_SIZE = static_cast<uint16_t>(SCAN_OVERLAY_HEADER_SIZE + (8U * SCAN_OVERLAY_MAX_POINTS) + 1U);
static constexpr uint8_t RAW_BYTES_PER_ROW = 32;
static constexpr uint8_t MAX_CONSOLE_CMD_LEN = 31;

static char consoleCmdBuf[MAX_CONSOLE_CMD_LEN + 1] = {0};
static uint8_t consoleCmdLen = 0;
static char wifiCmdBuf[MAX_CONSOLE_CMD_LEN + 1] = {0};
static uint8_t wifiCmdLen = 0;
static uint8_t currentMotorPwm = MOTOR_PWM_VALUE;
static bool motorUsingPwm = false;

static uint32_t lastHeartbeatMs = 0;
static uint32_t lastPerfSendMs = 0;
static uint32_t lastGridDecayMs = 0;
static uint32_t lastGridSendMs = 0;
static uint32_t lastRobotSendMs = 0;
static uint32_t lastStatusSendMs = 0;
static uint32_t lastScan53SendMs = 0;
static uint32_t lastImuReadMs = 0;

static uint32_t loopsThisWindow = 0U;
static uint32_t maxLoopTimeMs = 0U;
static uint32_t dirtyTileEvictionCount = 0U;

// Forward declarations
static void RequestDynamicTileFullSync();
static void StaticGridMarkRay(float startX, float startY, float endX, float endY, ScanConfidence confidence);
static uint32_t maxLoopTimeUs = 0U;
static uint32_t gridPacketsSentThisWindow = 0U;
static uint32_t gridPacketsAttemptedThisWindow = 0U;
static uint32_t gridDeltaPacketsBuiltThisWindow = 0U;
static uint32_t gridDeltaPacketsSentThisWindow = 0U;
static uint32_t gridDeltaCellsSentThisWindow = 0U;
static uint32_t asciiLinesSentThisWindow = 0U;
static uint32_t bytesThisWindow = 0;
static uint32_t zeroBytesThisWindow = 0;
static uint32_t nonZeroBytesThisWindow = 0;
static uint32_t packetsThisWindow = 0;
static uint32_t checksumErrorsThisWindow = 0;
static uint32_t validPacketsThisWindow = 0;
static uint32_t malformedHeadersThisWindow = 0;
static uint32_t lengthErrorsThisWindow = 0;
static uint32_t resyncEventsThisWindow = 0;
static uint32_t validPointsThisWindow = 0;
static uint32_t lidarPacketBuildsThisWindow = 0;
static uint32_t lidarTxAttemptsThisWindow = 0;
static uint32_t lidarTxSuccessThisWindow = 0;
static uint32_t lidarTxFailThisWindow = 0;
static uint32_t rejectedPointsThisWindow = 0;
static uint32_t rejectedDistanceThisWindow = 0;
static uint32_t rejectedAngleThisWindow = 0;
static uint32_t rejectedQualityThisWindow = 0;
static uint32_t rejectedPacketThisWindow = 0;
static uint32_t packetDroppedCount = 0;
static uint32_t serialSendBytesThisWindow = 0;
static uint32_t lidarPacketsAcceptedThisWindow = 0;
static uint32_t lidarPacketsReceivedThisWindow = 0;
static uint32_t gridChangedCellsThisWindow = 0;
static uint32_t gridUpdateTimeAccumMsThisWindow = 0;
static uint32_t gridUpdateSamplesThisWindow = 0;
static uint32_t gridSendTimeAccumMsThisWindow = 0;
static uint32_t gridSendSamplesThisWindow = 0;
static uint32_t aa55BytesThisWindow = 0U;
static uint32_t gridBytesThisWindow = 0U;
static uint32_t scan53BytesThisWindow = 0U;
static uint32_t imuBytesThisWindow = 0U;
static uint32_t poseBytesThisWindow = 0U;
static uint32_t scan53DroppedThisWindow = 0U;
static uint32_t scan53QueuedThisWindow = 0U;
static uint32_t wifiPacketsSent = 0;
static uint32_t wifiBytesSent = 0;
static uint32_t wifiSendFailCount = 0;
static uint32_t wifiTxAttempts = 0;
static uint32_t wifiTxSuccess = 0;
static uint32_t wifiTxFail = 0;
static uint32_t wifiTxFailBusy = 0;
static uint32_t wifiTxFailNoClient = 0;
static uint32_t wifiTxFailNotReady = 0;
static uint32_t wifiTxFailTooLarge = 0;
static uint32_t lastWifiTxTestMs = 0;
static uint8_t sampleBytes[MAX_SAMPLE_BYTES] = {0};
static uint16_t sampleCount = 0;

static float lastFirstAngleDeg = 0.0f;
static float lastMidAngleDeg = 0.0f;
static float lastLastAngleDeg = 0.0f;
static float lastFirstDistMm = 0.0f;
static float lastMidDistMm = 0.0f;
static float lastLastDistMm = 0.0f;
static constexpr uint16_t MAX_DYNAMIC_POINTS_PER_SCAN = 120U;

enum MappingMode : uint8_t {
	STATIC_MAPPING_MODE = 0,
	DYNAMIC_MAPPING_MODE = 1,
	MANUAL_POSE_MODE = 2,
};

enum YawMode : uint8_t {
	STATIC_YAW_MODE = 0,
	MANUAL_YAW_MODE = 1,
	IMU_YAW_MODE = 2,
};

// IMU yaw calibration: rotates raw IMU yaw into the robot/map heading frame.
static constexpr float IMU_YAW_OFFSET_DEG = -180.0f;

struct RobotPose {
	float x;
	float y;
	float headingDeg;        // Map yaw used for scan insertion/global LiDAR transform
	float displayHeadingDeg; // Arrow-only yaw sent to the web UI
};

static RobotPose robotPose = {0.0f, 0.0f, 0.0f, 0.0f};
static MappingMode mappingMode = DYNAMIC_MAPPING_MODE;
static YawMode yawMode = IMU_YAW_MODE;
static ImuData imuState = {0.0f, 0.0f, 0.0f, 0U, 0U};
static float filteredMappingYawDeg = 0.0f;
static bool filteredMappingYawValid = false;
static uint32_t poseTelemetrySeq = 0U;
static uint32_t poseDebugSeq = 0U;
static uint32_t imuTelemetrySeq = 0U;
static uint32_t scanStatusSeq = 0U;
static uint32_t scanOverlaySeq = 0U;
static uint32_t frameDebugSeq = 0U;
static uint32_t streamTxDebugSeq = 0U;
static uint32_t gridTelemetrySeq = 0U;
static uint32_t poseMapTelemetrySeq = 0U;
static uint32_t mapInsertDebugSeq = 0U;
static uint32_t lastPoseMapTelemetryMs = 0U;
static uint32_t lastPoseDebugMs = 0U;
static uint32_t lastMapInsertDebugMs = 0U;
static uint32_t lastAngleDebugMs = 0U;
static float lastMapInsertEndpointX = 0.0f;
static float lastMapInsertEndpointY = 0.0f;
static bool lastMapInsertEndpointValid = false;
static float lastPoseDebugX = 0.0f;
static float lastPoseDebugY = 0.0f;
static float lastPoseDebugYawDeg = 0.0f;
static bool lastPoseDebugValid = false;
static uint32_t acceptedScanCount = 0U;
static uint32_t lowConfidenceScanCount = 0U;
static uint32_t rejectedScanCount = 0U;
static float tiltWarnDeg = TILT_WARN_DEG;
static float tiltRejectDeg = TILT_REJECT_DEG;
static ScanConfidence lastScanConfidence = SCAN_ACCEPTED;
static uint32_t gridUpdateSeq = 0U;
static float robotTrajectoryX[GRID_MAX_TRAJECTORY_POINTS] = {0.0f};
static float robotTrajectoryY[GRID_MAX_TRAJECTORY_POINTS] = {0.0f};
static uint8_t robotTrajectoryCount = 0U;
static uint8_t robotTrajectoryStart = 0U;

struct OccupancyTile {
	int16_t tileX = 0;
	int16_t tileY = 0;
	bool valid = false;
	bool dirty = false;
	bool hasData = false;
	uint32_t lastUpdatedMs = 0U;
	int8_t cells[TILE_CELL_COUNT] = {0};
};

static OccupancyTile activeTiles[ACTIVE_TILE_COUNT];
static int16_t activeCenterTileX = 0;
static int16_t activeCenterTileY = 0;
static bool activeTileWindowInitialized = false;
static constexpr float MAP_EXPAND_MOVE_THRESHOLD_M = 0.10f;
static float lastMapExpandPoseX = 0.0f;
static float lastMapExpandPoseY = 0.0f;
static bool lastMapExpandPoseValid = false;
static bool tileMapBoundsValid = false;
static int16_t tileMapMinX = 0;
static int16_t tileMapMaxX = 0;
static int16_t tileMapMinY = 0;
static int16_t tileMapMaxY = 0;
static uint8_t gridPacketBuf[TILE_PACKET_MAX_SIZE] = {0U};
static uint8_t robotPacketBuf[ROBOT_PACKET_MAX_SIZE] = {0U};
static uint8_t scanOverlayPacketBuf[SCAN_OVERLAY_PACKET_MAX_SIZE] = {0U};
static float scanOverlayX[SCAN_OVERLAY_MAX_POINTS] = {0.0f};
static float scanOverlayY[SCAN_OVERLAY_MAX_POINTS] = {0.0f};
static uint8_t scanOverlayCount = 0U;
static uint8_t scanOverlayWriteIndex = 0U;
static bool scanOverlayWrapped = false;
static float scanOverlayPoseX = 0.0f;
static float scanOverlayPoseY = 0.0f;
static float scanOverlayPoseYawDeg = 0.0f;

// ============================================================================
// STATIC LOCAL OCCUPANCY GRID (60x60 @ 0.10 m)
// ============================================================================
static constexpr uint16_t STATIC_GRID_SIZE = 60U;
static constexpr float STATIC_CELL_SIZE_M = 0.10f;
static constexpr uint16_t STATIC_ORIGIN_X = 30U; // grid index for LiDAR center
static constexpr uint16_t STATIC_ORIGIN_Y = 30U; // grid index for LiDAR center
static constexpr uint16_t STATIC_GRID_CELL_COUNT = static_cast<uint16_t>(STATIC_GRID_SIZE * STATIC_GRID_SIZE);
static uint8_t staticGrid[STATIC_GRID_SIZE][STATIC_GRID_SIZE];
static uint8_t dirtyGrid[STATIC_GRID_SIZE][STATIC_GRID_SIZE]; // dirty-cell tracking for delta transmission
static uint32_t dirtyCellCount = 0; // count of cells waiting to be sent as deltas
static uint32_t gridDeltaSequence = 0; // sequence number for delta packets

// ============================================================================
// PRIORITY A — Static grid hit confirmation
// ============================================================================
// Per-cell hit counter for the static 60×60 grid. An endpoint must be hit
// STATIC_HIT_CONFIRM_THRESHOLD times before the full occupied update is applied.
static constexpr uint8_t STATIC_HIT_CONFIRM_THRESHOLD = 1U;
static constexpr uint8_t STATIC_OCC_PENDING_UPDATE = 8U; // fallback nudge before confirmation
static uint8_t staticHitConfirmGrid[STATIC_GRID_SIZE][STATIC_GRID_SIZE];

// ============================================================================
// PRIORITY C — Balanced static grid update weights
// ============================================================================
static constexpr uint8_t STATIC_CELL_UNKNOWN = 127U;
static constexpr uint8_t STATIC_CELL_FREE_THRESHOLD = 90U;
static constexpr uint8_t STATIC_CELL_OCC_THRESHOLD = 135U;

static inline uint8_t StaticGridValueToCategory(uint8_t value) {
	if (value >= STATIC_CELL_OCC_THRESHOLD) return 2U;
	if (value <= STATIC_CELL_FREE_THRESHOLD) return 1U;
	return 0U;
}

static constexpr uint8_t STATIC_OCC_INCREMENT_NORMAL = 12U;
static constexpr uint8_t STATIC_OCC_INCREMENT_WEAK = 6U;
static constexpr uint8_t STATIC_FREE_DECREMENT_NORMAL = 1U;
static constexpr uint8_t STATIC_FREE_DECREMENT_WEAK = 1U;

// ============================================================================
// PRIORITY B — Static grid speckle removal
// ============================================================================
static constexpr bool STATIC_SPECKLE_ENABLE = true;
static constexpr uint8_t STATIC_SPECKLE_OCC_THRESHOLD = 132U; // cells below this are candidates
static constexpr uint8_t STATIC_SPECKLE_MIN_NEIGHBOURS = 1U;  // need >=1 occupied neighbour
static constexpr uint32_t STATIC_SPECKLE_INTERVAL_MS = 2000U;  // run every 2 seconds
static uint32_t lastStaticSpeckleMs = 0U;
static uint32_t staticSpecklesRemovedThisWindow = 0U;

// PRIORITY C — Static grid decay (aging mechanism)
// Decays static grid cells toward unknown (127) periodically.
static constexpr uint32_t STATIC_GRID_DECAY_PERIOD_MS = 15000U;
static uint32_t lastStaticGridDecayMs = 0U;

// PRIORITY D — Mapping diagnostic counters
static uint32_t staticConfirmedOccThisWindow = 0U;
static uint32_t staticPendingOccThisWindow = 0U;
static uint32_t staticFreeUpdatesThisWindow = 0U;
static uint32_t staticJumpRejectedThisWindow = 0U;
static uint32_t mappingFarAcceptedThisWindow = 0U;
static uint32_t mappingFarJumpBypassedThisWindow = 0U;
static uint32_t mappingFarStitchedThisWindow = 0U;
// Packet format: 0xAC 0x5E | u16 width | u16 height | float cell_size | float originX_m | float originY_m | (width*height) bytes | checksum
static constexpr uint8_t STATIC_GRID_MARKER_A = 0xACU;
static constexpr uint8_t STATIC_GRID_MARKER_B = 0x5EU;
// Delta packet format: 0xAC 0x5F | u32 sequence | u16 cell_count | (3 * cell_count) bytes of (x, y, value) | checksum
static constexpr uint8_t STATIC_GRID_DELTA_MARKER_B = 0x5FU;
static constexpr uint32_t STATIC_GRID_PACKET_MAX = 2 + 2 + 2 + 4 + 4 + 4 + STATIC_GRID_CELL_COUNT + 1; // marker + w/h + cell + origin floats + data + checksum
static constexpr uint32_t STATIC_GRID_DELTA_PACKET_MAX = 2 + 4 + 2 + (60 * 3) + 1; // marker + sequence + cell_count + (max 60 cells * 3 bytes) + checksum
static uint8_t staticGridPacketBuf[STATIC_GRID_PACKET_MAX];
static bool staticGridStreamingEnabled = true; // stream compact static grid when grid streaming is enabled
static bool staticGridDirty = true;

static bool gridStreamingEnabled = false;
static bool verboseRawDumpEnabled = true;
static uint32_t lastGridTxMs = 0;
static uint32_t lastGridDeltaSendMs = 0;
static bool fullGridSyncPending = true; // send full grid only on init/reset/manual request
static bool fullTileSyncDirtyMarked = false;
static uint32_t lastStaticGridForcedTxMs = 0;
static constexpr uint32_t STATIC_GRID_MAX_SILENCE_MS = 2000;
static constexpr uint8_t STATIC_MAP_UPDATE_DECIMATION = 2U; // map every Nth point in static mode

enum ParseState : uint8_t {
	WAIT_AA = 0,
	WAIT_55,
	READ_REST,
};

static ParseState parseState = WAIT_AA;
static uint8_t packetBuf[MAX_PACKET_SIZE] = {0};
static uint8_t correctedPacketBuf[MAX_PACKET_SIZE] = {0};
static uint16_t packetPos = 0;
static uint16_t packetExpectedLen = 0;

// Forward declarations for IDE linters
static float SampleLidarAngleDeg(float startDeg, float spanDeg, uint8_t lsn, uint8_t idx);
static float ApplyLidarAngleCorrection(float angleDeg);
static float SampleLidarDistanceMm(const uint8_t *buf, bool hasIntensity, uint8_t idx);

static void LogLine(const char *text) {
	if (text == nullptr) {
		return;
	}
#if ENABLE_USB_DEBUG
	Serial.println(text);
#else
	(void)text;
#endif
}

static void AppendText(char *buf, size_t maxLen, size_t &offset, const char *text) {
	while (text != nullptr && *text != '\0' && offset + 1U < maxLen) {
		buf[offset++] = *text++;
	}
}

static void AppendChar(char *buf, size_t maxLen, size_t &offset, char value) {
	if (offset + 1U < maxLen) {
		buf[offset++] = value;
	}
}

static void AppendUnsigned(char *buf, size_t maxLen, size_t &offset, uint32_t value) {
	char temp[11];
	size_t count = 0U;
	do {
		temp[count++] = static_cast<char>('0' + (value % 10U));
		value /= 10U;
	} while (value != 0U && count < sizeof(temp));
	while (count > 0U) {
		AppendChar(buf, maxLen, offset, temp[--count]);
	}
}

static void AppendSigned(char *buf, size_t maxLen, size_t &offset, int32_t value) {
	if (value < 0) {
		AppendChar(buf, maxLen, offset, '-');
		value = -value;
	}
	AppendUnsigned(buf, maxLen, offset, static_cast<uint32_t>(value));
}

static void AppendFixed(char *buf, size_t maxLen, size_t &offset, float value, uint8_t decimals) {
	uint32_t scale = 1U;
	for (uint8_t i = 0U; i < decimals; ++i) {
		scale *= 10U;
	}
	const float scaledValue = value * static_cast<float>(scale);
	const int32_t rounded = static_cast<int32_t>((scaledValue >= 0.0f) ? (scaledValue + 0.5f) : (scaledValue - 0.5f));
	const int32_t integerPart = rounded / static_cast<int32_t>(scale);
	int32_t fractionPart = rounded % static_cast<int32_t>(scale);
	if (fractionPart < 0) {
		fractionPart = -fractionPart;
	}
	AppendSigned(buf, maxLen, offset, integerPart);
	if (decimals == 0U) {
		return;
	}
	AppendChar(buf, maxLen, offset, '.');
	uint32_t divisor = scale / 10U;
	while (divisor > 0U) {
		const uint32_t digit = static_cast<uint32_t>(fractionPart) / divisor;
		AppendChar(buf, maxLen, offset, static_cast<char>('0' + digit));
		fractionPart %= static_cast<int32_t>(divisor);
		divisor /= 10U;
	}
}

static void DebugUsbOnly(const char *line) {
	if (line == nullptr) {
		return;
	}

	const size_t lineLength = strlen(line);
	uint8_t frame[384];
	if (lineLength + 2U >= sizeof(frame)) {
		return;
	}

	memcpy(frame, line, lineLength);
	frame[lineLength] = '\r';
	frame[lineLength + 1U] = '\n';

#if ENABLE_USB_DEBUG
	Serial.write(frame, lineLength + 2U);
#endif
}

static void PublishTelemetryLine(const char *line) {
	if (line == nullptr) {
		return;
	}

	DebugUsbOnly(line);

#if ENABLE_WIFI_OUTPUT
#if ENABLE_ESP8266_RAW_UART_BRIDGE
	const size_t lineLength = strlen(line);
	uint8_t frame[384];
	if (lineLength + 2U >= sizeof(frame)) {
		return;
	}

	memcpy(frame, line, lineLength);
	frame[lineLength] = '\r';
	frame[lineLength + 1U] = '\n';
	EspSerial.write(frame, lineLength + 2U);
#else
	if (!wifiDriver.isReady() || !wifiDriver.hasActiveClient()) {
		return;
	}

	const size_t lineLength = strlen(line);
	uint8_t frame[384];
	if (lineLength + 2U >= sizeof(frame)) {
		return;
	}

	memcpy(frame, line, lineLength);
	frame[lineLength] = '\r';
	frame[lineLength + 1U] = '\n';
	(void)wifiDriver.queueTcpFrame(frame, lineLength + 2U);
#endif
#endif
}

// C wrapper for other modules to call when they want to publish telemetry
extern "C" void PublishAppTelemetry(const char *line) {
	PublishTelemetryLine(line);
}

static bool SendWebBinaryPacket(const uint8_t *buf, uint32_t len) {
	if (buf == nullptr || len == 0U) {
		return false;
	}

	bool transportOk = false;

#if ENABLE_WIFI_BINARY
#if ENABLE_WIFI_OUTPUT
	++wifiTxAttempts;
#if ENABLE_ESP8266_RAW_UART_BRIDGE
	const size_t espWritten = EspSerial.write(buf, len);
	if (espWritten == len) {
		++wifiPacketsSent;
		wifiBytesSent += len;
		++wifiTxSuccess;
		transportOk = true;
	} else {
		++wifiSendFailCount;
		++wifiTxFail;
		++wifiTxFailBusy;
	}
#else
	bool wifi_ok = false;
	if (!wifiDriver.isReady()) {
		++wifiSendFailCount;
		++wifiTxFail;
		++wifiTxFailNotReady;
	} else if (len > Esp01WifiDriver::kTxBufferSize) {
		++wifiSendFailCount;
		++wifiTxFail;
		++wifiTxFailTooLarge;
	} else if (!wifiDriver.hasActiveClient()) {
		++wifiSendFailCount;
		++wifiTxFail;
		++wifiTxFailNoClient;
	} else {
		wifi_ok = wifiDriver.queueTcpFrame(buf, len);
		if (wifi_ok) {
			++wifiPacketsSent;
			wifiBytesSent += len;
			++wifiTxSuccess;
			transportOk = true;
		} else {
			++wifiSendFailCount;
			++wifiTxFail;
			++wifiTxFailBusy;
		}
	}
#endif
#endif
#endif

#if ENABLE_USB_BINARY_OUTPUT && ENABLE_USB_OUTPUT
	const size_t written = Serial.write(buf, len);
	if (written == len) {
		transportOk = true;
	}
#endif
	serialSendBytesThisWindow += len;
	return transportOk;
}

static uint8_t CalcChecksum(const uint8_t *buf, uint16_t length) {
	uint8_t checksum = 0U;
	for (uint16_t i = 0U; i < length; ++i) {
		checksum ^= buf[i];
	}
	return checksum;
}

static bool SerialWriteCounted(const uint8_t *buf, uint32_t len) {
	if (buf == nullptr || len == 0U) {
		return false;
	}
	return SendWebBinaryPacket(buf, len);
}

static void AppendU16LE(uint8_t *buf, uint16_t &offset, uint16_t value) {
	buf[offset++] = static_cast<uint8_t>(value & 0x00FFU);
	buf[offset++] = static_cast<uint8_t>((value >> 8) & 0x00FFU);
}

static void AppendU32LE(uint8_t *buf, uint16_t &offset, uint32_t value) {
	buf[offset++] = static_cast<uint8_t>(value & 0x000000FFU);
	buf[offset++] = static_cast<uint8_t>((value >> 8) & 0x000000FFU);
	buf[offset++] = static_cast<uint8_t>((value >> 16) & 0x000000FFU);
	buf[offset++] = static_cast<uint8_t>((value >> 24) & 0x000000FFU);
}

static void AppendFloatLE(uint8_t *buf, uint16_t &offset, float value) {
	union {
		float f;
		uint8_t b[4];
	} data;
	data.f = value;
	buf[offset++] = data.b[0];
	buf[offset++] = data.b[1];
	buf[offset++] = data.b[2];
	buf[offset++] = data.b[3];
}

static const char *MappingModeName(MappingMode mode) {
	switch (mode) {
		case STATIC_MAPPING_MODE:
			return "STATIC";
		case DYNAMIC_MAPPING_MODE:
			return "DYNAMIC";
		case MANUAL_POSE_MODE:
			return "MANUAL_POSE";
		default:
			return "UNKNOWN";
	}
}

static const char *YawModeName(YawMode mode) {
	switch (mode) {
		case STATIC_YAW_MODE:
			return "STATIC";
		case MANUAL_YAW_MODE:
			return "MANUAL";
		case IMU_YAW_MODE:
			return "IMU";
		default:
			return "UNKNOWN";
	}
}

enum class CommandSource : uint8_t {
	Usb = 0,
	Wifi = 1,
};

static const char *CommandSourceName(CommandSource source) {
	return (source == CommandSource::Usb) ? "USB" : "WIFI";
}

static float NormalizeYawDeg(float yawDeg) {
	while (yawDeg >= 360.0f) {
		yawDeg -= 360.0f;
	}
	while (yawDeg < 0.0f) {
		yawDeg += 360.0f;
	}
	return yawDeg;
}

static float SignedYawDeltaDeg(float fromDeg, float toDeg) {
	float delta = NormalizeYawDeg(toDeg - fromDeg);
	if (delta > 180.0f) {
		delta -= 360.0f;
	}
	return delta;
}

static float ApplyYawCorrection(float yawDeg) {
	return NormalizeYawDeg(yawDeg + IMU_YAW_OFFSET_DEG);
}

static float GetRobotOutputHeadingDeg() {
	if (isfinite(robotPose.displayHeadingDeg)) {
		return NormalizeYawDeg(robotPose.displayHeadingDeg);
	}
	return 0.0f;
}

static float GetRobotMapHeadingDeg() {
	if (isfinite(robotPose.headingDeg)) {
		return NormalizeYawDeg(robotPose.headingDeg);
	}
	return 0.0f;
}

static int32_t WorldToGlobalCellIndex(float worldValue);
static int16_t WorldToTileIndex(float worldValue);
static int16_t GlobalCellToTileIndex(int32_t cellIndex);
static int8_t ReadTileCellAtGlobalCell(int32_t globalCellX, int32_t globalCellY);
static OccupancyTile *GetOrAllocateTile(int16_t tileX, int16_t tileY);
static void GetTileMapMetrics(uint16_t &width, uint16_t &height, float &originX, float &originY);
static void UpdateRobotPose(float x, float y, float headingDeg);
static void QueueScanOverlayPoint(float globalX, float globalY);
static bool SendScanOverlayPacket(void);
static float MapProjectionYawRad(float headingDeg);
static void LidarPointToWorld(float poseX, float poseY, float headingDeg, const LidarPoint &point, float &worldX, float &worldY);

static bool BuildMapSaveSnapshot(
	uint8_t *outGrid,
	uint16_t &gridW,
	uint16_t &gridH,
	float &cellSizeM,
	float &originXM,
	float &originYM,
	float &poseXM,
	float &poseYM,
	float &yawDeg,
	const char *&mappingModeName) {
	if (outGrid == nullptr) {
		return false;
	}

	gridW = STATIC_GRID_SIZE;
	gridH = STATIC_GRID_SIZE;
	cellSizeM = STATIC_CELL_SIZE_M;
	originXM = -0.5f * static_cast<float>(gridW) * cellSizeM;
	originYM = -0.5f * static_cast<float>(gridH) * cellSizeM;
	poseXM = robotPose.x;
	poseYM = robotPose.y;
	yawDeg = GetRobotMapHeadingDeg();
	mappingModeName = MappingModeName(mappingMode);

	uint32_t index = 0U;
	const int32_t robotCellX = WorldToGlobalCellIndex(robotPose.x);
	const int32_t robotCellY = WorldToGlobalCellIndex(robotPose.y);
	const int32_t startCellX = robotCellX - static_cast<int32_t>(gridW / 2U);
	const int32_t startCellY = robotCellY - static_cast<int32_t>(gridH / 2U);
	originXM = static_cast<float>(startCellX) * TILE_CELL_SIZE_M - TILE_COORD_OFFSET_M;
	originYM = static_cast<float>(startCellY) * TILE_CELL_SIZE_M - TILE_COORD_OFFSET_M;
	cellSizeM = TILE_CELL_SIZE_M;
	for (uint16_t y = 0U; y < gridH; ++y) {
		for (uint16_t x = 0U; x < gridW; ++x) {
			const int8_t value = ReadTileCellAtGlobalCell(startCellX + static_cast<int32_t>(x), startCellY + static_cast<int32_t>(y));
			if (value > 0) {
				outGrid[index++] = 0U;
			} else if (value < 0) {
				outGrid[index++] = 255U;
			} else {
				outGrid[index++] = 128U;
			}
		}
	}
	return true;
}

static const char *ImuStatusName(uint8_t valid) {
	return (valid != 0U) ? "OK" : "ERR";
}

static void SyncYawSource() {
	if (FORCE_STATIONARY_POSE_TEST) {
		robotPose.x = 0.0f;
		robotPose.y = 0.0f;
		robotPose.headingDeg = 0.0f;
		robotPose.displayHeadingDeg = 0.0f;
		return;
	}

	if (yawMode != IMU_YAW_MODE) {
		if (!isfinite(robotPose.headingDeg)) {
			robotPose.headingDeg = 0.0f;
		}
		robotPose.headingDeg = NormalizeYawDeg(robotPose.headingDeg);
		robotPose.displayHeadingDeg = robotPose.headingDeg;
		return;
	}

	if (imuState.valid != 0U && isfinite(imuState.yaw_deg)) {
		const float mapYawDeg = ApplyYawCorrection(imuState.yaw_deg);
		if (!filteredMappingYawValid) {
			filteredMappingYawDeg = mapYawDeg;
			filteredMappingYawValid = true;
		} else {
			const float deltaYawDeg = SignedYawDeltaDeg(filteredMappingYawDeg, mapYawDeg);
			if (fabsf(deltaYawDeg) >= POSE_YAW_DEADBAND_DEG) {
				filteredMappingYawDeg = NormalizeYawDeg(filteredMappingYawDeg + (deltaYawDeg * POSE_YAW_SMOOTH_ALPHA));
			}
		}
		robotPose.headingDeg = NormalizeYawDeg(filteredMappingYawDeg);
		robotPose.displayHeadingDeg = robotPose.headingDeg;
		return;
	}
	if (!isfinite(robotPose.headingDeg)) {
		robotPose.headingDeg = 0.0f;
	}
	robotPose.headingDeg = NormalizeYawDeg(robotPose.headingDeg);
	robotPose.displayHeadingDeg = robotPose.headingDeg;
}

static bool UpdateImuState() {
	const bool ok = imu_read(&imuState);
	SyncYawSource();
	return ok;
}

static void EmitPoseMapTelemetry(uint16_t insertedPoints, uint16_t rejectedPoints) {
	const uint32_t nowMs = millis();
	if ((nowMs - lastPoseMapTelemetryMs) < 500U) {
		return;
	}
	lastPoseMapTelemetryMs = nowMs;

	char line[160];
	size_t offset = 0U;
	const int32_t robotCellX = WorldToGlobalCellIndex(robotPose.x);
	const int32_t robotCellY = WorldToGlobalCellIndex(robotPose.y);
	const int32_t mapMinX = tileMapBoundsValid ? static_cast<int32_t>(tileMapMinX) : 0;
	const int32_t mapMinY = tileMapBoundsValid ? static_cast<int32_t>(tileMapMinY) : 0;
	const int32_t mapMaxX = tileMapBoundsValid ? static_cast<int32_t>(tileMapMaxX) : 0;
	const int32_t mapMaxY = tileMapBoundsValid ? static_cast<int32_t>(tileMapMaxY) : 0;

	AppendText(line, sizeof(line), offset, "POSE_MAP,");
	AppendUnsigned(line, sizeof(line), offset, poseMapTelemetrySeq++);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, robotPose.x, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, robotPose.y, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, NormalizeYawDeg(robotPose.headingDeg), 1U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, robotCellX);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, robotCellY);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, insertedPoints);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, rejectedPoints);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, mapMinX);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, mapMinY);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, mapMaxX);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, mapMaxY);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitPoseTelemetry() {
	char line[112];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "POSE,");
	AppendUnsigned(line, sizeof(line), offset, poseTelemetrySeq++);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, robotPose.x, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, robotPose.y, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, GetRobotMapHeadingDeg(), 1U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, GetRobotOutputHeadingDeg(), 1U);
	line[offset] = '\0';
	PublishTelemetryLine(line);
	poseBytesThisWindow += static_cast<uint32_t>(offset + 2U);
}

static void EmitImuTelemetry() {
	char line[160];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "IMU,");
	AppendUnsigned(line, sizeof(line), offset, imuTelemetrySeq++);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, imuState.roll_deg, 2U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, imuState.pitch_deg, 2U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, imuState.yaw_deg, 2U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendText(line, sizeof(line), offset, ImuStatusName(imuState.valid));
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, imuState.gyro_x_rads, 5U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, imuState.gyro_y_rads, 5U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, imuState.gyro_z_rads, 5U);
	line[offset] = '\0';
	PublishTelemetryLine(line);
	imuBytesThisWindow += static_cast<uint32_t>(offset + 2U);
}

static void EmitScanStatusTelemetry() {
	char line[112];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "SCAN_STATUS,");
	AppendUnsigned(line, sizeof(line), offset, scanStatusSeq++);
	AppendChar(line, sizeof(line), offset, ',');
	switch (lastScanConfidence) {
		case SCAN_ACCEPTED:
			AppendText(line, sizeof(line), offset, "ACCEPTED");
			break;
		case SCAN_LOW_CONFIDENCE:
			AppendText(line, sizeof(line), offset, "LOW_CONFIDENCE");
			break;
		case SCAN_REJECTED_TILT:
			AppendText(line, sizeof(line), offset, "REJECTED_TILT");
			break;
	}
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, acceptedScanCount);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, lowConfidenceScanCount);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, rejectedScanCount);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitModeTelemetry() {
	char line[64];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "MODE,");
	AppendText(line, sizeof(line), offset, MappingModeName(mappingMode));
	AppendChar(line, sizeof(line), offset, ',');
	AppendText(line, sizeof(line), offset, YawModeName(yawMode));
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitGridTelemetry(uint16_t width, uint16_t height, float resolution) {
	char line[96];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "GRID_UPDATE,");
	AppendUnsigned(line, sizeof(line), offset, gridTelemetrySeq++);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, width);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, height);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, resolution, 2U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, millis());
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitMapInfoTelemetry(uint16_t width, uint16_t height, float originX, float originY, float resolution) {
	char line[128];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "MAP_INFO,");
	AppendUnsigned(line, sizeof(line), offset, width);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, height);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, originX, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, originY, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, resolution, 3U);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitMapExpandDebugTelemetry(
	const char *reason,
	uint16_t oldWidth,
	uint16_t oldHeight,
	uint16_t newWidth,
	uint16_t newHeight,
	int32_t robotCellX,
	int32_t robotCellY,
	int32_t endCellX,
	int32_t endCellY,
	float originX,
	float originY) {
	char line[192];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "MAP_EXPAND,");
	AppendUnsigned(line, sizeof(line), offset, poseMapTelemetrySeq++);
	AppendChar(line, sizeof(line), offset, ',');
	AppendText(line, sizeof(line), offset, reason != nullptr ? reason : "UNKNOWN");
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, oldWidth);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, oldHeight);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, newWidth);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, newHeight);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, robotCellX);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, robotCellY);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, endCellX);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, endCellY);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, originX, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, originY, 3U);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitPoseDebugTelemetry(const char *poseSource) {
	const uint32_t nowMs = millis();
	if ((nowMs - lastPoseDebugMs) < POSE_DEBUG_INTERVAL_MS) {
		return;
	}
	lastPoseDebugMs = nowMs;

	const float robotYawDeg = NormalizeYawDeg(robotPose.headingDeg);
	const float robotYawRad = robotYawDeg * (PI / 180.0f);
	const float imuYawRaw = imuState.yaw_deg;
	const float gyroZ = imuState.gyro_z_rads;
	float deltaX = 0.0f;
	float deltaY = 0.0f;
	float deltaYaw = 0.0f;
	bool stationary = false;
	if (lastPoseDebugValid) {
		deltaX = robotPose.x - lastPoseDebugX;
		deltaY = robotPose.y - lastPoseDebugY;
		deltaYaw = SignedYawDeltaDeg(lastPoseDebugYawDeg, robotYawDeg);
		stationary = (fabsf(deltaX) < POSE_TRANSLATION_DEADBAND_M) &&
			(fabsf(deltaY) < POSE_TRANSLATION_DEADBAND_M) &&
			(fabsf(deltaYaw) < POSE_YAW_DEADBAND_DEG);
	}

	char line[192];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "POSE_DEBUG,");
	AppendUnsigned(line, sizeof(line), offset, poseDebugSeq++);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, robotPose.x, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, robotPose.y, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, robotYawDeg, 1U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, robotYawRad, 4U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, imuYawRaw, 1U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, gyroZ, 4U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, stationary ? 1U : 0U);
	line[offset] = '\0';
	PublishTelemetryLine(line);

	lastPoseDebugX = robotPose.x;
	lastPoseDebugY = robotPose.y;
	lastPoseDebugYawDeg = robotYawDeg;
	lastPoseDebugValid = true;
}

static void EmitMapInsertDebugTelemetry(uint16_t insertedPoints, uint16_t rejectedPoints) {
	const uint32_t nowMs = millis();
	if ((nowMs - lastMapInsertDebugMs) < MAP_INSERT_DEBUG_INTERVAL_MS) {
		return;
	}
	lastMapInsertDebugMs = nowMs;

	const int32_t originCellX = WorldToGlobalCellIndex(robotPose.x);
	const int32_t originCellY = WorldToGlobalCellIndex(robotPose.y);
	const int32_t firstEndpointX = lastMapInsertEndpointValid ? WorldToGlobalCellIndex(lastMapInsertEndpointX) : 0;
	const int32_t firstEndpointY = lastMapInsertEndpointValid ? WorldToGlobalCellIndex(lastMapInsertEndpointY) : 0;

	char line[192];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "MAP_INSERT_DEBUG,");
	AppendUnsigned(line, sizeof(line), offset, mapInsertDebugSeq++);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, originCellX);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, originCellY);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, firstEndpointX);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, firstEndpointY);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, insertedPoints);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, rejectedPoints);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitMapExpandTelemetry(uint16_t oldWidth, uint16_t oldHeight, uint16_t newWidth, uint16_t newHeight, float originX, float originY) {
	char line[144];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "MAP_EXPAND,");
	AppendUnsigned(line, sizeof(line), offset, oldWidth);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, oldHeight);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, newWidth);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, newHeight);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, originX, 3U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, originY, 3U);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitScanInsertTelemetry(uint16_t validPoints, uint16_t rejectedPoints, int32_t robotCellX, int32_t robotCellY) {
	char line[128];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "SCAN_INSERT,");
	AppendUnsigned(line, sizeof(line), offset, validPoints);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, rejectedPoints);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, robotCellX);
	AppendChar(line, sizeof(line), offset, ',');
	AppendSigned(line, sizeof(line), offset, robotCellY);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitScanRejectedTiltTelemetry(float rollDeg, float pitchDeg) {
	char line[96];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "SCAN_REJECTED_TILT,");
	AppendFixed(line, sizeof(line), offset, rollDeg, 2U);
	AppendChar(line, sizeof(line), offset, ',');
	AppendFixed(line, sizeof(line), offset, pitchDeg, 2U);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitPerfTelemetry(uint32_t avgGridUpdateMs, uint32_t avgGridSendMs) {
	char line[512];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "PERF,GRID_UPDATE_MS=");
	AppendUnsigned(line, sizeof(line), offset, avgGridUpdateMs);
	AppendText(line, sizeof(line), offset, ",GRID_SEND_MS=");
	AppendUnsigned(line, sizeof(line), offset, avgGridSendMs);
	AppendText(line, sizeof(line), offset, ",GRID_CHANGED_CELLS=");
	AppendUnsigned(line, sizeof(line), offset, gridChangedCellsThisWindow);
	AppendText(line, sizeof(line), offset, ",LIDAR_POINTS_ACCEPTED=");
	AppendUnsigned(line, sizeof(line), offset, validPointsThisWindow);
	AppendText(line, sizeof(line), offset, ",LIDAR_POINTS_REJECTED=");
	AppendUnsigned(line, sizeof(line), offset, rejectedPointsThisWindow);
	AppendText(line, sizeof(line), offset, ",PACKET_DROPPED_COUNT=");
	AppendUnsigned(line, sizeof(line), offset, packetDroppedCount);
	AppendText(line, sizeof(line), offset, ",SERIAL_SEND_BYTES=");
	AppendUnsigned(line, sizeof(line), offset, serialSendBytesThisWindow);
	AppendText(line, sizeof(line), offset, ",REJ_DISTANCE=");
	AppendUnsigned(line, sizeof(line), offset, rejectedDistanceThisWindow);
	AppendText(line, sizeof(line), offset, ",REJ_ANGLE=");
	AppendUnsigned(line, sizeof(line), offset, rejectedAngleThisWindow);
	AppendText(line, sizeof(line), offset, ",REJ_QUALITY=");
	AppendUnsigned(line, sizeof(line), offset, rejectedQualityThisWindow);
	AppendText(line, sizeof(line), offset, ",REJ_PACKET=");
	AppendUnsigned(line, sizeof(line), offset, rejectedPacketThisWindow);
	AppendText(line, sizeof(line), offset, ",LIDAR_PKTS_RX=");
	AppendUnsigned(line, sizeof(line), offset, lidarPacketsReceivedThisWindow);
	AppendText(line, sizeof(line), offset, ",LIDAR_PKTS_OK=");
	AppendUnsigned(line, sizeof(line), offset, lidarPacketsAcceptedThisWindow);
	AppendText(line, sizeof(line), offset, ",PACKET_BUILDS=");
	AppendUnsigned(line, sizeof(line), offset, lidarPacketBuildsThisWindow);
	AppendText(line, sizeof(line), offset, ",TX_ATTEMPTS=");
	AppendUnsigned(line, sizeof(line), offset, lidarTxAttemptsThisWindow);
	AppendText(line, sizeof(line), offset, ",TX_SUCCESS=");
	AppendUnsigned(line, sizeof(line), offset, lidarTxSuccessThisWindow);
	AppendText(line, sizeof(line), offset, ",GRID_PACKETS_SENT=");
	AppendUnsigned(line, sizeof(line), offset, gridPacketsSentThisWindow);
	AppendText(line, sizeof(line), offset, ",SD_SAVE_ACTIVE=");
	AppendUnsigned(line, sizeof(line), offset, mapStorageIsSaveActive() ? 1U : 0U);
	AppendText(line, sizeof(line), offset, ",SD_CHUNKS_WRITTEN=");
	AppendUnsigned(line, sizeof(line), offset, mapStorageGetChunksWritten());
	AppendText(line, sizeof(line), offset, ",MAX_SD_CHUNK_US=");
	AppendUnsigned(line, sizeof(line), offset, mapStorageGetMaxChunkUs());
	AppendText(line, sizeof(line), offset, ",AVG_SD_CHUNK_US=");
	AppendUnsigned(line, sizeof(line), offset, mapStorageGetAvgChunkUs());
	AppendText(line, sizeof(line), offset, ",LOOP_MAX_US=");
	AppendUnsigned(line, sizeof(line), offset, maxLoopTimeUs);
	AppendText(line, sizeof(line), offset, ",MALFORMED_PACKETS=");
	AppendUnsigned(line, sizeof(line), offset, malformedHeadersThisWindow);
	AppendText(line, sizeof(line), offset, ",CHECKSUM_ERRORS=");
	AppendUnsigned(line, sizeof(line), offset, checksumErrorsThisWindow);
	AppendText(line, sizeof(line), offset, ",dirty_tile_evict=");
	AppendUnsigned(line, sizeof(line), offset, dirtyTileEvictionCount);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static void EmitStreamTxDebugTelemetry(uint32_t avgGridUpdateMs) {
	char line[256];
	size_t offset = 0U;
	AppendText(line, sizeof(line), offset, "STREAM_TX_DEBUG,");
	AppendUnsigned(line, sizeof(line), offset, streamTxDebugSeq++);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, aa55BytesThisWindow);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, gridBytesThisWindow);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, scan53BytesThisWindow);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, imuBytesThisWindow);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, poseBytesThisWindow);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, Serial.availableForWrite());
	AppendChar(line, sizeof(line), offset, ',');
#if ENABLE_WIFI_OUTPUT
#if ENABLE_ESP8266_RAW_UART_BRIDGE
	AppendUnsigned(line, sizeof(line), offset, 1U);
#else
	AppendUnsigned(line, sizeof(line), offset, wifiDriver.isReady() && wifiDriver.hasActiveClient() ? 1U : 0U);
#endif
#else
	AppendUnsigned(line, sizeof(line), offset, 0U);
#endif
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, maxLoopTimeMs);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, avgGridUpdateMs);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, scan53QueuedThisWindow);
	AppendChar(line, sizeof(line), offset, ',');
	AppendUnsigned(line, sizeof(line), offset, scan53DroppedThisWindow);
	line[offset] = '\0';
	PublishTelemetryLine(line);
}

static uint8_t DynamicGridPacketValue(int8_t value) {
	if (value > 10) {
		return 220U;
	}
	if (value < -10) {
		return 20U;
	}
	return 127U;
}

// Attempt to resynchronize the parser buffer after a bad packet/checksum.
// Scans for the next 0xAA 0x55 header within the current packet buffer and
// shifts remaining bytes to the front so parsing can continue without dropping
// the next possible packet. If nothing found, resets parser to WAIT_AA.
static void ResyncPacketBuffer() {
	if (packetPos < 2) {
		parseState = WAIT_AA;
		packetPos = 0U;
		packetExpectedLen = 0U;
		return;
	}

	for (uint16_t i = 1U; i + 1U < packetPos; ++i) {
		if (packetBuf[i] == 0xAAU && packetBuf[i + 1U] == 0x55U) {
			// Collision Avoidance: In YDLidar, a distance of 5.48m is 0xAA 0x55.
			// To avoid syncing to a valid distance, check if the CT/LSN bytes look valid.
			// CT (byte 2) should have low bits set for packet types, LSN (byte 3) <= 64.
			if (i + 3 < packetPos) {
				const uint8_t lsn = packetBuf[i + 3];
				if (lsn == 0 || lsn > 64) continue; 
			}
			// shift buffer left so header starts at 0
			const uint16_t newLen = static_cast<uint16_t>(packetPos - i);
			for (uint16_t j = 0U; j < newLen; ++j) {
				packetBuf[j] = packetBuf[i + j];
			}
			packetPos = newLen;
			packetExpectedLen = 0U; 
			parseState = READ_REST;
			++resyncEventsThisWindow;
			return;
		}
	}

	// not found, reset
	parseState = WAIT_AA;
	packetPos = 0U;
	packetExpectedLen = 0U;
	++resyncEventsThisWindow;
}

static int32_t FloorDiv(int32_t value, int32_t divisor) {
	int32_t quotient = value / divisor;
	int32_t remainder = value % divisor;
	if (remainder != 0 && ((remainder > 0) != (divisor > 0))) {
		--quotient;
	}
	return quotient;
}

static int32_t WorldToGlobalCellIndex(float worldValue) {
	return static_cast<int32_t>(floorf((worldValue + TILE_COORD_OFFSET_M) / TILE_CELL_SIZE_M));
}

static int16_t WorldToTileIndex(float worldValue) {
	return GlobalCellToTileIndex(WorldToGlobalCellIndex(worldValue));
}

static int16_t GlobalCellToTileIndex(int32_t cellIndex) {
	return static_cast<int16_t>(FloorDiv(cellIndex, static_cast<int32_t>(TILE_SIZE_CELLS)));
}

static int16_t GlobalCellToLocalIndex(int32_t cellIndex) {
	const int16_t tileIndex = GlobalCellToTileIndex(cellIndex);
	return static_cast<int16_t>(cellIndex - (static_cast<int32_t>(tileIndex) * static_cast<int32_t>(TILE_SIZE_CELLS)));
}

static void ClearTile(OccupancyTile &tile, int16_t tileX, int16_t tileY, bool dirty = false) {
	tile.tileX = tileX;
	tile.tileY = tileY;
	tile.valid = true;
	tile.dirty = dirty;
	tile.hasData = false;
	tile.lastUpdatedMs = millis();
	for (uint16_t i = 0U; i < TILE_CELL_COUNT; ++i) {
		tile.cells[i] = 0;
	}
}

static void GetTileMapMetrics(uint16_t &width, uint16_t &height, float &originX, float &originY) {
	if (!tileMapBoundsValid) {
		width = TILE_SIZE_CELLS;
		height = TILE_SIZE_CELLS;
		originX = -TILE_COORD_OFFSET_M;
		originY = -TILE_COORD_OFFSET_M;
		return;
	}

	width = static_cast<uint16_t>((tileMapMaxX - tileMapMinX + 1) * TILE_SIZE_CELLS);
	height = static_cast<uint16_t>((tileMapMaxY - tileMapMinY + 1) * TILE_SIZE_CELLS);
	originX = static_cast<float>(tileMapMinX) * TILE_WORLD_SIZE_M - TILE_COORD_OFFSET_M;
	originY = static_cast<float>(tileMapMinY) * TILE_WORLD_SIZE_M - TILE_COORD_OFFSET_M;
}

static void PublishTileMapInfo(void) {
	uint16_t width = 0U;
	uint16_t height = 0U;
	float originX = 0.0f;
	float originY = 0.0f;
	GetTileMapMetrics(width, height, originX, originY);
	EmitMapInfoTelemetry(width, height, originX, originY, TILE_CELL_SIZE_M);
}

static void UpdateTileMapBounds(int16_t tileX, int16_t tileY) {
	uint16_t oldWidth = 0U;
	uint16_t oldHeight = 0U;
	float oldOriginX = 0.0f;
	float oldOriginY = 0.0f;
	GetTileMapMetrics(oldWidth, oldHeight, oldOriginX, oldOriginY);
	const bool hadBounds = tileMapBoundsValid;

	if (!tileMapBoundsValid) {
		tileMapMinX = tileMapMaxX = tileX;
		tileMapMinY = tileMapMaxY = tileY;
		tileMapBoundsValid = true;
	} else {
		if (tileX < tileMapMinX) tileMapMinX = tileX;
		if (tileX > tileMapMaxX) tileMapMaxX = tileX;
		if (tileY < tileMapMinY) tileMapMinY = tileY;
		if (tileY > tileMapMaxY) tileMapMaxY = tileY;
	}

	uint16_t newWidth = 0U;
	uint16_t newHeight = 0U;
	float newOriginX = 0.0f;
	float newOriginY = 0.0f;
	GetTileMapMetrics(newWidth, newHeight, newOriginX, newOriginY);
	if (!hadBounds || oldWidth != newWidth || oldHeight != newHeight || fabsf(oldOriginX - newOriginX) > 0.001f || fabsf(oldOriginY - newOriginY) > 0.001f) {
		const int32_t robotCellX = WorldToGlobalCellIndex(robotPose.x);
		const int32_t robotCellY = WorldToGlobalCellIndex(robotPose.y);
		const int32_t endCellX = static_cast<int32_t>(tileX) * static_cast<int32_t>(TILE_SIZE_CELLS);
		const int32_t endCellY = static_cast<int32_t>(tileY) * static_cast<int32_t>(TILE_SIZE_CELLS);
		EmitMapExpandDebugTelemetry("TILE_REQUIRED", oldWidth, oldHeight, newWidth, newHeight, robotCellX, robotCellY, endCellX, endCellY, newOriginX, newOriginY);
		EmitMapExpandTelemetry(oldWidth, oldHeight, newWidth, newHeight, newOriginX, newOriginY);
		PublishTileMapInfo();
	}
}

static bool RobotMovedEnoughForMapExpand(float x, float y) {
	if (!lastMapExpandPoseValid) {
		lastMapExpandPoseX = x;
		lastMapExpandPoseY = y;
		lastMapExpandPoseValid = true;
		return true;
	}

	const float dx = x - lastMapExpandPoseX;
	const float dy = y - lastMapExpandPoseY;
	return ((dx * dx) + (dy * dy)) >= (MAP_EXPAND_MOVE_THRESHOLD_M * MAP_EXPAND_MOVE_THRESHOLD_M);
}

static void InitializeActiveTileWindow(float centerX, float centerY) {
	activeCenterTileX = WorldToTileIndex(centerX);
	activeCenterTileY = WorldToTileIndex(centerY);
	tileMapBoundsValid = false;
	for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
		activeTiles[i].valid = false;
		activeTiles[i].dirty = false;
		activeTiles[i].lastUpdatedMs = 0U;
	}

	for (int16_t dy = ACTIVE_TILE_MIN_OFFSET; dy <= ACTIVE_TILE_MAX_OFFSET; ++dy) {
		for (int16_t dx = ACTIVE_TILE_MIN_OFFSET; dx <= ACTIVE_TILE_MAX_OFFSET; ++dx) {
			GetOrAllocateTile(activeCenterTileX + dx, activeCenterTileY + dy);
		}
	}
	activeTileWindowInitialized = true;
}

static void EnsureActiveTileWindow(float centerX, float centerY) {
	if (!activeTileWindowInitialized) {
		InitializeActiveTileWindow(centerX, centerY);
		lastMapExpandPoseX = centerX;
		lastMapExpandPoseY = centerY;
		lastMapExpandPoseValid = true;
		PublishTileMapInfo();
		RequestDynamicTileFullSync();
		return;
	}

	if (!RobotMovedEnoughForMapExpand(centerX, centerY)) {
		return;
	}

	const int16_t newCenterTileX = WorldToTileIndex(centerX);
	const int16_t newCenterTileY = WorldToTileIndex(centerY);

	if (newCenterTileX == activeCenterTileX && newCenterTileY == activeCenterTileY) {
		lastMapExpandPoseX = centerX;
		lastMapExpandPoseY = centerY;
		lastMapExpandPoseValid = true;
		return;
	}

	activeCenterTileX = newCenterTileX;
	activeCenterTileY = newCenterTileY;
	for (int16_t dy = ACTIVE_TILE_MIN_OFFSET; dy <= ACTIVE_TILE_MAX_OFFSET; ++dy) {
		for (int16_t dx = ACTIVE_TILE_MIN_OFFSET; dx <= ACTIVE_TILE_MAX_OFFSET; ++dx) {
			GetOrAllocateTile(activeCenterTileX + dx, activeCenterTileY + dy);
		}
	}

	lastMapExpandPoseX = centerX;
	lastMapExpandPoseY = centerY;
	lastMapExpandPoseValid = true;
	PublishTileMapInfo();
	RequestDynamicTileFullSync();
}

static OccupancyTile *FindTile(int16_t tileX, int16_t tileY) {
	for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
		OccupancyTile &tile = activeTiles[i];
		if (tile.valid && tile.tileX == tileX && tile.tileY == tileY) {
			return &tile;
		}
	}
	return nullptr;
}

static OccupancyTile *SelectTileSlotForAllocation(void) {
	// 1. Prefer invalid slots first
	for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
		OccupancyTile &tile = activeTiles[i];
		if (!tile.valid) {
			return &tile;
		}
	}

	// 2. Prefer oldest clean slot
	OccupancyTile *oldestClean = nullptr;
	OccupancyTile *oldestAny = nullptr;
	for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
		OccupancyTile &tile = activeTiles[i];
		if (oldestAny == nullptr || tile.lastUpdatedMs < oldestAny->lastUpdatedMs) {
			oldestAny = &tile;
		}
		if (!tile.dirty && (oldestClean == nullptr || tile.lastUpdatedMs < oldestClean->lastUpdatedMs)) {
			oldestClean = &tile;
		}
	}

	if (oldestClean != nullptr) {
		return oldestClean;
	}

	// 3. Every tile is dirty. We are forced to evict a dirty tile.
	if (oldestAny != nullptr) {
		dirtyTileEvictionCount++;
		// Schedule sync without disrupting current in-progress syncs
		if (!fullGridSyncPending) {
			RequestDynamicTileFullSync();
		}
	}

	return oldestAny;
}

static OccupancyTile* GetOrAllocateTile(int16_t tileX, int16_t tileY) {
	OccupancyTile *existing = FindTile(tileX, tileY);
	if (existing != nullptr) {
		existing->lastUpdatedMs = millis();
		return existing;
	}

	OccupancyTile *slot = SelectTileSlotForAllocation();
	if (slot == nullptr) {
		return nullptr;
	}
	ClearTile(*slot, tileX, tileY, false);
	UpdateTileMapBounds(tileX, tileY);
	return slot;
}

static OccupancyTile *FindTileForGlobalCell(int32_t globalCellX, int32_t globalCellY) {
	const int16_t tileX = GlobalCellToTileIndex(globalCellX);
	const int16_t tileY = GlobalCellToTileIndex(globalCellY);
	return FindTile(tileX, tileY);
}

static void UpdateTileCellAtGlobalCell(int32_t globalCellX, int32_t globalCellY, int8_t delta, bool occupied) {
	OccupancyTile *tile = nullptr;
	if (occupied) {
		const int16_t tileX = GlobalCellToTileIndex(globalCellX);
		const int16_t tileY = GlobalCellToTileIndex(globalCellY);
		tile = GetOrAllocateTile(tileX, tileY);
	} else {
		tile = FindTileForGlobalCell(globalCellX, globalCellY);
	}
	if (tile == nullptr) {
		return;
	}

	const int16_t localX = GlobalCellToLocalIndex(globalCellX);
	const int16_t localY = GlobalCellToLocalIndex(globalCellY);
	if (localX < 0 || localY < 0 || localX >= TILE_SIZE_CELLS || localY >= TILE_SIZE_CELLS) {
		return;
	}

	const uint16_t index = static_cast<uint16_t>(localY * TILE_SIZE_CELLS + localX);
	int16_t newValue = static_cast<int16_t>(tile->cells[index]) + static_cast<int16_t>(delta);
	if (newValue > TILE_MAX_LOG_ODDS) newValue = TILE_MAX_LOG_ODDS;
	if (newValue < TILE_MIN_LOG_ODDS) newValue = TILE_MIN_LOG_ODDS;
	if (!occupied && tile->cells[index] >= GRID_LOG_OCC_THRESHOLD) {
		return;
	}

	const int8_t nextValue = static_cast<int8_t>(newValue);
	if (tile->cells[index] == nextValue) {
		return;
	}
	tile->cells[index] = nextValue;
	tile->dirty = true;
	tile->hasData = true;
	tile->lastUpdatedMs = millis();
}

static void UpdateTileCell(float worldX, float worldY, int8_t delta, bool occupied) {
	UpdateTileCellAtGlobalCell(WorldToGlobalCellIndex(worldX), WorldToGlobalCellIndex(worldY), delta, occupied);
}


static void MarkFreeRay(float startX, float startY, float endX, float endY) {
	int32_t x0 = WorldToGlobalCellIndex(startX);
	int32_t y0 = WorldToGlobalCellIndex(startY);
	const int32_t x1 = WorldToGlobalCellIndex(endX);
	const int32_t y1 = WorldToGlobalCellIndex(endY);

	const int32_t dx = abs(x1 - x0);
	const int32_t sx = (x0 < x1) ? 1 : -1;
	const int32_t dy = -abs(y1 - y0);
	const int32_t sy = (y0 < y1) ? 1 : -1;
	int32_t err = dx + dy;

	while (true) {
		if (x0 == x1 && y0 == y1) {
			break;
		}
		const int32_t remainingX = abs(x1 - x0);
		const int32_t remainingY = abs(y1 - y0);
		const int32_t remainingCells = (remainingX > remainingY) ? remainingX : remainingY;
		if (remainingCells > FREE_RAY_ENDPOINT_GAP_CELLS) {
			UpdateTileCellAtGlobalCell(x0, y0, TILE_FREE_UPDATE, false);
		}
		const int32_t e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			x0 += sx;
		}
		if (e2 <= dx) {
			err += dx;
			y0 += sy;
		}
	}
}

static void MarkHitCell(float hitX, float hitY) {
	UpdateTileCell(hitX, hitY, TILE_OCCUPIED_UPDATE, true);
}

static void MarkHitCellFast(float hitX, float hitY, bool inflateNeighbours) {
	const int32_t centerX = WorldToGlobalCellIndex(hitX);
	const int32_t centerY = WorldToGlobalCellIndex(hitY);
	if (!inflateNeighbours) {
		UpdateTileCellAtGlobalCell(centerX, centerY, TILE_OCCUPIED_UPDATE, true);
		return;
	}
	for (int8_t dy = -FAST_HIT_INFLATION_RADIUS_CELLS; dy <= FAST_HIT_INFLATION_RADIUS_CELLS; ++dy) {
		for (int8_t dx = -FAST_HIT_INFLATION_RADIUS_CELLS; dx <= FAST_HIT_INFLATION_RADIUS_CELLS; ++dx) {
			const bool center = (dx == 0 && dy == 0);
			UpdateTileCellAtGlobalCell(
				centerX + dx,
				centerY + dy,
				center ? TILE_OCCUPIED_UPDATE : static_cast<int8_t>(1),
				true);
		}
	}
}

static void MarkOccupiedSegment(float startX, float startY, float endX, float endY) {
	int32_t x0 = WorldToGlobalCellIndex(startX);
	int32_t y0 = WorldToGlobalCellIndex(startY);
	const int32_t x1 = WorldToGlobalCellIndex(endX);
	const int32_t y1 = WorldToGlobalCellIndex(endY);

	const int32_t dxAbs = abs(x1 - x0);
	const int32_t dyAbs = abs(y1 - y0);
	const int32_t maxCells = (dxAbs > dyAbs) ? dxAbs : dyAbs;
	if (maxCells <= 0 || maxCells > FAR_STITCH_MAX_CELLS) {
		return;
	}

	const int32_t sx = (x0 < x1) ? 1 : -1;
	const int32_t dy = -dyAbs;
	const int32_t sy = (y0 < y1) ? 1 : -1;
	int32_t err = dxAbs + dy;

	while (true) {
		UpdateTileCellAtGlobalCell(x0, y0, GRID_LOG_OCC_THRESHOLD, true);
		if (x0 == x1 && y0 == y1) {
			break;
		}
		const int32_t e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			x0 += sx;
		}
		if (e2 <= dxAbs) {
			err += dxAbs;
			y0 += sy;
		}
	}
	++mappingFarStitchedThisWindow;
}

static int8_t ReadTileCellAtGlobalCell(int32_t globalCellX, int32_t globalCellY) {
	const int16_t tileX = GlobalCellToTileIndex(globalCellX);
	const int16_t tileY = GlobalCellToTileIndex(globalCellY);
	const OccupancyTile *tile = FindTile(tileX, tileY);
	if (tile == nullptr) {
		return 0;
	}

	const int16_t localX = GlobalCellToLocalIndex(globalCellX);
	const int16_t localY = GlobalCellToLocalIndex(globalCellY);
	if (localX < 0 || localY < 0 || localX >= TILE_SIZE_CELLS || localY >= TILE_SIZE_CELLS) {
		return 0;
	}

	const uint16_t index = static_cast<uint16_t>(localY * TILE_SIZE_CELLS + localX);
	return tile->cells[index];
}

static float MapProjectionYawRad(float headingDeg) {
	return (MAP_YAW_SIGN * NormalizeYawDeg(headingDeg)) * (PI / 180.0f);
}

static void LidarPointToWorld(float poseX, float poseY, float headingDeg, const LidarPoint &point, float &worldX, float &worldY) {
	const float yawRad = MapProjectionYawRad(headingDeg);
	const float cosYaw = cosf(yawRad);
	const float sinYaw = sinf(yawRad);
	const float localX = point.distance_m * cosf(point.angle_rad);
	const float localY = point.distance_m * sinf(point.angle_rad);
	worldX = poseX + (localX * cosYaw) - (localY * sinYaw);
	worldY = poseY + (localX * sinYaw) + (localY * cosYaw);
}

static void InsertStaticScan(const LidarPoint *points, uint16_t count, ScanConfidence confidence) {
	if (points == nullptr || count == 0U || confidence == SCAN_REJECTED_TILT) {
		return;
	}
	if (!isfinite(robotPose.x) || !isfinite(robotPose.y) || !isfinite(robotPose.headingDeg)) {
		return;
	}

	const float yawDeg = NormalizeYawDeg(robotPose.headingDeg);
	uint16_t inserted = 0U;
	uint16_t rejected = 0U;

	for (uint16_t i = 0U; i < count; ++i) {
		const LidarPoint &point = points[i];
		if (!point.valid || !isfinite(point.distance_m) || !isfinite(point.angle_rad) ||
		    point.distance_m <= LIDAR_MIN_DISTANCE_M || point.distance_m > LIDAR_MAX_DISTANCE_M) {
			++rejected;
			continue;
		}

		float endX = robotPose.x;
		float endY = robotPose.y;
		LidarPointToWorld(robotPose.x, robotPose.y, yawDeg, point, endX, endY);

		StaticGridMarkRay(robotPose.x, robotPose.y, endX, endY, confidence);
		QueueScanOverlayPoint(endX, endY);
		++inserted;
	}

	const int32_t robotCellX = static_cast<int32_t>(STATIC_ORIGIN_X + roundf(robotPose.x / STATIC_CELL_SIZE_M));
	const int32_t robotCellY = static_cast<int32_t>(STATIC_ORIGIN_Y + roundf(robotPose.y / STATIC_CELL_SIZE_M));
	EmitScanInsertTelemetry(inserted, rejected, robotCellX, robotCellY);
	EmitPoseMapTelemetry(inserted, rejected);
	EmitMapInsertDebugTelemetry(inserted, rejected);
	EmitPoseDebugTelemetry(YawModeName(yawMode));
}

static void InsertDynamicScanIntoTiles(const LidarPoint *points, uint16_t count, ScanConfidence confidence) {
	if (points == nullptr || count == 0U || confidence == SCAN_REJECTED_TILT) {
		return;
	}
	if (!isfinite(robotPose.x) || !isfinite(robotPose.y) || !isfinite(robotPose.headingDeg)) {
		return;
	}

	EnsureActiveTileWindow(robotPose.x, robotPose.y);
	const float yawDeg = NormalizeYawDeg(robotPose.headingDeg);
	const float yawRad = MapProjectionYawRad(yawDeg);

	uint16_t inserted = 0U;
	uint16_t rejected = 0U;
	lastMapInsertEndpointValid = false;
	bool previousFarEndpointValid = false;
	float previousFarEndpointX = 0.0f;
	float previousFarEndpointY = 0.0f;
	float previousFarEndpointDistanceM = 0.0f;
	for (uint16_t i = 0U; i < count; ++i) {
		const LidarPoint &point = points[i];
		if (!point.valid || !isfinite(point.distance_m) || !isfinite(point.angle_rad) ||
		    point.distance_m <= 0.0f || point.distance_m > LIDAR_MAX_DISTANCE_M) {
			++rejected;
			previousFarEndpointValid = false;
			continue;
		}

		float endX = robotPose.x;
		float endY = robotPose.y;
		LidarPointToWorld(robotPose.x, robotPose.y, yawDeg, point, endX, endY);
		if (!lastMapInsertEndpointValid) {
			lastMapInsertEndpointX = endX;
			lastMapInsertEndpointY = endY;
			lastMapInsertEndpointValid = true;
		}
		if (FAST_ENDPOINT_ONLY_MAPPING) {
			MarkHitCellFast(endX, endY, point.distance_m >= HIT_INFLATION_MIN_DISTANCE_M);
		} else {
			if ((inserted % FREE_RAY_STRIDE) == 0U) {
				MarkFreeRay(robotPose.x, robotPose.y, endX, endY);
			}
			MarkHitCellFast(endX, endY, point.distance_m >= HIT_INFLATION_MIN_DISTANCE_M);
		}
		if (point.distance_m >= FAR_STITCH_MIN_DISTANCE_M) {
			if (previousFarEndpointValid && previousFarEndpointDistanceM >= FAR_STITCH_MIN_DISTANCE_M) {
				const float dx = endX - previousFarEndpointX;
				const float dy = endY - previousFarEndpointY;
				const float gapSq = (dx * dx) + (dy * dy);
				if (gapSq <= (FAR_STITCH_MAX_ENDPOINT_GAP_M * FAR_STITCH_MAX_ENDPOINT_GAP_M)) {
					MarkOccupiedSegment(previousFarEndpointX, previousFarEndpointY, endX, endY);
				}
			}
			previousFarEndpointX = endX;
			previousFarEndpointY = endY;
			previousFarEndpointDistanceM = point.distance_m;
			previousFarEndpointValid = true;
		} else {
			previousFarEndpointValid = false;
		}
		QueueScanOverlayPoint(endX, endY);
		++inserted;
	}

	EmitScanInsertTelemetry(inserted, rejected, WorldToGlobalCellIndex(robotPose.x), WorldToGlobalCellIndex(robotPose.y));
	EmitPoseMapTelemetry(inserted, rejected);
	EmitMapInsertDebugTelemetry(inserted, rejected);
	EmitPoseDebugTelemetry(YawModeName(yawMode));
	PublishTileMapInfo();
}

// ----- Static grid helpers -------------------------------------------------
// PRIORITY A+C — Occupied increment with hit confirmation and balanced weight.
// Only applies full occupied update (+STATIC_OCC_INCREMENT) after the cell has
// been hit STATIC_HIT_CONFIRM_THRESHOLD times. Below that, a weak pending
// update (+STATIC_OCC_PENDING_UPDATE) is used instead.
static inline bool StaticGridIncrementOccupied(uint16_t gx, uint16_t gy, ScanConfidence confidence) {
	// PRIORITY A — Hit confirmation
	uint8_t hitCount = staticHitConfirmGrid[gy][gx];
	if (hitCount < 255U) {
		staticHitConfirmGrid[gy][gx] = hitCount + 1U;
	}

	uint8_t increment;
	if (hitCount + 1U >= STATIC_HIT_CONFIRM_THRESHOLD) {
		increment = (confidence == SCAN_LOW_CONFIDENCE) ? STATIC_OCC_INCREMENT_WEAK : STATIC_OCC_INCREMENT_NORMAL;  // confirmed: full update
		++staticConfirmedOccThisWindow;
	} else {
		increment = STATIC_OCC_PENDING_UPDATE;  // PRIORITY A — pending: weak nudge
		++staticPendingOccThisWindow;
	}

	uint8_t v = staticGrid[gy][gx];
	uint8_t next = v;
	if (v > (255U - increment)) {
		next = 255U;
	} else {
		next = static_cast<uint8_t>(v + increment);
	}
	if (next == v) {
		return false;
	}
	staticGrid[gy][gx] = next;
	// Mark cell as dirty for delta transmission
	if (dirtyGrid[gy][gx] == 0U) {
		dirtyGrid[gy][gx] = 1U;
		++dirtyCellCount;
	}
	return true;
}

// Free decrement with occupied-cell protection. Adjacent beams can cross a
// real endpoint cell, so evidence is decayed rather than erased.
static inline bool StaticGridDecrementFree(uint16_t gx, uint16_t gy, ScanConfidence confidence) {
	uint8_t v = staticGrid[gy][gx];
	uint8_t next = v;
	uint8_t decrement = (confidence == SCAN_LOW_CONFIDENCE) ? STATIC_FREE_DECREMENT_WEAK : STATIC_FREE_DECREMENT_NORMAL;
	if (v >= STATIC_CELL_OCC_THRESHOLD) {
		decrement = 1U;
	}
	if (v <= decrement) {
		next = 0U;
	} else {
		next = static_cast<uint8_t>(v - decrement);
	}
	if (next == v) {
		return false;
	}
	staticGrid[gy][gx] = next;

	if (staticHitConfirmGrid[gy][gx] > 0U) {
		--staticHitConfirmGrid[gy][gx];
	}

	++staticFreeUpdatesThisWindow;

	// Mark cell as dirty for delta transmission
	if (dirtyGrid[gy][gx] == 0U) {
		dirtyGrid[gy][gx] = 1U;
		++dirtyCellCount;
	}
	return true;
}

// Bresenham raytrace on static grid: mark interior as free (decrease), endpoint as occupied (increase)
static void StaticGridMarkRay(float startX, float startY, float endX, float endY, ScanConfidence confidence) {
	// Convert world coords to grid indices (LiDAR origin at cell STATIC_ORIGIN_X, STATIC_ORIGIN_Y)
	const int32_t x0 = static_cast<int32_t>(STATIC_ORIGIN_X + roundf(startX / STATIC_CELL_SIZE_M));
	const int32_t y0 = static_cast<int32_t>(STATIC_ORIGIN_Y + roundf(startY / STATIC_CELL_SIZE_M));
	const int32_t x1 = static_cast<int32_t>(STATIC_ORIGIN_X + roundf(endX / STATIC_CELL_SIZE_M));
	const int32_t y1 = static_cast<int32_t>(STATIC_ORIGIN_Y + roundf(endY / STATIC_CELL_SIZE_M));

	int32_t cx = x0;
	int32_t cy = y0;
	const int32_t dx = abs(x1 - x0);
	const int32_t sx = (x0 < x1) ? 1 : -1;
	const int32_t dy = -abs(y1 - y0);
	const int32_t sy = (y0 < y1) ? 1 : -1;
	int32_t err = dx + dy;

	// Iterate ray
	while (true) {
		// mark as free for interior points (but not if this is the endpoint)
		if (!(cx == x1 && cy == y1)) {
			if (cx >= 0 && cy >= 0 && cx < STATIC_GRID_SIZE && cy < STATIC_GRID_SIZE) {
				if (StaticGridDecrementFree(static_cast<uint16_t>(cx), static_cast<uint16_t>(cy), confidence)) {
					staticGridDirty = true;
					++gridChangedCellsThisWindow;
				}
			}
		} else {
			// endpoint: mark occupied
			if (cx >= 0 && cy >= 0 && cx < STATIC_GRID_SIZE && cy < STATIC_GRID_SIZE) {
				if (StaticGridIncrementOccupied(static_cast<uint16_t>(cx), static_cast<uint16_t>(cy), confidence)) {
					staticGridDirty = true;
					++gridChangedCellsThisWindow;
				}
			}
			break;
		}

		const int32_t e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			cx += sx;
		}
		if (e2 <= dx) {
			err += dx;
			cy += sy;
		}
	}
}

static void DecayOccupancyGrid() {
	for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
		OccupancyTile &tile = activeTiles[i];
		if (!tile.valid) {
			continue;
		}
		bool changed = false;
		for (uint16_t cell = 0U; cell < TILE_CELL_COUNT; ++cell) {
			if (tile.cells[cell] > 0) {
				tile.cells[cell] = static_cast<int8_t>(tile.cells[cell] - 1);
				changed = true;
			} else if (tile.cells[cell] < 0) {
				tile.cells[cell] = static_cast<int8_t>(tile.cells[cell] + 1);
				changed = true;
			}
		}
		if (changed) {
			tile.dirty = true;
			tile.lastUpdatedMs = millis();
		}
	}
}

// ============================================================================
// PRIORITY C — Static grid decay (aging mechanism)
// ============================================================================
// Moves all static grid cells one step toward unknown (127).
// Occupied cells (>127) decrease by 1, free cells (<127) increase by 1.
// This prevents permanently stuck cells from old observations.
static void DecayStaticGrid() {
	for (uint16_t y = 0U; y < STATIC_GRID_SIZE; ++y) {
		for (uint16_t x = 0U; x < STATIC_GRID_SIZE; ++x) {
			const uint8_t v = staticGrid[y][x];
			if (v > 127U) {
				staticGrid[y][x] = static_cast<uint8_t>(v - 1U);
				if (dirtyGrid[y][x] == 0U) {
					dirtyGrid[y][x] = 1U;
					++dirtyCellCount;
				}
				staticGridDirty = true;
			} else if (v < 127U) {
				staticGrid[y][x] = static_cast<uint8_t>(v + 1U);
				if (dirtyGrid[y][x] == 0U) {
					dirtyGrid[y][x] = 1U;
					++dirtyCellCount;
				}
				staticGridDirty = true;
			}
		}
	}
}

// ============================================================================
// PRIORITY B — Static grid speckle removal
// ============================================================================
// Removes weakly occupied cells (value between 127 and STATIC_SPECKLE_OCC_THRESHOLD)
// that have fewer than STATIC_SPECKLE_MIN_NEIGHBOURS occupied neighbours.
// These are reset to unknown (127). Hit confirmation counters are also cleared.
static void StaticGridRemoveSpeckles() {
	if (!STATIC_SPECKLE_ENABLE) {
		return;
	}
	for (uint16_t y = 0U; y < STATIC_GRID_SIZE; ++y) {
		for (uint16_t x = 0U; x < STATIC_GRID_SIZE; ++x) {
			const uint8_t cellValue = staticGrid[y][x];
			// Only consider weakly occupied cells (above unknown but below strong threshold)
			if (cellValue <= 127U || cellValue >= STATIC_SPECKLE_OCC_THRESHOLD) {
				continue;
			}

			// Count occupied neighbours in 3×3 window (excluding self)
			uint8_t occNeighbours = 0U;
			for (int16_t dy = -1; dy <= 1; ++dy) {
				for (int16_t dx = -1; dx <= 1; ++dx) {
					if (dx == 0 && dy == 0) {
						continue;
					}
					const int16_t nx = static_cast<int16_t>(x) + dx;
					const int16_t ny = static_cast<int16_t>(y) + dy;
					if (nx >= 0 && nx < STATIC_GRID_SIZE && ny >= 0 && ny < STATIC_GRID_SIZE) {
						if (staticGrid[ny][nx] > 127U) {
							++occNeighbours;
						}
					}
				}
			}

			// If too few occupied neighbours, classify as speckle noise
			if (occNeighbours < STATIC_SPECKLE_MIN_NEIGHBOURS) {
				staticGrid[y][x] = 127U; // reset to unknown
				staticHitConfirmGrid[y][x] = 0U;
				if (dirtyGrid[y][x] == 0U) {
					dirtyGrid[y][x] = 1U;
					++dirtyCellCount;
				}
				staticGridDirty = true;
				++staticSpecklesRemovedThisWindow;
			}
		}
	}
}

static void ResetOccupancyGrid() {
	lastMapExpandPoseValid = false;
	InitializeActiveTileWindow(robotPose.x, robotPose.y);
	lastMapExpandPoseX = robotPose.x;
	lastMapExpandPoseY = robotPose.y;
	lastMapExpandPoseValid = true;

	// Reset static grid to UNKNOWN (127)
	for (uint16_t y = 0U; y < STATIC_GRID_SIZE; ++y) {
		for (uint16_t x = 0U; x < STATIC_GRID_SIZE; ++x) {
			staticGrid[y][x] = 127U; // unknown
			staticHitConfirmGrid[y][x] = 0U; // PRIORITY A — reset hit confirmation
			dirtyGrid[y][x] = 1U; // mark all cells as dirty (will send full grid on reset)
		}
	}
	dirtyCellCount = STATIC_GRID_SIZE * STATIC_GRID_SIZE;
	staticGridDirty = true;
	RequestDynamicTileFullSync();
}

static uint8_t TileValueFromLogOdds(int8_t value) {
	return GridLogOddsToCategory(value);
}

static void ResetRobotPose() {
	robotPose.x = 0.0f;
	robotPose.y = 0.0f;
	robotPose.headingDeg = 0.0f;
	robotPose.displayHeadingDeg = robotPose.headingDeg;
	filteredMappingYawValid = false;
	robotTrajectoryCount = 0U;
	robotTrajectoryStart = 0U;
	robotTrajectoryX[0] = robotPose.x;
	robotTrajectoryY[0] = robotPose.y;
	robotTrajectoryCount = 1U;
}

static void RecordRobotTrajectoryPoint(float x, float y) {
	const uint8_t writeIndex = static_cast<uint8_t>((robotTrajectoryStart + robotTrajectoryCount) % GRID_MAX_TRAJECTORY_POINTS);
	if (robotTrajectoryCount < GRID_MAX_TRAJECTORY_POINTS) {
		robotTrajectoryX[writeIndex] = x;
		robotTrajectoryY[writeIndex] = y;
		++robotTrajectoryCount;
	} else {
		robotTrajectoryX[robotTrajectoryStart] = x;
		robotTrajectoryY[robotTrajectoryStart] = y;
		robotTrajectoryStart = static_cast<uint8_t>((robotTrajectoryStart + 1U) % GRID_MAX_TRAJECTORY_POINTS);
	}
}

static float SampleLidarAngleDeg(float startDeg, float spanDeg, uint8_t lsn, uint8_t idx) {
	if (lsn <= 1U) {
		return startDeg;
	}

	float angle = startDeg + (spanDeg * static_cast<float>(idx) / static_cast<float>(lsn - 1U));
	if (angle >= 360.0f) {
		angle -= 360.0f;
	}
	return angle;
}

static float ApplyLidarAngleCorrection(float angleDeg) {
	angleDeg += LIDAR_MOUNT_OFFSET_DEG;
	if (LIDAR_ANGLE_INVERT) {
		angleDeg = 360.0f - angleDeg;
	}
	if (angleDeg < 0.0f) angleDeg += 360.0f;
	if (angleDeg >= 360.0f) angleDeg -= 360.0f;
	return angleDeg;
}

static float SampleLidarDistanceMm(const uint8_t *buf, bool hasIntensity, uint8_t idx) {
	if (hasIntensity) {
		const uint16_t base = static_cast<uint16_t>(10U + (3U * idx));
		const uint16_t raw = static_cast<uint16_t>(buf[base + 1U] | (buf[base + 2U] << 8));
		return static_cast<float>(raw) / 4.0f;
	}

	const uint16_t base = static_cast<uint16_t>(10U + (2U * idx));
	const uint16_t raw = static_cast<uint16_t>(buf[base] | (buf[base + 1U] << 8));
	return static_cast<float>(raw) / 4.0f;
}

static uint16_t BuildCorrectedLidarPacket(const uint8_t *inBuf, uint8_t *outBuf, uint8_t lsn) {
	const uint8_t ct = inBuf[2];
	const bool hasIntensity = LIDAR_HAS_INTENSITY;
	const uint8_t bytesPerPoint = hasIntensity ? 3U : 2U;
	const uint16_t packetLength = static_cast<uint16_t>(10U + (static_cast<uint16_t>(bytesPerPoint) * lsn));
	if (packetLength > MAX_PACKET_SIZE) {
		return 0U;
	}

	for (uint16_t i = 0U; i < packetLength; ++i) {
		outBuf[i] = inBuf[i];
	}

	const uint16_t fsa = static_cast<uint16_t>(inBuf[4] | (inBuf[5] << 8));
	const uint16_t lsa = static_cast<uint16_t>(inBuf[6] | (inBuf[7] << 8));
	const float startDeg = static_cast<float>(fsa >> 1) / 64.0f;
	const float endDeg = static_cast<float>(lsa >> 1) / 64.0f;
	float spanDeg = endDeg - startDeg;
	if (spanDeg < 0.0f) spanDeg += 360.0f;

	const float correctedStartDeg = ApplyLidarAngleCorrection(startDeg);
	const float correctedEndDeg = ApplyLidarAngleCorrection(endDeg);

	const uint16_t correctedFsa = static_cast<uint16_t>(roundf(correctedStartDeg * 64.0f)) << 1;
	const uint16_t correctedLsa = static_cast<uint16_t>(roundf(correctedEndDeg * 64.0f)) << 1;
	outBuf[4] = static_cast<uint8_t>(correctedFsa & 0x00FFU);
	outBuf[5] = static_cast<uint8_t>((correctedFsa >> 8) & 0x00FFU);
	outBuf[6] = static_cast<uint8_t>(correctedLsa & 0x00FFU);
	outBuf[7] = static_cast<uint8_t>((correctedLsa >> 8) & 0x00FFU);

	// Filter points in the outgoing packet for UI clarity
	for (uint8_t i = 0U; i < lsn; ++i) {
		float distMm = SampleLidarDistanceMm(outBuf, hasIntensity, i);
		const float rawAngleDeg = SampleLidarAngleDeg(startDeg, spanDeg, lsn, i);
		const float angleDeg = ApplyLidarAngleCorrection(rawAngleDeg);

		bool rejected = false;
		if (distMm <= 0.0f || distMm > (LIDAR_MAX_DISTANCE_M * 1000.0f)) {
			rejected = true;
			++rejectedDistanceThisWindow;
		}

		// Apply Median Filter to outgoing telemetry if enabled
		if (!rejected && FILTER_ENABLE && MEDIAN_FILTER_ENABLE) {
			const uint16_t binIdx = static_cast<uint16_t>(angleDeg / FILTER_ANGLE_BIN_DEG) % FILTER_BIN_COUNT;
			if (binSampleCount[binIdx] >= 3U) {
				uint16_t s0 = binSamples[binIdx][0];
				uint16_t s1 = binSamples[binIdx][1];
				uint16_t s2 = binSamples[binIdx][2];
				if (s0 > s1) { uint16_t t = s0; s0 = s1; s1 = t; }
				if (s1 > s2) { uint16_t t = s1; s1 = s2; s2 = t; }
				if (s0 > s1) { uint16_t t = s0; s0 = s1; s1 = t; }
				
				// If the raw distance deviates more than 10% from the median, use median
				if (fabsf(distMm - static_cast<float>(s1)) > (distMm * 0.1f)) {
					distMm = static_cast<float>(s1);
				}
			}
		}

		if (rejected) {
			++rejectedPointsThisWindow;
			const uint16_t base = 10U + (hasIntensity ? 3U : 2U) * i;
			if (hasIntensity) {
				outBuf[base] = 0U;
				outBuf[base + 1] = 0U;
				outBuf[base + 2] = 0U;
			} else {
				outBuf[base] = 0U;
				outBuf[base + 1] = 0U;
			}
		} else {
			// Update outBuf with potentially filtered distance
			const uint16_t base = 10U + (hasIntensity ? 3U : 2U) * i;
			const uint16_t dOut = static_cast<uint16_t>(distMm * 4.0f);
			if (hasIntensity) {
				// Intensity remains unchanged
				outBuf[base + 1] = static_cast<uint8_t>(dOut & 0xFFU);
				outBuf[base + 2] = static_cast<uint8_t>(dOut >> 8);
			} else {
				outBuf[base] = static_cast<uint8_t>(dOut & 0xFFU);
				outBuf[base + 1] = static_cast<uint8_t>(dOut >> 8);
			}
		}
	}

	// Checksum calculation (YDLidar standard)
	uint16_t checksum = static_cast<uint16_t>(outBuf[0] | (outBuf[1] << 8));
	checksum ^= correctedFsa;
	checksum ^= correctedLsa;
	checksum ^= static_cast<uint16_t>((lsn << 8) | ct);

	if (hasIntensity) {
		for (uint8_t i = 0U; i < lsn; ++i) {
			const uint16_t base = static_cast<uint16_t>(10U + (3U * i));
			checksum ^= outBuf[base];
			checksum ^= static_cast<uint16_t>(outBuf[base + 1U] | (outBuf[base + 2U] << 8));
		}
	} else {
		for (uint8_t i = 0U; i < lsn; ++i) {
			const uint16_t base = static_cast<uint16_t>(10U + (2U * i));
			checksum ^= static_cast<uint16_t>(outBuf[base] | (outBuf[base + 1U] << 8));
		}
	}
	outBuf[8] = static_cast<uint8_t>(checksum & 0x00FFU);
	outBuf[9] = static_cast<uint8_t>((checksum >> 8) & 0x00FFU);
	return packetLength;
}


static void UpdateRobotPose(float x, float y, float headingDeg) {
	if (FORCE_STATIONARY_POSE_TEST) {
		robotPose.x = 0.0f;
		robotPose.y = 0.0f;
		robotPose.headingDeg = 0.0f;
		robotPose.displayHeadingDeg = 0.0f;
		return;
	}

	const bool poseChanged = (fabsf(robotPose.x - x) > 0.001f) || (fabsf(robotPose.y - y) > 0.001f) || (fabsf(robotPose.headingDeg - headingDeg) > 0.001f);
	robotPose.x = x;
	robotPose.y = y;
	robotPose.headingDeg = NormalizeYawDeg(headingDeg);
	robotPose.displayHeadingDeg = robotPose.headingDeg;
	if (poseChanged) {
		RecordRobotTrajectoryPoint(x, y);
	}
}

static uint16_t BuildTilePacket(uint8_t *outBuf, uint16_t maxLen, const OccupancyTile &tile) {
	const uint16_t totalLen = static_cast<uint16_t>(TILE_PACKET_HEADER_SIZE + TILE_CELL_COUNT + 1U);
	if (maxLen < totalLen) {
		return 0U;
	}

	uint16_t offset = 0U;
	outBuf[offset++] = 0xACU;
	outBuf[offset++] = 0x54U;
	AppendU16LE(outBuf, offset, static_cast<uint16_t>(tile.tileX));
	AppendU16LE(outBuf, offset, static_cast<uint16_t>(tile.tileY));
	outBuf[offset++] = static_cast<uint8_t>(TILE_SIZE_CELLS);
	outBuf[offset++] = static_cast<uint8_t>(TILE_SIZE_CELLS);
	AppendFloatLE(outBuf, offset, TILE_CELL_SIZE_M);

	for (uint16_t i = 0U; i < TILE_CELL_COUNT; ++i) {
		outBuf[offset++] = static_cast<uint8_t>(tile.cells[i]);
	}

	outBuf[offset] = CalcChecksum(outBuf, offset);
	offset++;
	return offset;
}

static uint16_t BuildRobotPacket(uint8_t *outBuf, uint16_t maxLen) {
	const uint16_t payloadLen = static_cast<uint16_t>(20U + (8U * robotTrajectoryCount));
	if (maxLen < static_cast<uint16_t>(payloadLen + 1U)) {
		return 0U;
	}

	uint16_t offset = 0U;
	outBuf[offset++] = 0xACU;
	outBuf[offset++] = 0x52U;
	AppendFloatLE(outBuf, offset, robotPose.x);
	AppendFloatLE(outBuf, offset, robotPose.y);
	AppendFloatLE(outBuf, offset, GetRobotMapHeadingDeg());
	AppendFloatLE(outBuf, offset, GetRobotOutputHeadingDeg());
	AppendU16LE(outBuf, offset, robotTrajectoryCount);

	for (uint8_t i = 0U; i < robotTrajectoryCount; ++i) {
		const uint8_t index = static_cast<uint8_t>((robotTrajectoryStart + i) % GRID_MAX_TRAJECTORY_POINTS);
		AppendFloatLE(outBuf, offset, robotTrajectoryX[index]);
		AppendFloatLE(outBuf, offset, robotTrajectoryY[index]);
	}

	outBuf[offset] = CalcChecksum(outBuf, offset);
	offset++;
	return offset;
}

static void QueueScanOverlayPoint(float globalX, float globalY) {
	if (!isfinite(globalX) || !isfinite(globalY)) {
		return;
	}

	scanOverlayX[scanOverlayWriteIndex] = globalX;
	scanOverlayY[scanOverlayWriteIndex] = globalY;
	scanOverlayWriteIndex = static_cast<uint8_t>((scanOverlayWriteIndex + 1U) % SCAN_OVERLAY_MAX_POINTS);
	if (scanOverlayCount < SCAN_OVERLAY_MAX_POINTS) {
		++scanOverlayCount;
	} else {
		scanOverlayWrapped = true;
		++scan53DroppedThisWindow;
	}
	scanOverlayPoseX = robotPose.x;
	scanOverlayPoseY = robotPose.y;
	scanOverlayPoseYawDeg = GetRobotMapHeadingDeg();
	++scan53QueuedThisWindow;
}

static bool SendScanOverlayPacket(void) {
	if (scanOverlayCount == 0U) {
		return false;
	}

	const uint8_t count = scanOverlayCount;
	uint16_t offset = 0U;
	scanOverlayPacketBuf[offset++] = 0xACU;
	scanOverlayPacketBuf[offset++] = SCAN_OVERLAY_MARKER_B;
	const uint16_t lengthOffset = offset;
	AppendU16LE(scanOverlayPacketBuf, offset, 0U);
	AppendU32LE(scanOverlayPacketBuf, offset, scanOverlaySeq++);
	AppendU32LE(scanOverlayPacketBuf, offset, millis());
	AppendU16LE(scanOverlayPacketBuf, offset, count);
	scanOverlayPacketBuf[offset++] = SCAN_OVERLAY_FRAME_GLOBAL;
	AppendFloatLE(scanOverlayPacketBuf, offset, scanOverlayPoseX);
	AppendFloatLE(scanOverlayPacketBuf, offset, scanOverlayPoseY);
	AppendFloatLE(scanOverlayPacketBuf, offset, scanOverlayPoseYawDeg);

	const uint8_t start = scanOverlayWrapped
		? scanOverlayWriteIndex
		: static_cast<uint8_t>((scanOverlayWriteIndex + SCAN_OVERLAY_MAX_POINTS - count) % SCAN_OVERLAY_MAX_POINTS);
	for (uint8_t i = 0U; i < count; ++i) {
		const uint8_t index = static_cast<uint8_t>((start + i) % SCAN_OVERLAY_MAX_POINTS);
		AppendFloatLE(scanOverlayPacketBuf, offset, scanOverlayX[index]);
		AppendFloatLE(scanOverlayPacketBuf, offset, scanOverlayY[index]);
	}

	const uint16_t totalLength = static_cast<uint16_t>(offset + 1U);
	scanOverlayPacketBuf[lengthOffset] = static_cast<uint8_t>(totalLength & 0x00FFU);
	scanOverlayPacketBuf[lengthOffset + 1U] = static_cast<uint8_t>((totalLength >> 8) & 0x00FFU);
	scanOverlayPacketBuf[offset] = CalcChecksum(scanOverlayPacketBuf, offset);
	++offset;

	const bool sent = SerialWriteCounted(scanOverlayPacketBuf, offset);
	if (sent) {
		scan53BytesThisWindow += offset;
		scanOverlayCount = 0U;
		scanOverlayWriteIndex = 0U;
		scanOverlayWrapped = false;
	}
	return sent;
}

static bool SendDirtyTilePacket() {
	for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
		OccupancyTile &tile = activeTiles[i];
		if (!tile.valid || !tile.dirty) {
			continue;
		}
		if (!tile.hasData) {
			tile.dirty = false;
			continue;
		}

		const uint16_t length = BuildTilePacket(gridPacketBuf, TILE_PACKET_MAX_SIZE, tile);
		if (length == 0U) {
			return false;
		}

		if (SerialWriteCounted(gridPacketBuf, length)) {
			tile.dirty = false;
			gridBytesThisWindow += length;
			return true;
		}
		return false;
	}
	return false;
}

static void MarkAllValidTilesDirty(void) {
	for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
		if (activeTiles[i].valid && activeTiles[i].hasData) {
			activeTiles[i].dirty = true;
		}
	}
}

static bool HasDirtyTiles(void) {
	for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
		if (activeTiles[i].valid && activeTiles[i].hasData && activeTiles[i].dirty) {
			return true;
		}
	}
	return false;
}

// Build and send compact static grid packet (used when grid streaming is enabled)
static uint32_t BuildStaticGridPacket(uint8_t *outBuf, uint32_t maxLen) {
	const uint32_t headerSize = 2 + 2 + 2 + 4 + 4 + 4; // marker + w + h + cell + originX + originY
	const uint32_t payloadSize = STATIC_GRID_CELL_COUNT;
	const uint32_t total = headerSize + payloadSize + 1U; // +1 checksum
	if (maxLen < total) return 0U;

	// Use uint16_t offset for compatibility with AppendU16LE/AppendFloatLE helpers
	uint16_t off = 0U;
	outBuf[off++] = STATIC_GRID_MARKER_A;
	outBuf[off++] = STATIC_GRID_MARKER_B;
	AppendU16LE(outBuf, off, static_cast<uint16_t>(STATIC_GRID_SIZE));
	AppendU16LE(outBuf, off, static_cast<uint16_t>(STATIC_GRID_SIZE));
	AppendFloatLE(outBuf, off, STATIC_CELL_SIZE_M);
	const float originXM = -static_cast<float>(STATIC_ORIGIN_X) * STATIC_CELL_SIZE_M;
	const float originYM = -static_cast<float>(STATIC_ORIGIN_Y) * STATIC_CELL_SIZE_M;
	AppendFloatLE(outBuf, off, originXM);
	AppendFloatLE(outBuf, off, originYM);

	for (uint16_t y = 0U; y < STATIC_GRID_SIZE; ++y) {
		for (uint16_t x = 0U; x < STATIC_GRID_SIZE; ++x) {
			outBuf[off++] = staticGrid[y][x];
		}
	}

	outBuf[off] = CalcChecksum(outBuf, off);
	off++;
	return static_cast<uint32_t>(off);
}

static uint32_t BuildDynamicGridPacket(uint8_t *outBuf, uint32_t maxLen) {
	const uint32_t headerSize = 2 + 2 + 2 + 4 + 4 + 4;
	const uint32_t payloadSize = GRID_W * GRID_H;
	const uint32_t total = headerSize + payloadSize + 1U;
	if (maxLen < total) {
		return 0U;
	}

	uint16_t off = 0U;
	outBuf[off++] = STATIC_GRID_MARKER_A;
	outBuf[off++] = 0x5EU;
	AppendU16LE(outBuf, off, GRID_W);
	AppendU16LE(outBuf, off, GRID_H);
	AppendFloatLE(outBuf, off, MAP_RES_M);
	const float originXM = -static_cast<float>(GRID_W) * MAP_RES_M * 0.5f;
	const float originYM = -static_cast<float>(GRID_H) * MAP_RES_M * 0.5f;
	AppendFloatLE(outBuf, off, originXM);
	AppendFloatLE(outBuf, off, originYM);

	for (uint16_t y = 0U; y < GRID_H; ++y) {
		for (uint16_t x = 0U; x < GRID_W; ++x) {
			outBuf[off++] = DynamicGridPacketValue(occ_grid[y][x]);
		}
	}

	outBuf[off] = CalcChecksum(outBuf, off);
	off++;
	return static_cast<uint32_t>(off);
}

// Build delta-grid packet with changed cells (0xAC 0x5F format)
// Returns packet length, or 0 if no dirty cells or error
static uint32_t BuildGridDeltaPacket(uint8_t *outBuf, uint32_t maxLen) {
	// Reserve space for header: marker(2) + sequence(4) + cellCount(2) + checksum(1) = 9 bytes
	const uint32_t headerSize = 2 + 4 + 2;
	const uint32_t maxCellsPerPacket = 60U; // limit cells per packet to keep packet size reasonable
	
	if (maxLen < (headerSize + 1U)) {
		return 0U;
	}

	// Collect up to maxCellsPerPacket dirty cells
	uint16_t cellCount = 0U;
	uint32_t payloadOffset = headerSize;
	
	for (uint16_t y = 0U; y < STATIC_GRID_SIZE && cellCount < maxCellsPerPacket; ++y) {
		for (uint16_t x = 0U; x < STATIC_GRID_SIZE && cellCount < maxCellsPerPacket; ++x) {
			if (dirtyGrid[y][x] != 0U) {
				// Check if we have space for this cell (3 bytes: x, y, value)
				if (payloadOffset + 3U >= maxLen) {
					break; // out of space
				}
				outBuf[payloadOffset++] = static_cast<uint8_t>(x);
				outBuf[payloadOffset++] = static_cast<uint8_t>(y);
				outBuf[payloadOffset++] = staticGrid[y][x];
				++cellCount;
			}
		}
	}

	// If no dirty cells, return 0
	if (cellCount == 0U) {
		return 0U;
	}

	// Build header
	uint16_t off = 0U;
	outBuf[off++] = STATIC_GRID_MARKER_A; // 0xAC
	outBuf[off++] = STATIC_GRID_DELTA_MARKER_B; // 0x5F
	AppendU32LE(outBuf, off, gridDeltaSequence);
	AppendU16LE(outBuf, off, cellCount);
	
	outBuf[payloadOffset] = CalcChecksum(outBuf, payloadOffset);
	
	return payloadOffset + 1U;
}

// Send delta-grid packet with changed cells
// Returns true if packet was queued/sent successfully
static bool SendGridDeltaPacket() {
	const uint32_t len = BuildGridDeltaPacket(staticGridPacketBuf, STATIC_GRID_PACKET_MAX);
	if (len == 0U) {
		return false; // no dirty cells
	}

	++gridDeltaPacketsBuiltThisWindow;
	const bool sent = SerialWriteCounted(staticGridPacketBuf, len);
	if (sent) {
		// Clear dirty flags for cells that were just sent
		uint16_t sentCellCount = 0U;
		for (uint16_t y = 0U; y < STATIC_GRID_SIZE; ++y) {
			for (uint16_t x = 0U; x < STATIC_GRID_SIZE; ++x) {
				if (dirtyGrid[y][x] != 0U) {
					dirtyGrid[y][x] = 0U;
					--dirtyCellCount;
					++sentCellCount;
					if (sentCellCount >= 60U) {
						break;
					}
				}
			}
			if (sentCellCount >= 60U) {
				break;
			}
		}
		++gridDeltaPacketsSentThisWindow;
		gridDeltaCellsSentThisWindow += sentCellCount;
		++gridDeltaSequence;
		gridBytesThisWindow += len;
		lastGridTxMs = millis();
	}
	return sent;
}

static bool SendStaticGridPacket() {
	const uint32_t len = BuildStaticGridPacket(staticGridPacketBuf, STATIC_GRID_PACKET_MAX);
	if (len == 0U) return false;
	EmitGridTelemetry(STATIC_GRID_SIZE, STATIC_GRID_SIZE, STATIC_CELL_SIZE_M);
	const bool sent = SerialWriteCounted(staticGridPacketBuf, len);
	if (!sent) {
		return false;
	}
	gridBytesThisWindow += len;
	lastGridTxMs = millis();
	lastStaticGridForcedTxMs = lastGridTxMs;
	staticGridDirty = false;
	return sent;
}

static bool SendDynamicGridPacket() {
	const uint32_t len = BuildDynamicGridPacket(staticGridPacketBuf, STATIC_GRID_PACKET_MAX);
	if (len == 0U) {
		return false;
	}
	EmitGridTelemetry(GRID_W, GRID_H, MAP_RES_M);
	const bool sent = SerialWriteCounted(staticGridPacketBuf, len);
	if (!sent) {
		return false;
	}
	gridBytesThisWindow += len;
	lastGridTxMs = millis();
	return sent;
}

static void RequestDynamicTileFullSync() {
	fullGridSyncPending = true;
	fullTileSyncDirtyMarked = false;
}

static bool SendGridPacket() {
	const uint32_t sendStartMs = millis();
	++gridPacketsAttemptedThisWindow;
	bool sent = false;

	if (mappingMode == STATIC_MAPPING_MODE) {
		if (SendStaticGridPacket()) {
			// Clear all static dirty flags and set count to 0 immediately
			for (uint16_t y = 0U; y < STATIC_GRID_SIZE; ++y) {
				for (uint16_t x = 0U; x < STATIC_GRID_SIZE; ++x) {
					dirtyGrid[y][x] = 0U;
				}
			}
			dirtyCellCount = 0U;
			++gridPacketsSentThisWindow;
			sent = true;
		}
	} else {
		if (!fullTileSyncDirtyMarked) {
			MarkAllValidTilesDirty();
			fullTileSyncDirtyMarked = true;
		}
		PublishTileMapInfo();
		if (!HasDirtyTiles()) {
			fullTileSyncDirtyMarked = false; // reset for future sync requests
			sent = true;
		} else {
			if (SendDirtyTilePacket()) {
				++gridPacketsSentThisWindow;
				if (!HasDirtyTiles()) {
					fullTileSyncDirtyMarked = false; // reset for future sync requests
					sent = true;
				}
			}
		}
	}

	lastGridTxMs = millis();
	gridSendTimeAccumMsThisWindow += (millis() - sendStartMs);
	++gridSendSamplesThisWindow;
	return sent;
}

static void SendRobotPacket() {
	const uint32_t sendStartMs = millis();
	const uint16_t robotLength = BuildRobotPacket(robotPacketBuf, ROBOT_PACKET_MAX_SIZE);
	if (robotLength > 0U) {
		if (SerialWriteCounted(robotPacketBuf, robotLength)) {
			poseBytesThisWindow += robotLength;
		}
	}
	lastGridTxMs = millis();
	gridSendTimeAccumMsThisWindow += (millis() - sendStartMs);
	++gridSendSamplesThisWindow;
}

static void UpdateOccupancyGridFromLidarPacket(const uint8_t *packetBuf, bool hasIntensity, uint8_t lsn) {
	const uint32_t updateStartMs = millis();

	const uint16_t fsa = static_cast<uint16_t>(packetBuf[4] | (packetBuf[5] << 8));
	const uint16_t lsa = static_cast<uint16_t>(packetBuf[6] | (packetBuf[7] << 8));
	const float startDeg = static_cast<float>(fsa >> 1) / 64.0f;
	const float endDeg = static_cast<float>(lsa >> 1) / 64.0f;
	float spanDeg = endDeg - startDeg;
	if (spanDeg < 0.0f) {
		spanDeg += 360.0f;
	}

	const uint8_t ct = packetBuf[2];
	const bool isZeroPacket = (ct & 0x01) != 0;
	if (isZeroPacket) {
		return; // Skip frequency sync packets in mapping
	}

	(void)UpdateImuState();

	const uint16_t pointCount = static_cast<uint16_t>(static_cast<uint16_t>(lsn) > MAX_DYNAMIC_POINTS_PER_SCAN ? MAX_DYNAMIC_POINTS_PER_SCAN : lsn);
	LidarPoint dynamicPoints[MAX_DYNAMIC_POINTS_PER_SCAN];
	for (uint16_t i = 0U; i < pointCount; ++i) {
		dynamicPoints[i].angle_rad = 0.0f;
		dynamicPoints[i].distance_m = 0.0f;
		dynamicPoints[i].valid = 0U;
	}
	uint16_t dynamicPointIndex = 0U;

	for (uint8_t i = 0U; i < lsn; ++i) {

		// Read raw sample
		const float rawAngleDeg = SampleLidarAngleDeg(startDeg, spanDeg, lsn, i);
		float angleDeg = ApplyLidarAngleCorrection(rawAngleDeg);
		float distanceMm = SampleLidarDistanceMm(packetBuf, hasIntensity, i);
		bool distanceValidForMapping = isfinite(distanceMm) && (distanceMm > 0.0f);

		// Raw passthrough mode: do not reject points by distance/angle/quality/filter.
		// Only sanitize non-finite values so downstream math remains stable.
		if (!isfinite(angleDeg)) {
			angleDeg = 0.0f;
		}
		while (angleDeg < 0.0f) {
			angleDeg += 360.0f;
		}
		while (angleDeg >= 360.0f) {
			angleDeg -= 360.0f;
		}

		const uint32_t angleNowMs = millis();
		if ((angleNowMs - lastAngleDebugMs) >= 1000U) {
			lastAngleDebugMs = angleNowMs;
			char line[128];
			size_t offset = 0U;
			AppendText(line, sizeof(line), offset, "FRAME_DEBUG,");
			AppendUnsigned(line, sizeof(line), offset, frameDebugSeq++);
			AppendChar(line, sizeof(line), offset, ',');
			AppendFixed(line, sizeof(line), offset, rawAngleDeg, 1U);
			AppendChar(line, sizeof(line), offset, ',');
			AppendFixed(line, sizeof(line), offset, LIDAR_MOUNT_OFFSET_DEG, 1U);
			AppendChar(line, sizeof(line), offset, ',');
			AppendFixed(line, sizeof(line), offset, angleDeg, 1U);
			AppendChar(line, sizeof(line), offset, ',');
			AppendFixed(line, sizeof(line), offset, imuState.yaw_deg, 1U);
			AppendChar(line, sizeof(line), offset, ',');
			AppendFixed(line, sizeof(line), offset, IMU_YAW_OFFSET_DEG, 1U);
			AppendChar(line, sizeof(line), offset, ',');
			AppendFixed(line, sizeof(line), offset, NormalizeYawDeg(robotPose.headingDeg), 1U);
			AppendChar(line, sizeof(line), offset, ',');
			AppendFixed(line, sizeof(line), offset, NormalizeYawDeg(angleDeg + (MAP_YAW_SIGN * robotPose.headingDeg)), 1U);
			line[offset] = '\0';
			PublishTelemetryLine(line);
		}

		if (!isfinite(distanceMm) || distanceMm < 0.0f) {
			distanceMm = 0.0f;
		}

		uint16_t filteredMm = 0U;
		const float currentDistM = distanceMm / 1000.0f;

		// Distance range filtering: preserve zero/no-return rejection, allow positive sub-0.20 m returns.
		if (currentDistM <= 0.0f || currentDistM > LIDAR_MAX_DISTANCE_M) {
			distanceValidForMapping = false;
		}

		// Median filter logic
		if (FILTER_ENABLE && MEDIAN_FILTER_ENABLE && distanceValidForMapping) {
			const uint16_t binIdx = static_cast<uint16_t>(angleDeg / FILTER_ANGLE_BIN_DEG) % FILTER_BIN_COUNT;
			const uint8_t pos = binSamplePos[binIdx];
			binSamples[binIdx][pos] = static_cast<uint16_t>(distanceMm);
			binSamplePos[binIdx] = (pos + 1U) % 3U;
			
			if (binSampleCount[binIdx] < 3U) {
				binSampleCount[binIdx]++;
				filteredMm = static_cast<uint16_t>(distanceMm);
			} else {
				uint16_t s0 = binSamples[binIdx][0];
				uint16_t s1 = binSamples[binIdx][1];
				uint16_t s2 = binSamples[binIdx][2];
				// Simple 3-point sort for median
				if (s0 > s1) { uint16_t t = s0; s0 = s1; s1 = t; }
				if (s1 > s2) { uint16_t t = s1; s1 = s2; s2 = t; }
				if (s0 > s1) { uint16_t t = s0; s0 = s1; s1 = t; }
				filteredMm = s1;
			}
		} else {
			filteredMm = static_cast<uint16_t>(distanceMm);
		}

		// Accepted point
		validPointsThisWindow++;

		const float distanceMeters = static_cast<float>(filteredMm) / 1000.0f;
		const float angleRad = angleDeg * (PI / 180.0f);

		if (!distanceValidForMapping) {
			continue; // skip non-physical or filtered map updates
		}
		if (FILTER_ENABLE) {
			const uint16_t binIdx = static_cast<uint16_t>(angleDeg / FILTER_ANGLE_BIN_DEG) % FILTER_BIN_COUNT;
			const uint16_t lastAccepted = binLastAccepted[binIdx];
			if (lastAccepted > 0U) {
				const float lastDistanceM = static_cast<float>(lastAccepted) / 1000.0f;
				const float jumpM = fabsf(distanceMeters - lastDistanceM);
				const bool nearJump = (distanceMeters <= JUMP_FILTER_MAX_RANGE_M) || (lastDistanceM <= JUMP_FILTER_MAX_RANGE_M);
				if (nearJump && jumpM > MAX_DISTANCE_JUMP_M) {
					++staticJumpRejectedThisWindow;
					continue; // skip this endpoint for mapping
				}
				if (!nearJump && jumpM > MAX_DISTANCE_JUMP_M) {
					++mappingFarJumpBypassedThisWindow;
				}
			}
			binLastAccepted[binIdx] = filteredMm;
		}

		if (dynamicPointIndex < pointCount) {
			dynamicPoints[dynamicPointIndex].angle_rad = angleRad;
			dynamicPoints[dynamicPointIndex].distance_m = distanceMeters;
			dynamicPoints[dynamicPointIndex].valid = 1U;
			++dynamicPointIndex;
			if (distanceMeters >= JUMP_FILTER_MAX_RANGE_M) {
				++mappingFarAcceptedThisWindow;
			}
		}
	}

	const float absRoll = fabsf(imuState.roll_deg);
	const float absPitch = fabsf(imuState.pitch_deg);
	if (absRoll > tiltRejectDeg || absPitch > tiltRejectDeg) {
		lastScanConfidence = SCAN_REJECTED_TILT;
		++rejectedScanCount;
		EmitScanRejectedTiltTelemetry(imuState.roll_deg, imuState.pitch_deg);
		return;
	}

	lastScanConfidence = (absRoll > tiltWarnDeg || absPitch > tiltWarnDeg) ? SCAN_LOW_CONFIDENCE : SCAN_ACCEPTED;
	if (lastScanConfidence == SCAN_LOW_CONFIDENCE) {
		++lowConfidenceScanCount;
	} else {
		++acceptedScanCount;
	}

	if (mappingMode == STATIC_MAPPING_MODE) {
		InsertStaticScan(dynamicPoints, dynamicPointIndex, lastScanConfidence);
	} else {
		InsertDynamicScanIntoTiles(dynamicPoints, dynamicPointIndex, lastScanConfidence);
	}
	gridUpdateTimeAccumMsThisWindow += (millis() - updateStartMs);
	++gridUpdateSamplesThisWindow;
}

static void SendLidarCommand(uint8_t cmd) {
	const uint8_t bytes[2] = {0xA5U, cmd};
	LidarSerial.write(bytes, sizeof(bytes));
	LidarSerial.flush();
	Serial.print("lidar cmd sent: A5 ");
	if (cmd < 0x10U) {
		Serial.print('0');
	}
	Serial.println(cmd, HEX);
}

static void ApplyMotorPwm(uint8_t pwm) {
	pinMode(MOTOR_PWM_PIN, OUTPUT);
	analogWriteFrequency(MOTOR_PWM_FREQ_HZ);
	currentMotorPwm = pwm;
	analogWrite(MOTOR_PWM_PIN, currentMotorPwm);
	motorUsingPwm = true;
	Serial.print("motor pwm set: ");
	Serial.print(currentMotorPwm);
	Serial.print(" / 255 (");
	Serial.print((static_cast<uint32_t>(currentMotorPwm) * 100U) / 255U);
	Serial.println("%)");
}

static void ForceMotorLevel(bool low) {
	// Reconfigure pin as GPIO so this is a true DC level test, not PWM output.
	pinMode(MOTOR_PWM_PIN, OUTPUT);
	digitalWrite(MOTOR_PWM_PIN, low ? LOW : HIGH);
	motorUsingPwm = false;
	Serial.print("motor pin forced ");
	Serial.println(low ? "LOW" : "HIGH");
}

static void PrintHelp() {
	LogLine("commands:");
	LogLine("  p0..p255  set motor pwm");
	LogLine("  p?        show motor pwm");
	LogLine("  lo        force motor pin LOW");
	LogLine("  hi        force motor pin HIGH");
	LogLine("  g         toggle grid/robot binary stream");
	LogLine("  g1        enable grid stream (send immediately)");
	LogLine("  g0        disable grid stream");
	LogLine("  g?        show grid status and occupancy counts");
	LogLine("  gc        clear/reset occupancy grid");
	LogLine("  gs        show grid system configuration");
	LogLine("  MODE_STATIC");
	LogLine("  MODE_DYNAMIC");
	LogLine("  MANUAL_POSE_MODE");
	LogLine("  IMU_YAW_MODE");
	LogLine("  POSE_SET,x,y,yaw_deg");
	LogLine("  POSE_MOVE,forward_m,strafe_m,yaw_delta_deg");
	LogLine("  POSE_RESET");
	LogLine("  MAP_CLEAR");
	LogLine("  SET_TILT_LIMITS,warn_deg,reject_deg");
	LogLine("  REQUEST_GRID");
	LogLine("  SAVE_MAP");
	LogLine("  SD_STATUS");
	LogLine("  SD_TEST_WRITE");
	LogLine("  SD_LIST");
	LogLine("  v         toggle raw scan text log");
	LogLine("  o         show robot pose");
	LogLine("  s         send start scan (A5 60)");
	LogLine("  x         send stop scan (A5 65)");
	LogLine("  h         show help");
}

static bool ParseTripleFloats(const char *payload, float &a, float &b, float &c) {
	char *cursor = const_cast<char *>(payload);
	char *endPtr = nullptr;
	a = strtof(cursor, &endPtr);
	if (endPtr == cursor || *endPtr != ',') {
		return false;
	}
	cursor = endPtr + 1;
	b = strtof(cursor, &endPtr);
	if (endPtr == cursor || *endPtr != ',') {
		return false;
	}
	cursor = endPtr + 1;
	c = strtof(cursor, &endPtr);
	return endPtr != cursor && *endPtr == '\0';
}

static bool ParsePairFloats(const char *payload, float &a, float &b) {
	char *cursor = const_cast<char *>(payload);
	char *endPtr = nullptr;
	a = strtof(cursor, &endPtr);
	if (endPtr == cursor || *endPtr != ',') {
		return false;
	}
	cursor = endPtr + 1;
	b = strtof(cursor, &endPtr);
	return endPtr != cursor && *endPtr == '\0';
}

static void ApplyPoseSet(float x, float y, float yawDeg) {
	robotPose.x = x;
	robotPose.y = y;
	if (yawMode != IMU_YAW_MODE) {
		robotPose.headingDeg = NormalizeYawDeg(yawDeg);
		robotPose.displayHeadingDeg = robotPose.headingDeg;
	}
	filteredMappingYawValid = false;
	SyncYawSource();
	EmitPoseTelemetry();
}

static void ApplyPoseMove(float forwardM, float strafeM, float yawDeltaDeg) {
	const float yawRad = robotPose.headingDeg * (PI / 180.0f);
	robotPose.x += (forwardM * cosf(yawRad)) + (strafeM * sinf(yawRad));
	robotPose.y += (forwardM * sinf(yawRad)) - (strafeM * cosf(yawRad));
	if (yawMode != IMU_YAW_MODE) {
		robotPose.headingDeg = NormalizeYawDeg(robotPose.headingDeg + yawDeltaDeg);
		robotPose.displayHeadingDeg = robotPose.headingDeg;
	}
	SyncYawSource();
	EmitPoseTelemetry();
}

static void SetMappingMode(MappingMode mode) {
	mappingMode = mode;
	if (mode == STATIC_MAPPING_MODE) {
		yawMode = STATIC_YAW_MODE;
		// Reset static grid dirty flags to trigger a clean full sync
		for (uint16_t y = 0U; y < STATIC_GRID_SIZE; ++y) {
			for (uint16_t x = 0U; x < STATIC_GRID_SIZE; ++x) {
				dirtyGrid[y][x] = 1U;
			}
		}
		dirtyCellCount = STATIC_GRID_SIZE * STATIC_GRID_SIZE;
		fullGridSyncPending = true;
	} else if (mode == DYNAMIC_MAPPING_MODE || mode == MANUAL_POSE_MODE) {
		if (mode == DYNAMIC_MAPPING_MODE) {
			yawMode = IMU_YAW_MODE;
		} else if (yawMode == STATIC_YAW_MODE) {
			yawMode = MANUAL_YAW_MODE;
		}
		lastMapExpandPoseValid = false;
		InitializeActiveTileWindow(robotPose.x, robotPose.y);
		lastMapExpandPoseX = robotPose.x;
		lastMapExpandPoseY = robotPose.y;
		lastMapExpandPoseValid = true;
		PublishTileMapInfo();
		RequestDynamicTileFullSync();
	}
	SyncYawSource();
	EmitModeTelemetry();
	EmitPoseTelemetry();
}

static void SetYawMode(YawMode mode) {
	yawMode = mode;
	SyncYawSource();
	EmitModeTelemetry();
	EmitPoseTelemetry();
}

static void ProcessConsoleCommand(const char *cmd);

static void HandleSaveMapCommand(CommandSource source) {
	char rxLine[64];
	snprintf(rxLine, sizeof(rxLine), "CMD_RX,%s,SAVE_MAP", CommandSourceName(source));
	DebugUsbOnly(rxLine);

	uint8_t snapshot[STATIC_GRID_CELL_COUNT];
	uint16_t gridW = 0U;
	uint16_t gridH = 0U;
	float cellSizeM = 0.0f;
	float originXM = 0.0f;
	float originYM = 0.0f;
	float poseXM = 0.0f;
	float poseYM = 0.0f;
	float yawDeg = 0.0f;
	const char *mappingModeName = nullptr;

	if (!BuildMapSaveSnapshot(snapshot, gridW, gridH, cellSizeM, originXM, originYM, poseXM, poseYM, yawDeg, mappingModeName)) {
		DebugUsbOnly("ERR,SAVE_MAP,NO_MAP_DATA");
		return;
	}

	mapStorageRequestSave(
		snapshot,
		gridW,
		gridH,
		cellSizeM,
		originXM,
		originYM,
		poseXM,
		poseYM,
		yawDeg,
		mappingModeName,
		PublishTelemetryLine);
}

static void HandleSdStatusCommand(CommandSource source) {
	char rxLine[64];
	snprintf(rxLine, sizeof(rxLine), "CMD_RX,%s,SD_STATUS", CommandSourceName(source));
	DebugUsbOnly(rxLine);

	if (mapStorageIsReady()) {
		PublishTelemetryLine("SD_STATUS,READY,SD card ready");
	} else {
		PublishTelemetryLine("SD_STATUS,FAILED,SD_NOT_DETECTED");
	}
}

static void HandleSdTestWriteCommand(CommandSource source) {
	char rxLine[64];
	snprintf(rxLine, sizeof(rxLine), "CMD_RX,%s,SD_TEST_WRITE", CommandSourceName(source));
	DebugUsbOnly(rxLine);
	mapStorageTestWrite(PublishTelemetryLine);
}

static void HandleSdListCommand(CommandSource source) {
	char rxLine[64];
	snprintf(rxLine, sizeof(rxLine), "CMD_RX,%s,SD_LIST", CommandSourceName(source));
	DebugUsbOnly(rxLine);
	mapStorageListRoot(PublishTelemetryLine);
}

static void ProcessReceivedCommand(CommandSource source, const char *cmd) {
	if (cmd == nullptr || cmd[0] == '\0') {
		return;
	}

	if (strcmp(cmd, "SAVE_MAP") == 0) {
		HandleSaveMapCommand(source);
		return;
	}

	if (strcmp(cmd, "SD_STATUS") == 0) {
		HandleSdStatusCommand(source);
		return;
	}

	if (strcmp(cmd, "SD_TEST_WRITE") == 0) {
		HandleSdTestWriteCommand(source);
		return;
	}

	if (strcmp(cmd, "SD_LIST") == 0) {
		HandleSdListCommand(source);
		return;
	}

	ProcessConsoleCommand(cmd);
}

static void ProcessConsoleCommand(const char *cmd) {
	if (cmd == nullptr || cmd[0] == '\0') {
		return;
	}

	if (strcmp(cmd, "MODE_STATIC") == 0 || strcmp(cmd, "STATIC_MAPPING_MODE") == 0) {
		SetMappingMode(STATIC_MAPPING_MODE);
		LogLine("mapping mode: STATIC");
		return;
	}

	if (strcmp(cmd, "MODE_DYNAMIC") == 0 || strcmp(cmd, "DYNAMIC_MAPPING_MODE") == 0) {
		SetMappingMode(DYNAMIC_MAPPING_MODE);
		LogLine("mapping mode: DYNAMIC");
		return;
	}

	if (strcmp(cmd, "MANUAL_POSE_MODE") == 0) {
		SetMappingMode(MANUAL_POSE_MODE);
		SetYawMode(MANUAL_YAW_MODE);
		LogLine("mapping mode: MANUAL_POSE");
		return;
	}

	if (strcmp(cmd, "YAW_MODE_MANUAL") == 0) {
		SetYawMode(MANUAL_YAW_MODE);
		LogLine("yaw mode: MANUAL");
		return;
	}

	if (strcmp(cmd, "YAW_MODE_IMU") == 0) {
		SetYawMode(IMU_YAW_MODE);
		LogLine("yaw mode: IMU");
		return;
	}

	if (strcmp(cmd, "IMU_YAW_MODE") == 0) {
		SetMappingMode(DYNAMIC_MAPPING_MODE);
		SetYawMode(IMU_YAW_MODE);
		LogLine("yaw mode: IMU");
		return;
	}

	if (strcmp(cmd, "IMU_RECALIBRATE") == 0 || strcmp(cmd, "IMU_RECAL") == 0) {
		Serial.println("CMD_RX,IMU_RECALIBRATE");
		LogLine("Starting IMU recalibration (keep sensor stationary)");
		if (imu_recalibrate()) {
			LogLine("IMU recalibration: SUCCESS");
		} else {
			LogLine("IMU recalibration: FAILED");
		}
		return;
	}

	if (strncmp(cmd, "POSE_SET,", 9U) == 0) {
		float x = 0.0f;
		float y = 0.0f;
		float yawDeg = 0.0f;
		if (ParseTripleFloats(cmd + 9U, x, y, yawDeg)) {
			ApplyPoseSet(x, y, yawDeg);
			LogLine("pose set");
		} else {
			LogLine("invalid POSE_SET");
		}
		return;
	}

	if (strncmp(cmd, "POSE_MOVE,", 10U) == 0) {
		float forwardM = 0.0f;
		float strafeM = 0.0f;
		float yawDeltaDeg = 0.0f;
		if (ParseTripleFloats(cmd + 10U, forwardM, strafeM, yawDeltaDeg)) {
			ApplyPoseMove(forwardM, strafeM, yawDeltaDeg);
			LogLine("pose moved");
		} else {
			LogLine("invalid POSE_MOVE");
		}
		return;
	}

	if (strcmp(cmd, "POSE_RESET") == 0) {
		ResetRobotPose();
		SyncYawSource();
		EmitPoseTelemetry();
		LogLine("pose reset");
		return;
	}

	if (strcmp(cmd, "MAP_CLEAR") == 0) {
		ResetOccupancyGrid();
		PublishTelemetryLine("MAP_RESET");
		LogLine("occupancy grid cleared");
		return;
	}

	if (strncmp(cmd, "SET_TILT_LIMITS,", 16U) == 0) {
		float warn = 0.0f;
		float reject = 0.0f;
		if (ParsePairFloats(cmd + 16U, warn, reject)) {
			tiltWarnDeg = warn;
			tiltRejectDeg = reject;
			Serial.print("tilt limits set: warn=");
			Serial.print(tiltWarnDeg, 1);
			Serial.print(" reject=");
			Serial.println(tiltRejectDeg, 1);
		} else {
			LogLine("invalid SET_TILT_LIMITS");
		}
		return;
	}

	if (strcmp(cmd, "REQUEST_GRID") == 0) {
		fullGridSyncPending = true;
		fullTileSyncDirtyMarked = false;
		if (SendGridPacket()) {
			fullGridSyncPending = false;
		}
		SendRobotPacket();
		const uint32_t now = millis();
		lastGridSendMs = now;
		lastRobotSendMs = now;
		EmitPoseTelemetry();
		EmitImuTelemetry();
		EmitScanStatusTelemetry();
		return;
	}

	if ((cmd[0] == 'h' || cmd[0] == 'H') && cmd[1] == '\0') {
		PrintHelp();
		return;
	}

	if ((cmd[0] == 's' || cmd[0] == 'S') && cmd[1] == '\0') {
		SendLidarCommand(0x60U);
		return;
	}

	if ((cmd[0] == 'x' || cmd[0] == 'X') && cmd[1] == '\0') {
		SendLidarCommand(0x65U);
		return;
	}

	if ((cmd[0] == 'g' || cmd[0] == 'G') && cmd[1] == '\0') {
		gridStreamingEnabled = !gridStreamingEnabled;
		if (gridStreamingEnabled) {
			verboseRawDumpEnabled = false;
			Serial.println("grid stream enabled");
		} else {
			Serial.println("grid stream disabled");
		}
		return;
	}

	if ((cmd[0] == 'g' || cmd[0] == 'G') && cmd[1] == '1' && cmd[2] == '\0') {
		gridStreamingEnabled = true;
		verboseRawDumpEnabled = false;
		fullGridSyncPending = true;
		fullTileSyncDirtyMarked = false;
		Serial.println("grid stream enabled");
		lastGridTxMs = 0U;
		Serial.println("sending grid packet immediately...");
		if (SendGridPacket()) {
			fullGridSyncPending = false;
		}
		SendRobotPacket();
		const uint32_t now = millis();
		lastGridSendMs = now;
		lastRobotSendMs = now;
		return;
	}

	if ((cmd[0] == 'g' || cmd[0] == 'G') && cmd[1] == '0' && cmd[2] == '\0') {
		gridStreamingEnabled = false;
		Serial.println("grid stream disabled");
		return;
	}

	if ((cmd[0] == 'g' || cmd[0] == 'G') && cmd[1] == '?' && cmd[2] == '\0') {
		Serial.print("grid streaming: ");
		Serial.println(gridStreamingEnabled ? "ENABLED" : "DISABLED");
		Serial.print("tile size: ");
		Serial.print(TILE_SIZE_CELLS);
		Serial.print(" x ");
		Serial.print(TILE_SIZE_CELLS);
		Serial.print(" cells @ ");
		Serial.print(TILE_CELL_SIZE_M, 2);
		Serial.println(" m/cell");
		Serial.print("tile world size: ");
		Serial.print(TILE_WORLD_SIZE_M, 2);
		Serial.println(" m");
		Serial.print("active window center tile: (");
		Serial.print(activeCenterTileX);
		Serial.print(", ");
		Serial.print(activeCenterTileY);
		Serial.println(")");
		Serial.print("dirty tiles: ");
		uint8_t dirtyCount = 0U;
		for (uint8_t i = 0U; i < ACTIVE_TILE_COUNT; ++i) {
			if (activeTiles[i].valid && activeTiles[i].dirty) {
				++dirtyCount;
			}
		}
		Serial.println(dirtyCount);
		
		Serial.print("robot pose: x="); Serial.print(robotPose.x, 2);
		Serial.print(" y="); Serial.print(robotPose.y, 2);
		Serial.print(" heading="); Serial.println(GetRobotOutputHeadingDeg(), 1);
		return;
	}

	if ((cmd[0] == 'g' || cmd[0] == 'G') && cmd[1] == 'c' && cmd[2] == '\0') {
		ResetOccupancyGrid();
		Serial.println("tile map cleared (active tiles reset to unknown)");
		return;
	}

	if ((cmd[0] == 'g' || cmd[0] == 'G') && cmd[1] == 's' && cmd[2] == '\0') {
		Serial.println("=== Tile Map Configuration ===");
		Serial.print("Tile size: "); Serial.print(TILE_SIZE_CELLS); 
		Serial.print(" x "); Serial.print(TILE_SIZE_CELLS); Serial.println(" cells");
		Serial.print("Cell resolution: "); Serial.print(TILE_CELL_SIZE_M, 3); Serial.println(" m/cell");
		Serial.print("Tile world size: "); Serial.print(TILE_WORLD_SIZE_M, 3); Serial.println(" m");
		Serial.print("Active region: "); Serial.print(ACTIVE_TILE_DIM); Serial.print(" x "); Serial.print(ACTIVE_TILE_DIM); Serial.println(" tiles");
		Serial.print("Active tile memory: "); Serial.print(ACTIVE_TILE_COUNT); Serial.println(" tiles");
		Serial.println("=== LiDAR Filtering ===");
		Serial.print("Distance range: "); Serial.print(LIDAR_MIN_DISTANCE_M, 3);
		Serial.print(" to "); Serial.print(LIDAR_MAX_DISTANCE_M, 3); Serial.println(" m");
		Serial.print("LiDAR mount offset: "); Serial.print(LIDAR_MOUNT_OFFSET_DEG, 1); Serial.println(" deg");
		Serial.print("Angle invert: "); Serial.println(LIDAR_ANGLE_INVERT ? "YES" : "NO");
		Serial.print("IMU yaw offset: "); Serial.print(IMU_YAW_OFFSET_DEG, 1); Serial.println(" deg");
		Serial.println("=== Log Odds Updates ===");
		Serial.print("Free update: "); Serial.println(TILE_FREE_UPDATE);
		Serial.print("Occupied update: "); Serial.println(TILE_OCCUPIED_UPDATE);
		Serial.print("Log odds clamp: "); Serial.print(TILE_MIN_LOG_ODDS); Serial.print(" to "); Serial.println(TILE_MAX_LOG_ODDS);
		return;
	}

	if ((cmd[0] == 'v' || cmd[0] == 'V') && cmd[1] == '\0') {
		verboseRawDumpEnabled = !verboseRawDumpEnabled;
		if (verboseRawDumpEnabled) {
			gridStreamingEnabled = false;
			Serial.println("raw scan text log enabled");
		} else {
			Serial.println("raw scan text log disabled");
		}
		return;
	}

	if ((cmd[0] == 'c' || cmd[0] == 'C') && cmd[1] == '\0') {
		ResetOccupancyGrid();
		Serial.println("occupancy grid cleared");
		return;
	}

	if ((cmd[0] == 'o' || cmd[0] == 'O') && cmd[1] == '\0') {
		Serial.print("robot pose: x=");
		Serial.print(robotPose.x, 3);
		Serial.print(" y=");
		Serial.print(robotPose.y, 3);
		Serial.print(" heading=");
		Serial.print(GetRobotOutputHeadingDeg(), 1);
		Serial.print(" traj=");
		Serial.println(robotTrajectoryCount);
		return;
	}

	if ((cmd[0] == 'l' || cmd[0] == 'L') && (cmd[1] == 'o' || cmd[1] == 'O') && cmd[2] == '\0') {
		ForceMotorLevel(true);
		return;
	}

	if ((cmd[0] == 'h' || cmd[0] == 'H') && (cmd[1] == 'i' || cmd[1] == 'I') && cmd[2] == '\0') {
		ForceMotorLevel(false);
		return;
	}

	if ((cmd[0] == 'p' || cmd[0] == 'P') && cmd[1] == '?') {
		Serial.print("motor pwm current: ");
		Serial.println(currentMotorPwm);
		Serial.print("motor mode: ");
		Serial.println(motorUsingPwm ? "PWM" : "FORCED_LEVEL");
		return;
	}

	if (cmd[0] == 'p' || cmd[0] == 'P') {
		char *endPtr = nullptr;
		const long value = strtol(cmd + 1, &endPtr, 10);
		if (endPtr != (cmd + 1) && *endPtr == '\0' && value >= 0 && value <= 255) {
			ApplyMotorPwm(static_cast<uint8_t>(value));
		} else {
			LogLine("invalid pwm: use p0..p255 or p?");
		}
		return;
	}

	LogLine("unknown command, type h");
}

static void ReadConsoleCommands() {
	while (Serial.available() > 0) {
		const char ch = static_cast<char>(Serial.read());
		if (ch == '\r' || ch == '\n') {
			if (consoleCmdLen > 0U) {
				consoleCmdBuf[consoleCmdLen] = '\0';
				ProcessReceivedCommand(CommandSource::Usb, consoleCmdBuf);
				consoleCmdLen = 0U;
			}
		} else if (consoleCmdLen < MAX_CONSOLE_CMD_LEN) {
			consoleCmdBuf[consoleCmdLen++] = ch;
		} else {
			consoleCmdLen = 0U;
			LogLine("cmd too long");
		}
	}
}

static void ReadWifiCommands() {
#if ENABLE_WIFI_OUTPUT
#if ENABLE_ESP8266_RAW_UART_BRIDGE
	while (EspSerial.available() > 0) {
		const char ch = static_cast<char>(EspSerial.read());
		if (ch == '\r' || ch == '\n') {
			if (wifiCmdLen > 0U) {
				wifiCmdBuf[wifiCmdLen] = '\0';
				ProcessReceivedCommand(CommandSource::Wifi, wifiCmdBuf);
				wifiCmdLen = 0U;
			}
		} else if (wifiCmdLen < MAX_CONSOLE_CMD_LEN) {
			wifiCmdBuf[wifiCmdLen++] = ch;
		} else {
			wifiCmdLen = 0U;
			LogLine("wifi cmd too long");
		}
	}
#else
	char lineBuf[160];
	while (wifiDriver.popReceivedLine(lineBuf, sizeof(lineBuf))) {
		ProcessReceivedCommand(CommandSource::Wifi, lineBuf);
	}
#endif
#else
	(void)0;
#endif
}

static void ReadLidarRaw() {
	while (LidarSerial.available() > 0) {
		const int v = LidarSerial.read();
		if (v < 0) {
			break;
		}

		const uint8_t b = static_cast<uint8_t>(v);
		++bytesThisWindow;
		if (b == 0x00U) {
			++zeroBytesThisWindow;
		} else {
			++nonZeroBytesThisWindow;
		}

		if (sampleCount < MAX_SAMPLE_BYTES) {
			sampleBytes[sampleCount++] = b;
		}

		switch (parseState) {
			case WAIT_AA:
				if (b == 0xAAU) {
					packetBuf[0] = b;
					packetPos = 1U;
					packetExpectedLen = 0U;
					parseState = WAIT_55;
				}
				break;

			case WAIT_55:
				if (b == 0x55U) {
					packetBuf[1] = b;
					packetPos = 2U;
					parseState = READ_REST;
				} else if (b == 0xAAU) {
					packetBuf[0] = b;
					packetPos = 1U;
				} else {
					// unexpected second header byte - count as malformed header and resync
					++malformedHeadersThisWindow;
					parseState = WAIT_AA;
					packetPos = 0U;
				}
				break;

			case READ_REST:
				if (packetPos < MAX_PACKET_SIZE) {
					packetBuf[packetPos++] = b;
				} else {
					++packetDroppedCount;
					++rejectedPacketThisWindow;
					parseState = WAIT_AA;
					packetPos = 0U;
					packetExpectedLen = 0U;
					break;
				}

				if (packetExpectedLen == 0U && packetPos >= 4U) {
					const uint8_t ct = packetBuf[2];
					const uint8_t lsn = packetBuf[3];
					// Use global constant instead of sync bit (Bit 0 of ct)
					const uint8_t sampleBytesPerPoint = LIDAR_HAS_INTENSITY ? 3U : 2U;
					packetExpectedLen = static_cast<uint16_t>(10U + (static_cast<uint16_t>(sampleBytesPerPoint) * lsn));
					if (packetExpectedLen > MAX_PACKET_SIZE || lsn == 0U) {
						++lengthErrorsThisWindow;
						++packetDroppedCount;
						++rejectedPacketThisWindow;
						parseState = WAIT_AA;
						packetPos = 0U;
						packetExpectedLen = 0U;
					}
				}

				if (packetExpectedLen > 0U && packetPos >= packetExpectedLen) {
					if (packetPos > packetExpectedLen) {
						++lengthErrorsThisWindow;
						++packetDroppedCount;
						++rejectedPacketThisWindow;
						ResyncPacketBuffer();
						break;
					}
					++lidarPacketsReceivedThisWindow;
					const uint8_t lsn = packetBuf[3];
					const uint8_t ct = packetBuf[2];
					const bool hasIntensity = LIDAR_HAS_INTENSITY;

					uint16_t checksum = static_cast<uint16_t>(packetBuf[0] | (packetBuf[1] << 8));
					const uint16_t fsa = static_cast<uint16_t>(packetBuf[4] | (packetBuf[5] << 8));
					const uint16_t lsa = static_cast<uint16_t>(packetBuf[6] | (packetBuf[7] << 8));
					const uint16_t cs = static_cast<uint16_t>(packetBuf[8] | (packetBuf[9] << 8));
					checksum ^= fsa;
					checksum ^= lsa;
					checksum ^= static_cast<uint16_t>((lsn << 8) | ct);

					if (hasIntensity) {
						for (uint8_t i = 0U; i < lsn; ++i) {
							const uint16_t base = static_cast<uint16_t>(10U + (3U * i));
							checksum ^= packetBuf[base];
							checksum ^= static_cast<uint16_t>(packetBuf[base + 1U] | (packetBuf[base + 2U] << 8));
						}
					} else {
						for (uint8_t i = 0U; i < lsn; ++i) {
							const uint16_t base = static_cast<uint16_t>(10U + (2U * i));
							checksum ^= static_cast<uint16_t>(packetBuf[base] | (packetBuf[base + 1U] << 8));
						}
					}
					const bool checksumValid = (checksum == cs);

					if (!checksumValid) {
						++checksumErrorsThisWindow;
						++packetDroppedCount;
						++rejectedPacketThisWindow;
						ResyncPacketBuffer();
						break;
					}

					{
						++validPacketsThisWindow;
						++lidarPacketsAcceptedThisWindow;
						if (mappingMode == STATIC_MAPPING_MODE) {
							++acceptedScanCount;
						}
						const float startDeg = static_cast<float>(fsa >> 1) / 64.0f;
						const float endDeg = static_cast<float>(lsa >> 1) / 64.0f;
						float spanDeg = endDeg - startDeg;
						if (spanDeg < 0.0f) {
							spanDeg += 360.0f;
						}

						const uint8_t firstIndex = 0U;
						const uint8_t midIndex = static_cast<uint8_t>(lsn / 2U);
						const uint8_t lastIndex = static_cast<uint8_t>(lsn - 1U);

						UpdateOccupancyGridFromLidarPacket(packetBuf, hasIntensity, lsn);

						lastFirstAngleDeg = ApplyLidarAngleCorrection(SampleLidarAngleDeg(startDeg, spanDeg, lsn, firstIndex));
						lastMidAngleDeg = ApplyLidarAngleCorrection(SampleLidarAngleDeg(startDeg, spanDeg, lsn, midIndex));
						lastLastAngleDeg = ApplyLidarAngleCorrection(SampleLidarAngleDeg(startDeg, spanDeg, lsn, lastIndex));
						lastFirstDistMm = SampleLidarDistanceMm(packetBuf, hasIntensity, firstIndex);
						lastMidDistMm = SampleLidarDistanceMm(packetBuf, hasIntensity, midIndex);
						lastLastDistMm = SampleLidarDistanceMm(packetBuf, hasIntensity, lastIndex);
						UpdateRobotPose(robotPose.x, robotPose.y, robotPose.headingDeg);
						const uint16_t correctedLength = BuildCorrectedLidarPacket(packetBuf, correctedPacketBuf, lsn);
						if (correctedLength > 0U) {
							++lidarPacketBuildsThisWindow;
							++lidarTxAttemptsThisWindow;
							const bool lidarSendOk = SerialWriteCounted(correctedPacketBuf, correctedLength);
							if (lidarSendOk) {
								++lidarTxSuccessThisWindow;
								aa55BytesThisWindow += correctedLength;
							} else {
								++lidarTxFailThisWindow;
							}
						} else {
							++packetDroppedCount;
						}
						++packetsThisWindow;
					}

					parseState = WAIT_AA;
					packetPos = 0U;
					packetExpectedLen = 0U;
				}
				break;
		}
	}
}

void setup() {
	pinMode(LED_BUILTIN, OUTPUT);
	digitalWrite(LED_BUILTIN, LOW);

	Serial.begin(CONSOLE_BAUD);
	delay(300);

#if ENABLE_USB_DEBUG
	Serial.print("[CFG] ENABLE_WIFI_BINARY="); Serial.println(ENABLE_WIFI_BINARY);
	Serial.print("[CFG] ENABLE_USB_DEBUG="); Serial.println(ENABLE_USB_DEBUG);
	Serial.print("[CFG] ENABLE_USB_BINARY_OUTPUT="); Serial.println(ENABLE_USB_BINARY_OUTPUT);
	Serial.print("[CFG] ENABLE_SD_STORAGE="); Serial.println(ENABLE_SD_STORAGE);
	Serial.print("[CFG] ENABLE_WIFI_DEBUG="); Serial.println(ENABLE_WIFI_DEBUG);
#endif

	pinMode(PC3, OUTPUT);
	digitalWrite(PC3, HIGH);
	delay(500);
	LogLine("ESP-01 EN pin enabled on PC3");

	if (imu_init()) {
		(void)UpdateImuState();
		lastImuReadMs = millis();
	}
	grid_init();

	pinMode(MOTOR_PWM_PIN, OUTPUT);
	LogLine("motor pin mode: OUTPUT (push-pull)");
	analogWriteFrequency(MOTOR_PWM_FREQ_HZ);
	ApplyMotorPwm(MOTOR_PWM_VALUE);

	LidarSerial.begin(LIDAR_BAUD);
	delay(100);

	ResetOccupancyGrid();
	ResetRobotPose();

	LogLine("boot: simple restart firmware");
	#if ENABLE_USB_DEBUG
	Serial.print("console: ");
	Serial.print(CONSOLE_BAUD);
	Serial.println(" 8N1");
	Serial.print("lidar uart: ");
	Serial.print(LIDAR_BAUD);
	Serial.println(" 8N1");
	Serial.print("motor pwm freq: ");
	Serial.print(MOTOR_PWM_FREQ_HZ);
	Serial.println(" Hz");
	Serial.print("motor pin: ");
	Serial.println("PA8");
	#endif

#if ENABLE_WIFI_OUTPUT
#if ENABLE_ESP8266_RAW_UART_BRIDGE
	EspSerial.begin(ESP8266_BRIDGE_BAUD);
	Serial.print("ESP8266 raw UART bridge enabled on PD2/PC12 @ ");
	Serial.println(ESP8266_BRIDGE_BAUD);
#else
	#if ENABLE_USB_DEBUG
	Serial.println("[WIFI] init_start");
	#endif
	wifiDriver.begin(Serial);
	LogLine("ESP-01 driver starting in AP mode on 192.168.4.1:8080");
#endif
#endif
#if ENABLE_SD_STORAGE && ENABLE_SD_INIT
	mapStorageInit();
#endif
	PrintHelp();

	gridStreamingEnabled = false;
	verboseRawDumpEnabled = false;
	LogLine("grid stream disabled by default; send g1 for web map streaming");

	SendLidarCommand(0x60U);

	lastHeartbeatMs = millis();
	lastPerfSendMs = lastHeartbeatMs;
	lastGridDecayMs = lastHeartbeatMs;
	lastGridSendMs = lastHeartbeatMs;
	lastRobotSendMs = lastHeartbeatMs;
	lastStatusSendMs = lastHeartbeatMs;
	lastScan53SendMs = lastHeartbeatMs;
	EmitModeTelemetry();
	EmitPoseTelemetry();
	EmitImuTelemetry();
	EmitScanStatusTelemetry();
}

void loop() {
	const uint32_t loopStartMs = millis();
	const uint32_t loopStartUs = micros();
	++loopsThisWindow;

	ReadConsoleCommands();
	ReadLidarRaw();

#if ENABLE_WIFI_OUTPUT
#if !ENABLE_ESP8266_RAW_UART_BRIDGE
	wifiDriver.tick();
#endif
	ReadWifiCommands();
#endif
// SD runtime processing can be disabled at compile-time for isolation testing
#if ENABLE_SD_STORAGE && ENABLE_SD_PROCESS
	mapStorageProcessPendingSave(PublishTelemetryLine);
#endif

	const uint32_t now = millis();
	if ((now - lastImuReadMs) >= IMU_READ_INTERVAL_MS) {
		lastImuReadMs = now;
		(void)UpdateImuState();
	}

	const uint32_t currentLoopTimeMs = now - loopStartMs;
	if (currentLoopTimeMs > maxLoopTimeMs) {
		maxLoopTimeMs = currentLoopTimeMs;
	}
	const uint32_t currentLoopTimeUs = static_cast<uint32_t>(micros() - loopStartUs);
	if (currentLoopTimeUs > maxLoopTimeUs) {
		maxLoopTimeUs = currentLoopTimeUs;
	}

	// Apply periodic grid confidence decay (aging mechanism)
	if ((now - lastGridDecayMs) >= GRID_DECAY_PERIOD_MS) {
		lastGridDecayMs = now;
		DecayOccupancyGrid();
	}

	// PRIORITY C — Static grid periodic decay (move cells toward unknown=127)
	if ((now - lastStaticGridDecayMs) >= STATIC_GRID_DECAY_PERIOD_MS) {
		lastStaticGridDecayMs = now;
		DecayStaticGrid();
	}

	// PRIORITY B — Static grid speckle removal (remove isolated weakly-occupied cells)
	if ((now - lastStaticSpeckleMs) >= STATIC_SPECKLE_INTERVAL_MS) {
		lastStaticSpeckleMs = now;
		StaticGridRemoveSpeckles();
		// Also run speckle removal on the dynamic grid
		grid_remove_speckles();
	}

	if (!gridStreamingEnabled && ((now - lastHeartbeatMs) >= HEARTBEAT_PERIOD_MS)) {
		lastHeartbeatMs = now;
		digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
		#if ENABLE_USB_DEBUG
		Serial.println("alive");
		#endif
	}

	if ((now - lastPerfSendMs) >= PERF_SEND_INTERVAL_MS) {
		lastPerfSendMs = now;
		const uint32_t avgGridUpdateMs = (gridUpdateSamplesThisWindow > 0U) ? (gridUpdateTimeAccumMsThisWindow / gridUpdateSamplesThisWindow) : 0U;
		const uint32_t avgGridSendMs = (gridSendSamplesThisWindow > 0U) ? (gridSendTimeAccumMsThisWindow / gridSendSamplesThisWindow) : 0U;
		EmitPerfTelemetry(avgGridUpdateMs, avgGridSendMs);
		EmitStreamTxDebugTelemetry(avgGridUpdateMs);

		// USB-only performance summary to avoid polluting binary/WiFi telemetry
		{
			char top;
			uint32_t freeRam = &top - reinterpret_cast<char*>(sbrk(0));

			#if ENABLE_WIFI_OUTPUT && !ENABLE_ESP8266_RAW_UART_BRIDGE
			uint32_t wifiDrops = wifiDriver.getQueueDroppedCount();
			#else
			uint32_t wifiDrops = 0;
			#endif

			char perfLine[768];
			snprintf(perfLine, sizeof(perfLine), "[PERF] loop_hz=%u max_ms=%lu us=%lu raw=%lu frames=%lu pts=%lu builds=%lu tx_ok=%lu grid=%lu delta=%lu cells=%lu dirty=%lu wifi_ok=%lu wifi_err=%lu wifi_drop=%lu sd=%d save=%u chunk=%lu max_sd=%lu avg_sd=%lu mal=%lu cs_err=%lu ram=%lu dirty_tile_evict=%lu",
				static_cast<unsigned>(loopsThisWindow / (PERF_SEND_INTERVAL_MS / 1000U)),
				static_cast<unsigned long>(maxLoopTimeMs),
				static_cast<unsigned long>(maxLoopTimeUs),
				static_cast<unsigned long>(bytesThisWindow),
				static_cast<unsigned long>(lidarPacketsReceivedThisWindow),
				static_cast<unsigned long>(validPointsThisWindow),
				static_cast<unsigned long>(lidarPacketBuildsThisWindow),
				static_cast<unsigned long>(lidarTxSuccessThisWindow),
				static_cast<unsigned long>(gridPacketsSentThisWindow),
				static_cast<unsigned long>(gridDeltaPacketsSentThisWindow),
				static_cast<unsigned long>(gridDeltaCellsSentThisWindow),
				static_cast<unsigned long>(dirtyCellCount),
				static_cast<unsigned long>(wifiTxSuccess),
				static_cast<unsigned long>(wifiTxFail),
				static_cast<unsigned long>(wifiDrops),
				ENABLE_SD_STORAGE,
				mapStorageIsSaveActive() ? 1U : 0U,
				static_cast<unsigned long>(mapStorageGetChunksWritten()),
				static_cast<unsigned long>(mapStorageGetMaxChunkUs()),
				static_cast<unsigned long>(mapStorageGetAvgChunkUs()),
				static_cast<unsigned long>(malformedHeadersThisWindow),
				static_cast<unsigned long>(checksumErrorsThisWindow),
				static_cast<unsigned long>(freeRam),
				static_cast<unsigned long>(dirtyTileEvictionCount));
			#if ENABLE_USB_DEBUG
			Serial.println(perfLine);
			#endif

			// PRIORITY D — Mapping quality diagnostics (once per second)
			char diagLine[384];
			snprintf(diagLine, sizeof(diagLine),
				"[MAP_DIAG] occ_confirmed=%lu occ_pending=%lu free_updates=%lu speckles=%lu jump_rejected=%lu far_ok=%lu far_jump_bypass=%lu far_stitch=%lu dyn_confirmed=%lu dyn_pending=%lu dyn_free=%lu dyn_speckles=%lu dyn_us=%lu tile_evict=%lu",
				static_cast<unsigned long>(staticConfirmedOccThisWindow),
				static_cast<unsigned long>(staticPendingOccThisWindow),
				static_cast<unsigned long>(staticFreeUpdatesThisWindow),
				static_cast<unsigned long>(staticSpecklesRemovedThisWindow),
				static_cast<unsigned long>(staticJumpRejectedThisWindow),
				static_cast<unsigned long>(mappingFarAcceptedThisWindow),
				static_cast<unsigned long>(mappingFarJumpBypassedThisWindow),
				static_cast<unsigned long>(mappingFarStitchedThisWindow),
				static_cast<unsigned long>(grid_diag_confirmed_occ),
				static_cast<unsigned long>(grid_diag_pending_occ),
				static_cast<unsigned long>(grid_diag_free_updates),
				static_cast<unsigned long>(grid_diag_speckles_removed),
				static_cast<unsigned long>(grid_diag_update_us),
				static_cast<unsigned long>(dirtyTileEvictionCount));
			#if ENABLE_USB_DEBUG
			Serial.println(diagLine);
			#endif
		}

#if ENABLE_USB_DEBUG
		{
			char pipeLine[256];
			snprintf(pipeLine, sizeof(pipeLine), "[LIDAR_PIPE] raw_bytes=%lu frames=%lu valid_points=%lu packet_builds=%lu tx_attempts=%lu tx_success=%lu tx_fail=%lu",
				static_cast<unsigned long>(bytesThisWindow),
				static_cast<unsigned long>(lidarPacketsReceivedThisWindow),
				static_cast<unsigned long>(validPointsThisWindow),
				static_cast<unsigned long>(lidarPacketBuildsThisWindow),
				static_cast<unsigned long>(lidarTxAttemptsThisWindow),
				static_cast<unsigned long>(lidarTxSuccessThisWindow),
				static_cast<unsigned long>(lidarTxFailThisWindow));
			Serial.println(pipeLine);
		}
#endif

#if ENABLE_USB_DEBUG
		// WiFi diagnostics summary
		Serial.print("DIAG wifi_pkts="); Serial.print(wifiPacketsSent);
		Serial.print(" wifi_bytes="); Serial.print(wifiBytesSent);
		Serial.print(" wifi_fail="); Serial.print(wifiSendFailCount);
		Serial.print(" tx_attempts="); Serial.print(wifiTxAttempts);
		Serial.print(" tx_success="); Serial.print(wifiTxSuccess);
		Serial.print(" tx_fail_busy="); Serial.print(wifiTxFailBusy);
		Serial.print(" tx_fail_no_client="); Serial.print(wifiTxFailNoClient);
		Serial.print(" tx_fail_not_ready="); Serial.print(wifiTxFailNotReady);
		Serial.print(" tx_fail_too_large="); Serial.println(wifiTxFailTooLarge);
#endif

		loopsThisWindow = 0U;
		maxLoopTimeMs = 0U;
		gridPacketsSentThisWindow = 0U;
		gridPacketsAttemptedThisWindow = 0U;
		gridDeltaPacketsBuiltThisWindow = 0U;
		gridDeltaPacketsSentThisWindow = 0U;
		gridDeltaCellsSentThisWindow = 0U;
		asciiLinesSentThisWindow = 0U;

		bytesThisWindow = 0U;
		zeroBytesThisWindow = 0U;
		nonZeroBytesThisWindow = 0U;
		packetsThisWindow = 0U;
		validPacketsThisWindow = 0U;
		checksumErrorsThisWindow = 0U;
		malformedHeadersThisWindow = 0U;
		lengthErrorsThisWindow = 0U;
		resyncEventsThisWindow = 0U;
		validPointsThisWindow = 0U;
		lidarPacketBuildsThisWindow = 0U;
		lidarTxAttemptsThisWindow = 0U;
		lidarTxSuccessThisWindow = 0U;
		lidarTxFailThisWindow = 0U;
		rejectedPointsThisWindow = 0U;
		rejectedDistanceThisWindow = 0U;
		rejectedAngleThisWindow = 0U;
		rejectedQualityThisWindow = 0U;
		rejectedPacketThisWindow = 0U;
		packetDroppedCount = 0U;
		serialSendBytesThisWindow = 0U;
		lidarPacketsAcceptedThisWindow = 0U;
		lidarPacketsReceivedThisWindow = 0U;
		gridChangedCellsThisWindow = 0U;
		gridUpdateTimeAccumMsThisWindow = 0U;
		gridUpdateSamplesThisWindow = 0U;
		gridSendTimeAccumMsThisWindow = 0U;
		gridSendSamplesThisWindow = 0U;
		aa55BytesThisWindow = 0U;
		gridBytesThisWindow = 0U;
		scan53BytesThisWindow = 0U;
		imuBytesThisWindow = 0U;
		poseBytesThisWindow = 0U;
		scan53DroppedThisWindow = 0U;
		scan53QueuedThisWindow = 0U;
		sampleCount = 0U;

		// PRIORITY D — Reset mapping diagnostic counters
		staticConfirmedOccThisWindow = 0U;
		staticPendingOccThisWindow = 0U;
		staticFreeUpdatesThisWindow = 0U;
		staticSpecklesRemovedThisWindow = 0U;
		staticJumpRejectedThisWindow = 0U;
		mappingFarAcceptedThisWindow = 0U;
		mappingFarJumpBypassedThisWindow = 0U;
		mappingFarStitchedThisWindow = 0U;
		grid_diag_confirmed_occ = 0U;
		grid_diag_pending_occ = 0U;
		grid_diag_free_updates = 0U;
		grid_diag_speckles_removed = 0U;
	}

	if ((now - lastStatusSendMs) >= STATUS_SEND_INTERVAL_MS) {
		lastStatusSendMs = now;
		EmitPoseTelemetry();
		EmitImuTelemetry();
		EmitScanStatusTelemetry();
	}

	if (gridStreamingEnabled && ((now - lastScan53SendMs) >= SCAN53_SEND_INTERVAL_MS)) {
		lastScan53SendMs = now;
		(void)SendScanOverlayPacket();
	}

#if ENABLE_WIFI_OUTPUT && ENABLE_WIFI_BINARY && ENABLE_USB_DEBUG && !ENABLE_ESP8266_RAW_UART_BRIDGE
	if ((now - lastWifiTxTestMs) >= WIFI_TX_TEST_INTERVAL_MS) {
		lastWifiTxTestMs = now;
		const uint8_t testPacket[] = {0xACU, 0xF0U, 0x54U, 0x58U, 0x54U, 0x45U, 0x53U, 0x54U};
		Serial.print("[TXTEST] attempting_wifi_binary_test_packet len=");
		Serial.println(sizeof(testPacket));
		const bool testOk = SendWebBinaryPacket(testPacket, sizeof(testPacket));
		Serial.print("[TXTEST] queue_result=");
		Serial.print(testOk ? "OK" : "FAIL");
		Serial.print(" reason=");
		if (testOk) {
			Serial.println("queued");
		} else if (!wifiDriver.isReady()) {
			Serial.println("not_ready");
		} else if (!wifiDriver.hasActiveClient()) {
			Serial.println("no_client");
		} else {
			Serial.println("busy_or_rejected");
		}
	}
#endif

	// Non-LiDAR telemetry budget: at most one grid packet attempt per loop.
	uint8_t gridTxBudget = 1U;

	// Send full grid only on pending sync requests (init/reset/manual request).
	if (gridTxBudget > 0U && gridStreamingEnabled && fullGridSyncPending && ((now - lastGridSendMs) >= GRID_SEND_INTERVAL_MS)) {
		lastGridSendMs = now;
		if (SendGridPacket()) {
			fullGridSyncPending = false;
		}
		gridTxBudget = 0U;
	}

	// Send delta grid packets when dirty cells or dirty tiles exist.
	if (gridTxBudget > 0U && gridStreamingEnabled && !fullGridSyncPending && ((now - lastGridDeltaSendMs) >= GRID_DELTA_SEND_INTERVAL_MS)) {
		if (mappingMode == STATIC_MAPPING_MODE && dirtyCellCount > 0U) {
			lastGridDeltaSendMs = now;
			SendGridDeltaPacket();
			gridTxBudget = 0U;
		} else if ((mappingMode == DYNAMIC_MAPPING_MODE || mappingMode == MANUAL_POSE_MODE) && HasDirtyTiles()) {
			lastGridDeltaSendMs = now;
			if (SendDirtyTilePacket()) {
				++gridDeltaPacketsSentThisWindow;
			}
			gridTxBudget = 0U;
		}
	}
	if ((now - lastRobotSendMs) >= ROBOT_SEND_INTERVAL_MS) {
		lastRobotSendMs = now;
		SendRobotPacket();
	}
}
