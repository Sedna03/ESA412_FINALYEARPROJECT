// ============================================================================
// MapStorage.h - SD Card Map Storage for STM32 map export
// ============================================================================
// Saves occupancy grid as binary PGM (P5) and companion YAML metadata file
// to an SD card connected via SPI2 (PB12-CS, PB13-SCK, PB14-MISO, PB15-MOSI).
//
// Usage:
//   1. Call mapStorageInit() in setup().
//   2. Call mapStorageRequestSave() when SAVE_MAP is received.
//   3. Call mapStorageProcessPendingSave() in loop() until it finishes.
// ============================================================================
#ifndef MAP_STORAGE_H
#define MAP_STORAGE_H

#include <Arduino.h>

// --- SD Card SPI2 Pin Definitions ---
#define SD_CS_PIN PB12
// SPI2 hardware pins: PB13=SCK, PB14=MISO, PB15=MOSI

// --- Auto-save compile-time option ---
#ifndef AUTO_SAVE_MAP
#define AUTO_SAVE_MAP 0
#endif

#ifndef MAP_AUTOSAVE_INTERVAL_MS
#define MAP_AUTOSAVE_INTERVAL_MS 60000
#endif

// --- Enable or disable SD runtime behavior (0 = SD calls disabled at runtime)
#ifndef ENABLE_SD_STORAGE
#define ENABLE_SD_STORAGE 1
#endif

#ifndef ENABLE_SD_PROCESS
#define ENABLE_SD_PROCESS 1
#endif

#ifndef ENABLE_SD_DEBUG
#define ENABLE_SD_DEBUG 0
#endif

// --- Public state ---
extern bool pendingSaveMap;
extern bool sdCardReady;

// --- Function prototypes ---

/// Initialize SPI2 and attempt SD card mount.
/// Emits SD_INIT,START and either SD_INIT,OK or SD_INIT,FAIL,reason.
bool mapStorageInit();

/// Returns true when the SD card mount is currently ready for file access.
bool mapStorageIsReady();

/// Snapshot the current map and queue a deferred save.
/// Returns false if a save is already queued/in progress or the snapshot is invalid.
bool mapStorageRequestSave(
    const uint8_t *grid,
    uint16_t gridW,
    uint16_t gridH,
    float cellSizeM,
    float originXM,
    float originYM,
    float poseXM,
    float poseYM,
    float yawDeg,
    const char *mappingModeName,
    void (*publishLine)(const char *line));

/// Call every loop iteration. If a save is pending, performs the save,
/// clears the flag, and publishes status lines through the provided callback.
void mapStorageProcessPendingSave(void (*publishLine)(const char *line));

/// Returns true while the chunked SD save state machine is active.
bool mapStorageIsSaveActive();

/// Returns how many SD chunks have been written in the current save.
uint32_t mapStorageGetChunksWritten();

/// Returns the maximum observed SD chunk duration in microseconds.
uint32_t mapStorageGetMaxChunkUs();

/// Returns the average observed SD chunk duration in microseconds.
uint32_t mapStorageGetAvgChunkUs();

/// Write a small test file to verify the SD card path.
bool mapStorageTestWrite(void (*publishLine)(const char *line));

/// List files in the SD card root directory.
bool mapStorageListRoot(void (*publishLine)(const char *line));

/// Optional: call every loop iteration for auto-save functionality.
/// Only active when AUTO_SAVE_MAP is enabled at compile time.
void mapStorageProcessAutoSave(
    const uint8_t *grid,
    uint16_t gridW,
    uint16_t gridH,
    float cellSizeM,
    float originXM,
    float originYM,
    void (*publishLine)(const char *line));

#endif // MAP_STORAGE_H
