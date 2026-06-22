
// ============================================================================
// MapStorage.cpp - SD Card Map Storage Implementation
// ============================================================================
// Uses SdFat on the verified STM32 Nucleo G474RE wiring:
//   PB13 = SCK
//   PB14 = MISO
//   PB15 = MOSI
//   PB12 = CS
// ============================================================================

#include "MapStorage.h"

#include <Arduino.h>
#include <SdFat.h>
#include <SPI.h>

namespace {

constexpr uint16_t kSnapshotWidth = 60U;
constexpr uint16_t kSnapshotHeight = 60U;
constexpr uint32_t kSnapshotCellCount = static_cast<uint32_t>(kSnapshotWidth) * static_cast<uint32_t>(kSnapshotHeight);
constexpr uint32_t kMaxMapSequence = 9999U;
constexpr uint32_t kSdSpiMHz = 8U;
constexpr uint32_t kSaveTimeoutMs = 15000U;

uint8_t pendingGridSnapshot[kSnapshotCellCount];
uint16_t pendingGridWidth = 0U;
uint16_t pendingGridHeight = 0U;
float pendingCellSizeM = 0.0f;
float pendingOriginXM = 0.0f;
float pendingOriginYM = 0.0f;
float pendingPoseXM = 0.0f;
float pendingPoseYM = 0.0f;
float pendingYawDeg = 0.0f;
uint32_t pendingOccupiedCount = 0U;
uint32_t pendingFreeCount = 0U;
uint32_t pendingUnknownCount = 0U;
char pendingMappingMode[24] = "UNKNOWN";
char pendingBaseName[24] = "MAP_0001";
bool pendingSnapshotValid = false;
bool saveInProgress = false;
uint32_t saveSequence = 1U;
uint32_t sdStatusSequence = 1U;
bool sdInitAttempted = false;

SdFs sd;

static const uint32_t SD_MIN_SAVE_INTERVAL_MS = 7000U;
static const uint32_t SD_SAVE_CHUNK_BYTES = 128U;

enum SavePhase : uint8_t {
    SAVE_PHASE_IDLE = 0U,
    SAVE_PHASE_OPEN_PGM,
    SAVE_PHASE_WRITE_PGM_HEADER,
    SAVE_PHASE_WRITE_PGM_DATA,
    SAVE_PHASE_CLOSE_PGM,
    SAVE_PHASE_OPEN_YAML,
    SAVE_PHASE_WRITE_YAML_BODY,
    SAVE_PHASE_CLOSE_YAML,
};

static SavePhase savePhase = SAVE_PHASE_IDLE;
static FsFile saveFile;
static bool saveFileOpen = false;
static uint32_t saveStartedMs = 0U;
static uint32_t lastSaveCompleteMs = 0U;
static uint32_t saveCellIndex = 0U;
static uint32_t saveChunkCount = 0U;
static uint32_t saveChunkTimeAccumUs = 0U;
static uint32_t saveChunkMaxUs = 0U;
static uint32_t savePgmHeaderLen = 0U;
static uint32_t savePgmHeaderPos = 0U;
static uint32_t saveYamlBodyLen = 0U;
static uint32_t saveYamlBodyPos = 0U;
static char savePgmHeader[256];
static char saveYamlBody[320];
static char savePgmName[32];
static char saveYamlName[32];
static uint8_t saveChunkBuf[SD_SAVE_CHUNK_BYTES];

#if AUTO_SAVE_MAP
uint32_t lastAutoSaveMs = 0U;
uint16_t autoSaveCounter = 0U;
#endif

uint8_t normalizeCellValue(uint8_t value) {
    if (value == 0U) {
        return 0U;
    }
    if (value == 255U) {
        return 255U;
    }
    return 128U;
}

void publishIfNeeded(void (*publishLine)(const char *line), const char *line) {
    if (publishLine != nullptr) {
        publishLine(line);
    }
}

void publishSdStatus(void (*publishLine)(const char *line), const char *state, const char *detail = nullptr, const char *arg1 = nullptr, const char *arg2 = nullptr) {
    if (state == nullptr || state[0] == '\0') {
        return;
    }

    char line[192];
    const uint32_t seq = sdStatusSequence++;

    if (arg1 != nullptr && arg2 != nullptr) {
        if (detail != nullptr && detail[0] != '\0') {
            snprintf(line, sizeof(line), "SD_STATUS,%lu,%s,%s,%s,%s", static_cast<unsigned long>(seq), state, detail, arg1, arg2);
        } else {
            snprintf(line, sizeof(line), "SD_STATUS,%lu,%s,%s,%s", static_cast<unsigned long>(seq), state, arg1, arg2);
        }
    } else if (arg1 != nullptr) {
        if (detail != nullptr && detail[0] != '\0') {
            snprintf(line, sizeof(line), "SD_STATUS,%lu,%s,%s,%s", static_cast<unsigned long>(seq), state, detail, arg1);
        } else {
            snprintf(line, sizeof(line), "SD_STATUS,%lu,%s,%s", static_cast<unsigned long>(seq), state, arg1);
        }
    } else if (detail != nullptr && detail[0] != '\0') {
        snprintf(line, sizeof(line), "SD_STATUS,%lu,%s,%s", static_cast<unsigned long>(seq), state, detail);
    } else {
        snprintf(line, sizeof(line), "SD_STATUS,%lu,%s", static_cast<unsigned long>(seq), state);
    }

    publishIfNeeded(publishLine, line);
}

void publishSerialDebug(const char *line) {
#if ENABLE_SD_DEBUG
    if (line != nullptr) {
        Serial.println(line);
    }
#else
    (void)line;
#endif
}

// Publish SD-related debug only to USB (Serial) to avoid polluting binary/WiFi telemetry
void publishSdUsbOnly(const char *line) {
#if ENABLE_SD_DEBUG
    if (line != nullptr) {
        Serial.println(line);
    }
#else
    (void)line;
#endif
}

void formatMapBaseName(char *buffer, size_t bufferSize, uint32_t sequence) {
    if (buffer == nullptr || bufferSize == 0U) {
        return;
    }

    if (sequence == 0U) {
        sequence = 1U;
    }
    if (sequence > kMaxMapSequence) {
        sequence = kMaxMapSequence;
    }

    snprintf(buffer, bufferSize, "MAP_%04lu", static_cast<unsigned long>(sequence));
}

bool startsWithMapBase(const char *name, uint32_t &sequenceOut) {
    if (name == nullptr) {
        return false;
    }

    const char *base = name;
    while (*base == '/' || *base == '\\') {
        ++base;
    }

    if (strncmp(base, "MAP_", 4) != 0) {
        return false;
    }

    const char *digits = base + 4;
    char *endPtr = nullptr;
    const long value = strtol(digits, &endPtr, 10);
    if (endPtr == digits || value <= 0L || value > static_cast<long>(kMaxMapSequence)) {
        return false;
    }

    if (endPtr == nullptr || *endPtr != '.' || strncmp(endPtr, ".PGM", 4) != 0) {
        return false;
    }

    sequenceOut = static_cast<uint32_t>(value);
    return true;
}

uint32_t scanNextMapSequence() {
    uint32_t highestSequence = 0U;
    FsFile root = sd.open("/");
    if (!root) {
        return 1U;
    }

    FsFile entry = root.openNextFile();
    while (entry) {
        uint32_t sequence = 0U;
        char entryName[40];
        entry.getName(entryName, sizeof(entryName));
        if (startsWithMapBase(entryName, sequence) && sequence > highestSequence) {
            highestSequence = sequence;
        }
        entry.close();
        entry = root.openNextFile();
    }

    root.close();
    return (highestSequence == 0U) ? 1U : static_cast<uint32_t>(highestSequence + 1U);
}

void printCardDiagnostics() {
    if (sd.card() != nullptr) {
        char line[80];
        snprintf(line, sizeof(line), "[SD] card errorCode=%u errorData=%u", sd.card()->errorCode(), sd.card()->errorData());
        publishSerialDebug(line);
    }
}

bool appendLogLine(const char *line) {
    if (line == nullptr) {
        return false;
    }

    FsFile logFile;
    if (!logFile.open("/MAP_LOG.TXT", O_WRONLY | O_CREAT | O_APPEND)) {
        publishSerialDebug("[MAP_SAVE] log open failed: /MAP_LOG.TXT");
        sdCardReady = false;
        return false;
    }

    logFile.println(line);
    logFile.close();
    return true;
}

static uint8_t occupancyToPgmByte(uint8_t value);

static void resetSaveStats() {
    saveChunkCount = 0U;
    saveChunkTimeAccumUs = 0U;
    saveChunkMaxUs = 0U;
}

static void closeActiveSaveFile() {
    if (saveFileOpen) {
        saveFile.close();
        saveFileOpen = false;
    }
}

static void failActiveSave(const char *line, void (*publishLine)(const char *line)) {
    closeActiveSaveFile();
    savePhase = SAVE_PHASE_IDLE;
    saveStartedMs = 0U;
    saveCellIndex = 0U;
    pendingSaveMap = false;
    pendingSnapshotValid = false;
    saveInProgress = false;
    publishIfNeeded(publishLine, line);
}

static void beginActiveSave() {
    saveStartedMs = millis();
    saveCellIndex = 0U;
    resetSaveStats();
    closeActiveSaveFile();

    if (saveSequence == 0U) {
        saveSequence = 1U;
    }

    formatMapBaseName(pendingBaseName, sizeof(pendingBaseName), saveSequence);
    snprintf(savePgmName, sizeof(savePgmName), "/%s.PGM", pendingBaseName);
    snprintf(saveYamlName, sizeof(saveYamlName), "/%s.YAML", pendingBaseName);

    savePgmHeaderLen = static_cast<uint32_t>(snprintf(
        savePgmHeader,
        sizeof(savePgmHeader),
        "P5\n# STM32 occupancy grid export\n# mapping_mode=%s\n# cell_size_m=%.3f\n# origin_m=%.3f %.3f\n# pose_m=%.3f %.3f %.1f\n%u %u\n255\n",
        pendingMappingMode,
        static_cast<double>(pendingCellSizeM),
        static_cast<double>(pendingOriginXM),
        static_cast<double>(pendingOriginYM),
        static_cast<double>(pendingPoseXM),
        static_cast<double>(pendingPoseYM),
        static_cast<double>(pendingYawDeg),
        static_cast<unsigned int>(pendingGridWidth),
        static_cast<unsigned int>(pendingGridHeight)));

    saveYamlBodyLen = static_cast<uint32_t>(snprintf(
        saveYamlBody,
        sizeof(saveYamlBody),
        "image: %s\nresolution: %.3f\norigin: [%.3f, %.3f, 0.0]\nmap_width: %u\nmap_height: %u\npose: [%.3f, %.3f, %.1f]\nmapping_mode: %s\noccupied_cells: %lu\nfree_cells: %lu\nunknown_cells: %lu\noccupied_thresh: 0.65\nfree_thresh: 0.196\nnegate: 0\n",
        savePgmName,
        static_cast<double>(pendingCellSizeM),
        static_cast<double>(pendingOriginXM),
        static_cast<double>(pendingOriginYM),
        static_cast<unsigned int>(pendingGridWidth),
        static_cast<unsigned int>(pendingGridHeight),
        static_cast<double>(pendingPoseXM),
        static_cast<double>(pendingPoseYM),
        static_cast<double>(pendingYawDeg),
        pendingMappingMode,
        static_cast<unsigned long>(pendingOccupiedCount),
        static_cast<unsigned long>(pendingFreeCount),
        static_cast<unsigned long>(pendingUnknownCount)));

    savePgmHeaderPos = 0U;
    saveYamlBodyPos = 0U;
    savePhase = SAVE_PHASE_OPEN_PGM;
    saveInProgress = true;
    pendingSaveMap = false;
}

static bool writeChunkedBuffer(FsFile &file, const uint8_t *data, uint32_t totalLen, uint32_t &position, uint32_t chunkLimit) {
    if (position >= totalLen) {
        return true;
    }

    const uint32_t remaining = totalLen - position;
    const uint32_t chunkLen = (remaining < chunkLimit) ? remaining : chunkLimit;
    const uint32_t startUs = micros();
    const size_t wrote = file.write(data + position, chunkLen);
    const uint32_t elapsedUs = static_cast<uint32_t>(micros() - startUs);
    if (wrote != chunkLen) {
        return false;
    }

    position += static_cast<uint32_t>(wrote);
    ++saveChunkCount;
    saveChunkTimeAccumUs += elapsedUs;
    if (elapsedUs > saveChunkMaxUs) {
        saveChunkMaxUs = elapsedUs;
    }
    return true;
}

static bool writePgmDataChunk() {
    const uint32_t cellCount = static_cast<uint32_t>(pendingGridWidth) * static_cast<uint32_t>(pendingGridHeight);
    if (saveCellIndex >= cellCount) {
        return true;
    }

    const uint32_t chunkCells = (cellCount - saveCellIndex < SD_SAVE_CHUNK_BYTES) ? (cellCount - saveCellIndex) : SD_SAVE_CHUNK_BYTES;
    for (uint32_t i = 0U; i < chunkCells; ++i) {
        saveChunkBuf[i] = occupancyToPgmByte(normalizeCellValue(pendingGridSnapshot[saveCellIndex + i]));
    }

    const uint32_t startUs = micros();
    const size_t wrote = saveFile.write(saveChunkBuf, chunkCells);
    const uint32_t elapsedUs = static_cast<uint32_t>(micros() - startUs);
    if (wrote != chunkCells) {
        return false;
    }

    saveCellIndex += static_cast<uint32_t>(wrote);
    ++saveChunkCount;
    saveChunkTimeAccumUs += elapsedUs;
    if (elapsedUs > saveChunkMaxUs) {
        saveChunkMaxUs = elapsedUs;
    }
    return true;
}

static bool writeSaveStep(void (*publishLine)(const char *line)) {
    if (saveStartedMs != 0U && (millis() - saveStartedMs) > kSaveTimeoutMs) {
        publishSdStatus(publishLine, "FAILED", "TIMEOUT", "Save timeout");
        sdCardReady = false;
        failActiveSave("ERR,SAVE_MAP,TIMEOUT", publishLine);
        return false;
    }

    switch (savePhase) {
        case SAVE_PHASE_OPEN_PGM: {
            if (sd.exists(savePgmName)) {
                sd.remove(savePgmName);
            }
            const uint32_t startUs = micros();
            const bool opened = saveFile.open(savePgmName, O_WRONLY | O_CREAT | O_TRUNC);
            const uint32_t elapsedUs = static_cast<uint32_t>(micros() - startUs);
            if (!opened) {
                sdCardReady = false;
                publishSdStatus(publishLine, "FAILED", "OPEN_FILE_ERROR", savePgmName);
                failActiveSave("ERR,SAVE_MAP,OPEN_FAILED", publishLine);
                return false;
            }
            saveFileOpen = true;
            if (elapsedUs > saveChunkMaxUs) {
                saveChunkMaxUs = elapsedUs;
            }
            savePhase = SAVE_PHASE_WRITE_PGM_HEADER;
            return true;
        }

        case SAVE_PHASE_WRITE_PGM_HEADER:
            if (!writeChunkedBuffer(saveFile, reinterpret_cast<const uint8_t *>(savePgmHeader), savePgmHeaderLen, savePgmHeaderPos, SD_SAVE_CHUNK_BYTES)) {
                sdCardReady = false;
                publishSdStatus(publishLine, "FAILED", "WRITE_ERROR", savePgmName);
                failActiveSave("ERR,SAVE_MAP,WRITE_FAILED", publishLine);
                return false;
            }
            if (savePgmHeaderPos >= savePgmHeaderLen) {
                savePhase = SAVE_PHASE_WRITE_PGM_DATA;
            }
            return true;

        case SAVE_PHASE_WRITE_PGM_DATA:
            if (!writePgmDataChunk()) {
                sdCardReady = false;
                publishSdStatus(publishLine, "FAILED", "WRITE_ERROR", savePgmName);
                failActiveSave("ERR,SAVE_MAP,WRITE_FAILED", publishLine);
                return false;
            }
            if (saveCellIndex >= static_cast<uint32_t>(pendingGridWidth) * static_cast<uint32_t>(pendingGridHeight)) {
                savePhase = SAVE_PHASE_CLOSE_PGM;
            }
            return true;

        case SAVE_PHASE_CLOSE_PGM:
            closeActiveSaveFile();
            publishSdStatus(publishLine, "SAVING", "Map file written: map.pgm", savePgmName);
            savePhase = SAVE_PHASE_OPEN_YAML;
            return true;

        case SAVE_PHASE_OPEN_YAML: {
            const uint32_t startUs = micros();
            const bool opened = saveFile.open(saveYamlName, O_WRONLY | O_CREAT | O_TRUNC);
            const uint32_t elapsedUs = static_cast<uint32_t>(micros() - startUs);
            if (!opened) {
                sdCardReady = false;
                publishSdStatus(publishLine, "FAILED", "OPEN_FILE_ERROR", saveYamlName);
                failActiveSave("ERR,SAVE_MAP,OPEN_FAILED", publishLine);
                return false;
            }
            saveFileOpen = true;
            if (elapsedUs > saveChunkMaxUs) {
                saveChunkMaxUs = elapsedUs;
            }
            savePhase = SAVE_PHASE_WRITE_YAML_BODY;
            return true;
        }

        case SAVE_PHASE_WRITE_YAML_BODY:
            if (!writeChunkedBuffer(saveFile, reinterpret_cast<const uint8_t *>(saveYamlBody), saveYamlBodyLen, saveYamlBodyPos, SD_SAVE_CHUNK_BYTES)) {
                sdCardReady = false;
                publishSdStatus(publishLine, "FAILED", "WRITE_ERROR", saveYamlName);
                failActiveSave("ERR,SAVE_MAP,WRITE_FAILED", publishLine);
                return false;
            }
            if (saveYamlBodyPos >= saveYamlBodyLen) {
                savePhase = SAVE_PHASE_CLOSE_YAML;
            }
            return true;

        case SAVE_PHASE_CLOSE_YAML:
            closeActiveSaveFile();
            lastSaveCompleteMs = millis();
            savePhase = SAVE_PHASE_IDLE;
            saveInProgress = false;
            pendingSnapshotValid = false;
            ++saveSequence;
            publishSdStatus(publishLine, "SAVED", "Map successfully saved", savePgmName, saveYamlName);
            publishIfNeeded(publishLine, "ACK,SAVE_MAP,DONE");
            return true;

        case SAVE_PHASE_IDLE:
        default:
            return false;
    }
}

uint8_t occupancyToPgmByte(uint8_t value) {
    if (value == 0U) {
        return 0U;
    }
    if (value == 255U) {
        return 254U;
    }
    return 205U;
}

bool saveMapPGM(
    const char *filename,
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
    uint32_t *bytesWritten,
    void (*publishLine)(const char *line)) {
    if (sd.exists(filename)) {
        sd.remove(filename);
    }

    FsFile file;
    if (!file.open(filename, O_WRONLY | O_CREAT | O_TRUNC)) {
        publishSdUsbOnly("[MAP_SAVE] PGM open failed");
        publishIfNeeded(publishLine, "ERR,SAVE_MAP,OPEN_FAILED");
        sdCardReady = false;
        return false;
    }

    // Skip verbose open logging for performance during active mapping
    // char openLine[96];
    // snprintf(openLine, sizeof(openLine), "[MAP_SAVE] Writing %s", filename);
    // publishIfNeeded(publishLine, openLine);

    file.println("P5");
    file.println("# STM32 occupancy grid export");
    file.print("# mapping_mode=");
    file.println(mappingModeName != nullptr ? mappingModeName : "UNKNOWN");
    file.print("# cell_size_m=");
    file.println(cellSizeM, 3);
    file.print("# origin_m=");
    file.print(originXM, 3);
    file.print(' ');
    file.println(originYM, 3);
    file.print("# pose_m=");
    file.print(poseXM, 3);
    file.print(' ');
    file.print(poseYM, 3);
    file.print(' ');
    file.println(yawDeg, 1);
    file.print(gridW);
    file.print(' ');
    file.println(gridH);
    file.println(255);

    for (uint16_t row = 0U; row < gridH; ++row) {
        for (uint16_t col = 0U; col < gridW; ++col) {
            const uint32_t index = static_cast<uint32_t>(row) * gridW + col;
            const uint8_t pgmValue = occupancyToPgmByte(normalizeCellValue(grid[index]));
            file.write(&pgmValue, 1);
        }
    }

    if (bytesWritten != nullptr) {
        *bytesWritten = static_cast<uint32_t>(file.position());
    }

    // Skip verbose write logging for performance
    // char writeLine[96];
    // snprintf(writeLine, sizeof(writeLine), "[MAP_SAVE] Wrote %lu bytes to %s", ...);
    // publishIfNeeded(publishLine, writeLine);
    file.close();

    // Skip close logging for performance
    // char closeLine[80];
    // snprintf(closeLine, sizeof(closeLine), "[MAP_SAVE] Closed %s", filename);
    // publishIfNeeded(publishLine, closeLine);
    return true;
}

bool saveMapYAML(
    const char *filename,
    const char *pgmFilename,
    uint16_t gridW,
    uint16_t gridH,
    float cellSizeM,
    float originXM,
    float originYM,
    float poseXM,
    float poseYM,
    float yawDeg,
    uint32_t occupiedCount,
    uint32_t freeCount,
    uint32_t unknownCount,
    const char *mappingModeName,
    void (*publishLine)(const char *line)) {
    if (sd.exists(filename)) {
        sd.remove(filename);
    }

    FsFile file;
    if (!file.open(filename, O_WRONLY | O_CREAT | O_TRUNC)) {
        publishSdUsbOnly("[MAP_SAVE] YAML open failed");
        publishIfNeeded(publishLine, "ERR,SAVE_MAP,OPEN_FAILED");
        sdCardReady = false;
        return false;
    }

    // Skip verbose logging during active save to prioritize LiDAR/grid tasks
    // char openLine[96];
    // snprintf(openLine, sizeof(openLine), "[MAP_SAVE] Writing %s", filename);
    // publishIfNeeded(publishLine, openLine);

    file.print("image: ");
    file.println(pgmFilename);
    file.print("resolution: ");
    file.println(cellSizeM, 3);
    file.print("origin: [");
    file.print(originXM, 3);
    file.print(", ");
    file.print(originYM, 3);
    file.println(", 0.0]");
    file.print("map_width: ");
    file.println(gridW);
    file.print("map_height: ");
    file.println(gridH);
    file.print("pose: [");
    file.print(poseXM, 3);
    file.print(", ");
    file.print(poseYM, 3);
    file.print(", ");
    file.print(yawDeg, 1);
    file.println("]");
    file.print("mapping_mode: ");
    file.println(mappingModeName != nullptr ? mappingModeName : "UNKNOWN");
    file.print("occupied_cells: ");
    file.println(occupiedCount);
    file.print("free_cells: ");
    file.println(freeCount);
    file.print("unknown_cells: ");
    file.println(unknownCount);
    file.println("occupied_thresh: 0.65");
    file.println("free_thresh: 0.196");
    file.println("negate: 0");

    const uint32_t bytesWritten = static_cast<uint32_t>(file.position());

    // Skip verbose logging for performance
    // char writeLine[96];
    // snprintf(writeLine, sizeof(writeLine), "[MAP_SAVE] Wrote %lu bytes to %s", ...);
    // publishIfNeeded(publishLine, writeLine);
    file.close();

    // Skip close logging for performance
    // char closeLine[80];
    // snprintf(closeLine, sizeof(closeLine), "[MAP_SAVE] Closed %s", filename);
    // publishIfNeeded(publishLine, closeLine);
    return true;
}

bool saveRootTestFile(void (*publishLine)(const char *line)) {
    if (sd.exists("/SD_TEST.TXT")) {
        sd.remove("/SD_TEST.TXT");
    }

    FsFile file;
    if (!file.open("/SD_TEST.TXT", O_WRONLY | O_CREAT | O_TRUNC)) {
        publishSdUsbOnly("[SD] file open failed: /SD_TEST.TXT");
        publishIfNeeded(publishLine, "ERR,SD_TEST_WRITE,OPEN_FAILED");
        sdCardReady = false;
        return false;
    }

    publishSdUsbOnly("[SD] file open success: /SD_TEST.TXT");
    file.println("STM32 SD test write");
    file.println("This file proves the SD card can accept writes.");
    const uint32_t bytesWritten = static_cast<uint32_t>(file.position());

    char writeLine[80];
    snprintf(writeLine, sizeof(writeLine), "[SD] file write bytes=%lu", static_cast<unsigned long>(bytesWritten));
    publishIfNeeded(publishLine, writeLine);
    file.close();

    char line[96];
    snprintf(line, sizeof(line), "ACK,SD_TEST_WRITE,DONE,%lu", static_cast<unsigned long>(bytesWritten));
    publishIfNeeded(publishLine, line);
    return true;
}

bool listRootDirectory(void (*publishLine)(const char *line)) {
    FsFile root = sd.open("/");
    if (!root) {
        publishIfNeeded(publishLine, "ERR,SD_LIST,OPEN_FAILED");
        sdCardReady = false;
        return false;
    }

    publishIfNeeded(publishLine, "SD_LIST,START");

    FsFile entry = root.openNextFile();
    while (entry) {
        char line[128];
        char entryName[40];
        entry.getName(entryName, sizeof(entryName));
        snprintf(line, sizeof(line), "SD_FILE,%s,%lu", entryName, static_cast<unsigned long>(entry.size()));
        publishIfNeeded(publishLine, line);
        entry.close();
        entry = root.openNextFile();
    }

    root.close();
    publishIfNeeded(publishLine, "ACK,SD_LIST,DONE");
    return true;
}

}  // namespace

bool pendingSaveMap = false;
bool sdCardReady = false;
uint32_t lastSdInitAttemptMs = 0U;
static const uint32_t SD_INIT_RETRY_INTERVAL_MS = 5000U;

bool mapStorageInit() {
    if (sdCardReady) {
        return true;
    }

    // Rate limit SD init retry to once per 5 seconds to prevent loop starvation
    const uint32_t now = millis();
    if (now - lastSdInitAttemptMs < SD_INIT_RETRY_INTERVAL_MS) {
        return false;  // Too soon, skip this attempt
    }
    lastSdInitAttemptMs = now;

    sdInitAttempted = true;
    SPI.setSCLK(PB13);
    SPI.setMISO(PB14);
    SPI.setMOSI(PB15);
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(SD_CS_PIN, HIGH);
    SPI.begin();

    SdSpiConfig config(SD_CS_PIN, DEDICATED_SPI, SD_SCK_MHZ(kSdSpiMHz), &SPI);
    if (!sd.begin(config)) {
        sdCardReady = false;
        printCardDiagnostics();
        return false;
    }

    sdCardReady = true;
    saveSequence = scanNextMapSequence();

    return true;
}

bool mapStorageIsReady() {
    return sdCardReady;
}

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
    void (*publishLine)(const char *line)) {
    if (pendingSaveMap || saveInProgress) {
        publishSdUsbOnly("[MAP_SAVE] request ignored: busy");
        publishSdStatus(publishLine, "BUSY", "Save already in progress");
        publishIfNeeded(publishLine, "ERR,SAVE_MAP,SAVE_BUSY");
        return false;
    }

    if (grid == nullptr || gridW == 0U || gridH == 0U) {
        publishSdUsbOnly("[MAP_SAVE] request rejected: no map data");
        publishSdStatus(publishLine, "FAILED", "NO_MAP_DATA");
        publishIfNeeded(publishLine, "ERR,SAVE_MAP,NO_MAP_DATA");
        return false;
    }

    const uint32_t cellCount = static_cast<uint32_t>(gridW) * static_cast<uint32_t>(gridH);
    if (cellCount > kSnapshotCellCount) {
        publishSdUsbOnly("[MAP_SAVE] request rejected: invalid grid size");
        publishSdStatus(publishLine, "FAILED", "INVALID_GRID_SIZE");
        publishIfNeeded(publishLine, "ERR,SAVE_MAP,INVALID_GRID_SIZE");
        return false;
    }

    pendingGridWidth = gridW;
    pendingGridHeight = gridH;
    pendingCellSizeM = cellSizeM;
    pendingOriginXM = originXM;
    pendingOriginYM = originYM;
    pendingPoseXM = poseXM;
    pendingPoseYM = poseYM;
    pendingYawDeg = yawDeg;
    pendingOccupiedCount = 0U;
    pendingFreeCount = 0U;
    pendingUnknownCount = 0U;

    for (uint32_t i = 0U; i < cellCount; ++i) {
        const uint8_t normalized = normalizeCellValue(grid[i]);
        pendingGridSnapshot[i] = normalized;
        if (normalized == 0U) {
            ++pendingOccupiedCount;
        } else if (normalized == 255U) {
            ++pendingFreeCount;
        } else {
            ++pendingUnknownCount;
        }
    }

    for (uint32_t i = cellCount; i < kSnapshotCellCount; ++i) {
        pendingGridSnapshot[i] = 128U;
    }

    if (mappingModeName != nullptr && mappingModeName[0] != '\0') {
        snprintf(pendingMappingMode, sizeof(pendingMappingMode), "%s", mappingModeName);
    } else {
        snprintf(pendingMappingMode, sizeof(pendingMappingMode), "%s", "UNKNOWN");
    }

    if (saveSequence == 0U) {
        saveSequence = 1U;
    }
    formatMapBaseName(pendingBaseName, sizeof(pendingBaseName), saveSequence);
    pendingSnapshotValid = true;
    pendingSaveMap = true;

    char queueLine[96];
    snprintf(queueLine, sizeof(queueLine), "ACK,SAVE_MAP,QUEUED,%s", pendingBaseName);
    publishIfNeeded(publishLine, queueLine);
    publishSdStatus(publishLine, "SAVING", "Save request queued", pendingBaseName);
    return true;
}

void mapStorageProcessPendingSave(void (*publishLine)(const char *line)) {
    if (!pendingSaveMap && !saveInProgress) {
        return;
    }

    if (savePhase == SAVE_PHASE_IDLE) {
        if (!pendingSnapshotValid) {
            pendingSaveMap = false;
            publishSdStatus(publishLine, "FAILED", "NO_MAP_DATA");
            publishIfNeeded(publishLine, "ERR,SAVE_MAP,NO_MAP_DATA");
            return;
        }

        const uint32_t now = millis();
        if (lastSaveCompleteMs != 0U && (now - lastSaveCompleteMs) < SD_MIN_SAVE_INTERVAL_MS) {
            publishSdStatus(publishLine, "BUSY", "Save throttled");
            return;
        }

        if (!sdCardReady && !mapStorageInit()) {
            publishSdStatus(publishLine, "FAILED", "SD_NOT_DETECTED");
            pendingSaveMap = false;
            pendingSnapshotValid = false;
            return;
        }

        publishSdStatus(publishLine, "SAVING", "Writing map files");
        beginActiveSave();
    }

    (void)writeSaveStep(publishLine);
}

bool mapStorageTestWrite(void (*publishLine)(const char *line)) {
    if (!sdCardReady && !mapStorageInit()) {
        publishSdUsbOnly("[SD] init failed before test write");
        publishIfNeeded(publishLine, "ERR,SD_TEST_WRITE,MOUNT_FAILED");
        return false;
    }

    return saveRootTestFile(publishLine);
}

bool mapStorageListRoot(void (*publishLine)(const char *line)) {
    if (!sdCardReady && !mapStorageInit()) {
        publishSdUsbOnly("[SD] init failed before list");
        publishIfNeeded(publishLine, "ERR,SD_LIST,MOUNT_FAILED");
        return false;
    }

    return listRootDirectory(publishLine);
}

void mapStorageProcessAutoSave(
    const uint8_t *grid,
    uint16_t gridW,
    uint16_t gridH,
    float cellSizeM,
    float originXM,
    float originYM,
    void (*publishLine)(const char *line)) {
#if AUTO_SAVE_MAP
    if (grid == nullptr || !sdCardReady) {
        return;
    }

    const uint32_t now = millis();
    if ((now - lastAutoSaveMs) < MAP_AUTOSAVE_INTERVAL_MS) {
        return;
    }

    lastAutoSaveMs = now;
    ++autoSaveCounter;
    (void)autoSaveCounter;
    (void)mapStorageRequestSave(
        grid,
        gridW,
        gridH,
        cellSizeM,
        originXM,
        originYM,
        0.0f,
        0.0f,
        0.0f,
        "AUTO",
        publishLine);
#else
    (void)grid;
    (void)gridW;
    (void)gridH;
    (void)cellSizeM;
    (void)originXM;
    (void)originYM;
    (void)publishLine;
#endif
}

bool mapStorageIsSaveActive() {
    return saveInProgress;
}

uint32_t mapStorageGetChunksWritten() {
    return saveChunkCount;
}

uint32_t mapStorageGetMaxChunkUs() {
    return saveChunkMaxUs;
}

uint32_t mapStorageGetAvgChunkUs() {
    return (saveChunkCount > 0U) ? (saveChunkTimeAccumUs / saveChunkCount) : 0U;
}
