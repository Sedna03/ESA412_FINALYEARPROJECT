#pragma once

#include <stdint.h>

// Canonical internal log-odds occupancy constants
static constexpr int8_t GRID_LOG_UNKNOWN = 0;
static constexpr int8_t GRID_LOG_FREE_UPDATE = -1;
static constexpr int8_t GRID_LOG_OCC_UPDATE = 5;
static constexpr int8_t GRID_LOG_MIN = -20;
static constexpr int8_t GRID_LOG_MAX = 20;
static constexpr int8_t GRID_LOG_FREE_THRESHOLD = -5;
static constexpr int8_t GRID_LOG_OCC_THRESHOLD = 2;

// Helper to clamp occupancy log-odds values
static inline int8_t ClampGridLogOdds(int16_t value) {
	if (value < GRID_LOG_MIN) {
		return GRID_LOG_MIN;
	}
	if (value > GRID_LOG_MAX) {
		return GRID_LOG_MAX;
	}
	return static_cast<int8_t>(value);
}

// Convert log-odds to categorical value: 0 unknown, 1 free, 2 occupied
static inline uint8_t GridLogOddsToCategory(int8_t value) {
	if (value >= GRID_LOG_OCC_THRESHOLD) {
		return 2U;
	}
	if (value <= GRID_LOG_FREE_THRESHOLD) {
		return 1U;
	}
	return 0U;
}

// Convert log-odds to 0..255 value for PGM export
static inline uint8_t GridLogOddsToPgm(int8_t value) {
	if (value >= GRID_LOG_OCC_THRESHOLD) {
		return 0U; // occupied (black)
	}
	if (value <= GRID_LOG_FREE_THRESHOLD) {
		return 255U; // free (white)
	}
	return 128U; // unknown (gray)
}
