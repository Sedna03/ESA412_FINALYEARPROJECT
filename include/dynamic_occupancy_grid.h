#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "pose2d.h"

#define MAP_SIZE_M 6.0f
#define MAP_RES_M 0.10f
#define GRID_W 60
#define GRID_H 60

#include "occupancy_encoding.h"

// ============================================================================
// PRIORITY C — Balanced free/occupied update weights
// ============================================================================
// Rationale: Previous values were -3/+8 (2.67:1 ratio favoring occupied).
// New values use -4/+6 (1.5:1) so free rays can more effectively clear
// weak false-occupied cells while real walls still accumulate.
#define GRID_FREE_UPDATE_NORMAL GRID_LOG_FREE_UPDATE
#define GRID_OCC_UPDATE_NORMAL GRID_LOG_OCC_UPDATE
#define GRID_FREE_UPDATE_WEAK -2
#define GRID_OCC_UPDATE_WEAK 2
#define GRID_MIN_VALUE GRID_LOG_MIN
#define GRID_MAX_VALUE GRID_LOG_MAX

#define TILT_WARN_DEG 5.0f
#define TILT_REJECT_DEG 8.0f

// ============================================================================
// PRIORITY A — Hit confirmation thresholds
// ============================================================================
// A cell becomes occupied on the first valid endpoint hit. Free rays and the
// speckle filter still remove mistakes, but sparse walls are no longer hidden.
#define HIT_CONFIRM_THRESHOLD  1
// Weak update applied before confirmation. This is deliberately strong enough
// to survive one nearby free ray, but still below the occupied threshold.
#define GRID_OCC_UPDATE_PENDING 2

// ============================================================================
// PRIORITY B — Speckle removal configuration
// ============================================================================
// Cells with confidence below this threshold AND no occupied neighbours
// in a 3x3 window are classified as speckle noise and reset to unknown.
// Only cells weakly occupied (not strongly confirmed) are removed.
#define SPECKLE_REMOVE_ENABLE     1
#define SPECKLE_MIN_OCC_VALUE     8   // only remove weak, unconfirmed cells
#define SPECKLE_MIN_NEIGHBOURS    1   // need at least this many occupied neighbours to survive

typedef enum ScanConfidence {
	SCAN_ACCEPTED = 0,
	SCAN_LOW_CONFIDENCE = 1,
	SCAN_REJECTED_TILT = 2,
} ScanConfidence;

typedef struct LidarPoint {
	float angle_rad;
	float distance_m;
	uint8_t valid;
} LidarPoint;

extern int8_t occ_grid[GRID_H][GRID_W];

// ============================================================================
// PRIORITY A — Hit confirmation grid (temporal noise filter)
// ============================================================================
// Each cell stores how many times it has been hit as an occupied endpoint.
// Free rays decay the counter. Only after HIT_CONFIRM_THRESHOLD hits does
// the full occupied update apply.
extern uint8_t hit_confirm_grid[GRID_H][GRID_W];

// ============================================================================
// PRIORITY D — Diagnostic counters
// ============================================================================
extern uint32_t grid_diag_confirmed_occ;    // endpoints that passed hit confirmation
extern uint32_t grid_diag_pending_occ;      // endpoints below confirmation threshold
extern uint32_t grid_diag_free_updates;     // free-ray cell updates
extern uint32_t grid_diag_speckles_removed; // isolated occupied cells removed
extern uint32_t grid_diag_update_us;        // last grid_update_scan duration (microseconds)

void grid_init(void);
void grid_clear(void);
void grid_update_scan(const LidarPoint *points, uint16_t count, const Pose2D *pose, ScanConfidence confidence);
void grid_update_cell(int gx, int gy, int delta);
bool world_to_grid(float x_m, float y_m, int *gx, int *gy);
void lidar_point_to_world(float distance_m, float angle_rad, const Pose2D *pose, float *xw, float *yw);
void grid_raytrace_free(int x0, int y0, int x1, int y1, int free_delta);
void grid_remove_speckles(void);
