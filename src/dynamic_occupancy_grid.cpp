#include "dynamic_occupancy_grid.h"

#include <Arduino.h>
#include <cmath>

#include "bresenham.h"

int8_t occ_grid[GRID_H][GRID_W];

// ============================================================================
// PRIORITY A — Hit confirmation grid
// ============================================================================
// Tracks how many times each cell has been hit as an occupied endpoint.
// Free-ray updates reset the counter to prevent stale noise from accumulating.
uint8_t hit_confirm_grid[GRID_H][GRID_W];

// ============================================================================
// PRIORITY D — Diagnostic counters (reset externally once per second)
// ============================================================================
uint32_t grid_diag_confirmed_occ = 0U;
uint32_t grid_diag_pending_occ = 0U;
uint32_t grid_diag_free_updates = 0U;
uint32_t grid_diag_speckles_removed = 0U;
uint32_t grid_diag_update_us = 0U;

namespace {
	struct RaytraceContext {
		int x1;
		int y1;
		int freeDelta;
	};

	static inline int clamp_int(int value, int minValue, int maxValue) {
		if (value < minValue) {
			return minValue;
		}
		if (value > maxValue) {
			return maxValue;
		}
		return value;
	}

	// Free-ray callback: clears cells and gently decays hit confirmation.
	// Adjacent beams can pass through a real endpoint cell, so a hard reset
	// made valid returns struggle to reach confirmation.
	static void mark_free_cell(int x, int y, void *userData) {
		const RaytraceContext *ctx = static_cast<const RaytraceContext *>(userData);
		if (ctx == nullptr) {
			return;
		}
		// Do not clear the endpoint cell (it will be marked occupied separately)
		if (x == ctx->x1 && y == ctx->y1) {
			return;
		}
		if (x >= 0 && x < GRID_W && y >= 0 && y < GRID_H) {
			const int8_t current = occ_grid[y][x];
			const int freeDelta = (current >= GRID_LOG_OCC_THRESHOLD) ? -1 : ctx->freeDelta;
			grid_update_cell(x, y, freeDelta);
			++grid_diag_free_updates;

			if (hit_confirm_grid[y][x] > 0U) {
				--hit_confirm_grid[y][x];
			}
		}
	}

	static bool point_in_map(int gx, int gy) {
		return gx >= 0 && gx < GRID_W && gy >= 0 && gy < GRID_H;
	}
}

void grid_init(void) {
	grid_clear();
}

void grid_clear(void) {
	for (int y = 0; y < GRID_H; ++y) {
		for (int x = 0; x < GRID_W; ++x) {
			occ_grid[y][x] = 0;
			hit_confirm_grid[y][x] = 0U;
		}
	}
	// Reset diagnostic counters on grid clear
	grid_diag_confirmed_occ = 0U;
	grid_diag_pending_occ = 0U;
	grid_diag_free_updates = 0U;
	grid_diag_speckles_removed = 0U;
	grid_diag_update_us = 0U;
}

void grid_update_cell(int gx, int gy, int delta) {
	if (!point_in_map(gx, gy)) {
		return;
	}

	int16_t value = static_cast<int16_t>(occ_grid[gy][gx]) + delta;
	occ_grid[gy][gx] = ClampGridLogOdds(value);
}

bool world_to_grid(float x_m, float y_m, int *gx, int *gy) {
	if (gx == nullptr || gy == nullptr) {
		return false;
	}

	const float halfMap = MAP_SIZE_M * 0.5f;
	const float gridX = (x_m + halfMap) / MAP_RES_M;
	const float gridY = (y_m + halfMap) / MAP_RES_M;
	const int cellX = static_cast<int>(floorf(gridX));
	const int cellY = static_cast<int>(floorf(gridY));
	if (!point_in_map(cellX, cellY)) {
		return false;
	}

	*gx = cellX;
	*gy = cellY;
	return true;
}

void lidar_point_to_world(float distance_m, float angle_rad, const Pose2D *pose, float *xw, float *yw) {
	if (pose == nullptr || xw == nullptr || yw == nullptr) {
		return;
	}

	const float localX = distance_m * cosf(angle_rad);
	const float localY = distance_m * sinf(angle_rad);
	const float cosYaw = cosf(pose->yaw_rad);
	const float sinYaw = sinf(pose->yaw_rad);
	*xw = pose->x_m + (localX * cosYaw) - (localY * sinYaw);
	*yw = pose->y_m + (localX * sinYaw) + (localY * cosYaw);
}

void grid_raytrace_free(int x0, int y0, int x1, int y1, int free_delta) {
	if (!point_in_map(x0, y0)) {
		return;
	}

	const RaytraceContext ctx{ x1, y1, free_delta };
	bresenham_line(x0, y0, x1, y1, mark_free_cell, const_cast<RaytraceContext *>(&ctx));
}

void grid_update_scan(const LidarPoint *points, uint16_t count, const Pose2D *pose, ScanConfidence confidence) {
	if (points == nullptr || pose == nullptr) {
		return;
	}
	if (confidence == SCAN_REJECTED_TILT) {
		return;
	}

	const uint32_t startUs = micros();

	int robotGx = 0;
	int robotGy = 0;
	if (!world_to_grid(pose->x_m, pose->y_m, &robotGx, &robotGy)) {
		robotGx = GRID_W / 2;
		robotGy = GRID_H / 2;
	}

	const int freeDelta = (confidence == SCAN_LOW_CONFIDENCE) ? GRID_FREE_UPDATE_WEAK : GRID_FREE_UPDATE_NORMAL;
	const int occDelta = (confidence == SCAN_LOW_CONFIDENCE) ? GRID_OCC_UPDATE_WEAK : GRID_OCC_UPDATE_NORMAL;

	for (uint16_t i = 0; i < count; ++i) {
		const LidarPoint &point = points[i];
		if (!point.valid) {
			continue;
		}
		if (!(point.distance_m > 0.12f) || !(point.distance_m <= 8.0f)) {
			continue;
		}
		if (!isfinite(point.distance_m) || !isfinite(point.angle_rad)) {
			continue;
		}

		float worldX = 0.0f;
		float worldY = 0.0f;
		lidar_point_to_world(point.distance_m, point.angle_rad, pose, &worldX, &worldY);

		int hitGx = 0;
		int hitGy = 0;
		if (!world_to_grid(worldX, worldY, &hitGx, &hitGy)) {
			const float halfMap = MAP_SIZE_M * 0.5f;
			const float clampedX = fmaxf(-halfMap, fminf(worldX, halfMap - MAP_RES_M));
			const float clampedY = fmaxf(-halfMap, fminf(worldY, halfMap - MAP_RES_M));
			(void)world_to_grid(clampedX, clampedY, &hitGx, &hitGy);
		}

		// Clear free-space along the ray, decaying hit confirmation counters.
		grid_raytrace_free(robotGx, robotGy, hitGx, hitGy, freeDelta);

		// ================================================================
		// PRIORITY A — Hit confirmation before occupied update
		// ================================================================
		// Increment the per-cell hit counter. If below threshold, apply
		// only a tiny pending update (+1) instead of the full occupied
		// delta. This prevents single-scan noise from immediately creating
		// strongly occupied cells.
		if (point_in_map(hitGx, hitGy)) {
			uint8_t hitCount = hit_confirm_grid[hitGy][hitGx];
			if (hitCount < 255U) {
				hit_confirm_grid[hitGy][hitGx] = hitCount + 1U;
			}

			if (hitCount + 1U >= HIT_CONFIRM_THRESHOLD) {
				// Confirmed: apply full occupied update
				grid_update_cell(hitGx, hitGy, occDelta);
				++grid_diag_confirmed_occ;
			} else {
				// Pending: apply weak nudge only
				grid_update_cell(hitGx, hitGy, GRID_OCC_UPDATE_PENDING);
				++grid_diag_pending_occ;
			}
		}
	}

	grid_diag_update_us = static_cast<uint32_t>(micros() - startUs);
}

// ============================================================================
// PRIORITY B — Speckle removal (isolated occupied cell cleanup)
// ============================================================================
// Scans the grid for weakly occupied cells (value > 0 but < SPECKLE_MIN_OCC_VALUE)
// that have fewer than SPECKLE_MIN_NEIGHBOURS occupied neighbours in a 3×3 window.
// These are classified as noise and reset to unknown (0).
// Called at a low rate (e.g., once per second) to avoid CPU cost.
void grid_remove_speckles(void) {
#if SPECKLE_REMOVE_ENABLE
	for (int y = 0; y < GRID_H; ++y) {
		for (int x = 0; x < GRID_W; ++x) {
			const int8_t cellValue = occ_grid[y][x];
			// Only consider weakly occupied cells (positive but below strong threshold)
			if (cellValue <= 0 || cellValue >= SPECKLE_MIN_OCC_VALUE) {
				continue;
			}

			// Count occupied neighbours in 3×3 window (excluding self)
			int occNeighbours = 0;
			for (int dy = -1; dy <= 1; ++dy) {
				for (int dx = -1; dx <= 1; ++dx) {
					if (dx == 0 && dy == 0) {
						continue;
					}
					const int nx = x + dx;
					const int ny = y + dy;
					if (nx >= 0 && nx < GRID_W && ny >= 0 && ny < GRID_H) {
						if (occ_grid[ny][nx] > 0) {
							++occNeighbours;
						}
					}
				}
			}

			// If too few occupied neighbours, classify as speckle noise
			if (occNeighbours < SPECKLE_MIN_NEIGHBOURS) {
				occ_grid[y][x] = 0;
				hit_confirm_grid[y][x] = 0U;
				++grid_diag_speckles_removed;
			}
		}
	}
#endif
}
