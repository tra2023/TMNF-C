#ifndef TMNF_GUI_SYNTHETIC_ASSETS_H
#define TMNF_GUI_SYNTHETIC_ASSETS_H

#include <stddef.h>
#include <stdint.h>

#include "gm.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SYNTHETIC_ASSET_PATH_CAPACITY 1024

/* Height of the car origin above the ground at rest: wheel source y minus
 * rest suspension absorb minus rolling radius, plus a small drop margin. */
#define SYNTHETIC_VEHICLE_SPAWN_CLEARANCE 0.22f

/* Collision meshes all map to physical material 0 (Concrete); the face
 * material index is kept as a visual palette slot. */
enum {
	SYNTHETIC_MAT_FLOOR = 0,
	SYNTHETIC_MAT_WALL = 1,
	SYNTHETIC_MAT_RAMP = 2,
	SYNTHETIC_MAT_START_PAD = 3,
	SYNTHETIC_MAT_MARKER = 4,
	SYNTHETIC_MAT_COUNT = 5,
};

typedef struct {
	int floor_grid_cells;
	float floor_cell_size;
	float arena_half_extent;
	float wall_outer_extent;
	float wall_height;
	float start_pad_half_x;
	float start_pad_half_z;
	float start_pad_center_z;
	float start_pad_y;
	float ramp_inner_x;
	float ramp_outer_x;
	float ramp_z0;
	float ramp_z1;
	float ramp_height;
	float marker_positions[4][2];
	float marker_half_extent;
	float marker_height;
	float spawn_y;
	float spawn_z;
} SyntheticTrackLayout;

typedef struct {
	float wheel_radius;
	float suspension_rest;
	float wheel_x[4];
	float wheel_z[4];
	float body_center_x[4];
	float body_center_y;
	float body_center_z[4];
	float body_radius_x;
	float body_radius_y;
	float body_radius_z;
	float collision_root_half_x;
	float collision_root_half_y;
	float collision_root_half_z;
} SyntheticVehicleMetrics;

typedef struct {
	char directory[SYNTHETIC_ASSET_PATH_CAPACITY];
	char track_path[SYNTHETIC_ASSET_PATH_CAPACITY];
	char vehicle_path[SYNTHETIC_ASSET_PATH_CAPACITY];
	uint8_t track_sha256[32];
} SyntheticAssets;

/* Creates the asset directory (when needed) and the deterministic track and
 * vehicle snapshots. Returns 1 on success and 0 on failure, with a short
 * diagnostic in error_buffer. */
int SyntheticAssets_Ensure(
	SyntheticAssets *assets, char *error_buffer, size_t error_buffer_size);

/* Shared dimensions keep render-only geometry aligned with generated assets. */
const SyntheticTrackLayout *SyntheticAssets_GetTrackLayout(void);
const SyntheticVehicleMetrics *SyntheticAssets_GetVehicleMetrics(void);

/* Initial car spawn transform on the start pad, facing +Z. */
void SyntheticAssets_GetSpawnIso(GmIso4 *iso);

#ifdef __cplusplus
}
#endif

#endif
