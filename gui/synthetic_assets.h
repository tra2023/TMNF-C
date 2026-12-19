#ifndef TMNF_GUI_SYNTHETIC_ASSETS_H
#define TMNF_GUI_SYNTHETIC_ASSETS_H

#include <stddef.h>
#include <stdint.h>

#include "gm.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SYNTHETIC_ASSET_PATH_CAPACITY 1024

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

/* Initial car spawn transform on the start pad, facing +Z. */
void SyntheticAssets_GetSpawnIso(GmIso4 *iso);

#ifdef __cplusplus
}
#endif

#endif
