#ifndef TMNF_GUI_GBX_MAP_H
#define TMNF_GUI_GBX_MAP_H

#include <stddef.h>
#include <stdint.h>

#include "gm.h"
#include "track.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	TmnfTrack *track;
	char vehicle_path[1024];
	GmIso4 spawn;
	char map_name[192];
	uint32_t block_count;
	uint32_t face_count;
} GbxMap;

/* Loads a TrackMania GBX map (TMNF .Challenge.Gbx or TM2020 .Map.Gbx)
 * without requiring a game installation. The map's blocks are converted
 * into a collision/visual track snapshot in `asset_dir` using a built-in
 * set of block shapes, and a matching copy of the synthetic vehicle
 * snapshot is written next to it. Returns 1 on success and 0 on failure
 * with a short diagnostic in error_buffer. */
int GbxMap_Load(
	const char *map_path,
	const char *asset_dir,
	const char *base_vehicle_path,
	GbxMap *out,
	char *error_buffer,
	size_t error_buffer_size);

/* Destroys the loaded track. The cached snapshot files remain in asset_dir. */
void GbxMap_Unload(GbxMap *map);

#ifdef __cplusplus
}
#endif

#endif
