/* Portable private file mapping for the immutable snapshot loaders.
 *
 * The track and route loaders need a private writable copy of the snapshot
 * file: on-disk relative offsets are fixed up to native pointers, then the
 * whole region is hardened read-only and shared between worlds.
 *
 * POSIX (Linux, macOS, MSYS/Cygwin): open + fstat + mmap(MAP_PRIVATE).
 * Windows (MSVC, MinGW-w64, which has no sys/mman.h): VirtualAlloc + fread.
 * The Windows region is page aligned so it can be hardened read-only with
 * VirtualProtect exactly like the mmap path. Always open in binary mode:
 * text mode would corrupt snapshots at 0x1A on Windows.
 *
 * Return convention for tmnf_mapfile_load is one of the
 * TMNF_MAPFILE_* codes below so the caller keeps its context-specific
 * diagnostics; the other two return 0 on success, -1 on failure.
 */
#ifndef TMNF_MAPFILE_H
#define TMNF_MAPFILE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
	TMNF_MAPFILE_OK = 0,
	TMNF_MAPFILE_OPEN_FAILED = 1,
	TMNF_MAPFILE_SIZE_INVALID = 2,
	TMNF_MAPFILE_MAP_FAILED = 3,
};

int tmnf_mapfile_load(
	const char *path, size_t min_size, uint8_t **out_base,
	size_t *out_size);
int tmnf_mapfile_protect_readonly(void *base, size_t size);
int tmnf_mapfile_unload(void *base, size_t size);

#ifdef __cplusplus
}
#endif

#endif /* TMNF_MAPFILE_H */
