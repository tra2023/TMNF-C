#include "tmnf_mapfile.h"

#include <stdio.h>
#include <stdlib.h>

#if defined(_WIN32)
/* MinGW-w64 and MSVC both provide _fseeki64/_ftelli64; MinGW-w64 has no
 * sys/mman.h, so the POSIX path below cannot compile there. VirtualAlloc
 * keeps the region page aligned so VirtualProtect can harden it read-only
 * just like mprotect does on the mmap path. */
#include <windows.h>

int tmnf_mapfile_load(
	const char *path, size_t min_size, uint8_t **out_base,
	size_t *out_size)
{
	FILE *file = fopen(path, "rb");
	if (file == NULL)
		return TMNF_MAPFILE_OPEN_FAILED;
	if (_fseeki64(file, 0, SEEK_END) != 0) {
		fclose(file);
		return TMNF_MAPFILE_OPEN_FAILED;
	}
	__int64 size64 = _ftelli64(file);
	if (size64 < 0 || (unsigned __int64)size64 < min_size ||
		(unsigned __int64)size64 > (unsigned __int64)SIZE_MAX) {
		fclose(file);
		return TMNF_MAPFILE_SIZE_INVALID;
	}
	size_t size = (size_t)size64;
	if (_fseeki64(file, 0, SEEK_SET) != 0) {
		fclose(file);
		return TMNF_MAPFILE_OPEN_FAILED;
	}
	void *base = VirtualAlloc(
		NULL, size, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
	if (base == NULL) {
		fclose(file);
		return TMNF_MAPFILE_MAP_FAILED;
	}
	size_t read_size = fread(base, 1, size, file);
	fclose(file);
	if (read_size != size) {
		VirtualFree(base, 0, MEM_RELEASE);
		return TMNF_MAPFILE_MAP_FAILED;
	}
	*out_base = (uint8_t *)base;
	*out_size = size;
	return TMNF_MAPFILE_OK;
}

int tmnf_mapfile_protect_readonly(void *base, size_t size)
{
	DWORD previous;
	if (!VirtualProtect(base, size, PAGE_READONLY, &previous))
		return -1;
	return 0;
}

int tmnf_mapfile_unload(void *base, size_t size)
{
	(void)size;
	if (!VirtualFree(base, 0, MEM_RELEASE))
		return -1;
	return 0;
}

#else
/* POSIX path: unchanged semantics from the original open/fstat/mmap
 * loaders (private writable mapping, descriptor closed immediately). */
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

int tmnf_mapfile_load(
	const char *path, size_t min_size, uint8_t **out_base,
	size_t *out_size)
{
	int fd = open(path, O_RDONLY);
	if (fd < 0)
		return TMNF_MAPFILE_OPEN_FAILED;
	struct stat st;
	if (fstat(fd, &st) != 0 || st.st_size < (off_t)min_size ||
		(uintmax_t)st.st_size > (uintmax_t)SIZE_MAX) {
		close(fd);
		return TMNF_MAPFILE_SIZE_INVALID;
	}
	size_t size = (size_t)st.st_size;
	uint8_t *base = (uint8_t *)mmap(
		NULL, size, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd, 0);
	close(fd);
	if (base == MAP_FAILED)
		return TMNF_MAPFILE_MAP_FAILED;
	*out_base = base;
	*out_size = size;
	return TMNF_MAPFILE_OK;
}

int tmnf_mapfile_protect_readonly(void *base, size_t size)
{
	if (mprotect(base, size, PROT_READ) != 0)
		return -1;
	return 0;
}

int tmnf_mapfile_unload(void *base, size_t size)
{
	if (munmap(base, size) != 0)
		return -1;
	return 0;
}

#endif
