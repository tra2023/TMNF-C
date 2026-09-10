/* Minimal dirent replacement for Windows (MSVC has no <dirent.h> and
 * some MinGW-w64 installations ship without it either).
 *
 * Covers exactly what the replay harnesses use: opendir, readdir with
 * d_name, closedir. Ordering is filesystem order, like readdir; the
 * harnesses filter by ".bin" suffix themselves. "." and ".." are
 * skipped, matching the harnesses' suffix filter outcome.
 *
 * POSIX builds keep the system <dirent.h>; include this header only on
 * Windows (see the replay harnesses).
 */
#ifndef TMNF_TEST_DIR_H
#define TMNF_TEST_DIR_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#ifdef __cplusplus
extern "C" {
#endif

struct TMNF_DIRENT {
	char d_name[MAX_PATH];
};

typedef struct {
	HANDLE handle;
	WIN32_FIND_DATAA entry;
	struct TMNF_DIRENT current;
	int first;
} TMNF_DIR;

static int tmnf_test_dirent_fill(TMNF_DIR *directory)
{
	const char *name = directory->entry.cFileName;
	if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0)
		return 0;
	strncpy(
		directory->current.d_name, name,
		sizeof(directory->current.d_name) - 1);
	directory->current.d_name[sizeof(directory->current.d_name) - 1] = '\0';
	return 1;
}

static TMNF_DIR *tmnf_test_opendir(const char *path)
{
	TMNF_DIR *directory = (TMNF_DIR *)calloc(1, sizeof(*directory));
	char pattern[MAX_PATH + 2];
	size_t length;
	if (directory == NULL)
		return NULL;
	length = strlen(path);
	if (length + 2 >= sizeof(pattern)) {
		free(directory);
		return NULL;
	}
	memcpy(pattern, path, length);
	pattern[length] = '\\';
	pattern[length + 1] = '*';
	pattern[length + 2] = '\0';
	directory->handle = FindFirstFileA(pattern, &directory->entry);
	if (directory->handle == INVALID_HANDLE_VALUE) {
		free(directory);
		return NULL;
	}
	directory->first = 1;
	return directory;
}

static struct TMNF_DIRENT *tmnf_test_readdir(TMNF_DIR *directory)
{
	if (directory == NULL)
		return NULL;
	for (;;) {
		if (!directory->first) {
			if (!FindNextFileA(
					directory->handle, &directory->entry)) {
				return NULL;
			}
		}
		directory->first = 0;
		if (tmnf_test_dirent_fill(directory))
			return &directory->current;
	}
}

static int tmnf_test_closedir(TMNF_DIR *directory)
{
	int result = 0;
	if (directory == NULL)
		return -1;
	if (!FindClose(directory->handle))
		result = -1;
	free(directory);
	return result;
}

#define dirent TMNF_DIRENT
#define DIR TMNF_DIR
#define opendir tmnf_test_opendir
#define readdir tmnf_test_readdir
#define closedir tmnf_test_closedir

#ifdef __cplusplus
}
#endif

#endif /* TMNF_TEST_DIR_H */
