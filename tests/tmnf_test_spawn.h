/* Windows abort-test helper for the fork()-based harnesses.
 *
 * POSIX harnesses isolate an expected abort (SIGABRT) with fork(): the
 * child shares the parent's in-memory fixtures, so any setup works
 * unchanged. Windows has no fork, so the Windows branch of each harness
 * re-executes its own binary with a "--tmnf-child <case> ..." subcommand
 * that rebuilds the case from argv (paths plus a case id) and must abort.
 *
 * Convention: the re-executed child returns 0 only when it unexpectedly
 * survives; abort()/assert/crash all terminate with a nonzero status, so
 * the parent treats any nonzero exit as "aborted as expected".
 *
 * POSIX builds do not use this header; their fork() paths are untouched.
 */
#ifndef TMNF_TEST_SPAWN_H
#define TMNF_TEST_SPAWN_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Subcommand marker every ported harness dispatches on at the top of
 * main():  prog --tmnf-child <case> [args...] */
#define TMNF_TEST_CHILD_ARG "--tmnf-child"

/* Spawn the current executable with the given already-quoted argument
 * string appended, wait for it, and return 1 when it terminated
 * abnormally (any nonzero exit), 0 when it exited 0. Aborts the caller
 * with a message when spawning or waiting fails. */
static int tmnf_test_spawn_aborted(const char *arguments)
{
	char executable[MAX_PATH];
	char *command;
	size_t capacity;
	STARTUPINFOA startup;
	PROCESS_INFORMATION child;
	DWORD status;

	if (GetModuleFileNameA(NULL, executable, sizeof(executable)) == 0 ||
		GetModuleFileNameA(NULL, executable, sizeof(executable)) >=
			sizeof(executable)) {
		fprintf(stderr, "tmnf test spawn: cannot find own executable\n");
		exit(2);
	}
	capacity = strlen(executable) + strlen(arguments) + 4;
	command = (char *)malloc(capacity);
	if (command == NULL) {
		fprintf(stderr, "tmnf test spawn: out of memory\n");
		exit(2);
	}
	snprintf(command, capacity, "\"%s\" %s", executable, arguments);

	memset(&startup, 0, sizeof(startup));
	startup.cb = sizeof(startup);
	memset(&child, 0, sizeof(child));
	if (!CreateProcessA(
			NULL, command, NULL, NULL, FALSE, 0, NULL, NULL,
			&startup, &child)) {
		fprintf(
			stderr, "tmnf test spawn: CreateProcess failed (%lu)\n",
			(unsigned long)GetLastError());
		free(command);
		exit(2);
	}
	free(command);
	CloseHandle(child.hThread);
	if (WaitForSingleObject(child.hProcess, INFINITE) != WAIT_OBJECT_0) {
		fprintf(stderr, "tmnf test spawn: wait failed\n");
		CloseHandle(child.hProcess);
		exit(2);
	}
	if (!GetExitCodeProcess(child.hProcess, &status)) {
		fprintf(stderr, "tmnf test spawn: exit code unreadable\n");
		CloseHandle(child.hProcess);
		exit(2);
	}
	CloseHandle(child.hProcess);
	return status != 0;
}

/* Silence expected-abort noise the way the POSIX branches redirect the
 * child stderr to /dev/null. */
static void tmnf_test_silence_stderr(void)
{
	if (freopen("NUL", "w", stderr) == NULL) {
		fprintf(stderr, "tmnf test spawn: cannot silence stderr\n");
		exit(2);
	}
}

#ifdef __cplusplus
}
#endif

#endif /* TMNF_TEST_SPAWN_H */
