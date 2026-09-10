#include "tmnf_thread.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>

static void thread_fail(const char *message)
{
	fprintf(stderr, "tmnf thread: %s\n", message);
	abort();
}

#if defined(_WIN32) && !defined(__MINGW32__)

typedef struct {
	tmnf_thread_fn fn;
	void *argument;
} TmnfThreadStart;

static DWORD WINAPI tmnf_thread_entry(LPVOID parameter)
{
	TmnfThreadStart *start = (TmnfThreadStart *)parameter;
	tmnf_thread_fn fn = start->fn;
	void *argument = start->argument;
	free(start);
	fn(argument);
	return 0;
}

int tmnf_thread_create(tmnf_thread_t *out, tmnf_thread_fn fn, void *argument)
{
	TmnfThreadStart *start = (TmnfThreadStart *)malloc(sizeof(*start));
	if (start == NULL)
		return -1;
	start->fn = fn;
	start->argument = argument;
	HANDLE handle = CreateThread(NULL, 0, tmnf_thread_entry, start, 0, NULL);
	if (handle == NULL) {
		free(start);
		return -1;
	}
	*out = handle;
	return 0;
}

int tmnf_thread_join(tmnf_thread_t thread)
{
	if (WaitForSingleObject(thread, INFINITE) != WAIT_OBJECT_0)
		return -1;
	if (!CloseHandle(thread))
		return -1;
	return 0;
}

#else

int tmnf_thread_create(tmnf_thread_t *out, tmnf_thread_fn fn, void *argument)
{
	if (pthread_create(out, NULL, fn, argument) != 0)
		return -1;
	return 0;
}

int tmnf_thread_join(tmnf_thread_t thread)
{
	if (pthread_join(thread, NULL) != 0)
		return -1;
	return 0;
}

#endif

#if defined(__linux__)

#include <errno.h>
#include <linux/futex.h>
#include <sys/syscall.h>
#include <unistd.h>

int tmnf_notify_init(tmnf_notify_t *notify)
{
	(void)notify;
	return 0;
}

int tmnf_notify_destroy(tmnf_notify_t *notify)
{
	(void)notify;
	return 0;
}

void tmnf_notify_wait_for_change(
	tmnf_notify_t *notify, _Atomic uint32_t *counter, uint32_t expected)
{
	(void)notify;
	for (;;) {
		int result = (int)syscall(
			SYS_futex, (uint32_t *)counter,
			FUTEX_WAIT_PRIVATE, expected, NULL, NULL, 0);
		if (result == 0 || errno == EAGAIN)
			return;
		if (errno != EINTR)
			thread_fail("futex wait failed");
	}
}

void tmnf_notify_wake(
	tmnf_notify_t *notify, _Atomic uint32_t *counter, int count)
{
	(void)notify;
	if (syscall(
			SYS_futex, (uint32_t *)counter,
			FUTEX_WAKE_PRIVATE, count, NULL, NULL, 0) < 0) {
		thread_fail("futex wake failed");
	}
}

#elif defined(_WIN32)

int tmnf_notify_init(tmnf_notify_t *notify)
{
	InitializeCriticalSection(&notify->mutex);
	InitializeConditionVariable(&notify->cond);
	return 0;
}

int tmnf_notify_destroy(tmnf_notify_t *notify)
{
	DeleteCriticalSection(&notify->mutex);
	return 0;
}

void tmnf_notify_wait_for_change(
	tmnf_notify_t *notify, _Atomic uint32_t *counter, uint32_t expected)
{
	EnterCriticalSection(&notify->mutex);
	while (atomic_load_explicit(counter, memory_order_acquire) == expected) {
		if (!SleepConditionVariableCS(
				&notify->cond, &notify->mutex, INFINITE)) {
			LeaveCriticalSection(&notify->mutex);
			thread_fail("condition wait failed");
		}
	}
	LeaveCriticalSection(&notify->mutex);
}

void tmnf_notify_wake(
	tmnf_notify_t *notify, _Atomic uint32_t *counter, int count)
{
	(void)counter;
	/* Hold the mutex while signalling: the counter update that precedes
	 * this call is outside the mutex, so an unlocked wake could slip
	 * between a waiter's predicate check and its sleep and be lost. */
	EnterCriticalSection(&notify->mutex);
	if (count <= 1)
		WakeConditionVariable(&notify->cond);
	else
		WakeAllConditionVariable(&notify->cond);
	LeaveCriticalSection(&notify->mutex);
}

#else

int tmnf_notify_init(tmnf_notify_t *notify)
{
	if (pthread_mutex_init(&notify->mutex, NULL) != 0)
		return -1;
	if (pthread_cond_init(&notify->cond, NULL) != 0) {
		pthread_mutex_destroy(&notify->mutex);
		return -1;
	}
	return 0;
}

int tmnf_notify_destroy(tmnf_notify_t *notify)
{
	if (pthread_cond_destroy(&notify->cond) != 0)
		return -1;
	if (pthread_mutex_destroy(&notify->mutex) != 0)
		return -1;
	return 0;
}

void tmnf_notify_wait_for_change(
	tmnf_notify_t *notify, _Atomic uint32_t *counter, uint32_t expected)
{
	if (pthread_mutex_lock(&notify->mutex) != 0)
		thread_fail("condition wait failed");
	while (atomic_load_explicit(counter, memory_order_acquire) == expected) {
		if (pthread_cond_wait(&notify->cond, &notify->mutex) != 0) {
			pthread_mutex_unlock(&notify->mutex);
			thread_fail("condition wait failed");
		}
	}
	if (pthread_mutex_unlock(&notify->mutex) != 0)
		thread_fail("condition wait failed");
}

void tmnf_notify_wake(
	tmnf_notify_t *notify, _Atomic uint32_t *counter, int count)
{
	(void)counter;
	/* See the Windows backend: wake under the mutex so no wake is lost. */
	if (pthread_mutex_lock(&notify->mutex) != 0)
		thread_fail("condition wake failed");
	if (count <= 1)
		pthread_cond_signal(&notify->cond);
	else
		pthread_cond_broadcast(&notify->cond);
	if (pthread_mutex_unlock(&notify->mutex) != 0)
		thread_fail("condition wake failed");
}

#endif
