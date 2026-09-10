/* Portable worker-thread primitives for the vector-environment pool.
 *
 * The pool (src/vec_env.c) coordinates one dispatcher with N-1 background
 * threads through two monotonic counters: a generation counter the
 * dispatcher bumps to publish a job, and a completion counter the workers
 * bump when done. Both sides sleep until the counter they watch changes.
 *
 * Backend: Linux futexes (zero overhead while uncontended, exactly the
 * previous behavior); condition variables everywhere else (Windows native
 * CONDITION_VARIABLE, pthreads on other POSIX). The wake side holds the
 * mutex while signalling so a wake can never slip between a waiter's
 * predicate check and its sleep. Threads are pthreads on POSIX
 * (including MinGW-w64 winpthreads) and native threads on MSVC Windows.
 *
 * tmnf_notify_wait_for_change mirrors futex WAIT_PRIVATE/EAGAIN: it
 * returns immediately when the counter already differs from expected and
 * restarts after spurious wakeups internally. tmnf_notify_wake mirrors
 * futex WAKE: count <= 1 wakes one waiter, anything larger wakes all.
 */
#ifndef TMNF_THREAD_H
#define TMNF_THREAD_H

#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#if defined(_WIN32) && !defined(__MINGW32__)
typedef HANDLE tmnf_thread_t;
#else
#include <pthread.h>
typedef pthread_t tmnf_thread_t;
#endif

typedef void *(*tmnf_thread_fn)(void *argument);

/* 0 on success, -1 on failure. The join also releases the thread's
 * resources (CloseHandle on Windows); the handle must not be reused. */
int tmnf_thread_create(tmnf_thread_t *out, tmnf_thread_fn fn, void *argument);
int tmnf_thread_join(tmnf_thread_t thread);

#if defined(__linux__)
typedef struct {
	int reserved;
} tmnf_notify_t;
#elif defined(_WIN32)
typedef struct {
	CRITICAL_SECTION mutex;
	CONDITION_VARIABLE cond;
} tmnf_notify_t;
#else
typedef struct {
	pthread_mutex_t mutex;
	pthread_cond_t cond;
} tmnf_notify_t;
#endif

/* Both return 0 on success and abort the process on failure: a broken
 * mutex/condvar means the threading runtime itself is unusable. */
int tmnf_notify_init(tmnf_notify_t *notify);
int tmnf_notify_destroy(tmnf_notify_t *notify);
void tmnf_notify_wait_for_change(
	tmnf_notify_t *notify, _Atomic uint32_t *counter, uint32_t expected);
/* The counter is the futex address on Linux and is unused elsewhere. */
void tmnf_notify_wake(
	tmnf_notify_t *notify, _Atomic uint32_t *counter, int count);

#ifdef __cplusplus
}
#endif

#endif /* TMNF_THREAD_H */
