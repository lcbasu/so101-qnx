/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Shared bits of the QNX header stand-ins (see README). */
#ifndef NTO_STUB_H
#define NTO_STUB_H

#include <pthread.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <time.h>

#ifndef EOK
#define EOK 0
#endif

typedef struct iovec iov_t;
#define SETIOV(_iov, _addr, _len) \
	((_iov)->iov_base = (void *)(_addr), (_iov)->iov_len = (_len))

struct _msg_info {
	uint32_t nd;
	uint32_t srcnd;
	pid_t pid;
	int32_t tid;
	int32_t chid;
	int32_t scoid;
	int32_t coid;
	int16_t priority;
	int16_t flags;
	size_t msglen;
	size_t srcmsglen;
	size_t dstmsglen;
};

struct _client_info;

#if defined(__APPLE__)
/* POSIX timers and condattr clocks are QNX (and Linux) features that
 * macOS lacks; declare them so the driver still type-checks there. */
typedef void *timer_t;
struct itimerspec {
	struct timespec it_interval;
	struct timespec it_value;
};
int timer_create(clockid_t clock, struct sigevent *ev, timer_t *timer);
int timer_settime(timer_t timer, int flags, const struct itimerspec *value,
		  struct itimerspec *ovalue);
int pthread_condattr_setclock(pthread_condattr_t *attr, clockid_t clock);
/* macOS names only the calling thread; QNX takes (tid, name). */
int nto_stub_pthread_setname_np(pthread_t tid, const char *name);
#define pthread_setname_np(tid, name) nto_stub_pthread_setname_np(tid, name)
#endif

#endif /* NTO_STUB_H */
