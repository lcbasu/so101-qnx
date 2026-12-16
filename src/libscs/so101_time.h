/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Clock helpers. CLOCK_MONOTONIC is system-wide, so it survives a driver
 * restart (not a reboot): that is what makes a saved state's age meaningful. */
#ifndef SO101_TIME_H
#define SO101_TIME_H

#include <stdint.h>
#include <time.h>

#define SO101_NSEC_PER_USEC 1000ull
#define SO101_NSEC_PER_MSEC 1000000ull
#define SO101_NSEC_PER_SEC 1000000000ull
#define SO101_USEC_PER_MSEC 1000ull
#define SO101_USEC_PER_SEC 1000000ull

static inline uint64_t so101_clock_ns(clockid_t clock)
{
	struct timespec ts;
	if (clock_gettime(clock, &ts) != 0)
		return 0;
	return (uint64_t)ts.tv_sec * SO101_NSEC_PER_SEC + (uint64_t)ts.tv_nsec;
}

static inline uint64_t so101_mono_ns(void)
{
	return so101_clock_ns(CLOCK_MONOTONIC);
}

static inline uint64_t so101_mono_us(void)
{
	return so101_mono_ns() / SO101_NSEC_PER_USEC;
}

/* Wall clock in ms since the epoch, for event timestamps people read. */
static inline uint64_t so101_wall_ms(void)
{
	return so101_clock_ns(CLOCK_REALTIME) / SO101_NSEC_PER_MSEC;
}

#endif /* SO101_TIME_H */
