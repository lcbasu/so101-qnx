/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The text formats of /dev/so101: what cat prints and what echo may write.
 * One owner for the contract the bridge and the console parse; every
 * function here is pure and unit-tested on the host.
 *
 *   <joint>/position  "2214\n"                              read
 *   <joint>/goal      "3010\n"                              read, write int
 *   <joint>/load      "18\n"   percent of max torque        read
 *   <joint>/temp      "32\n"   degrees C                    read
 *   <joint>/limits    "min 1024 max 3010 speed 1800/s accel 40\n"
 *   <joint>/torque    "on\n" | "off\n"
 *   <joint>/id        "3\n"
 *   status            one line of "key value" pairs, see so101_fmt_status
 *   timing            "key value" lines, see so101_fmt_timing
 *   events, clients   see so101_events.h and so101_fmt_client
 */
#ifndef SO101_TEXT_H
#define SO101_TEXT_H

#include "so101_ctl.h"
#include "so101_joint.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SO101_HIST_BINS 20
#define SO101_HIST_LO_US (-40)
#define SO101_HIST_BIN_US 4

/* Parse one integer, optionally surrounded by blanks and one trailing
 * newline. Rejects empty input, signs without digits, trailing junk and
 * values outside int32. Returns true on success. */
bool so101_parse_i32(const char *buf, size_t n, int32_t *out);

/* "on"/"off"/"1"/"0", with an optional trailing newline. */
bool so101_parse_torque(const char *buf, size_t n, bool *on);

/* Which keys a limits text carried. */
#define SO101_LIM_MIN 0x01u
#define SO101_LIM_MAX 0x02u
#define SO101_LIM_SPEED 0x04u
#define SO101_LIM_ACCEL 0x08u
#define SO101_LIM_REST 0x10u
#define SO101_LIM_HOLD 0x20u
#define SO101_LIM_NODE (SO101_LIM_MIN | SO101_LIM_MAX | SO101_LIM_SPEED | \
			SO101_LIM_ACCEL)
#define SO101_LIM_ALL (SO101_LIM_NODE | SO101_LIM_REST | SO101_LIM_HOLD)

/*
 * Parse "min N max N speed N[/s] accel N [rest N] [hold on|off]" in any
 * order into *lim, leaving keys that are absent untouched. *seen gets the
 * keys found. Returns NULL or a sentence naming the first problem (unknown
 * key, missing or bad number, repeated key). Does not range-check: callers
 * run so101_limits_check() on the result.
 */
const char *so101_parse_limits(const char *buf, size_t n,
			       struct so101_limits *lim, unsigned *seen);

/* Every formatter returns the length written (without the NUL), or -1 if
 * cap was too small (buf then holds an empty string). */
int so101_fmt_i32(char *buf, size_t cap, int32_t v);
int so101_fmt_limits(char *buf, size_t cap, const struct so101_limits *lim);
int so101_fmt_torque(char *buf, size_t cap, bool on);

/* Load register (0..1000 in 0.1 %, sign = direction) -> whole percent. */
int32_t so101_load_percent(int32_t load);

struct so101_status_view {
	unsigned joints_ok;
	unsigned joints;
	uint32_t period_us;
	uint32_t missed;
	uint32_t crc_err;
	uint32_t timeouts;
	uint32_t clients;
	uint64_t seq;
	enum so101_mode mode;
	uint32_t pid;
	uint64_t up_ms;
	uint32_t fault_mask; /* bit j: joint j not answering */
	uint8_t ids[SO101_NJOINT];
};

/* "joints 6/6 cycle 2000us missed 0 crc_err 0 timeouts 0 clients 2
 *  seq 18190 mode live pid 319510 up_ms 872000 fault none\n"
 * fault lists servo ids, comma-separated, or "none". */
int so101_fmt_status(char *buf, size_t cap, const struct so101_status_view *v);

struct so101_timing {
	uint32_t window_cycles;
	uint32_t target_us;
	uint32_t missed;
	uint32_t crc_err;
	double err_p50_us;
	double err_p99_us;
	double err_max_us;
	uint32_t rtt_p50_us;
	uint32_t rtt_p99_us;
	uint32_t hist[SO101_HIST_BINS];
};

/* One "key value" per line; hist is "hist c0 c1 ... c19". */
int so101_fmt_timing(char *buf, size_t cap, const struct so101_timing *t);

/* Parse what so101_fmt_timing wrote. Unknown keys are ignored so the
 * driver can add fields; a known key with a bad value is an error. Returns
 * NULL or a sentence naming the problem. */
const char *so101_parse_timing(const char *buf, size_t n,
			       struct so101_timing *t);

/* "<pid> <rights> <name>\n", rights is goals, all or read. */
int so101_fmt_client(char *buf, size_t cap, uint32_t pid, const char *rights,
		     const char *name);

#endif /* SO101_TEXT_H */
