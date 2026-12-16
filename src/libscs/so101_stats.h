/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Timing of our own control loop: how late each cycle started against its
 * schedule, and how long each bus round trip took, over the last 5000 cycles
 * (10 s at 500 Hz). These are measurements of this driver only, never a
 * benchmark of QNX (licence 4.6(i)).
 */
#ifndef SO101_STATS_H
#define SO101_STATS_H

#include "so101_text.h"

#include <stdint.h>

#define SO101_STATS_WINDOW 5000u

struct so101_stats {
	int32_t err_ns[SO101_STATS_WINDOW]; /* start error, + is late */
	uint32_t rtt_us[SO101_STATS_WINDOW];
	uint32_t head;  /* next write */
	uint32_t count; /* valid entries, <= window */
	uint32_t missed;
};

void so101_stats_init(struct so101_stats *st);
void so101_stats_add(struct so101_stats *st, int64_t err_ns, uint32_t rtt_us);
/* A cycle started at least one whole period late: count the lost ticks. */
void so101_stats_missed(struct so101_stats *st, uint32_t ticks);

/* Summarise. scratch_err and scratch_rtt must hold SO101_STATS_WINDOW
 * entries each; sorting happens there, never in the live window. */
void so101_stats_summary(const struct so101_stats *st, uint32_t target_us,
			 uint32_t crc_err, int32_t *scratch_err,
			 uint32_t *scratch_rtt, struct so101_timing *out);

#endif /* SO101_STATS_H */
