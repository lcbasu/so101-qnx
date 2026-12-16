/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "so101_stats.h"

#include <stdlib.h>
#include <string.h>

#define NS_PER_US 1000.0
#define P50 50u
#define P99 99u
#define PERCENT 100u

void so101_stats_init(struct so101_stats *st)
{
	memset(st, 0, sizeof *st);
}

void so101_stats_add(struct so101_stats *st, int64_t err_ns, uint32_t rtt_us)
{
	if (err_ns > INT32_MAX)
		err_ns = INT32_MAX;
	if (err_ns < INT32_MIN)
		err_ns = INT32_MIN;
	st->err_ns[st->head] = (int32_t)err_ns;
	st->rtt_us[st->head] = rtt_us;
	st->head = (st->head + 1) % SO101_STATS_WINDOW;
	if (st->count < SO101_STATS_WINDOW)
		st->count++;
}

void so101_stats_missed(struct so101_stats *st, uint32_t ticks)
{
	st->missed += ticks;
}

static int cmp_i32(const void *a, const void *b)
{
	int32_t x = *(const int32_t *)a, y = *(const int32_t *)b;
	return (x > y) - (x < y);
}

static int cmp_u32(const void *a, const void *b)
{
	uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
	return (x > y) - (x < y);
}

/* Nearest-rank percentile index into a sorted array of n > 0 values. */
static uint32_t rank(uint32_t n, uint32_t pct)
{
	uint32_t r = (n * pct + PERCENT - 1) / PERCENT;
	return r == 0 ? 0 : r - 1;
}

static unsigned bin_of(int32_t err_ns)
{
	double us = err_ns / NS_PER_US;
	double idx = (us - SO101_HIST_LO_US) / SO101_HIST_BIN_US;
	if (idx < 0)
		return 0;
	if (idx >= SO101_HIST_BINS)
		return SO101_HIST_BINS - 1;
	return (unsigned)idx;
}

void so101_stats_summary(const struct so101_stats *st, uint32_t target_us,
			 uint32_t crc_err, int32_t *scratch_err,
			 uint32_t *scratch_rtt, struct so101_timing *out)
{
	uint32_t n = st->count;

	memset(out, 0, sizeof *out);
	out->window_cycles = n;
	out->target_us = target_us;
	out->missed = st->missed;
	out->crc_err = crc_err;
	if (n == 0)
		return;
	/* The valid entries are the first n slots until the ring wraps, and
	 * all of them after; order does not matter for a sort. */
	memcpy(scratch_err, st->err_ns, n * sizeof *scratch_err);
	memcpy(scratch_rtt, st->rtt_us, n * sizeof *scratch_rtt);
	for (uint32_t i = 0; i < n; i++)
		out->hist[bin_of(scratch_err[i])]++;
	qsort(scratch_err, n, sizeof *scratch_err, cmp_i32);
	qsort(scratch_rtt, n, sizeof *scratch_rtt, cmp_u32);
	out->err_p50_us = scratch_err[rank(n, P50)] / NS_PER_US;
	out->err_p99_us = scratch_err[rank(n, P99)] / NS_PER_US;
	out->err_max_us = scratch_err[n - 1] / NS_PER_US;
	out->rtt_p50_us = scratch_rtt[rank(n, P50)];
	out->rtt_p99_us = scratch_rtt[rank(n, P99)];
}
