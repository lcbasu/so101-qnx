/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Event ring, timing statistics and limits.conf parsing. */
#include "so101_conf.h"
#include "so101_events.h"
#include "so101_stats.h"
#include "test.h"

#include <stdlib.h>

TEST(events_format_oldest_first)
{
	struct so101_events e;
	char buf[512];
	so101_events_init(&e, 916);
	so101_events_add(&e, 1765917667112ull, SO101_EV_CLIENT,
			 "scsbus-bridge opened 6 joints");
	so101_events_add(&e, 1765917662540ull, SO101_EV_LIMIT,
			 "elbow_flex goal 9999 clamped to 3010 (pid 401118, sh)");
	CHECK(so101_events_format(&e, buf, sizeof buf) > 0);
	CHECK_STR(buf, "916 1765917667112 client scsbus-bridge opened 6 joints\n"
		       "917 1765917662540 limit elbow_flex goal 9999 clamped "
		       "to 3010 (pid 401118, sh)\n");
}

TEST(events_ring_drops_oldest)
{
	struct so101_events e;
	char buf[16384], text[16];
	so101_events_init(&e, 0);
	for (int i = 0; i < 100; i++) {
		snprintf(text, sizeof text, "e%d", i);
		so101_events_add(&e, 1, SO101_EV_STATE, text);
	}
	CHECK_EQ_INT(e.count, SO101_EVENTS_MAX);
	so101_events_format(&e, buf, sizeof buf);
	CHECK(strncmp(buf, "36 1 state e36\n", 15) == 0);
	CHECK(strstr(buf, "99 1 state e99\n") != NULL);
}

TEST(events_keep_newest_when_buffer_is_small)
{
	struct so101_events e;
	char buf[40];
	so101_events_init(&e, 1);
	so101_events_add(&e, 5, SO101_EV_BUS, "first event text here");
	so101_events_add(&e, 6, SO101_EV_BUS, "second");
	so101_events_format(&e, buf, sizeof buf);
	CHECK_STR(buf, "2 6 bus second\n");
}

TEST(events_flatten_newlines)
{
	struct so101_events e;
	char buf[128];
	so101_events_init(&e, 1);
	so101_events_add(&e, 5, SO101_EV_EXIT, "two\nlines");
	so101_events_format(&e, buf, sizeof buf);
	CHECK_STR(buf, "1 5 exit two lines\n");
}

static int32_t scratch_err[SO101_STATS_WINDOW];
static uint32_t scratch_rtt[SO101_STATS_WINDOW];
static struct so101_stats st;

TEST(stats_empty_window)
{
	struct so101_timing t;
	so101_stats_init(&st);
	so101_stats_summary(&st, 2000, 0, scratch_err, scratch_rtt, &t);
	CHECK_EQ_INT(t.window_cycles, 0);
	CHECK_EQ_INT(t.target_us, 2000);
}

TEST(stats_percentiles_and_histogram)
{
	struct so101_timing t;
	uint32_t total = 0;
	so101_stats_init(&st);
	/* 100 cycles: errors -49..+50 us, rtt 1300..1399 us. */
	for (int i = 0; i < 100; i++)
		so101_stats_add(&st, (int64_t)(i - 49) * 1000, 1300u + (uint32_t)i);
	so101_stats_missed(&st, 2);
	so101_stats_summary(&st, 2000, 3, scratch_err, scratch_rtt, &t);
	CHECK_EQ_INT(t.window_cycles, 100);
	CHECK_NEAR(t.err_p50_us, 0.0, 1e-9);
	CHECK_NEAR(t.err_p99_us, 49.0, 1e-9);
	CHECK_NEAR(t.err_max_us, 50.0, 1e-9);
	CHECK_EQ_INT(t.rtt_p50_us, 1349);
	CHECK_EQ_INT(t.rtt_p99_us, 1398);
	CHECK_EQ_INT(t.missed, 2);
	CHECK_EQ_INT(t.crc_err, 3);
	for (int b = 0; b < SO101_HIST_BINS; b++)
		total += t.hist[b];
	CHECK_EQ_INT(total, 100);
	CHECK_EQ_INT(t.hist[0], 13);  /* -49..-37: underflow folds in */
	CHECK_EQ_INT(t.hist[19], 15); /* +36..+50: overflow folds in */
}

TEST(stats_window_slides)
{
	struct so101_timing t;
	so101_stats_init(&st);
	for (uint32_t i = 0; i < SO101_STATS_WINDOW + 10; i++)
		so101_stats_add(&st, i < 10 ? 999999 : 0, 1000);
	so101_stats_summary(&st, 2000, 0, scratch_err, scratch_rtt, &t);
	CHECK_EQ_INT(t.window_cycles, SO101_STATS_WINDOW);
	CHECK_NEAR(t.err_max_us, 0.0, 1e-9); /* the early outliers are gone */
}

static const char GOOD_CONF[] =
	"# so101 limits\n"
	"shoulder_pan  min 700 max 3400 speed 1800/s accel 40 rest 2048 hold off\n"
	"shoulder_lift min 900 max 3100 speed 1500 accel 30 rest 1020 hold off\n"
	"\n"
	"elbow_flex    min 1024 max 3010 speed 1800/s accel 40 rest 3000 hold off\n"
	"wrist_flex    min 800 max 3300 speed 2000/s accel 50 rest 2850 hold off\n"
	"\twrist_roll  min 0 max 4095 speed 2500/s accel 50 rest 2048 hold off\n"
	"gripper       min 1500 max 2900 speed 1500/s accel 40 rest 1910 hold on";

TEST(conf_parses_every_joint)
{
	struct so101_limits lim[SO101_NJOINT];
	char err[160] = "";
	CHECK_EQ_INT(so101_conf_parse(GOOD_CONF, strlen(GOOD_CONF), lim, err,
				      sizeof err),
		     0);
	CHECK_EQ_INT(lim[2].max, 3010);
	CHECK_EQ_INT(lim[1].speed, 1500);
	CHECK_EQ_INT(lim[4].min, 0);
	CHECK(lim[5].rest_torque);
	CHECK(!lim[0].rest_torque);
}

static void expect_conf_error(const char *text, const char *needle,
			      int *failed)
{
	struct so101_limits lim[SO101_NJOINT];
	char err[160] = "";
	if (so101_conf_parse(text, strlen(text), lim, err, sizeof err) != -1 ||
	    strstr(err, needle) == NULL) {
		fprintf(stderr, "  conf error for:\n%s\n  got \"%s\", want \"%s\"\n",
			text, err, needle);
		*failed = 1;
	}
}

TEST(conf_rejects_mistakes_with_line_numbers)
{
	int failed = 0;
	expect_conf_error("elbow min 1 max 2 speed 1 accel 0 rest 1 hold on\n",
			  "line 1: unknown joint 'elbow'", &failed);
	expect_conf_error("# c\nelbow_flex min 1024 max 3010 speed 1800\n",
			  "line 2 (elbow_flex): every key is required", &failed);
	expect_conf_error("elbow_flex min 3010 max 1024 speed 1800 accel 0 "
			  "rest 2000 hold on\n",
			  "min must be below max", &failed);
	expect_conf_error("shoulder_pan min 700 max 3400 speed 1800 accel 40 "
			  "rest 2048 hold off\n",
			  "no line for joint shoulder_lift", &failed);
	expect_conf_error("gripper min 1 max 2 speed 1 accel 0 rest 1 hold on\n"
			  "gripper min 1 max 2 speed 1 accel 0 rest 1 hold on\n",
			  "line 2: gripper appears twice", &failed);
	CHECK(!failed);
}

/* Regression guard: the file the image ships must always parse. */
TEST(conf_shipped_file_parses)
{
	struct so101_limits lim[SO101_NJOINT];
	char text[4096], err[160] = "";
	size_t n;
	FILE *f = fopen("etc/so101/limits.conf", "r");
	CHECK(f != NULL); /* run from the repo root, as make test does */
	n = fread(text, 1, sizeof text, f);
	fclose(f);
	CHECK(n > 0 && n < sizeof text);
	CHECK_EQ_INT(so101_conf_parse(text, n, lim, err, sizeof err), 0);
	CHECK_EQ_INT(lim[2].min, 1024); /* matches the codelab's cat output */
	CHECK_EQ_INT(lim[2].max, 3010);
	CHECK(lim[5].rest_torque);
}

int main(void)
{
	RUN(events_format_oldest_first);
	RUN(events_ring_drops_oldest);
	RUN(events_keep_newest_when_buffer_is_small);
	RUN(events_flatten_newlines);
	RUN(stats_empty_window);
	RUN(stats_percentiles_and_histogram);
	RUN(stats_window_slides);
	RUN(conf_parses_every_joint);
	RUN(conf_rejects_mistakes_with_line_numbers);
	RUN(conf_shipped_file_parses);
	return test_report();
}
