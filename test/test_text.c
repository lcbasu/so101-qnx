/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The /dev/so101 text contract, byte for byte. */
#include "so101_text.h"
#include "test.h"

#define S(lit) lit, sizeof(lit) - 1

TEST(parse_i32_accepts_what_echo_writes)
{
	int32_t v = 0;
	CHECK(so101_parse_i32(S("2400\n"), &v));
	CHECK_EQ_INT(v, 2400);
	CHECK(so101_parse_i32(S("  -17 \n"), &v));
	CHECK_EQ_INT(v, -17);
	CHECK(so101_parse_i32(S("+5"), &v));
	CHECK_EQ_INT(v, 5);
	CHECK(so101_parse_i32(S("2147483647"), &v));
	CHECK_EQ_INT(v, 2147483647);
	CHECK(so101_parse_i32(S("-2147483648"), &v));
	CHECK_EQ_INT(v, -2147483647LL - 1);
}

TEST(parse_i32_rejects_junk)
{
	int32_t v = 77;
	CHECK(!so101_parse_i32(S(""), &v));
	CHECK(!so101_parse_i32(S("\n"), &v));
	CHECK(!so101_parse_i32(S("-"), &v));
	CHECK(!so101_parse_i32(S("24x0"), &v));
	CHECK(!so101_parse_i32(S("2400\n\n"), &v));
	CHECK(!so101_parse_i32(S("1e3"), &v));
	CHECK(!so101_parse_i32(S("2147483648"), &v));
	CHECK(!so101_parse_i32(S("99999999999999999999"), &v));
	CHECK_EQ_INT(v, 77); /* untouched on failure */
}

TEST(parse_torque_words)
{
	bool on = false;
	CHECK(so101_parse_torque(S("on\n"), &on));
	CHECK(on);
	CHECK(so101_parse_torque(S("0"), &on));
	CHECK(!on);
	CHECK(!so101_parse_torque(S("maybe"), &on));
	CHECK(!so101_parse_torque(S("onn"), &on));
}

TEST(limits_round_trip_as_cat_prints_them)
{
	struct so101_limits l = { 0 };
	unsigned seen = 0;
	char buf[96];
	CHECK(so101_parse_limits(S("min 1024 max 3010 speed 1800/s accel 40\n"),
				 &l, &seen) == NULL);
	CHECK_EQ_INT(seen, SO101_LIM_NODE);
	CHECK_EQ_INT(l.min, 1024);
	CHECK_EQ_INT(l.max, 3010);
	CHECK_EQ_INT(l.speed, 1800);
	CHECK_EQ_INT(l.accel, 40);
	CHECK(so101_fmt_limits(buf, sizeof buf, &l) > 0);
	CHECK_STR(buf, "min 1024 max 3010 speed 1800/s accel 40\n");
}

TEST(limits_accept_any_order_and_rest_hold)
{
	struct so101_limits l = { 0 };
	unsigned seen = 0;
	CHECK(so101_parse_limits(S("hold on rest 3000 accel 0 speed 900 "
				   "max 3010 min 1024"),
				 &l, &seen) == NULL);
	CHECK_EQ_INT(seen, SO101_LIM_ALL);
	CHECK(l.rest_torque);
	CHECK_EQ_INT(l.rest, 3000);
}

TEST(limits_reject_mistakes_with_reasons)
{
	struct so101_limits l = { 0 };
	unsigned seen;
	CHECK(so101_parse_limits(S("min 1 maxx 2"), &l, &seen) != NULL);
	CHECK(so101_parse_limits(S("min 1 min 2"), &l, &seen) != NULL);
	CHECK(so101_parse_limits(S("min"), &l, &seen) != NULL);
	CHECK(so101_parse_limits(S("min ten"), &l, &seen) != NULL);
	CHECK(so101_parse_limits(S("hold perhaps"), &l, &seen) != NULL);
}

TEST(format_values)
{
	char buf[32];
	CHECK_EQ_INT(so101_fmt_i32(buf, sizeof buf, 2214), 5);
	CHECK_STR(buf, "2214\n");
	CHECK_EQ_INT(so101_fmt_torque(buf, sizeof buf, false), 4);
	CHECK_STR(buf, "off\n");
	CHECK_EQ_INT(so101_fmt_i32(buf, 3, 2214), -1);
	CHECK_STR(buf, "");
}

TEST(load_percent_rounds_magnitude)
{
	CHECK_EQ_INT(so101_load_percent(180), 18);
	CHECK_EQ_INT(so101_load_percent(-185), 19);
	CHECK_EQ_INT(so101_load_percent(4), 0);
	CHECK_EQ_INT(so101_load_percent(1000), 100);
}

TEST(status_line_matches_contract)
{
	struct so101_status_view v = {
		.joints_ok = 6, .joints = 6, .period_us = 2000, .missed = 0,
		.crc_err = 0, .timeouts = 0, .clients = 2, .seq = 18190,
		.mode = SO101_MODE_LIVE, .pid = 319510, .up_ms = 872000,
		.fault_mask = 0, .ids = { 1, 2, 3, 4, 5, 6 },
	};
	char buf[256];
	CHECK(so101_fmt_status(buf, sizeof buf, &v) > 0);
	CHECK_STR(buf, "joints 6/6 cycle 2000us missed 0 crc_err 0 timeouts 0 "
		       "clients 2 seq 18190 mode live pid 319510 up_ms 872000 "
		       "fault none\n");
}

TEST(status_lists_faulted_servo_ids)
{
	struct so101_status_view v = {
		.joints_ok = 4, .joints = 6, .period_us = 2000,
		.mode = SO101_MODE_PAUSED, .fault_mask = (1u << 3) | (1u << 5),
		.ids = { 1, 2, 3, 4, 5, 6 },
	};
	char buf[256];
	CHECK(so101_fmt_status(buf, sizeof buf, &v) > 0);
	CHECK(strstr(buf, "mode paused") != NULL);
	CHECK(strstr(buf, " fault 4,6\n") != NULL);
}

TEST(timing_block_matches_contract)
{
	struct so101_timing t = { 0 };
	char buf[512];
	t.window_cycles = 5000;
	t.target_us = 2000;
	t.err_p50_us = 0.4;
	t.err_p99_us = 17.8;
	t.err_max_us = 41.2;
	t.rtt_p50_us = 1312;
	t.rtt_p99_us = 1388;
	t.hist[9] = 1121;
	t.hist[10] = 1218;
	CHECK(so101_fmt_timing(buf, sizeof buf, &t) > 0);
	CHECK_STR(buf, "window_cycles 5000\ntarget_us 2000\nmissed 0\n"
		       "err_p50_us 0.4\nerr_p99_us 17.8\nerr_max_us 41.2\n"
		       "rtt_p50_us 1312\nrtt_p99_us 1388\ncrc_err 0\n"
		       "hist_lo_us -40\nhist_bin_us 4\n"
		       "hist 0 0 0 0 0 0 0 0 0 1121 1218 0 0 0 0 0 0 0 0 0\n");
	CHECK_EQ_INT(so101_fmt_timing(buf, 40, &t), -1);
}

TEST(timing_parses_what_it_formats)
{
	struct so101_timing t = { 0 }, back;
	char buf[512];
	t.window_cycles = 5000;
	t.target_us = 2000;
	t.missed = 1;
	t.err_p50_us = 0.4;
	t.err_p99_us = 17.8;
	t.err_max_us = -3.5;
	t.rtt_p50_us = 1312;
	t.rtt_p99_us = 1388;
	t.crc_err = 2;
	for (int i = 0; i < SO101_HIST_BINS; i++)
		t.hist[i] = (uint32_t)i * 3u;
	CHECK(so101_fmt_timing(buf, sizeof buf, &t) > 0);
	CHECK(so101_parse_timing(buf, strlen(buf), &back) == NULL);
	CHECK_EQ_INT(back.window_cycles, 5000);
	CHECK_EQ_INT(back.missed, 1);
	CHECK_EQ_INT(back.crc_err, 2);
	CHECK_NEAR(back.err_p99_us, 17.8, 1e-9);
	CHECK_NEAR(back.err_max_us, -3.5, 1e-9);
	CHECK_EQ_INT(back.rtt_p99_us, 1388);
	CHECK_EQ_INT(back.hist[19], 57);
}

TEST(timing_ignores_unknown_keys_and_rejects_bad_values)
{
	struct so101_timing t;
	CHECK(so101_parse_timing(S("future_key 12\nmissed 3\n"), &t) == NULL);
	CHECK_EQ_INT(t.missed, 3);
	CHECK(so101_parse_timing(S("missed lots\n"), &t) != NULL);
	CHECK(so101_parse_timing(S("err_p99_us 1e3\n"), &t) != NULL);
	CHECK(so101_parse_timing(S("missed\n"), &t) != NULL);
	CHECK(so101_parse_timing(S("hist 1 2 3\n"), &t) != NULL);
}

TEST(client_line_sanitises_names)
{
	char buf[96];
	CHECK(so101_fmt_client(buf, sizeof buf, 402003, "goals",
			       "scsbus-bridge") > 0);
	CHECK_STR(buf, "402003 goals scsbus-bridge\n");
	CHECK(so101_fmt_client(buf, sizeof buf, 7, "all", "my sh\n") > 0);
	CHECK_STR(buf, "7 all my_sh_\n");
	CHECK(so101_fmt_client(buf, sizeof buf, 7, "read", "") > 0);
	CHECK_STR(buf, "7 read ?\n");
}

int main(void)
{
	RUN(parse_i32_accepts_what_echo_writes);
	RUN(parse_i32_rejects_junk);
	RUN(parse_torque_words);
	RUN(limits_round_trip_as_cat_prints_them);
	RUN(limits_accept_any_order_and_rest_hold);
	RUN(limits_reject_mistakes_with_reasons);
	RUN(format_values);
	RUN(load_percent_rounds_magnitude);
	RUN(status_line_matches_contract);
	RUN(status_lists_faulted_servo_ids);
	RUN(timing_block_matches_contract);
	RUN(timing_parses_what_it_formats);
	RUN(timing_ignores_unknown_keys_and_rejects_bad_values);
	RUN(client_line_sanitises_names);
	return test_report();
}
