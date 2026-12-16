/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The control core: start without a jump, limits, faults, rest, watchdog. */
#include "so101_ctl.h"
#include "so101_time.h"
#include "test.h"

#define PERIOD 2000u /* us */
#define T0 1000000ull
#define MONO0 (50ull * SO101_NSEC_PER_SEC)

static const int32_t PRESENT[SO101_NJOINT] = { 2047, 1580, 2214,
					       2630, 2048, 1920 };
static struct so101_ctl ctl;
static struct so101_obs obs;
static uint64_t now;

static void cfg_default(struct so101_ctl_cfg *cfg)
{
	so101_ctl_default_cfg(cfg);
	for (int j = 0; j < SO101_NJOINT; j++) {
		cfg->lim[j] = (struct so101_limits){ .min = 1024,
						     .max = 3010,
						     .speed = 1800,
						     .accel = 0,
						     .rest = 2048,
						     .rest_torque = false };
	}
	cfg->lim[5].rest_torque = true; /* the gripper holds */
}

static void obs_present(void)
{
	for (int j = 0; j < SO101_NJOINT; j++) {
		obs.ok[j] = true;
		obs.pos[j] = PRESENT[j];
		obs.temp[j] = 33;
		obs.volt[j] = 75;
		obs.load[j] = 0;
	}
}

static void start(const struct so101_state *restored,
		  struct so101_start_report *rep)
{
	struct so101_ctl_cfg cfg;
	bool torque[SO101_NJOINT] = { true, true, true, true, true, true };
	cfg_default(&cfg);
	so101_ctl_init(&ctl, &cfg);
	obs_present();
	now = T0;
	so101_ctl_start(&ctl, &obs, torque, restored, now, MONO0, rep);
}

/* One cycle where the servos report exactly what was last commanded. */
static void cycle(struct so101_cmd *cmd)
{
	now += PERIOD;
	so101_ctl_step(&ctl, &obs, now, cmd);
	for (int j = 0; j < SO101_NJOINT; j++)
		if (cmd->send && cmd->write[j])
			obs.pos[j] = cmd->goal[j];
}

static void cycles(int n, struct so101_cmd *cmd)
{
	for (int i = 0; i < n; i++)
		cycle(cmd);
}

TEST(start_holds_present_position)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	start(NULL, &rep);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_LIVE);
	CHECK_EQ_INT(rep.max_delta, 0);
	CHECK(!rep.resumed);
	cycle(&cmd);
	CHECK(cmd.send);
	for (int j = 0; j < SO101_NJOINT; j++)
		CHECK_EQ_INT(cmd.goal[j], PRESENT[j]);
}

TEST(restart_resumes_fresh_targets_without_jump)
{
	struct so101_state st = { 0 };
	struct so101_start_report rep;
	struct so101_cmd cmd;
	st.seq = 18232;
	st.mono_ns = MONO0 - 4 * SO101_NSEC_PER_MSEC; /* 4 ms old */
	st.pid = 319510;
	st.mode = SO101_MODE_LIVE;
	for (int j = 0; j < SO101_NJOINT; j++) {
		st.target[j] = PRESENT[j];
		st.commanded[j] = PRESENT[j];
	}
	st.target[2] = 2600; /* the elbow was on its way to 2600 */
	start(&st, &rep);
	CHECK(rep.resumed);
	CHECK_EQ_INT(rep.resumed_seq, 18233);
	CHECK_EQ_INT(rep.state_age_ms, 4);
	CHECK_EQ_INT(rep.prev_pid, 319510);
	CHECK_EQ_INT(rep.max_delta, 0);
	cycle(&cmd);
	/* First command moves at most one cycle's worth of speed. */
	CHECK(cmd.goal[2] - PRESENT[2] <= (int32_t)(1800 * PERIOD / 1000000) + 1);
	CHECK(cmd.goal[2] > PRESENT[2]);
	cycles(500, &cmd);
	CHECK_EQ_INT(cmd.goal[2], 2600);
}

TEST(restart_ignores_stale_targets)
{
	struct so101_state st = { 0 };
	struct so101_start_report rep;
	struct so101_cmd cmd;
	st.seq = 10;
	st.mono_ns = MONO0 - 5 * SO101_NSEC_PER_SEC;
	for (int j = 0; j < SO101_NJOINT; j++)
		st.target[j] = 3000;
	start(&st, &rep);
	CHECK(!rep.resumed);
	CHECK_EQ_INT(rep.state_age_ms, 5000);
	cycles(100, &cmd);
	for (int j = 0; j < SO101_NJOINT; j++)
		CHECK_EQ_INT(cmd.goal[j], PRESENT[j]);
}

TEST(restart_after_reboot_state_from_the_future_is_stale)
{
	struct so101_state st = { 0 };
	struct so101_start_report rep;
	st.mono_ns = MONO0 + SO101_NSEC_PER_SEC;
	st.target[0] = 3000;
	start(&st, &rep);
	CHECK(!rep.resumed);
	CHECK_EQ_INT(ctl.target[0], PRESENT[0]);
}

TEST(restart_clamps_restored_targets)
{
	struct so101_state st = { 0 };
	struct so101_start_report rep;
	st.mono_ns = MONO0;
	for (int j = 0; j < SO101_NJOINT; j++)
		st.target[j] = 9999;
	start(&st, &rep);
	for (int j = 0; j < SO101_NJOINT; j++)
		CHECK_EQ_INT(ctl.target[j], 3010);
}

TEST(goal_is_clamped_and_reported)
{
	struct so101_start_report rep;
	bool clamped = false;
	start(NULL, &rep);
	CHECK_EQ_INT(so101_ctl_set_goal(&ctl, 2, 9999, now, &clamped), 3010);
	CHECK(clamped);
	CHECK_EQ_INT(so101_ctl_set_goal(&ctl, 2, 2400, now, &clamped), 2400);
	CHECK(!clamped);
	CHECK_EQ_INT(so101_ctl_set_goal(&ctl, 7, 2400, now, &clamped), 0);
}

TEST(goal_is_reached_at_limited_speed)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	int32_t prev = PRESENT[2];
	start(NULL, &rep);
	so101_ctl_set_goal(&ctl, 2, 2400, now, NULL);
	for (int i = 0; i < 200; i++) {
		cycle(&cmd);
		CHECK(cmd.goal[2] - prev <= 4); /* 1800 t/s * 2 ms = 3.6 */
		prev = cmd.goal[2];
	}
	CHECK_EQ_INT(cmd.goal[2], 2400);
}

TEST(a_stalled_loop_does_not_jump)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	start(NULL, &rep);
	so101_ctl_set_goal(&ctl, 2, 3000, now, NULL);
	now += 500000; /* half a second without a cycle */
	so101_ctl_step(&ctl, &obs, now, &cmd);
	CHECK(cmd.goal[2] - PRESENT[2] <=
	      (int32_t)(1800.0 * PERIOD * SO101_MAX_STEP_PERIODS / 1e6) + 1);
}

TEST(silent_servo_faults_after_three_misses_and_pauses)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	start(NULL, &rep);
	so101_ctl_set_goal(&ctl, 0, 2500, now, NULL);
	obs.ok[3] = false;
	cycle(&cmd);
	cycle(&cmd);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_LIVE);
	cycle(&cmd);
	CHECK_EQ_INT(cmd.faulted_mask, 1u << 3);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_PAUSED);
	CHECK(!cmd.write[3]);
	{
		int32_t held = cmd.goal[0];
		cycles(50, &cmd);
		CHECK_EQ_INT(cmd.goal[0], held); /* new goals are paused */
	}
	CHECK_EQ_INT(so101_ctl_fault_mask(&ctl), 1u << 3);
}

TEST(faulted_servo_is_probed_every_100_ms)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	struct so101_plan plan;
	int probes = 0;
	start(NULL, &rep);
	obs.ok[3] = false;
	cycles(3, &cmd);
	for (int i = 0; i < 100; i++) { /* 200 ms */
		so101_ctl_plan(&ctl, now, &plan);
		CHECK(!plan.read[3]);
		CHECK(plan.read[0]);
		if (plan.probe == 3)
			probes++;
		cycle(&cmd);
	}
	CHECK(probes >= 2 && probes <= 3);
}

TEST(recovered_servo_resumes_from_where_it_is)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	start(NULL, &rep);
	obs.ok[3] = false;
	cycles(3, &cmd);
	obs.ok[3] = true;
	obs.pos[3] = 2700; /* moved by hand while unplugged */
	cycle(&cmd);
	CHECK_EQ_INT(cmd.recovered_mask, 1u << 3);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_LIVE);
	CHECK_EQ_INT(cmd.goal[3], 2700);
}

TEST(missing_at_start_is_never_commanded)
{
	struct so101_ctl_cfg cfg;
	struct so101_start_report rep;
	struct so101_cmd cmd;
	bool torque[SO101_NJOINT] = { true, true, true, true, true, true };
	cfg_default(&cfg);
	so101_ctl_init(&ctl, &cfg);
	obs_present();
	obs.ok[4] = false;
	now = T0;
	so101_ctl_start(&ctl, &obs, torque, NULL, now, MONO0, &rep);
	CHECK_EQ_INT(rep.missing_mask, 1u << 4);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_PAUSED);
	cycle(&cmd);
	CHECK(!cmd.write[4]);
}

/* Regression: a servo silent at start was never commanded again after it
 * answered, because its torque was never read and stayed "off". */
TEST(missing_at_start_is_energised_in_place_when_it_answers)
{
	struct so101_ctl_cfg cfg;
	struct so101_start_report rep;
	struct so101_cmd cmd;
	bool torque[SO101_NJOINT] = { true, true, true, false, true, true };
	cfg_default(&cfg);
	so101_ctl_init(&ctl, &cfg);
	obs_present();
	obs.ok[3] = false;
	now = T0;
	so101_ctl_start(&ctl, &obs, torque, NULL, now, MONO0, &rep);
	cycle(&cmd);
	CHECK(!cmd.write[3]);
	CHECK(!cmd.set_torque[3]);
	obs.ok[3] = true;
	obs.pos[3] = 2600;
	cycle(&cmd);
	CHECK(cmd.recovered_mask & (1u << 3));
	CHECK_EQ_INT(ctl.mode, SO101_MODE_LIVE);
	CHECK(cmd.write[3]);
	CHECK_EQ_INT(cmd.goal[3], 2600); /* goal = where it is, then torque */
	CHECK(cmd.set_torque[3]);
	CHECK(cmd.torque[3]);
	so101_ctl_set_goal(&ctl, 3, 2700, now, NULL);
	cycles(100, &cmd);
	CHECK_EQ_INT(obs.pos[3], 2700);
}

/* A known torque-off joint that faults and comes back stays off. */
TEST(recovered_servo_keeps_its_known_torque)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	start(NULL, &rep);
	so101_ctl_set_torque(&ctl, 1, false);
	cycle(&cmd);
	obs.ok[1] = false;
	cycles(3, &cmd);
	CHECK(ctl.faulted[1]);
	obs.ok[1] = true;
	cycles(60, &cmd);
	CHECK(!ctl.faulted[1]);
	CHECK(!cmd.write[1]);
	CHECK(!cmd.set_torque[1]);
}

TEST(session_close_eases_to_rest_then_drops_torque)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	uint64_t opened;
	int i;
	start(NULL, &rep);
	opened = now;
	so101_ctl_open_writer(&ctl, now);
	for (i = 0; i < 600; i++) { /* 1.2 s session */
		so101_ctl_set_goal(&ctl, 2, 2400, now, NULL);
		cycle(&cmd);
	}
	CHECK(so101_ctl_close_writer(&ctl, now, opened));
	CHECK_EQ_INT(ctl.mode, SO101_MODE_RESTING);
	for (i = 0; i < 1000 && ctl.mode == SO101_MODE_RESTING; i++)
		cycle(&cmd);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_REST);
	CHECK(cmd.rest_reached);
	/* 1.5 s ramp at 2 ms per cycle, plus a few cycles to settle. */
	CHECK(i >= 740 && i <= 760);
	for (int j = 0; j < SO101_NJOINT; j++)
		CHECK_EQ_INT(obs.pos[j], 2048);
	for (int j = 0; j < 5; j++) {
		CHECK(cmd.set_torque[j]);
		CHECK(!cmd.torque[j]);
	}
	CHECK(!cmd.set_torque[5]); /* gripper holds */
	cycle(&cmd);
	CHECK(!cmd.send);
}

TEST(echo_one_shot_does_not_trigger_rest)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	uint64_t opened;
	start(NULL, &rep);
	opened = now;
	so101_ctl_open_writer(&ctl, now);
	so101_ctl_set_goal(&ctl, 2, 2400, now, NULL);
	cycle(&cmd);
	CHECK(!so101_ctl_close_writer(&ctl, now, opened));
	CHECK_EQ_INT(ctl.mode, SO101_MODE_LIVE);
	cycles(200, &cmd);
	CHECK_EQ_INT(cmd.goal[2], 2400);
}

TEST(rest_waits_for_the_last_writer)
{
	struct so101_start_report rep;
	uint64_t opened;
	start(NULL, &rep);
	opened = now;
	so101_ctl_open_writer(&ctl, now);
	so101_ctl_open_writer(&ctl, now);
	now += 2 * SO101_USEC_PER_SEC;
	CHECK(!so101_ctl_close_writer(&ctl, now, opened));
	CHECK(so101_ctl_close_writer(&ctl, now, opened));
	CHECK(!so101_ctl_close_writer(&ctl, now, opened)); /* no underflow */
}

TEST(watchdog_rests_a_silent_client)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	bool fired = false;
	start(NULL, &rep);
	so101_ctl_open_writer(&ctl, now);
	so101_ctl_set_goal(&ctl, 2, 2400, now, NULL);
	for (int i = 0; i < 499; i++) {
		cycle(&cmd);
		fired |= cmd.watchdog;
	}
	CHECK(!fired);
	cycles(2, &cmd);
	CHECK(cmd.watchdog || ctl.mode == SO101_MODE_RESTING);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_RESTING);
}

TEST(watchdog_tolerates_goal_newer_than_cycle_clock)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	start(NULL, &rep);
	so101_ctl_open_writer(&ctl, now);
	/* A client thread stamped its goal after the loop read the clock. */
	so101_ctl_set_goal(&ctl, 2, 2400, now + 5 * PERIOD, NULL);
	cycle(&cmd);
	CHECK(!cmd.watchdog);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_LIVE);
}

TEST(new_goal_wakes_from_rest_without_jump)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	uint64_t opened;
	start(NULL, &rep);
	opened = now;
	so101_ctl_open_writer(&ctl, now);
	now += 2 * SO101_USEC_PER_SEC;
	so101_ctl_close_writer(&ctl, now, opened);
	cycles(1000, &cmd);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_REST);
	obs.pos[1] = 1500; /* limp shoulder sagged at rest */
	cycle(&cmd);
	CHECK(!cmd.send);
	so101_ctl_open_writer(&ctl, now);
	so101_ctl_set_goal(&ctl, 1, 2000, now, NULL);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_LIVE);
	cycle(&cmd);
	CHECK(cmd.set_torque[1]);
	CHECK(cmd.torque[1]);
	CHECK(cmd.goal[1] - 1500 <= 4); /* ramps from the sag */
}

TEST(torque_on_holds_in_place)
{
	struct so101_start_report rep;
	struct so101_cmd cmd;
	start(NULL, &rep);
	so101_ctl_set_torque(&ctl, 2, false);
	cycle(&cmd);
	CHECK(cmd.set_torque[2]);
	CHECK(!cmd.torque[2]);
	CHECK(!cmd.write[2]);
	obs.pos[2] = 2900; /* moved by hand */
	cycle(&cmd);
	so101_ctl_set_torque(&ctl, 2, true);
	cycle(&cmd);
	CHECK(cmd.set_torque[2]);
	CHECK(cmd.write[2]);
	CHECK_EQ_INT(cmd.goal[2], 2900);
}

TEST(limits_change_reclamps_target)
{
	struct so101_start_report rep;
	struct so101_limits l;
	start(NULL, &rep);
	so101_ctl_set_goal(&ctl, 2, 3000, now, NULL);
	l = ctl.cfg.lim[2];
	l.max = 2500;
	CHECK(so101_ctl_set_limits(&ctl, 2, &l) == NULL);
	CHECK_EQ_INT(ctl.target[2], 2500);
	l.min = 2600;
	CHECK(so101_ctl_set_limits(&ctl, 2, &l) != NULL);
	CHECK_EQ_INT(ctl.cfg.lim[2].min, 1024);
}

TEST(snapshot_round_trips_through_restart)
{
	struct so101_start_report rep;
	struct so101_state st;
	struct so101_cmd cmd;
	start(NULL, &rep);
	so101_ctl_set_goal(&ctl, 2, 2600, now, NULL);
	cycles(10, &cmd);
	so101_ctl_snapshot(&ctl, 319510, MONO0, &st);
	CHECK_EQ_INT(st.target[2], 2600);
	CHECK_EQ_INT(st.commanded[2], cmd.goal[2]);
	CHECK_EQ_INT(st.seq, ctl.seq);
	CHECK_EQ_INT(st.mode, SO101_MODE_LIVE);
}

TEST(restart_while_resting_keeps_resting)
{
	struct so101_state st = { 0 };
	struct so101_start_report rep;
	st.mono_ns = MONO0;
	st.mode = SO101_MODE_RESTING;
	start(&st, &rep);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_RESTING);
}

TEST(mode_names)
{
	CHECK_STR(so101_mode_name(SO101_MODE_LIVE), "live");
	CHECK_STR(so101_mode_name(SO101_MODE_REST), "rest");
	CHECK_STR(so101_mode_name(SO101_MODE_RESTING), "resting");
	CHECK_STR(so101_mode_name(SO101_MODE_PAUSED), "paused");
	CHECK_STR(so101_mode_name(SO101_MODE_STARTING), "starting");
}

int main(void)
{
	RUN(start_holds_present_position);
	RUN(restart_resumes_fresh_targets_without_jump);
	RUN(restart_ignores_stale_targets);
	RUN(restart_after_reboot_state_from_the_future_is_stale);
	RUN(restart_clamps_restored_targets);
	RUN(goal_is_clamped_and_reported);
	RUN(goal_is_reached_at_limited_speed);
	RUN(a_stalled_loop_does_not_jump);
	RUN(silent_servo_faults_after_three_misses_and_pauses);
	RUN(faulted_servo_is_probed_every_100_ms);
	RUN(recovered_servo_resumes_from_where_it_is);
	RUN(missing_at_start_is_never_commanded);
	RUN(missing_at_start_is_energised_in_place_when_it_answers);
	RUN(recovered_servo_keeps_its_known_torque);
	RUN(session_close_eases_to_rest_then_drops_torque);
	RUN(echo_one_shot_does_not_trigger_rest);
	RUN(rest_waits_for_the_last_writer);
	RUN(watchdog_rests_a_silent_client);
	RUN(watchdog_tolerates_goal_newer_than_cycle_clock);
	RUN(new_goal_wakes_from_rest_without_jump);
	RUN(torque_on_holds_in_place);
	RUN(limits_change_reclamps_target);
	RUN(snapshot_round_trips_through_restart);
	RUN(restart_while_resting_keeps_resting);
	RUN(mode_names);
	return test_report();
}
