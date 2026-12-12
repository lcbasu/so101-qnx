/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The 50-kill test, on the host: a driver moving the arm through the fake
 * bus is killed at 50 different points mid-motion, the servos are left
 * alone for 287 ms, and a new driver starts from the shared state. Every
 * time: the first command equals where the arm is (max delta 0), the next
 * moves at most one cycle's worth of speed, and the trajectory carries on.
 *
 * This is the same code path as devs-scsbus: so101_cycle_* on the bus,
 * so101_ctl_* deciding, so101_state_* in shared memory.
 */
#include "simbus.h"
#include "so101_cycle.h"
#include "so101_time.h"
#include "test.h"

#define PERIOD_US 2000u
#define DOWNTIME_US 287000u
#define KILLS 50
#define SWING_CYCLES 300
#define SPEED 1800
#define MAX_STEP_TICKS 4 /* 1800 ticks/s * 2 ms = 3.6 */

static struct simbus sb;
static struct scs_bus bus;
static struct so101_state_slots slots;
static uint8_t ids[SO101_NJOINT];
static const int32_t START[SO101_NJOINT] = { 2047, 1580, 2214,
					     2630, 2048, 1920 };

static uint64_t sim_now_us(void)
{
	return sb.now_us;
}

static void make_cfg(struct so101_ctl_cfg *cfg)
{
	so101_ctl_default_cfg(cfg);
	cfg->client_timeout_ms = 0; /* the test is the only client */
	for (int j = 0; j < SO101_NJOINT; j++)
		cfg->lim[j] = (struct so101_limits){ .min = 1024,
						     .max = 3010,
						     .speed = SPEED,
						     .accel = 40,
						     .rest = 2048,
						     .rest_torque = false };
}

static void setup_arm(void)
{
	struct scs_bus_cfg bc;
	simbus_init(&sb);
	sb.now_us = 5 * SO101_USEC_PER_SEC;
	scs_bus_default_cfg(&bc);
	scs_bus_init(&bus, simbus_port(&sb), &bc);
	memset(&slots, 0, sizeof slots);
	for (int j = 0; j < SO101_NJOINT; j++) {
		ids[j] = so101_joints[j].id;
		simbus_add(&sb, ids[j], START[j]);
		(void)scs_bus_write_u8(&bus, ids[j], SCS_REG_TORQUE_ENABLE, 1);
	}
}

/* What devs-scsbus does between exec and attach. */
static void driver_start(struct so101_ctl *ctl, struct so101_start_report *rep)
{
	struct so101_ctl_cfg cfg;
	struct so101_obs present;
	struct so101_state st;
	bool torque[SO101_NJOINT];
	bool have = so101_state_load(&slots, &st) == SO101_STATE_OK;

	make_cfg(&cfg);
	(void)so101_cycle_scan(&bus, ids, &present, torque);
	so101_ctl_init(ctl, &cfg);
	so101_ctl_start(ctl, &present, torque, have ? &st : NULL, sb.now_us,
			sb.now_us * SO101_NSEC_PER_USEC, rep);
}

/* One loop iteration of devs-scsbus, then 2 ms of physics. */
static void driver_cycle(struct so101_ctl *ctl, struct so101_cmd *cmd)
{
	struct so101_plan plan;
	struct so101_obs obs;
	struct so101_state st;
	uint64_t t = sb.now_us;

	so101_ctl_plan(ctl, sb.now_us, &plan);
	(void)so101_cycle_read(&bus, ids, &plan, &obs, sim_now_us);
	so101_ctl_step(ctl, &obs, sb.now_us, cmd);
	so101_cycle_write(&bus, ids, cmd);
	so101_ctl_snapshot(ctl, 1, sb.now_us * SO101_NSEC_PER_USEC, &st);
	so101_state_store(&slots, &st);
	if (sb.now_us - t < PERIOD_US)
		simbus_advance(&sb, PERIOD_US - (sb.now_us - t));
}

static int32_t swing_target(int cycle)
{
	return (cycle / SWING_CYCLES) % 2 ? 1200 : 2900;
}

TEST(fifty_kills_mid_motion_never_jump)
{
	struct so101_ctl ctl;
	struct so101_start_report rep;
	struct so101_cmd cmd;
	int cycle = 0;

	setup_arm();
	driver_start(&ctl, &rep);
	CHECK_EQ_INT(rep.max_delta, 0);
	for (int kill = 0; kill < KILLS; kill++) {
		/* Run a pseudo-random stretch so kills land at every phase
		 * of the swing: accelerating, cruising, braking, holding. */
		int run = 17 + (kill * 37) % 211;
		uint64_t last_seq;
		int32_t before[SO101_NJOINT];

		for (int i = 0; i < run; i++, cycle++) {
			so101_ctl_set_goal(&ctl, 2, swing_target(cycle), sb.now_us,
					   NULL);
			so101_ctl_set_goal(&ctl, 1, 4000 - swing_target(cycle),
					   sb.now_us, NULL);
			driver_cycle(&ctl, &cmd);
		}
		last_seq = ctl.seq;

		/* SIGKILL: no shutdown, no last write. The servos hold their
		 * last goal on their own while SLM starts a new driver. */
		simbus_advance(&sb, DOWNTIME_US);
		for (int j = 0; j < SO101_NJOINT; j++)
			before[j] = simbus_position(&sb, ids[j]);

		driver_start(&ctl, &rep);
		CHECK_EQ_INT(rep.max_delta, 0);
		CHECK(rep.resumed);
		CHECK_EQ_INT(rep.resumed_seq, last_seq + 1);
		driver_cycle(&ctl, &cmd);
		for (int j = 0; j < SO101_NJOINT; j++) {
			int32_t jump = cmd.goal[j] - before[j];
			if (jump < 0)
				jump = -jump;
			if (jump > MAX_STEP_TICKS)
				FAIL_AT("kill %d joint %d: jumped %d ticks", kill,
					j, (int)jump);
		}
	}
	/* And the motion carried on to its target after all those kills. */
	for (int i = 0; i < 1500; i++) /* 3 s: the longest swing takes ~1.4 s */
		driver_cycle(&ctl, &cmd);
	CHECK_NEAR(simbus_position(&sb, ids[2]), ctl.target[2], 2);
}

TEST(restart_after_long_downtime_holds_still)
{
	struct so101_ctl ctl;
	struct so101_start_report rep;
	struct so101_cmd cmd;
	int32_t before;

	setup_arm();
	driver_start(&ctl, &rep);
	so101_ctl_set_goal(&ctl, 2, 2900, sb.now_us, NULL);
	for (int i = 0; i < 50; i++)
		driver_cycle(&ctl, &cmd);
	simbus_advance(&sb, 3 * SO101_USEC_PER_SEC); /* SLM gave up a while */
	before = simbus_position(&sb, ids[2]);
	driver_start(&ctl, &rep);
	CHECK(!rep.resumed);
	for (int i = 0; i < 100; i++)
		driver_cycle(&ctl, &cmd);
	CHECK_NEAR(simbus_position(&sb, ids[2]), before, 1);
}

TEST(restart_with_a_silent_servo_never_commands_it)
{
	struct so101_ctl ctl;
	struct so101_start_report rep;
	struct so101_cmd cmd;

	setup_arm();
	simbus_set_fault(&sb, 4, SIM_FAULT_SILENT, 0);
	driver_start(&ctl, &rep);
	CHECK_EQ_INT(rep.missing_mask, 1u << 3);
	driver_cycle(&ctl, &cmd);
	CHECK(!cmd.write[3]);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_PAUSED);
	simbus_set_fault(&sb, 4, SIM_FAULT_NONE, 0);
	for (int i = 0; i < 60; i++) /* the 100 ms probe finds it */
		driver_cycle(&ctl, &cmd);
	CHECK_EQ_INT(ctl.mode, SO101_MODE_LIVE);
	CHECK(cmd.write[3]);
	CHECK_EQ_INT(cmd.goal[3], START[3]);
}

int main(void)
{
	RUN(fifty_kills_mid_motion_never_jump);
	RUN(restart_after_long_downtime_holds_still);
	RUN(restart_with_a_silent_servo_never_commands_it);
	return test_report();
}
