/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Joint table, limit checks, clamping and the slew-rate limiter. */
#include "so101_joint.h"
#include "test.h"

#define DT 0.002 /* one 2 ms cycle */

static const struct so101_limits ELBOW = {
	.min = 1024, .max = 3010, .speed = 1800, .accel = 40, .rest = 3000,
	.rest_torque = true,
};

TEST(joint_names_follow_lerobot)
{
	CHECK_EQ_INT(so101_joint_index("shoulder_pan"), 0);
	CHECK_EQ_INT(so101_joint_index("gripper"), 5);
	CHECK_EQ_INT(so101_joints[2].id, 3);
	CHECK_EQ_INT(so101_joint_index("elbow"), -1);
	CHECK_EQ_INT(so101_joint_index(NULL), -1);
}

TEST(limits_check_accepts_sane_limits)
{
	CHECK(so101_limits_check(&ELBOW) == NULL);
}

TEST(limits_check_rejects_each_bad_field)
{
	struct so101_limits l = ELBOW;
	l.min = -1;
	CHECK(so101_limits_check(&l) != NULL);
	l = ELBOW;
	l.max = 4096;
	CHECK(so101_limits_check(&l) != NULL);
	l = ELBOW;
	l.min = l.max;
	CHECK(so101_limits_check(&l) != NULL);
	l = ELBOW;
	l.speed = 0;
	CHECK(so101_limits_check(&l) != NULL);
	l = ELBOW;
	l.accel = 255;
	CHECK(so101_limits_check(&l) != NULL);
	l = ELBOW;
	l.rest = 3011;
	CHECK(so101_limits_check(&l) != NULL);
}

TEST(clamp_reports_what_it_did)
{
	bool clamped = false;
	CHECK_EQ_INT(so101_clamp(&ELBOW, 9999, &clamped), 3010);
	CHECK(clamped);
	CHECK_EQ_INT(so101_clamp(&ELBOW, 2400, &clamped), 2400);
	CHECK(!clamped);
	CHECK_EQ_INT(so101_clamp(&ELBOW, -5, &clamped), 1024);
	CHECK(clamped);
}

TEST(slew_never_exceeds_speed)
{
	struct so101_slew s = { .pos = 1100, .vel = 0 };
	double prev = s.pos;
	for (int i = 0; i < 2000; i++) {
		so101_slew_step(&s, 3000, 1800, 0, DT);
		CHECK(s.pos - prev <= 1800 * DT + 1e-9);
		prev = s.pos;
	}
	CHECK_NEAR(s.pos, 3000, 1e-9);
	CHECK_NEAR(s.vel, 0, 1e-9);
}

TEST(slew_never_exceeds_accel_and_never_overshoots)
{
	struct so101_slew s = { .pos = 1100, .vel = 0 };
	double amax = 40 * SO101_ACCEL_UNIT;
	double prev_vel = 0;
	for (int i = 0; i < 5000; i++) {
		so101_slew_step(&s, 3000, 1800, amax, DT);
		CHECK(s.pos <= 3000 + 1e-9);
		if (s.vel != 0) /* the landing step may stop from any speed */
			CHECK(fabs(s.vel - prev_vel) <= amax * DT + 1e-6);
		prev_vel = s.vel;
	}
	CHECK_NEAR(s.pos, 3000, 1e-9);
}

TEST(slew_reverses_smoothly)
{
	struct so101_slew s = { .pos = 2000, .vel = 1500 };
	double amax = 40 * SO101_ACCEL_UNIT;
	so101_slew_step(&s, 1000, 1800, amax, DT);
	/* Cannot reverse instantly: velocity only drops by amax * dt. */
	CHECK_NEAR(s.vel, 1500 - amax * DT, 1e-6);
	CHECK(s.pos > 2000);
}

TEST(slew_holds_on_target)
{
	struct so101_slew s = { .pos = 2048, .vel = 0 };
	so101_slew_step(&s, 2048, 1800, 4000, DT);
	CHECK_NEAR(s.pos, 2048, 1e-12);
	CHECK_NEAR(s.vel, 0, 1e-12);
}

TEST(slew_ignores_nonsense_dt)
{
	struct so101_slew s = { .pos = 2048, .vel = 0 };
	so101_slew_step(&s, 3000, 1800, 0, 0);
	so101_slew_step(&s, 3000, 1800, 0, -1);
	CHECK_NEAR(s.pos, 2048, 1e-12);
}

TEST(ticks_to_degrees_matches_console)
{
	CHECK_NEAR(so101_ticks_to_deg(1580), -41.1, 0.05);
	CHECK_NEAR(so101_ticks_to_deg(2214), 14.6, 0.05);
	CHECK_NEAR(so101_ticks_to_deg(2048), 0.0, 1e-12);
}

int main(void)
{
	RUN(joint_names_follow_lerobot);
	RUN(limits_check_accepts_sane_limits);
	RUN(limits_check_rejects_each_bad_field);
	RUN(clamp_reports_what_it_did);
	RUN(slew_never_exceeds_speed);
	RUN(slew_never_exceeds_accel_and_never_overshoots);
	RUN(slew_reverses_smoothly);
	RUN(slew_holds_on_target);
	RUN(slew_ignores_nonsense_dt);
	RUN(ticks_to_degrees_matches_console);
	return test_report();
}
