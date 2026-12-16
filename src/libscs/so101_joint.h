/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The SO-101 arm: joint names (LeRobot's), servo ids, per-joint limits, goal
 * clamping and the slew-rate limiter that turns a goal into a smooth
 * trajectory. Pure functions, no I/O.
 */
#ifndef SO101_JOINT_H
#define SO101_JOINT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SO101_NJOINT 6
#define SO101_TICKS_PER_REV 4096
#define SO101_TICK_MIN 0
#define SO101_TICK_MAX 4095
#define SO101_TICK_CENTRE 2048
#define SO101_ACCEL_REG_MAX 254   /* STS3215 acceleration register range */
#define SO101_ACCEL_UNIT 100.0    /* ticks/s^2 per register unit; VERIFY.md */
#define SO101_SPEED_MAX 4000      /* ticks/s, above any STS3215 at 7.4 V */
#define SO101_JOINT_NAME_MAX 16

struct so101_joint_desc {
	const char *name;
	uint8_t id; /* factory id for this joint, base to gripper */
};

/* shoulder_pan 1 ... gripper 6, matching LeRobot's so101_follower. */
extern const struct so101_joint_desc so101_joints[SO101_NJOINT];

struct so101_limits {
	int32_t min;      /* ticks */
	int32_t max;      /* ticks */
	int32_t speed;    /* ticks/s */
	int32_t accel;    /* acceleration register units (0 = no limit) */
	int32_t rest;     /* rest pose, ticks */
	bool rest_torque; /* keep torque on at rest (the gripper holds) */
};

/* Index of a joint name, or -1. */
int so101_joint_index(const char *name);

/* NULL if valid, else a sentence saying what is wrong. */
const char *so101_limits_check(const struct so101_limits *lim);

/* Clamp a goal into [min, max]; *clamped (optional) says whether it moved. */
int32_t so101_clamp(const struct so101_limits *lim, int32_t goal,
		    bool *clamped);

/*
 * Commanded state of one joint, in ticks and ticks/s. The limiter moves pos
 * toward a target with |vel| <= vmax and |dvel/dt| <= amax, decelerating in
 * time to stop on the target without overshoot. amax <= 0 means no
 * acceleration limit.
 */
struct so101_slew {
	double pos;
	double vel;
};

void so101_slew_step(struct so101_slew *s, double target, double vmax,
		     double amax, double dt);

/* Convert ticks to degrees from centre, as the console shows them. */
double so101_ticks_to_deg(int32_t ticks);

#endif /* SO101_JOINT_H */
