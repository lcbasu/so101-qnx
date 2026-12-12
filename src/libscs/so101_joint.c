/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "so101_joint.h"

#include <math.h>
#include <string.h>

/* Closer than this to the target and slower than SNAP_VEL: arrived. */
#define SNAP_DIST 0.5   /* ticks */
#define SNAP_VEL 1.0    /* ticks/s */
#define DEG_PER_REV 360.0

const struct so101_joint_desc so101_joints[SO101_NJOINT] = {
	{ "shoulder_pan", 1 }, { "shoulder_lift", 2 }, { "elbow_flex", 3 },
	{ "wrist_flex", 4 },   { "wrist_roll", 5 },    { "gripper", 6 },
};

int so101_joint_index(const char *name)
{
	if (!name)
		return -1;
	for (int j = 0; j < SO101_NJOINT; j++)
		if (strcmp(so101_joints[j].name, name) == 0)
			return j;
	return -1;
}

const char *so101_limits_check(const struct so101_limits *lim)
{
	if (lim->min < SO101_TICK_MIN || lim->max > SO101_TICK_MAX)
		return "min and max must be within 0..4095 ticks";
	if (lim->min >= lim->max)
		return "min must be below max";
	if (lim->speed <= 0 || lim->speed > SO101_SPEED_MAX)
		return "speed must be 1..4000 ticks/s";
	if (lim->accel < 0 || lim->accel > SO101_ACCEL_REG_MAX)
		return "accel must be 0..254 (0 = no limit)";
	if (lim->rest < lim->min || lim->rest > lim->max)
		return "rest must be within min..max";
	return NULL;
}

int32_t so101_clamp(const struct so101_limits *lim, int32_t goal,
		    bool *clamped)
{
	int32_t out = goal;
	if (out < lim->min)
		out = lim->min;
	if (out > lim->max)
		out = lim->max;
	if (clamped)
		*clamped = out != goal;
	return out;
}

static double sign(double x)
{
	return (x > 0) - (x < 0);
}

void so101_slew_step(struct so101_slew *s, double target, double vmax,
		     double amax, double dt)
{
	double dist = target - s->pos;
	double want, dv_max, step;

	if (dt <= 0 || vmax <= 0)
		return;
	if (fabs(dist) < SNAP_DIST && fabs(s->vel) < SNAP_VEL) {
		s->pos = target;
		s->vel = 0;
		return;
	}
	/* Fastest speed from which we can still stop at the target. */
	want = vmax;
	if (amax > 0) {
		double stop = sqrt(2.0 * amax * fabs(dist));
		if (stop < want)
			want = stop;
	}
	want *= sign(dist);
	if (amax > 0) {
		dv_max = amax * dt;
		if (want > s->vel + dv_max)
			want = s->vel + dv_max;
		if (want < s->vel - dv_max)
			want = s->vel - dv_max;
	}
	s->vel = want;
	step = s->vel * dt;
	/* Reaching or passing the target this step: land on it. */
	if (sign(step) == sign(dist) && fabs(step) >= fabs(dist)) {
		s->pos = target;
		s->vel = 0;
		return;
	}
	s->pos += step;
}

double so101_ticks_to_deg(int32_t ticks)
{
	return (double)(ticks - SO101_TICK_CENTRE) * DEG_PER_REV /
	       SO101_TICKS_PER_REV;
}
