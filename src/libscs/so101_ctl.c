/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "so101_ctl.h"

#include "so101_time.h"

#include <math.h>
#include <string.h>

#define REST_ARRIVED_TICKS 1.0 /* within this of the rest pose: arrived */

const char *so101_mode_name(enum so101_mode mode)
{
	switch (mode) {
	case SO101_MODE_STARTING:
		return "starting";
	case SO101_MODE_LIVE:
		return "live";
	case SO101_MODE_PAUSED:
		return "paused";
	case SO101_MODE_RESTING:
		return "resting";
	case SO101_MODE_REST:
		return "rest";
	}
	return "unknown";
}

void so101_ctl_default_cfg(struct so101_ctl_cfg *cfg)
{
	memset(cfg, 0, sizeof *cfg);
	cfg->period_us = SO101_DEFAULT_PERIOD_US;
	cfg->rest_ramp_ms = SO101_DEFAULT_REST_RAMP_MS;
	cfg->client_timeout_ms = SO101_DEFAULT_CLIENT_TIMEOUT_MS;
	cfg->session_ms = SO101_DEFAULT_SESSION_MS;
	cfg->fault_misses = SO101_DEFAULT_FAULT_MISSES;
	cfg->fault_retry_ms = SO101_DEFAULT_FAULT_RETRY_MS;
	cfg->resume_window_ms = SO101_DEFAULT_RESUME_WINDOW_MS;
}

void so101_ctl_init(struct so101_ctl *ctl, const struct so101_ctl_cfg *cfg)
{
	memset(ctl, 0, sizeof *ctl);
	ctl->cfg = *cfg;
	ctl->mode = SO101_MODE_STARTING;
}

static bool any_fault(const struct so101_ctl *ctl)
{
	for (int j = 0; j < SO101_NJOINT; j++)
		if (ctl->faulted[j])
			return true;
	return false;
}

uint32_t so101_ctl_fault_mask(const struct so101_ctl *ctl)
{
	uint32_t mask = 0;
	for (int j = 0; j < SO101_NJOINT; j++)
		if (ctl->faulted[j])
			mask |= 1u << j;
	return mask;
}

/* Hold joint j exactly where it is: the anti-jump primitive. */
static void hold_at(struct so101_ctl *ctl, int j, int32_t pos)
{
	ctl->slew[j].pos = pos;
	ctl->slew[j].vel = 0;
}

static void begin_rest(struct so101_ctl *ctl, uint64_t now_us)
{
	ctl->mode = SO101_MODE_RESTING;
	ctl->rest_start_us = now_us;
	for (int j = 0; j < SO101_NJOINT; j++) {
		ctl->rest_from[j] = ctl->slew[j].pos;
		ctl->target[j] = ctl->cfg.lim[j].rest;
	}
}

static enum so101_mode running_mode(const struct so101_ctl *ctl)
{
	return any_fault(ctl) ? SO101_MODE_PAUSED : SO101_MODE_LIVE;
}

void so101_ctl_start(struct so101_ctl *ctl, const struct so101_obs *present,
		     const bool torque_on[SO101_NJOINT],
		     const struct so101_state *restored, uint64_t now_us,
		     uint64_t now_mono_ns, struct so101_start_report *rep)
{
	memset(rep, 0, sizeof *rep);
	ctl->obs = *present;
	for (int j = 0; j < SO101_NJOINT; j++) {
		ctl->torque[j] = torque_on[j];
		ctl->torque_known[j] = present->ok[j];
		if (!present->ok[j]) {
			/* Unknown position: never command it until it answers. */
			ctl->faulted[j] = true;
			ctl->next_probe_us[j] = now_us;
			rep->missing_mask |= 1u << j;
			continue;
		}
		hold_at(ctl, j, present->pos[j]);
		ctl->target[j] = so101_clamp(&ctl->cfg.lim[j], present->pos[j],
					     NULL);
	}
	ctl->mode = running_mode(ctl);
	if (restored) {
		bool fresh = restored->mono_ns <= now_mono_ns &&
			     now_mono_ns - restored->mono_ns <=
				     (uint64_t)ctl->cfg.resume_window_ms *
					     SO101_NSEC_PER_MSEC;
		rep->prev_pid = restored->pid;
		rep->prev_clean = restored->clean != 0;
		if (restored->mono_ns <= now_mono_ns)
			rep->state_age_ms = (now_mono_ns - restored->mono_ns) /
					    SO101_NSEC_PER_MSEC;
		ctl->seq = restored->seq + 1;
		if (fresh) {
			rep->resumed = true;
			for (int j = 0; j < SO101_NJOINT; j++)
				if (!ctl->faulted[j])
					ctl->target[j] = so101_clamp(
						&ctl->cfg.lim[j],
						restored->target[j], NULL);
			if (restored->mode == SO101_MODE_RESTING ||
			    restored->mode == SO101_MODE_REST)
				begin_rest(ctl, now_us);
		}
	}
	for (int j = 0; j < SO101_NJOINT; j++) {
		int32_t delta;
		if (ctl->faulted[j])
			continue;
		delta = (int32_t)lround(ctl->slew[j].pos) - present->pos[j];
		if (delta < 0)
			delta = -delta;
		if (delta > rep->max_delta)
			rep->max_delta = delta;
	}
	rep->resumed_seq = ctl->seq;
	ctl->last_goal_us = now_us;
	ctl->last_step_us = now_us;
}

void so101_ctl_plan(struct so101_ctl *ctl, uint64_t now_us,
		    struct so101_plan *plan)
{
	plan->probe = -1;
	for (int j = 0; j < SO101_NJOINT; j++) {
		plan->read[j] = !ctl->faulted[j];
		if (ctl->faulted[j] && plan->probe < 0 &&
		    now_us >= ctl->next_probe_us[j]) {
			plan->probe = j;
			ctl->next_probe_us[j] =
				now_us + (uint64_t)ctl->cfg.fault_retry_ms *
						 SO101_USEC_PER_MSEC;
		}
	}
}

/*
 * A servo that was silent at start comes back: its torque register was
 * never read. Give it the torque the mode wants, set in place: the same
 * cycle writes goal = where it is first, then torque enable, so it cannot
 * move. Without this it would stay torque "off" in our books and every goal
 * for it would be dropped for the life of the driver.
 */
static void adopt_torque(struct so101_ctl *ctl, int j)
{
	bool want = ctl->mode != SO101_MODE_REST || ctl->cfg.lim[j].rest_torque;

	ctl->torque_known[j] = true;
	ctl->torque[j] = want;
	ctl->pending_torque[j] = true;
}

/* Fold one observation into fault tracking and the last-good values. */
static void observe(struct so101_ctl *ctl, const struct so101_obs *obs,
		    struct so101_cmd *cmd)
{
	for (int j = 0; j < SO101_NJOINT; j++) {
		if (obs->ok[j]) {
			ctl->obs.ok[j] = true;
			ctl->obs.pos[j] = obs->pos[j];
			ctl->obs.load[j] = obs->load[j];
			ctl->obs.temp[j] = obs->temp[j];
			ctl->obs.volt[j] = obs->volt[j];
			ctl->misses[j] = 0;
			if (ctl->faulted[j]) {
				/* Back: hold where it really is; its next goal
				 * moves it. Nothing chases a stale target. */
				ctl->faulted[j] = false;
				hold_at(ctl, j, obs->pos[j]);
				ctl->target[j] = so101_clamp(&ctl->cfg.lim[j],
							     obs->pos[j], NULL);
				cmd->recovered_mask |= 1u << j;
				if (!ctl->torque_known[j])
					adopt_torque(ctl, j);
			}
			continue;
		}
		if (ctl->faulted[j])
			continue;
		if (++ctl->misses[j] >= ctl->cfg.fault_misses) {
			ctl->faulted[j] = true;
			ctl->obs.ok[j] = false;
			ctl->next_probe_us[j] = 0;
			cmd->faulted_mask |= 1u << j;
		}
	}
}

static double smoothstep(double t)
{
	if (t <= 0)
		return 0;
	if (t >= 1)
		return 1;
	return t * t * (3.0 - 2.0 * t);
}

static void slew_joint(struct so101_ctl *ctl, int j, double target, double dt)
{
	const struct so101_limits *lim = &ctl->cfg.lim[j];
	so101_slew_step(&ctl->slew[j], target, lim->speed,
			lim->accel * SO101_ACCEL_UNIT, dt);
}

static void step_resting(struct so101_ctl *ctl, uint64_t now_us, double dt,
			 struct so101_cmd *cmd)
{
	double ramp_us = (double)ctl->cfg.rest_ramp_ms * SO101_USEC_PER_MSEC;
	double t = ramp_us > 0 ? (double)(now_us - ctl->rest_start_us) / ramp_us
			       : 1.0;
	double ease = smoothstep(t);
	bool arrived = t >= 1.0;

	for (int j = 0; j < SO101_NJOINT; j++) {
		double rest = ctl->cfg.lim[j].rest;
		double want = ctl->rest_from[j] + (rest - ctl->rest_from[j]) * ease;
		if (ctl->faulted[j])
			continue;
		slew_joint(ctl, j, want, dt);
		if (fabs(ctl->slew[j].pos - rest) > REST_ARRIVED_TICKS)
			arrived = false;
	}
	if (!arrived)
		return;
	ctl->mode = SO101_MODE_REST;
	cmd->rest_reached = true;
	for (int j = 0; j < SO101_NJOINT; j++) {
		if (ctl->cfg.lim[j].rest_torque || !ctl->torque[j])
			continue;
		ctl->torque[j] = false;
		ctl->pending_torque[j] = true;
	}
}

void so101_ctl_step(struct so101_ctl *ctl, const struct so101_obs *obs,
		    uint64_t now_us, struct so101_cmd *cmd)
{
	uint64_t gap = now_us > ctl->last_step_us ? now_us - ctl->last_step_us
						  : ctl->cfg.period_us;
	uint64_t max_gap = (uint64_t)ctl->cfg.period_us * SO101_MAX_STEP_PERIODS;
	double dt;
	bool sending;

	memset(cmd, 0, sizeof *cmd);
	if (gap > max_gap)
		gap = max_gap;
	dt = (double)gap / (double)SO101_USEC_PER_SEC;
	ctl->last_step_us = now_us;
	observe(ctl, obs, cmd);

	if (ctl->mode == SO101_MODE_LIVE || ctl->mode == SO101_MODE_PAUSED)
		ctl->mode = running_mode(ctl);
	if (ctl->mode == SO101_MODE_LIVE && ctl->writers > 0 &&
	    ctl->cfg.client_timeout_ms > 0 && now_us > ctl->last_goal_us &&
	    now_us - ctl->last_goal_us >
		    (uint64_t)ctl->cfg.client_timeout_ms * SO101_USEC_PER_MSEC) {
		begin_rest(ctl, now_us);
		cmd->watchdog = true;
	}

	/* Decided before the step: the cycle that reaches rest still sends
	 * its final goals. */
	sending = ctl->mode == SO101_MODE_LIVE ||
		  ctl->mode == SO101_MODE_PAUSED ||
		  ctl->mode == SO101_MODE_RESTING;
	switch (ctl->mode) {
	case SO101_MODE_LIVE:
		for (int j = 0; j < SO101_NJOINT; j++)
			if (!ctl->faulted[j])
				slew_joint(ctl, j, ctl->target[j], dt);
		break;
	case SO101_MODE_PAUSED:
		for (int j = 0; j < SO101_NJOINT; j++)
			ctl->slew[j].vel = 0; /* hold what was commanded */
		break;
	case SO101_MODE_RESTING:
		step_resting(ctl, now_us, dt, cmd);
		break;
	case SO101_MODE_STARTING:
	case SO101_MODE_REST:
		break;
	}

	for (int j = 0; j < SO101_NJOINT; j++) {
		const struct so101_limits *lim = &ctl->cfg.lim[j];
		cmd->goal[j] = so101_clamp(lim, (int32_t)lround(ctl->slew[j].pos),
					   NULL);
		cmd->speed[j] = (uint16_t)lim->speed;
		cmd->write[j] = !ctl->faulted[j] && ctl->torque[j];
		if (ctl->pending_torque[j] && !ctl->faulted[j]) {
			cmd->set_torque[j] = true;
			cmd->torque[j] = ctl->torque[j];
			ctl->pending_torque[j] = false;
		}
	}
	cmd->send = sending;
	if (cmd->send)
		ctl->seq++;
}

/* A client wants to move: leave rest, holding every joint where it is. */
static void wake(struct so101_ctl *ctl)
{
	if (ctl->mode != SO101_MODE_RESTING && ctl->mode != SO101_MODE_REST)
		return;
	for (int j = 0; j < SO101_NJOINT; j++) {
		if (ctl->faulted[j])
			continue;
		if (!ctl->torque[j]) {
			hold_at(ctl, j, ctl->obs.pos[j]);
			ctl->torque[j] = true;
			ctl->pending_torque[j] = true;
		}
		ctl->target[j] = so101_clamp(&ctl->cfg.lim[j],
					     (int32_t)lround(ctl->slew[j].pos),
					     NULL);
	}
	ctl->mode = running_mode(ctl);
}

int32_t so101_ctl_set_goal(struct so101_ctl *ctl, int j, int32_t goal,
			   uint64_t now_us, bool *clamped)
{
	int32_t applied;

	if (j < 0 || j >= SO101_NJOINT)
		return 0;
	wake(ctl);
	applied = so101_clamp(&ctl->cfg.lim[j], goal, clamped);
	ctl->target[j] = applied;
	ctl->last_goal_us = now_us;
	return applied;
}

void so101_ctl_set_torque(struct so101_ctl *ctl, int j, bool on)
{
	if (j < 0 || j >= SO101_NJOINT || ctl->torque[j] == on)
		return;
	if (on) {
		/* Energise in place: the goal register still holds whatever
		 * was last written, so overwrite it with where we are. */
		hold_at(ctl, j, ctl->obs.pos[j]);
		ctl->target[j] = so101_clamp(&ctl->cfg.lim[j], ctl->obs.pos[j],
					     NULL);
	}
	ctl->torque[j] = on;
	ctl->pending_torque[j] = true;
}

const char *so101_ctl_set_limits(struct so101_ctl *ctl, int j,
				 const struct so101_limits *lim)
{
	const char *why;

	if (j < 0 || j >= SO101_NJOINT)
		return "no such joint";
	why = so101_limits_check(lim);
	if (why)
		return why;
	ctl->cfg.lim[j] = *lim;
	ctl->target[j] = so101_clamp(lim, ctl->target[j], NULL);
	return NULL;
}

void so101_ctl_open_writer(struct so101_ctl *ctl, uint64_t now_us)
{
	ctl->writers++;
	ctl->last_goal_us = now_us;
}

bool so101_ctl_close_writer(struct so101_ctl *ctl, uint64_t now_us,
			    uint64_t opened_us)
{
	if (ctl->writers == 0)
		return false;
	ctl->writers--;
	if (ctl->writers > 0)
		return false;
	if (now_us < opened_us ||
	    now_us - opened_us <
		    (uint64_t)ctl->cfg.session_ms * SO101_USEC_PER_MSEC)
		return false;
	if (ctl->mode != SO101_MODE_LIVE && ctl->mode != SO101_MODE_PAUSED)
		return false;
	begin_rest(ctl, now_us);
	return true;
}

void so101_ctl_snapshot(const struct so101_ctl *ctl, uint32_t pid,
			uint64_t mono_ns, struct so101_state *st)
{
	memset(st, 0, sizeof *st);
	st->seq = ctl->seq;
	st->mono_ns = mono_ns;
	st->pid = pid;
	st->mode = (uint8_t)ctl->mode;
	for (int j = 0; j < SO101_NJOINT; j++) {
		st->target[j] = ctl->target[j];
		st->commanded[j] = (int32_t)lround(ctl->slew[j].pos);
	}
}
