/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The control core: everything the driver decides, with no I/O and no clock
 * of its own, so every behaviour is a deterministic unit test.
 *
 * Each 2 ms cycle the driver reads all servos, hands the observation to
 * so101_ctl_step() and writes back what it returns. In between, client
 * requests (goal, torque, limits writes; opens and closes) arrive through the
 * other calls. The caller serialises access (one mutex in the driver).
 *
 * Modes:
 *   live     goals are followed through the slew limiter
 *   paused   a servo stopped answering: every joint holds, goals are kept
 *   resting  the last client left: easing to the rest pose
 *   rest     at rest; torque off except joints marked to hold
 */
#ifndef SO101_CTL_H
#define SO101_CTL_H

#include "so101_joint.h"
#include "so101_state.h"

#include <stdbool.h>
#include <stdint.h>

enum so101_mode {
	SO101_MODE_STARTING = 0,
	SO101_MODE_LIVE = 1,
	SO101_MODE_PAUSED = 2,
	SO101_MODE_RESTING = 3,
	SO101_MODE_REST = 4,
};

const char *so101_mode_name(enum so101_mode mode);

#define SO101_DEFAULT_PERIOD_US 2000u
#define SO101_DEFAULT_REST_RAMP_MS 1500u
#define SO101_DEFAULT_CLIENT_TIMEOUT_MS 1000u
#define SO101_DEFAULT_SESSION_MS 1000u
#define SO101_DEFAULT_FAULT_MISSES 3u
#define SO101_DEFAULT_FAULT_RETRY_MS 100u
#define SO101_DEFAULT_RESUME_WINDOW_MS 1000u
/* The longest gap one step integrates over; a stalled loop must not turn
 * into one big jump when it wakes up. */
#define SO101_MAX_STEP_PERIODS 4u

struct so101_ctl_cfg {
	struct so101_limits lim[SO101_NJOINT];
	uint32_t period_us;
	uint32_t rest_ramp_ms;      /* ease to rest over this long */
	uint32_t client_timeout_ms; /* writer silent this long -> rest; 0 off */
	uint32_t session_ms;        /* writer open this long is a session */
	uint32_t fault_misses;      /* missed replies before a servo faults */
	uint32_t fault_retry_ms;    /* probe a faulted servo this often */
	uint32_t resume_window_ms;  /* saved targets younger than this resume */
};

/* Fill timing defaults; limits are left for the caller (limits.conf). */
void so101_ctl_default_cfg(struct so101_ctl_cfg *cfg);

/* One cycle's reading. ok[j] false: servo j gave no usable reply. */
struct so101_obs {
	bool ok[SO101_NJOINT];
	int32_t pos[SO101_NJOINT];  /* ticks */
	int32_t load[SO101_NJOINT]; /* signed, 0.1 % of max torque */
	int32_t temp[SO101_NJOINT]; /* degrees C */
	int32_t volt[SO101_NJOINT]; /* 0.1 V */
};

/* Which servos to talk to this cycle. */
struct so101_plan {
	bool read[SO101_NJOINT]; /* include in the sync read */
	int probe;               /* faulted joint to retry this cycle, or -1 */
};

/* What to send this cycle, and what happened (for the event log). */
struct so101_cmd {
	bool send;                      /* sync-write goals this cycle */
	bool write[SO101_NJOINT];       /* joint j is in the sync write */
	int32_t goal[SO101_NJOINT];
	uint16_t speed[SO101_NJOINT];
	bool set_torque[SO101_NJOINT];  /* write torque enable for joint j */
	bool torque[SO101_NJOINT];
	uint32_t faulted_mask;          /* joints that faulted this cycle */
	uint32_t recovered_mask;        /* joints that came back */
	bool watchdog;                  /* client went silent: resting */
	bool rest_reached;
};

struct so101_start_report {
	int32_t max_delta;     /* largest |first command - present|, ticks */
	bool resumed;          /* saved targets were young enough to keep */
	uint64_t resumed_seq;  /* first seq of this run */
	uint64_t state_age_ms; /* age of the saved state, if any */
	uint32_t prev_pid;     /* driver that wrote it */
	bool prev_clean;       /* it shut down on purpose */
	uint32_t missing_mask; /* servos that did not answer at start */
};

struct so101_ctl {
	struct so101_ctl_cfg cfg;
	enum so101_mode mode;
	int32_t target[SO101_NJOINT];
	struct so101_slew slew[SO101_NJOINT];
	bool torque[SO101_NJOINT];
	bool torque_known[SO101_NJOINT]; /* false: missing at start, unread */
	bool pending_torque[SO101_NJOINT];
	struct so101_obs obs; /* last good value per joint */
	uint32_t misses[SO101_NJOINT];
	bool faulted[SO101_NJOINT];
	uint64_t next_probe_us[SO101_NJOINT];
	uint32_t writers;
	uint64_t last_goal_us;
	uint64_t rest_start_us;
	double rest_from[SO101_NJOINT];
	uint64_t last_step_us;
	uint64_t seq;
};

void so101_ctl_init(struct so101_ctl *ctl, const struct so101_ctl_cfg *cfg);

/*
 * Begin control from what the servos report right now. The first command
 * equals the present position (hold, don't chase). Saved targets younger
 * than resume_window_ms are kept so the motion continues, ramped from where
 * the arm actually is. restored may be NULL.
 */
void so101_ctl_start(struct so101_ctl *ctl, const struct so101_obs *present,
		     const bool torque_on[SO101_NJOINT],
		     const struct so101_state *restored, uint64_t now_us,
		     uint64_t now_mono_ns, struct so101_start_report *rep);

void so101_ctl_plan(struct so101_ctl *ctl, uint64_t now_us,
		    struct so101_plan *plan);
void so101_ctl_step(struct so101_ctl *ctl, const struct so101_obs *obs,
		    uint64_t now_us, struct so101_cmd *cmd);

/* A client goal. Returns the clamped value now targeted; *clamped says if
 * it differs from what was asked. Wakes the arm if it was resting. */
int32_t so101_ctl_set_goal(struct so101_ctl *ctl, int j, int32_t goal,
			   uint64_t now_us, bool *clamped);
/* Setup tools only: torque on/off. Turning on holds where the joint is. */
void so101_ctl_set_torque(struct so101_ctl *ctl, int j, bool on);
/* Setup tools only. Returns NULL or why the limits are invalid. */
const char *so101_ctl_set_limits(struct so101_ctl *ctl, int j,
				 const struct so101_limits *lim);

void so101_ctl_open_writer(struct so101_ctl *ctl, uint64_t now_us);
/* Returns true if this close started the rest pose: the last writer left
 * after holding its goal open for at least session_ms. One-shot writers
 * such as `echo 2400 > goal` never trigger it. */
bool so101_ctl_close_writer(struct so101_ctl *ctl, uint64_t now_us,
			    uint64_t opened_us);

uint32_t so101_ctl_fault_mask(const struct so101_ctl *ctl);
void so101_ctl_snapshot(const struct so101_ctl *ctl, uint32_t pid,
			uint64_t mono_ns, struct so101_state *st);

#endif /* SO101_CTL_H */
