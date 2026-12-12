/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The bus loop: one SCHED_FIFO thread, woken every 2 ms by a timer pulse.
 * Each cycle: sync-read all six servos, let the control core decide, sync-
 * write the goals, save the restart state. It is the only thread that
 * touches the UART, so the half-duplex bus needs no lock.
 */
#include "driver.h"

#include "so101_cycle.h"
#include "so101_time.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/neutrino.h>
#include <time.h>

#define PULSE_TICK (_PULSE_CODE_MINAVAIL)
#define PULSE_STOP (_PULSE_CODE_MINAVAIL + 1)
#define MODEL_NAME_MAX 16
#define VOLT_DIV 10

static void model_name(uint16_t model, char *out, size_t cap)
{
	if (model == SCS_MODEL_STS3215)
		snprintf(out, cap, "STS3215");
	else
		snprintf(out, cap, "model %u", (unsigned)model);
}

int drv_scan(struct so101_drv *d, struct so101_obs *present,
	     bool torque_on[SO101_NJOINT])
{
	int answered = 0;

	memset(present, 0, sizeof *present);
	drv_log(d, DRV_LOG_ONLY, "scan id name          model   fw   pos  volt temp");
	for (int j = 0; j < SO101_NJOINT; j++) {
		uint8_t id = d->ids[j], fw[2], fb[SCS_FEEDBACK_LEN], torque;
		uint16_t model;
		char mname[MODEL_NAME_MAX];

		torque_on[j] = false;
		if (scs_bus_read_u16(&d->bus, id, SCS_REG_MODEL, &model) != SCS_OK ||
		    scs_bus_read(&d->bus, id, SCS_REG_FW_MAJOR, fw, sizeof fw,
				 NULL) != SCS_OK ||
		    scs_bus_read(&d->bus, id, SCS_FEEDBACK_ADDR, fb, sizeof fb,
				 NULL) != SCS_OK ||
		    scs_bus_read(&d->bus, id, SCS_REG_TORQUE_ENABLE, &torque, 1,
				 NULL) != SCS_OK) {
			drv_log(d, SO101_EV_BUS,
				"scan id %u %s: no answer (check its cable and "
				"that its id is %u)",
				id, so101_joints[j].name, id);
			continue;
		}
		so101_decode_feedback(fb, present, j);
		torque_on[j] = torque != 0;
		model_name(model, mname, sizeof mname);
		drv_log(d, DRV_LOG_ONLY, "%4u %-13s %-7s %u.%02u %4d %2d.%dV %3dC",
			id, so101_joints[j].name, mname, fw[0], fw[1],
			(int)present->pos[j], (int)present->volt[j] / VOLT_DIV,
			(int)present->volt[j] % VOLT_DIV, (int)present->temp[j]);
		answered++;
	}
	return answered;
}

/* Joint names in mask, for log lines. */
static void mask_names(uint32_t mask, const uint8_t *ids, char *out,
		       size_t cap)
{
	size_t used = 0;
	out[0] = '\0';
	for (int j = 0; j < SO101_NJOINT; j++) {
		int n;
		if (!(mask & (1u << j)))
			continue;
		n = snprintf(out + used, cap - used, "%sid %u (%s)",
			     used ? ", " : "", ids[j], so101_joints[j].name);
		if (n < 0 || (size_t)n >= cap - used)
			return;
		used += (size_t)n;
	}
}

static int popcount6(uint32_t mask)
{
	int n = 0;
	for (int j = 0; j < SO101_NJOINT; j++)
		n += (mask >> j) & 1u;
	return n;
}

static void log_cycle_events(struct so101_drv *d, const struct so101_cmd *cmd,
			     uint32_t fault_mask, const uint8_t *ids)
{
	char names[128];

	if (cmd->faulted_mask) {
		mask_names(cmd->faulted_mask, ids, names, sizeof names);
		drv_trace(TRACE_FAULT, cmd->faulted_mask, 0);
		drv_log(d, SO101_EV_BUS,
			"%s stopped answering; goals paused, retrying every %u "
			"ms (%d of %d answering)",
			names, (unsigned)d->ctl.cfg.fault_retry_ms,
			SO101_NJOINT - popcount6(fault_mask), SO101_NJOINT);
	}
	if (cmd->recovered_mask) {
		mask_names(cmd->recovered_mask, ids, names, sizeof names);
		drv_trace(TRACE_RECOVER, cmd->recovered_mask, 0);
		drv_log(d, SO101_EV_BUS,
			"%s answering again; holding where it is%s", names,
			fault_mask ? "" : ", goals resumed");
	}
	if (cmd->watchdog)
		drv_log(d, SO101_EV_REST,
			"no goal from any client for %u ms; rest pose in %u ms",
			(unsigned)d->ctl.cfg.client_timeout_ms,
			(unsigned)d->ctl.cfg.rest_ramp_ms);
	if (cmd->rest_reached) {
		int off = 0;
		for (int j = 0; j < SO101_NJOINT; j++)
			off += cmd->set_torque[j] && !cmd->torque[j];
		drv_log(d, SO101_EV_REST,
			"rest pose reached; torque off on %d joints, %d hold", off,
			SO101_NJOINT - off);
	}
}

/* ID change: unlock EEPROM, write the id, verify, lock again. */
static int do_set_id(struct so101_drv *d, int j, uint8_t new_id)
{
	uint8_t old = d->ids[j];
	int rc;

	if (scs_bus_write_u8(&d->bus, old, SCS_REG_LOCK, 0) != SCS_OK)
		return EIO;
	rc = scs_bus_write_u8(&d->bus, old, SCS_REG_ID, new_id);
	/* The acknowledgement may come from the new id; verify instead. */
	if (rc != SCS_OK && rc != SCS_E_ID && rc != SCS_E_TIMEOUT)
		return EIO;
	if (scs_bus_ping(&d->bus, new_id, NULL) != SCS_OK)
		return EIO;
	(void)scs_bus_write_u8(&d->bus, new_id, SCS_REG_LOCK, 1);
	return EOK;
}

static void run_eeprom(struct so101_drv *d, const struct drv_eeprom_req *req)
{
	uint8_t old = d->ids[req->joint];
	int result = do_set_id(d, req->joint, req->new_id);

	pthread_mutex_lock(&d->lock);
	if (result == EOK)
		d->ids[req->joint] = req->new_id;
	d->eeprom.result = result;
	d->eeprom.done = true;
	pthread_cond_broadcast(&d->eeprom_cv);
	pthread_mutex_unlock(&d->lock);
	drv_log(d, SO101_EV_STATE, "%s id %u -> %u: %s",
		so101_joints[req->joint].name, old, req->new_id,
		result == EOK ? "done" : "failed, id unchanged");
}

static uint64_t mono_us(void)
{
	return so101_mono_us();
}

static void run_cycle(struct so101_drv *d, uint64_t now_us, int64_t err_ns)
{
	struct so101_plan plan;
	struct so101_obs obs;
	struct so101_cmd cmd;
	struct so101_state st;
	struct drv_eeprom_req req = { 0 };
	uint8_t ids[SO101_NJOINT];
	uint32_t fault_mask, rtt;

	drv_trace(TRACE_CYCLE_START, (uint32_t)d->ctl.seq, (uint32_t)err_ns);
	pthread_mutex_lock(&d->lock);
	so101_ctl_plan(&d->ctl, now_us, &plan);
	memcpy(ids, d->ids, sizeof ids);
	pthread_mutex_unlock(&d->lock);

	rtt = so101_cycle_read(&d->bus, ids, &plan, &obs, mono_us);

	pthread_mutex_lock(&d->lock);
	so101_ctl_step(&d->ctl, &obs, now_us, &cmd);
	so101_stats_add(&d->stats, err_ns, rtt);
	d->bus_count = d->bus.count;
	so101_ctl_snapshot(&d->ctl, (uint32_t)d->pid, so101_mono_ns(), &st);
	fault_mask = so101_ctl_fault_mask(&d->ctl);
	if (d->eeprom.pending) {
		req = d->eeprom;
		d->eeprom.pending = false;
	}
	pthread_mutex_unlock(&d->lock);

	so101_cycle_write(&d->bus, ids, &cmd);
	drv_shm_save(d, &st);
	log_cycle_events(d, &cmd, fault_mask, ids);
	if (req.pending)
		run_eeprom(d, &req);
	drv_trace(TRACE_CYCLE_END, (uint32_t)st.seq, rtt);
}

static void *loop_main(void *arg)
{
	struct so101_drv *d = arg;
	uint64_t period_ns = (uint64_t)d->opt.period_us * SO101_NSEC_PER_USEC;
	uint64_t expected = so101_mono_ns() + period_ns;
	struct _pulse pulse;
	sigset_t all;

	/* Signals belong to the dispatch thread, which shuts down cleanly. */
	sigfillset(&all);
	(void)pthread_sigmask(SIG_BLOCK, &all, NULL);
	for (;;) {
		uint64_t now;
		int64_t err;

		if (MsgReceivePulse(d->loop_chid, &pulse, sizeof pulse, NULL) ==
		    -1) {
			if (errno == EINTR)
				continue;
			drv_log(d, DRV_LOG_ONLY, "loop: MsgReceivePulse: %s",
				strerror(errno));
			break;
		}
		if (pulse.code == PULSE_STOP)
			break;
		if (pulse.code != PULSE_TICK)
			continue;
		now = so101_mono_ns();
		err = (int64_t)(now - expected);
		if (err >= (int64_t)period_ns) {
			/* Whole periods were lost: count them and re-anchor
			 * the schedule rather than chase it. */
			uint64_t lost = (uint64_t)err / period_ns;
			pthread_mutex_lock(&d->lock);
			so101_stats_missed(&d->stats, (uint32_t)lost);
			pthread_mutex_unlock(&d->lock);
			expected += lost * period_ns;
			err -= (int64_t)(lost * period_ns);
		}
		run_cycle(d, now / SO101_NSEC_PER_USEC, err);
		expected += period_ns;
	}
	return NULL;
}

int drv_loop_start(struct so101_drv *d)
{
	struct sigevent ev;
	struct itimerspec its;
	timer_t timer;
	pthread_attr_t attr;
	struct sched_param param;
	int rc;

	d->loop_chid = ChannelCreate(_NTO_CHF_PRIVATE);
	if (d->loop_chid == -1)
		return -1;
	d->loop_coid = ConnectAttach(0, 0, d->loop_chid, _NTO_SIDE_CHANNEL, 0);
	if (d->loop_coid == -1)
		return -1;
	SIGEV_PULSE_INIT(&ev, d->loop_coid, d->opt.prio, PULSE_TICK, 0);
	if (MsgRegisterEvent(&ev, d->loop_coid) == -1)
		drv_log(d, DRV_LOG_ONLY,
			"MsgRegisterEvent: %s (continuing unregistered)",
			strerror(errno));
	if (timer_create(CLOCK_MONOTONIC, &ev, &timer) == -1)
		return -1;
	memset(&its, 0, sizeof its);
	its.it_value.tv_nsec = (long)d->opt.period_us * 1000L;
	its.it_interval = its.it_value;

	pthread_attr_init(&attr);
	pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
	pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
	memset(&param, 0, sizeof param);
	param.sched_priority = d->opt.prio;
	pthread_attr_setschedparam(&attr, &param);
	rc = pthread_create(&d->loop_tid, &attr, loop_main, d);
	pthread_attr_destroy(&attr);
	if (rc != EOK) {
		errno = rc;
		return -1;
	}
	(void)pthread_setname_np(d->loop_tid, "so101-bus-loop");
	if (timer_settime(timer, 0, &its, NULL) == -1)
		return -1;
	return 0;
}

void drv_loop_stop(struct so101_drv *d)
{
	if (d->loop_coid <= 0)
		return;
	(void)MsgSendPulse(d->loop_coid, d->opt.prio, PULSE_STOP, 0);
	(void)pthread_join(d->loop_tid, NULL);
}

int drv_eeprom_set_id(struct so101_drv *d, int joint, uint8_t new_id)
{
	struct timespec deadline;
	int rc = EOK;

	clock_gettime(CLOCK_MONOTONIC, &deadline);
	deadline.tv_nsec += (long)(DRV_EEPROM_WAIT_MS * SO101_NSEC_PER_MSEC);
	if (deadline.tv_nsec >= (long)SO101_NSEC_PER_SEC) {
		deadline.tv_sec++;
		deadline.tv_nsec -= (long)SO101_NSEC_PER_SEC;
	}
	pthread_mutex_lock(&d->lock);
	for (int j = 0; j < SO101_NJOINT; j++) {
		if (j != joint && d->ids[j] == new_id) {
			pthread_mutex_unlock(&d->lock);
			return EEXIST;
		}
	}
	if (d->eeprom.pending) {
		pthread_mutex_unlock(&d->lock);
		return EBUSY;
	}
	d->eeprom = (struct drv_eeprom_req){ .pending = true,
					     .joint = joint,
					     .new_id = new_id };
	while (!d->eeprom.done && rc == EOK)
		rc = pthread_cond_timedwait(&d->eeprom_cv, &d->lock, &deadline);
	if (d->eeprom.done)
		rc = d->eeprom.result;
	else if (rc == ETIMEDOUT)
		rc = EAGAIN; /* still queued; the event log will say how it ends */
	pthread_mutex_unlock(&d->lock);
	return rc;
}
