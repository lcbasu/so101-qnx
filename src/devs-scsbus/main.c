/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * devs-scsbus [-d device] [-b baud] [-p period_us] [-P priority]
 *             [-r root] [-c limits.conf] [-s shm-name] [-e] [-v]
 *
 *   -d  serial device (default /dev/ser1, devc-serpl011 on the Pi 5)
 *   -b  baud (default 1000000, the STS3215 factory rate)
 *   -p  control period in microseconds (default 2000, i.e. 500 Hz)
 *   -P  SCHED_FIFO priority of the bus loop (default 50)
 *   -r  path prefix to attach (default /dev/so101)
 *   -c  joint limits (default /etc/so101/limits.conf)
 *   -s  shared-memory name for restart state (default /so101.state)
 *   -e  the bus adapter echoes what it sends (no TX gating)
 *   -v  also log to stderr
 *
 * Start-up order is what makes a restart safe: read every servo, restore
 * the saved state, set goal := present, and only then attach /dev/so101
 * and start writing.
 */
#include "driver.h"

#include "so101_conf.h"
#include "so101_time.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define PERIOD_MIN_US 500u
#define PERIOD_MAX_US 100000u
#define LOOP_PRIO_MIN 1
#define LOOP_PRIO_MAX 254
#define LIMITS_MAX 4096
#define ERR_MAX 160
#define EXIT_USAGE 2

static volatile sig_atomic_t stop_requested;

static void on_signal(int sig)
{
	(void)sig;
	stop_requested = 1;
}

static void usage(void)
{
	fprintf(stderr,
		"usage: %s [-d device] [-b baud] [-p period_us] [-P priority]\n"
		"       [-r root] [-c limits.conf] [-s shm-name] [-e] [-v]\n",
		DRV_NAME);
}

static int number(const char *s, long lo, long hi, long *out)
{
	char *end;
	long v;
	errno = 0;
	v = strtol(s, &end, 10);
	if (errno || end == s || *end || v < lo || v > hi)
		return -1;
	*out = v;
	return 0;
}

static int parse_args(int argc, char **argv, struct drv_opts *o)
{
	long v;
	int opt;

	o->device = DRV_DEFAULT_DEVICE;
	o->baud = DRV_DEFAULT_BAUD;
	o->prio = DRV_DEFAULT_PRIO;
	o->period_us = SO101_DEFAULT_PERIOD_US;
	o->root = DRV_DEFAULT_ROOT;
	o->limits_path = DRV_DEFAULT_LIMITS;
	o->shm_name = DRV_DEFAULT_SHM;
	while ((opt = getopt(argc, argv, "d:b:p:P:r:c:s:ev")) != -1) {
		switch (opt) {
		case 'd':
			o->device = optarg;
			break;
		case 'b':
			if (number(optarg, 1, 4000000, &v))
				return -1;
			o->baud = (uint32_t)v;
			break;
		case 'p':
			if (number(optarg, PERIOD_MIN_US, PERIOD_MAX_US, &v))
				return -1;
			o->period_us = (uint32_t)v;
			break;
		case 'P':
			if (number(optarg, LOOP_PRIO_MIN, LOOP_PRIO_MAX, &v))
				return -1;
			o->prio = (int)v;
			break;
		case 'r':
			o->root = optarg;
			break;
		case 'c':
			o->limits_path = optarg;
			break;
		case 's':
			o->shm_name = optarg;
			break;
		case 'e':
			o->echo = true;
			break;
		case 'v':
			o->verbose = true;
			break;
		default:
			return -1;
		}
	}
	return optind == argc ? 0 : -1;
}

static int load_limits(struct so101_drv *d, struct so101_ctl_cfg *cfg)
{
	char text[LIMITS_MAX], err[ERR_MAX];
	ssize_t n;
	int fd = open(d->opt.limits_path, O_RDONLY);

	if (fd < 0) {
		drv_log(d, DRV_LOG_ONLY, "cannot open %s: %s", d->opt.limits_path,
			strerror(errno));
		return -1;
	}
	n = read(fd, text, sizeof text);
	(void)close(fd);
	if (n < 0 || (size_t)n == sizeof text) {
		drv_log(d, DRV_LOG_ONLY, "%s: %s", d->opt.limits_path,
			n < 0 ? strerror(errno) : "file too large (4 KiB max)");
		return -1;
	}
	if (so101_conf_parse(text, (size_t)n, cfg->lim, err, sizeof err) != 0) {
		drv_log(d, DRV_LOG_ONLY, "%s: %s", d->opt.limits_path, err);
		return -1;
	}
	drv_log(d, DRV_LOG_ONLY, "limits loaded from %s (%d joints)",
		d->opt.limits_path, SO101_NJOINT);
	return 0;
}

static int init_sync(struct so101_drv *d)
{
	pthread_mutexattr_t ma;
	pthread_condattr_t ca;

	/* Priority inheritance: a dispatch thread holding the lock runs at
	 * the loop's priority while the loop waits for it. */
	if (pthread_mutexattr_init(&ma) != EOK ||
	    pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT) != EOK ||
	    pthread_mutex_init(&d->lock, &ma) != EOK)
		return -1;
	pthread_mutexattr_destroy(&ma);
	if (pthread_condattr_init(&ca) != EOK ||
	    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC) != EOK ||
	    pthread_cond_init(&d->eeprom_cv, &ca) != EOK)
		return -1;
	pthread_condattr_destroy(&ca);
	return 0;
}

/* Read the servos, restore saved state, decide the first command. */
static int start_control(struct so101_drv *d, const struct so101_ctl_cfg *cfg)
{
	struct so101_obs present;
	struct so101_state saved;
	struct so101_start_report rep;
	bool torque[SO101_NJOINT];
	bool have_state = false;
	int answered = drv_scan(d, &present, torque);

	if (answered == 0) {
		drv_log(d, SO101_EV_BUS,
			"no servo answered on %s at %u baud: check power to the "
			"HAT, the cable, and the baud (-b)",
			d->opt.device, (unsigned)d->opt.baud);
		return -1;
	}
	if (drv_shm_open(d) != 0)
		drv_log(d, DRV_LOG_ONLY,
			"shm %s: %s; restarts will hold present position only",
			d->opt.shm_name, strerror(errno));
	else
		have_state = so101_state_load(d->shm, &saved) == SO101_STATE_OK;

	pthread_mutex_lock(&d->lock);
	so101_ctl_init(&d->ctl, cfg);
	so101_ctl_start(&d->ctl, &present, torque, have_state ? &saved : NULL,
			so101_mono_us(), so101_mono_ns(), &rep);
	pthread_mutex_unlock(&d->lock);

	d->down_since_ns = d->start_mono_ns;
	if (have_state && !rep.prev_clean &&
	    rep.state_age_ms < DRV_CRASH_WINDOW_MS)
		d->down_since_ns = saved.mono_ns;
	if (have_state && !rep.prev_clean)
		drv_log(d, SO101_EV_EXIT,
			"%s pid %u stopped without a clean shutdown (state age "
			"%llu ms)",
			DRV_NAME, (unsigned)rep.prev_pid,
			(unsigned long long)rep.state_age_ms);
	drv_log(d, SO101_EV_BUS, "%d of %d servos answered", answered,
		SO101_NJOINT);
	drv_log(d, DRV_LOG_ONLY, "goal := present for %d joints, max delta %d "
				 "ticks; never move on start",
		answered, (int)rep.max_delta);
	if (have_state)
		drv_log(d, DRV_LOG_ONLY, "state: seq %llu age %llu ms%s",
			(unsigned long long)saved.seq,
			(unsigned long long)rep.state_age_ms,
			rep.resumed ? ", targets resumed" : ", too old to resume");
	return (int)rep.max_delta;
}

static void log_attached(struct so101_drv *d, int max_delta)
{
	uint64_t now = so101_mono_ns();
	uint64_t back_ms = (now - d->down_since_ns) / SO101_NSEC_PER_MSEC;
	uint64_t seq;

	pthread_mutex_lock(&d->lock);
	seq = d->ctl.seq;
	pthread_mutex_unlock(&d->lock);
	drv_trace(TRACE_START, (uint32_t)back_ms, (uint32_t)max_delta);
	drv_log(d, SO101_EV_START,
		"%s pid %d attached %s in %llu ms; goal := present, max delta %d "
		"ticks; resumed at seq %llu",
		DRV_NAME, (int)d->pid, d->opt.root, (unsigned long long)back_ms,
		max_delta, (unsigned long long)seq);
}

static void shutdown_clean(struct so101_drv *d)
{
	struct so101_state st;

	drv_loop_stop(d);
	drv_resmgr_detach(d);
	pthread_mutex_lock(&d->lock);
	so101_ctl_snapshot(&d->ctl, (uint32_t)d->pid, so101_mono_ns(), &st);
	pthread_mutex_unlock(&d->lock);
	st.clean = 1;
	drv_shm_save(d, &st);
	drv_log(d, SO101_EV_EXIT, "%s pid %d stopped on request; servos hold "
				  "their last goal",
		DRV_NAME, (int)d->pid);
}

int main(int argc, char **argv)
{
	static struct so101_drv drv;
	struct so101_drv *d = &drv;
	struct so101_ctl_cfg cfg;
	struct scs_bus_cfg bus_cfg;
	struct sigaction sa;
	dispatch_context_t *ctp;
	int max_delta;

	d->start_mono_ns = so101_mono_ns();
	d->pid = getpid();
	if (parse_args(argc, argv, &d->opt) != 0) {
		usage();
		return EXIT_USAGE;
	}
	drv_log_init(d);
	if (init_sync(d) != 0) {
		drv_log(d, DRV_LOG_ONLY, "cannot create locks");
		return EXIT_FAILURE;
	}
	so101_stats_init(&d->stats);
	for (int j = 0; j < SO101_NJOINT; j++)
		d->ids[j] = so101_joints[j].id;
	drv_log(d, DRV_LOG_ONLY, "%s %s bus=%s baud=%u period=%uus prio=%d FIFO",
		DRV_NAME, DRV_VERSION, d->opt.device, (unsigned)d->opt.baud,
		(unsigned)d->opt.period_us, d->opt.prio);

	so101_ctl_default_cfg(&cfg);
	cfg.period_us = d->opt.period_us;
	if (load_limits(d, &cfg) != 0)
		return EXIT_FAILURE;
	if (drv_perm_init() != 0) {
		drv_log(d, DRV_LOG_ONLY, "secpol: cannot look up class so101: %s",
			strerror(errno));
		return EXIT_FAILURE;
	}
	if (scs_posix_open(&d->port, d->opt.device, d->opt.baud) != SCS_OK) {
		drv_log(d, DRV_LOG_ONLY, "cannot open %s at %u baud: %s",
			d->opt.device, (unsigned)d->opt.baud, strerror(errno));
		return EXIT_FAILURE;
	}
	scs_bus_default_cfg(&bus_cfg);
	bus_cfg.echo = d->opt.echo;
	scs_bus_init(&d->bus, scs_posix_port(&d->port), &bus_cfg);
	if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0)
		drv_log(d, DRV_LOG_ONLY,
			"mlockall: %s (page faults may add latency)",
			strerror(errno));

	max_delta = start_control(d, &cfg);
	if (max_delta < 0)
		return EXIT_FAILURE;
	if (drv_resmgr_attach(d) != 0) {
		drv_log(d, DRV_LOG_ONLY, "cannot attach %s: %s", d->opt.root,
			strerror(errno));
		return EXIT_FAILURE;
	}
	if (drv_loop_start(d) != 0) {
		drv_log(d, DRV_LOG_ONLY, "cannot start the bus loop: %s",
			strerror(errno));
		drv_resmgr_detach(d);
		return EXIT_FAILURE;
	}
	drv_log(d, DRV_LOG_ONLY,
		"attached %s: %d joints x %d nodes + %d; loop: sync-read 0x%02X+%u, "
		"sync-write 0x%02X+%u every %u us",
		d->opt.root, SO101_NJOINT, NODE_JOINT_KINDS, DRV_TOP_NODES,
		SCS_FEEDBACK_ADDR, SCS_FEEDBACK_LEN, SCS_COMMAND_ADDR,
		SCS_COMMAND_LEN, (unsigned)d->opt.period_us);
	log_attached(d, max_delta);

	memset(&sa, 0, sizeof sa);
	sa.sa_handler = on_signal;
	sigemptyset(&sa.sa_mask);
	(void)sigaction(SIGTERM, &sa, NULL);
	(void)sigaction(SIGINT, &sa, NULL);

	ctp = dispatch_context_alloc(d->dpp);
	if (!ctp) {
		drv_log(d, DRV_LOG_ONLY, "dispatch_context_alloc: %s",
			strerror(errno));
		shutdown_clean(d);
		return EXIT_FAILURE;
	}
	while (!stop_requested) {
		dispatch_context_t *got = dispatch_block(ctp);
		if (!got) {
			if (errno == EINTR)
				continue;
			drv_log(d, DRV_LOG_ONLY, "dispatch_block: %s",
				strerror(errno));
			break;
		}
		ctp = got;
		(void)dispatch_handler(ctp);
	}
	shutdown_clean(d);
	dispatch_context_free(ctp);
	return EXIT_SUCCESS;
}
