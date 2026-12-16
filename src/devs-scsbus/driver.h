/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * devs-scsbus: QNX 8.0 resource manager for a Feetech serial-bus servo arm.
 *
 * Threads (see `pidin -p devs-scsbus`):
 *   1  dispatch    answers open/read/write/close on /dev/so101/... at the
 *                  client's priority (QNX priority inheritance)
 *   2  bus loop    SCHED_FIFO, blocked on a 2 ms timer pulse; owns the UART
 *
 * Every decision lives in the portable core (src/libscs/so101_ctl.c); this
 * directory is only the QNX glue. Shared state is guarded by one mutex,
 * held for microseconds, never across bus I/O. QNX mutexes inherit
 * priority, so a dispatch thread holding it cannot stall the loop for long.
 */
#ifndef DEVS_SCSBUS_DRIVER_H
#define DEVS_SCSBUS_DRIVER_H

/* Our node and OCB types, named before any QNX header: <sys/resmgr.h>
 * (pulled in by <sys/dispatch.h>) makes RESMGR_HANDLE_T and RESMGR_OCB_T
 * void unless they are already defined, so define all four, and include
 * <sys/iofunc.h> first. */
struct so101_node;
struct so101_ocb;
#define IOFUNC_ATTR_T struct so101_node
#define IOFUNC_OCB_T struct so101_ocb
#define RESMGR_HANDLE_T struct so101_node
#define RESMGR_OCB_T struct so101_ocb

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>

#include "scs_bus.h"
#include "so101_ctl.h"
#include "so101_events.h"
#include "so101_state.h"
#include "so101_stats.h"

#define DRV_NAME "devs-scsbus"
#define DRV_VERSION "1.0.0"

#define DRV_DEFAULT_DEVICE "/dev/ser1"
#define DRV_DEFAULT_BAUD 1000000u
#define DRV_DEFAULT_PRIO 50
#define DRV_DEFAULT_ROOT "/dev/so101"
#define DRV_DEFAULT_LIMITS "/etc/so101/limits.conf"
#define DRV_DEFAULT_SHM "/so101.state" /* /dev/shmem/so101.state */
#define DRV_MAX_CLIENTS 16
#define DRV_PROC_NAME_MAX 32
#define DRV_EEPROM_WAIT_MS 200u
#define DRV_PATH_MAX 96
#define DRV_CRASH_WINDOW_MS 10000u /* older state: not a restart */

/* Node kinds under /dev/so101/<joint>/ and /dev/so101/. */
enum node_kind {
	NODE_GOAL,
	NODE_POSITION,
	NODE_LOAD,
	NODE_TEMP,
	NODE_LIMITS,
	NODE_TORQUE,
	NODE_ID,
	NODE_JOINT_KINDS, /* count of per-joint kinds */
	NODE_STATUS = NODE_JOINT_KINDS,
	NODE_TIMING,
	NODE_EVENTS,
	NODE_CLIENTS,
	NODE_KINDS
};
#define DRV_TOP_NODES (NODE_KINDS - NODE_JOINT_KINDS)
#define DRV_NODES (SO101_NJOINT * NODE_JOINT_KINDS + DRV_TOP_NODES)

/* Custom permissions, class "so101" in etc/secpol/so101.pol. */
enum drv_perm {
	PERM_READ,
	PERM_WRITE_GOAL,
	PERM_WRITE_LIMITS,
	PERM_TORQUE,
	PERM_WRITE_ID,
	PERM_COUNT
};

struct so101_node {
	iofunc_attr_t attr; /* must be first: iofunc uses it as the attr */
	struct so101_drv *drv;
	int joint;          /* -1 for top-level nodes */
	enum node_kind kind;
	int attach_id;
};

struct so101_ocb {
	iofunc_ocb_t hdr; /* must be first */
	pid_t pid;
	uint64_t opened_us;
	bool goal_writer; /* counted as a writer by the control core */
	char *snap;       /* what this open is reading, built at offset 0 */
	size_t snap_len;
};

struct drv_client {
	pid_t pid;
	unsigned opens;
	char name[DRV_PROC_NAME_MAX];
	const char *rights; /* "all", "goals" or "read" */
};

/* An EEPROM change, done by the loop thread between cycles. */
struct drv_eeprom_req {
	bool pending;
	bool done;
	int joint;
	uint8_t new_id;
	int result; /* errno-style: EOK, EIO, ... */
};

struct drv_opts {
	const char *device;
	uint32_t baud;
	int prio;
	uint32_t period_us;
	const char *root;
	const char *limits_path;
	const char *shm_name;
	bool echo;
	bool verbose;
};

struct so101_drv {
	struct drv_opts opt;
	pid_t pid;
	uint64_t start_mono_ns;
	/* When this run's downtime began: the previous driver's last saved
	 * cycle after a crash, else our own exec. */
	uint64_t down_since_ns;

	pthread_mutex_t lock; /* guards everything below until "loop only" */
	pthread_cond_t eeprom_cv;
	struct so101_ctl ctl;
	struct so101_stats stats;
	struct scs_bus_counters bus_count; /* copied from the loop each cycle */
	struct drv_client clients[DRV_MAX_CLIENTS];
	struct drv_eeprom_req eeprom;
	uint8_t ids[SO101_NJOINT];
	bool running;

	pthread_mutex_t ev_lock; /* guards events only */
	struct so101_events events;

	/* loop only */
	struct scs_posix_port port;
	struct scs_bus bus;
	struct so101_state_slots *shm;
	int loop_chid;
	int loop_coid;
	pthread_t loop_tid;

	/* dispatch only */
	dispatch_t *dpp;
	struct so101_node nodes[DRV_NODES];
};

/* log.c: slog2 + the events ring + stderr in -v mode. kind < 0: log only. */
#define DRV_LOG_ONLY (-1)
void drv_log_init(struct so101_drv *d);
void drv_log(struct so101_drv *d, int kind, const char *fmt, ...)
	__attribute__((format(printf, 3, 4)));
void drv_trace(int event, uint32_t a, uint32_t b);
enum drv_trace_event {
	TRACE_CYCLE_START,
	TRACE_CYCLE_END,
	TRACE_FAULT,
	TRACE_RECOVER,
	TRACE_REST,
	TRACE_START,
};

/* perm.c: secpol custom permissions. */
int drv_perm_init(void);
bool drv_perm_allows(resmgr_context_t *ctp, enum drv_perm perm);
const char *drv_perm_name(enum drv_perm perm);

/* shm.c: the restart state in shared memory. */
int drv_shm_open(struct so101_drv *d);
void drv_shm_save(struct so101_drv *d, const struct so101_state *st);

/* rest.c: client sessions, client table, rest on last close. */
void drv_client_opened(struct so101_drv *d, struct so101_ocb *ocb,
		       resmgr_context_t *ctp, bool goal_writer);
void drv_client_closed(struct so101_drv *d, struct so101_ocb *ocb);
size_t drv_clients_format(struct so101_drv *d, char *buf, size_t cap);
uint32_t drv_clients_count(struct so101_drv *d);
void drv_proc_name(pid_t pid, char *out, size_t cap);

/* resmgr.c */
int drv_resmgr_attach(struct so101_drv *d);
void drv_resmgr_detach(struct so101_drv *d);

/* loop.c */
int drv_scan(struct so101_drv *d, struct so101_obs *present,
	     bool torque_on[SO101_NJOINT]);
int drv_loop_start(struct so101_drv *d);
void drv_loop_stop(struct so101_drv *d);
int drv_eeprom_set_id(struct so101_drv *d, int joint, uint8_t new_id);

#endif /* DEVS_SCSBUS_DRIVER_H */
