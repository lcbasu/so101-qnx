/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The resource manager: every joint is a directory of small text files.
 *
 *   /dev/so101/<joint>/{goal,position,load,temp,limits,torque,id}
 *   /dev/so101/{status,timing,events,clients}
 *
 * When a program opens one of these paths, the QNX kernel turns open, read,
 * write and close into messages to this process; the handlers below answer
 * them. Formats are owned by src/libscs/so101_text.c.
 */
#include "driver.h"

#include "so101_text.h"
#include "so101_time.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#define SNAP_MAX 16384u   /* events: 64 lines of at most ~200 bytes */
#define WRITE_MAX 96u     /* longest valid write: a limits line */
#define CLAMP_LOG_US 1000000ull /* log a clamp at most once a second */
#define MODE_RO 0444
#define MODE_RW_OWNER 0644
#define MODE_RW_ALL 0666
#define MSG_MAX_SIZE 2048
#define NPARTS_MAX 1

static const char *const kind_names[NODE_KINDS] = {
	[NODE_GOAL] = "goal",       [NODE_POSITION] = "position",
	[NODE_LOAD] = "load",       [NODE_TEMP] = "temp",
	[NODE_LIMITS] = "limits",   [NODE_TORQUE] = "torque",
	[NODE_ID] = "id",           [NODE_STATUS] = "status",
	[NODE_TIMING] = "timing",   [NODE_EVENTS] = "events",
	[NODE_CLIENTS] = "clients",
};

static const mode_t kind_modes[NODE_KINDS] = {
	[NODE_GOAL] = MODE_RW_ALL,     [NODE_POSITION] = MODE_RO,
	[NODE_LOAD] = MODE_RO,         [NODE_TEMP] = MODE_RO,
	[NODE_LIMITS] = MODE_RW_OWNER, [NODE_TORQUE] = MODE_RW_OWNER,
	[NODE_ID] = MODE_RW_OWNER,     [NODE_STATUS] = MODE_RO,
	[NODE_TIMING] = MODE_RO,       [NODE_EVENTS] = MODE_RO,
	[NODE_CLIENTS] = MODE_RO,
};

static resmgr_connect_funcs_t connect_funcs;
static resmgr_io_funcs_t io_funcs;
static uint64_t last_clamp_log_us[SO101_NJOINT];
static struct so101_stats stats_copy; /* dispatch thread only */
static int32_t scratch_err[SO101_STATS_WINDOW];
static uint32_t scratch_rtt[SO101_STATS_WINDOW];

static IOFUNC_OCB_T *ocb_calloc(resmgr_context_t *ctp, IOFUNC_ATTR_T *attr)
{
	(void)ctp;
	(void)attr;
	return calloc(1, sizeof(struct so101_ocb));
}

static void ocb_free(IOFUNC_OCB_T *ocb)
{
	free(ocb->snap);
	free(ocb);
}

static iofunc_funcs_t ocb_funcs = { _IOFUNC_NFUNCS, ocb_calloc, ocb_free };
static iofunc_mount_t mount = { .funcs = &ocb_funcs };

/* The permission a write open needs, or PERM_COUNT if the node is
 * read-only. */
static enum drv_perm write_perm(enum node_kind kind)
{
	switch (kind) {
	case NODE_GOAL:
		return PERM_WRITE_GOAL;
	case NODE_LIMITS:
		return PERM_WRITE_LIMITS;
	case NODE_TORQUE:
		return PERM_TORQUE;
	case NODE_ID:
		return PERM_WRITE_ID;
	default:
		return PERM_COUNT;
	}
}

static int so101_open(resmgr_context_t *ctp, io_open_t *msg,
		      RESMGR_HANDLE_T *node, void *extra)
{
	struct so101_drv *d = node->drv;
	bool wr = (msg->connect.ioflag & _IO_FLAG_WR) != 0;
	enum drv_perm need = wr ? write_perm(node->kind) : PERM_READ;
	struct so101_ocb *ocb;
	int status;

	(void)extra;
	if (need == PERM_COUNT)
		return EROFS;
	if (!drv_perm_allows(ctp, need)) {
		char name[DRV_PROC_NAME_MAX];
		drv_proc_name(ctp->info.pid, name, sizeof name);
		drv_log(d, SO101_EV_CLIENT, "refused %s from pid %d (%s)",
			drv_perm_name(need), (int)ctp->info.pid, name);
		return EACCES;
	}
	status = iofunc_open(ctp, msg, &node->attr, NULL, NULL);
	if (status != EOK)
		return status;
	ocb = calloc(1, sizeof *ocb);
	if (!ocb)
		return ENOMEM;
	status = iofunc_ocb_attach(ctp, msg, &ocb->hdr, &node->attr, NULL);
	if (status != EOK) {
		free(ocb);
		return status;
	}
	drv_client_opened(d, ocb, ctp, wr && node->kind == NODE_GOAL);
	return EOK;
}

static int status_text(struct so101_drv *d, char *buf, size_t cap)
{
	struct so101_status_view v = { 0 };

	pthread_mutex_lock(&d->lock);
	v.joints = SO101_NJOINT;
	v.fault_mask = so101_ctl_fault_mask(&d->ctl);
	for (int j = 0; j < SO101_NJOINT; j++) {
		if (!(v.fault_mask & (1u << j)))
			v.joints_ok++;
		v.ids[j] = d->ids[j];
	}
	v.period_us = d->opt.period_us;
	v.missed = d->stats.missed;
	v.crc_err = d->bus_count.crc_err;
	v.timeouts = d->bus_count.timeouts;
	v.clients = drv_clients_count(d);
	v.seq = d->ctl.seq;
	v.mode = d->ctl.mode;
	pthread_mutex_unlock(&d->lock);
	v.pid = (uint32_t)d->pid;
	v.up_ms = (so101_mono_ns() - d->start_mono_ns) / SO101_NSEC_PER_MSEC;
	return so101_fmt_status(buf, cap, &v);
}

static int timing_text(struct so101_drv *d, char *buf, size_t cap)
{
	struct so101_timing t;
	uint32_t crc;

	/* Copy under the lock (a memcpy), sort outside it: the loop thread
	 * must never wait for a qsort. */
	pthread_mutex_lock(&d->lock);
	stats_copy = d->stats;
	crc = d->bus_count.crc_err;
	pthread_mutex_unlock(&d->lock);
	so101_stats_summary(&stats_copy, d->opt.period_us, crc, scratch_err,
			    scratch_rtt, &t);
	return so101_fmt_timing(buf, cap, &t);
}

/* Render what this node shows right now into the OCB's snapshot. */
static int build_snapshot(struct so101_drv *d, struct so101_node *node,
			  struct so101_ocb *ocb)
{
	char *buf;
	int n = -1;
	int j = node->joint;

	if (!ocb->snap) {
		ocb->snap = malloc(SNAP_MAX);
		if (!ocb->snap)
			return ENOMEM;
	}
	buf = ocb->snap;
	switch (node->kind) {
	case NODE_STATUS:
		n = status_text(d, buf, SNAP_MAX);
		break;
	case NODE_TIMING:
		n = timing_text(d, buf, SNAP_MAX);
		break;
	case NODE_EVENTS:
		pthread_mutex_lock(&d->ev_lock);
		n = (int)so101_events_format(&d->events, buf, SNAP_MAX);
		pthread_mutex_unlock(&d->ev_lock);
		break;
	case NODE_CLIENTS:
		n = (int)drv_clients_format(d, buf, SNAP_MAX);
		break;
	default:
		pthread_mutex_lock(&d->lock);
		switch (node->kind) {
		case NODE_GOAL:
			n = so101_fmt_i32(buf, SNAP_MAX, d->ctl.target[j]);
			break;
		case NODE_POSITION:
			n = so101_fmt_i32(buf, SNAP_MAX, d->ctl.obs.pos[j]);
			break;
		case NODE_LOAD:
			n = so101_fmt_i32(buf, SNAP_MAX,
					  so101_load_percent(d->ctl.obs.load[j]));
			break;
		case NODE_TEMP:
			n = so101_fmt_i32(buf, SNAP_MAX, d->ctl.obs.temp[j]);
			break;
		case NODE_LIMITS:
			n = so101_fmt_limits(buf, SNAP_MAX, &d->ctl.cfg.lim[j]);
			break;
		case NODE_TORQUE:
			n = so101_fmt_torque(buf, SNAP_MAX, d->ctl.torque[j]);
			break;
		case NODE_ID:
			n = so101_fmt_i32(buf, SNAP_MAX, d->ids[j]);
			break;
		default:
			break;
		}
		pthread_mutex_unlock(&d->lock);
		break;
	}
	if (n < 0)
		return EIO;
	ocb->snap_len = (size_t)n;
	return EOK;
}

static int so101_read(resmgr_context_t *ctp, io_read_t *msg,
		      RESMGR_OCB_T *ocb)
{
	struct so101_node *node = ocb->hdr.attr;
	off_t off;
	size_t nbytes;
	bool pread_style;
	int status = iofunc_read_verify(ctp, msg, &ocb->hdr, NULL);

	if (status != EOK)
		return status;
	switch (msg->i.xtype & _IO_XTYPE_MASK) {
	case _IO_XTYPE_NONE:
		off = ocb->hdr.offset;
		pread_style = false;
		break;
	case _IO_XTYPE_OFFSET: {
		/* pread(): the offset travels in the message. */
		struct _xtype_offset *xoff =
			(struct _xtype_offset *)(&msg->i + 1);
		off = xoff->offset;
		pread_style = true;
		break;
	}
	default:
		return ENOSYS;
	}
	if (off < 0)
		return EINVAL;
	/* Offset 0 starts a fresh snapshot; a cat that reads in pieces keeps
	 * reading the one it started, so it never sees a torn value. */
	if (off == 0 || !ocb->snap) {
		status = build_snapshot(node->drv, node, ocb);
		if (status != EOK)
			return status;
	}
	nbytes = 0;
	if ((size_t)off < ocb->snap_len) {
		nbytes = ocb->snap_len - (size_t)off;
		if (nbytes > msg->i.nbytes)
			nbytes = msg->i.nbytes;
	}
	if (!pread_style)
		ocb->hdr.offset = off + (off_t)nbytes;
	ocb->hdr.attr->attr.flags |= IOFUNC_ATTR_ATIME;
	_IO_SET_READ_NBYTES(ctp, nbytes);
	if (nbytes == 0)
		return _RESMGR_NPARTS(0);
	SETIOV(ctp->iov, ocb->snap + off, nbytes);
	return _RESMGR_NPARTS(1);
}

static void client_name(struct so101_drv *d, pid_t pid, char *out,
			size_t cap)
{
	snprintf(out, cap, "?");
	pthread_mutex_lock(&d->lock);
	for (int i = 0; i < DRV_MAX_CLIENTS; i++)
		if (d->clients[i].opens && d->clients[i].pid == pid)
			snprintf(out, cap, "%s", d->clients[i].name);
	pthread_mutex_unlock(&d->lock);
}

static int write_goal(struct so101_drv *d, int j, const char *buf, size_t n,
		      pid_t pid)
{
	int32_t want, applied;
	bool clamped = false;
	uint64_t now = so101_mono_us();

	if (!so101_parse_i32(buf, n, &want))
		return EINVAL;
	pthread_mutex_lock(&d->lock);
	applied = so101_ctl_set_goal(&d->ctl, j, want, now, &clamped);
	pthread_mutex_unlock(&d->lock);
	if (clamped && now - last_clamp_log_us[j] >= CLAMP_LOG_US) {
		char name[DRV_PROC_NAME_MAX];
		last_clamp_log_us[j] = now;
		client_name(d, pid, name, sizeof name);
		drv_log(d, SO101_EV_LIMIT, "%s goal %d clamped to %d (pid %d, %s)",
			so101_joints[j].name, (int)want, (int)applied, (int)pid,
			name);
	}
	return EOK;
}

static int write_torque(struct so101_drv *d, int j, const char *buf,
			size_t n, pid_t pid)
{
	bool on;

	if (!so101_parse_torque(buf, n, &on))
		return EINVAL;
	pthread_mutex_lock(&d->lock);
	so101_ctl_set_torque(&d->ctl, j, on);
	pthread_mutex_unlock(&d->lock);
	drv_log(d, SO101_EV_STATE, "torque %s on %s (pid %d)", on ? "on" : "off",
		so101_joints[j].name, (int)pid);
	return EOK;
}

static int write_limits(struct so101_drv *d, int j, const char *buf,
			size_t n, pid_t pid)
{
	struct so101_limits lim;
	unsigned seen;
	const char *why;

	pthread_mutex_lock(&d->lock);
	lim = d->ctl.cfg.lim[j];
	pthread_mutex_unlock(&d->lock);
	why = so101_parse_limits(buf, n, &lim, &seen);
	if (!why && (seen & SO101_LIM_NODE) != SO101_LIM_NODE)
		why = "write all of: min N max N speed N/s accel N";
	if (!why) {
		pthread_mutex_lock(&d->lock);
		why = so101_ctl_set_limits(&d->ctl, j, &lim);
		pthread_mutex_unlock(&d->lock);
	}
	if (why) {
		drv_log(d, SO101_EV_LIMIT, "limits for %s rejected (pid %d): %s",
			so101_joints[j].name, (int)pid, why);
		return EINVAL;
	}
	drv_log(d, SO101_EV_LIMIT,
		"limits for %s set by pid %d: min %d max %d speed %d/s accel %d "
		"(until restart; edit limits.conf to keep)",
		so101_joints[j].name, (int)pid, (int)lim.min, (int)lim.max,
		(int)lim.speed, (int)lim.accel);
	return EOK;
}

static int write_id(struct so101_drv *d, int j, const char *buf, size_t n)
{
	int32_t id;

	if (!so101_parse_i32(buf, n, &id) || id < 1 || id > (int32_t)SCS_MAX_ID)
		return EINVAL;
	return drv_eeprom_set_id(d, j, (uint8_t)id);
}

static int so101_write(resmgr_context_t *ctp, io_write_t *msg,
		       RESMGR_OCB_T *ocb)
{
	struct so101_node *node = ocb->hdr.attr;
	struct so101_drv *d = node->drv;
	char buf[WRITE_MAX + 1];
	size_t nbytes, data_off = sizeof msg->i;
	ssize_t got;
	int status = iofunc_write_verify(ctp, msg, &ocb->hdr, NULL);

	if (status != EOK)
		return status;
	switch (msg->i.xtype & _IO_XTYPE_MASK) {
	case _IO_XTYPE_NONE:
		break;
	case _IO_XTYPE_OFFSET: /* pwrite(): every write is a whole value */
		data_off += sizeof(struct _xtype_offset);
		break;
	default:
		return ENOSYS;
	}
	nbytes = _IO_WRITE_GET_NBYTES(msg);
	if (nbytes == 0 || nbytes > WRITE_MAX)
		return EINVAL;
	got = resmgr_msgget(ctp, buf, nbytes, data_off);
	if (got < 0 || (size_t)got != nbytes)
		return EIO;
	buf[nbytes] = '\0';
	switch (node->kind) {
	case NODE_GOAL:
		status = write_goal(d, node->joint, buf, nbytes, ocb->pid);
		break;
	case NODE_TORQUE:
		status = write_torque(d, node->joint, buf, nbytes, ocb->pid);
		break;
	case NODE_LIMITS:
		status = write_limits(d, node->joint, buf, nbytes, ocb->pid);
		break;
	case NODE_ID:
		status = write_id(d, node->joint, buf, nbytes);
		break;
	default:
		status = EBADF;
		break;
	}
	if (status != EOK)
		return status;
	_IO_SET_WRITE_NBYTES(ctp, nbytes);
	node->attr.flags |= IOFUNC_ATTR_MTIME | IOFUNC_ATTR_CTIME;
	return EOK;
}

static int so101_close_ocb(resmgr_context_t *ctp, void *reserved,
			   RESMGR_OCB_T *ocb)
{
	struct so101_node *node = ocb->hdr.attr;
	drv_client_closed(node->drv, ocb);
	return iofunc_close_ocb_default(ctp, reserved, &ocb->hdr);
}

static int attach_node(struct so101_drv *d, struct so101_node *n, int joint,
		       enum node_kind kind)
{
	resmgr_attr_t rattr;
	char path[DRV_PATH_MAX];
	int len;

	if (joint >= 0)
		len = snprintf(path, sizeof path, "%s/%s/%s", d->opt.root,
			       so101_joints[joint].name, kind_names[kind]);
	else
		len = snprintf(path, sizeof path, "%s/%s", d->opt.root,
			       kind_names[kind]);
	if (len < 0 || (size_t)len >= sizeof path) {
		errno = ENAMETOOLONG;
		return -1;
	}
	memset(&rattr, 0, sizeof rattr);
	rattr.nparts_max = NPARTS_MAX;
	rattr.msg_max_size = MSG_MAX_SIZE;
	n->drv = d;
	n->joint = joint;
	n->kind = kind;
	iofunc_attr_init(&n->attr, S_IFREG | kind_modes[kind], NULL, NULL);
	n->attr.mount = &mount;
	n->attach_id = resmgr_attach(d->dpp, &rattr, path, _FTYPE_ANY, 0,
				     &connect_funcs, &io_funcs, n);
	if (n->attach_id == -1) {
		drv_log(d, DRV_LOG_ONLY, "resmgr_attach %s: %s", path,
			strerror(errno));
		return -1;
	}
	return 0;
}

int drv_resmgr_attach(struct so101_drv *d)
{
	int i = 0;

	for (int n = 0; n < DRV_NODES; n++)
		d->nodes[n].attach_id = -1;
	d->dpp = dispatch_create_channel(-1, DISPATCH_FLAG_NOLOCK);
	if (!d->dpp)
		return -1;
	iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs,
			 _RESMGR_IO_NFUNCS, &io_funcs);
	connect_funcs.open = so101_open;
	io_funcs.read = so101_read;
	io_funcs.write = so101_write;
	io_funcs.close_ocb = so101_close_ocb;

	for (int j = 0; j < SO101_NJOINT; j++)
		for (int k = 0; k < NODE_JOINT_KINDS; k++)
			if (attach_node(d, &d->nodes[i++], j,
					(enum node_kind)k) != 0)
				return -1;
	for (int k = NODE_JOINT_KINDS; k < NODE_KINDS; k++)
		if (attach_node(d, &d->nodes[i++], -1, (enum node_kind)k) != 0)
			return -1;
	return 0;
}

void drv_resmgr_detach(struct so101_drv *d)
{
	if (!d->dpp)
		return;
	for (int i = 0; i < DRV_NODES; i++)
		if (d->nodes[i].attach_id >= 0)
			(void)resmgr_detach(d->dpp, d->nodes[i].attach_id,
					    _RESMGR_DETACH_ALL);
}
