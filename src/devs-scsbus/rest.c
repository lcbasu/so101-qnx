/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Client sessions. When a client process dies, the kernel closes its file
 * descriptors and we receive close_ocb for each one, so "the last writer is
 * gone" is a message to this driver, not something anyone has to notice in
 * time. The control core turns that into the rest pose.
 */
#include "driver.h"

#include "so101_text.h"
#include "so101_time.h"

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define PROC_PATH_MAX 64
#define EXE_PATH_MAX 256

void drv_proc_name(pid_t pid, char *out, size_t cap)
{
	char path[PROC_PATH_MAX], exe[EXE_PATH_MAX];
	const char *base;
	ssize_t n;
	int fd;

	snprintf(out, cap, "pid%d", (int)pid);
	snprintf(path, sizeof path, "/proc/%d/exefile", (int)pid);
	fd = open(path, O_RDONLY);
	if (fd < 0)
		return;
	n = read(fd, exe, sizeof exe - 1);
	(void)close(fd);
	if (n <= 0)
		return;
	exe[n] = '\0';
	exe[strcspn(exe, "\n")] = '\0';
	base = strrchr(exe, '/');
	snprintf(out, cap, "%s", base ? base + 1 : exe);
}

static const char *rights_of(resmgr_context_t *ctp)
{
	if (drv_perm_allows(ctp, PERM_WRITE_LIMITS))
		return "all";
	if (drv_perm_allows(ctp, PERM_WRITE_GOAL))
		return "goals";
	return "read";
}

/* Caller holds d->lock. */
static struct drv_client *find_client(struct so101_drv *d, pid_t pid)
{
	for (int i = 0; i < DRV_MAX_CLIENTS; i++)
		if (d->clients[i].opens && d->clients[i].pid == pid)
			return &d->clients[i];
	return NULL;
}

void drv_client_opened(struct so101_drv *d, struct so101_ocb *ocb,
		       resmgr_context_t *ctp, bool goal_writer)
{
	struct drv_client *c;
	char name[DRV_PROC_NAME_MAX];
	const char *rights = rights_of(ctp);
	bool is_new = false;

	ocb->pid = ctp->info.pid;
	ocb->opened_us = so101_mono_us();
	ocb->goal_writer = goal_writer;
	drv_proc_name(ocb->pid, name, sizeof name);

	pthread_mutex_lock(&d->lock);
	c = find_client(d, ocb->pid);
	if (!c) {
		for (int i = 0; i < DRV_MAX_CLIENTS && !c; i++)
			if (d->clients[i].opens == 0)
				c = &d->clients[i];
		if (c) {
			memset(c, 0, sizeof *c);
			c->pid = ocb->pid;
			c->rights = rights;
			snprintf(c->name, sizeof c->name, "%s", name);
			is_new = true;
		}
	}
	if (c)
		c->opens++;
	if (goal_writer)
		so101_ctl_open_writer(&d->ctl, ocb->opened_us);
	pthread_mutex_unlock(&d->lock);

	/* Only processes that hold a joint open for writing are news; a cat
	 * of the status file is not. */
	if (is_new && goal_writer)
		drv_log(d, SO101_EV_CLIENT, "client %s (pid %d) opened goals (%s)",
			name, (int)ocb->pid, rights);
}

void drv_client_closed(struct so101_drv *d, struct so101_ocb *ocb)
{
	struct drv_client *c;
	uint64_t now = so101_mono_us();
	bool rest = false;
	char name[DRV_PROC_NAME_MAX] = "";

	pthread_mutex_lock(&d->lock);
	c = find_client(d, ocb->pid);
	if (c) {
		snprintf(name, sizeof name, "%s", c->name);
		c->opens--;
	}
	if (ocb->goal_writer)
		rest = so101_ctl_close_writer(&d->ctl, now, ocb->opened_us);
	pthread_mutex_unlock(&d->lock);

	if (rest) {
		drv_trace(TRACE_REST, (uint32_t)ocb->pid, 0);
		drv_log(d, SO101_EV_REST,
			"last writer gone (close_ocb, pid %d, %s); rest pose in "
			"%u ms",
			(int)ocb->pid, name[0] ? name : "?",
			(unsigned)d->ctl.cfg.rest_ramp_ms);
	}
}

size_t drv_clients_format(struct so101_drv *d, char *buf, size_t cap)
{
	size_t used = 0;

	if (cap == 0)
		return 0;
	buf[0] = '\0';
	pthread_mutex_lock(&d->lock);
	for (int i = 0; i < DRV_MAX_CLIENTS; i++) {
		const struct drv_client *c = &d->clients[i];
		int n;
		if (!c->opens)
			continue;
		n = so101_fmt_client(buf + used, cap - used, (uint32_t)c->pid,
				     c->rights, c->name);
		if (n < 0)
			break;
		used += (size_t)n;
	}
	pthread_mutex_unlock(&d->lock);
	return used;
}

/* Caller holds d->lock. */
uint32_t drv_clients_count(struct so101_drv *d)
{
	uint32_t n = 0;
	for (int i = 0; i < DRV_MAX_CLIENTS; i++)
		if (d->clients[i].opens)
			n++;
	return n;
}
