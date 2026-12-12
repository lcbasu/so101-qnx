/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The restart state lives in a shared-memory object (/dev/shmem/so101.state
 * on QNX). It survives this process being killed, which is the point: the
 * next driver SLM starts reads it before touching the bus.
 */
#include "driver.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define SHM_MODE 0600

int drv_shm_open(struct so101_drv *d)
{
	int fd = shm_open(d->opt.shm_name, O_RDWR | O_CREAT, SHM_MODE);
	void *p;

	if (fd < 0)
		return -1;
	if (ftruncate(fd, sizeof *d->shm) != 0) {
		int saved = errno;
		(void)close(fd);
		errno = saved;
		return -1;
	}
	p = mmap(NULL, sizeof *d->shm, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
		 0);
	(void)close(fd);
	if (p == MAP_FAILED)
		return -1;
	d->shm = p;
	return 0;
}

void drv_shm_save(struct so101_drv *d, const struct so101_state *st)
{
	if (d->shm)
		so101_state_store(d->shm, st);
}
