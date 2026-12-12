/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "simbus_pty.h"

#include "so101_time.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#define SERVE_POLL_MS 1
#define SERVE_CHUNK 512u

static int make_raw(int fd)
{
	struct termios tio;
	if (tcgetattr(fd, &tio) != 0)
		return -1;
	tio.c_iflag &= (tcflag_t)~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR |
				   IGNCR | ICRNL | IXON | IXOFF);
	tio.c_oflag &= (tcflag_t)~OPOST;
	tio.c_lflag &= (tcflag_t)~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	tio.c_cflag &= (tcflag_t)~(CSIZE | PARENB);
	tio.c_cflag |= (tcflag_t)CS8;
	return tcsetattr(fd, TCSANOW, &tio);
}

int simbus_pty_open(struct simbus_pty *pty)
{
	const char *name;

	memset(pty, 0, sizeof *pty);
	pty->slave = -1;
	pty->master = posix_openpt(O_RDWR | O_NOCTTY);
	if (pty->master < 0)
		return -1;
	if (grantpt(pty->master) != 0 || unlockpt(pty->master) != 0)
		goto fail;
	name = ptsname(pty->master);
	if (!name || strlen(name) >= sizeof pty->path) {
		errno = ENAMETOOLONG;
		goto fail;
	}
	strcpy(pty->path, name);
	pty->slave = open(pty->path, O_RDWR | O_NOCTTY);
	if (pty->slave < 0 || make_raw(pty->slave) != 0)
		goto fail;
	return 0;
fail:
	{
		int saved = errno;
		simbus_pty_close(pty);
		errno = saved;
	}
	return -1;
}

void simbus_pty_close(struct simbus_pty *pty)
{
	if (pty->slave >= 0)
		(void)close(pty->slave);
	if (pty->master >= 0)
		(void)close(pty->master);
	pty->slave = -1;
	pty->master = -1;
}

static int write_all(int fd, const uint8_t *buf, size_t n)
{
	while (n > 0) {
		ssize_t w = write(fd, buf, n);
		if (w < 0) {
			if (errno == EINTR || errno == EAGAIN)
				continue;
			return -1;
		}
		buf += w;
		n -= (size_t)w;
	}
	return 0;
}

int simbus_serve(struct simbus *sb, int fd, volatile sig_atomic_t *stop)
{
	uint8_t buf[SERVE_CHUNK];
	uint64_t last = so101_mono_us();

	while (!*stop) {
		struct pollfd pfd = { .fd = fd, .events = POLLIN };
		uint64_t now;
		int rc = poll(&pfd, 1, SERVE_POLL_MS);

		now = so101_mono_us();
		if (now > last) {
			simbus_advance(sb, now - last);
			last = now;
		}
		if (rc < 0) {
			if (errno == EINTR)
				continue;
			return -1;
		}
		if (rc == 0 || !(pfd.revents & POLLIN))
			continue;
		{
			ssize_t r = read(fd, buf, sizeof buf);
			size_t out;
			if (r < 0) {
				if (errno == EINTR || errno == EAGAIN)
					continue;
				return -1;
			}
			simbus_feed(sb, buf, (size_t)r);
			while ((out = simbus_take(sb, buf, sizeof buf)) > 0)
				if (write_all(fd, buf, out) != 0)
					return -1;
		}
	}
	return 0;
}
