/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "scs_port.h"
#include "scs_proto.h"
#include "so101_time.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#define USEC_PER_MSEC 1000u
#define FLUSH_CHUNK 64u

struct baud_map {
	uint32_t rate;
	speed_t speed;
};

/* Rates every termios names. 1 Mbaud (the STS3215 factory rate) is an
 * extension: QNX and macOS take the rate itself as speed_t, Linux names
 * B1000000. */
static int baud_to_speed(uint32_t baud, speed_t *out)
{
	static const struct baud_map map[] = {
		{ 9600, B9600 },   { 19200, B19200 },   { 38400, B38400 },
		{ 57600, B57600 }, { 115200, B115200 },
	};
	for (size_t i = 0; i < sizeof map / sizeof map[0]; i++) {
		if (map[i].rate == baud) {
			*out = map[i].speed;
			return SCS_OK;
		}
	}
#if defined(__QNXNTO__) || defined(__APPLE__)
	*out = (speed_t)baud;
	return SCS_OK;
#elif defined(B1000000)
	if (baud == 1000000u) {
		*out = B1000000;
		return SCS_OK;
	}
	return SCS_E_ARG;
#else
	return SCS_E_ARG;
#endif
}

int scs_posix_open(struct scs_posix_port *pp, const char *path, uint32_t baud)
{
	struct termios tio;
	speed_t speed;
	int fd;

	if (!pp || !path || baud_to_speed(baud, &speed) != SCS_OK)
		return SCS_E_ARG;
	fd = open(path, O_RDWR | O_NOCTTY | O_CLOEXEC);
	if (fd < 0)
		return SCS_E_IO;
	if (tcgetattr(fd, &tio) != 0)
		goto fail;
	/* Raw 8N1, spelled out: cfmakeraw() is not in POSIX. */
	tio.c_iflag &= (tcflag_t)~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR |
				   IGNCR | ICRNL | IXON | IXOFF);
	tio.c_oflag &= (tcflag_t)~OPOST;
	tio.c_lflag &= (tcflag_t)~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	tio.c_cflag &= (tcflag_t)~(CSIZE | CSTOPB | PARENB);
	tio.c_cflag |= (tcflag_t)(CS8 | CLOCAL | CREAD);
	tio.c_cc[VMIN] = 0;
	tio.c_cc[VTIME] = 0;
	if (cfsetispeed(&tio, speed) != 0 || cfsetospeed(&tio, speed) != 0)
		goto fail;
	if (tcsetattr(fd, TCSANOW, &tio) != 0)
		goto fail;
	(void)tcflush(fd, TCIOFLUSH);
	pp->fd = fd;
	return SCS_OK;
fail:
	{
		int saved = errno;
		(void)close(fd);
		errno = saved;
	}
	return SCS_E_IO;
}

void scs_posix_wrap(struct scs_posix_port *pp, int fd)
{
	pp->fd = fd;
}

void scs_posix_close(struct scs_posix_port *pp)
{
	if (pp && pp->fd >= 0) {
		(void)close(pp->fd);
		pp->fd = -1;
	}
}

static int posix_write(void *ctx, const uint8_t *buf, size_t n)
{
	struct scs_posix_port *pp = ctx;
	size_t done = 0;

	while (done < n) {
		ssize_t w = write(pp->fd, buf + done, n - done);
		if (w < 0) {
			if (errno == EINTR)
				continue;
			return SCS_E_IO;
		}
		done += (size_t)w;
	}
	/* Half duplex: finish sending before the servo starts answering.
	 * ptys do not support tcdrain on every OS; that is not an error. */
	if (tcdrain(pp->fd) != 0 && errno != ENOTTY && errno != EINVAL)
		return SCS_E_IO;
	return SCS_OK;
}

static int posix_read_exact(void *ctx, uint8_t *buf, size_t n,
			    uint32_t timeout_us)
{
	struct scs_posix_port *pp = ctx;
	uint64_t deadline = so101_mono_us() + timeout_us;
	size_t got = 0;

	while (got < n) {
		uint64_t now = so101_mono_us();
		struct pollfd pfd = { .fd = pp->fd, .events = POLLIN };
		int wait_ms, rc;
		ssize_t r;

		if (now >= deadline)
			return SCS_E_TIMEOUT;
		/* poll() takes milliseconds; round up so we never spin. */
		wait_ms = (int)((deadline - now + USEC_PER_MSEC - 1) /
				USEC_PER_MSEC);
		rc = poll(&pfd, 1, wait_ms);
		if (rc < 0) {
			if (errno == EINTR)
				continue;
			return SCS_E_IO;
		}
		if (rc == 0)
			continue; /* re-check the deadline */
		if (pfd.revents & (POLLERR | POLLNVAL))
			return SCS_E_IO;
		r = read(pp->fd, buf + got, n - got);
		if (r < 0) {
			if (errno == EINTR || errno == EAGAIN)
				continue;
			return SCS_E_IO;
		}
		if (r == 0 && (pfd.revents & POLLHUP))
			return SCS_E_IO;
		got += (size_t)r;
	}
	return SCS_OK;
}

static void posix_flush_input(void *ctx)
{
	struct scs_posix_port *pp = ctx;
	uint8_t sink[FLUSH_CHUNK];

	if (tcflush(pp->fd, TCIFLUSH) == 0)
		return;
	/* Not a tty (a pipe or socket in tests): drain what is waiting. */
	for (;;) {
		struct pollfd pfd = { .fd = pp->fd, .events = POLLIN };
		if (poll(&pfd, 1, 0) <= 0 || !(pfd.revents & POLLIN))
			return;
		if (read(pp->fd, sink, sizeof sink) <= 0)
			return;
	}
}

static const struct scs_port_ops posix_ops = {
	.write = posix_write,
	.read_exact = posix_read_exact,
	.flush_input = posix_flush_input,
};

struct scs_port scs_posix_port(struct scs_posix_port *pp)
{
	struct scs_port port = { .ops = &posix_ops, .ctx = pp };
	return port;
}
