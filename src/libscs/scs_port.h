/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * A byte port the bus layer talks through. Two implementations exist: a POSIX
 * serial port (QNX devc-serpl011, Linux/macOS ttys and ptys) and the in-process
 * fake servo bus used by tests. The bus layer never knows which one it has.
 */
#ifndef SCS_PORT_H
#define SCS_PORT_H

#include <stddef.h>
#include <stdint.h>

struct scs_port_ops {
	/* Send all n bytes and wait until they have left the transmitter
	 * (tcdrain on a UART): the bus is half duplex. SCS_OK or SCS_E_IO. */
	int (*write)(void *ctx, const uint8_t *buf, size_t n);
	/* Receive exactly n bytes within timeout_us. SCS_OK, SCS_E_TIMEOUT
	 * (fewer bytes arrived; they are discarded) or SCS_E_IO. */
	int (*read_exact)(void *ctx, uint8_t *buf, size_t n,
			  uint32_t timeout_us);
	/* Drop any bytes already received: used before a retry. */
	void (*flush_input)(void *ctx);
};

struct scs_port {
	const struct scs_port_ops *ops;
	void *ctx;
};

/* POSIX serial port. */
struct scs_posix_port {
	int fd;
};

/*
 * Open path raw 8N1 at baud (a standard termios rate). Returns SCS_OK and
 * fills *pp, or SCS_E_ARG for an unsupported rate, SCS_E_IO if the device
 * cannot be opened or configured (errno says why).
 */
int scs_posix_open(struct scs_posix_port *pp, const char *path, uint32_t baud);
/* Wrap an already-open, already-configured descriptor (ptys in tests). */
void scs_posix_wrap(struct scs_posix_port *pp, int fd);
void scs_posix_close(struct scs_posix_port *pp);
struct scs_port scs_posix_port(struct scs_posix_port *pp);

#endif /* SCS_PORT_H */
