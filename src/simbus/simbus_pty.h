/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Serve a fake servo bus on a pseudo-terminal, so a program that expects a
 * serial port (the QNX driver in QEMU, scs-ping, the host integration test)
 * talks to simulated servos byte for byte.
 */
#ifndef SIMBUS_PTY_H
#define SIMBUS_PTY_H

#include "simbus.h"

#include <signal.h>
#include <stddef.h>

struct simbus_pty {
	int master;
	int slave; /* held open so the master never sees a hangup when the
		    * driver closes and reopens the port */
	char path[64];
};

/* Create a raw pty pair. Returns 0, or -1 with errno set. */
int simbus_pty_open(struct simbus_pty *pty);
void simbus_pty_close(struct simbus_pty *pty);

/* Answer requests on fd until *stop is set. Physics advances with the real
 * monotonic clock. Returns 0 when stopped, -1 on an I/O error. */
int simbus_serve(struct simbus *sb, int fd, volatile sig_atomic_t *stop);

#endif /* SIMBUS_PTY_H */
