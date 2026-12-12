/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * A port wrapper that records the bytes of the last request and reply, so
 * the bench tools can print exactly what crossed the wire.
 */
#ifndef SO101_TAP_H
#define SO101_TAP_H

#include "scs_port.h"
#include "scs_proto.h"

#include <stdint.h>
#include <stdio.h>

struct tap {
	struct scs_port inner;
	uint8_t tx[SCS_MAX_PACKET];
	size_t txn;
	uint8_t rx[SCS_MAX_PACKET];
	size_t rxn;
};

struct scs_port tap_port(struct tap *t, struct scs_port inner);
/* Forget recorded bytes before the next transaction. */
void tap_reset(struct tap *t);
/* "tx FF FF 01 02 01 FB" style line, without a newline. */
void tap_print(FILE *f, const char *label, const uint8_t *b, size_t n);

/* Open a serial port for a bench tool; prints the reason and returns -1 on
 * failure. Baud defaults to the STS3215 factory rate. */
int tool_open(struct scs_posix_port *pp, const char *path, uint32_t baud);
/* Parse a number in decimal or 0x hex within [lo, hi]. */
int tool_number(const char *s, long lo, long hi, long *out);

#define TOOL_DEFAULT_BAUD 1000000u

#endif /* SO101_TAP_H */
