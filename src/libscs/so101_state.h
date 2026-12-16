/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The state a restarted driver needs to resume without a jump: the client's
 * last targets, what was last commanded, the cycle sequence number and when
 * it was written. The driver keeps it in shared memory (/dev/shmem on QNX),
 * which outlives the process but not a reboot.
 *
 * Two slots are written alternately, each with its own CRC-32. A driver
 * killed in the middle of a write can only tear the slot it was writing; the
 * other one is one cycle older and intact.
 */
#ifndef SO101_STATE_H
#define SO101_STATE_H

#include "so101_joint.h"

#include <stddef.h>
#include <stdint.h>

#define SO101_STATE_MAGIC 0x31303153u /* "S101" little-endian */
#define SO101_STATE_VERSION 1u
#define SO101_STATE_WIRE 80u
#define SO101_STATE_SLOTS 2u

struct so101_state {
	uint64_t seq;     /* control cycle number */
	uint64_t mono_ns; /* CLOCK_MONOTONIC when written */
	uint32_t pid;     /* writer, so a restart can name its predecessor */
	uint8_t mode;     /* enum so101_mode */
	uint8_t clean;    /* 1 if the writer shut down on purpose */
	int32_t target[SO101_NJOINT];
	int32_t commanded[SO101_NJOINT];
};

/* The shared-memory object: plain bytes, so layout never depends on the
 * compiler. */
struct so101_state_slots {
	uint8_t slot[SO101_STATE_SLOTS][SO101_STATE_WIRE];
};

enum so101_state_result {
	SO101_STATE_OK = 0,
	SO101_STATE_E_MAGIC = -1,   /* never written, or not ours */
	SO101_STATE_E_VERSION = -2, /* written by another layout version */
	SO101_STATE_E_CRC = -3,     /* torn or corrupted write */
	SO101_STATE_E_NONE = -4,    /* no valid slot at all */
};

uint32_t so101_crc32(const uint8_t *data, size_t n);

void so101_state_encode(const struct so101_state *st,
			uint8_t out[SO101_STATE_WIRE]);
int so101_state_decode(const uint8_t in[SO101_STATE_WIRE],
		       struct so101_state *st);

/* Write st into the slot its seq selects (seq % 2). */
void so101_state_store(struct so101_state_slots *slots,
		       const struct so101_state *st);
/* Load the newest valid slot. */
int so101_state_load(const struct so101_state_slots *slots,
		     struct so101_state *st);

#endif /* SO101_STATE_H */
