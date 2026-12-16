/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "so101_state.h"

#include <string.h>

#define CRC32_POLY 0xEDB88320u /* IEEE 802.3, reflected */
#define CRC32_INIT 0xFFFFFFFFu
#define BITS_PER_BYTE 8

/* Wire layout, little-endian, 80 bytes. */
#define OFF_MAGIC 0
#define OFF_VERSION 4
#define OFF_MODE 6
#define OFF_CLEAN 7
#define OFF_PID 8
#define OFF_SEQ 12
#define OFF_MONO 20
#define OFF_TARGET 28
#define OFF_COMMANDED (OFF_TARGET + 4 * SO101_NJOINT)
#define OFF_CRC (OFF_COMMANDED + 4 * SO101_NJOINT)

_Static_assert(OFF_CRC + 4 == SO101_STATE_WIRE, "state wire layout");

uint32_t so101_crc32(const uint8_t *data, size_t n)
{
	uint32_t crc = CRC32_INIT;
	for (size_t i = 0; i < n; i++) {
		crc ^= data[i];
		for (int b = 0; b < BITS_PER_BYTE; b++)
			crc = (crc >> 1) ^ (CRC32_POLY & (0u - (crc & 1u)));
	}
	return ~crc;
}

static void put32(uint8_t *p, uint32_t v)
{
	for (int i = 0; i < 4; i++)
		p[i] = (uint8_t)(v >> (BITS_PER_BYTE * i));
}

static void put64(uint8_t *p, uint64_t v)
{
	put32(p, (uint32_t)v);
	put32(p + 4, (uint32_t)(v >> 32));
}

static uint32_t get32(const uint8_t *p)
{
	uint32_t v = 0;
	for (int i = 0; i < 4; i++)
		v |= (uint32_t)p[i] << (BITS_PER_BYTE * i);
	return v;
}

static uint64_t get64(const uint8_t *p)
{
	return (uint64_t)get32(p) | ((uint64_t)get32(p + 4) << 32);
}

void so101_state_encode(const struct so101_state *st,
			uint8_t out[SO101_STATE_WIRE])
{
	memset(out, 0, SO101_STATE_WIRE);
	put32(&out[OFF_MAGIC], SO101_STATE_MAGIC);
	out[OFF_VERSION] = (uint8_t)SO101_STATE_VERSION;
	out[OFF_VERSION + 1] = 0;
	out[OFF_MODE] = st->mode;
	out[OFF_CLEAN] = st->clean;
	put32(&out[OFF_PID], st->pid);
	put64(&out[OFF_SEQ], st->seq);
	put64(&out[OFF_MONO], st->mono_ns);
	for (int j = 0; j < SO101_NJOINT; j++) {
		put32(&out[OFF_TARGET + 4 * j], (uint32_t)st->target[j]);
		put32(&out[OFF_COMMANDED + 4 * j], (uint32_t)st->commanded[j]);
	}
	put32(&out[OFF_CRC], so101_crc32(out, OFF_CRC));
}

int so101_state_decode(const uint8_t in[SO101_STATE_WIRE],
		       struct so101_state *st)
{
	if (get32(&in[OFF_MAGIC]) != SO101_STATE_MAGIC)
		return SO101_STATE_E_MAGIC;
	if (in[OFF_VERSION] != SO101_STATE_VERSION || in[OFF_VERSION + 1] != 0)
		return SO101_STATE_E_VERSION;
	if (get32(&in[OFF_CRC]) != so101_crc32(in, OFF_CRC))
		return SO101_STATE_E_CRC;
	st->mode = in[OFF_MODE];
	st->clean = in[OFF_CLEAN];
	st->pid = get32(&in[OFF_PID]);
	st->seq = get64(&in[OFF_SEQ]);
	st->mono_ns = get64(&in[OFF_MONO]);
	for (int j = 0; j < SO101_NJOINT; j++) {
		st->target[j] = (int32_t)get32(&in[OFF_TARGET + 4 * j]);
		st->commanded[j] = (int32_t)get32(&in[OFF_COMMANDED + 4 * j]);
	}
	return SO101_STATE_OK;
}

void so101_state_store(struct so101_state_slots *slots,
		       const struct so101_state *st)
{
	so101_state_encode(st, slots->slot[st->seq % SO101_STATE_SLOTS]);
}

int so101_state_load(const struct so101_state_slots *slots,
		     struct so101_state *st)
{
	struct so101_state cand;
	int found = SO101_STATE_E_NONE;

	for (unsigned i = 0; i < SO101_STATE_SLOTS; i++) {
		if (so101_state_decode(slots->slot[i], &cand) != SO101_STATE_OK)
			continue;
		if (found != SO101_STATE_OK || cand.seq > st->seq) {
			*st = cand;
			found = SO101_STATE_OK;
		}
	}
	return found;
}
