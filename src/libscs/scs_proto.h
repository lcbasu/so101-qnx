/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Feetech SCS/STS serial-bus servo protocol: packet build and parse.
 *
 * Pure functions over byte buffers. No I/O, no allocation, no globals, so the
 * same code runs in the QNX driver, the fake servo bus and the host tests.
 *
 * Every packet has the same shape:
 *
 *     FF FF | id | len | instr-or-error | params ... | checksum
 *
 * len counts the instruction (or error) byte, the params and the checksum, so
 * len = nparams + 2. The checksum is the bitwise inverse of the low byte of
 * the sum of every byte from id up to the last param.
 */
#ifndef SCS_PROTO_H
#define SCS_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SCS_HEADER_BYTE 0xFFu
#define SCS_HEADER_LEN 4u   /* FF FF id len */
#define SCS_OVERHEAD 6u     /* header + instr + checksum */
#define SCS_BROADCAST_ID 0xFEu
#define SCS_MIN_ID 0u
#define SCS_MAX_ID 0xFDu
#define SCS_MAX_LEN 0xFFu   /* the len byte */
#define SCS_MAX_PACKET (SCS_HEADER_LEN + SCS_MAX_LEN)
#define SCS_MAX_PARAMS (SCS_MAX_LEN - 2u)

enum scs_instr {
	SCS_INST_PING = 0x01,
	SCS_INST_READ = 0x02,
	SCS_INST_WRITE = 0x03,
	SCS_INST_REG_WRITE = 0x04,
	SCS_INST_ACTION = 0x05,
	SCS_INST_SYNC_READ = 0x82,
	SCS_INST_SYNC_WRITE = 0x83,
};

/* STS3215 control table addresses used by this project. See VERIFY.md. */
enum scs_reg {
	SCS_REG_FW_MAJOR = 0,
	SCS_REG_FW_MINOR = 1,
	SCS_REG_MODEL = 3,          /* u16 */
	SCS_REG_ID = 5,
	SCS_REG_BAUD = 6,
	SCS_REG_MIN_LIMIT = 9,      /* u16 */
	SCS_REG_MAX_LIMIT = 11,     /* u16 */
	SCS_REG_TORQUE_ENABLE = 40,
	SCS_REG_ACCEL = 41,
	SCS_REG_GOAL_POSITION = 42, /* u16 */
	SCS_REG_GOAL_TIME = 44,     /* u16 */
	SCS_REG_GOAL_SPEED = 46,    /* u16 */
	SCS_REG_LOCK = 55,
	SCS_REG_PRESENT_POSITION = 56, /* u16, sign bit 15 */
	SCS_REG_PRESENT_SPEED = 58,    /* u16, sign bit 15 */
	SCS_REG_PRESENT_LOAD = 60,     /* u16, 0..1000 = 0.1 %, direction bit 10 */
	SCS_REG_PRESENT_VOLTAGE = 62,  /* 0.1 V */
	SCS_REG_PRESENT_TEMP = 63,     /* degrees C */
};

#define SCS_MODEL_STS3215 777u

/* Block read every cycle: position, speed, load, voltage, temperature. */
#define SCS_FEEDBACK_ADDR SCS_REG_PRESENT_POSITION
#define SCS_FEEDBACK_LEN 8u
/* Block written every cycle: goal position, goal time, goal speed. */
#define SCS_COMMAND_ADDR SCS_REG_GOAL_POSITION
#define SCS_COMMAND_LEN 6u

#define SCS_POSITION_SIGN_BIT 15u
#define SCS_SPEED_SIGN_BIT 15u
#define SCS_LOAD_DIRECTION_BIT 10u

/* Result codes. Zero is success; every failure is negative and named. */
enum scs_result {
	SCS_OK = 0,
	SCS_E_ARG = -1,      /* caller passed something impossible */
	SCS_E_SHORT = -2,    /* need more bytes before a packet is complete */
	SCS_E_HEADER = -3,   /* bytes before a packet header were skipped */
	SCS_E_LENGTH = -4,   /* len byte is too small to be a packet */
	SCS_E_CHECKSUM = -5, /* checksum mismatch: line noise or collision */
	SCS_E_TIMEOUT = -6,  /* no (complete) reply in time */
	SCS_E_IO = -7,       /* the port failed */
	SCS_E_ID = -8,       /* a reply came from the wrong servo */
	SCS_E_REPLY = -9,    /* a reply had the wrong shape for the request */
	SCS_E_ECHO = -10,    /* half-duplex echo did not match what was sent */
};

const char *scs_strerror(int result);

/* A parsed packet. params points into the caller's buffer. */
struct scs_packet {
	uint8_t id;
	uint8_t code; /* instruction for requests, error byte for status replies */
	uint8_t nparams;
	const uint8_t *params;
};

uint8_t scs_checksum(const uint8_t *packet, size_t total_len);

static inline uint16_t scs_get_u16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (uint16_t)(p[1] << 8));
}

static inline void scs_put_u16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)(v >> 8);
}

/* Decode a sign-magnitude field where sign_bit marks a negative value. */
int32_t scs_decode_sm(uint16_t raw, unsigned sign_bit);
/* Encode a value as sign-magnitude; the magnitude must fit below sign_bit. */
uint16_t scs_encode_sm(int32_t value, unsigned sign_bit);

/*
 * Build one packet into out. Returns the total length, or 0 if the arguments
 * cannot form a packet (id out of range, too many params, out too small).
 */
size_t scs_build(uint8_t *out, size_t cap, uint8_t id, uint8_t code,
		 const uint8_t *params, size_t nparams);

size_t scs_build_ping(uint8_t *out, size_t cap, uint8_t id);
size_t scs_build_read(uint8_t *out, size_t cap, uint8_t id, uint8_t addr,
		      uint8_t len);
size_t scs_build_write(uint8_t *out, size_t cap, uint8_t id, uint8_t addr,
		       const uint8_t *data, size_t len);
/* Sync read: one request, one status packet back from each listed id. */
size_t scs_build_sync_read(uint8_t *out, size_t cap, const uint8_t *ids,
			   size_t nids, uint8_t addr, uint8_t len);
/* Sync write: data holds nids blocks of len bytes, in ids order. */
size_t scs_build_sync_write(uint8_t *out, size_t cap, const uint8_t *ids,
			    size_t nids, uint8_t addr, const uint8_t *data,
			    uint8_t len);
size_t scs_build_status(uint8_t *out, size_t cap, uint8_t id, uint8_t error,
			const uint8_t *data, size_t len);

/*
 * Parse the first packet in buf[0..n).
 *
 * Returns SCS_OK with *consumed = packet length, or:
 *   SCS_E_SHORT     packet incomplete; *consumed = 0, read more and retry
 *   SCS_E_HEADER    garbage before a header; *consumed bytes can be dropped
 *   SCS_E_LENGTH    impossible len byte; *consumed = 1, drop and resync
 *   SCS_E_CHECKSUM  bad checksum; *consumed = 1, drop and resync
 * so a stream reader loops "parse, drop *consumed" and always makes progress.
 */
int scs_parse(const uint8_t *buf, size_t n, struct scs_packet *pkt,
	      size_t *consumed);

#endif /* SCS_PROTO_H */
