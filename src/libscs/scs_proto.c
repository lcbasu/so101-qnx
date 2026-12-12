/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "scs_proto.h"

#include <string.h>

#define SCS_LEN_MIN 2u /* instruction/error byte + checksum */

const char *scs_strerror(int result)
{
	switch (result) {
	case SCS_OK:
		return "ok";
	case SCS_E_ARG:
		return "invalid argument";
	case SCS_E_SHORT:
		return "incomplete packet";
	case SCS_E_HEADER:
		return "garbage before packet header";
	case SCS_E_LENGTH:
		return "impossible packet length";
	case SCS_E_CHECKSUM:
		return "checksum mismatch";
	case SCS_E_TIMEOUT:
		return "no reply before timeout";
	case SCS_E_IO:
		return "serial port I/O error";
	case SCS_E_ID:
		return "reply from unexpected servo id";
	case SCS_E_REPLY:
		return "reply has the wrong length for the request";
	case SCS_E_ECHO:
		return "half-duplex echo did not match the request";
	default:
		return "unknown error";
	}
}

uint8_t scs_checksum(const uint8_t *packet, size_t total_len)
{
	uint8_t sum = 0;
	/* Skip FF FF; stop before the checksum byte itself. */
	for (size_t i = 2; i + 1 < total_len; i++)
		sum = (uint8_t)(sum + packet[i]);
	return (uint8_t)~sum;
}

int32_t scs_decode_sm(uint16_t raw, unsigned sign_bit)
{
	uint16_t sign = (uint16_t)(1u << sign_bit);
	int32_t magnitude = (int32_t)(raw & (uint16_t)(sign - 1u));
	return (raw & sign) ? -magnitude : magnitude;
}

uint16_t scs_encode_sm(int32_t value, unsigned sign_bit)
{
	uint16_t sign = (uint16_t)(1u << sign_bit);
	uint32_t magnitude = (uint32_t)(value < 0 ? -(int64_t)value : value);
	if (magnitude >= sign)
		magnitude = sign - 1u; /* saturate rather than flip the sign */
	return (uint16_t)(magnitude | (value < 0 ? sign : 0u));
}

size_t scs_build(uint8_t *out, size_t cap, uint8_t id, uint8_t code,
		 const uint8_t *params, size_t nparams)
{
	size_t total = SCS_OVERHEAD + nparams;

	if (!out || id == SCS_HEADER_BYTE || nparams > SCS_MAX_PARAMS ||
	    total > cap || (nparams && !params))
		return 0;
	out[0] = SCS_HEADER_BYTE;
	out[1] = SCS_HEADER_BYTE;
	out[2] = id;
	out[3] = (uint8_t)(nparams + SCS_LEN_MIN);
	out[4] = code;
	if (nparams)
		memcpy(&out[5], params, nparams);
	out[total - 1] = scs_checksum(out, total);
	return total;
}

size_t scs_build_ping(uint8_t *out, size_t cap, uint8_t id)
{
	return scs_build(out, cap, id, SCS_INST_PING, NULL, 0);
}

size_t scs_build_read(uint8_t *out, size_t cap, uint8_t id, uint8_t addr,
		      uint8_t len)
{
	uint8_t p[2] = { addr, len };
	if (len == 0)
		return 0;
	return scs_build(out, cap, id, SCS_INST_READ, p, sizeof p);
}

size_t scs_build_write(uint8_t *out, size_t cap, uint8_t id, uint8_t addr,
		       const uint8_t *data, size_t len)
{
	uint8_t p[SCS_MAX_PARAMS];
	if (len == 0 || !data || len + 1 > sizeof p)
		return 0;
	p[0] = addr;
	memcpy(&p[1], data, len);
	return scs_build(out, cap, id, SCS_INST_WRITE, p, len + 1);
}

static bool ids_valid(const uint8_t *ids, size_t nids)
{
	if (!ids || nids == 0)
		return false;
	for (size_t i = 0; i < nids; i++)
		if (ids[i] > SCS_MAX_ID)
			return false;
	return true;
}

size_t scs_build_sync_read(uint8_t *out, size_t cap, const uint8_t *ids,
			   size_t nids, uint8_t addr, uint8_t len)
{
	uint8_t p[SCS_MAX_PARAMS];
	if (len == 0 || !ids_valid(ids, nids) || nids + 2 > sizeof p)
		return 0;
	p[0] = addr;
	p[1] = len;
	memcpy(&p[2], ids, nids);
	return scs_build(out, cap, SCS_BROADCAST_ID, SCS_INST_SYNC_READ, p,
			 nids + 2);
}

size_t scs_build_sync_write(uint8_t *out, size_t cap, const uint8_t *ids,
			    size_t nids, uint8_t addr, const uint8_t *data,
			    uint8_t len)
{
	uint8_t p[SCS_MAX_PARAMS];
	size_t n = 2;

	if (len == 0 || !data || !ids_valid(ids, nids) ||
	    2 + nids * (1u + len) > sizeof p)
		return 0;
	p[0] = addr;
	p[1] = len;
	for (size_t i = 0; i < nids; i++) {
		p[n++] = ids[i];
		memcpy(&p[n], &data[i * len], len);
		n += len;
	}
	return scs_build(out, cap, SCS_BROADCAST_ID, SCS_INST_SYNC_WRITE, p,
			 n);
}

size_t scs_build_status(uint8_t *out, size_t cap, uint8_t id, uint8_t error,
			const uint8_t *data, size_t len)
{
	if (id > SCS_MAX_ID)
		return 0;
	return scs_build(out, cap, id, error, data, len);
}

/* Index of the next "FF FF" that is not followed by a third FF, or n. */
static size_t find_header(const uint8_t *buf, size_t n)
{
	for (size_t i = 0; i + 1 < n; i++) {
		if (buf[i] != SCS_HEADER_BYTE || buf[i + 1] != SCS_HEADER_BYTE)
			continue;
		/* FF FF FF: the real header starts one byte later. */
		if (i + 2 < n && buf[i + 2] == SCS_HEADER_BYTE)
			continue;
		return i;
	}
	/* Keep a trailing FF: it may be the first half of a header. */
	return (n > 0 && buf[n - 1] == SCS_HEADER_BYTE) ? n - 1 : n;
}

int scs_parse(const uint8_t *buf, size_t n, struct scs_packet *pkt,
	      size_t *consumed)
{
	size_t start, total;
	uint8_t len;

	if (!buf || !pkt || !consumed)
		return SCS_E_ARG;
	*consumed = 0;
	start = find_header(buf, n);
	if (start > 0) {
		*consumed = start;
		return SCS_E_HEADER;
	}
	if (n < SCS_HEADER_LEN)
		return SCS_E_SHORT;
	len = buf[3];
	if (len < SCS_LEN_MIN) {
		*consumed = 1;
		return SCS_E_LENGTH;
	}
	total = SCS_HEADER_LEN + (size_t)len;
	if (n < total)
		return SCS_E_SHORT;
	if (buf[total - 1] != scs_checksum(buf, total)) {
		*consumed = 1;
		return SCS_E_CHECKSUM;
	}
	pkt->id = buf[2];
	pkt->code = buf[4];
	pkt->nparams = (uint8_t)(len - SCS_LEN_MIN);
	pkt->params = &buf[5];
	*consumed = total;
	return SCS_OK;
}
