/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "scs_bus.h"

#include <string.h>

void scs_bus_default_cfg(struct scs_bus_cfg *cfg)
{
	cfg->reply_timeout_us = SCS_DEFAULT_REPLY_TIMEOUT_US;
	cfg->retries = SCS_DEFAULT_RETRIES;
	cfg->echo = false;
}

void scs_bus_init(struct scs_bus *bus, struct scs_port port,
		  const struct scs_bus_cfg *cfg)
{
	memset(bus, 0, sizeof *bus);
	bus->port = port;
	if (cfg)
		bus->cfg = *cfg;
	else
		scs_bus_default_cfg(&bus->cfg);
}

static void count_failure(struct scs_bus *bus, int rc)
{
	switch (rc) {
	case SCS_E_TIMEOUT:
		bus->count.timeouts++;
		break;
	case SCS_E_CHECKSUM:
	case SCS_E_LENGTH:
	case SCS_E_HEADER:
		bus->count.crc_err++;
		break;
	case SCS_E_ID:
		bus->count.id_err++;
		break;
	default:
		break;
	}
}

/* Send a packet; on adapters that echo TX into RX, consume and check it. */
static int send_packet(struct scs_bus *bus, const uint8_t *pkt, size_t n)
{
	uint8_t echo[SCS_MAX_PACKET];
	int rc = bus->port.ops->write(bus->port.ctx, pkt, n);

	if (rc != SCS_OK)
		return rc;
	bus->count.tx_packets++;
	if (!bus->cfg.echo)
		return SCS_OK;
	rc = bus->port.ops->read_exact(bus->port.ctx, echo, n,
				       bus->cfg.reply_timeout_us);
	if (rc != SCS_OK)
		return rc;
	return memcmp(echo, pkt, n) == 0 ? SCS_OK : SCS_E_ECHO;
}

/*
 * Read one status packet into buf (SCS_MAX_PACKET bytes). Bytes before a
 * header are skipped one at a time, bounded by one maximum packet length,
 * so noise costs bytes, not the whole transaction.
 */
static int read_status(struct scs_bus *bus, uint8_t *buf,
		       struct scs_packet *pkt)
{
	const struct scs_port_ops *ops = bus->port.ops;
	void *ctx = bus->port.ctx;
	uint32_t timeout = bus->cfg.reply_timeout_us;
	size_t skipped = 0, consumed;
	int rc;

	rc = ops->read_exact(ctx, buf, SCS_HEADER_LEN, timeout);
	if (rc != SCS_OK)
		return rc;
	while (!(buf[0] == SCS_HEADER_BYTE && buf[1] == SCS_HEADER_BYTE &&
		 buf[2] != SCS_HEADER_BYTE)) {
		if (++skipped > SCS_MAX_PACKET)
			return SCS_E_HEADER;
		memmove(buf, buf + 1, SCS_HEADER_LEN - 1);
		rc = ops->read_exact(ctx, buf + SCS_HEADER_LEN - 1, 1, timeout);
		if (rc != SCS_OK)
			return rc;
	}
	if (buf[3] < 2)
		return SCS_E_LENGTH;
	rc = ops->read_exact(ctx, buf + SCS_HEADER_LEN, buf[3], timeout);
	if (rc != SCS_OK)
		return rc;
	rc = scs_parse(buf, SCS_HEADER_LEN + (size_t)buf[3], pkt, &consumed);
	if (rc == SCS_OK)
		bus->count.rx_packets++;
	return rc;
}

/* Request -> one status reply from id carrying exactly nreply params. */
static int transact(struct scs_bus *bus, const uint8_t *req, size_t reqlen,
		    uint8_t id, size_t nreply, uint8_t *reply,
		    uint8_t *servo_err)
{
	uint8_t buf[SCS_MAX_PACKET];
	struct scs_packet pkt;
	int rc = SCS_E_ARG;

	if (reqlen == 0)
		return SCS_E_ARG;
	for (unsigned attempt = 0; attempt <= bus->cfg.retries; attempt++) {
		if (attempt > 0) {
			bus->port.ops->flush_input(bus->port.ctx);
			bus->count.retries++;
		}
		rc = send_packet(bus, req, reqlen);
		if (rc == SCS_E_IO)
			return rc;
		if (rc == SCS_OK)
			rc = read_status(bus, buf, &pkt);
		if (rc == SCS_OK && pkt.id != id)
			rc = SCS_E_ID;
		else if (rc == SCS_OK && pkt.nparams != nreply)
			rc = SCS_E_REPLY;
		if (rc == SCS_OK) {
			if (servo_err)
				*servo_err = pkt.code;
			if (nreply)
				memcpy(reply, pkt.params, nreply);
			return SCS_OK;
		}
		count_failure(bus, rc);
		if (rc == SCS_E_IO)
			return rc;
	}
	return rc;
}

int scs_bus_ping(struct scs_bus *bus, uint8_t id, uint8_t *servo_err)
{
	uint8_t req[SCS_OVERHEAD];
	size_t n;
	if (id > SCS_MAX_ID)
		return SCS_E_ARG;
	n = scs_build_ping(req, sizeof req, id);
	return transact(bus, req, n, id, 0, NULL, servo_err);
}

int scs_bus_read(struct scs_bus *bus, uint8_t id, uint8_t addr, uint8_t *data,
		 uint8_t len, uint8_t *servo_err)
{
	uint8_t req[SCS_OVERHEAD + 2];
	size_t n;
	if (id > SCS_MAX_ID || !data || len == 0)
		return SCS_E_ARG;
	n = scs_build_read(req, sizeof req, id, addr, len);
	return transact(bus, req, n, id, len, data, servo_err);
}

int scs_bus_write(struct scs_bus *bus, uint8_t id, uint8_t addr,
		  const uint8_t *data, uint8_t len, uint8_t *servo_err)
{
	uint8_t req[SCS_MAX_PACKET];
	size_t n;
	if (id > SCS_MAX_ID || !data || len == 0)
		return SCS_E_ARG;
	n = scs_build_write(req, sizeof req, id, addr, data, len);
	return transact(bus, req, n, id, 0, NULL, servo_err);
}

int scs_bus_read_u16(struct scs_bus *bus, uint8_t id, uint8_t addr,
		     uint16_t *value)
{
	uint8_t raw[2];
	int rc = scs_bus_read(bus, id, addr, raw, sizeof raw, NULL);
	if (rc == SCS_OK)
		*value = scs_get_u16(raw);
	return rc;
}

int scs_bus_write_u8(struct scs_bus *bus, uint8_t id, uint8_t addr,
		     uint8_t value)
{
	return scs_bus_write(bus, id, addr, &value, 1, NULL);
}

int scs_bus_sync_write(struct scs_bus *bus, const uint8_t *ids, size_t nids,
		       uint8_t addr, const uint8_t *data, uint8_t len)
{
	uint8_t req[SCS_MAX_PACKET];
	size_t n = scs_build_sync_write(req, sizeof req, ids, nids, addr, data,
					len);
	if (n == 0)
		return SCS_E_ARG;
	return send_packet(bus, req, n);
}

static int slot_of(const uint8_t *ids, size_t nids, uint8_t id)
{
	for (size_t i = 0; i < nids; i++)
		if (ids[i] == id)
			return (int)i;
	return -1;
}

size_t scs_bus_sync_read(struct scs_bus *bus, const uint8_t *ids, size_t nids,
			 uint8_t addr, uint8_t len, uint8_t *data, int *result)
{
	uint8_t req[SCS_MAX_PACKET], buf[SCS_MAX_PACKET];
	size_t n, answered = 0;
	int rc;

	if (!ids || !data || !result || nids == 0 || nids > SCS_MAX_SYNC_IDS)
		return 0;
	for (size_t i = 0; i < nids; i++)
		result[i] = SCS_E_TIMEOUT;
	n = scs_build_sync_read(req, sizeof req, ids, nids, addr, len);
	if (n == 0) {
		for (size_t i = 0; i < nids; i++)
			result[i] = SCS_E_ARG;
		return 0;
	}
	rc = send_packet(bus, req, n);
	/* Collect up to nids replies; stop at the first silence so one dead
	 * servo costs one timeout, not one per remaining slot. */
	for (size_t got = 0; rc == SCS_OK && got < nids; got++) {
		struct scs_packet pkt;
		int slot;

		rc = read_status(bus, buf, &pkt);
		if (rc != SCS_OK) {
			count_failure(bus, rc);
			if (rc == SCS_E_CHECKSUM || rc == SCS_E_LENGTH)
				rc = SCS_OK; /* one bad packet; keep listening */
			continue;
		}
		slot = slot_of(ids, nids, pkt.id);
		if (slot < 0) {
			count_failure(bus, SCS_E_ID);
			continue;
		}
		if (pkt.nparams != len) {
			result[slot] = SCS_E_REPLY;
			continue;
		}
		memcpy(&data[(size_t)slot * len], pkt.params, len);
		result[slot] = SCS_OK;
	}
	for (size_t i = 0; i < nids; i++) {
		if (result[i] != SCS_OK && bus->cfg.retries > 0 &&
		    rc != SCS_E_IO) {
			/* Exactly one individual attempt: a dead servo must
			 * not cost a full retry budget every cycle. */
			uint8_t saved = bus->cfg.retries;

			bus->count.retries++;
			bus->port.ops->flush_input(bus->port.ctx);
			bus->cfg.retries = 0;
			result[i] = scs_bus_read(bus, ids[i], addr,
						 &data[i * len], len, NULL);
			bus->cfg.retries = saved;
		}
		if (result[i] == SCS_OK)
			answered++;
	}
	return answered;
}
