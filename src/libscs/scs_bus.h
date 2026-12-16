/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Request/reply transactions on a half-duplex Feetech bus: ping, read, write,
 * sync read and sync write, each with a reply timeout, bounded retries and
 * resynchronisation after line noise. Counters feed /dev/so101/status.
 */
#ifndef SCS_BUS_H
#define SCS_BUS_H

#include "scs_port.h"
#include "scs_proto.h"

#include <stdbool.h>

/* A healthy STS3215 answers in well under a millisecond at 1 Mbaud. */
#define SCS_DEFAULT_REPLY_TIMEOUT_US 1500u
#define SCS_DEFAULT_RETRIES 2u
#define SCS_MAX_SYNC_IDS 16u

struct scs_bus_cfg {
	uint32_t reply_timeout_us; /* per status packet */
	uint8_t retries;           /* extra attempts after the first */
	bool echo;                 /* adapter loops TX back into RX */
};

struct scs_bus_counters {
	uint32_t tx_packets;
	uint32_t rx_packets;
	uint32_t crc_err;  /* checksum or length errors */
	uint32_t timeouts;
	uint32_t id_err;   /* reply from an unexpected id */
	uint32_t retries;
};

struct scs_bus {
	struct scs_port port;
	struct scs_bus_cfg cfg;
	struct scs_bus_counters count;
};

void scs_bus_default_cfg(struct scs_bus_cfg *cfg);
void scs_bus_init(struct scs_bus *bus, struct scs_port port,
		  const struct scs_bus_cfg *cfg);

/* All calls return SCS_OK or a negative scs_result. *servo_err (optional)
 * receives the status packet's error byte when a reply arrived. */
int scs_bus_ping(struct scs_bus *bus, uint8_t id, uint8_t *servo_err);
int scs_bus_read(struct scs_bus *bus, uint8_t id, uint8_t addr, uint8_t *data,
		 uint8_t len, uint8_t *servo_err);
int scs_bus_write(struct scs_bus *bus, uint8_t id, uint8_t addr,
		  const uint8_t *data, uint8_t len, uint8_t *servo_err);
int scs_bus_read_u16(struct scs_bus *bus, uint8_t id, uint8_t addr,
		     uint16_t *value);
int scs_bus_write_u8(struct scs_bus *bus, uint8_t id, uint8_t addr,
		     uint8_t value);

/* Fire-and-forget: sync write has no reply. data is nids blocks of len. */
int scs_bus_sync_write(struct scs_bus *bus, const uint8_t *ids, size_t nids,
		       uint8_t addr, const uint8_t *data, uint8_t len);

/*
 * One sync-read request; collect one status packet per id in any order.
 * data receives nids blocks of len bytes in ids order; result[i] is SCS_OK
 * or the reason servo i gave no usable reply. A servo that missed the sync
 * read gets one individual read (if retries > 0) before it is reported.
 * Returns how many servos answered.
 */
size_t scs_bus_sync_read(struct scs_bus *bus, const uint8_t *ids, size_t nids,
			 uint8_t addr, uint8_t len, uint8_t *data,
			 int *result);

#endif /* SCS_BUS_H */
