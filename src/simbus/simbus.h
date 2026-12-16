/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * A fake Feetech bus: simulated STS3215 servos with a control table, inertia
 * (speed- and acceleration-limited motion), load and temperature, plus
 * injectable faults: silence, corrupt checksums, line noise.
 *
 * It is deterministic. Time only moves when the caller calls
 * simbus_advance(), or when the master waits for a reply that never comes
 * (that wait is charged to the simulated clock). Used by the host tests,
 * through simbus_port(), and by the sim-bus program, which serves the same
 * servos on a pty so the real driver can run in QEMU with no arm attached.
 */
#ifndef SIMBUS_H
#define SIMBUS_H

#include "scs_port.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SIM_MAX_SERVOS 8u
#define SIM_REGS 128u
#define SIM_TX_CAP 4096u
#define SIM_RX_CAP 1024u

/* Physics defaults, close to an unloaded STS3215 at 7.4 V. */
#define SIM_DEFAULT_MAX_SPEED 3000.0 /* ticks/s when goal speed is 0 */
#define SIM_ACCEL_UNIT 100.0         /* ticks/s^2 per accel register unit */
#define SIM_AMBIENT_C 30.0
#define SIM_VOLTAGE_DV 74u           /* 7.4 V in 0.1 V units */
#define SIM_FW_MAJOR 3u
#define SIM_FW_MINOR 10u
#define SIM_TICK_MAX 4095

/* Error byte a simulated servo sets when a request is out of its table. */
#define SIM_ERR_RANGE 0x08u

enum sim_fault {
	SIM_FAULT_NONE = 0,
	SIM_FAULT_SILENT,  /* never answers: unplugged cable */
	SIM_FAULT_CORRUPT, /* answers with a wrong checksum */
	SIM_FAULT_NOISE,   /* noise bytes on the line before the answer */
};

struct sim_servo {
	bool present;
	uint8_t regs[SIM_REGS];
	double pos;  /* ticks */
	double vel;  /* ticks/s */
	double temp; /* degrees C */
	double load; /* -1000..1000, 0.1 % of max torque */
	enum sim_fault fault;
	unsigned fault_left; /* replies still affected; 0 = until cleared */
	uint32_t replies;
};

struct simbus_stats {
	uint32_t requests;
	uint32_t replies;
	uint32_t bad_requests; /* checksum or framing errors from the master */
};

struct simbus {
	struct sim_servo servo[SIM_MAX_SERVOS];
	uint8_t rx[SIM_RX_CAP]; /* master -> servos, not yet a whole packet */
	size_t rxn;
	uint8_t tx[SIM_TX_CAP]; /* servos -> master, not yet read */
	size_t txn;
	bool echo;              /* loop master bytes back like some adapters */
	uint64_t now_us;
	struct simbus_stats stats;
};

void simbus_init(struct simbus *sb);
/* Add a servo with its id at a starting position, torque off. */
struct sim_servo *simbus_add(struct simbus *sb, uint8_t id, int32_t pos);
struct sim_servo *simbus_find(struct simbus *sb, uint8_t id);
/* Move the physics forward by dt_us. */
void simbus_advance(struct simbus *sb, uint64_t dt_us);
/* Inject a fault on id for the next count replies (0 = until cleared). */
void simbus_set_fault(struct simbus *sb, uint8_t id, enum sim_fault fault,
		      unsigned count);
/* Apply an external force: put the servo at pos (a hand moving the arm). */
void simbus_push(struct simbus *sb, uint8_t id, int32_t pos);
int32_t simbus_position(const struct simbus *sb, uint8_t id);
int32_t simbus_goal(const struct simbus *sb, uint8_t id);
bool simbus_torque(const struct simbus *sb, uint8_t id);

/* Feed master bytes; replies are queued for simbus_take(). */
void simbus_feed(struct simbus *sb, const uint8_t *bytes, size_t n);
/* Move up to cap queued reply bytes into out; returns how many. */
size_t simbus_take(struct simbus *sb, uint8_t *out, size_t cap);

/* A port the bus layer can use directly, in-process. */
struct scs_port simbus_port(struct simbus *sb);

#endif /* SIMBUS_H */
