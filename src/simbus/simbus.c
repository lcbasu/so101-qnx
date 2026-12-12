/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "simbus.h"

#include "scs_proto.h"
#include "so101_joint.h"

#include <math.h>
#include <string.h>

#define SIM_STEP_US 1000u             /* physics sub-step */
#define SIM_HOLD_LOAD 40.0            /* 4 % to hold against gravity */
#define SIM_LOAD_PER_ACCEL (1.0 / 40.0) /* load units per tick/s^2 */
#define SIM_LOAD_PER_SPEED 0.05       /* friction, load units per tick/s */
#define SIM_LOAD_MAX 1000.0
#define SIM_HEAT_PER_LOAD 0.00005     /* degrees/s per load unit */
#define SIM_COOL_RATE 0.002           /* fraction of excess heat lost per s */
#define SIM_NOISE_BYTES 3u

static const uint8_t noise[SIM_NOISE_BYTES] = { 0x00, 0x13, 0xFF };

void simbus_init(struct simbus *sb)
{
	memset(sb, 0, sizeof *sb);
}

static uint16_t reg16(const struct sim_servo *s, uint8_t addr)
{
	return scs_get_u16(&s->regs[addr]);
}

/* Present-value registers follow the physics. */
static void sync_feedback(struct sim_servo *s)
{
	double pos = s->pos;
	if (pos < 0)
		pos = 0;
	if (pos > SIM_TICK_MAX)
		pos = SIM_TICK_MAX;
	scs_put_u16(&s->regs[SCS_REG_PRESENT_POSITION],
		    scs_encode_sm((int32_t)lround(pos), SCS_POSITION_SIGN_BIT));
	scs_put_u16(&s->regs[SCS_REG_PRESENT_SPEED],
		    scs_encode_sm((int32_t)lround(s->vel), SCS_SPEED_SIGN_BIT));
	scs_put_u16(&s->regs[SCS_REG_PRESENT_LOAD],
		    scs_encode_sm((int32_t)lround(s->load),
				  SCS_LOAD_DIRECTION_BIT));
	s->regs[SCS_REG_PRESENT_VOLTAGE] = SIM_VOLTAGE_DV;
	s->regs[SCS_REG_PRESENT_TEMP] = (uint8_t)lround(s->temp);
}

struct sim_servo *simbus_find(struct simbus *sb, uint8_t id)
{
	for (size_t i = 0; i < SIM_MAX_SERVOS; i++)
		if (sb->servo[i].present && sb->servo[i].regs[SCS_REG_ID] == id)
			return &sb->servo[i];
	return NULL;
}

struct sim_servo *simbus_add(struct simbus *sb, uint8_t id, int32_t pos)
{
	if (id > SCS_MAX_ID || simbus_find(sb, id))
		return NULL;
	for (size_t i = 0; i < SIM_MAX_SERVOS; i++) {
		struct sim_servo *s = &sb->servo[i];
		if (s->present)
			continue;
		memset(s, 0, sizeof *s);
		s->present = true;
		s->pos = pos;
		s->temp = SIM_AMBIENT_C;
		s->regs[SCS_REG_FW_MAJOR] = SIM_FW_MAJOR;
		s->regs[SCS_REG_FW_MINOR] = SIM_FW_MINOR;
		scs_put_u16(&s->regs[SCS_REG_MODEL], SCS_MODEL_STS3215);
		s->regs[SCS_REG_ID] = id;
		scs_put_u16(&s->regs[SCS_REG_MIN_LIMIT], 0);
		scs_put_u16(&s->regs[SCS_REG_MAX_LIMIT], SIM_TICK_MAX);
		scs_put_u16(&s->regs[SCS_REG_GOAL_POSITION],
			    scs_encode_sm(pos, SCS_POSITION_SIGN_BIT));
		s->regs[SCS_REG_LOCK] = 1;
		sync_feedback(s);
		return s;
	}
	return NULL;
}

static double servo_goal(const struct sim_servo *s)
{
	double goal = scs_decode_sm(reg16(s, SCS_REG_GOAL_POSITION),
				    SCS_POSITION_SIGN_BIT);
	double lo = reg16(s, SCS_REG_MIN_LIMIT);
	double hi = reg16(s, SCS_REG_MAX_LIMIT);
	/* A real servo clamps goals to its EEPROM angle limits. */
	if (hi > lo) {
		if (goal < lo)
			goal = lo;
		if (goal > hi)
			goal = hi;
	}
	return goal;
}

static void step_servo(struct sim_servo *s, double dt)
{
	double before = s->vel;

	if (s->regs[SCS_REG_TORQUE_ENABLE]) {
		/* The servo's own profile is the same trapezoid the driver
		 * uses; reusing it keeps one implementation of the maths. */
		struct so101_slew sl = { .pos = s->pos, .vel = s->vel };
		double vmax = reg16(s, SCS_REG_GOAL_SPEED);
		double amax = s->regs[SCS_REG_ACCEL] * SIM_ACCEL_UNIT;
		if (vmax <= 0)
			vmax = SIM_DEFAULT_MAX_SPEED;
		so101_slew_step(&sl, servo_goal(s), vmax, amax, dt);
		s->pos = sl.pos;
		s->vel = sl.vel;
	} else {
		s->vel = 0; /* limp: stays where a hand leaves it */
	}
	{
		double accel = (s->vel - before) / dt;
		double effort = SIM_HOLD_LOAD + fabs(accel) * SIM_LOAD_PER_ACCEL +
				fabs(s->vel) * SIM_LOAD_PER_SPEED;
		if (!s->regs[SCS_REG_TORQUE_ENABLE])
			effort = 0;
		if (effort > SIM_LOAD_MAX)
			effort = SIM_LOAD_MAX;
		s->load = (accel < 0) ? -effort : effort;
	}
	s->temp += dt * (fabs(s->load) * SIM_HEAT_PER_LOAD -
			 (s->temp - SIM_AMBIENT_C) * SIM_COOL_RATE);
}

void simbus_advance(struct simbus *sb, uint64_t dt_us)
{
	while (dt_us > 0) {
		uint64_t step = dt_us < SIM_STEP_US ? dt_us : SIM_STEP_US;
		double dt = (double)step / 1e6;
		for (size_t i = 0; i < SIM_MAX_SERVOS; i++) {
			if (!sb->servo[i].present)
				continue;
			step_servo(&sb->servo[i], dt);
			sync_feedback(&sb->servo[i]);
		}
		sb->now_us += step;
		dt_us -= step;
	}
}

void simbus_set_fault(struct simbus *sb, uint8_t id, enum sim_fault fault,
		      unsigned count)
{
	struct sim_servo *s = simbus_find(sb, id);
	if (!s)
		return;
	s->fault = fault;
	s->fault_left = count;
}

void simbus_push(struct simbus *sb, uint8_t id, int32_t pos)
{
	struct sim_servo *s = simbus_find(sb, id);
	if (!s)
		return;
	s->pos = pos;
	s->vel = 0;
	sync_feedback(s);
}

int32_t simbus_position(const struct simbus *sb, uint8_t id)
{
	struct sim_servo *s = simbus_find((struct simbus *)sb, id);
	return s ? (int32_t)lround(s->pos) : -1;
}

int32_t simbus_goal(const struct simbus *sb, uint8_t id)
{
	struct sim_servo *s = simbus_find((struct simbus *)sb, id);
	return s ? (int32_t)lround(servo_goal(s)) : -1;
}

bool simbus_torque(const struct simbus *sb, uint8_t id)
{
	struct sim_servo *s = simbus_find((struct simbus *)sb, id);
	return s && s->regs[SCS_REG_TORQUE_ENABLE];
}

static void queue(struct simbus *sb, const uint8_t *bytes, size_t n)
{
	if (n > SIM_TX_CAP - sb->txn)
		n = SIM_TX_CAP - sb->txn; /* a master that never reads loses */
	memcpy(&sb->tx[sb->txn], bytes, n);
	sb->txn += n;
}

static void reply(struct simbus *sb, struct sim_servo *s, uint8_t error,
		  const uint8_t *data, size_t len)
{
	uint8_t pkt[SCS_MAX_PACKET];
	size_t n;
	enum sim_fault fault = s->fault;

	if (fault == SIM_FAULT_SILENT)
		goto consumed;
	n = scs_build_status(pkt, sizeof pkt, s->regs[SCS_REG_ID], error, data,
			     len);
	if (n == 0)
		return;
	if (fault == SIM_FAULT_CORRUPT)
		pkt[n - 1] ^= 0xFFu;
	if (fault == SIM_FAULT_NOISE)
		queue(sb, noise, sizeof noise);
	queue(sb, pkt, n);
	s->replies++;
	sb->stats.replies++;
consumed:
	if (fault != SIM_FAULT_NONE && s->fault_left > 0 &&
	    --s->fault_left == 0)
		s->fault = SIM_FAULT_NONE;
}

static bool in_table(uint8_t addr, size_t len)
{
	return len > 0 && (size_t)addr + len <= SIM_REGS;
}

static void reply_read(struct simbus *sb, struct sim_servo *s, uint8_t addr,
		       uint8_t len)
{
	if (!in_table(addr, len)) {
		reply(sb, s, SIM_ERR_RANGE, NULL, 0);
		return;
	}
	reply(sb, s, 0, &s->regs[addr], len);
}

static bool write_regs(struct sim_servo *s, uint8_t addr, const uint8_t *data,
		       size_t len)
{
	if (!in_table(addr, len))
		return false;
	memcpy(&s->regs[addr], data, len);
	return true;
}

static void handle(struct simbus *sb, const struct scs_packet *p)
{
	struct sim_servo *s = simbus_find(sb, p->id);
	bool broadcast = p->id == SCS_BROADCAST_ID;

	sb->stats.requests++;
	switch (p->code) {
	case SCS_INST_PING:
		if (broadcast) {
			for (uint8_t id = 0; id <= SCS_MAX_ID; id++) {
				struct sim_servo *b = simbus_find(sb, id);
				if (b)
					reply(sb, b, 0, NULL, 0);
			}
		} else if (s) {
			reply(sb, s, 0, NULL, 0);
		}
		break;
	case SCS_INST_READ:
		if (s && p->nparams == 2)
			reply_read(sb, s, p->params[0], p->params[1]);
		break;
	case SCS_INST_WRITE:
		if (p->nparams < 2)
			break;
		if (broadcast) {
			for (size_t i = 0; i < SIM_MAX_SERVOS; i++)
				if (sb->servo[i].present)
					(void)write_regs(&sb->servo[i],
							 p->params[0],
							 &p->params[1],
							 p->nparams - 1u);
		} else if (s) {
			bool ok = write_regs(s, p->params[0], &p->params[1],
					     p->nparams - 1u);
			reply(sb, s, ok ? 0 : SIM_ERR_RANGE, NULL, 0);
		}
		break;
	case SCS_INST_SYNC_WRITE: {
		uint8_t addr, len;
		size_t off = 2;
		if (p->nparams < 2)
			break;
		addr = p->params[0];
		len = p->params[1];
		while (len && off + 1u + len <= p->nparams) {
			struct sim_servo *t = simbus_find(sb, p->params[off]);
			if (t)
				(void)write_regs(t, addr, &p->params[off + 1],
						 len);
			off += 1u + len;
		}
		break;
	}
	case SCS_INST_SYNC_READ:
		if (p->nparams < 3)
			break;
		for (size_t i = 2; i < p->nparams; i++) {
			struct sim_servo *t = simbus_find(sb, p->params[i]);
			if (t)
				reply_read(sb, t, p->params[0], p->params[1]);
		}
		break;
	default:
		/* REG_WRITE/ACTION and unknown instructions: not used by the
		 * driver; a real servo would answer, the fake stays silent. */
		break;
	}
}

void simbus_feed(struct simbus *sb, const uint8_t *bytes, size_t n)
{
	if (sb->echo)
		queue(sb, bytes, n);
	while (n > 0) {
		size_t room = SIM_RX_CAP - sb->rxn;
		size_t take = n < room ? n : room;
		size_t used;
		memcpy(&sb->rx[sb->rxn], bytes, take);
		sb->rxn += take;
		bytes += take;
		n -= take;
		for (;;) {
			struct scs_packet pkt;
			int rc = scs_parse(sb->rx, sb->rxn, &pkt, &used);
			if (rc == SCS_E_SHORT)
				break;
			if (rc == SCS_OK)
				handle(sb, &pkt);
			else
				sb->stats.bad_requests++;
			memmove(sb->rx, sb->rx + used, sb->rxn - used);
			sb->rxn -= used;
		}
		if (sb->rxn == SIM_RX_CAP)
			sb->rxn = 0; /* cannot be a packet: drop it */
	}
}

size_t simbus_take(struct simbus *sb, uint8_t *out, size_t cap)
{
	size_t n = sb->txn < cap ? sb->txn : cap;
	memcpy(out, sb->tx, n);
	memmove(sb->tx, sb->tx + n, sb->txn - n);
	sb->txn -= n;
	return n;
}

static int port_write(void *ctx, const uint8_t *buf, size_t n)
{
	simbus_feed(ctx, buf, n);
	return SCS_OK;
}

static int port_read_exact(void *ctx, uint8_t *buf, size_t n,
			   uint32_t timeout_us)
{
	struct simbus *sb = ctx;
	if (sb->txn < n) {
		/* The master waited the whole timeout for bytes that never
		 * came: charge that to the simulated clock, drop the rest. */
		sb->txn = 0;
		simbus_advance(sb, timeout_us);
		return SCS_E_TIMEOUT;
	}
	(void)simbus_take(sb, buf, n);
	return SCS_OK;
}

static void port_flush_input(void *ctx)
{
	struct simbus *sb = ctx;
	sb->txn = 0;
}

static const struct scs_port_ops simbus_ops = {
	.write = port_write,
	.read_exact = port_read_exact,
	.flush_input = port_flush_input,
};

struct scs_port simbus_port(struct simbus *sb)
{
	struct scs_port port = { .ops = &simbus_ops, .ctx = sb };
	return port;
}
