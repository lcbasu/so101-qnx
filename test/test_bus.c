/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Bus transactions against the fake servo bus: replies, timeouts, noise. */
#include "scs_bus.h"
#include "simbus.h"
#include "test.h"

static struct simbus sb;
static struct scs_bus bus;

static const uint8_t IDS[] = { 1, 2, 3, 4, 5, 6 };
static const int32_t START[] = { 2047, 1580, 2214, 2630, 2048, 1920 };

static void setup(void)
{
	struct scs_bus_cfg cfg;
	simbus_init(&sb);
	for (int i = 0; i < 6; i++)
		simbus_add(&sb, IDS[i], START[i]);
	scs_bus_default_cfg(&cfg);
	scs_bus_init(&bus, simbus_port(&sb), &cfg);
}

TEST(ping_answers)
{
	uint8_t err = 0xAA;
	setup();
	CHECK_EQ_INT(scs_bus_ping(&bus, 1, &err), SCS_OK);
	CHECK_EQ_INT(err, 0);
	CHECK_EQ_INT(bus.count.tx_packets, 1);
	CHECK_EQ_INT(bus.count.rx_packets, 1);
}

TEST(ping_missing_servo_times_out_after_retries)
{
	setup();
	CHECK_EQ_INT(scs_bus_ping(&bus, 9, NULL), SCS_E_TIMEOUT);
	CHECK_EQ_INT(bus.count.timeouts, 1 + SCS_DEFAULT_RETRIES);
	CHECK_EQ_INT(bus.count.retries, SCS_DEFAULT_RETRIES);
}

TEST(read_present_position)
{
	uint16_t pos = 0;
	setup();
	CHECK_EQ_INT(scs_bus_read_u16(&bus, 3, SCS_REG_PRESENT_POSITION, &pos),
		     SCS_OK);
	CHECK_EQ_INT(pos, 2214);
}

TEST(read_model_number)
{
	uint16_t model = 0;
	setup();
	CHECK_EQ_INT(scs_bus_read_u16(&bus, 1, SCS_REG_MODEL, &model), SCS_OK);
	CHECK_EQ_INT(model, SCS_MODEL_STS3215);
}

TEST(write_then_move)
{
	uint8_t data[2];
	setup();
	CHECK_EQ_INT(scs_bus_write_u8(&bus, 3, SCS_REG_TORQUE_ENABLE, 1),
		     SCS_OK);
	scs_put_u16(data, 2400);
	CHECK_EQ_INT(scs_bus_write(&bus, 3, SCS_REG_GOAL_POSITION, data, 2,
				   NULL),
		     SCS_OK);
	simbus_advance(&sb, 500000);
	CHECK_EQ_INT(simbus_position(&sb, 3), 2400);
}

TEST(corrupt_reply_is_retried)
{
	uint16_t pos = 0;
	setup();
	simbus_set_fault(&sb, 2, SIM_FAULT_CORRUPT, 1);
	CHECK_EQ_INT(scs_bus_read_u16(&bus, 2, SCS_REG_PRESENT_POSITION, &pos),
		     SCS_OK);
	CHECK_EQ_INT(pos, 1580);
	CHECK_EQ_INT(bus.count.crc_err, 1);
	CHECK_EQ_INT(bus.count.retries, 1);
}

TEST(noise_before_reply_is_skipped)
{
	uint16_t pos = 0;
	setup();
	simbus_set_fault(&sb, 4, SIM_FAULT_NOISE, 1);
	CHECK_EQ_INT(scs_bus_read_u16(&bus, 4, SCS_REG_PRESENT_POSITION, &pos),
		     SCS_OK);
	CHECK_EQ_INT(pos, 2630);
	CHECK_EQ_INT(bus.count.retries, 0);
}

TEST(echo_adapter_is_handled)
{
	uint16_t pos = 0;
	setup();
	sb.echo = true;
	bus.cfg.echo = true;
	CHECK_EQ_INT(scs_bus_read_u16(&bus, 5, SCS_REG_PRESENT_POSITION, &pos),
		     SCS_OK);
	CHECK_EQ_INT(pos, 2048);
}

TEST(missing_echo_is_reported)
{
	uint16_t pos = 0;
	setup();
	bus.cfg.echo = true; /* told to expect an echo the adapter never sends */
	CHECK_EQ_INT(scs_bus_read_u16(&bus, 5, SCS_REG_PRESENT_POSITION, &pos),
		     SCS_E_ECHO);
}

TEST(sync_read_all_six)
{
	uint8_t data[6 * SCS_FEEDBACK_LEN];
	int res[6];
	setup();
	CHECK_EQ_INT(scs_bus_sync_read(&bus, IDS, 6, SCS_FEEDBACK_ADDR,
				       SCS_FEEDBACK_LEN, data, res),
		     6);
	for (int i = 0; i < 6; i++) {
		CHECK_EQ_INT(res[i], SCS_OK);
		CHECK_EQ_INT(scs_get_u16(&data[i * SCS_FEEDBACK_LEN]), START[i]);
		CHECK_EQ_INT(data[i * SCS_FEEDBACK_LEN + 6], SIM_VOLTAGE_DV);
	}
	CHECK_EQ_INT(bus.count.tx_packets, 1);
}

TEST(sync_read_one_silent_servo)
{
	uint8_t data[6 * SCS_FEEDBACK_LEN];
	int res[6];
	setup();
	simbus_set_fault(&sb, 4, SIM_FAULT_SILENT, 0);
	CHECK_EQ_INT(scs_bus_sync_read(&bus, IDS, 6, SCS_FEEDBACK_ADDR,
				       SCS_FEEDBACK_LEN, data, res),
		     5);
	CHECK_EQ_INT(res[3], SCS_E_TIMEOUT);
	CHECK_EQ_INT(res[4], SCS_OK);
	CHECK_EQ_INT(scs_get_u16(&data[5 * SCS_FEEDBACK_LEN]), 1920);
}

TEST(sync_read_recovers_corrupt_servo_individually)
{
	uint8_t data[6 * SCS_FEEDBACK_LEN];
	int res[6];
	setup();
	simbus_set_fault(&sb, 2, SIM_FAULT_CORRUPT, 1);
	CHECK_EQ_INT(scs_bus_sync_read(&bus, IDS, 6, SCS_FEEDBACK_ADDR,
				       SCS_FEEDBACK_LEN, data, res),
		     6);
	CHECK_EQ_INT(scs_get_u16(&data[1 * SCS_FEEDBACK_LEN]), 1580);
	CHECK_EQ_INT(bus.count.crc_err, 1);
}

TEST(sync_write_moves_every_servo)
{
	uint8_t data[6 * SCS_COMMAND_LEN] = { 0 };
	setup();
	for (int i = 0; i < 6; i++) {
		CHECK_EQ_INT(scs_bus_write_u8(&bus, IDS[i],
					      SCS_REG_TORQUE_ENABLE, 1),
			     SCS_OK);
		scs_put_u16(&data[i * SCS_COMMAND_LEN], 2000);
	}
	CHECK_EQ_INT(scs_bus_sync_write(&bus, IDS, 6, SCS_COMMAND_ADDR, data,
					SCS_COMMAND_LEN),
		     SCS_OK);
	simbus_advance(&sb, 1000000);
	for (int i = 0; i < 6; i++)
		CHECK_EQ_INT(simbus_position(&sb, IDS[i]), 2000);
}

TEST(sim_clamps_to_eeprom_limits)
{
	uint8_t v[2];
	setup();
	scs_put_u16(v, 3000);
	CHECK_EQ_INT(scs_bus_write(&bus, 1, SCS_REG_MAX_LIMIT, v, 2, NULL),
		     SCS_OK);
	CHECK_EQ_INT(scs_bus_write_u8(&bus, 1, SCS_REG_TORQUE_ENABLE, 1),
		     SCS_OK);
	scs_put_u16(v, 4000);
	CHECK_EQ_INT(scs_bus_write(&bus, 1, SCS_REG_GOAL_POSITION, v, 2, NULL),
		     SCS_OK);
	simbus_advance(&sb, 1000000);
	CHECK_EQ_INT(simbus_position(&sb, 1), 3000);
}

TEST(sim_inertia_limits_speed)
{
	uint8_t v[2];
	setup();
	CHECK_EQ_INT(scs_bus_write_u8(&bus, 3, SCS_REG_TORQUE_ENABLE, 1),
		     SCS_OK);
	scs_put_u16(v, 1000); /* ticks/s */
	CHECK_EQ_INT(scs_bus_write(&bus, 3, SCS_REG_GOAL_SPEED, v, 2, NULL),
		     SCS_OK);
	scs_put_u16(v, 3014);
	CHECK_EQ_INT(scs_bus_write(&bus, 3, SCS_REG_GOAL_POSITION, v, 2, NULL),
		     SCS_OK);
	simbus_advance(&sb, 100000); /* 0.1 s at most 1000 ticks/s */
	CHECK_NEAR(simbus_position(&sb, 3), 2314, 2);
}

int main(void)
{
	RUN(ping_answers);
	RUN(ping_missing_servo_times_out_after_retries);
	RUN(read_present_position);
	RUN(read_model_number);
	RUN(write_then_move);
	RUN(corrupt_reply_is_retried);
	RUN(noise_before_reply_is_skipped);
	RUN(echo_adapter_is_handled);
	RUN(missing_echo_is_reported);
	RUN(sync_read_all_six);
	RUN(sync_read_one_silent_servo);
	RUN(sync_read_recovers_corrupt_servo_individually);
	RUN(sync_write_moves_every_servo);
	RUN(sim_clamps_to_eeprom_limits);
	RUN(sim_inertia_limits_speed);
	return test_report();
}
