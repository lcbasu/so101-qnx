/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Integration: the real POSIX serial port code talking to the fake servo
 * bus across a pty, in another process, with real timeouts. This is the
 * same path the driver takes in QEMU with sim-bus.
 */
#include "scs_bus.h"
#include "simbus_pty.h"
#include "so101_joint.h"
#include "test.h"

#include <signal.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

#define TEST_BAUD 115200u
#define SETTLE_US 300000u

static const int32_t START[SO101_NJOINT] = { 2047, 1580, 2214,
					     2630, 2048, 1920 };
static struct simbus_pty pty;
static pid_t child = -1;
static volatile sig_atomic_t child_stop;

static void on_term(int sig)
{
	(void)sig;
	child_stop = 1;
}

static int start_sim(bool silent4)
{
	if (simbus_pty_open(&pty) != 0)
		return -1;
	child = fork();
	if (child < 0)
		return -1;
	if (child == 0) {
		static struct simbus sb;
		signal(SIGTERM, on_term);
		simbus_init(&sb);
		for (int j = 0; j < SO101_NJOINT; j++)
			simbus_add(&sb, so101_joints[j].id, START[j]);
		if (silent4)
			simbus_set_fault(&sb, 4, SIM_FAULT_SILENT, 0);
		_exit(simbus_serve(&sb, pty.master, &child_stop) == 0 ? 0 : 1);
	}
	return 0;
}

static void stop_sim(void)
{
	if (child > 0) {
		kill(child, SIGTERM);
		(void)waitpid(child, NULL, 0);
		child = -1;
	}
	simbus_pty_close(&pty);
}

TEST(ping_and_sync_read_over_a_pty)
{
	struct scs_posix_port pp;
	struct scs_bus bus;
	uint8_t ids[SO101_NJOINT], data[SO101_NJOINT * SCS_FEEDBACK_LEN];
	int res[SO101_NJOINT];
	CHECK_EQ_INT(start_sim(false), 0);
	CHECK_EQ_INT(scs_posix_open(&pp, pty.path, TEST_BAUD), SCS_OK);
	scs_bus_init(&bus, scs_posix_port(&pp), NULL);
	bus.cfg.reply_timeout_us = 50000; /* a loaded CI box, not a Pi */
	for (int j = 0; j < SO101_NJOINT; j++)
		ids[j] = so101_joints[j].id;
	CHECK_EQ_INT(scs_bus_ping(&bus, 1, NULL), SCS_OK);
	CHECK_EQ_INT(scs_bus_sync_read(&bus, ids, SO101_NJOINT,
				       SCS_FEEDBACK_ADDR, SCS_FEEDBACK_LEN,
				       data, res),
		     SO101_NJOINT);
	for (int j = 0; j < SO101_NJOINT; j++)
		CHECK_EQ_INT(scs_get_u16(&data[j * SCS_FEEDBACK_LEN]), START[j]);
	scs_posix_close(&pp);
	stop_sim();
}

TEST(write_moves_a_servo_in_real_time)
{
	struct scs_posix_port pp;
	struct scs_bus bus;
	uint8_t goal[2];
	uint16_t pos = 0;
	CHECK_EQ_INT(start_sim(false), 0);
	CHECK_EQ_INT(scs_posix_open(&pp, pty.path, TEST_BAUD), SCS_OK);
	scs_bus_init(&bus, scs_posix_port(&pp), NULL);
	bus.cfg.reply_timeout_us = 50000;
	CHECK_EQ_INT(scs_bus_write_u8(&bus, 3, SCS_REG_TORQUE_ENABLE, 1),
		     SCS_OK);
	scs_put_u16(goal, 2400);
	CHECK_EQ_INT(scs_bus_write(&bus, 3, SCS_REG_GOAL_POSITION, goal, 2,
				   NULL),
		     SCS_OK);
	usleep(SETTLE_US);
	CHECK_EQ_INT(scs_bus_read_u16(&bus, 3, SCS_REG_PRESENT_POSITION, &pos),
		     SCS_OK);
	CHECK_EQ_INT(pos, 2400);
	scs_posix_close(&pp);
	stop_sim();
}

TEST(silent_servo_times_out_for_real)
{
	struct scs_posix_port pp;
	struct scs_bus bus;
	CHECK_EQ_INT(start_sim(true), 0);
	CHECK_EQ_INT(scs_posix_open(&pp, pty.path, TEST_BAUD), SCS_OK);
	scs_bus_init(&bus, scs_posix_port(&pp), NULL);
	bus.cfg.reply_timeout_us = 20000;
	bus.cfg.retries = 1;
	CHECK_EQ_INT(scs_bus_ping(&bus, 4, NULL), SCS_E_TIMEOUT);
	CHECK_EQ_INT(bus.count.timeouts, 2);
	CHECK_EQ_INT(scs_bus_ping(&bus, 5, NULL), SCS_OK);
	scs_posix_close(&pp);
	stop_sim();
}

/* Regression: the tools' default 1 Mbaud was refused on macOS, so
 * `scs-ping <sim-bus pty> 1` failed with "baud 1000000 is not supported". */
TEST(factory_baud_opens_where_termios_can_say_it)
{
#if defined(__APPLE__) || defined(__QNXNTO__) || defined(B1000000)
	struct scs_posix_port pp;
	struct scs_bus bus;
	CHECK_EQ_INT(start_sim(false), 0);
	CHECK_EQ_INT(scs_posix_open(&pp, pty.path, 1000000u), SCS_OK);
	scs_bus_init(&bus, scs_posix_port(&pp), NULL);
	bus.cfg.reply_timeout_us = 50000;
	CHECK_EQ_INT(scs_bus_ping(&bus, 1, NULL), SCS_OK);
	scs_posix_close(&pp);
	stop_sim();
#endif
}

int main(void)
{
	RUN(ping_and_sync_read_over_a_pty);
	stop_sim(); /* if a check failed mid-test */
	RUN(write_moves_a_servo_in_real_time);
	stop_sim();
	RUN(silent_servo_times_out_for_real);
	stop_sim();
	RUN(factory_baud_opens_where_termios_can_say_it);
	return test_report();
}
