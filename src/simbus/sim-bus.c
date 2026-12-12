/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * sim-bus: six simulated STS3215 servos on a pty, for running devs-scsbus
 * (in QEMU or on a Pi with no arm attached) and the host tools.
 *
 *   sim-bus [-l link] [-e] [-f id:silent|corrupt|noise]...
 *
 *   -l link   also make a symlink to the pty (e.g. /tmp/so101-bus)
 *   -e        echo every request back, like adapters without TX gating
 *   -f        start with a fault on one servo
 *
 * The arm starts in the pose from the mocks. SIGUSR1 toggles servo 4
 * silent, so the "servo not answering" console state can be shown live.
 */
#include "simbus.h"
#include "simbus_pty.h"
#include "so101_joint.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define TOGGLE_SERVO_ID 4u

static const int32_t START_POSE[SO101_NJOINT] = { 2047, 1580, 2214,
						  2630, 2048, 1920 };

/* Any signal wakes the serve loop; the flags say which one it was. */
static volatile sig_atomic_t wake;
static volatile sig_atomic_t stop;
static volatile sig_atomic_t toggle;

static void on_stop(int sig)
{
	(void)sig;
	stop = 1;
	wake = 1;
}

static void on_toggle(int sig)
{
	(void)sig;
	toggle = 1;
	wake = 1;
}

static void usage(void)
{
	fprintf(stderr, "usage: sim-bus [-l link] [-e] "
			"[-f id:silent|corrupt|noise]...\n");
}

static int parse_fault(struct simbus *sb, const char *arg)
{
	char *end;
	long id = strtol(arg, &end, 10);
	enum sim_fault f;

	if (end == arg || *end != ':' || id < 1 || id > SO101_NJOINT)
		return -1;
	if (strcmp(end + 1, "silent") == 0)
		f = SIM_FAULT_SILENT;
	else if (strcmp(end + 1, "corrupt") == 0)
		f = SIM_FAULT_CORRUPT;
	else if (strcmp(end + 1, "noise") == 0)
		f = SIM_FAULT_NOISE;
	else
		return -1;
	simbus_set_fault(sb, (uint8_t)id, f, 0);
	return 0;
}

static void install(int sig, void (*fn)(int))
{
	struct sigaction sa;
	memset(&sa, 0, sizeof sa);
	sa.sa_handler = fn;
	sigemptyset(&sa.sa_mask);
	(void)sigaction(sig, &sa, NULL);
}

int main(int argc, char **argv)
{
	static struct simbus sb;
	struct simbus_pty pty;
	const char *link_path = NULL;
	int opt, rc;

	simbus_init(&sb);
	for (int j = 0; j < SO101_NJOINT; j++)
		simbus_add(&sb, so101_joints[j].id, START_POSE[j]);
	while ((opt = getopt(argc, argv, "l:ef:h")) != -1) {
		switch (opt) {
		case 'l':
			link_path = optarg;
			break;
		case 'e':
			sb.echo = true;
			break;
		case 'f':
			if (parse_fault(&sb, optarg) != 0) {
				fprintf(stderr,
					"sim-bus: bad fault '%s': use id:silent, "
					"id:corrupt or id:noise with id 1-6\n",
					optarg);
				return 2;
			}
			break;
		default:
			usage();
			return opt == 'h' ? 0 : 2;
		}
	}
	if (simbus_pty_open(&pty) != 0) {
		fprintf(stderr, "sim-bus: cannot open a pty: %s\n",
			strerror(errno));
		return 1;
	}
	if (link_path) {
		(void)unlink(link_path);
		if (symlink(pty.path, link_path) != 0) {
			fprintf(stderr, "sim-bus: cannot link %s -> %s: %s\n",
				link_path, pty.path, strerror(errno));
			simbus_pty_close(&pty);
			return 1;
		}
	}
	install(SIGINT, on_stop);
	install(SIGTERM, on_stop);
	install(SIGUSR1, on_toggle);
	printf("sim-bus: %d servos on %s%s%s\n", SO101_NJOINT, pty.path,
	       link_path ? " -> " : "", link_path ? link_path : "");
	fflush(stdout);

	rc = 0;
	while (!stop && rc == 0) {
		rc = simbus_serve(&sb, pty.master, &wake);
		wake = 0;
		if (toggle) {
			struct sim_servo *s = simbus_find(&sb, TOGGLE_SERVO_ID);
			bool silent = s && s->fault == SIM_FAULT_SILENT;
			simbus_set_fault(&sb, TOGGLE_SERVO_ID,
					 silent ? SIM_FAULT_NONE
						: SIM_FAULT_SILENT,
					 0);
			fprintf(stderr, "sim-bus: servo %u %s\n",
				TOGGLE_SERVO_ID,
				silent ? "answering again" : "silent");
			toggle = 0;
		}
	}
	if (link_path)
		(void)unlink(link_path);
	simbus_pty_close(&pty);
	if (rc != 0)
		fprintf(stderr, "sim-bus: pty I/O failed: %s\n",
			strerror(errno));
	return rc == 0 ? 0 : 1;
}
