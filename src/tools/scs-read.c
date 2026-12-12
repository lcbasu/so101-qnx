/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * scs-read: read registers from one servo. Codelab step 5.
 *
 *   scs-read [-b baud] <port> <id> <addr> <len>
 *
 *   # ./scs-read /dev/ser1 1 0x38 2
 *   tx FF FF 01 04 02 38 02 BE
 *   rx FF FF 01 04 00 00 08 F2 present position 2048
 */
#include "scs_bus.h"
#include "tap.h"

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

struct reg_name {
	uint8_t addr;
	uint8_t len;
	const char *name;
};

static const struct reg_name names[] = {
	{ SCS_REG_MODEL, 2, "model" },
	{ SCS_REG_ID, 1, "id" },
	{ SCS_REG_MIN_LIMIT, 2, "min limit" },
	{ SCS_REG_MAX_LIMIT, 2, "max limit" },
	{ SCS_REG_TORQUE_ENABLE, 1, "torque enable" },
	{ SCS_REG_GOAL_POSITION, 2, "goal position" },
	{ SCS_REG_PRESENT_POSITION, 2, "present position" },
	{ SCS_REG_PRESENT_VOLTAGE, 1, "present voltage (0.1 V)" },
	{ SCS_REG_PRESENT_TEMP, 1, "present temperature (C)" },
};

static int usage(void)
{
	fprintf(stderr,
		"usage: scs-read [-b baud] <port> <id 0-253> <addr> <len 1-64>\n");
	return 2;
}

int main(int argc, char **argv)
{
	struct scs_posix_port pp;
	struct scs_bus bus;
	struct tap tap;
	long baud = TOOL_DEFAULT_BAUD, id, addr, len;
	uint8_t data[64], err = 0;
	int opt, rc;

	while ((opt = getopt(argc, argv, "b:")) != -1) {
		if (opt != 'b' || tool_number(optarg, 1, 4000000, &baud) != 0)
			return usage();
	}
	if (argc - optind != 4 ||
	    tool_number(argv[optind + 1], 0, SCS_MAX_ID, &id) != 0 ||
	    tool_number(argv[optind + 2], 0, 255, &addr) != 0 ||
	    tool_number(argv[optind + 3], 1, (long)sizeof data, &len) != 0)
		return usage();
	if (tool_open(&pp, argv[optind], (uint32_t)baud) != 0)
		return 1;
	scs_bus_init(&bus, tap_port(&tap, scs_posix_port(&pp)), NULL);
	bus.cfg.retries = 0;
	rc = scs_bus_read(&bus, (uint8_t)id, (uint8_t)addr, data, (uint8_t)len,
			  &err);
	tap_print(stdout, "tx", tap.tx, tap.txn);
	putchar('\n');
	scs_posix_close(&pp);
	if (rc != SCS_OK) {
		printf("rx (none): id %ld %s\n", id, scs_strerror(rc));
		return 1;
	}
	tap_print(stdout, "rx", tap.rx, tap.rxn);
	for (size_t i = 0; i < sizeof names / sizeof names[0]; i++) {
		if (names[i].addr != addr || names[i].len != len)
			continue;
		printf(" %s %u", names[i].name,
		       len == 2 ? (unsigned)scs_get_u16(data)
				: (unsigned)data[0]);
	}
	if (err)
		printf(" servo error 0x%02X", err);
	putchar('\n');
	return err ? 1 : 0;
}
