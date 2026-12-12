/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * scs-ping: is one servo alive? Codelab step 5.
 *
 *   scs-ping [-b baud] <port> <id>
 *
 *   # ./scs-ping /dev/ser1 1
 *   tx FF FF 01 02 01 FB
 *   rx FF FF 01 02 00 FC id 1 ok, error 0x00
 */
#include "scs_bus.h"
#include "tap.h"

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

static int usage(void)
{
	fprintf(stderr, "usage: scs-ping [-b baud] <port> <id 0-253>\n");
	return 2;
}

int main(int argc, char **argv)
{
	struct scs_posix_port pp;
	struct scs_bus bus;
	struct tap tap;
	long baud = TOOL_DEFAULT_BAUD, id;
	uint8_t err = 0;
	int opt, rc;

	while ((opt = getopt(argc, argv, "b:")) != -1) {
		if (opt != 'b' || tool_number(optarg, 1, 4000000, &baud) != 0)
			return usage();
	}
	if (argc - optind != 2 ||
	    tool_number(argv[optind + 1], 0, SCS_MAX_ID, &id) != 0)
		return usage();
	if (tool_open(&pp, argv[optind], (uint32_t)baud) != 0)
		return 1;
	scs_bus_init(&bus, tap_port(&tap, scs_posix_port(&pp)), NULL);
	bus.cfg.retries = 0; /* show exactly one exchange */
	rc = scs_bus_ping(&bus, (uint8_t)id, &err);
	tap_print(stdout, "tx", tap.tx, tap.txn);
	putchar('\n');
	if (rc != SCS_OK) {
		printf("rx (none): id %ld %s\n", id, scs_strerror(rc));
		scs_posix_close(&pp);
		return 1;
	}
	tap_print(stdout, "rx", tap.rx, tap.rxn);
	printf(" id %ld ok, error 0x%02X\n", id, err);
	scs_posix_close(&pp);
	return err ? 1 : 0;
}
