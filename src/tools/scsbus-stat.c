/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * scsbus-stat: our own control loop's timing, from /dev/so101/timing. These
 * numbers describe this driver on this board, never QNX itself.
 *
 *   scsbus-stat [-r /dev/so101]
 */
#include "so101_text.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define TIMING_MAX 1024
#define BAR_WIDTH 15

static int usage(void)
{
	fprintf(stderr, "usage: scsbus-stat [-r root]   (default /dev/so101)\n");
	return 2;
}

static void bar(uint32_t count, uint32_t peak)
{
	uint32_t n = peak ? (count * BAR_WIDTH + peak - 1) / peak : 0;
	if (count == 0)
		return;
	if (n == 0)
		n = 1;
	for (uint32_t i = 0; i < n; i++)
		fputs(i + 1 == n && count * BAR_WIDTH < peak ? "▏" : "█",
		      stdout);
}

int main(int argc, char **argv)
{
	const char *root = "/dev/so101";
	char path[256], buf[TIMING_MAX];
	struct so101_timing t;
	const char *why;
	uint32_t peak = 0;
	ssize_t n;
	int fd, opt;

	while ((opt = getopt(argc, argv, "r:")) != -1) {
		if (opt != 'r')
			return usage();
		root = optarg;
	}
	if (optind != argc)
		return usage();
	if (snprintf(path, sizeof path, "%s/timing", root) >= (int)sizeof path)
		return usage();
	fd = open(path, O_RDONLY);
	if (fd < 0) {
		fprintf(stderr, "%s: %s (is devs-scsbus running?)\n", path,
			strerror(errno));
		return 1;
	}
	n = read(fd, buf, sizeof buf - 1);
	(void)close(fd);
	if (n < 0) {
		fprintf(stderr, "%s: %s\n", path, strerror(errno));
		return 1;
	}
	buf[n] = '\0';
	why = so101_parse_timing(buf, (size_t)n, &t);
	if (why) {
		fprintf(stderr, "%s: %s\n", path, why);
		return 1;
	}
	printf("cycles %u target %u us missed %u\n", (unsigned)t.window_cycles,
	       (unsigned)t.target_us, (unsigned)t.missed);
	printf("period error        count\n");
	for (int i = 0; i < SO101_HIST_BINS; i++)
		if (t.hist[i] > peak)
			peak = t.hist[i];
	for (int i = 0; i < SO101_HIST_BINS; i++) {
		int lo = SO101_HIST_LO_US + i * SO101_HIST_BIN_US;
		if (!t.hist[i])
			continue;
		printf(" %4d..%4d us ", lo, lo + SO101_HIST_BIN_US);
		bar(t.hist[i], peak);
		printf(" %u\n", (unsigned)t.hist[i]);
	}
	printf("p50 %+.1f us  p99 %+.1f us  max %+.1f us\n", t.err_p50_us,
	       t.err_p99_us, t.err_max_us);
	printf("bus round trip p50 %u us  p99 %u us  crc_err %u\n",
	       (unsigned)t.rtt_p50_us, (unsigned)t.rtt_p99_us,
	       (unsigned)t.crc_err);
	printf("(our driver's own loop on this board; not a QNX benchmark)\n");
	return 0;
}
