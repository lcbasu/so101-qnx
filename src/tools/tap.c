/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "tap.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

static void append(uint8_t *dst, size_t *len, const uint8_t *src, size_t n)
{
	if (n > SCS_MAX_PACKET - *len)
		n = SCS_MAX_PACKET - *len;
	memcpy(dst + *len, src, n);
	*len += n;
}

static int tap_write(void *ctx, const uint8_t *buf, size_t n)
{
	struct tap *t = ctx;
	append(t->tx, &t->txn, buf, n);
	return t->inner.ops->write(t->inner.ctx, buf, n);
}

static int tap_read_exact(void *ctx, uint8_t *buf, size_t n,
			  uint32_t timeout_us)
{
	struct tap *t = ctx;
	int rc = t->inner.ops->read_exact(t->inner.ctx, buf, n, timeout_us);
	if (rc == 0)
		append(t->rx, &t->rxn, buf, n);
	return rc;
}

static void tap_flush(void *ctx)
{
	struct tap *t = ctx;
	t->inner.ops->flush_input(t->inner.ctx);
}

static const struct scs_port_ops tap_ops = {
	.write = tap_write,
	.read_exact = tap_read_exact,
	.flush_input = tap_flush,
};

struct scs_port tap_port(struct tap *t, struct scs_port inner)
{
	struct scs_port port = { .ops = &tap_ops, .ctx = t };
	memset(t, 0, sizeof *t);
	t->inner = inner;
	return port;
}

void tap_reset(struct tap *t)
{
	t->txn = 0;
	t->rxn = 0;
}

void tap_print(FILE *f, const char *label, const uint8_t *b, size_t n)
{
	fputs(label, f);
	for (size_t i = 0; i < n; i++)
		fprintf(f, " %02X", b[i]);
}

int tool_open(struct scs_posix_port *pp, const char *path, uint32_t baud)
{
	int rc = scs_posix_open(pp, path, baud);
	if (rc == SCS_E_ARG) {
		fprintf(stderr, "%s: baud %u is not supported here; try 115200\n",
			path, (unsigned)baud);
		return -1;
	}
	if (rc != SCS_OK) {
		fprintf(stderr, "%s: %s (is devc-serpl011 running? is the HAT "
				"powered?)\n",
			path, strerror(errno));
		return -1;
	}
	return 0;
}

int tool_number(const char *s, long lo, long hi, long *out)
{
	char *end;
	long v;
	errno = 0;
	v = strtol(s, &end, 0);
	if (errno || end == s || *end != '\0' || v < lo || v > hi)
		return -1;
	*out = v;
	return 0;
}
