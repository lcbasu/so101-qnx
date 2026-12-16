/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "so101_text.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TOKEN_MAX 16
#define LOAD_PER_PERCENT 10
#define DECIMAL_BASE 10

static bool is_blank(char c)
{
	return c == ' ' || c == '\t';
}

/* Trim blanks on both sides and at most one trailing newline. */
static void trim(const char **s, size_t *n)
{
	while (*n > 0 && is_blank(**s)) {
		(*s)++;
		(*n)--;
	}
	if (*n > 0 && (*s)[*n - 1] == '\n')
		(*n)--;
	while (*n > 0 && is_blank((*s)[*n - 1]))
		(*n)--;
}

bool so101_parse_i32(const char *buf, size_t n, int32_t *out)
{
	int64_t v = 0;
	bool neg = false;
	size_t i = 0;

	if (!buf || !out)
		return false;
	trim(&buf, &n);
	if (n > 0 && (buf[0] == '-' || buf[0] == '+')) {
		neg = buf[0] == '-';
		i = 1;
	}
	if (i == n)
		return false;
	for (; i < n; i++) {
		if (!isdigit((unsigned char)buf[i]))
			return false;
		v = v * DECIMAL_BASE + (buf[i] - '0');
		if (v > (int64_t)INT32_MAX + 1)
			return false;
	}
	if (neg)
		v = -v;
	if (v > INT32_MAX || v < INT32_MIN)
		return false;
	*out = (int32_t)v;
	return true;
}

static bool equals(const char *s, size_t n, const char *word)
{
	return strlen(word) == n && memcmp(s, word, n) == 0;
}

bool so101_parse_torque(const char *buf, size_t n, bool *on)
{
	if (!buf || !on)
		return false;
	trim(&buf, &n);
	if (equals(buf, n, "on") || equals(buf, n, "1")) {
		*on = true;
		return true;
	}
	if (equals(buf, n, "off") || equals(buf, n, "0")) {
		*on = false;
		return true;
	}
	return false;
}

/* Next blank-separated token in [*s, end); false at the end. */
static bool next_token(const char **s, const char *end, const char **tok,
		       size_t *len)
{
	while (*s < end && (is_blank(**s) || **s == '\n'))
		(*s)++;
	if (*s >= end)
		return false;
	*tok = *s;
	while (*s < end && !is_blank(**s) && **s != '\n')
		(*s)++;
	*len = (size_t)(*s - *tok);
	return true;
}

struct lim_key {
	const char *name;
	unsigned bit;
};

static const struct lim_key lim_keys[] = {
	{ "min", SO101_LIM_MIN },     { "max", SO101_LIM_MAX },
	{ "speed", SO101_LIM_SPEED }, { "accel", SO101_LIM_ACCEL },
	{ "rest", SO101_LIM_REST },   { "hold", SO101_LIM_HOLD },
};

const char *so101_parse_limits(const char *buf, size_t n,
			       struct so101_limits *lim, unsigned *seen)
{
	const char *s = buf, *end = buf + n, *tok, *val;
	size_t tlen, vlen;

	*seen = 0;
	while (next_token(&s, end, &tok, &tlen)) {
		unsigned bit = 0;
		int32_t num;

		for (size_t k = 0; k < sizeof lim_keys / sizeof lim_keys[0]; k++)
			if (equals(tok, tlen, lim_keys[k].name))
				bit = lim_keys[k].bit;
		if (!bit)
			return "unknown key: use min, max, speed, accel, rest, hold";
		if (*seen & bit)
			return "a key appears twice";
		if (!next_token(&s, end, &val, &vlen))
			return "a key has no value";
		*seen |= bit;
		if (bit == SO101_LIM_HOLD) {
			if (!so101_parse_torque(val, vlen, &lim->rest_torque))
				return "hold must be on or off";
			continue;
		}
		/* speed may be written "1800/s", as cat prints it. */
		if (bit == SO101_LIM_SPEED && vlen > 2 &&
		    memcmp(val + vlen - 2, "/s", 2) == 0)
			vlen -= 2;
		if (!so101_parse_i32(val, vlen, &num))
			return "a value is not a whole number";
		switch (bit) {
		case SO101_LIM_MIN:
			lim->min = num;
			break;
		case SO101_LIM_MAX:
			lim->max = num;
			break;
		case SO101_LIM_SPEED:
			lim->speed = num;
			break;
		case SO101_LIM_ACCEL:
			lim->accel = num;
			break;
		default:
			lim->rest = num;
			break;
		}
	}
	return NULL;
}

/* snprintf wrapper with the module's return convention. */
static int put(char *buf, size_t cap, const char *fmt, ...)
	__attribute__((format(printf, 3, 4)));

static int put(char *buf, size_t cap, const char *fmt, ...)
{
	va_list ap;
	int n;

	if (!buf || cap == 0)
		return -1;
	va_start(ap, fmt);
	n = vsnprintf(buf, cap, fmt, ap);
	va_end(ap);
	if (n < 0 || (size_t)n >= cap) {
		buf[0] = '\0';
		return -1;
	}
	return n;
}

int so101_fmt_i32(char *buf, size_t cap, int32_t v)
{
	return put(buf, cap, "%" PRId32 "\n", v);
}

int so101_fmt_limits(char *buf, size_t cap, const struct so101_limits *lim)
{
	return put(buf, cap,
		   "min %" PRId32 " max %" PRId32 " speed %" PRId32
		   "/s accel %" PRId32 "\n",
		   lim->min, lim->max, lim->speed, lim->accel);
}

int so101_fmt_torque(char *buf, size_t cap, bool on)
{
	return put(buf, cap, "%s\n", on ? "on" : "off");
}

int32_t so101_load_percent(int32_t load)
{
	int32_t mag = load < 0 ? -load : load;
	return (mag + LOAD_PER_PERCENT / 2) / LOAD_PER_PERCENT;
}

int so101_fmt_status(char *buf, size_t cap, const struct so101_status_view *v)
{
	char fault[SO101_NJOINT * 4 + 1] = "none";
	size_t used = 0;

	for (int j = 0; j < SO101_NJOINT; j++) {
		int n;
		if (!(v->fault_mask & (1u << j)))
			continue;
		n = snprintf(fault + used, sizeof fault - used, "%s%u",
			     used ? "," : "", (unsigned)v->ids[j]);
		if (n < 0 || (size_t)n >= sizeof fault - used)
			return -1;
		used += (size_t)n;
	}
	return put(buf, cap,
		   "joints %u/%u cycle %" PRIu32 "us missed %" PRIu32
		   " crc_err %" PRIu32 " timeouts %" PRIu32 " clients %" PRIu32
		   " seq %" PRIu64 " mode %s pid %" PRIu32 " up_ms %" PRIu64
		   " fault %s\n",
		   v->joints_ok, v->joints, v->period_us, v->missed, v->crc_err,
		   v->timeouts, v->clients, v->seq, so101_mode_name(v->mode),
		   v->pid, v->up_ms, fault);
}

int so101_fmt_timing(char *buf, size_t cap, const struct so101_timing *t)
{
	int n = put(buf, cap,
		    "window_cycles %" PRIu32 "\ntarget_us %" PRIu32
		    "\nmissed %" PRIu32 "\nerr_p50_us %.1f\nerr_p99_us %.1f"
		    "\nerr_max_us %.1f\nrtt_p50_us %" PRIu32
		    "\nrtt_p99_us %" PRIu32 "\ncrc_err %" PRIu32
		    "\nhist_lo_us %d\nhist_bin_us %d\nhist",
		    t->window_cycles, t->target_us, t->missed, t->err_p50_us,
		    t->err_p99_us, t->err_max_us, t->rtt_p50_us, t->rtt_p99_us,
		    t->crc_err, SO101_HIST_LO_US, SO101_HIST_BIN_US);
	size_t used;

	if (n < 0)
		return -1;
	used = (size_t)n;
	for (int i = 0; i < SO101_HIST_BINS; i++) {
		int m = put(buf + used, cap - used, " %" PRIu32, t->hist[i]);
		if (m < 0) {
			buf[0] = '\0';
			return -1;
		}
		used += (size_t)m;
	}
	n = put(buf + used, cap - used, "\n");
	if (n < 0) {
		buf[0] = '\0';
		return -1;
	}
	return (int)(used + (size_t)n);
}

/* A timing key and where its value lives in struct so101_timing. */
struct timing_key {
	const char *key;
	size_t offset;
};

static const struct timing_key timing_u32_keys[] = {
	{ "window_cycles", offsetof(struct so101_timing, window_cycles) },
	{ "target_us", offsetof(struct so101_timing, target_us) },
	{ "missed", offsetof(struct so101_timing, missed) },
	{ "crc_err", offsetof(struct so101_timing, crc_err) },
	{ "rtt_p50_us", offsetof(struct so101_timing, rtt_p50_us) },
	{ "rtt_p99_us", offsetof(struct so101_timing, rtt_p99_us) },
};

static const struct timing_key timing_f64_keys[] = {
	{ "err_p50_us", offsetof(struct so101_timing, err_p50_us) },
	{ "err_p99_us", offsetof(struct so101_timing, err_p99_us) },
	{ "err_max_us", offsetof(struct so101_timing, err_max_us) },
};

/* Strict decimal like "17.8" or "-0.4": no exponent, no junk. */
static bool parse_decimal(const char *s, size_t n, double *out)
{
	char tmp[32];
	char *end;
	bool dot = false, digit = false;

	if (n == 0 || n >= sizeof tmp)
		return false;
	for (size_t i = 0; i < n; i++) {
		char c = s[i];
		if (isdigit((unsigned char)c))
			digit = true;
		else if (c == '.' && !dot)
			dot = true;
		else if (!((c == '-' || c == '+') && i == 0))
			return false;
	}
	if (!digit)
		return false;
	memcpy(tmp, s, n);
	tmp[n] = '\0';
	*out = strtod(tmp, &end);
	return *end == '\0';
}

static const char *parse_hist(const char *s, const char *end,
			      struct so101_timing *t)
{
	const char *tok;
	size_t len;
	int bins = 0;
	int32_t v;

	while (next_token(&s, end, &tok, &len)) {
		if (bins == SO101_HIST_BINS)
			return "hist has more than 20 bins";
		if (!so101_parse_i32(tok, len, &v) || v < 0)
			return "hist bin is not a count";
		t->hist[bins++] = (uint32_t)v;
	}
	return bins == SO101_HIST_BINS ? NULL : "hist has fewer than 20 bins";
}

static const char *parse_timing_line(const char *s, const char *end,
				     struct so101_timing *t)
{
	const char *key, *val;
	size_t klen, vlen;
	int32_t iv;
	double dv;

	if (!next_token(&s, end, &key, &klen))
		return NULL; /* blank line */
	if (equals(key, klen, "hist"))
		return parse_hist(s, end, t);
	if (!next_token(&s, end, &val, &vlen))
		return "a timing key has no value";
	for (size_t k = 0; k < sizeof timing_u32_keys / sizeof timing_u32_keys[0];
	     k++) {
		if (!equals(key, klen, timing_u32_keys[k].key))
			continue;
		if (!so101_parse_i32(val, vlen, &iv) || iv < 0)
			return "a timing count is not a whole number";
		uint32_t u = (uint32_t)iv;
		memcpy((char *)t + timing_u32_keys[k].offset, &u, sizeof u);
		return NULL;
	}
	for (size_t k = 0; k < sizeof timing_f64_keys / sizeof timing_f64_keys[0];
	     k++) {
		if (!equals(key, klen, timing_f64_keys[k].key))
			continue;
		if (!parse_decimal(val, vlen, &dv))
			return "a timing value is not a decimal number";
		memcpy((char *)t + timing_f64_keys[k].offset, &dv, sizeof dv);
		return NULL;
	}
	return NULL; /* unknown key, or the fixed hist_lo_us/hist_bin_us */
}

const char *so101_parse_timing(const char *buf, size_t n,
			       struct so101_timing *t)
{
	const char *s = buf, *end = buf + n;

	memset(t, 0, sizeof *t);
	while (s < end) {
		const char *eol = memchr(s, '\n', (size_t)(end - s));
		const char *line_end = eol ? eol : end;
		const char *why = parse_timing_line(s, line_end, t);
		if (why)
			return why;
		s = eol ? eol + 1 : end;
	}
	return NULL;
}

int so101_fmt_client(char *buf, size_t cap, uint32_t pid, const char *rights,
		     const char *name)
{
	char clean[SO101_JOINT_NAME_MAX * 4];
	size_t i;

	/* A process name must not break the one-line-per-client format. */
	for (i = 0; name && name[i] && i + 1 < sizeof clean; i++)
		clean[i] = (isspace((unsigned char)name[i]) ||
			    !isprint((unsigned char)name[i]))
				   ? '_'
				   : name[i];
	clean[i] = '\0';
	return put(buf, cap, "%" PRIu32 " %s %s\n", pid, rights,
		   i ? clean : "?");
}
