/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * Logging: every message goes to slog2 (read it with `slog2info -b
 * devs-scsbus`); messages with a kind also go to the events ring behind
 * /dev/so101/events; -v copies everything to stderr. Kernel trace events
 * for tracelogger mark each cycle.
 */
#include "driver.h"

#include "so101_time.h"

#include <stdarg.h>
#include <stdio.h>
#include <sys/slog2.h>
#include <sys/trace.h>

#define LOG_LINE_MAX 256
#define SLOG_PAGES 4
#define SO101_TRACE_BASE _NTO_TRACE_USERFIRST

static slog2_buffer_t slog_buf;
static bool slog_ok;

void drv_log_init(struct so101_drv *d)
{
	slog2_buffer_set_config_t cfg = { 0 };

	cfg.buffer_set_name = DRV_NAME;
	cfg.num_buffers = 1;
	cfg.verbosity_level = SLOG2_INFO;
	cfg.buffer_config[0].buffer_name = DRV_NAME;
	cfg.buffer_config[0].num_pages = SLOG_PAGES;
	slog_ok = slog2_register(&cfg, &slog_buf, 0) == 0;
	if (!slog_ok)
		fprintf(stderr, "%s: slog2 unavailable; logging to stderr\n",
			DRV_NAME);
	pthread_mutex_init(&d->ev_lock, NULL);
	so101_events_init(&d->events, 1);
}

void drv_log(struct so101_drv *d, int kind, const char *fmt, ...)
{
	char line[LOG_LINE_MAX];
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	if (slog_ok)
		(void)slog2c(slog_buf, 0, SLOG2_INFO, line);
	if (!slog_ok || d->opt.verbose)
		fprintf(stderr, "%s: %s\n", DRV_NAME, line);
	if (kind < 0)
		return;
	pthread_mutex_lock(&d->ev_lock);
	so101_events_add(&d->events, so101_wall_ms(),
			 (enum so101_event_kind)kind, line);
	pthread_mutex_unlock(&d->ev_lock);
}

void drv_trace(int event, uint32_t a, uint32_t b)
{
	/* User events for tracelogger: traceprinter shows them as
	 * USREVENT with these two values. Cheap when tracing is off. */
	(void)trace_logi(SO101_TRACE_BASE + event, a, b);
}
