/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * The driver's recent events, served as /dev/so101/events so the console can
 * show them without parsing slog2. A fixed ring: the oldest event is dropped
 * when a new one arrives. One line per event, oldest first:
 *
 *   <seq> <epoch_ms> <kind> <text>
 */
#ifndef SO101_EVENTS_H
#define SO101_EVENTS_H

#include <stddef.h>
#include <stdint.h>

#define SO101_EVENTS_MAX 64u
#define SO101_EVENT_TEXT 120u

enum so101_event_kind {
	SO101_EV_START,
	SO101_EV_EXIT,
	SO101_EV_CLIENT,
	SO101_EV_LIMIT,
	SO101_EV_BUS,
	SO101_EV_REST,
	SO101_EV_STATE,
};

const char *so101_event_kind_name(enum so101_event_kind kind);

struct so101_event {
	uint64_t seq;
	uint64_t epoch_ms;
	enum so101_event_kind kind;
	char text[SO101_EVENT_TEXT];
};

struct so101_events {
	struct so101_event ev[SO101_EVENTS_MAX];
	uint64_t next_seq;
	unsigned head;  /* index of the oldest event */
	unsigned count;
};

void so101_events_init(struct so101_events *e, uint64_t first_seq);
/* Record an event; text is truncated to fit and newlines become spaces. */
void so101_events_add(struct so101_events *e, uint64_t epoch_ms,
		      enum so101_event_kind kind, const char *text);
/* Format as many of the newest events as fit, oldest first. Returns the
 * length written (always fits, possibly 0). */
size_t so101_events_format(const struct so101_events *e, char *buf,
			   size_t cap);

#endif /* SO101_EVENTS_H */
