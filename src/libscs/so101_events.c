/* SPDX-License-Identifier: MIT OR Apache-2.0 */
#include "so101_events.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define EVENT_LINE_MAX (SO101_EVENT_TEXT + 64u)

const char *so101_event_kind_name(enum so101_event_kind kind)
{
	switch (kind) {
	case SO101_EV_START:
		return "start";
	case SO101_EV_EXIT:
		return "exit";
	case SO101_EV_CLIENT:
		return "client";
	case SO101_EV_LIMIT:
		return "limit";
	case SO101_EV_BUS:
		return "bus";
	case SO101_EV_REST:
		return "rest";
	case SO101_EV_STATE:
		return "state";
	}
	return "state";
}

void so101_events_init(struct so101_events *e, uint64_t first_seq)
{
	memset(e, 0, sizeof *e);
	e->next_seq = first_seq;
}

void so101_events_add(struct so101_events *e, uint64_t epoch_ms,
		      enum so101_event_kind kind, const char *text)
{
	unsigned slot = (e->head + e->count) % SO101_EVENTS_MAX;
	struct so101_event *ev;
	size_t i;

	if (e->count == SO101_EVENTS_MAX) {
		slot = e->head;
		e->head = (e->head + 1) % SO101_EVENTS_MAX;
	} else {
		e->count++;
	}
	ev = &e->ev[slot];
	ev->seq = e->next_seq++;
	ev->epoch_ms = epoch_ms;
	ev->kind = kind;
	for (i = 0; text && text[i] && i + 1 < sizeof ev->text; i++)
		ev->text[i] = (text[i] == '\n' || text[i] == '\r') ? ' '
								   : text[i];
	ev->text[i] = '\0';
}

static int format_one(const struct so101_event *ev, char *line, size_t cap)
{
	return snprintf(line, cap, "%" PRIu64 " %" PRIu64 " %s %s\n", ev->seq,
			ev->epoch_ms, so101_event_kind_name(ev->kind),
			ev->text);
}

size_t so101_events_format(const struct so101_events *e, char *buf,
			   size_t cap)
{
	char line[EVENT_LINE_MAX];
	size_t need = 0, used = 0;
	unsigned first = e->count;

	if (!buf || cap == 0)
		return 0;
	/* Walk back from the newest until the next one would not fit. */
	while (first > 0) {
		const struct so101_event *ev =
			&e->ev[(e->head + first - 1) % SO101_EVENTS_MAX];
		int n = format_one(ev, line, sizeof line);
		if (n < 0 || need + (size_t)n + 1 > cap)
			break;
		need += (size_t)n;
		first--;
	}
	for (unsigned i = first; i < e->count; i++) {
		const struct so101_event *ev =
			&e->ev[(e->head + i) % SO101_EVENTS_MAX];
		int n = format_one(ev, buf + used, cap - used);
		if (n < 0 || (size_t)n >= cap - used)
			break;
		used += (size_t)n;
	}
	buf[used] = '\0';
	return used;
}
