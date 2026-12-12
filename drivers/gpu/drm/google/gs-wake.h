/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __GS_WAKE_H__
#define __GS_WAKE_H__

#include <linux/array_size.h>
#include <linux/compiler.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/types.h>
#include <video/mipi_display.h>

/* One entry per sleep attempt, even if prepare or enable subsequently fails. */
enum gs_wake_event {
	GS_WAKE_SLEEP,
	GS_WAKE_ASLEEP,
	GS_WAKE_PREPARE,
	GS_WAKE_PREPARED,
	GS_WAKE_BLACK,
	GS_WAKE_ARM,
	GS_WAKE_START,
	GS_WAKE_LATCH,
	GS_WAKE_DONE,
	GS_WAKE_WAIT,
	GS_WAKE_ENABLE,
	GS_WAKE_ENABLED,
	GS_WAKE_RATE,
	GS_WAKE_PLANE,
	GS_WAKE_TIMEOUT,
	GS_WAKE_TX,
	GS_WAKE_TE_WAIT,
	GS_WAKE_TE_EDGE,
};

struct gs_wake_sample {
	u64 ns;
	u32 duration_us;
	s32 value;
	u8 event;
	u8 len;
	u8 bytes[6];
};

/* Only control writes. Do not retain framebuffer, PPS or read payloads. */
static inline bool gs_wake_packet(struct gs_wake_sample *s, u8 type,
				  const u8 *bytes, size_t len)
{
	switch (type) {
	case MIPI_DSI_DCS_SHORT_WRITE:
	case MIPI_DSI_DCS_SHORT_WRITE_PARAM:
	case MIPI_DSI_DCS_LONG_WRITE:
		if (!len || !bytes || bytes[0] == MIPI_DCS_WRITE_MEMORY_START ||
		    bytes[0] == MIPI_DCS_WRITE_MEMORY_CONTINUE)
			return false;
		s->len = min(len, sizeof(s->bytes));
		memcpy(s->bytes, bytes, s->len);
		return true;
	case MIPI_DSI_PICTURE_PARAMETER_SET:
		s->len = 0;
		return true;
	default:
		return false;
	}
}

struct gs_wake_cycle {
	unsigned int count;
	unsigned int dropped;
	struct gs_wake_sample samples[128];
};

struct gs_wake_history {
	u64 number;
	bool recording;
	struct gs_wake_cycle cycles[8];
};

static inline struct gs_wake_cycle *gs_wake_cycle(struct gs_wake_history *h, u64 n)
{
	return &h->cycles[(n - 1) % ARRAY_SIZE(h->cycles)];
}

/* The caller serialises writers and snapshots. Never overwrite the start of
 * a long transition with its tail. A truncated cycle is explicitly marked.
 */
static inline void gs_wake_append(struct gs_wake_history *h, const struct gs_wake_sample *s)
{
	struct gs_wake_cycle *cycle;

	if (s->event == GS_WAKE_SLEEP)
		h->number++;
	if (!h->number || (s->event == GS_WAKE_TX && !h->recording))
		return;

	cycle = gs_wake_cycle(h, h->number);
	if (s->event == GS_WAKE_SLEEP) {
		cycle->count = 0;
		cycle->dropped = 0;
		WRITE_ONCE(h->recording, true);
	}

	if (s->event == GS_WAKE_ENABLED ||
	    (s->value < 0 && (s->event == GS_WAKE_ASLEEP || s->event == GS_WAKE_PREPARED)))
		WRITE_ONCE(h->recording, false);

	if (cycle->count == ARRAY_SIZE(cycle->samples)) {
		cycle->dropped++;
		return;
	}
	cycle->samples[cycle->count++] = *s;
}

#endif /* __GS_WAKE_H__ */
