/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See link.h. */
#include <string.h>
#include "qtest.h"
#include "link.h"

#define TXCR	0x04
#define SR	0x08
#define ISR	0x0c
#define IE	0x10
#define SL1RX	0x50
#define SL1TX	0x54
#define SL2RX	0x58
#define SL2TX	0x5c
#define SLFR	0x68
#define INTCLR	0x74
#define MAINCR	0x78
#define DR	0x90

#define EN	0x1u
#define SLOTS	0x18u
#define COMPACT	0x8000u
#define FRAME_NS(n)	((n) * 1000000000ull / 48000)

static uint32_t fifo[LINK_DEPTH], txcr, ie;	/* fifo: words */
static unsigned level;
static bool enabled, underrun;
static uint64_t start, sent_frames;		/* the link runs since then */
static uint64_t slots_free, answer_at;		/* codec access; 0: no answer to come */
static int16_t sound[2 * 20 * 48000];
static unsigned count, mistakes;
static const char *first;

static void mistake(const char *what)
{
	if (!mistakes++)
		first = what;
}

/* Words that fit in the present mode. */
static unsigned size(void) { return txcr & COMPACT ? LINK_DEPTH / 2 : LINK_DEPTH; }

/* Let the frames pass that are due. */
static void run(void)
{
	for (; enabled && qt_now() >= start + FRAME_NS(sent_frames + 1); sent_frames++) {
		int16_t left = 0, right = 0;

		if (!(txcr & EN) || !(txcr & SLOTS))
			continue;
		if (level) {
			left = (int16_t)fifo[0];
			right = (int16_t)(fifo[0] >> 16);
			memmove(fifo, fifo + 1, --level * sizeof *fifo);
		} else
			underrun = true;
		if (count < sizeof sound / 4) {
			sound[2 * count] = left;
			sound[2 * count++ + 1] = right;
		}
	}
}

static uint32_t status(void)
{
	return (level ? 0x80u : 0x02u) | (level <= size() / 2 ? 0x08u : 0) | (level == size() ? 0x20u : 0) |
	       (underrun ? 0x200u : 0) | 1;
}

/* Raw, as in QEMU. */
static uint32_t interrupts(void)
{
	return (level ? 0 : 0x01u) | (level <= size() / 2 ? 0x04u : 0) | (underrun ? 0x20u : 0);
}

bool link_interrupt(void)
{
	run();
	return interrupts() & ie;
}

static void written(uint32_t offset, uint32_t v)
{
	switch (offset) {
	case TXCR:
		if (enabled && level)
			mistake("TXCR written with data in the FIFO");
		if (enabled && (txcr ^ v) & txcr & COMPACT)
			mistake("compact mode changed while enabled");
		txcr = v;
		break;
	case IE:
		ie = v;
		break;
	case INTCLR:
		if (v & 0x20)
			underrun = false;
		break;
	case MAINCR:
		if (!(v & 1))
			level = 0;
		else if (!enabled) {
			start = qt_now();
			sent_frames = 0;
		}
		enabled = v & 1;
		break;
	case DR:
		if (level == size())
			mistake("the FIFO was full");
		else
			fifo[level++] = v;
		break;
	case SL1TX:
	case SL2TX:
		if (qt_now() < slots_free)
			mistake("a slot register written while busy");
		if (offset == SL2TX)
			break;
		slots_free = qt_now() + FRAME_NS(2);
		answer_at = v & 0x80000 ? qt_now() + FRAME_NS(4) : 0;
		break;
	}
}

void link_access(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint32_t v = 0;
	unsigned i;

	for (i = 0; i < width; i++)
		v |= (uint32_t)bytes[i] << 8 * i;
	run();
	if (write) {
		written(offset, v);
		return;
	}
	switch (offset) {
	case SR:
		v = status();
		break;
	case ISR:
		v = interrupts();
		break;
	case IE:
		v = ie;
		break;
	case SLFR:
		v = (qt_now() < slots_free ? 0xau : 0x280u) | (answer_at && qt_now() >= answer_at ? 0x140u : 0);
		break;
	case SL1RX:
		v |= 0xffc;		/* the codec asks for samples in these bits */
		break;
	case SL2RX:
		answer_at = 0;
		break;
	default:
		return;
	}
	for (i = 0; i < width; i++)
		bytes[i] = (uint8_t)(v >> 8 * i);
}

const int16_t *link_sound(unsigned *n)
{
	run();
	*n = count;
	count = 0;
	return sound;
}

unsigned link_mistakes(const char **what)
{
	*what = first ? first : "none";
	return mistakes;
}
