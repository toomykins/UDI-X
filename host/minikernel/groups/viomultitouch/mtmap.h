/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The group's udi_x_input client. It logs every batch as it came and can
 * keep the driver's event control blocks. */
#ifndef MTMAP_H
#define MTMAP_H

#define MT_EVENTS	32		/* UDI_X_INPUT_MAX_EVENTS */
#ifndef MT_LOG
#define MT_LOG		64
#endif

struct mt_event {
	unsigned page, usage, flags, slot;
	int value;
};

struct mt_batch {
	unsigned count, flags, seq;
	struct mt_event ev[MT_EVENTS];
};

struct mt_info {			/* the driver's bind answer */
	unsigned kinds, contacts, buttons, leds, props, bus;
	unsigned vendor, product, version, events;
};

/* What the driver said at bind, or 0 before and after. */
const struct mt_info *mt_bound(void);

/* Batches since mt_clear. Those past MT_LOG are only counted. */
unsigned mt_batches(void);
const struct mt_batch *mt_batch(unsigned n);
void mt_clear(void);

/* 1: keep the control blocks of further events. 0: return them all. */
void mt_hold(int on);
unsigned mt_held(void);

/* Send SET_LEDS. mt_leds_status is -1 until it is answered. */
int mt_set_leds(unsigned bits);
int mt_leds_status(void);

/* The client has sent its unbind request. */
int mt_unbinding(void);

#endif
