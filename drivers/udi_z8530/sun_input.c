/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See sun_input.h. PROVENANCE.md has the sources of the codes. */
#define UDI_VERSION		0x101
#define UDI_X_INPUT_VERSION	0x091
#include <udi.h>
#include <udi_x_input.h>
#include "sun_input.h"

#define PAGE_DESKTOP	0x01
#define PAGE_KEYBOARD	0x07
#define PAGE_BUTTON	0x09
#define USAGE_X		0x30
#define USAGE_Y		0x31

/* bytes that are no keys */
#define ALL_UP		0x7F
#define IS_LAYOUT	0xFE	/* and the layout's number */
#define IS_RESET	0xFF	/* and the type */

enum { WANT_KEY, WANT_TYPE, WANT_LAYOUT };

/* The HID usage (page 07) of each key code. 0: none, or a key without a
 * usage, which are the blank key 0F and Line Feed 6F. */
static const udi_ubit8_t usages[128] = {
	/* 00 */ 0x00, 0x78, 0x81, 0x79, 0x80, 0x3A, 0x3B, 0x43,
	/* 08 */ 0x3C, 0x44, 0x3D, 0x45, 0x3E, 0xE6, 0x3F, 0x00,
	/* 10 */ 0x40, 0x41, 0x42, 0xE2, 0x52, 0x48, 0x46, 0x47,
	/* 18 */ 0x50, 0x76, 0x7A, 0x51, 0x4F, 0x29, 0x1E, 0x1F,
	/* 20 */ 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
	/* 28 */ 0x2D, 0x2E, 0x35, 0x2A, 0x49, 0x7F, 0x54, 0x55,
	/* 30 */ 0x66, 0x77, 0x63, 0x7C, 0x4A, 0x2B, 0x14, 0x1A,
	/* 38 */ 0x08, 0x15, 0x17, 0x1C, 0x18, 0x0C, 0x12, 0x13,
	/* 40 */ 0x2F, 0x30, 0x4C, 0x65, 0x5F, 0x60, 0x61, 0x56,
	/* 48 */ 0x74, 0x7D, 0x4D, 0x00, 0xE0, 0x04, 0x16, 0x07,
	/* 50 */ 0x09, 0x0A, 0x0B, 0x0D, 0x0E, 0x0F, 0x33, 0x34,
	/* 58 */ 0x31, 0x28, 0x58, 0x5C, 0x5D, 0x5E, 0x62, 0x7E,
	/* 60 */ 0x4B, 0x7B, 0x53, 0xE1, 0x1D, 0x1B, 0x06, 0x19,
	/* 68 */ 0x05, 0x11, 0x10, 0x36, 0x37, 0x38, 0xE5, 0x00,
	/* 70 */ 0x59, 0x5A, 0x5B, 0x00, 0x00, 0x00, 0x75, 0x39,
	/* 78 */ 0xE3, 0x2C, 0xE7, 0x4E, 0x64, 0x57, 0x00, 0x00
};

static void
event(udi_x_input_event_t *ev, unsigned page, unsigned usage, unsigned flags,
      udi_sbit32_t value)
{
	ev->page = (udi_ubit16_t)page;
	ev->usage = (udi_ubit16_t)usage;
	ev->flags = (udi_ubit8_t)flags;
	ev->slot = 0;
	ev->reserved[0] = ev->reserved[1] = 0;
	ev->value = value;
}

/* ---- keyboard ------------------------------------------------------------- */

void
sun_kbd_reset(sun_kbd_t *k)
{
	udi_memset(k->cur, 0, sizeof k->cur);
	k->want = WANT_KEY;
}

void
sun_kbd_new_client(sun_kbd_t *k)
{
	udi_memset(k->seen, 0, sizeof k->seen);
}

sun_result_t
sun_kbd_byte(sun_kbd_t *k, udi_ubit8_t b)
{
	udi_ubit8_t u;

	if (b == IS_RESET) {		/* perhaps more than one */
		k->want = WANT_TYPE;
		return SUN_NOTHING;
	}
	if (k->want == WANT_TYPE) {
		sun_kbd_reset(k);
		k->type = b;
		return SUN_RESTARTED;
	}
	if (k->want == WANT_LAYOUT) {
		k->want = WANT_KEY;
		return SUN_NOTHING;
	}
	if (b == IS_LAYOUT) {
		k->want = WANT_LAYOUT;
		return SUN_NOTHING;
	}
	if (b == ALL_UP) {		/* follows the last release */
		sun_kbd_reset(k);
		return SUN_CHANGED;
	}
	u = usages[b & 0x7F];
	if (u == 0)
		return SUN_NOTHING;
	if (b & 0x80)
		k->cur[u / 8] &= (udi_ubit8_t)~(1U << u % 8);
	else
		k->cur[u / 8] |= (udi_ubit8_t)(1U << u % 8);
	return SUN_CHANGED;
}

udi_boolean_t
sun_kbd_pending(const sun_kbd_t *k)
{
	return udi_memcmp(k->cur, k->seen, sizeof k->cur) != 0;
}

int
sun_kbd_events(sun_kbd_t *k, udi_x_input_event_t *ev)
{
	unsigned u, down;
	int n = 0;

	for (down = 0; down < 2; down++)
		for (u = 0; u < 256 && n < UDI_X_INPUT_MAX_EVENTS; u++) {
			udi_ubit8_t bit = (udi_ubit8_t)(1U << u % 8);

			if (!((k->cur[u / 8] ^ k->seen[u / 8]) & bit) ||
			    !(k->cur[u / 8] & bit) != !down)
				continue;
			k->seen[u / 8] ^= bit;
			event(&ev[n++], PAGE_KEYBOARD, u, 0,
			      (udi_sbit32_t)down);
		}
	return n;
}

udi_ubit8_t
sun_kbd_leds(udi_ubit8_t leds)
{
	return (udi_ubit8_t)((leds & UDI_X_INPUT_LED_NUM_LOCK ? 1 : 0) |
			     (leds & UDI_X_INPUT_LED_COMPOSE ? 2 : 0) |
			     (leds & UDI_X_INPUT_LED_SCROLL_LOCK ? 4 : 0) |
			     (leds & UDI_X_INPUT_LED_CAPS_LOCK ? 8 : 0));
}

/* ---- mouse ---------------------------------------------------------------- */

void
sun_mouse_reset(sun_mouse_t *m)
{
	m->n = 0;
	m->cur_btn = 0;
	m->x = m->y = 0;
}

void
sun_mouse_new_client(sun_mouse_t *m)
{
	m->seen_btn = 0;
	m->x = m->y = 0;
}

static udi_sbit32_t
sign8(udi_ubit8_t b)
{
	return (udi_sbit32_t)b - (b & 0x80 ? 256 : 0);
}

/* 10000LMR with 0 for a button that is down, then x, y, x, y. Up is
 * positive. */
sun_result_t
sun_mouse_byte(sun_mouse_t *m, udi_ubit8_t b)
{
	if (m->n == 0 && (b & 0xF8) != 0x80)
		return SUN_NOTHING;
	m->pkt[m->n++] = b;
	if (m->n < 5)
		return SUN_NOTHING;
	m->n = 0;
	b = m->pkt[0];
	/* bit 0 is usage 1, left. HID has the right one next. */
	m->cur_btn = (udi_ubit8_t)((b & 4 ? 0 : 1) | (b & 1 ? 0 : 2) |
				   (b & 2 ? 0 : 4));
	m->x += sign8(m->pkt[1]) + sign8(m->pkt[3]);
	m->y -= sign8(m->pkt[2]) + sign8(m->pkt[4]);
	return SUN_CHANGED;
}

udi_boolean_t
sun_mouse_pending(const sun_mouse_t *m)
{
	return m->cur_btn != m->seen_btn || m->x != 0 || m->y != 0;
}

int
sun_mouse_events(sun_mouse_t *m, udi_x_input_event_t *ev)
{
	unsigned i, down;
	int n = 0;

	if (m->x != 0)
		event(&ev[n++], PAGE_DESKTOP, USAGE_X, UDI_X_INPUT_REL, m->x);
	if (m->y != 0)
		event(&ev[n++], PAGE_DESKTOP, USAGE_Y, UDI_X_INPUT_REL, m->y);
	m->x = m->y = 0;
	for (down = 0; down < 2; down++)
		for (i = 0; i < 3; i++)
			if (((m->cur_btn ^ m->seen_btn) >> i & 1) &&
			    (m->cur_btn >> i & 1) == down)
				event(&ev[n++], PAGE_BUTTON, i + 1, 0,
				      (udi_sbit32_t)down);
	m->seen_btn = m->cur_btn;
	return n;
}
