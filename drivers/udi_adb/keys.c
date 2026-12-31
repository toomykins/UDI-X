/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_adb/keys.c -- what ADB keyboards and mice send, as
 * udi_x_input events.
 *
 * The state, not a queue of events, is kept: what the client has not been told
 * is the difference between two key maps, or summed motion. So a slow client
 * never costs more than intermediate states, and no key sticks.
 */
#include "adb.h"

#define PAGE_GD		0x01		/* generic desktop */
#define PAGE_KEY	0x07
#define PAGE_BUTTON	0x09
#define GD_X		0x30
#define GD_Y		0x31
#define GD_POWER	0x81		/* system power down */

#define KEY_POWER	256
#define N_KEYS		257
#define MOTION_MAX	32767

/* The usage on the keyboard page of each ADB key code, or 0. The codes 7B to
 * 7D for the modifiers on the right come from handler 3 only. */
static const udi_ubit8_t usage[128] = {
	/* A S D F H G Z X   C V (left of Z) B Q W E R */
	0x04, 0x16, 0x07, 0x09, 0x0B, 0x0A, 0x1D, 0x1B,
	0x06, 0x19, 0x64, 0x05, 0x14, 0x1A, 0x08, 0x15,
	/* Y T 1 2 3 4 6 5   = 9 7 - 8 0 ] O */
	0x1C, 0x17, 0x1E, 0x1F, 0x20, 0x21, 0x23, 0x22,
	0x2E, 0x26, 0x24, 0x2D, 0x25, 0x27, 0x30, 0x12,
	/* U [ I P Return L J '   K ; \ , / N M . */
	0x18, 0x2F, 0x0C, 0x13, 0x28, 0x0F, 0x0D, 0x34,
	0x0E, 0x33, 0x31, 0x36, 0x38, 0x11, 0x10, 0x37,
	/* Tab Space ` Delete (Enter) Esc Control Command   Shift Caps Option
	 * Left Right Down Up (Fn) */
	0x2B, 0x2C, 0x35, 0x2A, 0x58, 0x29, 0xE0, 0xE3,
	0xE1, 0x39, 0xE2, 0x50, 0x4F, 0x51, 0x52, 0x00,
	/* 40: the keypad. . * + Clear   volume up, down, mute / Enter - */
	0x00, 0x63, 0x00, 0x55, 0x00, 0x57, 0x00, 0x53,
	0x80, 0x81, 0x7F, 0x54, 0x58, 0x00, 0x56, 0x00,
	/* = 0 1 2 3 4 5 6 7   8 9, and three keys of Japanese keyboards */
	0x00, 0x67, 0x62, 0x59, 0x5A, 0x5B, 0x5C, 0x5D,
	0x5E, 0x5F, 0x00, 0x60, 0x61, 0x89, 0x87, 0x85,
	/* F5 F6 F7 F3 F8 F9 (Eisu) F11   (Kana) F13 - F14 - F10 (Menu) F12 */
	0x3E, 0x3F, 0x40, 0x3C, 0x41, 0x42, 0x91, 0x44,
	0x90, 0x46, 0x00, 0x47, 0x00, 0x43, 0x65, 0x45,
	/* - F15 Help Home PageUp Del F4 End   F2 PageDown F1 and right Shift,
	 * Option, Control */
	0x00, 0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x3D, 0x4D,
	0x3B, 0x4E, 0x3A, 0xE5, 0xE6, 0xE4, 0x00, 0x00
};

static unsigned
key_get(const udi_ubit8_t *map, unsigned key)
{
	return (map[key >> 3] >> (key & 7)) & 1U;
}

static void
key_set(udi_ubit8_t *map, unsigned key, unsigned down)
{
	unsigned bit = 1U << (key & 7);

	map[key >> 3] = (udi_ubit8_t)(down ? map[key >> 3] | bit :
				      map[key >> 3] & ~bit);
}

void
adb_state_reset(adb_state_t *s)
{
	udi_memset(s->cur, 0, sizeof s->cur);
	s->cur_btn = 0;
	s->x = s->y = 0;
}

void
adb_state_new_client(adb_state_t *s)
{
	udi_memset(s->seen, 0, sizeof s->seen);
	s->seen_btn = 0;
	s->x = s->y = 0;
}

void
adb_state_key(adb_state_t *s, udi_ubit8_t b)
{
	unsigned key = usage[b & 0x7F];

	if (key != 0)
		key_set(s->cur, key, !(b & 0x80));
}

void
adb_state_power_key(adb_state_t *s, udi_boolean_t down)
{
	key_set(s->cur, KEY_POWER, down);
}

static void
add_motion(udi_sbit32_t *sum, unsigned b)
{
	/* seven bits, two's complement */
	*sum += (int)(b & 0x3F) - (int)(b & 0x40);
	if (*sum > MOTION_MAX)
		*sum = MOTION_MAX;
	if (*sum < -MOTION_MAX)
		*sum = -MOTION_MAX;
}

/* Y first, as HID counts it. The top bits are the buttons, 0 for pressed. The
 * second button is absent in Apple's mice, and 1 there. */
void
adb_state_motion(adb_state_t *s, const udi_ubit8_t *b)
{
	add_motion(&s->y, b[0]);
	add_motion(&s->x, b[1]);
	s->cur_btn = (udi_ubit8_t)(((b[0] & 0x80) ? 0 : 1) |
				   ((b[1] & 0x80) ? 0 : 2));
}

udi_boolean_t
adb_state_pending(const adb_state_t *s)
{
	return udi_memcmp(s->cur, s->seen, sizeof s->cur) != 0 ||
		s->cur_btn != s->seen_btn || s->x != 0 || s->y != 0;
}

static void
event(udi_x_input_event_t *ev, int *n, unsigned page, unsigned use,
      unsigned flags, udi_sbit32_t value)
{
	udi_x_input_event_t *e = &ev[(*n)++];

	e->page = (udi_ubit16_t)page;
	e->usage = (udi_ubit16_t)use;
	e->flags = (udi_ubit8_t)flags;
	e->slot = 0;
	e->reserved[0] = e->reserved[1] = 0;
	e->value = value;
}

int
adb_state_events(adb_state_t *s, udi_x_input_event_t *ev)
{
	unsigned down, key, i;
	int n = 0;

	if (s->mouse) {
		for (down = 0; down < 2; down++)
			for (i = 0; i < 2; i++)
				if ((((unsigned)s->cur_btn >> i) & 1) == down &&
				    (((unsigned)s->seen_btn >> i) & 1) != down)
					event(ev, &n, PAGE_BUTTON, i + 1, 0,
					      (udi_sbit32_t)down);
		s->seen_btn = s->cur_btn;
		if (s->x != 0)
			event(ev, &n, PAGE_GD, GD_X, UDI_X_INPUT_REL, s->x);
		if (s->y != 0)
			event(ev, &n, PAGE_GD, GD_Y, UDI_X_INPUT_REL, s->y);
		s->x = s->y = 0;
		return n;
	}
	for (down = 0; down < 2; down++)
		for (key = 0; key < N_KEYS && n < UDI_X_INPUT_MAX_EVENTS; key++) {
			if (key_get(s->cur, key) != down ||
			    key_get(s->seen, key) == down)
				continue;
			event(ev, &n, key == KEY_POWER ? PAGE_GD : PAGE_KEY,
			      key == KEY_POWER ? GD_POWER : key, 0,
			      (udi_sbit32_t)down);
			key_set(s->seen, key, down);
		}
	return n;
}
