/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/ps2/ps2.c -- see ps2.h. From drivers/udi_i8042/i8042.c, of
 * the same authors, which names the specifications. Not specific to a
 * controller.
 */
#define UDI_VERSION		0x101
#define UDI_X_INPUT_VERSION	0x091
#include <udi.h>
#include <udi_x_input.h>
#include "ps2.h"

#define PAGE_GD		0x01
#define PAGE_KEY	0x07
#define PAGE_BUTTON	0x09
#define PAGE_CONSUMER	0x0C
#define GD_X		0x30
#define GD_Y		0x31
#define GD_WHEEL	0x38
#define KEY_PAUSE	0x48

#define PACKET_MS	60		/* a packet must complete within */
#define MOTION_MAX	0x00FFFFFFL

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- scan code set 2 to HID usages --------------------------------------- */

typedef struct {
	udi_ubit8_t	code;
	udi_ubit8_t	usage;
} sc_map_t;

/* single-byte codes: keyboard page */
static const sc_map_t sc2[] = {
	{ 0x01, 0x42 }, { 0x03, 0x3E }, { 0x04, 0x3C }, { 0x05, 0x3A },
	{ 0x06, 0x3B }, { 0x07, 0x45 }, { 0x09, 0x43 }, { 0x0A, 0x41 },
	{ 0x0B, 0x3F }, { 0x0C, 0x3D }, { 0x0D, 0x2B }, { 0x0E, 0x35 },
	{ 0x11, 0xE2 }, { 0x12, 0xE1 }, { 0x13, 0x88 }, { 0x14, 0xE0 },
	{ 0x15, 0x14 }, { 0x16, 0x1E }, { 0x1A, 0x1D }, { 0x1B, 0x16 },
	{ 0x1C, 0x04 }, { 0x1D, 0x1A }, { 0x1E, 0x1F }, { 0x21, 0x06 },
	{ 0x22, 0x1B }, { 0x23, 0x07 }, { 0x24, 0x08 }, { 0x25, 0x21 },
	{ 0x26, 0x20 }, { 0x29, 0x2C }, { 0x2A, 0x19 }, { 0x2B, 0x09 },
	{ 0x2C, 0x17 }, { 0x2D, 0x15 }, { 0x2E, 0x22 }, { 0x31, 0x11 },
	{ 0x32, 0x05 }, { 0x33, 0x0B }, { 0x34, 0x0A }, { 0x35, 0x1C },
	{ 0x36, 0x23 }, { 0x3A, 0x10 }, { 0x3B, 0x0D }, { 0x3C, 0x18 },
	{ 0x3D, 0x24 }, { 0x3E, 0x25 }, { 0x41, 0x36 }, { 0x42, 0x0E },
	{ 0x43, 0x0C }, { 0x44, 0x12 }, { 0x45, 0x27 }, { 0x46, 0x26 },
	{ 0x49, 0x37 }, { 0x4A, 0x38 }, { 0x4B, 0x0F }, { 0x4C, 0x33 },
	{ 0x4D, 0x13 }, { 0x4E, 0x2D }, { 0x51, 0x87 }, { 0x52, 0x34 },
	{ 0x54, 0x2F }, { 0x55, 0x2E }, { 0x58, 0x39 }, { 0x59, 0xE5 },
	{ 0x5A, 0x28 }, { 0x5B, 0x30 }, { 0x5D, 0x31 }, { 0x61, 0x64 },
	{ 0x64, 0x8A }, { 0x66, 0x2A }, { 0x67, 0x8B }, { 0x69, 0x59 },
	{ 0x6A, 0x89 }, { 0x6B, 0x5C }, { 0x6C, 0x5F }, { 0x70, 0x62 },
	{ 0x71, 0x63 }, { 0x72, 0x5A }, { 0x73, 0x5D }, { 0x74, 0x5E },
	{ 0x75, 0x60 }, { 0x76, 0x29 }, { 0x77, 0x53 }, { 0x78, 0x44 },
	{ 0x79, 0x57 }, { 0x7A, 0x5B }, { 0x7B, 0x56 }, { 0x7C, 0x55 },
	{ 0x7D, 0x61 }, { 0x7E, 0x47 }, { 0x83, 0x40 },
	{ 0x84, 0x46 }		/* Alt + Print Screen (SysRq) */
};

typedef struct {
	udi_ubit8_t	code;		/* after E0 */
	udi_ubit8_t	page;
	udi_ubit16_t	usage;
} sc_e0_t;

/* E0-prefixed codes (E0 12 and E0 59 are Print Screen's fake shifts) */
static const sc_e0_t sc2_e0[] = {
	{ 0x11, PAGE_KEY, 0xE6 }, { 0x14, PAGE_KEY, 0xE4 },
	{ 0x1F, PAGE_KEY, 0xE3 }, { 0x27, PAGE_KEY, 0xE7 },
	{ 0x2F, PAGE_KEY, 0x65 }, { 0x4A, PAGE_KEY, 0x54 },
	{ 0x5A, PAGE_KEY, 0x58 }, { 0x69, PAGE_KEY, 0x4D },
	{ 0x6B, PAGE_KEY, 0x50 }, { 0x6C, PAGE_KEY, 0x4A },
	{ 0x70, PAGE_KEY, 0x49 }, { 0x71, PAGE_KEY, 0x4C },
	{ 0x72, PAGE_KEY, 0x51 }, { 0x74, PAGE_KEY, 0x4F },
	{ 0x75, PAGE_KEY, 0x52 }, { 0x7A, PAGE_KEY, 0x4E },
	{ 0x7D, PAGE_KEY, 0x4B }, { 0x7C, PAGE_KEY, 0x46 },
	{ 0x7E, PAGE_KEY, KEY_PAUSE },	/* Ctrl + Pause (Break) */
	{ 0x37, PAGE_GD, 0x81 }, { 0x3F, PAGE_GD, 0x82 },
	{ 0x5E, PAGE_GD, 0x83 },
	{ 0x4D, PAGE_CONSUMER, 0xB5 }, { 0x15, PAGE_CONSUMER, 0xB6 },
	{ 0x3B, PAGE_CONSUMER, 0xB7 }, { 0x34, PAGE_CONSUMER, 0xCD },
	{ 0x23, PAGE_CONSUMER, 0xE2 }, { 0x32, PAGE_CONSUMER, 0xE9 },
	{ 0x21, PAGE_CONSUMER, 0xEA }, { 0x50, PAGE_CONSUMER, 0x183 },
	{ 0x48, PAGE_CONSUMER, 0x18A }, { 0x2B, PAGE_CONSUMER, 0x192 },
	{ 0x40, PAGE_CONSUMER, 0x194 }, { 0x10, PAGE_CONSUMER, 0x221 },
	{ 0x3A, PAGE_CONSUMER, 0x223 }, { 0x38, PAGE_CONSUMER, 0x224 },
	{ 0x30, PAGE_CONSUMER, 0x225 }, { 0x28, PAGE_CONSUMER, 0x226 },
	{ 0x20, PAGE_CONSUMER, 0x227 }, { 0x18, PAGE_CONSUMER, 0x22A }
};

#define N_KEYS		(PS2_KEY_BYTES * 8)

/* The keys beyond the keyboard page must fit into the maps. */
typedef char ps2_maps_are_large_enough[256 + NELEM(sc2_e0) <= N_KEYS ? 1 : -1];

/* ---- events ---------------------------------------------------------------- */

static void
event(udi_x_input_event_t *ev, int *n, unsigned page, unsigned usage,
      unsigned flags, udi_sbit32_t value)
{
	udi_x_input_event_t *e = &ev[(*n)++];

	e->page = (udi_ubit16_t)page;
	e->usage = (udi_ubit16_t)usage;
	e->flags = (udi_ubit8_t)flags;
	e->slot = 0;
	e->reserved[0] = e->reserved[1] = 0;
	e->value = value;
}

/* ---- keyboard ---------------------------------------------------------------- */

static void
key_set(udi_ubit8_t *map, int k, int down)
{
	if (down)
		map[k >> 3] |= (udi_ubit8_t)(1 << (k & 7));
	else
		map[k >> 3] &= (udi_ubit8_t)~(1 << (k & 7));
}

static int
key_get(const udi_ubit8_t *map, int k)
{
	return (map[k >> 3] >> (k & 7)) & 1;
}

static int
find_key(udi_boolean_t e0, udi_ubit8_t code)
{
	unsigned i;

	if (!e0) {
		for (i = 0; i < NELEM(sc2); i++)
			if (sc2[i].code == code)
				return sc2[i].usage;
		return -1;
	}
	for (i = 0; i < NELEM(sc2_e0); i++)
		if (sc2_e0[i].code == code)
			return sc2_e0[i].page == PAGE_KEY ?
				(int)sc2_e0[i].usage : (int)(256 + i);
	return -1;	/* also Print Screen's fake shifts, E0 12 and E0 59 */
}

void
ps2_kbd_reset(ps2_kbd_t *k)
{
	udi_memset(k->cur, 0, sizeof k->cur);
	k->e0 = k->f0 = FALSE;
	k->e1_left = 0;
}

void
ps2_kbd_new_client(ps2_kbd_t *k)
{
	udi_memset(k->seen, 0, sizeof k->seen);
}

void
ps2_kbd_pulse_end(ps2_kbd_t *k)
{
	key_set(k->cur, KEY_PAUSE, 0);
}

ps2_result_t
ps2_kbd_byte(ps2_kbd_t *k, udi_ubit8_t b)
{
	int key, down;

	if (k->e1_left > 0) {
		/* Pause: E1 14 77 E1 F0 14 F0 77 at the press, no release */
		if (--k->e1_left > 0)
			return PS2_NOTHING;
		key_set(k->cur, KEY_PAUSE, 1);
		return PS2_PULSE;
	}
	switch (b) {
	case 0xE0:
		k->e0 = TRUE;
		return PS2_NOTHING;
	case 0xF0:
		k->f0 = TRUE;
		return PS2_NOTHING;
	case 0xE1:
		k->e0 = k->f0 = FALSE;
		k->e1_left = 7;
		return PS2_NOTHING;
	case PS2_BAT_OK:
	case PS2_BAT_FAIL:
		if (k->e0 || k->f0)
			break;
		ps2_kbd_reset(k);
		return b == PS2_BAT_OK ? PS2_RESTARTED : PS2_BROKEN;
	default:
		break;
	}
	/* 00 and FF, a key detection error or overrun, are not in the tables */
	key = find_key(k->e0, b);
	down = !k->f0;
	k->e0 = k->f0 = FALSE;
	if (key < 0 || key_get(k->cur, key) == down)
		return PS2_NOTHING;	/* unknown, or typematic repeat */
	key_set(k->cur, key, down);
	return PS2_CHANGED;
}

udi_boolean_t
ps2_kbd_pending(const ps2_kbd_t *k)
{
	return udi_memcmp(k->cur, k->seen, sizeof k->cur) != 0;
}

int
ps2_kbd_events(ps2_kbd_t *k, udi_x_input_event_t *ev)
{
	int n = 0, key, down;

	for (down = 0; down < 2; down++)
		for (key = 0; key < N_KEYS && n < UDI_X_INPUT_MAX_EVENTS;
		     key++) {
			if (key_get(k->cur, key) != down ||
			    key_get(k->seen, key) == down)
				continue;
			if (key < 256)
				event(ev, &n, PAGE_KEY, (unsigned)key, 0, down);
			else
				event(ev, &n, sc2_e0[key - 256].page,
				      sc2_e0[key - 256].usage, 0, down);
			key_set(k->seen, key, down);
		}
	return n;
}

udi_ubit8_t
ps2_kbd_leds(udi_ubit8_t leds)
{
	return (udi_ubit8_t)(((leds & UDI_X_INPUT_LED_SCROLL_LOCK) ? 1 : 0) |
			     ((leds & UDI_X_INPUT_LED_NUM_LOCK) ? 2 : 0) |
			     ((leds & UDI_X_INPUT_LED_CAPS_LOCK) ? 4 : 0));
}

/* ---- mouse ----------------------------------------------------------------------- */

void
ps2_mouse_reset(ps2_mouse_t *m)
{
	m->n = 0;
	m->cur_btn = 0;
	m->x = m->y = m->wheel = 0;
}

void
ps2_mouse_new_client(ps2_mouse_t *m)
{
	m->seen_btn = 0;
	m->x = m->y = m->wheel = 0;
}

static void
add_motion(udi_sbit32_t *sum, int d)
{
	*sum += d;
	if (*sum > MOTION_MAX)
		*sum = MOTION_MAX;
	if (*sum < -MOTION_MAX)
		*sum = -MOTION_MAX;
}

ps2_result_t
ps2_mouse_byte(ps2_mouse_t *m, udi_ubit8_t b)
{
	udi_time_t age;

	if (m->n > 0) {
		age = udi_time_since(m->start);
		if (age.seconds > 0 || age.nanoseconds > PACKET_MS * 1000000UL)
			m->n = 0;	/* the rest of that packet was lost */
	}
	/* AA 00 where a packet starts: the mouse was plugged in again */
	if (m->n == 1 && m->pkt[0] == PS2_BAT_OK && b == 0x00) {
		ps2_mouse_reset(m);
		return PS2_RESTARTED;
	}
	if (m->n == 0) {
		if (!(b & 0x08))
			return PS2_NOTHING;	/* not a first byte */
		m->start = udi_time_current();
	}
	m->pkt[m->n++] = b;
	if (m->n < (m->id == PS2_ID_WHEEL ? 4 : 3))
		return PS2_NOTHING;
	m->n = 0;
	b = m->pkt[0];
	m->cur_btn = (udi_ubit8_t)(b & 0x07);
	/* 9-bit two's complement. PS/2 counts Y upwards, HID downwards. */
	add_motion(&m->x, (int)m->pkt[1] - ((b & 0x10) ? 256 : 0));
	add_motion(&m->y, ((b & 0x20) ? 256 : 0) - (int)m->pkt[2]);
	/* The wheel is positive towards the user, in HID away from him. */
	if (m->id == PS2_ID_WHEEL)
		add_motion(&m->wheel, ((m->pkt[3] & 0x80) ? 256 : 0) -
			   (int)m->pkt[3]);
	return PS2_CHANGED;
}

udi_boolean_t
ps2_mouse_pending(const ps2_mouse_t *m)
{
	return m->cur_btn != m->seen_btn || m->x != 0 || m->y != 0 ||
		m->wheel != 0;
}

int
ps2_mouse_events(ps2_mouse_t *m, udi_x_input_event_t *ev)
{
	int n = 0, i, down;
	udi_ubit8_t changed = (udi_ubit8_t)(m->cur_btn ^ m->seen_btn);

	/* left, right, middle: the same order as the HID buttons 1 to 3 */
	for (down = 0; down < 2; down++)
		for (i = 0; i < 3; i++)
			if (((changed >> i) & 1) &&
			    ((m->cur_btn >> i) & 1) == down)
				event(ev, &n, PAGE_BUTTON, (unsigned)i + 1, 0,
				      down);
	m->seen_btn = m->cur_btn;
	if (m->x != 0)
		event(ev, &n, PAGE_GD, GD_X, UDI_X_INPUT_REL, m->x);
	if (m->y != 0)
		event(ev, &n, PAGE_GD, GD_Y, UDI_X_INPUT_REL, m->y);
	if (m->wheel != 0)
		event(ev, &n, PAGE_GD, GD_WHEEL, UDI_X_INPUT_REL, m->wheel);
	m->x = m->y = m->wheel = 0;
	return n;
}
