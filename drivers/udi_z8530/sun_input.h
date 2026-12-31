/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_z8530/sun_input.h -- what a Sun serial keyboard (type 4 or 5)
 * and a Sun mouse send, turned into udi_x_input events.
 *
 * The state, not a queue of events, is kept: what the client has not been
 * told is the difference between two key maps, or summed motion. So a slow
 * client costs intermediate states only, and no key sticks.
 *
 * The includer has udi.h and udi_x_input.h included.
 */
#ifndef SUN_INPUT_H
#define SUN_INPUT_H

/* commands of the keyboard */
#define SUN_C_RESET	0x01	/* answer: FF, the type, 7F or a key */
#define SUN_C_NOCLICK	0x0B
#define SUN_C_LEDS	0x0E	/* and a byte */

typedef enum {
	SUN_NOTHING,
	SUN_CHANGED,		/* there may be new events */
	SUN_RESTARTED		/* the keyboard reset itself, or was plugged
				   in: all is released */
} sun_result_t;

typedef struct {
	udi_ubit8_t	cur[32];	/* keys down, by their HID usage */
	udi_ubit8_t	seen[32];	/* as the client knows */
	udi_ubit8_t	want;		/* what the next byte is */
	udi_ubit8_t	type;		/* the keyboard's, 0 if not known */
} sun_kbd_t;

typedef struct {
	udi_ubit8_t	pkt[5];
	udi_ubit8_t	n;		/* bytes in pkt */
	udi_ubit8_t	cur_btn, seen_btn;
	udi_sbit32_t	x, y;		/* motion since the last event */
} sun_mouse_t;

/* All keys up, and no sequence begun. */
void sun_kbd_reset(sun_kbd_t *k);
/* A new client, which assumes that nothing is down. */
void sun_kbd_new_client(sun_kbd_t *k);
sun_result_t sun_kbd_byte(sun_kbd_t *k, udi_ubit8_t b);
/* Is there anything the client does not know? */
udi_boolean_t sun_kbd_pending(const sun_kbd_t *k);
/* Up to UDI_X_INPUT_MAX_EVENTS changes, releases first. */
int sun_kbd_events(sun_kbd_t *k, udi_x_input_event_t *ev);
/* UDI_X_INPUT_LED_* to the argument of SUN_C_LEDS */
udi_ubit8_t sun_kbd_leds(udi_ubit8_t leds);

void sun_mouse_reset(sun_mouse_t *m);
void sun_mouse_new_client(sun_mouse_t *m);
sun_result_t sun_mouse_byte(sun_mouse_t *m, udi_ubit8_t b);
udi_boolean_t sun_mouse_pending(const sun_mouse_t *m);
int sun_mouse_events(sun_mouse_t *m, udi_x_input_event_t *ev);

#endif
