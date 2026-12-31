/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/ps2/ps2.h -- what a PS/2 keyboard (scan code set 2) and a
 * PS/2 mouse send, turned into udi_x_input events. The tables and the packet
 * rules are those of drivers/udi_i8042, of the same authors. A driver for a
 * PS/2 port feeds it the bytes that are not answers to a command.
 *
 * The state, not a queue of events, is kept: what the client has not been
 * told is the difference between two key maps, or summed motion. So a slow
 * client never costs more than intermediate states, and no key sticks.
 *
 * The includer has udi.h and udi_x_input.h included.
 */
#ifndef PS2_H
#define PS2_H

/* bytes of a device */
#define PS2_ACK		0xFA
#define PS2_RESEND	0xFE
#define PS2_BAT_OK	0xAA	/* self-test after power-on or RESET */
#define PS2_BAT_FAIL	0xFC

/* commands of both kinds of device */
#define PS2_C_RESET	0xFF
#define PS2_C_OFF	0xF5	/* stop sending, and set the defaults */
#define PS2_C_ON	0xF4
#define PS2_C_IDENTIFY	0xF2
/* of a keyboard */
#define PS2_C_LEDS	0xED
#define PS2_C_SCAN_SET	0xF0
/* of a mouse */
#define PS2_C_RATE	0xF3
#define PS2_C_RESOLUTION 0xE8

#define PS2_ID_WHEEL	3	/* IntelliMouse: 4-byte packets */

/* what a byte did */
typedef enum {
	PS2_NOTHING,
	PS2_CHANGED,		/* there may be new events */
	PS2_PULSE,		/* as CHANGED. Fetch the events, then call
				   ps2_kbd_pulse_end and fetch again */
	PS2_RESTARTED,		/* the device reset itself: all is released,
				   and it needs its set-up again */
	PS2_BROKEN		/* the same, but its self-test failed */
} ps2_result_t;

/* a key is its usage on the keyboard page, or 256 + an index */
#define PS2_KEY_BYTES	38

typedef struct {
	udi_ubit8_t	cur[PS2_KEY_BYTES];	/* keys down */
	udi_ubit8_t	seen[PS2_KEY_BYTES];	/* as the client knows */
	udi_boolean_t	e0, f0;
	udi_ubit8_t	e1_left;	/* bytes left of the Pause sequence */
} ps2_kbd_t;

typedef struct {
	udi_ubit8_t	pkt[4];
	udi_ubit8_t	n;		/* bytes in pkt */
	udi_ubit8_t	id;		/* as identified */
	udi_ubit8_t	cur_btn, seen_btn;
	udi_timestamp_t	start;		/* of the packet */
	udi_sbit32_t	x, y, wheel;	/* motion since the last event */
} ps2_mouse_t;

/* All keys up, and no sequence begun. */
void ps2_kbd_reset(ps2_kbd_t *k);
/* A new client, which assumes that nothing is down. */
void ps2_kbd_new_client(ps2_kbd_t *k);
ps2_result_t ps2_kbd_byte(ps2_kbd_t *k, udi_ubit8_t b);
void ps2_kbd_pulse_end(ps2_kbd_t *k);
/* Is there anything the client does not know? */
udi_boolean_t ps2_kbd_pending(const ps2_kbd_t *k);
/* Up to UDI_X_INPUT_MAX_EVENTS changes, releases first. */
int ps2_kbd_events(ps2_kbd_t *k, udi_x_input_event_t *ev);
/* UDI_X_INPUT_LED_* to the argument of PS2_C_LEDS */
udi_ubit8_t ps2_kbd_leds(udi_ubit8_t leds);

void ps2_mouse_reset(ps2_mouse_t *m);
void ps2_mouse_new_client(ps2_mouse_t *m);
ps2_result_t ps2_mouse_byte(ps2_mouse_t *m, udi_ubit8_t b);
udi_boolean_t ps2_mouse_pending(const ps2_mouse_t *m);
int ps2_mouse_events(ps2_mouse_t *m, udi_x_input_event_t *ev);

#endif
