/*
 * drivers/udi_uhid/uhid.c -- UDI USB HID keyboard, mouse and tablet driver.
 * One instance per USB interface of class 3 (HID):
 *   subclass 1 (boot interface), protocol 1 (keyboard) or 2 (mouse);
 *   subclass 0: a pointer whose report descriptor has absolute X and Y;
 *   the Wacom PenPartner, 056a:0000, which looks like a boot mouse until
 *   it is told to report its pen.
 *
 * Parent: udi_usbd through udi_usbdi (we are its client).
 * Child:  one, through udi_x_input (we are its provider).
 *
 * Written from the Device Class Definition for HID 1.11 (usb.org):
 * class-specific requests SET_PROTOCOL, SET_IDLE and SET_REPORT (7.2.2,
 * 7.2.4, 7.2.6), the boot interface subclass and protocol codes (4.2,
 * 4.3), the boot keyboard and boot mouse report formats and the boot
 * keyboard LED output report (Appendix B.1, B.2), the keyboard's array
 * handling and ErrorRollOver (Appendix C), the report descriptor's
 * short items (6.2.2, to find the fields of a mouse or tablet), and from
 * the HID Usage Tables
 * (Keyboard/Keypad page 0x07, Button page 0x09, Generic Desktop page
 * 0x01, LED page 0x08).  The PenPartner's reports are not in any public
 * specification: PROVENANCE.md says where these facts are from.  No code
 * was taken from any other driver.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#define UDI_VERSION 0x101
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION 0x091
#endif
#ifndef UDI_X_INPUT_VERSION
#define UDI_X_INPUT_VERSION 0x091
#endif
#include <udi.h>
#include <udi_usbdi.h>
#include <udi_x_input.h>

#define UHID_META_DI		1	/* udi_usbdi: parent */
#define UHID_META_IN		2	/* udi_x_input: child (we provide) */

#define UHID_OPS_DI		1
#define UHID_OPS_IN		2

#define UHID_CB_DI_BIND		1
#define UHID_CB_DI_INTFC	2
#define UHID_CB_DI_XFER		3
#define UHID_CB_DI_PIPE		4
#define UHID_CB_IN_EVENT	5

#define UHID_N_EV		4	/* event cbs we own */
#define UHID_CTRLQ		8	/* queued SET_LEDS requests */
#define UHID_N_ATTR		5	/* child enumeration attributes */
#define UHID_MAX_REPORT		64	/* bytes asked for per interrupt IN */
#define UHID_DESC_MAX		512
#define UHID_CTL_TIMEOUT	1000	/* ms */
#define UHID_BACKOFF_NS		100000000UL	/* 100 ms after repeated
						   errors */
#define UHID_FAST_RETRIES	3
#define UHID_ACC_MAX		0x00FFFFFFL	/* motion accumulator clamp */

/* HID 1.11: class, subclass, protocols (4.1-4.3) */
#define HID_CLASS		3
#define HID_SUBCLASS_BOOT	1
#define HID_PROTO_KEYBOARD	1
#define HID_PROTO_MOUSE		2

/* HID 1.11 7.2: class-specific requests */
#define HID_REQ_OUT		0x21	/* host-to-device, class, interface */
#define HID_REQ_IN		0xA1
#define HID_GET_REPORT		0x01
#define STD_REQ_IN_INTFC	0x81	/* device-to-host, standard, intfc */
#define STD_GET_DESCRIPTOR	0x06
#define DESC_HID		0x21	/* HID 1.11 7.1 */
#define DESC_REPORT		0x22
#define UHID_RDESC_MAX		256	/* report descriptor bytes read */
#define HID_SET_REPORT		0x09
#define HID_SET_IDLE		0x0A
#define HID_SET_PROTOCOL	0x0B
#define HID_REPORT_INPUT	1	/* GET/SET_REPORT wValue high byte */
#define HID_REPORT_OUTPUT	2
#define HID_REPORT_FEATURE	3
#define HID_PROTOCOL_BOOT	0
#define HID_PROTOCOL_REPORT	1

/* boot report sizes (Appendix B) */
#define KBD_REPORT_LEN		8	/* modifiers, reserved, 6 key slots */
#define KBD_KEYS		6
#define MOUSE_REPORT_LEN	3	/* buttons, X, Y */
#define MOUSE_BUTTONS		3

/* Wacom PenPartner (PROVENANCE.md) */
#define PEN_VENDOR		0x056A
#define PEN_PRODUCT		0x0000
#define PEN_ID			2	/* its feature and pen reports */
#define PEN_MODE_PEN		2	/* feature: report the pen, not a mouse */
#define PEN_REPORT_LEN		7	/* ID, X, Y, flags, pressure */
#define PEN_MAX_X		5040
#define PEN_MAX_Y		3780
#define PEN_ERASER		0x20	/* flags */
#define PEN_BARREL		0x40
#define PEN_TOUCH		(-80)	/* tip or eraser down above this */

/* usage pages and usages (HID Usage Tables) */
#define PAGE_GDESKTOP		0x01
#define PAGE_KEYBOARD		0x07
#define PAGE_BUTTON		0x09
#define GD_X			0x30
#define GD_Y			0x31
#define GD_WHEEL		0x38
#define KEY_ERR_ROLLOVER	0x01
#define KEY_ERR_UNDEFINED	0x03	/* 0x01..0x03 are error codes */
#define KEY_FIRST		0x04
#define KEY_LEFT_CONTROL	0xE0	/* modifiers 0xE0..0xE7 */
#define KEY_RIGHT_GUI		0xE7

/* USB 2.0 chapter 9 */
#define DESC_INTERFACE		4
#define DESC_ENDPOINT		5

#ifdef UHID_DEBUG
#define DPRINTF(args) udi_debug_printf args
#else
#define DPRINTF(args) ((void)0)
#endif

#include "hidmouse.h"

/* ---- state ------------------------------------------------------------- */

struct uhid_rdata;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct uhid_rdata *rd;
	udi_ubit32_t	child_ID;
} uhid_chan_t;

/* attach steps */
enum { A_NONE, A_BIND, A_OPEN, A_PROTO, A_IDLE, A_RDESC, A_PENMODE,
       A_PENSTATE, A_DONE, A_FAILED };

/* what the interface is */
enum { K_NONE, K_KEYBOARD, K_MOUSE, K_TABLET, K_PEN };

/* child channel */
enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* teardown (UDI_DMGMT_UNBIND) */
enum { T_RUN, T_DRAIN, T_CLOSE, T_UNBIND, T_DONE };

typedef struct uhid_rdata {
	udi_init_context_t init_context;

	/* parent (udi_usbdi) */
	udi_cb_t	*bound_cb;	/* parent channel event (BOUND) */
	udi_channel_t	di_chan;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_xfer_cb_t *intr_cb;	/* the interrupt IN, ep_addr ep_in */
	udi_usbdi_xfer_cb_t *ctl_cb;	/* the default pipe, ep_addr 0 */
	udi_usbdi_pipe_cb_t *pipe_cb;
	int		attach;
	udi_boolean_t	di_bound;	/* usbdi bind_ack was OK */
	udi_boolean_t	opened;		/* interface open */
	udi_boolean_t	gone;		/* the device went away */

	/* the interface */
	udi_ubit8_t	intfc, alt;
	udi_ubit8_t	kind;		/* K_* */
	udi_ubit8_t	ep_in;
	udi_ubit16_t	mps;
	udi_ubit32_t	rlen;		/* interrupt IN length asked for */
	udi_ubit16_t	rdesc_len;	/* report descriptor length (HID
					   descriptor), 0 if none */
	udi_boolean_t	parsed;		/* mouse: report protocol, with the
					   fields at `at`; else boot.
					   Always for a tablet */
	hm_layout_t	at;
	udi_ubit16_t	vid, pid;

	/* in flight on the wire */
	udi_boolean_t	intr_busy;
	udi_boolean_t	ctl_busy;
	udi_boolean_t	pipe_busy;
	udi_boolean_t	timer_busy;	/* backoff timer on intr_cb */
	udi_boolean_t	abort_sent;
	unsigned	n_err;		/* consecutive interrupt IN errors */
	unsigned	n_err_logged;

	/* the child */
	int		child;		/* C_* */
	udi_channel_t	child_chan;
	udi_x_input_bind_cb_t *child_bind;	/* bind_req being answered */
	udi_x_input_bind_cb_t *child_unbind;	/* waits for cbs to return */
	udi_x_input_event_cb_t *ev_free[UHID_N_EV];
	int		n_ev;		/* allocated */
	int		n_ev_free;
	udi_boolean_t	gone_pending;	/* GONE owed, no cb was free */
	udi_boolean_t	gone_sent;
	udi_ubit16_t	frame_seq;	/* udi_x_input frame counter */

	/* SET_LEDS requests */
	udi_x_input_ctrl_cb_t *ctrlq[UHID_CTRLQ];
	int		q_head, q_len;
	udi_x_input_ctrl_cb_t *cur_ctrl;	/* on the wire */

	/* device state: latest report (cur) and what the client saw */
	udi_ubit8_t	cur_mod, seen_mod;
	udi_ubit8_t	cur_keys[KBD_KEYS], seen_keys[KBD_KEYS];
	int		cur_nkeys, seen_nkeys;
	udi_ubit8_t	cur_btn, seen_btn;
	udi_sbit32_t	acc_x, acc_y, acc_w;
	udi_boolean_t	cur_pos, seen_pos;	/* x and y are known */
	udi_ubit16_t	cur_x, cur_y;	/* 0..UDI_X_INPUT_ABS_MAX */
	udi_ubit16_t	seen_x, seen_y;
	udi_boolean_t	dropped;
	unsigned	n_dropped;

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		teardown;	/* T_* */
	udi_enumerate_cb_t *enum_new;	/* parked NEW */
	int		enum_pos;
} uhid_rdata_t;

static void intr_arm(uhid_rdata_t *rd);
static void ctl_kick(uhid_rdata_t *rd);
static void teardown_step(uhid_rdata_t *rd);
static void child_unbind_try(uhid_rdata_t *rd);
static void attach_next(uhid_rdata_t *rd);
static void attach_fail(uhid_rdata_t *rd, const char *why);

/* ---- helpers --------------------------------------------------------------- */

static udi_ubit16_t
le16(const udi_ubit8_t *p)
{
	return (udi_ubit16_t)(p[0] | (p[1] << 8));
}

static udi_status_t
usb_status(udi_ubit8_t r)
{
	switch (r) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
		return UDI_OK;
	case UDI_USB_STALL:
		return UDI_STAT_NOT_SUPPORTED;	/* no such report */
	case UDI_USB_TIMEOUT:
		return UDI_STAT_TIMEOUT;
	case UDI_USB_NO_DEVICE:
		return UDI_STAT_NOT_RESPONDING;
	case UDI_USB_ABORTED:
		return UDI_STAT_ABORTED;
	case UDI_USB_NO_RESOURCES:
		return UDI_STAT_RESOURCE_UNAVAIL;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

static const char *
kind_name(uhid_rdata_t *rd)
{
	static const char *const name[] = {
		"device", "keyboard", "mouse", "tablet", "pen tablet"
	};

	return name[rd->kind];
}

static void
xfer_free_buf(udi_usbdi_xfer_cb_t *x)
{
	if (x->data_buf != NULL) {
		udi_buf_free(x->data_buf);
		x->data_buf = NULL;
	}
}

/* a request to our interface on the default pipe */
static void
ctl_send_t(uhid_rdata_t *rd, udi_ubit8_t type, udi_ubit8_t req,
	   udi_ubit16_t value, udi_buf_t *buf, udi_ubit16_t len)
{
	udi_usbdi_xfer_cb_t *x = rd->ctl_cb;

	x->ep_addr = 0;
	x->flags = (udi_ubit8_t)(UDI_USBDI_XFER_SETUP | ((type & 0x80) ?
		   UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK : 0));
	x->result = UDI_USB_OK;
	x->setup[0] = type;
	x->setup[1] = req;
	x->setup[2] = (udi_ubit8_t)value;
	x->setup[3] = (udi_ubit8_t)(value >> 8);
	x->setup[4] = rd->intfc;
	x->setup[5] = 0;
	x->setup[6] = (udi_ubit8_t)len;
	x->setup[7] = (udi_ubit8_t)(len >> 8);
	x->data_buf = buf;
	x->length = len;
	x->actual = 0;
	x->timeout_ms = UHID_CTL_TIMEOUT;
	rd->ctl_busy = TRUE;
	udi_usbdi_xfer_req(x);
}

/* class request (HID 7.2), host to device */
static void
ctl_send(uhid_rdata_t *rd, udi_ubit8_t req, udi_ubit16_t value,
	 udi_buf_t *buf, udi_ubit16_t len)
{
	ctl_send_t(rd, HID_REQ_OUT, req, value, buf, len);
}

static udi_boolean_t
has_wheel(uhid_rdata_t *rd)
{
	return rd->parsed && rd->at.wheel.size != 0;
}

static udi_ubit8_t
input_kinds(uhid_rdata_t *rd)
{
	return (udi_ubit8_t)((rd->kind == K_KEYBOARD ? UDI_X_INPUT_KIND_KEYBOARD :
			      rd->kind == K_MOUSE ? UDI_X_INPUT_KIND_POINTER :
			      UDI_X_INPUT_KIND_ABSOLUTE) |
			     (has_wheel(rd) ? UDI_X_INPUT_KIND_WHEEL : 0));
}

static void
pipe_send(uhid_rdata_t *rd, udi_ubit8_t op)
{
	rd->pipe_cb->op = op;
	rd->pipe_cb->ep_addr = rd->ep_in;
	rd->pipe_cb->result = UDI_USB_OK;
	rd->pipe_busy = TRUE;
	udi_usbdi_pipe_req(rd->pipe_cb);
}

/* ---- reports -> events -------------------------------------------------- */

static int
key_in(const udi_ubit8_t *keys, int n, udi_ubit8_t k)
{
	int i;

	for (i = 0; i < n; i++)
		if (keys[i] == k)
			return 1;
	return 0;
}

static void
ev_put(udi_x_input_event_t *ev, int *n, udi_ubit16_t page,
       udi_ubit16_t usage, udi_ubit8_t flags, udi_sbit32_t value)
{
	udi_x_input_event_t *e;

	if (*n >= UDI_X_INPUT_MAX_EVENTS)
		return;
	e = &ev[(*n)++];
	e->page = page;
	e->usage = usage;
	e->flags = flags;
	e->slot = 0;
	e->reserved[0] = e->reserved[1] = 0;
	e->value = value;
}

/*
 * The changes from what the client last saw (seen_*) to the device's
 * present state (cur_*, acc_*): an absolute position, releases, presses,
 * then relative motion.  Returns the number of events.
 */
static int
build_batch(uhid_rdata_t *rd, udi_x_input_event_t *ev)
{
	int n = 0, i;
	udi_ubit8_t bit;

	if (rd->kind == K_KEYBOARD) {
		for (i = 0; i < 8; i++) {
			bit = (udi_ubit8_t)(1 << i);
			if ((rd->seen_mod & bit) && !(rd->cur_mod & bit))
				ev_put(ev, &n, PAGE_KEYBOARD,
				       (udi_ubit16_t)(KEY_LEFT_CONTROL + i), 0,
				       0);
		}
		for (i = 0; i < rd->seen_nkeys; i++)
			if (!key_in(rd->cur_keys, rd->cur_nkeys,
				    rd->seen_keys[i]))
				ev_put(ev, &n, PAGE_KEYBOARD, rd->seen_keys[i],
				       0, 0);
		for (i = 0; i < 8; i++) {
			bit = (udi_ubit8_t)(1 << i);
			if (!(rd->seen_mod & bit) && (rd->cur_mod & bit))
				ev_put(ev, &n, PAGE_KEYBOARD,
				       (udi_ubit16_t)(KEY_LEFT_CONTROL + i), 0,
				       1);
		}
		for (i = 0; i < rd->cur_nkeys; i++)
			if (!key_in(rd->seen_keys, rd->seen_nkeys,
				    rd->cur_keys[i]))
				ev_put(ev, &n, PAGE_KEYBOARD, rd->cur_keys[i],
				       0, 1);
		return n;
	}
	if (rd->cur_pos && (!rd->seen_pos || rd->cur_x != rd->seen_x))
		ev_put(ev, &n, PAGE_GDESKTOP, GD_X, UDI_X_INPUT_ABS, rd->cur_x);
	if (rd->cur_pos && (!rd->seen_pos || rd->cur_y != rd->seen_y))
		ev_put(ev, &n, PAGE_GDESKTOP, GD_Y, UDI_X_INPUT_ABS, rd->cur_y);
	for (i = 0; i < MOUSE_BUTTONS; i++) {
		bit = (udi_ubit8_t)(1 << i);
		if ((rd->seen_btn & bit) && !(rd->cur_btn & bit))
			ev_put(ev, &n, PAGE_BUTTON, (udi_ubit16_t)(i + 1), 0, 0);
	}
	for (i = 0; i < MOUSE_BUTTONS; i++) {
		bit = (udi_ubit8_t)(1 << i);
		if (!(rd->seen_btn & bit) && (rd->cur_btn & bit))
			ev_put(ev, &n, PAGE_BUTTON, (udi_ubit16_t)(i + 1), 0, 1);
	}
	if (rd->acc_x != 0)
		ev_put(ev, &n, PAGE_GDESKTOP, GD_X, UDI_X_INPUT_REL, rd->acc_x);
	if (rd->acc_y != 0)
		ev_put(ev, &n, PAGE_GDESKTOP, GD_Y, UDI_X_INPUT_REL, rd->acc_y);
	if (rd->acc_w != 0)
		ev_put(ev, &n, PAGE_GDESKTOP, GD_WHEEL, UDI_X_INPUT_REL,
		       rd->acc_w);
	return n;
}

/* the client now knows the present state */
static void
mark_seen(uhid_rdata_t *rd)
{
	rd->seen_mod = rd->cur_mod;
	udi_memcpy(rd->seen_keys, rd->cur_keys, sizeof rd->seen_keys);
	rd->seen_nkeys = rd->cur_nkeys;
	rd->seen_btn = rd->cur_btn;
	rd->seen_pos = rd->cur_pos;
	rd->seen_x = rd->cur_x;
	rd->seen_y = rd->cur_y;
	rd->acc_x = rd->acc_y = rd->acc_w = 0;
}

static udi_x_input_event_cb_t *
ev_take(uhid_rdata_t *rd)
{
	if (rd->n_ev_free == 0)
		return NULL;
	return rd->ev_free[--rd->n_ev_free];
}

/* GONE: the last batch, once */
static void
send_gone(uhid_rdata_t *rd)
{
	udi_x_input_event_cb_t *cb;

	if (rd->child != C_BOUND || rd->gone_sent)
		return;
	cb = ev_take(rd);
	if (cb == NULL) {
		rd->gone_pending = TRUE;
		return;
	}
	rd->gone_pending = FALSE;
	rd->gone_sent = TRUE;
	cb->count = 0;
	cb->flags = UDI_X_INPUT_GONE |
		(rd->dropped ? UDI_X_INPUT_DROPPED : 0);
	cb->frame_seq = rd->frame_seq++;
	cb->ev_time.sec = cb->ev_time.nsec = 0;	/* no env clock yet */
	rd->dropped = FALSE;
	udi_x_input_event_ind(cb);
}

/*
 * Send what the client has not seen yet.  Returns FALSE if there was
 * something to send but no event cb was free.
 */
static udi_boolean_t
flush(uhid_rdata_t *rd)
{
	udi_x_input_event_t ev[UDI_X_INPUT_MAX_EVENTS];
	udi_x_input_event_cb_t *cb;
	int n;

	if (rd->child != C_BOUND || rd->gone_sent)
		return TRUE;
	n = build_batch(rd, ev);
	if (n == 0)
		return TRUE;
	cb = ev_take(rd);
	if (cb == NULL)
		return FALSE;
	udi_memcpy(cb->ev, ev, (udi_size_t)n * sizeof ev[0]);
	cb->count = (udi_ubit8_t)n;
	cb->flags = rd->dropped ? UDI_X_INPUT_DROPPED : 0;
	cb->frame_seq = rd->frame_seq++;
	cb->ev_time.sec = cb->ev_time.nsec = 0;	/* no env clock yet */
	rd->dropped = FALSE;
	mark_seen(rd);
	udi_x_input_event_ind(cb);
	return TRUE;
}

static udi_sbit32_t
acc_add(udi_sbit32_t acc, udi_sbit32_t d)
{
	acc += d;
	if (acc > UHID_ACC_MAX)
		acc = UHID_ACC_MAX;
	if (acc < -UHID_ACC_MAX)
		acc = -UHID_ACC_MAX;
	return acc;
}

static void
set_position(uhid_rdata_t *rd, udi_ubit16_t x, udi_ubit16_t y)
{
	rd->cur_x = x;
	rd->cur_y = y;
	rd->cur_pos = TRUE;
}

static void
pen_report(uhid_rdata_t *rd, const udi_ubit8_t *d, udi_ubit32_t n)
{
	udi_ubit32_t x, y;
	int pressure;

	if (n < PEN_REPORT_LEN || d[0] != PEN_ID)
		return;
	x = le16(d + 1);
	y = le16(d + 3);
	if (x <= PEN_MAX_X && y <= PEN_MAX_Y)
		set_position(rd,
			     (udi_ubit16_t)(x * UDI_X_INPUT_ABS_MAX / PEN_MAX_X),
			     (udi_ubit16_t)(y * UDI_X_INPUT_ABS_MAX / PEN_MAX_Y));
	pressure = d[6] < 0x80 ? d[6] : (int)d[6] - 0x100;
	/* the flag says which end is near, only the pressure that it touches */
	rd->cur_btn = 0;
	if (pressure > PEN_TOUCH)
		rd->cur_btn |= (d[5] & PEN_ERASER) ? 4 : 1;
	if (d[5] & PEN_BARREL)
		rd->cur_btn |= 2;
}

/* one report of `n` bytes: boot (Appendix B), or the device's own */
static void
on_report(uhid_rdata_t *rd, const udi_ubit8_t *d, udi_ubit32_t n)
{
	if (rd->kind == K_KEYBOARD) {
		udi_ubit8_t keys[KBD_KEYS];
		int nk = 0, rollover = 0;
		udi_ubit32_t i;

		if (n < 1)
			return;
		rd->cur_mod = d[0];
		/* B.1: byte 1 reserved, bytes 2..7 the key array */
		for (i = 2; i < n && i < KBD_REPORT_LEN; i++) {
			udi_ubit8_t k = d[i];

			if (k >= KEY_ERR_ROLLOVER && k <= KEY_ERR_UNDEFINED)
				rollover = 1;
			else if (k >= KEY_FIRST &&
				 !(k >= KEY_LEFT_CONTROL && k <= KEY_RIGHT_GUI) &&
				 !key_in(keys, nk, k))
				keys[nk++] = k;
		}
		/*
		 * Appendix C: in a phantom state every slot reports
		 * ErrorRollOver.  That says nothing about which keys are
		 * down: keep the last valid array (modifiers stay valid).
		 */
		if (!rollover) {
			udi_memset(rd->cur_keys, 0, sizeof rd->cur_keys);
			udi_memcpy(rd->cur_keys, keys, (udi_size_t)nk);
			rd->cur_nkeys = nk;
		}
	} else if (rd->kind == K_PEN) {
		pen_report(rd, d, n);
	} else if (rd->parsed) {
		const hm_layout_t *l = &rd->at;
		udi_ubit16_t x, y;
		int i;

		if (n < l->bytes || (l->id != 0 && d[0] != l->id))
			return;
		rd->cur_btn = 0;
		for (i = 0; i < HM_BUTTONS; i++)
			if (l->button[i].size != 0 &&
			    hm_get(d, &l->button[i], 0) != 0)
				rd->cur_btn |= (udi_ubit8_t)(1 << i);
		if (rd->kind == K_TABLET) {
			if (hm_get_abs(d, l, 0, UDI_X_INPUT_ABS_MAX, &x) &&
			    hm_get_abs(d, l, 1, UDI_X_INPUT_ABS_MAX, &y))
				set_position(rd, x, y);
		} else {
			rd->acc_x = acc_add(rd->acc_x, hm_get(d, &l->x, 1));
			rd->acc_y = acc_add(rd->acc_y, hm_get(d, &l->y, 1));
		}
		if (l->wheel.size != 0)
			rd->acc_w = acc_add(rd->acc_w, hm_get(d, &l->wheel, 1));
	} else {
		static const hm_field_t bx = {8, 8, 0}, by = {16, 8, 0};

		if (n < MOUSE_REPORT_LEN)
			return;
		rd->cur_btn = (udi_ubit8_t)(d[0] & ((1 << MOUSE_BUTTONS) - 1));
		rd->acc_x = acc_add(rd->acc_x, hm_get(d, &bx, 1));
		rd->acc_y = acc_add(rd->acc_y, hm_get(d, &by, 1));
	}
	if (rd->child != C_BOUND)
		return;
	if (!flush(rd)) {
		/* no cb free: this report is dropped */
		if (rd->n_dropped++ < 4 || (rd->n_dropped & 255) == 0)
			udi_debug_printf("uhid: %s: report dropped (#%u), "
					 "client slow\n", kind_name(rd),
					 rd->n_dropped);
		rd->dropped = TRUE;
	}
}

/* ---- the interrupt IN pipe ------------------------------------------------ */

static void
intr_arm(uhid_rdata_t *rd)
{
	udi_usbdi_xfer_cb_t *x = rd->intr_cb;

	if (rd->gone || rd->teardown != T_RUN || rd->intr_busy ||
	    rd->timer_busy || rd->pipe_busy)
		return;
	x->ep_addr = rd->ep_in;
	x->flags = UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	x->data_buf = NULL;
	x->length = rd->rlen;
	x->actual = 0;
	x->timeout_ms = 0;
	rd->intr_busy = TRUE;
	udi_usbdi_xfer_req(x);
}

static void
backoff_done(udi_cb_t *gcb)
{
	uhid_rdata_t *rd = gcb->context;

	rd->timer_busy = FALSE;
	if (rd->teardown != T_RUN) {
		teardown_step(rd);
		return;
	}
	intr_arm(rd);
}

static void
backoff(uhid_rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = UHID_BACKOFF_NS;
	rd->timer_busy = TRUE;
	udi_timer_start(backoff_done, UDI_GCB(rd->intr_cb), t);
}

/* the device is gone: stop, tell the client */
static void
device_gone(uhid_rdata_t *rd)
{
	if (rd->gone)
		return;
	rd->gone = TRUE;
	udi_debug_printf("uhid: %s: device gone\n", kind_name(rd));
	ctl_kick(rd);		/* fails queued SET_LEDS */
	send_gone(rd);
}

static void
intr_done(uhid_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t d[UHID_MAX_REPORT];
	udi_ubit32_t n = 0;
	udi_ubit8_t r = x->result;

	rd->intr_busy = FALSE;
	if ((r == UDI_USB_OK || r == UDI_USB_SHORT) && x->data_buf != NULL) {
		n = x->actual;
		if (n > x->data_buf->buf_size)
			n = (udi_ubit32_t)x->data_buf->buf_size;
		if (n > sizeof d)
			n = sizeof d;
		udi_buf_read(x->data_buf, 0, n, d);
	}
	xfer_free_buf(x);
	if (r == UDI_USB_NO_DEVICE) {
		device_gone(rd);
		teardown_step(rd);
		return;
	}
	if (rd->teardown != T_RUN) {
		teardown_step(rd);
		return;
	}
	switch (r) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
		rd->n_err = 0;
		if (n > 0)
			on_report(rd, d, n);
		intr_arm(rd);
		return;
	case UDI_USB_STALL:
		/* halted: clear it and go on polling */
		DPRINTF(("uhid: interrupt IN stalled, clearing\n"));
		pipe_send(rd, UDI_USBDI_PIPE_CLEAR_HALT);
		return;
	default:
		/* transient (or an abort we did not ask for): retry */
		if (rd->n_err_logged < 4 || (rd->n_err_logged & 255) == 0)
			udi_debug_printf("uhid: %s: interrupt IN failed "
					 "(usb result %d)\n", kind_name(rd),
					 (int)r);
		rd->n_err_logged++;
		if (++rd->n_err <= UHID_FAST_RETRIES)
			intr_arm(rd);
		else
			backoff(rd);
		return;
	}
}

/* ---- SET_LEDS (SET_REPORT, Output, id 0, one byte: B.1) ------------------ */

static void
leds_buf_done(udi_cb_t *gcb, udi_buf_t *buf)
{
	uhid_rdata_t *rd = gcb->context;

	ctl_send(rd, HID_SET_REPORT, (udi_ubit16_t)(HID_REPORT_OUTPUT << 8),
		 buf, 1);
}

static void
ctrl_answer(udi_x_input_ctrl_cb_t *c, udi_status_t st)
{
	udi_x_input_ctrl_ack(c, st);
}

static void
ctl_kick(uhid_rdata_t *rd)
{
	udi_x_input_ctrl_cb_t *c;
	udi_ubit8_t leds;

	while (rd->q_len > 0 && !rd->ctl_busy) {
		c = rd->ctrlq[rd->q_head];
		rd->q_head = (rd->q_head + 1) % UHID_CTRLQ;
		rd->q_len--;
		if (rd->gone) {
			ctrl_answer(c, UDI_STAT_NOT_RESPONDING);
			continue;
		}
		if (rd->teardown != T_RUN || rd->child != C_BOUND) {
			/* META_CATALOGUE.md 1.5 */
			ctrl_answer(c, UDI_STAT_TERMINATED);
			continue;
		}
		rd->cur_ctrl = c;
		rd->ctl_busy = TRUE;
		leds = (udi_ubit8_t)(c->arg & 0x1F);
		udi_buf_write(leds_buf_done, UDI_GCB(rd->ctl_cb), &leds, 1,
			      NULL, 0, 0, rd->buf_path);
		return;
	}
}

static const char *
step_name(uhid_rdata_t *rd)
{
	switch (rd->attach) {
	case A_PROTO:
		return "SET_PROTOCOL";
	case A_IDLE:
		return "SET_IDLE(0)";
	case A_PENSTATE:
		return "GET_REPORT(pen)";
	default:
		return "GET_DESCRIPTOR(report)";
	}
}

static void
ctl_done(uhid_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_x_input_ctrl_cb_t *c;

	rd->ctl_busy = FALSE;
	if (rd->attach == A_RDESC && x->result == UDI_USB_OK &&
	    x->data_buf != NULL) {
		udi_ubit8_t d[UHID_RDESC_MAX];
		udi_size_t n = x->actual;

		if (n > x->data_buf->buf_size)
			n = x->data_buf->buf_size;
		if (n > sizeof d)
			n = sizeof d;
		udi_buf_read(x->data_buf, 0, n, d);
		rd->parsed = n == rd->rdesc_len && (rd->kind == K_TABLET ?
			hm_parse_abs(d, n, UHID_MAX_REPORT, &rd->at) :
			hm_parse(d, n, UHID_MAX_REPORT, &rd->at));
		/*
		 * Whole packets, so that no report is cut, and no more than
		 * this report needs: a report that fills its last packet
		 * does not end a longer transfer.
		 */
		if (rd->parsed) {
			rd->rlen = rd->mps < UHID_MAX_REPORT ?
				rd->mps : UHID_MAX_REPORT;
			while (rd->rlen < rd->at.bytes)
				rd->rlen += rd->mps;
		}
	}
	if (rd->attach == A_PENSTATE && x->result == UDI_USB_OK &&
	    x->data_buf != NULL && x->actual >= PEN_REPORT_LEN &&
	    x->data_buf->buf_size >= PEN_REPORT_LEN) {
		udi_ubit8_t d[PEN_REPORT_LEN];

		udi_buf_read(x->data_buf, 0, sizeof d, d);
		on_report(rd, d, sizeof d);
	}
	xfer_free_buf(x);
	if (rd->attach != A_DONE) {
		if (rd->teardown != T_RUN) {
			teardown_step(rd);
			return;
		}
		if (x->result == UDI_USB_NO_DEVICE) {
			rd->gone = TRUE;
		} else if (x->result != UDI_USB_OK &&
			   rd->attach == A_PENMODE) {
			attach_fail(rd, "the PenPartner refuses its pen mode");
			return;
		} else if (x->result != UDI_USB_OK) {
			/* HID 7.2: a boot device should take these; go on */
			udi_debug_printf("uhid: %s: %s failed (usb result "
					 "%d), continuing\n", kind_name(rd),
					 step_name(rd), (int)x->result);
		}
		attach_next(rd);
		return;
	}
	c = rd->cur_ctrl;
	rd->cur_ctrl = NULL;
	if (c != NULL)
		ctrl_answer(c, usb_status(x->result));
	if (x->result == UDI_USB_NO_DEVICE)
		device_gone(rd);
	/*
	 * Answer (or start) the queued requests first: an unbinding
	 * client gets every ctrl_ack before its unbind_ack.
	 */
	ctl_kick(rd);
	child_unbind_try(rd);
	if (rd->teardown != T_RUN)
		teardown_step(rd);
}

/* ---- udi_x_input provider ops (child channel) --------------------------- */

static void
uhid_in_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uhid_chan_t *ch = gcb->context;
	uhid_rdata_t *rd = ch->rd;
	udi_x_input_bind_cb_t *b = UDI_MCB(gcb, udi_x_input_bind_cb_t);

	if (new_cb != NULL) {
		new_cb->context = ch;
		rd->ev_free[rd->n_ev_free++] = UDI_MCB(new_cb,
						       udi_x_input_event_cb_t);
		rd->n_ev++;
	}
	if (rd->n_ev < UHID_N_EV) {
		udi_cb_alloc(ev_got, gcb, UHID_CB_IN_EVENT, rd->child_chan);
		return;
	}
	rd->child_bind = NULL;
	b->kinds = input_kinds(rd);
	b->n_buttons = (udi_ubit8_t)(rd->kind == K_KEYBOARD ? 0 :
				     MOUSE_BUTTONS);
	b->leds = (udi_ubit8_t)(rd->kind == K_KEYBOARD ? 0x1F : 0);
	b->max_contacts = 0;
	b->vendor_id = rd->vid;
	b->product_id = rd->pid;
	b->version = 0;
	b->bus_type = UDI_X_INPUT_BUS_USB;
	b->props = (udi_ubit16_t)(rd->kind == K_KEYBOARD ? 0 :
				  rd->kind == K_TABLET ?
				  UDI_X_INPUT_PROP_DIRECT :
				  UDI_X_INPUT_PROP_POINTER);
	b->n_desc = 0;
	b->meta_version = UDI_X_INPUT_VERSION;
	b->max_req = UHID_CTRLQ;
	b->n_ind = UHID_N_EV;
	b->instance_flags = UDI_X_INST_REMOVABLE;
	rd->frame_seq = 0;
	/* the client starts from "nothing down" */
	rd->seen_mod = 0;
	rd->seen_nkeys = 0;
	udi_memset(rd->seen_keys, 0, sizeof rd->seen_keys);
	rd->seen_btn = 0;
	rd->seen_pos = FALSE;
	rd->acc_x = rd->acc_y = rd->acc_w = 0;
	rd->dropped = FALSE;
	rd->gone_pending = FALSE;
	rd->gone_sent = FALSE;
	rd->child = C_BOUND;
	udi_debug_printf("uhid: %s %04x:%04x bound to its input client\n",
			 kind_name(rd), (int)rd->vid, (int)rd->pid);
	udi_x_input_bind_ack(b, UDI_OK);
	if (rd->gone)
		send_gone(rd);
	else
		flush(rd);	/* keys already down */
}

static void
uhid_in_bind_req(udi_x_input_bind_cb_t *cb)
{
	uhid_chan_t *ch = UDI_GCB(cb)->context;
	uhid_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || rd->attach != A_DONE || rd->gone ||
	    rd->teardown != T_RUN || ch->child_ID != 0) {
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_bind = cb;
	ev_got(UDI_GCB(cb), NULL);
}

/*
 * The client's unbind completes when every event cb is back with us and
 * every ctrl_req it sent has been answered (in flight or queued).
 */
static void
child_unbind_try(uhid_rdata_t *rd)
{
	udi_x_input_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->n_ev_free < rd->n_ev || rd->cur_ctrl != NULL ||
	    rd->q_len > 0)
		return;
	rd->child_unbind = NULL;
	while (rd->n_ev_free > 0)
		udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
	rd->n_ev = 0;
	rd->child = C_NONE;
	udi_x_input_unbind_ack(cb);
	if (rd->teardown != T_RUN)
		teardown_step(rd);
}

static void
uhid_in_unbind_req(udi_x_input_bind_cb_t *cb)
{
	uhid_chan_t *ch = UDI_GCB(cb)->context;
	uhid_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	udi_debug_printf("uhid: %s: input client unbinds\n", kind_name(rd));
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	ctl_kick(rd);		/* fails queued SET_LEDS */
	child_unbind_try(rd);
}

static void
uhid_in_ctrl_req(udi_x_input_ctrl_cb_t *cb)
{
	uhid_chan_t *ch = UDI_GCB(cb)->context;
	uhid_rdata_t *rd = ch->rd;

	if (cb->op != UDI_X_INPUT_CTRL_SET_LEDS ||
	    rd->kind != K_KEYBOARD) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->gone) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->child != C_BOUND || rd->teardown != T_RUN) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->q_len == UHID_CTRLQ) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_BUSY);
		return;
	}
	rd->ctrlq[(rd->q_head + rd->q_len) % UHID_CTRLQ] = cb;
	rd->q_len++;
	ctl_kick(rd);
}

static void
uhid_in_event_res(udi_x_input_event_cb_t *cb)
{
	uhid_chan_t *ch = UDI_GCB(cb)->context;
	uhid_rdata_t *rd = ch->rd;

	if (rd->n_ev_free < UHID_N_EV)
		rd->ev_free[rd->n_ev_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));	/* not ours */
	if (rd->child == C_UNBINDING) {
		child_unbind_try(rd);
		return;
	}
	if (rd->gone_pending) {
		send_gone(rd);
		return;
	}
	/* a report was dropped for want of this cb: catch the client up */
	if (rd->dropped)
		flush(rd);
}

/* ---- attach: open, report descriptor, SET_PROTOCOL, SET_IDLE ---- */

static void
attach_fail(uhid_rdata_t *rd, const char *why)
{
	udi_debug_printf("uhid: attach failed: %s\n", why);
	rd->attach = A_FAILED;
	udi_channel_event_complete(UDI_MCB(rd->bound_cb,
				   udi_channel_event_cb_t),
				   UDI_STAT_CANNOT_BIND);
	rd->bound_cb = NULL;
}

static void
pen_mode_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	uhid_rdata_t *rd = gcb->context;

	ctl_send(rd, HID_SET_REPORT,
		 (udi_ubit16_t)(HID_REPORT_FEATURE << 8 | PEN_ID), buf, 2);
}

static void
attach_next(uhid_rdata_t *rd)
{
	static const udi_ubit8_t pen_mode[2] = { PEN_ID, PEN_MODE_PEN };

	if (rd->gone) {
		attach_fail(rd, "device gone");
		return;
	}
	switch (rd->attach) {
	case A_OPEN:
		if (rd->kind == K_PEN) {
			rd->attach = A_PENMODE;
			rd->ctl_busy = TRUE;
			udi_buf_write(pen_mode_buf, UDI_GCB(rd->ctl_cb),
				      pen_mode, sizeof pen_mode, NULL, 0, 0,
				      rd->buf_path);
			return;
		}
		if (rd->kind != K_KEYBOARD && rd->rdesc_len > 0) {
			/* 7.1: where the mouse or tablet puts its fields */
			rd->attach = A_RDESC;
			ctl_send_t(rd, STD_REQ_IN_INTFC, STD_GET_DESCRIPTOR,
				   (udi_ubit16_t)(DESC_REPORT << 8), NULL,
				   (udi_ubit16_t)(rd->rdesc_len > UHID_RDESC_MAX ?
						  UHID_RDESC_MAX :
						  rd->rdesc_len));
			return;
		}
		/* FALLTHROUGH */
	case A_RDESC:
		if (rd->kind == K_TABLET) {
			if (!rd->parsed) {
				attach_fail(rd, "no usable absolute X and Y in "
					    "the report descriptor");
				return;
			}
			break;		/* only boot devices have protocols */
		}
		/* HID 7.2.6: devices power up in report protocol, but another
		 * system may have left it in boot protocol */
		rd->attach = A_PROTO;
		ctl_send(rd, HID_SET_PROTOCOL, rd->parsed ?
			 HID_PROTOCOL_REPORT : HID_PROTOCOL_BOOT, NULL, 0);
		return;
	case A_PENMODE:
		/* 7.2.1: where the pen is now, as reports tell changes only */
		rd->attach = A_PENSTATE;
		ctl_send_t(rd, HID_REQ_IN, HID_GET_REPORT,
			   (udi_ubit16_t)(HID_REPORT_INPUT << 8 | PEN_ID), NULL,
			   PEN_REPORT_LEN);
		return;
	case A_PROTO:
		if (rd->kind == K_KEYBOARD) {
			/* 7.2.4: duration 0 = report only on change; id 0 */
			rd->attach = A_IDLE;
			ctl_send(rd, HID_SET_IDLE, 0, NULL, 0);
			return;
		}
		break;
	case A_IDLE:
	case A_PENSTATE:
		break;
	default:
		return;
	}
	rd->attach = A_DONE;
	udi_debug_printf("uhid: %s %s %04x:%04x interface %d, "
			 "interrupt IN 0x%02x (%d bytes)%s\n",
			 rd->parsed ? "report" :
			 rd->kind == K_PEN ? "vendor" : "boot",
			 kind_name(rd), (int)rd->vid, (int)rd->pid,
			 (int)rd->intfc, (int)rd->ep_in, (int)rd->mps,
			 has_wheel(rd) ? ", wheel" : "");
	udi_channel_event_complete(UDI_MCB(rd->bound_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->bound_cb = NULL;
	intr_arm(rd);
}

/* our interface (bind's alt) and its interrupt IN endpoint, in desc_buf */
static int
parse_desc(uhid_rdata_t *rd, udi_buf_t *buf)
{
	udi_ubit8_t d[UHID_DESC_MAX];
	udi_size_t len = buf != NULL ? buf->buf_size : 0;
	udi_size_t o;
	int in_ours = 0;
	udi_ubit32_t min;

	if (len > sizeof d)
		len = sizeof d;
	if (len < 18)
		return 0;
	udi_buf_read(buf, 0, len, d);
	rd->vid = le16(d + 8);
	rd->pid = le16(d + 10);
	rd->ep_in = 0;
	rd->kind = K_NONE;
	rd->rdesc_len = 0;
	rd->parsed = FALSE;
	for (o = 18; o + 2 <= len && d[o] >= 2 && o + d[o] <= len;
	     o += d[o]) {
		if (d[o + 1] == DESC_INTERFACE && d[o] >= 9) {
			in_ours = d[o + 2] == rd->intfc && d[o + 3] == rd->alt;
			if (!in_ours || d[o + 5] != HID_CLASS)
				continue;
			if (rd->vid == PEN_VENDOR && rd->pid == PEN_PRODUCT)
				rd->kind = K_PEN;
			else if (d[o + 6] == 0)
				rd->kind = K_TABLET;
			else if (d[o + 6] == HID_SUBCLASS_BOOT)
				rd->kind = (udi_ubit8_t)
					(d[o + 7] == HID_PROTO_KEYBOARD ?
					 K_KEYBOARD :
					 d[o + 7] == HID_PROTO_MOUSE ?
					 K_MOUSE : K_NONE);
		} else if (in_ours && rd->rdesc_len == 0 &&
			   d[o + 1] == DESC_HID && d[o] >= 9 &&
			   d[o + 6] == DESC_REPORT) {
			/* HID 1.11 6.2.1: the first class descriptor */
			rd->rdesc_len = le16(d + o + 7);
		} else if (in_ours && rd->ep_in == 0 &&
			   d[o + 1] == DESC_ENDPOINT && d[o] >= 7 &&
			   (d[o + 2] & 0x80) &&
			   (d[o + 3] & 3) == UDI_USB_EP_INTR) {
			rd->ep_in = d[o + 2];
			rd->mps = (udi_ubit16_t)(le16(d + o + 4) & 0x7FF);
		}
	}
	if (rd->ep_in == 0 || rd->mps == 0 || rd->kind == K_NONE)
		return 0;
	rd->rlen = rd->mps;
	if (rd->rlen > UHID_MAX_REPORT)
		rd->rlen = UHID_MAX_REPORT;
	/* a tablet's descriptor will tell */
	min = rd->kind == K_KEYBOARD ? KBD_REPORT_LEN :
	      rd->kind == K_PEN ? PEN_REPORT_LEN : MOUSE_REPORT_LEN;
	if (rd->rlen < min)
		rd->rlen = min;
	return 1;
}

/* ---- udi_usbdi client ops (parent channel) ------------------------------- */

static void alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb);
static void path_got(udi_cb_t *gcb, udi_buf_path_t path);

static void
alloc_step(uhid_rdata_t *rd, udi_cb_t *gcb)
{
	if (rd->intfc_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UHID_CB_DI_INTFC, rd->di_chan);
	else if (rd->intr_cb == NULL || rd->ctl_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UHID_CB_DI_XFER, rd->di_chan);
	else if (rd->pipe_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UHID_CB_DI_PIPE, rd->di_chan);
	else if (!rd->have_path)
		udi_buf_path_alloc(path_got, gcb);
	else {
		rd->attach = A_BIND;
		rd->bind_cb->meta_version = UDI_USBDI_VERSION;
		udi_usbdi_bind_req(rd->bind_cb);
	}
}

static void
alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	uhid_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->intfc_cb == NULL)
		rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
	else if (rd->intr_cb == NULL) {
		rd->intr_cb = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		rd->intr_cb->data_buf = NULL;
	} else if (rd->ctl_cb == NULL) {
		rd->ctl_cb = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		rd->ctl_cb->data_buf = NULL;
	} else
		rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
	alloc_step(rd, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	uhid_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	alloc_step(rd, gcb);
}

static void
uhid_di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->bound_cb = UDI_GCB(cb);
		rd->di_chan = UDI_GCB(cb)->channel;
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_usbdi_bind_cb_t);
		alloc_step(rd, UDI_GCB(cb));
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
uhid_di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;
	int ok;

	if (st != UDI_OK) {
		if (cb->desc_buf != NULL) {
			udi_buf_free(cb->desc_buf);
			cb->desc_buf = NULL;
		}
		attach_fail(rd, "usbdi bind");
		return;
	}
	rd->di_bound = TRUE;
	rd->intfc = cb->intfc_num;
	rd->alt = cb->alt_setting;
	ok = parse_desc(rd, cb->desc_buf);
	if (cb->desc_buf != NULL) {
		udi_buf_free(cb->desc_buf);
		cb->desc_buf = NULL;
	}
	if (!ok) {
		attach_fail(rd, "no keyboard, mouse or tablet with an interrupt "
			    "IN endpoint");
		return;
	}
	rd->attach = A_OPEN;
	rd->intfc_cb->op = UDI_USBDI_INTFC_OPEN;
	rd->intfc_cb->alt_setting = rd->alt;
	rd->intfc_cb->result = UDI_USB_OK;
	udi_usbdi_intfc_req(rd->intfc_cb);
}

static void
uhid_di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;

	rd->di_bound = FALSE;
	if (rd->teardown == T_UNBIND) {
		rd->teardown = T_DONE;
		teardown_step(rd);
	}
}

static void
uhid_di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->intfc_cb = cb;
	if (rd->teardown == T_CLOSE) {
		rd->opened = FALSE;
		rd->teardown = T_UNBIND;
		teardown_step(rd);
		return;
	}
	if (rd->attach != A_OPEN)
		return;
	if (cb->result != UDI_USB_OK) {
		if (cb->result == UDI_USB_NO_DEVICE)
			rd->gone = TRUE;
		attach_fail(rd, "interface open");
		return;
	}
	rd->opened = TRUE;
	attach_next(rd);
}

static void
uhid_di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	if (cb->ep_addr != 0) {
		rd->intr_cb = cb;
		intr_done(rd, cb);
	} else {
		rd->ctl_cb = cb;
		ctl_done(rd, cb);
	}
}

static void
uhid_di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->pipe_cb = cb;
	rd->pipe_busy = FALSE;
	if (cb->result == UDI_USB_NO_DEVICE)
		device_gone(rd);
	if (rd->teardown != T_RUN) {
		teardown_step(rd);
		return;
	}
	if (rd->gone)
		return;
	/* CLEAR_HALT done */
	if (cb->result == UDI_USB_OK)
		intr_arm(rd);
	else
		backoff(rd);
}

static void
uhid_di_event_ind(udi_usbdi_event_cb_t *cb)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED)
		device_gone(rd);
	udi_usbdi_event_res(cb);
}

/* ---- teardown ------------------------------------------------------------- *
 *
 * UDI_DMGMT_UNBIND: stop the interrupt pipe (PIPE_ABORT), let every
 * request in flight finish, close the interface, unbind from udi_usbdi,
 * free what we own, then ack.
 */
static void
teardown_step(uhid_rdata_t *rd)
{
	udi_mgmt_cb_t *m;

	switch (rd->teardown) {
	case T_RUN:
		return;
	case T_DRAIN:
		if (rd->timer_busy) {
			udi_timer_cancel(UDI_GCB(rd->intr_cb));
			rd->timer_busy = FALSE;
		}
		if (rd->intr_busy && !rd->abort_sent && !rd->pipe_busy) {
			rd->abort_sent = TRUE;
			pipe_send(rd, UDI_USBDI_PIPE_ABORT);
			return;
		}
		if (rd->intr_busy || rd->ctl_busy || rd->pipe_busy ||
		    rd->child_unbind != NULL)
			return;
		if (rd->opened) {
			rd->teardown = T_CLOSE;
			rd->intfc_cb->op = UDI_USBDI_INTFC_CLOSE;
			rd->intfc_cb->alt_setting = rd->alt;
			rd->intfc_cb->result = UDI_USB_OK;
			udi_usbdi_intfc_req(rd->intfc_cb);
			return;
		}
		rd->teardown = T_UNBIND;
		/* FALLTHROUGH */
	case T_UNBIND:
		if (rd->di_bound) {
			udi_usbdi_unbind_req(rd->bind_cb);
			return;
		}
		rd->teardown = T_DONE;
		/* FALLTHROUGH */
	case T_DONE:
		if (rd->unbind_mgmt == NULL)
			return;
		while (rd->n_ev_free > 0)
			udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
		rd->n_ev = 0;
		if (rd->intr_cb != NULL) {
			xfer_free_buf(rd->intr_cb);
			udi_cb_free(UDI_GCB(rd->intr_cb));
			rd->intr_cb = NULL;
		}
		if (rd->ctl_cb != NULL) {
			xfer_free_buf(rd->ctl_cb);
			udi_cb_free(UDI_GCB(rd->ctl_cb));
			rd->ctl_cb = NULL;
		}
		if (rd->intfc_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->intfc_cb));
			rd->intfc_cb = NULL;
		}
		if (rd->pipe_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->pipe_cb));
			rd->pipe_cb = NULL;
		}
		if (rd->bind_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->bind_cb));
			rd->bind_cb = NULL;
		}
		if (rd->have_path) {
			udi_buf_path_free(rd->buf_path);
			rd->have_path = FALSE;
		}
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

/* ---- enumeration: one child, the input device ----------------------------- */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
child_attrs(uhid_rdata_t *rd, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	char s[16];

	attr32(a++, "input_kinds", input_kinds(rd));
	attr32(a++, "usb_vendor_id", rd->vid);
	attr32(a++, "usb_product_id", rd->pid);
	udi_snprintf(s, sizeof s, "%04x:%04x", (int)rd->vid, (int)rd->pid);
	attrstr(a++, "identifier", s);
	attrstr(a++, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
}

static void
uhid_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->attach == A_DONE && !rd->gone &&
		    rd->teardown == T_RUN) {
			rd->enum_pos = 1;
			child_attrs(rd, cb);
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, UHID_OPS_IN);
			return;
		}
		rd->enum_pos = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* the one child never changes: park it */
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* ---- management ------------------------------------------------------------ */

static void
uhid_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
uhid_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	uhid_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->teardown != T_RUN) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("uhid: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	rd->teardown = T_DRAIN;
	ctl_kick(rd);		/* fails queued SET_LEDS */
	teardown_step(rd);
}

static void
uhid_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t uhid_mgmt_ops = {
	uhid_usage_ind,
	uhid_enumerate_req,
	uhid_devmgmt_req,
	uhid_final_cleanup_req
};

static udi_usbdi_client_ops_t uhid_di_ops = {
	uhid_di_channel_event_ind,
	uhid_di_bind_ack,
	uhid_di_unbind_ack,
	uhid_di_intfc_ack,
	uhid_di_xfer_ack,
	uhid_di_pipe_ack,
	uhid_di_event_ind
};

static udi_x_input_provider_ops_t uhid_in_ops = {
	uhid_in_channel_event_ind,
	uhid_in_bind_req,
	uhid_in_unbind_req,
	uhid_in_ctrl_req,
	uhid_in_event_res
};

static udi_ubit8_t uhid_flags[8] = { 0 };

static udi_primary_init_t uhid_primary_init = {
	&uhid_mgmt_ops,
	uhid_flags,
	0,			/* mgmt scratch */
	UHID_N_ATTR,		/* enumeration attr list length */
	sizeof (uhid_rdata_t),
	0,
	0
};

static udi_ops_init_t uhid_ops_init_list[] = {
	{ UHID_OPS_DI, UHID_META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&uhid_di_ops, uhid_flags },
	{ UHID_OPS_IN, UHID_META_IN, UDI_X_INPUT_PROVIDER_OPS_NUM,
	  sizeof (uhid_chan_t),
	  (udi_ops_vector_t *)&uhid_in_ops, uhid_flags },
	{ 0 }
};

static udi_cb_init_t uhid_cb_init_list[] = {
	{ UHID_CB_DI_BIND, UHID_META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ UHID_CB_DI_INTFC, UHID_META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ UHID_CB_DI_XFER, UHID_META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ UHID_CB_DI_PIPE, UHID_META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ UHID_CB_IN_EVENT, UHID_META_IN, UDI_X_INPUT_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&uhid_primary_init,
	NULL,
	uhid_ops_init_list,
	uhid_cb_init_list,
	NULL,
	NULL
};
