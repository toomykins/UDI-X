/*
 * drivers/udi_vioinput/vioinput.c -- UDI driver for the virtio input
 * device (OASIS VIRTIO 1.2 §5.8: keyboards, mice, tablets, multitouch
 * screens) over virtio-PCI, a udi_x_input provider
 * (meta/input/udi_x_input.h).  The transport, device initialisation and
 * virtqueues are the shared library in drivers/virtio (virtio.h).  Strict
 * ISO C90, one region.
 *
 * The device speaks evdev: (type, code, value) events, a report ending
 * with EV_SYN/SYN_REPORT.  This driver turns them into HID usages, the
 * udi_x_input vocabulary: EV_KEY keyboard codes to page 0x07 (the table
 * below, from the HID Usage Tables 1.12 and the evdev code list), EV_KEY
 * buttons BTN_LEFT.. to page 0x09 usages 1.., EV_REL X/Y/WHEEL to page
 * 0x01 0x30/0x31/0x38 (UDI_X_INPUT_REL), HWHEEL to page 0x0C AC Pan,
 * EV_ABS X/Y to page 0x01 0x30/0x31 with UDI_X_INPUT_ABS, scaled from the
 * device's ABS_INFO range to 0..UDI_X_INPUT_ABS_MAX.  Key repeat (value
 * 2) is dropped: repeat is OS policy.
 *
 * Touch contacts (the evdev multitouch protocol B): ABS_MT_SLOT picks
 * a slot, and ABS_MT_TRACKING_ID and ABS_MT_POSITION_X/Y change its
 * contact.  A new contact is sent as page 0x0D Contact Identifier and
 * Tip Switch 1 with its position, a lifted one as Tip Switch 0 and
 * Contact Identifier -1, all with the event's slot field set.  Such a
 * device may repeat one contact as ABS_X/Y and BTN_TOUCH for programs that
 * know a single pointer.  These are dropped: the client could not tell
 * that position from the one of slot 0.
 *
 * Reports are kept as state (keys and buttons down, the absolute
 * position, the contacts, summed relative motion) and the client is sent
 * the difference from what it last saw, once per SYN_REPORT: motion
 * first, then releases, then presses.  What does not fit in one batch
 * follows in more with UDI_X_INPUT_MORE.  If no event cb is free the
 * difference waits.  If another report arrives before it is sent, the
 * two merge (keys stay consistent, motion is summed) and the next batch
 * carries UDI_X_INPUT_DROPPED, as udi_x_input asks.  SYN_DROPPED from
 * the device is passed on the same way.
 *
 * LEDs: SET_LEDS becomes EV_LED events (and a SYN_REPORT) on the status
 * queue; the ack comes when the device has taken them.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#ifndef UDI_X_INPUT_VERSION
#define UDI_X_INPUT_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_input.h>

#include "../virtio/virtio.h"

/* ---- indices (udiprops.txt) ------------------------------------------- */

#define VI_META_BUS	1
#define VI_META_INPUT	2

#define VI_OPS_DEV	1
#define VI_OPS_INPUT	2
#define VI_OPS_INTR	3

#define VI_CB_BUS_BIND		1
#define VI_CB_INTR_ATTACH	2
#define VI_CB_INTR_EVENT	3
#define VI_CB_INTR_DETACH	4
#define VI_CB_EVENT		5
#define VI_CB_GCB		6

#define VI_N_ATTR		4

/* ---- the device (§5.8) and evdev ---------------------------------------- */

#define VI_CFG_SELECT	0
#define VI_CFG_SUBSEL	1
#define VI_CFG_SIZE	2
#define VI_CFG_U	8
#define VIRTIO_INPUT_CFG_ID_NAME	0x01
#define VIRTIO_INPUT_CFG_ID_DEVIDS	0x03
#define VIRTIO_INPUT_CFG_PROP_BITS	0x10
#define VIRTIO_INPUT_CFG_EV_BITS	0x11
#define VIRTIO_INPUT_CFG_ABS_INFO	0x12

#define EV_SYN		0x00
#define EV_KEY		0x01
#define EV_REL		0x02
#define EV_ABS		0x03
#define EV_LED		0x11
#define SYN_REPORT	0
#define SYN_DROPPED	3
#define REL_X		0x00
#define REL_Y		0x01
#define REL_HWHEEL	0x06
#define REL_WHEEL	0x08
#define ABS_X		0x00
#define ABS_Y		0x01
#define ABS_MT_SLOT	0x2F
#define ABS_MT_POSITION_X 0x35
#define ABS_MT_POSITION_Y 0x36
#define ABS_MT_TRACKING_ID 0x39
#define BTN_MISC	0x100
#define BTN_LEFT	0x110	/* LEFT, RIGHT, MIDDLE, SIDE, EXTRA, ... */
#define BTN_TASK	0x117
#define BTN_TOUCH	0x14A
#define VI_NBTN		(BTN_TASK - BTN_LEFT + 1)

#define VI_Q_EVENT	0
#define VI_Q_STATUS	1
#define VI_NEV_BUF	64	/* event buffers (8 bytes each) */
#define VI_NST_BUF	8	/* status buffers */
#define VI_ST_OFF	1024	/* status buffers in the page */
#define VI_N_EV		4	/* event cbs to the client */
#define VI_NLED		5
#define VI_MAX_SLOTS	16	/* contacts tracked; higher slots are ignored */

/*
 * evdev key code (0..195) -> HID keyboard usage (page 0x07), 0 none.
 * HID Usage Tables 1.12 §10; evdev codes are the virtio spec's (§5.8.5).
 */
static const udi_ubit8_t key2hid[196] = {
	/*   0 */ 0, 0x29, 0x1E, 0x1F, 0x20, 0x21, 0x22, 0x23,
	/*   8 */ 0x24, 0x25, 0x26, 0x27, 0x2D, 0x2E, 0x2A, 0x2B,
	/*  16 */ 0x14, 0x1A, 0x08, 0x15, 0x17, 0x1C, 0x18, 0x0C,
	/*  24 */ 0x12, 0x13, 0x2F, 0x30, 0x28, 0xE0, 0x04, 0x16,
	/*  32 */ 0x07, 0x09, 0x0A, 0x0B, 0x0D, 0x0E, 0x0F, 0x33,
	/*  40 */ 0x34, 0x35, 0xE1, 0x31, 0x1D, 0x1B, 0x06, 0x19,
	/*  48 */ 0x05, 0x11, 0x10, 0x36, 0x37, 0x38, 0xE5, 0x55,
	/*  56 */ 0xE2, 0x2C, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E,
	/*  64 */ 0x3F, 0x40, 0x41, 0x42, 0x43, 0x53, 0x47, 0x5F,
	/*  72 */ 0x60, 0x61, 0x56, 0x5C, 0x5D, 0x5E, 0x57, 0x59,
	/*  80 */ 0x5A, 0x5B, 0x62, 0x63, 0, 0x94, 0x64, 0x44,
	/*  88 */ 0x45, 0x87, 0x92, 0x93, 0x8A, 0x88, 0x8B, 0x8C,
	/*  96 */ 0x58, 0xE4, 0x54, 0x46, 0xE6, 0, 0x4A, 0x52,
	/* 104 */ 0x4B, 0x50, 0x4F, 0x4D, 0x51, 0x4E, 0x49, 0x4C,
	/* 112 */ 0, 0x7F, 0x81, 0x80, 0x66, 0x67, 0xD7, 0x48,
	/* 120 */ 0, 0x85, 0x90, 0x91, 0x89, 0xE3, 0xE7, 0x65,
	/* 128 */ 0x78, 0x79, 0, 0x7A, 0, 0x7C, 0, 0x7D,
	/* 136 */ 0x7E, 0x7B, 0x75, 0x76, 0, 0, 0, 0,
	/* 144 */ 0, 0, 0, 0, 0, 0, 0, 0,
	/* 152 */ 0, 0, 0, 0, 0, 0, 0, 0,
	/* 160 */ 0, 0, 0, 0, 0, 0, 0, 0,
	/* 168 */ 0, 0, 0, 0, 0, 0, 0, 0,
	/* 176 */ 0, 0, 0, 0xB6, 0xB7, 0, 0, 0x68,
	/* 184 */ 0x69, 0x6A, 0x6B, 0x6C, 0x6D, 0x6E, 0x6F, 0x70,
	/* 192 */ 0x71, 0x72, 0x73, 0
};

/* the configuration we read at start: (select, subsel, bytes wanted) */
#define CF_NAME		0
#define CF_DEVIDS	1
#define CF_KEY		2
#define CF_REL		3
#define CF_ABS		4
#define CF_LED		5
#define CF_ABSX		6
#define CF_ABSY		7
#define CF_PROP		8
#define CF_SLOT		9
#define CF_MTX		10
#define CF_MTY		11
#define CF_N		12

static const udi_ubit8_t cf_sel[CF_N][3] = {
	{ VIRTIO_INPUT_CFG_ID_NAME, 0, 40 },
	{ VIRTIO_INPUT_CFG_ID_DEVIDS, 0, 8 },
	{ VIRTIO_INPUT_CFG_EV_BITS, EV_KEY, 64 },	/* codes < 512 */
	{ VIRTIO_INPUT_CFG_EV_BITS, EV_REL, 2 },
	{ VIRTIO_INPUT_CFG_EV_BITS, EV_ABS, 8 },	/* codes < 64 */
	{ VIRTIO_INPUT_CFG_EV_BITS, EV_LED, 1 },
	{ VIRTIO_INPUT_CFG_ABS_INFO, ABS_X, 8 },	/* min, max */
	{ VIRTIO_INPUT_CFG_ABS_INFO, ABS_Y, 8 },
	{ VIRTIO_INPUT_CFG_PROP_BITS, 0, 1 },
	{ VIRTIO_INPUT_CFG_ABS_INFO, ABS_MT_SLOT, 8 },
	{ VIRTIO_INPUT_CFG_ABS_INFO, ABS_MT_POSITION_X, 8 },
	{ VIRTIO_INPUT_CFG_ABS_INFO, ABS_MT_POSITION_Y, 8 }
};

/* evdev INPUT_PROP_* bit -> udi_x_input props */
static const udi_ubit16_t prop_map[7] = {
	UDI_X_INPUT_PROP_POINTER, UDI_X_INPUT_PROP_DIRECT,
	UDI_X_INPUT_PROP_BUTTONPAD, 0, UDI_X_INPUT_PROP_TOPBUTTONPAD, 0,
	UDI_X_INPUT_PROP_ACCEL
};

/* the ranges in abs_min and abs_max */
#define AX_X		0		/* ABS_X, ABS_Y */
#define AX_MT		2		/* ABS_MT_POSITION_X, _Y */
#define AX_N		4

/* a touch slot: the contact in it, and what the client was told */
typedef struct {
	udi_sbit32_t	id, seen_id;	/* tracking id, -1: no contact */
	udi_ubit16_t	pos[2], seen_pos[2];	/* scaled */
	udi_boolean_t	fresh;		/* a contact the client does not know,
					   even if seen_id has its id */
} vi_contact_t;

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} vi_chan_t;

#define C_NONE		0
#define C_BOUND		1
#define C_UNBINDING	2

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	vio_page_t	pg;		/* event and status buffers */
	udi_boolean_t	have_page;
	udi_ubit8_t	cfg[64];
	udi_ubit8_t	cf_i, cf_size;
	char		name[41];
	udi_ubit16_t	vendor, product, version, props;
	udi_ubit8_t	keybits[64];	/* EV_KEY codes the device has */
	udi_ubit8_t	relbits, ledbits;
	udi_ubit8_t	absbits[8];	/* EV_ABS codes the device has */
	udi_boolean_t	rel_wheel;
	udi_sbit32_t	abs_min[AX_N], abs_max[AX_N];
	udi_sbit32_t	slot_max;
	udi_ubit8_t	kinds, n_buttons, leds;

	/* state: now, and as the client last saw it */
	udi_ubit8_t	keys[32], seen_keys[32];	/* HID usage bits */
	udi_ubit16_t	btns, seen_btns;
	udi_ubit16_t	abs[2], seen_abs[2];
	udi_boolean_t	abs_valid, seen_abs_valid;
	vi_contact_t	contact[VI_MAX_SLOTS];
	udi_ubit8_t	n_slots;	/* 0: not a multitouch device */
	udi_ubit8_t	slot;		/* the current one; n_slots: none */
	udi_sbit32_t	rel[4];		/* X, Y, wheel, pan: not yet sent */
	udi_boolean_t	dropped;	/* reports lost before the next batch */
	udi_boolean_t	in_report;	/* changes since the last SYN_REPORT */
	udi_boolean_t	behind;		/* a report waits for a free event cb */
	udi_boolean_t	frame_open;	/* the last batch had MORE */
	udi_boolean_t	gone_sent, gone_pending;
	udi_ubit16_t	frame_seq;	/* udi_x_input frame counter */

	/* the client */
	udi_ubit8_t	child;
	udi_x_input_bind_cb_t *child_bind;	/* bind, then unbind */
	udi_channel_t	child_chan;
	udi_x_input_event_cb_t *ev_free[VI_N_EV];
	udi_ubit8_t	n_ev, n_ev_free;
	udi_mgmt_cb_t	*devmgmt_wait;
	udi_enumerate_cb_t *enum_new;

	/* LEDs */
	udi_x_input_ctrl_cb_t *ctrl;	/* waiting for the status queue */
	udi_ubit8_t	st_out;		/* status buffers with the device */

	udi_ubit32_t	n_events, n_batches, n_drops;
} vi_rdata_t;

#define RD(v)	((vi_rdata_t *)(v))
#define EVBUF(rd, i)	((udi_ubit8_t *)(rd)->pg.va + 8 * (i))
#define STBUF(rd, i)	((udi_ubit8_t *)(rd)->pg.va + VI_ST_OFF + 8 * (i))

static void flush(vi_rdata_t *rd);
static void child_unbind_try(vi_rdata_t *rd);

static int
bit(const udi_ubit8_t *m, unsigned n)
{
	return (m[n >> 3] >> (n & 7)) & 1;
}

static void
set_bit(udi_ubit8_t *m, unsigned n, int on)
{
	if (on)
		m[n >> 3] |= (udi_ubit8_t)(1U << (n & 7));
	else
		m[n >> 3] &= (udi_ubit8_t)~(1U << (n & 7));
}

/* ---- events from the device ---------------------------------------------- */

static void
ev_post(vi_rdata_t *rd, udi_ubit8_t i)
{
	vio_seg_t seg;

	seg.bus = rd->pg.bus + 8 * i;
	seg.len = 8;
	seg.dev_writes = 1;
	if (!vio_vq_add(&rd->v.vq[VI_Q_EVENT], &seg, 1, EVBUF(rd, i)))
		udi_assert(0);
}

static udi_ubit16_t
abs_scale(vi_rdata_t *rd, int a, udi_sbit32_t val)
{
	udi_sbit32_t lo = rd->abs_min[a], hi = rd->abs_max[a];
	udi_ubit32_t span, off;

	if (hi <= lo)
		return 0;
	if (val < lo)
		val = lo;
	if (val > hi)
		val = hi;
	span = (udi_ubit32_t)hi - (udi_ubit32_t)lo;	/* may exceed 2^31 */
	off = (udi_ubit32_t)val - (udi_ubit32_t)lo;
	/* off * ABS_MAX / span without overflowing 32 bits */
	if (span <= 0xFFFFUL)
		return (udi_ubit16_t)(off * UDI_X_INPUT_ABS_MAX / span);
	return (udi_ubit16_t)((off / (span / 0x8000UL + 1)) *
			      UDI_X_INPUT_ABS_MAX /
			      (span / (span / 0x8000UL + 1)));
}

/* a multitouch event into the state; the device's slot is not trusted */
static void
mt_apply(vi_rdata_t *rd, udi_ubit16_t code, udi_sbit32_t val)
{
	vi_contact_t *c;

	if (code == ABS_MT_SLOT) {
		rd->slot = val >= 0 && val < rd->n_slots ? (udi_ubit8_t)val :
			   rd->n_slots;
		return;
	}
	if (rd->slot >= rd->n_slots)
		return;
	c = &rd->contact[rd->slot];
	switch (code) {
	case ABS_MT_TRACKING_ID:
		if (val < 0)
			val = -1;
		else if (val != c->id)
			c->fresh = TRUE;
		c->id = val;
		break;
	case ABS_MT_POSITION_X:
	case ABS_MT_POSITION_Y:
		/* it stays with the slot: evdev may not repeat a value that
		 * the next contact shares */
		c->pos[code - ABS_MT_POSITION_X] =
			abs_scale(rd, AX_MT + code - ABS_MT_POSITION_X, val);
		break;
	default:
		return;
	}
	rd->in_report = TRUE;
}

/* sum motion; the device's numbers may wrap but not overflow */
static void
rel_add(vi_rdata_t *rd, int k, udi_sbit32_t val)
{
	rd->rel[k] = (udi_sbit32_t)((udi_ubit32_t)rd->rel[k] +
				    (udi_ubit32_t)val);
}

/* one evdev event into the state */
static void
ev_apply(vi_rdata_t *rd, udi_ubit16_t type, udi_ubit16_t code,
	 udi_sbit32_t val)
{
	rd->n_events++;
	switch (type) {
	case EV_SYN:
		if (code == SYN_REPORT) {
			if (rd->in_report && rd->behind) {
				rd->dropped = TRUE;	/* the two merge */
				rd->n_drops++;
			}
			rd->in_report = FALSE;
			flush(rd);
		} else if (code == SYN_DROPPED)
			rd->dropped = TRUE;
		return;
	case EV_KEY:
		if (val == 2)
			return;			/* autorepeat: OS policy */
		if (code < sizeof key2hid && key2hid[code] != 0)
			set_bit(rd->keys, key2hid[code], val != 0);
		else if (code >= BTN_LEFT && code <= BTN_TASK) {
			if (val)
				rd->btns |= (udi_ubit16_t)(1U << (code -
								   BTN_LEFT));
			else
				rd->btns &= (udi_ubit16_t)~(1U << (code -
								    BTN_LEFT));
		} else if (code == BTN_TOUCH && rd->n_slots == 0) {
			/* as button 1; contacts have their tip switches */
			if (val)
				rd->btns |= 1;
			else
				rd->btns &= (udi_ubit16_t)~1U;
		}
		rd->in_report = TRUE;
		return;
	case EV_REL:
		if (code == REL_X)
			rel_add(rd, 0, val);
		else if (code == REL_Y)
			rel_add(rd, 1, val);
		else if (code == REL_WHEEL)
			rel_add(rd, 2, val);
		else if (code == REL_HWHEEL)
			rel_add(rd, 3, val);
		rd->in_report = TRUE;
		return;
	case EV_ABS:
		if (rd->n_slots != 0)
			mt_apply(rd, code, val);	/* (no ABS_X, ABS_Y) */
		else if (code == ABS_X || code == ABS_Y) {
			rd->abs[code] = abs_scale(rd, code, val);
			rd->abs_valid = TRUE;
			rd->in_report = TRUE;
		}
		return;
	default:
		return;				/* EV_MSC and the rest */
	}
}

static void
ev_collect(vi_rdata_t *rd)
{
	vio_vq_t *q = &rd->v.vq[VI_Q_EVENT];
	udi_ubit8_t *b;
	udi_boolean_t any = FALSE;

	while ((b = vio_vq_used(&rd->v, q, NULL)) != NULL) {
		ev_apply(rd, vio_le16(b), vio_le16(b + 2),
			 (udi_sbit32_t)vio_le32(b + 4));
		ev_post(rd, (udi_ubit8_t)((b - EVBUF(rd, 0)) / 8));
		any = TRUE;
	}
	if (any)
		vio_vq_publish(&rd->v, q);
}

/* ---- batches to the client ------------------------------------------------- */

typedef struct {
	udi_x_input_event_t *ev;	/* [UDI_X_INPUT_MAX_EVENTS] */
	int		n;
	udi_boolean_t	full;		/* something did not fit */
} vi_batch_t;

/* room for n more events?  Once there was none, never: what follows must
 * not overtake what was left out */
static udi_boolean_t
room(vi_batch_t *b, int n)
{
	if (b->n + n > UDI_X_INPUT_MAX_EVENTS)
		b->full = TRUE;
	return !b->full;
}

static void
put_ev(vi_batch_t *b, udi_ubit16_t page, udi_ubit16_t usage,
       udi_ubit8_t flags, int slot, udi_sbit32_t val)
{
	udi_x_input_event_t *e = &b->ev[b->n++];

	e->page = page;
	e->usage = usage;
	e->flags = flags;
	e->slot = (udi_ubit8_t)slot;
	e->reserved[0] = e->reserved[1] = 0;
	e->value = val;
}

static void
put_pos(vi_batch_t *b, int slot, vi_contact_t *c, int k)
{
	put_ev(b, 0x01, (udi_ubit16_t)(0x30 + k), UDI_X_INPUT_ABS, slot,
	       c->pos[k]);
	c->seen_pos[k] = c->pos[k];
}

/* contacts that moved */
static void
put_moves(vi_rdata_t *rd, vi_batch_t *b)
{
	vi_contact_t *c;
	int i, k;

	for (i = 0; i < rd->n_slots; i++) {
		c = &rd->contact[i];
		if (c->id < 0 || c->id != c->seen_id || c->fresh)
			continue;
		for (k = 0; k < 2; k++)
			if (c->pos[k] != c->seen_pos[k] && room(b, 1))
				put_pos(b, i, c, k);
	}
}

/* contacts that were lifted; also one whose slot has a new contact */
static void
put_lifts(vi_rdata_t *rd, vi_batch_t *b)
{
	vi_contact_t *c;
	int i;

	for (i = 0; i < rd->n_slots; i++) {
		c = &rd->contact[i];
		if (c->seen_id < 0 || (c->id == c->seen_id && !c->fresh))
			continue;
		if (room(b, 2)) {
			put_ev(b, 0x0D, 0x42, 0, i, 0);
			put_ev(b, 0x0D, 0x51, 0, i, -1);
			c->seen_id = -1;
		}
	}
}

/* new contacts */
static void
put_touches(vi_rdata_t *rd, vi_batch_t *b)
{
	vi_contact_t *c;
	int i;

	for (i = 0; i < rd->n_slots; i++) {
		c = &rd->contact[i];
		if (c->id < 0 || c->seen_id >= 0)
			continue;
		if (room(b, 4)) {
			put_ev(b, 0x0D, 0x51, 0, i, c->id);
			put_ev(b, 0x0D, 0x42, 0, i, 1);
			put_pos(b, i, c, 0);
			put_pos(b, i, c, 1);
			c->seen_id = c->id;
			c->fresh = FALSE;
		}
	}
}

/*
 * The difference between the state and what the client saw, as much as
 * fits in the batch; what is put is marked seen.  Order: motion,
 * releases, presses.
 */
static void
build_batch(vi_rdata_t *rd, vi_batch_t *b)
{
	static const udi_ubit16_t rel_page[4] = { 0x01, 0x01, 0x01, 0x0C };
	static const udi_ubit16_t rel_usage[4] = { 0x30, 0x31, 0x38, 0x238 };
	int k, pass;
	unsigned u;

	b->n = 0;
	b->full = FALSE;
	for (k = 0; k < 4; k++)
		if (rd->rel[k] != 0 && room(b, 1)) {
			put_ev(b, rel_page[k], rel_usage[k], UDI_X_INPUT_REL,
			       0, rd->rel[k]);
			rd->rel[k] = 0;
		}
	for (k = 0; k < 2 && rd->abs_valid; k++)
		if ((rd->abs[k] != rd->seen_abs[k] || !rd->seen_abs_valid) &&
		    room(b, 1)) {
			put_ev(b, 0x01, (udi_ubit16_t)(0x30 + k),
			       UDI_X_INPUT_ABS, 0, rd->abs[k]);
			rd->seen_abs[k] = rd->abs[k];
		}
	if (rd->abs_valid)
		rd->seen_abs_valid = TRUE;	/* (these six always fit) */
	put_moves(rd, b);
	for (pass = 0; pass < 2; pass++) {	/* 0: releases, 1: presses */
		for (u = 0; u < 256; u++)
			if (bit(rd->keys, u) != bit(rd->seen_keys, u) &&
			    bit(rd->keys, u) == pass && room(b, 1)) {
				put_ev(b, 0x07, (udi_ubit16_t)u, 0, 0, pass);
				set_bit(rd->seen_keys, u, pass);
			}
		for (u = 0; u < VI_NBTN; u++)
			if ((((rd->btns ^ rd->seen_btns) >> u) & 1) &&
			    ((rd->btns >> u) & 1) == (unsigned)pass &&
			    room(b, 1)) {
				put_ev(b, 0x09, (udi_ubit16_t)(u + 1), 0, 0,
				       pass);
				rd->seen_btns ^= (udi_ubit16_t)(1U << u);
			}
		if (pass == 0)
			put_lifts(rd, b);
		else
			put_touches(rd, b);
	}
}

static udi_x_input_event_cb_t *
ev_take(vi_rdata_t *rd)
{
	if (rd->n_ev_free == 0)
		return NULL;
	return rd->ev_free[--rd->n_ev_free];
}

/* GONE: the last batch, once */
static void
send_gone(vi_rdata_t *rd)
{
	udi_x_input_event_cb_t *cb;

	if (rd->child != C_BOUND || rd->gone_sent)
		return;
	if ((cb = ev_take(rd)) == NULL) {
		rd->gone_pending = TRUE;
		return;
	}
	rd->gone_pending = FALSE;
	rd->gone_sent = TRUE;
	cb->count = 0;
	cb->flags = UDI_X_INPUT_GONE | (rd->dropped ? UDI_X_INPUT_DROPPED : 0);
	cb->frame_seq = rd->frame_seq++;
	cb->ev_time.sec = cb->ev_time.nsec = 0;	/* no env clock yet */
	udi_x_input_event_ind(cb);
}

/*
 * Send what the client has not seen, while cbs last.  This is one frame,
 * in as many batches as it needs.  A frame that was begun is always
 * ended, with an empty batch if a later report undid the rest of it.
 */
static void
flush(vi_rdata_t *rd)
{
	udi_x_input_event_t ev[UDI_X_INPUT_MAX_EVENTS];
	udi_x_input_event_cb_t *cb;
	vi_batch_t b;

	if (rd->child != C_BOUND || rd->gone_sent)
		return;
	b.ev = ev;
	do {
		if (rd->n_ev_free == 0) {
			rd->behind = TRUE;	/* vi_in_event_res goes on */
			return;
		}
		build_batch(rd, &b);
		if (b.n == 0 && !rd->frame_open)
			break;
		cb = ev_take(rd);
		udi_memcpy(cb->ev, ev, (udi_size_t)b.n * sizeof ev[0]);
		cb->count = (udi_ubit8_t)b.n;
		cb->flags = (udi_ubit8_t)((rd->dropped ?
					   UDI_X_INPUT_DROPPED : 0) |
					  (b.full ? UDI_X_INPUT_MORE : 0));
		cb->frame_seq = rd->frame_seq;
		if (!b.full)
			rd->frame_seq++;
		cb->ev_time.sec = cb->ev_time.nsec = 0;	/* no env clock */
		rd->frame_open = b.full;
		rd->dropped = FALSE;
		rd->n_batches++;
		udi_x_input_event_ind(cb);
	} while (rd->frame_open);
	rd->behind = FALSE;
}

/* ---- LEDs: the status queue ----------------------------------------------- */

/* answer SET_LEDS; the buffers may still be with the device (st_out) */
static void
ctrl_done(vi_rdata_t *rd, udi_status_t st)
{
	udi_x_input_ctrl_cb_t *c = rd->ctrl;

	if (c == NULL)
		return;
	rd->ctrl = NULL;
	udi_x_input_ctrl_ack(c, st);
}

static void
st_collect(vi_rdata_t *rd)
{
	while (vio_vq_used(&rd->v, &rd->v.vq[VI_Q_STATUS], NULL) != NULL)
		rd->st_out--;
	if (rd->st_out == 0)
		ctrl_done(rd, UDI_OK);
}

static void
leds_send(vi_rdata_t *rd, udi_ubit8_t bits)
{
	vio_seg_t seg;
	udi_ubit8_t i, n = 0, *b;

	for (i = 0; i < VI_NLED && n + 1 < VI_NST_BUF; i++)
		if ((rd->leds >> i) & 1) {
			b = STBUF(rd, n);
			vio_put16(b, EV_LED);
			vio_put16(b + 2, i);
			vio_put32(b + 4, (bits >> i) & 1);
			n++;
		}
	b = STBUF(rd, n);
	vio_put16(b, EV_SYN);
	vio_put16(b + 2, SYN_REPORT);
	vio_put32(b + 4, 0);
	n++;
	for (i = 0; i < n; i++) {
		seg.bus = rd->pg.bus + VI_ST_OFF + 8 * i;
		seg.len = 8;
		seg.dev_writes = 0;
		if (vio_vq_add(&rd->v.vq[VI_Q_STATUS], &seg, 1, STBUF(rd, i)))
			rd->st_out++;
	}
	vio_vq_publish(&rd->v, &rd->v.vq[VI_Q_STATUS]);
}

/* ---- udi_x_input provider ops --------------------------------------------- */

static void
vi_in_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vi_rdata_t *rd = gcb->context;
	udi_x_input_bind_cb_t *b;

	if (new_cb != NULL)
		rd->ev_free[rd->n_ev_free++] = UDI_MCB(new_cb,
						       udi_x_input_event_cb_t);
	if (rd->n_ev < VI_N_EV) {
		rd->n_ev++;
		udi_cb_alloc(ev_got, rd->v.d_gcb, VI_CB_EVENT, rd->child_chan);
		return;
	}
	b = rd->child_bind;
	rd->child_bind = NULL;
	rd->child = C_BOUND;
	b->meta_version = UDI_X_INPUT_VERSION;
	b->max_req = 1;			/* one SET_LEDS at a time */
	b->n_ind = VI_N_EV;
	b->instance_flags = UDI_X_INST_REMOVABLE;
	b->kinds = rd->kinds;
	b->n_buttons = rd->n_buttons;
	b->leds = rd->leds;
	b->max_contacts = rd->n_slots;
	b->vendor_id = rd->vendor;
	b->product_id = rd->product;
	b->version = rd->version;
	b->bus_type = UDI_X_INPUT_BUS_VIRTUAL;
	b->props = rd->props;
	b->n_desc = 0;
	rd->frame_seq = 0;
	udi_x_input_bind_ack(b, UDI_OK);
	if (rd->v.gone)
		send_gone(rd);
}

static void
vi_in_bind_req(udi_x_input_bind_cb_t *cb)
{
	vi_chan_t *ch = UDI_GCB(cb)->context;
	vi_rdata_t *rd = ch->rdata;
	int i;

	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->v.running || ch->child_ID != 0 ||
	    rd->child_bind != NULL) {
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_bind = cb;
	rd->gone_sent = rd->gone_pending = FALSE;
	/* the client starts from nothing down: send the state as it is */
	udi_memset(rd->seen_keys, 0, sizeof rd->seen_keys);
	rd->seen_btns = 0;
	rd->seen_abs_valid = FALSE;
	for (i = 0; i < VI_MAX_SLOTS; i++)
		rd->contact[i].seen_id = -1;
	rd->behind = rd->frame_open = rd->dropped = FALSE;
	for (i = 0; i < 4; i++)
		rd->rel[i] = 0;		/* motion before its time */
	rd->n_ev = rd->n_ev_free = 0;
	ev_got(rd->v.d_gcb, NULL);	/* (its context is the region's) */
}

/* the client's unbind completes when every event cb is back (vi_in_unbind_req
 * has answered SET_LEDS) */
static void
child_unbind_try(vi_rdata_t *rd)
{
	udi_x_input_bind_cb_t *cb = rd->child_bind;
	udi_mgmt_cb_t *m;

	if (rd->child != C_UNBINDING || cb == NULL ||
	    rd->n_ev_free < rd->n_ev)
		return;
	rd->child_bind = NULL;
	while (rd->n_ev_free > 0)
		udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
	rd->n_ev = 0;
	rd->child = C_NONE;
	udi_x_input_unbind_ack(cb);
	if ((m = rd->devmgmt_wait) != NULL) {
		rd->devmgmt_wait = NULL;
		vio_teardown(&rd->v, m);
	}
}

static void
vi_in_unbind_req(udi_x_input_bind_cb_t *cb)
{
	vi_chan_t *ch = UDI_GCB(cb)->context;
	vi_rdata_t *rd = ch->rdata;

	if (rd->child != C_BOUND) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	udi_debug_printf("vioinput: input client unbinds\n");
	rd->child = C_UNBINDING;
	rd->child_bind = cb;
	ctrl_done(rd, UDI_STAT_TERMINATED);	/* the device may never */
	child_unbind_try(rd);
}

static void
vi_in_ctrl_req(udi_x_input_ctrl_cb_t *cb)
{
	vi_chan_t *ch = UDI_GCB(cb)->context;
	vi_rdata_t *rd = ch->rdata;

	if (cb->op != UDI_X_INPUT_CTRL_SET_LEDS || rd->leds == 0) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->v.gone || rd->v.broken) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->child != C_BOUND || rd->ctrl != NULL || rd->st_out != 0) {
		udi_x_input_ctrl_ack(cb, rd->child != C_BOUND ?
				     UDI_STAT_INVALID_STATE : UDI_STAT_BUSY);
		return;
	}
	rd->ctrl = cb;
	leds_send(rd, (udi_ubit8_t)(cb->arg & rd->leds));
}

static void
vi_in_event_res(udi_x_input_event_cb_t *cb)
{
	vi_chan_t *ch = UDI_GCB(cb)->context;
	vi_rdata_t *rd = ch->rdata;

	if (rd->n_ev_free < VI_N_EV)
		rd->ev_free[rd->n_ev_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));
	if (rd->child == C_UNBINDING) {
		child_unbind_try(rd);
		return;
	}
	if (rd->gone_pending) {
		send_gone(rd);
		return;
	}
	/* catch the client up, but not with half of a report */
	if (rd->behind && !rd->in_report)
		flush(rd);
}

/* ---- the library's hooks ------------------------------------------------------ */

static void
vi_queue_intr(vio_dev_t *v)
{
	vi_rdata_t *rd = RD(v);

	ev_collect(rd);
	st_collect(rd);
	if (v->broken)
		ctrl_done(rd, UDI_STAT_NOT_RESPONDING);
}

static void
vi_config_changed(vio_dev_t *v)
{
	vi_rdata_t *rd = RD(v);

	if (v->gone || v->broken)
		ctrl_done(rd, UDI_STAT_NOT_RESPONDING);
	if (v->gone)
		send_gone(rd);
}

static void
vi_running(vio_dev_t *v)
{
	vio_vq_publish(v, &v->vq[VI_Q_EVENT]);
}

static void cf_next(vio_dev_t *v, udi_status_t st);

/* the configuration, one select at a time: size, then the union */
static void
cf_read(vi_rdata_t *rd)
{
	udi_ubit8_t w[2];

	w[0] = cf_sel[rd->cf_i][0];
	w[1] = cf_sel[rd->cf_i][1];
	(void)vio_cfg_xfer(&rd->v, VI_CFG_SELECT, w, 2, VI_CFG_SIZE, 1,
			   &rd->cf_size, cf_next);
}

static void cf_got(vio_dev_t *v, udi_status_t st);

static void
cf_next(vio_dev_t *v, udi_status_t st)
{
	vi_rdata_t *rd = RD(v);
	udi_ubit8_t w[2], n = cf_sel[rd->cf_i][2];

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	udi_memset(rd->cfg, 0, sizeof rd->cfg);
	if (rd->cf_size == 0) {		/* not there */
		cf_got(v, UDI_OK);
		return;
	}
	if (n > rd->cf_size)
		n = rd->cf_size;
	w[0] = cf_sel[rd->cf_i][0];
	w[1] = cf_sel[rd->cf_i][1];
	(void)vio_cfg_xfer(v, VI_CFG_SELECT, w, 2, VI_CFG_U, n, rd->cfg,
			   cf_got);
}

static void
range_got(vi_rdata_t *rd, int a)
{
	rd->abs_min[a] = (udi_sbit32_t)vio_le32(rd->cfg);
	rd->abs_max[a] = (udi_sbit32_t)vio_le32(rd->cfg + 4);
}

/* two axes that the device has, with a range */
static udi_boolean_t
has_axes(vi_rdata_t *rd, unsigned code, int a)
{
	return bit(rd->absbits, code) && bit(rd->absbits, code + 1) &&
	       rd->abs_max[a] > rd->abs_min[a] &&
	       rd->abs_max[a + 1] > rd->abs_min[a + 1];
}

static void
cf_got(vio_dev_t *v, udi_status_t st)
{
	vi_rdata_t *rd = RD(v);
	unsigned c;
	udi_ubit8_t s;

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	switch (rd->cf_i) {
	case CF_NAME:
		udi_memcpy(rd->name, rd->cfg, 40);
		rd->name[40] = 0;
		break;
	case CF_DEVIDS:
		rd->vendor = vio_le16(rd->cfg + 2);
		rd->product = vio_le16(rd->cfg + 4);
		rd->version = vio_le16(rd->cfg + 6);
		break;
	case CF_KEY:
		udi_memcpy(rd->keybits, rd->cfg, sizeof rd->keybits);
		break;
	case CF_REL:
		rd->relbits = rd->cfg[0];	/* REL_X 0 .. REL_HWHEEL 6 */
		rd->rel_wheel = (rd->cfg[1] & 1) != 0;	/* REL_WHEEL 8 */
		break;
	case CF_ABS:
		udi_memcpy(rd->absbits, rd->cfg, sizeof rd->absbits);
		break;
	case CF_LED:
		rd->ledbits = rd->cfg[0];
		break;
	case CF_ABSX:
	case CF_ABSY:
		range_got(rd, AX_X + rd->cf_i - CF_ABSX);
		break;
	case CF_PROP:
		for (c = 0; c < sizeof prop_map / sizeof prop_map[0]; c++)
			if (bit(rd->cfg, c))
				rd->props |= prop_map[c];
		break;
	case CF_SLOT:
		rd->slot_max = (udi_sbit32_t)vio_le32(rd->cfg + 4);
		break;
	case CF_MTX:
	case CF_MTY:
		range_got(rd, AX_MT + rd->cf_i - CF_MTX);
		break;
	}
	if (++rd->cf_i < CF_N) {
		cf_read(rd);
		return;
	}
	/* what it is */
	for (c = 1; c < sizeof key2hid; c++)
		if (key2hid[c] != 0 && bit(rd->keybits, c))
			break;
	if (c < sizeof key2hid)
		rd->kinds |= UDI_X_INPUT_KIND_KEYBOARD;
	if ((rd->relbits & 3) == 3)
		rd->kinds |= UDI_X_INPUT_KIND_POINTER;
	if (rd->rel_wheel || (rd->relbits & (1U << REL_HWHEEL)))
		rd->kinds |= UDI_X_INPUT_KIND_WHEEL;
	/* protocol B only: without slots and tracking ids nobody says which
	 * contact is which */
	if (has_axes(rd, ABS_MT_POSITION_X, AX_MT) && rd->slot_max >= 0 &&
	    bit(rd->absbits, ABS_MT_SLOT) &&
	    bit(rd->absbits, ABS_MT_TRACKING_ID)) {
		rd->kinds |= UDI_X_INPUT_KIND_TOUCH;
		rd->n_slots = (udi_ubit8_t)(rd->slot_max < VI_MAX_SLOTS ?
					    rd->slot_max + 1 : VI_MAX_SLOTS);
		for (c = 0; c < VI_MAX_SLOTS; c++)
			rd->contact[c].id = rd->contact[c].seen_id = -1;
	} else if (has_axes(rd, ABS_X, AX_X))
		rd->kinds |= UDI_X_INPUT_KIND_ABSOLUTE;
	if (rd->props == 0)		/* the device does not say */
		rd->props = (udi_ubit16_t)
			((rd->kinds & (UDI_X_INPUT_KIND_ABSOLUTE |
				       UDI_X_INPUT_KIND_TOUCH)) ?
			 UDI_X_INPUT_PROP_DIRECT :
			 (rd->kinds & UDI_X_INPUT_KIND_POINTER) ?
			 UDI_X_INPUT_PROP_POINTER : 0);
	for (c = 0; c < VI_NBTN; c++)
		if (bit(rd->keybits, BTN_LEFT + c))
			rd->n_buttons = (udi_ubit8_t)(c + 1);
	rd->leds = (udi_ubit8_t)(rd->ledbits & 0x1F);
	s = rd->kinds;
	udi_debug_printf("vioinput: \"%s\" %04x:%04x\n", rd->name,
			 (unsigned)rd->vendor, (unsigned)rd->product);
	udi_debug_printf("vioinput: %s%s%s%s%s, %d buttons, leds 0x%02x\n",
			 s & UDI_X_INPUT_KIND_KEYBOARD ? " keyboard" : "",
			 s & UDI_X_INPUT_KIND_POINTER ? " pointer" : "",
			 s & UDI_X_INPUT_KIND_WHEEL ? " wheel" : "",
			 s & UDI_X_INPUT_KIND_ABSOLUTE ? " absolute" : "",
			 s & UDI_X_INPUT_KIND_TOUCH ? " touch" : "",
			 (int)rd->n_buttons, (unsigned)rd->leds);
	if (rd->kinds & UDI_X_INPUT_KIND_ABSOLUTE)
		udi_debug_printf("vioinput: X %d..%d, Y %d..%d\n",
				 (int)rd->abs_min[0], (int)rd->abs_max[0],
				 (int)rd->abs_min[1], (int)rd->abs_max[1]);
	if (rd->n_slots != 0)
		udi_debug_printf("vioinput: %d contacts, slots 0..%d, "
				 "X %d..%d, Y %d..%d\n", (int)rd->n_slots,
				 (int)rd->slot_max,
				 (int)rd->abs_min[AX_MT],
				 (int)rd->abs_max[AX_MT],
				 (int)rd->abs_min[AX_MT + 1],
				 (int)rd->abs_max[AX_MT + 1]);
	/* (the device may have a smaller queue than we asked for) */
	for (s = 0; s < VI_NEV_BUF && s < v->vq[VI_Q_EVENT].size; s++)
		ev_post(rd, s);
	vio_start_done(v, UDI_OK);
}

static void
vi_page_got(vio_dev_t *v, udi_status_t st)
{
	vi_rdata_t *rd = RD(v);

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	rd->have_page = TRUE;
	rd->cf_i = 0;
	cf_read(rd);
}

static void
vi_start(vio_dev_t *v)
{
	vio_pages_alloc(v, &RD(v)->pg, 1, vi_page_got);
}

static void
vi_release(vio_dev_t *v)
{
	vi_rdata_t *rd = RD(v);

	if (rd->have_page)
		vio_pages_free(&rd->pg, 1);
	rd->have_page = FALSE;
	udi_debug_printf("vioinput: released (%u events, %u batches, %u "
			 "drops)\n", (unsigned)rd->n_events,
			 (unsigned)rd->n_batches, (unsigned)rd->n_drops);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_INPUT, "vioinput",
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	2, { VI_NEV_BUF, 16, 0 },
	VI_OPS_INTR, VI_CB_INTR_ATTACH, VI_CB_INTR_EVENT, VI_CB_INTR_DETACH,
	VI_CB_GCB,
	vi_start, vi_running, vi_queue_intr, vi_config_changed, vi_release
};

/* ---- enumeration and management ---------------------------------------------- */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t val)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, val);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
vi_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vi_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->v.running || rd->v.gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attr32(a++, "input_kinds", rd->kinds);
		attr32(a++, "virtio_vendor_id", rd->vendor);
		attr32(a++, "virtio_product_id", rd->product);
		attr_str(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VI_OPS_INPUT);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;	/* one device: nothing new comes */
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
vi_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
vi_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	vi_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->devmgmt_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("vioinput: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	if (rd->child != C_NONE) {
		rd->devmgmt_wait = cb;	/* the client's unbind first */
		return;
	}
	vio_teardown(&rd->v, cb);
}

static void
vi_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------- */

static udi_mgmt_ops_t vi_mgmt_ops = {
	vi_usage_ind,
	vi_enumerate_req,
	vi_devmgmt_req,
	vi_final_cleanup_req
};

static udi_x_input_provider_ops_t vi_input_ops = {
	vi_in_channel_event_ind,
	vi_in_bind_req,
	vi_in_unbind_req,
	vi_in_ctrl_req,
	vi_in_event_res
};

static udi_ubit8_t vi_flags[8] = { 0 };

static udi_primary_init_t vi_primary_init = {
	&vi_mgmt_ops,
	vi_flags,
	0,
	VI_N_ATTR,
	sizeof (vi_rdata_t),
	0,
	0
};

static udi_ops_init_t vi_ops_init_list[] = {
	{ VI_OPS_DEV, VI_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vi_flags },
	{ VI_OPS_INPUT, VI_META_INPUT, UDI_X_INPUT_PROVIDER_OPS_NUM,
	  sizeof (vi_chan_t), (udi_ops_vector_t *)&vi_input_ops, vi_flags },
	{ VI_OPS_INTR, VI_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, vi_flags },
	{ 0 }
};

static udi_cb_init_t vi_cb_init_list[] = {
	{ VI_CB_BUS_BIND, VI_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ VI_CB_INTR_ATTACH, VI_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ VI_CB_INTR_EVENT, VI_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ VI_CB_INTR_DETACH, VI_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ VI_CB_EVENT, VI_META_INPUT, UDI_X_INPUT_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t vi_gcb_init_list[] = {
	{ VI_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&vi_primary_init,
	NULL,
	vi_ops_init_list,
	vi_cb_init_list,
	vi_gcb_init_list,
	NULL
};
