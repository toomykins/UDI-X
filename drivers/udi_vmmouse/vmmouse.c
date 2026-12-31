/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vmmouse/vmmouse.c -- UDI driver for the absolute pointer behind
 * VMware's backdoor port (QEMU: vmport and vmmouse), a udi_x_input provider.
 * Facts about the device are from QEMU's and Linux's sources, see
 * PROVENANCE.md. One region, strict C90.
 *
 * The device is a queue of 32-bit words. The host puts four in it for each
 * movement, button or wheel step: flags and buttons, X, Y, wheel. Commands go
 * through the CPU's registers, so the bridge has to offer regcall.h.
 *
 * The device has no interrupt of its own. It makes the PS/2 mouse send a
 * meaningless packet instead, and that interrupt belongs to the driver of the
 * keyboard controller. This driver polls. It takes no more packets than it has
 * event control blocks: the rest waits in the device, so a slow client loses
 * nothing until the device's queue is full.
 *
 * While the device is enabled, QEMU takes buttons and positions away from the
 * PS/2 mouse. It is therefore enabled only while a client is bound.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_INPUT_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_input.h>
#include "regcall.h"

#define META_BUS	1
#define META_INPUT	2

#define OPS_BUS		1
#define OPS_INPUT	2

#define CB_BUS_BIND	1
#define CB_EVENT	2
#define CB_GCB		3

/* ---- the device --------------------------------------------------------------- */

#define MAGIC		0x564D5868UL	/* in EAX of every call */

/* commands, in ECX */
#define CMD_VERSION	10
#define CMD_DATA	39		/* EBX words, at most 6, to EAX, EBX, ... */
#define CMD_STATUS	40		/* error << 16 | words in the queue */
#define CMD_CONTROL	41		/* EBX is one of these: */
#define CTL_ENABLE	0x45414552UL	/* also queues VERSION_ID */
#define CTL_DISABLE	0x000000F5UL
#define CTL_ABSOLUTE	0x53424152UL

#define VERSION_ID	0x3442554AUL
#define ERROR		0xFFFF		/* disabled, or a bad request */

#define PACKET		4		/* words */
#define P_RELATIVE	0x00010000UL
#define P_LEFT		0x20
#define P_RIGHT		0x10
#define P_MIDDLE	0x08

#define QUEUE		256		/* packets. More are lost. */

/* ---- PIO ------------------------------------------------------------------------ */

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define IMM32(r, v)	{ UDI_PIO_LOAD_IMM + (r), B4, (udi_ubit16_t)((v) & 0xFFFF) }, \
			{ UDI_PIO_LOAD_IMM + (r), B4, (udi_ubit16_t)((v) >> 16) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (udi_ubit16_t)(v) }
#define MINUS1		0xFFFF
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIP_IF_0(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIP_UNLESS_0(r) { UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* 32 bits between register r and the word of mem that register a points to */
#define LOAD(r, a)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (a), B4, (r) }
#define SAVE(r, a)	{ UDI_PIO_STORE + UDI_PIO_MEM + (a), B4, (r) }
#define SAVE_AT(r, i)	IMM(R6, 4 * (i)), SAVE(r, R6)

/* One call. EBX is loaded before. R0 is lost. */
#define CALL(cmd)	IMM32(R0, MAGIC), OUT(R0, REGCALL_EAX), \
			IMM(R0, cmd), OUT(R0, REGCALL_ECX), \
			OUT(R0, REGCALL_CALL)
#define CONTROL(what)	IMM32(R0, what), OUT(R0, REGCALL_EBX), CALL(CMD_CONTROL)
#define STATUS(r)	CALL(CMD_STATUS), IN(r, REGCALL_EAX)
#define KEEP(reg)	IN(R1, reg), SAVE(R1, R7), ADD(R7, 4)

/* words of mem */
#define M_LIMIT		0		/* for L_POLL: packets wanted */
#define M_STATUS	0		/* the last status */
#define M_VERSION	1
#define M_TYPE		2		/* L_PROBE */
#define M_ENABLED	2		/* L_ENABLE: the status after it */
#define M_PACKETS	4
#define MAX_PACKETS	8		/* in one list */
#define M_WORDS		(M_PACKETS + PACKET * MAX_PACKETS)

/* labels */
#define L_PROBE		0		/* the start of the list */
#define L_ENABLE	1		/* ends with 1 if there is a version word */
#define L_DISABLE	2
#define L_POLL		3		/* ends with the number of packets */

static udi_pio_trans_t call_list[] = {
	IMM(R0, 0), OUT(R0, REGCALL_EBX),
	CALL(CMD_VERSION),
	IN(R1, REGCALL_EAX), SAVE_AT(R1, M_STATUS),
	IN(R1, REGCALL_EBX), SAVE_AT(R1, M_VERSION),
	IN(R1, REGCALL_ECX), SAVE_AT(R1, M_TYPE),
	{ UDI_PIO_END_IMM, B2, 0 },

	/* The version word goes to the end of the queue, and QEMU does not
	 * empty the queue when the device is disabled. Do that here, with a
	 * limit in case the count never falls. */
	LABEL(L_ENABLE),
	CONTROL(CTL_DISABLE),
	IMM(R5, QUEUE + PACKET),
	LABEL(10),
	STATUS(R1), AND(R1, 0xFFFF),
	SKIP_UNLESS_0(R1), BR(11),
	MOV(R2, R1), SHR(R2, 2),
	IMM(R3, PACKET),
	SKIP_UNLESS_0(R2), IMM(R3, 1),
	OUT(R3, REGCALL_EBX), CALL(CMD_DATA),
	ADD(R5, MINUS1),
	SKIP_IF_0(R5), BR(10),
	LABEL(11),
	CONTROL(CTL_ENABLE),
	STATUS(R1), SAVE_AT(R1, M_STATUS),
	AND(R1, 0xFFFF),
	SKIP_UNLESS_0(R1), BR(12),
	IMM(R0, 1), OUT(R0, REGCALL_EBX), CALL(CMD_DATA),
	IN(R1, REGCALL_EAX), SAVE_AT(R1, M_VERSION),
	CONTROL(CTL_ABSOLUTE),
	STATUS(R1), SAVE_AT(R1, M_ENABLED),
	{ UDI_PIO_END_IMM, B2, 1 },
	LABEL(12),
	{ UDI_PIO_END_IMM, B2, 0 },

	LABEL(L_DISABLE),
	CONTROL(CTL_DISABLE),
	{ UDI_PIO_END_IMM, B2, 0 },

	/* Asking for more words than there are is an error, so look first. The
	 * last status always comes after the last packet. */
	LABEL(L_POLL),
	IMM(R6, 4 * M_LIMIT), LOAD(R5, R6),
	IMM(R4, 0),
	IMM(R7, 4 * M_PACKETS),
	LABEL(20),
	STATUS(R1), SAVE_AT(R1, M_STATUS),
	SKIP_UNLESS_0(R5), BR(21),		/* as many as wanted */
	MOV(R2, R1), SHR(R2, 16),
	IMM(R3, ERROR), { UDI_PIO_XOR + R2, B4, R3 },
	SKIP_UNLESS_0(R2), BR(21),		/* error */
	MOV(R2, R1), AND(R2, 0xFFFF),
	SKIP_UNLESS_0(R2), BR(21),		/* empty */
	AND(R2, PACKET - 1),
	SKIP_IF_0(R2), BR(21),			/* no whole packets */
	IMM(R0, PACKET), OUT(R0, REGCALL_EBX), CALL(CMD_DATA),
	KEEP(REGCALL_EAX), KEEP(REGCALL_EBX), KEEP(REGCALL_ECX), KEEP(REGCALL_EDX),
	ADD(R4, 1),
	ADD(R5, MINUS1),
	BR(20),
	LABEL(21),
	{ UDI_PIO_END, B2, R4 }
};

/* ---- state ------------------------------------------------------------------------ */

#define N_EVENTS	MAX_PACKETS	/* event control blocks, one for a packet */
#define KINDS		(UDI_X_INPUT_KIND_ABSOLUTE | UDI_X_INPUT_KIND_WHEEL)
#define N_BUTTONS	3

#define MS		1000000UL	/* in ns */
#define POLL_MS		10
#define MORE_MS		1		/* there was more than fits one list */
#define RETRY_MS	500		/* the device did not start */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

enum { C_NONE, C_OPENING, C_BOUND, C_CLOSING };

/* Both are cleared by the next packet. */
#define T_ERROR		1
#define T_START		2

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t pio;
	udi_ubit32_t	*mem;
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_boolean_t	running;	/* bound, and the device was seen */
	udi_ubit16_t	version;

	/* the device: one trans list at a time */
	udi_boolean_t	io_busy;
	udi_index_t	list;		/* which one runs */
	udi_boolean_t	on;		/* it may be enabled */
	udi_boolean_t	ready;		/* it is, and answered well */
	udi_boolean_t	due;		/* time to poll */
	udi_boolean_t	timer_on;
	udi_ubit8_t	told;		/* T_*: messages not to repeat */

	/* the client */
	int		child;		/* C_* */
	udi_x_input_bind_cb_t *child_cb; /* bind or unbind to answer */
	udi_x_input_event_cb_t *ev_free[N_EVENTS];
	int		n_ev, n_ev_free;
	udi_ubit16_t	frame_seq;

	/* the pointer, and what the client knows of it */
	udi_sbit32_t	pos[2], seen_pos[2];
	udi_boolean_t	pos_valid, seen_valid;
	udi_ubit8_t	btn, seen_btn;	/* bit n: button n + 1 */
	udi_ubit8_t	flags;		/* for the next batch */
	int		drop_in;	/* packets left before a gap, or 0 */

	/* management */
	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*suspend, *unbind; /* to answer */
} rdata_t;

static void next(rdata_t *rd);

/* ---- reports ------------------------------------------------------------------------ */

static void
put_event(udi_x_input_event_cb_t *cb, udi_ubit16_t page, udi_ubit16_t usage,
	  udi_ubit8_t flags, udi_sbit32_t value)
{
	udi_x_input_event_t *e = &cb->ev[cb->count++];

	e->page = page;
	e->usage = usage;
	e->flags = flags;
	e->slot = 0;
	e->reserved[0] = e->reserved[1] = 0;
	e->value = value;
}

/* Send one frame with what the client does not know yet, if anything. */
static void
report(rdata_t *rd, udi_sbit32_t wheel)
{
	udi_x_input_event_cb_t *cb;
	udi_ubit8_t i, down, changed = (udi_ubit8_t)(rd->btn ^ rd->seen_btn);
	udi_boolean_t moved = rd->pos_valid &&
		(!rd->seen_valid || rd->pos[0] != rd->seen_pos[0] ||
		 rd->pos[1] != rd->seen_pos[1]);

	if (rd->child != C_BOUND || rd->n_ev_free == 0 ||
	    (!moved && wheel == 0 && changed == 0 && rd->flags == 0))
		return;
	cb = rd->ev_free[--rd->n_ev_free];
	cb->count = 0;
	if (moved) {
		for (i = 0; i < 2; i++)
			if (!rd->seen_valid || rd->pos[i] != rd->seen_pos[i]) {
				put_event(cb, 0x01, (udi_ubit16_t)(0x30 + i),
					  UDI_X_INPUT_ABS, rd->pos[i]);
				rd->seen_pos[i] = rd->pos[i];
			}
		rd->seen_valid = TRUE;
	}
	if (wheel != 0)
		put_event(cb, 0x01, 0x38, UDI_X_INPUT_REL, wheel);
	for (down = 0; down < 2; down++)	/* releases come first */
		for (i = 0; i < N_BUTTONS; i++)
			if ((changed >> i & 1) && (rd->btn >> i & 1) == down)
				put_event(cb, 0x09, (udi_ubit16_t)(i + 1), 0, down);
	rd->seen_btn = rd->btn;
	cb->flags = rd->flags;
	rd->flags = 0;
	cb->frame_seq = rd->frame_seq++;
	cb->ev_time.sec = cb->ev_time.nsec = 0;	/* there is no clock yet */
	udi_x_input_event_ind(cb);
}

static void
packet(rdata_t *rd, const udi_ubit32_t *p)
{
	udi_sbit32_t wheel = (udi_sbit32_t)(p[3] & 0xFF);
	int i;

	/* Relative mode is never asked for. Such a packet is from before. Its
	 * motion means nothing here, the rest does. */
	if (!(p[0] & P_RELATIVE)) {
		for (i = 0; i < 2; i++)		/* 0..FFFF to 0..7FFF */
			rd->pos[i] = p[1 + i] > 0xFFFF ? UDI_X_INPUT_ABS_MAX :
				     (udi_sbit32_t)(p[1 + i] >> 1);
		rd->pos_valid = TRUE;
	}
	rd->btn = (udi_ubit8_t)((p[0] & P_LEFT ? 1 : 0) | (p[0] & P_RIGHT ? 2 : 0) |
				(p[0] & P_MIDDLE ? 4 : 0));
	if (wheel >= 0x80)			/* it is a signed byte */
		wheel -= 0x100;
	report(rd, -wheel);			/* down is positive there */
	if (rd->drop_in != 0 && --rd->drop_in == 0) {
		rd->flags |= UDI_X_INPUT_DROPPED;
		rd->seen_valid = FALSE;		/* repeat the position */
	}
}

/* The device has forgotten everything, and the buttons may have changed. */
static void
state_lost(rdata_t *rd)
{
	rd->flags |= UDI_X_INPUT_STATE_LOST;
	rd->btn = rd->seen_btn = 0;
	rd->pos_valid = rd->seen_valid = FALSE;
	rd->drop_in = 0;
}

/* ---- the device ----------------------------------------------------------------------- */

static void bind_done(rdata_t *rd, udi_status_t st);

static void
timer_fired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->due = TRUE;
	next(rd);
}

static void
timer_start(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * MS;
	rd->timer_on = TRUE;
	udi_timer_start(timer_fired, rd->timer_gcb, t);
}

static void
timer_stop(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* The client's bind has ended. It gets the control blocks later, or never. */
static void
opened(rdata_t *rd, udi_status_t st)
{
	udi_x_input_bind_cb_t *cb = rd->child_cb;

	rd->child_cb = NULL;
	if (st != UDI_OK) {
		while (rd->n_ev_free > 0)
			udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
		rd->n_ev = 0;
		rd->child = C_NONE;
		udi_x_input_bind_ack(cb, st);
		return;
	}
	rd->child = C_BOUND;
	cb->meta_version = UDI_X_INPUT_VERSION;
	cb->max_req = 1;
	cb->n_ind = N_EVENTS;
	cb->instance_flags = 0;
	cb->kinds = KINDS;
	cb->n_buttons = N_BUTTONS;
	cb->leds = 0;
	cb->max_contacts = 0;
	cb->vendor_id = cb->product_id = 0;
	cb->version = rd->version;
	cb->bus_type = UDI_X_INPUT_BUS_LEGACY;
	cb->props = 0;
	cb->n_desc = 0;
	udi_x_input_bind_ack(cb, UDI_OK);
}

static void
enabled(rdata_t *rd, udi_boolean_t ok)
{
	rd->on = TRUE;
	rd->ready = ok;
	if (rd->bound_cb != NULL) {		/* it was only to see it work */
		if (!ok)
			udi_debug_printf("udi_vmmouse: no mouse behind the port\n");
		rd->running = ok;
		bind_done(rd, ok ? UDI_OK : UDI_STAT_CANNOT_BIND);
	} else if (rd->child == C_OPENING) {
		opened(rd, ok ? UDI_OK : UDI_STAT_NOT_RESPONDING);
	} else if (ok) {
		report(rd, 0);			/* the lost state */
	} else if (!(rd->told & T_START)) {
		rd->told |= T_START;
		udi_debug_printf("udi_vmmouse: the device does not start\n");
	}
	if (ok)
		rd->due = TRUE;
	else if (rd->child == C_BOUND)
		timer_start(rd, RETRY_MS);
}

static void
polled(rdata_t *rd, udi_status_t st, unsigned n)
{
	udi_ubit32_t status = rd->mem[M_STATUS];
	udi_ubit32_t left = status & 0xFFFF;
	unsigned i;

	rd->due = FALSE;
	if (n > MAX_PACKETS)
		n = MAX_PACKETS;
	if (st == UDI_OK && status >> 16 != ERROR && left / PACKET + n >= QUEUE) {
		/* It was full. What came since then is lost, but what is in
		 * the queue goes before that. */
		if (rd->drop_in != 0 && rd->drop_in != QUEUE)
			rd->flags |= UDI_X_INPUT_DROPPED;
		rd->drop_in = QUEUE;
	}
	for (i = 0; st == UDI_OK && i < n; i++)
		packet(rd, &rd->mem[M_PACKETS + PACKET * i]);
	if (st != UDI_OK || status >> 16 == ERROR || left % PACKET != 0) {
		if (!(rd->told & T_ERROR))
			udi_debug_printf("udi_vmmouse: device error, status %08x\n",
					 (unsigned)status);
		rd->told |= T_ERROR;
		state_lost(rd);
		rd->ready = FALSE;		/* start again */
	} else {
		if (n != 0)
			rd->told = 0;
		if (rd->flags != 0)
			report(rd, 0);
	}
	timer_start(rd, rd->ready && left != 0 ? MORE_MS : POLL_MS);
}

static void
list_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *m = rd->mem;

	(void)buf;
	rd->io_busy = FALSE;
	switch (rd->list) {
	case L_PROBE:
		/* A port that nobody decodes changes EAX only. */
		if (st != UDI_OK || m[M_VERSION] != MAGIC || m[M_STATUS] == 0xFFFFFFFFUL) {
			udi_debug_printf("udi_vmmouse: no VMware backdoor: status %x, "
					 "EAX %08x, EBX %08x\n", (unsigned)st,
					 (unsigned)m[M_STATUS], (unsigned)m[M_VERSION]);
			bind_done(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->version = (udi_ubit16_t)m[M_STATUS];
		udi_debug_printf("udi_vmmouse: backdoor version %u, product type %u\n",
				 (unsigned)m[M_STATUS], (unsigned)m[M_TYPE]);
		rd->io_busy = TRUE;
		rd->list = L_ENABLE;
		udi_pio_trans(list_done, gcb, rd->pio, L_ENABLE, NULL, rd->mem);
		return;
	case L_ENABLE:
		enabled(rd, st == UDI_OK && result != 0 && m[M_VERSION] == VERSION_ID &&
			m[M_ENABLED] >> 16 != ERROR);
		break;
	case L_DISABLE:
		rd->on = rd->ready = FALSE;
		break;
	default:
		polled(rd, st, result);
		break;
	}
	next(rd);
}

/* Do what is to be done next. Called after every change. */
static void
next(rdata_t *rd)
{
	udi_x_input_bind_cb_t *cb = rd->child_cb;
	udi_mgmt_cb_t *m;
	int n;

	if (rd->io_busy || rd->bound_cb != NULL || rd->bus_cb == NULL)
		return;
	if ((rd->child == C_OPENING || rd->child == C_BOUND) && !rd->suspended &&
	    rd->unbind == NULL) {
		/* A disable or a resume can end while in_bind_req's chain of
		 * allocations still uses the client's control block. */
		if (rd->n_ev < N_EVENTS)
			return;
		if (!rd->ready) {
			if (rd->timer_on)
				return;
			rd->list = L_ENABLE;
		} else {
			n = rd->n_ev_free;
			if (!rd->due || n == 0)
				return;
			rd->mem[M_LIMIT] = (udi_ubit32_t)n;
			rd->list = L_POLL;
		}
		rd->io_busy = TRUE;
		udi_pio_trans(list_done, rd->io_gcb, rd->pio, rd->list, NULL, rd->mem);
		return;
	}
	timer_stop(rd);
	rd->due = FALSE;
	if (rd->on) {
		rd->io_busy = TRUE;
		rd->list = L_DISABLE;
		udi_pio_trans(list_done, rd->io_gcb, rd->pio, L_DISABLE, NULL, rd->mem);
		return;
	}
	/* The device is quiet. */
	if (rd->child == C_CLOSING && rd->n_ev_free == rd->n_ev) {
		while (rd->n_ev_free > 0)
			udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
		rd->n_ev = 0;
		rd->child_cb = NULL;
		rd->child = C_NONE;
		udi_x_input_unbind_ack(cb);
	}
	if ((m = rd->suspend) != NULL) {
		rd->suspend = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
	if (rd->unbind != NULL && rd->child == C_NONE) {
		udi_bus_bind_cb_t *bus = rd->bus_cb;

		rd->bus_cb = NULL;
		udi_bus_unbind_req(bus);
	}
}

/* ---- udi_x_input provider --------------------------------------------------------------- */

static void
in_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
event_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	rd->ev_free[rd->n_ev_free++] = UDI_MCB(new_cb, udi_x_input_event_cb_t);
	if (++rd->n_ev < N_EVENTS)
		udi_cb_alloc(event_cb_got, gcb, CB_EVENT, gcb->channel);
	else
		next(rd);			/* enable the device */
}

static void
in_bind_req(udi_x_input_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || rd->child != C_NONE || rd->suspended || rd->unbind != NULL) {
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_OPENING;
	rd->child_cb = cb;
	state_lost(rd);				/* start from nothing */
	rd->flags = 0;
	rd->frame_seq = 0;
	udi_cb_alloc(event_cb_got, UDI_GCB(cb), CB_EVENT, UDI_GCB(cb)->channel);
}

static void
in_unbind_req(udi_x_input_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (rd->child != C_BOUND) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	rd->child = C_CLOSING;
	rd->child_cb = cb;
	next(rd);
}

/* No lights, no modes. */
static void
in_ctrl_req(udi_x_input_ctrl_cb_t *cb)
{
	udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void
in_event_res(udi_x_input_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (rd->n_ev_free < rd->n_ev)
		rd->ev_free[rd->n_ev_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));	/* it is not one of ours */
	if (rd->flags != 0 && rd->ready)
		report(rd, 0);
	next(rd);
}

/* ---- bind, in the order of the functions --------------------------------------------------- */

static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->pio = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
timer_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	rd->io_busy = TRUE;
	rd->list = L_PROBE;
	udi_pio_trans(list_done, rd->io_gcb, rd->pio, L_PROBE, NULL, rd->mem);
}

static void
io_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_cb_alloc(timer_cb_got, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(io_cb_got, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->pio = h;
	udi_mem_alloc(mem_got, gcb, M_WORDS * sizeof (udi_ubit32_t), UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_debug_printf("udi_vmmouse: no bus: status %x\n", (unsigned)st);
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, st);
		return;
	}
	udi_dma_constraints_free(constraints);
	rd->bus_cb = cb;
	udi_pio_map(mapped, UDI_GCB(cb), REGCALL_REGSET, 0, REGCALL_LENGTH, call_list,
		    sizeof call_list / sizeof call_list[0],
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind;

	udi_pio_unmap(rd->pio);
	udi_mem_free(rd->mem);
	udi_cb_free(rd->io_gcb);
	udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->unbind = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* The device has no interrupt. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management ------------------------------------------------------------------------------ */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
put_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "input_kinds");
		UDI_ATTR32_SET(a[0].attr_value, KINDS);
		a[0].attr_length = sizeof (udi_ubit32_t);
		a[0].attr_type = UDI_ATTR_UBIT32;
		put_string(&a[1], "identifier", "vmmouse");
		put_string(&a[2], "address_locator", "0");
		cb->attr_valid_length = 3;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_INPUT);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		if (rd->suspended)
			break;
		rd->suspended = TRUE;
		rd->suspend = cb;		/* once the device is disabled */
		next(rd);
		return;
	case UDI_DMGMT_RESUME:
		if (rd->suspended) {
			rd->suspended = FALSE;
			if (rd->child == C_BOUND)
				state_lost(rd);
			next(rd);
		}
		break;
	case UDI_DMGMT_UNBIND:
		rd->running = FALSE;
		rd->unbind = cb;
		next(rd);
		return;
	default:
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_x_input_provider_ops_t input_ops = {
	in_channel_event_ind, in_bind_req, in_unbind_req, in_ctrl_req, in_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_INPUT, META_INPUT, UDI_X_INPUT_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&input_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_EVENT, META_INPUT, UDI_X_INPUT_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
