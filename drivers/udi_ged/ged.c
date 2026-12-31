/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ged/ged.c -- UDI driver for QEMU's ACPI Generic Event Device
 * "acpi-ged": the power button and hot-plug events, memory slots, power-off and
 * reset of its boards without the usual ACPI hardware (x86 microvm, Arm and
 * LoongArch virt). Two udi_gio children (ged_gio.h). See PROVENANCE.md. One
 * region, strict C90.
 *
 * ACPI leaves this device to AML code, which the board supplies. The driver does
 * here what that code does.
 *
 * Reading the event selector clears it, and nothing else shows an event. So
 * only one place reads it while the interrupt is attached, the interrupt
 * preprocessing, and what it returns is kept until a client has taken it.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../udi_syscon_power/syscon_power_gio.h"
#include "ged_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2
#define CB_GIO_EVENT	3
#define CB_INTR_ATTACH	4
#define CB_INTR_EVENT	5
#define CB_INTR_DETACH	6

#define INTR_CBS	4
#define WAIT_MS		1000		/* for the machine to stop */

/* The event selector, 32 bits. A read clears it. */
#define SELECTOR	0x00
#define SELECTOR_SIZE	4
#define EVENTS		16		/* bits that can have an event */

/* Sleep control of ACPI 4.8.3.7, and the reset register: a byte each */
#define SLEEP_CONTROL	0x00
#define  SLEEP_S5	(5 << 2 | 0x20)	/* the boards' type for S5, SLP_EN */
#define SLEEP_STATUS	0x01
#define  WAKE_STATUS	0x80		/* writing 1 clears it */
#define RESET		0x02
#define  RESET_VALUE	0x42
#define SLEEP_SIZE	3

/* Memory hot-plug. All but SLOT is about the selected slot. */
#define SLOT		0x00		/* write: select */
#define SLOT_EVENT	0x04		/* write: _OST's arguments */
#define SLOT_STATUS	0x08
#define SLOT_ADDR	0x00		/* read: 64 bits each */
#define SLOT_SIZE	0x08
#define SLOT_NODE	0x10
#define SLOT_FLAGS	0x14		/* a byte */
#define  FLAG_USED	0x01
#define  FLAG_INSERTED	0x02		/* writing 1 clears these two */
#define  FLAG_REMOVE	0x04
#define  FLAG_EJECT	0x08		/* write */
#define MEMORY_SIZE	24

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_SLOT		0
#define S_FLAGS		1		/* L_SEEN: what to write */
#define S_EVENT		1		/* L_STATUS */
#define S_STATUS	2
#define S_READ		0		/* L_SLOT and L_SELECTOR: what was read */
#define S_WORDS		(GED_GIO_SLOT_SIZE / 4)

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg, w)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (w), (reg) }
#define OUT(r, reg, w)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (w), (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
#define READ(w, reg)	IN(R0, reg, B4), STORE(S_READ + (w), R0)
/* R0 <- whether the selected slot is used */
#define USED		IMM(R0, 0), IN(R0, SLOT_FLAGS, B1), { UDI_PIO_AND_IMM + R0, B2, FLAG_USED }

static udi_pio_trans_t selector_list[] = {
	READ(0, SELECTOR),
	ENDI(0)
};

#define L_OFF		1
#define L_RESET		2

static udi_pio_trans_t sleep_list[] = {
	/* As ACPI asks, forget the last wake-up first. */
	LABEL(L_OFF),
	IMM(R0, WAKE_STATUS), OUT(R0, SLEEP_STATUS, B1),
	IMM(R0, SLEEP_S5), OUT(R0, SLEEP_CONTROL, B1),
	ENDI(0),
	LABEL(L_RESET),
	IMM(R0, RESET_VALUE), OUT(R0, RESET, B1),
	ENDI(0)
};

#define L_SLOT		1
#define L_SEEN		2
#define L_STATUS	3
#define L_EJECT		4
#define  EMPTY		1		/* results of L_EJECT */
#define  STUCK		2

/* Each list selects its slot, so that requests can follow one another. */
static udi_pio_trans_t memory_list[] = {
	LABEL(L_SLOT),
	LOAD(R0, S_SLOT), OUT(R0, SLOT, B4),
	READ(0, SLOT_ADDR), READ(1, SLOT_ADDR + 4),
	READ(2, SLOT_SIZE), READ(3, SLOT_SIZE + 4),
	READ(4, SLOT_NODE),
	IMM(R0, 0), IN(R0, SLOT_FLAGS, B1), STORE(S_READ + 5, R0),
	ENDI(0),

	LABEL(L_SEEN),
	LOAD(R0, S_SLOT), OUT(R0, SLOT, B4),
	LOAD(R0, S_FLAGS), OUT(R0, SLOT_FLAGS, B1),
	ENDI(0),

	LABEL(L_STATUS),
	LOAD(R0, S_SLOT), OUT(R0, SLOT, B4),
	LOAD(R0, S_EVENT), OUT(R0, SLOT_EVENT, B4),
	LOAD(R0, S_STATUS), OUT(R0, SLOT_STATUS, B4),
	ENDI(0),

	LABEL(L_EJECT),
	LOAD(R0, S_SLOT), OUT(R0, SLOT, B4),
	USED, SKIPNZ(R0), ENDI(EMPTY),
	IMM(R0, FLAG_EJECT), OUT(R0, SLOT_FLAGS, B1),
	USED, SKIPZ(R0), ENDI(STUCK),
	ENDI(0)
};

/* Leave the interrupt's result in scratch byte 0 and end without an event. */
#define NO_EVENT(result) \
	IMM(R0, (result)), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0)
/* Read the selector into R0. If it is 0, or has bits that no event has because
 * nothing answers, go to a label. If not, end with an event. */
#define TAKE_EVENTS(none) \
	IN(R0, SELECTOR, B4), \
	SKIPNZ(R0), BR(none), \
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 }, \
	{ UDI_PIO_SHIFT_RIGHT + R1, B4, EVENTS }, \
	SKIPZ(R1), BR(none), \
	{ UDI_PIO_END, B2, R0 }

/* Interrupt preprocessing. The device pulses its line, so an event can be
 * without one: if it came before the interrupt was attached, or while the
 * bridge had no control block left. Label 0, which arms the interrupt, takes
 * those. Labels 2 and 3 therefore leave the selector alone: the
 * bridge drops what they return, and arms the interrupt again later. */
static udi_pio_trans_t intr_list[] = {
	TAKE_EVENTS(8),
	LABEL(1),
	TAKE_EVENTS(9),
	LABEL(2), LABEL(3), LABEL(8),
	NO_EVENT(UDI_INTR_NO_EVENT),
	LABEL(9),
	NO_EVENT(UDI_INTR_UNCLAIMED)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

#define CHILD_EVENTS	0
#define CHILD_POWER	1		/* only with sleep registers */

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t	nreg;
	udi_ubit8_t	set;			/* the one being looked at */
	udi_ubit8_t	sleep_set, memory_set;	/* 0: the board has none */
	udi_pio_handle_t selector;
	udi_pio_handle_t sleep;
	udi_pio_handle_t memory;
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cbs;
	udi_ubit32_t	n_intr;
	udi_boolean_t	running;
	udi_ubit32_t	next_child;		/* of the enumeration */
	udi_mgmt_cb_t	*unbind;

	udi_boolean_t	bound[2];		/* by CHILD_* */

	/* CHILD_EVENTS */
	udi_ubit16_t	events;			/* a bit for each to report */
	udi_ubit8_t	last;			/* the last one reported */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_ubit32_t	busy;			/* requests in the environment */
	udi_gio_bind_cb_t *events_unbind;	/* waits for them and the event */

	/* CHILD_POWER */
	udi_gio_xfer_cb_t *power;		/* the request */
	udi_boolean_t	waiting;		/* its timer runs */
	udi_gio_bind_cb_t *power_unbind;	/* waits for its transaction */
} rdata_t;

/* ---- events ------------------------------------------------------------------------ */

static void
send_event(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;
	udi_ubit8_t i, code;

	if (cb == NULL || !rd->bound[CHILD_EVENTS])
		return;
	/* In turn, so that a frequent one does not hide the others. */
	for (i = 1; i <= EVENTS; i++) {
		code = (udi_ubit8_t)((rd->last + i) % EVENTS);
		if (rd->events >> code & 1) {
			rd->events &= (udi_ubit16_t)~(1U << code);
			rd->last = code;
			rd->event_cb = NULL;
			cb->event_code = code;
			udi_gio_event_ind(cb);
			return;
		}
	}
}

static void
finish_events_unbind(rdata_t *rd)
{
	udi_gio_bind_cb_t *cb = rd->events_unbind;

	if (cb == NULL || rd->busy != 0 || rd->event_cb == NULL)
		return;
	rd->events_unbind = NULL;
	udi_cb_free(UDI_GCB(rd->event_cb));
	rd->event_cb = NULL;
	udi_gio_unbind_ack(cb);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->event_cb = cb;
	send_event(rd);
	finish_events_unbind(rd);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->n_intr++;
	rd->events |= cb->intr_result;
	udi_intr_event_rdy(cb);
	send_event(rd);
}

/* ---- memory slots -------------------------------------------------------------- */

/* The last thing done with a request. Nothing may follow it. */
static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	rd->busy--;
	finish_events_unbind(rd);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	cb->data_buf = buf;
	answer(cb, UDI_OK);
}

static void
memory_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	udi_ubit32_t *s = gcb->scratch;
	udi_ubit8_t *bytes = (udi_ubit8_t *)(s + S_WORDS);
	udi_ubit8_t i;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		answer(cb, st == UDI_OK && result == EMPTY ? UDI_STAT_INVALID_STATE :
							     UDI_STAT_HW_PROBLEM);
		return;
	}
	if (cb->op != GED_GIO_OP_SLOT) {
		answer(cb, UDI_OK);
		return;
	}
	s[S_READ + 5] &= FLAG_USED | FLAG_INSERTED | FLAG_REMOVE;
	for (i = 0; i < GED_GIO_SLOT_SIZE; i++)
		bytes[i] = (udi_ubit8_t)(s[S_READ + i / 4] >> (i % 4 * 8));
	udi_buf_write(copied, gcb, bytes, GED_GIO_SLOT_SIZE, cb->data_buf, 0,
		      GED_GIO_SLOT_SIZE, UDI_NULL_BUF_PATH);
}

/* Turn a request into a trans list and its scratch words. */
static udi_status_t
prepare(rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_index_t *label)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t arg = params->offset_hi;

	switch (cb->op) {
	case GED_GIO_OP_SLOT:
		*label = L_SLOT;
		break;
	case GED_GIO_OP_SEEN:
		*label = L_SEEN;
		break;
	case GED_GIO_OP_STATUS:
		*label = L_STATUS;
		break;
	case GED_GIO_OP_EJECT:
		*label = L_EJECT;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (rd->memory_set == 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (len != (cb->op == GED_GIO_OP_SLOT ? GED_GIO_SLOT_SIZE : 0))
		return UDI_STAT_NOT_UNDERSTOOD;
	s[S_SLOT] = params->offset_lo;
	if (cb->op == GED_GIO_OP_STATUS) {
		s[S_EVENT] = arg >> 16;
		s[S_STATUS] = arg & 0xFFFF;
	} else if (cb->op == GED_GIO_OP_SEEN) {
		if (arg != GED_GIO_SLOT_INSERTED && arg != GED_GIO_SLOT_REMOVE)
			return UDI_STAT_NOT_UNDERSTOOD;
		s[S_FLAGS] = arg == GED_GIO_SLOT_INSERTED ? FLAG_INSERTED : FLAG_REMOVE;
	} else if (arg != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

/* ---- power ----------------------------------------------------------------------- */

static void
power_answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->power;

	rd->power = NULL;
	rd->waiting = FALSE;
	udi_gio_xfer_nak(cb, st);
}

static void
time_up(udi_cb_t *gcb)
{
	power_answer(((chan_t *)gcb->context)->rdata, UDI_STAT_NOT_RESPONDING);
}

static void
power_written(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_bind_cb_t *unbind = rd->power_unbind;
	udi_time_t t;

	(void)buf;
	(void)result;
	if (unbind != NULL) {
		rd->power_unbind = NULL;
		power_answer(rd, UDI_STAT_TERMINATED);
		udi_gio_unbind_ack(unbind);
		return;
	}
	if (st != UDI_OK) {
		power_answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	/* If it worked, nobody is there when the time is up. */
	t.seconds = WAIT_MS / 1000;
	t.nanoseconds = WAIT_MS % 1000 * 1000000UL;
	rd->waiting = TRUE;
	udi_timer_start(time_up, gcb, t);
}

static void
power_req(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_status_t st = UDI_OK;

	if (cb->op != POWER_GIO_OP_OFF && cb->op != POWER_GIO_OP_RESET)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (params->offset_lo != 0 || params->offset_hi != 0 ||
		 (cb->data_buf != NULL && cb->data_buf->buf_size != 0))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (rd->power != NULL)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->power = cb;
	udi_pio_trans(power_written, UDI_GCB(cb), rd->sleep,
		      cb->op == POWER_GIO_OP_OFF ? L_OFF : L_RESET, NULL, NULL);
}

/* ---- udi_gio provider ------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	rd->bound[CHILD_EVENTS] = TRUE;
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 0, 0, UDI_OK);
	send_event(rd);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;

	/* The environment has one channel for each child it was told of. */
	if (!rd->running || rd->bound[chan->child_ID]) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (chan->child_ID == CHILD_EVENTS) {
		udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
		return;
	}
	rd->bound[CHILD_POWER] = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;

	rd->bound[chan->child_ID] = FALSE;
	if (chan->child_ID == CHILD_EVENTS) {
		rd->events_unbind = cb;
		finish_events_unbind(rd);
		return;
	}
	if (rd->power != NULL && !rd->waiting) {
		rd->power_unbind = cb;		/* power_written() ends both */
		return;
	}
	if (rd->power != NULL) {
		udi_timer_cancel(UDI_GCB(rd->power));
		power_answer(rd, UDI_STAT_TERMINATED);
	}
	udi_gio_unbind_ack(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	chan_t *chan = UDI_GCB(cb)->context;
	rdata_t *rd = chan->rdata;
	udi_index_t label = 0;
	udi_status_t st;

	if (!rd->bound[chan->child_ID]) {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		return;
	}
	if (chan->child_ID == CHILD_POWER) {
		power_req(rd, cb);
		return;
	}
	st = prepare(rd, cb, &label);
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->busy++;
	udi_pio_trans(memory_done, UDI_GCB(cb), rd->memory, label, NULL, NULL);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_ged: bind failed: %s\n", problem);
	else
		udi_debug_printf("udi_ged: events%s%s\n",
				 rd->memory_set != 0 ? ", memory slots" : "",
				 rd->sleep_set != 0 ? ", power" : "");
	rd->running = st == UDI_OK;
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
	rd->selector = rd->sleep = rd->memory = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_cbs < INTR_CBS)
		udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
	else
		bind_done(rd, NULL, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK)
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_done(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_intr_cb, UDI_GCB(rd->bus_cb), CB_INTR_EVENT, rd->intr_channel);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = INTR_CBS;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach_cb, gcb, CB_INTR_ATTACH, gcb->channel);
}

/* Nothing identifies the device. The selector can only show that nothing is
 * there, and events from before the bind, which must not get lost. */
static void
selector_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK || s[S_READ] >> EVENTS != 0) {
		bind_done(rd, "no event selector", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->events = (udi_ubit16_t)s[S_READ];
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void map_next(rdata_t *rd, udi_cb_t *gcb);

static void
mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	if (UDI_HANDLE_IS_NULL(rd->selector, udi_pio_handle_t))
		rd->selector = h;
	else if (UDI_HANDLE_IS_NULL(rd->intr_regs, udi_pio_handle_t))
		rd->intr_regs = h;
	else if (rd->sleep_set != 0 && UDI_HANDLE_IS_NULL(rd->sleep, udi_pio_handle_t))
		rd->sleep = h;
	else
		rd->memory = h;
	map_next(rd, gcb);
}

/* One handle for each list. The order is that in mapped(). */
static void
map_next(rdata_t *rd, udi_cb_t *gcb)
{
	const udi_ubit16_t attributes = UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER;

	if (UDI_HANDLE_IS_NULL(rd->selector, udi_pio_handle_t))
		udi_pio_map(mapped, gcb, 0, 0, SELECTOR_SIZE, selector_list,
			    NELEM(selector_list), attributes, 0, 0);
	else if (UDI_HANDLE_IS_NULL(rd->intr_regs, udi_pio_handle_t))
		udi_pio_map(mapped, gcb, 0, 0, SELECTOR_SIZE, intr_list,
			    NELEM(intr_list), attributes, 0, 0);
	else if (rd->sleep_set != 0 && UDI_HANDLE_IS_NULL(rd->sleep, udi_pio_handle_t))
		udi_pio_map(mapped, gcb, rd->sleep_set, 0, SLEEP_SIZE, sleep_list,
			    NELEM(sleep_list), attributes, 0, 0);
	else if (rd->memory_set != 0 && UDI_HANDLE_IS_NULL(rd->memory, udi_pio_handle_t))
		udi_pio_map(mapped, gcb, rd->memory_set, 0, MEMORY_SIZE, memory_list,
			    NELEM(memory_list), attributes, 0, 0);
	else
		udi_pio_trans(selector_read, gcb, rd->selector, 0, NULL, NULL);
}

static const char *const size_names[UDI_X_PLAT_MAX_REG] = {
	"plat_reg0_size", "plat_reg1_size", "plat_reg2_size", "plat_reg3_size",
	"plat_reg4_size", "plat_reg5_size"
};

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t size = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;

	(void)length;
	if (rd->set == 0) {
		if (size < SELECTOR_SIZE) {
			bind_done(rd, "no event selector", UDI_STAT_CANNOT_BIND);
			return;
		}
	} else if (size == SLEEP_SIZE && rd->sleep_set == 0)
		rd->sleep_set = rd->set;
	else if (size == MEMORY_SIZE && rd->memory_set == 0)
		rd->memory_set = rd->set;
	rd->set++;
	if (rd->set < rd->nreg && rd->set < UDI_X_PLAT_MAX_REG)
		udi_instance_attr_get(got_size, gcb, size_names[rd->set], 0, rd->attr,
				      sizeof rd->attr);
	else
		map_next(rd, gcb);
}

static void
got_nreg(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type != UDI_ATTR_UBIT32) {
		rd->sleep_set = 1;	/* not the platform bus, so it is microvm */
		map_next(rd, gcb);
		return;
	}
	rd->nreg = UDI_ATTR32_GET(rd->attr);
	udi_instance_attr_get(got_size, gcb, size_names[0], 0, rd->attr, sizeof rd->attr);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);	/* no DMA */
	rd->bus_cb = cb;
	udi_instance_attr_get(got_nreg, UDI_GCB(cb), UDI_X_PLAT_A_NREG, 0, rd->attr,
			      sizeof rd->attr);
}

/* ---- unbind ---------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->selector);
	udi_pio_unmap(rd->sleep);
	udi_pio_unmap(rd->memory);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_ged: unbound after %u interrupts\n", (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_bus_unbind_req(rd->bus_cb);
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
string_attr(udi_instance_attr_list_t *a, const char *name, const char *value)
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
	udi_ubit32_t child;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->next_child = CHILD_EVENTS;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	child = rd->next_child;
	if (!rd->running || child > (rd->sleep_set != 0 ? CHILD_POWER : CHILD_EVENTS)) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	rd->next_child++;
	string_attr(&cb->attr_list[0], "gio_type",
		    child == CHILD_EVENTS ? GED_GIO_TYPE : POWER_GIO_TYPE);
	string_attr(&cb->attr_list[1], "address_locator", child == CHILD_EVENTS ? "0" : "1");
	cb->attr_valid_length = 2;
	cb->child_ID = child;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The children were unbound before. */
	rd->unbind = cb;
	rd->running = FALSE;
	if (rd->intr_attached)
		udi_cb_alloc(got_detach_cb, UDI_GCB(rd->bus_cb), CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
	else
		udi_bus_unbind_req(rd->bus_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	gio_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
/* The second entry gives the clients' requests their scratch space. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, S_WORDS * 4 + GED_GIO_SLOT_SIZE,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 4, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
