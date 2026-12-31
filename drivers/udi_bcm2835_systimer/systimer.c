/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_bcm2835_systimer/systimer.c -- UDI driver for the system timer
 * of the BCM2835 and its successors, a udi_gio provider with the operations of
 * timer_gio.h and systimer_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * The hardware is a counter of 1 MHz that never stops and four compare
 * registers. One sets its status bit, and with that its interrupt, when the
 * low half of the counter arrives at its value. It cannot be switched off, and
 * a value that is set too late is missed for a whole turn of the counter, 71
 * minutes. So whenever this driver sets one it looks at the counter afterwards.
 *
 * An interrupt only makes the driver look. What has expired follows from the
 * counter. A repeating timer is set again for a whole number of periods after
 * its start, so that it does not drift.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_PLATFORM_VERSION	0x091
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/gio/gio_events.h"
#include "../common/timer/timer_gio.h"
#include "systimer_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GIO_EVENT	5
#define CB_GCB		6

/* registers, 32 bits */
#define R_STATUS	0x00		/* a bit for each compare register, 1 clears it */
#define  STATUS_ALL	0x0F
#define R_COUNT		0x04
#define R_COUNT_HI	0x08
#define R_COMPARE(n)	(0x0C + 4 * (n))
#define REG_SIZE	0x1C

/* The firmware on the graphics processor uses compare registers 0 and 2. */
#define TIMERS		2
#define COMPARE(t)	(2 * (t) + 1)	/* also its status bit and interrupt */
#define INTERRUPTS	4		/* of the device */

#define CLOCK		1000000UL
#define NS_PER_TICK	1000
#define NS_PER_S	1000000000UL
#define SHORTEST	10UL
#define LONGEST		0x7FFFFFFFUL	/* half a turn, to tell early from late */

#define EVENT_CBS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
enum {
	W_COMPARE, W_BIT,		/* in: a compare register and its status bit */
	W_VALUE,			/* in, for L_SET. For L_START the period */
	W_START,			/* out: the counter at the start */
	W_NOW, W_NOW_HI,		/* out: the counter */
	N_WORDS
};

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ADD(r, s)	{ UDI_PIO_ADD + (r), B4, (s) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SUB(r, s)	{ UDI_PIO_SUB + (r), B4, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }	/* clears bits 16 to 31 */
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* The same with the register's offset in a CPU register */
#define OUTX(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_PROBE		1
#define L_START		2	/* set it to the counter + W_VALUE */
#define L_SET		3	/* set it to W_VALUE */
#define L_STOP		4
#define L_COUNT		5

/* The bus may read all ones where nothing answers. */
#define CHECK	IN(R0, R_STATUS), SHR(R0, 4), SKIPZ(R0), ENDI(1)
/* The status bit is cleared after the new value is set. If that has arrived
 * already, the driver finds out from the counter, which is read last. */
#define SET	LOAD(R2, W_COMPARE), OUTX(R1, R2), \
		LOAD(R2, W_BIT), OUT(R2, R_STATUS), \
		IN(R0, R_COUNT), STORE(W_NOW, R0)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	CHECK,
	IN(R0, R_COUNT), DELAY(10), IN(R1, R_COUNT),
	XOR(R0, R1), SKIPNZ(R0), ENDI(1),
	ENDI(0),

	LABEL(L_START),
	CHECK,
	IN(R0, R_COUNT), STORE(W_START, R0),
	LOAD(R1, W_VALUE), ADD(R1, R0), SET,
	ENDI(0),

	LABEL(L_SET),
	CHECK,
	LOAD(R1, W_VALUE), SET,
	ENDI(0),

	/* The value that is furthest away is the one that has just passed. */
	LABEL(L_STOP),
	CHECK,
	IN(R1, R_COUNT), ADDI(R1, 0xFFFF), SET,
	ENDI(0),

	/* If the high half changed, the low one is read again and fits. */
	LABEL(L_COUNT),
	CHECK,
	IN(R1, R_COUNT_HI), IN(R0, R_COUNT), IN(R3, R_COUNT_HI),
	XOR(R1, R3), SKIPZ(R1), IN(R0, R_COUNT),
	STORE(W_NOW, R0), STORE(W_NOW_HI, R3),
	ENDI(0)
};

/* Interrupt preprocessing for one compare register: clear its status bit if it
 * is set. The other bits are somebody else's. */
#define INTR_LIST(n) { \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */ \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	IN(R0, R_STATUS), \
	MOV(R1, R0), SHR(R1, 4), SKIPZ(R1), BR(9),	/* absent */ \
	ANDI(R0, 1 << (n)), SKIPNZ(R0), BR(9), \
	OUT(R0, R_STATUS), \
	ENDI(1), \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0) \
}
static udi_pio_trans_t intr_list0[] = INTR_LIST(COMPARE(0));
static udi_pio_trans_t intr_list1[] = INTR_LIST(COMPARE(1));
static udi_pio_trans_t *const intr_list[TIMERS] = { intr_list0, intr_list1 };

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_SURVEY, IO_REQUEST, IO_SET, IO_LOOK, IO_QUIET };

typedef struct {
	udi_ubit32_t	mode;
	udi_ubit32_t	period;		/* in ticks, 0: none yet */
	udi_ubit32_t	base;		/* the counter at the last expiry */
	udi_ubit32_t	expired;
	udi_boolean_t	set_due;	/* the compare register has to be set */
	udi_ubit32_t	ahead;		/* so many periods after base */

	udi_channel_t	channel;	/* of its interrupt */
	udi_boolean_t	attached;
	udi_ubit8_t	n_event_cbs;
} unit_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit8_t	attr[4];
	udi_ubit32_t	step;		/* of bind and unbind: the timer */

	gio_children_t	g;
	gio_events_t	e;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;

	unit_t		unit[TIMERS];
	int		io;
	udi_ubit32_t	io_unit;
	udi_boolean_t	look_due;	/* an interrupt came */
	udi_index_t	label;		/* what the request has to run, 0: nothing */
	udi_boolean_t	request_next;	/* the request may go first */
	udi_boolean_t	quiet;		/* the client leaves */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];

	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

static void next(rdata_t *rd);

/* ---- times ----------------------------------------------------------------------- */

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8 | (udi_ubit32_t)p[2] << 16 |
		(udi_ubit32_t)p[3] << 24;
}

static void
put_time(udi_ubit8_t *p, udi_ubit32_t ticks)
{
	put32(p, ticks / CLOCK);
	put32(p + 4, ticks % CLOCK * NS_PER_TICK);
}

/* The nearest number of ticks, or 0 if the driver cannot do it. */
static udi_ubit32_t
to_ticks(udi_ubit32_t s, udi_ubit32_t ns)
{
	udi_ubit32_t ticks;

	if (ns >= NS_PER_S || s > LONGEST / CLOCK)
		return 0;
	ticks = s * CLOCK + (ns + NS_PER_TICK / 2) / NS_PER_TICK;
	return ticks < SHORTEST || ticks > LONGEST ? 0 : ticks;
}

/* ---- the engine ------------------------------------------------------------------ */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label, udi_ubit32_t unit)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	rd->io_unit = unit;
	rd->mem[W_COMPARE] = R_COMPARE(COMPARE(unit));
	rd->mem[W_BIT] = 1UL << COMPARE(unit);
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

/* The counter was at now. */
static void
advance(rdata_t *rd, udi_ubit32_t now)
{
	udi_ubit32_t i, n;
	unit_t *u;

	for (i = 0; i < TIMERS; i++) {
		u = &rd->unit[i];
		if (u->mode == TIMER_GIO_STOPPED || now - u->base < u->period)
			continue;
		if (u->mode == TIMER_GIO_ONCE) {
			u->expired = 1;
			u->mode = TIMER_GIO_STOPPED;
		} else {
			n = (now - u->base) / u->period;
			u->expired += n;
			u->base += n * u->period;
			u->ahead = 1;
			u->set_due = TRUE;
		}
		gio_events_send(&rd->e, (udi_ubit8_t)i);
	}
}

/* The compare register was set to value, and then the counter was at now. */
static void
was_set(rdata_t *rd, udi_ubit32_t now)
{
	unit_t *u = &rd->unit[rd->io_unit];
	udi_ubit32_t ahead = u->ahead;

	if (u->mode != TIMER_GIO_REPEAT || now - u->base < ahead * u->period)
		return;
	/* Too late. Leave more time, but never more than half a turn. */
	advance(rd, now);
	u->ahead = ahead < LONGEST / u->period / 2 ? 2 * ahead : ahead;
	u->set_due = TRUE;
}

/* Like gio_children_reply(), which does not tell gio_events when it has ended. */
static void
replied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	rd->g.req->data_buf = buf;
	gio_children_done(&rd->g, UDI_OK);
	gio_events_settle(rd);
}

static void
reply(rdata_t *rd, udi_size_t size)
{
	/* may call back before it returns: nothing after this */
	udi_buf_write(replied, UDI_GCB(rd->g.req), rd->bytes, size, rd->g.req->data_buf,
		      0, size, rd->path);
}

/* The registers have done their part of the current request. */
static void
served(rdata_t *rd, udi_status_t st, udi_ubit16_t result)
{
	const udi_gio_rw_params_t *params = rd->g.req->tr_params;
	unit_t *u = &rd->unit[params->offset_lo];	/* 0 for COUNTER */
	udi_ubit32_t now = rd->mem[W_NOW];

	if (st != UDI_OK || result != 0) {
		if (rd->g.req->op == TIMER_GIO_OP_START)
			u->period = u->expired = 0;
		gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (rd->g.req->op) {
	case TIMER_GIO_OP_START:
		u->expired = 0;
		u->mode = params->offset_hi;
		u->period = rd->mem[W_VALUE];
		u->base = rd->mem[W_START];
		u->ahead = 1;
		advance(rd, now);		/* perhaps it was slow */
		gio_children_done(&rd->g, UDI_OK);
		return;
	case TIMER_GIO_OP_STOP:
		advance(rd, now);		/* up to the stop */
		u->mode = TIMER_GIO_STOPPED;
		u->set_due = FALSE;
		gio_children_done(&rd->g, UDI_OK);
		return;
	case TIMER_GIO_OP_READ:
		advance(rd, now);
		put32(rd->bytes, u->mode);
		put32(rd->bytes + 4, u->expired);
		put_time(rd->bytes + 8, u->mode == TIMER_GIO_STOPPED ? 0 : now - u->base);
		put_time(rd->bytes + 16, u->period);
		reply(rd, TIMER_GIO_READ_SIZE);
		return;
	default:
		put32(rd->bytes, now);
		put32(rd->bytes + 4, rd->mem[W_NOW_HI]);
		reply(rd, SYSTIMER_GIO_COUNTER_SIZE);
		return;
	}
}

static void bind_done(rdata_t *rd, const char *problem, udi_status_t st);
static void survey(rdata_t *rd);
static void leave_bus(rdata_t *rd);

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;
	udi_boolean_t ok = st == UDI_OK && result == 0;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		rd->step = 0;
		if (ok)
			survey(rd);
		else
			bind_done(rd, "no counter", UDI_STAT_CANNOT_BIND);
		return;
	case IO_SURVEY:
		rd->step++;
		if (ok)
			survey(rd);
		else
			bind_done(rd, "no compare register", UDI_STAT_CANNOT_BIND);
		return;
	case IO_REQUEST:
		served(rd, st, result);
		gio_events_settle(rd);
		break;
	case IO_SET:
		if (ok)
			was_set(rd, rd->mem[W_NOW]);
		else				/* gone: do not try for ever */
			rd->unit[rd->io_unit].mode = TIMER_GIO_STOPPED;
		break;
	case IO_LOOK:
		if (ok)
			advance(rd, rd->mem[W_NOW]);
		break;
	default:				/* IO_QUIET */
		if (rd->io_unit + 1 < TIMERS) {
			io(rd, IO_QUIET, L_STOP, rd->io_unit + 1);
			return;
		}
		gio_events_stopped(rd);
		break;
	}
	next(rd);
}

/* Look for work whenever something has ended. A request does not wait for more
 * than one other thing, however short the periods are. */
static void
next(rdata_t *rd)
{
	udi_ubit32_t i;
	udi_index_t label = rd->label;

	if (rd->io != IO_NONE)
		return;
	if (rd->unbind != NULL) {		/* no client is left */
		leave_bus(rd);
		return;
	}
	if (rd->quiet) {
		rd->quiet = FALSE;
		io(rd, IO_QUIET, L_STOP, 0);
		return;
	}
	if (label == 0 || !rd->request_next) {
		rd->request_next = TRUE;
		if (rd->look_due) {
			rd->look_due = FALSE;
			io(rd, IO_LOOK, L_COUNT, 0);
			return;
		}
		for (i = 0; i < TIMERS; i++)
			if (rd->unit[i].set_due) {
				rd->unit[i].set_due = FALSE;
				rd->mem[W_VALUE] = rd->unit[i].base +
					rd->unit[i].ahead * rd->unit[i].period;
				io(rd, IO_SET, L_SET, i);
				return;
			}
	}
	if (label == 0)
		return;
	rd->label = 0;
	rd->request_next = FALSE;
	i = ((const udi_gio_rw_params_t *)rd->g.req->tr_params)->offset_lo;
	if (label == L_START) {
		rd->mem[W_VALUE] = to_ticks(get32(rd->bytes), get32(rd->bytes + 4));
		rd->unit[i].mode = TIMER_GIO_STOPPED;	/* until it has started */
		rd->unit[i].set_due = FALSE;
	}
	io(rd, IO_REQUEST, label, i);
}

/* ---- requests ----------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

gio_events_t *
gio_events_of(void *rdata)
{
	return &((rdata_t *)rdata)->e;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need;
	udi_ubit32_t mode = params->offset_hi;
	udi_ubit32_t timers = cb->op == SYSTIMER_GIO_OP_COUNTER ? 1 : TIMERS;
	udi_index_t label = L_COUNT;

	if (gio_events_refuse(&rd->e, &rd->g))
		return;
	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		need = TIMER_GIO_LIMITS_SIZE;
		break;
	case TIMER_GIO_OP_START:
		need = TIMER_GIO_START_SIZE;
		label = L_START;
		break;
	case TIMER_GIO_OP_STOP:
		need = 0;
		label = L_STOP;
		break;
	case TIMER_GIO_OP_READ:
		need = TIMER_GIO_READ_SIZE;
		break;
	case SYSTIMER_GIO_OP_COUNTER:
		need = SYSTIMER_GIO_COUNTER_SIZE;
		break;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (params->offset_lo >= timers || size != need ||
	    (label == L_START ?
	     mode != TIMER_GIO_ONCE && mode != TIMER_GIO_REPEAT : mode != 0)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op == TIMER_GIO_OP_LIMITS) {
		put_time(rd->bytes, SHORTEST);
		put_time(rd->bytes + 8, LONGEST);
		reply(rd, TIMER_GIO_LIMITS_SIZE);
		return;
	}
	if (label == L_START) {
		udi_buf_read(cb->data_buf, 0, TIMER_GIO_START_SIZE, rd->bytes);
		if (to_ticks(get32(rd->bytes), get32(rd->bytes + 4)) == 0) {
			gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
	}
	rd->label = label;
	next(rd);
}

/* The client leaves. */
void
gio_events_quiet(void *rdata)
{
	rdata_t *rd = rdata;
	udi_ubit32_t i;

	for (i = 0; i < TIMERS; i++) {
		rd->unit[i].mode = TIMER_GIO_STOPPED;
		rd->unit[i].set_due = FALSE;
		rd->unit[i].period = rd->unit[i].expired = 0;
	}
	rd->quiet = TRUE;
	next(rd);
}

/* ---- interrupts ------------------------------------------------------------------------ */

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
	udi_intr_event_rdy(cb);
	if (!rd->g.open)
		return;
	rd->look_due = TRUE;
	next(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("bcm2835_systimer: bind failed: %s\n", problem);
	rd->g.open = st == UDI_OK;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < TIMERS; i++)
		rd->unit[i].channel = UDI_NULL_CHANNEL;
	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = TIMERS;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->e.cb_idx = CB_GIO_EVENT;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	io(rd, IO_PROBE, L_PROBE, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, N_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) != CLOCK)
		bind_done(rd, "not a clock of 1 MHz", UDI_STAT_CANNOT_BIND);
	else
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < REG_SIZE)
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
	else
		udi_instance_attr_get(got_clock, gcb, UDI_X_PLAT_A_CLOCK_FREQUENCY, 0,
				      rd->attr, sizeof rd->attr);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(rd->attr) < INTERRUPTS)
		bind_done(rd, "too few interrupts", UDI_STAT_CANNOT_BIND);
	else
		udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr,
				      sizeof rd->attr);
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
	rd->bus_gcb = UDI_GCB(cb);
	udi_instance_attr_get(got_nirq, rd->bus_gcb, UDI_X_PLAT_A_NIRQ, 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	unit_t *u = &rd->unit[rd->step];

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++u->n_event_cbs < EVENT_CBS)
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, u->channel);
	else
		io(rd, IO_SURVEY, L_STOP, rd->step);	/* and the next one */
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
	rd->unit[rd->step].attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->unit[rd->step].channel);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = (udi_index_t)COMPARE(rd->step);
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->unit[rd->step].channel = channel;
	udi_cb_alloc(got_attach_cb, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	/* The bridge spawns its end with the number of the interrupt. */
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel,
			  (udi_index_t)COMPARE(rd->step), OPS_INTR, rd);
}

/* Attach the interrupt of the next timer, and then stop that timer, which
 * somebody may have left running. */
static void
survey(rdata_t *rd)
{
	if (rd->step < TIMERS)
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REG_SIZE,
			    intr_list[rd->step], NELEM(intr_list0),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else
		bind_done(rd, NULL, UDI_OK);
}

/* ---- unbind ---------------------------------------------------------------------------- */

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)COMPARE(rd->step);
	udi_intr_detach_req(d);
}

/* The timers are stopped. The counter runs on, as it always does. */
static void
leave_bus(rdata_t *rd)
{
	for (rd->step = 0; rd->step < TIMERS; rd->step++)
		if (rd->unit[rd->step].attached) {
			udi_cb_alloc(got_detach_cb, rd->bus_gcb, CB_INTR_DETACH,
				     rd->bus_gcb->channel);
			return;
		}
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->unit[rd->step].attached = FALSE;
	leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	udi_ubit32_t i;

	/* The environment closes only bind channels by itself. */
	for (i = 0; i < TIMERS; i++)
		if (rd->unit[i].channel != UDI_NULL_CHANNEL)
			udi_channel_close(rd->unit[i].channel);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("bcm2835_systimer: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enumerated = FALSE;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->g.open || rd->enumerated) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	rd->enumerated = TRUE;
	a = gio_children_string(a, "gio_type", TIMER_GIO_TYPE);
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child is gone by now, which has stopped the timers. */
	rd->g.open = FALSE;
	rd->unbind = cb;
	next(rd);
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
static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_EVENTS_OPS(OPS_GIO, META_GIO, op_flags),
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 8, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
