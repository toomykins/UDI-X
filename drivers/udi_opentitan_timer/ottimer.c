/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_opentitan_timer/ottimer.c -- UDI driver for OpenTitan's timer
 * (rv_timer) with one hart and one comparator, a udi_gio provider with the
 * operations of timer_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * The hardware is a counter of 64 bits behind a prescaler, and a compare
 * register. It interrupts for as long as the counter is at or past that value,
 * so one that is set too late is not missed. The driver keeps the compare
 * register out of reach unless a timer runs.
 *
 * An interrupt only makes the driver look. What has expired follows from the
 * counter. A repeating timer is set again for a whole number of periods after
 * its start, so that it does not drift.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_events.h"
#include "../common/timer/timer_gio.h"

#define META_GIO	2
#define OPS_GIO		3
#define CB_EVENT	5

/* registers, 32 bits */
#define R_CTRL		0x004		/* 1: the counter runs */
#define R_CFG		0x100		/* 11:0 prescaler less one, 23:16 step */
#define R_COUNT		0x104
#define R_COUNT_HI	0x108
#define R_COMPARE	0x10C
#define R_COMPARE_HI	0x110
#define R_INTR_ENABLE	0x114
#define R_INTR_STATE	0x118		/* 1 clears it, once the compare register is ahead */
#define REG_SIZE	0x120

#define PRESCALE_MAX	4096UL
#define CFG_STEP	0x10000UL	/* 1 */
#define NEVER		0xFFFFFFFFUL	/* the high half */

#define NS_PER_S	1000000000UL
#define CLOCK_MIN	10000UL
#define CLOCK_MAX	1000000000UL
#define TICKS_PER_S	1000000UL	/* wanted, if the clock is that fast */
#define SHORTEST_PER_S	100000UL	/* 10 us */
#define LONGEST		0x7FFFFFFFUL	/* ticks */

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory */
enum {
	W_CFG,				/* in */
	W_COMPARE, W_COMPARE_HI,	/* in, for L_SET */
	W_NOW, W_NOW_HI,		/* out: the counter */
	W_OLD_CTRL, W_OLD_CFG,		/* L_PROBE keeps them for L_RESTORE */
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
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_PROBE		1
#define L_COUNT		2
#define L_SET		3	/* interrupt at W_COMPARE */
#define L_STOP		4
#define L_RESTORE	5

/* The driver has set CTRL to 1. */
#define CHECK	IN(R0, R_CTRL), ADDI(R0, 0xFFFF), SKIPZ(R0), ENDI(1)
/* No interrupt, and none to come. The bit is only cleared for good once the
 * compare register is ahead. */
#define QUIET	OUTI(R_INTR_ENABLE, 0), \
		IMM(R3, 0), ADDI(R3, 0xFFFF), OUT(R3, R_COMPARE_HI), \
		OUTI(R_INTR_STATE, 1)

static udi_pio_trans_t reg_list[] = {
	/* There is no identification. But most bits are reserved and 0, and the
	 * compare register keeps its value. Newer hardware has the interrupt enable
	 * where CFG is here. It reads as 0 or 1, so without a step in CFG nothing
	 * is written: that timer may be the operating system's. */
	LABEL(L_PROBE),
	IN(R0, R_CTRL), STORE(W_OLD_CTRL, R0),
	SHR(R0, 1), SKIPZ(R0), ENDI(1),
	IN(R0, R_CFG), STORE(W_OLD_CFG, R0),
	SHR(R0, 16), SKIPNZ(R0), ENDI(1), SHR(R0, 8), SKIPZ(R0), ENDI(1),
	IN(R0, R_INTR_ENABLE), SHR(R0, 1), SKIPZ(R0), ENDI(1),
	OUTI(R_INTR_ENABLE, 0),
	OUTI(R_CTRL, 0), LOAD(R0, W_CFG), OUT(R0, R_CFG), OUTI(R_CTRL, 1),
	QUIET,
	IN(R0, R_COMPARE_HI), ADDI(R0, 1), SKIPZ(R0), ENDI(1),
	OUTI(R_COMPARE, 0x5A5A), IN(R0, R_COMPARE), XOR(R0, R3),
	SKIPZ(R0), ENDI(1),
	BR(L_COUNT),

	LABEL(L_STOP),
	CHECK, QUIET,
	/* fall through */
	/* If the high half changed, the low one is read again and fits. */
	LABEL(L_COUNT),
	CHECK,
	IN(R1, R_COUNT_HI), IN(R0, R_COUNT), IN(R2, R_COUNT_HI),
	XOR(R1, R2), SKIPZ(R1), IN(R0, R_COUNT),
	STORE(W_NOW, R0), STORE(W_NOW_HI, R2),
	ENDI(0),

	/* The high half is written last, so that no value in between counts. */
	LABEL(L_SET),
	CHECK, QUIET,
	LOAD(R0, W_COMPARE), OUT(R0, R_COMPARE),
	OUTI(R_INTR_ENABLE, 1),
	LOAD(R0, W_COMPARE_HI), OUT(R0, R_COMPARE_HI),
	ENDI(0),

	LABEL(L_RESTORE),
	QUIET,
	OUTI(R_CTRL, 0), LOAD(R0, W_OLD_CFG), OUT(R0, R_CFG),
	LOAD(R0, W_OLD_CTRL), OUT(R0, R_CTRL),
	ENDI(0)
};

/* interrupt preprocessing */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_INTR_STATE), IN(R1, R_INTR_ENABLE), AND(R0, R1),
	ADDI(R0, 0xFFFF), SKIPZ(R0), BR(9),		/* exactly 1 */
	QUIET,
	ENDI(1),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, intr_list, NELEM(intr_list), N_WORDS * 4
};

/* ---- state ------------------------------------------------------------------- */

/* what runs: a list, or the wait while the counter has to move */
enum { NOTHING, PROBE, PAUSE, SECOND, REQUEST, LOOK, SET, QUIETEN, RESTORE };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_events_t	e;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	udi_ubit32_t	rate;		/* ticks per second */
	int		io;
	udi_boolean_t	look_due;	/* an interrupt came */
	udi_boolean_t	set_due;	/* the compare register has to be set */
	udi_boolean_t	request_due;
	udi_boolean_t	quiet_due;	/* the client leaves */
	udi_mgmt_cb_t	*leaving;

	udi_ubit32_t	mode;
	udi_ubit32_t	period;		/* in ticks, 0: none yet */
	udi_ubit32_t	base, base_hi;	/* the counter at the last expiry */
	udi_ubit32_t	expired;
	udi_ubit32_t	first;		/* of the bind: the counter */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];
} rdata_t;

static void next(rdata_t *rd);

/* ---- times ----------------------------------------------------------------------- */

/* a * b / c, rounded, for b and c up to 10^9 and a below c. */
static udi_ubit32_t
scale(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c)
{
	udi_ubit32_t q = 0, r = 0;
	int i;

	/* b in binary, from the top: value = 2 * value + (bit ? a : 0), kept
	 * as quotient and remainder. 2 * r + a is below 3 * 10^9. */
	for (i = 29; i >= 0; i--) {
		q <<= 1;
		r <<= 1;
		if (b >> i & 1)
			r += a;
		while (r >= c) {
			r -= c;
			q++;
		}
	}
	return r >= c - r ? q + 1 : q;
}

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
put_time(const rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t ticks)
{
	udi_ubit32_t s = ticks / rd->rate;
	udi_ubit32_t ns = scale(ticks % rd->rate, NS_PER_S, rd->rate);

	if (ns == NS_PER_S) {
		ns = 0;
		s++;
	}
	put32(p, s);
	put32(p + 4, ns);
}

static udi_ubit32_t
shortest(const rdata_t *rd)
{
	return (rd->rate + SHORTEST_PER_S - 1) / SHORTEST_PER_S;
}

/* The nearest number of ticks, or 0 if the driver cannot do it. */
static udi_ubit32_t
to_ticks(const rdata_t *rd, udi_ubit32_t s, udi_ubit32_t ns)
{
	udi_ubit32_t whole, part;

	if (ns >= NS_PER_S || s > LONGEST / rd->rate)
		return 0;
	whole = s * rd->rate;
	part = scale(ns, rd->rate, NS_PER_S);
	if (part > LONGEST - whole || whole + part < shortest(rd))
		return 0;
	return whole + part;
}

/* ---- the engine ------------------------------------------------------------------ */

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	rd->io = what;
	plat_dev_io(&rd->d, label);
}

static void
stopped(rdata_t *rd)
{
	rd->mode = TIMER_GIO_STOPPED;
	rd->look_due = rd->set_due = FALSE;
}

/* The counter has been read. */
static void
advance(rdata_t *rd)
{
	const udi_ubit32_t *mem = rd->d.mem;
	udi_ubit32_t n, ticks;

	if (rd->mode == TIMER_GIO_STOPPED || mem[W_NOW] - rd->base < rd->period)
		return;
	if (rd->mode == TIMER_GIO_ONCE) {
		rd->expired = 1;
		stopped(rd);
	} else {
		n = (mem[W_NOW] - rd->base) / rd->period;
		ticks = n * rd->period;
		rd->expired += n;
		rd->base += ticks;
		if (rd->base < ticks)
			rd->base_hi++;
		rd->set_due = TRUE;
	}
	gio_events_send(&rd->e, 0);
}

/* The registers have done their part of the current request. */
static void
served(rdata_t *rd, udi_status_t st)
{
	const udi_ubit32_t *mem = rd->d.mem;

	if (st != UDI_OK) {
		if (rd->g.req->op == TIMER_GIO_OP_START)
			rd->period = rd->expired = 0;
		gio_children_done(&rd->g, st);
		return;
	}
	switch (rd->g.req->op) {
	case TIMER_GIO_OP_START:
		rd->expired = 0;
		rd->mode = ((const udi_gio_rw_params_t *)rd->g.req->tr_params)->offset_hi;
		rd->period = to_ticks(rd, get32(rd->bytes), get32(rd->bytes + 4));
		rd->base = mem[W_NOW];
		rd->base_hi = mem[W_NOW_HI];
		rd->set_due = TRUE;
		gio_children_done(&rd->g, UDI_OK);
		return;
	case TIMER_GIO_OP_STOP:
		advance(rd);			/* up to the stop */
		stopped(rd);
		gio_children_done(&rd->g, UDI_OK);
		return;
	default:
		advance(rd);
		put32(rd->bytes, rd->mode);
		put32(rd->bytes + 4, rd->expired);
		put_time(rd, rd->bytes + 8, rd->mode == TIMER_GIO_STOPPED ? 0 :
			 mem[W_NOW] - rd->base);
		put_time(rd, rd->bytes + 16, rd->period);
		gio_events_reply(rd, rd->bytes, TIMER_GIO_READ_SIZE, rd->d.path);
		return;
	}
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	const udi_ubit32_t *mem = d->mem;
	int was = rd->io;
	udi_mgmt_cb_t *cb;

	rd->io = NOTHING;
	if (st != UDI_OK || result != 0)
		st = UDI_STAT_HW_PROBLEM;
	switch (was) {
	case PROBE:
		if (st == UDI_OK) {
			rd->first = mem[W_NOW];
			rd->io = PAUSE;
			plat_dev_wait(d, 1);
			return;
		}
		udi_debug_printf("udi_opentitan_timer: no timer here\n");
		plat_dev_bound(d, UDI_STAT_CANNOT_BIND);
		return;
	case PAUSE:
		io(rd, SECOND, L_COUNT);
		return;
	case SECOND:
		rd->g.open = st == UDI_OK && mem[W_NOW] != rd->first;
		if (!rd->g.open)
			udi_debug_printf("udi_opentitan_timer: the counter does not run\n");
		plat_dev_bound(d, rd->g.open ? UDI_OK : UDI_STAT_CANNOT_BIND);
		return;
	case REQUEST:
		served(rd, st);
		gio_events_settle(rd);
		break;
	case LOOK:
		if (st == UDI_OK) {
			/* The interrupt has switched itself off. */
			rd->set_due = rd->mode != TIMER_GIO_STOPPED;
			advance(rd);
		} else {
			stopped(rd);
		}
		break;
	case SET:
		if (st != UDI_OK)		/* gone: do not try for ever */
			stopped(rd);
		break;
	case QUIETEN:
		gio_events_stopped(rd);
		break;
	default:				/* RESTORE */
		cb = rd->leaving;
		rd->leaving = NULL;
		plat_dev_release(d, cb);
		return;
	}
	next(rd);
}

/* Look for work whenever something has ended. A new compare value comes first: the
 * hardware is waiting for it, and after it a request always gets its turn. */
static void
next(rdata_t *rd)
{
	udi_ubit32_t *mem = rd->d.mem;

	if (rd->io != NOTHING)
		return;
	if (rd->leaving != NULL) {		/* no client is left */
		rd->g.open = FALSE;
		io(rd, RESTORE, L_RESTORE);
	} else if (rd->quiet_due) {
		rd->quiet_due = FALSE;
		io(rd, QUIETEN, L_STOP);
	} else if (rd->set_due) {
		rd->set_due = FALSE;
		mem[W_COMPARE] = rd->base + rd->period;
		mem[W_COMPARE_HI] = rd->base_hi + (mem[W_COMPARE] < rd->period);
		io(rd, SET, L_SET);
	} else if (rd->request_due) {
		rd->request_due = FALSE;
		if (rd->g.req->op == TIMER_GIO_OP_START)
			stopped(rd);		/* until it has started */
		io(rd, REQUEST, rd->g.req->op == TIMER_GIO_OP_READ ? L_COUNT : L_STOP);
	} else if (rd->look_due) {
		rd->look_due = FALSE;
		io(rd, LOOK, L_COUNT);
	}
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

	if (gio_events_refuse(&rd->e, &rd->g))
		return;
	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		need = TIMER_GIO_LIMITS_SIZE;
		break;
	case TIMER_GIO_OP_START:
		need = TIMER_GIO_START_SIZE;
		break;
	case TIMER_GIO_OP_STOP:
		need = 0;
		break;
	case TIMER_GIO_OP_READ:
		need = TIMER_GIO_READ_SIZE;
		break;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (params->offset_lo != 0 || size != need ||
	    (cb->op == TIMER_GIO_OP_START ?
	     mode != TIMER_GIO_ONCE && mode != TIMER_GIO_REPEAT : mode != 0)) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op == TIMER_GIO_OP_LIMITS) {
		put_time(rd, rd->bytes, shortest(rd));
		put_time(rd, rd->bytes + 8, LONGEST);
		gio_events_reply(rd, rd->bytes, TIMER_GIO_LIMITS_SIZE, rd->d.path);
		return;
	}
	if (cb->op == TIMER_GIO_OP_START) {
		udi_buf_read(cb->data_buf, 0, TIMER_GIO_START_SIZE, rd->bytes);
		if (to_ticks(rd, get32(rd->bytes), get32(rd->bytes + 4)) == 0) {
			gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
	}
	rd->request_due = TRUE;
	next(rd);
}

/* The client leaves. */
void
gio_events_quiet(void *rdata)
{
	rdata_t *rd = rdata;

	stopped(rd);
	rd->period = rd->expired = 0;
	rd->quiet_due = TRUE;
	next(rd);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	(void)result;
	if (rd->mode == TIMER_GIO_STOPPED)
		return;
	rd->look_due = TRUE;
	next(rd);
}

/* ---- bind ------------------------------------------------------------------------- */

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	/* Without an interrupt nobody would notice an expiry. */
	return d->n_irq == 0 || d->clock < CLOCK_MIN || d->clock > CLOCK_MAX ?
		NULL : &kind;
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;
	udi_ubit32_t prescale = (d->clock + TICKS_PER_S - 1) / TICKS_PER_S;

	if (prescale > PRESCALE_MAX)
		prescale = PRESCALE_MAX;
	rd->rate = d->clock / prescale;
	((udi_ubit32_t *)d->mem)[W_CFG] = CFG_STEP | (prescale - 1);
	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->e.cb_idx = CB_EVENT;
	io(rd, PROBE, L_PROBE);
}

/* ---- management -------------------------------------------------------------------- */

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
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child is gone by now, which has stopped the timer. */
	if (!rd->g.open) {
		plat_dev_release(&rd->d, cb);
		return;
	}
	rd->leaving = cb;
	next(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	PLAT_DEV_OPS(op_flags),
	GIO_EVENTS_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	PLAT_DEV_CBS,
	{ CB_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
