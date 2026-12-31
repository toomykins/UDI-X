/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_integrator_timer/timer.c -- UDI driver for a counter/timer of the
 * Arm Integrator/CP. A child of the platform bus and a udi_gio provider with
 * the operations of ../common/timer/timer_gio.h. See PROVENANCE.md. One region,
 * strict C90.
 *
 * The counter has 32 bits, counts down and can start again or stop by itself.
 * The interrupt handler clears the flag and the region counts. The environment
 * hands an interrupt to the region before the completion of a register access
 * that came after it, but one that came after the access can be earlier too.
 * So START has two steps. The first stops the counter, and an interrupt during
 * it belongs to the run before. The second lets it go, and an interrupt during
 * it belongs to the new one. What READ finds flagged is not counted yet, unless
 * an interrupt arrives during the READ, which is then repeated.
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
#define R_LOAD		0x00	/* the period. A write also loads the counter */
#define R_VALUE		0x04
#define R_CTRL		0x08
#define  CTRL_ONESHOT	0x01
#define  CTRL_32BIT	0x02
#define  CTRL_IE	0x20
#define  CTRL_PERIODIC	0x40	/* start again from R_LOAD, not from the top */
#define  CTRL_EN	0x80
#define  CTRL_RSVD	0x10	/* reads as zero */
#define R_INTCLR	0x0C
#define R_RIS		0x10
#define R_MIS		0x14
#define REG_SIZE	0x18

/* A shorter period would leave no time for anything but its interrupts. */
#define SHORTEST_PER_S	100000UL	/* 10 us */
#define CLOCK_MIN	100000UL
#define CLOCK_MAX	1000000000UL
#define NS_PER_S	1000000000UL
#define LONGEST		0xFFFFFFFFUL
#define TEST_PATTERN	0x5AA5

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	load;		/* L_START */
	udi_ubit32_t	control;	/* L_GO */
	udi_ubit32_t	value;		/* L_READ */
	udi_ubit32_t	flag;
} mem_t;
#define M_LOAD		0
#define M_CONTROL	4
#define M_VALUE		8
#define M_FLAG		12

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
/* CPU register <- memory, memory <- CPU register. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_START		1
#define L_STOP		2
#define L_READ		3
#define L_PROBE		4
#define L_GO		5
#define READ_TRIES	4

/* The bus may read all ones where nothing answers. */
#define CHECK	IN(R0, R_CTRL), ANDI(R0, CTRL_RSVD), SKIPZ(R0), ENDI(1)
#define STOP	OUTI(R_CTRL, 0), OUTI(R_INTCLR, 1)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_START),
	CHECK, STOP,
	LOAD(R1, M_LOAD), OUT(R1, R_LOAD),
	ENDI(0),

	LABEL(L_GO),
	CHECK,
	LOAD(R1, M_CONTROL), OUT(R1, R_CTRL),
	ENDI(0),

	LABEL(L_STOP),
	CHECK, STOP,
	ENDI(0),

	/* If the flag is set the second value comes after the expiry, if not the
	 * first came before it. */
	LABEL(L_READ),
	CHECK,
	IN(R2, R_VALUE), IN(R1, R_RIS),
	SKIPZ(R1), IN(R2, R_VALUE),
	STORE(M_FLAG, R1), STORE(M_VALUE, R2),
	ENDI(0),

	/* There is no identification. */
	LABEL(L_PROBE),
	CHECK, STOP,
	OUTI(R_LOAD, TEST_PATTERN), IN(R1, R_LOAD),
	{ UDI_PIO_XOR + R1, B4, R3 },
	OUTI(R_LOAD, 0),
	SKIPZ(R1), ENDI(1),
	ENDI(0)
};

/* Interrupt preprocessing: clear the flag, if it is ours. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_MIS),
	{ UDI_PIO_ADD_IMM + R0, B4, 0xFFFF },		/* exactly 1 */
	SKIPZ(R0), BR(9),
	OUTI(R_INTCLR, 1),
	ENDI(1),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, intr_list, NELEM(intr_list), sizeof (mem_t)
};

/* ---- state ------------------------------------------------------------------- */

enum { NOTHING, PROBE, START, GO, STOPPING, READ, QUIET };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_events_t	e;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	int		io;
	udi_ubit32_t	mode;
	udi_ubit32_t	new_mode;	/* of the START that runs */
	udi_ubit32_t	period;		/* in ticks */
	udi_ubit32_t	expired;
	udi_ubit32_t	seen;		/* expired, when READ began */
	udi_ubit32_t	tries;		/* of READ, left */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];
} rdata_t;

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	rd->io = what;
	plat_dev_io(&rd->d, label);
}

static void
read_counter(rdata_t *rd)
{
	rd->seen = rd->expired;
	rd->tries--;
	io(rd, READ, L_READ);
}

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

/* The ticks in a time, or 0 if they are too many. */
static udi_ubit32_t
to_ticks(const rdata_t *rd, udi_ubit32_t s, udi_ubit32_t ns)
{
	udi_ubit32_t whole, part;

	if (s > LONGEST / rd->d.clock)
		return 0;
	whole = s * rd->d.clock;
	part = scale(ns, rd->d.clock, NS_PER_S);
	return part > LONGEST - whole ? 0 : whole + part;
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
	udi_ubit32_t s = ticks / rd->d.clock;
	udi_ubit32_t ns = scale(ticks % rd->d.clock, NS_PER_S, rd->d.clock);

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
	return (rd->d.clock + SHORTEST_PER_S - 1) / SHORTEST_PER_S;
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
	mem_t *mem = rd->d.mem;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need;
	udi_ubit32_t mode = params->offset_hi, ns, ticks;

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
	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		put_time(rd, rd->bytes, shortest(rd));
		put_time(rd, rd->bytes + 8, LONGEST);
		gio_events_reply(rd, rd->bytes, TIMER_GIO_LIMITS_SIZE, rd->d.path);
		return;
	case TIMER_GIO_OP_START:
		udi_buf_read(cb->data_buf, 0, TIMER_GIO_START_SIZE, rd->bytes);
		ns = get32(rd->bytes + 4);
		ticks = ns < NS_PER_S ? to_ticks(rd, get32(rd->bytes), ns) : 0;
		if (ticks < shortest(rd)) {
			gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		mem->load = ticks;
		mem->control = CTRL_EN | CTRL_PERIODIC | CTRL_IE | CTRL_32BIT |
			(mode == TIMER_GIO_ONCE ? CTRL_ONESHOT : 0);
		rd->new_mode = mode;
		io(rd, START, L_START);
		return;
	case TIMER_GIO_OP_STOP:
		rd->mode = TIMER_GIO_STOPPED;
		io(rd, STOPPING, L_STOP);
		return;
	default:
		rd->tries = READ_TRIES;
		read_counter(rd);
	}
}

static void
have_read(rdata_t *rd)
{
	const mem_t *mem = rd->d.mem;
	udi_ubit32_t mode = rd->mode, expired = rd->expired, ticks = 0;

	if (mode != TIMER_GIO_STOPPED && mem->flag != 0) {
		expired++;		/* the interrupt is still to come */
		if (mode == TIMER_GIO_ONCE)
			mode = TIMER_GIO_STOPPED;
	}
	if (mode != TIMER_GIO_STOPPED && mem->value <= rd->period)
		ticks = rd->period - mem->value;
	put32(rd->bytes, mode);
	put32(rd->bytes + 4, expired);
	put_time(rd, rd->bytes + 8, ticks);
	put_time(rd, rd->bytes + 16, rd->period);
	gio_events_reply(rd, rd->bytes, TIMER_GIO_READ_SIZE, rd->d.path);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	const mem_t *mem = d->mem;
	int was = rd->io;

	rd->io = NOTHING;
	if (st != UDI_OK || result != 0)
		st = UDI_STAT_HW_PROBLEM;
	switch (was) {
	case PROBE:
		if (st != UDI_OK)
			udi_debug_printf("udi_integrator_timer: no timer here\n");
		rd->g.open = st == UDI_OK;
		plat_dev_bound(d, st == UDI_OK ? UDI_OK : UDI_STAT_CANNOT_BIND);
		return;
	case START:
		rd->mode = st == UDI_OK ? rd->new_mode : TIMER_GIO_STOPPED;
		rd->period = st == UDI_OK ? mem->load : 0;
		rd->expired = 0;
		if (st == UDI_OK) {
			io(rd, GO, L_GO);
			return;
		}
		break;
	case GO:
		if (st != UDI_OK)
			rd->mode = TIMER_GIO_STOPPED;
		break;
	case READ:
		if (st == UDI_OK && rd->expired != rd->seen && rd->tries != 0) {
			read_counter(rd);
			return;
		}
		if (st == UDI_OK) {
			have_read(rd);
			return;
		}
		break;
	case QUIET:
		rd->period = rd->expired = 0;
		gio_events_stopped(rd);
		return;
	default:
		break;
	}
	gio_children_done(&rd->g, st);
	gio_events_settle(rd);
}

/* The client leaves. */
void
gio_events_quiet(void *rdata)
{
	rdata_t *rd = rdata;

	rd->mode = TIMER_GIO_STOPPED;
	io(rd, QUIET, L_STOP);
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	(void)result;
	if (rd->mode == TIMER_GIO_STOPPED || rd->io == START)
		return;
	rd->expired++;
	if (rd->mode == TIMER_GIO_ONCE)
		rd->mode = TIMER_GIO_STOPPED;	/* and so has the counter */
	gio_events_send(&rd->e, 0);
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
	rd->g.open = FALSE;
	plat_dev_release(&rd->d, cb);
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
