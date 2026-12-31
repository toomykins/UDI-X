/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI driver for Xilinx' XPS Timer and AXI Timer. A child of the platform bus
 * and a udi_gio provider with the operations of ../common/timer/timer_gio.h.
 *
 * The core has two timers, or one, that count at the bus clock and share an
 * interrupt. They count down from the load register, and then stop or start
 * again.
 *
 * The control register is changed by reading it and writing it back, and the
 * interrupt handler has to do that, too. Both PIO handles have the same
 * serialization domain, so no list runs in the middle of another.
 *
 * The interrupt handler clears the flags, and the region counts. The environment
 * hands an interrupt to the region before the completion of a register access
 * that came after it. The count relies on that order in two places: an
 * interrupt that arrives during a START belongs to the run before it, and at
 * the end of a READ only what the hardware still flags is not counted yet.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/timer/timer_gio.h"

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
#define TIMERS		2

/* A shorter period would leave no time for anything but its interrupts. */
#define SHORTEST_PER_S	100000UL	/* 10 us */
#define CLOCK_MIN	1000000UL
#define CLOCK_MAX	1000000000UL
#define NS_PER_S	1000000000UL

/* ---- registers --------------------------------------------------------------- */

/* 32 bits each. Timer n is n * 0x10 further on. */
#define TCSR		0x00
#define  TCSR_UDT	0x0002		/* count down */
#define  TCSR_ARHT	0x0010		/* start again from TLR */
#define  TCSR_LOAD	0x0020		/* hold the counter at TLR */
#define  TCSR_ENIT	0x0040		/* interrupt */
#define  TCSR_ENT	0x0080		/* run */
#define  TCSR_TINT	0x0100		/* expired. Write 1 to clear */
#define  TCSR_RSVD_BIT	12		/* from here on zero */
#define TLR		0x04		/* a period has TLR + 2 clocks */
#define TCR		0x08
#define TIMER_SIZE	0x10

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_CONTROL	0	/* START: TCSR, */
#define S_LOAD		1	/* and TLR */
#define S_STATUS	0	/* READ: TCSR, */
#define S_COUNT		1	/* and TCR */
#define S_WIDTH		0	/* PROBE: the bits that TLR has */
#define S_TIMER		2	/* for all of these */
#define S_WORDS		3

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
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define IN(r, w, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (w), (reg) }
#define OUT(r, w, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (w), (reg) }
#define OUTI(w, reg, v)	IMM(R3, v), OUT(R3, w, reg)
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

/* A trans can start at labels 1 to 7 only. */
#define L_START		1
#define L_STOP		2
#define L_READ		3
#define L_PROBE		4
#define L_STOP_ALL	5	/* of one timer. 6: of two */
#define L_OF(l, t)	((l) + 8 + (t) * 8)	/* what they do for timer t */

/* End with 1 if reserved bits are set, as where nothing answers and the bus reads
 * all ones. */
#define CHECK(t) \
	IN(R0, B4, TCSR + (t) * TIMER_SIZE), MOV(R1, R0),		\
	{ UDI_PIO_SHIFT_RIGHT + R1, B4, TCSR_RSVD_BIT }, SKIPZ(R1), ENDI(1)
#define HALT(t)		OUTI(B4, TCSR + (t) * TIMER_SIZE, TCSR_TINT)

/* If the flag is set the second value of the counter comes after it, if not the
 * first value came before it.
 * PROBE: a register that keeps UDT and nothing else is TCSR in the right byte
 * order. */
#define LISTS(t) \
	LABEL(L_OF(L_START, t)),						\
	CHECK(t), HALT(t),						\
	LOAD(R2, S_LOAD), OUT(R2, B4, TLR + (t) * TIMER_SIZE),		\
	OUTI(B4, TCSR + (t) * TIMER_SIZE, TCSR_UDT | TCSR_LOAD),	\
	LOAD(R1, S_CONTROL), OUT(R1, B4, TCSR + (t) * TIMER_SIZE),	\
	ENDI(0),							\
									\
	LABEL(L_OF(L_STOP, t)),						\
	CHECK(t), HALT(t),						\
	ENDI(0),							\
									\
	LABEL(L_OF(L_READ, t)),						\
	IN(R2, B4, TCR + (t) * TIMER_SIZE),				\
	CHECK(t),							\
	MOV(R1, R0), ANDI(R1, TCSR_TINT),				\
	SKIPZ(R1), IN(R2, B4, TCR + (t) * TIMER_SIZE),			\
	STORE(S_STATUS, R0), STORE(S_COUNT, R2),			\
	ENDI(0),							\
									\
	LABEL(L_OF(L_PROBE, t)),						\
	CHECK(t), HALT(t),						\
	OUTI(B4, TCSR + (t) * TIMER_SIZE, TCSR_UDT),			\
	IN(R1, B4, TCSR + (t) * TIMER_SIZE), { UDI_PIO_XOR + R1, B4, R3 }, \
	SKIPZ(R1), ENDI(1),						\
	IMM(R3, 0), { UDI_PIO_ADD_IMM + R3, B4, 0xFFFF },		\
	OUT(R3, B4, TLR + (t) * TIMER_SIZE),				\
	IN(R1, B4, TLR + (t) * TIMER_SIZE), STORE(S_WIDTH, R1),		\
	ENDI(0)

#define ONLY(l)		LABEL(l), BR(L_OF(l, 0))
#define EITHER(l) \
	LABEL(l), LOAD(R0, S_TIMER), SKIPZ(R0), BR(L_OF(l, 1)), BR(L_OF(l, 0))

static udi_pio_trans_t one_list[] = {
	ONLY(L_START), ONLY(L_STOP), ONLY(L_READ), ONLY(L_PROBE),
	LISTS(0),
	LABEL(L_STOP_ALL),
	HALT(0),
	ENDI(0)
};
static udi_pio_trans_t two_list[] = {
	EITHER(L_START), EITHER(L_STOP), EITHER(L_READ), EITHER(L_PROBE),
	LISTS(0),
	LISTS(1),
	LABEL(L_STOP_ALL + 1),
	HALT(1),
	LABEL(L_STOP_ALL),
	HALT(0),
	ENDI(0)
};

/* Interrupt preprocessing: clear the flags, and end with a bit for each timer
 * that had one. A timer that runs once is turned off. In QEMU's model it would
 * otherwise start again. */
#define EXPIRED(t, on) \
	IN(R0, B4, TCSR + (t) * TIMER_SIZE), MOV(R1, R0),		\
	{ UDI_PIO_SHIFT_RIGHT + R1, B4, TCSR_RSVD_BIT }, SKIPZ(R1), BR(9), \
	MOV(R1, R0), ANDI(R1, TCSR_TINT), SKIPNZ(R1), BR(on),		\
	MOV(R1, R0), ANDI(R1, TCSR_ENIT), SKIPNZ(R1), BR(on),		\
	MOV(R1, R0), ANDI(R1, TCSR_ARHT),				\
	SKIPNZ(R1), ANDI(R0, 0xFFFF & ~TCSR_ENT),			\
	OUT(R0, B4, TCSR + (t) * TIMER_SIZE),				\
	ORI(R2, 1 << (t)),						\
	LABEL(on)

#define ARM \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),				\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },		\
	ENDI(0),							\
	LABEL(1), LABEL(2), LABEL(3),					\
	IMM(R2, 0)
#define FINISH \
	SKIPNZ(R2), BR(9),						\
	{ UDI_PIO_END, B2, R2 },					\
	LABEL(9),							\
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),			\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },		\
	ENDI(0)

static udi_pio_trans_t one_intr_list[] = {
	ARM, EXPIRED(0, 10), FINISH
};
static udi_pio_trans_t two_intr_list[] = {
	ARM, EXPIRED(0, 10), EXPIRED(1, 11), FINISH
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* The scratch space of a request */
typedef struct {
	udi_ubit32_t	word[S_WORDS];		/* first: the lists use them */
	udi_gio_xfer_cb_t *next;		/* in the queue */
	udi_ubit32_t	period;			/* START: in clocks */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];
} request_t;

typedef struct {
	udi_ubit32_t	mode;
	udi_ubit32_t	expired;
	udi_ubit32_t	period;			/* clocks */
	udi_boolean_t	starting;		/* a START runs */
	udi_boolean_t	event_due;
} unit_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cbs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit16_t	order;			/* for udi_pio_map */
	udi_ubit32_t	clock;
	udi_ubit32_t	size;			/* of the register set */
	unit_t		unit[TIMERS];
	udi_ubit8_t	n_units;		/* that the core has */
	udi_ubit8_t	probing;
	udi_boolean_t	single;			/* do not look for a second */
	udi_ubit32_t	mask;			/* the bits of a counter */
	udi_ubit32_t	shortest, longest;	/* periods, in clocks */
	udi_boolean_t	running;

	/* requests, one at a time */
	udi_boolean_t	busy;
	udi_boolean_t	in_next;		/* next_request is looping */
	udi_gio_xfer_cb_t *first, *last;

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;	/* waits for the queue and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_ubit8_t	last_event;
	udi_ubit32_t	n_intr;
	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next_request(rdata_t *rd);

/* ---- times ----------------------------------------------------------------------- */

/* a * b / c, rounded. The caller knows that it fits. */
static udi_ubit32_t
scale(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c)
{
	udi_ubit32_t al = a & 0xFFFF, ah = a >> 16, bl = b & 0xFFFF, bh = b >> 16;
	udi_ubit32_t mid = ah * bl + (al * bl >> 16);
	udi_ubit32_t mid2 = al * bh + (mid & 0xFFFF);
	udi_ubit32_t hi = ah * bh + (mid >> 16) + (mid2 >> 16);
	udi_ubit32_t lo = mid2 << 16 | (al * bl & 0xFFFF);
	udi_ubit32_t q = 0, top;
	udi_ubit8_t i;

	lo += c / 2;
	if (lo < c / 2)
		hi++;
	for (i = 0; i < 32; i++) {
		top = hi >> 31;
		hi = hi << 1 | lo >> 31;
		lo <<= 1;
		q <<= 1;
		if (top || hi >= c) {
			hi -= c;
			q |= 1;
		}
	}
	return q;
}

/* Clocks in a time, or 0 if it is longer than the timer can do. */
static udi_ubit32_t
to_clocks(rdata_t *rd, udi_ubit32_t s, udi_ubit32_t ns)
{
	udi_ubit32_t n = scale(ns, rd->clock, NS_PER_S);

	if (s > rd->longest / rd->clock || n > rd->longest - s * rd->clock)
		return 0;
	return s * rd->clock + n;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static void
put_time(rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t clocks)
{
	udi_ubit32_t s = clocks / rd->clock;
	udi_ubit32_t ns = scale(clocks % rd->clock, NS_PER_S, rd->clock);

	if (ns == NS_PER_S) {
		ns = 0;
		s++;
	}
	put32(p, s);
	put32(p + 4, ns);
}

/* ---- events ------------------------------------------------------------------------ */

static void
send_event(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;
	udi_ubit8_t i;

	if (cb == NULL || !rd->child_bound)
		return;
	/* the other one first, so that a fast timer does not hold a slow one up */
	i = (udi_ubit8_t)((rd->last_event + 1) % TIMERS);
	if (!rd->unit[i].event_due)
		i = rd->last_event;
	if (!rd->unit[i].event_due)
		return;
	rd->unit[i].event_due = FALSE;
	rd->last_event = i;
	rd->event_cb = NULL;
	cb->event_code = i;
	udi_gio_event_ind(cb);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->event_cb = cb;
	send_event(rd);
	next_request(rd);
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
	udi_ubit16_t expired = cb->intr_result;
	udi_ubit8_t i;
	unit_t *u;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	for (i = 0; i < rd->n_units; i++) {
		u = &rd->unit[i];
		if (!(expired >> i & 1) || u->mode == TIMER_GIO_STOPPED || u->starting)
			continue;
		u->expired++;
		if (u->mode == TIMER_GIO_ONCE)
			u->mode = TIMER_GIO_STOPPED;
		u->event_due = TRUE;
	}
	send_event(rd);
}

/* ---- requests ------------------------------------------------------------------ */

/* The last thing done with a request. Nothing of it may be used after this. */
static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	rd->busy = FALSE;
	next_request(rd);
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	cb->data_buf = buf;
	answer(cb, UDI_OK);
}

static void
reply(udi_gio_xfer_cb_t *cb, udi_size_t size)
{
	request_t *r = UDI_GCB(cb)->scratch;

	udi_buf_write(copied, UDI_GCB(cb), r->bytes, size, cb->data_buf, 0, size,
		      UDI_NULL_BUF_PATH);
}

static void
started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	const udi_gio_rw_params_t *params = cb->tr_params;
	unit_t *u = &((rdata_t *)((chan_t *)gcb->context)->rdata)->unit[params->offset_lo];

	(void)buf;
	u->starting = FALSE;
	u->mode = TIMER_GIO_STOPPED;
	u->expired = 0;
	u->period = 0;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	u->mode = params->offset_hi;
	u->period = ((request_t *)gcb->scratch)->period;
	answer(cb, UDI_OK);
}

static void
stopped(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	answer(UDI_MCB(gcb, udi_gio_xfer_cb_t),
	       st != UDI_OK || result != 0 ? UDI_STAT_HW_PROBLEM : UDI_OK);
}

static void
have_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	const udi_gio_rw_params_t *params = cb->tr_params;
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	unit_t *u = &rd->unit[params->offset_lo];
	request_t *r = gcb->scratch;
	udi_ubit32_t mode = u->mode, expired = u->expired, clocks = 0;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	/* Has it expired, and the interrupt is still to come? The handler clears the
	 * flag and turns a timer off that runs once. */
	if (mode != TIMER_GIO_STOPPED &&
	    ((r->word[S_STATUS] & TCSR_TINT) ||
	     (mode == TIMER_GIO_ONCE && !(r->word[S_STATUS] & TCSR_ENT)))) {
		expired++;
		if (mode == TIMER_GIO_ONCE)
			mode = TIMER_GIO_STOPPED;
	}
	/* (a counter beyond its start would be wrong) */
	if (mode != TIMER_GIO_STOPPED && r->word[S_COUNT] <= u->period - 2)
		clocks = u->period - 2 - r->word[S_COUNT];
	put32(r->bytes, mode);
	put32(r->bytes + 4, expired);
	put_time(rd, r->bytes + 8, clocks);
	put_time(rd, r->bytes + 16, u->period);
	reply(cb, TIMER_GIO_READ_SIZE);
}

/* Check a request when its turn has come, and run it. */
static void
run(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	request_t *r = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need = 0;
	udi_ubit32_t mode = params->offset_hi, t = params->offset_lo, s, ns, clocks;
	udi_boolean_t start = cb->op == TIMER_GIO_OP_START;

	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		need = TIMER_GIO_LIMITS_SIZE;
		break;
	case TIMER_GIO_OP_START:
		need = TIMER_GIO_START_SIZE;
		break;
	case TIMER_GIO_OP_READ:
		need = TIMER_GIO_READ_SIZE;
		break;
	case TIMER_GIO_OP_STOP:
		break;
	default:
		answer(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (t >= rd->n_units || len != need ||
	    (start ? mode != TIMER_GIO_ONCE && mode != TIMER_GIO_REPEAT : mode != 0)) {
		answer(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	r->word[S_TIMER] = t;
	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		put_time(rd, r->bytes, rd->shortest);
		put_time(rd, r->bytes + 8, rd->longest);
		reply(cb, need);
		return;
	case TIMER_GIO_OP_START:
		udi_buf_read(cb->data_buf, 0, need, r->bytes);
		s = (udi_ubit32_t)r->bytes[0] | (udi_ubit32_t)r->bytes[1] << 8 |
			(udi_ubit32_t)r->bytes[2] << 16 | (udi_ubit32_t)r->bytes[3] << 24;
		ns = (udi_ubit32_t)r->bytes[4] | (udi_ubit32_t)r->bytes[5] << 8 |
			(udi_ubit32_t)r->bytes[6] << 16 | (udi_ubit32_t)r->bytes[7] << 24;
		clocks = ns < NS_PER_S ? to_clocks(rd, s, ns) : 0;
		if (clocks < rd->shortest) {
			answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		r->period = clocks;
		r->word[S_LOAD] = clocks - 2;
		r->word[S_CONTROL] = TCSR_UDT | TCSR_ENIT | TCSR_ENT |
			(mode == TIMER_GIO_REPEAT ? TCSR_ARHT : 0);
		rd->unit[t].starting = TRUE;
		udi_pio_trans(started, UDI_GCB(cb), rd->regs,
			      L_START, NULL, NULL);
		return;
	case TIMER_GIO_OP_STOP:
		rd->unit[t].mode = TIMER_GIO_STOPPED;
		udi_pio_trans(stopped, UDI_GCB(cb), rd->regs, L_STOP,
			      NULL, NULL);
		return;
	default:
		udi_pio_trans(have_read, UDI_GCB(cb), rd->regs, L_READ,
			      NULL, NULL);
		return;
	}
}

static void
quiet(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	(void)buf;
	(void)st;
	(void)result;
	rd->busy = FALSE;
	udi_gio_unbind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

/* Start whatever is due. FALSE if there is nothing. */
static udi_boolean_t
start_next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->first;
	udi_gio_bind_cb_t *unbind = rd->child_unbind;

	if (cb != NULL) {
		rd->first = ((request_t *)UDI_GCB(cb)->scratch)->next;
		rd->busy = TRUE;
		if (rd->child_bound)
			run(rd, cb);
		else
			answer(cb, UDI_STAT_TERMINATED);
		return TRUE;
	}
	if (unbind != NULL && rd->event_cb != NULL) {
		rd->child_unbind = NULL;
		udi_cb_free(UDI_GCB(rd->event_cb));
		rd->event_cb = NULL;
		rd->unit[0].mode = rd->unit[1].mode = TIMER_GIO_STOPPED;
		rd->busy = TRUE;
		udi_pio_trans(quiet, UDI_GCB(unbind), rd->regs,
			      (udi_index_t)(L_STOP_ALL + rd->n_units - 1), NULL, NULL);
		return TRUE;
	}
	return FALSE;
}

/* Called whenever something has ended. What ends within start_next comes back
 * here, so this is a loop: the client decides how many requests wait. */
static void
next_request(rdata_t *rd)
{
	if (rd->in_next)
		return;
	rd->in_next = TRUE;
	while (!rd->busy && start_next(rd))
		;
	rd->in_next = FALSE;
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
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), rd->n_units, 0, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit8_t i;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	for (i = 0; i < TIMERS; i++) {
		/* the probe or the last unbind stopped it */
		rd->unit[i].mode = TIMER_GIO_STOPPED;
		rd->unit[i].expired = rd->unit[i].period = 0;
		rd->unit[i].event_due = FALSE;
	}
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	rd->child_unbind = cb;
	next_request(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	((request_t *)UDI_GCB(cb)->scratch)->next = NULL;
	if (rd->first == NULL)
		rd->first = cb;
	else
		((request_t *)UDI_GCB(rd->last)->scratch)->next = cb;
	rd->last = cb;
	next_request(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_xps_timer: bind failed: %s\n", problem);
	else
		udi_debug_printf("udi_xps_timer: %u timers, %u Hz\n",
				 (unsigned)rd->n_units, (unsigned)rd->clock);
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
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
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

	if (st != UDI_OK) {
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "no interrupt", st);
		return;
	}
	udi_cb_free(UDI_GCB(cb));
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

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	/* Without interrupts nobody would notice an expiry. */
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(rd->attr) == 0) {
		bind_done(rd, "no interrupt", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(intr_mapped, gcb, 0, 0, (udi_ubit32_t)rd->n_units * TIMER_SIZE,
		    rd->n_units == 1 ? one_intr_list : two_intr_list,
		    (udi_ubit16_t)(rd->n_units == 1 ? NELEM(one_intr_list) :
				   NELEM(two_intr_list)), rd->order, 0, 0);
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	udi_ubit32_t mask = ((udi_ubit32_t *)gcb->scratch)[S_WIDTH];
	udi_boolean_t good = st == UDI_OK && result == 0;

	(void)buf;
	if (rd->probing != 0) {
		/* a core with one timer has no registers for the second */
		if (good && mask == rd->mask)
			rd->n_units = 2;
	} else {
		/* it can be built for 8, 16 or 32 bits */
		if (!good || (mask != 0xFF && mask != 0xFFFF && mask != 0xFFFFFFFFUL)) {
			bind_done(rd, "no such timer", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->mask = mask;
		rd->longest = mask == 0xFFFFFFFFUL ? mask : mask + 2;
		rd->n_units = 1;
		if (rd->longest < rd->shortest) {
			bind_done(rd, "too few bits", UDI_STAT_CANNOT_BIND);
			return;
		}
		if (!rd->single) {
			rd->probing = 1;
			((udi_ubit32_t *)gcb->scratch)[S_TIMER] = 1;
			udi_pio_trans(probed, gcb, rd->regs, L_PROBE, NULL, NULL);
			return;
		}
	}
	udi_instance_attr_get(got_nirq, gcb, UDI_X_PLAT_A_NIRQ, 0, rd->attr, sizeof rd->attr);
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
	rd->probing = 0;
	((udi_ubit32_t *)gcb->scratch)[S_TIMER] = 0;
	udi_pio_trans(probed, gcb, h, L_PROBE, NULL, NULL);
}

static void
got_order(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	rd->order = UDI_PIO_STRICTORDER |
		(type == UDI_ATTR_BOOLEAN && length == 1 && rd->attr[0] ?
		 UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN);
	if (rd->single)
		udi_pio_map(regs_mapped, gcb, 0, 0, TIMER_SIZE, one_list,
			    NELEM(one_list), rd->order, 0, 0);
	else
		udi_pio_map(regs_mapped, gcb, 0, 0, TIMERS * TIMER_SIZE, two_list,
			    NELEM(two_list), rd->order, 0, 0);
}

static void
got_single(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	rd->single = rd->size < TIMERS * TIMER_SIZE ||
		(type == UDI_ATTR_BOOLEAN && length == 1 && rd->attr[0]);
	udi_instance_attr_get(got_order, gcb, "plat_big_endian", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->size = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	if (rd->size < TIMER_SIZE) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_single, gcb, "xps_timer_single", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->clock = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	if (rd->clock < CLOCK_MIN || rd->clock > CLOCK_MAX) {
		bind_done(rd, "no usable plat_clock_frequency", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->shortest = (rd->clock + SHORTEST_PER_S - 1) / SHORTEST_PER_S;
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
	rd->bus_cb = cb;
	udi_instance_attr_get(got_clock, UDI_GCB(cb), "plat_clock_frequency", 0, rd->attr,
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
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_xps_timer: unbound after %u interrupts\n", (unsigned)rd->n_intr);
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
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, TIMER_GIO_TYPE);
		a[0].attr_length = sizeof TIMER_GIO_TYPE;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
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
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child was unbound before, which has stopped the timers. */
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
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, sizeof (request_t),
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 2 * 4, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
