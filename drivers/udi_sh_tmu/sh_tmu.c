/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI driver for the timer unit (TMU) of the SH7750 and SH7751 (SH-4). A child
 * of the platform bus and a udi_gio provider with the operations of
 * ../common/timer/timer_gio.h.
 *
 * A unit has two or three timers, each with a prescaler, a 32-bit counter that
 * counts down and starts again from TCOR, and its own interrupt. None can stop
 * by itself. So the driver stops a timer that is to run once when its interrupt
 * arrives.
 *
 * The interrupt handler clears the flag, and the region counts. The environment
 * hands an interrupt to the region before the completion of a register access
 * that came after it, but one that came after the access can be earlier too.
 * So START has two steps. The first stops the timer, and an interrupt during it
 * belongs to the run before. The second lets it go, and an interrupt during it
 * belongs to the new one. What READ finds flagged is not counted yet, unless an
 * interrupt arrives during the READ, which is then repeated.
 *
 * TSTR has a bit for each timer. Only the region changes it, with one request
 * at a time. The handler writes nothing but its timer's own TCR.
 *
 * The requests, events and the order of the bind are those of
 * drivers/udi_mcf_timer of this project.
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

#define INTR_CBS	2		/* for each timer */
#define N_TIMERS	3

/* A shorter period would leave no time for anything but its interrupts. */
#define SHORTEST_PER_S	100000UL	/* 10 us */
#define CLOCK_MIN	1000000UL
#define CLOCK_MAX	500000000UL
#define NS_PER_S	1000000000UL

/* ---- registers --------------------------------------------------------------- */

/* Hardware manual of the SH7751, chapter 12. The timer output control at 0
 * exists in one unit only and is left alone. */
#define TSTR		0x04		/* 8 bits: these timers count */
#define  TSTR_RSVD	0xF8		/* read as zero */
#define TIMER(n)	(0x08 + 12 * (n))
#define TCOR		0x00		/* 32 bits: a period has TCOR + 1 ticks */
#define TCNT		0x04		/* 32 bits */
#define TCR		0x08		/* 16 bits */
#define  TCR_RSVD	0xFC00		/* read as zero */
#define  TCR_UNF	0x0100		/* 0 -> 1 underflow. Write 0 to clear */
#define  TCR_UNIE	0x0020		/* interrupt while UNF is set */
#define TIMER_SIZE	0x0C

/* TCR bits 2 to 0: the clock is divided by 4 * 4^n */
#define TPSC_MAX	4
#define SHIFT(tpsc)	(2 * (tpsc) + 2)

#define TEST_PATTERN	0x5AA5

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_CONTROL	0	/* L_START and L_GO: TPSC, */
#define S_MODULUS	1	/* and TCOR */
#define S_FLAG		0	/* L_READ: not 0 if an expiry was not counted, */
#define S_COUNT		1	/* and the counter */
#define S_WORDS		2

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

#define L_START		1
#define L_STOP		2
#define L_READ		3
#define L_PROBE		4
#define L_GO		5

#define READ_TRIES	4

/* The lists end with 1 if reserved bits are set, as where nothing answers and the
 * bus reads all ones. */
#define CHECK(base)	IN(R0, B2, (base) + TCR), MOV(R1, R0), ANDI(R1, TCR_RSVD), \
			SKIPZ(R1), ENDI(1)
#define STOP(base, bit)	IN(R1, B1, TSTR), ANDI(R1, 7 & ~(bit)), OUT(R1, B1, TSTR), \
			OUTI(B2, (base) + TCR, 0)

/* The registers of a timer are to be written only while it is stopped. */
#define TIMER_LIST(base, bit) {							\
	LABEL(L_START),								\
	CHECK(base), STOP(base, bit),						\
	LOAD(R1, S_CONTROL), OUT(R1, B2, (base) + TCR),				\
	LOAD(R2, S_MODULUS), OUT(R2, B4, (base) + TCOR), OUT(R2, B4, (base) + TCNT), \
	ENDI(0),								\
										\
	LABEL(L_GO),								\
	CHECK(base),								\
	LOAD(R1, S_CONTROL), ORI(R1, TCR_UNIE), OUT(R1, B2, (base) + TCR),	\
	IN(R1, B1, TSTR), ANDI(R1, 7), ORI(R1, bit), OUT(R1, B1, TSTR),		\
	ENDI(0),								\
										\
	LABEL(L_STOP),								\
	CHECK(base), STOP(base, bit),						\
	ENDI(0),								\
										\
	/* If the flag is set the second value of the counter comes after it, if \
	 * not the first value came before it. */				\
	LABEL(L_READ),								\
	IN(R2, B4, (base) + TCNT),						\
	CHECK(base),								\
	ANDI(R0, TCR_UNF),							\
	SKIPZ(R0), IN(R2, B4, (base) + TCNT),					\
	STORE(S_FLAG, R0), STORE(S_COUNT, R2),					\
	ENDI(0),								\
										\
	LABEL(L_PROBE),								\
	CHECK(base),								\
	IN(R1, B1, TSTR), ANDI(R1, TSTR_RSVD), SKIPZ(R1), ENDI(1),		\
	STOP(base, bit),							\
	OUTI(B4, (base) + TCOR, TEST_PATTERN), IN(R1, B4, (base) + TCOR),	\
	{ UDI_PIO_XOR + R1, B4, R3 },						\
	SKIPZ(R1), ENDI(1),							\
	/* the other byte order would write a flag */				\
	OUTI(B2, (base) + TCR, 1), IN(R1, B2, (base) + TCR),			\
	{ UDI_PIO_XOR + R1, B4, R3 },						\
	OUTI(B2, (base) + TCR, 0),						\
	SKIPZ(R1), ENDI(1),							\
	ENDI(0)									\
}

static udi_pio_trans_t timer0_list[] = TIMER_LIST(TIMER(0), 1);
static udi_pio_trans_t timer1_list[] = TIMER_LIST(TIMER(1), 2);
static udi_pio_trans_t timer2_list[] = TIMER_LIST(TIMER(2), 4);

static udi_pio_trans_t *const timer_list[N_TIMERS] = {
	timer0_list, timer1_list, timer2_list
};

/* Interrupt preprocessing: clear the flag, if it is ours. The handle maps the
 * registers of one timer. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, B2, TCR),
	MOV(R1, R0), ANDI(R1, TCR_RSVD), SKIPZ(R1), BR(9),
	MOV(R1, R0), ANDI(R1, TCR_UNF), SKIPNZ(R1), BR(9),
	MOV(R1, R0), ANDI(R1, TCR_UNIE), SKIPNZ(R1), BR(9),
	ANDI(R0, 0xFFFF & ~TCR_UNF), OUT(R0, B2, TCR),
	ENDI(1),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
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
	udi_ubit32_t	seen;			/* expiries when READ began */
	udi_ubit32_t	tries;			/* of READ, left */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];
} request_t;

typedef struct rdata rdata_t;

typedef struct {
	rdata_t		*rd;
	udi_ubit32_t	mode;
	udi_ubit32_t	expired;
	udi_ubit32_t	last;			/* ticks in a period, less one */
	udi_ubit8_t	shift;			/* a tick is 2^shift clocks */
	udi_boolean_t	starting;		/* its last run is being stopped */
	udi_boolean_t	stop_due;		/* it has run once */
	udi_boolean_t	event_due;
} timer_t;

struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs[N_TIMERS];
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel[N_TIMERS];
	udi_index_t	n_mapped, n_channels, n_attached;
	udi_ubit8_t	n_intr_cbs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	order;			/* of the bytes: UDI_PIO_* */
	udi_ubit32_t	size;			/* of the registers, 0: not known */
	udi_index_t	n;			/* timers */
	udi_ubit32_t	clock;			/* before the prescaler */
	udi_boolean_t	running;

	/* requests, one at a time */
	udi_boolean_t	busy;
	udi_boolean_t	in_next;		/* next_request is looping */
	udi_gio_xfer_cb_t *first, *last;

	timer_t		timer[N_TIMERS];
	udi_index_t	quieted;		/* timers stopped for child_unbind */

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;	/* waits for the queue and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_index_t	turn;			/* the timer it was sent for */
	udi_ubit32_t	n_intr;
	udi_mgmt_cb_t	*unbind;
};

static void next_request(rdata_t *rd);

/* ---- times ----------------------------------------------------------------------- */

/* The longest period has 2^42 clocks, so clocks are counted in 64 bits. */
typedef struct {
	udi_ubit32_t	hi, lo;
} wide_t;

static void
add(wide_t *w, udi_ubit32_t v)
{
	w->lo += v;
	if (w->lo < v)
		w->hi++;
}

static wide_t
multiply(udi_ubit32_t a, udi_ubit32_t b)
{
	udi_ubit32_t al = a & 0xFFFF, ah = a >> 16, bl = b & 0xFFFF, bh = b >> 16;
	udi_ubit32_t mid = ah * bl + (al * bl >> 16);
	udi_ubit32_t mid2 = al * bh + (mid & 0xFFFF);
	wide_t w;

	w.hi = ah * bh + (mid >> 16) + (mid2 >> 16);
	w.lo = mid2 << 16 | (al * bl & 0xFFFF);
	return w;
}

/* w / c. The caller knows that it fits, so w.hi < c. */
static udi_ubit32_t
divide(wide_t w, udi_ubit32_t c, udi_ubit32_t *rest)
{
	udi_ubit32_t q = 0, top;
	udi_ubit8_t i;

	for (i = 0; i < 32; i++) {
		top = w.hi >> 31;
		w.hi = w.hi << 1 | w.lo >> 31;
		w.lo <<= 1;
		q <<= 1;
		if (top || w.hi >= c) {
			w.hi -= c;
			q |= 1;
		}
	}
	*rest = w.hi;
	return q;
}

/* a * b / c, rounded. The caller knows that it fits. */
static udi_ubit32_t
scale(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c)
{
	wide_t w = multiply(a, b);
	udi_ubit32_t rest;

	add(&w, c / 2);
	return divide(w, c, &rest);
}

/* The smallest divisor that lets the period fit the counter gives the period
 * that is nearest. FALSE if it is out of the limits. */
static udi_boolean_t
set_period(rdata_t *rd, request_t *r, udi_ubit32_t s, udi_ubit32_t ns)
{
	wide_t clocks = multiply(s, rd->clock), w;
	udi_ubit32_t tpsc;

	add(&clocks, scale(ns, rd->clock, NS_PER_S));
	if (clocks.hi == 0 && clocks.lo < (rd->clock + SHORTEST_PER_S - 1) / SHORTEST_PER_S)
		return FALSE;
	for (tpsc = 0; tpsc <= TPSC_MAX; tpsc++) {
		/* half a tick more, less the one that TCOR leaves out */
		w = clocks;
		if (w.lo < 1UL << (SHIFT(tpsc) - 1))
			w.hi--;
		w.lo -= 1UL << (SHIFT(tpsc) - 1);
		if (w.hi >> SHIFT(tpsc) != 0)
			continue;
		if (tpsc == TPSC_MAX && (clocks.hi > 1UL << SHIFT(tpsc) ||
		    (clocks.hi == 1UL << SHIFT(tpsc) && clocks.lo != 0)))
			break;		/* it would only fit by rounding */
		r->word[S_CONTROL] = tpsc;
		r->word[S_MODULUS] = w.hi << (32 - SHIFT(tpsc)) | w.lo >> SHIFT(tpsc);
		return TRUE;
	}
	return FALSE;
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
put_time(rdata_t *rd, udi_ubit8_t *p, wide_t clocks)
{
	udi_ubit32_t rest, s = divide(clocks, rd->clock, &rest);
	udi_ubit32_t ns = scale(rest, NS_PER_S, rd->clock);

	if (ns == NS_PER_S) {
		ns = 0;
		s++;
	}
	put32(p, s);
	put32(p + 4, ns);
}

static wide_t
ticks_to_clocks(udi_ubit32_t ticks, udi_ubit8_t shift)
{
	wide_t w;

	w.hi = ticks >> (32 - shift);
	w.lo = ticks << shift;
	return w;
}

/* ---- events ------------------------------------------------------------------------ */

static void
send_event(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;
	udi_index_t i, at;

	if (cb == NULL || !rd->child_bound)
		return;
	/* from the timer after that of the last one, so that none waits for ever */
	for (i = 1; i <= rd->n; i++) {
		at = (udi_index_t)((rd->turn + i) % rd->n);
		if (!rd->timer[at].event_due)
			continue;
		rd->timer[at].event_due = FALSE;
		rd->event_cb = NULL;
		cb->event_code = rd->turn = at;
		udi_gio_event_ind(cb);
		return;
	}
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
	timer_t *t = UDI_GCB(cb)->context;
	rdata_t *rd = t->rd;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (t->mode == TIMER_GIO_STOPPED || t->starting)
		return;
	t->expired++;
	if (t->mode == TIMER_GIO_ONCE) {
		t->mode = TIMER_GIO_STOPPED;
		t->stop_due = TRUE;
	}
	t->event_due = TRUE;
	send_event(rd);
	next_request(rd);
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

/* It counts. Its first expiry may have been seen already. */
static void
started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	const udi_gio_rw_params_t *params = cb->tr_params;
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		rd->timer[params->offset_lo].mode = TIMER_GIO_STOPPED;
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	answer(cb, UDI_OK);
}

/* The timer is set and does not count yet. */
static void
prepared(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	const udi_gio_rw_params_t *params = cb->tr_params;
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	timer_t *t = &rd->timer[params->offset_lo];
	request_t *r = gcb->scratch;

	(void)buf;
	t->starting = FALSE;
	t->mode = TIMER_GIO_STOPPED;
	t->expired = 0;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	t->mode = params->offset_hi;
	t->last = r->word[S_MODULUS];
	t->shift = (udi_ubit8_t)SHIFT(r->word[S_CONTROL]);
	udi_pio_trans(started, gcb, rd->regs[params->offset_lo], L_GO, NULL, NULL);
}

static void
stopped(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	answer(UDI_MCB(gcb, udi_gio_xfer_cb_t),
	       st != UDI_OK || result != 0 ? UDI_STAT_HW_PROBLEM : UDI_OK);
}

static void have_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		      udi_ubit16_t result);

static void
read_timer(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	request_t *r = UDI_GCB(cb)->scratch;

	r->seen = rd->timer[params->offset_lo].expired;
	r->tries--;
	udi_pio_trans(have_read, UDI_GCB(cb), rd->regs[params->offset_lo], L_READ,
		      NULL, NULL);
}

static void
have_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	const udi_gio_rw_params_t *params = cb->tr_params;
	const timer_t *t = &rd->timer[params->offset_lo];
	request_t *r = gcb->scratch;
	udi_ubit32_t mode = t->mode, expired = t->expired, ticks = r->word[S_COUNT];
	wide_t period = ticks_to_clocks(t->last, t->shift);

	(void)buf;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (expired != r->seen && r->tries != 0) {
		read_timer(rd, cb);
		return;
	}
	if (mode != TIMER_GIO_STOPPED && r->word[S_FLAG] != 0) {
		expired++;		/* the interrupt is still to come */
		if (mode == TIMER_GIO_ONCE)
			mode = TIMER_GIO_STOPPED;
	}
	if (mode == TIMER_GIO_STOPPED || ticks > t->last)
		ticks = 0;		/* the latter: the device is wrong */
	else
		ticks = t->last - ticks;
	if (t->last != 0)		/* it was started before */
		add(&period, 1UL << t->shift);
	put32(r->bytes, mode);
	put32(r->bytes + 4, expired);
	put_time(rd, r->bytes + 8, ticks_to_clocks(ticks, t->shift));
	put_time(rd, r->bytes + 16, period);
	reply(cb, TIMER_GIO_READ_SIZE);
}

/* Check a request when its turn has come, and run it. */
static void
run(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	request_t *r = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need = 0;
	udi_ubit32_t at = params->offset_lo, mode = params->offset_hi, s, ns;
	wide_t limit;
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
	if (at >= rd->n || len != need ||
	    (start ? mode != TIMER_GIO_ONCE && mode != TIMER_GIO_REPEAT : mode != 0)) {
		answer(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		limit.hi = 0;
		limit.lo = (rd->clock + SHORTEST_PER_S - 1) / SHORTEST_PER_S;
		put_time(rd, r->bytes, limit);
		limit.hi = 1UL << SHIFT(TPSC_MAX);
		limit.lo = 0;
		put_time(rd, r->bytes + 8, limit);
		reply(cb, need);
		return;
	case TIMER_GIO_OP_START:
		udi_buf_read(cb->data_buf, 0, need, r->bytes);
		s = (udi_ubit32_t)r->bytes[0] | (udi_ubit32_t)r->bytes[1] << 8 |
			(udi_ubit32_t)r->bytes[2] << 16 | (udi_ubit32_t)r->bytes[3] << 24;
		ns = (udi_ubit32_t)r->bytes[4] | (udi_ubit32_t)r->bytes[5] << 8 |
			(udi_ubit32_t)r->bytes[6] << 16 | (udi_ubit32_t)r->bytes[7] << 24;
		if (ns >= NS_PER_S || !set_period(rd, r, s, ns)) {
			answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		rd->timer[at].starting = TRUE;
		udi_pio_trans(prepared, UDI_GCB(cb), rd->regs[at], L_START, NULL, NULL);
		return;
	case TIMER_GIO_OP_STOP:
		rd->timer[at].mode = TIMER_GIO_STOPPED;
		udi_pio_trans(stopped, UDI_GCB(cb), rd->regs[at], L_STOP, NULL, NULL);
		return;
	default:
		r->tries = READ_TRIES;
		read_timer(rd, cb);
		return;
	}
}

static void
stopped_once(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)st;
	(void)result;		/* the next request will find out */
	rd->busy = FALSE;
	next_request(rd);
}

static void
quiet(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	(void)buf;
	(void)st;
	(void)result;
	if (++rd->quieted < rd->n) {
		udi_pio_trans(quiet, gcb, rd->regs[rd->quieted], L_STOP, NULL, NULL);
		return;
	}
	rd->busy = FALSE;
	udi_gio_unbind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

/* Start whatever is due. FALSE if there is nothing. */
static udi_boolean_t
start_next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->first;
	udi_gio_bind_cb_t *unbind = rd->child_unbind;
	udi_index_t i;

	for (i = 0; i < rd->n; i++) {
		if (!rd->timer[i].stop_due)
			continue;
		rd->timer[i].stop_due = FALSE;
		rd->busy = TRUE;
		udi_pio_trans(stopped_once, UDI_GCB(rd->bus_cb), rd->regs[i],
			      L_STOP, NULL, NULL);
		return TRUE;
	}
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
		for (i = 0; i < rd->n; i++)
			rd->timer[i].mode = TIMER_GIO_STOPPED;
		rd->busy = TRUE;
		rd->quieted = 0;
		udi_pio_trans(quiet, UDI_GCB(unbind), rd->regs[0], L_STOP, NULL, NULL);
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
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), rd->n, 0, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_index_t i;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	/* The probe or the last unbind has stopped the timers. */
	for (i = 0; i < rd->n; i++) {
		rd->timer[i].mode = TIMER_GIO_STOPPED;
		rd->timer[i].expired = 0;
		rd->timer[i].last = 0;
		rd->timer[i].shift = SHIFT(0);
		rd->timer[i].event_due = FALSE;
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

/* ---- bind --------------------------------------------------------------------------- */

static void regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h);
static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_sh_tmu: bind failed: %s\n", problem);
	else
		udi_debug_printf("udi_sh_tmu: %u timers, %u Hz\n",
				 (unsigned)rd->n, (unsigned)rd->clock);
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
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* Then an interrupt for each timer, one after the other. */
static void
attach_next(rdata_t *rd)
{
	if (rd->n_attached == rd->n)
		bind_done(rd, NULL, UDI_OK);
	else
		udi_pio_map(intr_mapped, UDI_GCB(rd->bus_cb), 0, TIMER(rd->n_attached),
			    TIMER_SIZE, intr_list, NELEM(intr_list),
			    (udi_ubit16_t)(rd->order | UDI_PIO_STRICTORDER), 0, 0);
}

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_index_t at = (udi_index_t)(rd->n_attached - 1);

	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_cbs < INTR_CBS)
		udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT, rd->intr_channel[at]);
	else
		attach_next(rd);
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
	rd->n_intr_cbs = 0;
	udi_cb_alloc(got_intr_cb, UDI_GCB(rd->bus_cb), CB_INTR_EVENT,
		     rd->intr_channel[rd->n_attached++]);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = rd->n_attached;
	a->min_event_pend = INTR_CBS;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel[rd->n_channels++] = channel;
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
	/* The channel's context tells whose interrupt it is. */
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, rd->n_attached,
			  OPS_INTR, &rd->timer[rd->n_attached]);
}

/* First map and probe the timers. */
static void
map_next(rdata_t *rd)
{
	if (rd->n_mapped == rd->n)
		attach_next(rd);
	else
		udi_pio_map(regs_mapped, UDI_GCB(rd->bus_cb), 0, 0, TIMER(rd->n),
			    timer_list[rd->n_mapped], NELEM(timer0_list),
			    (udi_ubit16_t)(rd->order | UDI_PIO_STRICTORDER), 0, 0);
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	if (st != UDI_OK || result != 0)
		bind_done(rd, "no such timer", UDI_STAT_CANNOT_BIND);
	else
		map_next(rd);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs[rd->n_mapped++] = h;
	udi_pio_trans(probed, gcb, h, L_PROBE, NULL, NULL);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t n = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	udi_index_t i;

	(void)length;
	/* One for each timer. A fourth is for input capture. */
	rd->n = (udi_index_t)(n < N_TIMERS ? n : N_TIMERS);
	for (i = 0; i < rd->n; i++)
		rd->timer[i].rd = rd;
	if (n == 0)		/* nobody would notice an expiry */
		bind_done(rd, "no interrupt", UDI_STAT_CANNOT_BIND);
	else if (rd->size != 0 && rd->size < (udi_ubit32_t)TIMER(rd->n))
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
	else
		map_next(rd);
}

static void
got_order(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->order = type == UDI_ATTR_BOOLEAN && rd->attr[0] ? UDI_PIO_BIG_ENDIAN :
		UDI_PIO_LITTLE_ENDIAN;
	udi_instance_attr_get(got_nirq, gcb, UDI_X_PLAT_A_NIRQ, 0, rd->attr, sizeof rd->attr);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->size = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	udi_instance_attr_get(got_order, gcb, UDI_X_PLAT_A_BIG_ENDIAN, 0, rd->attr,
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
	udi_instance_attr_get(got_clock, UDI_GCB(cb), "plat_clock_frequency", 0,
			      rd->attr, sizeof rd->attr);
}

/* ---- unbind ---------------------------------------------------------------------------- */

static void got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	while (rd->n_channels > 0)
		udi_channel_close(rd->intr_channel[--rd->n_channels]);
	while (rd->n_mapped > 0)
		udi_pio_unmap(rd->regs[--rd->n_mapped]);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_sh_tmu: unbound after %u interrupts\n", (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The interrupts go, the last one first, and then the bus. */
static void
leave(rdata_t *rd)
{
	if (rd->n_attached > 0)
		udi_cb_alloc(got_detach_cb, UDI_GCB(rd->bus_cb), CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
	else
		udi_bus_unbind_req(rd->bus_cb);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->n_attached--;
	leave(rd);
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)(rd->n_attached - 1);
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
	leave(rd);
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
