/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_cadence_ttc/ttc.c -- UDI driver for Cadence's Triple Timer Counter
 * in the Xilinx Zynq and ZynqMP: three counters, each with its own prescaler and
 * interrupt line. A udi_gio provider with the shared timer operations
 * (common/timer/timer_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. All handles are in one serialization domain,
 * so the environment never mixes the transactions of requests and interrupts,
 * and the driver needs no queue.
 *
 * Reading the interrupt register clears it. So each expiry is seen once, by the
 * interrupt's preprocessing or by a READ, and whoever sees it has the region
 * count it. The counter cannot stop by itself either. For a timer that runs
 * once whoever sees the expiry stops it, without waiting for the region.
 *
 * If a timer expires while its last interrupt is still on the way to the region,
 * the preprocessing turns its interrupt off and leaves the flag. The bridge arms
 * the interrupt again when the region has caught up.
 *
 * The environment hands interrupts and the completions of register accesses to
 * the region in the order in which they happened. The count relies on that: it
 * starts at 0 when a START completes, as every interrupt before that is of an
 * earlier run.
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

#define TIMERS		3
#define INTR_CBS	2		/* for each timer */

/* Registers of the first timer. The others follow at 4 and 8. */
#define CLOCK		0x00
#define  CLOCK_PRE(p)	((p) == 0 ? 0UL : ((udi_ubit32_t)(p) - 1) << 1 | 1)
					/* divides by 1 << p, up to 16 */
#define CONTROL		0x0C
#define  CONTROL_OFF	0x21		/* the reset value: stopped, no waveform */
#define  CONTROL_RUN	0x32		/* from 0 to INTERVAL, again and again */
#define VALUE		0x18
#define INTERVAL	0x24
#define ISR		0x54		/* reading clears it */
#define IER		0x60
#define  I_INTERVAL	0x01
/* Never set in the interval mode, so IER can keep a note for the interrupt:
 * the timer runs once. */
#define  I_ONCE		0x10		/* the counter's overflow */
#define REG_SIZE	(IER + 4 * TIMERS)

#define PRESCALE_MAX	16
/* The Zynq's counters have 16 bits, the ZynqMP's 32. One tick less than 16 bits
 * can do keeps the longest period, in clocks, within 32 bits. */
#define TICKS_MAX	0xFFFFUL
#define CLOCKS_MAX	(TICKS_MAX << PRESCALE_MAX)
#define CLOCK_MIN	1000000UL
#define CLOCK_MAX	1000000000UL
#define SHORTEST_PER_S	100000UL	/* 10 us. Less would leave no time for
					 * anything but the interrupts */
#define NS_PER_S	1000000000UL
#define TEST_PATTERN	0x5AA5

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_TIMER		0	/* 4 times the timer */
#define S_TICKS		1	/* L_START: less one */
#define S_CLOCK		2
#define S_ENABLE	3
#define S_FLAG		1	/* L_READ returns: it has expired */
#define S_COUNT		2	/* and the counter */
#define S_WORDS		4

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define MOV(r, from)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (r), B4, (from) }
#define ADD(r, by)	{ UDI_PIO_ADD + (r), B4, (by) }
#define XOR(r, by)	{ UDI_PIO_XOR + (r), B4, (by) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same for the timer in R4. R5 is the register's offset. */
#define AT(reg)		IMM(R5, reg), ADD(R5, R4)
#define IN_AT(r, reg)	AT(reg), { UDI_PIO_IN_IND + (r), B4, R5 }
#define OUT_AT(r, reg)	AT(reg), { UDI_PIO_OUT_IND + (r), B4, R5 }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

/* R4 <- the timer. An absent device reads as all ones. */
#define SELECT \
	LOAD(R4, S_TIMER), IN_AT(R1, CONTROL), SKIPNNEG(R1), ENDI(1)
/* Stop the selected timer, and forget that it has expired. */
#define STOP \
	IMM(R0, CONTROL_OFF), OUT_AT(R0, CONTROL), IN_AT(R1, ISR)

/* The same for all, with their interrupts off */
#define OFF(n) \
	OUT(R0, CONTROL + 4 * (n)), OUT(R1, IER + 4 * (n)), IN(R2, ISR + 4 * (n))
#define ALL_OFF \
	IMM(R0, CONTROL_OFF), IMM(R1, 0), OFF(0), OFF(1), OFF(2)
/* Two registers keep what they are given, or it is another device. */
#define PROBE(n) \
	IN(R1, CONTROL + 4 * (n)), XOR(R1, R0), SKIPZ(R1), ENDI(1), \
	OUT(R3, INTERVAL + 4 * (n)), IN(R1, INTERVAL + 4 * (n)), \
	XOR(R1, R3), SKIPZ(R1), ENDI(1)

#define L_START		1
#define L_STOP		2
#define L_READ		3
#define L_OFF		4
#define L_PROBE		5
#define L_SEEN		6	/* for the lists themselves */

/* Each list ends with 0, or with 1 if the registers are not those of a timer. */
static udi_pio_trans_t reg_list[] = {
	LABEL(L_START),
	SELECT, STOP,
	LOAD(R1, S_TICKS), OUT_AT(R1, INTERVAL),
	LOAD(R1, S_CLOCK), OUT_AT(R1, CLOCK),
	LOAD(R1, S_ENABLE), OUT_AT(R1, IER),
	IMM(R1, CONTROL_RUN), OUT_AT(R1, CONTROL),
	ENDI(0),

	LABEL(L_STOP),
	SELECT, STOP,
	ENDI(0),

	/* If the flag is set the second value of the counter comes after it, if
	 * not the first value came before it. */
	LABEL(L_READ),
	SELECT, IN_AT(R2, VALUE),
	IN_AT(R0, ISR), ANDI(R0, I_INTERVAL), SKIPZ(R0), BR(L_SEEN),
	STORE(S_FLAG, R0), STORE(S_COUNT, R2),
	ENDI(0),
	LABEL(L_SEEN),
	STORE(S_FLAG, R0), IN_AT(R2, VALUE), STORE(S_COUNT, R2),
	IN_AT(R0, IER), ANDI(R0, I_ONCE), IMM(R1, CONTROL_OFF), AT(CONTROL),
	SKIPZ(R0), { UDI_PIO_OUT_IND + R1, B4, R5 },
	ENDI(0),

	LABEL(L_OFF),
	ALL_OFF,
	ENDI(0),

	LABEL(L_PROBE),
	ALL_OFF,
	IMM(R3, TEST_PATTERN), PROBE(0), PROBE(1), PROBE(2),
	ENDI(0)
};

/* Interrupt preprocessing for the line of timer n, which other devices may
 * share. The result is n. Label 0 arms, 1 is an interrupt, and 2 and 3 are one
 * without a control block to spare. That one may be another device's, but looking
 * would clear the flag. If it is, it comes again and is not claimed then. */
#define ANSWER(flags) \
	IMM(R0, flags), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	ENDI(0)
/* R3 <- IER, if the interrupt is on */
#define ENABLED(n) \
	IN(R3, IER + 4 * (n)), SKIPNNEG(R3), BR(9), \
	MOV(R1, R3), ANDI(R1, I_INTERVAL), SKIPNZ(R1), BR(9)
#define INTR_LIST(n) { \
	IN(R1, IER + 4 * (n)), ORI(R1, I_INTERVAL), OUT(R1, IER + 4 * (n)), \
	ANSWER(UDI_INTR_NO_EVENT), \
	LABEL(1), \
	ENABLED(n), \
	IN(R1, ISR + 4 * (n)), ANDI(R1, I_INTERVAL), SKIPNZ(R1), BR(9), \
	IMM(R0, CONTROL_OFF), ANDI(R3, I_ONCE), \
	SKIPZ(R3), OUT(R0, CONTROL + 4 * (n)), \
	ENDI(n), \
	LABEL(2), LABEL(3), \
	ENABLED(n), ANDI(R3, I_ONCE), OUT(R3, IER + 4 * (n)), \
	ANSWER(UDI_INTR_NO_EVENT), \
	LABEL(9), \
	ANSWER(UDI_INTR_UNCLAIMED) \
}
static udi_pio_trans_t intr0[] = INTR_LIST(0);
static udi_pio_trans_t intr1[] = INTR_LIST(1);
static udi_pio_trans_t intr2[] = INTR_LIST(2);
static udi_pio_trans_t *const intr_lists[TIMERS] = { intr0, intr1, intr2 };

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_ubit32_t	ticks;		/* 0: never started */
	udi_ubit8_t	prescale;
} period_t;

/* The scratch space of a request */
typedef struct {
	udi_ubit32_t	word[S_WORDS];	/* first: the lists use them */
	period_t	period;		/* of a START */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];
} request_t;

typedef struct {
	udi_ubit32_t	mode;
	udi_ubit32_t	expired;
	period_t	period;
	udi_boolean_t	event_due;
} unit_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_ubit32_t	clock;			/* Hz, before the prescaler */
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel[TIMERS];
	udi_ubit8_t	attached;		/* interrupts */
	udi_ubit8_t	n_intr_cbs;		/* of the last one */
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_boolean_t	running;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests in the environment */
	udi_gio_bind_cb_t *child_unbind;	/* waits for them and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	unit_t		unit[TIMERS];
	udi_ubit8_t	last;			/* timer of the last event */
	udi_ubit32_t	n_intr;
	udi_mgmt_cb_t	*unbind;
} rdata_t;

/* ---- the client's unbind --------------------------------------------------------- */

static void
quiet(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	udi_gio_unbind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

static void
finish_unbind(rdata_t *rd)
{
	udi_gio_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->busy != 0 || rd->event_cb == NULL)
		return;
	rd->child_unbind = NULL;
	udi_cb_free(UDI_GCB(rd->event_cb));
	rd->event_cb = NULL;
	udi_pio_trans(quiet, UDI_GCB(cb), rd->regs, L_OFF, NULL, NULL);
}

/* ---- times ----------------------------------------------------------------------- */

/* a * b / c, rounded. UDI has no 64-bit type. The caller knows that it fits. */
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

static udi_ubit32_t
shortest(rdata_t *rd)
{
	return (rd->clock + SHORTEST_PER_S - 1) / SHORTEST_PER_S;
}

/* Turn a period into ticks. The smallest prescaler that lets it fit the counter
 * gives the period that is nearest. FALSE: out of the limits. */
static udi_boolean_t
set_period(rdata_t *rd, period_t *p, udi_ubit32_t s, udi_ubit32_t ns)
{
	udi_ubit32_t part = scale(ns, rd->clock, NS_PER_S), clocks;

	if (s > CLOCKS_MAX / rd->clock || s * rd->clock > CLOCKS_MAX - part)
		return FALSE;
	clocks = s * rd->clock + part;
	if (clocks < shortest(rd))
		return FALSE;
	for (p->prescale = 0; ; p->prescale++) {
		p->ticks = (clocks + ((1UL << p->prescale) >> 1)) >> p->prescale;
		if (p->ticks <= TICKS_MAX)
			return TRUE;
	}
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
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* The time that so many clocks take, to the nearest nanosecond. */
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
	udi_ubit8_t i, n;

	if (cb == NULL)
		return;
	/* In turn, so that a fast timer does not hide the others. */
	for (i = 1; i <= TIMERS; i++) {
		n = (udi_ubit8_t)((rd->last + i) % TIMERS);
		if (rd->unit[n].event_due) {
			rd->unit[n].event_due = FALSE;
			rd->last = n;
			rd->event_cb = NULL;
			cb->event_code = n;
			udi_gio_event_ind(cb);
			return;
		}
	}
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->event_cb = cb;
	send_event(rd);
	finish_unbind(rd);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* Somebody has seen the flag. */
static void
expired(rdata_t *rd, unit_t *u)
{
	if (u->mode == TIMER_GIO_STOPPED)
		return;
	u->expired++;
	if (u->mode == TIMER_GIO_ONCE)
		u->mode = TIMER_GIO_STOPPED;
	u->event_due = TRUE;
	send_event(rd);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t n = cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (n < TIMERS)
		expired(rd, &rd->unit[n]);
}

/* ---- requests ------------------------------------------------------------------ */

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
	finish_unbind(rd);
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

/* The timer of a request that was checked */
static unit_t *
unit_of(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	const udi_gio_rw_params_t *params = cb->tr_params;

	return &rd->unit[params->offset_lo];
}

static void
started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	const udi_gio_rw_params_t *params = cb->tr_params;
	const request_t *r = gcb->scratch;
	unit_t *u = unit_of(cb);
	udi_boolean_t ok = st == UDI_OK && result == 0;

	(void)buf;
	u->mode = ok ? params->offset_hi : TIMER_GIO_STOPPED;
	u->period.ticks = ok ? r->period.ticks : 0;
	u->period.prescale = r->period.prescale;
	u->expired = 0;
	answer(cb, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

static void
stopped(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	(void)buf;
	unit_of(cb)->mode = TIMER_GIO_STOPPED;
	answer(cb, st == UDI_OK && result == 0 ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

static void
have_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	request_t *r = gcb->scratch;
	unit_t *u = unit_of(cb);
	udi_ubit32_t ticks = r->word[S_COUNT];

	(void)buf;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (r->word[S_FLAG] != 0)
		expired(rd, u);		/* no interrupt will tell */
	/* The counter has no value that is as large as the period. */
	if (u->mode == TIMER_GIO_STOPPED || ticks >= u->period.ticks)
		ticks = 0;
	put32(r->bytes, u->mode);
	put32(r->bytes + 4, u->expired);
	put_time(rd, r->bytes + 8, ticks << u->period.prescale);
	put_time(rd, r->bytes + 16, u->period.ticks << u->period.prescale);
	reply(cb, TIMER_GIO_READ_SIZE);
}

static udi_status_t
check(udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need = 0;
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
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (params->offset_lo >= TIMERS || len != need ||
	    (start ? params->offset_hi != TIMER_GIO_ONCE && params->offset_hi != TIMER_GIO_REPEAT :
	     params->offset_hi != 0))
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_status_t st = rd->child_bound ? check(cb) : UDI_STAT_TERMINATED;
	request_t *r = UDI_GCB(cb)->scratch;
	udi_ubit32_t ns;

	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->busy++;
	if (cb->op == TIMER_GIO_OP_LIMITS) {
		put_time(rd, r->bytes, shortest(rd));
		put_time(rd, r->bytes + 8, CLOCKS_MAX);
		reply(cb, TIMER_GIO_LIMITS_SIZE);
		return;
	}
	r->word[S_TIMER] = 4 * params->offset_lo;
	switch (cb->op) {
	case TIMER_GIO_OP_START:
		udi_buf_read(cb->data_buf, 0, TIMER_GIO_START_SIZE, r->bytes);
		ns = get32(r->bytes + 4);
		if (ns >= NS_PER_S || !set_period(rd, &r->period, get32(r->bytes), ns)) {
			answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		r->word[S_TICKS] = r->period.ticks - 1;
		r->word[S_CLOCK] = CLOCK_PRE(r->period.prescale);
		r->word[S_ENABLE] = I_INTERVAL |
			(params->offset_hi == TIMER_GIO_ONCE ? I_ONCE : 0);
		udi_pio_trans(started, UDI_GCB(cb), rd->regs, L_START, NULL, NULL);
		return;
	case TIMER_GIO_OP_STOP:
		udi_pio_trans(stopped, UDI_GCB(cb), rd->regs, L_STOP, NULL, NULL);
		return;
	default:
		udi_pio_trans(have_read, UDI_GCB(cb), rd->regs, L_READ, NULL, NULL);
		return;
	}
}

/* ---- the client's bind ------------------------------------------------------------ */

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
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), TIMERS, 0, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_memset(rd->unit, 0, sizeof rd->unit);
	/* The timers are off, by the probe or the last unbind. */
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit8_t i;

	rd->child_bound = FALSE;
	for (i = 0; i < TIMERS; i++) {
		rd->unit[i].mode = TIMER_GIO_STOPPED;
		rd->unit[i].event_due = FALSE;
	}
	rd->child_unbind = cb;
	finish_unbind(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("cdnsttc: bind failed: %s\n", problem);
	else
		udi_debug_printf("cdnsttc: 3 timers, %u Hz\n", (unsigned)rd->clock);
	rd->running = st == UDI_OK;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < TIMERS; i++)
		rd->intr_channel[i] = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* The next interrupt. rd->attached counts them, and is its timer. */
static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
attach_next(rdata_t *rd)
{
	if (rd->attached == TIMERS) {
		bind_done(rd, NULL, UDI_OK);
		return;
	}
	rd->n_intr_cbs = 0;
	udi_pio_map(intr_mapped, UDI_GCB(rd->bus_cb), 0, 0, REG_SIZE,
		    intr_lists[rd->attached], NELEM(intr0),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_cbs < INTR_CBS)
		udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT,
			     rd->intr_channel[rd->attached - 1]);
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
	udi_cb_alloc(got_intr_cb, UDI_GCB(rd->bus_cb), CB_INTR_EVENT,
		     rd->intr_channel[rd->attached++]);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = rd->attached;
	a->min_event_pend = INTR_CBS;
	a->preprocessing_handle = rd->intr_regs;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel[rd->attached] = channel;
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
	/* The spawn index tells the two ends of one channel from another's. */
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, rd->attached, OPS_INTR,
			  rd);
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		bind_done(rd, "no timers", UDI_STAT_CANNOT_BIND);
		return;
	}
	attach_next(rd);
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
	udi_pio_trans(probed, gcb, h, L_PROBE, NULL, NULL);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(rd->attr) < TIMERS) {
		bind_done(rd, "too few interrupts", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < REG_SIZE) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_nirq, gcb, UDI_X_PLAT_A_NIRQ, 0, rd->attr, sizeof rd->attr);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->clock = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;
	if (rd->clock < CLOCK_MIN || rd->clock > CLOCK_MAX) {
		bind_done(rd, "no or an impossible clock frequency", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr, sizeof rd->attr);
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
	udi_instance_attr_get(got_clock, UDI_GCB(cb), UDI_X_PLAT_A_CLOCK_FREQUENCY, 0,
			      rd->attr, sizeof rd->attr);
}

/* ---- unbind ---------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	udi_ubit8_t i;

	/* The environment closes only bind channels by itself. */
	for (i = 0; i < TIMERS; i++)
		if (rd->intr_channel[i] != UDI_NULL_CHANNEL)
			udi_channel_close(rd->intr_channel[i]);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("cdnsttc: unbound after %u interrupts\n", (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
quiet_again(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	udi_bus_unbind_req(UDI_MCB(gcb, udi_bus_bind_cb_t));
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)(rd->attached - 1);
	udi_intr_detach_req(d);
}

static void
detach_next(rdata_t *rd)
{
	if (rd->attached == 0 && UDI_HANDLE_IS_NULL(rd->regs, udi_pio_handle_t))
		udi_bus_unbind_req(rd->bus_cb);
	else if (rd->attached == 0)	/* the bridge may have armed them since */
		udi_pio_trans(quiet_again, UDI_GCB(rd->bus_cb), rd->regs, L_OFF, NULL, NULL);
	else
		udi_cb_alloc(got_detach_cb, UDI_GCB(rd->bus_cb), CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->attached--;
	detach_next(rd);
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
	/* The child was unbound before, which has stopped all timers. */
	rd->unbind = cb;
	rd->running = FALSE;
	detach_next(rd);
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
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, sizeof (request_t),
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
