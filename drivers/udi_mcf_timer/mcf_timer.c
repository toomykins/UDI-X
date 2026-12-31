/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI driver for two timers of the ColdFire processors, the programmable
 * interrupt timer (PIT) of the MCF5208 and the general-purpose timer of the
 * MCF5206. A child of the platform bus and a udi_gio provider with the
 * operations of ../common/timer/timer_gio.h.
 *
 * Both have a prescaler and a 16-bit counter that starts again by itself, and
 * neither can stop by itself. So the driver stops a timer that is to run once
 * when its interrupt arrives.
 *
 * The interrupt handler clears the flag, and the region counts. The environment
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

#define INTR_CBS	2

/* A shorter period would leave no time for anything but its interrupts. */
#define SHORTEST_PER_S	100000UL	/* 10 us */
#define CLOCK_MIN	1000000UL
#define CLOCK_MAX	1000000000UL
#define NS_PER_S	1000000000UL

/* ---- registers --------------------------------------------------------------- */

/* PIT: 16 bits, big-endian. It counts down. */
#define PCSR		0x00
#define  PCSR_PRE(n)	((udi_ubit32_t)(n) << 8)	/* divides by 2^n more */
#define  PCSR_OVW	0x0010		/* a write to PMR loads the counter */
#define  PCSR_PIE	0x0008
#define  PCSR_PIF	0x0004		/* write 1 to clear */
#define  PCSR_RLD	0x0002		/* start again from PMR, not from 0xFFFF */
#define  PCSR_EN	0x0001
#define  PCSR_RSVD	0xF080		/* read as zero */
#define PMR		0x02		/* a period has PMR + 1 ticks */
#define PCNTR		0x04
#define PIT_SIZE	0x06
#define PIT_PRE_MAX	15

/* The general-purpose timer: 16 bits, big-endian. It counts up. */
#define TMR		0x00
#define  TMR_PS(n)	(((udi_ubit32_t)(n) - 1) << 8)	/* divides by n */
#define  TMR_ORI	0x0010		/* interrupt at the reference */
#define  TMR_FRR	0x0008		/* and start again */
#define  TMR_CLK	0x0002
#define  TMR_CLK16	0x0004		/* the clock divided by 16 */
#define  TMR_RST	0x0001		/* 0: reset */
#define TRR		0x04		/* a period has TRR + 1 ticks */
#define TCN		0x0C
#define TER		0x11		/* 8 bits, write 1 to clear */
#define  TER_REF	0x02
#define  TER_ALL	0x03
#define  TER_RSVD	0xFC		/* read as zero */
#define GPT_SIZE	0x12

#define TICKS_MAX	0x10000UL
#define TEST_PATTERN	0x5AA5

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_CONTROL	0	/* L_START: PCSR or TMR, */
#define S_MODULUS	1	/* and PMR or TRR */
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

/* The lists of the two timers have the same labels. They end with 1 if reserved
 * bits are set, as where nothing answers and the bus reads all ones. */
#define PIT_CHECK	IN(R0, B2, PCSR), MOV(R1, R0), ANDI(R1, PCSR_RSVD), \
			SKIPZ(R1), ENDI(1)
#define PIT_STOP	ANDI(R0, 0xFFFF & ~(PCSR_EN | PCSR_PIE)), ORI(R0, PCSR_PIF), \
			OUT(R0, B2, PCSR)

static udi_pio_trans_t pit_list[] = {
	/* The prescaler is to change only while the timer is off. */
	LABEL(L_START),
	PIT_CHECK, PIT_STOP,
	LOAD(R1, S_CONTROL), OUT(R1, B2, PCSR),
	LOAD(R2, S_MODULUS), OUT(R2, B2, PMR),
	ORI(R1, PCSR_EN | PCSR_PIE), OUT(R1, B2, PCSR),
	ENDI(0),

	LABEL(L_STOP),
	PIT_CHECK, PIT_STOP,
	ENDI(0),

	/* If the flag is set the second value of the counter comes after it, if
	 * not the first value came before it. */
	LABEL(L_READ),
	IN(R2, B2, PCNTR),
	PIT_CHECK,
	ANDI(R0, PCSR_PIF),
	SKIPZ(R0), IN(R2, B2, PCNTR),
	STORE(S_FLAG, R0), STORE(S_COUNT, R2),
	ENDI(0),

	LABEL(L_PROBE),
	PIT_CHECK, PIT_STOP,
	OUTI(B2, PMR, TEST_PATTERN), IN(R1, B2, PMR),
	{ UDI_PIO_XOR + R1, B4, R3 },
	OUTI(B2, PMR, 0xFFFF),
	SKIPZ(R1), ENDI(1),
	ENDI(0)
};

#define GPT_CHECK	IN(R0, B1, TER), MOV(R1, R0), ANDI(R1, TER_RSVD), \
			SKIPZ(R1), ENDI(1)
#define GPT_STOP	OUTI(B2, TMR, 0), OUTI(B1, TER, TER_ALL)

static udi_pio_trans_t gpt_list[] = {
	/* Any write to TCN clears the counter. The reset has done that already,
	 * but QEMU's model leaves it as it was, and loads what is written to TCN
	 * into its own counter, which counts down. It also flags an expiry if that
	 * was 0 at the start. No real one can have happened yet. */
	LABEL(L_START),
	GPT_CHECK, GPT_STOP,
	LOAD(R1, S_CONTROL), LOAD(R2, S_MODULUS),
	OUT(R2, B2, TRR), OUT(R1, B2, TMR), OUT(R2, B2, TCN),
	OUTI(B1, TER, TER_REF),
	ENDI(0),

	LABEL(L_STOP),
	GPT_CHECK, GPT_STOP,
	ENDI(0),

	LABEL(L_READ),
	IN(R2, B2, TCN),
	GPT_CHECK,
	ANDI(R0, TER_REF),
	SKIPZ(R0), IN(R2, B2, TCN),
	STORE(S_FLAG, R0), STORE(S_COUNT, R2),
	ENDI(0),

	LABEL(L_PROBE),
	GPT_CHECK, GPT_STOP,
	OUTI(B2, TRR, TEST_PATTERN), IN(R1, B2, TRR),
	{ UDI_PIO_XOR + R1, B4, R3 },
	OUTI(B2, TRR, 0xFFFF),
	SKIPZ(R1), ENDI(1),
	ENDI(0)
};

/* Interrupt preprocessing: clear the flag, if it is one of ours. */
#define ARM \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),			\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },	\
	ENDI(0),						\
	LABEL(1), LABEL(2), LABEL(3)
#define UNCLAIMED \
	LABEL(9),						\
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),		\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },	\
	ENDI(0)

static udi_pio_trans_t pit_intr_list[] = {
	ARM,
	IN(R0, B2, PCSR),
	MOV(R1, R0), ANDI(R1, PCSR_RSVD), SKIPZ(R1), BR(9),
	MOV(R1, R0), ANDI(R1, PCSR_PIF), SKIPNZ(R1), BR(9),
	MOV(R1, R0), ANDI(R1, PCSR_PIE), SKIPNZ(R1), BR(9),
	OUT(R0, B2, PCSR),
	ENDI(1),
	UNCLAIMED
};

static udi_pio_trans_t gpt_intr_list[] = {
	ARM,
	IN(R0, B1, TER),
	MOV(R1, R0), ANDI(R1, TER_RSVD), SKIPZ(R1), BR(9),
	MOV(R1, R0), ANDI(R1, TER_REF), SKIPNZ(R1), BR(9),
	OUTI(B1, TER, TER_REF),
	ENDI(1),
	UNCLAIMED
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
	udi_ubit32_t	ticks;			/* START: clocks in a period */
	udi_ubit32_t	divisor;		/* and in a tick */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];
} request_t;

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
	udi_boolean_t	pit;			/* or the general-purpose timer */
	udi_ubit32_t	clock;			/* before the prescaler */
	udi_ubit32_t	shortest, longest;	/* periods, in clocks */
	udi_boolean_t	running;

	/* requests, one at a time */
	udi_boolean_t	busy;
	udi_boolean_t	in_next;		/* next_request is looping */
	udi_gio_xfer_cb_t *first, *last;
	udi_boolean_t	starting;		/* the one that runs is a START */

	/* the timer */
	udi_ubit32_t	mode;
	udi_ubit32_t	expired;
	udi_ubit32_t	period, divisor;	/* clocks */
	udi_boolean_t	stop_due;		/* it has run once */

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;	/* waits for the queue and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_boolean_t	event_due;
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
	udi_ubit32_t n;

	if (s > rd->longest / rd->clock)
		return 0;
	/* Neither part is more than 2^31. */
	n = s * rd->clock + scale(ns, rd->clock, NS_PER_S);
	return n > rd->longest ? 0 : n;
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

/* The smallest divisor that lets the period fit the counter gives the period
 * that is nearest. */
static void
set_period(rdata_t *rd, request_t *r, udi_ubit32_t clocks)
{
	udi_ubit32_t n = clocks, by = 1, control;

	if (rd->pit) {
		udi_ubit8_t pre = 0;

		while (n > TICKS_MAX) {
			by <<= 1;
			pre++;
			n = (clocks + by / 2) / by;
		}
		control = PCSR_PRE(pre) | PCSR_OVW | PCSR_RLD | PCSR_PIF;
	} else {
		control = TMR_ORI | TMR_FRR | TMR_RST | TMR_CLK;
		by = (clocks + TICKS_MAX - 1) / TICKS_MAX;
		if (by > 256) {
			control ^= TMR_CLK | TMR_CLK16;
			by = (clocks / 16 + TICKS_MAX - 1) / TICKS_MAX;
			control |= TMR_PS(by);
			by *= 16;
		} else {
			control |= TMR_PS(by);
		}
		n = (clocks + by / 2) / by;
		if (n > TICKS_MAX)
			n = TICKS_MAX;
	}
	r->word[S_CONTROL] = control;
	r->word[S_MODULUS] = n - 1;
	r->ticks = n * by;
	r->divisor = by;
}

/* ---- events ------------------------------------------------------------------------ */

static void
send_event(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;

	if (cb == NULL || !rd->event_due || !rd->child_bound)
		return;
	rd->event_due = FALSE;
	rd->event_cb = NULL;
	cb->event_code = 0;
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

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (rd->mode == TIMER_GIO_STOPPED || rd->starting)
		return;
	rd->expired++;
	if (rd->mode == TIMER_GIO_ONCE) {
		rd->mode = TIMER_GIO_STOPPED;
		rd->stop_due = TRUE;
	}
	rd->event_due = TRUE;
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

static void
started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	const udi_gio_rw_params_t *params = cb->tr_params;
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	request_t *r = gcb->scratch;

	(void)buf;
	rd->starting = FALSE;
	rd->mode = TIMER_GIO_STOPPED;
	rd->expired = 0;
	rd->period = 0;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->mode = params->offset_hi;
	rd->period = r->ticks;
	rd->divisor = r->divisor;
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
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	request_t *r = gcb->scratch;
	udi_ubit32_t mode = rd->mode, expired = rd->expired, ticks = r->word[S_COUNT];

	(void)buf;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (mode != TIMER_GIO_STOPPED && r->word[S_FLAG] != 0) {
		expired++;		/* the interrupt is still to come */
		if (mode == TIMER_GIO_ONCE)
			mode = TIMER_GIO_STOPPED;
	}
	if (mode == TIMER_GIO_STOPPED)
		ticks = 0;
	else if (ticks >= rd->period / rd->divisor)
		ticks = 0;		/* no such value: the device is wrong */
	else if (rd->pit)
		ticks = rd->period / rd->divisor - 1 - ticks;
	put32(r->bytes, mode);
	put32(r->bytes + 4, expired);
	put_time(rd, r->bytes + 8, ticks * rd->divisor);
	put_time(rd, r->bytes + 16, rd->period);
	reply(cb, TIMER_GIO_READ_SIZE);
}

/* Check a request when its turn has come, and run it. */
static void
run(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	request_t *r = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need = 0;
	udi_ubit32_t mode = params->offset_hi, s, ns, clocks;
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
	if (params->offset_lo != 0 || len != need ||
	    (start ? mode != TIMER_GIO_ONCE && mode != TIMER_GIO_REPEAT : mode != 0)) {
		answer(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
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
		set_period(rd, r, clocks);
		rd->starting = TRUE;
		udi_pio_trans(started, UDI_GCB(cb), rd->regs, L_START, NULL, NULL);
		return;
	case TIMER_GIO_OP_STOP:
		rd->mode = TIMER_GIO_STOPPED;
		udi_pio_trans(stopped, UDI_GCB(cb), rd->regs, L_STOP, NULL, NULL);
		return;
	default:
		udi_pio_trans(have_read, UDI_GCB(cb), rd->regs, L_READ, NULL, NULL);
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
	rd->busy = FALSE;
	udi_gio_unbind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

/* Start whatever is due. FALSE if there is nothing. */
static udi_boolean_t
start_next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->first;
	udi_gio_bind_cb_t *unbind = rd->child_unbind;

	if (rd->stop_due) {
		rd->stop_due = FALSE;
		rd->busy = TRUE;
		udi_pio_trans(stopped_once, UDI_GCB(rd->bus_cb), rd->regs, L_STOP,
			      NULL, NULL);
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
		rd->mode = TIMER_GIO_STOPPED;
		rd->busy = TRUE;
		udi_pio_trans(quiet, UDI_GCB(unbind), rd->regs, L_STOP, NULL, NULL);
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
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 1, 0, UDI_OK);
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
	rd->event_due = FALSE;
	rd->mode = TIMER_GIO_STOPPED;		/* by the probe or the last unbind */
	rd->expired = 0;
	rd->period = 0;
	rd->divisor = 1;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	rd->event_due = FALSE;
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
		udi_debug_printf("udi_mcf_timer: bind failed: %s\n", problem);
	else
		udi_debug_printf("udi_mcf_timer: %s, %u Hz\n",
				 rd->pit ? "PIT" : "general-purpose timer",
				 (unsigned)rd->clock);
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
	if (rd->pit)
		udi_pio_map(intr_mapped, gcb, 0, 0, PIT_SIZE, pit_intr_list,
			    NELEM(pit_intr_list), UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
	else
		udi_pio_map(intr_mapped, gcb, 0, 0, GPT_SIZE, gpt_intr_list,
			    NELEM(gpt_intr_list), UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		bind_done(rd, "no such timer", UDI_STAT_CANNOT_BIND);
		return;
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
	udi_pio_trans(probed, gcb, h, L_PROBE, NULL, NULL);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 &&
	    UDI_ATTR32_GET(rd->attr) < (rd->pit ? PIT_SIZE : GPT_SIZE)) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->pit)
		udi_pio_map(regs_mapped, gcb, 0, 0, PIT_SIZE, pit_list, NELEM(pit_list),
			    UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else
		udi_pio_map(regs_mapped, gcb, 0, 0, GPT_SIZE, gpt_list, NELEM(gpt_list),
			    UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	rd->longest = rd->pit ? TICKS_MAX << PIT_PRE_MAX : TICKS_MAX * 256 * 16;
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->pit = type == UDI_ATTR_STRING &&
		udi_strcmp((const char *)rd->attr, "fsl,mcf5208-pit") == 0;
	udi_instance_attr_get(got_clock, gcb, "plat_clock_frequency", 0, rd->attr,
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
	udi_instance_attr_get(got_name, UDI_GCB(cb), "compatible", 0, rd->attr,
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
	udi_debug_printf("udi_mcf_timer: unbound after %u interrupts\n", (unsigned)rd->n_intr);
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
	/* The child was unbound before, which has stopped the timer. */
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
