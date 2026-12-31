/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sunxi_timer/sxitimer.c -- UDI driver for the timers of
 * Allwinner's processors: 32-bit counters behind the 24 MHz crystal, each with
 * its own prescaler and interrupt line. A udi_gio provider with the shared
 * timer operations (common/timer/timer_gio.h). See PROVENANCE.md. One region,
 * strict C90.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. The environment runs the transactions of a
 * handle one after the other, so the driver needs no queue. The interrupt
 * preprocessing has handles of its own. It only clears the flag of its timer,
 * and the region counts.
 *
 * A timer does not wait for the region. If it expires while its last interrupt
 * is still on the way, the preprocessing turns its interrupt off and leaves the
 * flag. The bridge arms the interrupt again when the region has caught up.
 *
 * The environment hands interrupts and the completions of register accesses to
 * the region in the order in which they happened. The count relies on that: it
 * starts at 0 when a START completes, as every interrupt before that is of an
 * earlier run, and at the end of a READ only what the hardware still flags is
 * not counted.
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

#define TIMERS_MAX	5
#define INTR_CBS	2		/* for each timer */

/* Registers. Bit N of the first two is timer N. In the A10 and the R40 bit 8
 * is the watchdog, which belongs to another driver. */
#define TMR_IRQ_EN	0x00
#define TMR_IRQ_STA	0x04		/* write 1 to clear */
#define TMR_CTRL(n)	(0x10 + 0x10 * (n))
#define  CTRL_EN	0x01		/* counts down */
#define  CTRL_RELOAD	0x02		/* from TMR_INTV */
#define  CTRL_OSC24M	0x04
#define  CTRL_PRESCALE(p) ((udi_ubit32_t)(p) << 4)	/* divides by 1 << p */
#define  CTRL_SINGLE	0x80		/* EN clears itself at 0 */
#define  CTRL_IDLE	CTRL_OSC24M	/* the reset value */
#define INTV		0x04		/* from TMR_CTRL */
#define CUR		0x08

#define HZ		24000000UL
#define PRESCALE_MAX	7
#define TICKS_MAX	0xFFFFFFFFUL
#define SHORTEST	(HZ / 100000)	/* 10 us. Less would leave no time for
					 * anything but the interrupts */
#define NS_PER_S	1000000000UL

/* A timer that was stopped may start again after two ticks. At the slowest they
 * take 10.7 us. */
#define OFF_US		11

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_BASE		0	/* offset of the timer's TMR_CTRL */
#define S_BIT		1	/* its bit in TMR_IRQ_STA */
#define S_TICKS		2	/* L_START */
#define S_CONTROL	3
#define S_FLAG		1	/* L_READ returns: an expiry nobody has taken */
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
#define AND(r, by)	{ UDI_PIO_AND + (r), B4, (by) }
#define XOR(r, by)	{ UDI_PIO_XOR + (r), B4, (by) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the same with the register's offset in a CPU register */
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

/* R4 <- the timer's registers. An absent device reads as all ones. */
#define SELECT \
	LOAD(R4, S_BASE), IN_AT(R1, R4), SKIPNNEG(R1), ENDI(1)
/* Stop the selected timer, and forget that it has expired. */
#define STOP \
	IMM(R0, CTRL_IDLE), OUT_AT(R0, R4), LOAD(R1, S_BIT), OUT(R1, TMR_IRQ_STA)

/* All timers off, around the lines that stop them one by one. The bits of
 * TMR_IRQ_EN above 15 do not exist. */
#define OFF_BEGIN(all) \
	IN(R1, TMR_IRQ_EN), ANDI(R1, 0xFFFF & ~(all)), OUT(R1, TMR_IRQ_EN), \
	IMM(R0, CTRL_IDLE)
#define OFF_END(all) \
	IMM(R1, all), OUT(R1, TMR_IRQ_STA), \
	IN(R1, TMR_CTRL(0)), XOR(R1, R0), SKIPZ(R1), ENDI(1)
#define OFF_A10 \
	OFF_BEGIN(0x3F), \
	OUT(R0, TMR_CTRL(0)), OUT(R0, TMR_CTRL(1)), OUT(R0, TMR_CTRL(2)), \
	OUT(R0, TMR_CTRL(4)), OUT(R0, TMR_CTRL(5)), \
	OFF_END(0x3F)
#define OFF_A23 \
	OFF_BEGIN(0x03), \
	OUT(R0, TMR_CTRL(0)), OUT(R0, TMR_CTRL(1)), \
	OFF_END(0x03)
#define ON(timers) \
	IN(R1, TMR_IRQ_EN), ORI(R1, timers), OUT(R1, TMR_IRQ_EN)

#define L_START		1
#define L_STOP		2
#define L_READ		3
#define L_OFF_A10	4
#define L_ON_A10	5
#define L_OFF_A23	6
#define L_ON_A23	7

/* Each list ends with 0, or with 1 if the registers are not those of a timer. */
static udi_pio_trans_t reg_list[] = {
	LABEL(L_START),
	SELECT, STOP, { UDI_PIO_DELAY, 0, OFF_US },
	LOAD(R1, S_TICKS), ADDI(R4, INTV), OUT_AT(R1, R4),
	LOAD(R1, S_CONTROL), LOAD(R4, S_BASE), OUT_AT(R1, R4),
	ENDI(0),

	LABEL(L_STOP),
	SELECT, STOP,
	ENDI(0),

	/* If the flag is set the second value of the counter comes after it, if
	 * not the first value came before it. */
	LABEL(L_READ),
	SELECT, ADDI(R4, CUR), IN_AT(R2, R4),
	IN(R0, TMR_IRQ_STA), LOAD(R3, S_BIT), AND(R0, R3),
	SKIPZ(R0), IN_AT(R2, R4),
	STORE(S_FLAG, R0), STORE(S_COUNT, R2),
	ENDI(0),

	LABEL(L_OFF_A10), OFF_A10, ENDI(0),
	LABEL(L_ON_A10), OFF_A10, ON(0x37), ENDI(0),
	LABEL(L_OFF_A23), OFF_A23, ENDI(0),
	LABEL(L_ON_A23), OFF_A23, ON(0x03), ENDI(0)
};

/* Interrupt preprocessing for the line of timer n, which other devices may
 * share. The result is its number for the client. Label 0 arms, 1 is an
 * interrupt, and 2 and 3 are one without a control block to spare. */
#define ANSWER(flags) \
	IMM(R0, flags), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 }, \
	ENDI(0)
/* R0 <- the timer's bit, if it is its interrupt */
#define CLAIM(n) \
	IN(R0, TMR_IRQ_STA), SKIPNNEG(R0), BR(9), \
	IN(R1, TMR_IRQ_EN), AND(R0, R1), ANDI(R0, 1 << (n)), SKIPNZ(R0), BR(9)
#define INTR_LIST(n, number) { \
	IN(R1, TMR_IRQ_EN), ORI(R1, 1 << (n)), OUT(R1, TMR_IRQ_EN), \
	ANSWER(UDI_INTR_NO_EVENT), \
	LABEL(1), \
	CLAIM(n), OUT(R0, TMR_IRQ_STA), \
	ENDI(number), \
	LABEL(2), LABEL(3), \
	CLAIM(n), IN(R1, TMR_IRQ_EN), ANDI(R1, 0xFFFF & ~(1 << (n))), OUT(R1, TMR_IRQ_EN), \
	ANSWER(UDI_INTR_NO_EVENT), \
	LABEL(9), \
	ANSWER(UDI_INTR_UNCLAIMED) \
}
static udi_pio_trans_t intr0[] = INTR_LIST(0, 0);
static udi_pio_trans_t intr1[] = INTR_LIST(1, 1);
static udi_pio_trans_t intr2[] = INTR_LIST(2, 2);
static udi_pio_trans_t intr4[] = INTR_LIST(4, 3);
static udi_pio_trans_t intr5[] = INTR_LIST(5, 4);

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- models ------------------------------------------------------------------ */

typedef struct {
	const char	*compatible;
	udi_ubit8_t	timers;		/* the first so many of timers[] */
	udi_ubit8_t	lines;		/* interrupts of the node */
	udi_ubit8_t	size;		/* bytes of registers used */
	udi_index_t	off, on;
} model_t;

static const model_t models[] = {
	{ "allwinner,sun4i-a10-timer", 5, 6, TMR_CTRL(5) + CUR + 4, L_OFF_A10, L_ON_A10 },
	{ "allwinner,sun8i-a23-timer", 2, 2, TMR_CTRL(1) + CUR + 4, L_OFF_A23, L_ON_A23 }
};

/* Timer 3 of the A10 is another kind: it has only the 32 kHz clock, and its
 * counter cannot be read. */
static const struct {
	udi_ubit8_t	n;		/* in the manual */
	udi_pio_trans_t	*intr;
} timers[TIMERS_MAX] = {
	{ 0, intr0 }, { 1, intr1 }, { 2, intr2 }, { 4, intr4 }, { 5, intr5 }
};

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
	udi_ubit32_t	seen_in, seen;	/* expired and ticks in the last READ */
	udi_boolean_t	event_due;
} unit_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	const model_t	*model;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel[TIMERS_MAX];
	udi_ubit8_t	attached;		/* interrupts */
	udi_ubit8_t	n_intr_cbs;		/* of the last one */
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_boolean_t	running;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests in the environment */
	udi_gio_bind_cb_t *child_unbind;	/* waits for them and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	unit_t		unit[TIMERS_MAX];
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
	udi_pio_trans(quiet, UDI_GCB(cb), rd->regs, rd->model->off, NULL, NULL);
}

/* ---- times ----------------------------------------------------------------------- */

/*
 * Turn a period into ticks. The smallest prescaler that lets it fit the counter
 * gives the period that is nearest. FALSE: out of the limits.
 *
 * UDI has no 64-bit type. A second is a whole number of ticks with every
 * prescaler, and 125 ns are 3 of the undivided ones, so 32 bits will do.
 */
static udi_boolean_t
set_period(period_t *p, udi_ubit32_t s, udi_ubit32_t ns)
{
	udi_ubit32_t part = (ns * 3 + 62) / 125, rate, more;
	udi_ubit8_t i;

	if (s == 0 && part < SHORTEST)
		return FALSE;
	for (i = 0; i <= PRESCALE_MAX; i++) {
		rate = HZ >> i;
		more = (part + ((1UL << i) >> 1)) >> i;
		if (s <= (TICKS_MAX - more) / rate) {
			p->ticks = s * rate + more;
			p->prescale = i;
			return TRUE;
		}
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

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* The time that so many ticks take, to the nearest nanosecond. */
static void
put_time(udi_ubit8_t *p, udi_ubit32_t ticks, udi_ubit8_t prescale)
{
	udi_ubit32_t rate = HZ >> prescale;

	put32(p, ticks / rate);
	put32(p + 4, (ticks % rate * (125UL << prescale) + 1) / 3);
}

/*
 * Ticks since the start or the last expiry. The flag is set when the counter
 * arrives at 0. That value without a flag comes right after an expiry that was
 * counted already, or, in an emulator, right before the next one. It is the
 * end of the period if a READ has seen an earlier part of it.
 */
static udi_ubit32_t
elapsed(unit_t *u, udi_ubit32_t expired, udi_ubit32_t count)
{
	udi_ubit32_t n = count > u->period.ticks ? 0 : u->period.ticks - count;

	if (count == 0)
		n = u->seen_in == expired && u->seen != 0 ? n - 1 : 0;
	u->seen_in = expired;
	u->seen = n;
	return n;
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
	for (i = 1; i <= TIMERS_MAX; i++) {
		n = (udi_ubit8_t)((rd->last + i) % TIMERS_MAX);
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

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	unit_t *u = &rd->unit[cb->intr_result];

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (u->mode == TIMER_GIO_STOPPED)
		return;
	u->expired++;
	if (u->mode == TIMER_GIO_ONCE)
		u->mode = TIMER_GIO_STOPPED;
	u->event_due = TRUE;
	send_event(rd);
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
	u->expired = u->seen_in = u->seen = 0;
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
	request_t *r = gcb->scratch;
	unit_t *u = unit_of(cb);
	udi_ubit32_t mode = u->mode, expired = u->expired;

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
	put32(r->bytes, mode);
	put32(r->bytes + 4, expired);
	put_time(r->bytes + 8, mode == TIMER_GIO_STOPPED ? 0 :
		 elapsed(u, expired, r->word[S_COUNT]), u->period.prescale);
	put_time(r->bytes + 16, u->period.ticks, u->period.prescale);
	reply(cb, TIMER_GIO_READ_SIZE);
}

static udi_status_t
check(rdata_t *rd, udi_gio_xfer_cb_t *cb)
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
	if (params->offset_lo >= rd->model->timers || len != need ||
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
	udi_status_t st = rd->child_bound ? check(rd, cb) : UDI_STAT_TERMINATED;
	request_t *r = UDI_GCB(cb)->scratch;
	udi_ubit32_t ns;

	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->busy++;
	if (cb->op == TIMER_GIO_OP_LIMITS) {
		put_time(r->bytes, SHORTEST, 0);
		put_time(r->bytes + 8, TICKS_MAX, PRESCALE_MAX);
		reply(cb, TIMER_GIO_LIMITS_SIZE);
		return;
	}
	r->word[S_BASE] = TMR_CTRL((udi_ubit32_t)timers[params->offset_lo].n);
	r->word[S_BIT] = 1UL << timers[params->offset_lo].n;
	switch (cb->op) {
	case TIMER_GIO_OP_START:
		udi_buf_read(cb->data_buf, 0, TIMER_GIO_START_SIZE, r->bytes);
		ns = get32(r->bytes + 4);
		if (ns >= NS_PER_S || !set_period(&r->period, get32(r->bytes), ns)) {
			answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		r->word[S_TICKS] = r->period.ticks;
		r->word[S_CONTROL] = CTRL_EN | CTRL_RELOAD | CTRL_OSC24M |
			CTRL_PRESCALE(r->period.prescale) |
			(params->offset_hi == TIMER_GIO_ONCE ? CTRL_SINGLE : 0);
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
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), rd->model->timers, 0, UDI_OK);
}

static void
turned_on(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		rd->child_bound = FALSE;
		udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 0, 0, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_cb_alloc(got_event_cb, gcb, CB_GIO_EVENT, gcb->channel);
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
	udi_pio_trans(turned_on, UDI_GCB(cb), rd->regs, rd->model->on, NULL, NULL);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit8_t i;

	rd->child_bound = FALSE;
	for (i = 0; i < TIMERS_MAX; i++) {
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
		udi_debug_printf("udi_sunxi_timer: bind failed: %s\n", problem);
	else
		udi_debug_printf("udi_sunxi_timer: %u timers\n", (unsigned)rd->model->timers);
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
	for (i = 0; i < TIMERS_MAX; i++)
		rd->intr_channel[i] = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* The next interrupt. rd->attached counts them, and is its timer. */
static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
attach_next(rdata_t *rd)
{
	if (rd->attached == rd->model->timers) {
		bind_done(rd, NULL, UDI_OK);
		return;
	}
	rd->n_intr_cbs = 0;
	udi_pio_map(intr_mapped, UDI_GCB(rd->bus_cb), 0, 0, rd->model->size,
		    timers[rd->attached].intr, NELEM(intr0),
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
	a->interrupt_idx = timers[rd->attached].n;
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
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, timers[rd->attached].n,
			  OPS_INTR, rd);
}

static void
turned_off(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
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
	udi_pio_trans(turned_off, gcb, h, rd->model->off, NULL, NULL);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(rd->attr) < rd->model->lines) {
		bind_done(rd, "too few interrupts", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, rd->model->size, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < rd->model->size) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_nirq, gcb, UDI_X_PLAT_A_NIRQ, 0, rd->attr, sizeof rd->attr);
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t i;

	if (type != UDI_ATTR_STRING || length == 0)
		rd->attr[0] = 0;
	rd->attr[sizeof rd->attr - 1] = 0;
	for (i = 0; i < NELEM(models); i++)
		if (udi_strcmp((const char *)rd->attr, models[i].compatible) == 0)
			rd->model = &models[i];
	if (rd->model == NULL) {
		bind_done(rd, "unknown device", UDI_STAT_CANNOT_BIND);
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
	udi_instance_attr_get(got_compatible, UDI_GCB(cb), UDI_X_PLAT_A_COMPATIBLE, 0,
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
	for (i = 0; i < TIMERS_MAX; i++)
		if (rd->intr_channel[i] != UDI_NULL_CHANNEL)
			udi_channel_close(rd->intr_channel[i]);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_sunxi_timer: unbound after %u interrupts\n", (unsigned)rd->n_intr);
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
	d->interrupt_idx = timers[rd->attached - 1].n;
	udi_intr_detach_req(d);
}

static void
detach_next(rdata_t *rd)
{
	if (rd->attached == 0 && UDI_HANDLE_IS_NULL(rd->regs, udi_pio_handle_t))
		udi_bus_unbind_req(rd->bus_cb);
	else if (rd->attached == 0)	/* the bridge may have armed them since */
		udi_pio_trans(quiet_again, UDI_GCB(rd->bus_cb), rd->regs, rd->model->off, NULL, NULL);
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
