/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A general-purpose timer of the STM32F2 and F4, TIM2 to TIM5, with the
 * operations of ../common/timer/timer_gio.h. It counts up at the timer clock
 * divided by PSC + 1, and the update after ARR is the expiry. TIM2 and TIM5
 * have 32 bits, the others 16. The driver sees which by writing ARR.
 *
 * The capture and compare channels are not used, except that CCR1 holds the
 * number of the current start. The interrupt list returns it, so an expiry of
 * an earlier start that is still on its way is not counted for the next one.
 */
#include "periph.h"
#include "../common/timer/timer_gio.h"

/* Registers (RM0090, 18.4) */
#define R_CR1		0x00
#define  CR1_CEN	0x01
#define  CR1_URS	0x04		/* EGR causes no interrupt */
#define  CR1_OPM	0x08		/* stop at the update */
#define R_DIER		0x0C
#define  DIER_UIE	0x01
#define R_SR		0x10		/* write 0 to clear */
#define  SR_UIF		0x01
#define  SR_ZERO_SHIFT	13		/* the bits from here on are 0 */
#define R_EGR		0x14
#define  EGR_UG		0x01		/* load PSC, start from 0 */
#define R_CNT		0x24
#define R_PSC		0x28
#define R_ARR		0x2C
#define R_CCR1		0x34
#define REG_SIZE	0x54

#define TEST		0x5AC3
#define SHORTEST_PER_S	50000UL		/* 20 us */
#define PSC_MAX		65536UL
#define INTR_EVENTS	4

#define M_PSC		0
#define M_ARR		1
#define M_NUMBER	2		/* of the start */
#define M_CONTROL	3		/* CR1 without CEN */
#define M_FLAG		4
#define M_COUNT		5

#define L_START		3
#define L_STOP		4
#define L_READ		5

/* R0 has SR. */
#define CHECK_SR	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 }, \
			SHR(R1, SR_ZERO_SHIFT), SKIPZ(R1), ENDI(PIO_ABSENT)
#define STOP		OUTI(R_CR1, 0), OUTI(R_DIER, 0), OUTI(R_SR, 0)

static udi_pio_trans_t timer_regs[] = {
	/* Without its clock from the RCC the device reads as zero and ignores
	 * writes. TIM6 and TIM7 have no CCR1. */
	LABEL(L_PROBE),
	IN(R0, R_SR), CHECK_SR, STOP,
	/* A timer without one-pulse mode cannot stop by itself. */
	OUTI(R_CR1, CR1_OPM), IN(R0, R_CR1), ADDI(R0, 0x10000L - CR1_OPM),
	SKIPZ(R0), ENDI(PIO_ABSENT),
	OUTI(R_CR1, 0),
	OUTI(R_CCR1, TEST), IN(R0, R_CCR1), ADDI(R0, 0x10000L - TEST),
	SKIPZ(R0), ENDI(PIO_ABSENT),
	OUTI(R_CCR1, 0),
	IMM(R0, 0), DEC(R0), OUT(R0, R_ARR), IN(R0, R_ARR), STORE(M_ARR, R0),
	ENDI(PIO_OK),

	LABEL(L_QUIET),
	STOP,
	ENDI(PIO_OK),

	LABEL(L_START),
	IN(R0, R_SR), CHECK_SR, STOP,
	LOAD(R0, M_NUMBER), OUT(R0, R_CCR1),
	LOAD(R0, M_PSC), OUT(R0, R_PSC),
	LOAD(R0, M_ARR), OUT(R0, R_ARR),
	LOAD(R2, M_CONTROL), OUT(R2, R_CR1),
	OUTI(R_EGR, EGR_UG), OUTI(R_SR, 0), OUTI(R_DIER, DIER_UIE),
	ORI(R2, CR1_CEN), OUT(R2, R_CR1),
	ENDI(PIO_OK),

	LABEL(L_STOP),
	IN(R0, R_SR), CHECK_SR, STOP,
	LOAD(R0, M_NUMBER), OUT(R0, R_CCR1),
	ENDI(PIO_OK),

	/* If the flag is set the second value of the counter comes after it, if
	 * not the first came before it. */
	LABEL(L_READ),
	IN(R2, R_CNT),
	IN(R0, R_SR), CHECK_SR,
	ANDI(R0, SR_UIF), SKIPZ(R0), IN(R2, R_CNT),
	STORE(M_FLAG, R0), STORE(M_COUNT, R2),
	ENDI(PIO_OK)
};

/* Clear the flag, switch off a timer that was to run once, and return the
 * number of the start, which is not 0. */
static udi_pio_trans_t timer_intr[] = {
	INTR_ARM,
	IN(R0, R_SR), { UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 },
	SHR(R1, SR_ZERO_SHIFT), SKIPZ(R1), BR(9),
	IN(R1, R_DIER), AND(R0, R1), ANDI(R0, SR_UIF), SKIPNZ(R0), BR(9),
	OUTI(R_SR, 0),
	IN(R0, R_CR1), ANDI(R0, CR1_OPM), SKIPNZ(R0), BR(8),
	OUTI(R_CR1, 0), OUTI(R_DIER, 0),
	LABEL(8),
	IN(R0, R_SR),				/* the write has arrived */
	IN(R0, R_CCR1),
	{ UDI_PIO_END, B2, R0 },
	INTR_UNCLAIMED
};

/* ---- arithmetic ------------------------------------------------------------------- */

/* The product is below 2^64, and C90 has no type for it. */
static wide_t
multiply(udi_ubit32_t a, udi_ubit32_t b)
{
	udi_ubit32_t low = (a & 0xFFFF) * (b & 0xFFFF);
	udi_ubit32_t mid = (a >> 16) * (b & 0xFFFF) + (low >> 16);
	udi_ubit32_t mid2 = (a & 0xFFFF) * (b >> 16) + (mid & 0xFFFF);
	wide_t w;

	w.hi = (a >> 16) * (b >> 16) + (mid >> 16) + (mid2 >> 16);
	w.lo = mid2 << 16 | (low & 0xFFFF);
	return w;
}

static wide_t
add(wide_t w, udi_ubit32_t n)
{
	w.lo += n;
	w.hi += w.lo < n;
	return w;
}

/* w / d, and the remainder. d is below 2^31. */
static wide_t
divide(wide_t w, udi_ubit32_t d, udi_ubit32_t *rest)
{
	udi_ubit32_t r = 0;
	int i;

	for (i = 0; i < 64; i++) {
		r = r << 1 | w.hi >> 31;
		w.hi = w.hi << 1 | w.lo >> 31;
		w.lo <<= 1;
		if (r >= d) {
			r -= d;
			w.lo |= 1;
		}
	}
	*rest = r;
	return w;
}

static udi_boolean_t
less(wide_t a, wide_t b)
{
	return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo);
}

#define GIGA	1000000000UL

/* Clocks of the timer to seconds and nanoseconds, rounded down, or up. */
static void
put_time(udi_ubit8_t *to, wide_t clocks, udi_ubit32_t hz, udi_boolean_t up)
{
	udi_ubit32_t rest, ns, more;
	wide_t s = divide(clocks, hz, &rest);

	ns = divide(multiply(rest, GIGA), hz, &more).lo;
	if (up && more != 0 && ++ns == GIGA) {
		ns = 0;
		s = add(s, 1);
	}
	put32(to, s.hi != 0 ? 0xFFFFFFFFUL : s.lo);
	put32(to + 4, ns);
}

static wide_t
from_time(udi_ubit32_t s, udi_ubit32_t ns, udi_ubit32_t hz)
{
	udi_ubit32_t rest;
	wide_t w = multiply(s, hz);

	/* ns * hz / 10^9, to the nearest, is not above hz */
	return add(w, divide(add(multiply(ns, hz), GIGA / 2), GIGA, &rest).lo);
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* ---- the timer ---------------------------------------------------------------------- */

static const char *
configured(periph_t *p)
{
	if (p->clock < 1000000UL || p->clock > GIGA)
		return "clock frequency unknown";
	/* TIM1 and TIM8 have four, and more registers to set. */
	if (p->n_irq != 1)
		return "a timer with one interrupt is expected";
	p->n_intr = 1;
	return NULL;
}

/* The end of the bind: L_PROBE has left the most that ARR can hold. */
static udi_boolean_t
bind_step(periph_t *p, udi_ubit32_t step)
{
	stm32_timer_t *t = &p->timer;

	(void)step;
	t->arr_max = p->mem[M_ARR] == 0xFFFFFFFFUL ? 0xFFFFFFFFUL : 0xFFFF;
	t->most = add(multiply(t->arr_max, PSC_MAX), PSC_MAX);
	t->least.hi = 0;
	t->least.lo = p->clock / SHORTEST_PER_S + (p->clock % SHORTEST_PER_S != 0);
	return FALSE;
}

static udi_pio_trans_t *
intr_list(udi_ubit8_t n)
{
	(void)n;
	return timer_intr;
}

static void
intr(periph_t *p, udi_intr_event_cb_t *cb)
{
	stm32_timer_t *t = &p->timer;
	udi_boolean_t now = cb->intr_result == t->number && t->mode != TIMER_GIO_STOPPED;

	udi_intr_event_rdy(cb);
	if (!now)
		return;
	t->expiries++;
	if (t->mode == TIMER_GIO_ONCE)
		t->mode = TIMER_GIO_STOPPED;
	periph_events(p, 1);
}

/* Turn the time in the request into register values. */
static udi_status_t
prepare(periph_t *p, udi_ubit32_t mode)
{
	stm32_timer_t *t = &p->timer;
	udi_ubit8_t bytes[TIMER_GIO_START_SIZE];
	udi_ubit32_t divisor, rest;
	wide_t clocks, count;

	udi_buf_read(p->g.req->data_buf, 0, sizeof bytes, bytes);
	if (get32(bytes + 4) >= GIGA)
		return UDI_STAT_NOT_UNDERSTOOD;
	clocks = from_time(get32(bytes), get32(bytes + 4), p->clock);
	if (less(clocks, t->least) || less(t->most, clocks))
		return UDI_STAT_NOT_UNDERSTOOD;
	/* the smallest divisor that lets the counter hold the rest */
	if (t->arr_max == 0xFFFF)
		divisor = (clocks.hi << 16 | clocks.lo >> 16) + ((clocks.lo & 0xFFFF) != 0);
	else
		divisor = clocks.hi + (clocks.lo != 0);
	if (divisor == 0)
		divisor = 1;
	count = divide(add(clocks, divisor / 2), divisor, &rest);
	t->divisor = divisor;
	/* ARR is one less. A count of 2^32 is 0 in lo. */
	t->last = count.lo - 1;
	t->start_mode = mode;
	p->mem[M_PSC] = divisor - 1;
	p->mem[M_ARR] = t->last;
	p->mem[M_CONTROL] = CR1_URS | (mode == TIMER_GIO_ONCE ? CR1_OPM : 0);
	return UDI_OK;
}

/* The timer's clocks in so many counts. */
static wide_t
clocks_in(const stm32_timer_t *t, udi_ubit32_t counts)
{
	return multiply(counts, t->divisor);
}

static void
report(periph_t *p)
{
	stm32_timer_t *t = &p->timer;
	/* The flag is set, or was at the last READ and its interrupt has been
	 * taken but has not got here yet. */
	udi_boolean_t flag = (p->mem[M_FLAG] != 0 && t->mode != TIMER_GIO_STOPPED) ||
			     t->seen_expiries == t->expiries + 1;
	udi_ubit32_t mode = t->mode, expiries = t->expiries + flag;
	udi_ubit32_t counts = p->mem[M_COUNT];

	if (flag && mode == TIMER_GIO_ONCE)
		mode = TIMER_GIO_STOPPED;
	if (mode == TIMER_GIO_STOPPED)
		counts = 0;
	else if (counts > t->last)
		counts = t->last;
	/* An expiry whose interrupt was taken and has not got here yet: the
	 * counter is back near 0. Time must not go back. */
	if (mode != TIMER_GIO_STOPPED && expiries == t->seen_expiries &&
	    counts < t->seen_counts)
		counts = t->seen_counts;
	t->seen_expiries = expiries;
	t->seen_counts = counts;

	put32(p->reply, mode);
	put32(p->reply + 4, expiries);
	put_time(p->reply + 8, clocks_in(t, counts), p->clock, FALSE);
	put_time(p->reply + 16, t->divisor == 0 ? clocks_in(t, 0) :
		 add(clocks_in(t, t->last), t->divisor), p->clock, FALSE);
	periph_reply(p, TIMER_GIO_READ_SIZE);
}

static udi_status_t
start(periph_t *p)
{
	stm32_timer_t *t = &p->timer;
	udi_ubit32_t mode;
	udi_size_t len = DATA_LEN(p);
	udi_status_t st;

	if (PARAMS(p) == NULL)
		return UDI_STAT_NOT_UNDERSTOOD;
	mode = PARAMS(p)->offset_hi;
	switch (p->g.req->op) {
	case TIMER_GIO_OP_LIMITS:
	case TIMER_GIO_OP_START:
	case TIMER_GIO_OP_STOP:
	case TIMER_GIO_OP_READ:
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (PARAMS(p)->offset_lo != 0 || (p->g.req->op != TIMER_GIO_OP_START && mode != 0))
		return UDI_STAT_NOT_UNDERSTOOD;
	switch (p->g.req->op) {
	case TIMER_GIO_OP_LIMITS:
		if (len != TIMER_GIO_LIMITS_SIZE)
			return UDI_STAT_NOT_UNDERSTOOD;
		put_time(p->reply, t->least, p->clock, TRUE);
		put_time(p->reply + 8, t->most, p->clock, FALSE);
		periph_reply(p, TIMER_GIO_LIMITS_SIZE);
		return UDI_OK;
	case TIMER_GIO_OP_READ:
		if (len != TIMER_GIO_READ_SIZE)
			return UDI_STAT_NOT_UNDERSTOOD;
		periph_io(p, p->regs, L_READ);
		return UDI_OK;
	case TIMER_GIO_OP_START:
		if (len != TIMER_GIO_START_SIZE ||
		    (mode != TIMER_GIO_ONCE && mode != TIMER_GIO_REPEAT))
			return UDI_STAT_NOT_UNDERSTOOD;
		st = prepare(p, mode);
		if (st != UDI_OK)
			return st;
		break;
	default:
		if (len != 0)
			return UDI_STAT_NOT_UNDERSTOOD;
		t->start_mode = TIMER_GIO_STOPPED;
		break;
	}
	/* From here on an expiry of the last start does not count. */
	t->number = t->number == 0xFFFF ? 1 : t->number + 1;
	t->mode = t->start_mode;
	p->mem[M_NUMBER] = t->number;
	if (t->mode != TIMER_GIO_STOPPED) {
		t->expiries = t->seen_expiries = t->seen_counts = 0;
		p->watched = 1;
	}
	periph_io(p, p->regs, t->mode != TIMER_GIO_STOPPED ? L_START : L_STOP);
	return UDI_OK;
}

/* The next client finds a timer that was never started, and an expiry that is
 * still on its way does not count. */
static void
left(periph_t *p)
{
	stm32_timer_t *t = &p->timer;

	t->mode = TIMER_GIO_STOPPED;
	t->expiries = t->seen_expiries = t->seen_counts = 0;
	t->divisor = t->last = 0;
}

static void
ran(periph_t *p, udi_ubit16_t result)
{
	if (result != PIO_OK) {
		p->timer.mode = TIMER_GIO_STOPPED;
		periph_done(p, UDI_STAT_HW_PROBLEM);
	} else if (p->g.req->op == TIMER_GIO_OP_READ)
		report(p);
	else
		periph_done(p, UDI_OK);
}

const kind_t timer_kind = {
	"st,stm32-timers", TIMER_GIO_TYPE, timer_regs, NELEM(timer_regs), REG_SIZE, 1,
	NULL, NULL, configured,
	NULL, 0, 0, bind_step,
	intr_list, NELEM(timer_intr), INTR_EVENTS, intr,
	start, ran, NULL, NULL, NULL, left
};
