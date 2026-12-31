/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The general-purpose timers (GPT) of the PowerPC 405EP: a counter of 32 bits
 * that runs with the OPB clock, and five compare registers, each with an
 * interrupt. They are five timers with the shared operations
 * (../common/timer/timer_gio.h).
 *
 * The counter is never written. An expiry is what the counter says, not what an
 * interrupt says: whoever looks at a timer finds out how many periods are over.
 * An interrupt only says when to look. A compare register that is set too late
 * would match 2^32 ticks later, so the list that sets it looks at the counter
 * again and then sets the interrupt status itself.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gio/gio_platform.h"
#include "../common/gio/gio_platform_pio.h"
#include "../common/timer/timer_gio.h"
#include "ppc_soc.h"

/* Registers of 32 bits. In those with a bit for each timer it is TIMER(n). */
#define TBC		0x00	/* the counter */
#define IM		0x18	/* 1: a match does not set the status */
#define ISS		0x1C	/* the status, write 1 to set */
#define ISC		0x20	/* the status, write 1 to clear */
#define IE		0x24	/* 1: the status causes an interrupt */
#define COMP(n)		(0x80 + 4 * (n))
#define MASK(n)		(0xC0 + 4 * (n))	/* bits that are not compared */
#define REG_SIZE	0xD4

#define TIMER(n)	(0x8000U >> (n))
#define TIMERS_ALL	0xF800

#define LONGEST		0x80000000UL	/* ticks: half of what the counter can do */
#define NS_PER_S	1000000000UL
#define PER_S_MAX	10000		/* expiries of the shortest period */

/* The memory block */
#define M_NOW		0	/* L_NOW, L_PROBE: the counter */
#define M_LATER		1	/* L_PROBE: again */
#define M_BIT		0	/* L_ARM, L_STOP */
#define M_REG		1	/* L_ARM: the compare register, */
#define M_COMP		2	/* and its value */
#define M_WORDS		3

#define L_PROBE		1
#define L_NOW		2
#define L_ARM		3
#define L_STOP		4
#define L_QUIET		5

#define SET(reg, v)	IMM(R0, v), OUT(R0, B4, reg)
#define QUIET		SET(IE, 0), SET(IM, TIMERS_ALL), SET(ISC, TIMERS_ALL)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_PROBE),
	QUIET,
	SET(MASK(0), 0), SET(MASK(1), 0), SET(MASK(2), 0), SET(MASK(3), 0),
	SET(MASK(4), 0),
	IN(R0, B4, TBC), STORE(M_NOW, R0), DELAY(10), IN(R0, B4, TBC), STORE(M_LATER, R0),
	ENDI(0),

	LABEL(L_NOW),
	IN(R0, B4, TBC), STORE(M_NOW, R0),
	ENDI(0),

	LABEL(L_ARM),
	LOAD(R0, M_BIT), LOAD(R1, M_REG), LOAD(R2, M_COMP),
	OUT(R0, B4, ISC), OUT_AT(R2, B4, R1),
	IN(R3, B4, IM), OR(R3, R0), XOR(R3, R0), OUT(R3, B4, IM),
	IN(R3, B4, IE), OR(R3, R0), OUT(R3, B4, IE),
	/* Is it over already? */
	IN(R3, B4, TBC), SUB(R3, R2),
	{ UDI_PIO_CSKIP + R3, B4, UDI_PIO_NEG }, OUT(R0, B4, ISS),
	ENDI(0),

	LABEL(L_STOP),
	LOAD(R0, M_BIT),
	IN(R3, B4, IE), OR(R3, R0), XOR(R3, R0), OUT(R3, B4, IE),
	IN(R3, B4, IM), OR(R3, R0), OUT(R3, B4, IM),
	OUT(R0, B4, ISC),
	ENDI(0),

	LABEL(L_QUIET),
	QUIET,
	ENDI(0)
};

/* Takes the status of all timers. The result has their bits. */
static udi_pio_trans_t intr_list[] = {
	INTR_BEGIN,
	IN(R0, B4, ISC), IN(R1, B4, IE), AND(R0, R1),
	SKIPNZ(R0), BR(9),
	OUT(R0, B4, ISC),
	{ UDI_PIO_END, B2, R0 },
	INTR_UNCLAIMED(9)
};

/* What the list that runs is for. The E_ ones belong to an interrupt, the
 * others to the request. */
enum { S_IDLE, E_NOW, E_ARM, S_NOW, S_ARM };

/* ---- times ------------------------------------------------------------------------- */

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

static udi_ubit32_t
shortest(gio_platform_t *p)
{
	return p->clock_hz / PER_S_MAX;
}

/* Ticks in a time, or 0 if no timer can do it. */
static udi_ubit32_t
to_ticks(gio_platform_t *p, udi_ubit32_t s, udi_ubit32_t ns)
{
	udi_ubit32_t n;

	if (s > LONGEST / p->clock_hz)
		return 0;
	/* Neither part is more than 2^31. */
	n = s * p->clock_hz + scale(ns, p->clock_hz, NS_PER_S);
	return n > LONGEST || n < shortest(p) ? 0 : n;
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)v;
	b[1] = (udi_ubit8_t)(v >> 8);
	b[2] = (udi_ubit8_t)(v >> 16);
	b[3] = (udi_ubit8_t)(v >> 24);
}

static void
put_time(gio_platform_t *p, udi_ubit8_t *b, udi_ubit32_t ticks)
{
	udi_ubit32_t s = ticks / p->clock_hz;
	udi_ubit32_t ns = scale(ticks % p->clock_hz, NS_PER_S, p->clock_hz);

	if (ns == NS_PER_S) {
		ns = 0;
		s++;
	}
	put32(b, s);
	put32(b + 4, ns);
}

/* ---- timers ------------------------------------------------------------------------- */

static void
run(gio_platform_t *p, int step, udi_index_t label)
{
	((ppc_soc_t *)p)->u.gpt.step = step;
	gio_platform_io(p, label);
}

/* Set the compare register for the next expiry of timer n. */
static void
arm(gio_platform_t *p, udi_ubit32_t n, int step)
{
	const gpt_timer_t *t = &((ppc_soc_t *)p)->u.gpt.timer[n];

	p->mem[M_BIT] = TIMER(n);
	p->mem[M_REG] = COMP(n);
	p->mem[M_COMP] = t->last + t->period;
	run(p, step, L_ARM);
}

static void
stop(gio_platform_t *p, udi_ubit32_t n, int step)
{
	p->mem[M_BIT] = TIMER(n);
	run(p, step, L_STOP);
}

/* Count the periods of a timer that are over. */
static void
account(gpt_timer_t *t, udi_ubit32_t now)
{
	udi_ubit32_t over;

	if (t->mode == TIMER_GIO_STOPPED)
		return;
	over = (now - t->last) / t->period;
	if (t->mode == TIMER_GIO_ONCE && over != 0) {
		over = 1;
		t->mode = TIMER_GIO_STOPPED;
	}
	t->expired += over;
	t->last += over * t->period;
}

/* Begin the next thing, interrupts first. */
static void
work(gio_platform_t *p)
{
	gpt_state_t *g = &((ppc_soc_t *)p)->u.gpt;
	udi_ubit8_t n;

	if (g->step != S_IDLE)
		return;
	for (n = 0; n < GPT_TIMERS; n++)
		if (g->due >> n & 1) {
			g->due &= (udi_ubit8_t)~(1U << n);
			g->at = n;
			run(p, E_NOW, L_NOW);
			return;
		}
	if (!g->waiting)
		return;
	g->waiting = FALSE;
	if (p->gio.req->op == TIMER_GIO_OP_STOP) {
		n = (udi_ubit8_t)gio_platform_params(p)->offset_lo;
		gio_platform_drop_event(p, n);
		g->timer[n].mode = TIMER_GIO_STOPPED;
		stop(p, n, S_ARM);
	} else
		run(p, S_NOW, L_NOW);
}

static void
gpt_start(gio_platform_t *p)
{
	gpt_state_t *g = &((ppc_soc_t *)p)->u.gpt;
	const udi_gio_rw_params_t *params = gio_platform_params(p);
	udi_size_t len = gio_platform_length(p);
	udi_ubit32_t ns;
	udi_boolean_t valid = params->offset_lo < GPT_TIMERS && params->offset_hi == 0;

	switch (p->gio.req->op) {
	case TIMER_GIO_OP_LIMITS:
		if (!valid || len != TIMER_GIO_LIMITS_SIZE)
			break;
		put_time(p, g->reply, shortest(p));
		put_time(p, g->reply + 8, LONGEST);
		gio_platform_reply(p, g->reply, TIMER_GIO_LIMITS_SIZE);
		return;
	case TIMER_GIO_OP_START:
		g->new_mode = params->offset_hi;
		if (params->offset_lo >= GPT_TIMERS || len != TIMER_GIO_START_SIZE ||
		    (g->new_mode != TIMER_GIO_ONCE && g->new_mode != TIMER_GIO_REPEAT))
			break;
		ns = gio_platform_word(p, 4);
		g->new_period = ns < NS_PER_S ? to_ticks(p, gio_platform_word(p, 0), ns) : 0;
		if (g->new_period == 0)
			break;
		g->waiting = TRUE;
		work(p);
		return;
	case TIMER_GIO_OP_STOP:
		if (!valid || len != 0)
			break;
		g->waiting = TRUE;
		work(p);
		return;
	case TIMER_GIO_OP_READ:
		if (!valid || len != TIMER_GIO_READ_SIZE)
			break;
		g->waiting = TRUE;
		work(p);
		return;
	default:
		gio_platform_done(p, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	gio_platform_done(p, UDI_STAT_NOT_UNDERSTOOD);
}

/* The counter is known: go on with a START or a READ. */
static void
serve(gio_platform_t *p, udi_ubit32_t now)
{
	gpt_state_t *g = &((ppc_soc_t *)p)->u.gpt;
	udi_ubit32_t n = gio_platform_params(p)->offset_lo;
	gpt_timer_t *t = &g->timer[n];

	if (p->gio.req->op == TIMER_GIO_OP_START) {
		gio_platform_drop_event(p, (udi_ubit8_t)n);
		t->mode = g->new_mode;
		t->period = g->new_period;
		t->expired = 0;
		t->last = now;
		arm(p, n, S_ARM);
		return;
	}
	account(t, now);
	put32(g->reply, t->mode);
	put32(g->reply + 4, t->expired);
	put_time(p, g->reply + 8, t->mode != TIMER_GIO_STOPPED ? now - t->last : 0);
	put_time(p, g->reply + 16, t->period);
	gio_platform_reply(p, g->reply, TIMER_GIO_READ_SIZE);
}

static void
gpt_io_done(gio_platform_t *p, udi_status_t st, udi_ubit16_t result)
{
	gpt_state_t *g = &((ppc_soc_t *)p)->u.gpt;
	int step = g->step;
	gpt_timer_t *t;

	(void)result;
	g->step = S_IDLE;
	switch (step) {
	case S_IDLE:			/* the probe */
		p->gio.size_lo = GPT_TIMERS;
		gio_platform_probed(p, st != UDI_OK || p->mem[M_NOW] == p->mem[M_LATER] ?
				       "the counter stands still" : NULL);
		return;
	case E_NOW:
		t = &g->timer[g->at];
		if (st == UDI_OK) {
			account(t, p->mem[M_NOW]);
			gio_platform_event(p, g->at);
			if (t->mode == TIMER_GIO_STOPPED)
				stop(p, g->at, E_ARM);
			else
				arm(p, g->at, E_ARM);
			return;
		}
		break;
	case S_NOW:
		if (st == UDI_OK) {
			serve(p, p->mem[M_NOW]);
			break;
		}
		/* FALLTHROUGH */
	case S_ARM:
		gio_platform_done(p, st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM);
		break;
	default:
		break;
	}
	work(p);
}

static void
gpt_interrupt(gio_platform_t *p, udi_intr_event_cb_t *cb)
{
	gpt_state_t *g = &((ppc_soc_t *)p)->u.gpt;
	udi_ubit8_t n;

	for (n = 0; n < GPT_TIMERS; n++)
		if (cb->intr_result & TIMER(n))
			g->due |= (udi_ubit8_t)(1U << n);
	udi_intr_event_rdy(cb);
	work(p);
}

static void
gpt_forget(gio_platform_t *p)
{
	gpt_state_t *g = &((ppc_soc_t *)p)->u.gpt;

	udi_memset(g->timer, 0, sizeof g->timer);
	g->due = 0;
}

static void
gpt_probe(gio_platform_t *p)
{
	if (p->n_lines < GPT_TIMERS)
		gio_platform_probed(p, "too few interrupts");
	else if (p->clock_hz < 1000000 || p->clock_hz > LONGEST / 2)
		gio_platform_probed(p, "no usable clock-frequency");
	else
		gio_platform_io(p, L_PROBE);
}

const gio_platform_kind_t ppc405_gpt = {
	"udi,ppc405ep-gpt", TIMER_GIO_TYPE,
	reg_list, NELEM(reg_list), UDI_PIO_BIG_ENDIAN, REG_SIZE, M_WORDS * 4,
	intr_list, NELEM(intr_list), TRUE, TRUE, L_QUIET,
	gpt_probe, gpt_start, gpt_io_done, gpt_interrupt, NULL, gpt_forget
};
