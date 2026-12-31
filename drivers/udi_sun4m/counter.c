/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The counters of sun4m: one for each CPU and, in the last register set, one for the
 * system. Each counts 500 ns ticks from 1 up to its limit, sets a flag and begins
 * again at 1, so a period is a tick shorter than the limit.
 *
 * Reading a limit clears the flag and the interrupt. Interrupt preprocessing and a
 * READ both do that. Whoever sees the flag counts the expiry, so none is counted
 * twice. The environment hands an interrupt to the region before the completion of a
 * register access that came after it. The number of expiries relies on that order.
 */
#include "sun4m.h"
#include "../common/timer/timer_gio.h"

/* 32 bits, big-endian */
#define LIMIT		0x00
#define COUNTER		0x04		/* bit 31: the limit was reached */
#define MODE		0x10		/* of the system's: a bit for each CPU that
					 * uses its counter for user time */
#define CPU_SIZE	0x08
#define SYSTEM_SIZE	0x14
#define UNIT_SHIFT	9		/* a tick, in both */
#define  ZERO_BITS	0x01FF

#define TICKS_PER_S	2000000UL
#define NS_PER_TICK	500UL
#define NS_PER_S	1000000000UL
#define SHORTEST	20UL		/* 10 us: less leaves no time for anything */
#define LONGEST		0x3FFFFEUL	/* the limit has 22 bits */
#define TEST_LIMIT	0x2AA0		/* in ticks, more than 5 ms */

#define W_LIMIT		0		/* START */
#define W_COUNTER	0		/* READ */

#define L_START		1
#define L_STOP		2
#define L_READ		3
#define L_PROBE		4
#define L_MODE		5

/* Stop: without a limit the counter goes on, and its flag is set every two seconds
 * when it wraps. The interrupt handler clears that. */
#define STOP	IN(R0, B4, COUNTER), ANDI(R0, ZERO_BITS), SKIPZ(R0), ENDI(1), \
		IMM(R3, 0), OUT(R3, B4, LIMIT), IN(R0, B4, LIMIT)

static udi_pio_trans_t reg_list[] = {
	LABEL(L_START),
	STOP, LOAD(R1, W_LIMIT), OUT(R1, B4, LIMIT),
	ENDI(0),

	LABEL(L_STOP),
	STOP,
	ENDI(0),

	/* Flag and counter come in one word. */
	LABEL(L_READ),
	IN(R0, B4, COUNTER),
	STORE(W_COUNTER, R0),
	MOV(R1, R0), ANDI(R1, ZERO_BITS), SKIPZ(R1), ENDI(1),
	SHR(R0, 31),
	SKIPZ(R0), IN(R0, B4, LIMIT),
	ENDI(0),

	/* The limit keeps a value. */
	LABEL(L_PROBE),
	STOP,
	IMM(R1, TEST_LIMIT), { UDI_PIO_SHIFT_LEFT + R1, B4, UNIT_SHIFT },
	OUT(R1, B4, LIMIT), IN(R2, B4, LIMIT), OUT(R3, B4, LIMIT),
	XOR(R2, R1), SKIPZ(R2), ENDI(1),
	ENDI(0),

	/* Only for the system's: all counters are timers. */
	LABEL(L_MODE),
	IMM(R3, 0), OUT(R3, B4, MODE),
	IN(R0, B4, MODE), SKIPZ(R0), ENDI(1),
	ENDI(0)
};
#define CPU_LENGTH	(NELEM(reg_list) - 7)	/* without L_MODE */

static udi_pio_trans_t intr_list[] = {
	INTR_LABELS,
	LABEL(3),
	IN(R0, B4, COUNTER),
	MOV(R1, R0), ANDI(R1, ZERO_BITS), SKIPZ(R1), BR(9),
	SHR(R0, 31), SKIPNZ(R0), BR(9),
	IN(R0, B4, LIMIT),
	INTR_END
};

static const sun4m_set_t *
set(sun4m_t *s, udi_ubit8_t i)
{
	static const sun4m_set_t cpu = { CPU_SIZE, reg_list, CPU_LENGTH };
	static const sun4m_set_t system = { SYSTEM_SIZE, reg_list, NELEM(reg_list) };

	return i + 1 == s->n_sets ? &system : &cpu;
}

static udi_ubit8_t
interrupts(sun4m_t *s)
{
	return s->n_sets;
}

/* ---- bind and unbind ------------------------------------------------------------------- */

static void
probed(sun4m_t *s)
{
	if (!s->ok) {
		sun4m_refuse(s, "no such counter", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (s->i < s->n_sets) {
		s->i++;
		sun4m_pio(s, (udi_ubit8_t)(s->i - 1), L_PROBE, probed);
		return;
	}
	s->size = s->n_sets;
	sun4m_done(s);
}

static void
probe(sun4m_t *s)
{
	s->i = 0;
	sun4m_pio(s, (udi_ubit8_t)(s->n_sets - 1), L_MODE, probed);
}

/* Stop them all. */
static void
stop_next(sun4m_t *s)
{
	if (s->i < s->n_sets) {
		sun4m_timer_t *t = &s->u.timer[s->i];

		t->mode = TIMER_GIO_STOPPED;
		t->expired = t->period = 0;
		t->stop_due = FALSE;
		s->i++;
		sun4m_pio(s, (udi_ubit8_t)(s->i - 1), L_STOP, stop_next);
		return;
	}
	sun4m_done(s);
}

static void
client(sun4m_t *s)
{
	s->i = 0;
	stop_next(s);
}

/* ---- expiries ----------------------------------------------------------------------------- */

static void
expired(sun4m_t *s, udi_ubit8_t i)
{
	sun4m_timer_t *t = &s->u.timer[i];

	if (t->mode == TIMER_GIO_STOPPED)
		return;
	t->expired++;
	if (t->mode == TIMER_GIO_ONCE) {
		t->mode = TIMER_GIO_STOPPED;
		t->stop_due = TRUE;
		sun4m_chore(s);
	}
	sun4m_event(s, i);
}

static void
intr(sun4m_t *s, udi_ubit8_t i, const udi_ubit32_t *word)
{
	(void)word;
	expired(s, i);
}

static void
chore(sun4m_t *s)
{
	udi_ubit8_t i;

	for (i = 0; i < s->n_sets; i++)
		if (s->u.timer[i].stop_due) {
			s->u.timer[i].stop_due = FALSE;
			sun4m_pio(s, i, L_STOP, chore);
			return;
		}
	sun4m_done(s);
}

/* ---- requests ---------------------------------------------------------------------------- */

static void
put_time(udi_ubit8_t *p, udi_ubit32_t ticks)
{
	sun4m_put32(p, ticks / TICKS_PER_S);
	sun4m_put32(p + 4, ticks % TICKS_PER_S * NS_PER_TICK);
}

static void
started(sun4m_t *s)
{
	sun4m_timer_t *t = &s->u.timer[sun4m_params(s)->offset_lo];

	if (!s->ok) {
		sun4m_answer(s, UDI_STAT_HW_PROBLEM);
		return;
	}
	t->mode = sun4m_params(s)->offset_hi;
	t->period = t->starting;
	sun4m_answer(s, UDI_OK);
}

static void
stopped(sun4m_t *s)
{
	sun4m_answer(s, s->ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

static void
have_read(sun4m_t *s)
{
	udi_ubit8_t i = (udi_ubit8_t)sun4m_params(s)->offset_lo;
	sun4m_timer_t *t = &s->u.timer[i];
	udi_ubit32_t counter = sun4m_words(s)[W_COUNTER];
	udi_ubit32_t ticks = (counter & 0x7FFFFFFFUL) >> UNIT_SHIFT;

	if (!s->ok) {
		sun4m_answer(s, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (counter >> 31)
		expired(s, i);
	/* It begins at 1. A counter beyond the end is not a time. */
	if (t->mode == TIMER_GIO_STOPPED || ticks == 0 || ticks > t->period)
		ticks = 0;
	else
		ticks--;
	sun4m_put32(s->reply, t->mode);
	sun4m_put32(s->reply + 4, t->expired);
	put_time(s->reply + 8, ticks);
	put_time(s->reply + 16, t->period);
	sun4m_reply(s, TIMER_GIO_READ_SIZE);
}

/* Ticks in the time of a START, or 0 */
static udi_ubit32_t
period(sun4m_t *s)
{
	udi_ubit8_t bytes[TIMER_GIO_START_SIZE];
	udi_ubit32_t sec, ns, ticks;

	udi_buf_read(s->req->data_buf, 0, sizeof bytes, bytes);
	sec = sun4m_get32(bytes);
	ns = sun4m_get32(bytes + 4);
	if (sec > LONGEST / TICKS_PER_S || ns >= NS_PER_S)
		return 0;
	ticks = sec * TICKS_PER_S + (ns + NS_PER_TICK / 2) / NS_PER_TICK;
	return ticks < SHORTEST || ticks > LONGEST ? 0 : ticks;
}

static void
request(sun4m_t *s)
{
	const udi_gio_rw_params_t *p = sun4m_params(s);
	udi_ubit8_t i = (udi_ubit8_t)p->offset_lo;
	udi_size_t need = 0;
	sun4m_timer_t *t;

	switch (s->req->op) {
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
		sun4m_answer(s, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (p->offset_lo >= s->n_sets || sun4m_length(s) != need ||
	    (s->req->op == TIMER_GIO_OP_START ? p->offset_hi != TIMER_GIO_ONCE &&
	     p->offset_hi != TIMER_GIO_REPEAT : p->offset_hi != 0)) {
		sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	t = &s->u.timer[i];
	switch (s->req->op) {
	case TIMER_GIO_OP_LIMITS:
		put_time(s->reply, SHORTEST);
		put_time(s->reply + 8, LONGEST);
		sun4m_reply(s, TIMER_GIO_LIMITS_SIZE);
		return;
	case TIMER_GIO_OP_START:
		t->starting = period(s);
		if (t->starting == 0) {
			sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		/* What still arrives belongs to the run before. */
		t->mode = TIMER_GIO_STOPPED;
		t->expired = t->period = 0;
		sun4m_words(s)[W_LIMIT] = (t->starting + 1) << UNIT_SHIFT;
		sun4m_pio(s, i, L_START, started);
		return;
	case TIMER_GIO_OP_STOP:
		t->mode = TIMER_GIO_STOPPED;
		sun4m_pio(s, i, L_STOP, stopped);
		return;
	default:
		sun4m_pio(s, i, L_READ, have_read);
		return;
	}
}

const sun4m_kind_t sun4m_counter = {
	"sun4m-counter", TIMER_GIO_TYPE, "counters", 2, intr_list, NELEM(intr_list), 0,
	set, interrupts, probe, NULL, NULL, client, request, chore, intr
};
