/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/countrtc/countrtc.c -- a udi_x_rtc provider for clocks that
 * count from 1970 or keep a binary calendar, and have one alarm (countrtc.h).
 * Parent: the platform bus.
 *
 * One register list runs at a time. The alarm needs more than one: whatever
 * may affect it (its interrupt, a new time, RESUME) starts a "settle". It reads
 * the time, reports an alarm that has been reached and otherwise arms the
 * device again. So an interrupt alone never counts as the alarm, and an alarm
 * that a new time skips is reported at once.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_RTC_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_rtc.h>
#include "countrtc.h"

#define META_BUS	1
#define META_RTC	2

#define OPS_BUS		1
#define OPS_RTC		2
#define OPS_INTR	3

#define CB_BUS		1		/* parent_bind_ops */
#define CB_GENERIC	2
#define CB_EVENT	3
#define CB_ATTACH	4
#define CB_DETACH	5
#define CB_INTR		6

#define QUEUE		8		/* requests taken at once */
#define N_INTR		2		/* interrupt events */

typedef struct {
	udi_ubit32_t	hi, lo;
} count_t;

enum engine {
	E_IDLE,
	E_PROBE, E_START, E_RESET,	/* at bind */
	E_GET, E_SET, E_CHECK,		/* a request, the last for SET_ALARM */
	E_LOOK, E_ARM, E_OFF		/* settle */
};
enum child { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

typedef struct {
	udi_init_context_t init;

	/* parent */
	udi_channel_event_cb_t *binding;	/* until the bind completes */
	udi_bus_bind_cb_t *bus;
	udi_pio_handle_t regs, intr;
	udi_ubit32_t	*mem;
	udi_cb_t	*io;			/* carries the register lists */
	udi_channel_t	intr_channel;
	udi_boolean_t	attached, detaching;
	udi_ubit8_t	attr[8];
	int		step;			/* of the attributes, later events */
	udi_ubit32_t	n_irq;
	udi_boolean_t	big_endian;

	/* the clock */
	udi_boolean_t	bound;
	udi_boolean_t	has_alarm;
	udi_boolean_t	unset;			/* not set since it started */
	udi_boolean_t	alarm_on;
	count_t		alarm;
	udi_x_rtc_time_t alarm_time;

	/* the engine */
	enum engine	eng;
	udi_boolean_t	reached;		/* E_OFF ends with the event */
	udi_boolean_t	look_due, off_due;
	udi_x_rtc_time_cb_t *cur, *queue[QUEUE];
	int		head, len;

	/* the client */
	enum child	child;
	udi_x_rtc_bind_cb_t *client;		/* its unbind_req */
	udi_x_rtc_event_cb_t *event;
	udi_boolean_t	event_out, event_due;
	udi_ubit8_t	event_kind, event_flags;
	udi_x_rtc_time_t event_time;

	/* management */
	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*suspending, *unbinding;
	udi_boolean_t	listed;
} clock_t;

static void kick(clock_t *c);
static void clock_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void teardown(clock_t *c);

/* ---- the calendar --------------------------------------------------------- */

/* Divide by d and return the remainder. d < 65536. */
static unsigned
cut(count_t *n, udi_ubit32_t d)
{
	udi_ubit32_t r = n->hi % d, q;

	n->hi /= d;
	r = r << 16 | n->lo >> 16;
	q = r / d << 16;
	r = r % d << 16 | (n->lo & 0xFFFF);
	n->lo = q | r / d;
	return (unsigned)(r % d);
}

/* n * m + a. m < 65536 and a < m. */
static void
append(count_t *n, udi_ubit32_t m, udi_ubit32_t a)
{
	udi_ubit32_t low = (n->lo & 0xFFFF) * m + a;
	udi_ubit32_t high = (n->lo >> 16) * m + (low >> 16);

	n->lo = high << 16 | (low & 0xFFFF);
	n->hi = n->hi * m + (high >> 16);
}

static udi_boolean_t
is_before(const count_t *a, const count_t *b)
{
	return a->hi < b->hi || (a->hi == b->hi && a->lo < b->lo);
}

/* More than an alarm can hold? now is before target. */
static udi_boolean_t
too_far(const count_t *now, const count_t *target)
{
	udi_ubit32_t lo = target->lo - now->lo;
	udi_ubit32_t hi = target->hi - now->hi - (target->lo < now->lo);

	return countrtc_hw.unit == CRTC_CALENDAR && (hi != 0 || lo > CRTC_CALENDAR_AHEAD);
}

/*
 * Days from 1970-01-01, and back. The year starts in March here, so that
 * the leap day is its last. 719468 days lead from 0000-03-01 to 1970-01-01.
 */
static udi_ubit32_t
days_of(udi_ubit32_t year, udi_ubit32_t month, udi_ubit32_t day)
{
	if (month < 3) {
		year--;
		month += 12;
	}
	return year * 365 + year / 4 - year / 100 + year / 400 +
	       (153 * (month - 3) + 2) / 5 + day - 1 - 719468UL;
}

static void
date_of(udi_ubit32_t days, udi_x_rtc_time_t *t)
{
	udi_ubit32_t era, year, month;

	days += 719468UL;
	era = days / 146097UL;			/* 400 years */
	days %= 146097UL;
	year = (days - days / 1460 + days / 36524 - days / 146096UL) / 365;
	days -= year * 365 + year / 4 - year / 100;
	month = (5 * days + 2) / 153;		/* 0: March */
	t->day = (udi_ubit8_t)(days - (153 * month + 2) / 5 + 1);
	t->month = (udi_ubit8_t)(month < 10 ? month + 3 : month - 9);
	t->year = (udi_ubit16_t)(era * 400 + year + (month >= 10));
}

static void
to_time(const count_t *count, udi_x_rtc_time_t *t)
{
	count_t n = *count;

	t->msec = 0;
	if (countrtc_hw.unit == CRTC_NANOSECONDS) {
		(void)cut(&n, 1000);
		(void)cut(&n, 1000);
		t->msec = (udi_ubit16_t)cut(&n, 1000);
	}
	t->sec = (udi_ubit8_t)cut(&n, 60);
	t->min = (udi_ubit8_t)cut(&n, 60);
	t->hour = (udi_ubit8_t)cut(&n, 24);
	date_of(n.lo, t);
	t->wday = (udi_ubit8_t)((n.lo + 4) % 7);	/* 1970 began on a Thursday */
}

/* FALSE if there is no such time or the clock cannot hold it. Otherwise also
 * fill in the day of the week, and clear what a clock of seconds ignores. */
static udi_boolean_t
to_count(udi_x_rtc_time_t *t, count_t *n)
{
	static const udi_ubit8_t length[12] =
		{ 31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

	if (t->year < 1970 || t->year > countrtc_hw.max_year ||
	    t->month < 1 || t->month > 12 ||
	    t->day < 1 || t->day > length[t->month - 1] ||
	    t->hour > 23 || t->min > 59 || t->sec > 59 || t->msec > 999 ||
	    (t->wday > 6 && t->wday != UDI_X_RTC_ANY))
		return FALSE;
	if (t->month == 2 && t->day == 29 &&
	    (t->year % 4 != 0 || (t->year % 100 == 0 && t->year % 400 != 0)))
		return FALSE;
	n->hi = 0;
	n->lo = days_of(t->year, t->month, t->day);
	t->wday = (udi_ubit8_t)((n->lo + 4) % 7);
	append(n, 24, t->hour);
	append(n, 60, t->min);
	append(n, 60, t->sec);
	if (countrtc_hw.unit == CRTC_NANOSECONDS) {
		append(n, 1000, t->msec);
		append(n, 1000, 0);
		append(n, 1000, 0);
	} else {
		t->msec = 0;
	}
	return countrtc_hw.unit == CRTC_CALENDAR || n->hi <= countrtc_hw.max_hi;
}

/* A calendar's time as a count of seconds. FALSE if it is none. */
static udi_boolean_t
unpack(const udi_ubit32_t *mem, count_t *n)
{
	udi_ubit32_t v = mem[CRTC_M_LO];
	udi_x_rtc_time_t t;

	t.year = (udi_ubit16_t)(mem[CRTC_M_HI] > countrtc_hw.max_hi ? 0 : mem[CRTC_M_HI]);
	t.month = (udi_ubit8_t)(v >> 22 & 0xFF);
	t.day = (udi_ubit8_t)(v >> 17 & 0x1F);
	t.hour = (udi_ubit8_t)(v >> 12 & 0x1F);
	t.min = (udi_ubit8_t)(v >> 6 & 0x3F);
	t.sec = (udi_ubit8_t)(v & 0x3F);
	t.wday = UDI_X_RTC_ANY;
	t.msec = 0;
	if (to_count(&t, n))
		return TRUE;
	n->hi = n->lo = 0;
	return FALSE;
}

/* ---- the engine ----------------------------------------------------------- */

static void
run(clock_t *c, enum engine eng, udi_index_t label)
{
	c->eng = eng;
	udi_pio_trans(clock_done, c->io, c->regs, label, NULL, c->mem);
}

static void
run_with(clock_t *c, enum engine eng, udi_index_t label, const count_t *n)
{
	udi_x_rtc_time_t t;

	if (countrtc_hw.unit == CRTC_CALENDAR) {
		to_time(n, &t);
		c->mem[CRTC_M_LO] = CRTC_PACK(t.month, t.day, t.hour, t.min, t.sec);
		c->mem[CRTC_M_HI] = t.year;
	} else {
		c->mem[CRTC_M_LO] = n->lo;
		c->mem[CRTC_M_HI] = n->hi;
	}
	run(c, eng, label);
}

static void
answer(udi_x_rtc_time_cb_t *cb, udi_status_t st)
{
	cb->reserved = 0;
	cb->tz_min = UDI_X_RTC_TZ_NONE;
	cb->sampled.sec = cb->sampled.nsec = 0;	/* no clock for this in UDI */
	udi_x_rtc_time_ack(cb, st);
}

static void
send_event(clock_t *c)
{
	udi_x_rtc_event_cb_t *e = c->event;

	if (!c->event_due || c->event_out || c->child != C_BOUND)
		return;
	c->event_due = FALSE;
	c->event_out = TRUE;
	e->kind = c->event_kind;
	e->flags = c->event_flags;
	e->reserved = 0;
	e->time = c->event_time;
	e->reserved2 = 0;
	e->when.sec = e->when.nsec = 0;
	udi_x_rtc_event_ind(e);
}

/* The engine is free, and its request, if any, is over. The answer goes
 * before an event: the client must know that its alarm was set when it hears
 * that it has come. */
static void
finish(clock_t *c, udi_status_t st)
{
	udi_x_rtc_time_cb_t *cb = c->cur;

	c->cur = NULL;
	c->eng = E_IDLE;
	if (cb != NULL)
		answer(cb, st);
	send_event(c);
	kick(c);
}

/* The time that a register list read, and the flags that go with it. */
static udi_ubit8_t
time_read(clock_t *c, count_t *now, udi_x_rtc_time_t *t)
{
	udi_boolean_t valid;

	if (countrtc_hw.unit == CRTC_CALENDAR) {
		valid = unpack(c->mem, now);
	} else {
		now->lo = c->mem[CRTC_M_LO];
		now->hi = c->mem[CRTC_M_HI];
		valid = now->hi <= countrtc_hw.max_hi;
	}
	to_time(now, t);
	return c->unset || !valid ? UDI_X_RTC_F_INVALID : 0;
}

/* E_LOOK and E_ARM: has the alarm's time come? */
static void
settle(clock_t *c)
{
	udi_x_rtc_time_t t;
	count_t now;
	udi_ubit8_t flags = time_read(c, &now, &t);

	if (!is_before(&now, &c->alarm)) {
		c->alarm_on = FALSE;
		c->reached = TRUE;
		c->event_kind = UDI_X_RTC_EV_ALARM;
		c->event_flags = flags;
		c->event_time = t;
		run(c, E_OFF, CRTC_L_OFF);
	} else if (c->eng == E_LOOK) {
		run_with(c, E_ARM, CRTC_L_ARM, &c->alarm);
	} else {
		finish(c, UDI_OK);
	}
}

/* A register list failed while it had to do with the alarm. SET_ALARM says so
 * in its answer. Otherwise the client does not know. */
static void
lose_alarm(clock_t *c)
{
	if (c->alarm_on && (c->cur == NULL || c->cur->op != UDI_X_RTC_SET_ALARM)) {
		c->event_kind = UDI_X_RTC_EV_STATE_LOST;
		c->event_flags = UDI_X_RTC_F_INVALID;
		udi_memset(&c->event_time, 0, sizeof c->event_time);
		c->event_due = TRUE;
	}
	c->alarm_on = FALSE;
	finish(c, UDI_STAT_HW_PROBLEM);
}

static void bind_probed(clock_t *c, udi_status_t st);
static void bind_reset(clock_t *c, udi_status_t st);

static void
clock_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	clock_t *c = gcb->context;
	udi_x_rtc_time_t t;
	count_t now, target;

	(void)buf;
	switch (c->eng) {
	case E_PROBE:
		bind_probed(c, st);
		return;
	case E_START:
		if (st == UDI_OK && result == 0) {
			run(c, E_RESET, CRTC_L_OFF);
			return;
		}
		st = UDI_STAT_HW_PROBLEM;
		/* FALLTHROUGH */
	case E_RESET:
		bind_reset(c, st);
		return;
	case E_GET:
		if (st == UDI_OK)
			c->cur->flags = time_read(c, &now, &c->cur->time);
		finish(c, st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM);
		return;
	case E_SET:
		if (st != UDI_OK || result != 0) {
			finish(c, UDI_STAT_HW_PROBLEM);
			return;
		}
		c->unset = FALSE;
		/* The device may keep the alarm for the old time. */
		if (c->alarm_on)
			run(c, E_LOOK, CRTC_L_READ);
		else
			finish(c, UDI_OK);
		return;
	case E_CHECK:
		if (st != UDI_OK) {
			finish(c, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (c->child != C_BOUND) {	/* do not arm for a client that leaves */
			finish(c, UDI_STAT_TERMINATED);
			return;
		}
		(void)time_read(c, &now, &t);
		t = c->cur->time;
		(void)to_count(&t, &target);	/* rtc_request saw that it is valid */
		if (!is_before(&now, &target) || too_far(&now, &target)) {
			finish(c, UDI_STAT_INVALID_STATE);
			return;
		}
		c->alarm = target;
		c->alarm_time = t;
		c->alarm_on = TRUE;
		c->event_due = FALSE;
		run_with(c, E_ARM, CRTC_L_ARM, &c->alarm);
		return;
	case E_LOOK:
	case E_ARM:
		if (st == UDI_OK)
			settle(c);
		else
			lose_alarm(c);
		return;
	case E_OFF:
		if (c->reached) {
			c->reached = FALSE;
			c->event_due = TRUE;
			st = UDI_OK;		/* the alarm has come */
		}
		finish(c, st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM);
		return;
	default:
		return;
	}
}

static void
start_request(clock_t *c)
{
	udi_x_rtc_time_cb_t *cb = c->queue[c->head];
	count_t n;

	c->head = (c->head + 1) % QUEUE;
	c->len--;
	c->cur = cb;
	switch (cb->op) {
	case UDI_X_RTC_GET_TIME:
		run(c, E_GET, CRTC_L_READ);
		return;
	case UDI_X_RTC_SET_TIME:
		(void)to_count(&cb->time, &n);
		run_with(c, E_SET, CRTC_L_SET, &n);
		return;
	case UDI_X_RTC_SET_ALARM:
		run(c, E_CHECK, CRTC_L_READ);
		return;
	case UDI_X_RTC_ALARM_OFF:
		c->alarm_on = FALSE;
		c->event_due = FALSE;
		run(c, E_OFF, CRTC_L_OFF);
		return;
	default:	/* UDI_X_RTC_GET_ALARM */
		cb->flags = (udi_ubit8_t)
			((c->alarm_on ? UDI_X_RTC_F_ALARM_ON : 0) |
			 (c->event_due ? UDI_X_RTC_F_ALARM_PENDING : 0));
		if (c->alarm_on)
			cb->time = c->alarm_time;
		else
			udi_memset(&cb->time, 0, sizeof cb->time);
		finish(c, UDI_OK);
		return;
	}
}

/* The client's unbind_req is over once nothing of its is left here. */
static void
end_child(clock_t *c)
{
	udi_x_rtc_bind_cb_t *cb = c->client;

	if (c->child != C_UNBINDING || c->event_out)
		return;
	udi_cb_free(UDI_GCB(c->event));
	c->event = NULL;
	c->event_due = FALSE;
	c->client = NULL;
	c->child = C_NONE;
	udi_x_rtc_unbind_ack(cb);
}

/* Start what comes next, if the engine is free. */
static void
kick(clock_t *c)
{
	udi_mgmt_cb_t *m = c->suspending;

	if (c->eng != E_IDLE || !c->bound)
		return;
	if (c->off_due) {
		c->off_due = FALSE;
		run(c, E_OFF, CRTC_L_OFF);
		return;
	}
	if (m != NULL) {
		c->suspending = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
	if (!c->suspended) {
		if (c->look_due) {
			c->look_due = FALSE;
			if (c->alarm_on) {
				run(c, E_LOOK, CRTC_L_READ);
				return;
			}
		}
		if (c->len > 0) {
			start_request(c);
			return;
		}
	}
	end_child(c);
	teardown(c);
}

/* ---- interrupts ------------------------------------------------------------ */

static void
intr_event(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	clock_t *c = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);		/* the device's interrupt is off now */
	c->look_due = TRUE;
	kick(c);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_rtc provider ------------------------------------------------------ */

static void
event_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	clock_t *c = gcb->context;
	udi_x_rtc_bind_cb_t *cb = UDI_MCB(gcb, udi_x_rtc_bind_cb_t);

	new_cb->context = c;
	c->event = UDI_MCB(new_cb, udi_x_rtc_event_cb_t);
	c->event_out = c->event_due = FALSE;
	c->child = C_BOUND;
	cb->max_req = QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = 0;
	cb->caps = (udi_ubit8_t)(UDI_X_RTC_CAP_CENTURY |
		(c->has_alarm ? UDI_X_RTC_CAP_ALARM | UDI_X_RTC_CAP_ALARM_IRQ : 0));
	cb->alarm_res = c->has_alarm ? 1 : 0;
	cb->alarm_max_ahead = !c->has_alarm ? 0 :
		countrtc_hw.unit == CRTC_CALENDAR ? CRTC_CALENDAR_AHEAD : UDI_X_RTC_AHEAD_ANY;
	cb->min_year = 1970;
	cb->max_year = countrtc_hw.max_year;
	cb->resolution_ms = countrtc_hw.unit == CRTC_NANOSECONDS ? 1 : 1000;
	cb->set_phase_ns = 0;
	udi_x_rtc_bind_ack(cb, UDI_OK);
}

static void
rtc_bind(udi_x_rtc_bind_cb_t *cb)
{
	clock_t *c = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_RTC_VERSION) {
		cb->meta_version = UDI_X_RTC_VERSION;
		udi_x_rtc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (c->child != C_NONE || !c->bound || c->unbinding != NULL) {
		udi_x_rtc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->child = C_BINDING;
	udi_cb_alloc(event_got, UDI_GCB(cb), CB_EVENT, UDI_GCB(cb)->channel);
}

static void
rtc_unbind(udi_x_rtc_bind_cb_t *cb)
{
	clock_t *c = UDI_GCB(cb)->context;

	if (c->child != C_BOUND) {
		udi_x_rtc_unbind_ack(cb);
		return;
	}
	c->child = C_UNBINDING;
	c->client = cb;
	while (c->len > 0) {
		udi_x_rtc_time_cb_t *r = c->queue[c->head];

		c->head = (c->head + 1) % QUEUE;
		c->len--;
		answer(r, UDI_STAT_TERMINATED);
	}
	/* The next client does not inherit the alarm. */
	c->alarm_on = FALSE;
	c->off_due = c->has_alarm;
	kick(c);
}

static void
rtc_request(udi_x_rtc_time_cb_t *cb)
{
	clock_t *c = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;
	count_t n;

	cb->flags = 0;
	if (c->child != C_BOUND) {
		answer(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	switch (cb->op) {
	case UDI_X_RTC_GET_TIME:
		break;
	case UDI_X_RTC_SET_ALARM:
		cb->time.msec = 0;		/* alarm_res is a second */
		cb->time.wday = UDI_X_RTC_ANY;	/* ignored */
		/* FALLTHROUGH */
	case UDI_X_RTC_GET_ALARM:
	case UDI_X_RTC_ALARM_OFF:
		if (!c->has_alarm)
			st = UDI_STAT_NOT_SUPPORTED;
		break;
	case UDI_X_RTC_SET_TIME:
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st == UDI_OK && (cb->op == UDI_X_RTC_SET_TIME || cb->op == UDI_X_RTC_SET_ALARM) &&
	    !to_count(&cb->time, &n))
		st = UDI_STAT_INVALID_STATE;
	if (st == UDI_OK && c->len == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		answer(cb, st);
		return;
	}
	c->queue[(c->head + c->len) % QUEUE] = cb;
	c->len++;
	kick(c);
}

static void
rtc_event_back(udi_x_rtc_event_cb_t *cb)
{
	clock_t *c = UDI_GCB(cb)->context;

	c->event_out = FALSE;
	send_event(c);
	kick(c);
}

/* ---- bind --------------------------------------------------------------------- */

static void
release(clock_t *c)
{
	if (c->io != NULL)
		udi_cb_free(c->io);
	c->io = NULL;
	if (c->mem != NULL)
		udi_mem_free(c->mem);
	c->mem = NULL;
	if (c->regs != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(c->regs);
	if (c->intr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(c->intr);
	c->regs = c->intr = UDI_NULL_PIO_HANDLE;
}

static void
bind_end(clock_t *c, udi_status_t st)
{
	udi_channel_event_cb_t *cb = c->binding;

	c->binding = NULL;
	c->eng = E_IDLE;
	c->bound = st == UDI_OK;
	if (st != UDI_OK)
		release(c);
	udi_channel_event_complete(cb, st);
}

static void
intr_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	clock_t *c = gcb->context;

	new_cb->context = c;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++c->step < N_INTR)
		udi_cb_alloc(intr_cb_got, gcb, CB_INTR, c->intr_channel);
	else
		bind_end(c, UDI_OK);
}

static void
intr_attached(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	clock_t *c = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("%s: no interrupt (status %u), so no alarm\n",
				 countrtc_hw.name, (unsigned)st);
		udi_channel_close(c->intr_channel);
		c->intr_channel = UDI_NULL_CHANNEL;
		c->has_alarm = FALSE;
		bind_end(c, UDI_OK);
		return;
	}
	c->attached = TRUE;
	c->intr = UDI_NULL_PIO_HANDLE;		/* the bus unmaps it */
	c->step = 0;
	udi_cb_alloc(intr_cb_got, UDI_GCB(c->binding), CB_INTR, c->intr_channel);
}

static void
attach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	clock_t *c = gcb->context;
	udi_intr_attach_cb_t *cb = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = c;
	cb->interrupt_idx = 0;
	cb->min_event_pend = N_INTR;
	cb->preprocessing_handle = c->intr;
	udi_intr_attach_req(cb);
}

static void
intr_channel_got(udi_cb_t *gcb, udi_channel_t channel)
{
	clock_t *c = gcb->context;

	c->intr_channel = channel;
	udi_cb_alloc(attach_cb_got, gcb, CB_ATTACH, UDI_GCB(c->bus)->channel);
}

/* The alarm is off and the interrupt too. */
static void
bind_reset(clock_t *c, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("%s: %s%s\n", countrtc_hw.name,
			 c->has_alarm ? "clock with alarm" : "clock without alarm",
			 c->unset ? ", was not running" : "");
	if (!c->has_alarm) {
		bind_end(c, UDI_OK);
		return;
	}
	udi_channel_spawn(intr_channel_got, UDI_GCB(c->binding),
			  UDI_GCB(c->binding)->channel, 0, OPS_INTR, c);
}

static void
bind_probed(clock_t *c, udi_status_t st)
{
	unsigned found = st == UDI_OK ? countrtc_hw.probe(c->mem) : 0;

	if (!(found & CRTC_PRESENT)) {
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->has_alarm = (found & CRTC_ALARM) && c->n_irq > 0;
	c->unset = (found & CRTC_STOPPED) != 0;
	if (c->unset)
		run(c, E_START, CRTC_L_START);
	else
		run(c, E_RESET, CRTC_L_OFF);
}

static void
io_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	clock_t *c = gcb->context;

	new_cb->context = c;
	c->io = new_cb;
	run(c, E_PROBE, CRTC_L_PROBE);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	clock_t *c = gcb->context;

	c->mem = mem;
	udi_cb_alloc(io_got, gcb, CB_GENERIC, UDI_NULL_CHANNEL);
}

static void
map_got(udi_cb_t *gcb, udi_pio_handle_t handle)
{
	clock_t *c = gcb->context;

	if (handle == UDI_NULL_PIO_HANDLE) {
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (c->regs == UDI_NULL_PIO_HANDLE) {
		c->regs = handle;
		udi_pio_map(map_got, gcb, 0, 0, countrtc_hw.window,
			    countrtc_hw.intr, countrtc_hw.intr_len,
			    (c->big_endian ? UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN) |
			    UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	c->intr = handle;
	udi_mem_alloc(mem_got, gcb, CRTC_M_WORDS * sizeof (udi_ubit32_t),
		      UDI_MEM_MOVABLE);
}

static const char *const attrs[] = {
	"plat_reg0_size", "plat_nirq", "plat_big_endian"
};

static void
attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	clock_t *c = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ? UDI_ATTR32_GET(c->attr) : 0;

	switch (c->step) {
	case 0:
		if (v < countrtc_hw.window) {
			udi_debug_printf("%s: %u bytes of registers, not %u\n",
					 countrtc_hw.name, (unsigned)v,
					 (unsigned)countrtc_hw.window);
			bind_end(c, UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case 1:
		c->n_irq = v;
		break;
	default:
		c->big_endian = type == UDI_ATTR_BOOLEAN && len >= 1 && c->attr[0] != 0;
		udi_pio_map(map_got, gcb, 0, 0, countrtc_hw.window,
			    countrtc_hw.regs, countrtc_hw.regs_len,
			    (c->big_endian ? UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN) |
			    UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	c->step++;
	udi_instance_attr_get(attr_got, gcb, attrs[c->step], 0, c->attr, sizeof c->attr);
}

static void
bus_channel_event(udi_channel_event_cb_t *cb)
{
	clock_t *c = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	c->binding = cb;
	c->bus = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(c->bus);
}

static void
bus_bound(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	  udi_ubit8_t endianness, udi_status_t st)
{
	clock_t *c = UDI_GCB(cb)->context;

	(void)endianness;		/* the bus's, not the device's */
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		c->bus = NULL;
		bind_end(c, st);
		return;
	}
	c->step = 0;
	udi_instance_attr_get(attr_got, UDI_GCB(cb), attrs[0], 0, c->attr, sizeof c->attr);
}

/* ---- unbind, power and enumeration ------------------------------------------------ */

static void
bus_unbound(udi_bus_bind_cb_t *cb)
{
	clock_t *c = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = c->unbinding;

	udi_cb_free(UDI_GCB(cb));
	c->unbinding = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
intr_detached(udi_intr_detach_cb_t *cb)
{
	clock_t *c = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	udi_channel_close(c->intr_channel);
	c->intr_channel = UDI_NULL_CHANNEL;
	c->attached = c->detaching = FALSE;
	teardown(c);
}

static void
detach_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	new_cb->context = gcb->context;
	UDI_MCB(new_cb, udi_intr_detach_cb_t)->interrupt_idx = 0;
	udi_intr_detach_req(UDI_MCB(new_cb, udi_intr_detach_cb_t));
}

/* After UDI_DMGMT_UNBIND, once the client is gone and the engine idle. */
static void
teardown(clock_t *c)
{
	if (c->unbinding == NULL || c->child != C_NONE || c->eng != E_IDLE ||
	    c->detaching || c->bus == NULL)
		return;
	if (c->attached) {
		c->detaching = TRUE;
		udi_cb_alloc(detach_cb_got, c->io, CB_DETACH, UDI_GCB(c->bus)->channel);
		return;
	}
	c->bound = FALSE;
	release(c);
	udi_bus_unbind_req(c->bus);
	c->bus = NULL;
}

static void
usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	clock_t *c = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		c->listed = FALSE;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (c->listed || !c->bound) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		c->listed = TRUE;
		set_string(&cb->attr_list[0], "identifier", countrtc_hw.name);
		set_string(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_RTC);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	clock_t *c = UDI_GCB(cb)->context;

	(void)parent;
	if (c->bound && op == UDI_DMGMT_SUSPEND && !c->suspended) {
		/* Requests wait. An alarm stays armed in the device. */
		c->suspended = TRUE;
		c->suspending = cb;
		kick(c);
		return;
	}
	if (c->bus != NULL && op == UDI_DMGMT_UNBIND && c->unbinding == NULL) {
		c->suspended = FALSE;
		c->unbinding = cb;
		if (c->bound)
			kick(c);
		else
			teardown(c);	/* the bind failed, the bus's did not */
		return;
	}
	if (op == UDI_DMGMT_RESUME && c->suspended) {
		c->suspended = FALSE;
		c->look_due = TRUE;	/* it has come, or arm it again */
		udi_devmgmt_ack(cb, 0, UDI_OK);
		kick(c);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- tables ---------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = { usage, enumerate, management, cleanup };
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event, bus_bound, bus_unbound, intr_attached, intr_detached
};
static udi_x_rtc_provider_ops_t rtc_ops = {
	channel_event, rtc_bind, rtc_unbind, rtc_request, rtc_event_back
};
static udi_intr_handler_ops_t intr_ops = { channel_event, intr_event };

static udi_ubit8_t op_flags[5];
static udi_primary_init_t primary = {
	&mgmt_ops, op_flags, 0, 2, sizeof (clock_t), 0, 0
};
static udi_ops_init_t ops_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_RTC, META_RTC, UDI_X_RTC_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rtc_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_list[] = {
	{ CB_BUS, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GENERIC, 0, 0, 0, 0, NULL },
	{ CB_EVENT, META_RTC, UDI_X_RTC_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_init_t udi_init_info = { &primary, NULL, ops_list, cb_list, NULL, NULL };
