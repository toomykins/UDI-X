/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/timer/timer_core.c -- a udi_gio provider with the operations
 * of timer_gio.h for the timers of one platform device. The registers belong
 * to a front end, see timer_core.h. Strict C90, one region.
 *
 * The interrupt handler clears the flags, and the region counts. The
 * environment hands an interrupt to the region before the completion of a
 * register access that came after it. The count relies on that order in two
 * places. A START first stops the timer: what arrives until that has completed
 * belongs to the run before, and what arrives later to the new one, even if
 * the START has not completed yet. And at the end of a READ only what the
 * hardware still flags is not counted yet.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "timer_gio.h"
#include "timer_core.h"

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

/* The bridge may have to drop an expiry if the region holds all of them but one,
 * and a dropped one can leave a timer that runs once running for ever. It hands
 * out events again when it has INTR_PEND. */
#define INTR_CBS	(4 * TIMER_CORE_MAX)
#define INTR_PEND	2

/* A shorter period would leave no time for anything but its interrupts. */
#define SHORTEST_PER_S	100000UL	/* 10 us */
#define NS_PER_S	1000000000UL
#define TICKS_MAX	0xFFFFFFFFUL

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* The scratch space of a request */
typedef struct {
	udi_ubit32_t	word[TIMER_S_WORDS];	/* first: the lists use them */
	udi_gio_xfer_cb_t *next;		/* in the queue */
	timer_run_t	run;			/* of a START */
	udi_ubit8_t	bytes[TIMER_GIO_READ_SIZE];
} request_t;

typedef struct {
	udi_ubit32_t	mode;
	udi_ubit32_t	expired;
	timer_run_t	run;		/* ticks 0: none yet */
	udi_ubit32_t	seen_in, seen;	/* expired and ticks in the last READ */
	udi_boolean_t	stop_due;	/* it has run once */
	udi_boolean_t	event_due;
} unit_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	timer_hw_t	hw;
	char		name[UDI_MAX_ATTR_SIZE];
	udi_pio_handle_t regs[TIMER_CORE_MAX];
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cbs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_boolean_t	running;

	/* requests, one at a time */
	udi_boolean_t	busy;
	udi_boolean_t	in_next;		/* next_request is looping */
	udi_gio_xfer_cb_t *first, *last;

	unit_t		unit[TIMER_CORE_MAX];
	udi_ubit8_t	next;			/* unit to bind or stop, or whose
						 * event is the next */

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;	/* waits for the queue and the event */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_ubit32_t	n_intr;
	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next_request(rdata_t *rd);

/* ---- times ----------------------------------------------------------------------- */

/* Clocks. UDI has no 64-bit type. */
typedef struct {
	udi_ubit32_t	hi, lo;
} wide_t;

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

static void
add(wide_t *w, udi_ubit32_t n)
{
	w->lo += n;
	if (w->lo < n)
		w->hi++;
}

/* Divides *w and returns the remainder. */
static udi_ubit32_t
divide(wide_t *w, udi_ubit32_t by)
{
	udi_ubit32_t rest = 0, top;
	udi_ubit8_t i;

	for (i = 0; i < 64; i++) {
		top = rest >> 31;
		rest = rest << 1 | w->hi >> 31;
		w->hi = w->hi << 1 | w->lo >> 31;
		w->lo <<= 1;
		if (top || rest >= by) {
			rest -= by;
			w->lo |= 1;
		}
	}
	return rest;
}

static wide_t
to_clocks(rdata_t *rd, udi_ubit32_t s, udi_ubit32_t ns)
{
	wide_t part = multiply(ns, rd->hw.clock), w = multiply(s, rd->hw.clock);

	add(&part, NS_PER_S / 2);
	(void)divide(&part, NS_PER_S);
	add(&w, part.lo);
	return w;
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

/* The time that so many ticks take. */
static void
put_time(rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t ticks, udi_ubit32_t divisor)
{
	udi_ubit32_t clock = rd->hw.clock;
	wide_t s = multiply(ticks, divisor), ns;

	ns = multiply(divide(&s, clock), NS_PER_S);
	add(&ns, clock / 2);
	(void)divide(&ns, clock);
	if (ns.lo == NS_PER_S) {
		ns.lo = 0;
		s.lo++;
	}
	put32(p, s.lo);
	put32(p + 4, ns.lo);
}

static udi_ubit32_t
shortest(rdata_t *rd)
{
	return (rd->hw.clock + SHORTEST_PER_S - 1) / SHORTEST_PER_S;
}

/* Turn a period into ticks. The smallest divisor that lets it fit the counter
 * gives the period that is nearest. FALSE: out of the limits. */
static udi_boolean_t
set_period(rdata_t *rd, timer_run_t *run, udi_ubit32_t s, udi_ubit32_t ns)
{
	wide_t w = to_clocks(rd, s, ns), most = multiply(TICKS_MAX, rd->hw.divisor_max);

	if (w.hi > most.hi || (w.hi == most.hi && w.lo > most.lo) ||
	    (w.hi == 0 && w.lo < shortest(rd)))
		return FALSE;
	run->divisor = (*rd->hw.divisor)(w.hi + 1);	/* at most divisor_max */
	add(&w, run->divisor / 2);
	(void)divide(&w, run->divisor);
	run->ticks = w.hi != 0 ? TICKS_MAX : w.lo;
	return TRUE;
}

/*
 * Ticks since the start or the last expiry. The flag is set when the counter
 * arrives at the last value. That value without a flag comes right after an
 * expiry that was counted already, or, in QEMU, right before the next one. It
 * is the end of the period if a READ has seen an earlier part of it.
 */
static udi_ubit32_t
elapsed(unit_t *u, udi_ubit32_t expired, udi_ubit32_t count)
{
	const timer_run_t *run = &u->run;
	udi_ubit32_t n = run->first < run->last ? count - run->first : run->first - count;

	if (count == run->last && (u->seen_in != expired || u->seen == 0))
		n = 0;
	else if (n >= run->ticks || count == run->last)
		n = run->ticks - 1;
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

	if (cb == NULL || !rd->child_bound)
		return;
	for (i = 0; i < rd->hw.timers; i++) {
		n = rd->next;
		rd->next = (udi_ubit8_t)(n + 1 < rd->hw.timers ? n + 1 : 0);
		if (rd->unit[n].event_due) {
			rd->unit[n].event_due = FALSE;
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
	udi_ubit16_t asked = cb->intr_result;
	udi_ubit8_t i;
	unit_t *u;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	for (i = 0; i < rd->hw.timers; i++) {
		u = &rd->unit[i];
		if ((asked >> i & 1) == 0 || u->mode == TIMER_GIO_STOPPED)
			continue;
		u->expired++;
		if (u->mode == TIMER_GIO_ONCE) {
			u->mode = TIMER_GIO_STOPPED;
			u->stop_due = TRUE;
		}
		u->event_due = TRUE;
	}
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

/* The timer of a request that was checked */
static unit_t *
unit_of(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	const udi_gio_rw_params_t *params = cb->tr_params;

	return &rd->unit[params->offset_lo];
}

/* The new run may have expired already, so this leaves its state alone. */
static void
started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	unit_t *u = unit_of(cb);

	(void)buf;
	if (st != UDI_OK || result != 0) {
		u->mode = TIMER_GIO_STOPPED;
		u->run.ticks = 0;
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	answer(cb, UDI_OK);
}

/* The run before is over, and its interrupts have arrived. */
static void
start_new(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	const udi_gio_rw_params_t *params = cb->tr_params;
	request_t *r = gcb->scratch;
	unit_t *u = unit_of(cb);

	(void)buf;
	u->expired = 0;
	u->run.ticks = 0;
	u->seen_in = u->seen = 0;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	u->mode = params->offset_hi;
	u->run = r->run;
	udi_pio_trans(started, gcb, rd->regs[params->offset_lo], TIMER_L_START, NULL, NULL);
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
	unit_t *u = unit_of(cb);
	udi_ubit32_t mode = u->mode, expired = u->expired;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (mode != TIMER_GIO_STOPPED && r->word[TIMER_S_FLAG] != 0) {
		expired++;		/* the interrupt is still to come */
		if (mode == TIMER_GIO_ONCE)
			mode = TIMER_GIO_STOPPED;
	}
	put32(r->bytes, mode);
	put32(r->bytes + 4, expired);
	put_time(rd, r->bytes + 8, mode == TIMER_GIO_STOPPED ? 0 :
		 elapsed(u, expired, r->word[TIMER_S_COUNT]), u->run.divisor);
	put_time(rd, r->bytes + 16, u->run.ticks, u->run.divisor);
	reply(cb, TIMER_GIO_READ_SIZE);
}

/* Check a request when its turn has come, and run it. */
static void
run_request(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *params = cb->tr_params;
	request_t *r = UDI_GCB(cb)->scratch;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, need = 0;
	udi_ubit32_t mode = params->offset_hi, n = params->offset_lo, ns;
	udi_boolean_t start = cb->op == TIMER_GIO_OP_START;
	udi_ubit8_t i;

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
	if (n >= rd->hw.timers || len != need ||
	    (start ? mode != TIMER_GIO_ONCE && mode != TIMER_GIO_REPEAT : mode != 0)) {
		answer(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	switch (cb->op) {
	case TIMER_GIO_OP_LIMITS:
		put_time(rd, r->bytes, shortest(rd), 1);
		put_time(rd, r->bytes + 8, TICKS_MAX, rd->hw.divisor_max);
		reply(cb, need);
		return;
	case TIMER_GIO_OP_START:
		udi_buf_read(cb->data_buf, 0, need, r->bytes);
		ns = get32(r->bytes + 4);
		if (ns >= NS_PER_S || !set_period(rd, &r->run, get32(r->bytes), ns)) {
			answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		(*rd->hw.set)(&rd->hw, &r->run, mode);
		for (i = 0; i < TIMER_S_WORDS; i++)
			r->word[i] = r->run.word[i];
		rd->unit[n].mode = TIMER_GIO_STOPPED;
		udi_pio_trans(start_new, UDI_GCB(cb), rd->regs[n], TIMER_L_STOP, NULL, NULL);
		return;
	case TIMER_GIO_OP_STOP:
		rd->unit[n].mode = TIMER_GIO_STOPPED;
		udi_pio_trans(stopped, UDI_GCB(cb), rd->regs[n], TIMER_L_STOP, NULL, NULL);
		return;
	default:
		udi_pio_trans(have_read, UDI_GCB(cb), rd->regs[n], TIMER_L_READ, NULL, NULL);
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

/* The client leaves: stop one timer after the other. */
static void
quiet(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	(void)buf;
	(void)st;
	(void)result;
	if (rd->next < rd->hw.timers) {
		udi_pio_trans(quiet, gcb, rd->regs[rd->next++], TIMER_L_STOP, NULL, NULL);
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
	udi_ubit8_t i;

	for (i = 0; i < rd->hw.timers; i++)
		if (rd->unit[i].stop_due) {
			rd->unit[i].stop_due = FALSE;
			rd->busy = TRUE;
			udi_pio_trans(stopped_once, UDI_GCB(rd->bus_cb), rd->regs[i],
				      TIMER_L_STOP, NULL, NULL);
			return TRUE;
		}
	if (cb != NULL) {
		rd->first = ((request_t *)UDI_GCB(cb)->scratch)->next;
		rd->busy = TRUE;
		if (rd->child_bound)
			run_request(rd, cb);
		else
			answer(cb, UDI_STAT_TERMINATED);
		return TRUE;
	}
	if (unbind != NULL && rd->event_cb != NULL) {
		rd->child_unbind = NULL;
		udi_cb_free(UDI_GCB(rd->event_cb));
		rd->event_cb = NULL;
		for (i = 0; i < rd->hw.timers; i++)
			rd->unit[i].mode = TIMER_GIO_STOPPED;
		rd->busy = TRUE;
		rd->next = 1;
		udi_pio_trans(quiet, UDI_GCB(unbind), rd->regs[0], TIMER_L_STOP, NULL, NULL);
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
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), rd->hw.timers, 0, UDI_OK);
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
	/* The probe or the last unbind has stopped the timers. */
	for (i = 0; i < rd->hw.timers; i++) {
		udi_memset(&rd->unit[i], 0, sizeof rd->unit[i]);
		rd->unit[i].run.divisor = 1;
	}
	rd->next = 0;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit8_t i;

	rd->child_bound = FALSE;
	for (i = 0; i < rd->hw.timers; i++)
		rd->unit[i].event_due = FALSE;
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
	const char *what = rd->hw.what != NULL ? rd->hw.what : "timer";

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("%s: bind failed: %s\n", what, problem);
	else
		udi_debug_printf("%s: %u Hz\n", what, (unsigned)rd->hw.clock);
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
	for (i = 0; i < TIMER_CORE_MAX; i++)
		rd->regs[i] = UDI_NULL_PIO_HANDLE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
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
	a->min_event_pend = INTR_PEND;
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
	udi_pio_map(intr_mapped, gcb, 0, 0, rd->hw.size, rd->hw.intr, rd->hw.n_intr,
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	if (st != UDI_OK || result != 0) {
		bind_done(rd, result == TIMER_NO_CLOCK ? "the timer has no clock" :
			  "no such timer", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->next < rd->hw.timers) {
		s[TIMER_S_CONTROL] = rd->hw.control;
		udi_pio_trans(probed, gcb, rd->regs[rd->next++], TIMER_L_PROBE, NULL, NULL);
		return;
	}
	udi_instance_attr_get(got_nirq, gcb, UDI_X_PLAT_A_NIRQ, 0, rd->attr, sizeof rd->attr);
}

static void map_regs(rdata_t *rd);

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs[rd->next++] = h;
	if (rd->next < rd->hw.timers) {
		map_regs(rd);
		return;
	}
	rd->next = 0;
	udi_pio_trans(probed, gcb, rd->regs[0], TIMER_L_IDENT, NULL, NULL);
}

static void
map_regs(rdata_t *rd)
{
	udi_ubit32_t offset = rd->next * rd->hw.stride;

	udi_pio_map(regs_mapped, UDI_GCB(rd->bus_cb), 0, offset, rd->hw.size - offset,
		    rd->hw.regs, rd->hw.n_regs, UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < rd->hw.size) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->next = 0;
	map_regs(rd);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t clock = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : 0;

	(void)length;
	if (!timer_find(rd->name, clock, &rd->hw) || rd->hw.clock < TIMER_CLOCK_MIN ||
	    rd->hw.clock > TIMER_CLOCK_MAX) {
		bind_done(rd, "unknown device, or no usable plat_clock_frequency",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr, sizeof rd->attr);
}

static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type != UDI_ATTR_STRING)
		rd->name[0] = 0;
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
	udi_instance_attr_get(got_name, UDI_GCB(cb), "compatible", 0, rd->name,
			      sizeof rd->name);
}

/* ---- unbind ---------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	udi_ubit8_t i;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	for (i = 0; i < TIMER_CORE_MAX; i++)
		udi_pio_unmap(rd->regs[i]);
	udi_pio_unmap(rd->intr_regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("%s: unbound after %u interrupts\n",
			 rd->hw.what != NULL ? rd->hw.what : "timer", (unsigned)rd->n_intr);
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
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, TIMER_S_WORDS * 4, 0, NULL },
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
