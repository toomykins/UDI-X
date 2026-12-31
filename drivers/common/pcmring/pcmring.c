/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/pcmring/pcmring.c -- see pcmring.h. It grew out of
 * udi_sb16's stream code. One region, strict C90.
 *
 * run() starts a sequence and work() decides which is next. Everything that a
 * callback changes ends in pump(), which calls work(). While work() runs, or
 * a sequence waits, a call of pump() only leaves a note.
 *
 * Nothing tells the card which period is the last with data. The card's
 * position is compared with the last one, and what lies between was played. If
 * the driver is late by more than the whole ring, the position alone cannot
 * tell. The time since the last look does.
 *
 * A timer looks just after the end of the current period. An interrupt that is
 * in time comes first and moves it. It keeps the stream going without
 * interrupts, or with some that drift away from the ends of the periods, and
 * notices a card that makes no progress.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_audio.h>
#include "pcmring.h"

#define META_BUS	1
#define META_AUDIO	2

#define OPS_BUS		1
#define OPS_AUDIO	2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_AUDIO_EVENT	5
#define CB_GCB		6

#define INTR_CBS	3
#define HANG_MS		2000		/* a stream without progress */
#define TICK_MIN	5
#define TICK_MAX	250
#define LATE_MS		2		/* the timer after a period's end */

enum { V_VOLUME, V_MUTE, CONTROLS };
enum { CH_NONE, CH_BOUND, CH_UNBINDING };
#define UNKNOWN		0xFFFFFFFFUL

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

static void pump(pcmring_t *r);
static udi_boolean_t run(pcmring_t *r, int seq);

static udi_ubit32_t
ms_since(udi_timestamp_t then)
{
	udi_time_t t = udi_time_since(then);

	return t.seconds >= 3600 ? 3600000UL :
	       t.seconds * 1000 + t.nanoseconds / 1000000UL;
}

static udi_time_t
ms_time(udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = ms % 1000 * 1000000UL;
	return t;
}

/* ---- events ------------------------------------------------------------- */

static void
ev_flush(pcmring_t *r)
{
	udi_x_audio_event_cb_t *cb;
	pcmring_stream_t *st = &r->st;

	while (r->child == CH_BOUND && r->ev_n > 0 && (st->ev_xruns > 0 || st->ev_error)) {
		cb = r->ev[--r->ev_n];
		cb->id = 0;
		cb->flags = 0;
		cb->time.sec = cb->time.nsec = 0;
		if (st->ev_xruns > 0) {
			cb->event = UDI_X_AUDIO_EV_XRUN;
			if (st->ev_xruns > 1)
				cb->flags = UDI_X_AUDIO_EVF_COALESCED;
			cb->value[0] = (udi_sbit32_t)st->ev_frames;
			cb->value[1] = 0;
			st->ev_xruns = 0;
			st->ev_frames = 0;
		} else {
			cb->event = UDI_X_AUDIO_EV_STREAM_ERROR;
			cb->value[0] = UDI_STAT_HW_PROBLEM;
			cb->value[1] = UDI_X_AUDIO_SE_HW;
			st->ev_error = FALSE;
		}
		udi_x_audio_event_ind(cb);
	}
}

/* frames: of silence played */
static void
xrun(pcmring_t *r, pcmring_stream_t *st, udi_ubit32_t frames)
{
	st->xruns++;
	st->discont = TRUE;
	if (st->ev_xruns < 255)
		st->ev_xruns++;
	if (st->ev_frames < 0x7FFFFFFFUL - frames)
		st->ev_frames += frames;
	ev_flush(r);
}

/* ---- answers ------------------------------------------------------------ */

static void
data_ack(pcmring_stream_t *st, udi_x_audio_data_cb_t *cb, udi_status_t status,
	 udi_ubit32_t frames)
{
	cb->frames = frames;
	cb->flags = 0;
	cb->pos_hi = cb->pos_lo = 0;
	cb->pos_time.sec = cb->pos_time.nsec = 0;	/* no clock */
	if (st != NULL) {
		if (status == UDI_OK && st->discont) {
			cb->flags = UDI_X_AUDIO_DF_DISCONT;
			st->discont = FALSE;
		}
		cb->pos_lo = st->pos_lo;
		cb->pos_hi = st->pos_hi;
	}
	udi_x_audio_data_ack(cb, status);
}

static void
stream_ack(pcmring_stream_t *st, udi_x_audio_stream_cb_t *cb, udi_status_t status)
{
	cb->pos_hi = cb->pos_lo = cb->xruns = 0;
	if (st != NULL) {
		cb->pos_lo = (st->pos_lo + st->part) & 0xFFFFFFFFUL;
		cb->pos_hi = st->pos_hi + (cb->pos_lo < st->pos_lo);
		cb->xruns = st->xruns;
	}
	cb->pos_time.sec = cb->pos_time.nsec = 0;
	cb->start_time.sec = cb->start_time.nsec = 0;
	cb->hw_delay = cb->transfer_frames = 0;		/* unknown */
	cb->ring_region = UDI_X_REGION_NONE;
	cb->ring_bytes = cb->pos_region_off = 0;
	udi_x_audio_stream_ack(cb, status);
}

static void
drain_end(pcmring_stream_t *st, udi_status_t status)
{
	udi_x_audio_stream_cb_t *cb = st->draining;

	st->draining = NULL;
	st->drained = FALSE;
	if (cb != NULL)
		stream_ack(st, cb, status);
}

static udi_x_audio_data_cb_t *
data_pop(pcmring_stream_t *st)
{
	udi_x_audio_data_cb_t *cb = st->q[st->q_head];

	st->q_head = (st->q_head + 1) % PCMRING_REQS;
	st->q_n--;
	return cb;
}

static void
data_abort(pcmring_stream_t *st, udi_status_t status)
{
	st->loaded = 0;
	st->ended = st->discont = FALSE;
	while (st->q_n > 0)
		data_ack(st, data_pop(st), status, 0);
}

/* ---- the ring ----------------------------------------------------------- */

udi_size_t
pcmring_fill_size(const pcmring_t *r)
{
	return r->fill_cb != NULL && r->fill_cb->buf != NULL ?
	       r->fill_cb->buf->buf_size : 0;
}

/* Is there a period to fill? Queued frames go first, in order. Then silence
 * goes to the periods that were played, the next one to play first. */
static udi_boolean_t
fill_pick(pcmring_t *r)
{
	pcmring_stream_t *st = &r->st;
	udi_ubit32_t i, slot;

	if (st->loaded < st->q_n && st->ahead < st->periods) {
		r->fill_cb = st->q[(st->q_head + st->loaded) % PCMRING_REQS];
		r->fill_slot = (st->slot + st->ahead) % st->periods;
		return TRUE;
	}
	r->fill_cb = NULL;
	for (i = st->running ? 1 : 0; i < st->periods; i++) {
		slot = (st->slot + i) % st->periods;
		if (st->stale[slot]) {
			r->fill_slot = slot;
			return TRUE;
		}
	}
	return FALSE;
}

static void
filled(pcmring_t *r)
{
	pcmring_stream_t *st = &r->st;

	st->stale[r->fill_slot] = FALSE;
	if (r->fill_cb != NULL) {
		st->has[r->fill_slot] = TRUE;
		st->ahead++;
		st->loaded++;
	}
}

static void
move(pcmring_stream_t *st, udi_ubit32_t periods)
{
	udi_ubit32_t was = st->pos_lo;

	st->pos_lo = (was + periods * st->frames) & 0xFFFFFFFFUL;
	if (st->pos_lo < was)
		st->pos_hi++;
	st->slot = (st->slot + periods) % st->periods;
}

/* The card has finished n periods. */
static void
played(pcmring_t *r, pcmring_stream_t *st, udi_ubit32_t n)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit32_t i, slot;

	for (i = 0; i < n && i < st->periods; i++) {
		slot = st->slot;
		move(st, 1);
		if (st->ahead > 0)
			st->ahead--;
		if (st->has[slot]) {
			st->has[slot] = FALSE;
			st->stale[slot] = TRUE;
			st->loaded--;
			cb = data_pop(st);
			st->ended = (cb->flags & UDI_X_AUDIO_DF_LAST) != 0;
			data_ack(st, cb, UDI_OK, (udi_ubit32_t)
				 (cb->buf != NULL ? cb->buf->buf_size / st->frame : 0));
		} else if (st->draining == NULL && !st->ended)
			xrun(r, st, st->frames);
	}
	if (n > i) {		/* the same again, as nobody has silenced it */
		move(st, n - i);
		if (st->draining == NULL && !st->ended)
			xrun(r, st, (n - i) * st->frames);
	}
}

/* The card plays frame r->at of the ring. */
static void
service(pcmring_t *r, pcmring_stream_t *st)
{
	udi_ubit32_t ring = st->periods * st->frames;
	udi_ubit32_t n, went, could, ms;

	if (r->at >= ring) {
		if (!st->failed)
			udi_debug_printf("%s: the position is not in the ring\n",
					 pcmring_hw.name);
		st->failed = TRUE;
		return;
	}
	/* It may be in the same period as before, but earlier: nearly a lap. */
	went = (r->at + ring - (st->slot * st->frames + st->part)) % ring;
	n = (st->part + went) / st->frames;

	/* If there was time for it, it may have gone round before. Take the
	 * number of laps that fits best, as QEMU moves in steps of 10 ms. The
	 * timer looks after one period, which must not count as a lap. */
	ms = ms_since(st->looked);
	could = ms < 60000 ? ms * st->rate / 1000 : ms / 1000 * st->rate;
	if (could > ring / 4 * 3 && could > went)
		n += (could - went + ring / 2) / ring * st->periods;
	st->looked = udi_time_current();

	if (n > 0)
		r->progress = TRUE;
	/* Once may be a coincidence, if the driver was late. */
	if (went != 0) {
		st->moved = st->looked;
		st->still = 0;
	} else if (++st->still >= 4 && ms_since(st->moved) >= HANG_MS && !st->failed) {
		udi_debug_printf("%s: the card stands still\n", pcmring_hw.name);
		st->failed = TRUE;
	}

	st->part = r->at % st->frames;
	played(r, st, n);
	/* The card is in a silent period, and may be close to the next: leave
	 * that one silent as well, unless the ring is too short. This holds in
	 * each silent period, not only in the first. */
	if (st->loaded == 0)
		st->ahead = st->periods > 2 ? 2 : 1;
	if (st->draining != NULL && st->q_n == 0)
		st->drained = TRUE;
}

/* ---- the timer ---------------------------------------------------------- */

/* At a tick: did periods end since the last one, but without an interrupt? */
static void
watch_interrupts(pcmring_t *r)
{
	if (r->irq_seen)
		r->quiet = 0;
	else if (r->progress && ++r->quiet == 4 && !r->no_irq) {
		udi_debug_printf("%s: no interrupts, polling\n", pcmring_hw.name);
		r->no_irq = TRUE;
	}
	r->irq_seen = r->progress = r->ticked = FALSE;
}

static void
tick(udi_cb_t *gcb)
{
	pcmring_t *r = gcb->context;

	r->timer_on = FALSE;
	r->ticked = r->look = TRUE;
	pump(r);
}

static void
stop_tick(pcmring_t *r)
{
	if (r->timer_on)
		udi_timer_cancel(r->timer_gcb);
	r->timer_on = FALSE;
}

static void
start_tick(pcmring_t *r)
{
	pcmring_stream_t *st = &r->st;
	udi_ubit32_t ms = (st->frames - st->part) * 1000 / st->rate + LATE_MS;

	stop_tick(r);
	r->timer_on = TRUE;
	udi_timer_start(tick, r->timer_gcb,
			ms_time(ms < TICK_MIN ? TICK_MIN : ms > TICK_MAX ? TICK_MAX : ms));
}

/* ---- sequences ---------------------------------------------------------- */

static void ctl_end(pcmring_t *r, udi_status_t status);
static void bind_fail(pcmring_t *r, const char *why, udi_status_t st);
static void bind_intr(pcmring_t *r);

/* A sequence is over. Its status is in r->status. */
static void
finish(pcmring_t *r)
{
	pcmring_stream_t *st = &r->st;
	int seq = r->seq;

	r->seq = PCMRING_IDLE;
	switch (seq) {
	case PCMRING_BIND:
		if (r->status != UDI_OK)
			bind_fail(r, "the card was refused", r->status);
		else
			bind_intr(r);
		break;
	case PCMRING_START:
		st->running = TRUE;
		st->looked = st->moved = udi_time_current();
		st->still = 0;
		r->irq_seen = r->progress = r->ticked = r->acked = FALSE;
		r->quiet = 0;
		r->look = FALSE;
		if (r->status != UDI_OK)
			st->failed = TRUE;		/* work() stops it */
		start_tick(r);
		break;
	case PCMRING_STOP:
		stop_tick(r);
		r->look = FALSE;
		if (r->status != UDI_OK)
			r->at = PCMRING_LOST;		/* it was not read */
		if (!st->failed)
			service(r, st);
		st->running = FALSE;
		break;
	case PCMRING_LOOK:
		if (r->status != UDI_OK)
			r->at = PCMRING_LOST;
		service(r, st);
		if (r->ticked)
			watch_interrupts(r);
		start_tick(r);
		break;
	case PCMRING_FILL:
		if (r->status != UDI_OK)
			st->failed = TRUE;
		else
			filled(r);
		break;
	case PCMRING_LEVELS:
		/* A newer SET writes all of them again, and answers for all. */
		if (r->status != UDI_OK && !r->dirty)
			ctl_end(r, UDI_STAT_HW_PROBLEM);
		break;
	default:
		break;
	}
}

/* TRUE: it goes on in a callback. */
static udi_boolean_t
advance(pcmring_t *r, udi_ubit16_t result)
{
	udi_boolean_t more;

	do {
		r->in_step = TRUE;
		r->ready = FALSE;
		more = pcmring_hw.step_fn(r, r->seq, r->step++, result);
		r->in_step = FALSE;
		if (!more) {
			finish(r);
			return FALSE;
		}
		result = r->result;
	} while (r->ready);
	return TRUE;
}

static udi_boolean_t
run(pcmring_t *r, int seq)
{
	udi_assert(r->seq == PCMRING_IDLE);
	r->seq = seq;
	r->step = 0;
	r->status = UDI_OK;
	return advance(r, 0);
}

/* What the sequence waited for is there. */
static void
resume(pcmring_t *r, udi_ubit16_t result)
{
	udi_boolean_t more;

	r->result = result;
	r->ready = TRUE;
	if (r->in_step)			/* at once: advance() sees it */
		return;
	r->busy = TRUE;
	more = advance(r, result);
	r->busy = FALSE;
	if (!more)
		pump(r);
}

static void
list_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	pcmring_t *r = gcb->context;

	(void)buf;
	if (status != UDI_OK && r->status == UDI_OK) {
		udi_debug_printf("%s: a register list failed\n", pcmring_hw.name);
		r->status = UDI_STAT_HW_PROBLEM;
	}
	resume(r, result);
}

void
pcmring_list(pcmring_t *r, int map, udi_index_t label)
{
	udi_pio_trans(list_done, r->sio_gcb, r->map[map], label, NULL, r->mem);
}

void
pcmring_dma(pcmring_t *r, udi_index_t label)
{
	udi_pio_trans(list_done, r->sio_gcb, r->dma_regs, label, NULL, r->mem);
}

static void
waited(udi_cb_t *gcb)
{
	pcmring_t *r = gcb->context;

	r->awaiting = FALSE;
	resume(r, 0);
}

void
pcmring_wait(pcmring_t *r, udi_ubit32_t ms)
{
	udi_timer_start(waited, r->wait_gcb, ms_time(ms));
}

void
pcmring_await(pcmring_t *r, udi_ubit32_t ms)
{
	if (r->step_irq) {
		resume(r, 1);
		return;
	}
	r->awaiting = TRUE;
	pcmring_wait(r, ms);
}

/* ---- stream requests ---------------------------------------------------- */

/* An error stopped it. The stream stays open and can start again. */
static void
stream_failed(pcmring_t *r, pcmring_stream_t *st)
{
	st->failed = FALSE;
	drain_end(st, UDI_STAT_HW_PROBLEM);
	data_abort(st, UDI_STAT_HW_PROBLEM);
	st->ev_error = TRUE;
	ev_flush(r);
}

static void
op_done(pcmring_t *r, pcmring_stream_t *st, udi_status_t status)
{
	udi_x_audio_stream_cb_t *cb = r->op;

	r->op = NULL;
	stream_ack(st, cb, status);
}

static udi_ubit8_t
sample_size(udi_ubit8_t format)
{
	return format == UDI_X_AUDIO_FMT_U8 ? 1 : 2;
}

/* OPEN touches no register. START sets everything. */
static udi_status_t
open_stream(pcmring_t *r, udi_x_audio_stream_cb_t *cb)
{
	const pcmring_hw_t *hw = &pcmring_hw;
	pcmring_stream_t *st = &r->st;
	udi_ubit8_t frame;

	if (cb->endpoint != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (st->open)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if (cb->format > 31 || !(hw->formats >> cb->format & 1) ||
	    cb->channels < 1 || cb->channels > 2 || cb->flags != 0 ||
	    !hw->rate_ok(cb->rate))
		return UDI_STAT_NOT_SUPPORTED;
	frame = (udi_ubit8_t)(cb->channels * sample_size(cb->format));
	if (cb->period_frames < hw->period_min || cb->period_frames > hw->period_max ||
	    cb->period_frames * frame % hw->period_align != 0 ||
	    cb->periods < 2 || cb->periods > PCMRING_PERIODS)
		return UDI_STAT_NOT_UNDERSTOOD;
	st->format = cb->format;
	st->channels = cb->channels;
	st->frame = frame;
	st->open = TRUE;
	st->rate = cb->rate;
	st->frames = cb->period_frames;
	st->periods = cb->periods;
	st->pos_hi = st->pos_lo = st->part = st->xruns = 0;
	st->failed = st->ev_error = FALSE;
	st->ev_xruns = 0;
	st->ev_frames = 0;
	cb->stream = 0;
	cb->valid_bits = 0;
	return UDI_OK;
}

/* Everything in the ring is old. work() fills it before it comes back to the
 * request. */
static void
prepare(pcmring_stream_t *st)
{
	udi_ubit32_t i;

	st->slot = st->ahead = st->loaded = 0;
	st->pos_hi = st->pos_lo = st->part = 0;
	st->ended = st->discont = FALSE;
	for (i = 0; i < PCMRING_PERIODS; i++) {
		st->has[i] = FALSE;
		st->stale[i] = TRUE;
	}
	st->preparing = TRUE;
}

/* One step of the oldest stream request. DRAIN leaves the queue at once, so
 * that STOP, FLUSH or CLOSE can end it. TRUE: look what to do next. FALSE:
 * there is no request, or a sequence waits. */
static udi_boolean_t
op_run(pcmring_t *r)
{
	pcmring_stream_t *st = &r->st;
	udi_x_audio_stream_cb_t *cb;
	udi_status_t status;

	if (r->op == NULL) {
		if (r->op_n == 0)
			return FALSE;
		r->op = r->op_q[r->op_head];
		r->op_head = (r->op_head + 1) % PCMRING_REQS;
		r->op_n--;
		r->op_step = 0;
	}
	cb = r->op;
	if (cb->op >= UDI_X_AUDIO_ST_START_LINKED) {	/* nothing to link */
		op_done(r, NULL, UDI_STAT_NOT_SUPPORTED);
		return TRUE;
	}
	if (cb->op == UDI_X_AUDIO_ST_OPEN) {
		status = open_stream(r, cb);
		op_done(r, status == UDI_OK ? st : NULL, status);
		return TRUE;
	}
	if (cb->stream != 0 || !st->open) {
		op_done(r, NULL, UDI_STAT_NOT_UNDERSTOOD);
		return TRUE;
	}
	switch (cb->op) {
	case UDI_X_AUDIO_ST_START:
		if (r->op_step == 0 && st->running) {
			op_done(r, st, UDI_STAT_INVALID_STATE);
			return TRUE;
		}
		if (r->op_step == 0) {
			prepare(st);
			r->op_step = 1;
			return TRUE;
		}
		if (r->op_step == 1 && st->preparing) {
			st->preparing = FALSE;
			if (st->ahead == 0)
				st->ahead = 1;
			r->op_step = 2;
			return !run(r, PCMRING_START);
		}
		/* or it has failed and been stopped again */
		op_done(r, st, st->running ? UDI_OK : UDI_STAT_HW_PROBLEM);
		return TRUE;
	case UDI_X_AUDIO_ST_POSITION:
		if (r->op_step == 0 && st->running) {
			r->op_step = 1;
			return !run(r, PCMRING_LOOK);
		}
		op_done(r, st, UDI_OK);
		return TRUE;
	case UDI_X_AUDIO_ST_DRAIN:
		if (st->draining != NULL || (!st->running && st->q_n > 0)) {
			op_done(r, st, UDI_STAT_INVALID_STATE);
			return TRUE;
		}
		if (!st->running) {
			op_done(r, st, UDI_OK);
			return TRUE;
		}
		st->draining = cb;
		r->op = NULL;
		if (st->q_n == 0)
			st->drained = TRUE;
		return TRUE;
	case UDI_X_AUDIO_ST_STOP:
		if (r->op_step == 0 && !st->running) {
			op_done(r, st, UDI_STAT_INVALID_STATE);
			return TRUE;
		}
		r->op_step = 1;
		if (st->running)
			return !run(r, PCMRING_STOP);
		/* What was not played to its end stays queued. START loads it
		 * again. */
		st->loaded = 0;
		drain_end(st, UDI_STAT_ABORTED);
		op_done(r, st, UDI_OK);
		return TRUE;
	default:			/* FLUSH, CLOSE */
		if (st->running)
			return !run(r, PCMRING_STOP);
		drain_end(st, UDI_STAT_ABORTED);
		data_abort(st, UDI_STAT_ABORTED);
		if (cb->op == UDI_X_AUDIO_ST_CLOSE)
			st->open = FALSE;
		op_done(r, st, UDI_OK);
		if (cb->op == UDI_X_AUDIO_ST_FLUSH)
			st->pos_hi = st->pos_lo = st->part = 0;
		return TRUE;
	}
}

/* All control requests ask for what att[] and mute[] have, so they end
 * together. */
static void
ctl_end(pcmring_t *r, udi_status_t status)
{
	udi_x_audio_control_cb_t *cb;

	while (r->ctl_n > 0) {
		cb = r->ctl_q[--r->ctl_n];
		udi_x_audio_control_ack(cb, status);
	}
}

/* ---- what is next ------------------------------------------------------- */

/* The client leaves: all it still has here goes back, then its unbind cb. */
static void
leave(pcmring_t *r)
{
	udi_x_audio_bind_cb_t *cb = r->child_cb;
	pcmring_stream_t *st = &r->st;

	if (r->op != NULL)
		op_done(r, NULL, UDI_STAT_TERMINATED);
	while (r->op_n > 0) {
		r->op = r->op_q[r->op_head];
		r->op_head = (r->op_head + 1) % PCMRING_REQS;
		r->op_n--;
		op_done(r, NULL, UDI_STAT_TERMINATED);
	}
	ctl_end(r, UDI_STAT_TERMINATED);
	drain_end(st, UDI_STAT_TERMINATED);
	data_abort(st, UDI_STAT_TERMINATED);
	st->open = st->failed = st->preparing = FALSE;
	st->ev_error = FALSE;		/* not for the next client */
	st->ev_xruns = 0;
	if (r->ev_n < PCMRING_EVENTS)
		return;			/* until event_res() */
	while (r->ev_n > 0)
		udi_cb_free(UDI_GCB(r->ev[--r->ev_n]));
	r->child = CH_NONE;
	r->child_cb = NULL;
	udi_x_audio_unbind_ack(cb);
}

static void teardown(pcmring_t *r);

/* One thing. TRUE: call it again. */
static udi_boolean_t
work_step(pcmring_t *r)
{
	pcmring_stream_t *st = &r->st;

	if (r->unbind != NULL) {
		teardown(r);
		return FALSE;
	}
	if (!r->up)
		return FALSE;
	if (st->running) {
		if (st->failed || st->drained || r->child == CH_UNBINDING)
			return !run(r, PCMRING_STOP);
		if (r->look) {
			/* An interrupt that nobody took holds the line, and there
			 * would never be another edge. */
			if (r->ticked && !r->irq_seen && r->quiet > 0 && !r->acked) {
				r->acked = TRUE;
				return !run(r, PCMRING_ACK);
			}
			r->look = r->acked = FALSE;
			return !run(r, PCMRING_LOOK);
		}
	} else {
		if (st->failed && st->preparing) {	/* a transfer may hang */
			st->preparing = FALSE;
			return !run(r, PCMRING_STOP);
		}
		if (st->failed)
			stream_failed(r, st);
		if (st->drained)
			drain_end(st, UDI_OK);
	}
	if (r->child == CH_UNBINDING) {
		leave(r);
		return FALSE;
	}
	if ((st->running || st->preparing) && fill_pick(r))
		return !run(r, PCMRING_FILL);
	if (r->dirty) {
		r->dirty = FALSE;
		return !run(r, PCMRING_LEVELS);
	}
	ctl_end(r, UDI_OK);
	return op_run(r);
}

static void
pump(pcmring_t *r)
{
	r->again = TRUE;
	if (r->busy || r->seq != PCMRING_IDLE)
		return;
	r->busy = TRUE;
	/* again: the client may have called while it got an answer */
	while (r->again) {
		r->again = FALSE;
		if (work_step(r))
			r->again = TRUE;
		if (r->seq != PCMRING_IDLE)
			break;
	}
	r->busy = FALSE;
}

/* ---- interrupts --------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	pcmring_t *r = UDI_GCB(cb)->context;
	int what = pcmring_hw.irq(r, cb->intr_result);

	(void)flags;
	r->n_intr++;
	udi_intr_event_rdy(cb);
	if (what & PCMRING_STEP) {
		r->step_irq = TRUE;
		if (r->awaiting) {
			udi_timer_cancel(r->wait_gcb);
			r->awaiting = FALSE;
			resume(r, 1);
		}
	}
	if (what & PCMRING_PERIOD) {
		r->irq_seen = TRUE;
		if (r->st.running) {
			r->look = TRUE;
			pump(r);
		}
	}
}

/* ---- bind --------------------------------------------------------------- */

static void bind_next(pcmring_t *r);

static void
bind_fail(pcmring_t *r, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = r->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("%s: bind failed: %s\n", pcmring_hw.name, why);
	r->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	pcmring_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->bound_cb = cb;
	r->map[0] = r->map[1] = r->dma_regs = r->intr_regs = UDI_NULL_PIO_HANDLE;
	r->intr_channel = UDI_NULL_CHANNEL;
	r->irq = r->channel = UNKNOWN;
	/* 0 dB, but muted */
	r->mute[0] = r->mute[1] = 1;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	pcmring_t *r = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_fail(r, "no bus", st);
		return;
	}
	r->bus_gcb = UDI_GCB(cb);
	r->constraints = constraints;
	r->have_constraints = TRUE;
	bind_next(r);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	pcmring_t *r = gcb->context;

	new_cb->context = r;
	if (r->sio_gcb == NULL)
		r->sio_gcb = new_cb;
	else if (r->wait_gcb == NULL)
		r->wait_gcb = new_cb;
	else
		r->timer_gcb = new_cb;
	bind_next(r);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	pcmring_t *r = gcb->context;

	(void)len;
	if (type != UDI_ATTR_UBIT32) {
		bind_fail(r, "interrupt line or DMA channel not known",
			  UDI_STAT_ATTR_MISMATCH);
		return;
	}
	bind_next(r);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	pcmring_t *r = gcb->context;

	r->mem = mem;
	bind_next(r);
}

static void
got_map(udi_cb_t *gcb, udi_pio_handle_t h)
{
	pcmring_t *r = gcb->context;

	r->map[r->map[0] != UDI_NULL_PIO_HANDLE] = h;
	bind_next(r);
}

static void
got_dma_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	pcmring_t *r = gcb->context;

	r->dma_regs = h;
	bind_next(r);
}

static void
got_ring(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	pcmring_t *r = gcb->context;
	udi_ubit32_t bus;

	(void)gap;
	(void)single;
	(void)must_swap;		/* samples are bytes here */
	if (mem == NULL) {
		bind_fail(r, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	r->dma = mem;
	r->dmah = h;
	if (!(sg->scgth_format & UDI_SCGTH_32) || sg->scgth_num_elements != 1) {
		bind_fail(r, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	bus = sg->scgth_elements.el32p[0].block_busaddr;
	/* The controller would wrap around in a wrong place, or read from a wrong
	 * one. */
	if (!isadma_setup(r->sio_gcb->scratch, r->channel, bus,
			  (udi_ubit32_t)pcmring_hw.dma_size, 0)) {
		bind_fail(r, "DMA memory out of reach", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	r->bus = bus;
	bind_next(r);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	pcmring_t *r = gcb->context;

	if (st != UDI_OK) {
		bind_fail(r, "DMA constraints refused", st);
		return;
	}
	r->constraints = constraints;
	udi_dma_mem_alloc(got_ring, gcb, constraints, UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN,
			  1, pcmring_hw.dma_size, 0);
}

/* Get the next thing that is still missing, then turn to the card. */
static void
bind_next(pcmring_t *r)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = { ISADMA_CONSTRAINTS };
	const pcmring_hw_t *hw = &pcmring_hw;
	udi_cb_t *gcb = r->bus_gcb;
	int i;

	if (r->timer_gcb == NULL) {
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	if (r->irq == UNKNOWN) {
		udi_instance_attr_get(got_attr, gcb, "%isa_irq0", 0, &r->irq, sizeof r->irq);
		return;
	}
	if (r->channel == UNKNOWN) {
		udi_instance_attr_get(got_attr, gcb, "%isa_dma0", 0, &r->channel,
				      sizeof r->channel);
		return;
	}
	if (r->irq > 15 || r->channel > 7 || !(hw->lines >> r->irq & 1) ||
	    !(hw->channels >> r->channel & 1)) {
		bind_fail(r, "not a line and channel of this card", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (r->mem == NULL) {
		udi_mem_alloc(got_mem, gcb, hw->mem_size, UDI_MEM_MOVABLE);
		return;
	}
	for (i = 0; i < 2; i++)
		if (hw->map[i].n != 0 && r->map[i] == UDI_NULL_PIO_HANDLE) {
			udi_pio_map(got_map, gcb, hw->map[i].regset, 0, hw->map[i].length,
				    hw->map[i].list, hw->map[i].n,
				    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
			return;
		}
	if (r->dma_regs == UDI_NULL_PIO_HANDLE) {
		udi_pio_map(got_dma_regs, gcb, ISADMA_REGSET, 0, ISADMA_LENGTH,
			    (udi_pio_trans_t *)r->dma_list,
			    isadma_list(r->dma_list, r->channel),
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	if (r->dma == NULL) {
		udi_dma_constraints_attr_set(got_constraints, gcb, r->constraints, attrs,
					     sizeof attrs / sizeof attrs[0], 0);
		return;
	}
	r->scratch = r->sio_gcb->scratch;
	(void)run(r, PCMRING_BIND);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	pcmring_t *r = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = r;
	a->interrupt_idx = 0;
	a->min_event_pend = INTR_CBS;
	a->preprocessing_handle = r->intr_regs;
	r->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	pcmring_t *r = gcb->context;

	r->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, r->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	pcmring_t *r = gcb->context;

	r->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, r);
}

static void
bind_intr(pcmring_t *r)
{
	const pcmring_map_t *m = &pcmring_hw.intr;

	udi_pio_map(intr_mapped, r->bus_gcb, m->regset, 0, m->length, m->list, m->n,
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	pcmring_t *r = gcb->context;
	udi_channel_event_cb_t *cb;

	new_cb->context = r;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++r->n_event_cbs < INTR_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, r->intr_channel);
		return;
	}
	r->up = TRUE;
	cb = r->bound_cb;
	r->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	pcmring_t *r = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(r, "no interrupt", st);
		return;
	}
	r->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, r->bus_gcb, CB_INTR_EVENT, r->intr_channel);
}

/* ---- unbind ------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
leave_bus(pcmring_t *r)
{
	udi_bus_unbind_req(UDI_MCB(r->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	pcmring_t *r = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	r->intr_attached = FALSE;
	udi_channel_close(r->intr_channel);
	leave_bus(r);
}

/* The child has gone, so no stream is open and the DMA channel is closed.
 * PCMRING_OFF comes back here through pump(). */
static void
teardown(pcmring_t *r)
{
	if (r->leaving)
		return;
	stop_tick(r);
	r->up = FALSE;
	if (r->touched) {
		r->touched = FALSE;
		if (run(r, PCMRING_OFF))
			return;
	}
	r->leaving = TRUE;
	if (r->intr_attached)
		udi_cb_alloc(got_detach, r->sio_gcb, CB_INTR_DETACH, r->bus_gcb->channel);
	else {
		if (r->intr_channel != UDI_NULL_CHANNEL)
			udi_channel_close(r->intr_channel);
		leave_bus(r);
	}
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	pcmring_t *r = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = r->unbind;

	if (r->dma != NULL)
		udi_dma_free(r->dmah);
	udi_pio_unmap(r->map[0]);
	udi_pio_unmap(r->map[1]);
	udi_pio_unmap(r->dma_regs);
	udi_pio_unmap(r->intr_regs);
	if (r->mem != NULL)
		udi_mem_free(r->mem);
	if (r->have_constraints)
		udi_dma_constraints_free(r->constraints);
	if (r->sio_gcb != NULL)
		udi_cb_free(r->sio_gcb);
	if (r->wait_gcb != NULL)
		udi_cb_free(r->wait_gcb);
	if (r->timer_gcb != NULL)
		udi_cb_free(r->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	r->bus_gcb = NULL;
	r->unbind = NULL;
	udi_debug_printf("%s: unbound after %u interrupts\n", pcmring_hw.name,
			 (unsigned)r->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_x_audio provider ----------------------------------------------- */

static pcmring_t *
ring_of(udi_cb_t *gcb)
{
	return ((chan_t *)gcb->context)->rdata;
}

static void
audio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_client_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	pcmring_t *r = ring_of(gcb);
	udi_x_audio_bind_cb_t *cb = r->child_cb;

	new_cb->context = gcb->context;
	r->ev[r->ev_n++] = UDI_MCB(new_cb, udi_x_audio_event_cb_t);
	if (r->ev_n < PCMRING_EVENTS) {
		udi_cb_alloc(got_client_event, gcb, CB_AUDIO_EVENT, gcb->channel);
		return;
	}
	r->child = CH_BOUND;
	r->child_cb = NULL;
	cb->max_req = PCMRING_REQS;
	cb->n_ind = PCMRING_EVENTS;
	cb->instance_flags = 0;
	cb->function_id = pcmring_hw.function_id;
	cb->function_rev = r->rev;
	cb->subsystem_id = 0;
	cb->n_endpoints = 1;
	cb->n_terminals = 1;
	cb->n_controls = CONTROLS;
	cb->flags = 0;
	cb->bus_type = UDI_X_AUDIO_BUS_UNKNOWN;	/* there is none for ISA */
	cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
	udi_x_audio_bind_ack(cb, UDI_OK);
}

static void
audio_bind_req(udi_x_audio_bind_cb_t *cb)
{
	pcmring_t *r = ring_of(UDI_GCB(cb));
	udi_ubit16_t version = cb->meta_version;

	cb->meta_version = UDI_X_AUDIO_VERSION;
	if (!r->up || r->child != CH_NONE || r->child_cb != NULL || r->unbind != NULL) {
		udi_x_audio_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (version != UDI_X_AUDIO_VERSION) {
		udi_x_audio_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	r->child_cb = cb;
	udi_cb_alloc(got_client_event, UDI_GCB(cb), CB_AUDIO_EVENT, UDI_GCB(cb)->channel);
}

static void
audio_unbind_req(udi_x_audio_bind_cb_t *cb)
{
	pcmring_t *r = ring_of(UDI_GCB(cb));

	r->child = CH_UNBINDING;
	r->child_cb = cb;
	pump(r);
}

static void
endpoint_req(udi_x_audio_endpoint_cb_t *cb)
{
	const pcmring_hw_t *hw = &pcmring_hw;
	int i;

	if (cb->id != 0) {
		udi_x_audio_endpoint_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->direction = UDI_X_AUDIO_DIR_PLAYBACK;
	cb->excl_group = 0;
	cb->formats = hw->formats;
	cb->valid_bits_max = 16;
	cb->channels_min = 1;
	cb->channels_max = 2;
	cb->n_fmtsets = 0;
	cb->rates = hw->rates;
	cb->rate_min = hw->rate_min;
	cb->rate_max = hw->rate_max;
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->chmap[i] = UDI_X_AUDIO_CH_NONE;
	cb->chmap[0] = UDI_X_AUDIO_CH_FL;
	cb->chmap[1] = UDI_X_AUDIO_CH_FR;
	cb->terminals = 1;
	cb->period_min = hw->period_min;
	cb->period_max = hw->period_max;
	cb->period_align = hw->period_align;
	cb->periods_max = PCMRING_PERIODS;
	cb->ep_flags = 0;
	cb->hw_delay = cb->ext_delay_ns = 0;
	cb->clock_domain = UDI_X_AUDIO_CLK_OWN;
	cb->clock_flags = 0;
	udi_x_audio_endpoint_ack(cb, UDI_OK);
}

static void
terminal_req(udi_x_audio_terminal_cb_t *cb)
{
	if (cb->id != 0) {
		udi_x_audio_terminal_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->direction = UDI_X_AUDIO_DIR_PLAYBACK;
	cb->location = UDI_X_AUDIO_LOC_EXTERNAL;
	cb->usage = UDI_X_AUDIO_TT_LINE;
	cb->flags = UDI_X_AUDIO_TF_PRESENT;
	cb->sequence = 0;
	cb->color = 0xFFFFFFFFUL;
	cb->jack_control = UDI_X_AUDIO_NONE;
	cb->group = 0;
	cb->endpoints = 1;
	cb->sink_id = 0;
	udi_x_audio_terminal_ack(cb, UDI_OK);
}

/* The nearest step. */
static udi_ubit8_t
from_db(udi_sbit32_t db)
{
	udi_sbit32_t step = (udi_sbit32_t)pcmring_hw.step, steps = pcmring_hw.steps;

	if (db >= 0)
		return 0;
	if (db <= -steps * step)
		return pcmring_hw.steps;
	return (udi_ubit8_t)((step / 2 - db) / step);
}

static void
ctl_info(udi_x_audio_control_cb_t *cb)
{
	udi_sbit32_t step = (udi_sbit32_t)pcmring_hw.step;
	udi_boolean_t volume = cb->id == V_VOLUME;

	cb->usage = volume ? UDI_X_AUDIO_CU_VOLUME : UDI_X_AUDIO_CU_MUTE;
	cb->type = volume ? UDI_X_AUDIO_CT_DB : UDI_X_AUDIO_CT_BOOL;
	cb->target_kind = UDI_X_AUDIO_TGT_ENDPOINT;
	cb->target = 0;
	cb->flags = UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_WRITE | UDI_X_AUDIO_CF_PER_CHANNEL;
	cb->n_values = 2;
	cb->min = volume ? -step * pcmring_hw.steps : 0;
	cb->max = volume ? 0 : 1;
	cb->step = volume ? step : 1;
	cb->label_msg = cb->reserved = 0;
}

static void
control_req(udi_x_audio_control_cb_t *cb)
{
	pcmring_t *r = ring_of(UDI_GCB(cb));
	udi_status_t st = UDI_OK;
	int i, first = cb->op == UDI_X_AUDIO_CTL_INFO ? 0 : cb->first_channel;

	if (r->child != CH_BOUND)
		st = UDI_STAT_TERMINATED;
	else if (cb->op > UDI_X_AUDIO_CTL_SET)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->id >= CONTROLS || first > 1)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->op == UDI_X_AUDIO_CTL_SET && r->ctl_n == PCMRING_REQS)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_x_audio_control_ack(cb, st);
		return;
	}
	if (cb->op == UDI_X_AUDIO_CTL_INFO)
		ctl_info(cb);
	for (i = first; cb->op == UDI_X_AUDIO_CTL_SET && i < 2; i++) {
		if (cb->id == V_VOLUME)
			r->att[i] = from_db(cb->value[i - first]);
		else
			r->mute[i] = cb->value[i - first] != 0;
	}
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = first + i > 1 ? 0 : cb->id == V_MUTE ? r->mute[first + i] :
			       -(udi_sbit32_t)r->att[first + i] * (udi_sbit32_t)pcmring_hw.step;
	if (cb->op != UDI_X_AUDIO_CTL_SET) {
		udi_x_audio_control_ack(cb, UDI_OK);
		return;
	}
	r->ctl_q[r->ctl_n++] = cb;
	r->dirty = TRUE;
	pump(r);
}

static void
stream_req(udi_x_audio_stream_cb_t *cb)
{
	pcmring_t *r = ring_of(UDI_GCB(cb));

	if (r->child != CH_BOUND || r->op_n == PCMRING_REQS) {
		stream_ack(NULL, cb, r->child != CH_BOUND ? UDI_STAT_TERMINATED :
			   UDI_STAT_BUSY);
		return;
	}
	r->op_q[(r->op_head + r->op_n) % PCMRING_REQS] = cb;
	r->op_n++;
	pump(r);
}

static void
data_req(udi_x_audio_data_cb_t *cb)
{
	pcmring_t *r = ring_of(UDI_GCB(cb));
	pcmring_stream_t *st = &r->st;
	udi_size_t len = cb->buf != NULL ? cb->buf->buf_size : 0, full;
	udi_status_t status = UDI_OK;

	full = st->frames * st->frame;
	if (r->child != CH_BOUND)
		status = UDI_STAT_TERMINATED;
	else if (cb->stream != 0 || !st->open || cb->dir != UDI_X_AUDIO_DIR_PLAYBACK)
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (st->draining != NULL)
		status = UDI_STAT_INVALID_STATE;
	else if ((cb->flags & UDI_X_AUDIO_DF_LAST) ? len > full || len % st->frame != 0 :
		 len != full)
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (st->q_n == PCMRING_REQS)
		status = UDI_STAT_BUSY;
	if (status != UDI_OK) {
		data_ack(NULL, cb, status, 0);
		return;
	}
	st->q[(st->q_head + st->q_n) % PCMRING_REQS] = cb;
	st->q_n++;
	if (st->running) {		/* where is the card now? */
		r->look = TRUE;
		pump(r);
	}
}

static void
event_res(udi_x_audio_event_cb_t *cb)
{
	pcmring_t *r = ring_of(UDI_GCB(cb));

	udi_assert(r->ev_n < PCMRING_EVENTS);
	r->ev[r->ev_n++] = cb;
	if (r->child == CH_UNBINDING)
		pump(r);
	else
		ev_flush(r);
}

/* ---- management --------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
attr_word(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t value)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, value);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	pcmring_t *r = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!r->up)
			break;
		attr_word(&a[0], "audio_bus_type", UDI_X_AUDIO_BUS_UNKNOWN);
		attr_word(&a[1], "audio_function_id", pcmring_hw.function_id);
		attr_word(&a[2], "audio_locator", 0);
		attr_string(&a[3], "identifier", pcmring_hw.identifier);
		attr_string(&a[4], "address_locator", "0");
		cb->attr_valid_length = PCMRING_ATTRS;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_AUDIO);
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
	pcmring_t *r = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || r->bus_gcb == NULL || r->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	r->unbind = cb;
	pump(r);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

udi_mgmt_ops_t pcmring_mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
static udi_x_audio_provider_ops_t audio_ops = {
	audio_channel_event_ind, audio_bind_req, audio_unbind_req, endpoint_req,
	terminal_req, control_req, stream_req, data_req, event_res
};

const udi_ubit8_t pcmring_op_flags[9] = { 0 };

udi_ops_init_t pcmring_ops_init[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, pcmring_op_flags },
	{ OPS_AUDIO, META_AUDIO, UDI_X_AUDIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&audio_ops, pcmring_op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, pcmring_op_flags },
	{ 0 }
};
udi_cb_init_t pcmring_cb_init[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 1, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_AUDIO_EVENT, META_AUDIO, UDI_X_AUDIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_gcb_init_t pcmring_gcb_init[] = {
	{ CB_GCB, ISADMA_SCRATCH },
	{ 0 }
};
