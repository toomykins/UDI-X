
/*
 * File: env/common/udi_timer.c
 *
 * UDI Timer Services and Functions.
 */

/*
 * $Copyright udi_reference:
 * 
 * 
 *    Copyright (c) 1995-2001; Compaq Computer Corporation; Hewlett-Packard
 *    Company; Interphase Corporation; The Santa Cruz Operation, Inc;
 *    Software Technologies Group, Inc; and Sun Microsystems, Inc
 *    (collectively, the "Copyright Holders").  All rights reserved.
 * 
 *    Redistribution and use in source and binary forms, with or without
 *    modification, are permitted provided that the conditions are met:
 * 
 *            Redistributions of source code must retain the above
 *            copyright notice, this list of conditions and the following
 *            disclaimer.
 * 
 *            Redistributions in binary form must reproduce the above
 *            copyright notice, this list of conditions and the following
 *            disclaimers in the documentation and/or other materials
 *            provided with the distribution.
 * 
 *            Neither the name of Project UDI nor the names of its
 *            contributors may be used to endorse or promote products
 *            derived from this software without specific prior written
 *            permission.
 * 
 *    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *    "AS IS," AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *    A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *    HOLDERS OR ANY CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *    INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *    BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 *    OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 *    ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
 *    TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
 *    USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 *    DAMAGE.
 * 
 *    THIS SOFTWARE IS BASED ON SOURCE CODE PROVIDED AS A SAMPLE REFERENCE
 *    IMPLEMENTATION FOR VERSION 1.01 OF THE UDI CORE SPECIFICATION AND/OR
 *    RELATED UDI SPECIFICATIONS. USE OF THIS SOFTWARE DOES NOT IN AND OF
 *    ITSELF CONSTITUTE CONFORMANCE WITH THIS OR ANY OTHER VERSION OF ANY
 *    UDI SPECIFICATION.
 * 
 * 
 * $
 */

#include <udi_env.h>

/*
 * 2026: the heartbeat is no longer a fixed tick.  It used to run every
 * _OSDEP_SHORT_TIMER_THRESHOLD ticks while any timer was pending, so a
 * driver with one 3 s repeating timer woke its environment 50 times a
 * second (20 ms on the original host).  Now each heartbeat is armed for the next
 * moment something must happen: the soonest short_q expiry, or the long_q
 * check that moves the soonest long timer onto short_q (see
 * _udi_timer_next_locked).  The short_q/long_q bookkeeping is unchanged.
 *
 * Re-arming earlier (a new timer due before the armed heartbeat) bumps
 * hb_gen; each heartbeat carries its generation as its argument, and a
 * superseded one that still fires returns without doing anything.  The
 * superseded osdep timer is cancelled only where the osdep says that is
 * safe from any context (_OSDEP_TIMER_CANCEL_SAFE): posix fires timers
 * from a list walk that a cancel could pull an element out of.
 */
typedef struct {
	_OSDEP_MUTEX_T lock;
	udi_boolean_t heartbeat_running;	/* bookkeeping is live */
	udi_ubit32_t last_time_run;
	udi_ubit32_t long_elapsed;	/* Time since we last checked long_q */
	udi_queue_t short_q;
	udi_queue_t long_q;
	_OSDEP_TIMER_T heartbeat_timer_id;
	udi_boolean_t hb_armed;		/* a current-generation heartbeat */
	udi_ubit32_t hb_due;		/* ... is armed for this tick */
	unsigned long hb_gen;		/* generation of the armed one */
} _udi_timer_t;

_udi_timer_t *_udi_timer_info;

STATIC void _udi_timer_heartbeat(void *arg);
STATIC void _udi_timer_arm_locked(_udi_timer_t *timer_info,
				  udi_ubit32_t curr_time);

/* 
 * This is typically called from _udi_alloc_init. 
 */
void
_udi_timer_init(void)
{
	_udi_timer_info = _OSDEP_MEM_ALLOC(sizeof (*_udi_timer_info),
					   0, UDI_WAITOK);
	_OSDEP_MUTEX_INIT(&_udi_timer_info->lock, "_udi_timer_lock");
	UDI_QUEUE_INIT(&_udi_timer_info->short_q);
	UDI_QUEUE_INIT(&_udi_timer_info->long_q);
	_udi_timer_info->hb_armed = FALSE;
	_udi_timer_info->hb_gen = 0;
}

void
_udi_timer_deinit(void)
{
	/*
	 * TODO: cancel timer.
	 * _OSDEP_TIMER_CANCEL(...)
	 */
	_OSDEP_MUTEX_DEINIT(&_udi_timer_info->lock);
	_OSDEP_MEM_FREE(_udi_timer_info);
}

STATIC udi_ubit32_t
_udi_timer_repeating_recalc(_udi_cb_t *cb,
			    udi_ubit32_t curr_time,
			    udi_ubit32_t *my_ticks_left)
{
	udi_sbit32_t ticks_left, ticks_beyond;
	udi_ubit32_t start_time, interval_ticks, nmissed;

	interval_ticks = cb->cb_allocm._u.timer_request.interval_ticks;
	start_time = cb->cb_allocm._u.timer_request.start_time;

	/*
	 * Increment start_time to the beginning of the next interval. 
	 */
	start_time += interval_ticks;
	/*
	 * Calculate how far we are beyond the start of next interval. 
	 */
	ticks_beyond = curr_time - start_time;
	/*
	 * Note:  the only way ticks_beyond can be negative here as the
	 * result of this modulo-2^32 unsigned subtraction is if curr_time
	 * is more than 0x7fffffff ticks "ahead of" start_time, modulo 2^32,
	 * (over half a year in 100Hz ticks).  Or if the timer popped early
	 * (ie. curr_time really is behind the new start_time).  Neither
	 * should be occuring.  See the little example test program,
	 * timer-calc.c, for an example of how this works. 
	 */
	_OSDEP_ASSERT(ticks_beyond >= 0);

	/*
	 * Calculate nmissed and further update start_time and ticks_beyond
	 * as needed.
	 */
	nmissed = 0;
	while (ticks_beyond > interval_ticks) {
		nmissed++;
		ticks_beyond -= interval_ticks;
		start_time += interval_ticks;
	}
	cb->cb_allocm._u.timer_request.start_time = start_time;

	/*
	 * Calculate ticks_left to end of the next interval.
	 */
	ticks_left = interval_ticks - ticks_beyond;
	*my_ticks_left = ticks_left;

	return nmissed;
}

udi_ubit32_t
_udi_timer_start(udi_timer_expired_call_t *callback,
		 _udi_cb_t *cb,
		 udi_ubit32_t ticks,
		 _udi_timer_start_caller_t caller)
{
	_udi_timer_t *timer_info = _udi_timer_info;
	udi_ubit32_t curr_time, nmissed = 0;

	/*
	 * Fill in the timer-specific portions of the control block 
	 */
	cb->cb_flags |= _UDI_CB_CALLBACK;
	cb->cb_func = (_udi_callback_func_t *)callback;
	cb->cb_allocm.alloc_state = _UDI_ALLOC_TIMER;

	_OSDEP_MUTEX_LOCK(&timer_info->lock);

	curr_time = (udi_ubit32_t)_OSDEP_CURR_TIME_IN_TICKS;

	/*
	 * 2026: UDI timers expire no sooner than their interval.  Tick time
	 * is floored, so "now" is somewhere inside tick curr_time: counting
	 * n ticks from curr_time could expire up to one tick early.  Count
	 * from the end of the current tick instead (+1), for one-shot timers
	 * and for a repeating timer's base time (each later period is then
	 * measured from a base no earlier than the real start).  The cost is
	 * up to one tick of extra latency.
	 */
	if (caller != _UDI_TIMER_START) {
		if (caller == _UDI_TIMER_START_REPEATING) {
			/*
			 * Starting repeating timer. 
			 */
			cb->cb_allocm._u.timer_request.start_time =
				curr_time + 1;
			ticks += 1;
		} else {
			/*
			 * Restarting repeating timer. Recalculate stuff. 
			 */
			/*
			 * 2026: with this curr_time, not a newer one: ticks is
			 * counted from it below.  A tick that passed between
			 * two reads made the timer pop one tick early.
			 */
			nmissed = _udi_timer_repeating_recalc(cb, curr_time,
							      &ticks);
		}
	} else {
		ticks += 1;
	}
	/*
	 * To be synced up properly with _udi_timer_heartbeat we need
	 * to make ticks indicate an interval that starts from when
	 * the heartbeat last ran, so make that adjustment here.
	 */
	ticks += (timer_info->heartbeat_running) ?
		(curr_time - timer_info->last_time_run) : 0;

	/*
	 * Put the timer on the appropriate timeout list
	 */
	if (ticks > _OSDEP_LONG_TIMER_THRESHOLD) {
		/*
		 * Adjust ticks to reflect where we are in the heartbeat
		 * wrt checking the long list.  Every time we check the
		 * long list we decrement each of the ticks_left values
		 * by the long_elapsed value.  If, for example, ticks
		 * is 200 (2 seconds) and long_elapsed is currently 99
		 * (meaning that on the next tick we're going to check
		 * the long timeout list) then without this adjustment
		 * ticks_left would get decremented from 200 to 100
		 * even tho' only 1 tick elapsed.
		 */
		ticks += timer_info->long_elapsed;
		UDI_ENQUEUE_TAIL(&timer_info->long_q, &cb->cb_qlink);
	} else {
		UDI_ENQUEUE_TAIL(&timer_info->short_q, &cb->cb_qlink);
	}

	cb->cb_allocm._u.timer_request.ticks_left = ticks;

	/*
	 * Start the bookkeeping if it's not currently running.
	 */
	if (!timer_info->heartbeat_running) {
		timer_info->heartbeat_running = TRUE;
		/*
		 * Initialize last_time_run to the current time so we start
		 * off on the right foot in the heartbeat routine. 
		 */
		timer_info->last_time_run = curr_time;
		timer_info->long_elapsed = 0;
	}
	/* Make sure a heartbeat comes by the time this timer needs one. */
	_udi_timer_arm_locked(timer_info, curr_time);
	_OSDEP_MUTEX_UNLOCK(&timer_info->lock);
	return nmissed;
}

void
udi_timer_start(udi_timer_expired_call_t *callback,
		udi_cb_t *gcb,
		udi_time_t interval)
{
	_udi_cb_t *cb = _UDI_CB_TO_HEADER(gcb);

	/* Handle a 0 ns timer synchronously */
	if ((interval.seconds == 0) && (interval.nanoseconds == 0)) {
		callback(gcb);
		return;
	}
	cb->op_idx = _UDI_CT_TIMER_START;
	(void)_udi_timer_start(callback, cb, _OSDEP_TIME_T_TO_TICKS(interval),
			       _UDI_TIMER_START);
}

void
udi_timer_start_repeating(udi_timer_tick_call_t *callback,
			  udi_cb_t *gcb,
			  udi_time_t interval)
{
	_udi_cb_t *cb = _UDI_CB_TO_HEADER(gcb);
	udi_ubit32_t ticks = _OSDEP_TIME_T_TO_TICKS(interval);

	/* 0 ns repeating timers are not allowed */
	_OSDEP_ASSERT(ticks > 0);
	cb->op_idx = _UDI_CT_TIMER_START_REPEATING;
	cb->cb_allocm._u.timer_request.interval_ticks = ticks;

	(void)_udi_timer_start((udi_timer_expired_call_t *)callback,
			       cb, ticks, _UDI_TIMER_START_REPEATING);
}

/*
 * It would be nice to be able to reduce udi_timer_cancel to simply
 * 
 *   udi_timer_cancel(udi_cb_t *gcb)
 *   {
 *      _OSDEP_MUTEX_LOCK(cb->cb_allocm._u.timer_request.q_lock);
 *      UDI_QUEUE_REMOVE(&cb->cb_qlink);
 *      _OSDEP_MUTEX_UNLOCK(cb->cb_allocm._u.timer_request.q_lock);
 *      cb->cb_allocm->alloc_state = _UDI_ALLOC_IDLE;
 *      cb->cb_flags &= ~_UDI_CB_CALLBACK;
 *   }
 * 
 * where q_lock is set by timer_start to &timer_info->lock, and is
 * changed by the heartbeat routine to &region->reg_mutex before
 * putting the timer in the region queue.
 * 
 * But I don't think we can do this since (1) the two locks are
 * different types, SIMPLE_MUTEX_T vs MUTEX_T (which, for OSes that
 * need the distinction, the two mutex types are needed because the
 * region lock (simple) is obtained while holding timer_info->lock),
 * and (2) we need to hold the timer_info->lock before we can 
 * reliably grab q_lock, defeating the purpose of having q_lock.
 * So I don't think we can simplify to this level.  If we could,
 * we'd also be able to remove the need for _UDI_ALLOC_TIMER_DONE.
 */
void
udi_timer_cancel(udi_cb_t *gcb)
{
	_udi_cb_t *cb = _UDI_CB_TO_HEADER(gcb);
	_udi_alloc_marshal_t *allocm = &cb->cb_allocm;
	_udi_timer_t *timer_info = _udi_timer_info;

	_OSDEP_MUTEX_LOCK(&timer_info->lock);
	if (allocm->alloc_state == _UDI_ALLOC_TIMER) {
		/*
		 * Remove timer from short_q/long_q 
		 */
		UDI_QUEUE_REMOVE(&cb->cb_qlink);
	} else {
		/*
		 * Remove timer from region queue 
		 */
		_udi_region_t *region = _UDI_GCB_TO_CHAN(gcb)->chan_region;

		_OSDEP_ASSERT(allocm->alloc_state == _UDI_ALLOC_TIMER_DONE);
		REGION_LOCK(region);
		_UDI_REGION_Q_REMOVE(region, &cb->cb_qlink);
		REGION_UNLOCK(region);
	}
	_OSDEP_MUTEX_UNLOCK(&timer_info->lock);
	allocm->alloc_state = _UDI_ALLOC_IDLE;
	cb->cb_flags &= ~_UDI_CB_CALLBACK;
}

/*
 * Ticks from curr_time until the heartbeat must next run (>= 1), or 0 if
 * no timer is pending.  Called with timer_info->lock held.
 *   short_q: ticks_left counts from last_time_run, so the soonest expiry
 *     is ticks_left - e, with e the ticks since then.
 *   long_q: ticks_left counts from the last long check, which happens on
 *     the first heartbeat with long_elapsed (le) >= the threshold T and
 *     moves timers with ticks_left - le <= T to short_q.  So the next
 *     heartbeat that matters for the soonest long timer (remaining r =
 *     ticks_left - le, always > T on long_q) is the later of "le reaches T"
 *     (T - le) and "r drops to T" (r - T).  Both are < r: it never expires
 *     while still on long_q.
 */
STATIC udi_ubit32_t
_udi_timer_next_locked(_udi_timer_t *timer_info,
		       udi_ubit32_t curr_time)
{
	udi_sbit32_t e = (udi_sbit32_t)(curr_time - timer_info->last_time_run);
	udi_sbit32_t next = 0, le, r, need, soonest_r = 0;
	udi_boolean_t have = FALSE, have_long = FALSE;
	udi_queue_t *elem, *tmp;

	if (e < 0)
		e = 0;
	UDI_QUEUE_FOREACH(&timer_info->short_q, elem, tmp) {
		_udi_cb_t *cb = (_udi_cb_t *)elem;

		r = cb->cb_allocm._u.timer_request.ticks_left - e;
		if (!have || r < next)
			next = r, have = TRUE;
	}
	le = (udi_sbit32_t)timer_info->long_elapsed + e;
	UDI_QUEUE_FOREACH(&timer_info->long_q, elem, tmp) {
		_udi_cb_t *cb = (_udi_cb_t *)elem;

		r = cb->cb_allocm._u.timer_request.ticks_left - le;
		if (!have_long || r < soonest_r)
			soonest_r = r, have_long = TRUE;
	}
	if (have_long) {
		need = _OSDEP_LONG_TIMER_THRESHOLD - le;
		if (soonest_r - (udi_sbit32_t)_OSDEP_LONG_TIMER_THRESHOLD > need)
			need = soonest_r - _OSDEP_LONG_TIMER_THRESHOLD;
		if (!have || need < next)
			next = need, have = TRUE;
	}
	if (!have)
		return 0;
	return next < 1 ? 1 : (udi_ubit32_t)next;
}

/*
 * Arm the heartbeat for the next moment it is needed, unless one is
 * already armed for that moment or earlier.  Called with the lock held.
 */
STATIC void
_udi_timer_arm_locked(_udi_timer_t *timer_info,
		      udi_ubit32_t curr_time)
{
	udi_ubit32_t delay = _udi_timer_next_locked(timer_info, curr_time);
	udi_ubit32_t due = curr_time + delay;

	if (delay == 0)
		return;		/* nothing pending; an armed one finds so */
	if (timer_info->hb_armed &&
	    (udi_sbit32_t)(timer_info->hb_due - due) <= 0)
		return;
#if _OSDEP_TIMER_CANCEL_SAFE
	if (timer_info->hb_armed)
		_OSDEP_TIMER_CANCEL(_udi_timer_heartbeat,
				    (void *)timer_info->hb_gen,
				    timer_info->heartbeat_timer_id);
#endif
	timer_info->hb_gen++;
	timer_info->hb_armed = TRUE;
	timer_info->hb_due = due;
	timer_info->heartbeat_timer_id =
		_OSDEP_TIMER_START(_udi_timer_heartbeat,
				   (void *)timer_info->hb_gen, delay, FALSE);
}

/*
 * LOCAL FIX: a region is about to be freed.  When several timers expire at
 * once, a callback in one region can finish an unbind that destroys another
 * one which still waits on the heartbeat's my_sched_q.  Take it off, or the
 * heartbeat goes on through freed memory.
 */
void
_udi_timer_forget_region(_udi_region_t *region)
{
	if (region->reg_alt_sched_link.next == NULL)
		return;
	_OSDEP_MUTEX_LOCK(&_udi_timer_info->lock);
	if (region->reg_alt_sched_link.next != NULL) {
		UDI_QUEUE_REMOVE(&region->reg_alt_sched_link);
		region->reg_alt_sched_link.next = NULL;
	}
	_OSDEP_MUTEX_UNLOCK(&_udi_timer_info->lock);
}

STATIC void
_udi_timer_heartbeat(void *arg)
{
	_udi_timer_t *timer_info = _udi_timer_info;
	udi_sbit32_t ticks_passed;
	udi_ubit32_t curr_time;
	udi_queue_t *elem, *tmp;
	_udi_region_t *region;
	udi_queue_t my_sched_q;

	UDI_QUEUE_INIT(&my_sched_q);


	_OSDEP_MUTEX_LOCK(&timer_info->lock);
	if (!timer_info->hb_armed || (unsigned long)arg != timer_info->hb_gen) {
		/* Superseded by an earlier re-arm: nothing to do. */
		_OSDEP_MUTEX_UNLOCK(&timer_info->lock);
		return;
	}
	timer_info->hb_armed = FALSE;

	/*
	 * Use curr_time to prevent drift. 
	 */
	curr_time = (udi_ubit32_t)_OSDEP_CURR_TIME_IN_TICKS;
	ticks_passed = curr_time - timer_info->last_time_run;
	_OSDEP_ASSERT(ticks_passed >= 0);
	timer_info->last_time_run = curr_time;

	/*
	 * Process short timer list 
	 */
	UDI_QUEUE_FOREACH(&timer_info->short_q, elem, tmp) {
		_udi_cb_t *cb = (_udi_cb_t *)elem;
		_udi_alloc_marshal_t *allocm = &cb->cb_allocm;

		if ((allocm->_u.timer_request.ticks_left -= ticks_passed) <= 0) {
			/*
			 * Move to reqion queue 
			 */
			allocm->alloc_state = _UDI_ALLOC_TIMER_DONE;
			UDI_QUEUE_REMOVE(&cb->cb_qlink);

			region = _UDI_CB_TO_CHAN(cb)->chan_region;
			REGION_LOCK(region);
			_UDI_REGION_Q_APPEND(region, &cb->cb_qlink);
			REGION_UNLOCK(region);

			/*
			 * If we're moving more than one timer, be sure
			 * to not stick the same region on my_sched_q 
			 * multiple times.
			 */
			if (region->reg_alt_sched_link.next == NULL) {
				UDI_ENQUEUE_TAIL(&my_sched_q,
						 &region->reg_alt_sched_link);
			}
		}
	}

	/*
	 * Process long timer list 
	 */
	timer_info->long_elapsed += ticks_passed;
	if (timer_info->long_elapsed >= _OSDEP_LONG_TIMER_THRESHOLD) {
		UDI_QUEUE_FOREACH(&timer_info->long_q, elem, tmp) {
			_udi_cb_t *cb = (_udi_cb_t *)elem;
			_udi_alloc_marshal_t *allocm = &cb->cb_allocm;

			if ((allocm->_u.timer_request.ticks_left -=
			     timer_info->long_elapsed) <=
			    _OSDEP_LONG_TIMER_THRESHOLD) {
				/*
				 * Move to short_q 
				 */
				UDI_QUEUE_REMOVE(&cb->cb_qlink);
				UDI_ENQUEUE_TAIL(&timer_info->short_q,
						 &cb->cb_qlink);
			}
		}
		timer_info->long_elapsed = 0;
	}

	/*
	 * Stop the bookkeeping if there are no timers left to handle 
	 */
	if (UDI_QUEUE_EMPTY(&timer_info->short_q) &&
	    UDI_QUEUE_EMPTY(&timer_info->long_q)) {
		/*
		 * No timers left to handle 
		 */
		timer_info->heartbeat_running = FALSE;
		/*
		 * Set long_elapsed to zero so we don't adjust ticks 
		 * improperly on the next udi_timer_start. 
		 */
		timer_info->long_elapsed = 0;
	}

	_OSDEP_MUTEX_UNLOCK(&timer_info->lock);

	/*
	 * Run any regions on my_sched_q.
	 * 
	 * Note: On a repeating timer, just before calling the driver's
	 * callback (in _udi_do_callback) we'll move the cb back to the
	 * appropriate global timeout list (short_q/long_q).
	 */
	for (;;) {
		_OSDEP_MUTEX_LOCK(&timer_info->lock);
		if (UDI_QUEUE_EMPTY(&my_sched_q)) {
			_OSDEP_MUTEX_UNLOCK(&timer_info->lock);
			break;
		}
		elem = UDI_DEQUEUE_HEAD(&my_sched_q);
		region = UDI_BASE_STRUCT(elem, _udi_region_t,
					 reg_alt_sched_link);

		region->reg_alt_sched_link.next = NULL;
		_OSDEP_MUTEX_UNLOCK(&timer_info->lock);
		_udi_run_inactive_region(region);
	}

	/*
	 * Re-arm for whatever is left, including timers the regions just
	 * (re)started; those may have armed a heartbeat already.
	 */
	_OSDEP_MUTEX_LOCK(&timer_info->lock);
	_udi_timer_arm_locked(timer_info,
			      (udi_ubit32_t)_OSDEP_CURR_TIME_IN_TICKS);
	_OSDEP_MUTEX_UNLOCK(&timer_info->lock);
}

udi_timestamp_t
udi_time_current(void)
{
	udi_timestamp_t ct;

	_OSDEP_GET_CURRENT_TIME(ct);

	return (ct);
}

udi_time_t
udi_time_between(udi_timestamp_t start_time,
		 udi_timestamp_t end_time)
{
	udi_time_t diff;

	_OSDEP_SUBTRACT_TIME(end_time, start_time, diff);
	return diff;
}

udi_time_t
udi_time_since(udi_timestamp_t start_time)
{
	udi_timestamp_t now;
	udi_time_t result;

	_OSDEP_GET_CURRENT_TIME(now);
	_OSDEP_SUBTRACT_TIME(now, start_time, result);

	return result;
}
