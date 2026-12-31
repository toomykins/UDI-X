/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The main loop: timers, the regions that have work, the devices, and what happens when
 * the kit has to wait. There is one stack. The environment waits in the middle of calls,
 * but never inside a driver's region, so the loop can run the drivers meanwhile.
 */
#include "kit.h"

/* ---- timers. The environment needs one for all of UDI's, and we have a few more. ---- */

#define TIMERS	8
static struct { void (*fn)(void *); void *arg; uint64_t due; } timers[TIMERS];	/* in us */

unsigned long
osdep_ticks(void)
{
	uint32_t rest;

	return (unsigned long)kit_divide(kit_now(), 1000, &rest);
}

unsigned long
osdep_timer_start(void (*fn)(void *), void *arg, unsigned long ticks)
{
	uint32_t rest;
	unsigned i;

	for (i = 0; i < TIMERS; i++)
		if (timers[i].fn == NULL) {
			timers[i].fn = fn;
			timers[i].arg = arg;
			/* The end of a tick, as the environment counts them */
			timers[i].due = (kit_divide(kit_now(), 1000, &rest) + ticks) * 1000;
			return i + 1;
		}
	kit_stop("more than %u timers at once: a fault in the kit", (udi_ubit32_t)TIMERS);
}

void
osdep_timer_cancel(unsigned long id)
{
	if (id >= 1 && id <= TIMERS)
		timers[id - 1].fn = NULL;
}

static uint64_t
next_timer(void)
{
	uint64_t next = ~(uint64_t)0;
	unsigned i;

	for (i = 0; i < TIMERS; i++)
		if (timers[i].fn != NULL && timers[i].due < next)
			next = timers[i].due;
	return next;
}

static int
run_timers(void)
{
	void (*fn)(void *);
	int did = 0;
	unsigned i;

	if (next_timer() == ~(uint64_t)0)
		return 0;			/* do not ask for the time */
	for (i = 0; i < TIMERS; i++)
		if (timers[i].fn != NULL && kit_now() >= timers[i].due) {
			fn = timers[i].fn;
			timers[i].fn = NULL;	/* it may start itself again */
			fn(timers[i].arg);
			did = 1;
		}
	return did;
}

/* ---- the regions that have work ---- */

static udi_queue_t ready = { &ready, &ready };

void
osdep_region_schedule(_udi_region_t *region)
{
	if (!region->in_sched_q) {
		region->in_sched_q = TRUE;
		UDI_ENQUEUE_TAIL(&ready, &region->reg_sched_link);
	}
	REGION_UNLOCK(region);
}

static int
run_regions(void)
{
	int did = 0;

	while (!UDI_QUEUE_EMPTY(&ready)) {
		_udi_region_t *region = UDI_BASE_STRUCT(UDI_DEQUEUE_HEAD(&ready), _udi_region_t,
							reg_sched_link);

		region->in_sched_q = FALSE;
		_udi_run_inactive_region(region);
		did = 1;
	}
	return did;
}

/* ---- one round ---- */

static uint64_t wait_started, next_notice;
static const char *waiting_for;
static int nothing;			/* the last round had no work */
static int news;			/* some round had, since the last kit_idle() */

int
kit_pass(void)
{
	static int inside;
	int did;

	if (inside)
		kit_stop("a driver or a client waits inside the kit's main loop: a fault in the kit");
	inside = 1;
	did = kit_alloc_work();
	did |= run_regions();
	did |= run_timers();
	did |= kit_run_interrupts();
	did |= run_regions();
	inside = 0;
	nothing = !did;
	news |= did;
	return did;
}

/* ---- waiting ---- */

#define SECOND	1000000U		/* us */
#define NOTICE	(10 * SECOND)

/* There is nothing to do. The kernel can have the CPU until the next timer, or until `end',
 * or until it is time to look at the polled devices again. */
static void
rest(uint64_t end)
{
	uint64_t until = next_timer(), now = kit_now();

	if (until > end)
		until = end;
	if (until > now + 1000 && kit_polled())
		until = now + 1000;
	cpu_pause();
	if (until > now)
		host_idle(until);
}

void
kit_wait_begin(const char *what)
{
	waiting_for = what;
	if (kit_has_time()) {
		wait_started = kit_now();
		next_notice = wait_started + NOTICE;
	}
}

/* Work, and what must be looked at even if there always is some */
int
kit_wait_pass(void)
{
	const char *busy = kit_binding();
	int did = kit_pass();
	uint32_t rest;
	uint64_t now;

	kit_watch_clock();
	if (kit_has_time() && waiting_for != NULL && (now = kit_now()) >= next_notice) {
		kit_print(KIT_SAYS "still waiting for %s%s after %s seconds\n",
			  busy ? busy : waiting_for, busy ? ", which is starting," : "",
			  kit_number(kit_divide(now - wait_started, 1000000, &rest)));
		next_notice = now + NOTICE;
		kit_heap_give_up();
		if (kit_find_lost_interrupts())
			did = 1;
		else if (kit_dma_used() != 0)
			kit_print("  Is the bus address right that kit_dma_memory() got?\n");
	}
	return did;
}

void
kit_wait_idle(void)
{
	const char *busy = kit_binding();

	if (!nothing)
		return;
	if (next_timer() == ~(uint64_t)0 && kit_attached() == 0) {
		kit_heap_give_up();
		kit_stop("the kit waits for %s%s, but nothing can end that: no timer runs and no driver\n"
			 "  has an interrupt. This is a fault in a driver or in the kit.",
			 busy ? busy : waiting_for, busy ? ", which is starting" : "");
	}
	if (kit_has_time())
		rest(kit_now() + SECOND);
	else
		cpu_pause();
}

void
kit_wait_turn(void)
{
	if (!kit_wait_pass())
		kit_wait_idle();
}

void
osdep_event_wait(osdep_event_t *event)
{
	const char *before = waiting_for;

	kit_wait_begin("the drivers");
	while (!event->signalled)
		kit_wait_turn();
	event->signalled = 0;
	waiting_for = before;
}

/* ---- the same for the kernel ---- */

int
kit_poll(void)
{
	int did;

	kit_enter("kit_poll");
	did = kit_pass();
	kit_leave();
	return did;
}

void
kit_run(unsigned milliseconds)
{
	uint64_t end;

	kit_enter("kit_run");
	end = kit_now() + (uint64_t)milliseconds * 1000;
	while (kit_now() < end) {
		if (!kit_pass())
			rest(end);
		kit_watch_clock();
	}
	kit_leave();
}

/* If something has come in since the last call, also in another kit_* function, the kernel
 * may not have looked yet. So it gets a turn before the CPU rests. */
void
kit_idle(void)
{
	kit_enter("kit_idle");
	(void)kit_pass();
	if (!news && kit_has_time())
		rest(kit_now() + SECOND);
	news = 0;
	kit_leave();
}

/* ---- a halt for host_idle() ---- */

/* An interrupt can come between the kit's last look and the halt. Then a halt would wait for
 * the next one. So look with interrupts off, and let the CPU turn them on as it halts. */
void
kit_cpu_halt(uint64_t until, unsigned tick_us)
{
	static unsigned late, said;
	uint64_t now = kit_now(), took;
	unsigned tick;

	if (tick_us == 0)
		kit_stop("kit_cpu_halt(until, 0): the second argument is the time between two of your timer\n"
			 "  interrupts, in microseconds. Without such an interrupt nothing may end the halt.");
	/* A tick that comes a little too late is good enough. */
	tick = tick_us - tick_us / 4;
	if (tick > 1000 && kit_polled() && !said++)
		kit_print(KIT_SAYS "kit_cpu_halt() does not halt while a device is polled, as that must happen each\n"
			  "  millisecond, and a timer interrupt every %u us is too late for it.\n"
			  "  Write host_irq_on(), or let the timer interrupt come more often.\n",
			  (udi_ubit32_t)tick_us);
	if (until <= now || until - now < tick || cpu_interrupts() != 1)
		return;
	if (!cpu_halt_unless(kit_interrupt_waits))
		return;
	took = kit_now() - now;
	late = took / 4 > (uint64_t)tick_us + 500 ? late + 1 : 0;
	if (late == 8)
		kit_print(KIT_SAYS "the CPU halted for %s us, though kit_cpu_halt() was told that a timer\n"
			  "  interrupt comes every %u us. Is that number in microseconds?\n",
			  kit_number(took), (udi_ubit32_t)tick_us);
}
