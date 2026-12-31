/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The PC's HPET through udi_hpet and the shared GIO client. The test reads the
 * registers behind the driver's back. They say to the tick when a timer
 * started, however slowly the host runs the guest. run.sh describes the
 * variants, drive.py looks from outside.
 */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "timer_gio.h"
#include "hpet_gio.h"

#define MS	5000UL
#define US	1000UL			/* in ns */
#define MSEC	1000000UL
#define TICK_NS	10UL			/* QEMU's HPET runs at 100 MHz */
#define ONCE	TIMER_GIO_ONCE
#define REPEAT	TIMER_GIO_REPEAT
#define TURN	0x100000000UL		/* of the counter's low half, in ticks */

/* registers */
#define PA	0xFED00000UL
#define GENERAL	0x010
#define  ENABLE	1U
#define  LEGACY	2U
#define STATUS	0x020
#define COUNTER	0x0F0
#define CONFIG(t) (0x100 + 0x20 * (t))
#define  LEVEL	0x0002U
#define  INTR	0x0004U
#define  PERIODIC 0x0008U
#define  SETVAL	0x0040U
#define  ONLY32	0x0100U
#define  FSB	0x4000U
#define ROUTES(t) (0x104 + 0x20 * (t))
#define VALUE(t) (0x108 + 0x20 * (t))
#define MSI(t)	(0x110 + 0x20 * (t))

static volatile mk_u8 *regs;
static unsigned timers, line;
static mk_u32 firmware_word;		/* timer 5 of the "eight" boot writes here */
static mk_u16 acpi;			/* the port of the ACPI timer */

static int variant(const char *name) { return udi_strcmp(mk_variant(), name) == 0; }
static mk_u32 get(unsigned at) { return *(volatile mk_u32 *)(regs + at); }
static void put(unsigned at, mk_u32 v) { *(volatile mk_u32 *)(regs + at) = v; }
static mk_u32 now(void) { return get(COUNTER); }

/* 3579545 Hz, 24 bits: another clock that no busy host slows down */
static mk_u32 acpi_time(void) { return mk_inl(acpi); }
static mk_u64 acpi_ns(mk_u32 from, mk_u32 to)
{
	return (mk_u64)((to - from) & 0xFFFFFF) * 1000000000UL / 3579545UL;
}

/* ---- requests ------------------------------------------------------------------- */

static mk_u32
le32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

static mk_u8 *
time_bytes(mk_u64 ns)
{
	static mk_u8 b[8];
	mk_u32 w[2];
	unsigned i;

	w[0] = (mk_u32)(ns / 1000000000UL);
	w[1] = (mk_u32)(ns % 1000000000UL);
	for (i = 0; i < 8; i++)
		b[i] = (mk_u8)(w[i / 4] >> 8 * (i % 4));
	return b;
}

static mk_u64 get_time(const mk_u8 *b) { return le32(b) * 1000000000UL + le32(b + 4); }

/* offset_hi is the upper half of the client's offset. */
static unsigned
request(unsigned op, unsigned timer, mk_u32 mode, void *buf, unsigned long len)
{
	return mk_gio(0, op, (mk_u64)mode << 32 | timer, buf, len, MS);
}

static unsigned events(void) { return mk_gio_events(0, 0); }
static mk_u64 irqs(void) { return mk_irq_count((int)line); }

struct state { mk_u32 mode, count; mk_u64 time, period; };

static unsigned
read_state(unsigned timer, struct state *s)
{
	mk_u8 b[TIMER_GIO_READ_SIZE];
	unsigned st = request(TIMER_GIO_OP_READ, timer, 0, b, sizeof b);

	s->mode = le32(b);
	s->count = le32(b + 4);
	s->time = get_time(b + 8);
	s->period = get_time(b + 16);
	return st;
}

/* What the test knows about a timer: when it started and its period, in ticks */
static struct { mk_u32 start, ticks; } run[32];

/* Start a timer and find its start in the comparator, which is one or more
 * periods later. If the host held the guest up for a whole period meanwhile,
 * nobody can tell how many, so a repeating timer has to start again. */
static int
start(unsigned timer, unsigned mode, mk_u64 ns)
{
	mk_u32 before, after, ticks = (mk_u32)((ns + TICK_NS / 2) / TICK_NS), offset, c;
	mk_u32 want = LEVEL | INTR | ONLY32 | line << 9 | (mode == REPEAT ? PERIODIC : 0);
	unsigned st, tries = 0;

	do {
		before = now();
		st = request(TIMER_GIO_OP_START, timer, mode, time_bytes(ns), 8);
		offset = get(VALUE(timer)) - ticks - before;
		c = get(CONFIG(timer));
		after = now();
		if (st != UDI_OK || ++tries == 50)
			return mk_fail("hpet timer %u: start %u for %lu ns: status %x", timer,
				       tries, ns, st);
	} while (mode == REPEAT && after - before >= ticks);
	run[timer].start = before;
	run[timer].ticks = ticks;
	if (after - before >= ticks)
		return 1;			/* a short one, it may be over */
	offset %= ticks;
	run[timer].start += offset;
	if (offset > after - before)
		return mk_fail("hpet timer %u: comparator %u ticks after a start within %u, period %u",
			       timer, offset, after - before, ticks);
	if ((c & 0x7F4E) != want)
		return mk_fail("hpet timer %u: configuration %x, not %x", timer, c, want);
	return 1;
}

/* A repeating timer: does READ agree with the counter, between two looks at it? */
static int
agrees(unsigned timer, struct state *s)
{
	mk_u32 before = now(), after, at;
	unsigned st = read_state(timer, s);

	after = now();
	at = run[timer].start + s->count * run[timer].ticks + (mk_u32)(s->time / TICK_NS);
	if (st != UDI_OK || s->mode != REPEAT || s->period != run[timer].ticks * TICK_NS ||
	    s->time >= s->period || at - before > after - before)
		return mk_fail("hpet timer %u: status %x mode %u count %u time %lu period %lu, "
			       "%u ticks off", timer, st, s->mode, s->count, s->time, s->period,
			       at - before);
	return 1;
}

static int
stop(unsigned timer)
{
	unsigned st = request(TIMER_GIO_OP_STOP, timer, 0, 0, 0);

	if (st != UDI_OK || (get(CONFIG(timer)) & (INTR | LEVEL | PERIODIC)))
		return mk_fail("hpet timer %u: stop: status %x, configuration %x", timer, st,
			       get(CONFIG(timer)));
	return 1;
}

static unsigned events_wanted;
static int enough_events(void) { return events() >= events_wanted; }

static int
wait_events(const char *what, unsigned n, unsigned since)
{
	events_wanted = since + n;
	return mk_wait(enough_events, MS) ||
	       mk_fail("hpet %s: %u of %u events", what, events() - since, n);
}

/* ---- the checks, in order ------------------------------------------------------- */

static int
limits(void)
{
	mk_u8 b[TIMER_GIO_LIMITS_SIZE];
	unsigned t, st;
	struct state s;

	for (t = 0; t < timers; t++) {
		st = request(TIMER_GIO_OP_LIMITS, t, 0, b, sizeof b);
		if (st != UDI_OK || get_time(b) != 10 * US ||
		    get_time(b + 8) != 0x7FFFFFFFUL * TICK_NS)
			return mk_fail("hpet timer %u: status %x, limits %lu and %lu", t, st,
				       get_time(b), get_time(b + 8));
		if (read_state(t, &s) != UDI_OK || s.mode || s.count || s.time || s.period ||
		    (get(CONFIG(t)) & (INTR | FSB)))
			return mk_fail("hpet timer %u is not idle at first: mode %u, configuration %x",
				       t, s.mode, get(CONFIG(t)));
	}
	return mk_pass("hpet has %u timers for 10 us to 21 s, all idle", timers);
}

/* The counter through the driver, between two looks at the ACPI timer */
static int
sample(mk_u32 *before, mk_u64 *count, mk_u32 *after)
{
	mk_u8 b[HPET_GIO_COUNTER_SIZE];
	unsigned st;

	*before = acpi_time();
	st = request(HPET_GIO_OP_COUNTER, 0, 0, b, sizeof b);
	*after = acpi_time();
	*count = le32(b) | (mk_u64)le32(b + 4) << 32;
	return (st == UDI_OK && le32(b + 8) == TICK_NS * 1000000 && le32(b + 12) == 64) ||
	       mk_fail("hpet counter: status %x, %u fs, %u bits", st, le32(b + 8), le32(b + 12));
}

static int
counter(void)
{
	mk_u32 a[2], b[2];
	mk_u64 c[2], ns, least, most;

	if (!sample(&a[0], &c[0], &b[0]))
		return 0;
	mk_udi_run(200);
	if (!sample(&a[1], &c[1], &b[1]))
		return 0;
	ns = (c[1] - c[0]) * TICK_NS;
	least = acpi_ns(b[0], a[1]);
	most = acpi_ns(a[0], b[1]);
	/* A tick of the ACPI timer is 279 ns. */
	if (ns + 600 < least || ns > most + 600)
		return mk_fail("hpet counter: %lu ns, the ACPI timer says %lu to %lu", ns,
			       least, most);
	return mk_pass("hpet counter agrees with the ACPI timer over %lu us", ns / 1000);
}

static int
once(void)
{
	/* the shortest, one that is rounded, a long one */
	static const mk_u64 ns[] = { 10 * US, 1234567, 30 * MSEC };
	unsigned k, t, before, code;
	mk_u64 taken = irqs();
	mk_u32 end;
	struct state s;

	for (k = 0; k < 3 * timers; k++) {
		t = k % timers;
		before = events();
		if (!start(t, ONCE, ns[k / timers]) || !wait_events("one-shot", 1, before))
			return 0;
		end = now();
		mk_udi_run(3);
		(void)mk_gio_events(0, &code);
		if (read_state(t, &s) != UDI_OK || s.mode != 0 || s.count != 1 || s.time != 0 ||
		    s.period != run[t].ticks * TICK_NS || events() != before + 1 || code != t ||
		    end - run[t].start < run[t].ticks)
			return mk_fail("hpet timer %u once: mode %u count %u period %lu, "
				       "%u events, the last from %u, after %u ticks", t, s.mode,
				       s.count, s.period, events() - before, code,
				       end - run[t].start);
		if (get(CONFIG(t)) & INTR)
			return mk_fail("hpet timer %u is still armed", t);
	}
	taken = irqs() - taken;
	/* The driver may notice a short one by itself, just after the start. */
	if (taken < timers)
		return mk_fail("hpet: %lu interrupts for %u expiries", taken, k);
	return mk_pass("hpet %u one-shots of 10 us to 30 ms on %u timers, %lu interrupts", k,
		       timers, taken);
}

static int
repeat(void)
{
	unsigned before, k, got;
	mk_u64 taken;
	struct state s;

	if (!start(1, REPEAT, 5 * MSEC))
		return 0;
	before = events();
	taken = irqs();
	for (k = 1; k <= 40; k++)
		if (!wait_events("periodic", k, before) || !agrees(1, &s) || s.count < k)
			return 0;
	/* The comparator is the hardware's: only it has moved it. */
	if (get(VALUE(1)) - run[1].start <= 40 * run[1].ticks)
		return mk_fail("hpet comparator stays at %x", get(VALUE(1)));
	if (!mk_host("periodic 1 500000", 0, 0) || !agrees(1, &s) || !stop(1))
		return 0;
	taken = irqs() - taken;
	got = events() - before;
	if (got > s.count + 1 || got * 2 < s.count || taken * 2 < s.count)
		return mk_fail("hpet periodic: %u events, %lu interrupts, %u expiries", got,
			       taken, s.count);
	return mk_pass("hpet periodic timer: %u expiries, %u events, %lu interrupts",
		       s.count, got, taken);
}

/* The shortest period, for which the guest may be too slow: starts can be late
 * and interrupts run together. The count is right all the same. */
static int
fastest(void)
{
	unsigned before = events(), k, st;
	mk_u32 a[2], b[2], ticks;
	struct state s;

	a[0] = now();
	st = request(TIMER_GIO_OP_START, 0, REPEAT, time_bytes(10 * US), 8);
	b[0] = now();
	if (st != UDI_OK)
		return mk_fail("hpet period of 10 us: status %x", st);
	for (k = 1; k <= 10; k++) {
		if (!wait_events("period of 10 us", 5 * k, before))
			return 0;
		a[1] = now();
		st = read_state(0, &s);
		b[1] = now();
		ticks = s.count * 1000 + (mk_u32)(s.time / TICK_NS);
		if (st != UDI_OK || s.mode != REPEAT || s.time >= 10 * US ||
		    ticks < a[1] - b[0] || ticks > b[1] - a[0])
			return mk_fail("hpet period of 10 us: status %x, %u ticks, not %u to %u",
				       st, ticks, a[1] - b[0], b[1] - a[0]);
	}
	return stop(0) && mk_pass("hpet period of 10 us: %u expiries in %u events", s.count,
				  events() - before);
}

/* All timers with the shortest period: nearly always one of them has its line up.
 * The driver has to keep hearing them, and to go on answering. */
static int
flood(void)
{
	unsigned t, k, st, before = events();
	mk_u32 total = 0, a[32], b[32], from, to, ticks;
	struct state s;

	for (t = 0; t < timers; t++) {
		a[t] = now();
		st = request(TIMER_GIO_OP_START, t, REPEAT, time_bytes(10 * US), 8);
		b[t] = now();
		if (st != UDI_OK)
			return mk_fail("hpet flood: timer %u: status %x", t, st);
	}
	for (k = 1; k <= 200; k++) {
		if (!wait_events("flood", 5, events()))
			return 0;
		mk_udi_run(2);
	}
	for (t = 0; t < timers; t++) {
		/* After thousands of looks the smallest error would have grown
		 * beyond the time that a request takes. */
		from = now();
		st = read_state(t, &s);
		to = now();
		ticks = s.count * 1000 + (mk_u32)(s.time / TICK_NS);
		if (st != UDI_OK || s.mode != REPEAT || ticks < from - b[t] || ticks > to - a[t])
			return mk_fail("hpet flood: timer %u: status %x, %u ticks, not %u to %u",
				       t, st, ticks, from - b[t], to - a[t]);
		total += s.count;
	}
	for (t = 0; t < timers; t++)
		if (!stop(t))
			return 0;
	return mk_pass("hpet %u timers of 10 us at once: %u expiries, %u events", timers, total,
		       events() - before);
}

/* All at once, with periods that have no common factor. The last runs once. */
static int
together(void)
{
	static const mk_u8 ms[] = { 2, 3, 5, 7, 11, 13, 17, 19 };
	unsigned before, t, total = 0, last = timers - 1;
	mk_u32 began = now();
	struct state s;

	for (t = 0; t < timers; t++)
		if (!start(t, t == last ? ONCE : REPEAT, ms[t % 8] * MSEC + t * TICK_NS))
			return 0;
	before = events();
	while (now() - began < 200 * MSEC / TICK_NS)
		mk_udi_run(1);
	for (t = 0; t < last; t++) {
		if (!agrees(t, &s))
			return 0;
		if (s.count < 180 / ms[t % 8])
			return mk_fail("hpet timer %u expired %u times", t, s.count);
	}
	if (read_state(last, &s) != UDI_OK || s.mode != 0 || s.count != 1)
		return mk_fail("hpet timer %u: mode %u, count %u", last, s.mode, s.count);
	for (t = 0; t < timers; t++) {
		if (!stop(t) || read_state(t, &s) != UDI_OK)
			return 0;
		total += t != last ? s.count : 0;	/* now it is final */
	}
	mk_udi_run(3);
	if (events() - before > total + 1 + timers || (events() - before) * 4 < total)
		return mk_fail("hpet together: %u events for %u expiries", events() - before, total);
	return mk_pass("hpet %u timers at once: %u expiries, %u events", timers, total + 1,
		       events() - before);
}

/* A new START begins again from zero, and STOP is final. */
static int
stops(void)
{
	unsigned before = events(), seen;
	mk_u64 taken;
	struct state s, after;

	if (!start(2, REPEAT, MSEC) || !wait_events("restart", 5, before) ||
	    !start(2, REPEAT, 2 * MSEC + 10) || !agrees(2, &s) ||
	    !wait_events("restart", 5, events()) || !agrees(2, &s) || !stop(2) ||
	    read_state(2, &s) != UDI_OK)
		return 0;
	mk_udi_run(3);				/* what was on its way */
	seen = events();
	taken = irqs();
	mk_udi_run(50);
	if (read_state(2, &after) != UDI_OK || after.mode != 0 || after.time != 0 ||
	    after.count != s.count || events() != seen || irqs() != taken || get(STATUS))
		return mk_fail("hpet stopped: mode %u, count %u -> %u, %u events, %lu interrupts",
			       after.mode, s.count, after.count, events() - seen, irqs() - taken);
	return mk_pass("hpet timer starts again from zero, and stops");
}

/* Stop a timer that has its line up, while the 8259 does not listen. If the line
 * stayed up, the edge of the next interrupt would be missing. */
static int
pending(void)
{
	mk_u16 port = line < 8 ? 0x21 : 0xA1;
	mk_u8 mask = mk_inb(port);
	unsigned seen, ms;
	mk_u64 taken;
	int ok;

	mk_outb(port, mask | (mk_u8)(1U << (line & 7)));
	ok = start(0, REPEAT, 20 * MSEC);
	for (ms = 0; ok && ms < MS && !(get(STATUS) & 1); ms++)
		mk_udelay(1000);
	ok = ok && ((get(STATUS) & 1) || mk_fail("hpet: no status without the 8259")) && stop(0);
	mk_outb(port, mask);
	if (!ok)
		return 0;
	if (get(STATUS))
		return mk_fail("hpet stopped with its line up: status %x", get(STATUS));
	mk_udi_run(5);				/* the 8259 has kept the first edge */
	seen = events();
	taken = irqs();
	return start(1, ONCE, 20 * MSEC) && wait_events("after a stop with the line up", 1, seen) &&
	       (irqs() != taken || mk_fail("hpet: no interrupt after a stop with the line up")) &&
	       mk_pass("hpet timer stopped with its line up, and the next one interrupts");
}

/* Take the interrupt away. The events have to stop, but not the count. */
static int
masked(void)
{
	unsigned before = events(), seen;
	mk_u64 taken;
	struct state s;

	if (!start(0, REPEAT, 2 * MSEC) || !wait_events("before the mask", 3, before))
		return 0;
	put(CONFIG(0), get(CONFIG(0)) & ~INTR);
	mk_udi_run(5);
	seen = events();
	taken = irqs();
	mk_udi_run(60);
	if (events() != seen || irqs() != taken)
		return mk_fail("hpet masked: %u events, %lu interrupts", events() - seen,
			       irqs() - taken);
	if (!agrees(0, &s))
		return 0;
	put(CONFIG(0), get(CONFIG(0)) | INTR);
	return wait_events("after the mask", 4, seen) && agrees(0, &s) && stop(0) &&
	       mk_pass("hpet without its interrupt sends no events, and still counts right");
}

static void
set_counter(mk_u32 hi, mk_u32 lo)
{
	mk_u32 general = get(GENERAL);

	put(GENERAL, general & ~ENABLE);
	put(COUNTER, lo);
	put(COUNTER + 4, hi);
	put(GENERAL, general | ENABLE);
}

/* The low half of the counter starts again from 0. A one-shot timer gets an
 * interrupt for that, long before its time. */
static int
wrap(void)
{
	mk_u32 before = 0, a, b;
	mk_u64 taken = 0, c;
	unsigned tries, seen;
	struct state s;

	for (tries = 0; tries < 5 && taken < 2; tries++) {
		set_counter(1, TURN - 20 * MSEC / TICK_NS);
		seen = events();
		taken = irqs();
		before = now();
		if (!start(0, ONCE, 60 * MSEC) || !wait_events("wrap", 1, seen))
			return 0;
		taken = irqs() - taken;
		if (now() - before < run[0].ticks || read_state(0, &s) != UDI_OK ||
		    s.count != 1 || events() != seen + 1)
			return mk_fail("hpet wrap: %u events, count %u after %u ticks",
				       events() - seen, s.count, now() - before);
	}
	if (taken < 2)
		return mk_fail("hpet wrap: never a second interrupt");
	if (!sample(&a, &c, &b) || c >> 32 != 2)
		return mk_fail("hpet wrap: the driver's counter is %lx", c);

	set_counter(7, TURN - 20 * MSEC / TICK_NS);
	seen = events();
	if (!start(0, REPEAT, 3 * MSEC) || !agrees(0, &s) || !wait_events("wrap", 15, seen) ||
	    !agrees(0, &s) || !stop(0))
		return 0;
	if (get(COUNTER + 4) != 8)
		return mk_fail("hpet wrap: high half %u", get(COUNTER + 4));
	return mk_pass("hpet timers go on when the counter wraps, %lu interrupts for a one-shot",
		       taken);
}

static mk_u8 cmos(mk_u8 at) { mk_outb(0x70, at); return mk_inb(0x71); }
static void set_cmos(mk_u8 at, mk_u8 v) { mk_outb(0x70, at); mk_outb(0x71, v); }
static mk_u64 rtc_wanted;
static int rtc_came(void) { return irqs() >= rtc_wanted; }

/* The clock chip uses the same line. Its interrupts are not the driver's. */
static int
foreign(void)
{
	unsigned seen, k;
	mk_u64 taken = irqs();
	mk_u8 b;

	if (line != 8)
		return 1;
	seen = events();
	b = cmos(0x0B);
	(void)cmos(0x0C);
	set_cmos(0x0B, b | 0x40);
	for (k = 1; k <= 20; k++) {
		rtc_wanted = taken + k;
		if (!mk_wait(rtc_came, MS))
			break;
		(void)cmos(0x0C);		/* lets it ask again */
	}
	set_cmos(0x0B, b);
	(void)cmos(0x0C);
	mk_udi_run(5);
	if (k <= 20 || events() != seen)
		return mk_fail("hpet: %u interrupts of the clock, %u events", k - 1,
			       events() - seen);
	mk_printf("hpet: the clock had %lu interrupts\n", irqs() - taken);
	return start(1, ONCE, MSEC) && wait_events("after the clock's interrupts", 1, seen) &&
	       mk_pass("hpet leaves the interrupts of the clock chip alone");
}

static int
refusals(void)
{
	static const struct { mk_u32 op, timer, mode; mk_u32 s, ns; unsigned long len;
			      unsigned want; } bad[] = {
		{ TIMER_GIO_OP_START, 99, ONCE, 0, 1000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 0, 0, 1000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 3, 0, 1000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, ONCE, 0, 9994, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, ONCE, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, ONCE, 0, 1000000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, ONCE, 21, 474836475, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, ONCE, 0xFFFFFFFF, 999999999, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, ONCE, 0, 1000000, 7, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, ONCE, 0, 1000000, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, 0xFFFFFFFF, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, 0, 0, 0, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 1, 0, 0, TIMER_GIO_READ_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 0, 0, 0, 23, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_LIMITS, 99, 0, 0, 0, TIMER_GIO_LIMITS_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ HPET_GIO_OP_COUNTER, 1, 0, 0, 0, HPET_GIO_COUNTER_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 0, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED }
	};
	mk_u8 b[TIMER_GIO_READ_SIZE];
	unsigned k, st;
	struct state s;

	/* The longest period is not refused. This timer has to survive the rest. */
	if (!start(0, ONCE, 0x7FFFFFFFUL * TICK_NS))
		return 0;
	if (!start(0, REPEAT, 4 * MSEC))
		return 0;
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		memset(b, 0, sizeof b);
		memcpy(b, time_bytes(bad[k].s * 1000000000UL), 4);
		b[4] = (mk_u8)bad[k].ns;
		b[5] = (mk_u8)(bad[k].ns >> 8);
		b[6] = (mk_u8)(bad[k].ns >> 16);
		b[7] = (mk_u8)(bad[k].ns >> 24);
		st = request(bad[k].op, bad[k].timer, bad[k].mode, b, bad[k].len);
		if (st != bad[k].want)
			return mk_fail("hpet refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	return agrees(0, &s) && stop(0) &&
	       mk_pass("hpet refuses %u bad requests, and a running timer goes on", k);
}

/* Unload the driver, then load it and offer it the device again. */
static unsigned
reload(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	_udi_MA_destroy_driver_by_name("udi_hpet");
	while (udi_strcmp(m->name, "udi_hpet") != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

static int
rebind(void)
{
	unsigned long heap[2];
	unsigned k, st, seen;

	for (k = 0; k < 2; k++) {
		st = reload();
		if (st != UDI_OK || !mk_bound("udi_hpet") || mk_gio_units() != 1)
			return mk_fail("hpet bound again: status %x, %d units", st, mk_gio_units());
		heap[k] = mk_udi_heap_used();
	}
	if (heap[0] != heap[1])
		return mk_fail("hpet bound again: heap %lu -> %lu", heap[0], heap[1]);
	seen = events();
	return start(0, ONCE, MSEC) && wait_events("bound again", 1, seen) &&
	       mk_pass("hpet bound again, twice, with the same heap in use");
}

/* Unbind with every timer running and requests on their way. The registers answer
 * at once in this kernel, so the requests that are terminated are those that reach
 * the driver after the unbind. Its own queue is empty by then. */
static int
unbind(void)
{
	static mk_u8 b[MK_GIO_SLOTS][TIMER_GIO_READ_SIZE];
	unsigned t, k, st, ended = 0, left = 0, general;
	mk_u64 taken;

	for (t = 0; t < timers; t++)
		if (!start(t, REPEAT, MSEC + t * 100 * US))
			return 0;
	for (k = 0; k < 4; k++)
		if (mk_gio_start(0, (int)k, TIMER_GIO_OP_READ, k % timers, b[k], sizeof b[k]) != 0)
			return mk_fail("hpet unbind: request %u not sent", k);
	(void)mk_udi_poll();
	for (; k < MK_GIO_SLOTS; k++)
		if (mk_gio_start(0, (int)k, TIMER_GIO_OP_READ, k % timers, b[k], sizeof b[k]) != 0)
			return mk_fail("hpet unbind: request %u not sent", k);
	if (!mk_unbind("udi_hpet", MS))
		return mk_fail("hpet unbind did not finish");
	for (k = 0; k < MK_GIO_SLOTS; k++) {
		if (!mk_gio_done(0, (int)k, &st, 0) || (st != UDI_OK && st != UDI_STAT_TERMINATED))
			return mk_fail("hpet unbind: request %u: status %x", k, st);
		ended += st == UDI_STAT_TERMINATED;
	}
	taken = irqs();
	mk_udi_run(20);
	for (t = 0; t < timers; t++)
		left += (get(CONFIG(t)) & INTR) != 0;
	general = get(GENERAL);
	if (left || get(STATUS) || irqs() != taken || ended == 0 || mk_bound("udi_hpet") ||
	    mk_bound("giomap") || general != (variant("eight") ? ENABLE : 0))
		return mk_fail("hpet unbind: %u timers armed, status %x, general %x, %lu interrupts, "
			       "%u requests ended", left, get(STATUS), general, irqs() - taken, ended);
	if (!mk_host("unbound", 0, 0))
		return 0;
	return mk_pass("hpet unbound with %u timers running, %u requests terminated", timers, ended);
}

/* ---- boots with less to test ---------------------------------------------------- */

/* The board connects the timers only to line 2, which the PC's 8259 uses for
 * itself. */
static void
noline(void)
{
	mk_u8 b[TIMER_GIO_LIMITS_SIZE];
	struct state s;
	unsigned t, st;

	if (!counter())
		return;
	for (t = 0; t < timers; t++) {
		st = request(TIMER_GIO_OP_LIMITS, t, 0, b, sizeof b);
		if (st == UDI_STAT_NOT_SUPPORTED)
			st = request(TIMER_GIO_OP_START, t, ONCE, time_bytes(MSEC), 8);
		if (st != UDI_STAT_NOT_SUPPORTED || request(TIMER_GIO_OP_STOP, t, 0, 0, 0) != UDI_OK ||
		    read_state(t, &s) != UDI_OK || s.mode != 0 || (get(CONFIG(t)) & INTR)) {
			mk_fail("hpet timer %u without a line: status %x, mode %u", t, st, s.mode);
			return;
		}
	}
	mk_pass("hpet timers without a line refuse to start");
	if (!mk_unbind("udi_hpet", MS) || get(GENERAL) != 0)
		mk_fail("hpet without a line: unbind, general %x", get(GENERAL));
	else
		mk_pass("hpet unbound, the counter is off again");
}

/* The driver must not bind, nor keep memory, nor touch anything. */
static int
refused(const char *what)
{
	unsigned long heap[3];
	unsigned k, st;

	if (mk_bound("udi_hpet") || mk_gio_units())
		return mk_fail("hpet bound, although %s", what);
	for (k = 0; k < 3; k++) {
		st = reload();
		if (st != UDI_STAT_CANNOT_BIND || mk_bound("udi_hpet") || mk_gio_units())
			return mk_fail("hpet: status %x, although %s", st, what);
		heap[k] = mk_udi_heap_used();
	}
	if (heap[1] != heap[2])
		return mk_fail("hpet refusal: heap %lu -> %lu", heap[1], heap[2]);
	return mk_pass("hpet driver does not bind, as %s", what);
}

/* setup() has made timer 0 the kernel's clock. */
static void
legacy(void)
{
	mk_u32 config = get(CONFIG(0));
	mk_u64 ticks;

	if (!refused("it is the system's clock"))
		return;
	ticks = mk_ticks;
	mk_udi_run(100);
	if (mk_ticks - ticks < 100 || get(GENERAL) != (ENABLE | LEGACY) ||
	    get(CONFIG(0)) != config || !(config & INTR))
		mk_fail("hpet clock: general %x, timer 0 %x", get(GENERAL), get(CONFIG(0)));
	else
		mk_pass("hpet goes on as the kernel's clock");
}

/* ---- the boot ------------------------------------------------------------------------ */

static void
periodic(unsigned timer, mk_u32 config, mk_u32 ticks)
{
	put(CONFIG(timer), config | PERIODIC | SETVAL | ONLY32);
	put(VALUE(timer), now() + ticks);
	put(VALUE(timer), ticks);
}

static void
setup(void)
{
	static mk_isa_dev_t isa = {
		.vendor = MK_ISA_VENDOR, .device = 0x0103,
		.reg = { { PA, 0x400, 1 } }
	};
	const mk_pci_dev_t *pm = mk_pci_by_id(0x8086, 0x7113, 0);	/* PIIX4 */
	const mk_pci_dev_t *lpc = mk_pci_by_id(0x8086, 0x2918, 0);	/* ICH9 */
	volatile mk_u32 *word = &firmware_word;
	unsigned ms;

	line = variant("pc") ? 5 : 8;
	timers = variant("eight") ? 8 : 3;
	isa.irq[0] = (mk_u8)line;
	mk_isa_add(&isa);
	regs = mk_mmio_map(PA, 0x400);
	acpi = (mk_u16)((pm ? mk_pci_read(pm->bdf, 0x40, 4) :
			 mk_pci_read(lpc->bdf, 0x40, 4)) & 0xFF80) + 8;

	if (variant("eight")) {
		/* Firmware left timers on: 5 writes a message to memory, 6 has
		 * the line up. */
		put(MSI(5), 0x5AFE5AFE);
		put(MSI(5) + 4, (mk_u32)(mk_uptr)&firmware_word);
		put(GENERAL, ENABLE);
		periodic(5, INTR | LEVEL | FSB, MSEC / TICK_NS);
		periodic(6, INTR | LEVEL | line << 9, MSEC / TICK_NS);
		for (ms = 0; ms < 5000 && (*word == 0 || get(STATUS) == 0); ms++)
			mk_udelay(1000);
		mk_printf("hpet: firmware's timers: message %x, status %x\n", *word,
			  get(STATUS));
	} else if (variant("legacy")) {
		put(GENERAL, ENABLE);
		periodic(0, INTR, MSEC / TICK_NS);
		put(GENERAL, ENABLE | LEGACY);
	}
}

/* What setup() left running in the "eight" boot has to be off now. */
static int
silenced(void)
{
	volatile mk_u32 *word = &firmware_word;

	if (!variant("eight"))
		return 1;
	if (*word != 0x5AFE5AFE)
		return mk_fail("hpet: timer 5 has not written its message");
	*word = 0;
	mk_udi_run(20);
	if (*word != 0 || get(STATUS) != 0)
		return mk_fail("hpet: firmware's timers go on: message %x, status %x", *word,
			       get(STATUS));
	return mk_pass("hpet timers that firmware left on are off");
}

static void
test(void)
{
	mk_udi_report();
	if (variant("absent")) {
		(void)refused("there is none");
		return;
	}
	if (variant("legacy")) {
		legacy();
		return;
	}
	if (mk_gio_units() != 1 || mk_gio_size(0) != timers) {
		mk_fail("hpet: %d unit(s) of %lu timers", mk_gio_units(), mk_gio_size(0));
		return;
	}
	if (variant("noline"))
		noline();
	else
		(void)(silenced() && limits() && counter() && once() && repeat() && fastest() && flood() && together() &&
		       stops() && pending() && masked() && wrap() && foreign() && refusals() && rebind() &&
		       unbind());
	mk_printf("hpet: %lu interrupts on line %u\n", irqs(), line);
}

MK_GROUP = { .name = "hpet", .test = test, .setup = setup };
