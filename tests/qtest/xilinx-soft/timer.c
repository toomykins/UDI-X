/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_xps_timer on the two timers of each board's core. Times are compared with
 * QEMU's virtual clock, and settings with the registers. */
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "xilinx.h"
#include "mk_gio.h"
#include "../../../drivers/common/timer/timer_gio.h"

#define TCSR(t)	(0x10u * (t))
#define TLR(t)	(TCSR(t) + 4)
#define TCR(t)	(TCSR(t) + 8)
#define UDT	0x002
#define ARHT	0x010
#define LOAD	0x020
#define ENIT	0x040
#define ENT	0x080
#define TINT	0x100

#define MS	1000000ull	/* ns */
#define SECOND	1000000000ull

struct state {
	uint32_t mode, count;
	uint64_t elapsed, period;
};

static unsigned clock_hz(void)
{
	return DEVICE->attrs[0].value;
}

static bool counting(unsigned timer)
{
	return REG(TCSR(timer)) & ENT;
}

static unsigned request(unsigned op, uint32_t timer, uint32_t high, void *buf, unsigned long len)
{
	return mk_gio(0, op, (unsigned long)high << 32 | timer, buf, len, 1000);
}

static unsigned start(unsigned timer, unsigned mode, uint64_t ns)
{
	uint32_t time[2] = { (uint32_t)(ns / SECOND), (uint32_t)(ns % SECOND) };

	return request(TIMER_GIO_OP_START, timer, mode, time, sizeof time);
}

static unsigned stop(unsigned timer)
{
	return request(TIMER_GIO_OP_STOP, timer, 0, NULL, 0);
}

static struct state state_of(const uint32_t w[6])
{
	return (struct state){ w[0], w[1], w[2] * SECOND + w[3], w[4] * SECOND + w[5] };
}

static struct state look(unsigned timer)
{
	uint32_t w[6];

	if (request(TIMER_GIO_OP_READ, timer, 0, w, sizeof w) != UDI_OK)
		qt_fatal("READ failed");
	return state_of(w);
}

/* The client counts the events of both timers together. */
static unsigned events(void)
{
	return mk_gio_events(0, NULL);
}

static bool last_event(unsigned timer)
{
	unsigned code = ~0u;

	mk_gio_events(0, &code);
	return code == timer;
}

static uint64_t distance(uint64_t a, uint64_t b)
{
	return a > b ? a - b : b - a;
}

/* A period of n clocks has n - 2 in the load register. */
static bool set_for(unsigned timer, uint64_t ns)
{
	return REG(TCSR(timer)) == (UDT | ARHT | ENIT | ENT) &&
	       distance(REG(TLR(timer)) + 2ull, (uint64_t)((double)ns * clock_hz() / 1e9 + 0.5)) < 1;
}

static void limits(unsigned timer)
{
	uint32_t w[4];
	uint64_t least, most;

	qt_check(mk_gio_size(0) == 2 && request(TIMER_GIO_OP_LIMITS, timer, 0, w, sizeof w) == UDI_OK,
		 "timer %u of 2: LIMITS", timer);
	least = w[0] * SECOND + w[1];
	most = w[2] * SECOND + w[3];
	qt_check(least >= 10000 && least < 10020 && distance(most, (uint64_t)(4294967295.0 / clock_hz() * 1e9)) < 2,
		 "periods from %llu ns to %llu ns", (unsigned long long)least, (unsigned long long)most);
	qt_check(start(timer, TIMER_GIO_ONCE, most) == UDI_OK && REG(TLR(timer)) == 0xfffffffd &&
		 start(timer, TIMER_GIO_ONCE, most + 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 start(timer, TIMER_GIO_ONCE, least) == UDI_OK &&
		 start(timer, TIMER_GIO_ONCE, least - 100) == UDI_STAT_NOT_UNDERSTOOD, "and no others");
	qt_run(1000);
	stop(timer);
}

/* Average over some expiries. */
struct period { uint64_t ns; unsigned count; };
static const struct period short_ones[] = { { 100000, 50 }, { MS, 50 }, { 7 * MS + 654321, 5 }, {0} };
static const struct period long_ones[] = { { 200 * MS, 5 }, { 4 * SECOND, 2 }, { 40 * SECOND, 1 }, {0} };

static void periods(unsigned timer, const struct period *table)
{
	double tick = 1e9 / clock_hz();
	unsigned i;

	for (i = 0; table[i].ns; i++) {
		uint64_t ns = table[i].ns, began, took;
		unsigned count = table[i].count, before = events();
		struct state s;
		bool set;

		if (start(timer, TIMER_GIO_REPEAT, qt_fault("other-period") ? ns * 11 / 10 : ns) != UDI_OK)
			qt_fatal("START failed");
		began = qt_now();
		set = set_for(timer, ns);
		s = look(timer);
		qt_check(set && s.mode == TIMER_GIO_REPEAT && !s.count && distance(s.period, ns) <= tick / 2 + 1,
			 "%llu ns: registers 0x%03x 0x%08x, really %llu ns", (unsigned long long)ns, REG(TCSR(timer)),
			 REG(TLR(timer)), (unsigned long long)s.period);
		if (!QT_WAIT(events() - before >= count, ns * count / MS + 500))
			qt_fatal("only %u expiries of %u", events() - before, count);
		took = qt_now() - began;
		/* The model's period is two clocks shorter than the real one. A write
		 * to the control register starts it again, so it loses the time until
		 * the interrupt handler clears the flag. */
		qt_check(events() - before == count && last_event(timer) && took + count * (tick * 3) >= ns * count &&
			 took <= count * (ns + ns / 100 + 30000), "%u of them took %llu ns", count,
			 (unsigned long long)took);
	}
	stop(timer);
}

static void clocks(unsigned timer)
{
	struct state s;
	uint64_t began, told = 0, before, worst = 0, off;
	unsigned i, back = 0;

	start(timer, TIMER_GIO_REPEAT, MS);
	began = qt_now();
	for (i = 0; i < 1000; i++) {
		before = told;
		s = look(timer);
		told = s.count * s.period + s.elapsed;
		back += told < before || s.elapsed >= s.period;
		off = distance(told, qt_now() - began);
		worst = off > worst ? off : worst;
		qt_run(37 + i % 50);
	}
	qt_inject(DEVICE->name, 0, TCR(timer), REG(TLR(timer)) + 1, 1);
	s = look(timer);
	qt_check(!qt_injections_left() && !s.elapsed, "a counter beyond its start is not a time");
	qt_check(!back && s.count > 50, "the time never went back in %u periods", s.count);
	qt_check(worst < 30000 + s.count * 30000, "and was at most %llu ns off", (unsigned long long)worst);

	/* Held up, two expiries become one. READ still sees the last one. */
	QT_WAIT(look(timer).elapsed < 100000, 10);
	i = look(timer).count;
	qt_hold_interrupts(true);
	back = events();
	qt_run(2500);
	s = look(timer);
	qt_check(s.count == i + 1 && events() == back, "an expiry counts before its interrupt");
	/* As if it came while the driver reads: the counter is at its end, then
	 * the flag is set. The time belongs to the new period. */
	qt_inject(DEVICE->name, 0, TCR(timer), 0, 1);
	s = look(timer);
	qt_check(!qt_injections_left() && s.count == i + 1 && s.elapsed < 700000,
		 "one during READ gives %llu ns of the next period", (unsigned long long)s.elapsed);
	qt_hold_interrupts(false);
	qt_run(200);
	s = look(timer);
	qt_check(s.count == i + 1 && events() == back + 1, "and not twice");
	stop(timer);
}

static void once(unsigned timer)
{
	unsigned before = events();
	uint64_t began = qt_now(), took;
	struct state s;

	qt_check(start(timer, TIMER_GIO_ONCE, 5 * MS) == UDI_OK && look(timer).mode == TIMER_GIO_ONCE, "once");
	qt_check(QT_WAIT(events() != before, 100), "it expires");
	took = qt_now() - began;
	qt_check(took >= 5 * MS - 1000 && took < 5 * MS + 30000, "after %llu ns", (unsigned long long)took);
	if (qt_fault("restarted"))
		POKE(TCSR(timer), UDT | ARHT | ENIT | ENT);
	qt_run(50000);
	s = look(timer);
	qt_check(events() == before + 1 && s.mode == TIMER_GIO_STOPPED && s.count == 1 && !s.elapsed &&
		 !counting(timer), "and has stopped");

	/* The interrupt is held up. */
	before = events();
	qt_hold_interrupts(true);
	start(timer, TIMER_GIO_ONCE, MS);
	qt_run(1500);
	s = look(timer);
	qt_check(s.mode == TIMER_GIO_STOPPED && s.count == 1 && events() == before, "READ sees the end first");
	/* It then belongs to a run that is over. */
	qt_check(start(timer, TIMER_GIO_ONCE, 20 * MS) == UDI_OK, "START before the interrupt");
	qt_hold_interrupts(false);
	qt_run(10000);
	s = look(timer);
	qt_check(events() == before && s.mode == TIMER_GIO_ONCE && !s.count, "the old expiry is not counted");
	qt_run(15000);
	qt_check(events() == before + 1 && look(timer).count == 1, "the new one is");
}

static void stops(unsigned timer)
{
	unsigned before = events();
	uint64_t began;
	struct state s;

	start(timer, TIMER_GIO_REPEAT, 10 * MS);
	qt_run(5000);
	s = look(timer);
	qt_check(distance(s.elapsed, 5 * MS) < 30000, "half way: %llu ns", (unsigned long long)s.elapsed);
	start(timer, TIMER_GIO_REPEAT, 10 * MS);
	began = qt_now();
	QT_WAIT(events() != before, 20);
	qt_check(distance(qt_now() - began, 10 * MS) < 30000, "START begins from zero");
	qt_check(stop(timer) == UDI_OK && !counting(timer), "STOP");
	before = events();
	qt_run(30000);
	s = look(timer);
	qt_check(events() == before && s.mode == TIMER_GIO_STOPPED && s.count == 1, "it has stopped");
}

static void refusals(unsigned timer)
{
	static const struct { uint32_t op, timer, high, s, ns, len; unsigned status; } bad[] = {
		{ TIMER_GIO_OP_START, 0, 0, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 3, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 2, 1, 1, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 1, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 1, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0, 1000000000, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0xffffffff, 0xffffffff, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_START, 0, 1, 0xffffffff, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_STOP, 2, 0, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 0, 0, 0, 20, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_READ, 0, 1, 0, 0, 24, UDI_STAT_NOT_UNDERSTOOD },
		{ TIMER_GIO_OP_LIMITS, 0, 0, 0, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 0, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	unsigned i, refused = 0;
	struct state s;

	start(timer, TIMER_GIO_REPEAT, 100 * MS);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		uint32_t w[6] = { bad[i].s, bad[i].ns };

		refused += request(bad[i].op, bad[i].timer + timer, bad[i].high, w, bad[i].len) == bad[i].status;
	}
	s = look(timer);
	qt_check(refused == i && s.mode == TIMER_GIO_REPEAT && distance(s.period, 100 * MS) < 2000,
		 "%u of %u bad requests are refused and change nothing", refused, i);
	stop(timer);
}

static bool bound(void)
{
	return qt_check(qt_bound("xpstimer") == 1 && mk_gio_units() == 1, "the driver and its client are bound");
}

/* A queue of requests on timers that run. */
static void unbind(void)
{
	static uint32_t time[2] = { 0, 1000000 }, w[6][6];
	unsigned status, ok = 0, terminated = 0, before = events();
	int i;

	start(0, TIMER_GIO_REPEAT, MS);
	start(1, TIMER_GIO_REPEAT, MS);
	qt_run(5000);
	qt_check(events() > before && counting(0) && counting(1), "both timers run");
	for (i = 0; i < 6; i++)
		mk_gio_start(0, i, i & 1 ? TIMER_GIO_OP_START : TIMER_GIO_OP_READ,
			     (i & 1 ? (unsigned long)TIMER_GIO_REPEAT << 32 : 0) | (i & 2) >> 1, i & 1 ? time : w[i],
			     i & 1 ? 8 : 24);
	qt_unbind("xpstimer");
	for (i = 0; i < 6; i++)
		if (mk_gio_done(0, i, &status, NULL)) {
			ok += status == UDI_OK;
			terminated += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + terminated == 6, "unbinding answered 6 requests, %u of them as terminated", terminated);
	qt_check(!counting(0) && !counting(1) && !(REG(TCSR(0)) & TINT) && !(REG(TCSR(1)) & TINT),
		 "both timers are off, and no interrupt is pending");
}

/* Firmware left both timers running, with an interrupt that nobody clears. */
void timer_firmware(void)
{
	unsigned t;

	for (t = 0; t < 2; t++) {
		POKE(TLR(t), 1000);
		POKE(TCSR(t), UDT | ARHT | ENIT | ENT);
	}
}

void timer_run(void)
{
	struct state a, b;
	unsigned timer, before;

	if (!bound())
		return;
	qt_check(!counting(0) && !counting(1) && !mk_gio_events(0, NULL), "what firmware left running is stopped");
	for (timer = 0; timer < 2; timer++) {
		limits(timer);
		periods(timer, short_ones);
		clocks(timer);
		once(timer);
		stops(timer);
		refusals(timer);
	}
	before = events();
	start(0, TIMER_GIO_REPEAT, 3 * MS);
	start(1, TIMER_GIO_REPEAT, 5 * MS);
	qt_run(152000);
	a = look(0);
	b = look(1);
	/* Those that fall together may come with one interrupt, but not as one event. */
	qt_check(a.count == 50 && b.count == 30 && events() - before == 80, "together: %u and %u expiries, %u events",
		 a.count, b.count, events() - before);
	unbind();
}

/* With a coarse clock, so that the seconds pass quickly. */
void timer_long(void)
{
	if (!bound())
		return;
	periods(0, long_ones);
	periods(1, long_ones);
}

/* ---- a device that goes, and wrong ones -------------------------------------------- */

#define CORE(...)	{ .name = "timer", .compatible = { "xlnx,xps-timer-1.00.a" }, \
			  .regs = { { .base = TIMER, .size = 0x10000, .widths = 4 } }, __VA_ARGS__ }
#define CLOCK(hz)	QT_U32("plat_clock_frequency", hz)
#define BIG		QT_BOOL("plat_big_endian", 1)
const struct qt_device timer_s3a_be = CORE(.irqs = { QT_LINE(S3A_TIMER_IRQ) }, .attrs = { CLOCK(62000000), BIG });
const struct qt_device timer_s3a_le = CORE(.irqs = { QT_LINE(S3A_TIMER_IRQ) }, .attrs = { CLOCK(62000000) });
const struct qt_device timer_ml605_be = CORE(.irqs = { QT_LINE(ML605_TIMER_IRQ) }, .attrs = { CLOCK(100000000), BIG });
const struct qt_device timer_ml605_le = CORE(.irqs = { QT_LINE(ML605_TIMER_IRQ) }, .attrs = { CLOCK(100000000) });
const struct qt_device timer_ml507 = CORE(.irqs = { QT_LINE(ML507_TIMER_IRQ) }, .attrs = { CLOCK(62000000), BIG });
struct qt_device timer_fickle = CORE(.irqs = { QT_LINE(S3A_TIMER_IRQ) }, .attrs = { CLOCK(62000000), BIG });

static bool absent(void)
{
	qt_rescan();
	QT_WAIT(false, 10);
	return !qt_bound("xpstimer") && !mk_gio_units();
}

/* Bound again, with so many timers. */
static bool present(unsigned timers)
{
	qt_rescan();
	return QT_WAIT(mk_gio_units() == 1, 10) && mk_gio_size(0) == timers && !events() &&
	       start(timers - 1, TIMER_GIO_ONCE, MS) == UDI_OK && QT_WAIT(events() == 1, 10);
}

void timer_choice(void)
{
	struct qt_device *d = &timer_fickle;
	struct qt_irq irq = d->irqs[0];
	uint32_t w[6];

	if (!bound())
		return;
	qt_check(start(0, TIMER_GIO_REPEAT, 100 * MS) == UDI_OK, "it runs");
	qt_inject(d->name, 0, TCSR(0), 0xffffffff, 3);
	qt_check(request(TIMER_GIO_OP_READ, 0, 0, w, 24) == UDI_STAT_HW_PROBLEM &&
		 start(0, TIMER_GIO_ONCE, MS) == UDI_STAT_HW_PROBLEM && stop(0) == UDI_STAT_HW_PROBLEM &&
		 !qt_injections_left(), "requests fail when nothing answers");
	qt_check(start(0, TIMER_GIO_ONCE, MS) == UDI_OK && !events() && QT_WAIT(events() == 1, 10), "and work again");

	/* The flags of both timers are clear, as this read shows them. */
	qt_unclaimed();
	start(0, TIMER_GIO_ONCE, MS);
	qt_run(900);
	qt_inject(d->name, 0, TCSR(0), UDT | ENIT | ENT, 1);
	qt_check(QT_WAIT(events() == 2, 10) && !qt_injections_left() && qt_unclaimed() == 1,
		 "an interrupt of another device is not claimed");

	qt_inject(d->name, 0, TCSR(0), 0xffffffff, ~0u);
	qt_check(absent(), "not bound: nothing on the bus");
	qt_inject(d->name, 0, TLR(0), 0, ~0u);
	qt_check(absent(), "not bound: no load register");
	qt_inject(d->name, 0, TLR(0), 0, 0);
	d->attrs[1].value = 0;
	qt_check(absent(), "not bound: the other byte order");
	d->attrs[1].value = 1;
	d->attrs[0].value = 999999;
	qt_check(absent(), "not bound: a clock below 1 MHz");
	d->attrs[0].name = "clock";
	qt_check(absent(), "not bound: no clock");
	d->attrs[0].name = "plat_clock_frequency";
	d->attrs[0].value = 62000000;
	d->regs[0].size = 0xc;
	qt_check(absent(), "not bound: too few registers");
	d->regs[0].size = 0x20;
	d->irqs[0] = (struct qt_irq){0};
	qt_check(absent(), "not bound: no interrupt");
	d->irqs[0] = irq;
	d->compatible[0] = "xlnx,xps-timer-2.00.a";
	qt_check(absent(), "not bound: another core");
	d->compatible[0] = "xlnx,xps-timer-1.00.a";

	qt_check(present(2), "it binds again and works");
	d->regs[0].size = 0x10;
	qt_check(present(1), "with 16 bytes of registers it has one timer");
	d->regs[0].size = 0x20;
	d->attrs[2] = (struct qt_attr)QT_BOOL("xps_timer_single", 1);
	qt_check(present(1) && request(TIMER_GIO_OP_READ, 1, 0, w, 24) == UDI_STAT_NOT_UNDERSTOOD, "likewise if it says so");
	d->attrs[2] = (struct qt_attr){0};
	qt_inject(d->name, 0, TCSR(1), 0, ~0u);
	qt_check(present(1), "and if the second one's registers are dead");
	qt_inject(d->name, 0, TLR(0), 0xffff, ~0u);
	qt_inject_also(d->name, 0, TLR(1), 0xffff, ~0u);
	qt_check(present(2) && start(0, TIMER_GIO_ONCE, 1057048) == UDI_OK && REG(TLR(0)) == 0xffff &&
		 start(0, TIMER_GIO_ONCE, 1057100) == UDI_STAT_NOT_UNDERSTOOD, "a counter of 16 bits has shorter periods");
	qt_inject(d->name, 0, TLR(0), 0, 0);
	stop(0);
}
