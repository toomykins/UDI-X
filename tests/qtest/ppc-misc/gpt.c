/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The timers of ref405ep. The counter of QEMU 8.2.2 stands still, nothing is ever
 * compared with it, and its interrupt logic is the reverse of the manual's. So
 * there is one case with that model, which the driver has to refuse. In the
 * others a stand-in here, written from the manual, does what the drivers see of
 * the registers. What they write still reaches the model.
 */
#include "../common/timer/timer_gio.h"
#include "ppc.h"

#define GPT		0xef600000u
#define HZ		33333333u
#define TBC		0x00
#define IM		0x18
#define ISS		0x1c
#define ISC		0x20
#define IE		0x24
#define COMP		0x80
#define MASK		0xc0
#define TIMERS		5
#define BIT(n)		(0x8000u >> (n))
#define ALL		0xf800u

/* ---- the stand-in ----------------------------------------------------------- */

static struct {
	uint32_t im, is, ie, comp[TIMERS], mask[TIMERS];
	uint64_t seen;			/* all ticks up to this one are compared */
	uint64_t jump;			/* ticks added so far */
	unsigned jumps, jump_by;	/* so many ticks pass just before each of the
					 * next compare values is written */
	unsigned tbc_writes;
} chip = { .im = ALL };

/* The counter begins 20 ms before it wraps. */
static uint64_t ticks(void)
{
	uint64_t hz = qt_fault("fast-counter") ? HZ + HZ / 100 : HZ;

	return (1ull << 32) - HZ / 50 + chip.jump + (uint64_t)((unsigned __int128)qt_now() * hz / 1000000000);
}

static void compare(void)
{
	uint64_t now = ticks(), next;
	unsigned n;

	for (n = 0; n < TIMERS; n++) {
		if (chip.mask[n])
			qt_fatal("the driver uses a mask");
		/* The first time after .seen that the lower half has the value */
		next = chip.seen + 1 + (uint32_t)(chip.comp[n] - (uint32_t)(chip.seen + 1));
		if (next <= now && !(chip.im & BIT(n)))
			chip.is |= BIT(n);
	}
	chip.seen = now;
}

static void stand_in(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint32_t v = (uint32_t)bytes[0] << 24 | (uint32_t)bytes[1] << 16 | (uint32_t)bytes[2] << 8 | bytes[3];

	if (width != 4)
		qt_fatal("the registers have 32 bits");
	if (write && offset >= COMP && offset < MASK && chip.jumps) {
		chip.jumps--;
		chip.jump += chip.jump_by;
	}
	compare();
	if (write) {
		if (offset == TBC)
			qt_fatal("the counter must not be written");
		else if (offset == IM)
			chip.im = v & ALL;
		else if (offset == ISS)
			chip.is |= v & ALL;
		else if (offset == ISC)
			chip.is &= ~v;
		else if (offset == IE)
			chip.ie = v & ALL;
		else if (offset >= COMP && offset < COMP + 4 * TIMERS)
			chip.comp[(offset - COMP) / 4] = v;
		else if (offset >= MASK && offset < MASK + 4 * TIMERS)
			chip.mask[(offset - MASK) / 4] = v;
		else
			qt_fatal("a write to register 0x%x", offset);
		return;
	}
	v = offset == TBC ? (uint32_t)chip.seen : offset == IM ? chip.im : offset == ISS || offset == ISC ? chip.is :
	    offset == IE ? chip.ie : 0;
	bytes[0] = (uint8_t)(v >> 24);
	bytes[1] = (uint8_t)(v >> 16);
	bytes[2] = (uint8_t)(v >> 8);
	bytes[3] = (uint8_t)v;
}

static bool line(unsigned n)
{
	compare();
	return (chip.is & chip.ie & BIT(n)) != 0;
}
static bool line0(void) { return line(0); }
static bool line1(void) { return line(1); }
static bool line2(void) { return line(2); }
static bool line3(void) { return line(3); }
static bool line4(void) { return line(4); }

/* The lines of the model */
#define MODEL_LINE(n) static bool model##n(void) \
	{ return (qt_read(GPT + ISS, 4, QT_BIG) & qt_read(GPT + IE, 4, QT_BIG) & BIT(n)) != 0; }
MODEL_LINE(0) MODEL_LINE(1) MODEL_LINE(2) MODEL_LINE(3) MODEL_LINE(4)

const struct qt_device gpt_model = {
	.name = "gpt", .compatible = { "udi,ppc405ep-gpt" },
	.regs = { { .base = GPT, .size = 0xd4, .widths = 4 } },
	.irqs = { QT_ASSERTED(model0), QT_ASSERTED(model1), QT_ASSERTED(model2), QT_ASSERTED(model3),
		  QT_ASSERTED(model4) },
	.attrs = { QT_U32("plat_clock_frequency", HZ) },
}, gpt_stand_in = {
	.name = "gpt", .compatible = { "udi,ppc405ep-gpt" },
	.regs = { { .base = GPT, .size = 0xd4, .widths = 4, .extra = stand_in } },
	.irqs = { QT_ASSERTED(line0), QT_ASSERTED(line1), QT_ASSERTED(line2), QT_ASSERTED(line3), QT_ASSERTED(line4) },
	.attrs = { QT_U32("plat_clock_frequency", HZ) },
};

void gpt_refused(void)
{
	qt_check(mk_gio_units() == 0, "QEMU's counter stands still, so the driver refuses it");
	qt_check(qt_read(GPT + IE, 4, QT_BIG) == 0, "no interrupt is enabled");
}

/* ---- timers ----------------------------------------------------------------------- */

#define NS	1000000000ull

struct state { unsigned mode, expired; uint64_t time, period; };

static uint64_t time_at(const uint8_t *b) { return get32(b) * NS + get32(b + 4); }

static bool read_timer(unsigned n, struct state *s)
{
	uint8_t b[TIMER_GIO_READ_SIZE];

	if (request(TIMER_GIO_OP_READ, n, 0, b, sizeof b) != UDI_OK)
		return false;
	s->mode = get32(b);
	s->expired = get32(b + 4);
	s->time = time_at(b + 8);
	s->period = time_at(b + 16);
	return true;
}

static unsigned start_timer(unsigned n, unsigned mode, uint64_t period)
{
	uint8_t b[8];

	put32(b, (uint32_t)(period / NS));
	put32(b + 4, (uint32_t)(period % NS));
	return request(TIMER_GIO_OP_START, n, mode, b, 8);
}

static unsigned stop_timer(unsigned n) { return request(TIMER_GIO_OP_STOP, n, 0, NULL, 0); }

static bool near(uint64_t a, uint64_t b, uint64_t by) { return a > b ? a - b <= by : b - a <= by; }

/* Events since the last call */
static unsigned events(unsigned *code)
{
	static unsigned before;
	unsigned now = mk_gio_events(0, code), n = now - before;

	before = now;
	return n;
}

#define STEP	100000ull	/* ns: an interrupt can be late by this in the test */

void timers(void)
{
	uint8_t b[TIMER_GIO_LIMITS_SIZE + 8] = { 0 };
	struct state s = { 0 }, last;
	unsigned n, i, code = 99, count;
	uint64_t start, period[TIMERS];

	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == TIMERS && chip.ie == 0 && chip.im == ALL, "there are 5 timers, all off");
	qt_check(request(TIMER_GIO_OP_LIMITS, 2, 0, b, TIMER_GIO_LIMITS_SIZE) == UDI_OK &&
		 near(time_at(b), 100000, 30) && near(time_at(b + 8), 64424509700ull, 100000),
		 "periods are from %u ns to %u ms", (unsigned)time_at(b), (unsigned)(time_at(b + 8) / 1000000));

	/* Once, with the wrap of the counter in it */
	for (n = i = 0; n < TIMERS; n++) {
		start = qt_now();
		i += start_timer(n, TIMER_GIO_ONCE, 7000000 + n) == UDI_OK;
		i += QT_WAIT(events(&code), 20) && code == n && near(qt_now() - start, 7000000, STEP);
		i += read_timer(n, &s) && s.mode == TIMER_GIO_STOPPED && s.expired == 1 && s.time == 0 &&
			near(s.period, 7000000 + n, 16);
		qt_run(9000);
		i += events(&code) == 0 && chip.ie == 0;
	}
	qt_check(i == 4 * TIMERS, "each timer expires once after 7 ms");
	qt_check(ticks() >> 32 == 1, "the counter has wrapped");
	qt_check(qt_interrupts("gpt") == TIMERS, "with %lu interrupts", qt_interrupts("gpt"));

	/* All at once. The expiries depend on the counter only, so that nothing adds up. */
	start = qt_now();
	for (n = i = 0; n < TIMERS; n++) {
		period[n] = 1000000 + 333333 * n;
		i += start_timer(n, TIMER_GIO_REPEAT, period[n]) == UDI_OK;
	}
	memset(&last, 0, sizeof last);
	for (count = 0; count < 200; count++) {
		qt_run(777);
		if (!read_timer(1, &s) || s.expired * s.period + s.time < last.expired * last.period + last.time ||
		    s.time > s.period || !near(s.expired * s.period + s.time, qt_now() - start, 20000))
			break;
		last = s;
	}
	qt_check(count == 200, "a repeating timer agrees with the clock and never goes back (%u of 200)", count);
	for (n = count = 0; n < TIMERS; n++) {
		i += read_timer(n, &s) && s.mode == TIMER_GIO_REPEAT && near(s.period, period[n], 16) &&
			near(s.expired * s.period + s.time, qt_now() - start, 20000);
		count += s.expired;
	}
	qt_check(i == 2 * TIMERS, "all five run at their own rates");
	n = events(&code);
	qt_check(n + 5 >= count && n <= count, "%u expiries cause %u events", count, n);

	/* Stop three, and one starts anew with another period. */
	for (n = i = 0; n < 3; n++)
		i += stop_timer(n) == UDI_OK;
	i += start_timer(3, TIMER_GIO_REPEAT, 400000) == UDI_OK;
	qt_run(2100);
	i += read_timer(0, &s) && s.mode == TIMER_GIO_STOPPED && s.time == 0;
	i += read_timer(3, &s) && s.expired == 5;
	qt_check(i == 6 && chip.ie == (BIT(3) | BIT(4)), "three are stopped, and one has started anew");

	/* Interrupts that come much too late */
	qt_run(100);
	read_timer(3, &last);
	qt_hold_interrupts(true);
	qt_run(4000);
	qt_hold_interrupts(false);
	events(&code);
	qt_run(1);
	i = read_timer(3, &s) && s.expired == last.expired + 10;
	qt_run(4000);
	i += read_timer(3, &s) && s.expired == last.expired + 20;
	qt_check(i == 2, "periods without an interrupt are counted, and the next are on time");

	n = start_timer(5, TIMER_GIO_ONCE, 1000000) == UDI_STAT_NOT_UNDERSTOOD;
	n += start_timer(0, 0, 1000000) == UDI_STAT_NOT_UNDERSTOOD;
	n += start_timer(0, 3, 1000000) == UDI_STAT_NOT_UNDERSTOOD;
	n += start_timer(0, TIMER_GIO_ONCE, 90000) == UDI_STAT_NOT_UNDERSTOOD;
	n += start_timer(0, TIMER_GIO_ONCE, 65 * NS) == UDI_STAT_NOT_UNDERSTOOD;
	n += start_timer(0, TIMER_GIO_ONCE, 0xffffffffull * NS) == UDI_STAT_NOT_UNDERSTOOD;
	put32(b, 0);
	put32(b + 4, 1000000000);
	n += request(TIMER_GIO_OP_START, 0, TIMER_GIO_ONCE, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(TIMER_GIO_OP_START, 0, TIMER_GIO_ONCE, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += stop_timer(5) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(TIMER_GIO_OP_STOP, 4, 1, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(TIMER_GIO_OP_READ, 0, 0, b, 20) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(TIMER_GIO_OP_LIMITS, 5, 0, b, 16) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_READ, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 13 && chip.ie == (BIT(3) | BIT(4)), "%u of 13 wrong requests are refused", n);

	qt_unbind("ppc_soc");
	qt_check(chip.ie == 0 && chip.im == ALL && chip.is == 0, "all are off after the unbind");
	qt_rescan();
	if (!bound("again"))
		return;
	i = read_timer(3, &s) && s.mode == TIMER_GIO_STOPPED && s.expired == 0;
	qt_run(5000);
	qt_check(i && mk_gio_events(0, &code) == 0, "the next client finds them stopped");
}

/* The driver is so slow that each period is over before it is set. */
void timers_late(void)
{
	struct state s;
	uint64_t first;
	unsigned code;

	if (!bound("at first"))
		return;
	chip.jump_by = 10000;		/* 300 us */
	chip.jumps = 1;
	qt_check(start_timer(2, TIMER_GIO_ONCE, 100000) == UDI_OK && QT_WAIT(events(&code), 5) && code == 2 &&
		 !chip.jumps && read_timer(2, &s) && s.mode == TIMER_GIO_STOPPED && s.expired == 1,
		 "a timer that expires before it is set still says so");
	first = ticks();
	qt_check(start_timer(2, TIMER_GIO_REPEAT, 200000) == UDI_OK, "a repeating one starts");
	qt_run(1050);
	chip.jumps = 10;
	qt_run(1050);
	qt_check(!chip.jumps && read_timer(2, &s) && s.mode == TIMER_GIO_REPEAT &&
		 s.expired == (ticks() - first) * NS / HZ / s.period, "%u periods are counted, with some that were over too soon",
		 s.expired);
	events(&code);
	qt_run(1000);
	qt_check(events(&code) == 5, "it goes on after that");
	qt_unbind("ppc_soc");
}

/* Unbind right after requests, with interrupts waiting. */
void timers_inflight(void)
{
	static uint8_t b[8][24];
	unsigned i, status, ended = 0, ok = 0;

	if (!bound("at first"))
		return;
	for (i = 0; i < TIMERS; i++)
		start_timer(i, TIMER_GIO_REPEAT, 100000);
	qt_hold_interrupts(true);
	qt_run(250);
	for (i = 0; i < 8; i++)
		if (mk_gio_start(0, (int)i, TIMER_GIO_OP_READ, i % TIMERS, b[i], 24))
			qt_fatal("not accepted");
	qt_hold_interrupts(false);
	qt_unbind("ppc_soc");
	for (i = 0; i < 8; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			ok += status == UDI_OK && get32(b[i] + 4) >= 2;
			ended += status == UDI_STAT_TERMINATED;
		}
	qt_check(ok + ended == 8, "an unbind overtakes 8 requests: %u are done, %u ended", ok, ended);
	qt_check(chip.ie == 0 && chip.is == 0, "all timers are off");
	qt_rescan();
	if (!bound("again"))
		return;

	/* The client goes alone. */
	for (i = 0; i < TIMERS; i++)
		start_timer(i, TIMER_GIO_REPEAT, 100000);
	qt_run(250);
	qt_unbind("giomap");
	qt_run(1000);
	qt_check(qt_bound("ppc_soc") == 1 && chip.ie == 0 && chip.im == ALL && chip.is == 0,
		 "all timers are off when the client goes alone");
	qt_unbind("ppc_soc");
}
