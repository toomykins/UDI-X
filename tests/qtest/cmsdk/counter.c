/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sse_counter, with a system timer that lives by the counter. The test reads
 * the count in the status frame, which the driver does not use. */
#include <udi.h>
#include "cmsdk.h"
#include "mk_gio.h"
#include "../../../drivers/common/timer/timer_gio.h"
#include "../../../drivers/udi_sse_counter/sse_counter_gio.h"

#define CR	0x00
#define HIGH	0x0c
#define SCR	0x10
#define ONE	0x01000000u
#define MS	1000000u

const struct qt_device an547_counter = {
	.name = "counter", .compatible = { "arm,sse-counter" },
	.regs = { { .base = AN547_COUNTER, .size = 0x1000, .widths = 4 } },
	.attrs = { QT_U32("plat_clock_frequency", AN547_SYSCLK) },
};
static int counter, timer;		/* units */

struct reading { uint64_t count; uint32_t hz, scale; };

static uint32_t get(unsigned offset) { return (uint32_t)qt_read(AN547_COUNTER + offset, 4, QT_LITTLE); }

static uint64_t count_now(void)
{
	return qt_read(AN547_COUNTER_STATUS + 4, 4, QT_LITTLE) << 32 | qt_read(AN547_COUNTER_STATUS, 4, QT_LITTLE);
}

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(counter, op, (unsigned long)hi << 32 | lo, data, size, 1000);
}

static struct reading look(void)
{
	uint32_t w[4];

	if (request(SSE_COUNTER_GIO_OP_READ, 0, 0, w, sizeof w) != UDI_OK)
		qt_fatal("READ failed");
	return (struct reading){ (uint64_t)w[1] << 32 | w[0], w[2], w[3] };
}

static unsigned set_scale(uint32_t scale)
{
	return request(SSE_COUNTER_GIO_OP_SET_SCALE, qt_fault("other-scale") ? scale / 4 * 5 : scale, 0, NULL, 0);
}

/* It gains what it should in a time. */
static void runs(uint32_t hz, uint32_t scale)
{
	struct reading a = look(), b;
	uint64_t began = qt_now(), want, got;
	bool same;

	same = a.count == count_now();
	qt_run(100000);
	b = look();
	got = b.count - a.count;
	want = (uint64_t)((long double)(qt_now() - began) * hz / 1e9L);
	qt_check(same && a.hz == hz && a.scale == scale && got + 2 >= want && got <= want + 2,
		 "%u Hz: %llu ticks in %llu ns, and the status frame agrees", a.hz, (unsigned long long)got,
		 (unsigned long long)(qt_now() - began));
}

static unsigned start_timer(uint32_t ns)
{
	uint32_t time[2] = { 0, ns };

	return mk_gio(timer, TIMER_GIO_OP_START, (unsigned long)TIMER_GIO_REPEAT << 32, time, 8, 1000);
}

/* Ten expiries of a millisecond of the timer's clock */
static void timer_takes(uint32_t us, const char *what)
{
	unsigned before = mk_gio_events(timer, NULL);
	uint64_t began = qt_now(), took;

	start_timer(MS);
	QT_WAIT(mk_gio_events(timer, NULL) == before + 10, 100);
	took = (qt_now() - began) / 1000;
	mk_gio(timer, TIMER_GIO_OP_STOP, 0, NULL, 0, 1000);
	qt_check(mk_gio_events(timer, NULL) == before + 10 && took >= us && took <= us + 60, "%s: ten periods take %llu us", what,
		 (unsigned long long)took);
}

void counter_run(void)
{
	uint32_t w[5], i, n;
	uint64_t high;

	/* The timer came first and found a counter that stands still. */
	qt_check(qt_bound("sse_counter") == 1 && !qt_bound("sse_timer") && mk_gio_units() == 1 && (get(CR) & 1),
		 "the driver has started the counter");
	qt_rescan();
	timer = 0;
	counter = 1;
	if (!qt_check(qt_bound("sse_timer") == 1 && mk_gio_units() == 2, "and now the timer binds too"))
		return;
	runs(AN547_SYSCLK, ONE);
	timer_takes(10000, "at the full rate");

	qt_check(set_scale(ONE / 2) == UDI_OK && get(SCR) == ONE / 2 && (get(CR) & 5) == 5, "half the rate");
	runs(AN547_SYSCLK / 2, ONE / 2);
	timer_takes(20000, "at half the rate");
	qt_check(set_scale(3 * ONE) == UDI_OK, "three times the rate");
	runs(AN547_SYSCLK * 3, 3 * ONE);
	qt_check(set_scale(ONE) == UDI_OK && (get(CR) & 5) == 1, "and one");
	runs(AN547_SYSCLK, ONE);

	/* The low half overflows: while the driver reads, and while the timer runs. */
	qt_check(request(SSE_COUNTER_GIO_OP_SET, 0xffff0000, 0x12345678, NULL, 0) == UDI_OK &&
		 count_now() >> 16 == 0x12345678ffff, "the count is set");
	timer_takes(10000, "over the end of the low half");
	high = look().count;
	qt_check(high >> 32 == 0x12345679 && high == count_now(), "the high half goes on: 0x%llx", (unsigned long long)high);
	qt_inject("counter", 0, HIGH, 0x12345678, 1);
	qt_inject_also("counter", 0, HIGH - 4, 0xffffffff, 1);
	qt_check(look().count == count_now() && !qt_injections_left(), "and may do so during a READ");

	n = request(SSE_COUNTER_GIO_OP_READ, 1, 0, w, 16) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(SSE_COUNTER_GIO_OP_READ, 0, 0, w, 20) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(SSE_COUNTER_GIO_OP_SET_SCALE, 0, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(SSE_COUNTER_GIO_OP_SET_SCALE, 200 * ONE, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(SSE_COUNTER_GIO_OP_SET_SCALE, ONE / 321, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(SSE_COUNTER_GIO_OP_SET_SCALE, ONE, 1, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(SSE_COUNTER_GIO_OP_SET | UDI_GIO_DIR_WRITE, 0, 0, w, 4) == UDI_STAT_NOT_SUPPORTED;
	n += request(UDI_GIO_OP_READ, 0, 0, w, 16) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 8 && get(SCR) == ONE, "%u wrong requests are refused", n);

	qt_inject("counter", 0, CR, 0xffffffff, 2);
	qt_check(request(SSE_COUNTER_GIO_OP_READ, 0, 0, w, 16) == UDI_STAT_HW_PROBLEM &&
		 set_scale(ONE * 2) == UDI_STAT_HW_PROBLEM && !qt_injections_left() && get(SCR) == ONE,
		 "requests fail when nothing answers");
	high = count_now();
	qt_inject("counter", 0, CR, 0xffffffff, 2);
	n = request(SSE_COUNTER_GIO_OP_SET, 1, 2, NULL, 0) == UDI_STAT_HW_PROBLEM;
	qt_inject("counter", 0, 0, 0, 0);
	qt_check(n && count_now() >> 32 == high >> 32 && (get(CR) & 1), "nor is the count set then");
	qt_inject("counter", 0, SCR, ONE, 2);
	qt_check(set_scale(ONE * 2) == UDI_STAT_HW_PROBLEM, "and when the scale does not take");

	/* The slowest rate is still one that the next bind takes for a counter. */
	n = set_scale(ONE / 319) == UDI_OK && look().hz >= 100000;
	qt_rescan();
	qt_check(n && qt_bound("sse_counter") == 1 && get(SCR) == ONE / 319, "the driver binds again to its slowest counter");
	set_scale(ONE);

	/* Unbind with requests waiting. */
	{
		static uint32_t many[8][4];
		unsigned status, done = 0;

		for (i = 0; i < 8; i++)
			mk_gio_start(counter, (int)i, SSE_COUNTER_GIO_OP_READ, 0, many[i], 16);
		qt_unbind("sse_counter");
		for (i = 0; i < 8; i++)
			done += mk_gio_done(counter, (int)i, &status, NULL) && (status == UDI_OK || status == UDI_STAT_TERMINATED);
		qt_check(done == 8 && (get(CR) & 1), "unbind answers eight requests, and the counter goes on");
	}

	/* What is not such a counter */
	{
		static const uint16_t id[] = { 0xfe0, 0xfe4, 0xfe8, 0xff0, 0xff4, 0xff8, 0xffc };

		for (i = n = 0; i < 7; i++) {
			qt_inject("counter", 0, id[i], get(id[i]) ^ 1, 1);
			qt_rescan();
			n += !qt_bound("sse_counter") && !qt_injections_left();
		}
		qt_inject("counter", 0, 8, 1234, 3);
		qt_rescan();
		n += !qt_bound("sse_counter") && !qt_injections_left();
		qt_check(n == 8, "seven wrong IDs and a count that stands still are refused");
	}
	qt_write(AN547_COUNTER + CR, 4, QT_LITTLE, 0);
	qt_write(AN547_COUNTER + SCR, 4, QT_LITTLE, ONE / 4);
	qt_write(AN547_COUNTER + CR, 4, QT_LITTLE, 5);
	qt_rescan();
	qt_check(qt_bound("sse_counter") == 1 && (get(CR) & 7) == 5 && get(SCR) == ONE / 4,
		 "a counter that runs is left as it is");
}
