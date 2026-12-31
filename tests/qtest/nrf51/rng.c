/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_nrf51_rng. With -seed, QEMU's random numbers are the Mersenne Twister
 * MT19937 initialized with the two halves of the seed, and the generator takes
 * the low byte of one number for each of its values. This file computes the
 * same sequence from the published algorithm. The generator runs on for a while
 * after a request, so a few bytes of the sequence are lost between two of them,
 * but none within one.
 */
#include <string.h>
#include <udi.h>
#include "nrf51.h"
#include "mk_gio.h"

#define START		0x000
#define STOP		0x004
#define VALRDY		0x100
#define INTENSET	0x304
#define CONFIG		0x504
#define VALUE		0x508

/* ---- MT19937, Matsumoto and Nishimura 1998, array seeding of 2002 ---- */

#define N 624
static uint32_t mt[N];
static unsigned at = N;

static void twister_seed(const uint32_t *key, unsigned size)
{
	unsigned i, j = 0, k;

	mt[0] = 19650218;
	for (i = 1; i < N; i++)
		mt[i] = 1812433253u * (mt[i - 1] ^ mt[i - 1] >> 30) + i;
	for (i = 1, k = N; k; k--) {
		mt[i] = (mt[i] ^ (mt[i - 1] ^ mt[i - 1] >> 30) * 1664525u) + key[j] + j;
		j = (j + 1) % size;
		if (++i == N)
			mt[0] = mt[N - 1], i = 1;
	}
	for (k = N - 1; k; k--) {
		mt[i] = (mt[i] ^ (mt[i - 1] ^ mt[i - 1] >> 30) * 1566083941u) - i;
		if (++i == N)
			mt[0] = mt[N - 1], i = 1;
	}
	mt[0] = 0x80000000;
}

static uint8_t twister_next(void)
{
	uint32_t y;
	unsigned i;

	if (at == N) {
		for (i = 0; i < N; i++) {
			y = (mt[i] & 0x80000000) | (mt[(i + 1) % N] & 0x7fffffff);
			mt[i] = mt[(i + 397) % N] ^ y >> 1 ^ (y & 1 ? 0x9908b0df : 0);
		}
		at = 0;
	}
	y = mt[at++];
	y ^= y >> 11;
	y ^= y << 7 & 0x9d2c5680;
	y ^= y << 15 & 0xefc60000;
	return (uint8_t)(y ^ y >> 18);
}

/* ---- the tests ---------------------------------------------------------- */

/* A value may come between any two accesses. If the flag is cleared before VALUE
 * is read, that value sets it again and is delivered twice. */
static bool cleared;
static unsigned late;
static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint32_t v;

	memcpy(&v, bytes, sizeof v);
	(void)width;
	if (offset == VALRDY)
		cleared = write ? !v : cleared && !v;
	else if (offset == VALUE)
		late += cleared;
}
const struct qt_device rng_watched = {
	.name = "rng", .compatible = { "nordic,nrf-rng" }, .irqs = NRF51_IRQ(NRF51_RNG),
	.regs = { { .base = NRF51_RNG, .size = 0x1000, .widths = 4, .extra = watch } },
};

#define MOST	3000
static uint8_t sequence[40000];
static unsigned used;		/* bytes of it that are gone */

struct result {
	unsigned status;
	unsigned long size;		/* of the buffer that came back */
};

static bool start(int slot, void *out, unsigned long size)
{
	return !mk_gio_start(0, slot, UDI_GIO_OP_READ, 0, out, size);
}

static struct result get(void *out, unsigned long size, unsigned ms)
{
	struct result r = { 0 };

	if (!start(0, out, size) || !QT_WAIT(mk_gio_done(0, 0, &r.status, &r.size), ms))
		qt_fatal("a request for %lu bytes was not completed", size);
	return r;
}

static bool bound(void)
{
	return qt_check(qt_bound("nrf51rng") == 1 && mk_gio_units() == 1, "the driver and its client are bound");
}

/* The model shows no "running". A value every 0.66 ms does. */
static bool stopped(void)
{
	POKE(VALRDY, 0);
	qt_run(3000);
	return !REG(VALRDY) && !REG(INTENSET);
}

void rng_run(void)
{
	static const uint32_t seed[] = { 0x1234567, 0 };
	static const unsigned sizes[] = { 16, 64, 65, 200, 1024, MOST };
	uint8_t out[MOST];
	struct result r;
	unsigned i, skipped;
	unsigned long before;
	uint64_t began;

	if (!bound())
		return;
	twister_seed(seed, 2);
	twister_next();				/* QEMU took two for its only CPU */
	twister_next();
	for (i = 0; i < sizeof sequence; i++)
		sequence[i] = twister_next();
	qt_check(REG(CONFIG) == 1 && stopped(), "the bias correction is on, and the generator waits");
	if (qt_fault("lost-byte"))
		sequence[700] = sequence[701];
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		memset(out, 0, sizeof out);
		before = qt_interrupts("rng");
		began = qt_now();
		r = get(out, sizes[i], 5000);
		began = qt_now() - began;
		for (skipped = 0; skipped < 64 && memcmp(out, sequence + used + skipped, sizes[i]); skipped++)
			;
		qt_check(r.status == UDI_OK && r.size == sizes[i] && skipped < 64,
			 "%u bytes in a row of the sequence, %u after the last", sizes[i], skipped);
		used += skipped + sizes[i];
		/* The model takes 660 us for each. The first may be under way. */
		qt_check(qt_interrupts("rng") - before == sizes[i] && began >= (sizes[i] - 1) * 660000ull &&
			 began < sizes[i] * 700000ull + 1000000, "each with an interrupt, %llu us each",
			 (unsigned long long)(began / sizes[i] / 1000));
	}
	r = get(out, 0, 10);
	qt_check(r.status == UDI_OK, "a READ of nothing ends at once");
	qt_check(!late, "%u values were read after their flag was cleared", late);
	qt_run(25000);
	qt_check(stopped(), "the generator stops when nobody wants more");
	r = get(out, 8, 100);
	qt_check(r.status == UDI_OK && r.size == 8, "and starts again");
	qt_unbind("nrf51rng");
	qt_check(stopped(), "unbinding stops it");
}

void rng_errors(void)
{
	uint8_t out[256];
	struct result r;
	uint64_t began;

	if (!bound())
		return;
	qt_check(mk_gio(0, UDI_GIO_OP_WRITE, 0, out, 16, 10) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(0, UDI_GIO_OP_READ, 1, out, 16, 10) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 1ull << 32, out, 16, 10) == UDI_STAT_NOT_UNDERSTOOD,
		 "WRITE and a READ with an offset are refused");

	/* The first of these bytes may be new, and the others repeat it. */
	qt_inject("rng", 0, VALUE, 0x55, 5);
	r = get(out, 16, 1000);
	qt_check(r.status == UDI_OK && out[0] == 0x55 && out[4] == 0x55, "five equal bytes are chance");
	qt_run(25000);
	qt_inject("rng", 0, VALUE, 0x55, 6);
	r = get(out, 16, 1000);
	qt_check(r.status == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "six are a stuck source");

	qt_inject("rng", 0, VALUE, 0xffffffff, 1);
	r = get(out, 16, 1000);
	qt_check(r.status == UDI_STAT_NOT_RESPONDING, "a value that is no byte is not taken");
	qt_run(25000);
	qt_inject("rng", 0, CONFIG, 0xffffffff, 1);
	r = get(out, 16, 1000);
	qt_check(r.status == UDI_STAT_NOT_RESPONDING, "a device that reads all ones is given up");

	qt_hold_interrupts(true);
	began = qt_now();
	r = get(out, 16, 10000);
	began = qt_now() - began;
	qt_check(r.status == UDI_STAT_TIMEOUT && began >= 480 * 1000000ull && began <= 530 * 1000000ull,
		 "without values it gives up after %u ms", (unsigned)(began / 1000000));
	qt_hold_interrupts(false);
	r = get(out, 16, 1000);
	qt_check(r.status == UDI_OK && r.size == 16, "the driver works again afterwards");
	qt_run(25000);

	/* A foreign interrupt */
	began = qt_interrupts("rng");
	POKE(INTENSET, 1);
	qt_inject("rng", 0, VALRDY, 0, 1);
	POKE(START, 1);
	qt_run(1000);
	POKE(STOP, 1);
	qt_check(qt_unclaimed() == 1 && !qt_injections_left(), "an interrupt without a value is refused");

	qt_check(start(0, out, sizeof out), "a request that takes 170 ms");
	qt_run(50000);
	qt_check(!mk_gio_done(0, 0, NULL, NULL), "it is outstanding");
	began = qt_now();
	qt_unbind("nrf51rng");
	qt_check(mk_gio_done(0, 0, &r.status, NULL) && r.status == UDI_STAT_TERMINATED && qt_now() - began < 50 * 1000000ull,
		 "unbinding ends it early (status %u)", r.status);
	qt_check(stopped(), "and stops the generator");
}

/* More than one request at a time */
void rng_queue(void)
{
	static uint8_t out[MK_GIO_SLOTS][32];
	unsigned i, k, status, good, busy, terminated;

	if (!bound())
		return;
	for (i = 0; i < MK_GIO_SLOTS; i++)
		start((int)i, out[i], 32);
	QT_WAIT(mk_gio_done(0, 8, &status, NULL), 1000);
	for (i = good = busy = 0; i < MK_GIO_SLOTS; i++) {
		if (i != 8 && !mk_gio_done(0, (int)i, &status, NULL))
			continue;
		for (k = 0; k < i && memcmp(out[k], out[i], 32); k++)
			;
		good += i < 9 && status == UDI_OK && k == i;
		busy += i > 8 && status == UDI_STAT_BUSY;
	}
	qt_check(good == 9 && busy == 3, "%u requests at once are served, and each gets other bytes. %u are too many", good, busy);

	/* The generator falls silent. Each request gets its half second, and the
	 * driver starts the generator again for the next. */
	qt_run(25000);
	for (i = 0; i < 3; i++)
		start((int)i, out[i], 32);
	qt_run(5000);
	POKE(STOP, 1);
	qt_check(QT_WAIT(mk_gio_done(0, 0, &status, NULL), 600) && status == UDI_STAT_TIMEOUT &&
		 !mk_gio_done(0, 1, NULL, NULL), "the first of three gives up");
	for (i = 1, good = 0; i < 3; i++)
		good += QT_WAIT(mk_gio_done(0, (int)i, &status, NULL), 100) && status == UDI_OK;
	qt_check(good == 2, "the other %u are served", good);

	for (i = 0; i < 4; i++)
		start((int)i, out[i], 32);
	qt_run(5000);
	qt_unbind("nrf51rng");
	for (i = terminated = 0; i < 4; i++)
		terminated += mk_gio_done(0, (int)i, &status, NULL) && status == UDI_STAT_TERMINATED;
	qt_check(terminated == 4 && stopped(), "unbinding ends %u", terminated);
}

/* Each description but the last is refused. */
void rng_choice(void)
{
	qt_check(qt_bound("nrf51rng") == 1 && mk_gio_units() == 1, "one good description of three is bound");
	qt_inject("rng", 0, VALRDY, 0xffffffff, ~0u);
	qt_rescan();
	qt_run(1000);
	qt_check(!qt_bound("nrf51rng"), "not bound: nothing on the bus");
	qt_inject("rng", 0, VALRDY, 0, 0);
	qt_inject("rng", 0, CONFIG, 0, ~0u);
	qt_rescan();
	qt_run(1000);
	qt_check(!qt_bound("nrf51rng"), "not bound: a register does not keep its value");
	qt_inject("rng", 0, CONFIG, 0, 0);
	qt_rescan();
	bound();
}
const struct qt_device rng_cut = {
	.name = "cut", .compatible = { "nordic,nrf-rng" }, .irqs = NRF51_IRQ(NRF51_RNG),
	.regs = { { .base = NRF51_RNG, .size = 0x508, .widths = 4 } },
};
const struct qt_device rng_deaf = {
	.name = "deaf", .compatible = { "nordic,nrf-rng" }, .regs = NRF51_REGS(NRF51_RNG),
};
