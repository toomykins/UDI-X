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
#include "mk_rng.h"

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

#define GUARD	16
#define MOST	3000
static uint8_t sequence[40000];
static unsigned used;		/* bytes of it that are gone */

static struct mk_rng_result transfer(int write, void *out, unsigned long size, unsigned ms)
{
	static const uint8_t in[MOST + GUARD] = { 0x5a };
	struct mk_rng_result r = { 0 };

	if (mk_rng_start(write, in, out, size, GUARD) || !QT_WAIT(mk_rng_done(&r), ms))
		qt_fatal("a transfer of %lu bytes was not completed", size);
	return r;
}

static bool bound(void)
{
	return qt_check(qt_bound("nrf51rng") == 1 && mk_rng_ready(), "the driver and its client are bound");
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
	uint8_t out[MOST + GUARD];
	struct mk_rng_result r;
	unsigned i, k, skipped;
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
		r = transfer(0, out, sizes[i], 5000);
		began = qt_now() - began;
		for (skipped = 0; skipped < 64 && memcmp(out, sequence + used + skipped, sizes[i]); skipped++)
			;
		qt_check(r.ok && r.size == sizes[i] && skipped < 64,
			 "%u bytes in a row of the sequence, %u after the last", sizes[i], skipped);
		used += skipped + sizes[i];
		/* The model takes 660 us for each. The first may be under way. */
		qt_check(qt_interrupts("rng") - before == sizes[i] && began >= (sizes[i] - 1) * 660000ull &&
			 began < sizes[i] * 700000ull + 1000000, "each with an interrupt, %llu us each",
			 (unsigned long long)(began / sizes[i] / 1000));
		for (k = 0; k < GUARD && !out[sizes[i] + k]; k++)
			;
		qt_check(k == GUARD, "nothing is written behind them");
	}
	r = transfer(0, out, 0, 10);
	qt_check(r.ok, "a READ of nothing ends at once");
	qt_run(25000);
	qt_check(stopped(), "the generator stops when nobody wants more");
	r = transfer(0, out, 8, 100);
	qt_check(r.ok && r.size == 8, "and starts again");
	qt_unbind("nrf51rng");
	qt_check(stopped(), "unbinding stops it");
}

void rng_errors(void)
{
	uint8_t out[256 + GUARD];
	struct mk_rng_result r;
	uint64_t began;

	if (!bound())
		return;
	r = transfer(1, out, 16, 1000);
	qt_check(r.unsupported, "WRITE is refused");

	/* The first of these bytes may be new, and the others repeat it. */
	qt_inject("rng", 0, VALUE, 0x55, 5);
	r = transfer(0, out, 16, 1000);
	qt_check(r.ok && out[0] == 0x55 && out[4] == 0x55, "five equal bytes are chance");
	qt_run(25000);
	qt_inject("rng", 0, VALUE, 0x55, 6);
	r = transfer(0, out, 16, 1000);
	qt_check(!r.ok && r.status == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "six are a stuck source");

	qt_inject("rng", 0, VALUE, 0xffffffff, 1);
	r = transfer(0, out, 16, 1000);
	qt_check(!r.ok && r.status == UDI_STAT_NOT_RESPONDING, "a value that is no byte is not taken");
	qt_run(25000);
	qt_inject("rng", 0, CONFIG, 0xffffffff, 1);
	r = transfer(0, out, 16, 1000);
	qt_check(!r.ok && r.status == UDI_STAT_NOT_RESPONDING, "a device that reads all ones is given up");

	qt_hold_interrupts(true);
	began = qt_now();
	r = transfer(0, out, 16, 10000);
	began = qt_now() - began;
	qt_check(!r.ok && r.status == UDI_STAT_TIMEOUT && began >= 480 * 1000000ull && began <= 530 * 1000000ull,
		 "without values it gives up after %u ms", (unsigned)(began / 1000000));
	qt_hold_interrupts(false);
	r = transfer(0, out, 16, 1000);
	qt_check(r.ok && r.size == 16, "the driver works again afterwards");
	qt_run(25000);

	/* A foreign interrupt */
	began = qt_interrupts("rng");
	POKE(INTENSET, 1);
	qt_inject("rng", 0, VALRDY, 0, 1);
	POKE(0, 1);
	qt_run(1000);
	POKE(STOP, 1);
	qt_check(qt_unclaimed() == 1 && !qt_injections_left(), "an interrupt without a value is refused");

	qt_check(!mk_rng_start(0, out, out, 256, GUARD), "a request that takes 170 ms");
	qt_run(50000);
	qt_check(!mk_rng_done(&r), "it is outstanding");
	began = qt_now();
	qt_unbind("nrf51rng");
	qt_check(mk_rng_done(&r) && !r.ok && r.status == UDI_STAT_TERMINATED && qt_now() - began < 50 * 1000000ull,
		 "unbinding ends it early (status %u)", r.status);
	qt_check(stopped(), "and stops the generator");
}

/* Each description but the last is refused. */
void rng_choice(void)
{
	qt_check(qt_bound("nrf51rng") == 1 && mk_rng_ready(), "one good description of three is bound");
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
