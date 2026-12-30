/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_bcm2835_rng against the generator of raspi0. With -seed, QEMU's random
 * numbers are the Mersenne Twister MT19937 initialized with the two halves of
 * the seed. This file computes the same sequence from the published algorithm,
 * so every byte the driver delivers has a known value.
 */
#include <string.h>
#include <udi.h>
#include "boards/raspi0.h"
#include "mk_rng.h"

#define CTRL	RASPI0_RNG
#define STATUS	(RASPI0_RNG + 4)
#define SEED	0x1234567, 0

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

static uint32_t twister_next(void)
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
	return y ^ y >> 18;
}

/* ---- the tests ---------------------------------------------------------- */

static struct mk_rng_result transfer(int write, void *out, unsigned long size, unsigned ms)
{
	static const uint8_t in[8192 + 16] = { 0x5a };
	struct mk_rng_result r = { 0 };

	if (mk_rng_start(write, in, out, size, 16) || !QT_WAIT(mk_rng_done(&r), ms))
		qt_fatal("a transfer of %lu bytes was not completed", size);
	return r;
}

static void data(void)
{
	static const uint32_t seed[] = { SEED };
	static const unsigned sizes[] = { 4, 1, 7, 128, 132, 4096, 8191 };
	uint8_t out[8192 + 16], want[8192 + 4];
	struct mk_rng_result r;
	unsigned i, k;
	uint32_t word;

	qt_check(qt_bound("bcmrng") == 1 && mk_rng_ready(), "the driver and its client are bound");
	qt_check(qt_read(CTRL, 4, QT_LITTLE) == 1, "the generator is enabled");
	qt_check((qt_read(STATUS, 4, QT_LITTLE) & 0xfffff) == 0x40000, "the first 0x40000 bits are discarded");
	twister_seed(seed, 2);
	twister_next();				/* QEMU took two for its only CPU */
	twister_next();
	if (qt_fault("stuck-source"))
		qt_inject("rng", 0, 8, 0x11111111, 1000);
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		if (qt_fault("lost-word"))
			twister_next();
		for (k = 0; k < sizes[i]; k += 4) {
			word = twister_next();
			memcpy(want + k, &word, 4);
		}
		memset(out, 0, sizeof out);
		r = transfer(0, out, sizes[i], 1000);
		qt_check(r.ok && r.size == sizes[i] && !memcmp(out, want, sizes[i]),
			 "%u bytes are the next ones of the sequence", sizes[i]);
		for (k = 0; k < 16 && !out[sizes[i] + k]; k++)
			;
		qt_check(k == 16, "nothing is written behind them");
	}
	qt_unbind("bcmrng");
	qt_check(qt_read(CTRL, 4, QT_LITTLE) == 0, "unbinding stops the generator");
}

static void errors(void)
{
	uint8_t out[256];
	struct mk_rng_result r;
	uint64_t start;

	r = transfer(1, out, 16, 1000);
	qt_check(r.unsupported, "WRITE is refused");

	qt_inject("rng", 0, 4, 0xffffffff, 8);
	r = transfer(0, out, 16, 1000);
	qt_check(!r.ok && r.status == UDI_STAT_NOT_RESPONDING && !qt_injections_left(),
		 "a device that reads all ones is given up");

	/* The first of the words is new, sixteen more repeat it. */
	qt_inject("rng", 0, 8, 0x55aa55aa, 17);
	r = transfer(0, out, 128, 1000);
	qt_check(!r.ok && r.status == UDI_STAT_HW_PROBLEM, "a stuck source is reported");
	qt_inject("rng", 0, 8, 0, 0);

	qt_inject("rng", 0, 4, 0x40000, ~0u);		/* no words, warm-up over */
	start = qt_now();
	r = transfer(0, out, 16, 10000);
	qt_check(!r.ok && r.status == UDI_STAT_TIMEOUT && qt_now() - start > 4900000000 &&
		 qt_now() - start < 5200000000, "a source without data times out after %u ms",
		 (unsigned)((qt_now() - start) / 1000000));

	qt_inject("rng", 0, 4, 0, 0);
	r = transfer(0, out, 16, 1000);
	qt_check(r.ok && r.size == 16, "the driver works again afterwards");

	qt_inject("rng", 0, 4, 0x40000, ~0u);
	qt_check(!mk_rng_start(0, out, out, 64, 0), "a request that has to wait");
	qt_run(100000);
	qt_check(!mk_rng_done(&r), "it is outstanding");
	qt_unbind("bcmrng");
	qt_check(mk_rng_done(&r) && !r.ok && r.status == UDI_STAT_ABORTED, "unbinding aborts it (status %u)", r.status);
}

#define CASE(function) { .name = #function, .board = &raspi0, .args = QT_LIST("-seed", "0x1234567"), \
			 .devices = QT_DEVICES(&raspi0_rng), .run = function }
const struct qt_case qt_cases[] = { CASE(data), CASE(errors), {0} };
