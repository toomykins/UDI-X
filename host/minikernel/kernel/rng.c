/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* virtio-rng boot: a byte-transport test. The host backs the device with a
 * regular file whose byte i is source(i) (run-qemu.sh writes it), so every
 * read must return the next bytes of that file. This says nothing about
 * randomness. */
#include "mk.h"
#include "mk_udi.h"
#include "mk_rng.h"

#define GUARD	64UL
#define MAX_LEN	(3 * MK_PAGE + 1)
#define ROUNDS	3
#define TIMEOUT	5000	/* ms, per transfer */

/* The driver asks the device for at most a page at a time. */
static const unsigned long sizes[] = {
	1, 2, 63, 64, 511, 512, MK_PAGE - 1, MK_PAGE, MK_PAGE + 1,
	2 * MK_PAGE - 1, 2 * MK_PAGE, 2 * MK_PAGE + 1, MAX_LEN
};
#define NSIZES	(sizeof sizes / sizeof sizes[0])

static mk_u8 in[MAX_LEN + GUARD];
static mk_u8 out[GUARD + MAX_LEN + 2 * GUARD];
static int passes;

/* Keep in step with run-qemu.sh. */
static mk_u8
source(mk_u32 i)
{
	i *= 2654435761U;
	i ^= i >> 15;
	i *= 2246822507U;
	return (mk_u8)(i >> 24);
}

static int
filled(const mk_u8 *p, mk_u8 value, unsigned long n)
{
	while (n--)
		if (*p++ != value)
			return 0;
	return 1;
}

/* One transfer. The buffer starts as 0xA5 with GUARD more bytes behind its
 * end; out starts as 0x5A and has its own guards around the copy. */
static int
transfer(int write, unsigned long len, struct mk_rng_result *r)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	unsigned long held = len ? len + GUARD : 0;

	memset(in, 0xA5, sizeof in);
	memset(out, 0x5A, sizeof out);
	if (mk_rng_start(write, in, out + GUARD, len, GUARD) != 0) {
		mk_printf("FAIL: viorng %lu bytes: client not ready\n", len);
		return 0;
	}
	while (!mk_rng_done(r)) {
		if (mk_ticks >= until) {
			mk_printf("FAIL: viorng %lu bytes: timeout\n", len);
			return 0;
		}
		mk_udi_run(1);
	}
	if (r->size != len) {
		mk_printf("FAIL: viorng %lu bytes: buffer returned with %lu\n", len, r->size);
		return 0;
	}
	if (!filled(out + GUARD + len, 0xA5, held - len) || !filled(out, 0x5A, GUARD) ||
	    !filled(out + GUARD + held, 0x5A, sizeof out - GUARD - held)) {
		mk_printf("FAIL: viorng %lu bytes: guard overwritten\n", len);
		return 0;
	}
	return 1;
}

static int
read_check(mk_u32 pos, unsigned long len)
{
	struct mk_rng_result r;
	unsigned long i;

	if (!transfer(0, len, &r))
		return 0;
	if (!r.ok) {
		mk_printf("FAIL: viorng read of %lu bytes: status %u\n", len, r.status);
		return 0;
	}
	for (i = 0; i < len; i++) {
		if (out[GUARD + i] != source(pos + (mk_u32)i)) {
			mk_printf("FAIL: viorng read of %lu bytes at source offset %u: "
				  "byte %lu is %02x, expected %02x\n", len, pos, i,
				  out[GUARD + i], source(pos + (mk_u32)i));
			return 0;
		}
	}
	return 1;
}

static int
run(unsigned irq)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	struct mk_rng_result r;
	mk_u32 pos = 0, first;
	unsigned round, k;

	while (!mk_rng_ready()) {
		if (mk_ticks >= until) {
			mk_printf("FAIL: viorng: no client bound to the driver\n");
			return 0;
		}
		mk_udi_run(1);
	}
	mk_udi_report();
	for (round = 0; round < ROUNDS; round++) {
		first = pos;
		for (k = 0; k < NSIZES; k++) {
			if (!read_check(pos, sizes[k]))
				return 0;
			pos += (mk_u32)sizes[k];
		}
		mk_printf("PASS: viorng round %u: %u reads of 1-%lu bytes match source "
			  "bytes %u-%u, guards intact\n", round, (unsigned)NSIZES,
			  MAX_LEN, first, pos - 1);
		passes++;
		if (round)
			continue;
		/* Neither may take bytes from the source: round 1 checks. */
		if (!read_check(pos, 0))
			return 0;
		mk_printf("PASS: viorng empty read\n");
		passes++;
		if (!transfer(1, MK_PAGE + 1, &r))
			return 0;
		if (!r.unsupported || !filled(out + GUARD, 0xA5, MK_PAGE + 1)) {
			mk_printf("FAIL: viorng write: ok %d status %u, or buffer changed\n",
				  r.ok, r.status);
			return 0;
		}
		mk_printf("PASS: viorng write refused, buffer unchanged\n");
		passes++;
	}
	if (irq >= 16 || !mk_irq_count((int)irq)) {
		mk_printf("FAIL: no viorng interrupt on line %u\n", irq);
		return 0;
	}
	mk_printf("PASS: viorng IRQ %u delivered %lu interrupts\n", irq, mk_irq_count((int)irq));
	passes++;
	return 1;
}

int
mk_rng_tests(unsigned irq)
{
	int failed = !run(irq);

	mk_printf("MK RNG RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
