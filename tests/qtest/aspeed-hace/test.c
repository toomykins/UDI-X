/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_aspeed_hace against the hash engines of four ASPEED boards. Python's
 * hashlib computes the expected digests, from the file that the messages are
 * cut from.
 */
#define _GNU_SOURCE		/* memmem */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi.h>
#include "hash_gio.h"
#include "qtest.h"
#include "mk_gio.h"

#define MIB	(1024u * 1024)
#define KIB	1024u

/* ---- the boards ------------------------------------------------------------- */

#define G4_HACE	0x1e6e3000u		/* AST2400 and 2500 */
#define G6_HACE	0x1e6d0000u
#define M4_HACE	0x7e6d0000u		/* AST1030 */

#define HACE(at, compat, irq) { \
	.name = "hace", .compatible = { compat }, \
	.regs = { { .base = (at), .size = 0x100, .widths = 4 } }, .irqs = { QT_LINE(irq) }, \
}
static const struct qt_device
	hace2400 = HACE(G4_HACE, "aspeed,ast2400-hace", 4), hace2500 = HACE(G4_HACE, "aspeed,ast2500-hace", 4),
	hace2600 = HACE(G6_HACE, "aspeed,ast2600-hace", 4),
	/* QEMU 8.2 has no number for this interrupt and connects it to input 0. */
	hace1030 = HACE(M4_HACE, "aspeed,ast1030-hace", 0);

#define PALMETTO .name = "palmetto-bmc", .qemu = "arm", .machine = "palmetto-bmc", \
	.ram_base = 0x40000000, .ram_size = 256 * MIB, .intercept = { .path = "/machine/soc/vic" }
#define EVB2500 .name = "ast2500-evb", .qemu = "arm", .machine = "ast2500-evb", \
	.ram_base = 0x80000000, .ram_size = 512 * MIB, .intercept = { .path = "/machine/soc/vic" }
static const struct qt_board
	palmetto = { PALMETTO }, evb2500 = { EVB2500 },
	evb2600 = { .name = "ast2600-evb", .qemu = "arm", .machine = "ast2600-evb",
		    .ram_base = 0x80000000, .ram_size = 1024 * MIB, .intercept = { .path = "/machine/soc/a7mpcore/gic" } },
	/* The engine has its own way to the static RAM. */
	evb1030 = { .name = "ast1030-evb", .qemu = "arm", .machine = "ast1030-evb",
		    .ram_base = 0, .ram_size = 768 * KIB, .private_ram = true, .ram_region = "/machine/soc/aspeed.sram.0[0]",
		    .dma_base = 256 * KIB, .dma_size = 512 * KIB, .intercept = { .path = "/machine/soc/armv7m" } },
	/* Bus addresses that the AST2400's engine cannot have, and some where
	 * the AST2500's finds other memory than ours. */
	outside = { PALMETTO, .dma_offset = 0x10000000 }, elsewhere = { EVB2500, .dma_offset = 0x10000000 };

struct chip { uint64_t base; unsigned algorithms; bool list; };
static const struct chip c2400 = { G4_HACE, 4, false }, c2500 = { G4_HACE, 4, false }, c2600 = { G6_HACE, 6, true },
			 c1030 = { M4_HACE, 6, true };

/* ---- messages and their digests --------------------------------------------------- */

#define MAX	65536u
static const char *const names[] = { "md5", "sha1", "sha224", "sha256", "sha384", "sha512" };
static const unsigned digest_size[] = { 16, 20, 28, 32, 48, 64 };
/* The padding needs another block from 56 bytes on, or from 112. The pieces of
 * the list end after 3584 bytes and then every 4096. */
static const unsigned lengths[] = { 0, 1, 3, 55, 56, 63, 64, 65, 111, 112, 119, 120, 127, 128, 129, 1000, 3583, 3584, 3585,
				    7680, 7681, 32768, 65535, MAX };
enum { LENGTHS = sizeof lengths / sizeof *lengths, ALGORITHMS = 6 };

static uint8_t text[MAX + LENGTHS];	/* message i starts at text[i] */
static uint8_t expected[ALGORITHMS][LENGTHS][HASH_GIO_MAX_DIGEST];

static void prepare(void)
{
	char command[4096];
	int n, i;

	qt_pattern(text, sizeof text, 7);
	qt_save("text.bin", text, sizeof text);
	n = snprintf(command, sizeof command, "python3 -I -B -c 'import hashlib, sys\n"
		     "text = open(sys.argv[1], \"rb\").read()\n"
		     "with open(sys.argv[2], \"wb\") as out:\n"
		     "  for name in \"md5 sha1 sha224 sha256 sha384 sha512\".split():\n"
		     "    for i, n in enumerate(map(int, sys.argv[3:])):\n"
		     "      out.write(hashlib.new(name, text[i:i + n]).digest().ljust(64, b\"\\0\"))\n' '%s'", qt_path("text.bin"));
	n += snprintf(command + n, sizeof command - (size_t)n, " '%s'", qt_path("digests.bin"));
	for (i = 0; i < LENGTHS; i++)
		n += snprintf(command + n, sizeof command - (size_t)n, " %u", lengths[i]);
	if ((size_t)n >= sizeof command || system(command) != 0)
		qt_fatal("Python did not compute the digests");
	qt_load("digests.bin", 0, expected, sizeof expected);
}

struct request {
	unsigned algorithm, i;		/* of the length */
	unsigned status;
	unsigned long size;
	uint8_t data[MAX + HASH_GIO_MAX_DIGEST + 1];
};
static struct request r[MK_GIO_SLOTS];

static void start(int slot, unsigned algorithm, unsigned i)
{
	struct request *q = &r[slot];

	q->algorithm = algorithm;
	q->i = i;
	memcpy(q->data, text + i, lengths[i]);
	if (qt_fault("changed-message") && lengths[i])
		q->data[lengths[i] / 2] ^= 0x10;
	memset(q->data + lengths[i], 0xee, HASH_GIO_MAX_DIGEST + 1);
	if (mk_gio_start(0, slot, HASH_GIO_OP_DIGEST, algorithm, q->data, lengths[i] + digest_size[algorithm]))
		qt_fatal("the driver takes no request");
}

static unsigned finish(int slot)
{
	if (!QT_WAIT(mk_gio_done(0, slot, &r[slot].status, &r[slot].size), 2000))
		qt_fatal("a request is not completed");
	return r[slot].status;
}

/* The digest is right, the message is still there, and nothing else was written. */
static bool right(int slot)
{
	const struct request *q = &r[slot];
	unsigned n = lengths[q->i], size = digest_size[q->algorithm];

	return q->status == UDI_OK && q->size == n + size && !memcmp(q->data + n, expected[q->algorithm][q->i], size) &&
	       (qt_fault("changed-message") || !memcmp(q->data, text + q->i, n)) && q->data[n + size] == 0xee;
}

static bool digest(unsigned algorithm, unsigned i)
{
	start(0, algorithm, i);
	finish(0);
	return right(0);
}

static uint32_t reg(const struct chip *c, unsigned offset)
{
	return (uint32_t)qt_read(c->base + offset, 4, QT_LITTLE);
}

/* ---- all algorithms ----------------------------------------------------------------- */

static void vectors(void)
{
	/* FIPS 180-4's example and RFC 1321's, so that the test does not rely on
	 * Python alone. */
	static const uint8_t sha256[] = { 0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea }, md5[] = { 0x90, 0x01, 0x50, 0x98 };
	uint8_t data[3 + 32] = "abc";

	qt_check(mk_gio(0, HASH_GIO_OP_DIGEST, HASH_GIO_SHA256, data, 3 + 32, 1000) == UDI_OK && !memcmp(data, "abc", 3) &&
		 !memcmp(data + 3, sha256, sizeof sha256), "SHA-256 of \"abc\" is as in the standard");
	qt_check(mk_gio(0, HASH_GIO_OP_DIGEST, HASH_GIO_MD5, data, 3 + 16, 1000) == UDI_OK &&
		 !memcmp(data + 3, md5, sizeof md5), "so is MD5");
}

static void refused(const struct chip *c)
{
	static uint8_t data[MAX + 65];
	unsigned long before = qt_interrupts(NULL);
	unsigned a;

	for (a = c->algorithms; a <= ALGORITHMS; a++)
		qt_check(mk_gio(0, HASH_GIO_OP_DIGEST, a, data, 100, 1000) == UDI_STAT_NOT_SUPPORTED,
			 "algorithm %u is not supported", a);
	qt_check(mk_gio(0, UDI_GIO_OP_READ, 0, data, 100, 1000) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(0, HASH_GIO_OP_DIGEST + 1, 0, data, 100, 1000) == UDI_STAT_NOT_SUPPORTED, "nor are other operations");
	qt_check(mk_gio(0, HASH_GIO_OP_DIGEST, HASH_GIO_SHA256, data, 31, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HASH_GIO_OP_DIGEST, HASH_GIO_SHA256, NULL, 0, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HASH_GIO_OP_DIGEST, HASH_GIO_SHA256, data, MAX + 33, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HASH_GIO_OP_DIGEST, 1ul << 32 | HASH_GIO_SHA256, data, 100, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, HASH_GIO_OP_INFO, 0, data, 15, 1000) == UDI_STAT_NOT_UNDERSTOOD, "wrong sizes are refused");
	qt_check(qt_interrupts(NULL) == before, "all without the engine");
}

/* How many of three places of the long message i can be found in DMA memory. */
static unsigned in_memory(unsigned i)
{
	const struct qt_board *b = qt_case->board;
	const uint8_t *dma = qt_ram(b->dma_base ? b->dma_base : b->ram_base + 16 * MIB, 256 * KIB);

	return !!memmem(dma, 256 * KIB, text + i, 16) + !!memmem(dma, 256 * KIB, text + i + 30000, 16) +
	       !!memmem(dma, 256 * KIB, text + i + MAX - 16, 16);
}

/* Entries of the list from which the engine collected a message of size bytes,
 * or 0 if it is not a proper list. The driver keeps it until it answers. */
static unsigned pieces(const struct chip *c, uint32_t size)
{
	const uint8_t *e = qt_ram(qt_case->board->ram_base | reg(c, 0x20), 32 * 8);
	uint32_t length, sum = 0;
	unsigned n = 0;

	do {
		length = (uint32_t)e[0] | (uint32_t)e[1] << 8 | (uint32_t)e[2] << 16 | (uint32_t)e[3] << 24;
		sum += length & 0x7fffffff;
		e += 8;
	} while (++n < 32 && !(length >> 31));
	return length >> 31 && sum == size ? n : 0;
}

static void all(const struct chip *c)
{
	static const uint32_t commands[] = { 0x204, 0x228, 0x248, 0x258, 0x668, 0x268 };
	uint8_t info[HASH_GIO_INFO_SIZE];
	unsigned long before;
	unsigned a, i, ok, n, served, busy;

	qt_check(qt_bound("aspeed_hace") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == MAX, "the driver and its client are bound");
	qt_check(mk_gio(0, HASH_GIO_OP_INFO, 0, info, sizeof info, 1000) == UDI_OK && info[4] == (1u << c->algorithms) - 1 &&
		 !info[5] && !info[8] && !info[9] && info[10] == 1, "it offers %u algorithms and 64 KiB", c->algorithms);
	vectors();
	for (a = 0; a < c->algorithms; a++) {
		before = qt_interrupts("hace");
		for (i = ok = 0; i < LENGTHS; i++)
			if (digest(a, i))
				ok++;
			else
				qt_log("%s of %u bytes is wrong, status %u", names[a], lengths[i], r[0].status);
		qt_check(ok == LENGTHS, "%s: %u of %d messages have the digest that Python computes", names[a], ok, LENGTHS);
		qt_check(qt_interrupts("hace") - before == LENGTHS - 1, "with an interrupt for each that is not empty");
		qt_check(reg(c, 0x30) == (commands[a] | (c->list ? 0x40000u : 0)) && reg(c, 0x2c) == MAX,
			 "its command is 0x%x", reg(c, 0x30));
	}

	qt_hold_interrupts(true);
	start(0, HASH_GIO_SHA1, LENGTHS - 1);
	qt_run(1000);
	ok = in_memory(LENGTHS - 1);
	n = c->list ? pieces(c, MAX) : 0;
	qt_hold_interrupts(false);
	finish(0);
	qt_check(ok == 3 && right(0) && !in_memory(LENGTHS - 1), "a message is in the driver's memory only until it is answered");
	if (c->list)	/* 3584 bytes, 15 pages, and the rest */
		qt_check(n == 17, "the engine collected it from %u pieces", n);

	refused(c);

	/* One is served and eight wait. Three are too many. */
	for (i = 0; i < MK_GIO_SLOTS; i++)
		start((int)i, i % c->algorithms, LENGTHS - 1 - i);
	for (i = served = busy = 0; i < MK_GIO_SLOTS; i++) {
		finish((int)i);
		served += right((int)i);
		busy += r[i].status == UDI_STAT_BUSY;
	}
	qt_check(served + busy == MK_GIO_SLOTS && served >= 1 + HASH_GIO_QUEUE,
		 "of %d requests at once %u get their own digest and %u are refused", MK_GIO_SLOTS, served, busy);
	qt_check(!(reg(c, 0x1c) & 0x200) && !qt_unclaimed(), "no interrupt is pending");
	qt_unbind("aspeed_hace");
}

static void ast2400(void) { all(&c2400); }
static void ast2500(void) { all(&c2500); }
static void ast2600(void) { all(&c2600); }
static void ast1030(void) { all(&c1030); }

/* ---- errors, injected or caused by the test ------------------------------------------- */

static unsigned ms_since(uint64_t since) { return (unsigned)((qt_now() - since) / 1000000); }

static void errors(const struct chip *c)
{
	const unsigned last = c->algorithms - 1;
	unsigned i, ok;
	uint64_t since;

	/* The interrupt does not come, but the engine is ready. */
	qt_hold_interrupts(true);
	since = qt_now();
	qt_check(digest(last, 15) && ms_since(since) >= 19 && ms_since(since) <= 25,
		 "without an interrupt the digest comes after %u ms", ms_since(since));
	/* It has to wait until a late interrupt can no longer count for it. */
	since = qt_now();
	qt_check(digest(0, 16) && ms_since(since) >= 35 && ms_since(since) <= 45, "the next one after %u ms", ms_since(since));
	qt_hold_interrupts(false);
	qt_run(50000);
	since = qt_now();
	qt_check(digest(last, 17) && ms_since(since) < 2, "with interrupts it takes %u ms again", ms_since(since));

	/* It says that it is ready while it is still busy, for one look. */
	qt_hold_interrupts(true);
	qt_inject("hace", 0, 0x1c, 0x201, 1);
	since = qt_now();
	qt_check(digest(last, 18) && !qt_injections_left() && ms_since(since) >= 39 && ms_since(since) <= 45,
		 "ready but still busy, it gives the digest after %u ms", ms_since(since));
	qt_hold_interrupts(false);
	qt_run(50000);

	/* The engine never says that it is ready, nor that it is busy. */
	qt_hold_interrupts(true);
	qt_inject("hace", 0, 0x1c, 0, 25);
	since = qt_now();
	start(0, last, 15);
	start(1, 0, 3);
	finish(0);
	qt_check(r[0].status == UDI_STAT_TIMEOUT && !qt_injections_left() && ms_since(since) >= 480 && ms_since(since) <= 520,
		 "a request without an answer ends after %u ms with status %u", ms_since(since), r[0].status);
	qt_check(r[0].data[lengths[15]] == 0xee, "and without a digest");
	qt_hold_interrupts(false);
	finish(1);
	qt_check(right(1), "the one behind it is served");
	qt_run(50000);

	/* It is busy, for longer than the driver waits. */
	qt_hold_interrupts(true);
	qt_inject("hace", 0, 0x1c, 1, 40);
	for (i = 0; i < 4; i++)
		start((int)i, 1, 10 + i);
	finish(0);
	qt_check(r[0].status == UDI_STAT_TIMEOUT && qt_injections_left() == 15, "a busy engine gives status %u", r[0].status);
	for (i = 1, ok = 0; i < 4; i++)
		ok += finish((int)i) == UDI_STAT_NOT_RESPONDING;
	start(0, 1, 5);
	ok += finish(0) == UDI_STAT_NOT_RESPONDING;
	qt_check(ok == 4 && qt_injections_left() >= 14, "requests behind it and new ones are refused at once");
	qt_check(digest(1, 0), "an empty message needs no engine");
	qt_check(QT_WAIT(!qt_injections_left(), 1000), "the driver looks at it again");
	qt_hold_interrupts(false);
	qt_run(50000);
	qt_check(digest(last, 20) && digest(0, 21), "and uses it when it is ready");

	/* The interrupt of another device on the line. */
	qt_check(!qt_unclaimed(), "every interrupt was the engine's");
	qt_inject("hace", 0, 0x1c, 0, 1);
	start(0, last, 22);
	finish(0);
	qt_check(right(0) && qt_unclaimed() == 1, "one without the status bit is left to others");
	qt_run(50000);

	/* Unbind with one request in the engine and three behind it. */
	qt_hold_interrupts(true);
	for (i = 0; i < 4; i++)
		start((int)i, last, 20 + i);
	qt_run(1000);
	qt_check(!mk_gio_done(0, 0, &r[0].status, NULL), "requests are outstanding");
	qt_unbind_start("aspeed_hace");
	qt_check(QT_WAIT(qt_unbound(), 200), "the driver is unbound");
	for (i = ok = 0; i < 4; i++)
		ok += mk_gio_done(0, (int)i, &r[i].status, NULL) && r[i].status == UDI_STAT_TERMINATED;
	qt_check(ok == 4, "all four requests came back as terminated");
	qt_hold_interrupts(false);
	qt_check(!qt_dma_in_use() && !(reg(c, 0x1c) & 0x200), "no memory is in use and nothing is pending");

	/* In reset it does not keep what is written. */
	qt_inject("hace", 0, 0x20, 0, 2);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "an engine in reset is refused");
	qt_inject("hace", 0, 0x1c, 0xffffffff, 25);
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 0, "so is one that is not there or always busy");
	/* The firmware has left a finished request and one that still runs. */
	qt_write(c->base + 0x20, 4, QT_LITTLE, qt_case->board->ram_base);
	qt_write(c->base + 0x24, 4, QT_LITTLE, qt_case->board->ram_base + 4096);
	qt_write(c->base + 0x2c, 4, QT_LITTLE, 64);
	qt_write(c->base + 0x30, 4, QT_LITTLE, 0x258);
	qt_check(reg(c, 0x1c) & 0x200, "an interrupt is pending before the driver comes");
	qt_inject("hace", 0, 0x1c, 1, 10);
	since = qt_now();
	qt_rescan();
	qt_check(!qt_injections_left() && mk_gio_units() == 1 && ms_since(since) >= 190, "the driver waits for %u ms and is bound",
		 ms_since(since));
	qt_check(digest(last, 23) && digest(0, 1), "it works");

	/* Unbind while the engine is stuck, and let it come back in time. */
	qt_hold_interrupts(true);
	qt_inject("hace", 0, 0x1c, 1, 30);
	start(0, 0, 15);
	finish(0);
	qt_unbind_start("aspeed_hace");
	qt_run(50000);
	qt_check(!qt_unbound() && qt_dma_in_use(), "the driver keeps its memory while the engine is busy");
	qt_check(QT_WAIT(qt_unbound(), 400) && !qt_dma_in_use() && !qt_injections_left(), "and frees it afterwards");
	qt_hold_interrupts(false);
}

static void errors_2500(void) { errors(&c2500); }
static void errors_2600(void) { errors(&c2600); }

/* ---- memory that the engine does not reach --------------------------------------------------- */

static void unreachable(void)
{
	qt_check(mk_gio_units() == 0 && !qt_dma_in_use(), "memory out of the engine's reach is refused");
}

static void lost(void)
{
	qt_check(mk_gio_units() == 1, "the driver is bound");
	start(0, 3, 15);
	qt_check(finish(0) == UDI_STAT_HW_PROBLEM && r[0].data[lengths[15]] == 0xee, "a digest that does not arrive is an error: %u",
		 r[0].status);
	start(0, 3, 23);
	qt_check(finish(0) == UDI_STAT_HW_PROBLEM, "each time");
}

const struct qt_case qt_cases[] = {
	{ .name = "ast2400", .board = &palmetto, .devices = QT_DEVICES(&hace2400), .prepare = prepare, .run = ast2400 },
	{ .name = "ast2500", .board = &evb2500, .devices = QT_DEVICES(&hace2500), .prepare = prepare, .run = ast2500 },
	{ .name = "ast2600", .board = &evb2600, .devices = QT_DEVICES(&hace2600), .prepare = prepare, .run = ast2600 },
	{ .name = "ast1030", .board = &evb1030, .devices = QT_DEVICES(&hace1030), .prepare = prepare, .run = ast1030 },
	{ .name = "errors-old", .board = &evb2500, .devices = QT_DEVICES(&hace2500), .prepare = prepare, .run = errors_2500 },
	{ .name = "errors-new", .board = &evb2600, .devices = QT_DEVICES(&hace2600), .prepare = prepare, .run = errors_2600 },
	{ .name = "unreachable", .board = &outside, .devices = QT_DEVICES(&hace2400), .run = unreachable },
	{ .name = "elsewhere", .board = &elsewhere, .devices = QT_DEVICES(&hace2500), .prepare = prepare, .run = lost },
	{0}
};
