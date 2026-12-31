/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sifive_pdma. Its window is a part of the L2 cache that serves as memory.
 * The test reads and writes that memory itself. */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "../udi_sifive_pdma/pdma_gio.h"
#include "sifive.h"
#include "mk_gio.h"

#define CONTROL		0x000
#define CONFIG		0x004
#define BYTES		0x008
#define DST		0x010
#define SRC		0x018
#define LEFT		0x108
#define CLAIM		0x1u
#define RUN		0x2u
#define IES		0xc000u
#define DONE		0x40000000u
#define ERROR		0x80000000u

#define WINDOW		0x10000		/* the test looks at BEHIND more */
#define BEHIND		0x1000
#define CHANNELS	4

#define IRQS(n)	{ QT_LINE(n), QT_LINE(n + 1), QT_LINE(n + 2), QT_LINE(n + 3), \
		  QT_LINE(n + 4), QT_LINE(n + 5), QT_LINE(n + 6), QT_LINE(n + 7) }
#define FOUR(n)	{ QT_LINE(n), QT_LINE(n + 1), QT_LINE(n + 2), QT_LINE(n + 3) }
#define PDMA(name_, chip, base_, size_, window, wsize, irqs_) { \
	.name = name_, .compatible = { chip, "sifive,pdma0" }, \
	.regs = { { .base = base_, .size = size_, .widths = 4 | 8 }, { .base = window, .size = wsize } }, .irqs = irqs_ }
const struct qt_device
pdma_u = PDMA("pdma", "sifive,fu540-c000-pdma", FU540_PDMA, 0x8000, FU540_L2LIM, WINDOW, IRQS(23)),
pdma_icicle = PDMA("pdma", "microchip,mpfs-pdma", MPFS_PDMA, 0x8000, MPFS_L2LIM, WINDOW, IRQS(5)),
pdma_cut = PDMA("cut", "sifive,fu540-c000-pdma", FU540_PDMA, 0x3000, FU540_L2LIM, WINDOW, IRQS(23)),
pdma_deaf = PDMA("deaf", "sifive,fu540-c000-pdma", FU540_PDMA, 0x8000, FU540_L2LIM, WINDOW, FOUR(23)),
pdma_blind = PDMA("blind", "sifive,fu540-c000-pdma", FU540_PDMA, 0x8000, 0, 0, IRQS(23));

static uint8_t want[WINDOW + BEHIND];		/* what the memory should have */

static uint32_t channel(int n, unsigned offset)
{
	return REG((unsigned)n * 0x1000 + offset);
}

/* The memory has what it should, behind the window too. */
static bool memory_right(void)
{
	uint64_t base = DEVICE->regs[1].base, v;
	unsigned i, k;

	for (i = 0; i < sizeof want; i += 8) {
		v = qt_read(base + i, 8, QT_LITTLE);
		for (k = 0; k < 8; k++)
			if ((uint8_t)(v >> 8 * k) != want[i + k]) {
				qt_log("byte %x is %02x, not %02x", i + k, (uint8_t)(v >> 8 * k), want[i + k]);
				return false;
			}
	}
	return true;
}

static void fill_memory(uint32_t seed)
{
	uint64_t base = DEVICE->regs[1].base, v;
	unsigned i, k;

	qt_pattern(want, sizeof want, seed);
	for (i = 0; i < sizeof want; i += 8) {
		for (k = 0, v = 0; k < 8; k++)
			v |= (uint64_t)want[i + k] << 8 * k;
		qt_write(base + i, 8, QT_LITTLE, v);
	}
}

static unsigned put(int n, uint32_t at, void *data, unsigned size)
{
	return mk_gio(n, UDI_GIO_OP_WRITE, at, data, size, 5000);
}

static unsigned get(int n, uint32_t at, void *data, unsigned size)
{
	return mk_gio(n, UDI_GIO_OP_READ, at, data, size, 5000);
}

static void ready(void)
{
	if (qt_bound("sfpdma") != 1 || mk_gio_units() != CHANNELS)
		qt_fatal("the driver or its clients are not bound");
	qt_check(true, "the driver and a client of each channel are bound");
}

void pdma_copy(void)
{
	static const struct { uint32_t at, size; } part[] = {
		{ 0, 1 }, { 64, 64 }, { 0x101, 3 }, { 0x13f, 2 }, { 0x1000, 4096 }, { 0x2fff, 4097 }, { 0x4004, 20 },
		{ 0x5021, 9999 }, { WINDOW - 1, 1 }, { 0x8010, 20000 }, { 0, WINDOW },
	};
	static uint8_t data[WINDOW], mine[CHANNELS][3][5000];
	unsigned i, k, st, good = 0;
	unsigned long before;
	int n;

	ready();
	fill_memory(1);
	qt_check(memory_right(), "the memory works");
	for (n = 0; n < CHANNELS; n++)
		for (i = 0; i < sizeof part / sizeof *part; i++) {
			memset(data, 0, part[i].size);
			good += get(n, part[i].at, data, part[i].size) == UDI_OK &&
				!memcmp(data, want + part[i].at, part[i].size);
		}
	qt_check(good == CHANNELS * i, "%u of %u reads of 1 to %u bytes are right", good, CHANNELS * i, WINDOW);
	qt_check(memory_right(), "and change nothing");
	/* The last one covers all others, so look before and after it. */
	for (n = 0, good = 0; n < CHANNELS; n++)
		for (i = 0; i < sizeof part / sizeof *part; i++) {
			qt_pattern(data, part[i].size, 100u + i + 20u * (unsigned)n);
			memcpy(want + part[i].at, data, part[i].size);
			if (qt_fault("changed-memory") && n == 2 && i == 7)
				want[0x5021 + 5000] ^= 4;
			good += put(n, part[i].at, data, part[i].size) == UDI_OK;
			if (i == 9 || i == 10)
				good += memory_right();
		}
	qt_check(good == CHANNELS * (i + 2), "%u writes are right, and nothing else changes", CHANNELS * i);

	/* The engine sees accesses of 64 bytes where that is possible. */
	put(3, 0, data, 4096);
	st = channel(3, CONFIG);
	put(3, 4, data, 4);
	qt_check(st == 0x66000000 && channel(3, CONFIG) == 0x22000000, "accesses of 64 bytes, and of 4");
	memcpy(want, data, 4096);
	memcpy(want + 4, data, 4);

	/* All channels at the same time. */
	before = qt_interrupts(NULL);
	for (k = 0; k < 3; k++)
		for (n = 0; n < CHANNELS; n++) {
			uint32_t at = 0x4000u * (unsigned)n + 0x1400 * k + (unsigned)n;

			qt_pattern(mine[n][k], 5000, 500 + 10 * k + (unsigned)n);
			memcpy(want + at, mine[n][k], 5000);
			if (mk_gio_start(n, (int)k, UDI_GIO_OP_WRITE, at, mine[n][k], 5000))
				qt_fatal("no request");
		}
	for (k = 0, good = 0; k < 3; k++)
		for (n = 0; n < CHANNELS; n++)
			good += QT_WAIT(mk_gio_done(n, (int)k, &st, NULL), 100) && st == UDI_OK;
	before = qt_interrupts(NULL) - before;
	qt_check(good == 12 && memory_right(), "%u of 12 writes on 4 channels at the same time", good);
	/* 5000 bytes at offset 0 take 3 parts, and 4 from an odd address. */
	qt_check(before == 3 * (3 + 4 + 4 + 4), "an interrupt for each of their %lu parts", before);

	qt_unbind("sfpdma");
	for (n = 0, good = 0; n < CHANNELS; n++)
		good += channel(n, CONTROL) == 0;
	qt_check(good == CHANNELS, "after unbind no channel is claimed");
}

static void recovers(void)
{
	qt_inject(DEVICE->name, 0, CONTROL, 0, 0);
}

void pdma_errors(void)
{
	uint8_t b[256];
	unsigned st, i, good;
	unsigned long before;
	uint64_t start;
	int n;

	ready();
	fill_memory(2);
	qt_check(put(0, WINDOW - 1, b, 2) == UDI_STAT_NOT_UNDERSTOOD && get(1, WINDOW + 1, b, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 get(2, 0xffffffff, b, 2) == UDI_STAT_NOT_UNDERSTOOD, "nothing outside the window");
	qt_check(mk_gio(3, UDI_GIO_OP_READ, 1ul << 32, b, 1, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(3, UDI_GIO_OP_CUSTOM, 0, NULL, 0, 100) == UDI_STAT_NOT_SUPPORTED, "nor beyond 4 GiB, and no other operation");
	qt_check(put(0, WINDOW, NULL, 0) == UDI_OK && !qt_interrupts(NULL) && memory_right(), "no bytes, no transfer");

	/* Errors that the registers report. The interrupt needs its enable bit. */
	qt_inject("pdma", 0, CONTROL, ERROR | IES | CLAIM, ~0u);
	st = get(0, 0, b, 64);
	recovers();
	qt_check(st == UDI_STAT_HW_PROBLEM, "an error on the bus: status %u", st);
	qt_inject("pdma", 0, 0x1000 + LEFT, 5, 1);
	st = get(1, 0, b, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "an end with 5 bytes left: status %u", st);
	qt_inject("pdma", 0, 0x2000 + BYTES, 32, 1);
	st = get(2, 0, b, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left() && !(channel(2, CONTROL) & (RUN | DONE)),
		 "a length that it does not take: status %u", st);

	/* A real error interrupt: the model wants equal sizes. */
	before = qt_interrupts(NULL);
	POKE(0x1000 + CONTROL, 0);
	POKE(0x1000 + CONTROL, CLAIM);
	POKE(0x1000 + CONFIG, 0x65000000);
	POKE(0x1000 + BYTES, 64);
	POKE(0x1000 + CONTROL, CLAIM | RUN | IES);
	qt_run(1000);
	qt_check(qt_interrupts(NULL) == before + 1 && channel(1, CONTROL) == (ERROR | CLAIM),
		 "an error that nobody asked for is claimed once and silenced");
	qt_check(get(1, 256, b, 256) == UDI_OK && !memcmp(b, want + 256, 256), "and the channel works afterwards");

	/* Lost interrupts, and one of somebody else. */
	qt_hold_interrupts(true);
	start = qt_now();
	qt_check(get(3, 0x1000, b, 256) == UDI_OK && !memcmp(b, want + 0x1000, 256) && qt_now() - start >= 1000000000,
		 "without an interrupt it takes %u ms", (unsigned)((qt_now() - start) / 1000000));
	mk_gio_start(0, 0, UDI_GIO_OP_READ, 512, b, 64);
	for (i = 0; i < 100; i++)
		qt_poll();
	qt_check(!qt_unclaimed(), "so far each interrupt was claimed");
	qt_inject("pdma", 0, CONTROL, CLAIM, 1);
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(mk_gio_done(0, 0, &st, NULL), 100) && st == UDI_OK && qt_unclaimed() == 1 && !qt_injections_left(),
		 "an interrupt that is not ours is not claimed");

	/* A transfer that does not end. */
	qt_hold_interrupts(true);
	qt_inject("pdma", 0, CONTROL, CLAIM | RUN | IES, ~0u);
	st = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_TIMEOUT && get(0, 0, b, 64) == UDI_STAT_HW_PROBLEM && get(1, 0, b, 1) == UDI_OK,
		 "one that does not end: status %u, only its channel is stuck", st);
	recovers();
	qt_run(1100000);
	qt_check(get(0, 512, b, 256) == UDI_OK && !memcmp(b, want + 512, 256), "it works again when it has ended");
	qt_inject("pdma", 0, CONTROL, 0xffffffff, ~0u);
	st = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_NOT_RESPONDING, "one that is gone: status %u", st);
	recovers();
	qt_run(1100000);
	qt_check(memory_right(), "none of this changed the memory");

	/* Unbind with requests in all channels, one of them slow to end. */
	qt_inject("pdma", 0, CONTROL, CLAIM | RUN | IES, ~0u);
	for (n = 0; n < CHANNELS; n++)
		for (i = 0; i < MK_GIO_SLOTS; i++)
			mk_gio_start(n, (int)i, UDI_GIO_OP_READ, 0, b, 64);
	qt_run(100);
	qt_after(1500000, recovers);
	start = qt_now();
	qt_unbind("sfpdma");
	for (n = 0, good = 0; n < CHANNELS; n++)
		for (i = 0; i < MK_GIO_SLOTS; i++)
			good += mk_gio_done(n, (int)i, &st, NULL) && (st == UDI_STAT_TERMINATED || st == UDI_STAT_BUSY);
	qt_check(good == CHANNELS * MK_GIO_SLOTS && qt_now() - start > 1500000000 && qt_now() - start < 3100000000,
		 "unbind ends %u of %u requests, and waits for the channel", good, CHANNELS * MK_GIO_SLOTS);
	qt_hold_interrupts(false);

	qt_inject("pdma", 0, CONTROL, CLAIM | RUN, 1);
	qt_rescan();
	qt_check(!qt_bound("sfpdma") && !qt_injections_left(), "a channel in use by somebody else: not bound");
	POKE(0x3000, 0);
	POKE(0x3000, CLAIM);
	qt_inject("pdma", 0, 0x3000, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("sfpdma") && !qt_injections_left() && channel(3, CONTROL) == CLAIM, "nor is one that reads as ones, or changed");
	qt_rescan();
	ready();
	qt_check(get(0, 512, b, 256) == UDI_OK && !memcmp(b, want + 512, 256), "bound again, it works");
}

/* Boards described wrongly. */
void pdma_choice(void)
{
	uint8_t b[64];

	ready();
	qt_check(!strcmp(DEVICE->name, "cut"), "too few registers, 4 interrupts and no memory are refused");
	fill_memory(3);
	qt_check(get(3, 99, b, 64) == UDI_OK && !memcmp(b, want + 99, 64), "the right one works");
}
