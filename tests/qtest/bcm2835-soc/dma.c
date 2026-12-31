/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_bcm2835_dma. Its window is a part of the RAM, which the test reads and
 * writes itself. In the model a transfer ends at once, inside the write that
 * starts it. */
#include <string.h>
#include "soc.h"
#include "../udi_bcm2835_dma/dma_gio.h"
#include "mk_gio.h"

#define CS		0x00
#define BLOCK		0x04
#define SRC		0x0c
#define DST		0x10
#define LENGTH		0x14
#define ACTIVE		0x1u
#define END		0x2u
#define INT		0x4u
#define ERROR		0x100u
#define INT_STATUS	0xfe0
#define ENABLE		0xff0

#define RAM		0x00400000	/* outside the host's DMA memory */
#define BUS		0xc0000000u
#define WINDOW		0x10000
#define AROUND		0x1000		/* the test looks at this much more on both sides */
#define PART		4032

#define DMA_AT(name_, base_, size_, mask, window, wsize, ...) { .name = name_, .compatible = { "brcm,bcm2835-dma" }, \
	.regs = { { .base = (base_) + DMA, .size = size_, .widths = 4 } }, .irqs = { __VA_ARGS__ }, \
	.attrs = { QT_U32("bcm2835_dma_channels", mask), QT_U32("bcm2835_dma_window", window), \
		   QT_U32("bcm2835_dma_window_size", wsize) } }
#define LINES		QT_LINE(0), QT_LINE(1), QT_LINE(2), QT_LINE(3)
const struct qt_device
dma_old = DMA_AT("dma", OLD, 0xf00, 0xf, BUS + RAM, WINDOW, LINES),
dma_new = DMA_AT("dma", NEW, 0xf00, 0xf, BUS + RAM, WINDOW, LINES),
/* The channels that the firmware of a Raspberry Pi leaves. Here 0 and 2 have
 * an interrupt. The window is the system timer, as the bus has it. */
dma_two = DMA_AT("dma", NEW, 0xf00, 0x7f35, 0x7e000000 + SYSTIMER, 0x1c, LINES),
dma_none = DMA_AT("none", NEW, 0xf00, 0x7f30, BUS + RAM, WINDOW, LINES),
dma_short = DMA_AT("short", NEW, 0x200, 0xc, BUS + RAM, WINDOW, LINES),
dma_deaf = DMA_AT("deaf", NEW, 0xf00, 0xf, BUS + RAM, WINDOW, { .kind = QT_IRQ_NONE }),
dma_blind = DMA_AT("blind", NEW, 0xf00, 0xf, 0, 0, LINES),
dma_odd = DMA_AT("odd", NEW, 0xf00, 0xf, BUS + RAM + 2, WINDOW, LINES),
dma_long = DMA_AT("long", NEW, 0xf00, 0xf, 0xffff0000, 0x10004, LINES);

static uint8_t want[AROUND + WINDOW + AROUND];	/* what the RAM should have */

static uint32_t channel(int n, unsigned offset)
{
	return REG((unsigned)n * 0x100 + offset);
}

static bool memory_right(void)
{
	const uint8_t *ram = qt_ram(RAM - AROUND, sizeof want);
	unsigned i;

	if (!memcmp(ram, want, sizeof want))
		return true;
	for (i = 0; ram[i] == want[i]; i++)
		;
	qt_log("the byte at %d of the window is %02x, not %02x", (int)i - AROUND, ram[i], want[i]);
	return false;
}

static void fill_memory(uint32_t seed)
{
	qt_pattern(want, sizeof want, seed);
	memcpy(qt_ram(RAM - AROUND, sizeof want), want, sizeof want);
}

static unsigned put(int n, uint32_t at, void *data, unsigned size)
{
	return mk_gio(n, UDI_GIO_OP_WRITE, at, data, size, 5000);
}

static unsigned get(int n, uint32_t at, void *data, unsigned size)
{
	return mk_gio(n, UDI_GIO_OP_READ, at, data, size, 5000);
}

/* Read, and see whether it is right. */
static bool good_read(int n, uint32_t at, unsigned size)
{
	static uint8_t data[WINDOW];

	memset(data, 0x5a, size);
	return get(n, at, data, size) == UDI_OK && !memcmp(data, want + AROUND + at, size);
}

static void ready(int channels)
{
	if (qt_bound("bcm2835_dma") != 1 || mk_gio_units() != channels)
		qt_fatal("the driver or its %d clients are not bound", channels);
	qt_check(true, "the driver and a client of each of %d channels are bound", channels);
}

void dma_copy(void)
{
	static const struct { uint32_t at, size; } part[] = {
		{ 0, 4 }, { 4, 64 }, { 0x1000, PART }, { 0x2ffc, PART + 4 }, { 0x4010, 20 }, { 0x5020, 10000 },
		{ WINDOW - 4, 4 }, { 0x8010, 20000 }, { 0, WINDOW },
	};
	static uint8_t data[WINDOW], mine[4][3][5000];
	unsigned i, k, st, good = 0;
	unsigned long before;
	int n;

	ready(4);
	qt_check(mk_gio_size(0) == WINDOW && mk_gio_size(3) == WINDOW, "the window has %u bytes", WINDOW);
	fill_memory(1);
	for (n = 0; n < 4; n++)
		for (i = 0; i < sizeof part / sizeof *part; i++)
			good += good_read(n, part[i].at, part[i].size);
	qt_check(good == 4 * i, "%u of %u reads of 4 to %u bytes are right", good, 4 * i, WINDOW);
	if (good != 4 * i)
		qt_fatal("the rest would wait for them");
	qt_check(memory_right(), "and change nothing");
	/* The last one covers all others, so look before and after it. */
	for (n = 0, good = 0; n < 4; n++)
		for (i = 0; i < sizeof part / sizeof *part; i++) {
			qt_pattern(data, part[i].size, 100u + i + 20u * (unsigned)n);
			memcpy(want + AROUND + part[i].at, data, part[i].size);
			if (qt_fault("changed-memory") && n == 2 && i == 7)
				want[AROUND + 0x5020 + 5000] ^= 4;
			good += put(n, part[i].at, data, part[i].size) == UDI_OK;
			if (i == 7 || i == 8)
				good += memory_right();
		}
	qt_check(good == 4 * (i + 2), "%u writes are right, and nothing else changes", 4 * i);

	/* What the channel saw. After a transfer the model's addresses are behind it. */
	put(3, 8, data, 24);
	memcpy(want + AROUND + 8, data, 24);
	qt_check(channel(3, DST) == BUS + RAM + 32 && !channel(3, LENGTH) && !(channel(3, CS) & (ACTIVE | INT)) &&
		 !REG(INT_STATUS), "it used the bus address %x, and no interrupt is left", channel(3, DST) - 24);

	/* All channels at the same time. */
	before = qt_interrupts(NULL);
	for (k = 0; k < 3; k++)
		for (n = 0; n < 4; n++) {
			uint32_t at = 0x4000u * (unsigned)n + 0x1400 * k + 4 * (unsigned)n;

			qt_pattern(mine[n][k], 5000, 500 + 10 * k + (unsigned)n);
			memcpy(want + AROUND + at, mine[n][k], 5000);
			if (mk_gio_start(n, (int)k, UDI_GIO_OP_WRITE, at, mine[n][k], 5000))
				qt_fatal("no request");
		}
	for (k = 0, good = 0; k < 3; k++)
		for (n = 0; n < 4; n++)
			good += QT_WAIT(mk_gio_done(n, (int)k, &st, NULL), 100) && st == UDI_OK;
	before = qt_interrupts(NULL) - before;
	qt_check(good == 12 && memory_right(), "%u of 12 writes on 4 channels at the same time", good);
	qt_check(before == 12 * 2, "an interrupt for each of their %lu parts", before);

	qt_unbind("bcm2835_dma");
	for (n = 0, good = 0; n < 4; n++)
		good += !(channel(n, CS) & (ACTIVE | INT));
	qt_check(good == 4 && REG(ENABLE) == 0xffff, "after unbind all are idle, and the enable register is as it was");
}

/* The registers of the timer, through its address on the bus */
void dma_peripheral(void)
{
	uint8_t b[0x1c];
	uint32_t before;

	ready(2);
	POKE(0x100 + BLOCK, 0x1234560);
	qt_write(NEW + SYSTIMER + 0x0c, 4, QT_LITTLE, 0x89abcdef);
	before = (uint32_t)qt_read(NEW + SYSTIMER + 4, 4, QT_LITTLE);
	qt_check(get(1, 0, b, sizeof b) == UDI_OK && word(b, 1) - before < 10 && word(b, 3) == 0x89abcdef,
		 "a transfer from the registers of the system timer: %u us", word(b, 1));
	set_word(b, 0, 0x12345678);
	qt_check(put(0, 0x14, b, 4) == UDI_OK && qt_read(NEW + SYSTIMER + 0x14, 4, QT_LITTLE) == 0x12345678, "and to one");
	qt_check(channel(0, DST) == 0x7e003018 && channel(2, SRC) == 0x7e00301c && !channel(1, SRC) && channel(1, BLOCK) == 0x1234560 &&
		 !channel(3, SRC), "channels 0 and 2 did it, and 1 and 3 were not touched");
	qt_check(qt_interrupts(NULL) == 2, "with an interrupt each");
	qt_unbind("bcm2835_dma");
	qt_check(channel(1, BLOCK) == 0x1234560, "nor were they at unbind");
}

static void recovers(void)
{
	qt_inject("dma", 0, CS, 0, 0);
}

void dma_errors(void)
{
	uint8_t b[256];
	unsigned st, i, good;
	uint64_t start;
	int n;

	ready(4);
	fill_memory(2);
	qt_check(put(0, WINDOW - 4, b, 8) == UDI_STAT_NOT_UNDERSTOOD && get(1, WINDOW + 4, b, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 get(2, 0xfffffffc, b, 8) == UDI_STAT_NOT_UNDERSTOOD, "nothing outside the window");
	qt_check(put(0, 0, b, 5) == UDI_STAT_NOT_UNDERSTOOD && put(0, 2, b, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 get(0, 1, b, 3) == UDI_STAT_NOT_UNDERSTOOD, "nothing but whole words");
	qt_check(mk_gio(3, UDI_GIO_OP_READ, 1ul << 32, b, 4, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(3, UDI_GIO_OP_CUSTOM, 0, NULL, 0, 100) == UDI_STAT_NOT_SUPPORTED, "nor beyond 4 GiB, and no other operation");
	qt_check(put(0, WINDOW, NULL, 0) == UDI_OK && !qt_interrupts(NULL) && memory_right(), "no bytes, no transfer");

	/* Errors that the registers report. The first read is the interrupt's. */
	qt_inject("dma", 0, CS, ERROR | END | INT, 2);
	st = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "an error on the bus: status %u", st);
	qt_inject("dma", 0, 0x100 + LENGTH, 8, 1);
	st = get(1, 0, b, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "an end with 8 bytes left: status %u", st);
	qt_check(good_read(0, 256, 256) && good_read(1, 512, 256), "and both channels work afterwards");

	/* Hardware may leave the active bit set after the end. Without a control
	 * block the channel is idle all the same. */
	qt_inject("dma", 0, CS, ACTIVE | END, 1);
	qt_inject_skip(1);
	start = qt_now();
	qt_check(good_read(0, 256, 256) && !qt_injections_left() && qt_now() - start < 1000000000, "an active bit that stays set is not a transfer");
	/* The end of a part whose control block is still there */
	qt_inject("dma", 0, CS, ACTIVE | END, 1);
	qt_inject_skip(1);
	qt_inject_also("dma", 0, BLOCK, 0x1000, 1);
	start = qt_now();
	qt_check(good_read(0, 512, 256) && !qt_injections_left() && qt_now() - start >= 1000000000, "with one it goes on, and the timer looks again");

	/* Lost interrupts, and one of somebody else. */
	qt_hold_interrupts(true);
	start = qt_now();
	qt_check(good_read(3, 0x1000, 256) && qt_now() - start >= 1000000000, "without an interrupt it takes %u ms",
		 (unsigned)((qt_now() - start) / 1000000));
	mk_gio_start(0, 0, UDI_GIO_OP_READ, 512, b, 64);
	for (i = 0; i < 100; i++)
		qt_poll();
	qt_check(!qt_unclaimed() && (channel(0, CS) & INT) && (REG(INT_STATUS) & 1), "an interrupt waits");
	qt_inject("dma", 0, CS, END, 1);
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(mk_gio_done(0, 0, &st, NULL), 100) && st == UDI_OK && qt_unclaimed() == 1 && !qt_injections_left(),
		 "one that is not ours is not claimed");
	qt_inject("dma", 0, CS, ONES, 1);
	qt_check(good_read(0, 0, 64) && qt_unclaimed() == 1 && !qt_injections_left(), "nor is one while the registers are gone");

	/* A transfer that does not end, on a channel that can be reset. */
	qt_hold_interrupts(true);
	qt_inject("dma", 0, CS, ACTIVE, 1);
	st = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_TIMEOUT && !qt_injections_left() && channel(0, CS) == 0 && !qt_line_level(0),
		 "one that does not end: status %u, and the channel was reset", st);
	qt_hold_interrupts(false);
	qt_check(good_read(0, 512, 256), "it works again");
	qt_check(memory_right(), "none of this changed the memory");

	/* Unbind with requests in all channels. */
	qt_hold_interrupts(true);
	for (n = 0; n < 4; n++)
		for (i = 0; i < MK_GIO_SLOTS; i++)
			mk_gio_start(n, (int)i, UDI_GIO_OP_READ, 0, b, 64);
	for (i = 0; i < 100; i++)
		qt_poll();
	start = qt_now();
	qt_unbind("bcm2835_dma");
	for (n = 0, good = 0; n < 4; n++)
		for (i = 0; i < MK_GIO_SLOTS; i++)
			good += mk_gio_done(n, (int)i, &st, NULL) && st == (i < DMA_GIO_QUEUE + 1 ? UDI_STAT_TERMINATED : UDI_STAT_BUSY);
	qt_check(good == 4 * MK_GIO_SLOTS && qt_now() - start < 100000000, "unbind ends %u of %u requests, without waiting", good,
		 4 * MK_GIO_SLOTS);
	for (n = 0, good = 0; n < 4; n++)
		good += channel(n, CS) == 0 && !qt_line_level((unsigned)n);
	qt_check(good == 4, "and stops the channels");
	qt_hold_interrupts(false);

	qt_inject("dma", 0, CS, ACTIVE, 1);
	qt_inject_also("dma", 0, BLOCK, 0x1000, 1);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_dma") && !qt_injections_left(), "a channel in use by somebody else: not bound");
	qt_inject("dma", 0, 0x300 + CS, ONES, 1);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_dma") && !qt_injections_left(), "nor is one that reads as ones");
	qt_inject("dma", 0, 0x200 + CS, ACTIVE, 1);
	qt_inject_skip(2);
	qt_rescan();
	qt_check(!qt_bound("bcm2835_dma") && !qt_injections_left(), "nor one that cannot be reset");
	qt_inject("dma", 0, CS, ACTIVE | END, 1);
	qt_rescan();
	qt_check(!qt_injections_left(), "one that is idle with the active bit set is taken");
	ready(4);
	qt_check(good_read(0, 512, 256), "bound again, it works");
}

void dma_choice(void)
{
	ready(4);
	fill_memory(3);
	qt_check(!strcmp(DEVICE->name, "none") && good_read(3, 96, 64),
		 "no channel, interrupt, register or window, and wrong windows, are refused. The right one works");
}

/* A channel that never stops would keep its page. The host would count that, so
 * here it stops at last. */
void dma_dead(void)
{
	uint8_t b[64];
	unsigned st;

	ready(4);
	fill_memory(4);
	qt_hold_interrupts(true);
	qt_inject("dma", 0, CS, ACTIVE, ~0u);
	st = get(0, 0, b, 64);
	qt_hold_interrupts(false);
	qt_check(st == UDI_STAT_TIMEOUT && get(0, 0, b, 64) == UDI_STAT_HW_PROBLEM && good_read(1, 0, 64),
		 "a channel that does not stop: status %u, and it is not used again. The others are", st);
	recovers();
	qt_check(get(0, 0, b, 64) == UDI_STAT_HW_PROBLEM, "nor later");
	qt_unbind("bcm2835_dma");	/* with a last try, and so without a page left */
}
