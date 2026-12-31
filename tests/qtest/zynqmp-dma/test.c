/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_zynqmp_dma against QEMU's xlnx.zdma: the 16 channels of xlnx-zcu102 and
 * the 8 of xlnx-versal-virt, up to four at a time. Their windows are parts of
 * the on-chip memory or of the RAM, which the test reads and writes itself.
 */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "../udi_zynqmp_dma/zdma_gio.h"
#include "mk_gio.h"

#define ISR		0x100
#define IMR		0x104
#define IEN		0x108
#define IDS		0x10c
#define DONE		0x400u
#define WRITE_ERROR	0x200u
#define READ_ERROR	0x100u
#define CTRL0		0x110
#define CTRL1		0x114
#define STATUS		0x11c
#define IDLE		0u
#define BUSY		2u
#define FAILED		3u
#define DATA_ATTR	0x120
#define SRC		0x128
#define DST		0x138
#define TOTAL		0x188
#define CTRL2		0x200

#define MB		(1u << 20)
#define EDGE		0x1000		/* the test looks at that much around a window */
#define SMALL		0x10000		/* a window in the on-chip memory */
#define LARGE		(3 * MB)	/* and one in RAM */
#define BOUNCE		16384		/* the most that one transfer reads or writes */
#define PART		MB		/* and that it copies or fills */
#define CHANNELS	4
#define FOREVER		(~0u)

/* ---- the registers ------------------------------------------------------------- */

/* What the driver wrote to CTRL2, over all channels. */
static unsigned writes, starts, stops, unready;
static uint32_t enabled;

static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (!write)
		return;
	writes++;
	if (offset == IEN)
		enabled = (uint32_t)(bytes[0] | bytes[1] << 8);
	if (offset != CTRL2)
		return;
	if (bytes[0] & 1) {
		starts++;
		unready += enabled != (DONE | WRITE_ERROR | READ_ERROR);
	} else
		stops++;
}

static uint32_t reg(const struct qt_device *d, unsigned offset)
{
	return (uint32_t)qt_read(d->regs[0].base + offset, 4, QT_LITTLE);
}

static void poke(const struct qt_device *d, unsigned offset, uint32_t value)
{
	qt_write(d->regs[0].base + offset, 4, QT_LITTLE, value);
}

/* ---- the memory ------------------------------------------------------------------ */

static uint8_t want[EDGE + LARGE + EDGE];	/* what it should have */
static uint8_t *const window = want + EDGE;
static uint32_t size;				/* of the window */
static uint64_t base;				/* its address, less EDGE */

#define HIGH_RAM	0x800000000ull		/* where RAM goes on after 2 GiB */

/* The bytes at an offset of want[], if they are RAM. */
static uint8_t *ram(uint32_t at)
{
	uint64_t address = base + at;

	if (address >= HIGH_RAM)
		address -= HIGH_RAM - 0x80000000u;
	else if (address >= 0x80000000u)
		return NULL;
	return qt_ram(address, 8);
}

static void load(uint32_t at, uint8_t eight[8])
{
	uint64_t v;
	int k;

	if (ram(at)) {
		memcpy(eight, ram(at), 8);
		return;
	}
	v = qt_read(base + at, 8, QT_LITTLE);
	for (k = 0; k < 8; k++)
		eight[k] = (uint8_t)(v >> 8 * k);
}

static bool memory_right(void)
{
	uint8_t eight[8];
	uint32_t at;

	for (at = 0; at < EDGE + size + EDGE; at += 8) {
		load(at, eight);
		if (memcmp(eight, want + at, 8)) {
			qt_log("window %+d: %02x %02x %02x %02x ..., not %02x %02x %02x %02x ...", (int)at - EDGE,
			       eight[0], eight[1], eight[2], eight[3], want[at], want[at + 1], want[at + 2], want[at + 3]);
			return false;
		}
	}
	return true;
}

static void fill_memory(uint32_t seed)
{
	const struct qt_range *r = &qt_case->devices[0]->regs[1];
	uint32_t at;
	uint64_t v;
	int k;

	base = r->base - EDGE;
	size = r->size;
	if (size > LARGE)
		qt_fatal("a window that large");
	qt_pattern(want, EDGE + size + EDGE, seed);
	for (at = 0; at < EDGE + size + EDGE; at += 8) {
		if (ram(at)) {
			memcpy(ram(at), want + at, 8);
			continue;
		}
		for (k = 0, v = 0; k < 8; k++)
			v |= (uint64_t)want[at + (unsigned)k] << 8 * k;
		qt_write(base + at, 8, QT_LITTLE, v);
	}
}

/* ---- requests ----------------------------------------------------------------------- */

static void put32(uint8_t *b, uint32_t v)
{
	int k;

	for (k = 0; k < 4; k++)
		b[k] = (uint8_t)(v >> 8 * k);
}

static unsigned put(int n, uint32_t at, void *data, unsigned len)
{
	return mk_gio(n, UDI_GIO_OP_WRITE, at, data, len, 5000);
}

static unsigned get(int n, uint32_t at, void *data, unsigned len)
{
	return mk_gio(n, UDI_GIO_OP_READ, at, data, len, 5000);
}

static unsigned copy(int n, uint32_t to, uint32_t from, uint32_t len)
{
	uint8_t b[ZDMA_GIO_COPY_SIZE];

	put32(b, from);
	put32(b + 4, len);
	return mk_gio(n, ZDMA_GIO_OP_COPY, to, b, sizeof b, 5000);
}

static unsigned fill(int n, uint32_t at, uint32_t len, const uint8_t eight[8])
{
	uint8_t b[ZDMA_GIO_FILL_SIZE];

	put32(b, len);
	memcpy(b + 4, eight, 8);
	return mk_gio(n, ZDMA_GIO_OP_FILL, at, b, sizeof b, 5000);
}

static bool reads_right(int n, uint32_t at, unsigned len)
{
	static uint8_t data[SMALL];

	memset(data, 0, len);
	return get(n, at, data, len) == UDI_OK && !memcmp(data, window + at, len);
}

/* The device of each client, and how many. */
static const struct qt_device *channel[CHANNELS];

static int ready(void)
{
	unsigned long before[CHANNELS];
	uint8_t b[1];
	int n, k, count = 0, found = 0;

	while (qt_case->devices[count])
		count++;
	if (count > CHANNELS || (int)qt_bound("zynqmp_dma") != count || mk_gio_units() != count)
		qt_fatal("%u of %d drivers and %d clients are bound", qt_bound("zynqmp_dma"), count, mk_gio_units());
	for (n = 0; n < count; n++) {
		for (k = 0; k < count; k++)
			before[k] = qt_interrupts(qt_case->devices[k]->name);
		get(n, 0, b, 1);
		for (k = 0; k < count; k++)
			if (qt_interrupts(qt_case->devices[k]->name) != before[k]) {
				channel[n] = qt_case->devices[k];
				found++;
			}
	}
	if (qt_fault("no-interrupts"))
		for (n = 0; n < count; n++)
			channel[n] = qt_case->devices[n];
	else
		qt_check(found == count, "%d channels are bound, and each client has its own", count);
	return count;
}

static bool quiet(int count)
{
	int n, good = 0;

	for (n = 0; n < count; n++)
		good += reg(channel[n], CTRL2) == 0 && reg(channel[n], IMR) == 0xfff && reg(channel[n], ISR) == 0;
	return good == count;
}

/* ---- data --------------------------------------------------------------------------- */

static unsigned parts(uint32_t len, uint32_t most)
{
	return (len + most - 1) / most;
}

static void data(void)
{
	static uint8_t bytes[SMALL], mine[CHANNELS][3][BOUNCE + 5000];
	static const uint8_t eight[8] = { 0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf1 };
	static const struct { uint32_t at, len; } part[] = {
		{ 0, 1 }, { 64, 64 }, { 0x101, 3 }, { 0xfff, 2 }, { 0x1000, BOUNCE }, { 0x2fff, BOUNCE + 1 },
		{ 0x5021, 9999 }, { SMALL - 1, 1 }, { 0x8010, 30000 }, { 0, SMALL },
	};
	enum { PARTS = sizeof part / sizeof *part };
	unsigned i, k, st, good, wanted;
	unsigned long before[CHANNELS], interrupts;
	uint32_t moved[CHANNELS], total[CHANNELS];
	int n, count;

	fill_memory(1);
	count = ready();
	qt_check(memory_right(), "the memory works");
	for (n = 0; n < count; n++) {
		before[n] = qt_interrupts(channel[n]->name);
		total[n] = reg(channel[n], TOTAL);
		moved[n] = 0;
	}

	for (n = 0, good = 0; n < count; n++)
		for (i = 0; i < PARTS; i++) {
			good += reads_right(n, part[i].at, part[i].len);
			moved[n] += part[i].len;
		}
	qt_check(good == (unsigned)count * PARTS && memory_right(), "%u of %u reads are right, and change nothing", good,
		 (unsigned)count * PARTS);

	/* The last one covers all others, so look before it too. */
	for (n = 0, good = 0; n < count; n++)
		for (i = 0; i < PARTS; i++) {
			qt_pattern(bytes, part[i].len, 100 + i + 20 * (unsigned)n);
			memcpy(window + part[i].at, bytes, part[i].len);
			if (qt_fault("changed-write") && n == 2 && i == 6)
				window[0x5021 + 5000] ^= 4;
			good += put(n, part[i].at, bytes, part[i].len) == UDI_OK;
			moved[n] += part[i].len;
			if (i >= PARTS - 2)
				good += memory_right();
		}
	qt_check(good == (unsigned)count * (PARTS + 2), "%u writes are right, and nothing else changes", (unsigned)count * PARTS);

	for (n = 0, good = 0; n < count; n++) {
		const struct { uint32_t to, from, len; } c[] = {
			{ 0x100, 0x2003, 1 }, { 0x2005, 0x101, 4097 }, { 0x4000, 0x3000, 0x1000 },
			{ size - 7, 5, 7 }, { size / 2, 3, size / 2 - 3 }, { 0, size / 2, size / 2 },
		};

		for (i = 0; i < sizeof c / sizeof *c; i++) {
			window[c[i].from] ^= (uint8_t)(n + 1);	/* else later channels copy the same */
			good += put(n, c[i].from, window + c[i].from, 1) == UDI_OK;
			memcpy(window + c[i].to, window + c[i].from, c[i].len);
			if (qt_fault("changed-copy") && n == 1 && i == 1)
				window[0x2005 + 4000] ^= 0x80;
			good += copy(n, c[i].to, c[i].from, c[i].len) == UDI_OK;
			moved[n] += 1 + c[i].len;
			if (i >= 3)
				good += memory_right();
		}
	}
	qt_check(good == (unsigned)count * (6 + 6 + 3), "%u copies of up to %u bytes are right", 6 * (unsigned)count, size / 2);

	/* The pattern is the same for a bus of 64 bits and one of 128. */
	for (n = 0, good = 0; n < count; n++) {
		const struct { uint32_t at, len; } f[] = {
			{ 0, 16 }, { 0x230, 0x1000 }, { size - 0x4000, 0x4000 }, { 0x10, size - 0x20 },
		};
		uint8_t b[8];

		for (i = 0; i < sizeof f / sizeof *f; i++) {
			for (k = 0; k < 8; k++)
				b[k] = (uint8_t)(eight[k] + 16 * n + (int)i);
			for (k = 0; k < f[i].len; k++)
				window[f[i].at + k] = b[k % 8];
			if (qt_fault("changed-fill") && n == 3 && i == 2)
				window[size - 1] ^= 1;
			good += fill(n, f[i].at, f[i].len, b) == UDI_OK;
			moved[n] += f[i].len;
			good += memory_right();
		}
	}
	qt_check(good == (unsigned)count * 8, "%u fills of up to %u bytes are right", 4 * (unsigned)count, size - 0x20);

	for (n = 0, good = 0; n < count; n++) {
		total[n] = reg(channel[n], TOTAL) - total[n];
		good += total[n] == moved[n];
	}
	qt_check(good == (unsigned)count, "each channel moved its %u bytes, and no others", moved[0]);
	for (i = 0, wanted = 0; i < PARTS; i++)
		wanted += 2 * parts(part[i].len, BOUNCE);
	wanted += 6 + 4 + 2 * parts(size / 2, PART) + 3 + parts(size - 0x20, PART);
	for (n = 0, good = 0; n < count; n++) {
		interrupts = qt_interrupts(channel[n]->name) - before[n];
		good += interrupts == wanted;
	}
	qt_check(good == (unsigned)count && !qt_unclaimed(), "with an interrupt for each of its %u transfers", wanted);

	/* All channels at the same time. */
	for (n = 0; n < count; n++)
		before[n] = qt_interrupts(channel[n]->name);
	for (k = 0; k < 2; k++)
		for (n = 0; n < count; n++) {
			uint32_t len = k ? 5000 : BOUNCE - 5001, at = 0x4000u * (unsigned)n + (k ? BOUNCE - 5001 : 0);

			qt_pattern(mine[n][k], len, 500 + 10 * k + (unsigned)n);
			memcpy(window + at, mine[n][k], len);
			if (mk_gio_start(n, (int)k, UDI_GIO_OP_WRITE, at, mine[n][k], len))
				qt_fatal("no request");
		}
	for (n = 0; n < count; n++)
		mk_gio_start(n, 2, UDI_GIO_OP_READ, 0x4000u * (unsigned)n, mine[n][2], 0x3fff);
	for (k = 0, good = 0; k < 3; k++)
		for (n = 0; n < count; n++)
			good += QT_WAIT(mk_gio_done(n, (int)k, &st, NULL), 100) && st == UDI_OK;
	for (n = 0; n < count; n++)
		good += !memcmp(mine[n][2], window + 0x4000 * n, 0x3fff) &&
			qt_interrupts(channel[n]->name) == before[n] + 3;
	qt_check(good == 4 * (unsigned)count && memory_right(), "2 writes and a read on %d channels at the same time", count);

	qt_check(!unready && starts, "each of the %u transfers had its interrupts enabled first", starts);
	qt_unbind("zynqmp_dma");
	qt_check(quiet(count), "after unbind all interrupts are masked and cleared");
}

/* The window goes on from below 36 GiB to above, so both halves of the
 * addresses matter. */
static void high(void)
{
	uint32_t half, i;
	uint8_t b[3000];

	fill_memory(4);
	half = (uint32_t)-qt_case->devices[0]->regs[1].base;
	if (qt_fault("low-memory"))
		base &= 0x7fffffff;
	ready();
	qt_check(reads_right(0, 0, SMALL) && reads_right(0, half - 1000, 3000), "reads on both sides, and over the border");
	qt_pattern(b, sizeof b, 9);
	memcpy(window + half - 1500, b, sizeof b);
	qt_check(put(0, half - 1500, b, sizeof b) == UDI_OK && memory_right(), "a write over the border");
	memcpy(window + half + 5, window + 9, half - 100);
	qt_check(copy(0, half + 5, 9, half - 100) == UDI_OK && memory_right(), "a copy from below to above");
	qt_check(fill(0, half - 32, 64, (const uint8_t *)"ABCDEFGH") == UDI_OK, "a fill");
	for (i = 0; i < 64; i++)
		window[half - 32 + i] = (uint8_t)('A' + i % 8);
	qt_check(memory_right(), "over the border");
	qt_check(reg(channel[0], DST + 4) == 8 && reg(channel[0], SRC + 4) == 0, "the channel had 36 bits of address");
}

/* ---- errors --------------------------------------------------------------------------- */

static void recovers(void)
{
	qt_inject(qt_case->devices[0]->name, 0, ISR, 0, 0);
}

/* What the channel reports from now on. */
static void reports(uint32_t isr, uint32_t state)
{
	recovers();
	qt_inject_also(qt_case->devices[0]->name, 0, ISR, isr, FOREVER);
	qt_inject_also(qt_case->devices[0]->name, 0, STATUS, state, FOREVER);
}

static void errors(void)
{
	const struct qt_device *d = qt_case->devices[0];
	static const uint8_t eight[8];
	uint8_t b[256], c[ZDMA_GIO_FILL_SIZE] = { 0 };
	unsigned st, i, before_starts;
	unsigned long before;
	uint64_t start;

	fill_memory(2);
	ready();

	before_starts = starts;
	qt_check(put(0, size - 1, b, 2) == UDI_STAT_NOT_UNDERSTOOD && get(0, size + 1, b, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 get(0, 0xffffffff, b, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 1ul << 32, b, 1, 100) == UDI_STAT_NOT_UNDERSTOOD, "nothing outside the window");
	qt_check(copy(0, 0, size - 9, 10) == UDI_STAT_NOT_UNDERSTOOD && copy(0, size - 9, 0, 10) == UDI_STAT_NOT_UNDERSTOOD &&
		 copy(0, 0, 0xffffffff, 2) == UDI_STAT_NOT_UNDERSTOOD && copy(0, 1, 0, 0xffffffff) == UDI_STAT_NOT_UNDERSTOOD &&
		 fill(0, size - 16, 32, eight) == UDI_STAT_NOT_UNDERSTOOD &&
		 fill(0, 0, 0xfffffff0, eight) == UDI_STAT_NOT_UNDERSTOOD, "nor by a copy or a fill");
	qt_check(copy(0, 100, 0, 101) == UDI_STAT_NOT_UNDERSTOOD && copy(0, 0, 100, 101) == UDI_STAT_NOT_UNDERSTOOD &&
		 copy(0, 64, 64, 1) == UDI_STAT_NOT_UNDERSTOOD, "no copy onto itself");
	qt_check(fill(0, 8, 16, eight) == UDI_STAT_NOT_UNDERSTOOD && fill(0, 0, 8, eight) == UDI_STAT_NOT_UNDERSTOOD,
		 "no fill that is not aligned");
	qt_check(mk_gio(0, ZDMA_GIO_OP_COPY, 0, c, 7, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, ZDMA_GIO_OP_COPY, 0, NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, ZDMA_GIO_OP_FILL, 0, c, 11, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_CUSTOM + 5, 0, NULL, 0, 100) == UDI_STAT_NOT_SUPPORTED,
		 "no request with too few parameters, and no other");
	qt_check(put(0, size, NULL, 0) == UDI_OK && copy(0, 5, 5, 0) == UDI_OK && fill(0, 0, 0, eight) == UDI_OK,
		 "no bytes are easily done");
	qt_check(starts == before_starts && memory_right(), "none of them reached the channel");
	qt_check(copy(0, 100, 0, 100) == UDI_OK && copy(0, 0, 100, 100) == UDI_OK, "neighbours do not overlap");
	memcpy(window + 100, window, 100);
	qt_check(memory_right(), "and are copied");

	/* Errors that the registers report. */
	reports(DONE | READ_ERROR, IDLE);
	st = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM, "an error when reading: status %u", st);
	reports(WRITE_ERROR, FAILED);
	start = qt_now();
	st = copy(0, 0, 64, 64);
	recovers();
	memcpy(window, window + 64, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM && qt_now() - start < 100000000, "one when writing, without an end: status %u", st);
	qt_check(reads_right(0, 0, 256) && memory_right(), "the next request works");
	reports(READ_ERROR, BUSY);
	stops = 0;
	st = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM && stops == 1 && get(0, 0, b, 64) == UDI_STAT_HW_PROBLEM,
		 "an error of a channel that goes on: it is told to stop, and has to before the next request");
	recovers();
	qt_run(1100000);
	qt_check(reads_right(0, 0, 256), "then it works again");
	before_starts = starts;
	qt_inject(d->name, 0, DST + 8, 32, 1);
	st = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left() && starts == before_starts,
		 "a length that it does not take: status %u, not started", st);

	/* A transfer of somebody else. The driver has to silence it. */
	before = qt_interrupts(NULL);
	poke(d, SRC + 8, 0);
	poke(d, DST + 8, 0);
	poke(d, IEN, DONE);
	poke(d, CTRL2, 1);
	qt_run(1000);
	qt_check(qt_interrupts(NULL) == before + 1 && reg(d, IMR) == 0xfff && !qt_unclaimed(),
		 "an interrupt that nobody asked for is claimed once and masked");
	qt_check(reads_right(0, 300, 256), "and the channel works afterwards");

	/* Lost interrupts, and one of somebody else. */
	qt_hold_interrupts(true);
	start = qt_now();
	qt_check(reads_right(0, 0x1000, 256) && qt_now() - start >= 1000000000,
		 "without an interrupt it takes %u ms", (unsigned)((qt_now() - start) / 1000000));
	mk_gio_start(0, 0, UDI_GIO_OP_READ, 512, b, 64);
	for (i = 0; i < 100; i++)
		qt_poll();
	qt_check(!qt_unclaimed(), "so far each interrupt was claimed");
	qt_inject(d->name, 0, ISR, 0, 1);
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(mk_gio_done(0, 0, &st, NULL), 100) && st == UDI_OK && qt_unclaimed() == 1 && !qt_injections_left(),
		 "an interrupt that is not ours is not claimed");

	/* Transfers that do not end, or vanish. */
	qt_hold_interrupts(true);
	reports(0, BUSY);
	stops = 0;
	start = qt_now();
	for (i = 0; i < 3; i++)
		mk_gio_start(0, (int)i, UDI_GIO_OP_READ, 0, b, 64);
	qt_check(QT_WAIT(mk_gio_done(0, 0, &st, NULL), 1500) && st == UDI_STAT_TIMEOUT && qt_now() - start >= 1000000000 && stops == 1,
		 "one that does not end: status %u, and it is told to stop", st);
	qt_check(mk_gio_done(0, 1, &st, NULL) && st == UDI_STAT_HW_PROBLEM && mk_gio_done(0, 2, &st, NULL) &&
		 st == UDI_STAT_HW_PROBLEM, "those behind it fail");
	qt_run(3000000);
	qt_check(get(0, 0, b, 64) == UDI_STAT_HW_PROBLEM && stops == 1, "and new ones, as long as it is busy");
	recovers();
	qt_run(1100000);
	qt_check(reads_right(0, 512, 256), "it works again when it has ended");
	reports(0, IDLE);
	st = get(0, 0, b, 64);
	recovers();
	qt_check(st == UDI_STAT_HW_PROBLEM && reads_right(0, 0, 256), "one that is idle without having ended: status %u", st);
	reports(~0u, ~0u);
	st = get(0, 0, b, 64);
	recovers();
	qt_run(1100000);
	qt_check(st == UDI_STAT_NOT_RESPONDING && reads_right(0, 0, 256), "one that is gone for a while: status %u", st);
	qt_check(memory_right(), "none of this changed the memory");
	qt_hold_interrupts(false);
}

/* ---- unbind and bind --------------------------------------------------------------------- */

static void unbind(void)
{
	static uint8_t b[CHANNELS][MK_GIO_SLOTS][64];
	const struct qt_device *d = qt_case->devices[0];
	unsigned st, good, busy;
	uint64_t start;
	int n, i, count;

	fill_memory(3);
	count = ready();

	/* No interrupt comes, and the first channel is still at it. */
	qt_hold_interrupts(true);
	reports(0, BUSY);
	for (n = 0; n < count; n++)
		for (i = 0; i < MK_GIO_SLOTS; i++)
			mk_gio_start(n, i, UDI_GIO_OP_READ, 0, b[n][i], 64);
	qt_run(100);
	qt_after(3200000, recovers);	/* the driver would give up after 4 s */
	start = qt_now();
	qt_unbind("zynqmp_dma");
	for (n = 0, good = 0, busy = 0; n < count; n++)
		for (i = 0; i < MK_GIO_SLOTS; i++)
			if (mk_gio_done(n, i, &st, NULL)) {
				good += st == UDI_STAT_TERMINATED;
				busy += st == UDI_STAT_BUSY;
			}
	qt_check(good == (unsigned)count * (1 + ZDMA_GIO_QUEUE) && busy == (unsigned)count * (MK_GIO_SLOTS - 1 - ZDMA_GIO_QUEUE),
		 "unbind ends %u requests, and %u had been too many", good, busy);
	qt_check(qt_now() - start > 3200000000ull && qt_now() - start < 4100000000ull, "it waits %u ms for the channel that is busy",
		 (unsigned)((qt_now() - start) / 1000000));
	/* No interrupt has masked them here, so it is the unbind that does. */
	qt_check(quiet(count), "and leaves all interrupts masked and cleared");
	qt_hold_interrupts(false);

	/* Channels that somebody else uses, and no channels. */
	for (i = 0; i < 4; i++) {
		static const struct { unsigned offset; uint32_t value; const char *what; } odd[] = {
			{ CTRL2, 1, "is enabled" }, { STATUS, BUSY, "is busy" }, { STATUS, ~0u, "has a state of ones" },
			{ IMR, ~0u, "has 32 interrupts" },
		};

		writes = 0;
		qt_inject(d->name, 0, odd[i].offset, odd[i].value, 1);
		qt_rescan();
		qt_check((int)qt_bound("zynqmp_dma") == count - 1 && !qt_injections_left(), "one that %s is not bound", odd[i].what);
		qt_unbind("zynqmp_dma");
		/* The others get 3 writes at bind and 3 at unbind. */
		qt_check(writes == 6 * (unsigned)(count - 1), "nor written to");
	}
	qt_inject(d->name, 0, STATUS, FAILED, 1);
	qt_rescan();
	count = ready();
	for (n = 0, good = 0; n < count; n++)
		good += reads_right(n, 77, 1000);
	qt_check(good == (unsigned)count, "one that has failed is bound, and all work again");
}

/* Boards described wrongly. */
static void choice(void)
{
	if (qt_bound("zynqmp_dma") != 1 || mk_gio_units() != 1)
		qt_fatal("%u drivers are bound", qt_bound("zynqmp_dma"));
	qt_check(true, "too few registers, no interrupt, no memory, and memory beyond 49 bits are refused");
	fill_memory(5);
	qt_check(mk_gio_size(0) == SMALL && reads_right(0, 99, 64), "the right one works");
}

static void suspend(void)
{
	const struct qt_device *d = qt_case->devices[0];
	static uint8_t b[2 * BOUNCE];
	unsigned st;

	fill_memory(6);
	ready();

	/* One runs, and one waits. */
	qt_hold_interrupts(true);
	mk_gio_start(0, 0, UDI_GIO_OP_READ, 1, b, sizeof b);
	qt_run(100);
	memcpy(window + 0x9000, "resumed!", 8);
	mk_gio_start(0, 1, UDI_GIO_OP_WRITE, 0x9000, window + 0x9000, 8);
	qt_power_start("zynqmp_dma", false);
	qt_run(1000);
	qt_check(!qt_powered() && !mk_gio_done(0, 0, NULL, NULL), "suspend waits for the request in the channel");
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(qt_powered(), 100) && mk_gio_done(0, 0, &st, NULL) && st == UDI_OK && !memcmp(b, window + 1, sizeof b),
		 "which is completed, with both parts");
	starts = 0;
	qt_run(2000000);
	qt_check(!mk_gio_done(0, 1, NULL, NULL) && !starts, "the next one waits");

	/* Power was off, and the registers have other values. */
	poke(d, CTRL0, 0x20);
	poke(d, CTRL1, 0);
	poke(d, DATA_ATTR, 0);
	poke(d, IDS, 0xfff);
	qt_power_start("zynqmp_dma", true);
	qt_check(QT_WAIT(qt_powered(), 100) && QT_WAIT(mk_gio_done(0, 1, &st, NULL), 100) && st == UDI_OK && memory_right(),
		 "until resume, and is right");
	qt_check(reg(d, DATA_ATTR) == 0x0483d20f && reg(d, CTRL1) == 0x3ff && reg(d, CTRL0) == 0, "the settings are back");
	qt_check(fill(0, 0, 16, (const uint8_t *)"ABCDEFGH") == UDI_OK && reg(d, CTRL0) == 0x10, "and a fill uses its mode");
}

/* ---- boards ---------------------------------------------------------------------------------- */

#define RAM_WINDOW	0x4001000		/* above the drivers' DMA memory */
#define OCM_WINDOW	0xfffc1000u
#define BORDER_WINDOW	0x8fffe0000ull		/* 128 KiB before 36 GiB */

#define DEVICE(id, address, line, window_, wsize) { \
	.name = id, .compatible = { "xlnx,zynqmp-dma-1.0" }, \
	.regs = { { .base = address, .size = 0x1000, .widths = 4, .extra = watch }, { .base = window_, .size = wsize } }, \
	.irqs = { QT_LINE(line) } }

#define GDMA(n)		DEVICE("gdma" #n, 0xfd500000 + 0x10000 * n, 124 + n, RAM_WINDOW, LARGE)
#define ADMA(n)		DEVICE("adma" #n, 0xffa80000 + 0x10000 * n, 77 + n, OCM_WINDOW, SMALL)
#define VERSAL(n)	DEVICE("versal" #n, 0xffa80000 + 0x10000 * n, 60 + n, OCM_WINDOW, SMALL)
static const struct qt_device gdma[] = { GDMA(0), GDMA(1), GDMA(2), GDMA(3), GDMA(4), GDMA(5), GDMA(6), GDMA(7) };
static const struct qt_device adma[] = { ADMA(0), ADMA(1), ADMA(2), ADMA(3), ADMA(4), ADMA(5), ADMA(6), ADMA(7) };
static const struct qt_device versal[] = {
	VERSAL(0), VERSAL(1), VERSAL(2), VERSAL(3), VERSAL(4), VERSAL(5), VERSAL(6), VERSAL(7)
};
static const struct qt_device high_gdma = DEVICE("high", 0xfd500000, 124, BORDER_WINDOW, 0x40000);
static const struct qt_device high_versal = DEVICE("high", 0xffa80000, 60, BORDER_WINDOW, 0x40000);

static const struct qt_device cut = {
	.name = "cut", .compatible = { "xlnx,zynqmp-dma-1.0" }, .irqs = { QT_LINE(125) },
	.regs = { { .base = 0xfd510000, .size = 0x200 }, { .base = OCM_WINDOW, .size = SMALL } },
};
static const struct qt_device deaf = {
	.name = "deaf", .compatible = { "xlnx,zynqmp-dma-1.0" },
	.regs = { { .base = 0xfd520000, .size = 0x1000 }, { .base = OCM_WINDOW, .size = SMALL } },
};
static const struct qt_device blind = {
	.name = "blind", .compatible = { "xlnx,zynqmp-dma-1.0" }, .irqs = { QT_LINE(127) },
	.regs = { { .base = 0xfd530000, .size = 0x1000 } },
};
/* One begins below the end of the addresses, and one behind it. */
static const struct qt_device far = DEVICE("far", 0xfd540000, 128, 0x1fffffffff000, SMALL);
static const struct qt_device farther = DEVICE("farther", 0xfd550000, 129, 0x2000000000000, SMALL);

#define ZCU102(size_) { \
	.name = "xlnx-zcu102", .qemu = "aarch64", .machine = "xlnx-zcu102", .args = QT_LIST("-audio", "none"), \
	.ram_base = 0, .ram_size = size_, .intercept = { .path = "/machine/soc/gic" } }
#define VERSAL_VIRT(size_) { \
	.name = "xlnx-versal-virt", .qemu = "aarch64", .machine = "xlnx-versal-virt", \
	.ram_base = 0, .ram_size = size_, .intercept = { .path = "/machine/xlnx-versal/apu-gic" } }
/* 7 GiB of RAM reach over 36 GiB. Hardly any of it is ever touched. */
static const struct qt_board zcu102 = ZCU102(1024ull * MB), zcu102_7g = ZCU102(7168ull * MB);
static const struct qt_board versal_virt = VERSAL_VIRT(1024ull * MB), versal_7g = VERSAL_VIRT(7168ull * MB);

#define FOUR(d, n)	QT_DEVICES(&d[n], &d[n + 1], &d[n + 2], &d[n + 3])
const struct qt_case qt_cases[] = {
	{ .name = "gdma0-3", .board = &zcu102, .devices = FOUR(gdma, 0), .run = data },
	{ .name = "gdma4-7", .board = &zcu102, .devices = FOUR(gdma, 4), .run = data },
	{ .name = "adma0-3", .board = &zcu102, .devices = FOUR(adma, 0), .run = data },
	{ .name = "adma4-7", .board = &zcu102, .devices = FOUR(adma, 4), .run = data },
	{ .name = "versal0-3", .board = &versal_virt, .devices = FOUR(versal, 0), .run = data },
	{ .name = "versal4-7", .board = &versal_virt, .devices = FOUR(versal, 4), .run = data },
	{ .name = "high", .board = &zcu102_7g, .devices = QT_DEVICES(&high_gdma), .run = high },
	{ .name = "versal-high", .board = &versal_7g, .devices = QT_DEVICES(&high_versal), .run = high },
	{ .name = "errors", .board = &zcu102, .devices = QT_DEVICES(&adma[0]), .run = errors, .max_step_us = 10000 },
	{ .name = "unbind", .board = &zcu102, .devices = QT_DEVICES(&adma[1], &adma[6]), .run = unbind, .max_step_us = 10000 },
	{ .name = "versal-unbind", .board = &versal_virt, .devices = QT_DEVICES(&versal[2], &versal[5]), .run = unbind, .max_step_us = 10000 },
	{ .name = "choice", .board = &zcu102, .devices = QT_DEVICES(&adma[3], &cut, &deaf, &blind, &far, &farther), .run = choice },
	{ .name = "suspend", .board = &zcu102, .devices = QT_DEVICES(&adma[2]), .run = suspend, .max_step_us = 10000 },
	{0}
};
