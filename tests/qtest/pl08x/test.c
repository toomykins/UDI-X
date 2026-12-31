/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_pl08x on a PL080 and on the PL081s of two boards. The test looks at the
 * window in the board's RAM itself and keeps a copy of what should be there.
 */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "mk_gio.h"
#include "../udi_pl08x/pl08x_gio.h"

#define MIB	(1024u * 1024)

/* ---- the boards ------------------------------------------------------------------ */

#define INT_TC		0x004
#define INT_ERR		0x00c
#define RAW_TC		0x014
#define ENABLED		0x01c
#define CONFIG		0x030
#define SOURCE(n)	(0x100 + 0x20 * (n))
#define DEST(n)		(0x104 + 0x20 * (n))
#define CONTROL(n)	(0x10c + 0x20 * (n))
#define CHANNEL(n)	(0x110 + 0x20 * (n))
#define WIDTHS		0x00fc0000u	/* of source and destination */
#define WORDS		0x00480000u
#define HALVES		0x00240000u
#define BYTES		0u
#define MASTERS		0x03000000u

#define WINDOW	0x140000u
#define AROUND	0x1000u			/* looked at on both sides of the window */

#define VERSATILE_DMA	0x10130000u
#define REALVIEW_DMA	0x10030000u
#define AN505_DMA(n)	(0x40110000u + 0x1000u * (n))

/* The driver's DMA memory is 16 MiB into the RAM, or the first half of it. */
#define VERSATILE_RAM	0x04000000u
#define REALVIEW_RAM	0x74000002u	/* so offsets are not aligned as addresses are */
#define AN505_RAM	0x80900000u

#define DMA(name_, compat, base_, ram, ...) { \
	.name = name_, .compatible = { compat, "arm,primecell" }, \
	.regs = { { .base = base_, .size = 0x1000, .widths = 4 }, { .base = ram, .size = WINDOW } }, __VA_ARGS__ }
#define PL080(name_, ram, ...)	DMA(name_, "arm,pl080", VERSATILE_DMA, ram, __VA_ARGS__)
#define AN505(n, ...)		DMA("dma" #n, "arm,pl081", AN505_DMA(n), AN505_RAM, .irqs = { __VA_ARGS__ })
#define LINE(n)			.irqs = { QT_LINE(n) }
static const struct qt_device
	versatile_dma = PL080("dma", VERSATILE_RAM, LINE(17)),
	master2 = PL080("dma", VERSATILE_RAM, LINE(17), .attrs = { QT_BOOL("pl08x_mem_ahb2", true) }),
	single = DMA("dma", "arm,pl081", REALVIEW_DMA, REALVIEW_RAM, LINE(24), .attrs = { QT_BOOL("pl08x_mem_ahb2", true) }),
	realview_dma = DMA("dma", "arm,pl081", REALVIEW_DMA, REALVIEW_RAM, LINE(24)),
	an505_dma[4] = {
		AN505(0, QT_LINE(0)), AN505(1, QT_PENDING(AN505_DMA(1), 3)),
		AN505(2, QT_PENDING(AN505_DMA(2), 3)), AN505(3, QT_PENDING(AN505_DMA(3), 3)),
	},
	/* Boards described wrongly: Versatile's GPIO port, another PrimeCell, and so on. */
	other_cell = DMA("gpio", "arm,pl080", 0x101e4000, VERSATILE_RAM, LINE(6)),
	cut = { .name = "cut", .compatible = { "arm,pl080" }, LINE(17),
		.regs = { { .base = VERSATILE_DMA, .size = 0x200 }, { .base = VERSATILE_RAM, .size = WINDOW } } },
	deaf = PL080("deaf", VERSATILE_RAM),
	blind = { .name = "blind", .compatible = { "arm,pl080" }, LINE(17),
		  .regs = { { .base = VERSATILE_DMA, .size = 0x1000 } } },
	high = PL080("high", 0x100000000, LINE(17)), across = PL080("across", 0xfff00000, LINE(17));

/* What secure firmware does with AHBNSPPCEXP1: it gives the AN505's four
 * controllers to the normal world, to which this test's accesses belong. */
static void an505_setup(void) { qt_write(0x50080064, 4, QT_LITTLE, 0xf); }

static const struct qt_board
versatilepb = {
	.name = "versatilepb", .qemu = "arm", .machine = "versatilepb", .args = QT_LIST("-audio", "none"),
	.ram_base = 0, .ram_size = 128 * MIB, .intercept = { .path = "/machine/unattached/device[2]" },
},
realview_pb_a8 = {
	.name = "realview-pb-a8", .qemu = "arm", .machine = "realview-pb-a8", .args = QT_LIST("-audio", "none"),
	.ram_base = 0x70000000, .ram_size = 128 * MIB, .private_ram = true,
	.intercept = { .path = "/machine/unattached/device[2]/gic" },
},
/* The interrupt outputs of the first of four. The test asks the registers of
 * the others. */
mps2_an505 = {
	.name = "mps2-an505", .qemu = "arm", .machine = "mps2-an505",
	.ram_base = 0x80000000, .ram_size = 16 * MIB, .dma_base = 0x80000000, .dma_size = 8 * MIB,
	.intercept = { .path = "/machine/dma0", .output = "sysbus-irq" }, .setup = an505_setup,
};

#define DEVICE		(qt_case->devices[0])
#define REG(offset)	((uint32_t)qt_read(DEVICE->regs[0].base + (offset), 4, QT_LITTLE))
#define POKE(offset, v)	qt_write(DEVICE->regs[0].base + (offset), 4, QT_LITTLE, (v))

static int channels;			/* 8 or 2 */

/* ---- the window ---------------------------------------------------------------------- */

static uint8_t want_all[AROUND + WINDOW + AROUND], *const want = want_all + AROUND;

static uint8_t *memory(void) { return (uint8_t *)qt_ram(DEVICE->regs[1].base - AROUND, sizeof want_all) + AROUND; }

static void fill_memory(uint32_t seed)
{
	qt_pattern(want_all, sizeof want_all, seed);
	memcpy(memory() - AROUND, want_all, sizeof want_all);
}

static bool memory_right(void)
{
	const uint8_t *is = memory() - AROUND;
	unsigned i;

	if (!memcmp(is, want_all, sizeof want_all))
		return true;
	for (i = 0; is[i] == want_all[i]; i++)
		;
	qt_log("the byte at %#x of the window is %02x, not %02x", i - AROUND, is[i], want_all[i]);
	return false;
}

/* ---- requests ----------------------------------------------------------------------------- */

struct copy { uint8_t words[PL08X_GIO_COPY_SIZE]; };

static struct copy *describe(struct copy *c, uint32_t from, uint32_t to, uint32_t size)
{
	uint32_t w[3] = { from, to, size };
	unsigned i;

	for (i = 0; i < sizeof c->words; i++)
		c->words[i] = (uint8_t)(w[i / 4] >> 8 * (i % 4));
	return c;
}

static unsigned put(int unit, uint32_t at, void *data, unsigned size)
{
	return mk_gio(unit, UDI_GIO_OP_WRITE, at, data, size, 5000);
}

static unsigned get(int unit, uint32_t at, void *data, unsigned size)
{
	return mk_gio(unit, UDI_GIO_OP_READ, at, data, size, 5000);
}

static unsigned copy(int unit, uint32_t from, uint32_t to, uint32_t size)
{
	struct copy c;

	return mk_gio(unit, PL08X_GIO_OP_COPY, 0, describe(&c, from, to, size), sizeof c, 5000);
}

/* The same with the change to what should be there. */
static bool copied(int unit, uint32_t from, uint32_t to, uint32_t size)
{
	memcpy(want + to, want + from, size);
	return copy(unit, from, to, size) == UDI_OK;
}

static bool reads(int unit, uint32_t at, unsigned size)
{
	static uint8_t data[WINDOW];

	memset(data, 0, size);
	return get(unit, at, data, size) == UDI_OK && !memcmp(data, want + at, size);
}

static bool writes(int unit, uint32_t at, unsigned size, uint32_t seed)
{
	static uint8_t data[WINDOW];

	qt_pattern(data, size, seed);
	memcpy(want + at, data, size);
	return put(unit, at, data, size) == UDI_OK;
}

static bool ready(int units)
{
	bool ok = qt_bound("udi_pl08x") == (unsigned)units && mk_gio_units() == units;

	channels = REG(0xfe0) == 0x80 ? 8 : 2;
	return qt_check(ok && mk_gio_size(0) == WINDOW && REG(CONFIG) == 1, "a PL08%d with %d channels is bound and on",
			channels == 8 ? 0 : 1, channels);
}

static void unbind(void)
{
	int n, busy = 0;

	qt_unbind("udi_pl08x");
	for (n = 0; n < channels; n++)
		busy += REG(CHANNEL(n)) & 1;
	qt_check(!busy && !REG(CONFIG) && !REG(RAW_TC), "after unbind the controller is off");
}

/* ---- the data path --------------------------------------------------------------------------- */

static void transfers(int unit)
{
	static const struct { uint32_t at, size; } part[] = {
		{ 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 7 }, { 0x1001, 64 }, { 0x2000, 3836 }, { 0x3000, 3837 }, { 0x5002, 9999 },
		{ WINDOW - 1, 1 }, { WINDOW - 5, 5 }, { 0x8003, 60000 },
	};
	static const unsigned sizes[] = { 1, 2, 3, 4, 5, 8, 31, 1000 };
	unsigned i, k, n = sizeof part / sizeof *part, good = 0, all = 0;
	uint32_t at = 0x20000;
	unsigned long before;

	for (i = 0; i < n; i++)
		good += reads(unit, part[i].at, part[i].size);
	qt_check(good == n && memory_right(), "%u of %u reads of 1 to 60000 bytes are right and change nothing", good, n);
	for (i = 0, good = 0; i < n; i++)
		good += writes(unit, part[i].at, part[i].size, 100 + i) && memory_right();
	qt_check(good == n, "%u of %u such writes are right, with nothing else changed", good, n);

	/* Each alignment of source and destination */
	for (i = 0, good = 0; i < 16; i++)
		for (k = 0; k < sizeof sizes / sizeof *sizes; k++, at += 0x410) {
			good += copied(unit, 0x100 + k * 0x500 + i / 4, at + i % 4, sizes[k]);
			all++;
		}
	qt_check(good == all && memory_right(), "%u of %u copies of 1 to 1000 bytes", good, all);

	/* Parts of up to 16 items of 4092 units */
	before = qt_interrupts(NULL);
	good = copied(unit, 4, 0x92800, 600000);
	if (qt_fault("changed-memory"))
		memory()[0x92800 + 412345] ^= 0x10;
	good += memory_right();
	qt_check(good == 2 && qt_interrupts(NULL) - before == 3, "600000 bytes in words take 3 parts and %lu interrupts",
		 qt_interrupts(NULL) - before);
	before = qt_interrupts(NULL);
	good = copied(unit, 0xa0001, 0x40000, 100000) + memory_right();
	qt_check(good == 2 && qt_interrupts(NULL) - before == 2, "100000 single bytes take 2");
	before = qt_interrupts(NULL);
	good = copied(unit, WINDOW - 200002, 0x40000, 200002) + memory_right();
	qt_check(good == 2 && qt_interrupts(NULL) - before == 2, "200002 bytes in halfwords take 2");
	before = qt_interrupts(NULL);
	good = writes(unit, 0x40000, 5 * 3836, 200) + memory_right();
	qt_check(good == 2 && qt_interrupts(NULL) - before == 5, "a write of %u bytes takes 5", 5 * 3836);
}

/* The width of accesses in the last channel, which gets a single request. */
static uint32_t width(uint32_t from, uint32_t to)
{
	uint32_t odd = -(uint32_t)DEVICE->regs[1].base & 3;

	return copied(0, from + odd, to + odd, 64) ? REG(CONTROL(channels - 1)) & WIDTHS : ~0u;
}

static void data(void)
{
	ready(1);
	fill_memory(1);
	transfers(0);
	qt_check(width(0x100, 0x200) == WORDS && width(0x100, 0x202) == HALVES && width(0x100, 0x203) == BYTES,
		 "words, halfwords and bytes, as the addresses allow");
	/* It starts at an odd address and ends at the end of a word. */
	qt_check(writes(0, 0x43 + (-(uint32_t)DEVICE->regs[1].base & 3), 61, 201) && memory_right() &&
		 (REG(CONTROL(channels - 1)) & WIDTHS) == WORDS, "from a buffer to an odd address too");
	qt_check(!(REG(CONTROL(channels - 1)) & MASTERS), "bus master 1");
	unbind();
}

/* More requests than channels, with the ends of the first ones kept back. */
static void parallel(void)
{
	static struct copy c[MK_GIO_SLOTS];
	uint32_t base = (uint32_t)DEVICE->regs[1].base;
	unsigned st, i, good = 0, busy = 0;
	int n;

	ready(1);
	fill_memory(2);
	qt_hold_interrupts(true);
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_start(0, (int)i, PL08X_GIO_OP_COPY, 0, describe(&c[i], 0x1000 * i, 0x80000 + 0x1000 * i, 0x1000),
				 sizeof c[i]))
			qt_fatal("no request");
	qt_run(1000);
	for (n = 0; n < channels; n++)
		good += REG(SOURCE(n)) == base + 0x1000 * (unsigned)(channels - n) &&
			REG(DEST(n)) == base + 0x80000 + 0x1000 * (unsigned)(channels - n);
	qt_check(good == (unsigned)channels, "the first %u requests have a channel each, from the last one down", good);
	memcpy(want + 0x80000, want, 0x1000 * (unsigned)channels);
	qt_check(memory_right(), "and no other has started");
	for (i = 0, good = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(0, (int)i, &st, NULL)) {
			busy += st == UDI_STAT_BUSY;
			good++;
		}
	n = MK_GIO_SLOTS - channels - PL08X_GIO_QUEUE;
	qt_check(good == busy && busy == (n > 0 ? (unsigned)n : 0), "%u find the queue full", busy);
	qt_hold_interrupts(false);
	for (i = 0, good = 0; i < MK_GIO_SLOTS - busy; i++)
		good += QT_WAIT(mk_gio_done(0, (int)i, &st, NULL), 100) && st == UDI_OK;
	memcpy(want + 0x80000, want, 0x1000 * good);
	qt_check(good == MK_GIO_SLOTS - busy && memory_right(), "the other %u end well", good);
	unbind();
}

/* The four controllers of the AN505, at the same time and one after the other. */
static void four(void)
{
	static uint8_t mine[4][20000];
	unsigned st, i, good = 0, seen = 0;

	ready(4);
	fill_memory(3);
	for (i = 0; i < 4; i++) {
		qt_pattern(mine[i], sizeof mine[i], 300 + i);
		memcpy(want + 30000 * i + i, mine[i], sizeof mine[i]);
		if (mk_gio_start((int)i, 0, UDI_GIO_OP_WRITE, 30000 * i + i, mine[i], sizeof mine[i]))
			qt_fatal("no request");
	}
	for (i = 0; i < 4; i++)
		good += QT_WAIT(mk_gio_done((int)i, 0, &st, NULL), 100) && st == UDI_OK;
	for (i = 0; i < 4; i++)
		seen += qt_interrupts(an505_dma[i].name) == 6;
	qt_check(good == 4 && seen == 4 && memory_right(), "%u writes at the same time, 6 interrupts from each controller", good);
	for (i = 0; i < 4; i++)
		transfers((int)i);
	unbind();
}

static void masters(void)
{
	ready(1);
	fill_memory(4);
	qt_check(copied(0, 0x100, 0x2001, 5000) && memory_right() && (REG(CONTROL(7)) & MASTERS) == MASTERS,
		 "bus master 2 for the data, if the board says so");
	/* Items of a chain would come through bus master 1: 4092 bytes and 908 */
	qt_check(qt_interrupts(NULL) == 2, "and no chains: %lu parts", qt_interrupts(NULL));
	unbind();
}

/* The attribute means nothing to a PL081. */
static void one_master(void)
{
	ready(1);
	fill_memory(4);
	qt_check(copied(0, 0x100, 0x20003, 50000) && memory_right() && !(REG(CONTROL(1)) & MASTERS) &&
		 qt_interrupts(NULL) == 1, "a PL081 has one bus master, and chains");
	unbind();
}

/* ---- errors ------------------------------------------------------------------------------------ */

static void recovers(void)
{
	qt_inject("dma", 0, INT_TC, 0, 0);
}

static void refused(void)
{
	uint8_t b[16] = { 0 };
	unsigned n = 0;

	n += get(0, WINDOW, b, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += put(0, WINDOW - 1, b, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += put(0, 0xffffffff, b, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(0, UDI_GIO_OP_READ, 1ul << 32, b, 1, 100) == UDI_STAT_NOT_UNDERSTOOD;
	n += copy(0, WINDOW - 1, 0, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += copy(0, 0, WINDOW - 1, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += copy(0, 0, 100, 0xffffffff) == UDI_STAT_NOT_UNDERSTOOD;
	n += copy(0, 100, 0, 101) == UDI_STAT_NOT_UNDERSTOOD;
	n += copy(0, 0, 100, 101) == UDI_STAT_NOT_UNDERSTOOD;
	n += copy(0, 100, 100, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(0, PL08X_GIO_OP_COPY, 0, b, 11, 100) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(0, PL08X_GIO_OP_COPY, 0, NULL, 0, 100) == UDI_STAT_NOT_UNDERSTOOD;
	n += mk_gio(0, UDI_GIO_OP_CUSTOM + 1, 0, NULL, 0, 100) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 13, "%u of 13 wrong requests are refused: places outside, places that overlap, sizes, an operation", n);
	n = put(0, WINDOW, NULL, 0) == UDI_OK;
	n += copy(0, 5, 5, 0) == UDI_OK;
	qt_check(n == 2 && !qt_interrupts(NULL) && memory_right(), "no bytes, no transfer");
	qt_check(copied(0, 0, 100, 100) && copied(0, 100, 0, 100) && memory_right(), "places side by side are fine");
}

static void errors(void)
{
	static uint8_t b[256];
	unsigned st, st2, i, good, busy, last;
	uint32_t bit;
	uint64_t start, took;
	bool ok;

	ready(1);
	last = (unsigned)channels - 1;
	bit = 1u << last;
	fill_memory(5);
	refused();

	/* The model has no bus errors, so the registers say so. */
	qt_inject("dma", 0, INT_ERR, bit, 1);
	st = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_HW_PROBLEM && !qt_injections_left(), "an error on the bus: status %u", st);
	qt_hold_interrupts(true);
	qt_inject("dma", 0, RAW_TC, 0, ~0u);
	start = qt_now();
	st = get(0, 0, b, 64);
	took = (qt_now() - start) / 1000000;
	recovers();
	qt_hold_interrupts(false);
	qt_check(st == UDI_STAT_HW_PROBLEM && took >= 490 && took <= 800, "a channel that goes off early: status %u after %u ms",
		 st, (unsigned)took);
	qt_check(reads(0, 0x100, 5000), "and both times the channel works again");

	/* Lost interrupts, and one of somebody else */
	qt_hold_interrupts(true);
	start = qt_now();
	ok = reads(0, 0x1000, 256);
	took = (qt_now() - start) / 1000000;
	qt_check(ok && took >= 240 && took <= 280, "without an interrupt it takes %u ms", (unsigned)took);
	/* The interrupt's handler takes the reason away before its event
	 * arrives. The driver's timer may look in between. */
	qt_inject("dma", 0, RAW_TC, 0, 1);
	mk_gio_start(0, 0, UDI_GIO_OP_READ, 0x1000, b, 64);
	qt_run(300000);
	ok = !qt_injections_left() && !mk_gio_done(0, 0, &st, NULL);
	qt_hold_interrupts(false);
	ok = ok && QT_WAIT(mk_gio_done(0, 0, &st, NULL), 100) && st == UDI_OK && !memcmp(b, want + 0x1000, 64);
	qt_check(ok, "a channel that is off waits for an interrupt on its way");
	qt_hold_interrupts(true);
	mk_gio_start(0, 0, UDI_GIO_OP_READ, 512, b, 64);
	qt_run(1000);
	qt_check(!qt_unclaimed(), "so far each interrupt was claimed");
	qt_inject("dma", 0, INT_TC, 0, 1);
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(mk_gio_done(0, 0, &st, NULL), 100) && st == UDI_OK && qt_unclaimed() == 1 && !qt_injections_left(),
		 "an interrupt that is not ours is not claimed");

	/* A channel that does not end, nor stop. The first read is before the start. */
	qt_inject("dma", 0, ENABLED, bit, ~0u);
	qt_inject_skip(1);
	start = qt_now();
	st = get(0, 0, b, 64);
	took = (qt_now() - start) / 1000000;
	qt_check(st == UDI_STAT_TIMEOUT && took >= 1000 && took <= 1300, "one that does not end: status %u after %u ms", st,
		 (unsigned)took);
	ok = copied(0, 0x100, 0x3000, 64) && REG(DEST(last)) != REG(DEST(last - 1)) &&
	     REG(DEST(last - 1)) == (uint32_t)DEVICE->regs[1].base + 0x3040;
	qt_check(ok, "the next request takes another channel");
	recovers();
	qt_run(300000);
	qt_check(copied(0, 0x100, 0x4000, 64) && REG(DEST(last)) == (uint32_t)DEVICE->regs[1].base + 0x4040 && memory_right(),
		 "when it has stopped it works again");

	/* The same while other channels are busy, which could be the reason. */
	qt_inject("dma", 0, ENABLED, bit, ~0u);
	qt_inject_skip(1);
	start = qt_now();
	mk_gio_start(0, 1, UDI_GIO_OP_READ, 0, b, 64);
	for (good = 0; !mk_gio_done(0, 1, &st, NULL) && good < 1000; good++) {
		if (!copied(0, 0x200, 0x5000, 64))
			break;
		qt_run(100000);
	}
	took = (qt_now() - start) / 1000000;
	qt_check(st == UDI_STAT_TIMEOUT && good > 50 && took >= 9900 && took <= 10400,
		 "while others work it gets %u ms", (unsigned)took);
	recovers();
	qt_run(300000);

	/* Gone, and reset by somebody else */
	qt_hold_interrupts(true);
	qt_inject("dma", 0, CONFIG, 0xffffffff, ~0u);
	st = get(0, 0, b, 64);
	recovers();
	qt_hold_interrupts(false);
	qt_run(300000);
	POKE(CONFIG, 0);
	st2 = get(0, 0, b, 64);
	qt_check(st == UDI_STAT_NOT_RESPONDING && st2 == UDI_OK, "registers that are gone: status %u. Later all is well", st);
	qt_hold_interrupts(true);
	mk_gio_start(0, 0, UDI_GIO_OP_READ, 0, b, 64);
	qt_run(1000);
	POKE(CONFIG, 0);
	ok = QT_WAIT(mk_gio_done(0, 0, &st, NULL), 500);
	qt_hold_interrupts(false);
	qt_check(ok && st == UDI_STAT_NOT_RESPONDING, "a controller that was reset meanwhile: status %u", st);
	qt_check(reads(0, 0x2222, 10000) && memory_right(), "none of this changed the memory");
	unbind();

	/* Unbind with a slow channel and requests in all others and the queue */
	qt_rescan();
	ready(1);
	qt_inject("dma", 0, ENABLED, bit, ~0u);
	qt_inject_skip(1);
	qt_hold_interrupts(true);
	for (i = 0; i < MK_GIO_SLOTS; i++)
		mk_gio_start(0, (int)i, UDI_GIO_OP_READ, 0, b, 64);
	qt_run(100);
	qt_after(600000, recovers);
	start = qt_now();
	unbind();
	took = (qt_now() - start) / 1000000;
	for (i = good = busy = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(0, (int)i, &st, NULL)) {
			good += st == UDI_STAT_TERMINATED;
			busy += st == UDI_STAT_BUSY;
		}
	qt_hold_interrupts(false);
	qt_check(good + busy == MK_GIO_SLOTS && good >= 8 && took >= 600 && took <= 1000,
		 "unbind ends %u requests, %u were refused before, and waits %u ms for the channel", good, busy, (unsigned)took);

	/* A channel in use, for good: it has nothing to transfer. */
	POKE(CONFIG, 1);
	POKE(CHANNEL(1), 1);
	qt_rescan();
	qt_check(!qt_bound("udi_pl08x") && REG(CHANNEL(1)) == 1 && REG(CONFIG) == 1, "a controller in use is left alone");
	POKE(CHANNEL(1), 0);
	POKE(CONFIG, 0);
	qt_rescan();
	ready(1);
	qt_check(reads(0, 1, 9000), "bound again, it works");
}

/* An unbind after each number of interrupts of a long copy */
static void cut_short(void)
{
	static struct copy c;
	unsigned st, i, k, good = 0, short_ = 0;
	unsigned long before;

	fill_memory(6);
	for (i = 0; i < 6; i++) {
		if (i)
			qt_rescan();
		if (mk_gio_units() != 1)
			qt_fatal("not bound");
		before = qt_interrupts(NULL);
		mk_gio_start(0, 0, PL08X_GIO_OP_COPY, 0, describe(&c, 1, 0xa0000, 0x90000), sizeof c);
		for (k = 0; k < 1000 && qt_interrupts(NULL) - before < i; k++)
			qt_poll();
		qt_unbind_start("udi_pl08x");
		good += QT_WAIT(qt_unbound(), 100) && mk_gio_done(0, 0, &st, NULL) && st == UDI_STAT_TERMINATED;
		short_ += memcmp(memory() + 0xa0000, want + 1, 0x90000) != 0;
	}
	qt_check(good == 6 && short_ == 6, "%u unbinds stop a copy after 0 to 5 of its 10 parts", good);
	qt_check(!memcmp(memory(), want, 0xa0000) && !memcmp(memory() + 0x130000, want + 0x130000, WINDOW - 0x130000 + AROUND),
		 "and nothing else has changed");
}

static void probe(void)
{
	ready(1);
	qt_check(DEVICE == &versatile_dma, "six wrong descriptions are refused");
	fill_memory(7);
	qt_check(reads(0, 99, 5000), "the right one works");
}

const struct qt_case qt_cases[] = {
	{ .name = "versatilepb", .board = &versatilepb, .devices = QT_DEVICES(&versatile_dma), .run = data },
	{ .name = "realview-pb-a8", .board = &realview_pb_a8, .devices = QT_DEVICES(&realview_dma), .run = data },
	{ .name = "mps2-an505", .board = &mps2_an505, .run = four,
	  .devices = QT_DEVICES(&an505_dma[0], &an505_dma[1], &an505_dma[2], &an505_dma[3]) },
	{ .name = "parallel-pl080", .board = &versatilepb, .devices = QT_DEVICES(&versatile_dma), .run = parallel },
	{ .name = "parallel-pl081", .board = &realview_pb_a8, .devices = QT_DEVICES(&realview_dma), .run = parallel },
	{ .name = "errors-pl080", .board = &versatilepb, .devices = QT_DEVICES(&versatile_dma), .run = errors,
	  .max_step_us = 10000 },
	{ .name = "errors-pl081", .board = &realview_pb_a8, .devices = QT_DEVICES(&realview_dma), .run = errors,
	  .max_step_us = 10000 },
	{ .name = "unbind", .board = &versatilepb, .devices = QT_DEVICES(&versatile_dma), .run = cut_short },
	{ .name = "masters", .board = &versatilepb, .devices = QT_DEVICES(&master2), .run = masters },
	{ .name = "one-master", .board = &realview_pb_a8, .devices = QT_DEVICES(&single), .run = one_master },
	{ .name = "probe", .board = &versatilepb, .run = probe,
	  .devices = QT_DEVICES(&versatile_dma, &other_cell, &cut, &deaf, &blind, &high, &across) },
	{0}
};
