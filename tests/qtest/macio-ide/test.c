/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_macio_ide on both ATA cells of the mac-io chips of two Macintoshes. The
 * test compares what the drives return and what arrives in the image files
 * with bytes that it computes, and reads the DBDMA commands of a transfer.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "qtest.h"
#define SCSIMAP_PASSTHRU
#include "../../../udiref-2001-09-30/mapper/common/disk/smap_disk.h"

/* ---- the boards ----------------------------------------------------------- */

/* The chip is a PCI device. The firmware would give it its address. */
#define MACIO	0x88000000u	/* in the window of both host bridges */
static void mac99_setup(void)
{
	/* UniNorth selects device 12 by bit 12, and the lower three bits of the
	 * offset by the address of the data. */
	qt_write(0xf2800000, 4, QT_LITTLE, 1 << 12 | 0x10);
	qt_write(0xf2c00000, 4, QT_LITTLE, MACIO);
	qt_write(0xf2800000, 4, QT_LITTLE, 1 << 12);
	qt_write(0xf2c00004, 2, QT_LITTLE, 6);
}
static void g3beige_setup(void)
{
	qt_write(0xfec00000, 4, QT_LITTLE, 0x80008010);
	qt_write(0xfee00000, 4, QT_LITTLE, MACIO);
	qt_write(0xfec00000, 4, QT_LITTLE, 0x80008004);
	qt_write(0xfee00000, 2, QT_LITTLE, 6);
}
#define BOARD(m, pic) { .name = #m, .qemu = "ppc", .machine = #m, .ram_size = 64 << 20,	\
	.args = QT_LIST("-audiodev", "none,id=silent"), .setup = m##_setup, .intercept = { .path = (pic) } }
static const struct qt_board mac99 = BOARD(mac99, "/machine/unattached/device[8]/pic");
static const struct qt_board g3beige = BOARD(g3beige, "/machine/unattached/device[3]/pic");

/* With a 64-bit CPU, mac99 has another host bridge, the U3. */
static void u3_setup(void)
{
	qt_write(0xf0800000, 4, QT_LITTLE, 1 << 12 | 0x10);
	qt_write(0xf0c00000, 4, QT_LITTLE, MACIO);
	qt_write(0xf0800000, 4, QT_LITTLE, 1 << 12);
	qt_write(0xf0c00004, 2, QT_LITTLE, 6);
}
static const struct qt_board mac99_u3 = {
	.name = "mac99", .qemu = "ppc64", .machine = "mac99", .ram_size = 64 << 20, .setup = u3_setup,
	.args = QT_LIST("-audiodev", "none,id=silent"), .intercept = { .path = "/machine/unattached/device[4]/pic" },
};

/* The two cells. Channel 0x16 or 0x1a of the DBDMA controller belongs to each,
 * and an input of the interrupt controller. */
#define CELL0		(MACIO + 0x20000)
#define CELL1		(MACIO + 0x21000)
#define CELL(at)	{ .base = (at), .size = 0x1000, .widths = 1 | 2 | 4 }
#define DBDMA(channel)	{ .base = MACIO + 0x8000 + 0x80 * (channel), .size = 0x80, .widths = 4 }
#define DMA0		(MACIO + 0x8000 + 0x80 * 0x16)
#define IRQ0		0x0d
#define IRQ1		0x0e
#define HEATHROW	.compatible = { "heathrow-ata" }
#define KEYLARGO	.compatible = { "keylargo-ata" }

static const struct qt_device heathrow0 = {
	.name = "ide@20000", HEATHROW, .regs = { CELL(CELL0), DBDMA(0x16) }, .irqs = { QT_LINE(IRQ0) },
}, heathrow1 = {
	.name = "ide@21000", HEATHROW, .regs = { CELL(CELL1), DBDMA(0x1a) }, .irqs = { QT_LINE(IRQ1) },
}, keylargo0 = {
	.name = "ata-3@20000", KEYLARGO, .regs = { CELL(CELL0), DBDMA(0x16) }, .irqs = { QT_LINE(IRQ0) },
}, keylargo1 = {
	.name = "ata-3@21000", KEYLARGO, .regs = { CELL(CELL1), DBDMA(0x1a) }, .irqs = { QT_LINE(IRQ1) },
};

/* Incomplete, or of another kind than QEMU's. */
static const struct qt_device no_dbdma = {
	.name = "ide@20000", HEATHROW, .regs = { CELL(CELL0) }, .irqs = { QT_LINE(IRQ0) },
}, no_interrupt = {
	.name = "ide@20000", HEATHROW, .regs = { CELL(CELL0), DBDMA(0x16) },
}, ultra_cell = {
	.name = "/pci/mac-io/ata-4@20000", KEYLARGO, .regs = { CELL(CELL0), DBDMA(0x16) }, .irqs = { QT_LINE(IRQ0) },
}, unknown_cell = {
	.name = "ide@20000", .compatible = { "test,ata", "keylargo-ata" }, .regs = { CELL(CELL0), DBDMA(0x16) },
	.irqs = { QT_LINE(IRQ0) },
}, short_heathrow = {
	.name = "short-heathrow", HEATHROW, .regs = { { .base = CELL0, .size = 0x200 }, DBDMA(0x16) },
}, short_keylargo = {
	.name = "ata-3@short", KEYLARGO, .regs = { { .base = CELL0, .size = 0x300 }, DBDMA(0x16) },
}, no_registers = {
	.name = "no-registers", HEATHROW,
}, ohare = {
	.name = "ohare", .compatible = { "ohare-ata" }, .regs = { CELL(CELL0), DBDMA(0x16) },
};

/* Someone else's interrupt on the line of the drive. */
static bool foreign;
static bool either(void) { return foreign || qt_line_level(IRQ0); }
static const struct qt_device shared_line = {
	.name = "ata-3@20000", KEYLARGO, .regs = { CELL(CELL0), DBDMA(0x16) }, .irqs = { QT_ASSERTED(either) },
};

/* ---- media ----------------------------------------------------------------- */

#define SECTOR		512u
#define MOST		SMAP_MAX_XFER
#define DISK_SECTORS	3001u
#define CARD_SECTORS	2003u
#define CD_BLOCKS	517u
#define BIG_SECTORS	(0x10000000u + 5000)	/* 128 GiB and a little more */
#define END		256u			/* sectors with data around its 2^28 */
#define BAD_READ	1600u			/* sectors of the disk that fail once */
#define BAD_WRITE	1700u

enum { DISK, CARD, CD, BIG, N_MEDIA };
static struct medium {
	const char *ident;
	unsigned block, blocks;
	uint8_t data[DISK_SECTORS * SECTOR];	/* what it should hold */
	int unit;
} media[N_MEDIA] = {
	{ .ident = "ATA QEMU HARDDISK", .block = SECTOR, .blocks = DISK_SECTORS },
	{ .ident = "ATA QEMU MICRODRIVE", .block = SECTOR, .blocks = CARD_SECTORS },
	{ .ident = "QEMU QEMU DVD-ROM", .block = 2048, .blocks = CD_BLOCKS },
	{ .ident = "ATA QEMU HARDDISK", .block = SECTOR, .blocks = BIG_SECTORS },
};
static uint8_t got[N_MEDIA][MOST + 16];

static void make(int k, const char *name)
{
	struct medium *m = &media[k];
	uint8_t bit = 0x10;
	size_t size = m->blocks * m->block;

	qt_pattern(m->data, size, 1 + k);
	qt_save(name, m->data, size);
	bit ^= m->data[5 * m->block + 7];
	if (qt_fault(k == CD ? "changed-cd" : "changed-disk") && k != CARD)
		qt_patch(name, 5 * m->block + 7, &bit, 1);
}

static void prepare(void)
{
	make(DISK, "disk.img");
	make(CARD, "card.img");
	make(CD, "cd.iso");
}

static void prepare_big(void)
{
	struct medium *m = &media[BIG];

	/* data[] holds the sectors from 2^28 - END / 2 on */
	qt_pattern(m->data, END * SECTOR, 1 + BIG);
	qt_save_sparse("big.img", "", 0, (uint64_t)BIG_SECTORS * SECTOR);
	qt_patch("big.img", (uint64_t)(0x10000000 - END / 2) * SECTOR, m->data, END * SECTOR);
}

/* The unit number of a medium. */
static bool ready(int k)
{
	unsigned u, size, low, high, flags;
	char ident[40];

	media[k].unit = -1;
	for (u = 0; u < smap_units(); u++)
		if (!smap_info(u, &size, &low, &high, &flags) && !(flags & SMAP_GONE) && !high &&
		    low == media[k].blocks && size == media[k].block && !smap_ident(u, ident, sizeof ident) &&
		    !strncmp(ident, media[k].ident, strlen(media[k].ident)))
			media[k].unit = (int)u;
	return media[k].unit >= 0;
}

static bool wait_ready(int k)
{
	return qt_check(QT_WAIT(ready(k), 5000), "\"%s\" with %u blocks of %u bytes", media[k].ident, media[k].blocks,
			media[k].block);
}

static int finish(int k, unsigned *sense)
{
	int r = -7;

	*sense = 0;
	(void)QT_WAIT((r = smap_poll(media[k].unit, sense)) != -7, 60000);
	return r;
}

static int start(int k, unsigned lba, unsigned count)
{
	memset(got[k], 0xee, sizeof got[k]);
	return smap_start(media[k].unit, SMAP_OP_READ, lba, 0, count, got[k]);
}

/* The bytes of a read that has ended, and none behind them. */
static bool right(int k, unsigned lba, unsigned count)
{
	const struct medium *m = &media[k];
	unsigned i, size = count * m->block;

	if (memcmp(got[k], m->data + lba * m->block, size))
		return false;
	for (i = size; i < sizeof got[k]; i++)
		if (got[k][i] != 0xee)
			return false;
	return true;
}

static bool reads(int k, unsigned lba, unsigned count)
{
	unsigned sense;

	return !start(k, lba, count) && finish(k, &sense) == (int)count && right(k, lba, count);
}

/* A write of new bytes, which data[] then has too. Returns what the client got. */
static int writes(int k, unsigned lba, unsigned count, unsigned seed, unsigned *sense)
{
	static uint8_t bytes[MOST];
	struct medium *m = &media[k];
	int r;

	qt_pattern(bytes, count * SECTOR, seed);
	r = smap_start(m->unit, SMAP_OP_WRITE, lba, 0, count, bytes);
	if (!r)
		r = finish(k, sense);
	if (r == (int)count)
		memcpy(m->data + lba * SECTOR, bytes, count * SECTOR);
	return r;
}

/* The image file is what data[] says. */
static bool on_medium(int k, const char *name)
{
	static uint8_t file[sizeof media[0].data];
	size_t size = media[k].blocks * media[k].block;

	qt_qemu_finish();
	qt_load(name, 0, file, size);
	return !memcmp(file, media[k].data, size);
}

/* A CDB of the test's own. */
static int command(int k, unsigned op, unsigned lba, unsigned count, unsigned size, unsigned *sense)
{
	uint8_t cdb[12] = { (uint8_t)op, 0, (uint8_t)(lba >> 24), (uint8_t)(lba >> 16), (uint8_t)(lba >> 8),
			    (uint8_t)lba, 0, 0, (uint8_t)count };
	unsigned actual;

	if (op == 0xa8) {
		cdb[9] = (uint8_t)count;
		cdb[8] = 0;
	} else
		cdb[7] = (uint8_t)(count >> 8);
	memset(got[k], 0xee, sizeof got[k]);
	return smap_cdb(media[k].unit, cdb, op == 0xa8 ? 12 : 10, size ? 1 : 0, got[k], size, &actual, sense);
}

/* ---- checks ------------------------------------------------------------------ */

static uint32_t timing(uint32_t cell) { return (uint32_t)qt_read(cell + 0x200, 4, QT_LITTLE); }
static uint32_t dbdma(unsigned reg) { return (uint32_t)qt_read(DMA0 + reg, 4, QT_LITTLE); }

/* The first blocks of a medium, or all, in reads of many sizes. */
static unsigned read_some(int k, unsigned blocks)
{
	unsigned most = MOST / media[k].block, lba, n, count = 0;

	for (lba = 0; lba < blocks; lba += n, count++) {
		n = count % 3 ? 1 + count * 37 % most : most;
		if (n > blocks - lba)
			n = blocks - lba;
		if (!reads(k, lba, n)) {
			qt_log("%s: %u+%u is wrong", media[k].ident, lba, n);
			return 0;
		}
	}
	return count;
}
static unsigned read_all(int k) { return read_some(k, media[k].blocks); }

static void contents(int k, const char *device)
{
	unsigned long interrupts = qt_interrupts(device);
	uint64_t since = qt_now();
	unsigned n = read_all(k);

	interrupts = qt_interrupts(device) - interrupts;
	qt_check(n, "%s: all %u blocks are right, in %u reads", media[k].ident, media[k].blocks, n);
	qt_check(interrupts >= n && qt_now() - since < n * 2000000ull, "%lu interrupts, %u us for each read",
		 interrupts, n ? (unsigned)((qt_now() - since) / n / 1000) : 0);
}

/* The last transfer was 32 KiB: a command, written back, and a STOP. */
static void commands(unsigned op)
{
	uint32_t stop = dbdma(0x0c);
	const uint8_t *c = qt_ram(stop - 16, 2 * 16);

	qt_check(c[0] == 0 && c[1] == 0x80 && c[2] == 0 && c[3] == op && c[12] == 0 && c[13] == 0 && c[15] == 0x84 &&
		 c[16 + 3] == 0x70 && !(dbdma(4) & 0x8c00),
		 "the DBDMA command %02x for 32 KiB is done, the channel has stopped", op);
}

static void bounds(int k)
{
	unsigned end = media[k].blocks, size = media[k].block, sense = 0;
	int r = command(k, 0x28, end, 1, size, &sense);

	qt_check(r == -4 && sense == 0x052100, "%s: a read past the end: %d, sense %06x", media[k].ident, r, sense);
	r = command(k, 0xa8, end - 1, 2, 2 * size, &sense);
	qt_check(r == -4 && sense == 0x052100 && reads(k, end - 1, 1), "one across it: %d, sense %06x", r, sense);
	qt_check(!command(k, 0xa8, 3, 7, 7 * size, &sense) && right(k, 3, 7), "READ(12)");
	if (k != CD)
		qt_check(!command(k, 0x2f, 1000, 300, 0, &sense), "VERIFY of 300 blocks");
}

/* Each cell, and the two drives of one, at the same time. */
static void together(void)
{
	unsigned round, sense, lba[CD + 1], good = 0;
	int k;

	for (round = 0; round < 12; round++) {
		for (k = DISK; k <= CD; k++) {
			lba[k] = (round * 331 + 17) % (media[k].blocks - 32);
			(void)start(k, lba[k], 32);
		}
		for (k = DISK; k <= CD; k++)
			good += finish(k, &sense) == 32 && right(k, lba[k], 32);
	}
	qt_check(good == 36, "%u of 36 reads from three drives at a time", good);
}

static const struct { unsigned lba, count; } places[] = { { 0, 1 }, { 7, 13 }, { 100, 128 }, { 150, 3 }, { 1998, 5 } };
#define N_PLACES (sizeof places / sizeof *places)

static bool arm(int k)
{
	char ident[40];

	return !smap_ident(media[k].unit, ident, sizeof ident) &&
	       !smap_arm_write(media[k].unit, media[k].blocks, 0, ident);
}

static void writing(int k, const char *name, unsigned blocks)
{
	unsigned i, sense = 0, good = 0;

	if (!qt_check(arm(k), "writes to \"%s\" are allowed", media[k].ident))
		return;
	for (i = 0; i < N_PLACES; i++)
		good += writes(k, places[i].lba, places[i].count, 100 + 10 * k + i, &sense) == (int)places[i].count;
	if (qt_fault("changed-write"))
		media[k].data[103 * SECTOR + 9] ^= 1;
	qt_check(good == N_PLACES && read_some(k, blocks), "%u writes, %u blocks read back", good, blocks);
	qt_check(!smap_flush(media[k].unit, &sense) && on_medium(k, name), "%s holds them and nothing else changed",
		 name);
}

/* A failed DMA read of a macio disk has UNC and IDNF in QEMU, which is a medium
 * error, and one with PIO ABRT, which is an aborted command. */
static void bad_blocks(unsigned expected)
{
	unsigned sense = 0;
	int r = start(DISK, BAD_READ - 10, 20);

	if (!r)
		r = finish(DISK, &sense);
	qt_check(r == -4 && sense == expected, "a read of a bad block: %d, sense %06x", r, sense);
	qt_check(reads(DISK, BAD_READ - 10, 20), "the next one works");
	r = writes(DISK, BAD_WRITE, 1, 200, &sense);
	qt_check(r == -4 && sense == 0x0b0000, "a write of a bad block: %d, sense %06x", r, sense);
	qt_check(writes(DISK, BAD_WRITE, 1, 200, &sense) == 1 && reads(DISK, BAD_WRITE - 1, 3), "the next one works");
}

/* The driver has given the first drive its command, and does not see what that
 * does with it: no interrupt arrives, and the drive looks busy. */
static const char *held;
static void release(void)
{
	qt_inject(held, 0, 0x70, 0, 0);
	qt_hold_interrupts(false);
}
static bool hold(const char *device)
{
	held = device;
	while (qt_poll())
		;
	qt_inject(device, 0, 0x70, 0x80, 10000000);
	qt_run(20000);
	return true;
}

static void timeout(const char *device)
{
	unsigned sense = 0;
	uint64_t since = qt_now();
	int r;

	qt_hold_interrupts(true);
	(void)start(DISK, 128, 64);
	(void)start(CARD, 5, 9);
	hold(device);
	qt_after(21000000, release);
	r = finish(DISK, &sense);
	since = (qt_now() - since) / 1000000;
	qt_check(r < 0 && since >= 20000, "a read of a drive that hangs fails (%d, after %u ms)", r, (unsigned)since);
	r = finish(CARD, &sense);
	qt_check(r == 9 && right(CARD, 5, 9), "the other drive's request, which waited, does not (%d)", r);
	qt_check(reads(DISK, 128, 128) && timing(CELL0) == 0x11800, "the drive works after the reset");
}

static void medium_out(void)
{
	unsigned sense = 0;
	int r;

	(void)qt_qmp("{'execute': 'eject', 'arguments': {'id': 'cd0', 'force': true}}");
	r = start(CD, 0, 32);
	if (!r)
		r = finish(CD, &sense);
	qt_check(r == -4 && (sense == 0x023a00 || sense == 0x062800), "a read without a medium: %d, sense %06x", r,
		 sense);
}

/* FLUSH CACHE commands that QEMU's drives have completed. */
static unsigned flushes(void)
{
	static const char key[] = "\"flush_operations\": ";
	const char *p = qt_qmp("{'execute': 'query-blockstats'}");
	unsigned n, sum = 0;

	while ((p = strstr(p, key)) != NULL) {
		p += strlen(key);
		if (sscanf(p, "%u", &n) == 1)
			sum += n;
	}
	return sum;
}

/* A write that nothing flushed, then a read that the drive takes its time for
 * and one that waits behind it, whose client is the first to go. */
static void unbind(const char *device)
{
	unsigned sense = 0, before;
	int a, b;

	before = flushes();
	qt_check(writes(CARD, 500, 9, 300, &sense) == 9 && flushes() == before, "a write that is not flushed");
	qt_hold_interrupts(true);
	qt_check(!start(CARD, 450, 64) && !start(DISK, 450, 64), "two reads begin");
	hold(device);
	qt_unbind_start("macio_ide");
	qt_run(20000);
	b = finish(DISK, &sense);
	qt_check(b < 0 && b != -7 && right(DISK, 0, 0), "the one that waits fails (%d)", b);
	qt_check(smap_poll(media[CARD].unit, &sense) == -7 && !qt_unbound(), "the unbind waits for the other");
	release();
	a = finish(CARD, &sense);
	qt_check(a == 64 && right(CARD, 450, 64), "that one has its data (%d)", a);
	qt_check(QT_WAIT(qt_unbound(), 5000) && !qt_bound("macio_ide"), "unbound");
	/* bad_blocks() has left a write on the disk, too. */
	before = flushes() - before;
	qt_check(before == 2, "the caches of disk and card were written back (%u)", before);
	qt_check(on_medium(CARD, "card.img") && on_medium(DISK, "disk.img") && on_medium(CD, "cd.iso"),
		 "all writes and nothing else are in the images");
	/* The drive's interrupt is off: IDENTIFY raises none. */
	qt_write(CELL0 + 0x70, 1, QT_LITTLE, 0xec);
	qt_run(1000);
	qt_check((qt_read(CELL0 + 0x160, 1, QT_LITTLE) & 0x88) == 0x08 && !qt_line_level(IRQ0),
		 "%s: the line stays silent afterwards", device);
}

static void board(const char *first, const char *second)
{
	if (!qt_check(qt_bound("macio_ide") == 2, "both cells are bound") || !wait_ready(DISK) || !wait_ready(CARD) ||
	    !wait_ready(CD))
		return;
	/* At 33 MHz, multiword DMA mode 2 has 3 periods active and 1 of recovery,
	 * and mode 1, which is all that the card can do, 3 and 2. */
	contents(DISK, first);
	qt_check(timing(CELL0) == 0x11800, "timing %08x", timing(CELL0));
	contents(CARD, first);
	qt_check(timing(CELL0) == 0x21800, "timing %08x", timing(CELL0));
	contents(CD, second);
	qt_check(timing(CELL1) == 0x11800, "timing %08x", timing(CELL1));
	qt_check(reads(DISK, 40, 128), "read 64 KiB");
	commands(0x30);
	bounds(DISK);
	bounds(CARD);
	bounds(CD);
	together();
	writing(DISK, "disk.img", DISK_SECTORS);
	writing(CARD, "card.img", CARD_SECTORS);
	{
		unsigned sense;

		qt_check(writes(DISK, 1000, 128, 90, &sense) == 128, "write 64 KiB");
		commands(0x10);
	}
	bad_blocks(0x031100);
	timeout(first);
	medium_out();
	unbind(first);
}
static void run_g3beige(void) { board("ide@20000", "ide@21000"); }
static void run_mac99(void) { board("ata-3@20000", "ata-3@21000"); }

/* ---- the other cases ----------------------------------------------------------- */

/* A cell without its DBDMA channel. */
static void pio(void)
{
	unsigned long before;
	uint64_t since;

	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(DISK) || !wait_ready(CD))
		return;
	/* Every word is a message to QEMU, so not all of it. For a disk, a list
	 * looks for the next sector itself and takes most interrupts away. The CD
	 * has one for each block of data, at most 3584 bytes. */
	qt_check(read_some(DISK, 700), "700 sectors are right");
	before = qt_interrupts(NULL);
	since = qt_now();
	qt_check(read_some(CD, 100), "100 blocks of the CD are right");
	since = (qt_now() - since) / 1000;
	before = qt_interrupts(NULL) - before;
	qt_check(before >= 100 * 2048 / 3584 && since < before * 2000, "in %u us, with %lu interrupts", (unsigned)since,
		 before);
	bounds(DISK);
	bounds(CD);
	writing(DISK, "disk.img", 300);
	bad_blocks(0x0b0000);
	qt_check(dbdma(0x0c) == 0, "the DBDMA channel was not used");
	qt_unbind("macio_ide");
}

/* The tick finds the end of every command. */
static void polled(void)
{
	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(DISK) || !wait_ready(CD))
		return;
	qt_check(read_all(DISK) && read_all(CD), "disk and CD are right");
	qt_check(reads(DISK, 40, 128), "read 64 KiB");
	commands(0x30);
	writing(DISK, "disk.img", DISK_SECTORS);
	qt_check(!qt_interrupts(NULL), "without an interrupt");
	qt_unbind("macio_ide");
}

static void ultra(void)
{
	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(DISK))
		return;
	/* 5 and 3 periods of 15 ns */
	qt_check(timing(CELL0) == 0x19400, "timing %08x", timing(CELL0));
	qt_check(read_all(DISK) && dbdma(0x0c), "the disk is right, with DMA");
	qt_unbind("macio_ide");
}

static void unknown(void)
{
	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(DISK))
		return;
	qt_check(read_all(DISK) && !dbdma(0x0c) && !timing(CELL0),
		 "the disk is right, without DMA and with the firmware's timing");
	qt_unbind("macio_ide");
}

/* Sectors around and beyond 2^28 need 48-bit commands. */
static void big(void)
{
	static const struct { int from; unsigned count; } parts[] = {
		{ -128, 128 }, { -128, 1 }, { -1, 1 }, { -1, 2 }, { -64, 128 }, { 0, 1 }, { 0, 128 }, { 127, 1 }
	};
	struct medium *m = &media[BIG];
	unsigned i, sense, good = 0;
	uint8_t end[SECTOR];

	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(BIG))
		return;
	for (i = 0; i < sizeof parts / sizeof *parts; i++) {
		int r = start(BIG, 0x10000000u + (unsigned)parts[i].from, parts[i].count);

		if (!r)
			r = finish(BIG, &sense);
		good += r == (int)parts[i].count &&
			!memcmp(got[BIG], m->data + ((int)END / 2 + parts[i].from) * (int)SECTOR, parts[i].count * SECTOR);
	}
	qt_check(good == i, "%u of %u reads around sector 2^28", good, i);
	qt_pattern(end, sizeof end, 77);
	qt_check(arm(BIG) && smap_write(m->unit, BIG_SECTORS - 1, 0, 1, end, &sense) == 1 &&
		 !smap_flush(m->unit, &sense), "a write of the last sector");
	qt_unbind("macio_ide");
	qt_load("big.img", (uint64_t)(BIG_SECTORS - 1) * SECTOR, got[0], SECTOR);
	qt_check(!memcmp(got[0], end, SECTOR), "it is in the image");
}

/* Trouble that QEMU does not make: false values in the registers. */
static void trouble(void)
{
	unsigned sense = 0, i, good = 0;
	int r;

	held = "ide@20000";
	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(DISK) || !wait_ready(CD))
		return;
	/* The channel has died when the drive is done. */
	qt_hold_interrupts(true);
	r = start(DISK, 3, 5);
	while (qt_poll())
		;
	qt_inject("ide@20000", 1, 0x04, 0x8800, 1);
	qt_hold_interrupts(false);
	if (!r)
		r = finish(DISK, &sense);
	qt_check(r == -4 && sense == 0x0b4700 && !qt_injections_left(), "a dead DBDMA channel: %d, sense %06x", r,
		 sense);
	qt_check(reads(DISK, 3, 5), "the next read works");

	/* The channel says that it moved less than the command asked for, or it
	 * has not written the command back at all. */
	for (i = 0; i < 2; i++) {
		uint8_t *c;

		qt_hold_interrupts(true);
		r = start(DISK, 3, 5);
		while (qt_poll())
			;
		qt_qemu_finish();
		c = qt_ram(dbdma(0x0c) - 16, 16);
		good = c[0] == 0 && c[1] == 5 * SECTOR >> 8 && !c[12] && !c[13] && c[15] == 0x84;
		if (i)
			c[14] = c[15] = 0;
		else
			c[13] = 2;
		qt_hold_interrupts(false);
		if (!r)
			r = finish(DISK, &sense);
		qt_check(good && r == -4 && sense == 0x0b4700, "%s: %d, sense %06x",
			 i ? "a DBDMA command without a status" : "512 bytes that did not arrive", r, sense);
		qt_check(reads(DISK, 3, 5), "the next read works");
	}
	good = 0;

	qt_inject("ide@20000", 0, 0x70, 0xff, 2000000);
	qt_after(12000000, release);
	r = start(DISK, 3, 5);
	if (!r)
		r = finish(DISK, &sense);
	qt_check(r < 0, "a drive that is busy for 12 s: %d", r);
	qt_check(reads(DISK, 3, 5) && reads(CD, 3, 5), "it works again");

	/* A channel that does not stop: PIO from now on. */
	qt_inject("ide@20000", 1, 0x04, 0x8400, 2000000);
	r = start(DISK, 3, 5);
	if (!r)
		r = finish(DISK, &sense);
	qt_check(r == -4 && sense == 0x0b4700, "a DBDMA channel that does not stop: %d, sense %06x", r, sense);
	for (i = 0; i < 5; i++)
		good += reads(DISK, 10 * i, 9) && reads(CD, i, 9);
	qt_check(good == 5, "%u of 5 reads without it", good);
	release();
	qt_unbind("macio_ide");
}

/* A drive that answers too early or wrongly, without DMA and seen on the tick
 * only. Status and the task file are read once in each look at the drive. */
static void strange(void)
{
	const char *device = "ide@20000";
	unsigned sense = 0;
	int r;

	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(DISK) || !wait_ready(CD))
		return;
	qt_hold_interrupts(true);
	/* For 400 ns after a command, Status still has its old value: "ready". The
	 * driver spends that time with Alternate Status and ignores the value. */
	qt_inject(device, 0, 0x160, 0x50, 2);
	qt_check(reads(DISK, 9, 1) && !qt_injections_left(), "the old Status after a command is ignored");
	/* once for the drive, the command, the packet and the data */
	qt_inject(device, 0, 0x160, 0x50, 4);
	qt_check(reads(CD, 9, 1) && !qt_injections_left(), "also after a packet and a block of data");

	/* The packet has gone. Then the drive announces 65280 bytes, not 2048. */
	r = start(CD, 20, 1);
	while (qt_poll())
		;
	qt_inject(device, 0, 0x50, 0xff, 1);
	if (!r)
		r = finish(CD, &sense);
	qt_check(r == 1 && right(CD, 20, 1) && !qt_injections_left(), "more bytes than the client has room for: %d", r);

	/* It asks for data although the command reads. */
	r = start(CD, 30, 1);
	while (qt_poll())
		;
	qt_inject(device, 0, 0x20, 0, 1);
	if (!r)
		r = finish(CD, &sense);
	qt_check(r == -4 && sense == 0x0b0000 && right(CD, 0, 0) && !qt_injections_left(),
		 "data in the wrong direction: %d, sense %06x", r, sense);
	qt_check(reads(CD, 30, 3) && reads(DISK, 30, 3), "both drives work after the reset");
	qt_hold_interrupts(false);
	qt_unbind("macio_ide");
}

static void shared(void)
{
	unsigned long unclaimed;

	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(DISK))
		return;
	(void)qt_unclaimed();
	foreign = true;
	(void)qt_poll();
	foreign = false;
	unclaimed = qt_unclaimed();
	qt_check(unclaimed, "an interrupt of another device is not claimed (%lu)", unclaimed);
	contents(DISK, NULL);
	qt_unbind("macio_ide");
}

static void empty(void)
{
	qt_check(qt_bound("macio_ide") == 1, "bound without a drive");
	qt_run(3000000);
	qt_check(!smap_units(), "no unit");
	qt_unbind("macio_ide");
}

static void refused(void)
{
	qt_check(!qt_bound("macio_ide") && !smap_units(), "none is bound");
}

static void again(void)
{
	if (!qt_check(qt_bound("macio_ide") == 1, "bound") || !wait_ready(DISK))
		return;
	qt_check(read_all(DISK), "the disk is right");
	qt_unbind("macio_ide");
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("macio_ide") == 1, 5000), "bound again");
	if (wait_ready(DISK))
		qt_check(read_all(DISK), "the disk is right again");
	qt_unbind("macio_ide");
}

#define DRIVE_DISK(more) "-drive", "if=none,id=disk,format=raw,file.driver=blkdebug,file.image.driver=file,"	\
	"file.image.filename={dir}/disk.img" more, "-device", "ide-hd,id=hd0,drive=disk,bus=ide.0,unit=0"
/* From the first flush on, one read and one write fail. */
#define ONCE(n, event, sector) ",file.inject-error." #n ".event=" event ",file.inject-error." #n ".sector=" sector	\
	",file.inject-error." #n ".state=2,file.inject-error." #n ".once=on"
#define BAD	",file.set-state.0.event=flush_to_disk,file.set-state.0.new_state=2"				\
	ONCE(0, "read_aio", "1600") ONCE(1, "write_aio", "1700")
#define DRIVE_CARD "-drive", "if=none,id=card,format=raw,file={dir}/card.img", "-device", "ide-cf,drive=card,bus=ide.0,unit=1"
#define DRIVE_CD(bus) "-drive", "if=none,id=cdrom,format=raw,readonly=on,file={dir}/cd.iso", "-device",		\
	"ide-cd,id=cd0,drive=cdrom," bus
#define FAST .max_step_us = 10000
#define ONE(n, b, d, f) { .name = (n), .board = &(b), .devices = QT_DEVICES(&(d)), .prepare = prepare, .run = (f),	\
	.args = QT_LIST(DRIVE_DISK(BAD), DRIVE_CD("bus=ide.0,unit=1")), FAST }

const struct qt_case qt_cases[] = {
	{ .name = "g3beige", .board = &g3beige, .devices = QT_DEVICES(&heathrow0, &heathrow1), .prepare = prepare,
	  .run = run_g3beige, .args = QT_LIST(DRIVE_DISK(BAD), DRIVE_CARD, DRIVE_CD("bus=ide.1,unit=0")), FAST },
	{ .name = "mac99", .board = &mac99, .devices = QT_DEVICES(&keylargo0, &keylargo1), .prepare = prepare,
	  .run = run_mac99, .args = QT_LIST(DRIVE_DISK(BAD), DRIVE_CARD, DRIVE_CD("bus=ide.1,unit=0")), FAST },
	ONE("pio", g3beige, no_dbdma, pio),
	ONE("polled", g3beige, no_interrupt, polled),
	ONE("ultra", mac99, ultra_cell, ultra),
	ONE("unknown", mac99, unknown_cell, unknown),
	ONE("trouble", g3beige, heathrow0, trouble),
	ONE("strange", g3beige, no_dbdma, strange),
	ONE("shared", mac99, shared_line, shared),
	ONE("again", mac99, keylargo0, again),
	ONE("ppc64", mac99_u3, keylargo0, again),
	{ .name = "big", .board = &g3beige, .devices = QT_DEVICES(&heathrow0), .prepare = prepare_big, .run = big,
	  .args = QT_LIST("-drive", "if=none,id=big,format=raw,file={dir}/big.img", "-device",
			  "ide-hd,drive=big,bus=ide.0,unit=1") },
	{ .name = "empty", .board = &g3beige, .devices = QT_DEVICES(&heathrow0), .run = empty },
	{ .name = "refused", .board = &g3beige, .run = refused,
	  .devices = QT_DEVICES(&short_heathrow, &short_keylargo, &no_registers, &ohare) },
	{0}
};
