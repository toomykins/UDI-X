/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_fdc on the PC's own floppy disk controller. The images and the pattern
 * seeds are those of run.sh and drive.py. */
#define UDI_VERSION		0x101
#define UDI_X_BLK_VERSION	0x091
#include <udi.h>
#include <udi_x_blk.h>
#include "group.h"
#include "mk_udi.h"
#include "fdmap.h"

#define MS	20000UL
#define CHUNK	128U		/* blocks */
#define BYTES	(CHUNK * 512U)
#define IRQ	6

/* The controller's output register, and the 8237's mask as QEMU shows it. */
#define DOR	0x3F2
#define MASK	0x09
#define PIC_MASK 0x21

static mk_u8 out[BYTES + 512], in[FD_SLOTS][BYTES];

static int
is(const char *variant)
{
	return udi_strcmp(mk_variant(), variant) == 0;
}

static void
fill(mk_u8 *p, mk_u32 seed, mk_u32 first, mk_u32 bytes)
{
	mk_u32 i;

	for (i = 0; i < bytes; i++)
		p[i] = mk_pattern(seed, first + i);
}

static unsigned
rw(int unit, unsigned op, mk_u32 lba, mk_u32 count, mk_u8 *data)
{
	struct fd_io io = { .op = op, .lba = lba, .count = count, .data = data };

	if (op == UDI_X_BLK_OP_WRITE)
		io.bytes = count * 512;
	return fd_io(unit, &io, MS);
}

/* The whole disk against the pattern of its image. */
static int
compare(int unit, mk_u32 seed, mk_u32 blocks)
{
	mk_u32 lba, n, i, b;
	unsigned st;

	for (lba = 0; lba < blocks; lba += n) {
		n = blocks - lba < CHUNK ? blocks - lba : CHUNK;
		st = rw(unit, UDI_X_BLK_OP_READ, lba, n, in[0]);
		if (st != UDI_OK)
			return mk_fail("fdc drive %d: block %u: status %x", unit, lba, st);
		for (i = 0; i < n * 512; i++) {
			b = lba * 512 + i;
			if (in[0][i] != mk_pattern(seed, b))
				return mk_fail("fdc drive %d: wrong byte %u in block %u", unit,
					       b % 512, b / 512);
		}
	}
	return 1;
}

/* What the driver says about the disk, and then all of it. */
static int
disk(int unit, const char *name, mk_u32 seed, mk_u32 blocks, mk_u32 cylinder, int read_only)
{
	struct fd_info info;
	unsigned st = fd_ask(unit, &info, MS);
	mk_u32 flags = UDI_X_BLK_F_REMOVABLE | UDI_X_BLK_F_ROTATIONAL |
		       (read_only ? UDI_X_BLK_F_READ_ONLY : 0);

	if (st != UDI_OK || info.blocks != blocks || info.block_size != 512 ||
	    info.opt_transfer != cylinder || info.flags != flags ||
	    info.max_transfer != CHUNK || info.queue != 4 || info.gen == 0)
		return mk_fail("fdc drive %d, %s: status %x, %u blocks, %u per cylinder, "
			       "flags %x", unit, name, st, info.blocks, info.opt_transfer,
			       info.flags);
	return compare(unit, seed, blocks) &&
	       mk_pass("fdc drive %d: %s: %u blocks%s read", unit, name, blocks,
		       read_only ? ", write-protected," : "");
}

/* In a different disk, or none. The old generation is refused, and there is an
 * event. */
static int
change(int unit, const char *request, unsigned expected)
{
	struct fd_info before, after;
	struct fd_io io = { .op = UDI_X_BLK_OP_READ, .count = 1, .data = in[0] };
	unsigned events = fd_events(unit), st;

	fd_info(unit, &before);
	if (!mk_host(request, 0, 0))
		return 0;
	io.gen = before.gen;
	st = fd_io(unit, &io, MS);
	fd_info(unit, &after);
	if (st != expected)
		return mk_fail("fdc %s: status %x", request, st);
	if (fd_events(unit) != events + 1)
		return mk_fail("fdc %s: %u events", request, fd_events(unit) - events);
	st = fd_ask(unit, &after, MS);
	if (st != UDI_OK || after.gen == before.gen || fd_events(unit) != events + 1)
		return mk_fail("fdc %s: status %x, generation %u", request, st, after.gen);
	return 1;
}

static int
empty(int unit)
{
	struct fd_info info;
	unsigned st = fd_ask(unit, &info, MS);

	if (st != UDI_OK || !(info.flags & UDI_X_BLK_F_NO_MEDIUM) || info.blocks != 0 ||
	    (st = rw(unit, UDI_X_BLK_OP_READ, 0, 1, in[0])) != UDI_X_BLK_STAT_NO_MEDIUM)
		return mk_fail("fdc drive %d is not empty: status %x", unit, st);
	return mk_pass("fdc drive %d: empty, and reads say so", unit);
}

static int
all_done(void)
{
	unsigned st;
	int u, s;

	for (u = 0; u < FD_UNITS; u++)
		for (s = 0; s < FD_SLOTS; s++)
			if (!fd_done(u, s, &st, 0))
				return 0;
	return 1;
}

static mk_u64 irqs_before;

/* The driver's handler has run. Until then the line is masked at the 8259. */
static int
interrupted(void)
{
	return mk_irq_count(IRQ) != irqs_before && !(mk_inb(PIC_MASK) & 1 << IRQ);
}

/* A disk is put into the empty drive, and the look at it fails: track 0 is
 * found, but the interrupt of the step to the next track is lost. That step has
 * taken the disk change signal away. The driver has to find the disk anyway. */
static int
unseen(int unit, const char *request, mk_u32 blocks)
{
	struct fd_io io = { .op = UDI_X_BLK_OP_READ, .count = 1, .data = in[0] };
	struct fd_info info;
	unsigned st;

	if (!mk_host(request, 0, 0))
		return 0;
	irqs_before = mk_irq_count(IRQ);
	if (!fd_start(unit, 0, &io) || !mk_wait(interrupted, MS))
		return mk_fail("fdc drive %d: no look at the new disk", unit);
	mk_irq_release(IRQ);
	st = mk_wait(all_done, MS) ? 0 : FD_NEVER;
	mk_irq_claim(IRQ, 0);
	if (st == 0)
		(void)fd_done(unit, 0, &st, 0);
	if (st != UDI_STAT_TIMEOUT)
		return mk_fail("fdc drive %d: lost interrupt: status %x", unit, st);
	st = fd_ask(unit, &info, MS);
	if (st != UDI_OK || info.blocks != blocks)
		return mk_fail("fdc drive %d: after a lost interrupt: status %x, %u blocks", unit,
			       st, info.blocks);
	return mk_pass("fdc drive %d: the disk is found after a lost interrupt", unit);
}

/* Pieces with every kind of boundary. run.sh has the same list. */
static int
writes(void)
{
	static const struct { mk_u32 lba, count, seed; } piece[] = {
		{ 0, 1, 11 }, { 17, 2, 12 }, { 35, 3, 13 }, { 100, 128, 14 }, { 2879, 1, 15 }
	};
	mk_u64 irqs = mk_irq_count(IRQ);
	unsigned i, st;
	mk_u32 b;

	for (i = 0; i < sizeof piece / sizeof piece[0]; i++) {
		fill(out, piece[i].seed, 0, piece[i].count * 512);
		st = rw(0, UDI_X_BLK_OP_WRITE, piece[i].lba, piece[i].count, out);
		if (st == UDI_OK)
			st = rw(0, UDI_X_BLK_OP_READ, piece[i].lba, piece[i].count, in[0]);
		if (st != UDI_OK)
			return mk_fail("fdc write at %u: status %x", piece[i].lba, st);
		for (b = 0; b < piece[i].count * 512; b++)
			if (in[0][b] != out[b])
				return mk_fail("fdc write at %u: wrong byte %u", piece[i].lba, b);
	}
	if (mk_irq_count(IRQ) == irqs)
		return mk_fail("fdc: no interrupt");
	st = rw(0, UDI_X_BLK_OP_FLUSH, 0, 0, 0);
	if (st != UDI_OK)
		return mk_fail("fdc flush: status %x", st);
	return mk_pass("fdc writes across sectors, tracks and cylinders, with interrupts");
}

/* QEMU's image reports an error for block 2000. The rest still works. */
static int
write_error(void)
{
	struct fd_io io = { .op = UDI_X_BLK_OP_WRITE, .lba = 1990, .count = 20, .data = out,
			    .bytes = 20 * 512 };
	unsigned st;

	fill(out, 16, 0, sizeof out);
	st = fd_io(0, &io, MS);
	if (st != UDI_STAT_HW_PROBLEM && st != UDI_X_BLK_STAT_MEDIUM)
		return mk_fail("fdc write error: status %x", st);
	st = rw(0, UDI_X_BLK_OP_WRITE, 2001, 1, out);
	if (st != UDI_OK)
		return mk_fail("fdc write after the error: status %x", st);
	return mk_pass("fdc: a write error is reported, and the next write works");
}

static int
refusals(mk_u32 blocks)
{
	static mk_u8 *const d = in[0];
	const struct { struct fd_io io; unsigned st; int unit; } bad[] = {
		{ { UDI_X_BLK_OP_READ, 0, blocks, 0, 1, 0, d, 0 }, UDI_X_BLK_STAT_RANGE, 0 },
		{ { UDI_X_BLK_OP_READ, 0, blocks - 1, 0, 2, 0, d, 0 }, UDI_X_BLK_STAT_RANGE, 0 },
		{ { UDI_X_BLK_OP_READ, 0, 0xFFFFFFFFU, 0, 2, 0, d, 0 }, UDI_X_BLK_STAT_RANGE, 0 },
		{ { UDI_X_BLK_OP_READ, 0, 0, 1, 1, 0, d, 0 }, UDI_X_BLK_STAT_RANGE, 0 },
		{ { UDI_X_BLK_OP_READ, 0, 0, 0, 0, 0, d, 0 }, UDI_X_BLK_STAT_RANGE, 0 },
		{ { UDI_X_BLK_OP_READ, 0, 0, 0, CHUNK + 1, 0, d, 0 }, UDI_STAT_NOT_UNDERSTOOD, 0 },
		{ { UDI_X_BLK_OP_READ, 0, 0, 0, 1, 0xFFFFFFF0U, d, 0 },
		  UDI_X_BLK_STAT_MEDIA_CHANGED, 0 },
		{ { UDI_X_BLK_OP_WRITE, 0, 0, 0, 2, 0, out, 512 }, UDI_STAT_NOT_UNDERSTOOD, 0 },
		{ { UDI_X_BLK_OP_WRITE, 0, 0, 0, 1, 0, out, 0 }, UDI_STAT_NOT_UNDERSTOOD, 0 },
		{ { UDI_X_BLK_OP_DISCARD, 0, 0, 0, 1, 0, 0, 0 }, UDI_STAT_NOT_SUPPORTED, 0 },
		{ { UDI_X_BLK_OP_WRITE, 0, 0, 0, 1, 0, out, 512 }, UDI_X_BLK_STAT_READ_ONLY, 1 },
	};
	unsigned i, st;

	for (i = 0; i < sizeof bad / sizeof bad[0]; i++) {
		st = fd_io(bad[i].unit, &bad[i].io, MS);
		if (st != bad[i].st)
			return mk_fail("fdc bad request %u: status %x, not %x", i, st, bad[i].st);
	}
	return mk_pass("fdc: %u bad requests refused", i);
}

/* Both drives at once, one request more than allowed on each. */
static int
together(mk_u32 seed1)
{
	unsigned st;
	int u, s;
	mk_u32 i;

	for (s = 0; s < FD_SLOTS; s++)
		for (u = 0; u < FD_UNITS; u++) {
			struct fd_io io = { .op = UDI_X_BLK_OP_READ, .lba = 400 + 40 * s,
					    .count = 32, .data = in[s] + u * BYTES / 2 };

			if (!fd_start(u, s, &io))
				return mk_fail("fdc drive %d: slot %d is busy", u, s);
		}
	if (!mk_wait(all_done, MS))
		return mk_fail("fdc: requests to both drives not answered");
	for (s = 0; s < FD_SLOTS; s++)
		for (u = 0; u < FD_UNITS; u++) {
			(void)fd_done(u, s, &st, 0);
			if (st != (s == FD_SLOTS - 1 ? UDI_STAT_BUSY : UDI_OK))
				return mk_fail("fdc drive %d: request %d: status %x", u, s, st);
			for (i = 0; st == UDI_OK && i < 32 * 512; i++)
				if (in[s][u * BYTES / 2 + i] !=
				    mk_pattern(u == 0 ? 1 : seed1, (400 + 40 * s) * 512 + i))
					return mk_fail("fdc drive %d: request %d: wrong byte %u",
						       u, s, i);
		}
	return mk_pass("fdc: both drives busy, the fifth request of each refused");
}

static int
motor(void)
{
	unsigned on, off;

	if (rw(0, UDI_X_BLK_OP_READ, 0, 1, in[0]) != UDI_OK)
		return mk_fail("fdc motor: read failed");
	on = mk_inb(DOR);
	mk_udi_run(4000);
	off = mk_inb(DOR);
	if ((on & 0xF0) != 0x10 || (off & 0xF0) != 0)
		return mk_fail("fdc motor: DOR %x, then %x", on, off);
	if (rw(0, UDI_X_BLK_OP_READ, 0, 1, in[0]) != UDI_OK)
		return mk_fail("fdc motor: read failed after a pause");
	return mk_pass("fdc: the motor stops after a while and starts again");
}

static int
unbind(void)
{
	unsigned long heap;
	unsigned st, terminated = 0, good = 0;
	mk_u32 blocks, partial = 0;
	int u, s;

	for (s = 0; s < 4; s++)
		for (u = 0; u < FD_UNITS; u++) {
			struct fd_io io = { .op = UDI_X_BLK_OP_READ, .lba = 300 + 128 * s,
					    .count = CHUNK, .data = in[s] };

			if (!fd_start(u, s, &io))
				return mk_fail("fdc unbind: slot busy");
		}
	/* The first one begins once the motor has its speed, after half a
	 * second, and goes on for at least four pauses of the head. */
	mk_udi_run(550);
	heap = mk_udi_heap_used();
	if (all_done() || !mk_unbind("udi_fdc", MS) || mk_bound("udi_fdc") || mk_bound("fdmap"))
		return mk_fail("fdc unbind did not finish");
	if (fd_kept() != 0)
		return mk_fail("fdc unbind: %u requests kept", fd_kept());
	for (s = 0; s < 4; s++)
		for (u = 0; u < FD_UNITS; u++) {
			(void)fd_done(u, s, &st, &blocks);
			if (st == UDI_STAT_TERMINATED) {
				terminated++;
				partial += blocks;
			} else if (st == UDI_OK) {
				good++;
			} else {
				return mk_fail("fdc unbind: status %x", st);
			}
		}
	if (terminated < 4)
		return mk_fail("fdc unbind: only %u requests terminated", terminated);
	if (mk_inb(DOR) & 0xF4)
		return mk_fail("fdc unbind: DOR %x", mk_inb(DOR));
	if (!is("pio") && !(mk_inb(MASK) & 1 << 2))
		return mk_fail("fdc unbind: DMA channel 2 is open");
	if (mk_udi_heap_used() >= heap)
		return mk_fail("fdc unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("fdc unbound during reads: %u done, %u terminated, with %u blocks read",
		       good, terminated, partial);
}

static void
test(void)
{
	struct fd_info info;

	mk_udi_report();
	if (is("noirq")) {
		if (mk_bound("udi_fdc") || mk_bound("fdmap") || (mk_inb(DOR) & 0xF4))
			mk_fail("fdc bound without its interrupt, DOR %x", mk_inb(DOR));
		else
			mk_pass("fdc: no bind without an interrupt, and the controller is off");
		return;
	}
	if (!fd_info(0, &info) || !fd_info(1, &info)) {
		mk_fail("fdc: a drive is missing");
		return;
	}
	if (is("5inch")) {
		(void)(disk(0, "1.2 MB", 1, 2400, 30, 0) && disk(1, "360 KB", 2, 720, 18, 1) &&
		       change(1, "insert 180k", UDI_X_BLK_STAT_MEDIA_CHANGED) &&
		       disk(1, "180 KB", 3, 360, 9, 1) &&
		       change(1, "insert 320k", UDI_X_BLK_STAT_MEDIA_CHANGED) &&
		       disk(1, "320 KB", 4, 640, 16, 1) && unbind());
		return;
	}
	if (is("badimage")) {
		(void)disk(0, "1.44 MB", 1, 2880, 36, 0);
		return;
	}
	(void)(disk(0, "1.44 MB", 1, 2880, 36, 0) && disk(1, "2.88 MB", 2, 5760, 72, 1) &&
	       refusals(2880) && together(2) && motor() && writes() && write_error() &&
	       change(1, "eject", UDI_X_BLK_STAT_NO_MEDIUM) && empty(1) &&
	       change(1, "insert 720k", UDI_X_BLK_STAT_MEDIA_CHANGED) &&
	       disk(1, "720 KB", 3, 1440, 18, 1) &&
	       change(1, "eject", UDI_X_BLK_STAT_NO_MEDIUM) && unseen(1, "insert 720k", 1440) &&
	       compare(1, 3, 1440) && unbind());
}

static void
setup(void)
{
	static mk_isa_dev_t fdc = {
		.vendor = MK_ISA_VENDOR, .device = 0x0700,
		.reg = { { 0x3F0, 6, 0 }, { 0x3F7, 1, 0 } }, .irq = { IRQ }, .dma = 1 << 2
	};

	if (is("pio"))
		fdc.dma = 0;
	if (is("noirq"))
		fdc.irq[0] = 5;
	mk_isa_add(&fdc);
}

/* blkpart would take the disks. */
MK_GROUP = { .name = "fdc", .test = test, .setup = setup, .skip = "blkpart" };
