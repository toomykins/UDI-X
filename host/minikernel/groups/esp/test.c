/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two Am53C974 adapters behind udi_esp, with disks and a CD, through the SCSI
 * disk mapper. The host made the images and compares them afterwards. */
#define SCSIMAP_PASSTHRU
#include "group.h"
#include "mk_udi.h"
#include "smap_disk.h"

#define MS		15000UL
#define GUARD		64
#define NEW_SEED	21		/* what disk 1 is overwritten with */
#define BAD_BLOCK	100		/* of disk 5 */
#define EIO_SENSE	0x0B0006	/* what QEMU makes of an I/O error */

/* Keep in step with run.sh. The index plus 1 is the seed and in the name. */
static const struct { unsigned bsize, blocks, flags; } disks[] = {
	{ 512, 1600, SMAP_READ_ONLY },
	{ 512, 1201, SMAP_READ_ONLY },
	{ 512, 302, SMAP_READ_ONLY },		/* LUN 5 of the same target */
	{ 2048, 201, SMAP_READ_ONLY | SMAP_REMOVABLE },
	{ 512, 305, SMAP_READ_ONLY },
	{ 512, 406, SMAP_READ_ONLY },		/* made slow at times */
	{ 512, 1207, SMAP_READ_ONLY }		/* on the second adapter */
};
#define NDISKS	(sizeof disks / sizeof disks[0])

static unsigned unit[NDISKS + 1];		/* by disk number, from 1 */
static mk_u8 buf[SMAP_MAX_XFER + GUARD], buf2[SMAP_MAX_XFER];

/* ---- reading and comparing --------------------------------------------------- */

static void
name_of(char *s, unsigned disk)
{
	memcpy(s, "UDI-X MKESP-0 1.0", 18);
	s[12] = (char)('0' + disk);
}

/* n blocks of the disk, from lba on, are the pattern of this seed. */
static int
same(const mk_u8 *p, unsigned disk, mk_u32 seed, mk_u32 lba, unsigned n)
{
	unsigned bs = disks[disk - 1].bsize, i;

	for (i = 0; i < n * bs; i++)
		if (p[i] != mk_pattern(seed, lba * bs + i))
			return mk_fail("esp disk %u: wrong byte %u in block %u", disk,
				       i % bs, lba + i / bs);
	return 1;
}

static int
untouched(unsigned from)
{
	for (; from < sizeof buf; from++)
		if (buf[from] != 0xEE)
			return 0;
	return 1;
}

static int
finish(unsigned disk, mk_u32 *sense, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	int r;

	while ((r = smap_poll(unit[disk], sense)) == -7 && mk_ticks < end)
		mk_udi_run(1);
	return r;
}

static int
read_ok(unsigned disk, mk_u32 seed, mk_u32 lba, unsigned n)
{
	mk_u32 sense = 0;
	int r;

	memset(buf, 0xEE, sizeof buf);
	r = smap_start(unit[disk], SMAP_OP_READ, lba, 0, n, buf);
	if (r == 0)
		r = finish(disk, &sense, MS);
	if (r != (int)n || !untouched(n * disks[disk - 1].bsize))
		return mk_fail("esp disk %u: read %u+%u: rc %d, sense %06x, or past its buffer",
			       disk, lba, n, r, sense);
	return same(buf, disk, seed, lba, n);
}

/* Transfers of 1 block to 64 KiB. */
static unsigned
piece(unsigned disk, unsigned k, mk_u32 left)
{
	unsigned most = SMAP_MAX_XFER / disks[disk - 1].bsize;
	unsigned n = k % 3 == 0 ? most : 1 + k * 37 % most;

	return n < left ? n : left;
}

static int
whole_disk(unsigned disk, mk_u32 seed)
{
	mk_u32 lba, blocks = disks[disk - 1].blocks;
	unsigned n, k;

	for (lba = 0, k = 0; lba < blocks; lba += n, k++) {
		n = piece(disk, k, blocks - lba);
		if (!read_ok(disk, seed, lba, n))
			return 0;
	}
	return read_ok(disk, seed, blocks - 1, 1);
}

/* One CDB: the result, the bytes transferred and the sense data. */
static int
cdb(unsigned disk, const char *what, const mk_u8 *c, unsigned clen, unsigned dir,
    unsigned len, int rc, unsigned actual, mk_u32 sense)
{
	mk_u32 got = 0, s = 0;
	int r = smap_cdb(unit[disk], c, clen, dir, buf, len, &got, &s);

	if (r == rc && s == sense && (r != 0 || got == actual))
		return 1;
	return mk_fail("esp disk %u, %s: rc %d, %u bytes, sense %06x, not %d, %u, %06x",
		       disk, what, r, got, s, rc, actual, sense);
}

/* ---- the checks, in order --------------------------------------------------------- */

static int
ready(void)
{
	unsigned u, n = 0;

	for (u = 0; u < smap_units(); u++)
		n += smap_ready(u) != 0;
	return n == NDISKS;
}

static int
units(void)
{
	mk_u32 bs, lo, hi, fl;
	char want[18], name[40];
	unsigned d, u;

	(void)mk_wait(ready, MS);
	mk_udi_run(100);		/* let a unit that should not be there show up */
	mk_udi_report();
	if (!ready() || smap_units() != NDISKS)
		return mk_fail("esp: %u units, not %d, or not all ready", smap_units(),
			       (int)NDISKS);
	for (d = 1; d <= NDISKS; d++) {
		name_of(want, d);
		for (u = 0; u < NDISKS; u++)
			if (smap_ident(u, name, sizeof name) == 0 &&
			    memcmp(name, want, sizeof want) == 0)
				break;
		unit[d] = u;
		if (u == NDISKS || smap_info(u, &bs, &lo, &hi, &fl) != 0 ||
		    bs != disks[d - 1].bsize || lo != disks[d - 1].blocks || hi ||
		    fl != disks[d - 1].flags)
			return mk_fail("esp disk %u: missing, or not of the right size", d);
	}
	return mk_pass("esp: %d drives on two adapters, one of them at LUN 5", (int)NDISKS);
}

static int
contents(void)
{
	unsigned d;

	for (d = 1; d <= NDISKS; d++)
		if (d == 5 ? !read_ok(d, d, 0, BAD_BLOCK) : !whole_disk(d, d))
			return 0;
	return mk_pass("esp: every block read, in pieces of 512 bytes to 64 KiB");
}

/* Two disks of one adapter share the bus. The other adapter does not wait. */
static int
together(void)
{
	static const unsigned other[] = { 3, 7 };
	unsigned k, o;
	mk_u32 s1, s2;
	int r1, r2;

	for (k = 0; k < 40; k++) {
		o = other[k % 2];
		if (smap_start(unit[2], SMAP_OP_READ, k * 13, 0, 128, buf) != 0 ||
		    smap_start(unit[o], SMAP_OP_READ, k * 7, 0, 21, buf2) != 0)
			return mk_fail("esp: two reads not started");
		r1 = finish(2, &s1, MS);
		r2 = finish(o, &s2, MS);
		if (r1 != 128 || r2 != 21)
			return mk_fail("esp: two reads: rc %d and %d", r1, r2);
		if (!same(buf, 2, 2, k * 13, 128) || !same(buf2, o, o, k * 7, 21))
			return 0;
	}
	return mk_pass("esp: 40 pairs of reads at the same time do not mix");
}

/* All of disk 1 but its last block. Then every command form that the driver
 * treats differently: a 16-byte CDB and a flush without data. */
static int
writes(void)
{
	static const mk_u8 read16[16] = { 0x88, 0, 0, 0, 0, 0, 0, 0, 1, 2, 0, 0, 0, 40 };
	static const mk_u8 read6[6] = { 0x08, 0, 1, 2, 3 };
	const mk_u32 end = disks[0].blocks - 1;
	mk_u32 lba, sense = 0;
	unsigned n, k, i;
	char name[18];
	int r;

	name_of(name, 1);
	if (smap_arm_write(unit[1], end + 1, 0, name) != 0)
		return mk_fail("esp disk 1: not armed for writing");
	for (lba = 0, k = 0; lba < end; lba += n, k++) {
		n = piece(1, k, end - lba);
		for (i = 0; i < n * 512; i++)
			buf[i] = mk_pattern(NEW_SEED, lba * 512 + i);
		r = smap_write(unit[1], lba, 0, n, buf, &sense);
		if (r != (int)n)
			return mk_fail("esp disk 1: write %u+%u: rc %d, sense %06x", lba, n, r,
				       sense);
	}
	if (smap_flush(unit[1], &sense) != 0)
		return mk_fail("esp disk 1: flush failed, sense %06x", sense);
	for (lba = 0, k = 1; lba < end; lba += n, k++) {
		n = piece(1, k, end - lba);
		if (!read_ok(1, NEW_SEED, lba, n))
			return 0;
	}
	if (!read_ok(1, 1, end, 1) ||
	    !cdb(1, "READ(16)", read16, 16, 1, 40 * 512, 0, 40 * 512, 0) ||
	    !same(buf, 1, NEW_SEED, 0x102, 40) ||
	    !cdb(1, "READ(6)", read6, 6, 1, 3 * 512, 0, 3 * 512, 0) ||
	    !same(buf, 1, NEW_SEED, 0x102, 3))
		return 0;
	return mk_pass("esp: %u blocks written, flushed and read back", end);
}

/* INQUIRY data of n bytes, with that much room or more. */
static int
inquiry(unsigned n, unsigned room)
{
	static const char id[28] = "UDI-X   MKESP-2         1.0";
	mk_u8 c[6] = { 0x12 };
	mk_u32 got = 0, sense;
	int r;

	c[4] = (mk_u8)n;
	memset(buf, 0xEE, sizeof buf);
	r = smap_cdb(unit[2], c, 6, 1, buf, room, &got, &sense);
	if (r != 0 || got != n || !untouched(n) ||
	    memcmp(buf + 8, id, n < 8 + sizeof id ? n - 8 : sizeof id) != 0)
		return mk_fail("esp disk 2: INQUIRY of %u with room for %u: rc %d, %u bytes",
			       n, room, r, got);
	return 1;
}

/* The target sends less than there is room for, or more. */
static int
lengths(void)
{
	static const mk_u8 report_luns[12] = { 0xA0, 0, 0, 0, 0, 0, 0, 0, 0x9C, 0x40 };
	/* what it brings for LUNs 0 and 5 */
	static const mk_u8 luns[24] = { 0, 0, 0, 16, [17] = 5 };
	static const mk_u8 read9[10] = { 0x28, 0, 0, 0, 0, 77, 0, 0, 9 };
	static const mk_u8 read100[10] = { 0x28, 0, 0, 0, 0, 77, 0, 0, 100 };
	unsigned n;

	/* 24 bytes in room for 40000, then 200 (QEMU pads them) */
	memset(buf, 0xEE, sizeof buf);
	if (!cdb(2, "REPORT LUNS", report_luns, 12, 1, 40000, 0, sizeof luns, 0) ||
	    memcmp(buf, luns, sizeof luns) != 0 || !untouched(sizeof luns))
		return mk_fail("esp disk 2: wrong list of LUNs");
	if (!inquiry(200, 40000))
		return 0;
	/* odd and even numbers, with room for just that, for one more and a lot */
	for (n = 17; n <= 35; n++)
		if (!inquiry(n, n) || !inquiry(n, n + 1) || !inquiry(n, 40000))
			return 0;

	/* 8 blocks of room for 9 and for 100 */
	memset(buf, 0xEE, sizeof buf);
	if (!cdb(2, "READ of 9 into 8 blocks", read9, 10, 1, 8 * 512, -4, 0, 0) ||
	    !cdb(2, "READ of 100 into 8 blocks", read100, 10, 1, 8 * 512, -4, 0, 0) ||
	    !cdb(2, "READ into nothing", read9, 10, 0, 0, -4, 0, 0))
		return 0;
	if (!untouched(0))
		return mk_fail("esp disk 2: a failed read left something in the buffer");
	return read_ok(2, 2, 77, 9) && mk_pass("esp: short and surplus data told apart");
}

static int
errors(void)
{
	static const mk_u8 unknown[10] = { 0x2F + 0x10 };
	static const mk_u8 write1[10] = { 0x2A, 0, 0, 0, 0, 0, 0, 0, 1 };
	mk_u8 c[10] = { 0x28 };
	mk_u32 sense;
	char name[18];
	int r;

	/* past the end: the mapper refuses, and the disk does */
	c[4] = (mk_u8)(disks[1].blocks >> 8);
	c[5] = (mk_u8)disks[1].blocks;
	c[8] = 1;
	if (smap_read(unit[2], disks[1].blocks, 0, 1, buf, &sense) != -3)
		return mk_fail("esp disk 2: the mapper reads past the end");
	if (!cdb(2, "READ past the end", c, 10, 1, 512, -4, 0, 0x052100) ||
	    !cdb(2, "unknown command", unknown, 10, 0, 0, -4, 0, 0x052000) ||
	    /* never gets on the bus */
	    !cdb(2, "READ(10) in 6 bytes", c, 6, 1, 512, -4, 0, 0))
		return 0;

	/* a bad block, alone and in the third window of a long read */
	c[4] = 0;
	c[5] = BAD_BLOCK;
	if (!cdb(5, "bad block", c, 10, 1, 512, -4, 0, EIO_SENSE))
		return 0;
	r = smap_read(unit[5], BAD_BLOCK - 70, 0, 128, buf, &sense);
	if (r != -4 || sense != EIO_SENSE)
		return mk_fail("esp disk 5: read across the bad block: rc %d, sense %06x", r,
			       sense);
	if (!read_ok(5, 5, BAD_BLOCK - 70, 70) || !read_ok(5, 5, BAD_BLOCK + 1, 128) ||
	    !read_ok(5, 5, BAD_BLOCK + 129, disks[4].blocks - (BAD_BLOCK + 129)))
		return 0;

	/* a write that the mapper lets through and the disk does not */
	name_of(name, 2);
	if (smap_arm_write(unit[2], disks[1].blocks, 0, name) != 0)
		return mk_fail("esp disk 2: not armed for writing");
	memset(buf, 0x5A, 512);
	r = smap_write(unit[2], 5, 0, 1, buf, &sense);
	if (r != -5 || sense != 0x072700 || !cdb(2, "WRITE", write1, 10, 2, 512, -5, 0, 0x072700))
		return mk_fail("esp disk 2: write: rc %d, sense %06x", r, sense);
	smap_disarm(unit[2]);
	return read_ok(2, 2, 0, 8) &&
	       mk_pass("esp: bad block, bad address, bad command and write protection reported");
}

static int
interrupts(void)
{
	const mk_pci_dev_t *a = mk_pci_by_id(0x1022, 0x2020, 0);
	const mk_pci_dev_t *b = mk_pci_by_id(0x1022, 0x2020, 1);
	mk_u64 before;

	if (!a || !b || a->irq != b->irq)
		return mk_fail("esp: the adapters do not share an interrupt line");
	before = mk_irq_count(a->irq);
	/* 16 KiB per interrupt, and three without data */
	if (!read_ok(2, 2, 0, 128) || !read_ok(7, 7, 0, 128))
		return 0;
	before = mk_irq_count(a->irq) - before;
	if (before < 14)
		return mk_fail("esp: %lu interrupts for two reads", before);
	return mk_pass("esp: %lu interrupts for two reads, on the line %d of both adapters",
		       before, a->irq);
}

/* The next command to this disk finds that the bus was reset. */
static int
after_reset(unsigned disk, mk_u32 seed, mk_u32 lba)
{
	mk_u32 sense;
	int r = smap_read(unit[disk], lba, 0, 1, buf, &sense);

	if (r != -4 || sense != 0x062900)
		return mk_fail("esp disk %u after a reset: rc %d, sense %06x", disk, r, sense);
	return read_ok(disk, seed, lba, 16);
}

/* A target that wants more data than there is gets none, or it would write
 * something nobody asked for. This takes a bus reset. The last block of disk
 * 1 has to stay as it was, which the host checks too. */
static int
starved_write(void)
{
	static const mk_u8 write2[10] = { 0x2A, 0, 0, 0, 1598 >> 8, 1598 & 0xFF, 0, 0, 2 };
	unsigned i;

	for (i = 0; i < 512; i++)
		buf[i] = mk_pattern(NEW_SEED, 1598 * 512 + i);
	if (!cdb(1, "WRITE of 2 with 1 block", write2, 10, 2, 512, -4, 0, 0) ||
	    !after_reset(1, NEW_SEED, 1500) || !after_reset(2, 2, 300) ||
	    !after_reset(5, 5, 200) || !after_reset(6, 6, 200) ||
	    !read_ok(1, 1, 1599, 1) || !read_ok(7, 7, 0, 1))
		return 0;
	return mk_pass("esp: a write without enough data stopped by a bus reset");
}

/* Use up what the slow disk may do at once. The next read takes a minute. */
static int
make_slow(void)
{
	return read_ok(6, 6, 0, 1) && mk_host("disk 6 slow", 0, 0) && read_ok(6, 6, 0, 128);
}

static int
timeout(void)
{
	mk_u64 start;
	mk_u32 sense = 0;
	int r;

	if (!make_slow())
		return 0;
	start = mk_ticks;
	r = smap_start(unit[6], SMAP_OP_READ, 0, 0, 128, buf);
	if (r == 0)
		r = finish(6, &sense, 30000);
	start = mk_ticks - start;
	if (r != -4 || sense || start < 19000 || start > 25000)
		return mk_fail("esp timeout: rc %d, sense %06x after %lu ms", r, sense, start);
	if (!mk_host("disk 6 fast", 0, 0) || !after_reset(6, 6, 200) || !after_reset(1, NEW_SEED, 9))
		return 0;
	return mk_pass("esp: a read that hangs ends after %lu ms, then all is well again", start);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	mk_u32 s6 = 0, s3 = 0;
	mk_u64 start;
	int r6, r3;

	if (!make_slow() ||
	    smap_start(unit[6], SMAP_OP_READ, 0, 0, 128, buf) != 0)
		return mk_fail("esp unbind: no command on the bus");
	mk_udi_run(20);
	if (smap_start(unit[3], SMAP_OP_READ, 0, 0, 128, buf2) != 0)
		return mk_fail("esp unbind: no command waiting");
	mk_udi_run(20);
	start = mk_ticks;
	if (!mk_unbind("udi_esp", MS))
		return mk_fail("esp unbind did not finish");
	start = mk_ticks - start;
	r6 = smap_poll(unit[6], &s6);
	r3 = smap_poll(unit[3], &s3);
	if (r6 != -4 || s6 || r3 != -4 || s3 || start > 3000 || mk_bound("udi_esp") != 1 ||
	    mk_bound("scsimap") != 1 || mk_bound("scsimap_cd") || !mk_host("disk 6 fast", 0, 0))
		return mk_fail("esp unbind: reads %d and %d, %d adapters after %lu ms", r6, r3,
			       mk_bound("udi_esp"), start);
	/* The line is still shared as far as the other adapter knows. */
	if (!whole_disk(7, 7) || !mk_unbind("udi_esp", MS))
		return mk_fail("esp unbind: the second adapter");
	if (mk_bound("udi_esp") || mk_bound("scsimap") || mk_udi_heap_used() + 2 * 16384 > heap)
		return mk_fail("esp unbind: something is left, heap %lu -> %lu", heap,
			       mk_udi_heap_used());
	return mk_pass("esp: unbound with one read on the bus and one waiting");
}

static void
test(void)
{
	(void)(units() && contents() && together() && writes() && lengths() && errors() &&
	       interrupts() && starved_write() && (mk_variant()[0] || timeout()) && unbind());
}

MK_GROUP = { .name = "esp", .test = test, .use = "scsimap_cd" };
