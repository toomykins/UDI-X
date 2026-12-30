/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* ATA boot: the pc machine's own PIIX3 IDE function behind udi_ata, with two
 * disks on the primary channel, a CD and an empty CD drive on the secondary.
 * Every block read names its medium and its LBA there. Nothing is written:
 * both the mapper and the driver have to refuse. */
#define SCSIMAP_PASSTHRU
#include "mk.h"
#include "mk_udi.h"
#include "smap_disk.h"

#define GUARD		64
#define TIMEOUT		15000		/* ms, for all units and per read */
#define LBA28_END	0x10000000U	/* the first block that needs LBA48 */
#define NUNITS		4		/* with the empty drive */

/* Keep in step with run-qemu.sh. */
static const struct disk {
	const char *name;
	unsigned tag, bsize, blocks, flags;
	int irq;
} disks[] = {
	{ "disk 1", 1, 512, 4099, SMAP_READ_ONLY, 14 },
	{ "disk 2", 2, 512, LBA28_END + 4099, SMAP_READ_ONLY, 14 },
	{ "CD 3", 3, 2048, 1031, SMAP_READ_ONLY | SMAP_REMOVABLE, 15 }
};
#define NDISKS	(sizeof disks / sizeof disks[0])

static mk_u8 buf[SMAP_MAX_XFER + GUARD] __attribute__((aligned(16)));
static int passes;

/* The PIIX3 is there on every pc boot. QEMU's pci-testdev marks this one;
 * mk_osdep.c asks too and loads udi_ata and scsimap_cd for it only. */
int
mk_ata_boot(void)
{
	int i;

	for (i = 0; i < mk_pci_count(); i++) {
		const mk_pci_dev_t *p = mk_pci_dev(i);

		if (p->vendor == 0x1b36 && p->device == 0x0005 && p->bdf == 4 * 8)
			return 1;
	}
	return 0;
}

/* As block() in sparse_image.py. */
static int
block_ok(const mk_u8 *p, const struct disk *d, mk_u32 lba)
{
	mk_u32 want, i;

	for (i = 0; i < d->bsize / 4; i++, p += 4) {
		want = lba * 0x9E3779B1U + i * 0x85EBCA6BU + d->tag * 0xC2B2AE35U;
		want ^= want >> 15;
		want *= 0x85EBCA77U;
		want ^= want >> 13;
		if (i < 3)
			want = i == 0 ? 0x41544B4DU : i == 1 ? d->tag : lba;
		if (((mk_u32)p[0] | (mk_u32)p[1] << 8 | (mk_u32)p[2] << 16 |
		     (mk_u32)p[3] << 24) != want)
			return 0;
	}
	return 1;
}

/* No byte of buf from `from` on was written. */
static int
untouched(unsigned from)
{
	for (; from < sizeof buf; from++)
		if (buf[from] != 0xEE)
			return 0;
	return 1;
}

static int
timed_read(unsigned u, mk_u32 lba, unsigned count, mk_u32 *sense)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	int r;

	*sense = 0;
	memset(buf, 0xEE, sizeof buf);
	r = smap_start(u, SMAP_OP_READ, lba, 0, count, buf);
	if (r < 0)
		return r;
	while ((r = smap_poll(u, sense)) == -7 && mk_ticks < until) {
		mk_udi_poll();
		mk_idle();
	}
	return r;
}

static int
read_check(unsigned u, const struct disk *d, mk_u32 lba, unsigned count)
{
	mk_u32 sense;
	unsigned i;
	int r = timed_read(u, lba, count, &sense);

	if (r != (int)count || !untouched(count * d->bsize)) {
		mk_printf("FAIL: ATA %s: read %u+%u rc %d sense %06x, or past its buffer\n",
			  d->name, lba, count, r, sense);
		return 0;
	}
	for (i = 0; i < count; i++)
		if (!block_ok(buf + i * d->bsize, d, lba + i)) {
			mk_printf("FAIL: ATA %s: wrong contents at block %u\n", d->name, lba + i);
			return 0;
		}
	return 1;
}

static int
area_check(unsigned u, const struct disk *d, mk_u32 lba, mk_u32 end)
{
	unsigned n, most = SMAP_MAX_XFER / d->bsize;

	for (; lba < end; lba += n) {
		n = end - lba < most ? end - lba : most;
		if (!read_check(u, d, lba, n))
			return 0;
	}
	return 1;
}

/* One 10-byte CDB straight to the driver, past the mapper's own checks. The
 * mapper gives it a 20 s timeout, which udi_ata enforces. */
static int
command(unsigned u, unsigned op, mk_u32 lba, unsigned count, unsigned len, mk_u32 *sense)
{
	mk_u8 cdb[10];
	mk_u32 actual;

	memset(cdb, 0, sizeof cdb);
	cdb[0] = (mk_u8)op;
	cdb[2] = (mk_u8)(lba >> 24);
	cdb[3] = (mk_u8)(lba >> 16);
	cdb[4] = (mk_u8)(lba >> 8);
	cdb[5] = (mk_u8)lba;
	cdb[8] = (mk_u8)count;
	memset(buf, 0xEE, sizeof buf);
	return smap_cdb(u, cdb, sizeof cdb, len ? 1 : 0, buf, len, &actual, sense);
}

static int
contents_test(unsigned u, const struct disk *d)
{
	const mk_u32 end = d->blocks;
	mk_u64 irqs = mk_irq_count(d->irq);

	if (end > LBA28_END) {
		/* 28-bit up to the limit, across it, 48-bit from it on */
		if (!area_check(u, d, 0, 256) ||
		    !area_check(u, d, LBA28_END - 128, LBA28_END + 128) ||
		    !read_check(u, d, LBA28_END - 64, 128) ||
		    !read_check(u, d, LBA28_END - 1, 1) ||
		    !read_check(u, d, LBA28_END, 1) ||
		    !area_check(u, d, end - 130, end))
			return 0;
		mk_printf("PASS: ATA %s: start, LBA28 limit and end of %u blocks match\n",
			  d->name, end);
	} else {
		if (!area_check(u, d, 0, end))
			return 0;
		mk_printf("PASS: ATA %s: all %u blocks of %u bytes match\n", d->name, end,
			  d->bsize);
	}
	passes++;

	if (!read_check(u, d, 1, 3) || !read_check(u, d, end - 5, 5) ||
	    !read_check(u, d, end - 1, 1))
		return 0;
	mk_printf("PASS: ATA %s: unaligned reads and the last block %u alone\n", d->name,
		  end - 1);
	passes++;

	irqs = mk_irq_count(d->irq) - irqs;
	if (!irqs) {
		mk_printf("FAIL: ATA %s: no interrupt on line %d\n", d->name, d->irq);
		return 0;
	}
	mk_printf("PASS: ATA %s: IRQ %d delivered %lu interrupts\n", d->name, d->irq, irqs);
	passes++;
	return 1;
}

static int
refusal_test(unsigned u, const struct disk *d)
{
	const mk_u32 last = d->blocks - 1;
	const struct { mk_u32 lba; unsigned count; } past[] = {
		{ last, 2 }, { last + 1, 1 }, { 0xFFFFFFFFU, 1 }
	};
	mk_u32 bs, lo, hi, fl, sense;
	unsigned k;
	int r;

	for (k = 0; k < sizeof past / sizeof past[0]; k++) {
		r = timed_read(u, past[k].lba, past[k].count, &sense);
		if (r != -3 || !untouched(0)) {
			mk_printf("FAIL: ATA %s: mapper read %u+%u rc %d\n", d->name,
				  past[k].lba, past[k].count, r);
			return 0;
		}
		/* ILLEGAL REQUEST, LBA OUT OF RANGE: from udi_ata for a disk,
		 * from the drive itself (autosense) for the CD */
		r = command(u, 0x28, past[k].lba, past[k].count, past[k].count * d->bsize,
			    &sense);
		if (r != -4 || sense != 0x052100 || !untouched(0)) {
			mk_printf("FAIL: ATA %s: driver read %u+%u rc %d sense %06x\n", d->name,
				  past[k].lba, past[k].count, r, sense);
			return 0;
		}
	}
	if (!read_check(u, d, last, 1))
		return 0;
	mk_printf("PASS: ATA %s: reads past block %u refused by the mapper and below it\n",
		  d->name, last);
	passes++;

	for (k = 0; k < 2; k++) {
		mk_u32 lba = k ? last : 0;

		if (smap_info(u, &bs, &lo, &hi, &fl) != 0 || !(fl & SMAP_READ_ONLY)) {
			mk_printf("FAIL: ATA %s: not read-only, no write tried\n", d->name);
			return 0;
		}
		memset(buf, 0x5A, sizeof buf);
		r = smap_write(u, lba, 0, 1, buf, &sense);
		if (r != -5) {
			mk_printf("FAIL: ATA %s: mapper write %u rc %d\n", d->name, lba, r);
			return 0;
		}
		/* WRITE(10) without a data phase passes the mapper */
		r = command(u, 0x2A, lba, 1, 0, &sense);
		if (r != -5 || sense != 0x072700) {
			mk_printf("FAIL: ATA %s: driver write %u rc %d sense %06x\n", d->name,
				  lba, r, sense);
			return 0;
		}
		if (!read_check(u, d, lba, 1))
			return 0;
	}
	mk_printf("PASS: ATA %s: writes refused by the mapper and by udi_ata\n", d->name);
	passes++;
	return 1;
}

/* A drive without a medium answers but never becomes a readable unit. */
static int
empty_test(unsigned u)
{
	static const mk_u8 inquiry[6] = { 0x12, 0, 0, 0, 36, 0 };
	mk_u32 sense = 0, actual = 0;
	int r = timed_read(u, 0, 1, &sense);

	if (smap_ready(u) || r != -2 || !untouched(0)) {
		mk_printf("FAIL: ATA empty drive: ready %d, read rc %d\n", smap_ready(u), r);
		return 0;
	}
	r = smap_cdb(u, inquiry, sizeof inquiry, 1, buf, 36, &actual, &sense);
	if (r != 0 || actual != 36 || (buf[0] & 0x1F) != 5 || !(buf[1] & 0x80)) {
		mk_printf("FAIL: ATA empty drive: INQUIRY rc %d, %u bytes, type %02x\n", r,
			  actual, buf[0]);
		return 0;
	}
	r = command(u, 0x28, 0, 1, 2048, &sense);
	if (r != -4 || sense >> 8 != 0x023A || !untouched(0)) {
		mk_printf("FAIL: ATA empty drive: read rc %d sense %06x\n", r, sense);
		return 0;
	}
	mk_printf("PASS: ATA empty drive: CD drive without a medium, reads fail (sense %06x)\n",
		  sense);
	passes++;
	return 1;
}

static int
run(void)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	mk_u32 bs, lo, hi, fl;
	unsigned u, k, seen = 0, ready, empty = 0;

	do {
		mk_udi_run(10);
		for (ready = 0, u = 0; u < smap_units(); u++)
			ready += smap_ready(u) != 0;
	} while ((smap_units() < NUNITS || ready < NDISKS) && mk_ticks < until);
	mk_udi_run(100);		/* let an unexpected unit show up */
	mk_udi_report();

	if (smap_units() != NUNITS || ready != NDISKS) {
		mk_printf("FAIL: ATA: %u units, %u ready, expected %d and %d\n", smap_units(),
			  ready, NUNITS, (int)NDISKS);
		return 0;
	}
	for (u = 0; u < NUNITS; u++) {
		if (!smap_ready(u)) {
			empty = u;
			continue;
		}
		if (smap_info(u, &bs, &lo, &hi, &fl) != 0) {
			mk_printf("FAIL: ATA: unit %u: no info\n", u);
			return 0;
		}
		for (k = 0; k < NDISKS; k++)
			if (disks[k].blocks == lo && disks[k].bsize == bs)
				break;
		if (k == NDISKS || hi || fl != disks[k].flags || (seen & (1U << k))) {
			mk_printf("FAIL: ATA: unit %u: unexpected %u:%u blocks of %u, flags %x\n",
				  u, hi, lo, bs, fl);
			return 0;
		}
		seen |= 1U << k;
		if (!contents_test(u, &disks[k]) || !refusal_test(u, &disks[k]))
			return 0;
	}
	return empty_test(empty);	/* last: its unit is retired */
}

int
mk_ata_tests(void)
{
	int failed = !run();

	mk_printf("MK ATA RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
