/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Partition boot: one MBR and one GPT disk, both read-only, each behind
 * udi_vioblk, udi_sd and udi_blkpart. Units are told apart by capacity and
 * checked by contents: every block outside the tables names its disk and its
 * LBA there, so a wrong partition offset cannot pass. The CRC of each whole
 * disk goes to the log for run-qemu.sh to compare with the image. */
#define UDI_X_BLK_VERSION 0x091
#include <udi.h>
#include <udi_x_blk.h>
#include "mk.h"
#include "mk_udi.h"
#include "mk_block.h"

#define BLOCK	512
#define CHUNK	128			/* blocks per read at most */
#define GUARD	64
#define TIMEOUT	15000			/* ms, for all units to bind */

/* Keep in step with partition_image.py. */
static const struct unit {
	unsigned tag, start, blocks;
} expected[] = {
	{ 7, 0, 1536 },			/* MBR: whole, 1, 2, 5, 6 */
	{ 7, 64, 301 }, { 7, 400, 250 }, { 7, 732, 97 }, { 7, 916, 203 },
	{ 8, 0, 2560 },			/* GPT: whole, 1, 2, 5 */
	{ 8, 40, 333 }, { 8, 512, 421 }, { 8, 1100, 1427 }
};
#define NUNITS	(sizeof expected / sizeof expected[0])

static mk_u8 buf[CHUNK * BLOCK + GUARD] __attribute__((aligned(16)));
static int passes;

/* Transitional and modern virtio block device IDs. */
static int
is_virtio_disk(const mk_pci_dev_t *p)
{
	return p->vendor == MK_VIRTIO_VENDOR &&
	       (p->device == 0x1001 || p->device == 0x1042);
}

/* Two virtio disks are attached for this boot only. mk_osdep.c asks too:
 * scsimap and udi_sd match the same SCSI devices. */
int
mk_partition_boot(void)
{
	int i, n = 0;

	for (i = 0; i < mk_pci_count(); i++)
		if (is_virtio_disk(mk_pci_dev(i)))
			n++;
	return !mk_group() && n >= 2;
}

static int
is_table(unsigned tag, unsigned lba)
{
	if (tag == 7)
		return lba == 0 || lba == 700 || lba == 900;
	return lba < 34 || lba >= 2560 - 33;
}

static unsigned
put_num(mk_u8 *s, unsigned v)
{
	char num[12];
	unsigned n = 0, k = 0;

	do
		num[k++] = (char)('0' + v % 10);
	while ((v /= 10) != 0);
	while (k)
		s[n++] = (mk_u8)num[--k];
	return n;
}

static int
block_ok(const mk_u8 *p, unsigned tag, unsigned lba)
{
	mk_u8 want[BLOCK];
	unsigned n, i;

	memcpy(want, "MK-UDI-PART ", 12);
	n = 12 + put_num(want + 12, tag);
	memcpy(want + n, " LBA ", 5);
	n += 5;
	n += put_num(want + n, lba);
	want[n++] = '\n';
	for (i = n; i < BLOCK; i++)
		want[i] = (mk_u8)(lba * 131 + (lba >> 8) * 29 + i * 7 + tag * 17);
	return memcmp(p, want, BLOCK) == 0;
}

static mk_u32
crc32(mk_u32 crc, const mk_u8 *p, unsigned long n)
{
	int k;

	while (n--) {
		crc ^= *p++;
		for (k = 0; k < 8; k++)
			crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1)));
	}
	return crc;
}

/* Read blocks relative to the unit and check them against the disk's. */
static int
read_check(unsigned u, const struct unit *w, unsigned lba, unsigned count)
{
	unsigned i;
	int r;

	memset(buf, 0xEE, sizeof buf);
	r = mk_block_read(u, lba, count, buf);
	if (r != (int)count) {
		mk_printf("FAIL: partition disk %u start %u: read %u+%u rc %d\n",
			  w->tag, w->start, lba, count, r);
		return 0;
	}
	for (i = count * BLOCK; i < sizeof buf; i++)
		if (buf[i] != 0xEE) {
			mk_printf("FAIL: partition disk %u start %u: read %u+%u wrote past "
				  "its buffer\n", w->tag, w->start, lba, count);
			return 0;
		}
	for (i = 0; i < count; i++) {
		unsigned at = w->start + lba + i;

		if (!is_table(w->tag, at) && !block_ok(buf + i * BLOCK, w->tag, at)) {
			mk_printf("FAIL: partition disk %u start %u: block %u is not disk "
				  "LBA %u\n", w->tag, w->start, lba + i, at);
			return 0;
		}
	}
	return 1;
}

static int
unit_test(unsigned u, const struct unit *w)
{
	const struct { unsigned lba, count; } past[] = {
		{ w->blocks - 1, 2 }, { w->blocks, 1 }, { 0xFFFFFFFFU, 1 }
	};
	unsigned lba, n, k;
	mk_u32 crc = 0xFFFFFFFFU;
	int r;

	for (lba = 0; lba < w->blocks; lba += n) {
		n = w->blocks - lba < CHUNK ? w->blocks - lba : CHUNK;
		if (!read_check(u, w, lba, n))
			return 0;
		crc = crc32(crc, buf, n * BLOCK);
	}
	if (w->start == 0)
		mk_printf("mk: partition disk %u crc32 %08x\n", w->tag, ~crc);
	/* unaligned, across a chunk, and the final blocks alone */
	if (!read_check(u, w, 1, 3) || !read_check(u, w, w->blocks / 2, 7) ||
	    !read_check(u, w, w->blocks - 5, 5) || !read_check(u, w, w->blocks - 1, 1))
		return 0;
	mk_printf("PASS: partition disk %u start %u: all %u blocks match, final block "
		  "alone too\n", w->tag, w->start, w->blocks);
	passes++;

	for (k = 0; k < sizeof past / sizeof past[0]; k++) {
		memset(buf, 0xEE, sizeof buf);
		r = mk_block_read(u, past[k].lba, past[k].count, buf);
		for (n = 0; n < sizeof buf && buf[n] == 0xEE; n++)
			;
		if (r != -3 || n != sizeof buf) {
			mk_printf("FAIL: partition disk %u start %u: read %u+%u rc %d, "
				  "expected a range error with an untouched buffer\n", w->tag,
				  w->start, past[k].lba, past[k].count, r);
			return 0;
		}
	}
	if (!read_check(u, w, w->blocks - 1, 1))
		return 0;
	mk_printf("PASS: partition disk %u start %u: reads past block %u refused by the "
		  "provider\n", w->tag, w->start, w->blocks - 1);
	passes++;
	return 1;
}

static int
run(void)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	struct mk_block_info info;
	unsigned u, k, units, seen = 0, lines = 0;
	int i;

	do {
		mk_udi_run(10);
		units = mk_block_count();
		for (u = 0; u < units && mk_block_info(u, &info) == 0; u++)
			;
	} while ((units < NUNITS || u < units) && mk_ticks < until);
	mk_udi_run(100);		/* let an unexpected unit show up */
	mk_udi_report();

	units = mk_block_count();
	if (units != NUNITS) {
		mk_printf("FAIL: partitions: %u block units, expected %u\n", units,
			  (unsigned)NUNITS);
		return 0;
	}
	for (u = 0; u < units; u++) {
		if (mk_block_info(u, &info) != 0) {
			mk_printf("FAIL: partitions: unit %u: no info\n", u);
			return 0;
		}
		for (k = 0; k < NUNITS; k++)
			if (expected[k].blocks == info.blocks_lo)
				break;
		if (k == NUNITS || info.blocks_hi || (seen & (1U << k)) ||
		    info.block_size != BLOCK || info.max_transfer < CHUNK ||
		    !(info.flags & UDI_X_BLK_F_READ_ONLY)) {
			mk_printf("FAIL: partitions: unit %u: unexpected %u:%u blocks of %u, "
				  "max %u, flags %x\n", u, info.blocks_hi, info.blocks_lo,
				  info.block_size, info.max_transfer, info.flags);
			return 0;
		}
		seen |= 1U << k;
		if (!unit_test(u, &expected[k]))
			return 0;
	}
	for (i = 0; i < mk_pci_count(); i++) {
		const mk_pci_dev_t *p = mk_pci_dev(i);

		if (!is_virtio_disk(p))
			continue;
		if (p->irq >= 16 || !mk_irq_count(p->irq)) {
			mk_printf("FAIL: partitions: no interrupt on line %u\n", p->irq);
			return 0;
		}
		if (lines & (1U << p->irq)) {
			mk_printf("FAIL: partitions: both disks share IRQ %u\n", p->irq);
			return 0;
		}
		lines |= 1U << p->irq;
		mk_printf("PASS: partitions IRQ %u delivered %lu interrupts\n", p->irq,
			  mk_irq_count(p->irq));
		passes++;
	}
	return 1;
}

int
mk_partition_tests(void)
{
	int failed = !run();

	mk_printf("MK PARTITIONS RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
