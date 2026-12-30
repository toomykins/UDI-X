/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* SD card boot: two SDHCI controllers, one with an SDSC and one with an SDHC
 * card. sdcard_image.py fills three areas of each card; a block names its
 * card and LBA. The guest only reads. Units are told apart by contents. */
#include "mk.h"
#include "mk_udi.h"
#include "mk_block.h"

#define BS		512U
#define MAX_BLOCKS	128U
#define TIMEOUT		15000	/* ms, for both cards to come up */
#define FILL		0xEE

/* Keep in step with run-qemu.sh. */
static const struct card {
	const char *name;
	unsigned tag, blocks;
} cards[] = {
	{ "SDSC", 7, 32768 },		/* 16 MiB, byte addressed */
	{ "SDHC", 8, 8388608 }		/* 4 GiB, block addressed */
};
#define NCARDS	(sizeof cards / sizeof cards[0])

static mk_u8 data[(MAX_BLOCKS + 1) * BS] __attribute__((aligned(4096)));
static mk_u32 lines;		/* the controllers' interrupt lines */
static int passes;

/* Keep in step with sdcard_image.py. */
static mk_u32
word(unsigned tag, mk_u32 lba, unsigned i)
{
	mk_u32 x;

	if (i < 3)
		return i == 0 ? 0x44534B4DU : i == 1 ? tag : lba;
	x = lba * 0x9E3779B1U + i * 0x85EBCA6BU + tag * 0xC2B2AE35U;
	x ^= x >> 15;
	x *= 0x85EBCA77U;
	return x ^ x >> 13;
}

static mk_u32
get32(const mk_u8 *p)
{
	return p[0] | (mk_u32)p[1] << 8 | (mk_u32)p[2] << 16 | (mk_u32)p[3] << 24;
}

static int
filled(const mk_u8 *p, unsigned long n)
{
	while (n--)
		if (*p++ != FILL)
			return 0;
	return 1;
}

static int
read_check(unsigned unit, const struct card *c, mk_u32 lba, unsigned count)
{
	unsigned k, i;
	int r;

	memset(data, FILL, sizeof data);
	r = mk_block_read(unit, lba, count, data);
	if (r != (int)count) {
		mk_printf("FAIL: %s: read LBA %u+%u: rc %d\n", c->name, lba, count, r);
		return 0;
	}
	for (k = 0; k < count; k++)
		for (i = 0; i < BS / 4; i++) {
			mk_u32 got = get32(data + k * BS + i * 4);

			if (got != word(c->tag, lba + k, i)) {
				mk_printf("FAIL: %s: read LBA %u+%u: LBA %u word %u is %08x, "
					  "expected %08x\n", c->name, lba, count, lba + k,
					  i, got, word(c->tag, lba + k, i));
				return 0;
			}
		}
	if (!filled(data + count * BS, sizeof data - count * BS)) {
		mk_printf("FAIL: %s: read LBA %u+%u wrote past its end\n", c->name, lba, count);
		return 0;
	}
	return 1;
}

static int
range_check(unsigned unit, const struct card *c, mk_u32 lba, unsigned count)
{
	int r;

	memset(data, FILL, sizeof data);
	r = mk_block_read(unit, lba, count, data);
	if (r != -3 || !filled(data, sizeof data)) {
		mk_printf("FAIL: %s: past-end read LBA %u+%u: rc %d, or buffer changed\n",
			  c->name, lba, count, r);
		return 0;
	}
	return 1;
}

static mk_u64
interrupts(void)
{
	mk_u64 n = 0;
	int i;

	for (i = 0; i < 16; i++)
		if (lines & (1U << i))
			n += mk_irq_count(i);
	return n;
}

/* The card's index, or -1. */
static int
card_test(unsigned unit)
{
	struct mk_block_info info;
	const struct card *c;
	mk_u64 irqs;
	mk_u32 end;
	unsigned k;
	int r;

	if (mk_block_info(unit, &info) != 0 || info.block_size != BS) {
		mk_printf("FAIL: SD unit %u: expected 512-byte blocks\n", unit);
		return -1;
	}
	r = mk_block_read(unit, 0, 1, data);
	for (k = 0; k < NCARDS; k++)
		if (r == 1 && get32(data) == word(0, 0, 0) && get32(data + 4) == cards[k].tag)
			break;
	if (k == NCARDS) {
		mk_printf("FAIL: SD unit %u: read rc %d, no known card\n", unit, r);
		return -1;
	}
	c = &cards[k];
	if (info.blocks_hi || info.blocks_lo != c->blocks ||
	    info.max_transfer < MAX_BLOCKS) {
		mk_printf("FAIL: %s: %u:%u blocks of %u bytes, %u per read\n", c->name,
			  info.blocks_hi, info.blocks_lo, info.block_size, info.max_transfer);
		return -1;
	}
	mk_printf("PASS: %s (unit %u): %u blocks of %u bytes\n", c->name, unit,
		  info.blocks_lo, info.block_size);
	passes++;

	end = c->blocks;
	{
		const struct { mk_u32 lba; unsigned count; } reads[] = {
			{ 0, 1 }, { 1, 1 }, { 0, MAX_BLOCKS }, { 100, 7 }, { 127, 2 },
			{ end / 2 - 64, MAX_BLOCKS }, { end / 2 - 1, 2 }, { end / 2, 1 },
			{ end - 129, MAX_BLOCKS }, { end - MAX_BLOCKS, MAX_BLOCKS },
			{ end - 2, 2 }, { end - 1, 1 }
		};
		const unsigned n = sizeof reads / sizeof reads[0];

		/* The other card is idle, so these are this controller's. */
		irqs = interrupts();
		for (k = 0; k < n; k++)
			if (!read_check(unit, c, reads[k].lba, reads[k].count))
				return -1;
		irqs = interrupts() - irqs;
		mk_printf("PASS: %s: %u reads of 1-%u blocks verified, last LBA %u\n",
			  c->name, n, MAX_BLOCKS, end - 1);
		passes++;
		/* Command and transfer completion may share one interrupt. The
		 * driver also polls, so its success alone does not show any. */
		if (irqs < n) {
			mk_printf("FAIL: %s: %lu interrupts for %u reads\n", c->name, irqs, n);
			return -1;
		}
		mk_printf("PASS: %s: %lu interrupts for %u reads\n", c->name, irqs, n);
		passes++;
	}

	if (!range_check(unit, c, end, 1) || !range_check(unit, c, end - 1, 2) ||
	    !range_check(unit, c, end - 64, MAX_BLOCKS) ||
	    !read_check(unit, c, end - 1, 1))
		return -1;
	mk_printf("PASS: %s: past-end reads refused by the provider, last block still reads\n",
		  c->name);
	passes++;
	return (int)(c - cards);
}

static int
run(void)
{
	mk_u64 until = mk_ticks + TIMEOUT;
	struct mk_block_info info;
	unsigned u, seen = 0, hosts = 0;
	int i;

	for (i = 0; i < mk_pci_count(); i++) {
		const mk_pci_dev_t *p = mk_pci_dev(i);

		if (p->cls != 8 || p->sub != 5)
			continue;
		if (p->irq >= 16 || (lines & (1U << p->irq))) {
			mk_printf("FAIL: SD controller %x needs a distinct interrupt line\n", p->bdf);
			return 0;
		}
		lines |= 1U << p->irq;
		hosts++;
	}
	for (;;) {
		for (u = 0; u < mk_block_count() && mk_block_info(u, &info) == 0; u++)
			;
		if ((u >= NCARDS && u == mk_block_count()) || mk_ticks >= until)
			break;
		mk_udi_run(10);
	}
	mk_udi_run(300);		/* let an unexpected unit show up */
	mk_udi_report();
	if (hosts != NCARDS || mk_block_count() != NCARDS) {
		mk_printf("FAIL: %u SD controller(s), %u block unit(s), expected %u of each\n",
			  hosts, mk_block_count(), (unsigned)NCARDS);
		return 0;
	}
	for (u = 0; u < NCARDS; u++) {
		i = card_test(u);
		if (i < 0)
			return 0;
		if (seen & (1U << i)) {
			mk_printf("FAIL: %s found twice\n", cards[i].name);
			return 0;
		}
		seen |= 1U << i;
	}
	return 1;
}

int
mk_sdcard_tests(void)
{
	int failed = !run();

	mk_printf("MK SDCARD RESULT: %d passed, %d failed\n", passes, failed);
	return failed;
}
