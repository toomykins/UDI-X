/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A CompactFlash card, a disk and a CD behind udi_ata or udi_ahci and the SCSI
 * disk mapper. Byte i of a medium is mk_pattern(seed, i). drive.py compares the
 * images with the writes below and slows the card down for two of the checks.
 * groups/ahci-cf builds this file too, with its own GROUP and DRIVER, and
 * groups/ata-isa includes it. */
#define SCSIMAP_PASSTHRU
#include "group.h"
#include "mk_udi.h"
#include "smap_disk.h"

#ifndef GROUP
#define GROUP	"ata-pci"
#define DRIVER	"udi_ata"
#define PCIIDE	1
#elif !defined PCIIDE
#define PCIIDE	0
#endif
#ifndef FREED
#define FREED	(30 * MK_PAGE)		/* at least what the unbinds release */
#endif

#define MS	15000			/* the longest wait for anything */
#define GUARD	64

/* Keep the media, the writes and the bad blocks in step with drive.py. */
enum { CF, DISK, CD, NUNITS };
static struct medium {
	const char *name, *ident;
	mk_u32 seed, bsize, blocks, flags;
	int irq;			/* of an IDE channel, else found */
	unsigned unit;
} media[NUNITS] = {
	{ "CF card", "ATA QEMU MICRODRIVE ", 1, 512, 2003, SMAP_READ_ONLY | SMAP_REMOVABLE, 14, 0 },
	{ "disk", "ATA QEMU HARDDISK ", 2, 512, 3001, SMAP_READ_ONLY, 14, 0 },
	{ "CD", "QEMU QEMU DVD-ROM ", 3, 2048, 517, SMAP_READ_ONLY | SMAP_REMOVABLE, 15, 0 }
};
static const struct { mk_u16 lba, count, seed; } writes[] = {
	{ 0, 1, 11 }, { 7, 13, 12 }, { 100, 128, 13 }, { 150, 3, 14 }, { 1998, 5, 15 }
};
#define BAD_READ	1600
#define BAD_WRITE	1700
#define BAD_SEED	16
#define LAST_LBA	500		/* written and not flushed before the unbind */
#define LAST_COUNT	9
#define LAST_SEED	17

static mk_u8 buf[NUNITS][SMAP_MAX_XFER + GUARD] __attribute__((aligned(16)));
static mk_u16 written[2][3001];		/* the seed of a rewritten block, or 0 */
static int slow_pio;			/* no DMA: QEMU limits each sector's read */
#if PCIIDE
static mk_u16 cmd_port = 0x1F0, ctl_port = 0x3F6;	/* the card's channel */
#endif

static int
finish(struct medium *m, mk_u32 *sense)
{
	mk_u64 until = mk_ticks + MS;
	int r;

	*sense = 0;
	while ((r = smap_poll(m->unit, sense)) == -7 && mk_ticks < until) {
		mk_udi_poll();
		mk_idle();
	}
	return r;
}

static int
start_read(int k, mk_u32 lba, unsigned count)
{
	memset(buf[k], 0xEE, sizeof buf[k]);
	return smap_start(media[k].unit, SMAP_OP_READ, lba, 0, count, buf[k]);
}

/* Is buf[k] what the medium should hold there, and the rest untouched? */
static int
contents_ok(int k, mk_u32 lba, unsigned count)
{
	const struct medium *m = &media[k];
	mk_u32 i, seed, len = count * m->bsize, at = lba * m->bsize;

	for (i = 0; i < len; i++) {
		seed = k == CD ? 0 : written[k][lba + i / m->bsize];
		if (buf[k][i] != mk_pattern(seed ? seed : m->seed, at + i))
			return mk_fail("%s: block %u, byte %u is %02x", m->name,
				       lba + i / m->bsize, i % m->bsize, buf[k][i]);
	}
	for (; i < sizeof buf[k]; i++)
		if (buf[k][i] != 0xEE)
			return mk_fail("%s: read of %u+%u went past its buffer", m->name, lba, count);
	return 1;
}

static int
read_ok(int k, mk_u32 lba, unsigned count)
{
	mk_u32 sense;
	int r = start_read(k, lba, count);

	if (r == 0)
		r = finish(&media[k], &sense);
	if (r != (int)count)
		return mk_fail("%s: read of %u+%u: %d, sense %06x", media[k].name, lba, count, r,
			       sense);
	return contents_ok(k, lba, count);
}

/* The whole medium in reads of many sizes. Returns their number, or 0. */
static unsigned
read_all(int k)
{
	const struct medium *m = &media[k];
	unsigned most = SMAP_MAX_XFER / m->bsize, n, reads = 0;
	mk_u32 lba;

	for (lba = 0; lba < m->blocks; lba += n, reads++) {
		n = reads % 3 == 0 ? most : 1 + reads * 37 % most;
		if (n > m->blocks - lba)
			n = m->blocks - lba;
		if (!read_ok(k, lba, n))
			return 0;
	}
	return reads;
}

/* A write of pattern bytes: its result. */
static int
write(int k, mk_u32 lba, unsigned count, mk_u32 seed, mk_u32 *sense)
{
	struct medium *m = &media[k];
	mk_u32 i;
	int r;

	for (i = 0; i < count * m->bsize; i++)
		buf[k][i] = mk_pattern(seed, lba * m->bsize + i);
	r = smap_start(m->unit, SMAP_OP_WRITE, lba, 0, count, buf[k]);
	if (r == 0)
		r = finish(m, sense);
	for (i = 0; r == (int)count && i < count; i++)
		written[k][lba + i] = (mk_u16)seed;
	return r;
}

/* A 10-byte CDB past the mapper's own checks. */
static int
command(int k, unsigned op, mk_u32 lba, unsigned count, unsigned len, mk_u32 *sense)
{
	mk_u8 c[10] = { 0 };
	mk_u32 actual;

	c[0] = (mk_u8)op;
	c[2] = (mk_u8)(lba >> 24);
	c[3] = (mk_u8)(lba >> 16);
	c[4] = (mk_u8)(lba >> 8);
	c[5] = (mk_u8)lba;
	c[8] = (mk_u8)count;
	memset(buf[k], 0xEE, sizeof buf[k]);
	return smap_cdb(media[k].unit, c, sizeof c, len ? 1 : 0, buf[k], len, &actual, sense);
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
all_ready(void)
{
	unsigned u, n = 0;

	for (u = 0; u < smap_units(); u++)
		n += smap_ready(u) != 0;
	return n == NUNITS;
}

static int
identity(void)
{
	mk_u32 bs, lo, hi, flags;
	unsigned u, seen = 0;
	char ident[40];
	int k;

	mk_wait(all_ready, MS);
	mk_udi_run(100);		/* let an unexpected unit show up */
	mk_udi_report();
	for (u = 0; u < smap_units(); u++) {
		if (smap_info(u, &bs, &lo, &hi, &flags) != 0 ||
		    smap_ident(u, ident, sizeof ident) != 0)
			return mk_fail("unit %u is not ready", u);
		for (k = 0; k < NUNITS; k++)
			if (memcmp(ident, media[k].ident, strlen(media[k].ident)) == 0)
				break;
		if (k == NUNITS || (seen & 1U << k) || hi || lo != media[k].blocks ||
		    bs != media[k].bsize || flags != media[k].flags)
			return mk_fail("unit %u: \"%s\", %u blocks of %u, flags %x", u, ident, lo,
				       bs, flags);
		media[k].unit = u;
		seen |= 1U << k;
	}
	if (seen != (1U << NUNITS) - 1)
		return mk_fail("only %u units", smap_units());
	return mk_pass("CF card, disk and CD with the right sizes and names");
}

static int
contents(int k)
{
	const struct medium *m = &media[k];
	mk_u64 irqs = mk_irq_count(m->irq);
	unsigned reads = read_all(k);

	if (!reads || !read_ok(k, m->blocks - 1, 1))
		return 0;
	irqs = mk_irq_count(m->irq) - irqs;
	if (irqs < reads + 1)
		return mk_fail("%s: %lu interrupts on line %d for %u reads", m->name, irqs, m->irq,
			       reads + 1);
	return mk_pass("%s: all %u blocks match, %u reads, an interrupt for each", m->name,
		       m->blocks, reads + 1);
}

/* Two devices share the first IDE channel, the third is on the other one. */
static int
together(void)
{
	mk_u32 lba[NUNITS], sense;
	unsigned round;
	int k, r;

	for (round = 0; round < 12; round++) {
		for (k = 0; k < NUNITS; k++) {
			lba[k] = (round * 331 + 17) % (media[k].blocks - 32);
			if (start_read(k, lba[k], 32) != 0)
				return mk_fail("%s: read not started", media[k].name);
		}
		for (k = 0; k < NUNITS; k++) {
			r = finish(&media[k], &sense);
			if (r != 32)
				return mk_fail("%s: read during others: %d, sense %06x",
					       media[k].name, r, sense);
			if (!contents_ok(k, lba[k], 32))
				return 0;
		}
	}
	return mk_pass("reads from all three at the same time");
}

static int
bounds(void)
{
	mk_u32 sense, end;
	int k, r;

	for (k = 0; k < NUNITS; k++) {
		end = media[k].blocks;
		r = command(k, 0x28, end, 1, media[k].bsize, &sense);
		if (r != -4 || sense != 0x052100)
			return mk_fail("%s: read past the end: %d, sense %06x", media[k].name, r,
				       sense);
		r = command(k, 0x28, end - 1, 2, 2 * media[k].bsize, &sense);
		if (r != -4 || sense != 0x052100 || !read_ok(k, end - 1, 1))
			return mk_fail("%s: read across the end: %d, sense %06x", media[k].name, r,
				       sense);
		/* VERIFY(10): the device reads, no data comes back */
		if (k != CD && command(k, 0x2F, end - 5, 5, 0, &sense) != 0)
			return mk_fail("%s: VERIFY: sense %06x", media[k].name, sense);
	}
	return mk_pass("reads past the end refused, VERIFY works");
}

static int
writing(void)
{
	mk_u32 sense = 0;
	char ident[40];
	unsigned i;
	int k, r;

	for (k = CF; k <= DISK; k++) {
		if (write(k, 0, 1, 99, &sense) != -5)
			return mk_fail("%s: written without permission", media[k].name);
		if (smap_ident(media[k].unit, ident, sizeof ident) != 0 ||
		    smap_arm_write(media[k].unit, media[k].blocks, 0, ident) != 0)
			return mk_fail("%s: writes not allowed", media[k].name);
		for (i = 0; i < sizeof writes / sizeof writes[0]; i++) {
			r = write(k, writes[i].lba, writes[i].count, writes[i].seed, &sense);
			if (r != writes[i].count)
				return mk_fail("%s: write of %u+%u: %d, sense %06x", media[k].name,
					       writes[i].lba, writes[i].count, r, sense);
		}
		if (!read_all(k))
			return 0;
		r = smap_flush(media[k].unit, &sense);
		if (r != 0)
			return mk_fail("%s: flush: %d, sense %06x", media[k].name, r, sense);
	}
	return mk_host("written", 0, 0) && mk_pass("CF card and disk written, read back and flushed");
}

/* From the first flush on, QEMU's blkdebug fails one read and one write. */
static int
errors(void)
{
	mk_u32 sense = 0;
	int r;

	r = start_read(CF, BAD_READ - 10, 20);
	if (r == 0)
		r = finish(&media[CF], &sense);
	if (r != -4 || sense != 0x0B0000)
		return mk_fail("CF card: read of a bad block: %d, sense %06x", r, sense);
	if (!read_ok(CF, BAD_READ - 10, 20))
		return 0;
	r = write(CF, BAD_WRITE, 1, BAD_SEED, &sense);
	if (r != -4 || sense != 0x0B0000)
		return mk_fail("CF card: write of a bad block: %d, sense %06x", r, sense);
	r = write(CF, BAD_WRITE, 1, BAD_SEED, &sense);
	if (r != 1)
		return mk_fail("CF card: write after an error: %d, sense %06x", r, sense);
	return read_ok(CF, BAD_WRITE - 1, 3) && read_ok(DISK, 0, 8) &&
	       mk_pass("device errors reported as ABORTED COMMAND, the next command works");
}

/* The host stops the card: the driver has to give up and reset it. */
static int
timeout(void)
{
	mk_u64 start;
	mk_u32 sense = 0;
	int r;

	/* The first read uses up what the limit allows at once. */
	if (!mk_host("stop the card", 0, 0) || (!slow_pio && !read_ok(CF, 0, 128)))
		return 0;
	start = mk_ticks;
	r = start_read(CF, 128, 128);
	if (r == 0)
		r = finish(&media[CF], &sense);
	start = mk_ticks - start;
	if (!mk_host("restart the card", 0, 0))
		return 0;
	if (r != -4 || sense != 0 || start < 1900 || start > 6000)
		return mk_fail("stopped CF card: %d, sense %06x after %lu ms", r, sense, start);
	if (!read_all(CF) || !read_all(DISK) || !read_ok(CD, 0, 32))
		return 0;
	return mk_pass("a read that hangs fails after %lu ms, then all devices work", start);
}

#if PCIIDE
/* The card answers IDENTIFY, but nobody listens to its interrupt any more. */
static int
silent(void)
{
	int irq = media[CF].irq;
	mk_u64 irqs = mk_irq_count(irq);

	mk_outb(ctl_port, 0);
	mk_outb((mk_u16)(cmd_port + 6), 0xA0);
	mk_outb((mk_u16)(cmd_port + 7), 0xEC);
	mk_udi_run(100);
	if (!(mk_inb(ctl_port) & 8) || mk_irq_count(irq) != irqs)
		return mk_fail("after the unbind: status %02x, %lu interrupts", mk_inb(ctl_port),
			       mk_irq_count(irq) - irqs);
	return mk_pass("no interrupt reaches the kernel after the unbind");
}
#else
/* QEMU's edu device has no driver here and shares the controller's line. */
static int
silent(void)
{
	const mk_pci_dev_t *edu = mk_pci_by_id(0x1234, 0x11E8, 0);
	volatile mk_u32 *reg;
	mk_u64 irqs;
	int raised;

	if (!edu || edu->irq != media[CF].irq)
		return mk_fail("no edu device on line %d", media[CF].irq);
	mk_pci_write(edu->bdf, 4, 2, 2);	/* memory space, INTx allowed */
	reg = mk_mmio_map(edu->bar[0].base, 0x100);
	irqs = mk_irq_count(edu->irq);
	reg[0x60 / 4] = 1;
	mk_udi_run(100);
	raised = (mk_pci_read(edu->bdf, 6, 2) & 8) != 0;
	irqs = mk_irq_count(edu->irq) - irqs;
	reg[0x64 / 4] = 1;
	if (!raised || irqs)
		return mk_fail("after the unbind: line %sraised, %lu interrupts",
			       raised ? "" : "not ", irqs);
	return mk_pass("no interrupt reaches the kernel after the unbind");
}
#endif

static int
unbind(void)
{
	unsigned long heap;
	mk_u32 sense = 0;
	int r;

	if (write(CF, LAST_LBA, LAST_COUNT, LAST_SEED, &sense) != LAST_COUNT)
		return mk_fail("CF card: last write: sense %06x", sense);
	/* At 128 KiB/s the second read takes half a second. The card's read
	 * waits behind it if both are on one IDE channel. */
	if (!mk_host("slow down the disk", 0, 0) || !read_ok(DISK, 0, 128))
		return 0;
	heap = mk_udi_heap_used();
	r = start_read(DISK, 450, 128);
	if (r == 0)
		r = start_read(CF, 450, 128);
	mk_udi_run(20);
	if (r != 0 || smap_poll(media[DISK].unit, &sense) != -7 || !mk_unbind_start(DRIVER))
		return mk_fail("unbind not started during a read (%d)", r);
	r = finish(&media[DISK], &sense);
	if (r != 128 || !contents_ok(DISK, 450, 128))
		return mk_fail("read during the unbind: %d, sense %06x", r, sense);
	r = finish(&media[CF], &sense);
	/* -6: the driver gave it back as "not present" */
	if (PCIIDE ? r != -6 || !contents_ok(CF, 450, 0) :
		     r != 128 || !contents_ok(CF, 450, 128))
		return mk_fail("CF card: read at the unbind: %d, sense %06x", r, sense);
	/* The CD can have an instance of its own. It is not affected. */
	if (mk_wait(mk_unbind_done, MS) && mk_bound(DRIVER) &&
	    (!read_ok(CD, 100, 32) || !mk_unbind(DRIVER, MS)))
		return 0;
	if (!mk_wait(mk_unbind_done, MS) || mk_bound(DRIVER) || mk_bound("scsimap") ||
	    mk_bound("scsimap_cd") || mk_udi_heap_used() + FREED > heap)
		return mk_fail("unbind: %d + %d + %d bound, heap %lu -> %lu", mk_bound(DRIVER),
			       mk_bound("scsimap"), mk_bound("scsimap_cd"), heap,
			       mk_udi_heap_used());
	return mk_host("unbound", 0, 0) &&
	       mk_pass("unbound after the read in progress%s, heap %lu -> %lu bytes",
		       PCIIDE ? ", the waiting one failed" : "", heap, mk_udi_heap_used());
}

static void
test(void)
{
#if !PCIIDE
	const mk_pci_dev_t *d = mk_pci_by_id(0x8086, 0x2922, 0);
	int k;

	for (k = 0; d && k < NUNITS; k++)
		media[k].irq = d->irq;
#endif
	if (!identity() || !contents(CF) || !contents(DISK) || !contents(CD) || !together() ||
	    !bounds() || !writing() || !errors() || !timeout() || !unbind())
		return;
	(void)silent();
}

#ifndef OWN_GROUP
MK_GROUP = { .name = GROUP, .test = test, .use = "scsimap_cd" };
#endif
