/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Disks and a CD behind two mptsas1068 adapters on one interrupt line. Most
 * checks use the client in pd.c, which keeps many commands outstanding. The
 * stock SCSI mapper serves target 7, the CD and the second adapter. */
#define UDI_SCSI_VERSION 0x101
#include <udi_env.h>
#include <udi_scsi.h>
#include "group.h"
#include "mk_udi.h"
#include "smap_disk.h"
#include "pd.h"

/* Keep in step with run.sh. The tags are those of disk_image.py. */
#define BLOCKS		8192U		/* target 0 */
#define TAG_DISK	1
#define TAG_LUN0	2		/* target 1 */
#define TAG_LUN1	3
#define TAG_CD		4		/* target 3 */
#define TAG_BAD		5		/* target 4: sector 100 is unreadable */
#define TAG_SLOW	6		/* target 5: two commands a second */
#define TAG_PULL	7		/* target 6 */
#define TAG_STOCK	8		/* target 7 */
#define TAG_SECOND	9		/* second adapter, target 2 */
#define SMALL		2048U		/* blocks of the others */
#define WRITE_LBA	1024U
#define WRITE_BLOCKS	4096U
#define WRITE_SEED	21

#define BLOCK		512U
#define CHUNK		65536U		/* the driver's limit */
#define DRIVER_PAGES	67UL		/* DMA pages of an instance */

static mk_u8 *data;			/* CHUNK bytes for each slot */
static const mk_pci_dev_t *hba;
static const mk_u8 tur[6] = { 0 };

static mk_u8 *slot_data(int slot) { return data + (unsigned long)slot * CHUNK; }

/* ---- expected contents ------------------------------------------------- */

static unsigned
put(mk_u8 *s, const char *text, unsigned v)
{
	char num[12];
	unsigned n = 0, k = 0;

	while (*text)
		s[n++] = (mk_u8)*text++;
	do
		num[k++] = (char)('0' + v % 10);
	while (v /= 10);
	while (k)
		s[n++] = (mk_u8)num[--k];
	return n;
}

/* The first LBA at buf that disk_image.py did not write so, or -1 */
static int
bad_block(const mk_u8 *buf, unsigned tag, mk_u32 lba, unsigned count)
{
	mk_u8 want[BLOCK];
	unsigned i, k;

	for (k = 0; k < count; k++) {
		i = put(want, "MK-UDI-DISK ", tag);
		i += put(want + i, " LBA ", lba + k);
		want[i++] = '\n';
		for (; i < BLOCK; i++)
			want[i] = (mk_u8)((lba + k) * 131 + i * 7 + tag * 17);
		if (memcmp(buf + BLOCK * k, want, BLOCK) != 0)
			return (int)(lba + k);
	}
	return -1;
}

/* ---- commands ---------------------------------------------------------- */

static int
start_rw(int unit, int slot, int dir, mk_u32 lba, unsigned count, unsigned len, unsigned ms)
{
	mk_u8 c[10] = { 0 };

	c[0] = dir == PD_OUT ? 0x2A : 0x28;
	c[2] = (mk_u8)(lba >> 24);
	c[3] = (mk_u8)(lba >> 16);
	c[4] = (mk_u8)(lba >> 8);
	c[5] = (mk_u8)lba;
	c[7] = (mk_u8)(count >> 8);
	c[8] = (mk_u8)count;
	return pd_start(unit, slot, c, 10, dir, slot_data(slot), len, ms);
}

/* 1: over. 0: still running after ms. */
static int
finish(int unit, int slot, pd_result_t *r, unsigned long ms)
{
	mk_u64 until = mk_ticks + ms;

	while (!pd_done(unit, slot, r)) {
		if (mk_ticks >= until) {
			memset(r, 0xFF, sizeof *r);
			return 0;
		}
		mk_udi_run(1);
	}
	return 1;
}

/* One command alone, slot 0. The result has status ~0 if it hangs. */
static pd_result_t
command(int unit, const mk_u8 *cdb, unsigned cdb_len, int dir, unsigned len)
{
	pd_result_t r;

	memset(&r, 0xFF, sizeof r);
	if (pd_start(unit, 0, cdb, cdb_len, dir, slot_data(0), len, 0) == 0)
		finish(unit, 0, &r, 20000);
	return r;
}

static pd_result_t
read_one(int unit, mk_u32 lba, unsigned count, unsigned len)
{
	pd_result_t r;

	memset(&r, 0xFF, sizeof r);
	memset(slot_data(0), 0xEE, CHUNK);
	if (start_rw(unit, 0, PD_IN, lba, count, len, 0) == 0)
		finish(unit, 0, &r, 20000);
	return r;
}

static int
is(const pd_result_t *r, unsigned status, mk_u32 sense)
{
	return r->status == status && r->sense == sense;
}

static int
reads_well(int unit, unsigned tag, mk_u32 lba, unsigned count)
{
	pd_result_t r = read_one(unit, lba, count, count * BLOCK);

	return r.status == UDI_OK && r.actual == count * BLOCK &&
	       bad_block(slot_data(0), tag, lba, count) < 0;
}

/* Accept the unit attention that follows a reset. The number seen, or -1. */
static int
settle(int unit)
{
	pd_result_t r;
	int n;

	for (n = 0; n < 4; n++) {
		r = command(unit, tur, 6, PD_NONE, 0);
		if (r.status == UDI_OK)
			return n;
		if (r.status != UDI_SCSI_STAT_NONZERO_STATUS_BYTE || r.sense >> 16 != 6)
			break;
	}
	return -1;
}

/* Read or write all of [lba, end) with up to depth commands of 1 to 128
 * blocks. Returns the number of commands, or 0 after a report. */
static unsigned
transfer(const char *what, int unit, int dir, unsigned tag, mk_u32 lba, mk_u32 end,
	 int depth)
{
	mk_u32 at[PD_SLOTS], first = lba, random = tag, i;
	unsigned n[PD_SLOTS] = { 0 }, commands = 0;
	mk_u64 until = mk_ticks + 40000;
	pd_result_t r;
	int s, busy = 0, bad;

	while (lba < end || busy > 0) {
		for (s = 0; s < depth && lba < end; s++) {
			if (n[s] != 0)
				continue;
			random = random * 1103515245 + 12345;
			at[s] = lba;
			n[s] = commands % 4 == 0 ? 128 : 1 + (random >> 8) % 128;
			if (n[s] > end - lba)
				n[s] = end - lba;
			for (i = 0; i < n[s] * BLOCK; i++)
				slot_data(s)[i] = dir == PD_IN ? 0xEE :
					mk_pattern(tag, (lba - first) * BLOCK + i);
			if (start_rw(unit, s, dir, lba, n[s], n[s] * BLOCK, 0) != 0) {
				mk_fail("%s: slot %d is busy", what, s);
				return 0;
			}
			lba += n[s];
			commands++;
			busy++;
		}
		mk_udi_run(1);
		for (s = 0; s < depth; s++) {
			if (n[s] == 0 || !pd_done(unit, s, &r))
				continue;
			bad = -1;
			if (r.status == UDI_OK && dir == PD_IN)
				bad = bad_block(slot_data(s), tag, at[s], n[s]);
			if (r.status != UDI_OK || r.actual != n[s] * BLOCK || bad >= 0) {
				mk_fail("%s: LBA %u+%u: status %x, sense %06x, %u "
					"bytes, bad block %d", what, at[s], n[s],
					r.status, r.sense, r.actual, bad);
				return 0;
			}
			n[s] = 0;
			busy--;
		}
		if (mk_ticks > until) {
			mk_fail("%s: %d commands hang", what, busy);
			return 0;
		}
	}
	return commands;
}

/* ---- the stock mapper -------------------------------------------------- */

static int
stock_unit(const char *product)
{
	unsigned long n = strlen(product);
	char ident[40];
	smap_u32 u;

	for (u = 0; u < smap_units(); u++)
		if (smap_ident(u, ident, sizeof ident) == 0 &&
		    memcmp(ident + 6, product, n) == 0)
			return (int)u;
	return -1;
}

static int
stock_finish(int unit, smap_u32 *sense)
{
	mk_u64 until = mk_ticks + 10000;
	int r;

	while ((r = smap_poll((smap_u32)unit, sense)) == -7 && mk_ticks < until)
		mk_udi_run(1);
	return r;
}

/* All of a disk through the mapper. A CD block is four of the image's. */
static void
stock_read(const char *product, unsigned tag, unsigned block)
{
	smap_u32 size = 0, blocks = 0, hi, flags = 0, lba, n, sense = 0;
	int u = stock_unit(product), r, bad = -1;

	if (u < 0 || smap_info((smap_u32)u, &size, &blocks, &hi, &flags) != 0 ||
	    size != block || blocks != SMALL * BLOCK / block) {
		mk_fail("%s: unit %d, %u blocks of %u", product, u, blocks, size);
		return;
	}
	for (lba = 0; lba < blocks; lba += n) {
		n = blocks - lba < 31 ? blocks - lba : 31;
		memset(data, 0xEE, CHUNK);
		r = smap_start((smap_u32)u, SMAP_OP_READ, lba, 0, n, data);
		if (r == 0)
			r = stock_finish(u, &sense);
		if (r == (int)n)
			bad = bad_block(data, tag, lba * (block / BLOCK), n * (block / BLOCK));
		if (r != (int)n || bad >= 0) {
			mk_fail("%s: LBA %u: %d, sense %06x, bad block %d", product,
				lba, r, sense, bad);
			return;
		}
	}
	mk_pass("%s through the stock mapper: all %u blocks of %u bytes", product,
		blocks, block);
}

/* ---- the checks -------------------------------------------------------- */

static void
units(void)
{
	static const mk_u8 where[][2] = { {0,0}, {1,0}, {1,1}, {4,0}, {5,0}, {6,0} };
	unsigned i, found = 0;

	/* each with the unit attention of the power-on */
	for (i = 0; i < sizeof where / sizeof where[0]; i++)
		found += settle(pd_unit(where[i][0], where[i][1])) == 1;
	if (found == 6 && pd_units() == 6 && smap_units() == 3 && mk_bound("udi_mptsas") == 2)
		mk_pass("two adapters, 9 units at the expected addresses");
	else
		mk_fail("%u of 6 expected units, %d and %u in all", found, pd_units(),
			smap_units());
}

static void
queued(void)
{
	mk_u64 irqs = mk_irq_count(hba->irq);
	unsigned n = transfer("queued read", pd_unit(0, 0), PD_IN, TAG_DISK, 0, BLOCKS,
			      32);

	irqs = mk_irq_count(hba->irq) - irqs;
	if (n != 0 && irqs == 0)
		mk_fail("queued read: no interrupts");
	else if (n != 0)
		mk_pass("queued read: %u blocks in %u commands, %lu interrupts", BLOCKS,
			n, irqs);
}

static void
written(void)
{
	static const mk_u8 sync[10] = { 0x35 };
	int unit = pd_unit(0, 0);
	unsigned n = transfer("queued write", unit, PD_OUT, WRITE_SEED, WRITE_LBA,
			      WRITE_LBA + WRITE_BLOCKS, 32);
	pd_result_t r;

	if (n == 0)
		return;
	r = command(unit, sync, 10, PD_NONE, 0);
	if (r.status == UDI_OK)
		mk_pass("queued write: %u blocks in %u commands, flushed", WRITE_BLOCKS, n);
	else
		mk_fail("flush: status %x, sense %06x", r.status, r.sense);
}

static void
luns(void)
{
	int a = pd_unit(1, 0), b = pd_unit(1, 1);
	pd_result_t r;

	if (transfer("LUN 0", a, PD_IN, TAG_LUN0, 0, SMALL, 8) == 0 ||
	    transfer("LUN 1", b, PD_IN, TAG_LUN1, 0, SMALL, 8) == 0)
		return;
	memset(&r, 0xFF, sizeof r);
	if (start_rw(b, 0, PD_OUT, 5, 1, BLOCK, 0) == 0)
		finish(b, 0, &r, 5000);
	if (is(&r, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x072700) && r.scsi == 2)
		mk_pass("LUN 0 and 1 have their own data; LUN 1 is write protected");
	else
		mk_fail("write to LUN 1: status %x/%02x, sense %06x", r.status, r.scsi,
			r.sense);
}

/* Both adapters at work on the same line */
static void
shared_line(void)
{
	const mk_pci_dev_t *second = mk_pci_by_id(0x1000, 0x0054, 1);
	int a = pd_unit(0, 0), b = stock_unit("MPSECOND"), i, ok = 1;
	mk_u8 *mine = slot_data(PD_SLOTS - 1);
	smap_u32 sense;
	pd_result_t r;

	if (second == 0 || second->irq != hba->irq || b < 0) {
		mk_fail("the adapters do not share a line");
		return;
	}
	for (i = 0; i < 64 && ok; i++) {
		ok = start_rw(a, 0, PD_IN, (mk_u32)i, 16, 16 * BLOCK, 0) == 0 &&
		     smap_start((smap_u32)b, SMAP_OP_READ, (smap_u32)i * 16, 0, 16, mine) == 0;
		ok = ok && stock_finish(b, &sense) == 16 && finish(a, 0, &r, 5000) &&
		     r.status == UDI_OK &&
		     bad_block(slot_data(0), TAG_DISK, (mk_u32)i, 16) < 0 &&
		     bad_block(mine, TAG_SECOND, (mk_u32)i * 16, 16) < 0;
	}
	if (ok)
		mk_pass("two adapters on line %d: 64 pairs of reads", hba->irq);
	else
		mk_fail("two adapters: pair %d", i);
}

static void
errors(void)
{
	static const mk_u8 capacity[10] = { 0x25 };
	static const mk_u8 unknown[6] = { 0xFF };
	int unit = pd_unit(0, 0), bad = pd_unit(4, 0);
	/* the last LBA and the block size */
	static const mk_u8 size[8] = {
		0, 0, (BLOCKS - 1) >> 8, (BLOCKS - 1) & 0xFF, 0, 0, BLOCK >> 8, 0
	};
	pd_result_t r[8], *p = r;
	int right;

	*p++ = read_one(unit, BLOCKS, 1, BLOCK);		/* 0: beyond the end */
	*p++ = command(unit, unknown, 6, PD_NONE, 0);		/* 1 */
	*p++ = read_one(bad, 96, 8, 8 * BLOCK);			/* 2: I/O error */
	*p++ = read_one(unit, 0, 8, 7 * BLOCK);			/* 3: too much data */
	/* 4: QEMU counts this one wrong, 7680 bytes for a buffer of 4096. */
	*p++ = read_one(unit, 0, 1, 8 * BLOCK);
	*p++ = command(unit, tur, 0, PD_NONE, 0);		/* 5: no CDB */
	*p++ = command(unit, tur, 17, PD_NONE, 0);		/* 6: too long */
	memset(slot_data(0), 0xEE, 64);
	*p++ = command(unit, capacity, 10, PD_IN, 64);		/* 7: asks for 8 */
	right = memcmp(slot_data(0), size, 8) == 0;
	if (is(&r[0], UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x052100) &&
	    is(&r[1], UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x052000) &&
	    is(&r[2], UDI_SCSI_STAT_NONZERO_STATUS_BYTE, 0x0B0006) && r[2].sense_len >= 14)
		mk_pass("sense data: out of range, unknown command, failed read");
	else
		mk_fail("sense data: %x %06x, %x %06x, %x %06x", r[0].status, r[0].sense,
			r[1].status, r[1].sense, r[2].status, r[2].sense);
	if (is(&r[3], UDI_STAT_DATA_OVERRUN, 0) && r[4].status == UDI_STAT_HW_PROBLEM &&
	    r[7].status == UDI_OK && r[7].actual == 8 && right)
		mk_pass("overrun and an impossible count are errors; 8 bytes of 64 are not");
	else
		mk_fail("wrong lengths: %x; %x, %u bytes; %x, %u bytes", r[3].status,
			r[4].status, r[4].actual, r[7].status, r[7].actual);
	if (r[5].status == UDI_STAT_NOT_UNDERSTOOD && r[6].status == UDI_STAT_NOT_UNDERSTOOD &&
	    reads_well(bad, TAG_BAD, 101, 100) && reads_well(unit, TAG_DISK, 0, 128))
		mk_pass("invalid requests are refused; both disks still read");
	else
		mk_fail("invalid requests: %x, %x", r[5].status, r[6].status);
}

/* QEMU charges aborted reads to the slow disk's rate too. Wait until a read is
 * served at once, and then until that one is forgotten. */
static void
rested(int unit)
{
	mk_u64 before, took;
	int i;

	for (i = 0; i < 10; i++) {
		before = mk_ticks;
		(void)read_one(unit, 0, 1, BLOCK);
		took = mk_ticks - before;
		mk_udi_run(600);
		if (took < 200)
			break;
	}
}

/* Put n reads on the slow disk, 8 blocks each or more. The first is served at
 * once. QEMU counts each 8 blocks as a command. */
static unsigned slow_count;

static void
slow_reads(int n, unsigned count, unsigned ms)
{
	int unit = pd_unit(5, 0), s;

	slow_count = count;
	rested(unit);
	for (s = 0; s < n; s++) {
		memset(slot_data(s), 0xEE, count * BLOCK);
		(void)start_rw(unit, s, PD_IN, (mk_u32)s * count, count,
			       count * BLOCK, ms);
	}
	mk_udi_run(30);
}

/* Collect them: how many are good and how many ended with status. -1 if one
 * is neither. */
static int
slow_results(int n, unsigned status, int *good)
{
	int unit = pd_unit(5, 0), s, ended = 0;
	pd_result_t r;

	*good = 0;
	for (s = 0; s < n; s++) {
		finish(unit, s, &r, 20000);
		if (r.status == UDI_OK && r.actual == slow_count * BLOCK &&
		    bad_block(slot_data(s), TAG_SLOW, (mk_u32)s * slow_count,
			      slow_count) < 0)
			++*good;
		else if (r.status == status)
			ended++;
		else {
			mk_printf("mk: slow read %d: status %x, sense %06x\n", s,
				  r.status, r.sense);
			return -1;
		}
	}
	return ended;
}

static int
control(int unit, unsigned func, unsigned depth, unsigned *status)
{
	mk_u64 until = mk_ticks + 10000;

	if (pd_ctl(unit, func, depth) != 0)
		return 0;
	while (!pd_ctl_done(unit, status)) {
		if (mk_ticks >= until)
			return 0;
		mk_udi_run(1);
	}
	return 1;
}

/* More than the driver takes for one unit. The others have to go on. */
static void
overflow(void)
{
	int unit = pd_unit(5, 0), s, good = 0, refused = 0, ended = 0, other;
	unsigned st = ~0U;
	pd_result_t r;

	slow_reads(PD_SLOTS, 8, 0);
	for (s = 0; s < PD_SLOTS; s++)
		if (pd_done(unit, s, &r)) {
			good += r.status == UDI_OK;
			refused += r.status == UDI_STAT_RESOURCE_UNAVAIL;
		}
	other = transfer("during the overflow", pd_unit(0, 0), PD_IN, TAG_DISK, 0, 512, 8) != 0;
	(void)control(unit, UDI_SCSI_CTL_LUN_RESET, 0, &st);
	mk_udi_run(100);
	for (s = 0; s < PD_SLOTS; s++)
		if (pd_done(unit, s, &r)) {
			good += r.status == UDI_OK;
			ended += r.status == UDI_STAT_ABORTED;
		}
	if (refused >= 16 && refused <= 20 && ended >= 32 &&
	    good + refused + ended == PD_SLOTS && other && st == UDI_OK && settle(unit) == 1)
		mk_pass("%d commands for one disk: %d refused, other disks go on, a reset "
			"ends the rest", PD_SLOTS, refused);
	else
		mk_fail("overflow: %d done, %d refused, %d ended by a reset (%x)", good,
			refused, ended, st);
}

static void
timeouts(void)
{
	int ended, good, unit = pd_unit(5, 0);

	/* The limit passes for some. The abort takes effect. */
	slow_reads(3, 8, 300);
	ended = slow_results(3, UDI_STAT_TIMEOUT, &good);
	if (ended >= 1 && good >= 1 && settle(unit) >= 0 && reads_well(unit, TAG_SLOW, 40, 8))
		mk_pass("timeout: slow commands are aborted, the disk still reads");
	else
		mk_fail("timeout: %d good, %d timed out", good, ended);

	/* QEMU cannot abort these in time, so the adapter gets a reset. It needs
	 * 11 s for them, but the driver waits 3 s. That is far enough apart for
	 * a guest whose clock falls behind on a busy host. */
	slow_reads(12, 16, 300);
	ended = slow_results(12, UDI_STAT_TIMEOUT, &good);
	if (ended >= 1 && settle(unit) >= 0 && settle(pd_unit(0, 0)) >= 0 &&
	    reads_well(unit, TAG_SLOW, 40, 8) &&
	    reads_well(pd_unit(0, 0), TAG_DISK, 0, 128))
		mk_pass("timeout: a stuck abort ends in an adapter reset");
	else
		mk_fail("stuck abort: %d good, %d timed out", good, ended);
}

/* udi_channel_op_abort() on a command at the IOC and on one in the queue */
static void
aborts(void)
{
	int unit = pd_unit(5, 0), ended, good;
	unsigned st = ~0U, st2 = ~0U;
	pd_result_t queued, sent;

	(void)control(unit, UDI_SCSI_CTL_SET_QUEUE_DEPTH, 2, &st);
	slow_reads(4, 8, 0);
	pd_abort(unit, 3);
	finish(unit, 3, &queued, 100);
	pd_abort(unit, 1);
	finish(unit, 1, &sent, 5000);
	/* 1 and 3 are free again: let two good reads take their place. */
	(void)start_rw(unit, 1, PD_IN, 8, 8, 8 * BLOCK, 0);
	(void)start_rw(unit, 3, PD_IN, 24, 8, 8 * BLOCK, 0);
	ended = slow_results(4, UDI_STAT_ABORTED, &good);
	(void)control(unit, UDI_SCSI_CTL_SET_QUEUE_DEPTH, 0, &st2);
	if (st == UDI_OK && st2 == UDI_OK && queued.status == UDI_STAT_ABORTED &&
	    sent.status == UDI_STAT_ABORTED && ended == 0 && good == 4)
		mk_pass("abort: one queued command and one at the IOC, the others finish");
	else
		mk_fail("abort: queued %x, sent %x, others %d good, depth %x %x",
			queued.status, sent.status, good, st, st2);
}

static void
controls(void)
{
	static const struct {
		unsigned func, why;
		int attention;			/* unit attention afterwards */
	} t[] = {
		{ UDI_SCSI_CTL_ABORT_TASK_SET, UDI_STAT_ABORTED, 0 },
		{ UDI_SCSI_CTL_CLEAR_TASK_SET, UDI_STAT_ABORTED, 0 },
		{ UDI_SCSI_CTL_LUN_RESET, UDI_STAT_ABORTED, 1 },
		{ UDI_SCSI_CTL_TGT_RESET, UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET, 1 },
		{ UDI_SCSI_CTL_BUS_RESET, UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET, 1 }
	};
	int unit = pd_unit(5, 0), ended, good, attention, ok = 1;
	unsigned i, st;

	for (i = 0; i < sizeof t / sizeof t[0]; i++) {
		slow_reads(4, 8, 0);
		st = ~0U;
		(void)control(unit, t[i].func, 0, &st);
		ended = slow_results(4, t[i].why, &good);
		attention = settle(unit);
		if (st != UDI_OK || ended < 1 || attention != t[i].attention) {
			mk_fail("control function %u: status %x, %d ended, %d good, "
				"attention %d", t[i].func, st, ended, good, attention);
			ok = 0;
		}
	}
	st = ~0U;
	(void)control(unit, UDI_SCSI_CTL_CLEAR_ACA, 0, &st);
	(void)settle(pd_unit(0, 0));		/* the bus reset hit it too */
	if (ok && st == UDI_STAT_NOT_SUPPORTED && reads_well(unit, TAG_SLOW, 0, 8))
		mk_pass("control: abort and clear task set, unit, target and bus reset");
	else if (ok)
		mk_fail("control: after the resets, CLEAR ACA gave %x", st);
}

/* The IOC faults on a request of an unknown kind, sent behind the driver's
 * back while it has commands out. */
static void
fault(void)
{
	volatile mk_u32 *regs = mk_mmio_map(hba->bar[1].base, 0x100);
	mk_u8 *frame = mk_pages_alloc(1);
	int unit = pd_unit(5, 0), ended, good;

	if (frame == 0) {
		mk_fail("fault: no memory");
		return;
	}
	slow_reads(4, 8, 0);
	frame[3] = 0x7F;
	__sync_synchronize();
	regs[0x40 / 4] = (mk_u32)(mk_uptr)frame;
	mk_udi_run(1);
	ended = slow_results(4, UDI_SCSI_STAT_ABORTED_HD_BUS_RESET, &good);
	if (ended >= 1 && settle(unit) >= 0 && settle(pd_unit(0, 0)) >= 0 &&
	    reads_well(unit, TAG_SLOW, 0, 8) &&
	    transfer("after the fault", pd_unit(0, 0), PD_IN, TAG_DISK, 0, WRITE_LBA,
		     32) != 0)
		mk_pass("IOC fault: the adapter restarts, open commands are reported");
	else
		mk_fail("IOC fault: %d ended, %d good", ended, good);
	mk_pages_free(frame, 1);
}

/* Without interrupts the timer finds the replies. */
static void
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(hba->bdf, 4, 2);
	mk_u64 before, during;
	int ok, again;

	mk_pci_write(hba->bdf, 4, 2, cmd | 0x400);
	before = mk_irq_count(hba->irq);
	ok = reads_well(pd_unit(0, 0), TAG_DISK, 0, 128);
	during = mk_irq_count(hba->irq) - before;
	mk_pci_write(hba->bdf, 4, 2, cmd);
	before = mk_irq_count(hba->irq);
	again = reads_well(pd_unit(0, 0), TAG_DISK, 128, 128) &&
		mk_irq_count(hba->irq) > before;
	if (ok && during == 0 && again)
		mk_pass("INTx off: the timer finds the reply; with INTx on, interrupts again");
	else
		mk_fail("INTx off: read %d, %lu interrupts, afterwards %d", ok, during,
			again);
}

static void
pulled(void)
{
	int unit = pd_unit(6, 0);
	pd_result_t r;

	if (settle(unit) < 0 || settle(pd_unit(1, 0)) < 0 ||	/* the resets */
	    !reads_well(unit, TAG_PULL, 0, 8) || !mk_host("pull", 0, 0)) {
		mk_fail("pull: the disk does not read");
		return;
	}
	r = command(unit, tur, 6, PD_NONE, 0);
	if (r.status == UDI_SCSI_STAT_NOT_PRESENT &&
	    reads_well(pd_unit(1, 0), TAG_LUN0, 0, 8))
		mk_pass("a removed disk is reported as not present");
	else
		mk_fail("removed disk: status %x", r.status);
}

/* The slow disk has commands at the IOC and in the driver's queue. pd.c
 * reports any that the driver keeps. */
static void
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	int unit = pd_unit(5, 0), s, good = 0, ended = 0, ok;
	pd_result_t r;
	unsigned st;

	(void)control(unit, UDI_SCSI_CTL_SET_QUEUE_DEPTH, 3, &st);
	slow_reads(8, 8, 0);
	ok = mk_unbind("udi_mptsas", 20000);
	for (s = 0; s < 8; s++) {
		if (!pd_done(unit, s, &r))
			continue;
		good += r.status == UDI_OK;
		ended += r.status == UDI_STAT_TERMINATED;
	}
	if (!ok || good + ended != 8 || ended < 6 || mk_bound("udi_mptsas") != 1 ||
	    pd_units() != 0) {
		mk_fail("unbind: %d, %d good, %d terminated", ok, good, ended);
		return;
	}
	if (!mk_host("unbound", 0, 0))
		return;
	if (mk_udi_heap_used() + DRIVER_PAGES * MK_PAGE > heap)
		mk_fail("unbind: heap %lu, then %lu", heap, mk_udi_heap_used());
	else
		mk_pass("unbind with 8 commands outstanding: %lu KiB freed",
			(heap - mk_udi_heap_used()) / 1024);
}

/* The registers vanish while reads are out, as if the adapter had lost power.
 * The driver tries a reset for 20 s and then gives up. */
static void
dead(void)
{
	mk_u32 cmd = mk_pci_read(hba->bdf, 4, 2);
	int unit = pd_unit(5, 0), s, good = 0, failed = 0, ok;
	unsigned st = ~0U;
	pd_result_t r;

	slow_reads(4, 8, 0);
	mk_pci_write(hba->bdf, 4, 2, cmd & ~2U);
	for (s = 0; s < 4; s++) {
		finish(unit, s, &r, 30000);
		good += r.status == UDI_OK;
		failed += r.status == UDI_STAT_HW_PROBLEM;
	}
	r = command(pd_unit(0, 0), tur, 6, PD_NONE, 0);
	(void)control(unit, UDI_SCSI_CTL_LUN_RESET, 0, &st);
	if (failed >= 1 && good + failed == 4 && r.status == UDI_STAT_HW_PROBLEM &&
	    st == UDI_STAT_HW_PROBLEM)
		mk_pass("dead adapter: old and new commands fail");
	else
		mk_fail("dead adapter: %d good, %d failed, new %x, control %x", good,
			failed, r.status, st);
	ok = mk_unbind("udi_mptsas", 10000);
	mk_pci_write(hba->bdf, 4, 2, cmd);
	if (ok && mk_bound("udi_mptsas") == 1)
		mk_pass("dead adapter: the driver unbinds");
	else
		mk_fail("dead adapter: no unbind");
}

static void
test(void)
{
	mk_udi_report();
	data = mk_pages_alloc(PD_SLOTS * CHUNK / MK_PAGE);
	hba = mk_pci_by_id(0x1000, 0x0054, 0);
	if (data == 0 || hba == 0) {
		mk_fail("no memory or no adapter");
		return;
	}
	units();
	queued();
	if (mk_variant()[0] == 'b')
		return;
	if (mk_variant()[0] == 'd') {
		dead();
		stock_read("MPSECOND", TAG_SECOND, BLOCK);
		return;
	}
	luns();
	stock_read("MPCD", TAG_CD, 2048);
	stock_read("MPSTOCK", TAG_STOCK, BLOCK);
	stock_read("MPSECOND", TAG_SECOND, BLOCK);
	shared_line();
	errors();
	overflow();
	no_interrupt();
	timeouts();
	aborts();
	controls();
	fault();
	written();
	pulled();
	unbind();
	stock_read("MPSECOND", TAG_SECOND, BLOCK);	/* the other one works on */
	if (mk_unbind("udi_mptsas", 5000))
		mk_pass("the second adapter unbinds too");
	else
		mk_fail("the second adapter does not unbind");
}

MK_GROUP = { .name = "mptsas", .test = test, .use = "scsimap_cd" };
