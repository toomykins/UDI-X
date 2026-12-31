/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A UFS host controller through udi_ufs. The ordinary SCSI disk mapper has four
 * of the logical units. pd.c has the slow one, for commands in parallel, aborts
 * and resets. run.sh lists the units. */
#define UDI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi_env.h>
#include <udi_scsi.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "smap_disk.h"
#include "pd.h"

#define MS	10000UL
#define SECTOR	512U			/* of disk_image.py */
#define BLOCK	4096U			/* of the units */
#define CHUNK	(SMAP_MAX_XFER / BLOCK)

/* blocks of the units */
#define N_READ	512U
#define N_WRITE	768U
#define N_BAD	256U
#define N_LAST	128U
#define N_OTHER	192U			/* at the second controller */

/* what is written: to disk 2, and to the slow disk 3. See run.sh. */
#define W_FIRST	8U
#define W_COUNT	500U
#define W_SEED	21
#define S_FIRST	300U
#define S_COUNT	8U			/* in aborts(), and again in unbind() */
#define S_SEED	22

/* DMA memory of a controller: eight buffers of 64 KiB and three pages */
#define BUFFERS	((8 * 16 + 3) * MK_PAGE)
/* The allocator may round the same requests differently, by a few bytes. Every
 * object of a driver is larger. */
#define ROUNDING	128

static mk_u8 buf[SMAP_MAX_XFER + BLOCK] __attribute__((aligned(16)));
static mk_u8 many[PD_SLOTS][SMAP_MAX_XFER];
static const mk_pci_dev_t *hba;
static unsigned rd_unit, wr_unit, bad_unit, last_unit, other_unit; /* scsimap's numbers */

/* ---- expected data: disk_image.py --------------------------------------- */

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

/* The first bad sector in blocks of data, or -1. */
static int
bad_sector_in(const mk_u8 *data, unsigned tag, mk_u32 lba, unsigned blocks)
{
	mk_u32 at = lba * (BLOCK / SECTOR);
	mk_u8 want[SECTOR];
	unsigned i, k;

	for (k = 0; k < blocks * (BLOCK / SECTOR); k++, at++) {
		i = put(want, "MK-UDI-DISK ", tag);
		i += put(want + i, " LBA ", at);
		want[i++] = '\n';
		for (; i < SECTOR; i++)
			want[i] = (mk_u8)(at * 131 + i * 7 + tag * 17);
		if (memcmp(data + SECTOR * k, want, SECTOR) != 0)
			return (int)at;
	}
	return -1;
}

static mk_u32
be32(const mk_u8 *p)
{
	return (mk_u32)p[0] << 24 | (mk_u32)p[1] << 16 | (mk_u32)p[2] << 8 | p[3];
}

/* READ or WRITE, 6 to 16 bytes long */
static unsigned
rw_cdb(mk_u8 *c, unsigned op, mk_u32 lba, unsigned count)
{
	unsigned len = op < 0x20 ? 6 : op < 0x60 ? 10 : op < 0xA0 ? 16 : 12;
	unsigned at = len == 6 ? 0 : len == 16 ? 6 : 2, i;

	memset(c, 0, 16);
	c[0] = (mk_u8)op;
	for (i = 0; i < 4; i++)
		c[at + i] |= (mk_u8)(lba >> (24 - 8 * i));
	c[len == 6 ? 4 : len == 10 ? 8 : len == 12 ? 9 : 13] = (mk_u8)count;
	return len;
}

/* ---- through scsimap ---------------------------------------------------- */

/* One CDB with exact expectations. Data-in must not go past `actual'. */
static int
cdb(unsigned unit, const mk_u8 *c, unsigned clen, unsigned dir, unsigned len, int rc,
    unsigned actual, mk_u32 sense)
{
	mk_u32 got = 0, s = 0;
	int r;

	if (dir == PD_IN)
		memset(buf, 0xEE, sizeof buf);
	r = smap_cdb(unit, c, clen, dir, buf, len, &got, &s);
	if (r != rc || s != sense || (r == 0 && got != actual) ||
	    (dir == PD_IN && r == 0 && buf[got] != 0xEE))
		return mk_fail("ufs CDB %02x: rc %d, %u bytes, sense %06x; expected "
			       "%d, %u, %06x", c[0], r, got, s, rc, actual, sense);
	return 1;
}

static int
read_ok(const char *what, unsigned unit, unsigned tag, mk_u32 lba, unsigned count)
{
	mk_u32 sense = 0;
	int r, bad;

	memset(buf, 0xEE, sizeof buf);
	r = smap_read(unit, lba, 0, count, buf, &sense);
	if (r != (int)count)
		return mk_fail("ufs %s: LBA %u+%u: rc %d, sense %06x", what, lba, count, r,
			       sense);
	bad = bad_sector_in(buf, tag, lba, count);
	return bad < 0 || mk_fail("ufs %s: sector %d has wrong data", what, bad);
}

/* ---- through pd.c ------------------------------------------------------- */

static int
start_read(int slot, mk_u32 lba, unsigned count, unsigned ms)
{
	mk_u8 c[16];
	unsigned n = rw_cdb(c, 0x28, lba, count);

	memset(many[slot], 0xEE, count * BLOCK);
	return pd_start(slot, c, n, PD_IN, many[slot], count * BLOCK, ms) == 0;
}

static int
finish(int slot, pd_result_t *r)
{
	mk_u64 end = mk_ticks + MS;

	while (!pd_done(slot, r)) {
		if (mk_ticks > end)
			return mk_fail("ufs: command %d has no answer", slot);
		mk_udi_run(1);
	}
	return 1;
}

static int
tur(pd_result_t *r)
{
	static const mk_u8 c[6] = { 0 };

	return pd_start(0, c, 6, 0, 0, 0, MS) == 0 && finish(0, r);
}

/* Part 0 or 1 of what is written to the slow disk */
static int
start_write(int slot, unsigned part)
{
	unsigned i, n;
	mk_u8 c[16];

	for (i = 0; i < S_COUNT * BLOCK; i++)
		many[slot][i] = mk_pattern(S_SEED, part * S_COUNT * BLOCK + i);
	n = rw_cdb(c, 0x2A, S_FIRST + part * S_COUNT, S_COUNT);
	return pd_start(slot, c, n, PD_OUT, many[slot], S_COUNT * BLOCK, 30000) == 0;
}

/* A read that has to be right, after an accident. */
static int
slow_ok(const char *what, mk_u32 lba)
{
	pd_result_t r = { 0 };

	if (!start_read(0, lba, 2, MS) || !finish(0, &r) || r.status != UDI_OK ||
	    r.actual != 2 * BLOCK || bad_sector_in(many[0], 3, lba, 2) >= 0)
		return mk_fail("ufs %s: next read: status %x/%x, sense %06x", what, r.status,
			       r.scsi_status, r.sense);
	return 1;
}

/* Fill all the slots: eight commands go to the controller, four wait. */
static int
start_many(unsigned count)
{
	int k;

	for (k = 0; k < PD_SLOTS; k++)
		if (!start_read(k, (mk_u32)k * count, count, 30000))
			return mk_fail("ufs: command %d not sent", k);
	(void)mk_udi_poll();
	return 1;
}

/* ---- the checks, in order ----------------------------------------------- */

/* QEMU gives all units the same name. Units that went still have a size. */
static int
find(mk_u32 blocks, unsigned *unit)
{
	mk_u32 bs, lo, hi;

	for (*unit = 0; *unit < smap_units(); ++*unit)
		if (smap_ready(*unit) && smap_info(*unit, &bs, &lo, &hi, 0) == 0 && bs == BLOCK &&
		    hi == 0 && lo == blocks)
			return 1;
	return mk_fail("ufs: no unit with %u blocks", blocks);
}

static int
units(mk_u32 power_on)
{
	static const mk_u8 luns[] = { 0, 1, 5, 6, 31 };
	static const mk_u8 report[12] = { 0xA0, 0, 0, 0, 0, 0, 0, 0, 16, 0, 0, 0 };
	pd_result_t r = { 0 };
	unsigned k;

	if (!find(N_READ, &rd_unit) || !find(N_WRITE, &wr_unit) || !find(N_BAD, &bad_unit) ||
	    !find(N_LAST, &last_unit) || (mk_variant()[0] != 's' && !find(N_OTHER, &other_unit)))
		return 0;
	if (!pd_bound())
		return mk_fail("ufs: no slow disk");
	/* the unit attention of a power-on, which scsimap took from the others */
	if (!tur(&r) || r.sense != power_on || !tur(&r) || r.status != UDI_OK)
		return mk_fail("ufs: slow disk: status %x/%x, sense %06x", r.status,
			       r.scsi_status, r.sense);
	/* a list that is shorter than the CDB allows */
	if (!cdb(rd_unit, report, 12, PD_IN, 4096, 0, 8 + 8 * sizeof luns, 0))
		return 0;
	for (k = 0; k < sizeof luns; k++)
		if (be32(buf) != 8 * sizeof luns || buf[8 + 8 * k] != 0 ||
		    buf[8 + 8 * k + 1] != luns[k])
			return mk_fail("ufs: REPORT LUNS: wrong entry %u", k);
	return read_ok("units", rd_unit, 1, 0, 1) && read_ok("units", wr_unit, 2, 0, 1) &&
	       read_ok("units", bad_unit, 4, 0, 1) &&
	       read_ok("units", last_unit, 5, N_LAST - CHUNK, CHUNK) &&
	       slow_ok("units", 0);
}

/* Every block, and every READ. */
static int
read_all(void)
{
	static const mk_u8 ops[] = { 0x08, 0x28, 0xA8, 0x88 };
	mk_u64 irqs = mk_irq_count(hba->irq);
	unsigned n, k = 0;
	mk_u32 lba;
	mk_u8 c[16];

	for (lba = 0; lba < N_READ; lba += n, k++) {
		n = k % 3 == 0 ? CHUNK : 1 + k * 7 % CHUNK;
		if (n > N_READ - lba)
			n = N_READ - lba;
		if (!read_ok("read", rd_unit, 1, lba, n))
			return 0;
	}
	for (n = 0; n < sizeof ops; n++) {
		lba = 400 + n;
		if (!cdb(rd_unit, c, rw_cdb(c, ops[n], lba, 3), PD_IN, 3 * BLOCK, 0,
			 3 * BLOCK, 0))
			return 0;
		if (bad_sector_in(buf, 1, lba, 3) >= 0)
			return mk_fail("ufs read: opcode %02x: wrong data", ops[n]);
	}
	irqs = mk_irq_count(hba->irq) - irqs;
	if (irqs < k)
		return mk_fail("ufs read: %lu interrupts for %u commands", irqs, k);
	return mk_pass("ufs read: %u blocks in %u commands, %lu interrupts", N_READ, k, irqs);
}

/* Lengths that are not the buffer's, or no multiple of four, and sense data. */
static int
lengths(void)
{
	static const mk_u8 pages[6] = { 0x12, 1, 0, 0, 7, 0 };
	static const mk_u8 mode6[6] = { 0x1A, 0, 0x08, 0, 191, 0 };
	static const mk_u8 mode10[10] = { 0x5A, 0, 0x08, 0, 0, 0, 0, 0, 36, 0 };
	static const mk_u8 cap[10] = { 0x25 };
	static const mk_u8 cap16[16] = { 0x9E, 0x10, [13] = 32 };
	static const mk_u8 unknown[6] = { 0x02 };
	mk_u8 c[16];
	unsigned n;

	/* the list of pages, cut after seven bytes */
	if (!cdb(rd_unit, pages, 6, PD_IN, 7, 0, 7, 0))
		return 0;
	if (buf[0] != 0 || buf[1] != 0 || buf[4] != 0 || buf[3] < 3)
		return mk_fail("ufs: wrong page list, header %08x", be32(buf));
	/* header, block descriptor and caching page */
	if (!cdb(rd_unit, mode6, 6, PD_IN, 256, 0, 191, 0))
		return 0;
	if (buf[0] != 31 || !(buf[2] & 0x80) || buf[12] != 8)
		return mk_fail("ufs: wrong mode page, header %08x", be32(buf));
	if (!cdb(wr_unit, mode10, 10, PD_IN, 36, 0, 36, 0))
		return 0;
	if (buf[1] != 34 || (buf[3] & 0x80))
		return mk_fail("ufs: wrong mode page, header %08x", be32(buf));
	if (!cdb(rd_unit, cap, 10, PD_IN, 64, 0, 8, 0))
		return 0;
	if (be32(buf) != N_READ - 1 || be32(buf + 4) != BLOCK)
		return mk_fail("ufs: READ CAPACITY says %u", be32(buf));
	if (!cdb(last_unit, cap16, 16, PD_IN, 32, 0, 32, 0))
		return 0;
	if (be32(buf) != 0 || be32(buf + 4) != N_LAST - 1 || be32(buf + 8) != BLOCK)
		return mk_fail("ufs: READ CAPACITY(16) says %u", be32(buf + 4));
	/* a block of data in a larger buffer */
	n = rw_cdb(c, 0x28, 77, 1);
	if (!cdb(rd_unit, c, n, PD_IN, 3 * BLOCK, 0, BLOCK, 0))
		return 0;
	if (bad_sector_in(buf, 1, 77, 1) >= 0)
		return mk_fail("ufs lengths: wrong data");
	/* past the end, and an opcode that disks do not have */
	n = rw_cdb(c, 0x28, N_READ - 1, 2);
	if (!cdb(rd_unit, c, n, PD_IN, 2 * BLOCK, -4, 0, 0x052100) ||
	    !cdb(rd_unit, unknown, 6, 0, 0, -4, 0, 0x052000) ||
	    !read_ok("lengths", rd_unit, 1, 77, 9))
		return 0;
	return mk_pass("ufs: short transfers and sense data");
}

/* Two controllers on one interrupt line, each with a command at the same time.
 * The timer would hide a lost interrupt, so the time counts too. */
static int
shared_line(void)
{
	const mk_pci_dev_t *b = mk_pci_by_id(0x1b36, 0x0013, 1);
	mk_u64 irqs = mk_irq_count(hba->irq), start = mk_ticks, end;
	unsigned k, rounds = N_OTHER / CHUNK;
	int i, r[2];

	if (!b || b->irq != hba->irq)
		return mk_fail("ufs: the controllers do not share an interrupt line");
	for (k = 0; k < rounds; k++) {
		if (smap_start(rd_unit, SMAP_OP_READ, k * CHUNK, 0, CHUNK, buf) != 0 ||
		    smap_start(other_unit, SMAP_OP_READ, k * CHUNK, 0, CHUNK, many[0]) != 0)
			return mk_fail("ufs shared line: reads not sent");
		end = mk_ticks + MS;
		for (i = 0, r[0] = r[1] = -7; i < 2; i += r[i] != -7) {
			r[i] = smap_poll(i ? other_unit : rd_unit, 0);
			if (r[i] == -7 && mk_ticks > end)
				return mk_fail("ufs shared line: no answer");
			(void)mk_udi_poll();
		}
		if (r[0] != (int)CHUNK || r[1] != (int)CHUNK ||
		    bad_sector_in(buf, 1, k * CHUNK, CHUNK) >= 0 ||
		    bad_sector_in(many[0], 6, k * CHUNK, CHUNK) >= 0)
			return mk_fail("ufs shared line: LBA %u: %d and %d", k * CHUNK, r[0], r[1]);
	}
	irqs = mk_irq_count(hba->irq) - irqs;
	if (irqs < rounds || mk_ticks - start >= rounds * 100)
		return mk_fail("ufs shared line: %lu interrupts, %lu ms", irqs,
			       mk_ticks - start);
	return mk_pass("ufs: two controllers share an interrupt line, %u blocks from both",
		       N_OTHER);
}

static int
arm(unsigned unit, mk_u32 blocks)
{
	char id[40];

	return (smap_ident(unit, id, sizeof id) == 0 &&
		smap_arm_write(unit, blocks, 0, id) == 0) || mk_fail("ufs: not armed");
}

static int
write_disk(void)
{
	static const mk_u8 ops[] = { 0x2A, 0x8A, 0xAA, 0x0A };
	unsigned at, n, k = 0, i;
	mk_u32 sense;
	mk_u8 c[16];
	int r;

	if (!arm(wr_unit, N_WRITE))
		return 0;
	for (at = 0; at < W_COUNT; at += n, k++) {
		n = k % 4 == 0 ? CHUNK : 1 + k * 5 % CHUNK;
		if (n > W_COUNT - at)
			n = W_COUNT - at;
		for (i = 0; i < n * BLOCK; i++)
			buf[i] = mk_pattern(W_SEED, at * BLOCK + i);
		if (!cdb(wr_unit, c, rw_cdb(c, ops[k % 4], W_FIRST + at, n), PD_OUT,
			 n * BLOCK, 0, n * BLOCK, 0))
			return 0;
	}
	if (smap_flush(wr_unit, &sense) != 0)
		return mk_fail("ufs write: flush: sense %06x", sense);
	for (at = 0; at < W_COUNT; at += n) {
		n = W_COUNT - at < CHUNK ? W_COUNT - at : CHUNK;
		r = smap_read(wr_unit, W_FIRST + at, 0, n, buf, &sense);
		for (i = 0; r == (int)n && i < n * BLOCK; i++)
			if (buf[i] != mk_pattern(W_SEED, at * BLOCK + i))
				r = -99;
		if (r != (int)n)
			return mk_fail("ufs write: reading back LBA %u: rc %d", W_FIRST + at, r);
	}
	if (!read_ok("write", wr_unit, 2, 0, W_FIRST) ||
	    !read_ok("write", wr_unit, 2, W_FIRST + W_COUNT, CHUNK))
		return 0;
	return mk_pass("ufs write: %u blocks in %u commands", W_COUNT, k);
}

static int
read_only(void)
{
	mk_u8 c[16];

	/* The mapper lets it through. The unit refuses, DATA PROTECT. */
	memset(buf, 0x55, BLOCK);
	if (!arm(rd_unit, N_READ) ||
	    !cdb(rd_unit, c, rw_cdb(c, 0x2A, 5, 1), PD_OUT, BLOCK, -5, 0, 0x072700))
		return 0;
	(void)smap_disarm(rd_unit);
	return read_ok("read-only", rd_unit, 1, 5, 1) &&
	       mk_pass("ufs: a write to the read-only disk fails (07/27/00)");
}

/* Sector 100 is in block 12. */
static int
bad_sector(void)
{
	mk_u32 sense = 0;
	int r = smap_read(bad_unit, 10, 0, 4, buf, &sense);

	/* what QEMU makes of EIO: ABORTED COMMAND, I/O PROCESS TERMINATED */
	if (r != -4 || sense != 0x0B0006)
		return mk_fail("ufs bad sector: rc %d, sense %06x", r, sense);
	return read_ok("bad sector", bad_unit, 4, 10, 2) &&
	       read_ok("bad sector", bad_unit, 4, 13, 8) &&
	       mk_pass("ufs: a read error gives its sense data, the blocks around it work");
}

static int
parallel(void)
{
	pd_result_t r;
	int k;

	if (!start_many(CHUNK))
		return 0;
	/* Another unit is not held up, unless there is only one slot. */
	if (!mk_variant()[0] && !read_ok("parallel", rd_unit, 1, 300, CHUNK))
		return 0;
	if (pd_done(PD_SLOTS - 1, &r))
		return mk_fail("ufs parallel: the slow disk is not slow");
	for (k = 0; k < PD_SLOTS; k++)
		if (!finish(k, &r) || r.status != UDI_OK || r.actual != SMAP_MAX_XFER ||
		    bad_sector_in(many[k], 3, (mk_u32)k * CHUNK, CHUNK) >= 0)
			return mk_fail("ufs parallel: command %d: status %x, %lu bytes", k,
				       r.status, r.actual);
	return mk_pass("ufs: %d commands of 64 KiB at a time", PD_SLOTS);
}

/* Read 6 and write 7 are with the controller, 10 waits in the driver. QEMU does
 * not know aborts. The driver answers the read at once and keeps its slot until
 * the controller is through with it. The write is allowed to finish. */
static int
aborts(void)
{
	pd_result_t r, six;
	unsigned n, want;
	int k;

	for (k = 0; k < PD_SLOTS; k++)
		if (!(k == 7 ? start_write(k, 0) : start_read(k, (mk_u32)k * 8, 8, 30000)))
			return mk_fail("ufs abort: command %d not sent", k);
	(void)mk_udi_poll();
	pd_abort(6);
	pd_abort(7);
	pd_abort(10);
	mk_udi_run(50);
	if (!pd_done(6, &six) || six.status != UDI_STAT_ABORTED || pd_done(5, &r))
		return mk_fail("ufs abort: the running read did not end first");
	for (k = 0; k < PD_SLOTS; k++) {
		if (k == 6)
			continue;
		want = k == 10 ? UDI_STAT_ABORTED : UDI_OK;
		if (!finish(k, &r) || r.status != want ||
		    (want == UDI_OK && k != 7 &&
		     bad_sector_in(many[k], 3, (mk_u32)k * 8, 8) >= 0))
			return mk_fail("ufs abort: command %d: status %x, not %x", k, r.status,
				       want);
	}
	/* the late data went to the lost slot only */
	for (n = 0; n < 8 * BLOCK; n++)
		if (many[6][n] != 0xEE)
			return mk_fail("ufs abort: the aborted read has data");
	return slow_ok("abort", 100) &&
	       mk_pass("ufs: aborted a running and a waiting read, a write finished");
}

/* The abort of the late command fails, so the driver resets the controller. */
static int
deadline(void)
{
	unsigned done = 0, ended = 0;
	pd_result_t r;
	int k;

	for (k = 0; k < 8; k++)
		if (!start_read(k, (mk_u32)k * 8, 8, k == 7 ? 50 : 30000))
			return mk_fail("ufs deadline: command %d not sent", k);
	for (k = 0; k < 8; k++) {
		if (!finish(k, &r))
			return 0;
		if (k < 7 && r.status == UDI_OK)
			done++;
		else if (r.status == (k == 7 ? UDI_STAT_TIMEOUT :
				      UDI_SCSI_STAT_ABORTED_HD_BUS_RESET))
			ended++;
		else
			return mk_fail("ufs deadline: command %d: status %x", k, r.status);
	}
	if (ended < 3)
		return mk_fail("ufs deadline: only %u commands ended", ended);
	return slow_ok("deadline", 110) && read_ok("deadline", rd_unit, 1, 0, CHUNK) &&
	       mk_pass("ufs: a late command leads to a reset, %u finished, %u ended", done,
		       ended);
}

static int
ctl(unsigned func, unsigned *status)
{
	mk_u64 end = mk_ticks + MS;

	if (pd_ctl(func) != 0)
		return mk_fail("ufs control %u not sent", func);
	while (!pd_ctl_done(status)) {
		if (mk_ticks > end)
			return mk_fail("ufs control %u: no answer", func);
		mk_udi_run(1);
	}
	return 1;
}

/* One control request with twelve commands out. They all end with `want'. Those
 * the disk was quicker with may succeed, but it has to be more than the four
 * that the controller did not have. */
static int
control(unsigned func, unsigned want)
{
	unsigned st = 0, ended = 0;
	pd_result_t r;
	int k;

	if (!start_many(8) || !ctl(func, &st))
		return 0;
	/* the answers to the commands come first */
	for (k = 0; k < PD_SLOTS; k++) {
		if (!pd_done(k, &r) || (r.status != want && r.status != UDI_OK))
			return mk_fail("ufs control %u: command %d: status %x", func, k,
				       r.status);
		ended += r.status == want;
	}
	if (st != UDI_OK || ended <= PD_SLOTS - 8)
		return mk_fail("ufs control %u: status %x, ended %u commands", func, st, ended);
	return slow_ok("control", 120) && read_ok("control", rd_unit, 1, 0, CHUNK);
}

static int
controls(void)
{
	pd_result_t r = { 0 };
	unsigned st = 0;
	int k;

	if (!control(UDI_SCSI_CTL_ABORT_TASK_SET, UDI_STAT_ABORTED) ||
	    !control(UDI_SCSI_CTL_TGT_RESET, UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET) ||
	    !control(UDI_SCSI_CTL_BUS_RESET, UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET))
		return 0;
	/* QEMU cannot reset a single unit. The client has to learn that, and
	 * the commands go on. */
	if (!start_many(8) || !ctl(UDI_SCSI_CTL_LUN_RESET, &st))
		return 0;
	if (st != UDI_SCSI_CTL_STAT_FAILED)
		return mk_fail("ufs control LUN_RESET: status %x", st);
	for (k = 0; k < PD_SLOTS; k++)
		if (!finish(k, &r) || r.status != UDI_OK)
			return mk_fail("ufs control LUN_RESET: command %d: status %x", k,
				       r.status);
	if (!ctl(UDI_SCSI_CTL_CLEAR_ACA, &st))
		return 0;
	if (st != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("ufs control CLEAR_ACA: status %x", st);
	return mk_pass("ufs: abort task set, target and bus reset; no unit reset in QEMU");
}

static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(hba->bdf, 4, 2);
	mk_u64 irqs, start;
	int ok;

	mk_udi_run(200);
	start = mk_ticks;
	irqs = mk_irq_count(hba->irq);
	mk_pci_write(hba->bdf, 4, 2, cmd | 0x400);
	ok = read_ok("without INTx", rd_unit, 1, 200, 9);
	irqs = mk_irq_count(hba->irq) - irqs;
	mk_pci_write(hba->bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (irqs != 0 || mk_ticks - start < 50)
		return mk_fail("ufs without INTx: %lu interrupts, %lu ms", irqs,
			       mk_ticks - start);
	mk_udi_run(200);
	start = mk_ticks;
	return read_ok("INTx again", rd_unit, 1, 200, 9) &&
	       (mk_ticks - start < 50 || mk_fail("ufs: INTx did not come back")) &&
	       mk_pass("ufs: a command finishes without its interrupt, by the timer");
}

/* What the driver itself turns away. */
static int
refusals(void)
{
	static const struct { mk_u8 op, len, dir; unsigned long size; unsigned want; } bad[] = {
		{ 0x28, 10, PD_OUT, BLOCK, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x2A, 10, PD_IN, BLOCK, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x28, 10, PD_IN | PD_OUT, BLOCK, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x28, 0, PD_IN, BLOCK, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x88, 10, PD_IN, BLOCK, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x28, 10, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x8A, 16, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x25, 10, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x28, 10, PD_IN, BLOCK - 1, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x02, 6, PD_IN, 8, UDI_STAT_NOT_SUPPORTED }
	};
	pd_result_t r = { 0 };
	mk_u8 c[16];
	unsigned k;

	for (k = 0; k <= sizeof bad / sizeof bad[0]; k++) {
		if (k < sizeof bad / sizeof bad[0]) {
			(void)rw_cdb(c, bad[k].op, 0, 1);
			if (pd_start(0, c, bad[k].len, bad[k].dir, buf, bad[k].size, MS) != 0 ||
			    !finish(0, &r) || r.status != bad[k].want)
				return mk_fail("ufs refusal %u: status %x, not %x", k, r.status,
					       bad[k].want);
		} else {
			(void)rw_cdb(c, 0x28, 0, CHUNK + 1);
			if (pd_start(0, c, 10, PD_IN, buf, SMAP_MAX_XFER + BLOCK, MS) != 0 ||
			    !finish(0, &r) || r.status != UDI_STAT_NOT_SUPPORTED)
				return mk_fail("ufs refusal of a long read: status %x",
					       r.status);
		}
	}
	return slow_ok("refusals", 16) &&
	       mk_pass("ufs: wrong directions, lengths and missing buffers are refused");
}

/* Without bus mastering the controller cannot fetch the request. In QEMU its
 * slot then stays occupied for good, even across a reset. This controller has
 * no other. */
static int
lost_controller(void)
{
	mk_u32 cmd = mk_pci_read(hba->bdf, 4, 2), sense;
	pd_result_t a = { 0 }, b = { 0 };
	unsigned st = 0;
	int ok;

	mk_pci_write(hba->bdf, 4, 2, cmd & ~4U);
	ok = start_read(0, 0, 8, 100) && start_read(1, 8, 8, 30000) && finish(0, &a) &&
	     finish(1, &b);
	mk_pci_write(hba->bdf, 4, 2, cmd);
	if (!ok || a.status != UDI_STAT_TIMEOUT || b.status != UDI_STAT_HW_PROBLEM)
		return mk_fail("ufs lost controller: status %x and %x", a.status, b.status);
	if (!tur(&a) || a.status != UDI_STAT_HW_PROBLEM ||
	    smap_read(rd_unit, 0, 0, 1, buf, &sense) != -4 ||
	    !ctl(UDI_SCSI_CTL_BUS_RESET, &st) || st != UDI_SCSI_CTL_STAT_FAILED)
		return mk_fail("ufs lost controller: later status %x, control %x", a.status, st);
	return mk_pass("ufs: a controller that keeps its only slot is taken out of service");
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned ended = 0;
	pd_result_t r;
	int k;

	/* reads, and a write that has to finish */
	for (k = 0; k < PD_SLOTS; k++)
		if (!(k == 3 ? start_write(k, 1) : start_read(k, (mk_u32)k * 8, 8, 30000)))
			return mk_fail("ufs unbind: command %d not sent", k);
	(void)mk_udi_poll();
	if (!mk_unbind("udi_ufs", 2 * MS))
		return mk_fail("ufs unbind did not finish");
	for (k = 0; k < PD_SLOTS; k++) {
		if (!pd_done(k, &r) || (r.status != UDI_OK &&
					(r.status != UDI_STAT_TERMINATED || k == 3)))
			return mk_fail("ufs unbind: command %d: status %x", k, r.status);
		ended += r.status == UDI_STAT_TERMINATED;
	}
	if (ended <= PD_SLOTS - 8 || mk_bound("udi_ufs") != 1 || mk_bound("scsimap") != 1 ||
	    pd_bound() || smap_ready(rd_unit) || mk_udi_heap_used() + BUFFERS > heap)
		return mk_fail("ufs unbind: %u terminated, %d bound, heap %lu -> %lu", ended,
			       mk_bound("udi_ufs"), heap, mk_udi_heap_used());
	return read_ok("second controller", other_unit, 6, 0, CHUNK) &&
	       mk_pass("ufs unbound with %d commands out, %u terminated", PD_SLOTS, ended);
}

/* Unbind and unload the driver, then load it and offer it the controllers. */
static unsigned
reload(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	_udi_MA_destroy_driver_by_name("udi_ufs");
	while (udi_strcmp(m->name, "udi_ufs") != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

/* A bind and its unbind free all they took. */
static int
rebind(void)
{
	unsigned long heap[2];
	unsigned st;
	int k;

	for (k = 0; k < 2; k++) {
		st = reload();
		if (st != UDI_OK || mk_bound("udi_ufs") != 2)
			return mk_fail("ufs bound again: status %x, %d controllers", st,
				       mk_bound("udi_ufs"));
		/* scsimap gives its units new numbers */
		if (!units(0) || !read_ok("bound again", wr_unit, 2, 0, W_FIRST) ||
		    !read_ok("bound again", other_unit, 6, 0, CHUNK))
			return 0;
		mk_udi_run(200);
		heap[k] = mk_udi_heap_used();
	}
	if (heap[1] > heap[0] + ROUNDING)
		return mk_fail("ufs bound again: heap %lu -> %lu", heap[0], heap[1]);
	return mk_pass("ufs bound again, twice, without a leak");
}

/* The controller still keeps its only slot. The unbind waits 10 s for it, and
 * then the driver cannot bind again. */
static int
refused(void)
{
	unsigned long before = mk_udi_heap_used(), heap[2];
	unsigned st;
	int k;

	for (k = 0; k < 2; k++) {
		st = reload();
		if (st != UDI_STAT_CANNOT_BIND || mk_bound("udi_ufs") || mk_bound("scsimap") ||
		    pd_bound() || smap_ready(rd_unit))
			return mk_fail("ufs refusal: status %x, %d bound", st,
				       mk_bound("udi_ufs"));
		heap[k] = mk_udi_heap_used();
	}
	if (heap[1] > heap[0] + ROUNDING || heap[0] + BUFFERS > before)
		return mk_fail("ufs refusal: heap %lu -> %lu -> %lu", before, heap[0], heap[1]);
	return mk_pass("ufs: unbound without its slot, and two binds that fail free everything");
}

static void
test(void)
{
	mk_udi_report();
	hba = mk_pci_by_id(0x1b36, 0x0013, 0);
	if (!hba) {
		mk_fail("ufs: no controller");
		return;
	}
	if (!units(0x062900) ||
	    !mk_pass("ufs: five logical units, 0 to 31, blocks of %u bytes", BLOCK) ||
	    !read_all())
		return;
	if (mk_variant()[0] == 's') {
		(void)(write_disk() && parallel() && lost_controller() && refused());
		return;
	}
	(void)(shared_line() && lengths() && write_disk() && read_only() && bad_sector() && parallel() &&
	       aborts() && deadline() && controls() && no_interrupt() && refusals() &&
	       rebind() && unbind());
}

MK_GROUP = { .name = "ufs", .test = test };
