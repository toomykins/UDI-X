/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* VMware PVSCSI through udi_pvscsi. The ordinary SCSI disk mapper has four of
 * the targets. pd.c has the slow disk, for commands in parallel, aborts and
 * resets. run.sh lists the targets and the variants. */
#define UDI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_scsi.h>
#include "group.h"
#include "mk_udi.h"
#include "smap_disk.h"
#include "pd.h"

#define MS	10000UL
#define BLOCK	512U
#define CHUNK	(SMAP_MAX_XFER / BLOCK)
#define BLOCKS	4096U			/* of disks 1 and 2 */
#define SMALL	2048U			/* of the others */

/* the written part of disk 2, see run.sh */
#define W_FIRST	64U
#define W_COUNT	2560U
#define W_SEED	21

static mk_u8 buf[SMAP_MAX_XFER + BLOCK] __attribute__((aligned(16)));
static mk_u8 many[PD_SLOTS][SMAP_MAX_XFER];
static const mk_pci_dev_t *hba;
static unsigned rd_unit, wr_unit, bad_unit, cd_unit;	/* scsimap's numbers */

/* ---- expected data: disk_image.py ---------------------------------------------- */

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

/* The first bad LBA in data, or -1. */
static int
bad_block(const mk_u8 *data, unsigned tag, mk_u32 lba, unsigned count)
{
	mk_u8 want[BLOCK];
	unsigned i, k;

	for (k = 0; k < count; k++) {
		i = put(want, "MK-UDI-DISK ", tag);
		i += put(want + i, " LBA ", lba + k);
		want[i++] = '\n';
		for (; i < BLOCK; i++)
			want[i] = (mk_u8)((lba + k) * 131 + i * 7 + tag * 17);
		if (memcmp(data + BLOCK * k, want, BLOCK) != 0)
			return (int)(lba + k);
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
	if (len == 10)
		c[7] = (mk_u8)(count >> 8);
	c[len == 6 ? 4 : len == 10 ? 8 : len == 12 ? 9 : 13] = (mk_u8)count;
	return len;
}

/* ---- through scsimap ------------------------------------------------------------- */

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
		return mk_fail("pvscsi CDB %02x: rc %d, %u bytes, sense %06x; expected "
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
		return mk_fail("pvscsi %s: LBA %u+%u: rc %d, sense %06x", what, lba, count,
			       r, sense);
	bad = bad_block(buf, tag, lba, count);
	return bad < 0 || mk_fail("pvscsi %s: LBA %d has wrong data", what, bad);
}

/* After a reset a target reports it once. */
static int
attention(unsigned unit)
{
	mk_u32 sense = 0;
	int r = smap_read(unit, 0, 0, 1, buf, &sense);

	return r == -4 && sense >> 8 == 0x0629;
}

/* ---- through pd.c ------------------------------------------------------------------ */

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
			return mk_fail("pvscsi: command %d has no answer", slot);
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

/* A read that has to be right, after an accident. */
static int
slow_ok(const char *what, mk_u32 lba)
{
	pd_result_t r = { 0 };

	if (!start_read(0, lba, 16, MS) || !finish(0, &r) || r.status != UDI_OK ||
	    r.actual != 16 * BLOCK || bad_block(many[0], 3, lba, 16) >= 0)
		return mk_fail("pvscsi %s: next read: status %x/%x, sense %06x", what,
			       r.status, r.scsi_status, r.sense);
	return 1;
}

/* Fill all the slots: eight commands go to the adapter, four wait. */
static int
start_many(mk_u32 lba, unsigned count)
{
	int k;

	for (k = 0; k < PD_SLOTS; k++)
		if (!start_read(k, lba + (mk_u32)k * count, count, 30000))
			return mk_fail("pvscsi: command %d not sent", k);
	(void)mk_udi_poll();
	return 1;
}

/* ---- the checks, in order ---------------------------------------------------------------- */

static int
find(const char *product, unsigned *unit)
{
	char id[40], want[40];
	unsigned n = put((mk_u8 *)want, "UDI-X ", 0) - 1;	/* drop the 0 */

	while (*product)
		want[n++] = *product++;
	memcpy(want + n, " 1.0", 5);
	for (*unit = 0; *unit < smap_units(); ++*unit)
		if (smap_ready(*unit) && smap_ident(*unit, id, sizeof id) == 0 &&
		    memcmp(id, want, n + 5) == 0)
			return 1;
	return 0;
}

static int
targets(void)
{
	mk_u32 bs = 0, n = 0, cd_bs = 0, cd_n = 0;
	pd_result_t r = { 0 };

	if (!find("PVREAD", &rd_unit) || !find("PVWRITE", &wr_unit) ||
	    !find("PVBAD", &bad_unit) || !find("PVCD", &cd_unit) || !pd_bound())
		return mk_fail("pvscsi: a target is missing");
	(void)smap_info(rd_unit, &bs, &n, 0, 0);
	(void)smap_info(cd_unit, &cd_bs, &cd_n, 0, 0);
	if (bs != BLOCK || n != BLOCKS || cd_bs != 2048 || cd_n != SMALL / 4)
		return mk_fail("pvscsi: capacities %u x %u and %u x %u", n, bs, cd_n, cd_bs);
	/* scsimap took this from the others: power on */
	if (!tur(&r) || r.sense != 0x062900 || !tur(&r) || r.status != UDI_OK)
		return mk_fail("pvscsi: slow disk: status %x/%x, sense %06x", r.status,
			       r.scsi_status, r.sense);
	return mk_pass("pvscsi: four disks and a CD at targets 0 to 63");
}

/* Every block, in transfers with and without a segment list. */
static int
read_all(void)
{
	static const mk_u8 ops[] = { 0x08, 0x28, 0xA8, 0x88 };
	mk_u64 irqs = mk_irq_count(hba->irq);
	unsigned n, k = 0;
	mk_u32 lba;
	mk_u8 c[16];

	for (lba = 0; lba < BLOCKS; lba += n, k++) {
		n = k % 3 == 0 ? CHUNK : 1 + k * 37 % CHUNK;
		if (n > BLOCKS - lba)
			n = BLOCKS - lba;
		if (!read_ok("read", rd_unit, 1, lba, n))
			return 0;
	}
	for (n = 0; n < sizeof ops; n++) {
		lba = 1000 + n;
		if (!cdb(rd_unit, c, rw_cdb(c, ops[n], lba, 9), PD_IN, 9 * BLOCK, 0,
			 9 * BLOCK, 0))
			return 0;
		if (bad_block(buf, 1, lba, 9) >= 0)
			return mk_fail("pvscsi read: opcode %02x: wrong data", ops[n]);
	}
	irqs = mk_irq_count(hba->irq) - irqs;
	if (irqs < k)
		return mk_fail("pvscsi read: %lu interrupts for %u commands", irqs, k);
	return mk_pass("pvscsi read: %u blocks in %u commands, %lu interrupts", BLOCKS, k,
		       irqs);
}

/* Short transfers and sense data. QEMU's disks fill the allocation length of
 * the CDB with zeros. The adapter says that there was less than the buffer has
 * room for, not how much: the driver finds out from the data. */
static int
lengths(void)
{
	static const mk_u8 serial[6] = { 0x12, 1, 0x80, 0, 10, 0 };
	static const mk_u8 mode6[6] = { 0x1A, 0, 0x08, 0, 192, 0 };
	static const mk_u8 mode_cut[6] = { 0x1A, 0, 0x08, 0, 14, 0 };
	static const mk_u8 mode10[10] = { 0x5A, 0, 0x08, 0, 0, 0, 0, 2, 0, 0 };
	static const mk_u8 toc[10] = { 0x43, 0, 0, 0, 0, 0, 0, 1, 0, 0 };
	static const mk_u8 cap[10] = { 0x25 };
	static const mk_u8 unknown[6] = { 0x02 };
	mk_u8 c[16];
	unsigned n;

	if (!cdb(rd_unit, serial, 6, PD_IN, 10, 0, 10, 0))
		return 0;
	if (memcmp(buf + 4, "PV0001", 6) != 0)
		return mk_fail("pvscsi: wrong serial number page");
	/* header, block descriptor and caching page */
	if (!cdb(rd_unit, mode6, 6, PD_IN, 192, 0, 192, 0) ||
	    !cdb(rd_unit, mode6, 6, PD_IN, 256, 0, 4 + 8 + 20, 0))
		return 0;
	if (buf[0] != 31 || !(buf[2] & 0x80) || buf[12] != 8)
		return mk_fail("pvscsi: wrong mode page, header %08x", be32(buf));
	if (!cdb(wr_unit, mode10, 10, PD_IN, 1024, 0, 8 + 8 + 20, 0))
		return 0;
	if (buf[1] != 34 || (buf[3] & 0x80))
		return mk_fail("pvscsi: wrong mode page, header %08x", be32(buf));
	if (!cdb(cd_unit, toc, 10, PD_IN, 512, 0, 4 + 2 * 8, 0) ||
	    !cdb(rd_unit, mode_cut, 6, PD_IN, 64, 0, 14, 0) ||
	    !cdb(rd_unit, cap, 10, PD_IN, 64, 0, 8, 0))
		return 0;
	if (be32(buf) != BLOCKS - 1 || be32(buf + 4) != BLOCK)
		return mk_fail("pvscsi: READ CAPACITY says %u", be32(buf));
	/* more data than room: an error without sense data */
	n = rw_cdb(c, 0x28, 77, 9);
	if (!cdb(rd_unit, c, n, PD_IN, 8 * BLOCK, -4, 0, 0))
		return 0;
	/* past the end, and an opcode that disks do not have */
	n = rw_cdb(c, 0x28, BLOCKS - 1, 2);
	if (!cdb(rd_unit, c, n, PD_IN, 2 * BLOCK, -4, 0, 0x052100) ||
	    !cdb(rd_unit, unknown, 6, 0, 0, -4, 0, 0x052000) ||
	    !read_ok("lengths", rd_unit, 1, 77, 9))
		return 0;
	return mk_pass("pvscsi: short transfers, an overrun and sense data");
}

static int
read_cd(void)
{
	mk_u32 lba, sense;
	unsigned n;
	int r;

	for (lba = 0; lba < SMALL / 4; lba += n) {
		n = SMALL / 4 - lba < 32 ? SMALL / 4 - lba : 32;
		r = smap_read(cd_unit, lba, 0, n, buf, &sense);
		if (r != (int)n || bad_block(buf, 5, lba * 4, n * 4) >= 0)
			return mk_fail("pvscsi CD: LBA %u: rc %d, sense %06x", lba, r, sense);
	}
	return 1;
}

static int
cd(void)
{
	return read_cd() && mk_pass("pvscsi CD: %u blocks of 2048 bytes", SMALL / 4);
}

static int
arm(unsigned unit)
{
	char id[40];

	return smap_ident(unit, id, sizeof id) == 0 &&
	       smap_arm_write(unit, BLOCKS, 0, id) == 0;
}

static int
write_disk(void)
{
	static const mk_u8 ops[] = { 0x2A, 0x8A, 0xAA, 0x2A };
	unsigned at, n, k = 0, i;
	mk_u32 sense;
	mk_u8 c[16];
	int r;

	if (!arm(wr_unit))
		return mk_fail("pvscsi write: not armed");
	for (at = 0; at < W_COUNT; at += n, k++) {
		n = k % 4 == 0 ? CHUNK : 1 + k * 29 % CHUNK;
		if (n > W_COUNT - at)
			n = W_COUNT - at;
		for (i = 0; i < n * BLOCK; i++)
			buf[i] = mk_pattern(W_SEED, at * BLOCK + i);
		if (!cdb(wr_unit, c, rw_cdb(c, ops[k % 4], W_FIRST + at, n), PD_OUT,
			 n * BLOCK, 0, n * BLOCK, 0))
			return 0;
	}
	if (smap_flush(wr_unit, &sense) != 0)
		return mk_fail("pvscsi write: flush: sense %06x", sense);
	for (at = 0; at < W_COUNT; at += n) {
		n = W_COUNT - at < CHUNK ? W_COUNT - at : CHUNK;
		r = smap_read(wr_unit, W_FIRST + at, 0, n, buf, &sense);
		for (i = 0; r == (int)n && i < n * BLOCK; i++)
			if (buf[i] != mk_pattern(W_SEED, at * BLOCK + i))
				r = -99;
		if (r != (int)n)
			return mk_fail("pvscsi write: reading back LBA %u: rc %d", W_FIRST + at, r);
	}
	if (!read_ok("write", wr_unit, 2, 0, W_FIRST) ||
	    !read_ok("write", wr_unit, 2, W_FIRST + W_COUNT, 64))
		return 0;
	return mk_pass("pvscsi write: %u blocks in %u commands", W_COUNT, k);
}

static int
read_only(void)
{
	mk_u8 c[16];

	/* The mapper lets it through. The target refuses, DATA PROTECT. */
	memset(buf, 0x55, BLOCK);
	if (!arm(rd_unit) ||
	    !cdb(rd_unit, c, rw_cdb(c, 0x2A, 5, 1), PD_OUT, BLOCK, -5, 0, 0x072700))
		return 0;
	(void)smap_disarm(rd_unit);
	return read_ok("read-only", rd_unit, 1, 5, 1) &&
	       mk_pass("pvscsi: a write to the read-only disk fails (07/27/00)");
}

static int
bad_sector(void)
{
	mk_u32 sense = 0;
	int r = smap_read(bad_unit, 96, 0, 8, buf, &sense);

	/* what QEMU makes of EIO: ABORTED COMMAND, I/O PROCESS TERMINATED */
	if (r != -4 || sense != 0x0B0006)
		return mk_fail("pvscsi bad sector: rc %d, sense %06x", r, sense);
	return read_ok("bad sector", bad_unit, 4, 92, 8) &&
	       read_ok("bad sector", bad_unit, 4, 101, 8) &&
	       mk_pass("pvscsi: a read error gives its sense data, the sectors around it work");
}

static int
parallel(void)
{
	pd_result_t r;
	int k;

	if (!start_many(0, CHUNK))
		return 0;
	/* another target is not held up */
	if (!read_ok("parallel", rd_unit, 1, 300, CHUNK))
		return 0;
	if (pd_done(PD_SLOTS - 1, &r))
		return mk_fail("pvscsi parallel: the slow disk is not slow");
	for (k = 0; k < PD_SLOTS; k++)
		if (!finish(k, &r) || r.status != UDI_OK || r.actual != SMAP_MAX_XFER ||
		    bad_block(many[k], 3, (mk_u32)k * CHUNK, CHUNK) >= 0)
			return mk_fail("pvscsi parallel: command %d: status %x, %lu bytes", k,
				       r.status, r.actual);
	return mk_pass("pvscsi: %d commands of 64 KiB at a time, next to another target",
		       PD_SLOTS);
}

/* Command 6 is with the adapter, 10 waits in the driver. */
static int
aborts(void)
{
	pd_result_t r;
	unsigned want;
	int k;

	if (!start_many(256, 8))
		return 0;
	pd_abort(6);
	pd_abort(10);
	for (k = 0; k < PD_SLOTS; k++) {
		want = k == 6 || k == 10 ? UDI_STAT_ABORTED : UDI_OK;
		if (!finish(k, &r) || r.status != want ||
		    (want == UDI_OK && bad_block(many[k], 3, 256 + (mk_u32)k * 8, 8) >= 0))
			return mk_fail("pvscsi abort: command %d: status %x, not %x", k,
				       r.status, want);
	}
	return mk_pass("pvscsi: aborted one running and one waiting command of %d", PD_SLOTS);
}

static int
deadline(void)
{
	pd_result_t r;
	int k;

	for (k = 0; k < 8; k++)
		if (!start_read(k, 512 + (mk_u32)k * 8, 8, k == 7 ? 50 : 30000))
			return mk_fail("pvscsi deadline: command %d not sent", k);
	for (k = 0; k < 8; k++)
		if (!finish(k, &r) || r.status != (k == 7 ? UDI_STAT_TIMEOUT : UDI_OK))
			return mk_fail("pvscsi deadline: command %d: status %x", k, r.status);
	return slow_ok("deadline", 700) &&
	       mk_pass("pvscsi: a command past its deadline is aborted");
}

static int
ctl(unsigned func, unsigned *status)
{
	mk_u64 end = mk_ticks + MS;

	if (pd_ctl(func) != 0)
		return mk_fail("pvscsi control %u not sent", func);
	while (!pd_ctl_done(status)) {
		if (mk_ticks > end)
			return mk_fail("pvscsi control %u: no answer", func);
		mk_udi_run(1);
	}
	return 1;
}

/* One control request with twelve commands out. They all end with `want'. Those
 * the disk was quicker with may succeed, but it has to be more than the four
 * that the adapter did not have. */
static int
control(unsigned func, unsigned want, int resets)
{
	unsigned st = 0, ended = 0;
	pd_result_t r;
	int k;

	if (!start_many(1024, 8) || !ctl(func, &st))
		return 0;
	/* the answers to the commands come first */
	for (k = 0; k < PD_SLOTS; k++) {
		if (!pd_done(k, &r) || (r.status != want && r.status != UDI_OK))
			return mk_fail("pvscsi control %u: command %d: status %x", func, k,
				       r.status);
		ended += r.status == want;
	}
	if (st != UDI_OK || ended <= PD_SLOTS - 8)
		return mk_fail("pvscsi control %u: status %x, ended %u commands", func, st,
			       ended);
	if (!resets)
		return slow_ok("control", 800);
	if (!tur(&r) || r.status != UDI_SCSI_STAT_NONZERO_STATUS_BYTE ||
	    r.scsi_status != 2 || r.sense >> 8 != 0x0629 || r.sense_len < 18)
		return mk_fail("pvscsi control %u: no unit attention: status %x/%x, sense %06x",
			       func, r.status, r.scsi_status, r.sense);
	return slow_ok("control", 800);
}

static int
controls(void)
{
	mk_u64 end;
	unsigned st = 0, old = cd_unit;

	if (!control(UDI_SCSI_CTL_ABORT_TASK_SET, UDI_STAT_ABORTED, 0) ||
	    !control(UDI_SCSI_CTL_LUN_RESET, UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET, 1) ||
	    !read_ok("target reset", rd_unit, 1, 0, 1))	/* not this one */
		return 0;
	if (!control(UDI_SCSI_CTL_BUS_RESET, UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET, 1))
		return 0;
	if (!attention(rd_unit) || !attention(wr_unit) || !attention(bad_unit) ||
	    !read_ok("bus reset", rd_unit, 1, 0, 1))
		return mk_fail("pvscsi: the bus reset did not reach the other disks");
	end = mk_ticks + MS;
	/* scsimap looks at the CD once a second. When it finds out about the
	 * reset, the CD becomes a new unit. */
	while (!find("PVCD", &cd_unit) || cd_unit == old) {
		if (mk_ticks > end)
			return mk_fail("pvscsi: the CD did not come back from the bus reset");
		mk_udi_run(1);
	}
	if (!read_cd())
		return 0;
	if (!ctl(UDI_SCSI_CTL_CLEAR_ACA, &st))
		return 0;
	if (st != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("pvscsi control CLEAR_ACA: status %x", st);
	return mk_pass("pvscsi: abort task set, target reset and bus reset, 12 commands each");
}

/* Without bus mastering the adapter cannot read the ring indices, so it does
 * not see new commands and the abort finds nothing. The driver has to reset
 * it. */
static int
lost_adapter(void)
{
	mk_u32 cmd = mk_pci_read(hba->bdf, 4, 2);
	pd_result_t a = { 0 }, b = { 0 };
	int ok;

	mk_pci_write(hba->bdf, 4, 2, cmd & ~4U);
	ok = start_read(0, 0, 8, 100) && start_read(1, 8, 8, 30000) && finish(0, &a) &&
	     finish(1, &b);
	mk_pci_write(hba->bdf, 4, 2, cmd);
	if (!ok || a.status != UDI_STAT_TIMEOUT ||
	    b.status != UDI_SCSI_STAT_ABORTED_HD_BUS_RESET)
		return mk_fail("pvscsi lost adapter: status %x and %x", a.status, b.status);
	/* the adapter's reset includes the targets */
	if (!tur(&a) || a.sense >> 8 != 0x0629 || !attention(rd_unit) ||
	    !attention(wr_unit) || !attention(bad_unit))
		return mk_fail("pvscsi lost adapter: no unit attention, status %x", a.status);
	return slow_ok("lost adapter", 0) && read_ok("lost adapter", rd_unit, 1, 0, CHUNK) &&
	       mk_pass("pvscsi: an adapter that ignores commands is reset and works again");
}

static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(hba->bdf, 4, 2);
	mk_u64 irqs, start = mk_ticks;
	int ok;

	mk_udi_run(20);
	irqs = mk_irq_count(hba->irq);
	mk_pci_write(hba->bdf, 4, 2, cmd | 0x400);
	ok = read_ok("without INTx", rd_unit, 1, 2000, 9);
	irqs = mk_irq_count(hba->irq) - irqs;
	mk_pci_write(hba->bdf, 4, 2, cmd);
	if (!ok)
		return 0;
	if (irqs != 0 || mk_ticks - start < 50)
		return mk_fail("pvscsi without INTx: %lu interrupts, %lu ms", irqs,
			       mk_ticks - start);
	start = mk_ticks;
	return read_ok("INTx again", rd_unit, 1, 2000, 9) &&
	       (mk_ticks - start < 50 || mk_fail("pvscsi: INTx did not come back")) &&
	       mk_pass("pvscsi: a command finishes without its interrupt, by the timer");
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
		{ 0x28, 6, PD_IN, BLOCK, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x88, 10, PD_IN, BLOCK, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x28, 10, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x8A, 16, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x28, 10, PD_IN, SMAP_MAX_XFER + BLOCK, UDI_STAT_NOT_SUPPORTED }
	};
	pd_result_t r = { 0 };
	mk_u8 c[16];
	unsigned k;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		(void)rw_cdb(c, bad[k].op, 0, 1);
		if (pd_start(0, c, bad[k].len, bad[k].dir, buf, bad[k].size, MS) != 0 ||
		    !finish(0, &r) || r.status != bad[k].want)
			return mk_fail("pvscsi refusal %u: status %x, not %x", k, r.status,
				       bad[k].want);
	}
	return slow_ok("refusals", 16) &&
	       mk_pass("pvscsi: wrong directions, lengths and missing buffers are refused");
}

/* drive.py adds a disk at target 9 and removes it, twice. */
static int
hot_plug(void)
{
	int k, rounds = strlen(mk_variant()) ? 1 : 2;
	unsigned long heap = 0;
	unsigned unit;
	mk_u64 end;

	for (k = 0; k < rounds; k++) {
		if (!mk_host("plug", 0, 0))
			return 0;
		if (rounds == 1) {
			mk_udi_run(200);
			if (find("PVPLUG", &unit))
				return mk_fail("pvscsi hot-plug without messages");
		} else {
			for (end = mk_ticks + MS; !find("PVPLUG", &unit); mk_udi_run(1))
				if (mk_ticks > end)
					return mk_fail("pvscsi hot-plug: the disk did not appear");
			if (!read_ok("hot-plug", unit, 6, 1000, CHUNK))
				return 0;
		}
		if (!mk_host("unplug", 0, 0))
			return 0;
		for (end = mk_ticks + MS; mk_bound("scsimap") != 3; mk_udi_run(1))
			if (mk_ticks > end)
				return mk_fail("pvscsi hot-plug: the disk did not go away");
		if (!read_ok("hot-plug", rd_unit, 1, 1000, CHUNK))
			return 0;
		mk_udi_run(20);
		if (k == 1 && mk_udi_heap_used() != heap)
			return mk_fail("pvscsi hot-plug: heap %lu -> %lu", heap,
				       mk_udi_heap_used());
		heap = mk_udi_heap_used();
	}
	return mk_pass(rounds == 1 ? "pvscsi: a plugged disk does no harm without messages" :
		       "pvscsi: a disk was plugged, read and unplugged twice");
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned ended = 0;
	pd_result_t r;
	int k;

	if (!start_many(1200, 8))
		return 0;
	if (!mk_unbind("udi_pvscsi", MS))
		return mk_fail("pvscsi unbind did not finish");
	for (k = 0; k < PD_SLOTS; k++) {
		if (!pd_done(k, &r) || (r.status != UDI_STAT_TERMINATED && r.status != UDI_OK))
			return mk_fail("pvscsi unbind: command %d: status %x", k, r.status);
		ended += r.status == UDI_STAT_TERMINATED;
	}
	/* eight buffers of 64 KiB and five pages */
	if (ended <= PD_SLOTS - 8 || mk_bound("udi_pvscsi") || mk_bound("scsimap") || pd_bound() ||
	    smap_ready(rd_unit) || mk_udi_heap_used() + (8 * 16 + 5) * MK_PAGE > heap)
		return mk_fail("pvscsi unbind: %u terminated, %d bound, heap %lu -> %lu",
			       ended, mk_bound("udi_pvscsi"), heap, mk_udi_heap_used());
	return mk_pass("pvscsi unbound with %d commands out, %u terminated", PD_SLOTS, ended);
}

/* ---- the variant "shared": two adapters on one interrupt line ----------------------------- */

/* The slow disk has three commands with the first adapter while the second one
 * reads. Neither may take the other's interrupts. */
static int
shared_line(const mk_pci_dev_t *other, unsigned unit)
{
	pd_result_t r;
	mk_u32 lba;
	mk_u64 irqs;
	int k;

	if (!other || other->irq != hba->irq)
		return mk_fail("pvscsi shared: the adapters do not share a line");
	for (k = 0; k < 3; k++)
		if (!start_read(k, (mk_u32)k * 8, 8, 30000))
			return mk_fail("pvscsi shared: command %d not sent", k);
	irqs = mk_irq_count(hba->irq);
	for (lba = 0; lba < SMALL; lba += CHUNK)
		if (!read_ok("shared", unit, 6, lba, CHUNK))
			return 0;
	irqs = mk_irq_count(hba->irq) - irqs;
	for (k = 0; k < 3; k++)
		if (!finish(k, &r) || r.status != UDI_OK ||
		    bad_block(many[k], 3, (mk_u32)k * 8, 8) >= 0)
			return mk_fail("pvscsi shared: command %d: status %x", k, r.status);
	if (irqs < SMALL / CHUNK)
		return mk_fail("pvscsi shared: %lu interrupts for %u commands", irqs,
			       SMALL / CHUNK);
	return mk_pass("pvscsi: two adapters work on interrupt line %u", hba->irq);
}

/* drive.py pulls the slow disk out while it has twelve commands. */
static int
removal(void)
{
	mk_u64 end = mk_ticks + MS;
	unsigned ended = 0;
	pd_result_t r;
	int k;

	if (!start_many(1200, 8) || !mk_host("pull", 0, 0))
		return 0;
	while (mk_bound("pvscsi_pd")) {
		if (mk_ticks > end)
			return mk_fail("pvscsi removal: the client is still bound");
		mk_udi_run(1);
	}
	for (k = 0; k < PD_SLOTS; k++) {
		if (!pd_done(k, &r) ||
		    (r.status != UDI_SCSI_STAT_NOT_PRESENT && r.status != UDI_OK))
			return mk_fail("pvscsi removal: command %d: status %x", k, r.status);
		ended += r.status == UDI_SCSI_STAT_NOT_PRESENT;
	}
	if (ended <= PD_SLOTS - 8)
		return mk_fail("pvscsi removal: only %u commands ended by it", ended);
	return read_ok("removal", rd_unit, 1, 0, CHUNK) &&
	       mk_pass("pvscsi: a disk with %d commands was removed", PD_SLOTS);
}

/* Unbind one adapter: the other goes on with the line. Then that one too. */
static int
unbind_both(unsigned unit)
{
	unsigned left;
	mk_u64 irqs;

	if (!mk_unbind("udi_pvscsi", MS) || mk_bound("udi_pvscsi") != 1 ||
	    smap_ready(rd_unit) == smap_ready(unit))
		return mk_fail("pvscsi shared: unbinding one adapter");
	left = smap_ready(unit);
	irqs = mk_irq_count(hba->irq);
	if (!read_ok("one left", left ? unit : rd_unit, left ? 6 : 1, 0, CHUNK))
		return 0;
	if (mk_irq_count(hba->irq) == irqs)
		return mk_fail("pvscsi shared: no interrupt for the adapter that is left");
	if (!mk_unbind("udi_pvscsi", MS) || mk_bound("udi_pvscsi") || mk_bound("scsimap") ||
	    smap_ready(rd_unit) || smap_ready(unit))
		return mk_fail("pvscsi shared: unbinding the other adapter");
	return mk_pass("pvscsi: unbound one adapter, used the other, unbound that");
}

static void
shared(void)
{
	unsigned unit;

	if (!targets())
		return;
	if (!find("PVOTHER", &unit)) {
		mk_fail("pvscsi shared: no disk at the second adapter");
		return;
	}
	(void)(shared_line(mk_pci_by_id(0x15ad, 0x07c0, 1), unit) && removal() &&
	       unbind_both(unit));
}

static void
test(void)
{
	mk_udi_report();
	hba = mk_pci_by_id(0x15ad, 0x07c0, 0);
	if (!hba) {
		mk_fail("pvscsi: no adapter");
		return;
	}
	if (udi_strcmp(mk_variant(), "shared") == 0) {
		shared();
		return;
	}
	(void)(targets() && read_all() && lengths() && cd() && write_disk() &&
	       read_only() && bad_sector() && parallel() && aborts() && deadline() &&
	       controls() && lost_adapter() && no_interrupt() && refusals() &&
	       hot_plug() && unbind());
}

/* udi_ata would only find the PC's own empty CD drive. */
MK_GROUP = { .name = "pvscsi", .test = test, .use = "scsimap_cd" };
