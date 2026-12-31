/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's nvdimm through udi_nvdimm. run.sh has the devices. drive.py compares
 * the files behind them with what the guest should have written. */
#define UDI_X_BLK_VERSION 0x091
#include <udi_env.h>
#include <udi_x_blk.h>
#include "group.h"
#include "mk_udi.h"
#include "firmware.h"
#include "pmblk.h"
#include "tests.h"

#define MS		10000UL
#define BLOCK		512U
#define RW_SIZE		(2UL << 20)
#define RO_SIZE		((1UL << 20) - (128UL << 10))	/* without its labels */
#define MOST		128U		/* blocks per request, as the driver says */

static mk_u8 want[RW_SIZE], in[RW_SIZE], out[MOST * BLOCK + 1];
static int rw = -1, ro = -1;		/* the units, by serial number */

static int
is(const char *name)
{
	return strlen(name) == strlen(mk_variant()) &&
	       memcmp(name, mk_variant(), strlen(name)) == 0;
}

static void
setup(void)
{
	publish_nvdimms();
	if (is("bad-table"))
		nfit[40 + 33] ^= 0x10;		/* the range is elsewhere */
	if (is("unusable")) {
		/* A sound table. The state of the module says that nothing is at the
		 * address. On a platform bus the driver also knows the addresses of
		 * its register sets, so there the range has moved. */
#ifdef MK_VIRT
		nfit[40 + 33] ^= 0x10;
		nfit[9] = (mk_u8)(nfit[9] + (nfit[40 + 33] & 0x10 ? -0x10 : 0x10));
#else
		nfit[40 + 56 + 44] |= 0x40;
		nfit[9] = (mk_u8)(nfit[9] - 0x40);
#endif
	}
}

static void
fill(mk_u8 *p, mk_u32 seed, unsigned long len)
{
	unsigned long i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, (mk_u32)i);
}

/* One request. The driver's status, or ~0 without an answer. */
static unsigned
request(int unit, const struct pm_request *r, unsigned *blocks)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	if (pm_start(unit, 0, r) != 0)
		return ~0U;
	while (!pm_done(unit, 0, &st, blocks)) {
		if (mk_ticks > end)
			return ~0U;
		mk_udi_run(1);
	}
	return st;
}

/* ---- the checks ------------------------------------------------------------------- */

static int
disks(void)
{
	static const char serial[2][21] = {
		"NVDIMM 8086-00123456", "NVDIMM 8086-00123457"
	};
	int i, n = 0;

	for (i = 0; i < PM_UNITS; i++) {
		if (!pm[i].bound)
			continue;
		n++;
		if (memcmp(pm[i].ident, serial[0], 21) == 0)
			rw = i;
		if (memcmp(pm[i].ident, serial[1], 21) == 0)
			ro = i;
		mk_printf("disk %d: \"%s\", %u blocks of %u, flags %x, %u at once\n", i,
			  pm[i].ident, pm[i].blocks, pm[i].block_size, pm[i].flags,
			  pm[i].max_req);
	}
	if (n != nvdimms || rw < 0 || pm[rw].blocks != RW_SIZE / BLOCK ||
	    pm[rw].block_size != BLOCK || pm[rw].flags != UDI_X_BLK_F_FUA ||
	    pm[rw].max_transfer != MOST || pm[rw].max_req > PM_SLOTS)
		return mk_fail("nvdimm: %d disks, or the first is wrong", n);
	if (n == 2 && (ro < 0 || pm[ro].blocks != RO_SIZE / BLOCK ||
		       pm[ro].flags != (UDI_X_BLK_F_FUA | UDI_X_BLK_F_READ_ONLY)))
		return mk_fail("nvdimm: the unarmed disk is wrong");
	return mk_pass("nvdimm: %d disk(s) with the right size and state", n);
}

/* Read a whole disk and compare it. */
static int
same(int unit, const char *what)
{
	struct pm_request r = { .op = UDI_X_BLK_OP_READ };
	unsigned long size = (unsigned long)pm[unit].blocks * BLOCK, i;
	unsigned st, done;

	memset(in, 0xEE, size);
	for (r.lba = 0; r.lba < pm[unit].blocks; r.lba += r.count) {
		r.count = pm[unit].blocks - r.lba < MOST ? pm[unit].blocks - r.lba : MOST;
		r.buf = in + (unsigned long)r.lba * BLOCK;
		st = request(unit, &r, &done);
		if (st != UDI_OK || done != r.count)
			return mk_fail("nvdimm %s: READ %u+%u: status %x", what, r.lba,
				       r.count, st);
	}
	for (i = 0; i < size; i++)
		if (in[i] != want[i])
			return mk_fail("nvdimm %s: byte %lu is %02x, not %02x", what, i,
				       in[i], want[i]);
	return 1;
}

static int
contents(void)
{
	if (ro >= 0) {
		fill(want, 2, RO_SIZE);
		if (!same(ro, "contents"))
			return 0;
		mk_pass("nvdimm: READ of all of the unarmed module");
	}
	fill(want, 1, RW_SIZE);
	return same(rw, "contents") && mk_pass("nvdimm: READ of all of the first module");
}

static int
writes(void)
{
	static const struct { unsigned lba, count, flags; } w[] = {	/* see drive.py */
		{ 0, 1, 0 }, { 1, 2, UDI_X_BLK_IO_FUA }, { 7, 5, 0 }, { 100, MOST, 0 },
		{ 1021, 7, 0 }, { 2048, MOST - 1, UDI_X_BLK_IO_FUA },
		{ RW_SIZE / BLOCK - 1, 1, 0 }
	};
	struct pm_request r = { .op = UDI_X_BLK_OP_WRITE, .buf = out };
	struct pm_request flush = { .op = UDI_X_BLK_OP_FLUSH };
	unsigned k, st, done;

	for (k = 0; k < sizeof w / sizeof w[0]; k++) {
		r.lba = w[k].lba;
		r.count = w[k].count;
		r.flags = w[k].flags;
		r.len = (unsigned long)r.count * BLOCK;
		r.media_gen = k & 1 ? pm[rw].media_gen : 0;
		fill(out, 10 + k, r.len);
		memcpy(want + (unsigned long)r.lba * BLOCK, out, r.len);
		st = request(rw, &r, &done);
		if (st != UDI_OK || done != r.count)
			return mk_fail("nvdimm WRITE %u: status %x, %u blocks", k, st, done);
	}
	st = request(rw, &flush, &done);
	if (st != UDI_OK)
		return mk_fail("nvdimm FLUSH: status %x", st);
	return mk_host("written", 0, 0) && same(rw, "after WRITE") &&
	       mk_pass("nvdimm: %u WRITEs and a FLUSH, read back", k);
}

static int
refusals(void)
{
	enum { R = UDI_X_BLK_OP_READ, W = UDI_X_BLK_OP_WRITE };
	static const struct { struct pm_request r; int to_ro; unsigned status; } bad[] = {
		{ { R, 0, RW_SIZE / BLOCK, 0, 1, 0, in, 0 }, 0, UDI_X_BLK_STAT_RANGE },
		{ { W, 0, RW_SIZE / BLOCK - 1, 0, 2, 0, out, 1024 }, 0, UDI_X_BLK_STAT_RANGE },
		{ { W, 0, 0xFFFFFFFF, 0, 2, 0, out, 1024 }, 0, UDI_X_BLK_STAT_RANGE },
		{ { W, 0, 0, 1, 1, 0, out, 512 }, 0, UDI_X_BLK_STAT_RANGE },
		/* 512 times this is 0 in 32 bits */
		{ { W, 0, 1U << 23, 0, 1, 0, out, 512 }, 0, UDI_X_BLK_STAT_RANGE },
		{ { R, 0, 0, 0, 0, 0, in, 0 }, 0, UDI_X_BLK_STAT_RANGE },
		{ { R, 0, 0, 0, MOST + 1, 0, in, 0 }, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ { W, 0, 0, 0, 2, 0, out, 1023 }, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ { W, 0, 0, 0, 1, 0, out, 1024 }, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ { W, 0, 0, 0, 1, 0, out, 0 }, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ { W, 0x80, 0, 0, 1, 0, out, 512 }, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ { R, UDI_X_BLK_IO_FUA, 0, 0, 1, 0, in, 0 }, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ { UDI_X_BLK_OP_FLUSH, 0, 0, 0, 1, 0, 0, 0 }, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ { UDI_X_BLK_OP_DISCARD, 0, 0, 0, 1, 0, 0, 0 }, 0, UDI_STAT_NOT_SUPPORTED },
		{ { UDI_X_BLK_OP_WRITE_ZEROES, 0, 0, 0, 1, 0, 0, 0 }, 0, UDI_STAT_NOT_SUPPORTED },
		{ { 77, 0, 0, 0, 1, 0, 0, 0 }, 0, UDI_STAT_NOT_SUPPORTED },
		{ { W, 0, 0, 0, 1, 99, out, 512 }, 0, UDI_X_BLK_STAT_MEDIA_CHANGED },
		{ { W, 0, 0, 0, 1, 0, out, 512 }, 1, UDI_X_BLK_STAT_READ_ONLY },
		{ { W, 0, RO_SIZE / BLOCK, 0, 1, 0, out, 512 }, 1, UDI_X_BLK_STAT_RANGE },
		{ { UDI_X_BLK_OP_FLUSH, 0, 0, 0, 0, 0, 0, 0 }, 1, UDI_OK }
	};
	unsigned k, n = 0, st, done;

	fill(out, 99, sizeof out);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		if (bad[k].to_ro && ro < 0)
			continue;
		st = request(bad[k].to_ro ? ro : rw, &bad[k].r, &done);
		if (st != bad[k].status || done != 0)
			return mk_fail("nvdimm refusal %u: status %x, not %x", k, st,
				       bad[k].status);
		n++;
	}
	if (!same(rw, "refusals"))
		return 0;
	if (ro >= 0) {
		fill(want, 2, RO_SIZE);
		if (!same(ro, "refusals"))
			return 0;
	}
	return mk_pass("nvdimm: the right answers to %u odd requests, nothing changed", n);
}

/* More requests than the driver takes. Those beyond max_req may be refused. */
static int
queue(void)
{
	static mk_u8 r[PM_SLOTS][16 * BLOCK];
	struct pm_request q = { .op = UDI_X_BLK_OP_READ, .count = 16 };
	mk_u64 end = mk_ticks + MS;
	unsigned st, done, ok = 0, busy = 0, i;
	int k;

	fill(want, 1, RW_SIZE);
	for (k = 0; k < PM_SLOTS; k++) {
		q.lba = 1200 + 16 * (unsigned)k;	/* not written before */
		q.buf = r[k];
		if (pm_start(rw, k, &q) != 0)
			return mk_fail("nvdimm queue: request %d not sent", k);
	}
	for (k = 0; k < PM_SLOTS; k++) {
		while (!pm_done(rw, k, &st, &done)) {
			if (mk_ticks > end)
				return mk_fail("nvdimm queue: no answer to request %d", k);
			mk_udi_run(1);
		}
		i = (1200 + 16 * (unsigned)k) * BLOCK;
		if (st == UDI_STAT_BUSY)
			busy++;
		else if (st == UDI_OK && memcmp(r[k], want + i, sizeof r[k]) == 0)
			ok++;
		else
			return mk_fail("nvdimm queue: request %d: status %x", k, st);
	}
	mk_printf("nvdimm queue: %u done, %u refused\n", ok, busy);
	if (ok < pm[rw].max_req)
		return mk_fail("nvdimm queue: only %u requests done", ok);
	return mk_pass("nvdimm: %d READs sent at once", PM_SLOTS);
}

/* Unbind with five writes sent, the last three just before. The file must have
 * those that were reported done and no others. */
static int
unbind(void)
{
	static mk_u8 data[PM_UNITS][MOST * BLOCK];
	struct pm_request w = { .op = UDI_X_BLK_OP_WRITE, .count = MOST, .len = sizeof data[0] };
	unsigned long heap = mk_udi_heap_used();
	unsigned st, done, mask = 0;
	char text[] = "unbound 00";
	int k;

	for (k = 0; k < PM_UNITS; k++) {
		fill(data[k], 30 + (unsigned)k, sizeof data[k]);
		w.lba = 2500 + MOST * (unsigned)k;
		w.buf = data[k];
		if (pm_start(rw, k, &w) != 0)
			return mk_fail("nvdimm unbind: request %d not sent", k);
		if (k == 1)
			mk_udi_run(20);
	}
	if (!mk_unbind("nvdimm", MS))
		return mk_fail("nvdimm unbind did not finish");
	for (k = 0; k < PM_UNITS; k++) {
		if (!pm_done(rw, k, &st, &done))
			return mk_fail("nvdimm unbind: no answer to request %d", k);
		if (st != UDI_OK && (st != UDI_STAT_TERMINATED || done != 0))
			return mk_fail("nvdimm unbind: request %d: status %x", k, st);
		mask |= (unsigned)(st == UDI_OK) << k;
	}
	if (mk_bound("nvdimm") || mk_bound("pmblk") || mk_udi_heap_used() >= heap)
		return mk_fail("nvdimm unbind: %d and %d bound, heap %lu -> %lu",
			       mk_bound("nvdimm"), mk_bound("pmblk"), heap,
			       mk_udi_heap_used());
	text[8] = (char)('0' + mask / 10);
	text[9] = (char)('0' + mask % 10);
	return mk_host(text, 0, 0) &&
	       mk_pass("nvdimm: unbind answers %d WRITEs truthfully", PM_UNITS);
}

static void
test(void)
{
	mk_udi_report();
	if (is("bad-table") || is("unusable")) {
		if (mk_bound("nvdimm") || mk_bound("pmblk"))
			mk_fail("nvdimm: bound in spite of the table");
		else
			mk_pass("nvdimm: does not bind");
		return;
	}
	(void)(tables_test() && disks() && contents() && writes() && refusals() &&
	       queue() && unbind());
}

#ifndef MK_VIRT
/* The register sets are added by publish_nvdimms(). */
static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = NVDIMM_ACPI_ID },
	{ 0 }
};
#endif

MK_GROUP = {
	.name = "nvdimm", .test = test, .setup = setup,
	.skip = "blkpart",		/* it also wants every disk */
#ifdef MK_VIRT
	.compatible = "ACPI0012"
#else
	.isa = isa
#endif
};
