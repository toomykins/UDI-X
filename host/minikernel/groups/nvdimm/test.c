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
#include "slow.h"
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
	slow_ms = is("deferred");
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

/* Find the disks. */
static int
found(void)
{
	static const char serial[2][21] = {
		"NVDIMM 8086-00123456", "NVDIMM 8086-00123457"
	};
	int i, n = 0;

	rw = ro = -1;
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
	return 1;
}

static int
disks(void)
{
	return found() && mk_pass("nvdimm: %d disk(s) with the right size and state", nvdimms);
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

/* More requests than the driver takes. It may refuse those beyond max_req, and if
 * the first one lasts longer than it takes to send them all, it has to. */
static int
queue(void)
{
	static mk_u8 r[PM_SLOTS][16 * BLOCK];
	struct pm_request q = { .op = UDI_X_BLK_OP_READ, .count = 16 };
	mk_u64 end = mk_ticks + MS;
	unsigned st, done, ok = 0, busy = 0, i;
	unsigned ms = slow_ms;
	int k;

	fill(want, 1, RW_SIZE);
	if (ms != 0)
		slow_ms = 200;
	for (k = 0; k < PM_SLOTS; k++) {
		q.lba = 1200 + 16 * (unsigned)k;	/* not written before */
		q.buf = r[k];
		if (pm_start(rw, k, &q) != 0)
			return mk_fail("nvdimm queue: request %d not sent", k);
	}
	mk_udi_run(20);
	slow_ms = ms;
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
	if (ms != 0 && ok != pm[rw].max_req)
		return mk_fail("nvdimm queue: more requests than max_req at once");
	return mk_pass("nvdimm: %d READs sent at once", PM_SLOTS);
}

/* PIO that fails, as for memory with an error. drive.py knows what the two
 * writes leave behind. */
static int
faults(void)
{
	static const struct { unsigned op, lba, nth, done; const char *what; } f[] = {
		{ UDI_X_BLK_OP_READ, 1200, 3, 8, "third chunk of a READ" },
		{ UDI_X_BLK_OP_WRITE, 3200, 3, 0, "third chunk of a WRITE" },
		{ UDI_X_BLK_OP_WRITE, 3400, 33, 0, "sync after a WRITE" },
		{ UDI_X_BLK_OP_FLUSH, 0, 1, 0, "FLUSH" }
	};
	struct pm_request r = { .count = MOST };
	struct pm_request again = { .op = UDI_X_BLK_OP_READ, .count = 1, .buf = in };
	unsigned k, st, done;

	for (k = 0; k < sizeof f / sizeof f[0]; k++) {
		r.op = f[k].op;
		r.lba = f[k].lba;
		r.buf = r.op == UDI_X_BLK_OP_READ ? in : out;
		r.len = r.op == UDI_X_BLK_OP_READ ? 0 : MOST * BLOCK;
		if (r.op == UDI_X_BLK_OP_FLUSH)
			r.count = r.len = 0;
		fill(out, 40 + k, MOST * BLOCK);
		slow_fault = f[k].nth;
		st = request(rw, &r, &done);
		if (st != UDI_X_BLK_STAT_MEDIUM || done != f[k].done || slow_fault != 0)
			return mk_fail("nvdimm fault in the %s: status %x, %u blocks", f[k].what,
				       st, done);
		if (request(rw, &again, &done) != UDI_OK)
			return mk_fail("nvdimm fault in the %s: the disk is dead", f[k].what);
	}
	return mk_pass("nvdimm: PIO errors in %u requests are reported", k);
}

/* Unload and load the driver. The disk is back, and the heap does not grow. */
static int
reload(void)
{
	struct pm_request r = { .op = UDI_X_BLK_OP_READ, .count = 1, .buf = in };
	unsigned long heap = 0;
	unsigned st, done;
	int k;

	fill(want, 10, BLOCK);			/* the first of the WRITEs */
	for (k = 0; k < 4; k++) {
		_udi_MA_destroy_driver_by_name("nvdimm");
		mk_udi_run(20);
		if (mk_bound("nvdimm") || mk_bound("pmblk"))
			return mk_fail("nvdimm reload: not unloaded");
		if (k == 1)
			heap = mk_udi_heap_used();
		else if (k > 1 && mk_udi_heap_used() != heap)
			return mk_fail("nvdimm reload: heap %lu -> %lu", heap, mk_udi_heap_used());
		if ((st = mk_load("nvdimm")) != UDI_OK)
			return mk_fail("nvdimm reload: status %x", st);
		mk_udi_run(20);
		if (!found())
			return 0;
		memset(in, 0xEE, BLOCK);
		if (request(rw, &r, &done) != UDI_OK || memcmp(in, want, BLOCK) != 0)
			return mk_fail("nvdimm reload: wrong data");
	}
	return mk_pass("nvdimm: unloaded and loaded %d times, nothing leaked", k);
}

static unsigned slow_base;
static int third_chunk(void) { return slow_count - slow_base >= 3; }

/* Unbind with five writes sent. The file must have those that were reported done
 * and no others. PIO at once: the first two are done before, and the client
 * sends the others late, when the driver has already stopped. Deferred PIO: the
 * unbind comes in the middle of the first one, and the others wait. */
static int
unbind(void)
{
	static mk_u8 data[PM_UNITS][MOST * BLOCK];
	struct pm_request w = { .op = UDI_X_BLK_OP_WRITE, .count = MOST, .len = sizeof data[0] };
	unsigned long heap = mk_udi_heap_used();
	unsigned st, done, mask = 0, expected = slow_ms ? 1 : 3;
	char text[] = "unbound 00";
	int k;

	slow_base = slow_count;
	if (slow_ms != 0)
		slow_ms = 10;

	for (k = 0; k < PM_UNITS; k++) {
		fill(data[k], 30 + (unsigned)k, sizeof data[k]);
		w.lba = 2500 + MOST * (unsigned)k;
		w.buf = data[k];
		if (pm_start(rw, k, &w) != 0)
			return mk_fail("nvdimm unbind: request %d not sent", k);
		if (k == 1 && slow_ms == 0)
			mk_udi_run(20);
	}
	if (slow_ms != 0 && !mk_wait(third_chunk, MS))
		return mk_fail("nvdimm unbind: the first WRITE does not go on");
	if (!mk_unbind("nvdimm", MS))
		return mk_fail("nvdimm unbind did not finish");
	for (k = 0; k < PM_UNITS; k++) {
		if (!pm_done(rw, k, &st, &done))
			return mk_fail("nvdimm unbind: no answer to request %d", k);
		if (st != UDI_OK && (st != UDI_STAT_TERMINATED || done != 0))
			return mk_fail("nvdimm unbind: request %d: status %x", k, st);
		mask |= (unsigned)(st == UDI_OK) << k;
	}
	if (mask != expected)
		return mk_fail("nvdimm unbind: WRITEs %x are done, not %x", mask, expected);
	if (mk_bound("nvdimm") || mk_bound("pmblk") || mk_udi_heap_used() >= heap)
		return mk_fail("nvdimm unbind: %d and %d bound, heap %lu -> %lu",
			       mk_bound("nvdimm"), mk_bound("pmblk"), heap,
			       mk_udi_heap_used());
	text[8] = (char)('0' + mask / 10);
	text[9] = (char)('0' + mask % 10);
	return mk_host(text, 0, 0) &&
	       mk_pass("nvdimm: unbind answers %d WRITEs truthfully", PM_UNITS);
}

/* Offer a device that is refused four times more. That must not leak either. */
static int
refuse_again(void)
{
	unsigned long heap = 0;
	int k;

	if (mk_bound("nvdimm") || mk_bound("pmblk"))
		return mk_fail("nvdimm: bound in spite of the table");
	mk_pass("nvdimm: does not bind");
	for (k = 0; k < 4; k++) {
		_udi_MA_destroy_driver_by_name("nvdimm");
		mk_udi_run(20);
		if (k == 1)
			heap = mk_udi_heap_used();
		else if (k > 1 && mk_udi_heap_used() != heap)
			return mk_fail("nvdimm refusal: heap %lu -> %lu", heap, mk_udi_heap_used());
		(void)mk_load("nvdimm");
		mk_udi_run(20);
		if (mk_bound("nvdimm") || mk_bound("pmblk"))
			return mk_fail("nvdimm: bound after it was loaded again");
	}
	return mk_pass("nvdimm: refused %d times more, nothing leaked", k);
}

static void
test(void)
{
	mk_udi_report();
	if (is("bad-table") || is("unusable")) {
		(void)refuse_again();
		return;
	}
	(void)(tables_test() && disks() && contents() && writes() && refusals() &&
	       queue() && (!slow_ms || faults()) && reload() && unbind());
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
