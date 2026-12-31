/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's usb-uas through udi_uas. The ordinary SCSI disk mapper has four of the
 * logical units. pd.c has the slow disk, for commands in parallel, aborts and
 * resets. run.sh lists the units. */
#define NAME	"uas"
#define PRODUCT	"UAS"
/* what QEMU makes of EIO: ABORTED COMMAND, I/O PROCESS TERMINATED */
#define BAD_SENSE	0x0B0006
#include "disks.h"

#define ACTIVE	12			/* the driver's limit for a unit */

/* the variants are "ehci" and "corrupt" */
static int on_ehci(void) { return mk_variant()[0] == 'e'; }

/* After a reset a unit reports it once. */
static int
attention(unsigned unit)
{
	mk_u32 sense = 0;
	int r = smap_read(unit, 0, 0, 1, buf, &sense);

	return r == -4 && sense >> 8 == 0x0629;
}

/* ---- the checks, in order ---------------------------------------------------------------- */

static int
back(void)
{
	return mk_bound("scsimap") == 3 && pd_bound() && find("UASREAD", &rd_unit) &&
	       find("UASWRITE", &wr_unit);
}

static int
ready(void)
{
	return back() && find("UASCD", &cd_unit);
}

static int
parallel(void)
{
	pd_result_t r;
	int k;

	if (!start_many(0, CHUNK))
		return 0;
	/* another unit is not held up */
	if (!read_ok("parallel", rd_unit, 1, 300, CHUNK))
		return 0;
	if (pd_done(PD_SLOTS - 1, &r))
		return mk_fail("uas parallel: the slow disk is not slow");
	for (k = 0; k < PD_SLOTS; k++)
		if (!finish(k, &r) || r.status != UDI_OK || r.actual != SMAP_MAX_XFER ||
		    bad_block(many[k], 3, (mk_u32)k * CHUNK, CHUNK) >= 0)
			return mk_fail("uas parallel: command %d: status %x, %lu bytes", k,
				       r.status, r.actual);
	return mk_pass("uas: %d commands of 64 KiB at a time, next to another unit",
		       PD_SLOTS);
}

/* Command 6 is with the device, 20 waits in the driver. */
static int
aborts(void)
{
	pd_result_t r;
	unsigned want;
	int k;

	if (!start_many(256, 8))
		return 0;
	pd_abort(6);
	pd_abort(20);
	for (k = 0; k < PD_SLOTS; k++) {
		want = k == 6 || k == 20 ? UDI_STAT_ABORTED : UDI_OK;
		if (!finish(k, &r) || r.status != want ||
		    (want == UDI_OK && bad_block(many[k], 3, 256 + (mk_u32)k * 8, 8) >= 0))
			return mk_fail("uas abort: command %d: status %x, not %x", k,
				       r.status, want);
	}
	return mk_pass("uas: aborted one running and one waiting command of %d", PD_SLOTS);
}

static int
deadline(void)
{
	pd_result_t r;
	int k;

	for (k = 0; k < 8; k++)
		if (!start_read(k, 512 + (mk_u32)k * 8, 8, k == 7 ? 50 : 30000))
			return mk_fail("uas deadline: command %d not sent", k);
	for (k = 0; k < 8; k++)
		if (!finish(k, &r) || r.status != (k == 7 ? UDI_STAT_TIMEOUT : UDI_OK))
			return mk_fail("uas deadline: command %d: status %x", k, r.status);
	return slow_ok("deadline", 700) &&
	       mk_pass("uas: a command past its deadline is aborted");
}

static int
ctl(unsigned func, unsigned *status)
{
	mk_u64 end = mk_ticks + MS;

	if (pd_ctl(func) != 0)
		return mk_fail("uas control %u not sent", func);
	while (!pd_ctl_done(status)) {
		if (mk_ticks > end)
			return mk_fail("uas control %u: no answer", func);
		mk_udi_run(1);
	}
	return 1;
}

/* One control request with all slots in use. The commands end with `want'. Those
 * the disk was quicker with may succeed, but it has to be more than the 12
 * that the device did not have. */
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
			return mk_fail("uas control %u: command %d: status %x", func, k,
				       r.status);
		ended += r.status == want;
	}
	if (st != UDI_OK || ended <= PD_SLOTS - ACTIVE)
		return mk_fail("uas control %u: status %x, ended %u commands", func, st,
			       ended);
	if (!resets)
		return slow_ok("control", 800);
	if (!tur(&r) || r.status != UDI_SCSI_STAT_NONZERO_STATUS_BYTE ||
	    r.scsi_status != 2 || r.sense >> 8 != 0x0629 || r.sense_len < 18)
		return mk_fail("uas control %u: no unit attention: status %x/%x, sense %06x",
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
	    !read_ok("unit reset", rd_unit, 1, 0, 1))	/* not this one */
		return 0;
	if (!control(UDI_SCSI_CTL_TGT_RESET, UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET, 1))
		return 0;
	if (!attention(rd_unit) || !attention(wr_unit) || !attention(bad_unit) ||
	    !read_ok("target reset", rd_unit, 1, 0, 1))
		return mk_fail("uas: the target reset did not reach the other disks");
	end = mk_ticks + MS;
	/* scsimap looks at the CD once a second. When it finds out about the
	 * reset, the CD becomes a new unit. */
	while (!find("UASCD", &cd_unit) || cd_unit == old) {
		if (mk_ticks > end)
			return mk_fail("uas: the CD did not come back from the reset");
		mk_udi_run(1);
	}
	if (!read_cd())
		return 0;
	if (!ctl(UDI_SCSI_CTL_CLEAR_ACA, &st))
		return 0;
	if (st != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("uas control CLEAR_ACA: status %x", st);
	return mk_pass("uas: abort task set, unit reset and target reset, %d commands each",
		       PD_SLOTS);
}

/* 1 MiB, the most that the host controller drivers take. QEMU reads 128 KiB at a
 * time from the disk, so the data-in pipe has a transfer that waits seven
 * times. Then eight times with a deadline on the way. QEMU stops with an
 * assertion if a command is aborted while the controller still has a packet of
 * its data. The guest's clock can fall behind the disk's on a busy host, so
 * some of the commands may succeed. */
static int
cut_data(void)
{
	pd_result_t a = { 0 }, b = { 0 };
	unsigned k, n, ended = 0;
	mk_u8 c[16];

	n = rw_cdb(c, 0x28, 256, 2048);
	if (pd_start(0, c, n, PD_IN, many[0], 2048 * BLOCK, 30000) != 0 || !finish(0, &a) ||
	    a.status != UDI_OK || a.actual != 2048 * BLOCK ||
	    bad_block(many[0], 3, 256, 2048) >= 0)
		return mk_fail("uas 1 MiB: status %x, %lu bytes", a.status, a.actual);
	for (k = 0; k < 8; k++) {
		if (pd_start(0, c, n, PD_IN, many[0], 2048 * BLOCK, 20 + 40 * k) != 0 ||
		    !start_read(PD_SLOTS - 1, 600, 8, 30000) || !finish(0, &a) ||
		    !finish(PD_SLOTS - 1, &b))
			return 0;
		if ((a.status != UDI_STAT_TIMEOUT && a.status != UDI_OK) ||
		    b.status != UDI_OK || bad_block(many[PD_SLOTS - 1], 3, 600, 8) >= 0)
			return mk_fail("uas cut: status %x, next command %x", a.status,
				       b.status);
		ended += a.status != UDI_OK;
	}
	if (ended < 4)
		return mk_fail("uas cut: only %u aborted", ended);
	return slow_ok("cut", 900) &&
	       mk_pass("uas: 1 MiB at once, and %u such transfers aborted half-way", ended);
}

/* Requests that do not fit the device's idea of the data phase, and those that
 * the driver turns away itself. */
static int
mismatches(void)
{
	static const struct { mk_u8 op, len, dir; unsigned long size; unsigned ms, want; } bad[] = {
		{ 0x28, 10, 0, 0, MS, UDI_STAT_DATA_OVERRUN },
		{ 0x28, 10, PD_OUT, BLOCK, MS, UDI_SCSI_STAT_DEVICE_PHASE_ERROR },
		{ 0x28, 10, PD_IN, BLOCK, 600, UDI_STAT_TIMEOUT },	/* half */
		{ 0x28, 10, PD_IN | PD_OUT, BLOCK, MS, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x28, 0, PD_IN, BLOCK, MS, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x28, 10, PD_IN, 0x100000 + BLOCK, MS, UDI_STAT_NOT_SUPPORTED }
	};
	pd_result_t r = { 0 };
	mk_u8 c[16];
	unsigned k;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		(void)rw_cdb(c, bad[k].op, 0, 2);
		if (pd_start(0, c, bad[k].len, bad[k].dir, many[0], bad[k].size,
			     bad[k].ms) != 0 ||
		    !finish(0, &r) || r.status != bad[k].want)
			return mk_fail("uas mismatch %u: status %x, not %x", k, r.status,
				       bad[k].want);
		if (!slow_ok("mismatch", 16))
			return 0;
	}
	return mk_pass("uas: wrong directions, lengths and missing buffers end in errors");
}

static int gone(void) { return mk_bound("udi_uas") == 0; }

/* drive.py pulls the device out: once when the slow disk is idle, once when it
 * has 24 commands. The second time the disk stalls first. Otherwise QEMU could
 * have announced data that it does not have yet, and it stops with an assertion
 * if the device goes away while the controller waits for that. The CD is not
 * there then either: the end of any command makes QEMU announce the next. */
static int
unplug(int busy)
{
	pd_result_t r;
	int k;

	if (busy && (!mk_host("stall", 0, 0) || !slow_ok("stall", 1000) ||
		     !start_many(1100, 8)))
		return 0;
	if (!mk_host("unplug", 0, 0))
		return 0;
	for (k = 0; busy && k < PD_SLOTS; k++)
		if (!finish(k, &r) || r.status != UDI_SCSI_STAT_NOT_PRESENT)
			return mk_fail("uas unplug: command %d: status %x", k, r.status);
	if (!mk_wait(gone, MS) || mk_bound("scsimap") || pd_bound() || smap_ready(rd_unit))
		return mk_fail("uas unplug: something is still bound");
	return mk_pass("uas: unplugged with %d commands out", busy ? PD_SLOTS : 0);
}

static int
plug(void)
{
	pd_result_t r = { 0 };
	unsigned i;
	mk_u32 sense;
	int rc;

	if (!mk_host("plug", 0, 0))
		return 0;
	if (!mk_wait(back, MS))
		return mk_fail("uas plug: the disks did not come back");
	if (!tur(&r) || r.sense != 0x062900 || !slow_ok("plug", 40) ||
	    !read_ok("plug", rd_unit, 1, 3000, CHUNK))
		return 0;
	rc = smap_read(wr_unit, W_FIRST, 0, CHUNK, buf, &sense);
	for (i = 0; rc == (int)CHUNK && i < CHUNK * BLOCK; i++)
		if (buf[i] != mk_pattern(W_SEED, i))
			rc = -99;
	if (rc != (int)CHUNK)
		return mk_fail("uas plug: written data: rc %d", rc);
	return mk_pass("uas: plugged in again, the written data is there");
}

/* A second device, on a SuperSpeed port. The driver has to leave it alone. */
static int
superspeed(void)
{
	unsigned unit;

	if (on_ehci())
		return 1;
	if (!mk_host("superspeed", 0, 0))
		return 0;
	mk_udi_run(200);
	if (find("UASSUPER", &unit) || mk_bound("udi_uas") != 1)
		return mk_fail("uas superspeed: %d bound", mk_bound("udi_uas"));
	return read_ok("superspeed", rd_unit, 1, 100, CHUNK) &&
	       mk_pass("uas: a device at SuperSpeed is refused, the other goes on");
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
	if (!mk_unbind("udi_uas", MS))
		return mk_fail("uas unbind did not finish");
	for (k = 0; k < PD_SLOTS; k++) {
		if (!pd_done(k, &r) || (r.status != UDI_STAT_TERMINATED && r.status != UDI_OK))
			return mk_fail("uas unbind: command %d: status %x", k, r.status);
		ended += r.status == UDI_STAT_TERMINATED;
	}
	if (ended <= PD_SLOTS - ACTIVE || mk_bound("udi_uas") || mk_bound("scsimap") ||
	    pd_bound() || smap_ready(rd_unit) || mk_udi_heap_used() >= heap)
		return mk_fail("uas unbind: %u terminated, %d bound, heap %lu -> %lu",
			       ended, mk_bound("udi_uas"), heap, mk_udi_heap_used());
	return mk_pass("uas unbound with %d commands out, %u terminated", PD_SLOTS, ended);
}

static void
test(void)
{
	(void)mk_wait(ready, MS);		/* USB devices come later */
	mk_udi_report();
	hc = on_ehci() ? mk_pci_by_id(0x8086, 0x293a, 0) : mk_pci_by_id(0x1b36, 0x000d, 0);
	if (!hc) {
		mk_fail("uas: no host controller");
		return;
	}
	(void)(units("0 to 100") && read_all() && lengths() && cd() && write_disk() &&
	       read_only() && bad_sector() && parallel() && aborts() && deadline() &&
	       controls() && cut_data() && mismatches() && unplug(0) && plug() &&
	       unplug(1) && plug() &&
	       superspeed() && unbind());
}

/* udi_ata would only find the PC's own empty CD drive. */
MK_GROUP = { .name = "usb-uas", .test = test, .use = "scsimap_cd" };
