/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_uas with a device that misbehaves. faults.c changes what the driver and
 * QEMU's usb-uas say to each other. The READ after each fault has to be right. */
#define NAME		"uas faults"
#define PRODUCT		"FLT"
#define BAD_SENSE	0
/* only some of the shared helpers are needed */
#pragma GCC diagnostic ignored "-Wunused-function"
#include "disks.h"
#include "faults.h"

#define OUT_AT_ONCE	8

static int
back(void)
{
	return mk_bound("scsimap") == 1 && pd_bound() && find("FLTREAD", &rd_unit);
}

/* A READ of 16 blocks that sets off a fault. */
static int
faulty(int slot, int which, mk_u32 lba, unsigned ms)
{
	mk_u8 c[16];
	unsigned n = rw_cdb(c, 0x28, lba, 16);

	c[9] = (mk_u8)which;
	return pd_start(slot, c, n, PD_IN, many[slot], 16 * BLOCK, ms) == 0;
}

static int
one(const char *what, int which, mk_u32 lba, unsigned ms, unsigned want, pd_result_t *r)
{
	if (!faulty(0, which, lba, ms) || !finish(0, r))
		return 0;
	if (r->status != want)
		return mk_fail("uas faults: %s: status %x, not %x", what, r->status, want);
	return slow_ok(what, lba / 2) && read_ok(what, rd_unit, 1, lba / 2, 9);
}

/* IUs that make no sense. */
static int
answers(void)
{
	pd_result_t r = { 0 };

	if (!one("wrong tag", F_SENSE_TAG, 100, 600, UDI_STAT_TIMEOUT, &r) ||
	    !one("sense length", F_SENSE_LENGTH, BLOCKS - 1, MS,
		 UDI_SCSI_STAT_NONZERO_STATUS_BYTE, &r))
		return 0;
	/* a READ past the end. QEMU sends 18 bytes. */
	if (r.sense != 0x052100 || r.sense_len != 18)
		return mk_fail("uas faults: sense length: %u bytes, sense %06x",
			       r.sense_len, r.sense);
	return one("refused", F_SENSE_RESPONSE, 300, MS, UDI_STAT_HW_PROBLEM, &r) &&
	       mk_pass("uas faults: a wrong tag, sense length and answer");
}

/* Transfers that fail. QEMU's device refuses to clear a halted endpoint, which
 * must not matter either. */
static int
pipes(void)
{
	static const mk_u8 c[6] = { 0, 0, 0, 0, 0, F_STATUS_TIMEOUT };
	pd_result_t r = { 0 };

	if (!one("command error", F_COMMAND_ERROR, 400, MS, UDI_SCSI_STAT_LINK_FAILURE,
		 &r) ||
	    !one("command stall", F_COMMAND_STALL, 450, MS, UDI_SCSI_STAT_LINK_FAILURE,
		 &r) ||
	    !one("data error", F_DATA_ERROR, 500, MS, UDI_SCSI_STAT_LINK_FAILURE, &r))
		return 0;
	/* the status transfer after the answer has nothing to wait for */
	if (pd_start(0, c, 6, 0, 0, 0, MS) != 0 || !finish(0, &r) || r.status != UDI_OK)
		return mk_fail("uas faults: status time-out: status %x", r.status);
	mk_udi_run(500);
	return slow_ok("status time-out", 600) &&
	       mk_pass("uas faults: errors of the command, data-in and status pipes");
}

/* Eight commands, of which one has a short deadline. The device does not abort
 * it. The driver resets the unit and with it the others, unless they are done
 * by then. At least so many end with that status. One whose data was cut off for
 * the reset can finish before it, and is then aborted. */
static int
fallback(const char *what, int which, unsigned others, unsigned least)
{
	unsigned ended = 0, want;
	pd_result_t r;
	int k;

	for (k = 0; k < OUT_AT_ONCE; k++)
		if (!(k == OUT_AT_ONCE - 1 ? faulty(k, which, 900, 50) :
		      start_read(k, 700 + (mk_u32)k * 16, 16, 30000)))
			return mk_fail("uas faults: %s: command %d not sent", what, k);
	for (k = 0; k < OUT_AT_ONCE; k++) {
		want = k == OUT_AT_ONCE - 1 ? UDI_STAT_TIMEOUT : others;
		if (!finish(k, &r) ||
		    (r.status != want && (k == OUT_AT_ONCE - 1 ||
					  (r.status != UDI_OK &&
					   r.status != UDI_SCSI_STAT_HD_ABORTED))))
			return mk_fail("uas faults: %s: command %d: status %x, not %x",
				       what, k, r.status, want);
		ended += r.status == want;
	}
	return ended >= least || mk_fail("uas faults: %s: only %u ended", what, ended);
}

static int
unit_reset(const char *what, int which, unsigned least)
{
	pd_result_t r = { 0 };

	if (!fallback(what, which, UDI_SCSI_STAT_HD_ABORTED, least))
		return 0;
	if (!tur(&r) || r.sense != 0x062900)
		return mk_fail("uas faults: %s: no unit attention: status %x, sense %06x",
			       what, r.status, r.sense);
	/* the other unit was not reset */
	return slow_ok(what, 1000) && read_ok(what, rd_unit, 1, 1000, CHUNK) &&
	       mk_pass("uas faults: %s: the unit is reset", what);
}

static int
out_of_service(void)
{
	mk_u64 end = mk_ticks + MS;
	mk_u32 sense = 0;
	pd_result_t r = { 0 };
	unsigned st = 0;

	if (!fallback("refused reset", F_TMF_REFUSED_TWICE, UDI_STAT_HW_PROBLEM, 3))
		return 0;
	if (!start_read(0, 0, 16, MS) || !finish(0, &r) || r.status != UDI_STAT_HW_PROBLEM ||
	    smap_read(rd_unit, 0, 0, 1, buf, &sense) >= 0)
		return mk_fail("uas faults: out of service: status %x", r.status);
	if (pd_ctl(UDI_SCSI_CTL_LUN_RESET) != 0)
		return mk_fail("uas faults: reset not sent");
	while (!pd_ctl_done(&st) && mk_ticks <= end)
		mk_udi_run(1);
	if (st != UDI_SCSI_CTL_STAT_FAILED)
		return mk_fail("uas faults: out of service: reset: status %x", st);
	return mk_pass("uas faults: a refused unit reset puts the device out of service");
}

static int
gone(void)
{
	return mk_bound("udi_uas") == 0 && mk_bound("scsimap") == 0 && !pd_bound();
}

static int
unplug(void)
{
	return mk_host("unplug", 0, 0) &&
	       (mk_wait(gone, MS) || mk_fail("uas faults: still bound after an unplug"));
}

/* Two more devices. The descriptors of the first are wrong, the second has an
 * impossible answer to REPORT LUNS. */
static int
plug(void)
{
	pd_result_t r = { 0 };

	if (!unplug() || !mk_host("plug", 0, 0))
		return 0;
	if (!gone())
		return mk_fail("uas faults: bound with two pipes on one endpoint");
	mk_pass("uas faults: a device with two pipes on one endpoint is refused");
	if (!unplug() || !mk_host("plug", 0, 0))
		return 0;
	if (!mk_wait(back, MS))
		return mk_fail("uas faults: the disks did not come back");
	return tur(&r) && slow_ok("plug", 40) && read_ok("plug", rd_unit, 1, 40, CHUNK) &&
	       mk_pass("uas faults: only units that are in the answer to REPORT LUNS");
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();

	return (mk_unbind("udi_uas", MS) && gone() && mk_udi_heap_used() < heap &&
		mk_pass("uas faults: unbound")) || mk_fail("uas faults: unbind");
}

static void
test(void)
{
	pd_result_t r = { 0 };
	int ok = mk_wait(back, MS);		/* USB devices come later */

	mk_udi_report();
	/* the first command may report the power-on */
	if (!ok || !tur(&r) || !slow_ok("start", 0) || !read_ok("start", rd_unit, 1, 0, 9)) {
		mk_fail("uas faults: a disk is missing");
		return;
	}
	mk_pass("uas faults: two disks");
	(void)(answers() && pipes() && unit_reset("refused abort", F_TMF_REFUSED, 3) &&
	       /* the driver waits three seconds for the answer */
	       unit_reset("silent abort", F_TMF_SILENT, 1) && out_of_service() &&
	       plug() && unbind());
}

MK_GROUP = { .name = "usb-uas-faults", .test = test };
