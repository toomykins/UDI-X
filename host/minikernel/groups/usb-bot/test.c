/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's usb-bot, a bulk-only device with 16 LUNs, through udi_umass. The
 * ordinary SCSI disk mapper has room for LUNs 0 to 7. The client in
 * ../usb-uas/pd.c has LUN 15, a slow disk. run.sh lists the units. */
#define NAME	"bot"
#define PRODUCT	"BOT"
/* QEMU answers REQUEST SENSE with the real sense data only for LUN 0, otherwise
 * with LOGICAL UNIT NOT SUPPORTED. usb-uas checks the real ones. */
#define BAD_SENSE	0x052500
#include "disks.h"

#define SMALL_SIZE	64U		/* blocks of LUNs 4 to 14 */

/* the variants are "ehci" and "corrupt" */
static int on_ehci(void) { return mk_variant()[0] == 'e'; }

/* ---- the checks, in order ---------------------------------------------------------------- */

static int
ready(void)
{
	return pd_bound() && find("BOTREAD", &rd_unit) && find("BOTWRITE", &wr_unit) &&
	       find("BOTCD", &cd_unit) && smap_ready(7);
}

/* The LUN in the command block wrapper decides which disk answers. */
static int
small(void)
{
	static const char *const product[] = {
		"BOTSMALL4", "BOTSMALL5", "BOTSMALL6", "BOTSMALL7"
	};
	mk_u32 bs, n;
	unsigned k, unit;

	for (k = 0; k < 4; k++) {
		if (!find(product[k], &unit))
			return mk_fail("bot: %s is missing", product[k]);
		(void)smap_info(unit, &bs, &n, 0, 0);
		if (n != SMALL_SIZE)
			return mk_fail("bot: %s has %u blocks", product[k], n);
		if (!read_ok(product[k], unit, 24 + k, 0, SMALL_SIZE))
			return 0;
	}
	return mk_pass("bot: LUNs 4 to 7 have their own data");
}

/* The driver has one command with the device. The others wait. */
static int
queue(void)
{
	pd_result_t r;
	int k;

	if (!start_many(0, CHUNK))
		return 0;
	if (pd_done(PD_SLOTS - 1, &r))
		return mk_fail("bot queue: the slow disk is not slow");
	/* another unit gets its turn */
	if (!read_ok("queue", rd_unit, 1, 300, CHUNK))
		return 0;
	for (k = 0; k < PD_SLOTS; k++)
		if (!finish(k, &r) || r.status != UDI_OK || r.actual != SMAP_MAX_XFER ||
		    bad_block(many[k], 3, (mk_u32)k * CHUNK, CHUNK) >= 0)
			return mk_fail("bot queue: command %d: status %x, %lu bytes", k,
				       r.status, r.actual);
	return mk_pass("bot: a queue of %d commands of 64 KiB for LUN 15, and one for LUN 0",
		       PD_SLOTS);
}

/* 1 MiB from the slow disk, then again with less time than it takes. The
 * driver has to do the reset recovery. */
static int
deadline(void)
{
	pd_result_t r = { 0 };
	mk_u8 c[16];
	unsigned n = rw_cdb(c, 0x28, 256, 2048), ms;

	for (ms = 30000; ; ms = ms == 30000 ? 300 : ms / 2) {
		if (pd_start(0, c, n, PD_IN, many[0], 2048 * BLOCK, ms) != 0 ||
		    !finish(0, &r))
			return 0;
		if (ms < 30000 && r.status == UDI_STAT_TIMEOUT)
			break;
		if (r.status != UDI_OK || r.actual != 2048 * BLOCK ||
		    bad_block(many[0], 3, 256, 2048) >= 0 || ms < 20)
			return mk_fail("bot 1 MiB in %u ms: status %x, %lu bytes", ms,
				       r.status, r.actual);
	}
	return slow_ok("deadline", 700) && read_ok("deadline", rd_unit, 1, 700, CHUNK) &&
	       mk_pass("bot: 1 MiB at once, and a reset recovery after a deadline");
}

static int
reset(void)
{
	mk_u64 end = mk_ticks + MS;
	pd_result_t r;
	unsigned st = 0;
	int k;

	/* it waits for the command that is with the device */
	for (k = 0; k < 4; k++)
		if (!start_read(k, 900 + (mk_u32)k * 8, 8, 30000))
			return mk_fail("bot reset: command %d not sent", k);
	if (pd_ctl(UDI_SCSI_CTL_LUN_RESET) != 0)
		return mk_fail("bot reset not sent");
	while (!pd_ctl_done(&st)) {
		if (mk_ticks > end)
			return mk_fail("bot reset: no answer");
		mk_udi_run(1);
	}
	for (k = 0; k < 4; k++)
		if (!finish(k, &r) || r.status != UDI_OK ||
		    bad_block(many[k], 3, 900 + (mk_u32)k * 8, 8) >= 0)
			return mk_fail("bot reset: command %d: status %x", k, r.status);
	if (st != UDI_OK)
		return mk_fail("bot reset: status %x", st);
	return read_ok("reset", rd_unit, 1, 0, CHUNK) &&
	       mk_pass("bot: a reset between two commands");
}

static int gone(void) { return mk_bound("umass") == 0; }

/* drive.py pulls the device out while the slow disk has 24 commands. */
static int
unplug(void)
{
	unsigned ended = 0;
	pd_result_t r;
	int k;

	if (!start_many(1100, 8) || !mk_host("unplug", 0, 0))
		return 0;
	for (k = 0; k < PD_SLOTS; k++) {
		if (!finish(k, &r) || (r.status != UDI_SCSI_STAT_NOT_PRESENT &&
				       r.status != UDI_OK))
			return mk_fail("bot unplug: command %d: status %x", k, r.status);
		ended += r.status != UDI_OK;
	}
	if (!mk_wait(gone, MS) || mk_bound("scsimap") || pd_bound() || smap_ready(rd_unit))
		return mk_fail("bot unplug: something is still bound");
	if (ended < 4)
		return mk_fail("bot unplug: only %u commands ended", ended);
	return mk_pass("bot: unplugged with %d commands out, %u of them failed", PD_SLOTS,
		       ended);
}

static int
back(void)
{
	return mk_bound("scsimap") == 2 && pd_bound() && find("BOTREAD", &rd_unit) &&
	       find("BOTWRITE", &wr_unit);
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
		return mk_fail("bot plug: the disks did not come back");
	if (!tur(&r) || r.status == UDI_OK || !slow_ok("plug", 40) ||
	    !read_ok("plug", rd_unit, 1, 3000, CHUNK))
		return 0;
	rc = smap_read(wr_unit, W_FIRST, 0, CHUNK, buf, &sense);
	for (i = 0; rc == (int)CHUNK && i < CHUNK * BLOCK; i++)
		if (buf[i] != mk_pattern(W_SEED, i))
			rc = -99;
	if (rc != (int)CHUNK)
		return mk_fail("bot plug: written data: rc %d", rc);
	return mk_pass("bot: plugged in again, the written data is there");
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
	if (!mk_unbind("umass", MS))
		return mk_fail("bot unbind did not finish");
	/* the driver lets the command that is with the device finish */
	for (k = 0; k < PD_SLOTS; k++) {
		if (!pd_done(k, &r) || (r.status != UDI_SCSI_STAT_NOT_PRESENT &&
					r.status != UDI_OK))
			return mk_fail("bot unbind: command %d: status %x", k, r.status);
		ended += r.status != UDI_OK;
	}
	if (ended < 4 || mk_bound("umass") || mk_bound("scsimap") || pd_bound() ||
	    smap_ready(rd_unit) || mk_udi_heap_used() >= heap)
		return mk_fail("bot unbind: %u ended, %d bound, heap %lu -> %lu", ended,
			       mk_bound("umass"), heap, mk_udi_heap_used());
	return mk_pass("bot: unbound with %d commands out, %u returned undone", PD_SLOTS,
		       ended);
}

static void
test(void)
{
	(void)mk_wait(ready, MS);		/* USB devices come later */
	mk_udi_report();
	hc = on_ehci() ? mk_pci_by_id(0x8086, 0x293a, 0) : mk_pci_by_id(0x1b36, 0x000d, 0);
	if (!hc) {
		mk_fail("bot: no host controller");
		return;
	}
	(void)(units("0 to 15") && read_all() && small() && lengths() && cd() &&
	       write_disk() && read_only() && bad_sector() && queue() && deadline() &&
	       reset() && unplug() && plug() && unbind());
}

/* udi_ata would only find the PC's own empty CD drive. */
MK_GROUP = { .name = "usb-bot", .test = test, .use = "scsimap_cd" };
