/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A CD/DVD drive behind udi_sr. Blocks go through the client in cdblk.c, the
 * tray through the shared GIO client. drive.py changes the discs and looks at
 * the tray from outside. Every block names its disc and its number. */
#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_BLK_VERSION	0x091
#include <udi.h>
#include <udi_x_blk.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "cdblk.h"
#include "sr_tray.h"

#define MS	8000UL
#define MOST	32			/* blocks per read */
#define READ	UDI_X_BLK_OP_READ
#define ANY	0xFFFFFFFFU
#define DRIVE_FLAGS	(UDI_X_BLK_F_READ_ONLY | UDI_X_BLK_F_REMOVABLE | \
			 UDI_X_BLK_F_ROTATIONAL)

/* Keep in step with run.sh. */
struct disc { const char *name; mk_u32 magic, tag, blocks, profile; };
#define CD_MAGIC	0x41544B4DU	/* "ata" and "sd" in sparse_image.py */
#define DVD_MAGIC	0x44534B4DU
static const struct disc cd1 = { "CD 1", CD_MAGIC, 1, 1031, 0x08 };
static const struct disc cd2 = { "CD 2", CD_MAGIC, 2, 1277, 0x08 };
static const struct disc dvd = { "DVD 3", DVD_MAGIC, 3, 400000, 0x10 };
static const struct disc bad = { "CD 4", CD_MAGIC, 4, 1500, 0x08 };

static mk_u8 buf[CD_SLOTS][MOST * 2048 + 16];
static unsigned st, detail;		/* of the last request */

/* ---- helpers ----------------------------------------------------------------- */

static mk_u32
le32(const mk_u8 *p)
{
	return (mk_u32)p[0] | (mk_u32)p[1] << 8 | (mk_u32)p[2] << 16 | (mk_u32)p[3] << 24;
}

static mk_u32
be32(const mk_u8 *p)
{
	return (mk_u32)p[0] << 24 | (mk_u32)p[1] << 16 | (mk_u32)p[2] << 8 | p[3];
}

/* As block() in sparse_image.py. */
static int
block_ok(const mk_u8 *p, const struct disc *d, mk_u32 lba)
{
	mk_u32 want, i;

	for (i = 0; i < 512; i++, p += 4) {
		want = lba * 0x9E3779B1U + i * 0x85EBCA6BU + d->tag * 0xC2B2AE35U;
		want ^= want >> 15;
		want *= 0x85EBCA77U;
		want ^= want >> 13;
		if (i < 3)
			want = i == 0 ? d->magic : i == 1 ? d->tag : lba;
		if (le32(p) != want)
			return 0;
	}
	return 1;
}

static int
start(int slot, unsigned op, mk_u32 lba, unsigned count, unsigned gen)
{
	memset(buf[slot], 0xEE, sizeof buf[slot]);
	return cd_start(slot, op, lba, count, gen, buf[slot]) == 0 ||
	       mk_fail("sr: request %d not sent", slot);
}

/* Wait for the answer, which goes to st and detail. */
static int
finish(int slot)
{
	mk_u64 end = mk_ticks + MS;

	while (!cd_done(slot, &st, &detail)) {
		if (mk_ticks > end)
			return mk_fail("sr: no answer to request %d", slot);
		if (!mk_udi_poll())
			mk_idle();
	}
	return 1;
}

/* The blocks in a slot's buffer, and nothing written behind them. */
static int
data_ok(int slot, const struct disc *d, mk_u32 lba, unsigned count)
{
	const mk_u8 *p = buf[slot];
	unsigned i;

	for (i = 0; i < count; i++)
		if (!block_ok(p + 2048 * i, d, lba + i))
			return mk_fail("sr %s: wrong contents at block %u", d->name, lba + i);
	for (i = 2048 * count; i < sizeof buf[slot]; i++)
		if (p[i] != 0xEE)
			return mk_fail("sr %s: read %u+%u wrote past its end", d->name, lba,
				       count);
	return 1;
}

/* One request that has to end with this status, and detail unless ANY. */
static int
expect(const char *what, unsigned op, mk_u32 lba, unsigned count, unsigned gen,
       unsigned want, unsigned want_detail)
{
	if (!start(0, op, lba, count, gen) || !finish(0))
		return 0;
	if (st != want || (want_detail != ANY && detail != want_detail))
		return mk_fail("sr %s: status %x, detail %06x instead of %x, %06x", what, st,
			       detail, want, want_detail);
	return 1;
}

static int
read_ok(const struct disc *d, mk_u32 lba, unsigned count)
{
	return expect(d->name, READ, lba, count, cd.media_gen, UDI_OK, ANY) &&
	       data_ok(0, d, lba, count);
}

/* Read [lba, end) in pieces of 1 to MOST blocks, 16 of them in flight. */
static int
area_ok(const struct disc *d, mk_u32 lba, mk_u32 end)
{
	mk_u32 at[16];
	unsigned count[16], n = 1;
	int first = 0, sent = 0, slot;

	while (lba < end || first < sent) {
		if (lba < end && sent - first < 16) {
			slot = sent++ % 16;
			n = n % MOST + 1;
			at[slot] = lba;
			count[slot] = end - lba < n ? end - lba : n;
			lba += count[slot];
			if (!start(slot, READ, at[slot], count[slot], cd.media_gen))
				return 0;
			continue;
		}
		slot = first++ % 16;
		if (!finish(slot))
			return 0;
		if (st != UDI_OK)
			return mk_fail("sr %s: read %u+%u: status %x, detail %06x", d->name,
				       at[slot], count[slot], st, detail);
		if (!data_ok(slot, d, at[slot], count[slot]))
			return 0;
	}
	return 1;
}

static unsigned
tray(unsigned op)
{
	return mk_gio(0, op, 0, 0, 0, MS);
}

/* SR_OP_STATUS must agree with these flags, the disc and the block client. */
static int
status_ok(const char *when, unsigned flags, const struct disc *d, unsigned profile)
{
	mk_u8 s[SR_STATUS_LEN];
	unsigned r = mk_gio(0, SR_OP_STATUS, 0, s, sizeof s, MS);

	if (r == UDI_OK && s[0] == flags && (unsigned)(s[2] << 8 | s[3]) == profile &&
	    be32(s + 4) == cd.media_gen && be32(s + 8) == (d ? d->blocks : 0) &&
	    (!d || be32(s + 12) == 2048))
		return 1;
	return mk_fail("sr %s: status %x, flags %02x, profile %02x%02x, gen %u, %u blocks of "
		       "%u; the client has gen %u", when, r, s[0], s[2], s[3], be32(s + 4),
		       be32(s + 8), be32(s + 12), cd.media_gen);
}

static unsigned changes, trays, code;

static int
noticed(void)
{
	return cd.changed != changes && cd.fresh;
}

static int
tray_event(void)
{
	return mk_gio_events(0, &code) != trays;
}

static void
expect_change(void)
{
	changes = cd.changed;
	trays = mk_gio_events(0, 0);
}

/* The block client was told of a change, and it now sees d, or no disc. */
static int
change_ok(const char *what, const struct disc *d)
{
	if (!mk_wait(noticed, MS))
		return mk_fail("sr %s: no change reported", what);
	if (cd.flags != (DRIVE_FLAGS | (d ? 0 : UDI_X_BLK_F_NO_MEDIUM)) ||
	    cd.blocks != (d ? d->blocks : 0))
		return mk_fail("sr %s: flags %x, %u blocks", what, cd.flags, cd.blocks);
	return 1;
}

/* The host changes the disc. A read that names the old one must fail, whether
 * or not the driver has noticed the change. If there was none, the driver may
 * still say so. */
static int
change(const char *request, const struct disc *d)
{
	unsigned gen = cd.media_gen;
	int none = cd.blocks == 0;

	expect_change();
	if (!mk_host(request, 0, 0) || !start(0, READ, 0, 1, gen) || !finish(0))
		return 0;
	if (st != UDI_X_BLK_STAT_MEDIA_CHANGED && !(none && st == UDI_X_BLK_STAT_NO_MEDIUM))
		return mk_fail("sr %s: read of the old disc: status %x, detail %06x", request, st,
			       detail);
	return change_ok(request, d);
}

/* ---- the checks ---------------------------------------------------------------- */

static int
identity(const struct disc *d)
{
	const char *want = "QEMU QEMU CD-ROM 2.5+";

	if (!cd.bound || mk_gio_units() != 1 || mk_gio_size(0) != 0)
		return mk_fail("sr: %d disc and %d tray client(s)", cd.bound, mk_gio_units());
	if (cd.block_size != 2048 || cd.blocks != d->blocks || cd.max_transfer != MOST ||
	    cd.max_req != 16 || cd.media_gen != 1 || cd.flags != DRIVE_FLAGS ||
	    strlen(cd.ident) != strlen(want) || memcmp(cd.ident, want, strlen(want)) != 0)
		return mk_fail("sr: \"%s\", %u blocks of %u, flags %x, at most %u, gen %u",
			       cd.ident, cd.blocks, cd.block_size, cd.flags, cd.max_transfer,
			       cd.media_gen);
	return mk_pass("sr \"%s\": %u blocks of 2048 bytes, read-only, removable", cd.ident,
		       cd.blocks);
}

static int
contents(const struct disc *d, int irq)
{
	mk_u64 irqs = mk_irq_count(irq);

	if (!area_ok(d, 0, d->blocks) || !read_ok(d, d->blocks - 1, 1) ||
	    !read_ok(d, 5, MOST))
		return 0;
	irqs = mk_irq_count(irq) - irqs;
	if (irqs == 0)
		return mk_fail("sr %s: no interrupt on line %d", d->name, irq);
	return mk_pass("sr %s: all %u blocks match, %lu interrupts", d->name, d->blocks, irqs);
}

static int
refusals(const struct disc *d)
{
	const mk_u32 end = d->blocks;
	unsigned gen = cd.media_gen;

	return expect("read across the end", READ, end - 1, 2, gen, UDI_X_BLK_STAT_RANGE, 0) &&
	       expect("read past the end", READ, end, 1, 0, UDI_X_BLK_STAT_RANGE, 0) &&
	       expect("read at the top", READ, 0xFFFFFFFFU, 2, 0, UDI_X_BLK_STAT_RANGE, 0) &&
	       expect("empty read", READ, 0, 0, 0, UDI_X_BLK_STAT_RANGE, 0) &&
	       expect("long read", READ, 0, MOST + 1, 0, UDI_STAT_NOT_UNDERSTOOD, 0) &&
	       expect("wrong medium", READ, 0, 1, gen + 1, UDI_X_BLK_STAT_MEDIA_CHANGED, 0) &&
	       expect("write", UDI_X_BLK_OP_WRITE, 3, 2, gen, UDI_X_BLK_STAT_READ_ONLY, 0) &&
	       expect("flush", UDI_X_BLK_OP_FLUSH, 0, 0, gen, UDI_OK, 0) &&
	       expect("discard", UDI_X_BLK_OP_DISCARD, 3, 1, gen, UDI_STAT_NOT_SUPPORTED, 0) &&
	       expect("unknown operation", 9, 0, 1, gen, UDI_STAT_NOT_SUPPORTED, 0) &&
	       read_ok(d, 3, 2) &&
	       mk_pass("sr bad ranges, writes and unknown operations refused");
}

/* One read runs, 16 wait and the others are turned away. */
static int
queue(const struct disc *d)
{
	int k, ok = 0, busy = 0;

	for (k = 0; k < CD_SLOTS; k++)
		if (!start(k, READ, 20U * k, 20, cd.media_gen))
			return 0;
	for (k = 0; k < CD_SLOTS; k++) {
		if (!finish(k))
			return 0;
		if (st == UDI_OK && data_ok(k, d, 20U * k, 20))
			ok++;
		else if (st == UDI_STAT_BUSY)
			busy++;
	}
	if (ok != 17 || busy != 3)
		return mk_fail("sr queue: %d reads done, %d busy", ok, busy);
	return mk_pass("sr queue: 17 reads accepted, 3 turned away");
}

static int
toc(const struct disc *d)
{
	static mk_u8 t[SR_TOC_MAX];
	/* one data track from block 0, then the lead-out */
	static const mk_u8 want[] = { 0, 18, 1, 1, 0, 0x14, 1, 0, 0, 0, 0, 0, 0, 0x16, 0xAA, 0 };
	mk_u64 end = mk_ticks + MS;
	unsigned long n = 0;
	unsigned r = MK_GIO_TIMEOUT;

	if (mk_gio_start(0, 0, SR_OP_TOC, 0, t, sizeof t) != 0)
		return mk_fail("sr TOC: not sent");
	while (!mk_gio_done(0, 0, &r, &n) && mk_ticks < end)
		mk_udi_run(1);
	if (r != UDI_OK || n != 20 || memcmp(t, want, sizeof want) != 0 ||
	    be32(t + 16) != d->blocks)
		return mk_fail("sr TOC: status %x, %lu bytes, lead-out %u", r, n, be32(t + 16));
	if (mk_gio(0, SR_OP_TOC, 0, t, 3, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(0, SR_OP_TOC, 0, t, 0, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(0, SR_OP_STATUS, 0, t, 15, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(0, UDI_GIO_OP_READ, 0, t, 16, MS) != UDI_STAT_NOT_SUPPORTED ||
	    mk_gio(0, UDI_GIO_OP_CUSTOM + 40, 0, t, 0, MS) != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("sr tray: a bad request was not refused");
	return mk_pass("sr TOC: one track, lead-out at %u; bad tray requests refused",
		       be32(t + 16));
}

static int
eject_and_load(const struct disc *d)
{
	unsigned gen = cd.media_gen, r;

	expect_change();
	if ((r = tray(SR_OP_EJECT)) != UDI_OK)
		return mk_fail("sr eject: status %x", r);
	if (!mk_host("tray open", 0, 0) || !change_ok("eject", 0) ||
	    !expect("read, tray open", READ, 0, 1, 0, UDI_X_BLK_STAT_NO_MEDIUM, 0) ||
	    !expect("old read, tray open", READ, 0, 1, gen, UDI_X_BLK_STAT_MEDIA_CHANGED, 0) ||
	    !status_ok("eject", SR_ST_OPEN, 0, 0))
		return 0;
	if (!mk_wait(tray_event, MS) || code != SR_EV_MEDIA)
		return mk_fail("sr eject: no event for the tray client");
	if ((r = mk_gio(0, SR_OP_TOC, 0, buf[0], 804, MS)) != UDI_STAT_INVALID_STATE)
		return mk_fail("sr TOC without a disc: status %x", r);
	expect_change();
	if ((r = tray(SR_OP_LOAD)) != UDI_OK)
		return mk_fail("sr load: status %x", r);
	if (!mk_host("tray closed", 0, 0) || !change_ok("load", d) ||
	    !status_ok("load", SR_ST_DISC, d, d->profile))
		return 0;
	if (cd.media_gen != gen + 2)
		return mk_fail("sr load: gen %u after %u", cd.media_gen, gen);
	return read_ok(d, 700, 30) && mk_pass("sr tray opened and closed, disc read again");
}

static int
lock(const struct disc *d)
{
	unsigned r;

	if ((r = tray(SR_OP_LOCK)) != UDI_OK)
		return mk_fail("sr lock: status %x", r);
	if ((r = tray(SR_OP_EJECT)) != UDI_STAT_INVALID_STATE)
		return mk_fail("sr eject while locked: status %x", r);
	expect_change();
	if (!mk_host("locked", 0, 0))	/* and the host asks for the disc */
		return 0;
	if (!mk_wait(tray_event, MS) || code != SR_EV_EJECT)
		return mk_fail("sr: no eject request from the host");
	if (cd.changed != changes)
		return mk_fail("sr lock: a change was reported");
	if (!status_ok("lock", SR_ST_DISC | SR_ST_LOCKED, d, d->profile) || !read_ok(d, 100, 3))
		return 0;
	if ((r = tray(SR_OP_UNLOCK)) != UDI_OK)
		return mk_fail("sr unlock: status %x", r);
	return mk_host("unlocked", 0, 0) &&
	       mk_pass("sr tray locked against the driver and the host, which asked to eject");
}

static int
errors(void)
{
	mk_u64 t;

	/* The faults are at block 40, 60, ... : see drive.py. */
	if (!change("insert 4", &bad) || !area_ok(&bad, 0, 40) ||
	    !expect("bad block", READ, 40, 1, 0, UDI_X_BLK_STAT_MEDIUM, 0x031100) ||
	    !expect("read over a bad block", READ, 30, 20, 0, UDI_X_BLK_STAT_MEDIUM, 0x031100) ||
	    !expect("aborted read", READ, 80, 1, 0, UDI_STAT_HW_PROBLEM, 0x0B0006) ||
	    !expect("failing drive", READ, 100, 1, 0, UDI_STAT_HW_PROBLEM, 0x044400))
		return 0;
	if (!read_ok(&bad, 60, 5))	/* aborted once */
		return 0;
	t = mk_ticks;
	if (!read_ok(&bad, 120, 1))	/* TASK SET FULL once */
		return 0;
	t = mk_ticks - t;
	if (t < 190)
		return mk_fail("sr: retried a busy drive after %lu ms", t);
	return area_ok(&bad, 121, bad.blocks) &&
	       mk_pass("sr read errors reported, passing ones retried, the busy drive after "
		       "%lu ms", t);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned r[3], done = 0, ended = 0;
	int k;

	if (tray(SR_OP_LOCK) != UDI_OK)
		return mk_fail("sr unbind: lock");
	for (k = 0; k < 12; k++)
		if (!start(k, READ, 20U * k + 200, 20, cd.media_gen))
			return 0;
	for (k = 0; k < 3; k++)
		if (mk_gio_start(0, k, SR_OP_TOC, 0, buf[k + 12], 20) != 0)
			return mk_fail("sr unbind: tray request %d not sent", k);
	(void)mk_udi_poll();
	if (cd_busy() < 11)
		return mk_fail("sr unbind: only %d reads in progress", cd_busy());
	if (!mk_unbind("udi_sr", MS))
		return mk_fail("sr unbind did not finish");
	for (k = 0; k < 12; k++) {
		if (!cd_done(k, &st, &detail))
			return mk_fail("sr unbind: read %d not answered", k);
		if (st == UDI_OK && !data_ok(k, &bad, 20U * k + 200, 20))
			return 0;
		done += st == UDI_OK;
		ended += st == UDI_STAT_TERMINATED;
	}
	for (k = 0; k < 3; k++)
		if (!mk_gio_done(0, k, &r[k], 0) || (r[k] != UDI_STAT_TERMINATED && r[k] != UDI_OK))
			return mk_fail("sr unbind: tray request %d: status %x", k, r[k]);
	if (done + ended != 12 || ended == 0 || mk_bound("udi_sr") || mk_bound("cdblk") ||
	    mk_bound("giomap") || mk_udi_heap_used() >= heap)
		return mk_fail("sr unbind: %u reads done, %u terminated, heap %lu -> %lu", done,
			       ended, heap, mk_udi_heap_used());
	return mk_host("unlocked", 0, 0) &&	/* the driver let go of the tray */
	       mk_pass("sr unbound: %u read(s) finished, %u terminated, tray released", done,
		       ended);
}

/* ---- the boots -------------------------------------------------------------------- */

static void
virtio(int irq)
{
	(void)(identity(&cd1) && status_ok("start", SR_ST_DISC, &cd1, cd1.profile) &&
	       contents(&cd1, irq) && refusals(&cd1) && queue(&cd1) && toc(&cd1) &&
	       eject_and_load(&cd1) && lock(&cd1) &&
	       change("insert 2", &cd2) && status_ok("CD 2", SR_ST_DISC, &cd2, cd2.profile) &&
	       area_ok(&cd2, 0, cd2.blocks) && mk_pass("sr disc changed by the host") &&
	       change("remove", 0) && status_ok("removal", SR_ST_OPEN, 0, 0) &&
	       expect("read, no disc", READ, 0, 1, 0, UDI_X_BLK_STAT_NO_MEDIUM, 0) &&
	       mk_pass("sr disc removed by the host") &&
	       change("insert 3", &dvd) && status_ok("DVD", SR_ST_DISC, &dvd, dvd.profile) &&
	       area_ok(&dvd, 0, 256) && area_ok(&dvd, 199936, 200064) &&
	       area_ok(&dvd, dvd.blocks - 130, dvd.blocks) &&
	       mk_pass("sr DVD: start, middle and end of %u blocks match", dvd.blocks) &&
	       errors() && unbind());
}

/* No disc at first. */
static void
empty(void)
{
	unsigned r = MK_GIO_TIMEOUT;
	int k;

	if (!cd.bound || mk_gio_units() != 1 ||
	    cd.flags != (DRIVE_FLAGS | UDI_X_BLK_F_NO_MEDIUM) || cd.blocks != 0 ||
	    cd.media_gen != 1) {
		mk_fail("sr empty: bound %d, flags %x, gen %u", cd.bound, cd.flags, cd.media_gen);
		return;
	}
	mk_udi_run(2500);		/* routine looks must not report anything */
	if (!status_ok("empty", 0, 0, 0) ||
	    !expect("read, empty", READ, 0, 1, 0, UDI_X_BLK_STAT_NO_MEDIUM, 0))
		return;
	if (cd.changed != 0 || mk_gio_events(0, 0) != 0 ||
	    mk_gio(0, SR_OP_TOC, 0, buf[0], 20, MS) != UDI_STAT_INVALID_STATE) {
		mk_fail("sr empty: %u changes, %u tray events", cd.changed, mk_gio_events(0, 0));
		return;
	}
	mk_pass("sr empty drive bound, reads refused, no false changes");
	expect_change();
	if (!mk_host("insert 2", 0, 0) || !change_ok("insert", &cd2) ||
	    !area_ok(&cd2, 0, cd2.blocks))
		return;
	mk_pass("sr first disc inserted and read, gen %u", cd.media_gen);
	changes = cd.changed;
	mk_udi_run(2500);
	if (cd.changed != changes) {
		mk_fail("sr: %u changes from one disc", cd.changed);
		return;
	}
	mk_pass("sr one change per disc");

	/* Taking the disc by force also unlocks QEMU's tray. */
	if (tray(SR_OP_LOCK) != UDI_OK || !change("force 3", &dvd) ||
	    !status_ok("forced change", SR_ST_DISC | SR_ST_LOCKED, &dvd, dvd.profile) ||
	    !mk_host("locked", 0, 0)) {
		mk_fail("sr: the lock was not renewed");
		return;
	}
	mk_pass("sr lock renewed for the next disc");

	/* The tray's client leaves alone while the drive executes its LOCK. A
	 * fast host may have answered by the time the request is sent. */
	for (k = 0; k < 100; k++) {
		if (tray(SR_OP_UNLOCK) != UDI_OK ||
		    mk_gio_start(0, 0, SR_OP_LOCK, 0, 0, 0) != 0) {
			mk_fail("sr: lock not sent");
			return;
		}
		(void)mk_udi_poll();
		if (!mk_gio_done(0, 0, &r, 0))
			break;
	}
	if (k == 100) {
		mk_fail("sr: never saw a lock in progress");
		return;
	}
	if (!mk_unbind("giomap", MS) || !mk_gio_done(0, 0, &r, 0) || r != UDI_OK) {
		mk_fail("sr tray unbind during a lock: %d bound, status %x", mk_bound("giomap"), r);
		return;
	}
	if (!mk_host("unlocked", 0, 0) || !read_ok(&dvd, 200, 4))
		return;
	mk_pass("sr tray client unbound during its lock, tray released, disc still read");
	if (!mk_unbind("udi_sr", MS) || mk_bound("udi_sr") || mk_bound("cdblk"))
		mk_fail("sr idle unbind");
	else
		mk_pass("sr idle drive unbound");
}

static int
unplugged(void)
{
	return cd.gone && mk_bound("udi_sr") == 0;
}

/* Behind udi_umass, which refuses START STOP UNIT. For an old drive old_drive.c
 * takes away the table of contents, the profile and the media events as well:
 * only unit attentions tell of a new disc. */
static void
usb(int irq, int old)
{
	const unsigned profile1 = old ? 0 : cd1.profile, profile2 = old ? 0 : cd2.profile;
	unsigned r[3], reads = 0, lost = 0;
	int sent[8], k, out;
	mk_u64 end;

	if (!identity(&cd1) || !contents(&cd1, irq) || !refusals(&cd1) ||
	    !status_ok("USB", SR_ST_DISC, &cd1, profile1) || (!old && !toc(&cd1)))
		return;
	r[0] = tray(SR_OP_EJECT);
	r[1] = old ? mk_gio(0, SR_OP_TOC, 0, buf[0], 804, MS) : UDI_STAT_NOT_SUPPORTED;
	r[2] = tray(SR_OP_LOCK);
	if (r[0] != UDI_STAT_NOT_SUPPORTED || r[1] != UDI_STAT_NOT_SUPPORTED || r[2] != UDI_OK) {
		mk_fail("sr USB: eject %x, TOC %x, lock %x", r[0], r[1], r[2]);
		return;
	}
	expect_change();
	if (!mk_host("usb locked", 0, 0))	/* and the host asks for the disc */
		return;
	if (!old && (!mk_wait(tray_event, MS) || code != SR_EV_EJECT)) {
		mk_fail("sr USB: no eject request from the host");
		return;
	}
	if (!status_ok("USB lock", SR_ST_DISC | SR_ST_LOCKED, &cd1, profile1))
		return;
	if (tray(SR_OP_UNLOCK) != UDI_OK) {
		mk_fail("sr USB: unlock");
		return;
	}
	if (old)
		mk_pass("sr USB: lock works, eject and TOC are not supported");
	else
		mk_pass("sr USB: lock works, the host asked to eject, eject is not supported");
	if (!change("insert 2", &cd2) || !status_ok("USB CD 2", SR_ST_DISC, &cd2, profile2) ||
	    !area_ok(&cd2, 0, cd2.blocks))
		return;
	mk_pass("sr USB: disc changed by the host");

	/* Eight reads are always outstanding, so one of them meets the loss. */
	mk_printf("HOST: unplug\n");
	end = mk_ticks + MS;
	memset(sent, 0, sizeof sent);
	do {
		out = 0;
		for (k = 0; k < 8; k++) {
			if (sent[k] && cd_done(k, &st, &detail)) {
				sent[k] = 0;
				if (st == UDI_OK) {
					if (!data_ok(k, &cd2, 32U * k, MOST))
						return;
					reads++;
				} else if (st == UDI_STAT_NOT_RESPONDING ||
					   st == UDI_STAT_TERMINATED) {
					lost++;
				} else {
					mk_fail("sr unplug: status %x, detail %06x", st, detail);
					return;
				}
			}
			if (!sent[k] && !lost && !cd.gone && cd.bound)
				sent[k] = start(k, READ, 32U * k, MOST, cd.media_gen);
			out += sent[k];
		}
		if (!mk_udi_poll())
			mk_idle();
	} while ((out || !unplugged()) && mk_ticks < end);
	if (out || !unplugged() || cd.gone != 1 || !lost || mk_bound("cdblk") ||
	    mk_bound("giomap") || cd_busy())
		mk_fail("sr unplug: %u GONE events, %d bound, %d outstanding, %u lost", cd.gone,
			mk_bound("udi_sr"), out, lost);
	else
		mk_pass("sr USB drive unplugged after %u more reads: %u lost, everything unbound",
			reads, lost);
}

static void
test(void)
{
	const char *v = mk_variant();
	const mk_pci_dev_t *p = mk_pci_by_id(0x1af4, 0x1004, 0);

	if (!p)
		p = mk_pci_by_id(0x1af4, 0x1048, 0);
	if (v[0] == 'u') {		/* enumeration takes a while */
		p = mk_pci_by_id(0x1b36, 0x000d, 0);
		(void)mk_wait(mk_gio_units, MS);
	}
	mk_udi_report();
	if (!p)
		mk_fail("sr: no host adapter");
	else if (v[0] == 'e')
		empty();
	else if (v[0] == 'u')
		usb(p->irq, udi_strcmp(v, "usb-old") == 0);
	else if (v[0] == 'b')
		(void)(identity(&cd1) && contents(&cd1, p->irq));
	else
		virtio(p->irq);
}

MK_GROUP = { .name = "sr", .test = test };
