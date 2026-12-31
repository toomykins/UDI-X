/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The ordinary udi_umass, which lets nothing through that could change a
 * medium: a CD drive with the commands that only such a drive has, and a disk
 * for which some of the same opcodes are writes. */
#include "group.h"
#include "mk_udi.h"
#include "smap_disk.h"

#define MS	10000UL
#define IN	1
#define OUT	2

static mk_u8 buf[4096] __attribute__((aligned(16)));
static unsigned cd, disk;

static int
find(void)
{
	mk_u32 bs = 0;
	unsigned unit, found = 0;

	for (unit = 0; unit < smap_units(); unit++) {
		if (!smap_ready(unit) || smap_info(unit, &bs, 0, 0, 0) != 0)
			continue;
		if (bs == 2048) {
			cd = unit;
			found |= 1;
		} else if (bs == 512) {
			disk = unit;
			found |= 2;
		}
	}
	return found == 3;
}

/* Sector `lba' of 512 bytes starts with its number: disk_image.py. */
static int
sector(const mk_u8 *p, unsigned tag, unsigned lba)
{
	static const char text[] = "MK-UDI-DISK ";
	unsigned i, n = sizeof text - 1 + 6 + 1;	/* tag, " LBA ", digit */

	return lba < 10 && memcmp(p, text, sizeof text - 1) == 0 &&
	       p[sizeof text - 1] == '0' + tag && p[n - 1] == '0' + lba && p[n] == '\n' &&
	       (i = 511, p[i] == (mk_u8)(lba * 131 + i * 7 + tag * 17));
}

static int
cdb(unsigned unit, const mk_u8 *c, unsigned n, unsigned dir, unsigned len, int rc,
    unsigned actual, mk_u32 sense)
{
	mk_u32 got = 0, s = 0;
	int r;

	memset(buf, 0xEE, sizeof buf);
	r = smap_cdb(unit, c, n, dir, buf, len, &got, &s);
	if (r != rc || s != sense || (r == 0 && got != actual))
		return mk_fail("bot-ro CDB %02x: rc %d, %u bytes, sense %06x; expected %d, "
			       "%u, %06x", c[0], r, got, s, rc, actual, sense);
	return 1;
}

static int
data(void)
{
	mk_u32 sense = 0;

	if (smap_read(cd, 1, 0, 2, buf, &sense) != 2 || !sector(buf, 1, 4) ||
	    !sector(buf + 2048, 1, 8))
		return mk_fail("bot-ro: CD data, sense %06x", sense);
	if (smap_read(disk, 2, 0, 8, buf, &sense) != 8 || !sector(buf, 2, 2) ||
	    !sector(buf + 7 * 512, 2, 9))
		return mk_fail("bot-ro: disk data, sense %06x", sense);
	return mk_pass("bot-ro: a CD and a disk");
}

/* MMC commands. The lengths are what the drive has, not what the CDB allows. */
static int
drive(void)
{
	static const mk_u8 toc[10] = { 0x43, 0, 0, 0, 0, 0, 0, 0, 20 };
	static const mk_u8 config[10] = { 0x46, 0, 0, 0, 0, 0, 0, 0, 8 };
	static const mk_u8 event[10] = { 0x4A, 1, 0, 0, 0x10, 0, 0, 0, 8 };
	static const mk_u8 info[10] = { 0x51, 0, 0, 0, 0, 0, 0, 0, 34 };
	static const mk_u8 raw[12] = { 0xBE, 0, 0, 0, 0, 1, 0, 0, 1, 0x10 };

	if (!cdb(cd, toc, 10, IN, 20, 0, 20, 0))
		return 0;
	/* 18 more bytes, tracks 1 to 1, then a data track and the lead-out */
	if (buf[1] != 18 || buf[2] != 1 || buf[3] != 1 || buf[5] != 0x14 ||
	    buf[14] != 0xAA || buf[19] != 64)
		return mk_fail("bot-ro: wrong table of contents");
	if (!cdb(cd, config, 10, IN, 8, 0, 8, 0) ||
	    !cdb(cd, event, 10, IN, 8, 0, 8, 0))
		return 0;
	if (buf[2] != 4 || !(buf[5] & 2))	/* media class, media present */
		return mk_fail("bot-ro: event status %02x %02x", buf[2], buf[5]);
	if (!cdb(cd, info, 10, IN, 34, 0, 34, 0))
		return 0;
	if (buf[1] != 32 || (buf[2] & 3) != 2)	/* a finished disc */
		return mk_fail("bot-ro: disc information %02x %02x", buf[1], buf[2]);
	/* QEMU's drive does not have READ CD, but it is the one to say so */
	return cdb(cd, raw, 12, IN, 2048, -4, 0, 0x052000) &&
	       mk_pass("bot-ro: contents, configuration, events and disc information");
}

static int
refusals(void)
{
	static const mk_u8 eject[6] = { 0x1B, 0, 0, 0, 2 };
	static const mk_u8 write[10] = { 0x2A, 0, 0, 0, 0, 3, 0, 0, 1 };
	static const mk_u8 unmap[10] = { 0x42 };		/* READ SUB-CHANNEL */
	static const mk_u8 xpwrite[10] = { 0x51 };	/* READ DISC INFORMATION */
	mk_u32 bs, n;
	char id[40];

	/* past the mapper's own check */
	(void)smap_info(disk, &bs, &n, 0, 0);
	if (smap_ident(disk, id, sizeof id) != 0 || smap_arm_write(disk, n, 0, id) != 0)
		return mk_fail("bot-ro: not armed");
	if (!cdb(disk, write, 10, OUT, 512, -5, 0, 0x072700) ||
	    !cdb(disk, unmap, 10, 0, 0, -5, 0, 0x072700) ||
	    !cdb(disk, xpwrite, 10, 0, 0, -5, 0, 0x072700))
		return 0;
	(void)smap_disarm(disk);
	return cdb(cd, eject, 6, 0, 0, -5, 0, 0x072700) &&
	       mk_pass("bot-ro: writes and an eject are refused (07/27/00)");
}

static int
unbind(void)
{
	return (mk_unbind("umass", MS) && !mk_bound("umass") && !mk_bound("scsimap") &&
		!smap_ready(cd) && !smap_ready(disk) &&
		mk_pass("bot-ro: unbound")) || mk_fail("bot-ro: unbind");
}

static void
test(void)
{
	int ok = mk_wait(find, MS);		/* USB devices come later */

	mk_udi_report();
	if (!ok) {
		mk_fail("bot-ro: a logical unit is missing");
		return;
	}
	(void)(data() && drive() && refusals() && unbind());
}

/* udi_ata would only find the PC's own empty CD drive. */
MK_GROUP = { .name = "usb-bot-ro", .test = test, .use = "scsimap_cd" };
