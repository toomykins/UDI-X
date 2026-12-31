/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's two MegaRAID SAS controllers through udi_megasas. The disk in ID 0
 * goes to the ordinary SCSI disk mapper, the others to the raw client in
 * xscsi.c, which shows the driver's exact answers. run.sh has the devices. */
#define UDI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_scsi.h>
#include "group.h"
#include "mk_udi.h"
#include "smap_disk.h"
#include "xscsi.h"

#define MS		5000UL
#define SECTOR		512U
#define XFER		(128U << 10)	/* the driver's largest command */

/* The SCSI IDs on each controller; the tag of a disk's pattern is 10 for the
 * SAS1078 or 20 for the SAS2108, plus ID, plus 1. */
#define ID_MAPPER	0
#define ID_RW		1	/* 4096 sectors, written */
#define ID_SLOW		2	/* 2048 sectors, 50 requests/s */
#define ID_CD		3	/* 512 blocks of 2048 bytes */
#define ID_4K		5	/* 512 blocks of 4096 bytes, written */
#define TAG(c, id)	(10 * ((c) + 1) + (id) + 1)

#define SEQ		0xFFFF	/* no sense data expected */

static mk_u8 buf[XFER + SECTOR] __attribute__((aligned(16)));
static mk_u8 many[2][XS_TAGS][SECTOR];	/* of the slow disks */
static const char *const chip[2] = { "SAS1078", "SAS2108" };
static const mk_pci_dev_t *pci[2];
static int jbod;
static unsigned long xfer = XFER;	/* the largest command here */
static int load = 32 + 64;		/* the most requests that the driver takes */
extern udi_init_t megasas_init_info, megasas_ro_init_info;

/* ---- helpers ------------------------------------------------------------- */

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

/* A sector as disk_image.py makes it, or as this test writes it. */
static void
sector(mk_u8 *p, int tag, unsigned lba, int written)
{
	unsigned i = put(p, written ? "MK-UDI-WRITE " : "MK-UDI-DISK ", (unsigned)tag);

	i += put(p + i, " LBA ", lba);
	p[i++] = '\n';
	for (; i < SECTOR; i++)
		p[i] = (mk_u8)(lba * 131 + i * 7 + (unsigned)tag * 17 + (written ? 0x5A : 0));
}

/* The first of n sectors that is not as expected, or -1. */
static int
bad_sector(const mk_u8 *p, int tag, unsigned lba, unsigned n, int written)
{
	mk_u8 want[SECTOR];
	unsigned k;

	for (k = 0; k < n; k++) {
		sector(want, tag, lba + k, written);
		if (memcmp(p + SECTOR * k, want, SECTOR) != 0)
			return (int)(lba + k);
	}
	return -1;
}

static int
unit(int c, int id, int lun)
{
	char name[24];
	unsigned n;

	n = put((mk_u8 *)name, "MKGEN", (unsigned)c + 1);
	n += put((mk_u8 *)name + n, jbod || id == ID_CD ? "-pd" : "-ld", (unsigned)id);
	n += put((mk_u8 *)name + n, ".", (unsigned)lun);
	name[n] = 0;
	return xs_find(name);
}

static int
await(int u, int tag, struct xs_result *r, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;

	while (!xs_done(u, tag, r)) {
		if (mk_ticks > end)
			return mk_fail("megasas: no answer to request %d of unit %d", tag, u);
		mk_udi_run(1);
	}
	return 1;
}

static int
request(int u, const mk_u8 *cdb, unsigned clen, int dir, unsigned long len, struct xs_result *r)
{
	return (xs_start(u, 0, cdb, clen, dir, buf, len, 0) == 0 ||
		mk_fail("megasas: unit %d is gone", u)) && await(u, 0, r, MS);
}

/* A READ or WRITE CDB of clen bytes; returns clen. */
static unsigned
rw_cdb(mk_u8 *c, unsigned clen, int write, mk_u32 lba, mk_u32 count, int fua)
{
	unsigned at = clen == 16 ? 6 : 2, n = clen == 10 ? 7 : clen == 12 ? 6 : 10, k;

	memset(c, 0, 16);
	c[0] = (mk_u8)((clen == 6 ? 0x08 : clen == 10 ? 0x28 : clen == 12 ? 0xA8 : 0x88) +
		       (write ? 2 : 0));
	if (clen == 6) {
		c[1] = (mk_u8)(lba >> 16);
		c[2] = (mk_u8)(lba >> 8);
		c[3] = (mk_u8)lba;
		c[4] = (mk_u8)count;	/* 256 is 0 */
		return clen;
	}
	c[1] = fua ? 0x08 : 0;
	for (k = 0; k < 4; k++)
		c[at + k] = (mk_u8)(lba >> (24 - 8 * k));
	if (clen == 10) {
		c[n] = (mk_u8)(count >> 8);
		c[n + 1] = (mk_u8)count;
	} else {
		for (k = 0; k < 4; k++)
			c[n + k] = (mk_u8)(count >> (24 - 8 * k));
	}
	return clen;
}

/* Read or write count blocks of bs bytes and check the data. */
static int
transfer(int u, int tag, unsigned bs, unsigned clen, int write, mk_u32 lba, mk_u32 count,
	 int fua, int written)
{
	struct xs_result r;
	unsigned per = bs / SECTOR, k;
	mk_u8 c[16];
	int bad = -1;

	rw_cdb(c, clen, write, lba, count, fua);
	if (write)
		for (k = 0; k < count * per; k++)
			sector(buf + SECTOR * k, tag, lba * per + k, 1);
	else
		memset(buf, 0xEE, sizeof buf);
	if (!request(u, c, clen, write ? 2 : 1, count * bs, &r))
		return 0;
	if (r.status == 0 && !write)
		bad = bad_sector(buf, tag, lba * per, count * per, written);
	if (r.status || bad >= 0 || r.actual != count * bs)
		return mk_fail("megasas %s(%u) disk %d LBA %u+%u: status %x/%x, sense %x/%x/%x, "
			       "%lu bytes, bad sector %d", write ? "WRITE" : "READ", clen, tag, lba,
			       count, r.status, r.scsi_status, r.sense[2], r.sense[12],
			       r.sense[13], r.actual, bad);
	return 1;
}

static int
read_all(int u, int tag, unsigned bs, unsigned blocks)
{
	unsigned max = xfer / bs, lba, n, k = 0;

	for (lba = 0; lba < blocks; lba += n, k++) {
		n = k % 3 == 0 ? max : 1 + k * 37 % max;
		if (n > blocks - lba)
			n = blocks - lba;
		if (!transfer(u, tag, bs, k & 1 ? 12 : 10, 0, lba, n, 0, 0))
			return 0;
	}
	return 1;
}

/* n reads of one sector each on the slow disk: scattered over it */
static mk_u32
slow_lba(int k)
{
	return (mk_u32)(k * 613 + 5) % 2048;
}

static int
slow_start(int c, int from, int n, unsigned timeout)
{
	int u = unit(c, ID_SLOW, 0);
	mk_u8 cdb[16];
	int k;

	for (k = from; k < from + n; k++) {
		memset(many[c][k], 0xEE, SECTOR);
		rw_cdb(cdb, 10, 0, slow_lba(k), 1, 0);
		if (xs_start(u, k, cdb, 10, 1, many[c][k], SECTOR, timeout) != 0)
			return mk_fail("megasas: request %d not sent", k);
	}
	return 1;
}

/* Await requests from .. from + n - 1. Each must succeed with the right data
 * or have the status other. Returns how many had that, or -1. */
static int
slow_finish(int c, int from, int n, unsigned other)
{
	int u = unit(c, ID_SLOW, 0), tag = TAG(c, ID_SLOW), k, others = 0;
	struct xs_result r;

	for (k = from; k < from + n; k++) {
		if (!await(u, k, &r, 4 * MS))
			return -1;
		if (other && r.status == other) {
			others++;
		} else if (r.status || bad_sector(many[c][k], tag, slow_lba(k), 1, 0) >= 0) {
			many[c][k][31] = 0;
			(void)mk_fail("megasas disk %d request %d, LBA %u: status %x/%x, "
				      "data %02x \"%s\"", tag, k, slow_lba(k), r.status,
				      r.scsi_status, many[c][k][0],
				      (char *)many[c][k]);
			return -1;
		}
	}
	return others;
}

static volatile mk_u32 *
registers(int c)
{
	mk_pci_write(pci[c]->bdf, 4, 2, mk_pci_read(pci[c]->bdf, 4, 2) | 2);
	return mk_mmio_map(pci[c]->bar[c].base, 0x1000);
}

/* ---- the checks ------------------------------------------------------------- */

static int
inventory(int c)
{
	static const int ids[] = { ID_RW, ID_SLOW, ID_CD, ID_4K };
	unsigned k;

	for (k = 0; k < 4; k++)
		if (unit(c, ids[k], 0) < 0)
			return mk_fail("megasas %s: no device with ID %d", chip[c], ids[k]);
	return mk_pass("megasas %s at %x: disks with 512 and 4096-byte blocks and a CD drive",
		       chip[c], pci[c]->bdf);
}

/* The ordinary disk mapper: identity, every block, the end. */
static int
mapper(int c)
{
	mk_u32 u, bs, lo, hi, flags, sense, lba;
	int tag = TAG(c, ID_MAPPER), n, r, bad;
	char ident[40], want[] = "UDI-X MKLSI1 1.0";

	want[11] = (char)('1' + c);
	for (u = 0; u < smap_units(); u++)
		if (smap_ident(u, ident, sizeof ident) == 0 && udi_strcmp(ident, want) == 0)
			break;
	if (u == smap_units() || !smap_ready(u) || smap_info(u, &bs, &lo, &hi, &flags) != 0 ||
	    bs != SECTOR || lo != 2048 || hi)
		return mk_fail("megasas %s: the mapper has no \"%s\"", chip[c], want);
	for (lba = 0; lba < lo; lba += (mk_u32)n) {
		n = (int)(1 + lba * 37 % 128);
		if ((mk_u32)n > lo - lba)
			n = (int)(lo - lba);
		memset(buf, 0xEE, sizeof buf);
		r = smap_read(u, lba, 0, (mk_u32)n, buf, &sense);
		bad = bad_sector(buf, tag, lba, (unsigned)n, 0);
		if (r != n || bad >= 0)
			return mk_fail("megasas %s mapper read %u+%d: rc %d, bad sector %d",
				       chip[c], lba, n, r, bad);
	}
	return mk_pass("megasas %s \"%s\": all %u blocks through the disk mapper", chip[c],
		       ident, lo);
}

static int
reads(int c)
{
	int rw = unit(c, ID_RW, 0), t = TAG(c, ID_RW);

	return read_all(rw, t, 512, 4096) &&
	       read_all(unit(c, ID_4K, 0), TAG(c, ID_4K), 4096, 512) &&
	       read_all(unit(c, ID_CD, 0), TAG(c, ID_CD), 2048, 512) &&
	       transfer(rw, t, 512, 6, 0, 1234, 1, 0, 0) &&
	       transfer(rw, t, 512, 6, 0, 3840, xfer == XFER ? 256 : 128, 0, 0) &&
	       transfer(rw, t, 512, 16, 0, 4095, 1, 0, 0) &&
	       transfer(rw, t, 512, 10, 0, 77, 19, 1, 0) &&
	       mk_pass("megasas %s: every block of 3 devices, READ(6) to READ(16), FUA", chip[c]);
}

/* check_writes.py knows these ranges */
static int
writes(int c)
{
	static const mk_u8 sync[10] = { 0x35 };
	static const struct { mk_u16 clen, lba, count, fua, id; } w[] = {
		{ 6, 100, 3, 0, ID_RW }, { 10, 256, 256, 0, ID_RW }, { 12, 1000, 1, 0, ID_RW },
		{ 16, 2001, 77, 0, ID_RW }, { 10, 3000, 9, 1, ID_RW }, { 6, 3500, 256, 0, ID_RW },
		{ 10, 4095, 1, 0, ID_RW }, { 10, 10, 1, 0, ID_4K }, { 16, 100, 32, 0, ID_4K }
	};
	struct xs_result r;
	unsigned pass, k;

	for (pass = 0; pass < 2; pass++)	/* write all, then read all */
		for (k = 0; k < sizeof w / sizeof w[0]; k++)
			if (!transfer(unit(c, w[k].id, 0), TAG(c, w[k].id),
				      w[k].id == ID_4K ? 4096 : 512, pass ? 10 : w[k].clen, !pass,
				      w[k].lba, w[k].count, pass ? 0 : w[k].fua, 1))
				return 0;
	/* and what is next to one of them */
	if (!transfer(unit(c, ID_RW, 0), TAG(c, ID_RW), 512, 10, 0, 512, 128, 0, 0) ||
	    !transfer(unit(c, ID_RW, 0), TAG(c, ID_RW), 512, 10, 0, 128, 128, 0, 0))
		return 0;
	if (!request(unit(c, ID_RW, 0), sync, 10, 0, 0, &r) || r.status)
		return mk_fail("megasas %s: SYNCHRONIZE CACHE: %x/%x", chip[c], r.status,
			       r.scsi_status);
	return mk_pass("megasas %s: 9 writes of 512 bytes to 128 KiB read back", chip[c]);
}

/* One failing request: status, and key/ASC/ASCQ of the sense data. */
static int
fails(int u, const char *what, const mk_u8 *cdb, unsigned clen, unsigned long len,
      unsigned status, unsigned key, unsigned asc)
{
	struct xs_result r;
	unsigned long i;

	memset(buf, 0xEE, sizeof buf);
	if (!request(u, cdb, clen, len ? 1 : 0, len, &r))
		return 0;
	for (i = 0; i < len && buf[i] == 0xEE; i++)
		;
	if (r.status != status || i < len ||
	    (key != SEQ && (r.scsi_status != 2 || r.sense_len < 14 ||
			    (r.sense[2] & 0xF) != key || r.sense[12] != asc)))
		return mk_fail("megasas %s: status %x/%x, %u sense bytes %x/%x, data byte %lu",
			       what, r.status, r.scsi_status, r.sense_len, r.sense[2],
			       r.sense[12], i);
	return 1;
}

static int
errors(int c)
{
	const unsigned chk = UDI_SCSI_STAT_NONZERO_STATUS_BYTE;
	static const mk_u8 unknown[6] = { 0x02 };
	mk_u8 past[16], fua[16], cross[16], two[16], big[16];
	int u = unit(c, ID_RW, 0);

	rw_cdb(past, 10, 0, 4096, 1, 0);
	rw_cdb(fua, 10, 0, 4096, 1, 1);
	rw_cdb(cross, 16, 0, 4090, 7, 0);
	rw_cdb(two, 10, 0, 7, 2, 0);
	rw_cdb(big, 10, 0, 0, XFER / SECTOR + 1, 0);
	return fails(u, "read past the end", past, 10, 512, chk, 5, 0x21) &&
	       fails(u, "FUA read past the end", fua, 10, 512, chk, 5, 0x21) &&
	       fails(u, "read across the end", cross, 16, 7 * 512, chk, 5, 0x21) &&
	       fails(u, "unknown command", unknown, 6, 0, chk, 5, 0x20) &&
	       fails(u, "2-block read with a 1-block buffer", two, 10, 512, chk, 5, 0x24) &&
	       fails(u, "2-block read with a 3-block buffer", two, 10, 1536, chk, 5, 0x24) &&
	       fails(u, "read without a buffer", two, 10, 0, chk, 5, 0x24) &&
	       fails(u, "short CDB", past, 6, 512, chk, 5, 0x24) &&
	       fails(u, "read of 128.5 KiB", big, 10, XFER + SECTOR, UDI_STAT_NOT_SUPPORTED,
		     SEQ, 0) &&
	       transfer(u, TAG(c, ID_RW), 512, 10, 0, 7, 2, 0, 0) &&
	       mk_pass("megasas %s: 9 bad requests refused with the right sense data", chip[c]);
}

/* The limit of the firmware's scatter list: 16 pages, see run.sh. */
static int
limit(int c)
{
	mk_u8 cdb[16];
	int u = unit(c, ID_RW, 0);

	rw_cdb(cdb, 10, 0, 0, xfer / SECTOR + 1, 0);
	return fails(u, "read of 64.5 KiB", cdb, 10, xfer + SECTOR, UDI_STAT_NOT_SUPPORTED,
		     SEQ, 0) &&
	       transfer(u, TAG(c, ID_RW), 512, 10, 0, 0, xfer / SECTOR, 0, 0) &&
	       mk_pass("megasas %s: 64 KiB in one command, no more", chip[c]);
}

/* A driver that may not write refuses whatever could, before the controller
 * sees it, and says so in the mode parameters. */
static int
read_only(int c)
{
	static const mk_u8 ops[] = {
		0x04, 0x0A, 0x15, 0x1B, 0x2A, 0x2E, 0x3B, 0x3F, 0x41, 0x42, 0x53, 0x55, 0x5F,
		0x7F, 0x83, 0x85, 0x89, 0x8A, 0x8E, 0x93, 0x9F, 0xAA, 0xAE, 0xC0
	};
	static const mk_u8 sync[10] = { 0x35 }, sense6[6] = { 0x1A, 0, 0x3F, 0, 0xFF },
			   sense10[10] = { 0x5A, 0, 0x3F, 0, 0, 0, 0, 0, 0xFF };
	struct xs_result r;
	mk_u8 cdb[16];
	unsigned k, out;
	int u = unit(c, ID_RW, 0);

	memset(buf, 0x77, sizeof buf);
	for (k = 0; k < 2 * sizeof ops; k++) {
		out = k & 1 ? SECTOR : 0;
		memset(cdb, 0, sizeof cdb);
		cdb[0] = ops[k / 2];
		/* one block, where the operation has its count there */
		cdb[cdb[0] == 0x0A ? 4 : cdb[0] >> 5 == 4 ? 13 : cdb[0] >> 5 == 5 ? 9 : 8] = 1;
		if (!request(u, cdb, 16, out ? 2 : 0, out, &r))
			return 0;
		if (r.status != UDI_SCSI_STAT_NONZERO_STATUS_BYTE || r.scsi_status != 2 ||
		    r.sense_len < 14 || (r.sense[2] & 0xF) != 7 || r.sense[12] != 0x27)
			return mk_fail("megasas %s: command %x with %u bytes not refused: %x/%x, "
				       "sense %x/%x", chip[c], cdb[0], out, r.status,
				       r.scsi_status, r.sense[2], r.sense[12]);
	}
	/* even a harmless operation takes no data */
	memset(cdb, 0, sizeof cdb);
	if (!request(u, cdb, 6, 2, SECTOR, &r) || r.sense[12] != 0x27)
		return mk_fail("megasas %s: data-out not refused", chip[c]);
	memset(buf, 0, 256);
	if (!request(u, sense6, 6, 1, 255, &r) || r.status || !(buf[2] & 0x80))
		return mk_fail("megasas %s: MODE SENSE(6): %x, %x", chip[c], r.status, buf[2]);
	memset(buf, 0, 256);
	if (!request(u, sense10, 10, 1, 255, &r) || r.status || !(buf[3] & 0x80))
		return mk_fail("megasas %s: MODE SENSE(10): %x, %x", chip[c], r.status, buf[3]);
	if (!request(u, sync, 10, 0, 0, &r) || r.status)
		return mk_fail("megasas %s: SYNCHRONIZE CACHE: %x", chip[c], r.status);
	return mk_pass("megasas %s: read-only, %u writing commands refused", chip[c],
		       (unsigned)sizeof ops);
}

/* More requests than the driver takes: slots on the controller, 64 waiting. */
static int
queue(int c, int slots)
{
	int refused;

	if (!slow_start(c, 0, XS_TAGS, 0))
		return 0;
	refused = slow_finish(c, 0, XS_TAGS, UDI_STAT_RESOURCE_UNAVAIL);
	if (refused < 0)
		return 0;
	if (refused != XS_TAGS - slots - 64)
		return mk_fail("megasas %s: %d of %d requests refused, not %d", chip[c], refused,
			       XS_TAGS, XS_TAGS - slots - 64);
	return mk_pass("megasas %s: %d requests at once right, %d more refused", chip[c],
		       slots + 64, refused);
}

/* The disk serves 50 requests/s. A short timeout behind others must expire.
 * The disk keeps the host's time: if a busy host stops the guest for long, the
 * requests are done before the guest's clock gets there. Then try again. */
static int
timeouts(int c)
{
	int late = 0, k;

	for (k = 0; k < 6 && late != 5; k++) {
		if (!slow_start(c, 0, 20, 0) || !slow_start(c, 20, 5, 100) ||
		    slow_finish(c, 0, 20, 0) != 0)
			return 0;
		late = slow_finish(c, 20, 5, UDI_STAT_TIMEOUT);
		if (late < 0)
			return 0;
	}
	if (late != 5)
		return mk_fail("megasas %s: %d of 5 requests timed out", chip[c], late);
	if (!slow_start(c, 0, 1, 0) || slow_finish(c, 0, 1, 0) != 0)
		return 0;
	return mk_pass("megasas %s: 5 late requests aborted, the other 20 right", chip[c]);
}

static int
control(int c)
{
	int u = unit(c, ID_SLOW, 0), n, st;
	mk_u64 end = mk_ticks + 2 * MS;

	if (!slow_start(c, 0, load, 0))
		return 0;
	mk_udi_run(20);
	if (xs_ctl(u, UDI_SCSI_CTL_ABORT_TASK_SET) != 0)
		return mk_fail("megasas: control request not sent");
	while ((st = xs_ctl_done(u)) == -1 && mk_ticks < end)
		mk_udi_run(1);
	if (st != 0 || xs_pending(u) != 0)
		return mk_fail("megasas %s: ABORT TASK SET: status %x, %d left", chip[c], st,
			       xs_pending(u));
	n = slow_finish(c, 0, load, UDI_SCSI_STAT_HD_ABORTED);
	if (n < 0)
		return 0;
	if (n < 8)
		return mk_fail("megasas %s: ABORT TASK SET ended %d of %d", chip[c], n, load);
	if (xs_ctl(u, UDI_SCSI_CTL_LUN_RESET) != 0)
		return mk_fail("megasas: control request not sent");
	while ((st = xs_ctl_done(u)) == -1 && mk_ticks < end)
		mk_udi_run(1);
	if (st != UDI_STAT_NOT_SUPPORTED || !slow_start(c, 0, 1, 0) ||
	    slow_finish(c, 0, 1, 0) != 0)
		return mk_fail("megasas %s: LUN RESET: status %x", chip[c], st);
	return mk_pass("megasas %s: ABORT TASK SET ended all of %d requests", chip[c], load);
}

/* With INTx off in the PCI command register, the driver's tick finds the
 * replies. The two controllers share a line. */
static int
interrupts(int c)
{
	mk_u32 cmd = mk_pci_read(pci[c]->bdf, 4, 2);
	mk_u64 before = mk_irq_count(pci[c]->irq), n;
	int u = unit(c, ID_RW, 0), k, ok = 1;

	for (k = 0; ok && k < 20; k++)
		ok = transfer(u, TAG(c, ID_RW), 512, 10, 0, 20 + (mk_u32)k, 1, 0, 0);
	n = mk_irq_count(pci[c]->irq) - before;
	if (!ok)
		return 0;
	if (n < 20)
		return mk_fail("megasas %s: %lu interrupts for 20 reads", chip[c], n);
	mk_pci_write(pci[c]->bdf, 4, 2, cmd | 0x400);
	before = mk_irq_count(pci[c]->irq);
	for (k = 0; ok && k < 5; k++)
		ok = transfer(u, TAG(c, ID_RW), 512, 10, 0, 40 + (mk_u32)k, 1, 0, 0);
	before = mk_irq_count(pci[c]->irq) - before;
	mk_pci_write(pci[c]->bdf, 4, 2, cmd);
	mk_udi_run(20);
	if (!ok)
		return 0;
	if (before != 0)
		return mk_fail("megasas %s: %lu interrupts with INTx off", chip[c], before);
	return transfer(u, TAG(c, ID_RW), 512, 10, 0, 50, 1, 0, 0) &&
	       mk_pass("megasas %s: %lu interrupts for 20 reads; reads work without INTx too",
		       chip[c], n);
}

/* Unbind both, one after the other, with requests at each of them. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	int round, c, u, gone, was[2];
	mk_u32 state;

	for (round = 0; round < 2; round++) {
		for (c = 0; c < 2; c++) {
			u = unit(c, ID_SLOW, 0);
			was[c] = u >= 0;
			if (was[c] && !slow_start(c, 0, load, 0))
				return 0;
		}
		mk_udi_run(20);
		if (!mk_unbind("udi_megasas", 2 * MS))
			return mk_fail("megasas unbind did not finish");
		for (c = 0, gone = -1; c < 2; c++)
			if (was[c] && unit(c, ID_SLOW, 0) < 0)
				gone = c;
		if (gone < 0 || unit(gone, ID_RW, 0) >= 0)
			return mk_fail("megasas unbind: units left");
		state = registers(gone)[0xB0 / 4] >> 28;
		if (state != 0xB)
			return mk_fail("megasas %s unbound: firmware state %x", chip[gone], state);
		mk_pass("megasas %s unbound with %d requests; the firmware is READY again",
			chip[gone], load);
		if (round == 0 && slow_finish(!gone, 0, load, 0) != 0)
			return mk_fail("megasas %s disturbed by the other's unbind", chip[!gone]);
	}
	if (mk_bound("udi_megasas") || mk_bound("xscsi") || mk_bound("scsimap") ||
	    mk_udi_heap_used() + 2 * 300 * 1024UL > heap)
		return mk_fail("megasas unbind: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("megasas: both unbound, heap %lu -> %lu bytes", heap, mk_udi_heap_used());
}

/* ---- variants ------------------------------------------------------------------ */

/* The firmware restarts, then faults, with requests on the controller. */
static int
restart(int c)
{
	if (!slow_start(c, 0, 40, 0))
		return 0;
	mk_udi_run(20);
	registers(c)[0x34 / 4] = 0xFFFFFFFF;	/* on QEMU a firmware reset */
	return slow_finish(c, 0, 40, 0) == 0 &&
	       read_all(unit(c, ID_RW, 0), TAG(c, ID_RW), 512, 4096) &&
	       mk_pass("megasas %s: 40 requests survive a firmware restart", chip[c]);
}

static int
fault_gen2(void)
{
	if (!slow_start(1, 0, 40, 0))
		return 0;
	mk_udi_run(20);
	registers(1)[0x20 / 4] = 0x20;		/* stop the adapter */
	if (slow_finish(1, 0, 40, 0) != 0)
		return 0;
	/* those may have been finished before the driver looked */
	mk_udi_run(15000);
	return read_all(unit(1, ID_RW, 0), TAG(1, ID_RW), 512, 4096) &&
	       mk_pass("megasas SAS2108: works again after a fault and a chip reset");
}

static int
fault_gen1(void)
{
	int n;

	registers(0)[0x20 / 4] = 0x20;
	mk_udi_run(20);
	if (!slow_start(0, 0, 96, 0))
		return 0;
	n = slow_finish(0, 0, 96, UDI_STAT_HW_PROBLEM);
	if (n < 0)
		return 0;
	mk_udi_run(1500);			/* if the disk was quicker */
	if (!slow_start(0, 0, 40, 0) ||
	    slow_finish(0, 0, 40, UDI_STAT_HW_PROBLEM) != 40)
		return mk_fail("megasas SAS1078: not out of service after a fault");
	return mk_pass("megasas SAS1078: out of service after a fault, all requests answered");
}

static int
unbind_dead(void)
{
	if (!mk_unbind("udi_megasas", 2 * MS) || !mk_unbind("udi_megasas", 2 * MS) ||
	    mk_bound("udi_megasas") || mk_bound("xscsi"))
		return mk_fail("megasas unbind did not finish");
	return mk_pass("megasas: both unbound, one of them out of service");
}

/* Two SAS1078 that cannot be bound, see setup(). They must leave the SAS2108
 * and the shared line alone. */
static int
badbind(void)
{
	if (mk_bound("udi_megasas") != 1 || unit(0, ID_RW, 0) >= 0)
		return mk_fail("megasas: %d controllers bound, not 1", mk_bound("udi_megasas"));
	mk_pass("megasas: a SAS1078 with a fault and one that is gone are not bound");
	if (!inventory(1) || !reads(1) || !interrupts(1))
		return 0;
	if (!mk_unbind("udi_megasas", 2 * MS) || mk_bound("udi_megasas") || mk_bound("xscsi"))
		return mk_fail("megasas unbind did not finish");
	return mk_pass("megasas SAS2108: unbound, heap %lu bytes", mk_udi_heap_used());
}

/* A second LUN, which only pass-through frames can address. */
static int
lun(int c)
{
	int u = unit(c, 6, 3);

	return (u >= 0 || mk_fail("megasas %s: no ID 6 LUN 3", chip[c])) &&
	       read_all(u, TAG(c, 6), 512, 2048) &&
	       mk_pass("megasas %s: every block of ID 6 LUN 3", chip[c]);
}

static void
setup(void)
{
	/* scratch pad 0: a firmware fault, a device that is gone */
	static const mk_u32 state[2] = { 0xF0000001, 0xFFFFFFFF };
	mk_pci_dev_t *p;
	int n;

	/* Both builds of the driver are linked. The module table, which is
	 * constant, names one of them. */
	if (udi_strcmp(mk_variant(), "readonly") == 0)
		memcpy((void *)(mk_uptr)&megasas_init_info, &megasas_ro_init_info,
		       sizeof megasas_init_info);
	if (udi_strcmp(mk_variant(), "badbind") != 0)
		return;
	/* Let the driver take the MSI-X table, which is plain memory while
	 * MSI-X is off, for the registers. */
	for (n = 0; n < 2; n++) {
		p = (mk_pci_dev_t *)(mk_uptr)mk_pci_by_id(0x1000, 0x0060, n);
		if (!p) {
			mk_fail("megasas: controllers missing");
			return;
		}
		p->bar[0].base += 0x2000;
		p->bar[0].size = 0x1000;
		mk_pci_write(p->bdf, 4, 2, mk_pci_read(p->bdf, 4, 2) | 2);
		((volatile mk_u32 *)mk_mmio_map(p->bar[0].base, 0x1000))[0xB0 / 4] = state[n];
	}
}

static void
test(void)
{
	const char *v = mk_variant();
	int c;

	mk_udi_run(200);
	mk_udi_report();
	jbod = udi_strcmp(v, "jbod") == 0;
	pci[0] = mk_pci_by_id(0x1000, 0x0060, 0);
	pci[1] = mk_pci_by_id(0x1000, 0x0079, 0);
	if (!pci[0] || !pci[1]) {
		mk_fail("megasas: controllers missing");
		return;
	}
	if (udi_strcmp(v, "faults") == 0) {
		(void)(inventory(0) && inventory(1) && restart(0) && restart(1) &&
		       fault_gen2() && fault_gen1() && unbind_dead());
		return;
	}
	if (udi_strcmp(v, "badbind") == 0) {
		(void)badbind();
		return;
	}
	if (udi_strcmp(v, "small") == 0) {
		xfer = 64U << 10;
		load = 2 + 64;
	}
	for (c = 0; c < 2; c++) {
		if (!inventory(c) || !mapper(c) || !reads(c))
			return;
		if (udi_strcmp(v, "small") == 0) {
			if (!limit(c) || !queue(c, 2))
				return;
			continue;
		}
		if (udi_strcmp(v, "readonly") == 0) {
			if (!read_only(c) || !reads(c))
				return;
			continue;
		}
		if (jbod && !lun(c))
			return;
		if (!writes(c) || !errors(c) || !queue(c, 32) || !timeouts(c) || !control(c) ||
		    !interrupts(c))
			return;
	}
	(void)unbind();
}

MK_GROUP = { .name = "megasas", .setup = setup, .test = test };
