/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's lsi53c895a and lsi53c810 with disks and a CD, through udi_lsi53c8xx.
 * The SCSI disk mapper drives all but one of them. The client in rawmap.c has
 * the last one, a slow disk, for timeouts, aborts and full queues. drive.py
 * looks at the images. */
#define UDI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#define UDI_PHYSIO_VERSION	0x101
#define SCSIMAP_PASSTHRU
#include <udi.h>
#include <udi_physio.h>
#include <udi_scsi.h>
#include "group.h"
#include "mk_udi.h"
#include "smap_disk.h"
#include "rawmap.h"

#define BLOCKS	2048U			/* of 512 bytes, on each image */
#define BLOCK	512U
#define CHUNK	(SMAP_MAX_XFER / BLOCK)
#define MS	30000UL
#define UA_RESET	0x062900U	/* UNIT ATTENTION, reset */

/* The tag of a disk's image is its target ID. */
enum { A, B, CD, LOCKED, UNPLUG, DISKS };
static const struct {
	const char *name;
	unsigned tag, size;
} disk[DISKS] = {
	{ "DISK-A", 0, 512 }, { "DISK-B", 1, 512 }, { "CDROM", 2, 2048 },
	{ "LOCKED", 3, 512 }, { "UNPLUG", 6, 512 }
};
static unsigned unit[DISKS];
static mk_u8 buf[DISKS][SMAP_MAX_XFER];
static mk_u8 raw_buf[RAW_SLOTS][RAW_MAX];

/* ---- the disk mapper's units ------------------------------------------- */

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

/* Is p block lba of an image as the host made it? */
static int
original(const mk_u8 *p, unsigned tag, mk_u32 lba)
{
	mk_u8 want[BLOCK];
	unsigned i;

	i = put(want, "MK-UDI-DISK ", tag);
	i += put(want + i, " LBA ", lba);
	want[i++] = '\n';
	for (; i < BLOCK; i++)
		want[i] = (mk_u8)(lba * 131 + i * 7 + tag * 17);
	return memcmp(p, want, BLOCK) == 0;
}

/* The unit called name, or -1. */
static int
unit_of(const char *name)
{
	char ident[40], want[40];
	unsigned u, n = 0;

	n = put((mk_u8 *)want, "UDI-X ", 0) - 1;
	while (*name)
		want[n++] = *name++;
	memcpy(want + n, " 1.0", 5);
	for (u = 0; u < smap_units(); u++)
		if (smap_ready(u) && smap_ident(u, ident, sizeof ident) == 0 &&
		    memcmp(ident, want, n + 5) == 0)
			return (int)u;
	return -1;
}

static int
all_there(void)
{
	int d, u;

	for (d = 0; d < DISKS; d++) {
		if ((u = unit_of(disk[d].name)) < 0)
			return 0;
		unit[d] = (unsigned)u;
	}
	return raw_bound();
}

static int
finish(int d, mk_u32 *sense)
{
	mk_u64 until = mk_ticks + MS;
	int r;

	while ((r = smap_poll(unit[d], sense)) == -7 && mk_ticks < until)
		mk_udi_run(1);
	return r;
}

static int
units(void)
{
	mk_u32 size, lo, hi, flags;
	int d;

	if (!mk_wait(all_there, MS))
		return mk_fail("lsi53c8xx: %u units, raw disk %d", smap_units(), raw_bound());
	mk_udi_run(100);		/* for an unexpected one */
	if (smap_units() != DISKS)
		return mk_fail("lsi53c8xx: %u units instead of %d", smap_units(), DISKS);
	for (d = 0; d < DISKS; d++)
		if (smap_info(unit[d], &size, &lo, &hi, &flags) != 0 ||
		    size != disk[d].size || lo != BLOCKS * BLOCK / size || hi != 0 ||
		    !(flags & SMAP_REMOVABLE) != (d != CD))
			return mk_fail("lsi53c8xx %s: %u blocks of %u bytes, flags %x",
				       disk[d].name, lo, size, flags);
	return mk_pass("lsi53c8xx: four disks, a CD and the raw disk, names and sizes");
}

/* Check n image blocks from lba in the disk's buffer. */
static int
compare(int d, mk_u32 lba, unsigned n)
{
	unsigned i;

	for (i = 0; i < n; i++)
		if (!original(buf[d] + i * BLOCK, disk[d].tag, lba + i))
			return mk_fail("lsi53c8xx %s: block %u differs", disk[d].name, lba + i);
	return 1;
}

/* The whole disk, in transfers of many sizes. */
static int
contents(int d)
{
	const unsigned per = disk[d].size / BLOCK;
	mk_u32 lba, sense = 0;
	unsigned n, k = 0;
	int r;

	for (lba = 0; lba < BLOCKS; lba += n, k++) {
		n = k % 3 == 0 ? CHUNK : per * (1 + k * 37 % (CHUNK / per));
		if (n > BLOCKS - lba)
			n = BLOCKS - lba;
		memset(buf[d], 0xEE, sizeof buf[d]);
		r = smap_read(unit[d], lba / per, 0, n / per, buf[d], &sense);
		if (r != (int)(n / per))
			return mk_fail("lsi53c8xx %s: read %u+%u: rc %d, sense %06x",
				       disk[d].name, lba, n, r, sense);
		if (!compare(d, lba, n))
			return 0;
	}
	return mk_pass("lsi53c8xx %s: all %u bytes in %u reads", disk[d].name,
		       BLOCKS * BLOCK, k);
}

/* All targets have a command at the same time, each with other data. */
static int
together(void)
{
	static const mk_u8 order[] = { LOCKED, B, CD, A, UNPLUG };
	mk_u32 sense = 0, lba;
	unsigned round, i, per, n = 0;
	int d, r;

	for (round = 0; round < 40; round++) {
		for (i = 0; i < DISKS; i++) {
			d = order[(i + round) % DISKS];
			per = disk[d].size / BLOCK;
			lba = (round * 193 + (unsigned)d * 71) % (BLOCKS - 64) / 4 * 4;
			memset(buf[d], 0xEE, 64 * BLOCK);
			r = smap_start(unit[d], SMAP_OP_READ, lba / per, 0, 64 / per, buf[d]);
			if (r != 0)
				return mk_fail("lsi53c8xx %s: start: rc %d", disk[d].name, r);
		}
		for (d = 0; d < DISKS; d++) {
			per = disk[d].size / BLOCK;
			lba = (round * 193 + (unsigned)d * 71) % (BLOCKS - 64) / 4 * 4;
			r = finish(d, &sense);
			if (r != (int)(64 / per))
				return mk_fail("lsi53c8xx %s: rc %d, sense %06x",
					       disk[d].name, r, sense);
			if (!compare(d, lba, 64))
				return 0;
			n++;
		}
	}
	return mk_pass("lsi53c8xx: %u reads from five targets at once", n);
}

/* Both disks are written at once, 64 KiB at a time, and read back. */
#define WRITE_AT	300U
#define WRITE_CHUNKS	4U
#define SEED(d)		(11U * ((unsigned)(d) + 1))

static int
writes(void)
{
	mk_u32 sense = 0, i, c;
	unsigned pass;
	int d, r;

	for (d = A; d <= B; d++) {
		r = smap_write(unit[d], 0, 0, 1, buf[d], &sense);
		if (r != -5)
			return mk_fail("lsi53c8xx: write before arming: rc %d", r);
		r = smap_arm_write(unit[d], BLOCKS, 0, d == A ? "UDI-X DISK-A 1.0" :
				   "UDI-X DISK-B 1.0");
		if (r != 0)
			return mk_fail("lsi53c8xx: arming: rc %d", r);
	}
	for (pass = 0; pass < 2; pass++)
		for (c = 0; c < WRITE_CHUNKS; c++) {
			for (d = A; d <= B; d++) {
				for (i = 0; i < SMAP_MAX_XFER; i++)
					buf[d][i] = pass ? 0xEE :
						mk_pattern(SEED(d), c * SMAP_MAX_XFER + i);
				r = smap_start(unit[d], pass ? SMAP_OP_READ : SMAP_OP_WRITE,
					       WRITE_AT + c * CHUNK, 0, CHUNK, buf[d]);
				if (r != 0)
					return mk_fail("lsi53c8xx: write: rc %d", r);
			}
			for (d = A; d <= B; d++) {
				r = finish(d, &sense);
				if (r != (int)CHUNK)
					return mk_fail("lsi53c8xx %s: %s: rc %d, sense %06x",
						       disk[d].name, pass ? "read" : "write",
						       r, sense);
				for (i = 0; pass && i < SMAP_MAX_XFER; i++)
					if (buf[d][i] != mk_pattern(SEED(d),
								    c * SMAP_MAX_XFER + i))
						return mk_fail("lsi53c8xx %s: byte %u of "
							       "chunk %u", disk[d].name, i, c);
			}
		}
	for (d = A; d <= B; d++)
		if ((r = smap_flush(unit[d], &sense)) != 0)
			return mk_fail("lsi53c8xx: flush: rc %d, sense %06x", r, sense);
	if (!mk_host("written 0 300+512=11", 0, 0) || !mk_host("written 1 300+512=22", 0, 0))
		return 0;
	return mk_pass("lsi53c8xx: 256 KiB written to each of two disks and read back");
}

/* With INTx off in the PCI command register, the driver's timer has to notice. */
static int
no_interrupt(void)
{
	const mk_pci_dev_t *dev = mk_pci_by_id(0x1000, mk_variant()[0] == 'c' ? 0x0001 : 0x0012, 0);
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2), sense = 0;
	unsigned long irqs = mk_irq_count(dev->irq);
	int r;

	mk_pci_write(dev->bdf, 4, 2, cmd | 0x400);
	memset(buf[LOCKED], 0xEE, 64 * BLOCK);
	r = smap_read(unit[LOCKED], 640, 0, 64, buf[LOCKED], &sense);
	irqs = mk_irq_count(dev->irq) - irqs;
	mk_pci_write(dev->bdf, 4, 2, cmd);
	if (r != 64 || irqs != 0)
		return mk_fail("lsi53c8xx without INTx: rc %d, %lu interrupts", r, irqs);
	return compare(LOCKED, 640, 64) &&
	       mk_pass("lsi53c8xx: a read finishes without interrupts, by the timer");
}

/* Sense data from the device for what the mapper would not even send. */
static int
errors(void)
{
	mk_u8 past[10] = { 0x28, 0, 0, 0, BLOCKS >> 8, 0, 0, 0, 1 };
	mk_u8 write[10] = { 0x2A, 0, 0, 0, 0, 7, 0, 0, 1 };
	mk_u32 got = 0, sense = 0;
	int r;

	r = smap_cdb(unit[LOCKED], past, 10, 1, buf[LOCKED], BLOCK, &got, &sense);
	if (r != -4 || sense != 0x052100)
		return mk_fail("lsi53c8xx: read past the end: rc %d, sense %06x", r, sense);
	r = smap_arm_write(unit[LOCKED], BLOCKS, 0, "UDI-X LOCKED 1.0");
	if (r == 0)
		r = smap_cdb(unit[LOCKED], write, 10, 2, buf[LOCKED], BLOCK, &got, &sense);
	if (r >= 0 || sense != 0x072700)
		return mk_fail("lsi53c8xx: write to a locked disk: rc %d, sense %06x", r, sense);
	smap_disarm(unit[LOCKED]);
	r = smap_read(unit[LOCKED], 7, 0, 1, buf[LOCKED], &sense);
	if (r != 1 || !original(buf[LOCKED], 3, 7))
		return mk_fail("lsi53c8xx: read after the errors: rc %d", r);
	return mk_pass("lsi53c8xx: sense data for a bad address and a locked disk");
}

/* ---- the raw disk ------------------------------------------------------ */

static void
raw_cdb(int i, unsigned op, unsigned lba, unsigned blocks, unsigned len, int out,
	unsigned ms)
{
	raw_cmd_t *c = &raw_cmd[i];

	memset(c->cdb, 0, sizeof c->cdb);
	c->cdb[0] = (mk_u8)op;
	c->cdb_len = op < 0x20 ? 6 : 10;
	if (op >= 0x20) {
		c->cdb[4] = (mk_u8)(lba >> 8);
		c->cdb[5] = (mk_u8)lba;
		c->cdb[7] = (mk_u8)(blocks >> 8);
		c->cdb[8] = (mk_u8)blocks;
	} else
		c->cdb[4] = (mk_u8)len;
	c->data = raw_buf[i];
	c->len = len;
	c->out = (unsigned)out;
	c->timeout = ms;
	if (!out)
		memset(raw_buf[i], 0xEE, len);
}

static int waiting_for;
static int raw_done(void) { return raw_cmd[waiting_for].done; }
static int ctl_done(void) { return raw_ctl_done() != -1; }

static int
raw_wait(int i)
{
	waiting_for = i;
	return mk_wait(raw_done, MS) || mk_fail("lsi53c8xx: raw command %d never ends", i);
}

/* Command i ends with this status. */
static int
raw_ends(int i, const char *what, unsigned status, unsigned sense)
{
	raw_cmd_t *c = &raw_cmd[i];

	if (!raw_wait(i))
		return 0;
	if (c->status != status || c->sense != sense)
		return mk_fail("lsi53c8xx %s: status %x (%02x), sense %06x instead of %x, %06x",
			       what, c->status, c->scsi_status, c->sense, status, sense);
	return 1;
}

static int
raw_read(int i, unsigned lba, unsigned blocks, unsigned ms)
{
	raw_cdb(i, 0x28, lba, blocks, blocks * BLOCK, 0, ms);
	return raw_send(i) == 0 || mk_fail("lsi53c8xx: cannot send command %d", i);
}

static int
raw_read_ok(int i, const char *what, unsigned lba, unsigned blocks)
{
	unsigned k;

	if (!raw_ends(i, what, UDI_OK, 0))
		return 0;
	if (raw_cmd[i].actual != blocks * BLOCK)
		return mk_fail("lsi53c8xx %s: %u bytes", what, raw_cmd[i].actual);
	for (k = 0; k < blocks; k++)
		if (!original(raw_buf[i] + k * BLOCK, 5, lba + k))
			return mk_fail("lsi53c8xx %s: block %u differs", what, lba + k);
	return 1;
}

/* TEST UNIT READY: GOOD, or CHECK CONDITION with this sense. */
static int
ready(const char *what, unsigned sense)
{
	raw_cdb(0, 0x00, 0, 0, 0, 0, 5000);
	return raw_send(0) == 0 &&
	       raw_ends(0, what, sense ? UDI_SCSI_STAT_NONZERO_STATUS_BYTE : UDI_OK, sense);
}

/* A read of 64 KiB, after which the disk is slow for about two seconds. */
static int
tire(void)
{
	return raw_read(0, 512, CHUNK, 20000) && raw_read_ok(0, "long read", 512, CHUNK);
}

/* One command runs, four wait, and there is no room for a sixth. */
static int
queue(void)
{
	unsigned first = 0;
	int i;

	/* power on: the mapper has consumed this for the other disks */
	if (!ready("power on", UA_RESET) || !ready("ready", 0) || !tire())
		return 0;
	for (i = 0; i < RAW_SLOTS; i++)
		if (!raw_read(i, 100 + (unsigned)i, 1, 20000))
			return 0;
	if (!raw_ends(5, "sixth command", UDI_STAT_BUSY, 0))
		return 0;
	for (i = 0; i < 5; i++) {
		if (!raw_read_ok(i, "queued read", 100 + (unsigned)i, 1))
			return 0;
		if (i == 0)
			first = raw_cmd[0].order;
		if (raw_cmd[i].order != first + (unsigned)i)
			return mk_fail("lsi53c8xx: queued read %d came out of order", i);
	}
	return mk_pass("lsi53c8xx: five commands queued and done in order, the sixth is BUSY");
}

/* Buffers that do not fit the command. */
static int
lengths(void)
{
	unsigned i;

	raw_cdb(0, 0x12, 0, 0, 36, 0, 5000);		/* INQUIRY */
	raw_cmd[0].len = 200;
	memset(raw_buf[0], 0xEE, 200);
	if (raw_send(0) != 0 || !raw_ends(0, "INQUIRY", UDI_OK, 0))
		return 0;
	if (raw_cmd[0].actual != 36 || memcmp(raw_buf[0] + 8, "UDI-X   RAWDISK ", 16) != 0)
		return mk_fail("lsi53c8xx: INQUIRY: %u bytes", raw_cmd[0].actual);
	raw_cdb(0, 0x28, 60, 12, 2 * BLOCK, 0, 20000);	/* 12 blocks into 2 */
	if (raw_send(0) != 0 || !raw_ends(0, "read overrun", UDI_STAT_DATA_OVERRUN, 0))
		return 0;
	raw_cdb(0, 0x28, 0, 129, RAW_MAX, 0, 5000);
	if (raw_send(0) != 0 || !raw_ends(0, "long buffer", UDI_STAT_NOT_SUPPORTED, 0))
		return 0;

	for (i = 0; i < 4 * BLOCK; i++)
		raw_buf[1][i] = mk_pattern(33, i);
	raw_cdb(1, 0x2A, 40, 1, 2 * BLOCK, 1, 20000);	/* 2 blocks for 1 */
	if (raw_send(1) != 0 || !raw_ends(1, "write underrun", UDI_STAT_DATA_UNDERRUN, 0))
		return 0;
	raw_cdb(1, 0x2A, 44, 2, BLOCK, 1, 20000);	/* 1 block for 2 */
	if (raw_send(1) != 0 || !raw_ends(1, "write overrun", UDI_STAT_DATA_OVERRUN, 0))
		return 0;
	raw_cdb(1, 0x2A, 48, 4, 4 * BLOCK, 1, 20000);
	if (raw_send(1) != 0 || !raw_ends(1, "write", UDI_OK, 0))
		return 0;
	if (!raw_read(0, 60, 12, 20000) || !raw_read_ok(0, "read after overruns", 60, 12))
		return 0;
	return mk_pass("lsi53c8xx: short data shortens the result, overruns fail");
}

/* The disconnected target gets an ABORT message. */
static int
read_timeout(void)
{
	mk_u64 t;

	if (!tire())
		return 0;
	t = mk_ticks;
	if (!raw_read(0, 200, 8, 500) || !raw_ends(0, "slow read", UDI_STAT_TIMEOUT, 0))
		return 0;
	t = mk_ticks - t;
	if (!ready("after the timeout", 0) || !raw_read(0, 200, 8, 20000) ||
	    !raw_read_ok(0, "read after a timeout", 200, 8))
		return 0;
	return mk_pass("lsi53c8xx: a read timed out after %u ms, the next one works",
		       (unsigned)t);
}

/* QEMU's target stays on the bus while it writes, so only a bus reset helps.
 * All targets notice. */
static int
write_timeout(void)
{
	mk_u32 sense = 0;
	int r;

	/* slow enough to outlast the driver's patience after the timeout */
	if (!mk_host("raw disk speed 8192", 0, 0) || !tire())
		return 0;
	raw_cdb(0, 0x2A, 50, 1, BLOCK, 1, 500);
	if (raw_send(0) != 0 || !raw_ends(0, "slow write", UDI_STAT_TIMEOUT, 0) ||
	    !ready("after the bus reset", UA_RESET) || !ready("after that", 0))
		return 0;
	r = smap_read(unit[A], 9, 0, 1, buf[A], &sense);
	if (r != -4 || sense != UA_RESET)
		return mk_fail("lsi53c8xx: DISK-A after the reset: rc %d, sense %06x", r, sense);
	r = smap_read(unit[A], 9, 0, 1, buf[A], &sense);
	if (r != 1 || !original(buf[A], 0, 9))
		return mk_fail("lsi53c8xx: DISK-A after that: rc %d, sense %06x", r, sense);
	if (!mk_host("raw disk speed 32768", 0, 0) ||
	    !mk_host("written 5 40+1=33 48+4=33 maybe 50", 0, 0))
		return 0;
	return mk_pass("lsi53c8xx: a write timed out, bus reset, all targets work again");
}

static int
control(void)
{
	static const struct {
		const char *name;
		unsigned func, status, after;
	} t[] = {
		{ "ABORT TASK SET", UDI_SCSI_CTL_ABORT_TASK_SET, UDI_SCSI_STAT_HD_ABORTED, 0 },
		{ "CLEAR TASK SET", UDI_SCSI_CTL_CLEAR_TASK_SET, UDI_SCSI_STAT_HD_ABORTED, 0 },
		{ "target reset", UDI_SCSI_CTL_TGT_RESET,
		  UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET, 0 },
		{ "bus reset", UDI_SCSI_CTL_BUS_RESET,
		  UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET, UA_RESET }
	};
	unsigned i;

	for (i = 0; i < sizeof t / sizeof t[0]; i++) {
		if (!tire() || !raw_read(0, 300, 8, 20000))
			return 0;
		mk_udi_run(50);			/* now it is on its way */
		if (raw_cmd[0].done || raw_ctl(t[i].func) != 0 || !mk_wait(ctl_done, MS))
			return mk_fail("lsi53c8xx %s: no answer", t[i].name);
		if (raw_ctl_done() != UDI_OK)
			return mk_fail("lsi53c8xx %s: result %x", t[i].name,
				       (unsigned)raw_ctl_done());
		if (!raw_ends(0, t[i].name, t[i].status, 0) ||
		    (t[i].after && !ready(t[i].name, t[i].after)) ||
		    !ready("after a control request", 0))
			return 0;
	}
	if (raw_ctl(UDI_SCSI_CTL_LUN_RESET) != 0 || !mk_wait(ctl_done, MS))
		return mk_fail("lsi53c8xx LUN reset: no answer");
	if (raw_ctl_done() != UDI_STAT_NOT_SUPPORTED)
		return mk_fail("lsi53c8xx: LUN reset: result %x", (unsigned)raw_ctl_done());
	return mk_pass("lsi53c8xx: aborts, target reset and bus reset end a command");
}

/* ---- the end ----------------------------------------------------------- */

static int
removal(void)
{
	mk_u32 sense = 0;
	mk_u64 t;
	int r, i, gone;

	/* consume the effect of the resets */
	for (i = 0; i < 2; i++)
		r = smap_read(unit[UNPLUG], 1, 0, 1, buf[UNPLUG], &sense);
	if (r != 1)
		return mk_fail("lsi53c8xx UNPLUG: rc %d, sense %06x", r, sense);
	if (!mk_host("unplug", 0, 0))
		return 0;
	t = mk_ticks;
	gone = smap_read(unit[UNPLUG], 1, 0, 1, buf[UNPLUG], &sense);
	t = mk_ticks - t;
	if (gone >= 0 || sense != 0 || t > 3000)
		return mk_fail("lsi53c8xx: removed disk: rc %d, sense %06x, %u ms", gone, sense,
			       (unsigned)t);
	(void)smap_read(unit[B], 9, 0, 1, buf[B], &sense);	/* UNIT ATTENTION */
	r = smap_read(unit[B], 9, 0, 1, buf[B], &sense);
	if (r != 1 || !original(buf[B], 1, 9))
		return mk_fail("lsi53c8xx: DISK-B without its neighbour: rc %d", r);
	return mk_pass("lsi53c8xx: a removed disk fails with rc %d, the others work", gone);
}

static int
interrupts(void)
{
	const mk_pci_dev_t *a = mk_pci_by_id(0x1000, 0x0012, 0);
	const mk_pci_dev_t *b = mk_pci_by_id(0x1000, 0x0001, 0);

	if (a == 0 || b == 0 || a->irq != b->irq)
		return mk_fail("lsi53c8xx: the adapters do not share an interrupt");
	if (mk_irq_count(a->irq) < 500)
		return mk_fail("lsi53c8xx: only %lu interrupts", mk_irq_count(a->irq));
	return mk_pass("lsi53c8xx: %lu interrupts on the line that both adapters share",
		       mk_irq_count(a->irq));
}

/* The raw disk has one command in progress and four waiting. */
static int
unbind(void)
{
	unsigned long before;
	int i, n;

	/* The mapper's units may leave first, so the read has to take long. */
	if (!mk_host("raw disk speed 8192", 0, 0) || !tire())
		return 0;
	before = mk_udi_heap_used();
	for (i = 0; i < 5; i++)
		if (!raw_read(i, 400, 8, 20000))
			return 0;
	mk_udi_run(50);
	for (n = 0; mk_bound("lsi53c8xx") > 0 && n < 2; n++)
		if (!mk_unbind("lsi53c8xx", MS))
			return mk_fail("lsi53c8xx: unbind %d does not end", n);
	for (i = 0; i < 5; i++)
		if (!raw_cmd[i].done || raw_cmd[i].status != UDI_STAT_TERMINATED)
			return mk_fail("lsi53c8xx: command %d at unbind: done %d, status %x", i,
				       raw_cmd[i].done, raw_cmd[i].status);
	if (n != 2 || mk_bound("scsimap") != 0 || mk_bound("lsiraw") != 0 ||
	    smap_ready(unit[A]))
		return mk_fail("lsi53c8xx: children left after unbind");
	/* six data buffers and two programs */
	if (mk_udi_heap_used() + 6 * 65536 > before)
		return mk_fail("lsi53c8xx: heap %lu -> %lu", before, mk_udi_heap_used());
	return mk_pass("lsi53c8xx: unbound with five commands outstanding, heap %lu -> %lu",
		       before, mk_udi_heap_used());
}

static void
test(void)
{
	int all;

	all = units();
	mk_udi_report();
	if (!all || !contents(A) || !contents(B) || !contents(CD) || !contents(LOCKED))
		return;
	if (!together() || !writes() || !errors() || !no_interrupt() || !queue() || !lengths() ||
	    !read_timeout() || !write_timeout() || !control() || !removal())
		return;
	if (!interrupts())
		return;
	unbind();
}

MK_GROUP = { .name = "lsi53c8xx", .test = test, .use = "scsimap_cd" };
