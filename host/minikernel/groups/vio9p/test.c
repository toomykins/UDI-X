/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Directories that QEMU shares, through udi_vio9p. run.sh makes the files and
 * looks at the results afterwards. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "v9p_gio.h"
#include "p9.h"

#define MS		5000UL
#define FILE_SIZE	100000U
#define MAX_READ	(V9P_MSIZE - 11)
#define MAX_WRITE	(V9P_MSIZE - 23)
#define DEVICE_PAGES	((V9P_ACTIVE + 1UL) * 2 * V9P_MSIZE)

#define ROOT		0	/* fid of each share's directory */

typedef struct {
	const char *tag;
	mk_u16 id;		/* PCI device ID, and which of them */
	int nth;
	mk_u32 seed;		/* of its data.bin */
	const mk_pci_dev_t *pci;
	int unit;
} share_t;
static share_t rw = { .tag = "rw-share", .id = 0x1009, .seed = 1 };
static share_t ro = { .tag = "ro-share", .id = 0x1009, .nth = 1, .seed = 2 };
static share_t map = { .tag = "map-share", .id = 0x1049, .seed = 3 };

/* ---- shares ---------------------------------------------------------------------- */

/* Find the unit by its mount tag, start a session and attach. */
static int
find(share_t *s)
{
	unsigned long len;
	char tag[32];
	int u;

	s->pci = mk_pci_by_id(0x1af4, s->id, s->nth);
	s->unit = -1;
	for (u = 0; u < mk_gio_units(); u++) {
		len = mk_gio_size(u);
		memset(tag, 0, sizeof tag);
		if (len < sizeof tag &&
		    mk_gio(u, UDI_GIO_OP_READ, 0, tag, len, MS) == UDI_OK &&
		    udi_strcmp(tag, s->tag) == 0)
			s->unit = u;
	}
	if (!s->pci || s->unit < 0)
		return mk_fail("no device with the mount tag %s", s->tag);
	return 1;
}

static int
attach(share_t *s)
{
	unsigned st = p9_attach(s->unit, ROOT);

	return st == 0 || mk_fail("%s: attach: error %x", s->tag, st);
}

/* A new fid for an existing file, opened. */
static int
open(share_t *s, mk_u32 fid, const char *path, mk_u32 flags)
{
	unsigned st = p9_walk(s->unit, ROOT, fid, path);

	if (st == 0)
		st = p9_open(s->unit, fid, flags);
	return st == 0 || mk_fail("%s: open %s: error %x", s->tag, path, st);
}

/* The rest of an open file must be size bytes of the seed's stream. */
static int
compare(share_t *s, mk_u32 fid, const char *name, mk_u32 seed, unsigned size)
{
	unsigned at = 0, n, i, st;

	do {
		p9_make_read(TREAD, 6, fid, at, MAX_READ);
		st = p9_call(s->unit);
		if (st != 0)
			return mk_fail("%s: read %s at %u: error %x", s->tag, name, at, st);
		n = (unsigned)p9_get(p9_msg + 7, 4);
		if (n != (size - at < MAX_READ ? size - at : MAX_READ))
			return mk_fail("%s: %s: %u bytes at %u", s->tag, name, n, at);
		for (i = 0; i < n; i++)
			if (p9_msg[11 + i] != mk_pattern(seed, at + i))
				return mk_fail("%s: %s byte %u is %02x, not %02x", s->tag,
					       name, at + i, p9_msg[11 + i],
					       mk_pattern(seed, at + i));
		at += n;
	} while (n != 0);
	return 1;
}

static int
write(share_t *s, mk_u32 fid, const char *name, mk_u32 seed, unsigned size)
{
	unsigned at, n, i, st;

	for (at = 0; at < size; at += n) {
		n = size - at < MAX_WRITE ? size - at : MAX_WRITE;
		p9_make_read(TWRITE, 7, fid, at, n);
		for (i = 0; i < n; i++)
			p9_msg[23 + i] = mk_pattern(seed, at + i);
		for (i = 0; i < 4; i++)
			p9_msg[i] = (mk_u8)((23 + n) >> 8 * i);
		st = p9_call(s->unit);
		if (st != 0 || p9_get(p9_msg + 7, 4) != n)
			return mk_fail("%s: write %s at %u: error %x", s->tag, name, at, st);
	}
	p9_begin(TFSYNC, 8);
	p9_32(fid);
	p9_32(0);
	(void)p9_end();
	st = p9_call(s->unit);
	return st == 0 || mk_fail("%s: fsync %s: error %x", s->tag, name, st);
}

static void
make_getattr(unsigned tag, mk_u32 fid)
{
	p9_begin(TGETATTR, tag);
	p9_32(fid);
	p9_64(0x7FF);				/* the basic ones */
	(void)p9_end();
}

/* ---- the checks of the ordinary boot -------------------------------------------------- */

static int
reads(share_t *s)
{
	mk_u64 irqs = mk_irq_count(s->pci->irq);

	if (!attach(s) || !open(s, 1, "data.bin", 0) ||
	    !compare(s, 1, "data.bin", s->seed, FILE_SIZE))
		return 0;
	irqs = mk_irq_count(s->pci->irq) - irqs;
	if (irqs < FILE_SIZE / MAX_READ)
		return mk_fail("%s: %lu interrupts on line %d", s->tag, irqs, s->pci->irq);
	return mk_pass("reads: %u bytes from %s, %lu interrupts", FILE_SIZE, s->tag, irqs);
}

static int
writes(void)
{
	unsigned st;

	st = p9_walk(rw.unit, ROOT, 2, "");
	if (st == 0)
		st = p9_create(rw.unit, 2, "out.bin", 0644);
	if (st != 0)
		return mk_fail("create out.bin: error %x", st);
	if (!write(&rw, 2, "out.bin", 5, 50000) || !compare(&rw, 2, "out.bin", 5, 50000))
		return 0;
	make_getattr(9, 2);
	st = p9_call(rw.unit);
	if (st != 0 || p9_get(p9_msg + 56, 8) != 50000 || p9_get(p9_msg + 28, 4) >> 12 != 8)
		return mk_fail("out.bin: error %x, %lu bytes, mode %lx", st,
			       p9_get(p9_msg + 56, 8), p9_get(p9_msg + 28, 4));
	st = p9_clunk(rw.unit, 2);
	return st == 0 ? mk_pass("50000 bytes written to a new file and read back") :
	       mk_fail("clunk: error %x", st);
}

static int
names(void)
{
	unsigned st;

	p9_begin(TMKDIR, 10);
	p9_32(ROOT);
	p9_str("dir");
	p9_32(0755);
	p9_32(0);
	(void)p9_end();
	st = p9_call(rw.unit);
	if (st == 0)
		st = p9_walk(rw.unit, ROOT, 3, "dir");
	if (st != 0)
		return mk_fail("mkdir: error %x", st);
	p9_begin(TRENAMEAT, 11);
	p9_32(ROOT);
	p9_str("old");
	p9_32(3);
	p9_str("new");
	(void)p9_end();
	st = p9_call(rw.unit);
	if (st != 0)
		return mk_fail("rename: error %x", st);
	p9_begin(TUNLINKAT, 12);
	p9_32(ROOT);
	p9_str("gone");
	p9_32(0);
	(void)p9_end();
	st = p9_call(rw.unit);
	if (st != 0)
		return mk_fail("unlink: error %x", st);
	return open(&rw, 4, "dir/new", 0) && mk_pass("directory made, file renamed, file removed");
}

/* 150 names, in replies of at most 1000 bytes. */
static int
directory(void)
{
	static mk_u8 seen[150];
	unsigned st, end, p, n, found = 0, calls = 0;
	mk_u64 cookie = 0;

	if (!open(&ro, 2, "many", 0))
		return 0;
	for (;;) {
		p9_make_read(TREADDIR, 13, 2, cookie, 1000);
		st = p9_call(ro.unit);
		end = 11 + (unsigned)p9_get(p9_msg + 7, 4);
		if (st != 0 || end > 1011)
			return mk_fail("readdir: error %x, %u bytes", st, end);
		if (end == 11)
			break;
		if (++calls > 150)
			return mk_fail("readdir: no end after %u calls", calls);
		for (p = 11; p + 24 <= end; p += 24 + n) {
			const mk_u8 *name = p9_msg + p + 24;

			cookie = p9_get(p9_msg + p + 13, 8);
			n = (unsigned)p9_get(p9_msg + p + 22, 2);
			if (p + 24 + n > end)
				return mk_fail("readdir: a name of %u bytes at %u", n, p);
			if (n == 9 && memcmp(name, "entry-", 6) == 0) {
				st = (name[6] - '0') * 100U + (name[7] - '0') * 10U +
				     name[8] - '0' - 100;
				if (st >= 150 || seen[st]++)
					return mk_fail("readdir: wrong or double entry %u", st);
				found++;
			}
		}
	}
	return found == 150 && calls > 1 ?
	       mk_pass("directory of %u files in %u replies", found, calls) :
	       mk_fail("readdir: %u of 150 files in %u replies", found, calls);
}

static int
owners(void)
{
	unsigned st;
	int i;

	st = p9_walk(map.unit, ROOT, 2, "");
	if (st == 0)
		st = p9_create(map.unit, 2, "owned", 0640);
	if (st != 0)
		return mk_fail("create owned: error %x", st);
	if (!write(&map, 2, "owned", 6, 3000))
		return 0;
	p9_begin(TSETATTR, 14);
	p9_32(2);
	p9_32(7);				/* mode, user and group */
	p9_32(0100604);				/* the mapped share stores it as it is */
	p9_32(1234);
	p9_32(5678);
	for (i = 0; i < 5; i++)
		p9_64(0);
	(void)p9_end();
	st = p9_call(map.unit);
	if (st != 0)
		return mk_fail("setattr: error %x", st);
	make_getattr(15, 2);
	st = p9_call(map.unit);
	if (st != 0 || p9_get(p9_msg + 28, 4) != 0100604 ||
	    p9_get(p9_msg + 32, 4) != 1234 || p9_get(p9_msg + 36, 4) != 5678)
		return mk_fail("owned: error %x, mode %lx, owner %lu:%lu", st,
			       p9_get(p9_msg + 28, 4), p9_get(p9_msg + 32, 4),
			       p9_get(p9_msg + 36, 4));
	return mk_pass("owner and mode of a file in the mapped share");
}

/* Errors that the server reports arrive as replies. */
static int
server_errors(void)
{
	unsigned missing, create, open_write, unknown;

	missing = p9_walk(ro.unit, ROOT, 9, "missing");
	(void)p9_walk(ro.unit, ROOT, 3, "");
	create = p9_create(ro.unit, 3, "new", 0644);
	(void)p9_walk(ro.unit, ROOT, 4, "data.bin");
	open_write = p9_open(ro.unit, 4, 1);
	p9_begin(200, 16);
	(void)p9_end();
	unknown = p9_call(rw.unit);
	if (missing != 2 || create != 30 || open_write != 30 || unknown != 95)
		return mk_fail("server errors %x, %x, %x, %x", missing, create, open_write,
			       unknown);
	return mk_pass("server errors ENOENT, EROFS and EOPNOTSUPP");
}

/* What the driver itself turns away. The device never sees these. */
static int
refusals(void)
{
	static const struct {
		unsigned type;		/* 0: no message */
		mk_u32 count, size;	/* size 0: the right one */
		unsigned long len;
		unsigned op, want;
	} bad[] = {
		{ 0, 0, 0, 0, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREAD, 1, 0, 6, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREAD, 1, 0, 22, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREAD, 1, 6, 100, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREAD, 1, 22, 100, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREAD, 1, 0xFFFFFFFF, 100, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREAD, 1, V9P_MSIZE + 1, V9P_MSIZE + 1, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREAD, MAX_READ + 1, 0, 100, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREADDIR, 0xFFFFFFFF, 0, 100, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TWRITE, 78, 100, 100, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TWRITE, 0xFFFFFFFF, 100, 100, V9P_OP_RPC, UDI_STAT_NOT_UNDERSTOOD },
		{ TREAD, 1, 0, 100, UDI_GIO_OP_WRITE, UDI_STAT_NOT_SUPPORTED },
		{ TREAD, 1, 0, 100, V9P_OP_RPC + 1, UDI_STAT_NOT_SUPPORTED },
		{ TREAD, 1, 0, 100, UDI_GIO_OP_READ, UDI_STAT_NOT_UNDERSTOOD },
		/* the device answers this one with more than 23 bytes */
		{ TREAD, 100, 0, 23, V9P_OP_RPC, UDI_STAT_DATA_OVERRUN }
	};
	unsigned k, st;
	int i;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		p9_make_read(bad[k].type, 17, 1, 0, bad[k].count);
		for (i = 0; bad[k].size && i < 4; i++)
			p9_msg[i] = (mk_u8)(bad[k].size >> 8 * i);
		st = mk_gio(rw.unit, bad[k].op, 0, p9_msg, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	return compare(&rw, 1, "data.bin", rw.seed, FILE_SIZE) &&
	       mk_pass("%u bad requests refused, and the share still works", k);
}

/* ---- several requests at a time ----------------------------------------------------- */

#define MANY	(V9P_ACTIVE + V9P_QUEUE + 1)
static mk_u8 many[MK_GIO_SLOTS][512];

/* Send p9_msg in a slot of its own. */
static int
launch(share_t *s, int slot)
{
	memcpy(many[slot], p9_msg, sizeof many[slot]);
	return mk_gio_start(s->unit, slot, V9P_OP_RPC, 0, many[slot], sizeof many[slot]) == 0 ||
	       mk_fail("%s: request %d not sent", s->tag, slot);
}

/* Wait for a slot's answer. */
static int
landed(share_t *s, int slot, unsigned want, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	unsigned st;

	while (!mk_gio_done(s->unit, slot, &st, 0)) {
		if (mk_ticks > end)
			return mk_fail("%s: no answer to request %d", s->tag, slot);
		if (!mk_udi_poll())
			mk_idle();
	}
	return st == want || mk_fail("%s: request %d: status %x, not %x", s->tag, slot, st, want);
}

static void
intx(share_t *s, int on)
{
	mk_u32 cmd = mk_pci_read(s->pci->bdf, 4, 2) & ~0x400U;

	mk_pci_write(s->pci->bdf, 4, 2, on ? cmd : cmd | 0x400);
}

/* Without interrupts the driver finds the replies with its timer, so the
 * first ones stay out long enough to fill the queue. */
static int
queue(void)
{
	mk_u64 start;
	int k;

	intx(&rw, 0);
	for (k = 0; k < MANY; k++) {
		make_getattr(100 + k, k & 1);
		if (!launch(&rw, k))
			return 0;
	}
	if (!landed(&rw, MANY - 1, UDI_STAT_BUSY, 500))
		return 0;
	for (k = 0; k < MANY - 1; k++) {
		if (!landed(&rw, k, UDI_OK, 4000))
			return 0;
		if (many[k][4] != TGETATTR + 1 || many[k][5] != 100 + k ||
		    p9_get(many[k] + 28, 4) >> 12 != (k & 1 ? 8 : 4) ||
		    ((k & 1) && p9_get(many[k] + 56, 8) != FILE_SIZE))
			return mk_fail("queue: wrong reply %d", k);
	}
	intx(&rw, 1);
	mk_pass("queue of %d requests without interrupts, one more refused", MANY - 1);

	start = mk_ticks;
	if (!compare(&rw, 1, "data.bin", rw.seed, FILE_SIZE))
		return 0;
	return mk_ticks - start < 1000 ? mk_pass("interrupts work again") :
	       mk_fail("a file needs %lu ms with interrupts back on", mk_ticks - start);
}

/* A Twalk without its fields. QEMU gives up on the device then. */
static int
broken(void)
{
	unsigned first, second;

	p9_begin(TWALK, 18);
	(void)p9_end();
	memcpy(many[0], p9_msg, sizeof many[0]);
	first = mk_gio(ro.unit, V9P_OP_RPC, 0, many[0], 7, MS);
	second = p9_walk(ro.unit, ROOT, 9, "data.bin");
	if (first != UDI_STAT_HW_PROBLEM || second != P9_STATUS + UDI_STAT_HW_PROBLEM)
		return mk_fail("failed device: status %x, then %x", first, second);
	return compare(&map, 1, "data.bin", map.seed, FILE_SIZE) &&
	       mk_pass("a device failure is reported and stays with its device");
}

static int
unbind(void)
{
	share_t *busy[2];
	unsigned long heap;
	int i, k;

	busy[0] = &rw;
	busy[1] = &map;
	for (i = 0; i < 2; i++) {
		intx(busy[i], 0);
		for (k = 0; k < V9P_ACTIVE + 2; k++) {
			make_getattr(200 + k, ROOT);
			if (!launch(busy[i], k))
				return 0;
		}
	}
	(void)mk_udi_poll();
	heap = mk_udi_heap_used();
	for (i = 0; i < 3; i++)
		if (!mk_unbind("vio9p", MS))
			return mk_fail("unbind %d did not finish", i);
	for (i = 0; i < 2; i++)
		for (k = 0; k < V9P_ACTIVE + 2; k++)
			if (!landed(busy[i], k, UDI_STAT_TERMINATED, 0))
				return 0;
	if (mk_bound("vio9p") || mk_bound("giomap") ||
	    mk_udi_heap_used() + 3 * DEVICE_PAGES > heap)
		return mk_fail("unbind: %d bound, heap %lu -> %lu", mk_bound("vio9p"), heap,
			       mk_udi_heap_used());
	return mk_pass("three drivers unbound, %d requests terminated", 2 * (V9P_ACTIVE + 2));
}

/* ---- the slow share: 300 bytes a second, whatever the file has ------------------------- */

/* Read count bytes. The next read then has to wait for count / 300 seconds. */
static int
use_up(mk_u32 count)
{
	unsigned st;

	p9_make_read(TREAD, 19, 1, 0, count);
	st = p9_call(rw.unit);
	return st == 0 || mk_fail("read before the wait: error %x", st);
}

/* The server reads on after 100 bytes, the whole file, if count is more. */
static int
read_small(int slot, mk_u32 count)
{
	p9_make_read(TREAD, 300 + slot, 2, 0, count);
	return launch(&rw, slot);
}

static int
flush(int slot, unsigned oldtag)
{
	p9_begin(TFLUSH, 300 + slot);
	p9_16(oldtag);
	(void)p9_end();
	return launch(&rw, slot);
}

static void
slow(void)
{
	mk_u64 start;
	unsigned st;
	int k;

	if (!find(&rw) || !attach(&rw) || !open(&rw, 1, "data.bin", 0) ||
	    !open(&rw, 2, "small.bin", 0))
		return;

	/* A cancelled request has no reply. The reply to the Tflush is later. */
	start = mk_ticks;
	if (!use_up(1200) || !read_small(1, 200))
		return;
	mk_udi_run(200);
	if (!flush(2, 301) || !landed(&rw, 1, UDI_STAT_ABORTED, 8000) ||
	    !landed(&rw, 2, UDI_OK, 1000))
		return;
	if (many[2][4] != TFLUSH + 1 || mk_ticks - start < 2000) {
		mk_fail("flush: reply type %u after %lu ms", many[2][4], mk_ticks - start);
		return;
	}
	mk_pass("a Tflush cancels a read in the device");

	/* 36 seconds are too long for the driver. The margin is for guests on a
	 * busy host, whose clock runs late. Four reads fill the device. */
	start = mk_ticks;
	if (!use_up(10800) || !read_small(1, 100))
		return;
	mk_udi_run(200);
	make_getattr(20, 2);
	st = p9_call(rw.unit);
	if (st != 0 || p9_get(p9_msg + 56, 8) != 100 || mk_ticks - start > 10000) {
		mk_fail("next to a read that hangs: error %x after %lu ms", st, mk_ticks - start);
		return;
	}
	mk_pass("other requests work while a read hangs");
	for (k = 2; k <= V9P_ACTIVE + 1; k++)
		if (!read_small(k, 100))
			return;
	for (k = 1; k <= V9P_ACTIVE + 1; k++)
		if (!landed(&rw, k, UDI_STAT_TIMEOUT, (V9P_TIMEOUT + 4) * 1000UL))
			return;
	if (mk_ticks - start < V9P_TIMEOUT * 1000UL - 500) {
		mk_fail("timeout after %lu ms", mk_ticks - start);
		return;
	}
	mk_pass("reads in the device and one that waits time out after %d seconds", V9P_TIMEOUT);
	start = mk_ticks;
	make_getattr(21, 2);
	if (!launch(&rw, 6) || !landed(&rw, 6, UDI_OK, 19000))
		return;
	if (many[6][4] != TGETATTR + 1 || p9_get(many[6] + 56, 8) != 100 ||
	    mk_ticks - start < 500) {
		mk_fail("after the timeout: reply type %u after %lu ms", many[6][4],
			mk_ticks - start);
		return;
	}
	mk_pass("a slot is used again when the device has returned it, not before");
	if (!read_small(3, 100) || !landed(&rw, 3, UDI_OK, 8000))
		return;				/* it came after the late reply */
	for (k = 0; k < 100 && many[3][11 + k] == mk_pattern(4, k); k++)
		;
	if (k < 100 || p9_get(many[3] + 7, 4) != 100) {
		mk_fail("after the late reply: byte %d is wrong", k);
		return;
	}
	mk_pass("reads work after the late replies");

	/* Four reads hang and three wait. A Tflush has its own slot and takes one
	 * of those that wait away, so its reply comes at once. */
	if (!use_up(1500))
		return;
	for (k = 0; k < V9P_ACTIVE + 3; k++)
		if (!read_small(k, 300))
			return;
	start = mk_ticks;
	if (!flush(9, 300 + V9P_ACTIVE) || !landed(&rw, 9, UDI_OK, 1000) ||
	    !landed(&rw, V9P_ACTIVE, UDI_STAT_ABORTED, 0))
		return;
	mk_pass("a Tflush passes full slots and cancels a read that waits, in %lu ms",
		mk_ticks - start);

	/* The first of these keeps the Tflush slot until its read ends. The
	 * second has to go before the two reads that wait, or its own read
	 * ends without it. */
	if (!flush(9, 300) || !flush(10, 301) || !landed(&rw, 0, UDI_STAT_ABORTED, 10000) ||
	    !landed(&rw, 9, UDI_OK, 1000) || !landed(&rw, 1, UDI_STAT_ABORTED, 5000) ||
	    !landed(&rw, 10, UDI_OK, 1000))
		return;
	mk_pass("a Tflush that waits goes before the reads that wait");

	/* The two reads have the free slots now, and one more waits. */
	if (!read_small(V9P_ACTIVE, 100))
		return;
	(void)mk_udi_poll();
	if (!mk_unbind("vio9p", 20000)) {
		mk_fail("unbind did not finish");
		return;
	}
	for (k = 2; k < V9P_ACTIVE + 3; k++)
		if (!landed(&rw, k, UDI_STAT_TERMINATED, 0))
			return;
	mk_pass("unbound with %d reads in the device and one that waits", V9P_ACTIVE);
}

static void
test(void)
{
	mk_udi_report();
	if (udi_strcmp(mk_variant(), "slow") == 0) {
		slow();
		return;
	}
	if (!find(&rw) || !find(&ro) || !find(&map))
		return;
	mk_pass("three shares found by their mount tags");
	(void)(reads(&rw) && reads(&map) && reads(&ro) && writes() && names() && directory() && owners() &&
	       server_errors() && refusals() && queue() && broken() && unbind());
}

MK_GROUP = { .name = "vio9p", .test = test };
