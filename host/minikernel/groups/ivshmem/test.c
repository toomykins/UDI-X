/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* ivshmem-plain and ivshmem-doorbell through udi_ivshmem and the shared GIO
 * client. drive.py is the other user of both memories and the peer that rings
 * and is rung. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "ivshmem_gio.h"

#define MS		5000UL
#define PLAIN_SIZE	(16UL << 20)
#define BELL_SIZE	(1UL << 20)
#define ID		5
#define PEER		9
#define LATE_PEER	77
#define ROUNDS		50
#define BIG		(256UL << 10)	/* the driver pauses in it */

static mk_u8 buf[100000], big[BIG];
static int plain, bell;			/* unit numbers */
static unsigned vectors, heard;		/* of the doorbell device */
static mk_u64 bars[2][6];		/* before the driver sized them */

static mk_u32
le32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

static void
put_le32(mk_u8 *b, mk_u32 v)
{
	int i;

	for (i = 0; i < 4; i++)
		b[i] = (mk_u8)(v >> 8 * i);
}

static const char *
name(int unit)
{
	return unit == plain ? "ivshmem-plain" : "ivshmem-doorbell";
}

/* The bytes at an offset must be the pattern. */
static int
check(int unit, mk_u32 seed, unsigned long at, unsigned len)
{
	unsigned st, i;

	memset(buf, 0xEE, sizeof buf);
	st = mk_gio(unit, UDI_GIO_OP_READ, at, buf, len, MS);
	if (st != UDI_OK)
		return mk_fail("%s: read of %u bytes at %lu: status %x", name(unit), len,
			       at, st);
	for (i = 0; i < len; i++)
		if (buf[i] != mk_pattern(seed, i))
			return mk_fail("%s: byte %lu is %02x, not %02x", name(unit), at + i,
				       buf[i], mk_pattern(seed, i));
	return 1;
}

static int
put(int unit, mk_u32 seed, unsigned long at, unsigned len)
{
	unsigned st, i;

	for (i = 0; i < len; i++)
		buf[i] = mk_pattern(seed, i);
	st = mk_gio(unit, UDI_GIO_OP_WRITE, at, buf, len, MS);
	return st == UDI_OK || mk_fail("%s: write of %u bytes at %lu: status %x",
				       name(unit), len, at, st);
}

static unsigned
ring(unsigned peer, unsigned vector)
{
	mk_u8 w[4];

	put_le32(w, (mk_u32)IVSHMEM_RING(peer, vector));
	return mk_gio(bell, IVSHMEM_OP_RING, 0, w, 4, MS);
}

/* One event more than before, with this code. */
static int
event(unsigned before, unsigned vector)
{
	mk_u64 end = mk_ticks + MS;
	unsigned code = ~0U, n;

	while ((n = mk_gio_events(bell, &code)) == before && mk_ticks < end)
		mk_udi_run(1);
	return (n == before + 1 && code == vector) ||
	       mk_fail("ivshmem-doorbell: vector %u: %u events, the last from %u", vector,
		       n - before, code);
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
info(void)
{
	mk_u8 w[2][IVSHMEM_INFO_SIZE];
	unsigned st[2];

	st[0] = mk_gio(plain, IVSHMEM_OP_INFO, 0, w[0], sizeof w[0], MS);
	st[1] = mk_gio(bell, IVSHMEM_OP_INFO, 0, w[1], sizeof w[1], MS);
	if (st[0] != UDI_OK || st[1] != UDI_OK)
		return mk_fail("ivshmem info: status %x and %x", st[0], st[1]);
	if (le32(w[0]) != 0 || le32(w[0] + 4) != 0 || le32(w[0] + 8) != 0)
		return mk_fail("ivshmem-plain claims a doorbell");
	if (le32(w[1]) != ID || le32(w[1] + 4) != vectors || le32(w[1] + 8) != heard)
		return mk_fail("ivshmem-doorbell: ID %u, %u vectors, %u receive", le32(w[1]),
			       le32(w[1] + 4), le32(w[1] + 8));
	return mk_pass("ivshmem sizes, ID, %u vectors and %u that receive", vectors, heard);
}

static void
save_bars(mk_u64 *to, int n)
{
	const mk_pci_dev_t *d = mk_pci_by_id(0x1af4, 0x1110, n);
	int i;

	for (i = 0; d && i < 6; i++)
		to[i] = mk_pci_read(d->bdf, 0x10 + 4 * i, 4);
}

/* The driver sizes the BARs. It must leave them as they were. */
static int
bars_kept(void)
{
	mk_u64 now[6];
	int n;

	for (n = 0; n < 2; n++) {
		save_bars(now, n);
		if (memcmp(now, bars[n], sizeof now) != 0 ||
		    (mk_pci_read(mk_pci_by_id(0x1af4, 0x1110, n)->bdf, 4, 2) & 6) != 6)
			return mk_fail("ivshmem: BARs or command changed in function %d", n);
	}
	return mk_pass("ivshmem BARs are as before the bind");
}

static int
plain_memory(void)
{
	unsigned long at = 200000, last = PLAIN_SIZE - 5000;
	unsigned skew, len;

	if (!mk_host("plain fill", 0, 0) || !check(plain, 1, 0, 100000) ||
	    !check(plain, 2, last, 5000))
		return 0;
	mk_pass("ivshmem-plain has the host's bytes at both ends of 16 MiB");
	if (!put(plain, 3, 50001, 40002) || !put(plain, 4, last + 4001, 999))
		return 0;
	for (skew = 0; skew < 4; skew++)
		for (len = 1; len < 10; len++, at += 16)
			if (!put(plain, (mk_u32)at, at + skew, len) ||
			    !check(plain, (mk_u32)at, at + skew, len))
				return 0;
	return mk_host("plain check", 0, 0) &&
	       mk_pass("ivshmem-plain writes of 1 to 40002 bytes at any alignment");
}

static int
bell_memory(void)
{
	return mk_host("doorbell fill", 0, 0) && check(bell, 5, 4096, 70000) &&
	       put(bell, 6, BELL_SIZE - 9001, 9001) && mk_host("doorbell check", 0, 0) &&
	       mk_pass("ivshmem-doorbell memory shared both ways");
}

static int
refusals(void)
{
	static const struct { int bell; mk_u32 op; unsigned long at, len; unsigned want; }
	bad[] = {
		{ 0, UDI_GIO_OP_WRITE, PLAIN_SIZE, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, UDI_GIO_OP_WRITE, PLAIN_SIZE - 3, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, UDI_GIO_OP_READ, 1UL << 32, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, UDI_GIO_OP_READ, 0xFFFFFFFF, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, UDI_GIO_OP_WRITE, BELL_SIZE - 1, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, UDI_GIO_OP_WRITE, PLAIN_SIZE, 0, UDI_OK },
		{ 0, IVSHMEM_OP_INFO, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, IVSHMEM_OP_RING, 0, 3, UDI_STAT_NOT_UNDERSTOOD },
		{ 1, IVSHMEM_OP_RING, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ 0, IVSHMEM_OP_RING, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ 1, UDI_GIO_OP_CUSTOM + 9, 0, 0, UDI_STAT_NOT_SUPPORTED }
	};
	unsigned k, st;

	memset(buf, 0, sizeof buf);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(bad[k].bell ? bell : plain, bad[k].op, bad[k].at, buf,
			    bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("ivshmem refusal %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	return mk_pass("ivshmem bad ranges, lengths and operations refused");
}

static int
ring_host(void)
{
	static const mk_u8 order[4] = { 2, 0, 3, 1 };
	char line[16] = "rang 0";
	unsigned k, st;

	for (k = 0; k < 4; k++) {
		if ((st = ring(PEER, order[k])) != UDI_OK)
			return mk_fail("ivshmem-doorbell: ring status %x", st);
		line[5] = (char)('0' + order[k]);
		if (!mk_host(line, 0, 0))
			return 0;
	}
	/* The device ignores the first two. The third is not a vector, and the
	 * device would take it for vector 0. */
	if (ring(PEER + 1, 0) != UDI_OK || ring(0xFFFF, 1) != UDI_OK ||
	    ring(PEER, 256) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("ivshmem-doorbell: status of a ring for nobody");
	return mk_host("rang nobody", 0, 0) && mk_pass("ivshmem-doorbell rings the host");
}

static int
host_rings(void)
{
	char line[16];
	unsigned v, before, n = 0;

	for (v = 0; v < heard; v = v < 3 ? v + 1 : v < 254 ? v + 63 : v + 1) {
		before = mk_gio_events(bell, 0);
		line[0] = 'r', line[1] = 'i', line[2] = 'n', line[3] = 'g', line[4] = ' ';
		line[5] = (char)('0' + v / 100);
		line[6] = (char)('0' + v / 10 % 10);
		line[7] = (char)('0' + v % 10);
		line[8] = 0;
		if (!mk_host(line, 0, 0) || !event(before, v))
			return 0;
		n++;
	}
	before = mk_gio_events(bell, 0);
	mk_udi_run(100);
	if (mk_gio_events(bell, 0) != before)
		return mk_fail("ivshmem-doorbell: an event without a ring");
	return mk_host("ring done", 0, 0) &&
	       mk_pass("ivshmem-doorbell event for each of %u vectors, up to %u", n, heard - 1);
}

static int
echo(void)
{
	mk_u8 w[4];
	mk_u32 i, x, before;
	unsigned long heap = 0;

	if (!mk_host("echo", 0, 0))
		return 0;
	for (i = 0; i < ROUNDS; i++) {
		if (i == 1)
			heap = mk_udi_heap_used();
		x = i * 0x10003 + 7;
		put_le32(w, x);
		before = mk_gio_events(bell, 0);
		if (mk_gio(bell, UDI_GIO_OP_WRITE, 64, w, 4, MS) != UDI_OK ||
		    ring(PEER, 1) != UDI_OK || !event(before, 1))
			return mk_fail("ivshmem-doorbell: round %u", i);
		if (mk_gio(bell, UDI_GIO_OP_READ, 68, w, 4, MS) != UDI_OK || le32(w) != x * x)
			return mk_fail("ivshmem-doorbell: round %u: %u, not %u", i, le32(w),
				       x * x);
	}
	if (mk_udi_heap_used() > heap)
		return mk_fail("ivshmem-doorbell: heap %lu -> %lu in %u rounds", heap,
			       mk_udi_heap_used(), ROUNDS - 1);
	return mk_pass("ivshmem-doorbell %u requests answered by the host", ROUNDS);
}

static int
peers_change(void)
{
	char reply[8] = "";
	int i;

	if (!mk_host("replace", 0, 0))
		return 0;
	for (i = 0; i < 100 && reply[0] != 'y'; i++)
		if (ring(LATE_PEER, 1) != UDI_OK ||
		    !mk_host("rang the new peer", reply, sizeof reply))
			return mk_fail("ivshmem-doorbell: ring of the new peer");
	if (reply[0] != 'y' || ring(PEER, 1) != UDI_OK)
		return mk_fail("ivshmem-doorbell: the new peer hears nothing");
	return mk_host("rang the old peer", 0, 0) &&
	       mk_pass("ivshmem-doorbell follows peers that come and go");
}

/* One long request runs, IVSHMEM_QUEUE wait and the next one is refused. */
static int
queue(void)
{
	unsigned st, want;
	mk_u64 end = mk_ticks + MS;
	int k;

	for (k = 0; k < IVSHMEM_QUEUE + 2; k++)
		if (mk_gio_start(plain, k, UDI_GIO_OP_READ, 0, big, BIG) != 0)
			return mk_fail("ivshmem queue: request %d not sent", k);
	for (k = 0; k < IVSHMEM_QUEUE + 2; k++) {
		while (!mk_gio_done(plain, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("ivshmem queue: no answer to request %d", k);
			mk_udi_run(1);
		}
		want = k <= IVSHMEM_QUEUE ? UDI_OK : UDI_STAT_BUSY;
		if (st != want)
			return mk_fail("ivshmem queue: request %d: status %x, not %x", k, st,
				       want);
	}
	return mk_pass("ivshmem queue of %d requests", IVSHMEM_QUEUE + 1);
}

/* Unbind both while they have a long write running and others waiting. */
static int
unbind(void)
{
	const mk_pci_dev_t *d = mk_pci_by_id(0x1af4, 0x1110, 1);
	unsigned long heap = mk_udi_heap_used();
	char line[32] = "unbinding ";
	unsigned st, off, control;
	mk_u64 bar1 = d->bar[1].base;
	mk_u64 end;
	int k, u, n[2] = { 0, 0 };

	for (k = 0; k < 8; k++)
		line[10 + k] = "0123456789abcdef"[bar1 >> (28 - 4 * k) & 15];
	line[18] = 0;
	if (!mk_host(line, 0, 0))
		return 0;
	memset(big, 0x5A, sizeof big);
	for (u = 0; u < 2; u++)
		for (k = 0; k < IVSHMEM_QUEUE + 2; k++)
			if (mk_gio_start(u, k, UDI_GIO_OP_WRITE, 0, big, BIG) != 0)
				return mk_fail("ivshmem unbind: request %d not sent", k);
	/* The last one finds the queue full. Then the others are in the driver. */
	end = mk_ticks + MS;
	for (u = 0; u < 2; u++) {
		while (!mk_gio_done(u, IVSHMEM_QUEUE + 1, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("ivshmem unbind: unit %d answers nothing", u);
			mk_udi_poll();
		}
		if (st != UDI_STAT_BUSY)
			return mk_fail("ivshmem unbind: status %x, not busy", st);
	}
	if (!mk_unbind("udi_ivshmem", MS) || !mk_unbind("udi_ivshmem", MS))
		return mk_fail("ivshmem unbind did not finish");
	for (u = 0; u < 2; u++)
		for (k = 0; k <= IVSHMEM_QUEUE; k++) {
			if (!mk_gio_done(u, k, &st, 0))
				return mk_fail("ivshmem unbind: unit %d kept request %d", u, k);
			if (st == UDI_STAT_TERMINATED)
				n[u]++;
			else if (st != UDI_OK || n[u] != 0)
				return mk_fail("ivshmem unbind: status %x", st);
		}
	for (off = mk_pci_read(d->bdf, 0x34, 1); off && mk_pci_read(d->bdf, off, 1) != 0x11;)
		off = mk_pci_read(d->bdf, off + 1, 1);
	control = mk_pci_read(d->bdf, off + 2, 2);
	if (n[0] < 2 || n[1] < 2 || (control & 0xC000) != 0x4000 || mk_bound("udi_ivshmem") ||
	    mk_bound("giomap") || mk_udi_heap_used() >= heap)
		return mk_fail("ivshmem unbind: %d and %d terminated, MSI-X %x, %d bound, heap %lu -> %lu",
			       n[0], n[1], control, mk_bound("udi_ivshmem"), heap, mk_udi_heap_used());
	return mk_host("unbound", 0, 0) &&
	       mk_pass("ivshmem unbound, %d and %d of %d requests terminated, heap %lu -> %lu",
		       n[0], n[1], IVSHMEM_QUEUE + 1, heap, mk_udi_heap_used());
}

static void
setup(void)
{
	save_bars(bars[0], 0);
	save_bars(bars[1], 1);
}

static void
test(void)
{
	const char *variant = mk_variant();

	mk_udi_report();
	vectors = variant[0] == 'm' ? IVSHMEM_VECTORS : 4;
	heard = variant[0] == 'f' ? 2 : vectors;
	plain = mk_gio_size(0) == PLAIN_SIZE ? 0 : 1;
	bell = !plain;
	if (mk_gio_units() != 2 || mk_gio_size(plain) != PLAIN_SIZE ||
	    mk_gio_size(bell) != BELL_SIZE) {
		mk_fail("ivshmem: %d units of %lu and %lu bytes", mk_gio_units(),
			mk_gio_size(0), mk_gio_size(1));
		return;
	}
	(void)(info() && bars_kept() && plain_memory() && bell_memory() && refusals() &&
	       ring_host() && host_rings() && echo() && peers_change() && queue() &&
	       unbind());
}

MK_GROUP = { .name = "ivshmem", .test = test, .setup = setup };
