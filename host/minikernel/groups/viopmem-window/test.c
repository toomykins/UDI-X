/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* virtio-pmem through the build of udi_viopmem that reads and writes the
 * memory itself. That needs a host that publishes the memory as register set
 * 0 of the device, which no UDI-X host does. setup() plays that part here. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "viopmem_gio.h"

#define MS	5000UL
#define START	0x110000000UL		/* memaddr in run.sh */
#define SIZE	(2UL << 20)

static mk_u8 in[SIZE], want[SIZE], out[SIZE];
static const mk_pci_dev_t *dev;

/* The function has no BAR 0. Enter the memory in its place, before the osdep
 * looks at the kernel's table. */
static void
setup(void)
{
	mk_pci_dev_t *d = (mk_pci_dev_t *)mk_pci_by_id(0x1af4, 0x105b, 0);

	if (!d || d->bar[0].size != 0)
		mk_panic("viopmem-window: no device, or it has a BAR 0");
	d->bar[0].base = START;
	d->bar[0].size = SIZE;
}

static void
fill(mk_u8 *p, mk_u32 seed, unsigned long len)
{
	unsigned long i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, (mk_u32)i);
}

/* Read everything in one request and compare it. */
static int
same(const char *what)
{
	unsigned long i;
	unsigned st;

	memset(in, 0xEE, SIZE);
	st = mk_gio(0, UDI_GIO_OP_READ, 0, in, SIZE, 4 * MS);
	if (st != UDI_OK)
		return mk_fail("pmem %s: read status %x", what, st);
	for (i = 0; i < SIZE; i++)
		if (in[i] != want[i])
			return mk_fail("pmem %s: byte %lu is %02x, not %02x", what, i,
				       in[i], want[i]);
	return 1;
}

static int
contents(void)
{
	fill(want, 1, SIZE);
	return same("contents") && mk_pass("pmem READ of the file's %lu bytes", SIZE);
}

static int
pieces(void)
{
	static const struct { mk_u32 at, len; } p[] = {		/* see drive.py */
		{ 0, 1 }, { 1, 2 }, { 3, 1 }, { 4094, 3 }, { 5001, 2048 },
		{ 8192, 2048 }, { 10243, 2049 }, { 20002, 6 }, { 65535, 300001 },
		{ SIZE - 7, 7 }
	};
	mk_u64 irqs = mk_irq_count(dev->irq);
	unsigned k, st;

	for (k = 0; k < sizeof p / sizeof p[0]; k++) {
		fill(out, 10 + k, p[k].len);
		memcpy(want + p[k].at, out, p[k].len);
		st = mk_gio(0, UDI_GIO_OP_WRITE, p[k].at, out, p[k].len, MS);
		if (st != UDI_OK)
			return mk_fail("pmem WRITE %u: status %x", k, st);
	}
	st = mk_gio(0, VIOPMEM_OP_FLUSH, 0, 0, 0, MS);
	irqs = mk_irq_count(dev->irq) - irqs;
	if (st != UDI_OK || irqs == 0)
		return mk_fail("pmem flush: status %x, %lu interrupts", st, irqs);
	if (!mk_host("written", 0, 0) || !same("pieces"))
		return 0;
	mk_pass("pmem WRITE of %u pieces and a flush", k);
	for (k = 0; k < sizeof p / sizeof p[0]; k++) {
		st = mk_gio(0, UDI_GIO_OP_READ, p[k].at, in, p[k].len, MS);
		if (st != UDI_OK || memcmp(in, want + p[k].at, p[k].len) != 0)
			return mk_fail("pmem READ %u: status %x or wrong data", k, st);
	}
	return mk_pass("pmem READ of the same pieces");
}

static int
refusals(void)
{
	static const struct { unsigned op; unsigned long at, len; unsigned want; } bad[] = {
		{ UDI_GIO_OP_WRITE, 0, SIZE + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1, SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, SIZE, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1UL << 32, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0xFFFFFFFF, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, SIZE, 0, UDI_OK }
	};
	static mk_u8 buf[SIZE + 1];
	unsigned k, st;

	memset(buf, 0x77, sizeof buf);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(0, bad[k].op, bad[k].at, buf, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("pmem refusal %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	return same("refusals") && mk_pass("pmem refuses bad ranges and changes nothing");
}

/* The driver promises to take one and VIOPMEM_QUEUE more. This host copies at
 * once, so all of them may succeed. */
static int
queue(void)
{
	static mk_u8 r[MK_GIO_SLOTS][4096];
	mk_u64 end = mk_ticks + MS;
	unsigned st, ok = 0, busy = 0;
	int k;

	for (k = 0; k < MK_GIO_SLOTS; k++)
		if (mk_gio_start(0, k, UDI_GIO_OP_READ, 4096UL * k, r[k], 4096) != 0)
			return mk_fail("pmem queue: request %d not sent", k);
	for (k = 0; k < MK_GIO_SLOTS; k++) {
		while (!mk_gio_done(0, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("pmem queue: no answer to request %d", k);
			mk_udi_run(1);
		}
		if (st == UDI_STAT_BUSY)
			busy++;
		else if (st == UDI_OK && memcmp(r[k], want + 4096UL * k, 4096) == 0)
			ok++;
		else
			return mk_fail("pmem queue: request %d: status %x", k, st);
	}
	mk_printf("pmem queue: %u done, %u refused\n", ok, busy);
	if (ok < VIOPMEM_QUEUE + 1)
		return mk_fail("pmem queue: only %u requests done", ok);
	return mk_pass("pmem answers %d READs sent at once", MK_GIO_SLOTS);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st;
	int k, done = 0, terminated = 0;

	for (k = 0; k < 4; k++)
		if (mk_gio_start(0, k, UDI_GIO_OP_READ, 0, in, SIZE) != 0)
			return mk_fail("pmem unbind: request %d not sent", k);
	if (!mk_unbind("viopmem", 4 * MS))
		return mk_fail("pmem unbind did not finish");
	for (k = 0; k < 4; k++) {
		if (!mk_gio_done(0, k, &st, 0))
			return mk_fail("pmem unbind: no answer to request %d", k);
		done += st == UDI_OK;
		terminated += st == UDI_STAT_TERMINATED;
	}
	mk_printf("pmem unbind: %d done, %d terminated\n", done, terminated);
	if (done + terminated != 4 || mk_bound("viopmem") || mk_bound("giomap") ||
	    mk_udi_heap_used() >= heap)
		return mk_fail("pmem unbind: %d bound, heap %lu -> %lu",
			       mk_bound("viopmem"), heap, mk_udi_heap_used());
	return mk_pass("pmem unbind answers 4 large reads");
}

static void
test(void)
{
	mk_udi_report();
	dev = mk_pci_by_id(0x1af4, 0x105b, 0);
	if (mk_gio_units() != 1 || mk_gio_size(0) != SIZE) {
		mk_fail("pmem: %d unit(s) of %lu bytes", mk_gio_units(), mk_gio_size(0));
		return;
	}
	(void)(contents() && pieces() && refusals() && queue() && unbind());
}

MK_GROUP = { .name = "viopmem-window", .test = test, .setup = setup };
