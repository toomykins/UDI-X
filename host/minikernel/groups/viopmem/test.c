/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two virtio-pmem devices through udi_viopmem and the shared GIO client. The
 * test uses the memory as a file system with direct access would: it maps the
 * range that the driver reports, stores to it and asks the driver to flush.
 * drive.py looks at the file behind it. */
#include <stdarg.h>
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "viopmem_gio.h"

#define MS	5000UL
#define SIZE	(2UL << 20)

static const mk_pci_dev_t *dev[2];
static mk_u8 *mem;			/* the first device's range */

static mk_u64
le64(const mk_u8 *b)
{
	mk_u64 v = 0;
	int i;

	for (i = 8; i-- > 0;)
		v = v << 8 | b[i];
	return v;
}

static void
print(char *buf, unsigned long size, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(buf, size, fmt, ap);
	va_end(ap);
}

static unsigned
flush(int unit)
{
	return mk_gio(unit, VIOPMEM_OP_FLUSH, 0, 0, 0, MS);
}

/* Bit 10 of the command register is INTx disable. */
static void
intx(const mk_pci_dev_t *d, int on)
{
	mk_u32 cmd = mk_pci_read(d->bdf, 4, 2) & ~0x400U;

	mk_pci_write(d->bdf, 4, 2, on ? cmd : cmd | 0x400);
}

/* n requests from slot 0 on. Each must end with the status in want[]. */
static int
answers(const char *what, int n, const unsigned *want, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	unsigned st;
	int k;

	for (k = 0; k < n; k++) {
		while (!mk_gio_done(0, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("pmem %s: no answer to request %d", what, k);
			mk_udi_run(1);
		}
		if (st != want[k])
			return mk_fail("pmem %s: request %d: status %x, not %x", what, k,
				       st, want[k]);
	}
	return 1;
}

static int
send_flushes(int n)
{
	int k;

	for (k = 0; k < n; k++)
		if (mk_gio_start(0, k, VIOPMEM_OP_FLUSH, 0, 0, 0) != 0)
			return mk_fail("pmem: flush %d not sent", k);
	return 1;
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
geometry(void)
{
	mk_u64 start[2], size[2];
	mk_u8 g[VIOPMEM_GEOMETRY_SIZE];
	char text[64];
	unsigned st;
	int u;

	for (u = 0; u < 2; u++) {
		st = mk_gio(u, VIOPMEM_OP_GEOMETRY, 0, g, sizeof g, MS);
		if (st != UDI_OK)
			return mk_fail("pmem geometry of %d: status %x", u, st);
		start[u] = le64(g);
		size[u] = le64(g + 8);
		print(text, sizeof text, "range %lx %lx", start[u], size[u]);
		if (!mk_host(text, 0, 0))
			return 0;
	}
	if (size[0] != SIZE)
		return mk_fail("pmem geometry: %lx bytes", size[0]);
	mem = mk_mmio_map(start[0], size[0]);
	if (!mem)
		return mk_fail("pmem: cannot map %lx", start[0]);
	return mk_pass("pmem geometry of two devices");
}

/* What the host has put into the file. */
static int
contents(void)
{
	mk_u32 i;

	for (i = 0; i < SIZE; i++)
		if (mem[i] != mk_pattern(1, i))
			return mk_fail("pmem contents: byte %u is %02x", i, mem[i]);
	return mk_pass("pmem has the %lu bytes of the file", SIZE);
}

static int
store_and_flush(void)
{
	static const struct { mk_u32 at, len, seed; } s[] = {	/* see drive.py */
		{ 0, 1, 2 }, { 4093, 10, 3 }, { 65536, 70000, 4 }, { SIZE - 5, 5, 5 }
	};
	mk_u64 irqs = mk_irq_count(dev[0]->irq);
	char reply[40];
	unsigned k, st;
	mk_u32 i;

	for (k = 0; k < sizeof s / sizeof s[0]; k++)
		for (i = 0; i < s[k].len; i++)
			mem[s[k].at + i] = mk_pattern(s[k].seed, i);
	st = flush(0);
	irqs = mk_irq_count(dev[0]->irq) - irqs;
	if (st != UDI_OK || irqs == 0)
		return mk_fail("pmem flush: status %x, %lu interrupts", st, irqs);
	if (!mk_host("stored", reply, sizeof reply))
		return 0;
	if (memcmp(reply, "same", 5) != 0)
		return mk_fail("pmem file: %s", reply);
	return mk_pass("pmem flush of 4 stores, %lu interrupts", irqs);
}

static int
failure(void)
{
	unsigned a = flush(1), b = flush(1);

	if (a != UDI_STAT_HW_PROBLEM || b != UDI_STAT_HW_PROBLEM)
		return mk_fail("pmem without a file: status %x and %x", a, b);
	return mk_host("failed", 0, 0) &&
	       mk_pass("pmem reports that the device could not flush");
}

static int
refusals(void)
{
	static const struct { unsigned op, len, want; } bad[] = {
		{ UDI_GIO_OP_READ, 16, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 16, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, UDI_STAT_NOT_SUPPORTED },
		{ VIOPMEM_OP_GEOMETRY, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOPMEM_OP_GEOMETRY, 15, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOPMEM_OP_GEOMETRY, 17, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOPMEM_OP_FLUSH, 4, UDI_STAT_NOT_UNDERSTOOD }
	};
	static mk_u8 buf[17];
	unsigned k, st;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(0, bad[k].op, 0, buf, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("pmem refusal %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	return mk_pass("pmem refuses what it does not support");
}

/* Without INTx the driver cannot see that a flush is done until its timer
 * looks. So the first flush keeps the device busy for a second, seven wait and
 * the ninth is refused. The seven then share a request, for another second.
 * run.sh counts the requests that QEMU has seen. */
static int
no_interrupt(void)
{
	static const unsigned want[VIOPMEM_FLUSHES + 1] = {
		[VIOPMEM_FLUSHES] = UDI_STAT_BUSY	/* the others UDI_OK, 0 */
	};
	mk_u64 irqs = mk_irq_count(dev[0]->irq), start = mk_ticks;

	intx(dev[0], 0);
	if (!send_flushes(VIOPMEM_FLUSHES + 1) ||
	    !answers("without INTx", VIOPMEM_FLUSHES + 1, want, MS))
		return 0;
	irqs = mk_irq_count(dev[0]->irq) - irqs;
	if (irqs != 0 || mk_ticks - start < 1900)
		return mk_fail("pmem without INTx: %lu interrupts, %lu ms", irqs,
			       mk_ticks - start);
	/* The interrupt that was held back comes now. The driver has to see it
	 * here: in the next check it would make the driver look at its queue
	 * and find a flush that the test wants to stay open. */
	irqs = mk_irq_count(dev[0]->irq);
	intx(dev[0], 1);
	for (start = mk_ticks; mk_irq_count(dev[0]->irq) == irqs; mk_udi_run(1))
		if (mk_ticks - start > MS)
			return mk_fail("pmem with INTx again: no interrupt");
	while (mk_udi_poll())
		;
	return mk_pass("pmem takes %d flushes at once, and ends them without interrupts",
		       VIOPMEM_FLUSHES);
}

/* Again without INTx, so that the device's request is still open. */
static int
unbind(void)
{
	static const unsigned want[3] = {
		UDI_STAT_TERMINATED, UDI_STAT_TERMINATED, UDI_STAT_TERMINATED
	};
	unsigned long heap = mk_udi_heap_used();
	unsigned st;

	intx(dev[0], 0);
	if (!send_flushes(3))
		return 0;
	while (mk_udi_poll())			/* the first goes to the device */
		;
	if (!mk_unbind("viopmem", MS))
		return mk_fail("pmem unbind did not finish");
	if (!answers("unbind", 3, want, 0))
		return 0;
	if (mk_bound("viopmem") != 1 || mk_gio_units() != 1 ||
	    mk_udi_heap_used() + 2 * 4096 > heap)
		return mk_fail("pmem unbind: %d bound, heap %lu -> %lu",
			       mk_bound("viopmem"), heap, mk_udi_heap_used());
	mk_pass("pmem unbound during 3 flushes");

	st = flush(1);
	if (st != UDI_STAT_HW_PROBLEM || !mk_unbind("viopmem", MS) || mk_bound("viopmem"))
		return mk_fail("pmem: the other device: status %x, %d bound", st,
			       mk_bound("viopmem"));
	return mk_pass("pmem: the other device still works and unbinds");
}

/* Without bus mastering QEMU's device finds its queue empty and stops. It says
 * so in its status, but raises no interrupt. The driver has to give up by
 * itself. */
static int
dead(void)
{
	static const unsigned lost[2] = { UDI_STAT_TIMEOUT, UDI_STAT_TIMEOUT };
	mk_u64 start = mk_ticks;
	unsigned st;

	mk_pci_write(dev[0]->bdf, 4, 2, mk_pci_read(dev[0]->bdf, 4, 2) & ~4U);
	if (!send_flushes(2) || !answers("timeout", 2, lost, 40000))
		return 0;
	if (mk_ticks - start < 29000)
		return mk_fail("pmem gave up after %lu ms", mk_ticks - start);
	mk_pass("pmem gives up on a dead device");
	start = mk_ticks;
	st = flush(0);
	if (st != UDI_STAT_HW_PROBLEM || !mk_unbind("viopmem", MS) ||
	    !mk_unbind("viopmem", MS) || mk_bound("viopmem") ||
	    mk_ticks - start > 2000)
		return mk_fail("pmem after the timeout: status %x, %d bound", st,
			       mk_bound("viopmem"));
	return mk_pass("pmem refuses more flushes and unbinds");
}

/* QEMU's device wants a reset when it is notified without a request. It then
 * raises a configuration interrupt. */
static int
needs_reset(void)
{
	volatile mk_u16 *notify;
	mk_u64 irqs = mk_irq_count(dev[1]->irq), end = mk_ticks + 500;
	unsigned st;

	/* the driver's messages show the same place, for queue 0 */
	notify = mk_mmio_map(dev[1]->bar[4].base + 0x3000, 4);
	if (!notify)
		return mk_fail("pmem: cannot map the notify register");
	*notify = 0;
	while (mk_irq_count(dev[1]->irq) == irqs && mk_ticks < end)
		mk_udi_run(1);
	while (mk_udi_poll())
		;
	irqs = mk_irq_count(dev[1]->irq) - irqs;
	st = flush(1);
	if (irqs == 0 || st != UDI_STAT_HW_PROBLEM)
		return mk_fail("pmem reset request: %lu interrupts, status %x", irqs, st);
	return mk_pass("pmem sees that the device needs a reset");
}

static void
test(void)
{
	int i;

	mk_udi_report();
	for (i = 0; i < 2; i++)
		dev[i] = mk_pci_by_id(0x1af4, 0x105b, i);
	if (!dev[0] || !dev[1] || mk_gio_units() != 2 || mk_gio_size(0) != 0) {
		mk_fail("pmem: %d unit(s) of %lu bytes", mk_gio_units(), mk_gio_size(0));
		return;
	}
	if (!geometry())
		return;
	if (memcmp(mk_variant(), "dead", 5) == 0) {
		(void)(needs_reset() && dead());
		return;
	}
	(void)(contents() && store_and_flush() && failure() && refusals() &&
	       no_interrupt() && unbind());
}

MK_GROUP = { .name = "viopmem", .test = test };
