/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's edu device through udi_edu and the shared GIO client. drive.py looks
 * at the device's registers and at the DMA page from outside. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "edu_gio.h"

#define MS	5000UL
#define HALF	(EDU_MEM_SIZE / 2)
/* The interrupt registers, as words of BAR 0 */
#define EDU_STATUS	(0x24 / 4)
#define EDU_RAISE	(0x60 / 4)
#define EDU_ACK		(0x64 / 4)

static mk_u8 out[EDU_MEM_SIZE + 1], in[EDU_MEM_SIZE + 1];
static const mk_pci_dev_t *edu;

static void
fill(mk_u8 *p, mk_u32 seed, unsigned len)
{
	unsigned i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, i);
}

static mk_u32
le32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

/* One of the two word operations: 1 if the device's answer is as expected. */
static int
word_op(unsigned op, const char *what, mk_u32 arg, mk_u32 want)
{
	mk_u8 w[4];
	unsigned st;
	int i;

	for (i = 0; i < 4; i++)
		w[i] = (mk_u8)(arg >> 8 * i);
	st = mk_gio(0, op, 0, w, 4, MS);
	if (st != UDI_OK || le32(w) != want)
		return mk_fail("edu %s(%x): status %x, %x instead of %x", what, arg, st,
			       le32(w), want);
	return 1;
}

static int
factorials(void)
{
	static const mk_u8 n[] = { 0, 1, 2, 5, 12, 13, 20 };
	unsigned k, i;
	mk_u32 f;

	for (k = 0; k < sizeof n; k++) {
		for (f = 1, i = 2; i <= n[k]; i++)
			f *= i;			/* the device wraps too */
		if (!word_op(EDU_OP_FACTORIAL, "factorial", n[k], f))
			return 0;
	}
	return 1;
}

static int
write_mem(mk_u32 seed, unsigned at, unsigned len)
{
	unsigned st;

	fill(out, seed, len);
	st = mk_gio(0, UDI_GIO_OP_WRITE, at, out, len, MS);
	return st == UDI_OK || mk_fail("edu DMA: write of %u bytes at %u: status %x", len, at, st);
}

/* The device's whole buffer must equal want. */
static int
same_mem(const mk_u8 *want)
{
	unsigned st, i;

	memset(in, 0xEE, sizeof in);
	st = mk_gio(0, UDI_GIO_OP_READ, 0, in, EDU_MEM_SIZE, MS);
	if (st != UDI_OK)
		return mk_fail("edu DMA: read status %x", st);
	for (i = 0; i < EDU_MEM_SIZE; i++)
		if (in[i] != want[i])
			return mk_fail("edu DMA: %u bytes at 0, byte %u is %02x, not %02x",
				       EDU_MEM_SIZE, i, in[i], want[i]);
	return 1;
}

/* ---- the checks, in order ------------------------------------------------------ */

/* The neighbours on the bus: a function with an I/O BAR and one with a large
 * 64-bit BAR. This tests the kernel's PCI code, not a driver. */
static int
neighbours(void)
{
	const mk_pci_dev_t *io = mk_pci_by_id(0x1b36, 0x0005, 0);
	const mk_pci_dev_t *mem = mk_pci_by_id(0x1af4, 0x1110, 0);
	volatile mk_u32 *p;
	mk_u64 size;
	char name[7];
	unsigned i;

	if (!io || !mem || !io->bar[1].io || !io->bar[1].size)
		return mk_fail("PCI: pci-testdev or ivshmem is missing");
	mk_pci_write(io->bdf, 4, 2, mk_pci_read(io->bdf, 4, 2) | 1);
	mk_outb((mk_u16)io->bar[1].base, 0);		/* select test 0 */
	for (i = 0; i < 6; i++)				/* its name */
		name[i] = (char)mk_inb((mk_u16)(io->bar[1].base + 16 + i));
	name[6] = 0;
	if (memcmp(name, "portio", 6) != 0)
		return mk_fail("PCI: I/O BAR reads \"%s\"", name);

	size = mem->bar[2].size;
	if (size != 128UL << 20 || (mk_pci_read(mem->bdf, 0x18, 4) & 6) != 4)
		return mk_fail("PCI: ivshmem BAR 2 is %lx bytes", size);
	mk_pci_write(mem->bdf, 4, 2, mk_pci_read(mem->bdf, 4, 2) | 2);
	p = mk_mmio_map(mem->bar[2].base, size);
	if (!p)
		return mk_fail("PCI: cannot map ivshmem BAR 2");
	p[0] = 0x600DF00D;
	p[size / 4 - 1] = 0xCAFE0001;
	mk_pci_write(mem->bdf, 4, 2, mk_pci_read(mem->bdf, 4, 2) & ~2U);
	mk_pci_write(mem->bdf, 4, 2, mk_pci_read(mem->bdf, 4, 2) | 2);
	if (p[0] != 0x600DF00D || p[size / 4 - 1] != 0xCAFE0001)
		return mk_fail("PCI: ivshmem reads %x and %x", p[0], p[size / 4 - 1]);
	return mk_pass("PCI function %u of a slot, next to an I/O BAR and a 128 MiB 64-bit BAR",
		       edu->bdf & 7);
}

static int
liveness(void)
{
	return word_op(EDU_OP_INVERT, "invert", 0, 0xFFFFFFFF) &&
	       word_op(EDU_OP_INVERT, "invert", 0x0F1E2D3C, 0xF0E1D2C3) &&
	       mk_host("liveness 0f1e2d3c", 0, 0) &&
	       mk_pass("edu liveness register inverts");
}

static int
factorial(void)
{
	mk_u64 before = mk_irq_count(edu->irq);

	if (!factorials())
		return 0;
	if (mk_irq_count(edu->irq) == before)
		return mk_fail("edu factorial: no interrupt on line %d", edu->irq);
	return mk_pass("edu factorial of 7 numbers, %lu interrupts",
		       mk_irq_count(edu->irq) - before);
}

static int
dma(void)
{
	mk_u64 before = mk_irq_count(edu->irq);
	static mk_u8 want[EDU_MEM_SIZE];

	if (!write_mem(1, 0, EDU_MEM_SIZE) || !mk_host("written 1", 0, 0))
		return 0;
	fill(want, 1, EDU_MEM_SIZE);
	if (!same_mem(want))
		return 0;
	/* Two halves, so that no byte of the driver's page is right before the
	 * device has written it. */
	fill(want, 2, HALF);
	fill(want + HALF, 3, HALF);
	if (!write_mem(2, 0, HALF) || !write_mem(3, HALF, HALF) || !same_mem(want) ||
	    !mk_host("read 2 3", 0, 0))
		return 0;
	if (mk_irq_count(edu->irq) == before)
		return mk_fail("edu DMA: no interrupt on line %d", edu->irq);
	return mk_pass("edu DMA of 4096 bytes both ways, %lu interrupts",
		       mk_irq_count(edu->irq) - before);
}

static int
pieces(void)
{
	static const struct { mk_u16 at, len; } piece[] = {
		{ 0, 1 }, { 1, 7 }, { 1000, 101 }, { 2047, 2 }, { 4095, 1 }
	};
	static mk_u8 want[EDU_MEM_SIZE];
	unsigned k;

	fill(want, 9, EDU_MEM_SIZE);
	if (!write_mem(9, 0, EDU_MEM_SIZE))
		return 0;
	for (k = 0; k < 5; k++) {
		if (!write_mem(10 + k, piece[k].at, piece[k].len))
			return 0;
		fill(want + piece[k].at, 10 + k, piece[k].len);
	}
	return same_mem(want) && mk_pass("edu DMA of 1 to 101 bytes leaves the neighbours alone");
}

static int
refusals(void)
{
	static const struct { mk_u32 op; unsigned long at, len; unsigned want; } bad[] = {
		{ UDI_GIO_OP_WRITE, 0, EDU_MEM_SIZE + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1, EDU_MEM_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, EDU_MEM_SIZE, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1UL << 32, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0xFFFFFFFF, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ EDU_OP_FACTORIAL, 0, 3, UDI_STAT_NOT_UNDERSTOOD },
		{ EDU_OP_INVERT, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, EDU_MEM_SIZE, 0, UDI_OK }
	};
	static mk_u8 want[EDU_MEM_SIZE];
	unsigned k, st;

	memcpy(want, in, sizeof want);		/* as last read and checked */
	memset(out, 0x77, sizeof out);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(0, bad[k].op, bad[k].at, out, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("edu refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	return same_mem(want) && mk_pass("edu bad ranges, lengths and operations refused");
}

/* One request runs, EDU_QUEUE wait and the next one is turned away. */
static int
queue(void)
{
	static mk_u8 w[EDU_QUEUE + 2][4];
	unsigned long actual;
	unsigned st, want;
	mk_u64 end = mk_ticks + MS;
	int k;

	for (k = 0; k < EDU_QUEUE + 2; k++) {
		w[k][0] = (mk_u8)k;
		if (mk_gio_start(0, k, EDU_OP_FACTORIAL, 0, w[k], 4) != 0)
			return mk_fail("edu queue: request %d not sent", k);
	}
	for (k = 0; k < EDU_QUEUE + 2; k++) {
		while (!mk_gio_done(0, k, &st, &actual)) {
			if (mk_ticks > end)
				return mk_fail("edu queue: no answer to request %d", k);
			mk_udi_run(1);
		}
		want = k <= EDU_QUEUE ? UDI_OK : UDI_STAT_BUSY;
		if (st != want)
			return mk_fail("edu queue: request %d: status %x, not %x", k, st, want);
	}
	return le32(w[EDU_QUEUE]) == 40320 ? mk_pass("edu queue of %d requests", EDU_QUEUE + 1) :
	       mk_fail("edu queue: 8! is %u", le32(w[EDU_QUEUE]));
}

/* With INTx off in the PCI command register, only the timer can tell. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(edu->bdf, 4, 2);
	mk_u64 start = mk_ticks, irqs = mk_irq_count(edu->irq);
	int ok;

	mk_pci_write(edu->bdf, 4, 2, cmd | 0x400);
	ok = word_op(EDU_OP_FACTORIAL, "factorial", 6, 720) && write_mem(20, 0, 64);
	irqs = mk_irq_count(edu->irq) - irqs;
	mk_pci_write(edu->bdf, 4, 2, cmd);	/* the pending one arrives now */
	if (!ok)
		return 0;
	if (irqs != 0 || mk_ticks - start < 1900)
		return mk_fail("edu without INTx: %lu interrupts, %lu ms", irqs,
			       mk_ticks - start);
	mk_pass("edu finishes without interrupts, by the timer");

	start = mk_ticks;
	if (!factorials())
		return 0;
	if (mk_ticks - start > 1000)
		return mk_fail("edu needed %lu ms with interrupts back on", mk_ticks - start);
	return mk_pass("edu interrupts work again");
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st[3] = { 0, 0, 0 };
	volatile mk_u32 *command;
	mk_u32 running;
	int k;

	command = (volatile mk_u32 *)((mk_u8 *)mk_mmio_map(edu->bar[0].base, 0x1000) + 0x98);
	for (k = 0; k < 3; k++)
		if (mk_gio_start(0, k, UDI_GIO_OP_WRITE, 0, out, EDU_MEM_SIZE) != 0)
			return mk_fail("edu unbind: request %d not sent", k);
	(void)mk_udi_poll();			/* the first goes to the device */
	running = *command & 1;
	if (!mk_unbind("udi_edu", MS))
		return mk_fail("edu unbind did not finish");
	for (k = 0; k < 3; k++)
		if (!mk_gio_done(0, k, &st[k], 0) || st[k] != UDI_STAT_TERMINATED)
			return mk_fail("edu unbind: request %d: status %x", k, st[k]);
	if (!running || (*command & 1) || mk_bound("udi_edu") || mk_bound("giomap") ||
	    mk_udi_heap_used() + EDU_MEM_SIZE > heap)
		return mk_fail("edu unbind: DMA running %u -> %u, %d bound, heap %lu -> %lu",
			       running, *command & 1, mk_bound("udi_edu"), heap,
			       mk_udi_heap_used());
	return mk_pass("edu unbound during DMA, 3 requests terminated");
}

/* The kernel has the line to itself: UDI does not run. */
static int
line_again(void)
{
	mk_u64 end = mk_ticks + MS;

	while (!(mk_irq_take() & 1U << edu->irq)) {
		if (mk_ticks > end)
			return 0;
		mk_idle();
	}
	return 1;
}

/* INTx is a level. While the first interrupt is handled, the device raises a
 * second bit, so the line stays up when the first one is acknowledged. There
 * must be another interrupt, and none after the last bit. This tests the
 * kernel, not a driver. */
static int
level(void)
{
	volatile mk_u32 *regs = mk_mmio_map(edu->bar[0].base, 0x1000);
	unsigned round;
	mk_u64 start;

	mk_pci_write(edu->bdf, 4, 2, mk_pci_read(edu->bdf, 4, 2) | 2);
	mk_irq_claim(edu->irq, 1);
	for (round = 0; round < 3; round++) {
		regs[EDU_RAISE] = 1;
		if (!line_again())
			return mk_fail("line %d: no interrupt", edu->irq);
		regs[EDU_RAISE] = 2;
		regs[EDU_ACK] = 1;
		mk_irq_unmask(edu->irq);
		if (!line_again())
			return mk_fail("line %d: no second interrupt, status %x", edu->irq,
				       regs[EDU_STATUS]);
		regs[EDU_ACK] = 2;
		mk_irq_unmask(edu->irq);
		for (start = mk_ticks; mk_ticks < start + 20; mk_idle())
			if (mk_irq_take() & 1U << edu->irq)
				return mk_fail("line %d: interrupt without a cause", edu->irq);
	}
	mk_irq_release(edu->irq);
	return mk_pass("a line that stays up interrupts again, three times");
}

static void
test(void)
{
	mk_udi_report();
	edu = mk_pci_by_id(0x1234, 0x11e8, 0);
	if (!edu || mk_gio_units() != 1 || mk_gio_size(0) != EDU_MEM_SIZE) {
		mk_fail("edu: %d unit(s) of %lu bytes", mk_gio_units(), mk_gio_size(0));
		return;
	}
	(void)(neighbours() && liveness() && factorial() && dma() && pieces() &&
	       refusals() && queue() && no_interrupt() && unbind() && level());
}

MK_GROUP = { .name = "edu", .test = test };
