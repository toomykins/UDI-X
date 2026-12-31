/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Parallel ports at fixed addresses of the PC through udi_parport and the shared GIO
 * client. run.sh compares what the printers got. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "parport_gio.h"

#define LPT1	0x378
#define LPT2	0x278
#define LPT3	0x268
#define LPT4	0x3BC			/* where QEMU's model does not work */
#define IRQ1	7
#define IRQ2	5
#define IRQ3	3			/* not declared */
#define STATUS	1
#define CONTROL	2
#define STROBE	0x01
#define INTR	0x10
#define IDLE	0xCC			/* bits 6 and 7 read as ones */
#define BURST	16			/* bytes for one interrupt */

#define MS	5000UL

static mk_u8 text[3][4096];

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

/* The status bits and the driver's byte counter. */
static int
status_is(int unit, mk_u32 want, mk_u32 bytes)
{
	mk_u8 s[PARPORT_STATUS_SIZE];
	unsigned st = mk_gio(unit, PARPORT_OP_STATUS, 0, s, sizeof s, MS);

	if (st != UDI_OK || le32(s) != want || le32(s + 4) != bytes)
		return mk_fail("LPT%d status: %x, lines %x after %u bytes, not %x after %u",
			       unit + 1, st, le32(s), le32(s + 4), want, bytes);
	return 1;
}

static int
print(int unit, mk_u8 *data, unsigned len)
{
	unsigned st = mk_gio(unit, UDI_GIO_OP_WRITE, 0, data, len, MS);

	return st == UDI_OK || mk_fail("LPT%d: write of %u bytes: status %x", unit + 1, len, st);
}

static int
ended(int unit, int slot, unsigned want)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	while (!mk_gio_done(unit, slot, &st, 0)) {
		if (mk_ticks > end)
			return mk_fail("LPT%d: no answer to request %d", unit + 1, slot);
		mk_udi_run(1);
	}
	return st == want || mk_fail("LPT%d: request %d: status %x, not %x", unit + 1, slot, st,
				     want);
}

/* The printer goes busy and stays so: QEMU's does while the strobe is active.
 * That prints the byte on the data lines, so give it a value to look for. */
static void
hold(mk_u16 port, mk_u8 mark)
{
	mk_outb(port, mark);
	mk_outb((mk_u16)(port + CONTROL), IDLE | STROBE);
}

/* ---- the checks, in order ------------------------------------------------------ */

static mk_u32 printed;			/* on LPT1, by the driver */

static int
sizes(void)
{
	static const mk_u16 piece[] = { 1, 15, 16, 17, 32, 100, 1000, 1980 };
	mk_u64 before = mk_irq_count(IRQ1), n;
	unsigned k, at = 0, bursts = 0;

	fill(text[0], 1, 3161);
	for (k = 0; k < sizeof piece / sizeof piece[0]; k++) {
		if (!print(0, text[0] + at, piece[k]))
			return 0;
		at += piece[k];
		bursts += (piece[k] + BURST - 1) / BURST;
	}
	printed = at;
	n = mk_irq_count(IRQ1) - before;
	if (n < bursts)
		return mk_fail("LPT1: %lu interrupts on line %d for %u bursts", n, IRQ1, bursts);
	return status_is(0, 0, printed) &&
	       mk_pass("LPT1: %u bytes in pieces of 1 to 1980, %lu interrupts", at, n);
}

static int
together(void)
{
	static const mk_u16 len[] = { 999, 1500, 700 };
	static const mk_u8 seed[] = { 2, 12, 13 };
	mk_u64 before = mk_irq_count(IRQ2), n;
	int k;

	for (k = 0; k < 3; k++) {
		fill(text[k], seed[k], len[k]);
		/* two requests each, which have to stay in order */
		if (mk_gio_start(k, 0, UDI_GIO_OP_WRITE, 0, text[k], 333) != 0 ||
		    mk_gio_start(k, 1, UDI_GIO_OP_WRITE, 0, text[k] + 333, len[k] - 333U) != 0)
			return mk_fail("LPT%d: requests not sent", k + 1);
	}
	for (k = 0; k < 3; k++)
		if (!ended(k, 0, UDI_OK) || !ended(k, 1, UDI_OK) ||
		    !status_is(k, 0, len[k] + (k == 0 ? printed : 0)))
			return 0;
	printed += len[0];
	n = mk_irq_count(IRQ2) - before;
	if (n < 1500 / BURST)
		return mk_fail("LPT2: %lu interrupts on line %d", n, IRQ2);
	return mk_pass("LPT1, LPT2 (%lu interrupts) and LPT3 (polled) at the same time", n);
}

/* The port without an interrupt must not enable it, not even when it waits. */
static int
polled(void)
{
	mk_u8 waiting;

	if (mk_inb(LPT1 + CONTROL) != IDLE || mk_inb(LPT2 + CONTROL) != IDLE)
		return mk_fail("control %02x and %02x when idle", mk_inb(LPT1 + CONTROL),
			       mk_inb(LPT2 + CONTROL));
	hold(LPT3, 0x44);
	fill(text[2], 14, 40);
	if (mk_gio_start(2, 0, UDI_GIO_OP_WRITE, 0, text[2], 40) != 0)
		return mk_fail("LPT3: request not sent");
	mk_udi_run(50);
	waiting = mk_inb(LPT3 + CONTROL);
	mk_outb(LPT3 + CONTROL, IDLE);
	if (!ended(2, 0, UDI_OK) || !status_is(2, 0, 740))
		return 0;
	if (waiting != (IDLE | STROBE) || mk_irq_count(IRQ3) != 0)
		return mk_fail("LPT3: control %02x while waiting, %lu interrupts", waiting,
			       mk_irq_count(IRQ3));
	return mk_pass("LPT3: polled, waits for a busy printer without the interrupt");
}

static int
refusals(void)
{
	static const struct { unsigned op; unsigned long len; unsigned want; } bad[] = {
		{ UDI_GIO_OP_READ, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, UDI_STAT_NOT_SUPPORTED },
		{ PARPORT_OP_STATUS, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ PARPORT_OP_STATUS, 9, UDI_STAT_NOT_UNDERSTOOD },
		{ PARPORT_OP_STATUS, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ PARPORT_OP_RESET | UDI_GIO_DIR_WRITE, 1, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 0, UDI_OK }
	};
	unsigned k, st;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(0, bad[k].op, 0, text[0], bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("LPT1 refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	return status_is(0, 0, printed) && mk_pass("LPT1: bad operations and sizes refused");
}

/* A busy printer. The driver waits, and nAck, not the timer, wakes it. */
static int
busy(void)
{
	mk_u64 irqs, start;
	unsigned st;

	hold(LPT1, 0x11);
	fill(text[0], 3, 40);
	irqs = mk_irq_count(IRQ1);
	if (mk_gio_start(0, 1, UDI_GIO_OP_WRITE, 0, text[0], 40) != 0)
		return mk_fail("LPT1 busy: request not sent");
	mk_udi_run(350);
	if (mk_gio_done(0, 1, &st, 0) || mk_irq_count(IRQ1) != irqs ||
	    mk_inb(LPT1 + CONTROL) != (IDLE | STROBE | INTR))
		return mk_fail("LPT1 busy: did not wait, control %02x", mk_inb(LPT1 + CONTROL));
	if (!status_is(0, PARPORT_ST_BUSY, printed))
		return 0;
	start = mk_ticks;
	mk_outb(LPT1 + CONTROL, IDLE | INTR);	/* the printer's nAck */
	if (!ended(0, 1, UDI_OK))
		return 0;
	printed += 40;
	irqs = mk_irq_count(IRQ1) - irqs;
	if (irqs < 4)				/* the release and three bursts */
		return mk_fail("LPT1 busy: %lu interrupts, %lu ms", irqs, mk_ticks - start);
	return status_is(0, 0, printed) &&
	       mk_pass("LPT1: a write waits for a busy printer and goes on when it is ready");
}

static int
reset(void)
{
	int k;

	hold(LPT1, 0x22);
	for (k = 1; k <= PARPORT_QUEUE + 2; k++)
		if (mk_gio_start(0, k, UDI_GIO_OP_WRITE, 0, text[0], 40) != 0)
			return mk_fail("LPT1 reset: request %d not sent", k);
	/* one is in progress, PARPORT_QUEUE wait */
	if (!ended(0, PARPORT_QUEUE + 2, UDI_STAT_BUSY))
		return 0;
	mk_udi_run(20);
	if (mk_gio(0, PARPORT_OP_RESET, 0, 0, 0, MS) != UDI_OK)
		return mk_fail("LPT1: reset failed");
	for (k = 1; k <= PARPORT_QUEUE + 1; k++)
		if (!ended(0, k, UDI_STAT_ABORTED))
			return 0;
	fill(text[0], 4, 5);
	if (mk_inb(LPT1 + CONTROL) != IDLE || !status_is(0, 0, printed) || !print(0, text[0], 5))
		return mk_fail("LPT1: not usable after the reset");
	printed += 5;
	return mk_pass("LPT1: a full queue refuses, a reset ends %d writes and frees the printer",
		       PARPORT_QUEUE + 1);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st, k;

	hold(LPT1, 0x33);
	for (k = 0; k < 3; k++)
		if (mk_gio_start(0, (int)k, UDI_GIO_OP_WRITE, 0, text[0], 100) != 0)
			return mk_fail("LPT1 unbind: request %u not sent", k);
	mk_udi_run(20);
	if (!(mk_inb(LPT1 + CONTROL) & INTR))
		return mk_fail("LPT1 unbind: the driver does not wait");
	if (!mk_unbind("udi_parport", MS))
		return mk_fail("LPT1 unbind did not finish");
	for (k = 0; k < 3; k++)
		if (!mk_gio_done(0, (int)k, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("LPT1 unbind: request %u: status %x", k, st);
	if (mk_inb(LPT1 + CONTROL) != IDLE || mk_bound("udi_parport") != 2 ||
	    mk_udi_heap_used() >= heap)
		return mk_fail("LPT1 unbind: control %02x, %d bound, heap %lu -> %lu",
			       mk_inb(LPT1 + CONTROL), mk_bound("udi_parport"), heap,
			       mk_udi_heap_used());
	return mk_pass("LPT1: unbound with a busy printer, 3 writes terminated, port idle");
}

static int
others(void)
{
	static mk_u8 end[] = { 'e', 'n', 'd' };

	if (!print(1, end, 3) || !print(2, end, 3) || !mk_unbind("udi_parport", MS) ||
	    !mk_unbind("udi_parport", MS) || mk_bound("udi_parport") || mk_bound("giomap"))
		return mk_fail("LPT2 and LPT3 after the unbind of LPT1");
	return mk_pass("LPT2 and LPT3 still print and unbind");
}

static void
test(void)
{
	mk_udi_report();
	if (mk_gio_units() != 3 || mk_gio_size(0) != 0) {
		mk_fail("parport: %d unit(s) of %lu bytes", mk_gio_units(), mk_gio_size(0));
		return;
	}
	if (status_is(0, 0, 0) && status_is(1, 0, 0) && status_is(2, 0, 0))
		mk_pass("three ports found and one refused, printers ready");
	(void)(sizes() && together() && polled() && refusals() && busy() && reset() &&
	       unbind() && others());
}

static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x0400, .reg = { { LPT1, 3, 0 } }, .irq = { IRQ1 } },
	{ .vendor = MK_ISA_VENDOR, .device = 0x0400, .reg = { { LPT2, 3, 0 } }, .irq = { IRQ2 } },
	{ .vendor = MK_ISA_VENDOR, .device = 0x0400, .reg = { { LPT3, 3, 0 } } },
	{ .vendor = MK_ISA_VENDOR, .device = 0x0400, .reg = { { LPT4, 3, 0 } } },
	{ 0 }
};

MK_GROUP = { .name = "parport", .test = test, .isa = isa };
