/* SPDX-License-Identifier: BSD-2-Clause
 * QEMU virt. Hart 0 handles machine timer and external interrupts.
 */
#include "mk.h"

#define MTIME      REG64(0x0200bff8UL)
#define MTIMECMP   REG64(0x02004000UL)
#define CLOCK_HZ   10000000UL
#define PLIC       0x0c000000UL
#define PRIORITY(n) REG32(PLIC + 4UL * (n))
#define NOTED(id)  REG32(PLIC + 0x1000 + 4UL * ((id) / 32))	/* its pending bits */
#define ENABLE(id) REG32(PLIC + 0x2000 + 4UL * ((id) / 32)) /* M-context 0 */
#define THRESHOLD  REG32(PLIC + 0x200000)
#define CLAIM      REG32(PLIC + 0x200004)
#define PCI_SOURCE 32
#define SOURCES    96
#define MIE        8UL

volatile mk_u64 mk_ticks, mk_ticks_run;
static volatile mk_u32 pending, active;
static volatile mk_u64 counts[MK_IRQ_LINES];
/* Each line's PLIC source, 0: unused, and back. Lines 8 to 11 are PCI's.
 * mk_irq_route() gives the others to devices of the board. */
static mk_u8 ids[MK_IRQ_LINES], line_of[SOURCES];
static mk_u64 epoch;

static mk_u64
irq_save(void)
{
	mk_u64 prev;

	__asm__ volatile ("csrrci %0, mstatus, 8" : "=r"(prev) :: "memory");
	return prev;
}

static void
irq_restore(mk_u64 prev)
{
	if (prev & MIE)
		__asm__ volatile ("csrsi mstatus, 8" ::: "memory");
}

/*
 * Claiming a level interrupt stops the PLIC forwarding it until completion.
 * Complete it only after the UDI handlers have acknowledged the device.
 */
static void __attribute__((interrupt("machine"), aligned(4)))
trap(void)
{
	mk_u64 cause;
	mk_u32 id, line;

	__asm__ volatile ("csrr %0, mcause" : "=r"(cause));
	if (cause == ((1UL << 63) | 7)) {
		mk_ticks_run++;
		mk_ticks = (MTIME - epoch) / (CLOCK_HZ / MK_HZ);
		MTIMECMP = epoch + (mk_ticks + 1) * (CLOCK_HZ / MK_HZ);
	} else if (cause == ((1UL << 63) | 11)) {
		id = CLAIM;
		if (id == 0)
			return;
		if (id >= SOURCES || !line_of[id])
			mk_panic("unexpected PLIC source %u", id);
		line = line_of[id];
		counts[line]++;
		active |= 1U << line;
		pending |= 1U << line;
	} else {
		mk_u64 pc, val;
		__asm__ volatile ("csrr %0, mepc" : "=r"(pc));
		__asm__ volatile ("csrr %0, mtval" : "=r"(val));
		mk_panic("trap %lx at %lx, mtval %lx", cause, pc, val);
	}
}

static void
route(int line, mk_u32 id)
{
	PRIORITY(id) = 1;
	ids[line] = (mk_u8)id;
	line_of[id] = (mk_u8)line;
}

/* The PLIC's gateways are not configurable: every source is a level. */
int
mk_irq_route(mk_u32 id, int edge)
{
	int line;

	if (id == 0 || id >= SOURCES || edge)
		return 0;
	if (line_of[id])
		return line_of[id];
	for (line = 1; line < MK_IRQ_LINES; line++)
		if (!ids[line]) {
			route(line, id);
			return line;
		}
	return 0;
}

void
mk_intr_init(void)
{
	int i;

	__asm__ volatile ("csrw mtvec, %0" :: "r"(trap) : "memory");
	for (i = 0; i < SOURCES; i += 32)
		ENABLE(i) = 0;
	THRESHOLD = 0;
	for (i = 0; i < 4; i++)
		route(PCI_IRQ + i, PCI_SOURCE + i);
	epoch = MTIME;
	MTIMECMP = epoch + CLOCK_HZ / MK_HZ;
	__asm__ volatile ("csrw mie, %0" :: "r"(0x880UL) : "memory");
	irq_restore(MIE);
}

static void
complete(int line)
{
	if (active & (1U << line)) {
		active &= ~(1U << line);
		mk_io_fence();
		CLAIM = ids[line];
		mk_io_fence();
	}
}

/*
 * After completion a PLIC must look at a level source again. QEMU's (8.2.2,
 * and 9.2.50 by its source) only notes the calls that raise a source, and its
 * PCI code makes none while a function's INTx stays up. A cause that arrives
 * between a driver's read and its acknowledgement of another one would never
 * interrupt. So look at the functions: bit 3 of the status register is the
 * level, bit 10 of the command register turns the pin off. Look after the
 * completion, because a function that raises INTx from then on is noted.
 *
 * Devices of the board need no such help: their models raise the source again
 * whenever a register access leaves it up.
 */
static void
resample(int line)
{
	const mk_pci_dev_t *d;
	mk_u32 v;
	int i;

	if (line < PCI_IRQ || line >= PCI_IRQ + 4 || (pending | active) & 1U << line ||
	    NOTED(ids[line]) & 1U << ids[line] % 32)
		return;
	for (i = 0; (d = mk_pci_dev(i)) != 0; i++) {
		if (d->irq != line)
			continue;
		v = mk_pci_read(d->bdf, 4, 4);
		if (v != 0xFFFFFFFF && (v & 1U << 19) && !(v & 1U << 10)) {
			counts[line]++;
			pending |= 1U << line;
			return;
		}
	}
}

void
mk_irq_claim(int line, int level)
{
	mk_u64 prev;

	if (!level || line <= 0 || line >= MK_IRQ_LINES || !ids[line])
		mk_panic("bad interrupt line %d", line);
	prev = irq_save();
	ENABLE(ids[line]) |= 1U << ids[line] % 32;
	resample(line);
	irq_restore(prev);
}

void
mk_irq_unmask(int line)
{
	mk_u64 prev = irq_save();

	complete(line);
	if (ENABLE(ids[line]) & 1U << ids[line] % 32)
		resample(line);
	irq_restore(prev);
}

void
mk_irq_release(int line)
{
	mk_u64 prev = irq_save();

	pending &= ~(1U << line);
	complete(line);
	ENABLE(ids[line]) &= ~(1U << ids[line] % 32);
	irq_restore(prev);
}

mk_u32
mk_irq_take(void)
{
	mk_u64 prev = irq_save();
	mk_u32 lines = pending;

	pending = 0;
	irq_restore(prev);
	return lines;
}

mk_u64
mk_irq_count(int line)
{
	return line >= 0 && line < MK_IRQ_LINES ? counts[line] : 0;
}

/*
 * WFI wakes for a masked interrupt too, so none is lost after the check.
 * MTIMECMP is written again because QEMU can lose the wakeup for the last
 * write. mk_idle() in ../arm64/intr.c explains how.
 */
void
mk_idle(void)
{
	mk_u64 prev = irq_save();

	if (pending == 0) {
		MTIMECMP = MTIMECMP;
		mk_io_fence();
		__asm__ volatile ("wfi" ::: "memory");
	}
	irq_restore(prev);
}

void
mk_udelay(mk_u32 us)
{
	mk_u64 start = MTIME;

	while (MTIME - start < us * (CLOCK_HZ / 1000000))
		;
}
