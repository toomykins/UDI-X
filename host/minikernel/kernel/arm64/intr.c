/*
 * host/minikernel/kernel/arm64/intr.c -- GICv2, architected timer, faults
 * for QEMU virt (gic-version=2), CPU 0 at EL1.
 *
 * A line that fires is masked at the distributor before EOI and recorded as
 * pending.  Its level may stay asserted until the UDI handlers have run from
 * the main loop, which then calls mk_irq_unmask().  Lines 8 to 11 are PCI's.
 * mk_irq_route() gives the others to devices of the board.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mk.h"

#define GICD			0x08000000UL
#define GICD_CTLR		REG32(GICD + 0x000)
#define GICD_TYPER		REG32(GICD + 0x004)
#define GICD_ISENABLER(n)	REG32(GICD + 0x100 + 4UL * (n))
#define GICD_ICENABLER(n)	REG32(GICD + 0x180 + 4UL * (n))
#define GICD_ICPENDR(n)		REG32(GICD + 0x280 + 4UL * (n))
#define GICD_IPRIORITYR(n)	REG32(GICD + 0x400 + 4UL * (n))
#define GICD_ITARGETSR(n)	REG32(GICD + 0x800 + 4UL * (n))
#define GICD_ICFGR(n)		REG32(GICD + 0xC00 + 4UL * (n))

#define GICC			0x08010000UL
#define GICC_CTLR		REG32(GICC + 0x00)
#define GICC_PMR		REG32(GICC + 0x04)
#define GICC_IAR		REG32(GICC + 0x0C)
#define GICC_EOIR		REG32(GICC + 0x10)

#define TIMER_ID	27		/* PPI: EL1 virtual timer */
#define PCI_ID		35		/* SPIs 35..38: INTA..INTD */
#define PCI_LINES	4
#define SPURIOUS	1020		/* and up */

#define READ_SYS(reg) __extension__ ({ \
	mk_u64 v_; \
	__asm__ __volatile__("mrs %0, " #reg : "=r"(v_)); \
	v_; \
})
#define WRITE_SYS(reg, v) \
	__asm__ __volatile__("msr " #reg ", %0" :: "r"((mk_u64)(v)) : "memory")
#define ISB()	__asm__ __volatile__("isb" ::: "memory")

/* Saved by vectors.S. */
struct fault_frame {
	mk_u64 x[31], sp;
};

void	mk_arm64_irq(void);
void	mk_arm64_fault(const struct fault_frame *f, mk_u64 vec)
	__attribute__((noreturn));

volatile mk_u64 mk_ticks, mk_ticks_run;
int mk_arm64_poll_idle;
int mk_arm64_secure;			/* set by boot.S */
static volatile mk_u32 pending;		/* fired, not yet taken */
static mk_u32 claimed;			/* lines with an owner */
static mk_u32 held;			/* masked until mk_irq_unmask() */
static volatile mk_u64 counts[MK_IRQ_LINES];
static mk_u32 edges;			/* edge triggered lines */
static mk_u16 ids[MK_IRQ_LINES];	/* each line's GIC ID, 0: unused */
static mk_u8 line_of[SPURIOUS];		/* and back */
static mk_u64 epoch, freq, period;	/* counter units */

static mk_u64
irq_save(void)
{
	mk_u64 prev = READ_SYS(daif);

	__asm__ __volatile__("msr daifset, #2" ::: "memory");
	return prev;
}

static void
irq_restore(mk_u64 prev)
{
	WRITE_SYS(daif, prev);
}

static mk_u64
counter(void)
{
	ISB();				/* no early, speculative read */
	return READ_SYS(cntvct_el0);
}

static mk_u32
line_bit(int line)
{
	if (line <= 0 || line >= MK_IRQ_LINES || !ids[line])
		mk_panic("bad interrupt line %d", line);
	return 1U << line;
}

static void
line_enable(int line)
{
	mk_io_fence();			/* device acknowledged before this */
	GICD_ISENABLER(ids[line] / 32) = 1U << ids[line] % 32;
	mk_io_fence();
}

static void
line_disable(int line)
{
	GICD_ICENABLER(ids[line] / 32) = 1U << ids[line] % 32;
	mk_io_fence();
}

/* Ticks follow the counter, so time spent with IRQs masked is not lost. */
static void
timer_tick(void)
{
	mk_u64 t = (counter() - epoch) / period;

	mk_ticks = t;
	mk_ticks_run++;
	WRITE_SYS(cntv_cval_el0, epoch + (t + 1) * period);
	ISB();				/* drop the level before EOI */
}

/* From vectors.S, with interrupts masked. */
void
mk_arm64_irq(void)
{
	mk_u32 iar = GICC_IAR, id = iar & 0x3FF;
	int line;

	if (id >= SPURIOUS)
		return;			/* must not be completed */
	if (id == TIMER_ID) {
		timer_tick();
	} else if ((line = line_of[id]) != 0) {
		line_disable(line);
		counts[line]++;
		held |= 1U << line;
		pending |= 1U << line;
	} else {
		mk_panic("unexpected GIC interrupt %u", id);
	}
	mk_io_fence();
	GICC_EOIR = iar;
	mk_io_fence();
}

/* From vectors.S, on its own stack.  A fault while reporting comes back. */
void
mk_arm64_fault(const struct fault_frame *f, mk_u64 vec)
{
	static const char *const kind[] = { "sync", "IRQ", "FIQ", "SError" };
	static const char *const from[] = {
		"EL1t", "EL1h", "EL0 AArch64", "EL0 AArch32"
	};
	static volatile int depth;
	mk_u64 esr = READ_SYS(esr_el1);
	int i;

	switch (depth++) {
	case 0:
		for (i = 0; i < 31; i++)
			mk_printf("%sx%d %lx", i % 4 ? " " : "\n", i, f->x[i]);
		mk_panic("%s exception from %s, class %lx, esr %lx at %lx, "
			 "far %lx, spsr %lx, sp %lx", kind[vec & 3],
			 from[(vec >> 2) & 3], (esr >> 26) & 0x3F, esr,
			 READ_SYS(elr_el1), READ_SYS(far_el1),
			 READ_SYS(spsr_el1), f->sp);
	case 1:
		mk_exit(0x7F);
	default:
		for (;;)
			__asm__ __volatile__("wfi");
	}
}

/* Give a shared peripheral interrupt this line: CPU 0, one priority. */
static void
route(int line, mk_u32 id, int edge)
{
	mk_u32 shift = 8 * (id % 4), n;

	n = GICD_IPRIORITYR(id / 4) & ~(0xFFU << shift);
	GICD_IPRIORITYR(id / 4) = n | 0x80U << shift;
	n = GICD_ITARGETSR(id / 4) & ~(0xFFU << shift);
	GICD_ITARGETSR(id / 4) = n | 1U << shift;
	n = GICD_ICFGR(id / 16) & ~(2U << 2 * (id % 16));
	GICD_ICFGR(id / 16) = n | (edge ? 2U : 0) << 2 * (id % 16);
	GICD_ICPENDR(id / 32) = 1U << id % 32;
	mk_io_fence();
	ids[line] = (mk_u16)id;
	line_of[id] = (mk_u8)line;
	if (edge)
		edges |= 1U << line;
}

int
mk_irq_route(mk_u32 id, int edge)
{
	int line;

	if (id < 32 || id >= SPURIOUS || id >= ((GICD_TYPER & 0x1F) + 1) * 32)
		return 0;
	line = line_of[id];
	if (line)
		return (int)(edges >> line & 1) == !!edge ? line : 0;
	for (line = 1; line < MK_IRQ_LINES; line++)
		if (!ids[line]) {
			route(line, id, edge);
			return line;
		}
	return 0;
}

void
mk_intr_init(void)
{
	mk_u32 n, shift, words;
	int i;

	WRITE_SYS(cntv_ctl_el0, 0);
	ISB();

	GICC_CTLR = 0;
	GICD_CTLR = 0;
	mk_io_fence();
	words = (GICD_TYPER & 0x1F) + 1;
	for (n = 0; n < words; n++) {
		GICD_ICENABLER(n) = 0xFFFFFFFFU;
		GICD_ICPENDR(n) = 0xFFFFFFFFU;
	}
	mk_io_fence();

	/* One priority for all: nothing preempts. */
	shift = 8 * (TIMER_ID % 4);
	n = GICD_IPRIORITYR(TIMER_ID / 4) & ~(0xFFU << shift);
	GICD_IPRIORITYR(TIMER_ID / 4) = n | 0x80U << shift;
	for (i = 0; i < PCI_LINES; i++)
		route(PCI_IRQ + i, (mk_u32)(PCI_ID + i), 0);
	GICC_PMR = 0xFF;
	GICC_CTLR = 1;
	GICD_CTLR = 1;
	mk_io_fence();

	freq = READ_SYS(cntfrq_el0) & 0xFFFFFFFFUL;
	period = freq / MK_HZ;
	if (period == 0)
		mk_panic("bad counter frequency %lu", freq);
	epoch = counter();
	WRITE_SYS(cntv_cval_el0, epoch + period);
	WRITE_SYS(cntv_ctl_el0, 1);
	ISB();
	GICD_ISENABLER(0) = 1U << TIMER_ID;
	mk_io_fence();
	__asm__ __volatile__("msr daifclr, #6" ::: "memory"); /* SError, IRQ */
	mk_printf("mk: GICv2, timer %d Hz, counter %lu Hz\n", MK_HZ, freq);
}

void
mk_irq_claim(int line, int level)
{
	mk_u32 bit = line_bit(line);
	mk_u64 prev;

	if ((level == 0) != (edges >> line & 1))
		mk_panic("interrupt line %d claimed with the wrong trigger", line);
	prev = irq_save();
	claimed |= bit;
	if (!(held & bit))		/* a second owner must not unmask it */
		line_enable(line);
	irq_restore(prev);
}

void
mk_irq_unmask(int line)
{
	mk_u32 bit = line_bit(line);
	mk_u64 prev = irq_save();

	held &= ~bit;
	if (claimed & bit)
		line_enable(line);
	irq_restore(prev);
}

void
mk_irq_release(int line)
{
	mk_u32 bit = line_bit(line);
	mk_u64 prev = irq_save();

	line_disable(line);
	claimed &= ~bit;
	held &= ~bit;
	pending &= ~bit;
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
 * WFI wakes for a masked IRQ too, so none is lost after the check.
 *
 * Write the tick's compare value again before sleeping.  QEMU (8.2.2) takes
 * a new deadline from this thread but waits for it in another one, which it
 * wakes through an event descriptor.  A device model that does block I/O
 * synchronously (sd-card) runs the event loop in this thread and can consume
 * that event first.  The other thread then sleeps on with its old deadline,
 * and no tick comes.  No device access follows this write, so its event stays.
 */
void
mk_idle(void)
{
	mk_u64 prev;

	/* QEMU 8.2 can stall at WFI with -icount sleep=off. Keep the
	 * instruction clock moving until a timer or device IRQ arrives. */
	if (mk_arm64_poll_idle) {
		mk_u64 start = mk_ticks;

		while (!pending && mk_ticks == start)
			__asm__ __volatile__("yield");
		return;
	}
	prev = irq_save();
	if (pending == 0) {
		WRITE_SYS(cntv_cval_el0, READ_SYS(cntv_cval_el0));
		ISB();
		mk_io_fence();
		__asm__ __volatile__("wfi" ::: "memory");
	}
	irq_restore(prev);
	ISB();				/* take it before returning */
}

void
mk_udelay(mk_u32 us)
{
	mk_u64 start = counter();
	mk_u64 wait = ((mk_u64)us * freq + 999999) / 1000000;

	while (counter() - start < wait)
		__asm__ __volatile__("yield");
}
