/*
 * host/minikernel/kernel/intr.c -- IDT, 8259 PIC, 8254 PIT, TSC delay.
 *
 * Interrupt handling is deliberately tiny.  The timer counts ticks.  A
 * line claimed with mk_irq_claim() is
 * masked at the PIC and recorded as pending; whoever claimed it runs the
 * device handlers from the main loop and calls mk_irq_unmask() after the
 * devices deasserted it.  So no driver code ever runs in interrupt
 * context, and the UDI environment needs no locks (one CPU, one thread).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mk.h"

struct frame {
	mk_u64 r15, r14, r13, r12, r11, r10, r9, r8;
	mk_u64 rbp, rdi, rsi, rdx, rcx, rbx, rax;
	mk_u64 vec, err, rip, cs, rflags, rsp, ss;
};

struct idt_gate {
	mk_u16 off0, sel;
	mk_u8 ist, type;
	mk_u16 off1;
	mk_u32 off2, zero;
} __attribute__((packed));

extern const mk_u64 isr_table[48];
static struct idt_gate idt[48] __attribute__((aligned(16)));

volatile mk_u64 mk_ticks, mk_ticks_run;
static volatile mk_u32 pending;		/* lines masked by the handler */
static mk_u32 claimed;			/* lines with deferred handling */
static mk_u16 imr = 0xFFFB;		/* all masked except the cascade */
static mk_u64 tsc_per_us = 1;
static mk_u64 irq_count[16];

#define PIC1	0x20
#define PIC2	0xA0

static void
imr_write(void)
{
	mk_outb(PIC1 + 1, (mk_u8)imr);
	mk_outb(PIC2 + 1, (mk_u8)(imr >> 8));
}

static void
eoi(int line)
{
	if (line >= 8)
		mk_outb(PIC2, 0x20);
	mk_outb(PIC1, 0x20);
}

static const char *const exc_names[] = {
	"#DE", "#DB", "NMI", "#BP", "#OF", "#BR", "#UD", "#NM", "#DF", "?",
	"#TS", "#NP", "#SS", "#GP", "#PF", "?", "#MF", "#AC", "#MC", "#XM"
};

void
isr_dispatch(struct frame *f)
{
	int line;

	if (f->vec < 32) {
		mk_u64 cr2;

		__asm__ __volatile__("mov %%cr2, %0" : "=r"(cr2));
		mk_panic("exception %s (%lu) err %lx at rip %lx rsp %lx cr2 %lx\n"
			 "  rax %lx rbx %lx rcx %lx rdx %lx rsi %lx rdi %lx",
			 f->vec < 20 ? exc_names[f->vec] : "?", f->vec, f->err,
			 f->rip, f->rsp, cr2, f->rax, f->rbx, f->rcx, f->rdx,
			 f->rsi, f->rdi);
	}
	line = (int)f->vec - 32;
	if (line == 7 || line == 15) {		/* spurious? check the ISR */
		int pic = line == 7 ? PIC1 : PIC2;

		mk_outb(pic, 0x0B);
		if (!(mk_inb(pic) & 0x80)) {
			if (line == 15)
				mk_outb(PIC1, 0x20);
			return;
		}
	}
	irq_count[line]++;
	if (line == 0) {
		mk_ticks++;
		mk_ticks_run++;
	} else if (claimed & (1U << line)) {
		imr |= (mk_u16)(1U << line);
		imr_write();
		pending |= 1U << line;
	}
	eoi(line);
}

static void
set_gate(int v, mk_u64 fn)
{
	idt[v].off0 = (mk_u16)fn;
	idt[v].sel = 0x08;
	idt[v].ist = 0;
	idt[v].type = 0x8E;		/* present, DPL 0, interrupt gate */
	idt[v].off1 = (mk_u16)(fn >> 16);
	idt[v].off2 = (mk_u32)(fn >> 32);
	idt[v].zero = 0;
}

static __inline__ mk_u64
rdtsc(void)
{
	mk_u32 lo, hi;

	__asm__ __volatile__("rdtsc" : "=a"(lo), "=d"(hi));
	return ((mk_u64)hi << 32) | lo;
}

void
mk_intr_init(void)
{
	struct { mk_u16 lim; mk_u64 base; } __attribute__((packed)) idtr;
	int i;
	mk_u64 t0, t1, k;

	for (i = 0; i < 48; i++)
		set_gate(i, isr_table[i]);
	idtr.lim = sizeof idt - 1;
	idtr.base = (mk_uptr)idt;
	__asm__ __volatile__("lidt %0" :: "m"(idtr));

	/* PIC: ICW1-4, vectors 0x20-0x2F, 8086 mode */
	mk_outb(PIC1, 0x11); mk_outb(PIC2, 0x11);
	mk_outb(PIC1 + 1, 0x20); mk_outb(PIC2 + 1, 0x28);
	mk_outb(PIC1 + 1, 4); mk_outb(PIC2 + 1, 2);
	mk_outb(PIC1 + 1, 1); mk_outb(PIC2 + 1, 1);
	imr_write();

	/* PIT channel 0, mode 2, 1193182 / 1193 = 1000.15 Hz */
	mk_outb(0x43, 0x34);
	mk_outb(0x40, 1193 & 0xFF);
	mk_outb(0x40, 1193 >> 8);
	imr &= (mk_u16)~1U;
	imr_write();
	__asm__ __volatile__("sti");

	/* TSC rate for mk_udelay, over 20 ticks */
	k = mk_ticks;
	t0 = rdtsc();
	while (mk_ticks == k) {
		__asm__ __volatile__("pause");
		/* 7 to 30 seconds */
		if (mk_standalone && rdtsc() - t0 > 30000000000UL)
			mk_panic("no interrupt from the timer (8254 and 8259)");
	}
	t0 = rdtsc();
	k = mk_ticks;
	while (mk_ticks < k + 20)
		__asm__ __volatile__("hlt");
	t1 = rdtsc();
	tsc_per_us = (t1 - t0) / 20000;
	if (tsc_per_us == 0)
		tsc_per_us = 1;
	mk_printf("mk: PIT 1000 Hz, TSC %lu MHz\n", tsc_per_us);
}

void
mk_udelay(mk_u32 us)
{
	mk_u64 end = rdtsc() + (mk_u64)us * tsc_per_us;

	while ((long)(rdtsc() - end) < 0)
		__asm__ __volatile__("pause");
}

static mk_u64
irq_save(void)
{
	mk_u64 fl;

	__asm__ __volatile__("pushfq; popq %0; cli" : "=r"(fl) :: "memory");
	return fl;
}

/* sti holds interrupts off for one more instruction. If that is a ret, QEMU 8.2
 * goes on to the next cli without a look at the interrupts. A loop that calls
 * mk_irq_take() or mk_idle() then loses most ticks of the timer. */
static void
irq_on(void)
{
	__asm__ __volatile__("sti; nop" ::: "memory");
}

static void
irq_restore(mk_u64 fl)
{
	if (fl & 0x200)
		irq_on();
}

void
mk_irq_claim(int line, int level)
{
	mk_u64 fl = irq_save();

	if (line <= 0 || line > 15 || line == 2)
		mk_panic("mk_irq_claim: bad line %d", line);
	claimed |= 1U << line;
	/* PCI INTx is level triggered. Legacy IDE and PS/2 use edges. */
	{
		mk_u16 port = (mk_u16)(0x4D0 + (line >> 3));
		mk_u8 bit = (mk_u8)(1U << (line & 7));
		mk_u8 mask = mk_inb(port);

		mk_outb(port, level ? mask | bit : mask & ~bit);
	}
	if (line >= 8)
		imr &= (mk_u16)~(1U << 2);
	imr &= (mk_u16)~(1U << line);
	imr_write();
	irq_restore(fl);
}

void
mk_irq_release(int line)
{
	mk_u64 fl = irq_save();

	claimed &= ~(1U << line);
	pending &= ~(1U << line);
	imr |= (mk_u16)(1U << line);
	imr_write();
	irq_restore(fl);
}

mk_u32
mk_irq_take(void)
{
	mk_u64 fl = irq_save();
	mk_u32 p = pending;

	pending = 0;
	irq_restore(fl);
	return p;
}

void
mk_irq_unmask(int line)
{
	mk_u64 fl = irq_save();

	if (claimed & (1U << line)) {
		imr &= (mk_u16)~(1U << line);
		imr_write();
	}
	irq_restore(fl);
}

void
mk_idle(void)
{
	/* sti's one-instruction shadow: no wakeup is lost before hlt. */
	__asm__ __volatile__("cli");
	if (pending == 0)
		__asm__ __volatile__("sti; hlt" ::: "memory");
	else
		irq_on();
}

mk_u64
mk_irq_count(int line)
{
	return line >= 0 && line < 16 ? irq_count[line] : 0;
}
