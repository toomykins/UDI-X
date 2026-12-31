/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Interrupts of a PC for the tests that need them: the two 8259s and the 8254. */
#include "../udikit.h"
#include "../example/pc.h"
#include "irq.h"

struct frame;
#define HANDLER __attribute__((interrupt))

static volatile uint32_t ticks;
volatile unsigned irq_count[16];
int irq_silent;
static volatile int news;		/* a device has interrupted since the last halt */
static unsigned tick_us;
static uint16_t masked = 0xFFFF;

static void
set_masks(void)
{
	out8(0x21, (uint8_t)masked);
	out8(0xA1, (uint8_t)(masked >> 8));
}

static HANDLER void
on_tick(struct frame *f)
{
	(void)f;
	ticks++;
	out8(0x20, 0x20);
}

/* What udikit.h asks for: mask it, acknowledge it, tell the kit. */
static void
from_device(unsigned irq)
{
	irq_count[irq]++;
	masked |= (uint16_t)(1U << irq);
	set_masks();
	if (irq >= 8)
		out8(0xA0, 0x20);
	out8(0x20, 0x20);
	news = 1;
	if (!irq_silent)
		kit_irq(irq);
}

#define DEVICE(n) static HANDLER void on_##n(struct frame *f) { (void)f; from_device(n); }
DEVICE(3) DEVICE(4) DEVICE(5) DEVICE(6) DEVICE(8) DEVICE(9) DEVICE(10) DEVICE(11) DEVICE(12)
DEVICE(13) DEVICE(14)

/* An 8259 gives its last number if the line is quiet again. There is nothing to end. */
static HANDLER void on_7(struct frame *f) { (void)f; }
static HANDLER void on_15(struct frame *f) { (void)f; out8(0x20, 0x20); }

static void
set_handler(uint8_t gates[][2 * sizeof(long)], int vector, void (*handler)(struct frame *))
{
	uintptr_t p = (uintptr_t)handler;
	uint16_t code, *gate = (uint16_t *)gates[vector];

	__asm__ __volatile__("mov %%cs, %0" : "=r"(code));
	gate[0] = (uint16_t)p;
	gate[1] = code;
	gate[2] = 0x8E00;
	gate[3] = (uint16_t)(p >> 16);
#ifdef __x86_64__
	*(uint32_t *)&gate[4] = (uint32_t)(p >> 32);
#endif
}

void
irq_start(unsigned microseconds)
{
	static void (*const handlers[16])(struct frame *) = {
		on_tick, 0, 0, on_3, on_4, on_5, on_6, on_7, on_8, on_9, on_10, on_11, on_12, on_13,
		on_14, on_15
	};
	static uint8_t gates[256][2 * sizeof(long)] __attribute__((aligned(16)));
	struct { uint16_t size; uintptr_t address; } __attribute__((packed)) table = {
		sizeof gates - 1, (uintptr_t)gates
	};
	unsigned count = microseconds * 1193 / 1000;
	int i;

	for (i = 0; i < 16; i++)
		if (handlers[i] != 0)
			set_handler(gates, 32 + i, handlers[i]);
	__asm__ __volatile__("lidt %0" : : "m"(table));
	out8(0x20, 0x11), out8(0x21, 32), out8(0x21, 4), out8(0x21, 1);
	out8(0xA0, 0x11), out8(0xA1, 40), out8(0xA1, 2), out8(0xA1, 1);
	tick_us = microseconds;
	if (count != 0) {
		out8(0x43, 0x34);
		out8(0x40, (uint8_t)count);
		out8(0x40, (uint8_t)(count >> 8));
		masked &= (uint16_t)~1;
	}
	masked &= (uint16_t)~4;			/* the second 8259 is behind this one */
	set_masks();
	__asm__ __volatile__("sti");
}

uint64_t tick_time(void) { return (uint64_t)ticks * tick_us; }

/* A handler changes the masks too, so it must not come in the middle. */
void
irq_mask(unsigned irq, int off)
{
	uintptr_t flags;

	__asm__ __volatile__("pushf; pop %0; cli" : "=r"(flags) : : "memory");
	if (off)
		masked |= (uint16_t)(1U << irq);
	else
		masked &= (uint16_t)~(1U << irq);
	set_masks();
	__asm__ __volatile__("push %0; popf" : : "r"(flags) : "memory", "cc");
}

/* An interrupt can come between the kit's last look and the halt. Then a halt would wait
 * for the next one. So look at `news' with interrupts off: the CPU takes none between sti
 * and the instruction after it. */
int
irq_halt(void)
{
	__asm__ __volatile__("cli" : : : "memory");
	if (news) {
		news = 0;
		__asm__ __volatile__("sti" : : : "memory");
		return 0;
	}
	__asm__ __volatile__("sti; hlt" : : : "memory");
	return 1;
}
