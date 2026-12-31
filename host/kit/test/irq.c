/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Interrupts of a PC for the tests that need them: the two 8259s and the 8254. */
#include "../udikit.h"
#include "../example/pc.h"
#include "irq.h"

struct frame;
#define HANDLER __attribute__((interrupt))

volatile uint32_t ticks;
volatile unsigned serial_interrupts;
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

static HANDLER void
on_serial(struct frame *f)
{
	(void)f;
	serial_interrupts++;
	masked |= 1 << 3;
	set_masks();
	out8(0x20, 0x20);
	kit_irq(3);
}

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
	static uint8_t gates[256][2 * sizeof(long)] __attribute__((aligned(16)));
	struct { uint16_t size; uintptr_t address; } __attribute__((packed)) table = {
		sizeof gates - 1, (uintptr_t)gates
	};
	unsigned count = microseconds * 1193 / 1000;

	set_handler(gates, 32, on_tick);
	set_handler(gates, 35, on_serial);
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
	set_masks();
	__asm__ __volatile__("sti");
}

uint64_t tick_time(void) { return (uint64_t)ticks * tick_us; }

int
irq_serial_on(void)
{
	masked &= (uint16_t)~(1 << 3);
	set_masks();
	return 1;
}
