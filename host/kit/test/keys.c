/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The second example adapter, example/keys, in the idle loop that GUIDE.md shows. run.py types
 * on QEMU's keyboard and compares. WITH_IRQ: with interrupts, and the CPU halts between them
 * although the timer ticks at only 100 Hz.
 */
#include "../udikit.h"
#include "../example/pc.h"
#include "../example/keys/kit_keys.h"
#include "irq.h"

static unsigned char heap[1024 * 1024] __attribute__((aligned(16)));

void
host_write(const char *text, size_t size)
{
	char one[2] = { 0, 0 };

	while (size--) {
		one[0] = *text++;
		print(one);
	}
}

void host_stop(void) { end(1); }
uint64_t host_time_us(void) { return kit_cpu_clock_us(0); }

static void
number(const char *before, unsigned long n)
{
	char digits[24], *p = digits + 23;

	*p = 0;
	do
		*--p = (char)('0' + n % 10);
	while ((n /= 10) != 0);
	print(before);
	print(p);
}

#ifdef WITH_IRQ
#define TICK	10000U				/* 100 Hz */
static uint64_t halted;

int
host_irq_on(unsigned irq, int level)
{
	(void)level;
	irq_mask(irq, 0);
	return 1;
}
void host_irq_off(unsigned irq) { irq_mask(irq, 1); }

void
host_idle(uint64_t until)
{
	uint64_t start = host_time_us();

	kit_cpu_halt(until, TICK);
	halted += host_time_us() - start;
}
#endif

#define ENTER	40

void
kernel_main(void)
{
#ifndef CASE_no_keyboard
	/* The numbers of build.py --about udi_i8042 */
	static const struct kit_device ps2 = {
		.vendor = 0x5043, .device = 0x0303,
		.reg = { { .base = 0x60, .size = 5, .ports = 1 } },
#ifndef CASE_one_irq
		.irq = { 1, 12 },
#else
		.irq = { 1 },
#endif
	};

	kit_add_device(&ps2);
#endif
	struct kit_key key = { 0, 0, 0 };
	uint64_t start;
	int result, over = 0;

	print("test: begin\n");
#ifdef WITH_IRQ
	irq_start(TICK);
#endif
	kit_start(heap, sizeof heap);
	result = kit_key_read(&key);
	number("test: at the start ", (unsigned long)-result);
	print("\ntest: type now\n");
	start = host_time_us();
	while (result == 0 && !over && host_time_us() - start < 30000000U) {
		kit_idle();
		while (!over && kit_key_read(&key) > 0) {
			number("test: key ", key.usage);
			number(" ", (unsigned long)key.down);
			number(" ", (unsigned char)key.text);
			print("\n");
			over = key.usage == ENTER && !key.down;
		}
	}
#ifdef WITH_IRQ
	number("test: interrupts ", irq_count[1]);
	number("\ntest: of 100 us halted ", (unsigned long)(uint32_t)halted /
	       ((unsigned long)(uint32_t)(host_time_us() - start) / 100));
	print("\n");
#endif
	print("test: end\n");
	end(0);
}
