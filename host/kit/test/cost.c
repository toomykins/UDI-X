/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What a call costs. With QEMU's -icount shift=0 the CPU's counter counts instructions, so
 * this prints how many the kernel and the kit run. The least of many turns has the least
 * waiting in it. This is no time on real hardware.
 */
#include "../udikit.h"
#include "../example/pc.h"
#include "irq.h"

static unsigned char heap[2048 * 1024] __attribute__((aligned(4096)));
static unsigned char dma[1024 * 1024] __attribute__((aligned(4096)));
static unsigned char data[65536];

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
void *host_map(uint64_t physical, size_t size) { (void)size; return (void *)(uintptr_t)physical; }

static uint64_t
counter(void)
{
	uint32_t low, high;

	__asm__ __volatile__("lfence; rdtsc" : "=a"(low), "=d"(high));
	return (uint64_t)high << 32 | low;
}

/* A step of 1024 ns, as there is one instruction for each ns */
uint64_t host_time_us(void) { return counter() >> 10; }

#ifdef WITH_IRQ
int host_irq_on(unsigned irq, int level) { (void)level; irq_mask(irq, 0); return 1; }
void host_irq_off(unsigned irq) { irq_mask(irq, 1); }
#endif

static void
number(const char *text, uint64_t n)
{
	char digits[24], *p = digits + 23;
	uint32_t rest = (uint32_t)n;

	*p = 0;
	do
		*--p = (char)('0' + rest % 10);
	while ((rest /= 10) != 0);
	print(text);
	print(p);
}

#define TURNS 200
#define MEASURE(what, before, call) do { \
	uint64_t least = ~(uint64_t)0, all = 0, from; \
	int turn, bad = 0; \
	for (turn = 0; turn < TURNS; turn++) { \
		before; \
		from = counter(); \
		bad |= (call) < 0; \
		from = counter() - from; \
		all += from; \
		if (from < least) \
			least = from; \
	} \
	number("cost: " what " least ", least); \
	number(" mean ", (uint32_t)all / TURNS); \
	print(bad ? " FAILED\n" : "\n"); \
} while (0)

void
kernel_main(void)
{
	print("test: begin\n");
#ifdef WITH_IRQ
	irq_start(0);
#endif
	kit_dma_memory(dma, (uintptr_t)dma, sizeof dma);
	kit_start(heap, sizeof heap);
	while (kit_net_link(0) != 1)
		kit_run(1);
	(void)kit_disk_allow_writes(0);
	MEASURE("kit_poll with nothing to do", kit_run(1), kit_poll());
	MEASURE("kit_disk_read of 512 bytes", , kit_disk_read(0, 0, 1, data));
	MEASURE("kit_disk_read of 65536 bytes", , kit_disk_read(0, 0, 128, data));
	MEASURE("kit_disk_write of 65536 bytes", , kit_disk_write(0, 0, 128, data));
	MEASURE("kit_net_send of 60 bytes", kit_run(1), kit_net_send(0, data, 60) + kit_poll());
	MEASURE("kit_net_send of 1514 bytes", kit_run(1), kit_net_send(0, data, 1514) + kit_poll());
	print("test: end\n");
	end(0);
}
