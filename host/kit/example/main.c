/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A kernel that does nothing but use the kit. It has no interrupts, no threads, no
 * allocator and no C library. STAGE says how far it goes: read it for stage 1 first, and
 * then see what each stage adds.
 */
#include "../udikit.h"
#include "pc.h"

/* ---- what the kit wants from a kernel ---- */

void
host_write(const char *text, size_t size)
{
	char one[2] = { 0, 0 };

	while (size--) {
		one[0] = *text++;
		print(one);
	}
}

/* Optional. Without it the kit stays in an endless loop. */
void
host_stop(void)
{
	end(1);
}

#if STAGE >= 2
uint64_t
host_time_us(void)
{
	return kit_cpu_clock_us(0);
}
#endif

#if STAGE >= 4
void *
host_map(uint64_t physical, size_t size)
{
	/* boot64.S has mapped the first 4 GiB, and the 32-bit kernel has no paging. */
	if (physical + size > 0x100000000)
		return NULL;
	return (void *)(uintptr_t)physical;
}
#endif

/* ---- the kernel ---- */

static unsigned char heap[1024 * 1024] __attribute__((aligned(16)));
#if STAGE >= 5
static unsigned char dma[1024 * 1024] __attribute__((aligned(4096)));
#endif

void
kernel_main(void)
{
	int stage, failed = 0;

	print("example: hello from a kernel without interrupts\n");
#if STAGE >= 3
	/* The PC's second serial port. The first is ours. */
	static const struct kit_device com2 = {
		.vendor = 0x5043, .device = 0x0501,
		.reg = { { .base = 0x2F8, .size = 8, .ports = 1 } },
		.irq = { 3 },
	};

	kit_add_device(&com2);
#endif
#if STAGE >= 5
	/* This kernel sees memory where it is, so its address is what a device needs too. */
	kit_dma_memory(dma, (uintptr_t)dma, sizeof dma);
#endif
	kit_start(heap, sizeof heap);
	for (stage = 1; stage <= STAGE; stage++)
		failed += kit_check(stage);
	print(failed ? "example: a check failed\n" : "example: all is well\n");
	end(failed != 0);
}
