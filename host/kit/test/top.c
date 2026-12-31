/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A kernel at the top of the addresses, where no address of the CPU is one of a device:
 * see boottop.S. Stages 5 and 6 need both kinds. */
#include "../udikit.h"
#include "../example/pc.h"

#define KERNEL		0xffffffff80000000	/* here is what lies at physical address 0 */
#define ALL_MEMORY	0xffff800000000000	/* and here too, up to 4 GiB */

static unsigned char heap[1024 * 1024] __attribute__((aligned(16)));
static unsigned char dma[1024 * 1024] __attribute__((aligned(4096)));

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

void *
host_map(uint64_t physical, size_t size)
{
	return physical + size > 0x100000000 ? NULL : (void *)(uintptr_t)(ALL_MEMORY + physical);
}

void
kernel_main(void)
{
	int failed;

	print("test: begin\n");
	kit_dma_memory(dma, (uintptr_t)dma - KERNEL, sizeof dma);
	kit_start(heap, sizeof heap);
	failed = kit_check(5) + kit_check(6);
	print("test: end\n");
	end(failed != 0);
}
