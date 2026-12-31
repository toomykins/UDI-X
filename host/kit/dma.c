/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Memory for DMA. The allocator is the Linux host's, lvx_dma.c, unchanged: it keeps the
 * addresses of CPU and bus apart and copies buffers through memory of its own. Here it gets
 * the blocks of kit_dma_memory(). */
#include "kit.h"
#include "lvx_backend.h"

#define BLOCKS	8
static struct { void *memory; unsigned long bus; size_t size; int given; } blocks[BLOCKS];
static unsigned n_blocks;

void
kit_dma_memory(void *memory, uint64_t bus, size_t size)
{
	kit_check_variables();
	if (memory == NULL)
		kit_stop("kit_dma_memory() got no memory (NULL). Did your allocator fail?");
	if (size < 4096 || (bus & 4095) != 0)
		kit_stop("kit_dma_memory(memory, %s, %s): the bus address must be a multiple of 4096,\n"
			 "  and the size at least 4096.", kit_address(bus), kit_number(size));
	if (n_blocks == BLOCKS)
		kit_stop("kit_dma_memory(): the kit has room for %u blocks.", (udi_ubit32_t)BLOCKS);
	if (bus + size - 1 > ~0UL)
		kit_stop("kit_dma_memory(): the bus address %s is above what this kernel can use.",
			 kit_address(bus));
	kit_check_memory("the caller of kit_dma_memory()", memory, size, 4096);
	blocks[n_blocks].memory = memory;
	blocks[n_blocks].bus = (unsigned long)bus;
	blocks[n_blocks].size = size & ~(size_t)4095;
	n_blocks++;
}

int
kit_dma_has(uintptr_t start, uintptr_t end)
{
	unsigned i;

	for (i = 0; i < n_blocks; i++)
		if (start < (uintptr_t)blocks[i].memory + blocks[i].size &&
		    (uintptr_t)blocks[i].memory < end)
			return 1;
	return 0;
}

size_t kit_dma_used(void) { return lvx_dma_live_bytes(); }

size_t
kit_dma_size(void)
{
	size_t size = 0;
	unsigned i;

	for (i = 0; i < n_blocks; i++)
		size += blocks[i].size;
	return size;
}

/* The allocator asks for a block when it has no room left, and takes all of it. */
static void *
next_block(void *context, unsigned long size, unsigned long max_bus, unsigned long *bus,
	   unsigned long *got)
{
	unsigned i;

	(void)context;
	for (i = 0; i < n_blocks; i++)
		if (!blocks[i].given && blocks[i].size >= size &&
		    blocks[i].bus + (blocks[i].size - 1) <= max_bus) {
			blocks[i].given = 1;
			*bus = blocks[i].bus;
			*got = blocks[i].size;
			return blocks[i].memory;
		}
	return NULL;
}

static void
never_back(void *context, void *memory, unsigned long bus, unsigned long size)
{
	(void)context;
	(void)memory;
	(void)bus;
	(void)size;
}

void
kit_dma_start(void)
{
	static const lvx_dma_be_t backend = { "kit", next_block, never_back, NULL };

	lvx_dma_backend(&backend);
}

/* The environment does not look at the result, so this is the place to stop. */
udi_status_t
osdep_dma_prepare(struct _udi_dma_handle *dma)
{
	const char *busy = kit_binding();

	if (n_blocks == 0)
		kit_stop("%s needs memory for DMA, and the kit has none.\n"
			 "  Call kit_dma_memory() before kit_start(): see stage 5 in udikit.h.",
			 busy ? busy : "a driver");
	return lvx_dma_prepare(dma);
}

/* The allocator cannot report that there is no memory, so it calls these. */
void lvx_env_quiesce(void) { }
void
lvx_host_abort(void)
{
	const char *busy = kit_binding();

	kit_stop("%s needs more memory for DMA than is left. It has %s bytes, of which %s are in use.\n"
		 "  A device may also reach only low addresses. Give kit_dma_memory() more, or lower.",
		 busy ? busy : "a driver", kit_number(kit_dma_size()), kit_number(kit_dma_used()));
}

/* Its messages are for Linux. The first one comes just before lvx_host_abort(). */
int
kit_dma_message(const char *format, ...)
{
	static int said;

	if (udi_strncmp(format, "linux-vfio: no DMA memory", 25) != 0 && !said) {
		said = 1;
		kit_print(KIT_SAYS "DMA: a buffer was shorter than what a device wrote, or a block was bad\n");
	}
	return 0;
}
