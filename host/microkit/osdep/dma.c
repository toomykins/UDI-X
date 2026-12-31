/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Memory for DMA. The allocator is that of the Linux host, lvx_dma.c, unchanged: it
 * keeps CPU and bus addresses apart, and copies buffers through memory of its own.
 * Here it gets the PD's DMA region, which is contiguous in physical memory. There is
 * no IOMMU, so the bus address is the physical one, and nothing but the driver's
 * care keeps the device out of the rest of the memory.
 *
 * After a restart (restart.c) the device may still read and write what the driver gave
 * it before the fault, and we hand out the same memory again. That is safe only if the
 * driver resets its device before it asks for the first memory. virtio.c does. Look at
 * this in every other driver.
 */
#include <udi_env.h>
#include "lvx_backend.h"
#include "pd.h"
#include "osdep.h"

/* Microkit's tool sets these if the board file gives the PD such a region. */
unsigned char *pd_dma;
unsigned long pd_dma_size, pd_dma_physical;

/* The allocator asks for a chunk when it has no room. It gets everything at once. */
static void *
whole_region(void *context, unsigned long size, unsigned long max_bus, unsigned long *bus,
	     unsigned long *got)
{
	static int taken;

	(void)context;
	if (taken || size > pd_dma_size || pd_dma_physical + (pd_dma_size - 1) > max_bus)
		return NULL;
	taken = 1;
	*bus = pd_dma_physical;
	*got = pd_dma_size;
	return pd_dma;
}

static void
never_freed(void *context, void *address, unsigned long bus, unsigned long size)
{
	(void)context;
	(void)address;
	(void)bus;
	(void)size;
}

void
osdep_dma_init(void)
{
	static const lvx_dma_be_t backend = { "microkit", whole_region, never_freed, NULL };

	lvx_dma_backend(&backend);
}

/* udi_dma_mem_alloc() cannot report that there is no memory, so the allocator calls
 * these two and the PD stops. */
void lvx_env_quiesce(void) { }
void lvx_host_abort(void) { pd_panic("the DMA region of %lu bytes is too small", pd_dma_size); }
