/*
 * env/linux-vfio/lvx_backend.h -- the two narrow interfaces under the
 * linux-vfio env core:
 *
 *   lvx_backend_t   one PCI function: regions, mmap, IRQ.  Every VFIO
 *                   ioctl in this env is behind it (lvx_vfio.c); the
 *                   mock (lvx_mock.c) stands in for it in the unit tests.
 *   lvx_dma_be_t    DMA memory: chunks that are contiguous in the device's
 *                   address space (IOVA with an IOMMU, physical without).
 *   lvx_host_*      process services: heap, clock, log, the wait.
 *
 * The env core (C90, freestanding) calls only these; it never sees a file
 * descriptor, an ioctl or a libc call.
 *
 * Region numbering is VFIO's (linux/vfio.h VFIO_PCI_*_REGION_INDEX):
 * 0-5 the BARs, 6 the ROM, 7 PCI configuration space.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef LVX_BACKEND_H
#define LVX_BACKEND_H

#define LVX_REGION_CONFIG	7u
#define LVX_NREGIONS		8u

/* lvx_region_t.flags */
#define LVX_RF_READ	0x1u
#define LVX_RF_WRITE	0x2u
#define LVX_RF_MMAP	0x4u	/* may be mmap'ed (MMIO BARs) */
#define LVX_RF_IO	0x8u	/* an I/O-port BAR: read/write only */

typedef struct {
	unsigned long size;	/* 0: region absent */
	unsigned int flags;
} lvx_region_t;

/* lvx_backend_t.irq_attach results */
#define LVX_IRQ_NONE	0	/* no interrupt: the env polls the ISR */
#define LVX_IRQ_INTX	1	/* level, masked by the host on delivery */
#define LVX_IRQ_MSI	2	/* edge, nothing to unmask */

typedef struct lvx_backend {
	const char *name;
	/* Region description.  0 ok, < 0 no such region. */
	int (*region_info)(void *dev, unsigned int region, lvx_region_t *ri);
	/* 1, 2 or 4 bytes at a naturally aligned offset.  0 ok, < 0 error
	 * (the env then reads all ones / drops the write). */
	int (*region_read)(void *dev, unsigned int region, unsigned long off,
			   void *buf, unsigned int len);
	int (*region_write)(void *dev, unsigned int region, unsigned long off,
			    const void *buf, unsigned int len);
	/* Map a LVX_RF_MMAP region whole; NULL if it cannot be. */
	void *(*region_map)(void *dev, unsigned int region);
	/*
	 * Interrupts.  attach: route the function's interrupt to the main
	 * loop, which calls lvx_irq_fire(env_index) when it arrives.  Returns
	 * an LVX_IRQ_* kind.  unmask: re-arm an INTx line after the ISR
	 * (no-op for MSI).  detach: stop delivery.
	 */
	int (*irq_attach)(void *dev, int env_index);
	void (*irq_unmask)(void *dev);
	void (*irq_detach)(void *dev);
} lvx_backend_t;

/*
 * DMA memory.  alloc: at least `size' bytes, page aligned, contiguous in
 * bus space, mapped for device access, wholly at bus addresses <= max_bus.
 * Returns the CPU address and sets *bus and *got (the chunk's real size,
 * which may be larger: a hugepage).  NULL if it cannot.  free: unmap
 * (from the IOMMU) and release.
 */
typedef struct lvx_dma_be {
	const char *name;
	void *(*alloc)(void *ctx, unsigned long size, unsigned long max_bus,
		       unsigned long *bus, unsigned long *got);
	void (*free)(void *ctx, void *va, unsigned long bus,
		     unsigned long size);
	void *ctx;
} lvx_dma_be_t;

/* ---- env core entry points the process glue calls ------------------- */

/* Add a PCI function before lvx_env_start.  bdf = bus<<8 | dev<<3 | fn.
 * Returns its env index, < 0 if the table is full. */
int lvx_dev_add(const lvx_backend_t *be, void *dev, unsigned int bdf);
void lvx_dma_backend(const lvx_dma_be_t *be);

/* A statically linked module: metas first, then mappers, then drivers;
 * the env's own module ("udi") first of all. */
typedef struct {
	const char *name;	/* provides (metas) or shortname */
	void *info;		/* &<x>_meta_info / &<x>_init_info */
	int is_meta;
	const char *sprops;	/* NUL-separated property lines */
	unsigned long sprops_len;
} lvx_module_t;

/* Load every module and bind; returns 0 when done (drivers bound). */
int lvx_env_start(const lvx_module_t *mods, unsigned int n);
/* Run due work: timers, region run queue, alloc daemon, polled ISRs.
 * Returns nonzero if it did anything. */
int lvx_env_poll(void);
/* How long the loop may sleep: 0 = work is runnable, > 0 = ms until the
 * next env deadline, -1 = nothing timed. */
long lvx_env_next_ms(void);
/* An interrupt for device env_index arrived (called by the loop). */
void lvx_irq_fire(int env_index);
/* Quiesce every device (bus master off) before memory goes away. */
void lvx_env_quiesce(void);
/* Bytes held by live heap blocks; DMA bytes held by the pool. */
unsigned long lvx_heap_live(void);
unsigned long lvx_dma_pool_bytes(void);
unsigned long lvx_dma_live_bytes(void);
/* IRQ statistics for the tests: fired, unmasked, unclaimed, polled. */
void lvx_irq_stats(unsigned long st[4]);

/* ---- process services the env core calls (lvx_loop.c) ---------------- */
void *lvx_host_alloc(unsigned long size);	/* NULL on exhaustion */
void lvx_host_free(void *p);
unsigned long lvx_host_now_ms(void);
void lvx_host_udelay(unsigned long usec);
void lvx_host_log(const char *buf, unsigned long len);
void lvx_host_abort(void) __attribute__((noreturn));
/* Wait for an fd event (IRQ, TAP, ...) for at most `ms' (< 0: until one
 * arrives), dispatching what arrives. */
void lvx_host_wait(long ms);

#endif /* LVX_BACKEND_H */
