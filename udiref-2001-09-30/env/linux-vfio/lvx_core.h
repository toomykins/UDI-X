/*
 * env/linux-vfio/lvx_core.h -- state shared by the env core files
 * (lvx_env.c, lvx_pio.c, lvx_dma.c, lvx_bridge.c).  C90.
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
#ifndef LVX_CORE_H
#define LVX_CORE_H

#include "lvx_backend.h"

#define LVX_MAX_DEVS	8

/* PCI command register bits */
#define LVX_CMD_IO	0x0001u
#define LVX_CMD_MEM	0x0002u
#define LVX_CMD_MASTER	0x0004u

typedef struct {
	const lvx_backend_t *be;
	void *bdev;
	unsigned int bdf;
	int irq_kind;			/* LVX_IRQ_*, valid when nisr > 0  */
	int nisr;			/* ISR attachments on this device  */
	volatile unsigned char *bar_va[6];	/* mmap'ed BARs (cached) */
	unsigned long bar_size[6];
	unsigned char bar_tried[6];
} lvx_dev_t;

extern lvx_dev_t lvx_devs[LVX_MAX_DEVS];
extern int lvx_ndevs;

/* lvx_pio.c: configuration space helpers (little-endian values). */
udi_ubit32_t lvx_cfg_read(int dev, unsigned int off, unsigned int width);
void lvx_cfg_write(int dev, unsigned int off, unsigned int width,
		   udi_ubit32_t val);
void lvx_cmd_enable(int dev, unsigned int bits);

/* lvx_bridge.c: run polled ISRs; nonzero if any device is polled. */
int lvx_irq_poll(void);
int lvx_irq_polling(void);

#endif /* LVX_CORE_H */
