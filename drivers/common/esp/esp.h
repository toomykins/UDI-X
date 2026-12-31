/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/esp/esp.h -- what a 53C9x front end gives to the core.
 *
 * A driver package is esp.c, the whole udi_scsi host adapter, and one front
 * end, which knows how the chip and its DMA engine are wired up. The front
 * end defines esp_front. Its manifest needs the numbers below:
 *
 *   meta 1 udi_bridge
 *   meta 2 udi_scsi
 *   parent_bind_ops 1 0 1 1
 *   child_bind_ops 2 0 2
 *
 * On a PCI card the chip's registers and the DMA engine's are in one register
 * set, and the lists of esp_pio.h do everything. On most boards the engine is
 * another device. Its front end defines ESP_ENGINE_LIST for esp_pio.h and
 * supplies `engine', a third trans list with the entry points ESP_E_*, for a
 * register set of its own.
 *
 * Without any DMA the CPU has to move the bytes between memory and the chip's
 * FIFO. Then `dma' is NULL and the engine list has ESP_E_MOVE.
 */
#ifndef ESP_H
#define ESP_H

/* The bounce buffer for DMA: one piece, aligned to its size, so that it never
 * crosses an address boundary of a DMA engine. */
#define ESP_WINDOW	16384U
#define ESP_WINDOW_BITS	14

/* Entry points of the engine list. It has the memory block of esp_pio.h. */
#define ESP_E_RESET	0	/* stop it and set it up. The result is 0, or
				 * another value for an unknown engine */
#define ESP_E_START	1	/* load and start it, before the chip has its command */
#define ESP_E_MOVE	2	/* without DMA: move bytes until all are moved, the
				 * chip interrupts, or nothing happens for a
				 * moment, which ESP_M_MORE tells */
#define ESP_E_END	3	/* after the chip's interrupt: as FE_DMA_END */
#define ESP_E_OFF	4	/* stop it for good */

typedef struct {
	const char	*name;		/* for messages */
	udi_pio_trans_t	*regs;		/* ESP_PIO_REGS */
	udi_ubit16_t	n_regs;
	udi_pio_trans_t	*intr;		/* ESP_PIO_INTR */
	udi_ubit16_t	n_intr;
	udi_ubit32_t	regset;		/* for udi_pio_map */
	udi_ubit32_t	reg_len;
	udi_ubit16_t	pio_attr;
	/* The engine's limits. ESP_WINDOW_BITS of alignment, one element and
	 * 32-bit driver-mapped lists are required. NULL: there is no DMA.
	 * ESP_M_ADDR is then an offset in the memory block, and a data port
	 * takes 16 bits at a time with the first byte in the upper half. */
	const udi_dma_constraints_attr_spec_t *dma;
	udi_ubit16_t	n_dma;
	udi_ubit16_t	window;		/* size of the bounce buffer */
	udi_pio_trans_t	*engine;	/* NULL: part of regs */
	udi_ubit16_t	n_engine;
	udi_ubit32_t	engine_regset;
	udi_ubit32_t	engine_len;
	udi_ubit16_t	engine_attr;
} esp_front_t;

extern const esp_front_t esp_front;

#endif /* ESP_H */
