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
 */
#ifndef ESP_H
#define ESP_H

/* The bounce buffer: one piece, aligned to its size, so that it never crosses
 * an address boundary of a DMA engine. */
#define ESP_WINDOW	16384U
#define ESP_WINDOW_BITS	14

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
	 * 32-bit driver-mapped lists are required. */
	const udi_dma_constraints_attr_spec_t *dma;
	udi_ubit16_t	n_dma;
} esp_front_t;

extern const esp_front_t esp_front;

#endif /* ESP_H */
