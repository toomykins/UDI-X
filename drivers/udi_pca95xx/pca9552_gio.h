/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_pca95xx offers for a PCA9552 besides common/gpio/gpio_gio.h.
 * Version 0.9, DRAFT.
 *
 * The chip has two blinkers. A pin with the function GPIO_GIO_ALT(0) or
 * GPIO_GIO_ALT(1) is low, with its LED lit, for a part of each period of
 * blinker 0 or 1. One operation sets a blinker:
 *
 *   PCA9552_GIO_OP_BLINKER   offset_lo  0 or 1
 *                            offset_hi  PCA9552_GIO_BLINK(prescaler, off)
 *                            no data_buf
 *
 * Both are 0 to 255. The period is (prescaler + 1) / 44 seconds, and the LED
 * is lit for (256 - off) / 256 of it. With a prescaler of 0 it looks dimmed.
 */
#ifndef PCA9552_GIO_H
#define PCA9552_GIO_H

#define PCA9552_GIO_VERSION	0x090

#define PCA9552_GIO_OP_BLINKER	(UDI_GIO_OP_CUSTOM + 16)
#define PCA9552_GIO_BLINK(prescaler, off) \
	((udi_ubit32_t)(prescaler) << 8 | (off))

#endif
