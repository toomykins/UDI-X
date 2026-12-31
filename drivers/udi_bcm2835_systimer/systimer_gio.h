/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_bcm2835_systimer offers besides the operations of
 * ../common/timer/timer_gio.h. Version 0.9, DRAFT.
 *
 *   operation                offset_lo  offset_hi  data_buf
 *   SYSTIMER_GIO_OP_COUNTER  0          0          returns 2 words, 32 bits and
 *                                                  little-endian: the low and the
 *                                                  high half of the counter
 *
 * The counter has 64 bits, counts microseconds and never stops.
 *
 * Timer 0 is compare register 1 of the hardware and timer 1 is number 3. The
 * graphics processor has the other two.
 *
 * The driver works out the number of expiries from the counter, so READ also has
 * those whose interrupt was held up. They are lost only if that takes longer
 * than 2^32 microseconds.
 */
#ifndef SYSTIMER_GIO_H
#define SYSTIMER_GIO_H

#define SYSTIMER_GIO_VERSION	0x090

#define SYSTIMER_GIO_OP_COUNTER	((UDI_GIO_OP_CUSTOM + 16) | UDI_GIO_DIR_READ)

/* bytes in data_buf */
#define SYSTIMER_GIO_COUNTER_SIZE	8

#endif
