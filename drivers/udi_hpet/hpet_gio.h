/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What udi_hpet offers besides the operations of ../common/timer/timer_gio.h.
 * Version 0.9, DRAFT.
 *
 *   operation            offset_lo  offset_hi  data_buf
 *   HPET_GIO_OP_COUNTER  0          0          returns 4 words: the low and the
 *                                              high half of the main counter,
 *                                              femtoseconds in a tick, and the
 *                                              counter's width, 32 or 64 bits
 *
 * The counter never stops while the driver is bound. A 32-bit one has 0 in its
 * high half and starts again from 0.
 *
 * The timers of an HPET can differ in the interrupt lines that they reach. One
 * that cannot reach the line of the host never runs: LIMITS and START get
 * UDI_STAT_NOT_SUPPORTED. The counter needs no interrupt.
 *
 * Twelve requests can wait. The next one gets UDI_STAT_BUSY.
 *
 * The driver works out the number of expiries from the counter, so READ also has
 * those whose interrupt was held up. They are lost only if that takes longer
 * than 2^32 ticks.
 */
#ifndef HPET_GIO_H
#define HPET_GIO_H

#define HPET_GIO_VERSION	0x090

#define HPET_GIO_OP_COUNTER	((UDI_GIO_OP_CUSTOM + 16) | UDI_GIO_DIR_READ)

/* bytes in data_buf */
#define HPET_GIO_COUNTER_SIZE	16

#endif
