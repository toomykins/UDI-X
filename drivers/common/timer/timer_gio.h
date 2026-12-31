/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Hardware timers as udi_gio providers. Version 0.9, DRAFT.
 *
 * Every timer driver can offer the same operations, so that a client works with
 * all of them. A driver has one child for all timers of its device, with the
 * attribute gio_type "timer". bind_ack reports their number. They count from 0.
 *
 * Data is in 32-bit little-endian words. A time is two of them: seconds, then
 * nanoseconds below 1000000000. tr_params is udi_gio_rw_params_t, as for
 * UDI_GIO_OP_READ:
 *
 *   operation            offset_lo  offset_hi  data_buf
 *   TIMER_GIO_OP_LIMITS  timer      0          returns 2 times: the shortest
 *                                              and the longest period
 *   TIMER_GIO_OP_START   timer      mode       1 time: the period
 *   TIMER_GIO_OP_STOP    timer      0          none
 *   TIMER_GIO_OP_READ    timer      0          returns 6 words: what it does
 *                                              now, how often it has expired,
 *                                              the time since the start or the
 *                                              last expiry, and the period
 *
 * mode is TIMER_GIO_ONCE or TIMER_GIO_REPEAT. START sets the timer going from
 * zero, whatever it did before. The hardware counts ticks, so the period is
 * rounded to the nearest that it can do. READ returns the rounded one.
 *
 * READ says TIMER_GIO_STOPPED, TIMER_GIO_ONCE or TIMER_GIO_REPEAT. The number
 * of expiries is since the last START and wraps at 32 bits. If the interrupt is
 * held up for more than a period, expiries are missed. The time is 0 unless
 * the timer runs. Number * period + time never goes back while a repeating
 * timer runs.
 *
 * Each expiry causes a udi_gio_event_ind whose event_code is the timer.
 * event_params is not used. While the client keeps an event, further ones of a
 * timer are reported as one: READ has the number. After STOP or START one
 * event from before may still arrive.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such timer or mode, not a time, a period out of
 *                            the limits, or a data_buf of the wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_HW_PROBLEM      the registers could not be reached
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 * Requests run in order. All timers are stopped when a client binds, and
 * again when it unbinds.
 */
#ifndef TIMER_GIO_H
#define TIMER_GIO_H

#define TIMER_GIO_VERSION	0x090

#define TIMER_GIO_TYPE		"timer"		/* the gio_type attribute */

#define TIMER_GIO_OP_LIMITS	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define TIMER_GIO_OP_START	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)
#define TIMER_GIO_OP_STOP	(UDI_GIO_OP_CUSTOM + 2)
#define TIMER_GIO_OP_READ	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ)

#define TIMER_GIO_STOPPED	0
#define TIMER_GIO_ONCE		1
#define TIMER_GIO_REPEAT	2

/* bytes in data_buf */
#define TIMER_GIO_LIMITS_SIZE	16
#define TIMER_GIO_START_SIZE	8
#define TIMER_GIO_READ_SIZE	24

#endif
