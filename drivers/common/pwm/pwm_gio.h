/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A pulse width modulator as a udi_gio provider. Version 0.9, DRAFT.
 *
 * The provider has one child, with the attribute gio_type "pwm", and up to
 * PWM_GIO_OUTPUTS outputs, numbered from 1. All have the same period. In each
 * period an output is high for its own time and low for the rest. Times are in
 * nanoseconds. The driver uses the nearest that the hardware can make, not
 * longer for the period. bind_ack reports the number of outputs.
 *
 * tr_params is a udi_gio_rw_params_t for all operations. Fields that are not
 * mentioned must be 0, and data_buf empty. Numbers in it are 32 bits wide and
 * little-endian.
 *
 *   PWM_GIO_OP_RUN    Start a new period now. offset_lo is its length,
 *                     offset_hi PWM_GIO_REPEAT or PWM_GIO_ONCE, and data_buf
 *                     has the high time of each output. ONCE makes a single
 *                     pulse per output. Its answer comes when the period is
 *                     over and all outputs are low. A high time as long as
 *                     the period is possible with REPEAT only.
 *   PWM_GIO_OP_HIGH   Change the high time of output offset_lo to offset_hi
 *                     without disturbing the period. Only after a RUN with
 *                     PWM_GIO_REPEAT since the client was bound.
 *   PWM_GIO_OP_STOP   All outputs become low at once.
 *   PWM_GIO_OP_STATE  Fills a data_buf of PWM_STATE_SIZE bytes with what the
 *                     hardware does, PWM_STATE_xxx.
 *
 * Neither bind nor unbind changes a repeating wave: a display must not go
 * dark because its driver is replaced. An unbind ends a single pulse.
 *
 * The answer is udi_gio_xfer_ack, or udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  values that make no sense or that the hardware
 *                            cannot do
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_BUSY            RUN while a single period is not over
 *   UDI_STAT_ABORTED         STOP ended the single period
 *   UDI_STAT_TIMEOUT         the single period does not end
 *   UDI_STAT_HW_PROBLEM      the registers do not work
 *   UDI_STAT_TERMINATED      the client was unbound
 * After the first three nothing has changed.
 */
#ifndef PWM_GIO_H
#define PWM_GIO_H

#define PWM_GIO_VERSION	0x090

#define PWM_GIO_TYPE	"pwm"		/* the gio_type attribute */
#define PWM_GIO_OUTPUTS	3

#define PWM_GIO_OP_RUN	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)
#define PWM_GIO_OP_HIGH	(UDI_GIO_OP_CUSTOM + 1)
#define PWM_GIO_OP_STOP	(UDI_GIO_OP_CUSTOM + 2)
#define PWM_GIO_OP_STATE ((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ)

#define PWM_GIO_STOPPED	0
#define PWM_GIO_REPEAT	1
#define PWM_GIO_ONCE	2
#define PWM_GIO_FOREIGN	3	/* in STATE: firmware uses the hardware in a
				 * way that these operations cannot express */

/* Offsets in the answer to PWM_GIO_OP_STATE */
#define PWM_STATE_MODE	0
#define PWM_STATE_PERIOD 4	/* 0 unless REPEAT or ONCE, as are the others */
#define PWM_STATE_HIGH(output)	(4 + 4 * (output))
#define PWM_STATE_CLOCK	20	/* in Hz. One cycle is the finest step */
#define PWM_STATE_SIZE	24

#endif
