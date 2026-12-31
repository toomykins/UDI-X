/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Analog-to-digital converters as udi_gio providers. Version 0.9, DRAFT.
 *
 * A converter that shows its raw results has one child with the attribute
 * gio_type "adc". bind_ack reports the number of its inputs, called channels
 * here, which count from 0 as in the manual. What a channel is connected to
 * depends on the board. A driver that knows the quantity behind a channel, such
 * as a temperature, offers common/hwmon/hwmon_gio.h instead.
 *
 * Data is in 32-bit little-endian words. tr_params is udi_gio_rw_params_t, as
 * for UDI_GIO_OP_READ:
 *
 *   operation          offset_lo  offset_hi  data_buf
 *   ADC_GIO_OP_LIMITS  0          0          returns 3 words: the most bits of a
 *                                            result, the possible numbers of bits
 *                                            (bit N - 1 stands for N), and the
 *                                            reference in millivolts, 0 if it is
 *                                            not known
 *   ADC_GIO_OP_READ    channel    bits       returns 1 word: a new conversion
 *
 * bits 0 stands for the most. A result of N bits is right-aligned: 0 is the
 * lowest voltage, 2^N the reference.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such channel or number of bits, or a data_buf
 *                            of the wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_TIMEOUT         the conversion did not end
 *   UDI_STAT_HW_PROBLEM      the converter returned nonsense
 *   UDI_STAT_NOT_RESPONDING  its registers are gone
 *   UDI_STAT_BUSY            too many requests are waiting
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 * Requests run in order.
 *
 * Version 0.9 has no sequences of channels and no continuous conversion.
 */
#ifndef ADC_GIO_H
#define ADC_GIO_H

#define ADC_GIO_VERSION		0x090

#define ADC_GIO_TYPE		"adc"		/* the gio_type attribute */

#define ADC_GIO_OP_LIMITS	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define ADC_GIO_OP_READ		((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)

/* bytes in data_buf */
#define ADC_GIO_LIMITS_SIZE	12
#define ADC_GIO_READ_SIZE	4

#endif
