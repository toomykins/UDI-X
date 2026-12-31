/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Sensors as udi_gio providers. Version 0.9, DRAFT.
 *
 * Every sensor driver offers the same operations, so a client works with all
 * of them. A chip has one child with the attribute gio_type "hwmon".
 * bind_ack reports the number of its channels, each of which measures one
 * quantity at one place. Which place that is depends on the board.
 *
 * Values are 32-bit two's complement numbers, little-endian, in the unit of
 * their quantity. tr_params is udi_gio_rw_params_t, as for UDI_GIO_OP_READ,
 * with the channel, from 0, in offset_lo. offset_hi is 0 unless mentioned:
 *
 *   operation             data_buf
 *   HWMON_GIO_OP_CHANNEL  returns 1 word: the quantity, and HWMON_LIMIT_LOW and
 *                         HWMON_LIMIT_HIGH if the channel has that limit
 *   HWMON_GIO_OP_READ     returns 2 words: the last measurement, and flags.
 *                         If any flag is set the value means nothing
 *   HWMON_GIO_OP_LIMIT    returns 1 word: the limit. offset_hi is
 *                         HWMON_LIMIT_LOW or HWMON_LIMIT_HIGH
 *   HWMON_GIO_OP_SET_LIMIT  1 word: the limit, rounded to what the chip can
 *                         store. offset_hi as before
 *
 * What the chip does beyond a limit, such as switching an alert line, depends
 * on the chip and the board. A limit stays when the client or the driver goes.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such channel or limit, a limit that the chip
 *                            cannot store, or a data_buf of the wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_HW_PROBLEM      the chip did not answer
 *   UDI_STAT_BUSY            too many requests are waiting
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 *
 * Version 0.9 has no events for limits, and no text for what a channel is.
 */
#ifndef HWMON_GIO_H
#define HWMON_GIO_H

#define HWMON_GIO_VERSION	0x090

#define HWMON_GIO_TYPE		"hwmon"		/* the gio_type attribute */

#define HWMON_GIO_OP_CHANNEL	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define HWMON_GIO_OP_READ	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)
#define HWMON_GIO_OP_LIMIT	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_READ)
#define HWMON_GIO_OP_SET_LIMIT	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_WRITE)

/* quantities. Others can follow */
#define HWMON_QUANTITY		0xFF	/* mask */
#define HWMON_TEMPERATURE	1	/* 0.001 degrees Celsius */
#define HWMON_PRESSURE		2	/* 0.001 Pa */
#define HWMON_MAGNETIC		3	/* flux density, 0.001 microtesla */
#define HWMON_VOLTAGE		4	/* 0.001 V */
#define HWMON_CURRENT		5	/* 0.001 A */
#define HWMON_POWER		6	/* 0.001 W */
#define HWMON_FAN		7	/* speed, revolutions per minute */

#define HWMON_LIMIT_LOW		0x100
#define HWMON_LIMIT_HIGH	0x200

/* flags of a measurement */
#define HWMON_FAULT		1	/* the sensor is broken or missing */
#define HWMON_RANGE		2	/* beyond what it can measure */

#endif
