/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * I2C and SMBus controllers as udi_gio providers. Version 0.9, DRAFT.
 *
 * Every controller driver offers the same single operation, so a client
 * works with all of them. A driver has one child per bus, with the attribute
 * gio_type "i2c". bind_ack reports the longest data_buf that the controller
 * can take, in bytes.
 *
 * I2C_GIO_OP_XFER is one transfer on the bus, from START to STOP:
 *
 *   tr_params   udi_gio_rw_params_t, as for UDI_GIO_OP_READ
 *     offset_lo   the 7-bit slave address, plus I2C_GIO_COUNTED or 0
 *     offset_hi   how many bytes to write, W
 *   data_buf    the bytes on the bus, without the address bytes
 *
 * The first W bytes of data_buf are written. If data_buf is longer, a
 * repeated START follows and the rest is filled with bytes read, R of them.
 * With W = 0 the transfer only reads. An empty or missing data_buf sends just
 * the address with the write bit, SMBus Quick Command, to see who answers.
 * The SMBus protocols, without PEC, are such transfers:
 *
 *   Send Byte          W = 1            command
 *   Receive Byte       W = 0, R = 1     data
 *   Write Byte, Word   W = 2, 3         command, data, low byte first
 *   Read Byte, Word    W = 1, R = 1, 2  command, then data
 *   Process Call       W = 3, R = 2     command, word, then a word
 *   Block Write        W = 2 + n        command, n, n data bytes
 *   Block Read         W = 1, counted   command, then n, n data bytes
 *
 * I2C_GIO_COUNTED is for the last one: the slave says how much to read. The
 * first byte read is a count n from 1 to I2C_GIO_BLOCK_MAX and n more
 * follow. data_buf must have R = 1 + I2C_GIO_BLOCK_MAX bytes of room. It is
 * cut to W + 1 + n bytes when the transfer succeeds.
 *
 * Quick Command with the read bit is not offered.
 *
 * Many controllers can only do some shapes. PC SMBus hosts, for example,
 * know nothing but the SMBus protocols. A driver refuses what its controller
 * cannot do before anything reaches the bus.
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  wrong W, address, flag or data_buf size
 *   UDI_STAT_NOT_SUPPORTED   another operation, or a shape that this
 *                            controller cannot do
 *   UDI_STAT_NOT_RESPONDING  no slave acknowledged the address, or it
 *                            refused a byte
 *   UDI_STAT_ABORTED         another master won the bus: may be repeated
 *   UDI_STAT_DATA_ERROR      the count was 0 or above I2C_GIO_BLOCK_MAX
 *   UDI_STAT_TIMEOUT         no end in sight, the driver gave up
 *   UDI_STAT_HW_PROBLEM      the controller failed
 *   UDI_STAT_BUSY            I2C_GIO_QUEUE requests are already waiting, or
 *                            somebody else is using the controller
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 * A request that failed on the bus may have written some of its bytes.
 * Requests run one at a time, in order. Nothing is retried.
 *
 * A client should know the device it writes to. Memory modules, voltage
 * regulators and monitors keep vital settings behind I2C.
 */
#ifndef I2C_GIO_H
#define I2C_GIO_H

#define I2C_GIO_VERSION	0x090

#define I2C_GIO_TYPE	"i2c"		/* the gio_type attribute */

#define I2C_GIO_OP_XFER	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)

/* offset_lo */
#define I2C_GIO_ADDR	0x0000007FUL
#define I2C_GIO_COUNTED	0x00010000UL

#define I2C_GIO_BLOCK_MAX 32		/* data bytes, as in SMBus 2.0 */
#define I2C_GIO_QUEUE	8

#endif
