/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_gio children of drivers/udi_i8237, for their clients. Version 0.9,
 * DRAFT. Each child is one ISA DMA channel, with the attributes
 *	gio_type	string	I8237_GIO_TYPE
 *	dma_channel	ubit32	0 to 3 or 5 to 7
 *	dma_width	ubit32	1 or 2, the bytes that move at a time
 *
 * The driver has a DMA buffer for each bound channel, whose size bind_ack
 * reports. A client fills it, starts the channel and then tells its device to
 * transfer, or it starts the channel first and takes the data afterwards.
 * tr_params is always a udi_gio_rw_params_t.
 *
 * UDI_GIO_OP_READ, UDI_GIO_OP_WRITE
 *	copy data_buf from or to the buffer at offset. Also while the channel is
 *	open, for a client that follows a cyclic transfer.
 * I8237_GIO_OP_START
 *	open the channel for the first offset_lo bytes of the buffer. offset_hi
 *	has the direction and flags below. No data_buf. The answer comes when
 *	the device may begin. UDI_STAT_INVALID_STATE: the channel is open.
 * I8237_GIO_OP_WAIT
 *	answered when the controller has counted all bytes. That also closes
 *	the channel, unless it is cyclic. Then each end answers one WAIT.
 *	offset_lo is a limit in milliseconds, or 0: none. After
 *	UDI_STAT_TIMEOUT the channel is still open. UDI_STAT_ABORTED: a STOP came
 *	first. UDI_STAT_INVALID_STATE: nothing was started. One at a time, the
 *	next gets UDI_STAT_BUSY. Other requests overtake it.
 * I8237_GIO_OP_STOP
 *	close the channel. The device must not need it any more. Without effect if
 *	it is closed.
 * I8237_GIO_OP_STATUS
 *	data_buf gets I8237_STATUS_SIZE bytes, two little-endian words: the
 *	bytes that were not moved yet, and the I8237_S_ flags. Right after a
 *	STOP, that is what the device left over.
 *
 * Other answers: UDI_STAT_NOT_UNDERSTOOD for a bad parameter or data_buf,
 * UDI_STAT_NOT_SUPPORTED for another operation, UDI_STAT_BUSY if too many
 * wait, UDI_STAT_HW_PROBLEM, and UDI_STAT_TERMINATED after an unbind, which
 * closes the channel.
 */
#ifndef I8237_GIO_H
#define I8237_GIO_H

#define I8237_GIO_VERSION	0x090
#define I8237_GIO_TYPE		"isadma"

#define I8237_GIO_OP_START	(UDI_GIO_OP_CUSTOM + 0)
#define I8237_GIO_OP_WAIT	(UDI_GIO_OP_CUSTOM + 1)
#define I8237_GIO_OP_STOP	(UDI_GIO_OP_CUSTOM + 2)
#define I8237_GIO_OP_STATUS	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ)

/* offset_hi of START: one direction, and perhaps CYCLIC */
#define I8237_FROM_DEVICE	0x04	/* the device's data goes to memory */
#define I8237_TO_DEVICE		0x08
#define I8237_CYCLIC		0x10	/* start over at the end */

#define I8237_STATUS_SIZE	8
#define I8237_S_OPEN		0x01	/* the device can transfer */
#define I8237_S_ENDED		0x02	/* all bytes moved since START, or the last WAIT */
#define I8237_S_REQUEST		0x04	/* the device requests a transfer now */

#endif
