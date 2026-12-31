/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The HDMI transmitter SiI9022 as a udi_gio provider. Version 0.9, DRAFT.
 *
 * The driver has one child, with the attribute gio_type "sii9022". The display
 * controller in front of the chip makes the picture, 24 bits of RGB for each
 * pixel, and its driver or a client of both tells the chip about it. All
 * words in data_buf are little-endian and have 32 bits. offset_hi is 0.
 *
 * SII9022_GIO_OP_STATUS returns two words, SII9022_GIO_PLUGGED and so on, and
 * the chip's three ID bytes, the first in the low byte. Nothing tells the client
 * when a display is plugged in or out: ask now and then.
 *
 * SII9022_GIO_OP_EDID returns block offset_lo, 0 or 1, of the display's EDID,
 * SII9022_GIO_EDID_SIZE bytes. Byte 126 of block 0 is the number of blocks
 * after it. The I2C bus is not free for others meanwhile.
 *
 * SII9022_GIO_OP_MODE sets the picture up and switches the output on. Before,
 * the display controller must run in this mode. data_buf has five words:
 * the pixel clock in kHz, width, height, frames per second, and the video code
 * of CTA-861, or 0. offset_lo is SII9022_GIO_HDMI, or 0 for a display that only
 * knows DVI. The EDID tells, and DVI has no sound and no video code.
 *
 * SII9022_GIO_OP_OFF switches the output off.
 *
 * Requests run one at a time. The failures are
 *   UDI_STAT_NOT_UNDERSTOOD  wrong offset, size, or a mode that the chip cannot do
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_NOT_RESPONDING  EDID: no display, or it does not answer
 *   UDI_STAT_TIMEOUT         EDID: the chip does not hand its bus over
 *   UDI_STAT_DATA_ERROR      EDID: the block has a wrong sum
 *   UDI_STAT_HW_PROBLEM      the chip does not answer. After MODE the output
 *                            may be off
 *   UDI_STAT_BUSY            too many requests are waiting
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 */
#ifndef SII9022_GIO_H
#define SII9022_GIO_H

#define SII9022_GIO_VERSION	0x090

#define SII9022_GIO_TYPE	"sii9022"	/* the gio_type attribute */

#define SII9022_GIO_OP_STATUS	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define SII9022_GIO_OP_EDID	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)
#define SII9022_GIO_OP_MODE	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_WRITE)
#define SII9022_GIO_OP_OFF	(UDI_GIO_OP_CUSTOM + 3)

#define SII9022_GIO_STATUS_SIZE	8
#define SII9022_GIO_EDID_SIZE	128
#define SII9022_GIO_MODE_SIZE	20

/* OP_STATUS */
#define SII9022_GIO_PLUGGED	0x1	/* a display is there */
#define SII9022_GIO_ON		0x2	/* the output is on */
/* OP_STATUS, and offset_lo of OP_MODE */
#define SII9022_GIO_HDMI	0x4

/* OP_MODE */
#define SII9022_GIO_CLOCK_MIN	25000UL	/* kHz */
#define SII9022_GIO_CLOCK_MAX	165000UL

#endif
