/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Registers, commands and status bits of the NEC 765 family of floppy disk
 * controllers, as in Intel's 82077AA data sheet (order number 290166). The
 * driver uses only what the 82077AA and the later 82078 have in common.
 */
#ifndef FDC_REG_H
#define FDC_REG_H

/* registers */
#define FD_DOR		2	/* digital output */
#define FD_MSR		4	/* main status, read */
#define FD_FIFO		5	/* commands, data and results */
#define FD_DIR		7	/* digital input, read */
#define FD_CCR		7	/* configuration control, write: data rate */

#define DOR_RUN		0x04	/* clear: the controller is in reset */
#define DOR_GATE	0x08	/* PC/AT mode: DRQ and INT are driven */
#define DOR_MOTOR	0x10	/* drive 0, the next bits are for the others */

#define MSR_RQM		0x80	/* the FIFO wants a byte or has one */
#define MSR_DIO		0x40	/* it has one */
#define MSR_NDMA	0x20	/* data phase without DMA */
#define MSR_BUSY	0x10	/* a command is in progress */

#define DIR_CHANGED	0x80

/* commands */
#define CMD_SPECIFY	0x03
#define CMD_SENSE_DRIVE	0x04
#define CMD_WRITE	0x05
#define CMD_READ	0x06
#define CMD_RECALIBRATE	0x07
#define CMD_SENSE_INT	0x08
#define CMD_READ_ID	0x0A
#define CMD_SEEK	0x0F
#define CMD_VERSION	0x10
#define CMD_PERPENDICULAR 0x12
#define CMD_CONFIGURE	0x13
#define CMD_MFM		0x40	/* double density */
#define CMD_MT		0x80	/* go on with head 1 */

/* status register 0 */
#define ST0_CODE	0xC0
#define ST0_ABNORMAL	0x40
#define ST0_INVALID	0x80
#define ST0_POLL	0xC0	/* after a reset, once for each drive */
#define ST0_SEEK_END	0x20
#define ST0_NO_TRACK0	0x10
/* status register 1 */
#define ST1_END		0x80	/* went past the last sector: no terminal count */
#define ST1_CRC		0x20
#define ST1_OVERRUN	0x10
#define ST1_NO_DATA	0x04
#define ST1_PROTECTED	0x02
#define ST1_NO_MARK	0x01
/* status register 3 */
#define ST3_PROTECTED	0x40

#endif
