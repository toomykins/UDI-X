/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_sr, for its clients. Version 0.9, DRAFT.
 *
 * udi_x_blk reads the disc. It has no operations for the drive's tray, so
 * udi_sr offers a second child for them, a udi_gio provider with the
 * gio_type "cdrom_tray". bind_ack reports size 0: UDI_GIO_OP_READ and WRITE
 * are not supported. tr_params is ignored.
 *
 * LOCK keeps the button and the host from taking the disc out. The driver
 * renews the lock when the disc changes and drops it when the client unbinds.
 * EJECT does not wait for readers: they get NO_MEDIUM or MEDIA_CHANGED.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an unknown operation, or the drive or its host
 *                            adapter does not know the command
 *   UDI_STAT_NOT_UNDERSTOOD  a data_buf of the wrong size
 *   UDI_STAT_INVALID_STATE   EJECT while the tray is locked, TOC without a
 *                            disc
 *   UDI_STAT_BUSY            SR_TRAY_QUEUE requests are already waiting
 *   UDI_STAT_NOT_RESPONDING  the drive is gone
 *   UDI_STAT_TERMINATED      the client was unbound
 *   UDI_STAT_TIMEOUT, UDI_STAT_HW_PROBLEM  the command failed
 */
#ifndef SR_TRAY_H
#define SR_TRAY_H

#define SR_TRAY_VERSION	0x090
#define SR_TRAY_QUEUE	4

/* no data */
#define SR_OP_LOCK	(UDI_GIO_OP_CUSTOM + 0)
#define SR_OP_UNLOCK	(UDI_GIO_OP_CUSTOM + 1)
#define SR_OP_EJECT	(UDI_GIO_OP_CUSTOM + 2)	/* open the tray */
#define SR_OP_LOAD	(UDI_GIO_OP_CUSTOM + 3)	/* close it */

/* data_buf of SR_STATUS_LEN bytes, multi-byte fields big-endian:
 *  0 SR_ST_*   2 MMC profile (0: none, or not known)
 *  4 media_gen of udi_x_blk   8 blocks   12 block size */
#define SR_OP_STATUS	((UDI_GIO_OP_CUSTOM + 4) | UDI_GIO_DIR_READ)
#define SR_STATUS_LEN	16
#define SR_ST_DISC	0x01	/* readable */
#define SR_ST_OPEN	0x02	/* the tray, if the drive reports it */
#define SR_ST_LOCKED	0x04

/* data_buf of 4 to SR_TOC_MAX bytes becomes the answer to READ TOC, format 0
 * with block addresses (MMC-6 6.25). It may come back shorter. */
#define SR_OP_TOC	((UDI_GIO_OP_CUSTOM + 5) | UDI_GIO_DIR_READ)
#define SR_TOC_MAX	804

/* udi_gio_event_ind codes, without parameters. Equal events that the client
 * has not yet answered are sent once. */
#define SR_EV_MEDIA	1	/* another disc, or none: ask for STATUS */
#define SR_EV_EJECT	2	/* the button was pressed while locked */

#endif
