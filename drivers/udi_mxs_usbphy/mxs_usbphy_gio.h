/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The custom udi_gio operations of drivers/udi_mxs_usbphy. Version 0.9,
 * draft: PROVENANCE.md has the open question. Data is little-endian 32-bit
 * words. tr_params is a udi_gio_rw_params_t and is ignored.
 *
 * UDI_STAT_NOT_SUPPORTED answers any other operation, UDI_STAT_NOT_UNDERSTOOD
 * a bad argument, UDI_STAT_BUSY a request while one is under way, and
 * UDI_STAT_NOT_RESPONDING a PHY whose registers read as all ones.
 */
#ifndef MXS_USBPHY_GIO_H
#define MXS_USBPHY_GIO_H

/* 16 bytes: the registers PWD, CTRL, STATUS and VERSION. */
#define MXSPHY_OP_STATUS	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define MXSPHY_STATUS_SIZE	16

/* 4 bytes: 1 to watch for the disconnection of a high-speed device, 0 not to.
 * The host turns it on after a high-speed device was reset and enabled, and
 * off when the device has gone: at any other time the detector is wrong. */
#define MXSPHY_OP_DETECT	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)

#endif
