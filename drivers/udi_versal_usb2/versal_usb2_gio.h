/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The custom udi_gio operations of drivers/udi_versal_usb2. Version 0.9,
 * draft: PROVENANCE.md has the open question. Data is little-endian 32-bit
 * words. tr_params is a udi_gio_rw_params_t and is ignored.
 *
 * UDI_STAT_NOT_SUPPORTED answers any other operation, UDI_STAT_NOT_UNDERSTOOD
 * a bad argument, UDI_STAT_BUSY a request while one is under way, and
 * UDI_STAT_NOT_RESPONDING a wrapper whose registers read as all ones.
 */
#ifndef VERSAL_USB2_GIO_H
#define VERSAL_USB2_GIO_H

/* 32 bytes: the registers BUS_FILTER, PORT, JITTER_ADJUST, BIGENDIAN,
 * COHERENCY, XHC_BME, IR_STATUS and IR_MASK. */
#define VUSB2_OP_STATUS		((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define VUSB2_STATUS_SIZE	32

/* The errors in IR_STATUS: an access to an address that nothing decodes, and
 * a host system error of the controller. */
#define VUSB2_ERR_DECODE	0x1
#define VUSB2_ERR_SYSTEM	0x2
#define VUSB2_ERRORS		0x3

/* 4 bytes: the errors to clear. */
#define VUSB2_OP_CLEAR		((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_WRITE)

/* 4 bytes: 1 to send the controller's DMA through the coherent interconnect,
 * 0 not to. Only while the controller is stopped. */
#define VUSB2_OP_COHERENCY	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_WRITE)

#endif
