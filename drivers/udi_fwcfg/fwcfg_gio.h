/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_fwcfg, for its clients. Version 0.9,
 * DRAFT. The driver has up to three children, told apart by the attribute
 * gio_type. For all of them bind_ack reports size 0, up to eight requests
 * wait, and one runs at a time.
 *
 * The answer is udi_gio_xfer_ack, or udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation that this child does not have, or a
 *                            write to a device without DMA
 *   UDI_STAT_NOT_UNDERSTOOD  a bad length, offset, item or note
 *   UDI_STAT_DATA_ERROR      the device refused a write: the item is read-only
 *                            or absent, or it ends before the data does
 *   UDI_STAT_HW_PROBLEM      a register access failed, now or when DMA was
 *                            started earlier, or an earlier request timed out.
 *                            The device may still use the driver's memory
 *   UDI_STAT_TIMEOUT         the device did not finish
 *   UDI_STAT_RESOURCE_UNAVAIL  there is no memory for a note
 *   UDI_STAT_BUSY            eight requests of this child wait already
 *   UDI_STAT_TERMINATED      the client was unbound
 */
#ifndef FWCFG_GIO_H
#define FWCFG_GIO_H

#define FWCFG_GIO_VERSION	0x090

/*
 * gio_type "fw_cfg": the items of the device. Always there.
 *
 * UDI_GIO_OP_READ and UDI_GIO_OP_WRITE have udi_gio_rw_params_t:
 *   offset_lo   where to start in the item, in bytes
 *   offset_hi   the item's key, 0 to 0x3FFF, or 0x8000 to 0xBFFF for those
 *               that belong to the architecture
 *
 * The device does not tell how long an item is. An absent item, and what is
 * past the end of one, read as zeroes. FWCFG_OP_LOOKUP has the size of a file.
 * Without DMA an item can only be read from its start. The driver does that,
 * but refuses to go beyond FWCFG_PIO_MAX.
 *
 * A write has at most FWCFG_WRITE_MAX bytes, and the device does all of it or
 * nothing. Only a few files take one.
 */
#define FWCFG_GIO_TYPE		"fw_cfg"
#define FWCFG_WRITE_MAX		2048
#define FWCFG_PIO_MAX		0x1000000UL

/*
 * Find a file by its name. data_buf has FWCFG_ENTRY_SIZE bytes. The name goes
 * in, ended by a 0 byte. The answer is the same name, with the numbers in
 * little-endian byte order. A size of 0 and a key of 0 mean that there is no
 * such file. The size can change when the machine is reset.
 */
#define FWCFG_OP_LOOKUP	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define FWCFG_ENTRY_NAME	0
#define  FWCFG_NAME_SIZE	56	/* with the 0 byte */
#define FWCFG_ENTRY_LENGTH	56	/* 32 bits */
#define FWCFG_ENTRY_KEY		60	/* 32 bits */
#define FWCFG_ENTRY_SIZE	64

/*
 * gio_type "vmcoreinfo": present with QEMU's -device vmcoreinfo.
 *
 * data_buf is one complete ELF note, padded to a multiple of four bytes, for
 * the dumps that the host makes of this machine. The driver keeps a copy where
 * the host can find it. The next note replaces it. An empty or missing data_buf
 * withdraws it, and so does unloading the driver. It stays when the client
 * unbinds.
 */
#define VMCOREINFO_GIO_TYPE	"vmcoreinfo"
#define VMCOREINFO_OP_SET	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)
#define VMCOREINFO_MAX		0x10000UL

/*
 * gio_type "vmgenid": present with QEMU's -device vmgenid.
 *
 * data_buf becomes the 16 bytes of the generation ID, in the byte order of
 * Microsoft's specification: the first three fields of the GUID are little-endian.
 * The ID differs once the machine continues from an older state or as a copy.
 * There is no event for that. A client asks when it matters.
 */
#define VMGENID_GIO_TYPE	"vmgenid"
#define VMGENID_OP_GET		((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define VMGENID_SIZE		16

#endif
