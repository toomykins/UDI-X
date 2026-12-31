/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The operations of udi_sunxi_sysreg for its udi_gio clients. Version 0.9,
 * DRAFT. tr_params is udi_gio_rw_params_t with the offset in bytes. offset_hi
 * is always 0. Words are 32 bits, little-endian.
 *
 * Fuses: the child has gio_type "fuses". bind_ack reports their size, 256
 * bytes in the H3.
 *   UDI_GIO_OP_READ  any part of them. Byte N of word M is at 4 * M + N, as in
 *                    the cells of a device tree. The H3's chip ID is in the
 *                    first 16 bytes.
 *
 * Registers: the child has gio_type "sunxi_sysreg" and the attribute compatible
 * of the block. offset_lo is a register's address in it. bind_ack reports 0.
 *   UDI_GIO_OP_READ  4 bytes: the register
 *   SYSREG_GIO_OP_UPDATE  2 words: which bits to change, and their new values.
 *                    The other bits of the second word do not matter. Nobody
 *                    else can change the register in between.
 *
 *   block  offset  bits that UPDATE may change
 *   H3 system control ("allwinner,sun8i-h3-system-control")
 *          0x24    none. Version of the chip
 *          0x30    all but 14. Clock and PHY of the Ethernet controller
 *   R40 system control ("allwinner,sun8i-r40-system-control")
 *          0x00    0 to 30. SRAM C1: CPU or video engine
 *          0x04    0, 4, 5, 8, 9, 12, 31. The other SRAM areas
 *          0x24    none. Version: the chip in bits 16 to 31, as 0x1701
 *          0xbc    none. Where CPUs 1 to 3 start. Only if the node's register
 *                  set reaches that far
 *   H3 CPU configuration ("allwinner,sun8i-h3-cpucfg")
 *          none can be changed: they reset and start CPUs
 *          0x000   0x040 + 0x40 * CPU: resets
 *          0x044 + 0x40 * CPU: control   0x048 + 0x40 * CPU: status
 *          0x140   system reset          0x144   clock gates
 *          0x184   general control       0x1a0   super standby flag
 *          0x1a4   where CPUs 1 to 3 start
 *
 * The request is answered by udi_gio_xfer_ack, or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such fuses or register, bits that UPDATE may
 *                            not change, or a data_buf of the wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_BUSY            eight requests wait already
 *   UDI_STAT_HW_PROBLEM      the fuses did not answer in time
 *   UDI_STAT_TERMINATED      the client was unbound
 */
#ifndef SUNXI_SYSREG_GIO_H
#define SUNXI_SYSREG_GIO_H

#define SYSREG_GIO_VERSION	0x090

/* the gio_type attribute */
#define FUSES_GIO_TYPE		"fuses"
#define SYSREG_GIO_TYPE		"sunxi_sysreg"

#define SYSREG_GIO_OP_UPDATE	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)

#endif
