/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The operations of udi_ppc_soc for the two board registers of the 405EP
 * evaluation board ("Bubinga"). Version 0.9, DRAFT. The child has the attribute
 * gio_type "registers" and a size of 2. tr_params is udi_gio_rw_params_t.
 *
 *   operation                    offset_lo  offset_hi  data_buf
 *   UDI_GIO_OP_READ, _WRITE      0 or 1     0          1 or 2 bytes
 *   BUBINGA_FPGA_GIO_OP_UPDATE   0 or 1     0          2 bytes: which bits, and
 *                                                      their new values
 *
 * UPDATE leaves the other bits as they are. Some bits only show how switches
 * are set. The driver does not know which, so a write is not checked.
 *
 * The answers are udi_gio_xfer_ack, or udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  no such register, or a data_buf of the wrong size
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_HW_PROBLEM      the registers could not be reached
 *   UDI_STAT_TERMINATED      the client was unbound
 *
 * The names of the bits are from U-Boot's configuration of the board.
 */
#ifndef BUBINGA_FPGA_GIO_H
#define BUBINGA_FPGA_GIO_H

#define BUBINGA_FPGA_GIO_TYPE		"registers"	/* the gio_type attribute */

#define BUBINGA_FPGA_GIO_OP_UPDATE	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_WRITE)

/* register 0 */
#define BUBINGA_FPGA_PLL_RANGE		0x80	/* of the SDRAM clock */
#define BUBINGA_FPGA_EXT_INT_OFF	0x20
#define BUBINGA_FPGA_LED0		0x04
#define BUBINGA_FPGA_LED1		0x02
#define BUBINGA_FPGA_LED2		0x01
/* register 1 */
#define BUBINGA_FPGA_SPREAD_OFF		0x80	/* no spread spectrum */
#define BUBINGA_FPGA_PCI_CLOCK		0x40	/* from the board */
#define BUBINGA_FPGA_CLOCK_SELECT	0x30
#define BUBINGA_FPGA_PCI_ARBITER	0x08	/* inside the chip */
#define BUBINGA_FPGA_PCI_FREQUENCY	0x04
#define BUBINGA_FPGA_FLASH_OFF_BOARD	0x02
#define BUBINGA_FPGA_SRAM_BOOT		0x01

#endif
