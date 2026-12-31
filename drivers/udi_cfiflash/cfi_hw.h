/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* CFI NOR flash: the query table (defined in JESD68) and the commands of the
 * two common command sets. Addresses are in units of the chip's word. */
#ifndef CFI_HW_H
#define CFI_HW_H

/* ---- the query ----------------------------------------------------------- */
#define CFI_QUERY_ADDR	0x55
#define CFI_QUERY	0x98

#define CFI_QRY		0x10	/* "QRY" */
#define CFI_CMDSET	0x13	/* and 0x14: the primary command set */
#define  CFI_INTEL_EXT	0x0001
#define  CFI_AMD	0x0002
#define  CFI_INTEL_STD	0x0003
#define CFI_PRI		0x15	/* and 0x16: where its own table is */
#define CFI_T_WORD	0x1F	/* 2^n us, typical, to program a word */
#define CFI_T_BUF	0x20	/* 2^n us, a full write buffer */
#define CFI_T_ERASE	0x21	/* 2^n ms, a block */
#define CFI_X_WORD	0x23	/* 2^n times the typical value at most */
#define CFI_X_BUF	0x24
#define CFI_X_ERASE	0x25
#define CFI_SIZE	0x27	/* 2^n bytes */
#define CFI_BUF		0x2A	/* and 0x2B: 2^n bytes in the write buffer */
#define CFI_REGIONS	0x2C
#define CFI_REGION(n)	(0x2D + 4 * (n))	/* blocks - 1, then size / 256 */
#define CFI_TABLE	0x80	/* as much of it as the driver reads */

/* The AMD command set's own table, from CFI_PRI */
#define AMD_PRI_MAJOR	3	/* ASCII */
#define AMD_PRI_MINOR	4
#define AMD_PRI_BOOT	0x0F	/* since version 1.1 */
#define  AMD_BOOT_TOP	3	/* the regions are listed from the top down */

/* ---- Intel ----------------------------------------------------------------- */
#define INTEL_READ	0xFF
#define INTEL_ERASE	0x20
#define INTEL_PROGRAM	0x40
#define INTEL_CLEAR	0x50
#define INTEL_STATUS	0x70
#define INTEL_CONFIRM	0xD0
#define INTEL_BUFFER	0xE8

#define SR_READY	0x80
#define SR_ERASE	0x20	/* erase failed */
#define SR_PROGRAM	0x10	/* program failed; both: a wrong sequence */
#define SR_VPP		0x08	/* no programming voltage */
#define SR_LOCKED	0x02
#define SR_ERRORS	(SR_ERASE | SR_PROGRAM | SR_VPP | SR_LOCKED)

/* ---- AMD --------------------------------------------------------------------- */
#define AMD_RESET	0xF0
#define AMD_ADDR1	0x555
#define AMD_ADDR2	0x2AA
#define AMD_ADDR1_X8	0xAAA	/* a x16 chip in byte mode, in bytes */
#define AMD_ADDR2_X8	0x555
#define AMD_UNLOCK1	0xAA
#define AMD_UNLOCK2	0x55
#define AMD_PROGRAM	0xA0
#define AMD_ERASE	0x80
#define AMD_ERASE_BLOCK	0x30

#define DQ6		0x40	/* toggles with each read while busy */
#define DQ5		0x20	/* and with this set, has given up */

#endif
