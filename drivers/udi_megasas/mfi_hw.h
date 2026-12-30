/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_megasas/mfi_hw.h -- the MegaRAID SAS firmware interface
 * (MFI) as far as udi_megasas uses it: registers of the SAS1078 and
 * SAS2108, message frames, direct commands and their answers.  Everything
 * in memory is little-endian; offsets are bytes.  See PROVENANCE.md.
 */
#ifndef MFI_HW_H
#define MFI_HW_H

/* ---- registers ---------------------------------------------------------- */

#define MFI_IDB		0x20	/* inbound doorbell: firmware state requests */
#define MFI_OSTS	0x30	/* outbound interrupt status */
#define MFI_OMSK	0x34	/* outbound interrupt mask, 1 = masked */
#define MFI_IQP		0x40	/* inbound queue port: a frame's address */
#define MFI_ODCR	0xA0	/* outbound doorbell clear */
#define MFI_OSP0	0xB0	/* scratch pad 0: firmware state and limits */
#define MFI_DIAG	0xF8	/* host diagnostic */
#define MFI_SEQ		0xFC	/* write sequence, unlocks MFI_DIAG */
#define MFI_REG_LEN	0x100

/* MFI_IDB */
#define MFI_IDB_ABORT		0x01
#define MFI_IDB_READY		0x02
#define MFI_IDB_MFIMODE		0x04
#define MFI_IDB_CLR_HANDSHAKE	0x08
#define MFI_IDB_HOTPLUG		0x10

/* MFI_OSTS and MFI_OMSK.  Bit 2 announces a change of firmware state. */
#define MFI_INTR_GEN1		0x80000004UL	/* reply: bit 31 */
#define MFI_INTR_GEN2		0x00000005UL	/* reply: bit 0 */
#define MFI_INTR_STATE		0x4

/* MFI_IQP: address | extra 64-byte frames << 1 | 1 */
#define MFI_IQP_POST(bus, extra) ((bus) | ((udi_ubit32_t)(extra) << 1) | 1)

/* MFI_OSP0 */
#define MFI_ST_MASK		0xF0000000UL
#define MFI_ST_HANDSHAKE	0x60000000UL
#define MFI_ST_BOOT_MSG		0x90000000UL
#define MFI_ST_READY		0xB0000000UL
#define MFI_ST_OPERATIONAL	0xC0000000UL
#define MFI_ST_FAULT		0xF0000000UL
#define MFI_ST_SGE(v)		(((v) >> 16) & 0xFF)	/* per frame */
#define MFI_ST_CMDS(v)		((v) & 0xFFFF)		/* outstanding */

/* MFI_DIAG */
#define MFI_DIAG_RESET		0x04
#define MFI_DIAG_WRITE_ENABLE	0x80

/* ---- frames --------------------------------------------------------------- */

#define MFI_FRAME_SIZE		64

/* common header */
#define FR_CMD			0
#define FR_SENSE_LEN		1
#define FR_STATUS		2	/* 0xFF until the firmware is done */
#define FR_SCSI_STATUS		3
#define FR_TARGET		4
#define FR_LUN			5
#define FR_CDB_LEN		6
#define FR_SGE_COUNT		7
#define FR_CONTEXT		8	/* 64 bits; the reply queue has 32 */
#define FR_FLAGS		16	/* 16 bits */
#define FR_TIMEOUT		18	/* 16 bits, seconds, 0 none */
#define FR_DATA_LEN		20	/* bytes, or blocks for LD I/O */
/* INIT */
#define FR_INIT_QINFO		24
/* LD READ and WRITE */
#define FR_IO_SENSE		24
#define FR_IO_LBA		32
#define FR_IO_SGL		40
/* LD and PD SCSI pass-through */
#define FR_PASS_SENSE		24
#define FR_PASS_CDB		32
#define FR_PASS_SGL		48
/* DCMD */
#define FR_DCMD_OPCODE		24
#define FR_DCMD_MBOX		28	/* 12 bytes */
#define FR_DCMD_SGL		40
/* ABORT */
#define FR_ABORT_CONTEXT	24
#define FR_ABORT_ADDR		32

#define MFI_CMD_INIT		0
#define MFI_CMD_LD_READ		1
#define MFI_CMD_LD_WRITE	2
#define MFI_CMD_LD_SCSI		3
#define MFI_CMD_PD_SCSI		4
#define MFI_CMD_DCMD		5
#define MFI_CMD_ABORT		6

#define MFI_FLAG_DONT_POST	0x0001
#define MFI_FLAG_WRITE		0x0008	/* host to device */
#define MFI_FLAG_READ		0x0010

/* FR_STATUS */
#define MFI_STAT_OK			0x00
#define MFI_STAT_DEVICE_NOT_FOUND	0x0C
#define MFI_STAT_LBA_OUT_OF_RANGE	0x19
#define MFI_STAT_SCSI_DONE_WITH_ERROR	0x2D
#define MFI_STAT_SCSI_IO_FAILED		0x2E
#define MFI_STAT_RESERVATION_CONFLICT	0x2F
#define MFI_STAT_LD_OFFLINE		0x33
#define MFI_STAT_PENDING		0xFF

/* the structure FR_INIT_QINFO points to */
#define QI_ENTRIES		4
#define QI_REPLY		8	/* reply queue, 64-bit address */
#define QI_PRODUCER		16
#define QI_CONSUMER		24
#define QI_LEN			32

/* ---- direct commands ------------------------------------------------------ */

#define DCMD_CTRL_GET_INFO	0x01010000UL
#define DCMD_CTRL_SHUTDOWN	0x01050000UL
#define DCMD_CTRL_CACHE_FLUSH	0x01101000UL
#define DCMD_PD_GET_LIST	0x02010000UL
#define DCMD_PD_LIST_QUERY	0x02010100UL
#define DCMD_LD_GET_LIST	0x03010000UL

/* first mailbox word */
#define MBOX_FLUSH_ALL		0x03	/* controller and disk caches */
#define MBOX_PD_EXPOSED		0x05	/* PDs that the host may use */

/* DCMD_CTRL_GET_INFO */
#define CI_LEN			0x800
#define CI_PRODUCT		1344	/* char[80] */
#define CI_SERIAL		1424	/* char[32] */
#define CI_MAX_SECTORS		1468	/* 32 bits */
#define CI_STRIPS_PER_IO	1498	/* 16 bits */
#define CI_STRIPE_MIN		1512	/* 8 bits, log2 of sectors */
#define CI_PACKAGE		1600	/* char[96] */
#define CI_PACKAGE_LEN		96

/* DCMD_LD_GET_LIST: count, reserved, entries */
#define LL_ENTRY		8
#define LL_SIZE			16
#define LL_MAX			64
#define LL_LEN			(LL_ENTRY + LL_MAX * LL_SIZE)
#define LL_TARGET		0
#define LL_STATE		4
#define LD_STATE_OFFLINE	0

/* DCMD_PD_GET_LIST and _QUERY: size, count, entries */
#define PL_COUNT		4
#define PL_ENTRY		8
#define PL_SIZE			24
#define PL_MAX			240
#define PL_LEN			(PL_ENTRY + PL_MAX * PL_SIZE)
#define PL_DEVICE		0	/* 16 bits */
#define PL_TYPE			6	/* SCSI device type */

#endif /* MFI_HW_H */
