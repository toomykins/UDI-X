/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The UFS host controller interface (JESD223), the UFS protocol information
 * units (JESD220) and the length rules of SCSI CDBs. PROVENANCE.md says where
 * the numbers come from. */
#ifndef UFS_HW_H
#define UFS_HW_H

/* ---- registers, all 32 bits ------------------------------------------------ */

#define R_CAP		0x00
#define  CAP_NUTRS(v)	(((v) & 0x1F) + 1)	/* transfer request slots */
#define R_VER		0x08	/* 0x0310: 3.1 */
#define R_IS		0x20	/* write 1 to clear */
#define R_IE		0x24	/* the same bits */
#define  IS_UTRCS	0x00000001UL	/* transfer request completed */
#define  IS_UTMRCS	0x00000200UL	/* task management request completed */
#define  IS_UCCS	0x00000400UL	/* UIC command completed */
#define  IS_DFES	0x00000800UL	/* device fatal error */
#define  IS_UTPES	0x00001000UL	/* UTP error */
#define  IS_HCFES	0x00010000UL	/* host controller fatal error */
#define  IS_SBFES	0x00020000UL	/* system bus fatal error */
#define R_HCS		0x30
#define  HCS_DP		0x1	/* device present */
#define  HCS_UTRLRDY	0x2	/* transfer request list ready */
#define  HCS_UTMRLRDY	0x4	/* task management request list ready */
#define  HCS_UCRDY	0x8	/* UIC commands accepted */
#define R_HCE		0x34	/* bit 0: enable */
#define R_UTRIACR	0x4C	/* interrupt aggregation */
#define R_UTRLBA	0x50	/* transfer request list, 1 KiB aligned */
#define R_UTRLBAU	0x54
#define R_UTRLDBR	0x58	/* doorbell: a bit is set until its slot is over */
#define R_UTRLCLR	0x5C	/* write 0 to clear a slot */
#define R_UTRLRSR	0x60	/* 1: run */
#define R_UTMRLBA	0x70	/* the same for task management */
#define R_UTMRLBAU	0x74
#define R_UTMRLDBR	0x78
#define R_UTMRLRSR	0x80
#define R_UICCMD	0x90
#define  UIC_LINK_STARTUP 0x16
#define R_UCMDARG1	0x94
#define R_UCMDARG2	0x98	/* bits 7:0: result, 0 is success */
#define R_UCMDARG3	0x9C
#define REG_SIZE	0x100

/* ---- UTP transfer request descriptor, little endian -------------------------- */

#define UTRD_SIZE	32
#define UTRD_DW0	0
#define  DW0_UFS	0x10000000UL	/* command type since version 2.0 */
#define  DW0_OUT	0x02000000UL
#define  DW0_IN		0x04000000UL
#define  DW0_INT	0x01000000UL
#define UTRD_OCS	8	/* overall command status, low 4 bits */
#define UTRD_UCD	16	/* command descriptor, 64 bits, 128 bytes aligned */
#define UTRD_RSP_LEN	24	/* 16 bits, words of 4 bytes, like the offsets */
#define UTRD_RSP_OFF	26
#define UTRD_PRDT_LEN	28	/* entries */
#define UTRD_PRDT_OFF	30

#define OCS_OK		0x0
#define OCS_LENGTH	0x3	/* mismatch of the data buffer size */
#define OCS_PEER	0x5	/* peer communication failure */
#define OCS_ABORTED	0x6
#define OCS_FATAL	0x7	/* and 8: device fatal error */
#define OCS_DEV_FATAL	0x8
#define OCS_NONE	0xF	/* the driver's own mark: not written yet */

#define PRD_SIZE	16	/* 64-bit address, reserved, byte count - 1 */
#define PRD_COUNT	12

/* ---- task management request descriptor ----------------------------------------- */

#define UTMRD_SIZE	80
#define UTMRD_REQ	16	/* request UPIU */
#define UTMRD_RSP	48	/* response UPIU */

#define TM_ABORT_TASK	0x01
#define TM_LUN_RESET	0x08
/* service response, the low byte of the first output parameter */
#define TM_COMPLETE	0x00
#define TM_SUCCEEDED	0x08

/* ---- UPIU, big endian --------------------------------------------------------------- */

#define UPIU_TYPE	0
#define  UPIU_NOP_OUT	0x00
#define  UPIU_COMMAND	0x01
#define  UPIU_TASK_REQ	0x04
#define  UPIU_QUERY_REQ	0x16
#define  UPIU_NOP_IN	0x20
#define  UPIU_RESPONSE	0x21
#define  UPIU_TASK_RSP	0x24
#define  UPIU_QUERY_RSP	0x36
#define UPIU_FLAGS	1
#define  UPIU_READ	0x40
#define  UPIU_WRITE	0x20
#define  UPIU_ORDERED	0x01
#define  UPIU_HEAD	0x02
#define  UPIU_OVERFLOW	0x40	/* in a response */
#define  UPIU_UNDERFLOW	0x20
#define UPIU_LUN	2
#define UPIU_TAG	3
#define UPIU_FUNCTION	5	/* query or task management function */
#define UPIU_RESULT	6	/* 0 is success */
#define UPIU_STATUS	7	/* SCSI status */
#define UPIU_SEG_LEN	10	/* data segment length, 16 bits */
#define UPIU_ARG	12	/* the first of the type's own five words */
#define UPIU_DATA	32

/* command and response */
#define CMD_LENGTH	12	/* expected data transfer length */
#define CMD_CDB		16
#define RSP_RESIDUAL	12
#define RSP_SENSE_LEN	32	/* 16 bits */
#define RSP_SENSE	34

/* query */
#define QUERY_READ	0x01	/* UPIU_FUNCTION */
#define QUERY_WRITE	0x81
#define Q_OPCODE	12
#define  Q_READ_DESC	0x1
#define  Q_READ_FLAG	0x5
#define  Q_SET_FLAG	0x6
#define Q_IDN		13
#define  IDN_DEVICE_INIT 0x1	/* flag */
#define  IDN_UNIT	0x2	/* descriptors */
#define  IDN_GEOMETRY	0x7
#define Q_INDEX		14
#define Q_LENGTH	18	/* 16 bits */
#define Q_VALUE		20	/* 32 bits. A flag is in the last byte */
#define QUERY_DATA	256

/* descriptors */
#define DESC_LENGTH	0
#define DESC_IDN	1
#define GEOMETRY_LUNS	12	/* 0: 8 units, 1: 32 */
#define UNIT_ENABLE	3
#define UNIT_BLOCK	10	/* log2 of the block size */
#define UNIT_NEEDED	11	/* bytes that the driver looks at */

#endif
