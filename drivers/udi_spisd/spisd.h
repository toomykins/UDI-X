/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * SD cards in SPI mode, from the SD Physical Layer Simplified Specification,
 * chapter 7, and the card status of chapter 4.10 that udi_x_mmc clients expect.
 */
#ifndef SPISD_H
#define SPISD_H

/* Commands that this driver treats in a special way */
#define CMD_GO_IDLE		0
#define CMD_SEND_OP_COND	1	/* MMC */
#define CMD_ALL_SEND_CID	2	/* not in SPI mode: CMD10 */
#define CMD_RELATIVE_ADDR	3	/* not in SPI mode */
#define CMD_SELECT		7	/* not in SPI mode */
#define CMD_SEND_IF_COND	8
#define CMD_SEND_CSD		9
#define CMD_SEND_CID		10
#define CMD_STOP		12
#define CMD_SEND_STATUS		13
#define CMD_READ_MULTIPLE	18
#define CMD_WRITE_MULTIPLE	25
#define ACMD_SEND_OP_COND	41
#define CMD_APP			55
#define CMD_READ_OCR		58	/* only in SPI mode */
#define CMD_CRC_ON_OFF		59	/* only in SPI mode */

/* The first byte of every response, R1. Bit 7 is 0. */
#define R1_IDLE			0x01
#define R1_ERASE_RESET		0x02
#define R1_ILLEGAL		0x04
#define R1_CRC			0x08
#define R1_ERASE_SEQUENCE	0x10
#define R1_ADDRESS		0x20
#define R1_PARAMETER		0x40
#define R1_NONE			0x80
#define R1_ERRORS		(R1_ERASE_SEQUENCE | R1_ADDRESS | R1_PARAMETER)

/* The second byte of the response to CMD13, R2 */
#define R2_LOCKED		0x01
#define R2_ERASE_SKIP		0x02	/* or CMD42 failed */
#define R2_ERROR		0x04
#define R2_CONTROLLER		0x08
#define R2_ECC			0x10
#define R2_PROTECTED		0x20
#define R2_ERASE_PARAMETER	0x40
#define R2_RANGE		0x80

#define MAX_NCR			8	/* bytes before a response */

/* Data tokens */
#define TOKEN_START		0xfe
#define TOKEN_START_MULTIPLE	0xfc	/* CMD25 only */
#define TOKEN_STOP		0xfd	/* CMD25 only */

/* The answer to a block that was written: xxx0sss1 */
#define ANSWER(b)		(((b) & 0x11) == 0x01)
#define ANSWER_CODE(b)		((b) & 0x1f)
#define ANSWER_ACCEPTED		0x05
#define ANSWER_CRC		0x0b

/* The card status of the native bus */
#define CS_OUT_OF_RANGE		0x80000000UL
#define CS_ADDRESS_ERROR	0x40000000UL
#define CS_ERASE_SEQUENCE	0x10000000UL
#define CS_ERASE_PARAMETER	0x08000000UL
#define CS_WP_VIOLATION		0x04000000UL
#define CS_LOCKED		0x02000000UL
#define CS_LOCK_FAILED		0x01000000UL
#define CS_ECC_FAILED		0x00200000UL
#define CS_CC_ERROR		0x00100000UL
#define CS_ERROR		0x00080000UL
#define CS_WP_ERASE_SKIP	0x00008000UL
#define CS_ERASE_RESET		0x00002000UL
#define CS_STATE(n)		((udi_ubit32_t)(n) << 9)
#define CS_READY_FOR_DATA	0x00000100UL
#define CS_APP_CMD		0x00000020UL
#define ST_IDLE			0
#define ST_IDENT		2
#define ST_STANDBY		3
#define ST_TRANSFER		4

#define OCR_HIGH_CAPACITY	0x40000000UL	/* HCS and CCS */
#define OCR_WINDOW		0x00300000UL	/* 3.2 to 3.4 V */

#endif
