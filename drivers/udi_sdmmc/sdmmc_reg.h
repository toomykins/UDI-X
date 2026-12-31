/*
 * drivers/udi_sdmmc/sdmmc_reg.h -- SD and MMC/eMMC card protocol
 * constants used by the slot driver: command indices, OCR, card status
 * (R1) bits, EXT_CSD byte offsets.
 *
 * Written from the SD Physical Layer Simplified Specification (version
 * 2.00 and later: CMD8, ACMD41 HCS/CCS, CSD 2.0, SCR, CMD6) and JEDEC
 * JESD84 (MMC 4.x/eMMC: CMD1 sector mode, EXT_CSD, CMD6 SWITCH).  No
 * code was ported.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef _SDMMC_REG_H
#define _SDMMC_REG_H

/* commands shared by SD and MMC */
#define MMC_GO_IDLE_STATE	0	/* bc, no response */
#define MMC_SEND_OP_COND	1	/* MMC: R3 */
#define MMC_ALL_SEND_CID	2	/* R2 */
#define MMC_SET_RELATIVE_ADDR	3	/* SD: R6 (SEND_RELATIVE_ADDR) */
#define MMC_SWITCH		6	/* MMC: R1b; SD: SWITCH_FUNC R1+data */
#define MMC_SELECT_CARD		7	/* R1b */
#define SD_SEND_IF_COND		8	/* SD: R7 */
#define MMC_SEND_EXT_CSD	8	/* MMC: R1 + 512 bytes */
#define MMC_SEND_CSD		9	/* R2 */
#define MMC_STOP_TRANSMISSION	12	/* R1b */
#define MMC_SEND_STATUS		13	/* R1 */
#define MMC_SET_BLOCKLEN	16	/* R1 */
#define MMC_READ_BLOCK_SINGLE	17	/* R1 + data */
#define MMC_READ_BLOCK_MULTIPLE	18
#define MMC_SET_BLOCK_COUNT	23
#define MMC_WRITE_BLOCK_SINGLE	24
#define MMC_WRITE_BLOCK_MULTIPLE 25
#define SD_ERASE_WR_BLK_START	32	/* R1 */
#define SD_ERASE_WR_BLK_END	33	/* R1 */
#define MMC_ERASE_GROUP_START	35	/* R1 */
#define MMC_ERASE_GROUP_END	36	/* R1 */
#define MMC_ERASE		38	/* R1b */
#define MMC_APP_CMD		55	/* R1 */

/* SD application commands (after CMD55) */
#define SD_APP_SET_BUS_WIDTH	6	/* R1; arg 0: 1 bit, 2: 4 bit */
#define SD_APP_OP_COND		41	/* R3 */
#define SD_APP_SEND_SCR		51	/* R1 + 8 bytes */

/* CMD8 argument: VHS 2.7-3.6 V, check pattern 0xAA */
#define SD_IF_COND_ARG		0x000001AAUL
#define SD_IF_COND_MASK		0x00000FFFUL

/* OCR */
#define OCR_BUSY_N		0x80000000UL	/* 1: power-up done */
#define OCR_HCS			0x40000000UL	/* SD: CCS/HCS */
#define OCR_ACCESS_MASK		0x60000000UL	/* MMC: access mode */
#define OCR_ACCESS_SECTOR	0x40000000UL
#define OCR_VDD_27_36		0x00FF8000UL	/* bits 15..23 */
#define OCR_VDD_165_195		0x00000080UL	/* bit 7 */

/* card status (R1) */
#define R1_OUT_OF_RANGE		0x80000000UL
#define R1_ADDRESS_ERROR	0x40000000UL
#define R1_BLOCK_LEN_ERROR	0x20000000UL
#define R1_ERASE_SEQ_ERROR	0x10000000UL
#define R1_ERASE_PARAM		0x08000000UL
#define R1_WP_VIOLATION		0x04000000UL
#define R1_LOCK_UNLOCK_FAILED	0x01000000UL
#define R1_COM_CRC_ERROR	0x00800000UL	/* about the previous cmd */
#define R1_ILLEGAL_COMMAND	0x00400000UL	/* about the previous cmd */
#define R1_CARD_ECC_FAILED	0x00200000UL
#define R1_CC_ERROR		0x00100000UL
#define R1_ERROR		0x00080000UL
#define R1_READY_FOR_DATA	0x00000100UL
#define R1_SWITCH_ERROR		0x00000080UL	/* MMC */
#define R1_APP_CMD		0x00000020UL
#define R1_STATE(r)		(((r) >> 9) & 0xF)
#define R1_ST_IDLE		0
#define R1_ST_READY		1
#define R1_ST_IDENT		2
#define R1_ST_STBY		3
#define R1_ST_TRAN		4
#define R1_ST_DATA		5
#define R1_ST_RCV		6
#define R1_ST_PRG		7
/* errors that belong to the command they answer */
#define R1_ERRORS		(R1_OUT_OF_RANGE | R1_ADDRESS_ERROR | \
				 R1_BLOCK_LEN_ERROR | R1_ERASE_SEQ_ERROR | \
				 R1_ERASE_PARAM | R1_WP_VIOLATION | \
				 R1_LOCK_UNLOCK_FAILED | R1_CARD_ECC_FAILED | \
				 R1_CC_ERROR | R1_ERROR)

/* CSD: bit positions (register bit numbers, 127..0) */
#define CSD_STRUCTURE		126, 2
#define CSD_MMC_SPEC_VERS	122, 4
#define CSD_CCC			84, 12
#define CSD_READ_BL_LEN		80, 4
#define CSD_V1_C_SIZE		62, 12
#define CSD_V1_C_SIZE_MULT	47, 3
#define CSD_V2_C_SIZE		48, 22
#define CSD_V1_ERASE_BLK_EN	46, 1	/* SD CSD 1.0: erase per block */
#define CSD_PERM_WP		13, 1
#define CSD_TMP_WP		12, 1
#define CCC_ERASE		0x020		/* class 5 */

/* SD CMD6 (SWITCH_FUNC): check/switch group 1 to high speed */
#define SD_SWITCH_HS_ARG	0x80FFFFF1UL
#define SD_SWITCH_LEN		64
#define SD_SW_GRP1_SUPPORT	13	/* byte; bit 1 = function 1 (HS) */
#define SD_SW_GRP1_RESULT	16	/* byte; low nibble */

/* SCR (8 bytes, big-endian) */
#define SCR_LEN			8
#define SCR_SD_SPEC(s)		((s)[0] & 0x0F)
#define SCR_BUS_WIDTHS(s)	((s)[1] & 0x0F)
#define SCR_BUS_WIDTH_4		0x04
#define SCR_CMD23(s)		(((s)[3] & 0x02) != 0)

/* MMC CMD6 SWITCH argument: access 3 (write byte), index, value */
#define MMC_SWITCH_ARG(idx, val) \
	(0x03000000UL | ((udi_ubit32_t)(idx) << 16) | \
	 ((udi_ubit32_t)(val) << 8))

/* EXT_CSD byte offsets */
#define EXT_CSD_LEN		512
#define EXT_CSD_PARTITION_CONFIG 179 /* bits 2:0 select the active area */
#define EXT_CSD_BUS_WIDTH	183	/* 0: 1 bit, 1: 4 bit, 2: 8 bit */
#define EXT_CSD_HS_TIMING	185
#define EXT_CSD_POWER_CLASS	187
#define EXT_CSD_REV		192
#define EXT_CSD_CARD_TYPE	196	/* bit 0: HS 26, bit 1: HS 52 */
/* 200-203: 52 then 26 MHz at 1.8 V, 52 then 26 MHz at 3.3 V;
 * bits 7:4 for 8 lines, 3:0 for 4 */
#define EXT_CSD_PWR_CL_52_195	200
#define EXT_CSD_PWR_CL_52_360	202
#define EXT_CSD_PWR_CL_26_360	203
#define EXT_CSD_SEC_COUNT	212	/* 4 bytes, little-endian */
#define EXT_CSD_SEC_FEATURE	231	/* bit 4: TRIM (GB_CL_EN) */
#define EXT_CSD_TRIM		0x10
#define MMC_ERASE_TRIM_ARG	0x00000001UL

#endif /* _SDMMC_REG_H */
