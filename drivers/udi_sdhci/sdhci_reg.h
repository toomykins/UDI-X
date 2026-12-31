/*
 * drivers/udi_sdhci/sdhci_reg.h -- SD Host Controller standard register
 * set (SD Association, "SD Specifications Part A2: SD Host Controller
 * Simplified Specification", version 3.00).  Offsets are from the start
 * of a slot's register set (PCI BAR 0, or the device tree node's first
 * `reg' entry); every register is little-endian.
 *
 * Written from the public specification; the names follow it.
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

#ifndef _SDHCI_REG_H
#define _SDHCI_REG_H

#define SDHCI_REGS_LEN		0x100	/* one slot's register set */

/* 0x00: SDMA System Address (32); ARGUMENT2 with Auto CMD23 (3.00) */
#define SDHCI_SDMA_ADDR		0x00
#define SDHCI_ARGUMENT2		0x00

/* 0x04: Block Size (16) */
#define SDHCI_BLOCK_SIZE	0x04
#define  SDHCI_BLKSZ_MASK	0x0FFF
#define  SDHCI_SDMA_BOUND_4K	(0 << 12)	/* SDMA buffer boundary */
#define  SDHCI_SDMA_BOUND_512K	(7 << 12)

/* 0x06: Block Count (16) */
#define SDHCI_BLOCK_COUNT	0x06
#define  SDHCI_BLOCK_COUNT_MAX	65535

/* 0x08: Argument (32) */
#define SDHCI_ARGUMENT		0x08

/* 0x0C: Transfer Mode (16) */
#define SDHCI_TRANSFER_MODE	0x0C
#define  SDHCI_TM_DMA		0x0001
#define  SDHCI_TM_BCNT		0x0002	/* block count enable */
#define  SDHCI_TM_ACMD12	0x0004	/* auto CMD12 */
#define  SDHCI_TM_ACMD23	0x0008	/* auto CMD23 (3.00) */
#define  SDHCI_TM_READ		0x0010	/* card to host */
#define  SDHCI_TM_MULTI		0x0020

/* 0x0E: Command (16); writing its upper byte issues the command */
#define SDHCI_COMMAND		0x0E
#define  SDHCI_CMD_RESP_NONE	0x0000
#define  SDHCI_CMD_RESP_136	0x0001
#define  SDHCI_CMD_RESP_48	0x0002
#define  SDHCI_CMD_RESP_48B	0x0003	/* 48 with busy */
#define  SDHCI_CMD_CRC		0x0008	/* command CRC check enable */
#define  SDHCI_CMD_INDEX	0x0010	/* command index check enable */
#define  SDHCI_CMD_DATA		0x0020	/* data present select */
#define  SDHCI_CMD_TYPE_ABORT	0x00C0
#define  SDHCI_CMD_IDX(n)	((udi_ubit16_t)(((n) & 0x3F) << 8))

/* 0x10..0x1F: Response (128).  48-bit responses: bits 39..8 in 0x10;
 * the Auto CMD12/23 response in 0x1C.  136-bit (R2): bits 127..8 of
 * the response (CRC dropped) in 0x10 (low) .. 0x1E (high). */
#define SDHCI_RESPONSE		0x10
#define SDHCI_RESPONSE_ACMD	0x1C

/* 0x20: Buffer Data Port (32) */
#define SDHCI_BUFFER		0x20

/* 0x24: Present State (32) */
#define SDHCI_PRESENT_STATE	0x24
#define  SDHCI_PS_CMD_INHIBIT	0x00000001
#define  SDHCI_PS_DAT_INHIBIT	0x00000002
#define  SDHCI_PS_DAT_ACTIVE	0x00000004
#define  SDHCI_PS_WRITE_ACTIVE	0x00000100
#define  SDHCI_PS_READ_ACTIVE	0x00000200
#define  SDHCI_PS_BUF_WR_EN	0x00000400
#define  SDHCI_PS_BUF_RD_EN	0x00000800
#define  SDHCI_PS_CARD_INSERTED	0x00010000
#define  SDHCI_PS_CARD_STABLE	0x00020000
#define  SDHCI_PS_CD_LEVEL	0x00040000
#define  SDHCI_PS_WP_LEVEL	0x00080000	/* 1: write enabled */
#define  SDHCI_PS_DAT0		0x00100000	/* line level: 0 is busy */

/* 0x28: Host Control 1 (8) */
#define SDHCI_HOST_CONTROL	0x28
#define  SDHCI_HCTL_LED		0x01
#define  SDHCI_HCTL_4BIT	0x02
#define  SDHCI_HCTL_HS		0x04
#define  SDHCI_HCTL_DMA_MASK	0x18
#define  SDHCI_HCTL_SDMA	0x00
#define  SDHCI_HCTL_ADMA32	0x10
#define  SDHCI_HCTL_ADMA64	0x18
#define  SDHCI_HCTL_8BIT	0x20	/* extended data transfer width */

/* 0x29: Power Control (8) */
#define SDHCI_POWER_CONTROL	0x29
#define  SDHCI_PWR_ON		0x01
#define  SDHCI_PWR_180		0x0A	/* 1.8 V select (0x5 << 1) */
#define  SDHCI_PWR_300		0x0C	/* 3.0 V (0x6 << 1) */
#define  SDHCI_PWR_330		0x0E	/* 3.3 V (0x7 << 1) */

/* 0x2A: Block Gap Control (8), 0x2B: Wakeup Control (8) */
#define SDHCI_BLOCK_GAP		0x2A
#define SDHCI_WAKEUP		0x2B

/* 0x2C: Clock Control (16) */
#define SDHCI_CLOCK_CONTROL	0x2C
#define  SDHCI_CLK_INT_EN	0x0001
#define  SDHCI_CLK_INT_STABLE	0x0002
#define  SDHCI_CLK_SD_EN	0x0004
#define  SDHCI_CLK_PROG		0x0020	/* programmable clock mode (3.00) */
#define  SDHCI_CLK_DIV_LO(n)	((udi_ubit16_t)(((n) & 0xFF) << 8))
#define  SDHCI_CLK_DIV_HI(n)	((udi_ubit16_t)((((n) >> 8) & 0x3) << 6))
#define  SDHCI_DIV_MAX_V3	1023	/* 10-bit N: SDCLK = base / 2N */
#define  SDHCI_DIV_MAX_V2	256	/* 8-bit power of two */

/* 0x2E: Timeout Control (8) */
#define SDHCI_TIMEOUT_CONTROL	0x2E
#define  SDHCI_TIMEOUT_MAX	0x0E	/* TMCLK x 2^27 */

/* 0x2F: Software Reset (8) */
#define SDHCI_SOFTWARE_RESET	0x2F
#define  SDHCI_RESET_ALL	0x01
#define  SDHCI_RESET_CMD	0x02
#define  SDHCI_RESET_DAT	0x04

/* 0x30: Normal Interrupt Status (16), 0x32: Error Interrupt Status (16);
 * both write-1-to-clear; a 32-bit access at 0x30 covers both */
#define SDHCI_INT_STATUS	0x30
#define  SDHCI_NIS_CC		0x0001	/* command complete */
#define  SDHCI_NIS_TC		0x0002	/* transfer complete */
#define  SDHCI_NIS_BGE		0x0004	/* block gap event */
#define  SDHCI_NIS_DMA		0x0008	/* DMA interrupt (SDMA boundary) */
#define  SDHCI_NIS_BWR		0x0010	/* buffer write ready */
#define  SDHCI_NIS_BRR		0x0020	/* buffer read ready */
#define  SDHCI_NIS_INS		0x0040	/* card insertion */
#define  SDHCI_NIS_REM		0x0080	/* card removal */
#define  SDHCI_NIS_CARD		0x0100	/* card (SDIO) interrupt */
#define  SDHCI_NIS_ERR		0x8000	/* error summary (read only) */
#define  SDHCI_EIS_CMD_TIMEOUT	0x0001
#define  SDHCI_EIS_CMD_CRC	0x0002
#define  SDHCI_EIS_CMD_END	0x0004
#define  SDHCI_EIS_CMD_INDEX	0x0008
#define  SDHCI_EIS_DATA_TIMEOUT	0x0010
#define  SDHCI_EIS_DATA_CRC	0x0020
#define  SDHCI_EIS_DATA_END	0x0040
#define  SDHCI_EIS_CUR_LIMIT	0x0080
#define  SDHCI_EIS_ACMD		0x0100	/* auto CMD12/23 error */
#define  SDHCI_EIS_ADMA		0x0200
#define  SDHCI_EIS_CMD_MASK	0x000F
#define  SDHCI_EIS_DATA_MASK	0x0370
#define  SDHCI_EIS_ALL		0x03FF

/* 0x34/0x36: interrupt status enables, 0x38/0x3A: signal enables */
#define SDHCI_INT_ENABLE	0x34
#define SDHCI_SIGNAL_ENABLE	0x38

/* 0x3C: Auto CMD Error Status (16), 0x3E: Host Control 2 (16, 3.00) */
#define SDHCI_ACMD_ERR		0x3C
#define SDHCI_HOST_CONTROL2	0x3E

/* 0x40: Capabilities (64) */
#define SDHCI_CAPABILITIES	0x40
#define  SDHCI_CAP_TMO_FREQ(c)	((c) & 0x3F)
#define  SDHCI_CAP_TMO_MHZ	0x00000080
#define  SDHCI_CAP_BASE_V2(c)	(((c) >> 8) & 0x3F)
#define  SDHCI_CAP_BASE_V3(c)	(((c) >> 8) & 0xFF)
#define  SDHCI_CAP_MAXBLK(c)	(((c) >> 16) & 0x3)	/* 512 << n */
#define  SDHCI_CAP_8BIT		0x00040000
#define  SDHCI_CAP_ADMA2	0x00080000
#define  SDHCI_CAP_HS		0x00200000
#define  SDHCI_CAP_SDMA		0x00400000
#define  SDHCI_CAP_SUSPEND	0x00800000
#define  SDHCI_CAP_330		0x01000000
#define  SDHCI_CAP_300		0x02000000
#define  SDHCI_CAP_180		0x04000000
#define  SDHCI_CAP_64BIT	0x10000000
#define SDHCI_CAPABILITIES_HI	0x44

/* 0x54: ADMA Error Status (8), 0x58: ADMA System Address (32 low) */
#define SDHCI_ADMA_ERROR	0x54
#define SDHCI_ADMA_ADDR		0x58

/* 0xFC: Slot Interrupt Status (16), 0xFE: Host Controller Version (16) */
#define SDHCI_SLOT_INT_VERSION	0xFC
#define  SDHCI_SPEC_VER(v)	(((v) >> 16) & 0xFF)	/* of the 0xFC word */
#define  SDHCI_VENDOR_VER(v)	(((v) >> 24) & 0xFF)
#define  SDHCI_SPEC_100		0
#define  SDHCI_SPEC_200		1
#define  SDHCI_SPEC_300		2

/* ADMA2 descriptor, 32-bit addressing: 8 bytes, little-endian
 * { attribute(16), length(16; 0 = 65536), address(32) } */
#define SDHCI_ADMA2_DESC_LEN	8
#define  SDHCI_ADMA2_VALID	0x0001
#define  SDHCI_ADMA2_END	0x0002
#define  SDHCI_ADMA2_INT	0x0004
#define  SDHCI_ADMA2_ACT_TRAN	0x0020
#define  SDHCI_ADMA2_ACT_LINK	0x0030

/*
 * NXP uSDHC (i.MX6, i.MX7; "Ultra Secured Digital Host Controller" in
 * their reference manuals).  Every access is 32 bits wide.  Registers
 * that are not named here are those above, or not used.
 */
/* 0x24 Present State: bits 16 (card inserted) and below as above */
#define  USDHC_PS_SDSTB		0x00000008	/* SD clock stable */
#define  USDHC_PS_SDOFF		0x00000080	/* SD clock gated off */
#define  USDHC_PS_DAT0		0x01000000	/* DAT line levels at 31:24 */
/* 0x28 Protocol Control: the reset value has the endian mode (little) in
 * 5:4 and the DMA burst setting; no power control, no high speed bit */
#define  USDHC_PROT_BASE	0x08800020UL
#define  USDHC_PROT_4BIT	0x00000002
#define  USDHC_PROT_ADMA2	0x00000200
/* 0x2C System Control: 3:0 are ones, DVS at 7:4 (divide by 1..16), SDCLKFS
 * at 15:8 (divide by a power of two), the timeout at 19:16, 23 is the
 * card's reset output (1: not in reset), software reset at 26:24 */
#define  USDHC_SYS_BASE		(0x0080000FUL | \
				 ((udi_ubit32_t)SDHCI_TIMEOUT_MAX << 16))
#define  USDHC_SYS_DIV(n, d)	((udi_ubit16_t)((((n) >> 1) << 8) | \
				 (((d) - 1) << 4)))
/* 0x32 error status: no current limit, DMA error at 12 instead of 9 */
#define  USDHC_EIS_DMA		0x1000
#define  USDHC_EIS_ALL		(SDHCI_EIS_CMD_MASK | SDHCI_EIS_DATA_TIMEOUT | \
				 SDHCI_EIS_DATA_CRC | SDHCI_EIS_DATA_END | \
				 SDHCI_EIS_ACMD | USDHC_EIS_DMA)
/* 0x40 Capabilities: ADMA at 20 */
#define  USDHC_CAP_ADMA		0x00100000
#define USDHC_WTMK_LVL		0x44	/* FIFO levels and burst lengths */
#define  USDHC_WTMK_RESET	0x08100810UL
#define USDHC_MIX_CTRL		0x48	/* the Transfer Mode bits */
#define  USDHC_MIX_ONE		0x80000000UL	/* always written as 1 */
#define USDHC_REG27		0x6C	/* not in the manual, for ERR004536 */
#define  USDHC_REG27_ERR004536	0x00000080UL	/* 0: the correction is on */
#define USDHC_VEND_SPEC		0xC0
#define  USDHC_VEND_FRC_SDCLK	0x00000100UL	/* SD clock always on */

/* Cadence SD4HC: its own registers, 32 bits wide, then the slot's */
#define CDNS_HRS06		0x018	/* "eMMC control" */
#define  CDNS_HRS06_MODE_BITS	3	/* 2:0, 0: SD and legacy MMC */
#define CDNS_SRS		0x200

#endif /* _SDHCI_REG_H */
