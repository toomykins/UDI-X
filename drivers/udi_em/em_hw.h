/*
 * drivers/udi_em/em_hw.h -- Intel PRO/1000 (8254x, 8257x, ICH8-10, PCH)
 * register map, bits and descriptor layouts used by em.c.
 *
 * Written from Intel's public documentation (PCI/PCI-X Family of Gigabit
 * Ethernet Controllers Software Developer's Manual (8254x), 82574 GbE
 * Controller Datasheet, I217/I219 datasheets).  Offsets and bit values
 * were cross-checked against FreeBSD sys/dev/e1000/e1000_regs.h and
 * e1000_defines.h (BSD-3-Clause, Intel); see PROVENANCE.md.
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
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef EM_HW_H
#define EM_HW_H

#define EM_BAR0_LEN		0x20000	/* 128 KiB register window */

/* ---- registers (BAR0 offsets) ----------------------------------------- */

#define EM_CTRL			0x00000
#define EM_STATUS		0x00008
#define EM_EECD			0x00010
#define EM_EERD			0x00014
#define EM_CTRL_EXT		0x00018
#define EM_MDIC			0x00020
#define EM_FCAL			0x00028
#define EM_FCAH			0x0002C
#define EM_FCT			0x00030
#define EM_FEXTNVM3		0x0003C	/* PCH2 and later */
#define EM_STRAP		0x0000C	/* ICH/PCH, read-only */
#define EM_VET			0x00038
#define EM_ICR			0x000C0
#define EM_ITR			0x000C4
#define EM_ICS			0x000C8
#define EM_IMS			0x000D0
#define EM_IMC			0x000D8
#define EM_RCTL			0x00100
#define EM_FCTTV		0x00170
#define EM_TCTL			0x00400
#define EM_TIPG			0x00410
#define EM_EXTCNF_CTRL		0x00F00	/* ICH/PCH: SW flag */
#define EM_IOSFPC		0x00F28	/* PCH SPT+ */
#define EM_PBA			0x01000
#define EM_FCRTL		0x02160
#define EM_FCRTH		0x02168
#define EM_RDBAL		0x02800
#define EM_RDBAH		0x02804
#define EM_RDLEN		0x02808
#define EM_RDH			0x02810
#define EM_RDT			0x02818
#define EM_RDTR			0x02820
#define EM_RXDCTL		0x02828
#define EM_RADV			0x0282C
#define EM_TDBAL		0x03800
#define EM_TDBAH		0x03804
#define EM_TDLEN		0x03808
#define EM_TDH			0x03810
#define EM_TDT			0x03818
#define EM_TIDV			0x03820
#define EM_TXDCTL		0x03828
#define EM_TADV			0x0382C
#define EM_TARC0		0x03840	/* 8257x, ICH, PCH */
#define EM_RXCSUM		0x05000
#define EM_RFCTL		0x05008	/* 8257x, ICH, PCH */
#define EM_MTA			0x05200	/* 128 (or 32 on ICH/PCH) x 32 bits */
#define EM_RAL(n)		(0x05400 + 8 * (n))
#define EM_RAH(n)		(0x05404 + 8 * (n))
#define EM_H2ME			0x05B50	/* PCH LPT and later */
#define EM_FWSM			0x05B54	/* ICH/PCH firmware semaphore */

/* CTRL */
#define EM_CTRL_FD		0x00000001
#define EM_CTRL_LRST		0x00000008
#define EM_CTRL_ASDE		0x00000020
#define EM_CTRL_SLU		0x00000040
#define EM_CTRL_ILOS		0x00000080
#define EM_CTRL_FRCSPD		0x00000800
#define EM_CTRL_FRCDPLX		0x00001000
#define EM_CTRL_LANPHYPC_OVR	0x00010000	/* PCH */
#define EM_CTRL_LANPHYPC_VAL	0x00020000	/* PCH */
#define EM_CTRL_RST		0x04000000
#define EM_CTRL_RFCE		0x08000000
#define EM_CTRL_TFCE		0x10000000
#define EM_CTRL_VME		0x40000000
#define EM_CTRL_PHY_RST		0x80000000

/* STATUS */
#define EM_STATUS_FD		0x00000001
#define EM_STATUS_LU		0x00000002
#define EM_STATUS_SPEED(s)	(((s) >> 6) & 3)	/* 0 10, 1 100, 2/3 1000 */
#define EM_STATUS_LAN_INIT_DONE	0x00000200	/* PCH */
#define EM_STATUS_PHYRA		0x00000400	/* ICH/PCH */

/* EECD */
#define EM_EECD_PRES		0x00000100
#define EM_EECD_AUTO_RD		0x00000200

/*
 * EERD: two layouts.  "8" layout (82540, 82545, 82546): start bit 0,
 * done bit 4, word address 15:8.  "2" layout (82541, 82547, 8257x):
 * start bit 0, done bit 1, word address 15:2.  Data 31:16 in both.
 */
#define EM_EERD_START		0x00000001
#define EM_EERD_DONE8		0x00000010
#define EM_EERD_DONE2		0x00000002

/* CTRL_EXT */
#define EM_CTRL_EXT_LPCD	0x00000004	/* PCH LPT+: LCD power cycle done */
#define EM_CTRL_EXT_FORCE_SMBUS	0x00000800	/* PCH LPT+ */

/* MDIC */
#define EM_MDIC_REG(r)		((unsigned long)(r) << 16)
#define EM_MDIC_PHY(p)		((unsigned long)(p) << 21)
#define EM_MDIC_OP_WRITE	0x04000000
#define EM_MDIC_OP_READ		0x08000000
#define EM_MDIC_READY		0x10000000
#define EM_MDIC_ERROR		0x40000000

/* ICR / IMS / IMC */
#define EM_ICR_TXDW		0x00000001
#define EM_ICR_TXQE		0x00000002
#define EM_ICR_LSC		0x00000004
#define EM_ICR_RXSEQ		0x00000008
#define EM_ICR_RXDMT0		0x00000010
#define EM_ICR_RXO		0x00000040
#define EM_ICR_RXT0		0x00000080
#define EM_ICR_ASSERTED		0x80000000	/* 8257x and later */
#define EM_IMS_USED		(EM_ICR_TXDW | EM_ICR_LSC | EM_ICR_RXSEQ | \
				 EM_ICR_RXDMT0 | EM_ICR_RXO | EM_ICR_RXT0)

/* RCTL */
#define EM_RCTL_EN		0x00000002
#define EM_RCTL_SBP		0x00000004
#define EM_RCTL_UPE		0x00000008
#define EM_RCTL_MPE		0x00000010
#define EM_RCTL_LPE		0x00000020
#define EM_RCTL_RDMTS_HALF	0x00000000
#define EM_RCTL_MO(n)		((unsigned long)(n) << 12)
#define EM_RCTL_BAM		0x00008000
#define EM_RCTL_BSIZE_2048	0x00000000
#define EM_RCTL_SECRC		0x04000000

/* TCTL */
#define EM_TCTL_EN		0x00000002
#define EM_TCTL_PSP		0x00000008
#define EM_TCTL_CT(n)		((unsigned long)(n) << 4)
#define EM_TCTL_COLD(n)		((unsigned long)(n) << 12)
#define EM_TCTL_RTLC		0x01000000
#define EM_TCTL_MULR		0x10000000	/* 8257x and later */
#define EM_COLD_FD		0x3F
#define EM_COLD_HD		0x1FF

/* TIPG: IPGT 8 (8257x/ICH/PCH) or 10 (8254x copper), IPGR1 8, IPGR2 6 */
#define EM_TIPG_8254X		(10UL | (8UL << 10) | (6UL << 20))
#define EM_TIPG_8257X		(8UL | (8UL << 10) | (6UL << 20))

/* TXDCTL (FreeBSD em_legacy_txdctl's policy) */
#define EM_TXDCTL_BASE		(31UL | (1UL << 8) | (1UL << 16) | 0x01000000UL)
#define EM_TXDCTL_COUNT_DESC	0x00400000UL

/* TARC0 */
#define EM_TARC_SPEED_MODE	(1UL << 21)	/* 82571, 82572 */
#define EM_TARC_ERRATA		(1UL << 26)	/* 82574 */
#define EM_TARC0_CB_MULTIQ_MASK	0x30000000UL	/* SPT */
#define EM_TARC0_CB_MULTIQ_2	0x20000000UL
#define EM_IOSFPC_RDMTS_HEX	0x00010000UL

/* RFCTL */
#define EM_RFCTL_ACK_DIS	0x00001000

/* RAH */
#define EM_RAH_AV		0x80000000UL

/* EXTCNF_CTRL, FWSM, H2ME, FEXTNVM3 (ICH/PCH) */
#define EM_EXTCNF_SWFLAG	0x00000020
#define EM_FWSM_RSPCIPHY	0x00000040	/* 0: ME blocks PHY reset */
#define EM_FWSM_ULP_CFG_DONE	0x00000400
#define EM_FWSM_FW_VALID	0x00008000
#define EM_H2ME_ULP		0x00000800
#define EM_H2ME_ENFORCE		0x00001000
#define EM_FEXTNVM3_CNT_MASK	0x0C000000
#define EM_FEXTNVM3_CNT_50MS	0x08000000

/* ---- PHY (IEEE 802.3 clause 22) ----------------------------------------- */

#define MII_BMCR		0x00
#define MII_BMSR		0x01
#define MII_PHYID1		0x02
#define MII_PHYID2		0x03
#define MII_ANAR		0x04
#define MII_ANLPAR		0x05
#define MII_GTCR		0x09	/* 1000BASE-T control */
#define MII_GTSR		0x0A

#define BMCR_RESET		0x8000
#define BMCR_ANEN		0x1000
#define BMCR_ANRESTART		0x0200
#define BMSR_LINK		0x0004
#define BMSR_ANDONE		0x0020
#define ANAR_ALL_10_100		0x01E1	/* 10/100 half/full + 802.3 */
#define ANAR_PAUSE		0x0400
#define ANAR_ASM_DIR		0x0800
#define GTCR_1000FD		0x0200

/* ---- descriptors (16 bytes, little-endian) -------------------------------- */

#define EM_DESC_SIZE		16

/* legacy transmit: addr(8) len(2) cso(1) cmd(1) sta(1) css(1) special(2) */
#define EM_TXD_CMD_EOP		0x01
#define EM_TXD_CMD_IFCS		0x02
#define EM_TXD_CMD_RS		0x08
#define EM_TXD_STA_DD		0x01

/* legacy receive: addr(8) len(2) csum(2) status(1) errors(1) special(2) */
#define EM_RXD_STA_DD		0x01
#define EM_RXD_STA_EOP		0x02
#define EM_RXD_ERR_CE		0x01
#define EM_RXD_ERR_SE		0x02
#define EM_RXD_ERR_SEQ		0x04
#define EM_RXD_ERR_CXE		0x10
#define EM_RXD_ERR_RXE		0x80
#define EM_RXD_ERR_FRAME	(EM_RXD_ERR_CE | EM_RXD_ERR_SE | \
				 EM_RXD_ERR_SEQ | EM_RXD_ERR_CXE | \
				 EM_RXD_ERR_RXE)

/* ---- NVM ------------------------------------------------------------------ */

#define EM_NVM_CSUM_WORDS	0x40	/* words 0x00..0x3F sum to 0xBABA */
#define EM_NVM_CSUM		0xBABA

#endif /* EM_HW_H */
