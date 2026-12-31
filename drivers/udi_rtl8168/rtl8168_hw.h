/*
 * drivers/udi_rtl8168/rtl8168_hw.h -- Realtek RTL8168 (RTL8111/8168
 * PCIe gigabit) register map, bits and descriptor layout used by
 * rtl8168.c.
 *
 * Offsets and bit values are facts taken from OpenBSD's
 * sys/dev/ic/rtl81x9reg.h and the register usage in sys/dev/ic/re.c
 * (BSD licence, Bill Paul / OpenBSD; see PROVENANCE.md).  No code was
 * copied; no Linux source was read or used.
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
#ifndef RTL8168_HW_H
#define RTL8168_HW_H

/* PCIe RTL8168: BAR0 I/O (256 bytes), BAR2 64-bit MMIO (the same 256
 * bytes, in a 4 KiB window), BAR4 MSI-X table.  The driver uses BAR2. */
#define RT_MMIO_BAR		UDI_PCI_BAR_2
#define RT_MMIO_LEN		0x100

/* ---- registers --------------------------------------------------------- */

#define RT_IDR0			0x00	/* MAC address bytes 0-3 (32-bit) */
#define RT_IDR4			0x04	/* bytes 4-5 (6-7 reserved) */
#define RT_MAR0			0x08	/* multicast hash, 64 bits */
#define RT_MAR4			0x0C
#define RT_DUMPSTATS_LO		0x10
#define RT_DUMPSTATS_HI		0x14
#define RT_TXLIST_LO		0x20	/* normal-priority TX ring */
#define RT_TXLIST_HI		0x24
#define RT_TXLIST_HP_LO		0x28	/* high-priority TX ring (unused) */
#define RT_TXLIST_HP_HI		0x2C
#define RT_COMMAND		0x37	/* 8-bit */
#define RT_GTXSTART		0x38	/* 8-bit, TX poll */
#define RT_IMR			0x3C	/* 16-bit */
#define RT_ISR			0x3E	/* 16-bit, write 1 to clear */
#define RT_TXCFG		0x40
#define RT_RXCFG		0x44
#define RT_TIMERCNT		0x48
#define RT_MISSEDPKT		0x4C
#define RT_EECMD		0x50	/* 8-bit, config write lock */
#define RT_CFG0			0x51
#define RT_CFG1			0x52
#define RT_CFG2			0x53
#define RT_CFG3			0x54
#define RT_CFG4			0x55
#define RT_CFG5			0x56
#define RT_TIMERINT		0x58
#define RT_PHYAR		0x60	/* PHY access */
#define RT_PHYSTAT		0x6C	/* 8-bit media status */
#define RT_MAXRXPKTLEN		0xDA	/* 16-bit, RMS */
#define RT_CPLUS_CMD		0xE0	/* 16-bit, C+ command */
#define RT_IM			0xE2	/* 16-bit interrupt moderation */
#define RT_RXLIST_LO		0xE4
#define RT_RXLIST_HI		0xE8
#define RT_EARLY_TX_THRESH	0xEC	/* 8-bit, MTPS (units of 128 bytes) */
#define RT_MISC			0xF0

/* COMMAND (8-bit at 0x37); for 32-bit access through 0x34 shift by 24 */
#define RT_CMD_TX_ENB		0x04
#define RT_CMD_RX_ENB		0x08
#define RT_CMD_RESET		0x10
#define RT_CMD_STOPREQ		0x80
#define RT_CMD_REG32		0x34
#define RT_CMD_SHIFT		24

/* GTXSTART */
#define RT_TXSTART_START	0x40	/* normal priority */

/* ISR / IMR */
#define RT_ISR_RX_OK		0x0001
#define RT_ISR_RX_ERR		0x0002
#define RT_ISR_TX_OK		0x0004
#define RT_ISR_TX_ERR		0x0008
#define RT_ISR_RX_DESC_UNAVAIL	0x0010	/* "RX overrun" on the 8139 */
#define RT_ISR_LINKCHG		0x0020
#define RT_ISR_FIFO_OFLOW	0x0040
#define RT_ISR_TX_DESC_UNAVAIL	0x0080
#define RT_ISR_SWI		0x0100
#define RT_ISR_TIMEOUT		0x4000
#define RT_ISR_SYSTEM_ERR	0x8000
#define RT_INTRS		(RT_ISR_RX_OK | RT_ISR_RX_ERR | RT_ISR_TX_OK | \
				 RT_ISR_TX_ERR | RT_ISR_RX_DESC_UNAVAIL | \
				 RT_ISR_LINKCHG | RT_ISR_FIFO_OFLOW | \
				 RT_ISR_SYSTEM_ERR)

/* TXCFG */
#define RT_TXCFG_QUEUE_EMPTY	0x00000800UL
#define RT_TXCFG_LOOPBACK	0x00060000UL	/* MAC loopback */
#define RT_TXCFG_HWREV		0x7C800000UL
#define RT_TXCFG_CONFIG		0x03000700UL	/* IFG, unlimited DMA burst */

/* hardware revisions (TXCFG & RT_TXCFG_HWREV) */
#define RT_HWREV_8168G		0x4C000000UL
#define RT_HWREV_8168EP		0x50000000UL
#define RT_HWREV_8168GU		0x50800000UL
#define RT_HWREV_8168H		0x54000000UL
#define RT_HWREV_8168FP		0x54800000UL

/* RXCFG */
#define RT_RXCFG_ALLPHYS	0x00000001UL
#define RT_RXCFG_INDIV		0x00000002UL
#define RT_RXCFG_MULTI		0x00000004UL
#define RT_RXCFG_BROAD		0x00000008UL
#define RT_RXCFG_FILTER		0x0000000FUL
#define RT_RXCFG_CONFIG		0x0000FF00UL	/* no threshold, unl. DMA */

/* EECMD */
#define RT_EEMODE_OFF		0x00
#define RT_EEMODE_WRITECFG	0xC0

/* PHYAR: data 15:0, register 20:16, flag 31 (write: set to start, clears
 * when done; read: clear to start, set when the data is valid) */
#define RT_PHYAR_DATA		0x0000FFFFUL
#define RT_PHYAR_REG(r)		((udi_ubit32_t)(r) << 16)
#define RT_PHYAR_FLAG		0x80000000UL

/* PHYSTAT */
#define RT_PHYSTAT_FDX		0x01
#define RT_PHYSTAT_LINK		0x02
#define RT_PHYSTAT_10		0x04
#define RT_PHYSTAT_100		0x08
#define RT_PHYSTAT_1000		0x10

/* C+ command */
#define RT_CPLUS_TXENB		0x0001
#define RT_CPLUS_PCI_MRW	0x0008
#define RT_CPLUS_MACSTAT_DIS	0x0080
#define RT_CPLUS_VALUE		(RT_CPLUS_TXENB | RT_CPLUS_PCI_MRW | \
				 RT_CPLUS_MACSTAT_DIS)

/* MISC: RXDV gate (8168G and later: cleared to let receive data in) */
#define RT_MISC_RXDV_GATED	0x00080000UL

/* ---- descriptors (16 bytes, little-endian; rings 256-byte aligned) ----- */

#define RT_DESC_SIZE		16
/* word 0, cmdstat */
#define RT_DESC_OWN		0x80000000UL
#define RT_DESC_EOR		0x40000000UL
#define RT_DESC_FS		0x20000000UL	/* TX SOF / RX first */
#define RT_DESC_LS		0x10000000UL	/* TX EOF / RX last */
#define RT_TXD_LEN		0x0000FFFFUL
#define RT_RXD_BUFLEN		0x00003FFFUL	/* armed: buffer size */
#define RT_RXD_LEN		0x00003FFFUL	/* done: frame length + FCS */
#define RT_RXD_RES		0x00200000UL	/* receive error summary */
#define RT_RXD_RUNT		0x00100000UL
#define RT_RXD_CRC		0x00080000UL
/* word 1: VLAN control (unused: no tag insert, no strip) */
/* words 2, 3: buffer address low, high */

/* ---- MII (the internal PHY, through PHYAR) ------------------------------- */

#define MII_BMCR		0x00
#define MII_BMSR		0x01
#define MII_PHYID1		0x02
#define MII_PHYID2		0x03
#define MII_ANAR		0x04
#define MII_GTCR		0x09
#define MII_PAGESEL		0x1F	/* Realtek: page select */
#define MII_RT_0E		0x0E	/* re(4): cleared at attach (PHY wake) */

#define BMCR_ANEN		0x1000
#define BMCR_PDOWN		0x0800
#define BMCR_ANRESTART		0x0200
#define ANAR_ALL_10_100		0x01E1
#define GTCR_1000FD		0x0200

#endif /* RTL8168_HW_H */
