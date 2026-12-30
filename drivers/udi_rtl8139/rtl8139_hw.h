/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* RTL8139 registers in I/O BAR 0 or memory BAR 1, as the RealTek data sheets
 * name them. Only what rtl8139.c uses. See PROVENANCE.md. */
#ifndef RTL8139_HW_H
#define RTL8139_HW_H

#define RTL_REG_SIZE	0x100

#define RTL_IDR0	0x00	/* station address, loaded from the EEPROM */
#define RTL_IDR4	0x04
#define RTL_MAR0	0x08	/* 64-bit multicast hash */
#define RTL_MAR4	0x0C

/* Four transmit descriptors, used in turn */
#define RTL_TSD(n)	(0x10 + 4 * (udi_ubit32_t)(n))
#define  TSD_OWN	0x00002000UL	/* the chip has read the whole frame */
#define  TSD_TUN	0x00004000UL	/* FIFO underrun */
#define  TSD_TOK	0x00008000UL	/* sent */
#define  TSD_ERTXTH(n)	((udi_ubit32_t)(n) << 16)	/* start at n * 32 bytes */
#define  TSD_OWC	0x20000000UL	/* late collision */
#define  TSD_TABT	0x40000000UL	/* aborted: the transmitter stops */
#define RTL_TSAD(n)	(0x20 + 4 * (udi_ubit32_t)(n))	/* bus address */

#define RTL_RBSTART	0x30	/* bus address of the receive ring */
#define RTL_CR		0x37
#define  CR_BUFE	0x01	/* receive ring empty */
#define  CR_TE		0x04
#define  CR_RE		0x08
#define  CR_RST		0x10	/* clears itself */
#define RTL_CAPR	0x38	/* where the driver reads, less 16 */
#define RTL_CBR		0x3A	/* where the chip writes */

#define RTL_IMR		0x3C
#define RTL_ISR		0x3E	/* write 1 to clear */
#define  INT_ROK	0x0001
#define  INT_RER	0x0002
#define  INT_TOK	0x0004
#define  INT_TER	0x0008
#define  INT_RXOVW	0x0010	/* receive ring full */
#define  INT_PUN	0x0020	/* link change (or packet underrun) */
#define  INT_FOVW	0x0040	/* receive FIFO overflow */
#define  INT_SERR	0x8000	/* PCI bus error */

#define RTL_TCR		0x40
#define  TCR_MXDMA_1K	0x00000600UL
#define  TCR_IFG96	0x03000000UL	/* the only gap that IEEE 802.3 allows */
#define  TCR_HWVERID	0x7CC00000UL
#define RTL_RCR		0x44
#define  RCR_AAP	0x00000001UL	/* accept: all unicast */
#define  RCR_APM	0x00000002UL	/* our address */
#define  RCR_AM		0x00000004UL	/* multicast that passes the hash */
#define  RCR_AB		0x00000008UL	/* broadcast */
#define  RCR_MXDMA	0x00000700UL	/* unlimited bursts */
#define  RCR_RBLEN_16K	0x00000800UL
#define  RCR_RXFTH_1K	0x0000C000UL	/* move a frame after 1024 bytes */

#define RTL_MPC		0x4C	/* 24-bit count of missed frames */
#define RTL_MSR		0x58
#define  MSR_LINKB	0x04	/* link down */
#define  MSR_SPEED_10	0x08
#define RTL_BMCR	0x62
#define  BMCR_FD	0x0100
#define  BMCR_ANE	0x1000
#define RTL_ANAR	0x66
#define RTL_ANLPAR	0x68
#define  AN_10_FD	0x0040
#define  AN_100_HD	0x0080
#define  AN_100_FD	0x0100

/* The header in front of each frame in the receive ring: this word, then the
 * length including the FCS, both little-endian. Entries start at multiples
 * of 4. */
#define RXH_ROK		0x0001
#define RXH_SIZE	4
#define RXH_UNFINISHED	0xFFF0	/* as length: the frame is still arriving */

#endif
