/*
 * drivers/udi_smsc/smsc.c -- SMSC/Microchip LAN95xx USB 2.0 10/100
 * Ethernet (smsc95xx: LAN9500/9500A/9505/9505A/9512/9514/9530/9730,
 * LAN89530; the Raspberry Pi 1 Model B's LAN9512), a udi_nic network
 * device over udi_usbdi, on the shared core in drivers/usbnet.
 *
 * Ported from OpenBSD sys/dev/usb/if_smsc.c 1.39 and if_smscreg.h 1.6
 * (BSD licence: see the notice below and PROVENANCE.md).  The register
 * access, the chip initialisation order (lite reset, PHY reset, MAC
 * address, BIR, burst cap, bulk-in delay, LED/GPIO, flow control,
 * AFC, VLAN1, TX on, RX on), the hash filter (big-endian CRC32 >> 26)
 * and the TX command words are OpenBSD's.  Changes, each a deviation to
 * check on hardware (SMSC_HW_TEST in USBNET_HW_TEST.md):
 *  - multiple frames per bulk IN ("turbo": HW_CFG MEF|BCE, BURST_CAP 32
 *    at high speed, 16384-byte transfers so the host controllers never
 *    split one; OpenBSD/Linux: 37 and 18944) is always on (OpenBSD:
 *    SMSC_TURBO, off), and every RX status word is taken from the next
 *    4-byte boundary (OpenBSD walks without the alignment, which only
 *    works with one frame per transfer); the 4-byte FCS the chip
 *    appends is stripped;
 *  - an RX status with the error-summary bit drops that frame only
 *    (OpenBSD drops the rest of the transfer);
 *  - the MII access register is written with MII_BUSY set, which is
 *    what starts an access per the datasheet (OpenBSD leaves it 0);
 *  - the PHY is driven directly instead of through OpenBSD's mii(4)
 *    layer: advertise 10/100 half/full with pause, restart
 *    autonegotiation, enable the PHY's ANEG_COMP / LINK_DOWN interrupt
 *    sources and the chip's PHY_INT on the interrupt endpoint (the
 *    interrupt pipe is not used by OpenBSD); the link is also polled
 *    every second as OpenBSD's mii_tick does; speed and duplex come
 *    from the PHY's special control/status register 31;
 *  - all-multicast follows the NSR's ALLMULTI too (OpenBSD: only
 *    address ranges); the MAC address is made up (locally
 *    administered, from the bus address) when the chip has none
 *    (no EEPROM), where OpenBSD uses a random one.
 *
 * Copyright (c) 2012
 *	Ben Gray <bgray@freebsd.org>.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * UDI port: Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UN_NAME		"smsc"
#define UN_NRX		2
#define UN_RXSZ		18944	/* 16 KiB + 5 * 512 (SMSC_MAX_BUFSZ) */
#define UN_NTX		4
#define UN_TXSZ		1536
#define UN_TXHDR	64

#include "usbnet.h"

typedef struct {
	udi_ubit32_t	mac_csr;
	udi_ubit32_t	rev;
	udi_ubit32_t	maclo;		/* ATTACH: ADDRL as read */
	/* MII access sub-steps (inside a sequence) */
	int		mii_pc;		/* 0: none running */
	udi_boolean_t	mii_wr;
	udi_ubit8_t	mii_reg;
	udi_ubit16_t	mii_val;
	/* link */
	udi_ubit16_t	bmsr, scsr;
	udi_boolean_t	linked;		/* the MAC set for the last link */
	udi_boolean_t	lk_fdx;
	udi_ubit32_t	lk_mbps;
} un_chip_t;

#define UN_HAVE_CHIP
#include "usbnet.h"

/* ---- registers (if_smscreg.h) ------------------------------------------ */

#define SMSC_UR_WRITE_REG	0xA0
#define SMSC_UR_READ_REG	0xA1

#define SMSC_ID_REV		0x000
#define SMSC_INTR_STATUS	0x008
#define SMSC_TX_CFG		0x010
#define SMSC_HW_CFG		0x014
#define SMSC_PM_CTRL		0x020
#define SMSC_LED_GPIO_CFG	0x024
#define SMSC_AFC_CFG		0x02C
#define SMSC_BURST_CAP		0x038
#define SMSC_INTR_CFG		0x068
#define SMSC_BULK_IN_DLY	0x06C
#define SMSC_MAC_CSR		0x100
#define SMSC_MAC_ADDRH		0x104
#define SMSC_MAC_ADDRL		0x108
#define SMSC_HASHH		0x10C
#define SMSC_HASHL		0x110
#define SMSC_MII_ADDR		0x114
#define SMSC_MII_DATA		0x118
#define SMSC_FLOW		0x11C
#define SMSC_VLAN1		0x120

#define SMSC_TX_CFG_ON		0x00000004UL
#define SMSC_HW_CFG_BIR		0x00001000UL
#define SMSC_HW_CFG_RXDOFF	0x00000600UL
#define SMSC_HW_CFG_MEF		0x00000020UL
#define SMSC_HW_CFG_LRST	0x00000008UL
#define SMSC_HW_CFG_BCE		0x00000002UL
#define SMSC_PM_CTRL_PHY_RST	0x00000010UL
#define SMSC_LED_GPIO_CFG_SPD_LED 0x01000000UL
#define SMSC_LED_GPIO_CFG_LNK_LED 0x00100000UL
#define SMSC_LED_GPIO_CFG_FDX_LED 0x00010000UL
#define AFC_CFG_DEFAULT		0x00F830A1UL
#define SMSC_MAC_CSR_RCVOWN	0x00800000UL
#define SMSC_MAC_CSR_FDPX	0x00100000UL
#define SMSC_MAC_CSR_MCPAS	0x00080000UL
#define SMSC_MAC_CSR_PRMS	0x00040000UL
#define SMSC_MAC_CSR_HPFILT	0x00002000UL
#define SMSC_MAC_CSR_TXEN	0x00000008UL
#define SMSC_MAC_CSR_RXEN	0x00000004UL
#define SMSC_INTR_PHY_INT	0x00008000UL
#define SMSC_MII_WRITE		0x00000002UL
#define SMSC_MII_BUSY		0x00000001UL

#define SMSC_TX_CTRL_0_FIRST_SEG 0x00002000UL
#define SMSC_TX_CTRL_0_LAST_SEG	0x00001000UL
#define SMSC_RX_STAT_ERROR	0x00008000UL
#define SMSC_RX_STAT_FRM_LENGTH(x) (((x) >> 16) & 0x3FFFUL)

#define SMSC_PHY		1	/* the internal PHY's MII address */
#define SMSC_PHY_INTR_STAT	29
#define SMSC_PHY_INTR_MASK	30
#define SMSC_PHY_SCSR		31	/* special control/status */
#define SMSC_PHY_INTR_ANEG_COMP	0x0040
#define SMSC_PHY_INTR_LINK_DOWN	0x0010
#define MII_BMCR		0
#define MII_BMSR		1
#define MII_ANAR		4
#define BMCR_AUTOEN		0x1000
#define BMCR_STARTNEG		0x0200
#define BMSR_LINK		0x0004
#define ANAR_10_100_PAUSE	0x0DE1	/* 10/100 HD/FD, pause, 802.3 */

#define SMSC_TIMEOUT		100	/* ms, any wait for a bit */

/* ---- attach --------------------------------------------------------------- */

static udi_status_t
chip_attach(un_rdata_t *rd, const udi_ubit8_t *d, udi_size_t n)
{
	udi_size_t o;
	int ours = 0;

	for (o = 18; o + 2 <= n && d[o] >= 2 && o + d[o] <= n; o += d[o]) {
		const udi_ubit8_t *p = d + o;

		if (p[1] == 4 && p[0] >= 9) {
			ours = p[2] == rd->intfc && p[3] == rd->alt;
			continue;
		}
		if (!ours || p[1] != 5 || p[0] < 7)
			continue;
		if ((p[2] & 0x80) && (p[3] & 3) == 2 && rd->ep_in == 0) {
			rd->ep_in = p[2];
			rd->mps_in = (udi_ubit16_t)(un_le16(p + 4) & 0x7FF);
		} else if (!(p[2] & 0x80) && (p[3] & 3) == 2 &&
			   rd->ep_out == 0) {
			rd->ep_out = p[2];
			rd->mps_out = (udi_ubit16_t)(un_le16(p + 4) & 0x7FF);
		} else if ((p[2] & 0x80) && (p[3] & 3) == 3 &&
			   rd->ep_intr == 0) {
			rd->ep_intr = p[2];
			rd->mps_intr = (udi_ubit16_t)(un_le16(p + 4) & 0x7FF);
		}
	}
	if (rd->ep_in == 0 || rd->ep_out == 0 || rd->mps_in == 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->intr_len = 4;
	rd->tx_zlp = TRUE;		/* USBD_FORCE_SHORT_XFER */
	rd->media = UDI_NIC_FASTETHER;
	/* turbo: the burst cap in wMaxPacketSize units, then the length */
	rd->rx_len = rd->speed >= UDI_USB_SPEED_HIGH ? 32 * 512 :
		     128 * 64;
	return UDI_OK;
}

/* register access: vendor requests, 4 bytes little-endian */
static void
chip_reg_enc(un_rdata_t *rd, int wr, udi_ubit8_t sp, udi_ubit16_t addr,
	     int width, udi_ubit32_t val, udi_ubit8_t *setup,
	     udi_ubit8_t *data, udi_ubit16_t *len)
{
	(void)rd; (void)sp; (void)width;
	setup[0] = (udi_ubit8_t)(wr ? 0x40 : 0xC0);
	setup[1] = (udi_ubit8_t)(wr ? SMSC_UR_WRITE_REG : SMSC_UR_READ_REG);
	setup[2] = setup[3] = 0;
	un_put_le16(setup + 4, addr);
	un_put_le16(setup + 6, 4);
	if (wr)
		un_put_le32(data, val);
	*len = 4;
}

static udi_ubit32_t
chip_reg_dec(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr, int width,
	     const udi_ubit8_t *data)
{
	(void)sp; (void)addr; (void)width;
	return rd->s_len >= 4 ? un_le32(data) : 0;
}

#define WR(a, v)	un_wr(rd, 0, (a), 4, (v))
#define RD(a)		un_rd(rd, 0, (a), 4)
#define RMW(a, c, s)	un_rmw(rd, 0, (a), 4, (c), (s))
#define CLEAR(a, b)	un_poll(rd, 0, (a), 4, (b), 0, SMSC_TIMEOUT)

/*
 * An MII access (smsc_miibus_readreg/writereg) as four register ops run
 * from chip_seq while c.mii_pc is set; the sequence's step resumes
 * after it with s_val = the PHY register (reads).
 */
static void
mii_step(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;
	udi_ubit32_t a = (udi_ubit32_t)SMSC_PHY << 11 |
			 (udi_ubit32_t)c->mii_reg << 6 | SMSC_MII_BUSY;

	switch (c->mii_pc++) {
	case 1:
		CLEAR(SMSC_MII_ADDR, SMSC_MII_BUSY);
		return;
	case 2:
		if (c->mii_wr) {
			WR(SMSC_MII_DATA, c->mii_val);
			return;
		}
		c->mii_pc++;
		/* FALLTHROUGH */
	case 3:
		WR(SMSC_MII_ADDR, c->mii_wr ? a | SMSC_MII_WRITE : a);
		return;
	case 4:
		CLEAR(SMSC_MII_ADDR, SMSC_MII_BUSY);
		return;
	case 5:
		if (rd->s_st != UDI_OK)
			udi_debug_printf("smsc: MII %s of register %d timed "
					 "out\n", c->mii_wr ? "write" : "read",
					 (int)c->mii_reg);
		if (!c->mii_wr) {
			RD(SMSC_MII_DATA);
			return;
		}
		/* FALLTHROUGH */
	default:
		c->mii_pc = 0;
		if (!c->mii_wr)
			rd->s_val &= 0xFFFF;
		un_step(rd);
		return;
	}
}

static void
mii_rd(un_rdata_t *rd, udi_ubit8_t reg)
{
	rd->c.mii_wr = FALSE;
	rd->c.mii_reg = reg;
	rd->c.mii_pc = 1;
	mii_step(rd);
}

static void
mii_wr(un_rdata_t *rd, udi_ubit8_t reg, udi_ubit16_t val)
{
	rd->c.mii_wr = TRUE;
	rd->c.mii_reg = reg;
	rd->c.mii_val = val;
	rd->c.mii_pc = 1;
	mii_step(rd);
}

/* ether_crc32_be (OpenBSD sys/net/if_ethersubr.c) */
static udi_ubit32_t
crc32_be(const udi_ubit8_t *buf, int len)
{
	udi_ubit32_t c, crc = 0xFFFFFFFFUL;
	int i, b;
	udi_ubit8_t d;

	for (i = 0; i < len; i++) {
		d = buf[i];
		for (b = 0; b < 8; b++, d >>= 1) {
			c = ((crc & 0x80000000UL) ? 1 : 0) ^ (d & 1);
			crc <<= 1;
			if (c)
				crc = (crc ^ 0x04C11DB6UL) | c;
		}
	}
	return crc & 0xFFFFFFFFUL;
}

/* smsc_iff: the filter bits of mac_csr and the hash table */
static void
iff_compute(un_rdata_t *rd, udi_ubit32_t *hh, udi_ubit32_t *hl)
{
	un_chip_t *c = &rd->c;
	udi_ubit32_t tbl[2], h;
	int i;

	tbl[0] = tbl[1] = 0;
	c->mac_csr &= ~(SMSC_MAC_CSR_HPFILT | SMSC_MAC_CSR_MCPAS |
			SMSC_MAC_CSR_PRMS);
	if (rd->promisc || rd->allmulti || rd->mc_overflow) {
		c->mac_csr |= SMSC_MAC_CSR_MCPAS;
		if (rd->promisc)
			c->mac_csr |= SMSC_MAC_CSR_PRMS;
	} else {
		c->mac_csr |= SMSC_MAC_CSR_HPFILT;
		for (i = 0; i < rd->n_mc; i++) {
			h = (crc32_be(rd->mc[i], 6) >> 26) & 0x3F;
			tbl[h >> 5] |= 1UL << (h & 0x1F);
		}
	}
	*hh = tbl[1];
	*hl = tbl[0];
}

/* ---- sequences ---------------------------------------------------------------- */

static void
seq_attach(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;
	udi_ubit32_t h;
	int i;

	for (;;)
		switch (rd->s_pc++) {
		case 0:
			RD(SMSC_ID_REV);
			return;
		case 1:
			c->rev = rd->s_val;
			RD(SMSC_MAC_ADDRL);
			return;
		case 2:
			c->maclo = rd->s_val;
			RD(SMSC_MAC_ADDRH);
			return;
		case 3:
			h = rd->s_val;
			rd->mac[0] = (udi_ubit8_t)c->maclo;
			rd->mac[1] = (udi_ubit8_t)(c->maclo >> 8);
			rd->mac[2] = (udi_ubit8_t)(c->maclo >> 16);
			rd->mac[3] = (udi_ubit8_t)(c->maclo >> 24);
			rd->mac[4] = (udi_ubit8_t)h;
			rd->mac[5] = (udi_ubit8_t)(h >> 8);
			for (i = 0; i < 6 && rd->mac[i] == 0xFF; i++)
				;
			if (i == 6 || (rd->mac[0] | rd->mac[1] | rd->mac[2] |
				       rd->mac[3] | rd->mac[4] |
				       rd->mac[5]) == 0 || (rd->mac[0] & 1)) {
				/* no EEPROM: locally administered */
				rd->mac[0] = 0x02;
				rd->mac[1] = 0x95;
				rd->mac[2] = (udi_ubit8_t)(rd->pid >> 8);
				rd->mac[3] = (udi_ubit8_t)rd->pid;
				rd->mac[4] = (udi_ubit8_t)(c->rev >> 8);
				rd->mac[5] = rd->addr;
				udi_debug_printf("smsc: no MAC address in the "
						 "chip (no EEPROM?): using a "
						 "made-up one\n");
			}
			udi_debug_printf("smsc: chip %04x revision %04x\n",
					 (int)(c->rev >> 16),
					 (int)(c->rev & 0xFFFF));
			un_seq_end(rd, UDI_OK);
			return;
		default:
			un_seq_end(rd, UDI_STAT_INVALID_STATE);
			return;
		}
}

/* smsc_chip_init + the PHY + smsc_iff */
static void
seq_up(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;
	udi_ubit32_t hh, hl;

	for (;;)
		switch (rd->s_pc++) {
		case 0:		/* enter H/W config mode */
			WR(SMSC_HW_CFG, SMSC_HW_CFG_LRST);
			return;
		case 1:
			CLEAR(SMSC_HW_CFG, SMSC_HW_CFG_LRST);
			return;
		case 2:
			if (rd->s_st != UDI_OK) {
				udi_debug_printf("smsc: timed-out waiting for "
						 "reset to complete\n");
				un_seq_end(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			WR(SMSC_PM_CTRL, SMSC_PM_CTRL_PHY_RST);
			return;
		case 3:
			CLEAR(SMSC_PM_CTRL, SMSC_PM_CTRL_PHY_RST);
			return;
		case 4:
			if (rd->s_st != UDI_OK) {
				udi_debug_printf("smsc: timed-out waiting for "
						 "phy reset to complete\n");
				un_seq_end(rd, UDI_STAT_HW_PROBLEM);
				return;
			}
			un_sleep(rd, 40);
			return;
		case 5:		/* the MAC address */
			WR(SMSC_MAC_ADDRL, (udi_ubit32_t)rd->mac[3] << 24 |
			   (udi_ubit32_t)rd->mac[2] << 16 |
			   (udi_ubit32_t)rd->mac[1] << 8 | rd->mac[0]);
			return;
		case 6:
			WR(SMSC_MAC_ADDRH, (udi_ubit32_t)rd->mac[5] << 8 |
			   rd->mac[4]);
			return;
		case 7:
			RMW(SMSC_HW_CFG, 0, SMSC_HW_CFG_BIR);
			return;
		case 8:		/* turbo mode: frames per transfer */
			WR(SMSC_BURST_CAP, rd->speed >= UDI_USB_SPEED_HIGH ?
			   32 : 128);
			return;
		case 9:
			WR(SMSC_BULK_IN_DLY, 0x00002000UL);
			return;
		case 10:
			RMW(SMSC_HW_CFG, SMSC_HW_CFG_RXDOFF,
			    SMSC_HW_CFG_MEF | SMSC_HW_CFG_BCE);
			return;
		case 11:
			WR(SMSC_INTR_STATUS, 0xFFFFFFFFUL);
			return;
		case 12:
			WR(SMSC_LED_GPIO_CFG, SMSC_LED_GPIO_CFG_SPD_LED |
			   SMSC_LED_GPIO_CFG_LNK_LED |
			   SMSC_LED_GPIO_CFG_FDX_LED);
			return;
		case 13:
			WR(SMSC_FLOW, 0);
			return;
		case 14:
			WR(SMSC_AFC_CFG, AFC_CFG_DEFAULT);
			return;
		case 15:
			RD(SMSC_MAC_CSR);
			return;
		case 16:
			c->mac_csr = rd->s_val;
			WR(SMSC_VLAN1, 0x8100);
			return;
		case 17:	/* start TX */
			c->mac_csr |= SMSC_MAC_CSR_TXEN;
			WR(SMSC_MAC_CSR, c->mac_csr);
			return;
		case 18:
			WR(SMSC_TX_CFG, SMSC_TX_CFG_ON);
			return;
		case 19:	/* the filter, then start RX */
			iff_compute(rd, &hh, &hl);
			WR(SMSC_HASHH, hh);
			return;
		case 20:
			iff_compute(rd, &hh, &hl);
			WR(SMSC_HASHL, hl);
			return;
		case 21:
			c->mac_csr |= SMSC_MAC_CSR_RXEN;
			WR(SMSC_MAC_CSR, c->mac_csr);
			return;
		case 22:	/* the PHY: advertise, autonegotiate */
			mii_wr(rd, MII_ANAR, ANAR_10_100_PAUSE);
			return;
		case 23:
			mii_wr(rd, MII_BMCR, BMCR_AUTOEN | BMCR_STARTNEG);
			return;
		case 24:
			mii_rd(rd, SMSC_PHY_INTR_STAT);	/* clears it */
			return;
		case 25:
			mii_wr(rd, SMSC_PHY_INTR_MASK,
			       SMSC_PHY_INTR_ANEG_COMP |
			       SMSC_PHY_INTR_LINK_DOWN);
			return;
		case 26:
			WR(SMSC_INTR_STATUS, 0xFFFFFFFFUL);
			return;
		case 27:
			WR(SMSC_INTR_CFG, SMSC_INTR_PHY_INT);
			return;
		case 28:
			c->linked = FALSE;
			un_seq_end(rd, UDI_OK);
			un_seq_req(rd, UN_SEQ_LINK);
			return;
		default:
			un_seq_end(rd, UDI_STAT_INVALID_STATE);
			return;
		}
}

static void
seq_filter(un_rdata_t *rd)
{
	udi_ubit32_t hh, hl;

	for (;;)
		switch (rd->s_pc++) {
		case 0:
			iff_compute(rd, &hh, &hl);
			WR(SMSC_HASHH, hh);
			return;
		case 1:
			iff_compute(rd, &hh, &hl);
			WR(SMSC_HASHL, hl);
			return;
		case 2:
			WR(SMSC_MAC_CSR, rd->c.mac_csr);
			return;
		default:
			un_seq_end(rd, UDI_OK);
			return;
		}
}

static void
seq_down(un_rdata_t *rd)
{
	for (;;)
		switch (rd->s_pc++) {
		case 0:
			rd->c.mac_csr &= ~(SMSC_MAC_CSR_TXEN |
					   SMSC_MAC_CSR_RXEN);
			WR(SMSC_MAC_CSR, rd->c.mac_csr);
			return;
		case 1:
			WR(SMSC_INTR_CFG, 0);
			return;
		default:
			rd->c.linked = FALSE;
			un_link(rd, FALSE, 0, FALSE);
			un_seq_end(rd, UDI_OK);
			return;
		}
}

/* the link: PHY interrupt source, BMSR, speed/duplex; smsc_miibus_statchg */
static void
seq_link(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;
	udi_boolean_t up, fdx;
	udi_ubit32_t mbps;

	for (;;)
		switch (rd->s_pc++) {
		case 0:
			if (!rd->enabled) {
				un_seq_end(rd, UDI_OK);
				return;
			}
			mii_rd(rd, SMSC_PHY_INTR_STAT);
			return;
		case 1:
			mii_rd(rd, MII_BMSR);	/* latched: read twice */
			return;
		case 2:
			mii_rd(rd, MII_BMSR);
			return;
		case 3:
			c->bmsr = (udi_ubit16_t)rd->s_val;
			mii_rd(rd, SMSC_PHY_SCSR);
			return;
		case 4:
			c->scsr = (udi_ubit16_t)rd->s_val;
			WR(SMSC_INTR_STATUS, SMSC_INTR_PHY_INT);
			return;
		case 5:
			up = (c->bmsr & BMSR_LINK) != 0;
			fdx = (c->scsr & 0x0010) != 0;
			mbps = (c->scsr & 0x0008) ? 100 : 10;
			if (!up) {
				c->linked = FALSE;
				un_link(rd, FALSE, 0, FALSE);
				un_seq_end(rd, UDI_OK);
				return;
			}
			if (c->linked && rd->link_up) {
				un_seq_end(rd, UDI_OK);
				return;
			}
			/* full/half duplex in the MAC, flow control */
			c->mac_csr &= ~(SMSC_MAC_CSR_RCVOWN | SMSC_MAC_CSR_FDPX);
			c->mac_csr |= fdx ? SMSC_MAC_CSR_FDPX :
				      SMSC_MAC_CSR_RCVOWN;
			c->lk_fdx = fdx;
			c->lk_mbps = mbps;
			WR(SMSC_MAC_CSR, c->mac_csr);
			return;
		case 6:
			WR(SMSC_FLOW, 0);
			return;
		case 7:
			RMW(SMSC_AFC_CFG, 0xF, 0xF);
			return;
		case 8:
			c->linked = TRUE;
			un_link(rd, TRUE, c->lk_mbps, c->lk_fdx);
			un_seq_end(rd, UDI_OK);
			return;
		default:
			un_seq_end(rd, UDI_STAT_INVALID_STATE);
			return;
		}
}

static void
chip_seq(un_rdata_t *rd)
{
	if (rd->s_pc == 0)
		rd->c.mii_pc = 0;	/* a new sequence (the last may have
					   ended inside an MII access) */
	if (rd->c.mii_pc != 0) {
		mii_step(rd);
		return;
	}
	switch (rd->seq) {
	case UN_SEQ_ATTACH:
		seq_attach(rd);
		return;
	case UN_SEQ_UP:
		seq_up(rd);
		return;
	case UN_SEQ_FILTER:
		seq_filter(rd);
		return;
	case UN_SEQ_DOWN:
		seq_down(rd);
		return;
	case UN_SEQ_LINK:
		seq_link(rd);
		return;
	default:
		un_seq_end(rd, UDI_OK);
		return;
	}
}

/* ---- data path (smsc_rxeof, smsc_encap) --------------------------------------- */

static void
chip_rx(un_rdata_t *rd, udi_ubit8_t *p, udi_size_t n)
{
	udi_size_t o = 0;
	udi_ubit32_t st, len;

	while (o + 4 <= n) {
		st = un_le32(p + o);
		len = SMSC_RX_STAT_FRM_LENGTH(st);
		if (len < 4 || o + 4 + len > n) {
			rd->rx_errors++;
			return;		/* the rest cannot be walked */
		}
		if (st & SMSC_RX_STAT_ERROR)
			rd->rx_errors++;
		else
			un_rx_frame(rd, o + 4, len - 4, 0);	/* no FCS */
		o = (o + 4 + len + 3) & ~(udi_size_t)3;
	}
}

static udi_size_t
chip_tx(un_rdata_t *rd, udi_size_t n, udi_size_t *off)
{
	udi_ubit8_t *h = rd->txmem + UN_TXHDR - 8;

	un_put_le32(h, (udi_ubit32_t)(n & 0x7FF) | SMSC_TX_CTRL_0_FIRST_SEG |
		    SMSC_TX_CTRL_0_LAST_SEG);
	un_put_le32(h + 4, (udi_ubit32_t)(n & 0x7FF));
	*off = UN_TXHDR - 8;
	return 8 + n;
}

static void
chip_intr(un_rdata_t *rd, const udi_ubit8_t *p, udi_size_t n)
{
	if (n >= 4 && (un_le32(p) & SMSC_INTR_PHY_INT))
		un_seq_req(rd, UN_SEQ_LINK);
}

static void
chip_tick(un_rdata_t *rd)
{
	if (rd->enabled)
		un_seq_req(rd, UN_SEQ_LINK);	/* as mii_tick */
}

#include "usbnet_core.h"
