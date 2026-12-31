/*
 * drivers/udi_ure/ure.c -- Realtek RTL8152 (USB 2.0 10/100) and RTL8153
 * / RTL8153B (USB 3.0 gigabit) Ethernet, a udi_nic network device over
 * udi_usbdi, on the shared core in drivers/usbnet.
 *
 * Ported from OpenBSD sys/dev/usb/if_ure.c 1.39 and if_urereg.h 1.16
 * (BSD licence: notice below; PROVENANCE.md).  What is OpenBSD's:
 *  - the register protocol (vendor request 0x05, wValue = address,
 *    wIndex = PLA 0x0100 / USB 0x0000 with the byte enables; 4-byte
 *    aligned reads; ure_read_1/2/4, ure_write_1/2/4, ure_ocp_reg_*),
 *  - the version detection (PLA_TCR1 & 0x7cf0),
 *  - ure_rtl8152_init, ure_rtl8153_init, ure_rtl8153b_init (attach),
 *    ure_rtl8152_nic_reset / ure_rtl8153_nic_reset, ure_ifmedia_init,
 *    ure_iff, ure_reset, ure_stop, ure_link_state: the same register
 *    operations in the same order with the same chip-version and USB
 *    speed conditions, written as tables (ure_op_t) that the sequence
 *    engine runs one operation at a time,
 *  - the RX descriptors (24 bytes, length with FCS in bits 14:0,
 *    8-byte aligned) and TX descriptors (8 bytes, FS|LS|length).
 * Not ported: RTL8156/8156B/8157/8159 and RTL8153D (different init,
 * firmware loading); VLAN tag stripping and checksum offload (off: the
 * NSR gets plain frames); jumbo frames (RMS stays 1522); TX aggregation
 * (one frame per bulk OUT; OpenBSD puts what waits, up to 16 KiB,
 * into one).
 * Changes:
 *  - the PHY is set up directly instead of through mii(4)/rgephy(4):
 *    advertise 10/100 (+pause on RTL8153) and 1000 full on RTL8153,
 *    restart autonegotiation; the link comes from PLA_PHYSTATUS as in
 *    ure_link_state (read every second, as OpenBSD's tick does, and on
 *    every interrupt-endpoint status with INTR_LINK, which OpenBSD does
 *    not use);
 *  - 16 KiB bulk IN transfers (OpenBSD: 32 KiB on RTL8153) so the host
 *    controllers never split one; RX_EARLY_SIZE follows from that as
 *    OpenBSD computes it from its buffer size;
 *  - the CRC-error bit of an RX descriptor (bit 15, Realtek's RD_CRC)
 *    drops the frame (OpenBSD passes it up).
 *
 * Copyright (c) 2015, 2016, 2019 Kevin Lo <kevlo@openbsd.org>
 * Copyright (c) 2020 Jonathon Fletcher <jonathon.fletcher@gmail.com>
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
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 * UDI port: Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UN_NAME		"ure"
#define UN_NRX		4
#define UN_RXSZ		16384
#define UN_NTX		4
#define UN_TXSZ		1536
#define UN_TXHDR	64
#define UN_CTL_TIMEOUT	5000	/* USBD_DEFAULT_TIMEOUT */
#define UN_TX_TIMEOUT	10000	/* as if_ure.c */

#include "usbnet.h"

/* one register operation of a table (see ure_run) */
typedef struct {
	udi_ubit8_t	op;		/* O_* */
	udi_ubit8_t	sp;		/* P (PLA) / U (USB) */
	udi_ubit16_t	addr;
	udi_ubit32_t	a, b;
	udi_ubit16_t	chips;		/* W_* any of (0: every chip) */
	udi_ubit16_t	cond;		/* C_* all of (0: always) */
} ure_op_t;

typedef struct {
	udi_ubit16_t	ver;		/* PLA_TCR1 & URE_VERSION_MASK */
	udi_ubit16_t	w;		/* W_* of this chip */
	udi_ubit16_t	c;		/* C_* of this attachment */
	const ure_op_t	*tab[4];	/* tables of the running sequence */
	int		ti, ip;		/* table, op */
	int		sub;		/* sub-step of a multi-request op */
	udi_ubit16_t	tmp;
	udi_ubit16_t	link;		/* PLA_PHYSTATUS (URE_LINK_BITS) that
					   the MAC is set up for, 0: none */
} un_chip_t;

#define UN_HAVE_CHIP
#include "usbnet.h"
#include "urereg.h"

#define ETHER_HDR_LEN		14
#define ETHER_CRC_LEN		4
#define ETHER_VLAN_ENCAP_LEN	4
#define URE_RXPKT_SIZE		24
#define URE_TXPKT_SIZE		8
#define URE_RD_CRC		0x8000	/* RX descriptor: CRC error */
#define URE_FRAME_1500		URE_FRAMELEN(1500)
#define URE_REQ			0x05	/* UR_SET_ADDRESS, as OpenBSD */

/* chips (W_) and conditions (C_) */
#define W_8152		0x0001
#define W_8153		0x0002	/* 5c00..5c30 */
#define W_8153B		0x0004
#define W_4C00		0x0010
#define W_5C00		0x0020
#define W_5C10		0x0040
#define W_5C20		0x0080
#define W_5C30		0x0100
#define W_6010		0x0200
#define C_SS		0x0001	/* SuperSpeed */
#define C_NSS		0x0002	/* not SuperSpeed */
#define C_HS		0x0004
#define C_FS		0x0008	/* full speed */
#define C_NFS		0x0010

#define P		1	/* URE_MCU_TYPE_PLA */
#define U		0	/* URE_MCU_TYPE_USB */

enum {
	O_END, O_W1, O_W2, O_W4, O_SET1, O_SET2, O_SET4, O_CLR1, O_CLR2,
	O_CLR4, O_RMW2, O_RMW4, O_POLL1, O_POLL2, O_SLEEP, O_MEM,
	O_OCPW, O_OCPRMW, O_OCPPOLL, O_FN
};

/* O_FN: the operations that are not constant */
enum {
	F_PHYSTAT_ANY,		/* ure_rtl8153_phy_status(sc, 0) */
	F_BURST,		/* 5c20/5c30: DYNAMIC_BURST from BURST_SIZE */
	F_EXTRA_LINK,		/* 8153B: CUR_LINK_OK | POLL_LINK_CHG */
	F_MAC,			/* write PLA_IDR */
	F_IFF,			/* ure_iff */
	F_EARLY			/* RX_EARLY_SIZE / RX_EARLY_AGG */
};

#define OP(o, s, r, x, y, w, c)	{ (o), (s), (r), (x), (y), (w), (c) }
#define END			{ O_END, 0, 0, 0, 0, 0, 0 }

#define URE_POLL_MS	1000	/* URE_TIMEOUT x 1 ms */
#define URE_LINK_BITS	(URE_PHYSTATUS_LINK | URE_PHYSTATUS_FDX | \
			 URE_PHYSTATUS_10MBPS | URE_PHYSTATUS_100MBPS | \
			 URE_PHYSTATUS_1000MBPS)

/* ure_reset (not 8156/8157/8159) */
#define OPS_RESET \
	OP(O_W1, P, URE_PLA_CR, URE_CR_RST, 0, 0, 0), \
	OP(O_POLL1, P, URE_PLA_CR, URE_CR_RST, 0, 0, 0)

/* ure_disable_teredo */
#define OPS_TEREDO \
	OP(O_W1, P, URE_PLA_TEREDO_CFG, 0xff, 0, W_8153B, 0), \
	OP(O_CLR2, P, URE_PLA_TEREDO_CFG, URE_TEREDO_SEL | \
	   URE_TEREDO_RS_EVENT_MASK | URE_OOB_TEREDO_EN, 0, \
	   W_8152 | W_8153, 0), \
	OP(O_W2, P, URE_PLA_WDT6_CTRL, URE_WDT6_SET_MODE, 0, 0, 0), \
	OP(O_W2, P, URE_PLA_REALWOW_TIMER, 0, 0, 0, 0), \
	OP(O_W4, P, URE_PLA_TEREDO_TIMER, 0, 0, 0, 0)

/* wait for the OOB link list (twice, around RE_INIT_LL) */
#define OPS_LINK_LIST \
	OP(O_CLR1, P, URE_PLA_OOB_CTRL, URE_NOW_IS_OOB, 0, 0, 0), \
	OP(O_CLR2, P, URE_PLA_SFF_STS_7, URE_MCU_BORW_EN, 0, 0, 0), \
	OP(O_POLL1, P, URE_PLA_OOB_CTRL, URE_LINK_LIST_READY, \
	   URE_LINK_LIST_READY, 0, 0), \
	OP(O_SET2, P, URE_PLA_SFF_STS_7, URE_RE_INIT_LL, 0, 0, 0), \
	OP(O_POLL1, P, URE_PLA_OOB_CTRL, URE_LINK_LIST_READY, \
	   URE_LINK_LIST_READY, 0, 0)

/* ure_rtl8152_init */
static const ure_op_t ure_8152_init[] = {
	OP(O_OCPW, 0, URE_OCP_ALDPS_CONFIG, URE_ENPDNPS | URE_LINKENA |
	   URE_DIS_SDSAVE, 0, 0, 0),
	OP(O_SLEEP, 0, 0, 20, 0, 0, 0),
	OP(O_CLR2, P, URE_PLA_LED_FEATURE, URE_LED_MODE_MASK, 0, W_4C00, 0),
	OP(O_CLR2, U, URE_USB_UPS_CTRL, URE_POWER_CUT, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_PM_CTRL_STATUS, URE_RESUME_INDICATE, 0, 0, 0),
	OP(O_SET2, P, URE_PLA_PHY_PWR, URE_TX_10M_IDLE_EN |
	   URE_PFM_PWM_SWITCH, 0, 0, 0),
	OP(O_RMW4, P, URE_PLA_MAC_PWR_CTRL, URE_MCU_CLK_RATIO_MASK,
	   URE_MCU_CLK_RATIO | URE_D3_CLK_GATED_EN, 0, 0),
	OP(O_W2, P, URE_PLA_GPHY_INTR_IMR, URE_GPHY_STS_MSK |
	   URE_SPEED_DOWN_MSK | URE_SPDWN_RXDV_MSK | URE_SPDWN_LINKCHG_MSK,
	   0, 0, 0),
	OP(O_SET2, P, URE_PLA_RSTTALLY, URE_TALLY_RESET, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_USB_CTRL, URE_RX_AGG_DISABLE | URE_RX_ZERO_EN,
	   0, 0, 0),
	END
};

/* ure_rtl8153_init */
static const ure_op_t ure_8153_init[] = {
	OP(O_MEM, U, URE_USB_TOLERANCE, 0x00, 0, 0, 0),
	OP(O_POLL2, P, URE_PLA_BOOT_CTRL, URE_AUTOLOAD_DONE,
	   URE_AUTOLOAD_DONE, 0, 0),
	OP(O_FN, 0, 0, F_PHYSTAT_ANY, 0, 0, 0),
	OP(O_OCPW, 0, URE_OCP_ADC_CFG, URE_CKADSEL_L | URE_ADC_EN |
	   URE_EN_EMI_L, 0, W_5C00 | W_5C10 | W_5C20, 0),
	OP(O_OCPPOLL, 0, URE_OCP_PHY_STATUS, URE_PHY_STAT_MASK,
	   URE_PHY_STAT_LAN_ON, 0, 0),
	OP(O_CLR2, U, URE_USB_U2P3_CTRL, URE_U2P3_ENABLE, 0, 0, 0),
	OP(O_RMW2, U, URE_USB_SSPHYLINK2, URE_PWD_DN_SCALE_MASK,
	   URE_PWD_DN_SCALE(96), W_5C10, 0),
	OP(O_SET1, U, URE_USB_USB2PHY, URE_USB2PHY_L1 | URE_USB2PHY_SUSPEND,
	   0, W_5C10, 0),
	OP(O_CLR1, P, URE_PLA_DMY_REG0, URE_ECM_ALDPS, 0, W_5C20, 0),
	OP(O_FN, 0, 0, F_BURST, 0, W_5C20 | W_5C30, 0),
	OP(O_SET1, U, URE_USB_CSR_DUMMY2, URE_EP4_FULL_FC, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_WDT11_CTRL, URE_TIMER11_EN, 0, 0, 0),
	OP(O_CLR2, P, URE_PLA_LED_FEATURE, URE_LED_MODE_MASK, 0, 0, 0),
	OP(O_W1, U, URE_USB_LPM_CTRL, URE_FIFO_EMPTY_1FB | URE_ROK_EXIT_LPM |
	   URE_LPM_TIMER_500MS, 0, W_5C10, C_NSS),
	OP(O_W1, U, URE_USB_LPM_CTRL, URE_FIFO_EMPTY_1FB | URE_ROK_EXIT_LPM |
	   URE_LPM_TIMER_500US, 0, W_5C10, C_SS),
	OP(O_W1, U, URE_USB_LPM_CTRL, URE_FIFO_EMPTY_1FB | URE_ROK_EXIT_LPM |
	   URE_LPM_TIMER_500US, 0, W_5C00 | W_5C20 | W_5C30, 0),
	OP(O_RMW2, U, URE_USB_AFE_CTRL2, URE_SEN_VAL_MASK,
	   URE_SEN_VAL_NORMAL | URE_SEL_RXIDLE, 0, 0),
	OP(O_W2, U, URE_USB_CONNECT_TIMER, 0x0001, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_POWER_CUT, URE_PWR_EN | URE_PHASE2_EN, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_MISC_0, URE_PCUT_STATUS, 0, 0, 0),
	OP(O_MEM, U, URE_USB_TOLERANCE, 0xff, 0, 0, 0),
	OP(O_W2, P, URE_PLA_MAC_PWR_CTRL, 0, 0, 0, 0),
	OP(O_W2, P, URE_PLA_MAC_PWR_CTRL2, 0, 0, 0, 0),
	OP(O_W2, P, URE_PLA_MAC_PWR_CTRL3, 0, 0, 0, 0),
	OP(O_W2, P, URE_PLA_MAC_PWR_CTRL4, 0, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_USB_CTRL, URE_RX_AGG_DISABLE | URE_RX_ZERO_EN,
	   0, 0, 0),
	OP(O_SET2, P, URE_PLA_RSTTALLY, URE_TALLY_RESET, 0, 0, 0),
	END
};

/* ure_rtl8153b_init, RTL8153B part */
static const ure_op_t ure_8153b_init[] = {
	OP(O_CLR2, U, URE_USB_LPM_CONFIG, LPM_U1U2_EN, 0, 0, 0),
	OP(O_POLL2, P, URE_PLA_BOOT_CTRL, URE_AUTOLOAD_DONE,
	   URE_AUTOLOAD_DONE, 0, 0),
	OP(O_FN, 0, 0, F_PHYSTAT_ANY, 0, 0, 0),
	OP(O_OCPPOLL, 0, URE_OCP_PHY_STATUS, URE_PHY_STAT_MASK,
	   URE_PHY_STAT_LAN_ON, 0, 0),
	OP(O_CLR2, U, URE_USB_U2P3_CTRL, URE_U2P3_ENABLE, 0, 0, 0),
	OP(O_W2, U, URE_USB_MSC_TIMER, 4095, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_POWER_CUT, URE_PWR_EN, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_MISC_0, URE_PCUT_STATUS, 0, 0, 0),
	OP(O_CLR1, U, URE_USB_POWER_CUT, URE_UPS_EN | URE_USP_PREWAKE,
	   0, 0, 0),
	OP(O_CLR1, U, URE_USB_MISC_2, URE_UPS_FORCE_PWR_DOWN |
	   URE_UPS_NO_UPS, 0, 0, 0),
	OP(O_CLR1, P, URE_PLA_INDICATE_FALG, URE_UPCOMING_RUNTIME_D3,
	   0, 0, 0),
	OP(O_CLR1, P, URE_PLA_SUSPEND_FLAG, URE_LINK_CHG_EVENT, 0, 0, 0),
	OP(O_CLR2, P, URE_PLA_EXTRA_STATUS, URE_LINK_CHANGE_FLAG, 0, 0, 0),
	OP(O_W1, P, URE_PLA_CRWECR, URE_CRWECR_CONFIG, 0, 0, 0),
	OP(O_CLR2, P, URE_PLA_CONFIG34, URE_LINK_OFF_WAKE_EN, 0, 0, 0),
	OP(O_W1, P, URE_PLA_CRWECR, URE_CRWECR_NORAML, 0, 0, 0),
	OP(O_FN, 0, 0, F_EXTRA_LINK, 0, 0, 0),
	OP(O_SET2, U, URE_USB_LPM_CONFIG, LPM_U1U2_EN, 0, 0, C_SS),
	OP(O_SET2, P, URE_PLA_MAC_PWR_CTRL2, URE_MAC_CLK_SPDWN_EN, 0, 0, 0),
	OP(O_CLR2, U, URE_USB_USB_CTRL, URE_RX_AGG_DISABLE | URE_RX_ZERO_EN,
	   0, 0, 0),
	OP(O_SET2, P, URE_PLA_RSTTALLY, URE_TALLY_RESET, 0, 0, 0),
	END
};

/* ure_stop: ure_reset */
static const ure_op_t ure_stop_ops[] = {
	OPS_RESET,
	END
};

/* ure_rtl8152_nic_reset */
static const ure_op_t ure_8152_nic_reset[] = {
	OP(O_OCPW, 0, URE_OCP_ALDPS_CONFIG, URE_ENPDNPS | URE_LINKENA |
	   URE_DIS_SDSAVE, 0, 0, 0),
	OP(O_SLEEP, 0, 0, 20, 0, 0, 0),
	OP(O_CLR4, P, URE_PLA_RCR, URE_RCR_ACPT_ALL, 0, 0, 0),
	OP(O_SET2, P, URE_PLA_MISC_1, URE_RXDY_GATED_EN, 0, 0, 0),
	OPS_TEREDO,
	OP(O_W1, P, URE_PLA_CRWECR, URE_CRWECR_NORAML, 0, 0, 0),
	OP(O_W1, P, URE_PLA_CR, 0, 0, 0, 0),
	OPS_LINK_LIST,
	OPS_RESET,
	OP(O_W4, P, URE_PLA_RXFIFO_CTRL0, URE_RXFIFO_THR1_NORMAL, 0, 0, 0),
	OP(O_W4, P, URE_PLA_RXFIFO_CTRL1, URE_RXFIFO_THR2_FULL, 0, 0, C_FS),
	OP(O_W4, P, URE_PLA_RXFIFO_CTRL1, URE_RXFIFO_THR2_HIGH, 0, 0, C_NFS),
	OP(O_W4, P, URE_PLA_RXFIFO_CTRL2, URE_RXFIFO_THR3_FULL, 0, 0, C_FS),
	OP(O_W4, P, URE_PLA_RXFIFO_CTRL2, URE_RXFIFO_THR3_HIGH, 0, 0, C_NFS),
	OP(O_W4, P, URE_PLA_TXFIFO_CTRL, URE_TXFIFO_THR_NORMAL, 0, 0, 0),
	OP(O_W1, U, URE_USB_TX_AGG, URE_TX_AGG_MAX_THRESHOLD, 0, 0, 0),
	OP(O_W4, U, URE_USB_RX_BUF_TH, URE_RX_THR_HIGH, 0, 0, 0),
	OP(O_W4, U, URE_USB_TX_DMA, URE_TEST_MODE_DISABLE |
	   URE_TX_SIZE_ADJUST1, 0, 0, 0),
	OP(O_CLR2, P, URE_PLA_CPCR, URE_CPCR_RX_VLAN, 0, 0, 0),
	OP(O_W2, P, URE_PLA_RMS, 1518 + ETHER_VLAN_ENCAP_LEN, 0, 0, 0),
	OP(O_SET2, P, URE_PLA_TCR0, URE_TCR0_AUTO_FIFO, 0, 0, 0),
	OP(O_OCPW, 0, URE_OCP_ALDPS_CONFIG, URE_ENPWRSAVE | URE_ENPDNPS |
	   URE_LINKENA | URE_DIS_SDSAVE, 0, 0, 0),
	END
};

/* ure_rtl8153_nic_reset (RTL8153, RTL8153B) */
static const ure_op_t ure_8153_nic_reset[] = {
	OP(O_CLR2, U, URE_USB_LPM_CONFIG, LPM_U1U2_EN, 0, W_8153B, 0),
	OP(O_MEM, U, URE_USB_TOLERANCE, 0x00, 0, W_8153, 0),
	OP(O_CLR2, U, URE_USB_U2P3_CTRL, URE_U2P3_ENABLE, 0, 0, 0),
	OP(O_OCPRMW, 0, URE_OCP_POWER_CFG, URE_EN_ALDPS, 0, 0, 0),
	OP(O_SLEEP, 0, 0, 1, 0, 0, 0),	/* the first look is not at once */
	OP(O_POLL2, P, 0xe000, 0x0100, 0x0100, 0, 0),	/* 20 ms, quiet */
	OP(O_SET2, P, URE_PLA_MISC_1, URE_RXDY_GATED_EN, 0, 0, 0),
	OPS_TEREDO,
	OP(O_CLR4, P, URE_PLA_RCR, URE_RCR_ACPT_ALL, 0, 0, 0),
	OPS_RESET,
	/* ure_reset_bmu */
	OP(O_CLR1, U, URE_USB_BMU_RESET, BMU_RESET_EP_IN | BMU_RESET_EP_OUT,
	   0, 0, 0),
	OP(O_SET1, U, URE_USB_BMU_RESET, BMU_RESET_EP_IN | BMU_RESET_EP_OUT,
	   0, 0, 0),
	OPS_LINK_LIST,
	OP(O_CLR2, P, URE_PLA_CPCR, URE_CPCR_RX_VLAN, 0, 0, 0),
	OP(O_W2, P, URE_PLA_RMS, URE_FRAME_1500, 0, 0, 0),
	OP(O_W1, P, URE_PLA_MTPS, MTPS_JUMBO, 0, 0, 0),
	OP(O_SET2, P, URE_PLA_TCR0, URE_TCR0_AUTO_FIFO, 0, 0, 0),
	OPS_RESET,
	OP(O_W4, P, URE_PLA_RXFIFO_CTRL0, URE_RXFIFO_THR1_NORMAL, 0, 0, 0),
	OP(O_W2, P, URE_PLA_RXFIFO_CTRL1, URE_RXFIFO_THR2_NORMAL, 0, 0, 0),
	OP(O_W2, P, URE_PLA_RXFIFO_CTRL2, URE_RXFIFO_THR3_NORMAL, 0, 0, 0),
	OP(O_W4, P, URE_PLA_TXFIFO_CTRL, URE_TXFIFO_THR_NORMAL2, 0, 0, 0),
	OP(O_W4, U, URE_USB_RX_BUF_TH, URE_RX_THR_B, 0, W_8153B, 0),
	OP(O_CLR2, P, URE_PLA_MAC_PWR_CTRL3, URE_PLA_MCU_SPDWN_EN, 0,
	   W_8153B, 0),
	OP(O_SET1, P, URE_PLA_CONFIG6, URE_LANWAKE_CLR_EN, 0, W_8153, 0),
	OP(O_CLR1, P, URE_PLA_LWAKE_CTRL_REG, URE_LANWAKE_PIN, 0, W_8153, 0),
	OP(O_CLR2, U, URE_USB_SSPHYLINK1, URE_DELAY_PHY_PWR_CHG, 0, W_8153,
	   0),
	OP(O_OCPRMW, 0, URE_OCP_POWER_CFG, 0, URE_EN_ALDPS, 0, 0),
	OP(O_SET2, U, URE_USB_U2P3_CTRL, URE_U2P3_ENABLE, 0, W_5C20 | W_5C30,
	   0),
	OP(O_SET2, U, URE_USB_LPM_CONFIG, LPM_U1U2_EN, 0, W_8153B, C_SS),
	OP(O_MEM, U, URE_USB_TOLERANCE, 0xff, 0, W_8153, 0),
	END
};

/* ure_ifmedia_init: at the start and again after each link change, which
   resets the media settings of the MAC (ure_miibus_statchg) */
static const ure_op_t ure_media_init[] = {
	OP(O_W1, P, URE_PLA_CRWECR, URE_CRWECR_CONFIG, 0, 0, 0),
	OP(O_FN, 0, 0, F_MAC, 0, 0, 0),
	OP(O_W1, P, URE_PLA_CRWECR, URE_CRWECR_NORAML, 0, 0, 0),
	OP(O_FN, 0, 0, F_EARLY, 0, W_8153 | W_8153B, 0),
	OP(O_RMW2, U, URE_USB_L1_CTRL, 0x0f, 0x01, W_8153B, C_HS),
	OP(O_CLR2, U, URE_USB_FW_TASK, URE_FC_PATCH_TASK, 0, W_6010, 0),
	OP(O_SLEEP, 0, 0, 1, 0, W_6010, 0),
	OP(O_SET2, U, URE_USB_FW_TASK, URE_FC_PATCH_TASK, 0, W_6010, 0),
	OP(O_CLR2, P, URE_PLA_FMC, URE_FMC_FCR_MCU_EN, 0, 0, 0),
	OP(O_SET2, P, URE_PLA_FMC, URE_FMC_FCR_MCU_EN, 0, 0, 0),
	OP(O_SET1, P, URE_PLA_CR, URE_CR_RE | URE_CR_TE, 0, 0, 0),
	OP(O_W1, U, URE_USB_UPT_RXDMA_OWN, URE_OWN_UPDATE | URE_OWN_CLEAR,
	   0, W_8153B, 0),
	OP(O_CLR2, P, URE_PLA_MISC_1, URE_RXDY_GATED_EN, 0, 0, 0),
	END
};

/* ure_iff and the PHY (mii_attach / rgephy: autonegotiate) */
static const ure_op_t ure_filter_phy[] = {
	OP(O_FN, 0, 0, F_IFF, 0, 0, 0),
	OP(O_OCPW, 0, URE_OCP_BASE_MII + 4 * 2, 0x01e1, 0, W_8152, 0),
	OP(O_OCPW, 0, URE_OCP_BASE_MII + 4 * 2, 0x0de1, 0, W_8153 | W_8153B,
	   0),
	OP(O_OCPW, 0, URE_OCP_BASE_MII + 9 * 2, 0x0200, 0, W_8153 | W_8153B,
	   0),
	OP(O_OCPW, 0, URE_OCP_BASE_MII + 0 * 2, 0x1200, 0, 0, 0),
	END
};

static const ure_op_t ure_filter_ops[] = {
	OP(O_FN, 0, 0, F_IFF, 0, 0, 0),
	END
};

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
	rd->tx_zlp = TRUE;		/* USBD_FORCE_SHORT_XFER */
	rd->rx_len = UN_RXSZ;
	rd->intr_len = rd->mps_intr < 2 ? 2 : rd->mps_intr;
	rd->c.c = rd->speed >= 3 ? C_SS | C_NFS :	/* UDI_USB_SPEED_SUPER */
		  rd->speed == UDI_USB_SPEED_HIGH ? C_NSS | C_HS | C_NFS :
		  C_NSS | C_FS;
	return UDI_OK;
}

/* ure_read_* / ure_write_*: 4-byte aligned reads, byte-enabled writes */
static void
chip_reg_enc(un_rdata_t *rd, int wr, udi_ubit8_t sp, udi_ubit16_t addr,
	     int width, udi_ubit32_t val, udi_ubit8_t *setup,
	     udi_ubit8_t *data, udi_ubit16_t *len)
{
	udi_ubit16_t index = sp == P ? URE_MCU_TYPE_PLA : URE_MCU_TYPE_USB;
	udi_ubit16_t byen = 0;
	int shift = 0;

	(void)rd;
	if (wr) {
		switch (width) {
		case 1:
			shift = addr & 3;
			byen = (udi_ubit16_t)(URE_BYTE_EN_BYTE << shift);
			val &= 0xff;
			break;
		case 2:
			shift = addr & 2;
			byen = (udi_ubit16_t)(URE_BYTE_EN_WORD << shift);
			val &= 0xffff;
			break;
		default:
			byen = URE_BYTE_EN_DWORD;
			break;
		}
		val <<= shift << 3;
		un_put_le32(data, val);
	}
	setup[0] = (udi_ubit8_t)(wr ? 0x40 : 0xC0);
	setup[1] = URE_REQ;
	un_put_le16(setup + 2, (udi_ubit16_t)(addr & ~3));
	un_put_le16(setup + 4, (udi_ubit16_t)(index | byen));
	un_put_le16(setup + 6, 4);
	*len = 4;
}

static udi_ubit32_t
chip_reg_dec(un_rdata_t *rd, udi_ubit8_t sp, udi_ubit16_t addr, int width,
	     const udi_ubit8_t *data)
{
	udi_ubit32_t v;

	(void)sp;
	if (rd->s_len < 4)
		return 0;
	v = un_le32(data);
	if (width == 1)
		return (v >> ((addr & 3) << 3)) & 0xff;
	if (width == 2)
		return (v >> ((addr & 2) << 3)) & 0xffff;
	return v;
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

static udi_ubit32_t
swap32(udi_ubit32_t v)
{
	return (v >> 24) | ((v >> 8) & 0xff00UL) | ((v << 8) & 0xff0000UL) |
	       ((v & 0xffUL) << 24);
}

static void ure_attach_mac(un_rdata_t *rd);

/* ---- the table runner ------------------------------------------------------ *
 *
 * rd->c.tab[] lists the tables of the running sequence; ure_run issues
 * the next operation whose chips/conditions match, one per step; OCP
 * (PHY) operations and O_FN take several requests (rd->c.sub).
 */

static int
op_applies(un_rdata_t *rd, const ure_op_t *o)
{
	return (o->chips == 0 || (o->chips & rd->c.w)) &&
	       (o->cond & rd->c.c) == o->cond;
}

#define OCP_BASE_WR(a) \
	un_wr(rd, P, URE_PLA_OCP_GPHY_BASE, 2, (udi_ubit32_t)(a) & 0xf000)
#define OCP_REG(a)	((udi_ubit16_t)(((a) & 0x0fff) | 0xb000))

/* 1: the op is done (go to the next); 0: a request went out, or the op
   failed and ended the sequence */
static int
op_step(un_rdata_t *rd, const ure_op_t *o)
{
	un_chip_t *c = &rd->c;
	int s = c->sub++;
	udi_ubit8_t m[8];
	udi_ubit32_t v, h[2];
	int i;

	switch (o->op) {
	case O_W1: case O_W2: case O_W4:
		if (s > 0)
			return 1;
		un_wr(rd, o->sp, o->addr, o->op == O_W1 ? 1 : o->op == O_W2 ?
		      2 : 4, o->a);
		return 0;
	case O_SET1: case O_SET2: case O_SET4:
		if (s > 0)
			return 1;
		un_rmw(rd, o->sp, o->addr, o->op == O_SET1 ? 1 :
		       o->op == O_SET2 ? 2 : 4, 0, o->a);
		return 0;
	case O_CLR1: case O_CLR2: case O_CLR4:
		if (s > 0)
			return 1;
		un_rmw(rd, o->sp, o->addr, o->op == O_CLR1 ? 1 :
		       o->op == O_CLR2 ? 2 : 4, o->a, 0);
		return 0;
	case O_RMW2: case O_RMW4:
		if (s > 0)
			return 1;
		un_rmw(rd, o->sp, o->addr, o->op == O_RMW2 ? 2 : 4, o->a,
		       o->b);
		return 0;
	case O_POLL1: case O_POLL2:
		if (s > 0) {
			if (rd->s_st == UDI_OK || (o->addr != URE_PLA_OOB_CTRL &&
						   o->addr != URE_PLA_BOOT_CTRL))
				return 1;
			/* ETIMEDOUT: no attach, or the interface stays down */
			udi_debug_printf("ure: timeout waiting for %s\n",
					 o->addr == URE_PLA_OOB_CTRL ?
					 "OOB control" : "chip autoload");
			un_seq_end(rd, UDI_STAT_HW_PROBLEM);
			return 0;
		}
		if (o->addr == 0xe000)
			rd->c_quiet = TRUE;	/* ALDPS off: 20 ms, best effort */
		un_poll(rd, o->sp, o->addr, o->op == O_POLL1 ? 1 : 2, o->a,
			o->b, o->addr == 0xe000 ? 20 :
			o->addr == URE_PLA_BOOT_CTRL ? 10000 : URE_POLL_MS);
		return 0;
	case O_SLEEP:
		if (s > 0)
			return 1;
		un_sleep(rd, o->a);
		return 0;
	case O_MEM:		/* URE_USB_TOLERANCE, six bytes */
		if (s > 0)
			return 1;
		udi_memset(m, (int)o->a, sizeof m);
		un_ctl(rd, 0x40, URE_REQ, o->addr, (udi_ubit16_t)((o->sp == P ?
		       URE_MCU_TYPE_PLA : URE_MCU_TYPE_USB) |
		       URE_BYTE_EN_SIX_BYTES), m, 8);
		return 0;
	case O_OCPW:		/* ure_ocp_reg_write */
		if (s == 0) {
			OCP_BASE_WR(o->addr);
			return 0;
		}
		if (s == 1) {
			un_wr(rd, P, OCP_REG(o->addr), 2, o->a);
			return 0;
		}
		return 1;
	case O_OCPRMW:		/* read, clear a, set b, write */
		if (s == 0) {
			OCP_BASE_WR(o->addr);
			return 0;
		}
		if (s == 1) {
			un_rmw(rd, P, OCP_REG(o->addr), 2, o->a, o->b);
			return 0;
		}
		return 1;
	case O_OCPPOLL:		/* ure_rtl8153_phy_status(sc, desired) */
		if (s == 0) {
			OCP_BASE_WR(o->addr);
			return 0;
		}
		if (s == 1) {
			un_poll(rd, P, OCP_REG(o->addr), 2, o->a, o->b, 10000);
			return 0;
		}
		if (rd->s_st != UDI_OK)
			udi_debug_printf("ure: timeout waiting for phy to "
					 "stabilize\n");
		return 1;
	case O_FN:
		break;
	default:
		return 1;
	}
	switch (o->a) {
	case F_PHYSTAT_ANY:
		/* until LAN_ON, PWRDN or EXT_INIT (500 x 20 ms) */
		if (s == 0) {
			OCP_BASE_WR(URE_OCP_PHY_STATUS);
			return 0;
		}
		if (s & 1) {
			un_rd(rd, P, OCP_REG(URE_OCP_PHY_STATUS), 2);
			return 0;
		}
		v = rd->s_val & URE_PHY_STAT_MASK;
		if (v == URE_PHY_STAT_LAN_ON || v == URE_PHY_STAT_PWRDN ||
		    v == URE_PHY_STAT_EXT_INIT)
			return 1;
		if (s > 500 * 2) {
			udi_debug_printf("ure: timeout waiting for phy to "
					 "stabilize\n");
			return 1;
		}
		un_sleep(rd, 20);
		return 0;
	case F_BURST:
		if (s == 0) {
			un_rd(rd, U, URE_USB_BURST_SIZE, 2);
			return 0;
		}
		if (s == 1) {
			if (rd->s_val != 0)
				un_rmw(rd, U, URE_USB_CSR_DUMMY1, 1, 0,
				       URE_DYNAMIC_BURST);
			else
				un_rmw(rd, U, URE_USB_CSR_DUMMY1, 1,
				       URE_DYNAMIC_BURST, 0);
			return 0;
		}
		return 1;
	case F_EXTRA_LINK:
		if (s == 0) {
			un_rd(rd, P, URE_PLA_EXTRA_STATUS, 2);
			return 0;
		}
		if (s == 1) {
			c->tmp = (udi_ubit16_t)rd->s_val;
			un_rd(rd, P, URE_PLA_PHYSTATUS, 2);
			return 0;
		}
		if (s == 2) {
			v = c->tmp;
			if (rd->s_val & URE_PHYSTATUS_LINK)
				v |= URE_CUR_LINK_OK;
			else
				v &= ~(udi_ubit32_t)URE_CUR_LINK_OK;
			un_wr(rd, P, URE_PLA_EXTRA_STATUS, 2,
			      v | URE_POLL_LINK_CHG);
			return 0;
		}
		return 1;
	case F_MAC:
		if (s > 0)
			return 1;
		udi_memset(m, 0, sizeof m);
		udi_memcpy(m, rd->mac, 6);
		un_ctl(rd, 0x40, URE_REQ, URE_PLA_IDR,
		       URE_MCU_TYPE_PLA | URE_BYTE_EN_SIX_BYTES, m, 8);
		return 0;
	case F_EARLY:
		v = UN_RXSZ - URE_FRAME_1500 - URE_RXPKT_SIZE - URE_RX_BUF_ALIGN;
		if (rd->c.w & W_8153B) {
			if (s == 0) {
				un_wr(rd, U, URE_USB_RX_EARLY_SIZE, 2,
				      v / URE_RX_BUF_ALIGN);
				return 0;
			}
			if (s == 1) {
				un_wr(rd, U, URE_USB_RX_EARLY_AGG, 2, 158);
				return 0;
			}
			if (s == 2) {
				un_wr(rd, U, URE_USB_PM_CTRL_STATUS, 2, 1875);
				return 0;
			}
			return 1;
		}
		if (s == 0) {
			un_wr(rd, U, URE_USB_RX_EARLY_SIZE, 2, v / 4);
			return 0;
		}
		if (s == 1) {
			un_wr(rd, U, URE_USB_RX_EARLY_AGG, 2,
			      (rd->c.c & C_SS ? URE_COALESCE_SUPER :
			       rd->c.c & C_HS ? URE_COALESCE_HIGH :
			       URE_COALESCE_SLOW) / 8);
			return 0;
		}
		return 1;
	case F_IFF:
		/* ure_iff: hashes, then RCR */
		if (s == 0) {
			h[0] = h[1] = 0;
			if (rd->promisc || rd->allmulti || rd->mc_overflow)
				h[0] = h[1] = 0xffffffffUL;
			else {
				for (i = 0; i < rd->n_mc; i++) {
					v = crc32_be(rd->mc[i], 6) >> 26;
					if (v < 32)
						h[0] |= 1UL << v;
					else
						h[1] |= 1UL << (v - 32);
				}
				v = swap32(h[0]);
				h[0] = swap32(h[1]);
				h[1] = v;
			}
			un_put_le32(m, h[0]);
			un_put_le32(m + 4, h[1]);
			un_ctl(rd, 0x40, URE_REQ, URE_PLA_MAR,
			       URE_MCU_TYPE_PLA | URE_BYTE_EN_DWORD, m, 8);
			return 0;
		}
		if (s == 1) {
			v = URE_RCR_APM | URE_RCR_AB | URE_RCR_AM;
			if (rd->promisc)
				v |= URE_RCR_AAP;
			un_rmw(rd, P, URE_PLA_RCR, 4, URE_RCR_ACPT_ALL, v);
			return 0;
		}
		return 1;
	default:
		return 1;
	}
}

/* tell the core about the link in the PHYSTATUS value st */
static void
ure_link(un_rdata_t *rd, udi_ubit32_t st)
{
	udi_boolean_t up = (st & URE_PHYSTATUS_LINK) != 0;

	un_link(rd, up, up ? ((st & URE_PHYSTATUS_1000MBPS) ? 1000 :
		(st & URE_PHYSTATUS_100MBPS) ? 100 : 10) : 0,
		(st & URE_PHYSTATUS_FDX) != 0);
}

/* run rd->c.tab[] to the end, then end the sequence */
static void
ure_run(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;
	const ure_op_t *o;

	for (;;) {
		if (c->ti >= 4 || c->tab[c->ti] == NULL) {
			if (rd->seq == UN_SEQ_ATTACH && rd->s_pc == 2) {
				ure_attach_mac(rd);
				return;
			}
			if (rd->seq == UN_SEQ_LINK) {
				/* frames only go to a MAC that is set up */
				rd->tx_hold = FALSE;
				ure_link(rd, c->link);
			}
			un_seq_end(rd, UDI_OK);
			return;
		}
		o = &c->tab[c->ti][c->ip];
		if (o->op == O_END) {
			c->ti++;
			c->ip = 0;
			continue;
		}
		if (!op_applies(rd, o) || op_step(rd, o)) {
			c->ip++;
			c->sub = 0;
			continue;
		}
		return;		/* a request is out and resumes, or the end */
	}
}

static void
ure_start_tabs(un_rdata_t *rd, const ure_op_t *t0, const ure_op_t *t1,
	       const ure_op_t *t2, const ure_op_t *t3)
{
	un_chip_t *c = &rd->c;

	c->tab[0] = t0;
	c->tab[1] = t1;
	c->tab[2] = t2;
	c->tab[3] = t3;
	c->ti = c->ip = c->sub = 0;
	ure_run(rd);
}

/* ---- sequences ---------------------------------------------------------------- */

static const char *
ure_name(udi_ubit16_t ver)
{
	switch (ver) {
	case 0x4c00: case 0x4c10: return "RTL8152";
	case 0x5c00: case 0x5c10: case 0x5c20: case 0x5c30: return "RTL8153";
	case 0x6000: case 0x6010: return "RTL8153B";
	default: return "unsupported";
	}
}

/* ATTACH: the version, the chip's init, the MAC address */
static void
seq_attach(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;

	switch (rd->s_pc) {
	case 0:
		rd->s_pc = 1;
		un_rd(rd, P, URE_PLA_TCR1, 2);
		return;
	case 1:
		c->ver = (udi_ubit16_t)(rd->s_val & URE_VERSION_MASK);
		switch (c->ver) {
		case 0x4c00: c->w = W_8152 | W_4C00; break;
		case 0x4c10: c->w = W_8152; break;
		case 0x5c00: c->w = W_8153 | W_5C00; break;
		case 0x5c10: c->w = W_8153 | W_5C10; break;
		case 0x5c20: c->w = W_8153 | W_5C20; break;
		case 0x5c30: c->w = W_8153 | W_5C30; break;
		case 0x6000: c->w = W_8153B; break;
		case 0x6010: c->w = W_8153B | W_6010; break;
		default:
			udi_debug_printf("ure: unknown version 0x%04x "
					 "(RTL8156/8157/8159/8153D are not "
					 "supported)\n", (int)c->ver);
			un_seq_end(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		udi_debug_printf("ure: %s (0x%04x)\n", ure_name(c->ver),
				 (int)c->ver);
		rd->media = (c->w & W_8152) ? UDI_NIC_FASTETHER :
			    UDI_NIC_GIGETHER;
		rd->s_pc = 2;
		ure_start_tabs(rd, (c->w & W_8152) ? ure_8152_init :
			       (c->w & W_8153B) ? ure_8153b_init :
			       ure_8153_init, NULL, NULL, NULL);
		return;
	case 2:
		ure_run(rd);
		return;
	default:
		return;
	}
}

static void
chip_seq(un_rdata_t *rd)
{
	un_chip_t *c = &rd->c;

	if (rd->s_pc == 0) {
		c->ti = c->ip = c->sub = 0;
		c->tab[0] = NULL;
	}
	switch (rd->seq) {
	case UN_SEQ_ATTACH:
		if (rd->s_pc == 3) {
			/* the MAC address read (below) is back */
			if (rd->s_len >= 6)
				udi_memcpy(rd->mac, rd->s_buf, 6);
			un_seq_end(rd, rd->s_len >= 6 ? UDI_OK :
				   UDI_STAT_HW_PROBLEM);
			return;
		}
		seq_attach(rd);
		return;
	case UN_SEQ_UP:
		/* ure_init: ure_stop, nic_reset, ifmedia_init, iff, PHY */
		if (rd->s_pc == 0) {
			rd->s_pc = 1;
			c->link = 0;
			ure_start_tabs(rd, ure_stop_ops, (c->w & W_8152) ?
				       ure_8152_nic_reset : ure_8153_nic_reset,
				       ure_media_init, ure_filter_phy);
			return;
		}
		ure_run(rd);
		return;
	case UN_SEQ_DOWN:
		if (rd->s_pc == 0) {
			rd->s_pc = 1;
			c->link = 0;
			un_link(rd, FALSE, 0, FALSE);
			ure_start_tabs(rd, ure_stop_ops, NULL, NULL, NULL);
			return;
		}
		ure_run(rd);
		return;
	case UN_SEQ_FILTER:
		if (rd->s_pc == 0) {
			rd->s_pc = 1;
			ure_start_tabs(rd, ure_filter_ops, NULL, NULL, NULL);
			return;
		}
		ure_run(rd);
		return;
	case UN_SEQ_LINK:
		/* ure_tick_task and ure_miibus_statchg */
		if (rd->s_pc == 0) {
			if (!rd->enabled) {
				un_seq_end(rd, UDI_OK);
				return;
			}
			rd->s_pc = 1;
			un_rd(rd, P, URE_PLA_PHYSTATUS, 2);
			return;
		}
		if (rd->s_pc == 1) {
			udi_ubit32_t st = rd->s_val;

			st = (st & URE_PHYSTATUS_LINK) ? st & URE_LINK_BITS : 0;
			if (st != 0 && st != c->link) {
				c->link = (udi_ubit16_t)st;
				rd->s_pc = 2;
				rd->tx_hold = TRUE;
				ure_start_tabs(rd, ure_media_init, NULL, NULL,
					       NULL);
				return;
			}
			c->link = (udi_ubit16_t)st;
			ure_link(rd, st);
			un_seq_end(rd, UDI_OK);
			return;
		}
		ure_run(rd);
		return;
	default:
		un_seq_end(rd, UDI_OK);
		return;
	}
}

/* the ATTACH tables ran: read the MAC (ure_attach) */
static void
ure_attach_mac(un_rdata_t *rd)
{
	rd->s_pc = 3;
	un_ctl(rd, 0xC0, URE_REQ, (rd->c.w & W_4C00) ? URE_PLA_IDR :
	       URE_PLA_BACKUP, URE_MCU_TYPE_PLA, NULL, 8);
}

/* ---- data path (ure_decap, ure_encap_txpkt) ------------------------------------ */

static void
chip_rx(un_rdata_t *rd, udi_ubit8_t *p, udi_size_t n)
{
	udi_size_t o = 0;
	udi_ubit32_t len, w;

	while (o + URE_RXPKT_SIZE <= n) {
		w = un_le32(p + o);
		len = w & URE_RXPKT_LEN_MASK;
		if (len <= ETHER_CRC_LEN || o + URE_RXPKT_SIZE + len > n) {
			rd->rx_errors++;
			return;
		}
		if (w & URE_RD_CRC)
			rd->rx_errors++;
		else
			un_rx_frame(rd, o + URE_RXPKT_SIZE, len - ETHER_CRC_LEN,
				    0);
		o += URE_RXPKT_SIZE + len;
		o = (o + URE_RX_BUF_ALIGN - 1) & ~(udi_size_t)(URE_RX_BUF_ALIGN -
							      1);
	}
}

static udi_size_t
chip_tx(un_rdata_t *rd, udi_size_t n, udi_size_t *off)
{
	udi_ubit8_t *h = rd->txmem + UN_TXHDR - URE_TXPKT_SIZE;

	un_put_le32(h, (udi_ubit32_t)n | URE_TXPKT_TX_FS | URE_TXPKT_TX_LS);
	un_put_le32(h + 4, 0);
	*off = UN_TXHDR - URE_TXPKT_SIZE;
	return URE_TXPKT_SIZE + n;
}

/* the interrupt endpoint: a link change (INTR_LINK) */
static void
chip_intr(un_rdata_t *rd, const udi_ubit8_t *p, udi_size_t n)
{
	/* INTR_LINK (bit 2): the link now; poll it only on a change */
	if (n >= 2 && (((p[0] & 0x04) != 0) != (rd->link_up != 0) ||
		       rd->c.link == 0))
		un_seq_req(rd, UN_SEQ_LINK);
}

static void
chip_tick(un_rdata_t *rd)
{
	if (rd->enabled)
		un_seq_req(rd, UN_SEQ_LINK);
}

#include "usbnet_core.h"
