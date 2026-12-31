/*
 * drivers/udi_hda/hda_hw.h -- Intel High Definition Audio: controller
 * registers and codec verbs/parameters, from the public Intel High
 * Definition Audio Specification rev 1.0a (section numbers are its own).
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
#ifndef HDA_HW_H
#define HDA_HW_H

/* ---- controller registers (§3.3) ---------------------------------------- */

#define HDA_GCAP	0x00	/* 16: OSS 15:12, ISS 11:8, BSS 7:3, 64OK 0 */
#define HDA_VMIN	0x02
#define HDA_VMAJ	0x03
#define HDA_OUTPAY	0x04
#define HDA_INPAY	0x06
#define HDA_GCTL	0x08	/* 32 */
#define  HDA_GCTL_CRST		0x00000001
#define  HDA_GCTL_FCNTRL	0x00000002
#define  HDA_GCTL_UNSOL		0x00000100
#define HDA_WAKEEN	0x0C
#define HDA_STATESTS	0x0E	/* 16, W1C, one bit per SDI */
#define HDA_GSTS	0x10
#define HDA_INTCTL	0x20	/* 32 */
#define  HDA_INTCTL_GIE		0x80000000
#define  HDA_INTCTL_CIE		0x40000000
#define HDA_INTSTS	0x24
#define  HDA_INTSTS_GIS		0x80000000
#define  HDA_INTSTS_CIS		0x40000000
#define HDA_WALCLK	0x30
#define HDA_SSYNC	0x38
#define HDA_CORBLBASE	0x40
#define HDA_CORBUBASE	0x44
#define HDA_CORBWP	0x48	/* 16 */
#define HDA_CORBRP	0x4A	/* 16 */
#define  HDA_CORBRP_RST		0x8000
#define HDA_CORBCTL	0x4C	/* 8 */
#define  HDA_CORBCTL_CMEIE	0x01
#define  HDA_CORBCTL_RUN	0x02
#define HDA_CORBSTS	0x4D
#define HDA_CORBSIZE	0x4E	/* 8: cap 7:4, size 1:0 */
#define HDA_RIRBLBASE	0x50
#define HDA_RIRBUBASE	0x54
#define HDA_RIRBWP	0x58	/* 16 */
#define  HDA_RIRBWP_RST		0x8000
#define HDA_RINTCNT	0x5A	/* 16 */
#define HDA_RIRBCTL	0x5C	/* 8 */
#define  HDA_RIRBCTL_RINTCTL	0x01
#define  HDA_RIRBCTL_DMAEN	0x02
#define  HDA_RIRBCTL_OIC	0x04
#define HDA_RIRBSTS	0x5D	/* 8, W1C */
#define  HDA_RIRBSTS_RINTFL	0x01
#define  HDA_RIRBSTS_OIS	0x04
#define HDA_RIRBSIZE	0x5E
#define HDA_ICOI	0x60	/* immediate command output (§4.4.3) */
#define HDA_IRII	0x64	/* immediate response input */
#define HDA_ICIS	0x68	/* 16 */
#define  HDA_ICIS_ICB		0x0001
#define  HDA_ICIS_IRV		0x0002
#define HDA_DPLBASE	0x70
#define  HDA_DPLBASE_EN		0x00000001
#define HDA_DPUBASE	0x74

/* stream descriptor n (§3.3.35): base 0x80 + 0x20 n; input SDs first */
#define HDA_SD(n)	(0x80 + 0x20 * (n))
#define HDA_SD_CTL0	0x00	/* 8: SRST 0, RUN 1, IOCE 2, FEIE 3, DEIE 4 */
#define  HDA_SDCTL_SRST		0x01
#define  HDA_SDCTL_RUN		0x02
#define  HDA_SDCTL_IOCE		0x04
#define  HDA_SDCTL_FEIE		0x08
#define  HDA_SDCTL_DEIE		0x10
#define HDA_SD_CTL2	0x02	/* 8: stream number 7:4 (CTL 23:20) */
#define HDA_SD_STS	0x03	/* 8, W1C: BCIS 2, FIFOE 3, DESE 4, FIFORDY 5 */
#define  HDA_SDSTS_BCIS		0x04
#define  HDA_SDSTS_FIFOE	0x08
#define  HDA_SDSTS_DESE		0x10
#define HDA_SD_LPIB	0x04
#define HDA_SD_CBL	0x08
#define HDA_SD_LVI	0x0C	/* 16 */
#define HDA_SD_FIFOS	0x10	/* 16 */
#define HDA_SD_FMT	0x12	/* 16 */
#define HDA_SD_BDPL	0x18
#define HDA_SD_BDPU	0x1C

#define HDA_MMIO_MIN	0x180	/* GCAP .. SD7: what we touch at most */

/* stream format (§3.7.1): BASE 14, MULT 13:11, DIV 10:8, BITS 6:4, CHAN */
#define HDA_FMT_BASE_441	0x4000
#define HDA_FMT_BITS_8		0x0000
#define HDA_FMT_BITS_16		0x0010
#define HDA_FMT_BITS_20		0x0020
#define HDA_FMT_BITS_24		0x0030
#define HDA_FMT_BITS_32		0x0040

/* buffer descriptor list entry (§3.6.3): 16 bytes */
#define HDA_BDLE_SIZE	16
#define HDA_BDLE_IOC	0x00000001

/* RIRB entry (§4.4.1.4): response, then extended (codec 3:0, unsol 4) */
#define HDA_RIRB_EX_CODEC	0x0F
#define HDA_RIRB_EX_UNSOL	0x10

/* ---- verbs (§7.3.3) ---------------------------------------------------- */

/* 12-bit verbs with an 8-bit payload */
#define V_GET_PARAM		0xF00
#define V_GET_CONN_SEL		0xF01
#define V_SET_CONN_SEL		0x701
#define V_GET_CONN_LIST		0xF02
#define V_GET_POWER		0xF05
#define V_SET_POWER		0x705
#define V_GET_CONV		0xF06	/* stream 7:4, channel 3:0 */
#define V_SET_CONV		0x706
#define V_GET_PIN_CTL		0xF07
#define V_SET_PIN_CTL		0x707
#define V_GET_UNSOL		0xF08
#define V_SET_UNSOL		0x708	/* enable 7, tag 5:0 */
#define V_GET_PIN_SENSE		0xF09	/* presence 31 */
#define V_EXEC_PIN_SENSE	0x709
#define V_GET_EAPD		0xF0C
#define V_SET_EAPD		0x70C	/* BTL 0, EAPD 1, L/R swap 2 */
#define V_GET_GPIO_DATA		0xF15
#define V_SET_GPIO_DATA		0x715
#define V_GET_GPIO_MASK		0xF16
#define V_SET_GPIO_MASK		0x716
#define V_GET_GPIO_DIR		0xF17
#define V_SET_GPIO_DIR		0x717
#define V_GET_CFG_DEFAULT	0xF1C
#define V_GET_SUBSYSTEM		0xF20
#define V_GET_CONV_CHAN		0xF2D
/* 4-bit verbs with a 16-bit payload */
#define V4_SET_FORMAT		0x2
#define V4_GET_FORMAT		0xA
#define V4_SET_AMP		0x3
#define V4_GET_AMP		0xB
#define V4_SET_COEF_IDX		0x5
#define V4_SET_PROC_COEF	0x4

/* Set Amplifier Gain/Mute payload (§7.3.3.7) */
#define AMP_SET_OUT		0x8000
#define AMP_SET_IN		0x4000
#define AMP_SET_LEFT		0x2000
#define AMP_SET_RIGHT		0x1000
#define AMP_SET_INDEX(i)	((udi_ubit32_t)(i) << 8)
#define AMP_MUTE		0x80
/* Get Amplifier Gain/Mute payload */
#define AMP_GET_OUT		0x8000
#define AMP_GET_LEFT		0x2000

/* pin widget control (§7.3.3.13) */
#define PINCTL_HP_EN		0x80
#define PINCTL_OUT_EN		0x40
#define PINCTL_IN_EN		0x20
#define PINCTL_VREF_MASK	0x07	/* 0 Hi-Z, 1 50%, 2 GND, 4 80%, 5 100% */

/* ---- parameters (§7.3.4) ----------------------------------------------- */

#define P_VENDOR_ID		0x00
#define P_REVISION_ID		0x02
#define P_SUBNODES		0x04	/* start 23:16, count 7:0 */
#define P_FG_TYPE		0x05	/* type 7:0: 1 audio, 2 modem; unsol 8 */
#define P_AFG_CAPS		0x08	/* in delay 11:8, out delay 3:0 */
#define P_WIDGET_CAPS		0x09
#define P_PCM		0x0A	/* bit depths 20:16, rates 11:0 */
#define P_STREAM_FORMATS	0x0B	/* PCM 0, float32 1, AC3 2 */
#define P_PIN_CAPS		0x0C
#define P_AMP_IN		0x0D
#define P_CONN_LEN		0x0E	/* long 7, length 6:0 */
#define P_POWER_STATES		0x0F
#define P_PROC_CAPS		0x10
#define P_GPIO_COUNT		0x11
#define P_AMP_OUT		0x12
#define P_VOL_KNOB		0x13

/* widget capabilities (§7.3.4.6) */
#define WC_TYPE(c)		(((c) >> 20) & 0xF)
#define  WT_AUDIO_OUT		0x0
#define  WT_AUDIO_IN		0x1
#define  WT_MIXER		0x2
#define  WT_SELECTOR		0x3
#define  WT_PIN			0x4
#define  WT_POWER		0x5
#define  WT_VOL_KNOB		0x6
#define  WT_BEEP		0x7
#define  WT_VENDOR		0xF
#define WC_DELAY(c)		(((c) >> 16) & 0xF)
#define WC_CHAN_EXT(c)		(((c) >> 13) & 0x7)
#define WC_CP			0x1000
#define WC_LR_SWAP		0x0800
#define WC_POWER_CNTRL		0x0400
#define WC_DIGITAL		0x0200
#define WC_CONN_LIST		0x0100
#define WC_UNSOL		0x0080
#define WC_PROC			0x0040
#define WC_STRIPE		0x0020
#define WC_FMT_OVR		0x0010
#define WC_AMP_OVR		0x0008
#define WC_OUT_AMP		0x0004
#define WC_IN_AMP		0x0002
#define WC_STEREO		0x0001

/* pin capabilities (§7.3.4.9) */
#define PC_HBR			0x08000000
#define PC_DP			0x01000000
#define PC_EAPD			0x00010000
#define PC_VREF(c)		(((c) >> 8) & 0xFF)	/* 0 HiZ 1 50 2 GND
							   4 80 5 100 */
#define PC_HDMI			0x00000080
#define PC_BAL			0x00000040
#define PC_IN			0x00000020
#define PC_OUT			0x00000010
#define PC_HP_DRIVE		0x00000008
#define PC_PRESENCE		0x00000004
#define PC_TRIGGER		0x00000002
#define PC_IMP_SENSE		0x00000001

/* amplifier capabilities (§7.3.4.10) */
#define AC_MUTE			0x80000000
#define AC_STEPSIZE(c)		(((c) >> 16) & 0x7F)	/* 0.25 dB units - 1 */
#define AC_NSTEPS(c)		(((c) >> 8) & 0x7F)
#define AC_OFFSET(c)		((c) & 0x7F)

/* PCM sizes (§7.3.4.7) */
#define PCM_B8			0x00010000
#define PCM_B16			0x00020000
#define PCM_B20			0x00040000
#define PCM_B24			0x00080000
#define PCM_B32			0x00100000
#define PCM_R44100		0x00000020
#define PCM_R48000		0x00000040

/* configuration default (§7.3.3.31) */
#define CD_PORT(c)		(((c) >> 30) & 0x3)	/* 0 jack, 1 none,
							   2 fixed, 3 both */
#define  CD_PORT_JACK		0
#define  CD_PORT_NONE		1
#define  CD_PORT_FIXED		2
#define  CD_PORT_BOTH		3
#define CD_LOCATION(c)		(((c) >> 24) & 0x3F)
#define CD_DEVICE(c)		(((c) >> 20) & 0xF)
#define  CD_DEV_LINE_OUT	0x0
#define  CD_DEV_SPEAKER		0x1
#define  CD_DEV_HP_OUT		0x2
#define  CD_DEV_CD		0x3
#define  CD_DEV_SPDIF_OUT	0x4
#define  CD_DEV_DIG_OUT		0x5
#define  CD_DEV_MODEM_LINE	0x6
#define  CD_DEV_MODEM_HANDSET	0x7
#define  CD_DEV_LINE_IN		0x8
#define  CD_DEV_AUX		0x9
#define  CD_DEV_MIC_IN		0xA
#define  CD_DEV_TELEPHONY	0xB
#define  CD_DEV_SPDIF_IN	0xC
#define  CD_DEV_DIG_IN		0xD
#define  CD_DEV_OTHER		0xF
#define CD_CONN_TYPE(c)		(((c) >> 16) & 0xF)
#define CD_COLOR(c)		(((c) >> 12) & 0xF)
#define CD_MISC(c)		(((c) >> 8) & 0xF)	/* bit 0: no jack
							   detect override */
#define CD_ASSOC(c)		(((c) >> 4) & 0xF)
#define CD_SEQ(c)		((c) & 0xF)

#endif /* HDA_HW_H */
