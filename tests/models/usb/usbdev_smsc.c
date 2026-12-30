/*
 * tests/models/usb/usbdev_smsc.c -- a model of the Ethernet function
 * of the Microchip (SMSC) LAN9512/LAN9514 USB 2.0 hub + 10/100 Ethernet
 * controller ("smsc95xx", VID 0x0424 PID 0xec00, Raspberry Pi 1 B), the
 * test oracle for a USB Ethernet driver.  Interface: usbdev.h.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 *
 * SOURCES.  Written from the public SMSC/Microchip "LAN9512/LAN9512i"
 * databook (system CSR map, MAC CSR map, internal PHY register chapter,
 * "TX command A/B", "RX status", the EEPROM chapter) as remembered by the
 * author, plus USB 2.0 chapter 9.  The PDF itself could NOT be fetched
 * while this file was written (the hosting sites were unreachable from
 * the build sandbox), so every value below is from memory of that
 * datasheet; the ones marked GUESS were not certain and were chosen as
 * the value the datasheet most likely has.  No driver source (BSD or
 * Linux) was consulted.
 *
 * WHAT IS MODELLED (the hub is not: the Ethernet function is presented
 * directly at high speed).
 *
 * USB.  Device: class 0xff/0x00/0xff, bcdUSB 2.00, EP0 MPS 64, bcdDevice
 * 0x0200 (GUESS), one configuration (self powered, remote wakeup, 2 mA),
 * interface 0 class 0xff/0x00/0xff: EP1 bulk IN 512, EP2 bulk OUT 512,
 * EP3 interrupt IN MPS 16 bInterval 4 (GUESS: the datasheet's EEPROM
 * default "HS polling interval" 4; the model sends 4-byte reports).
 * Strings 1 "SMSC", 2 product, 3 serial (MAC hex, only with an EEPROM).
 * Device qualifier and other-speed configuration (FS view) are given.
 * Standard requests: GET_DESCRIPTOR (device, config truncated to wLength,
 * string, qualifier, other-speed), SET/GET_CONFIGURATION (0/1),
 * SET/GET_INTERFACE (alt 0), GET_STATUS, CLEAR/SET_FEATURE
 * (ENDPOINT_HALT, DEVICE_REMOTE_WAKEUP).  Anything else STALLs.  Bulk or
 * interrupt traffic before SET_CONFIGURATION(1) is a violation (STALL).
 *
 * Vendor requests: 0xA0 Write Register (bmRequestType 0x40, wIndex =
 * CSR address, wLength 4, LE data), 0xA1 Read Register (0xC0), 0xA2 Get
 * Statistics STALLs (not modelled).  wLength != 4 or an unaligned
 * address: violation + STALL.
 *
 * SYSTEM CSRs (bit numbers as implemented):
 *  0x00 ID_REV     RO  0xEC000002: chip id 0xEC00 [31:16], rev [15:0]=2 (rev GUESS)
 *  0x08 INT_STS    W1C 17 TX_STOP, 16 RX_STOP, 15 PHY_INT, 14 TXE,
 *                      13 TDFU, 12 TDFO, 11 RXDF, 10:0 GPIO (GPIO not modelled)
 *  0x10 TX_CFG         2 TX_ON, 1 STOP_TX (SC: clears TX_ON, sets
 *                      INT_STS.TX_STOP), 0 TXD_DUMP (SC: flushes the TX FIFO)
 *  0x14 HW_CFG         12 BIR, 11 LEDB, 10:9 RXDOFF, 8 SBP, 7 IME, 6 DRP,
 *                      5 MEF, 4 ETC, 3 LRST (SC), 2 PSEL, 1 BCE, 0 SRST (SC)
 *  0x18 RX_FIFO_INF RO 15:0 RXDUSED (bytes queued, status words included)
 *  0x1C TX_FIFO_INF RO 15:0 TXFREE (constant: TX completes instantly)
 *  0x20 PM_CTRL        7 DEV_RDY (RO, 1 unless a reset is pending),
 *                      4 PHY_RST (SC); other bits stored
 *  0x24 LED_GPIO_CFG, 0x28 GPIO_CFG, 0x2C AFC_CFG, 0x40 GPIO_WAKE: stored
 *  0x30 E2P_CMD        31 EPC_BUSY, 30:28 EPC_CMD (0 READ, 1 EWDS, 2 EWEN,
 *                      3 WRITE, 4 WRAL, 5 ERASE, 6 ERAL, 7 RELOAD),
 *                      10 EPC_TIMEOUT (W1C), 9 EPC_LOADED (W1C), 8:0 addr
 *  0x34 E2P_DATA       7:0
 *  0x38 BURST_CAP      7:0, units of 512 bytes at high speed
 *  0x68 INT_EP_CTL     19:0 enables, same positions as INT_STS; bit 31
 *                      stored only (GUESS: no semantics given)
 *  0x6C BULK_IN_DLY    15:0, stored (default 0x800, GUESS); not modelled
 * MAC CSRs:
 *  0x100 MAC_CR  31 RXALL, 23 RCVOWN, 21 LOOPBK, 20 FDPX, 19 MCPAS,
 *                18 PRMS, 17 INVFILT, 16 PASSBAD, 15 HFILT (hash only),
 *                13 HPFILT, 12 LCOLL, 11 BCAST (1 = broadcast DISABLED),
 *                10 DISRTY, 8 PADSTR, 7:6 BOLMT, 5 DFCHK, 3 TXEN, 2 RXEN.
 *                Default 0 (GUESS).
 *  0x104 ADDRH   15:0 = MAC bytes 5,4 (byte 4 in bits 7:0)
 *  0x108 ADDRL   MAC bytes 3..0 (byte 0 in bits 7:0)
 *  0x10C HASHH, 0x110 HASHL: 64-bit multicast hash table
 *  0x114 MII_ACCESS  15:11 PHY addr, 10:6 reg index, 1 MII_WRITE, 0 MII_BUSY
 *  0x118 MII_DATA    15:0
 *  0x11C FLOW, 0x120 VLAN1, 0x124 VLAN2, 0x12C WUCSR: stored
 *  0x128 WUFF   write-only-ish 8-entry wakeup filter FIFO (stored, rotating)
 *  0x130 COE_CR 16 TX_COE_EN, 1 RX_COE_MODE, 0 RX_COE_EN
 * Unknown CSR addresses read the last value written (0 initially); with
 * MODEL_SMSC_TRACE set in the environment each is logged once.  Writes to
 * read-only CSRs are ignored.
 *
 * INTERNAL PHY at MII address 1 (other addresses read 0xFFFF):
 *  0 BMCR   15 RESET (SC, immediate), 14 LOOPBACK (stored only), 13 SPEED100,
 *           12 ANENABLE, 11 POWERDOWN, 10 ISOLATE, 9 RESTART_AN (SC),
 *           8 DUPLEX; default 0x3000
 *  1 BMSR   0x7809 | 5 AN_COMPLETE | 2 LINK (latching low per 802.3)
 *  2 PHYID1 0x0007, 3 PHYID2 0xC0C3 (OUI 00:80:0F, model 0x0C, rev 3: rev GUESS)
 *  4 ANAR   default 0x01E1;  5 ANLPAR (partner, default 0x45E1 = ack,
 *           pause, 100FD/100HD/10FD/10HD) once AN is complete; 6 ANER bit 0
 *  17 mode control/status: bit 1 ENERGYON (RO, = cable in)
 *  18 special modes: 0x00E1 (MODE 111, PHYAD 1)
 *  29 interrupt source (clear on read): 7 ENERGYON, 6 ANEG_COMP,
 *     5 REMOTE_FAULT, 4 LINK_DOWN, 3 AN_LP_ACK, 2 PD_FAULT, 1 AN_PAGE_RX
 *     (the model raises 7, 6 and 4)
 *  30 interrupt mask (same bits)
 *  31 special control/status: 12 AUTODONE, 4:2 speed indication
 *     (001 10HD, 101 10FD, 010 100HD, 110 100FD)
 *  Other registers: stored, read back.
 * INT_STS.PHY_INT is set whenever (reg29 & reg30) != 0; writing 1 clears
 * it but it is set again at once while the PHY source is still pending
 * (the PHY output is level; the driver must read reg 29 first).
 *
 * TIMING (harness ms, advanced by tick()): HW_CFG.LRST / SRST and
 * PM_CTRL.PHY_RST read back 1 until the first tick >= 1 ms later; an
 * EEPROM command keeps EPC_BUSY for 1 ms; MII_BUSY clears immediately
 * (ctl "phy_busy_stuck" keeps it set forever).  The cable starts IN;
 * autonegotiation completes AN_MS (default 300 ms, ctl "an_ms=N") after
 * power-on, a PHY reset, RESTART_AN, a power-down release or the cable
 * coming in; with ANENABLE clear a forced link comes up after 10 ms.
 * Before the first tick() the clock is 0; the first tick rebases every
 * pending deadline onto the harness clock.
 *
 * EEPROM (mac != NULL): a 512-byte 93C66 image, byte 0 = 0xA5 signature,
 * bytes 1..6 = MAC address (byte 1 = first octet), byte 7 FS polling
 * interval 0x01, byte 8 HS polling interval 0x04, rest 0xFF (GUESS for
 * 7.. ; descriptors are NOT taken from the EEPROM).  At power-on, LRST,
 * SRST, USB reset and E2P RELOAD, a 0xA5 signature loads ADDRH/ADDRL and
 * sets EPC_LOADED.  mac == NULL: no EEPROM, every command ends with
 * EPC_TIMEOUT after its busy time, ADDRH reads 0x0000FFFF and ADDRL
 * 0xFFFFFFFF.  Writes need EWEN first (as a 93Cxx does); without it they
 * are silently ignored.  A command written while EPC_BUSY: violation.
 *
 * TX (bulk OUT EP2).  The OUT data are a byte stream (a frame may span
 * transfers), except that a transfer ending with a short packet pads
 * the stream to the next DWORD (an integrator's decision, see
 * bulk_out).  Each segment:
 *   TX command A: 10:0 buffer size, 12 LAST_SEG, 13 FIRST_SEG,
 *                 20:16 data start offset (bytes skipped before the
 *                 buffer data; GUESS: field width, 17:16 may be all the
 *                 datasheet defines), other bits ignored;
 *   TX command B: 10:0 frame length (whole frame, no FCS), 12 disable
 *                 padding, 13 disable FCS, 14 TX checksum offload enable,
 *                 31:16 packet tag;
 *   offset bytes, buffer data, then padding so that (offset + size) is a
 *   multiple of 4 and the next command A is DWORD aligned.
 * Violations (frame dropped, INT_STS.TXE set): missing / unexpected
 * FIRST_SEG, command B differing between the segments of a frame, data
 * exceeding or (at LAST_SEG) not equal to the frame length, frame length
 * < 14 or > 1518.  A complete frame is transmitted only if TX_CFG.TX_ON
 * and MAC_CR.TXEN (else dropped: violation); with the link down it is
 * silently lost.  Frames < 60 bytes are zero padded to 60 unless command
 * B bit 12.  wire_tx gets the frame without FCS.  MAC_CR.LOOPBK sends the
 * frame to the receive path instead of the wire.  TX checksum offload
 * is NOT modelled (the frame is sent unchanged; logged once).
 *
 * RX.  wire_rx(): link down or MAC_CR.RXEN clear => rx_off; address
 * filter fails => rx_filtered; FIFO (20480 bytes, counting a 4-byte
 * status word plus the DWORD-rounded frame) full => rx_overflow and
 * INT_STS.RXDF.  Filter: PRMS passes everything; broadcast passes unless
 * MAC_CR.BCAST; other multicast passes if MCPAS, or if HPFILT (or HFILT)
 * and the hash bit is set; unicast passes on the perfect ADDRH/ADDRL
 * match (inverted by INVFILT), or with HFILT on the hash bit.  Hash: the
 * Ethernet CRC-32 of the 6 destination bytes, computed MSB-first
 * (bits fed LSB of each byte first, register shifted left, poly
 * 0x04C11DB7, init all ones, no final inversion); its upper 6 bits
 * [31:26] index the table: bit 5 of the index selects HASHH (1) or HASHL
 * (0), bits 4:0 the bit in it.  wire_rx frames are 14..1518 bytes
 * without FCS; shorter frames are zero padded to 60 (as a sender would).
 *   RX status word: 30 FF (never set), 29:16 FL frame length INCLUDING
 *   the 4-byte FCS (and the 2 COE bytes), 15 ES error summary, 13 BF
 *   broadcast, 12 LE (never set), 11 RF runt, 10 MF multicast (group
 *   address other than broadcast), 7 TL too long, 6 CS, 5 FT (type/length
 *   field >= 0x0600), 4 RW, 3 ME, 2 DB, 1 CE CRC error.
 *   With COE_CR.RX_COE_EN a 2-byte checksum (16-bit one's complement sum
 *   of the bytes after the 14-byte header, big-endian words, stored
 *   little-endian) follows the FCS (GUESS: layout not verified).
 * Bulk IN EP1: a "burst" is built from the FIFO; each frame occupies
 *   [status word][RXDOFF (HW_CFG 10:9) pad bytes][FL bytes][pad to DWORD]
 *   i.e. the padding is AFTER the status word, before the frame, and the
 *   next status word starts DWORD aligned counting from the burst start;
 *   the last frame is padded too (the FIFO is DWORD organised).  GUESS
 *   on the position of the RXDOFF bytes (the datasheet figure as
 *   remembered).  HW_CFG.MEF clear: one frame per burst.  MEF set: frames
 *   are packed while the burst fits in min(host transfer length,
 *   BURST_CAP * 512 when HW_CFG.BCE and BURST_CAP != 0); the first frame
 *   always goes.  With BCE set and the host's transfer shorter than
 *   BURST_CAP*512 the real chip would overrun the host buffer: violation
 *   (logged once), the model still honours the host length.  A frame
 *   larger than the host transfer is delivered over several transfers
 *   (violation).  FIFO empty: a zero-length packet if HW_CFG.BIR is 0,
 *   NAK if BIR is 1.  BULK_IN_DLY is not modelled (bursts never wait).
 *
 * INTERRUPT EP3: when (INT_STS & INT_EP_CTL & 0x000FFFFF) != 0 a 4-byte
 * little-endian snapshot of INT_STS is returned (it is NOT cleared by
 * the read: the driver writes INT_STS); NAK otherwise.
 *
 * RESETS: USB bus reset = unconfigured, halts cleared, plus a lite reset
 * of the Ethernet function (GUESS: the real chip's behaviour behind its
 * hub is not documented in what was available).  LRST resets every
 * system and MAC CSR, flushes the FIFOs and reloads the EEPROM; the PHY
 * is not reset.  SRST does the same and resets the PHY.  PHY_RST / BMCR
 * RESET reset the PHY registers and restart autonegotiation.
 *
 * CTL COMMANDS (ops->ctl):
 *  help              list them
 *  stall_in / stall_out / stall_int  halt EP1 / EP2 / EP3 until
 *                    CLEAR_FEATURE(ENDPOINT_HALT)
 *  rx_error          the next received frame gets ES + CE and a bad FCS
 *  phy_busy_stuck    MII_BUSY never clears (MII timeout paths);
 *  phy_busy_ok       undo it (clears a stuck busy bit, no op performed)
 *  e2p_timeout       the next EEPROM command ends with EPC_TIMEOUT
 *  an_ms=N           autonegotiation time in ms (default 300)
 *  partner=10h|10f|100h|100f|none  link partner abilities (default all
 *                    four + pause; "none" = AN fails, link stays down)
 *  dump              print the main registers on stderr
 *
 * SIMPLIFICATIONS: no statistics counters, no wake-on-LAN, GPIO, LEDs,
 * flow control or VLAN tag handling, no BULK_IN_DLY, no TX checksum
 * offload, PHY loopback/isolate stored only, half duplex collisions are
 * not modelled, frames with FCS errors only via ctl rx_error.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "usbdev.h"

#define TAG "[lan9512]"

/* system CSRs */
#define ID_REV		0x00
#define INT_STS		0x08
#define TX_CFG		0x10
#define HW_CFG		0x14
#define RX_FIFO_INF	0x18
#define TX_FIFO_INF	0x1C
#define PM_CTRL		0x20
#define LED_GPIO_CFG	0x24
#define GPIO_CFG	0x28
#define AFC_CFG		0x2C
#define E2P_CMD		0x30
#define E2P_DATA	0x34
#define BURST_CAP	0x38
#define GPIO_WAKE	0x40
#define INT_EP_CTL	0x68
#define BULK_IN_DLY	0x6C
/* MAC CSRs */
#define MAC_CR		0x100
#define ADDRH		0x104
#define ADDRL		0x108
#define HASHH		0x10C
#define HASHL		0x110
#define MII_ACCESS	0x114
#define MII_DATA	0x118
#define FLOW		0x11C
#define VLAN1		0x120
#define VLAN2		0x124
#define WUFF		0x128
#define WUCSR		0x12C
#define COE_CR		0x130

#define ID_REV_VALUE	0xEC000002u

#define INT_TX_STOP	(1u << 17)
#define INT_RX_STOP	(1u << 16)
#define INT_PHY		(1u << 15)
#define INT_TXE		(1u << 14)
#define INT_RXDF	(1u << 11)
#define INT_W1C_MASK	0x0003FFFFu
#define INT_EP_MASK	0x000FFFFFu

#define TX_CFG_ON	(1u << 2)
#define TX_CFG_STOP	(1u << 1)
#define TX_CFG_DUMP	(1u << 0)

#define HW_BIR		(1u << 12)
#define HW_RXDOFF_SH	9
#define HW_MEF		(1u << 5)
#define HW_LRST		(1u << 3)
#define HW_BCE		(1u << 1)
#define HW_SRST		(1u << 0)
#define HW_MASK		0x1FFFu

#define PM_DEV_RDY	(1u << 7)
#define PM_PHY_RST	(1u << 4)

#define E2P_BUSY	(1u << 31)
#define E2P_CMD_SH	28
#define E2P_TIMEOUT	(1u << 10)
#define E2P_LOADED	(1u << 9)
#define E2P_ADDR_MASK	0x1FFu

#define MAC_LOOPBK	(1u << 21)
#define MAC_MCPAS	(1u << 19)
#define MAC_PRMS	(1u << 18)
#define MAC_INVFILT	(1u << 17)
#define MAC_HFILT	(1u << 15)
#define MAC_HPFILT	(1u << 13)
#define MAC_BCAST	(1u << 11)
#define MAC_TXEN	(1u << 3)
#define MAC_RXEN	(1u << 2)

#define MII_WRITE	(1u << 1)
#define MII_BUSY	(1u << 0)

#define COE_RX_EN	(1u << 0)
#define COE_TX_EN	(1u << 16)

#define TXA_FIRST	(1u << 13)
#define TXA_LAST	(1u << 12)
#define TXB_NOPAD	(1u << 12)
#define TXB_CSUM	(1u << 14)

#define RXS_FL_SH	16
#define RXS_ES		(1u << 15)
#define RXS_BF		(1u << 13)
#define RXS_MF		(1u << 10)
#define RXS_FT		(1u << 5)
#define RXS_CE		(1u << 1)

#define PHY_ADDR	1
#define BMCR_RESET	0x8000
#define BMCR_SPEED100	0x2000
#define BMCR_ANENABLE	0x1000
#define BMCR_PDOWN	0x0800
#define BMCR_ANRESTART	0x0200
#define BMCR_FDX	0x0100
#define BMSR_BASE	0x7809
#define BMSR_ANDONE	0x0020
#define BMSR_LINK	0x0004
#define PHY_SRC_ENERGYON 0x80
#define PHY_SRC_ANCOMP	0x40
#define PHY_SRC_LINKDOWN 0x10

#define RX_FIFO_SIZE	20480
#define TX_FIFO_FREE	(12 * 1024)	/* reported TXFREE */
#define BURST_BUF	32768
#define TXS_BUF		8192
#define EEPROM_SIZE	512
#define AN_MS_DEFAULT	300
#define FORCED_MS	10

enum {
	V_REQ_LEN, V_REQ_ALIGN, V_NOT_CONFIGURED, V_TX_DISABLED, V_TX_FIRST,
	V_TX_NOFIRST, V_TX_CMDB, V_TX_OVERRUN, V_TX_LENGTH, V_TX_SIZE,
	V_E2P_BUSY, V_MII_BUSY, V_MII_NOBUSY, V_BURST_CAP, V_IN_SHORT,
	V_INT_SHORT, V_E2P_ADDR, V_NKINDS
};

struct rxent {
	struct rxent *next;
	uint32_t sts;
	int len;		/* FL: bytes incl. FCS (and COE) */
	uint8_t data[];
};

struct smsc {
	model_usbdev_t dev;
	uint64_t now;
	int ticked, trace;
	/* USB */
	int config, halt_in, halt_out, halt_int, rwake;
	/* EEPROM */
	int has_eeprom, e2p_wen, e2p_force_timeout;
	uint8_t eeprom[EEPROM_SIZE];
	uint64_t e2p_done;
	/* CSRs */
	uint32_t int_sts, tx_cfg, hw_cfg, pm_ctrl, led_gpio_cfg, gpio_cfg,
		 afc_cfg, e2p_cmd, e2p_data, burst_cap, gpio_wake, int_ep_ctl,
		 bulk_in_dly;
	uint32_t mac_cr, addrh, addrl, hashh, hashl, mii_access, mii_data,
		 flow, vlan1, vlan2, wucsr, coe_cr, wuff[8];
	int wuff_idx;
	uint64_t lrst_done, phyrst_done;
	/* PHY */
	uint16_t phy[32];	/* storage for the plain registers */
	uint16_t bmcr, anar, src, mask, partner;
	int cable, link, an_done, latched_down, an_ms, mii_stuck;
	uint64_t an_at;
	/* RX */
	struct rxent *rx_head, *rx_tail;
	int rx_used, rx_error_next;
	uint8_t *burst;
	int burst_len, burst_pos;
	/* TX */
	uint8_t *txs;
	int txs_len;
	uint8_t txframe[2048];
	int tx_inframe, txframe_len;
	uint32_t tx_cmdb;
	/* unknown registers */
	struct { uint16_t addr; uint32_t val; } unk[64];
	int nunk;
	uint32_t vseen;
	int csum_logged;
};

static struct smsc *S(model_usbdev_t *d) { return (struct smsc *)d->priv; }

static void viol(struct smsc *s, int kind, const char *fmt, ...)
	__attribute__((format(printf, 3, 4)));
static void viol(struct smsc *s, int kind, const char *fmt, ...)
{
	va_list ap;

	s->dev.violations++;
	if (s->vseen & (1u << kind))
		return;
	s->vseen |= 1u << kind;
	va_start(ap, fmt);
	fprintf(stderr, TAG " VIOLATION: ");
	vfprintf(stderr, fmt, ap);
	fprintf(stderr, "\n");
	va_end(ap);
}

static void trace(struct smsc *s, const char *fmt, ...)
	__attribute__((format(printf, 2, 3)));
static void trace(struct smsc *s, const char *fmt, ...)
{
	va_list ap;

	if (!s->trace)
		return;
	va_start(ap, fmt);
	fprintf(stderr, TAG " ");
	vfprintf(stderr, fmt, ap);
	fprintf(stderr, "\n");
	va_end(ap);
}

/* ---------------------------------------------------------------- CRC */

static uint32_t crc32_le(const uint8_t *p, int n)
{
	uint32_t c = 0xFFFFFFFFu;

	while (n-- > 0) {
		c ^= *p++;
		for (int i = 0; i < 8; i++)
			c = (c >> 1) ^ ((c & 1) ? 0xEDB88320u : 0);
	}
	return ~c;
}

static int hash_index(const uint8_t *a)
{
	uint32_t c = 0xFFFFFFFFu;

	for (int i = 0; i < 6; i++) {
		uint8_t b = a[i];
		for (int j = 0; j < 8; j++, b >>= 1) {
			uint32_t msb = c >> 31;
			c <<= 1;
			if (msb ^ (b & 1))
				c ^= 0x04C11DB7u;
		}
	}
	return (int)(c >> 26);
}

/* ---------------------------------------------------------------- PHY */

static void phy_int_update(struct smsc *s)
{
	if (s->src & s->mask & 0xFE)
		s->int_sts |= INT_PHY;
}

static void link_lost(struct smsc *s)
{
	if (s->link) {
		s->link = 0;
		s->latched_down = 1;
		s->src |= PHY_SRC_LINKDOWN;
	}
	s->an_done = 0;
}

static void start_an(struct smsc *s)
{
	link_lost(s);
	s->an_at = 0;
	if (!s->cable || (s->bmcr & BMCR_PDOWN))
		return;
	s->an_at = s->now + ((s->bmcr & BMCR_ANENABLE) ?
			     (uint64_t)s->an_ms : FORCED_MS);
	if (s->an_at == 0)
		s->an_at = 1;
	phy_int_update(s);
}

static void phy_reset(struct smsc *s)
{
	memset(s->phy, 0, sizeof s->phy);
	s->phy[17] = 0;
	s->phy[18] = 0x00E0 | PHY_ADDR;
	s->bmcr = BMCR_SPEED100 | BMCR_ANENABLE;
	s->anar = 0x01E1;
	s->src = 0;
	s->mask = 0;
	link_lost(s);
	s->src = 0;		/* reset clears the sources ... */
	if (s->cable)
		s->src |= PHY_SRC_ENERGYON;	/* ... energy is seen again */
	start_an(s);
}

/* resolved speed indication (reg 31 bits 4:2) or 0 */
static int phy_speed(struct smsc *s)
{
	if (!s->link)
		return 0;
	if (s->bmcr & BMCR_ANENABLE) {
		uint16_t c = s->anar & s->partner & 0x01E0;
		if (c & 0x100) return 6;
		if (c & 0x080) return 2;
		if (c & 0x040) return 5;
		if (c & 0x020) return 1;
		return 0;
	}
	return ((s->bmcr & BMCR_SPEED100) ? 2 : 1) |
	       ((s->bmcr & BMCR_FDX) ? 4 : 0);
}

static uint16_t phy_read(struct smsc *s, int reg)
{
	uint16_t v;
	int an = (s->bmcr & BMCR_ANENABLE) != 0;

	switch (reg) {
	case 0: return s->bmcr;
	case 1:
		v = BMSR_BASE;
		if (an && s->an_done)
			v |= BMSR_ANDONE;
		if (s->link && !s->latched_down)
			v |= BMSR_LINK;
		s->latched_down = 0;
		return v;
	case 2: return 0x0007;
	case 3: return 0xC0C3;
	case 4: return s->anar;
	case 5: return (an && s->an_done) ? s->partner : 0;
	case 6: return (an && s->an_done) ? 1 : 0;
	case 17: return (uint16_t)((s->phy[17] & ~2u) | (s->cable ? 2 : 0));
	case 29:
		v = s->src;
		s->src = 0;
		return v;
	case 30: return s->mask;
	case 31:
		return (uint16_t)(((an && s->an_done) ? 0x1000 : 0) |
				  (phy_speed(s) << 2));
	default: return s->phy[reg];
	}
}

static void phy_write(struct smsc *s, int reg, uint16_t v)
{
	switch (reg) {
	case 0: {
		uint16_t old = s->bmcr;
		if (v & BMCR_RESET) {
			phy_reset(s);
			return;
		}
		s->bmcr = v & (uint16_t)~(BMCR_RESET | BMCR_ANRESTART);
		if ((v & BMCR_ANRESTART) ||
		    ((old ^ s->bmcr) & (BMCR_PDOWN | BMCR_ANENABLE)) ||
		    (!(s->bmcr & BMCR_ANENABLE) &&
		     ((old ^ s->bmcr) & (BMCR_SPEED100 | BMCR_FDX))))
			start_an(s);
		return;
	}
	case 1: case 2: case 3: case 5: case 6: case 29:
		return;		/* read only */
	case 4: s->anar = (v & 0x2DE0) | 0x0001; return;
	case 30: s->mask = v & 0xFE; phy_int_update(s); return;
	default: s->phy[reg] = v; return;
	}
}

/* --------------------------------------------------------------- EEPROM */

static void e2p_load(struct smsc *s)
{
	if (s->has_eeprom && s->eeprom[0] == 0xA5) {
		const uint8_t *m = s->eeprom + 1;
		s->addrl = m[0] | m[1] << 8 | m[2] << 16 | (uint32_t)m[3] << 24;
		s->addrh = m[4] | m[5] << 8;
		s->e2p_cmd |= E2P_LOADED;
	}
}

static void e2p_complete(struct smsc *s)
{
	int cmd = (s->e2p_cmd >> E2P_CMD_SH) & 7;
	int a = s->e2p_cmd & E2P_ADDR_MASK;

	s->e2p_cmd &= ~E2P_BUSY;
	s->e2p_done = 0;
	if (!s->has_eeprom || s->e2p_force_timeout) {
		s->e2p_force_timeout = 0;
		s->e2p_cmd |= E2P_TIMEOUT;
		trace(s, "EEPROM command %d timed out", cmd);
		return;
	}
	switch (cmd) {
	case 0: s->e2p_data = s->eeprom[a]; break;
	case 1: s->e2p_wen = 0; break;
	case 2: s->e2p_wen = 1; break;
	case 3: if (s->e2p_wen) s->eeprom[a] = (uint8_t)s->e2p_data; break;
	case 4:
		if (s->e2p_wen)
			memset(s->eeprom, (uint8_t)s->e2p_data, EEPROM_SIZE);
		break;
	case 5: if (s->e2p_wen) s->eeprom[a] = 0xFF; break;
	case 6: if (s->e2p_wen) memset(s->eeprom, 0xFF, EEPROM_SIZE); break;
	case 7: e2p_load(s); break;
	}
}

/* ------------------------------------------------------------- resets */

static void rx_flush(struct smsc *s)
{
	struct rxent *e, *n;

	for (e = s->rx_head; e; e = n) {
		n = e->next;
		free(e);
	}
	s->rx_head = s->rx_tail = NULL;
	s->rx_used = 0;
	s->burst_len = s->burst_pos = 0;
}

static void tx_flush(struct smsc *s)
{
	s->txs_len = 0;
	s->tx_inframe = 0;
	s->txframe_len = 0;
}

static void csr_defaults(struct smsc *s)
{
	s->int_sts = 0;
	s->tx_cfg = 0;
	s->hw_cfg = 0;
	s->pm_ctrl = 0;
	s->led_gpio_cfg = 0;
	s->gpio_cfg = 0;
	s->afc_cfg = 0;
	s->e2p_cmd = 0;
	s->e2p_data = 0;
	s->e2p_done = 0;
	s->burst_cap = 0;
	s->gpio_wake = 0;
	s->int_ep_ctl = 0;
	s->bulk_in_dly = 0x800;
	s->mac_cr = 0;
	s->addrh = 0x0000FFFF;
	s->addrl = 0xFFFFFFFF;
	s->hashh = s->hashl = 0;
	s->mii_access = s->mii_data = 0;
	s->flow = s->vlan1 = s->vlan2 = s->wucsr = s->coe_cr = 0;
	memset(s->wuff, 0, sizeof s->wuff);
	s->wuff_idx = 0;
	s->lrst_done = s->phyrst_done = 0;
	rx_flush(s);
	tx_flush(s);
	e2p_load(s);
	phy_int_update(s);
}

static void lite_reset(struct smsc *s)
{
	csr_defaults(s);
}

/* ------------------------------------------------------------- CSRs */

static uint32_t *unk_slot(struct smsc *s, uint16_t a, int create)
{
	for (int i = 0; i < s->nunk; i++)
		if (s->unk[i].addr == a)
			return &s->unk[i].val;
	if (!create && s->nunk >= 64)
		return NULL;
	if (s->nunk >= 64)
		return &s->unk[63].val;	/* table full: share the last */
	trace(s, "unknown CSR 0x%03x accessed", a);
	s->unk[s->nunk].addr = a;
	s->unk[s->nunk].val = 0;
	return &s->unk[s->nunk++].val;
}

static uint32_t csr_read(struct smsc *s, uint16_t a)
{
	uint32_t *p;

	switch (a) {
	case ID_REV: return ID_REV_VALUE;
	case INT_STS: return s->int_sts;
	case TX_CFG: return s->tx_cfg;
	case HW_CFG: return s->hw_cfg;
	case RX_FIFO_INF: return (uint32_t)s->rx_used & 0xFFFF;
	case TX_FIFO_INF: return TX_FIFO_FREE;
	case PM_CTRL:
		return (s->pm_ctrl & ~PM_DEV_RDY) |
		       ((s->hw_cfg & (HW_LRST | HW_SRST)) ? 0 : PM_DEV_RDY);
	case LED_GPIO_CFG: return s->led_gpio_cfg;
	case GPIO_CFG: return s->gpio_cfg;
	case AFC_CFG: return s->afc_cfg;
	case E2P_CMD: return s->e2p_cmd;
	case E2P_DATA: return s->e2p_data;
	case BURST_CAP: return s->burst_cap;
	case GPIO_WAKE: return s->gpio_wake;
	case INT_EP_CTL: return s->int_ep_ctl;
	case BULK_IN_DLY: return s->bulk_in_dly;
	case MAC_CR: return s->mac_cr;
	case ADDRH: return s->addrh;
	case ADDRL: return s->addrl;
	case HASHH: return s->hashh;
	case HASHL: return s->hashl;
	case MII_ACCESS: return s->mii_access;
	case MII_DATA: return s->mii_data;
	case FLOW: return s->flow;
	case VLAN1: return s->vlan1;
	case VLAN2: return s->vlan2;
	case WUFF: return s->wuff[s->wuff_idx];
	case WUCSR: return s->wucsr;
	case COE_CR: return s->coe_cr;
	}
	p = unk_slot(s, a, 1);
	return p ? *p : 0;
}

static void mii_start(struct smsc *s, uint32_t v)
{
	int pa = (v >> 11) & 0x1F, reg = (v >> 6) & 0x1F;

	if (s->mii_access & MII_BUSY) {
		viol(s, V_MII_BUSY, "MII_ACCESS written while MII_BUSY");
		return;
	}
	s->mii_access = v & 0xFFFF;
	if (!(v & MII_BUSY)) {
		viol(s, V_MII_NOBUSY, "MII_ACCESS written without MII_BUSY");
		return;
	}
	if (s->mii_stuck) {
		trace(s, "MII op stuck busy (ctl)");
		return;
	}
	if (v & MII_WRITE) {
		if (pa == PHY_ADDR)
			phy_write(s, reg, (uint16_t)s->mii_data);
	} else {
		s->mii_data = pa == PHY_ADDR ? phy_read(s, reg) : 0xFFFF;
	}
	s->mii_access &= ~MII_BUSY;
}

static void csr_write(struct smsc *s, uint16_t a, uint32_t v)
{
	uint32_t *p;

	switch (a) {
	case ID_REV: case RX_FIFO_INF: case TX_FIFO_INF:
		trace(s, "write 0x%08x to read-only CSR 0x%03x ignored", v, a);
		return;
	case INT_STS:
		s->int_sts &= ~(v & INT_W1C_MASK);
		phy_int_update(s);
		return;
	case TX_CFG:
		if (v & TX_CFG_DUMP)
			tx_flush(s);
		if (v & TX_CFG_STOP) {
			s->tx_cfg = 0;
			s->int_sts |= INT_TX_STOP;
			return;
		}
		s->tx_cfg = v & TX_CFG_ON;
		return;
	case HW_CFG:
		if (v & (HW_LRST | HW_SRST)) {
			int srst = (v & HW_SRST) != 0;
			lite_reset(s);
			if (srst)
				phy_reset(s);
			s->hw_cfg = srst ? HW_SRST : HW_LRST;
			s->lrst_done = s->now + 1;
			return;
		}
		s->hw_cfg = v & HW_MASK;
		return;
	case PM_CTRL:
		s->pm_ctrl = v & ~(PM_DEV_RDY | PM_PHY_RST);
		if (v & PM_PHY_RST) {
			phy_reset(s);
			s->pm_ctrl |= PM_PHY_RST;
			s->phyrst_done = s->now + 1;
		}
		return;
	case LED_GPIO_CFG: s->led_gpio_cfg = v; return;
	case GPIO_CFG: s->gpio_cfg = v; return;
	case AFC_CFG: s->afc_cfg = v; return;
	case E2P_CMD:
		if (s->e2p_cmd & E2P_BUSY) {
			viol(s, V_E2P_BUSY, "E2P_CMD written while EPC_BUSY");
			return;
		}
		s->e2p_cmd &= ~(v & (E2P_TIMEOUT | E2P_LOADED));
		s->e2p_cmd = (s->e2p_cmd & (E2P_TIMEOUT | E2P_LOADED)) |
			     (v & (0x70000000u | E2P_ADDR_MASK));
		if (v & E2P_BUSY) {
			s->e2p_cmd |= E2P_BUSY;
			s->e2p_done = s->now + 1;
		}
		return;
	case E2P_DATA:
		if (s->e2p_cmd & E2P_BUSY)
			viol(s, V_E2P_BUSY, "E2P_DATA written while EPC_BUSY");
		s->e2p_data = v & 0xFF;
		return;
	case BURST_CAP: s->burst_cap = v & 0xFF; return;
	case GPIO_WAKE: s->gpio_wake = v; return;
	case INT_EP_CTL: s->int_ep_ctl = v; return;
	case BULK_IN_DLY: s->bulk_in_dly = v & 0xFFFF; return;
	case MAC_CR:
		if ((s->mac_cr & MAC_RXEN) && !(v & MAC_RXEN))
			s->int_sts |= INT_RX_STOP;
		s->mac_cr = v;
		return;
	case ADDRH: s->addrh = v & 0xFFFF; return;
	case ADDRL: s->addrl = v; return;
	case HASHH: s->hashh = v; return;
	case HASHL: s->hashl = v; return;
	case MII_ACCESS: mii_start(s, v); return;
	case MII_DATA:
		if (s->mii_access & MII_BUSY)
			viol(s, V_MII_BUSY, "MII_DATA written while MII_BUSY");
		s->mii_data = v & 0xFFFF;
		return;
	case FLOW: s->flow = v; return;
	case VLAN1: s->vlan1 = v; return;
	case VLAN2: s->vlan2 = v; return;
	case WUFF:
		s->wuff[s->wuff_idx] = v;
		s->wuff_idx = (s->wuff_idx + 1) & 7;
		return;
	case WUCSR: s->wucsr = v; return;
	case COE_CR: s->coe_cr = v & (COE_TX_EN | 3u); return;
	}
	p = unk_slot(s, a, 1);
	if (p)
		*p = v;
}

/* ------------------------------------------------------------------ RX */

static int rx_pass_filter(struct smsc *s, const uint8_t *dst)
{
	static const uint8_t bc[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	uint32_t cr = s->mac_cr;
	int h;

	if (cr & MAC_PRMS)
		return 1;
	if (!memcmp(dst, bc, 6))
		return !(cr & MAC_BCAST);
	h = hash_index(dst);
	h = (int)((((h & 0x20) ? s->hashh : s->hashl) >> (h & 0x1F)) & 1);
	if (dst[0] & 1) {
		if (cr & MAC_MCPAS)
			return 1;
		if (cr & (MAC_HPFILT | MAC_HFILT))
			return h;
		return 0;
	}
	if (cr & MAC_HFILT)
		return h;
	{
		uint8_t me[6] = {
			(uint8_t)s->addrl, (uint8_t)(s->addrl >> 8),
			(uint8_t)(s->addrl >> 16), (uint8_t)(s->addrl >> 24),
			(uint8_t)s->addrh, (uint8_t)(s->addrh >> 8) };
		int m = !memcmp(dst, me, 6);
		return (cr & MAC_INVFILT) ? !m : m;
	}
}

static int rx_frame(struct smsc *s, const uint8_t *frame, int len)
{
	static const uint8_t bc[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	struct rxent *e;
	int plen, fl, unit, coe;
	uint32_t crc, sts;

	if (len < 14 || len > 1518) {
		trace(s, "wire_rx: bad frame length %d dropped", len);
		return -1;
	}
	if (!s->link || !(s->mac_cr & MAC_RXEN)) {
		s->dev.rx_off++;
		return -1;
	}
	if (!rx_pass_filter(s, frame)) {
		s->dev.rx_filtered++;
		return -1;
	}
	plen = len < 60 ? 60 : len;
	coe = (s->coe_cr & COE_RX_EN) != 0;
	fl = plen + 4 + (coe ? 2 : 0);
	unit = 4 + ((fl + 3) & ~3);
	if (s->rx_used + unit > RX_FIFO_SIZE) {
		s->dev.rx_overflow++;
		s->int_sts |= INT_RXDF;
		return -1;
	}
	e = calloc(1, sizeof *e + (size_t)fl);
	if (!e)
		return -1;
	memcpy(e->data, frame, (size_t)len);
	crc = crc32_le(e->data, plen);
	sts = (uint32_t)fl << RXS_FL_SH;
	if (s->rx_error_next) {
		s->rx_error_next = 0;
		crc ^= 0xFFFFFFFFu;
		sts |= RXS_ES | RXS_CE;
	}
	e->data[plen] = (uint8_t)crc;
	e->data[plen + 1] = (uint8_t)(crc >> 8);
	e->data[plen + 2] = (uint8_t)(crc >> 16);
	e->data[plen + 3] = (uint8_t)(crc >> 24);
	if (coe) {
		uint32_t sum = 0;
		for (int i = 14; i < plen; i += 2)
			sum += (uint32_t)(e->data[i] << 8) |
			       (i + 1 < plen ? e->data[i + 1] : 0);
		while (sum >> 16)
			sum = (sum & 0xFFFF) + (sum >> 16);
		e->data[plen + 4] = (uint8_t)sum;
		e->data[plen + 5] = (uint8_t)(sum >> 8);
	}
	if (!memcmp(frame, bc, 6))
		sts |= RXS_BF;
	else if (frame[0] & 1)
		sts |= RXS_MF;
	if (((frame[12] << 8) | frame[13]) >= 0x0600)
		sts |= RXS_FT;
	e->sts = sts;
	e->len = fl;
	if (s->rx_tail)
		s->rx_tail->next = e;
	else
		s->rx_head = e;
	s->rx_tail = e;
	s->rx_used += unit;
	s->dev.rx_frames++;
	return 0;
}

static int bulk_in(struct smsc *s, uint8_t *data, int max)
{
	int n, rxdoff, lim, first = 1;

	if (s->burst_pos < s->burst_len) {
		n = s->burst_len - s->burst_pos;
		if (n > max)
			n = max;
		memcpy(data, s->burst + s->burst_pos, (size_t)n);
		s->burst_pos += n;
		return n;
	}
	s->burst_len = s->burst_pos = 0;
	if (!s->rx_head)
		return (s->hw_cfg & HW_BIR) ? MODEL_USBDEV_NAK : 0;
	rxdoff = (int)((s->hw_cfg >> HW_RXDOFF_SH) & 3);
	lim = max;
	if ((s->hw_cfg & HW_BCE) && s->burst_cap) {
		int cap = (int)s->burst_cap * 512;
		if ((s->hw_cfg & HW_MEF) && max < cap)
			viol(s, V_BURST_CAP, "bulk IN transfer of %d bytes "
			     "shorter than BURST_CAP (%d bytes)", max, cap);
		if (cap < lim)
			lim = cap;
	}
	if (lim > BURST_BUF)
		lim = BURST_BUF;
	while (s->rx_head) {
		struct rxent *e = s->rx_head;
		int unit = 4 + ((rxdoff + e->len + 3) & ~3);
		uint8_t *p;

		if (!first && s->burst_len + unit > lim)
			break;
		if (first && unit > max)
			viol(s, V_IN_SHORT, "bulk IN transfer of %d bytes "
			     "shorter than one frame (%d)", max, unit);
		p = s->burst + s->burst_len;
		memset(p, 0, (size_t)unit);
		p[0] = (uint8_t)e->sts;
		p[1] = (uint8_t)(e->sts >> 8);
		p[2] = (uint8_t)(e->sts >> 16);
		p[3] = (uint8_t)(e->sts >> 24);
		memcpy(p + 4 + rxdoff, e->data, (size_t)e->len);
		s->burst_len += unit;
		s->rx_used -= 4 + ((e->len + 3) & ~3);
		s->rx_head = e->next;
		if (!s->rx_head)
			s->rx_tail = NULL;
		free(e);
		first = 0;
		if (!(s->hw_cfg & HW_MEF))
			break;
	}
	return bulk_in(s, data, max);
}

/* ------------------------------------------------------------------ TX */

static void tx_send(struct smsc *s, const uint8_t *f, int len, uint32_t b)
{
	uint8_t buf[1518];

	if (!(s->tx_cfg & TX_CFG_ON) || !(s->mac_cr & MAC_TXEN)) {
		viol(s, V_TX_DISABLED, "frame sent while TX_CFG.TX_ON or "
		     "MAC_CR.TXEN is clear (dropped)");
		return;
	}
	if ((b & TXB_CSUM) && !s->csum_logged) {
		s->csum_logged = 1;
		fprintf(stderr, TAG " note: TX checksum offload requested, "
			"not modelled (frame sent unchanged)\n");
	}
	memcpy(buf, f, (size_t)len);
	if (len < 60 && !(b & TXB_NOPAD)) {
		memset(buf + len, 0, (size_t)(60 - len));
		len = 60;
	}
	if (s->mac_cr & MAC_LOOPBK) {
		rx_frame(s, buf, len);
		return;
	}
	if (!s->link) {
		trace(s, "TX with link down: frame lost");
		return;
	}
	s->dev.tx_frames++;
	if (s->dev.wire_tx)
		s->dev.wire_tx(s->dev.wire_ctx, buf, len);
}

static void tx_error(struct smsc *s)
{
	s->int_sts |= INT_TXE;
	s->tx_inframe = 0;
	s->txframe_len = 0;
}

/* consume whole segments from the stream buffer */
static void tx_parse(struct smsc *s)
{
	int pos = 0;

	for (;;) {
		uint32_t a, b;
		int size, off, flen, need;
		const uint8_t *p = s->txs + pos;

		if (s->txs_len - pos < 8)
			break;
		a = p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
		b = p[4] | p[5] << 8 | p[6] << 16 | (uint32_t)p[7] << 24;
		size = (int)(a & 0x7FF);
		off = (int)((a >> 16) & 0x1F);
		need = 8 + ((off + size + 3) & ~3);
		if (s->txs_len - pos < need)
			break;
		pos += need;
		flen = (int)(b & 0x7FF);
		if (a & TXA_FIRST) {
			if (s->tx_inframe) {
				viol(s, V_TX_FIRST, "TX FIRST_SEG inside an "
				     "unfinished frame");
				tx_error(s);
			}
			if (flen < 14 || flen > 1518) {
				viol(s, V_TX_LENGTH, "TX command B frame "
				     "length %d", flen);
				tx_error(s);
				continue;
			}
			s->tx_inframe = 1;
			s->txframe_len = 0;
			s->tx_cmdb = b;
		} else if (!s->tx_inframe) {
			viol(s, V_TX_NOFIRST, "TX segment without FIRST_SEG "
			     "(cmd A 0x%08x)", a);
			tx_error(s);
			continue;
		} else if (b != s->tx_cmdb) {
			viol(s, V_TX_CMDB, "TX command B differs between "
			     "segments (0x%08x vs 0x%08x)", b, s->tx_cmdb);
			tx_error(s);
			continue;
		}
		if (size == 0)
			viol(s, V_TX_SIZE, "TX command A buffer size 0");
		if (s->txframe_len + size > (int)(s->tx_cmdb & 0x7FF)) {
			viol(s, V_TX_OVERRUN, "TX buffers exceed the frame "
			     "length %d", (int)(s->tx_cmdb & 0x7FF));
			tx_error(s);
			continue;
		}
		memcpy(s->txframe + s->txframe_len, p + 8 + off, (size_t)size);
		s->txframe_len += size;
		if (a & TXA_LAST) {
			s->tx_inframe = 0;
			if (s->txframe_len != (int)(s->tx_cmdb & 0x7FF)) {
				viol(s, V_TX_LENGTH, "TX LAST_SEG with %d of "
				     "%d bytes", s->txframe_len,
				     (int)(s->tx_cmdb & 0x7FF));
				tx_error(s);
				continue;
			}
			tx_send(s, s->txframe, s->txframe_len, s->tx_cmdb);
		}
	}
	if (pos) {
		memmove(s->txs, s->txs + pos, (size_t)(s->txs_len - pos));
		s->txs_len -= pos;
	}
}

static void bulk_out(struct smsc *s, const uint8_t *data, int len)
{
	int whole = len;

	while (len > 0) {
		int n = TXS_BUF - s->txs_len;
		if (n > len)
			n = len;
		memcpy(s->txs + s->txs_len, data, (size_t)n);
		s->txs_len += n;
		data += n;
		len -= n;
		tx_parse(s);
	}
	/*
	 * INTEGRATOR'S DECISION (not from a datasheet, which this model's
	 * author could not reach): a transfer that ends with a short packet
	 * ends the DWORD stream, i.e. the bytes up to the next DWORD
	 * boundary are implied padding.  The public Linux and BSD drivers
	 * send each frame in its own transfer with no padding after it, and
	 * they work on real chips, so the chip cannot require explicit
	 * padding there.
	 */
	if (whole % 512 != 0 && s->txs_len % 4 != 0 &&
	    s->txs_len + 3 < TXS_BUF) {
		int pad = 4 - s->txs_len % 4;

		memset(s->txs + s->txs_len, 0, (size_t)pad);
		s->txs_len += pad;
		tx_parse(s);
	}
}

/* ---------------------------------------------------------- descriptors */

static const uint8_t dev_desc_tmpl[18] = {
	18, 1, 0x00, 0x02, 0xff, 0x00, 0xff, 64,
	0x24, 0x04, 0x00, 0xec, 0x00, 0x02, 1, 2, 3, 1
};

static int config_desc(uint8_t *b, int other_speed)
{
	static const uint8_t c[39] = {
		9, 2, 39, 0, 1, 1, 0, 0xE0, 1,
		9, 4, 0, 0, 3, 0xff, 0x00, 0xff, 0,
		7, 5, 0x81, 2, 0x00, 0x02, 0,
		7, 5, 0x02, 2, 0x00, 0x02, 0,
		7, 5, 0x83, 3, 16, 0, 4,
	};
	memcpy(b, c, sizeof c);
	if (other_speed) {
		b[1] = 7;
		b[18 + 4] = 64; b[18 + 5] = 0;
		b[25 + 4] = 64; b[25 + 5] = 0;
		b[32 + 6] = 1;
	}
	return (int)sizeof c;
}

static int string_desc(struct smsc *s, int idx, uint8_t *b)
{
	char str[64];
	int n;

	if (idx == 0) {
		b[0] = 4; b[1] = 3; b[2] = 0x09; b[3] = 0x04;
		return 4;
	}
	if (idx == 1)
		snprintf(str, sizeof str, "SMSC");
	else if (idx == 2)
		snprintf(str, sizeof str, "LAN9512/LAN9514 Ethernet (model)");
	else if (idx == 3 && s->has_eeprom)
		snprintf(str, sizeof str, "%02X%02X%02X%02X%02X%02X",
			 s->eeprom[1], s->eeprom[2], s->eeprom[3],
			 s->eeprom[4], s->eeprom[5], s->eeprom[6]);
	else
		return MODEL_USBDEV_STALL;
	n = (int)strlen(str);
	b[0] = (uint8_t)(2 + 2 * n);
	b[1] = 3;
	for (int i = 0; i < n; i++) {
		b[2 + 2 * i] = (uint8_t)str[i];
		b[3 + 2 * i] = 0;
	}
	return 2 + 2 * n;
}

static int *ep_halt(struct smsc *s, int windex)
{
	switch (windex & 0xFF) {
	case 0x81: return &s->halt_in;
	case 0x02: return &s->halt_out;
	case 0x83: return &s->halt_int;
	}
	return NULL;
}

static int smsc_control(model_usbdev_t *d, const uint8_t setup[8], uint8_t *data)
{
	struct smsc *s = S(d);
	uint8_t rt = setup[0], rq = setup[1];
	int wv = setup[2] | setup[3] << 8, wi = setup[4] | setup[5] << 8;
	int wl = setup[6] | setup[7] << 8;
	uint8_t buf[256];
	int n, *h;

	if ((rt & 0x60) == 0x40) {		/* vendor */
		if (rq == 0xA0 && rt == 0x40) {
			uint32_t v;
			if (wl != 4) {
				viol(s, V_REQ_LEN, "Write Register wLength %d",
				     wl);
				return MODEL_USBDEV_STALL;
			}
			if (wi & 3) {
				viol(s, V_REQ_ALIGN, "register address 0x%x "
				     "unaligned", wi);
				return MODEL_USBDEV_STALL;
			}
			v = data[0] | data[1] << 8 | data[2] << 16 |
			    (uint32_t)data[3] << 24;
			csr_write(s, (uint16_t)wi, v);
			return 0;
		}
		if (rq == 0xA1 && rt == 0xC0) {
			uint32_t v;
			if (wl != 4) {
				viol(s, V_REQ_LEN, "Read Register wLength %d",
				     wl);
				return MODEL_USBDEV_STALL;
			}
			if (wi & 3) {
				viol(s, V_REQ_ALIGN, "register address 0x%x "
				     "unaligned", wi);
				return MODEL_USBDEV_STALL;
			}
			v = csr_read(s, (uint16_t)wi);
			data[0] = (uint8_t)v;
			data[1] = (uint8_t)(v >> 8);
			data[2] = (uint8_t)(v >> 16);
			data[3] = (uint8_t)(v >> 24);
			return 4;
		}
		trace(s, "vendor request 0x%02x/0x%02x stalled", rt, rq);
		return MODEL_USBDEV_STALL;
	}
	if ((rt & 0x60) != 0)
		return MODEL_USBDEV_STALL;		/* class / reserved */

	switch (rq) {
	case 6:				/* GET_DESCRIPTOR */
		if (rt != 0x80)
			return MODEL_USBDEV_STALL;
		switch (wv >> 8) {
		case 1:
			memcpy(buf, dev_desc_tmpl, 18);
			if (!s->has_eeprom)
				buf[16] = 0;
			n = 18;
			break;
		case 2:
			if (wv & 0xFF)
				return MODEL_USBDEV_STALL;
			n = config_desc(buf, 0);
			break;
		case 7:
			if (wv & 0xFF)
				return MODEL_USBDEV_STALL;
			n = config_desc(buf, 1);
			break;
		case 3:
			n = string_desc(s, wv & 0xFF, buf);
			if (n < 0)
				return n;
			break;
		case 6: {
			static const uint8_t q[10] = { 10, 6, 0x00, 0x02,
				0xff, 0x00, 0xff, 64, 1, 0 };
			memcpy(buf, q, 10);
			n = 10;
			break;
		}
		default:
			return MODEL_USBDEV_STALL;
		}
		if (n > wl)
			n = wl;
		memcpy(data, buf, (size_t)n);
		return n;
	case 9:				/* SET_CONFIGURATION */
		if (rt != 0x00 || wv > 1)
			return MODEL_USBDEV_STALL;
		s->config = wv;
		s->halt_in = s->halt_out = s->halt_int = 0;
		return 0;
	case 8:				/* GET_CONFIGURATION */
		if (rt != 0x80 || wl < 1)
			return MODEL_USBDEV_STALL;
		data[0] = (uint8_t)s->config;
		return 1;
	case 11:			/* SET_INTERFACE */
		if (rt != 0x01 || wi != 0 || wv != 0 || !s->config)
			return MODEL_USBDEV_STALL;
		s->halt_in = s->halt_out = s->halt_int = 0;
		return 0;
	case 10:			/* GET_INTERFACE */
		if (rt != 0x81 || wi != 0 || !s->config || wl < 1)
			return MODEL_USBDEV_STALL;
		data[0] = 0;
		return 1;
	case 0:				/* GET_STATUS */
		if (wl < 2)
			return MODEL_USBDEV_STALL;
		data[1] = 0;
		if (rt == 0x80)
			data[0] = (uint8_t)(1 | (s->rwake ? 2 : 0));
		else if (rt == 0x81 && wi == 0)
			data[0] = 0;
		else if (rt == 0x82 && (wi & 0x7F) == 0)
			data[0] = 0;
		else if (rt == 0x82 && (h = ep_halt(s, wi)) != NULL)
			data[0] = (uint8_t)*h;
		else
			return MODEL_USBDEV_STALL;
		return 2;
	case 1:				/* CLEAR_FEATURE */
	case 3:				/* SET_FEATURE */
		if (rt == 0x00 && wv == 1) {
			s->rwake = rq == 3;
			return 0;
		}
		if (rt == 0x02 && wv == 0) {
			if ((wi & 0x7F) == 0)
				return 0;
			h = ep_halt(s, wi);
			if (!h)
				return MODEL_USBDEV_STALL;
			*h = rq == 3;
			return 0;
		}
		return MODEL_USBDEV_STALL;
	}
	return MODEL_USBDEV_STALL;
}

/* -------------------------------------------------------------- data ops */

static int smsc_out(model_usbdev_t *d, int ep, const uint8_t *data, int len)
{
	struct smsc *s = S(d);

	if (ep != 2)
		return MODEL_USBDEV_STALL;
	if (!s->config) {
		viol(s, V_NOT_CONFIGURED, "bulk OUT before SET_CONFIGURATION");
		return MODEL_USBDEV_STALL;
	}
	if (s->halt_out)
		return MODEL_USBDEV_STALL;
	bulk_out(s, data, len);
	return 0;
}

static int smsc_in(model_usbdev_t *d, int ep, uint8_t *data, int max)
{
	struct smsc *s = S(d);

	if (ep != 1 && ep != 3)
		return MODEL_USBDEV_STALL;
	if (!s->config) {
		viol(s, V_NOT_CONFIGURED, "IN on ep %d before "
		     "SET_CONFIGURATION", ep);
		return MODEL_USBDEV_STALL;
	}
	if (ep == 1)
		return s->halt_in ? MODEL_USBDEV_STALL : bulk_in(s, data, max);
	if (s->halt_int)
		return MODEL_USBDEV_STALL;
	if (!(s->int_sts & s->int_ep_ctl & INT_EP_MASK))
		return MODEL_USBDEV_NAK;
	{
		uint8_t b[4] = { (uint8_t)s->int_sts,
			(uint8_t)(s->int_sts >> 8), (uint8_t)(s->int_sts >> 16),
			(uint8_t)(s->int_sts >> 24) };
		int n = max < 4 ? max : 4;
		if (max < 4)
			viol(s, V_INT_SHORT, "interrupt IN of %d bytes", max);
		memcpy(data, b, (size_t)n);
		return n;
	}
}

static void smsc_reset(model_usbdev_t *d)
{
	struct smsc *s = S(d);

	s->config = 0;
	s->halt_in = s->halt_out = s->halt_int = 0;
	s->rwake = 0;
	lite_reset(s);
}

static void smsc_tick(model_usbdev_t *d, uint64_t now)
{
	struct smsc *s = S(d);

	if (!s->ticked) {
		uint64_t delta = now > s->now ? now - s->now : 0;
		s->ticked = 1;
		if (s->lrst_done) s->lrst_done += delta;
		if (s->phyrst_done) s->phyrst_done += delta;
		if (s->e2p_done) s->e2p_done += delta;
		if (s->an_at) s->an_at += delta;
	}
	if (now > s->now)
		s->now = now;
	if (s->lrst_done && s->now >= s->lrst_done) {
		s->lrst_done = 0;
		s->hw_cfg &= ~(HW_LRST | HW_SRST);
	}
	if (s->phyrst_done && s->now >= s->phyrst_done) {
		s->phyrst_done = 0;
		s->pm_ctrl &= ~PM_PHY_RST;
	}
	if (s->e2p_done && s->now >= s->e2p_done)
		e2p_complete(s);
	if (s->an_at && s->now >= s->an_at) {
		s->an_at = 0;
		if (s->cable && !(s->bmcr & BMCR_PDOWN)) {
			if (s->bmcr & BMCR_ANENABLE) {
				s->an_done = 1;
				if (s->anar & s->partner & 0x01E0) {
					s->link = 1;
					s->src |= PHY_SRC_ANCOMP;
				}
			} else {
				s->link = 1;
			}
			trace(s, "link %s, speed code %d",
			      s->link ? "up" : "down (AN failed)",
			      phy_speed(s));
		}
		phy_int_update(s);
	}
}

static int smsc_wire_rx(model_usbdev_t *d, const uint8_t *frame, int len)
{
	return rx_frame(S(d), frame, len);
}

static void smsc_set_link(model_usbdev_t *d, int up)
{
	struct smsc *s = S(d);

	up = !!up;
	if (up == s->cable)
		return;
	s->cable = up;
	if (up) {
		s->src |= PHY_SRC_ENERGYON;
		start_an(s);
	} else {
		link_lost(s);
		s->an_at = 0;
	}
	phy_int_update(s);
}

static int smsc_ctl(model_usbdev_t *d, const char *cmd)
{
	struct smsc *s = S(d);

	if (!strcmp(cmd, "help")) {
		fprintf(stderr, TAG " ctl: help, stall_in, stall_out, "
			"stall_int, rx_error, phy_busy_stuck, phy_busy_ok, "
			"e2p_timeout, an_ms=N, partner=10h|10f|100h|100f|none, "
			"dump\n");
		return 0;
	}
	if (!strcmp(cmd, "stall_in")) { s->halt_in = 1; return 0; }
	if (!strcmp(cmd, "stall_out")) { s->halt_out = 1; return 0; }
	if (!strcmp(cmd, "stall_int")) { s->halt_int = 1; return 0; }
	if (!strcmp(cmd, "rx_error")) { s->rx_error_next = 1; return 0; }
	if (!strcmp(cmd, "phy_busy_stuck")) { s->mii_stuck = 1; return 0; }
	if (!strcmp(cmd, "phy_busy_ok")) {
		s->mii_stuck = 0;
		s->mii_access &= ~MII_BUSY;
		return 0;
	}
	if (!strcmp(cmd, "e2p_timeout")) { s->e2p_force_timeout = 1; return 0; }
	if (!strncmp(cmd, "an_ms=", 6)) {
		int v = atoi(cmd + 6);
		if (v < 1)
			return -1;
		s->an_ms = v;
		return 0;
	}
	if (!strncmp(cmd, "partner=", 8)) {
		const char *p = cmd + 8;
		uint16_t v;
		if (!strcmp(p, "10h")) v = 0x0020;
		else if (!strcmp(p, "10f")) v = 0x0060;
		else if (!strcmp(p, "100h")) v = 0x00A0;
		else if (!strcmp(p, "100f")) v = 0x01E0;
		else if (!strcmp(p, "none")) v = 0;
		else return -1;
		s->partner = (uint16_t)(0x4401 | v);
		return 0;
	}
	if (!strcmp(cmd, "dump")) {
		fprintf(stderr, TAG " INT_STS %08x TX_CFG %08x HW_CFG %08x "
			"PM_CTRL %08x E2P_CMD %08x BURST_CAP %u INT_EP_CTL %08x\n"
			TAG " MAC_CR %08x ADDR %04x%08x HASH %08x%08x COE %08x "
			"rx_used %d cable %d link %d an_done %d src %02x "
			"mask %02x\n", s->int_sts, s->tx_cfg, s->hw_cfg,
			s->pm_ctrl, s->e2p_cmd, s->burst_cap, s->int_ep_ctl,
			s->mac_cr, s->addrh, s->addrl, s->hashh, s->hashl,
			s->coe_cr, s->rx_used, s->cable, s->link, s->an_done,
			s->src, s->mask);
		return 0;
	}
	return -1;
}

static void smsc_destroy(model_usbdev_t *d)
{
	struct smsc *s;

	if (!d)
		return;
	s = S(d);
	rx_flush(s);
	free(s->burst);
	free(s->txs);
	free(s);
}

static const struct model_usbdev_ops smsc_ops = {
	.name = "lan9512",
	.control = smsc_control,
	.out = smsc_out,
	.in = smsc_in,
	.reset = smsc_reset,
	.tick = smsc_tick,
	.wire_rx = smsc_wire_rx,
	.set_link = smsc_set_link,
	.ctl = smsc_ctl,
	.destroy = smsc_destroy,
};

model_usbdev_t *model_usbdev_smsc9512_new(const uint8_t mac[6])
{
	struct smsc *s = calloc(1, sizeof *s);
	const char *t;

	if (!s)
		return NULL;
	s->burst = malloc(BURST_BUF);
	s->txs = malloc(TXS_BUF);
	if (!s->burst || !s->txs) {
		free(s->burst);
		free(s->txs);
		free(s);
		return NULL;
	}
	s->dev.ops = &smsc_ops;
	s->dev.priv = s;
	s->dev.speed = MODEL_USBDEV_HIGH;
	t = getenv("MODEL_SMSC_TRACE");
	s->trace = t && *t && strcmp(t, "0");
	s->an_ms = AN_MS_DEFAULT;
	s->partner = 0x45E1;
	s->cable = 1;
	if (mac) {
		s->has_eeprom = 1;
		memset(s->eeprom, 0xFF, EEPROM_SIZE);
		s->eeprom[0] = 0xA5;
		memcpy(s->eeprom + 1, mac, 6);
		s->eeprom[7] = 0x01;
		s->eeprom[8] = 0x04;
	}
	csr_defaults(s);
	phy_reset(s);
	return &s->dev;
}
