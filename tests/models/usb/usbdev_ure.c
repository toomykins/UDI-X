/*
 * tests/models/usb/usbdev_ure.c -- a model of the Realtek RTL8152
 * (USB 2.0, 10/100) and RTL8153 (USB 3.0, 10/100/1000) USB Ethernet
 * controllers, seen from the device side, as a test oracle for a driver
 * of these chips (see usbdev.h for the model interface).
 *
 * SOURCES.  Realtek publishes no register-level datasheet for these
 * chips.  The register semantics modelled here (addresses, bit names,
 * the vendor control request, the descriptor layouts, the interrupt
 * status word) were taken, as documentation only, from the public Linux
 * driver drivers/net/usb/r8152.c and include/linux/usb/r8152.h (GPL,
 * v6.6), from Realtek's own public GPL r8152 driver for the RX-descriptor
 * CRC-error bit (RD_CRC, opts1 bit 15) which mainline does not name, and
 * from Realtek's product briefs.  No code was copied from any of them;
 * this file is written from the device's point of view.  No BSD ure
 * source was consulted.
 *
 * WHAT IS MODELLED
 *  USB: VID 0x0bda, PID 0x8152 / 0x8153, one configuration (value 1),
 *   one vendor-specific interface (class/subclass 0xff, protocol 0) with
 *   bulk IN ep 1, bulk OUT ep 2, interrupt IN ep 3 (wMaxPacketSize 2).
 *   Bulk MPS 64 (full), 512 (high), 1024 (super, bMaxBurst 3).  The 8153
 *   has a BOS (USB 2.0 extension + SuperSpeed capability) at both speeds
 *   (bcdUSB 0x0300 at SS, 0x0210 at HS); the 8152 is bcdUSB 0x0200
 *   without BOS.  bcdDevice 0x3000 (8153) / 0x2000 (8152).  Strings:
 *   1 "Realtek", 2 "USB 10/100/1000 LAN" / "USB 10/100 LAN", 3 the MAC in
 *   hex.  Standard requests per USB 2.0 ch.9 (+ SET_SEL/SET_ISOCH_DELAY
 *   and U1/U2 features at SS).
 *  Chip version: PLA_TCR1 (0xe612) bits VERSION_MASK 0x7cf0 read 0x5c20
 *   for the 8153 (an RTL8153 "A" part, Linux RTL_VER_05, the version
 *   found on most retail 8153 dongles) and 0x4c10 for the 8152 (RTL8152B,
 *   Linux RTL_VER_02).  ctl "version=0xNNNN" changes it.
 *  Register access: vendor request bRequest 0x05; bmRequestType 0xc0
 *   reads, 0x40 writes; wValue = register address (4-byte aligned);
 *   wIndex high byte = space (0x01 PLA, 0x00 USB); wLength a multiple of
 *   4, at most 64 for reads and 512 for writes.  For writes the low byte
 *   of wIndex holds the byte enables: low nibble = enables of the first
 *   dword, high nibble = enables of the last dword, every dword between
 *   is written whole.  A one-dword write normally carries the same
 *   nibble twice (0xff, 0x33 << n, 0x11 << n); if the nibbles differ the
 *   low nibble is used and a violation is counted.  The low byte of
 *   wIndex is ignored for reads.
 *  Register file: three 64 KiB byte arrays (PLA, USB, and the OCP space
 *   behind PLA 0xb000..0xbfff, whose bits 15..12 come from
 *   PLA_OCP_GPHY_BASE 0xe86c), plain storage except:
 *   PLA_IDR 0xc000..5: the MAC, writable only while PLA_CRWECR 0xe81c
 *     == 0xc0 (else ignored, violation).  PLA_BACKUP 0xd000 also holds
 *     the factory MAC at power-on.
 *   PLA_RCR 0xc010: AAP 1 (all unicast), APM 2 (my unicast), AM 4
 *     (multicast through the hash), AB 8 (broadcast).
 *   PLA_MAR 0xcd00..7: 64-bit hash; a multicast address hashes to
 *     n = bitrev32(crc32_le(~0, addr, 6)) >> 26 (Linux ether_crc) and is
 *     accepted when bit (n & 7) of MAR byte (7 - n / 8) is set.
 *   PLA_CR 0xe813: RE 0x08, TE 0x04; RST 0x10 self-clears at once and
 *     clears RE/TE and the receive buffer.
 *   PLA_TCR0 0xe610: TCR0_TX_EMPTY 0x0800 reads 1 (TX is instantaneous).
 *   PLA_OOB_CTRL 0xe84f: TXFIFO_EMPTY 0x20, RXFIFO_EMPTY 0x10 and
 *     LINK_LIST_READY 0x02 are read-only status reading 1; writing
 *     RE_INIT_LL (PLA_SFF_STS_7 0xe8de bit 15, self-clearing) or
 *     PLA_OOB_CTRL makes LINK_LIST_READY read 0 for "ready_delay" ms
 *     (default 0).  NOW_IS_OOB/DIS_MCU_CLROOB are storage.
 *   PLA_BOOT_CTRL 0xe004: AUTOLOAD_DONE 0x0002 reads 1.
 *   PLA 0xe000 bit 8 (polled after ALDPS is disabled) reads 1.
 *   PLA_POL_GPIO_CTRL 0xdc6a: POL_GPHY_PATCH bit 4 self-clears.
 *   PLA_PHYSTATUS 0xe908: LINK_STATUS 0x02, FULL_DUP 0x01, _10bps 0x04,
 *     _100bps 0x08, _1000bps 0x10 from the modelled PHY (read-only).
 *   OCP 0xa400 + 2*r: the MII registers of the PHY: BMCR (RESET and
 *     ANRESTART self-clear, PDOWN powers the PHY down), BMSR (link
 *     status, autoneg complete), PHYSID 0x001c/0xc800, ANAR (0x05e1),
 *     ANLPAR, CTRL1000 (8153: 0x0200), STAT1000, ESTATUS.
 *   OCP_PHY_STATUS 0xa420 bits 2..0: PHY_STAT_LAN_ON (3) while powered,
 *     PHY_STAT_PWRDN (5) while BMCR.PDOWN.
 *   OCP_PHY_PATCH_STAT 0xb800 PATCH_READY (bit 6) follows
 *     OCP_PHY_PATCH_CMD 0xb820 PATCH_REQUEST (bit 4).
 *   Everything else (all USB-space registers, the undocumented init
 *   writes, PHY SRAM 0xa436/0xa438...) is storage, default 0, never a
 *   violation.  With MODEL_URE_TRACE set in the environment the first
 *   access to every 2-byte address outside a list of documented ones is
 *   logged to stderr.
 *  TX (bulk OUT ep 2): a transfer holds one or more packets, each an
 *   8-byte little-endian descriptor {opts1, opts2} then the frame (no
 *   FCS); every descriptor starts 4-byte aligned from the transfer start.
 *   opts1: TX_FS bit 31 | TX_LS bit 30 | length in bits 17..0.  opts2:
 *   UDP_CS 31, TCP_CS 30, IPV4_CS 29, IPV6_CS 28, transport-header offset
 *   in bits 27..17, TX_VLAN_TAG 16 with the tag byte-swapped in 15..0.
 *   Checksums and the VLAN tag are applied as the hardware would; frames
 *   shorter than 60 bytes are padded.  Violations: no FS or LS, length 0
 *   or above the maximum (1518 8152, 9212 8153), a descriptor or frame
 *   running past the transfer, a checksum request with a bad offset, TSO
 *   (GTSENDV4/V6, not modelled: the frame is dropped), TE off.  With the
 *   link down frames are dropped silently.
 *  RX (bulk IN ep 1): wire frames (FCS not included) pass link/RE
 *   (rx_off), the RCR/MAR filters (rx_filtered) and a 64 KiB buffer
 *   (rx_overflow).  An IN transfer returns as many whole buffered frames
 *   as fit in the host's length, each a 24-byte descriptor (opts1 bits
 *   14..0 = frame length INCLUDING the 4-byte FCS, bit 15 RD_CRC;
 *   opts2 RX_VLAN_TAG bit 16 + byte-swapped tag when PLA_CPCR 0xe854
 *   CPCR_RX_VLAN 0x40 strips tags; opts3..6 0) then the frame and its
 *   real FCS, every descriptor 8-byte aligned from the transfer start (no
 *   padding after the last).  NAK when nothing is buffered or RE is off.
 *   If a single frame is longer than the host's length, the device
 *   streams it over several transfers.
 *  Interrupt (ep 3): after a link change, one 2-byte status (le16, bit 2
 *   INTR_LINK = link up now); NAK otherwise.  Several changes before the
 *   host polls collapse into one status giving the current state.
 *  Link: down at power-on.  Comes up 500 ms after the last of (cable in,
 *   PHY powered, the host restarted autonegotiation with BMCR
 *   ANENABLE|ANRESTART or BMCR RESET, or forced a speed with ANENABLE
 *   clear).  Autonegotiation resolves the best mode both sides advertise
 *   (the partner advertises 10/100/1000 half/full unless ctl partner=).
 *   Cable out, PDOWN, RESET, ANRESTART drop the link at once.
 *
 * ctl COMMANDS
 *   help              list these
 *   stall_in          halt bulk IN ep 1 until CLEAR_FEATURE(ENDPOINT_HALT)
 *   stall_out         halt bulk OUT ep 2 likewise
 *   rx_crc_error      the next frame received is delivered with RD_CRC
 *                     set in opts1 and a corrupted FCS
 *   fifo_never_empty  PLA_OOB_CTRL FIFO_EMPTY bits and TCR0_TX_EMPTY read 0
 *   ll_never_ready    PLA_OOB_CTRL LINK_LIST_READY reads 0
 *   ready_delay=N     LINK_LIST_READY reads 0 for N ms after a re-init
 *   partner=1000|100|10  what the link partner advertises
 *   version=0xNNNN    the PLA_TCR1 version field
 *
 * SIMPLIFICATIONS
 *  - The 8153's second (CDC-ECM) configuration is omitted.
 *  - USB bus reset deconfigures and clears halts but keeps the register
 *    file and PHY state (only the power-on state is set at creation).
 *  - No firmware/MCU, no PHY SRAM, no EEE/ALDPS/U1U2/UPS power states, no
 *    flow control, no tally counters, no PLA_RMS/PLA_MTPS limits, no
 *    RX checksum reporting (opts2/opts3 checksum bits 0), BMSR link
 *    status is not latched-low, frames are never split between
 *    aggregates unless one frame alone exceeds the host's length.
 *  - Wire frames shorter than 60 bytes are padded to 60 before the
 *    filters; frames longer than 1522 (8152) / 9212 (8153) are refused
 *    (rx_filtered).
 *  - AAP accepts all unicast; multicast is still subject to AM and MAR.
 *  - RX frames with a CRC error are only produced on request
 *    (rx_crc_error, applied to the next frame that passes the filters);
 *    the real chip would normally drop them unless told to accept
 *    errored frames.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usbdev.h"

#define URE_TAG		"rtl8153"

/* register spaces */
#define SP_USB		0
#define SP_PLA		1
#define SP_OCP		2

/* PLA registers */
#define R_IDR		0xc000
#define R_RCR		0xc010
#define R_MAR		0xcd00
#define R_BACKUP	0xd000
#define R_POL_GPIO	0xdc6a
#define R_ALDPS_STS	0xe000
#define R_BOOT_CTRL	0xe004
#define R_TCR0		0xe610
#define R_TCR1		0xe612
#define R_CR		0xe813
#define R_CRWECR	0xe81c
#define R_OOB_CTRL	0xe84f
#define R_CPCR		0xe854
#define R_GPHY_BASE	0xe86c
#define R_SFF_STS_7	0xe8de
#define R_PHYSTATUS	0xe908

#define RCR_AAP		0x01
#define RCR_APM		0x02
#define RCR_AM		0x04
#define RCR_AB		0x08
#define CR_RST		0x10
#define CR_RE		0x08
#define CR_TE		0x04
#define CRWECR_CONFIG	0xc0
#define OOB_TXFIFO_EMPTY 0x20
#define OOB_RXFIFO_EMPTY 0x10
#define OOB_LL_READY	0x02
#define OOB_STATUS_BITS	(OOB_TXFIFO_EMPTY | OOB_RXFIFO_EMPTY | OOB_LL_READY)
#define VERSION_MASK	0x7cf0
#define TCR0_TX_EMPTY	0x0800
#define CPCR_RX_VLAN	0x0040

#define PS_FULL_DUP	0x01
#define PS_LINK		0x02
#define PS_10		0x04
#define PS_100		0x08
#define PS_1000		0x10

/* OCP (PHY) registers */
#define O_MII		0xa400
#define O_PHY_STATUS	0xa420
#define O_PATCH_STAT	0xb800
#define O_PATCH_CMD	0xb820
#define PHY_STAT_LAN_ON	3
#define PHY_STAT_PWRDN	5

#define BMCR_RESET	0x8000
#define BMCR_SPEED100	0x2000
#define BMCR_ANENABLE	0x1000
#define BMCR_PDOWN	0x0800
#define BMCR_ANRESTART	0x0200
#define BMCR_FULLDPLX	0x0100
#define BMCR_SPEED1000	0x0040

/* descriptors */
#define TX_FS		0x80000000u
#define TX_LS		0x40000000u
#define TX_GTSENDV4	0x10000000u
#define TX_GTSENDV6	0x08000000u
#define TX_LEN_MASK	0x3ffffu
#define TX_UDP_CS	0x80000000u
#define TX_TCP_CS	0x40000000u
#define TX_IPV4_CS	0x20000000u
#define TX_IPV6_CS	0x10000000u
#define TX_VLAN		0x00010000u
#define RX_DESC_LEN	24
#define RX_CRC_BIT	0x00008000u
#define RX_VLAN		0x00010000u
#define INTR_LINK	0x0004

#define LINK_DELAY_MS	500
#define RXBUF_BYTES	65536
#define RXQ_MAX		1024

/* bulk/interrupt endpoints */
#define EP_BIN		1
#define EP_BOUT		2
#define EP_INTR		3
#define INTR_MPS	2

/* violation kinds, each logged once */
enum {
	V_IDR_LOCKED, V_REQ_SPACE, V_REQ_ALIGN, V_REQ_LEN, V_BYTEEN,
	V_BYTEEN_MIX, V_TX_TE_OFF, V_TX_DESC, V_TX_FSLS, V_TX_LEN,
	V_TX_OVERRUN, V_TX_CSUM, V_TX_TSO, V_UNCONF, V_STD_REQ, V_NKINDS
};

struct rxent {
	int len;		/* frame bytes (no FCS) */
	uint32_t opts1x;	/* extra opts1 bits (RD_CRC) */
	uint32_t opts2;
	uint8_t *data;
};

struct ure {
	model_usbdev_t dev;
	int chip;
	uint16_t version;
	uint8_t mac[6];
	uint8_t *reg[3];	/* USB, PLA, OCP; 64 KiB each */
	uint8_t *seen[2];	/* trace bitmaps (one bit per 2 bytes) */
	int trace;
	uint64_t now;

	/* USB state */
	int configured;
	int halt_in, halt_out;
	int remote_wakeup, u1_en, u2_en;

	/* PHY / link */
	uint16_t bmcr_default;
	int cable;
	int kicked;		/* host started autoneg / forced a mode */
	int timer_on;
	uint64_t link_at;
	int link;		/* link is up */
	int lspeed, lfull, lan;	/* resolved mode, lan: via autoneg */
	int partner;		/* 1000, 100 or 10 */
	int intr_pending;

	/* OOB status */
	int fifo_never_empty, ll_never_ready;
	int ready_delay;
	uint64_t ll_ready_at;

	/* RX */
	struct rxent q[RXQ_MAX];
	int qhead, qcount, qbytes;
	int crc_error_next;
	uint8_t *stage;		/* IN data owed to the host */
	int stage_len, stage_off, stage_cap;

	unsigned violation_logged;
};

/* ----------------------------------------------------------------- */
/* helpers */

static uint32_t le32(const uint8_t *p)
{
	return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_le16(uint8_t *p, uint16_t v)
{
	p[0] = v & 0xff;
	p[1] = v >> 8;
}

static void put_le32(uint8_t *p, uint32_t v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
	p[3] = v >> 24;
}

/* reflected CRC-32 (IEEE 802.3), no pre/post inversion applied here */
static uint32_t crc32_raw(uint32_t crc, const uint8_t *p, int len)
{
	int i, b;

	for (i = 0; i < len; i++) {
		crc ^= p[i];
		for (b = 0; b < 8; b++)
			crc = (crc >> 1) ^ (0xedb88320u & -(crc & 1));
	}
	return crc;
}

static uint32_t eth_fcs(const uint8_t *p, int len)
{
	return ~crc32_raw(0xffffffffu, p, len);
}

static int mc_hash_bit(const uint8_t *addr)
{
	uint32_t c = crc32_raw(0xffffffffu, addr, 6), r = 0;
	int i;

	for (i = 0; i < 32; i++)
		if (c & (1u << i))
			r |= 1u << (31 - i);
	return r >> 26;
}

static void violation(struct ure *u, int kind, const char *fmt, ...)
	__attribute__((format(printf, 3, 4)));

static void violation(struct ure *u, int kind, const char *fmt, ...)
{
	va_list ap;

	u->dev.violations++;
	if (u->violation_logged & (1u << kind))
		return;
	u->violation_logged |= 1u << kind;
	fprintf(stderr, "[" URE_TAG "] VIOLATION: ");
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
	fputc('\n', stderr);
}

static uint16_t rd16(struct ure *u, int sp, unsigned a)
{
	return u->reg[sp][a & 0xffff] | (u->reg[sp][(a + 1) & 0xffff] << 8);
}

static void wr16(struct ure *u, int sp, unsigned a, uint16_t v)
{
	u->reg[sp][a & 0xffff] = v & 0xff;
	u->reg[sp][(a + 1) & 0xffff] = v >> 8;
}

/* ----------------------------------------------------------------- */
/* trace of undocumented registers */

static const uint16_t known_pla[] = {
	0xc000, 0xc002, 0xc004, 0xc006, 0xc010, 0xc012, 0xc014, 0xc016,
	0xc0a0, 0xc0a2, 0xc0a4, 0xc0a6, 0xc0a8, 0xc0aa, 0xc0b0, 0xc0b4,
	0xc0b6, 0xc0bc, 0xc0c4, 0xcd00, 0xcd02, 0xcd04, 0xcd06, 0xd000,
	0xd002, 0xd004, 0xd006, 0xd1a0, 0xd2cc, 0xd2e8, 0xd388, 0xd38a,
	0xd38c, 0xd38e, 0xd398, 0xd3ae, 0xdc6a, 0xdd00, 0xdd02, 0xdd90,
	0xdd92, 0xde00, 0xde02, 0xe000, 0xe004, 0xe006, 0xe022, 0xe040,
	0xe04c, 0xe080, 0xe0c0, 0xe0c2, 0xe0ca, 0xe0cc, 0xe0ce, 0xe428,
	0xe610, 0xe612, 0xe614, 0xe618, 0xe61a, 0xe800, 0xe812, 0xe81c,
	0xe81e, 0xe820, 0xe822, 0xe84c, 0xe84e, 0xe854, 0xe858, 0xe85a,
	0xe86c, 0xe890, 0xe8de, 0xe908, 0xe90a, 0xe952, 0xfc26, 0xfc28,
	0xfc2a, 0xfc2c, 0xfc2e, 0xfc30, 0xfc32, 0xfc34, 0xfc36, 0xfc38,
};

static const uint16_t known_usb[] = {
	0xb41e, 0xb426, 0xb428, 0xb45e, 0xb460, 0xb464, 0xb466, 0xb808,
	0xcbf8, 0xcbfc, 0xcfc0, 0xcfca, 0xcfcc, 0xcfd8, 0xcfee, 0xcffe,
	0xd26a, 0xd284, 0xd32a, 0xd334, 0xd340, 0xd406, 0xd408, 0xd40a,
	0xd40c, 0xd41a, 0xd428, 0xd42c, 0xd42e, 0xd432, 0xd434, 0xd436,
	0xd480, 0xd490, 0xd4b0, 0xd4b4, 0xd4da, 0xd4e8, 0xd4ee, 0xd800,
	0xd80a, 0xd81a, 0xd81e, 0xd824, 0xd826, 0xd842, 0xd848, 0xe404,
	0xe43c, 0xfc26, 0xfc28, 0xfc2a, 0xfc2c, 0xfc2e, 0xfc30, 0xfc32,
	0xfc34, 0xfc36, 0xfc38, 0xfc3a, 0xfc3c, 0xfc3e, 0xfc40, 0xfc42,
	0xfc44, 0xfc46, 0xfc48,
};

static int is_known(int sp, unsigned a)
{
	const uint16_t *t = sp == SP_PLA ? known_pla : known_usb;
	size_t n = sp == SP_PLA ? sizeof(known_pla) / 2 : sizeof(known_usb) / 2;
	size_t i;

	if (sp == SP_PLA && a >= 0xb000 && a < 0xc000)
		return 1;	/* the OCP window */
	for (i = 0; i < n; i++)
		if (t[i] == a)
			return 1;
	return 0;
}

static void trace_access(struct ure *u, int sp, unsigned a, const char *what)
{
	unsigned w = (a & 0xffff) >> 1;

	if (!u->trace || sp == SP_OCP)
		return;
	if (u->seen[sp][w >> 3] & (1 << (w & 7)))
		return;
	u->seen[sp][w >> 3] |= 1 << (w & 7);
	if (!is_known(sp, w << 1))
		fprintf(stderr, "[" URE_TAG "] trace: first %s of undocumented %s 0x%04x\n",
			what, sp == SP_PLA ? "PLA" : "USB", w << 1);
}

/* ----------------------------------------------------------------- */
/* the PHY and the link */

static void set_link_state(struct ure *u, int up)
{
	if (u->link == up)
		return;
	u->link = up;
	u->intr_pending = 1;
}

/* resolve the mode; 0 if nothing in common */
static int phy_resolve(struct ure *u)
{
	uint16_t bmcr = rd16(u, SP_OCP, O_MII);
	uint16_t anar = rd16(u, SP_OCP, O_MII + 4 * 2);
	uint16_t gbcr = rd16(u, SP_OCP, O_MII + 9 * 2);
	int gig = u->chip == 0x8153;

	if (!(bmcr & BMCR_ANENABLE)) {
		u->lan = 0;
		u->lfull = !!(bmcr & BMCR_FULLDPLX);
		if ((bmcr & BMCR_SPEED1000) && !(bmcr & BMCR_SPEED100))
			u->lspeed = gig ? 1000 : 10;
		else if (bmcr & BMCR_SPEED100)
			u->lspeed = 100;
		else
			u->lspeed = 10;
		if (u->lspeed > u->partner)
			return 0;
		return 1;
	}
	u->lan = 1;
	if (gig && u->partner >= 1000 && (gbcr & 0x0200)) {
		u->lspeed = 1000; u->lfull = 1;
	} else if (gig && u->partner >= 1000 && (gbcr & 0x0100)) {
		u->lspeed = 1000; u->lfull = 0;
	} else if (u->partner >= 100 && (anar & 0x0100)) {
		u->lspeed = 100; u->lfull = 1;
	} else if (u->partner >= 100 && (anar & 0x0080)) {
		u->lspeed = 100; u->lfull = 0;
	} else if (anar & 0x0040) {
		u->lspeed = 10; u->lfull = 1;
	} else if (anar & 0x0020) {
		u->lspeed = 10; u->lfull = 0;
	} else {
		return 0;
	}
	return 1;
}

/* (re)start negotiation: the link drops and comes back after the delay */
static void phy_restart(struct ure *u)
{
	set_link_state(u, 0);
	u->timer_on = 0;
}

static void phy_eval(struct ure *u)
{
	uint16_t bmcr = rd16(u, SP_OCP, O_MII);
	int ok = u->cable && !(bmcr & BMCR_PDOWN) && u->kicked &&
		 phy_resolve(u);

	if (!ok) {
		set_link_state(u, 0);
		u->timer_on = 0;
		return;
	}
	if (u->link)
		return;
	if (!u->timer_on) {
		u->timer_on = 1;
		u->link_at = u->now + LINK_DELAY_MS;
	}
	if (u->now >= u->link_at)
		set_link_state(u, 1);
}

/* BMCR was written: old is the value before */
static void phy_bmcr_written(struct ure *u, uint16_t old)
{
	uint16_t v = rd16(u, SP_OCP, O_MII);

	if (v & BMCR_RESET) {
		wr16(u, SP_OCP, O_MII, u->bmcr_default);
		u->kicked = 1;
		phy_restart(u);
	} else {
		if (v & BMCR_ANRESTART) {
			wr16(u, SP_OCP, O_MII, v & ~BMCR_ANRESTART);
			if (v & BMCR_ANENABLE) {
				u->kicked = 1;
				phy_restart(u);
			}
		}
		if (!(v & BMCR_ANENABLE) &&
		    ((old & BMCR_ANENABLE) ||
		     ((old ^ v) & (BMCR_SPEED100 | BMCR_SPEED1000 |
				   BMCR_FULLDPLX)))) {
			u->kicked = 1;
			phy_restart(u);
		}
		if ((old & BMCR_PDOWN) && !(v & BMCR_PDOWN))
			phy_restart(u);
	}
	phy_eval(u);
}

static uint16_t phy_mii_read(struct ure *u, int r)
{
	uint16_t v = rd16(u, SP_OCP, O_MII + r * 2);
	int gig = u->chip == 0x8153;

	switch (r) {
	case 1:	/* BMSR */
		v = gig ? 0x7949 : 0x7849;
		if (u->link) {
			v |= 0x0004;
			if (u->lan)
				v |= 0x0020;
		}
		return v;
	case 5:	/* ANLPAR */
		if (!u->link || !u->lan)
			return 0;
		v = 0x4001 | 0x0400 | 0x0060;
		if (u->partner >= 100)
			v |= 0x0180;
		return v;
	case 6:	/* ANER */
		return (u->link && u->lan) ? 0x0001 : 0;
	case 10: /* STAT1000 */
		if (!gig || !u->link || !u->lan || u->partner < 1000)
			return 0;
		return 0x0c00;
	case 15: /* ESTATUS */
		return gig ? 0x3000 : 0;
	}
	return v;
}

static uint8_t ocp_read8(struct ure *u, unsigned a)
{
	unsigned w = a & ~1u;
	uint16_t v;

	if (w >= O_MII && w < O_MII + 32) {
		v = phy_mii_read(u, (w - O_MII) / 2);
	} else if (w == O_PHY_STATUS) {
		v = rd16(u, SP_OCP, w) & ~7;
		v |= (rd16(u, SP_OCP, O_MII) & BMCR_PDOWN) ?
			PHY_STAT_PWRDN : PHY_STAT_LAN_ON;
	} else if (w == O_PATCH_STAT) {
		v = rd16(u, SP_OCP, w) & ~0x0040;
		if (rd16(u, SP_OCP, O_PATCH_CMD) & 0x0010)
			v |= 0x0040;
	} else {
		return u->reg[SP_OCP][a & 0xffff];
	}
	return (a & 1) ? v >> 8 : v & 0xff;
}

/* ----------------------------------------------------------------- */
/* register file */

static unsigned ocp_addr(struct ure *u, unsigned a)
{
	return (rd16(u, SP_PLA, R_GPHY_BASE) & 0xf000) | (a & 0x0fff);
}

static uint16_t phystatus(struct ure *u)
{
	uint16_t v = 0;

	if (!u->link)
		return 0;
	v = PS_LINK;
	if (u->lfull)
		v |= PS_FULL_DUP;
	v |= u->lspeed == 1000 ? PS_1000 : u->lspeed == 100 ? PS_100 : PS_10;
	return v;
}

static uint8_t reg_read8(struct ure *u, int sp, unsigned a)
{
	uint8_t v;

	a &= 0xffff;
	if (sp == SP_USB)
		return u->reg[SP_USB][a];
	if (a >= 0xb000 && a < 0xc000)
		return ocp_read8(u, ocp_addr(u, a));
	v = u->reg[SP_PLA][a];
	switch (a) {
	case R_BOOT_CTRL:
		v |= 0x02;
		break;
	case R_ALDPS_STS + 1:
		v |= 0x01;
		break;
	case R_TCR0 + 1:
		v &= ~(TCR0_TX_EMPTY >> 8);
		if (!u->fifo_never_empty)
			v |= TCR0_TX_EMPTY >> 8;
		break;
	case R_TCR1:
		v = (v & ~(VERSION_MASK & 0xff)) | (u->version & VERSION_MASK & 0xff);
		break;
	case R_TCR1 + 1:
		v = (v & ~(VERSION_MASK >> 8)) | ((u->version & VERSION_MASK) >> 8);
		break;
	case R_OOB_CTRL:
		v &= ~OOB_STATUS_BITS;
		if (!u->fifo_never_empty)
			v |= OOB_TXFIFO_EMPTY | OOB_RXFIFO_EMPTY;
		if (!u->ll_never_ready && u->now >= u->ll_ready_at)
			v |= OOB_LL_READY;
		break;
	case R_PHYSTATUS:
		v = phystatus(u) & 0xff;
		break;
	case R_PHYSTATUS + 1:
		v = phystatus(u) >> 8;
		break;
	}
	return v;
}

/* what a write touched, for the side effects after the transfer */
struct wfx {
	int cr, sff, pol, oob, bmcr, idr_locked;
	uint16_t bmcr_old;
};

static void reg_write8(struct ure *u, int sp, unsigned a, uint8_t v,
		       struct wfx *fx)
{
	a &= 0xffff;
	if (sp == SP_USB) {
		u->reg[SP_USB][a] = v;
		return;
	}
	if (a >= 0xb000 && a < 0xc000) {
		unsigned o = ocp_addr(u, a);

		if ((o & ~1u) == O_MII && !fx->bmcr) {
			fx->bmcr = 1;
			fx->bmcr_old = rd16(u, SP_OCP, O_MII);
		}
		u->reg[SP_OCP][o] = v;
		return;
	}
	if (a >= R_IDR && a < R_IDR + 6 &&
	    u->reg[SP_PLA][R_CRWECR] != CRWECR_CONFIG) {
		fx->idr_locked = 1;
		return;
	}
	if (a == R_TCR1)
		v = (v & ~(VERSION_MASK & 0xff)) | (u->version & VERSION_MASK & 0xff);
	if (a == R_TCR1 + 1)
		v = (v & ~(VERSION_MASK >> 8)) | ((u->version & VERSION_MASK) >> 8);
	if (a == R_CR)
		fx->cr = 1;
	if (a == R_SFF_STS_7 + 1)
		fx->sff = 1;
	if (a == R_POL_GPIO)
		fx->pol = 1;
	if (a == R_OOB_CTRL)
		fx->oob = 1;
	u->reg[SP_PLA][a] = v;
}

static void rx_flush(struct ure *u);

static void write_effects(struct ure *u, struct wfx *fx)
{
	if (fx->idr_locked)
		violation(u, V_IDR_LOCKED, "PLA_IDR written while PLA_CRWECR "
			  "is not CRWECR_CONFIG (0x%02x): write ignored",
			  u->reg[SP_PLA][R_CRWECR]);
	if (fx->cr && (u->reg[SP_PLA][R_CR] & CR_RST)) {
		u->reg[SP_PLA][R_CR] &= ~(CR_RST | CR_RE | CR_TE);
		rx_flush(u);
	}
	if (fx->sff && (u->reg[SP_PLA][R_SFF_STS_7 + 1] & 0x80)) {
		u->reg[SP_PLA][R_SFF_STS_7 + 1] &= ~0x80;
		u->ll_ready_at = u->now + u->ready_delay;
	}
	if (fx->oob)
		u->ll_ready_at = u->now + u->ready_delay;
	if (fx->pol)
		u->reg[SP_PLA][R_POL_GPIO] &= ~0x10;
	if (fx->bmcr)
		phy_bmcr_written(u, fx->bmcr_old);
}

/* the vendor register request; returns length, or STALL */
static int reg_request(struct ure *u, const uint8_t *s, uint8_t *data)
{
	unsigned addr = s[2] | (s[3] << 8);
	unsigned idx = s[4] | (s[5] << 8);
	int len = s[6] | (s[7] << 8);
	int rd = s[0] & 0x80;
	int sp, i;

	switch (idx & 0xff00) {
	case 0x0100: sp = SP_PLA; break;
	case 0x0000: sp = SP_USB; break;
	default:
		violation(u, V_REQ_SPACE, "register request with wIndex 0x%04x: "
			  "no such space (0x0100 PLA, 0x0000 USB)", idx);
		return MODEL_USBDEV_STALL;
	}
	if ((addr & 3) || (len & 3) || len == 0) {
		violation(u, V_REQ_ALIGN, "register %s 0x%04x len %d not "
			  "4-byte aligned", rd ? "read" : "write", addr, len);
		return MODEL_USBDEV_STALL;
	}
	if (len > (rd ? 64 : 512) || addr + len > 0x10000) {
		violation(u, V_REQ_LEN, "register %s 0x%04x len %d too long",
			  rd ? "read" : "write", addr, len);
		return MODEL_USBDEV_STALL;
	}
	if (rd) {
		for (i = 0; i < len; i++) {
			trace_access(u, sp, addr + i, "read");
			data[i] = reg_read8(u, sp, addr + i);
		}
		return len;
	} else {
		unsigned be = idx & 0xff, lo = be & 0xf, hi = be >> 4;
		int ndw = len / 4;
		struct wfx fx;

		memset(&fx, 0, sizeof(fx));
		if (be == 0) {
			violation(u, V_BYTEEN, "register write 0x%04x with no "
				  "byte enabled (wIndex 0x%04x)", addr, idx);
			return 0;
		}
		if (ndw == 1 && lo != hi)
			violation(u, V_BYTEEN_MIX, "one-dword register write "
				  "0x%04x with different first/last byte "
				  "enables 0x%02x (using the low nibble)",
				  addr, be);
		for (i = 0; i < len; i++) {
			int dw = i / 4;
			unsigned m = dw == 0 ? lo : dw == ndw - 1 ? hi : 0xf;

			if (!(m & (1u << (i & 3))))
				continue;
			trace_access(u, sp, addr + i, "write");
			reg_write8(u, sp, addr + i, data[i], &fx);
		}
		write_effects(u, &fx);
		return 0;
	}
}

/* ----------------------------------------------------------------- */
/* descriptors */

static int ss(struct ure *u)
{
	return u->dev.speed == MODEL_USBDEV_SUPER;
}

static int bulk_mps(struct ure *u)
{
	return u->dev.speed == MODEL_USBDEV_SUPER ? 1024 :
	       u->dev.speed == MODEL_USBDEV_HIGH ? 512 : 64;
}

static int dev_desc(struct ure *u, uint8_t *b)
{
	uint16_t bcd = ss(u) ? 0x0300 : u->chip == 0x8153 ? 0x0210 : 0x0200;

	b[0] = 18; b[1] = 1;
	put_le16(b + 2, bcd);
	b[4] = 0; b[5] = 0; b[6] = 0;
	b[7] = ss(u) ? 9 : 64;
	put_le16(b + 8, 0x0bda);
	put_le16(b + 10, u->chip);
	put_le16(b + 12, u->chip == 0x8153 ? 0x3000 : 0x2000);
	b[14] = 1; b[15] = 2; b[16] = 3; b[17] = 1;
	return 18;
}

static int qual_desc(struct ure *u, uint8_t *b)
{
	(void)u;
	b[0] = 10; b[1] = 6;
	put_le16(b + 2, 0x0200);
	b[4] = 0; b[5] = 0; b[6] = 0; b[7] = 64; b[8] = 1; b[9] = 0;
	return 10;
}

static int ep_desc(struct ure *u, uint8_t *b, uint8_t addr, uint8_t attr,
		   int mps, uint8_t ival, int burst, int bpi)
{
	int n = 7;

	b[0] = 7; b[1] = 5; b[2] = addr; b[3] = attr;
	put_le16(b + 4, mps);
	b[6] = ival;
	if (ss(u)) {
		b[7] = 6; b[8] = 0x30; b[9] = burst; b[10] = 0;
		put_le16(b + 11, bpi);
		n += 6;
	}
	return n;
}

static int conf_desc(struct ure *u, uint8_t *b)
{
	int n = 9;
	uint8_t ival = u->dev.speed == MODEL_USBDEV_FULL ? 16 : 8;

	b[0] = 9; b[1] = 2; b[4] = 1; b[5] = 1; b[6] = 0; b[7] = 0xa0;
	b[8] = ss(u) ? 36 : 50;	/* 288 mA / 100 mA */
	b[n + 0] = 9; b[n + 1] = 4; b[n + 2] = 0; b[n + 3] = 0; b[n + 4] = 3;
	b[n + 5] = 0xff; b[n + 6] = 0xff; b[n + 7] = 0; b[n + 8] = 0;
	n += 9;
	n += ep_desc(u, b + n, 0x80 | EP_BIN, 2, bulk_mps(u), 0, 3, 0);
	n += ep_desc(u, b + n, EP_BOUT, 2, bulk_mps(u), 0, 3, 0);
	n += ep_desc(u, b + n, 0x80 | EP_INTR, 3, INTR_MPS, ival, 0, INTR_MPS);
	put_le16(b + 2, n);
	return n;
}

static int bos_desc(struct ure *u, uint8_t *b)
{
	(void)u;
	b[0] = 5; b[1] = 15; put_le16(b + 2, 22); b[4] = 2;
	/* USB 2.0 extension: LPM */
	b[5] = 7; b[6] = 16; b[7] = 2; put_le32(b + 8, 0x00000002);
	/* SuperSpeed device capability */
	b[12] = 10; b[13] = 16; b[14] = 3; b[15] = 0;
	put_le16(b + 16, 0x000e); b[18] = 1; b[19] = 0x0a;
	put_le16(b + 20, 0x07ff);
	return 22;
}

static int str_desc(struct ure *u, int idx, uint8_t *b)
{
	char tmp[32];
	const char *s;
	int i, n;

	if (idx == 0) {
		b[0] = 4; b[1] = 3; put_le16(b + 2, 0x0409);
		return 4;
	}
	switch (idx) {
	case 1: s = "Realtek"; break;
	case 2: s = u->chip == 0x8153 ? "USB 10/100/1000 LAN" :
			"USB 10/100 LAN"; break;
	case 3:
		snprintf(tmp, sizeof(tmp), "%02X%02X%02X%02X%02X%02X",
			 u->mac[0], u->mac[1], u->mac[2], u->mac[3],
			 u->mac[4], u->mac[5]);
		s = tmp;
		break;
	default:
		return -1;
	}
	n = (int)strlen(s);
	b[0] = 2 + 2 * n; b[1] = 3;
	for (i = 0; i < n; i++) {
		b[2 + 2 * i] = s[i];
		b[3 + 2 * i] = 0;
	}
	return 2 + 2 * n;
}

/* ----------------------------------------------------------------- */
/* control */

static int ep_ok(int ep)
{
	return ep == (0x80 | EP_BIN) || ep == EP_BOUT || ep == (0x80 | EP_INTR) ||
	       ep == 0 || ep == 0x80;
}

static int std_request(struct ure *u, const uint8_t *s, uint8_t *data)
{
	uint8_t bmrt = s[0], req = s[1];
	unsigned val = s[2] | (s[3] << 8), idx = s[4] | (s[5] << 8);
	int wlen = s[6] | (s[7] << 8);
	uint8_t buf[256];
	int n = -1, rcpt = bmrt & 0x1f;

	switch (req) {
	case 6:	/* GET_DESCRIPTOR */
		if (bmrt != 0x80)
			break;
		switch (val >> 8) {
		case 1: n = dev_desc(u, buf); break;
		case 2: if ((val & 0xff) == 0) n = conf_desc(u, buf); break;
		case 3: n = str_desc(u, val & 0xff, buf); break;
		case 6: if (!ss(u)) n = qual_desc(u, buf); break;
		case 15: if (u->chip == 0x8153) n = bos_desc(u, buf); break;
		}
		if (n < 0)
			return MODEL_USBDEV_STALL;
		if (n > wlen)
			n = wlen;
		memcpy(data, buf, n);
		return n;
	case 8:	/* GET_CONFIGURATION */
		if (bmrt != 0x80 || wlen < 1)
			break;
		data[0] = u->configured;
		return 1;
	case 9:	/* SET_CONFIGURATION */
		if (bmrt != 0x00 || val > 1)
			break;
		u->configured = val;
		u->halt_in = u->halt_out = 0;
		return 0;
	case 10: /* GET_INTERFACE */
		if (bmrt != 0x81 || idx != 0 || !u->configured || wlen < 1)
			break;
		data[0] = 0;
		return 1;
	case 11: /* SET_INTERFACE */
		if (bmrt != 0x01 || idx != 0 || val != 0 || !u->configured)
			break;
		u->halt_in = u->halt_out = 0;
		return 0;
	case 0:	/* GET_STATUS */
		if (!(bmrt & 0x80) || wlen < 2)
			break;
		data[0] = data[1] = 0;
		if (rcpt == 0) {
			data[0] = (u->remote_wakeup ? 2 : 0) |
				  (u->u1_en ? 4 : 0) | (u->u2_en ? 8 : 0);
		} else if (rcpt == 1) {
			if (idx != 0)
				break;
		} else if (rcpt == 2) {
			if (!ep_ok(idx & 0xff))
				break;
			if ((idx & 0xff) == (0x80 | EP_BIN))
				data[0] = u->halt_in;
			if ((idx & 0xff) == EP_BOUT)
				data[0] = u->halt_out;
		} else {
			break;
		}
		return 2;
	case 1:	/* CLEAR_FEATURE */
	case 3:	/* SET_FEATURE */
		if (bmrt & 0x80)
			break;
		if (rcpt == 0) {
			if (val == 1)
				u->remote_wakeup = req == 3;
			else if (val == 48 && ss(u))
				u->u1_en = req == 3;
			else if (val == 49 && ss(u))
				u->u2_en = req == 3;
			else if (val == 2 && req == 3)
				return 0;	/* TEST_MODE: accepted */
			else
				break;
			return 0;
		}
		if (rcpt == 1)
			return idx == 0 ? 0 : MODEL_USBDEV_STALL;
		if (rcpt == 2 && val == 0 && ep_ok(idx & 0xff)) {
			if ((idx & 0xff) == (0x80 | EP_BIN))
				u->halt_in = req == 3;
			if ((idx & 0xff) == EP_BOUT)
				u->halt_out = req == 3;
			return 0;
		}
		break;
	case 0x30: /* SET_SEL */
		if (ss(u) && bmrt == 0x00 && wlen == 6)
			return 0;
		break;
	case 0x31: /* SET_ISOCH_DELAY */
		if (ss(u) && bmrt == 0x00 && wlen == 0)
			return 0;
		break;
	}
	return MODEL_USBDEV_STALL;
}

static int ure_control(model_usbdev_t *d, const uint8_t setup[8], uint8_t *data)
{
	struct ure *u = d->priv;
	uint8_t type = setup[0] & 0x60;

	if (type == 0x00)
		return std_request(u, setup, data);
	if (type == 0x40 && setup[1] == 0x05 &&
	    (setup[0] == 0xc0 || setup[0] == 0x40))
		return reg_request(u, setup, data);
	if (u->trace)
		fprintf(stderr, "[" URE_TAG "] trace: STALL request %02x %02x\n",
			setup[0], setup[1]);
	return MODEL_USBDEV_STALL;
}

/* ----------------------------------------------------------------- */
/* TX */

static uint32_t csum_add(uint32_t sum, const uint8_t *p, int len)
{
	int i;

	for (i = 0; i + 1 < len; i += 2)
		sum += (p[i] << 8) | p[i + 1];
	if (len & 1)
		sum += p[len - 1] << 8;
	return sum;
}

static uint16_t csum_fold(uint32_t sum)
{
	while (sum >> 16)
		sum = (sum & 0xffff) + (sum >> 16);
	return ~sum & 0xffff;
}

/* the checksum offload; 0 ok, -1 a bad request */
static int tx_offload(struct ure *u, uint8_t *f, int len, uint32_t opts2)
{
	int l3 = 14, l4 = (opts2 >> 17) & 0x7ff, l4len, proto, coff;
	uint32_t sum = 0;

	(void)u;
	if (!(opts2 & (TX_UDP_CS | TX_TCP_CS | TX_IPV4_CS | TX_IPV6_CS)))
		return 0;
	if (len >= 18 && f[12] == 0x81 && f[13] == 0x00)
		l3 = 18;
	if (opts2 & TX_IPV4_CS) {
		int ihl;

		if (len < l3 + 20 || (f[l3] >> 4) != 4)
			return -1;
		ihl = (f[l3] & 0xf) * 4;
		if (ihl < 20 || len < l3 + ihl)
			return -1;
		f[l3 + 10] = f[l3 + 11] = 0;
		{
			uint16_t c = csum_fold(csum_add(0, f + l3, ihl));

			f[l3 + 10] = c >> 8;
			f[l3 + 11] = c & 0xff;
		}
	}
	if (!(opts2 & (TX_UDP_CS | TX_TCP_CS)))
		return 0;
	if (opts2 & TX_IPV4_CS) {
		int tot = (f[l3 + 2] << 8) | f[l3 + 3];
		int ihl = (f[l3] & 0xf) * 4;

		if (l4 != l3 + ihl || l3 + tot > len)
			return -1;
		l4len = tot - ihl;
		proto = f[l3 + 9];
		sum = csum_add(sum, f + l3 + 12, 8);
	} else if (opts2 & TX_IPV6_CS) {
		int plen;

		if (len < l3 + 40 || (f[l3] >> 4) != 6 || l4 < l3 + 40)
			return -1;
		plen = (f[l3 + 4] << 8) | f[l3 + 5];
		if (l3 + 40 + plen > len || l4 > l3 + 40 + plen)
			return -1;
		l4len = l3 + 40 + plen - l4;
		proto = (opts2 & TX_TCP_CS) ? 6 : 17;
		sum = csum_add(sum, f + l3 + 8, 32);
	} else {
		return -1;
	}
	coff = (opts2 & TX_TCP_CS) ? 16 : 6;
	if (l4len < coff + 2 || l4 + l4len > len)
		return -1;
	sum += proto + l4len;
	f[l4 + coff] = f[l4 + coff + 1] = 0;
	sum = csum_add(sum, f + l4, l4len);
	{
		uint16_t c = csum_fold(sum);

		if (c == 0 && !(opts2 & TX_TCP_CS))
			c = 0xffff;
		f[l4 + coff] = c >> 8;
		f[l4 + coff + 1] = c & 0xff;
	}
	return 0;
}

static void tx_frame(struct ure *u, const uint8_t *p, int len, uint32_t opts2,
		     int send)
{
	uint8_t f[9300];
	int n = len;

	memcpy(f, p, len);
	if (tx_offload(u, f, n, opts2) < 0) {
		violation(u, V_TX_CSUM, "TX checksum offload request opts2 "
			  "0x%08x does not match the frame", opts2);
		return;
	}
	if (opts2 & TX_VLAN) {
		uint16_t tci = ((opts2 & 0xff) << 8) | ((opts2 >> 8) & 0xff);

		memmove(f + 16, f + 12, n - 12);
		f[12] = 0x81; f[13] = 0x00;
		f[14] = tci >> 8; f[15] = tci & 0xff;
		n += 4;
	}
	if (n < 60) {
		memset(f + n, 0, 60 - n);
		n = 60;
	}
	if (!send)
		return;
	u->dev.tx_frames++;
	if (u->dev.wire_tx)
		u->dev.wire_tx(u->dev.wire_ctx, f, n);
}

static int ure_out(model_usbdev_t *d, int ep, const uint8_t *data, int len)
{
	struct ure *u = d->priv;
	int off = 0, te, send, maxlen = u->chip == 0x8153 ? 9212 : 1518;

	if (ep != EP_BOUT)
		return MODEL_USBDEV_STALL;
	if (!u->configured) {
		violation(u, V_UNCONF, "bulk transfer while not configured");
		return MODEL_USBDEV_STALL;
	}
	if (u->halt_out)
		return MODEL_USBDEV_STALL;
	if (len == 0)
		return 0;
	te = !!(u->reg[SP_PLA][R_CR] & CR_TE);
	if (!te)
		violation(u, V_TX_TE_OFF, "bulk OUT data while PLA_CR.TE is "
			  "off: dropped");
	send = te && u->link;
	while (off < len) {
		uint32_t o1, o2;
		int flen;

		if (len - off < 8) {
			violation(u, V_TX_DESC, "TX transfer of %d bytes ends "
				  "with %d bytes, too short for a descriptor",
				  len, len - off);
			break;
		}
		o1 = le32(data + off);
		o2 = le32(data + off + 4);
		flen = o1 & TX_LEN_MASK;
		if ((o1 & (TX_FS | TX_LS)) != (TX_FS | TX_LS)) {
			violation(u, V_TX_FSLS, "TX descriptor opts1 0x%08x "
				  "without TX_FS|TX_LS", o1);
			break;
		}
		if (o1 & (TX_GTSENDV4 | TX_GTSENDV6)) {
			violation(u, V_TX_TSO, "TX descriptor asks for TSO "
				  "(opts1 0x%08x): not modelled, dropped", o1);
			if (flen == 0 || off + 8 + flen > len)
				break;
			off = (off + 8 + flen + 3) & ~3;
			continue;
		}
		if (flen < 14 || flen > maxlen) {
			violation(u, V_TX_LEN, "TX descriptor length %d out "
				  "of range (14..%d)", flen, maxlen);
			break;
		}
		if (off + 8 + flen > len) {
			violation(u, V_TX_OVERRUN, "TX descriptor length %d "
				  "runs past the %d-byte transfer", flen, len);
			break;
		}
		tx_frame(u, data + off + 8, flen, o2, send);
		off = (off + 8 + flen + 3) & ~3;
	}
	return 0;
}

/* ----------------------------------------------------------------- */
/* RX */

static void rx_flush(struct ure *u)
{
	while (u->qcount) {
		free(u->q[u->qhead].data);
		u->qhead = (u->qhead + 1) % RXQ_MAX;
		u->qcount--;
	}
	u->qbytes = 0;
}

static int rx_accept(struct ure *u, const uint8_t *f)
{
	uint8_t rcr = u->reg[SP_PLA][R_RCR];
	static const uint8_t bc[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

	if (!memcmp(f, bc, 6))
		return !!(rcr & RCR_AB);
	if (f[0] & 1) {
		int n;

		if (!(rcr & RCR_AM))
			return 0;
		n = mc_hash_bit(f);
		return !!(u->reg[SP_PLA][R_MAR + 7 - n / 8] & (1 << (n & 7)));
	}
	if (rcr & RCR_AAP)
		return 1;
	return (rcr & RCR_APM) && !memcmp(f, u->reg[SP_PLA] + R_IDR, 6);
}

static int ure_wire_rx(model_usbdev_t *d, const uint8_t *frame, int len)
{
	struct ure *u = d->priv;
	struct rxent *e;
	int n = len < 60 ? 60 : len, crcerr = 0;
	int maxlen = u->chip == 0x8153 ? 9212 : 1522;
	uint32_t opts2 = 0;
	uint8_t *buf;

	if (len < 14 || len > maxlen) {
		d->rx_filtered++;
		return -1;
	}
	if (!u->link || !(u->reg[SP_PLA][R_CR] & CR_RE)) {
		d->rx_off++;
		return -1;
	}
	if (!rx_accept(u, frame)) {
		d->rx_filtered++;
		return -1;
	}
	crcerr = u->crc_error_next;
	if (u->qcount == RXQ_MAX ||
	    u->qbytes + RX_DESC_LEN + n + 4 + 7 > RXBUF_BYTES) {
		d->rx_overflow++;
		return -1;
	}
	buf = calloc(1, n);
	if (!buf) {
		d->rx_overflow++;
		return -1;
	}
	memcpy(buf, frame, len);
	if ((rd16(u, SP_PLA, R_CPCR) & CPCR_RX_VLAN) && n >= 18 &&
	    buf[12] == 0x81 && buf[13] == 0x00) {
		opts2 = RX_VLAN | buf[14] | (buf[15] << 8);
		memmove(buf + 12, buf + 16, n - 16);
		n -= 4;
	}
	u->crc_error_next = 0;
	e = &u->q[(u->qhead + u->qcount) % RXQ_MAX];
	e->len = n;
	e->data = buf;
	e->opts1x = crcerr ? RX_CRC_BIT : 0;
	e->opts2 = opts2;
	u->qcount++;
	u->qbytes += RX_DESC_LEN + n + 4 + 7;
	d->rx_frames++;
	return 0;
}

static int ent_size(const struct rxent *e)
{
	return RX_DESC_LEN + e->len + 4;
}

/* build the next aggregate (at most max bytes, or one frame) in stage */
static int rx_build(struct ure *u, int max)
{
	int off = 0, need = 0, i;

	if (!u->qcount)
		return 0;
	/* size it */
	for (i = 0; i < u->qcount; i++) {
		const struct rxent *e = &u->q[(u->qhead + i) % RXQ_MAX];
		int start = (off + 7) & ~7;

		if (i > 0 && start + ent_size(e) > max)
			break;
		off = start + ent_size(e);
	}
	need = off;
	if (need > u->stage_cap) {
		uint8_t *nb = realloc(u->stage, need);

		if (!nb)
			return 0;
		u->stage = nb;
		u->stage_cap = need;
	}
	memset(u->stage, 0, need);
	off = 0;
	while (u->qcount && off < need) {
		struct rxent *e = &u->q[u->qhead];
		uint8_t *p;
		uint32_t fcs;

		off = (off + 7) & ~7;
		p = u->stage + off;
		put_le32(p, (uint32_t)(e->len + 4) | e->opts1x);
		put_le32(p + 4, e->opts2);
		memcpy(p + RX_DESC_LEN, e->data, e->len);
		fcs = eth_fcs(e->data, e->len);
		if (e->opts1x & RX_CRC_BIT)
			fcs ^= 0xa5a5a5a5u;
		put_le32(p + RX_DESC_LEN + e->len, fcs);
		off += ent_size(e);
		u->qbytes -= RX_DESC_LEN + e->len + 4 + 7;
		free(e->data);
		e->data = NULL;
		u->qhead = (u->qhead + 1) % RXQ_MAX;
		u->qcount--;
	}
	u->stage_len = off;
	u->stage_off = 0;
	return off;
}

static int ure_in(model_usbdev_t *d, int ep, uint8_t *data, int max)
{
	struct ure *u = d->priv;
	int n;

	if (ep != EP_BIN && ep != EP_INTR)
		return MODEL_USBDEV_STALL;
	if (!u->configured) {
		violation(u, V_UNCONF, "IN transfer while not configured");
		return MODEL_USBDEV_STALL;
	}
	if (ep == EP_INTR) {
		uint8_t st[INTR_MPS];

		if (!u->intr_pending)
			return MODEL_USBDEV_NAK;
		u->intr_pending = 0;
		put_le16(st, u->link ? INTR_LINK : 0);
		n = max < INTR_MPS ? max : INTR_MPS;
		memcpy(data, st, n);
		return n;
	}
	if (u->halt_in)
		return MODEL_USBDEV_STALL;
	if (max <= 0)
		return 0;
	if (u->stage_off >= u->stage_len) {
		if (!(u->reg[SP_PLA][R_CR] & CR_RE))
			return MODEL_USBDEV_NAK;
		if (rx_build(u, max) == 0)
			return MODEL_USBDEV_NAK;
	}
	n = u->stage_len - u->stage_off;
	if (n > max)
		n = max;
	memcpy(data, u->stage + u->stage_off, n);
	u->stage_off += n;
	return n;
}

/* ----------------------------------------------------------------- */
/* the rest of the ops */

static void ure_reset(model_usbdev_t *d)
{
	struct ure *u = d->priv;

	u->configured = 0;
	u->halt_in = u->halt_out = 0;
	u->remote_wakeup = u->u1_en = u->u2_en = 0;
	u->stage_len = u->stage_off = 0;
}

static void ure_tick(model_usbdev_t *d, uint64_t now_ms)
{
	struct ure *u = d->priv;

	u->now = now_ms;
	phy_eval(u);
}

static void ure_set_link(model_usbdev_t *d, int up)
{
	struct ure *u = d->priv;

	up = !!up;
	if (u->cable == up)
		return;
	u->cable = up;
	u->timer_on = 0;
	phy_eval(u);
}

static int ure_ctl(model_usbdev_t *d, const char *cmd)
{
	struct ure *u = d->priv;
	unsigned long v;

	if (!strcmp(cmd, "help")) {
		fprintf(stderr,
			"[" URE_TAG "] ctl: help | stall_in | stall_out | "
			"rx_crc_error | fifo_never_empty | ll_never_ready | "
			"ready_delay=N | partner=1000|100|10 | version=0xNNNN\n");
		return 0;
	}
	if (!strcmp(cmd, "stall_in")) {
		u->halt_in = 1;
		return 0;
	}
	if (!strcmp(cmd, "stall_out")) {
		u->halt_out = 1;
		return 0;
	}
	if (!strcmp(cmd, "rx_crc_error")) {
		u->crc_error_next = 1;
		return 0;
	}
	if (!strcmp(cmd, "fifo_never_empty")) {
		u->fifo_never_empty = 1;
		return 0;
	}
	if (!strcmp(cmd, "ll_never_ready")) {
		u->ll_never_ready = 1;
		return 0;
	}
	if (!strncmp(cmd, "ready_delay=", 12)) {
		u->ready_delay = (int)strtoul(cmd + 12, NULL, 0);
		return 0;
	}
	if (!strncmp(cmd, "partner=", 8)) {
		v = strtoul(cmd + 8, NULL, 0);
		if (v != 1000 && v != 100 && v != 10)
			return -1;
		u->partner = (int)v;
		if (u->link) {
			phy_restart(u);
			phy_eval(u);
		}
		return 0;
	}
	if (!strncmp(cmd, "version=", 8)) {
		u->version = (uint16_t)strtoul(cmd + 8, NULL, 0);
		return 0;
	}
	return -1;
}

static void ure_destroy(model_usbdev_t *d)
{
	struct ure *u;
	int i;

	if (!d)
		return;
	u = d->priv;
	rx_flush(u);
	for (i = 0; i < 3; i++)
		free(u->reg[i]);
	free(u->seen[0]);
	free(u->seen[1]);
	free(u->stage);
	free(u);
}

static const struct model_usbdev_ops ure_ops = {
	.name = URE_TAG,
	.control = ure_control,
	.out = ure_out,
	.in = ure_in,
	.reset = ure_reset,
	.tick = ure_tick,
	.wire_rx = ure_wire_rx,
	.set_link = ure_set_link,
	.ctl = ure_ctl,
	.destroy = ure_destroy,
};

model_usbdev_t *model_usbdev_rtl815x_new(int chip, int speed, const uint8_t mac[6])
{
	static const uint8_t defmac[6] = { 0x00, 0xe0, 0x4c, 0x36, 0x01, 0x53 };
	struct ure *u;
	int i;

	if (chip == 0x8152) {
		if (speed != MODEL_USBDEV_FULL && speed != MODEL_USBDEV_HIGH)
			return NULL;
	} else if (chip == 0x8153) {
		if (speed != MODEL_USBDEV_HIGH && speed != MODEL_USBDEV_SUPER)
			return NULL;
	} else {
		return NULL;
	}
	u = calloc(1, sizeof(*u));
	if (!u)
		return NULL;
	for (i = 0; i < 3; i++)
		u->reg[i] = calloc(1, 65536);
	u->seen[0] = calloc(1, 4096);
	u->seen[1] = calloc(1, 4096);
	/* INTEGRATOR'S FIX: the cable is plugged in at power-on (it was
	   left 0 by calloc, so no link came up until set_link(1)) */
	u->cable = 1;
	if (!u->reg[0] || !u->reg[1] || !u->reg[2] || !u->seen[0] ||
	    !u->seen[1]) {
		u->dev.priv = u;
		ure_destroy(&u->dev);
		return NULL;
	}
	u->dev.ops = &ure_ops;
	u->dev.priv = u;
	u->dev.speed = speed;
	u->chip = chip;
	u->version = chip == 0x8153 ? 0x5c20 : 0x4c10;
	memcpy(u->mac, mac ? mac : defmac, 6);
	u->trace = getenv("MODEL_URE_TRACE") != NULL;
	u->partner = 1000;

	/* power-on register state */
	memcpy(u->reg[SP_PLA] + R_IDR, u->mac, 6);
	memcpy(u->reg[SP_PLA] + R_BACKUP, u->mac, 6);
	u->bmcr_default = chip == 0x8153 ? 0x1140 : 0x3100;
	wr16(u, SP_OCP, O_MII, u->bmcr_default);
	wr16(u, SP_OCP, O_MII + 2 * 2, 0x001c);
	wr16(u, SP_OCP, O_MII + 3 * 2, 0xc800);
	wr16(u, SP_OCP, O_MII + 4 * 2, 0x05e1);
	wr16(u, SP_OCP, O_MII + 9 * 2, chip == 0x8153 ? 0x0200 : 0);
	return &u->dev;
}
