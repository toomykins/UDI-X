/*
 * tests/models/usb/usbdev_cdc.c -- a model of a USB CDC Ethernet
 * device function, CDC-ECM or CDC-NCM, for the host harness: the test
 * oracle for a CDC Ethernet class driver.  Interface: usbdev.h
 * (model_usbdev_cdc_new(MODEL_CDC_ECM | MODEL_CDC_NCM, speed, mac)).
 *
 * INDEPENDENT CHECK: written only from the public specifications -- USB
 * 2.0 ch. 9 (standard requests and descriptors, 9.4 / 9.6), USB CDC 1.2
 * (class/functional descriptors 5.2.3, Header / Union functional
 * descriptors), CDC ECM 1.2 (Ethernet Networking functional descriptor
 * 5.4, data interface alternate settings 3.3 / 5.3, segment delineation
 * by short packets 3.3.1, requests 6.2 SetEthernetMulticastFilters /
 * SetEthernetPacketFilter / GetEthernetStatistic, notifications 6.3
 * NetworkConnection / ConnectionSpeedChange) and CDC NCM 1.0 (NTB16
 * structures 3.2 / 3.3, NTB parameters 6.2.1, NCM functional descriptor
 * 5.2.1, requests 6.2, data interface alternate settings and function
 * reset 7.2, notification ordering 7.1).  No driver or emulator source
 * was read.  Where the specs leave freedom the model picks one behaviour
 * and marks it DECIDED.
 *
 * Descriptors (speed fixed at creation; bulk MPS 64 full / 512 high):
 *   device  bcdUSB 0x0200, class 02/00/00 at device level (no IAD),
 *           bMaxPacketSize0 64, VID 0x1d6b, PID 0x0103 (ECM) / 0x0104
 *           (NCM), bcdDevice 0x0100, iManufacturer 1, iProduct 2,
 *           iSerialNumber 3, one configuration.
 *   strings 0 langid table {0x0409}; 1 "UDI-X test"; 2 "CDC ECM test
 *           function" / "CDC NCM test function"; 3 "UX" + 12 hex digits
 *           of the MAC; 4 iMACAddress: the MAC as 12 uppercase hex
 *           digits.  Any langid is accepted.  Other indexes STALL.
 *   config  value 1, bmAttributes 0x80 (bus powered, no remote wakeup),
 *           bMaxPower 50 (100 mA), 2 interfaces:
 *           IF 0 alt 0  Communications 02 / 06 (ECM) or 0D (NCM) / 00,
 *             Header (bcdCDC 0x0120), Union (master 0, slave 1),
 *             Ethernet Networking (iMACAddress 4, bmEthernetStatistics 0,
 *             wMaxSegmentSize 1514, wNumberMCFilters 16 (bit 15 clear:
 *             perfect filtering), bNumberPowerFilters 0),
 *             NCM only: NCM functional (bcdNcmVersion 0x0100,
 *             bmNetworkCapabilities 0x09 = D0 SetEthernetPacketFilter +
 *             D3 Get/SetMaxDatagramSize),
 *             endpoint 0x81 interrupt, MPS 16, bInterval 32 (full speed,
 *             32 ms) / 9 (high speed, 2^8 microframes = 32 ms);
 *           IF 1 alt 0  Data 0A/00/00 (ECM) or 0A/00/01 (NCM), no
 *             endpoints;
 *           IF 1 alt 1  same class, endpoints 0x82 bulk IN, 0x02 bulk OUT.
 *   At high speed the device qualifier and the other-speed configuration
 *   (the full speed layout) are answered; at full speed the model is a
 *   full-speed-only device and both STALL (USB 2.0 9.6.2).  No BOS.
 *
 * Standard requests: GET_STATUS (device 0, interface 0, endpoint halt
 * bit), CLEAR/SET_FEATURE(ENDPOINT_HALT) on 0x81/0x82/0x02, GET_DESCRIPTOR
 * (truncated to wLength), GET/SET_CONFIGURATION (value 0 or 1, else
 * STALL), GET/SET_INTERFACE, SET_ADDRESS (accepted, never expected).
 * DEVICE_REMOTE_WAKEUP, TEST_MODE, SET_DESCRIPTOR, SYNCH_FRAME and
 * anything unknown STALL.  Requests needing the configured state STALL
 * in the address state.
 *
 * Class requests (0x21 / 0xA1 to interface 0; anything else STALLs):
 *   0x40 SET_ETHERNET_MULTICAST_FILTERS  wValue = N <= 16, wLength N*6
 *        (mismatch: violation + STALL; N > 16 STALL).  Replaces the list.
 *   0x43 SET_ETHERNET_PACKET_FILTER  wLength 0; bits PROMISCUOUS 0x01,
 *        ALL_MULTICAST 0x02, DIRECTED 0x04, BROADCAST 0x08, MULTICAST
 *        0x10; reserved bits: violation, ignored.
 *   0x41 / 0x42 / 0x44 (power filters, statistics) STALL.
 *   NCM only:
 *   0x80 GET_NTB_PARAMETERS (28 bytes): bmNtbFormatsSupported 0x0001
 *        (NTB16 only), dwNtbInMaxSize 16384, wNdpInDivisor 4,
 *        wNdpInPayloadRemainder 0, wNdpInAlignment 4, dwNtbOutMaxSize
 *        16384, wNdpOutDivisor 4, wNdpOutPayloadRemainder 0,
 *        wNdpOutAlignment 4, wNtbOutMaxDatagrams 32.
 *   0x83 GET_NTB_FORMAT (2 bytes) / 0x84 SET_NTB_FORMAT: 0 (NTB16) ok;
 *        1 (NTB32) STALLs (not supported); issued while the data
 *        interface is in alt 1: violation + STALL (NCM 6.2.5 allows it
 *        only in alt 0).
 *   0x85 GET_NTB_INPUT_SIZE (4 bytes) / 0x86 SET_NTB_INPUT_SIZE: wLength
 *        4 (the 8-byte form needs capability D5, not advertised: STALL);
 *        2048 <= value <= 16384 else STALL.  DECIDED: values above
 *        dwNtbInMaxSize STALL too (rather than being clamped).
 *   0x87 GET_MAX_DATAGRAM_SIZE / 0x88 SET_MAX_DATAGRAM_SIZE (2 bytes):
 *        14..1514 else STALL; limits datagrams both ways.
 *   0x81/0x82 (net address), 0x89/0x8A (CRC mode): STALL (not advertised).
 *
 * Function state and resets:
 *   - SET_CONFIGURATION, a bus reset, and selecting data alt 0 reset the
 *     function: packet filter to the default, multicast list emptied,
 *     receive queue and partial transfers flushed, pending notifications
 *     dropped; NCM also NTB format NTB16, NTB input size 16384, max
 *     datagram size 1514 (NCM 7.2; ECM 3.3: alt 0 = no traffic and
 *     filters back to default).  Selecting alt 1 keeps what the host set
 *     in alt 0 and clears the bulk endpoint halts (USB 2.0 9.4.10).
 *   - DECIDED, default packet filter = DIRECTED | BROADCAST |
 *     ALL_MULTICAST (0x0E).  ECM 1.2 does not spell out a power-on
 *     default; the model uses what a host that never sends
 *     SetEthernetPacketFilter needs to work (unicast, ARP broadcast,
 *     IPv6 neighbour discovery multicast) and keeps PROMISCUOUS off.
 *     MULTICAST with an empty list passes no multicast (perfect filter:
 *     nothing to match).  PROMISCUOUS passes everything; filter 0 turns
 *     the receiver off (counted in rx_off).
 *
 * Notifications (interrupt IN 0x81, header bmRequestType 0xA1, wIndex 0):
 *   CONNECTION_SPEED_CHANGE (0x2A, 8 data bytes DLBitRate, ULBitRate)
 *   then NETWORK_CONNECTION (0x00, wValue 1 up / 0 down), in that order
 *   (NCM 7.1), queued when the data interface is set to alt 1 and on every
 *   set_link() change while it is in alt 1.  Rates 100 Mbit/s each way
 *   when up; DECIDED: 0 / 0 when down.  At most 8 queued (oldest dropped).
 *   The link starts up.
 *
 * Data path, ECM: OUT frames are the concatenation of out() calls up to a
 * call whose length is not a multiple of the MPS, or a 0-length call
 * (ZLP).  < 14 or > 1514 bytes: violation, dropped.  A lone ZLP (no
 * frame in progress): violation (empty segment).  IN: one received frame
 * per host transfer.  in() returning ends the host transfer, which on a
 * wire equals "frame + ZLP" when the frame is a multiple of the MPS and
 * shorter than the host's buffer; so the model simply returns the frame.
 * When the host asks for fewer bytes than remain, it gets max bytes and
 * the rest in later calls if max is a multiple of the MPS; if not, that
 * is babble on a real bus: violation, the rest of the frame is dropped.
 *
 * Data path, NCM: OUT: an NTB is the concatenation of out() calls up to a
 * short packet, a ZLP, or exactly dwNtbOutMaxSize bytes (NCM 3.8: no ZLP
 * needed then; a ZLP that follows anyway is accepted silently).  Checks:
 * NTH16 signature "NCMH" ("ncmh" = NTB32: violation), wHeaderLength 12,
 * wBlockLength (0 = the transfer length) <= dwNtbOutMaxSize and == the
 * transfer length -- DECIDED: shorter than the transfer is a violation
 * but the block is still parsed, longer drops the NTB; wNdpIndex != 0,
 * multiple of wNdpOutAlignment, in bounds; NDP16 chain: "NCM0" ("NCM1" =
 * CRC mode, never enabled: violation, NDP dropped), wLength >= 16 and
 * multiple of 4, in bounds, entries up to the first one with a 0 index
 * or length (none: violation), chain of at most 16 NDPs.  Per datagram:
 * index/length in the block (else violation, skipped), length 14..max
 * datagram size (else violation, skipped), index % wNdpOutDivisor ==
 * wNdpOutPayloadRemainder -- DECIDED: violation but still delivered; more
 * than wNtbOutMaxDatagrams (32) in one NTB: violation, the excess dropped.
 * wSequence is not checked.  Any violation in the NTH or an NDP header
 * drops the rest of the NTB (datagrams already delivered stay sent).
 * IN: one NTB16 per in() call: NTH16, datagrams from offset 12 each at
 * index % 4 == 0, then the NDP16 ("NCM0", aligned to 4, 0/0 terminated)
 * after the last datagram; as many queued frames as fit in
 * min(NTB input size, max) -- if one frame does not fit in max, the NTB
 * is built against the NTB input size and handed out in pieces as for
 * ECM.  wSequence counts from 0 per function reset.  No aggregation
 * delay: whatever is queued when the host asks goes in that NTB (use
 * rx_hold to aggregate).  NAK when nothing is queued.
 *
 * wire_rx(): frames < 14 or > max datagram size (1514): rx_filtered.
 * Not configured / data alt 0 / filter 0 / link down: rx_off.  Address
 * filter miss: rx_filtered.  Queue (32 frames) full: rx_overflow.
 * Taken: rx_frames.  Host frames while the link is down are dropped
 * (logged once, no counter).  Traffic to bulk endpoints when the data
 * interface is not in alt 1 (or unconfigured): violation + STALL.
 *
 * ctl commands:
 *   help        list the commands (stdout)
 *   stall_in    halt bulk IN 0x82 until CLEAR_FEATURE(ENDPOINT_HALT)
 *   stall_out   halt bulk OUT 0x02 likewise (a halt clear also discards
 *               a partial OUT frame/NTB and a partly read IN one)
 *   stall_int   halt interrupt IN 0x81 likewise
 *   rx_hold     NAK bulk IN (frames keep queueing) ...
 *   rx_release  ... until this; lets several frames share one NTB
 *               (rx_hold survives resets: it is a test control)
 *   link_up / link_down   same as set_link(1 / 0)
 *   notify      queue the speed + connection notifications again
 *   status      print the state to stderr
 *
 * Simplifications: no remote wakeup, no power filters, no statistics, no
 * encapsulated commands, no NetAddress / CRC mode / 8-byte input size;
 * NTB32 not supported; data toggles are not modelled (CLEAR_FEATURE just
 * clears the halt); tick() only records the time (nothing is timed);
 * counters survive resets.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#include "usbdev.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ETH_HLEN	14
#define ETH_MAXF	1514
#define RXQ_LEN		32
#define MC_MAX		16
#define NOTQ_LEN	8
#define LINK_BPS	100000000u

#define NTB_IN_MAX	16384
#define NTB_OUT_MAX	16384
#define NTB_IN_MIN	2048
#define NDP_IN_DIV	4
#define NDP_IN_REM	0
#define NDP_IN_ALIGN	4
#define NDP_OUT_DIV	4
#define NDP_OUT_REM	0
#define NDP_OUT_ALIGN	4
#define NTB_OUT_MAXDG	32
#define NDP_CHAIN_MAX	16

#define SIG_NTH16	0x484D434Eu	/* "NCMH" */
#define SIG_NTH32	0x686D636Eu	/* "ncmh" */
#define SIG_NDP16_0	0x304D434Eu	/* "NCM0" */
#define SIG_NDP16_1	0x314D434Eu	/* "NCM1" */

#define PF_PROMISC	0x01
#define PF_ALLMULTI	0x02
#define PF_DIRECTED	0x04
#define PF_BROADCAST	0x08
#define PF_MULTICAST	0x10
#define PF_DEFAULT	(PF_DIRECTED | PF_BROADCAST | PF_ALLMULTI)

#define STR_MANUF	1
#define STR_PRODUCT	2
#define STR_SERIAL	3
#define STR_MAC		4

#define NCM_CAPS	0x09	/* D0 packet filter, D3 max datagram size */

enum {
	V_NOT_ACTIVE, V_EMPTY_FRAME, V_SHORT_FRAME, V_LONG_FRAME, V_BABBLE,
	V_IN_ZERO, V_NTB_OVERSIZE, V_NTB_SHORT, V_NTH_SIG, V_NTB32, V_NTH_HLEN,
	V_NTH_BLKLEN, V_NDP_INDEX, V_NDP_ALIGN, V_NDP_SIG, V_NDP_CRC,
	V_NDP_LEN, V_NDP_NOTERM, V_NDP_CHAIN, V_DG_BOUNDS, V_DG_ALIGN,
	V_DG_LEN, V_DG_COUNT, V_REQ_LEN, V_FILTER_RSVD, V_FORMAT_ALT1,
	V_COUNT
};

struct cdc {
	model_usbdev_t dev;
	int ncm;
	int mps;
	const char *tag;
	uint8_t mac[6];
	uint64_t now;

	int configured;
	int data_alt;
	int halt_in, halt_out, halt_int;
	int link_up;
	int rx_hold;

	uint8_t filter;
	int n_mc;
	uint8_t mc[MC_MAX][6];

	int ntb_format;			/* 0 NTB16 */
	uint32_t ntb_in_size;
	uint16_t max_dgram;
	uint16_t in_seq;

	uint8_t rxq[RXQ_LEN][ETH_MAXF];
	int rxq_len[RXQ_LEN];
	int rxq_head, rxq_count;

	uint8_t inbuf[NTB_IN_MAX];
	int in_len, in_off;

	uint8_t outbuf[NTB_OUT_MAX];
	int out_len, out_over, out_after_max;

	uint8_t notq[NOTQ_LEN][16];
	int notq_len[NOTQ_LEN];
	int notq_head, notq_count, not_off;

	int vlogged[V_COUNT];
	int linkdrop_logged;
};

static struct cdc *C(model_usbdev_t *d) { return d->priv; }

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
	    (uint32_t)p[3] << 24;
}
static void put16(uint8_t *p, unsigned v) { p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; }
static void put32(uint8_t *p, uint32_t v)
{
	p[0] = v & 0xff; p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff; p[3] = (v >> 24) & 0xff;
}
static int imin(int a, int b) { return a < b ? a : b; }

__attribute__((format(printf, 3, 4)))
static void viol(struct cdc *c, int kind, const char *fmt, ...)
{
	va_list ap;

	c->dev.violations++;
	if (c->vlogged[kind])
		return;
	c->vlogged[kind] = 1;
	fprintf(stderr, "[%s] VIOLATION: ", c->tag);
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
	fputc('\n', stderr);
}

/* ---------------------------------------------------------------- state */

static void flush_data(struct cdc *c)
{
	c->rxq_head = c->rxq_count = 0;
	c->in_len = c->in_off = 0;
	c->out_len = c->out_over = c->out_after_max = 0;
}

static void flush_notif(struct cdc *c)
{
	c->notq_head = c->notq_count = c->not_off = 0;
}

static void func_defaults(struct cdc *c)
{
	c->filter = PF_DEFAULT;
	c->n_mc = 0;
	c->ntb_format = 0;
	c->ntb_in_size = NTB_IN_MAX;
	c->max_dgram = ETH_MAXF;
	c->in_seq = 0;
	flush_data(c);
	flush_notif(c);
}

static void queue_notif(struct cdc *c, uint8_t code, uint16_t value,
			const uint8_t *data, int dlen)
{
	int slot;
	uint8_t *n;

	if (c->notq_count == NOTQ_LEN) {	/* drop the oldest */
		c->notq_head = (c->notq_head + 1) % NOTQ_LEN;
		c->notq_count--;
		c->not_off = 0;
	}
	slot = (c->notq_head + c->notq_count) % NOTQ_LEN;
	n = c->notq[slot];
	n[0] = 0xA1;
	n[1] = code;
	put16(n + 2, value);
	put16(n + 4, 0);
	put16(n + 6, (unsigned)dlen);
	if (dlen)
		memcpy(n + 8, data, (size_t)dlen);
	c->notq_len[slot] = 8 + dlen;
	c->notq_count++;
}

static void send_link_state(struct cdc *c)
{
	uint8_t rates[8];
	uint32_t bps = c->link_up ? LINK_BPS : 0;

	if (!c->configured || c->data_alt != 1)
		return;
	put32(rates, bps);
	put32(rates + 4, bps);
	queue_notif(c, 0x2A, 0, rates, 8);		/* CONNECTION_SPEED_CHANGE */
	queue_notif(c, 0x00, c->link_up ? 1 : 0, NULL, 0); /* NETWORK_CONNECTION */
}

static int active(struct cdc *c)
{
	return c->configured && c->data_alt == 1;
}

/* ---------------------------------------------------------- descriptors */

static int build_device(struct cdc *c, uint8_t *b)
{
	static const uint8_t t[18] = {
		18, 1, 0x00, 0x02, 0x02, 0x00, 0x00, 64,
		0x6b, 0x1d, 0x00, 0x00, 0x00, 0x01,
		STR_MANUF, STR_PRODUCT, STR_SERIAL, 1
	};
	memcpy(b, t, 18);
	put16(b + 10, c->ncm ? 0x0104 : 0x0103);
	return 18;
}

static int build_config(struct cdc *c, uint8_t *b, int hs, uint8_t type)
{
	int n = 0, mps = hs ? 512 : 64;
	uint8_t dproto = c->ncm ? 0x01 : 0x00;

#define D(...) do { const uint8_t x_[] = { __VA_ARGS__ }; \
	memcpy(b + n, x_, sizeof x_); n += (int)sizeof x_; } while (0)
	D(9, type, 0, 0, 2, 1, 0, 0x80, 50);
	D(9, 4, 0, 0, 1, 0x02, c->ncm ? 0x0D : 0x06, 0x00, 0);
	D(5, 0x24, 0x00, 0x20, 0x01);			/* Header */
	D(5, 0x24, 0x06, 0, 1);				/* Union */
	D(13, 0x24, 0x0F, STR_MAC, 0, 0, 0, 0,		/* Ethernet */
	  ETH_MAXF & 0xff, ETH_MAXF >> 8, MC_MAX, 0, 0);
	if (c->ncm)
		D(6, 0x24, 0x1A, 0x00, 0x01, NCM_CAPS);	/* NCM */
	D(7, 5, 0x81, 0x03, 16, 0, hs ? 9 : 32);
	D(9, 4, 1, 0, 0, 0x0A, 0x00, dproto, 0);
	D(9, 4, 1, 1, 2, 0x0A, 0x00, dproto, 0);
	D(7, 5, 0x82, 0x02, mps & 0xff, mps >> 8, 0);
	D(7, 5, 0x02, 0x02, mps & 0xff, mps >> 8, 0);
#undef D
	put16(b + 2, (unsigned)n);
	return n;
}

static int build_string(struct cdc *c, int idx, uint8_t *b)
{
	char s[40];
	int i, n;

	switch (idx) {
	case 0:
		b[0] = 4; b[1] = 3; put16(b + 2, 0x0409);
		return 4;
	case STR_MANUF:
		snprintf(s, sizeof s, "UDI-X test");
		break;
	case STR_PRODUCT:
		snprintf(s, sizeof s, "CDC %s test function",
			 c->ncm ? "NCM" : "ECM");
		break;
	case STR_SERIAL:
	case STR_MAC:
		snprintf(s, sizeof s, "%s%02X%02X%02X%02X%02X%02X",
			 idx == STR_SERIAL ? "UX" : "",
			 c->mac[0], c->mac[1], c->mac[2], c->mac[3],
			 c->mac[4], c->mac[5]);
		break;
	default:
		return MODEL_USBDEV_STALL;
	}
	n = (int)strlen(s);
	b[0] = (uint8_t)(2 + 2 * n);
	b[1] = 3;
	for (i = 0; i < n; i++)
		put16(b + 2 + 2 * i, (unsigned char)s[i]);
	return 2 + 2 * n;
}

static int get_descriptor(struct cdc *c, uint16_t wValue, uint8_t *out,
			  int wLength)
{
	uint8_t b[256];
	int n, hs = c->dev.speed == MODEL_USBDEV_HIGH;
	int type = wValue >> 8, idx = wValue & 0xff;

	switch (type) {
	case 1:
		n = build_device(c, b);
		break;
	case 2:
		if (idx != 0)
			return MODEL_USBDEV_STALL;
		n = build_config(c, b, hs, 2);
		break;
	case 3:
		n = build_string(c, idx, b);
		if (n < 0)
			return n;
		break;
	case 6:		/* device qualifier */
		if (!hs)
			return MODEL_USBDEV_STALL;
		b[0] = 10; b[1] = 6; put16(b + 2, 0x0200);
		b[4] = 0x02; b[5] = 0; b[6] = 0; b[7] = 64; b[8] = 1; b[9] = 0;
		n = 10;
		break;
	case 7:		/* other speed configuration */
		if (!hs || idx != 0)
			return MODEL_USBDEV_STALL;
		n = build_config(c, b, 0, 7);
		break;
	default:
		return MODEL_USBDEV_STALL;
	}
	n = imin(n, wLength);
	memcpy(out, b, (size_t)n);
	return n;
}

/* -------------------------------------------------------- control pipe */

static int *ep_halt(struct cdc *c, int addr)
{
	if (!c->configured)
		return NULL;
	if (addr == 0x81)
		return &c->halt_int;
	if (c->data_alt != 1)
		return NULL;
	if (addr == 0x82)
		return &c->halt_in;
	if (addr == 0x02)
		return &c->halt_out;
	return NULL;
}

static int std_request(struct cdc *c, const uint8_t *s, uint8_t *data)
{
	uint8_t rt = s[0], req = s[1];
	uint16_t wValue = le16(s + 2), wIndex = le16(s + 4), wLength = le16(s + 6);
	int recip = rt & 0x1f, *h;

	switch (req) {
	case 0:		/* GET_STATUS */
		if (!(rt & 0x80) || wLength < 2)
			return MODEL_USBDEV_STALL;
		data[0] = data[1] = 0;
		if (recip == 0)
			return 2;
		if (recip == 1)
			return c->configured && wIndex < 2 ? 2 : MODEL_USBDEV_STALL;
		if (recip == 2) {
			if ((wIndex & 0x7f) == 0)
				return 2;
			h = ep_halt(c, wIndex & 0xff);
			if (!h)
				return MODEL_USBDEV_STALL;
			data[0] = *h ? 1 : 0;
			return 2;
		}
		return MODEL_USBDEV_STALL;
	case 1:		/* CLEAR_FEATURE */
	case 3:		/* SET_FEATURE */
		if (recip != 2 || wValue != 0)
			return MODEL_USBDEV_STALL;	/* no remote wakeup / test mode */
		if ((wIndex & 0x7f) == 0)
			return 0;
		h = ep_halt(c, wIndex & 0xff);
		if (!h)
			return MODEL_USBDEV_STALL;
		*h = req == 3;
		if (req == 1 && h == &c->halt_out)
			c->out_len = c->out_over = 0;
		if (req == 1 && h == &c->halt_in)
			c->in_len = c->in_off = 0;
		if (req == 1 && h == &c->halt_int)
			c->not_off = 0;
		return 0;
	case 5:		/* SET_ADDRESS */
		return 0;
	case 6:		/* GET_DESCRIPTOR */
		if (rt != 0x80)
			return MODEL_USBDEV_STALL;
		return get_descriptor(c, wValue, data, wLength);
	case 8:		/* GET_CONFIGURATION */
		if (rt != 0x80 || wLength < 1)
			return MODEL_USBDEV_STALL;
		data[0] = c->configured ? 1 : 0;
		return 1;
	case 9:		/* SET_CONFIGURATION */
		if (rt != 0x00 || wValue > 1)
			return MODEL_USBDEV_STALL;
		c->configured = wValue == 1;
		c->data_alt = 0;
		c->halt_in = c->halt_out = c->halt_int = 0;
		func_defaults(c);
		return 0;
	case 10:	/* GET_INTERFACE */
		if (rt != 0x81 || !c->configured || wIndex > 1 || wLength < 1)
			return MODEL_USBDEV_STALL;
		data[0] = wIndex == 1 ? (uint8_t)c->data_alt : 0;
		return 1;
	case 11:	/* SET_INTERFACE */
		if (rt != 0x01 || !c->configured)
			return MODEL_USBDEV_STALL;
		if (wIndex == 0)
			return wValue == 0 ? 0 : MODEL_USBDEV_STALL;
		if (wIndex != 1 || wValue > 1)
			return MODEL_USBDEV_STALL;
		c->data_alt = wValue;
		c->halt_in = c->halt_out = 0;
		if (wValue == 0) {
			func_defaults(c);
		} else {
			c->in_len = c->in_off = 0;
			c->out_len = c->out_over = c->out_after_max = 0;
			send_link_state(c);
		}
		return 0;
	default:
		return MODEL_USBDEV_STALL;
	}
}

static int class_request(struct cdc *c, const uint8_t *s, uint8_t *data)
{
	uint8_t rt = s[0], req = s[1];
	uint16_t wValue = le16(s + 2), wIndex = le16(s + 4), wLength = le16(s + 6);
	int set = rt == 0x21, get = rt == 0xA1;
	uint8_t p[28];
	uint32_t v;

	if ((!set && !get) || wIndex != 0 || !c->configured)
		return MODEL_USBDEV_STALL;

	switch (req) {
	case 0x40:	/* SET_ETHERNET_MULTICAST_FILTERS */
		if (!set || wValue > MC_MAX)
			return MODEL_USBDEV_STALL;
		if (wLength != wValue * 6) {
			viol(c, V_REQ_LEN, "SET_ETHERNET_MULTICAST_FILTERS "
			     "wLength %u for %u filters", wLength, wValue);
			return MODEL_USBDEV_STALL;
		}
		c->n_mc = wValue;
		memcpy(c->mc, data, (size_t)wLength);
		return 0;
	case 0x43:	/* SET_ETHERNET_PACKET_FILTER */
		if (!set)
			return MODEL_USBDEV_STALL;
		if (wLength != 0) {
			viol(c, V_REQ_LEN, "SET_ETHERNET_PACKET_FILTER wLength %u",
			     wLength);
			return MODEL_USBDEV_STALL;
		}
		if (wValue & ~0x1f)
			viol(c, V_FILTER_RSVD, "packet filter 0x%04x sets "
			     "reserved bits", wValue);
		c->filter = wValue & 0x1f;
		return 0;
	}
	if (!c->ncm)
		return MODEL_USBDEV_STALL;

	switch (req) {
	case 0x80:	/* GET_NTB_PARAMETERS */
		if (!get)
			return MODEL_USBDEV_STALL;
		put16(p + 0, 28);
		put16(p + 2, 0x0001);
		put32(p + 4, NTB_IN_MAX);
		put16(p + 8, NDP_IN_DIV);
		put16(p + 10, NDP_IN_REM);
		put16(p + 12, NDP_IN_ALIGN);
		put16(p + 14, 0);
		put32(p + 16, NTB_OUT_MAX);
		put16(p + 20, NDP_OUT_DIV);
		put16(p + 22, NDP_OUT_REM);
		put16(p + 24, NDP_OUT_ALIGN);
		put16(p + 26, NTB_OUT_MAXDG);
		memcpy(data, p, (size_t)imin(28, wLength));
		return imin(28, wLength);
	case 0x83:	/* GET_NTB_FORMAT */
		if (!get || wLength < 2)
			return MODEL_USBDEV_STALL;
		put16(data, (unsigned)c->ntb_format);
		return 2;
	case 0x84:	/* SET_NTB_FORMAT */
		if (!set || wLength != 0 || wValue != 0)
			return MODEL_USBDEV_STALL;	/* NTB32 unsupported */
		if (c->data_alt != 0) {
			viol(c, V_FORMAT_ALT1, "SET_NTB_FORMAT with the data "
			     "interface in alt 1");
			return MODEL_USBDEV_STALL;
		}
		c->ntb_format = 0;
		return 0;
	case 0x85:	/* GET_NTB_INPUT_SIZE */
		if (!get || wLength < 4)
			return MODEL_USBDEV_STALL;
		put32(data, c->ntb_in_size);
		return 4;
	case 0x86:	/* SET_NTB_INPUT_SIZE */
		if (!set)
			return MODEL_USBDEV_STALL;
		if (wLength != 4) {
			viol(c, V_REQ_LEN, "SET_NTB_INPUT_SIZE wLength %u "
			     "(8-byte form not advertised)", wLength);
			return MODEL_USBDEV_STALL;
		}
		v = le32(data);
		if (v < NTB_IN_MIN || v > NTB_IN_MAX)
			return MODEL_USBDEV_STALL;
		c->ntb_in_size = v;
		return 0;
	case 0x87:	/* GET_MAX_DATAGRAM_SIZE */
		if (!get || wLength < 2)
			return MODEL_USBDEV_STALL;
		put16(data, c->max_dgram);
		return 2;
	case 0x88:	/* SET_MAX_DATAGRAM_SIZE */
		if (!set || wLength != 2)
			return MODEL_USBDEV_STALL;
		v = le16(data);
		if (v < ETH_HLEN || v > ETH_MAXF)
			return MODEL_USBDEV_STALL;
		c->max_dgram = (uint16_t)v;
		return 0;
	default:
		return MODEL_USBDEV_STALL;
	}
}

static int cdc_control(model_usbdev_t *d, const uint8_t setup[8], uint8_t *data)
{
	struct cdc *c = C(d);

	switch ((setup[0] >> 5) & 3) {
	case 0:
		return std_request(c, setup, data);
	case 1:
		return class_request(c, setup, data);
	default:
		return MODEL_USBDEV_STALL;
	}
}

/* ------------------------------------------------------------ the wire */

static void to_wire(struct cdc *c, const uint8_t *f, int len)
{
	if (!c->link_up) {
		if (!c->linkdrop_logged)
			fprintf(stderr, "[%s] link down: dropping host frames\n",
				c->tag);
		c->linkdrop_logged = 1;
		return;
	}
	c->dev.tx_frames++;
	if (c->dev.wire_tx)
		c->dev.wire_tx(c->dev.wire_ctx, f, len);
}

static int filter_pass(struct cdc *c, const uint8_t *f)
{
	static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	int i;

	if (c->filter & PF_PROMISC)
		return 1;
	if (!memcmp(f, bcast, 6))
		return !!(c->filter & PF_BROADCAST);
	if (f[0] & 1) {
		if (c->filter & PF_ALLMULTI)
			return 1;
		if (c->filter & PF_MULTICAST)
			for (i = 0; i < c->n_mc; i++)
				if (!memcmp(f, c->mc[i], 6))
					return 1;
		return 0;
	}
	return (c->filter & PF_DIRECTED) && !memcmp(f, c->mac, 6);
}

static int cdc_wire_rx(model_usbdev_t *d, const uint8_t *frame, int len)
{
	struct cdc *c = C(d);
	int slot;

	if (len < ETH_HLEN || len > c->max_dgram) {
		d->rx_filtered++;
		return -1;
	}
	if (!active(c) || c->filter == 0 || !c->link_up) {
		d->rx_off++;
		return -1;
	}
	if (!filter_pass(c, frame)) {
		d->rx_filtered++;
		return -1;
	}
	if (c->rxq_count == RXQ_LEN) {
		d->rx_overflow++;
		return -1;
	}
	slot = (c->rxq_head + c->rxq_count) % RXQ_LEN;
	memcpy(c->rxq[slot], frame, (size_t)len);
	c->rxq_len[slot] = len;
	c->rxq_count++;
	d->rx_frames++;
	return 0;
}

/* ------------------------------------------------------------- NCM OUT */

static void parse_ntb(struct cdc *c, const uint8_t *b, int n)
{
	uint32_t sig;
	int blk, ndp, chain = 0, count = 0;

	if (n < 12) {
		viol(c, V_NTB_SHORT, "NTB of %d bytes, shorter than an NTH16", n);
		return;
	}
	sig = le32(b);
	if (sig == SIG_NTH32) {
		viol(c, V_NTB32, "NTB32 received, NTB16 is selected");
		return;
	}
	if (sig != SIG_NTH16) {
		viol(c, V_NTH_SIG, "NTH16 signature 0x%08x", (unsigned)sig);
		return;
	}
	if (le16(b + 4) != 12) {
		viol(c, V_NTH_HLEN, "NTH16 wHeaderLength %u", le16(b + 4));
		return;
	}
	blk = le16(b + 8);
	if (blk == 0)
		blk = n;
	if (blk > NTB_OUT_MAX || blk > n || blk < 12) {
		viol(c, V_NTH_BLKLEN, "NTH16 wBlockLength %d, transfer %d bytes",
		     blk, n);
		return;
	}
	if (blk < n)
		viol(c, V_NTH_BLKLEN, "NTH16 wBlockLength %d, transfer %d bytes",
		     blk, n);
	ndp = le16(b + 10);
	if (ndp == 0) {
		viol(c, V_NDP_INDEX, "NTH16 wNdpIndex 0");
		return;
	}
	while (ndp != 0) {
		int wlen, p, term = 0;

		if (++chain > NDP_CHAIN_MAX) {
			viol(c, V_NDP_CHAIN, "NDP chain longer than %d",
			     NDP_CHAIN_MAX);
			return;
		}
		if (ndp % NDP_OUT_ALIGN) {
			viol(c, V_NDP_ALIGN, "NDP16 at %d, not a multiple of "
			     "wNdpOutAlignment %d", ndp, NDP_OUT_ALIGN);
			return;
		}
		if (ndp < 12 || ndp + 8 > blk) {
			viol(c, V_NDP_INDEX, "NDP16 at %d outside the %d-byte "
			     "block", ndp, blk);
			return;
		}
		sig = le32(b + ndp);
		if (sig == SIG_NDP16_1) {
			viol(c, V_NDP_CRC, "NDP16 \"NCM1\" (CRC) but CRC mode "
			     "is off");
			return;
		}
		if (sig != SIG_NDP16_0) {
			viol(c, V_NDP_SIG, "NDP16 signature 0x%08x",
			     (unsigned)sig);
			return;
		}
		wlen = le16(b + ndp + 4);
		if (wlen < 16 || wlen % 4 || ndp + wlen > blk) {
			viol(c, V_NDP_LEN, "NDP16 wLength %d at %d (block %d)",
			     wlen, ndp, blk);
			return;
		}
		for (p = ndp + 8; p + 4 <= ndp + wlen; p += 4) {
			int di = le16(b + p), dl = le16(b + p + 2);

			if (di == 0 || dl == 0) {
				term = 1;
				break;
			}
			if (di < 12 || di + dl > blk) {
				viol(c, V_DG_BOUNDS, "datagram %d+%d outside the "
				     "%d-byte block", di, dl, blk);
				continue;
			}
			if (dl < ETH_HLEN || dl > c->max_dgram) {
				viol(c, V_DG_LEN, "datagram of %d bytes", dl);
				continue;
			}
			if (di % NDP_OUT_DIV != NDP_OUT_REM)
				viol(c, V_DG_ALIGN, "datagram index %d breaks "
				     "wNdpOutDivisor %d / remainder %d", di,
				     NDP_OUT_DIV, NDP_OUT_REM);
			if (++count > NTB_OUT_MAXDG) {
				viol(c, V_DG_COUNT, "more than "
				     "wNtbOutMaxDatagrams %d datagrams in an "
				     "NTB", NTB_OUT_MAXDG);
				continue;
			}
			to_wire(c, b + di, dl);
		}
		if (!term)
			viol(c, V_NDP_NOTERM, "NDP16 at %d has no 0 entry", ndp);
		ndp = le16(b + ndp + 6);
	}
}

/* ----------------------------------------------------------- bulk OUT */

static void end_out(struct cdc *c)
{
	if (c->ncm) {
		if (c->out_over)
			viol(c, V_NTB_OVERSIZE, "OUT NTB larger than "
			     "dwNtbOutMaxSize %d", NTB_OUT_MAX);
		else
			parse_ntb(c, c->outbuf, c->out_len);
	} else {
		if (c->out_over)
			viol(c, V_LONG_FRAME, "OUT frame longer than %d bytes",
			     ETH_MAXF);
		else if (c->out_len < ETH_HLEN)
			viol(c, V_SHORT_FRAME, "OUT frame of %d bytes",
			     c->out_len);
		else
			to_wire(c, c->outbuf, c->out_len);
	}
	c->out_len = c->out_over = 0;
}

static int cdc_out(model_usbdev_t *d, int ep, const uint8_t *data, int len)
{
	struct cdc *c = C(d);
	int cap = c->ncm ? NTB_OUT_MAX : ETH_MAXF;

	if (ep != 2 || !active(c)) {
		viol(c, V_NOT_ACTIVE, "OUT to ep %d with the data interface "
		     "not in alt 1", ep);
		return MODEL_USBDEV_STALL;
	}
	if (c->halt_out)
		return MODEL_USBDEV_STALL;
	if (len == 0) {
		if (c->out_len == 0 && !c->out_over) {
			if (c->ncm && c->out_after_max)
				c->out_after_max = 0;	/* allowed, ignored */
			else
				viol(c, V_EMPTY_FRAME, "zero-length packet "
				     "with no %s in progress",
				     c->ncm ? "NTB" : "frame");
			return 0;
		}
		end_out(c);
		return 0;
	}
	c->out_after_max = 0;
	if (c->out_over || c->out_len + len > cap) {
		c->out_over = 1;
	} else {
		memcpy(c->outbuf + c->out_len, data, (size_t)len);
		c->out_len += len;
	}
	if (len % c->mps) {
		end_out(c);
	} else if (c->ncm && !c->out_over && c->out_len == NTB_OUT_MAX) {
		end_out(c);
		c->out_after_max = 1;
	}
	return 0;
}

/* ------------------------------------------------------------ bulk IN */

static int align_rem(int off, int div, int rem)
{
	return off + ((rem - off % div) % div + div) % div;
}

/* the size of an NTB holding the first n queued frames; *starts gets
   their offsets */
static int ntb_layout(struct cdc *c, int n, int *starts, int *ndp_at)
{
	int i, off = 12, ndp;

	for (i = 0; i < n; i++) {
		int slot = (c->rxq_head + i) % RXQ_LEN;

		off = align_rem(off, NDP_IN_DIV, NDP_IN_REM);
		if (starts)
			starts[i] = off;
		off += c->rxq_len[slot];
	}
	ndp = align_rem(off, NDP_IN_ALIGN, 0);
	if (ndp_at)
		*ndp_at = ndp;
	return ndp + 8 + 4 * (n + 1);
}

static void build_ntb(struct cdc *c, int max)
{
	int limit = (int)c->ntb_in_size, n, i, ndp, total;
	int starts[RXQ_LEN];

	if (max < limit && max >= ntb_layout(c, 1, NULL, NULL))
		limit = max;
	for (n = 1; n < c->rxq_count; n++)
		if (ntb_layout(c, n + 1, NULL, NULL) > limit)
			break;
	total = ntb_layout(c, n, starts, &ndp);
	memset(c->inbuf, 0, (size_t)total);
	put32(c->inbuf, SIG_NTH16);
	put16(c->inbuf + 4, 12);
	put16(c->inbuf + 6, c->in_seq++);
	put16(c->inbuf + 8, (unsigned)total);
	put16(c->inbuf + 10, (unsigned)ndp);
	put32(c->inbuf + ndp, SIG_NDP16_0);
	put16(c->inbuf + ndp + 4, (unsigned)(8 + 4 * (n + 1)));
	put16(c->inbuf + ndp + 6, 0);
	for (i = 0; i < n; i++) {
		int slot = c->rxq_head;

		memcpy(c->inbuf + starts[i], c->rxq[slot],
		       (size_t)c->rxq_len[slot]);
		put16(c->inbuf + ndp + 8 + 4 * i, (unsigned)starts[i]);
		put16(c->inbuf + ndp + 10 + 4 * i, (unsigned)c->rxq_len[slot]);
		c->rxq_head = (c->rxq_head + 1) % RXQ_LEN;
		c->rxq_count--;
	}
	c->in_len = total;
	c->in_off = 0;
}

/* hand out (part of) a pending buffer; returns bytes, *done when consumed */
static int chunk(struct cdc *c, const uint8_t *src, int rem, uint8_t *dst,
		 int max, int mps, int *done)
{
	if (max >= rem) {
		memcpy(dst, src, (size_t)rem);
		*done = 1;
		return rem;
	}
	memcpy(dst, src, (size_t)max);
	if (max % mps) {
		viol(c, V_BABBLE, "IN transfer of %d bytes (not a multiple "
		     "of %d) for %d pending bytes: babble", max, mps, rem);
		*done = 1;
	} else {
		*done = 0;
	}
	return max;
}

static int cdc_in(model_usbdev_t *d, int ep, uint8_t *data, int max)
{
	struct cdc *c = C(d);
	int n, done;

	if (ep == 1) {
		uint8_t *nb;

		if (!c->configured) {
			viol(c, V_NOT_ACTIVE, "IN on ep 1 while unconfigured");
			return MODEL_USBDEV_STALL;
		}
		if (c->halt_int)
			return MODEL_USBDEV_STALL;
		if (c->notq_count == 0)
			return MODEL_USBDEV_NAK;
		if (max <= 0) {
			viol(c, V_IN_ZERO, "IN transfer of %d bytes", max);
			return 0;
		}
		nb = c->notq[c->notq_head];
		n = chunk(c, nb + c->not_off,
			  c->notq_len[c->notq_head] - c->not_off, data, max,
			  16, &done);
		if (done) {
			c->notq_head = (c->notq_head + 1) % NOTQ_LEN;
			c->notq_count--;
			c->not_off = 0;
		} else {
			c->not_off += n;
		}
		return n;
	}
	if (ep != 2 || !active(c)) {
		viol(c, V_NOT_ACTIVE, "IN on ep %d with the data interface "
		     "not in alt 1", ep);
		return MODEL_USBDEV_STALL;
	}
	if (c->halt_in)
		return MODEL_USBDEV_STALL;
	if (c->in_len == 0) {
		if (c->rx_hold || c->rxq_count == 0)
			return MODEL_USBDEV_NAK;
		if (max <= 0) {
			viol(c, V_IN_ZERO, "IN transfer of %d bytes", max);
			return 0;
		}
		if (c->ncm) {
			build_ntb(c, max);
		} else {
			int slot = c->rxq_head;

			memcpy(c->inbuf, c->rxq[slot], (size_t)c->rxq_len[slot]);
			c->in_len = c->rxq_len[slot];
			c->in_off = 0;
			c->rxq_head = (c->rxq_head + 1) % RXQ_LEN;
			c->rxq_count--;
		}
	}
	if (max <= 0) {
		viol(c, V_IN_ZERO, "IN transfer of %d bytes", max);
		return 0;
	}
	n = chunk(c, c->inbuf + c->in_off, c->in_len - c->in_off, data, max,
		  c->mps, &done);
	if (done)
		c->in_len = c->in_off = 0;
	else
		c->in_off += n;
	return n;
}

/* ---------------------------------------------------------- the rest */

static void cdc_reset(model_usbdev_t *d)
{
	struct cdc *c = C(d);

	c->configured = 0;
	c->data_alt = 0;
	c->halt_in = c->halt_out = c->halt_int = 0;
	func_defaults(c);
}

static void cdc_tick(model_usbdev_t *d, uint64_t now_ms)
{
	C(d)->now = now_ms;
}

static void cdc_set_link(model_usbdev_t *d, int up)
{
	struct cdc *c = C(d);

	up = !!up;
	if (up == c->link_up)
		return;
	c->link_up = up;
	if (up)
		c->linkdrop_logged = 0;
	send_link_state(c);
}

static int cdc_ctl(model_usbdev_t *d, const char *cmd)
{
	struct cdc *c = C(d);

	if (!strcmp(cmd, "help")) {
		printf("[%s] ctl: help stall_in stall_out stall_int rx_hold "
		       "rx_release link_up link_down notify status\n", c->tag);
	} else if (!strcmp(cmd, "stall_in")) {
		c->halt_in = 1;
	} else if (!strcmp(cmd, "stall_out")) {
		c->halt_out = 1;
	} else if (!strcmp(cmd, "stall_int")) {
		c->halt_int = 1;
	} else if (!strcmp(cmd, "rx_hold")) {
		c->rx_hold = 1;
	} else if (!strcmp(cmd, "rx_release")) {
		c->rx_hold = 0;
	} else if (!strcmp(cmd, "link_up")) {
		cdc_set_link(d, 1);
	} else if (!strcmp(cmd, "link_down")) {
		cdc_set_link(d, 0);
	} else if (!strcmp(cmd, "notify")) {
		send_link_state(c);
	} else if (!strcmp(cmd, "status")) {
		fprintf(stderr, "[%s] cfg %d alt %d link %d filter 0x%02x "
			"mc %d halt in/out/int %d/%d/%d hold %d rxq %d notq %d "
			"ntb_in %u maxdg %u tx %lu rx %lu filt %lu off %lu "
			"ovf %lu viol %lu\n", c->tag, c->configured,
			c->data_alt, c->link_up, c->filter, c->n_mc,
			c->halt_in, c->halt_out, c->halt_int, c->rx_hold,
			c->rxq_count, c->notq_count, (unsigned)c->ntb_in_size,
			c->max_dgram, d->tx_frames, d->rx_frames,
			d->rx_filtered, d->rx_off, d->rx_overflow,
			d->violations);
	} else {
		return -1;
	}
	return 0;
}

static void cdc_destroy(model_usbdev_t *d)
{
	free(C(d));
}

static const struct model_usbdev_ops ecm_ops = {
	"cdc-ecm", cdc_control, cdc_out, cdc_in, cdc_reset, cdc_tick,
	cdc_wire_rx, cdc_set_link, cdc_ctl, cdc_destroy
};
static const struct model_usbdev_ops ncm_ops = {
	"cdc-ncm", cdc_control, cdc_out, cdc_in, cdc_reset, cdc_tick,
	cdc_wire_rx, cdc_set_link, cdc_ctl, cdc_destroy
};

model_usbdev_t *model_usbdev_cdc_new(int function, int speed, const uint8_t mac[6])
{
	struct cdc *c;

	if ((function != MODEL_CDC_ECM && function != MODEL_CDC_NCM) ||
	    (speed != MODEL_USBDEV_FULL && speed != MODEL_USBDEV_HIGH) || !mac)
		return NULL;
	c = calloc(1, sizeof *c);
	if (!c)
		return NULL;
	c->ncm = function == MODEL_CDC_NCM;
	c->tag = c->ncm ? "cdc-ncm" : "cdc-ecm";
	c->dev.ops = c->ncm ? &ncm_ops : &ecm_ops;
	c->dev.priv = c;
	c->dev.speed = speed;
	c->mps = speed == MODEL_USBDEV_HIGH ? 512 : 64;
	memcpy(c->mac, mac, 6);
	c->link_up = 1;
	cdc_reset(&c->dev);
	return &c->dev;
}
