/*
 * tests/models/usb/uhci_selftest.c -- standalone self-test of the
 * UHCI model (uhci.c).  It plays a driver: it builds a frame list,
 * QHs and TDs in a test arena and drives the registers, then checks the
 * controller and the emulated devices: resets, port reset/enable,
 * enumeration at address 0 (FS and LS), SET_ADDRESS, descriptors,
 * SET_CONFIGURATION, keyboard interrupt IN (NAK then data), the BOT/SCSI
 * sequence (INQUIRY, READ CAPACITY, WRITE(10)/READ(10) byte compare,
 * unknown opcode + REQUEST SENSE, stall + CLEAR_FEATURE recovery, invalid
 * CBW + reset recovery), a flaky card reader (UNIT ATTENTION, failed
 * READs, no medium; also behind the hub), IOC/USBINT/irq, short packet
 * with SPD, C_ERR,
 * babble, toggles, HCRESET, GRESET, detach, DMA faults, cycle guard;
 * then a full-speed hub on a root port: enumeration, hub descriptor, port
 * power, status (GET_STATUS and the status-change endpoint), port reset,
 * an LS keyboard and an FS disk behind it, detach, hub violations;
 * then HID: an LS boot mouse and an FS boot keyboard through the HID test
 * hooks: descriptors, GET/SET_PROTOCOL, GET/SET_IDLE with idle repeats
 * timed in frames, GET/SET_REPORT and the LED byte, interrupt IN NAK,
 * forced STALL + CLEAR_FEATURE(HALT) recovery, remote wakeup, bus reset
 * defaults, a mouse behind the hub, unplug;
 * then a full-speed UVC camera (uvc.c) on a root port:
 * enumeration, brightness / contrast, PROBE / COMMIT, SET_INTERFACE,
 * streaming through isochronous TDs with frames reassembled from the
 * payloads and compared with model_uvc_frame byte for byte (YUY2 with a
 * host slower than the frame rate, MJPEG paced at 15 fps), a dropped and
 * an ERR payload, babble, the ISO and FRAME_BUDGET violations,
 * and a USB Bluetooth HCI controller (Core spec USB transport): device
 * and configuration descriptors byte-checked (3 interfaces, SCO alt
 * settings, DFU), SET_INTERFACE, HCI_Reset / Read_BD_ADDR /
 * Read_Local_Version_Information / Read_Buffer_Size / Read_Local_Name over
 * ep0 with the events read back in 16-byte interrupt packets, unknown and
 * malformed commands, command credits, injected events with and without
 * ZLPs, ACL loopback of 1021- and 128-byte packets (ZLP both ways),
 * Number_Of_Completed_Packets, ACL flow/size/framing violations, injected
 * ACL, HCI_Reset clearing the queues, the power-up event, unplug.
 *
 * Written from public specifications only.
 *
 *   gcc -std=gnu99 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
 *       -o uhci_selftest uhci.c uvc.c \
 *       uhci_selftest.c
 *
 * Copyright (c) 2026, contributors to this port.  BSD-style terms as the
 * UDI reference implementation.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "uhci.h"
#include "uvc.h"

static int checks, fails;

#define CHECK(c, ...) do {						\
	checks++;							\
	if (!(c)) {							\
		fails++;						\
		printf("FAIL %s:%d: ", __FILE__, __LINE__);		\
		printf(__VA_ARGS__);					\
		printf("\n");						\
	}								\
} while (0)

/* ---- registers ------------------------------------------------------- */

#define USBCMD	0x00
#define USBSTS	0x02
#define USBINTR	0x04
#define FRNUM	0x06
#define FLBASE	0x08
#define SOFMOD	0x0C
#define PORTSC(p) (0x10 + 2 * (p))

#define CMD_RS	0x01
#define CMD_HCRESET 0x02
#define CMD_GRESET 0x04
#define CMD_CF	0x40
#define CMD_MAXP 0x80

#define STS_USBINT 0x01
#define STS_ERR	0x02
#define STS_RD	0x04
#define STS_HSE	0x08
#define STS_HCPE 0x10
#define STS_HALTED 0x20

#define PS_CCS	0x0001
#define PS_CSC	0x0002
#define PS_PED	0x0004
#define PS_PEDC	0x0008
#define PS_DP	0x0010
#define PS_DM	0x0020
#define PS_RD	0x0040
#define PS_LSDA	0x0100
#define PS_PR	0x0200
#define PS_SUSP	0x1000

#define TD_ACTLEN 0x7FFu
#define TD_CRCTO (1u << 18)
#define TD_NAK	(1u << 19)
#define TD_BABBLE (1u << 20)
#define TD_STALLED (1u << 22)
#define TD_ACTIVE (1u << 23)
#define TD_IOC	(1u << 24)
#define TD_IOS	(1u << 25)
#define TD_LS	(1u << 26)
#define TD_CERR3 (3u << 27)
#define TD_SPD	(1u << 29)

#define LP_T	1u
#define LP_Q	2u
#define LP_VF	4u

#define PID_SETUP 0x2D
#define PID_IN	0x69
#define PID_OUT	0xE1

static uint16_t rd16(uint32_t o) { return (uint16_t)model_uhci_io_read(o, 2); }
static void wr16(uint32_t o, uint32_t v) { model_uhci_io_write(o, 2, v); }

static void
ticks(int n)
{
	while (n-- > 0)
		model_uhci_tick();
}

/* ---- the test arena ---------------------------------------------------- */

#define BUS	0x20000000u
#define ARENA	(1u << 20)
#define FL	0x00000u
#define QHB	0x01000u
#define TDB	0x02000u	/* 4096 TDs of 16 bytes: 0x2000-0x11fff */
#define SETUPB	0x13000u
#define CBUF	0x13100u
#define IBUF	0x14000u
#define BBUF	0x20000u	/* bulk data, up to 128 KiB */
#define FL2	0x50000u	/* second frame list (cycle test) */

#define QH_INT	0
#define QH_CTL	1
#define QH_BULK	2

static uint8_t *mem;

static void
w32(uint32_t off, uint32_t v)
{
	mem[off] = v & 0xff;
	mem[off + 1] = (v >> 8) & 0xff;
	mem[off + 2] = (v >> 16) & 0xff;
	mem[off + 3] = (v >> 24) & 0xff;
}

static uint32_t
r32(uint32_t off)
{
	return (uint32_t)mem[off] | (uint32_t)mem[off + 1] << 8 |
	       (uint32_t)mem[off + 2] << 16 | (uint32_t)mem[off + 3] << 24;
}

static uint32_t qh(int i) { return QHB + 16u * (unsigned)i; }
static uint32_t td(int i) { return TDB + 16u * (unsigned)i; }
static uint32_t bus(uint32_t off) { return BUS + off; }

static uint32_t
tok(int pid, int addr, int ep, int tog, unsigned len)
{
	return (uint32_t)pid | (uint32_t)addr << 8 | (uint32_t)ep << 15 |
	       (uint32_t)tog << 19 | ((len - 1) & 0x7ffu) << 21;
}

static void
mktd(int i, uint32_t link, uint32_t ctrl, uint32_t token, uint32_t buf)
{
	w32(td(i), link);
	w32(td(i) + 4, ctrl);
	w32(td(i) + 8, token);
	w32(td(i) + 12, buf);
}

static unsigned
actlen(uint32_t st)
{
	return (st + 1) & TD_ACTLEN;
}

static void
schedule_init(void)
{
	int i;

	for (i = 0; i < 1024; i++)
		w32(FL + 4u * i, bus(qh(QH_INT)) | LP_Q);
	w32(qh(QH_INT), bus(qh(QH_CTL)) | LP_Q);
	w32(qh(QH_INT) + 4, LP_T);
	w32(qh(QH_CTL), bus(qh(QH_BULK)) | LP_Q);
	w32(qh(QH_CTL) + 4, LP_T);
	w32(qh(QH_BULK), LP_T);
	w32(qh(QH_BULK) + 4, LP_T);
}

/* ---- control transfers --------------------------------------------- */

static uint32_t last_st;	/* status of the TD that ended a transfer */
static int short_stops;		/* queue stops on a short packet seen */

static void
mksetup(uint8_t *s, int bm, int req, int val, int idx, int len)
{
	s[0] = (uint8_t)bm;
	s[1] = (uint8_t)req;
	s[2] = val & 0xff;
	s[3] = (val >> 8) & 0xff;
	s[4] = idx & 0xff;
	s[5] = (idx >> 8) & 0xff;
	s[6] = len & 0xff;
	s[7] = (len >> 8) & 0xff;
}

/*
 * A control transfer on QH_CTL, as a driver would queue it: SETUP, data
 * TDs (SPD on IN), status with IOC (if ioc).  A short packet stops the
 * queue; the "driver" then moves the QH element to the status TD.
 * Returns data bytes moved, -1 if a TD retired with an error, -2 if it
 * did not finish in 200 frames.
 */
static int
ctrl_ioc(int addr, int ls, int mps, int bm, int req, int val, int idx,
	 int len, uint8_t *data, int ioc)
{
	uint32_t base = TD_ACTIVE | TD_CERR3 | (ls ? TD_LS : 0), st, el;
	int in = (bm & 0x80) != 0, nd = 0, i, k, s, got = 0;

	mksetup(mem + SETUPB, bm, req, val, idx, len);
	if (!in && len)
		memcpy(mem + CBUF, data, (size_t)len);
	mktd(0, bus(td(1)) | LP_VF, base, tok(PID_SETUP, addr, 0, 0, 8),
	     bus(SETUPB));
	for (k = 0; k * mps < len; k++) {
		int c = len - k * mps < mps ? len - k * mps : mps;

		mktd(1 + k, bus(td(2 + k)) | LP_VF, base | (in ? TD_SPD : 0),
		     tok(in ? PID_IN : PID_OUT, addr, 0, (k & 1) ? 0 : 1,
			 (unsigned)c),
		     bus(CBUF + (uint32_t)(k * mps)));
		nd++;
	}
	s = 1 + nd;
	mktd(s, LP_T, base | (ioc ? TD_IOC : 0),
	     tok(in && len ? PID_OUT : PID_IN, addr, 0, 1, 0), 0);
	w32(qh(QH_CTL) + 4, bus(td(0)));
	for (i = 0; i < 200; i++) {
		ticks(1);
		st = r32(td(s) + 4);
		if (!(st & TD_ACTIVE)) {
			last_st = st;
			if (st & TD_STALLED)
				return -1;
			break;
		}
		el = r32(qh(QH_CTL) + 4);
		if (el & LP_T)
			continue;
		st = r32((el & ~0xfu) - BUS + 4);
		if (!(st & TD_ACTIVE)) {
			last_st = st;
			if (st & (TD_STALLED | TD_BABBLE | TD_CRCTO)) {
				w32(qh(QH_CTL) + 4, LP_T);
				return -1;
			}
			short_stops++;
			w32(qh(QH_CTL) + 4, bus(td(s)));
		}
	}
	if (i == 200) {
		w32(qh(QH_CTL) + 4, LP_T);
		return -2;
	}
	for (k = 0; k < nd; k++) {
		st = r32(td(1 + k) + 4);
		if (!(st & TD_ACTIVE))
			got += (int)actlen(st);
	}
	if (in && data)
		memcpy(data, mem + CBUF, (size_t)got);
	return got;
}

static int
ctrl(int addr, int ls, int mps, int bm, int req, int val, int idx, int len,
     uint8_t *data)
{
	return ctrl_ioc(addr, ls, mps, bm, req, val, idx, len, data, 1);
}

/* ---- bulk / interrupt ----------------------------------------------- */

#define BULK_TD0 512

/*
 * Bulk transfer on QH_BULK in 64-byte TDs (depth first, SPD on IN, IOC on
 * the last).  *tog is the host's toggle for the endpoint and is advanced
 * by the TDs that completed.  Returns bytes moved, -1 on a stall/error.
 */
static int
bulk(int addr, int ep, int in, uint8_t *data, unsigned len, int *tog)
{
	uint32_t base = TD_ACTIVE | TD_CERR3, st, el;
	unsigned n = len ? (len + 63) / 64 : 1, k;
	int i, got = 0, done = 0, err = 0;

	if (!in && len)
		memcpy(mem + BBUF, data, len);
	for (k = 0; k < n; k++) {
		unsigned c = len - k * 64 < 64 ? len - k * 64 : 64;

		mktd(BULK_TD0 + (int)k,
		     k + 1 < n ? bus(td(BULK_TD0 + (int)k + 1)) | LP_VF : LP_T,
		     base | (in ? TD_SPD : 0) | (k + 1 == n ? TD_IOC : 0),
		     tok(in ? PID_IN : PID_OUT, addr, ep, (*tog + (int)k) & 1, c),
		     bus(BBUF + k * 64));
	}
	w32(qh(QH_BULK) + 4, bus(td(BULK_TD0)));
	for (i = 0; i < 5000; i++) {
		ticks(1);
		el = r32(qh(QH_BULK) + 4);
		if (el & LP_T)
			break;
		st = r32((el & ~0xfu) - BUS + 4);
		if (!(st & TD_ACTIVE)) {
			last_st = st;
			if (st & (TD_STALLED | TD_BABBLE | TD_CRCTO))
				err = 1;
			break;	/* error or short packet */
		}
	}
	w32(qh(QH_BULK) + 4, LP_T);
	for (k = 0; k < n; k++) {
		st = r32(td(BULK_TD0 + (int)k) + 4);
		if (st & TD_ACTIVE)
			break;
		if (st & TD_STALLED)
			break;
		got += (int)actlen(st);
		done++;
	}
	*tog = (*tog + done) & 1;
	if (in && data && got)
		memcpy(data, mem + BBUF, (size_t)got);
	if (i == 5000)
		return -2;
	return err ? -1 : got;
}

/* ---- mass storage helpers -------------------------------------------- */

#define MSC_ADDR 2
#define KBD_ADDR 3

static int msc_addr = MSC_ADDR;	/* the disk the BOT helpers talk to */
static int tog_in1, tog_out2;
static uint32_t tagc = 0x1000;
static int data_stalled;
static uint32_t csw_residue;

static void
clear_halt(int epaddr)
{
	int r = ctrl(msc_addr, 0, 64, 0x02, 1, 0, epaddr, 0, NULL);

	CHECK(r == 0, "CLEAR_FEATURE(HALT, 0x%02x) = %d", epaddr, r);
	if (epaddr == 0x81)
		tog_in1 = 0;
	else
		tog_out2 = 0;
}

static void
mkcbw(uint8_t *cbw, const uint8_t *cb, int cblen, int in, uint32_t h)
{
	memset(cbw, 0, 31);
	cbw[0] = 'U'; cbw[1] = 'S'; cbw[2] = 'B'; cbw[3] = 'C';
	tagc++;
	cbw[4] = tagc & 0xff; cbw[5] = (tagc >> 8) & 0xff;
	cbw[6] = (tagc >> 16) & 0xff; cbw[7] = (tagc >> 24) & 0xff;
	cbw[8] = h & 0xff; cbw[9] = (h >> 8) & 0xff;
	cbw[10] = (h >> 16) & 0xff; cbw[11] = (h >> 24) & 0xff;
	cbw[12] = in ? 0x80 : 0;
	cbw[13] = 0;
	cbw[14] = (uint8_t)cblen;
	memcpy(cbw + 15, cb, (size_t)cblen);
}

/* CBW, data, CSW; returns CSW status, or negative on a transport error */
static int
msc_cmd(const uint8_t *cb, int cblen, int in, uint8_t *data, uint32_t h)
{
	uint8_t cbw[31], csw[13];
	int r;

	data_stalled = 0;
	mkcbw(cbw, cb, cblen, in, h);
	if ((r = bulk(msc_addr, 2, 0, cbw, 31, &tog_out2)) != 31)
		return -10;
	if (h) {
		r = bulk(msc_addr, in ? 1 : 2, in, data, h,
			 in ? &tog_in1 : &tog_out2);
		if (r < 0) {
			data_stalled = 1;
			clear_halt(in ? 0x81 : 0x02);
		}
	}
	r = bulk(msc_addr, 1, 1, csw, 13, &tog_in1);
	if (r < 0) {
		clear_halt(0x81);
		r = bulk(msc_addr, 1, 1, csw, 13, &tog_in1);
	}
	if (r != 13)
		return -20;
	if (memcmp(csw, "USBS", 4) != 0 || csw[4] != (tagc & 0xff) ||
	    csw[5] != ((tagc >> 8) & 0xff))
		return -30;
	csw_residue = (uint32_t)csw[8] | (uint32_t)csw[9] << 8 |
		      (uint32_t)csw[10] << 16 | (uint32_t)csw[11] << 24;
	return csw[12];
}

static void
rw10(uint8_t *cb, int op, uint32_t lba, unsigned cnt)
{
	memset(cb, 0, 10);
	cb[0] = (uint8_t)op;
	cb[2] = (lba >> 24) & 0xff;
	cb[3] = (lba >> 16) & 0xff;
	cb[4] = (lba >> 8) & 0xff;
	cb[5] = lba & 0xff;
	cb[7] = (cnt >> 8) & 0xff;
	cb[8] = cnt & 0xff;
}

static void
port_reset(int p, int hold)
{
	wr16(PORTSC(p), PS_PR);
	ticks(hold);
	wr16(PORTSC(p), 0);
	ticks(1);
	wr16(PORTSC(p), PS_PED);
	ticks(1);
	wr16(PORTSC(p), PS_PED | PS_CSC | PS_PEDC);
}

static unsigned long
v(int kind)
{
	return model_uhci_violation(kind);
}

/* ---- hub helpers ------------------------------------------------------- */

#define HUB_ADDR	4
#define HKBD_ADDR	5
#define HMSC_ADDR	6
#define HUB_TD		3000

#define PORT_RESET	4
#define PORT_POWER	8
#define C_PORT_CONNECTION 16
#define C_PORT_RESET	20

static int hub_tog;	/* host toggle of the hub's status-change pipe */

/* GetPortStatus: wPortStatus | wPortChange << 16, or -1 */
static long
hub_port_status(int pn)
{
	uint8_t b[4];
	int r = ctrl(HUB_ADDR, 0, 64, 0xA3, 0, 0, pn, 4, b);

	if (r != 4)
		return -1;
	return (long)(b[0] | b[1] << 8) | (long)(b[2] | b[3] << 8) << 16;
}

static int
hub_port_feature(int set, int feature, int pn)
{
	return ctrl(HUB_ADDR, 0, 64, 0x23, set ? 3 : 1, feature, pn, 0, NULL);
}

/*
 * Poll the status-change endpoint once per frame for up to `frames'
 * frames: returns the bitmap byte, or -1 if it only NAKed.
 */
static int
hub_poll(int frames)
{
	uint32_t st;
	int i, r = -1;

	mktd(HUB_TD, LP_T, TD_ACTIVE | TD_CERR3 | TD_SPD,
	     tok(PID_IN, HUB_ADDR, 1, hub_tog, 1), bus(IBUF));
	mem[IBUF] = 0xEE;
	w32(qh(QH_INT) + 4, bus(td(HUB_TD)));
	for (i = 0; i < frames; i++) {
		ticks(1);
		st = r32(td(HUB_TD) + 4);
		if (!(st & TD_ACTIVE)) {
			if (!(st & TD_STALLED) && actlen(st) == 1) {
				r = mem[IBUF];
				hub_tog ^= 1;
			}
			break;
		}
	}
	w32(qh(QH_INT) + 4, LP_T);
	return r;
}

/* ---- HID helpers ------------------------------------------------------- */

#define MOUSE_ADDR	7
#define KBD2_ADDR	8
#define HMOUSE_ADDR	9
#define INT_TD		2050
#define HIDBUF		(IBUF + 128)

/*
 * Arm one interrupt IN TD (ep 1, toggle tog, MaxLen maxlen) on QH_INT and
 * run up to `frames' frames.  Returns the frame (1..) in which it retired,
 * 0 if still active; *stp gets its status, data lands at HIDBUF.
 */
static int
int_in(int addr, int ls, int tog, unsigned maxlen, int frames, uint32_t *stp)
{
	uint32_t st = 0;
	int i;

	mktd(INT_TD, LP_T, TD_ACTIVE | TD_CERR3 | (ls ? TD_LS : 0) | TD_SPD,
	     tok(PID_IN, addr, 1, tog, maxlen), bus(HIDBUF));
	memset(mem + HIDBUF, 0xEE, 8);
	w32(qh(QH_INT) + 4, bus(td(INT_TD)));
	for (i = 1; i <= frames; i++) {
		ticks(1);
		st = r32(td(INT_TD) + 4);
		if (!(st & TD_ACTIVE))
			break;
	}
	w32(qh(QH_INT) + 4, LP_T);
	*stp = st;
	return i > frames ? 0 : i;
}

static unsigned long
hidc(int port, int hport, int what)
{
	return model_uhci_hid_count(port, hport, what);
}

/* REQUEST SENSE through msc_cmd(): 1 if GOOD with sk/asc/ascq */
static int
sense_is(uint8_t sk, uint8_t asc, uint8_t ascq)
{
	uint8_t cb[16], b[18];
	int r;

	memset(cb, 0, sizeof cb);
	cb[0] = 0x03; cb[4] = 18;
	memset(b, 0xEE, sizeof b);
	r = msc_cmd(cb, 6, 1, b, 18);
	return r == 0 && b[0] == 0x70 && b[2] == sk && b[12] == asc &&
	       b[13] == ascq;
}

static int
medium(int port, int hport, uint8_t *img, uint32_t blocks)
{
	return hport == MODEL_UHCI_ROOT ?
	       model_uhci_msc_medium(port, img, blocks) :
	       model_uhci_hub_msc_medium(port, hport, img, blocks);
}

/*
 * The flaky card reader (model_uhci_msc_flaky) on the BOT disk at
 * (port, hport), the one msc_cmd() talks to (msc_addr); img its image
 * of nblk (>= 34) blocks.
 */
static void
test_flaky(int port, int hport, uint8_t *img, uint32_t nblk)
{
	uint8_t cb[16], b[4 * 512];
	unsigned long v0 = model_uhci_violations();
	int r;

	CHECK(model_uhci_msc_flaky(1, MODEL_UHCI_ROOT, 1, 1, MODEL_MSC_NR_READ,
	      2, 0xFF, 0xFF) == -1 && model_uhci_msc_flaky(port, 3, 1, 1,
	      MODEL_MSC_NR_READ, 2, 0xFF, 0xFF) == -1,
	      "flaky: refused where there is no BOT disk");
	CHECK(model_uhci_msc_flaky(port, hport, 1, 2, MODEL_MSC_NR_READ, 2,
	      0xFF, 0xFF) == 0, "flaky: armed (%d, %d)", port, hport);
	/* INQUIRY does not report the unit attention */
	memset(cb, 0, sizeof cb);
	cb[0] = 0x12; cb[4] = 36;
	r = msc_cmd(cb, 6, 1, b, 36);
	CHECK(r == 0 && model_uhci_msc_flaky_ua(port, hport) == 0,
	      "flaky: INQUIRY GOOD, UA still pending (r %d)", r);
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 1 && sense_is(6, 0x28, 0) &&
	      model_uhci_msc_flaky_ua(port, hport) == 1,
	      "flaky: TEST UNIT READY -> UNIT ATTENTION 06/28/00 (r %d)", r);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, b, sizeof b);
	CHECK(r == 1 && data_stalled && csw_residue == sizeof b &&
	      sense_is(2, 0xFF, 0xFF) &&
	      model_uhci_msc_flaky_failed(port, hport) == 1,
	      "flaky: READ(10) #1 CHECK CONDITION, bulk IN STALL, residue "
	      "%u, 02/FF/FF (r %d)", csw_residue, r);
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 0, "flaky: TEST UNIT READY in between GOOD (r %d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x25;
	r = msc_cmd(cb, 10, 1, b, 8);
	CHECK(r == 0 && csw_residue == 0, "flaky: READ CAPACITY not in ops: "
	      "GOOD (r %d)", r);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, b, sizeof b);
	CHECK(r == 1 && data_stalled && csw_residue == sizeof b &&
	      sense_is(2, 0xFF, 0xFF) &&
	      model_uhci_msc_flaky_failed(port, hport) == 2,
	      "flaky: READ(10) #2 fails 02/FF/FF, residue %u (r %d)",
	      csw_residue, r);
	memset(b, 0, sizeof b);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, b, sizeof b);
	CHECK(r == 0 && !data_stalled && csw_residue == 0 &&
	      memcmp(b, img + 30 * 512, sizeof b) == 0,
	      "flaky: READ(10) #3 GOOD, right data (r %d)", r);
	CHECK(model_uhci_msc_flaky_ua(port, hport) == 1 &&
	      model_uhci_msc_flaky_failed(port, hport) == 2,
	      "flaky: counters ua %lu failed %lu",
	      model_uhci_msc_flaky_ua(port, hport),
	      model_uhci_msc_flaky_failed(port, hport));
	/* ua 0, READ CAPACITY only; a new arm replaces the old one */
	CHECK(model_uhci_msc_flaky(port, hport, 0, 5, MODEL_MSC_NR_READ, 2,
	      0xFF, 0xFF) == 0 && model_uhci_msc_flaky(port, hport, 0, 1,
	      MODEL_MSC_NR_CAP, 3, 0x11, 0) == 0, "flaky: re-armed");
	rw10(cb, 0x28, 30, 1);
	r = msc_cmd(cb, 10, 1, b, 512);
	CHECK(r == 0, "flaky: the replaced arm is gone (r %d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x25;
	r = msc_cmd(cb, 10, 1, b, 8);
	CHECK(r == 1 && csw_residue == 8 && sense_is(3, 0x11, 0) &&
	      model_uhci_msc_flaky_failed(port, hport) == 3 &&
	      model_uhci_msc_flaky_ua(port, hport) == 1,
	      "flaky: ua 0, READ CAPACITY fails 03/11/00 at once (r %d)", r);
	r = msc_cmd(cb, 10, 1, b, 8);
	CHECK(r == 0, "flaky: READ CAPACITY GOOD again (r %d)", r);

	/* no medium wins: nothing of the arm is used meanwhile */
	CHECK(model_uhci_msc_flaky(port, hport, 1, 1, MODEL_MSC_NR_READ, 2,
	      0xFF, 0xFF) == 0 && medium(port, hport, NULL, 0) == 0,
	      "flaky: armed, medium out");
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 1 && sense_is(2, 0x3A, 0) &&
	      model_uhci_msc_flaky_ua(port, hport) == 1,
	      "flaky: no medium: TUR 02/3A/00, UA kept (r %d)", r);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, b, sizeof b);
	CHECK(r == 1 && data_stalled && csw_residue == sizeof b &&
	      sense_is(2, 0x3A, 0) &&
	      model_uhci_msc_flaky_failed(port, hport) == 3,
	      "flaky: no medium: READ 02/3A/00, not consumed (r %d)", r);
	/* medium back: its 06/28/00 first, then the flaky one, then READ */
	CHECK(medium(port, hport, img, nblk) == 0, "flaky: medium in");
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 1 && sense_is(6, 0x28, 0) &&
	      model_uhci_msc_flaky_ua(port, hport) == 1,
	      "flaky: medium-change UA first (r %d)", r);
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 1 && sense_is(6, 0x28, 0) &&
	      model_uhci_msc_flaky_ua(port, hport) == 2,
	      "flaky: then the flaky UA (r %d)", r);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, b, sizeof b);
	CHECK(r == 1 && csw_residue == sizeof b && sense_is(2, 0xFF, 0xFF) &&
	      model_uhci_msc_flaky_failed(port, hport) == 4,
	      "flaky: then the READ fails (r %d)", r);
	memset(b, 0, sizeof b);
	r = msc_cmd(cb, 10, 1, b, sizeof b);
	CHECK(r == 0 && memcmp(b, img + 30 * 512, sizeof b) == 0,
	      "flaky: and reads work again (r %d)", r);
	CHECK(model_uhci_violations() == v0, "flaky: clean");
}

/* ---- UVC camera helpers ---------------------------------------------- */

#define UVC_ADDR	11
#define ISO_TD		3500
#define ISO_TD2		3501
#define ISOBUF		0x30000u
#define ISOBUF2		0x30800u
#define UVC_SET_CUR	0x01
#define UVC_GET_CUR	0x81
#define UVC_GET_MIN	0x82
#define UVC_GET_MAX	0x83
#define UVC_GET_DEF	0x87
#define PU_WI		(MODEL_UVC_ID_PU << 8 | MODEL_UVC_IF_VC)

/* the reassembled stream (as a UVC driver would build it) */
static struct {
	int		fmt, frm;
	uint32_t	ival;
	uint8_t		*buf, *ref;
	size_t		cap, len;
	int		in, fid, err, last_idle;
	uint32_t	pts;
	long		start, first[16];
	unsigned	good, bad, zlps, hdrs, badhdr, alt_bad, crc, babble;
	unsigned	seq_bad;
	long		next_n;
	struct { long n; size_t len; int err, same; } badf[8];
} R;

static void
r_begin(int fmt, int frm, uint32_t ival)
{
	free(R.buf);
	free(R.ref);
	memset(&R, 0, sizeof R);
	R.fmt = fmt;
	R.frm = frm;
	R.ival = ival;
	R.cap = 640 * 480 * 2;
	R.buf = malloc(R.cap);
	R.ref = malloc(R.cap);
	R.last_idle = -1;
	memset(R.first, 0xff, sizeof R.first);
}

static void
r_finish(void)
{
	long n = model_uvc_pts_frame(R.ival, R.pts);
	size_t olen;
	int same;

	R.in = 0;
	if (n < 0) {
		R.seq_bad++;
		return;
	}
	if (n != R.next_n)
		R.seq_bad++;
	R.next_n = n + 1;
	if (n < 16)
		R.first[n] = R.start;
	olen = model_uvc_frame(R.fmt, R.frm, (unsigned)n, R.ref, R.cap);
	same = R.len == olen && memcmp(R.buf, R.ref, olen) == 0;
	if (same && !R.err) {
		R.good++;
		return;
	}
	if (R.bad < 8) {
		R.badf[R.bad].n = n;
		R.badf[R.bad].len = R.len;
		R.badf[R.bad].err = R.err;
		R.badf[R.bad].same = same;
	}
	R.bad++;
}

static void
r_feed(const uint8_t *p, unsigned len, long when)
{
	int fid, kind;

	if (len == 0 || len == MODEL_UVC_HDR_LEN) {
		kind = len != 0;
		if (len && (p[0] != MODEL_UVC_HDR_LEN || (p[1] & MODEL_UVC_BH_EOF))) {
			R.badhdr++;
			return;
		}
		if (kind == R.last_idle)
			R.alt_bad++;
		R.last_idle = kind;
		if (kind)
			R.hdrs++;
		else
			R.zlps++;
		return;
	}
	if (len < MODEL_UVC_HDR_LEN || p[0] != MODEL_UVC_HDR_LEN ||
	    (p[1] & 0x8C) != 0x8C) {
		R.badhdr++;
		return;
	}
	fid = p[1] & MODEL_UVC_BH_FID;
	if (R.in && fid != R.fid)
		r_finish();
	if (!R.in) {
		R.in = 1;
		R.fid = fid;
		R.len = 0;
		R.err = 0;
		R.pts = (uint32_t)p[2] | (uint32_t)p[3] << 8 |
			(uint32_t)p[4] << 16 | (uint32_t)p[5] << 24;
		R.start = when;
	}
	if (R.len + len - MODEL_UVC_HDR_LEN <= R.cap) {
		memcpy(R.buf + R.len, p + MODEL_UVC_HDR_LEN,
		       len - MODEL_UVC_HDR_LEN);
		R.len += len - MODEL_UVC_HDR_LEN;
	}
	if (p[1] & MODEL_UVC_BH_ERR)
		R.err = 1;
	if (p[1] & MODEL_UVC_BH_EOF)
		r_finish();
}

static long iso_frame;

/*
 * nframes frames with one isochronous IN TD (MaxLen maxlen, IOC) in front
 * of the frame's QHs, re-armed before every frame; payloads fed to R.
 */
static void
iso_run(int nframes, unsigned maxlen)
{
	uint32_t st, e;
	int f;

	for (f = 0; f < nframes; f++) {
		e = FL + 4u * (rd16(FRNUM) & 0x3ffu);
		mktd(ISO_TD, bus(qh(QH_INT)) | LP_Q,
		     TD_ACTIVE | TD_IOS | TD_IOC,
		     tok(PID_IN, UVC_ADDR, 1, 0, maxlen), bus(ISOBUF));
		w32(e, bus(td(ISO_TD)));
		ticks(1);
		w32(e, bus(qh(QH_INT)) | LP_Q);
		st = r32(td(ISO_TD) + 4);
		if (st & TD_ACTIVE)
			R.badhdr++;
		else if (st & TD_CRCTO)
			R.crc++;
		else if (st & TD_BABBLE)
			R.babble++;
		else
			r_feed(mem + ISOBUF, actlen(st), iso_frame);
		iso_frame++;
	}
}

static void
mkprobe(uint8_t *b, int fmt, int frm, uint32_t ival)
{
	memset(b, 0, MODEL_UVC_PROBE_LEN);
	b[0] = 1;
	b[2] = (uint8_t)fmt;
	b[3] = (uint8_t)frm;
	b[4] = ival & 0xff;
	b[5] = (ival >> 8) & 0xff;
	b[6] = (ival >> 16) & 0xff;
	b[7] = (ival >> 24) & 0xff;
}

static uint32_t
g32(const uint8_t *b)
{
	return (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 |
	       (uint32_t)b[3] << 24;
}

static int
uvc(int bm, int req, int val, int idx, int len, uint8_t *data)
{
	return ctrl(UVC_ADDR, 0, 64, bm, req, val, idx, len, data);
}

/* ---- Bluetooth helpers ---------------------------------------------------- */

#define BT_ADDR		10

static int bt_et, bt_ti, bt_to;	/* toggles: 0x81 IN, 0x82 IN, 0x02 OUT */

/*
 * One interrupt IN TD to 0x81 (MaxLen 16), up to `frames' frames.
 * Returns the bytes received (0..16, copied to out), -1 if it only NAKed,
 * -2 on an error.
 */
static int
bt_int_pkt(uint8_t *out, int frames)
{
	uint32_t st = 0;
	int i, n;

	mktd(INT_TD, LP_T, TD_ACTIVE | TD_CERR3 | TD_SPD,
	     tok(PID_IN, BT_ADDR, 1, bt_et, 16), bus(HIDBUF));
	memset(mem + HIDBUF, 0xEE, 16);
	w32(qh(QH_INT) + 4, bus(td(INT_TD)));
	for (i = 0; i < frames; i++) {
		ticks(1);
		st = r32(td(INT_TD) + 4);
		if (!(st & TD_ACTIVE))
			break;
	}
	w32(qh(QH_INT) + 4, LP_T);
	if (i == frames)
		return -1;
	if (st & (TD_STALLED | TD_CRCTO | TD_BABBLE))
		return -2;
	n = (int)actlen(st);
	memcpy(out, mem + HIDBUF, (size_t)n);
	bt_et ^= 1;
	return n;
}

/*
 * Read one HCI event as a host must: 16-byte packets until the header's
 * parameter length is complete (or a short packet).  Returns its length
 * (*pkts = IN packets used), -1 if nothing came, -3 if it stopped early.
 * ev must hold 257 + 16 bytes.
 */
static int
bt_evt(uint8_t *ev, int *pkts)
{
	int have = 0, n, np = 0;

	for (;;) {
		n = bt_int_pkt(ev + have, 10);
		if (n < 0)
			return have ? -3 : -1;
		np++;
		have += n;
		if (have >= 2 && have >= 2 + ev[1])
			break;
		if (n < 16)
			break;
	}
	if (pkts)
		*pkts = np;
	return have;
}

/* send an HCI command packet (control, bmRequestType 0x20) */
static int
bt_send(uint8_t *c, int len)
{
	return ctrl(BT_ADDR, 0, 64, 0x20, 0, 0, 0, len, c);
}

/* command (opcode, no parameters), then its event; returns event length */
static int
bt_cmd0(unsigned op, uint8_t *ev, int *pkts)
{
	uint8_t c[3];

	c[0] = op & 0xff;
	c[1] = (uint8_t)(op >> 8);
	c[2] = 0;
	if (bt_send(c, 3) != 3)
		return -10;
	return bt_evt(ev, pkts);
}

static unsigned long
btc(int what)
{
	return model_uhci_bt_count(1, MODEL_UHCI_ROOT, what);
}

/* an ACL packet: handle (incl. PB/BC flags), dlen bytes of pattern */
static void
mkacl(uint8_t *a, unsigned hf, unsigned dlen, unsigned seed)
{
	unsigned i;

	a[0] = hf & 0xff;
	a[1] = (uint8_t)(hf >> 8);
	a[2] = dlen & 0xff;
	a[3] = (uint8_t)(dlen >> 8);
	for (i = 0; i < dlen; i++)
		a[4 + i] = (uint8_t)(i * 31 + seed);
}

/* ---- the test ----------------------------------------------------------- */

#define NBLK 64

int
main(void)
{
	uint8_t buf[4096], cb[16], wbuf[8 * 512], rbuf[10 * 512], *image;
	unsigned long s0, f0, h0;
	int r, i, kt;
	uint32_t st;
	void *m;
	static const uint8_t key_a[8] = { 0, 0, 0x04, 0, 0, 0, 0, 0 };
	static const uint8_t key_b[8] = { 2, 0, 0x05, 0, 0, 0, 0, 0 };

	if (posix_memalign(&m, 4096, ARENA) != 0)
		return 2;
	mem = m;
	image = malloc(NBLK * 512);
	if (!image)
		return 2;
	memset(mem, 0, ARENA);
	for (i = 0; i < NBLK * 512; i++)
		image[i] = (uint8_t)(i * 7);

	CHECK(model_uhci_init() == NULL, "init returns NULL");
	model_uhci_add_arena((uintptr_t)mem, BUS, ARENA);
	model_uhci_set_bus_master(1);

	/* --- power-on registers, widths ---------------------------------- */
	CHECK(rd16(USBSTS) == STS_HALTED, "STS 0x%x", rd16(USBSTS));
	CHECK(rd16(USBCMD) == 0, "CMD 0x%x", rd16(USBCMD));
	CHECK(model_uhci_io_read(SOFMOD, 1) == 64, "SOFMOD");
	CHECK(rd16(PORTSC(0)) == 0x0080, "PORTSC1 empty 0x%x", rd16(PORTSC(0)));
	CHECK(model_uhci_legsup_read() == 0x2000, "LEGSUP 0x%x",
	      model_uhci_legsup_read());
	CHECK(model_uhci_io_read(USBCMD, 4) == 0xffffffffu, "32-bit CMD");
	CHECK(model_uhci_io_read(0x0D, 1) == 0xff, "byte at 0x0D");
	model_uhci_io_write(FLBASE, 2, 0x1234);
	CHECK(model_uhci_io_read(FLBASE, 4) == 0, "16-bit FLBASE dropped");
	CHECK(model_uhci_suspicious() == 3, "suspicious %lu",
	      model_uhci_suspicious());

	/* --- LEGSUP ------------------------------------------------------- */
	model_uhci_legsup_write(0x0000);
	CHECK(model_uhci_legsup_read() == 0, "LEGSUP cleared");
	model_uhci_legsup_write(0x8F00 | 0x2000);
	CHECK(model_uhci_legsup_read() == 0x2000, "LEGSUP W1C/RW 0x%x",
	      model_uhci_legsup_read());

	/* --- devices, GRESET, HCRESET ------------------------------------ */
	CHECK(model_uhci_attach_msc(0, image, NBLK) == 0, "attach msc");
	CHECK(model_uhci_attach_kbd(1, 1) == 0, "attach kbd LS");
	CHECK(model_uhci_attach_kbd(1, 0) == -1, "port occupied");
	CHECK(rd16(PORTSC(0)) == (0x80 | PS_CCS | PS_CSC | PS_DP),
	      "PORTSC1 FS connect 0x%x", rd16(PORTSC(0)));
	CHECK(rd16(PORTSC(1)) == (0x80 | PS_CCS | PS_CSC | PS_DM | PS_LSDA),
	      "PORTSC2 LS connect 0x%x", rd16(PORTSC(1)));
	CHECK(model_uhci_dev_state(0) == MODEL_UHCI_DEV_POWERED, "powered");

	wr16(USBCMD, CMD_GRESET);
	CHECK(rd16(PORTSC(0)) == 0x0080, "PORTSC in GRESET 0x%x",
	      rd16(PORTSC(0)));
	CHECK(model_uhci_dev_state(0) == MODEL_UHCI_DEV_RESET, "dev in reset");
	s0 = model_uhci_suspicious();
	wr16(USBINTR, 0xf);
	CHECK(model_uhci_suspicious() == s0 + 1, "write during GRESET");
	ticks(10);
	wr16(USBCMD, 0);
	CHECK(rd16(USBINTR) == 0, "INTR not written during GRESET");
	CHECK(model_uhci_dev_state(0) == MODEL_UHCI_DEV_DEFAULT, "dev default");
	CHECK((rd16(PORTSC(0)) & (PS_CCS | PS_CSC)) == (PS_CCS | PS_CSC),
	      "re-detected after GRESET 0x%x", rd16(PORTSC(0)));

	wr16(USBCMD, CMD_HCRESET);
	CHECK(rd16(USBCMD) == CMD_HCRESET, "HCRESET reads 1 once");
	CHECK(rd16(USBCMD) == 0, "HCRESET self-clears");
	CHECK(rd16(USBSTS) == STS_HALTED, "halted after HCRESET");

	/* --- schedule, run ----------------------------------------------- */
	schedule_init();
	model_uhci_io_write(FLBASE, 4, bus(FL));
	CHECK(model_uhci_io_read(FLBASE, 4) == bus(FL), "FLBASE");
	wr16(FRNUM, 0);
	wr16(USBINTR, 0x0f);
	wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);
	CHECK(!(rd16(USBSTS) & STS_HALTED), "running");
	ticks(1);
	CHECK(rd16(FRNUM) == 1, "FRNUM %u", rd16(FRNUM));
	CHECK(model_uhci_frames() == 1, "frames");
	s0 = model_uhci_suspicious();
	wr16(FRNUM, 0x100);
	CHECK(rd16(FRNUM) == 1 && model_uhci_suspicious() == s0 + 1,
	      "FRNUM write while running dropped");
	/* RS clear: halts at the frame boundary */
	wr16(USBCMD, CMD_CF | CMD_MAXP);
	CHECK(!(rd16(USBSTS) & STS_HALTED), "not halted before boundary");
	ticks(1);
	CHECK(rd16(USBSTS) & STS_HALTED, "halted at boundary");
	CHECK(rd16(FRNUM) == 1, "no frame while stopping");
	wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);

	/* --- port 1 (msc): no reset -> no enable, no answer --------------- */
	wr16(PORTSC(0), PS_PED | PS_CSC);
	CHECK(rd16(PORTSC(0)) == (0x80 | PS_CCS | PS_DP),
	      "enable refused before reset 0x%x", rd16(PORTSC(0)));
	r = ctrl(0, 0, 8, 0x80, 6, 0x100, 0, 8, buf);
	CHECK(r == -1 && (last_st & (TD_CRCTO | TD_STALLED)) ==
	      (TD_CRCTO | TD_STALLED) && ((last_st >> 27) & 3) == 0,
	      "no answer: timeout, C_ERR 0 (r %d st 0x%x)", r, last_st);
	CHECK(rd16(USBSTS) & STS_ERR, "ERROR INT");
	CHECK(model_uhci_irq_level(), "irq on error (TOCRC enabled)");
	CHECK(model_uhci_legsup_read() & 0x1000, "LEGSUP USBIRQS");
	wr16(USBINTR, 0x0e);
	CHECK(!model_uhci_irq_level(), "error irq masked");
	wr16(USBINTR, 0x0f);
	wr16(USBSTS, 0x3f);
	CHECK(!model_uhci_irq_level() && rd16(USBSTS) == 0, "STS W1C 0x%x",
	      rd16(USBSTS));

	port_reset(0, 3);
	CHECK(v(MODEL_UHCI_V_SHORT_RESET) == 1, "short reset counted");
	port_reset(0, 50);
	CHECK(v(MODEL_UHCI_V_SHORT_RESET) == 1, "50 ms reset ok");
	CHECK(rd16(PORTSC(0)) == (0x80 | PS_CCS | PS_PED | PS_DP),
	      "port 1 enabled 0x%x", rd16(PORTSC(0)));

	/* --- MSC enumeration --------------------------------------------- */
	wr16(USBSTS, 0x3f);
	r = ctrl(0, 0, 8, 0x80, 6, 0x100, 0, 8, buf);
	CHECK(r == 8 && buf[0] == 18 && buf[1] == 1 && buf[7] == 64,
	      "dev desc 8 @0 (r %d mps %u)", r, buf[7]);
	CHECK(rd16(USBSTS) == STS_USBINT, "USBINT on IOC 0x%x", rd16(USBSTS));
	CHECK(model_uhci_irq_level(), "irq on IOC");
	wr16(USBINTR, 0x0b);
	CHECK(!model_uhci_irq_level(), "IOC irq masked");
	wr16(USBINTR, 0x0f);
	model_uhci_legsup_write(0);
	CHECK(!model_uhci_irq_level(), "irq not routed without PIRQDEN");
	model_uhci_legsup_write(0x2000);
	wr16(USBSTS, STS_USBINT);
	CHECK(!model_uhci_irq_level(), "irq cleared");

	r = ctrl(0, 0, 64, 0x80, 6, 0x100, 0, 18, buf);
	CHECK(r == 18 && buf[8] == 0x09 && buf[9] == 0x12 && buf[16] == 3,
	      "dev desc 18 (r %d)", r);
	/* babble: an 8-byte TD for an 18-byte packet */
	r = ctrl(0, 0, 8, 0x80, 6, 0x100, 0, 18, buf);
	CHECK(r == -1 && (last_st & (TD_BABBLE | TD_STALLED)) ==
	      (TD_BABBLE | TD_STALLED), "babble (st 0x%x)", last_st);
	wr16(USBSTS, 0x3f);

	/* the babbled transfer was abandoned: the next SETUP aborts it */
	r = ctrl(0, 0, 64, 0x00, 5, MSC_ADDR, 0, 0, NULL);
	CHECK(v(MODEL_UHCI_V_SETUP_BUSY) == 1, "SETUP to busy ep0 counted");
	CHECK(r == 0 && model_uhci_dev_addr(0) == MSC_ADDR &&
	      model_uhci_dev_state(0) == MODEL_UHCI_DEV_ADDRESS,
	      "SET_ADDRESS (r %d addr %d)", r, model_uhci_dev_addr(0));
	r = ctrl(0, 0, 64, 0x80, 6, 0x100, 0, 18, buf);
	CHECK(r == -1, "old address 0 silent");
	r = ctrl(MSC_ADDR, 0, 64, 0x80, 6, 0x200, 0, 9, buf);
	CHECK(r == 9 && buf[1] == 2 && buf[2] == 32, "cfg desc 9");
	r = ctrl(MSC_ADDR, 0, 64, 0x80, 6, 0x200, 0, 32, buf);
	CHECK(r == 32 && buf[14] == 8 && buf[15] == 6 && buf[16] == 0x50 &&
	      buf[20] == 0x81 && buf[21] == 2 && buf[27] == 0x02,
	      "cfg desc 32 (r %d)", r);
	r = ctrl(MSC_ADDR, 0, 64, 0x80, 6, 0x300, 0, 255, buf);
	CHECK(r == 4 && buf[2] == 0x09 && buf[3] == 0x04, "langid (r %d)", r);
	r = ctrl(MSC_ADDR, 0, 64, 0x80, 6, 0x303, 0x409, 255, buf);
	CHECK(r == 26 && buf[2] == '0' && buf[24] == '1', "serial (r %d)", r);
	r = ctrl(MSC_ADDR, 0, 64, 0x80, 6, 0x600, 0, 10, buf);
	CHECK(r == -1 && (last_st & TD_STALLED) && !(last_st & TD_CRCTO),
	      "device qualifier stalls (st 0x%x)", last_st);
	/* protocol stall is cleared by the next SETUP */
	r = ctrl(MSC_ADDR, 0, 64, 0x80, 0, 0, 0, 2, buf);
	CHECK(r == 2 && buf[0] == 0 && buf[1] == 0, "GET_STATUS dev");

	/* bulk before SET_CONFIGURATION: no answer, violation */
	r = bulk(MSC_ADDR, 1, 1, buf, 13, &tog_in1);
	CHECK(r == -1 && v(MODEL_UHCI_V_UNCONF_EP) == 3,
	      "unconfigured ep (r %d v %lu)", r, v(MODEL_UHCI_V_UNCONF_EP));
	r = ctrl(MSC_ADDR, 0, 64, 0x00, 9, 1, 0, 0, NULL);
	CHECK(r == 0 && model_uhci_dev_config(0) == 1 &&
	      model_uhci_dev_state(0) == MODEL_UHCI_DEV_CONFIGURED, "SET_CONFIG");
	r = ctrl(MSC_ADDR, 0, 64, 0x80, 8, 0, 0, 1, buf);
	CHECK(r == 1 && buf[0] == 1, "GET_CONFIGURATION");
	r = ctrl(MSC_ADDR, 0, 64, 0xA1, 0xFE, 0, 0, 1, buf);
	CHECK(r == 1 && buf[0] == 0, "GET_MAX_LUN");
	wr16(USBSTS, 0x3f);

	/* --- SCSI ----------------------------------------------------------- */
	memset(cb, 0, sizeof cb);
	cb[0] = 0x12; cb[4] = 36;
	r = msc_cmd(cb, 6, 1, buf, 36);
	CHECK(r == 0 && buf[0] == 0 && buf[1] == 0x80 && buf[4] == 31 &&
	      memcmp(buf + 8, "UXMODEL ", 8) == 0 && csw_residue == 0,
	      "INQUIRY (r %d)", r);
	/* power-on UNIT ATTENTION: first TUR fails, REQUEST SENSE says
	   06/29/00 and clears it, the next TUR passes */
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 1, "TEST UNIT READY: UNIT ATTENTION (r %d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x03; cb[4] = 18;
	r = msc_cmd(cb, 6, 1, buf, 18);
	CHECK(r == 0 && buf[2] == 6 && buf[12] == 0x29 && buf[13] == 0,
	      "REQUEST SENSE: 06/29/00 (r %d, %x/%02x/%02x)", r, buf[2],
	      buf[12], buf[13]);
	CHECK(model_uhci_msc_ua_reported(0) == 1, "UA counted");
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 0, "TEST UNIT READY (r %d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x25;
	r = msc_cmd(cb, 10, 1, buf, 8);
	CHECK(r == 0 && buf[3] == NBLK - 1 && buf[6] == 2 && buf[7] == 0,
	      "READ CAPACITY (r %d)", r);

	for (i = 0; i < (int)sizeof wbuf; i++)
		wbuf[i] = (uint8_t)(i * 13 + 5);
	rw10(cb, 0x2A, 3, 8);
	f0 = model_uhci_frames();
	r = msc_cmd(cb, 10, 0, wbuf, sizeof wbuf);
	CHECK(r == 0 && csw_residue == 0, "WRITE(10) (r %d)", r);
	CHECK(model_uhci_frames() - f0 >= 4, "4 KiB takes several frames "
	      "(%lu)", model_uhci_frames() - f0);
	CHECK(memcmp(image + 3 * 512, wbuf, sizeof wbuf) == 0, "image written");
	CHECK(image[2 * 512 + 511] == (uint8_t)((2 * 512 + 511) * 7) &&
	      image[11 * 512] == (uint8_t)(11 * 512 * 7), "neighbours intact");
	rw10(cb, 0x28, 2, 10);
	r = msc_cmd(cb, 10, 1, rbuf, sizeof rbuf);
	CHECK(r == 0 && memcmp(rbuf + 512, wbuf, sizeof wbuf) == 0 &&
	      memcmp(rbuf, image + 2 * 512, 512) == 0 &&
	      memcmp(rbuf + 9 * 512, image + 11 * 512, 512) == 0,
	      "READ(10) compare (r %d)", r);

	memset(cb, 0, sizeof cb);
	cb[0] = 0x1A; cb[2] = 0x3F; cb[4] = 192;
	r = msc_cmd(cb, 6, 1, buf, 192);
	CHECK(r == 0 && buf[0] == 23 && csw_residue == 168 && !data_stalled,
	      "MODE SENSE(6) short (r %d residue %u)", r, csw_residue);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x1E; cb[4] = 1;
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 0 && model_uhci_msc_prevent(0) == 1, "PREVENT");

	/* unknown opcode, then REQUEST SENSE */
	memset(cb, 0, sizeof cb);
	cb[0] = 0xC7;
	r = msc_cmd(cb, 6, 0, NULL, 0);
	CHECK(r == 1, "unknown opcode -> CSW 1 (r %d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x03; cb[4] = 18;
	r = msc_cmd(cb, 6, 1, buf, 18);
	CHECK(r == 0 && buf[0] == 0x70 && (buf[2] & 0xf) == 5 &&
	      buf[12] == 0x20, "sense ILLEGAL REQUEST/0x20 (r %d)", r);
	r = msc_cmd(cb, 6, 1, buf, 18);
	CHECK(r == 0 && (buf[2] & 0xf) == 0 && buf[12] == 0, "sense cleared");

	/* unknown opcode expecting data: bulk IN stalls, clear, CSW */
	memset(cb, 0, sizeof cb);
	cb[0] = 0xC7;
	r = msc_cmd(cb, 6, 1, buf, 36);
	CHECK(r == 1 && data_stalled && csw_residue == 36,
	      "stall + clear-halt recovery (r %d stalled %d residue %u)", r,
	      data_stalled, csw_residue);
	rw10(cb, 0x28, NBLK - 1, 2);
	r = msc_cmd(cb, 10, 1, rbuf, 1024);
	CHECK(r == 1 && data_stalled, "READ past end -> fail (r %d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x03; cb[4] = 18;
	r = msc_cmd(cb, 6, 1, buf, 18);
	CHECK(r == 0 && (buf[2] & 0xf) == 5 && buf[12] == 0x21,
	      "sense LBA out of range");

	/* wrong toggle on bulk OUT: device ACKs and discards */
	{
		uint8_t cbw[31];
		int t = tog_out2 ^ 1;

		memset(cb, 0, sizeof cb);
		mkcbw(cbw, cb, 6, 0, 0);
		r = bulk(MSC_ADDR, 2, 0, cbw, 31, &t);
		CHECK(r == 31 && v(MODEL_UHCI_V_TOGGLE_OUT) == 1,
		      "toggle-out violation (r %d)", r);
		r = msc_cmd(cb, 6, 0, NULL, 0);
		CHECK(r == 0, "TUR after discarded CBW (r %d)", r);
	}

	/* invalid CBW: both pipes stall until BOT reset */
	{
		uint8_t cbw[31];

		memset(cb, 0, sizeof cb);
		mkcbw(cbw, cb, 6, 0, 0);
		cbw[0] = 'X';
		r = bulk(MSC_ADDR, 2, 0, cbw, 31, &tog_out2);
		CHECK(r == 31 && v(MODEL_UHCI_V_BAD_CBW) == 1, "bad CBW taken");
		r = bulk(MSC_ADDR, 1, 1, buf, 13, &tog_in1);
		CHECK(r == -1 && (last_st & TD_STALLED), "bulk IN stalled");
		clear_halt(0x81);
		r = bulk(MSC_ADDR, 1, 1, buf, 13, &tog_in1);
		CHECK(r == -1, "still stalled until reset");
		r = ctrl(MSC_ADDR, 0, 64, 0x21, 0xFF, 0, 0, 0, NULL);
		CHECK(r == 0, "Bulk-Only Mass Storage Reset");
		clear_halt(0x81);
		clear_halt(0x02);
		r = ctrl(MSC_ADDR, 0, 64, 0x82, 0, 0, 0x81, 2, buf);
		CHECK(r == 2 && buf[0] == 0, "GET_STATUS ep not halted");
		memset(cb, 0, sizeof cb);
		r = msc_cmd(cb, 6, 0, NULL, 0);
		CHECK(r == 0, "TUR after reset recovery (r %d)", r);
	}
	wr16(USBSTS, 0x3f);

	/* --- LS keyboard on port 2 ---------------------------------------- */
	port_reset(1, 50);
	CHECK(rd16(PORTSC(1)) == (0x80 | PS_CCS | PS_PED | PS_DM | PS_LSDA),
	      "port 2 LS enabled 0x%x", rd16(PORTSC(1)));
	r = ctrl(0, 0, 8, 0x80, 6, 0x100, 0, 18, buf);
	CHECK(r == -1 && v(MODEL_UHCI_V_LS_NO_LSBIT) >= 1,
	      "LS device ignores FS tokens");
	wr16(USBSTS, 0x3f);
	/* short packet with SPD: 64 requested, 18 sent in 8-byte packets */
	wr16(USBINTR, 0x08);
	short_stops = 0;
	r = ctrl_ioc(0, 1, 8, 0x80, 6, 0x100, 0, 64, buf, 0);
	CHECK(r == 18 && short_stops == 1 && buf[7] == 8 && buf[8] == 0x09,
	      "SPD short packet (r %d stops %d)", r, short_stops);
	CHECK((rd16(USBSTS) & STS_USBINT) && model_uhci_irq_level(),
	      "short packet interrupt");
	wr16(USBINTR, 0x04);
	CHECK(!model_uhci_irq_level(), "SP irq masked, no IOC cause");
	wr16(USBINTR, 0x0f);
	wr16(USBSTS, 0x3f);

	r = ctrl(0, 1, 8, 0x00, 5, KBD_ADDR, 0, 0, NULL);
	CHECK(r == 0 && model_uhci_dev_addr(1) == KBD_ADDR, "kbd address");
	r = ctrl(KBD_ADDR, 1, 8, 0x80, 6, 0x200, 0, 255, buf);
	CHECK(r == 34 && buf[14] == 3 && buf[15] == 1 && buf[16] == 1 &&
	      buf[18 + 1] == 0x21 && buf[27 + 2] == 0x81 && buf[27 + 3] == 3,
	      "kbd cfg desc (r %d)", r);
	r = ctrl(KBD_ADDR, 1, 8, 0x81, 6, 0x2200, 0, 63, buf);
	CHECK(r == 63 && v(MODEL_UHCI_V_REQ_STATE) == 0,
	      "report desc readable in address state (r %d)", r);
	r = ctrl(KBD_ADDR, 1, 8, 0x00, 9, 1, 0, 0, NULL);
	CHECK(r == 0 && model_uhci_dev_config(1) == 1, "kbd SET_CONFIG");
	r = ctrl(KBD_ADDR, 1, 8, 0x81, 6, 0x2200, 0, 63, buf);
	CHECK(r == 63 && buf[0] == 0x05 && buf[62] == 0xC0, "report desc");
	r = ctrl(KBD_ADDR, 1, 8, 0x21, 0x0B, 0, 0, 0, NULL);
	CHECK(r == 0 && model_uhci_kbd_protocol(1) == 0, "SET_PROTOCOL boot");
	r = ctrl(KBD_ADDR, 1, 8, 0x21, 0x0A, 0, 0, 0, NULL);
	CHECK(r == 0 && model_uhci_kbd_idle(1) == 0, "SET_IDLE 0");
	buf[0] = 0x02;
	r = ctrl(KBD_ADDR, 1, 8, 0x21, 0x09, 0x200, 0, 1, buf);
	CHECK(r == 1 && model_uhci_kbd_leds(1) == 2, "SET_REPORT LEDs");

	/* interrupt IN: NAK, then data */
	kt = 2048;
	mktd(kt, LP_T, TD_ACTIVE | TD_CERR3 | TD_LS | TD_IOC | TD_SPD,
	     tok(PID_IN, KBD_ADDR, 1, 0, 8), bus(IBUF));
	w32(qh(QH_INT) + 4, bus(td(kt)));
	ticks(3);
	st = r32(td(kt) + 4);
	CHECK((st & (TD_ACTIVE | TD_NAK)) == (TD_ACTIVE | TD_NAK) &&
	      ((st >> 27) & 3) == 3, "interrupt IN NAKs (0x%x)", st);
	CHECK(model_uhci_kbd_press(1, key_a) == 0, "press");
	ticks(1);
	st = r32(td(kt) + 4);
	CHECK(!(st & TD_ACTIVE) && actlen(st) == 8 &&
	      memcmp(mem + IBUF, key_a, 8) == 0 &&
	      (r32(qh(QH_INT) + 4) & LP_T), "report delivered (0x%x)", st);
	CHECK(rd16(USBSTS) & STS_USBINT, "IOC on interrupt TD");
	wr16(USBSTS, 0x3f);
	/* host uses the wrong toggle: data ACKed by HC but discarded */
	mktd(kt, LP_T, TD_ACTIVE | TD_CERR3 | TD_LS | TD_IOC,
	     tok(PID_IN, KBD_ADDR, 1, 0, 8), bus(IBUF));
	w32(qh(QH_INT) + 4, bus(td(kt)));
	model_uhci_kbd_press(1, key_b);
	ticks(1);
	st = r32(td(kt) + 4);
	CHECK((st & TD_ACTIVE) && v(MODEL_UHCI_V_TOGGLE_IN) == 1 &&
	      model_uhci_kbd_pending(1) == 0, "toggle-in discard (0x%x)", st);
	w32(qh(QH_INT) + 4, LP_T);
	r = ctrl(KBD_ADDR, 1, 8, 0xA1, 0x01, 0x100, 0, 8, buf);
	CHECK(r == 8 && memcmp(buf, key_b, 8) == 0, "GET_REPORT");

	/* remote wakeup on a suspended port */
	r = ctrl(KBD_ADDR, 1, 8, 0x00, 3, 1, 0, 0, NULL);
	CHECK(r == 0, "SET_FEATURE remote wakeup");
	wr16(PORTSC(1), PS_PED | PS_SUSP);
	model_uhci_kbd_press(1, key_a);
	CHECK(rd16(PORTSC(1)) & PS_RD, "resume detect on port");
	CHECK(rd16(PORTSC(1)) & PS_DP, "K state while resuming");
	wr16(PORTSC(1), PS_PED);
	CHECK(!(rd16(PORTSC(1)) & (PS_RD | PS_SUSP)), "resumed");

	/* --- cycle guard ---------------------------------------------------- */
	h0 = model_uhci_host_errors();
	w32(qh(QH_BULK), bus(qh(QH_INT)) | LP_Q);	/* reclamation loop */
	f0 = model_uhci_frames();
	ticks(5);
	CHECK(model_uhci_schedule_loops() == 0 &&
	      model_uhci_frames() == f0 + 5, "idle reclamation loop quiet");
	/* a NAKing TD inside the loop: budget ends each frame */
	mktd(kt, LP_T, TD_ACTIVE | TD_CERR3,
	     tok(PID_IN, MSC_ADDR, 1, tog_in1, 64), bus(IBUF));
	w32(qh(QH_INT) + 4, bus(td(kt)));
	ticks(2);
	CHECK(model_uhci_schedule_loops() == 0 &&
	      model_uhci_frames() == f0 + 7 &&
	      (r32(td(kt) + 4) & TD_NAK), "NAK loop ends on budget");
	w32(qh(QH_INT) + 4, LP_T);
	w32(qh(QH_BULK), LP_T);
	/* a TD that links to itself */
	mktd(4000, bus(td(4000)), 0, tok(PID_IN, 1, 1, 0, 8), 0);
	for (i = 0; i < 1024; i++)
		w32(FL2 + 4u * i, bus(td(4000)));
	model_uhci_io_write(FLBASE, 4, bus(FL2));
	ticks(1);
	CHECK(model_uhci_schedule_loops() == 1, "TD cycle guard (%lu)",
	      model_uhci_schedule_loops());
	CHECK(!(rd16(USBSTS) & STS_HALTED) && model_uhci_host_errors() == h0,
	      "guard is not an error");
	model_uhci_io_write(FLBASE, 4, bus(FL));

	/* --- isochronous TD (counted) ------------------------------------ */
	mktd(4001, bus(qh(QH_INT)) | LP_Q, TD_ACTIVE | TD_IOS,
	     tok(PID_OUT, 9, 1, 0, 16), bus(IBUF));
	w32(FL + 4u * (rd16(FRNUM) & 0x3ffu), bus(td(4001)));
	ticks(1);
	CHECK(model_uhci_isoc_tds() == 1 && !(r32(td(4001) + 4) & TD_ACTIVE),
	      "isoc TD executed once");
	schedule_init();

	/* --- bus master off ------------------------------------------------- */
	model_uhci_set_bus_master(0);
	f0 = model_uhci_frames();
	ticks(2);
	CHECK(model_uhci_no_master() == 2 && model_uhci_frames() == f0,
	      "no DMA without bus master");
	model_uhci_set_bus_master(1);

	/* --- bad DMA: HOST SYSTEM ERROR ------------------------------------ */
	wr16(USBSTS, 0x3f);
	model_uhci_io_write(FLBASE, 4, 0x70000000u);
	ticks(1);
	CHECK((rd16(USBSTS) & (STS_HSE | STS_HALTED)) == (STS_HSE | STS_HALTED)
	      && model_uhci_host_errors() == h0 + 1 &&
	      model_uhci_irq_level() && !(rd16(USBCMD) & CMD_RS),
	      "HSE on bad bus address (STS 0x%x)", rd16(USBSTS));
	wr16(USBSTS, 0x3f);
	model_uhci_io_write(FLBASE, 4, bus(FL));
	wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);

	/* --- HC process error: bad PID ---------------------------------- */
	mktd(0, LP_T, TD_ACTIVE | TD_CERR3, tok(0x55, 1, 0, 0, 8), bus(IBUF));
	w32(qh(QH_CTL) + 4, bus(td(0)));
	ticks(1);
	CHECK((rd16(USBSTS) & (STS_HCPE | STS_HALTED)) ==
	      (STS_HCPE | STS_HALTED) && model_uhci_irq_level(),
	      "HC process error (STS 0x%x)", rd16(USBSTS));
	w32(qh(QH_CTL) + 4, LP_T);
	wr16(USBSTS, 0x3f);
	wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);

	/* --- the devices still work ---------------------------------------- */
	rw10(cb, 0x28, 3, 1);
	r = msc_cmd(cb, 10, 1, rbuf, 512);
	CHECK(r == 0 && memcmp(rbuf, wbuf, 512) == 0, "READ after errors");
	test_flaky(0, MODEL_UHCI_ROOT, image, NBLK);
	CHECK(model_uhci_msc_flaky(0, MODEL_UHCI_ROOT, 1, 3, MODEL_MSC_NR_READ,
	      2, 0xFF, 0xFF) == 0, "flaky: armed before the unplug");

	/* --- SWDBG: one transaction, then RS clears ----------------------- */
	{
		unsigned fr = rd16(FRNUM);

		mktd(0, LP_T, TD_ACTIVE | TD_CERR3,
		     tok(PID_IN, MSC_ADDR, 1, tog_in1, 64), bus(IBUF));
		w32(qh(QH_BULK) + 4, bus(td(0)));
		wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP | 0x20);
		ticks(1);
		CHECK((rd16(USBSTS) & STS_HALTED) && !(rd16(USBCMD) & CMD_RS) &&
		      rd16(FRNUM) == fr && (r32(td(0) + 4) & TD_NAK),
		      "SWDBG single step");
		w32(qh(QH_BULK) + 4, LP_T);
		wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);
	}

	/* --- detach: connect change -------------------------------------- */
	model_uhci_detach(0);
	CHECK(model_uhci_msc_flaky(0, MODEL_UHCI_ROOT, 1, 3, MODEL_MSC_NR_READ,
	      2, 0xFF, 0xFF) == -1 &&
	      model_uhci_msc_flaky_failed(0, MODEL_UHCI_ROOT) == 0 &&
	      model_uhci_msc_flaky_ua(0, MODEL_UHCI_ROOT) == 0,
	      "flaky: unplugged, arm and counters gone");
	CHECK(rd16(PORTSC(0)) == (0x80 | PS_CSC | PS_PEDC),
	      "detach -> CSC|PEDC 0x%x", rd16(PORTSC(0)));
	wr16(PORTSC(0), PS_CSC | PS_PEDC);
	CHECK(rd16(PORTSC(0)) == 0x80, "changes cleared");
	r = ctrl(MSC_ADDR, 0, 64, 0x80, 0, 0, 0, 2, buf);
	CHECK(r == -1, "detached device silent");
	wr16(USBSTS, 0x3f);

	/* --- HCRESET: ports disabled, re-detected ------------------------ */
	wr16(USBCMD, CMD_HCRESET);
	CHECK(rd16(USBSTS) == STS_HALTED && rd16(USBINTR) == 0 &&
	      rd16(FRNUM) == 0, "HCRESET registers");
	CHECK(rd16(PORTSC(1)) == (0x80 | PS_CCS | PS_CSC | PS_DM | PS_LSDA),
	      "HCRESET port 2 0x%x", rd16(PORTSC(1)));
	CHECK(model_uhci_dev_addr(1) == KBD_ADDR, "no USB reset on HCRESET");
	wr16(PORTSC(1), PS_PED);
	CHECK(!(rd16(PORTSC(1)) & PS_PED), "enable needs a port reset");

	/* --- violations ----------------------------------------------------- */
	CHECK(v(MODEL_UHCI_V_SETUP_BUSY) == 1 && v(MODEL_UHCI_V_CTRL_SEQ) == 0 &&
	      v(MODEL_UHCI_V_COLLISION) == 0 && v(MODEL_UHCI_V_OVERSIZE) == 0,
	      "no unexpected violations");
	CHECK(model_uhci_violations() ==
	      v(MODEL_UHCI_V_SHORT_RESET) + v(MODEL_UHCI_V_UNCONF_EP) +
	      v(MODEL_UHCI_V_TOGGLE_OUT) + v(MODEL_UHCI_V_TOGGLE_IN) +
	      v(MODEL_UHCI_V_BAD_CBW) + v(MODEL_UHCI_V_LS_NO_LSBIT) +
	      v(MODEL_UHCI_V_REQ_STATE) + v(MODEL_UHCI_V_SETUP_BUSY),
	      "violation total %lu",
	      model_uhci_violations());

	/* --- full-speed hub on root port 1 --------------------------------- */
	{
		unsigned long v0, w0;
		long ps;
		int hk;

		v0 = model_uhci_violations();
		CHECK(model_uhci_attach_hub(0) == 0, "attach hub");
		CHECK(model_uhci_attach_hub(0) == -1, "hub: port occupied");
		CHECK(model_uhci_attach_hub(1) == -1, "hub: kbd on port 2");
		CHECK(model_uhci_hub_attach_kbd(1, 0, 0) == -1,
		      "no hub on port 2");
		CHECK(model_uhci_hub_attach_kbd(0, 4, 0) == -1, "hport 4 bad");
		CHECK(model_uhci_hub_attach_kbd(0, 0, 1) == 0, "LS kbd hport 0");
		CHECK(model_uhci_hub_attach_kbd(0, 0, 0) == -1, "hport busy");
		CHECK(model_uhci_hub_attach_msc(0, 2, image, NBLK) == 0,
		      "msc on hport 2");
		CHECK(model_uhci_hub_configured(0) == 0 &&
		      model_uhci_hub_configured(1) == -1, "hub unconfigured");
		CHECK(model_uhci_hub_port_power(0, 0) == 0 &&
		      model_uhci_hub_port_status(0, 0) == 0,
		      "hub ports unpowered");
		CHECK(rd16(PORTSC(0)) == (0x80 | PS_CCS | PS_CSC | PS_DP),
		      "hub connects FS 0x%x", rd16(PORTSC(0)));

		schedule_init();
		wr16(FRNUM, 0);
		wr16(USBINTR, 0x0f);
		wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);
		port_reset(0, 50);
		CHECK(rd16(PORTSC(0)) == (0x80 | PS_CCS | PS_PED | PS_DP),
		      "hub port enabled 0x%x", rd16(PORTSC(0)));

		/* enumerate the hub */
		r = ctrl(0, 0, 8, 0x80, 6, 0x100, 0, 8, buf);
		CHECK(r == 8 && buf[4] == 9 && buf[7] == 64,
		      "hub dev desc 8 (r %d class %u)", r, buf[4]);
		r = ctrl(0, 0, 64, 0x00, 5, HUB_ADDR, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_dev_addr(0) == HUB_ADDR &&
		      model_uhci_dev_state(0) == MODEL_UHCI_DEV_ADDRESS,
		      "hub SET_ADDRESS");
		r = ctrl(HUB_ADDR, 0, 64, 0x80, 6, 0x100, 0, 18, buf);
		CHECK(r == 18 && buf[4] == 9 && buf[5] == 0 && buf[6] == 0 &&
		      buf[17] == 1, "hub dev desc (r %d)", r);
		r = ctrl(HUB_ADDR, 0, 64, 0x80, 6, 0x200, 0, 255, buf);
		CHECK(r == 25 && buf[2] == 25 && (buf[7] & 0x40) &&
		      buf[9 + 5] == 9 && buf[9 + 4] == 1 &&
		      buf[18 + 2] == 0x81 && buf[18 + 3] == 3 &&
		      buf[18 + 4] == 1 && buf[18 + 6] == 255,
		      "hub cfg desc (r %d)", r);
		r = ctrl(HUB_ADDR, 0, 64, 0x80, 0, 0, 0, 2, buf);
		CHECK(r == 2 && (buf[0] & 1), "hub self-powered status");
		r = ctrl(HUB_ADDR, 0, 64, 0x00, 9, 1, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hub_configured(0) == 1 &&
		      model_uhci_dev_config(0) == 1, "hub SET_CONFIG");

		/* hub class descriptor and status */
		r = ctrl(HUB_ADDR, 0, 64, 0xA0, 6, 0x2900, 0, 71, buf);
		CHECK(r == 9 && buf[0] == 9 && buf[1] == 0x29 && buf[2] == 4 &&
		      buf[3] == 0x09 && buf[4] == 0 && buf[5] == 50 &&
		      buf[7] == 0 && buf[8] == 0xFF,
		      "hub descriptor (r %d)", r);
		r = ctrl(HUB_ADDR, 0, 64, 0xA0, 0, 0, 0, 4, buf);
		CHECK(r == 4 && !buf[0] && !buf[1] && !buf[2] && !buf[3],
		      "GetHubStatus");
		CHECK(hub_port_status(1) == 0, "port 1 off: not connected");
		hub_tog = 0;
		CHECK(hub_poll(3) == -1, "status change: NAK, nothing changed");

		/* power all ports; connections appear after power-good */
		for (i = 1; i <= 4; i++)
			CHECK(hub_port_feature(1, PORT_POWER, i) == 0,
			      "PORT_POWER %d", i);
		CHECK(model_uhci_hub_port_power(0, 0) == 1, "port powered");
		ps = hub_port_status(1);
		CHECK(ps == 0x0100, "powered, not yet connected (0x%lx)", ps);
		CHECK(hub_poll(3) == -1, "status change: NAK during power-good");
		ticks(60);
		r = hub_poll(3);
		CHECK(r == 0x0A, "status change: ports 1 and 3 (0x%x)", r);
		ps = hub_port_status(1);
		CHECK(ps == (0x0301 | 0x0001L << 16),
		      "port 1: power|LS|connection, C_CONNECTION (0x%lx)", ps);
		ps = hub_port_status(3);
		CHECK(ps == (0x0101 | 0x0001L << 16),
		      "port 3: FS connected (0x%lx)", ps);
		CHECK(hub_port_status(2) == 0x0100, "port 2 empty");
		CHECK(hub_port_feature(0, C_PORT_CONNECTION, 1) == 0 &&
		      hub_port_feature(0, C_PORT_CONNECTION, 3) == 0,
		      "clear C_PORT_CONNECTION");
		CHECK(hub_poll(3) == -1, "status change: NAK after clear");

		/* reset port 1, enumerate the LS keyboard behind the hub */
		CHECK(hub_port_feature(1, PORT_RESET, 1) == 0, "PORT_RESET 1");
		CHECK(model_uhci_hub_port_resets(0, 0) == 1 &&
		      model_uhci_hub_dev_state(0, 0) == MODEL_UHCI_DEV_RESET,
		      "kbd sees reset");
		ps = hub_port_status(1);
		CHECK((ps & 0xffff) == 0x0311, "port 1 in reset (0x%lx)", ps);
		r = hub_poll(30);
		CHECK(r == 0x02, "status change: port 1 (0x%x)", r);
		ps = hub_port_status(1);
		CHECK(ps == (0x0303 | 0x0010L << 16),
		      "port 1 enabled LS, C_RESET (0x%lx)", ps);
		CHECK(model_uhci_hub_dev_state(0, 0) == MODEL_UHCI_DEV_DEFAULT,
		      "kbd default");
		CHECK(hub_port_feature(0, C_PORT_RESET, 1) == 0, "clear C_RESET");
		r = ctrl(0, 1, 8, 0x80, 6, 0x100, 0, 18, buf);
		CHECK(r == 18 && buf[4] == 0 && buf[10] == 1,
		      "kbd behind hub: dev desc (r %d)", r);
		r = ctrl(0, 1, 8, 0x00, 5, HKBD_ADDR, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hub_dev_addr(0, 0) == HKBD_ADDR,
		      "kbd behind hub: SET_ADDRESS");
		r = ctrl(HKBD_ADDR, 1, 8, 0x00, 9, 1, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hub_dev_config(0, 0) == 1 &&
		      model_uhci_hub_dev_state(0, 0) ==
		      MODEL_UHCI_DEV_CONFIGURED, "kbd behind hub: SET_CONFIG");
		CHECK(model_uhci_hub_kbd_press(0, 0, key_a) == 0, "hub press");
		hk = 2049;
		mktd(hk, LP_T, TD_ACTIVE | TD_CERR3 | TD_LS | TD_SPD,
		     tok(PID_IN, HKBD_ADDR, 1, 0, 8), bus(IBUF + 64));
		w32(qh(QH_INT) + 4, bus(td(hk)));
		ticks(2);
		st = r32(td(hk) + 4);
		CHECK(!(st & TD_ACTIVE) && actlen(st) == 8 &&
		      memcmp(mem + IBUF + 64, key_a, 8) == 0,
		      "report through the hub (0x%x)", st);
		w32(qh(QH_INT) + 4, LP_T);

		/* reset port 3, enumerate the FS disk, one INQUIRY */
		CHECK(hub_port_feature(1, PORT_RESET, 3) == 0, "PORT_RESET 3");
		r = hub_poll(30);
		CHECK(r == 0x08, "status change: port 3 (0x%x)", r);
		ps = hub_port_status(3);
		CHECK(ps == (0x0103 | 0x0010L << 16),
		      "port 3 enabled FS (0x%lx)", ps);
		hub_port_feature(0, C_PORT_RESET, 3);
		r = ctrl(0, 0, 64, 0x80, 6, 0x100, 0, 18, buf);
		CHECK(r == 18 && buf[7] == 64 && buf[10] == 2,
		      "msc behind hub: dev desc (r %d)", r);
		r = ctrl(0, 0, 64, 0x00, 5, HMSC_ADDR, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hub_dev_addr(0, 2) == HMSC_ADDR,
		      "msc behind hub: SET_ADDRESS");
		r = ctrl(HMSC_ADDR, 0, 64, 0x00, 9, 1, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hub_dev_config(0, 2) == 1,
		      "msc behind hub: SET_CONFIG");
		msc_addr = HMSC_ADDR;
		tog_in1 = tog_out2 = 0;
		memset(cb, 0, sizeof cb);
		cb[0] = 0x12; cb[4] = 36;
		r = msc_cmd(cb, 6, 1, buf, 36);
		CHECK(r == 0 && buf[1] == 0x80 &&
		      memcmp(buf + 8, "UXMODEL ", 8) == 0 && csw_residue == 0,
		      "INQUIRY behind the hub (r %d)", r);
		memset(cb, 0, sizeof cb);
		r = msc_cmd(cb, 6, 0, NULL, 0);
		CHECK(r == 1 && model_uhci_hub_msc_ua_reported(0, 2) == 1,
		      "UNIT ATTENTION behind the hub (r %d)", r);
		test_flaky(0, 2, image, NBLK);
		CHECK(model_uhci_violations() == v0,
		      "hub: no violations so far (%lu)",
		      model_uhci_violations() - v0);
		/* wrong speed behind the hub: still a violation, no answer */
		w0 = v(MODEL_UHCI_V_LS_NO_LSBIT);
		r = ctrl(HKBD_ADDR, 0, 8, 0x80, 0, 0, 0, 2, buf);
		CHECK(r == -1 && v(MODEL_UHCI_V_LS_NO_LSBIT) > w0,
		      "LS kbd behind hub ignores FS tokens");
		w0 = v(MODEL_UHCI_V_LSBIT_FS);
		r = ctrl(HMSC_ADDR, 1, 64, 0x80, 0, 0, 0, 2, buf);
		CHECK(r == -1 && v(MODEL_UHCI_V_LSBIT_FS) > w0,
		      "FS disk behind hub ignores LS tokens");
		wr16(USBSTS, 0x3f);
		{
			FILE *nf = fopen("/dev/null", "w");

			if (nf) {
				model_uhci_dump(nf);
				fclose(nf);
			}
		}
		v0 = model_uhci_violations();

		/* detach the keyboard: C_CONNECTION, its address goes silent */
		model_uhci_hub_detach(0, 0);
		CHECK(model_uhci_hub_dev_state(0, 0) == -1, "kbd gone");
		r = hub_poll(3);
		CHECK(r == 0x02, "status change after detach (0x%x)", r);
		ps = hub_port_status(1);
		CHECK(ps == (0x0100 | 0x0001L << 16),
		      "port 1: disconnected, disabled (0x%lx)", ps);
		hub_port_feature(0, C_PORT_CONNECTION, 1);
		CHECK(hub_poll(3) == -1, "status change: quiet again");
		r = ctrl(HKBD_ADDR, 1, 8, 0x80, 0, 0, 0, 2, buf);
		CHECK(r == -1 && (last_st & TD_CRCTO), "old kbd address silent");
		wr16(USBSTS, 0x3f);

		/* port power off: the disk is powered off and goes silent */
		CHECK(hub_port_feature(0, PORT_POWER, 3) == 0, "port 3 off");
		CHECK(hub_port_status(3) == 0 &&
		      model_uhci_hub_dev_state(0, 2) == MODEL_UHCI_DEV_POWERED,
		      "port 3 off: disk powered off");
		CHECK(model_uhci_dev_state(0) == MODEL_UHCI_DEV_CONFIGURED &&
		      model_uhci_dev_addr(0) == HUB_ADDR, "hub itself intact");
		CHECK(model_uhci_violations() == v0,
		      "hub: no violations (%lu)", model_uhci_violations() - v0);

		/* deliberate host errors */
		w0 = v(MODEL_UHCI_V_HUB_PORT);
		r = ctrl(HUB_ADDR, 0, 64, 0xA3, 0, 0, 0, 4, buf);
		CHECK(r == -1 && v(MODEL_UHCI_V_HUB_PORT) == w0 + 1,
		      "GetPortStatus port 0 stalls");
		r = hub_port_feature(1, PORT_POWER, 5);
		CHECK(r == -1 && v(MODEL_UHCI_V_HUB_PORT) == w0 + 2,
		      "SetPortFeature port 5 stalls");
		r = hub_port_feature(1, PORT_RESET, 3);
		CHECK(r == 0 && v(MODEL_UHCI_V_HUB_UNPOWERED) == 1 &&
		      model_uhci_hub_port_resets(0, 2) == 1,
		      "PORT_RESET unpowered: ignored, counted");
		CHECK(model_uhci_violations() == v0 + 3,
		      "hub: exactly the deliberate violations");

		/* hub reset: downstream ports lose power */
		hub_port_feature(1, PORT_POWER, 3);
		ticks(60);
		CHECK(model_uhci_hub_port_power(0, 2) == 1 &&
		      (model_uhci_hub_port_status(0, 2) & 1),
		      "port 3 powered again");
		port_reset(0, 50);
		CHECK(model_uhci_hub_configured(0) == 0 &&
		      model_uhci_dev_state(0) == MODEL_UHCI_DEV_DEFAULT &&
		      model_uhci_hub_port_power(0, 2) == 0 &&
		      model_uhci_hub_port_status(0, 2) == 0 &&
		      model_uhci_hub_dev_state(0, 2) == MODEL_UHCI_DEV_POWERED,
		      "hub reset powers its ports off");

		/* detaching the hub takes everything below it */
		model_uhci_detach(0);
		CHECK(model_uhci_hub_dev_state(0, 2) == -1 &&
		      model_uhci_hub_configured(0) == -1 &&
		      model_uhci_dev_state(0) == -1, "hub detached");
		CHECK(model_uhci_violations() == v0 + 3,
		      "hub: violations stable");
		wr16(PORTSC(0), PS_CSC | PS_PEDC);
		msc_addr = MSC_ADDR;
	}

	/* --- HID: boot mouse (LS) on root port 2 --------------------------- */
	{
		static const uint8_t m1[4] = { 0x01, 0x05, 0xFB, 0x01 };
		static const uint8_t m2[4] = { 0x04, 0x80, 0x7F, 0xFF };
		static const uint8_t k1[8] = { 0x02, 0, 0x04, 0x05, 0, 0, 0, 0 };
		static const uint8_t z8[8] = { 0 };
		unsigned long v0, rq0;
		int R = MODEL_UHCI_ROOT, mt = 0, f;

		v0 = model_uhci_violations();
		rq0 = v(MODEL_UHCI_V_REQ_STATE);
		CHECK(model_uhci_hid_kind(1, R) == MODEL_UHCI_HID_KBD,
		      "hid_kind sees the old keyboard");
		CHECK(model_uhci_hid_detach(1, R) == 0 &&
		      model_uhci_hid_kind(1, R) == -1 &&
		      model_uhci_hid_detach(1, R) == -1, "hid_detach");
		CHECK(rd16(PORTSC(1)) & PS_CSC, "unplug: connect change");
		wr16(PORTSC(1), PS_CSC | PS_PEDC);
		CHECK(model_uhci_hid_attach(1, R, 3, 1) == -1, "bad kind");
		CHECK(model_uhci_hid_attach(1, R, MODEL_UHCI_HID_MOUSE, 1) == 0,
		      "plug LS mouse");
		CHECK(model_uhci_hid_attach(1, R, MODEL_UHCI_HID_KBD, 0) == -1,
		      "port occupied");
		CHECK(model_uhci_hid_attach(1, 0, MODEL_UHCI_HID_KBD, 0) == -1,
		      "no hub on port 2");
		CHECK(model_uhci_hid_kind(1, R) == MODEL_UHCI_HID_MOUSE &&
		      model_uhci_hid_leds(1, R) == -1 &&
		      model_uhci_kbd_leds(1) == -1 &&
		      model_uhci_hid_protocol(1, R) == 1 &&
		      model_uhci_hid_idle(1, R) == 0 &&
		      model_uhci_hid_pending(1, R) == 0 &&
		      model_uhci_hid_halted(1, R) == 0, "mouse power-on state");
		CHECK(model_uhci_hid_report(1, R, k1, 8) == -1,
		      "8-byte report to a mouse refused");

		wr16(USBSTS, 0x3f);
		wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);
		port_reset(1, 50);
		CHECK(rd16(PORTSC(1)) == (0x80 | PS_CCS | PS_PED | PS_DM | PS_LSDA),
		      "mouse port enabled 0x%x", rd16(PORTSC(1)));
		r = ctrl(0, 1, 8, 0x80, 6, 0x100, 0, 8, buf);
		CHECK(r == 8 && buf[7] == 8, "mouse dev desc 8 (r %d)", r);
		r = ctrl(0, 1, 8, 0x00, 5, MOUSE_ADDR, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_dev_addr(1) == MOUSE_ADDR,
		      "mouse SET_ADDRESS");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x80, 6, 0x100, 0, 18, buf);
		CHECK(r == 18 && buf[4] == 0 && buf[10] == 4 && buf[11] == 0,
		      "mouse dev desc (r %d)", r);
		r = ctrl(MOUSE_ADDR, 1, 8, 0x80, 6, 0x200, 0, 255, buf);
		CHECK(r == 34 && buf[2] == 34 && (buf[7] & 0x20) &&
		      buf[9 + 4] == 1 && buf[9 + 5] == 3 && buf[9 + 6] == 1 &&
		      buf[9 + 7] == 2 && buf[18 + 1] == 0x21 &&
		      buf[18 + 2] == 0x11 && buf[18 + 3] == 0x01 &&
		      buf[18 + 5] == 1 && buf[18 + 6] == 0x22 &&
		      buf[18 + 7] == 52 && buf[18 + 8] == 0 &&
		      buf[27 + 2] == 0x81 && buf[27 + 3] == 3 &&
		      buf[27 + 4] == 4 && buf[27 + 5] == 0 && buf[27 + 6] == 10,
		      "mouse cfg desc 3/1/2, HID, ep 0x81 int 4 (r %d)", r);
		{
			uint8_t cfg[34];

			memcpy(cfg, buf, sizeof cfg);
			r = ctrl(MOUSE_ADDR, 1, 8, 0x81, 6, 0x2100, 0, 9, buf);
			CHECK(r == 9 && memcmp(buf, cfg + 18, 9) == 0,
			      "GET_DESCRIPTOR(HID) = the one in the config "
			      "(r %d)", r);
		}
		r = ctrl(MOUSE_ADDR, 1, 8, 0x80, 6, 0x302, 0x409, 255, buf);
		CHECK(r == 2 + 2 * 16 && buf[2] == 'M' && buf[14] == 'b' &&
		      buf[24] == 'm', "mouse product string (r %d)", r);
		r = ctrl(MOUSE_ADDR, 1, 8, 0x81, 6, 0x2200, 0, 255, buf);
		CHECK(r == 52 && buf[0] == 0x05 && buf[1] == 0x01 &&
		      buf[2] == 0x09 && buf[3] == 0x02 && buf[50] == 0xC0 &&
		      buf[51] == 0xC0, "mouse report desc (r %d)", r);
		/* buttons 1..3, then X, Y, Wheel relative, -127..127 */
		CHECK(buf[12] == 0x19 && buf[13] == 1 && buf[14] == 0x29 &&
		      buf[15] == 3 && buf[34] == 0x09 && buf[35] == 0x30 &&
		      buf[36] == 0x09 && buf[37] == 0x31 && buf[38] == 0x09 &&
		      buf[39] == 0x38 && buf[48] == 0x81 && buf[49] == 0x06,
		      "mouse report desc items");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x81, 6, 0x2201, 0, 255, buf);
		CHECK(r == -1, "report desc index 1 stalls");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x81, 6, 0x2200, 1, 255, buf);
		CHECK(r == -1, "report desc of interface 1 stalls");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x81, 6, 0x2300, 0, 255, buf);
		CHECK(r == -1, "no physical descriptor");
		/* HID class request before SET_CONFIGURATION */
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x03, 0, 0, 1, buf);
		CHECK(r == -1 && v(MODEL_UHCI_V_REQ_STATE) == rq0 + 1,
		      "GET_PROTOCOL unconfigured: stall + violation");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x00, 9, 1, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_dev_state(1) ==
		      MODEL_UHCI_DEV_CONFIGURED, "mouse SET_CONFIG");

		/* protocol / idle / reports */
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x03, 0, 0, 1, buf);
		CHECK(r == 1 && buf[0] == 1, "GET_PROTOCOL: report");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x21, 0x0B, 0, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hid_protocol(1, R) == 0,
		      "SET_PROTOCOL(boot)");
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x03, 0, 0, 1, buf);
		CHECK(r == 1 && buf[0] == 0, "GET_PROTOCOL: boot");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x21, 0x0B, 2, 0, 0, NULL);
		CHECK(r == -1 && model_uhci_hid_protocol(1, R) == 0,
		      "SET_PROTOCOL(2) stalls");
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x02, 0, 0, 1, buf);
		CHECK(r == 1 && buf[0] == 0, "GET_IDLE: 0");
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x02, 1, 0, 1, buf);
		CHECK(r == -1, "GET_IDLE report ID 1 stalls");
		buf[0] = 0x01;
		r = ctrl(MOUSE_ADDR, 1, 8, 0x21, 0x09, 0x200, 0, 1, buf);
		CHECK(r == -1 && hidc(1, R, MODEL_UHCI_HID_SET_REPORTS) == 0,
		      "SET_REPORT to the mouse stalls");
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x01, 0x100, 0, 8, buf);
		CHECK(r == 4 && !buf[0] && !buf[1] && !buf[2] && !buf[3],
		      "GET_REPORT(input): 4 zero bytes (r %d)", r);
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x01, 0x200, 0, 8, buf);
		CHECK(r == -1, "GET_REPORT(output) on a mouse stalls");

		/* interrupt IN: NAK with nothing queued (idle 0) */
		f = int_in(MOUSE_ADDR, 1, mt, 8, 40, &st);
		CHECK(f == 0 && (st & (TD_ACTIVE | TD_NAK)) ==
		      (TD_ACTIVE | TD_NAK), "mouse NAKs, idle 0 (0x%x)", st);
		CHECK(model_uhci_hid_report(1, R, m1, 4) == 0 &&
		      model_uhci_hid_pending(1, R) == 1, "queue m1");
		f = int_in(MOUSE_ADDR, 1, mt, 8, 5, &st);
		CHECK(f == 1 && !(st & TD_STALLED) && actlen(st) == 4 &&
		      memcmp(mem + HIDBUF, m1, 4) == 0 &&
		      mem[HIDBUF + 4] == 0xEE &&
		      hidc(1, R, MODEL_UHCI_HID_SENT) == 1 &&
		      model_uhci_hid_pending(1, R) == 0,
		      "m1 delivered, 4 bytes (f %d st 0x%x)", f, st);
		mt ^= 1;
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x01, 0x100, 0, 4, buf);
		CHECK(r == 4 && buf[0] == 0x01 && !buf[1] && !buf[2] && !buf[3],
		      "GET_REPORT: buttons kept, motion 0");

		/* idle 2 (8 ms): the current report repeats every 8 frames */
		r = ctrl(MOUSE_ADDR, 1, 8, 0x21, 0x0A, 0x0200, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hid_idle(1, R) == 2,
		      "SET_IDLE(8 ms)");
		r = ctrl(MOUSE_ADDR, 1, 8, 0xA1, 0x02, 0, 0, 1, buf);
		CHECK(r == 1 && buf[0] == 2, "GET_IDLE: 2");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x21, 0x0A, 0x0201, 0, 0, NULL);
		CHECK(r == -1, "SET_IDLE report ID 1 stalls");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x21, 0x0A, 0x0200, 0, 0, NULL);
		f = int_in(MOUSE_ADDR, 1, mt, 8, 20, &st);
		CHECK(f >= 1 && f <= 8 && actlen(st) == 4 &&
		      mem[HIDBUF] == 0x01 && !mem[HIDBUF + 1] &&
		      !mem[HIDBUF + 2] && !mem[HIDBUF + 3] &&
		      hidc(1, R, MODEL_UHCI_HID_REPEATS) == 1,
		      "idle repeat: buttons, no motion (f %d)", f);
		mt ^= 1;
		f = int_in(MOUSE_ADDR, 1, mt, 8, 20, &st);
		CHECK(f == 8 && hidc(1, R, MODEL_UHCI_HID_REPEATS) == 2,
		      "next repeat after exactly 8 frames (f %d)", f);
		mt ^= 1;
		/* a change goes out at once, and restarts the period */
		CHECK(model_uhci_hid_report(1, R, m2, 4) == 0, "queue m2");
		f = int_in(MOUSE_ADDR, 1, mt, 8, 20, &st);
		CHECK(f == 1 && memcmp(mem + HIDBUF, m2, 4) == 0 &&
		      hidc(1, R, MODEL_UHCI_HID_REPEATS) == 2,
		      "change sent at once (f %d)", f);
		mt ^= 1;
		f = int_in(MOUSE_ADDR, 1, mt, 8, 20, &st);
		CHECK(f == 8 && mem[HIDBUF] == 0x04 && !mem[HIDBUF + 1],
		      "repeat 8 frames after the change (f %d)", f);
		mt ^= 1;
		r = ctrl(MOUSE_ADDR, 1, 8, 0x21, 0x0A, 0, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hid_idle(1, R) == 0, "SET_IDLE(0)");
		f = int_in(MOUSE_ADDR, 1, mt, 8, 40, &st);
		CHECK(f == 0 && (st & TD_NAK) &&
		      hidc(1, R, MODEL_UHCI_HID_REPEATS) == 3,
		      "idle 0: only on change (f %d)", f);

		/* forced STALL, CLEAR_FEATURE(HALT) recovery */
		CHECK(model_uhci_hid_stall(1, R) == 0 &&
		      model_uhci_hid_halted(1, R) == 1, "force stall");
		CHECK(model_uhci_hid_report(1, R, m1, 4) == 0, "queue m1");
		wr16(USBSTS, 0x3f);
		f = int_in(MOUSE_ADDR, 1, mt, 8, 5, &st);
		CHECK(f == 1 && (st & TD_STALLED) && !(st & TD_CRCTO) &&
		      (rd16(USBSTS) & STS_ERR), "interrupt IN stalls (0x%x)",
		      st);
		f = int_in(MOUSE_ADDR, 1, mt, 8, 5, &st);
		CHECK(f == 1 && (st & TD_STALLED), "still halted");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x82, 0, 0, 0x81, 2, buf);
		CHECK(r == 2 && buf[0] == 1, "GET_STATUS(ep 0x81): halted");
		CHECK(model_uhci_hid_pending(1, R) == 1, "report kept");
		r = ctrl(MOUSE_ADDR, 1, 8, 0x02, 1, 0, 0x81, 0, NULL);
		CHECK(r == 0 && model_uhci_hid_halted(1, R) == 0 &&
		      hidc(1, R, MODEL_UHCI_HID_CLEAR_HALTS) == 1 &&
		      hidc(1, R, MODEL_UHCI_HID_FORCED_STALLS) == 1,
		      "CLEAR_FEATURE(HALT)");
		mt = 0;		/* the halt clear resets the toggle */
		f = int_in(MOUSE_ADDR, 1, mt, 8, 5, &st);
		CHECK(f == 1 && actlen(st) == 4 &&
		      memcmp(mem + HIDBUF, m1, 4) == 0,
		      "report after recovery, DATA0 (st 0x%x)", st);
		mt ^= 1;
		wr16(USBSTS, 0x3f);

		/* remote wakeup on a suspended port */
		r = ctrl(MOUSE_ADDR, 1, 8, 0x00, 3, 1, 0, 0, NULL);
		CHECK(r == 0, "mouse SET_FEATURE remote wakeup");
		wr16(PORTSC(1), PS_PED | PS_SUSP);
		CHECK(model_uhci_hid_report(1, R, m2, 4) == 0 &&
		      (rd16(PORTSC(1)) & PS_RD), "mouse wakes the port");
		wr16(PORTSC(1), PS_PED);

		/* bus reset: report protocol, idle 0, queue dropped */
		r = ctrl(MOUSE_ADDR, 1, 8, 0x21, 0x0A, 0x1000, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hid_pending(1, R) == 1 &&
		      model_uhci_hid_idle(1, R) == 16, "before reset");
		port_reset(1, 50);
		CHECK(model_uhci_hid_protocol(1, R) == 1 &&
		      model_uhci_hid_idle(1, R) == 0 &&
		      model_uhci_hid_pending(1, R) == 0 &&
		      model_uhci_dev_state(1) == MODEL_UHCI_DEV_DEFAULT,
		      "mouse after bus reset");
		CHECK(model_uhci_violations() == v0 + 1,
		      "mouse: only the deliberate violation (%lu)",
		      model_uhci_violations() - v0);

		/* --- HID: boot keyboard (FS) on root port 1 ------------------- */
		CHECK(model_uhci_hid_attach(0, R, MODEL_UHCI_HID_KBD, 0) == 0,
		      "plug FS keyboard");
		port_reset(0, 50);
		r = ctrl(0, 0, 8, 0x00, 5, KBD2_ADDR, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_dev_addr(0) == KBD2_ADDR,
		      "kbd SET_ADDRESS");
		r = ctrl(KBD2_ADDR, 0, 8, 0x81, 6, 0x2100, 0, 9, buf);
		CHECK(r == 9 && buf[1] == 0x21 && buf[6] == 0x22 && buf[7] == 63,
		      "kbd GET_DESCRIPTOR(HID) (r %d)", r);
		r = ctrl(KBD2_ADDR, 0, 8, 0x00, 9, 1, 0, 0, NULL);
		CHECK(r == 0, "kbd SET_CONFIG");
		r = ctrl(KBD2_ADDR, 0, 8, 0xA1, 0x02, 0, 0, 1, buf);
		CHECK(r == 1 && buf[0] == 125 &&
		      model_uhci_hid_idle(0, R) == 125, "kbd idle 500 ms");
		/* default idle: an empty report repeats every 500 ms */
		f = int_in(KBD2_ADDR, 0, 0, 8, 600, &st);
		CHECK(f > 400 && f <= 500 && actlen(st) == 8 &&
		      memcmp(mem + HIDBUF, z8, 8) == 0 &&
		      hidc(0, R, MODEL_UHCI_HID_REPEATS) == 1,
		      "kbd idle repeat of the empty report (f %d)", f);
		f = int_in(KBD2_ADDR, 0, 1, 8, 600, &st);
		CHECK(f == 500, "next one 500 frames later (f %d)", f);
		r = ctrl(KBD2_ADDR, 0, 8, 0x21, 0x0A, 0, 0, 0, NULL);
		r |= ctrl(KBD2_ADDR, 0, 8, 0x21, 0x0B, 0, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hid_idle(0, R) == 0 &&
		      model_uhci_hid_protocol(0, R) == 0,
		      "kbd SET_IDLE(0), SET_PROTOCOL(boot)");
		f = int_in(KBD2_ADDR, 0, 0, 8, 30, &st);
		CHECK(f == 0 && (st & TD_NAK), "kbd NAKs");
		CHECK(model_uhci_hid_report(0, R, k1, 4) == -1 &&
		      model_uhci_hid_report(0, R, k1, 8) == 0, "queue k1");
		f = int_in(KBD2_ADDR, 0, 0, 8, 5, &st);
		CHECK(f == 1 && actlen(st) == 8 &&
		      memcmp(mem + HIDBUF, k1, 8) == 0, "k1 delivered");
		/* LEDs */
		CHECK(model_uhci_hid_leds(0, R) == 0, "LEDs 0");
		buf[0] = 0x05;
		r = ctrl(KBD2_ADDR, 0, 8, 0x21, 0x09, 0x200, 0, 1, buf);
		CHECK(r == 1 && model_uhci_hid_leds(0, R) == 5 &&
		      model_uhci_kbd_leds(0) == 5 &&
		      hidc(0, R, MODEL_UHCI_HID_SET_REPORTS) == 1,
		      "SET_REPORT(output) LEDs Num|Scroll");
		buf[0] = 0x02;
		r = ctrl(KBD2_ADDR, 0, 8, 0x21, 0x09, 0x201, 0, 1, buf);
		CHECK(r == -1 && model_uhci_hid_leds(0, R) == 5,
		      "SET_REPORT report ID 1 stalls");
		r = ctrl(KBD2_ADDR, 0, 8, 0x21, 0x09, 0x100, 0, 1, buf);
		CHECK(r == -1, "SET_REPORT(input) stalls");
		r = ctrl(KBD2_ADDR, 0, 8, 0xA1, 0x01, 0x200, 0, 1, buf);
		CHECK(r == 1 && buf[0] == 5, "GET_REPORT(output)");
		r = ctrl(KBD2_ADDR, 0, 8, 0xA1, 0x01, 0x100, 0, 8, buf);
		CHECK(r == 8 && memcmp(buf, k1, 8) == 0, "GET_REPORT(input)");
		CHECK(model_uhci_hid_stall(0, R) == 0, "kbd force stall");
		f = int_in(KBD2_ADDR, 0, 1, 8, 5, &st);
		CHECK(f == 1 && (st & TD_STALLED), "kbd stalls");
		r = ctrl(KBD2_ADDR, 0, 8, 0x02, 1, 0, 0x81, 0, NULL);
		CHECK(r == 0 && !model_uhci_hid_halted(0, R), "kbd unhalted");
		CHECK(model_uhci_violations() == v0 + 1,
		      "kbd: no violations (%lu)",
		      model_uhci_violations() - v0);
		CHECK(model_uhci_hid_detach(0, R) == 0 &&
		      model_uhci_hid_leds(0, R) == -1, "unplug kbd");
		wr16(PORTSC(0), PS_CSC | PS_PEDC);
		wr16(USBSTS, 0x3f);

		/* --- HID: a mouse behind the hub ------------------------------ */
		CHECK(model_uhci_attach_hub(0) == 0, "hub again");
		CHECK(model_uhci_hid_attach(0, 1, MODEL_UHCI_HID_MOUSE, 0) == 0,
		      "mouse on hub port 2");
		CHECK(model_uhci_hid_report(0, 1, m1, 4) == 0, "queue m1");
		port_reset(0, 50);
		r = ctrl(0, 0, 64, 0x00, 5, HUB_ADDR, 0, 0, NULL);
		r |= ctrl(HUB_ADDR, 0, 64, 0x00, 9, 1, 0, 0, NULL);
		r |= hub_port_feature(1, PORT_POWER, 2);
		CHECK(r == 0, "hub up");
		ticks(60);
		r = hub_port_feature(1, PORT_RESET, 2);
		ticks(20);
		CHECK(r == 0 && (hub_port_status(2) & 0x0303) == 0x0103,
		      "hub port 2 enabled FS (0x%lx)", hub_port_status(2));
		CHECK(model_uhci_hid_pending(0, 1) == 0,
		      "hub port reset dropped the queue");
		r = ctrl(0, 0, 8, 0x00, 5, HMOUSE_ADDR, 0, 0, NULL);
		r |= ctrl(HMOUSE_ADDR, 0, 8, 0x00, 9, 1, 0, 0, NULL);
		r |= ctrl(HMOUSE_ADDR, 0, 8, 0x21, 0x0B, 0, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_hid_protocol(0, 1) == 0 &&
		      model_uhci_hub_dev_state(0, 1) ==
		      MODEL_UHCI_DEV_CONFIGURED, "hub mouse configured, boot");
		CHECK(model_uhci_hid_report(0, 1, m2, 4) == 0, "queue m2");
		f = int_in(HMOUSE_ADDR, 0, 0, 8, 5, &st);
		CHECK(f == 1 && memcmp(mem + HIDBUF, m2, 4) == 0,
		      "report through the hub (f %d)", f);
		CHECK(model_uhci_hid_stall(0, 1) == 0, "hub mouse stall");
		f = int_in(HMOUSE_ADDR, 0, 1, 8, 5, &st);
		CHECK(f == 1 && (st & TD_STALLED), "hub mouse stalls");
		r = ctrl(HMOUSE_ADDR, 0, 8, 0x02, 1, 0, 0x81, 0, NULL);
		CHECK(r == 0 && !model_uhci_hid_halted(0, 1),
		      "hub mouse unhalted");
		CHECK(model_uhci_hid_detach(0, 1) == 0 &&
		      model_uhci_hid_kind(0, 1) == -1 &&
		      (model_uhci_hub_port_status(0, 1) & 0x10000L),
		      "unplug hub mouse: C_CONNECTION");
		CHECK(model_uhci_violations() == v0 + 1,
		      "HID: no violations beyond the deliberate (%lu)",
		      model_uhci_violations() - v0);
		model_uhci_detach(0);
		model_uhci_hid_detach(1, R);
		wr16(USBSTS, 0x3f);
	}

	/* --- UVC camera (full speed) on root port 1 ----------------------- */
	{
		static const unsigned fsw[4] = { 128, 256, 512, 1023 };
		model_uvc_params_t cp;
		model_uvc_t *cam = NULL;
		unsigned long v0, ib0;
		unsigned k, nalt;
		int alt = -1;

		wr16(USBSTS, 0x3f);
		schedule_init();
		model_uhci_io_write(FLBASE, 4, bus(FL));
		wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);
		v0 = model_uhci_violations();
		CHECK(model_uhci_attach_uvc(0) == 0 &&
		      (cam = model_uhci_uvc(0)) != NULL &&
		      model_uvc_high_speed(cam) == 0 &&
		      model_uhci_attach_uvc(0) == -1 &&
		      model_uhci_uvc(1) == NULL, "FS camera on port 1");
		port_reset(0, 50);
		r = ctrl(0, 0, 64, 0x80, 6, 0x0100, 0, 18, buf);
		CHECK(r == 18 && buf[4] == 0xEF && buf[8] == 0xF2 &&
		      buf[10] == 0x71, "camera device descriptor (%d)", r);
		r = ctrl(0, 0, 64, 0x00, 5, UVC_ADDR, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_dev_addr(0) == UVC_ADDR,
		      "camera SET_ADDRESS");
		r = uvc(0x80, 6, 0x0200, 0, 1024, buf);
		/* walk it: the alt settings of interface 1 */
		nalt = 0;
		for (k = 0; r > 0 && k + 2 <= (unsigned)r && buf[k] >= 2;
		     k += buf[k]) {
			if (buf[k + 1] == 4 && buf[k + 2] == 1)
				alt = buf[k + 3];
			if (buf[k + 1] == 5 && alt > 0 && nalt < 4 &&
			    buf[k + 2] == 0x81 && buf[k + 3] == 5 &&
			    (unsigned)(buf[k + 4] | buf[k + 5] << 8) ==
			    fsw[alt - 1])
				nalt++;
		}
		CHECK(r == 405 && nalt == 4, "FS config: 4 alts (%d, %u)", r,
		      nalt);
		r = uvc(0x00, 9, 1, 0, 0, NULL);
		CHECK(r == 0 && model_uvc_state(cam) ==
		      MODEL_UVC_DEV_CONFIGURED, "camera configured");
		buf[0] = 30;
		buf[1] = 0;
		r = uvc(0x21, UVC_SET_CUR, 0x0200, PU_WI, 2, buf);
		CHECK(r == 2 && model_uvc_brightness(cam) == 30,
		      "brightness 30");
		r = uvc(0xA1, UVC_GET_CUR, 0x0200, PU_WI, 2, buf);
		CHECK(r == 2 && buf[0] == 30, "brightness read back");
		buf[0] = 96;
		r = uvc(0x21, UVC_SET_CUR, 0x0300, PU_WI, 2, buf);
		CHECK(r == -1 && model_uvc_contrast(cam) == 32 &&
		      model_uvc_error_code(cam) == 4,
		      "contrast 96: STALL, out of range");
		/* 160x120 YUY2: dwMaxPayloadTransferSize 512 at FS */
		mkprobe(buf, 1, 3, 333333);
		r = uvc(0x21, UVC_SET_CUR, 0x0100, MODEL_UVC_IF_VS, 26, buf);
		r = uvc(0xA1, UVC_GET_CUR, 0x0100, MODEL_UVC_IF_VS, 26, buf);
		CHECK(r == 26 && g32(buf + 18) == 38400 &&
		      g32(buf + 22) == 512, "FS probe: 38400, 512");
		mkprobe(buf, 1, 3, 333333);
		r = uvc(0x21, UVC_SET_CUR, 0x0200, MODEL_UVC_IF_VS, 26, buf);
		r |= uvc(0x01, 11, 3, MODEL_UVC_IF_VS, 0, NULL) << 8;
		CHECK(r == 26 && model_uvc_stream_payload(cam) == 512,
		      "COMMIT, alt 3 (512)");
		CHECK(model_uvc_fault_drop(cam, 1) == 0 &&
		      model_uvc_fault_err(cam, 2) == 0, "faults armed");
		/* the host is slower than 30 fps here: frames back to back */
		wr16(USBSTS, 0x3f);
		ib0 = model_uhci_isoc_bytes();
		r_begin(1, 3, 333333);
		iso_run(4 * 77 + 5, 1023);
		CHECK(R.good == 2 && R.bad == 2 && R.seq_bad == 0 &&
		      R.badhdr == 0 && R.crc == 1 && R.zlps == 0,
		      "YUY2 160x120: 2 good, 2 faulted (good %u bad %u seq %u "
		      "hdr %u crc %u zlp %u)", R.good, R.bad, R.seq_bad,
		      R.badhdr, R.crc, R.zlps);
		CHECK(R.bad == 2 && R.badf[0].n == 1 &&
		      R.badf[0].len == 38400 - 500 && R.badf[1].n == 2 &&
		      R.badf[1].err && R.badf[1].same,
		      "frame 1 short by one payload, frame 2 ERR");
		CHECK(R.first[1] - R.first[0] == 77 &&
		      R.first[2] - R.first[0] == 154 &&
		      R.first[3] - R.first[0] == 231,
		      "slow host: frames back to back (%ld %ld %ld)",
		      R.first[1] - R.first[0], R.first[2] - R.first[0],
		      R.first[3] - R.first[0]);
		CHECK((rd16(USBSTS) & (STS_USBINT | STS_ERR)) ==
		      (STS_USBINT | STS_ERR), "IOC -> USBINT, CRC -> ERROR INT");
		CHECK(model_uhci_isoc_bytes() - ib0 ==
		      model_uvc_count(cam, MODEL_UVC_C_DATA_BYTES) +
		      12 * model_uvc_count(cam, MODEL_UVC_C_PAYLOADS),
		      "isoc bytes counted");
		/* MJPEG 320x240 at 15 fps, alt 4 (1023): the host keeps up */
		r = uvc(0x01, 11, 0, MODEL_UVC_IF_VS, 0, NULL);
		mkprobe(buf, 2, 2, 666666);
		r |= uvc(0x21, UVC_SET_CUR, 0x0200, MODEL_UVC_IF_VS, 26, buf) - 26;
		r |= uvc(0x01, 11, 4, MODEL_UVC_IF_VS, 0, NULL);
		CHECK(r == 0 && model_uvc_commit(cam, &cp) == 0 &&
		      cp.max_payload == 1023 && cp.interval == 666666 &&
		      model_uvc_stream_payload(cam) == 1023 &&
		      model_uvc_alt(cam) == 4, "MJPEG 320x240, alt 4");
		r_begin(2, 2, 666666);
		iso_run(210, 1023);
		CHECK(R.good == 4 && R.bad == 0 && R.seq_bad == 0 &&
		      R.alt_bad == 0 && R.zlps > 50 && R.hdrs > 50,
		      "MJPEG: 4 frames, idle alternates (good %u bad %u zlp %u "
		      "hdr %u)", R.good, R.bad, R.zlps, R.hdrs);
		CHECK(R.first[1] - R.first[0] == 67 &&
		      R.first[2] - R.first[0] == 134 &&
		      R.first[3] - R.first[0] == 200,
		      "pacing: frame n at ceil(n * 66.67) ms (%ld %ld %ld)",
		      R.first[1] - R.first[0], R.first[2] - R.first[0],
		      R.first[3] - R.first[0]);
		CHECK(model_uhci_violations() == v0 &&
		      model_uvc_violations(cam) == 0, "streaming clean");
		/* babble: MaxLen below the payload */
		for (k = 0; k < 80 && !R.babble; k++)
			iso_run(1, 100);
		CHECK(R.babble == 1, "payload > MaxLen: babble");
		/* isoc TD to endpoint 2: no such isochronous endpoint */
		mktd(ISO_TD, bus(qh(QH_INT)) | LP_Q, TD_ACTIVE | TD_IOS,
		     tok(PID_IN, UVC_ADDR, 2, 0, 1023), bus(ISOBUF));
		w32(FL + 4u * (rd16(FRNUM) & 0x3ffu), bus(td(ISO_TD)));
		ticks(1);
		schedule_init();
		CHECK(v(MODEL_UHCI_V_ISO) == 1 &&
		      (r32(td(ISO_TD) + 4) & (TD_ACTIVE | TD_CRCTO)) == TD_CRCTO,
		      "isoc TD to ep 2: violation iso, CRC/timeout");
		/* two 1023-byte isoc TDs in one frame: over 90 % */
		mktd(ISO_TD2, bus(qh(QH_INT)) | LP_Q, TD_ACTIVE | TD_IOS,
		     tok(PID_IN, 99, 1, 0, 1023), bus(ISOBUF2));
		mktd(ISO_TD, bus(td(ISO_TD2)), TD_ACTIVE | TD_IOS,
		     tok(PID_IN, UVC_ADDR, 1, 0, 1023), bus(ISOBUF));
		w32(FL + 4u * (rd16(FRNUM) & 0x3ffu), bus(td(ISO_TD)));
		ticks(1);
		schedule_init();
		CHECK(v(MODEL_UHCI_V_FRAME_BUDGET) == 1 &&
		      !(r32(td(ISO_TD2) + 4) & TD_ACTIVE), "frame budget");
		/* isoc TDs while alt 0: the endpoint is gone */
		r = uvc(0x01, 11, 0, MODEL_UVC_IF_VS, 0, NULL);
		mktd(ISO_TD, bus(qh(QH_INT)) | LP_Q, TD_ACTIVE | TD_IOS,
		     tok(PID_IN, UVC_ADDR, 1, 0, 1023), bus(ISOBUF));
		w32(FL + 4u * (rd16(FRNUM) & 0x3ffu), bus(td(ISO_TD)));
		ticks(1);
		schedule_init();
		CHECK(r == 0 && v(MODEL_UHCI_V_ISO) == 2 &&
		      !model_uvc_streaming(cam), "alt 0: violation iso");
		model_uvc_dump(cam, stdout);
		model_uhci_detach(0);
		CHECK(model_uhci_uvc(0) == NULL &&
		      model_uvc_current() == NULL, "camera unplugged, freed");
		wr16(PORTSC(0), PS_CSC | PS_PEDC);
		free(R.buf);
		free(R.ref);
		R.buf = R.ref = NULL;
	}

	/* --- Bluetooth HCI controller (USB transport) on root port 2 ------ */
	{
		/* Core spec USB transport: class E0/01/01; 0b05:b700 */
		static const uint8_t exp_dev[18] = {
			0x12, 0x01, 0x00, 0x02, 0xE0, 0x01, 0x01, 0x40,
			0x05, 0x0B, 0x00, 0xB7, 0x00, 0x01, 0x01, 0x02,
			0x00, 0x01
		};
		static const uint8_t exp_cfg[195] = {
			/* configuration: 195 bytes, 3 interfaces */
			0x09, 0x02, 0xC3, 0x00, 0x03, 0x01, 0x00, 0xA0, 0x32,
			/* interface 0 alt 0: E0/01/01, 3 endpoints */
			0x09, 0x04, 0x00, 0x00, 0x03, 0xE0, 0x01, 0x01, 0x00,
			0x07, 0x05, 0x81, 0x03, 0x10, 0x00, 0x01,  /* int IN */
			0x07, 0x05, 0x82, 0x02, 0x40, 0x00, 0x00,  /* bulk IN */
			0x07, 0x05, 0x02, 0x02, 0x40, 0x00, 0x00,  /* bulk OUT */
			/* interface 1 alt 0..5: isochronous 0x83 / 0x03 */
			0x09, 0x04, 0x01, 0x00, 0x02, 0xE0, 0x01, 0x01, 0x00,
			0x07, 0x05, 0x83, 0x01, 0x00, 0x00, 0x01,
			0x07, 0x05, 0x03, 0x01, 0x00, 0x00, 0x01,
			0x09, 0x04, 0x01, 0x01, 0x02, 0xE0, 0x01, 0x01, 0x00,
			0x07, 0x05, 0x83, 0x01, 0x09, 0x00, 0x01,
			0x07, 0x05, 0x03, 0x01, 0x09, 0x00, 0x01,
			0x09, 0x04, 0x01, 0x02, 0x02, 0xE0, 0x01, 0x01, 0x00,
			0x07, 0x05, 0x83, 0x01, 0x11, 0x00, 0x01,
			0x07, 0x05, 0x03, 0x01, 0x11, 0x00, 0x01,
			0x09, 0x04, 0x01, 0x03, 0x02, 0xE0, 0x01, 0x01, 0x00,
			0x07, 0x05, 0x83, 0x01, 0x19, 0x00, 0x01,
			0x07, 0x05, 0x03, 0x01, 0x19, 0x00, 0x01,
			0x09, 0x04, 0x01, 0x04, 0x02, 0xE0, 0x01, 0x01, 0x00,
			0x07, 0x05, 0x83, 0x01, 0x21, 0x00, 0x01,
			0x07, 0x05, 0x03, 0x01, 0x21, 0x00, 0x01,
			0x09, 0x04, 0x01, 0x05, 0x02, 0xE0, 0x01, 0x01, 0x00,
			0x07, 0x05, 0x83, 0x01, 0x31, 0x00, 0x01,
			0x07, 0x05, 0x03, 0x01, 0x31, 0x00, 0x01,
			/* interface 2: DFU FE/01/01, no endpoints */
			0x09, 0x04, 0x02, 0x00, 0x00, 0xFE, 0x01, 0x01, 0x00,
			/* DFU 1.1 functional: attrs 7, 5000 ms, 64, 1.10 */
			0x09, 0x21, 0x07, 0x88, 0x13, 0x40, 0x00, 0x10, 0x01
		};
		/* HCI events, Vol 2 (4.x+: Vol 4) Part E 7.7.14 / 7.7.15 */
		static const uint8_t ev_reset[6] = {
			0x0E, 0x04, 0x01, 0x03, 0x0C, 0x00
		};
		static const uint8_t ev_bdaddr[12] = {
			0x0E, 0x0A, 0x01, 0x09, 0x10, 0x00,
			0x66, 0x55, 0x44, 0x33, 0x22, 0x11
		};
		static const uint8_t ev_version[14] = {
			0x0E, 0x0C, 0x01, 0x01, 0x10, 0x00,
			0x03, 0xA5, 0x01, 0x03, 0x0F, 0x00, 0x0E, 0x42
		};
		static const uint8_t ev_bufsize[13] = {
			0x0E, 0x0B, 0x01, 0x05, 0x10, 0x00,
			0xFD, 0x03, 0x40, 0x08, 0x00, 0x08, 0x00
		};
		static const uint8_t ev_unknown_cs[6] = {
			0x0F, 0x04, 0x01, 0x01, 0x01, 0xFC
		};
		static const uint8_t ev_unknown_cc[6] = {
			0x0E, 0x04, 0x01, 0x7F, 0x0C, 0x01
		};
		static const uint8_t ev_badlen[6] = {
			0x0E, 0x04, 0x01, 0x09, 0x10, 0x12
		};
		static const uint8_t ev_badreset[6] = {
			0x0E, 0x04, 0x01, 0x03, 0x0C, 0x12
		};
		static const uint8_t ev_nocp[7] = {
			0x13, 0x05, 0x01, 0x42, 0x00, 0x01, 0x00
		};
		static const uint8_t ev_powerup[5] = {
			0x0E, 0x03, 0x01, 0x00, 0x00
		};
		static const uint8_t addr2[6] = {
			0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6
		};
		uint8_t ev[512], c[300], e[64], acl[1100], rd[1200];
		unsigned long v0, w0, i0;
		int R = MODEL_UHCI_ROOT, np = 0, n, k;

		v0 = model_uhci_violations();
		wr16(USBSTS, 0x3f);
		wr16(USBCMD, CMD_RS | CMD_CF | CMD_MAXP);
		CHECK(model_uhci_bt_attach(1, 0) == -1, "bt: no hub on port 2");
		CHECK(model_uhci_bt_attach(1, R) == 0, "bt attach");
		CHECK(model_uhci_bt_attach(1, R) == -1 &&
		      model_uhci_hid_attach(1, R, MODEL_UHCI_HID_KBD, 0) == -1,
		      "bt: port occupied");
		CHECK(model_uhci_hid_kind(1, R) == -1 &&
		      model_uhci_bt_alt(0, R, 0) == -1 &&
		      model_uhci_bt_alt(1, R, 3) == -1 &&
		      model_uhci_bt_alt(1, R, 1) == 0 &&
		      model_uhci_bt_credits(1, R) == 1 &&
		      model_uhci_bt_last_cmd(1, R, c, 8) == -1 &&
		      model_uhci_bt_pending_events(1, R) == 0 &&
		      model_uhci_bt_pending_acl(1, R) == 0,
		      "bt power-on state");
		CHECK(rd16(PORTSC(1)) & PS_CSC, "bt connect change");
		wr16(PORTSC(1), PS_CSC | PS_PEDC);
		port_reset(1, 50);
		CHECK(rd16(PORTSC(1)) == (0x80 | PS_CCS | PS_PED | PS_DP),
		      "bt port enabled FS 0x%x", rd16(PORTSC(1)));

		/* enumeration, descriptors byte for byte */
		r = ctrl(0, 0, 8, 0x80, 6, 0x100, 0, 8, buf);
		CHECK(r == 8 && buf[4] == 0xE0 && buf[7] == 64,
		      "bt dev desc 8 (r %d)", r);
		r = ctrl(0, 0, 64, 0x00, 5, BT_ADDR, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_dev_addr(1) == BT_ADDR,
		      "bt SET_ADDRESS");
		r = ctrl(BT_ADDR, 0, 64, 0x80, 6, 0x100, 0, 18, buf);
		CHECK(r == 18 && memcmp(buf, exp_dev, 18) == 0,
		      "bt device descriptor (r %d)", r);
		r = ctrl(BT_ADDR, 0, 64, 0x80, 6, 0x200, 0, 9, buf);
		CHECK(r == 9 && memcmp(buf, exp_cfg, 9) == 0,
		      "bt config descriptor, 9 bytes (r %d)", r);
		r = ctrl(BT_ADDR, 0, 64, 0x80, 6, 0x200, 0, 255, buf);
		CHECK(r == 195 && memcmp(buf, exp_cfg, 195) == 0,
		      "bt full configuration, 195 bytes (r %d)", r);
		for (i = 0, k = 0; r == 195 && i < 195; i += buf[i], k++)
			if (buf[i] < 2)
				break;
		CHECK(i == 195 && k == 1 + 4 + 18 + 2,
		      "descriptor chain walks to the end (%d, %d)", i, k);
		r = ctrl(BT_ADDR, 0, 64, 0x80, 6, 0x302, 0x409, 255, buf);
		CHECK(r == 2 + 2 * 23 && buf[2] == 'M' && buf[14] == 'B',
		      "bt product string (r %d)", r);
		r = ctrl(BT_ADDR, 0, 64, 0x80, 6, 0x600, 0, 10, buf);
		CHECK(r == -1, "bt: no device qualifier (full speed only)");

		/* an HCI command before SET_CONFIGURATION */
		w0 = v(MODEL_UHCI_V_REQ_STATE);
		c[0] = 0x03; c[1] = 0x0C; c[2] = 0;
		r = bt_send(c, 3);
		CHECK(r == -1 && v(MODEL_UHCI_V_REQ_STATE) == w0 + 1 &&
		      btc(MODEL_UHCI_BT_COMMANDS) == 0,
		      "HCI command unconfigured: stall + violation");
		r = ctrl(BT_ADDR, 0, 64, 0x00, 9, 1, 0, 0, NULL);
		CHECK(r == 0 && model_uhci_dev_state(1) ==
		      MODEL_UHCI_DEV_CONFIGURED, "bt SET_CONFIG");

		/* alternate settings of interface 1 */
		r = ctrl(BT_ADDR, 0, 64, 0x81, 10, 0, 1, 1, buf);
		CHECK(r == 1 && buf[0] == 0, "GET_INTERFACE(1) = 0");
		r = ctrl(BT_ADDR, 0, 64, 0x01, 11, 3, 1, 0, NULL);
		CHECK(r == 0 && model_uhci_bt_alt(1, R, 1) == 3,
		      "SET_INTERFACE(1, 3)");
		r = ctrl(BT_ADDR, 0, 64, 0x81, 10, 0, 1, 1, buf);
		CHECK(r == 1 && buf[0] == 3, "GET_INTERFACE(1) = 3");
		r = ctrl(BT_ADDR, 0, 64, 0x01, 11, 6, 1, 0, NULL);
		CHECK(r == -1 && model_uhci_bt_alt(1, R, 1) == 3,
		      "SET_INTERFACE(1, 6) stalls");
		r = ctrl(BT_ADDR, 0, 64, 0x01, 11, 1, 0, 0, NULL);
		CHECK(r == -1, "SET_INTERFACE(0, 1) stalls");
		r = ctrl(BT_ADDR, 0, 64, 0x01, 11, 0, 2, 0, NULL);
		CHECK(r == 0, "SET_INTERFACE(2, 0)");
		r = ctrl(BT_ADDR, 0, 64, 0x81, 10, 0, 3, 1, buf);
		CHECK(r == -1, "GET_INTERFACE(3) stalls");
		r = ctrl(BT_ADDR, 0, 64, 0x81, 0, 0, 2, 2, buf);
		CHECK(r == 2, "GET_STATUS(interface 2)");
		r = ctrl(BT_ADDR, 0, 64, 0xA1, 3, 0, 2, 6, buf);
		CHECK(r == -1, "DFU class request stalls");
		/* isochronous TD to 0x03 in alt 3: taken, no violation */
		i0 = model_uhci_isoc_tds();
		w0 = v(MODEL_UHCI_V_ISO);
		mktd(4001, bus(qh(QH_INT)) | LP_Q, TD_ACTIVE | TD_IOS,
		     tok(PID_OUT, BT_ADDR, 3, 0, 25), bus(IBUF));
		w32(FL + 4u * (rd16(FRNUM) & 0x3ffu), bus(td(4001)));
		ticks(1);
		CHECK(model_uhci_isoc_tds() == i0 + 1 &&
		      v(MODEL_UHCI_V_ISO) == w0, "SCO isoc TD, no violation");
		schedule_init();
		/* a non-isochronous TD to the isochronous endpoint */
		w0 = v(MODEL_UHCI_V_NO_EP);
		mktd(INT_TD, LP_T, TD_ACTIVE | (1u << 27),
		     tok(PID_IN, BT_ADDR, 3, 0, 25), bus(HIDBUF));
		w32(qh(QH_INT) + 4, bus(td(INT_TD)));
		ticks(2);
		w32(qh(QH_INT) + 4, LP_T);
		CHECK(v(MODEL_UHCI_V_NO_EP) == w0 + 1 &&
		      (r32(td(INT_TD) + 4) & TD_CRCTO),
		      "interrupt-style IN to 0x83: no answer, violation");
		r = ctrl(BT_ADDR, 0, 64, 0x01, 11, 0, 1, 0, NULL);
		CHECK(r == 0 && model_uhci_bt_alt(1, R, 1) == 0,
		      "SET_INTERFACE(1, 0)");
		wr16(USBSTS, 0x3f);

		/* no power-up event by default: the interrupt IN NAKs */
		bt_et = bt_ti = bt_to = 0;
		CHECK(bt_int_pkt(ev, 20) == -1, "event pipe NAKs when idle");

		/* HCI_Reset */
		c[0] = 0x03; c[1] = 0x0C; c[2] = 0;
		r = bt_send(c, 3);
		CHECK(r == 3 && model_uhci_bt_credits(1, R) == 0 &&
		      model_uhci_bt_pending_events(1, R) == 1,
		      "HCI_Reset sent, credit used (r %d)", r);
		n = bt_evt(ev, &np);
		CHECK(n == 6 && np == 1 && memcmp(ev, ev_reset, 6) == 0,
		      "HCI_Reset: Command Complete (n %d)", n);
		CHECK(model_uhci_bt_credits(1, R) == 1 &&
		      btc(MODEL_UHCI_BT_RESETS) == 1 &&
		      btc(MODEL_UHCI_BT_EVENTS) == 1 &&
		      btc(MODEL_UHCI_BT_COMMANDS) == 1, "credit back on delivery");
		CHECK(model_uhci_bt_last_cmd(1, R, buf, 16) == 3 &&
		      memcmp(buf, c, 3) == 0, "last command recorded");

		/* Read_BD_ADDR, default and changed address */
		n = bt_cmd0(0x1009, ev, &np);
		CHECK(n == 12 && np == 1 && memcmp(ev, ev_bdaddr, 12) == 0,
		      "Read_BD_ADDR (n %d)", n);
		CHECK(model_uhci_bt_set_bdaddr(1, R, addr2) == 0, "set bdaddr");
		n = bt_cmd0(0x1009, ev, &np);
		CHECK(n == 12 && memcmp(ev, ev_bdaddr, 6) == 0 &&
		      memcmp(ev + 6, addr2, 6) == 0, "Read_BD_ADDR changed");

		/* Read_Local_Version_Information */
		n = bt_cmd0(0x1001, ev, &np);
		CHECK(n == 14 && np == 1 && memcmp(ev, ev_version, 14) == 0,
		      "Read_Local_Version_Information (n %d)", n);
		CHECK(ev[6] == MODEL_UHCI_BT_HCI_VERSION &&
		      (ev[7] | ev[8] << 8) == MODEL_UHCI_BT_HCI_REVISION &&
		      ev[9] == MODEL_UHCI_BT_LMP_VERSION &&
		      (ev[10] | ev[11] << 8) == MODEL_UHCI_BT_MANUFACTURER &&
		      (ev[12] | ev[13] << 8) == MODEL_UHCI_BT_LMP_SUBVERSION,
		      "version = the header's values");

		/* Read_Buffer_Size */
		n = bt_cmd0(0x1005, ev, &np);
		CHECK(n == 13 && np == 1 && memcmp(ev, ev_bufsize, 13) == 0,
		      "Read_Buffer_Size (n %d)", n);

		/* Read_Local_Name: 254-byte event in 16 packets */
		n = bt_cmd0(0x0C14, ev, &np);
		CHECK(n == 254 && np == 16 && ev[0] == 0x0E && ev[1] == 252 &&
		      ev[2] == 1 && ev[3] == 0x14 && ev[4] == 0x0C &&
		      ev[5] == 0 && memcmp(ev + 6, "UX UHCI model BT", 16) == 0 &&
		      ev[22] == 0 && ev[253] == 0,
		      "Read_Local_Name (n %d pkts %d)", n, np);

		/* unknown opcodes */
		c[0] = 0x01; c[1] = 0xFC; c[2] = 2; c[3] = 0xAA; c[4] = 0xBB;
		r = bt_send(c, 5);
		n = bt_evt(ev, &np);
		CHECK(r == 5 && n == 6 && memcmp(ev, ev_unknown_cs, 6) == 0 &&
		      btc(MODEL_UHCI_BT_UNKNOWN) == 1,
		      "unknown opcode: Command Status 0x01 (n %d)", n);
		model_uhci_bt_set_unknown_cc(1, R, 1);
		n = bt_cmd0(0x0C7F, ev, &np);
		CHECK(n == 6 && memcmp(ev, ev_unknown_cc, 6) == 0 &&
		      btc(MODEL_UHCI_BT_UNKNOWN) == 2,
		      "unknown opcode: Command Complete variant (n %d)", n);
		model_uhci_bt_set_unknown_cc(1, R, 0);

		/* accepted oddities: interface recipient, bRequest 0xE0 */
		c[0] = 0x09; c[1] = 0x10; c[2] = 0;
		r = ctrl(BT_ADDR, 0, 64, 0x21, 0, 0, 0, 3, c);
		n = bt_evt(ev, &np);
		CHECK(r == 3 && n == 12 && memcmp(ev, ev_bdaddr, 6) == 0 &&
		      btc(MODEL_UHCI_BT_ODDITIES) == 1,
		      "command to interface 0 (0x21): oddity (n %d)", n);
		r = ctrl(BT_ADDR, 0, 64, 0x20, 0xE0, 0, 0, 3, c);
		n = bt_evt(ev, &np);
		CHECK(r == 3 && n == 12 && btc(MODEL_UHCI_BT_ODDITIES) == 2,
		      "bRequest 0xE0: oddity (n %d)", n);
		r = ctrl(BT_ADDR, 0, 64, 0x21, 0, 0, 2, 3, c);
		CHECK(r == -1 && btc(MODEL_UHCI_BT_COMMANDS) == 10,
		      "command to the DFU interface stalls");

		/* malformed commands */
		w0 = v(MODEL_UHCI_V_BT_CMD_LEN);
		c[0] = 0x09; c[1] = 0x10; c[2] = 0; c[3] = 0; c[4] = 0;
		r = bt_send(c, 5);
		n = bt_evt(ev, &np);
		CHECK(r == 5 && n == 6 && memcmp(ev, ev_badlen, 6) == 0 &&
		      v(MODEL_UHCI_V_BT_CMD_LEN) == w0 + 1 &&
		      btc(MODEL_UHCI_BT_MALFORMED) == 1,
		      "wLength 5, parameter length 0: status 0x12 (n %d)", n);
		c[0] = 0x03; c[1] = 0x0C; c[2] = 1; c[3] = 0;
		r = bt_send(c, 4);
		n = bt_evt(ev, &np);
		CHECK(r == 4 && n == 6 && memcmp(ev, ev_badreset, 6) == 0 &&
		      v(MODEL_UHCI_V_BT_CMD_LEN) == w0 + 2 &&
		      btc(MODEL_UHCI_BT_RESETS) == 1,
		      "HCI_Reset with a parameter: 0x12, no reset (n %d)", n);
		r = bt_send(c, 2);
		CHECK(r == -1 && v(MODEL_UHCI_V_BT_CMD_LEN) == w0 + 3 &&
		      btc(MODEL_UHCI_BT_MALFORMED) == 3 &&
		      model_uhci_bt_credits(1, R) == 1 &&
		      model_uhci_bt_pending_events(1, R) == 0,
		      "wLength 2: stall, no event, credit kept");

		/* command credit: two commands without reading the event */
		w0 = v(MODEL_UHCI_V_BT_CREDIT);
		c[0] = 0x09; c[1] = 0x10; c[2] = 0;
		r = bt_send(c, 3);
		CHECK(r == 3 && v(MODEL_UHCI_V_BT_CREDIT) == w0, "first: fine");
		c[0] = 0x05; c[1] = 0x10; c[2] = 0;
		r = bt_send(c, 3);
		CHECK(r == 3 && v(MODEL_UHCI_V_BT_CREDIT) == w0 + 1 &&
		      btc(MODEL_UHCI_BT_CREDIT_VIOL) == 1 &&
		      model_uhci_bt_pending_events(1, R) == 2,
		      "second without a credit: violation, still answered");
		n = bt_evt(ev, &np);
		CHECK(n == 12 && ev[3] == 0x09, "first event (n %d)", n);
		n = bt_evt(ev, &np);
		CHECK(n == 13 && memcmp(ev, ev_bufsize, 13) == 0 &&
		      model_uhci_bt_credits(1, R) == 1,
		      "second event (n %d)", n);

		/* an injected 40-byte event: packets of 16, 16, 8 */
		e[0] = 0xFF; e[1] = 38;
		for (i = 2; i < 40; i++)
			e[i] = (uint8_t)(i * 5);
		w0 = btc(MODEL_UHCI_BT_EVENTS);
		CHECK(model_uhci_bt_inject_event(1, R, e, 40) == 0, "inject");
		r = bt_int_pkt(ev, 5);
		k = bt_int_pkt(ev + 16, 5);
		n = bt_int_pkt(ev + 32, 5);
		CHECK(r == 16 && k == 16 && n == 8 && memcmp(ev, e, 40) == 0 &&
		      bt_int_pkt(ev, 5) == -1 &&
		      btc(MODEL_UHCI_BT_EVENTS) == w0 + 1,
		      "40-byte event: 16+16+8 (%d %d %d)", r, k, n);
		/* a 32-byte event and then a 6-byte one: no ZLP between */
		e[1] = 30;
		model_uhci_bt_inject_event(1, R, e, 32);
		model_uhci_bt_inject_event(1, R, ev_reset, 6);
		r = bt_int_pkt(ev, 5);
		k = bt_int_pkt(ev + 16, 5);
		n = bt_int_pkt(ev + 32, 5);
		CHECK(r == 16 && k == 16 && n == 6 && memcmp(ev, e, 32) == 0 &&
		      memcmp(ev + 32, ev_reset, 6) == 0 &&
		      btc(MODEL_UHCI_BT_EVT_ZLP_TX) == 0,
		      "32-byte event, next back to back (%d %d %d)", r, k, n);
		/* the same with the ZLP switch on */
		model_uhci_bt_set_evt_zlp(1, R, 1);
		model_uhci_bt_inject_event(1, R, e, 32);
		model_uhci_bt_inject_event(1, R, ev_reset, 6);
		r = bt_int_pkt(ev, 5);
		k = bt_int_pkt(ev + 16, 5);
		n = bt_int_pkt(ev + 32, 5);
		CHECK(r == 16 && k == 16 && n == 0 &&
		      bt_int_pkt(ev + 32, 5) == 6 &&
		      memcmp(ev + 32, ev_reset, 6) == 0 &&
		      btc(MODEL_UHCI_BT_EVT_ZLP_TX) == 1,
		      "evt_zlp: 16+16+ZLP, then the next (%d %d %d)", r, k, n);
		model_uhci_bt_set_evt_zlp(1, R, 0);
		CHECK(model_uhci_bt_inject_event(1, R, e, 1) == -1 &&
		      model_uhci_bt_inject_event(1, R, buf, 258) == -1,
		      "inject_event length limits");

		/* ACL loopback: 1021 data bytes, 17 packets each way */
		mkacl(acl, 0x2042, 1021, 7);
		r = bulk(BT_ADDR, 2, 0, acl, 1025, &bt_to);
		CHECK(r == 1025 && btc(MODEL_UHCI_BT_ACL_RX) == 1 &&
		      btc(MODEL_UHCI_BT_ACL_RX_BYTES) == 1025 &&
		      model_uhci_bt_outstanding(1, R) == 1 &&
		      model_uhci_bt_pending_acl(1, R) == 1,
		      "ACL 1021 out (r %d)", r);
		memset(rd, 0, sizeof rd);
		r = bulk(BT_ADDR, 2, 1, rd, 1088, &bt_ti);
		CHECK(r == 1025 && memcmp(rd, acl, 1025) == 0 &&
		      btc(MODEL_UHCI_BT_ACL_TX) == 1 &&
		      btc(MODEL_UHCI_BT_ACL_TX_BYTES) == 1025,
		      "ACL 1021 echoed (r %d)", r);
		n = bt_evt(ev, &np);
		CHECK(n == 7 && memcmp(ev, ev_nocp, 7) == 0 &&
		      model_uhci_bt_outstanding(1, R) == 0,
		      "Number_Of_Completed_Packets (n %d)", n);

		/* 128 bytes: a multiple of 64; host ZLP, device ZLP */
		mkacl(acl, 0x2042, 124, 3);
		r = bulk(BT_ADDR, 2, 0, acl, 128, &bt_to);
		k = bulk(BT_ADDR, 2, 0, acl, 0, &bt_to);
		CHECK(r == 128 && k == 0 && btc(MODEL_UHCI_BT_ZLP_RX) == 1 &&
		      btc(MODEL_UHCI_BT_ACL_RX) == 2 &&
		      btc(MODEL_UHCI_BT_FRAMING) == 0,
		      "ACL 128 out + ZLP (r %d k %d)", r, k);
		memset(rd, 0, sizeof rd);
		short_stops = 0;
		r = bulk(BT_ADDR, 2, 1, rd, 192, &bt_ti);
		CHECK(r == 128 && memcmp(rd, acl, 128) == 0 &&
		      btc(MODEL_UHCI_BT_ACL_ZLP_TX) == 1 &&
		      model_uhci_bt_pending_acl(1, R) == 0,
		      "ACL 128 echoed, ended by a ZLP (r %d)", r);
		n = bt_evt(ev, &np);
		CHECK(n == 7 && memcmp(ev, ev_nocp, 7) == 0, "NOCP (n %d)", n);
		/* acl_zlp off: the echo ends at the packet boundary */
		model_uhci_bt_set_acl_zlp(1, R, 0);
		r = bulk(BT_ADDR, 2, 0, acl, 128, &bt_to);
		k = bulk(BT_ADDR, 2, 1, rd, 128, &bt_ti);
		CHECK(r == 128 && k == 128 && memcmp(rd, acl, 128) == 0 &&
		      btc(MODEL_UHCI_BT_ACL_ZLP_TX) == 1 &&
		      model_uhci_bt_pending_acl(1, R) == 0,
		      "acl_zlp off: no ZLP (r %d k %d)", r, k);
		n = bt_evt(ev, &np);
		CHECK(n == 7 && memcmp(ev, ev_nocp, 7) == 0, "NOCP (n %d)", n);
		model_uhci_bt_set_acl_zlp(1, R, 1);

		/* flow control: a 9th packet outstanding */
		w0 = v(MODEL_UHCI_V_BT_ACL_FLOW);
		for (i = 0; i < 9; i++) {
			mkacl(acl, 0x2042, 16, (unsigned)i);
			bulk(BT_ADDR, 2, 0, acl, 20, &bt_to);
			if (i == 7)
				CHECK(v(MODEL_UHCI_V_BT_ACL_FLOW) == w0,
				      "8 outstanding: fine");
		}
		CHECK(v(MODEL_UHCI_V_BT_ACL_FLOW) == w0 + 1 &&
		      btc(MODEL_UHCI_BT_FLOW_VIOL) == 1 &&
		      model_uhci_bt_outstanding(1, R) == 9,
		      "9 outstanding: flow violation");
		for (i = 0, k = 0; i < 9; i++) {
			mkacl(acl, 0x2042, 16, (unsigned)i);
			r = bulk(BT_ADDR, 2, 1, rd, 64, &bt_ti);
			n = bt_evt(ev, &np);
			if (r == 20 && memcmp(rd, acl, 20) == 0 && n == 7 &&
			    memcmp(ev, ev_nocp, 7) == 0)
				k++;
		}
		CHECK(k == 9 && model_uhci_bt_outstanding(1, R) == 0,
		      "9 echoes and 9 NOCPs drained (%d)", k);

		/* oversize: Data_Total_Length 1022 */
		w0 = btc(MODEL_UHCI_BT_ACL_RX);
		mkacl(acl, 0x2042, 1022, 1);
		r = bulk(BT_ADDR, 2, 0, acl, 1026, &bt_to);
		CHECK(r == 1026 && v(MODEL_UHCI_V_BT_ACL_SIZE) == 1 &&
		      btc(MODEL_UHCI_BT_OVERSIZE) == 1 &&
		      btc(MODEL_UHCI_BT_ACL_RX) == w0 &&
		      model_uhci_bt_pending_acl(1, R) == 0 &&
		      model_uhci_bt_pending_events(1, R) == 0,
		      "ACL 1022: violation, dropped (r %d)", r);
		/* framing: the header says 100, the transfer ends at 40 */
		mkacl(acl, 0x2042, 100, 1);
		r = bulk(BT_ADDR, 2, 0, acl, 40, &bt_to);
		CHECK(r == 40 && v(MODEL_UHCI_V_BT_ACL_FRAME) == 1 &&
		      btc(MODEL_UHCI_BT_ACL_RX) == w0, "truncated ACL: violation");
		mkacl(acl, 0x2042, 16, 9);
		r = bulk(BT_ADDR, 2, 0, acl, 20, &bt_to);
		k = bulk(BT_ADDR, 2, 1, rd, 64, &bt_ti);
		n = bt_evt(ev, &np);
		CHECK(r == 20 && k == 20 && memcmp(rd, acl, 20) == 0 && n == 7,
		      "next ACL packet fine (r %d k %d n %d)", r, k, n);

		/* loopback off: NOCP only */
		model_uhci_bt_set_loopback(1, R, 0);
		r = bulk(BT_ADDR, 2, 0, acl, 20, &bt_to);
		n = bt_evt(ev, &np);
		CHECK(r == 20 && n == 7 && memcmp(ev, ev_nocp, 7) == 0 &&
		      model_uhci_bt_pending_acl(1, R) == 0,
		      "loopback off: NOCP, no echo");
		model_uhci_bt_set_loopback(1, R, 1);

		/* injected inbound ACL: 70 bytes = 64 + 6 */
		mkacl(acl, 0x2001, 66, 11);
		w0 = btc(MODEL_UHCI_BT_ACL_TX);
		CHECK(model_uhci_bt_inject_acl(1, R, acl, 70) == 0 &&
		      model_uhci_bt_inject_acl(1, R, acl, 0) == -1,
		      "inject_acl");
		r = bulk(BT_ADDR, 2, 1, rd, 128, &bt_ti);
		CHECK(r == 70 && memcmp(rd, acl, 70) == 0 &&
		      btc(MODEL_UHCI_BT_ACL_TX) == w0 + 1,
		      "injected ACL received (r %d)", r);
		CHECK(bulk(BT_ADDR, 2, 1, rd, 64, &bt_ti) == -2,
		      "bulk IN NAKs when empty");

		/* HCI_Reset discards what is queued */
		model_uhci_bt_inject_acl(1, R, acl, 70);
		model_uhci_bt_inject_acl(1, R, acl, 70);
		model_uhci_bt_inject_event(1, R, ev_nocp, 7);
		n = bt_evt(ev, &np);	/* frees the slot: outstanding 0 */
		model_uhci_bt_inject_event(1, R, e, 40);
		c[0] = 0x03; c[1] = 0x0C; c[2] = 0;
		r = bt_send(c, 3);
		CHECK(r == 3 && btc(MODEL_UHCI_BT_RESETS) == 2 &&
		      model_uhci_bt_pending_acl(1, R) == 0 &&
		      model_uhci_bt_pending_events(1, R) == 1,
		      "HCI_Reset clears the queues");
		n = bt_evt(ev, &np);
		CHECK(n == 6 && memcmp(ev, ev_reset, 6) == 0 &&
		      model_uhci_bt_credits(1, R) == 1,
		      "reset event (n %d)", n);

		/* power-up event after bus reset */
		model_uhci_bt_set_powerup_event(1, R, 1);
		r = ctrl(BT_ADDR, 0, 64, 0x01, 11, 2, 1, 0, NULL);
		port_reset(1, 50);
		CHECK(model_uhci_dev_state(1) == MODEL_UHCI_DEV_DEFAULT &&
		      model_uhci_bt_alt(1, R, 1) == 0 &&
		      model_uhci_bt_credits(1, R) == 1 &&
		      model_uhci_bt_pending_events(1, R) == 1,
		      "bus reset: alt 0, credit 1, power-up event queued");
		r = ctrl(0, 0, 64, 0x00, 5, BT_ADDR, 0, 0, NULL);
		r |= ctrl(BT_ADDR, 0, 64, 0x00, 9, 1, 0, 0, NULL);
		bt_et = bt_ti = bt_to = 0;
		n = bt_evt(ev, &np);
		CHECK(r == 0 && n == 5 && memcmp(ev, ev_powerup, 5) == 0,
		      "power-up Command Complete, opcode 0 (n %d)", n);
		n = bt_cmd0(0x1009, ev, &np);
		CHECK(n == 12 && memcmp(ev + 6, addr2, 6) == 0,
		      "BD_ADDR kept over bus reset (n %d)", n);

		CHECK(model_uhci_violations() == v0 + 9,
		      "bt: exactly the deliberate violations (%lu)",
		      model_uhci_violations() - v0);
		{
			FILE *nf = fopen("/dev/null", "w");

			if (nf) {
				model_uhci_dump(nf);
				fclose(nf);
			}
		}

		/* unplug; placement behind the hub */
		CHECK(model_uhci_bt_detach(1, R) == 0 &&
		      model_uhci_bt_detach(1, R) == -1 &&
		      model_uhci_bt_credits(1, R) == -1 &&
		      btc(MODEL_UHCI_BT_COMMANDS) == 0, "bt unplugged");
		CHECK(rd16(PORTSC(1)) & PS_CSC, "bt unplug: connect change");
		wr16(PORTSC(1), PS_CSC | PS_PEDC);
		CHECK(model_uhci_attach_hub(0) == 0 &&
		      model_uhci_bt_attach(0, 2) == 0 &&
		      model_uhci_bt_alt(0, 2, 1) == 0 &&
		      model_uhci_bt_credits(0, 2) == 1 &&
		      model_uhci_bt_detach(0, 2) == 0 &&
		      model_uhci_bt_detach(0, 2) == -1, "bt behind the hub");
		model_uhci_detach(0);
		wr16(PORTSC(0), PS_CSC | PS_PEDC);
		wr16(USBSTS, 0x3f);
	}

	model_uhci_dump(stdout);
	model_uhci_del_arena((uintptr_t)mem);
	free(image);
	free(mem);
	printf("%d checks, %d failures\n", checks, fails);
	return fails != 0;
}
