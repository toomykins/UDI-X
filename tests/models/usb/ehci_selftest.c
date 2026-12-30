/*
 * tests/models/usb/ehci_selftest.c -- standalone self-test of the
 * EHCI model (ehci.c).  It plays a driver: it drives the registers
 * and builds a frame list, QHs and qTDs in a test arena, then checks the
 * controller and the emulated devices: the BIOS hand-off, HCRESET,
 * CONFIGFLAG and port routing (LS released before a reset, FS released
 * after a reset that left it disabled, HS enabled), enumeration of a
 * high-speed disk over control transfers (a short IN taking the
 * alternate next qTD), BOT INQUIRY / READ CAPACITY / READ(10) with qTDs
 * spanning pages / WRITE(10), a flaky card reader (UNIT ATTENTION, failed
 * READs, no medium; also behind the hub), a STALL halting a QH and its
 * recovery, the
 * IAA doorbell, an interrupt IN endpoint on the periodic schedule, FLR,
 * HSE on a bad DMA address, disconnects; a high-speed UVC camera
 * (uvc.c): enumeration, descriptors, processing unit controls,
 * PROBE/COMMIT, SET_INTERFACE, streaming through iTDs (one and three
 * packets per microframe, page crossing), frames reassembled from the
 * payloads and compared with model_uvc_frame byte for byte, PTS, frame
 * pacing, a dropped and an ERR payload, MJPEG; a high-speed hub with a FS
 * disk
 * (enumeration and BOT READ through FS control / bulk split
 * transactions), a LS keyboard (reports through a periodic interrupt
 * split QH) and a HS disk behind it, every injected TT fault (SSPLIT NAK,
 * NYET, ERR within and exhausting Cerr, a missed complete-split
 * microframe), a forced STALL and CLEAR_FEATURE(ENDPOINT_HALT), the TT
 * requests, hub port suspend / unplug / replug; and every violation kind
 * the model counts, each provoked on purpose.
 *
 * Written from public specifications only.
 *
 *   cc -std=gnu99 -O1 -g -Wall -Wextra [-fsanitize=address,undefined] \
 *       -o ehci_selftest ehci.c uvc.c \
 *       ehci_selftest.c
 *
 * Copyright (c) 2026, contributors to this port.  BSD-style terms as the
 * UDI reference implementation.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ehci.h"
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

/* ---- registers (EHCI 1.0 ch. 2) ------------------------------------- */

#define CAP		0x20
#define USBCMD		(CAP + 0x00)
#define USBSTS		(CAP + 0x04)
#define USBINTR		(CAP + 0x08)
#define FRINDEX		(CAP + 0x0C)
#define PLBASE		(CAP + 0x14)
#define ALADDR		(CAP + 0x18)
#define CONFIGFLAG	(CAP + 0x40)
#define PORTSC(p)	(CAP + 0x44 + 4 * (p))

#define CMD_RS		0x01u
#define CMD_HCRESET	0x02u
#define CMD_PSE		0x10u
#define CMD_ASE		0x20u
#define CMD_IAAD	0x40u
#define ITC8		0x00080000u

#define STS_INT		0x01u
#define STS_ERR		0x02u
#define STS_PCD		0x04u
#define STS_FLR		0x08u
#define STS_HSE		0x10u
#define STS_IAA		0x20u
#define STS_HALTED	0x1000u
#define STS_PSS		0x4000u
#define STS_ASS		0x8000u

#define PS_CCS		0x0001u
#define PS_CSC		0x0002u
#define PS_PE		0x0004u
#define PS_PR		0x0100u
#define PS_LS		0x0C00u
#define PS_K		0x0400u
#define PS_J		0x0800u
#define PS_PP		0x1000u
#define PS_PO		0x2000u

/* data structures (ch. 3) */
#define LT		1u		/* T bit */
#define QH_H		0x8000u
#define QH_DTC		0x4000u
#define EPS_FS		0u
#define EPS_HS		2u
#define TK_ACTIVE	0x80u
#define TK_HALTED	0x40u
#define TK_DBE		0x20u
#define TK_BABBLE	0x10u
#define TK_XACT		0x08u
#define TK_IOC		0x8000u
#define TK_DT		0x80000000u
#define P_OUT		0
#define P_IN		1
#define P_SETUP		2

static uint32_t rd(uint32_t o) { return model_ehci_mmio_read(o, 4); }
static void wr(uint32_t o, uint32_t v) { model_ehci_mmio_write(o, 4, v); }
static unsigned long V(int k) { return model_ehci_violation(k); }

static void
ticks(int n)
{
	while (n-- > 0)
		model_ehci_tick();
}

/* ---- the test arena --------------------------------------------------- */

#define BUS	0x20000000u
#define ARENA	(1u << 20)
#define FL	0x00000u	/* frame list */
#define QHB	0x01000u	/* QHs, 64 bytes apart */
#define TDB	0x02000u	/* qTDs, 32 bytes apart, 256 of them */
#define SETUPB	0x04000u
#define CBUF	0x04100u
#define STBUF	0x04300u
#define CBWB	0x04400u
#define CSWB	0x04500u
#define IBUF	0x04600u
#define ITDB	0x04800u	/* a fake iTD */
#define HBUF	0x04900u	/* hub status change bitmap */
#define KBUF	0x04A00u	/* keyboard reports */
#define BBUF	0x10000u	/* bulk data, 128 KiB */

enum { Q_HEAD, Q_CTL, Q_BIN, Q_BOUT, Q_X, Q_INT, Q_BAD, Q_OVS,
       Q_HUBI, Q_SCTL, Q_SBIN, Q_SBOUT, Q_KCTL, Q_KINT, Q_V, Q_B0 };
enum { C0 = 0, C1, C2, B0 = 16, T_CBW = 60, T_CSW, T_INT = 70, T_X = 80,
       T_HUB = 90, T_K, T_V };

static uint8_t *mem;
static uint8_t *image;
#define BLOCKS	2048u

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

static uint32_t bus(uint32_t off) { return BUS + off; }
static uint32_t qh(int i) { return QHB + 64u * (unsigned)i; }
static uint32_t qtd(int i) { return TDB + 32u * (unsigned)i; }
static uint32_t QHL(int i) { return bus(qh(i)) | 2u; }	/* Typ QH */
static uint32_t TDP(int i) { return bus(qtd(i)); }
static uint32_t tok_of(int i) { return r32(qtd(i) + 8); }
static unsigned left_of(int i) { return (tok_of(i) >> 16) & 0x7FFF; }

static void
mkqh(int i, uint32_t hlink, int addr, int ep, int mps, int head, int dtc,
     int eps, uint32_t cap)
{
	uint32_t o = qh(i);

	memset(mem + o, 0, 48);
	w32(o, hlink);
	w32(o + 4, (uint32_t)addr | (uint32_t)ep << 8 | (uint32_t)eps << 12 |
	    (dtc ? QH_DTC : 0) | (head ? QH_H : 0) | (uint32_t)mps << 16);
	w32(o + 8, cap);
	w32(o + 16, LT);
	w32(o + 20, LT);
}

static uint32_t
tk(int pid, unsigned bytes, int dt, int ioc)
{
	return TK_ACTIVE | (uint32_t)pid << 8 | 3u << 10 |
	       (ioc ? TK_IOC : 0) | (uint32_t)bytes << 16 |
	       (uint32_t)dt << 31;
}

static void
mkqtd(int i, uint32_t next, uint32_t alt, uint32_t token, uint32_t boff)
{
	uint32_t o = qtd(i), b = bus(boff);
	int k;

	w32(o, next);
	w32(o + 4, alt);
	w32(o + 8, token);
	w32(o + 12, b);
	for (k = 1; k < 5; k++)
		w32(o + 12 + 4u * (unsigned)k, (b & ~0xFFFu) + 4096u * (unsigned)k);
}

/* point an idle (inactive or halted) QH at a qTD list; keep its toggle */
static void
start(int q, int first)
{
	w32(qh(q) + 16, TDP(first));
	w32(qh(q) + 20, LT);
	w32(qh(q) + 24, r32(qh(q) + 24) & TK_DT);
}

/* make an idle / halted QH empty again; the toggle stays */
static void
recover(int q)
{
	w32(qh(q) + 16, LT);
	w32(qh(q) + 20, LT);
	w32(qh(q) + 24, r32(qh(q) + 24) & TK_DT);
}

static uint32_t halt_tok;	/* token of the qTD that halted */

/* tick until qTD `last' retires or any of list[] halts: 0, -1, -2 */
static int
wait_qtds(const int *list, int n, int last, int maxt)
{
	int i, k;

	for (i = 0; i < maxt; i++) {
		ticks(1);
		for (k = 0; k < n; k++)
			if (tok_of(list[k]) & TK_HALTED) {
				halt_tok = tok_of(list[k]);
				return -1;
			}
		if (!(tok_of(last) & TK_ACTIVE))
			return 0;
	}
	return -2;
}

/* ---- control transfers ----------------------------------------------- */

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
 * SETUP, one data qTD (alternate next = the status qTD, so a short IN
 * goes straight to the status stage), status with IOC.  st_dt / st_len
 * allow broken status stages.  Returns data bytes, -1 halted, -2 hung.
 */
static int
ctl_x(int q, int bm, int req, int val, int idx, int len, uint8_t *data,
      int st_dt, unsigned st_len)
{
	int in = (bm & 0x80) != 0, r, moved;
	int list[3] = { C0, C1, C2 };

	mksetup(mem + SETUPB, bm, req, val, idx, len);
	if (!in && len)
		memcpy(mem + CBUF, data, (size_t)len);
	mkqtd(C2, LT, LT, tk(in && len ? P_OUT : P_IN, st_len, st_dt, 1),
	      STBUF);
	if (len) {
		mkqtd(C1, TDP(C2), TDP(C2), tk(in ? P_IN : P_OUT,
		      (unsigned)len, 1, 0), CBUF);
		mkqtd(C0, TDP(C1), LT, tk(P_SETUP, 8, 0, 0), SETUPB);
	} else {
		w32(qtd(C1) + 8, 0);
		mkqtd(C0, TDP(C2), LT, tk(P_SETUP, 8, 0, 0), SETUPB);
	}
	start(q, C0);
	r = wait_qtds(list, 3, C2, 200);
	if (r < 0) {
		recover(q);
		return r;
	}
	moved = len ? len - (int)left_of(C1) : 0;
	if (in && data && moved > 0)
		memcpy(data, mem + CBUF, (size_t)moved);
	return moved;
}

static int
ctl(int q, int bm, int req, int val, int idx, int len, uint8_t *data)
{
	return ctl_x(q, bm, req, val, idx, len, data, 1, 0);
}

/* ---- bulk ---------------------------------------------------------------- */

/* len bytes in qTDs of `per' bytes from boff; bytes moved, -1, -2 */
static int
bulk(int q, int in, uint32_t boff, unsigned len, unsigned per)
{
	int list[32] = { 0 }, n = len ? (int)((len + per - 1) / per) : 1, k, r;
	int moved = 0;

	for (k = 0; k < n; k++) {
		unsigned c = len - (unsigned)k * per < per ?
			     len - (unsigned)k * per : per;

		list[k] = B0 + k;
		mkqtd(B0 + k, k + 1 < n ? TDP(B0 + k + 1) : LT, LT,
		      tk(in ? P_IN : P_OUT, c, 0, k + 1 == n),
		      boff + (unsigned)k * per);
	}
	start(q, B0);
	r = wait_qtds(list, n, B0 + n - 1, 300);
	if (r < 0)
		return r;
	for (k = 0; k < n; k++) {
		unsigned c = len - (unsigned)k * per < per ?
			     len - (unsigned)k * per : per;

		moved += (int)(c - left_of(B0 + k));
	}
	return moved;
}

/* ---- mass storage ---------------------------------------------------- */

#define MSC_PORT 2
#define MSC_ADDR 2
#define INT_PORT 3
#define INT_ADDR 3

static uint32_t tagc = 0x100;
static uint32_t csw_residue;
static int data_stalled;
/* the QHs msc_cmd() talks to the disk through */
static int mq_ctl = Q_CTL, mq_bin = Q_BIN, mq_bout = Q_BOUT;

static void
clear_halt(int ep)
{
	int r = ctl(mq_ctl, 0x02, 1, 0, ep, 0, NULL);

	CHECK(r == 0, "CLEAR_FEATURE(HALT, 0x%02x) = %d", ep, r);
	recover(ep == 0x81 ? mq_bin : mq_bout);
	w32(qh(ep == 0x81 ? mq_bin : mq_bout) + 24, 0);	/* DATA0 again */
}

static void
mkcbw(const uint8_t *cb, int cblen, int in, uint32_t h, int cbwlen)
{
	uint8_t *c = mem + CBWB;

	memset(c, 0, 31);
	memcpy(c, "USBC", 4);
	tagc++;
	c[4] = tagc & 0xff;
	c[5] = (tagc >> 8) & 0xff;
	c[8] = h & 0xff;
	c[9] = (h >> 8) & 0xff;
	c[10] = (h >> 16) & 0xff;
	c[11] = (h >> 24) & 0xff;
	c[12] = in ? 0x80 : 0;
	c[14] = (uint8_t)cblen;
	memcpy(c + 15, cb, (size_t)cblen);
	(void)cbwlen;
}

/* CBW, data (qTDs of `per' bytes at boff), CSW: CSW status or < 0 */
static int
msc_cmd(const uint8_t *cb, int cblen, int in, uint32_t boff, uint32_t h,
	unsigned per)
{
	uint8_t *s = mem + CSWB;
	int r;

	data_stalled = 0;
	mkcbw(cb, cblen, in, h, 31);
	if ((r = bulk(mq_bout, 0, CBWB, 31, 31)) != 31)
		return -10;
	if (h) {
		r = bulk(in ? mq_bin : mq_bout, in, boff, h, per);
		if (r == -1) {
			data_stalled = 1;
			clear_halt(in ? 0x81 : 0x02);
		} else if (r < 0)
			return -11;
	}
	r = bulk(mq_bin, 1, CSWB, 13, 13);
	if (r == -1) {
		clear_halt(0x81);
		r = bulk(mq_bin, 1, CSWB, 13, 13);
	}
	if (r != 13)
		return -20;
	if (memcmp(s, "USBS", 4) != 0 || s[4] != (tagc & 0xff) ||
	    s[5] != ((tagc >> 8) & 0xff))
		return -30;
	csw_residue = r32(CSWB + 8);
	return s[12];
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

/* ---- ports / async ring helpers --------------------------------------- */

static void
port_reset(int p, int hold)
{
	wr(PORTSC(p), PS_PP | PS_PR);
	ticks(hold);
	wr(PORTSC(p), PS_PP);
	ticks(1);
	wr(PORTSC(p), (rd(PORTSC(p)) & PS_PE) | PS_PP | PS_CSC);
}

/* insert QH x after QH after in the async ring */
static void
link_after(int after, int x)
{
	w32(qh(x), r32(qh(after)));
	w32(qh(after), QHL(x));
}

/* ring the doorbell and wait for IAA; 1 if it came */
static int
doorbell(void)
{
	int i;

	wr(USBCMD, rd(USBCMD) | CMD_IAAD);
	for (i = 0; i < 10; i++) {
		ticks(1);
		if (rd(USBSTS) & STS_IAA) {
			wr(USBSTS, STS_IAA);
			return !(rd(USBCMD) & CMD_IAAD);
		}
	}
	return 0;
}

static void
fl_fill(uint32_t link)
{
	int i;

	for (i = 0; i < 1024; i++)
		w32(FL + 4u * (unsigned)i, link);
}

/* ---- the tests ------------------------------------------------------------ */

static void
test_handoff(void)
{
	struct timespec ts = { 0, 30000000 };
	model_ehci_state_t s;
	unsigned long v0;

	setenv("MODEL_EHCI_MODE", "bios", 1);
	model_ehci_init();
	CHECK((model_ehci_mmio_read(0x08, 4) & 0xFF07u) == 0x6800u,
	      "HCCPARAMS 0x%08x: EECP 0x68, 32-bit, fixed frame list",
	      model_ehci_mmio_read(0x08, 4));
	CHECK(model_ehci_mmio_read(0x00, 4) == 0x01000020u, "CAPLENGTH");
	CHECK((model_ehci_mmio_read(0x04, 4) & 0xF) == 8, "8 ports");
	CHECK(model_ehci_cfg_read(0x68, 4) == 0x00010001u, "USBLEGSUP");
	CHECK(rd(USBCMD) & CMD_RS, "the BIOS runs the controller");
	wr(USBINTR, 0);
	CHECK(V(MODEL_EHCI_V_BIOS_OWNS) == 1, "write while BIOS owns counted");
	model_ehci_cfg_write(0x6A, 1, 0);
	CHECK(V(MODEL_EHCI_V_BIOS_SEM) == 1, "BIOS semaphore write counted");
	model_ehci_cfg_write(0x6B, 1, 1);
	nanosleep(&ts, NULL);
	CHECK(model_ehci_cfg_read(0x68, 4) == 0x01000001u,
	      "BIOS let go: 0x%08x", model_ehci_cfg_read(0x68, 4));
	CHECK((model_ehci_cfg_read(0x6C, 4) & 0xE03Fu) == 0, "SMIs off");
	v0 = model_ehci_violations();
	wr(USBCMD, rd(USBCMD) & ~CMD_RS);
	CHECK(rd(USBSTS) & STS_HALTED, "halted");
	wr(USBCMD, CMD_HCRESET);
	model_ehci_state(&s);
	CHECK(s.configflag == 0 && s.hcresets == 1 && rd(USBCMD) == ITC8 &&
	      rd(USBSTS) == STS_HALTED && rd(FRINDEX) == 0,
	      "HCRESET: CMD 0x%08x STS 0x%08x", rd(USBCMD), rd(USBSTS));
	CHECK((s.portsc[2] & (PS_PO | PS_CCS)) == (PS_PO | PS_CCS) &&
	      rd(PORTSC(2)) == PS_PO, "port 3 on its companion, unseen: "
	      "raw 0x%08x reg 0x%08x", s.portsc[2], rd(PORTSC(2)));
	CHECK(model_ehci_violations() == v0, "clean hand-off");
	/* HCRESET while running */
	wr(USBCMD, ITC8 | CMD_RS);
	ticks(1);
	CHECK(rd(FRINDEX) == 8, "FRINDEX += 8 per tick: %u", rd(FRINDEX));
	wr(USBCMD, ITC8 | CMD_HCRESET);
	CHECK(V(MODEL_EHCI_V_HCRESET_RUN) == 1, "HCRESET while running");
	model_ehci_mmio_write(USBINTR, 2, 0);
	CHECK(V(MODEL_EHCI_V_MMIO_WIDTH) == 1, "16-bit write counted");
	wr(CAP + 0x1C, 0);
	CHECK(V(MODEL_EHCI_V_REG) == 1, "unmodelled register counted");
}

static void
test_ports(void)
{
	unsigned long v0;
	uint32_t ps;
	int p;

	for (p = 0; p < 8; p++)
		wr(PORTSC(p), PS_PP | PS_PO);
	CHECK(model_ehci_attach_ls(0) == 0 && model_ehci_attach_fs(1) == 0 &&
	      model_ehci_attach_msc(MSC_PORT, image, BLOCKS) == 0 &&
	      model_ehci_attach_int(INT_PORT) == 0, "attach");
	CHECK(model_ehci_attach_int(INT_PORT) == -1, "occupied port");
	CHECK(rd(PORTSC(MSC_PORT)) == (PS_PP | PS_PO),
	      "CONFIGFLAG 0: the device is the companion's (0x%08x)",
	      rd(PORTSC(MSC_PORT)));

	/* the schedules: a halted reclamation head and three QHs */
	fl_fill(LT);
	mkqh(Q_HEAD, QHL(Q_CTL), 0, 0, 64, 1, 0, EPS_HS, 0);
	w32(qh(Q_HEAD) + 24, TK_HALTED);
	mkqh(Q_CTL, QHL(Q_BIN), 0, 0, 64, 0, 1, EPS_HS, 0);
	mkqh(Q_BIN, QHL(Q_BOUT), MSC_ADDR, 1, 512, 0, 0, EPS_HS, 0);
	mkqh(Q_BOUT, QHL(Q_HEAD), MSC_ADDR, 2, 512, 0, 0, EPS_HS, 0);
	wr(PLBASE, bus(FL));
	wr(ALADDR, bus(qh(Q_HEAD)));
	wr(USBINTR, 0x3F);
	wr(USBCMD, ITC8 | CMD_ASE | CMD_RS);
	ticks(1);
	CHECK((rd(USBSTS) & (STS_ASS | STS_HALTED | STS_PSS)) == STS_ASS,
	      "running, async on: 0x%08x", rd(USBSTS));

	v0 = model_ehci_violations();
	wr(CONFIGFLAG, 1);
	CHECK(rd(USBSTS) & STS_PCD, "PCD on routing to the EHCI");
	wr(USBSTS, STS_PCD);
	for (p = 0; p < 4; p++)
		CHECK((rd(PORTSC(p)) & (PS_CCS | PS_CSC | PS_PO | PS_PE)) ==
		      (PS_CCS | PS_CSC), "port %d connected: 0x%08x", p + 1,
		      rd(PORTSC(p)));
	CHECK((rd(PORTSC(0)) & PS_LS) == PS_K, "LS: K");
	CHECK((rd(PORTSC(1)) & PS_LS) == PS_J, "FS: J");
	CHECK((rd(PORTSC(2)) & PS_LS) == PS_J, "HS: J");
	CHECK(rd(PORTSC(4)) == PS_PP, "port 5 empty");

	/* LS: handed over without a reset */
	wr(PORTSC(0), PS_PP | PS_PO | PS_CSC);
	CHECK(model_ehci_released(0) == 1 && rd(PORTSC(0)) == (PS_PP | PS_PO),
	      "LS released: 0x%08x", rd(PORTSC(0)));
	/* FS: reset, stays disabled, handed over */
	wr(PORTSC(1), PS_PP | PS_CSC);
	wr(PORTSC(1), PS_PP | PS_PR);
	ticks(12);
	wr(PORTSC(1), PS_PP);
	CHECK(rd(PORTSC(1)) & PS_PR, "PR reads 1 until the HC finishes");
	ticks(1);
	ps = rd(PORTSC(1));
	CHECK(!(ps & (PS_PR | PS_PE)) && (ps & PS_CCS) && (ps & PS_LS) == PS_J,
	      "FS after reset: not enabled (0x%08x)", ps);
	wr(PORTSC(1), PS_PP | PS_PO);
	CHECK(model_ehci_released(1) == 1 && rd(PORTSC(1)) == (PS_PP | PS_PO),
	      "FS released");
	/* HS: reset enables it */
	wr(PORTSC(MSC_PORT), PS_PP | PS_CSC);
	port_reset(MSC_PORT, 12);
	ps = rd(PORTSC(MSC_PORT));
	CHECK((ps & (PS_PE | PS_CCS | PS_PR | PS_PO)) == (PS_PE | PS_CCS) &&
	      !(ps & PS_LS), "HS enabled: 0x%08x", ps);
	CHECK(model_ehci_dev_state(MSC_PORT) == MODEL_EHCI_DEV_DEFAULT &&
	      model_ehci_dev_speed(MSC_PORT) == MODEL_EHCI_SPEED_HS &&
	      model_ehci_port_resets(MSC_PORT) == 1, "disk in Default");
	CHECK(model_ehci_violations() == v0, "routing: no violations");

	/* short reset, PR with PE, reset of an empty port */
	wr(PORTSC(INT_PORT), PS_PP | PS_CSC);
	wr(PORTSC(INT_PORT), PS_PP | PS_PR);
	ticks(3);
	wr(PORTSC(INT_PORT), PS_PP);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_SHORT_RESET) == 1, "short reset counted");
	CHECK(rd(PORTSC(INT_PORT)) & PS_PE, "HS enabled even so");
	wr(PORTSC(4), PS_PP | PS_PR | PS_PE);
	CHECK(V(MODEL_EHCI_V_PORT_SEQ) == 1, "PR with PE counted");
	ticks(11);
	wr(PORTSC(4), PS_PP);
	ticks(1);
	CHECK(rd(PORTSC(4)) == PS_PP, "empty port after reset 0x%08x",
	      rd(PORTSC(4)));
	wr(PORTSC(0), PS_PP | PS_PO | PS_PR);
	CHECK(V(MODEL_EHCI_V_PORT_SEQ) == 2, "PR on a companion port counted");
}

static void
test_enum(void)
{
	uint8_t b[256];
	unsigned long v0;
	int r;

	/* two devices at address 0: nobody answers */
	r = ctl(Q_CTL, 0x80, 6, 0x0100, 0, 64, b);
	CHECK(r == -1 && (halt_tok & TK_XACT) && ((halt_tok >> 10) & 3) == 0,
	      "collision: XactErr x3 then Halted (r %d tok 0x%08x)", r,
	      halt_tok);
	CHECK(V(MODEL_EHCI_V_COLLISION) >= 1, "collision counted");
	CHECK(rd(USBSTS) & STS_ERR, "USBERRINT");
	wr(USBSTS, STS_ERR | STS_INT);
	wr(PORTSC(INT_PORT), PS_PP);	/* software disables port 4 */
	CHECK(!(rd(PORTSC(INT_PORT)) & PS_PE), "port 4 disabled");

	v0 = model_ehci_violations();
	memset(b, 0, sizeof b);
	r = ctl(Q_CTL, 0x80, 6, 0x0100, 0, 64, b);
	CHECK(r == 18 && left_of(C1) == 46 && !(tok_of(C2) & TK_ACTIVE),
	      "GET_DESCRIPTOR(device): %d, short packet took alt-next", r);
	CHECK(b[0] == 18 && b[1] == 1 && b[2] == 0x00 && b[3] == 0x02 &&
	      b[7] == 64, "HS device descriptor (bcdUSB 2.00, ep0 64)");
	CHECK(rd(USBSTS) & STS_INT, "USBINT");
	CHECK(model_ehci_irq_level(), "interrupt line up");
	wr(USBSTS, STS_INT);
	CHECK(!model_ehci_irq_level(), "interrupt line down");

	r = ctl(Q_CTL, 0x00, 5, MSC_ADDR, 0, 0, NULL);
	CHECK(r == 0 && model_ehci_dev_addr(MSC_PORT) == MSC_ADDR &&
	      model_ehci_dev_state(MSC_PORT) == MODEL_EHCI_DEV_ADDRESS,
	      "SET_ADDRESS");
	w32(qh(Q_CTL) + 4, (r32(qh(Q_CTL) + 4) & ~0x7Fu) | MSC_ADDR);
	r = ctl(Q_CTL, 0x80, 6, 0x0600, 0, 10, b);
	CHECK(r == 10 && b[1] == 6 && b[3] == 2, "device qualifier");
	r = ctl(Q_CTL, 0x80, 6, 0x0200, 0, 255, b);
	CHECK(r == 32 && b[22] == 0x00 && b[23] == 0x02 && b[29] == 0x00 &&
	      b[30] == 0x02, "config: bulk wMaxPacketSize 512 (%d)", r);
	r = ctl(Q_CTL, 0x80, 6, 0x0700, 0, 255, b);
	CHECK(r == 32 && b[1] == 7 && b[22] == 64, "other-speed config");
	r = ctl(Q_CTL, 0x00, 9, 1, 0, 0, NULL);
	CHECK(r == 0 && model_ehci_dev_state(MSC_PORT) ==
	      MODEL_EHCI_DEV_CONFIGURED && model_ehci_dev_config(MSC_PORT) == 1,
	      "SET_CONFIGURATION");
	r = ctl(Q_CTL, 0xA1, 0xFE, 0, 0, 1, b);
	CHECK(r == 1 && b[0] == 0, "GET_MAX_LUN");
	CHECK(model_ehci_violations() == v0, "enumeration clean");
}

static void
test_bot(void)
{
	uint8_t cb[16];
	unsigned long v0 = model_ehci_violations();
	unsigned i;
	int r;

	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);		/* TEST UNIT READY */
	CHECK(r == 1, "power-on UNIT ATTENTION: %d", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x03;
	cb[4] = 18;
	r = msc_cmd(cb, 6, 1, IBUF, 18, 512);
	CHECK(r == 0 && mem[IBUF + 2] == 6 && mem[IBUF + 12] == 0x29,
	      "REQUEST SENSE 06/29 (%d)", r);
	CHECK(model_ehci_msc_ua_reported(MSC_PORT) == 1, "UA reported");
	memset(cb, 0, sizeof cb);
	cb[0] = 0x12;
	cb[4] = 36;
	r = msc_cmd(cb, 6, 1, IBUF, 36, 512);
	CHECK(r == 0 && memcmp(mem + IBUF + 16, "EHCI BOT DISK", 13) == 0,
	      "INQUIRY (%d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x25;
	r = msc_cmd(cb, 10, 1, IBUF, 8, 512);
	CHECK(r == 0 && r32(IBUF) == 0xFF070000u && r32(IBUF + 4) == 0x00020000u,
	      "READ CAPACITY: last LBA 2047, 512 (%d)", r);

	/* READ(10): 24 blocks in one qTD crossing 3 page boundaries */
	memset(mem + BBUF, 0, 0x20000);
	rw10(cb, 0x28, 5, 24);
	r = msc_cmd(cb, 10, 1, BBUF + 0x200, 24 * 512, 0x5000);
	CHECK(r == 0 && memcmp(mem + BBUF + 0x200, image + 5 * 512,
	      24 * 512) == 0, "READ(10) 24 blocks, one qTD (%d)", r);
	/* 64 blocks in two qTDs of 16 KiB, each spanning five pages */
	rw10(cb, 0x28, 100, 64);
	r = msc_cmd(cb, 10, 1, BBUF + 0x100, 64 * 512, 0x4000);
	CHECK(r == 0 && memcmp(mem + BBUF + 0x100, image + 100 * 512,
	      64 * 512) == 0, "READ(10) 64 blocks, two qTDs (%d)", r);
	/* WRITE(10) 3 blocks, read back */
	for (i = 0; i < 3 * 512; i++)
		mem[BBUF + 0x7F0 + i] = (uint8_t)(i * 7 + 1);
	rw10(cb, 0x2A, 10, 3);
	r = msc_cmd(cb, 10, 0, BBUF + 0x7F0, 3 * 512, 0x5000);
	CHECK(r == 0 && memcmp(image + 10 * 512, mem + BBUF + 0x7F0,
	      3 * 512) == 0, "WRITE(10) (%d)", r);
	memset(mem + BBUF + 0x3000, 0, 3 * 512);
	rw10(cb, 0x28, 10, 3);
	r = msc_cmd(cb, 10, 1, BBUF + 0x3000, 3 * 512, 0x5000);
	CHECK(r == 0 && memcmp(image + 10 * 512, mem + BBUF + 0x3000,
	      3 * 512) == 0, "READ back (%d)", r);
	CHECK(model_ehci_violations() == v0, "BOT clean");

	/* an unknown command with data in: the device STALLs bulk IN */
	memset(cb, 0, sizeof cb);
	cb[0] = 0xFF;
	wr(USBSTS, STS_ERR | STS_INT);
	mkcbw(cb, 6, 1, 18, 31);
	r = bulk(Q_BOUT, 0, CBWB, 31, 31);
	CHECK(r == 31, "CBW");
	r = bulk(Q_BIN, 1, IBUF, 18, 512);
	CHECK(r == -1 && (halt_tok & TK_HALTED) && !(halt_tok & TK_XACT) &&
	      !(halt_tok & TK_ACTIVE), "STALL halts the qTD (0x%08x)",
	      halt_tok);
	CHECK((r32(qh(Q_BIN) + 24) & (TK_HALTED | TK_ACTIVE)) == TK_HALTED,
	      "QH overlay halted");
	CHECK(rd(USBSTS) & STS_ERR, "USBERRINT on STALL");
	ticks(3);
	CHECK((r32(qh(Q_BIN) + 24) & TK_HALTED), "a halted QH stays halted");
	clear_halt(0x81);
	r = bulk(Q_BIN, 1, CSWB, 13, 13);
	CHECK(r == 13 && mem[CSWB + 12] == 1, "CSW after recovery: failed");
	memset(cb, 0, sizeof cb);
	cb[0] = 0x03;
	cb[4] = 18;
	r = msc_cmd(cb, 6, 1, IBUF, 18, 512);
	CHECK(r == 0 && mem[IBUF + 2] == 5 && mem[IBUF + 12] == 0x20,
	      "sense 05/20 (%d)", r);
	CHECK(model_ehci_violations() == v0, "STALL recovery clean");
}

/* REQUEST SENSE through msc_cmd(): 1 if GOOD with sk/asc/ascq */
static int
sense_is(uint8_t sk, uint8_t asc, uint8_t ascq)
{
	uint8_t cb[16];
	int r;

	memset(cb, 0, sizeof cb);
	cb[0] = 0x03;
	cb[4] = 18;
	memset(mem + IBUF, 0xEE, 18);
	r = msc_cmd(cb, 6, 1, IBUF, 18, 512);
	return r == 0 && mem[IBUF] == 0x70 && mem[IBUF + 2] == sk &&
	       mem[IBUF + 12] == asc && mem[IBUF + 13] == ascq;
}

/*
 * The flaky card reader (model_ehci_msc_flaky) on the BOT disk at
 * (port, hport), which msc_cmd() talks to; img is its image (at least 64
 * blocks).  medium: also the no-medium rule (root-port disks only, the
 * card-reader hook is per root port).
 */
static void
test_flaky(int port, int hport, const uint8_t *img, int medium)
{
	uint8_t cb[16];
	unsigned long v0 = model_ehci_violations();
	int r;

	CHECK(model_ehci_msc_flaky(5, -1, 1, 1, MODEL_MSC_NR_READ, 2, 0xFF,
	      0xFF) == -1 && model_ehci_msc_flaky(port, 3, 1, 1,
	      MODEL_MSC_NR_READ, 2, 0xFF, 0xFF) == -1,
	      "flaky: refused where there is no BOT disk");
	CHECK(model_ehci_msc_flaky(port, hport, 1, 2, MODEL_MSC_NR_READ, 2,
	      0xFF, 0xFF) == 0, "flaky: armed (%d, %d)", port, hport);
	/* INQUIRY does not report the unit attention */
	memset(cb, 0, sizeof cb);
	cb[0] = 0x12;
	cb[4] = 36;
	r = msc_cmd(cb, 6, 1, IBUF, 36, 512);
	CHECK(r == 0 && model_ehci_msc_flaky_ua(port, hport) == 0,
	      "flaky: INQUIRY GOOD, UA still pending (%d)", r);
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);
	CHECK(r == 1 && sense_is(6, 0x28, 0) &&
	      model_ehci_msc_flaky_ua(port, hport) == 1,
	      "flaky: TEST UNIT READY -> UNIT ATTENTION 06/28/00 (%d)", r);
	memset(mem + BBUF, 0, 0x1000);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, BBUF, 4 * 512, 0x1000);
	CHECK(r == 1 && data_stalled && csw_residue == 4 * 512 &&
	      sense_is(2, 0xFF, 0xFF) &&
	      model_ehci_msc_flaky_failed(port, hport) == 1,
	      "flaky: READ(10) #1 CHECK CONDITION, bulk IN STALL, residue "
	      "%u, 02/FF/FF (%d)", csw_residue, r);
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);
	CHECK(r == 0, "flaky: TEST UNIT READY in between GOOD (%d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x25;
	r = msc_cmd(cb, 10, 1, IBUF, 8, 512);
	CHECK(r == 0 && csw_residue == 0, "flaky: READ CAPACITY not in ops: "
	      "GOOD (%d)", r);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, BBUF, 4 * 512, 0x1000);
	CHECK(r == 1 && data_stalled && csw_residue == 4 * 512 &&
	      sense_is(2, 0xFF, 0xFF) &&
	      model_ehci_msc_flaky_failed(port, hport) == 2,
	      "flaky: READ(10) #2 fails 02/FF/FF, residue %u (%d)",
	      csw_residue, r);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, BBUF, 4 * 512, 0x1000);
	CHECK(r == 0 && !data_stalled && csw_residue == 0 &&
	      memcmp(mem + BBUF, img + 30 * 512, 4 * 512) == 0,
	      "flaky: READ(10) #3 GOOD, right data (%d)", r);
	CHECK(model_ehci_msc_flaky_ua(port, hport) == 1 &&
	      model_ehci_msc_flaky_failed(port, hport) == 2,
	      "flaky: counters ua %lu failed %lu",
	      model_ehci_msc_flaky_ua(port, hport),
	      model_ehci_msc_flaky_failed(port, hport));
	/* ua 0, READ CAPACITY only; a new arm replaces the old one */
	CHECK(model_ehci_msc_flaky(port, hport, 0, 5, MODEL_MSC_NR_READ, 2,
	      0xFF, 0xFF) == 0 && model_ehci_msc_flaky(port, hport, 0, 1,
	      MODEL_MSC_NR_CAP, 3, 0x11, 0) == 0, "flaky: re-armed");
	rw10(cb, 0x28, 30, 1);
	r = msc_cmd(cb, 10, 1, BBUF, 512, 0x1000);
	CHECK(r == 0, "flaky: the replaced arm is gone (%d)", r);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x25;
	r = msc_cmd(cb, 10, 1, IBUF, 8, 512);
	CHECK(r == 1 && csw_residue == 8 && sense_is(3, 0x11, 0) &&
	      model_ehci_msc_flaky_failed(port, hport) == 3 &&
	      model_ehci_msc_flaky_ua(port, hport) == 1,
	      "flaky: ua 0, READ CAPACITY fails 03/11/00 at once (%d)", r);
	r = msc_cmd(cb, 10, 1, IBUF, 8, 512);
	CHECK(r == 0, "flaky: READ CAPACITY GOOD again (%d)", r);
	CHECK(model_ehci_violations() == v0, "flaky: clean");
	if (!medium)
		return;

	/* no medium wins: nothing of the arm is used meanwhile */
	CHECK(model_ehci_msc_flaky(port, hport, 1, 1, MODEL_MSC_NR_READ, 2,
	      0xFF, 0xFF) == 0 && model_ehci_msc_medium(port, NULL, 0) == 0,
	      "flaky: armed, medium out");
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);
	CHECK(r == 1 && sense_is(2, 0x3A, 0) &&
	      model_ehci_msc_flaky_ua(port, hport) == 1,
	      "flaky: no medium: TUR 02/3A/00, UA kept (%d)", r);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, BBUF, 4 * 512, 0x1000);
	CHECK(r == 1 && data_stalled && csw_residue == 4 * 512 &&
	      sense_is(2, 0x3A, 0) &&
	      model_ehci_msc_flaky_failed(port, hport) == 3,
	      "flaky: no medium: READ 02/3A/00, not consumed (%d)", r);
	/* medium back: its 06/28/00 first, then the flaky one, then READ */
	CHECK(model_ehci_msc_medium(port, (uint8_t *)img, BLOCKS) == 0,
	      "flaky: medium in");
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);
	CHECK(r == 1 && sense_is(6, 0x28, 0) &&
	      model_ehci_msc_flaky_ua(port, hport) == 1,
	      "flaky: medium-change UA first (%d)", r);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);
	CHECK(r == 1 && sense_is(6, 0x28, 0) &&
	      model_ehci_msc_flaky_ua(port, hport) == 2,
	      "flaky: then the flaky UA (%d)", r);
	rw10(cb, 0x28, 30, 4);
	r = msc_cmd(cb, 10, 1, BBUF, 4 * 512, 0x1000);
	CHECK(r == 1 && csw_residue == 4 * 512 && sense_is(2, 0xFF, 0xFF) &&
	      model_ehci_msc_flaky_failed(port, hport) == 4,
	      "flaky: then the READ fails (%d)", r);
	r = msc_cmd(cb, 10, 1, BBUF, 4 * 512, 0x1000);
	CHECK(r == 0 && memcmp(mem + BBUF, img + 30 * 512, 4 * 512) == 0,
	      "flaky: and reads work again (%d)", r);
	CHECK(model_ehci_violations() == v0, "flaky: no-medium clean");
}

static void
test_doorbell(void)
{
	unsigned long v0 = model_ehci_violations();

	mkqh(Q_X, 0, 9, 0, 64, 0, 1, EPS_HS, 0);
	link_after(Q_BOUT, Q_X);
	ticks(2);
	w32(qh(Q_BOUT), QHL(Q_HEAD));			/* unlink */
	wr(USBCMD, rd(USBCMD) | CMD_IAAD);
	CHECK(rd(USBCMD) & CMD_IAAD, "IAAD reads 1 until IAA");
	ticks(1);
	CHECK((rd(USBSTS) & STS_IAA) && !(rd(USBCMD) & CMD_IAAD) &&
	      model_ehci_iaa() == 1, "IAA (STS 0x%08x)", rd(USBSTS));
	CHECK(model_ehci_irq_level(), "IAA interrupt");
	wr(USBSTS, STS_IAA);
	memset(mem + qh(Q_X), 0xA5, 48);		/* free to reuse now */
	ticks(2);
	CHECK(model_ehci_violations() == v0, "doorbell clean");

	/* reuse before the doorbell */
	mkqh(Q_X, 0, 9, 0, 64, 0, 1, EPS_HS, 0);
	link_after(Q_BOUT, Q_X);
	ticks(2);
	w32(qh(Q_BOUT), QHL(Q_HEAD));
	ticks(1);
	w32(qh(Q_X) + 4, 0x12345678u);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_UNLINK_REUSE) == 1, "reuse before IAA counted");
	CHECK(doorbell(), "doorbell");

	/* two H QHs in the ring */
	mkqh(Q_X, 0, 9, 0, 64, 1, 1, EPS_HS, 0);
	link_after(Q_BOUT, Q_X);
	ticks(2);
	CHECK(V(MODEL_EHCI_V_ASYNC_RING) == 1, "two heads counted");
	w32(qh(Q_BOUT), QHL(Q_HEAD));
	CHECK(doorbell(), "doorbell");

	/* a full-speed QH (it would need a TT) */
	mkqh(Q_X, 0, 9, 0, 64, 0, 1, EPS_FS, 0);
	mkqtd(T_X, LT, LT, tk(P_IN, 8, 0, 0), IBUF);
	w32(qh(Q_X) + 16, TDP(T_X));
	link_after(Q_BOUT, Q_X);
	ticks(2);
	CHECK(V(MODEL_EHCI_V_NOT_HS) == 1, "async FS QH counted once (%lu)",
	      V(MODEL_EHCI_V_NOT_HS));
	w32(qh(Q_BOUT), QHL(Q_HEAD));
	CHECK(doorbell(), "doorbell");
	CHECK(V(MODEL_EHCI_V_UNLINK_REUSE) == 1, "no false reuse");
}

static void
test_periodic(void)
{
	uint8_t b[64], rep[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
	unsigned long v0;
	int r, i;

	/* port 4's device: reset, address 3 */
	port_reset(INT_PORT, 12);
	CHECK(rd(PORTSC(INT_PORT)) & PS_PE, "port 4 enabled");
	w32(qh(Q_CTL) + 4, r32(qh(Q_CTL) + 4) & ~0x7Fu);
	r = ctl(Q_CTL, 0x00, 5, INT_ADDR, 0, 0, NULL);
	CHECK(r == 0 && model_ehci_dev_addr(INT_PORT) == INT_ADDR,
	      "int device SET_ADDRESS");
	w32(qh(Q_CTL) + 4, (r32(qh(Q_CTL) + 4) & ~0x7Fu) | INT_ADDR);
	r = ctl(Q_CTL, 0x80, 6, 0x0200, 0, 64, b);
	CHECK(r == 25 && b[20] == 0x81 && b[21] == 3 && b[24] == 4,
	      "interrupt endpoint 0x81, bInterval 4 (%d)", r);

	/* an IN before SET_CONFIGURATION: no answer, Cerr runs out */
	mkqh(Q_INT, LT, INT_ADDR, 1, 8, 0, 0, EPS_HS, 1u << 30 | 0x01);
	mkqtd(T_INT, LT, LT, tk(P_IN, 8, 0, 1), IBUF);
	w32(qh(Q_INT) + 16, TDP(T_INT));
	fl_fill(QHL(Q_INT));
	wr(USBCMD, rd(USBCMD) | CMD_PSE);
	ticks(1);
	CHECK(rd(USBSTS) & STS_PSS, "periodic on");
	ticks(4);
	CHECK((tok_of(T_INT) & (TK_HALTED | TK_XACT | TK_ACTIVE)) ==
	      (TK_HALTED | TK_XACT) && ((tok_of(T_INT) >> 10) & 3) == 0,
	      "Cerr 3 -> 0, Halted (0x%08x)", tok_of(T_INT));
	CHECK(V(MODEL_EHCI_V_UNCONF_EP) >= 1, "unconfigured endpoint counted");
	recover(Q_INT);
	r = ctl(Q_CTL, 0x00, 9, 1, 0, 0, NULL);
	CHECK(r == 0 && model_ehci_dev_state(INT_PORT) ==
	      MODEL_EHCI_DEV_CONFIGURED, "int device configured");

	/* NAK while no report, then the report */
	v0 = model_ehci_violations();
	wr(USBSTS, 0x3F);
	mkqtd(T_INT, LT, LT, tk(P_IN, 8, 0, 1), IBUF);
	memset(mem + IBUF, 0, 8);
	start(Q_INT, T_INT);
	ticks(3);
	CHECK(tok_of(T_INT) & TK_ACTIVE, "NAK: still active");
	CHECK(!(rd(USBSTS) & STS_INT), "no USBINT yet");
	CHECK(model_ehci_int_push(INT_PORT, rep) == 0, "push");
	ticks(2);
	CHECK(!(tok_of(T_INT) & TK_ACTIVE) && left_of(T_INT) == 0 &&
	      memcmp(mem + IBUF, rep, 8) == 0 && (rd(USBSTS) & STS_INT),
	      "interrupt IN delivered (0x%08x)", tok_of(T_INT));
	CHECK(r32(qh(Q_INT) + 24) & TK_DT, "toggle kept in the QH: 1");
	/* the S-mask: microframe 0 only -> one transaction per frame */
	for (i = 0; i < 3; i++)
		model_ehci_int_push(INT_PORT, rep);
	mkqtd(T_INT, LT, LT, tk(P_IN, 24, 0, 1), IBUF);
	start(Q_INT, T_INT);
	ticks(1);
	/* progress is in the overlay; the qTD is written back at the end */
	CHECK(((r32(qh(Q_INT) + 24) >> 16) & 0x7FFF) == 16 &&
	      left_of(T_INT) == 24, "one packet per frame (overlay 0x%08x)",
	      r32(qh(Q_INT) + 24));
	ticks(2);
	CHECK(!(tok_of(T_INT) & TK_ACTIVE) && left_of(T_INT) == 0,
	      "three frames, three packets");
	CHECK(model_ehci_violations() == v0, "periodic clean");

	/* wrong toggle in the overlay: the HC drops the data */
	/* idle: allowed; the toggle the device does not expect */
	w32(qh(Q_INT) + 24, (r32(qh(Q_INT) + 24) & TK_DT) ^ TK_DT);
	model_ehci_int_push(INT_PORT, rep);
	mkqtd(T_INT, LT, LT, tk(P_IN, 8, 0, 1), IBUF);
	start(Q_INT, T_INT);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_TOGGLE_IN) == 1 && (tok_of(T_INT) & TK_ACTIVE) &&
	      model_ehci_int_pending(INT_PORT) == 0, "toggle-in counted");
	/* take the QH out of the schedule, let a frame pass, rebuild it */
	fl_fill(LT);
	ticks(2);
	v0 = model_ehci_violations();
	mkqh(Q_INT, LT, INT_ADDR, 1, 8, 0, 0, EPS_HS, 1u << 30 | 0x01);
	w32(qh(Q_INT) + 24, TK_DT);
	fl_fill(QHL(Q_INT));
	ticks(2);
	CHECK(model_ehci_violations() == v0, "rebuilt after a frame: clean");

	/* S-mask 0 with work queued; Mult 0 */
	mkqtd(T_INT, LT, LT, tk(P_IN, 8, 0, 1), IBUF);
	w32(qh(Q_INT) + 8, 1u << 30);
	start(Q_INT, T_INT);
	ticks(2);
	CHECK(V(MODEL_EHCI_V_SMASK0) == 1, "S-mask 0 counted");
	w32(qh(Q_INT) + 8, 0x01);
	ticks(2);
	CHECK(V(MODEL_EHCI_V_QTD_BAD) == 1, "Mult 0 counted");
	fl_fill(LT);
	ticks(2);
	/* a full-speed QH and an siTD in the periodic list */
	mkqh(Q_BAD, LT, 7, 1, 8, 0, 0, EPS_FS, 1u << 30 | 0x01);
	fl_fill(QHL(Q_BAD));
	ticks(2);
	CHECK(V(MODEL_EHCI_V_NOT_HS) == 2, "periodic FS QH counted");
	memset(mem + ITDB, 0, 64);
	w32(ITDB, LT);
	fl_fill(bus(ITDB) | 4u);	/* Typ 2: siTD */
	ticks(2);
	CHECK(V(MODEL_EHCI_V_PERIODIC_TYPE) == 1, "siTD counted");
	/* an iTD with no active transaction: walked through, nothing done */
	fl_fill(bus(ITDB));		/* Typ 0: iTD */
	ticks(2);
	CHECK(V(MODEL_EHCI_V_PERIODIC_TYPE) == 1 && model_ehci_itd_txns() == 0,
	      "idle iTD: no violation, no transaction");
	fl_fill(LT);
	wr(USBCMD, rd(USBCMD) & ~CMD_PSE);
	ticks(1);
	CHECK(!(rd(USBSTS) & STS_PSS), "periodic off");
}

static void
test_violations(void)
{
	uint8_t cb[16], b[64];
	uint32_t t;
	int r;

	/* SETUP_BUSY: a SETUP with no data/status stage, then another */
	w32(qh(Q_CTL) + 4, (r32(qh(Q_CTL) + 4) & ~0x7Fu) | MSC_ADDR);
	mksetup(mem + SETUPB, 0x80, 6, 0x0100, 0, 18);
	mkqtd(C0, LT, LT, tk(P_SETUP, 8, 0, 0), SETUPB);
	start(Q_CTL, C0);
	ticks(1);
	r = ctl(Q_CTL, 0x80, 6, 0x0100, 0, 18, b);
	CHECK(r == 18 && V(MODEL_EHCI_V_SETUP_BUSY) == 1, "setup-busy");
	/* TOGGLE_OUT: status OUT with DATA0 */
	r = ctl_x(Q_CTL, 0x80, 6, 0x0100, 0, 18, b, 0, 0);
	CHECK(r == 18 && V(MODEL_EHCI_V_TOGGLE_OUT) == 1, "toggle-out");
	/* STATUS_LEN: status OUT with a byte */
	r = ctl_x(Q_CTL, 0x80, 6, 0x0100, 0, 18, b, 1, 1);
	CHECK(V(MODEL_EHCI_V_STATUS_LEN) == 1, "status-len (%d)", r);
	/* SETUP_BAD: 7-byte SETUP -> no handshake */
	mkqtd(C0, LT, LT, tk(P_SETUP, 7, 0, 0), SETUPB);
	start(Q_CTL, C0);
	ticks(4);
	CHECK(V(MODEL_EHCI_V_SETUP_BAD) >= 1 && (tok_of(C0) & TK_HALTED),
	      "setup-bad");
	recover(Q_CTL);
	/* CTRL_SEQ: IN on ep0 with no request open */
	mkqtd(C0, LT, LT, tk(P_IN, 8, 1, 0), CBUF);
	start(Q_CTL, C0);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_CTRL_SEQ) == 1 && (tok_of(C0) & TK_HALTED),
	      "ctrl-seq");
	recover(Q_CTL);
	/* REQ_STATE: a class request to an interface before configuration
	 * is fine only once configured: SET_INTERFACE to a bad state */
	r = ctl(Q_CTL, 0x00, 5, MSC_ADDR, 0, 0, NULL);	/* while configured */
	CHECK(V(MODEL_EHCI_V_REQ_STATE) == 1, "req-state (%d)", r);
	/* NO_EP: IN to endpoint 3 */
	mkqh(Q_X, 0, MSC_ADDR, 3, 512, 0, 0, EPS_HS, 0);
	mkqtd(T_X, LT, LT, tk(P_IN, 512, 0, 0), IBUF);
	w32(qh(Q_X) + 16, TDP(T_X));
	link_after(Q_BOUT, Q_X);
	ticks(2);
	CHECK(V(MODEL_EHCI_V_NO_EP) >= 1 && (tok_of(T_X) & TK_HALTED), "no-ep");
	w32(qh(Q_BOUT), QHL(Q_HEAD));
	CHECK(doorbell(), "doorbell");
	/* OVERSIZE: MPS 1024 in the QH, 600 bytes out */
	mkqh(Q_OVS, 0, MSC_ADDR, 2, 1024, 0, 0, EPS_HS, 0);
	mkqtd(T_X, LT, LT, tk(P_OUT, 600, 0, 0), BBUF);
	w32(qh(Q_OVS) + 16, TDP(T_X));
	link_after(Q_BOUT, Q_OVS);
	ticks(2);
	CHECK(V(MODEL_EHCI_V_OVERSIZE) >= 1 && (tok_of(T_X) & TK_HALTED),
	      "oversize");
	w32(qh(Q_BOUT), QHL(Q_HEAD));
	CHECK(doorbell(), "doorbell");
	/* QTD_BAD: PID 11 */
	mkqtd(T_X, LT, LT, tk(3, 8, 0, 0), IBUF);
	start(Q_BIN, T_X);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_QTD_BAD) == 2 && (tok_of(T_X) & TK_HALTED),
	      "PID 11 counted");
	recover(Q_BIN);
	/* a buffer running past page 4 */
	mkqtd(T_X, LT, LT, tk(P_IN, 0x5000, 0, 0), BBUF + 0x800);
	memset(cb, 0, sizeof cb);
	cb[0] = 0x28;
	cb[8] = 40;		/* READ(10) of 40 blocks = 20480 bytes */
	mkcbw(cb, 10, 1, 40 * 512, 31);
	CHECK(bulk(Q_BOUT, 0, CBWB, 31, 31) == 31, "CBW");
	start(Q_BIN, T_X);
	ticks(2);
	CHECK(V(MODEL_EHCI_V_QTD_BAD) == 3 && (tok_of(T_X) & TK_DBE),
	      "buffer overrun: Data Buffer Error (0x%08x)", tok_of(T_X));
	recover(Q_BIN);
	/* the disk still has data and a CSW for us: Bulk-Only reset */
	r = ctl(Q_CTL, 0x21, 0xFF, 0, 0, 0, NULL);
	CHECK(r == 0, "BOT reset");
	clear_halt(0x81);
	clear_halt(0x02);

	/* BOT_SEQ + QTD_WRITE + QH_WRITE: an OUT while the disk wants IN,
	 * then software pulls the active qTD out from under the HC */
	memset(cb, 0, sizeof cb);
	cb[0] = 0x12;
	cb[4] = 36;
	mkcbw(cb, 6, 1, 36, 31);
	CHECK(bulk(Q_BOUT, 0, CBWB, 31, 31) == 31, "INQUIRY CBW");
	mkqtd(T_X, LT, LT, tk(P_OUT, 31, 0, 0), CBWB);
	start(Q_BOUT, T_X);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_BOT_SEQ) >= 1 && (tok_of(T_X) & TK_ACTIVE),
	      "bot-seq: NAKed, active");
	w32(qtd(T_X) + 8, 0);
	t = r32(qh(Q_BOUT) + 24);
	w32(qh(Q_BOUT) + 24, t & TK_DT);
	w32(qh(Q_BOUT) + 16, LT);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_QTD_WRITE) == 1 && V(MODEL_EHCI_V_QH_WRITE) == 1,
	      "qtd-write %lu qh-write %lu", V(MODEL_EHCI_V_QTD_WRITE),
	      V(MODEL_EHCI_V_QH_WRITE));
	r = bulk(Q_BIN, 1, IBUF, 36, 512);
	CHECK(r == 36, "INQUIRY data after all (%d)", r);
	r = bulk(Q_BIN, 1, CSWB, 13, 13);
	CHECK(r == 13 && mem[CSWB + 12] == 0, "and its CSW");

	/* BAD_CBW: 30 bytes; recovery by BOT reset + CLEAR_FEATUREs */
	mkcbw(cb, 6, 0, 0, 31);
	CHECK(bulk(Q_BOUT, 0, CBWB, 30, 30) == 30, "short CBW sent");
	CHECK(V(MODEL_EHCI_V_BAD_CBW) == 1, "bad-cbw");
	r = ctl(Q_CTL, 0x21, 0xFF, 0, 0, 0, NULL);
	CHECK(r == 0, "BOT reset");
	clear_halt(0x81);
	clear_halt(0x02);
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);
	CHECK(r == 0, "TEST UNIT READY after the reset recovery (%d)", r);

	/* schedule enable / list writes / doorbell with async off */
	t = rd(USBCMD);
	wr(USBCMD, t & ~CMD_ASE);		/* fine: ASE == ASS */
	wr(USBCMD, t);				/* not fine: ASS still 1 */
	CHECK(V(MODEL_EHCI_V_SCHED_ENABLE) == 1, "schedule-enable");
	ticks(1);
	wr(ALADDR, rd(ALADDR));
	CHECK(V(MODEL_EHCI_V_LIST_WRITE) == 1, "ASYNCLISTADDR while running");
	wr(FRINDEX, 0);
	CHECK(V(MODEL_EHCI_V_LIST_WRITE) == 2, "FRINDEX while running");
	wr(USBCMD, t & ~CMD_ASE);
	ticks(1);
	CHECK(!(rd(USBSTS) & STS_ASS), "async off");
	wr(USBCMD, rd(USBCMD) | CMD_IAAD);
	CHECK(V(MODEL_EHCI_V_DOORBELL_IDLE) == 1, "doorbell-idle");
	ticks(1);
	CHECK(rd(USBSTS) & STS_IAA, "IAA anyway");
	wr(USBSTS, STS_IAA);
	wr(ALADDR, bus(qh(Q_HEAD)));
	wr(USBCMD, t);
	ticks(1);
	CHECK(rd(USBSTS) & STS_ASS, "async on again");
	/* FLR after 1024 frames */
	wr(USBSTS, STS_FLR);
	ticks(1024);
	CHECK(rd(USBSTS) & STS_FLR, "frame list rollover");
	wr(USBSTS, STS_FLR);
}

/* ---- the UVC camera: isochronous IN through iTDs ---------------------- */

#define UVC_PORT	5
#define UVC_ADDR	5
#define ITD0		0x40000u	/* iTDs, 64 bytes apart */
#define ISOB		0x41000u	/* iTD buffer, 24 KiB */
#define ISOB2		0x48000u
#define ITD_ACTIVE	0x80000000u
#define ITD_DBE		0x40000000u
#define ITD_BABBLE	0x20000000u
#define ITD_XACT	0x10000000u
#define ITD_IOC		0x00008000u
#define UVC_SET_CUR	0x01
#define UVC_GET_CUR	0x81
#define UVC_GET_MIN	0x82
#define UVC_GET_MAX	0x83
#define UVC_GET_RES	0x84
#define UVC_GET_LEN	0x85
#define UVC_GET_INFO	0x86
#define UVC_GET_DEF	0x87
#define PU_WI		(MODEL_UVC_ID_PU << 8 | MODEL_UVC_IF_VC)

static void
mkitd(uint32_t o, uint32_t link, int addr, int ep, int in, unsigned mps,
      unsigned mult, uint32_t boff, unsigned per, unsigned ioc_mask)
{
	uint32_t b = bus(boff) & ~0xFFFu;
	unsigned k, pos;

	memset(mem + o, 0, 64);
	w32(o, link);
	for (k = 0; k < 8; k++) {
		pos = k * per;
		w32(o + 4 + 4 * k, ITD_ACTIVE | (uint32_t)per << 16 |
		    (((ioc_mask >> k) & 1) ? ITD_IOC : 0) |
		    (pos >> 12) << 12 | (pos & 0xFFFu));
	}
	for (k = 0; k < 7; k++)
		w32(o + 36 + 4 * k, b + 4096u * k);
	w32(o + 36, r32(o + 36) | (uint32_t)ep << 8 | (uint32_t)addr);
	w32(o + 40, r32(o + 40) | (in ? 0x800u : 0) | mps);
	w32(o + 44, r32(o + 44) | mult);
}

/* the reassembled stream */
static struct {
	int		fmt, frm;
	uint32_t	ival;
	uint8_t		*buf, *ref;
	size_t		cap, len;
	int		in, fid, err, last_idle;
	uint32_t	pts;
	long		start_uf;
	long		first_uf[16];
	unsigned	good, bad, zlps, hdrs, badhdr, alt_bad, xact, other;
	unsigned	eofs, seq_bad;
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
	memset(R.first_uf, 0xff, sizeof R.first_uf);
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
		R.first_uf[n] = R.start_uf;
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

/* one payload as a UVC driver sees it */
static void
r_feed(const uint8_t *p, unsigned len, long uf)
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
	    (p[1] & 0x8C) != 0x8C) {	/* EOH, SCR, PTS */
		R.badhdr++;
		return;
	}
	fid = p[1] & MODEL_UVC_BH_FID;
	if (R.in && fid != R.fid)
		r_finish();		/* FID toggled without an EOF */
	if (!R.in) {
		R.in = 1;
		R.fid = fid;
		R.len = 0;
		R.err = 0;
		R.pts = (uint32_t)p[2] | (uint32_t)p[3] << 8 |
			(uint32_t)p[4] << 16 | (uint32_t)p[5] << 24;
		R.start_uf = uf;
	}
	if (R.len + len - MODEL_UVC_HDR_LEN <= R.cap) {
		memcpy(R.buf + R.len, p + MODEL_UVC_HDR_LEN,
		       len - MODEL_UVC_HDR_LEN);
		R.len += len - MODEL_UVC_HDR_LEN;
	}
	if (p[1] & MODEL_UVC_BH_ERR)
		R.err = 1;
	if (p[1] & MODEL_UVC_BH_EOF) {
		R.eofs++;
		r_finish();
	}
}

static long uf_stamp;

/* nticks frames of one iTD (8 transactions of `per' bytes, IOC on the
   last) to the camera, every payload fed to the reassembler */
static void
iso_run(int nticks, unsigned mps, unsigned mult, unsigned per)
{
	uint32_t tr;
	int t, k;

	for (t = 0; t < nticks; t++) {
		mkitd(ITD0, LT, UVC_ADDR, 1, 1, mps, mult, ISOB, per, 0x80);
		ticks(1);
		for (k = 0; k < 8; k++) {
			tr = r32(ITD0 + 4 + 4u * (unsigned)k);
			if (tr & ITD_ACTIVE)
				R.other++;
			else if (tr & ITD_XACT)
				R.xact++;
			else if (tr & (ITD_BABBLE | ITD_DBE))
				R.other++;
			else
				r_feed(mem + ISOB + (unsigned)k * per,
				       (tr >> 16) & 0xFFFu, uf_stamp + k);
		}
		uf_stamp += 8;
	}
}

static int
uvc(int bm, int req, int val, int idx, int len, uint8_t *data)
{
	return ctl(Q_CTL, bm, req, val, idx, len, data);
}

static void
mkprobe(uint8_t *b, int fmt, int frm, uint32_t ival)
{
	memset(b, 0, MODEL_UVC_PROBE_LEN);
	b[0] = 1;			/* bmHint: dwFrameInterval */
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

/* walk a configuration descriptor: the wMaxPacketSize of each alt of IF 1 */
static int
cfg_alts(const uint8_t *b, int n, unsigned *wmax, int *iad, int *vc, int *fmts)
{
	int i, alt = -1, k = 0, ifn = -1;

	*iad = *vc = *fmts = 0;
	for (i = 0; i + 2 <= n && b[i] >= 2; i += b[i]) {
		if (b[i + 1] == 0x0B && b[i + 2] == 0 && b[i + 3] == 2 &&
		    b[i + 4] == 0x0E && b[i + 5] == 0x03)
			*iad = 1;
		if (b[i + 1] == 4) {
			ifn = b[i + 2];
			alt = b[i + 3];
		}
		if (b[i + 1] == 0x24 && ifn == 0 && b[i + 2] == 0x01 &&
		    b[i + 3] == 0x00 && b[i + 4] == 0x01 &&
		    g32(b + i + 7) == 48000000u && b[i + 12] == 1)
			*vc = 1;
		if (b[i + 1] == 0x24 && ifn == 1 && (b[i + 2] == 0x04 ||
		    b[i + 2] == 0x06))
			(*fmts)++;
		if (b[i + 1] == 5 && ifn == 1 && alt == k + 1 &&
		    b[i + 2] == 0x81 && b[i + 3] == 0x05 && b[i + 6] == 1)
			wmax[k++] = b[i + 4] | b[i + 5] << 8;
	}
	return i == n ? k : -1;
}

static void
test_uvc(void)
{
	static const unsigned hs[5] = { 128, 512, 1024, 0x0C00, 0x1400 };
	static const unsigned fs[4] = { 128, 256, 512, 1023 };
	uint8_t b[1024];
	unsigned wmax[8];
	model_uvc_params_t pp, cp;
	model_uvc_t *cam = NULL;
	unsigned long v0 = model_ehci_violations(), x0;
	int r, iad, vc, fmts, i;
	uint32_t ps;

	CHECK(model_ehci_attach_uvc(UVC_PORT) == 0 &&
	      (cam = model_ehci_uvc(UVC_PORT)) != NULL &&
	      model_uvc_current() == cam && model_uvc_high_speed(cam) == 1,
	      "HS camera on port 6");
	CHECK(model_ehci_uvc(MSC_PORT) == NULL, "no camera on the disk port");
	port_reset(UVC_PORT, 12);
	ps = rd(PORTSC(UVC_PORT));
	CHECK((ps & (PS_PE | PS_CCS)) == (PS_PE | PS_CCS) &&
	      model_ehci_dev_speed(UVC_PORT) == MODEL_EHCI_SPEED_HS &&
	      model_uvc_state(cam) == MODEL_UVC_DEV_DEFAULT,
	      "camera enabled at high speed (0x%08x)", ps);
	w32(qh(Q_CTL) + 4, r32(qh(Q_CTL) + 4) & ~0x7Fu);
	r = uvc(0x80, 6, 0x0100, 0, 64, b);
	CHECK(r == 18 && b[4] == 0xEF && b[5] == 2 && b[6] == 1 &&
	      b[7] == 64 && b[8] == 0xF2 && b[9] == 0x04 && b[10] == 0x71 &&
	      b[11] == 0xB0, "device descriptor: IAD class, 04f2:b071 (%d)",
	      r);
	r = uvc(0x00, 5, UVC_ADDR, 0, 0, NULL);
	CHECK(r == 0 && model_ehci_dev_addr(UVC_PORT) == UVC_ADDR &&
	      model_uvc_address(cam) == UVC_ADDR, "SET_ADDRESS");
	w32(qh(Q_CTL) + 4, (r32(qh(Q_CTL) + 4) & ~0x7Fu) | UVC_ADDR);
	r = uvc(0x80, 6, 0x0200, 0, 9, b);
	CHECK(r == 9 && (b[2] | b[3] << 8) == 421 && b[4] == 2,
	      "config header: wTotalLength 421, 2 interfaces");
	r = uvc(0x80, 6, 0x0200, 0, 512, b);
	CHECK(r == 421 && cfg_alts(b, r, wmax, &iad, &vc, &fmts) == 5 &&
	      memcmp(wmax, hs, sizeof hs) == 0 && iad && vc && fmts == 2,
	      "HS config: IAD, VC header, 2 formats, alts 128..3x1024 (%d)",
	      r);
	r = uvc(0x80, 6, 0x0700, 0, 512, b);
	CHECK(r == 405 && b[1] == 7 && cfg_alts(b, r, wmax, &iad, &vc,
	      &fmts) == 4 && memcmp(wmax, fs, sizeof fs) == 0,
	      "other-speed config: alts 128..1023 (%d)", r);
	r = uvc(0x80, 6, 0x0600, 0, 10, b);
	CHECK(r == 10 && b[1] == 6, "device qualifier");
	r = uvc(0x80, 6, 0x0302, 0x0409, 255, b);
	CHECK(r > 2 && b[1] == 3, "product string");
	r = uvc(0x00, 9, 1, 0, 0, NULL);
	CHECK(r == 0 && model_uvc_state(cam) == MODEL_UVC_DEV_CONFIGURED &&
	      model_ehci_dev_config(UVC_PORT) == 1, "SET_CONFIGURATION");

	/* processing unit: brightness and contrast */
	r = uvc(0xA1, UVC_GET_MIN, 0x0200, PU_WI, 2, b);
	CHECK(r == 2 && b[0] == 0xC0 && b[1] == 0xFF, "brightness MIN -64");
	r = uvc(0xA1, UVC_GET_MAX, 0x0200, PU_WI, 2, b);
	CHECK(r == 2 && b[0] == 64 && b[1] == 0, "brightness MAX 64");
	r = uvc(0xA1, UVC_GET_RES, 0x0200, PU_WI, 2, b);
	CHECK(r == 2 && b[0] == 1, "brightness RES 1");
	r = uvc(0xA1, UVC_GET_DEF, 0x0200, PU_WI, 2, b);
	CHECK(r == 2 && b[0] == 0 && b[1] == 0, "brightness DEF 0");
	r = uvc(0xA1, UVC_GET_INFO, 0x0200, PU_WI, 1, b);
	CHECK(r == 1 && b[0] == 3, "brightness INFO 3");
	r = uvc(0xA1, UVC_GET_LEN, 0x0200, PU_WI, 2, b);
	CHECK(r == 2 && b[0] == 2, "brightness LEN 2");
	b[0] = 0xF6;
	b[1] = 0xFF;				/* -10 */
	r = uvc(0x21, UVC_SET_CUR, 0x0200, PU_WI, 2, b);
	CHECK(r == 2 && model_uvc_brightness(cam) == -10,
	      "SET_CUR brightness -10 (%d)", r);
	memset(b, 0, 4);
	r = uvc(0xA1, UVC_GET_CUR, 0x0200, PU_WI, 2, b);
	CHECK(r == 2 && b[0] == 0xF6 && b[1] == 0xFF, "GET_CUR brightness");
	b[0] = 65;
	b[1] = 0;
	r = uvc(0x21, UVC_SET_CUR, 0x0200, PU_WI, 2, b);
	CHECK(r == -1 && model_uvc_brightness(cam) == -10 &&
	      model_uvc_error_code(cam) == 4, "brightness 65: STALL");
	r = uvc(0xA1, UVC_GET_CUR, 0x0200, 0, 1, b);
	CHECK(r == 1 && b[0] == 4, "request error code 4 (out of range)");
	r = uvc(0xA1, UVC_GET_DEF, 0x0300, PU_WI, 2, b);
	CHECK(r == 2 && b[0] == 32, "contrast DEF 32");
	b[0] = 95;
	b[1] = 0;
	r = uvc(0x21, UVC_SET_CUR, 0x0300, PU_WI, 2, b);
	CHECK(r == 2 && model_uvc_contrast(cam) == 95, "contrast 95");
	r = uvc(0xA1, UVC_GET_CUR, 0x0400, PU_WI, 2, b);
	CHECK(r == -1 && model_uvc_error_code(cam) == 6,
	      "unknown PU selector: STALL, error 6");
	CHECK(model_uvc_violations(cam) == 0, "PU: no camera violations");
	r = uvc(0xA1, UVC_GET_CUR, 0x0200, 9 << 8, 2, b);
	CHECK(r == -1 && model_uvc_violation(cam, MODEL_UVC_V_ADDRESSING) == 1,
	      "entity 9: STALL, addressing violation");

	/* probe / commit: 160x120 YUY2, 400000 -> 333333 */
	mkprobe(b, 1, 3, 400000);
	r = uvc(0x21, UVC_SET_CUR, 0x0100, MODEL_UVC_IF_VS, 26, b);
	CHECK(r == 26, "SET_CUR(PROBE)");
	memset(b, 0, 26);
	r = uvc(0xA1, UVC_GET_CUR, 0x0100, MODEL_UVC_IF_VS, 26, b);
	model_uvc_negotiate(1, 1, 3, 400000, &pp);
	CHECK(r == 26 && b[2] == 1 && b[3] == 3 && g32(b + 4) == 333333 &&
	      g32(b + 18) == 38400 && g32(b + 22) == 1024 &&
	      pp.interval == 333333 && pp.max_payload == 1024 &&
	      pp.max_frame == 38400, "GET_CUR(PROBE): 333333, 38400, 1024");
	r = uvc(0xA1, UVC_GET_MAX, 0x0100, MODEL_UVC_IF_VS, 26, b);
	CHECK(r == 26 && b[3] == 3 && g32(b + 4) == 1000000, "GET_MAX(PROBE)");
	r = uvc(0xA1, UVC_GET_LEN, 0x0100, MODEL_UVC_IF_VS, 2, b);
	CHECK(r == 2 && b[0] == 26, "GET_LEN(PROBE) 26");
	r = uvc(0xA1, UVC_GET_CUR, 0x0100, MODEL_UVC_IF_VS, 34, b);
	CHECK(r == 26 && model_uvc_violation(cam, MODEL_UVC_V_CLASS_LEN) == 1,
	      "wLength 34: 26 bytes, class-len violation");
	mkprobe(b, 7, 1, 333333);
	r = uvc(0x21, UVC_SET_CUR, 0x0200, MODEL_UVC_IF_VS, 26, b);
	CHECK(r == -1 && model_uvc_error_code(cam) == 4,
	      "COMMIT of format 7: STALL");
	mkprobe(b, 1, 3, 400000);
	r = uvc(0x21, UVC_SET_CUR, 0x0200, MODEL_UVC_IF_VS, 26, b);
	CHECK(r == 26 && model_uvc_commit(cam, &cp) == 0 && cp.frame == 3 &&
	      cp.interval == 333333 && cp.max_payload == 1024 &&
	      model_uvc_count(cam, MODEL_UVC_C_COMMITS) == 1, "COMMIT");

	/* stream: alt 3 (1024), 8 transactions per frame */
	r = uvc(0x01, 11, 3, MODEL_UVC_IF_VS, 0, NULL);
	CHECK(r == 0 && model_uvc_alt(cam) == 3 &&
	      model_uvc_streaming(cam) == 1 &&
	      model_uvc_stream_payload(cam) == 1024, "SET_INTERFACE(1, 3)");
	r = uvc(0x81, 10, 0, MODEL_UVC_IF_VS, 1, b);
	CHECK(r == 1 && b[0] == 3, "GET_INTERFACE(1) = 3");
	mkprobe(b, 1, 1, 333333);
	r = uvc(0x21, UVC_SET_CUR, 0x0200, MODEL_UVC_IF_VS, 26, b);
	CHECK(r == -1 && model_uvc_violation(cam,
	      MODEL_UVC_V_COMMIT_STREAMING) == 1, "COMMIT while streaming");
	CHECK(model_uvc_fault_drop(cam, 2) == 0 &&
	      model_uvc_fault_err(cam, 4) == 0, "faults armed");
	memset(mem + ITD0, 0, 64);
	w32(ITD0, LT);
	fl_fill(bus(ITD0));
	wr(USBCMD, rd(USBCMD) | CMD_PSE);
	ticks(1);
	CHECK(rd(USBSTS) & STS_PSS, "periodic on");
	wr(USBSTS, 0x3F);
	x0 = model_ehci_itd_txns();
	r_begin(1, 3, 333333);
	iso_run(180, 1024, 1, 1024);
	CHECK(model_ehci_itd_txns() == x0 + 180 * 8, "every microframe");
	CHECK(rd(USBSTS) & STS_INT, "IOC -> USBINT");
	CHECK(R.good == 4 && R.bad == 2 && R.seq_bad == 0 && R.badhdr == 0 &&
	      R.other == 0, "160x120 YUY2: 4 good, 2 faulted (good %u bad %u "
	      "seq %u hdr %u other %u)", R.good, R.bad, R.seq_bad, R.badhdr,
	      R.other);
	CHECK(R.bad == 2 && R.badf[0].n == 2 && !R.badf[0].err &&
	      R.badf[0].len == 38400 - 1012 && R.xact == 1,
	      "frame 2 short by one payload, a Transaction Error (len %zu "
	      "xact %u)", R.badf[0].len, R.xact);
	CHECK(R.bad == 2 && R.badf[1].n == 4 && R.badf[1].err &&
	      R.badf[1].same, "frame 4: ERR, data intact");
	CHECK(R.first_uf[1] - R.first_uf[0] == 267 &&
	      R.first_uf[2] - R.first_uf[0] == 534 &&
	      R.first_uf[5] - R.first_uf[0] == (5 * 333333 + 1249) / 1250,
	      "pacing: frame n at ceil(n * 266.67) microframes (%ld %ld)",
	      R.first_uf[1] - R.first_uf[0], R.first_uf[2] - R.first_uf[0]);
	CHECK(R.zlps > 100 && R.hdrs > 100 && R.alt_bad == 0 &&
	      (R.zlps == R.hdrs || R.zlps == R.hdrs + 1),
	      "idle: zero-length and header-only alternate (%u %u)", R.zlps,
	      R.hdrs);
	CHECK(model_uvc_count(cam, MODEL_UVC_C_FRAMES_DONE) == 6 &&
	      model_uvc_count(cam, MODEL_UVC_C_DROPPED) == 1 &&
	      model_uvc_count(cam, MODEL_UVC_C_ERR_PAYLOADS) == 1,
	      "camera counters");

	/* high bandwidth: 640x480 YUY2, 3072 per microframe, alt 5 */
	r = uvc(0x01, 11, 0, MODEL_UVC_IF_VS, 0, NULL);
	CHECK(r == 0 && !model_uvc_streaming(cam), "alt 0: stream off");
	mkprobe(b, 1, 1, 333333);
	r = uvc(0x21, UVC_SET_CUR, 0x0200, MODEL_UVC_IF_VS, 26, b) - 26;
	r |= uvc(0x01, 11, 5, MODEL_UVC_IF_VS, 0, NULL);
	CHECK(r == 0 && model_uvc_stream_payload(cam) == 3072,
	      "COMMIT 640x480, alt 5: payload 3072");
	r_begin(1, 1, 333333);
	iso_run(60, 1024, 3, 3072);
	CHECK(R.good == 2 && R.bad == 0 && R.seq_bad == 0 && R.xact == 0 &&
	      R.other == 0, "640x480 YUY2 through 3x1024 (good %u bad %u)",
	      R.good, R.bad);
	x0 = model_uvc_violations(cam);
	iso_run(1, 1024, 1, 1024);
	CHECK(model_uvc_violation(cam, MODEL_UVC_V_ISO_TOKENS) >= 1,
	      "one token for a 3-packet payload: iso-tokens");
	iso_run(40, 1024, 3, 3072);
	CHECK(R.bad == 0 && R.seq_bad == 0 && R.good >= 3,
	      "shorter payloads lose nothing (good %u bad %u)", R.good, R.bad);

	/* MJPEG 320x240 at alt 3 */
	r = uvc(0x01, 11, 0, MODEL_UVC_IF_VS, 0, NULL);
	mkprobe(b, 2, 2, 666666);
	r |= uvc(0x21, UVC_SET_CUR, 0x0200, MODEL_UVC_IF_VS, 26, b) - 26;
	r |= uvc(0x01, 11, 3, MODEL_UVC_IF_VS, 0, NULL);
	CHECK(r == 0 && model_uvc_commit(cam, &cp) == 0 && cp.format == 2 &&
	      cp.max_frame == 76800 && cp.max_payload == 1024,
	      "MJPEG committed");
	r_begin(2, 2, 666666);
	iso_run(200, 1024, 1, 1024);
	CHECK(R.good == 3 && R.bad == 0 && R.seq_bad == 0,
	      "MJPEG frames (good %u bad %u)", R.good, R.bad);
	CHECK(model_ehci_violations() == v0, "streaming: no HC violations");

	/* iTD violations */
	mkitd(ITD0, LT, UVC_ADDR, 2, 1, 1024, 1, ISOB, 1024, 0);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_ITD_EP) == 8 && (r32(ITD0 + 4) >> 28) == 1,
	      "iTD to endpoint 2: itd-ep, Transaction Error");
	mkitd(ITD0, LT, UVC_ADDR, 1, 1, 1024, 0, ISOB, 1024, 0);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_ITD_MULT) == 8, "Mult 0");
	mkitd(ITD0, LT, UVC_ADDR, 1, 1, 1024, 1, ISOB, 1500, 0);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_ITD_LEN) == 8, "Length 1500 > 1 x 1024");
	mkitd(ITD0, LT, UVC_ADDR, 1, 1, 1024, 3, ISOB, 3072, 0);
	w32(ITD0 + 4, (r32(ITD0 + 4) & ~0x7000u) | 0x7000u);	/* PG 7 */
	/* transaction 6: PG 6, offset 2048, 3072 bytes: runs into page 7 */
	w32(ITD0 + 4 + 4 * 6, (r32(ITD0 + 4 + 4 * 6) & ~0x7000u) | 0x6000u);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_ITD_PAGE) == 2 && (r32(ITD0 + 4) >> 28) == 4,
	      "past page 6: itd-page, Data Buffer Error (%lu)",
	      V(MODEL_EHCI_V_ITD_PAGE));
	/* two 3x1024 reservations in one microframe: 6384 > 6000 */
	mkitd(ITD0, bus(ITD0 + 64), UVC_ADDR, 1, 1, 1024, 3, ISOB, 3072, 0);
	mkitd(ITD0 + 64, LT, 99, 1, 1, 1024, 3, ISOB2, 3072, 0);
	ticks(1);
	CHECK(V(MODEL_EHCI_V_P_OVERCOMMIT) == 8 &&
	      (r32(ITD0 + 64 + 4) >> 28) == 1,
	      "overcommitted microframes counted; nobody at 99: XactErr");
	fl_fill(LT);
	wr(USBCMD, rd(USBCMD) & ~CMD_PSE);
	ticks(1);
	r = uvc(0x01, 11, 0, MODEL_UVC_IF_VS, 0, NULL);
	CHECK(r == 0 && model_uvc_violation(cam, MODEL_UVC_V_ADDRESSING) == 1 &&
	      model_uvc_violation(cam, MODEL_UVC_V_CLASS_LEN) == 1 &&
	      model_uvc_violation(cam, MODEL_UVC_V_COMMIT_STREAMING) == 1 &&
	      model_uvc_violations(cam) ==
	      3 + model_uvc_violation(cam, MODEL_UVC_V_ISO_TOKENS),
	      "camera violations: only the deliberate ones");
	for (i = 0; i < MODEL_UVC_V_N; i++)
		if (model_uvc_violation(cam, i))
			printf("  uvc %s=%lu\n", model_uvc_violation_name(i),
			       model_uvc_violation(cam, i));
	model_ehci_dump(stdout);
	model_ehci_detach(UVC_PORT);
	CHECK(model_ehci_uvc(UVC_PORT) == NULL &&
	      model_uvc_current() == NULL, "camera unplugged and freed");
	wr(PORTSC(UVC_PORT), PS_PP | PS_CSC);
	w32(qh(Q_CTL) + 4, (r32(qh(Q_CTL) + 4) & ~0x7Fu) | MSC_ADDR);
	free(R.buf);
	free(R.ref);
	R.buf = R.ref = NULL;
}

/* ---- the high-speed hub, its TT and split transactions ------------------- */

#define HUB_PORT	5
#define HUB_ADDR	10
#define FSD_ADDR	11	/* FS disk, hub port 1 */
#define KBD_ADDR	12	/* LS (later FS) keyboard, hub port 2 */
#define HSD_ADDR	13	/* HS disk, hub port 3 */
#define QH_C		0x08000000u
#define EPS_LS		1u
#define TK_SPLITX	0x02u
#define TK_MMF		0x04u
#define TT(k)		model_ehci_tt_count(MODEL_EHCI_TT_##k)

static uint8_t *image2;

static void
setaddr(int q, int a)
{
	w32(qh(q) + 4, (r32(qh(q) + 4) & ~0x7Fu) | (uint32_t)a);
}

/* a split QH (EPS FS/LS) through the hub's TT, hub port `port' (1..4) */
static void
mksplit(int i, uint32_t hlink, int addr, int ep, int mps, int eps, int dtc,
	int cflag, int port, unsigned smask, unsigned cmask)
{
	mkqh(i, hlink, addr, ep, mps, 0, dtc, eps, (smask ? 1u << 30 : 0) |
	     (uint32_t)port << 23 | (uint32_t)HUB_ADDR << 16 |
	     (cmask & 0xFFu) << 8 | (smask & 0xFFu));
	if (cflag)
		w32(qh(i) + 4, r32(qh(i) + 4) | QH_C);
}

/* hub class request helpers */
static int
hub_port_feature(int set, int feature, int port)
{
	return ctl(Q_CTL, 0x23, set ? 3 : 1, feature, port, 0, NULL);
}

static uint32_t
hub_port_get(int port)
{
	uint8_t b[4];
	int r = ctl(Q_CTL, 0xA3, 0, 0, port, 4, b);

	return r == 4 ? (uint32_t)b[0] | (uint32_t)b[1] << 8 |
	       (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24 : 0xFFFFFFFFu;
}

/* arm the status-change endpoint's qTD */
static void
hub_arm(void)
{
	mem[HBUF] = 0;
	mkqtd(T_HUB, LT, LT, tk(P_IN, 1, 0, 1), HBUF);
	start(Q_HUBI, T_HUB);
}

/* the keyboard's interrupt qTD */
static void
kbd_arm(void)
{
	memset(mem + KBUF, 0, 8);
	mkqtd(T_K, LT, LT, tk(P_IN, 8, 0, 1), KBUF);
	start(Q_KINT, T_K);
}

static void
hub_port_reset(int port)
{
	CHECK(hub_port_feature(1, 4, port) == 0, "SetPortFeature(RESET) %d",
	      port);
	CHECK(hub_port_get(port) & 0x0010, "port %d in reset", port);
	ticks(20);
	CHECK((hub_port_get(port) & 0x00100012u) == 0x00100002u,
	      "port %d: enabled, C_PORT_RESET (0x%08x)", port,
	      hub_port_get(port));
	CHECK(hub_port_feature(0, 20, port) == 0, "clear C_PORT_RESET");
}

static void
test_hub(void)
{
	static const uint8_t rep1[8] = { 0, 0, 4, 0, 0, 0, 0, 0 };
	uint8_t b[256], cb[16];
	unsigned long v0, a0, a1, a2;
	uint32_t ps;
	int r, i;

	v0 = model_ehci_violations();
	for (i = 0; i < 64 * 512; i++)
		image2[i] = (uint8_t)(i * 29 + 3);

	/* ---- the hub on root port 6: reset, high speed, enumeration ---- */
	CHECK(model_ehci_attach_hub(HUB_PORT) == 0, "attach hub");
	CHECK(model_ehci_attach_hub(HUB_PORT) == -1, "occupied");
	wr(PORTSC(HUB_PORT), PS_PP | PS_CSC);
	port_reset(HUB_PORT, 12);
	CHECK((rd(PORTSC(HUB_PORT)) & (PS_PE | PS_CCS)) == (PS_PE | PS_CCS),
	      "hub enabled: high speed (0x%08x)", rd(PORTSC(HUB_PORT)));
	setaddr(Q_CTL, 0);
	r = ctl(Q_CTL, 0x80, 6, 0x0100, 0, 18, b);
	CHECK(r == 18 && b[4] == 9 && b[6] == 1 && b[2] == 0 && b[3] == 2,
	      "hub device descriptor: class 9, protocol 1 single TT (%d)", r);
	r = ctl(Q_CTL, 0x00, 5, HUB_ADDR, 0, 0, NULL);
	setaddr(Q_CTL, HUB_ADDR);
	CHECK(r == 0 && model_ehci_dev_addr(HUB_PORT) == HUB_ADDR,
	      "hub SET_ADDRESS");
	r = ctl(Q_CTL, 0x80, 6, 0x0200, 0, 255, b);
	CHECK(r == 25 && b[20] == 0x81 && b[21] == 3 && b[22] == 1 &&
	      b[24] == 12, "hub config: 0x81 interrupt, 1 byte, bInterval 12");
	r = ctl(Q_CTL, 0x80, 6, 0x0600, 0, 10, b);
	CHECK(r == 10 && b[4] == 9, "hub qualifier");
	r = ctl(Q_CTL, 0xA0, 6, 0x2900, 0, 9, b);
	CHECK(r == 9 && b[1] == 0x29 && b[2] == 4 && b[3] == 0x29 &&
	      b[5] == 50, "hub descriptor in Address state: 4 ports, TT "
	      "think time 16 (%d)", r);
	r = ctl(Q_CTL, 0x00, 9, 1, 0, 0, NULL);
	CHECK(r == 0 && model_ehci_hub_configured(HUB_PORT) == 1,
	      "hub configured");

	/* the status change endpoint: NAK while nothing changed */
	mkqh(Q_HUBI, LT, HUB_ADDR, 1, 1, 0, 0, EPS_HS, 1u << 30 | 0x01);
	fl_fill(QHL(Q_HUBI));
	wr(USBCMD, rd(USBCMD) | CMD_PSE);
	hub_arm();
	ticks(3);
	CHECK(rd(USBSTS) & STS_PSS, "periodic on");
	CHECK(tok_of(T_HUB) & TK_ACTIVE, "hub status endpoint NAKs");

	/* devices on ports 1..3, then port power */
	CHECK(model_ehci_hub_attach_msc(HUB_PORT, 0, image2, 64) == 0 &&
	      model_ehci_hub_attach_kbd(HUB_PORT, 1, 1) == 0 &&
	      model_ehci_hub_attach_hs_msc(HUB_PORT, 2, image, BLOCKS) == 0,
	      "attach below the hub");
	CHECK(model_ehci_hub_attach_kbd(HUB_PORT, 4, 0) == -1 &&
	      model_ehci_hub_attach_kbd(HUB_PORT, 0, 0) == -1, "bad hport");
	CHECK(model_ehci_hub_port_status(HUB_PORT, 0) == 0, "unpowered");
	for (i = 1; i <= 4; i++)
		CHECK(hub_port_feature(1, 8, i) == 0, "PORT_POWER %d", i);
	ticks(10);
	CHECK(tok_of(T_HUB) & TK_ACTIVE, "inside power-good: no change yet");
	ticks(50);
	CHECK(!(tok_of(T_HUB) & TK_ACTIVE) && (mem[HBUF] & 0x02),
	      "status change: port 1 (0x%02x)", mem[HBUF]);
	hub_arm();				/* level-triggered */
	ticks(2);
	CHECK(!(tok_of(T_HUB) & TK_ACTIVE) && mem[HBUF] == 0x0E,
	      "status change bitmap 0x%02x (ports 1-3)", mem[HBUF]);
	CHECK(hub_port_get(1) == 0x00010101u && hub_port_get(2) == 0x00010301u
	      && hub_port_get(3) == 0x00010101u && hub_port_get(4) == 0x0100u,
	      "port status: connected, LS on port 2 (0x%08x)",
	      hub_port_get(2));
	for (i = 1; i <= 3; i++)
		hub_port_feature(0, 16, i);	/* C_PORT_CONNECTION */
	hub_arm();
	ticks(2);
	CHECK(tok_of(T_HUB) & TK_ACTIVE, "changes acknowledged: NAK again");

	/* ---- the FS disk on port 1, through FS splits ---- */
	hub_port_reset(1);
	CHECK(model_ehci_hub_port_resets(HUB_PORT, 0) == 1 &&
	      model_ehci_hub_dev_state(HUB_PORT, 0) == MODEL_EHCI_DEV_DEFAULT,
	      "FS disk in Default");
	CHECK(!(tok_of(T_HUB) & TK_ACTIVE) && mem[HBUF] == 0x02,
	      "C_PORT_RESET seen on the status endpoint (0x%02x)", mem[HBUF]);
	hub_arm();
	mksplit(Q_SCTL, r32(qh(Q_BOUT)), 0, 0, 64, EPS_FS, 1, 1, 1, 0, 0);
	mksplit(Q_SBIN, QHL(Q_SCTL), FSD_ADDR, 1, 64, EPS_FS, 0, 0, 1, 0, 0);
	mksplit(Q_SBOUT, QHL(Q_SBIN), FSD_ADDR, 2, 64, EPS_FS, 0, 0, 1, 0, 0);
	w32(qh(Q_BOUT), QHL(Q_SBOUT));
	a0 = TT(SSPLIT);
	r = ctl(Q_SCTL, 0x80, 6, 0x0100, 0, 64, b);
	CHECK(r == 18 && b[7] == 64 && b[10] == 0x18,
	      "FS disk device descriptor through splits (%d)", r);
	CHECK(TT(SSPLIT) > a0 && TT(CSPLIT) > TT(SSPLIT) - a0 && TT(NYET) > 0
	      && TT(DOWNSTREAM) > 0, "splits: ss %lu cs %lu nyet %lu",
	      TT(SSPLIT), TT(CSPLIT), TT(NYET));
	r = ctl(Q_SCTL, 0x00, 5, FSD_ADDR, 0, 0, NULL);
	setaddr(Q_SCTL, FSD_ADDR);
	CHECK(r == 0 && model_ehci_hub_dev_addr(HUB_PORT, 0) == FSD_ADDR,
	      "FS disk SET_ADDRESS");
	r = ctl(Q_SCTL, 0x80, 6, 0x0200, 0, 255, b);
	CHECK(r == 32 && b[22] == 64 && b[23] == 0 && b[29] == 64,
	      "FS disk config: bulk 64 (%d)", r);
	r = ctl(Q_SCTL, 0x80, 6, 0x0600, 0, 10, b);
	CHECK(r == -1 && !(halt_tok & TK_XACT), "FS-only: qualifier STALLs");
	r = ctl(Q_SCTL, 0x00, 9, 1, 0, 0, NULL);
	CHECK(r == 0 && model_ehci_hub_dev_config(HUB_PORT, 0) == 1,
	      "FS disk configured");
	r = ctl(Q_SCTL, 0xA1, 0xFE, 0, 0, 1, b);
	CHECK(r == 1 && b[0] == 0, "GET_MAX_LUN through a split");

	/* BOT through FS bulk splits */
	mq_ctl = Q_SCTL;
	mq_bin = Q_SBIN;
	mq_bout = Q_SBOUT;
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);
	CHECK(r == 1, "FS disk: power-on UNIT ATTENTION (%d)", r);
	cb[0] = 0x03;
	cb[4] = 18;
	r = msc_cmd(cb, 6, 1, IBUF, 18, 512);
	CHECK(r == 0 && mem[IBUF + 2] == 6 && mem[IBUF + 12] == 0x29 &&
	      model_ehci_hub_msc_ua_reported(HUB_PORT, 0) == 1,
	      "REQUEST SENSE 06/29 (%d)", r);
	memset(mem + BBUF, 0, 0x4000);
	rw10(cb, 0x28, 20, 8);
	r = msc_cmd(cb, 10, 1, BBUF, 8 * 512, 0x1000);
	CHECK(r == 0 && memcmp(mem + BBUF, image2 + 20 * 512, 8 * 512) == 0,
	      "READ(10) 8 blocks through FS bulk splits (%d)", r);
	CHECK(model_ehci_violations() == v0, "hub + FS disk clean");

	/* ---- injected TT faults on the async splits ---- */
	a0 = TT(SSPLIT_NAK);
	model_ehci_tt_fault(MODEL_EHCI_TT_F_SSPLIT_NAK, 3);
	r = ctl(Q_SCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2 && TT(SSPLIT_NAK) - a0 == 3, "start-split NAKed x3, "
	      "retried (%d, %lu)", r, TT(SSPLIT_NAK) - a0);
	a0 = TT(NYET);
	model_ehci_tt_fault(MODEL_EHCI_TT_F_NYET, 5);
	r = ctl(Q_SCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2 && TT(NYET) - a0 >= 5, "extra NYETs (%d, %lu)", r,
	      TT(NYET) - a0);
	a0 = TT(ERR);
	model_ehci_tt_fault(MODEL_EHCI_TT_F_ERR, 2);
	r = ctl(Q_SCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2 && TT(ERR) - a0 == 2 && (tok_of(C0) & TK_XACT) &&
	      ((tok_of(C0) >> 10) & 3) == 1, "ERR x2 within Cerr: SETUP "
	      "retired with XactErr, Cerr 1 (0x%08x)", tok_of(C0));
	wr(USBSTS, STS_ERR | STS_INT);
	a0 = TT(ERR);
	model_ehci_tt_fault(MODEL_EHCI_TT_F_ERR, 3);
	r = ctl(Q_SCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == -1 && TT(ERR) - a0 == 3 && (halt_tok & TK_XACT) &&
	      ((halt_tok >> 10) & 3) == 0 && (rd(USBSTS) & STS_ERR),
	      "ERR x3: Cerr exhausted, halted with XactErr (0x%08x)",
	      halt_tok);
	/* CLEAR_TT_BUFFER for the control endpoint, then it works again */
	r = ctl(Q_CTL, 0x23, 8, FSD_ADDR << 4, 1, 0, NULL);
	CHECK(r == 0 && TT(CLEAR) == 1, "CLEAR_TT_BUFFER");
	r = ctl(Q_SCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2, "control after the clear (%d)", r);

	/* ---- a forced STALL in the BOT data stage ---- */
	CHECK(model_ehci_stall_ep(HUB_PORT, 0, 0x83, 0) == -1 &&
	      model_ehci_stall_ep(HUB_PORT, 0, 0x00, 0) == -1,
	      "stall hook: bad endpoints refused");
	CHECK(model_ehci_stall_ep(HUB_PORT, 0, 0x81, 2) == 0, "stall hook");
	memset(mem + BBUF, 0, 0x1000);
	rw10(cb, 0x28, 40, 4);
	r = msc_cmd(cb, 10, 1, BBUF, 4 * 512, 0x1000);
	CHECK(r == 1 && data_stalled && csw_residue == 4 * 512 - 128 &&
	      memcmp(mem + BBUF, image2 + 40 * 512, 128) == 0,
	      "STALL after 2 packets: CSW status 1, residue %u (%d)",
	      csw_residue, r);
	CHECK(model_ehci_stalls_given(HUB_PORT, 0) >= 1 &&
	      model_ehci_halts_cleared(HUB_PORT, 0) == 1, "stalls %lu "
	      "cleared %lu", model_ehci_stalls_given(HUB_PORT, 0),
	      model_ehci_halts_cleared(HUB_PORT, 0));
	memset(cb, 0, sizeof cb);
	cb[0] = 0x03;
	cb[4] = 18;
	r = msc_cmd(cb, 6, 1, IBUF, 18, 512);
	CHECK(r == 0 && mem[IBUF + 2] == 0x0B && mem[IBUF + 12] == 0 &&
	      mem[IBUF + 13] == 0, "sense ABORTED COMMAND 0B/00/00 (%d)", r);
	rw10(cb, 0x28, 40, 4);
	r = msc_cmd(cb, 10, 1, BBUF, 4 * 512, 0x1000);
	CHECK(r == 0 && !data_stalled && memcmp(mem + BBUF, image2 + 40 *
	      512, 4 * 512) == 0, "READ after the recovery, DATA0 (%d)", r);
	/* and on bulk OUT, during a WRITE: the CBW is a packet too */
	CHECK(model_ehci_stall_ep(HUB_PORT, 0, 0x02, 2) == 0, "stall OUT");
	for (i = 0; i < 1024; i++)
		mem[BBUF + (unsigned)i] = (uint8_t)(i ^ 0x5A);
	rw10(cb, 0x2A, 50, 2);
	r = msc_cmd(cb, 10, 0, BBUF, 2 * 512, 0x1000);
	CHECK(r == 1 && data_stalled && csw_residue == 1024 - 64 &&
	      model_ehci_halts_cleared(HUB_PORT, 0) == 2,
	      "STALL on bulk OUT: status 1, residue %u (%d)", csw_residue, r);
	memset(cb, 0, sizeof cb);
	r = msc_cmd(cb, 6, 0, 0, 0, 512);
	CHECK(r == 0, "TEST UNIT READY after the OUT stall (%d)", r);
	test_flaky(HUB_PORT, 0, image2, 0);	/* FS disk behind the hub */
	mq_ctl = Q_CTL;
	mq_bin = Q_BIN;
	mq_bout = Q_BOUT;
	CHECK(model_ehci_violations() == v0, "faults and stalls clean");

	/* ---- the HS disk on port 3: no split ---- */
	hub_port_reset(3);
	CHECK(hub_port_get(3) & 0x0400, "PORT_HIGH_SPEED");
	setaddr(Q_CTL, 0);
	r = ctl(Q_CTL, 0x80, 6, 0x0100, 0, 64, b);
	CHECK(r == 18 && b[10] == 0x12, "HS disk behind the hub (%d)", r);
	r = ctl(Q_CTL, 0x00, 5, HSD_ADDR, 0, 0, NULL);
	CHECK(r == 0 && model_ehci_hub_dev_addr(HUB_PORT, 2) == HSD_ADDR &&
	      model_ehci_hub_dev_speed(HUB_PORT, 2) == MODEL_EHCI_SPEED_HS,
	      "HS disk addressed");
	/* suspend, resume, disable on the hub port */
	setaddr(Q_CTL, HUB_ADDR);
	CHECK(hub_port_feature(1, 2, 3) == 0 && (hub_port_get(3) & 0x0004),
	      "port 3 suspended");
	setaddr(Q_CTL, HSD_ADDR);
	r = ctl(Q_CTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == -1 && (halt_tok & TK_XACT), "suspended: no answer");
	setaddr(Q_CTL, HUB_ADDR);
	CHECK(hub_port_feature(0, 2, 3) == 0, "ClearPortFeature(SUSPEND)");
	ticks(25);
	ps = hub_port_get(3);
	CHECK((ps & 0x00040004u) == 0x00040000u, "resumed, C_PORT_SUSPEND "
	      "(0x%08x)", ps);
	hub_port_feature(0, 18, 3);
	setaddr(Q_CTL, HSD_ADDR);
	r = ctl(Q_CTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2, "HS disk answers again (%d)", r);
	setaddr(Q_CTL, HUB_ADDR);
	CHECK(hub_port_feature(0, 1, 3) == 0 && !(hub_port_get(3) & 0x0002),
	      "ClearPortFeature(PORT_ENABLE)");
	wr(USBSTS, STS_ERR | STS_INT);

	/* ---- the LS keyboard on port 2 ---- */
	hub_port_reset(2);
	CHECK((hub_port_get(2) & 0x0603) == 0x0203, "LS enabled");
	mksplit(Q_KCTL, r32(qh(Q_BOUT)), 0, 0, 8, EPS_LS, 1, 1, 2, 0, 0);
	w32(qh(Q_BOUT), QHL(Q_KCTL));
	r = ctl(Q_KCTL, 0x80, 6, 0x0100, 0, 18, b);
	CHECK(r == 18 && b[7] == 8 && b[2] == 0x10, "LS keyboard descriptor "
	      "in 8-byte LS splits (%d)", r);
	r = ctl(Q_KCTL, 0x00, 5, KBD_ADDR, 0, 0, NULL);
	setaddr(Q_KCTL, KBD_ADDR);
	CHECK(r == 0 && model_ehci_hub_dev_addr(HUB_PORT, 1) == KBD_ADDR,
	      "keyboard SET_ADDRESS");
	r = ctl(Q_KCTL, 0x80, 6, 0x0200, 0, 255, b);
	CHECK(r == 34 && b[14] == 3 && b[15] == 1 && b[16] == 1 &&
	      b[29] == 0x81 && b[31] == 8 && b[33] == 10,
	      "keyboard config: HID boot, 0x81 8 bytes, bInterval 10 (%d)",
	      r);
	r = ctl(Q_KCTL, 0x00, 9, 1, 0, 0, NULL);
	CHECK(r == 0, "keyboard configured");
	r = ctl(Q_KCTL, 0x21, 0x0B, 0, 0, 0, NULL);
	CHECK(r == 0, "SET_PROTOCOL boot");
	b[0] = 0x02;
	r = ctl(Q_KCTL, 0x21, 0x09, 0x0200, 0, 1, b);
	CHECK(r == 1 && model_ehci_hub_kbd_leds(HUB_PORT, 1) == 2,
	      "SET_REPORT LEDs (%d)", r);

	/* the periodic interrupt split: S-mask uframe 0, C-mask 2..4 */
	mksplit(Q_KINT, LT, KBD_ADDR, 1, 8, EPS_LS, 0, 0, 2, 0x01, 0x1C);
	w32(qh(Q_HUBI), QHL(Q_KINT));
	kbd_arm();
	a0 = TT(SSPLIT);
	a1 = TT(CSPLIT);
	ticks(4);
	CHECK((tok_of(T_K) & TK_ACTIVE) && TT(SSPLIT) - a0 == 4 &&
	      TT(CSPLIT) - a1 == 4, "no report: one start-split, one "
	      "complete-split (NAK) per frame (%lu %lu)", TT(SSPLIT) - a0,
	      TT(CSPLIT) - a1);
	CHECK(model_ehci_hub_kbd_press(HUB_PORT, 1, rep1) == 0, "press");
	ticks(2);
	CHECK(!(tok_of(T_K) & (TK_ACTIVE | TK_MMF | TK_XACT)) &&
	      left_of(T_K) == 0 && memcmp(mem + KBUF, rep1, 8) == 0,
	      "report through the periodic split (0x%08x)", tok_of(T_K));
	CHECK(r32(qh(Q_KINT) + 24) & TK_DT, "toggle in the QH: 1");
	/* a missed complete-split microframe */
	kbd_arm();
	a0 = TT(MISSED);
	model_ehci_tt_fault(MODEL_EHCI_TT_F_MISSED, 1);
	model_ehci_hub_kbd_press(HUB_PORT, 1, rep1);
	ticks(1);
	CHECK((tok_of(T_K) & TK_ACTIVE) && TT(MISSED) - a0 == 1 &&
	      (r32(qh(Q_KINT) + 24) & (TK_MMF | TK_SPLITX)) == TK_MMF,
	      "missed microframe: Missed Micro-Frame, restart (0x%08x)",
	      r32(qh(Q_KINT) + 24));
	ticks(1);
	CHECK(!(tok_of(T_K) & TK_ACTIVE) && (tok_of(T_K) & TK_MMF) &&
	      !(tok_of(T_K) & TK_HALTED) && memcmp(mem + KBUF, rep1, 8) == 0
	      && model_ehci_hub_kbd_pending(HUB_PORT, 1) == 0,
	      "retried next frame, report not lost (0x%08x)", tok_of(T_K));
	/* ERR on the periodic complete-split, recovered */
	kbd_arm();
	model_ehci_tt_fault(MODEL_EHCI_TT_F_ERR, 1);
	model_ehci_hub_kbd_press(HUB_PORT, 1, rep1);
	ticks(3);
	CHECK(!(tok_of(T_K) & TK_ACTIVE) && (tok_of(T_K) & TK_XACT) &&
	      ((tok_of(T_K) >> 10) & 3) == 2 && left_of(T_K) == 0,
	      "periodic ERR within Cerr (0x%08x)", tok_of(T_K));
	/* a C-mask that does not reach the result: only Y+2, and the
	 * result held back (NYET) -> MMF, Cerr down, halted */
	w32(qh(Q_KINT) + 8, (r32(qh(Q_KINT) + 8) & ~0xFF00u) | 0x0400u);
	kbd_arm();
	model_ehci_tt_fault(MODEL_EHCI_TT_F_NYET, 3);
	model_ehci_hub_kbd_press(HUB_PORT, 1, rep1);
	ticks(4);
	CHECK((tok_of(T_K) & (TK_ACTIVE | TK_HALTED | TK_MMF | TK_XACT)) ==
	      (TK_HALTED | TK_MMF) && ((tok_of(T_K) >> 10) & 3) == 0 &&
	      model_ehci_hub_kbd_pending(HUB_PORT, 1) == 1,
	      "C-mask too short: MMF x3, halted, report kept (0x%08x)",
	      tok_of(T_K));
	w32(qh(Q_KINT) + 8, (r32(qh(Q_KINT) + 8) & ~0xFF00u) | 0x1C00u);
	recover(Q_KINT);
	kbd_arm();
	ticks(2);
	CHECK(!(tok_of(T_K) & TK_ACTIVE) && memcmp(mem + KBUF, rep1, 8) == 0,
	      "C-mask fixed: report delivered");
	CHECK(model_ehci_violations() == v0, "keyboard clean");

	/* ---- unplug / replug on hub port 2 ---- */
	w32(qh(Q_HUBI), LT);			/* keyboard QH out */
	hub_arm();
	ticks(2);
	model_ehci_hub_detach(HUB_PORT, 1);
	ticks(2);
	CHECK(!(tok_of(T_HUB) & TK_ACTIVE) && mem[HBUF] == 0x04,
	      "unplug on the status endpoint (0x%02x)", mem[HBUF]);
	ps = hub_port_get(2);
	CHECK(ps == 0x00010100u && model_ehci_hub_dev_state(HUB_PORT, 1) ==
	      -1, "port 2 after unplug 0x%08x", ps);
	hub_port_feature(0, 16, 2);
	CHECK(model_ehci_hub_attach_kbd(HUB_PORT, 1, 0) == 0, "replug FS");
	ps = hub_port_get(2);
	CHECK(ps == 0x00010101u, "FS keyboard connected 0x%08x", ps);
	hub_port_feature(0, 16, 2);
	hub_port_reset(2);
	w32(qh(Q_KCTL) + 4, (r32(qh(Q_KCTL) + 4) & ~0x307Fu) | EPS_FS << 12);
	r = ctl(Q_KCTL, 0x80, 6, 0x0100, 0, 18, b);
	CHECK(r == 18 && model_ehci_hub_dev_speed(HUB_PORT, 1) ==
	      MODEL_EHCI_SPEED_FS, "FS keyboard through FS splits (%d)", r);
	r = ctl(Q_KCTL, 0x00, 5, KBD_ADDR, 0, 0, NULL);
	setaddr(Q_KCTL, KBD_ADDR);
	CHECK(r == 0, "FS keyboard addressed");

	/* ---- the TT requests ---- */
	r = ctl(Q_CTL, 0xA3, 10, 0, 1, 4, b);
	CHECK(r == 4 && TT(GET_STATE) == 1, "GET_TT_STATE (%d)", r);
	r = ctl(Q_CTL, 0x23, 11, 0, 1, 0, NULL);
	CHECK(r == 0 && TT(STOP) == 1, "STOP_TT");
	a0 = TT(NORESP);
	r = ctl(Q_KCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == -1 && (halt_tok & TK_XACT) && TT(NORESP) - a0 == 3,
	      "stopped TT: no answer, Cerr out (%d)", r);
	r = ctl(Q_CTL, 0x23, 9, 0, 1, 0, NULL);
	CHECK(r == 0 && TT(RESET) == 1, "RESET_TT");
	r = ctl(Q_KCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2, "TT running again (%d)", r);
	r = ctl(Q_CTL, 0x23, 9, 0, 2, 0, NULL);
	CHECK(r == -1 && !(halt_tok & TK_XACT), "RESET_TT TT_port 2: STALL");
	wr(USBSTS, 0x3F);

	/* ---- the new violation kinds ---- */
	/* hub port 0 / 5; PORT_RESET on an unpowered port */
	r = ctl(Q_CTL, 0xA3, 0, 0, 5, 4, b);
	CHECK(r == -1 && V(MODEL_EHCI_V_HUB_PORT) == 1, "hub-port");
	CHECK(hub_port_feature(0, 8, 4) == 0, "port 4 power off");
	hub_port_feature(1, 4, 4);
	CHECK(V(MODEL_EHCI_V_HUB_UNPOWERED) == 1, "hub-unpowered");
	hub_port_feature(1, 8, 4);
	/* Hub Addr naming a device that is not a hub: no TT */
	a0 = V(MODEL_EHCI_V_NOT_HS);
	mksplit(Q_V, LT, FSD_ADDR, 0, 64, EPS_FS, 1, 1, 1, 0, 0);
	w32(qh(Q_V) + 8, (r32(qh(Q_V) + 8) & ~0x007F0000u) | MSC_ADDR << 16);
	mkqtd(T_V, LT, LT, tk(P_IN, 8, 1, 0), IBUF);
	w32(qh(Q_V) + 16, TDP(T_V));
	link_after(Q_BOUT, Q_V);
	ticks(2);
	CHECK(V(MODEL_EHCI_V_NOT_HS) == a0 + 1, "split to a non-hub: not-hs");
	w32(qh(Q_BOUT), r32(qh(Q_V)));
	CHECK(doorbell(), "doorbell");
	/* the wrong hub port */
	w32(qh(Q_SCTL) + 8, (r32(qh(Q_SCTL) + 8) & ~0x3F800000u) | 2u << 23);
	r = ctl(Q_SCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2 && V(MODEL_EHCI_V_SPLIT_ROUTE) == 1,
	      "split-route (the TT's bus is shared: it still works) %d", r);
	w32(qh(Q_SCTL) + 8, (r32(qh(Q_SCTL) + 8) & ~0x3F800000u) | 1u << 23);
	/* EPS LS to the FS keyboard */
	w32(qh(Q_KCTL) + 4, (r32(qh(Q_KCTL) + 4) & ~0x3000u) | EPS_LS << 12);
	r = ctl(Q_KCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == -1 && (halt_tok & TK_XACT) &&
	      V(MODEL_EHCI_V_SPLIT_SPEED) == 1, "split-speed: ERR, halted");
	w32(qh(Q_KCTL) + 4, (r32(qh(Q_KCTL) + 4) & ~0x3000u) | EPS_FS << 12);
	r = ctl(Q_CTL, 0x23, 8, KBD_ADDR << 4, 1, 0, NULL);
	CHECK(r == 0, "CLEAR_TT_BUFFER");
	/* FS control endpoint without C */
	w32(qh(Q_SCTL) + 4, r32(qh(Q_SCTL) + 4) & ~QH_C);
	r = ctl(Q_SCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2 && V(MODEL_EHCI_V_SPLIT_CFLAG) == 1, "split-cflag");
	w32(qh(Q_SCTL) + 4, r32(qh(Q_SCTL) + 4) | QH_C);
	/* an async QH with an S-mask */
	w32(qh(Q_SCTL) + 8, r32(qh(Q_SCTL) + 8) | 0x01);
	r = ctl(Q_SCTL, 0x80, 0, 0, 0, 2, b);
	CHECK(r == 2 && V(MODEL_EHCI_V_ASYNC_SMASK) == 1, "async-smask");
	w32(qh(Q_SCTL) + 8, r32(qh(Q_SCTL) + 8) & ~0xFFu);
	/* a qTD queued with SplitXState 1: a complete-split nobody started */
	a0 = TT(NORESP);
	mksetup(mem + SETUPB, 0x80, 0, 0, 0, 2);
	mkqtd(C2, LT, LT, tk(P_OUT, 0, 1, 1), STBUF);
	mkqtd(C1, TDP(C2), TDP(C2), tk(P_IN, 2, 1, 0), CBUF);
	mkqtd(C0, TDP(C1), LT, tk(P_SETUP, 8, 0, 0) | TK_SPLITX, SETUPB);
	start(Q_SCTL, C0);
	{
		int list[3] = { C0, C1, C2 };

		r = wait_qtds(list, 3, C2, 100);
	}
	CHECK(r == 0 && V(MODEL_EHCI_V_SPLIT_STATE) == 1 &&
	      TT(NORESP) - a0 == 1 && ((tok_of(C0) >> 10) & 3) == 2,
	      "split-state: no answer, then a proper split (0x%08x)",
	      tok_of(C0));
	/* periodic: S-mask of two bits, an empty C-mask (to nobody, 99) */
	mksplit(Q_V, LT, 99, 1, 8, EPS_FS, 0, 0, 1, 0x03, 0x1C);
	mkqtd(T_V, LT, LT, tk(P_IN, 8, 0, 0), IBUF);
	w32(qh(Q_V) + 16, TDP(T_V));
	w32(qh(Q_HUBI), QHL(Q_V));
	ticks(1);
	CHECK(V(MODEL_EHCI_V_SPLIT_SMASK) == 1, "split-smask");
	w32(qh(Q_HUBI), LT);
	ticks(2);
	mksplit(Q_V, LT, 99, 1, 8, EPS_FS, 0, 0, 1, 0x01, 0x00);
	mkqtd(T_V, LT, LT, tk(P_IN, 8, 0, 0), IBUF);
	w32(qh(Q_V) + 16, TDP(T_V));
	w32(qh(Q_HUBI), QHL(Q_V));
	ticks(1);
	CHECK(V(MODEL_EHCI_V_SPLIT_CMASK) == 1, "split-cmask (empty)");
	w32(qh(Q_HUBI), LT);
	ticks(2);
	/* seven LS interrupt endpoints through one TT in one frame */
	for (i = 0; i < 7; i++)
		mksplit(Q_B0 + i, i < 6 ? QHL(Q_B0 + i + 1) : LT, 99, 1, 8,
			EPS_LS, 0, 0, 2, 0x01, 0x1C);
	w32(qh(Q_HUBI), QHL(Q_B0 + 1));		/* six: fits */
	ticks(2);
	CHECK(V(MODEL_EHCI_V_TT_BUDGET) == 0, "six LS endpoints fit");
	w32(qh(Q_HUBI), QHL(Q_B0));
	ticks(2);
	CHECK(V(MODEL_EHCI_V_TT_BUDGET) == 1, "tt-budget");
	w32(qh(Q_HUBI), LT);
	ticks(2);

	/* ---- detaching the hub removes everything below it ---- */
	a2 = model_ehci_violations();
	w32(qh(Q_BOUT), QHL(Q_HEAD));		/* split QHs out */
	CHECK(doorbell(), "doorbell");
	fl_fill(LT);
	wr(USBCMD, rd(USBCMD) & ~CMD_PSE);
	ticks(2);
	wr(USBSTS, STS_PCD);
	model_ehci_detach(HUB_PORT);
	CHECK((rd(PORTSC(HUB_PORT)) & (PS_CCS | PS_CSC | PS_PE)) == PS_CSC &&
	      model_ehci_hub_configured(HUB_PORT) == -1 &&
	      model_ehci_hub_dev_state(HUB_PORT, 0) == -1 &&
	      model_ehci_hub_port_status(HUB_PORT, 0) == -1,
	      "hub detached with everything below");
	wr(PORTSC(HUB_PORT), PS_PP | PS_CSC);
	CHECK(model_ehci_violations() == a2, "hub teardown clean");
	wr(USBSTS, 0x3F);
}

static void
test_detach_and_hse(void)
{
	model_ehci_state_t s;
	unsigned long v0 = model_ehci_violations();
	uint32_t ps;

	CHECK(model_ehci_msc_flaky(MSC_PORT, -1, 1, 3, MODEL_MSC_NR_READ, 2,
	      0xFF, 0xFF) == 0 && model_ehci_msc_flaky_failed(MSC_PORT, -1)
	      == 4, "flaky: armed before the unplug");
	wr(USBSTS, STS_PCD);
	model_ehci_detach(MSC_PORT);
	CHECK(model_ehci_msc_flaky(MSC_PORT, -1, 1, 3, MODEL_MSC_NR_READ, 2,
	      0xFF, 0xFF) == -1 && model_ehci_msc_flaky_failed(MSC_PORT, -1)
	      == 0 && model_ehci_msc_flaky_ua(MSC_PORT, -1) == 0,
	      "flaky: unplugged, arm and counters gone");
	ps = rd(PORTSC(MSC_PORT));
	CHECK((ps & (PS_CCS | PS_CSC | PS_PE)) == PS_CSC &&
	      (rd(USBSTS) & STS_PCD), "disconnect: 0x%08x", ps);
	wr(PORTSC(MSC_PORT), PS_PP | PS_CSC);
	/* a companion-owned port comes back on disconnect (CF 1) */
	model_ehci_detach(1);
	ps = rd(PORTSC(1));
	CHECK(!(ps & PS_PO) && (ps & PS_CSC) && !(ps & PS_CCS),
	      "FS port back to the EHCI: 0x%08x", ps);
	CHECK(model_ehci_violations() == v0, "disconnects clean");

	/* port reset while halted */
	wr(USBCMD, rd(USBCMD) & ~CMD_RS);
	CHECK(rd(USBSTS) & STS_HALTED, "halted");
	wr(PORTSC(4), PS_PP | PS_PR);
	CHECK(V(MODEL_EHCI_V_RESET_HALTED) == 1, "reset while halted");
	ticks(11);
	wr(PORTSC(4), PS_PP);
	ticks(1);

	/* host system error: ASYNCLISTADDR outside memory */
	wr(ALADDR, 0x10000000u);
	wr(USBCMD, ITC8 | CMD_ASE | CMD_RS);
	ticks(1);
	CHECK((rd(USBSTS) & (STS_HSE | STS_HALTED)) == (STS_HSE | STS_HALTED)
	      && !(rd(USBCMD) & CMD_RS) && model_ehci_host_errors() == 1,
	      "HSE: STS 0x%08x", rd(USBSTS));
	CHECK(model_ehci_irq_level(), "HSE interrupt");
	wr(USBSTS, 0x3F);

	/* CONFIGFLAG 1 -> 0: everything to the companions */
	wr(CONFIGFLAG, 0);
	model_ehci_state(&s);
	CHECK((s.portsc[INT_PORT] & (PS_PO | PS_PE)) == PS_PO &&
	      rd(PORTSC(INT_PORT)) == (PS_PP | PS_PO), "CF 0: companions");
	wr(PORTSC(INT_PORT), PS_PP);
	CHECK(rd(PORTSC(INT_PORT)) & PS_PO, "PO stays 1 while CF is 0");
}

int
main(void)
{
	void *p = NULL;
	int k, all = 1;
	unsigned i;

	if (posix_memalign(&p, 4096, ARENA) != 0 || !(image = malloc(
	    BLOCKS * 512)) || !(image2 = malloc(64 * 512))) {
		printf("out of memory\n");
		return 2;
	}
	mem = p;
	memset(mem, 0, ARENA);
	for (i = 0; i < BLOCKS * 512; i++)
		image[i] = (uint8_t)(i * 131 + (i >> 9) * 7);

	test_handoff();

	setenv("MODEL_EHCI_MODE", "free", 1);
	model_ehci_init();
	model_ehci_add_arena((uintptr_t)mem, BUS, ARENA);
	model_ehci_detach(2);
	CHECK(rd(USBSTS) & STS_HALTED, "free: halted");
	wr(USBCMD, CMD_HCRESET);
	CHECK(rd(USBCMD) == ITC8 && rd(USBSTS) == STS_HALTED &&
	      rd(CONFIGFLAG) == 0 && model_ehci_violations() == 0,
	      "free: reset state");

	test_ports();
	test_enum();
	test_bot();
	test_flaky(MSC_PORT, -1, image, 1);
	test_doorbell();
	test_periodic();
	test_violations();
	test_uvc();
	test_hub();
	test_detach_and_hse();

	for (k = 0; k < MODEL_EHCI_V_N; k++) {
		/* the hand-off kinds were provoked in the first instance */
		if (k <= MODEL_EHCI_V_REG || k == MODEL_EHCI_V_HCRESET_RUN)
			continue;
		if (!V(k)) {
			printf("violation kind %s never provoked\n",
			       model_ehci_violation_name(k));
			all = 0;
		}
	}
	CHECK(all, "every violation kind provoked and seen");
	model_ehci_dump(stdout);
	model_ehci_del_arena((uintptr_t)mem);
	free(image);
	free(image2);
	free(mem);
	printf("[ehci-selftest] %s %d/%d\n", fails ? "FAIL" : "PASS", checks,
	       fails);
	return fails != 0;
}
