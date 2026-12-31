/*
 * tests/models/usb/xhci_selftest.c -- standalone self-test of the
 * xHCI model (xhci.c).  It plays a driver against the model
 * through the API only (MMIO, its own DMA arena, ticks): capability and
 * extended capability registers, the BIOS hand-off (released, never
 * released), HCRST / CNR, the scratchpad array, the command ring (wrap
 * with Link TRBs, stop / abort), a two-segment event ring, interrupts
 * (IP / EHB / BEI), USB 3 and USB 2 root ports (training, PR, PED,
 * change bits, Port Status Change Events), every command with its error
 * completion codes, 32- and 64-byte contexts, enumeration of SS / HS / FS
 * Bulk-Only disks and a LS HID keyboard, BOT / SCSI, multi-TRB TDs, chain
 * across a Link, Event Data, IDT, ISP short packets, No Op, a stopped TD
 * resumed, STALL / transaction error / babble recovery, CErr 0, toggles,
 * detach with a pending TD, Event Ring Full, a Host System Error, and
 * every violation kind the model counts, each provoked on purpose.
 *
 * Written from public specifications only.
 *
 *   cc -std=gnu99 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
 *       -o xs xhci.c xhci_selftest.c
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#define _POSIX_C_SOURCE 200809L
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "xhci.h"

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

/* ---- registers --------------------------------------------------------- */

#define OPB		0x80u
#define USBCMD		(OPB + 0x00)
#define USBSTS		(OPB + 0x04)
#define PAGESIZE	(OPB + 0x08)
#define CRCR		(OPB + 0x18)
#define DCBAAP		(OPB + 0x30)
#define CONFIG		(OPB + 0x38)
#define PORTSC(n)	(OPB + 0x400 + 0x10 * ((n) - 1))
#define RTB		0x1000u
#define MFINDEX		(RTB + 0x00)
#define IMAN		(RTB + 0x20)
#define IMOD		(RTB + 0x24)
#define ERSTSZ		(RTB + 0x28)
#define ERSTBA		(RTB + 0x30)
#define ERDP		(RTB + 0x38)
#define DBR(n)		(0x2000u + 4 * (n))

#define CMD_RS		0x1u
#define CMD_HCRST	0x2u
#define CMD_INTE	0x4u
#define STS_HCH		0x1u
#define STS_HSE		0x4u
#define STS_EINT	0x8u
#define STS_PCD		0x10u
#define STS_CNR		0x800u

#define PS_CCS		(1u << 0)
#define PS_PED		(1u << 1)
#define PS_PR		(1u << 4)
#define PS_PLS(v)	(((v) >> 5) & 0xF)
#define PS_PP		(1u << 9)
#define PS_SPD(v)	(((v) >> 10) & 0xF)
#define PS_CSC		(1u << 17)
#define PS_PEC		(1u << 18)
#define PS_PRC		(1u << 21)

#define TRB_IOC		(1u << 5)
#define TRB_ISP		(1u << 2)
#define TRB_CH		(1u << 4)
#define TRB_IDT		(1u << 6)
#define TRB_BEI		(1u << 9)
#define TRB_DIR		(1u << 16)
#define TY(t)		((uint32_t)(t) << 10)

enum { T_NORMAL = 1, T_SETUP, T_DATA, T_STATUS, T_LINK = 6, T_EVDATA,
       T_NOOP, T_ENABLE = 9, T_DISABLE, T_ADDRESS, T_CONFIG, T_EVAL,
       T_RESET_EP, T_STOP_EP, T_SET_DEQ, T_RESET_DEV, T_NOOP_CMD = 23,
       E_XFER = 32, E_CMD, E_PORT, E_HC = 37 };
enum { CC_OK = 1, CC_BABBLE = 3, CC_XACT = 4, CC_TRB = 5, CC_STALL = 6,
       CC_NO_SLOTS = 9, CC_SLOT_NE = 11, CC_EP_NE = 12, CC_SHORT = 13,
       CC_PARAM = 17, CC_CSE = 19, CC_FULL = 21, CC_CMD_STOP = 24,
       CC_STOPPED = 26, CC_STOPPED_LI = 27 };

static uint32_t rd(uint32_t o) { return model_xhci_mmio_read(o, 4); }
static void wr(uint32_t o, uint32_t v) { model_xhci_mmio_write(o, 4, v); }
static unsigned long V(int k) { return model_xhci_violation(k); }

static void
wr64(uint32_t o, uint64_t v)
{
	wr(o, (uint32_t)v);
	wr(o + 4, (uint32_t)(v >> 32));
}

static void
ticks(int n)
{
	while (n-- > 0)
		model_xhci_tick();
}

/* ---- the arena ----------------------------------------------------------- */

#define BUS	0x10000000u
#define ARENA	(2u << 20)
#define DCBAA	0x00000u
#define SCRARR	0x00800u
#define ERSTB	0x00C00u
#define CMDR	0x01000u	/* 8 TRBs */
#define EVR0	0x02000u	/* 16 TRBs */
#define EVR1	0x02400u
#define ICTX	0x03000u	/* 33 contexts of up to 64 bytes */
#define ICTX2	0x05020u	/* an input context 32-byte aligned only */
#define OCTX(s)	(0x08000u + 0x800u * (s))	/* slots 0..16 */
#define RINGS	0x10000u	/* 64 rings of 64 TRBs */
#define SCRP	0x20000u	/* scratchpad pages */
#define CBUF	0x61000u
#define CBWB	0x62000u
#define CSWB	0x62100u
#define KBUF	0x62400u
#define MISC	0x63000u
#define BULK1	0x70000u	/* 64 KiB aligned */
#define BULK2	0x80000u
#define BULK3	0x90000u

static uint8_t *mem;
static int CSZ = 32;

static uint32_t ba(uint32_t off) { return BUS + off; }
static uint32_t g32(uint32_t off)
{
	uint8_t *p = mem + off;
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
	       (uint32_t)p[3] << 24;
}
static void p32(uint32_t off, uint32_t v)
{
	uint8_t *p = mem + off;
	p[0] = v & 0xff; p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff; p[3] = (v >> 24) & 0xff;
}
static void p64(uint32_t off, uint64_t v)
{
	p32(off, (uint32_t)v);
	p32(off + 4, (uint32_t)(v >> 32));
}

/* ---- rings ------------------------------------------------------------- */

struct ring { uint32_t base, n, enq; int cyc; };

static uint32_t next_ring;

static void
ring_init(struct ring *r, uint32_t base, uint32_t n)
{
	memset(mem + base, 0, 16 * n);
	r->base = base;
	r->n = n;
	r->enq = 0;
	r->cyc = 1;
	p32(base + 16 * (n - 1), ba(base));
	p32(base + 16 * (n - 1) + 12, TY(T_LINK) | 2u);	/* TC, cycle 0 */
}

static void
ring_new(struct ring *r)
{
	ring_init(r, RINGS + 0x400u * (next_ring++ % 64), 64);
}

static uint32_t
ring_pos(const struct ring *r)
{
	return ba(r->base + 16 * r->enq);
}

static uint32_t
ring_put(struct ring *r, uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3)
{
	uint32_t a = r->base + 16 * r->enq;

	p32(a, d0);
	p32(a + 4, d1);
	p32(a + 8, d2);
	p32(a + 12, (d3 & ~1u) | (uint32_t)r->cyc);
	if (++r->enq == r->n - 1) {
		uint32_t l = r->base + 16 * (r->n - 1);

		p32(l + 12, TY(T_LINK) | 2u | (d3 & TRB_CH) |
		    (uint32_t)r->cyc);
		r->enq = 0;
		r->cyc ^= 1;
	}
	return ba(a);
}

/* ---- the event ring ------------------------------------------------------ */

static uint32_t evseg[2] = { EVR0, EVR1 };
static int ev_nseg, ev_s, ev_i, ev_c, ev_autoack = 1;
static uint32_t evq[256][4];
static int evq_n;
static unsigned long ev_seen, ev_seg1;

static void
erdp_update(void)
{
	wr(ERDP + 4, 0);
	wr(ERDP, ba(evseg[ev_s] + 16 * ev_i) | 8u | (uint32_t)ev_s);
}

static int
ev_fetch(uint32_t e[4])
{
	uint32_t a = evseg[ev_s] + 16 * ev_i;
	int k;

	if ((int)(g32(a + 12) & 1) != ev_c)
		return 0;
	for (k = 0; k < 4; k++)
		e[k] = g32(a + 4 * k);
	ev_seen++;
	if (ev_s == 1)
		ev_seg1++;
	if (++ev_i == 16) {
		ev_i = 0;
		if (++ev_s == ev_nseg) {
			ev_s = 0;
			ev_c ^= 1;
		}
	}
	if (ev_autoack)
		erdp_update();
	return 1;
}

static void
ev_pump(void)
{
	uint32_t e[4];

	while (evq_n < 256 && ev_fetch(e))
		memcpy(evq[evq_n++], e, 16);
}

/* take the first queued event of a type (slot / dci -1: any) */
static int
ev_take(int type, int slot, int dci, uint32_t out[4])
{
	int i;

	for (i = 0; i < evq_n; i++) {
		uint32_t *e = evq[i];

		if ((int)((e[3] >> 10) & 0x3F) != type)
			continue;
		if (slot >= 0 && (int)(e[3] >> 24) != slot)
			continue;
		if (dci >= 0 && (int)((e[3] >> 16) & 0x1F) != dci)
			continue;
		memcpy(out, e, 16);
		memmove(evq[i], evq[i + 1], 16 * (size_t)(evq_n - i - 1));
		evq_n--;
		return 1;
	}
	return 0;
}

static int
wait_ev(int type, int slot, int dci, uint32_t out[4], int maxt)
{
	int t;

	for (t = 0; t <= maxt; t++) {
		ev_pump();
		if (ev_take(type, slot, dci, out))
			return 1;
		model_xhci_tick();
	}
	return 0;
}

/* drop queued port events (and count them) */
static int
port_events(int port)
{
	uint32_t e[4];
	int n = 0;

	ev_pump();
	while (ev_take(E_PORT, -1, -1, e))
		if (port < 0 || (int)(e[0] >> 24) == port)
			n++;
	return n;
}

/* ---- commands ------------------------------------------------------------ */

static struct ring cr;

static int
cmd(uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3, int *slot)
{
	uint32_t a = ring_put(&cr, d0, d1, d2, d3), e[4];

	wr(DBR(0), 0);
	if (!wait_ev(E_CMD, -1, -1, e, 20)) {
		CHECK(0, "no completion for command type %u", (d3 >> 10) & 63);
		return -1;
	}
	CHECK(e[0] == a && e[1] == 0, "completion points at the command "
	      "(%08x vs %08x)", e[0], a);
	if (slot)
		*slot = (int)(e[3] >> 24);
	return (int)(e[2] >> 24);
}

static int
cmd_ep(int type, int slot, int dci, int flag9)
{
	return cmd(0, 0, 0, TY(type) | (uint32_t)flag9 << 9 |
		   (uint32_t)dci << 16 | (uint32_t)slot << 24, NULL);
}

/* ---- devices, from the driver's side ------------------------------------- */

struct tdev {
	int		slot, port, speed, mps0;
	struct ring	r[32];
	uint32_t	tag;
};

static uint32_t ictx(int i) { return ICTX + (uint32_t)(i * CSZ); }
static uint32_t octx(int s, int i) { return OCTX(s) + (uint32_t)(i * CSZ); }

static void
ictx_clear(void)
{
	memset(mem + ICTX, 0, 33 * 64);
}

static int
enable_slot(struct tdev *t)
{
	int s = 0, cc = cmd(0, 0, 0, TY(T_ENABLE), &s);

	t->slot = s;
	memset(mem + OCTX(s), 0, 0x800);
	p64(DCBAA + 8 * (uint32_t)s, ba(OCTX(s)));
	return cc;
}

static void
in_slot_ep0(struct tdev *t, int ce)
{
	ictx_clear();
	p32(ictx(0) + 4, 3);
	p32(ictx(1), (uint32_t)ce << 27 | (uint32_t)t->speed << 20);
	p32(ictx(1) + 4, (uint32_t)t->port << 16);
	ring_new(&t->r[1]);
	p32(ictx(2) + 4, 3u << 1 | 4u << 3 | (uint32_t)t->mps0 << 16);
	p32(ictx(2) + 8, ba(t->r[1].base) | 1);
	p32(ictx(2) + 16, 8);
}

static int
address(struct tdev *t, int bsr)
{
	in_slot_ep0(t, 1);
	return cmd(ba(ICTX), 0, 0, TY(T_ADDRESS) | (uint32_t)bsr << 9 |
		   (uint32_t)t->slot << 24, NULL);
}

/* an endpoint context in the input context, with a new ring */
static void
in_ep(struct tdev *t, int dci, int type, int mps, int cerr, int interval)
{
	uint32_t c = ictx(dci + 1);

	ring_new(&t->r[dci]);
	p32(c, (uint32_t)interval << 16);
	p32(c + 4, (uint32_t)cerr << 1 | (uint32_t)type << 3 |
	    (uint32_t)mps << 16);
	p32(c + 8, ba(t->r[dci].base) | 1);
	p32(c + 12, 0);
	p32(c + 16, type == 7 ? 8u | 8u << 16 : 3072u);
}

static int
ctrl(struct tdev *t, int bm, int req, int wv, int wi, int wl, uint32_t buf,
     uint32_t *actual)
{
	struct ring *r = &t->r[1];
	int in = (bm & 0x80) != 0;
	uint32_t da = 0, sa, e[4];
	int cc;

	if (actual)
		*actual = 0;
	ring_put(r, (uint32_t)bm | (uint32_t)req << 8 | (uint32_t)wv << 16,
		 (uint32_t)wi | (uint32_t)wl << 16, 8,
		 TY(T_SETUP) | TRB_IDT |
		 (wl ? (in ? 3u : 2u) : 0u) << 16);
	if (wl)
		da = ring_put(r, ba(buf), 0, (uint32_t)wl, TY(T_DATA) |
			      (in ? TRB_DIR : 0) | TRB_ISP | TRB_IOC);
	sa = ring_put(r, 0, 0, 0, TY(T_STATUS) | ((wl && in) ? 0 : TRB_DIR) |
		      TRB_IOC);
	wr(DBR(t->slot), 1);
	for (;;) {
		if (!wait_ev(E_XFER, t->slot, 1, e, 400))
			return -1;
		cc = (int)(e[2] >> 24);
		if (e[0] == da && (cc == CC_OK || cc == CC_SHORT)) {
			if (actual)
				*actual = (uint32_t)wl - (e[2] & 0xFFFFFF);
			continue;
		}
		if (e[0] == sa || cc != CC_OK)
			return cc;
	}
}

/* Reset Endpoint + Set TR Dequeue Pointer past what is queued */
static void
ep_recover(struct tdev *t, int dci)
{
	CHECK(cmd_ep(T_RESET_EP, t->slot, dci, 0) == CC_OK,
	      "reset endpoint %d", dci);
	CHECK(cmd(ring_pos(&t->r[dci]) | (uint32_t)t->r[dci].cyc, 0, 0,
		  TY(T_SET_DEQ) | (uint32_t)dci << 16 |
		  (uint32_t)t->slot << 24, NULL) == CC_OK,
	      "set TR dequeue %d", dci);
}

static int
clear_halt(struct tdev *t, int ep)
{
	return ctrl(t, 0x02, 1, 0, ep, 0, 0, NULL);
}

static int
xfer(struct tdev *t, int dci, uint32_t buf, uint32_t len, uint32_t *resid)
{
	uint32_t e[4];

	ring_put(&t->r[dci], ba(buf), 0, len, TY(T_NORMAL) | TRB_ISP |
		 TRB_IOC);
	wr(DBR(t->slot), (uint32_t)dci);
	if (!wait_ev(E_XFER, t->slot, dci, e, 3000))
		return -1;
	if (resid)
		*resid = e[2] & 0xFFFFFF;
	return (int)(e[2] >> 24);
}

static void
cbw(struct tdev *t, const uint8_t *cdb, int cdblen, int din, uint32_t len)
{
	memset(mem + CBWB, 0, 31);
	p32(CBWB, 0x43425355);
	p32(CBWB + 4, ++t->tag);
	p32(CBWB + 8, len);
	mem[CBWB + 12] = din ? 0x80 : 0;
	mem[CBWB + 14] = (uint8_t)cdblen;
	memcpy(mem + CBWB + 15, cdb, (size_t)cdblen);
}

static int
csw(struct tdev *t, uint32_t *residue)
{
	uint32_t r = 0;
	int cc = xfer(t, 3, CSWB, 512, &r);

	CHECK(cc == CC_SHORT && r == 499, "CSW short packet (cc %d resid %u)",
	      cc, r);
	CHECK(g32(CSWB) == 0x53425355 && g32(CSWB + 4) == t->tag,
	      "CSW signature / tag");
	if (residue)
		*residue = g32(CSWB + 8);
	return mem[CSWB + 12];
}

/* a whole BOT command; the CSW status, or -cc on a transport failure */
static int
bot(struct tdev *t, const uint8_t *cdb, int cdblen, int din, uint32_t len,
    uint32_t buf, uint32_t *residue)
{
	int cc;

	cbw(t, cdb, cdblen, din, len);
	cc = xfer(t, 4, CBWB, 31, NULL);
	if (cc != CC_OK)
		return -cc;
	if (len) {
		cc = xfer(t, din ? 3 : 4, buf, len, NULL);
		if (cc != CC_OK && cc != CC_SHORT)
			return -cc;
	}
	return csw(t, residue);
}

static int
rw10(struct tdev *t, int write, uint32_t lba, int nb, uint32_t buf)
{
	uint8_t cdb[10] = { write ? 0x2A : 0x28, 0, (uint8_t)(lba >> 24),
		(uint8_t)(lba >> 16), (uint8_t)(lba >> 8), (uint8_t)lba, 0,
		(uint8_t)(nb >> 8), (uint8_t)nb, 0 };

	return bot(t, cdb, 10, !write, (uint32_t)nb * 512, buf, NULL);
}

/* USB 2 port reset; 1 if the port ended enabled with PRC */
static int
port_reset(int n)
{
	uint32_t e[4];
	int ok;

	wr(PORTSC(n), PS_PP | PS_PR);
	ok = wait_ev(E_PORT, -1, -1, e, 40) && (int)(e[0] >> 24) == n;
	ok = ok && (rd(PORTSC(n)) & (PS_PRC | PS_PED)) == (PS_PRC | PS_PED);
	wr(PORTSC(n), PS_PP | PS_PRC);
	return ok;
}

/* enumerate a BOT disk up to SET_CONFIGURATION */
static void
setup_msc(struct tdev *t, int port, int speed)
{
	uint32_t act;
	int mps = speed == 4 ? 1024 : speed == 3 ? 512 : 64;

	memset(t, 0, sizeof *t);
	t->port = port;
	t->speed = speed;
	t->mps0 = speed == 4 ? 512 : 64;
	CHECK(enable_slot(t) == CC_OK, "enable slot (port %d)", port);
	CHECK(address(t, 0) == CC_OK, "address device (port %d)", port);
	CHECK(ctrl(t, 0x80, 6, 0x0100, 0, 18, CBUF, &act) == CC_OK &&
	      act == 18, "device descriptor (port %d)", port);
	ictx_clear();
	p32(ictx(0) + 4, 1u | 1u << 3 | 1u << 4);
	p32(ictx(1), 4u << 27 | (uint32_t)speed << 20);
	p32(ictx(1) + 4, (uint32_t)port << 16);
	in_ep(t, 3, 6, mps, 3, 0);
	in_ep(t, 4, 2, mps, 3, 0);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_CONFIG) | (uint32_t)t->slot << 24,
		  NULL) == CC_OK, "configure endpoint (port %d)", port);
	CHECK(ctrl(t, 0x00, 9, 1, 0, 0, 0, NULL) == CC_OK,
	      "SET_CONFIGURATION (port %d)", port);
	CHECK(model_xhci_dev_state(port) == 3, "configured (port %d)", port);
}

/* bring the controller up: CONFIG, DCBAA, scratchpad, rings, run */
static void
bringup(int nscr, int nseg, int run)
{
	int i, n = 0;

	while ((rd(USBSTS) & STS_CNR) && n++ < 10)
		ticks(1);
	wr(CONFIG, 16);
	memset(mem + DCBAA, 0, 0x800);
	for (i = 0; i < nscr; i++)
		p64(SCRARR + 8 * (uint32_t)i, ba(SCRP + 0x1000u * (uint32_t)i));
	if (nscr)
		p64(DCBAA, ba(SCRARR));
	wr64(DCBAAP, ba(DCBAA));
	ring_init(&cr, CMDR, 8);
	wr64(CRCR, ba(CMDR) | 1);
	memset(mem + EVR0, 0, 0x800);
	memset(mem + ERSTB, 0, 64);
	p64(ERSTB, ba(EVR0));
	p32(ERSTB + 8, 16);
	p64(ERSTB + 16, ba(EVR1));
	p32(ERSTB + 24, 16);
	ev_nseg = nseg;
	ev_s = ev_i = 0;
	ev_c = 1;
	evq_n = 0;
	wr(ERSTSZ, (uint32_t)nseg);
	wr64(ERDP, ba(EVR0));
	wr64(ERSTBA, ba(ERSTB));
	wr(IMOD, 0);
	wr(IMAN, 2);
	if (run) {
		wr(USBCMD, CMD_RS | CMD_INTE);
		CHECK(!(rd(USBSTS) & STS_HCH), "running after R/S");
	}
}

static unsigned long seen[MODEL_XHCI_V_N], vexp_n;

static void
harvest(void)
{
	int k;

	for (k = 0; k < MODEL_XHCI_V_N; k++)
		seen[k] += V(k);
}

/* a call that must raise violation kind k by exactly one */
#define VEXP(k, stmt) do {						\
	unsigned long v0_ = V(k);					\
	stmt;								\
	CHECK(V(k) == v0_ + 1, "violation %s: %lu -> %lu",		\
	      model_xhci_violation_name(k), v0_, V(k));		\
	vexp_n++;							\
} while (0)

/* at the end of a phase: no violation but the provoked ones */
static void
no_stray_violations(const char *phase)
{
	CHECK(model_xhci_violations() == vexp_n, "%s: %lu violations, "
	      "%lu provoked", phase, model_xhci_violations(), vexp_n);
	vexp_n = 0;
}

static uint8_t *image, *image2;
#define BLOCKS	4096u
#define BLOCKS2	512u

/* ---- phase A: 32-byte contexts, 4 scratchpad buffers, BIOS releases ----- */

static void
phase_a(void)
{
	struct tdev d1, kb;
	uint32_t v, e[4], act, res, off, a1, a2, a3;
	int n, i, cc, s;
	static const uint8_t inquiry[6] = { 0x12, 0, 0, 0, 36, 0 };
	static const uint8_t tur[6] = { 0 };
	static const uint8_t sense6[6] = { 0x03, 0, 0, 0, 18, 0 };
	static const uint8_t rcap[10] = { 0x25 };
	static const uint8_t msense[6] = { 0x1A, 0, 0x3F, 0, 4, 0 };
	static const uint8_t prevent[6] = { 0x1E, 0, 0, 0, 1, 0 };
	static const uint8_t sync10[10] = { 0x35 };
	static const uint8_t bogus[10] = { 0x5A, 0, 0x3F, 0, 0, 0, 0, 0, 8, 0 };

	model_xhci_config(0, 4, 1);
	model_xhci_init();
	CSZ = 32;

	/* power-on: CNR for a while */
	CHECK(rd(USBSTS) & STS_CNR, "CNR at power-on");
	for (n = 0; (rd(USBSTS) & STS_CNR) && n < 20; n++)
		ticks(1);
	CHECK(n >= 1 && n < 20, "CNR clears after %d ticks", n);
	CHECK(rd(USBSTS) & STS_HCH, "halted at power-on");

	/* capability registers */
	CHECK((rd(0) & 0xFF) == 0x80 && rd(0) >> 16 == 0x0110,
	      "CAPLENGTH / HCIVERSION %08x", rd(0));
	CHECK(model_xhci_mmio_read(0, 1) == 0x80 &&
	      model_xhci_mmio_read(2, 2) == 0x0110, "byte / word reads");
	CHECK(rd(4) == (16u | 1u << 8 | 4u << 24), "HCSPARAMS1 %08x", rd(4));
	v = rd(8);
	CHECK(((v >> 4) & 0xF) == 4 && (((v >> 21) & 0x1F) << 5 |
	      (v >> 27)) == 4, "HCSPARAMS2 ERST Max / scratchpad %08x", v);
	v = rd(0x10);
	CHECK((v & 1) && !(v & 4) && (v & 8) && (v >> 16) * 4 == 0x500,
	      "HCCPARAMS1 AC64 CSZ PPC xECP %08x", v);
	CHECK(rd(0x14) == 0x2000 && rd(0x18) == 0x1000, "DBOFF / RTSOFF");
	CHECK(rd(PAGESIZE) == 1, "PAGESIZE");
	/* extended capability list */
	off = (rd(0x10) >> 16) * 4;
	CHECK((rd(off) & 0xFF) == 1, "legacy support first");
	off += ((rd(off) >> 8) & 0xFF) * 4;
	CHECK((rd(off) & 0xFF) == 2 && rd(off) >> 24 == 3 &&
	      rd(off + 4) == 0x20425355 && (rd(off + 8) & 0xFFFF) == 0x0201,
	      "USB 3 protocol: ports 1-2");
	off += ((rd(off) >> 8) & 0xFF) * 4;
	CHECK((rd(off) & 0xFF) == 2 && rd(off) >> 24 == 2 &&
	      (rd(off + 8) & 0xFFFF) == 0x0203 && !((rd(off) >> 8) & 0xFF),
	      "USB 2 protocol: ports 3-4, end of list");

	/* the BIOS hand-off */
	CHECK(model_xhci_legsup() & (1u << 16), "BIOS owns at power-on");
	CHECK((model_xhci_legctlsts() & 0x2001) == 0x2001, "BIOS SMIs on");
	VEXP(MODEL_XHCI_V_BIOS_OWNS, wr(CONFIG, 16));
	VEXP(MODEL_XHCI_V_BIOS_SEM, wr(0x500, rd(0x500) & ~(1u << 16)));
	CHECK(model_xhci_legsup() & (1u << 16), "BIOS semaphore kept");
	model_xhci_mmio_write(0x503, 1, 1);
	CHECK(model_xhci_legsup() & (1u << 24), "OS Owned set by byte");
	CHECK(model_xhci_legctlsts() & (1u << 29), "OS ownership change");
	ticks(49);
	CHECK(model_xhci_legsup() & (1u << 16), "BIOS still owns at 49 ms");
	ticks(2);
	CHECK(!(model_xhci_legsup() & (1u << 16)) &&
	      !(model_xhci_legctlsts() & 0xE011), "BIOS released, SMIs off");
	wr(0x504, 1u << 29);
	CHECK(!(model_xhci_legctlsts() & (1u << 29)), "SMI status W1C");

	/* HCRST and CNR */
	wr(USBCMD, CMD_HCRST);
	CHECK((rd(USBCMD) & CMD_HCRST) && (rd(USBSTS) & STS_CNR),
	      "HCRST in progress");
	VEXP(MODEL_XHCI_V_CNR_ACCESS, wr(CONFIG, 16));
	for (n = 0; (rd(USBSTS) & STS_CNR) && n < 20; n++)
		ticks(1);
	CHECK(!(rd(USBCMD) & CMD_HCRST) && rd(DCBAAP) == 0,
	      "HCRST done, DCBAAP reset");

	/* up, with 4 scratchpad buffers and a two-segment event ring */
	bringup(4, 2, 1);
	CHECK(model_xhci_scratch_ok(), "scratchpad array accepted");
	ticks(1);
	CHECK(!memcmp(mem + SCRP, "UXSCRPAD", 8) &&
	      !memcmp(mem + SCRP + 3 * 0x1000 + 4080, "UXSCRPAD", 8),
	      "scratchpad pages in use");
	v = rd(MFINDEX);
	ticks(1);
	CHECK(rd(MFINDEX) == ((v + 8) & 0x3FFF), "MFINDEX counts microframes");

	/* command ring: No Op, wrapping through the Link TRB twice */
	CHECK(cmd(0, 0, 0, TY(T_NOOP_CMD), NULL) == CC_OK, "No Op command");
	for (i = 0, cc = 0; i < 14; i++)
		cc += cmd(0, 0, 0, TY(T_NOOP_CMD), NULL) == CC_OK;
	CHECK(cc == 14 && cr.cyc == 1 && cr.enq == 1,
	      "command ring wrapped (%d ok)", cc);
	CHECK(model_xhci_commands() >= 15, "commands counted");
	VEXP(MODEL_XHCI_V_RUN_WRITE, wr(DCBAAP, ba(DCBAA)));
	CHECK(rd(CRCR) & 8, "CRR while the ring runs");
	VEXP(MODEL_XHCI_V_CRCR_RUNNING, wr(CRCR, ba(CMDR) | 1));
	wr(CRCR, 2);					/* CS */
	CHECK(!(rd(CRCR) & 8), "CRR 0 after Command Stop");
	CHECK(wait_ev(E_CMD, -1, -1, e, 2) && (e[2] >> 24) == CC_CMD_STOP &&
	      e[0] == ring_pos(&cr), "Command Ring Stopped event");
	CHECK(cmd(0, 0, 0, TY(T_NOOP_CMD), NULL) == CC_OK, "ring restarts");
	wr(CRCR, 4);					/* CA */
	CHECK(wait_ev(E_CMD, -1, -1, e, 2) && (e[2] >> 24) == CC_CMD_STOP,
	      "Command Abort stops the ring");
	CHECK(cmd(0, 0, 0, TY(T_NOOP_CMD), NULL) == CC_OK, "ring restarts");

	/* SS disk on port 1: the link trains by itself */
	image = calloc(BLOCKS, 512);
	for (i = 0; i < (int)(BLOCKS * 512); i++)
		image[i] = (uint8_t)(i * 7 + (i >> 9));
	CHECK(model_xhci_attach_msc(1, MODEL_XHCI_SPEED_SS, image, BLOCKS) ==
	      0, "attach SS disk");
	CHECK(model_xhci_attach_msc(1, MODEL_XHCI_SPEED_SS, image, BLOCKS) <
	      0 && model_xhci_attach_msc(3, MODEL_XHCI_SPEED_SS, image,
					    BLOCKS) < 0, "attach refusals");
	CHECK(wait_ev(E_PORT, -1, -1, e, 5) && e[0] >> 24 == 1,
	      "port status change event, port 1");
	v = rd(PORTSC(1));
	CHECK((v & (PS_CCS | PS_PED | PS_PP | PS_CSC)) ==
	      (PS_CCS | PS_PED | PS_PP | PS_CSC) && PS_PLS(v) == 0 &&
	      PS_SPD(v) == 4, "USB 3 port in U0, SuperSpeed (%08x)", v);
	CHECK(rd(USBSTS) & STS_PCD, "PCD");
	wr(USBSTS, STS_PCD);
	CHECK(!(rd(USBSTS) & STS_PCD), "PCD W1C");
	wr(PORTSC(1), PS_PP | PS_CSC);
	CHECK(!(rd(PORTSC(1)) & PS_CSC) && (rd(PORTSC(1)) & PS_PED),
	      "CSC W1C");
	wr(PORTSC(1), PS_PP | PS_PED);
	CHECK(rd(PORTSC(1)) & PS_PED, "PED write ignored on a USB 3 port");
	/* interrupts */
	CHECK(model_xhci_irq_level(), "INTx with IP, IE and INTE");
	CHECK(rd(USBSTS) & STS_EINT, "EINT");
	wr(IMAN, 3);
	wr(USBSTS, STS_EINT);
	CHECK(!model_xhci_irq_level() && !(rd(IMAN) & 1), "IP W1C");

	/* enumeration: BSR 1, then BSR 0 */
	memset(&d1, 0, sizeof d1);
	d1.port = 1;
	d1.speed = 4;
	d1.mps0 = 512;
	CHECK(enable_slot(&d1) == CC_OK && d1.slot == 1, "Enable Slot -> 1");
	CHECK(model_xhci_slots_enabled() == 1, "one slot enabled");
	CHECK(address(&d1, 1) == CC_OK, "Address Device BSR 1");
	CHECK(g32(octx(1, 0) + 12) >> 27 == 1 &&
	      (g32(octx(1, 0) + 12) & 0xFF) == 0 &&
	      (g32(octx(1, 1)) & 7) == 1, "output context: Default, ep0 run");
	CHECK(model_xhci_dev_state(1) == 1, "device still default");
	CHECK(ctrl(&d1, 0x80, 6, 0x0100, 0, 8, CBUF, &act) == CC_OK &&
	      act == 8 && mem[CBUF + 7] == 9, "8 bytes of device descriptor");
	CHECK(address(&d1, 0) == CC_OK, "Address Device BSR 0");
	CHECK(g32(octx(1, 0) + 12) >> 27 == 2 &&
	      (int)(g32(octx(1, 0) + 12) & 0xFF) == model_xhci_dev_addr(1) &&
	      model_xhci_dev_addr(1) > 0 && model_xhci_dev_state(1) == 2,
	      "Addressed, address %d", model_xhci_dev_addr(1));
	CHECK(address(&d1, 0) == CC_CSE, "second Address Device: CSE");
	/* the ep0 ring is still the one of the BSR 0 Address Device */
	ring_init(&d1.r[1], (g32(octx(1, 1) + 8) & ~0xFu) - BUS, 64);
	CHECK(ctrl(&d1, 0x80, 6, 0x0100, 0, 18, CBUF, &act) == CC_OK &&
	      act == 18 && mem[CBUF + 2] == 0x20 && mem[CBUF + 3] == 3 &&
	      mem[CBUF + 7] == 9, "device descriptor: USB 3.2, ep0 2^9");
	CHECK(ctrl(&d1, 0x80, 6, 0x0200, 0, 9, CBUF, &act) == CC_OK &&
	      act == 9 && mem[CBUF + 2] == 44, "configuration: 44 bytes");
	CHECK(ctrl(&d1, 0x80, 6, 0x0200, 0, 255, CBUF, &act) == CC_OK &&
	      act == 44, "short Data stage, then Status (%u)", act);
	CHECK(mem[CBUF + 9 + 5] == 8 && mem[CBUF + 9 + 6] == 6 &&
	      mem[CBUF + 9 + 7] == 0x50 && mem[CBUF + 25] == 6 &&
	      mem[CBUF + 26] == 0x30 && mem[CBUF + 20] == 0x81 &&
	      mem[CBUF + 22] == 0 && mem[CBUF + 23] == 4,
	      "BOT interface, SS companion, bulk 1024");
	CHECK(ctrl(&d1, 0x80, 6, 0x0F00, 0, 22, CBUF, &act) == CC_OK &&
	      act == 22 && mem[CBUF + 1] == 15, "BOS descriptor");
	CHECK(ctrl(&d1, 0x80, 6, 0x0302, 0x0409, 64, CBUF, &act) == CC_OK &&
	      act == 32 && mem[CBUF + 2] == 'x', "product string");
	/* Evaluate Context */
	ictx_clear();
	p32(ictx(0) + 4, 3);
	p32(ictx(1) + 4, 10);
	p32(ictx(2) + 4, 4u << 3 | 512u << 16);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_EVAL) | 1u << 24, NULL) == CC_OK &&
	      (g32(octx(1, 0) + 4) & 0xFFFF) == 10 &&
	      g32(octx(1, 1) + 4) >> 16 == 512, "Evaluate Context");

	/* Configure Endpoint: bulk IN DCI 3, bulk OUT DCI 4 */
	ictx_clear();
	p32(ictx(0) + 4, 1u | 1u << 3 | 1u << 4);
	p32(ictx(1), 4u << 27 | 4u << 20);
	p32(ictx(1) + 4, 1u << 16);
	in_ep(&d1, 3, 6, 1024, 3, 0);
	in_ep(&d1, 4, 2, 1024, 3, 0);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_CONFIG) | 1u << 24, NULL) == CC_OK,
	      "Configure Endpoint");
	CHECK(g32(octx(1, 0) + 12) >> 27 == 3 && g32(octx(1, 0)) >> 27 == 4 &&
	      (g32(octx(1, 3)) & 7) == 1 && (g32(octx(1, 4)) & 7) == 1 &&
	      (g32(octx(1, 3) + 8) & ~0xFu) == ba(d1.r[3].base),
	      "output context: Configured, endpoints Running");
	/* a CBW before SET_CONFIGURATION: the device does not answer */
	cbw(&d1, tur, 6, 0, 0);
	n = (int)V(MODEL_XHCI_V_DEV_STATE);
	CHECK(xfer(&d1, 4, CBWB, 31, NULL) == CC_XACT,
	      "unconfigured device: Transaction Error after CErr");
	CHECK((int)V(MODEL_XHCI_V_DEV_STATE) == n + 3, "dev-state x3");
	vexp_n += 3;
	CHECK((g32(octx(1, 4)) & 7) == 2, "endpoint Halted");
	ep_recover(&d1, 4);
	CHECK(ctrl(&d1, 0x00, 9, 1, 0, 0, 0, NULL) == CC_OK &&
	      model_xhci_dev_state(1) == 3, "SET_CONFIGURATION");
	CHECK(ctrl(&d1, 0xA1, 0xFE, 0, 0, 1, CBUF, &act) == CC_OK &&
	      act == 1 && mem[CBUF] == 0, "GET_MAX_LUN 0");
	CHECK(ctrl(&d1, 0x82, 0, 0, 0x81, 2, CBUF, &act) == CC_OK &&
	      act == 2 && mem[CBUF] == 0, "GET_STATUS endpoint");

	/* BOT / SCSI */
	CHECK(bot(&d1, inquiry, 6, 1, 36, CBUF, &res) == 0 && res == 0 &&
	      !memcmp(mem + CBUF + 8, "UDI-X", 5), "INQUIRY");
	CHECK(bot(&d1, tur, 6, 0, 0, 0, NULL) == 1, "TUR: UNIT ATTENTION");
	CHECK(bot(&d1, sense6, 6, 1, 18, CBUF, NULL) == 0 &&
	      mem[CBUF + 2] == 6 && mem[CBUF + 12] == 0x29, "sense 06/29");
	CHECK(bot(&d1, tur, 6, 0, 0, 0, NULL) == 0 &&
	      model_xhci_msc_ua_reported(1) == 1, "TUR ready");
	CHECK(bot(&d1, rcap, 10, 1, 8, CBUF, NULL) == 0 &&
	      mem[CBUF + 2] == 0x0F && mem[CBUF + 3] == 0xFF &&
	      mem[CBUF + 6] == 2, "READ CAPACITY");
	for (i = 0; i < 65536; i++)
		mem[BULK1 + i] = (uint8_t)(i * 13 + 5);
	CHECK(rw10(&d1, 1, 100, 128, BULK1) == 0 &&
	      !memcmp(image + 100 * 512, mem + BULK1, 65536), "WRITE(10) 64K");
	memset(mem + BULK2, 0, 65536);
	CHECK(rw10(&d1, 0, 100, 128, BULK2) == 0 &&
	      !memcmp(mem + BULK2, mem + BULK1, 65536), "READ(10) 64K");
	/* 64 KiB in one tick */
	cbw(&d1, (const uint8_t[10]){ 0x28, 0, 0, 0, 0, 0, 0, 0, 128, 0 },
	    10, 1, 65536);
	CHECK(xfer(&d1, 4, CBWB, 31, NULL) == CC_OK, "CBW");
	ring_put(&d1.r[3], ba(BULK2), 0, 65536, TY(T_NORMAL) | TRB_IOC);
	wr(DBR(1), 3);
	ticks(1);
	ev_pump();
	CHECK(ev_take(E_XFER, 1, 3, e) && e[2] >> 24 == CC_OK,
	      "64 KiB bulk IN within one tick");
	CHECK(csw(&d1, NULL) == 0, "CSW");
	CHECK(bot(&d1, msense, 6, 1, 4, CBUF, NULL) == 0 && mem[CBUF] == 3,
	      "MODE SENSE(6)");
	CHECK(bot(&d1, prevent, 6, 0, 0, 0, NULL) == 0, "PREVENT ALLOW");
	CHECK(bot(&d1, sync10, 10, 0, 0, 0, NULL) == 0, "SYNCHRONIZE CACHE");
	/* an unsupported command with data: the data pipe STALLs */
	cbw(&d1, bogus, 10, 1, 8);
	CHECK(xfer(&d1, 4, CBWB, 31, NULL) == CC_OK, "CBW");
	CHECK(xfer(&d1, 3, CBUF, 8, &res) == CC_STALL && res == 8,
	      "unsupported command: Stall Error");
	CHECK((g32(octx(1, 3)) & 7) == 2, "bulk IN Halted");
	VEXP(MODEL_XHCI_V_DB_HALTED, wr(DBR(1), 3));
	CHECK(cmd_ep(T_RESET_EP, 1, 3, 0) == CC_OK &&
	      (g32(octx(1, 3)) & 7) == 3, "Reset Endpoint -> Stopped");
	CHECK(cmd(ring_pos(&d1.r[3]) | (uint32_t)d1.r[3].cyc, 0, 0,
		  TY(T_SET_DEQ) | 3u << 16 | 1u << 24, NULL) == CC_OK &&
	      (g32(octx(1, 3) + 8) & ~0xFu) == ring_pos(&d1.r[3]),
	      "Set TR Dequeue Pointer");
	CHECK(clear_halt(&d1, 0x81) == CC_OK &&
	      model_xhci_halts_cleared(1, 0x81) == 1,
	      "CLEAR_FEATURE(ENDPOINT_HALT)");
	CHECK(csw(&d1, &res) == 1 && res == 8, "CSW failed, residue 8");
	CHECK(bot(&d1, sense6, 6, 1, 18, CBUF, NULL) == 0 &&
	      mem[CBUF + 2] == 5 && mem[CBUF + 12] == 0x20,
	      "sense ILLEGAL REQUEST 05/20");
	CHECK(ctrl(&d1, 0x21, 0xFF, 0, 0, 0, 0, NULL) == CC_OK,
	      "Bulk-Only Mass Storage Reset");

	/* IDT: a CBW from four immediate-data TRBs */
	cbw(&d1, inquiry, 6, 1, 36);
	for (i = 0; i < 4; i++)
		ring_put(&d1.r[4], g32(CBWB + 8 * i), g32(CBWB + 8 * i + 4),
			 i < 3 ? 8 : 7, TY(T_NORMAL) | TRB_IDT |
			 (i < 3 ? TRB_CH : TRB_IOC | TRB_BEI));
	wr(IMAN, 3);
	wr(DBR(1), 4);
	CHECK(wait_ev(E_XFER, 1, 4, e, 5) && e[2] >> 24 == CC_OK,
	      "CBW from immediate data");
	CHECK(!(rd(IMAN) & 1), "BEI: no interrupt");
	/* interrupt moderation: 12000 x 250 ns = 3 ticks */
	wr(IMOD, 12000);
	CHECK(cmd(0, 0, 0, TY(T_NOOP_CMD), NULL) == CC_OK &&
	      (rd(IMAN) & 1), "interrupt (IMODC was 0)");
	wr(IMAN, 3);
	ring_put(&cr, 0, 0, 0, TY(T_NOOP_CMD));
	wr(DBR(0), 0);
	ticks(1);
	CHECK(!(rd(IMAN) & 1), "moderated: no interrupt yet");
	ticks(3);
	CHECK(rd(IMAN) & 1, "interrupt after the interval");
	ev_pump();
	CHECK(ev_take(E_CMD, -1, -1, e), "the No Op completion");
	wr(IMOD, 0);
	wr(IMAN, 3);
	CHECK(xfer(&d1, 3, CBUF, 36, NULL) == CC_OK && csw(&d1, NULL) == 0,
	      "INQUIRY through IDT CBW");
	/* No Op TDs up to the Link, then a TD chained across it */
	while (d1.r[3].enq != d1.r[3].n - 3)
		ring_put(&d1.r[3], 0, 0, 0, TY(T_NOOP) |
			 (d1.r[3].enq == d1.r[3].n - 4 ? TRB_IOC : 0));
	cbw(&d1, (const uint8_t[10]){ 0x28, 0, 0, 0, 0, 100, 0, 0, 8, 0 },
	    10, 1, 4096);
	CHECK(xfer(&d1, 4, CBWB, 31, NULL) == CC_OK, "CBW");
	memset(mem + BULK3, 0, 8192);
	a1 = ring_put(&d1.r[3], ba(BULK3), 0, 1000, TY(T_NORMAL) | TRB_CH |
		      TRB_IOC);
	a2 = ring_put(&d1.r[3], ba(BULK3 + 1000), 0, 2096, TY(T_NORMAL) |
		      TRB_CH);
	a3 = ring_put(&d1.r[3], ba(BULK3 + 3096), 0, 1000, TY(T_NORMAL) |
		      TRB_CH);
	ring_put(&d1.r[3], 0x1234ABCD, 0, 0, TY(T_EVDATA) | TRB_IOC);
	CHECK(a3 == ba(d1.r[3].base), "TD crosses the Link (%08x %08x)", a2,
	      a3);
	wr(DBR(1), 3);
	CHECK(wait_ev(E_XFER, 1, 3, e, 5) && e[2] >> 24 == CC_OK &&
	      !(e[3] & 4), "No Op TRB event");
	CHECK(wait_ev(E_XFER, 1, 3, e, 5) && e[0] == a1 &&
	      e[2] == (uint32_t)CC_OK << 24, "IOC on the first TRB");
	CHECK(wait_ev(E_XFER, 1, 3, e, 5) && e[0] == 0x1234ABCD &&
	      (e[3] & 4) && (e[2] & 0xFFFFFF) == 4096 && e[2] >> 24 == CC_OK,
	      "Event Data: EDTLA 4096");
	CHECK(!memcmp(mem + BULK3, image + 100 * 512, 4096), "data across "
	      "the Link");
	CHECK(csw(&d1, NULL) == 0, "CSW");
	/* a short packet inside a two-TRB TD (ISP on the first) */
	cbw(&d1, (const uint8_t[10]){ 0x28, 0, 0, 0, 0, 7, 0, 0, 3, 0 },
	    10, 1, 8192);
	CHECK(xfer(&d1, 4, CBWB, 31, NULL) == CC_OK, "CBW");
	a1 = ring_put(&d1.r[3], ba(BULK3), 0, 4096, TY(T_NORMAL) | TRB_CH |
		      TRB_ISP);
	ring_put(&d1.r[3], ba(BULK3 + 4096), 0, 4096, TY(T_NORMAL) | TRB_IOC);
	wr(DBR(1), 3);
	CHECK(wait_ev(E_XFER, 1, 3, e, 5) && e[0] == a1 &&
	      e[2] >> 24 == CC_SHORT && (e[2] & 0xFFFFFF) == 4096 - 1536,
	      "Short Packet on the ISP TRB, residue 2560");
	ticks(2);
	ev_pump();
	CHECK(!ev_take(E_XFER, 1, 3, e), "the rest of the TD skipped");
	CHECK(csw(&d1, &res) == 0 && res == 8192 - 1536, "CSW residue 6656");

	/* forced STALL after 2 packets */
	CHECK(model_xhci_stall_ep(1, 0x81, 2) == 0, "stall_ep");
	cbw(&d1, (const uint8_t[10]){ 0x28, 0, 0, 0, 0, 0, 0, 0, 16, 0 },
	    10, 1, 8192);
	CHECK(xfer(&d1, 4, CBWB, 31, NULL) == CC_OK, "CBW");
	a1 = ring_pos(&d1.r[3]);
	CHECK(xfer(&d1, 3, BULK3, 8192, &res) == CC_STALL && res == 6144,
	      "Stall Error after 2048 bytes (residue %u)", res);
	CHECK((g32(octx(1, 3)) & 7) == 2 &&
	      (g32(octx(1, 3) + 8) & ~0xFu) == a1, "Halted at the TRB");
	ep_recover(&d1, 3);
	CHECK(clear_halt(&d1, 0x81) == CC_OK &&
	      model_xhci_halts_cleared(1, 0x81) == 2, "halt cleared");
	CHECK(csw(&d1, &res) == 1 && res == 6144, "CSW status 1, residue");
	/* transaction errors within CErr, then exhausting it */
	CHECK(model_xhci_xact_errors(1, 0x02, 2) == 0, "xact_errors");
	CHECK(bot(&d1, tur, 6, 0, 0, 0, NULL) == 0, "2 errors < CErr 3");
	model_xhci_xact_errors(1, 0x02, 3);
	cbw(&d1, tur, 6, 0, 0);
	CHECK(xfer(&d1, 4, CBWB, 31, NULL) == CC_XACT &&
	      (g32(octx(1, 4)) & 7) == 2, "3 errors: Transaction Error, Halted");
	n = (int)V(MODEL_XHCI_V_TOGGLE);
	ep_recover(&d1, 4);
	CHECK(clear_halt(&d1, 0x02) == CC_OK, "clear halt OUT");
	CHECK(bot(&d1, tur, 6, 0, 0, 0, NULL) == 0 &&
	      (int)V(MODEL_XHCI_V_TOGGLE) == n, "recovered, toggles in step");
	/* soft retry: Reset Endpoint TSP 1, the doorbell restarts the TRB */
	model_xhci_xact_errors(1, 0x02, 3);
	cbw(&d1, tur, 6, 0, 0);
	a1 = ring_put(&d1.r[4], ba(CBWB), 0, 31, TY(T_NORMAL) | TRB_IOC);
	wr(DBR(1), 4);
	CHECK(wait_ev(E_XFER, 1, 4, e, 10) && e[2] >> 24 == CC_XACT &&
	      e[0] == a1, "Transaction Error again");
	CHECK(cmd_ep(T_RESET_EP, 1, 4, 1) == CC_OK, "Reset Endpoint TSP 1");
	wr(DBR(1), 4);
	CHECK(wait_ev(E_XFER, 1, 4, e, 10) && e[2] == (uint32_t)CC_OK << 24 &&
	      e[0] == a1, "the failed TRB retried");
	CHECK(csw(&d1, NULL) == 0 && (int)V(MODEL_XHCI_V_TOGGLE) == n,
	      "TSP 1 kept the sequence number");
	/* CErr 0: unlimited retries */
	ictx_clear();
	p32(ictx(0), 1u << 4);
	p32(ictx(0) + 4, 1u << 4);
	in_ep(&d1, 4, 2, 1024, 0, 0);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_CONFIG) | 1u << 24, NULL) == CC_OK,
	      "drop + add bulk OUT with CErr 0");
	CHECK(clear_halt(&d1, 0x02) == CC_OK, "resync the OUT sequence");
	model_xhci_xact_errors(1, 0x02, 5);
	CHECK(bot(&d1, tur, 6, 0, 0, 0, NULL) == 0, "CErr 0: retried 5 times");
	/* a CLEAR_FEATURE the host side does not follow: toggle mismatch */
	VEXP(MODEL_XHCI_V_TOGGLE, (clear_halt(&d1, 0x81),
				bot(&d1, tur, 6, 0, 0, 0, NULL)));

	/* Stop Endpoint / Set TR Dequeue / Reset Endpoint states */
	CHECK(cmd_ep(T_STOP_EP, 1, 3, 0) == CC_OK &&
	      (g32(octx(1, 3)) & 7) == 3, "Stop Endpoint (idle)");
	ticks(2);
	ev_pump();
	CHECK(!ev_take(E_XFER, 1, 3, e), "no Transfer Event when idle");
	CHECK(cmd_ep(T_STOP_EP, 1, 3, 0) == CC_CSE, "Stop when Stopped: CSE");
	CHECK(cmd_ep(T_RESET_EP, 1, 3, 0) == CC_CSE, "Reset when not Halted");
	CHECK(cmd(ring_pos(&d1.r[3]) | (uint32_t)d1.r[3].cyc, 0, 0,
		  TY(T_SET_DEQ) | 3u << 16 | 1u << 24, NULL) == CC_OK,
	      "Set TR Dequeue when Stopped");
	wr(DBR(1), 3);
	CHECK((g32(octx(1, 3)) & 7) == 1, "doorbell: Running again");
	CHECK(cmd(ring_pos(&d1.r[3]) | (uint32_t)d1.r[3].cyc, 0, 0,
		  TY(T_SET_DEQ) | 3u << 16 | 1u << 24, NULL) == CC_CSE,
	      "Set TR Dequeue when Running: CSE");
	CHECK(bot(&d1, tur, 6, 0, 0, 0, NULL) == 0, "still works");
	/* command completion codes for wrong slots / endpoints */
	CHECK(cmd(0, 0, 0, TY(T_DISABLE) | 5u << 24, NULL) == CC_SLOT_NE,
	      "Disable Slot 5: Slot Not Enabled");
	VEXP(MODEL_XHCI_V_CMD_RANGE, cc = cmd(0, 0, 0, TY(T_DISABLE), NULL));
	CHECK(cc == CC_TRB, "slot 0: TRB Error");
	VEXP(MODEL_XHCI_V_CMD_RANGE, cc = cmd_ep(T_RESET_EP, 1, 0, 0));
	CHECK(cc == CC_TRB, "endpoint 0: TRB Error");
	CHECK(cmd_ep(T_STOP_EP, 1, 9, 0) == CC_EP_NE, "disabled endpoint");
	CHECK(cmd(0, 0, 0, TY(T_ENABLE), &s) == CC_OK && s == 2, "slot 2");
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_CONFIG) | 2u << 24, NULL) == CC_CSE,
	      "Configure Endpoint in Enabled: CSE");
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_EVAL) | 2u << 24, NULL) == CC_CSE,
	      "Evaluate Context in Enabled: CSE");
	CHECK(cmd(0, 0, 0, TY(T_DISABLE) | 2u << 24, NULL) == CC_OK,
	      "Disable Slot 2");
	for (i = 0; i < 15; i++)
		cmd(0, 0, 0, TY(T_ENABLE), NULL);
	CHECK(model_xhci_slots_enabled() == 16 &&
	      cmd(0, 0, 0, TY(T_ENABLE), NULL) == CC_NO_SLOTS,
	      "No Slots Available");
	for (i = 2; i <= 16; i++)
		cmd(0, 0, 0, TY(T_DISABLE) | (uint32_t)i << 24, NULL);
	CHECK(model_xhci_slots_enabled() == 1, "slots disabled again");
	/* a request the device does not know: ep0 STALL */
	CHECK(ctrl(&d1, 0x80, 6, 0x2200, 0, 64, CBUF, NULL) == CC_STALL &&
	      (g32(octx(1, 1)) & 7) == 2, "unknown request: ep0 Halted");
	ep_recover(&d1, 1);
	CHECK(ctrl(&d1, 0x80, 8, 0, 0, 1, CBUF, &act) == CC_OK && act == 1 &&
	      mem[CBUF] == 1, "GET_CONFIGURATION after the STALL");
	CHECK(ev_seg1 > 0, "events went through both ERST segments");

	/* LS keyboard on USB 2 port 3: needs a port reset */
	CHECK(model_xhci_attach_kbd(3, MODEL_XHCI_SPEED_LS) == 0,
	      "attach LS keyboard");
	CHECK(wait_ev(E_PORT, -1, -1, e, 2) && e[0] >> 24 == 3,
	      "port 3 status change");
	v = rd(PORTSC(3));
	CHECK((v & (PS_CCS | PS_PED | PS_CSC)) == (PS_CCS | PS_CSC) &&
	      PS_PLS(v) == 7 && PS_SPD(v) == 2, "USB 2 port: connected, "
	      "disabled, Polling, LS (%08x)", v);
	wr(PORTSC(3), PS_PP | PS_CSC);
	wr(PORTSC(3), PS_PP | PS_PR);
	ticks(3);
	CHECK(rd(PORTSC(3)) & PS_PR, "PR held");
	VEXP(MODEL_XHCI_V_PORT_RESET, wr(PORTSC(3), PS_PP | PS_PR));
	for (n = 3; !(rd(PORTSC(3)) & PS_PRC) && n < 30; n++)
		ticks(1);
	v = rd(PORTSC(3));
	CHECK(n >= 10 && (v & (PS_PED | PS_PRC)) == (PS_PED | PS_PRC) &&
	      !(v & PS_PR) && PS_PLS(v) == 0, "reset done after %d ticks", n);
	CHECK(port_events(3) == 1, "one port event for PRC");
	wr(PORTSC(3), PS_PP | PS_PRC);
	memset(&kb, 0, sizeof kb);
	kb.port = 3;
	kb.speed = 2;
	kb.mps0 = 8;
	CHECK(enable_slot(&kb) == CC_OK && kb.slot == 2, "keyboard slot 2");
	CHECK(address(&kb, 0) == CC_OK && model_xhci_dev_state(3) == 2,
	      "keyboard addressed");
	CHECK(ctrl(&kb, 0x80, 6, 0x0100, 0, 18, CBUF, &act) == CC_OK &&
	      act == 18 && mem[CBUF + 7] == 8, "keyboard device descriptor");
	CHECK(ctrl(&kb, 0x80, 6, 0x0200, 0, 34, CBUF, &act) == CC_OK &&
	      act == 34 && mem[CBUF + 14] == 3 && mem[CBUF + 15] == 1 &&
	      mem[CBUF + 16] == 1 && mem[CBUF + 19] == 0x21 &&
	      mem[CBUF + 29] == 0x81 && mem[CBUF + 30] == 3,
	      "HID boot keyboard configuration");
	ictx_clear();
	p32(ictx(0) + 4, 1u | 1u << 3);
	p32(ictx(1), 3u << 27 | 2u << 20);
	p32(ictx(1) + 4, 3u << 16);
	in_ep(&kb, 3, 7, 8, 3, 3);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_CONFIG) | 2u << 24, NULL) == CC_OK,
	      "configure interrupt IN");
	CHECK(ctrl(&kb, 0x00, 9, 1, 0, 0, 0, NULL) == CC_OK, "SET_CONFIG");
	CHECK(ctrl(&kb, 0x21, 0x0B, 0, 0, 0, 0, NULL) == CC_OK &&
	      ctrl(&kb, 0xA1, 0x03, 0, 0, 1, CBUF, &act) == CC_OK &&
	      mem[CBUF] == 0, "SET_PROTOCOL boot");
	CHECK(ctrl(&kb, 0x21, 0x0A, 0, 0, 0, 0, NULL) == CC_OK, "SET_IDLE");
	CHECK(ctrl(&kb, 0x81, 6, 0x2200, 0, 63, CBUF, &act) == CC_OK &&
	      act == 63 && mem[CBUF] == 0x05 && mem[CBUF + 3] == 0x06,
	      "report descriptor");
	mem[MISC] = 0x02;
	CHECK(ctrl(&kb, 0x21, 0x09, 0x0200, 0, 1, MISC, NULL) == CC_OK &&
	      model_xhci_kbd_leds(3) == 2, "SET_REPORT LEDs");
	CHECK(ctrl(&kb, 0xA1, 0x01, 0x0100, 0, 8, CBUF, &act) == CC_OK &&
	      act == 8, "GET_REPORT");
	/* interrupt IN: NAK, Stop (Length Invalid), resume, report */
	a1 = ring_put(&kb.r[3], ba(KBUF), 0, 8, TY(T_NORMAL) | TRB_ISP |
		      TRB_IOC);
	wr(DBR(2), 3);
	ticks(10);
	ev_pump();
	CHECK(!ev_take(E_XFER, 2, 3, e), "no report: NAK");
	CHECK(cmd_ep(T_STOP_EP, 2, 3, 0) == CC_OK, "Stop Endpoint");
	ev_pump();
	CHECK(ev_take(E_XFER, 2, 3, e) && e[0] == a1 &&
	      e[2] >> 24 == CC_STOPPED_LI, "Stopped - Length Invalid");
	wr(DBR(2), 3);
	CHECK(model_xhci_kbd_push(3, (const uint8_t[8]){ 2, 0, 4, 0, 0, 0,
							   0, 0 }) == 0,
	      "kbd_push");
	CHECK(wait_ev(E_XFER, 2, 3, e, 10) && e[0] == a1 &&
	      e[2] == (uint32_t)CC_OK << 24 && mem[KBUF] == 2 &&
	      mem[KBUF + 2] == 4, "report received");
	/* PED write 1 disables a USB 2 port; transfers fail at once */
	wr(PORTSC(3), PS_PP | PS_PED);
	v = rd(PORTSC(3));
	CHECK(!(v & PS_PED) && !(v & PS_PEC), "PED cleared, no PEC");
	CHECK(xfer(&kb, 3, KBUF, 8, NULL) == CC_XACT, "disabled port: "
	      "Transaction Error");
	CHECK(port_reset(3), "port re-enabled");
	CHECK(cmd(0, 0, 0, TY(T_RESET_DEV) | 2u << 24, NULL) == CC_OK &&
	      g32(octx(2, 0) + 12) >> 27 == 1 && (g32(octx(2, 3)) & 7) == 0,
	      "Reset Device: Default, endpoints disabled");
	CHECK(address(&kb, 0) == CC_OK && model_xhci_dev_state(3) == 2,
	      "keyboard addressed again");
	/* unplug with a control transfer queued */
	ring_put(&kb.r[1], 0x01000680, 0x00120000, 8, TY(T_SETUP) | TRB_IDT |
		 3u << 16);
	ring_put(&kb.r[1], ba(CBUF), 0, 18, TY(T_DATA) | TRB_DIR | TRB_IOC);
	ring_put(&kb.r[1], 0, 0, 0, TY(T_STATUS) | TRB_IOC);
	wr(DBR(2), 1);
	model_xhci_detach(3);
	CHECK(wait_ev(E_XFER, 2, 1, e, 3) && e[2] >> 24 == CC_XACT,
	      "unplugged: Transaction Error");
	CHECK(port_events(3) == 1 && !(rd(PORTSC(3)) & PS_CCS) &&
	      (rd(PORTSC(3)) & PS_CSC) && model_xhci_dev_state(3) == 0,
	      "disconnect seen");
	wr(PORTSC(3), PS_PP | PS_CSC);
	CHECK(cmd(0, 0, 0, TY(T_DISABLE) | 2u << 24, NULL) == CC_OK,
	      "Disable Slot");

	/* Reset Device on the disk */
	CHECK(cmd(0, 0, 0, TY(T_RESET_DEV) | 1u << 24, NULL) == CC_OK &&
	      g32(octx(1, 0) + 12) >> 27 == 1 &&
	      (g32(octx(1, 0) + 12) & 0xFF) == 0 &&
	      (g32(octx(1, 3)) & 7) == 0 && g32(octx(1, 0)) >> 27 == 1,
	      "Reset Device");
	CHECK(cmd(0, 0, 0, TY(T_RESET_DEV) | 1u << 24, NULL) == CC_CSE,
	      "Reset Device in Default: CSE");
	/* USB 3 port: warm reset, power off / on, U3 and back */
	wr(PORTSC(1), PS_PP | (1u << 31));
	CHECK(rd(PORTSC(1)) & PS_PR, "WPR: reset in progress");
	CHECK(wait_ev(E_PORT, -1, -1, e, 5) && e[0] >> 24 == 1 &&
	      (rd(PORTSC(1)) & (PS_PRC | (1u << 19) | PS_PED)) ==
	      (PS_PRC | (1u << 19) | PS_PED), "warm reset: PRC, WRC, PED");
	wr(PORTSC(1), PS_PP | PS_PRC | (1u << 19));
	wr(PORTSC(1), 0);
	v = rd(PORTSC(1));
	CHECK(!(v & (PS_PP | PS_CCS | PS_PED)) && PS_PLS(v) == 4,
	      "port power off");
	wr(PORTSC(1), PS_PP);
	CHECK(wait_ev(E_PORT, -1, -1, e, 5) && (rd(PORTSC(1)) & (PS_CCS |
	      PS_PED | PS_CSC)) == (PS_CCS | PS_PED | PS_CSC),
	      "power on: the link trains again");
	wr(PORTSC(1), PS_PP | PS_CSC);
	wr(PORTSC(1), PS_PP | (1u << 16) | 3u << 5);
	CHECK(PS_PLS(rd(PORTSC(1))) == 3, "U3");
	wr(PORTSC(1), PS_PP | (1u << 16));
	CHECK(PS_PLS(rd(PORTSC(1))) == 0 && (rd(PORTSC(1)) & (1u << 22)),
	      "back in U0 with PLC");
	wr(PORTSC(1), PS_PP | (1u << 22));
	port_events(1);
	/* R/S 0: halted at the next tick */
	wr(USBCMD, CMD_INTE);
	ticks(1);
	CHECK(rd(USBSTS) & STS_HCH, "HCH after R/S 0");
	VEXP(MODEL_XHCI_V_DB_TARGET, wr(DBR(0), 0));
	CHECK(model_xhci_host_errors() == 0, "no host errors in phase A");
	model_xhci_dump(stdout);
	no_stray_violations("phase A");
	harvest();
	model_xhci_detach(1);
}

/* ---- phase B: 64-byte contexts, no scratchpad, no legacy, USB 2 disks ---- */

static void
phase_b(void)
{
	struct tdev hs, fs;
	uint32_t v, e[4], res, a1, act;
	int i, n, cc;

	model_xhci_config(1, 0, 0);
	model_xhci_init();
	CSZ = 64;
	CHECK(rd(0x10) & 4, "CSZ 1");
	CHECK((rd(0x10) >> 16) * 4 == 0x510 && model_xhci_legsup() == 0 &&
	      rd(0x500) == 0, "no legacy capability");
	CHECK(rd(8) >> 21 == 0, "no scratchpad buffers");
	bringup(0, 1, 1);
	CHECK(model_xhci_scratch_ok(), "scratch ok with none");

	/* HS disk on port 4: FS until the reset, then HS */
	image2 = calloc(BLOCKS2, 512);
	for (i = 0; i < (int)(BLOCKS2 * 512); i++)
		image2[i] = (uint8_t)(i * 3 + (i >> 9) * 5);
	CHECK(model_xhci_attach_msc(4, MODEL_XHCI_SPEED_HS, image, BLOCKS) ==
	      0, "attach HS disk");
	CHECK(port_events(4) == 1 && PS_SPD(rd(PORTSC(4))) == 1,
	      "HS device seen as FS before the reset");
	wr(PORTSC(4), PS_PP | PS_CSC);
	CHECK(port_reset(4) && PS_SPD(rd(PORTSC(4))) == 3, "HS after reset");
	setup_msc(&hs, 4, 3);
	CHECK(bot(&hs, (const uint8_t[6]){ 0 }, 6, 0, 0, 0, NULL) == 1,
	      "HS disk: UNIT ATTENTION");
	CHECK((g32(octx(hs.slot, 3)) & 7) == 1 &&
	      (g32(octx(hs.slot, 3) + 4) >> 16) == 512 &&
	      g32(octx(hs.slot, 0) + 12) >> 27 == 3, "64-byte output context");
	for (i = 0; i < 65536; i++)
		mem[BULK1 + i] = (uint8_t)(i * 11 + 1);
	CHECK(rw10(&hs, 1, 2000, 128, BULK1) == 0 &&
	      !memcmp(image + 2000 * 512, mem + BULK1, 65536), "HS WRITE 64K");
	memset(mem + BULK2, 0, 65536);
	CHECK(rw10(&hs, 0, 2000, 128, BULK2) == 0 &&
	      !memcmp(mem + BULK2, mem + BULK1, 65536), "HS READ 64K");
	CHECK(bot(&hs, (const uint8_t[6]){ 0 }, 6, 0, 0, 0, NULL) == 0,
	      "HS disk ready");
	CHECK(ctrl(&hs, 0x80, 6, 0x0600, 0, 10, CBUF, &act) == CC_OK &&
	      act == 10 && mem[CBUF + 1] == 6, "device qualifier");

	/* FS disk on port 3 */
	CHECK(model_xhci_attach_msc(3, MODEL_XHCI_SPEED_FS, image2, BLOCKS2) ==
	      0, "attach FS disk");
	CHECK(port_events(3) == 1, "port 3 event");
	wr(PORTSC(3), PS_PP | PS_CSC);
	CHECK(port_reset(3) && PS_SPD(rd(PORTSC(3))) == 1, "FS after reset");
	setup_msc(&fs, 3, 1);
	/* Stop Endpoint in the middle of a 32 KiB TD, then resume */
	cbw(&fs, (const uint8_t[10]){ 0x28, 0, 0, 0, 0, 10, 0, 0, 64, 0 },
	    10, 1, 32768);
	CHECK(xfer(&fs, 4, CBWB, 31, NULL) == CC_OK, "CBW");
	memset(mem + BULK3, 0, 32768);
	a1 = ring_put(&fs.r[3], ba(BULK3), 0, 32768, TY(T_NORMAL) | TRB_ISP |
		      TRB_IOC);
	wr(DBR(fs.slot), 3);
	ticks(3);
	CHECK(cmd_ep(T_STOP_EP, fs.slot, 3, 0) == CC_OK, "Stop mid-TD");
	ev_pump();
	CHECK(ev_take(E_XFER, fs.slot, 3, e) && e[0] == a1 &&
	      e[2] >> 24 == CC_STOPPED, "Stopped event");
	res = e[2] & 0xFFFFFF;
	CHECK(res > 0 && res < 32768 && (32768 - res) % 64 == 0,
	      "residue %u in whole packets", res);
	CHECK((g32(octx(fs.slot, 3)) & 7) == 3 &&
	      (g32(octx(fs.slot, 3) + 8) & ~0xFu) == a1, "Stopped at the TRB");
	wr(DBR(fs.slot), 3);
	CHECK(wait_ev(E_XFER, fs.slot, 3, e, 100) && e[0] == a1 &&
	      e[2] == (uint32_t)CC_OK << 24, "resumed TD completes");
	CHECK(!memcmp(mem + BULK3, image2 + 10 * 512, 32768),
	      "resumed data intact");
	CHECK(csw(&fs, &res) == 0 && res == 0, "CSW");
	/* babble: ep0 MPS 8 for a 64-byte ep0 */
	ictx_clear();
	p32(ictx(0) + 4, 2);
	p32(ictx(2) + 4, 4u << 3 | 8u << 16);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_EVAL) | (uint32_t)fs.slot << 24,
		  NULL) == CC_OK, "Evaluate Context MPS 8");
	CHECK(ctrl(&fs, 0x80, 6, 0x0100, 0, 18, CBUF, NULL) == CC_BABBLE,
	      "Babble Detected");
	ep_recover(&fs, 1);
	p32(ictx(2) + 4, 4u << 3 | 64u << 16);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_EVAL) | (uint32_t)fs.slot << 24,
		  NULL) == CC_OK, "Evaluate Context MPS 64");
	CHECK(model_xhci_xact_errors(3, 0x00, 1) == 0 &&
	      ctrl(&fs, 0x80, 6, 0x0100, 0, 18, CBUF, &act) == CC_OK &&
	      act == 18, "ep0 retry within CErr");

	/* Event Ring Full: stop advancing ERDP */
	ev_autoack = 0;
	for (i = 0; i < 3; i++) {
		for (n = 0; n < 7; n++)
			ring_put(&cr, 0, 0, 0, TY(T_NOOP_CMD));
		wr(DBR(0), 0);
		ticks(1);
	}
	n = 0;
	cc = 0;
	while (ev_fetch(e)) {
		n++;
		if (((e[3] >> 10) & 63) == E_HC && e[2] >> 24 == CC_FULL)
			cc = n;
	}
	CHECK(n == 16 && cc == 16, "16 events, the last Event Ring Full "
	      "(%d, %d)", n, cc);
	CHECK(V(MODEL_XHCI_V_EVENT_FULL) == 1, "event-ring-full counted");
	ev_autoack = 1;
	erdp_update();
	CHECK(cmd(0, 0, 0, TY(T_NOOP_CMD), NULL) == CC_OK, "events again");
	/* SET_INTERFACE resets the device's toggles: the host follows */
	CHECK(ctrl(&fs, 0x01, 11, 0, 0, 0, 0, NULL) == CC_OK, "SET_INTERFACE");
	ictx_clear();
	p32(ictx(0), 3u << 3);
	p32(ictx(0) + 4, 3u << 3);
	in_ep(&fs, 3, 6, 64, 3, 0);
	in_ep(&fs, 4, 2, 64, 3, 0);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_CONFIG) | (uint32_t)fs.slot << 24,
		  NULL) == CC_OK, "drop + add both bulk endpoints");
	CHECK(bot(&fs, (const uint8_t[6]){ 0 }, 6, 0, 0, 0, NULL) == 0 &&
	      V(MODEL_XHCI_V_TOGGLE) == 0, "FS disk after SET_INTERFACE");
	/* Configure Endpoint DC */
	CHECK(cmd(0, 0, 0, TY(T_CONFIG) | 1u << 9 | (uint32_t)hs.slot << 24,
		  NULL) == CC_OK && g32(octx(hs.slot, 0) + 12) >> 27 == 2 &&
	      (g32(octx(hs.slot, 3)) & 7) == 0 &&
	      (g32(octx(hs.slot, 4)) & 7) == 0, "Deconfigure: Addressed");
	/* MFINDEX Wrap Event */
	wr(USBCMD, CMD_RS | CMD_INTE | 0x400);
	for (n = 0; n < 2100; n++) {
		model_xhci_tick();
		ev_pump();
		if (ev_take(39, -1, -1, e))
			break;
	}
	CHECK(n < 2048 && rd(MFINDEX) < 16, "MFINDEX Wrap Event (%d)", n);
	v = rd(USBSTS);
	CHECK(!(v & STS_HSE) && model_xhci_host_errors() == 0,
	      "no host error in phase B");
	model_xhci_dump(stdout);
	vexp_n++;			/* the Event Ring Full */
	no_stray_violations("phase B");
	harvest();
	model_xhci_detach(3);
	model_xhci_detach(4);
}

/* ---- phase C: the BIOS that never lets go, and the violations ------------ */

static void
phase_c(void)
{
	struct tdev d, k;
	uint32_t e[4], res, act;
	int cc, n, s;

	model_xhci_config(0, 2, 2);
	model_xhci_init();
	CSZ = 32;
	ticks(5);
	model_xhci_mmio_write(0x503, 1, 1);
	ticks(100);
	CHECK(model_xhci_legsup() & (1u << 16), "BIOS never lets go");
	VEXP(MODEL_XHCI_V_BIOS_OWNS, wr(CONFIG, 16));
	ticks(1000);
	n = (int)V(MODEL_XHCI_V_BIOS_OWNS);
	wr(CONFIG, 16);
	CHECK((int)V(MODEL_XHCI_V_BIOS_OWNS) == n, "given up on after 1 s");
	VEXP(MODEL_XHCI_V_MMIO, model_xhci_mmio_write(USBCMD, 1, 0));
	VEXP(MODEL_XHCI_V_MMIO, wr(0x04, 0));

	/* scratchpad array with the same page twice; no event ring */
	memset(mem + DCBAA, 0, 0x800);
	p64(SCRARR, ba(SCRP));
	p64(SCRARR + 8, ba(SCRP));
	p64(DCBAA, ba(SCRARR));
	wr64(DCBAAP, ba(DCBAA));
	VEXP(MODEL_XHCI_V_SCRATCHPAD,
	     VEXP(MODEL_XHCI_V_RUN_UNREADY, wr(USBCMD, CMD_RS)));
	CHECK(!model_xhci_scratch_ok(), "scratchpad rejected");
	wr(USBCMD, 0);
	ticks(1);
	CHECK(rd(USBSTS) & STS_HCH, "halted");
	wr(ERSTSZ, 0);
	VEXP(MODEL_XHCI_V_ERST, wr(ERSTBA, ba(ERSTB)));
	bringup(2, 1, 1);
	CHECK(model_xhci_scratch_ok(), "scratchpad accepted now");
	VEXP(MODEL_XHCI_V_ERDP_RANGE, wr(ERDP, ba(MISC)));
	erdp_update();
	VEXP(MODEL_XHCI_V_DB_TARGET, wr(DBR(0), 1));
	VEXP(MODEL_XHCI_V_DB_DISABLED, wr(DBR(9), 1));
	VEXP(MODEL_XHCI_V_TRB_TYPE, cc = cmd(0, 0, 0, TY(T_NORMAL), NULL));
	CHECK(cc == CC_TRB, "Normal TRB on the command ring: TRB Error");

	/* SS disk on port 2 */
	CHECK(model_xhci_attach_msc(2, MODEL_XHCI_SPEED_SS, image, BLOCKS) ==
	      0, "attach SS disk on port 2");
	ticks(3);
	CHECK(port_events(2) == 1, "port 2 event");
	memset(&d, 0, sizeof d);
	d.port = 2;
	d.speed = 4;
	d.mps0 = 512;
	CHECK(enable_slot(&d) == CC_OK, "slot");
	p64(DCBAA + 8 * (uint32_t)d.slot, 0);
	VEXP(MODEL_XHCI_V_DCBAA, cc = address(&d, 0));
	CHECK(cc == CC_PARAM, "no output context: Parameter Error");
	p64(DCBAA + 8 * (uint32_t)d.slot, ba(OCTX(d.slot)));
	in_slot_ep0(&d, 1);
	p32(ictx(0) + 4, 1);
	VEXP(MODEL_XHCI_V_INPUT_CTX, cc = cmd(ba(ICTX), 0, 0, TY(T_ADDRESS) |
					   (uint32_t)d.slot << 24, NULL));
	CHECK(cc == CC_PARAM, "A1 missing: Parameter Error");
	in_slot_ep0(&d, 1);
	memcpy(mem + ICTX2, mem + ICTX, 3 * 32);
	VEXP(MODEL_XHCI_V_ALIGN, cc = cmd(ba(ICTX2), 0, 0, TY(T_ADDRESS) |
				       (uint32_t)d.slot << 24, NULL));
	CHECK(cc == CC_OK && model_xhci_dev_state(2) == 2,
	      "addressed from a 32-byte aligned input context");
	/* Setup TRB without IDT */
	ring_put(&d.r[1], 0x00000880, 0x00010000, 8, TY(T_SETUP) | 3u << 16);
	ring_put(&d.r[1], ba(CBUF), 0, 1, TY(T_DATA) | TRB_DIR);
	ring_put(&d.r[1], 0, 0, 0, TY(T_STATUS) | TRB_IOC);
	VEXP(MODEL_XHCI_V_TRB_FIELD, (wr(DBR(d.slot), 1),
				   wait_ev(E_XFER, d.slot, 1, e, 5)));
	/* Status stage straight after a Setup with wLength 18 */
	ring_put(&d.r[1], 0x01000680, 0x00120000, 8, TY(T_SETUP) | TRB_IDT |
		 3u << 16);
	ring_put(&d.r[1], 0, 0, 0, TY(T_STATUS) | TRB_DIR | TRB_IOC);
	VEXP(MODEL_XHCI_V_CTRL_SEQ, (wr(DBR(d.slot), 1),
				  wait_ev(E_XFER, d.slot, 1, e, 5)));
	n = model_xhci_dev_addr(2);
	VEXP(MODEL_XHCI_V_SET_ADDRESS, cc = ctrl(&d, 0x00, 5, 9, 0, 0, 0, NULL));
	CHECK(cc == CC_OK && model_xhci_dev_addr(2) == n,
	      "SET_ADDRESS on the ring: the device keeps its address");
	/* endpoint contexts that do not fit */
	ictx_clear();
	p32(ictx(0) + 4, 1u | 1u << 3 | 1u << 4);
	p32(ictx(1), 4u << 27);
	p32(ictx(1) + 4, 2u << 16);
	in_ep(&d, 3, 6, 0, 3, 0);
	in_ep(&d, 4, 2, 1024, 3, 0);
	VEXP(MODEL_XHCI_V_EP_CONFIG, cc = cmd(ba(ICTX), 0, 0, TY(T_CONFIG) |
					   (uint32_t)d.slot << 24, NULL));
	CHECK(cc == CC_PARAM, "MPS 0: Parameter Error");
	in_ep(&d, 3, 6, 1024, 3, 0);
	p32(ictx(1), 1u << 27);
	VEXP(MODEL_XHCI_V_CTX_ENTRIES, cc = cmd(ba(ICTX), 0, 0, TY(T_CONFIG) |
					     (uint32_t)d.slot << 24, NULL));
	CHECK(cc == CC_OK, "Context Entries too small (accepted)");
	CHECK(ctrl(&d, 0x00, 9, 1, 0, 0, 0, NULL) == CC_OK, "SET_CONFIG");
	CHECK(bot(&d, (const uint8_t[6]){ 0 }, 6, 0, 0, 0, NULL) == 1,
	      "UNIT ATTENTION");
	/* a buffer across 64 KiB */
	cbw(&d, (const uint8_t[10]){ 0x28, 0, 0, 0, 0, 3, 0, 0, 2, 0 },
	    10, 1, 1024);
	CHECK(xfer(&d, 4, CBWB, 31, NULL) == CC_OK, "CBW");
	VEXP(MODEL_XHCI_V_BOUNDARY, cc = xfer(&d, 3, BULK2 - 0x100, 1024, NULL));
	CHECK(cc == CC_OK && !memcmp(mem + BULK2 - 0x100, image + 3 * 512,
				     1024), "data across 64 KiB still moves");
	CHECK(csw(&d, NULL) == 0, "CSW");
	/* an invalid CBW: both pipes STALL until reset recovery */
	cbw(&d, (const uint8_t[6]){ 0 }, 6, 0, 0);
	p32(CBWB, 0x12345678);
	VEXP(MODEL_XHCI_V_BOT, cc = xfer(&d, 4, CBWB, 31, NULL));
	CHECK(cc == CC_STALL, "invalid CBW: STALL");
	CHECK(ctrl(&d, 0x21, 0xFF, 0, 0, 0, 0, NULL) == CC_OK, "BOMS reset");
	ep_recover(&d, 4);
	ictx_clear();		/* bulk IN was not halted here: drop + add */
	p32(ictx(0), 1u << 3);
	p32(ictx(0) + 4, 1u | 1u << 3);
	p32(ictx(1), 4u << 27);
	p32(ictx(1) + 4, 2u << 16);
	in_ep(&d, 3, 6, 1024, 3, 0);
	CHECK(cmd(ba(ICTX), 0, 0, TY(T_CONFIG) | (uint32_t)d.slot << 24,
		  NULL) == CC_OK, "drop + add bulk IN");
	CHECK(clear_halt(&d, 0x81) == CC_OK && clear_halt(&d, 0x02) == CC_OK,
	      "clear both halts");
	CHECK(bot(&d, (const uint8_t[6]){ 0 }, 6, 0, 0, 0, NULL) == 0,
	      "works after reset recovery");

	/* Address Device to a USB 2 device whose port was never reset */
	CHECK(model_xhci_attach_kbd(4, MODEL_XHCI_SPEED_FS) == 0, "FS kbd");
	CHECK(port_events(4) == 1, "port 4 event");
	wr(PORTSC(4), PS_PP | PS_CSC);
	memset(&k, 0, sizeof k);
	k.port = 4;
	k.speed = 1;
	k.mps0 = 64;
	CHECK(enable_slot(&k) == CC_OK, "slot");
	VEXP(MODEL_XHCI_V_PORT_STATE, cc = address(&k, 0));
	CHECK(cc == CC_XACT, "port not enabled: Transaction Error");
	CHECK(port_reset(4) && address(&k, 0) == CC_OK, "after a reset");

	/* DMA outside the arenas: Host System Error */
	CHECK(enable_slot(&k) == CC_OK, "slot");
	ring_put(&cr, 0x0F000000, 0, 0, TY(T_ADDRESS) |
		 (uint32_t)k.slot << 24);
	VEXP(MODEL_XHCI_V_DMA, (wr(DBR(0), 0), ticks(1)));
	CHECK((rd(USBSTS) & (STS_HSE | STS_HCH)) == (STS_HSE | STS_HCH) &&
	      !(rd(USBCMD) & CMD_RS) && model_xhci_host_errors() == 1,
	      "HSE, halted");
	ev_pump();
	CHECK(!ev_take(E_CMD, -1, -1, e), "no completion after HSE");
	/* HCRST while running */
	wr(USBSTS, STS_HSE);
	wr(USBCMD, CMD_RS);
	VEXP(MODEL_XHCI_V_HCRST_RUNNING, wr(USBCMD, CMD_RS | CMD_HCRST));
	ticks(5);
	CHECK(!(rd(USBSTS) & STS_CNR) && (rd(USBSTS) & STS_HCH) &&
	      model_xhci_slots_enabled() == 0, "reset after all");
	/* the devices are seen again: USB 3 retrains, USB 2 needs PR */
	bringup(2, 1, 1);
	CHECK(port_events(-1) == 2 && (rd(PORTSC(2)) & PS_PED) &&
	      !(rd(PORTSC(4)) & PS_PED) && (rd(PORTSC(4)) & PS_CCS),
	      "ports after HCRST");
	(void)res;
	(void)act;
	(void)s;
	model_xhci_dump(stdout);
	no_stray_violations("phase C");
	harvest();
}

int
main(void)
{
	int k, all = 1;

	if (posix_memalign((void **)&mem, 4096, ARENA))
		return 2;
	memset(mem, 0, ARENA);
	model_xhci_add_arena((uintptr_t)mem, BUS, ARENA);

	phase_a();
	phase_b();
	phase_c();

	for (k = 0; k < MODEL_XHCI_V_N; k++)
		if (!seen[k]) {
			printf("violation kind %s never provoked\n",
			       model_xhci_violation_name(k));
			all = 0;
		}
	CHECK(all, "every violation kind provoked and seen");
	CHECK(model_xhci_zero() == 0, "zero");
	model_xhci_del_arena((uintptr_t)mem);
	free(image);
	free(image2);
	free(mem);
	printf("[xhci-selftest] %s %d/%d\n", fails ? "FAIL" : "PASS", checks,
	       fails);
	return fails != 0;
}
