/*
 * tests/models/usb/usbdev_ure_selftest.c -- self-test of the
 * RTL8152/RTL8153 model (usbdev_ure.c): a minimal host driving
 * the model through its ops (descriptors, register access with byte
 * enables, the MAC, PHY/link, TX descriptors, RX aggregation, filters,
 * the interrupt endpoint, halts and error injection).
 *
 *   gcc -O1 -g -Wall -Wextra -fsanitize=address,undefined \
 *       usbdev_ure.c usbdev_ure_selftest.c -o ure_selftest
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usbdev.h"

static int npass, nfail;

#define CHECK(c, ...) do {						\
	if (c) {							\
		npass++;						\
	} else {							\
		nfail++;						\
		fprintf(stderr, "[ure-selftest] FAIL line %d: ", __LINE__); \
		fprintf(stderr, __VA_ARGS__);				\
		fputc('\n', stderr);					\
	}								\
} while (0)

#define PLA 0x0100
#define USB 0x0000

static uint64_t now;

/* the wire */
static uint8_t wbuf[16][10000];
static int wlen[16], nw;

static void wire_tx(void *ctx, const uint8_t *f, int len)
{
	(void)ctx;
	if (nw < 16 && len <= 10000) {
		memcpy(wbuf[nw], f, len);
		wlen[nw] = len;
	}
	nw++;
}

static int ctrl(model_usbdev_t *d, uint8_t rt, uint8_t req, uint16_t val,
		uint16_t idx, uint16_t len, uint8_t *data)
{
	uint8_t s[8] = { rt, req, val & 0xff, val >> 8, idx & 0xff, idx >> 8,
			 len & 0xff, len >> 8 };

	return d->ops->control(d, s, data);
}

static uint32_t rd32(model_usbdev_t *d, uint16_t sp, uint16_t a)
{
	uint8_t b[4];

	if (ctrl(d, 0xc0, 5, a & ~3, sp, 4, b) != 4)
		return 0xdeadbeef;
	return b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24;
}

static uint16_t rd16(model_usbdev_t *d, uint16_t sp, uint16_t a)
{
	return (rd32(d, sp | (0x33 << (a & 2)), a) >> ((a & 2) * 8)) & 0xffff;
}

static uint8_t rd8(model_usbdev_t *d, uint16_t sp, uint16_t a)
{
	return (rd32(d, sp, a) >> ((a & 3) * 8)) & 0xff;
}

static int wr32be(model_usbdev_t *d, uint16_t sp, uint16_t a, uint8_t be,
		  uint32_t v)
{
	uint8_t b[4] = { v & 0xff, (v >> 8) & 0xff, (v >> 16) & 0xff, v >> 24 };

	return ctrl(d, 0x40, 5, a & ~3, sp | be, 4, b);
}

static void wr16(model_usbdev_t *d, uint16_t sp, uint16_t a, uint16_t v)
{
	wr32be(d, sp, a, 0x33 << (a & 2), (uint32_t)v << ((a & 2) * 8));
}

static void wr8(model_usbdev_t *d, uint16_t sp, uint16_t a, uint8_t v)
{
	wr32be(d, sp, a, 0x11 << (a & 3), (uint32_t)v << ((a & 3) * 8));
}

static uint16_t mii_rd(model_usbdev_t *d, int r)
{
	wr16(d, PLA, 0xe86c, 0xa000);
	return rd16(d, PLA, 0xb400 + r * 2);
}

static void mii_wr(model_usbdev_t *d, int r, uint16_t v)
{
	wr16(d, PLA, 0xe86c, 0xa000);
	wr16(d, PLA, 0xb400 + r * 2, v);
}

static void run_ms(model_usbdev_t *d, int ms)
{
	while (ms-- > 0)
		d->ops->tick(d, ++now);
}

static uint32_t crc32_ieee(const uint8_t *p, int n)
{
	uint32_t c = 0xffffffffu;
	int i, b;

	for (i = 0; i < n; i++) {
		c ^= p[i];
		for (b = 0; b < 8; b++)
			c = (c >> 1) ^ (0xedb88320u & -(c & 1));
	}
	return ~c;
}

/* Linux ether_crc(6, addr) >> 26, written out */
static int hash_bit(const uint8_t *a)
{
	uint32_t c = ~crc32_ieee(a, 6), r = 0;
	int i;

	for (i = 0; i < 32; i++)
		if (c & (1u << i))
			r |= 1u << (31 - i);
	return r >> 26;
}

static uint32_t le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put32(uint8_t *p, uint32_t v)
{
	p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}

static int mkframe(uint8_t *f, const uint8_t *dst, const uint8_t *src,
		   int len, uint8_t fill)
{
	int i;

	memcpy(f, dst, 6);
	memcpy(f + 6, src, 6);
	f[12] = 0x08; f[13] = 0x00;
	for (i = 14; i < len; i++)
		f[i] = fill + i;
	return len;
}

/* append one TX packet at *off */
static void tx_add(uint8_t *b, int *off, const uint8_t *f, int len,
		   uint32_t o1x, uint32_t opts2)
{
	put32(b + *off, 0xc0000000u | len | o1x);
	put32(b + *off + 4, opts2);
	memcpy(b + *off + 8, f, len);
	*off = (*off + 8 + len + 3) & ~3;
}

/* parse an RX aggregate; returns number of frames, checks format */
static int rx_parse(const uint8_t *b, int n, int *lens, uint32_t *o1,
		    int *crc_ok, uint8_t frames[][2000])
{
	int off = 0, k = 0;

	while (off + 24 <= n && k < 16) {
		uint32_t opts1 = le32(b + off);
		int plen = opts1 & 0x7fff;

		if (plen < 4 || off + 24 + plen > n)
			return -1;
		lens[k] = plen;
		o1[k] = opts1;
		crc_ok[k] = crc32_ieee(b + off + 24, plen - 4) ==
			    le32(b + off + 24 + plen - 4);
		if (frames)
			memcpy(frames[k], b + off + 24, plen - 4);
		k++;
		off = (off + 24 + plen + 7) & ~7;
	}
	return k;
}

static void test_8153_super(void)
{
	static const uint8_t mac[6] = { 0x00, 0xe0, 0x4c, 0x11, 0x22, 0x33 };
	static const uint8_t bc[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	static const uint8_t peer[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
	static const uint8_t other[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x99 };
	static const uint8_t mc1[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 };
	static const uint8_t mc2[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x02 };
	static uint8_t big[70000], fr[16][2000];
	model_usbdev_t *d = model_usbdev_rtl815x_new(0x8153, MODEL_USBDEV_SUPER, mac);
	uint8_t b[600], f[2000];
	int n, off, lens[16], crcok[16], i, bit;
	unsigned long v0;
	uint32_t o1[16];

	CHECK(d != NULL, "create 8153");
	if (!d)
		return;
	d->wire_tx = wire_tx;
	CHECK(!strcmp(d->ops->name, "rtl8153"), "name");

	/* descriptors */
	n = ctrl(d, 0x80, 6, 0x0100, 0, 18, b);
	CHECK(n == 18 && b[4] == 0 && (b[8] | b[9] << 8) == 0x0bda &&
	      (b[10] | b[11] << 8) == 0x8153 && b[2] == 0 && b[3] == 3 &&
	      b[7] == 9 && b[17] == 1, "device descriptor");
	n = ctrl(d, 0x80, 6, 0x0200, 0, 9, b);
	CHECK(n == 9 && (b[2] | b[3] << 8) == 57 && b[4] == 1,
	      "config truncated, total %d", b[2] | b[3] << 8);
	n = ctrl(d, 0x80, 6, 0x0200, 0, 255, b);
	CHECK(n == 57 && b[9 + 5] == 0xff && b[9 + 4] == 3, "config full");
	CHECK(b[18] == 7 && b[20] == 0x81 && b[21] == 2 &&
	      (b[22] | b[23] << 8) == 1024 && b[25] == 6 && b[26] == 0x30,
	      "bulk IN + companion");
	CHECK(b[33] == 0x02 && (b[35] | b[36] << 8) == 1024, "bulk OUT");
	CHECK(b[46] == 0x83 && b[47] == 3 && (b[48] | b[49] << 8) == 2,
	      "interrupt IN");
	n = ctrl(d, 0x80, 6, 0x0f00, 0, 255, b);
	CHECK(n == 22 && b[1] == 15 && b[4] == 2 && b[14] == 3, "BOS");
	n = ctrl(d, 0x80, 6, 0x0600, 0, 10, b);
	CHECK(n == MODEL_USBDEV_STALL, "no qualifier at SS");
	n = ctrl(d, 0x80, 6, 0x0300, 0, 255, b);
	CHECK(n == 4 && b[2] == 0x09 && b[3] == 0x04, "langid");
	n = ctrl(d, 0x80, 6, 0x0301, 0x409, 255, b);
	CHECK(n == 16 && b[2] == 'R', "manufacturer string");
	n = ctrl(d, 0x80, 6, 0x0303, 0x409, 4, b);
	CHECK(n == 4 && b[0] == 26 && b[2] == '0', "serial truncated");
	n = ctrl(d, 0x80, 6, 0x0307, 0x409, 255, b);
	CHECK(n == MODEL_USBDEV_STALL, "bad string stalls");

	/* bulk before configuration: violation */
	v0 = d->violations;
	CHECK(d->ops->in(d, 1, b, 512) == MODEL_USBDEV_STALL &&
	      d->violations == v0 + 1, "unconfigured IN");
	CHECK(ctrl(d, 0x00, 9, 1, 0, 0, NULL) == 0, "SET_CONFIGURATION");
	CHECK(ctrl(d, 0x80, 8, 0, 0, 1, b) == 1 && b[0] == 1, "GET_CONFIG");
	CHECK(ctrl(d, 0x01, 11, 0, 0, 0, NULL) == 0, "SET_INTERFACE 0");
	CHECK(ctrl(d, 0x01, 11, 1, 0, 0, NULL) == MODEL_USBDEV_STALL,
	      "SET_INTERFACE alt 1 stalls");
	CHECK(ctrl(d, 0x80, 0, 0, 0, 2, b) == 2, "GET_STATUS device");
	CHECK(ctrl(d, 0x00, 0x30, 0, 0, 6, b) == 0, "SET_SEL");

	/* vendor requests */
	CHECK(ctrl(d, 0xc0, 6, 0, 0, 4, b) == MODEL_USBDEV_STALL,
	      "unknown vendor request stalls");
	v0 = d->violations;
	CHECK(ctrl(d, 0xc0, 5, 0xe612, PLA, 4, b) == MODEL_USBDEV_STALL &&
	      d->violations == v0 + 1, "unaligned register read stalls");
	CHECK(ctrl(d, 0xc0, 5, 0xe610, 0x0200, 4, b) == MODEL_USBDEV_STALL,
	      "bad space stalls");
	CHECK(ctrl(d, 0xc0, 5, 0xc000, PLA, 128, big) == MODEL_USBDEV_STALL,
	      "read > 64 stalls");

	/* version */
	CHECK(((rd32(d, PLA, 0xe610) >> 16) & 0x7cf0) == 0x5c20,
	      "8153 version 0x%x", (rd32(d, PLA, 0xe610) >> 16) & 0x7cf0);
	CHECK(rd16(d, PLA, 0xe610) & 0x0800, "TCR0 TX_EMPTY");
	CHECK(rd16(d, PLA, 0xe004) & 0x0002, "AUTOLOAD_DONE");
	wr16(d, PLA, 0xe612, 0x0000);
	CHECK((rd16(d, PLA, 0xe612) & 0x7cf0) == 0x5c20, "version read-only");

	/* MAC */
	n = ctrl(d, 0xc0, 5, 0xc000, PLA, 8, b);
	CHECK(n == 8 && !memcmp(b, mac, 6), "PLA_IDR = MAC");
	n = ctrl(d, 0xc0, 5, 0xd000, PLA, 8, b);
	CHECK(n == 8 && !memcmp(b, mac, 6), "PLA_BACKUP = MAC");
	v0 = d->violations;
	memcpy(b, peer, 6); b[6] = b[7] = 0;
	CHECK(ctrl(d, 0x40, 5, 0xc000, PLA | 0xff, 4, b) == 0, "IDR wr");
	CHECK(d->violations == v0 + 1, "IDR locked violation");
	n = ctrl(d, 0xc0, 5, 0xc000, PLA, 8, b);
	CHECK(!memcmp(b, mac, 6), "IDR unchanged when locked");
	{
		static const uint8_t m2[8] = { 0x02, 0x11, 0x22, 0x33, 0x44,
					       0x55, 0xaa, 0xbb };
		uint8_t t[8];

		memcpy(t, m2, 8);
		wr8(d, PLA, 0xe81c, 0xc0);
		/* first dword all, last dword low two bytes (0x3f) */
		CHECK(ctrl(d, 0x40, 5, 0xc000, PLA | 0x3f, 8, t) == 0, "IDR");
		wr8(d, PLA, 0xe81c, 0x00);
		ctrl(d, 0xc0, 5, 0xc000, PLA, 8, b);
		CHECK(!memcmp(b, m2, 6) && b[6] == 0 && b[7] == 0,
		      "IDR written with six-byte enables");
		/* restore */
		memcpy(t, mac, 6);
		wr8(d, PLA, 0xe81c, 0xc0);
		ctrl(d, 0x40, 5, 0xc000, PLA | 0x3f, 8, t);
		wr8(d, PLA, 0xe81c, 0x00);
		ctrl(d, 0xc0, 5, 0xc000, PLA, 8, b);
		CHECK(!memcmp(b, mac, 6), "IDR restored");
	}

	/* byte enables on plain storage, both spaces */
	wr32be(d, USB, 0xd40c, 0xff, 0x11223344);
	wr32be(d, USB, 0xd40c, 0xcc, 0xaabbccdd);
	CHECK(rd32(d, USB, 0xd40c) == 0xaabb3344, "word byte-enable 0x%08x",
	      rd32(d, USB, 0xd40c));
	wr32be(d, USB, 0xd40c, 0x22, 0x00005500);
	CHECK(rd32(d, USB, 0xd40c) == 0xaabb5544, "byte byte-enable");
	CHECK(rd32(d, PLA, 0xd40c) == 0, "spaces are separate");
	v0 = d->violations;
	wr32be(d, USB, 0xd40c, 0x00, 0);
	CHECK(d->violations == v0 + 1 && rd32(d, USB, 0xd40c) == 0xaabb5544,
	      "no byte enables: violation");
	memset(big, 0x5a, 512);
	CHECK(ctrl(d, 0x40, 5, 0x1000, USB | 0xff, 512, big) == 0,
	      "512-byte write");
	CHECK(ctrl(d, 0xc0, 5, 0x11fc, USB, 4, b) == 4 && b[3] == 0x5a,
	      "512-byte write landed");

	/* OOB / FIFO status */
	CHECK((rd8(d, PLA, 0xe84f) & 0x32) == 0x32, "OOB ready bits");
	wr16(d, PLA, 0xe8de, rd16(d, PLA, 0xe8de) | 0x8000);
	CHECK(!(rd16(d, PLA, 0xe8de) & 0x8000) &&
	      (rd8(d, PLA, 0xe84f) & 0x02), "RE_INIT_LL self-clears, LL ready");
	d->ops->ctl(d, "ready_delay=3");
	wr16(d, PLA, 0xe8de, 0x8000);
	CHECK(!(rd8(d, PLA, 0xe84f) & 0x02), "LL not ready yet");
	run_ms(d, 3);
	CHECK(rd8(d, PLA, 0xe84f) & 0x02, "LL ready after delay");

	/* CR reset */
	wr8(d, PLA, 0xe813, 0x0c);
	CHECK(rd8(d, PLA, 0xe813) == 0x0c, "CR RE|TE");
	wr8(d, PLA, 0xe813, 0x10);
	CHECK(rd8(d, PLA, 0xe813) == 0x00, "CR_RST self-clears");

	/* PHY */
	CHECK(mii_rd(d, 0) == 0x1140, "BMCR default 0x%04x", mii_rd(d, 0));
	CHECK(!(mii_rd(d, 1) & 0x0004), "BMSR link down");
	CHECK((mii_rd(d, 0x10) & 7) == 3, "OCP_PHY_STATUS LAN_ON");
	wr16(d, PLA, 0xe86c, 0xa000);
	CHECK((rd16(d, PLA, 0xb420) & 7) == 3, "PHY status via window");
	d->ops->set_link(d, 1);
	run_ms(d, 1000);
	CHECK(rd16(d, PLA, 0xe908) == 0, "no link before autoneg restart");
	CHECK(d->ops->in(d, 3, b, 8) == MODEL_USBDEV_NAK, "intr NAK");
	mii_wr(d, 0, 0x1200 | 0x0800);	/* AN + restart but powered down */
	CHECK((mii_rd(d, 0x10) & 7) == 5, "PHY_STAT_PWRDN");
	run_ms(d, 600);
	CHECK(rd16(d, PLA, 0xe908) == 0, "no link while powered down");
	mii_wr(d, 0, 0x1000);		/* power up */
	run_ms(d, 600);
	CHECK(rd16(d, PLA, 0xe908) == 0x13, "link after power-up 0x%x",
	      rd16(d, PLA, 0xe908));
	n = d->ops->in(d, 3, b, 8);
	CHECK(n == 2 && (b[0] & 0x04), "intr link up (%d)", n);
	CHECK(d->ops->in(d, 3, b, 8) == MODEL_USBDEV_NAK, "intr NAK again");
	mii_wr(d, 0, 0x8000);
	CHECK(mii_rd(d, 0) == 0x1140 && rd16(d, PLA, 0xe908) == 0,
	      "BMCR reset self-clears, link drops");
	run_ms(d, 400);
	CHECK(rd16(d, PLA, 0xe908) == 0, "still negotiating at 400 ms");
	run_ms(d, 200);
	CHECK(rd16(d, PLA, 0xe908) == 0x13 && (mii_rd(d, 1) & 0x0024) == 0x24,
	      "up again after reset");
	n = d->ops->in(d, 3, b, 2);
	CHECK(n == 2 && (b[0] & 0x04), "intr collapses down+up");
	/* advertise 100 only */
	mii_wr(d, 9, 0);
	mii_wr(d, 4, 0x0181);
	mii_wr(d, 0, 0x1200);
	run_ms(d, 600);
	CHECK(rd16(d, PLA, 0xe908) == 0x0b, "100 full 0x%x",
	      rd16(d, PLA, 0xe908));
	mii_wr(d, 9, 0x0200);
	mii_wr(d, 4, 0x05e1);
	mii_wr(d, 0, 0x1200);
	run_ms(d, 600);
	CHECK(rd16(d, PLA, 0xe908) == 0x13, "back at 1000");
	d->ops->in(d, 3, b, 2);

	/* TX */
	wr8(d, PLA, 0xe813, 0x0c);
	off = 0;
	tx_add(big, &off, f, mkframe(f, peer, mac, 60, 1), 0, 0);
	tx_add(big, &off, f, mkframe(f, peer, mac, 101, 2), 0, 0);
	tx_add(big, &off, f, mkframe(f, bc, mac, 42, 3), 0, 0);
	nw = 0;
	v0 = d->violations;
	CHECK(d->ops->out(d, 2, big, off) == 0, "TX out");
	CHECK(nw == 3 && wlen[0] == 60 && wlen[1] == 101 && wlen[2] == 60 &&
	      d->tx_frames == 3 && d->violations == v0, "3 frames sent");
	mkframe(f, peer, mac, 101, 2);
	CHECK(!memcmp(wbuf[1], f, 101), "frame 2 content");
	CHECK(wbuf[2][41] == (uint8_t)(3 + 41) && wbuf[2][42] == 0, "padded");
	/* VLAN insertion */
	off = 0;
	tx_add(big, &off, f, mkframe(f, peer, mac, 80, 4), 0,
	       0x00010000u | 0x2301);
	nw = 0;
	d->ops->out(d, 2, big, off);
	CHECK(nw == 1 && wlen[0] == 84 && wbuf[0][12] == 0x81 &&
	      wbuf[0][14] == 0x01 && wbuf[0][15] == 0x23 &&
	      wbuf[0][16] == 0x08, "VLAN insert");
	/* IPv4/UDP checksum offload */
	{
		uint8_t *ip = f + 14, *udp = f + 34;
		uint32_t s = 0;
		int k;

		mkframe(f, peer, mac, 14 + 20 + 8 + 10, 0);
		memset(ip, 0, 28);
		ip[0] = 0x45; ip[3] = 38; ip[8] = 64; ip[9] = 17;
		ip[12] = 10; ip[15] = 1; ip[16] = 10; ip[19] = 2;
		udp[1] = 7; udp[3] = 9; udp[5] = 18;
		off = 0;
		tx_add(big, &off, f, 52, 0,
		       0x80000000u | 0x20000000u | (34u << 17));
		nw = 0;
		d->ops->out(d, 2, big, off);
		CHECK(nw == 1, "csum frame sent");
		for (k = 0; k < 20; k += 2)
			s += wbuf[0][14 + k] << 8 | wbuf[0][15 + k];
		while (s >> 16)
			s = (s & 0xffff) + (s >> 16);
		CHECK(s == 0xffff, "IPv4 header checksum");
		s = 17 + 18;
		for (k = 0; k < 8; k += 2)
			s += wbuf[0][26 + k] << 8 | wbuf[0][27 + k];
		for (k = 0; k < 18; k += 2)
			s += wbuf[0][34 + k] << 8 | wbuf[0][35 + k];
		while (s >> 16)
			s = (s & 0xffff) + (s >> 16);
		CHECK(s == 0xffff && (wbuf[0][40] | wbuf[0][41]),
		      "UDP checksum");
	}
	/* bad descriptors */
	v0 = d->violations;
	off = 0;
	tx_add(big, &off, f, mkframe(f, peer, mac, 60, 1), 0, 0);
	put32(big, 0x40000000u | 60);	/* no FS */
	nw = 0;
	d->ops->out(d, 2, big, off);
	CHECK(nw == 0 && d->violations == v0 + 1, "missing FS");
	off = 0;
	tx_add(big, &off, f, mkframe(f, peer, mac, 60, 1), 0, 0);
	d->ops->out(d, 2, big, off - 8);
	CHECK(d->violations == v0 + 2, "overrun");
	put32(big, 0xc0000000u);
	d->ops->out(d, 2, big, 8);
	CHECK(d->violations == v0 + 3, "zero length");
	put32(big, 0xc0000000u | 9300);
	d->ops->out(d, 2, big, 9308);
	CHECK(d->violations == v0 + 4, "too long");
	off = 0;
	tx_add(big, &off, f, mkframe(f, peer, mac, 60, 1), 0, 0);
	d->ops->out(d, 2, big, off + 4);
	CHECK(d->violations == v0 + 5, "trailing garbage");
	/* jumbo is fine on the 8153 */
	off = 0;
	tx_add(big, &off, f, mkframe(f, peer, mac, 1500, 1), 0, 0);
	nw = 0;
	v0 = d->violations;
	d->ops->out(d, 2, big, off);
	CHECK(nw == 1 && d->violations == v0, "1500-byte frame");
	/* TE off */
	wr8(d, PLA, 0xe813, 0x08);
	nw = 0;
	d->ops->out(d, 2, big, off);
	CHECK(nw == 0 && d->violations == v0 + 1, "TE off");
	wr8(d, PLA, 0xe813, 0x0c);

	/* RX filters */
	wr32be(d, PLA, 0xc010, 0xff, 0x0a);	/* AB | APM */
	v0 = d->rx_filtered;
	CHECK(d->ops->wire_rx(d, f, mkframe(f, mac, peer, 64, 10)) == 0,
	      "unicast to me");
	CHECK(d->ops->wire_rx(d, f, mkframe(f, other, peer, 64, 11)) == -1,
	      "unicast to other");
	CHECK(d->ops->wire_rx(d, f, mkframe(f, bc, peer, 100, 12)) == 0,
	      "broadcast");
	CHECK(d->ops->wire_rx(d, f, mkframe(f, mc1, peer, 64, 13)) == -1,
	      "multicast without AM");
	CHECK(d->rx_filtered == v0 + 2, "rx_filtered");
	bit = hash_bit(mc1);
	memset(b, 0, 8);
	b[7 - bit / 8] |= 1 << (bit & 7);
	ctrl(d, 0x40, 5, 0xcd00, PLA | 0xff, 8, b);
	wr32be(d, PLA, 0xc010, 0xff, 0x0e);	/* AB | APM | AM */
	CHECK(d->ops->wire_rx(d, f, mkframe(f, mc1, peer, 70, 14)) == 0,
	      "hashed multicast accepted (bit %d)", bit);
	CHECK(hash_bit(mc2) == bit ||
	      d->ops->wire_rx(d, f, mkframe(f, mc2, peer, 70, 15)) == -1,
	      "unhashed multicast rejected");
	d->ops->ctl(d, "rx_crc_error");
	CHECK(d->ops->wire_rx(d, f, mkframe(f, mac, peer, 30, 16)) == 0,
	      "short frame accepted (padded)");
	CHECK(d->rx_frames == 4, "rx_frames %lu", d->rx_frames);

	/* RX aggregation */
	n = d->ops->in(d, 1, big, 16384);
	i = rx_parse(big, n, lens, o1, crcok, fr);
	CHECK(i == 4, "4 frames aggregated (%d, n=%d)", i, n);
	if (i == 4) {
		CHECK(lens[0] == 68 && lens[1] == 104 && lens[2] == 74 &&
		      lens[3] == 64, "lengths include FCS");
		CHECK(crcok[0] && crcok[1] && crcok[2] && !crcok[3],
		      "FCS correct, injected error wrong");
		CHECK(!(o1[0] & 0x8000) && (o1[3] & 0x8000), "RD_CRC bit");
		mkframe(f, bc, peer, 100, 12);
		CHECK(!memcmp(fr[1], f, 100), "frame content");
		/* 0..92, 96..224, 224..322, 328..416 */
		CHECK(n == 416, "aggregate size %d", n);
	}
	CHECK(d->ops->in(d, 1, big, 16384) == MODEL_USBDEV_NAK, "RX NAK empty");
	/* aggregation limited by the host length, 8-byte alignment */
	for (i = 0; i < 5; i++)
		d->ops->wire_rx(d, f, mkframe(f, mac, peer, 61, 20 + i));
	n = d->ops->in(d, 1, big, 200);
	i = rx_parse(big, n, lens, o1, crcok, NULL);
	CHECK(i == 2 && n == 96 + 24 + 65, "2 fit in 200 (%d, %d)", i, n);
	n = d->ops->in(d, 1, big, 16384);
	i = rx_parse(big, n, lens, o1, crcok, NULL);
	CHECK(i == 3 && crcok[0] && crcok[2], "remaining 3");
	/* a frame longer than the host length streams */
	d->ops->wire_rx(d, f, mkframe(f, mac, peer, 1000, 1));
	n = d->ops->in(d, 1, big, 512);
	CHECK(n == 512, "first part");
	n = d->ops->in(d, 1, big + 512, 1024);
	CHECK(n == 1028 - 512, "rest");
	i = rx_parse(big, 1028, lens, o1, crcok, NULL);
	CHECK(i == 1 && crcok[0], "streamed frame intact");
	/* promiscuous */
	wr32be(d, PLA, 0xc010, 0xff, 0x0f);
	CHECK(d->ops->wire_rx(d, f, mkframe(f, other, peer, 64, 1)) == 0,
	      "promisc");
	/* VLAN strip */
	wr16(d, PLA, 0xe854, 0x0040);
	mkframe(f, mac, peer, 80, 1);
	memmove(f + 16, f + 12, 64);
	f[12] = 0x81; f[13] = 0; f[14] = 0x0a; f[15] = 0xbc;
	d->ops->wire_rx(d, f, 84);
	n = d->ops->in(d, 1, big, 16384);
	i = rx_parse(big, n, lens, o1, crcok, fr);
	CHECK(i == 2 && lens[1] == 84 && le32(big + 96 + 4) == 0x1bc0a &&
	      fr[1][12] == 0x08, "VLAN stripped");
	wr16(d, PLA, 0xe854, 0);
	/* RE off */
	wr8(d, PLA, 0xe813, 0x04);
	v0 = d->rx_off;
	CHECK(d->ops->wire_rx(d, f, mkframe(f, mac, peer, 64, 1)) == -1 &&
	      d->rx_off == v0 + 1, "RE off: rx_off");
	wr8(d, PLA, 0xe813, 0x0c);
	/* overflow */
	v0 = d->rx_overflow;
	for (i = 0; i < 60; i++)
		d->ops->wire_rx(d, f, mkframe(f, mac, peer, 1514, 1));
	CHECK(d->rx_overflow > v0, "overflow");
	wr8(d, PLA, 0xe813, 0x10);
	wr8(d, PLA, 0xe813, 0x0c);
	CHECK(d->ops->in(d, 1, big, 16384) == MODEL_USBDEV_NAK,
	      "CR_RST flushed");

	/* halts */
	d->ops->ctl(d, "stall_in");
	CHECK(d->ops->in(d, 1, big, 512) == MODEL_USBDEV_STALL, "stall_in");
	CHECK(ctrl(d, 0x82, 0, 0, 0x81, 2, b) == 2 && b[0] == 1,
	      "GET_STATUS halted");
	CHECK(ctrl(d, 0x02, 1, 0, 0x81, 0, NULL) == 0, "CLEAR_FEATURE");
	CHECK(d->ops->in(d, 1, big, 512) == MODEL_USBDEV_NAK, "IN unhalted");
	d->ops->ctl(d, "stall_out");
	CHECK(d->ops->out(d, 2, big, 0) == MODEL_USBDEV_STALL, "stall_out");
	ctrl(d, 0x02, 1, 0, 0x02, 0, NULL);
	CHECK(d->ops->out(d, 2, big, 0) == 0, "OUT unhalted");
	CHECK(d->ops->ctl(d, "help") == 0 && d->ops->ctl(d, "bogus") == -1,
	      "ctl");
	d->ops->ctl(d, "fifo_never_empty");
	CHECK(!(rd8(d, PLA, 0xe84f) & 0x30) && !(rd16(d, PLA, 0xe610) & 0x800),
	      "fifo_never_empty");

	/* link down */
	d->ops->set_link(d, 0);
	n = d->ops->in(d, 3, b, 2);
	CHECK(n == 2 && !(b[0] & 4), "intr link down");
	CHECK(rd16(d, PLA, 0xe908) == 0 && !(mii_rd(d, 1) & 4), "down regs");
	v0 = d->rx_off;
	CHECK(d->ops->wire_rx(d, f, mkframe(f, mac, peer, 64, 1)) == -1 &&
	      d->rx_off == v0 + 1, "link down rx_off");
	off = 0;
	tx_add(big, &off, f, mkframe(f, peer, mac, 60, 1), 0, 0);
	nw = 0;
	v0 = d->violations;
	d->ops->out(d, 2, big, off);
	CHECK(nw == 0 && d->violations == v0, "link down TX silent drop");
	d->ops->set_link(d, 1);
	run_ms(d, 499);
	CHECK(rd16(d, PLA, 0xe908) == 0, "not yet");
	run_ms(d, 2);
	CHECK(rd16(d, PLA, 0xe908) == 0x13, "replug: link up after 500 ms");

	d->ops->reset(d);
	CHECK(ctrl(d, 0x80, 8, 0, 0, 1, b) == 1 && b[0] == 0,
	      "bus reset deconfigures");
	d->ops->destroy(d);
}

static void test_8152(int speed)
{
	static const uint8_t mac[6] = { 0x00, 0xe0, 0x4c, 0x52, 0x52, 0x52 };
	static const uint8_t peer[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
	model_usbdev_t *d = model_usbdev_rtl815x_new(0x8152, speed, mac);
	uint8_t b[256], f[2000], big[4096];
	int n, mps = speed == MODEL_USBDEV_FULL ? 64 : 512, off;
	unsigned long v0;

	CHECK(d != NULL, "create 8152");
	if (!d)
		return;
	d->wire_tx = wire_tx;
	n = ctrl(d, 0x80, 6, 0x0100, 0, 18, b);
	CHECK(n == 18 && (b[10] | b[11] << 8) == 0x8152 && b[3] == 2 &&
	      b[2] == 0 && b[7] == 64, "8152 device descriptor");
	n = ctrl(d, 0x80, 6, 0x0200, 0, 255, b);
	CHECK(n == 39 && (b[22] | b[23] << 8) == mps &&
	      (b[29] | b[30] << 8) == mps, "8152 config, mps %d", mps);
	CHECK(ctrl(d, 0x80, 6, 0x0f00, 0, 255, b) == MODEL_USBDEV_STALL,
	      "8152 has no BOS");
	CHECK(ctrl(d, 0x80, 6, 0x0600, 0, 10, b) == 10, "qualifier");
	ctrl(d, 0x00, 9, 1, 0, 0, NULL);
	CHECK(((rd32(d, PLA, 0xe610) >> 16) & 0x7cf0) == 0x4c10,
	      "8152 version");
	CHECK(mii_rd(d, 0) == 0x3100 && mii_rd(d, 9) == 0, "8152 BMCR");
	d->ops->set_link(d, 1);
	mii_wr(d, 0, 0x1200);
	run_ms(d, 600);
	CHECK(rd16(d, PLA, 0xe908) == 0x0b, "8152 100 full 0x%x",
	      rd16(d, PLA, 0xe908));
	n = d->ops->in(d, 3, b, 2);
	CHECK(n == 2 && (b[0] & 4), "8152 intr");
	/* forced 10 half */
	mii_wr(d, 0, 0x0000);
	run_ms(d, 600);
	CHECK(rd16(d, PLA, 0xe908) == 0x06, "forced 10 half 0x%x",
	      rd16(d, PLA, 0xe908));
	wr8(d, PLA, 0xe813, 0x0c);
	v0 = d->violations;
	off = 0;
	memset(f, 0, sizeof(f));
	memcpy(f, peer, 6);
	put32(big + off, 0xc0000000u | 1600);
	put32(big + off + 4, 0);
	memcpy(big + 8, f, 1600);
	nw = 0;
	d->ops->out(d, 2, big, 1608);
	CHECK(nw == 0 && d->violations == v0 + 1, "8152 rejects 1600");
	wr32be(d, PLA, 0xc010, 0xff, 0x0a);
	memcpy(f, mac, 6);
	CHECK(d->ops->wire_rx(d, f, 1600) == -1, "8152 drops long RX");
	CHECK(d->ops->wire_rx(d, f, 1514) == 0, "8152 takes 1514");
	n = d->ops->in(d, 1, big, 4096);
	CHECK(n == 24 + 1518 && (le32(big) & 0x7fff) == 1518, "8152 RX");
	d->ops->destroy(d);
}

int main(void)
{
	CHECK(model_usbdev_rtl815x_new(0x8152, MODEL_USBDEV_SUPER, NULL) == NULL,
	      "8152 at SS refused");
	CHECK(model_usbdev_rtl815x_new(0x8139, MODEL_USBDEV_HIGH, NULL) == NULL,
	      "bad chip refused");
	test_8153_super();
	{
		model_usbdev_t *d = model_usbdev_rtl815x_new(0x8153, MODEL_USBDEV_HIGH,
						       NULL);
		uint8_t b[256];
		int n;

		CHECK(d != NULL, "8153 HS");
		if (d) {
			n = ctrl(d, 0x80, 6, 0x0100, 0, 18, b);
			CHECK(n == 18 && b[2] == 0x10 && b[3] == 2 && b[7] == 64,
			      "8153 HS bcdUSB 2.10");
			n = ctrl(d, 0x80, 6, 0x0200, 0, 255, b);
			CHECK(n == 39 && (b[22] | b[23] << 8) == 512,
			      "8153 HS config");
			CHECK(ctrl(d, 0x80, 6, 0x0f00, 0, 255, b) == 22,
			      "8153 HS BOS");
			d->ops->destroy(d);
		}
	}
	test_8152(MODEL_USBDEV_HIGH);
	test_8152(MODEL_USBDEV_FULL);
	printf("[ure-selftest] %s %d/%d\n", nfail ? "FAIL" : "PASS", npass,
	       nfail);
	return nfail ? 1 : 0;
}
