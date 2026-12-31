/*
 * tests/models/usb/usbdev_smsc_selftest.c -- self-test of the
 * LAN9512/LAN9514 Ethernet model (usbdev_smsc.c): a minimal host
 * driving the model through its ops.
 *
 *   gcc -O1 -g -Wall -Wextra -fsanitize=address,undefined \
 *       usbdev_smsc.c usbdev_smsc_selftest.c -o smsc_selftest
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usbdev.h"

static int npass, nfail;
static uint64_t now_ms;

#define CHECK(c) do { if (c) npass++; else { nfail++; \
	fprintf(stderr, "[smsc-selftest] FAIL %s:%d: %s\n", __FILE__, \
		__LINE__, #c); } } while (0)

/* the wire */
static uint8_t wire[16][1600];
static int wire_len[16], nwire;

static void wire_tx(void *ctx, const uint8_t *f, int len)
{
	(void)ctx;
	if (nwire < 16 && len <= 1600) {
		memcpy(wire[nwire], f, (size_t)len);
		wire_len[nwire] = len;
	}
	nwire++;
}

static int ctrl(model_usbdev_t *d, int rt, int rq, int wv, int wi, int wl,
		uint8_t *data)
{
	uint8_t s[8] = { (uint8_t)rt, (uint8_t)rq, (uint8_t)wv,
		(uint8_t)(wv >> 8), (uint8_t)wi, (uint8_t)(wi >> 8),
		(uint8_t)wl, (uint8_t)(wl >> 8) };
	return d->ops->control(d, s, data);
}

static uint32_t rd(model_usbdev_t *d, int a)
{
	uint8_t b[4] = { 0 };
	int r = ctrl(d, 0xC0, 0xA1, 0, a, 4, b);
	if (r != 4)
		fprintf(stderr, "[smsc-selftest] read 0x%x -> %d\n", a, r);
	return b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24;
}

static void wr(model_usbdev_t *d, int a, uint32_t v)
{
	uint8_t b[4] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16),
		(uint8_t)(v >> 24) };
	if (ctrl(d, 0x40, 0xA0, 0, a, 4, b) != 0)
		fprintf(stderr, "[smsc-selftest] write 0x%x failed\n", a);
}

static void tick(model_usbdev_t *d, int ms)
{
	while (ms-- > 0)
		d->ops->tick(d, ++now_ms);
}

static int mii_read(model_usbdev_t *d, int reg)
{
	wr(d, 0x114, (1u << 11) | ((uint32_t)reg << 6) | 1);
	for (int i = 0; i < 5; i++) {
		if (!(rd(d, 0x114) & 1))
			return (int)(rd(d, 0x118) & 0xFFFF);
		tick(d, 1);
	}
	return -1;
}

static int mii_write(model_usbdev_t *d, int reg, int v)
{
	wr(d, 0x118, (uint32_t)v);
	wr(d, 0x114, (1u << 11) | ((uint32_t)reg << 6) | 2 | 1);
	for (int i = 0; i < 5; i++) {
		if (!(rd(d, 0x114) & 1))
			return 0;
		tick(d, 1);
	}
	return -1;
}

static int e2p_read(model_usbdev_t *d, int a, uint32_t *cmd_out)
{
	wr(d, 0x30, 0x80000000u | (uint32_t)a);
	CHECK(rd(d, 0x30) & 0x80000000u);
	for (int i = 0; i < 10; i++) {
		uint32_t c = rd(d, 0x30);
		if (!(c & 0x80000000u)) {
			*cmd_out = c;
			return (int)(rd(d, 0x34) & 0xFF);
		}
		tick(d, 1);
	}
	return -1;
}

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

/* bit-reflected CRC, then take the MSB-first view: bit-reverse */
static int hash6(const uint8_t *a)
{
	uint32_t c = 0xFFFFFFFFu, r = 0;
	for (int i = 0; i < 6; i++) {
		c ^= a[i];
		for (int j = 0; j < 8; j++)
			c = (c >> 1) ^ ((c & 1) ? 0xEDB88320u : 0);
	}
	for (int i = 0; i < 32; i++)
		if (c & (1u << i))
			r |= 1u << (31 - i);
	return (int)(r >> 26);
}

static const uint8_t MAC[6] = { 0xb8, 0x27, 0xeb, 0x12, 0x34, 0x56 };
static const uint8_t PEER[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x99 };

static int mkframe(uint8_t *f, const uint8_t *dst, int len, int seed)
{
	memcpy(f, dst, 6);
	memcpy(f + 6, PEER, 6);
	f[12] = 0x08; f[13] = 0x00;
	for (int i = 14; i < len; i++)
		f[i] = (uint8_t)(i * 7 + seed);
	return len;
}

static uint32_t le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

/* append one TX segment to buf at *pos */
static void put_seg(uint8_t *buf, int *pos, uint32_t a, uint32_t b,
		    const uint8_t *data, int n)
{
	uint8_t *p = buf + *pos;
	int off = (int)((a >> 16) & 0x1F);
	p[0] = (uint8_t)a; p[1] = (uint8_t)(a >> 8);
	p[2] = (uint8_t)(a >> 16); p[3] = (uint8_t)(a >> 24);
	p[4] = (uint8_t)b; p[5] = (uint8_t)(b >> 8);
	p[6] = (uint8_t)(b >> 16); p[7] = (uint8_t)(b >> 24);
	memset(p + 8, 0xEE, (size_t)off);
	memcpy(p + 8 + off, data, (size_t)n);
	*pos += 8 + ((off + n + 3) & ~3);
}

/* check one RX unit in buf at *pos; returns frame length w/o FCS or -1 */
static int check_unit(const uint8_t *buf, int *pos, int rxdoff,
		      const uint8_t *expect, int elen)
{
	uint32_t sts = le32(buf + *pos);
	int fl = (int)((sts >> 16) & 0x3FFF);
	const uint8_t *f = buf + *pos + 4 + rxdoff;
	int plen = elen < 60 ? 60 : elen;
	int ok = fl == plen + 4 && !(sts & 0x8000) &&
		 !memcmp(f, expect, (size_t)elen) &&
		 le32(f + plen) == crc32_le(f, plen);
	*pos += 4 + ((rxdoff + fl + 3) & ~3);
	return ok ? plen : -1;
}

static void test_descriptors(model_usbdev_t *d)
{
	uint8_t b[256];
	int n;

	CHECK(d->speed == MODEL_USBDEV_HIGH);
	n = ctrl(d, 0x80, 6, 0x0100, 0, 18, b);
	CHECK(n == 18 && b[1] == 1 && b[4] == 0xff);
	CHECK(b[8] == 0x24 && b[9] == 0x04 && b[10] == 0x00 && b[11] == 0xec);
	CHECK(b[17] == 1 && b[7] == 64);
	n = ctrl(d, 0x80, 6, 0x0200, 0, 9, b);
	CHECK(n == 9 && b[2] == 39 && b[3] == 0 && b[4] == 1);
	n = ctrl(d, 0x80, 6, 0x0200, 0, 255, b);
	CHECK(n == 39 && b[9 + 5] == 0xff && b[9 + 4] == 3);
	CHECK(b[18 + 2] == 0x81 && b[18 + 3] == 2 && b[18 + 4] == 0 &&
	      b[18 + 5] == 2);
	CHECK(b[25 + 2] == 0x02 && b[25 + 3] == 2 && b[25 + 5] == 2);
	CHECK(b[32 + 2] == 0x83 && b[32 + 3] == 3 &&
	      (b[32 + 4] == 4 || b[32 + 4] == 16));
	n = ctrl(d, 0x80, 6, 0x0300, 0, 255, b);
	CHECK(n == 4 && b[2] == 0x09 && b[3] == 0x04);
	n = ctrl(d, 0x80, 6, 0x0302, 0x0409, 255, b);
	CHECK(n > 2 && b[1] == 3);
	n = ctrl(d, 0x80, 6, 0x0600, 0, 10, b);
	CHECK(n == 10 && b[1] == 6);
	n = ctrl(d, 0x80, 6, 0x0700, 0, 255, b);
	CHECK(n == 39 && b[1] == 7 && b[18 + 4] == 64);
	CHECK(ctrl(d, 0x80, 6, 0x0F00, 0, 255, b) == MODEL_USBDEV_STALL);
	CHECK(ctrl(d, 0x80, 0x55, 0, 0, 0, b) == MODEL_USBDEV_STALL);
	CHECK(ctrl(d, 0xC0, 0xA2, 0, 0, 64, b) == MODEL_USBDEV_STALL);
	CHECK(d->ops->in(d, 1, b, 512) == MODEL_USBDEV_STALL);  /* unconfigured */
	CHECK(d->violations == 1);
	d->violations = 0;
	CHECK(ctrl(d, 0x00, 9, 1, 0, 0, b) == 0);
	CHECK(ctrl(d, 0x80, 8, 0, 0, 1, b) == 1 && b[0] == 1);
	CHECK(ctrl(d, 0x01, 11, 0, 0, 0, b) == 0);
	CHECK(ctrl(d, 0x01, 11, 1, 0, 0, b) == MODEL_USBDEV_STALL);
	CHECK(ctrl(d, 0x80, 0, 0, 0, 2, b) == 2 && (b[0] & 1));
	CHECK(ctrl(d, 0x82, 0, 0, 0x81, 2, b) == 2 && b[0] == 0);
}

static void test_regs_eeprom(model_usbdev_t *d)
{
	uint32_t c;
	int v;

	CHECK((rd(d, 0x00) >> 16) == 0xEC00);
	CHECK(rd(d, 0x108) == (uint32_t)(MAC[0] | MAC[1] << 8 | MAC[2] << 16 |
					 (uint32_t)MAC[3] << 24));
	CHECK(rd(d, 0x104) == (uint32_t)(MAC[4] | MAC[5] << 8));
	CHECK(rd(d, 0x30) & (1u << 9));		/* EPC_LOADED */
	v = e2p_read(d, 0, &c);
	CHECK(v == 0xA5 && !(c & (1u << 10)));
	for (int i = 0; i < 6; i++)
		CHECK(e2p_read(d, 1 + i, &c) == MAC[i]);
	/* read-only ID_REV, unknown register */
	wr(d, 0x00, 0);
	CHECK((rd(d, 0x00) >> 16) == 0xEC00);
	wr(d, 0x1F0, 0x1234);
	CHECK(rd(d, 0x1F0) == 0x1234);
	/* LRST self clears after a tick, MAC reloaded from EEPROM */
	wr(d, 0x104, 0x1111);
	wr(d, 0x14, 1u << 3);
	CHECK(rd(d, 0x14) & (1u << 3));
	tick(d, 2);
	CHECK(!(rd(d, 0x14) & (1u << 3)));
	CHECK(rd(d, 0x104) == (uint32_t)(MAC[4] | MAC[5] << 8));
	/* PHY reset */
	wr(d, 0x20, 1u << 4);
	CHECK(rd(d, 0x20) & (1u << 4));
	tick(d, 2);
	CHECK(!(rd(d, 0x20) & (1u << 4)));
	/* E2P_CMD while busy is a violation */
	wr(d, 0x30, 0x80000000u);
	wr(d, 0x30, 0x80000000u);
	CHECK(d->violations == 1);
	d->violations = 0;
	tick(d, 2);
	/* unaligned / wrong length register access */
	{
		uint8_t b[8];
		CHECK(ctrl(d, 0xC0, 0xA1, 0, 0x02, 4, b) == MODEL_USBDEV_STALL);
		CHECK(ctrl(d, 0xC0, 0xA1, 0, 0x00, 8, b) == MODEL_USBDEV_STALL);
		CHECK(d->violations == 2);
		d->violations = 0;
	}
}

static void test_noeeprom(void)
{
	model_usbdev_t *d = model_usbdev_smsc9512_new(NULL);
	uint32_t c = 0;
	uint8_t b[32];

	CHECK(d != NULL);
	CHECK(rd(d, 0x108) == 0xFFFFFFFFu && rd(d, 0x104) == 0xFFFF);
	CHECK(!(rd(d, 0x30) & (1u << 9)));
	CHECK(e2p_read(d, 0, &c) >= 0 && (c & (1u << 10)));	/* timeout */
	wr(d, 0x30, 1u << 10);					/* W1C */
	CHECK(!(rd(d, 0x30) & (1u << 10)));
	CHECK(ctrl(d, 0x80, 6, 0x0100, 0, 18, b) == 18 && b[16] == 0);
	CHECK(ctrl(d, 0x80, 6, 0x0303, 0x409, 32, b) == MODEL_USBDEV_STALL);
	/* program the address */
	wr(d, 0x108, 0x04030201);
	wr(d, 0x104, 0x0605);
	CHECK(rd(d, 0x108) == 0x04030201 && rd(d, 0x104) == 0x0605);
	CHECK(d->violations == 0);
	d->ops->destroy(d);
}

static void test_phy(model_usbdev_t *d)
{
	int v;

	CHECK(mii_read(d, 2) == 0x0007);
	CHECK((mii_read(d, 3) & 0xFFF0) == 0xC0C0);
	CHECK(mii_read(d, 4) == 0x01E1);
	/* reset: self clears, autoneg runs ~300 ms */
	CHECK(mii_write(d, 0, 0x8000) == 0);
	CHECK(!(mii_read(d, 0) & 0x8000));
	mii_read(d, 1);
	CHECK(!(mii_read(d, 1) & 0x0024));
	tick(d, 100);
	CHECK(!(mii_read(d, 1) & 0x0004));
	tick(d, 250);
	v = mii_read(d, 1);
	CHECK((v & 0x0024) == 0x0024);
	CHECK(mii_read(d, 5) == 0x45E1);
	v = mii_read(d, 31);
	CHECK((v & 0x1000) && ((v >> 2) & 7) == 6);
	/* interrupt source: ENERGYON + ANEG_COMP, clears on read */
	v = mii_read(d, 29);
	CHECK((v & 0x40) && (v & 0x80));
	CHECK(mii_read(d, 29) == 0);
	CHECK(mii_read(d, 17) & 2);
	/* other PHY address */
	wr(d, 0x114, (2u << 11) | (2u << 6) | 1);
	CHECK((rd(d, 0x118) & 0xFFFF) == 0xFFFF);
	/* stuck busy */
	CHECK(d->ops->ctl(d, "phy_busy_stuck") == 0);
	CHECK(mii_read(d, 2) == -1);
	wr(d, 0x114, (1u << 11) | (2u << 6) | 1);	/* while busy */
	CHECK(d->violations == 1);
	d->violations = 0;
	CHECK(d->ops->ctl(d, "phy_busy_ok") == 0);
	CHECK(mii_read(d, 2) == 0x0007);
	CHECK(d->ops->ctl(d, "bogus") == -1);
	CHECK(d->ops->ctl(d, "help") == 0);
}

static void test_tx(model_usbdev_t *d)
{
	uint8_t buf[8192], f1[100], f2[61], f3[344];
	int pos = 0;

	mkframe(f1, PEER, 99, 1);
	mkframe(f2, PEER, 61, 2);
	mkframe(f3, PEER, 344, 3);
	/* TX off: dropped, a violation */
	put_seg(buf, &pos, (1u << 13) | (1u << 12) | 99, 99, f1, 99);
	CHECK(d->ops->out(d, 2, buf, pos) == 0);
	CHECK(nwire == 0 && d->violations == 1);
	d->violations = 0;
	wr(d, 0x10, 1u << 2);				/* TX_ON */
	wr(d, 0x100, rd(d, 0x100) | (1u << 3));		/* TXEN */
	/* three frames in one transfer: plain, offset 2, two segments */
	pos = 0;
	put_seg(buf, &pos, (1u << 13) | (1u << 12) | 99, 99, f1, 99);
	put_seg(buf, &pos, (1u << 13) | (1u << 12) | (2u << 16) | 61, 61,
		f2, 61);
	put_seg(buf, &pos, (1u << 13) | 101, 344, f3, 101);
	put_seg(buf, &pos, (1u << 12) | 243, 344, f3 + 101, 243);
	/* A short transfer ends the DWORD stream. Split the final
	 * segment on a full high-speed packet boundary. */
	CHECK(pos > 512 && (pos & 3) == 0);
	CHECK(d->ops->out(d, 2, buf, 512) == 0);
	CHECK(nwire == 2 && d->violations == 0);
	CHECK(d->ops->out(d, 2, buf + 512, pos - 512) == 0);
	CHECK(nwire == 3 && d->tx_frames == 3);
	CHECK(wire_len[0] == 99 && !memcmp(wire[0], f1, 99));
	CHECK(wire_len[1] == 61 && !memcmp(wire[1], f2, 61));
	CHECK(wire_len[2] == 344 && !memcmp(wire[2], f3, 344));
	CHECK(d->violations == 0);
	/* short frame padded to 60 */
	pos = 0;
	put_seg(buf, &pos, (1u << 13) | (1u << 12) | 42, 42, f1, 42);
	d->ops->out(d, 2, buf, pos);
	CHECK(nwire == 4 && wire_len[3] == 60 && wire[3][59] == 0);
	/* malformed: no FIRST_SEG; length mismatch */
	pos = 0;
	put_seg(buf, &pos, (1u << 12) | 99, 99, f1, 99);
	put_seg(buf, &pos, (1u << 13) | (1u << 12) | 50, 99, f1, 50);
	d->ops->out(d, 2, buf, pos);
	CHECK(nwire == 4 && d->violations == 2);
	CHECK(rd(d, 0x08) & (1u << 14));		/* TXE */
	wr(d, 0x08, 1u << 14);
	CHECK(!(rd(d, 0x08) & (1u << 14)));
	d->violations = 0;
	/* stall_out until CLEAR_FEATURE */
	d->ops->ctl(d, "stall_out");
	CHECK(d->ops->out(d, 2, buf, 4) == MODEL_USBDEV_STALL);
	CHECK(ctrl(d, 0x02, 1, 0, 0x02, 0, buf) == 0);
	pos = 0;
	put_seg(buf, &pos, (1u << 13) | (1u << 12) | 99, 99, f1, 99);
	/* The short last packet can omit its one byte of padding. */
	CHECK(d->ops->out(d, 2, buf, pos - 1) == 0 && nwire == 5);
	CHECK(wire_len[4] == 99 && !memcmp(wire[4], f1, 99));
	CHECK(d->ops->out(d, 2, buf, pos - 1) == 0 && nwire == 6);
	CHECK(wire_len[5] == 99 && !memcmp(wire[5], f1, 99));
}

static void test_rx(model_usbdev_t *d)
{
	static uint8_t buf[32768];
	uint8_t f[3][1600], mc[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb };
	uint8_t other[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
	uint8_t bc[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	int n, pos, h;

	mkframe(f[0], MAC, 1000, 10);
	/* receiver off */
	CHECK(d->ops->wire_rx(d, f[0], 1000) == -1 && d->rx_off == 1);
	/* empty: ZLP with BIR=0, NAK with BIR=1 */
	CHECK(d->ops->in(d, 1, buf, 16384) == 0);
	wr(d, 0x14, 1u << 12);
	CHECK(d->ops->in(d, 1, buf, 16384) == MODEL_USBDEV_NAK);
	/* RXEN, RXDOFF=2, no MEF: one frame per transfer */
	wr(d, 0x14, (1u << 12) | (2u << 9));
	wr(d, 0x100, rd(d, 0x100) | (1u << 2));
	mkframe(f[1], MAC, 61, 11);
	mkframe(f[2], MAC, 30, 12);
	CHECK(d->ops->wire_rx(d, f[0], 1000) == 0);
	CHECK(d->ops->wire_rx(d, f[1], 61) == 0);
	CHECK(rd(d, 0x18) == (uint32_t)(4 + 1004 + 4 + 68));
	n = d->ops->in(d, 1, buf, 16384);
	pos = 0;
	CHECK(n == 4 + 1008 && check_unit(buf, &pos, 2, f[0], 1000) == 1000);
	n = d->ops->in(d, 1, buf, 16384);
	pos = 0;
	CHECK(n == 4 + 68 && check_unit(buf, &pos, 2, f[1], 61) == 61);
	CHECK(buf[4] == 0 && buf[5] == 0);		/* RXDOFF bytes */
	CHECK(d->ops->in(d, 1, buf, 16384) == MODEL_USBDEV_NAK);
	/* MEF + BCE, BURST_CAP 4 (2048 bytes): 2 + 1 frames */
	wr(d, 0x14, (1u << 12) | (2u << 9) | (1u << 5) | (1u << 1));
	wr(d, 0x38, 4);
	d->ops->wire_rx(d, f[0], 1000);
	d->ops->wire_rx(d, f[0], 1000);
	d->ops->wire_rx(d, f[2], 30);
	n = d->ops->in(d, 1, buf, 2048);
	pos = 0;
	CHECK(n == 2 * 1012);
	CHECK(check_unit(buf, &pos, 2, f[0], 1000) == 1000);
	CHECK(check_unit(buf, &pos, 2, f[0], 1000) == 1000 && pos == n);
	n = d->ops->in(d, 1, buf, 2048);
	pos = 0;
	CHECK(n == 4 + 68 && check_unit(buf, &pos, 2, f[2], 30) == 60);
	/* BURST_CAP 20 (10240): many frames in one transfer, RXDOFF 0 */
	wr(d, 0x14, (1u << 12) | (1u << 5) | (1u << 1));
	wr(d, 0x38, 20);
	d->ops->wire_rx(d, f[1], 61);
	d->ops->wire_rx(d, f[0], 1000);
	d->ops->wire_rx(d, f[2], 30);
	n = d->ops->in(d, 1, buf, 10240);
	pos = 0;
	CHECK(check_unit(buf, &pos, 0, f[1], 61) == 61);
	CHECK((pos & 3) == 0);
	CHECK(check_unit(buf, &pos, 0, f[0], 1000) == 1000);
	CHECK(check_unit(buf, &pos, 0, f[2], 30) == 60 && pos == n);
	CHECK(d->violations == 0);
	/* host transfer shorter than BURST_CAP: violation */
	d->ops->wire_rx(d, f[2], 30);
	d->ops->in(d, 1, buf, 512);
	CHECK(d->violations == 1);
	d->violations = 0;
	wr(d, 0x38, 0);

	/* filters */
	d->rx_filtered = 0;
	mkframe(f[0], other, 100, 20);
	CHECK(d->ops->wire_rx(d, f[0], 100) == -1 && d->rx_filtered == 1);
	mkframe(f[0], bc, 100, 21);
	CHECK(d->ops->wire_rx(d, f[0], 100) == 0);
	n = d->ops->in(d, 1, buf, 16384);
	CHECK(n > 0 && (le32(buf) & (1u << 13)));	/* BF */
	wr(d, 0x100, rd(d, 0x100) | (1u << 11));	/* BCAST: disable */
	CHECK(d->ops->wire_rx(d, f[0], 100) == -1 && d->rx_filtered == 2);
	mkframe(f[0], mc, 100, 22);
	CHECK(d->ops->wire_rx(d, f[0], 100) == -1 && d->rx_filtered == 3);
	h = hash6(mc);
	wr(d, (h & 0x20) ? 0x10C : 0x110, 1u << (h & 0x1F));
	CHECK(d->ops->wire_rx(d, f[0], 100) == -1);	/* HPFILT off */
	wr(d, 0x100, rd(d, 0x100) | (1u << 13));	/* HPFILT */
	CHECK(d->ops->wire_rx(d, f[0], 100) == 0);
	n = d->ops->in(d, 1, buf, 16384);
	CHECK(n > 0 && (le32(buf) & (1u << 10)));	/* MF */
	wr(d, 0x10C, 0); wr(d, 0x110, 0);
	CHECK(d->ops->wire_rx(d, f[0], 100) == -1);
	wr(d, 0x100, rd(d, 0x100) | (1u << 19));	/* MCPAS */
	CHECK(d->ops->wire_rx(d, f[0], 100) == 0);
	d->ops->in(d, 1, buf, 16384);
	mkframe(f[0], other, 100, 23);
	CHECK(d->ops->wire_rx(d, f[0], 100) == -1);
	wr(d, 0x100, rd(d, 0x100) | (1u << 18));	/* PRMS */
	CHECK(d->ops->wire_rx(d, f[0], 100) == 0);
	d->ops->in(d, 1, buf, 16384);
	wr(d, 0x100, (1u << 3) | (1u << 2));		/* back to perfect */

	/* rx_error */
	mkframe(f[0], MAC, 100, 24);
	d->ops->ctl(d, "rx_error");
	d->ops->wire_rx(d, f[0], 100);
	n = d->ops->in(d, 1, buf, 16384);
	CHECK(n > 0 && (le32(buf) & 0x8002) == 0x8002);
	CHECK(le32(buf + 4 + 100) != crc32_le(buf + 4, 100));

	/* overflow */
	mkframe(f[0], MAC, 1514, 25);
	d->rx_overflow = 0;
	for (int i = 0; i < 20; i++)
		d->ops->wire_rx(d, f[0], 1514);
	CHECK(d->rx_overflow == 7 && (rd(d, 0x08) & (1u << 11)));
	wr(d, 0x08, 1u << 11);
	/* drain (MEF off) */
	wr(d, 0x14, 1u << 12);
	for (int i = 0; i < 13; i++) {
		pos = 0;
		n = d->ops->in(d, 1, buf, 16384);
		CHECK(n == 4 + 1520 && check_unit(buf, &pos, 0, f[0], 1514) ==
		      1514);
	}
	CHECK(rd(d, 0x18) == 0);
	/* stall_in */
	d->ops->ctl(d, "stall_in");
	CHECK(d->ops->in(d, 1, buf, 512) == MODEL_USBDEV_STALL);
	CHECK(ctrl(d, 0x82, 0, 0, 0x81, 2, buf) == 2 && buf[0] == 1);
	CHECK(ctrl(d, 0x02, 1, 0, 0x81, 0, buf) == 0);
	CHECK(d->ops->in(d, 1, buf, 512) == MODEL_USBDEV_NAK);
	/* RXEN off: RX_STOP */
	wr(d, 0x100, 1u << 3);
	CHECK(rd(d, 0x08) & (1u << 16));
	wr(d, 0x08, 1u << 16);
	wr(d, 0x100, (1u << 3) | (1u << 2));
	CHECK(d->violations == 0);
}

static void test_link(model_usbdev_t *d)
{
	uint8_t b[16];
	int v;

	CHECK(d->ops->in(d, 3, b, 16) == MODEL_USBDEV_NAK);
	wr(d, 0x68, 1u << 15);				/* PHY_INT enable */
	mii_write(d, 30, 0x40 | 0x10);			/* ANEG_COMP|LINK_DOWN */
	mii_read(d, 29);
	wr(d, 0x08, 0xFFFFFFFF);
	CHECK(d->ops->in(d, 3, b, 16) == MODEL_USBDEV_NAK);
	d->ops->set_link(d, 0);
	CHECK(d->ops->in(d, 3, b, 16) == 4 && (le32(b) & (1u << 15)));
	CHECK(!(mii_read(d, 1) & 4));
	/* clearing INT_STS alone does not help while the source is set */
	wr(d, 0x08, 1u << 15);
	CHECK(d->ops->in(d, 3, b, 16) == 4);
	v = mii_read(d, 29);
	CHECK(v & 0x10);
	wr(d, 0x08, 1u << 15);
	CHECK(d->ops->in(d, 3, b, 16) == MODEL_USBDEV_NAK);
	{	/* frames are not received with the link down */
		uint8_t f[100];
		unsigned long off = d->rx_off;
		mkframe(f, MAC, 100, 30);
		CHECK(d->ops->wire_rx(d, f, 100) == -1 && d->rx_off == off + 1);
	}
	d->ops->set_link(d, 1);
	tick(d, 100);
	CHECK(d->ops->in(d, 3, b, 16) == MODEL_USBDEV_NAK);  /* ENERGYON masked */
	tick(d, 250);
	CHECK(d->ops->in(d, 3, b, 16) == 4 && (le32(b) & (1u << 15)));
	v = mii_read(d, 29);
	CHECK(v & 0x40);
	wr(d, 0x08, 1u << 15);
	CHECK(d->ops->in(d, 3, b, 16) == MODEL_USBDEV_NAK);
	CHECK(mii_read(d, 1) & 4);
	/* partner 10 half: speed indication */
	d->ops->ctl(d, "partner=10h");
	d->ops->ctl(d, "an_ms=50");
	mii_write(d, 0, 0x1200);			/* restart AN */
	tick(d, 60);
	v = mii_read(d, 31);
	CHECK(((v >> 2) & 7) == 1);
	CHECK(d->ops->ctl(d, "stall_int") == 0);
	CHECK(d->ops->in(d, 3, b, 16) == MODEL_USBDEV_STALL);
	CHECK(ctrl(d, 0x02, 1, 0, 0x83, 0, b) == 0);
	CHECK(d->violations == 0);
}

int main(void)
{
	model_usbdev_t *d = model_usbdev_smsc9512_new(MAC);

	if (!d) {
		printf("[smsc-selftest] FAIL: no device\n");
		return 1;
	}
	d->wire_tx = wire_tx;
	d->wire_ctx = NULL;
	d->ops->tick(d, now_ms = 1000);
	test_descriptors(d);
	test_regs_eeprom(d);
	test_noeeprom();
	test_phy(d);
	test_tx(d);
	test_rx(d);
	test_link(d);
	d->ops->reset(d);
	CHECK(ctrl(d, 0x80, 8, 0, 0, 1, (uint8_t[4]){ 0 }) == 1);
	d->ops->destroy(d);
	printf("[smsc-selftest] %s %d/%d\n", nfail ? "FAIL" : "PASS", npass,
	       nfail);
	return nfail ? 1 : 0;
}
