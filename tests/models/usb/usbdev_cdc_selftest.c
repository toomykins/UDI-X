/*
 * tests/models/usb/usbdev_cdc_selftest.c -- standalone self-test of
 * the CDC-ECM / CDC-NCM device model (usbdev_cdc.c).  It acts as
 * a minimal USB host calling the model's ops directly: enumeration and
 * descriptor parsing, standard requests, the ECM and NCM class requests,
 * both data paths with their framing rules, the receive filters, the
 * notifications, endpoint halts and the violation counters.
 *
 *   gcc -O1 -g -Wall -Wextra -fsanitize=address,undefined \
 *       -o cdcst usbdev_cdc_selftest.c usbdev_cdc.c
 *
 * Prints "[cdc-selftest] PASS n/0" (checks / failures); exit 0 iff all
 * pass.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */
#include "usbdev.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks, fails;

#define CHECK(cond, ...) do { checks++; if (!(cond)) { fails++; \
	printf("[cdc-selftest] FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ------------------------------------------------------------ the wire */

#define WMAX 64
struct wire {
	int n;
	int len[WMAX];
	uint8_t f[WMAX][1600];
};

static void wire_tx(void *ctx, const uint8_t *frame, int len)
{
	struct wire *w = ctx;

	if (w->n < WMAX && len <= 1600) {
		memcpy(w->f[w->n], frame, (size_t)len);
		w->len[w->n] = len;
	}
	w->n++;
}

/* --------------------------------------------------------------- host */

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
	    (uint32_t)p[3] << 24;
}
static void put16(uint8_t *p, unsigned v) { p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; }
static void put32(uint8_t *p, uint32_t v)
{
	put16(p, v & 0xffff);
	put16(p + 2, v >> 16);
}

static uint8_t cbuf[4096];

static int ctrl(model_usbdev_t *d, int rt, int req, int val, int idx, int len,
		const uint8_t *out)
{
	uint8_t s[8];

	s[0] = (uint8_t)rt; s[1] = (uint8_t)req;
	put16(s + 2, (unsigned)val); put16(s + 4, (unsigned)idx);
	put16(s + 6, (unsigned)len);
	memset(cbuf, 0xEE, sizeof cbuf);
	if (out)
		memcpy(cbuf, out, (size_t)len);
	return d->ops->control(d, s, cbuf);
}

static const uint8_t MAC[6] = { 0x02, 0x1A, 0x2b, 0xC3, 0xd4, 0xE5 };
static const uint8_t OTHER[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x99 };
static const uint8_t BCAST[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
static const uint8_t MC1[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 };
static const uint8_t MC2[6] = { 0x33, 0x33, 0x00, 0x00, 0x00, 0x01 };

static int mkframe(uint8_t *f, const uint8_t *dst, int len, int seed)
{
	int i;

	memcpy(f, dst, 6);
	memcpy(f + 6, OTHER, 6);
	f[12] = 0x08; f[13] = 0x00;
	for (i = 14; i < len; i++)
		f[i] = (uint8_t)(seed * 7 + i);
	return len;
}

/* read the speed-change + connection pair; returns 1 if as expected */
static int expect_link_notifs(model_usbdev_t *d, int up)
{
	uint8_t b[64];
	int n, ok = 1;

	n = d->ops->in(d, 1, b, 16);
	ok &= n == 16 && b[0] == 0xA1 && b[1] == 0x2A && le16(b + 4) == 0 &&
	    le16(b + 6) == 8 &&
	    le32(b + 8) == (up ? 100000000u : 0) &&
	    le32(b + 12) == (up ? 100000000u : 0);
	n = d->ops->in(d, 1, b, 16);
	ok &= n == 8 && b[0] == 0xA1 && b[1] == 0x00 && le16(b + 2) == up &&
	    le16(b + 6) == 0;
	ok &= d->ops->in(d, 1, b, 16) == MODEL_USBDEV_NAK;
	return ok;
}

/* parse the configuration; checks layout for function ncm at mps */
static void check_config(model_usbdev_t *d, int ncm, int mps, int *imac)
{
	uint8_t b[512];
	int n, tot, i, cur_if = -1, cur_alt = -1;
	int seen_hdr = 0, seen_union = 0, seen_eth = 0, seen_ncm = 0;
	int ep81 = 0, ep82 = 0, ep02 = 0, alt0eps = -1, alt1eps = -1;
	int expect_tot = ncm ? 86 : 80;

	n = ctrl(d, 0x80, 6, 0x0200, 0, 9, NULL);
	CHECK(n == 9, "config header %d", n);
	tot = le16(cbuf + 2);
	CHECK(tot == expect_tot && cbuf[1] == 2 && cbuf[4] == 2 &&
	      cbuf[5] == 1, "config: total %d", tot);
	n = ctrl(d, 0x80, 6, 0x0200, 0, 255, NULL);
	CHECK(n == tot, "config full %d", n);
	memcpy(b, cbuf, (size_t)n);
	for (i = 0; i + 2 <= n && b[i] >= 2; i += b[i]) {
		uint8_t *p = b + i;

		switch (p[1]) {
		case 4:
			cur_if = p[2]; cur_alt = p[3];
			if (cur_if == 0)
				CHECK(p[5] == 0x02 && p[6] == (ncm ? 0x0D : 0x06)
				      && p[7] == 0 && p[4] == 1, "comm if");
			if (cur_if == 1) {
				CHECK(p[5] == 0x0A && p[7] == (ncm ? 1 : 0),
				      "data if proto %d", p[7]);
				if (cur_alt == 0) alt0eps = p[4];
				if (cur_alt == 1) alt1eps = p[4];
			}
			break;
		case 0x24:
			CHECK(cur_if == 0, "functional desc outside if 0");
			if (p[2] == 0x00) {
				seen_hdr = 1;
				CHECK(p[0] == 5 && le16(p + 3) == 0x0120, "hdr");
			} else if (p[2] == 0x06) {
				seen_union = 1;
				CHECK(p[0] == 5 && p[3] == 0 && p[4] == 1, "union");
			} else if (p[2] == 0x0F) {
				seen_eth = 1;
				CHECK(p[0] == 13 && le32(p + 4) == 0 &&
				      le16(p + 8) == 1514 && le16(p + 10) == 16 &&
				      p[12] == 0, "ether func");
				*imac = p[3];
			} else if (p[2] == 0x1A) {
				seen_ncm = 1;
				CHECK(p[0] == 6 && le16(p + 3) == 0x0100 &&
				      (p[5] & 0x01), "ncm func caps 0x%x", p[5]);
			}
			break;
		case 5:
			if (p[2] == 0x81) {
				ep81 = 1;
				CHECK(cur_if == 0 && p[3] == 3 && le16(p + 4) == 16
				      && p[6] == (mps == 512 ? 9 : 32), "ep81");
			} else if (p[2] == 0x82 || p[2] == 0x02) {
				CHECK(cur_if == 1 && cur_alt == 1 && p[3] == 2 &&
				      le16(p + 4) == mps, "bulk ep 0x%x", p[2]);
				if (p[2] == 0x82) ep82 = 1; else ep02 = 1;
			} else {
				CHECK(0, "unexpected ep 0x%x", p[2]);
			}
			break;
		}
	}
	CHECK(i == n, "descriptor walk ends at %d of %d", i, n);
	CHECK(seen_hdr && seen_union && seen_eth && seen_ncm == ncm,
	      "functional descriptors");
	CHECK(ep81 && ep82 && ep02 && alt0eps == 0 && alt1eps == 2,
	      "endpoints");
}

static void check_strings(model_usbdev_t *d, int imac)
{
	char want[13], got[13];
	int n, i;

	n = ctrl(d, 0x80, 6, 0x0300, 0, 255, NULL);
	CHECK(n == 4 && cbuf[0] == 4 && cbuf[1] == 3 && le16(cbuf + 2) == 0x0409,
	      "langid table");
	snprintf(want, sizeof want, "%02X%02X%02X%02X%02X%02X", MAC[0], MAC[1],
		 MAC[2], MAC[3], MAC[4], MAC[5]);
	n = ctrl(d, 0x80, 6, 0x0300 | imac, 0x0409, 255, NULL);
	CHECK(n == 26 && cbuf[0] == 26 && cbuf[1] == 3, "mac string len %d", n);
	for (i = 0; i < 12; i++) {
		got[i] = (char)cbuf[2 + 2 * i];
		CHECK(cbuf[3 + 2 * i] == 0, "utf16 high byte");
	}
	got[12] = 0;
	CHECK(!strcmp(got, want), "mac string %s want %s", got, want);
	n = ctrl(d, 0x80, 6, 0x0300 | imac, 0x0409, 2, NULL);
	CHECK(n == 2 && cbuf[0] == 26, "truncated string %d", n);
	for (i = 1; i <= 3; i++) {
		n = ctrl(d, 0x80, 6, 0x0300 | i, 0x0409, 255, NULL);
		CHECK(n > 2 && cbuf[0] == n, "string %d", i);
	}
	CHECK(ctrl(d, 0x80, 6, 0x0309, 0x0409, 255, NULL) == MODEL_USBDEV_STALL,
	      "bad string index");
}

static void enumerate(model_usbdev_t *d, int ncm, int hs, int *imac)
{
	int n;

	d->ops->reset(d);
	n = ctrl(d, 0x80, 6, 0x0100, 0, 8, NULL);
	CHECK(n == 8 && cbuf[7] == 64, "device desc 8 bytes");
	n = ctrl(d, 0x80, 6, 0x0100, 0, 18, NULL);
	CHECK(n == 18 && cbuf[0] == 18 && cbuf[1] == 1 &&
	      le16(cbuf + 2) == 0x0200 && cbuf[4] == 2 && cbuf[7] == 64 &&
	      le16(cbuf + 8) == 0x1d6b &&
	      le16(cbuf + 10) == (ncm ? 0x0104 : 0x0103) && cbuf[17] == 1 &&
	      cbuf[14] == 1 && cbuf[15] == 2 && cbuf[16] == 3, "device desc");
	check_config(d, ncm, hs ? 512 : 64, imac);
	check_strings(d, *imac);
	n = ctrl(d, 0x80, 6, 0x0600, 0, 10, NULL);
	if (hs) {
		CHECK(n == 10 && cbuf[1] == 6 && cbuf[4] == 2, "qualifier");
		n = ctrl(d, 0x80, 6, 0x0700, 0, 255, NULL);
		CHECK(n == (ncm ? 86 : 80) && cbuf[1] == 7, "other speed");
		/* full-speed layout in the other speed config */
		CHECK(le16(cbuf + n - 3) == 64, "other speed mps");
	} else {
		CHECK(n == MODEL_USBDEV_STALL, "qualifier at full speed");
	}
	CHECK(ctrl(d, 0x80, 6, 0x0F00, 0, 5, NULL) == MODEL_USBDEV_STALL, "BOS");
	CHECK(ctrl(d, 0x80, 0, 0, 0, 2, NULL) == 2 && cbuf[0] == 0, "status");
	CHECK(ctrl(d, 0x80, 8, 0, 0, 1, NULL) == 1 && cbuf[0] == 0, "get cfg 0");
	CHECK(ctrl(d, 0x00, 9, 2, 0, 0, NULL) == MODEL_USBDEV_STALL, "set cfg 2");
	CHECK(ctrl(d, 0x01, 11, 1, 1, 0, NULL) == MODEL_USBDEV_STALL,
	      "set if unconfigured");
	CHECK(ctrl(d, 0x80, 0x77, 0, 0, 2, NULL) == MODEL_USBDEV_STALL, "unknown");
	CHECK(ctrl(d, 0x21, 0x43, 0x0E, 0, 0, NULL) == MODEL_USBDEV_STALL,
	      "class req unconfigured");
	CHECK(ctrl(d, 0x00, 9, 1, 0, 0, NULL) == 0, "set cfg 1");
	CHECK(ctrl(d, 0x80, 8, 0, 0, 1, NULL) == 1 && cbuf[0] == 1, "get cfg 1");
	CHECK(ctrl(d, 0x81, 10, 0, 1, 1, NULL) == 1 && cbuf[0] == 0, "get if");
	CHECK(ctrl(d, 0x81, 0, 0, 1, 2, NULL) == 2, "if status");
	CHECK(ctrl(d, 0x81, 0, 0, 2, 2, NULL) == MODEL_USBDEV_STALL, "if 2 status");
	CHECK(ctrl(d, 0x01, 11, 1, 0, 0, NULL) == MODEL_USBDEV_STALL, "if0 alt1");
	CHECK(ctrl(d, 0x01, 11, 2, 1, 0, NULL) == MODEL_USBDEV_STALL, "if1 alt2");
	CHECK(ctrl(d, 0x00, 3, 1, 0, 0, NULL) == MODEL_USBDEV_STALL,
	      "remote wakeup");
}

static void set_alt1(model_usbdev_t *d)
{
	CHECK(ctrl(d, 0x01, 11, 1, 1, 0, NULL) == 0, "set alt 1");
	CHECK(ctrl(d, 0x81, 10, 0, 1, 1, NULL) == 1 && cbuf[0] == 1, "alt 1");
	CHECK(expect_link_notifs(d, 1), "link up notifications");
}

static void set_filter(model_usbdev_t *d, int f)
{
	CHECK(ctrl(d, 0x21, 0x43, f, 0, 0, NULL) == 0, "filter 0x%x", f);
}

/* ---------------------------------------------------------------- ECM */

static int ecm_send(model_usbdev_t *d, const uint8_t *f, int len, int mps)
{
	/* the host's way: one transfer, plus a ZLP if a multiple of mps */
	int r = d->ops->out(d, 2, f, len);

	if (r == 0 && len % mps == 0)
		r = d->ops->out(d, 2, f, 0);
	return r;
}

static int ecm_recv(model_usbdev_t *d, uint8_t *b, int max)
{
	return d->ops->in(d, 2, b, max);
}

static void test_ecm(void)
{
	struct wire *w = calloc(1, sizeof *w);
	model_usbdev_t *d = model_usbdev_cdc_new(MODEL_CDC_ECM, MODEL_USBDEV_HIGH, MAC);
	uint8_t f[2048], b[4096];
	int imac = 0, n, i, mps = 512;
	unsigned long v0, t0, o0;

	CHECK(d && w, "new");
	if (!d || !w)
		return;
	CHECK(!strcmp(d->ops->name, "cdc-ecm"), "name");
	d->wire_tx = wire_tx;
	d->wire_ctx = w;
	CHECK(d->ops->ctl(d, "help") == 0 && d->ops->ctl(d, "bogus") == -1,
	      "ctl");
	enumerate(d, 0, 1, &imac);
	CHECK(imac == 4, "iMACAddress %d", imac);

	/* alt 0: no traffic */
	v0 = d->violations;
	mkframe(f, MAC, 60, 1);
	CHECK(d->ops->out(d, 2, f, 60) == MODEL_USBDEV_STALL, "out alt 0");
	CHECK(d->ops->in(d, 2, b, 512) == MODEL_USBDEV_STALL, "in alt 0");
	CHECK(d->violations == v0 + 2, "alt 0 traffic violations");
	o0 = d->rx_off;
	CHECK(d->ops->wire_rx(d, f, 60) == -1 && d->rx_off == o0 + 1,
	      "rx in alt 0");
	CHECK(d->ops->in(d, 1, b, 16) == MODEL_USBDEV_NAK, "no notif in alt 0");
	CHECK(ctrl(d, 0x82, 0, 0, 0x82, 2, NULL) == MODEL_USBDEV_STALL,
	      "ep 0x82 status in alt 0");

	set_alt1(d);
	v0 = d->violations;

	/* host -> wire: short packet framing */
	w->n = 0;
	mkframe(f, OTHER, 60, 2);
	CHECK(ecm_send(d, f, 60, mps) == 0, "send 60");
	CHECK(w->n == 1 && w->len[0] == 60 && !memcmp(w->f[0], f, 60), "tx 60");
	/* frame of exactly 2*MPS: nothing until the ZLP */
	mkframe(f, OTHER, 1024, 3);
	CHECK(d->ops->out(d, 2, f, 1024) == 0 && w->n == 1, "1024 pending");
	CHECK(d->ops->out(d, 2, f, 0) == 0 && w->n == 2 && w->len[1] == 1024 &&
	      !memcmp(w->f[1], f, 1024), "1024 after ZLP");
	/* frame split over transfers: 512 + 100 */
	mkframe(f, OTHER, 612, 4);
	CHECK(d->ops->out(d, 2, f, 512) == 0 && w->n == 2, "512 part");
	CHECK(d->ops->out(d, 2, f + 512, 100) == 0 && w->n == 3 &&
	      w->len[2] == 612 && !memcmp(w->f[2], f, 612), "612 joined");
	/* 1514: max */
	mkframe(f, OTHER, 1514, 5);
	CHECK(ecm_send(d, f, 1514, mps) == 0 && w->n == 4 && w->len[3] == 1514,
	      "1514");
	CHECK(d->violations == v0, "no violations so far");
	t0 = d->tx_frames;
	CHECK(t0 == 4, "tx_frames %lu", t0);
	/* violations: short, long, lone ZLP */
	CHECK(ecm_send(d, f, 10, mps) == 0 && d->violations == v0 + 1, "short");
	mkframe(f, OTHER, 1600, 6);
	CHECK(ecm_send(d, f, 1600, mps) == 0 && d->violations == v0 + 2, "long");
	CHECK(d->ops->out(d, 2, f, 0) == 0 && d->violations == v0 + 3, "lone ZLP");
	CHECK(w->n == 4 && d->tx_frames == t0, "nothing sent for violations");
	/* the long frame did not corrupt the next one */
	mkframe(f, OTHER, 100, 7);
	CHECK(ecm_send(d, f, 100, mps) == 0 && w->n == 5 && w->len[4] == 100 &&
	      !memcmp(w->f[4], f, 100), "after long");

	/* wire -> host */
	v0 = d->violations;
	CHECK(ecm_recv(d, b, 2048) == MODEL_USBDEV_NAK, "nak when empty");
	mkframe(f, MAC, 60, 8);
	CHECK(d->ops->wire_rx(d, f, 60) == 0, "rx directed");
	n = ecm_recv(d, b, 2048);
	CHECK(n == 60 && !memcmp(b, f, 60), "in 60: %d", n);
	mkframe(f, MAC, 512, 9);	/* exactly 1 MPS: frame + ZLP */
	d->ops->wire_rx(d, f, 512);
	n = ecm_recv(d, b, 2048);
	CHECK(n == 512 && !memcmp(b, f, 512), "in 512");
	CHECK(ecm_recv(d, b, 2048) == MODEL_USBDEV_NAK, "512 ended transfer");
	mkframe(f, MAC, 700, 10);	/* host reads in MPS pieces */
	d->ops->wire_rx(d, f, 700);
	n = ecm_recv(d, b, 512);
	CHECK(n == 512 && !memcmp(b, f, 512), "700 part 1");
	n = ecm_recv(d, b + 512, 512);
	CHECK(n == 188 && !memcmp(b, f, 700), "700 part 2");
	CHECK(d->violations == v0, "no rx violations");
	/* babble: host buffer not a multiple of MPS and too small */
	d->ops->wire_rx(d, f, 700);
	n = ecm_recv(d, b, 100);
	CHECK(n == 100 && d->violations == v0 + 1, "babble");
	CHECK(ecm_recv(d, b, 2048) == MODEL_USBDEV_NAK, "babbled frame dropped");

	/* filters: default directed + broadcast + all-multicast */
	{
		unsigned long fl = d->rx_filtered;

		mkframe(f, BCAST, 60, 11);
		CHECK(d->ops->wire_rx(d, f, 60) == 0, "bcast default");
		mkframe(f, MC2, 60, 12);
		CHECK(d->ops->wire_rx(d, f, 60) == 0, "mcast default");
		mkframe(f, OTHER, 60, 13);
		CHECK(d->ops->wire_rx(d, f, 60) == -1 &&
		      d->rx_filtered == fl + 1, "other unicast filtered");
		CHECK(ecm_recv(d, b, 2048) == 60 && !memcmp(b, BCAST, 6), "b");
		CHECK(ecm_recv(d, b, 2048) == 60 && !memcmp(b, MC2, 6), "m");
		CHECK(d->ops->wire_rx(d, f, 10) == -1 &&
		      d->rx_filtered == fl + 2, "runt");

		/* MULTICAST with empty list: no multicast */
		set_filter(d, 0x04 | 0x08 | 0x10);
		mkframe(f, MC1, 60, 14);
		CHECK(d->ops->wire_rx(d, f, 60) == -1, "mc, empty list");
		{
			uint8_t l[12];

			memcpy(l, MC1, 6);
			memcpy(l + 6, MAC, 6);
			CHECK(ctrl(d, 0x21, 0x40, 2, 0, 12, l) == 0, "mc list");
			CHECK(ctrl(d, 0x21, 0x40, 2, 0, 6, l) ==
			      MODEL_USBDEV_STALL, "mc list bad length");
			CHECK(ctrl(d, 0x21, 0x40, 17, 0, 102, NULL) ==
			      MODEL_USBDEV_STALL, "mc list too long");
			CHECK(ctrl(d, 0x21, 0x40, 16, 0, 96, NULL) == 0,
			      "mc list 16");
			CHECK(ctrl(d, 0x21, 0x40, 1, 0, 6, l) == 0, "mc 1");
		}
		CHECK(d->ops->wire_rx(d, f, 60) == 0, "mc in list");
		mkframe(f, MC2, 60, 15);
		CHECK(d->ops->wire_rx(d, f, 60) == -1, "mc not in list");
		set_filter(d, 0x04 | 0x08 | 0x02);
		CHECK(d->ops->wire_rx(d, f, 60) == 0, "all multicast");
		set_filter(d, 0x04);
		mkframe(f, BCAST, 60, 16);
		CHECK(d->ops->wire_rx(d, f, 60) == -1, "bcast off");
		mkframe(f, MC1, 60, 16);
		CHECK(d->ops->wire_rx(d, f, 60) == -1, "mc off");
		mkframe(f, MAC, 60, 16);
		CHECK(d->ops->wire_rx(d, f, 60) == 0, "directed only");
		set_filter(d, 0x08);
		CHECK(d->ops->wire_rx(d, f, 60) == -1, "directed off");
		set_filter(d, 0x01);
		mkframe(f, OTHER, 60, 17);
		CHECK(d->ops->wire_rx(d, f, 60) == 0, "promiscuous");
		set_filter(d, 0);
		o0 = d->rx_off;
		CHECK(d->ops->wire_rx(d, f, 60) == -1 && d->rx_off == o0 + 1,
		      "filter 0 = receiver off");
		v0 = d->violations;
		CHECK(ctrl(d, 0x21, 0x43, 0x10C, 0, 0, NULL) == 0 &&
		      d->violations == v0 + 1, "reserved filter bits");
		CHECK(ctrl(d, 0xA1, 0x44, 1, 0, 4, NULL) == MODEL_USBDEV_STALL,
		      "statistics");
		for (i = 0; i < 4; i++)
			CHECK(ecm_recv(d, b, 2048) == 60, "drain %d", i);
		CHECK(ecm_recv(d, b, 2048) == MODEL_USBDEV_NAK, "drained");
	}

	/* overflow */
	set_filter(d, 0x01);
	mkframe(f, MAC, 100, 18);
	for (i = 0; i < 33; i++) {
		f[20] = (uint8_t)i;
		d->ops->wire_rx(d, f, 100);
	}
	CHECK(d->rx_overflow == 1, "overflow %lu", d->rx_overflow);
	n = ecm_recv(d, b, 2048);
	CHECK(n == 100 && b[20] == 0, "first queued first");

	/* stall injection */
	CHECK(d->ops->ctl(d, "stall_in") == 0, "stall_in");
	CHECK(ecm_recv(d, b, 2048) == MODEL_USBDEV_STALL, "in halted");
	CHECK(ctrl(d, 0x82, 0, 0, 0x82, 2, NULL) == 2 && cbuf[0] == 1,
	      "halt status");
	CHECK(ctrl(d, 0x02, 1, 0, 0x82, 0, NULL) == 0, "clear halt");
	CHECK(ctrl(d, 0x82, 0, 0, 0x82, 2, NULL) == 2 && cbuf[0] == 0,
	      "halt cleared");
	n = ecm_recv(d, b, 2048);
	CHECK(n == 100 && b[20] == 1, "in after clear");
	CHECK(d->ops->ctl(d, "stall_out") == 0, "stall_out");
	w->n = 0;
	mkframe(f, OTHER, 60, 19);
	CHECK(d->ops->out(d, 2, f, 60) == MODEL_USBDEV_STALL && w->n == 0,
	      "out halted");
	CHECK(ctrl(d, 0x02, 1, 0, 0x02, 0, NULL) == 0, "clear out halt");
	CHECK(ecm_send(d, f, 60, mps) == 0 && w->n == 1, "out after clear");
	CHECK(ctrl(d, 0x02, 3, 0, 0x81, 0, NULL) == 0 &&
	      d->ops->in(d, 1, b, 16) == MODEL_USBDEV_STALL &&
	      ctrl(d, 0x02, 1, 0, 0x81, 0, NULL) == 0, "int halt");

	/* alt 0 resets the filters and the queue */
	CHECK(ctrl(d, 0x01, 11, 0, 1, 0, NULL) == 0, "alt 0");
	set_alt1(d);
	CHECK(ecm_recv(d, b, 2048) == MODEL_USBDEV_NAK, "queue flushed");
	mkframe(f, OTHER, 60, 20);
	CHECK(d->ops->wire_rx(d, f, 60) == -1, "promisc reset by alt 0");

	/* link */
	d->ops->set_link(d, 0);
	CHECK(expect_link_notifs(d, 0), "link down notifs");
	mkframe(f, MAC, 60, 21);
	o0 = d->rx_off;
	CHECK(d->ops->wire_rx(d, f, 60) == -1 && d->rx_off == o0 + 1,
	      "rx link down");
	t0 = d->tx_frames;
	w->n = 0;
	CHECK(ecm_send(d, f, 60, mps) == 0 && w->n == 0 && d->tx_frames == t0,
	      "tx link down dropped");
	d->ops->set_link(d, 0);
	CHECK(d->ops->in(d, 1, b, 16) == MODEL_USBDEV_NAK, "no change no notif");
	d->ops->set_link(d, 1);
	CHECK(expect_link_notifs(d, 1), "link up notifs");
	CHECK(d->ops->ctl(d, "link_down") == 0 && expect_link_notifs(d, 0),
	      "ctl link_down");
	CHECK(d->ops->ctl(d, "link_up") == 0 && expect_link_notifs(d, 1),
	      "ctl link_up");
	/* partial notification read */
	CHECK(d->ops->ctl(d, "notify") == 0, "notify");
	v0 = d->violations;
	CHECK(d->ops->in(d, 1, b, 8) == 8 && b[1] == 0x2A &&
	      d->violations == v0 + 1, "notif read short: babble");
	CHECK(d->ops->in(d, 1, b, 16) == 8 && b[1] == 0, "notif conn");
	CHECK(d->ops->in(d, 1, b, 64) == MODEL_USBDEV_NAK, "notif drained");

	/* bus reset: unconfigured */
	d->ops->tick(d, 1);
	d->ops->reset(d);
	v0 = d->violations;
	CHECK(d->ops->out(d, 2, f, 60) == MODEL_USBDEV_STALL &&
	      d->violations == v0 + 1, "out after reset");
	CHECK(ctrl(d, 0x80, 8, 0, 0, 1, NULL) == 1 && cbuf[0] == 0,
	      "unconfigured after reset");
	d->ops->ctl(d, "status");
	d->ops->destroy(d);
	free(w);
}

/* ---------------------------------------------------------------- NCM */

struct ntb {
	uint8_t b[20000];
	int len;
};

/* build an NTB16: datagrams at 4-aligned offsets after the NTH, one NDP
   after them */
static int ntb_build(uint8_t *b, uint16_t seq, uint8_t *const *dg,
		     const int *dl, int n)
{
	int off = 12, i, ndp, starts[64];

	memset(b, 0, 20000);
	for (i = 0; i < n; i++) {
		off = (off + 3) & ~3;
		starts[i] = off;
		memcpy(b + off, dg[i], (size_t)dl[i]);
		off += dl[i];
	}
	ndp = (off + 3) & ~3;
	put32(b, 0x484D434E);
	put16(b + 4, 12);
	put16(b + 6, seq);
	put16(b + 10, (unsigned)ndp);
	put32(b + ndp, 0x304D434E);
	put16(b + ndp + 4, (unsigned)(8 + 4 * (n + 1)));
	put16(b + ndp + 6, 0);
	for (i = 0; i < n; i++) {
		put16(b + ndp + 8 + 4 * i, (unsigned)starts[i]);
		put16(b + ndp + 10 + 4 * i, (unsigned)dl[i]);
	}
	put16(b + ndp + 8 + 4 * n, 0);
	put16(b + ndp + 10 + 4 * n, 0);
	off = ndp + 8 + 4 * (n + 1);
	put16(b + 8, (unsigned)off);
	return off;
}

static int ncm_send(model_usbdev_t *d, const uint8_t *b, int len, int mps)
{
	int r = d->ops->out(d, 2, b, len);

	if (r == 0 && len % mps == 0 && len != 16384)
		r = d->ops->out(d, 2, b, 0);
	return r;
}

/* parse an IN NTB; returns the datagram count, -1 if malformed */
static int ntb_parse(const uint8_t *b, int len, const uint8_t **dg, int *dl,
		     int maxdg)
{
	int ndp, n = 0, wl, p;

	if (len < 12 || le32(b) != 0x484D434E || le16(b + 4) != 12 ||
	    le16(b + 8) != len)
		return -1;
	ndp = le16(b + 10);
	while (ndp) {
		if (ndp % 4 || ndp + 8 > len || le32(b + ndp) != 0x304D434E)
			return -1;
		wl = le16(b + ndp + 4);
		if (wl < 16 || wl % 4 || ndp + wl > len)
			return -1;
		for (p = ndp + 8; p + 4 <= ndp + wl; p += 4) {
			int di = le16(b + p), l = le16(b + p + 2);

			if (!di || !l)
				break;
			if (di % 4 || di + l > len || n >= maxdg)
				return -1;
			dg[n] = b + di;
			dl[n++] = l;
		}
		ndp = le16(b + ndp + 6);
	}
	return n;
}

static void test_ncm(void)
{
	struct wire *w = calloc(1, sizeof *w);
	struct ntb *t = calloc(1, sizeof *t);
	static uint8_t frames[40][1514];
	uint8_t *dg[40], b[20000], p4[4];
	const uint8_t *rdg[40];
	int dl[40], rdl[40];
	model_usbdev_t *d = model_usbdev_cdc_new(MODEL_CDC_NCM, MODEL_USBDEV_FULL, MAC);
	model_usbdev_t *e2 = model_usbdev_cdc_new(MODEL_CDC_ECM, MODEL_USBDEV_FULL, OTHER);
	int imac = 0, n, i, mps = 64, len;
	unsigned long v0;

	CHECK(d && e2 && w && t, "new");
	if (!d || !e2 || !w || !t)
		return;
	CHECK(!strcmp(d->ops->name, "cdc-ncm"), "name");
	d->wire_tx = wire_tx;
	d->wire_ctx = w;
	for (i = 0; i < 40; i++)
		dg[i] = frames[i];
	enumerate(d, 1, 0, &imac);

	/* a second instance coexists */
	CHECK(ctrl(e2, 0x80, 6, 0x0100, 0, 18, NULL) == 18 &&
	      le16(cbuf + 10) == 0x0103, "second instance");
	CHECK(ctrl(e2, 0x80, 6, 0x0304, 0, 255, NULL) == 26 && cbuf[2] == '0' &&
	      cbuf[24] == '9', "second instance MAC");

	/* NTB parameters */
	n = ctrl(d, 0xA1, 0x80, 0, 0, 28, NULL);
	CHECK(n == 28 && le16(cbuf) == 28 && le16(cbuf + 2) == 1 &&
	      le32(cbuf + 4) == 16384 && le16(cbuf + 8) == 4 &&
	      le16(cbuf + 10) == 0 && le16(cbuf + 12) == 4 &&
	      le32(cbuf + 16) == 16384 && le16(cbuf + 20) == 4 &&
	      le16(cbuf + 22) == 0 && le16(cbuf + 24) == 4 &&
	      le16(cbuf + 26) == 32, "NTB parameters");
	CHECK(ctrl(d, 0x21, 0x80, 0, 0, 28, NULL) == MODEL_USBDEV_STALL,
	      "GET_NTB_PARAMETERS wrong direction");
	CHECK(ctrl(d, 0xA1, 0x83, 0, 0, 2, NULL) == 2 && le16(cbuf) == 0,
	      "format NTB16");
	CHECK(ctrl(d, 0x21, 0x84, 1, 0, 0, NULL) == MODEL_USBDEV_STALL, "NTB32");
	CHECK(ctrl(d, 0x21, 0x84, 0, 0, 0, NULL) == 0, "set NTB16");
	CHECK(ctrl(d, 0xA1, 0x85, 0, 0, 4, NULL) == 4 && le32(cbuf) == 16384,
	      "input size default");
	put32(p4, 1000);
	CHECK(ctrl(d, 0x21, 0x86, 0, 0, 4, p4) == MODEL_USBDEV_STALL, "size 1000");
	put32(p4, 32768);
	CHECK(ctrl(d, 0x21, 0x86, 0, 0, 4, p4) == MODEL_USBDEV_STALL, "size 32k");
	put32(p4, 4096);
	CHECK(ctrl(d, 0x21, 0x86, 0, 0, 4, p4) == 0, "size 4096");
	CHECK(ctrl(d, 0xA1, 0x85, 0, 0, 4, NULL) == 4 && le32(cbuf) == 4096,
	      "input size 4096");
	CHECK(ctrl(d, 0xA1, 0x87, 0, 0, 2, NULL) == 2 && le16(cbuf) == 1514,
	      "max datagram");
	put16(p4, 2000);
	CHECK(ctrl(d, 0x21, 0x88, 0, 0, 2, p4) == MODEL_USBDEV_STALL, "maxdg 2000");
	CHECK(ctrl(d, 0xA1, 0x89, 0, 0, 2, NULL) == MODEL_USBDEV_STALL, "crc");
	set_filter(d, 0x0C);

	set_alt1(d);
	v0 = d->violations;
	CHECK(ctrl(d, 0x21, 0x84, 0, 0, 0, NULL) == MODEL_USBDEV_STALL &&
	      d->violations == v0 + 1, "set format in alt 1");
	v0 = d->violations;

	/* OUT: three datagrams in one NTB */
	dl[0] = mkframe(dg[0], OTHER, 60, 1);
	dl[1] = mkframe(dg[1], BCAST, 343, 2);
	dl[2] = mkframe(dg[2], OTHER, 1514, 3);
	len = ntb_build(t->b, 1, dg, dl, 3);
	CHECK(ncm_send(d, t->b, len, mps) == 0, "send ntb");
	CHECK(w->n == 3 && w->len[0] == 60 && w->len[1] == 343 &&
	      w->len[2] == 1514 && !memcmp(w->f[1], dg[1], 343) &&
	      !memcmp(w->f[2], dg[2], 1514), "3 datagrams out (%d)", w->n);
	CHECK(d->violations == v0, "clean NTB");
	/* split over transfers, multiple of mps + short tail */
	w->n = 0;
	CHECK(d->ops->out(d, 2, t->b, 640) == 0 && w->n == 0 &&
	      d->ops->out(d, 2, t->b + 640, len - 640) == 0 && w->n == 3,
	      "split NTB");
	/* NTB of a multiple of MPS needs the ZLP */
	dl[0] = mkframe(dg[0], OTHER, 100, 4);
	len = ntb_build(t->b, 2, dg, dl, 1);	/* 12+100 -> 112, +16 = 128 */
	CHECK(len == 128, "len %d", len);
	w->n = 0;
	CHECK(d->ops->out(d, 2, t->b, len) == 0 && w->n == 0, "no ZLP yet");
	CHECK(d->ops->out(d, 2, t->b, 0) == 0 && w->n == 1 && w->len[0] == 100,
	      "after ZLP");
	/* wBlockLength 0 = the transfer length */
	put16(t->b + 8, 0);
	w->n = 0;
	CHECK(ncm_send(d, t->b, len, mps) == 0 && w->n == 1, "wBlockLength 0");
	/* two NDPs chained */
	dl[0] = mkframe(dg[0], OTHER, 70, 5);
	dl[1] = mkframe(dg[1], OTHER, 90, 6);
	len = ntb_build(t->b, 3, dg, dl, 2);
	{
		int ndp = le16(t->b + 10), ndp2 = len;

		/* move entry 1 to a second NDP */
		put32(t->b + ndp2, 0x304D434E);
		put16(t->b + ndp2 + 4, 16);
		put16(t->b + ndp2 + 6, 0);
		put16(t->b + ndp2 + 8, le16(t->b + ndp + 12));
		put16(t->b + ndp2 + 10, le16(t->b + ndp + 14));
		put32(t->b + ndp2 + 12, 0);
		put32(t->b + ndp + 12, 0);
		put16(t->b + ndp + 6, (unsigned)ndp2);
		len += 16;
		put16(t->b + 8, (unsigned)len);
	}
	w->n = 0;
	CHECK(ncm_send(d, t->b, len, mps) == 0 && w->n == 2 &&
	      w->len[0] == 70 && w->len[1] == 90, "chained NDPs (%d)", w->n);
	/* exactly dwNtbOutMaxSize: no ZLP */
	dl[0] = mkframe(dg[0], OTHER, 1000, 7);
	dl[1] = mkframe(dg[1], OTHER, 1000, 8);
	len = ntb_build(t->b, 4, dg, dl, 2);
	put16(t->b + 8, 16384);
	w->n = 0;
	CHECK(d->ops->out(d, 2, t->b, 16384) == 0 && w->n == 2, "max NTB");
	CHECK(d->ops->out(d, 2, t->b, 0) == 0, "optional ZLP after max");
	CHECK(d->violations == v0, "no violations in valid NTBs (%lu)",
	      d->violations - v0);

	/* malformed NTBs */
	dl[0] = mkframe(dg[0], OTHER, 60, 9);
	dl[1] = mkframe(dg[1], OTHER, 61, 10);
	dl[2] = mkframe(dg[2], OTHER, 62, 11);
	{
		static const char *what[] = {
			"bad NTH signature", "NTB32 signature", "wHeaderLength",
			"wBlockLength > transfer", "wNdpIndex misaligned",
			"wNdpIndex 0", "NDP signature", "NDP NCM1",
			"NDP wLength 12", "NDP out of bounds", "no terminator",
			"lone ZLP", "NTB too short",
		};
		int k;

		for (k = 0; k < (int)(sizeof what / sizeof what[0]); k++) {
			int ndp;

			len = ntb_build(t->b, 5, dg, dl, 3);
			ndp = le16(t->b + 10);
			switch (k) {
			case 0: t->b[0] = 'X'; break;
			case 1: put32(t->b, 0x686D636E); break;
			case 2: put16(t->b + 4, 16); break;
			case 3: put16(t->b + 8, (unsigned)len + 4); break;
			case 4: put16(t->b + 10, (unsigned)ndp + 2); break;
			case 5: put16(t->b + 10, 0); break;
			case 6: t->b[ndp + 3] = 'X'; break;
			case 7: t->b[ndp + 3] = '1'; break;
			case 8: put16(t->b + ndp + 4, 12); break;
			case 9: put16(t->b + 10, (unsigned)len); break;
			case 10: put32(t->b + ndp + 20, 0x003C000C);
				break;
			}
			w->n = 0;
			v0 = d->violations;
			if (k == 11)
				d->ops->out(d, 2, t->b, 0);
			else if (k == 12)
				d->ops->out(d, 2, t->b, 8);
			else
				ncm_send(d, t->b, len, mps);
			CHECK(d->violations == v0 + 1, "%s counted (%lu)",
			      what[k], d->violations - v0);
			CHECK(w->n == (k == 10 ? 4 : 0), "%s: %d sent",
			      what[k], w->n);
		}
	}
	/* datagram out of bounds: skipped, others delivered */
	len = ntb_build(t->b, 6, dg, dl, 3);
	put16(t->b + le16(t->b + 10) + 12, (unsigned)len);	/* dg 1 index */
	w->n = 0;
	v0 = d->violations;
	CHECK(ncm_send(d, t->b, len, mps) == 0 && w->n == 2 &&
	      w->len[0] == 60 && w->len[1] == 62 && d->violations == v0 + 1,
	      "datagram out of bounds");
	/* misaligned datagram: counted, still delivered */
	dl[0] = mkframe(dg[0], OTHER, 58, 9);
	len = ntb_build(t->b, 7, dg, dl, 1);
	{
		int ndp = le16(t->b + 10);

		memmove(t->b + 14, t->b + 12, 58);
		put16(t->b + ndp + 8, 14);
	}
	w->n = 0;
	v0 = d->violations;
	CHECK(ncm_send(d, t->b, len, mps) == 0 && w->n == 1 &&
	      !memcmp(w->f[0], dg[0], 58) && d->violations == v0 + 1,
	      "misaligned datagram");
	/* runt datagram, too many datagrams */
	dl[0] = 10;
	for (i = 1; i < 34; i++)
		dl[i] = mkframe(dg[i], OTHER, 60, i);
	len = ntb_build(t->b, 8, dg, dl, 34);
	w->n = 0;
	v0 = d->violations;
	ncm_send(d, t->b, len, mps);
	CHECK(w->n == 32 && d->violations == v0 + 2, "runt + >32 datagrams "
	      "(%d sent, %lu)", w->n, d->violations - v0);
	/* oversize NTB */
	memset(b, 0, sizeof b);
	v0 = d->violations;
	d->ops->out(d, 2, b, 16384 - 64);
	d->ops->out(d, 2, b, 128);
	CHECK(d->ops->out(d, 2, b, 10) == 0 && d->violations == v0 + 1,
	      "oversize NTB");

	/* IN: aggregation */
	CHECK(d->ops->in(d, 2, b, 4096) == MODEL_USBDEV_NAK, "nak empty");
	CHECK(d->ops->ctl(d, "rx_hold") == 0, "hold");
	dl[0] = mkframe(dg[0], MAC, 60, 20);
	dl[1] = mkframe(dg[1], BCAST, 333, 21);
	dl[2] = mkframe(dg[2], MAC, 1514, 22);
	dl[3] = mkframe(dg[3], MAC, 1514, 23);
	dl[4] = mkframe(dg[4], MAC, 1514, 24);
	for (i = 0; i < 5; i++)
		CHECK(d->ops->wire_rx(d, dg[i], dl[i]) == 0, "rx %d", i);
	CHECK(d->ops->in(d, 2, b, 4096) == MODEL_USBDEV_NAK, "held");
	d->ops->ctl(d, "rx_release");
	v0 = d->violations;
	n = d->ops->in(d, 2, b, 16384);	/* input size 4096: 4 fit */
	CHECK(n > 0 && n <= 4096, "ntb len %d", n);
	CHECK(ntb_parse(b, n, rdg, rdl, 40) == 4 && rdl[0] == 60 &&
	      rdl[1] == 333 && rdl[2] == 1514 && rdl[3] == 1514 &&
	      !memcmp(rdg[0], dg[0], 60) && !memcmp(rdg[1], dg[1], 333) &&
	      !memcmp(rdg[2], dg[2], 1514) && !memcmp(rdg[3], dg[3], 1514),
	      "aggregated NTB");
	CHECK(le16(b + 6) == 0, "first wSequence 0");
	n = d->ops->in(d, 2, b, 4096);
	CHECK(ntb_parse(b, n, rdg, rdl, 40) == 1 && rdl[0] == 1514 &&
	      !memcmp(rdg[0], dg[4], 1514) && le16(b + 6) == 1, "second NTB");
	CHECK(d->ops->in(d, 2, b, 4096) == MODEL_USBDEV_NAK, "nak after");
	/* the host's buffer limits the NTB too */
	for (i = 0; i < 3; i++)
		d->ops->wire_rx(d, dg[0], 60);
	n = d->ops->in(d, 2, b, 128);	/* 12 + 60 + pad, 64 > room for 2 */
	CHECK(ntb_parse(b, n, rdg, rdl, 40) == 1 && n <= 128, "max 128: %d", n);
	n = d->ops->in(d, 2, b, 4096);
	CHECK(ntb_parse(b, n, rdg, rdl, 40) == 2, "rest");
	/* a buffer too small for one frame: NTB handed out in MPS pieces */
	d->ops->wire_rx(d, dg[2], 1514);
	len = 0;
	while ((n = d->ops->in(d, 2, b + len, 512)) == 512)
		len += 512;
	CHECK(n > 0, "tail %d", n);
	len += n;
	CHECK(ntb_parse(b, len, rdg, rdl, 40) == 1 && rdl[0] == 1514,
	      "pieced NTB %d", len);
	CHECK(d->violations == v0, "no IN violations");
	/* full queue in one NTB at the default size after a reset of the size */
	put32(p4, 16384);
	CHECK(ctrl(d, 0x21, 0x86, 0, 0, 4, p4) == 0, "size 16384 in alt 1");
	d->ops->ctl(d, "rx_hold");
	for (i = 0; i < 10; i++) {
		dl[i] = mkframe(dg[i], MAC, 1000 + i, 30 + i);
		d->ops->wire_rx(d, dg[i], dl[i]);
	}
	d->ops->ctl(d, "rx_release");
	n = d->ops->in(d, 2, b, 16384);
	CHECK(ntb_parse(b, n, rdg, rdl, 40) == 10 && rdl[9] == 1009 &&
	      !memcmp(rdg[9], dg[9], 1009), "10 in one NTB");

	/* filter: multicast list in NCM */
	mkframe(b, MC1, 60, 40);
	CHECK(d->ops->wire_rx(d, b, 60) == -1, "mc filtered (filter 0x0C)");

	/* alt 0 resets NTB input size, format, filter */
	CHECK(ctrl(d, 0x01, 11, 0, 1, 0, NULL) == 0, "alt 0");
	CHECK(ctrl(d, 0xA1, 0x85, 0, 0, 4, NULL) == 4 && le32(cbuf) == 16384,
	      "input size reset");
	put32(p4, 2048);
	CHECK(ctrl(d, 0x21, 0x86, 0, 0, 4, p4) == 0, "size 2048");
	set_alt1(d);
	CHECK(d->ops->wire_rx(d, b, 60) == 0, "default filter passes mc");
	n = d->ops->in(d, 2, b, 16384);
	CHECK(ntb_parse(b, n, rdg, rdl, 40) == 1 && rdl[0] == 60, "mc NTB");
	dl[0] = mkframe(dg[0], MAC, 1200, 41);
	dl[1] = mkframe(dg[1], MAC, 1201, 42);
	d->ops->wire_rx(d, dg[0], dl[0]);
	d->ops->wire_rx(d, dg[1], dl[1]);
	n = d->ops->in(d, 2, b, 16384);
	CHECK(n <= 2048 && ntb_parse(b, n, rdg, rdl, 40) == 1 &&
	      rdl[0] == dl[0], "2048 limit");
	n = d->ops->in(d, 2, b, 16384);
	CHECK(ntb_parse(b, n, rdg, rdl, 40) == 1 && rdl[0] == dl[1], "next");
	CHECK(d->ops->in(d, 2, b, 16384) == MODEL_USBDEV_NAK, "empty");

	/* link changes */
	d->ops->set_link(d, 0);
	CHECK(expect_link_notifs(d, 0), "ncm link down");
	CHECK(d->ops->wire_rx(d, dg[0], dl[0]) == -1, "rx off when down");
	d->ops->set_link(d, 1);
	CHECK(expect_link_notifs(d, 1), "ncm link up");

	/* stall injection on NCM */
	d->ops->ctl(d, "stall_out");
	CHECK(d->ops->out(d, 2, t->b, 10) == MODEL_USBDEV_STALL, "ncm out halt");
	CHECK(ctrl(d, 0x02, 1, 0, 0x02, 0, NULL) == 0, "ncm clear");
	dl[0] = mkframe(dg[0], OTHER, 60, 50);
	len = ntb_build(t->b, 9, dg, dl, 1);
	w->n = 0;
	CHECK(ncm_send(d, t->b, len, mps) == 0 && w->n == 1, "ncm out again");

	/* reset back to unconfigured */
	d->ops->reset(d);
	CHECK(ctrl(d, 0xA1, 0x80, 0, 0, 28, NULL) == MODEL_USBDEV_STALL,
	      "class request after reset");
	d->ops->destroy(d);
	e2->ops->destroy(e2);
	free(w);
	free(t);
}

int main(void)
{
	test_ecm();
	test_ncm();
	printf("[cdc-selftest] %s %d/%d\n", fails ? "FAIL" : "PASS", checks,
	       fails);
	return fails ? 1 : 0;
}
