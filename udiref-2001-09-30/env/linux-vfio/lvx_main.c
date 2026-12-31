/*
 * env/linux-vfio/lvx_main.c -- udi-lvx: one Linux process running a UDI
 * driver stack for PCI functions it owns through vfio-pci (or a mock).
 * C99/POSIX.
 *
 *   udi-lvx --vfio 0000:00:03.0 [--noiommu] --tap udi0
 *       the real thing: the device's NIC appears as TAP interface udi0.
 *   udi-lvx --mock tulip|ne2k --frames N
 *       self-test: N frames each way between the driver and the model's
 *       wire, contents compared; exit 0 only if all arrived intact and
 *       the device never saw a bad bus address, DMA without bus master
 *       or an undecoded access, and heap/DMA use did not grow.
 *   udi-lvx --mock tulip|ne2k --tap udi0 --responder 10.9.9.2
 *       the mock with a TAP: the model's far end answers ARP and ping
 *       for 10.9.9.2, so `ping 10.9.9.2' over udi0 crosses the whole
 *       stack (TAP -> mapper -> driver -> device model -> responder and
 *       back).
 *   udi-lvx --vfio 0000:09:00.0 --loopback N
 *       self-test on silicon with a driver built for MAC loopback (e.g.
 *       udi_rtl8168 -DRT_LOOPBACK=1): N frames to the NIC's own address
 *       go out through the driver and must come back byte-identical; no
 *       cable, no TAP.
 *   --seconds S   stop after S seconds (TAP modes; default: until SIGINT)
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
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "lvx_glue.h"
#include "lvx_nic.h"

static const char *opt_vfio, *opt_mock, *opt_tap;
static int opt_noiommu;
static long opt_frames = -1, opt_seconds = -1, opt_loopback = -1;
static uint32_t opt_resp;

static void
usage(void)
{
	fprintf(stderr,
		"usage: udi-lvx (--vfio DDDD:BB:DD.F [--noiommu] | --mock tulip|ne2k|rtl8168)\n"
		"               [--tap NAME [--responder IP] [--seconds S]] [--frames N]\n"
		"               [--loopback N]\n");
	exit(2);
}

/* Pump until cond() or timeout; 1 if cond() became true. */
static int
pump_until(int (*cond)(void), long ms)
{
	unsigned long t0 = lvx_host_now_ms();

	while (!cond()) {
		if (lvx_stop || (long)(lvx_host_now_ms() - t0) > ms)
			return 0;
		lvx_pump(10);
		lvx_tap_pump();
	}
	return 1;
}

static int
nic_up(void)
{
	return lvx_nic_link() == 1;
}

static int
rx_ready(void)
{
	return lvx_nic_rx_pending() > 0;
}

static uint8_t wire_buf[2048];
static int wire_len;

static int
wire_ready(void)
{
	if (wire_len <= 0)
		wire_len = lvx_mock_wire_get(wire_buf, sizeof wire_buf);
	return wire_len > 0;
}

static void
make_frame(uint8_t *f, uint32_t len, const uint8_t *dst, const uint8_t *src,
	   long seq)
{
	uint32_t i;

	memcpy(f, dst, 6);
	memcpy(f + 6, src, 6);
	f[12] = 0x88;		/* local experimental ethertype */
	f[13] = 0xb5;
	for (i = 14; i < len; i++)
		f[i] = (uint8_t)(seq * 7 + i);
	f[14] = (uint8_t)seq;
	f[15] = (uint8_t)(seq >> 8);
}

/* One frame each way, compared; 0 if both arrived intact. */
static int
one_frame(long i, uint32_t len, const uint8_t *mac)
{
	static const uint8_t peer[6] = { 0x02, 0, 0, 0, 0, 0x99 };
	static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	uint8_t f[1514], got[2048];
	long r;
	int rc, bad = 0;

	/* wire -> driver -> mapper */
	make_frame(f, len, (i & 3) == 3 ? bcast : mac, peer, i);
	if (lvx_mock_inject(f, len) != 0 || !pump_until(rx_ready, 2000)) {
		fprintf(stderr, "frames: rx %ld (len %u) never arrived\n", i,
			len);
		bad |= 1;
	} else if ((r = lvx_nic_rx(got, sizeof got)) < (long)len ||
		   memcmp(got, f, len) != 0) {
		fprintf(stderr, "frames: rx %ld: %ld bytes, want %u%s\n", i, r,
			len, r >= (long)len ? ", data differs" : "");
		bad |= 1;
	}
	/* mapper -> driver -> wire */
	make_frame(f, len, peer, mac, i + 100000);
	while ((rc = lvx_nic_tx(f, len)) == LVX_NIC_BUSY && !lvx_stop)
		lvx_pump(10);
	wire_len = 0;
	if (rc != 0 || !pump_until(wire_ready, 2000)) {
		fprintf(stderr, "frames: tx %ld (len %u) rc %d, not on the "
			"wire\n", i, len, rc);
		bad |= 2;
	} else if (wire_len < (int)len || memcmp(wire_buf, f, len) != 0) {
		fprintf(stderr, "frames: tx %ld: %d bytes on the wire, want "
			"%u\n", i, wire_len, len);
		bad |= 2;
	}
	return bad;
}

static void
settle(void)
{
	int i;

	/* device "time" passes in the idle hook of every wait */
	for (i = 0; i < 4; i++)
		lvx_pump(0);
}

/*
 * --frames N on the mock: N frames each way, every length from 60 to
 * 1514 in turn, all compared.
 *
 * Then the leak check: 256 frames of one length to warm up, then
 * 2 x LVX_LEAK_FRAMES (default 2048) more, sampling heap and DMA use
 * after every frame.  Use is not
 * constant -- the driver's Tx and Rx rings hold a varying number of
 * buffers depending on where in each ring the frame lands, a pattern that
 * repeats every lcm(ring sizes) frames (1408 for shrkudi) -- but a
 * half that spans the whole pattern has the same peak and trough as the
 * other.  Any steady leak raises the second half's.
 *
 * With a polled ISR (no interrupt) the trough is not deterministic:
 * whether a 1 ms poll lands on the moment of lowest ring occupancy is
 * timing, so the trough moves by one Rx buffer between runs (issue #5).
 * A steady leak raises the peak too, so polled runs compare peaks only.
 */
static int
run_frames(long n)
{
	uint8_t mac[6];
	unsigned long hi[2][2], lo[2][2], v[2], irq[4];
	long i, rx_ok = 0, tx_ok = 0, b, half;
	const char *e = getenv("LVX_LEAK_FRAMES");
	int h, k, bad = 0;

	if (lvx_nic_mac(mac) != 0)
		return 1;
	for (i = 0; i < n && !lvx_stop; i++) {
		b = one_frame(i, 60 + (uint32_t)((i * 97) % (1514 - 60 + 1)),
			      mac);
		rx_ok += !(b & 1);
		tx_ok += !(b & 2);
	}
	printf("frames: rx %ld/%ld ok, tx %ld/%ld ok\n", rx_ok, n, tx_ok, n);
	if (rx_ok != n || tx_ok != n)
		bad = 1;
	half = e != NULL ? atol(e) : 2048;
	if (n == 0 || half <= 0)
		return bad;
	/* warm-up: every pool, ring and CB buffer reaches its working size */
	for (i = 0; i < 256 && !lvx_stop; i++)
		if (one_frame(n + i, 1000, mac) != 0)
			bad = 1;
	n += 256;
	for (h = 0; h < 2 && !lvx_stop; h++) {
		for (k = 0; k < 2; k++) {
			hi[h][k] = 0;
			lo[h][k] = ~0UL;
		}
		for (i = 0; i < half && !lvx_stop; i++) {
			if (one_frame(n + h * half + i, 1000, mac) != 0)
				bad = 1;
			settle();
			v[0] = lvx_heap_live();
			v[1] = lvx_dma_live_bytes();
			for (k = 0; k < 2; k++) {
				if (v[k] > hi[h][k])
					hi[h][k] = v[k];
				if (v[k] < lo[h][k])
					lo[h][k] = v[k];
			}
		}
	}
	if (lvx_stop)
		return 1;
	printf("frames: leak check, 2 x %ld frames: heap %lu..%lu then "
	       "%lu..%lu, DMA %lu..%lu then %lu..%lu\n", half, lo[0][0],
	       hi[0][0], lo[1][0], hi[1][0], lo[0][1], hi[0][1], lo[1][1],
	       hi[1][1]);
	lvx_irq_stats(irq);
	if (irq[3] != 0)
		printf("frames: polled ISR: comparing peaks only\n");
	if (hi[1][0] > hi[0][0] || hi[1][1] > hi[0][1] ||
	    (irq[3] == 0 && (lo[1][0] > lo[0][0] || lo[1][1] > lo[0][1]))) {
		fprintf(stderr, "frames: memory use grew\n");
		bad = 1;
	}
	return bad;
}

/*
 * --loopback N: N frames (lengths 60..1514) addressed to the NIC itself,
 * each sent and waited for in turn; a MAC-loopback driver build hands
 * every one back as received.  Heap and DMA use are compared between the
 * first and the second half.
 */
static int
run_loopback(long n)
{
	static const uint8_t src[6] = { 0x02, 0, 0, 0, 0, 0x98 };
	uint8_t mac[6], f[1514], got[2048];
	unsigned long heap[2] = { 0, 0 }, dma[2] = { 0, 0 };
	long i, ok = 0, r, slow = 0;
	unsigned long t0, dt, worst = 0, start = lvx_host_now_ms();
	uint32_t len;
	int rc;
	/* LVX_LOOP_LEN=L: every frame L bytes (default: 60..1514 in turn) */
	long fixed = getenv("LVX_LOOP_LEN") ? atol(getenv("LVX_LOOP_LEN")) : 0;

	if (fixed > 1514)
		fixed = 1514;
	if (lvx_nic_mac(mac) != 0)
		return 1;
	for (i = 0; i < n && !lvx_stop; i++) {
		len = fixed > 0 ? (uint32_t)fixed :
		      60 + (uint32_t)((i * 97) % (1514 - 60 + 1));
		make_frame(f, len, mac, src, i);
		t0 = lvx_host_now_ms();
		while ((rc = lvx_nic_tx(f, len)) == LVX_NIC_BUSY && !lvx_stop)
			lvx_pump(10);
		if (rc != 0 || !pump_until(rx_ready, 2000)) {
			if (i - ok < 5)
				fprintf(stderr, "loopback: frame %ld (len %u) "
					"rc %d, did not come back\n", i, len,
					rc);
			continue;
		}
		/* a frame that takes a timer tick to come back was not
		 * signalled: a lost interrupt the safety net covered */
		dt = lvx_host_now_ms() - t0;
		if (dt > worst)
			worst = dt;
		if (dt > 100 && slow++ < 5)
			fprintf(stderr, "loopback: frame %ld took %lu ms\n", i,
				dt);
		r = lvx_nic_rx(got, sizeof got);
		if (r != (long)len || memcmp(got, f, len) != 0) {
			if (i - ok < 5)
				fprintf(stderr, "loopback: frame %ld: %ld bytes, "
					"want %u%s\n", i, r, len, r == (long)len ?
					", data differs" : "");
			continue;
		}
		ok++;
		if (i == n / 2 - 1 || i == n - 1) {
			settle();
			heap[i == n - 1] = lvx_heap_live();
			dma[i == n - 1] = lvx_dma_live_bytes();
		}
	}
	printf("loopback: %ld/%ld frames back byte-identical; heap %lu then "
	       "%lu, DMA %lu then %lu\n", ok, n, heap[0], heap[1], dma[0],
	       dma[1]);
	printf("loopback: %lu ms in all, worst frame %lu ms, %ld over 100 ms "
	       "(allowed: %ld)\n", lvx_host_now_ms() - start, worst, slow,
	       n / 100);
	return ok != n || dma[1] > dma[0] || slow > n / 100;
}

static void
report(void)
{
	unsigned long irq[4], nic[5], m[8], tap[4];

	lvx_irq_stats(irq);
	lvx_nic_stats(nic);
	lvx_tap_stats(tap);
	printf("irq: fired %lu, unmasked %lu, unclaimed %lu, polled %lu\n",
	       irq[0], irq[1], irq[2], irq[3]);
	printf("nic: tx queued %lu, tx busy %lu, rx delivered %lu, rx errors "
	       "%lu, rx truncated %lu\n", nic[0], nic[1], nic[2], nic[3],
	       nic[4]);
	if (opt_tap != NULL)
		printf("tap: to nic %lu, to tap %lu, dropped %lu/%lu\n",
		       tap[0], tap[1], tap[2], tap[3]);
	printf("dma: pool %lu bytes, live %lu bytes; heap live %lu bytes\n",
	       lvx_dma_pool_bytes(), lvx_dma_live_bytes(), lvx_heap_live());
	if (opt_mock != NULL) {
		lvx_mock_stats(m);
		printf("mock: bad bus %lu, DMA w/o master %lu, undecoded %lu, "
		       "irq raised %lu, unmasks %lu (redelivered %lu), "
		       "replies %lu, wire drops %lu\n", m[0], m[1], m[2], m[3],
		       m[4], m[5], m[6], m[7]);
	}
}

int
main(int argc, char **argv)
{
	unsigned long t0;
	unsigned int bdf = 0;
	void *dev;
	int i, rc = 0;
	const lvx_backend_t *be;

	setvbuf(stdout, NULL, _IOLBF, 0);
	for (i = 1; i < argc; i++) {
		const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : NULL;

		if (strcmp(a, "--noiommu") == 0) {
			opt_noiommu = 1;
			continue;
		}
		if (v == NULL)
			usage();
		i++;
		if (strcmp(a, "--vfio") == 0)
			opt_vfio = v;
		else if (strcmp(a, "--mock") == 0)
			opt_mock = v;
		else if (strcmp(a, "--tap") == 0)
			opt_tap = v;
		else if (strcmp(a, "--frames") == 0)
			opt_frames = atol(v);
		else if (strcmp(a, "--loopback") == 0)
			opt_loopback = atol(v);
		else if (strcmp(a, "--seconds") == 0)
			opt_seconds = atol(v);
		else if (strcmp(a, "--responder") == 0) {
			struct in_addr in;

			if (inet_pton(AF_INET, v, &in) != 1)
				usage();
			opt_resp = in.s_addr;
		} else
			usage();
	}
	if ((opt_vfio == NULL) == (opt_mock == NULL) ||
	    (opt_frames >= 0 && opt_mock == NULL))
		usage();
	if (lvx_loop_init() < 0) {
		perror("linux-vfio: loop");
		return 1;
	}
	if (opt_mock != NULL) {
		if (strcmp(opt_mock, "tulip") == 0)
			dev = lvx_mock_open(LVX_MOCK_TULIP);
		else if (strcmp(opt_mock, "ne2k") == 0)
			dev = lvx_mock_open(LVX_MOCK_NE2K);
		else if (strcmp(opt_mock, "rtl8168") == 0)
			dev = lvx_mock_open(LVX_MOCK_RTL8168);
		else
			usage();
		be = &lvx_mock_backend;
		lvx_dma_backend(&lvx_mock_dma);
		bdf = 3 << 3;			/* 00:03.0 */
		if (opt_resp != 0)
			lvx_mock_responder(opt_resp);
	} else {
		if (lvx_vfio_init(opt_noiommu) < 0 ||
		    (dev = lvx_vfio_open(opt_vfio, &bdf)) == NULL)
			return 1;
		be = &lvx_vfio_backend;
		lvx_dma_backend(&lvx_vfio_dma);
	}
	if (lvx_dev_add(be, dev, bdf) < 0)
		return 1;
	if (lvx_env_start(lvx_modules, lvx_nmodules) != 0) {
		rc = 1;
		goto out;
	}
	if (!pump_until(nic_up, 10000)) {
		fprintf(stderr, "linux-vfio: the NIC did not come up (link %d)\n",
			lvx_nic_link());
		rc = 1;
		goto out;
	}
	{
		uint8_t mac[6];

		lvx_nic_mac(mac);
		printf("nic: up, MAC %02x:%02x:%02x:%02x:%02x:%02x\n", mac[0],
		       mac[1], mac[2], mac[3], mac[4], mac[5]);
		if (opt_tap != NULL && lvx_tap_open(opt_tap, mac) < 0) {
			rc = 1;
			goto out;
		}
	}
	if (opt_frames >= 0)
		rc = run_frames(opt_frames);
	if (opt_loopback >= 0 && rc == 0)
		rc = run_loopback(opt_loopback);
	if (opt_tap != NULL) {
		t0 = lvx_host_now_ms();
		printf("linux-vfio: running%s\n", opt_seconds >= 0 ? "" :
		       " until SIGINT");
		while (!lvx_stop && (opt_seconds < 0 ||
		       (long)(lvx_host_now_ms() - t0) < opt_seconds * 1000)) {
			lvx_pump(100);
			lvx_tap_pump();
		}
	}
	if (opt_mock != NULL) {
		unsigned long m[8];

		lvx_mock_stats(m);
		if (m[0] || m[1] || m[2]) {
			fprintf(stderr, "mock: device saw bad bus addresses, "
				"DMA without bus master or undecoded access\n");
			rc = 1;
		}
	}
out:
	report();
	if (opt_vfio != NULL)
		lvx_vfio_close_all();
	else
		lvx_env_quiesce();
	printf("udi-lvx: exit %d\n", rc);
	return rc;
}
