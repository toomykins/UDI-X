/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Checks for any NIC driver, with "client net" above it and a link of QEMU's
 * -netdev socket below its device. All frames have a local experimental
 * Ethernet type and contents that depend on their number.
 *
 * Faults: changed-frame-out and changed-frame-in change one bit on the wire.
 */
#ifndef QT_CHECK_NIC_H
#define QT_CHECK_NIC_H
#include <string.h>
#include "qtest.h"
#include "mk_nic.h"

#define NIC_MAX	1514u

/* What a QEMU model does otherwise than hardware. State why in the test. */
#define NIC_PADS_TO_64	1	/* a short frame is received as 64 bytes */
#define NIC_NO_FILTER	2	/* frames for any station are received */

static const uint8_t nic_peer[6] = { 0x52, 0x54, 0x00, 0xaa, 0xbb, 0xcc };

static inline void nic_frame(uint8_t *f, const uint8_t *to, const uint8_t *from, unsigned size, unsigned number)
{
	qt_pattern(f, size, number);
	memcpy(f, to, 6);
	memcpy(f + 6, from, 6);
	f[12] = 0x88;
	f[13] = 0xb5;
}

/* The link is up and the driver took the address of the device. */
static inline bool nic_ready(const uint8_t *mac)
{
	uint8_t got[6] = { 0 };

	return qt_check(QT_WAIT(mk_nic_count() > 0 && mk_nic_link(0) == 1, 20000), "the link is up") &&
	       qt_check(!mk_nic_mac(0, got) && !memcmp(got, mac, 6), "address %02x:%02x:%02x:%02x:%02x:%02x", got[0],
			got[1], got[2], got[3], got[4], got[5]);
}

static inline int nic_take(uint8_t *frame, unsigned size, unsigned ms)
{
	int n = 0;

	QT_WAIT((n = mk_nic_rx(0, frame, size)) != 0, ms);
	return n;
}

/* A frame out. A short one may arrive padded with zeroes to 60 bytes. */
static inline bool nic_out(const char *link, const uint8_t *mac, unsigned size, unsigned number)
{
	uint8_t f[NIC_MAX], got[2048];
	size_t n;
	int r = -1;

	nic_frame(f, nic_peer, mac, size, number);
	QT_WAIT((r = mk_nic_tx(0, f, size)) != -1, 1000);
	n = r ? 0 : qt_receive_frame(link, got, sizeof got, 1000);
	if (n && qt_fault("changed-frame-out"))
		got[size - 1] ^= 1;
	while (n > size && n <= 60 && !got[n - 1])
		n--;
	return n == size && !memcmp(got, f, size);
}

static inline void nic_send(const char *link, const uint8_t *to, unsigned size, unsigned number)
{
	uint8_t f[NIC_MAX];

	nic_frame(f, to, nic_peer, size, number);
	if (qt_fault("changed-frame-in"))
		f[size - 1] ^= 1;
	qt_send_frame(link, f, size);
}

/* The next frame that the driver delivers is this one. */
static inline bool nic_in(const uint8_t *to, unsigned size, unsigned number, unsigned quirks)
{
	uint8_t f[NIC_MAX], got[2048] = { 0 };
	int n = nic_take(got, sizeof got, 1000);

	nic_frame(f, to, nic_peer, size, number);
	if (quirks & NIC_PADS_TO_64 && size < 64 && n == 64)
		n = (int)size;
	if (n == (int)size && !memcmp(got, f, size))
		return true;
	qt_log("frame %u of %u bytes: got %d bytes, %02x%02x", number, size, n, got[14], got[15]);
	return false;
}

/* Every interesting length each way, then bursts that go round the rings. */
static inline void nic_exchange(const char *link, const uint8_t *mac, unsigned quirks)
{
	static const unsigned sizes[] = { 60, 61, 62, 63, 64, 65, 127, 128, 129, 255, 256, 511, 512, 513, 1023, 1024,
					  1025, 1499, 1500, 1501, 1512, 1513, NIC_MAX };
	static const uint8_t all[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
	uint8_t other[6];
	unsigned i, k, good = 0;
	const unsigned n = sizeof sizes / sizeof *sizes;

	for (i = 0; i < n; i++)
		good += nic_out(link, mac, sizes[i], i);
	qt_check(good == n, "%u of %u frames of 60 to 1514 bytes sent", good, n);
	qt_check(nic_out(link, mac, 14, 50) && nic_out(link, mac, 59, 51), "shorter ones, too");
	for (i = good = 0; i < n; i++) {
		nic_send(link, mac, sizes[i], 100 + i);
		good += nic_in(mac, sizes[i], 100 + i, quirks);
	}
	qt_check(good == n, "%u of %u frames received", good, n);
	nic_send(link, all, 60, 200);
	qt_check(nic_in(all, 60, 200, quirks), "a broadcast received");
	if (!(quirks & NIC_NO_FILTER)) {
		memcpy(other, mac, 6);
		other[5] ^= 1;
		nic_send(link, other, 60, 201);
		nic_send(link, mac, 60, 202);
		qt_check(nic_in(mac, 60, 202, quirks), "a frame for another station is not");
	}

	for (k = good = 0; k < 100; k++) {
		for (i = 0; i < 4; i++)
			nic_send(link, mac, 60 + (k * 37 + i) % 1455, 1000 + k * 4 + i);
		for (i = 0; i < 4; i++) {
			good += nic_in(mac, 60 + (k * 37 + i) % 1455, 1000 + k * 4 + i, quirks);
			good += nic_out(link, mac, 60 + (k * 41 + i) % 1455, 2000 + k * 4 + i);
		}
	}
	qt_check(good == 800, "%u of 800 frames in bursts both ways", good);
}

/* More frames than there is room for, which nobody takes. The driver may lose
 * some, but it delivers the others whole and in order, and recovers. */
static inline void nic_flood(const char *link, const uint8_t *mac, unsigned quirks)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned i, next = 0, intact = 0, taken = 0;
	int n;

	for (i = 0; i < 600; i++)
		nic_send(link, mac, 1000, 5000 + i);
	qt_run(20000);
	while ((n = nic_take(got, sizeof got, 50)) > 0) {
		taken++;
		for (; next < 600; next++) {
			nic_frame(f, mac, nic_peer, 1000, 5000 + next);
			if (n == 1000 && !memcmp(f, got, 1000))
				break;
		}
		intact += next++ < 600;
	}
	qt_check(taken && intact == taken, "%u of 600 frames survive a flood, %u whole and in order", taken, intact);
	nic_send(link, mac, 500, 6000);
	qt_check(nic_in(mac, 500, 6000, quirks) && nic_out(link, mac, 500, 6001), "the next frames pass");
}

/* Unbind while frames wait in both directions. */
static inline void nic_unbind(const char *driver, const char *link, const uint8_t *mac)
{
	uint8_t f[NIC_MAX];
	unsigned i, queued = 0;

	for (i = 0; i < 10; i++)
		nic_send(link, mac, 1000, 7000 + i);
	nic_frame(f, nic_peer, mac, NIC_MAX, 7100);
	while (queued < 1000 && !mk_nic_tx(0, f, NIC_MAX))
		queued++;
	qt_check(queued > 1, "%u frames wait to be sent", queued);
	qt_unbind(driver);
}
#endif
