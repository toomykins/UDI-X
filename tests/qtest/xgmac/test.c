/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_xgmac against the two XGMACs of QEMU's highbank and midway boards, with
 * the test at the other end of each wire.
 */
#include <stdio.h>
#include <udi.h>
#define UDI_PHYSIO_VERSION 0x101
#define UDI_NIC_VERSION 0x101
#include <udi_physio.h>
#include <udi_nic.h>
#include "boards/highbank.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "xgmac_hw.h"

#define CUR_TX	0xf48		/* the model's place in the transmit ring */
#define RING	64		/* descriptors of the driver, each way */

/* Main, wake-up and statistics interrupt. The driver takes the first. */
static const struct qt_device eth0 = {
	.name = "eth0", .compatible = { "calxeda,hb-xgmac" },
	.regs = { { .base = HIGHBANK_ETH0, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(77), QT_LINE(78), QT_LINE(79) },
};
static const struct qt_device eth1 = {
	.name = "eth1", .compatible = { "calxeda,hb-xgmac" },
	.regs = { { .base = HIGHBANK_ETH1, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(80), QT_LINE(81), QT_LINE(82) },
};

/* An interrupt line that eth0 shares with a device that the test plays. */
static bool other_device;
static bool shared_line(void)
{
	return other_device ||
	       qt_read(HIGHBANK_ETH0 + XG_STATUS, 4, QT_LITTLE) & qt_read(HIGHBANK_ETH0 + XG_INTR_ENA, 4, QT_LITTLE);
}
static const struct qt_device shared_eth0 = {
	.name = "eth0", .compatible = { "calxeda,hb-xgmac" },
	.regs = { { .base = HIGHBANK_ETH0, .size = 0x1000, .widths = 4 } }, .irqs = { QT_ASSERTED(shared_line) },
};
/* The case "refused" changes its size. */
static struct qt_device changing_eth0 = {
	.name = "eth0", .compatible = { "calxeda,hb-xgmac" },
	.regs = { { .base = HIGHBANK_ETH0, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(77) },
};

/* ---- helpers ------------------------------------------------------------- */

static uint32_t reg(const struct qt_device *d, unsigned offset)
{
	return (uint32_t)qt_read(d->regs[0].base + offset, 4, QT_LITTLE);
}

static void set_reg(const struct qt_device *d, unsigned offset, uint32_t v)
{
	qt_write(d->regs[0].base + offset, 4, QT_LITTLE, v);
}

static const uint8_t *mac_of(unsigned n)
{
	static const uint8_t mac[2][6] = {
		{ 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 }, { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 }
	};
	return mac[n];
}

static udi_nic_info_cb_t info_of(int nic)
{
	udi_nic_info_cb_t i;

	memset(&i, 0, sizeof i);
	if (qt_nic_info(nic, &i, false) != UDI_OK)
		qt_fatal("no statistics from the driver");
	return i;
}

static bool start(const uint8_t *mac)
{
	return qt_check(qt_bound("xgmac") == 1, "the driver is bound") && nic_ready(mac);
}

static bool runs(const struct qt_device *d)
{
	return (reg(d, XG_CONTROL) & (XG_CONTROL_TX | XG_CONTROL_RX)) == (XG_CONTROL_TX | XG_CONTROL_RX) &&
	       (reg(d, XG_DMA_CONTROL) & (XG_DMA_TX | XG_DMA_RX)) == (XG_DMA_TX | XG_DMA_RX);
}

static bool is_off(const struct qt_device *d)
{
	return !(reg(d, XG_CONTROL) & (XG_CONTROL_TX | XG_CONTROL_RX)) && !reg(d, XG_DMA_CONTROL) && !reg(d, XG_INTR_ENA);
}

static void check_stopped(const struct qt_device *d, const uint8_t *mac)
{
	uint32_t high = (uint32_t)mac[5] << 8 | mac[4];
	uint32_t low = (uint32_t)mac[3] << 24 | mac[2] << 16 | mac[1] << 8 | mac[0];

	qt_check(is_off(d), "%s is off", d->name);
	qt_check(reg(d, XG_ADDR_HIGH) == high && reg(d, XG_ADDR_LOW) == low, "%s has its address back", d->name);
}

/* ---- each MAC with the common checks ------------------------------------- */

static void ethernet(void)
{
	const struct qt_device *d = qt_case->devices[0];
	unsigned n = d->name[3] - '0';
	const uint8_t *mac = mac_of(n);
	const char *wire = qt_case->links[n];
	unsigned long interrupts;
	udi_nic_info_cb_t i;
	uint8_t f[NIC_MAX + 4], got[2048];
	int len;

	if (!start(mac))
		return;
	i = info_of(0);
	qt_check(i.link_is_active && i.link_mbps == 10000 && i.is_full_duplex, "10 Gbit/s full duplex: %u, %u", i.link_mbps,
		 i.is_full_duplex);
	qt_check(runs(d) && !(reg(d, XG_CONTROL) & XG_CONTROL_SPEED), "the MAC runs at that speed");
	/* Without interrupts everything waits for the tick: too slow to go on. */
	interrupts = qt_interrupts(d->name);
	qt_check(nic_out(wire, mac, 100, 302), "a frame sent");
	if (!qt_check(QT_WAIT(qt_interrupts(d->name) > interrupts, 100), "with an interrupt"))
		return;
	interrupts = qt_interrupts(d->name);
	nic_exchange(wire, mac, 0);
	interrupts = qt_interrupts(d->name) - interrupts;
	/* one often tells of a frame each way */
	qt_check(interrupts > 425, "%lu interrupts", interrupts);

	/* The buffers have held longer frames, of which nothing may leak. */
	nic_frame(f, nic_peer, mac, 20, 301);
	mk_nic_tx(0, f, 20);
	memset(f + 20, 0, 40);
	len = (int)qt_receive_frame(wire, got, sizeof got, 1000);
	qt_check(len == 60 && !memcmp(f, got, 60), "20 bytes are padded with zeroes: %d", len);

	/* 1518 bytes with a VLAN tag, the longest that Ethernet has */
	nic_frame(f, mac, nic_peer, sizeof f, 300);
	f[12] = 0x81;
	f[13] = 0x00;
	qt_send_frame(wire, f, sizeof f);
	len = nic_take(got, sizeof got, 1000);
	qt_check(len == sizeof f && !memcmp(f, got, sizeof f), "a tagged frame of 1518 bytes received: %d", len);

	i = info_of(0);
	qt_check(i.tx_packets == 1 + 25 + 400 + 1 && i.rx_packets == 23 + 1 + 1 + 400 + 1 && !i.tx_errors && !i.rx_errors &&
		 !i.tx_discards, "the driver counts %u sent, %u received and no error", i.tx_packets, i.rx_packets);
	nic_flood(wire, mac, 0);
	nic_unbind("xgmac", wire, mac);
	check_stopped(d, mac);
	qt_check(!qt_interrupts(NULL) == qt_fault("no-interrupts"), "%lu interrupts in all", qt_interrupts(NULL));
}

/* Both at once: a frame leaves where it was sent and nowhere else. */
static void both(void)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned k, n, size, at[2] = { 9, 9 }, sent = 0, received = 0;

	if (!qt_check(qt_bound("xgmac") == 2, "two MACs are bound") ||
	    !qt_check(QT_WAIT(mk_nic_count() == 2 && mk_nic_link(0) == 1 && mk_nic_link(1) == 1, 20000), "two links are up"))
		return;
	for (n = 0; n < 2; n++)		/* the client numbers them as they come */
		for (k = 0; k < 2 && !mk_nic_mac((int)n, got); k++)
			if (!memcmp(got, mac_of(k), 6))
				at[k] = n;
	if (!qt_check(at[0] + at[1] == 1, "each has its own address"))
		return;
	for (k = 0; k < 200; k++) {
		size = 60 + k * 53 % 1455;
		for (n = 0; n < 2; n++) {
			nic_frame(f, nic_peer, mac_of(n), size, 2 * k + n);
			mk_nic_tx((int)at[n], f, size);
			nic_send(qt_case->links[n], mac_of(n), size, 5000 + 2 * k + n);
		}
		for (n = 0; n < 2; n++) {
			nic_frame(f, nic_peer, mac_of(n), size, 2 * k + n);
			sent += qt_receive_frame(qt_case->links[n], got, sizeof got, 1000) == size &&
				!memcmp(f, got, size);
			nic_frame(f, mac_of(n), nic_peer, size, 5000 + 2 * k + n);
			memset(got, 0, sizeof got);
			QT_WAIT(mk_nic_rx((int)at[n], got, sizeof got), 1000);
			received += !memcmp(f, got, size);
		}
	}
	qt_check(sent == 400 && received == 400, "%u and %u of 400 frames at the right place", sent, received);
	for (n = 0; n < 2; n++)
		qt_check(qt_interrupts(qt_case->devices[n]->name) >= 200 && !qt_available(qt_case->links[n]),
			 "%s: %lu interrupts, nothing more on its wire", qt_case->devices[n]->name,
			 qt_interrupts(qt_case->devices[n]->name));
	qt_unbind("xgmac");
	for (n = 0; n < 2; n++)
		check_stopped(qt_case->devices[n], mac_of(n));
}

/* ---- the client's requests ----------------------------------------------- */

static unsigned next_number = 20000;

/* Whether a frame to this address gets through, with a marker behind it. */
static bool passes(const uint8_t *to, const uint8_t *mac)
{
	uint8_t f[NIC_MAX], got[2048] = { 0 };
	unsigned number = next_number;

	next_number += 2;
	nic_send("wire0", to, 100, number);
	nic_send("wire0", mac, 100, number + 1);
	nic_frame(f, to, nic_peer, 100, number);
	if (nic_take(got, sizeof got, 1000) == 100 && !memcmp(f, got, 100))
		return nic_in(mac, 100, number + 1, 0);
	nic_frame(f, mac, nic_peer, 100, number + 1);
	if (memcmp(f, got, 100))
		qt_fatal("neither the frame nor the marker behind it arrived");
	return false;
}

/* The registers have exactly these groups in the hash. The model does not look
 * at them. The hash is calculated as Ethernet sends the bits: the CRC-32 with
 * the polynomial 04c11db7, of which the MAC inverts and takes the upper nine. */
static bool hashed(const struct qt_device *d, const uint8_t *groups, unsigned n)
{
	uint32_t want[16] = { 0 }, crc;
	unsigned i, k, bit, good = 0;

	for (i = 0; i < n; i++) {
		crc = 0xffffffff;
		for (k = 0; k < 48; k++) {
			bit = (groups[6 * i + k / 8] >> k % 8 & 1) ^ crc >> 31;
			crc = crc << 1 ^ (bit ? 0x04c11db7 : 0);
		}
		crc = ~crc >> 23;
		want[crc / 32] |= 1u << crc % 32;
	}
	for (i = 0; i < 16; i++)
		good += reg(d, XG_HASH(i)) == want[i];
	return good == 16 && reg(d, XG_FILTER) == (n ? XG_FILTER_HASH_MULTI | XG_FILTER_EITHER : 0);
}

static bool ctrl(unsigned command, void *data, unsigned size, unsigned indicator, unsigned expected)
{
	uint8_t copy[128 * 6];
	unsigned status;

	if (size)
		memcpy(copy, data, size);
	status = qt_nic_ctrl(0, command, copy, size, indicator);
	qt_run(5000);		/* it answers before the registers are written */
	if (size && (command == UDI_NIC_GET_CURR_MAC || command == UDI_NIC_GET_FACT_MAC))
		memcpy(data, copy, size);
	if (status != expected)
		qt_log("request %u: status %u", command, status);
	return status == expected;
}

static void filter(void)
{
	uint8_t a[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 }, b[6] = { 0x33, 0x33, 0x00, 0x00, 0x00, 0xfb };
	uint8_t c[6] = { 0x01, 0x00, 0x5e, 0x7f, 0xff, 0xfa }, mac[6], other[6], got[6], many[70 * 6];
	uint8_t f[NIC_MAX], wire[2048];
	const struct qt_device *d = qt_case->devices[0];
	udi_nic_info_cb_t i;
	unsigned k, groups = 0;

	memcpy(mac, mac_of(0), 6);
	if (!start(mac))
		return;
	memcpy(other, mac, 6);
	other[5] ^= 1;
	qt_check(!passes(a, mac) && !passes(other, mac) && hashed(d, a, 0), "no groups and no other stations at first");
	qt_check(ctrl(UDI_NIC_ADD_MULTI, a, 6, 0, UDI_OK) && passes(a, mac) && !passes(b, mac) && hashed(d, a, 1), "one group");
	memcpy(many, b, 6);
	memcpy(many + 6, a, 6);
	memcpy(many + 12, b, 6);
	if (qt_fault("changed-group"))
		many[13] ^= 0x10;
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, 18, 1, UDI_OK) && passes(a, mac) && passes(b, mac) && !passes(c, mac),
		 "two groups, not a third");
	qt_check(hashed(d, many + 6, 2), "the MAC knows them");
	memcpy(many, a, 6);
	memcpy(many + 6, b, 6);
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 12, 1, UDI_OK) && !passes(a, mac) && passes(b, mac) && hashed(d, b, 1),
		 "one less");
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(c, mac) &&
		 !passes(other, mac) && reg(d, XG_FILTER) == XG_FILTER_ALL_MULTI, "all groups");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && passes(b, mac) && hashed(d, b, 1),
		 "not all, but still the one");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(other, mac) &&
		 reg(d, XG_FILTER) & XG_FILTER_ALL, "everything");
	qt_check(ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && !passes(other, mac) && hashed(d, b, 1),
		 "no longer");
	for (k = 0; k < 70; k++) {
		memcpy(many + 6 * k, a, 6);
		many[6 * k + 5] = (uint8_t)(k + 2);
	}
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, 6 * 64, 0, UDI_OK) && hashed(d, many, 64), "64 groups");
	for (k = 0; k < 64; k++)
		groups += passes(many + 6 * k, mac);
	qt_check(groups == 64 && !passes(many + 6 * 64, mac), "%u of them pass, and not a 65th", groups);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, sizeof many, 0, UDI_OK) && passes(c, mac) && passes(many + 69 * 6, mac) &&
		 reg(d, XG_FILTER) == XG_FILTER_ALL_MULTI, "more than the driver keeps: all");
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 6, 1, UDI_OK) && !passes(c, mac) && !passes(a, mac) && hashed(d, a, 0), "none");

	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other) && !passes(mac, other),
		 "another station address");
	qt_check(reg(d, XG_ADDR_HIGH) == 0x5734 && reg(d, XG_ADDR_LOW) == 0x12005452, "in the MAC, too");
	qt_check(ctrl(UDI_NIC_GET_CURR_MAC, got, 6, 0, UDI_OK) && !memcmp(got, other, 6) &&
		 ctrl(UDI_NIC_GET_FACT_MAC, got, 6, 0, UDI_OK) && !memcmp(got, mac, 6), "both are known");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, mac, 5, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_ADD_MULTI, a, 6, 2, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_BAD_RXPKT, NULL, 0, 0, UDI_STAT_NOT_SUPPORTED) && passes(other, other),
		 "nonsense is refused and changes nothing");
	set_reg(d, XG_FLOW, 0x5555);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, b, 6, 0, UDI_OK) && ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) &&
		 QT_WAIT(!reg(d, XG_FLOW) && runs(d), 100), "a reset sets the MAC up again");
	qt_check(passes(b, other) && !passes(a, other), "address and group survive it");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, mac, 6, 0, UDI_OK) && nic_out("wire0", mac, 200, 1), "the old address");

	/* disabled with frames under way, and enabled again */
	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, mac, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
		nic_send("wire0", mac, 1000, 50 + k);
	}
	qt_check(qt_nic_disable(0) == UDI_OK, "disabled");
	qt_check(QT_WAIT(is_off(d), 1000), "the MAC is off");
	qt_run(2000000);
	qt_check(is_off(d), "and stays off");
	while (qt_receive_frame("wire0", wire, sizeof wire, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (mk_nic_rx(0, f, sizeof f) > 0)
		;
	qt_check(passes(mac, mac) && nic_out("wire0", mac, 200, 2), "frames pass");
	i = info_of(0);
	qt_check(i.interface_is_active && !i.rx_errors, "no receive error");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other), "the other address again");
	nic_unbind("xgmac", "wire0", other);
	check_stopped(d, mac);
}

/* ---- errors -------------------------------------------------------------- */

/* The only descriptor of a ring that the MAC has given back and the driver has
 * not seen. In the transmit ring those never used have no size. */
static uint32_t *given_back(uint32_t ring_at)
{
	uint32_t *ring = qt_ram(ring_at, RING * 4 * XD_WORDS), *found = NULL;
	unsigned i, n = 0;

	for (i = 0; i < RING; i++)
		if (!(ring[XD_WORDS * i] & XD_OWN) && ring[XD_WORDS * i + XD_SIZE]) {
			found = &ring[XD_WORDS * i];
			n++;
		}
	if (n != 1)
		qt_fatal("%u descriptors with a frame", n);
	return found;
}

/* The driver believes nothing that a descriptor says. */
static void damage(void)
{
	static const struct {
		const char *what;
		uint32_t clear, set;
	} cases[] = {
		{ "a length of 16383", 0, 0x3fff0000 },
		{ "a length of 1523", 0x3fff0000, 1523u << 16 },
		{ "a length of 17", 0x3fff0000, 17u << 16 },
		{ "no length", 0x3fff0000, 0 },
		{ "no beginning", XD_RX_FIRST, 0 },
		{ "no end", XD_RX_LAST, 0 },
		{ "a bad checksum", 0, XD_RX_ERROR | 2 },
		{ "a receive error", 0, XD_RX_ERROR | 8 },
		{ "the mark for too long", 0, XD_RX_ERROR | 0x80 },
	};
	const struct qt_device *d = qt_case->devices[0];
	const uint8_t *mac = mac_of(0);
	unsigned k;
	uint32_t *status;

	if (!start(mac))
		return;
	/* the first frame ever sent, so that its descriptor is easy to find */
	qt_hold_interrupts(true);
	qt_check(nic_out("wire0", mac, 300, 1), "a frame sent");
	status = given_back(reg(d, XG_TX_RING));
	if (!qt_fault("good-frame"))
		*status |= XD_TX_ERROR | 2;
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(info_of(0).tx_errors == 1, 100) && !info_of(0).tx_packets, "the driver counts it as an error");
	qt_check(nic_out("wire0", mac, 300, 2) && QT_WAIT(info_of(0).tx_packets == 1, 100), "but not the next one");

	for (k = 0; k < sizeof cases / sizeof *cases; k++) {
		qt_hold_interrupts(true);
		nic_send("wire0", mac, 300, 100 + k);
		if (!QT_WAIT(reg(d, XG_STATUS) & XG_INT_RX, 100))
			qt_fatal("no frame arrived");
		status = given_back(reg(d, XG_RX_RING));
		if (!qt_fault("good-frame"))
			*status = (*status & ~cases[k].clear) | cases[k].set;
		qt_hold_interrupts(false);
		nic_send("wire0", mac, 300, 200 + k);
		qt_check(nic_in(mac, 300, 200 + k, 0) && info_of(0).rx_errors == k + 1, "a frame with %s is dropped",
			 cases[k].what);
	}
	qt_check(info_of(0).rx_packets == k, "the others arrived");

	/* The mark of the MAC's address filter, which the model does not set. */
	qt_hold_interrupts(true);
	nic_send("wire0", mac, 300, 300);
	if (!QT_WAIT(reg(d, XG_STATUS) & XG_INT_RX, 100))
		qt_fatal("no frame arrived");
	*given_back(reg(d, XG_RX_RING)) |= XD_RX_FILTERED;
	qt_hold_interrupts(false);
	nic_send("wire0", mac, 300, 301);
	qt_check(nic_in(mac, 300, 301, 0) && info_of(0).rx_errors == k, "one that the filter refuses is no error");
	qt_unbind("xgmac");
}

/* The model takes frames of any length and writes past the buffer if one is
 * longer than that. These fit into 2 KiB. */
static void too_long(void)
{
	const uint8_t *mac = mac_of(0);
	uint8_t f[2044];

	if (!start(mac))
		return;
	nic_frame(f, mac, nic_peer, sizeof f, 1);
	qt_send_frame("wire0", f, 1519);
	qt_send_frame("wire0", f, 1600);
	qt_send_frame("wire0", f, sizeof f);
	nic_send("wire0", mac, NIC_MAX, 2);
	qt_check(nic_in(mac, NIC_MAX, 2, 0), "only the frame of 1514 bytes arrives");
	qt_check(info_of(0).rx_errors == 3, "three errors");
	qt_unbind("xgmac");
}

/* The driver has set the MAC up again since the last call of mark(). */
static void mark(const struct qt_device *d) { set_reg(d, XG_FLOW, 0x5555); }
static bool restarted(const struct qt_device *d) { return !reg(d, XG_FLOW) && runs(d); }

static void recovery(void)
{
	const struct qt_device *d = qt_case->devices[0];
	const uint8_t *mac = mac_of(0);
	unsigned long before;
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	unsigned k;

	if (!start(mac))
		return;

	/* another device on the line, and a cause that is not enabled */
	nic_send("wire0", mac, 100, 1);
	qt_check(nic_in(mac, 100, 1, 0), "a frame");
	before = qt_interrupts(d->name);
	qt_check(!qt_unclaimed(), "all interrupts are taken");
	qt_inject(d->name, 0, XG_STATUS, 0x4, 1);
	other_device = true;
	qt_run(10000);
	other_device = false;
	qt_check(!qt_injections_left() && qt_unclaimed() > 0 && qt_interrupts(d->name) == before,
		 "the interrupt of another device is refused");

	/* no free receive descriptor: more frames than the ring has */
	qt_hold_interrupts(true);
	for (k = 0; k < RING + 10; k++)
		nic_send("wire0", mac, 100, 400 + k);
	qt_check(QT_WAIT(reg(d, XG_STATUS) & XG_INT_NO_RXBUF, 1000), "the ring is full");
	qt_run(5000);
	qt_hold_interrupts(false);
	for (k = 0; k < RING && nic_in(mac, 100, 400 + k, 0); k++)
		;
	qt_check(k == RING && info_of(0).rx_overrun == 1, "%u frames arrive, and one overrun is counted", k);
	nic_send("wire0", mac, 100, 2);
	qt_check(nic_in(mac, 100, 2, 0), "the next one, too");
	mark(d);
	qt_inject(d->name, 0, XG_STATUS, XG_INT_RX_OVERFLOW | XG_INT_RX, 1);
	nic_send("wire0", mac, 100, 3);
	qt_check(nic_in(mac, 100, 3, 0) && info_of(0).rx_overrun == 2 && !restarted(d), "a FIFO overflow is counted");

	/* fatal errors: the second in a row waits for the tick */
	qt_inject(d->name, 0, XG_STATUS, XG_INT_BUS_ERR | XG_INT_RX, 1);
	nic_send("wire0", mac, 100, 4);
	qt_check(QT_WAIT(restarted(d), 20), "a DMA error resets the MAC");
	nic_send("wire0", mac, 100, 5);
	qt_check(nic_in(mac, 100, 5, 0) && nic_out("wire0", mac, 100, 6), "frames pass");
	mark(d);
	qt_inject(d->name, 0, XG_STATUS, XG_INT_TX_JABBER | XG_INT_TX, 1);
	nic_frame(f, nic_peer, mac, 100, 7);
	mk_nic_tx(0, f, 100);
	qt_check(qt_receive_frame("wire0", got, sizeof got, 100) == 100 && !qt_injections_left() &&
		 QT_WAIT(restarted(d), 1000), "a transmitter that has given up, too");
	nic_send("wire0", mac, 100, 8);
	qt_check(nic_in(mac, 100, 8, 0) && nic_out("wire0", mac, 100, 9), "frames pass");

	/* a transmitter that stands still: the model looks for frames elsewhere */
	i = info_of(0);
	mark(d);
	if (!qt_fault("transmitter-runs"))
		set_reg(d, CUR_TX, 0x100000);
	mk_nic_tx(0, f, 100);
	mk_nic_tx(0, f, 100);
	qt_check(!qt_receive_frame("wire0", got, sizeof got, 1000), "the transmitter stands still");
	qt_check(QT_WAIT(restarted(d), 5000), "the driver notices");
	qt_check(info_of(0).tx_discards == i.tx_discards + 2, "two frames are lost");
	qt_check(nic_out("wire0", mac, 100, 10), "the next one is not");

	/* a reset that takes too long the first time: 51 rounds of 100 reads */
	qt_inject(d->name, 0, XG_BUS_MODE, XG_BUS_RESET, 5200);
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 0, 1000),
		 "a MAC that does not reset is down");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "until it does");
	nic_send("wire0", mac, 100, 11);
	qt_check(nic_in(mac, 100, 11, 0) && nic_out("wire0", mac, 100, 12), "frames pass");
	nic_unbind("xgmac", "wire0", mac);
	check_stopped(d, mac);
}

/* ---- bind ---------------------------------------------------------------- */

static void refused(void)
{
	const struct qt_device *d = qt_case->devices[0];
	const uint8_t *mac = mac_of(0);
	const uint32_t high = reg(d, XG_ADDR_HIGH), low = reg(d, XG_ADDR_LOW);

	if (!start(mac))
		return;
	qt_unbind("xgmac");

	set_reg(d, XG_ADDR_HIGH, 0);
	set_reg(d, XG_ADDR_LOW, 0);
	qt_rescan();
	qt_check(!qt_bound("xgmac"), "a MAC without an address is refused");
	set_reg(d, XG_ADDR_LOW, low | 1);
	qt_rescan();
	qt_check(!qt_bound("xgmac"), "one with a group's address, too");
	set_reg(d, XG_ADDR_HIGH, high);
	if (!qt_fault("good-address"))
		set_reg(d, XG_ADDR_LOW, low);

	qt_inject(d->name, 0, XG_VERSION, 0xffffffff, 1);
	qt_rescan();
	qt_check(!qt_bound("xgmac") && !qt_injections_left(), "and one that is not there");
	qt_inject(d->name, 0, XG_BUS_MODE, XG_BUS_RESET, 5100);
	qt_rescan();
	qt_check(!qt_bound("xgmac") && !qt_injections_left(), "and one that does not reset");
	changing_eth0.regs[0].size = 0x800;
	qt_rescan();
	qt_check(!qt_bound("xgmac"), "and one without DMA registers");
	changing_eth0.regs[0].size = 0x1000;

	/* The firmware has set another speed. */
	set_reg(d, XG_CONTROL, XG_SPEED_1G | XG_CONTROL_RX);
	qt_rescan();
	qt_check(start(mac) && info_of(0).link_mbps == 1000, "1 Gbit/s");
	qt_check((reg(d, XG_CONTROL) & XG_CONTROL_SPEED) == XG_SPEED_1G && runs(d), "the MAC keeps it");
	nic_send("wire0", mac, 100, 1);
	qt_check(nic_in(mac, 100, 1, 0) && nic_out("wire0", mac, 100, 2), "frames pass");
	qt_unbind("xgmac");
	check_stopped(d, mac);
	qt_check(reg(d, XG_CONTROL) == XG_SPEED_1G, "and has it afterwards");
}

/* ---- the cases ----------------------------------------------------------- */

#define WIRES	.links = { "wire0", "wire1" }, .args = QT_LIST( \
	"-nic", "socket,fd={link:wire0},mac=52:54:00:12:34:56", \
	"-nic", "socket,fd={link:wire1},mac=52:54:00:12:34:57")

const struct qt_case qt_cases[] = {
	{ .name = "highbank-eth0", .board = &highbank, .devices = QT_DEVICES(&eth0), WIRES, .run = ethernet },
	{ .name = "highbank-eth1", .board = &highbank, .devices = QT_DEVICES(&eth1), WIRES, .run = ethernet },
	{ .name = "midway-eth0", .board = &midway, .devices = QT_DEVICES(&eth0), WIRES, .run = ethernet },
	{ .name = "midway-eth1", .board = &midway, .devices = QT_DEVICES(&eth1), WIRES, .run = ethernet },
	{ .name = "both", .board = &highbank, .devices = QT_DEVICES(&eth0, &eth1), WIRES, .run = both },
	{ .name = "filter", .board = &highbank, .devices = QT_DEVICES(&eth0), WIRES, .run = filter },
	{ .name = "damage", .board = &highbank, .devices = QT_DEVICES(&eth0), WIRES, .run = damage },
	{ .name = "too-long", .board = &highbank, .devices = QT_DEVICES(&eth0), WIRES, .run = too_long },
	{ .name = "recovery", .board = &highbank, .devices = QT_DEVICES(&shared_eth0), WIRES, .run = recovery },
	{ .name = "refused", .board = &highbank, .devices = QT_DEVICES(&changing_eth0), WIRES, .run = refused },
	{0}
};
