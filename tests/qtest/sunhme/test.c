/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_hme against QEMU's "sunhme" behind the host bridge of a Sun Ultra 5
 * (sun4u, big-endian), with the test at the other end of each wire. One case
 * runs on sun4v.
 */
#include <string.h>
#include <udi.h>
#define UDI_PHYSIO_VERSION 0x101
#define UDI_NIC_VERSION 0x101
#include <udi_physio.h>
#include <udi_nic.h>
#include "boards/sun4u.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "hme_hw.h"

#define DRIVER	"udi_hme"

static const uint8_t mac[6] = { 0x08, 0x00, 0x20, 0x12, 0x34, 0x56 };

/* ---- the card ---------------------------------------------------------------- */

/* pciB is bus 1 here. The card with device number n is in slot n. */
static unsigned bdf(unsigned slot) { return 1 << 8 | slot << 3; }
static const char card[] = "01:01.0";

static uint64_t at(unsigned slot, uint32_t offset)
{
	uint32_t bar = qt_pci_read(bdf(slot), 0x10, 4) & ~0xfu;

	return sun4u_pci.mem.cpu + (bar - sun4u_pci.mem.bus) + offset;
}

static uint32_t reg(uint32_t offset) { return (uint32_t)qt_read(at(1, offset), 4, QT_LITTLE); }
static void set_reg(uint32_t offset, uint32_t v) { qt_write(at(1, offset), 4, QT_LITTLE, v); }

static udi_nic_info_cb_t info(void)
{
	udi_nic_info_cb_t i;

	memset(&i, 0, sizeof i);
	if (qt_nic_info(0, &i, false) != UDI_OK)
		qt_fatal("no statistics from the driver");
	return i;
}

static bool has_address(const uint8_t *m)
{
	return reg(H_ADDR0) == ((uint32_t)m[0] << 8 | m[1]) && reg(H_ADDR1) == ((uint32_t)m[2] << 8 | m[3]) &&
	       reg(H_ADDR2) == ((uint32_t)m[4] << 8 | m[5]);
}

/* A frame that mk_nic_rx() has just returned is on its way back to the driver.
 * The client loses it if it is unbound before. */
static void settle(void)
{
	while (qt_poll())
		;
}

static void check_stopped(void)
{
	qt_check(!(reg(H_RXMAC_CFG) & RXMAC_ON) && !(reg(H_TXMAC_CFG) & TXMAC_ON) && reg(H_IMASK) == 0xffffffff,
		 "the card is off");
	qt_check(has_address(mac), "and has its address back");
}

/* The model has no place for its address, not even one that shows mac=. So the
 * test plays firmware that has used the card and left an address in the MAC. */
static bool start(void)
{
	if (qt_bound(DRIVER))
		qt_unbind(DRIVER);
	set_reg(H_ADDR0, mac[0] << 8 | mac[1]);
	set_reg(H_ADDR1, mac[2] << 8 | mac[3]);
	set_reg(H_ADDR2, mac[4] << 8 | mac[5]);
	qt_rescan();
	return qt_check(qt_bound(DRIVER) == 1, "the driver is bound") && nic_ready(mac);
}

static bool both_ways(unsigned number)
{
	nic_send("wire", mac, 100 + number, number);
	return nic_in(mac, 100 + number, number, 0) && nic_out("wire", mac, 200 + number, number);
}

/* ---- data ---------------------------------------------------------------------- */

static void ethernet(void)
{
	uint8_t f[NIC_MAX + 4], got[2048];
	unsigned long interrupts;
	udi_nic_info_cb_t i;
	int len;

	if (!start())
		return;
	i = info();
	qt_check(i.link_is_active && i.link_mbps == 100 && i.is_full_duplex && reg(H_TXMAC_CFG) & TXMAC_FULL,
		 "100 Mbit/s full duplex");
	/* Without interrupts everything waits for the tick: too slow to go on. */
	interrupts = qt_interrupts(card);
	qt_check(nic_out("wire", mac, 100, 302), "a frame sent");
	if (!qt_check(QT_WAIT(qt_interrupts(card) > interrupts, 100), "with an interrupt"))
		return;
	interrupts = qt_interrupts(card);
	nic_exchange("wire", mac, 0);
	interrupts = qt_interrupts(card) - interrupts;
	qt_check(interrupts > 425, "%lu interrupts", interrupts);

	/* The buffers have held longer frames. */
	nic_frame(f, nic_peer, mac, 20, 301);
	mk_nic_tx(0, f, 20);
	memset(f + 20, 0, 40);
	len = (int)qt_receive_frame("wire", got, sizeof got, 1000);
	qt_check(len == 60 && !memcmp(f, got, 60), "20 bytes are padded with zeroes: %d", len);

	nic_frame(f, mac, nic_peer, sizeof f, 300);
	f[12] = 0x81;
	f[13] = 0x00;
	qt_send_frame("wire", f, sizeof f);
	len = nic_take(got, sizeof got, 1000);
	qt_check(len == sizeof f && !memcmp(f, got, sizeof f), "a tagged frame of 1518 bytes received: %d", len);

	i = info();
	qt_check(i.tx_packets == 1 + 25 + 400 + 1 && i.rx_packets == 23 + 1 + 1 + 400 + 1 && !i.tx_errors &&
		 !i.rx_errors && !i.tx_discards, "the driver counts %u sent, %u received and no error", i.tx_packets,
		 i.rx_packets);
	nic_flood("wire", mac, 0);
	qt_check(info().rx_overrun > 0, "the driver knows that frames were lost");
	settle();
	nic_unbind(DRIVER, "wire", mac);
	check_stopped();
}

/* Two cards as QEMU starts them, without an address. */
static void two(void)
{
	static const char *const wires[] = { "wire", "wire2" };
	uint8_t m[2][6] = { { 0 } }, f[NIC_MAX], got[2048];
	unsigned k, n, good = 0, where[2] = { 9, 9 };

	if (!qt_check(qt_bound(DRIVER) == 2, "two cards are bound") ||
	    !qt_check(QT_WAIT(mk_nic_count() == 2 && mk_nic_link(0) == 1 && mk_nic_link(1) == 1, 20000),
		      "both links are up"))
		return;
	for (n = 0; n < 2; n++) {
		mk_nic_mac((int)n, m[n]);
		qt_check(m[n][0] == 0x02, "a local address %02x:%02x:%02x:%02x:%02x:%02x", m[n][0], m[n][1], m[n][2],
			 m[n][3], m[n][4], m[n][5]);
	}
	qt_check(memcmp(m[0], m[1], 6), "they differ");
	for (n = 0; n < 2; n++) {		/* which card has which wire? */
		nic_frame(f, nic_peer, m[n], 60, n);
		QT_WAIT(mk_nic_tx((int)n, f, 60) != -1, 1000);
		for (k = 0; k < 2; k++)
			if (qt_receive_frame(wires[k], got, sizeof got, 100) == 60 && !memcmp(f, got, 60))
				where[n] = k;
	}
	if (!qt_check(where[0] + where[1] == 1, "each has its own wire"))
		return;
	for (k = 0; k < 200; k++) {
		unsigned size = 60 + k * 53 % 1455;

		for (n = 0; n < 2; n++) {
			nic_frame(f, nic_peer, m[n], size, 2 * k + n);
			mk_nic_tx((int)n, f, size);
			nic_send(wires[where[n]], m[n], size, 5000 + 2 * k + n);
		}
		for (n = 0; n < 2; n++) {
			nic_frame(f, nic_peer, m[n], size, 2 * k + n);
			good += qt_receive_frame(wires[where[n]], got, sizeof got, 1000) == size && !memcmp(f, got, size);
			nic_frame(f, m[n], nic_peer, size, 5000 + 2 * k + n);
			memset(got, 0, sizeof got);
			QT_WAIT(mk_nic_rx((int)n, got, sizeof got), 1000);
			good += !memcmp(f, got, size);
		}
	}
	qt_check(good == 800, "%u of 800 frames at the right place", good);
	qt_check(!qt_available("wire") && !qt_available("wire2") && qt_interrupts(card) >= 200 &&
		 qt_interrupts("01:02.0") >= 200, "nothing more on the wires, interrupts from both");
	settle();
	qt_unbind(DRIVER);
	qt_check(!reg(H_ADDR0) && !reg(H_ADDR1) && !reg(H_ADDR2), "the made-up address is not left behind");
}

/* ---- the client's requests ------------------------------------------------------- */

static unsigned next_number = 20000;

/* Whether a frame to this address gets through, with a marker behind it. */
static bool passes(const uint8_t *to, const uint8_t *me)
{
	uint8_t f[NIC_MAX], got[2048] = { 0 };
	unsigned number = next_number;

	next_number += 2;
	nic_send("wire", to, 100, number);
	nic_send("wire", me, 100, number + 1);
	nic_frame(f, to, nic_peer, 100, number);
	if (nic_take(got, sizeof got, 1000) == 100 && !memcmp(f, got, 100))
		return nic_in(me, 100, number + 1, 0);
	nic_frame(f, me, nic_peer, 100, number + 1);
	if (memcmp(f, got, 100))
		qt_fatal("neither the frame nor the marker behind it arrived");
	return false;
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
	uint8_t c[6] = { 0x01, 0x00, 0x5e, 0x7f, 0xff, 0xfa }, me[6], other[6], none[6] = { 0 }, got[6], many[64 * 6];
	uint8_t f[NIC_MAX], wire[2048];
	udi_nic_info_cb_t i;
	unsigned k, groups = 0;

	memcpy(me, mac, 6);
	if (!start())
		return;
	memcpy(other, me, 6);
	other[5] ^= 1;
	qt_check(!passes(a, me) && !passes(other, me), "no groups and no other stations at first");
	qt_check(ctrl(UDI_NIC_ADD_MULTI, a, 6, 0, UDI_OK) && passes(a, me) && !passes(b, me), "one group");
	memcpy(many, b, 6);
	memcpy(many + 6, a, 6);
	memcpy(many + 12, b, 6);
	if (qt_fault("changed-group"))
		many[13] ^= 0x10;
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, 18, 1, UDI_OK) && passes(a, me) && passes(b, me) && !passes(c, me),
		 "two groups, not a third");
	memcpy(many, a, 6);
	memcpy(many + 6, b, 6);
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 12, 1, UDI_OK) && !passes(a, me) && passes(b, me), "one less");
	/* The hash is now all ones, which the model also uses for stations. */
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, 0, UDI_OK) && passes(a, me) && passes(c, me) && !passes(other, me),
		 "all groups, but no other station");
	qt_check(!info().rx_errors, "which is no error");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, 0, UDI_OK) && !passes(a, me) && passes(b, me),
		 "not all, but still the one");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, 0, UDI_OK) && passes(a, me) && passes(other, me), "everything");
	qt_check(ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, 0, UDI_OK) && !passes(a, me) && !passes(other, me), "no longer");
	for (k = 0; k < 64; k++) {
		memcpy(many + 6 * k, a, 6);
		many[6 * k + 5] = (uint8_t)(k + 2);
	}
	/* Each fills one bit of the hash or shares one, so test them alone. */
	for (k = 0; k < 64; k++)
		groups += ctrl(UDI_NIC_ADD_MULTI, many + 6 * k, 6, 0, UDI_OK) && passes(many + 6 * k, me);
	qt_check(groups == 64, "%u of 64 groups pass on their own", groups);
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 6, 1, UDI_OK) && !passes(c, me) && !passes(many + 63 * 6, me), "none");

	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other) && !passes(me, other) &&
		 nic_out("wire", other, 300, 3), "another station address");
	qt_check(ctrl(UDI_NIC_GET_CURR_MAC, got, 6, 0, UDI_OK) && !memcmp(got, other, 6) &&
		 ctrl(UDI_NIC_GET_FACT_MAC, got, 6, 0, UDI_OK) && !memcmp(got, me, 6), "both are known");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, none, 6, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, me, 5, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_ADD_MULTI, a, 6, 2, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_BAD_RXPKT, NULL, 0, 0, UDI_STAT_NOT_SUPPORTED) && passes(other, other),
		 "nonsense is refused and changes nothing");
	set_reg(H_IPG1, 0);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, b, 6, 0, UDI_OK) && ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) &&
		 QT_WAIT(reg(H_IPG1) == 8, 100), "a reset sets the MAC up again");
	qt_check(passes(b, other) && !passes(a, other), "address and group survive it");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, me, 6, 0, UDI_OK) && nic_out("wire", me, 200, 1), "the old address");

	/* disabled with frames under way, and enabled again */
	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, me, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
		nic_send("wire", me, 1000, 50 + k);
	}
	qt_check(qt_nic_disable(0) == UDI_OK, "disabled");
	qt_check(QT_WAIT(!((reg(H_RXMAC_CFG) | reg(H_TXMAC_CFG)) & 1), 1000), "the MAC is off");
	qt_run(2000000);
	qt_check(!((reg(H_RXMAC_CFG) | reg(H_TXMAC_CFG)) & 1) && reg(H_IMASK) == 0xffffffff, "and stays off");
	while (qt_receive_frame("wire", wire, sizeof wire, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (mk_nic_rx(0, f, sizeof f) > 0)
		;
	qt_check(passes(me, me) && nic_out("wire", me, 200, 2), "frames pass");
	i = info();
	qt_check(i.interface_is_active && !i.rx_errors, "no receive error");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other), "the other address again");
	settle();
	nic_unbind(DRIVER, "wire", other);
	check_stopped();
}

/* ---- the link ---------------------------------------------------------------------- */

/* All of the PHY's registers read as v from now on, or as they are. */
static void phy(uint32_t v) { qt_inject(card, 0, H_MIF_FRAME, v, 100000); }
static void phy_itself(void) { qt_inject(card, 0, H_MIF_FRAME, 0, 0); }

/* The driver looks at the PHY once a second. */
static void mode(unsigned mbps, bool full)
{
	udi_nic_info_cb_t i;

	qt_run(1500000);
	i = info();
	qt_check(i.link_is_active && i.link_mbps == mbps && i.is_full_duplex == full && reg(H_TXMAC_CFG) & TXMAC_ON &&
		 !(reg(H_TXMAC_CFG) & TXMAC_FULL) == !full, "%u Mbit/s %s duplex", mbps, full ? "full" : "half");
}

static void link_state(void)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned k, waiting = 0, good = 0;
	udi_nic_info_cb_t i;

	if (!start())
		return;
	if (!qt_fault("link-stays"))
		qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"wire\", \"up\": false}}");
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "the client learns that the link is down");
	i = info();
	qt_check(!i.link_is_active && !i.link_mbps, "no speed without it");
	for (k = 0; k < 20; k++) {
		nic_frame(f, nic_peer, mac, 60 + 70 * k, k);
		waiting += !mk_nic_tx(0, f, 60 + 70 * k);
	}
	qt_check(waiting == 20 && !qt_receive_frame("wire", got, sizeof got, 5000), "%u frames wait", waiting);
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"wire\", \"up\": true}}");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "the link is back");
	/* The model joins frames that it finds on the ring together. */
	for (k = 0; k < 20; k++) {
		nic_frame(f, nic_peer, mac, 60 + 70 * k, k);
		good += qt_receive_frame("wire", got, sizeof got, 1000) == 60 + 70 * k && !memcmp(f, got, 60 + 70 * k);
	}
	qt_check(good == 20, "%u of them leave, one by one and in order", good);

	/* 0x24: link, negotiation over, and 0x20 is also 10 Mbit/s */
	phy(MIF_DONE | 0x24);
	mode(10, false);
	phy(MIF_DONE | 0x64);
	mode(10, true);
	phy(MIF_DONE | 0xe4);
	mode(100, false);
	phy_itself();
	mode(100, true);
	qt_check(both_ways(3), "frames pass");

	phy(MIF_DONE | 0x04);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "no link while the PHY still negotiates");
	phy_itself();
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "until it has finished");
	phy(0);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "no link if the PHY does not answer");
	qt_run(3000000);
	phy_itself();
	set_reg(H_MIF_FRAME, MIF_WRITE | MIF_PHY(PHY_INTERNAL) | MIF_REG(MII_BMCR));
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 3000), "until it does");
	set_reg(H_MIF_FRAME, MIF_READ | MIF_PHY(PHY_INTERNAL) | MIF_REG(MII_BMCR));
	qt_check(reg(H_MIF_FRAME) & 0x1000, "and it was told to negotiate");

	/* The model has no external transceiver, so that one never answers. */
	qt_inject(card, 0, H_MIF_CFG, MIF_CFG_MDIO0 | MIF_CFG_MDIO1, 100000);
	qt_check(QT_WAIT(mk_nic_link(0) == 0 && reg(H_XIF) == (XIF_OUTPUT | XIF_NO_MII), 2000),
		 "an external transceiver is preferred");
	qt_run(3000000);
	qt_inject(card, 0, H_MIF_CFG, 0, 0);
	qt_check(QT_WAIT(mk_nic_link(0) == 1 && reg(H_XIF) == XIF_OUTPUT, 3000), "without it the internal one is back");
	qt_check(both_ways(4), "frames pass");
	settle();
	qt_unbind(DRIVER);
	check_stopped();
}

/* ---- errors -------------------------------------------------------------------------- */

/* The descriptor of the only received frame, which the driver has not seen. */
static uint32_t *received(void)
{
	uint32_t *ring = qt_ram(reg(H_RX_RING) & ~0x7ffu, 32 * DESC_SIZE), *found = NULL;
	unsigned i, n = 0;

	for (i = 0; i < 32; i++)
		if (!(ring[2 * i] >> 31)) {
			found = &ring[2 * i];
			n++;
		}
	if (n != 1)
		qt_fatal("%u received frames in the ring", n);
	return found;
}

/* The driver believes nothing that a descriptor says. */
static void damage(void)
{
	static const struct {
		const char *what;
		uint32_t flags;
	} cases[] = {
		{ "a length of 16383", 0x3fff0000 },
		{ "a length of 1519", 1519u << 16 },
		{ "a length of 13", 13u << 16 },
		{ "no length", 0 },
		{ "the mark for too long", 0x40000000 | 300u << 16 },
	};
	unsigned k;

	if (!start())
		return;
	for (k = 0; k < sizeof cases / sizeof *cases; k++) {
		qt_hold_interrupts(true);
		nic_send("wire", mac, 300, 100 + k);
		if (!QT_WAIT(qt_pci_read(bdf(1), 6, 2) & 8, 100))
			qt_fatal("no frame arrived");
		if (!qt_fault("good-length"))
			*received() = cases[k].flags;
		qt_hold_interrupts(false);
		nic_send("wire", mac, 300, 200 + k);
		qt_check(nic_in(mac, 300, 200 + k, 0) && info().rx_errors == k + 1, "a frame with %s is dropped",
			 cases[k].what);
	}
	qt_check(info().rx_packets == k, "the others arrived");
	settle();
	qt_unbind(DRIVER);
}

static void too_long(void)
{
	static const unsigned sizes[] = { 1519, 1535, 1536, 1537, 2047, 2048, 2049, 4000 };
	const unsigned n = sizeof sizes / sizeof *sizes;
	uint8_t f[4000];
	unsigned k;

	if (!start())
		return;
	nic_frame(f, mac, nic_peer, sizeof f, 1);
	for (k = 0; k < n; k++)
		qt_send_frame("wire", f, sizes[k]);
	nic_send("wire", mac, NIC_MAX, 2);
	qt_check(nic_in(mac, NIC_MAX, 2, 0), "only the frame of 1514 bytes arrives");
	qt_check(info().rx_errors == n, "%u errors", info().rx_errors);
	qt_unbind(DRIVER);
}

/* The setup has written this register since the test did. */
#define FORGET()	set_reg(H_IPG1, 0)
#define SET_UP()	(reg(H_IPG1) == 8 && reg(H_RXMAC_CFG) & RXMAC_ON)

static void recovery(void)
{
	static const uint32_t errors[] = {
		ST_TFIFOUND, ST_TXMAX, ST_RXERR, ST_RXLATE, ST_RXPAR, ST_RXTAG, ST_NOEOP, ST_TXERR, ST_TXLATE,
		ST_TXTAG, ST_SLAVE, ST_SLAVEPAR
	};
	const unsigned n = sizeof errors / sizeof *errors;
	unsigned long before;
	unsigned k, good = 0;
	udi_nic_info_cb_t i, j;
	uint8_t f[NIC_MAX], got[2048];

	if (!start())
		return;
	qt_run(1000000);

	/* A line that is asserted for a cause which the driver has not enabled. */
	(void)qt_unclaimed();
	before = qt_interrupts(card);
	qt_hold_interrupts(true);
	set_reg(H_MIF_IMASK, 0);
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"wire\", \"up\": false}}");
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"wire\", \"up\": true}}");
	qt_hold_interrupts(false);
	qt_run(100);
	set_reg(H_MIF_IMASK, 0xffff);
	reg(0x7018);
	qt_check(qt_unclaimed() > 0 && qt_interrupts(card) == before, "an interrupt that is not its own is refused");
	qt_check(both_ways(1), "frames pass");

	/* The causes that lose frames, and the ones that need a reset */
	FORGET();
	qt_inject(card, 0, H_STAT, ST_NORXD | ST_RX, 1);
	good += both_ways(2);
	qt_inject(card, 0, H_STAT, ST_RFIFOVF | ST_RX, 1);
	good += both_ways(3);
	qt_check(good == 2 && info().rx_overrun == 2 && !SET_UP(), "overruns are counted and need no reset");
	for (k = good = 0; k < n; k++) {
		FORGET();
		qt_inject(card, 0, H_STAT, errors[k] | ST_RX, 1);
		nic_send("wire", mac, 100, 100 + k);
		if (nic_in(mac, 100, 100 + k, 0) && QT_WAIT(SET_UP(), 2000) && both_ways(k))
			good++;
		else
			qt_log("cause %08x", errors[k]);
		qt_run(1100000);
	}
	qt_check(good == n, "%u of %u errors reset the chip, and frames pass", good, n);

	/* Two errors in the same second: the counters are read right after a tick. */
	qt_inject(card, 0, H_COLL, 0, 1);
	QT_WAIT(!qt_injections_left(), 1500);
	for (k = 0; k < 2; k++) {
		FORGET();
		qt_inject(card, 0, H_STAT, ST_RXERR | ST_RX, 1);
		nic_send("wire", mac, 100, 150 + k);
		if (!k)
			qt_check(nic_in(mac, 100, 150, 0) && QT_WAIT(SET_UP(), 100), "an error resets the chip at once");
	}
	qt_check(nic_in(mac, 100, 151, 0) && !QT_WAIT(SET_UP(), 500) && !(reg(H_RXMAC_CFG) & RXMAC_ON),
		 "after a second one it stays off for a while");
	qt_check(QT_WAIT(SET_UP(), 1000) && both_ways(20), "and is started again within the second");

	/* The reset does not lose what the chip has received before. */
	qt_hold_interrupts(true);
	nic_send("wire", mac, 100, 160);
	if (!QT_WAIT(qt_pci_read(bdf(1), 6, 2) & 8, 100))
		qt_fatal("no frame arrived");
	qt_check(ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) && nic_in(mac, 100, 160, 0),
		 "a frame that waits in the ring survives a reset");
	qt_hold_interrupts(false);
	qt_run(1100000);

	/* The MAC's counters */
	i = info();
	qt_inject(card, 0, H_RX_CRC, 5, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 1500) && info().rx_errors == i.rx_errors + 5, "CRC errors");
	qt_inject(card, 0, H_RX_ALIGN, 6, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 1500) && info().rx_errors == i.rx_errors + 11, "alignment errors");
	qt_inject(card, 0, H_RX_LONG, 7, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 1500) && info().rx_errors == i.rx_errors + 18, "long frames");
	qt_inject(card, 0, H_COLL, 8, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 1500) && info().collisions == i.collisions + 8 &&
		 info().tx_errors == i.tx_errors, "collisions");
	qt_inject(card, 0, H_COLL_EXCESS, 2, 1);
	QT_WAIT(!qt_injections_left(), 1500);
	qt_inject(card, 0, H_COLL_LATE, 3, 1);
	qt_check(QT_WAIT(!qt_injections_left(), 1500) && info().collisions == i.collisions + 13 &&
		 info().tx_errors == i.tx_errors + 5, "and those that cost a frame");

	/* Someone switches the MAC off. */
	FORGET();
	set_reg(H_RXMAC_CFG, reg(H_RXMAC_CFG) & ~RXMAC_ON);
	qt_check(QT_WAIT(SET_UP(), 2000) && both_ways(4), "a receiver that is off is started again");
	FORGET();
	set_reg(H_TXMAC_CFG, reg(H_TXMAC_CFG) & ~TXMAC_ON);
	qt_check(QT_WAIT(SET_UP(), 2000) && both_ways(5), "a transmitter, too");

	/* The transmit unit looks at the wrong descriptor, so it finds nothing. */
	qt_run(1100000);
	i = info();
	set_reg(H_TX_RING, (reg(H_TX_RING) & ~0xffu) | ((reg(H_TX_RING) & 0xff) + 8) % 16);
	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, mac, 500, 300 + k);
		mk_nic_tx(0, f, 500);
	}
	qt_check(!qt_receive_frame("wire", got, sizeof got, 1500), "the transmitter stands still");
	for (k = good = 0; k < 3; k++) {
		nic_frame(f, nic_peer, mac, 500, 300 + k);
		good += qt_receive_frame("wire", got, sizeof got, 5000) == 500 && !memcmp(f, got, 500);
	}
	qt_run(1000);
	j = info();
	qt_check(good == 3, "after a reset the three frames leave in order: %u", good);
	qt_check(j.tx_packets == i.tx_packets + 3 && j.tx_discards == i.tx_discards, "and count once: %u",
		 j.tx_packets - i.tx_packets);
	qt_check(both_ways(6), "and others");

	/* interrupts get lost */
	qt_hold_interrupts(true);
	nic_send("wire", mac, 100, 400);
	qt_check(QT_WAIT((k = (unsigned)mk_nic_rx(0, got, sizeof got)) != 0, 1500) && k == 100,
		 "a frame arrives without an interrupt");
	qt_hold_interrupts(false);
	qt_check(both_ways(7), "frames pass");

	/* a write that the receive unit loses, and a reset that takes too long */
	qt_run(1100000);
	qt_inject(card, 0, H_RX_RING, 0, 1);
	qt_check(ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) && !qt_injections_left() && (reg(H_RX_RING) & 0x7ff) == 4,
		 "a lost write is repeated with the other parity");
	qt_check(ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) && (reg(H_RX_RING) & 0x7ff) == 0 && both_ways(8),
		 "one that is not lost is not");
	qt_inject(card, 0, H_RESET, 3, 350);
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 0, 1000),
		 "a chip that does not reset is down");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 4000) && both_ways(9), "until it does");
	settle();
	nic_unbind(DRIVER, "wire", mac);
	check_stopped();
}

/* ---- bind ------------------------------------------------------------------------------ */

static void refused(void)
{
	if (!start())
		return;
	qt_unbind(DRIVER);
	/* 100 looks at the reset in the bind, 100 in the unbind that follows */
	qt_inject(card, 0, H_RESET, 3, 200);
	qt_rescan();
	qt_check(!qt_bound(DRIVER) && !qt_injections_left(), "a chip that does not reset is refused");
	/* The reset in the unbind ends, and the registers can be written again. */
	qt_inject(card, 0, H_RESET, 3, 100);
	qt_rescan();
	qt_check(!qt_bound(DRIVER) && !qt_injections_left(), "one that does so too late, too");
	check_stopped();
	if (!start())
		return;
	qt_check(both_ways(1), "frames pass");

	/* in the middle of a start of the chip */
	qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0);
	qt_unbind(DRIVER);
	check_stopped();

	/* no enable from a chip that does not reset */
	if (!start())
		return;
	qt_check(qt_nic_disable(0) == UDI_OK, "disabled");
	qt_run(10000);
	qt_inject(card, 0, H_RESET, 3, 100);
	qt_check(qt_nic_enable(0) == UDI_STAT_HW_PROBLEM, "the client learns that the chip does not start");
	qt_run(1100000);
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 3000) && both_ways(2), "the next time it does");
	settle();
	nic_unbind(DRIVER, "wire", mac);
	check_stopped();
}

/* The bridge refuses to attach, and the driver lets go of everything. */
static void no_interrupt(void)
{
	qt_check(!qt_bound(DRIVER), "a card without an interrupt is refused");
	qt_check(!(reg(H_RXMAC_CFG) & RXMAC_ON) && !(reg(H_TXMAC_CFG) & TXMAC_ON) && reg(H_IMASK) == 0xffffffff,
		 "the card is off");
}

/* ---- the cases --------------------------------------------------------------------------- */

/* QEMU builds it like sun4u, with the same host bridge. */
static const struct qt_board sun4v = {
	.name = "sun4v", .qemu = "sparc64", .machine = "sun4v", .ram_size = 64 << 20, .private_ram = true,
	.pci = &sun4u_pci,
};

#define CARD(net, slot)	"-device", "sunhme,bus=pciB,addr=" slot ",netdev=" net
static int unconnected(unsigned slot, unsigned pin)
{
	(void)slot;
	(void)pin;
	return -1;
}
static const struct qt_pci_host no_interrupts = {
	.name = "sabre", .read = qt_linear_read, .write = qt_linear_write, .config = 0x1fe01000000,
	.mem = { .cpu = 0x1ff20000000, .bus = 0x20000000, .size = 0x40000000 },
	.io = { .cpu = 0x1fe02001000, .bus = 0x1000, .size = 0xf000 }, .line = unconnected,
};
static const struct qt_board no_line = {
	.name = "sun4u", .qemu = "sparc64", .machine = "sun4u", .ram_size = 64 << 20, .private_ram = true,
	.pci = &no_interrupts,
};

#define WIRE	.links = { "wire" }, .args = QT_LIST("-netdev", "socket,id=wire,fd={link:wire}", CARD("wire", "1"))
#define ONE	.board = &sun4u, WIRE
#define TWO	.board = &sun4u, .links = { "wire", "wire2" }, .args = QT_LIST( \
	"-netdev", "socket,id=wire,fd={link:wire}", CARD("wire", "1"), \
	"-netdev", "socket,id=wire2,fd={link:wire2}", CARD("wire2", "2"))

const struct qt_case qt_cases[] = {
	{ .name = "ethernet", ONE, .run = ethernet },
	{ .name = "sun4v", .board = &sun4v, WIRE, .run = ethernet },
	{ .name = "two", TWO, .run = two },
	{ .name = "filter", ONE, .run = filter },
	{ .name = "link", ONE, .run = link_state },
	{ .name = "damage", ONE, .run = damage },
	{ .name = "too-long", ONE, .run = too_long },
	{ .name = "recovery", ONE, .run = recovery },
	{ .name = "refused", ONE, .run = refused },
	{ .name = "no-interrupt", .board = &no_line, WIRE, .run = no_interrupt },
	{0}
};
