/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_gem against QEMU's "sungem" on a Power Macintosh, with the test at the
 * other end of the wire.
 */
#include <udi.h>
#define UDI_PHYSIO_VERSION 0x101
#define UDI_NIC_VERSION 0x101
#include <udi_physio.h>
#include <udi_nic.h>
#include "checks/nic.h"
#include "qt_nic.h"
#include "sungem_hw.h"

/* ---- the machine --------------------------------------------------------- */

/* The bridge sends pin A of slot n to one of four inputs of the OpenPIC. */
static int unin_line(unsigned slot, unsigned pin)
{
	return 0x1b + (int)((slot + pin - 1) & 3);
}

/* With a G4, slots are on the Uni-N's PCI bus. qemu-system-ppc64 gives the
 * machine a 970 and one bus behind a U3. QEMU takes PC-style configuration
 * addresses on both. */
static const struct qt_pci_host unin_pci = {
	.name = "uni-north", .read = qt_pair_read, .write = qt_pair_write, .config = 0xf2800000, .data = 0xf2c00000,
	.mem = { .cpu = 0x80000000, .bus = 0x80000000, .size = 0x10000000 },
	.io = { .cpu = 0xf2001000, .bus = 0x1000, .size = 0xf000 }, .line = unin_line,
};
static const struct qt_pci_host u3_pci = {
	.name = "u3", .read = qt_pair_read, .write = qt_pair_write, .config = 0xf0800000, .data = 0xf0c00000,
	.mem = { .cpu = 0x80000000, .bus = 0x80000000, .size = 0x10000000 },
	.io = { .cpu = 0xf2001000, .bus = 0x1000, .size = 0xf000 }, .line = unin_line,
};
static const struct qt_board mac99 = {
	.name = "mac99", .qemu = "ppc", .machine = "mac99", .ram_size = 64 << 20, .pci = &unin_pci,
	.intercept = { .path = "/machine/unattached/device[8]/pic" },
};
static const struct qt_board mac99_64 = {
	.name = "mac99", .qemu = "ppc64", .machine = "mac99", .ram_size = 64 << 20, .pci = &u3_pci,
	.intercept = { .path = "/machine/unattached/device[4]/pic" },
};

/* ---- helpers ------------------------------------------------------------- */

#define NIC1	"00:01.0"
#define NIC2	"00:05.0"	/* on the same interrupt line */
static const uint8_t mac1[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static const uint8_t mac2[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 };

static uint64_t at(unsigned slot, unsigned offset)
{
	return (qt_pci_read(slot << 3, 0x10, 4) & ~0xfu) + offset;
}
static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(at(1, offset), 4, QT_LITTLE); }
static void set_reg(unsigned offset, uint32_t v) { qt_write(at(1, offset), 4, QT_LITTLE, v); }

static udi_nic_info_cb_t info(void)
{
	udi_nic_info_cb_t i;

	memset(&i, 0, sizeof i);
	if (qt_nic_info(0, &i, false) != UDI_OK)
		qt_fatal("no statistics from the driver");
	return i;
}

static bool start(void)
{
	return qt_check(qt_bound("udi_gem") == 1, "the driver is bound") && nic_ready(mac1);
}

static bool both_ways(unsigned number)
{
	nic_send("wire1", mac1, 500, number);
	return nic_in(mac1, 500, number, 0) && nic_out("wire1", mac1, 500, number + 1);
}

/* The chip, seen from outside, does nothing any more. */
static bool off(unsigned slot)
{
	return !(qt_read(at(slot, GEM_TXMAC_CFG), 4, QT_LITTLE) & 1) && !(qt_read(at(slot, GEM_RXMAC_CFG), 4, QT_LITTLE) & 1) &&
	       !(qt_read(at(slot, GEM_TX_CFG), 4, QT_LITTLE) & 1) && !(qt_read(at(slot, GEM_RX_CFG), 4, QT_LITTLE) & 1) &&
	       (qt_read(at(slot, GEM_MASK), 4, QT_LITTLE) & 0x7ffff) == 0x7ffff;
}

static void check_stopped(unsigned slot, const uint8_t *mac)
{
	unsigned i, good = 0;

	for (i = 0; i < 3; i++)
		good += qt_read(at(slot, GEM_ADDR(i)), 4, QT_LITTLE) == ((unsigned)mac[4 - 2 * i] << 8 | mac[5 - 2 * i]);
	qt_check(off(slot), "the chip in slot %u is off", slot);
	qt_check(good == 3, "and has its address back");
}

/* ---- frames -------------------------------------------------------------- */

static void ethernet(void)
{
	unsigned long interrupts;
	udi_nic_info_cb_t i;
	uint8_t f[NIC_MAX + 4], got[2048];
	int len;

	if (!start())
		return;
	i = info();
	qt_check(i.link_is_active && i.link_mbps == 100 && i.is_full_duplex, "the PHY has 100 Mbit/s full duplex: %u, %u",
		 i.link_mbps, i.is_full_duplex);
	/* Without interrupts everything waits for the tick: too slow to go on. */
	interrupts = qt_interrupts(NIC1);
	qt_check(nic_out("wire1", mac1, 100, 302), "a frame sent");
	if (!qt_check(QT_WAIT(qt_interrupts(NIC1) > interrupts, 100), "with an interrupt"))
		return;
	interrupts = qt_interrupts(NIC1);
	nic_exchange("wire1", mac1, 0);
	interrupts = qt_interrupts(NIC1) - interrupts;
	/* one often tells of a frame each way */
	qt_check(interrupts > 425, "%lu interrupts", interrupts);

	/* The model does not pad. The buffers have held longer frames. */
	nic_frame(f, nic_peer, mac1, 20, 301);
	mk_nic_tx(0, f, 20);
	memset(f + 20, 0, 40);
	len = (int)qt_receive_frame("wire1", got, sizeof got, 1000);
	qt_check(len == 60 && !memcmp(f, got, 60), "20 bytes are padded with zeroes: %d", len);

	/* 1518 bytes with a VLAN tag, the longest that Ethernet has */
	nic_frame(f, mac1, nic_peer, sizeof f, 300);
	f[12] = 0x81;
	f[13] = 0x00;
	qt_send_frame("wire1", f, sizeof f);
	len = nic_take(got, sizeof got, 1000);
	qt_check(len == sizeof f && !memcmp(f, got, sizeof f), "a tagged frame of 1518 bytes received: %d", len);

	i = info();
	qt_check(i.tx_packets == 1 + 25 + 400 + 1 && i.rx_packets == 23 + 1 + 1 + 400 + 1 && !i.tx_errors && !i.rx_errors &&
		 !i.tx_discards, "the driver counts %u sent, %u received and no error", i.tx_packets, i.rx_packets);
	nic_flood("wire1", mac1, 0);
	nic_unbind("udi_gem", "wire1", mac1);
	check_stopped(1, mac1);
}

/* The receive ring runs dry while interrupts are kept back, more than once.
 * The model does not lose a frame: they wait outside. */
static void dry(void)
{
	unsigned round, i, good = 0;

	if (!start())
		return;
	for (round = 0; round < 5; round++) {
		qt_hold_interrupts(true);
		for (i = 0; i < 40; i++)
			nic_send("wire1", mac1, 200 + i, 100 * round + i);
		qt_check(QT_WAIT(reg(GEM_STAT2) & GEM_INT_NO_RXBUF, 100), "no free descriptor");
		qt_hold_interrupts(false);
		for (i = 0; i < 40; i++)
			good += nic_in(mac1, 200 + i, 100 * round + i, 0);
	}
	qt_check(good == 200, "%u of 200 frames arrive in the end", good);
	qt_check(info().rx_overrun >= 5, "%u times without a buffer", info().rx_overrun);
	qt_check(both_ways(900), "frames pass");
	qt_unbind("udi_gem");
}

/* Two cards on one interrupt line. */
static void two(void)
{
	const uint8_t *const mac[2] = { mac1, mac2 };
	const char *const wire[2] = { "wire1", "wire2" }, *const name[2] = { NIC1, NIC2 };
	uint8_t f[NIC_MAX], got[2048];
	unsigned long before[2];
	unsigned k, n, size, nic[2] = { 9, 9 }, sent = 0, received = 0;

	if (!qt_check(qt_bound("udi_gem") == 2, "two cards are bound") ||
	    !qt_check(QT_WAIT(mk_nic_count() == 2 && mk_nic_link(0) == 1 && mk_nic_link(1) == 1, 20000), "two links are up"))
		return;
	for (n = 0; n < 2; n++)		/* the client numbers them as they come */
		for (k = 0; k < 2 && !mk_nic_mac((int)n, got); k++)
			if (!memcmp(got, mac[k], 6))
				nic[k] = n;
	if (!qt_check(nic[0] + nic[1] == 1, "each has its own address"))
		return;
	for (k = 0; k < 200; k++) {
		size = 60 + k * 53 % 1455;
		for (n = 0; n < 2; n++) {
			nic_frame(f, nic_peer, mac[n], size, 2 * k + n);
			mk_nic_tx((int)nic[n], f, size);
			nic_send(wire[n], mac[n], size, 5000 + 2 * k + n);
		}
		for (n = 0; n < 2; n++) {
			nic_frame(f, nic_peer, mac[n], size, 2 * k + n);
			sent += qt_receive_frame(wire[n], got, sizeof got, 1000) == size && !memcmp(f, got, size);
			nic_frame(f, mac[n], nic_peer, size, 5000 + 2 * k + n);
			memset(got, 0, sizeof got);
			QT_WAIT(mk_nic_rx((int)nic[n], got, sizeof got), 1000);
			received += !memcmp(f, got, size);
		}
	}
	qt_check(sent == 400 && received == 400, "%u and %u of 400 frames at the right place", sent, received);
	for (n = 0; n < 2; n++) {
		qt_run(1000);
		before[0] = qt_interrupts(name[0]);
		before[1] = qt_interrupts(name[1]);
		for (k = 0; k < 20; k++)
			nic_send(wire[n], mac[n], 100, 9000 + k);
		for (k = 0; k < 20; k++)
			QT_WAIT(mk_nic_rx((int)nic[n], got, sizeof got), 1000);
		qt_check(qt_interrupts(name[n]) > before[n] && qt_interrupts(name[!n]) == before[!n],
			 "%s claims its interrupts, %s does not", name[n], name[!n]);
	}
	qt_unbind("udi_gem");
	check_stopped(1, mac1);
	check_stopped(5, mac2);
}

/* ---- the client's requests ----------------------------------------------- */

static unsigned next_number = 20000;

/* Whether a frame to this address gets through, with a marker behind it. */
static bool passes(const uint8_t *to, const uint8_t *mac)
{
	uint8_t f[NIC_MAX], got[2048] = { 0 };
	unsigned number = next_number;

	next_number += 2;
	nic_send("wire1", to, 100, number);
	nic_send("wire1", mac, 100, number + 1);
	nic_frame(f, to, nic_peer, 100, number);
	if (nic_take(got, sizeof got, 1000) == 100 && !memcmp(f, got, 100))
		return nic_in(mac, 100, number + 1, 0);
	nic_frame(f, mac, nic_peer, 100, number + 1);
	if (memcmp(f, got, 100))
		qt_fatal("neither the frame nor the marker behind it arrived");
	return false;
}

static bool ctrl(unsigned command, void *data, unsigned size, unsigned indicator, unsigned expected)
{
	uint8_t copy[260 * 6];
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
	uint8_t c[6] = { 0x01, 0x00, 0x5e, 0x7f, 0xff, 0xfa }, mac[6], other[6], got[6], many[260 * 6];
	uint8_t f[NIC_MAX], wire[2048];
	udi_nic_info_cb_t i;
	unsigned k, bins = 0;

	memcpy(mac, mac1, 6);
	if (!start())
		return;
	memcpy(other, mac, 6);
	other[5] ^= 1;
	qt_check(!passes(a, mac) && !passes(other, mac), "no groups and no other stations at first");
	qt_check(ctrl(UDI_NIC_ADD_MULTI, a, 6, 0, UDI_OK) && passes(a, mac) && !passes(b, mac), "one group");
	memcpy(many, b, 6);
	memcpy(many + 6, a, 6);
	memcpy(many + 12, b, 6);
	if (qt_fault("changed-group"))
		many[13] ^= 0x10;
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, 18, 1, UDI_OK) && passes(a, mac) && passes(b, mac) && !passes(c, mac),
		 "two groups, not a third");
	memcpy(many, a, 6);
	memcpy(many + 6, b, 6);
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 12, 1, UDI_OK) && !passes(a, mac) && passes(b, mac), "one less");
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(c, mac) && !passes(other, mac),
		 "all groups");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && passes(b, mac),
		 "not all, but still the one");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(other, mac), "everything");
	qt_check(ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && !passes(other, mac), "no longer");
	for (k = 0; k < 260; k++) {
		memcpy(many + 6 * k, a, 6);
		many[6 * k + 4] = (uint8_t)(k >> 8);
		many[6 * k + 5] = (uint8_t)(k + 2);
	}
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, 6 * 64, 0, UDI_OK) && !passes(c, mac), "64 groups, not another one");
	for (k = 0; k < 64; k++)
		bins += passes(many + 6 * k, mac);
	qt_check(bins == 64, "%u of them pass", bins);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, sizeof many, 0, UDI_OK) && (reg(GEM_RXMAC_CFG) & GEM_RXMAC_GROUPS) &&
		 passes(c, mac) && passes(many + 259 * 6, mac), "more than the hash is good for: all");
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 6, 1, UDI_OK) && !passes(c, mac) && !passes(a, mac), "none");

	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other) && !passes(mac, other),
		 "another station address");
	qt_check(ctrl(UDI_NIC_GET_CURR_MAC, got, 6, 0, UDI_OK) && !memcmp(got, other, 6) &&
		 ctrl(UDI_NIC_GET_FACT_MAC, got, 6, 0, UDI_OK) && !memcmp(got, mac, 6), "both are known");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, mac, 5, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_ADD_MULTI, a, 6, 2, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_BAD_RXPKT, NULL, 0, 0, UDI_STAT_NOT_SUPPORTED) && passes(other, other),
		 "nonsense is refused and changes nothing");
	set_reg(GEM_JAM, 0);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, b, 6, 0, UDI_OK) && ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) &&
		 QT_WAIT(reg(GEM_JAM) == 4, 100), "a reset sets the chip up again");
	qt_run(5000);
	qt_check(passes(b, other) && !passes(a, other), "address and group survive it");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, mac, 6, 0, UDI_OK) && nic_out("wire1", mac, 200, 1), "the old address");

	/* disabled with frames under way, and enabled again */
	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, mac, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
		nic_send("wire1", mac, 1000, 50 + k);
	}
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(off(1), 1000), "disabled");
	qt_run(2000000);
	qt_check(off(1), "and it stays off");
	while (qt_receive_frame("wire1", wire, sizeof wire, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (mk_nic_rx(0, f, sizeof f) > 0)
		;
	qt_check(both_ways(60), "frames pass");
	i = info();
	qt_check(i.interface_is_active && !i.rx_errors, "no receive error");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other), "the other address again");
	nic_unbind("udi_gem", "wire1", other);
	check_stopped(1, mac);
}

/* ---- the link ------------------------------------------------------------ */

/* All registers of the PHY read as v for one look of the driver at the link:
 * each takes a look whether the bus is ready, and one at the value. */
static void phy_says(unsigned v, unsigned reads)
{
	qt_inject(NIC1, 0, GEM_MIF_FRAME, GEM_MIF_DONE | v, reads);
}

#define MODE_BITS	(GEM_TXMAC_NO_CARRIER | GEM_TXMAC_NO_COLL | GEM_TXMAC_EXTEND | 1)

static void link_state(void)
{
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;

	if (!start())
		return;
	if (!qt_fault("link-stays"))
		qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"nic1\", \"up\": false}}");
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "the client learns that the link is down");
	i = info();
	qt_check(!i.link_is_active && !i.link_mbps, "no speed without it");
	nic_frame(f, nic_peer, mac1, 600, 1);
	qt_check(!mk_nic_tx(0, f, 600), "a frame waits");
	qt_check(!qt_receive_frame("wire1", got, sizeof got, 3000), "and does not leave");
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"nic1\", \"up\": true}}");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "the link is back");
	qt_check(qt_receive_frame("wire1", got, sizeof got, 1000) == 600 && !memcmp(f, got, 600), "with the frame");

	phy_says(BMSR_LINK | BMSR_AUTO_DONE | AN_10_HALF, 8);
	qt_check(QT_WAIT(!qt_injections_left(), 1000) && QT_WAIT((reg(GEM_TXMAC_CFG) & MODE_BITS) == 1, 100) &&
		 (reg(GEM_XIF_CFG) & (GEM_XIF_NO_ECHO | GEM_XIF_GMII)) == GEM_XIF_NO_ECHO, "10 Mbit/s half duplex");
	i = info();
	qt_check(i.link_is_active && i.link_mbps == 10 && !i.is_full_duplex, "the client knows: %u", i.link_mbps);
	qt_check(QT_WAIT((reg(GEM_TXMAC_CFG) & MODE_BITS) == (GEM_TXMAC_NO_CARRIER | GEM_TXMAC_NO_COLL | 1), 1000) &&
		 !(reg(GEM_XIF_CFG) & GEM_XIF_NO_ECHO), "and full duplex again");
	i = info();
	qt_check(i.link_mbps == 100 && i.is_full_duplex, "with 100 Mbit/s");
	qt_run(5000);
	qt_check(both_ways(3), "frames pass");

	phy_says(BMSR_LINK, 8);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 1000), "no link while the PHY negotiates");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 1000), "and then there is");

	/* A gigabit PHY, which the driver recognizes when it is enabled. It
	 * reads 4 registers then, corrects 2 or 3, and looks at the link. */
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(off(1), 1000), "disabled");
	phy_says(BMSR_LINK | BMSR_AUTO_DONE | BMSR_EXTENDED | GBCR_1000_FULL | GBSR_1000_FULL, 8 + 2 + 12);
	qt_check(qt_nic_enable(0) == UDI_OK && !qt_injections_left(), "enabled with a gigabit PHY");
	i = info();
	qt_check(i.link_mbps == 1000 && i.is_full_duplex && (reg(GEM_XIF_CFG) & GEM_XIF_GMII) && reg(GEM_SLOT_TIME) == 64,
		 "1000 Mbit/s full duplex");
	qt_check(both_ways(5), "frames pass");
	qt_check(QT_WAIT(!(reg(GEM_XIF_CFG) & GEM_XIF_GMII), 2000), "back to 100");
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(off(1), 1000), "disabled");
	phy_says(BMSR_LINK | BMSR_AUTO_DONE | BMSR_EXTENDED | GBSR_1000_HALF, 8 + 3 + 12);
	qt_check(qt_nic_enable(0) == UDI_OK && !qt_injections_left(), "enabled once more");
	i = info();
	qt_check(i.link_mbps == 1000 && !i.is_full_duplex && (reg(GEM_TXMAC_CFG) & MODE_BITS) == (GEM_TXMAC_EXTEND | 1) &&
		 (reg(GEM_RXMAC_CFG) & GEM_RXMAC_EXTEND) && reg(GEM_SLOT_TIME) == 512, "1000 Mbit/s half duplex");
	qt_check(QT_WAIT(!(reg(GEM_XIF_CFG) & GEM_XIF_GMII), 2000), "back to 100");
	qt_run(5000);
	qt_check(both_ways(7), "frames pass");

	/* The driver waits 10 ms for the DMA before it resets the chip. */
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(off(1), 5), "a reset begins");
	nic_unbind("udi_gem", "wire1", mac1);
	check_stopped(1, mac1);
}

/* ---- errors -------------------------------------------------------------- */

/* The driver believes nothing that a descriptor says. */
static void damage(void)
{
	static const struct {
		const char *what;
		unsigned word;
		uint32_t clear, set;
	} cases[] = {
		{ "a length of 32767", 0, 0, 0x7fff0000 },
		{ "a length of 1523", 0, 0x7fff0000, 1523 << 16 },
		{ "a length of 17", 0, 0x7fff0000, 17 << 16 },
		{ "no length", 0, 0x7fff0000, 0 },
		{ "the chip as its owner", 0, 0, GD_RX_OWN },
		{ "a bad checksum", 1, 0, GD_RX_BAD },
	};
	unsigned k, i, n;
	uint32_t *ring, *found = NULL;

	if (!start())
		return;
	for (k = 0; k < 3 * sizeof cases / sizeof *cases; k++) {
		const unsigned c = k % (sizeof cases / sizeof *cases);

		qt_hold_interrupts(true);
		nic_send("wire1", mac1, 300, 100 + k);
		if (!QT_WAIT(reg(GEM_STAT2) & GEM_INT_RX, 100))
			qt_fatal("no frame arrived");
		/* Its descriptor is the one before GEM_RX_DONE. */
		ring = qt_ram(reg(GEM_RX_RING), 32 * 16);
		for (i = n = 0; i < 32; i++)
			n += !(ring[4 * i] & GD_RX_OWN);
		found = ring + 4 * ((reg(GEM_RX_DONE) + 31) % 32);
		if (n > 4 || *found >> 16 != 304)
			qt_fatal("the descriptor is %08x", *found);
		if (!qt_fault("good-status"))
			found[cases[c].word] = (found[cases[c].word] & ~cases[c].clear) | cases[c].set;
		qt_hold_interrupts(false);
		nic_send("wire1", mac1, 300, 200 + k);
		qt_check(nic_in(mac1, 300, 200 + k, 0) && info().rx_errors == k + 1, "a frame with %s is dropped",
			 cases[c].what);
	}
	qt_check(info().rx_packets == k, "the others arrived");
	qt_unbind("udi_gem");
}

static void too_long(void)
{
	uint8_t f[4000];

	if (!start())
		return;
	nic_frame(f, mac1, nic_peer, sizeof f, 1);
	qt_send_frame("wire1", f, 1519);
	qt_send_frame("wire1", f, 1600);
	qt_send_frame("wire1", f, sizeof f);
	nic_send("wire1", mac1, NIC_MAX, 2);
	qt_check(nic_in(mac1, NIC_MAX, 2, 0), "only the frame of 1514 bytes arrives");
	qt_unbind("udi_gem");
}

/* The driver has set the chip up again, and frames pass. */
static void check_reset(const char *what, unsigned number)
{
	qt_check(QT_WAIT(reg(GEM_JAM) == 4, 2000), "%s resets the chip", what);
	qt_run(5000);
	qt_check(both_ways(number), "frames pass");
	qt_run(600000);			/* the next tick allows another reset */
	set_reg(GEM_JAM, 0);
}

static void recovery(void)
{
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	unsigned k;

	if (!start())
		return;
	set_reg(GEM_JAM, 0);		/* until the driver sets the chip up */

	/* What the chip reports in its status register. The model has none of it. */
	qt_inject(NIC1, 0, GEM_STAT, GEM_INT_PCI | GEM_INT_RX, 1);
	nic_send("wire1", mac1, 100, 1);
	check_reset("a PCI error", 10);
	qt_inject(NIC1, 0, GEM_STAT, GEM_INT_RX_TAG | GEM_INT_RX, 1);
	nic_send("wire1", mac1, 100, 2);
	check_reset("a garbled FIFO", 20);
	while (nic_take(got, sizeof got, 10) > 0)
		;

	/* The model confuses mask and status of the MACs: writing the mask
	 * raises the interrupt. */
	i = info();
	qt_inject(NIC1, 0, GEM_RXMAC_STAT, GEM_RXMAC_OVERFLOW, 1);
	set_reg(GEM_RXMAC_MASK, reg(GEM_RXMAC_MASK));
	check_reset("a receive overflow", 30);
	qt_check(info().rx_overrun == i.rx_overrun + 1, "and is counted");
	qt_inject(NIC1, 0, GEM_TXMAC_STAT, GEM_TXMAC_UNDERRUN, 1);
	set_reg(GEM_TXMAC_MASK, reg(GEM_TXMAC_MASK));
	qt_run(5000);
	qt_check(!qt_injections_left() && info().tx_underrun == 1 && info().tx_errors == 1 && !reg(GEM_JAM),
		 "an underrun is counted, without a reset");

	/* ring indices that cannot be */
	nic_frame(f, nic_peer, mac1, 100, 3);
	qt_inject(NIC1, 0, GEM_TX_DONE, 0x1fff, 1);
	mk_nic_tx(0, f, 100);
	qt_check(qt_receive_frame("wire1", got, sizeof got, 1000) == 100, "a frame leaves");
	check_reset("a transmit index of 8191", 40);
	k = (reg(GEM_TX_DONE) + 2) % 32;
	qt_inject(NIC1, 0, GEM_TX_DONE, k, 1);
	mk_nic_tx(0, f, 100);
	qt_check(qt_receive_frame("wire1", got, sizeof got, 1000) == 100, "a frame leaves");
	check_reset("a transmit index ahead of the ring", 50);
	qt_inject(NIC1, 0, GEM_RX_DONE, 32, 1);
	nic_send("wire1", mac1, 100, 4);
	check_reset("a receive index of 32", 60);
	/* the model has taken one more than that when the driver asks */
	qt_inject(NIC1, 0, GEM_RX_DONE, (reg(GEM_RX_DONE) + 31) % 32, 1);
	nic_send("wire1", mac1, 100, 4);
	check_reset("a receive index behind the driver's", 65);

	/* An error that stays: two resets, and more with the ticks */
	i = info();
	qt_inject(NIC1, 0, GEM_RX_DONE, 0xffff, 3);
	nic_send("wire1", mac1, 100, 5);
	qt_check(QT_WAIT(!qt_injections_left(), 3000) && QT_WAIT(reg(GEM_JAM) == 4, 1000), "an error that stays for a while");
	qt_run(1000000);
	while (nic_take(got, sizeof got, 10) > 0)
		;
	qt_check(both_ways(75), "frames pass");

	/* a transmitter that stands still */
	i = info();
	set_reg(GEM_TXMAC_CFG, reg(GEM_TXMAC_CFG) & ~1u);
	mk_nic_tx(0, f, 100);
	mk_nic_tx(0, f, 100);
	qt_check(!qt_receive_frame("wire1", got, sizeof got, 1000), "the transmitter stands still");
	qt_check(QT_WAIT(reg(GEM_TXMAC_CFG) & 1, 5000), "the driver notices");
	qt_run(5000);
	qt_check(info().tx_discards == i.tx_discards + 2, "two frames are lost");
	qt_check(both_ways(80), "the next one is not");

	/* A MAC that does not stop is what the reset is for: one read of its
	 * configuration, then 51 rounds of 100. */
	for (k = 0; k < 2; k++) {
		const unsigned r = k ? GEM_RXMAC_CFG : GEM_TXMAC_CFG;

		set_reg(GEM_JAM, 0);
		qt_inject(NIC1, 0, r, reg(r) | GEM_MAC_ENABLE, 1 + 5100);
		qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK &&
			 QT_WAIT(reg(GEM_JAM) == 4 || mk_nic_link(0) == 0, 1000) && mk_nic_link(0) == 1 && !qt_injections_left(),
			 "a %s that does not stop is reset", k ? "receiver" : "transmitter");
		qt_run(5000);
		qt_check(both_ways(84 + 2 * k), "frames pass");
	}

	/* a reset that takes too long the first time: 51 rounds of 100 reads */
	qt_inject(NIC1, 0, GEM_RESET, GEM_RESET_BOTH, 5200);
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 0, 1000),
		 "a chip that does not reset is down");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "until it does");
	qt_run(5000);
	qt_check(both_ways(90), "frames pass");
	nic_unbind("udi_gem", "wire1", mac1);
	check_stopped(1, mac1);
}

/* ---- bind ---------------------------------------------------------------- */

static void refused(void)
{
	uint32_t address[3];
	unsigned i;

	if (!start())
		return;
	qt_unbind("udi_gem");
	for (i = 0; i < 3; i++) {
		address[i] = reg(GEM_ADDR(i));
		set_reg(GEM_ADDR(i), 0);
	}
	qt_rescan();
	qt_check(!qt_bound("udi_gem"), "a chip without an address is refused");
	for (i = 0; i < 3; i++)
		set_reg(GEM_ADDR(i), address[i]);
	set_reg(GEM_ADDR(2), address[2] | 0x100);
	qt_rescan();
	qt_check(!qt_bound("udi_gem"), "one with a group's address, too");
	set_reg(GEM_ADDR(2), address[2]);

	phy_says(0xffff, 32 * 3 * 2);
	qt_rescan();
	qt_check(!qt_bound("udi_gem") && !qt_injections_left(), "one without a PHY");
	qt_inject(NIC1, 0, GEM_MIF_FRAME, 0, 5100);
	qt_rescan();
	qt_check(!qt_bound("udi_gem") && !qt_injections_left(), "one whose management bus hangs");
	qt_inject(NIC1, 0, GEM_RESET, GEM_RESET_BOTH, 5100);
	qt_rescan();
	qt_check(!qt_bound("udi_gem") && !qt_injections_left(), "one that does not reset");

	qt_inject(NIC1, 0, GEM_CFG, 0, 1);
	qt_rescan();
	start();
	qt_check(reg(GEM_CFG) == (GEM_CFG_TX_LIMIT(2) | GEM_CFG_RX_LIMIT(8)), "a chip without long bursts gets short ones");
	qt_check(both_ways(1), "frames pass");
	qt_unbind("udi_gem");
	qt_rescan();
	start();
	qt_check(reg(GEM_CFG) & GEM_CFG_BURST, "and another one long ones");
	qt_check(both_ways(3), "frames pass");
	qt_unbind("udi_gem");
}

/* The PHY of later machines has the address 1. */
static void phy_address(void)
{
	if (!start())
		return;
	qt_check((reg(GEM_MIF_FRAME) & 0xffff) != 0xffff, "the PHY answers at address 1");
	qt_check(both_ways(1), "frames pass");
	qt_unbind("udi_gem");
}

/* ---- the cases ----------------------------------------------------------- */

#define CARD1	"-netdev", "socket,id=net1,fd={link:wire1}", \
		"-device", "sungem,id=nic1,addr=1,netdev=net1,mac=52:54:00:12:34:56"
#define ONE	.links = { "wire1" }, .args = QT_LIST(CARD1)

const struct qt_case qt_cases[] = {
	{ .name = "ppc", .board = &mac99, ONE, .run = ethernet },
	{ .name = "ppc64", .board = &mac99_64, ONE, .run = ethernet },
	{ .name = "dry", .board = &mac99, ONE, .run = dry },
	{ .name = "two", .board = &mac99, .links = { "wire1", "wire2" }, .run = two,
	  .args = QT_LIST(CARD1, "-netdev", "socket,id=net2,fd={link:wire2}",
			  "-device", "sungem,id=nic2,addr=5,netdev=net2,mac=52:54:00:12:34:57") },
	{ .name = "filter", .board = &mac99, ONE, .run = filter },
	{ .name = "link", .board = &mac99, ONE, .run = link_state },
	{ .name = "damage", .board = &mac99, ONE, .run = damage },
	{ .name = "too-long", .board = &mac99, ONE, .run = too_long },
	{ .name = "recovery", .board = &mac99, ONE, .run = recovery },
	{ .name = "refused", .board = &mac99, ONE, .run = refused },
	{ .name = "phy-address", .board = &mac99, .links = { "wire1" }, .run = phy_address,
	  .args = QT_LIST("-netdev", "socket,id=net1,fd={link:wire1}",
			  "-device", "sungem,id=nic1,addr=1,netdev=net1,mac=52:54:00:12:34:56,phy_addr=1") },
	{0}
};
