/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ftgmac100 against the Ethernet MACs of QEMU's Aspeed boards, with the
 * test at the other end of each wire. The AST2400 and AST2500 have the PHY
 * behind the MAC, the AST2600 behind the "aspeed-mmi" MDIO controllers.
 */
#include <stdio.h>
#include <udi.h>
#define UDI_PHYSIO_VERSION 0x101
#define UDI_NIC_VERSION 0x101
#include <udi_physio.h>
#include <udi_nic.h>
#include "checks/nic.h"
#include "qt_nic.h"
#include "ftgmac100_hw.h"

/* ---- boards -------------------------------------------------------------- */

/* The AST2400 and AST2500 have the MACs in the same place. Interrupts are the
 * inputs of their VIC. */
#define AST24_ETH1	0x1e660000
static const struct qt_device ast2400_eth1 = {
	.name = "eth1", .compatible = { "aspeed,ast2400-mac", "faraday,ftgmac100" },
	.regs = { { .base = AST24_ETH1, .size = 0x180, .widths = 4 } }, .irqs = { QT_LINE(2) },
};
static const struct qt_device ast2500_eth1 = {
	.name = "eth1", .compatible = { "aspeed,ast2500-mac", "faraday,ftgmac100" },
	.regs = { { .base = AST24_ETH1, .size = 0x180, .widths = 4 } }, .irqs = { QT_LINE(2) },
};

/* An interrupt line that eth1 shares with a device that the test plays. */
static bool other_device;
static bool shared_line(void)
{
	return other_device ||
	       qt_read(AST24_ETH1 + FT_ISR, 4, QT_LITTLE) & qt_read(AST24_ETH1 + FT_IER, 4, QT_LITTLE);
}
static const struct qt_device ast2400_shared = {
	.name = "eth1", .compatible = { "aspeed,ast2400-mac", "faraday,ftgmac100" },
	.regs = { { .base = AST24_ETH1, .size = 0x180, .widths = 4 } }, .irqs = { QT_ASSERTED(shared_line) },
};

#define AST2600_ETH(n, mac, mdio, line) {									\
	.name = "eth" #n, .compatible = { "aspeed,ast2600-mac", "faraday,ftgmac100" },				\
	.regs = { { .base = (mac), .size = 0x180, .widths = 4 }, { .base = (mdio), .size = 8, .widths = 4 } },	\
	.irqs = { QT_LINE(line) } }
static const struct qt_device ast2600_eth1 = AST2600_ETH(1, 0x1e660000, 0x1e650000, 2);
static const struct qt_device ast2600_eth2 = AST2600_ETH(2, 0x1e680000, 0x1e650008, 3);
static const struct qt_device ast2600_eth3 = AST2600_ETH(3, 0x1e670000, 0x1e650010, 32);
static const struct qt_device ast2600_eth4 = AST2600_ETH(4, 0x1e690000, 0x1e650018, 33);
/* The case "refused-mdio" takes register sets from it. */
static struct qt_device ast2600_changing = AST2600_ETH(1, 0x1e660000, 0x1e650000, 2);

static const struct qt_board palmetto = {
	.name = "palmetto-bmc", .qemu = "arm", .machine = "palmetto-bmc",
	.ram_base = 0x40000000, .ram_size = 256 << 20, .intercept = { .path = "/machine/soc/vic" },
};
static const struct qt_board ast2500_evb = {
	.name = "ast2500-evb", .qemu = "arm", .machine = "ast2500-evb",
	.ram_base = 0x80000000, .ram_size = 512 << 20, .intercept = { .path = "/machine/soc/vic" },
};
static const struct qt_board ast2600_evb = {
	.name = "ast2600-evb", .qemu = "arm", .machine = "ast2600-evb",
	.ram_base = 0x80000000, .ram_size = 1024 << 20, .intercept = { .path = "/machine/soc/a7mpcore/gic" },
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

/* QEMU numbers the wires and addresses in the order of the MACs. */
static const uint8_t *mac_of(unsigned n)
{
	static const uint8_t mac[4][6] = {
		{ 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 }, { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 },
		{ 0x52, 0x54, 0x00, 0x12, 0x34, 0x58 }, { 0x52, 0x54, 0x00, 0x12, 0x34, 0x59 }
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

/* Bound, unless the case expects otherwise. */
static bool start(const uint8_t *mac)
{
	return qt_check(qt_bound("ftgmac100") == 1, "the driver is bound") && nic_ready(mac);
}

static void check_stopped(const struct qt_device *d, const uint8_t *mac)
{
	uint32_t high = (uint32_t)mac[0] << 8 | mac[1];
	uint32_t low = (uint32_t)mac[2] << 24 | mac[3] << 16 | mac[4] << 8 | mac[5];

	qt_check(!(reg(d, FT_MACCR) & 0xf) && !reg(d, FT_IER), "%s is off", d->name);
	qt_check(reg(d, FT_MAC_HIGH) == high && reg(d, FT_MAC_LOW) == low, "%s has its address back", d->name);
}

/* What the model complains about: the AST2600 needs register TM (0x58), which
 * the model does not have. And QEMU offers frames that have waited all at once,
 * so that some of a flood find no free descriptor and are lost. Of frames that
 * are too long it reports each. */
static void check_complaints(bool flood, unsigned too_long)
{
	char line[256];
	unsigned tm = 0, lost = 0, cut = 0, other = 0;
	FILE *f = fopen(qt_path("guest-errors.log"), "r");

	if (f == NULL)
		qt_fatal("no guest-errors.log");
	while (fgets(line, sizeof line, f))
		if (!strcmp(line, "ftgmac100_write: Bad address at offset 0x58\n"))
			tm++;
		else if (!strcmp(line, "ftgmac100_receive: Unexpected packet\n"))
			lost++;
		else if (!strncmp(line, "ftgmac100_receive: frame too big : ", 35))
			cut++;
		else if (strncmp(line, "aspeed_timer_", 13))	/* the board, before the test */
			other++;
	fclose(f);
	qt_check(!other && !tm == !qt_case->devices[0]->regs[1].size && (flood || !lost) && cut == too_long,
		 "the model complains %u times about TM, %u about a flood, %u about the length and %u about anything else",
		 tm, lost, cut, other);
}

/* ---- each MAC with the common checks ------------------------------------- */

static void ethernet(void)
{
	const struct qt_device *d = qt_case->devices[0];
	unsigned n = d->name[3] - '1';
	const uint8_t *mac = mac_of(n);
	const char *wire = qt_case->links[n];
	unsigned long interrupts;
	udi_nic_info_cb_t i;
	uint8_t f[NIC_MAX + 4], got[2048];
	int len;

	if (!start(mac))
		return;
	i = info_of(0);
	qt_check(i.link_is_active && i.link_mbps == 1000 && i.is_full_duplex,
		 "the PHY offers 1000 Mbit/s full duplex: %u, %u", i.link_mbps, i.is_full_duplex);
	qt_check((reg(d, FT_MACCR) & (FT_MACCR_GIGA | FT_MACCR_FAST | FT_MACCR_FULL_DUPLEX)) ==
		 (FT_MACCR_GIGA | FT_MACCR_FULL_DUPLEX), "and the MAC is set to it");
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

	/* The MAC does not pad. The buffers have held longer frames. */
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
	nic_unbind("ftgmac100", wire, mac);
	check_stopped(d, mac);
	check_complaints(true, 0);
}

/* All four at once: a frame leaves where it was sent and nowhere else. */
static void four(void)
{
	uint8_t f[NIC_MAX], got[2048];
	unsigned k, n, size, at[4] = { 9, 9, 9, 9 }, sent = 0, received = 0;

	if (!qt_check(qt_bound("ftgmac100") == 4, "four MACs are bound") ||
	    !qt_check(QT_WAIT(mk_nic_count() == 4 && mk_nic_link(0) == 1 && mk_nic_link(1) == 1 &&
			      mk_nic_link(2) == 1 && mk_nic_link(3) == 1, 20000), "four links are up"))
		return;
	for (n = 0; n < 4; n++)		/* the client numbers them as they come */
		for (k = 0; k < 4 && !mk_nic_mac((int)n, got); k++)
			if (!memcmp(got, mac_of(k), 6))
				at[k] = n;
	if (!qt_check(at[0] + at[1] + at[2] + at[3] == 6, "each has its own address"))
		return;
	for (k = 0; k < 200; k++) {
		size = 60 + k * 53 % 1455;
		for (n = 0; n < 4; n++) {
			nic_frame(f, nic_peer, mac_of(n), size, 4 * k + n);
			mk_nic_tx((int)at[n], f, size);
			nic_send(qt_case->links[n], mac_of(n), size, 5000 + 4 * k + n);
		}
		for (n = 0; n < 4; n++) {
			nic_frame(f, nic_peer, mac_of(n), size, 4 * k + n);
			sent += qt_receive_frame(qt_case->links[n], got, sizeof got, 1000) == size &&
				!memcmp(f, got, size);
			nic_frame(f, mac_of(n), nic_peer, size, 5000 + 4 * k + n);
			memset(got, 0, sizeof got);
			QT_WAIT(mk_nic_rx((int)at[n], got, sizeof got), 1000);
			received += !memcmp(f, got, size);
		}
	}
	qt_check(sent == 800 && received == 800, "%u and %u of 800 frames at the right place", sent, received);
	for (n = 0; n < 4; n++)
		qt_check(qt_interrupts(qt_case->devices[n]->name) >= 200 && !qt_available(qt_case->links[n]),
			 "%s: %lu interrupts, nothing more on its wire", qt_case->devices[n]->name,
			 qt_interrupts(qt_case->devices[n]->name));
	qt_unbind("ftgmac100");
	for (n = 0; n < 4; n++)
		check_stopped(qt_case->devices[n], mac_of(n));
	check_complaints(false, 0);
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
	unsigned k, bins = 0;

	memcpy(mac, mac_of(0), 6);
	if (!start(mac))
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
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 12, 1, UDI_OK) && !passes(a, mac) && passes(b, mac),
		 "one less");
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(c, mac) &&
		 !passes(other, mac), "all groups");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && passes(b, mac),
		 "not all, but still the one");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(other, mac), "everything");
	qt_check(ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && !passes(other, mac),
		 "no longer");
	for (k = 0; k < 70; k++) {
		memcpy(many + 6 * k, a, 6);
		many[6 * k + 5] = (uint8_t)(k + 2);
	}
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, 6 * 64, 0, UDI_OK), "64 groups");
	for (k = 0; k < 64; k++)
		bins += passes(many + 6 * k, mac);
	qt_check(bins == 64, "%u of them pass", bins);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, many, sizeof many, 0, UDI_OK) && passes(c, mac) && passes(many + 69 * 6, mac),
		 "more than the hash is good for: all");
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
	set_reg(d, FT_ITC, 0);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, b, 6, 0, UDI_OK) && ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) &&
		 QT_WAIT(reg(d, FT_ITC) == FT_ITC_EACH_FRAME, 100), "a reset sets the MAC up again");
	qt_check(passes(b, other) && !passes(a, other), "address and group survive it");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, mac, 6, 0, UDI_OK) && nic_out("wire1", mac, 200, 1), "the old address");

	/* disabled with frames under way, and enabled again */
	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, mac, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
		nic_send("wire1", mac, 1000, 50 + k);
	}
	qt_check(qt_nic_disable(0) == UDI_OK, "disabled");
	qt_check(QT_WAIT(!(reg(d, FT_MACCR) & 0xf), 1000), "the MAC is off");
	qt_run(2000000);
	qt_check(!(reg(d, FT_MACCR) & 0xf) && !reg(d, FT_IER), "and stays off");
	while (qt_receive_frame("wire1", wire, sizeof wire, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (mk_nic_rx(0, f, sizeof f) > 0)
		;
	qt_check(passes(mac, mac) && nic_out("wire1", mac, 200, 2), "frames pass");
	i = info_of(0);
	qt_check(i.interface_is_active && !i.rx_errors, "no receive error");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other), "the other address again");
	nic_unbind("ftgmac100", "wire1", other);
	check_stopped(d, mac);
}

/* ---- the link ------------------------------------------------------------ */

static void link_state(void)
{
	const struct qt_device *d = qt_case->devices[0];
	const uint8_t *mac = mac_of(0);
	/* the PHY's registers all read as v, for one look of the driver */
	const bool ast2600 = d->regs[1].size;
	const unsigned set = ast2600 ? 1 : 0, offset = ast2600 ? AM_DATA : FT_PHYDATA, reads = ast2600 ? 14 : 7;
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;

	if (!start(mac))
		return;
	if (!qt_fault("link-stays"))
		qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"net1\", \"up\": false}}");
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "the client learns that the link is down");
	i = info_of(0);
	qt_check(!i.link_is_active && !i.link_mbps, "no speed without it");
	nic_frame(f, nic_peer, mac, 600, 1);
	qt_check(!mk_nic_tx(0, f, 600), "a frame waits");
	qt_check(!qt_receive_frame("wire1", got, sizeof got, 3000), "and does not leave");
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"net1\", \"up\": true}}");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "the link is back");
	qt_check(qt_receive_frame("wire1", got, sizeof got, 1000) == 600 && !memcmp(f, got, 600), "with the frame");

	qt_inject(d->name, set, offset, ast2600 ? 0x10024 : 0x0024u << 16, reads);
	qt_check(QT_WAIT(!qt_injections_left(), 1000) &&
		 QT_WAIT((reg(d, FT_MACCR) & (FT_MACCR_GIGA | FT_MACCR_FAST | FT_MACCR_FULL_DUPLEX | 0xf)) == 0xf, 100),
		 "a PHY at 10 Mbit/s half duplex slows the MAC down");
	i = info_of(0);
	qt_check(i.link_is_active && i.link_mbps == 10 && !i.is_full_duplex, "and the client knows: %u", i.link_mbps);
	qt_inject(d->name, set, offset, ast2600 ? 0x12104 : 0x2104u << 16, reads);
	qt_check(QT_WAIT(!qt_injections_left(), 1000) &&
		 QT_WAIT((reg(d, FT_MACCR) & (FT_MACCR_GIGA | FT_MACCR_FAST | FT_MACCR_FULL_DUPLEX | 0xf)) ==
			 (FT_MACCR_FAST | FT_MACCR_FULL_DUPLEX | 0xf), 100), "100 Mbit/s full duplex");
	qt_check(QT_WAIT((reg(d, FT_MACCR) & (FT_MACCR_GIGA | FT_MACCR_FAST | 0xf)) == (FT_MACCR_GIGA | 0xf), 1000),
		 "and 1000 again");
	nic_send("wire1", mac, 500, 3);
	qt_check(nic_in(mac, 500, 3, 0) && nic_out("wire1", mac, 500, 4), "frames pass");
	qt_unbind("ftgmac100");
	if (ast2600)
		check_complaints(false, 0);
}

/* ---- errors -------------------------------------------------------------- */

/* The descriptor of the only received frame, which the driver has not seen. */
static uint32_t *received(const struct qt_device *d)
{
	uint32_t *ring = qt_ram(reg(d, FT_RX_RING), 32 * 64), *found = NULL;
	unsigned i, n = 0;

	for (i = 0; i < 32; i++)
		if (ring[16 * i] & FD_RX_READY) {
			found = &ring[16 * i];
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
		uint32_t clear, set;
	} cases[] = {
		{ "a length of 16383", 0, FD_LENGTH },
		{ "a length of 1523", FD_LENGTH, 1523 },
		{ "a length of 17", FD_LENGTH, 17 },
		{ "no length", FD_LENGTH, 0 },
		{ "no beginning", FD_FIRST, 0 },
		{ "no end", FD_LAST, 0 },
		{ "a bad checksum", 0, 1u << 19 },
		{ "a receive error", 0, 1u << 18 },
		{ "an odd nibble", 0, 1u << 22 },
		{ "the mark for too long", 0, 1u << 20 },
		{ "the mark for a runt and 63 bytes", FD_LENGTH, FD_RX_RUNT | 63 },
	};
	const struct qt_device *d = qt_case->devices[0];
	const uint8_t *mac = mac_of(0);
	unsigned k;
	uint32_t *status;

	if (!start(mac))
		return;
	for (k = 0; k < sizeof cases / sizeof *cases; k++) {
		qt_hold_interrupts(true);
		nic_send("wire1", mac, 300, 100 + k);
		if (!QT_WAIT(reg(d, FT_ISR) & FT_INT_RX, 100))
			qt_fatal("no frame arrived");
		status = received(d);
		if (!qt_fault("good-length"))
			*status = (*status & ~cases[k].clear) | cases[k].set;
		qt_hold_interrupts(false);
		nic_send("wire1", mac, 300, 200 + k);
		qt_check(nic_in(mac, 300, 200 + k, 0) && info_of(0).rx_errors == k + 1, "a frame with %s is dropped",
			 cases[k].what);
	}
	qt_check(info_of(0).rx_packets == k, "the others arrived");

	/* The chip marks some short frames with a VLAN tag as runts. */
	qt_hold_interrupts(true);
	nic_send("wire1", mac, 60, 300);
	if (!QT_WAIT(reg(d, FT_ISR) & FT_INT_RX, 100))
		qt_fatal("no frame arrived");
	status = received(d);
	*status |= FD_RX_RUNT;
	qt_hold_interrupts(false);
	qt_check(nic_in(mac, 60, 300, 0) && info_of(0).rx_errors == k, "64 bytes are not a runt, whatever the mark says");
	qt_unbind("ftgmac100");
}

/* The model cuts frames that are too long and says so. */
static void too_long(void)
{
	const uint8_t *mac = mac_of(0);
	uint8_t f[4000];

	if (!start(mac))
		return;
	nic_frame(f, mac, nic_peer, sizeof f, 1);
	qt_send_frame("wire1", f, 1515);
	qt_send_frame("wire1", f, 1600);
	qt_send_frame("wire1", f, sizeof f);
	nic_send("wire1", mac, NIC_MAX, 2);
	qt_check(nic_in(mac, NIC_MAX, 2, 0), "only the frame of 1514 bytes arrives");
	qt_check(info_of(0).rx_errors == 3, "three errors");
	qt_unbind("ftgmac100");
	check_complaints(false, 3);
}

static void recovery(void)
{
	const struct qt_device *d = qt_case->devices[0];
	const uint8_t *mac = mac_of(0);
	unsigned long before;
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;

	if (!start(mac))
		return;

	/* another device on the line, and a cause that is not enabled */
	nic_send("wire1", mac, 100, 1);
	qt_check(nic_in(mac, 100, 1, 0), "a frame");
	before = qt_interrupts(d->name);
	qt_check(!qt_unclaimed() && reg(d, FT_ISR) & 2, "RPKT_FIFO is left pending");
	other_device = true;
	qt_run(10000);
	other_device = false;
	qt_check(qt_unclaimed() > 0 && qt_interrupts(d->name) == before, "the interrupt of another device is refused");

	/* no free receive descriptor, says the MAC */
	set_reg(d, FT_HASH0, 0x5555);
	qt_inject(d->name, 0, FT_ISR, FT_INT_NO_RXBUF | FT_INT_RX, 1);
	nic_send("wire1", mac, 100, 2);
	qt_check(nic_in(mac, 100, 2, 0) && QT_WAIT(!reg(d, FT_HASH0), 100), "the receiver is started again");
	qt_check(info_of(0).rx_overrun == 1, "one overrun");

	/* DMA errors. The reset loses the frame. */
	set_reg(d, FT_ITC, 0);
	qt_inject(d->name, 0, FT_ISR, FT_INT_BUS_ERR | FT_INT_RX, 1);
	nic_send("wire1", mac, 100, 3);
	qt_check(QT_WAIT(reg(d, FT_ITC) == FT_ITC_EACH_FRAME, 100), "a DMA error resets the MAC");
	nic_send("wire1", mac, 100, 4);
	qt_check(nic_in(mac, 100, 4, 0) && nic_out("wire1", mac, 100, 5), "frames pass");
	set_reg(d, FT_ITC, 0);
	qt_inject(d->name, 0, FT_ISR, FT_INT_BUS_ERR | FT_INT_TX, 1);
	nic_frame(f, nic_peer, mac, 100, 6);
	mk_nic_tx(0, f, 100);
	qt_check(qt_receive_frame("wire1", got, sizeof got, 100) == 100 && !qt_injections_left() &&
		 QT_WAIT(reg(d, FT_ITC) == FT_ITC_EACH_FRAME, 1000), "another one, too");
	nic_send("wire1", mac, 100, 7);
	qt_check(nic_in(mac, 100, 7, 0) && nic_out("wire1", mac, 100, 8), "frames pass");

	/* a transmitter that stands still */
	i = info_of(0);
	set_reg(d, FT_MACCR, reg(d, FT_MACCR) & ~FT_MACCR_TXDMA);
	mk_nic_tx(0, f, 100);
	mk_nic_tx(0, f, 100);
	qt_check(!qt_receive_frame("wire1", got, sizeof got, 1000), "the transmitter stands still");
	qt_check(QT_WAIT(reg(d, FT_MACCR) & FT_MACCR_TXDMA, 5000), "the driver notices");
	qt_check(info_of(0).tx_discards == i.tx_discards + 2, "two frames are lost");
	qt_check(nic_out("wire1", mac, 100, 9), "the next one is not");

	/* a reset that takes too long the first time: 51 rounds of 100 reads */
	qt_inject(d->name, 0, FT_MACCR, FT_MACCR_RESET, 5200);
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 0, 1000),
		 "a MAC that does not reset is down");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "until it does");
	nic_send("wire1", mac, 100, 10);
	qt_check(nic_in(mac, 100, 10, 0) && nic_out("wire1", mac, 100, 11), "frames pass");
	nic_unbind("ftgmac100", "wire1", mac);
	check_stopped(d, mac);
}

/* ---- bind ---------------------------------------------------------------- */

static void rebind(const uint8_t *mac)
{
	qt_rescan();
	start(mac);
	nic_send("wire1", mac, 100, 1);
	qt_check(nic_in(mac, 100, 1, 0) && nic_out("wire1", mac, 100, 2), "frames pass");
	qt_unbind("ftgmac100");
}

/* An MDIO controller that needs a while for everything: it is busy for 100
 * reads, then the driver waits a millisecond, then the other register, which
 * tells whether there is data, is not ready for 100 reads. */
static bool slow;
static unsigned slow_rounds;
static void slow_mdio(void)
{
	if (!slow)
		return;
	if (!qt_injections_left()) {
		if (slow_rounds++ % 2)
			qt_inject("eth1", 1, AM_DATA, 0, 100);
		else
			qt_inject("eth1", 1, AM_CTRL, AM_CTRL_FIRE, 100);
	}
	qt_after(500, slow_mdio);
}

static void refused(void)
{
	const struct qt_device *d = qt_case->devices[0];
	const uint8_t *mac = mac_of(0);
	const uint32_t high = reg(d, FT_MAC_HIGH), low = reg(d, FT_MAC_LOW);
	const bool ast2600 = d->regs[1].size;

	if (!start(mac))
		return;
	qt_unbind("ftgmac100");

	set_reg(d, FT_MAC_HIGH, 0);
	set_reg(d, FT_MAC_LOW, 0);
	qt_rescan();
	qt_check(!qt_bound("ftgmac100"), "a MAC without an address is refused");
	set_reg(d, FT_MAC_HIGH, high);
	set_reg(d, FT_MAC_LOW, low);

	/* two registers at 32 addresses, and a look for IDLE before each */
	qt_inject(d->name, ast2600, ast2600 ? AM_DATA : FT_PHYDATA, ast2600 ? 0x1ffff : 0xffff0000, ast2600 ? 128 : 64);
	qt_rescan();
	qt_check(!qt_bound("ftgmac100") && !qt_injections_left(), "one without a PHY, too");

	/* 11 rounds of 100 reads */
	qt_inject(d->name, ast2600, ast2600 ? AM_CTRL : FT_PHYCR, ast2600 ? AM_CTRL_FIRE : FT_PHYCR_READ,
		  ast2600 ? 1100 : 1101);
	qt_rescan();
	qt_check(!qt_bound("ftgmac100") && !qt_injections_left(), "and one whose MDIO bus hangs");

	qt_inject(d->name, 0, FT_MACCR, FT_MACCR_RESET, 5100);
	qt_rescan();
	qt_check(!qt_bound("ftgmac100") && !qt_injections_left(), "and one that does not reset");

	if (ast2600) {
		ast2600_changing.regs[1].size = 0;
		qt_rescan();
		qt_check(!qt_bound("ftgmac100"), "and an AST2600 without an MDIO controller");
		ast2600_changing.regs[1].size = 8;
		slow = true;
		slow_mdio();
		qt_rescan();
		qt_check(QT_WAIT(mk_nic_count() == 1 && mk_nic_link(0) == 1, 2000) && slow_rounds > 25,
			 "a slow MDIO controller will do: %u waits", slow_rounds);
		slow = false;
		qt_inject("eth1", 1, AM_DATA, 0, 0);
		qt_unbind("ftgmac100");
	}
	rebind(mac);
	/* a chip that has more FIFO than the model */
	qt_inject(d->name, 0, FT_FEAR, 5 << 3 | 3, 1);
	qt_rescan();
	qt_check(start(mac) && (reg(d, FT_TPAFCR) & FT_TPAFCR_FIFOS) == (5u << 27 | 3u << 24), "all of the FIFO memory is used");
	rebind(mac);
	if (ast2600)
		check_complaints(false, 0);
}

/* ---- the cases ----------------------------------------------------------- */

#define ONE	.links = { "wire1" }, .args = QT_LIST("-nic", "socket,id=net1,fd={link:wire1},mac=52:54:00:12:34:56")
#define FOUR	.links = { "wire1", "wire2", "wire3", "wire4" }, .args = QT_LIST( \
	"-nic", "socket,id=net1,fd={link:wire1},mac=52:54:00:12:34:56", \
	"-nic", "socket,id=net2,fd={link:wire2},mac=52:54:00:12:34:57", \
	"-nic", "socket,id=net3,fd={link:wire3},mac=52:54:00:12:34:58", \
	"-nic", "socket,id=net4,fd={link:wire4},mac=52:54:00:12:34:59")
#define TM	.guest_errors = "register TM of the AST2600 is missing in the model. The test looks for others"
#define LOST	.guest_errors = "it reports each lost frame of the flood. The test looks for others"

const struct qt_case qt_cases[] = {
	{ .name = "ast2400", .board = &palmetto, .devices = QT_DEVICES(&ast2400_eth1), ONE, LOST, .run = ethernet },
	{ .name = "ast2500", .board = &ast2500_evb, .devices = QT_DEVICES(&ast2500_eth1), ONE, LOST, .run = ethernet },
	{ .name = "ast2600-eth1", .board = &ast2600_evb, .devices = QT_DEVICES(&ast2600_eth1), FOUR, TM, .run = ethernet },
	{ .name = "ast2600-eth2", .board = &ast2600_evb, .devices = QT_DEVICES(&ast2600_eth2), FOUR, TM, .run = ethernet },
	{ .name = "ast2600-eth3", .board = &ast2600_evb, .devices = QT_DEVICES(&ast2600_eth3), FOUR, TM, .run = ethernet },
	{ .name = "ast2600-eth4", .board = &ast2600_evb, .devices = QT_DEVICES(&ast2600_eth4), FOUR, TM, .run = ethernet },
	{ .name = "four", .board = &ast2600_evb, FOUR, TM, .run = four,
	  .devices = QT_DEVICES(&ast2600_eth1, &ast2600_eth2, &ast2600_eth3, &ast2600_eth4) },
	{ .name = "filter", .board = &palmetto, .devices = QT_DEVICES(&ast2400_eth1), ONE, .run = filter },
	{ .name = "link", .board = &palmetto, .devices = QT_DEVICES(&ast2400_eth1), ONE, .run = link_state },
	{ .name = "link-mdio", .board = &ast2600_evb, .devices = QT_DEVICES(&ast2600_eth1), FOUR, TM, .run = link_state },
	{ .name = "damage", .board = &palmetto, .devices = QT_DEVICES(&ast2400_eth1), ONE, .run = damage },
	{ .name = "too-long", .board = &palmetto, .devices = QT_DEVICES(&ast2400_eth1), ONE, .run = too_long,
	  .guest_errors = "it reports each frame that is too long" },
	{ .name = "recovery", .board = &palmetto, .devices = QT_DEVICES(&ast2400_shared), ONE, .run = recovery },
	{ .name = "refused", .board = &palmetto, .devices = QT_DEVICES(&ast2400_eth1), ONE, .run = refused },
	{ .name = "refused-mdio", .board = &ast2600_evb, .devices = QT_DEVICES(&ast2600_changing), FOUR, TM, .run = refused },
	{0}
};
