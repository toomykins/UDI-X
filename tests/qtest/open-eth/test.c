/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_ethoc against QEMU's open_eth, with the test at the other end of the
 * wire: little- and big-endian, with frames in packet memory (the Xtensa
 * boards) and in DMA memory (or1k-sim, and one Xtensa board described so).
 */
#include <udi.h>
#define UDI_PHYSIO_VERSION 0x101
#define UDI_NIC_VERSION 0x101
#include <udi_physio.h>
#include <udi_nic.h>
#include "ethoc_hw.h"
#include "checks/nic.h"
#include "qt_nic.h"

/* ---- the boards ----------------------------------------------------------- */

#define MAC_ATTR	QT_BYTES("ethoc_mac_address", 0x52, 0x54, 0x00, 0x12, 0x34, 0x56)
static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static const uint8_t other[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 };

/* The registers of the Xtensa boards are at MMU or NOMMU. Addresses and sizes
 * are those of Linux' device tree. */
#define MMU	0xf0000000u
#define NOMMU	0x90000000u
#define REGS(io)	{ .base = (io) + 0x0d030000, .size = 0x4000, .widths = 4 }
#define RAM(io)		{ .base = (io) + 0x0d800000, .size = 0x4000, .widths = 4 }
#define DEVICE(...)	{ .name = "enet", .compatible = { "opencores,ethoc" }, .irqs = { QT_LINE(0) }, __VA_ARGS__ }
#define BIG	QT_BOOL("plat_big_endian", 1)
#define CLOCK	QT_U32("plat_clock_frequency", 100000000)

static const struct qt_device ram_le = DEVICE(.regs = { REGS(MMU), RAM(MMU) }, .attrs = { MAC_ATTR, CLOCK });
static const struct qt_device ram_be = DEVICE(.regs = { REGS(MMU), RAM(MMU) }, .attrs = { MAC_ATTR, CLOCK, BIG });
static const struct qt_device ram_nommu_le = DEVICE(.regs = { REGS(NOMMU), RAM(NOMMU) },
						    .attrs = { MAC_ATTR, QT_U32("ethoc_phy_addr", 1) });
static const struct qt_device ram_nommu_be = DEVICE(.regs = { REGS(NOMMU), RAM(NOMMU) }, .attrs = { MAC_ATTR, BIG });
static const struct qt_device dma_le = DEVICE(.regs = { REGS(MMU) }, .attrs = { MAC_ATTR, CLOCK });
#define OR1K_ETH	0x92000000u
#define OR1K_REGS	{ .base = OR1K_ETH, .size = 0x800, .widths = 4 }
static const struct qt_device or1k_eth = DEVICE(.regs = { OR1K_REGS },
						.attrs = { MAC_ATTR, BIG, QT_U32("plat_clock_frequency", 20000000) });
/* A test changes this one. */
static struct qt_device changing = DEVICE(.regs = { REGS(MMU), RAM(MMU) }, .attrs = { MAC_ATTR, CLOCK });

/* An interrupt line that the MAC shares with a device that the test plays. */
static bool other_device;
static bool shared_line(void)
{
	return other_device ||
	       qt_read(OR1K_ETH + R_INT_SOURCE, 4, QT_BIG) & qt_read(OR1K_ETH + R_INT_MASK, 4, QT_BIG);
}
static const struct qt_device or1k_shared = {
	.name = "enet", .compatible = { "opencores,ethoc" }, .regs = { OR1K_REGS },
	.irqs = { QT_ASSERTED(shared_line) }, .attrs = { MAC_ATTR, BIG },
};

#define IRQ	{ .path = "/machine/unattached/device[1]", .output = "sysbus-irq" }
#define XTENSA(id, qemu_, name_)	static const struct qt_board id = { \
	.name = name_, .qemu = qemu_, .machine = name_, .intercept = IRQ }
XTENSA(kc705, "xtensa", "kc705");
XTENSA(kc705_be, "xtensaeb", "kc705");
XTENSA(kc705_nommu, "xtensa", "kc705-nommu");
XTENSA(kc705_nommu_be, "xtensaeb", "kc705-nommu");
XTENSA(lx60, "xtensa", "lx60");
XTENSA(lx60_nommu, "xtensa", "lx60-nommu");
XTENSA(lx200, "xtensa", "lx200");
XTENSA(lx200_nommu, "xtensa", "lx200-nommu");
XTENSA(ml605, "xtensa", "ml605");
static const struct qt_board ml605_dma = {
	.name = "ml605", .qemu = "xtensa", .machine = "ml605", .args = QT_LIST("-m", "128M"),
	.ram_base = 0, .ram_size = 128 << 20, .private_ram = true, .intercept = IRQ,
};
static const struct qt_board or1k_sim = {
	.name = "or1k-sim", .qemu = "or1k", .machine = "or1k-sim", .args = QT_LIST("-m", "128M"),
	.ram_base = 0, .ram_size = 128 << 20, .private_ram = true, .intercept = IRQ,
};

/* ---- helpers ---------------------------------------------------------------- */

static enum qt_order order(void)
{
	return strcmp(qt_case->board->qemu, "xtensa") ? QT_BIG : QT_LITTLE;
}

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, order());
}

static void set_reg(unsigned offset, uint32_t value)
{
	qt_write(qt_case->devices[0]->regs[0].base + offset, 4, order(), value);
}

static bool packet_memory(void)
{
	return qt_case->devices[0]->regs[1].size != 0;
}

/* The driver uses a third of its buffers or so to send. */
static unsigned senders(void)
{
	return packet_memory() ? 4 : 32;
}

static unsigned receivers(void)
{
	return packet_memory() ? 6 : 32;
}

/* Not for the condition of a QT_WAIT: the request keeps the host busy, which then
 * takes only the smallest steps in time. */
static udi_nic_info_cb_t info(void)
{
	udi_nic_info_cb_t i;

	memset(&i, 0, sizeof i);
	if (qt_nic_info(0, &i, false) != UDI_OK)
		qt_fatal("no statistics from the driver");
	return i;
}

static bool start(const uint8_t *address)
{
	return qt_check(qt_bound("udi_ethoc") == 1, "the driver is bound") && nic_ready(address);
}

static unsigned next_number = 20000;

/* One frame each way. */
static bool frames_pass(const uint8_t *address)
{
	unsigned n = next_number;

	next_number += 2;
	nic_send("wire", address, 700, n);
	return nic_in(address, 700, n, 0) && nic_out("wire", address, 700, n + 1);
}

/* The MAC is off and has its address. */
static void check_stopped(const uint8_t *m)
{
	qt_check(!(reg(R_MODER) & (MODER_RXEN | MODER_TXEN)) && !reg(R_INT_MASK), "the MAC is off");
	qt_check(reg(R_MAC_ADDR1) == (uint32_t)(m[0] << 8 | m[1]) &&
		 reg(R_MAC_ADDR0) == ((uint32_t)m[2] << 24 | m[3] << 16 | m[4] << 8 | m[5]), "with its address");
}

/* ---- frames -------------------------------------------------------------------- */

static void check_registers(void)
{
	const struct qt_device *d = qt_case->devices[0];
	unsigned i, good = 0, n = senders() + receivers();

	qt_check(reg(R_MODER) == (MODER_RXEN | MODER_TXEN | MODER_FULLD | MODER_CRCEN | MODER_PAD) &&
		 reg(R_IPGT) == IPGT_FULL && reg(R_TX_BD_NUM) == senders(), "full duplex, %u descriptors send", senders());
	for (i = 0; i < n; i++) {
		uint32_t flags = reg(R_BD(i)), at = reg(R_BD(i) + 4);

		if (packet_memory())
			good += at == d->regs[1].base + i * 1536;
		else
			good += at >= 16 << 20 && at < 32 << 20 && at % 2048 == 0;
		if (i >= senders())
			good += (flags & 0xffff) == (uint32_t)(BD_OWN | BD_IRQ | (i == n - 1 ? BD_WRAP : 0));
	}
	qt_check(good == n + receivers(), "the descriptors point to %s memory", packet_memory() ? "packet" : "DMA");
	qt_check(packet_memory() == !qt_dma_in_use(), "%lu bytes of DMA memory", qt_dma_in_use());
}

/* Longer frames than Ethernet allows, tagged ones included, are dropped. They do
 * not disturb the next one, nor what is behind the buffer. */
static void too_long(void)
{
	static const unsigned sizes[] = { 1519, 1520, 1521, 1522, 1523, 1524, 1525, 1535, 1536, 1537, 2048, 4096, 9000 };
	static uint8_t f[9000];
	uint8_t got[2048];
	const unsigned n = sizeof sizes / sizeof *sizes;
	unsigned i, good = 0, errors = info().rx_errors;
	int len;

	nic_frame(f, mac, nic_peer, 1518, 1);
	f[12] = 0x81;
	f[13] = 0x00;
	qt_send_frame("wire", f, 1518);
	len = nic_take(got, sizeof got, 1000);
	qt_check(len == 1518 && !memcmp(f, got, 1518), "a tagged frame of 1518 bytes received: %d", len);
	for (i = 0; i < n; i++) {
		nic_frame(f, mac, nic_peer, sizes[i], i);
		qt_send_frame("wire", f, sizes[i]);
		nic_send("wire", mac, 100 + i, 300 + i);
		good += nic_in(mac, 100 + i, 300 + i, 0);
	}
	errors = info().rx_errors - errors;
	qt_check(good == n && errors == n, "%u longer ones dropped, %u of the next ones received", errors, good);
}

static void short_frames(void)
{
	uint8_t f[60], got[2048];
	int len;

	/* The buffers have held longer frames. */
	nic_frame(f, nic_peer, mac, 20, 301);
	mk_nic_tx(0, f, 20);
	memset(f + 20, 0, 40);
	len = (int)qt_receive_frame("wire", got, sizeof got, 1000);
	qt_check(len == 60 && !memcmp(f, got, 60), "20 bytes are padded with zeroes: %d", len);
}

static void ethernet(void)
{
	unsigned long interrupts;
	udi_nic_info_cb_t i;

	if (!start(mac))
		return;
	i = info();
	qt_check(i.link_is_active && i.link_mbps == 100 && i.is_full_duplex, "100 Mbit/s full duplex: %u, %u", i.link_mbps,
		 i.is_full_duplex);
	check_registers();
	/* Without interrupts everything waits for the tick: too slow to go on. */
	interrupts = qt_interrupts("enet");
	qt_check(nic_out("wire", mac, 100, 302), "a frame sent");
	if (!qt_check(QT_WAIT(qt_interrupts("enet") > interrupts, 100), "with an interrupt"))
		return;
	interrupts = qt_interrupts("enet");
	nic_exchange("wire", mac, 0);
	interrupts = qt_interrupts("enet") - interrupts;
	qt_check(interrupts > 425, "%lu interrupts", interrupts);
	short_frames();
	i = info();
	qt_check(i.tx_packets == 1 + 25 + 400 + 1 && i.rx_packets == 23 + 1 + 1 + 400 && !i.tx_errors && !i.rx_errors &&
		 !i.tx_discards && !i.rx_overrun, "the driver counts %u sent, %u received and no error", i.tx_packets,
		 i.rx_packets);
	too_long();
	nic_flood("wire", mac, 0);
	i = info();
	qt_check(i.rx_overrun > 0, "%u times there was no room", i.rx_overrun);
	nic_unbind("udi_ethoc", "wire", mac);
	check_stopped(mac);
}

/* The other machines have the same device at the same or another address. */
static void short_check(void)
{
	if (!start(mac))
		return;
	check_registers();
	nic_exchange("wire", mac, 0);
	nic_unbind("udi_ethoc", "wire", mac);
	check_stopped(mac);
}

/* ---- the client's requests ----------------------------------------------- */

/* Whether a frame to this address gets through, with a marker behind it. */
static bool passes(const uint8_t *to, const uint8_t *station)
{
	uint8_t f[NIC_MAX], got[2048] = { 0 };
	unsigned number = next_number;

	next_number += 2;
	nic_send("wire", to, 100, number);
	nic_send("wire", station, 100, number + 1);
	nic_frame(f, to, nic_peer, 100, number);
	if (nic_take(got, sizeof got, 1000) == 100 && !memcmp(f, got, 100))
		return nic_in(station, 100, number + 1, 0);
	nic_frame(f, station, nic_peer, 100, number + 1);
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
	qt_run(10000);		/* it answers before the registers are written */
	if (size && (command == UDI_NIC_GET_CURR_MAC || command == UDI_NIC_GET_FACT_MAC))
		memcpy(data, copy, size);
	if (status != expected)
		qt_log("request %u: status %u", command, status);
	return status == expected;
}

static void start_unbind(void) { qt_unbind_start("udi_ethoc"); }

static void filter(void)
{
	uint8_t a[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0x01 }, b[6] = { 0x33, 0x33, 0x00, 0x00, 0x00, 0xfb };
	uint8_t c[6] = { 0x01, 0x00, 0x5e, 0x7f, 0xff, 0xfa }, own[6], new[6], got[6], many[64 * 6];
	uint8_t f[NIC_MAX], wire[2048];
	udi_nic_info_cb_t i;
	unsigned k, good = 0;

	memcpy(own, mac, 6);
	memcpy(new, other, 6);
	if (!start(mac))
		return;
	qt_check(!passes(a, mac) && !passes(new, mac), "no groups and no other stations at first");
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
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(c, mac) && !passes(new, mac),
		 "all groups");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && passes(b, mac),
		 "not all, but still the one");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(new, mac), "everything");
	qt_check(ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && !passes(new, mac), "no longer");
	/* 64 groups, one by one, so each must set its own bin */
	for (k = 0; k < 64; k++) {
		memcpy(many + 6 * k, a, 6);
		many[6 * k + 4] = (uint8_t)(k * 7);
		many[6 * k + 5] = (uint8_t)(k + 2);
		good += ctrl(UDI_NIC_ADD_MULTI, many + 6 * k, 6, 0, UDI_OK) && passes(many + 6 * k, mac);
	}
	qt_check(good == 64, "%u of 64 groups pass", good);
	qt_check(ctrl(UDI_NIC_DEL_MULTI, many, 6, 1, UDI_OK) && !passes(many + 63 * 6, mac), "none");

	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, new, 6, 0, UDI_OK) && passes(new, new) && !passes(mac, new),
		 "another station address");
	qt_check(ctrl(UDI_NIC_GET_CURR_MAC, got, 6, 0, UDI_OK) && !memcmp(got, new, 6) &&
		 ctrl(UDI_NIC_GET_FACT_MAC, got, 6, 0, UDI_OK) && !memcmp(got, mac, 6), "both are known");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, own, 5, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_ADD_MULTI, a, 6, 2, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_BAD_RXPKT, NULL, 0, 0, UDI_STAT_NOT_SUPPORTED) && passes(new, new),
		 "nonsense is refused and changes nothing");
	set_reg(R_COLLCONF, 0);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, b, 6, 0, UDI_OK) && ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) &&
		 QT_WAIT(reg(R_COLLCONF) == COLLCONF_USUAL, 100), "a reset sets the MAC up again");
	qt_check(passes(b, new) && !passes(a, new), "address and group survive it");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, own, 6, 0, UDI_OK) && frames_pass(mac), "the old address");

	/* disabled with frames under way, and enabled again */
	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, mac, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
		nic_send("wire", mac, 1000, 50 + k);
	}
	qt_check(qt_nic_disable(0) == UDI_OK, "disabled");
	qt_check(QT_WAIT(!(reg(R_MODER) & (MODER_RXEN | MODER_TXEN)), 1000), "the MAC is off");
	qt_run(2000000);
	qt_check(!(reg(R_MODER) & (MODER_RXEN | MODER_TXEN)) && !reg(R_INT_MASK), "and stays off");
	while (qt_receive_frame("wire", wire, sizeof wire, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (nic_take(f, sizeof f, 20) > 0)
		;
	qt_check(frames_pass(mac), "frames pass");
	i = info();
	qt_check(i.interface_is_active && !i.rx_errors && !i.tx_errors, "no error");
	/* A reset takes milliseconds. Off and on again before it has ended. */
	set_reg(R_COLLCONF, 0);
	k = qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && qt_nic_disable(0) == UDI_OK;
	qt_check(k && !reg(R_COLLCONF), "disabled while a reset runs");
	qt_check(qt_nic_enable(0) == UDI_OK && info().interface_is_active, "and enabled at once");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000) && frames_pass(mac), "frames pass");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, new, 6, 0, UDI_OK) && passes(new, new), "the other address again");
	nic_unbind("udi_ethoc", "wire", other);
	check_stopped(mac);

	/* The client leaves during an enable, which waits 2 ms before it starts
	 * the MAC, and then during a reset. */
	qt_rescan();
	if (!nic_ready(mac))
		return;
	qt_check(qt_nic_disable(0) == UDI_OK, "bound again and disabled");
	qt_run(10000);
	qt_after(1000, start_unbind);
	(void)qt_nic_enable(0);
	qt_check(QT_WAIT(qt_unbound(), 1000), "unbound during an enable");
	check_stopped(mac);
	qt_rescan();
	if (!nic_ready(mac))
		return;
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK, "bound again, and a reset");
	qt_unbind("udi_ethoc");
	check_stopped(mac);
}

/* ---- the link ------------------------------------------------------------ */

static void phy_write(unsigned r, uint32_t value)
{
	set_reg(R_MIIADDRESS, (uint32_t)MIIADDR(1, r));
	set_reg(R_MIITX_DATA, value);
	set_reg(R_MIICOMMAND, MIICMD_WRITE);
	set_reg(R_MIICOMMAND, 0);
}

static uint32_t phy_read(unsigned r)
{
	set_reg(R_MIIADDRESS, (uint32_t)MIIADDR(1, r));
	set_reg(R_MIICOMMAND, MIICMD_READ);
	set_reg(R_MIICOMMAND, 0);
	return reg(R_MIIRX_DATA);
}

static void link_state(void)
{
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	unsigned k;

	if (!start(mac))
		return;
	qt_check(phy_read(MII_ANAR) == (AN_802_3 | AN_10 | AN_10_FULL | AN_100 | AN_100_FULL) &&
		 phy_read(MII_BMCR) & BMCR_ANEN, "the PHY offers 10 and 100 Mbit/s");
	qt_check(reg(R_MIIMODER) == 40, "its clock is 100 MHz / %u", reg(R_MIIMODER));
	if (!qt_fault("link-stays"))
		qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"net1\", \"up\": false}}");
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "the client learns that the link is down");
	i = info();
	qt_check(!i.link_is_active && !i.link_mbps, "no speed without it");
	nic_frame(f, nic_peer, mac, 600, 1);
	qt_check(!mk_nic_tx(0, f, 600), "a frame waits");
	qt_check(!qt_receive_frame("wire", got, sizeof got, 3000), "and does not leave");
	qt_qmp("{\"execute\": \"set_link\", \"arguments\": {\"name\": \"net1\", \"up\": true}}");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "the link is back");
	qt_check(qt_receive_frame("wire", got, sizeof got, 1000) == 600 && !memcmp(f, got, 600), "with the frame");

	phy_write(MII_BMCR, 0);
	qt_check(QT_WAIT(!(reg(R_MODER) & MODER_FULLD) && reg(R_MODER) & MODER_RXEN, 2000) &&
		 reg(R_IPGT) == IPGT_HALF, "a PHY at 10 Mbit/s half duplex changes the MAC");
	qt_run(10000);
	i = info();
	qt_check(i.link_is_active && i.link_mbps == 10 && !i.is_full_duplex, "and the client knows: %u", i.link_mbps);
	qt_check(frames_pass(mac), "frames pass");
	phy_write(MII_BMCR, BMCR_ANEN);
	phy_write(MII_ANAR, AN_802_3 | AN_10 | AN_10_FULL | AN_100);
	qt_run(1000000);
	qt_check(info().link_mbps == 100 && !info().is_full_duplex, "100 Mbit/s half duplex");
	phy_write(MII_ANAR, AN_802_3 | AN_10 | AN_10_FULL);
	qt_run(1000000);
	qt_check(info().link_mbps == 10 && info().is_full_duplex && reg(R_MODER) & MODER_FULLD, "10 Mbit/s full duplex");
	qt_check(frames_pass(mac), "frames pass");
	phy_write(MII_ANAR, AN_802_3);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "no link without a common speed");
	for (k = 0; k < 40 && !mk_nic_tx(0, f, 600); k++)
		;
	qt_run(10000);
	qt_check(k == 32 && !qt_available("wire"), "%u frames wait for it", k);
	qt_unbind("udi_ethoc");
}

/* ---- errors -------------------------------------------------------------- */

/* The descriptor of the only received frame, which the driver has not seen. */
static unsigned received(void)
{
	unsigned i, n = 0, found = 0;

	for (i = senders(); i < senders() + receivers(); i++)
		if (!(reg(R_BD(i)) & BD_OWN)) {
			found = i;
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
		{ "a length of 65535", 0, 0xffff0000 },
		{ "a length of 1523", 0xffff0000, 1523u << 16 },
		{ "a length of 17", 0xffff0000, 17u << 16 },
		{ "no length", 0xffff0000, 0 },
		{ "a bad checksum", 0, 0x02 },
		{ "an overrun", 0, 0x40 },
		{ "an invalid symbol", 0, 0x20 },
		{ "the mark for too long", 0, 0x08 },
		{ "the mark for too short", 0, 0x04 },
		{ "a late collision", 0, 0x01 },
	};
	const unsigned n = sizeof cases / sizeof *cases;
	uint8_t f[NIC_MAX], got[2048];
	unsigned k, bd;
	udi_nic_info_cb_t i;

	if (!start(mac))
		return;
	for (k = 0; k < n; k++) {
		qt_hold_interrupts(true);
		nic_send("wire", mac, 300, 100 + k);
		if (!QT_WAIT(reg(R_INT_SOURCE) & INT_RXB, 100))
			qt_fatal("no frame arrived");
		bd = received();
		if (!qt_fault("good-descriptor"))
			qt_inject("enet", 0, R_BD(bd), (reg(R_BD(bd)) & ~cases[k].clear) | cases[k].set, 1);
		qt_hold_interrupts(false);
		nic_send("wire", mac, 300, 200 + k);
		qt_check(nic_in(mac, 300, 200 + k, 0) && info().rx_errors == k + 1, "a frame with %s is dropped",
			 cases[k].what);
	}
	qt_check(info().rx_packets == n && !qt_injections_left(), "the others arrived");

	/* An odd nibble behind a good checksum does no harm, and the mark for a
	 * frame for others belongs to promiscuous mode. */
	qt_hold_interrupts(true);
	nic_send("wire", mac, 300, 300);
	if (!QT_WAIT(reg(R_INT_SOURCE) & INT_RXB, 100))
		qt_fatal("no frame arrived");
	bd = received();
	qt_inject("enet", 0, R_BD(bd), reg(R_BD(bd)) | 0x90, 1);
	qt_hold_interrupts(false);
	qt_check(nic_in(mac, 300, 300, 0) && info().rx_errors == n, "one with harmless marks is not");

	/* The first frame after a reset uses the first descriptor. */
	for (k = 0; k < 4; k++) {
		static const uint32_t marks[4] = { 0x0f8, 0x004, 0x100, 0x001 };
		static const char *const names[4] = { "after 15 retries", "after a late collision", "with an underrun",
						      "without carrier" };

		qt_check(ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK), "a reset");
		qt_inject("enet", 0, R_BD(0), 300u << 16 | BD_IRQ | marks[k], 1);
		nic_frame(f, nic_peer, mac, 300, 400 + k);
		mk_nic_tx(0, f, 300);
		qt_check(qt_receive_frame("wire", got, sizeof got, 100) == 300 &&
			 QT_WAIT(!qt_injections_left(), 100) && (qt_run(100), info().tx_errors == k + 1),
			 "a frame given up %s is counted", names[k]);
	}
	i = info();
	qt_check(i.collisions == 15 && !i.tx_packets, "with %u collisions", i.collisions);
	qt_check(frames_pass(mac), "frames pass");
	qt_unbind("udi_ethoc");
}

static void recovery(void)
{
	unsigned long before;
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	unsigned k;

	if (!start(mac))
		return;

	/* another device on the line, while an event that is off is pending */
	set_reg(R_INT_MASK, reg(R_INT_MASK) & ~(uint32_t)INT_TXB);
	nic_frame(f, nic_peer, mac, 100, 1);
	mk_nic_tx(0, f, 100);
	qt_check(qt_receive_frame("wire", got, sizeof got, 100) == 100 && reg(R_INT_SOURCE) & INT_TXB,
		 "an event is pending and switched off");
	before = qt_interrupts("enet");
	qt_unclaimed();
	other_device = true;
	qt_run(10000);
	other_device = false;
	qt_check(qt_unclaimed() > 0 && qt_interrupts("enet") == before && reg(R_INT_SOURCE) & INT_TXB,
		 "the interrupt of another device is refused");
	qt_run(600000);
	qt_check(info().tx_packets == 1, "the tick finds what sent no interrupt");
	set_reg(R_INT_MASK, INT_TXB | INT_TXE | INT_RXB | INT_RXE | INT_BUSY);

	/* a transmitter that stands still */
	i = info();
	set_reg(R_MODER, reg(R_MODER) & ~(uint32_t)MODER_TXEN);
	mk_nic_tx(0, f, 100);
	mk_nic_tx(0, f, 100);
	qt_check(!qt_receive_frame("wire", got, sizeof got, 1000), "the transmitter stands still");
	qt_check(QT_WAIT(reg(R_MODER) & MODER_TXEN, 5000), "the driver notices");
	qt_check(info().tx_discards == i.tx_discards + 2, "two frames are lost");
	qt_check(frames_pass(mac), "the next ones are not");

	/* A PHY that does not answer for a while: 21 rounds of 50 reads, with
	 * a millisecond between them. */
	qt_inject("enet", 0, R_MIISTATUS, MIISTAT_BUSY, 1050);
	qt_check(QT_WAIT(!qt_injections_left(), 1000), "a management frame without an end");
	qt_check(frames_pass(mac), "frames pass all the same");
	qt_inject("enet", 0, R_MIISTATUS, MIISTAT_BUSY, 1050);
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 0, 1000),
		 "a start that fails takes the link down");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "until the next one");
	qt_check(frames_pass(mac), "frames pass");

	/* Unbind with frames on the ring that are never sent. */
	set_reg(R_MODER, reg(R_MODER) & ~(uint32_t)MODER_TXEN);
	for (k = 0; k < 40 && !mk_nic_tx(0, f, 100); k++)
		;
	qt_run(10000);
	qt_check(k == 32 && reg(R_BD(k - 1)) & BD_OWN, "%u frames are on the ring", k);
	qt_unbind("udi_ethoc");
	qt_check(!qt_receive_frame("wire", got, sizeof got, 10), "none is sent");
	check_stopped(mac);
}

/* ---- bind ---------------------------------------------------------------- */

static bool binds(void)
{
	qt_rescan();
	qt_run(100000);
	return qt_bound("udi_ethoc") != 0;
}

static void refused(void)
{
	static const uint8_t firmware[6] = { 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
	static const uint8_t local[6] = { 0x02, 0x0c, 0xfd, 0x03, 0x00, 0x01 };
	static const struct qt_attr clock = CLOCK;
	unsigned k;

	if (!start(mac))
		return;
	qt_unbind("udi_ethoc");

	for (k = 0; k < 3; k++) {
		static const unsigned at[3] = { R_PACKETLEN, R_HASH0, R_HASH1 };

		qt_inject("enet", 0, at[k], 0xffffffff, 1);
		qt_check(!binds() && !qt_injections_left(), "a register %02x that keeps nothing is refused", at[k]);
	}
	changing.regs[0].size = 0x7ff;
	qt_check(!binds(), "and too few registers");
	changing.regs[0].size = 0x4000;
	changing.regs[1].size = 3 * 1536 - 1;
	qt_check(!binds(), "and too little packet memory");
	changing.regs[1].size = 0x4000;
	changing.irqs[0].kind = QT_IRQ_NONE;
	qt_check(!binds(), "and no interrupt");
	changing.irqs[0].kind = QT_IRQ_LINE;

	/* one register at each of 32 addresses, and BMSR */
	qt_inject("enet", 0, R_MIIRX_DATA, 0xffff, 64);
	qt_check(binds() && !qt_injections_left() && !QT_WAIT(mk_nic_link(0) == 1, 3000),
		 "without a PHY it binds, and has no link");
	qt_unbind("udi_ethoc");
	qt_inject("enet", 0, R_MIISTATUS, MIISTAT_BUSY, 1050);
	qt_check(binds() && !qt_injections_left() && !QT_WAIT(mk_nic_link(0) == 1, 3000),
		 "nor if the management bus hangs");
	qt_unbind("udi_ethoc");

	/* the node has no address, but firmware left one */
	changing.attrs[0] = clock;
	changing.attrs[1].name = NULL;
	set_reg(R_MAC_ADDR1, firmware[0] << 8 | firmware[1]);
	set_reg(R_MAC_ADDR0, (uint32_t)firmware[2] << 24 | firmware[3] << 16 | firmware[4] << 8 | firmware[5]);
	qt_rescan();
	if (start(firmware))
		qt_check(frames_pass(firmware), "frames pass to the address that firmware left");
	qt_unbind("udi_ethoc");
	check_stopped(firmware);
	set_reg(R_MAC_ADDR1, 0);
	set_reg(R_MAC_ADDR0, 0);
	qt_rescan();
	if (start(local))
		qt_check(frames_pass(local), "and to a local one if there is none");
	qt_unbind("udi_ethoc");

	/* the smallest packet memory: one frame out, two in */
	changing.regs[1].size = 3 * 1536;
	set_reg(R_MAC_ADDR1, 0x5254);
	set_reg(R_MAC_ADDR0, 0x00123456);
	qt_rescan();
	if (start(mac)) {
		qt_check(reg(R_TX_BD_NUM) == 1 && reg(R_BD(0) + 4) == MMU + 0x0d800000, "one descriptor sends");
		for (k = 0; k < 20; k++)
			if (!frames_pass(mac))
				break;
		qt_check(k == 20, "%u times a frame each way", k);
	}
	nic_unbind("udi_ethoc", "wire", mac);
}

/* The board without the MAC reads as zeroes there. */
static void absent(void)
{
	qt_run(100000);
	qt_check(qt_bound("udi_ethoc") == 0 && !mk_nic_count(), "nothing is bound where there is no MAC");
}

/* ---- the cases ----------------------------------------------------------- */

#define CASE(name_, board_, device_, run_, ...)	{ .name = name_, .board = &board_, .devices = QT_DEVICES(&device_), \
	.links = { "wire" }, .args = QT_LIST("-nic", "socket,id=net1,fd={link:wire},mac=52:54:00:12:34:56"), .run = run_, __VA_ARGS__ }

const struct qt_case qt_cases[] = {
	CASE("kc705", kc705, ram_le, ethernet),
	CASE("kc705-be", kc705_be, ram_be, ethernet),
	CASE("or1k-sim", or1k_sim, or1k_eth, ethernet),
	CASE("ml605-dma", ml605_dma, dma_le, ethernet),
	CASE("kc705-nommu", kc705_nommu, ram_nommu_le, short_check),
	CASE("kc705-nommu-be", kc705_nommu_be, ram_nommu_be, short_check),
	CASE("lx60", lx60, ram_le, short_check),
	CASE("lx60-nommu", lx60_nommu, ram_nommu_le, short_check),
	CASE("lx200", lx200, ram_le, short_check),
	CASE("lx200-nommu", lx200_nommu, ram_nommu_le, short_check),
	CASE("ml605", ml605, ram_le, short_check),
	CASE("filter", or1k_sim, or1k_eth, filter),
	CASE("filter-ram", kc705, ram_le, filter),
	CASE("link", kc705, ram_le, link_state, .max_step_us = 10000),
	CASE("damage", kc705, ram_le, damage),
	CASE("damage-dma", or1k_sim, or1k_eth, damage),
	CASE("recovery", or1k_sim, or1k_shared, recovery, .max_step_us = 10000),
	CASE("refused", kc705, changing, refused),
	{ .name = "absent", .board = &kc705, .devices = QT_DEVICES(&ram_le), .run = absent,
	  .intercept = { .path = "/machine/unattached/device[1]", .output = "sysbus-irq" } },
	{0}
};
