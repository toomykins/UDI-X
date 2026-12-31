/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_axienet on petalogix-ml605: the MAC and the DMA engine that moves its frames,
 * with the test at the other end of the wire. */
#include <udi.h>
#include "xilinx.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "axienet_hw.h"

static const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };

/* The line of the receiver, shared with a device that the test plays. */
static bool other_device;
static bool shared_line(void)
{
	return other_device || reg_at(ML605_DMA + AD_RX + AD_SR) & reg_at(ML605_DMA + AD_RX + AD_CR) & 0x7000;
}

/* The model's PHY has 10 and 100 Mbit/s only. This adds what one with 1000 has: the
 * status says that there are more registers, and what the partner offers. The one for
 * the PHY's own offer exists. */
static unsigned phy_register, partner_offers;
static void gigabit_phy(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (write && offset == AE_MCR)
		phy_register = bytes[2] & 0x1f;
	if (write || offset != AE_MRD)
		return;
	if (phy_register == PHY_BMSR)
		bytes[1] |= BMSR_EXTENDED >> 8;
	if (phy_register == PHY_GBSR)
		bytes[1] = (uint8_t)(partner_offers >> 8);
}

#define CORE(phy, rx_irq, ...)	{ .name = "enet", .compatible = { "xlnx,axi-ethernet-2.01.a", "xlnx,axi-ethernet-1.00.a" }, \
	.regs = { { .base = ML605_ETH, .size = 0x40000, .widths = 4, .extra = phy }, { .base = ML605_DMA, .size = 0x60, .widths = 4 } }, \
	.irqs = { QT_LINE(ML605_ETH_IRQ), QT_LINE(ML605_DMA_TX_IRQ), rx_irq }, .attrs = { __VA_ARGS__ } }
#define RX_LINE	QT_LINE(ML605_DMA_RX_IRQ)
#define ADDRESS	QT_BYTES("axienet_mac_address", 0x52, 0x54, 0x00, 0x12, 0x34, 0x56)
const struct qt_device axienet = CORE(NULL, RX_LINE, ADDRESS), axienet_giga = CORE(gigabit_phy, RX_LINE, ADDRESS);
const struct qt_device axienet_shared = CORE(NULL, QT_ASSERTED(shared_line), ADDRESS);
struct qt_device axienet_odd = CORE(NULL, RX_LINE, ADDRESS, QT_U32("axienet_phy_addr", 7));

/* ---- helpers --------------------------------------------------------------------- */

#define DMA(offset)		reg_at(ML605_DMA + (offset))
#define POKE_DMA(offset, v)	poke_at(ML605_DMA + (offset), v)
#define RUNNING	(AE_ON | AE_VLAN)
#define REJECT_BROADCASTS	4	/* in AE_RAF: the driver clears it when it starts the MAC */
#define NOWHERE	0xf0000000u	/* no memory and no device */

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
	return qt_check(qt_bound("axienet") == 1, "the driver is bound") && nic_ready(mac);
}

static unsigned next_number = 20000;

static bool frames_pass(const uint8_t *address)
{
	unsigned n = next_number;

	next_number += 2;
	nic_send("wire", address, 700, n);
	return nic_in(address, 700, n, 0) && nic_out("wire", address, 700, n + 1);
}

static bool is_off(void)
{
	return !(REG(AE_RCW1) & AE_ON) && !(REG(AE_TC) & AE_ON) && !(DMA(AD_TX + AD_CR) & (AD_CR_RUN | 0x7000)) &&
	       !(DMA(AD_RX + AD_CR) & (AD_CR_RUN | 0x7000));
}

static void check_stopped(void)
{
	qt_check(is_off(), "receiver, transmitter and DMA are off");
	qt_check(REG(AE_UAW0) == 0x12005452 && REG(AE_UAW1) == 0x5634, "the MAC has its address back");
}

static uint16_t phy(unsigned n)
{
	POKE(AE_MCR, AE_MCR_PHY(7) | AE_MCR_REG(n) | AE_MCR_READ | AE_MCR_GO);
	return (uint16_t)REG(AE_MRD);
}

/* ---- frames ------------------------------------------------------------------------ */

void axienet_run(void)
{
	unsigned long interrupts;
	uint8_t f[NIC_MAX + 4], got[2048];
	udi_nic_info_cb_t i;
	int n;

	if (!start())
		return;
	i = info();
	qt_check(i.link_is_active && i.link_mbps == 100 && i.is_full_duplex && REG(AE_EMMC) >> 30 == 1,
		 "100 Mbit/s full duplex: %u", i.link_mbps);
	qt_check(phy(PHY_ANAR) == 0x0141, "the PHY offers full duplex only");
	interrupts = qt_interrupts("enet");
	qt_check(nic_out("wire", mac, 100, 302), "a frame sent");
	if (!qt_check(QT_WAIT(qt_interrupts("enet") > interrupts, 100), "with an interrupt"))
		return;
	interrupts = qt_interrupts("enet");
	nic_exchange("wire", mac, 0);
	interrupts = qt_interrupts("enet") - interrupts;
	qt_check(interrupts > 425, "%lu interrupts", interrupts);

	nic_frame(f, nic_peer, mac, 20, 301);
	mk_nic_tx(0, f, 20);
	memset(f + 20, 0, 40);
	n = (int)qt_receive_frame("wire", got, sizeof got, 1000);
	qt_check(n == 60 && !memcmp(f, got, 60), "20 bytes are padded with zeroes: %d", n);
	nic_frame(f, mac, nic_peer, sizeof f, 300);
	f[12] = 0x81;
	f[13] = 0x00;
	qt_send_frame("wire", f, sizeof f);
	n = nic_take(got, sizeof got, 1000);
	qt_check(n == sizeof f && !memcmp(f, got, sizeof f), "a tagged frame of 1518 bytes received: %d", n);
	i = info();
	qt_check(i.tx_packets == 1 + 25 + 400 + 1 && i.rx_packets == 23 + 1 + 1 + 400 + 1 && !i.tx_errors && !i.rx_errors &&
		 !i.tx_discards, "the driver counts %u sent, %u received and no error", i.tx_packets, i.rx_packets);
	nic_flood("wire", mac, 0);
	nic_unbind("axienet", "wire", mac);
	check_stopped();
}

/* ---- the client's requests ------------------------------------------------------------ */

/* Whether a frame to this address gets through, with a marker behind it. */
static bool passes(const uint8_t *to, const uint8_t *station)
{
	uint8_t f[NIC_MAX], got[2048] = { 0 };
	unsigned n = next_number;

	next_number += 2;
	nic_send("wire", to, 100, n);
	nic_send("wire", station, 100, n + 1);
	nic_frame(f, to, nic_peer, 100, n);
	if (nic_take(got, sizeof got, 1000) == 100 && !memcmp(f, got, 100))
		return nic_in(station, 100, n + 1, 0);
	nic_frame(f, station, nic_peer, 100, n + 1);
	if (memcmp(f, got, 100))
		qt_fatal("neither the frame nor the marker behind it arrived");
	return false;
}

static bool ctrl(unsigned command, const void *data, unsigned size, unsigned indicator, unsigned expected)
{
	uint8_t copy[8 * 6];
	unsigned status;

	if (size)
		memcpy(copy, data, size);
	status = qt_nic_ctrl(0, command, copy, size, indicator);
	qt_run(5000);			/* it answers before the registers are written */
	if (status != expected)
		qt_log("request %u: status %u", command, status);
	return status == expected;
}

static bool address_is(unsigned command, const uint8_t *expected)
{
	uint8_t a[6] = { 0 };

	return qt_nic_ctrl(0, command, a, 6, 0) == UDI_OK && !memcmp(a, expected, 6);
}

void axienet_filter(void)
{
	static const uint8_t none[6], nobody[6] = { 0x01, 0x00, 0x5e, 0x7f, 0xff, 0xfa };
	uint8_t group[5][6], other[6], f[NIC_MAX], got[2048];
	unsigned k, good;

	if (!start())
		return;
	memcpy(other, mac, 6);
	other[5] ^= 1;
	for (k = 0; k < 5; k++) {
		memcpy(group[k], nobody, 6);
		group[k][5] = (uint8_t)(k + 1);
	}
	if (qt_fault("changed-group"))
		group[3][5] ^= 0x10;
	qt_check(!passes(group[0], mac) && !passes(other, mac), "no groups and no other stations at first");
	qt_check(ctrl(UDI_NIC_ADD_MULTI, group, 24, 0, UDI_OK), "four groups");
	group[3][5] = 4;
	for (k = good = 0; k < 4; k++)
		good += passes(group[k], mac);
	qt_check(good == 4 && !passes(group[4], mac) && !passes(nobody, mac) && !passes(none, mac),
		 "%u pass, and no other", good);
	qt_check(ctrl(UDI_NIC_DEL_MULTI, group, 12, 1, UDI_OK) && !passes(group[0], mac) && passes(group[1], mac) &&
		 !passes(group[2], mac), "one is left");
	qt_check(ctrl(UDI_NIC_ADD_MULTI, group, 30, 0, UDI_OK) && passes(group[4], mac) && passes(nobody, mac) &&
		 !passes(other, mac), "with five all pass, but still no other station");
	qt_check(ctrl(UDI_NIC_DEL_MULTI, group, 6, 1, UDI_OK) && !passes(group[0], mac) && !passes(nobody, mac), "none");
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, 0, UDI_OK) && passes(nobody, mac) && !passes(other, mac), "all groups");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, 0, UDI_OK) && passes(other, mac), "everything");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, 0, UDI_OK) && passes(other, mac) && passes(nobody, mac) &&
		 ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, 0, UDI_OK) && !passes(nobody, mac) && !passes(other, mac), "no longer");

	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other) && !passes(mac, other),
		 "another station address");
	qt_check(address_is(UDI_NIC_GET_CURR_MAC, other) && address_is(UDI_NIC_GET_FACT_MAC, mac), "both are known");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, group[0], 6, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, mac, 5, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_ADD_MULTI, group, 6, 2, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_BAD_RXPKT, NULL, 0, 0, UDI_STAT_NOT_SUPPORTED) && passes(other, other),
		 "nonsense is refused and changes nothing");
	POKE(AE_RAF, REJECT_BROADCASTS);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, group[1], 6, 0, UDI_OK) && REG(AE_RAF) && ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) &&
		 QT_WAIT(!REG(AE_RAF) && REG(AE_RCW1) == RUNNING, 100), "a reset sets the hardware up again");
	qt_check(passes(group[1], other) && !passes(group[0], other) && !passes(mac, other), "address and group survive it");

	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, other, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
	}
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(is_off(), 1000), "disabled, everything is off");
	k = info().rx_packets;
	nic_send("wire", other, 1000, 50);
	qt_run(2000000);
	qt_check(is_off() && info().rx_packets == k, "and stays off");
	while (qt_receive_frame("wire", got, sizeof got, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (nic_take(got, sizeof got, 20) > 0)
		;
	qt_check(frames_pass(other) && !info().rx_errors, "frames pass");
	nic_unbind("axienet", "wire", other);
	check_stopped();
}

/* ---- the link ---------------------------------------------------------------------------- */

/* The model's PHY has always the same link. So the test says what the driver reads
 * with its next look: status twice, control, its offer and the partner's. */
static void phy_says(unsigned status, unsigned control, unsigned partner)
{
	qt_inject("enet", 0, AE_MRD, status, 2);
	qt_inject_also("enet", 0, AE_MRD, control, 1);
	qt_inject_also("enet", 0, AE_MRD, 0x141, 1);
	qt_inject_also("enet", 0, AE_MRD, partner, 1);
}

static bool link_becomes(unsigned mbps)
{
	udi_nic_info_cb_t i;

	QT_WAIT(!qt_injections_left(), 1000);
	qt_run(3000);
	i = info();
	return !qt_injections_left() && i.link_is_active == (mbps != 0) && i.link_mbps == mbps && mk_nic_link(0) == (mbps != 0) &&
	       (!mbps || REG(AE_EMMC) >> 30 == (mbps == 1000 ? 2u : mbps == 100));
}

void axienet_link(void)
{
	uint8_t f[NIC_MAX], got[2048];

	if (!start())
		return;
	phy_says(0x7809, 0x1000, 0);
	qt_check(link_becomes(0), "the link goes down");
	nic_frame(f, nic_peer, mac, 600, 1);
	qt_check(!mk_nic_tx(0, f, 600) && !qt_receive_frame("wire", got, sizeof got, 100), "a frame waits");
	phy_says(0x782d, 0x1000, 0x0061);
	qt_check(link_becomes(10), "10 Mbit/s");
	qt_check(qt_receive_frame("wire", got, sizeof got, 1) == 600 && !memcmp(f, got, 600), "the frame leaves");
	phy_says(0x782d, 0x1000, 0x00a1);
	qt_check(link_becomes(0), "a partner without full duplex is none");
	phy_says(0x780d, 0x2100, 0);
	qt_check(link_becomes(100), "without negotiation it is what is set");
	phy_says(0x780d, 0x2000, 0);
	qt_check(link_becomes(0), "but not half duplex");
	phy_says(0xffff, 0xffff, 0xffff);
	qt_check(link_becomes(0), "a PHY that is gone has no link");
	phy_says(0x782d, 0x1000, 0x41e1);
	qt_check(link_becomes(100), "until it is back");
	qt_check(frames_pass(mac), "frames pass");
	qt_unbind("axienet");
	check_stopped();
}

void axienet_gigabit(void)
{
	partner_offers = GBSR_1000_FULL;
	if (!start())
		return;
	if (QT_WAIT(info().link_mbps == 1000, 1000))
		qt_run(3000);
	qt_check(info().link_mbps == 1000 && REG(AE_EMMC) >> 30 == 2, "1000 Mbit/s: %u", info().link_mbps);
	qt_check(phy(PHY_GBCR) == GBCR_1000_FULL && phy(PHY_ANAR) == 0x0141, "the PHY offers full duplex only");
	partner_offers = 0x0400;
	qt_check(QT_WAIT(info().link_mbps == 100, 1000), "a partner with 1000 Mbit/s half duplex gets 100");
	qt_run(3000);
	qt_check(REG(AE_EMMC) >> 30 == 1 && frames_pass(mac), "and the MAC, too");
	partner_offers = GBSR_1000_FULL;
	qt_check(QT_WAIT(info().link_mbps == 1000, 1000) && frames_pass(mac), "and 1000 again");
	qt_check(REG(AE_EMMC) >> 30 == 2, "the MAC follows");
	qt_unbind("axienet");
	check_stopped();
}

/* ---- errors --------------------------------------------------------------------------------- */

/* The descriptor of the only received frame, which the driver has not seen. The ring
 * begins with the one that comes next. */
static uint32_t *received(void)
{
	uint32_t at = DMA(AD_RX + AD_CURRENT), *d = NULL, *found = NULL;
	unsigned k, n = 0;

	for (k = 0; k < 32; k++, at = d[D_NEXT]) {
		d = qt_ram(at, DESC_SIZE);
		if (d[D_STATUS] & D_DONE) {
			found = d;
			n++;
		}
	}
	if (n != 1)
		qt_fatal("%u received frames in the ring", n);
	return found;
}

/* The driver believes nothing that a descriptor says. */
void axienet_damage(void)
{
	static const struct {
		const char *what;
		unsigned word;
		uint32_t clear, set;
	} cases[] = {
		{ "a length of 65535", D_APP4, 0, 0xffff }, { "a length of 1519", D_APP4, 0xffff, 1519 },
		{ "a length of 13", D_APP4, 0xffff, 13 }, { "no length", D_APP4, 0xffff, 0 },
		{ "no beginning", D_STATUS, D_FIRST, 0 }, { "a decode error", D_STATUS, 0, 0x40000000 },
		{ "a slave error", D_STATUS, 0, 0x20000000 }, { "an internal error", D_STATUS, 0, 0x10000000 },
	};
	uint8_t f[4000];
	uint32_t *d;
	unsigned k;

	if (!start())
		return;
	for (k = 0; k < sizeof cases / sizeof *cases; k++) {
		qt_hold_interrupts(true);
		nic_send("wire", mac, 300, 100 + k);
		if (!QT_WAIT(DMA(AD_RX + AD_SR) & AD_INT_DONE, 100))
			qt_fatal("no frame arrived");
		d = received() + cases[k].word;
		if (!qt_fault("good-descriptor"))
			*d = (*d & ~cases[k].clear) | cases[k].set;
		qt_hold_interrupts(false);
		nic_send("wire", mac, 300, 200 + k);
		qt_check(nic_in(mac, 300, 200 + k, 0) && info().rx_errors == k + 1, "a frame with %s is dropped", cases[k].what);
	}
	qt_check(info().rx_packets == k, "the others arrived");

	/* The model takes any length. The last frame needs two buffers. */
	nic_frame(f, mac, nic_peer, sizeof f, 1);
	qt_send_frame("wire", f, 1519);
	qt_send_frame("wire", f, 2048);
	qt_send_frame("wire", f, sizeof f);
	nic_send("wire", mac, NIC_MAX, 2);
	/* It marks each of them as a frame of its own. */
	qt_check(nic_in(mac, NIC_MAX, 2, 0) && info().rx_errors == k + 4, "frames of 1519 to 4000 bytes are dropped: %u",
		 info().rx_errors - k);
	nic_exchange("wire", mac, 0);
	qt_unbind("axienet");
	check_stopped();
}

void axienet_recovery(void)
{
	unsigned long before;
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	unsigned k;

	if (!start())
		return;
	before = qt_interrupts("enet");
	other_device = true;
	qt_run(10000);
	other_device = false;
	qt_check(qt_unclaimed() > 0 && qt_interrupts("enet") == before, "the interrupt of another device is refused");

	qt_check(frames_pass(mac), "frames pass");

	/* Descriptors where there is no memory. QEMU 8.2.2 reads nonsense and halts. It
	 * sends no interrupt, so that the driver finds out with its next look. */
	nic_frame(f, nic_peer, mac, 100, 6);
	POKE_DMA(AD_TX + AD_CURRENT, NOWHERE);
	mk_nic_tx(0, f, 100);
	qt_run(20000);
	qt_check(DMA(AD_TX + AD_SR) & AD_SR_HALTED, "the transmitter halts");
	qt_check(QT_WAIT(!(DMA(AD_TX + AD_SR) & AD_SR_HALTED), 1000) && info().tx_discards == 1 && frames_pass(mac),
		 "it is started again, one frame is lost");
	for (k = 0; k < 3; k++) {
		POKE_DMA(AD_RX + AD_CURRENT, NOWHERE);
		nic_send("wire", mac, 100, 10 + k);
		qt_run(20000);
		qt_check(DMA(AD_RX + AD_SR) & AD_SR_HALTED && nic_in(mac, 100, 10 + k, 0) && frames_pass(mac),
			 "the same with the receiver, whose frame waits in the MAC, %u", k + 1);
	}

	/* The error interrupt, which hardware sends. Two restarts at once, then no more
	 * than one with each look. */
	for (k = 0; k < 3; k++) {
		POKE(AE_RAF, REJECT_BROADCASTS);
		qt_inject("enet", 1, (k == 1 ? AD_TX : AD_RX) + AD_SR, AD_INT_ERROR | AD_SR_HALTED | 0x40, 1);
		if (k == 1)
			mk_nic_tx(0, f, 100);
		else
			nic_send("wire", mac, 100, 20 + k);
		qt_check(QT_WAIT(!REG(AE_RAF), k ? 1000 : 50) && !qt_injections_left(), "a DMA error resets the hardware");
		while (nic_take(got, sizeof got, 20) > 0 || qt_receive_frame("wire", got, sizeof got, 1))
			;
		qt_check(QT_WAIT(REG(AE_TC) == RUNNING, 1000) && frames_pass(mac), "frames pass");
	}

	POKE_DMA(AD_RX + AD_SR, AD_SR_HALTED);
	qt_check(QT_WAIT(!(DMA(AD_RX + AD_SR) & AD_SR_HALTED), 1000) && frames_pass(mac), "a halted engine is found");
	i = info();
	qt_hold_interrupts(true);
	nic_send("wire", mac, 300, 1);
	mk_nic_tx(0, f, 100);
	qt_check(nic_in(mac, 300, 1, 0) && qt_receive_frame("wire", got, sizeof got, 1) == 100 &&
		 QT_WAIT(info().tx_packets == i.tx_packets + 1, 1000), "frames that send no interrupt are found, too");
	qt_hold_interrupts(false);

	/* a transmitter that stands still */
	i = info();
	POKE_DMA(AD_TX + AD_CR, DMA(AD_TX + AD_CR) & ~AD_CR_RUN);
	mk_nic_tx(0, f, 100);
	mk_nic_tx(0, f, 100);
	qt_check(!qt_receive_frame("wire", got, sizeof got, 1000), "the transmitter stands still");
	qt_check(QT_WAIT(DMA(AD_TX + AD_CR) & AD_CR_RUN, 5000), "the driver notices");
	qt_run(10000);
	qt_check(info().tx_discards == i.tx_discards + 2 && frames_pass(mac), "two frames are lost, the next one is not");

	qt_inject("enet", 0, AE_IS, 0x1d2, 1);
	qt_run(600000);
	qt_check(info().rx_overrun == 1 && frames_pass(mac), "one overrun");

	/* a reset that takes too long the first time: 51 rounds of 100 reads */
	qt_inject("enet", 1, AD_TX + AD_CR, AD_CR_RESET, 5200);
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 0, 1000),
		 "hardware that does not reset is down");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000) && frames_pass(mac), "until it does");
	nic_unbind("axienet", "wire", mac);
	check_stopped();
}

/* ---- bind -------------------------------------------------------------------------------------- */

static bool binds(void)
{
	qt_rescan();
	qt_run(100000);
	return qt_bound("axienet") != 0;
}

void axienet_refused(void)
{
	struct qt_device *d = &axienet_odd;
	const struct qt_irq tx = d->irqs[1], rx = d->irqs[2];

	if (!start())
		return;
	qt_unbind("axienet");
	d->regs[0].size = 0x700;
	qt_check(!binds(), "too few registers are refused");
	d->regs[0].size = 0x40000;
	d->regs[1].size = 0;
	qt_check(!binds(), "and no DMA engine");
	d->regs[1].size = 0x60;
	d->irqs[1].kind = QT_IRQ_NONE;
	qt_check(!binds(), "and no interrupt for sending");
	d->irqs[1] = tx;
	d->irqs[2].kind = QT_IRQ_NONE;
	qt_check(!binds(), "or receiving");
	d->irqs[2] = rx;
	d->attrs[1].value = 6;
	qt_check(!binds(), "and no PHY where it should be");

	d->attrs[1].name = "other";
	qt_inject("enet", 0, AE_MRD, 0xffff, 64);
	qt_check(!binds() && !qt_injections_left(), "or anywhere");
	qt_inject("enet", 0, AE_MC, ~0u, 1);
	qt_check(!binds() && !qt_injections_left(), "and another device");
	qt_inject("enet", 1, AD_RX + AD_CR, AD_CR_RESET, 5100);
	qt_check(!binds() && !qt_injections_left(), "and a DMA engine that does not reset");
	qt_inject("enet", 0, AE_IS, 0, 5100);
	qt_check(!binds() && !qt_injections_left(), "and a PHY that does not");
	qt_inject("enet", 0, AE_MCR, 0, 5100);
	qt_check(!binds() && !qt_injections_left(), "and a management bus that hangs");

	d->attrs[0].name = "local-mac-address";
	POKE(AE_UAW0, 0);
	POKE(AE_UAW1, 0);
	qt_check(!binds(), "and no station address");
	POKE(AE_UAW0, 0x12005452);
	POKE(AE_UAW1, 0x5634);
	qt_rescan();
	qt_check(start() && frames_pass(mac), "that of the registers will do");
	nic_unbind("axienet", "wire", mac);
	check_stopped();
}
