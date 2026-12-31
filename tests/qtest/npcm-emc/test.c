/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_npcm_emc against the two EMCs of QEMU's NPCM7xx boards, with the test at
 * the other end of each wire.
 */
#include <stdio.h>
#include <udi.h>
#define UDI_PHYSIO_VERSION 0x101
#define UDI_NIC_VERSION 0x101
#include <udi_physio.h>
#include <udi_nic.h>
#include "boards/npcm7xx.h"
#include "checks/nic.h"
#include "qt_nic.h"
#include "npcm_emc_hw.h"

/* ---- devices ------------------------------------------------------------- */

static uint32_t reg(const struct qt_device *d, unsigned offset)
{
	return (uint32_t)qt_read(d->regs[0].base + offset, 4, QT_LITTLE);
}

static void set_reg(const struct qt_device *d, unsigned offset, uint32_t v)
{
	qt_write(d->regs[0].base + offset, 4, QT_LITTLE, v);
}

/* Both lines are shared with a device that the test plays. */
static bool other_device;
static bool line_with(uint32_t half)
{
	uint32_t set = reg(&npcm_emc1, NE_MISTA) & reg(&npcm_emc1, NE_MIEN) & half;

	return other_device || (set & (NE_TX(NE_TX_INTR) | NE_RX_INTR));
}
static bool tx_line(void) { return line_with(0xffff0000); }
static bool rx_line(void) { return line_with(0x0000ffff); }
static const struct qt_device emc1_shared = {
	.name = "emc1", .compatible = { "nuvoton,npcm750-emc" },
	.regs = { { .base = NPCM_EMC1, .size = 0x1000, .widths = 4 } },
	.irqs = { QT_ASSERTED(tx_line), QT_ASSERTED(rx_line) },
	.attrs = { QT_U32("emc_fixed_link_mbps", 100) },
};

/* It should have a PHY. phy_reads() plays one. */
static const struct qt_device emc1_phy = {
	.name = "emc1", .compatible = { "nuvoton,npcm750-emc" },
	.regs = { { .base = NPCM_EMC1, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(16), QT_LINE(15) },
};

/* The case "refused" changes it. */
static struct qt_device emc1_changing = {
	.name = "emc1", .compatible = { "nuvoton,npcm750-emc" },
	.regs = { { .base = NPCM_EMC1, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(16), QT_LINE(15) },
	.attrs = { QT_U32("emc_fixed_link_mbps", 100) },
};

/* ---- helpers ------------------------------------------------------------- */

#define RUNS	(NE_MCMDR_TXON | NE_MCMDR_RXON)
#define SPEED	(NE_MCMDR_100 | NE_MCMDR_FULL_DUPLEX)
#define LONGEST	1522u		/* what the driver writes to DMARFC */
#define RING	32
#define NOWHERE	0x60000000u	/* no memory there */

static const uint8_t mac1[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
static const uint8_t mac2[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x57 };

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
	return qt_check(qt_bound("npcm_emc") == 1, "the driver is bound") && nic_ready(mac);
}

static void check_stopped(const struct qt_device *d, const uint8_t *mac)
{
	uint32_t high = (uint32_t)mac[0] << 24 | mac[1] << 16 | mac[2] << 8 | mac[3];
	uint32_t low = (uint32_t)mac[4] << 24 | mac[5] << 16;

	qt_check(!reg(d, NE_MCMDR) && !reg(d, NE_MIEN), "%s is off", d->name);
	qt_check(reg(d, NE_CAM0M) == high && reg(d, NE_CAM0L) == low, "%s has its address back", d->name);
}

static bool frames_pass(const char *wire, const uint8_t *mac, unsigned number)
{
	nic_send(wire, mac, 100, number);
	return qt_check(nic_in(mac, 100, number, 0) && nic_out(wire, mac, 100, number + 1), "frames pass");
}

/* A reset gives DMARFC another value, and the driver writes it again. */
static void expect_reset(const struct qt_device *d)
{
	set_reg(d, NE_DMARFC, 0x800);
}
static bool was_reset(const struct qt_device *d, unsigned ms)
{
	return QT_WAIT(reg(d, NE_DMARFC) == LONGEST, ms);
}

/* How often the model complains about each thing that the test provokes. When
 * the driver wakes a halted receiver, QEMU hands over all frames that have
 * waited, and the model loses those for which there is no descriptor. */
struct complaints {
	unsigned diagnostic, lost, packet_read, packet_write, descriptor, other;
};
static struct complaints complaints(void)
{
	struct complaints c = { 0 };
	char line[256];
	FILE *f = fopen(qt_path("guest-errors.log"), "r");

	if (f == NULL)
		qt_fatal("no guest-errors.log");
	while (fgets(line, sizeof line, f))
		if (!strcmp(line, "npcm7xx_emc_read: Invalid offset 0x0200\n"))
			c.diagnostic++;
		else if (!strcmp(line, "emc_receive: Unexpected packet\n"))
			c.lost++;
		else if (!strncmp(line, "Invalid read at addr 0x6", 24) || !strncmp(line, "Invalid write at addr 0x6", 25))
			;		/* followed by one of these */
		else if (strstr(line, "Failed to read packet @ 0x6"))
			c.packet_read++;
		else if (strstr(line, "Bus error writing packet"))
			c.packet_write++;
		else if (strstr(line, "Failed to read descriptor @ 0x6"))
			c.descriptor++;
		else
			c.other++;
	fclose(f);
	return c;
}

/* ---- each EMC with the common checks ------------------------------------- */

static void ethernet(void)
{
	const struct qt_device *d = qt_case->devices[0];
	const bool second = !strcmp(d->name, "emc2");
	const uint8_t *mac = second ? mac2 : mac1;
	const char *wire = qt_case->links[second];
	unsigned long interrupts;
	udi_nic_info_cb_t i;
	struct complaints c;
	uint8_t f[1518], got[2048];
	int len;

	if (!start(mac))
		return;
	i = info_of(0);
	qt_check(i.link_is_active && i.link_mbps == 100 && i.is_full_duplex && (reg(d, NE_MCMDR) & SPEED) == SPEED,
		 "the link has 100 Mbit/s full duplex");
	/* Without interrupts everything waits for the tick: too slow to go on. */
	interrupts = qt_interrupts(d->name);
	qt_check(nic_out(wire, mac, 100, 302), "a frame sent");
	if (!qt_check(QT_WAIT(qt_interrupts(d->name) > interrupts, 100), "with an interrupt"))
		return;
	interrupts = qt_interrupts(d->name);
	nic_send(wire, mac, 100, 303);
	qt_check(nic_in(mac, 100, 303, 0) && qt_interrupts(d->name) > interrupts, "and one received");
	interrupts = qt_interrupts(d->name);
	nic_exchange(wire, mac, 0);
	interrupts = qt_interrupts(d->name) - interrupts;
	/* 425 frames sent and 25 received one by one, and 100 bursts of 4 */
	qt_check(interrupts >= 425 + 25 + 100, "%lu interrupts", interrupts);

	/* The buffers have held longer frames. */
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
	qt_check(i.tx_packets == 1 + 25 + 400 + 1 && i.rx_packets == 1 + 23 + 1 + 1 + 400 + 1 && !i.tx_errors &&
		 !i.rx_errors && !i.tx_discards && !i.rx_overrun, "the driver counts %u sent, %u received and no error",
		 i.tx_packets, i.rx_packets);
	nic_flood(wire, mac, 0);
	i = info_of(0);
	qt_check(i.rx_overrun && !i.rx_errors, "the receiver ran out of descriptors %u times", i.rx_overrun);
	nic_unbind("npcm_emc", wire, mac);
	check_stopped(d, mac);
	c = complaints();
	qt_check(c.diagnostic && !(c.packet_read | c.packet_write | c.descriptor | c.other),
		 "the model complains about register RXFSM and lost frames only");
}

/* Both at once: a frame leaves where it was sent and nowhere else. */
static void both(void)
{
	static const uint8_t *const mac[2] = { mac1, mac2 };
	uint8_t f[NIC_MAX], got[2048];
	unsigned k, n, size, sent = 0, received = 0;
	int first;

	if (!qt_check(qt_bound("npcm_emc") == 2, "two EMCs are bound") ||
	    !qt_check(QT_WAIT(mk_nic_count() == 2 && mk_nic_link(0) == 1 && mk_nic_link(1) == 1, 20000), "two links are up"))
		return;
	/* the client numbers them as they come */
	first = !mk_nic_mac(0, got) && !memcmp(got, mac1, 6) ? 0 : 1;
	if (!qt_check(!mk_nic_mac(first, got) && !memcmp(got, mac1, 6) && !mk_nic_mac(!first, got) && !memcmp(got, mac2, 6),
		      "each has its own address"))
		return;
	for (k = 0; k < 200; k++) {
		size = 60 + k * 53 % 1455;
		for (n = 0; n < 2; n++) {
			nic_frame(f, nic_peer, mac[n], size, 2 * k + n);
			mk_nic_tx(first ^ (int)n, f, size);
			nic_send(qt_case->links[n], mac[n], size, 5000 + 2 * k + n);
		}
		for (n = 0; n < 2; n++) {
			nic_frame(f, nic_peer, mac[n], size, 2 * k + n);
			sent += qt_receive_frame(qt_case->links[n], got, sizeof got, 1000) == size &&
				!memcmp(f, got, size);
			nic_frame(f, mac[n], nic_peer, size, 5000 + 2 * k + n);
			memset(got, 0, sizeof got);
			QT_WAIT(mk_nic_rx(first ^ (int)n, got, sizeof got), 1000);
			received += !memcmp(f, got, size);
		}
	}
	qt_check(sent == 400 && received == 400, "%u and %u of 400 frames at the right place", sent, received);
	for (n = 0; n < 2; n++)
		qt_check(qt_interrupts(qt_case->devices[n]->name) >= 200 && !qt_available(qt_case->links[n]),
			 "%s: %lu interrupts, nothing more on its wire", qt_case->devices[n]->name,
			 qt_interrupts(qt_case->devices[n]->name));
	qt_unbind("npcm_emc");
	check_stopped(qt_case->devices[0], mac1);
	check_stopped(qt_case->devices[1], mac2);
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
	uint8_t copy[8 * 6];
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
	uint8_t mac[6], other[6], asked[6], got[6], two[12], f[NIC_MAX], wire[2048];
	const struct qt_device *d = qt_case->devices[0];
	unsigned k;

	memcpy(mac, mac1, 6);
	if (!start(mac))
		return;
	memcpy(other, mac, 6);
	other[5] ^= 1;
	qt_check(!passes(a, mac) && !passes(other, mac), "no groups and no other stations at first");
	qt_check(ctrl(UDI_NIC_ADD_MULTI, a, 6, 0, UDI_OK) && passes(a, mac) && !passes(other, mac), "one group");
	memcpy(two, b, 6);
	memcpy(two + 6, a, 6);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, two, 12, 0, UDI_OK) && passes(a, mac) && passes(b, mac), "two groups");
	qt_check(ctrl(UDI_NIC_DEL_MULTI, two, 12, 1, UDI_OK) && passes(a, mac), "one of them left");
	qt_check(ctrl(UDI_NIC_DEL_MULTI, a, 6, 1, UDI_OK) && !passes(a, mac) && !passes(b, mac), "none");
	qt_check(ctrl(UDI_NIC_ALLMULTI_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(b, mac) &&
		 !passes(other, mac), "all groups");
	qt_check(ctrl(UDI_NIC_ALLMULTI_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac), "no longer");
	qt_check(ctrl(UDI_NIC_PROMISC_ON, NULL, 0, 0, UDI_OK) && passes(a, mac) && passes(other, mac), "everything");
	qt_check(ctrl(UDI_NIC_PROMISC_OFF, NULL, 0, 0, UDI_OK) && !passes(a, mac) && !passes(other, mac),
		 "no longer");

	memcpy(asked, other, 6);
	if (qt_fault("changed-address"))
		asked[4] ^= 0x10;
	ctrl(UDI_NIC_SET_CURR_MAC, asked, 6, 0, UDI_OK);
	nic_send("wire1", other, 100, 1);
	qt_check(nic_in(other, 100, 1, 0), "another station address");
	if (qt_fault("changed-address"))
		return;
	qt_check(!passes(mac, other), "the old one no longer");
	qt_check(ctrl(UDI_NIC_GET_CURR_MAC, got, 6, 0, UDI_OK) && !memcmp(got, other, 6) &&
		 ctrl(UDI_NIC_GET_FACT_MAC, got, 6, 0, UDI_OK) && !memcmp(got, mac, 6), "both are known");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, a, 6, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_SET_CURR_MAC, mac, 5, 0, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_ADD_MULTI, a, 6, 2, UDI_STAT_NOT_UNDERSTOOD) &&
		 ctrl(UDI_NIC_BAD_RXPKT, NULL, 0, 0, UDI_STAT_NOT_SUPPORTED) && passes(other, other) && !passes(a, other),
		 "nonsense is refused and changes nothing");
	expect_reset(d);
	qt_check(ctrl(UDI_NIC_ADD_MULTI, b, 6, 0, UDI_OK) && ctrl(UDI_NIC_HW_RESET, NULL, 0, 0, UDI_OK) && was_reset(d, 100),
		 "a reset sets the EMC up again");
	qt_check(passes(b, other) && !passes(mac, other), "address and group survive it");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, mac, 6, 0, UDI_OK) && nic_out("wire1", mac, 200, 1), "the old address");

	/* disabled with frames under way, and enabled again */
	for (k = 0; k < 3; k++) {
		nic_frame(f, nic_peer, mac, 1000, 40 + k);
		mk_nic_tx(0, f, 1000);
		nic_send("wire1", mac, 1000, 50 + k);
	}
	qt_check(qt_nic_disable(0) == UDI_OK, "disabled");
	qt_check(QT_WAIT(!(reg(d, NE_MCMDR) & RUNS), 1000), "the EMC is off");
	qt_run(2000000);
	qt_check(!(reg(d, NE_MCMDR) & RUNS) && !reg(d, NE_MIEN), "and stays off");
	while (qt_receive_frame("wire1", wire, sizeof wire, 1))
		;
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	while (mk_nic_rx(0, f, sizeof f) > 0)
		;
	qt_check(passes(mac, mac) && nic_out("wire1", mac, 200, 2), "frames pass");
	qt_check(info_of(0).interface_is_active && !info_of(0).rx_errors, "no receive error");
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other), "the other address again");
	nic_unbind("npcm_emc", "wire1", other);
	check_stopped(d, mac);
}

/* ---- the link ------------------------------------------------------------ */

/* Every register of the PHY reads as v from now on. */
static void phy_reads(uint16_t v)
{
	qt_inject("emc1", 0, NE_MIID, v, 1000000);
}

static void link_state(void)
{
	static const struct {
		uint16_t v;
		unsigned mbps;
		bool full;
		const char *what;
	} modes[] = {
		{ BMSR_LINK, 10, false, "10 Mbit/s half duplex, fixed" },
		{ BMSR_LINK | BMCR_FULL, 10, true, "10 full, fixed" },
		{ BMSR_LINK | BMCR_100, 100, false, "100 half, fixed" },
		{ BMSR_LINK | BMCR_100 | BMCR_FULL, 100, true, "100 full, fixed" },
		{ BMSR_LINK | BMCR_AUTO | BMSR_AUTO_DONE, 10, false, "10 half, negotiated" },
		{ BMSR_LINK | BMCR_AUTO | BMSR_AUTO_DONE | AN_10_FULL, 10, true, "10 full, negotiated" },
		{ BMSR_LINK | BMCR_AUTO | BMSR_AUTO_DONE | AN_10_FULL | AN_100_HALF, 100, false, "100 half, negotiated" },
		{ BMSR_LINK | BMCR_AUTO | BMSR_AUTO_DONE | AN_10_FULL | AN_100_FULL, 100, true, "100 full, negotiated" },
	};
	const uint16_t good = modes[7].v;
	const struct qt_device *d = qt_case->devices[0];
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	unsigned k;

	qt_check(!qt_bound("npcm_emc"), "without a PHY the driver does not bind");
	phy_reads(good);
	qt_rescan();
	if (!start(mac1))
		return;
	i = info_of(0);
	qt_check(i.link_mbps == 100 && i.is_full_duplex, "the PHY offers 100 Mbit/s full duplex");
	frames_pass("wire1", mac1, 1);
	for (k = 0; k < sizeof modes / sizeof *modes; k++) {
		phy_reads(modes[k].v);
		qt_run(600000);
		i = info_of(0);
		qt_check(i.link_is_active && i.link_mbps == modes[k].mbps && i.is_full_duplex == modes[k].full &&
			 (reg(d, NE_MCMDR) & (SPEED | RUNS)) == (RUNS | (modes[k].mbps == 100 ? NE_MCMDR_100 : 0) |
							       (modes[k].full ? NE_MCMDR_FULL_DUPLEX : 0)),
			 "%s: %u, %u", modes[k].what, i.link_mbps, i.is_full_duplex);
	}
	frames_pass("wire1", mac1, 11);

	if (!qt_fault("link-stays"))
		phy_reads(good & ~BMSR_LINK);
	qt_check(QT_WAIT(mk_nic_link(0) == 0, 2000), "the client learns that the link is down");
	i = info_of(0);
	qt_check(!i.link_is_active && !i.link_mbps, "no speed without it");
	nic_frame(f, nic_peer, mac1, 600, 1);
	qt_check(!mk_nic_tx(0, f, 600), "a frame waits");
	qt_check(!qt_receive_frame("wire1", got, sizeof got, 5000), "and does not leave");
	phy_reads(good & ~BMSR_AUTO_DONE);
	qt_run(1000000);
	qt_check(mk_nic_link(0) == 0, "nor while the PHY negotiates");
	phy_reads(good);
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "the link is back");
	qt_check(qt_receive_frame("wire1", got, sizeof got, 1000) == 600 && !memcmp(f, got, 600), "with the frame");
	frames_pass("wire1", mac1, 13);
	qt_inject(d->name, 0, NE_MIID, 0, 0);
	qt_unbind("npcm_emc");
	check_stopped(d, mac1);
}

/* What the driver has written to PHY registers since the last call, as QEMU's
 * trace of the EMC's registers has it, the oldest first. The address of every
 * PHY it has read or written is a bit in *asked. */
struct phy_write {
	unsigned phy, reg, value;
};
static unsigned phy_writes(struct phy_write *w, unsigned max, uint32_t *asked)
{
	static long seen;
	char line[256];
	unsigned n = 0, v, data = 0;
	const char *at;
	FILE *f = fopen(qt_path("guest-errors.log"), "r");

	if (f == NULL || fseek(f, seen, SEEK_SET))
		qt_fatal("no trace");
	*asked = 0;
	while (fgets(line, sizeof line, f)) {
		if ((at = strstr(line, "[MIID/")) && sscanf(at, "[MIID/%*u] = %x", &v) == 1)
			data = v;
		if (!(at = strstr(line, "[MIIDA/")) || sscanf(at, "[MIIDA/%*u] = %x", &v) != 1)
			continue;
		*asked |= 1u << (v >> 8 & 31);
		if (!(v & NE_MIIDA_BUSY) || (v & ~(NE_MIIDA_CLOCK | NE_MIIDA_BUSY | NE_MIIDA_WRITE | 0x1f1fu)))
			qt_fatal("MIIDA = %x", v);
		if ((v & NE_MIIDA_WRITE) && n < max)
			w[n++] = (struct phy_write){ v >> 8 & 31, v & 31, data };
	}
	seen = ftell(f);
	fclose(f);
	return n;
}

/* Whether the driver has written the station address after its last reset of
 * the EMC. QEMU's EMC has it after a reset, but the chip does not. */
static bool address_written(const uint8_t *mac)
{
	static const char *const names[2] = { "[CAM0M/", "[CAM0L/" };
	uint32_t w[2] = { 0, 0 };
	char line[256];
	unsigned i, v;
	const char *at;
	FILE *f = fopen(qt_path("guest-errors.log"), "r");

	if (f == NULL)
		qt_fatal("no trace");
	while (fgets(line, sizeof line, f)) {
		if ((at = strstr(line, "[MCMDR/")) && sscanf(at, "[MCMDR/%*u] = %x", &v) == 1 && (v & NE_MCMDR_RESET))
			w[0] = w[1] = 0;
		for (i = 0; i < 2; i++)
			if ((at = strstr(line, names[i])) && sscanf(at + 7, "%*u] = %x", &v) == 1)
				w[i] = v;
	}
	fclose(f);
	return w[0] == ((uint32_t)mac[0] << 24 | mac[1] << 16 | mac[2] << 8 | mac[3]) &&
	       w[1] == ((uint32_t)mac[4] << 24 | mac[5] << 16);
}

/* Which PHY the driver takes, and how it sets it up. */
static void phy(void)
{
	static const struct phy_write offer = { 5, PHY_ANAR, AN_ALL }, restart = { 5, PHY_BMCR, BMCR_AUTO | BMCR_RESTART };
	const struct qt_device *d = qt_case->devices[0];
	uint8_t other[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x99 };
	struct phy_write w[8];
	uint32_t asked;
	unsigned n;

	phy_writes(w, 8, &asked);
	qt_check(asked == 0xffffffff, "all 32 addresses are asked for a PHY: %08x", asked);
	/* two registers at each of the addresses 0 to 4, then 100 Mbit/s without negotiation at 5 */
	qt_inject(d->name, 0, NE_MIID, 0xffff, qt_fault("other-phy") ? 8 : 10);
	qt_inject_also(d->name, 0, NE_MIID, BMSR_LINK | BMCR_100 | BMCR_FULL, 1000000);
	qt_rescan();
	if (!start(mac1))
		return;
	qt_run(1200000);
	n = phy_writes(w, 8, &asked);
	qt_check(asked == 0x3f, "the PHY at address 5 is found, and no other asked: %08x", asked);
	qt_check(n == 2 && !memcmp(&w[0], &offer, sizeof offer) && !memcmp(&w[1], &restart, sizeof restart),
		 "it is told once to offer 10 and 100 Mbit/s and to negotiate: %u writes", n);
	frames_pass("wire1", mac1, 1);

	/* now it reads as if both had been written */
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(!(reg(d, NE_MCMDR) & RUNS), 1000), "disabled");
	phy_writes(w, 8, &asked);
	qt_inject(d->name, 0, NE_MIID, BMCR_AUTO, 1);		/* BMCR, and then ANAR */
	qt_inject_also(d->name, 0, NE_MIID, AN_ALL, 1);
	qt_inject_also(d->name, 0, NE_MIID, BMSR_LINK | BMCR_AUTO | BMSR_AUTO_DONE | AN_100_FULL, 1000000);
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled again");
	n = phy_writes(w, 8, &asked);
	qt_check(asked == 1u << 5 && n == 0, "a PHY that is set up already keeps its link: %u writes", n);
	frames_pass("wire1", mac1, 3);

	/* the same in power-down */
	qt_check(qt_nic_disable(0) == UDI_OK && QT_WAIT(!(reg(d, NE_MCMDR) & RUNS), 1000), "disabled");
	phy_writes(w, 8, &asked);
	qt_inject(d->name, 0, NE_MIID, BMCR_AUTO | BMCR_POWER_DOWN, 1);
	qt_inject_also(d->name, 0, NE_MIID, AN_ALL, 1);
	qt_inject_also(d->name, 0, NE_MIID, BMSR_LINK | BMCR_AUTO | BMSR_AUTO_DONE | AN_100_FULL, 1000000);
	qt_check(qt_nic_enable(0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 1, 2000), "enabled once more");
	n = phy_writes(w, 8, &asked);
	qt_check(n == 1 && !memcmp(&w[0], &restart, sizeof restart), "one that is powered down is woken: %u writes", n);
	qt_check(ctrl(UDI_NIC_SET_CURR_MAC, other, 6, 0, UDI_OK) && passes(other, other) && address_written(other),
		 "another station address");
	qt_unbind("npcm_emc");
	check_stopped(d, mac1);
	qt_check(address_written(mac1), "the driver has written the firmware's address back");
	phy_writes(w, 8, &asked);
	qt_run(1200000);
	n = phy_writes(w, 8, &asked);
	qt_check(!n && !asked, "after the unbind nobody asks it");
}

/* ---- errors -------------------------------------------------------------- */

/* The descriptors, four words each at a distance of 64 bytes. */
static uint32_t *ring(const struct qt_device *d, unsigned first, unsigned i)
{
	return (uint32_t *)qt_ram(reg(d, first), RING * 64) + 16 * i;
}

/* The descriptor of the only received frame, which the driver has not seen. */
static uint32_t *received(const struct qt_device *d)
{
	uint32_t *found = NULL;
	unsigned i, n = 0;

	for (i = 0; i < RING; i++)
		if (!(ring(d, NE_RXDLSA, i)[RD_STATUS] & RD_OWNER)) {
			found = ring(d, NE_RXDLSA, i);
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
		bool tag;
	} cases[] = {
		{ "a length of 65535", 0, RD_LENGTH, false },
		{ "a length of 65535 and a tag", 0, RD_LENGTH, true },
		{ "a length of 1519 and a tag", RD_LENGTH, 1519, true },
		{ "a length of 1515 and no tag", RD_LENGTH, 1515, false },
		{ "a length of 13", RD_LENGTH, 13, false },
		{ "no length", RD_LENGTH, 0, false },
		{ "no mark for success", RD_GOOD, 0, false },
		{ "a bad checksum", 0, 1u << 17, false },
		{ "an odd nibble", 0, 1u << 21, false },
		{ "the mark for a runt", 0, 1u << 22, false },
	};
	const struct qt_device *d = qt_case->devices[0];
	uint8_t f[300];
	unsigned k;
	uint32_t *w;

	if (!start(mac1))
		return;
	for (k = 0; k < sizeof cases / sizeof *cases; k++) {
		qt_hold_interrupts(true);
		nic_frame(f, mac1, nic_peer, sizeof f, 100 + k);
		if (cases[k].tag) {	/* with one, 1518 bytes are allowed */
			f[12] = 0x81;
			f[13] = 0x00;
		}
		qt_send_frame("wire1", f, sizeof f);
		if (!QT_WAIT(reg(d, NE_MISTA) & NE_RX_GOOD, 100))
			qt_fatal("no frame arrived");
		w = received(d);
		if (!qt_fault("good-status"))
			w[RD_STATUS] = (w[RD_STATUS] & ~cases[k].clear) | cases[k].set;
		qt_hold_interrupts(false);
		nic_send("wire1", mac1, 300, 200 + k);
		qt_check(nic_in(mac1, 300, 200 + k, 0) && info_of(0).rx_errors == k + 1, "a frame with %s is dropped",
			 cases[k].what);
	}
	qt_check(info_of(0).rx_packets == k, "the others arrived");

	/* one that the EMC gives back without having sent it */
	qt_hold_interrupts(true);
	mk_nic_tx(0, (uint8_t[NIC_MAX]){ 0 }, 100);
	if (!QT_WAIT(reg(d, NE_MISTA) & NE_TX(NE_TX_DONE), 100))
		qt_fatal("no frame left");
	ring(d, NE_TXDLSA, 0)[TD_STATUS] = 100 | 1u << 22;	/* aborted */
	qt_hold_interrupts(false);
	qt_run(10000);
	qt_check(info_of(0).tx_errors == 1 && !info_of(0).tx_packets, "a frame that was not sent is an error");
	while (qt_receive_frame("wire1", (uint8_t[2048]){ 0 }, 2048, 1))
		;
	frames_pass("wire1", mac1, 300);
	qt_unbind("npcm_emc");
}

static void too_long(void)
{
	uint8_t f[4000];

	if (!start(mac1))
		return;
	nic_frame(f, mac1, nic_peer, sizeof f, 1);
	qt_send_frame("wire1", f, 1515);
	qt_send_frame("wire1", f, 1518);
	qt_send_frame("wire1", f, 1519);
	qt_send_frame("wire1", f, 1600);
	qt_send_frame("wire1", f, sizeof f);
	nic_send("wire1", mac1, NIC_MAX, 2);
	qt_check(nic_in(mac1, NIC_MAX, 2, 0), "only the frame of 1514 bytes arrives");
	qt_check(info_of(0).rx_errors == 2, "the driver has dropped two, the EMC the others");
	qt_unbind("npcm_emc");
}

/* Real DMA errors: the buffers or the next descriptor are where nothing is. */
static void bus_errors(void)
{
	const struct qt_device *d = qt_case->devices[0];
	const bool good = qt_fault("good-buffers");
	struct complaints c;
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t before, i;
	unsigned k;

	if (!start(mac1))
		return;
	frames_pass("wire1", mac1, 1);
	before = info_of(0);
	expect_reset(d);
	for (k = 0; k < RING && !good; k++)
		ring(d, NE_TXDLSA, k)[TD_BUFFER] = NOWHERE;
	nic_frame(f, nic_peer, mac1, 100, 3);
	mk_nic_tx(0, f, 100);
	qt_check(was_reset(d, 100), "the EMC cannot read a frame and is reset");
	i = info_of(0);
	qt_check(i.tx_discards + i.tx_errors == before.tx_discards + before.tx_errors + 1 && i.tx_packets == before.tx_packets,
		 "the frame is lost");
	qt_check(!qt_receive_frame("wire1", got, sizeof got, 100), "and nothing has left");
	frames_pass("wire1", mac1, 4);

	/* the second one in a tick has to wait for the next */
	qt_run(500000);
	for (k = 0; k < 3; k++) {
		expect_reset(d);
		((uint32_t *)qt_ram(reg(d, NE_CRXDSA), 16))[k == 1 ? RD_NEXT : RD_BUFFER] = NOWHERE;
		nic_send("wire1", mac1, 100, 6 + 2 * k);
		if (k == 1) {		/* it finds the next one missing */
			nic_in(mac1, 100, 8, 0);
			nic_send("wire1", mac1, 100, 9);
		}
		qt_check(was_reset(d, 1000), k == 1 ? "nor find a descriptor" : "nor write one");
	}
	frames_pass("wire1", mac1, 20);
	nic_exchange("wire1", mac1, 0);
	c = complaints();
	qt_check(c.packet_read == 1 && c.packet_write == 2 && c.descriptor == 1 && !c.lost && !c.other,
		 "the model saw each error: %u, %u, %u and %u others", c.packet_read, c.packet_write, c.descriptor, c.other);
	nic_unbind("npcm_emc", "wire1", mac1);
	check_stopped(d, mac1);
}

/* 40 frames, more than there are descriptors, while no interrupt comes. */
static void overrun(const struct qt_device *d)
{
	unsigned k;

	qt_hold_interrupts(true);
	for (k = 0; k < 40; k++)
		nic_send("wire1", mac1, 100, 500 + k);
	if (!QT_WAIT(reg(d, NE_MISTA) & NE_RX_NO_DESC, 100))
		qt_fatal("the receiver has not run out of descriptors");
}

static void recovery(void)
{
	const struct qt_device *d = qt_case->devices[0];
	unsigned long before;
	uint32_t *w;
	unsigned k;
	uint8_t f[NIC_MAX], got[2048];
	udi_nic_info_cb_t i;
	struct complaints c;

	if (!start(mac1))
		return;
	nic_frame(f, nic_peer, mac1, 100, 7);

	/* another device on the lines, and causes that are not enabled */
	frames_pass("wire1", mac1, 1);
	before = qt_interrupts(d->name);
	qt_check(!qt_unclaimed() && (reg(d, NE_MISTA) & 0x00800200) == 0x00800200, "TDU and DENI are left pending");
	other_device = true;
	qt_run(10000);
	other_device = false;
	qt_check(qt_unclaimed() > 0 && qt_interrupts(d->name) == before, "the interrupts of another device are refused");
	k = reg(d, NE_MIEN);
	set_reg(d, NE_MIEN, 0);
	nic_send("wire1", mac1, 100, 2);
	if (!QT_WAIT(reg(d, NE_MISTA) & NE_RX_GOOD, 20))
		qt_fatal("no frame arrived");
	before = qt_interrupts(d->name);
	other_device = true;
	qt_run(10000);
	other_device = false;
	qt_check(qt_unclaimed() > 0 && qt_interrupts(d->name) == before && reg(d, NE_MISTA) & NE_RX_GOOD,
		 "also while a frame waits and the EMC's own are not enabled");
	set_reg(d, NE_MIEN, k);
	qt_check(nic_in(mac1, 100, 2, 0), "which arrives once they are");

	/* a receiver that has run out of descriptors, and one that hangs */
	expect_reset(d);
	overrun(d);
	qt_hold_interrupts(false);
	qt_run(20000);
	while (nic_take(got, sizeof got, 5) > 0)
		;
	i = info_of(0);
	qt_check(i.rx_overrun && i.rx_packets >= 1 + RING && reg(d, NE_DMARFC) == 0x800,
		 "after an overrun the receiver goes on without a reset: %u, %u", i.rx_overrun, i.rx_packets);
	frames_pass("wire1", mac1, 3);
	overrun(d);
	if (!qt_fault("receiver-runs"))
		qt_inject(d->name, 0, NE_RXFSM, NE_RXFSM_HUNG | 0x123, 2);
	qt_hold_interrupts(false);
	qt_check(was_reset(d, 100), "one that hangs is reset");
	while (nic_take(got, sizeof got, 5) > 0)
		;
	frames_pass("wire1", mac1, 5);

	/* A receiver that halted at a descriptor, which is free again when the
	 * driver looks: there is nothing to take off the ring, but the EMC must
	 * be told to go on, and before the tick does it. */
	qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0);
	qt_run(20000);
	qt_hold_interrupts(true);
	w = qt_ram(reg(d, NE_CRXDSA), 16);
	w[RD_STATUS] &= ~RD_OWNER;
	nic_send("wire1", mac1, 100, 600);
	if (!QT_WAIT(reg(d, NE_MISTA) & NE_RX_NO_DESC, 20))
		qt_fatal("the receiver has not halted");
	w[RD_STATUS] |= RD_OWN;
	qt_hold_interrupts(false);
	qt_run(5000);
	nic_send("wire1", mac1, 100, 601);
	nic_frame(f, mac1, nic_peer, 100, 601);
	qt_check(nic_take(got, sizeof got, 50) == 100 && !memcmp(f, got, 100),
		 "a halted receiver with nothing on its ring goes on at once");
	nic_frame(f, nic_peer, mac1, 100, 7);

	/* The EMC is told of the frame, but does not look. */
	qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0);
	qt_run(20000);
	expect_reset(d);
	set_reg(d, NE_MCMDR, reg(d, NE_MCMDR) & ~NE_MCMDR_TXON);
	mk_nic_tx(0, f, 100);
	qt_check(!qt_receive_frame("wire1", got, sizeof got, 1), "a wake-up is lost");
	set_reg(d, NE_MCMDR, reg(d, NE_MCMDR) | NE_MCMDR_TXON);
	qt_check(qt_receive_frame("wire1", got, sizeof got, 600) == 100 && !memcmp(f, got, 100) &&
		 reg(d, NE_DMARFC) == 0x800, "the tick repeats it");

	/* a transmitter that stands still */
	i = info_of(0);
	set_reg(d, NE_MCMDR, reg(d, NE_MCMDR) & ~NE_MCMDR_TXON);
	mk_nic_tx(0, f, 100);
	mk_nic_tx(0, f, 100);
	qt_check(!qt_receive_frame("wire1", got, sizeof got, 1000), "the transmitter stands still");
	qt_check(was_reset(d, 5000) && reg(d, NE_MCMDR) & NE_MCMDR_TXON, "the driver notices");
	qt_check(info_of(0).tx_discards == i.tx_discards + 2, "two frames are lost");
	qt_check(nic_out("wire1", mac1, 100, 9), "the next one is not");

	/* a reset that takes too long the first time: 51 rounds of 100 reads */
	qt_inject(d->name, 0, NE_FFTCR, 0, 5200);
	qt_check(qt_nic_ctrl(0, UDI_NIC_HW_RESET, NULL, 0, 0) == UDI_OK && QT_WAIT(mk_nic_link(0) == 0, 1000),
		 "an EMC that does not reset is down");
	qt_check(QT_WAIT(mk_nic_link(0) == 1, 2000), "until it does");
	frames_pass("wire1", mac1, 11);
	c = complaints();
	qt_check(c.diagnostic && !(c.packet_read | c.packet_write | c.descriptor | c.other),
		 "the model complains about register RXFSM and lost frames only");
	nic_unbind("npcm_emc", "wire1", mac1);
	check_stopped(d, mac1);
}

/* ---- bind ---------------------------------------------------------------- */

static void refused(void)
{
	const struct qt_device *d = qt_case->devices[0];
	const uint32_t high = reg(d, NE_CAM0M), low = reg(d, NE_CAM0L);

	if (!start(mac1))
		return;
	qt_unbind("npcm_emc");

	set_reg(d, NE_CAM0M, 0);
	set_reg(d, NE_CAM0L, 0);
	qt_rescan();
	qt_check(!qt_bound("npcm_emc"), "an EMC without an address is refused");
	set_reg(d, NE_CAM0M, high | 0x01000000);
	set_reg(d, NE_CAM0L, low);
	qt_rescan();
	qt_check(!qt_bound("npcm_emc"), "one with that of a group, too");
	set_reg(d, NE_CAM0M, high);

	qt_inject(d->name, 0, NE_FFTCR, 0, 5100);
	qt_rescan();
	qt_check(!qt_bound("npcm_emc") && !qt_injections_left(), "one that does not reset");
	qt_check(!(reg(d, NE_MCMDR) & RUNS) && !reg(d, NE_MIEN), "it is off, though");

	emc1_changing.attrs[0].value = 1000;
	qt_rescan();
	qt_check(!qt_bound("npcm_emc"), "one with a fixed link at 1000 Mbit/s");
	emc1_changing.attrs[0].name = NULL;
	qt_inject(d->name, 0, NE_MIID, 0xffffffff, 64);		/* two registers at 32 addresses */
	qt_rescan();
	qt_check(!qt_bound("npcm_emc") && !qt_injections_left(), "one without a PHY");
	qt_inject(d->name, 0, NE_MIIDA, NE_MIIDA_BUSY, 1100);	/* 11 rounds of 100 reads */
	qt_rescan();
	qt_check(!qt_bound("npcm_emc") && !qt_injections_left(), "one whose MDIO bus hangs");
	emc1_changing.regs[0].size = 0x200;
	qt_rescan();
	qt_check(!qt_bound("npcm_emc"), "one with too few registers");
	emc1_changing.regs[0].size = 0x1000;

	emc1_changing.attrs[0].name = "emc_fixed_link_mbps";
	emc1_changing.attrs[0].value = 10;
	qt_rescan();
	qt_check(start(mac1) && (reg(d, NE_MCMDR) & SPEED) == NE_MCMDR_FULL_DUPLEX && info_of(0).link_mbps == 10,
		 "a fixed link at 10 Mbit/s will do");
	frames_pass("wire1", mac1, 1);
	qt_unbind("npcm_emc");
	check_stopped(d, mac1);
}

/* ---- the cases ----------------------------------------------------------- */

#define WIRES \
	"-nic", "socket,id=net1,model=npcm7xx-emc,fd={link:wire1},mac=52:54:00:12:34:56", \
	"-nic", "socket,id=net2,model=npcm7xx-emc,fd={link:wire2},mac=52:54:00:12:34:57"
#define TWO	.links = { "wire1", "wire2" }, .args = QT_LIST(WIRES)
#define RXFSM	.guest_errors = "it lacks register RXFSM and reports lost frames. The test looks for others"

const struct qt_case qt_cases[] = {
	{ .name = "emc1", .board = &npcm750_evb, .devices = QT_DEVICES(&npcm_emc1), TWO, RXFSM, .run = ethernet },
	{ .name = "emc2", .board = &npcm750_evb, .devices = QT_DEVICES(&npcm_emc2), TWO, RXFSM, .run = ethernet },
	{ .name = "npcm730", .board = &quanta_gsj, .devices = QT_DEVICES(&npcm_emc1), TWO, RXFSM, .run = ethernet },
	{ .name = "both", .board = &npcm750_evb, .devices = QT_DEVICES(&npcm_emc1, &npcm_emc2), TWO, .run = both },
	{ .name = "npcm730-2", .board = &quanta_gsj, .devices = QT_DEVICES(&npcm_emc1, &npcm_emc2), TWO, .run = both },
	{ .name = "filter", .board = &npcm750_evb, .devices = QT_DEVICES(&npcm_emc1), TWO, .run = filter },
	{ .name = "link", .board = &npcm750_evb, .devices = QT_DEVICES(&emc1_phy), TWO, .run = link_state },
	{ .name = "phy", .board = &npcm750_evb, .devices = QT_DEVICES(&emc1_phy), .links = { "wire1", "wire2" },
	  .args = QT_LIST(WIRES, "-trace", "npcm7xx_emc_reg_write"),
	  .guest_errors = "it is the trace of the registers written, which the test reads", .run = phy },
	{ .name = "damage", .board = &npcm750_evb, .devices = QT_DEVICES(&npcm_emc1), TWO, .run = damage },
	{ .name = "too-long", .board = &npcm750_evb, .devices = QT_DEVICES(&npcm_emc1), TWO, .run = too_long },
	{ .name = "bus-errors", .board = &npcm750_evb, .devices = QT_DEVICES(&npcm_emc1), TWO, .run = bus_errors,
	  .guest_errors = "it reports the DMA errors, which the test counts" },
	{ .name = "recovery", .board = &npcm750_evb, .devices = QT_DEVICES(&emc1_shared), TWO, RXFSM, .run = recovery },
	{ .name = "refused", .board = &npcm750_evb, .devices = QT_DEVICES(&emc1_changing), TWO, .run = refused },
	{0}
};
