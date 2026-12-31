/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sun8i_emac against the H3's Ethernet controller on orangepi-pc and the
 * R40's GMAC on bpim2u, with the test at the other end of the wire. */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "boards/bpim2u.h"
#include "boards/orangepi-pc.h"
#include "checks/nic.h"

/* In QEMU's trace of writes to the PHY: how often its register 9, the offer of
 * 1000 Mbit/s, was cleared before a negotiation. Anything else in that register
 * or in the log is wrong. */
static unsigned withdrawn(void)
{
	unsigned n = 0, reg, value;
	bool cleared = false;
	char line[256];
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("QEMU's log cannot be read");
	while (fgets(line, sizeof line, f)) {
		if (sscanf(line, "allwinner_sun8i_emac_mii_write_reg MII write: reg=0x%x value=0x%x", &reg, &value) != 2 ||
		    (reg == 9 && value))
			qt_check(false, "QEMU: %s", line);
		else if (reg == 9)
			cleared = true;
		else if (reg == 0 && value & 0x8000)	/* a reset of the PHY */
			cleared = false;
		else if (reg == 0 && value & 0x200)	/* negotiate */
			n += cleared;
	}
	fclose(f);
	return n;
}

/* QEMU's PHY does not do 1000 Mbit/s. In the search for a PHY the driver reads
 * its two identifiers and its status. Bit 8 of the status says that it does. */
static void gigabit_phy(const uint8_t *mac)
{
	uint8_t frame[2048];

	qt_check(!withdrawn(), "a PHY for 100 Mbit/s has no other offer to withdraw");
	qt_inject("emac", 0, 0x4c, 0x0141, 3);
	qt_rescan();
	qt_check(QT_WAIT(qt_bound("sxiemac") == 1 && mk_nic_link(0) == 1, 20000) && !qt_injections_left() &&
		 withdrawn() == 1, "a gigabit PHY must not offer 1000 Mbit/s");
	while (qt_receive_frame("wire", frame, sizeof frame, 10))
		;
	qt_check(nic_out("wire", mac, 1000, 8000), "and the link works");
}

static void ethernet(void)
{
	const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
	/* QEMU 8.2.2 takes 64 as the smallest length without the checksum, and
	 * has no address filter. */
	const unsigned quirks = NIC_PADS_TO_64 | NIC_NO_FILTER;
	const uint64_t base = qt_case->board == &bpim2u ? R40_GMAC : H3_EMAC;
	unsigned long interrupts;

	if (!qt_check(qt_bound("sxiemac") == 1, "the driver is bound") || !nic_ready(mac))
		return;
	interrupts = qt_interrupts("emac");
	nic_exchange("wire", mac, quirks);
	interrupts = qt_interrupts("emac") - interrupts;
	qt_check(interrupts > 100, "%lu interrupts", interrupts);
	nic_flood("wire", mac, quirks);
	nic_unbind("sxiemac", "wire", mac);
	qt_check(!(qt_read(base + 0x24, 4, QT_LITTLE) >> 31) && !(qt_read(base + 0x10, 4, QT_LITTLE) >> 31),
		 "receiver and transmitter are off");
	if (qt_case->board == &bpim2u)
		gigabit_phy(mac);
}

const struct qt_case qt_cases[] = {
	{ .name = "ethernet", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_emac), .links = { "wire" },
	  .args = QT_LIST("-nic", "socket,fd={link:wire},mac=52:54:00:12:34:56"), .run = ethernet },
	/* The board also has the A10's EMAC, so name the NIC. */
	{ .name = "r40", .board = &bpim2u, .devices = QT_DEVICES(&r40_gmac), .links = { "wire" },
	  .args = QT_LIST("-nic", "socket,fd={link:wire},mac=52:54:00:12:34:56,model=gmac",
			  "-trace", "allwinner_sun8i_emac_mii_write_reg"), .run = ethernet,
	  .guest_errors = "they are the trace of writes to the PHY, and withdrawn() looks for others" },
	{0}
};
