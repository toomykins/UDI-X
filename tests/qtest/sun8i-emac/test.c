/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_sun8i_emac against the H3's Ethernet controller on orangepi-pc and the
 * R40's GMAC on bpim2u, with the test at the other end of the wire. */
#include <udi.h>
#include "boards/bpim2u.h"
#include "boards/orangepi-pc.h"
#include "checks/nic.h"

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
}

const struct qt_case qt_cases[] = {
	{ .name = "ethernet", .board = &orangepi_pc, .devices = QT_DEVICES(&h3_emac), .links = { "wire" },
	  .args = QT_LIST("-nic", "socket,fd={link:wire},mac=52:54:00:12:34:56"), .run = ethernet },
	/* The board also has the A10's EMAC, so name the NIC. */
	{ .name = "r40", .board = &bpim2u, .devices = QT_DEVICES(&r40_gmac), .links = { "wire" },
	  .args = QT_LIST("-nic", "socket,fd={link:wire},mac=52:54:00:12:34:56,model=gmac"), .run = ethernet },
	{0}
};
