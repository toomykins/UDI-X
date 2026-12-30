/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The PCI side of the qtest host itself: one device, QEMU's e1000, and its
 * driver udi_em on every kind of host bridge, on little- and big-endian
 * machines. The driver has its full tests in the minikernel.
 */
#include <string.h>
#include <udi.h>
#include "boards/arm-virt.h"
#include "boards/g3beige.h"
#include "boards/pc.h"
#include "boards/sun4u.h"
#include "checks/nic.h"

/* Values of each width and order, written to RAM over the bus and compared in
 * the memory that this process shares with QEMU. */
static void byte_order(void)
{
	const uint64_t value = 0x1122334455667788, at = qt_case->board->ram_base + 0x1000;
	const uint8_t *ram = qt_ram(at, 8);
	unsigned width, i, good = 0;

	for (width = 1; width <= 8; width *= 2) {
		uint64_t part = value >> (64 - 8 * width);

		qt_write(at, width, QT_BIG, part);
		for (i = 0; i < width && ram[i] == 0x11 * (i + 1); i++)
			;
		good += i == width && qt_read(at, width, QT_BIG) == part;
		qt_write(at, width, QT_LITTLE, part);
		for (i = 0; i < width && ram[width - 1 - i] == 0x11 * (i + 1); i++)
			;
		good += i == width && qt_read(at, width, QT_LITTLE) == part;
	}
	qt_check(good == 8, "%u of 8 kinds of access have the right byte order", good);
}

static void ethernet(void)
{
	const uint8_t mac[6] = { 0x52, 0x54, 0x00, 0x12, 0x34, 0x56 };
	unsigned long interrupts;

	byte_order();
	if (!qt_check(qt_bound("udi_em") == 1, "the driver is bound") || !nic_ready(mac))
		return;
	interrupts = qt_interrupts(NULL);
	nic_exchange("wire", mac, 0);
	interrupts = qt_interrupts(NULL) - interrupts;
	qt_check(interrupts > 100, "%lu interrupts", interrupts);
	nic_flood("wire", mac, 0);
	nic_unbind("udi_em", "wire", mac);
}

#define WIRE "-netdev", "socket,id=wire,fd={link:wire}", "-device"
#define CASE(board_, bus) { .name = #board_, .board = &board_, .links = { "wire" }, .run = ethernet, \
			    .args = QT_LIST(WIRE, "e1000,netdev=wire,mac=52:54:00:12:34:56" bus) }
const struct qt_case qt_cases[] = {
	CASE(arm_virt, ""), CASE(sun4u, ",bus=pciB"), CASE(g3beige, ""), CASE(pc, ""), {0}
};
