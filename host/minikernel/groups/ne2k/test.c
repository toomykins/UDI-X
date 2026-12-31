/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two RTL8029 cards through the Acess2 NE2000 driver and the network mapper.
 * See chiptest.h and ../tulip/nictest.h. */
#include "chiptest.h"

static int
gone(void)
{
	mk_u16 port = (mk_u16)wire_pci->bar[0].base;

	return (mk_inb(port + CMD) == 0xFF && mk_inb(port + ISR) == 0xFF) ||
	       (!mk_inb(port + CMD) && !mk_inb(port + ISR));
}

static void
test(void)
{
	mk_udi_report();
	wire_pci = mk_pci_by_id(0x10EC, 0x8029, 0);
	user_pci = mk_pci_by_id(0x10EC, 0x8029, 1);
	if (!wire_pci || !user_pci) {
		mk_fail("cards missing");
		return;
	}
	chip((mk_u16)wire_pci->bar[0].base);
	nic_bar = 0x10;
	nic_gone = gone;
	(void)(binding() && user_net() && lengths() && odd_lengths() && overflow() &&
	       duplex() && filter() && bad_headers() && lost_interrupts() && reset() &&
	       down_and_up() && reload() && absent_card() && unbind());
}

MK_GROUP = { .name = "ne2k", .test = test };
