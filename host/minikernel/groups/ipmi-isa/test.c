/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's ISA IPMI interfaces with udi_ipmi. run.sh gives them the same ports
 * and lines. */
#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "ipmi_test.h"

#define DEVICE	0x0001		/* IPI0001, with the class of a PCI interface */

static int is(const char *variant) { return !udi_strcmp(mk_variant(), variant); }

/* Mask the line at the first 8259. The kernel writes its own mask only when an
 * interrupt comes. */
static void
block(const mk_pci_dev_t *dev, int stop)
{
	mk_u8 mask = mk_inb(0x21), bit = (mk_u8)(1U << dev->irq);

	mk_outb(0x21, stop ? mask | bit : mask & ~bit);
}

static void
setup(void)
{
	static mk_isa_dev_t kcs = {
		.vendor = MK_ISA_VENDOR, .device = DEVICE, .cls = 0x0C, .sub = 0x07,
		.progif = 1, .reg = { { 0xCA2, 2, 0 } }, .irq = { 5 }
	}, bt = {
		.vendor = MK_ISA_VENDOR, .device = DEVICE, .cls = 0x0C, .sub = 0x07,
		.progif = 2, .reg = { { 0xE4, 3, 0 } }, .irq = { 7 }
	};

	if (is("swapped")) {
		kcs.irq[0] = 7;
		bt.irq[0] = 5;
	} else if (is("polled")) {
		kcs.reg[0].base = 0xCA8;
		bt.reg[0].base = 0x1E4;
		kcs.irq[0] = bt.irq[0] = 0;
	}
	mk_isa_add(&kcs);
	if (!is("badfru"))
		mk_isa_add(&bt);
}

static void
test(void)
{
	struct ipmi_test t = { .sim = is("swapped"), .polled = is("polled"), .block = block };
	int u;

	mk_udi_report();
	if (is("absent")) {
		if (mk_bound("udi_ipmi") == 0 && mk_gio_units() == 0)
			mk_pass("ipmi: nothing at these ports, no driver");
		else
			mk_fail("ipmi: bound without a device");
		return;
	}
	for (u = 0; u < 2; u++)
		t.dev[u] = mk_pci_by_id(MK_ISA_VENDOR, DEVICE, u);
	ipmi_test(&t);
}

MK_GROUP = { .name = "ipmi-isa", .test = test, .setup = setup };
