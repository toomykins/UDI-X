/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's PCI IPMI interfaces with udi_ipmi: two functions of one slot. */
#define UDI_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "ipmi_test.h"

#define VENDOR	0x1234
#define DEVICE	0x1112

static int is(const char *variant) { return !udi_strcmp(mk_variant(), variant); }

/* INTx Disable in the PCI command register */
static void
block(const mk_pci_dev_t *dev, int stop)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);

	mk_pci_write(dev->bdf, 4, 2, stop ? cmd | 0x400 : cmd & ~0x400U);
}

/* I/O decoding, in the same register */
static void
hide(const mk_pci_dev_t *dev, int gone)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);

	mk_pci_write(dev->bdf, 4, 2, gone ? cmd & ~1U : cmd | 1);
}

/* A board without a usable line, so that the driver has to poll. */
static void
setup(void)
{
	if (is("polled"))
		((mk_pci_dev_t *)mk_pci_by_id(VENDOR, DEVICE, 0))->irq = 0xFF;
}

static void
test(void)
{
	struct ipmi_test t = { .sim = is("swapped"), .polled = is("polled"),
			       .no_bmc = is("nobmc"), .block = block, .hide = hide };
	int u;

	mk_udi_report();
	for (u = 0; u < 2; u++)
		t.dev[u] = mk_pci_by_id(VENDOR, DEVICE, u);
	if (t.dev[1] && !t.polled && t.dev[0]->irq != t.dev[1]->irq)
		mk_fail("ipmi: lines %u and %u, not one", t.dev[0]->irq, t.dev[1]->irq);
	ipmi_test(&t);
}

MK_GROUP = { .name = "ipmi-pci", .test = test, .setup = setup };
