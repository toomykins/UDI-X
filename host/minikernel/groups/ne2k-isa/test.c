/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two NE2000 cards on the ISA bus through the Acess2 driver and the network
 * mapper, and a third that is only declared. See ../ne2k/chiptest.h and
 * ../tulip/nictest.h. */
#define UDI_VERSION	0x101
#include <udi.h>
#include "chiptest.h"

#define DEVICE		0x80D6		/* PNP80D6 */
#define USER		0x300		/* as run.sh has them */
#define WIRE		0x320
#define ABSENT		0x340
#define ECHOES		16000U		/* in drive.py */
#define WINDOW		8U

/* An 8259 input that waits for edges sees one interrupt only if the card's line
 * goes low in between. If a second reason comes while the driver handles the
 * first, the line can stay high for ever, and only the driver's timer helps.
 * The host answers each frame at once, so that a received frame often meets the
 * end of a transmission. Each pass runs UDI, and waits for an interrupt if there
 * is nothing to do. A reason that stays for 100 passes without an interrupt is
 * lost. With interrupts it is only the next one. */
static int
edges(void)
{
	unsigned rx = 0, tx = 0, stuck = 0, len;
	mk_u64 end = mk_ticks + MS, irqs = 0;

	if (!mk_host("echo", 0, 0))
		return 0;
	while (rx < ECHOES) {
		if (tx < ECHOES && tx - rx < WINDOW) {
			make_test(tx, 60 + tx % 50);
			tx += mk_nic_tx(wire, out, 60 + tx % 50) == 0;
		}
		while ((len = receive(0)) != 0) {
			if (number() != rx || len != 60 + rx % 50)
				return mk_fail("edges: frame %u of %u bytes, not %u", number(),
					       len, rx);
			rx++;
			end = mk_ticks + MS;
		}
		stuck = (mk_inb(WIRE + ISR) & 0x3F) && mk_irq_count(wire_pci->irq) == irqs ?
			stuck + 1 : 0;
		irqs = mk_irq_count(wire_pci->irq);
		if (stuck == 100)
			return mk_fail("edges: an interrupt is lost after %u frames", rx);
		if (mk_ticks > end)
			return mk_fail("edges: %u frames of %u, command %02x, status %02x", rx,
				       tx, mk_inb(WIRE + CMD), mk_inb(WIRE + ISR));
	}
	return mk_pass("wire: %u frames sent back at once, no interrupt lost", rx);
}

static void
test(void)
{
	mk_u64 irqs;

	mk_udi_report();
	wire_pci = mk_pci_by_id(MK_ISA_VENDOR, DEVICE, 0);
	user_pci = mk_pci_by_id(MK_ISA_VENDOR, DEVICE, 1);
	chip(WIRE);
	nic_shared = 0;
	if (!binding())
		return;
	if (!udi_strcmp(mk_variant(), "wrongirq")) {
		irqs = mk_irq_count(wire_pci->irq);
		if (exchange("exchange") && mk_irq_count(wire_pci->irq) == irqs)
			mk_fail("exchange: no interrupt on line %d", wire_pci->irq);
		return;
	}
	(void)(user_net() && lengths() && odd_lengths() && overflow() &&
	       duplex() && edges() && filter() && bad_headers() && lost_interrupts() && reset() &&
	       down_and_up() && reload() && unbind());
}

#define NE2000(port, line) \
	{ .vendor = MK_ISA_VENDOR, .device = DEVICE, .reg = { { port, 0x20, 0 } }, .irq = { line } }

/* mk_unbind() takes the first one: wire. */
static const mk_isa_dev_t isa[] = {
	NE2000(WIRE, 5), NE2000(USER, 9), NE2000(ABSENT, 7), { 0 }
};

MK_GROUP = { .name = "ne2k-isa", .test = test, .isa = isa };
