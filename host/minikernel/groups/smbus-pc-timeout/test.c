/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Recovery of udi_i801 from a transfer that does not end. Without interrupts,
 * QEMU's controllers are busy when the status is read for the first time after
 * START and have finished the next time. This driver is built to give up after
 * one look. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "i2c_gio.h"

static unsigned
read_byte(void)
{
	mk_u8 b[2] = { 0, 0 };

	return mk_gio(0, I2C_GIO_OP_XFER, 0x50 | 1UL << 32, b, 2, 1000);
}

static const mk_pci_dev_t *dev;

static void
setup(void)
{
	dev = mk_pci_by_id(0x8086, 0x2930, 0);
	if (dev)	/* on, but its interrupts go to the firmware */
		mk_pci_write(dev->bdf, 0x40, 1, 0x03);
	else
		dev = mk_pci_by_id(0x8086, 0x7113, 0);
}

static void
test(void)
{
	unsigned k, st;
	mk_u8 sts;

	mk_udi_report();
	if (!dev || mk_gio_units() != 1) {
		mk_fail("smbus: %d bus(es)", mk_gio_units());
		return;
	}
	for (k = 0; k < 5; k++) {
		/* UDI_STAT_BUSY here would mean that the last one still runs */
		st = read_byte();
		sts = mk_inb((mk_u16)dev->bar[4].base);
		if (st != UDI_STAT_TIMEOUT || sts != 0) {
			mk_fail("smbus: transfer %u: status %x, register %02x", k, st, sts);
			return;
		}
	}
	mk_pass("smbus: 5 transfers timed out and left the controller idle");
	if (mk_unbind("udi_i801", 1000))
		mk_pass("smbus: unbound");
	else
		mk_fail("smbus: unbind did not finish");
}

MK_GROUP = { .name = "smbus-pc-timeout", .test = test, .setup = setup };
