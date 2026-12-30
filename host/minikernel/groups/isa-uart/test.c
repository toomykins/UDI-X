/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A fixed-resource device of the PC: COM2 with udi_uart16550. */
#include "group.h"
#include "port_test.h"

#define COM2	0x2F8
#define IRQ	3
#define TYPE_16550A	4		/* UDI_X_SERIAL_TYPE_16550A */

static int
line_is(unsigned long baud, unsigned bits, int even)
{
	unsigned lcr = mk_inb(COM2 + 3), divisor;

	mk_outb(COM2 + 3, (mk_u8)(lcr | 0x80));
	divisor = mk_inb(COM2) | (unsigned)mk_inb(COM2 + 1) << 8;
	mk_outb(COM2 + 3, (mk_u8)lcr);
	return divisor == 115200 / baud && lcr == bits - 5 + (even ? 0x18U : 0);
}

static int
quiet(void)
{
	return mk_inb(COM2 + 1) == 0;
}

static void
test(void)
{
	static const struct port_test com2 = {
		.driver = "udi_uart", .line = IRQ, .type = TYPE_16550A,
		.bad_baud = 230400, .line_is = line_is, .quiet = quiet
	};

	port_test(&com2);
}

static const mk_isa_dev_t isa[] = {
	{ .vendor = MK_ISA_VENDOR, .device = 0x0501,
	  .reg = { { COM2, 8, 0 } }, .irq = { IRQ } },
	{ 0 }
};

MK_GROUP = { .name = "isa-uart", .test = test, .isa = isa };
