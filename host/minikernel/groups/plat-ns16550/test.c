/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The 16550 of RV64 virt with udi_uart16550, on the platform bus. */
#include "group.h"
#include "port_test.h"

#define CLOCK	3686400UL
#define REG(r)	REG8(VIRT_UART + (r))
#define TYPE_16550A	4		/* UDI_X_SERIAL_TYPE_16550A */

static int
line_is(unsigned long baud, unsigned bits, int even)
{
	unsigned lcr = REG(3), divisor;

	REG(3) = (mk_u8)(lcr | 0x80);
	mk_io_fence();
	divisor = REG(0) | (unsigned)REG(1) << 8;
	mk_io_fence();
	REG(3) = (mk_u8)lcr;
	return divisor == CLOCK / 16 / baud && lcr == bits - 5 + (even ? 0x18U : 0);
}

static int
quiet(void)
{
	return REG(1) == 0;
}

static void
test(void)
{
	const mk_plat_dev_t *uart = mk_plat_by_compatible("ns16550a", 0);
	struct port_test port = {
		.driver = "udi_uart", .type = TYPE_16550A, .bad_baud = 460800,
		.line_is = line_is, .quiet = quiet
	};

	if (!uart) {
		mk_fail("no ns16550a in the device tree");
		return;
	}
	port.line = uart->irq[0];
	port_test(&port);
}

MK_GROUP = { .name = "plat-ns16550", .test = test, .compatible = "ns16550a" };
