/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The PL011 of AArch64 virt with udi_pl011, on the platform bus. */
#include "group.h"
#include "port_test.h"

#define CLOCK	24000000UL
#define REG(r)	REG32(VIRT_UART + (r))
#define IBRD	0x24
#define FBRD	0x28
#define LCR_H	0x2C
#define IMSC	0x38

/* UARTLCR_H: word length in bits 6:5, FIFOs 4, even 2, parity 1 */
static int
line_is(unsigned long baud, unsigned bits, int even)
{
	unsigned long d = (CLOCK * 4 + baud / 2) / baud;	/* in 64ths */

	return REG(IBRD) == d >> 6 && REG(FBRD) == (d & 63) &&
	       REG(LCR_H) == ((bits - 5) << 5 | 0x10U | (even ? 6U : 0));
}

static int
quiet(void)
{
	return REG(IMSC) == 0;
}

static void
test(void)
{
	const mk_plat_dev_t *uart = mk_plat_by_compatible("arm,pl011", 0);
	struct port_test port = {
		.driver = "pl011", .type = 0 /* UDI_X_SERIAL_TYPE_OTHER */,
		.bad_baud = 1600000, .line_is = line_is, .quiet = quiet,
		.blocking = 1
	};

	if (!uart) {
		mk_fail("no arm,pl011 in the device tree");
		return;
	}
	port.line = uart->irq[0];
	port_test(&port);
}

MK_GROUP = { .name = "plat-pl011", .test = test, .compatible = "arm,pl011" };
