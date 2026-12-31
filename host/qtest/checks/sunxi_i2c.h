/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * For tests of I2C device drivers above udi_mv64xxx_i2c, on boards with an
 * Allwinner controller: its description, a small I2C master that reaches the
 * devices past the driver, and the bytes that the driver puts on the bus.
 *
 * In these QEMU machines "bus=i2c" in a -device option is the controller at
 * TWI_H3 or TWI_A10.
 */
#ifndef QT_CHECK_SUNXI_I2C_H
#define QT_CHECK_SUNXI_I2C_H
#include <stdio.h>
#include <string.h>
#include "qtest.h"

#define TWI_A10		0x01c2ac00	/* interrupt 7, also on the R40 */
#define TWI_H3		0x01f02400	/* interrupt 44 */
#define TWI_DATA	0x08
#define TWI_CNTR	0x0c
#define TWI_STAT	0x10
#define TWI_ERROR	0x00		/* a status: bus error */
#define TWI_LOST	0x38		/* another master was faster */

#define A31_I2C		"allwinner,sun6i-a31-i2c"
#define A10_I2C		"allwinner,sun4i-a10-i2c"

/* The controller, as the first device of a case. */
#define TWI(addr, line, compat, ...) { \
	.name = "twi", .compatible = { compat }, \
	.regs = { { .base = (addr), .size = 0x400, .widths = 4 } }, .irqs = { QT_LINE(line) }, \
	.attrs = { __VA_ARGS__ }, \
}
/* Slave n on its bus, "atmel,24c32@50", as udi_i2cbus expects it (i2c_slave.h). */
#define I2C_SLAVE(n, slave)	QT_STRING("^i2c_slave" #n, slave)

/* ---- the test's own transfers, while the driver is idle ----------------------- */

static inline uint64_t twi_base(void) { return qt_case->devices[0]->regs[0].base; }

static inline void twi_phase(unsigned bits, unsigned status)
{
	unsigned flag = strcmp(qt_case->devices[0]->compatible[0], A10_I2C) ? 8 : 0, s;

	qt_write(twi_base() + TWI_CNTR, 4, QT_LITTLE, 0x40 | bits | flag);
	s = (unsigned)qt_read(twi_base() + TWI_STAT, 4, QT_LITTLE);
	if (s != status)
		qt_fatal("the test's own transfer: status %02x instead of %02x", s, status);
}

static inline void twi_put(unsigned byte, unsigned status)
{
	qt_write(twi_base() + TWI_DATA, 4, QT_LITTLE, byte);
	twi_phase(0, status);
}

/* Registers or cells of a device whose pointer has one byte. */
static inline void twi_own_write(unsigned address, unsigned from, const uint8_t *data, unsigned size)
{
	twi_phase(0x20, 0x08);
	twi_put(address << 1, 0x18);
	twi_put(from, 0x28);
	while (size--)
		twi_put(*data++, 0x28);
	twi_phase(0x10, 0xf8);
}

static inline void twi_own_read(unsigned address, unsigned from, uint8_t *data, unsigned size)
{
	twi_phase(0x20, 0x08);
	twi_put(address << 1, 0x18);
	twi_put(from, 0x28);
	twi_phase(0x20, 0x10);
	twi_put(address << 1 | 1, 0x40);
	while (size--) {
		twi_phase(size ? 4 : 0, size ? 0x50 : 0x58);
		*data++ = (uint8_t)qt_read(twi_base() + TWI_DATA, 4, QT_LITTLE);
	}
	twi_phase(0x10, 0xf8);
}

/* ---- what was sent on the bus ----------------------------------------------------- */

/* With these in a case, for twi_sent(). */
#define TWI_TRACE	"-trace", "allwinner_i2c_write"
#define TWI_TRACED	.guest_errors = "the trace of register writes"

/* The bytes sent so far, addresses included. Fills in max of them at most. */
static inline unsigned twi_sent(uint8_t *bytes, unsigned max)
{
	char line[256], *at;
	unsigned n = 0, value;
	FILE *f;

	qt_qemu_finish();
	f = fopen(qt_path("guest-errors.log"), "r");
	if (!f)
		qt_fatal("there is no trace");
	while (fgets(line, sizeof line, f))
		if (strstr(line, "allwinner_i2c_write") && strstr(line, "write DATA [") && (at = strstr(line, "<- ")) &&
		    sscanf(at + 3, "%x", &value) == 1) {
			if (n == max)
				qt_fatal("more than %u bytes on the bus", max);
			bytes[n++] = (uint8_t)value;
		}
	fclose(f);
	return n;
}

#endif
