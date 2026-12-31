/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * For tests of udi_versatile_i2c and what is above it: the boards, and a bus
 * master of the test's own for the same two wires.
 *
 *   vexpress-a9                0x10016000, a SiI9022 at 0x39, its display's EDID at 0x50
 *   versatilepb, realview-eb   0x10002000, a DS1338 at 0x68
 *
 * -device ...,bus=i2c puts another slave there.
 */
#ifndef QT_CHECK_VERSATILE_I2C_H
#define QT_CHECK_VERSATILE_I2C_H
#include "qtest.h"

#define VEXPRESS_I2C	0x10016000u
#define VERSATILE_I2C	0x10002000u

#define QT_VERSATILE_I2C(address, ...) { \
	.name = "i2c", .compatible = { "arm,versatile-i2c" }, \
	.regs = { { .base = (address), .size = 0x1000, .widths = 4 } }, .attrs = { __VA_ARGS__ }, \
}

/* ---- the wires ----------------------------------------------------------------- */

#define WIRE_SCL	1u
#define WIRE_SDA	2u

static inline uint32_t wire_base(void)
{
	return (uint32_t)qt_case->devices[0]->regs[0].base;
}

static inline unsigned wires(void)
{
	return (unsigned)qt_read(wire_base(), 4, QT_LITTLE);
}

static inline void wire(unsigned bit, bool high)
{
	qt_write(wire_base() + (high ? 0 : 4), 4, QT_LITTLE, bit);
}

static inline void wire_start(void)
{
	wire(WIRE_SDA, true);
	wire(WIRE_SCL, true);
	wire(WIRE_SDA, false);
	wire(WIRE_SCL, false);
}

static inline void wire_stop(void)
{
	wire(WIRE_SDA, false);
	wire(WIRE_SCL, true);
	wire(WIRE_SDA, true);
}

/* The top n of nine bits. Returns what was on the bus. */
static inline unsigned wire_bits(unsigned value, unsigned n)
{
	unsigned in = 0;

	while (n--) {
		wire(WIRE_SDA, value & 0x100);
		wire(WIRE_SCL, true);
		in = in << 1 | !!(wires() & WIRE_SDA);
		wire(WIRE_SCL, false);
		value <<= 1;
	}
	return in;
}

static inline void wire_send(unsigned byte)
{
	if (wire_bits(byte << 1 | 1, 9) & 1)
		qt_fatal("the test's own transfer: 0x%02x is refused", byte);
}

static inline unsigned wire_receive(bool last)
{
	return wire_bits(0x1fe | last, 9) >> 1;
}

/* n bytes from a slave with register numbers of so many bytes. */
static inline void wire_read(unsigned address, unsigned reg, unsigned reg_bytes, uint8_t *to, unsigned n)
{
	wire_start();
	wire_send(address << 1);
	if (reg_bytes == 2)
		wire_send(reg >> 8);
	wire_send(reg & 0xff);
	wire_start();
	wire_send(address << 1 | 1);
	while (n--)
		*to++ = (uint8_t)wire_receive(!n);
	wire_stop();
}

#endif
