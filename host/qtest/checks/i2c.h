/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * For tests of the drivers above udi_i2cbus, with one bus on each of two
 * boards that have no slaves of their own there:
 *
 *   bus 15 of ast2600-evb, udi_aspeed_i2c, -device ...,bus=aspeed.i2c.bus.15
 *   R_TWI of orangepi-pc, udi_mv64xxx_i2c, -device ...,bus=i2c
 *
 * QT_I2C_ASPEED(...) and QT_I2C_SUNXI(...) describe them, with the slaves as
 * attributes: QT_STRING("^i2c_slave0", "ti,tmp105@48"). No interrupt line is
 * intercepted on the first, so a case can have the lines of a slave.
 */
#ifndef QT_CHECK_I2C_H
#define QT_CHECK_I2C_H
#include <string.h>
#include "../common/i2c/i2c_gio.h"
#include "../common/i2c/i2c_slave.h"
#include "qtest.h"
#include "mk_gio.h"

#define I2C_ASPEED	0x1e78a000u
#define I2C_ASPEED_BUS	(I2C_ASPEED + 0x800)
#define I2C_SUNXI	0x01f02400u

#define QT_I2C_ASPEED(...) { \
	.name = "i2c", .compatible = { "aspeed,ast2600-i2c-bus" }, \
	.regs = { { .base = I2C_ASPEED_BUS, .size = 0x80, .widths = 4 } }, \
	.irqs = { QT_PENDING(I2C_ASPEED, 1u << 15) }, \
	.attrs = { QT_U32("plat_clock_frequency", 100000000), __VA_ARGS__ }, \
}
#define QT_I2C_SUNXI(...) { \
	.name = "i2c", .compatible = { "allwinner,sun6i-a31-i2c" }, \
	.regs = { { .base = I2C_SUNXI, .size = 0x400, .widths = 4 } }, .irqs = { QT_LINE(44) }, \
	.attrs = { QT_U32("plat_clock_frequency", 24000000), __VA_ARGS__ }, \
}

static const struct qt_board i2c_ast2600 = { .name = "ast2600-evb", .qemu = "arm", .machine = "ast2600-evb" };
static const struct qt_board __attribute__((unused)) i2c_orangepi = {
	.name = "orangepi-pc", .qemu = "arm", .machine = "orangepi-pc",
	.ram_base = 0x40000000, .ram_size = 1024 << 20,
	.intercept = { .path = "/machine/soc/gic" },
};

/* ---- transfers through a client that is bound to a slave ---------------------- */

#define I2C_MAX	1024u		/* the longest transfer of both controllers */

struct i2c_xfer {
	unsigned status;
	unsigned long size;	/* of the buffer that came back */
	uint8_t data[I2C_MAX + 8];
};

static inline void i2c_start(int unit, int slot, unsigned long lo, unsigned out, struct i2c_xfer *x, unsigned size)
{
	if (mk_gio_start(unit, slot, I2C_GIO_OP_XFER, (unsigned long)out << 32 | lo, x->data, size))
		qt_fatal("unit %d takes no request", unit);
}

static inline void i2c_finish(int unit, int slot, struct i2c_xfer *x)
{
	if (!QT_WAIT(mk_gio_done(unit, slot, &x->status, &x->size), 2000))
		qt_fatal("a transfer is not completed");
}

/* Write and then read. The bytes read are in the result behind those written. */
static inline struct i2c_xfer *i2c_transfer(int unit, unsigned long lo, const void *out, unsigned n_out, unsigned n_in)
{
	static struct i2c_xfer x;

	memset(&x, 0xee, sizeof x);
	if (n_out)
		memcpy(x.data, out, n_out);
	i2c_start(unit, 0, lo, n_out, &x, n_out + n_in);
	i2c_finish(unit, 0, &x);
	return &x;
}

/* ---- transfers past all drivers, while they are idle --------------------------- */

/* One step of the test's own master on bus 15 of ast2600-evb. */
static inline unsigned i2c_step(unsigned command, unsigned byte)
{
	unsigned status;

	qt_write(I2C_ASPEED_BUS + 0x20, 4, QT_LITTLE, byte);
	qt_write(I2C_ASPEED_BUS + 0x14, 4, QT_LITTLE, command);
	status = (unsigned)qt_read(I2C_ASPEED_BUS + 0x10, 4, QT_LITTLE);
	byte = (unsigned)qt_read(I2C_ASPEED_BUS + 0x20, 4, QT_LITTLE) >> 8 & 0xff;
	qt_write(I2C_ASPEED_BUS + 0x10, 4, QT_LITTLE, status);
	if (status & 2)
		qt_fatal("the test's own transfer: nobody answers to step 0x%x", command);
	return byte;
}

/* Registers of a slave with 8-bit register numbers. */
static inline unsigned i2c_peek(unsigned address, unsigned reg)
{
	unsigned value;

	i2c_step(0x03, address << 1);
	i2c_step(0x02, reg);
	i2c_step(0x03, address << 1 | 1);
	value = i2c_step(0x18, 0);
	i2c_step(0x20, 0);
	return value;
}

static inline void i2c_poke(unsigned address, unsigned reg, unsigned value)
{
	i2c_step(0x03, address << 1);
	i2c_step(0x02, reg);
	i2c_step(0x02, value);
	i2c_step(0x20, 0);
}

/* The slave does not acknowledge its address in the transfer that begins after
 * so many more interrupts. Each step on the bus of ast2600-evb has one, and so
 * has the STOP. Requests must be on their way already. */
static inline void i2c_refuse_after(unsigned interrupts)
{
	unsigned long at = qt_interrupts("i2c") + interrupts;

	if (!QT_WAIT(qt_interrupts("i2c") >= at, 1000) || qt_interrupts("i2c") != at)
		qt_fatal("the test has missed the start of a transfer");
	qt_inject("i2c", 0, 0x10, 2, 1);
}

/* ---- unbind a driver above the bus, or the bus, with work outstanding ------------- */

/* Twelve requests when only eight fit, and unbind with the bus standing still. A
 * transfer is on the wire then. */
static inline void i2c_unbind_busy(const char *driver, int unit, unsigned op, unsigned long lo, unsigned size)
{
	static uint8_t data[MK_GIO_SLOTS][64];
	unsigned i, status, terminated = 0, busy = 0;

	qt_hold_interrupts(true);
	for (i = 0; i < MK_GIO_SLOTS; i++)
		mk_gio_start(unit, (int)i, op, lo, data[i], size);
	qt_run(1000);
	qt_unbind_start(driver);
	qt_run(2000);
	qt_check(!qt_unbound(), "%s waits for the transfer", driver);
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(qt_unbound(), 500), "and is unbound after it");
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(unit, (int)i, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			busy += status == UDI_STAT_BUSY;
		}
	qt_check(terminated + busy == MK_GIO_SLOTS && terminated >= 8, "%u requests came back as terminated, %u as busy",
		 terminated, busy);
}

/* ---- a property of a QEMU device, by its path ------------------------------------ */

static inline void i2c_set(const char *path, const char *property, int value)
{
	qt_qmp("{\"execute\": \"qom-set\", \"arguments\": {\"path\": \"%s\", \"property\": \"%s\", \"value\": %d}}",
	       path, property, value);
}

#endif
