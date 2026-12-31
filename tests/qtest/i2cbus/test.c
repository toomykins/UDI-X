/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_i2cbus above two controllers. The slaves are two EEPROMs, whose content
 * is a file each, an I/O expander, and one that is described but not there.
 * The generic client of the tests is bound to each of them.
 */
#include <udi.h>
#include "checks/i2c.h"

enum { ROM_A, EXPANDER, NOBODY, ROM_B, UNITS };		/* in the order of the description */
static const uint8_t address[UNITS] = { 0x50, 0x20, 0x31, 0x57 };
#define ROM_SIZE 4096u

#define SLAVES \
	QT_STRING("^i2c_slave0", "test,rom@50"), \
	QT_STRING("^i2c_slave1", "test,expander@20"), \
	/* These are wrong. The bus must pass over them. */ \
	QT_STRING("^i2c_slave2", "test,twice@50"), \
	QT_STRING("^i2c_slave3", "test,reserved@07"), \
	QT_STRING("^i2c_slave4", "test,reserved@78"), \
	QT_STRING("^i2c_slave5", "test,no-address"), \
	QT_STRING("^i2c_slave6", "test,no-multiplexer@70.3.48"), \
	QT_STRING("^i2c_slave7", "test,long@123"), \
	QT_STRING("^i2c_slave8", "@21"), \
	QT_STRING("^i2c_slave9", "test,option@22,rw"), \
	QT_STRING("^i2c_slave10", "test,nobody@31,ro"), \
	QT_STRING("^i2c_slave11", "test,rom@57")
static const struct qt_device aspeed_i2c = QT_I2C_ASPEED(SLAVES), sunxi_i2c = QT_I2C_SUNXI(SLAVES),
	/* The controller's driver is bound and nothing above it. */
	empty_i2c = QT_I2C_ASPEED({0}), useless_i2c = QT_I2C_ASPEED(QT_STRING("^i2c_slave0", "test,rom@70.0.50"));

static uint8_t rom[2][ROM_SIZE];

static void prepare(void)
{
	unsigned i;

	for (i = 0; i < 2; i++) {
		qt_pattern(rom[i], ROM_SIZE, 5 + i);
		rom[i][0x123] ^= qt_fault("changed-image");
		qt_save(i ? "b.img" : "a.img", rom[i], ROM_SIZE);
		rom[i][0x123] ^= qt_fault("changed-image");
	}
}

/* Place a request to read an EEPROM. */
static void ask(int unit, int slot, unsigned at, struct i2c_xfer *x, unsigned size)
{
	x->data[0] = (uint8_t)(at >> 8);
	x->data[1] = (uint8_t)at;
	i2c_start(unit, slot, address[unit], 2, x, 2 + size);
}

static bool right(int unit, unsigned at, const struct i2c_xfer *x, unsigned size)
{
	return x->status == UDI_OK && x->size == 2 + size && !memcmp(x->data + 2, rom[unit == ROM_B] + at, size);
}

static bool reads(int unit, unsigned at, unsigned size)
{
	static struct i2c_xfer x;

	ask(unit, 0, at, &x, size);
	i2c_finish(unit, 0, &x);
	return right(unit, at, &x, size);
}

static bool all_work(void)
{
	return reads(ROM_A, 0x100, 200) && reads(ROM_B, 0x100, 200) &&
	       i2c_transfer(EXPANDER, 0x20, "\x02\x5a", 2, 0)->status == UDI_OK &&
	       i2c_transfer(EXPANDER, 0x20, "\x02", 1, 1)->data[1] == 0x5a;
}

static void children(void)
{
	unsigned i, k, wrong;
	unsigned long before;

	qt_check(qt_bound("i2cbus") == 1 && mk_gio_units() == UNITS, "%d of 12 descriptions are good", mk_gio_units());
	for (i = wrong = 0; i < UNITS; i++)
		wrong += mk_gio_size((int)i) != I2C_MAX ||
			 i2c_transfer((int)i, address[i], NULL, 0, 0)->status != (i == NOBODY ? UDI_STAT_NOT_RESPONDING : UDI_OK);
	qt_check(!wrong, "each child reaches its slave, except for the one that is not there");
	qt_check(all_work(), "both EEPROMs are as in their files, and the expander keeps a byte");
	qt_check(reads(ROM_B, 0, I2C_MAX - 2), "the longest transfer");

	before = qt_interrupts("i2c");
	for (i = wrong = 0; i < UNITS; i++)
		for (k = 0; k < UNITS; k++)
			if (i != k)
				wrong += i2c_transfer((int)i, address[k], "\x02", 1, 1)->status != UDI_STAT_NOT_UNDERSTOOD;
	qt_check(!wrong && qt_interrupts("i2c") == before, "no child reaches the slave of another");
	qt_check(i2c_transfer(ROM_A, 0x51, NULL, 0, 0)->status == UDI_STAT_NOT_RESPONDING,
		 "but it may try an address that is nobody's");
	qt_check(i2c_transfer(ROM_A, 0x20000 | 0x50, "a", 1, 0)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(ROM_A, UDI_GIO_OP_READ, 0x50, rom, 4, 1000) == UDI_STAT_NOT_SUPPORTED &&
		 i2c_transfer(ROM_A, 0x50, NULL, 0, I2C_MAX + 1)->status == UDI_STAT_NOT_UNDERSTOOD,
		 "wrong requests are refused");
	qt_check(i2c_transfer(EXPANDER, 0x20, "\x55\x01\x02", 3, 0)->status == UDI_STAT_NOT_RESPONDING &&
		 i2c_transfer(NOBODY, 0x31, "abc", 3, 5)->status == UDI_STAT_NOT_RESPONDING && all_work(),
		 "after a refused byte and an absent slave the others still work");
}

/* Twelve requests of each child at once. */
static void queues(void)
{
	static struct i2c_xfer x[UNITS][MK_GIO_SLOTS];
	unsigned u, i, good, busy, first = 0, wrong = 0;
	unsigned status;
	unsigned long size;

	for (u = 0; u < UNITS; u++)
		for (i = 0; i < MK_GIO_SLOTS; i++) {
			memset(&x[u][i], 0, sizeof x[u][i]);
			ask((int)u, (int)i, 0x40 * i, &x[u][i], 48);
		}
	/* A child's own requests run in order. The last one's first is done
	 * before the first one's third. */
	qt_check(QT_WAIT(mk_gio_done(ROM_B, 0, &x[ROM_B][0].status, &x[ROM_B][0].size), 1000), "a first request ends");
	for (i = 0; i < 3; i++)
		first += (unsigned)mk_gio_done(ROM_A, (int)i, &x[ROM_A][i].status, &x[ROM_A][i].size);
	qt_check(first <= 2, "the children take turns: the first had %u", first);
	for (u = 0; u < UNITS; u++) {
		for (i = good = busy = 0; i < MK_GIO_SLOTS; i++) {
			if ((u == ROM_B && i == 0) || (u == ROM_A && i < first)) {
				status = x[u][i].status;
				size = x[u][i].size;
			} else {
				i2c_finish((int)u, (int)i, &x[u][i]);
				status = x[u][i].status;
				size = x[u][i].size;
			}
			if (status == UDI_STAT_BUSY)
				busy++;
			else if (u == NOBODY)
				good += status == UDI_STAT_NOT_RESPONDING;
			else if (u == EXPANDER)		/* three registers, one byte written to each */
				good += status == UDI_OK && size == 50;
			else
				good += size == 50 && right((int)u, 0x40 * i, &x[u][i], 48);
		}
		wrong += good + busy != MK_GIO_SLOTS || good < I2C_GIO_QUEUE;
		qt_log("unit %u: %u served, %u refused", u, good, busy);
	}
	qt_check(!wrong, "every child gets its own answers, and BUSY for more than its queue holds");
}

/* What a multiplexer does: keep the bus over several transfers. */
static void hold(void)
{
	static struct i2c_xfer a, b;
	unsigned long flag = qt_fault("no-hold") ? 0 : I2C_SLAVE_HOLD;

	qt_check(i2c_transfer(EXPANDER, 0x20 | flag, "\x02\x33", 2, 0)->status == UDI_OK, "the expander keeps the bus");
	ask(ROM_A, 1, 0x200, &a, 20);
	ask(ROM_B, 1, 0x200, &b, 20);
	qt_run(50000);
	qt_check(!mk_gio_done(ROM_A, 1, &a.status, &a.size) && !mk_gio_done(ROM_B, 1, &b.status, &b.size),
		 "the others wait");
	qt_check(i2c_transfer(EXPANDER, 0x57 | flag, "\x03", 2, 8)->status == UDI_OK, "it may use another's address");
	qt_check(i2c_transfer(EXPANDER, 0x31 | flag, "\x03", 2, 8)->status == UDI_STAT_NOT_RESPONDING, "or a wrong one");
	qt_run(50000);
	qt_check(!mk_gio_done(ROM_A, 1, &a.status, &a.size), "which does not give the bus back");
	qt_check(i2c_transfer(EXPANDER, 0x31 | I2C_SLAVE_HOLD_FAILED, "\x03", 1, 0)->status == UDI_STAT_NOT_RESPONDING,
		 "a last transfer that fails and may be repeated");
	qt_run(50000);
	qt_check(!mk_gio_done(ROM_A, 1, &a.status, &a.size) && !mk_gio_done(ROM_B, 1, &b.status, &b.size),
		 "still nothing for the others");
	qt_check(i2c_transfer(EXPANDER, 0x20 | I2C_SLAVE_HOLD_FAILED, "\x02\x34", 2, 0)->status == UDI_OK,
		 "the same with success gives it back");
	i2c_finish(ROM_A, 1, &a);
	i2c_finish(ROM_B, 1, &b);
	qt_check(right(ROM_A, 0x200, &a, 20) && right(ROM_B, 0x200, &b, 20) && all_work(), "and the others go on");

	/* Without either flag the bus is free after a failure too. */
	i2c_transfer(EXPANDER, 0x20 | I2C_SLAVE_HOLD, "\x02\x34", 2, 0);
	qt_check(i2c_transfer(EXPANDER, 0x31, "\x03", 1, 0)->status == UDI_STAT_NOT_RESPONDING && reads(ROM_A, 0, 20),
		 "a hold also ends with a failed transfer that does not ask to keep it");
}

/* With the bus held by one child, one of its requests on the wire and the rest
 * in the queues, everything above the bus unbinds. */
static void unbind(const char *driver)
{
	static struct i2c_xfer x[UNITS][3];
	unsigned u, i, wrong = 0;

	i2c_transfer(ROM_B, 0x57 | I2C_SLAVE_HOLD, NULL, 0, 0);
	qt_hold_interrupts(true);
	for (u = UNITS; u-- > 0; )
		for (i = 0; i < 3; i++)
			ask((int)u, (int)i, 0x40 * i, &x[u][i], 48);
	qt_run(1000);
	qt_unbind_start(driver);
	qt_run(2000);
	qt_check(!qt_unbound(), "the bus waits for the transfer");
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(qt_unbound(), 500), "and is unbound after it");
	for (u = 0; u < UNITS; u++)
		for (i = 0; i < 3; i++)
			wrong += !mk_gio_done((int)u, (int)i, &x[u][i].status, NULL) || x[u][i].status != UDI_STAT_TERMINATED;
	qt_check(!wrong, "all %u requests came back as terminated", UNITS * 3);
	qt_rescan();
	qt_check(mk_gio_units() == UNITS && all_work(), "bound again, all work");
}

static void run(void)
{
	children();
	queues();
	hold();
	unbind("i2cbus");
	unbind(qt_bound("aspeed_i2c") ? "aspeed_i2c" : "mv64xxx_i2c");
	qt_unbind("i2cbus");
}

static void nothing(void)
{
	qt_check(qt_bound("aspeed_i2c") == 1 && qt_bound("i2cbus") == 0, "a bus without a slave is left to others");
}

#define ROMS(bus) \
	"-drive", "if=none,id=a,format=raw,file={dir}/a.img", "-drive", "if=none,id=b,format=raw,file={dir}/b.img", \
	"-device", "at24c-eeprom,bus=" bus ",address=0x50,rom-size=4096,drive=a", \
	"-device", "at24c-eeprom,bus=" bus ",address=0x57,rom-size=4096,drive=b", \
	"-device", "max7310,bus=" bus ",address=0x20"
const struct qt_case qt_cases[] = {
	{ .name = "aspeed", .board = &i2c_ast2600, .devices = QT_DEVICES(&aspeed_i2c), .prepare = prepare, .run = run,
	  .args = QT_LIST(ROMS("aspeed.i2c.bus.15")) },
	{ .name = "sunxi", .board = &i2c_orangepi, .devices = QT_DEVICES(&sunxi_i2c), .prepare = prepare, .run = run,
	  .args = QT_LIST(ROMS("i2c")) },
	{ .name = "empty", .board = &i2c_ast2600, .devices = QT_DEVICES(&empty_i2c), .run = nothing },
	{ .name = "useless", .board = &i2c_ast2600, .devices = QT_DEVICES(&useless_i2c), .run = nothing },
	{0}
};
