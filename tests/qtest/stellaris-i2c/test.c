/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_stellaris_i2c on both boards, with an EEPROM whose content is a file. The
 * controller's own registers show whether the bus was left free.
 */
#include <udi.h>
#include "boards/stellaris.h"
#include "checks/i2c.h"

#define ROM		0x57
#define NOBODY		0x31
#define ROM_SIZE	4096u

/* Blocks for counted reads, with the count first. */
#define BLOCK_5		0x200
#define BLOCK_32	0x240
#define BLOCK_0		0x280
#define BLOCK_33	0x2c0

#define MSA	0x00
#define MCS	0x04
#define  BUSY		0x01
#define  ERROR		0x02
#define  ADRACK		0x04
#define  DATACK		0x08
#define  ARBLST		0x10
#define  IDLE		0x20
#define  BUSBSY		0x40
#define MDR	0x08
#define MTPR	0x0c
#define MIMR	0x10
#define MRIS	0x14
#define MICR	0x1c
#define MCR	0x20

static uint8_t rom[ROM_SIZE];

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(LM3S_I2C0 + offset, 4, QT_LITTLE);
}

static void set(unsigned offset, uint32_t value)
{
	qt_write(LM3S_I2C0 + offset, 4, QT_LITTLE, value);
}

static void prepare(void)
{
	qt_pattern(rom, ROM_SIZE, 9);
	rom[BLOCK_5] = 5;
	rom[BLOCK_32] = 32;
	rom[BLOCK_0] = 0;
	rom[BLOCK_33] = 33;
	rom[0x123] ^= qt_fault("changed-image");
	qt_save("rom.img", rom, ROM_SIZE);
	rom[0x123] ^= qt_fault("changed-image");
}

static struct i2c_xfer *rom_read(unsigned at, unsigned size, unsigned long flags)
{
	uint8_t number[2] = { (uint8_t)(at >> 8), (uint8_t)at };

	return i2c_transfer(0, ROM | flags, number, 2, size);
}

static bool reads(unsigned at, unsigned size)
{
	const struct i2c_xfer *x = rom_read(at, size, 0);

	return x->status == UDI_OK && x->size == 2 + size && !memcmp(x->data + 2, rom + at, size);
}

/* STOP was sent and no interrupt is left. */
static bool idle(void)
{
	return !(reg(MCS) & BUSBSY) && reg(MRIS) == 0;
}

static bool bound(void)
{
	return qt_check(qt_bound("stellaris_i2c") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == I2C_MAX && idle() &&
			reg(MCR) == 0x10, "the driver and its client are bound");
}

/* ---- transfers --------------------------------------------------------------- */

static void data(void)
{
	static uint8_t page[2 + 16], file[16];
	unsigned long before = qt_interrupts("i2c");
	unsigned i;

	qt_check(reads(0x100, 200) && idle(), "200 bytes are those of the file");
	qt_check(qt_interrupts("i2c") - before == 202, "with an interrupt for each byte: %lu",
		 qt_interrupts("i2c") - before);
	qt_check(reads(0, I2C_MAX - 2), "the longest transfer");

	page[0] = 0x04;
	qt_pattern(page + 2, 16, 77);
	qt_check(i2c_transfer(0, ROM, page, 18, 0)->status == UDI_OK && idle(), "a write of 16 bytes");
	memcpy(rom + 0x400, page + 2, 16);
	qt_qemu_finish();
	qt_load("rom.img", 0x400, file, 16);
	qt_check(!memcmp(file, page + 2, 16) && reads(0x3f0, 48), "is in the file, and among its neighbours");
	qt_check(i2c_transfer(0, ROM, "\x04\x00", 2, 0)->status == UDI_OK &&
		 !memcmp(i2c_transfer(0, ROM, NULL, 0, 16)->data, rom + 0x400, 16) &&
		 !memcmp(i2c_transfer(0, ROM, NULL, 0, 16)->data, rom + 0x410, 16) &&
		 i2c_transfer(0, ROM, NULL, 0, 1)->data[0] == rom[0x420] && idle(), "transfers that only write or read");

	for (i = 5; i <= 32; i += 27) {
		const struct i2c_xfer *x = rom_read(i == 5 ? BLOCK_5 : BLOCK_32, 33, I2C_GIO_COUNTED);

		qt_check(x->status == UDI_OK && x->size == 3 + i && x->data[2] == i &&
			 !memcmp(x->data + 3, rom + (i == 5 ? BLOCK_5 : BLOCK_32) + 1, i) && idle(),
			 "the slave asks for %u bytes and gets them read", i);
	}
	qt_check(rom_read(BLOCK_0, 33, I2C_GIO_COUNTED)->status == UDI_STAT_DATA_ERROR && idle() &&
		 rom_read(BLOCK_33, 33, I2C_GIO_COUNTED)->status == UDI_STAT_DATA_ERROR && idle() && reads(0x500, 9),
		 "counts of 0 and 33 are errors, and the bus is free after them");
}

static void refusals(void)
{
	static uint8_t bytes[4];
	unsigned long before;

	qt_check(i2c_transfer(0, NOBODY, "abc", 3, 5)->status == UDI_STAT_NOT_RESPONDING && idle(), "nobody at the address");
	qt_check(i2c_transfer(0, NOBODY, NULL, 0, 5)->status == UDI_STAT_NOT_RESPONDING && idle(), "nor for reading");
	before = qt_interrupts("i2c");
	qt_check(i2c_transfer(0, 0x80 | ROM, NULL, 0, 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 i2c_transfer(0, I2C_SLAVE_HOLD | ROM, NULL, 0, 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 rom_read(BLOCK_5, 32, I2C_GIO_COUNTED)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 i2c_transfer(0, ROM, NULL, 0, I2C_MAX + 1)->status == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, I2C_GIO_OP_XFER, 5ull << 32 | ROM, bytes, 4, 1000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, ROM, bytes, 4, 1000) == UDI_STAT_NOT_SUPPORTED &&
		 i2c_transfer(0, ROM, NULL, 0, 0)->status == UDI_STAT_NOT_SUPPORTED &&
		 qt_interrupts("i2c") == before, "wrong requests, and an address alone, do not reach the bus");
	qt_check(reads(0x600, 30), "after all that it works");
}

/* ---- errors that the model does not have ----------------------------------------- */

/* The status after so many good bytes, from the driver's view. */
static unsigned fails(unsigned good_bytes, uint32_t status, unsigned count)
{
	const struct i2c_xfer *x;

	qt_inject("i2c", 0, MCS, status, count);
	qt_inject_skip(good_bytes);
	x = rom_read(0x140, 4, 0);
	if (qt_injections_left())
		return ~0u;
	return x->status;
}

static void errors(void)
{
	uint64_t began;
	unsigned ms;

	qt_check(fails(0, ERROR | ADRACK | BUSBSY, 1) == UDI_STAT_NOT_RESPONDING && idle(),
		 "the slave refuses its address: STOP");
	qt_check(fails(1, ERROR | DATACK | BUSBSY, 1) == UDI_STAT_NOT_RESPONDING && idle(), "and a byte: STOP");
	qt_check(fails(1, ERROR | ARBLST | BUSBSY, 1) == UDI_STAT_ABORTED, "another master wins the bus");
	/* The driver leaves the bus to the other one, whom the model lacks. */
	set(MCS, 4);
	qt_check(fails(1, ARBLST | BUSBSY, 1) == UDI_STAT_ABORTED, "also if that is not called an error");
	set(MCS, 4);
	qt_check(reads(0x100, 20) && idle(), "and later it is free");
	qt_check(fails(1, 0xffffffff, 1) == UDI_STAT_HW_PROBLEM, "a status of all ones");
	set(MCS, 4);

	qt_check(fails(2, BUSY, 3) == UDI_OK && idle(), "a byte that takes a while");
	began = qt_now();
	qt_check(fails(2, BUSY, 36) == UDI_STAT_TIMEOUT, "one that never ends");
	ms = (unsigned)((qt_now() - began) / 1000000);
	qt_check(ms >= 35 && ms <= 40 && reg(MCR) == 0x10 && reg(MTPR) == 24 && idle() && reads(0x100, 20),
		 "after %u ms the controller is reset and works", ms);

	/* The error, then STOP that does not end. */
	qt_inject("i2c", 0, MCS, ERROR | DATACK | BUSBSY, 1 + 10);
	qt_check(rom_read(0x140, 4, 0)->status == UDI_STAT_NOT_RESPONDING && !qt_injections_left() && idle() &&
		 reads(0x100, 20), "a STOP that does not end: reset");
}

static void lost_interrupts(void)
{
	uint64_t began = qt_now();
	unsigned ms;

	qt_hold_interrupts(true);
	qt_check(reads(0x700, 10), "without interrupts the driver looks by itself");
	ms = (unsigned)((qt_now() - began) / 1000000);
	qt_check(ms >= 10 && ms <= 15, "each byte takes a millisecond: %u", ms);
	qt_hold_interrupts(false);
	qt_run(3000);
	/* On a shared line another device's interrupt is not this one's. */
	qt_unclaimed();
	qt_check(reads(0x700, 10), "and with them again");
}

/* ---- queue and unbind -------------------------------------------------------------- */

static void queue(void)
{
	static struct i2c_xfer many[MK_GIO_SLOTS];
	unsigned i, good = 0, busy = 0;

	for (i = 0; i < MK_GIO_SLOTS; i++) {
		many[i].data[0] = (uint8_t)i;
		many[i].data[1] = 0;
		i2c_start(0, (int)i, ROM, 2, &many[i], 2 + 40);
	}
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		i2c_finish(0, (int)i, &many[i]);
		busy += many[i].status == UDI_STAT_BUSY;
		good += many[i].status == UDI_OK && !memcmp(many[i].data + 2, rom + 0x100 * i, 40);
	}
	qt_check(good >= I2C_GIO_QUEUE && good + busy == MK_GIO_SLOTS, "12 requests at once: %u served, %u refused",
		 good, busy);
}

static void unbind(void)
{
	i2c_unbind_busy("stellaris_i2c", 0, I2C_GIO_OP_XFER, ROM, 40);
	qt_check(idle() && reg(MCR) == 0, "the controller is off");
	qt_rescan();
	qt_check(bound() && reads(0x100, 200), "bound again, it works");
}

static void eeprom(void)
{
	if (!bound())
		return;
	qt_check(reg(MTPR) == 24, "SCL has 100 kHz with a clock of 50 MHz");
	data();
	refusals();
	errors();
	lost_interrupts();
	queue();
	unbind();
}

/* ---- the display of the other board ------------------------------------------------- */

static void board811(void)
{
	if (!bound())
		return;
	qt_check(reg(MTPR) == 6, "SCL has at most 100 kHz with 12.5 MHz");
	qt_check(reads(0x100, 200), "the EEPROM");
	qt_check(i2c_transfer(0, 0x3d, "\x80\xae", 2, 0)->status == UDI_OK && idle(), "the display takes a command");
	qt_check(i2c_transfer(0, 0x3c, "\x80\xae", 2, 0)->status == UDI_STAT_NOT_RESPONDING, "nobody beside it");
	unbind();
}

/* ---- descriptions and hardware that the driver must refuse --------------------------- */

static struct qt_device odd = {
	.name = "i2c", .compatible = { "ti,lm3s-i2c" },
	.regs = { { .base = LM3S_I2C0, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(8) },
};

static bool refused(void)
{
	qt_rescan();
	qt_run(10000);
	return qt_bound("stellaris_i2c") == 0 && mk_gio_units() == 0;
}

static void probe(void)
{
	bound();
	qt_check(reg(MTPR) == 24, "without a clock rate the fastest clock is assumed");
	odd.regs[0].size = 4;
	qt_check(refused(), "too few registers");
	odd.regs[0].size = 0x1000;
	odd.irqs[0].kind = QT_IRQ_NONE;
	qt_check(refused(), "no interrupt");
	odd.irqs[0] = (struct qt_irq)QT_LINE(8);
	qt_inject("i2c", 0, MCR, 0xffffffff, ~0u);
	qt_check(refused(), "nothing at this address");
	qt_inject("i2c", 0, MTPR, 0, ~0u);
	qt_check(refused(), "a register that does not keep its value");
	qt_inject("i2c", 0, 0, 0, 0);

	/* Firmware was in the middle of a transfer. */
	set(MCR, 0x10);
	set(MSA, ROM << 1);
	set(MDR, 0);
	set(MIMR, 1);
	set(MCS, 3);
	qt_check((reg(MCS) & BUSBSY) && reg(MRIS) == 1, "firmware has left the bus busy and an interrupt");
	qt_rescan();
	qt_check(bound() && reads(0x100, 20), "the driver frees it");
}

#define I2C(clock) { \
	.name = "i2c", .compatible = { "ti,lm3s-i2c" }, \
	.regs = { { .base = LM3S_I2C0, .size = 0x1000, .widths = 4 } }, .irqs = { QT_LINE(8) }, \
	.attrs = { QT_U32("plat_clock_frequency", clock) }, \
}
static const struct qt_device fast = I2C(50000000), slow = I2C(12500000);

#define EEPROM QT_LIST("-drive", "if=none,id=rom,format=raw,file={dir}/rom.img", \
		       "-device", "at24c-eeprom,bus=i2c,address=0x57,rom-size=4096,drive=rom")
const struct qt_case qt_cases[] = {
	{ .name = "eeprom", .board = &lm3s6965evb, .devices = QT_DEVICES(&fast), .prepare = prepare, .run = eeprom,
	  .args = EEPROM },
	{ .name = "lm3s811", .board = &lm3s811evb, .devices = QT_DEVICES(&slow), .prepare = prepare, .run = board811,
	  .args = EEPROM },
	{ .name = "probe", .board = &lm3s6965evb, .devices = QT_DEVICES(&odd), .prepare = prepare, .run = probe,
	  .args = EEPROM },
	{0}
};
