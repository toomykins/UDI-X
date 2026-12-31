/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_opentitan_spi with a flash chip behind the second controller: "ssi" is the
 * name of both buses, and QEMU takes that one. The test is the client and speaks
 * the chip's protocol.
 *
 * The model of the controller never drives its chip select. chip_select() does it,
 * as the hardware would, from what the driver writes. */
#include <string.h>
#include <udi.h>
#include "ibex.h"
#include "../common/spi/spi_gio.h"
#include "mk_gio.h"

/* Registers, from OpenTitan's documentation of spi_host. */
#define INTR_STATE	0x00
#define INTR_ENABLE	0x04
#define CONTROL		0x10
#define  SW_RST		0x40000000u
#define  OUTPUT_EN	0x20000000u
#define STATUS		0x14
#define CONFIGOPTS	0x18
#define COMMAND		0x20
#define RXDATA		0x24
#define TXDATA		0x28
#define ERROR_STATUS	0x30
#define EVENT_ENABLE	0x34
#define ONES		0xffffffffu

#define HOLD	SPI_GIO_HOLD
#define MHZ	1000000u
#define CLOCK	QT_U32("plat_clock_frequency", OPENTITAN_SPI1_CLOCK)
#define CHIP	QT_STRING("spi_cs0_compatible", "jedec,spi-nor"), QT_U32("spi_cs0_max_hz", 20 * MHZ)
#define SPI1(extra_, size_, ...) { .name = "spi", .compatible = { "lowrisc,opentitan-spi" }, \
	.regs = { { .base = OPENTITAN_SPI1, .size = size_, .widths = 4, .extra = extra_ } }, \
	.irqs = { QT_LINE(133), QT_LINE(134) }, .attrs = { __VA_ARGS__ } }

/* ---- what the model lacks ------------------------------------------------------ */

static bool active;			/* the chip select */
static bool outputs, ending;
static unsigned commands, selects;

static void select_chip(bool on)
{
	if (on && !active)
		selects++;
	active = on;
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, !on);
}

static uint32_t get(const uint8_t *b)
{
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

static void set(uint8_t *b, uint32_t v)
{
	unsigned i;

	for (i = 0; i < 4; i++)
		b[i] = (uint8_t)(v >> 8 * i);
}

/* A segment has ended when the controller is ready again and has bytes. */
static bool ended(void)
{
	return (REG(STATUS) & 0x81000000) == 0x80000000;
}

static void chip_select(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)width;
	if (ending && ended()) {
		select_chip(false);
		ending = false;
	}
	if (!write)
		return;
	if (offset == CONTROL) {
		outputs = get(bytes) & OUTPUT_EN;
		if (!outputs || (get(bytes) & SW_RST)) {
			select_chip(false);
			ending = false;
		}
	} else if (offset == COMMAND && outputs) {
		select_chip(true);
		commands++;
		ending = !(get(bytes) & 0x200);
	}
}

/* The same, and the controller counts as the RTL does: the length is one less than
 * the bytes, STATUS has the number of words received and the byte order, reaching
 * that number is an event, and no word is lost after a reset. */
static unsigned received;		/* words */
static bool fresh;

static void as_hardware(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	uint32_t v = get(bytes);

	chip_select(offset, bytes, width, write);
	if (offset == STATUS && !write) {
		if (v != ONES)
			set(bytes, v | 0x80400000 | ((v & 0x01000000) ? 0 : received << 8));
	} else if (offset == RXDATA && !write) {
		received--;
	} else if (offset == ERROR_STATUS && !write && v != ONES) {
		set(bytes, v & ~4u);	/* from the last word, which may be partial */
	} else if (offset == CONTROL && write && (v & SW_RST)) {
		received = 0;
		fresh = true;
	} else if (offset == TXDATA && write && fresh) {
		POKE(TXDATA, 0);
		fresh = false;
	} else if (offset == EVENT_ENABLE && write) {
		set(bytes, v & 4 ? 0x10 : 0);
	} else if (offset == COMMAND && write) {
		received += ((v & 0x1ff) + 4) / 4;
		set(bytes, v + 1);
	}
}

const struct qt_device spi_model = SPI1(chip_select, 0x1000, CLOCK, CHIP);
const struct qt_device spi_hardware = SPI1(as_hardware, 0x1000, CLOCK, CHIP);

/* ---- the client ------------------------------------------------------------------ */

static unsigned long settings(uint32_t lo, uint32_t hz)
{
	return (unsigned long)hz << 32 | lo;
}

static unsigned xfer(uint32_t lo, uint32_t hz, void *data, size_t size)
{
	return mk_gio(0, SPI_GIO_OP_XFER, settings(lo, hz), data, size, 5000);
}

static uint32_t limit(unsigned which)
{
	uint8_t b[SPI_LIMITS_SIZE];

	if (mk_gio(0, SPI_GIO_OP_LIMITS, 0, b, sizeof b, 1000) != UDI_OK)
		qt_fatal("no limits");
	return get(b + which);
}

static void ready(void)
{
	if (qt_bound("otspi") != 1 || mk_gio_units() != 1)
		qt_fatal("the driver or its client is not bound");
	qt_check(!active, "the driver and its client are bound");
}

#define FLASH_SIZE	(1u << 20)
#define FILLED		(128u << 10)
#define FLASH_SEED	0xf1
static uint8_t want[FLASH_SIZE], image[FLASH_SIZE], buffer[65536];

void spi_image(void)
{
	qt_pattern(image, FILLED, FLASH_SEED);
	qt_save_sparse("flash.img", image, FILLED, FLASH_SIZE);
}

static unsigned flash(void *data, size_t size)
{
	return xfer(0, 0, data, size);
}

/* A command with an address, and size bytes after them in buffer + 4. */
static unsigned flash_at(uint8_t command, uint32_t at, size_t size)
{
	buffer[0] = command;
	buffer[1] = at >> 16;
	buffer[2] = at >> 8;
	buffer[3] = at;
	return flash(buffer, 4 + size);
}

static bool flash_done(void)
{
	uint8_t status[2];
	unsigned i;

	for (i = 0, status[1] = 1; i < 100 && (status[1] & 1); i++) {
		status[0] = 5;
		if (flash(status, 2) != UDI_OK)
			return false;
	}
	return !(status[1] & 1);
}

static bool write_enable(void)
{
	uint8_t enable = 6;

	return flash(&enable, 1) == UDI_OK;
}

static bool chip_answers(void)
{
	uint8_t id[4] = { 0x9f };

	return flash(id, 4) == UDI_OK && id[1] == 0x20 && id[2] == 0x20 && id[3] == 0x14 && !active;
}

void spi_flash_chip(void)
{
	static const size_t sizes[] = { 1, 2, 3, 4, 5, 8, 247, 248, 249, 251, 500, 501, 4096, 20001 };
	unsigned i, good = 0;
	unsigned long before;
	uint8_t status[2] = { 5 };

	ready();
	qt_load("flash.img", 0, want, sizeof want);
	qt_check(limit(SPI_LIM_MAX_HZ) == 20 * MHZ && limit(SPI_LIM_MIN_HZ) == 367 && limit(SPI_LIM_CS) == 0 &&
		 limit(SPI_LIM_LENGTH) == mk_gio_size(0) && limit(SPI_LIM_FLAGS) == 0x13 &&
		 limit(SPI_LIM_WORDS) == 0x80008080, "the limits are right");
	qt_check(chip_answers(), "the chip is an M25P80");
	qt_check((REG(CONFIGOPTS) & 0xffff) == 1, "12 MHz: divisor %u", REG(CONFIGOPTS) & 0xffff);

	if (qt_fault("changed-flash"))
		want[0x1234 + 7 + 200] ^= 1;
	before = qt_interrupts(NULL);
	commands = selects = 0;
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		uint32_t at = 0x1234 + 7 * (i / 5);

		memset(buffer, 0, sizeof buffer);
		good += flash_at(0x03, at, sizes[i]) == UDI_OK && !memcmp(buffer + 4, want + at, sizes[i]);
	}
	qt_check(good == i && selects == i, "%u of %u reads of 1 to 20001 bytes are what the image has", good, i);
	qt_check(qt_interrupts(NULL) - before >= commands, "%lu interrupts for %u segments", qt_interrupts(NULL) - before, commands);

	memcpy(buffer, "\x03\0\x20\0", 4);
	qt_check(xfer(HOLD | SPI_GIO_WORD(32), 0, buffer, 4) == UDI_OK && active &&
		 xfer(HOLD | SPI_GIO_WORD(32), 0, buffer, 400) == UDI_OK && active && !memcmp(buffer, want + 0x2000, 400) &&
		 xfer(SPI_GIO_WORD(32), 0, buffer, 512) == UDI_OK && !active && !memcmp(buffer, want + 0x2190, 512),
		 "a command and two answers in words of 32 bits, with the chip held");
	memcpy(buffer, "\x03\0\x20\0", 4);
	qt_check(xfer(SPI_GIO_WORD(16), 0, buffer, 514) == UDI_OK && !memcmp(buffer + 4, want + 0x2000, 510), "words of 16 bits");

	qt_check(write_enable() && flash_at(0xd8, 0x10000, 0) == UDI_OK && flash_done(), "a sector is erased");
	memset(want + 0x10000, 0xff, 0x10000);
	qt_pattern(buffer + 4, 256, 3);
	memcpy(want + 0x18100, buffer + 4, 256);
	qt_check(write_enable() && flash_at(0x02, 0x18100, 256) == UDI_OK && flash_done(), "and a page programmed");
	/* Without the end of the select each time the chip would ignore this. */
	qt_check(write_enable() && flash(status, 2) == UDI_OK && (status[1] & 2), "write enable shows in its status");
	qt_qemu_finish();
	qt_load("flash.img", 0, image, sizeof image);
	qt_check(!memcmp(image, want, sizeof want), "the image has both, and nothing else changed");
}

void spi_refused(void)
{
	/* 48 MHz / (2 * (div + 1)), and the chip's 20 MHz */
	static const struct { uint32_t lo, hz, options; } set[] = {
		{ 0, ONES, 0x01110001 }, { SPI_GIO_CPHA, 12 * MHZ, 0x41110001 }, { SPI_GIO_CPOL, 11999999, 0x81110002 },
		{ SPI_GIO_CPHA | SPI_GIO_CPOL, MHZ, 0xc1110017 }, { 0, 367, 0x0111ff73 },
	};
	static const struct { uint32_t lo, hz; size_t size; unsigned status; const char *what; } bad[] = {
		{ 0x80, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "an unknown flag" },
		{ 0, 366, 1, UDI_STAT_NOT_UNDERSTOOD, "a clock below the slowest" },
		{ HOLD | SPI_GIO_NO_CS, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "a hold of nothing" },
		{ SPI_GIO_NO_CS, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "clocks for nobody" },
		{ SPI_GIO_LOOP, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "the loop" },
		{ HOLD, MHZ, 0, UDI_STAT_NOT_SUPPORTED, "a hold without data" },
		{ SPI_GIO_WORD(33), MHZ, 4, UDI_STAT_NOT_UNDERSTOOD, "words of 33 bits" },
		{ SPI_GIO_WORD(7), MHZ, 4, UDI_STAT_NOT_SUPPORTED, "words of 7 bits" },
		{ SPI_GIO_WORD(32), MHZ, 6, UDI_STAT_NOT_UNDERSTOOD, "one and a half words" },
		{ 0, MHZ, 65536, UDI_STAT_NOT_UNDERSTOOD, "too many bytes" },
	};
	uint8_t b[4] = { 0 };
	unsigned i, st;

	ready();
	for (i = 0; i < sizeof set / sizeof *set; i++) {
		st = xfer(set[i].lo, set[i].hz, b, 1);
		qt_check(st == UDI_OK && REG(CONFIGOPTS) == set[i].options && !active, "mode %u at %u Hz: %08x", set[i].lo & 3,
			 set[i].hz, REG(CONFIGOPTS));
	}
	commands = 0;
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		st = xfer(bad[i].lo, bad[i].hz, buffer, bad[i].size);
		qt_check(st == bad[i].status, "%s: status %u", bad[i].what, st);
	}
	qt_check(mk_gio(0, UDI_GIO_OP_READ, 0, b, 1, 1000) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(0, SPI_GIO_OP_LIMITS, 0, buffer, SPI_LIMITS_SIZE - 1, 1000) == UDI_STAT_NOT_UNDERSTOOD,
		 "another operation and a short buffer");
	qt_check(!commands && !active && xfer(0, MHZ, NULL, 0) == UDI_OK && !commands, "nothing reached the bus");

	b[0] = 0x9f;
	qt_check(xfer(HOLD, MHZ, b, 1) == UDI_OK && active, "the chip is held");
	qt_check(xfer(HOLD, 2 * MHZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD && xfer(HOLD | SPI_GIO_CPHA, MHZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 active, "no other clock or mode meanwhile");
	qt_check(xfer(HOLD, MHZ, NULL, 0) == UDI_OK && active && xfer(HOLD, MHZ, b, 3) == UDI_OK && b[0] == 0x20 && b[2] == 0x14,
		 "it goes on answering");
	qt_check(xfer(0, MHZ, NULL, 0) == UDI_OK && !active && chip_answers(), "an empty transfer lets it go");
}

/* Registers read as if the controller were stuck, busy, or gone. */
void spi_errors(void)
{
	uint64_t start;
	unsigned st, i, stuck = DEVICE == &spi_model ? 0x81000000 : 0x80000000;

	ready();
	qt_check(chip_answers(), "the chip answers");
	buffer[0] = 0x9f;
	qt_check(xfer(HOLD, 0, buffer, 1) == UDI_OK && active, "the chip is held");
	start = qt_now();
	qt_inject("spi", 0, STATUS, stuck, ~0u);		/* nothing arrives */
	st = xfer(HOLD, 0, buffer, 600);
	start = (qt_now() - start) / 1000;
	qt_check(st == UDI_STAT_TIMEOUT && !active && !REG(INTR_ENABLE), "nothing arrives: status %u, the chip is let go", st);
	qt_check(start > 2000 && start < 20000, "after %u us", (unsigned)start);
	qt_inject("spi", 0, 0, 0, 0);
	qt_check(chip_answers(), "the next transfer works");

	qt_inject("spi", 0, ERROR_STATUS, 2, 1);
	qt_check(xfer(HOLD, 0, buffer, 10) == UDI_STAT_HW_PROBLEM && !active && !qt_injections_left(), "an overflow is an error");
	qt_check(chip_answers(), "the next transfer works");
	qt_inject("spi", 0, STATUS, 0x01000000, 2);
	qt_check(xfer(0, 0, buffer, 10) == UDI_STAT_HW_PROBLEM && !active && !qt_injections_left(), "so is one that takes no command");
	qt_check(chip_answers(), "the next transfer works");

	qt_inject("spi", 0, STATUS, ONES, ~0u);
	commands = 0;
	qt_check(xfer(0, 0, buffer, 10) == UDI_STAT_NOT_RESPONDING && xfer(0, 0, buffer, 10) == UDI_STAT_NOT_RESPONDING && !commands,
		 "one that is gone is noticed");
	qt_inject("spi", 0, 0, 0, 0);
	qt_check(xfer(HOLD, 0, buffer, 1) == UDI_OK && active, "the chip is held again");
	qt_inject("spi", 0, STATUS, ONES, ~0u);
	st = xfer(0, 0, NULL, 0);
	qt_check(st == UDI_STAT_NOT_RESPONDING, "a controller that is gone does not let go of it: status %u", st);
	qt_inject("spi", 0, STATUS, 0xc1000000, ~0u);
	commands = 0;
	qt_check(xfer(0, 0, buffer, 10) == UDI_STAT_NOT_RESPONDING && !commands, "one that stays active after a reset is not used");
	qt_inject("spi", 0, 0, 0, 0);
	qt_check(chip_answers(), "and it works when it is back");

	qt_unclaimed();
	qt_inject("spi", 0, INTR_ENABLE, 0, 1);
	qt_check(chip_answers() && qt_unclaimed() == 1, "an interrupt of another device is not claimed");
	qt_inject("spi", 0, INTR_STATE, ONES, 1);
	qt_inject_also("spi", 0, INTR_ENABLE, ONES, 1);
	qt_check(chip_answers() && qt_unclaimed() == 1 && !qt_injections_left(), "nor is one when the registers read as ones");

	/* One that is late for its segment. */
	for (i = 0; i < 3; i++) {
		qt_hold_interrupts(true);
		flash_at(0x03, 0x2000, 60);
		qt_load("flash.img", 0x2000, image, 60);
		qt_check(!memcmp(buffer + 4, image, 60), "without interrupts the timer finishes a transfer");
		qt_hold_interrupts(false);
		qt_check(chip_answers(), "and with them the next one works");
	}
}

void spi_unbind(void)
{
	static uint8_t data[MK_GIO_SLOTS][4096];
	unsigned status, n, terminated = 0, busy = 0, ok = 0, i, cut[8];

	ready();
	qt_check(xfer(HOLD, MHZ, buffer, 1) == UDI_OK && active, "the chip is held");
	qt_inject("spi", 0, STATUS, 0x81000000, ~0u);
	for (n = 0; n < MK_GIO_SLOTS; n++)
		mk_gio_start(0, (int)n, SPI_GIO_OP_XFER, settings(HOLD, MHZ), data[n], 4096);
	qt_run(1500);
	for (n = 0; n < MK_GIO_SLOTS; n++)
		if (mk_gio_done(0, (int)n, &status, NULL))
			busy += status == UDI_STAT_BUSY;
	qt_check(busy == MK_GIO_SLOTS - 9 && active, "%u requests are too many", busy);
	qt_unbind_start("otspi");
	qt_check(QT_WAIT(qt_unbound(), 1000), "unbind from a controller that is stuck");
	for (n = 0; n < MK_GIO_SLOTS; n++)
		if (mk_gio_done(0, (int)n, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			ok += status == UDI_OK;
		}
	qt_check(terminated == 9 && !ok, "unbind ends the other %u", terminated);
	qt_inject("spi", 0, 0, 0, 0);
	qt_check(!active && !REG(INTR_ENABLE) && REG(CONTROL) == 0x7f, "nobody is selected, and the controller is off");

	/* In the middle of a transfer of the greatest length, after more and more
	 * segments. */
	for (i = 0, terminated = ok = 0; i < 8; i++) {
		qt_rescan();
		if (mk_gio_units() != 1 || !chip_answers())
			break;
		commands = 0;
		mk_gio_start(0, 0, SPI_GIO_OP_XFER, settings(HOLD, MHZ), buffer, 65535);
		QT_WAIT(commands > 3 * i, 1000);
		cut[i] = commands;
		qt_unbind("otspi");
		if (mk_gio_done(0, 0, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			ok += status == UDI_OK;
		}
		if (active || commands > cut[i] + 2)
			break;
	}
	qt_check(i == 8 && terminated == 8 && !ok, "%u more cut short, %u complete", terminated, ok);
	qt_check(i == 8 && cut[0] == 1 && cut[7] >= 22, "after 1 to %u of 261 segments", cut[i < 8 ? i : 7]);
}

/* No such controller, and boards described wrongly. */
struct qt_device spi_probed = SPI1(chip_select, 0x1000, CLOCK, QT_U32("spi_num_cs", 1));

void spi_choice(void)
{
	static const struct { unsigned attr; bool absent; uint32_t value; const char *what; } wrong[] = {
		{ 0, true, 0, "one without a clock" }, { 0, false, 999999, "a clock below 1 MHz" },
		{ 1, false, 0, "no chip select" }, { 1, false, 2, "a second chip select" },
	};
	struct qt_irq saved = spi_probed.irqs[1];
	unsigned i;

	ready();
	qt_check(limit(SPI_LIM_MAX_HZ) == OPENTITAN_SPI1_CLOCK / 2 && xfer(0, 0, buffer, 1) == UDI_STAT_NOT_UNDERSTOOD,
		 "a device without a limit");
	qt_unbind("otspi");
	qt_inject("spi", 0, STATUS, ONES, 1);
	qt_rescan();
	qt_check(!qt_bound("otspi") && !qt_injections_left(), "registers that read as ones are refused");
	qt_inject("spi", 0, CONFIGOPTS, 0, 2);
	qt_rescan();
	qt_check(!qt_bound("otspi") && !qt_injections_left(), "so is a register that forgets");
	/* It has the byte order of the RTL, but does not say how much has come. */
	qt_inject("spi", 0, STATUS, 0x90400000, ~0u);
	commands = 0;
	qt_rescan();
	qt_check(!qt_bound("otspi") && !commands, "and a version that counts in a third way");
	qt_inject("spi", 0, 0, 0, 0);
	for (i = 0; i < sizeof wrong / sizeof *wrong; i++) {
		struct qt_attr *attr = &spi_probed.attrs[wrong[i].attr], old = *attr;

		if (wrong[i].absent)
			attr->name = "something_else";
		attr->value = wrong[i].value;
		qt_rescan();
		qt_check(!qt_bound("otspi") && !mk_gio_units(), "%s: refused", wrong[i].what);
		*attr = old;
	}
	memset(&spi_probed.irqs[1], 0, sizeof saved);
	qt_rescan();
	qt_check(!qt_bound("otspi"), "no second interrupt: refused");
	spi_probed.irqs[1] = saved;
	spi_probed.regs[0].size = 0x30;
	qt_rescan();
	qt_check(!qt_bound("otspi"), "too few registers: refused");
	spi_probed.regs[0].size = 0x1000;
	qt_check(!active && !commands, "none of them reached the chip");
	qt_rescan();
	ready();
	buffer[0] = 0x9f;
	qt_check(xfer(0, 24 * MHZ, buffer, 4) == UDI_OK && buffer[1] == 0x20 && buffer[3] == 0x14 && REG(CONFIGOPTS) == 0x01110000,
		 "the right one works");
}

/* Both controllers. Nothing drives the select of the chip here, and that means
 * for QEMU that it is always selected. */
void spi_both(void)
{
	unsigned unit, st[2], first[2], silent;

	qt_check(qt_bound("otspi") == 2 && mk_gio_units() == 2, "the driver is bound twice");
	for (unit = 0; unit < 2; unit++) {
		memset(buffer, 0, 4);
		buffer[0] = 0x9f;
		st[unit] = mk_gio((int)unit, SPI_GIO_OP_XFER, settings(0, MHZ), buffer, 4, 1000);
		first[unit] = get(buffer);
	}
	silent = first[0] ? 1 : 0;
	qt_check(st[0] == UDI_OK && st[1] == UDI_OK && first[!silent] >> 8 == 0x142020 && !first[silent],
		 "one has the chip, and the other nothing: %08x %08x", first[0], first[1]);
	qt_check(qt_interrupts("spi0") > 0 && qt_interrupts("spi1") > 0, "each has its interrupt: %lu and %lu", qt_interrupts("spi0"),
		 qt_interrupts("spi1"));
}
