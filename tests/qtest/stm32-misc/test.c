/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_stm32_periph against the SPI, ADC, timer, EXTI and SYSCFG models of
 * QEMU's Netduino Plus 2 (STM32F405) and Netduino 2 (STM32F205). Three of the
 * models differ from the chip where it matters here. The test computes what they
 * do, and README.md lists it.
 */
#include <stdio.h>
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "../common/adc/adc_gio.h"
#include "../common/spi/spi_gio.h"
#include "../common/timer/timer_gio.h"
#include "../udi_stm32_periph/exti_gio.h"
#include "boards/stm32.h"
#include "mk_gio.h"

#define MHZ	1000000u
#define SOC	"/machine/unattached/device[0]"
static uint32_t get(uint32_t address)
{
	return (uint32_t)qt_read(address, 4, QT_LITTLE);
}

static void set(uint32_t address, uint32_t value)
{
	qt_write(address, 4, QT_LITTLE, value);
}

static unsigned long at(uint32_t lo, uint32_t hi)
{
	return (unsigned long)hi << 32 | lo;
}

static uint32_t word(const uint8_t *b)
{
	return b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24;
}

static void ready(unsigned devices, int children)
{
	if (qt_bound("stm32_periph") != devices || mk_gio_units() != children)
		qt_fatal("%u devices and %d clients are bound, not %u and %d", qt_bound("stm32_periph"),
			 mk_gio_units(), devices, children);
	qt_check(true, "%u device%s bound", devices, devices > 1 ? "s are" : " is");
}

/* ---- SPI ------------------------------------------------------------------ */

#define CR1	0x00
#define CR2	0x04
#define SR	0x08
#define HOLD	SPI_GIO_HOLD
#define FLASH_SIZE	(1u << 20)
#define FLASH_SEED	0xf4

/* The registers of the pins that select a device. QEMU has no GPIO for these
 * chips, so they are in RAM. That shows what the driver writes last, but the
 * test has to move the flash chip's line itself. PB6 and PC7 in BSRR. */
#define SELECT	0x20000000u
#define PIN(n)	{ .base = SELECT + 4 * (n), .size = 4, .widths = 4 }
#define ON0	(1u << 22)
#define OFF0	(1u << 6)
#define ON1	(1u << 23)
#define OFF1	(1u << 7)

#define SPI(NAME, BASE, IRQ) \
	.name = (NAME), .compatible = { "st,stm32f4-spi" }, .irqs = { QT_LINE(IRQ) }, \
	.regs = { { .base = (BASE), .size = 0x400, .widths = 4 }, PIN(0), PIN(1) }
#define ONE_PIN(CLOCK) \
	.attrs = { QT_U32("plat_clock_frequency", CLOCK), QT_STRING("spi_cs0_compatible", "jedec,spi-nor"), \
		   QT_U32("spi_cs0_max_hz", 50 * MHZ), QT_U32("spi_cs0_on", ON0), QT_U32("spi_cs0_off", OFF0) }

/* QEMU puts a chip from the command line on the last controller. */
static const struct qt_device f405_spi6 = { SPI("spi6", 0x40015400, 86), ONE_PIN(84 * MHZ) };
static const struct qt_device f205_spi3 = { SPI("spi3", 0x40003c00, 51), ONE_PIN(30 * MHZ) };
/* two devices on one bus */
static const struct qt_device f405_spi1 = {
	SPI("spi1", 0x40013000, 35),
	.attrs = { QT_U32("plat_clock_frequency", 84 * MHZ), QT_U32("spi_num_cs", 2),
		   QT_U32("spi_cs0_on", ON0), QT_U32("spi_cs0_off", OFF0), QT_U32("spi_cs0_max_hz", 10 * MHZ),
		   QT_U32("spi_cs1_on", ON1), QT_U32("spi_cs1_off", OFF1),
		   QT_STRING("spi_cs1_compatible", "maxim,max6675") },
};
/* only NSS */
#define NSS(NAME, BASE, IRQ, CLOCK) { \
	.name = (NAME), .compatible = { "st,stm32f4-spi" }, .irqs = { QT_LINE(IRQ) }, \
	.regs = { { .base = (BASE), .size = 0x400, .widths = 4 } }, \
	.attrs = { QT_U32("plat_clock_frequency", CLOCK) } }
static const struct qt_device f405_spi2 = NSS("spi2", 0x40003800, 36, 42 * MHZ);
static const struct qt_device f405_spi3 = NSS("spi3", 0x40003c00, 51, 42 * MHZ);
static const struct qt_device f405_spi4 = NSS("spi4", 0x40013400, 84, 84 * MHZ);
static const struct qt_device f405_spi5 = NSS("spi5", 0x40015000, 85, 84 * MHZ);
static const struct qt_device f205_spi1 = NSS("spi1", 0x40013000, 35, 60 * MHZ);
static const struct qt_device f205_spi2 = NSS("spi2", 0x40003800, 36, 30 * MHZ);

static unsigned xfer(int cs, uint32_t lo, uint32_t hz, void *data, size_t size)
{
	return mk_gio(cs, SPI_GIO_OP_XFER, at(lo, hz), data, size, 60000);
}

static uint32_t spi(unsigned offset)
{
	return get((uint32_t)qt_case->devices[0]->regs[0].base + offset);
}

static uint8_t nor_image[FLASH_SIZE];

static void flash_image(void)
{
	qt_pattern(nor_image, FLASH_SIZE, FLASH_SEED);
	memset(nor_image + 0x8000, 0xff, 0x1000);
	qt_save("flash.img", nor_image, FLASH_SIZE);
}

/* A flash chip of our own, for what the one in QEMU has to answer. */
static struct { unsigned n; uint8_t command; uint32_t address; } nor;

static uint8_t nor_byte(uint8_t in)
{
	static const uint8_t id[] = { 0xef, 0x40, 0x14 };
	uint8_t out = 0;

	if (nor.n == 0)
		nor.command = in;
	else if (nor.command == 0x9f && nor.n <= sizeof id)
		out = id[nor.n - 1];
	else if (nor.command == 0x03 && nor.n <= 3)
		nor.address = nor.address << 8 | in;
	else if (nor.command == 0x03)
		out = nor_image[nor.address++ % FLASH_SIZE];
	nor.n++;
	return out;
}

/*
 * One transfer with the chip selected. The chip sends a word when it gets one.
 * QEMU's controller sends once when the driver writes DR and again when it
 * reads DR, and then sends what the first time brought in. So each word is on
 * the bus twice, and the driver sees the second answer.
 */
static bool flash(uint32_t lo, uint32_t hz, uint8_t *data, size_t size)
{
	static uint8_t want[70000];
	size_t width = SPI_GIO_WORD_OF(lo) == 16 ? 2 : 1, i;
	unsigned status;

	memset(&nor, 0, sizeof nor);
	for (i = 0; i < size; i += width) {
		want[i] = 0;		/* this chip has bytes: the low one */
		want[i + width - 1] = nor_byte(nor_byte(data[i + width - 1]));
	}
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 0);
	status = xfer(0, lo, hz, data, size);
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 1);
	return status == UDI_OK && !memcmp(data, want, size);
}

/* Commands and addresses that also mean something with the bytes doubled: every
 * second address byte is the 0 that came back. */
static void flash_chip(void)
{
	static uint8_t buffer[65535], image[FLASH_SIZE];
	static const size_t sizes[] = { 4, 5, 63, 64, 255, 256, 257, 512, 4096, 65535 };
	uint32_t f = qt_case->board == &netduinoplus2 ? 84 * MHZ : 30 * MHZ;
	uint8_t limits[SPI_LIMITS_SIZE], id[8] = { 0x9f }, one;
	unsigned i, good = 0;

	ready(1, 1);
	flash_image();
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 1);
	qt_check(mk_gio(0, SPI_GIO_OP_LIMITS, 0, limits, sizeof limits, 100) == UDI_OK &&
		 word(limits + SPI_LIM_FLAGS) == 0x33 && word(limits + SPI_LIM_LENGTH) == 65535 &&
		 word(limits + SPI_LIM_MIN_HZ) == (f + 255) / 256 && word(limits + SPI_LIM_WORDS) == 0x8080 &&
		 word(limits + SPI_LIM_MAX_HZ) == f / 2 && word(limits + SPI_LIM_CS) == 0, "the limits are right");
	qt_check(get(SELECT) == OFF0, "the chip select was made idle");
	qt_check(flash(0, 0, id, 4) && id[0] == 0xef && id[1] == 0x14, "the chip's ID: %02x ?? %02x", id[0], id[1]);

	if (qt_fault("changed-flash"))
		nor_image[0x5001] ^= 0x10;
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		memset(buffer, 0, sizeof buffer);
		buffer[0] = 0x03;
		buffer[1] = 2 + i;		/* the middle byte of the address */
		good += flash(i & 1 ? SPI_GIO_CPHA | SPI_GIO_CPOL : 0, 0, buffer, sizes[i]);
	}
	qt_check(good == i, "%u of %u reads of up to 65535 bytes are what the image has", good, i);
	memset(buffer, 0, 4000);
	buffer[1] = 0x03;
	buffer[3] = 0x44;
	qt_check(flash(SPI_GIO_WORD(16), 0, buffer, 4000), "and so is one with words of 16 bits");
	qt_check(get(SELECT) == OFF0, "the chip select is idle");

	/* Program: the chip gets each byte and then a 0. */
	one = 6;
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 0);
	xfer(0, 0, 0, &one, 1);
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 1);
	qt_pattern(buffer, 130, 5);
	buffer[0] = 0x02;
	buffer[1] = 0x81;
	for (i = 2; i < 130; i++) {			/* 254 bytes from 0x8100 on */
		if (2 * i - 4 < 256)
			nor_image[0x8100 + 2 * i - 4] = buffer[i];
		if (2 * i - 3 < 256)
			nor_image[0x8100 + 2 * i - 3] = 0;
	}
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 0);
	qt_check(xfer(0, 0, 0, buffer, 130) == UDI_OK, "a page is programmed");
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 1);
	qt_qemu_finish();
	qt_load("flash.img", 0, image, FLASH_SIZE);
	for (i = 0; i < FLASH_SIZE && image[i] == nor_image[i]; i++)
		;
	qt_check(i == FLASH_SIZE, "the image has it and nothing else changed (%x: %02x, not %02x)", i,
		 image[i % FLASH_SIZE], nor_image[i % FLASH_SIZE]);
	qt_unbind("stm32_periph");
	qt_check(spi(CR1) == 0 && spi(CR2) == 0, "after unbind the controller is off");
}

/* Settings, holds and chip selects, on a bus where nobody answers. */
static void spi_registers(void)
{
	static const struct { uint32_t lo, hz, cr1; } t[] = {
		/* 84 MHz / 2^(BR + 1): BR in bits 3 to 5, DFF bit 11, SSM and SSI */
		{ 0, 10 * MHZ, 0x0344 | 3 << 3 },		/* 5.25 MHz */
		{ SPI_GIO_CPHA, 0, 0x0345 | 3 << 3 },
		{ SPI_GIO_CPOL, 0xffffffff, 0x0346 | 3 << 3 },	/* spi_cs0_max_hz */
		{ SPI_GIO_CPHA | SPI_GIO_CPOL, 5250000, 0x0347 | 3 << 3 },
		{ SPI_GIO_WORD(16), 5249999, 0x0b44 | 4 << 3 },
		{ SPI_GIO_WORD(8), 328125, 0x0344 | 7 << 3 },	/* the slowest */
	};
	static const struct { uint32_t lo, hz; size_t size; unsigned status; } bad[] = {
		{ 0, 328124, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ SPI_GIO_WORD(16), 0, 3, UDI_STAT_NOT_UNDERSTOOD },
		{ 4, 0, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ HOLD | SPI_GIO_NO_CS, 0, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ SPI_GIO_LOOP, 0, 2, UDI_STAT_NOT_SUPPORTED },
		{ SPI_GIO_WORD(12), 0, 2, UDI_STAT_NOT_SUPPORTED },
		{ SPI_GIO_WORD(40), 0, 2, UDI_STAT_NOT_UNDERSTOOD },
	};
	uint32_t base = 0x40013000, cr1;
	unsigned i, status, good = 0;
	uint8_t b[64], z[64] = { 0 };
	uint64_t start;

	ready(3, 4);
	qt_check(get(SELECT) == OFF0 && get(SELECT + 4) == OFF1, "both chip selects are idle");
	for (i = 0; i < sizeof t / sizeof *t; i++) {
		memset(b, 0xff, sizeof b);
		status = xfer(0, t[i].lo, t[i].hz, b, sizeof b);
		cr1 = get(base + CR1);
		if (status == UDI_OK && cr1 == t[i].cr1 &&
		    get(base + CR2) == 0 && !memcmp(b, z, sizeof b))
			good++;
		else
			qt_log("%x at %u Hz: status %x, CR1 %x, not %x", t[i].lo, t[i].hz, status, cr1, t[i].cr1);
	}
	qt_check(good == i, "%u of %u modes, clocks and word sizes set the right bits", good, i);
	for (i = good = 0; i < sizeof bad / sizeof *bad; i++) {
		cr1 = get(base + CR1);
		good += xfer(0, bad[i].lo, bad[i].hz, b, bad[i].size) == bad[i].status && get(base + CR1) == cr1;
	}
	qt_check(good == i && mk_gio(0, UDI_GIO_OP_READ, 0, b, 4, 100) == UDI_STAT_NOT_SUPPORTED,
		 "%u of %u bad requests are refused and change nothing", good, i);

	/* a hold */
	qt_check(xfer(0, HOLD, MHZ, b, 3) == UDI_OK && get(SELECT) == ON0 && get(SELECT + 4) == OFF1,
		 "a hold leaves the device selected");
	qt_check(!mk_gio_start(1, 0, SPI_GIO_OP_XFER, at(0, MHZ), b + 8, 8), "a request for the other");
	qt_run(3000);
	qt_check(!mk_gio_done(1, 0, &status, NULL) && get(SELECT) == ON0, "waits");
	qt_check(xfer(0, HOLD, 2 * MHZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD && get(SELECT) == ON0,
		 "another clock under a hold is refused");
	qt_check(xfer(0, 0, MHZ, NULL, 0) == UDI_OK && get(SELECT) == OFF0, "an empty transfer ends the hold");
	qt_check(QT_WAIT(mk_gio_done(1, 0, &status, NULL), 100) && status == UDI_OK && get(SELECT + 4) == OFF1,
		 "the other runs");
	set(SELECT, 0);
	qt_check(xfer(0, SPI_GIO_NO_CS, MHZ, b, 10) == UDI_OK && get(SELECT) == 0, "clocks for nobody select nobody");

	/* NSS */
	base = 0x40003800;
	qt_check(xfer(2, HOLD, 0xffffffff, b, 2) == UDI_OK && get(base + CR2) == 4 && get(base + CR1) == 0x44,
		 "NSS is an output, and on during a hold");
	qt_check(xfer(2, 0, 0xffffffff, b, 2) == UDI_OK && get(base + CR1) == 0x04, "the end switches it off");
	qt_check(xfer(2, 0, 0, b, 2) == UDI_STAT_NOT_UNDERSTOOD &&
		 xfer(2, SPI_GIO_NO_CS, MHZ, b, 2) == UDI_STAT_NOT_SUPPORTED, "no clock or no select is refused");

	/* errors */
	base = 0x40013000;
	b[0] = 1;
	qt_inject("spi1", 0, SR, 0x02, 1000000);
	start = qt_now();
	status = xfer(0, 0, MHZ, b, 1);
	qt_check(status == UDI_STAT_TIMEOUT && qt_now() - start < 50000000 && get(SELECT) == OFF0,
		 "a word that does not come back: status %x after %u us", status, (unsigned)((qt_now() - start) / 1000));
	qt_inject("spi1", 0, SR, 0x02, 45);
	qt_check(xfer(0, 0, MHZ, b, 16) == UDI_OK, "one that is late does not matter");
	qt_inject("spi1", 0, SR, 0x02, 3);
	qt_check(xfer(0, 0, 328125, b, 16) == UDI_OK, "nor with a slow clock, where a timer waits");
	qt_inject("spi1", 0, SR, 0x43, 1);
	qt_inject_skip(3);
	status = xfer(0, 0, MHZ, b, 16);
	qt_check(status == UDI_STAT_HW_PROBLEM && get(SELECT) == OFF0, "an overrun: status %x", status);
	qt_inject("spi1", 0, SR, 0x22, 1);
	qt_inject_skip(3);
	status = xfer(0, 0, MHZ, b, 16);
	qt_check(status == UDI_STAT_HW_PROBLEM, "a mode fault: status %x", status);
	qt_inject("spi1", 0, SR, 0xffffffff, 1);
	qt_check(xfer(0, 0, MHZ, b, 16) == UDI_STAT_NOT_RESPONDING, "registers that are gone");
	qt_inject("spi1", 0, SR, 0x82, 1000000);
	qt_inject_skip(4);
	status = xfer(0, 0, MHZ, b, 1);
	qt_check(status == UDI_STAT_TIMEOUT && get(SELECT) == OFF0, "a controller that stays busy: status %x", status);
	qt_inject("spi1", 0, SR, 0, 0);
	memset(b, 0xff, sizeof b);
	qt_check(xfer(0, 0, MHZ, b, 64) == UDI_OK && !memcmp(b, z, sizeof b), "and then all is well");

	/* The bus is held, and requests wait for it. */
	xfer(0, HOLD, MHZ, b, 1);
	for (i = 0; i < 4; i++)
		mk_gio_start(1, i, SPI_GIO_OP_XFER, at(0, MHZ), b + 8 * i, 8);
	qt_unbind("stm32_periph");
	for (i = good = 0; i < 4; i++)
		good += mk_gio_done(1, i, &status, NULL) == 1 && (status == UDI_OK || status == UDI_STAT_TERMINATED);
	qt_check(good == 4 && get(SELECT) == OFF0 && get(SELECT + 4) == OFF1 && get(base + CR1) == 0,
		 "unbind answers %u of 4 and frees the bus", good);
}

/* An unbind while a word is under way that never comes back, and a new bind. */
static void spi_unbind(void)
{
	uint8_t b[600] = { 0 };
	unsigned status[3] = { 0 }, i, good = 0;

	ready(qt_case->board == &netduinoplus2 ? 2 : 3, qt_case->board == &netduinoplus2 ? 2 : 3);
	for (i = 0; i < 3; i++)
		mk_gio_start(0, i, SPI_GIO_OP_XFER, at(0, 400000), b + 200 * i, 200);
	qt_inject(qt_case->devices[0]->name, 0, SR, 0x02, 1000000);
	qt_inject_skip(20);
	qt_run(20);
	qt_unbind("stm32_periph");
	for (i = 0; i < 3; i++)
		good += mk_gio_done(0, i, &status[i], NULL) == 1 && status[i] == UDI_STAT_TERMINATED;
	qt_check(good == 3 && spi(CR1) == 0, "an unbind ends %u of 3 transfers (%x %x %x)", good, status[0],
		 status[1], status[2]);
	qt_inject(qt_case->devices[0]->name, 0, SR, 0, 0);
	qt_rescan();
	ready(qt_case->board == &netduinoplus2 ? 2 : 3, qt_case->board == &netduinoplus2 ? 2 : 3);
	memset(b, 0xff, sizeof b);
	for (i = good = 0; i < (unsigned)mk_gio_units(); i++)
		good += xfer(i, 0, MHZ, b, sizeof b) == UDI_OK && !b[0] && !memcmp(b, b + 1, sizeof b - 1);
	qt_check(good == i, "bound again, all %u work", good);
}

/* ---- ADC ------------------------------------------------------------------ */

#define ADC(NAME, BASE, CLOCK) { \
	.name = (NAME), .compatible = { "st,stm32f4-adc" }, .irqs = { QT_LINE(18) }, \
	.regs = { { .base = (BASE), .size = 0x100, .widths = 4 } }, \
	.attrs = { QT_U32("plat_clock_frequency", CLOCK), QT_U32("adc_vref_millivolts", 3300) } }
static const struct qt_device adc1 = ADC("adc1", 0x40012000, 21 * MHZ);
static const struct qt_device adc2 = ADC("adc2", 0x40012100, 21 * MHZ);
static const struct qt_device adc3 = ADC("adc3", 0x40012200, 21 * MHZ);
/* The chip ends with ADC3. QEMU goes on over its common registers. */
static const struct qt_device adc4 = ADC("adc4", 0x40012300, 21 * MHZ);
static const struct qt_device adc5 = ADC("adc5", 0x40012400, 21 * MHZ);
static const struct qt_device adc6 = ADC("adc6", 0x40012500, 21 * MHZ);

#define ADC_CR1		0x04
#define ADC_CR2		0x08
#define ADC_SQR3	0x34
#define ADC_DR		0x4c

static unsigned convert(int unit, unsigned channel, unsigned bits, uint32_t *value)
{
	uint8_t b[4] = { 0xff, 0xff, 0xff, 0xff };
	unsigned status = mk_gio(unit, ADC_GIO_OP_READ, at(channel, bits), b, 4, 1000);

	*value = word(b);
	return status;
}

/* The model has no inputs. Each conversion adds 7 to the last result, whatever
 * the channel, and cuts it to the number of bits. */
static void adc(void)
{
	static const uint8_t sizes[] = { 12, 10, 8, 6, 0 };
	unsigned units = 0, u, i, k, good = 0, total = 0, status;
	uint32_t value, want, base;
	uint8_t b[ADC_GIO_LIMITS_SIZE];
	uint64_t start;

	while (qt_case->devices[units])
		units++;
	ready(units, units);
	for (u = 0; u < units; u++) {
		base = (uint32_t)qt_case->devices[u]->regs[0].base;
		qt_check(mk_gio_size(u) == 19 && mk_gio(u, ADC_GIO_OP_LIMITS, 0, b, sizeof b, 100) == UDI_OK &&
			 word(b) == 12 && word(b + 4) == 0xaa0 && word(b + 8) == 3300, "converter %u: limits", u);
		for (want = i = 0; i < 5; i++)
			for (k = 0; k < 19 * 40; k++, total++) {
				unsigned bits = sizes[i] ? sizes[i] : 12;

				if (qt_fault("extra-conversion") && total == 100) {
					set(base + ADC_CR2, 0x40000001);
					get(base + ADC_DR);
				}
				want = (want + 7) & ((1u << bits) - 1);
				start = qt_now();
				status = convert(u, k % 19, sizes[i], &value);
				/* 492 cycles of 21 MHz are 23.4 us. */
				good += status == UDI_OK && value == want && get(base + ADC_SQR3) == k % 19 &&
					get(base + ADC_CR1) == (12 - bits) / 2 << 24 && get(base + ADC_CR2) == 0 &&
					qt_now() - start >= 23400;
			}
	}
	qt_check(good == total, "%u of %u conversions have the right value, channel, size and time", good, total);

	qt_check(convert(0, 19, 0, &value) == UDI_STAT_NOT_UNDERSTOOD && convert(0, 0, 7, &value) == UDI_STAT_NOT_UNDERSTOOD &&
		 convert(0, 0, 14, &value) == UDI_STAT_NOT_UNDERSTOOD && convert(0, 0, 4, &value) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, ADC_GIO_OP_READ, 0, b, 3, 100) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, b, 4, 100) == UDI_STAT_NOT_SUPPORTED, "bad requests are refused");

	/* What the chip does, and what it should not do. */
	convert(0, 1, 12, &want);
	qt_inject("adc1", 0, 0, 0x12, 1);
	qt_inject_skip(1);
	qt_check(convert(0, 1, 12, &value) == UDI_OK && value == want + 7, "a chip with an EOC flag");
	qt_inject("adc1", 0, 0, 0x10, 2);
	qt_inject_skip(1);
	qt_check(convert(0, 1, 12, &value) == UDI_OK && value == want + 14, "one that takes longer");
	/* SWSTART stays on until the conversion has started. */
	qt_inject("adc1", 0, ADC_CR2, 0x40000001, 2);
	qt_inject_skip(1);
	start = qt_now();
	qt_check(convert(0, 1, 12, &value) == UDI_OK && value == want + 21 && qt_now() - start >= 3 * 23400,
		 "one that starts late");
	qt_inject("adc1", 0, 0, 0x10, 1000);
	qt_inject_skip(1);
	status = convert(0, 1, 12, &value);
	qt_check(status == UDI_STAT_TIMEOUT && get(0x40012000 + ADC_CR2) == 0, "one that does not end: status %x", status);
	qt_inject("adc1", 0, ADC_DR, 0x1000, 1);
	qt_check(convert(0, 1, 12, &value) == UDI_STAT_HW_PROBLEM, "a result of 13 bits");
	qt_inject("adc1", 0, ADC_CR2, 0, 3);
	qt_check(convert(0, 1, 12, &value) == UDI_STAT_HW_PROBLEM, "a converter that goes off");
	qt_inject("adc1", 0, 0, 0xffffffff, 1);
	qt_check(convert(0, 1, 12, &value) == UDI_STAT_NOT_RESPONDING, "registers that are gone");
	qt_inject("adc1", 0, 0, 0, 0);
	qt_check(convert(0, 1, 12, &value) == UDI_OK, "and then all is well");

	for (i = 0; i < 6; i++)
		mk_gio_start(0, i, ADC_GIO_OP_READ, 0, b, 4);
	qt_run(10);
	qt_unbind("stm32_periph");
	for (i = good = 0; i < 6; i++)
		good += mk_gio_done(0, i, &status, NULL) == 1 && status == UDI_STAT_TERMINATED;
	qt_check(good == 6 && get(0x40012000 + ADC_CR2) == 0, "unbind ends %u of 6 requests, the converter is off", good);
}

/* ---- EXTI and SYSCFG --------------------------------------------------------- */

#define EXTI	0x40013c00
#define IMR	(EXTI + 0x00)
#define RTSR	(EXTI + 0x08)
#define FTSR	(EXTI + 0x0c)
#define PR	(EXTI + 0x14)
#define SYSCFG	0x40013800
#define EXTICR	(SYSCFG + 0x08)
#define HIGH_LINES	0x00520000u	/* set by others, such as the RTC's driver */

#define EXTI_IRQS QT_EDGE(6), QT_EDGE(7), QT_EDGE(8), QT_EDGE(9), QT_EDGE(10), QT_EDGE(23), QT_EDGE(40)
#define EXTI_REGS { .base = EXTI, .size = 0x400, .widths = 4 }
#define SYSCFG_REGS { .base = SYSCFG, .size = 0x400, .widths = 4 }
static const struct qt_device f405_exti = {
	.name = "exti", .compatible = { "st,stm32-exti" }, .regs = { EXTI_REGS, SYSCFG_REGS }, .irqs = { EXTI_IRQS },
};
/* The interrupt of line 16 comes first. No SYSCFG. */
static const struct qt_device f405_exti_later = {
	.name = "exti", .compatible = { "st,stm32-exti" }, .regs = { EXTI_REGS }, .irqs = { QT_EDGE(1), EXTI_IRQS },
	.attrs = { QT_U32("exti_first_irq", 1) },
};
static const struct qt_device syscfg = {
	.name = "syscfg", .compatible = { "st,stm32-syscfg" }, .regs = { SYSCFG_REGS },
};

static unsigned set_edges(unsigned line, unsigned edges)
{
	return mk_gio(0, EXTI_GIO_OP_SET_EDGES, at(line, edges), NULL, 0, 100);
}

static unsigned set_port(unsigned line, unsigned port)
{
	return mk_gio(0, EXTI_GIO_OP_SET_PORT, at(line, port), NULL, 0, 100);
}

static int port_of(unsigned line)
{
	uint8_t b[4];

	return mk_gio(0, EXTI_GIO_OP_PORT, at(line, 0), b, 4, 100) == UDI_OK ? (int)word(b) : -1;
}

/* Pin n of port A. */
static void pin(unsigned n, bool level)
{
	qt_set_line(SOC "/syscfg", NULL, n, level);
	qt_run(20);
}

static void high_lines(void)
{
	set(IMR, HIGH_LINES);
	set(RTSR, HIGH_LINES);
	set(FTSR, HIGH_LINES);
}

static bool high_lines_kept(void)
{
	return get(IMR) >> 16 == HIGH_LINES >> 16 && get(RTSR) >> 16 == HIGH_LINES >> 16 &&
	       get(FTSR) >> 16 == HIGH_LINES >> 16;
}

static void edges(void)
{
	unsigned line, kind, code, before, wrong = 0, total = 0, i, status;
	unsigned long irqs;

	high_lines();
	qt_unbind("stm32_periph");
	qt_rescan();
	ready(1, 1);
	qt_check(high_lines_kept() && !(get(IMR) & 0xffff) && mk_gio_size(0) == 16, "16 lines, all quiet");
	if (qt_fault("other-port"))
		set(EXTICR + 8, 0x0010);
	for (kind = 0; kind < 4; kind++)
		for (line = 0; line < 16; line++) {
			unsigned want[2] = { !!(kind & EXTI_GIO_RISING), !!(kind & EXTI_GIO_FALLING) };

			if (set_edges(line, kind) != UDI_OK)
				qt_fatal("SET_EDGES failed");
			for (i = 0; i < 4; i++, total++) {
				before = mk_gio_events(0, &code);
				irqs = qt_interrupts("exti");
				pin(line, !(i & 1));
				if (qt_fault("extra-edge") && total == 77)
					pin(line, i & 1);
				if (mk_gio_events(0, &code) - before != want[i & 1] || (want[i & 1] && code != line) ||
				    qt_interrupts("exti") - irqs != want[i & 1]) {
					wrong++;
					qt_log("line %u, edges %u, change %u: %u events, %lu interrupts", line, kind, i,
					       mk_gio_events(0, &code) - before, qt_interrupts("exti") - irqs);
				}
			}
			set_edges(line, 0);
		}
	qt_check(!wrong, "%u changes of 16 pins: %u wrong", total, wrong);
	qt_check(high_lines_kept() && !(get(IMR) & 0xffff) && !(get(PR) & 0xffff), "the other lines are untouched");

	/* The port. Only pins of port A can be moved: see the README. */
	set_edges(9, EXTI_GIO_RISING);
	qt_check(set_port(9, 1) == UDI_OK && port_of(9) == 1 && get(EXTICR + 8) == 0x0010, "line 9 is PB9");
	before = mk_gio_events(0, &code);
	pin(9, 1);
	pin(9, 0);
	qt_check(mk_gio_events(0, &code) == before, "PA9 does nothing");
	set_port(9, 0);
	pin(9, 1);
	qt_check(mk_gio_events(0, &code) == before + 1 && code == 9, "until it is back");
	pin(9, 0);

	/* All lines at once, while interrupts are held back. */
	for (line = 0; line < 16; line++)
		set_edges(line, EXTI_GIO_RISING);
	qt_hold_interrupts(true);
	before = mk_gio_events(0, &code);
	for (line = 0; line < 16; line++) {
		pin(line, 1);
		pin(line, 0);
		pin(line, 1);
	}
	qt_check(get(PR) == 0xffff && mk_gio_events(0, &code) == before, "16 lines wait");
	qt_hold_interrupts(false);
	qt_run(100);
	qt_check(mk_gio_events(0, &code) == before + 16 && !get(PR) && (get(IMR) & 0xffff) == 0xffff,
		 "they are %u events", mk_gio_events(0, &code) - before);

	/* An edge while the driver deals with the one before. The model does not
	 * interrupt again for it. PR is read once by the interrupt list, then again. */
	pin(4, 0);
	before = mk_gio_events(0, &code);
	qt_inject("exti", 0, 0x14, 0x10, 1);
	qt_inject_skip(2);
	pin(4, 1);
	qt_check(mk_gio_events(0, &code) == before + 2 && code == 4 && (get(IMR) & 0x10), "an edge on the heels of another");
	qt_inject("exti", 0, 0x14, 0, 0);

	qt_check(set_edges(16, 1) == UDI_STAT_NOT_UNDERSTOOD && set_edges(3, 4) == UDI_STAT_NOT_UNDERSTOOD &&
		 set_port(3, 9) == UDI_STAT_NOT_UNDERSTOOD && set_port(16, 0) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, NULL, 0, 100) == UDI_STAT_NOT_SUPPORTED, "bad requests are refused");
	qt_inject("exti", 1, 0x08, 0, 2);
	qt_check(set_port(1, 5) == UDI_STAT_HW_PROBLEM, "a SYSCFG without a clock");
	qt_inject("exti", 0, 0, 0, 1000);
	qt_check(set_edges(1, 1) == UDI_STAT_HW_PROBLEM, "an EXTI that takes nothing");
	qt_inject("exti", 0, 0, 0, 0);
	set(IMR, get(IMR) | HIGH_LINES);	/* the driver has kept the zeroes it read */
	set_edges(1, 1);

	/* Unbind with an edge and requests under way. */
	pin(2, 0);
	for (i = 0; i < 6; i++)
		mk_gio_start(0, i, EXTI_GIO_OP_SET_EDGES, at(i, 3), NULL, 0);
	qt_set_line(SOC "/syscfg", NULL, 2, 1);
	qt_unbind("stm32_periph");
	for (i = wrong = 0; i < 6; i++)
		wrong += mk_gio_done(0, i, &status, NULL) != 1 || (status != UDI_OK && status != UDI_STAT_TERMINATED);
	qt_check(!wrong && high_lines_kept() && !(get(IMR) & 0xffff) && !(get(RTSR) & 0xffff) && !(get(FTSR) & 0xffff),
		 "after unbind the lines are quiet and the others untouched");
}

/* Another place for the interrupts, and no SYSCFG. */
static void edges_later(void)
{
	unsigned line, code, before, good = 0;

	ready(1, 1);
	qt_check(set_port(0, 0) == UDI_STAT_NOT_SUPPORTED && port_of(0) == -1, "no ports without SYSCFG");
	for (line = 0; line < 16; line++) {
		set_edges(line, 3);
		before = mk_gio_events(0, &code);
		qt_set_line(SOC "/exti", NULL, line, 1);
		qt_run(20);
		good += mk_gio_events(0, &code) == before + 1 && code == line;
	}
	/* Interrupts 1 to 7 of the node are there, so all lines work. */
	qt_check(good == 16, "%u of 16 lines report", good);
}

/* SYSCFG alone. */
static void ports(void)
{
	uint16_t want[4] = { 0 };
	unsigned i, line, port, wrong = 0;
	uint8_t random[400];

	ready(1, 1);
	qt_pattern(random, sizeof random, 11);
	for (i = 0; i < sizeof random; i += 2) {
		line = random[i] % 16;
		port = random[i + 1] % 9;
		want[line / 4] = (want[line / 4] & ~(0xf << line % 4 * 4)) | port << line % 4 * 4;
		wrong += set_port(line, port) != UDI_OK || port_of(line) != (int)port;
		if (qt_fault("other-port") && i == 100)
			set(EXTICR + 8, get(EXTICR + 8) ^ 0x0010);
		for (line = 0; line < 4; line++)
			wrong += get(EXTICR + 4 * line) != want[line];
	}
	qt_check(!wrong, "200 changes of lines and ports: %u wrong", wrong);
	qt_check(set_edges(0, 1) == UDI_STAT_NOT_SUPPORTED, "without EXTI there are no edges");
	qt_unbind("stm32_periph");
	for (line = wrong = 0; line < 4; line++)
		wrong += get(EXTICR + 4 * line) != want[line];
	qt_check(!wrong, "unbind leaves the ports alone");
}

/* ---- timers -------------------------------------------------------------------- */

/* QEMU's timers count a clock of 1 GHz on both boards, and all have 32 bits. */
#define TIM(NAME, BASE, IRQ, CLOCK) { \
	.name = (NAME), .compatible = { "st,stm32-timers" }, .irqs = { QT_EDGE(IRQ) }, \
	.regs = { { .base = (BASE), .size = 0x400, .widths = 4 } }, \
	.attrs = { QT_U32("plat_clock_frequency", CLOCK) } }
static const struct qt_device tim2 = TIM("tim2", 0x40000000, 28, 1000 * MHZ);
static const struct qt_device tim3 = TIM("tim3", 0x40000400, 29, 1000 * MHZ);
static const struct qt_device tim4 = TIM("tim4", 0x40000800, 30, 1000 * MHZ);
static const struct qt_device tim5 = TIM("tim5", 0x40000c00, 50, 1000 * MHZ);

/* clocks that the chips have, and one that does not divide well */
static const struct qt_device tim2_84 = TIM("tim2", 0x40000000, 28, 84 * MHZ);
static const struct qt_device tim3_84 = TIM("tim3", 0x40000400, 29, 84 * MHZ);
static const struct qt_device tim4_odd = TIM("tim4", 0x40000800, 30, 32768 * 733 + 1);

#define T_CR1	0x00
#define T_DIER	0x0c
#define T_SR	0x10
#define T_CNT	0x24
#define T_PSC	0x28
#define T_ARR	0x2c
#define T_CCR1	0x34

struct timer { uint32_t mode, expiries; uint64_t time, period; };

static unsigned timer_start(int unit, unsigned mode, uint64_t ns)
{
	uint32_t t[2] = { ns / 1000000000, ns % 1000000000 };

	return mk_gio(unit, TIMER_GIO_OP_START, at(0, mode), t, sizeof t, 1);
}

static unsigned timer_stop(int unit)
{
	return mk_gio(unit, TIMER_GIO_OP_STOP, 0, NULL, 0, 1);
}

static uint64_t ns_of(const uint8_t *b)
{
	return word(b) * 1000000000ull + word(b + 4);
}

static struct timer timer_read(int unit)
{
	uint8_t b[TIMER_GIO_READ_SIZE];

	if (mk_gio(unit, TIMER_GIO_OP_READ, 0, b, sizeof b, 1) != UDI_OK)
		qt_fatal("READ failed");
	return (struct timer){ word(b), word(b + 4), ns_of(b + 8), ns_of(b + 16) };
}

static uint32_t tim(int unit, unsigned offset)
{
	return get((uint32_t)qt_case->devices[unit]->regs[0].base + offset);
}

/*
 * When the model expires. It means to set its alarm at the time the timer was
 * started plus ARR counts, but adds that time to the present. So the first
 * expiry is late by the time since QEMU has started, and each of the next comes
 * that long after the one before, plus the period. One count less than on the
 * chip makes a period.
 */
struct run { uint64_t late, due; unsigned before, seen; };

static bool run_start(struct run *r, int unit, uint64_t ns, unsigned times)
{
	unsigned code;

	r->late = qt_now() + ns;
	r->due = qt_now() + r->late;
	r->before = mk_gio_events(unit, &code);
	r->seen = 0;
	if (timer_start(unit, times > 1 ? TIMER_GIO_REPEAT : TIMER_GIO_ONCE, ns) != UDI_OK)
		return false;
	if (qt_fault("early-timer"))
		set((uint32_t)qt_case->devices[unit]->regs[0].base + T_CNT, ns / 2);
	return true;
}

/* Run all of them for so many expiries each, and count those on time. */
static unsigned run_all(struct run *r, unsigned units, unsigned times, uint64_t slack)
{
	unsigned u, code, good = 0, left = units * times;
	uint64_t end = qt_now();

	for (u = 0; u < units; u++)
		if (r[u].due + r[u].late * times > end)
			end = r[u].due + r[u].late * times;
	while (left && qt_now() < end)
		for (qt_run(slack / 2000), u = 0; u < units; u++)
			if (r[u].seen < times && mk_gio_events(u, &code) != r[u].before + r[u].seen) {
				r[u].seen++;
				left--;
				if (qt_now() + 1000 >= r[u].due && qt_now() <= r[u].due + slack && code == 0)
					good++;
				else
					qt_log("timer %u: expiry %u at %llu, not %llu", u, r[u].seen,
					       (unsigned long long)qt_now(), (unsigned long long)r[u].due);
				r[u].due += r[u].late;
				if (r[u].seen == times && times > 1)
					timer_stop(u);
			}
	return good;
}

#define TIMES	3

static void timers(void)
{
	static const uint64_t periods[] = { 20000, 100000, 1234567, 10000000 };
	unsigned u, i, good = 0;
	uint8_t b[TIMER_GIO_LIMITS_SIZE];
	unsigned long irqs;
	struct run r[4];
	struct timer t;
	uint64_t ns;

	ready(4, 4);
	for (u = 0; u < 4; u++)
		good += mk_gio_size(u) == 1 && mk_gio(u, TIMER_GIO_OP_LIMITS, 0, b, sizeof b, 1) == UDI_OK &&
			ns_of(b) == 20000 && ns_of(b + 8) == (1ull << 48);
	qt_check(good == 4, "20 us to 281474 s on each of the four");
	for (i = 0; i < 2; i++) {
		irqs = qt_interrupts(NULL);
		for (u = good = 0; u < 4; u++) {
			ns = periods[(u + i) % 4];
			good += run_start(&r[u], u, ns, TIMES) && tim(u, T_ARR) == ns - 1 && tim(u, T_PSC) == 0;
		}
		qt_check(good == 4, "four timers with periods from 20 us to 10 ms");
		good = run_all(r, 4, TIMES, 40000);
		qt_check(good == 4 * TIMES && qt_interrupts(NULL) - irqs == 4 * TIMES, "%u of %u expiries are on time",
			 good, 4 * TIMES);
		for (u = good = 0; u < 4; u++) {
			t = timer_read(u);
			good += t.mode == TIMER_GIO_STOPPED && t.expiries == TIMES && t.period == periods[(u + i) % 4] && !t.time;
		}
		for (u = 0; u < 4; u++)
			run_start(&r[u], u, periods[(u + i) % 4], 1);
		good += run_all(r, 4, 1, 40000);
		for (u = 0; u < 4; u++) {
			t = timer_read(u);
			good += t.mode == TIMER_GIO_STOPPED && t.expiries == 1 && t.time == 0 && !tim(u, T_CR1) && !tim(u, T_DIER);
		}
		qt_check(good == 12, "%u of 12: READ, and timers that run once", good);
	}

}

static void timers_more(void)
{
	unsigned u, good, code, before;
	uint8_t b[TIMER_GIO_READ_SIZE];
	unsigned long irqs;
	struct timer t;
	uint64_t seen;

	ready(4, 4);
	/* The time since the start, before the first expiry. */
	timer_start(1, TIMER_GIO_REPEAT, 50000000);
	qt_run(1000);
	t = timer_read(1);
	qt_check(t.mode == TIMER_GIO_REPEAT && t.expiries == 0 && t.time >= 1000000 && t.time < 1100000,
		 "after 1 ms READ says %llu ns", (unsigned long long)t.time);
	before = mk_gio_events(1, &code);
	qt_check(timer_stop(1) == UDI_OK && tim(1, T_CR1) == 0 && tim(1, T_DIER) == 0, "STOP");
	qt_run(qt_now() / 1000 * 2);
	qt_check(mk_gio_events(1, &code) == before, "no expiry comes after it");

	qt_check(timer_start(0, TIMER_GIO_ONCE, 19999) == UDI_STAT_NOT_UNDERSTOOD &&
		 timer_start(0, 3, 100000) == UDI_STAT_NOT_UNDERSTOOD &&
		 timer_start(0, TIMER_GIO_ONCE, 281475ull * 1000000000) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_STOP, 1, NULL, 0, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, TIMER_GIO_OP_READ, 0, b, 8, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 mk_gio(0, UDI_GIO_OP_READ, 0, b, 4, 1) == UDI_STAT_NOT_SUPPORTED && tim(0, T_CR1) == 0,
		 "bad requests are refused");
	qt_inject("tim2", 0, T_SR, 0xffffffff, 1);
	qt_check(timer_start(0, TIMER_GIO_ONCE, 100000) == UDI_STAT_HW_PROBLEM, "registers that are gone");

	/* An expiry that is still on its way when the timer starts anew. */
	qt_hold_interrupts(true);
	timer_start(0, TIMER_GIO_REPEAT, 100000);
	QT_WAIT(tim(0, T_SR) == 1, 100000);
	t = timer_read(0);
	qt_check(t.expiries == 1, "READ counts an expiry whose interrupt is held up");
	/* The interrupt list has cleared the flag, and its event is on the way. */
	qt_inject("tim2", 0, T_SR, 0, 1);
	seen = t.expiries * t.period + t.time;
	t = timer_read(0);
	qt_check(t.expiries == 1 && t.period + t.time >= seen, "and does not take it back");
	timer_start(0, TIMER_GIO_REPEAT, 40000000);
	qt_hold_interrupts(false);
	qt_run(100);
	t = timer_read(0);
	qt_check(t.expiries == 0 && tim(0, T_SR) == 0, "after a new start it does not count");
	qt_unclaimed();

	/* One that was taken before the start, so with the number of the last. */
	timer_start(0, TIMER_GIO_REPEAT, 100000);
	before = mk_gio_events(0, &code);
	irqs = qt_interrupts("tim2");
	qt_inject("tim2", 0, T_CCR1, 1, 1);
	QT_WAIT(qt_interrupts("tim2") == irqs + 1, 100000);
	qt_run(100);
	t = timer_read(0);
	qt_check(t.expiries == 0 && mk_gio_events(0, &code) == before, "nor does one whose interrupt was taken before");
	QT_WAIT(qt_interrupts("tim2") == irqs + 2, 100000);
	qt_run(100);
	t = timer_read(0);
	qt_check(t.expiries == 1 && mk_gio_events(0, &code) == before + 1, "the next does");

	for (u = 0; u < 4; u++)
		timer_start(u, TIMER_GIO_REPEAT, 20000 * (u + 1));
	mk_gio_start(0, 0, TIMER_GIO_OP_READ, 0, b, sizeof b);
	qt_unbind("stm32_periph");
	for (u = good = 0; u < 4; u++)
		good += tim(u, T_CR1) == 0 && tim(u, T_DIER) == 0 && tim(u, T_SR) == 0;
	mk_gio_done(0, 0, &code, NULL);
	qt_check(good == 4, "after unbind all are off");
	qt_run(qt_now() / 1000 * 2);
	qt_check(!qt_unclaimed(), "and stay silent");
}

/* Periods that need the prescaler. */
static void timers_long(void)
{
	struct timer t;
	struct run r;

	ready(4, 4);
	run_start(&r, 0, 5000000001ull, 3);
	qt_check(tim(0, T_PSC) == 1 && tim(0, T_ARR) == 2500000000u && run_all(&r, 1, 3, 2000000) == 3,
		 "5 s, three times");
	t = timer_read(0);
	/* 2500000001 counts of 2 ns. The model takes one less. */
	qt_check(t.period == 5000000002ull && t.expiries == 3, "it is rounded to %llu ns", (unsigned long long)t.period);
	qt_check(timer_start(3, TIMER_GIO_ONCE, 281474ull * 1000000000) == UDI_OK && tim(3, T_PSC) == 65535,
		 "the longest is accepted");
	qt_run(2000000);
	t = timer_read(3);
	qt_check(t.mode == TIMER_GIO_ONCE && t.time >= 2000000000 && t.time < 2010000000, "and runs: %llu ns",
		 (unsigned long long)t.time);
}

/* The registers for 900 periods, against 128-bit arithmetic. TIM3 has 16 bits on
 * the chip, so its driver reads that from ARR. */
static void timer_settings(void)
{
	static const uint32_t hz[] = { 84 * MHZ, 84 * MHZ, 32768 * 733 + 1 };
	unsigned u, i, good = 0;
	uint8_t limits[TIMER_GIO_LIMITS_SIZE];

	/* Without one-pulse mode the bit in CR1 stays 0. */
	qt_unbind("stm32_periph");
	qt_inject("tim3", 0, T_CR1, 0, 1);
	qt_rescan();
	qt_check(qt_bound("stm32_periph") == 2, "a timer that cannot run once is refused");
	qt_unbind("stm32_periph");
	qt_inject("tim3", 0, T_ARR, 0xffff, 1);
	qt_rescan();
	ready(3, 3);
	for (u = 0; u < 3; u++) {
		unsigned __int128 full = u == 1 ? 1ull << 16 : 1ull << 32, clocks, div, count;
		uint64_t least, most, ns;
		struct timer t;

		if (mk_gio(u, TIMER_GIO_OP_LIMITS, 0, limits, sizeof limits, 1) != UDI_OK)
			qt_fatal("LIMITS failed");
		least = ns_of(limits);
		most = ns_of(limits + 8);
		qt_check(least >= 20000 && least < 20050 && most == (uint64_t)(full * 65536 * 1000000000 / hz[u]),
			 "%u Hz: %llu to %llu ns", hz[u], (unsigned long long)least, (unsigned long long)most);
		for (i = 0; i < 300; i++) {
			/* from the shortest to the longest, evenly by magnitude */
			ns = i == 0 ? least : i == 1 ? most : 20021 + i * 7919ull * (i % 64 < 48 ? 1ull << i % 48 / 2 : 1);
			if (ns > most)
				ns = most - i;
			clocks = (unsigned __int128)(ns / 1000000000) * hz[u] +
				 ((unsigned __int128)(ns % 1000000000) * hz[u] + 500000000) / 1000000000;
			div = (clocks + full - 1) / full;
			count = (clocks + div / 2) / div;
			if (timer_start(u, TIMER_GIO_ONCE, ns) != UDI_OK) {
				qt_log("%u Hz: %llu ns is refused", hz[u], (unsigned long long)ns);
				continue;
			}
			t = timer_read(u);
			if (tim(u, T_PSC) == div - 1 && tim(u, T_ARR) == count - 1 &&
			    t.period == (uint64_t)(count * div * 1000000000 / hz[u]))
				good++;
			else
				qt_log("%u Hz, %llu ns: PSC %u, ARR %u, %llu ns", hz[u], (unsigned long long)ns,
				       tim(u, T_PSC), tim(u, T_ARR), (unsigned long long)t.period);
			timer_stop(u);
		}
	}
	qt_check(good == 900, "%u of 900 periods set PSC and ARR right, and READ has the rounded one", good);
	qt_check(timer_start(1, TIMER_GIO_ONCE, 60000000000ull) == UDI_STAT_NOT_UNDERSTOOD &&
		 timer_start(0, TIMER_GIO_ONCE, 60000000000ull) == UDI_OK, "a minute is too long for 16 bits");
}

/* ---- what is not there ------------------------------------------------------------- */

/* Addresses where QEMU has nothing, which reads as zero like a device without
 * its clock, and nodes that lack something. */
#define NODE(NAME, COMPATIBLE, BASE, CLOCK, ...) { \
	.name = (NAME), .compatible = { COMPATIBLE }, .regs = { { .base = (BASE), .size = 0x400, .widths = 4 } }, \
	.irqs = { __VA_ARGS__ }, .attrs = { QT_U32("plat_clock_frequency", CLOCK) } }
static const struct qt_device no_spi = NODE("a", "st,stm32f4-spi", 0x40005400, 42 * MHZ, QT_LINE(31));
static const struct qt_device no_adc = NODE("b", "st,stm32f4-adc", 0x40005800, 21 * MHZ, QT_LINE(33));
static const struct qt_device no_exti = NODE("c", "st,stm32-exti", 0x40005c00, 0, QT_LINE(72));
static const struct qt_device no_timer = NODE("d", "st,stm32-timers", 0x40001000, 84 * MHZ, QT_EDGE(54));
static const struct qt_device spi_clock = NODE("e", "st,stm32f4-spi", 0x40013000, 0, QT_LINE(35));
static const struct qt_device adc_clock = NODE("f", "st,stm32f4-adc", 0x40012000, 0, QT_LINE(18));
static const struct qt_device timer_clock = NODE("g", "st,stm32-timers", 0x40000000, 0, QT_EDGE(28));
static const struct qt_device timer_irqs = NODE("h", "st,stm32-timers", 0x40000400, 84 * MHZ, QT_EDGE(29), QT_EDGE(30));
/* It has three interrupts and says four, so the last cannot be attached. At
 * the end the host checks that the three were given back. The case "edges" shows
 * that the driver binds this device. */
static const struct qt_device exti_irqs = {
	.name = "i", .compatible = { "st,stm32-exti" }, .regs = { EXTI_REGS },
	.irqs = { QT_EDGE(6), QT_EDGE(7), QT_EDGE(8) }, .attrs = { QT_U32("plat_nirq", 4) },
};
/* Its first interrupt is one that the driver cannot name. */
static const struct qt_device exti_far = {
	.name = "j", .compatible = { "st,stm32-exti" }, .regs = { EXTI_REGS }, .irqs = { EXTI_IRQS },
	.attrs = { QT_U32("plat_nirq", 300), QT_U32("exti_first_irq", 256) },
};

static void absent(void)
{
	qt_check(qt_bound("stm32_periph") == 1 && mk_gio_units() == 1 && mk_gio_size(0) == 19,
		 "of eleven nodes the one with a working device is bound");
}

#define SPI_CHIP	.args = QT_LIST("-drive", "if=none,id=f,format=raw,file={dir}/flash.img", \
				"-device", "w25q80bl,id=flash,drive=f"), .prepare = flash_image
const struct qt_case qt_cases[] = {
	{ .name = "flash", .board = &netduinoplus2, .devices = QT_DEVICES(&f405_spi6), SPI_CHIP, .run = flash_chip },
	{ .name = "flash-f205", .board = &netduino2, .devices = QT_DEVICES(&f205_spi3), SPI_CHIP, .run = flash_chip },
	{ .name = "spi", .board = &netduinoplus2, .devices = QT_DEVICES(&f405_spi1, &f405_spi2, &f405_spi3),
	  .run = spi_registers },
	{ .name = "spi-unbind", .board = &netduinoplus2, .devices = QT_DEVICES(&f405_spi4, &f405_spi5), .run = spi_unbind },
	{ .name = "spi-f205", .board = &netduino2, .devices = QT_DEVICES(&f205_spi1, &f205_spi2, &f205_spi3),
	  .run = spi_unbind },
	{ .name = "adc", .board = &netduinoplus2, .devices = QT_DEVICES(&adc1, &adc2, &adc3), .run = adc },
	{ .name = "adc-more", .board = &netduinoplus2, .devices = QT_DEVICES(&adc1, &adc4, &adc5, &adc6), .run = adc },
	{ .name = "adc-f205", .board = &netduino2, .devices = QT_DEVICES(&adc1, &adc2, &adc3), .run = adc },
	{ .name = "edges", .board = &netduinoplus2, .devices = QT_DEVICES(&f405_exti), .run = edges },
	{ .name = "edges-later", .board = &netduinoplus2, .devices = QT_DEVICES(&f405_exti_later), .run = edges_later },
	{ .name = "ports", .board = &netduinoplus2, .devices = QT_DEVICES(&syscfg), .run = ports },
	{ .name = "ports-f205", .board = &netduino2, .devices = QT_DEVICES(&syscfg), .run = ports },
	{ .name = "timers", .board = &netduinoplus2, .devices = QT_DEVICES(&tim2, &tim3, &tim4, &tim5), .run = timers,
	  .max_step_us = 20 },
	{ .name = "timers-more", .board = &netduinoplus2, .devices = QT_DEVICES(&tim2, &tim3, &tim4, &tim5), .run = timers_more },
	{ .name = "timers-f205", .board = &netduino2, .devices = QT_DEVICES(&tim2, &tim3, &tim4, &tim5), .run = timers,
	  .max_step_us = 20 },
	{ .name = "timers-long", .board = &netduinoplus2, .devices = QT_DEVICES(&tim2, &tim3, &tim4, &tim5), .run = timers_long },
	{ .name = "timer-settings", .board = &netduinoplus2, .devices = QT_DEVICES(&tim2_84, &tim3_84, &tim4_odd),
	  .run = timer_settings },
	{ .name = "absent", .board = &netduinoplus2, .devices = QT_DEVICES(&no_spi, &no_adc, &no_exti, &no_timer, &spi_clock,
	  &adc_clock, &timer_clock, &timer_irqs, &exti_irqs, &exti_far, &adc2), .run = absent },
	{0}
};
