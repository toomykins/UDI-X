/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_macio_misc on the GPIO cell and the NVRAM of QEMU's Macintoshes. The model
 * of the pins has no lines to the outside, so the test looks at its registers.
 * One pin is moved by another device, the PMU. What is written to the NVRAM
 * has to arrive in the image file behind it, which only g3beige has.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#include "../common/gpio/gpio_gio.h"
#include "mk_gio.h"
#include "qtest.h"

/* ---- the boards ----------------------------------------------------------- */

/* The chip is a PCI device. The firmware would give it its address. */
#define MACIO	0x88000000u	/* in the window of both host bridges */
static void mac99_setup(void)
{
	/* UniNorth selects device 12 by bit 12, and the lower three bits of the
	 * offset by the address of the data. */
	qt_write(0xf2800000, 4, QT_LITTLE, 1 << 12 | 0x10);
	qt_write(0xf2c00000, 4, QT_LITTLE, MACIO);
	qt_write(0xf2800000, 4, QT_LITTLE, 1 << 12);
	qt_write(0xf2c00004, 2, QT_LITTLE, 6);
}
static void g3beige_setup(void)
{
	qt_write(0xfec00000, 4, QT_LITTLE, 0x80008010);
	qt_write(0xfee00000, 4, QT_LITTLE, MACIO);
	qt_write(0xfec00000, 4, QT_LITTLE, 0x80008004);
	qt_write(0xfee00000, 2, QT_LITTLE, 6);
}
#define BOARD(id, name_, cpu, options, setup_) \
	static const struct qt_board id = { \
		.name = name_, .qemu = cpu, .machine = name_ options, \
		.args = QT_LIST("-audiodev", "none,id=silent"), .setup = setup_ }
/* Only this variant has the GPIO cell. */
BOARD(mac99_pmu, "mac99", "ppc", ",via=pmu", mac99_setup);
BOARD(mac99, "mac99", "ppc", "", NULL);
/* With a 64-bit CPU, mac99 has another host bridge, the U3. */
BOARD(mac99_u3, "mac99", "ppc64", "", NULL);
BOARD(g3beige, "g3beige", "ppc", "", g3beige_setup);

#define GPIO	(MACIO + 0x50)
static bool absent;
/* The registers that the driver writes, in order */
static struct { uint32_t offset; uint8_t value; } log_[8];
static unsigned n_log;
static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	if (absent && !write)
		memset(bytes, 0xff, width);
	if (write && n_log < 8) {
		log_[n_log].offset = offset;
		log_[n_log++].value = bytes[0];
	}
}
static const struct qt_device gpio = {
	.name = "gpio@50", .compatible = { "mac-io-gpio" },
	.regs = { { .base = GPIO, .size = 0x30, .widths = 1, .extra = watch } },
}, short_gpio = {
	.name = "gpio@short", .compatible = { "mac-io-gpio" },
	.regs = { { .base = GPIO, .size = 0x2a, .widths = 1 } },
};

/* Two registers for a byte on the one and 16 on the other. */
#define NVRAM(id, name_, base_, size_) \
	static const struct qt_device id = { \
		.name = name_, .compatible = { "udi,macio-nvram" }, \
		.regs = { { .base = (base_), .size = (size_), .widths = 1 } } }
NVRAM(core99_nvram, "nvram@fff04000", 0xfff04000, 0x4000);
NVRAM(heathrow_nvram, "nvram@60000", MACIO + 0x60000, 0x20000);
NVRAM(half_nvram, "nvram@half", 0xfff04000, 0x1000);
NVRAM(odd_nvram, "nvram@odd", 0xfff04000, 0x6000);
/* Real machines of that generation have a flash chip there, which takes
 * commands. The driver must not touch it. */
static const struct qt_device flash = {
	.name = "nvram@flash", .compatible = { "nvram,flash" },
	.regs = { { .base = 0xfff04000, .size = 0x4000 } },
};

/* ---- requests ------------------------------------------------------------- */

static unsigned request(unsigned op, uint32_t lo, uint32_t hi, void *data, unsigned size)
{
	return mk_gio(0, op, (uint64_t)hi << 32 | lo, data, size, 100);
}

static bool bound(const char *when)
{
	return qt_check(qt_bound("macio_misc") == 1 && mk_gio_units() == 1, "driver and client are bound %s", when);
}

static void put32(uint8_t *b, uint32_t v)
{
	unsigned i;

	for (i = 0; i < 4; i++)
		b[i] = (uint8_t)(v >> 8 * i);
}

static uint32_t get32(const uint8_t *b)
{
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

/* The one word that an operation returns. */
static bool returns(unsigned op, uint32_t lo, uint32_t want)
{
	uint8_t b[4] = { 0xaa, 0xaa, 0xaa, 0xaa };
	unsigned status = request(op, lo, 0, b, 4);

	if (status != UDI_OK || get32(b) != want)
		qt_log("operation %x of %u: status %u, %08x instead of %08x", op, lo, status, get32(b), want);
	return status == UDI_OK && get32(b) == want;
}

/* ---- pins ---------------------------------------------------------------------- */

#define PINS		35
#define PMU_PIN		1	/* the PMU pulls it low when it wants attention */
#define HIGH_OUTPUT	(GPIO_GIO_OUTPUT | GPIO_GIO_HIGH)

static uint8_t reg(unsigned pin) { return (uint8_t)qt_read(GPIO + 8 + pin, 1, QT_LITTLE); }
static void set_reg(unsigned pin, uint8_t v) { qt_write(GPIO + 8 + pin, 1, QT_LITTLE, v); }

/* What each register should hold. Bit 0 is the level that the driver wants, bit 1
 * that of the pin, and bit 2 makes it an output. */
static uint8_t want[PINS];

static unsigned set_function(unsigned pin, unsigned function)
{
	return request(GPIO_GIO_OP_SET_FUNCTION, pin, function, NULL, 0);
}

static unsigned write_pins(unsigned bank, uint32_t mask, uint32_t value)
{
	uint8_t b[8];

	put32(b, mask);
	put32(b + 4, value);
	return request(GPIO_GIO_OP_WRITE, bank, 0, b, 8);
}

static uint32_t levels(unsigned bank)
{
	uint32_t v = 0;
	unsigned p;

	for (p = 0; p < 32 && 32 * bank + p < PINS; p++)
		v |= (uint32_t)(want[32 * bank + p] >> 1 & 1) << p;
	return v;
}

/* The registers, not going through the driver, and the levels through it. */
static bool as_expected(void)
{
	unsigned p;

	if (qt_fault("other-writer"))
		set_reg(20, reg(20) ^ 0x01);
	for (p = 0; p < PINS; p++)
		if (reg(p) != want[p]) {
			qt_log("pin %u has %02x instead of %02x", p, reg(p), want[p]);
			return false;
		}
	return returns(GPIO_GIO_OP_LEVELS, 0, levels(0)) && returns(GPIO_GIO_OP_LEVELS, 1, levels(1));
}

/* The register after a write of the driver, as the chip has it. */
static void expect(unsigned pin, uint8_t clear, uint8_t set)
{
	uint8_t v = (uint8_t)((want[pin] & ~clear) | set);

	if (v & 4)
		v = (uint8_t)((v & ~2) | (v & 1) << 1);
	want[pin] = v;
}

#define STEPS	500

static void pins(void)
{
	static uint8_t random[STEPS][12];
	unsigned p, i, n = 0, good = 0;
	uint8_t b[12] = { 0 };

	for (p = 0; p < PINS; p++)
		n += reg(p) == (p == PMU_PIN ? 2 : 0);
	qt_check(n == PINS, "binding has changed no pin");
	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == PINS, "the cell has %lu pins", mk_gio_size(0));
	want[PMU_PIN] = 2;
	/* The bit for the interrupt on both edges, and one with no known meaning */
	set_reg(3, 0x80);
	set_reg(30, 0x20);
	want[3] = 0x80;
	want[30] = 0x20;
	qt_check(as_expected(), "all pins are inputs, and only that of the PMU is high");

	/* The pins one by one */
	for (p = n = 0; p < PINS; p++) {
		if (p == PMU_PIN)
			continue;
		n += returns(GPIO_GIO_OP_FUNCTION, p, GPIO_GIO_INPUT);
		n += set_function(p, HIGH_OUTPUT) == UDI_OK;
		expect(p, 0, 5);
		n += as_expected() && returns(GPIO_GIO_OP_FUNCTION, p, GPIO_GIO_OUTPUT);
		n += write_pins(p / 32, 1u << p % 32, 0) == UDI_OK;
		expect(p, 1, 0);
		n += as_expected();
	}
	qt_check(n == 5 * (PINS - 1), "%u pins become outputs, high and then low", PINS - 1);

	/* Anything goes. */
	qt_pattern(random, sizeof random, 0x6d61);
	for (i = 0; i < STEPS; i++) {
		const uint8_t *r = random[i];
		unsigned bank = r[1] & 1, status;
		uint32_t mask = get32(r + 4), value = get32(r + 8);

		p = r[1] % PINS;
		if (r[0] % 3 == 0) {
			mask &= bank ? 7 : ~(1u << PMU_PIN);
			status = write_pins(bank, mask, value);
			for (p = 0; p < 32; p++)
				if (mask >> p & 1)
					expect(32 * bank + p, 1, value >> p & 1);
		} else if (p == PMU_PIN || r[0] % 3 == 1) {
			status = set_function(p, GPIO_GIO_INPUT);
			expect(p, 4, 0);
		} else {
			status = set_function(p, r[2] & 1 ? HIGH_OUTPUT : GPIO_GIO_OUTPUT);
			expect(p, 1, 4 | (r[2] & 1));
		}
		good += status == UDI_OK && as_expected();
	}
	qt_check(good == STEPS, "after %u of %u random steps all pins are right", good, STEPS);
	qt_check((want[3] & 0x80) && (want[30] & 0x20), "the other bits of the registers are kept");

	/* No level in between, and no two outputs that are high in turn at once */
	n = set_function(5, GPIO_GIO_INPUT) == UDI_OK;
	n_log = 0;
	n += set_function(5, HIGH_OUTPUT) == UDI_OK && n_log == 1 && log_[0].offset == 8 + 5 && (log_[0].value & 5) == 5;
	n += set_function(6, GPIO_GIO_OUTPUT) == UDI_OK;
	n_log = 0;
	n += write_pins(0, 3 << 5, 1 << 6) == UDI_OK && n_log == 2 && log_[0].offset == 8 + 5 && !(log_[0].value & 1) &&
		log_[1].offset == 8 + 6 && (log_[1].value & 1);
	n_log = 0;
	n += write_pins(0, 3 << 5, 1 << 5) == UDI_OK && n_log == 2 && log_[0].offset == 8 + 6 && !(log_[0].value & 1) &&
		log_[1].offset == 8 + 5 && (log_[1].value & 1);
	expect(5, 0, 5);
	expect(6, 1, 4);
	qt_check(n == 5 && as_expected(), "an output has its level from the start, and pins that go low are first");

	n = set_function(PINS, GPIO_GIO_INPUT) == UDI_STAT_NOT_UNDERSTOOD;
	n += set_function(4, GPIO_GIO_ALT(0)) == UDI_STAT_NOT_UNDERSTOOD;
	n += set_function(4, GPIO_GIO_HIGH) == UDI_STAT_NOT_UNDERSTOOD;
	n += write_pins(1, 8, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += write_pins(2, 0, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_WRITE, 0, 0, b, 12) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_WRITE, 0, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_WRITE, 0, 1, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_LEVELS, 2, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_LEVELS, 0, 0, b, 8) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_FUNCTION, PINS, 0, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_SET_FUNCTION, 4, GPIO_GIO_OUTPUT, b, 4) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_SET_PULL, 4, GPIO_GIO_PULL_UP, NULL, 0) == UDI_STAT_NOT_SUPPORTED;
	n += request(UDI_GIO_OP_READ, 0, 0, b, 4) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 14 && as_expected(), "%u of 14 wrong requests are refused and change nothing", n);

	qt_unbind("macio_misc");
	for (p = n = 0; p < PINS; p++)
		n += reg(p) == want[p];
	qt_rescan();
	if (bound("again"))
		qt_check(n == PINS && as_expected(), "unbinding and binding change no pin");
}

/* An input that another device moves */
static void pmu(void)
{
	unsigned pin = qt_fault("other-pin") ? 2 : PMU_PIN;
	uint64_t at;

	if (!bound("at first"))
		return;
	qt_check(returns(GPIO_GIO_OP_LEVELS, 0, 1u << pin), "the pin of the PMU is high");
	/* Its clock ticks once a second, and it wants to say so. */
	at = qt_now();
	while (returns(GPIO_GIO_OP_LEVELS, 0, 1u << PMU_PIN) && qt_now() - at < 2000000000)
		qt_run(10000);
	qt_check(returns(GPIO_GIO_OP_LEVELS, 0, 0) && qt_now() - at >= 900000000 && qt_now() - at <= 1100000000,
		 "it goes low after %u ms", (unsigned)((qt_now() - at) / 1000000));
	qt_unbind("macio_misc");
}

static void gpio_refused(void)
{
	qt_check(mk_gio_units() == 1, "of two descriptions, the one without all pins is refused");
	absent = true;
	qt_rescan();
	qt_check(mk_gio_units() == 0, "registers of all ones are refused");
	absent = false;
	qt_rescan();
	qt_check(mk_gio_units() == 1 && returns(GPIO_GIO_OP_LEVELS, 0, 1u << PMU_PIN), "the cell works after that");
}

/* Unbind right after requests, before any has an answer. */
static void inflight(void)
{
	static uint8_t b[MK_GIO_SLOTS][8];
	unsigned i, status, ok = 0, ended = 0;

	if (!bound("at first"))
		return;
	for (i = 0; i < 8; i++) {
		put32(b[i], 1u << (10 + i));
		put32(b[i] + 4, ~0u);
		if (mk_gio_start(0, (int)i, GPIO_GIO_OP_WRITE, 0, b[i], 8))
			qt_fatal("not accepted");
	}
	qt_unbind("macio_misc");
	for (i = 0; i < 8; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			ok += status == UDI_OK && reg(10 + i) == 1;
			ended += status == UDI_STAT_TERMINATED && reg(10 + i) == 0;
		}
	qt_check(ok + ended == 8, "an unbind overtakes 8 requests: %u are done, %u ended without a trace", ok, ended);
	qt_rescan();
	bound("again");
}

/* ---- NVRAM ------------------------------------------------------------------------ */

#define SIZE	0x2000u
static uint8_t image[SIZE], data[SIZE + 1], back[SIZE + 1], file[SIZE];

static uint64_t base(void) { return qt_case->devices[0]->regs[0].base; }
static unsigned stride(void) { return qt_case->devices[0]->regs[0].size / SIZE; }
static bool has_file(void) { return qt_case->prepare != NULL; }

static void make_image(void)
{
	qt_pattern(image, SIZE, 0x99);
	qt_save("nvram", image, SIZE);
}

/* The memory, not going through the driver */
static bool holds(const uint8_t *want_, const char *what)
{
	unsigned i, bad = 0;

	if (qt_fault("changed-memory"))
		qt_write(base() + 0x123 * stride(), 1, QT_BIG, want_[0x123] ^ 0x08);
	for (i = 0; i < SIZE; i++)
		bad += qt_read(base() + i * stride(), 1, QT_BIG) != want_[i];
	if (bad)
		qt_log("%s: %u bytes of the memory differ", what, bad);
	if (has_file()) {
		uint8_t bit = want_[0x1ff0] ^ 0x40;

		qt_qemu_finish();
		if (qt_fault("changed-image"))
			qt_patch("nvram", 0x1ff0, &bit, 1);
		qt_load("nvram", 0, file, SIZE);
		if (memcmp(file, want_, SIZE)) {
			qt_log("%s: the image file differs", what);
			bad++;
		}
	}
	return !bad;
}

static void nvram(void)
{
	static const struct { unsigned at, size; } piece[] = {
		{ 0, 1 }, { SIZE - 1, 1 }, { 511, 2 }, { 1, 512 }, { 100, 513 }, { 0x0fff, 0x1001 }, { 7, 1025 }, { 0, 0 }, { SIZE, 0 }
	};
	unsigned i, n = 0, sum = 0;

	if (!bound("at first"))
		return;
	qt_check(mk_gio_size(0) == SIZE, "it has %lu bytes", mk_gio_size(0));

	/* QEMU puts the partitions of Open Firmware and Mac OS X there. */
	qt_check(request(UDI_GIO_OP_READ, 0, 0, data, SIZE) == UDI_OK, "all of it is read");
	for (i = 0; i < SIZE; i++)
		n += data[i] == qt_read(base() + i * stride(), 1, QT_BIG);
	qt_check(n == SIZE && data[0] == 0x70 && !memcmp(data + 4, "system", 7) && data[0x1000] == 0x5a &&
		 !memcmp(data + 0x1004, "wwwwwwwwwww", 12) && !memcmp(data + 0x1014, "\0\0\0\2", 4),
		 "these are QEMU's two partitions");
	/* The second has an Adler-32 checksum, which begins with 0 here. */
	for (i = 0x1014, n = 0; i < SIZE; i++) {
		n = (n + data[i]) % 65521;
		sum = (sum + n) % 65521;
	}
	n |= sum << 16;
	qt_check(n == ((uint32_t)data[0x1010] << 24 | (uint32_t)data[0x1011] << 16 | (uint32_t)data[0x1012] << 8 |
		       data[0x1013]), "the checksum of the second is right: %08x", n);

	qt_pattern(data, SIZE, 0x4e56);
	memcpy(back, data, SIZE);
	qt_check(request(UDI_GIO_OP_WRITE, 0, 0, data, SIZE) == UDI_OK && holds(back, "all"), "all of it is written");

	for (i = n = 0; i < sizeof piece / sizeof piece[0]; i++) {
		unsigned at = piece[i].at, size = piece[i].size;

		qt_pattern(data, SIZE, 0x100 + i);
		memcpy(back + at, data, size);
		n += request(UDI_GIO_OP_WRITE, at, 0, data, size) == UDI_OK && holds(back, "a piece");
		memset(data, 0x55, sizeof data);
		n += request(UDI_GIO_OP_READ, at, 0, data, size) == UDI_OK && !memcmp(data, back + at, size) &&
			data[size] == 0x55;
	}
	qt_check(n == 2 * i, "%u pieces are written and read, and nothing around them changes", i);

	n = request(UDI_GIO_OP_READ, 0, 0, data, SIZE + 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_WRITE, SIZE - 1, 0, data, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_WRITE, SIZE + 1, 0, data, 0) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_WRITE, 0xffffffff, 0, data, 2) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(UDI_GIO_OP_WRITE, 0, 1, data, 1) == UDI_STAT_NOT_UNDERSTOOD;
	n += request(GPIO_GIO_OP_WRITE, 0, 0, data, 8) == UDI_STAT_NOT_SUPPORTED;
	qt_check(n == 6 && holds(back, "refused"), "%u of 6 wrong requests are refused and change nothing", n);

	/* A bit that does not take what is written */
	data[0] = back[600];
	qt_inject(qt_case->devices[0]->name, 0, 600 * stride(), back[600] ^ 1, 1);
	qt_check(request(UDI_GIO_OP_WRITE, 600, 0, data, 1) == UDI_STAT_DATA_ERROR && !qt_injections_left(),
		 "a byte that reads back wrong is an error");

	/* An unbind in the middle of a long write */
	qt_pattern(data, SIZE, 0x777);
	if (mk_gio_start(0, 0, UDI_GIO_OP_WRITE, 0, data, SIZE) || mk_gio_start(0, 1, UDI_GIO_OP_WRITE, 0, data, 1))
		qt_fatal("not accepted");
	qt_run(20);
	qt_unbind("macio_misc");
	for (n = 0; n < SIZE && qt_read(base() + n * stride(), 1, QT_BIG) == data[n]; n++)
		;
	memcpy(back, data, n);
	{
		unsigned first = 99, second = 99;

		qt_check(mk_gio_done(0, 0, &first, NULL) && mk_gio_done(0, 1, &second, NULL) &&
			 first == UDI_STAT_TERMINATED && second == UDI_STAT_TERMINATED,
			 "an unbind ends a long write and the one behind it");
	}
	/* Bytes that are the same in both patterns may follow the last part. */
	qt_check(n >= 512 && n < SIZE && n % 512 < 8 && holds(back, "cut short"), "%u bytes were written", n);
	qt_rescan();
	if (bound("again"))
		qt_check(request(UDI_GIO_OP_READ, 0, 0, data, SIZE) == UDI_OK && !memcmp(data, back, SIZE),
			 "the memory keeps its contents");
}

static void nvram_refused(void)
{
	qt_check(qt_bound("macio_misc") == 1 && mk_gio_units() == 1, "one of four descriptions is accepted");
	qt_check(request(UDI_GIO_OP_READ, 0, 0, data, 1) == UDI_OK && data[0] == 0x70, "it is the right one");
}

#define IMAGE	"-drive", "if=mtd,format=raw,file={dir}/nvram"
const struct qt_case qt_cases[] = {
	{ .name = "gpio", .board = &mac99_pmu, .devices = QT_DEVICES(&gpio), .run = pins },
	{ .name = "pmu", .board = &mac99_pmu, .devices = QT_DEVICES(&gpio), .run = pmu },
	{ .name = "gpio-refused", .board = &mac99_pmu, .devices = QT_DEVICES(&short_gpio, &gpio), .run = gpio_refused },
	{ .name = "gpio-inflight", .board = &mac99_pmu, .devices = QT_DEVICES(&gpio), .run = inflight },
	{ .name = "nvram-mac99", .board = &mac99, .devices = QT_DEVICES(&core99_nvram), .run = nvram },
	{ .name = "nvram-g3beige", .board = &g3beige, .devices = QT_DEVICES(&heathrow_nvram), .args = QT_LIST(IMAGE),
	  .prepare = make_image, .run = nvram },
	{ .name = "nvram-mac99-u3", .board = &mac99_u3, .devices = QT_DEVICES(&core99_nvram), .run = nvram },
	{ .name = "nvram-refused", .board = &mac99, .devices = QT_DEVICES(&half_nvram, &odd_nvram, &flash, &core99_nvram),
	  .run = nvram_refused },
	{0}
};
