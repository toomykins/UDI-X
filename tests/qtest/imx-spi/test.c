/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_imx_spi on three i.MX boards, with the flash chip that QEMU's sabrelite
 * has and with one that the test adds to each board's last controller. The test
 * is the client of every chip select and speaks the chips' protocol. */
#include <string.h>
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "../common/spi/spi_gio.h"
#include "mk_gio.h"

/* Registers and bits, with the reference manuals' names. */
#define CONREG		0x08
#define CONFIGREG	0x0c
#define INTREG		0x10
#define STATREG		0x18
#define PERIODREG	0x1c
#define OFF		0xf0	/* CONREG: disabled, all channels masters */
#define ON		0xf1
#define XCH		0x04
#define TE		0x01
#define RR		0x08
#define RO		0x40

#define CPHA	SPI_GIO_CPHA
#define CPOL	SPI_GIO_CPOL
#define MHZ	1000000u
#define HOLD	SPI_GIO_HOLD
#define MAX	512u			/* bytes in a burst */

/* ---- boards ------------------------------------------------------------------ */

/* Addresses and interrupts are those of the device trees. The clocks are usual
 * values: the model has no bit rate. */
#define ECSPI(id, irq, addr, hz, compat, ...)					\
	static struct qt_device id = {						\
		.name = #id, .compatible = { compat, "fsl,imx51-ecspi" },	\
		.regs = { { .base = (addr), .size = 0x1000, .widths = 4 } },	\
		.irqs = { QT_LINE(irq) },					\
		.attrs = { QT_U32("plat_clock_frequency", hz), __VA_ARGS__ } }

#define BOARD(id, machine_, gic)						\
	static const struct qt_board id = {					\
		.name = machine_, .qemu = "arm", .machine = machine_,		\
		.intercept = { .path = "/machine/soc/" gic } }

/* The flash chip of the board is selected by pin 19 of the third GPIO port.
 * Firmware has made that an output, and pins 3 and 21, which have to keep
 * their levels. */
#define GPIO3		0x020a4000
#define GPIO_GDIR	0x04
#define PIN		(1u << 19)
#define OTHERS		(1u << 21 | 1u << 3)
#define OTHER_LEVELS	(1u << 21)

static void sabrelite_pins(void)
{
	qt_write(GPIO3, 4, QT_LITTLE, PIN | OTHER_LEVELS);
	qt_write(GPIO3 + GPIO_GDIR, 4, QT_LITTLE, qt_fault("loose-select") ? OTHERS : PIN | OTHERS);
}

static const struct qt_board sabrelite = {
	.name = "sabrelite", .qemu = "arm", .machine = "sabrelite",
	.intercept = { .path = "/machine/soc/a9mpcore/gic" }, .setup = sabrelite_pins,
};
static struct qt_device mx6_ecspi1 = {
	.name = "mx6_ecspi1", .compatible = { "fsl,imx6q-ecspi", "fsl,imx51-ecspi" },
	.regs = { { .base = 0x02008000, .size = 0x1000, .widths = 4 }, { .base = GPIO3, .size = 4, .widths = 4 } },
	.irqs = { QT_LINE(31) },
	.attrs = {
		QT_U32("plat_clock_frequency", 60 * MHZ), QT_U32("spi_num_cs", 4),
		QT_STRING("spi_cs0_compatible", "sst,sst25vf016b"), QT_U32("spi_cs0_max_hz", 20 * MHZ),
		QT_U32("spi_cs0_on", 0), QT_U32("spi_cs0_off", PIN), QT_U32("spi_cs0_mask", PIN),
	},
};
ECSPI(mx6_ecspi2, 32, 0x0200c000, 60 * MHZ, "fsl,imx6q-ecspi",);
ECSPI(mx6_ecspi3, 33, 0x02010000, 60 * MHZ, "fsl,imx6q-ecspi",);
ECSPI(mx6_ecspi4, 34, 0x02014000, 60 * MHZ, "fsl,imx6q-ecspi",);
ECSPI(mx6_ecspi5, 35, 0x02018000, 60 * MHZ, "fsl,imx6q-ecspi",);

BOARD(mcimx6ul, "mcimx6ul-evk", "a7mpcore/gic");
ECSPI(mx6ul_ecspi1, 31, 0x02008000, 60 * MHZ, "fsl,imx6ul-ecspi",);
ECSPI(mx6ul_ecspi2, 32, 0x0200c000, 60 * MHZ, "fsl,imx6ul-ecspi",);
ECSPI(mx6ul_ecspi3, 33, 0x02010000, 60 * MHZ, "fsl,imx6ul-ecspi",);
ECSPI(mx6ul_ecspi4, 34, 0x02014000, 60 * MHZ, "fsl,imx6ul-ecspi",);

BOARD(mcimx7d, "mcimx7d-sabre", "a7mpcore/gic");
ECSPI(mx7d_ecspi1, 31, 0x30820000, 24 * MHZ, "fsl,imx7d-ecspi",);
ECSPI(mx7d_ecspi2, 32, 0x30830000, 24 * MHZ, "fsl,imx7d-ecspi",);
ECSPI(mx7d_ecspi3, 33, 0x30840000, 24 * MHZ, "fsl,imx7d-ecspi",);
ECSPI(mx7d_ecspi4, 34, 0x30630000, 24 * MHZ, "fsl,imx7d-ecspi",);

/* ---- helpers ------------------------------------------------------------------- */

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

static void inject(unsigned offset, uint32_t value, unsigned count)
{
	qt_inject(qt_case->devices[0]->name, 0, offset, value, count);
}

/* The chip select pin of sabrelite's flash chip. */
static bool selected(void)
{
	uint32_t pins = (uint32_t)qt_read(GPIO3, 4, QT_LITTLE);

	if ((pins & OTHERS) != OTHER_LEVELS)
		qt_fatal("another pin has changed: %08x", pins);
	return !(pins & PIN);
}

static bool is_off(void)
{
	return reg(CONREG) == OFF && !reg(INTREG);
}

static unsigned long settings(uint32_t lo, uint32_t hz)
{
	return (unsigned long)hz << 32 | lo;
}

static unsigned xfer(int unit, uint32_t lo, uint32_t hz, void *data, size_t size)
{
	return mk_gio(unit, SPI_GIO_OP_XFER, settings(lo, hz), data, size, 60000);
}

static uint32_t limit(int unit, unsigned which)
{
	uint8_t b[SPI_LIMITS_SIZE];

	if (mk_gio(unit, SPI_GIO_OP_LIMITS, 0, b, sizeof b, 1000) != UDI_OK)
		qt_fatal("no limits");
	return b[which] | b[which + 1] << 8 | b[which + 2] << 16 | (uint32_t)b[which + 3] << 24;
}

static void ready(unsigned controllers, int children)
{
	if (qt_bound("imxspi") != controllers || mk_gio_units() != children)
		qt_fatal("%u controllers and %d clients are bound", qt_bound("imxspi"), mk_gio_units());
	qt_check(true, "%u controller(s) and %d client(s) are bound", controllers, children);
}

/* ---- the flash chips --------------------------------------------------------------- */

#define SST_SIZE	(2u << 20)
#define W25_SIZE	(1u << 20)
#define ERASED		0x3000		/* a 4 KiB sector that is blank */

static uint8_t want[SST_SIZE], image[SST_SIZE];

static void content(uint32_t size, uint32_t seed)
{
	qt_pattern(want, size, seed);
	memset(want + ERASED, 0xff, 0x1000);
}

static void sst_image(void)
{
	content(SST_SIZE, 0x57);
	qt_save("sst.img", want, SST_SIZE);
}

static void w25_image(void)
{
	content(W25_SIZE, 0xf1);
	qt_save("w25.img", want, W25_SIZE);
}

/* QEMU connects no chip select of a controller to a chip. So the test moves
 * the select line of an added chip, around each transfer as hardware would. */
static bool added;
static uint32_t flash_lo, flash_hz;

static unsigned flash(void *data, size_t size)
{
	unsigned status;

	if (added)
		qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 0);
	status = xfer(0, flash_lo, flash_hz, data, size);
	if (added && !qt_fault("stuck-select"))
		qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 1);
	return status;
}

static void flash_byte(uint8_t command)
{
	if (flash(&command, 1) != UDI_OK)
		qt_fatal("command %02x failed", command);
}

static uint8_t flash_status(void)
{
	uint8_t b[2] = { 0x05 };

	return flash(b, 2) == UDI_OK ? b[1] : 0xff;
}

static bool flash_finish(void)
{
	int i;

	for (i = 0; i < 100; i++)
		if (!(flash_status() & 1))
			return true;
	return false;
}

static unsigned flash_address(uint8_t command, uint32_t address, void *data, size_t size)
{
	static uint8_t b[65535];
	unsigned status;

	b[0] = command;
	b[1] = address >> 16;
	b[2] = address >> 8;
	b[3] = address;

	if (size)
		memcpy(b + 4, data, size);
	status = flash(b, 4 + size);
	if (size)
		memcpy(data, b + 4, size);
	return status;
}

static bool flash_read(uint32_t address, void *data, size_t size)
{
	memset(data, 0, size);
	return flash_address(0x03, address, data, size) == UDI_OK;
}

static void check_id(unsigned maker, unsigned type, unsigned capacity)
{
	uint8_t id[4] = { 0x9f };

	qt_check(flash(id, 4) == UDI_OK && id[1] == maker && id[2] == type && id[3] == capacity,
		 "JEDEC ID %02x %02x %02x", id[1], id[2], id[3]);
}

/* Lengths on both sides of words, of a full FIFO and of the longest burst. */
static void check_reads(uint32_t size)
{
	static const unsigned sizes[] = { 1, 2, 3, 4, 5, 251, 252, 253, 256, 257, 505, 506, 507, 508,
					  509, 510, 511, 512, 1020, 1021, 4096, 65531 };
	static uint8_t got[65531];
	uint32_t longest = limit(0, SPI_LIM_LENGTH) - 4;
	const char *device = qt_case->devices[0]->name;
	unsigned long interrupts = qt_interrupts(device);
	uint64_t start = qt_now();
	unsigned i, good = 0, at;

	if (qt_fault("changed-flash"))
		want[0x1234 + 7 * 13 + 507] ^= 0x10;
	for (i = 0; i < sizeof sizes / sizeof *sizes && sizes[i] <= longest; i++) {
		at = 0x1234 + 7 * i;
		good += flash_read(at, got, sizes[i]) && !memcmp(got, want + at, sizes[i]);
	}
	qt_check(good == i, "%u of %u reads of 1 to %u bytes are what the image has", good, i, longest);
	for (at = size - 32 * 508, good = 0; at < size; at += 508)
		good += flash_read(at, got, 508) && !memcmp(got, want + at, 508);
	qt_check(good == 32, "%u of 32 reads at the end of the chip", good);
	interrupts = qt_interrupts(device) - interrupts;
	start = (qt_now() - start) / 1000;
	/* One for each FIFO. Without them every one takes a millisecond. */
	qt_check(interrupts >= i + 32 + 7 + 32 && start < 30000, "%lu interrupts, %u us", interrupts, (unsigned)start);
	if (qt_fault("changed-flash"))
		want[0x1234 + 7 * 13 + 507] ^= 0x10;
}

static void check_image(const char *name, uint32_t size)
{
	qt_qemu_finish();
	qt_load(name, 0, image, size);
	qt_check(!memcmp(image, want, size), "the image has it, and nothing else changed");
}

/* One read command in several transfers, while another client waits. */
static void held_reads(void)
{
	static const unsigned sizes[] = { 1, 2, 3, 1000, 7, 512, 4 };
	uint8_t command[4] = { 0x03, 0, 0x40, 0x01 }, got[1000], other = 0;
	unsigned i, at = 0x4001, good = 0, status;

	qt_check(xfer(0, HOLD, 0, command, 4) == UDI_OK && selected(), "the chip stays selected after a command");
	qt_check(!mk_gio_start(1, 0, SPI_GIO_OP_XFER, settings(0, MHZ), &other, 1), "a request at another chip select");
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++) {
		memset(got, 0, sizeof got);
		good += xfer(0, HOLD, 0, got, sizes[i]) == UDI_OK && !memcmp(got, want + at, sizes[i]);
		at += sizes[i];
	}
	qt_check(good == i, "%u of %u parts of one read are what the image has", good, i);
	qt_check(xfer(0, HOLD, MHZ, got, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 xfer(0, HOLD | CPHA, 0, got, 1) == UDI_STAT_NOT_UNDERSTOOD, "no other clock or mode while it is held");
	qt_run(5000);
	qt_check(!mk_gio_done(1, 0, &status, NULL) && selected(), "the other request waits");
	qt_check(xfer(0, 0, 0, NULL, 0) == UDI_OK && !selected(), "an empty transfer deselects the chip");
	qt_check(QT_WAIT(mk_gio_done(1, 0, &status, NULL), 100) && status == UDI_OK, "and the other request runs");
	command[0] = 0x9f;
	qt_check(xfer(0, SPI_GIO_NO_CS, 0, command, 4) == UDI_OK && !command[1] && !selected(),
		 "clocks for nobody get no answer");
}

/* The SST chip programs two bytes at a time and counts the address itself. */
static void sst(void)
{
	uint8_t data[64], b[6], other[1] = { 0x06 }, two[2] = { 0x05 };
	unsigned i, busy = 0;

	ready(1, 4);
	flash_lo = 0;
	flash_hz = 0;				/* the fastest: spi_cs0_max_hz */
	content(SST_SIZE, 0x57);
	check_id(0xbf, 0x25, 0x41);
	check_reads(SST_SIZE);

	flash_byte(0x06);			/* write enable */
	b[0] = 0x01;				/* no block is protected */
	b[1] = 0;
	qt_check(flash(b, 2) == UDI_OK && !(flash_status() & 0x3c), "the chip can be written");
	flash_byte(0x06);
	qt_check(flash_address(0x20, 0x8000, NULL, 0) == UDI_OK && flash_finish(), "a sector is erased");
	memset(want + 0x8000, 0xff, 0x1000);
	qt_pattern(data, sizeof data, 3);
	memcpy(want + 0x8100, data, sizeof data);
	flash_byte(0x06);
	flash_address(0xad, 0x8100, (uint8_t[]){ data[0], data[1] }, 2);
	for (i = 2; i < sizeof data; i += 2) {
		busy += !flash_finish();
		b[0] = 0xad;
		b[1] = data[i];
		b[2] = data[i + 1];
		busy += flash(b, 3) != UDI_OK;
	}
	flash_byte(0x04);			/* write disable */
	qt_check(!busy && flash_read(0x8100, b, 6) && !memcmp(b, data, 6), "64 bytes are programmed in 32 commands");

	/* Nobody is at the other chip selects, and the chip must not hear it. */
	for (i = 1; i < 4; i++) {
		other[0] = 0x06;
		two[0] = 0x05;
		two[1] = 0xff;
		qt_check(limit((int)i, SPI_LIM_CS) == i && xfer((int)i, 0, MHZ, other, 1) == UDI_OK &&
			 xfer((int)i, 0, MHZ, two, 2) == UDI_OK && !two[0] && !two[1] && !(flash_status() & 2),
			 "a write enable at chip select %u does not reach it", i);
	}
	flash_byte(0x06);
	qt_check(flash_status() & 2, "one at chip select 0 does");
	flash_byte(0x04);
	held_reads();
	check_image("sst.img", SST_SIZE);
	qt_check(xfer(0, HOLD, 0, NULL, 0) == UDI_OK && selected(), "the chip is held");
	qt_unbind("imxspi");
	qt_check(is_off() && !selected(), "after unbind the controller is off and the chip deselected");
}

/* A chip on the board's last controller, in mode 3. */
static void w25(void)
{
	uint8_t data[256], got[256];

	ready(1, 1);
	added = true;
	flash_lo = CPHA | CPOL;
	flash_hz = 12 * MHZ;
	content(W25_SIZE, 0xf1);
	qt_set_line("/machine/peripheral/flash", "ssi-gpio-cs", 0, 1);
	check_id(0xef, 0x40, 0x14);
	check_reads(W25_SIZE);

	qt_pattern(data, sizeof data, 3);
	memcpy(want + ERASED + 0x100, data, sizeof data);
	memcpy(got, data, sizeof got);
	flash_byte(0x06);
	qt_check(flash_address(0x02, ERASED + 0x100, got, sizeof got) == UDI_OK && flash_finish() &&
		 flash_read(ERASED + 0x100, got, sizeof got) && !memcmp(got, data, sizeof got), "a page is programmed");
	check_image("w25.img", W25_SIZE);
}

/* ---- the controller alone ------------------------------------------------------- */

/* Four controllers at work at once. Nothing is connected to them, so zeroes
 * arrive, at the interrupt line of each. */
static void controllers(void)
{
	static uint8_t data[4][3][MAX];
	unsigned status, done = 0, wrong = 0, i, n, k;

	ready(4, 4);
	memset(data, 0xa5, sizeof data);
	for (n = 0; n < 3; n++)
		for (i = 0; i < 4; i++)
			mk_gio_start((int)i, (int)n, SPI_GIO_OP_XFER, settings(0, 10 * MHZ), data[i][n], MAX);
	for (n = 0; n < 3; n++)
		for (i = 0; i < 4; i++)
			done += QT_WAIT(mk_gio_done((int)i, (int)n, &status, NULL), 1000) && status == UDI_OK;
	for (i = 0; i < 4; i++)
		for (n = 0; n < 3; n++)
			for (k = 0; k < MAX; k++)
				wrong += data[i][n][k] != 0;
	qt_check(done == 12 && !wrong, "%u of 12 transfers, %u wrong bytes", done, wrong);
	for (i = 0; i < 4; i++) {
		const struct qt_device *d = qt_case->devices[i];

		qt_check(qt_interrupts(d->name) >= 6 && qt_read(d->regs[0].base + CONREG, 4, QT_LITTLE) == OFF,
			 "%s: %lu interrupts, off again", d->name, qt_interrupts(d->name));
	}
}

/* Start a transfer and stop it after the first FIFO: no interrupt reaches the driver. */
static void start_held(int unit, uint32_t lo, uint32_t hz, void *data, size_t size)
{
	qt_hold_interrupts(true);
	inject(0, 0, 0);
	if (mk_gio_start(unit, 0, SPI_GIO_OP_XFER, settings(lo, hz), data, size))
		qt_fatal("a request is not accepted");
	if (!QT_WAIT(reg(INTREG), 100))
		qt_fatal("the transfer does not start");
}

static unsigned end_held(int unit)
{
	unsigned status = MK_GIO_TIMEOUT;

	qt_hold_interrupts(false);
	QT_WAIT(mk_gio_done(unit, 0, &status, NULL), 20000);
	return status;
}

static void registers(void)
{
	/* 60 MHz / ((PRE + 1) << POST), chip select, bits - 1: by hand */
	static const struct { int cs; uint32_t lo, hz; size_t size; uint32_t con, config; } set[] = {
		{ 1, 0, 60 * MHZ, 8, 0x03f400f1, 0x00000200 },			/* 60 MHz */
		{ 1, CPHA, 0xffffffff, 1, 0x007400f1, 0x00000202 },		/* 60 MHz */
		{ 1, CPOL, 20 * MHZ, 512, 0xfff420f1, 0x00200220 },		/* 20 MHz */
		{ 2, CPHA | CPOL, 19999999, 7, 0x037830f1, 0x00400444 },	/* 15 MHz */
		{ 3, SPI_GIO_WORD(16), MHZ, 6, 0x02fce2f1, 0x00000800 },	/* 1 MHz */
		{ 3, SPI_GIO_WORD(32), 400000, 4, 0x01fc94f1, 0x00000800 },	/* 375 kHz */
		{ 0, 0, 0, 3, 0x017020f1, 0x00000100 },				/* its limit, 20 MHz */
		{ 1, SPI_GIO_WORD(8), 115, 2, 0x00f4fff1, 0x00000200 },		/* 114 Hz: the slowest */
	};
	uint8_t data[MAX] = { 0 };
	unsigned long late;
	uint32_t enables;
	uint64_t start;
	unsigned i, st;

	ready(1, 4);
	qt_check(limit(0, SPI_LIM_FLAGS) == 0x33 && limit(0, SPI_LIM_LENGTH) == 65535 && mk_gio_size(0) == 65535 &&
		 limit(1, SPI_LIM_FLAGS) == 3 && limit(1, SPI_LIM_LENGTH) == 512 && mk_gio_size(1) == 512 &&
		 limit(0, SPI_LIM_MIN_HZ) == 115 && limit(0, SPI_LIM_MAX_HZ) == 20 * MHZ &&
		 limit(1, SPI_LIM_MAX_HZ) == 60 * MHZ && limit(0, SPI_LIM_WORDS) == 0x80008080, "the limits are right");
	for (i = 0; i < sizeof set / sizeof *set; i++) {
		uint32_t con, config;

		start = qt_now();
		start_held(set[i].cs, set[i].lo, set[i].hz, data, set[i].size);
		start = (qt_now() - start) / 1000;
		con = reg(CONREG);
		config = reg(CONFIGREG);
		st = end_held(set[i].cs);
		qt_check(st == UDI_OK && con == set[i].con && config == set[i].config && is_off(),
			 "%zu bytes at %u Hz: CONREG %08x, CONFIGREG %08x", set[i].size, set[i].hz, con, config);
	}
	qt_check(start > 17000 && start < 30000, "at 114 Hz it waited two clocks, %u us", (unsigned)start);

	/* In hardware a word takes its time. It is still in the FIFO after the
	 * start, and the first interrupt says that it has left, not that an
	 * answer has come. That has to bring a second one, not wait for the
	 * driver's timer. Under a hold no other read of the status comes first. */
	for (i = 1; i <= 2; i++) {
		unsigned long interrupts;
		uint32_t first;

		if (xfer(0, HOLD, 0, NULL, 0) != UDI_OK)
			qt_fatal("no hold");
		qt_hold_interrupts(true);
		inject(STATREG, 0, 1);
		if (mk_gio_start(0, 0, SPI_GIO_OP_XFER, settings(0, 0), data, 4 * i) || !QT_WAIT(reg(INTREG), 100))
			qt_fatal("the transfer does not start");
		first = reg(INTREG);
		if (qt_injections_left())
			qt_fatal("the status was not read");
		/* the interrupt handler, "has anything come?" and the end of that look */
		inject(STATREG, TE, 3);
		interrupts = qt_interrupts(NULL);
		start = qt_now();
		st = end_held(0);
		start = (qt_now() - start) / 1000;
		interrupts = qt_interrupts(NULL) - interrupts;
		qt_check(st == UDI_OK && first == (TE | RO) && !qt_injections_left() && interrupts == 2 && start < 500,
			 "%u slow word(s): INTREG %02x, %lu interrupts, %u us", i, first, interrupts, (unsigned)start);
	}

	/* The timer finishes a transfer, and its interrupt comes when nothing is
	 * left to do. Its cause stays: only the handler can silence it. */
	if (xfer(0, HOLD, 0, NULL, 0) != UDI_OK)
		qt_fatal("no hold");
	qt_hold_interrupts(true);
	inject(STATREG, 0, 1);
	st = xfer(0, HOLD, 0, data, 4);
	late = qt_interrupts(NULL);
	enables = reg(INTREG);
	qt_hold_interrupts(false);
	qt_run(1000);
	late = qt_interrupts(NULL) - late;
	qt_check(st == UDI_OK && enables == (TE | RO) && late == 1 && !reg(INTREG),
		 "a late interrupt comes %lu time(s)", late);
	qt_check(xfer(0, 0, 0, NULL, 0) == UDI_OK && is_off(), "and the hold ends");

	start = qt_now();
	for (i = 0, st = 0; i < 20; i++)
		st += xfer(1, 0, 60 * MHZ, data, MAX) == UDI_OK;
	start = (qt_now() - start) / 1000;
	/* Without interrupts each takes two milliseconds. */
	qt_check(st == 20 && start < 5000, "%u transfers in %u us", st, (unsigned)start);
}

static void refused(void)
{
	static const struct { uint32_t lo, hz; size_t size; unsigned status; const char *what; } bad[] = {
		{ 0x80, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "an unknown flag" },
		{ 0, 114, 1, UDI_STAT_NOT_UNDERSTOOD, "a clock below the slowest" },
		{ 0, 0, 1, UDI_STAT_NOT_UNDERSTOOD, "no clock for a device without a limit" },
		{ HOLD, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "a hold" },
		{ SPI_GIO_NO_CS, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "clocks for nobody" },
		{ SPI_GIO_LOOP, MHZ, 1, UDI_STAT_NOT_SUPPORTED, "a loop" },
		{ HOLD | SPI_GIO_LOOP, MHZ, 1, UDI_STAT_NOT_UNDERSTOOD, "a hold of the loop" },
		{ SPI_GIO_WORD(33), MHZ, 4, UDI_STAT_NOT_UNDERSTOOD, "words of 33 bits" },
		{ SPI_GIO_WORD(12), MHZ, 4, UDI_STAT_NOT_SUPPORTED, "words of 12 bits" },
		{ SPI_GIO_WORD(16), MHZ, 3, UDI_STAT_NOT_UNDERSTOOD, "one and a half words" },
		{ SPI_GIO_WORD(32), MHZ, 6, UDI_STAT_NOT_UNDERSTOOD, "one and a half long words" },
		{ 0, MHZ, 513, UDI_STAT_NOT_UNDERSTOOD, "too many bytes" },
	};
	uint8_t b[513] = { 0 };
	unsigned i, st;

	ready(1, 4);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		st = xfer(1, bad[i].lo, bad[i].hz, b, bad[i].size);
		qt_check(st == bad[i].status, "%s: status %u", bad[i].what, st);
	}
	qt_check(mk_gio(1, UDI_GIO_OP_READ, 0, b, 1, 1000) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(1, SPI_GIO_OP_LIMITS, 0, b, SPI_LIMITS_SIZE - 1, 1000) == UDI_STAT_NOT_UNDERSTOOD,
		 "another operation and a short buffer");
	qt_check(xfer(1, 0, MHZ, NULL, 0) == UDI_OK, "nothing to send is not an error");
	qt_check(!qt_interrupts(NULL) && is_off() && !selected(), "nothing reached the bus");
}

/* Registers read as if the controller were stuck, busy, or gone. */
static void errors(void)
{
	uint8_t b[MAX] = { 0 };
	uint64_t start;
	unsigned st;

	ready(1, 4);
	flash_hz = 0;
	/* Nothing arrives, and no interrupt. */
	start_held(0, 0, 0, b, MAX);
	inject(STATREG, TE, ~0u);
	start = qt_now();
	QT_WAIT(mk_gio_done(0, 0, &st, NULL), 1000);
	start = (qt_now() - start) / 1000;
	qt_check(st == UDI_STAT_TIMEOUT && is_off() && !selected(), "nothing arrives: status %u, the controller is off and the chip deselected", st);
	qt_check(start > 3000 && start < 20000, "after %u us", (unsigned)start);
	qt_hold_interrupts(false);

	inject(CONREG, ON | XCH, ~0u);
	qt_check(xfer(0, 0, 0, b, 4) == UDI_STAT_TIMEOUT && is_off() && !selected(), "so is a transfer whose clock never ends");
	start = qt_now();
	inject(CONREG, ON | XCH, 1);
	st = xfer(0, 0, 0, b, 4);
	start = (qt_now() - start) / 1000;
	qt_check(st == UDI_OK && !qt_injections_left() && start < 500, "one that ends a little late is waited for, %u us",
		 (unsigned)start);

	inject(STATREG, TE | RR, 1);
	qt_check(xfer(0, 0, 0, b, 4) == UDI_STAT_HW_PROBLEM && is_off() && !selected(), "a controller that is not idle is not started");
	inject(STATREG, 0xffffffff, 1);
	qt_check(xfer(0, 0, 0, b, 4) == UDI_STAT_NOT_RESPONDING, "one that is gone is noticed at the start");
	start_held(0, 0, 0, b, MAX);
	inject(STATREG, 0xffffffff, ~0u);
	QT_WAIT(mk_gio_done(0, 0, &st, NULL), 1000);
	qt_check(st == UDI_STAT_NOT_RESPONDING, "and later");
	start_held(0, 0, 0, b, MAX);
	inject(STATREG, TE | RR | RO, ~0u);
	st = end_held(0);
	qt_check(st == UDI_STAT_HW_PROBLEM && is_off() && !selected(), "a receive overflow is reported");

	/* Another device on the line, or no controller at all. The interrupt
	 * stays asserted and comes again. */
	qt_unclaimed();
	start_held(0, 0, 0, b, MAX);
	inject(STATREG, TE, 1);
	st = end_held(0);
	qt_check(st == UDI_OK && qt_unclaimed() == 1, "an interrupt of another device is not claimed");
	start_held(0, 0, 0, b, MAX);
	inject(STATREG, 0xffffffff, 1);
	st = end_held(0);
	qt_check(st == UDI_OK && qt_unclaimed() == 1, "nor is one when the registers read as ones");
	inject(0, 0, 0);
	flash_lo = 0;
	check_id(0xbf, 0x25, 0x41);
}

/* Something else at the address, and boards described wrongly. */
static void probe(void)
{
	static const struct { unsigned offset; uint32_t value; const char *what; } other[] = {
		{ PERIODREG, 0, "a register that does not hold its value" },
		{ STATREG, 0, "a FIFO that is not empty after a reset" },
		{ STATREG, 0xffffffff, "a status of all ones" },
		{ CONREG, 0, "a controller that cannot be enabled" },
	};
	static const struct { unsigned attr; bool absent; uint32_t value; const char *what; } wrong[] = {
		{ 0, true, 0, "a controller without a clock" }, { 0, false, 999999, "a clock below 1 MHz" },
		{ 1, false, 0, "no chip select" }, { 1, false, 5, "5 chip selects" },
		{ 5, true, 0, "one that can be turned on and not off" }, { 6, false, 1, "a pin that never changes" },
	};
	struct qt_irq irq = mx6_ecspi1.irqs[0];
	unsigned i;

	ready(1, 4);
	qt_unbind("imxspi");
	for (i = 0; i < sizeof other / sizeof *other; i++) {
		inject(other[i].offset, other[i].value, 1);
		qt_rescan();
		qt_check(!qt_bound("imxspi") && !qt_injections_left() && !mk_gio_units() && is_off(),
			 "%s is refused", other[i].what);
	}
	for (i = 0; i < sizeof wrong / sizeof *wrong; i++) {
		struct qt_attr *attr = &mx6_ecspi1.attrs[wrong[i].attr], saved = *attr;

		if (wrong[i].absent)
			attr->name = "something_else";
		attr->value = wrong[i].value;
		qt_rescan();
		qt_check(!qt_bound("imxspi") && !mk_gio_units(), "%s is refused", wrong[i].what);
		*attr = saved;
	}
	memset(&mx6_ecspi1.irqs[0], 0, sizeof irq);
	qt_rescan();
	qt_check(!qt_bound("imxspi") && !mk_gio_units(), "a controller without an interrupt is refused");
	mx6_ecspi1.irqs[0] = irq;
	/* Firmware left it running, with words in both FIFOs. */
	qt_write(0x02008000 + CONREG, 4, QT_LITTLE, 0x01f400f1);
	for (i = 0; i < 3; i++)
		qt_write(0x02008004, 4, QT_LITTLE, i);
	qt_write(0x02008000 + CONREG, 4, QT_LITTLE, 0x01f400f5);
	qt_check((reg(STATREG) & (RR | TE)) == RR, "words are left in both FIFOs, status %02x", reg(STATREG));
	qt_rescan();
	ready(1, 4);
	flash_lo = flash_hz = 0;
	check_id(0xbf, 0x25, 0x41);
}

static void unbind(void)
{
	static uint8_t data[2][12][MAX];
	unsigned status, n, i, terminated = 0, busy = 0, ok = 0, most = 0, least = ~0u;
	int cs;

	ready(1, 4);
	/* The controller stops in the first of many transfers. */
	start_held(0, 0, 0, data[0][0], MAX);
	inject(STATREG, TE, ~0u);
	for (n = 0; n < 12; n++)
		for (cs = 0; cs < 2; cs++)
			if (cs || n)
				mk_gio_start(cs, (int)n, SPI_GIO_OP_XFER, settings(0, MHZ), data[cs][n], MAX);
	qt_run(1000);
	for (n = 0; n < 12; n++)
		for (cs = 0; cs < 2; cs++)
			if (mk_gio_done(cs, (int)n, &status, NULL))
				busy += status == UDI_STAT_BUSY;
	qt_check(busy == 12 - 9 + 12 - 8, "%u requests are too many", busy);
	qt_unbind("imxspi");
	for (n = 0; n < 12; n++)
		for (cs = 0; cs < 2; cs++)
			if (mk_gio_done(cs, (int)n, &status, NULL)) {
				terminated += status == UDI_STAT_TERMINATED;
				ok += status == UDI_OK;
			}
	qt_check(terminated == 17 && !ok, "unbind ends the other %u", terminated);
	qt_check(is_off() && !selected(), "the controller is off and nobody is selected");
	inject(0, 0, 0);
	qt_hold_interrupts(false);

	/* In the middle of transfers that work, at many different moments. */
	for (i = 0, terminated = ok = 0; i < 12; i++) {
		unsigned now = 0;

		qt_rescan();
		if (mk_gio_units() != 4)
			qt_fatal("not bound again");
		for (n = 0; n < 8; n++)
			mk_gio_start(0, (int)n, SPI_GIO_OP_XFER, settings(0, MHZ), data[0][n], MAX);
		for (n = 0; n < 3 * i; n++)
			qt_poll();
		qt_unbind("imxspi");
		for (n = 0; n < 8; n++)
			if (mk_gio_done(0, (int)n, &status, NULL)) {
				terminated += status == UDI_STAT_TERMINATED;
				now += status == UDI_OK;
			}
		ok += now;
		most = now > most ? now : most;
		least = now < least ? now : least;
		if (!is_off() || selected())
			break;
	}
	qt_check(i == 12 && terminated + ok == 96 && terminated >= 12, "12 more unbinds: %u requests cut short, %u complete",
		 terminated, ok);
	qt_check(least == 0 && most > 2, "after %u to %u of 8 requests", least, most);
	qt_rescan();
	ready(1, 4);
	flash_lo = flash_hz = 0;
	check_id(0xbf, 0x25, 0x41);
}

#define SST(name_, function) { .name = name_, .board = &sabrelite, .devices = QT_DEVICES(&mx6_ecspi1), \
	.prepare = sst_image, .run = function, .args = QT_LIST("-drive", "if=mtd,format=raw,file={dir}/sst.img") }
#define W25(name_, board_, device) { .name = name_, .board = &board_, .devices = QT_DEVICES(&device), \
	.prepare = w25_image, .run = w25, .args = QT_LIST("-drive", "if=none,id=image,format=raw,file={dir}/w25.img", \
							  "-device", "w25q80bl,id=flash,drive=image") }
#define ALL(name_, board_, ...) { .name = name_, .board = &board_, .devices = QT_DEVICES(__VA_ARGS__), \
	.run = controllers }

const struct qt_case qt_cases[] = {
	SST("sabrelite", sst),
	W25("sabrelite-ecspi5", sabrelite, mx6_ecspi5),
	W25("mcimx6ul-ecspi4", mcimx6ul, mx6ul_ecspi4),
	W25("mcimx7d-ecspi4", mcimx7d, mx7d_ecspi4),
	ALL("sabrelite-all", sabrelite, &mx6_ecspi2, &mx6_ecspi3, &mx6_ecspi4, &mx6_ecspi5),
	ALL("mcimx6ul-all", mcimx6ul, &mx6ul_ecspi1, &mx6ul_ecspi2, &mx6ul_ecspi3, &mx6ul_ecspi4),
	ALL("mcimx7d-all", mcimx7d, &mx7d_ecspi1, &mx7d_ecspi2, &mx7d_ecspi3, &mx7d_ecspi4),
	SST("settings", registers),
	SST("refused", refused),
	SST("errors", errors),
	SST("probe", probe),
	SST("unbind", unbind),
	{0}
};
