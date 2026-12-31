/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_xilinx_spi on petalogix-ml605, which has a flash chip behind each of four chip
 * selects. The test is the client and speaks their protocol. */
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "xilinx.h"
#include "../common/spi/spi_gio.h"
#include "mk_gio.h"

/* Registers */
#define DGIER	0x1c
#define IPISR	0x20
#define IPIER	0x28
#define SPICR	0x60
#define SPISR	0x64
#define DTR	0x68
#define SSR	0x70
#define EMPTY	0x05		/* SPISR: both FIFOs */
#define FULL	0x09		/* the transmit FIFO is, the other is empty */
#define IDLE	0x186		/* SPICR: on, master, manual, inhibited */

#define HOLD	SPI_GIO_HOLD
#define HZ	6250000u	/* 100 MHz / 16 */

#define CORE(irqs_, ...) { \
	.name = "spi", .compatible = { "xlnx,xps-spi-2.00.b" }, \
	.regs = { { .base = ML605_SPI, .size = 0x80, .widths = 4 } }, .irqs = irqs_, .attrs = { __VA_ARGS__ }, \
}
#define CLOCK	QT_U32("xilinx_spi_hz", HZ)
#define BIG	QT_BOOL("plat_big_endian", 1)
#define CHIPS	QT_U32("spi_num_cs", 4), QT_STRING("spi_cs0_compatible", "jedec,spi-nor"), \
		QT_U32("spi_cs0_max_hz", 50000000), QT_U32("spi_cs2_max_hz", 1000000)
#define BOARD	{ QT_LINE(ML605_SPI_IRQ) }
#define NONE	{ { .kind = QT_IRQ_NONE } }
/* The cases with this see the core's own lines: 0 is the interrupt and 1 to 4 the
 * chip selects, low when active. */
#define LINES	{ QT_LINE(0) }
const struct qt_device spi_be = CORE(BOARD, CLOCK, BIG, CHIPS), spi_le = CORE(BOARD, CLOCK, CHIPS);
const struct qt_device spi_lines = CORE(LINES, CLOCK, BIG, CHIPS), spi_bare = CORE(NONE, CLOCK, BIG, CHIPS);
struct qt_device spi_probed = CORE(LINES, CLOCK, BIG, QT_U32("spi_num_cs", 1), QT_U32("spi_cs0_max_hz", 0));

static int unit;				/* the client that the calls below use */

static unsigned long settings(uint32_t lo, uint32_t hz)
{
	return (unsigned long)hz << 32 | lo;
}

static unsigned xfer(uint32_t lo, uint32_t hz, void *data, size_t size)
{
	return mk_gio(unit, SPI_GIO_OP_XFER, settings(lo, hz), data, size, 5000);
}

static uint32_t limit(unsigned which)
{
	uint8_t b[SPI_LIMITS_SIZE];

	if (mk_gio(unit, SPI_GIO_OP_LIMITS, 0, b, sizeof b, 1000) != UDI_OK)
		qt_fatal("no limits");
	return b[which] | b[which + 1] << 8 | b[which + 2] << 16 | (uint32_t)b[which + 3] << 24;
}

/* Use the client of a chip select. */
static void choose(unsigned cs)
{
	for (unit = 0; unit < mk_gio_units(); unit++)
		if (limit(SPI_LIM_CS) == cs)
			return;
	qt_fatal("no client has chip select %u", cs);
}

static void ready(int clients)
{
	if (qt_bound("xilspi") != 1 || mk_gio_units() != clients)
		qt_fatal("the driver or its clients are not bound");
	qt_check(true, "the driver and its %d clients are bound", clients);
	choose(0);
}

/* ---- the flash chips ------------------------------------------------------------ */

/* N25Q128 of 16 MiB. Chip selects 0 and 3 have an image. */
#define FLASH_SIZE	(16u << 20)
#define FILLED		(128u << 10)
static uint8_t want[FLASH_SIZE], image[FLASH_SIZE], buffer[65540];

void spi_images(void)
{
	qt_pattern(image, FILLED, 0xf1);
	qt_save_sparse("flash0.img", image, FILLED, FLASH_SIZE);
	qt_pattern(image, FILLED, 0x77);
	qt_save_sparse("flash3.img", image, FILLED, FLASH_SIZE);
}

static unsigned flash(void *data, size_t size)
{
	return xfer(0, 0xffffffff, data, size);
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

static bool reads(const char *file, uint32_t at, size_t size)
{
	static uint8_t right[65536];

	qt_load(file, at, right, size);
	if (qt_fault("changed-flash"))
		right[size / 2] ^= 1;
	memset(buffer, 0, sizeof buffer);
	return flash_at(0x03, at, size) == UDI_OK && !memcmp(buffer + 4, right, size);
}

static bool flash_done(void)
{
	uint8_t status[2] = { 0, 1 };
	unsigned i;

	for (i = 0; i < 100 && (status[1] & 1); i++) {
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

	return flash(id, 4) == UDI_OK && id[1] == 0x20 && id[2] == 0xba && id[3] == 0x18 && REG(SSR) == ~0u;
}

void spi_flash(void)
{
	/* around the FIFO's 256 bytes, the driver's 512, and more */
	static const size_t sizes[] = { 1, 2, 3, 4, 251, 252, 253, 507, 508, 509, 764, 4096, 20001, 65531 };
	unsigned long before;
	unsigned i, good = 0;
	int first, holder;
	uint8_t status[2] = { 5 };

	ready(4);
	qt_check(limit(SPI_LIM_MAX_HZ) == HZ && limit(SPI_LIM_MIN_HZ) == HZ && limit(SPI_LIM_LENGTH) == mk_gio_size(unit) &&
		 limit(SPI_LIM_FLAGS) == 0x33 && limit(SPI_LIM_WORDS) == 0x80008080, "the limits are right");
	qt_check(chip_answers() && REG(SPICR) == IDLE, "the JEDEC ID of an N25Q128");
	qt_load("flash0.img", 0, want, sizeof want);
	for (i = 0; i < sizeof sizes / sizeof *sizes; i++)
		good += reads("flash0.img", 0x1234 + 7 * (i / 5), sizes[i]);
	qt_check(good == i, "%u of %u reads of 1 to 65531 bytes are what the image has", good, i);
	before = qt_interrupts("spi");
	qt_check(reads("flash0.img", 0, 5116) && qt_interrupts("spi") - before == 20, "5120 bytes are 20 bursts: %lu interrupts",
		 qt_interrupts("spi") - before);

	/* A command and its answer in two transfers of other word sizes. */
	memcpy(buffer, "\x03\0\x20\0", 4);
	qt_check(xfer(HOLD | SPI_GIO_WORD(32), HZ, buffer, 4) == UDI_OK && REG(SSR) == 0xfffffffe &&
		 xfer(SPI_GIO_WORD(32), HZ, buffer, 512) == UDI_OK && REG(SSR) == ~0u && !memcmp(buffer, want + 0x2000, 512),
		 "words of 32 bits, and a hold");
	memcpy(buffer, "\x03\0\x20\0", 4);
	qt_check(xfer(SPI_GIO_WORD(16), HZ, buffer, 514) == UDI_OK && !memcmp(buffer + 4, want + 0x2000, 510),
		 "words of 16 bits");

	qt_check(write_enable() && flash_at(0xd8, 0x10000, 0) == UDI_OK && flash_done(), "a sector is erased");
	memset(want + 0x10000, 0xff, 0x10000);
	qt_pattern(buffer + 4, 256, 3);
	memcpy(want + 0x18100, buffer + 4, 256);
	qt_check(write_enable() && flash_at(0x02, 0x18100, 256) == UDI_OK && flash_done(), "and a page programmed");
	/* Without the end of the select each time the chip would ignore this. */
	qt_check(write_enable() && flash(status, 2) == UDI_OK && (status[1] & 2), "write enable shows in its status");
	qt_qemu_finish();
	qt_load("flash0.img", 0, image, sizeof image);
	qt_check(!memcmp(image, want, sizeof want), "the image has both, and nothing else changed");

	first = unit;
	choose(3);
	qt_check(chip_answers() && reads("flash3.img", 0x1ff00, 700), "the chip at select 3 has its own image");
	qt_load("flash3.img", 0, image, sizeof image);
	qt_pattern(want, FILLED, 0x77);
	qt_check(!memcmp(image, want, FILLED) && xfer(HOLD, HZ, NULL, 0) == UDI_OK && REG(SSR) == 0xfffffff7,
		 "which did not change");
	/* Another client waits for the end of the hold, even with LIMITS. */
	holder = unit;
	unit = first;
	buffer[0] = 0x9f;
	mk_gio_start(unit, 1, SPI_GIO_OP_XFER, settings(0, HZ), buffer, 4);
	qt_run(2000);
	qt_check(!mk_gio_done(unit, 1, &i, NULL), "a client waits while another holds the bus");
	unit = holder;
	qt_check(xfer(0, HZ, NULL, 0) == UDI_OK, "the hold ends");
	unit = first;
	qt_check(QT_WAIT(mk_gio_done(unit, 1, &i, NULL), 100) && i == UDI_OK && buffer[1] == 0x20, "and gets it then");

	choose(2);
	qt_check(limit(SPI_LIM_MAX_HZ) == 1000000 && xfer(0, 0, buffer, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 xfer(0, HZ, buffer, 1) == UDI_STAT_NOT_UNDERSTOOD && REG(SSR) == ~0u, "a chip that is too slow is not used");
	qt_unbind("xilspi");
	qt_check(REG(SPICR) == 0x100 && !REG(DGIER) && !REG(IPIER), "unbind resets the core");
}

/* The platform has no interrupt for it. */
void spi_polled(void)
{
	ready(4);
	qt_check(chip_answers() && reads("flash0.img", 0x1234, 5000) && !qt_interrupts(NULL) && !REG(DGIER),
		 "a chip is read by polling");
	qt_unbind("xilspi");
}

/* ---- the core alone --------------------------------------------------------------- */

/* On the wire. */
static bool active(void)
{
	return !qt_line_level(1);
}

void spi_refused(void)
{
	static const struct { uint32_t lo; unsigned cr; } modes[] = {
		{ 0, 0 }, { SPI_GIO_CPHA, 0x10 }, { SPI_GIO_CPOL, 0x08 }, { SPI_GIO_CPHA | SPI_GIO_CPOL, 0x18 },
	};
	static const struct { uint32_t lo, hz; size_t size; unsigned status; const char *what; } bad[] = {
		{ 0x80, HZ, 1, UDI_STAT_NOT_UNDERSTOOD, "an unknown flag" },
		{ 0, HZ - 1, 1, UDI_STAT_NOT_UNDERSTOOD, "a slower clock" },
		{ HOLD | SPI_GIO_NO_CS, HZ, 1, UDI_STAT_NOT_UNDERSTOOD, "a hold of nothing" },
		{ SPI_GIO_LOOP, HZ, 1, UDI_STAT_NOT_SUPPORTED, "the loop" },
		{ SPI_GIO_WORD(33), HZ, 4, UDI_STAT_NOT_UNDERSTOOD, "words of 33 bits" },
		{ SPI_GIO_WORD(7), HZ, 4, UDI_STAT_NOT_SUPPORTED, "words of 7 bits" },
		{ SPI_GIO_WORD(32), HZ, 6, UDI_STAT_NOT_UNDERSTOOD, "one and a half words" },
		{ 0, HZ, 65536, UDI_STAT_NOT_UNDERSTOOD, "too many bytes" },
	};
	uint8_t b[4] = { 0 };
	unsigned i, st;
	unsigned long before;

	ready(4);
	for (i = 0; i < 4; i++) {
		st = xfer(modes[i].lo, HZ, b, 1);
		qt_check(st == UDI_OK && REG(SPICR) == (IDLE | modes[i].cr) && !active(), "mode %u: SPICR %03x", i, REG(SPICR));
	}
	before = qt_interrupts(NULL);
	for (i = 0; i < sizeof bad / sizeof *bad; i++) {
		st = xfer(bad[i].lo, bad[i].hz, buffer, bad[i].size);
		qt_check(st == bad[i].status, "%s: status %u", bad[i].what, st);
	}
	qt_check(mk_gio(unit, UDI_GIO_OP_READ, 0, b, 1, 1000) == UDI_STAT_NOT_SUPPORTED &&
		 mk_gio(unit, SPI_GIO_OP_LIMITS, 0, buffer, SPI_LIMITS_SIZE - 1, 1000) == UDI_STAT_NOT_UNDERSTOOD,
		 "another operation and a short buffer");
	qt_check(qt_interrupts(NULL) == before && !active(), "nothing reached the bus");

	qt_check(xfer(HOLD, HZ, NULL, 0) == UDI_OK && active(), "an empty transfer selects the chip");
	qt_check(xfer(HOLD, 2 * HZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD &&
		 xfer(HOLD | SPI_GIO_CPHA, HZ, b, 1) == UDI_STAT_NOT_UNDERSTOOD && active(),
		 "no other clock or mode while it is held");
	qt_check(xfer(0, HZ, NULL, 0) == UDI_OK && !active(), "another empty one deselects it");
	b[0] = 0x9f;
	qt_check(xfer(SPI_GIO_NO_CS, HZ, b, 4) == UDI_OK && b[1] != 0x20 && !active(), "NO_CS reaches no chip");
}

/* Registers read as if the core were stuck, slow, disturbed, or gone. */
void spi_errors(void)
{
	uint64_t start;
	unsigned st;

	ready(4);
	qt_check(chip_answers(), "the chip answers");
	qt_check(xfer(HOLD, HZ, buffer, 1) == UDI_OK && active(), "the chip is held");
	start = qt_now();
	qt_inject("spi", 0, SPISR, EMPTY, ~0u);			/* nothing arrives */
	st = xfer(HOLD, HZ, buffer, 600);
	start = (qt_now() - start) / 1000;
	qt_check(st == UDI_STAT_TIMEOUT && !active() && !REG(DGIER), "nothing arrives: status %u, the chip is let go", st);
	qt_check(start > 5000 && start < 30000, "after %u us", (unsigned)start);
	qt_inject("spi", 0, SPISR, 0, 0);
	qt_check(chip_answers(), "the next transfer works");

	/* One byte: START, the fill and its end read SPISR, then the service does. */
	qt_inject("spi", 0, SPISR, EMPTY, 9);
	qt_inject_skip(3);
	buffer[0] = 0x9f;
	start = qt_now();
	qt_check(xfer(0, HZ, buffer, 1) == UDI_OK && !qt_injections_left() && qt_now() - start < 100000,
		 "the last byte may come later than its interrupt");
	qt_inject("spi", 0, SPISR, EMPTY, 30);
	qt_inject_skip(3);
	qt_check(xfer(0, HZ, buffer, 1) == UDI_OK && !qt_injections_left() && qt_now() - start > 1000000, "even much later");

	qt_inject("spi", 0, IPISR, 0x05, 2);
	qt_check(xfer(0, HZ, buffer, 1) == UDI_STAT_HW_PROBLEM && !active(), "a mode fault ends a transfer");
	qt_inject("spi", 0, SPISR, 0x04, 1);
	qt_check(xfer(0, HZ, buffer, 1) == UDI_STAT_HW_PROBLEM && !active(), "a FIFO that is not empty after its reset, too");
	qt_inject("spi", 0, SPISR, ~0u, ~0u);
	qt_check(xfer(0, HZ, buffer, 1) == UDI_STAT_NOT_RESPONDING, "a core that is gone is noticed");
	qt_inject("spi", 0, SPISR, 0, 0);
	qt_check(chip_answers(), "and works when it is back");

	qt_unclaimed();
	qt_inject("spi", 0, IPIER, 0, 1);
	qt_check(chip_answers() && qt_unclaimed() == 1, "an interrupt of another device is not claimed");
	qt_inject("spi", 0, DGIER, ~0u, 1);
	qt_check(chip_answers() && qt_unclaimed() == 1, "nor is one when the registers read as ones");

	/* Something is left in both FIFOs. */
	POKE(DTR, 0x55);
	POKE(SPICR, 0x86);
	POKE(SPICR, 0x186);
	POKE(DTR, 0x55);
	qt_check(!(REG(SPISR) & EMPTY) && chip_answers(), "bytes of somebody else are thrown away");
	qt_hold_interrupts(true);
	qt_check(reads("flash0.img", 0x2000, 60), "without interrupts the timer finishes a transfer");
	qt_hold_interrupts(false);
}

/* What the FIFO's size does: one interrupt for each fill. */
static bool bursts(unsigned long count)
{
	unsigned long before = qt_interrupts("spi");

	return reads("flash0.img", 0x100, 508) && qt_interrupts("spi") - before == count;
}

/* No such core, and boards described wrongly. */
void spi_probe(void)
{
	static const struct { unsigned attr; const char *name; uint32_t value; const char *what; } wrong[] = {
		{ 0, "hz", HZ, "one without a clock" }, { 0, "xilinx_spi_hz", 9999, "a clock below 10 kHz" },
		{ 1, "plat_big_endian", 0, "the other byte order" }, { 2, "spi_num_cs", 0, "no chip select" },
		{ 2, "spi_num_cs", 9, "9 chip selects" }, { 3, "xilinx_spi_bits", 16, "a core with words of 16 bits" },
	};
	struct qt_device *d = &spi_probed;
	unsigned i;

	ready(1);
	qt_check(xfer(0, 0, NULL, 0) == UDI_STAT_NOT_UNDERSTOOD, "a device without a limit");
	qt_unbind("xilspi");
	POKE(SPICR, 0x19e);
	qt_inject("spi", 0, SPISR, ~0u, 1);
	qt_rescan();
	qt_check(!qt_bound("xilspi") && !qt_injections_left(), "registers that read as ones are refused");
	qt_inject("spi", 0, SPISR, 0x0c, 1);
	qt_rescan();
	qt_check(!qt_bound("xilspi") && !qt_injections_left(), "so is a FIFO both full and empty");
	for (i = 0; i < sizeof wrong / sizeof *wrong; i++) {
		struct qt_attr saved = d->attrs[wrong[i].attr];

		d->attrs[wrong[i].attr].name = wrong[i].name;
		d->attrs[wrong[i].attr].value = wrong[i].value;
		qt_rescan();
		qt_check(!qt_bound("xilspi") && !mk_gio_units(), "%s: refused", wrong[i].what);
		d->attrs[wrong[i].attr] = saved;
	}
	d->regs[0].size = 0x70;
	qt_rescan();
	qt_check(!qt_bound("xilspi"), "too few registers: refused");
	d->regs[0].size = 0x80;
	qt_check(REG(SPICR) == 0x19e, "none of them was changed");
	qt_inject("spi", 0, SSR, 0, 1);
	qt_rescan();
	qt_check(!qt_bound("xilspi") && !qt_injections_left(), "no such chip select: refused");
	qt_inject("spi", 0, SPISR, EMPTY, ~0u);
	qt_rescan();
	qt_check(!qt_bound("xilspi"), "a FIFO that never fills up: refused");
	qt_inject("spi", 0, SPISR, 0, 0);
	qt_rescan();
	ready(1);
	qt_check(chip_answers() && bursts(2), "the right one works, with FIFOs of 256 bytes");

	/* The probe reads SPISR twice, then before each byte and once more. */
	qt_inject("spi", 0, SPISR, EMPTY, 2 + 16);
	qt_inject_also("spi", 0, SPISR, FULL, 2);
	qt_rescan();
	ready(1);
	qt_check(!qt_injections_left() && bursts(32), "or of 16");
	qt_inject("spi", 0, SPISR, EMPTY, 2 + 1);
	qt_inject_also("spi", 0, SPISR, FULL, 2);
	qt_rescan();
	ready(1);
	qt_check(!qt_injections_left() && bursts(512), "or without any");
}

void spi_unbind(void)
{
	static uint8_t data[MK_GIO_SLOTS][4096];
	unsigned status, n, terminated = 0, busy = 0, ok = 0, i;
	unsigned long before, taken[12];

	ready(4);
	qt_check(xfer(HOLD, HZ, NULL, 0) == UDI_OK && active(), "the chip is held");
	qt_inject("spi", 0, SPISR, EMPTY, ~0u);
	for (n = 0; n < MK_GIO_SLOTS; n++)
		mk_gio_start(unit, (int)n, SPI_GIO_OP_XFER, settings(HOLD, HZ), data[n], 4096);
	qt_run(1500);
	for (n = 0; n < MK_GIO_SLOTS; n++)
		if (mk_gio_done(unit, (int)n, &status, NULL))
			busy += status == UDI_STAT_BUSY;
	qt_check(busy == MK_GIO_SLOTS - 9 && active(), "%u requests are too many", busy);
	qt_unbind("xilspi");
	for (n = 0; n < MK_GIO_SLOTS; n++)
		if (mk_gio_done(unit, (int)n, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			ok += status == UDI_OK;
		}
	qt_check(terminated == 9 && !ok, "unbind ends the other %u", terminated);
	qt_check(!active() && !REG(DGIER), "nobody is selected");
	qt_inject("spi", 0, SPISR, 0, 0);

	/* In the middle of a transfer of the greatest length, at many different
	 * moments: the number of interrupts taken tells them apart. */
	for (i = 0, terminated = ok = 0; i < 12; i++) {
		qt_rescan();
		if (mk_gio_units() != 4)
			break;
		choose(0);
		if (!chip_answers())
			break;
		before = qt_interrupts("spi");
		mk_gio_start(unit, 0, SPI_GIO_OP_XFER, settings(HOLD, HZ), buffer, 65535);
		for (n = 0; n < 20 * i; n++)
			qt_poll();
		taken[i] = qt_interrupts("spi") - before;
		if (i && taken[i] <= taken[i - 1])
			break;
		qt_unbind("xilspi");
		if (mk_gio_done(unit, 0, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			ok += status == UDI_OK;
		}
		if (active())
			break;
	}
	qt_check(i == 12 && terminated == 12 && !ok, "%u more cut short, %u complete", terminated, ok);
	qt_check(i == 12 && taken[0] == 0, "after 0 to %lu interrupts", taken[i < 12 ? i : 11]);
}
