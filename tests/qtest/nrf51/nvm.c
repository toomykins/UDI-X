/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_nrf51_nvmc. QEMU gets the content of the flash from a file, and the test
 * reads the flash past the driver. */
#include <string.h>
#include <udi.h>
#include "../udi_nrf51_nvmc/nvm_gio.h"
#include "nrf51.h"
#include "mk_gio.h"

#define READY	0x400
#define CONFIG	0x504
#define SIZE	0x40000u
#define PAGE	NVM_GIO_PAGE

static uint8_t want[SIZE], data[SIZE];

void nvm_image(void)
{
	qt_pattern(want, SIZE, 0x51);
	qt_save("flash.bin", want, SIZE);
}

static unsigned request(unsigned op, unsigned area, uint32_t at, void *buf, unsigned size)
{
	return mk_gio(0, op, (uint64_t)area << 32 | at, buf, size, 2000);
}
static unsigned get(unsigned area, uint32_t at, unsigned size)
{
	memset(data, 0x77, sizeof data);
	return request(UDI_GIO_OP_READ, area, at, data, size);
}
static unsigned put(unsigned area, uint32_t at, const void *from, unsigned size)
{
	memcpy(data, from, size);
	return request(UDI_GIO_OP_WRITE, area, at, data, size);
}
static unsigned erase(uint32_t at) { return request(NVM_GIO_OP_ERASE, NVM_GIO_CODE, at, NULL, 0); }

/* The pages from first on hold what they should, and nothing may be changed. */
static bool flash_is(unsigned first, unsigned pages)
{
	uint32_t i, v;

	for (i = first * PAGE; i < (first + pages) * PAGE; i += 4) {
		v = (uint32_t)qt_read(NRF51_FLASH + i, 4, QT_LITTLE);
		if (memcmp(&v, want + i, 4)) {
			qt_log("0x%08x at 0x%05x is wrong", v, i);
			return false;
		}
	}
	return REG(CONFIG) == 0;
}

/* How often the driver has written to the flash */
static unsigned writes;
static void watch(uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	(void)offset, (void)bytes, (void)width;
	writes += write;
}
const struct qt_device nvm_watched = {
	.name = "flash", .compatible = { "nordic,nrf51-flash-controller" },
	.regs = {
		{ .base = NRF51_NVMC, .size = 0x1000, .widths = 4 }, { .base = NRF51_FICR, .size = 0x100, .widths = 4 },
		{ .base = NRF51_UICR, .size = 0x100, .widths = 4 },
		{ .base = NRF51_FLASH, .size = SIZE, .widths = 4, .extra = watch },
	},
};

static bool bound(void)
{
	return qt_check(qt_bound("nrf51nvmc") == 1 && mk_gio_units() == 1, "driver and client are bound");
}

#define ROUNDS	100
#define FIRST	200		/* page that the test uses, */
#define PAGES	4		/* and how many */

void nvm_run(void)
{
	static uint8_t random[ROUNDS][8];
	unsigned i, k, good, at, size;
	uint32_t v;

	if (!bound())
		return;
	qt_check(mk_gio_size(0) == SIZE && !REG(CONFIG), "the flash has %lu bytes", mk_gio_size(0));
	if (qt_fault("changed-flash")) {
		POKE(CONFIG, 1);
		v = (uint32_t)qt_read(NRF51_FLASH + 0x12344, 4, QT_LITTLE);
		qt_write(NRF51_FLASH + 0x12344, 4, QT_LITTLE, v & (v - 1));
		POKE(CONFIG, 0);
	}
	qt_check(get(NVM_GIO_CODE, 0, SIZE) == UDI_OK && !memcmp(data, want, SIZE), "all of it is read");
	qt_check(get(NVM_GIO_CODE, SIZE - 4, 4) == UDI_OK && !memcmp(data, want + SIZE - 4, 4) && data[4] == 0x77,
		 "so is its last word alone");
	qt_check(get(NVM_GIO_FICR, 0, 256) == UDI_OK && data[0x11] == 0x04 && data[0x15] == 0x01 && !data[0x14] &&
		 data[0xa4] == 0xff, "the factory's configuration");
	qt_check(get(NVM_GIO_UICR, 0, 256) == UDI_OK && data[0] == 0xff && data[255] == 0xff, "and the user's");

	/* Not erased yet */
	memcpy(data, want + FIRST * PAGE, 256);
	data[200] = (uint8_t)~data[200];
	qt_check(request(UDI_GIO_OP_WRITE, NVM_GIO_CODE, FIRST * PAGE, data, 256) == UDI_STAT_DATA_ERROR && flash_is(FIRST, 1),
		 "a write that needs an erase changes nothing");
	for (i = good = 0; i < PAGES; i++) {
		good += erase((FIRST + i) * PAGE) == UDI_OK;
		memset(want + (FIRST + i) * PAGE, 0xff, PAGE);
	}
	qt_check(good == PAGES && flash_is(FIRST - 1, PAGES + 2), "%u pages are erased, and not their neighbours", good);

	qt_pattern(random, sizeof random, 0x4e56);
	for (i = good = 0; i < ROUNDS; i++) {
		at = FIRST * PAGE + (random[i][0] | random[i][1] << 8) % (PAGES * PAGE) / 4 * 4;
		size = 4 + random[i][2] * 4;
		if (size > (FIRST + PAGES) * PAGE - at)
			size = (FIRST + PAGES) * PAGE - at;
		/* Only take ones away. In erased places that is any data. */
		qt_pattern(data, size, 0x600 + i);
		for (k = 0; k < size; k++)
			want[at + k] &= data[k];
		good += put(NVM_GIO_CODE, at, want + at, size) == UDI_OK && flash_is(FIRST - 1, PAGES + 2);
	}
	qt_check(good == ROUNDS, "%u of %u random writes, some over others", good, ROUNDS);
	qt_check(get(NVM_GIO_CODE, (FIRST - 1) * PAGE, (PAGES + 2) * PAGE) == UDI_OK &&
		 !memcmp(data, want + (FIRST - 1) * PAGE, (PAGES + 2) * PAGE), "they read back");
	/* The chip allows few writes to a word between two erases. */
	at = (FIRST + 1) * PAGE;
	good = erase(at) == UDI_OK;
	memset(want + at, 0xff, PAGE);
	memset(want + at + 0x40, 0x35, 8);
	writes = 0;
	good += put(NVM_GIO_CODE, at, want + at, PAGE) == UDI_OK && writes == 2;
	good += put(NVM_GIO_CODE, at, want + at, PAGE) == UDI_OK && writes == 2;
	qt_check(good == 3 && flash_is(FIRST - 1, PAGES + 2), "only words that differ are written, %u here", writes);
	good = erase(0) == UDI_OK && erase(SIZE - PAGE) == UDI_OK;
	memset(want, 0xff, PAGE);
	memset(want + SIZE - PAGE, 0xff, PAGE);
	good += put(NVM_GIO_CODE, SIZE - PAGE, want + 0x8000, PAGE) == UDI_OK;
	memcpy(want + SIZE - PAGE, want + 0x8000, PAGE);
	qt_check(good == 2 && flash_is(0, SIZE / PAGE), "the first and the last page, and all others are as they were");

	qt_check(put(NVM_GIO_UICR, NVM_GIO_CUSTOMER, "customer's words", 16) == UDI_OK &&
		 qt_read(NRF51_UICR + 0x80, 4, QT_LITTLE) == 0x74737563 && qt_read(NRF51_UICR + 0x90, 4, QT_LITTLE) == 0xffffffff &&
		 qt_read(NRF51_UICR + 0x7c, 4, QT_LITTLE) == 0xffffffff, "the customer's part of the configuration is written");
	qt_unbind("nrf51nvmc");
	qt_check(flash_is(0, SIZE / PAGE), "unbinding changes nothing");
}

void nvm_errors(void)
{
	static const struct { unsigned op, area; uint32_t at; unsigned size; unsigned status; } bad[] = {
		{ UDI_GIO_OP_READ, 0, 2, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 6, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, SIZE, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, SIZE - 4, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 0xfffffffc, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 1, 256, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 3, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 0, SIZE - 4, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1, 0xfc, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1, 4, 4, UDI_STAT_NOT_SUPPORTED },		/* locks the chip */
		{ UDI_GIO_OP_WRITE, 2, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ NVM_GIO_OP_ERASE, 0, 512, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ NVM_GIO_OP_ERASE, 0, SIZE, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ NVM_GIO_OP_ERASE, 0, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ NVM_GIO_OP_ERASE, 1, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 1, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
	};
	static uint8_t blocks[MK_GIO_SLOTS][PAGE];
	const uint32_t at = FIRST * PAGE;
	unsigned i, n, status, terminated = 0, busy = 0, written;
	uint64_t began;

	if (!bound())
		return;
	memset(data, 0, sizeof data);
	for (i = n = 0; i < sizeof bad / sizeof *bad; i++)
		n += request(bad[i].op, bad[i].area, bad[i].at, data, bad[i].size) == bad[i].status;
	qt_check(n == i && flash_is(0, SIZE / PAGE), "%u of %u impossible requests are refused and change nothing", n, i);

	/* The chip needs 22 ms. The driver looks every 10 us at first, 50 times,
	 * and then as often after each ms. */
	qt_inject("flash", 0, READY, 0, 50 * 15);
	began = qt_now();
	n = erase(at) == UDI_OK && !qt_injections_left();
	began = qt_now() - began;
	memset(want + at, 0xff, PAGE);
	qt_check(n && flash_is(FIRST, 1) && began > 20000000, "an erase that takes %u ms", (unsigned)(began / 1000000));
	qt_inject("flash", 0, READY, 0, ~0u);
	began = qt_now();
	n = erase(at) == UDI_STAT_TIMEOUT;
	began = qt_now() - began;
	qt_check(n && !REG(CONFIG) && began > 100000000 && began < 200000000, "one without an end: %u ms",
		 (unsigned)(began / 1000000));
	qt_inject("flash", 0, READY, 0, 0);

	qt_inject("flash", 0, CONFIG, 0xffffffff, 1);
	n = put(NVM_GIO_CODE, at, "word", 4) == UDI_STAT_HW_PROBLEM && flash_is(FIRST, 1);
	qt_inject("flash", 0, CONFIG, 0xffffffff, 1);
	n += erase(at + PAGE) == UDI_STAT_HW_PROBLEM && flash_is(FIRST, 2);
	qt_check(n == 2, "nothing is done when the controller does not answer");
	/* Protected pages keep what they have. The driver reads twice for a
	 * write: before, and to compare. */
	qt_inject("flash", 3, at + 8, 0xffffffff, 1);
	qt_inject_skip(2);
	n = put(NVM_GIO_CODE, at, "a dozen byte", 12) == UDI_STAT_HW_PROBLEM && !qt_injections_left() && !REG(CONFIG);
	memcpy(want + at, "a dozen byte", 12);
	qt_inject("flash", 3, at + PAGE + 0x3fc, 0xfffffffe, 1);
	n += erase(at + PAGE) == UDI_STAT_HW_PROBLEM && !qt_injections_left() && !REG(CONFIG);
	memset(want + at + PAGE, 0xff, PAGE);
	qt_check(n == 2 && flash_is(FIRST, 2), "a write or an erase without effect is noticed");
	n = put(NVM_GIO_CODE, at + 12, "s and some more.", 16) == UDI_OK;
	memcpy(want + at + 12, "s and some more.", 16);
	qt_check(n && flash_is(FIRST, 1), "after all that it works");

	/* Twelve writes to one page after the other. The controller is slow, and
	 * the client goes during the first. */
	for (i = 0; i < MK_GIO_SLOTS; i++) {
		erase((FIRST + i) * PAGE);
		qt_pattern(blocks[i], PAGE, 0x900 + i);
	}
	qt_inject("flash", 0, READY, 0, 50 * 10);
	qt_inject_skip(5);
	for (i = 0; i < MK_GIO_SLOTS; i++)
		mk_gio_start(0, (int)i, UDI_GIO_OP_WRITE, (FIRST + i) * PAGE, blocks[i], PAGE);
	qt_run(5000);
	qt_unbind_start("nrf51nvmc");
	qt_run(1000);
	n = !qt_unbound();
	qt_check(QT_WAIT(qt_unbound(), 100) && n, "unbinding waits for the piece that is being written");
	for (i = 0; i < MK_GIO_SLOTS; i++)
		if (mk_gio_done(0, (int)i, &status, NULL)) {
			terminated += status == UDI_STAT_TERMINATED;
			busy += status == UDI_STAT_BUSY;
		}
	for (written = 0; written < PAGE && qt_read(at + written, 1, QT_LITTLE) == blocks[0][written]; written += 64)
		;
	qt_check(terminated == 9 && busy == 3 && written >= 64 && written < PAGE && !REG(CONFIG),
		 "%u requests came back as terminated, %u as busy. %u bytes were written", terminated, busy, written);
	for (i = written, n = 0; i < MK_GIO_SLOTS * PAGE; i += 4)
		n += qt_read(at + i, 4, QT_LITTLE) != 0xffffffff;
	qt_check(!n, "and nothing after them");
}

/* No flash, a small one, and one with the factory's configuration missing */
#define SETS(ficr, flash) { { .base = NRF51_NVMC, .size = 0x1000, .widths = 4 }, { .base = NRF51_FICR, .size = ficr, .widths = 4 }, \
	{ .base = NRF51_UICR, .size = 0x100, .widths = 4 }, { .base = NRF51_FLASH, .size = flash, .widths = 4 } }
#define FLASH(id, ficr, flash) { .name = id, .compatible = { "nordic,nrf51-flash-controller" }, .regs = SETS(ficr, flash) }
const struct qt_device nvm_bare = FLASH("bare", 0x100, 0), nvm_half = FLASH("half", 0x100, 0x20000),
	nvm_short = FLASH("short", 0x40, 0x40000);

static bool absent(void)
{
	qt_rescan();
	qt_run(5000);
	return !qt_bound("nrf51nvmc") && !mk_gio_units();
}

void nvm_choice(void)
{
	qt_check(!qt_bound("nrf51nvmc") && !mk_gio_units(), "none of three wrong descriptions is bound");
	qt_inject("half", 1, 0x14, 128, 1);
	qt_rescan();
	if (bound())
		qt_check(mk_gio_size(0) == 0x20000 && get(NVM_GIO_CODE, 0x20000, 4) == UDI_STAT_NOT_UNDERSTOOD,
			 "a chip with 128 KiB has %lu bytes", mk_gio_size(0));
	qt_unbind("nrf51nvmc");
	qt_inject("half", 1, 0x14, 0, 1);
	qt_check(absent(), "not bound: no pages");
	qt_inject("half", 1, 0x14, 0xffffffff, 1);
	qt_check(absent(), "not bound: too many");
	qt_inject("half", 1, 0x14, 128, 1);
	qt_inject_also("half", 1, 0x10, 2048, 1);
	qt_check(absent(), "not bound: pages of another size");
	qt_inject("half", 1, 0x14, 128, 1);
	qt_inject_also("half", 0, READY, 0xffffffff, 1);
	qt_check(absent(), "not bound: no controller");
}
