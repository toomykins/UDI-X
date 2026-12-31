/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_spinor on the flash chips of the Zynq and Versal boards, behind
 * udi_zynq_qspi. Each chip has an image of its own. */
#include <stdlib.h>
#include <string.h>
#include "qtest.h"
#include "mk_block.h"

#define SETUP	NULL
#include "../zynq-spi/boards.h"

#define KIB		1024u
#define OP_WRITE	2		/* UDI_X_BLK_OP_WRITE */

static uint8_t *want[4];		/* what the images shall hold */
static unsigned n_chips;
static uint32_t size;			/* of each */
static const char *const files[] = { "cs0.img", "cs1.img", "cs2.img", "cs3.img" };

/* 128 KiB of content at each end, with ones in between. */
static void prepare(void)
{
	const struct qt_device *d = qt_case->devices[0];
	unsigned i;

	/* Each byte takes two register accesses here. Two chips are enough. */
	if (d == &spi7000_0)
		spi7000_0.attrs[1].value = 2;
	size = (d == &ospi ? 128 : d == &gqspi ? 64 : d == &spi_mp_0 ? 1 : 16) * MIB;
	n_chips = d->attrs[1].value;
	for (i = 0; i < n_chips; i++) {
		if ((want[i] = malloc(size)) == NULL)
			qt_fatal("out of memory");
		memset(want[i], 0xff, size);
		qt_pattern(want[i], 128 * KIB, 2 * i + 1);
		qt_pattern(want[i] + size - 128 * KIB, 128 * KIB, 2 * i + 2);
		if (qt_fault("changed-image"))
			want[i][size - 7001] ^= 4;
		qt_save(files[i], want[i], size);
		if (qt_fault("changed-image"))
			want[i][size - 7001] ^= 4;
	}
}

/* The longest read that does not take ages */
static uint32_t most(void)
{
	return (qt_case->devices[0] == &spi7000_0 ? 16 : 64) * KIB;
}

static bool reads(unsigned unit, unsigned chip, uint32_t at, uint32_t n)
{
	static uint8_t got[64 * KIB];

	memset(got, 0x5a, n);
	return mk_block_read(unit, at / 512, n / 512, got) == (int)(n / 512) && !memcmp(got, want[chip] + at, n);
}

static bool writes(unsigned unit, uint32_t at, uint32_t n)
{
	qt_pattern(want[unit] + at, n, at + unit);
	return mk_ramdisk_op(unit, OP_WRITE, at / 512, n / 512, want[unit] + at) == (int)(n / 512);
}

static void other_moment(void)
{
	qt_unbind_start("zynqspi");
}

static void run(void)
{
	struct mk_block_info info;
	unsigned i, k;

	if (mk_block_count() != n_chips)
		qt_fatal("%u of %u chips are bound", mk_block_count(), n_chips);
	for (i = 0; i < n_chips; i++) {
		uint8_t *image = malloc(size);

		if (!image)
			qt_fatal("out of memory");
		qt_check(!mk_block_info(i, &info) && info.blocks_lo == size / 512 && !info.blocks_hi && !(info.flags & 1),
			 "chip %u: a disk of %u MiB", i, size / MIB);
		qt_check(reads(i, i, 0, most()) && reads(i, i, 512, 512) && reads(i, i, size - most(), most()),
			 "it reads");
		qt_check(writes(i, size - 5 * 4 * KIB + 1024, 512) && writes(i, size - 9 * 4 * KIB - 2560, 5 * KIB),
			 "it writes 512 bytes and 5 KiB");
		qt_check(reads(i, i, size - 48 * KIB, 16 * KIB) && reads(i, i, size - 32 * KIB, 16 * KIB), "they read back");
		qt_qemu_finish();
		qt_load(files[i], 0, image, size);
		qt_check(!memcmp(image, want[i], size), "the image has them, and nothing else changed");
		free(image);
	}
	if (qt_case->devices[0] != &qspi7000)	/* its window reads need no interrupt */
		qt_check(qt_interrupts(NULL) >= 40, "%lu interrupts", qt_interrupts(NULL));
	qt_after(1, other_moment);
	k = reads(0, 0, 0, most());
	qt_check(QT_WAIT(qt_unbound(), 1000), "unbind around a read, which was %s", k ? "complete" : "cut short");
	qt_rescan();
	qt_check(mk_block_count() == 2 * n_chips && reads(n_chips, 0, 0, most()) &&
		 reads(2 * n_chips - 1, n_chips - 1, size - most(), most()), "bound again it reads");
	for (i = 0; i < n_chips; i++)
		free(want[i]);
	if (qt_case->guest_errors)
		only_says(SAYS_DMA, NULL, NULL);
}

#define CASE(title, b, device, ...) { .name = title, .board = &b, .devices = QT_DEVICES(&device), \
	.prepare = prepare, .run = run, .args = QT_LIST(__VA_ARGS__) }

const struct qt_case qt_cases[] = {
	CASE("zynq-spi0", zynq, spi7000_0, MTD(0, 0), MTD(1, 1)),
	CASE("zynq-qspi", zynq_a64, qspi7000, ON_QSPI),
	CASE("zynq-qspi-dt", zynq, qspi7000_dt, ON_QSPI),
	CASE("zcu102-spi0", zcu102, spi_mp_0, MTD(0, 0)),
	CASE("zcu102-gqspi", zcu102, gqspi, ON_GQSPI),
	{ .name = "versal-ospi", .board = &versal, .devices = QT_DEVICES(&ospi), .prepare = prepare, .run = run,
	  .args = QT_LIST(ON_OSPI), .guest_errors = "QEMU 8.2 does not let the DMA engine read the window" },
	{0}
};
