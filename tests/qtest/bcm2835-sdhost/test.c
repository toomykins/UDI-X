/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_bcm2835_sdhost and udi_sdmmc against the SDHOST controller of three
 * Raspberry Pis. The GPIO block of these machines moves the card from the SDHCI
 * controller to this one when pins 48 to 53 select it, so .setup does what the
 * firmware does. All data goes through the controller's FIFO. The test compares
 * it with the image file.
 */
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "boards/raspi-sdhost.h"
#include "mk_block.h"

#define BLOCK		512u
#define COUNT		1024u		/* blocks with data at each end of the card */

/* What the driver finds in HSTS: every interrupt, so that the handler clears the
 * line, and one error. */
#define STATUS_WITH(error)	(SDH_HSTS_BUSY | SDH_HSTS_BLOCK | SDH_HSTS_SDIO | SDH_HSTS_DATA | (error))
#define NO_WORDS		0x2	/* EDM: a read is under way, the FIFO is empty */

static uint8_t want[COUNT * BLOCK], got[COUNT * BLOCK + 16];
static unsigned blocks;
static unsigned unit;			/* binding again makes a new one */

/* ---- the card -------------------------------------------------------------- */

static void prepare(unsigned size_mb)
{
	uint8_t end[COUNT * BLOCK];

	blocks = size_mb * 2048;
	qt_pattern(want, sizeof want, 1);
	if (qt_fault("changed-card"))
		want[5 * BLOCK + 7] ^= 0x10;
	qt_save_sparse("card.img", want, sizeof want, (uint64_t)blocks * BLOCK);
	if (qt_fault("changed-card"))
		want[5 * BLOCK + 7] ^= 0x10;
	qt_pattern(end, sizeof end, 2);
	qt_patch("card.img", (uint64_t)(blocks - COUNT) * BLOCK, end, sizeof end);
}
static void prepare_sdsc(void) { prepare(64); }
static void prepare_sdhc(void) { prepare(4096); }

static bool reads(unsigned lba, unsigned count, const uint8_t *data)
{
	int n;

	memset(got, 0xee, sizeof got);
	n = mk_block_read(unit, lba, count, got);
	return n == (int)count && !memcmp(got, data, count * BLOCK) && got[count * BLOCK] == 0xee;
}

static bool writes(unsigned lba, unsigned count, const uint8_t *data)
{
	memcpy(got, data, count * BLOCK);
	return mk_ramdisk_op(unit, UDI_X_BLK_OP_WRITE, lba, count, got) == (int)count;
}

static bool ready(void)
{
	struct mk_block_info info;

	if (!qt_check(qt_bound("bcmsdhost") == 1 && qt_bound("sdmmc") == 1 &&
		      QT_WAIT(mk_block_count() == unit + 1 && !mk_block_info(unit, &info), 5000),
		      "controller, card and client are bound"))
		return false;
	return qt_check(info.blocks_lo == blocks && !info.blocks_hi && info.block_size == BLOCK,
			"%u blocks of %u bytes", info.blocks_lo, info.block_size);
}

static void unbind(void)
{
	qt_unbind("bcmsdhost");
	qt_check(!(reg(SDH_VDD) & SDH_VDD_ON) && !(reg(SDH_HSTS) & 0x7f8), "the slot is off, no status is left");
}

/* ---- the cases ------------------------------------------------------------- */

static void transfers(void)
{
	static const unsigned counts[] = { 1, 2, 6, 7, 8, 9, 127, 128 };
	unsigned i, lba = 0;

	for (i = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(reads(lba, counts[i], want + lba * BLOCK), "read %u blocks at %u", counts[i], lba);
		lba += counts[i];
	}
	qt_pattern(want, sizeof want, 2);
	qt_check(reads(blocks - 1, 1, want + (COUNT - 1) * BLOCK), "read the last block");
	qt_check(mk_block_read(unit, blocks - 1, 2, got) == -3 && mk_block_read(unit, blocks, 1, got) == -3,
		 "reading past the end is refused");

	qt_pattern(want, sizeof want, 3);
	for (i = lba = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(writes(4096 + lba, counts[i], want + lba * BLOCK), "write %u blocks", counts[i]);
		lba += counts[i];
	}
	qt_check(mk_ramdisk_op(unit, UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "flush");
	qt_qemu_finish();
	qt_load("card.img", 4096 * BLOCK, got, lba * BLOCK);
	if (qt_fault("changed-write"))
		got[1000] ^= 1;
	qt_check(!memcmp(got, want, lba * BLOCK), "the image file has them");
	qt_load("card.img", 4095 * BLOCK, got, BLOCK);
	for (i = 0; i < BLOCK && !got[i]; i++)
		;
	qt_check(i == BLOCK, "the block before is untouched");
	qt_load("card.img", (uint64_t)(4096 + lba) * BLOCK, got, BLOCK);
	for (i = 0; i < BLOCK && !got[i]; i++)
		;
	qt_check(i == BLOCK, "the block after is untouched");
	qt_check(reads(4096 + 3, 61, want + 3 * BLOCK), "read them back");
}

/* The driver also looks every millisecond, so a fast end is the interrupt's. */
static void interrupts(void)
{
	unsigned long before = qt_interrupts("sdhost");
	uint64_t start = qt_now();
	unsigned us;

	qt_check(reads(4096, 8, want), "read 8 blocks");
	us = (unsigned)((qt_now() - start) / 1000);
	qt_check(qt_interrupts("sdhost") > before && us < 1000, "the FIFO's interrupt starts a read (%u us)", us);
	before = qt_interrupts("sdhost");
	start = qt_now();
	qt_check(writes(4096, 8, want), "write 8 blocks");
	us = (unsigned)((qt_now() - start) / 1000);
	qt_check(qt_interrupts("sdhost") > before && us < 1000, "the end of busy ends a write (%u us)", us);
}

/* The next reads of a register return something else, first so many times and
 * then always. No wrong data may come of it, and all must work when it is over. */
static void error(const char *what, uint32_t offset, uint32_t value, unsigned times)
{
	int n;

	qt_inject("sdhost", 0, offset, value, times);
	n = mk_block_read(unit, 4096, 8, got);
	qt_check(!qt_injections_left() && (n < 0 || (n == 8 && !memcmp(got, want, 8 * BLOCK))),
		 "%s once: no wrong data (%d)", what, n);
	qt_check(reads(4096, 8, want), "the next read works");
	qt_inject("sdhost", 0, offset, value, ~0u);
	memset(got, 0xee, sizeof got);
	n = mk_block_read(unit, 4096, 8, got);
	qt_check(n < 0 && got[0] == 0xee, "%s always: reported (%d)", what, n);
	n = mk_ramdisk_op(unit, UDI_X_BLK_OP_WRITE, 8192, 8, want);
	qt_check(n < 0, "%s always: a write is reported (%d)", what, n);
	qt_inject("sdhost", 0, offset, 0, 0);
	qt_check(reads(4096, 8, want), "the next read works");
	qt_check(writes(4096 + 16, 8, want + 16 * BLOCK) && reads(4096, 32, want), "the next write works");
}

static void unbind_now(void) { qt_unbind_start("bcmsdhost"); }

static void card(void)
{
	uint64_t start;
	int n;

	if (!ready())
		return;
	qt_check(reg(SDH_VDD) == SDH_VDD_ON, "the slot has power");
	transfers();
	interrupts();
	only_hcfg_reads();

	/* From here on the model complains more: the driver does not learn that the
	 * card took a command, and has to find out.
	 * The interrupt handler reads the status first, then the driver. */
	error("a data CRC error", SDH_HSTS, STATUS_WITH(SDH_HSTS_CRC16), 2);
	error("a command timeout", SDH_HSTS, STATUS_WITH(SDH_HSTS_CMD_TOUT), 2);
	error("a FIFO error", SDH_HSTS, STATUS_WITH(SDH_HSTS_FIFO), 2);
	error("a failed command", SDH_CMD, SDH_CMD_FAIL, 3);
	error("a command that never ends", SDH_CMD, SDH_CMD_NEW, 1000);
	error("no controller", SDH_CMD, 0xffffffff, 1000);
	error("a FIFO that never empties", SDH_EDM, NO_WORDS | 16 << SDH_EDM_COUNT_SHIFT, 1);
	error("a FIFO that never fills", SDH_EDM, NO_WORDS, 150);

	/* The data of this read never comes. udi_sdmmc lets it time out first. */
	qt_inject("sdhost", 0, SDH_EDM, NO_WORDS, ~0u);
	qt_after(20000, unbind_now);
	start = qt_now();
	n = mk_block_read(unit, 0, 128, got);
	qt_check(n < 0, "unbinding ends a read that is under way (%d, %u ms)", n,
		 (unsigned)((qt_now() - start) / 1000000));
	qt_check(QT_WAIT(qt_unbound(), 10000) && !qt_bound("bcmsdhost") && !qt_bound("sdmmc"),
		 "controller and card are unbound");
	qt_inject("sdhost", 0, SDH_EDM, 0, 0);
	qt_run(10000);

	/* The controller must be usable by the next driver. */
	qt_rescan();
	unit++;
	if (ready())
		qt_check(reads(4096, 128, want), "bound again, 128 blocks are read");
	unbind();
}

static void polled(void)
{
	if (!ready())
		return;
	qt_check(qt_interrupts(NULL) == 0, "there is no interrupt");
	transfers();
	unbind();
	only_hcfg_reads();
}

/* The pins still belong to the SDHCI controller, and so does the card. */
static void empty(void)
{
	struct mk_block_info info;

	qt_check(qt_bound("bcmsdhost") == 1, "the controller is bound");
	qt_check(!QT_WAIT(mk_block_count() && !mk_block_info(0, &info), 5000), "an empty slot has no disk");
	qt_check(mk_block_read(unit, 0, 1, got) < 0, "a read fails");
	unbind();
	only_hcfg_reads();
}

/* ---- the table ------------------------------------------------------------- */

static const struct qt_device bcm2835_sdhost = {
	SDHOST(BCM2835_PERIPHERALS), SDHOST_CLOCK(250000000), .irqs = { QT_LINE(0) },
};
/* The driver assumes a clock if it is given none. */
static const struct qt_device sdhost_no_clock = { SDHOST(BCM2836_PERIPHERALS), .irqs = { QT_LINE(0) } };
static const struct qt_device sdhost_polled = { SDHOST(BCM2836_PERIPHERALS), SDHOST_CLOCK(250000000) };
static const struct qt_board raspi0 = { SDHOST_BOARD("raspi0", "arm"), .setup = route_card };
static const struct qt_board raspi3b = { SDHOST_BOARD("raspi3b", "aarch64"), .setup = route_card };
static const struct qt_board raspi2b_unrouted = { SDHOST_BOARD("raspi2b", "arm") };

#define CASE(title, on, device, size, function) \
	{ .name = title, .board = &(on), .devices = QT_DEVICES(&(device)), .prepare = prepare_##size, \
	  .run = function, .guest_errors = HCFG_READS, .max_step_us = 10000, \
	  .args = QT_LIST("-drive", "if=sd,format=raw,file={dir}/card.img") }
const struct qt_case qt_cases[] = {
	CASE("raspi2b", raspi2b, bcm2836_sdhost, sdsc, card),
	CASE("raspi0", raspi0, bcm2835_sdhost, sdhc, card),
	CASE("raspi3b", raspi3b, sdhost_no_clock, sdhc, card),
	CASE("polled", raspi2b, sdhost_polled, sdhc, polled),
	CASE("empty", raspi2b_unrouted, bcm2836_sdhost, sdsc, empty),
	{0}
};
