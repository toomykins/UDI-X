/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * udi_sdhci and udi_sdmmc against the SD controllers that QEMU has on Arm and
 * RISC-V boards. The test compares all data with the image file. Addresses and
 * interrupts are those of the boards' device trees.
 */
#include <stdio.h>
#include <string.h>
#include <udi.h>
#define UDI_X_BLK_VERSION 0x091
#include <udi_x_blk.h>
#include "qtest.h"
#include "mk_block.h"

#define BLOCK	512u
#define COUNT	1024u			/* blocks with data at each end of the card */
#define MB	(1ull << 20)

/* offsets in a slot's registers */
#define CLOCK	0x2c
#define VEND_SPEC 0xc0			/* of a uSDHC: bit 8 keeps the clock on between commands */
#define STATUS	0x30			/* normal and error interrupt status */
#define DATA_CRC 0x0020803bu		/* in it: a complete transfer with a data CRC error */
#define COMMAND_DONE 0x00000001u	/* in it: only the command is complete */
#define NO_ANSWER 0x00010000u		/* and no response to a command */
#define PRESENT	0x24
#define SENDING	0x01ff0002u		/* in it: a card is there and still sends */

enum clock { V2, V3, USDHC };		/* the layout of the clock divider */

struct slot {
	struct qt_device dev;		/* first: qt_case->devices points here */
	uint32_t base_hz;		/* what the divider divides */
	enum clock clock;
	uint32_t srs;			/* the standard registers in register set 0 */
	bool fixed;			/* the driver does not look for a card change */
	bool late;			/* its Transfer Complete after a busy command can come late */
};

/* Offset, length and access sizes are those of the model. A uSDHC only takes
 * 32-bit accesses, which the model does not enforce. */
#define SLOT(n, address, length, width, hz, ...) \
	.dev = { .name = n, .compatible = { __VA_ARGS__ }, .regs = { { .base = address, .size = length, .widths = width } }, \
		 .irqs = { IRQ }, .attrs = { QT_U32("plat_clock_frequency", hz) } }, .base_hz = hz

#define IRQ QT_LINE(0)
static const struct slot raspi2b_sd = {
	SLOT("sdhci", 0x3f300000, 0x100, 4, 250000000, "brcm,bcm2835-sdhci"), .clock = V3, .fixed = true,
};
static const struct slot exynos_sd = {
	SLOT("sdhci", 0x12510000, 0x100, 0, 48000000, "samsung,exynos4210-sdhci"), .clock = V2, .late = true,
};
static const struct slot ast2500_sd = {
	SLOT("sdhci", 0x1e740100, 0x100, 0, 100000000, "aspeed,ast2500-sdhci"), .clock = V2,
};
static const struct slot ast2400_sd = {
	SLOT("sdhci", 0x1e740200, 0x100, 0, 48000000, "aspeed,ast2400-sdhci"), .clock = V2,
};
#undef IRQ
#define IRQ QT_LINE(25)
static const struct slot imx6q_sd = {
	SLOT("usdhc4", 0x0219c000, 0x100, 4, 198000000, "fsl,imx6q-usdhc"), .clock = USDHC, .late = true,
};
#undef IRQ
#define IRQ QT_LINE(22)
static const struct slot imx6ul_sd = {
	SLOT("usdhc1", 0x02190000, 0x100, 4, 198000000, "fsl,imx6ul-usdhc", "fsl,imx6sx-usdhc"), .clock = USDHC, .late = true,
};
static const struct slot imx7d_sd = {
	SLOT("usdhc1", 0x30b40000, 0x100, 4, 196363636, "fsl,imx7d-usdhc", "fsl,imx6sl-usdhc"), .clock = USDHC, .late = true,
};
#undef IRQ
#define IRQ QT_LINE(26)
static const struct slot npcm750_sd = {
	SLOT("mmc", 0xf0842000, 0x200, 0, 100000000, "nuvoton,npcm750-sdhci"), .clock = V3,
};
#undef IRQ
#define IRQ QT_LINE(43)
static const struct slot ast2600_sd0 = {
	SLOT("sdhci0", 0x1e740100, 0x100, 0, 200000000, "aspeed,ast2600-sdhci", "sdhci"), .clock = V3,
};
static const struct slot ast2600_sd1 = {
	SLOT("sdhci1", 0x1e740200, 0x100, 0, 200000000, "aspeed,ast2600-sdhci", "sdhci"), .clock = V3,
};
#undef IRQ
#define IRQ QT_LINE(15)
static const struct slot ast2600_emmc = {
	SLOT("emmc", 0x1e750100, 0x100, 0, 200000000, "aspeed,ast2600-sdhci"), .clock = V3,
};
/* The model's capabilities tell the 52 MHz, so the clock here is not used. */
static const struct slot mpfs_sd = {
	.dev = { .name = "sd4hc", .compatible = { "microchip,mpfs-sd4hc", "cdns,sd4hc" },
		 .regs = { { .base = 0x20008000, .size = 0x1000 } }, .irqs = { QT_LINE(88) } },
	.base_hz = 52000000, .clock = V2, .srs = 0x200,
};
#define HRS06	0x20008018		/* the card mode of the SD4HC's PHY */

static uint8_t want[COUNT * BLOCK], got[COUNT * BLOCK + 16];
static unsigned blocks;

static const struct slot *slot(void)
{
	return (const struct slot *)qt_case->devices[0];
}

static void make(const char *name, unsigned size_mb, unsigned seed)
{
	static uint8_t data[COUNT * BLOCK];

	qt_pattern(data, sizeof data, seed);
	if (qt_fault("changed-card"))
		data[5 * BLOCK + 7] ^= 0x10;
	qt_save_sparse(name, data, sizeof data, size_mb * MB);
	qt_pattern(data, sizeof data, seed + 1);
	qt_patch(name, size_mb * MB - sizeof data, data, sizeof data);
}
/* A card of each addressing mode, which only matters to udi_sdmmc. */
static void prepare(void)
{
	unsigned size_mb = strstr("sabrelite npcm750 ast2500", qt_case->name) ? 4096 : 64;

	blocks = size_mb * 2048;
	make("card.img", size_mb, 1);
	make("other.img", 32, qt_fault("same-card") ? 1 : 11);
}
static void prepare_three(void)
{
	prepare();
	make("card1.img", 128, 21);
	make("card2.img", 256, 31);
}

static bool reads_unit(unsigned unit, unsigned lba, unsigned count, const uint8_t *data)
{
	int n;

	memset(got, 0xee, sizeof got);
	n = mk_block_read(unit, lba, count, got);
	return n == (int)count && !memcmp(got, data, count * BLOCK) && got[count * BLOCK] == 0xee;
}
static bool reads(unsigned lba, unsigned count, const uint8_t *data)
{
	return reads_unit(0, lba, count, data);
}
static bool writes(unsigned lba, unsigned count, const uint8_t *data)
{
	memcpy(got, data, count * BLOCK);
	return mk_ramdisk_op(0, UDI_X_BLK_OP_WRITE, lba, count, got) == (int)count;
}

/* The clock that the divider in the register makes of the base clock. The
 * models accept any. */
static uint32_t card_clock(const struct slot *s)
{
	uint64_t at = s->dev.regs[0].base + s->srs + CLOCK;
	uint32_t v = (uint32_t)qt_read(at, 4, QT_LITTLE), n = v >> 8 & 0xff;

	if ((v & 5) != 5)
		return 0;
	if (s->clock == USDHC)
		return n & (n - 1) || !(qt_read(at - CLOCK + VEND_SPEC, 4, QT_LITTLE) & 0x100) ? 0 : s->base_hz / (n ? 2 * n : 1) / ((v >> 4 & 15) + 1);
	if (s->clock == V3)
		n |= (v & 0xc0) << 2;
	else if (n & (n - 1))
		return 0;
	return s->base_hz / (n ? 2 * n : 1);
}

/* The slowest clock of a card until it is ready is the one that it is identified
 * with. That of the first slot is watched. */
static uint32_t slowest;
static bool watching;

static void watch(void)
{
	uint32_t hz = card_clock(slot());

	if (hz && hz < slowest)
		slowest = hz;
	/* The driver lets the clock run for more than 1 ms before the first command. */
	if (watching)
		qt_after(500, watch);
}
static void watch_start(void)
{
	slowest = ~0u;
	watching = true;
	watch();
}
static bool identified(void)
{
	watching = false;
	return qt_check(slowest >= 100000 && slowest <= 400000, "the card is identified at %u Hz", slowest);
}

static bool ready(unsigned units)
{
	struct mk_block_info info;

	return qt_check(qt_bound("sdhci") == units && qt_bound("sdmmc") == units &&
			QT_WAIT(mk_block_count() == units && !mk_block_info(units - 1, &info), 5000),
			"%u controllers, cards and clients are bound", units) && identified();
}

/* What no controller can do: complete a command without telling. */
static void hide(bool on)
{
	qt_inject(slot()->dev.name, 0, slot()->srs + STATUS, 0, on ? ~0u : 0);
	qt_hold_interrupts(on);
}
static void show(void)
{
	hide(false);
}
static void crc_error(void)
{
	qt_inject(slot()->dev.name, 0, slot()->srs + STATUS, DATA_CRC & ~COMMAND_DONE, ~0u);
}
static void still_sending(void)
{
	/* The driver looks twice: after the command and after the transfer. */
	qt_inject(slot()->dev.name, 0, slot()->srs + PRESENT, SENDING, 2);
}
static void unbind_now(void)
{
	qt_unbind_start("sdhci");
}
static void eject_now(void)
{
	qt_qmp("{\"execute\": \"eject\", \"arguments\": {\"device\": \"sd0\", \"force\": true}}");
}

static void data_path(void)
{
	static const unsigned counts[] = { 1, 2, 7, 8, 9, 127, 128 };
	const struct slot *s = slot();
	struct mk_block_info info;
	unsigned long interrupts;
	unsigned i, lba = 0;
	uint64_t start;

	mk_block_info(0, &info);
	qt_check(info.blocks_lo == blocks && !info.blocks_hi && info.block_size == BLOCK, "%u blocks of %u bytes",
		 info.blocks_lo, info.block_size);
	i = card_clock(s);
	qt_check(i > 12000000 && i <= 50000000, "the card clock is %u Hz", i);

	qt_pattern(want, sizeof want, 1);
	for (i = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(reads(lba, counts[i], want + lba * BLOCK), "read %u blocks at %u", counts[i], lba);
		lba += counts[i];
	}
	/* The driver also polls every 10 ms. */
	interrupts = qt_interrupts(s->dev.name);
	start = qt_now();
	qt_check(reads(0, 8, want) && qt_interrupts(s->dev.name) > interrupts && qt_now() - start < 5000000,
		 "interrupts end the wait for a read (%u us)", (unsigned)((qt_now() - start) / 1000));
	qt_pattern(want, sizeof want, 2);
	qt_check(reads(blocks - 1, 1, want + (COUNT - 1) * BLOCK), "read the last block");
	qt_check(mk_block_read(0, blocks - 1, 2, got) == -3 && mk_block_read(0, blocks, 1, got) == -3,
		 "reading past the end is refused");

	qt_pattern(want, sizeof want, 3);
	for (i = lba = 0; i < sizeof counts / sizeof *counts; i++) {
		qt_check(writes(4096 + lba, counts[i], want + lba * BLOCK), "write %u blocks", counts[i]);
		lba += counts[i];
	}
	qt_check(mk_ramdisk_op(0, UDI_X_BLK_OP_FLUSH, 0, 0, NULL) == 0, "flush");
	qt_qemu_finish();
	qt_load("card.img", 4096 * BLOCK, got, lba * BLOCK);
	if (qt_fault("changed-write"))
		got[1000] ^= 1;
	qt_check(!memcmp(got, want, lba * BLOCK), "the image file has them");
	qt_load("card.img", 4095 * BLOCK, got, BLOCK);
	for (i = 0; i < BLOCK && !got[i]; i++)
		;
	qt_check(i == BLOCK, "the block before is untouched");
	qt_load("card.img", (4096 + lba) * BLOCK, got, BLOCK);
	for (i = 0; i < BLOCK && !got[i]; i++)
		;
	qt_check(i == BLOCK, "and the block after");
	qt_check(reads(4096 + 3, 61, want + 3 * BLOCK), "read them back");
}

/* An error that only the driver sees leaves the card in another state than the
 * driver expects, and QEMU logs the command that shows it. qt_case->guest_errors
 * would allow any message: allow no other, and none before the errors. */
#define WRONG_STATE "the driver learns the state of the card after an injected error from a refused command"

static unsigned complaints(bool any)
{
	char line[256];
	unsigned n = 0;
	FILE *f = fopen(qt_path("guest-errors.log"), "r");

	if (!f)
		return ~0u;
	while (fgets(line, sizeof line, f))
		/* Aspeed's timers log this before the test starts. */
		if (!strstr(line, "Timer does not support pulse mode") && (any || !strstr(line, " in a wrong state: ")))
			n++;
	fclose(f);
	return n;
}

static bool stored(unsigned lba, unsigned count, const uint8_t *data)
{
	qt_qemu_finish();
	qt_load("card.img", lba * BLOCK, got, count * BLOCK);
	return !memcmp(got, data, count * BLOCK);
}

static void write_errors(void)
{
	const struct slot *s = slot();
	int n;

	qt_inject(s->dev.name, 0, s->srs + STATUS, DATA_CRC, 1);
	n = writes(5000, 8, want + 8 * BLOCK);
	qt_check(!qt_injections_left() && (!n || stored(5000, 8, want + 8 * BLOCK)),
		 "after a CRC error a write is %s", n ? "repeated" : "reported");
	qt_inject(s->dev.name, 0, s->srs + STATUS, DATA_CRC | NO_ANSWER, ~0u);
	qt_check(!writes(5000, 8, want), "repeated errors of a write are reported");
	qt_inject(s->dev.name, 0, s->srs + STATUS, 0, 0);
	qt_check(writes(5000, 8, want + 16 * BLOCK) && stored(5000, 8, want + 16 * BLOCK),
		 "the next write is in the image file");
}

/* Block 4096 on has pattern 3. */
static void errors(void)
{
	const struct slot *s = slot();
	uint64_t start;
	int n;

	qt_check(!complaints(true), "the model has reported no guest error");
	qt_inject(s->dev.name, 0, s->srs + STATUS, DATA_CRC, 1);
	n = mk_block_read(0, 4096, 8, got);
	qt_check(!qt_injections_left() && (n < 0 || (n == 8 && !memcmp(got, want, 8 * BLOCK))),
		 "a CRC error gives no wrong data (%d)", n);
	qt_check(reads(4096, 8, want), "the next read works");
	qt_inject(s->dev.name, 0, s->srs + STATUS, DATA_CRC | NO_ANSWER, ~0u);
	n = mk_block_read(0, 4096, 8, got);
	qt_check(n < 0, "repeated errors are reported (%d)", n);
	/* The model ends command and transfer at once. Here the error comes later. The
	 * driver polls, as no value read clears the interrupt. */
	qt_hold_interrupts(true);
	qt_inject(s->dev.name, 0, s->srs + STATUS, COMMAND_DONE, ~0u);
	qt_after(25000, crc_error);
	n = mk_block_read(0, 4096, 8, got);
	qt_check(n < 0, "and so are errors after the command (%d)", n);
	hide(false);
	qt_check(reads(4096, 8, want), "the next read works");
	write_errors();

	/* The driver does not wait for the Transfer Complete of a command with busy
	 * on these, so the next read can meet it. The model finishes a read too fast to
	 * show that. Instead it seems to go on sending when it reports the end, which
	 * then is not that of this read, and which does not come again. */
	if (s->late) {
		start = qt_now();
		qt_after(1, still_sending);
		qt_check(reads(4096, 8, want) && !qt_injections_left() && qt_now() - start >= 900000000,
			 "a Transfer Complete does not end a read that goes on (%u ms)",
			 (unsigned)((qt_now() - start) / 1000000));
	}

	/* The card has begun to send, but the driver cannot know. */
	start = qt_now();
	hide(true);
	qt_after(900000, show);
	qt_check(reads(4096, 8, want) && qt_now() - start >= 900000000,
		 "a read that never completes is given up and repeated (%u ms)", (unsigned)((qt_now() - start) / 1000000));
}

static void other_card(void)
{
	struct mk_block_info info;
	int n;

	/* While a read is under way. */
	hide(true);
	qt_after(1000, eject_now);
	n = mk_block_read(0, 0, 128, got);
	hide(false);
	qt_check(n < 0, "removing the card ends a read (%d)", n);
	qt_check(QT_WAIT(mk_block_info(0, &info) < 0, 2000), "the card is gone");
	qt_qmp("{\"execute\": \"blockdev-change-medium\", \"arguments\": {\"device\": \"sd0\", "
	       "\"filename\": \"%s\", \"format\": \"raw\"}}", qt_path("other.img"));
	watch_start();
	if (!qt_check(QT_WAIT(!mk_block_info(0, &info), 5000) && info.blocks_lo == 32 * 2048,
		      "a card of another size is found"))
		return;
	identified();
	qt_pattern(want, sizeof want, 11);
	qt_check(reads(0, 100, want), "read it");
	qt_check(writes(200, 9, want), "write it");
	qt_qemu_finish();
	qt_load("other.img", 200 * BLOCK, got, 9 * BLOCK);
	qt_check(!memcmp(got, want, 9 * BLOCK), "the other image file has that");
	blocks = info.blocks_lo;
}

static void unbind(unsigned units)
{
	int n;

	hide(true);
	qt_after(1000, unbind_now);
	n = mk_block_read(0, 0, 128, got);
	qt_check(n < 0, "unbinding ends a read that is under way (%d)", n);
	qt_check(QT_WAIT(qt_unbound(), 10000) && !qt_bound("sdhci") && !qt_bound("sdmmc"),
		 "%u controllers and cards are unbound", units);
	hide(false);
	qt_run(10000);
	qt_check(!complaints(false), "and since then only commands in a wrong state");
}

static void card(void)
{
	if (!ready(1))
		return;
	if (qt_case->devices[0] == &mpfs_sd.dev)
		qt_check(qt_read(HRS06, 4, QT_LITTLE) == 0xa5a50, "the PHY is back in SD mode");
	data_path();
	errors();
	if (!slot()->fixed)
		other_card();
	unbind(1);
}

/* Slots 0 and 1 of the AST2600 share an interrupt line. */
static void three(void)
{
	struct mk_block_info info;
	unsigned unit, seen = 0, i;

	if (!ready(3))
		return;
	data_path();
	for (unit = 1; unit < 3; unit++) {
		if (mk_block_info(unit, &info))
			continue;
		seen |= info.blocks_lo == 128 * 2048 ? 1 : info.blocks_lo == 256 * 2048 ? 2 : 0;
		qt_pattern(want, sizeof want, info.blocks_lo == 128 * 2048 ? 21 : 31);
		for (i = 0; i < 4; i++)
			qt_check(reads_unit(unit, i * 128, 128, want + i * 128 * BLOCK), "read 128 blocks at %u of card %u",
				 i * 128, unit);
	}
	qt_check(seen == 3, "each controller has its own card");
	qt_check(qt_interrupts("sdhci1") && qt_interrupts("emmc"), "and its interrupts");
	qt_pattern(want, sizeof want, 3);
	errors();
	other_card();
	unbind(3);
}

static void setup(void)
{
	/* Boot code that has used an eMMC leaves its mode in the PHY. */
	if (qt_case->devices[0] == &mpfs_sd.dev)
		qt_write(HRS06, 4, QT_LITTLE, 0xa5a52);
	watch_start();
}

#define BOARD(id, target, m, base, mb, ...) \
	static const struct qt_board id = { .name = m, .qemu = target, .machine = m, .ram_base = base, .ram_size = mb * MB, .setup = setup, __VA_ARGS__ }
#define OUTPUT(p)	.intercept = { .path = p, .output = "sysbus-irq" }
#define A7GIC		.intercept = { .path = "/machine/soc/a7mpcore/gic" }
#define A9GIC		.intercept = { .path = "/machine/soc/a9mpcore/gic" }

/* The driver moves the data itself on this one, so it needs no RAM. */
BOARD(raspi2b, "arm", "raspi2b", 0, 0, OUTPUT("/machine/soc/peripherals/sdhci"));
BOARD(sabrelite, "arm", "sabrelite", 0x10000000, 128, A9GIC);
BOARD(mcimx6ul, "arm", "mcimx6ul-evk", 0x80000000, 128, A7GIC);
BOARD(mcimx7d, "arm", "mcimx7d-sabre", 0x80000000, 128, A7GIC);
BOARD(smdkc210, "arm", "smdkc210", 0x40000000, 1024, .private_ram = true, OUTPUT("/machine/unattached/device[23]"));
BOARD(npcm750, "arm", "npcm750-evb", 0, 512, A9GIC);
BOARD(palmetto, "arm", "palmetto-bmc", 0x40000000, 256, OUTPUT("/machine/soc/sdc"));
BOARD(ast2500, "arm", "ast2500-evb", 0x80000000, 512, OUTPUT("/machine/soc/sdc"));
BOARD(ast2600, "arm", "ast2600-evb", 0x80000000, 1024, A7GIC);
BOARD(icicle, "riscv64", "microchip-icicle-kit", 0x80000000, 1537,
      .intercept = { .path = "/machine/unattached/device[8]" });

#define DRIVE(file, n)	"-drive", "if=sd,id=sd" n ",index=" n ",format=raw,file={dir}/" file
/* For boards that do not connect a drive to the controller by themselves. */
#define DEVICE(file)	"-drive", "if=none,id=sd0,format=raw,file={dir}/" file, "-device", "sd-card,drive=sd0,bus=sd-bus"
#define CASE(id, s, ...) { .name = #id, .board = &id, .devices = QT_DEVICES(&s.dev), .run = card, .prepare = prepare, .guest_errors = WRONG_STATE, \
			   .args = QT_LIST(__VA_ARGS__) }

const struct qt_case qt_cases[] = {
	CASE(raspi2b, raspi2b_sd, DRIVE("card.img", "0")),
	CASE(sabrelite, imx6q_sd, DEVICE("card.img")),
	CASE(mcimx6ul, imx6ul_sd, DRIVE("card.img", "0")),
	CASE(mcimx7d, imx7d_sd, DRIVE("card.img", "0")),
	CASE(smdkc210, exynos_sd, DRIVE("card.img", "0")),
	CASE(npcm750, npcm750_sd, DEVICE("card.img")),
	CASE(palmetto, ast2400_sd, "-drive", "if=sd,id=sd0,index=1,format=raw,file={dir}/card.img"),
	CASE(ast2500, ast2500_sd, DRIVE("card.img", "0")),
	{ .name = "ast2600", .board = &ast2600, .devices = QT_DEVICES(&ast2600_sd0.dev, &ast2600_sd1.dev, &ast2600_emmc.dev),
	  .run = three, .prepare = prepare_three, .guest_errors = WRONG_STATE,
	  .args = QT_LIST(DRIVE("card.img", "0"), DRIVE("card1.img", "1"), DRIVE("card2.img", "2")) },
	CASE(icicle, mpfs_sd, DRIVE("card.img", "0")),
	{0}
};
