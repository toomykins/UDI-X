/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_spinor with every SPI flash chip and EEPROM that QEMU has, seven at a
 * time on the chip selects of ast2600-evb, and with the chip of sabrelite. Each
 * chip has an image of its own. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "mk_block.h"
#include "chips.c"

#define KIB		1024u
#define MIB		(1024u * KIB)
#define SLOTS		7
#define OP_WRITE	2		/* UDI_X_BLK_OP_* */
#define OP_FLUSH	3
#define OP_DISCARD	4
#define E_RANGE		(-3)
#define E_IO		(-5)

/* Size and smallest erase unit in KiB, from QEMU's list. The unit is larger
 * where the driver knows that not all chips with that ID erase 4 KiB. */
static const struct chip { const char *model; unsigned size, unit; } chips[] = {
	{ "160s33b", 2048, 64 }, { "320s33b", 4096, 64 }, { "640s33b", 8192, 64 },
	{ "at25128a-nonjedec", 128, 0 }, { "at25256a-nonjedec", 256, 0 }, { "at25df041a", 512, 4 },
	{ "at25df321a", 4096, 4 }, { "at25df641", 8192, 4 }, { "at25fs010", 128, 4 }, { "at25fs040", 512, 4 },
	{ "at26df081a", 1024, 4 }, { "at26df161a", 2048, 4 }, { "at26df321", 4096, 4 }, { "at26f004", 512, 4 },
	{ "at45db081d", 1024, 64 }, { "en25f32", 4096, 4 }, { "en25p32", 4096, 64 }, { "en25p64", 8192, 64 },
	{ "en25q32b", 4096, 64 }, { "en25q64", 8192, 4 }, { "gd25q32", 4096, 4 }, { "gd25q64", 8192, 4 },
	{ "is25lp016d", 2048, 4 }, { "is25lp032", 4096, 4 }, { "is25lp064", 8192, 4 }, { "is25lp080d", 1024, 4 },
	{ "is25lp128", 16384, 4 }, { "is25lp256", 32768, 4 }, { "is25lq040b", 512, 4 }, { "is25wp032", 4096, 4 },
	{ "is25wp064", 8192, 4 }, { "is25wp128", 16384, 4 }, { "is25wp256", 32768, 4 }, { "m25p05", 64, 32 },
	{ "m25p10", 128, 32 }, { "m25p128", 16384, 256 }, { "m25p16", 2048, 64 }, { "m25p20", 256, 64 },
	{ "m25p32", 4096, 64 }, { "m25p40", 512, 64 }, { "m25p64", 8192, 64 }, { "m25p80", 1024, 64 },
	{ "m25pe16", 2048, 4 }, { "m25pe20", 256, 64 }, { "m25pe80", 1024, 64 }, { "m25px32", 4096, 4 },
	{ "m25px32-s0", 4096, 4 }, { "m25px32-s1", 4096, 4 }, { "m25px64", 8192, 64 }, { "m45pe10", 128, 64 },
	{ "m45pe16", 2048, 64 }, { "m45pe80", 1024, 64 }, { "mt25ql01g", 131072, 4 }, { "mt25ql02g", 262144, 4 },
	{ "mt25ql512ab", 65536, 4 }, { "mt25qu01g", 131072, 4 }, { "mt25qu02g", 262144, 4 },
	{ "mt35xu01g", 131072, 4 }, { "mx25l12805d", 16384, 64 }, { "mx25l12855e", 16384, 64 },
	{ "mx25l1606e", 2048, 4 }, { "mx25l2005a", 256, 4 }, { "mx25l25635e", 32768, 4 },
	{ "mx25l25635f", 32768, 4 }, { "mx25l25655e", 32768, 64 }, { "mx25l3205d", 4096, 64 },
	{ "mx25l4005a", 512, 4 }, { "mx25l6405d", 8192, 64 }, { "mx25l8005", 1024, 64 },
	{ "mx66l1g45g", 131072, 4 }, { "mx66l51235f", 65536, 4 }, { "mx66u1g45g", 131072, 4 },
	{ "mx66u51235f", 65536, 4 }, { "n25q00", 131072, 4 }, { "n25q00a", 131072, 4 }, { "n25q032", 4096, 64 },
	{ "n25q032a11", 4096, 4 }, { "n25q032a13", 4096, 64 }, { "n25q064", 8192, 64 }, { "n25q064a11", 8192, 4 },
	{ "n25q064a13", 8192, 64 }, { "n25q128", 16384, 64 }, { "n25q128a11", 16384, 4 },
	{ "n25q128a13", 16384, 64 }, { "n25q256a", 32768, 4 }, { "n25q256a11", 32768, 4 },
	{ "n25q256a13", 32768, 4 }, { "n25q512a", 65536, 4 }, { "n25q512a11", 65536, 4 },
	{ "n25q512a13", 65536, 4 }, { "n25q512ax3", 65536, 4 }, { "s25fl016k", 2048, 4 },
	{ "s25fl064k", 8192, 4 }, { "s25fl129p0", 16384, 256 }, { "s25fl129p1", 16384, 64 },
	{ "s25fl256s0", 32768, 256 }, { "s25fl256s1", 32768, 64 }, { "s25fl512s", 65536, 256 },
	{ "s25fs512s", 65536, 256 }, { "s25sl004a", 512, 64 }, { "s25sl008a", 1024, 64 },
	{ "s25sl016a", 2048, 64 }, { "s25sl032a", 4096, 64 }, { "s25sl032p", 4096, 64 },
	{ "s25sl064a", 8192, 64 }, { "s25sl064p", 8192, 64 }, { "s25sl12800", 16384, 256 },
	{ "s25sl12801", 16384, 64 }, { "s70fl01gs", 131072, 256 }, { "s70fs01gs", 131072, 256 },
	{ "sst25vf016b", 2048, 4 }, { "sst25vf032b", 4096, 4 }, { "sst25vf040b", 512, 4 },
	{ "sst25vf080b", 1024, 4 }, { "sst25wf010", 128, 4 }, { "sst25wf020", 256, 4 }, { "sst25wf040", 512, 4 },
	{ "sst25wf080", 1024, 4 }, { "sst25wf512", 64, 4 }, { "w25q01jvq", 131072, 4 }, { "w25q256", 32768, 4 },
	{ "w25q32", 4096, 4 }, { "w25q32dw", 4096, 4 }, { "w25q512jv", 65536, 4 }, { "w25q64", 8192, 4 },
	{ "w25q80", 1024, 4 }, { "w25q80bl", 1024, 4 }, { "w25x10", 128, 4 }, { "w25x16", 2048, 4 },
	{ "w25x20", 256, 4 }, { "w25x32", 4096, 4 }, { "w25x40", 512, 4 }, { "w25x64", 8192, 4 },
	{ "w25x80", 1024, 4 }
};
#define N_CHIPS	(sizeof chips / sizeof *chips)

/* ---- the chips of this run ------------------------------------------------- */

static struct slot {
	const struct chip *chip;
	char file[16];
	uint8_t *want;			/* what the image shall hold */
	uint32_t size, unit, capacity;	/* bytes. EEPROMs: the real capacity */
} slots[SLOTS];
static unsigned n_slots;
static unsigned base;			/* of the unit numbers, which a rescan continues */

/* Content that the checks go through, zeroes elsewhere:
 *   the first 8 KiB
 *   the last erase unit: 1 KiB at each end, and all ones between them
 *   1 KiB before that unit
 *   4 KiB on both sides of 16 MiB, in a unit of ones */
static void fill(const struct slot *s, uint8_t *b)
{
	uint32_t seed = (uint32_t)(s - slots) * 16 + 1, last = s->capacity - s->unit;

	qt_pattern(b, 8 * KIB, seed);
	if (s->size > 16 * MIB) {
		memset(b + 16 * MIB, 0xff, s->unit);
		qt_pattern(b + 16 * MIB - 4 * KIB, 8 * KIB, seed + 1);
	}
	memset(b + last, 0xff, s->unit);
	qt_pattern(b + last - KIB, 2 * KIB, seed + 2);
	qt_pattern(b + s->capacity - KIB, KIB, seed + 3);
}

static const struct chip *find(const char *model)
{
	unsigned i;

	for (i = 0; i < N_CHIPS; i++)
		if (!strcmp(chips[i].model, model))
			return &chips[i];
	qt_fatal("no chip %s", model);
}

/* The chips are the -device arguments: MODEL,bus=... */
static void prepare(void)
{
	const char *const *a;

	for (a = qt_case->args; *a; a++) {
		struct slot *s = &slots[n_slots];
		char model[32];

		if (!strncmp(*a, "if=mtd", 6))
			snprintf(model, sizeof model, "sst25vf016b");	/* the board has it */
		else if (!strcmp(*a, "-device"))
			snprintf(model, sizeof model, "%.*s", (int)strcspn(a[1], ","), a[1]);
		else
			continue;
		s->chip = find(model);
		s->size = s->capacity = s->chip->size * KIB;
		s->unit = s->chip->unit * KIB;
		if (!s->unit) {			/* an EEPROM: 1/8 of what the model has */
			s->capacity /= 8;
			s->unit = 4 * KIB;
		}
		snprintf(s->file, sizeof s->file, "%u.img", n_slots++);
		if ((s->want = calloc(1, s->size)) == NULL)
			qt_fatal("out of memory");
		fill(s, s->want);
		qt_save_sparse(s->file, s->want, 8 * KIB, s->size);
		if (s->size > 16 * MIB)
			qt_patch(s->file, 16 * MIB - 4 * KIB, s->want + 16 * MIB - 4 * KIB, 4 * KIB + s->unit);
		qt_patch(s->file, s->capacity - s->unit - KIB, s->want + s->capacity - s->unit - KIB, s->unit + KIB);
	}
}

/* Compare every byte of the image. */
static bool image_is_right(const struct slot *s)
{
	static uint8_t got[MIB];
	uint32_t at, n, i;

	for (at = 0; at < s->size; at += n) {
		n = s->size - at < sizeof got ? s->size - at : sizeof got;
		qt_load(s->file, at, got, n);
		if (!memcmp(got, s->want + at, n))
			continue;
		for (i = 0; got[i] == s->want[at + i]; i++)
			;
		qt_log("%s: offset 0x%x is %02x instead of %02x", s->chip->model, at + i, got[i], s->want[at + i]);
		return false;
	}
	return true;
}

static bool reads(unsigned u, uint32_t at, uint32_t size)
{
	static uint8_t got[64 * KIB];
	uint32_t n;

	for (; size; at += n, size -= n) {
		n = size < sizeof got ? size : sizeof got;
		memset(got, 0x5a, n);
		if (mk_block_read(base + u, at / 512, n / 512, got) != (int)(n / 512) || memcmp(got, slots[u].want + at, n))
			return false;
	}
	return true;
}

/* Write new content and expect it. */
static bool writes(unsigned u, uint32_t at, uint32_t size, uint32_t seed)
{
	uint8_t *b = slots[u].want + at;

	qt_pattern(b, size, seed);
	return mk_ramdisk_op(base + u, OP_WRITE, at / 512, size / 512, b) == (int)(size / 512);
}

static bool discards(unsigned u, uint32_t at, uint32_t size)
{
	memset(slots[u].want + at, 0xff, size);
	return mk_ramdisk_op(base + u, OP_DISCARD, at / 512, size / 512, NULL) == (int)(size / 512);
}

static bool read_only(unsigned u)
{
	struct mk_block_info info;

	if (mk_block_info(base + u, &info))
		qt_fatal("chip %u is gone", u);
	return info.flags & 1;
}

static void bound(void)
{
	if (mk_block_count() != base + n_slots)
		qt_fatal("%u of %u chips are bound", mk_block_count() - base, n_slots);
	qt_check(true, "%u chips are bound", n_slots);
}

/* ---- the board ------------------------------------------------------------------- */

static const struct qt_board ast2600_evb = {
	.name = "ast2600-evb", .qemu = "arm", .machine = "ast2600-evb",
	.ram_base = 0x80000000, .ram_size = 256u << 20,
};

/* The registers and the window of a controller, and what is on its chip
 * selects. The bus clock of the AST2600 is 200 MHz. */
#define SMC(id, kind, regs_at, window, n, c0, c1, c2) \
	static const struct qt_device id = { \
		.name = #id, .compatible = { kind }, \
		.regs = { { .base = (regs_at), .size = 0xc4 }, { .base = (window), .size = 0x10000000 } }, \
		.attrs = { QT_U32("plat_clock_frequency", 200000000), QT_U32("spi_num_cs", (n)), \
			   QT_STRING("spi_cs0_compatible", c0), QT_STRING("spi_cs1_compatible", c1), \
			   QT_STRING("spi_cs2_compatible", c2) }, \
	}
#define NOR	"jedec,spi-nor"
SMC(fmc, "aspeed,ast2600-fmc", 0x1e620000, 0x20000000, 3, NOR, NOR, NOR);
SMC(spi1, "aspeed,ast2600-spi", 0x1e630000, 0x30000000, 2, NOR, NOR, NOR);
SMC(spi2, "aspeed,ast2600-spi", 0x1e631000, 0x50000000, 2, NOR, NOR, NOR);
SMC(no_eeprom, "aspeed,ast2600-spi", 0x1e630000, 0x30000000, 1, "atmel,at25128", NOR, NOR);
SMC(eeproms, "aspeed,ast2600-fmc", 0x1e620000, 0x20000000, 3, "atmel,at25128", "atmel,at25256", NOR);

/* The controller of this board sends and receives at once, unlike the others. The
 * chip select is pin 19 of a GPIO port, which firmware has made an output. */
#define GPIO3		0x020a4000
#define PIN		(1u << 19)

static void sabrelite_pins(void)
{
	qt_write(GPIO3, 4, QT_LITTLE, PIN);
	qt_write(GPIO3 + 4, 4, QT_LITTLE, PIN);
}

static const struct qt_board sabrelite = {
	.name = "sabrelite", .qemu = "arm", .machine = "sabrelite",
	.intercept = { .path = "/machine/soc/a9mpcore/gic" }, .setup = sabrelite_pins,
};
static const struct qt_device ecspi1 = {
	.name = "ecspi1", .compatible = { "fsl,imx6q-ecspi", "fsl,imx51-ecspi" },
	.regs = { { .base = 0x02008000, .size = 0x1000, .widths = 4 }, { .base = GPIO3, .size = 4, .widths = 4 } },
	.irqs = { QT_LINE(31) },
	.attrs = {
		QT_U32("plat_clock_frequency", 60000000), QT_U32("spi_num_cs", 1),
		QT_STRING("spi_cs0_compatible", NOR), QT_U32("spi_cs0_max_hz", 20000000),
		QT_U32("spi_cs0_on", 0), QT_U32("spi_cs0_off", PIN), QT_U32("spi_cs0_mask", PIN),
	},
};

/* ---- every chip ------------------------------------------------------------------ */

static void one_chip(unsigned u)
{
	const struct slot *s = &slots[u];
	struct mk_block_info info;
	uint32_t last = s->capacity - s->unit;
	const char *model = s->chip->model;
	uint64_t start = qt_now();
	bool eeprom = !s->chip->unit, ok;

	qt_check(!mk_block_info(base + u, &info) && info.block_size == 512 && !info.blocks_hi &&
		 info.blocks_lo == s->capacity / 512 && !(info.flags & 1),
		 "%s: %u KiB", model, s->capacity / KIB);
	if (qt_fault("changed-image"))
		s->want[last + 1] ^= 4;
	ok = reads(u, 0, s->capacity < 64 * KIB ? s->capacity : 64 * KIB) && reads(u, last - KIB, KIB + s->unit);
	if (s->size > 16 * MIB)
		ok = ok && reads(u, 16 * MIB - 4 * KIB, 8 * KIB);
	qt_check(ok, "%s: the start, the end%s are what the image has", model,
		 s->size > 16 * MIB ? " and both sides of 16 MiB" : "");
	qt_check(mk_block_read(base + u, s->capacity / 512, 1, NULL) == E_RANGE, "%s: nothing behind the end", model);

	/* Into ones, over data, and in both at once. */
	ok = writes(u, last + 1024, 1024, u + 100) && writes(u, last + 512, 512, u + 200);
	if (s->size > 16 * MIB)
		ok = ok && writes(u, 16 * MIB + 512, 1024, u + 300);
	qt_check(ok && reads(u, last - KIB, KIB + s->unit), "%s: writes with and without an erase", model);
	if (eeprom) {
		qt_check(mk_ramdisk_op(base + u, OP_DISCARD, 0, 8, NULL) == E_IO, "%s: has no erase", model);
	} else {
		qt_check(discards(u, 0, s->unit) && reads(u, 0, 8 * KIB), "%s: a discard erases a unit of %u KiB",
			 model, s->unit / KIB);
		/* Enough for the large erase of each chip that has one. The
		 * image shows zeroes around it. */
		if (s->size > 64 * KIB) {
			uint32_t at = s->size > 256 * KIB ? s->size / 8 * 3 : 0;
			uint32_t size = s->size > 256 * KIB ? s->size / 8 : 64 * KIB;

			if (size > 256 * KIB)
				size = 256 * KIB;
			qt_check(discards(u, at, size) && reads(u, at, size), "%s: and one of %u KiB from 0x%x on", model,
				 size / KIB, at);
		}
	}
	qt_log("%s: %u us", model, (unsigned)((qt_now() - start) / 1000));
}

static void images_are_right(void)
{
	unsigned u;

	qt_qemu_finish();
	for (u = 0; u < n_slots; u++)
		qt_check(image_is_right(&slots[u]), "%s: the image has it, and nothing else changed", slots[u].chip->model);
}

static void every_chip(void)
{
	unsigned u;

	bound();
	for (u = 0; u < n_slots; u++)
		one_chip(u);
	images_are_right();
	qt_unbind("spinor");
}

/* QEMU's own list of flash chips, and the cases above. */
static void list(void)
{
	const char *reply = qt_qmp("{\"execute\":\"qom-list-types\",\"arguments\":{\"implements\":\"m25p80-generic\"}}");
	const char *p;
	char want[64];
	unsigned i, n = 0, missing = 0;

	for (p = reply; (p = strstr(p, "\"name\"")) != NULL; p++)
		n++;
	for (i = 0; i < N_CHIPS; i++) {
		const struct qt_case *c;
		const char *const *a;
		bool tested = false;

		snprintf(want, sizeof want, "\"%s\"", chips[i].model);
		if (!strstr(reply, want)) {
			qt_log("QEMU has no %s", want);
			missing++;
		}
		snprintf(want, sizeof want, "%s,bus=", chips[i].model);
		for (c = qt_cases; c->name; c++)
			for (a = c->args; c->run == every_chip && *a; a++)
				tested |= !strncmp(*a, want, strlen(want));
		if (!tested) {
			qt_log("%s is in no case", chips[i].model);
			missing++;
		}
	}
	qt_check(!missing && n == N_CHIPS,
		 "QEMU has %u types of chips and all %zu in the table are tested", n, N_CHIPS);
}

/* ---- past the driver -------------------------------------------------------------- */

/* A command on the first chip select of a controller, in the controller's user
 * mode, while neither driver does anything. */
static const struct { uint32_t regs, window; } smc[] = {
	{ 0x1e620000, 0x20000000 }, { 0x1e630000, 0x30000000 }, { 0x1e631000, 0x50000000 }
};

static void raw(unsigned c, const uint8_t *tx, unsigned n, uint8_t *rx, unsigned m)
{
	uint32_t conf = (uint32_t)qt_read(smc[c].regs, 4, QT_LITTLE);
	uint32_t ctrl = (uint32_t)qt_read(smc[c].regs + 0x10, 4, QT_LITTLE);

	qt_write(smc[c].regs, 4, QT_LITTLE, conf | 1u << 16);
	qt_write(smc[c].regs + 0x10, 4, QT_LITTLE, 7);
	qt_write(smc[c].regs + 0x10, 4, QT_LITTLE, 3);
	while (n--)
		qt_write(smc[c].window, 1, QT_LITTLE, *tx++);
	while (m--)
		*rx++ = (uint8_t)qt_read(smc[c].window, 1, QT_LITTLE);
	qt_write(smc[c].regs + 0x10, 4, QT_LITTLE, 7);
	qt_write(smc[c].regs + 0x10, 4, QT_LITTLE, ctrl);
	qt_write(smc[c].regs, 4, QT_LITTLE, conf);
}

static void raw1(unsigned c, uint8_t op)
{
	raw(c, &op, 1, NULL, 0);
}

static uint8_t raw_status(unsigned c, uint8_t op)
{
	uint8_t s;

	raw(c, &op, 1, &s, 1);
	return s;
}

static void raw_protect(unsigned c, uint8_t status)
{
	uint8_t tx[2] = { 0x01, status };

	raw1(c, 0x06);
	raw(c, tx, 2, NULL, 0);
}

/* Slot numbers of cases with one chip on each controller. */
enum { FMC, SPI1, SPI2 };

/* ---- write protection --------------------------------------------------------------- */

static void unbind(void)
{
	qt_unbind("spinor");
	base = mk_block_count();
}

static void bind(void)
{
	qt_rescan();
	if (mk_block_count() != base + n_slots)
		qt_fatal("not bound again");
}

static void protect_chip(unsigned c, uint8_t status)
{
	if (!qt_fault("unprotected"))
		raw_protect(c, status);
}

/* A request that would succeed if the chip were writable. */
static bool refuses(unsigned u)
{
	uint8_t b[512];

	qt_pattern(b, sizeof b, 77);
	return mk_ramdisk_op(base + u, OP_WRITE, 8, 1, b) == E_IO &&
	       mk_ramdisk_op(base + u, OP_DISCARD, 0, slots[u].unit / 512, NULL) == E_IO;
}

/* W25Q80BL, SST25VF016B, AT25DF041A. The last two are protected at each
 * power-up, unlike their models. */
static void protect(void)
{
	bound();
	unbind();
	protect_chip(FMC, 0x04);
	protect_chip(SPI1, 0x1c);
	protect_chip(SPI2, 0x0c);
	bind();
	qt_check(read_only(FMC) && refuses(FMC) && reads(FMC, 0, 8 * KIB), "a protected chip can only be read");
	qt_check(raw_status(FMC, 0x05) == 0x04, "its protection stays");
	qt_check(!read_only(SPI1) && !raw_status(SPI1, 0x05) && writes(SPI1, 4 * KIB, 512, 5) && reads(SPI1, 0, 8 * KIB),
		 "an SST chip is unlocked");
	qt_check(!read_only(SPI2) && !raw_status(SPI2, 0x05) && writes(SPI2, 4 * KIB, 512, 6) && reads(SPI2, 0, 8 * KIB),
		 "so is one from Atmel");
	unbind();
	protect_chip(SPI1, 0x84);
	protect_chip(FMC, 0x00);
	bind();
	qt_check(read_only(SPI1) && refuses(SPI1) && raw_status(SPI1, 0x05) == 0x84,
		 "it is not if its status register is locked");
	qt_check(!read_only(FMC) && writes(FMC, 4 * KIB, 512, 7) && reads(FMC, 0, 8 * KIB), "the first is writable again");

	/* Somebody protects the end of the chip while it is in use. The chip says
	 * nothing when it ignores the program command. */
	protect_chip(FMC, 0x04);
	{
		uint32_t blank = slots[FMC].size - 2 * KIB;
		uint8_t b[512];

		qt_pattern(b, sizeof b, 78);
		qt_check(mk_ramdisk_op(base + FMC, OP_WRITE, blank / 512, 1, b) == E_IO && reads(FMC, blank, 512),
			 "a write that the chip ignores fails");
		QT_WAIT(read_only(FMC), 10);
		qt_check(read_only(FMC) && refuses(FMC), "and the client learns why");
	}
	images_are_right();
}

/* ---- address modes --------------------------------------------------------------------- */

static bool raw_start_is_right(unsigned u)
{
	static const uint8_t read[4] = { 0x03 };
	uint8_t got[64];

	raw(u, read, 4, got, sizeof got);
	return !memcmp(got, slots[u].want, sizeof got);
}

/* N25Q256A, W25Q256, MX25L25635E: larger than 3 address bytes reach. A boot ROM
 * has to find them as they were. */
static void modes(void)
{
	unsigned u;

	bound();
	qt_check(raw_status(FMC, 0x70) & 1 && raw_status(SPI2, 0x15) & 0x20, "the chips take 4 address bytes");
	for (u = 0; u < n_slots; u++)
		qt_check(reads(u, slots[u].size - 4 * KIB, 4 * KIB) && writes(u, slots[u].size - 4 * KIB, 512, u + 9),
			 "%s: its end is in use", slots[u].chip->model);
	unbind();
	qt_check(!(raw_status(FMC, 0x70) & 1) && !(raw_status(SPI2, 0x15) & 0x20) && !raw_status(SPI1, 0xc8),
		 "after unbind they take 3");
	for (u = 0; u < n_slots; u++)
		qt_check(raw_start_is_right(u), "%s: 3 bytes read the start", slots[u].chip->model);
	/* Left as a kernel that crashed leaves them, and in the middle of a write. */
	raw1(FMC, 0xb7);
	raw1(SPI2, 0xb7);
	raw1(SPI1, 0xb7);
	raw1(SPI1, 0x06);
	bind();
	for (u = 0; u < n_slots; u++)
		qt_check(reads(u, 0, 8 * KIB) && reads(u, 16 * MIB - 4 * KIB, 8 * KIB) && writes(u, 512, 1024, u + 19),
			 "%s: found in the other mode", slots[u].chip->model);
	images_are_right();
}

/* ---- what is on the wire ----------------------------------------------------------------- */

/* Count the lines of QEMU's trace that contain text, since the last call. */
static char *traced;
static void trace_read(void)
{
	static long from;
	FILE *f;
	long end;

	qt_qemu_finish();
	if ((f = fopen(qt_path("guest-errors.log"), "r")) == NULL || fseek(f, 0, SEEK_END))
		qt_fatal("no trace");
	end = ftell(f);
	free(traced);
	traced = calloc(1, (size_t)(end - from) + 1);
	if (traced == NULL || fseek(f, from, SEEK_SET) || fread(traced, 1, (size_t)(end - from), f) != (size_t)(end - from))
		qt_fatal("no trace");
	fclose(f);
	from = end;
}

static unsigned count(const char *text)
{
	const char *p;
	unsigned n = 0;

	for (p = traced; (p = strstr(p, text)) != NULL; p++)
		n++;
	return n;
}

#define COMMAND(op) count("new command:0x" op "\n")

static void commands(void)
{
	const struct slot *s = &slots[FMC];
	uint32_t blank = s->size - 3 * KIB;
	unsigned u;

	bound();
	trace_read();
	qt_check(COMMAND("9f") == 3 && COMMAND("5a") == 3, "three IDs, and SFDP is read from the chip that needs it");
	qt_check(writes(FMC, blank, 512, 31), "512 bytes where the chip is blank");
	trace_read();
	qt_check(!count("flash_erase") && COMMAND("2") == 2 && COMMAND("6") == 2, "take two pages and no erase");
	qt_check(mk_ramdisk_op(base, OP_WRITE, blank / 512, 1, s->want + blank) == 1, "the same again");
	trace_read();
	qt_check(!count("flash_erase") && !COMMAND("2") && !COMMAND("6"), "takes nothing");
	qt_check(writes(FMC, 4 * KIB + 512, 512, 32), "512 bytes over data");
	trace_read();
	qt_check(count("flash_erase") == 1 && count("offset = 0x1000, len = 4096") == 1 && COMMAND("2") == 16,
		 "take an erase of 4 KiB and 16 pages");
	qt_check(writes(FMC, 124 * KIB, 64 * KIB, 33), "64 KiB across a block's border");
	trace_read();
	qt_check(count("len = 4096") == 16 && count("len = 65536") == 0, "take 16 small erases");
	qt_check(writes(FMC, 192 * KIB, 64 * KIB, 34), "a whole block");
	trace_read();
	qt_check(count("flash_erase") == 1 && count("offset = 0x30000, len = 65536") == 1 && COMMAND("2") == 256,
		 "takes one");
	/* From the middle of a unit to the middle of another */
	memset(s->want + 60 * KIB, 0xff, 72 * KIB);
	qt_check(mk_ramdisk_op(base, OP_DISCARD, 57 * 2, 78 * 2, NULL) == 78 * 2, "a discard of 78 KiB from 57 on");
	trace_read();
	qt_check(count("len = 4096") == 2 && count("offset = 0x10000, len = 65536") == 1 &&
		 count("flash_erase") == 3 && !COMMAND("2"), "erases the 72 that are whole units");
	qt_check(mk_ramdisk_op(base, OP_DISCARD, 1, 7, NULL) == 7 && mk_ramdisk_op(base, OP_FLUSH, 0, 0, NULL) == 0,
		 "less than a unit, and a flush");
	trace_read();
	qt_check(!count("flash_erase") && !COMMAND("6"), "do nothing");
	qt_check(writes(SPI1, slots[SPI1].size - 3 * KIB, 512, 35), "an SST chip");
	trace_read();
	qt_check(COMMAND("ad") == 256 && !COMMAND("2") && COMMAND("6") == 2 && COMMAND("4") >= 2, "is programmed two bytes at a time");
	qt_check(writes(SPI2, 16 * MIB + 512, 512, 36), "a chip with commands for 4 address bytes");
	trace_read();
	qt_check(count("decode cmd: 0x21 len 4 ear 0x0 addr 0x1000000") == 1 && COMMAND("12") == 16 &&
		 !COMMAND("b7") && !COMMAND("2") && !COMMAND("20"), "gets those");
	qt_check(!count("zero to one"), "no bit was to go from 0 to 1");
	for (u = 0; u < 3; u++)
		qt_check(reads(u, 0, 64 * KIB), "%s reads back", slots[u].chip->model);
	images_are_right();
}

/* ---- errors ---------------------------------------------------------------------------------- */

static uint32_t elapsed(uint64_t since)
{
	return (uint32_t)((qt_now() - since) / 1000);
}

/* W25Q80BL, N25Q256A, S25FL129P. The next reads of a chip's status return
 * something else. */
static void errors(void)
{
	uint64_t start;
	uint32_t us;
	bool ok;

	bound();
	qt_inject("fmc", 1, 0, 0x03, 5);
	start = qt_now();
	ok = discards(FMC, 0, 4 * KIB);
	us = elapsed(start);
	qt_check(ok && us >= 1550 && us < 20000 && !qt_injections_left(), "busy five times: the driver waits %u us", us);

	qt_inject("fmc", 1, 0, 0x03, ~0u);
	start = qt_now();
	ok = mk_ramdisk_op(base, OP_DISCARD, 8, 8, NULL) == E_IO;
	us = elapsed(start);
	qt_check(ok && us > 2000000 && us < 9000000, "a chip that stays busy fails after %u ms", us / 1000);
	qt_inject("fmc", 1, 0, 0, 0);
	qt_check(discards(FMC, 4 * KIB, 4 * KIB) && writes(FMC, 6 * KIB, 512, 41) && reads(FMC, 0, 64 * KIB),
		 "and works again when it is not");

	qt_inject("fmc", 1, 0, 0xffffffff, ~0u);
	memset(slots[FMC].want + 4 * KIB, 0xff, 4 * KIB);	/* it is there and obeys */
	ok = mk_ramdisk_op(base, OP_DISCARD, 8, 8, NULL) == E_IO;
	qt_inject("fmc", 1, 0, 0, 0);
	qt_check(ok && reads(FMC, 0, 8 * KIB), "a chip that is gone fails, too");

	/* Ready in both registers, and an erase error in the second */
	trace_read();
	qt_inject("spi1", 1, 0, 0xa0, 2);
	ok = writes(SPI1, 512, 512, 42);
	trace_read();
	qt_check(ok && count("flash_erase") == 2 && COMMAND("50") == 1 && reads(SPI1, 0, 8 * KIB),
		 "a Micron chip reports an error: cleared, and done again without loss");
	/* This one stays busy until the error is cleared. */
	qt_inject("spi2", 1, 0, 0x23, 1);
	ok = writes(SPI2, 512, 512, 43);
	trace_read();
	qt_check(ok && count("flash_erase") == 2 && COMMAND("30") == 1 && reads(SPI2, 0, 64 * KIB),
		 "so does a Spansion chip");

	/* Whoever used the chip before did not clear its error. The driver reads
	 * the ID, three accesses, then the status and on Micron's the second one. */
	unbind();
	trace_read();
	qt_inject("spi1", 1, 0, 0xa0, 1);
	qt_inject_skip(4);
	qt_rescan();
	trace_read();
	qt_check(mk_block_count() == base + n_slots && !qt_injections_left() && COMMAND("50") == 1 &&
		 reads(SPI1, 0, 8 * KIB), "a Micron chip with an old error is bound");
	unbind();
	trace_read();
	qt_inject("spi2", 1, 0, 0x23, 1);
	qt_inject_skip(3);
	qt_rescan();
	trace_read();
	qt_check(mk_block_count() == base + n_slots && !qt_injections_left() && COMMAND("30") == 1 &&
		 reads(SPI2, 0, 8 * KIB), "so is a Spansion chip");
	images_are_right();
}

/* ---- suspend and resume ------------------------------------------------------------------------ */

static void start_suspend(void)
{
	qt_power_start("spinor", false);
}

static void start_resume(void)
{
	qt_power_start("spinor", true);
}

static void suspend(void)
{
	start_suspend();
	qt_check(QT_WAIT(qt_powered(), 1000), "suspended");
}

/* AT25128, N25Q256A, S25FL129P. */
static void power(void)
{
	static const uint8_t exit_mode[2] = { 0x06, 0xe9 };
	uint64_t start;
	bool ok;

	bound();
	suspend();
	raw1(SPI1, exit_mode[0]);		/* as if it had lost its power */
	raw1(SPI1, exit_mode[1]);
	qt_check(!(raw_status(SPI1, 0x70) & 1), "the chip takes 3 address bytes");
	qt_after(5000, start_resume);
	start = qt_now();
	ok = reads(SPI1, 16 * MIB, 4 * KIB);
	qt_check(ok && elapsed(start) >= 5000 && QT_WAIT(qt_powered(), 1000) && raw_status(SPI1, 0x70) & 1,
		 "a request waits for the resume, which sets the mode again");

	/* The chip is busy when it comes back, and a request comes before it is ready. */
	suspend();
	qt_inject("eeproms", 1, 0, 0x03, 5);
	start = qt_now();
	start_resume();
	qt_check(reads(FMC, 0, 8 * KIB) && elapsed(start) >= 1550 && !qt_injections_left() && QT_WAIT(qt_powered(), 1000),
		 "a request during the resume waits for the chip");
	qt_check(writes(FMC, 512, 1024, 61) && reads(FMC, 0, 8 * KIB), "a write afterwards");

	qt_after(1000, start_suspend);
	start = qt_now();
	ok = writes(SPI2, 512, 64 * KIB, 62);
	qt_check(ok && elapsed(start) > 1000 && QT_WAIT(qt_powered(), 1000), "a write under way ends before the suspend does");
	start_resume();
	qt_check(QT_WAIT(qt_powered(), 1000) && reads(SPI2, 0, 128 * KIB), "and is complete");
	suspend();
	unbind();
	qt_check(!(raw_status(SPI1, 0x70) & 1), "unbound while suspended, in the mode for 3 bytes");
	images_are_right();
}

/* The controller of sabrelite never gets ready in the middle of a request. */
static void controller(void)
{
	struct mk_block_info info;
	unsigned i, good = 0;
	uint8_t b[512];

	bound();
	for (i = 0; i < 4; i++) {
		qt_inject("ecspi1", 0, 0x18, 0, ~0u);
		if (i % 2) {
			qt_pattern(b, sizeof b, i);
			good += mk_ramdisk_op(base, OP_WRITE, 1, 1, b) == E_IO;
		} else {
			good += mk_block_read(base, 1, 1, b) == E_IO;
		}
		qt_inject("ecspi1", 0, 0x18, 0, 0);
		good += reads(0, 0, 8 * KIB);
	}
	qt_check(good == 8, "4 requests fail with the controller, and the chip is as before");
	qt_check(writes(0, 512, 1024, 51) && reads(0, 0, 8 * KIB), "a write afterwards");
	/* Registers that nobody decodes */
	qt_inject("ecspi1", 0, 0x18, 0xffffffff, ~0u);
	good = mk_block_read(base, 1, 1, b) < 0;
	qt_check(good && QT_WAIT(mk_block_info(base, &info) != 0, 10), "the controller goes away, and the client learns it");
	qt_inject("ecspi1", 0, 0x18, 0, 0);
	unbind();
	bind();
	qt_check(reads(0, 0, 8 * KIB), "and it is back for the next driver");
	images_are_right();
}

static void refused(void)
{
	static uint8_t b[65 * KIB];
	uint32_t blocks = slots[0].size / 512;

	/* The third chip select of the FMC has no chip, and spi1 has an EEPROM's
	 * description without one. */
	bound();
	qt_check(qt_bound("spinor") == 1, "nothing is bound to a chip select without a chip");
	qt_check(mk_block_read(0, blocks, 1, b) == E_RANGE && mk_block_read(0, blocks - 1, 2, b) == E_RANGE &&
		 mk_block_read(0, 0xffffffff, 2, b) == E_RANGE && mk_block_read(0, 0, 0, b) == E_RANGE &&
		 mk_ramdisk_op(0, OP_WRITE, blocks - 1, 2, b) == E_RANGE &&
		 mk_ramdisk_op(0, OP_DISCARD, blocks - 8, 9, NULL) == E_RANGE, "ranges that do not exist");
	qt_check(mk_block_read(0, 0, 129, b) == E_IO && mk_ramdisk_op(0, OP_WRITE, 0, 129, b) == E_IO &&
		 mk_ramdisk_op(0, OP_FLUSH, 0, 1, NULL) == E_IO && mk_ramdisk_op(0, 5, 0, 8, NULL) == E_IO,
		 "too long, a flush of something and an operation it does not have");
	images_are_right();
}

/* ---- unbind ------------------------------------------------------------------------------------ */

static void start_unbind(void)
{
	qt_unbind_start("spinor");
}

/* MT25QL512AB with units of 4 KiB, N25Q032 with 64 KiB. Whenever the unbind
 * comes, each unit is as before or as the write wants it, and in order. */
static void cut_short(void)
{
	static uint8_t before[128 * KIB], after[128 * KIB], got[128 * KIB];
	const uint32_t at = 512, size = 64 * KIB;
	unsigned i, u, n, cut = 0, whole = 0, none = 0;
	int result;
	bool ok = true;

	bound();
	for (i = 0; i < 10; i++) {
		u = i % 2;
		memcpy(before, slots[u].want, sizeof before);
		memcpy(after, before, sizeof after);
		qt_pattern(after + at, size, 50 + i);
		qt_after(i / 2 * 1500 + 60, start_unbind);
		result = mk_ramdisk_op(base + u, OP_WRITE, at / 512, size / 512, after + at);
		qt_check(result != (int)(size / 512) && QT_WAIT(qt_unbound(), 30000), "unbound during a write");
		base = mk_block_count();
		qt_qemu_finish();
		qt_load(slots[u].file, 0, got, sizeof got);
		for (n = 0; n < sizeof got && !memcmp(got + n, after + n, slots[u].unit); n += slots[u].unit)
			;
		ok = ok && !memcmp(got + n, before + n, sizeof got - n);
		whole += n >= at + size;
		none += !memcmp(got, before, sizeof got);
		cut += n && n < at + size;
		memcpy(slots[u].want, got, sizeof got);
		qt_rescan();
		if (mk_block_count() != base + n_slots)
			qt_fatal("not bound again");
	}
	qt_log("%u cut short, %u complete, %u not begun", cut, whole, none);
	qt_check(ok && cut >= 4, "every unit is complete, before or after the write");
	qt_after(10, start_unbind);
	qt_check(mk_block_read(base + 1, 0, 128, got) < 0 && QT_WAIT(qt_unbound(), 1000), "unbound during a read");
	images_are_right();
}

/* ---- the SFDP parser alone ------------------------------------------------------------------------ */

static void put(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8), p[2] = (uint8_t)(v >> 16), p[3] = (uint8_t)(v >> 24);
}

static void sfdp(void)
{
	/* 64 MiB, 4 KiB and 64 KiB, pages of 256 bytes, all the usual commands */
	static const uint32_t good[16] = {
		0xfffb20e5, 0x1fffffff, 0, 0, 0, 0, 0, 0x520f200c, 0x0000d810, 0, 0x337663e9, 0, 0, 0, 0, 0xa5f970e9
	};
	static const struct { unsigned word; uint32_t value; bool usable; const char *what; } changes[] = {
		{ 1, 0x8000001d, true, "a size that is a power" }, { 1, 0x800000ff, false, "2^255 bits" },
		{ 1, 0xffffffff, false, "all ones as the size" }, { 1, 0x1ffffffe, false, "a crooked size" },
		{ 1, 0, false, "one bit" }, { 10, 0x33766319, false, "pages of 2 bytes" },
		{ 15, 0, true, "a mode according to the first word" }, { 15, 0x04000000, false, "no way to 4 address bytes" },
	};
	static const uint8_t id[6] = { 0x55, 1, 2 }, adesto[6] = { 0x1f, 0x84, 1 }, sst26[6] = { 0xbf, 0x26, 0x43 };
	uint8_t head[SFDP_HEAD] = "SFDP\6\1\1\377", basic[SFDP_BASIC], four[SFDP_FOUR];
	sn_sfdp_t where;
	sn_chip_t chip;
	uint32_t x = 1;
	unsigned i, k, usable = 0;
	bool ok = true;

	put(head + 8, 0x10010600);
	put(head + 12, 0xff000080);
	put(head + 16, 0x02010084);
	put(head + 20, 0xff0000d0);
	qt_check(sn_sfdp_head(head, &where) && where.basic == 0x80 && where.basic_size == 64 && where.four == 0xd0,
		 "two tables are found");
	head[0] = 'X';
	qt_check(!sn_sfdp_head(head, &where), "and none without the signature");
	for (i = 0; i < 16; i++)
		put(basic + 4 * i, good[i]);
	put(four, 0xfff00aff);
	put(four + 4, 0xffdcff21);
	qt_check(sn_chip_from_sfdp(id, basic, 64, four, &chip) && chip.size == 64 * MIB && chip.unit == 4096 &&
		 chip.unit_op == 0x21 && chip.block == 65536 && chip.block_op == 0xdc && chip.read_op == 0x13 &&
		 chip.prog_op == 0x12 && chip.address == 4 && chip.page == 256, "a chip of 64 MiB");
	qt_check(sn_chip_from_sfdp(id, basic, 36, NULL, &chip) && chip.flags & CHIP_4MODE && chip.unit_op == 0x20 &&
		 chip.block_op == 0xd8 && chip.read_op == 0x03 && chip.address == 4, "the same with an old table");
	for (k = 0; k < sizeof changes / sizeof *changes; k++) {
		uint32_t old = good[changes[k].word];

		put(basic + 4 * changes[k].word, changes[k].value);
		qt_check(sn_chip_from_sfdp(id, basic, 64, NULL, &chip) == changes[k].usable, "%s: %s", changes[k].what,
			 changes[k].usable ? "used" : "refused");
		put(basic + 4 * changes[k].word, old);
	}
	put(basic + 28, 0);
	put(basic + 32, 0);
	qt_check(!sn_chip_from_sfdp(id, basic, 64, NULL, &chip), "no erase: refused");
	/* Newer chips of Atmel and SST do not lock themselves at power-up. Their
	 * protection bits last, and the driver must not clear them. */
	put(basic + 28, good[7]);
	put(basic + 32, good[8]);
	qt_check(sn_chip_from_sfdp(adesto, basic, 64, NULL, &chip) && !(chip.flags & CHIP_VOLATILE) && chip.protect == 0x1c &&
		 sn_chip_from_sfdp(sst26, basic, 64, NULL, &chip) && !(chip.flags & CHIP_VOLATILE),
		 "AT25SF041 and SST26VF064B keep their protection");
	/* Whatever a chip says, the driver divides and allocates by it. */
	for (i = 0; i < 2000000; i++) {
		for (k = 0; k < 64; k++) {
			x = x * 1664525 + 1013904223;
			basic[k] = (uint8_t)(x >> 24);
			if (k < 8)
				four[k] = (uint8_t)(x >> 16);
		}
		if (i % 2) {
			basic[28] &= 0x1f;
			put(basic + 4, (1u << (x >> 5 & 31)) - 1);
		}
		if (!sn_chip_from_sfdp(id, basic, i % 3 ? 64 : 36, i % 5 ? NULL : four, &chip))
			continue;
		usable++;
		ok = ok && chip.size >= 65536 && !(chip.size & (chip.size - 1)) && chip.unit >= 4096 &&
		     chip.unit <= MAX_ERASE && chip.unit <= chip.size && !(chip.unit & (chip.unit - 1)) && chip.unit_op &&
		     (!chip.block_op || (chip.block > chip.unit && chip.block <= MAX_ERASE && chip.block <= chip.size)) &&
		     (chip.page == 64 || chip.page == 128 || chip.page == 256) && chip.read_op && chip.prog_op &&
		     (chip.address == 4) == (chip.size > 16 * MIB);
	}
	qt_check(ok && usable > 1000, "%u of 2000000 random tables are usable and lead to sane values", usable);
}

#define CHIP(n, model, bus, cs) "-drive", "if=none,format=raw,id=d" #n ",file={dir}/" #n ".img", \
	"-device", model ",bus=ssi." #bus ",cs=" #cs ",drive=d" #n

#define EVERY(id, errors, dev, ...) { .name = id, .board = &ast2600_evb, .devices = dev, .prepare = prepare, \
	.run = every_chip, .guest_errors = errors, .args = QT_LIST(__VA_ARGS__) }

#define ONE_EACH(id, errors, function, a, b, c, ...) { .name = id, .board = &ast2600_evb, \
	.devices = QT_DEVICES(&fmc, &spi1, &spi2), .prepare = prepare, .run = function, .guest_errors = errors, \
	.args = QT_LIST(CHIP(0, a, 0, 0), CHIP(1, b, 1, 0), CHIP(2, c, 2, 0), ##__VA_ARGS__) }

#define TRACE "-trace", "m25p80_command_decoded", "-trace", "m25p80_flash_erase", \
	"-trace", "m25p80_programming_zero_to_one", "-trace", "m25p80_complete_collecting"
#define TRACE_REASON "the log has the trace of the chips"

const struct qt_case qt_cases[] = {
	EVERY("chips-a", NULL, QT_DEVICES(&eeproms, &spi1, &spi2),
	      CHIP(0, "at25128a-nonjedec", 0, 0),
	      CHIP(1, "at25256a-nonjedec", 0, 1),
	      CHIP(2, "n25q512a13", 0, 2),
	      CHIP(3, "is25lp256", 1, 0),
	      CHIP(4, "is25wp256", 1, 1),
	      CHIP(5, "s25sl12801", 2, 0),
	      CHIP(6, "at25df641", 2, 1)),
	EVERY("chips-b", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mt25ql02g", 0, 0),
	      CHIP(1, "m25p10", 0, 1),
	      CHIP(2, "sst25wf512", 0, 2)),
	EVERY("chips-c", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mt25qu02g", 0, 0),
	      CHIP(1, "at25fs010", 0, 1),
	      CHIP(2, "sst25wf010", 0, 2),
	      CHIP(3, "w25x10", 1, 0),
	      CHIP(4, "m25p05", 1, 1)),
	EVERY("chips-d", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "s70fl01gs", 0, 0),
	      CHIP(1, "n25q032", 0, 1),
	      CHIP(2, "s25sl016a", 0, 2),
	      CHIP(3, "m25p40", 1, 0),
	      CHIP(4, "sst25wf020", 1, 1),
	      CHIP(5, "w25x20", 2, 0),
	      CHIP(6, "m45pe10", 2, 1)),
	EVERY("chips-e", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "s70fs01gs", 0, 0),
	      CHIP(1, "n25q032a13", 0, 1),
	      CHIP(2, "at26df161a", 0, 2),
	      CHIP(3, "w25x16", 1, 0),
	      CHIP(4, "is25lp080d", 1, 1),
	      CHIP(5, "sst25vf080b", 2, 0),
	      CHIP(6, "sst25wf080", 2, 1)),
	EVERY("chips-f", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mt25ql01g", 0, 0),
	      CHIP(1, "n25q256a13", 0, 1),
	      CHIP(2, "en25q64", 0, 2),
	      CHIP(3, "s25fl064k", 1, 0),
	      CHIP(4, "at25df321a", 1, 1),
	      CHIP(5, "is25wp032", 2, 0),
	      CHIP(6, "sst25vf032b", 2, 1)),
	EVERY("chips-g", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mt25qu01g", 0, 0),
	      CHIP(1, "w25q256", 0, 1),
	      CHIP(2, "gd25q64", 0, 2),
	      CHIP(3, "w25q64", 1, 0),
	      CHIP(4, "at26df321", 1, 1),
	      CHIP(5, "m25px32", 2, 0),
	      CHIP(6, "w25q32", 2, 1)),
	EVERY("chips-h", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mt35xu01g", 0, 0),
	      CHIP(1, "m25p128", 0, 1),
	      CHIP(2, "is25lp016d", 0, 2),
	      CHIP(3, "m25pe80", 1, 0),
	      CHIP(4, "at26f004", 1, 1),
	      CHIP(5, "sst25vf040b", 2, 0),
	      CHIP(6, "m25p20", 2, 1)),
	EVERY("chips-i", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mx66l1g45g", 0, 0),
	      CHIP(1, "s25fl129p0", 0, 1),
	      CHIP(2, "m25pe16", 0, 2),
	      CHIP(3, "m45pe80", 1, 0),
	      CHIP(4, "is25lq040b", 1, 1),
	      CHIP(5, "sst25wf040", 2, 0),
	      CHIP(6, "m25pe20", 2, 1)),
	EVERY("chips-j", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mx66u1g45g", 0, 0),
	      CHIP(1, "s25sl12800", 0, 1),
	      CHIP(2, "mx25l1606e", 0, 2),
	      CHIP(3, "mx25l8005", 1, 0),
	      CHIP(4, "mx25l4005a", 1, 1),
	      CHIP(5, "w25x40", 2, 0),
	      CHIP(6, "mx25l2005a", 2, 1)),
	EVERY("chips-k", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "n25q00", 0, 0),
	      CHIP(1, "mx25l12805d", 0, 1),
	      CHIP(2, "m25p64", 0, 2),
	      CHIP(3, "en25q32b", 1, 0),
	      CHIP(4, "160s33b", 1, 1),
	      CHIP(5, "w25q80", 2, 0),
	      CHIP(6, "s25sl004a", 2, 1)),
	EVERY("chips-l", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "n25q00a", 0, 0),
	      CHIP(1, "mx25l12855e", 0, 1),
	      CHIP(2, "m25px64", 0, 2),
	      CHIP(3, "m25p32", 1, 0),
	      CHIP(4, "m25p16", 1, 1),
	      CHIP(5, "w25q80bl", 2, 0),
	      CHIP(6, "at25df041a", 2, 1)),
	EVERY("chips-m", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "w25q01jvq", 0, 0),
	      CHIP(1, "n25q128", 0, 1),
	      CHIP(2, "mx25l6405d", 0, 2),
	      CHIP(3, "mx25l3205d", 1, 0),
	      CHIP(4, "m45pe16", 1, 1),
	      CHIP(5, "w25x80", 2, 0),
	      CHIP(6, "at25fs040", 2, 1)),
	EVERY("chips-n", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "s25fl512s", 0, 0),
	      CHIP(1, "n25q256a", 0, 1),
	      CHIP(2, "n25q128a11", 0, 2),
	      CHIP(3, "is25lp064", 1, 0),
	      CHIP(4, "w25x64", 1, 1),
	      CHIP(5, "is25lp032", 2, 0),
	      CHIP(6, "n25q032a11", 2, 1)),
	EVERY("chips-o", "the model of the at45db081d is no DataFlash and does not know its status command", QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "s25fs512s", 0, 0),
	      CHIP(1, "n25q256a11", 0, 1),
	      CHIP(2, "640s33b", 0, 2),
	      CHIP(3, "is25wp064", 1, 0),
	      CHIP(4, "320s33b", 1, 1),
	      CHIP(5, "w25q32dw", 2, 0),
	      CHIP(6, "at45db081d", 2, 1)),
	EVERY("chips-p", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mt25ql512ab", 0, 0),
	      CHIP(1, "n25q512ax3", 0, 1),
	      CHIP(2, "n25q128a13", 0, 2),
	      CHIP(3, "n25q064", 1, 0),
	      CHIP(4, "s25sl032a", 1, 1),
	      CHIP(5, "s25fl016k", 2, 0),
	      CHIP(6, "s25sl008a", 2, 1)),
	EVERY("chips-q", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mx66l51235f", 0, 0),
	      CHIP(1, "w25q512jv", 0, 1),
	      CHIP(2, "s25fl129p1", 0, 2),
	      CHIP(3, "n25q064a13", 1, 0),
	      CHIP(4, "s25sl032p", 1, 1),
	      CHIP(5, "sst25vf016b", 2, 0),
	      CHIP(6, "at26df081a", 2, 1)),
	EVERY("chips-r", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "mx66u51235f", 0, 0),
	      CHIP(1, "s25fl256s0", 0, 1),
	      CHIP(2, "en25p64", 0, 2),
	      CHIP(3, "n25q064a11", 1, 0),
	      CHIP(4, "en25p32", 1, 1),
	      CHIP(5, "w25x32", 2, 0),
	      CHIP(6, "m25p80", 2, 1)),
	EVERY("chips-s", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "n25q512a", 0, 0),
	      CHIP(1, "mx25l25655e", 0, 1),
	      CHIP(2, "mx25l25635e", 0, 2),
	      CHIP(3, "is25lp128", 1, 0),
	      CHIP(4, "s25sl064a", 1, 1),
	      CHIP(5, "en25f32", 2, 0),
	      CHIP(6, "m25px32-s0", 2, 1)),
	EVERY("chips-t", NULL, QT_DEVICES(&fmc, &spi1, &spi2),
	      CHIP(0, "n25q512a11", 0, 0),
	      CHIP(1, "s25fl256s1", 0, 1),
	      CHIP(2, "mx25l25635f", 0, 2),
	      CHIP(3, "is25wp128", 1, 0),
	      CHIP(4, "s25sl064p", 1, 1),
	      CHIP(5, "gd25q32", 2, 0),
	      CHIP(6, "m25px32-s1", 2, 1)),
	{ .name = "sabrelite", .board = &sabrelite, .devices = QT_DEVICES(&ecspi1), .prepare = prepare,
	  .run = every_chip, .args = QT_LIST("-drive", "if=mtd,format=raw,file={dir}/0.img") },
	{ .name = "list", .board = &ast2600_evb, .devices = QT_DEVICES(&fmc), .run = list, .args = QT_LIST(NULL) },
	ONE_EACH("protect", "a write to a protected chip is what it tests", protect, "w25q80bl", "sst25vf016b", "at25df041a"),
	ONE_EACH("modes", NULL, modes, "n25q256a", "w25q256", "mx25l25635e"),
	ONE_EACH("commands", TRACE_REASON, commands, "w25q80bl", "sst25vf016b", "w25q512jv", TRACE),
	ONE_EACH("errors", TRACE_REASON " and commands that they lack", errors, "w25q80bl", "n25q256a", "s25fl129p1", TRACE),
	{ .name = "power", .board = &ast2600_evb, .devices = QT_DEVICES(&eeproms, &spi1, &spi2), .prepare = prepare,
	  .run = power,
	  .args = QT_LIST(CHIP(0, "at25128a-nonjedec", 0, 0), CHIP(1, "n25q256a", 1, 0), CHIP(2, "s25fl129p1", 2, 0)) },
	{ .name = "controller", .board = &sabrelite, .devices = QT_DEVICES(&ecspi1), .prepare = prepare,
	  .run = controller, .args = QT_LIST("-drive", "if=mtd,format=raw,file={dir}/0.img") },
	{ .name = "refused", .board = &ast2600_evb, .devices = QT_DEVICES(&fmc, &no_eeprom), .prepare = prepare,
	  .run = refused, .args = QT_LIST(CHIP(0, "w25q80bl", 0, 0)) },
	{ .name = "unbind", .board = &ast2600_evb, .devices = QT_DEVICES(&fmc), .prepare = prepare, .run = cut_short,
	  .args = QT_LIST(CHIP(0, "mt25ql512ab", 0, 0), CHIP(1, "n25q032", 0, 1)) },
	{ .name = "sfdp", .board = &ast2600_evb, .devices = QT_DEVICES(&fmc), .run = sfdp, .args = QT_LIST(NULL) },
	{0}
};
