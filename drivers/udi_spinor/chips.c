/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The chips that are older than SFDP or say too little in it, and the parser
 * for all others. */
#define UDI_VERSION 0x101
#include <udi.h>
#include "spinor.h"

/* ---- by ID ------------------------------------------------------------------ */

#define E4K	0x01		/* C_SE4K erases 4 KiB anywhere in the chip */
#define OPS4	0x02
#define MODE4	0x04
#define AAI	0x08
#define ONLY4K	0x10		/* and no large erase */

/*
 * The third byte of most IDs is the size, but not of all. ext are the bytes
 * after the third that tell apart chips with the same first three. An entry
 * without any stands for all others.
 *
 * E4K is left out where an ID also belongs to variants that erase 4 KiB only
 * in some sectors or not at all.
 */
typedef struct {
	udi_ubit32_t	id;
	udi_ubit32_t	ext;
	udi_ubit8_t	ext_size;
	udi_ubit8_t	size, block;	/* powers of 2 */
	udi_ubit8_t	flags;
	const char	*name;
} known_t;

static const known_t known[] = {
	/* Atmel, Adesto */
	{ 0x1f0400, 0, 0, 19, 16, E4K, "AT26F004" },
	{ 0x1f2500, 0, 0, 20, 16, 0, "AT45DB081D" },	/* see the driver */
	{ 0x1f4401, 0, 0, 19, 16, E4K, "AT25DF041A" },
	{ 0x1f4501, 0, 0, 20, 16, E4K, "AT26DF081A" },
	{ 0x1f4601, 0, 0, 21, 16, E4K, "AT26DF161A" },
	{ 0x1f4700, 0, 0, 22, 16, E4K, "AT26DF321" },
	{ 0x1f4701, 0, 0, 22, 16, E4K, "AT25DF321A" },
	{ 0x1f4800, 0, 0, 23, 16, E4K, "AT25DF641" },
	{ 0x1f6601, 0, 0, 17, 15, E4K, "AT25FS010" },
	{ 0x1f6604, 0, 0, 19, 16, E4K, "AT25FS040" },
	/* EON */
	{ 0x1c2016, 0, 0, 22, 16, 0, "EN25P32" },
	{ 0x1c2017, 0, 0, 23, 16, 0, "EN25P64" },
	{ 0x1c3016, 0, 0, 22, 16, 0, "EN25Q32B" },
	{ 0x1c3017, 0, 0, 23, 16, E4K, "EN25Q64" },
	{ 0x1c3116, 0, 0, 22, 16, E4K, "EN25F32" },
	/* GigaDevice */
	{ 0xc84016, 0, 0, 22, 16, E4K, "GD25Q32" },
	{ 0xc84017, 0, 0, 23, 16, E4K, "GD25Q64" },
	/* Intel, Numonyx S33 */
	{ 0x898911, 0, 0, 21, 16, 0, "160S33B" },
	{ 0x898912, 0, 0, 22, 16, 0, "320S33B" },
	{ 0x898913, 0, 0, 23, 16, 0, "640S33B" },
	/* ISSI */
	{ 0x9d4013, 0, 0, 19, 16, E4K, "IS25LQ040B" },
	{ 0x9d6014, 0, 0, 20, 16, E4K, "IS25LP080D" },
	{ 0x9d6015, 0, 0, 21, 16, E4K, "IS25LP016D" },
	{ 0x9d6016, 0, 0, 22, 16, E4K, "IS25LP032" },
	{ 0x9d6017, 0, 0, 23, 16, E4K, "IS25LP064" },
	{ 0x9d6018, 0, 0, 24, 16, E4K, "IS25LP128" },
	{ 0x9d6019, 0, 0, 25, 16, E4K | OPS4, "IS25LP256" },
	{ 0x9d7016, 0, 0, 22, 16, E4K, "IS25WP032" },
	{ 0x9d7017, 0, 0, 23, 16, E4K, "IS25WP064" },
	{ 0x9d7018, 0, 0, 24, 16, E4K, "IS25WP128" },
	/* Macronix */
	{ 0xc22012, 0, 0, 18, 16, E4K, "MX25L2005A" },
	{ 0xc22013, 0, 0, 19, 16, E4K, "MX25L4005A" },
	{ 0xc22014, 0, 0, 20, 16, 0, "MX25L8005" },
	{ 0xc22015, 0, 0, 21, 16, E4K, "MX25L1606E" },
	{ 0xc22016, 0, 0, 22, 16, 0, "MX25L3205D" },
	{ 0xc22017, 0, 0, 23, 16, 0, "MX25L6405D" },
	{ 0xc22018, 0, 0, 24, 16, 0, "MX25L12805D" },
	{ 0xc2201a, 0, 0, 26, 16, E4K | OPS4, "MX66L51235F" },
	{ 0xc22618, 0, 0, 24, 16, 0, "MX25L12855E" },
	{ 0xc22619, 0, 0, 25, 16, MODE4, "MX25L25655E" },
	{ 0xc2253a, 0, 0, 26, 16, E4K | OPS4, "MX66U51235F" },
	{ 0xc2253b, 0, 0, 27, 16, E4K | OPS4, "MX66U1G45G" },
	/* Micron, Numonyx, ST */
	{ 0x202010, 0, 0, 16, 15, 0, "M25P05" },
	{ 0x202011, 0, 0, 17, 15, 0, "M25P10" },
	{ 0x202012, 0, 0, 18, 16, 0, "M25P20" },
	{ 0x202013, 0, 0, 19, 16, 0, "M25P40" },
	{ 0x202014, 0, 0, 20, 16, 0, "M25P80" },
	{ 0x202015, 0, 0, 21, 16, 0, "M25P16" },
	{ 0x202016, 0, 0, 22, 16, 0, "M25P32" },
	{ 0x202017, 0, 0, 23, 16, 0, "M25P64" },
	{ 0x202018, 0, 0, 24, 18, 0, "M25P128" },
	{ 0x204011, 0, 0, 17, 16, 0, "M45PE10" },
	{ 0x204014, 0, 0, 20, 16, 0, "M45PE80" },
	{ 0x204015, 0, 0, 21, 16, 0, "M45PE16" },
	{ 0x206316, 0, 0, 22, 16, E4K, "M25PX32-S1" },
	{ 0x207116, 0, 0, 22, 16, E4K, "M25PX32" },
	{ 0x207117, 0, 0, 23, 16, 0, "M25PX64" },
	{ 0x207316, 0, 0, 22, 16, E4K, "M25PX32-S0" },
	{ 0x208012, 0, 0, 18, 16, 0, "M25PE20" },
	{ 0x208014, 0, 0, 20, 16, 0, "M25PE80" },
	{ 0x208015, 0, 0, 21, 16, E4K, "M25PE16" },
	{ 0x20ba16, 0, 0, 22, 16, 0, "N25Q032A 3V" },
	{ 0x20ba17, 0, 0, 23, 16, 0, "N25Q064A 3V" },
	{ 0x20ba18, 0, 0, 24, 16, 0, "N25Q128A 3V" },
	{ 0x20ba19, 0, 0, 25, 16, E4K | MODE4, "N25Q256A 3V" },
	{ 0x20ba20, 0, 0, 26, 16, E4K | MODE4, "N25Q512A, MT25QL512" },
	{ 0x20ba21, 0, 0, 27, 16, E4K | MODE4, "N25Q00A 3V, MT25QL01G" },
	{ 0x20ba22, 0, 0, 28, 16, E4K | MODE4, "MT25QL02G" },
	{ 0x20bb16, 0, 0, 22, 16, E4K, "N25Q032A 1.8V" },
	{ 0x20bb17, 0, 0, 23, 16, E4K, "N25Q064A 1.8V" },
	{ 0x20bb18, 0, 0, 24, 16, E4K, "N25Q128A 1.8V" },
	{ 0x20bb19, 0, 0, 25, 16, E4K | MODE4, "N25Q256A 1.8V" },
	{ 0x20bb20, 0, 0, 26, 16, E4K | MODE4, "N25Q512A 1.8V" },
	{ 0x20bb21, 0, 0, 27, 16, E4K | MODE4, "N25Q00A 1.8V, MT25QU01G" },
	{ 0x20bb22, 0, 0, 28, 16, E4K | MODE4, "MT25QU02G" },
	{ 0x2c5b1b, 0, 0, 27, 17, E4K | OPS4, "MT35XU01G" },
	/* SST */
	{ 0xbf2501, 0, 0, 16, 16, E4K | ONLY4K | AAI, "SST25WF512" },
	{ 0xbf2502, 0, 0, 17, 16, E4K | ONLY4K | AAI, "SST25WF010" },
	{ 0xbf2503, 0, 0, 18, 16, E4K | ONLY4K | AAI, "SST25WF020" },
	{ 0xbf2504, 0, 0, 19, 16, E4K | ONLY4K | AAI, "SST25WF040" },
	{ 0xbf2505, 0, 0, 20, 16, E4K | AAI, "SST25WF080" },
	{ 0xbf2541, 0, 0, 21, 16, E4K | AAI, "SST25VF016B" },
	{ 0xbf254a, 0, 0, 22, 16, E4K | AAI, "SST25VF032B" },
	{ 0xbf258d, 0, 0, 19, 16, E4K | AAI, "SST25VF040B" },
	{ 0xbf258e, 0, 0, 20, 16, E4K | AAI, "SST25VF080B" },
	/* Spansion, Cypress. The -P and -S chips erase 4 KiB in a few sectors
	 * at one end only. */
	{ 0x010212, 0, 0, 19, 16, 0, "S25SL004A" },
	{ 0x010213, 0, 0, 20, 16, 0, "S25SL008A" },
	{ 0x010214, 0, 0, 21, 16, 0, "S25SL016A" },
	{ 0x010215, 0, 0, 22, 16, 0, "S25SL032A" },
	{ 0x010215, 0x4d00, 2, 22, 16, 0, "S25FL032P" },
	{ 0x010216, 0, 0, 23, 16, 0, "S25SL064A" },
	{ 0x010216, 0x4d00, 2, 23, 16, 0, "S25FL064P" },
	{ 0x010219, 0x4d00, 2, 25, 18, OPS4, "S25FL256S, 256K" },
	{ 0x010219, 0x4d01, 2, 25, 16, OPS4, "S25FL256S, 64K" },
	{ 0x010220, 0x4d0080, 3, 26, 18, OPS4, "S25FL512S" },
	{ 0x010220, 0x4d0081, 3, 26, 18, OPS4, "S25FS512S" },
	{ 0x010221, 0x4d0080, 3, 27, 18, OPS4, "S70FL01GS" },
	{ 0x010221, 0x4d0081, 3, 27, 18, OPS4, "S70FS01GS" },
	{ 0x012018, 0x0300, 2, 24, 18, 0, "S25FL128P, 256K" },
	{ 0x012018, 0x0301, 2, 24, 16, 0, "S25FL128P, 64K" },
	{ 0x012018, 0x4d00, 2, 24, 18, 0, "S25FL129P, 256K" },
	{ 0x012018, 0x4d01, 2, 24, 16, 0, "S25FL129P, 64K" },
	/* Winbond */
	{ 0xef3011, 0, 0, 17, 16, E4K, "W25X10" },
	{ 0xef3012, 0, 0, 18, 16, E4K, "W25X20" },
	{ 0xef3013, 0, 0, 19, 16, E4K, "W25X40" },
	{ 0xef3014, 0, 0, 20, 16, E4K, "W25X80" },
	{ 0xef3015, 0, 0, 21, 16, E4K, "W25X16" },
	{ 0xef3016, 0, 0, 22, 16, E4K, "W25X32" },
	{ 0xef3017, 0, 0, 23, 16, E4K, "W25X64" },
	{ 0xef4014, 0, 0, 20, 16, E4K, "W25Q80BL" },
	{ 0xef4015, 0, 0, 21, 16, E4K, "W25Q16, S25FL016K" },
	{ 0xef4016, 0, 0, 22, 16, E4K, "W25Q32" },
	{ 0xef4017, 0, 0, 23, 16, E4K, "W25Q64, S25FL064K" },
	{ 0xef5014, 0, 0, 20, 16, E4K, "W25Q80BW" },
	{ 0xef6016, 0, 0, 22, 16, E4K, "W25Q32DW" }
};
#define N_KNOWN	(sizeof known / sizeof known[0])

/* What a maker's chips have in common. */
static void
maker(const udi_ubit8_t *id, sn_chip_t *chip)
{
	chip->protect = 0x1c;		/* BP0 to BP2, nearly everywhere */
	switch (id[0]) {
	case 0x01:
		chip->protect = id[3] == 0x03 ? 0x3c : 0x1c;
		if (id[3] == 0x4d)
			chip->flags |= CHIP_SRERR;
		break;
	case 0x1f:
		/* The AT26 and AT25DF families have a lock for each sector, set
		 * at power-up, and bit 4 is the WP# pin. Others, such as the
		 * AT25SF, keep the usual bits, which are not ours to clear. */
		if (id[1] == 0x04 || (id[1] >= 0x44 && id[1] <= 0x48)) {
			chip->protect = 0x0c;
			chip->flags |= CHIP_VOLATILE;
		}
		break;
	case 0x20:
		if (id[1] != 0xba && id[1] != 0xbb)
			break;
		/* FALLTHROUGH */
	case 0x2c:
		chip->protect = 0x5c;	/* bit 5 chooses the end */
		chip->flags |= CHIP_FSR;
		break;
	case 0x89:
		if (id[1] == 0x89)
			chip->flags |= CHIP_VOLATILE;
		break;
	case 0xbf:
		chip->protect = 0x3c;
		if (id[1] == 0x25)	/* not the SST26 */
			chip->flags |= CHIP_VOLATILE;
		break;
	case 0x1c:
	case 0x9d:
	case 0xc2:
		chip->protect = 0x3c;	/* bit 6 enables 4 data lines */
		break;
	case 0xc8:
		chip->protect = 0x7c;
		break;
	case 0xef:
		if (chip->size > 0x1000000UL)
			chip->protect = 0x3c;
		break;
	default:
		break;
	}
}

/* The commands that follow from the number of address bytes. */
static void
addressing(sn_chip_t *chip)
{
	chip->read_op = C_READ;
	chip->prog_op = C_PP;
	chip->address = 3;
	if (chip->size <= 0x1000000UL)
		chip->flags &= (udi_ubit16_t)~(CHIP_4OPS | CHIP_4MODE);
	else
		chip->address = 4;
	if (chip->flags & CHIP_4OPS) {
		chip->read_op = C_READ4;
		chip->prog_op = C_PP4;
	}
}

static udi_ubit8_t
erase4(udi_ubit8_t op)
{
	switch (op) {
	case C_SE4K:
		return C_SE4K4;
	case C_BE32K:
		return C_BE32K4;
	case C_BE:
		return C_BE4;
	default:
		return 0;
	}
}

static void
clear(sn_chip_t *chip)
{
	static const sn_chip_t none;

	*chip = none;
}

int
sn_chip_from_id(const udi_ubit8_t *id, sn_chip_t *chip)
{
	udi_ubit32_t jedec = (udi_ubit32_t)id[0] << 16 | (udi_ubit32_t)id[1] << 8 | id[2];
	udi_ubit32_t two = (udi_ubit32_t)id[3] << 8 | id[4], three = two << 8 | id[5];
	const known_t *k = NULL;
	unsigned i;

	for (i = 0; i < N_KNOWN; i++) {
		if (known[i].id != jedec ||
		    (known[i].ext_size == 2 && known[i].ext != two) ||
		    (known[i].ext_size == 3 && known[i].ext != three))
			continue;
		if (k == NULL || known[i].ext_size > k->ext_size)
			k = &known[i];
	}
	if (k == NULL)
		return 0;
	clear(chip);
	chip->name = k->name;
	chip->size = (udi_ubit32_t)1 << k->size;
	chip->page = 256;
	chip->unit = (udi_ubit32_t)1 << k->block;
	chip->unit_op = C_BE;
	if (k->flags & E4K) {
		if (!(k->flags & ONLY4K)) {
			chip->block = chip->unit;
			chip->block_op = C_BE;
		}
		chip->unit = 4096;
		chip->unit_op = C_SE4K;
	}
	if (k->flags & OPS4)
		chip->flags |= CHIP_4OPS;
	if (k->flags & MODE4)
		chip->flags |= CHIP_4MODE;
	if (k->flags & AAI)
		chip->flags |= CHIP_AAI;
	maker(id, chip);
	addressing(chip);
	if (chip->flags & CHIP_4OPS) {
		chip->unit_op = erase4(chip->unit_op);
		chip->block_op = erase4(chip->block_op);
	}
	return 1;
}

/* ---- by name ------------------------------------------------------------------ */

static int
same(const char *a, const char *b)
{
	while (*a != '\0' && *a == *b)
		a++, b++;
	return *a == *b;
}

int
sn_chip_from_name(const char *compatible, sn_chip_t *chip)
{
	clear(chip);
	if (same(compatible, "atmel,at25128")) {
		chip->name = "AT25128";
		chip->size = 0x4000;
	} else if (same(compatible, "atmel,at25256")) {
		chip->name = "AT25256";
		chip->size = 0x8000;
	} else {
		return 0;
	}
	chip->page = 64;
	chip->address = 2;
	chip->read_op = C_READ;
	chip->prog_op = C_PP;
	chip->protect = 0x0c;
	chip->flags = CHIP_EEPROM;
	return 1;
}

/* ---- by SFDP -------------------------------------------------------------------- */

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8 | (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

int
sn_sfdp_head(const udi_ubit8_t *head, sn_sfdp_t *where)
{
	unsigned i, n = head[6] + 1U, minor = 0;

	where->basic = where->four = 0;
	where->basic_size = 0;
	/* 50444653h is "SFDP". Another major version would mean other tables. */
	if (le32(head) != 0x50444653UL || head[5] != 1)
		return 0;
	if (n > (SFDP_HEAD - 8) / 8)
		n = (SFDP_HEAD - 8) / 8;
	for (i = 0; i < n; i++) {
		const udi_ubit8_t *p = head + 8 + 8 * i;
		unsigned id = (unsigned)p[7] << 8 | p[0], words = p[3];
		udi_ubit32_t at = le32(p + 4) & 0xffffffUL;

		/* The first header belongs to the basic table, with an ID of 0
		 * in the first edition. A newer version may follow. */
		if ((id == 0xff00 || (i == 0 && p[0] == 0)) && p[2] == 1 && words >= 9 &&
		    at != 0 && (where->basic == 0 || p[1] >= minor)) {
			where->basic = at;
			where->basic_size = (udi_ubit8_t)(words > SFDP_BASIC / 4 ? SFDP_BASIC : words * 4);
			minor = p[1];
		} else if (id == 0xff84 && p[2] == 1 && words >= 2) {
			where->four = at;
		}
	}
	return where->basic != 0;
}

int
sn_chip_from_sfdp(const udi_ubit8_t *id, const udi_ubit8_t *basic, unsigned basic_size,
		  const udi_ubit8_t *four, sn_chip_t *chip)
{
	udi_ubit32_t w1 = le32(basic), density = le32(basic + 4), enter = 0, four1 = 0;
	unsigned i;

	clear(chip);
	/* The size in bits less 1, or a power of 2 */
	if (density & 0x80000000UL) {
		density &= 0x7fffffffUL;
		if (density < 19 || density > 33)
			return 0;
		chip->size = (udi_ubit32_t)1 << (density - 3);
	} else {
		if ((density & 7) != 7)
			return 0;
		chip->size = density / 8 + 1;
	}
	if (chip->size < 0x10000UL || (chip->size & (chip->size - 1)) != 0)
		return 0;
	chip->flags = CHIP_SFDP;
	chip->page = 256;
	if (basic_size >= 44) {
		unsigned page = basic[40] >> 4;

		if (page < 6)
			return 0;
		if (page < 8)
			chip->page = (udi_ubit16_t)(1U << page);
	}
	if (basic_size >= 64)
		enter = le32(basic + 60) >> 24;
	if (four != NULL)
		four1 = le32(four);
	if (chip->size > 0x1000000UL) {
		/* Reading and programming with 4 address bytes: either the table
		 * says so, or the bit for the usual set of commands. */
		if (four != NULL ? (four1 & 0x41) == 0x41 : (enter & 0x20) != 0)
			chip->flags |= CHIP_4OPS;
		else if (enter != 0 ? (enter & 0x03) != 0 : (w1 >> 17 & 3) == 1)
			chip->flags |= CHIP_4MODE;
		else
			return 0;
	}
	/* Up to four erase commands. Take the smallest and the largest. */
	for (i = 0; i < 4; i++) {
		unsigned power = basic[28 + 2 * i];
		udi_ubit8_t op = basic[29 + 2 * i];
		udi_ubit32_t size;

		if (power < 12 || power > 18 || op == 0 || op == 0xff)
			continue;
		size = (udi_ubit32_t)1 << power;
		if (size > chip->size)
			continue;
		if (chip->flags & CHIP_4OPS) {
			if (four == NULL)
				op = erase4(op);
			else
				op = (udi_ubit8_t)(four1 >> (9 + i) & 1 ? four[4 + i] : 0);
			if (op == 0 || op == 0xff)
				continue;
		}
		if (chip->unit == 0 || size < chip->unit) {
			chip->unit = size;
			chip->unit_op = op;
		}
		if (size > chip->block) {
			chip->block = size;
			chip->block_op = op;
		}
	}
	if (chip->unit == 0)
		return 0;
	if (chip->block == chip->unit) {
		chip->block = 0;
		chip->block_op = 0;
	}
	maker(id, chip);
	addressing(chip);
	return 1;
}
