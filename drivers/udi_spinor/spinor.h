/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the driver knows about a flash chip, and how it finds that out from
 * the chip's ID and its SFDP tables. The functions are pure. */
#ifndef SPINOR_H
#define SPINOR_H

/* Commands */
#define C_WRSR		0x01	/* write status */
#define C_PP		0x02	/* program up to a page. EEPROMs: write */
#define C_READ		0x03
#define C_WRDI		0x04	/* write disable. SST: leave AAI, too */
#define C_RDSR		0x05
#define C_WREN		0x06
#define C_PP4		0x12	/* with 4 address bytes */
#define C_READ4		0x13
#define C_SE4K		0x20
#define C_SE4K4		0x21
#define C_CLSR		0x30	/* Spansion: clear the error bits */
#define C_CLFSR		0x50	/* Micron: clear the flag status */
#define C_BE32K		0x52
#define C_RDSFDP	0x5a
#define C_BE32K4	0x5c
#define C_RDFSR		0x70	/* Micron: flag status */
#define C_RDID		0x9f
#define C_RES		0xab	/* leave deep power-down */
#define C_AAI		0xad	/* SST: program two bytes and go on */
#define C_EN4B		0xb7	/* 4 address bytes in all commands */
#define C_WREAR		0xc5	/* the address bits above 24 */
#define C_AT45SR	0xd7	/* DataFlash status */
#define C_BE		0xd8	/* erase a block */
#define C_BE4		0xdc
#define C_EX4B		0xe9

#define SR_BUSY		0x01
#define SR_WEL		0x02
#define SR_LOCK		0x80	/* the status register is write-protected */
#define SR_E_ERR	0x20	/* Spansion */
#define SR_P_ERR	0x40
#define FSR_READY	0x80
#define FSR_ERRORS	0x32	/* erase, program, protected */
#define FSR_4BYTE	0x01

#define ID_SIZE		6
#define MAX_ERASE	0x40000UL	/* the largest unit */

/* sn_chip_t.flags */
#define CHIP_4OPS	0x0001	/* commands with 4 address bytes */
#define CHIP_4MODE	0x0002	/* a mode with 4 address bytes */
#define CHIP_AAI	0x0004	/* programs two bytes at a time (C_AAI) */
#define CHIP_FSR	0x0008	/* C_RDFSR says ready and failed */
#define CHIP_SRERR	0x0010	/* SR_E_ERR and SR_P_ERR */
#define CHIP_VOLATILE	0x0020	/* write-protected at each power-up */
#define CHIP_EEPROM	0x0080	/* no ID and no erase */
#define CHIP_SFDP	0x0100	/* described by its own tables */

typedef struct {
	const char	*name;		/* NULL: only its ID is known */
	udi_ubit32_t	size;		/* bytes */
	udi_ubit32_t	unit, block;	/* the small and the large erase */
	udi_ubit8_t	unit_op, block_op;	/* block_op 0: no large one */
	udi_ubit8_t	read_op, prog_op;
	udi_ubit8_t	address;	/* bytes */
	udi_ubit8_t	protect;	/* status bits that protect something */
	udi_ubit16_t	page;
	udi_ubit16_t	flags;
} sn_chip_t;

/* Look the ID up. 0 if the table does not have it. */
int sn_chip_from_id(const udi_ubit8_t *id, sn_chip_t *chip);

/* The two EEPROMs, by their device tree names. */
int sn_chip_from_name(const char *compatible, sn_chip_t *chip);

/* The start of the SFDP area: its header and up to 8 parameter headers. */
#define SFDP_HEAD	72
#define SFDP_BASIC	64	/* bytes of the basic table that count */
#define SFDP_FOUR	8	/* the whole 4-byte address table */
typedef struct {
	udi_ubit32_t	basic, four;	/* addresses, four is 0 without one */
	udi_ubit8_t	basic_size;	/* bytes, at most SFDP_BASIC */
} sn_sfdp_t;
int sn_sfdp_head(const udi_ubit8_t *head, sn_sfdp_t *where);

/* four is NULL if there is no such table. 0 if this driver cannot use the
 * chip or the tables make no sense. */
int sn_chip_from_sfdp(const udi_ubit8_t *id, const udi_ubit8_t *basic,
		      unsigned basic_size, const udi_ubit8_t *four,
		      sn_chip_t *chip);

#endif
