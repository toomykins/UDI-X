/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_nvdimm/nfit.h -- the NVDIMM Firmware Interface Table (ACPI 6.5,
 * 5.2.25) as far as udi_nvdimm needs it: which ranges of physical memory are
 * persistent, and in what state the modules behind them are.
 *
 * nfit_parse() makes no calls outside this file and trusts no length in the
 * table. Include <udi.h> first.
 */
#ifndef NFIT_H
#define NFIT_H

#define NFIT_HEADER	40		/* of the table, before the structures */
#define NFIT_RANGES	5		/* that a host can publish, see nvdimm.c */

/* range.state, the NVDIMM State Flags of all modules of the range together */
#define NFIT_SAVE_FAILED	0x0001
#define NFIT_RESTORE_FAILED	0x0002
#define NFIT_FLUSH_FAILED	0x0004
#define NFIT_NOT_ARMED		0x0008	/* writes will not survive */
#define NFIT_MAP_FAILED		0x0040	/* nothing is at the address */

/* nfit.caps, Platform Capabilities: what still reaches the module when the
 * power fails */
#define NFIT_CAP_CPU_CACHE	0x00000001UL
#define NFIT_CAP_MEM_CTRL	0x00000002UL

typedef struct {
	udi_ubit32_t	base_lo, base_hi;
	udi_ubit32_t	size_lo, size_hi;
	udi_ubit16_t	index;		/* the table's name for the range */
	udi_ubit16_t	state;
	udi_ubit16_t	modules;	/* 0: the table names none */
	udi_ubit16_t	vendor;		/* of the first module, as in its SPD */
	udi_ubit32_t	serial;		/* and its serial number, or 0 */
} nfit_range_t;

typedef struct {
	int		n_ranges;	/* persistent ranges, in table order */
	int		n_more;		/* and those beyond NFIT_RANGES */
	udi_ubit32_t	caps;
	udi_boolean_t	have_caps;	/* the table says so at all */
	udi_boolean_t	have_hints;	/* Flush Hint Address structures */
	nfit_range_t	range[NFIT_RANGES];
} nfit_t;

/* The length in the header of a table, or 0 if it is not an NFIT. */
udi_ubit32_t	nfit_length(const udi_ubit8_t *header);

/* NULL, or what is wrong with the table of `size' bytes. */
const char	*nfit_parse(const udi_ubit8_t *table, udi_ubit32_t size, nfit_t *nfit);

/* NULL, or why a range of a sound table cannot be used. */
const char	*nfit_range_problem(const nfit_t *nfit, int n);

#endif
