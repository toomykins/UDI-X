/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See nfit.h. Offsets are those of ACPI 6.5, 5.2.25. */
#define UDI_VERSION	0x101
#include <udi.h>

#include "nfit.h"

/* structure types, and the bytes of each that are read here */
#define T_RANGE		0
#define T_RANGE_LEN	56		/* 64 with a Location Cookie */
#define T_MODULE	1
#define T_MODULE_LEN	48
#define T_CONTROL	4
#define T_CONTROL_LEN	32		/* 80 with block windows */
#define T_HINTS		6
#define T_CAPS		7
#define T_CAPS_LEN	16

/* 66F0D379-B4F3-4074-AC43-0D3318B78CDB, byte addressable persistent memory */
static const udi_ubit8_t pmem_type[16] = {
	0x79, 0xD3, 0xF0, 0x66, 0xF3, 0xB4, 0x74, 0x40,
	0xAC, 0x43, 0x0D, 0x33, 0x18, 0xB7, 0x8C, 0xDB
};

static udi_ubit32_t
le16(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8;
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return le16(p) | le16(p + 2) << 16;
}

udi_ubit32_t
nfit_length(const udi_ubit8_t *h)
{
	if (h[0] != 'N' || h[1] != 'F' || h[2] != 'I' || h[3] != 'T')
		return 0;
	return le32(h + 4);
}

static udi_boolean_t
is_pmem(const udi_ubit8_t *s)
{
	int i;

	for (i = 0; i < 16; i++)
		if (s[16 + i] != pmem_type[i])
			return FALSE;
	return TRUE;
}

static void
add_range(nfit_t *nfit, const udi_ubit8_t *s)
{
	nfit_range_t *r;

	if (nfit->n_ranges == NFIT_RANGES) {
		nfit->n_more++;
		return;
	}
	r = &nfit->range[nfit->n_ranges++];
	r->index = (udi_ubit16_t)le16(s + 4);
	r->base_lo = le32(s + 32);
	r->base_hi = le32(s + 36);
	r->size_lo = le32(s + 40);
	r->size_hi = le32(s + 44);
}

/* The Control Region of a module has its vendor and serial number. */
static void
identify(const udi_ubit8_t *table, udi_ubit32_t size, udi_ubit32_t control,
	 nfit_range_t *r)
{
	udi_ubit32_t at, len;

	for (at = NFIT_HEADER; control != 0 && at < size; at += len) {
		len = le16(table + at + 2);
		if (le16(table + at) == T_CONTROL && len >= T_CONTROL_LEN &&
		    le16(table + at + 4) == control) {
			r->vendor = (udi_ubit16_t)le16(table + at + 6);
			r->serial = le32(table + at + 24);
			return;
		}
	}
}

/* An interleaved range has several modules. One that fails spoils it all. */
static void
add_module(const udi_ubit8_t *table, udi_ubit32_t size, const udi_ubit8_t *s,
	   nfit_t *nfit)
{
	udi_ubit32_t index = le16(s + 12);
	nfit_range_t *r;

	for (r = nfit->range; r < nfit->range + nfit->n_ranges; r++) {
		if (index == 0 || r->index != index)
			continue;
		r->state |= (udi_ubit16_t)le16(s + 44);
		if (r->modules++ == 0)
			identify(table, size, le16(s + 14), r);
	}
}

const char *
nfit_parse(const udi_ubit8_t *table, udi_ubit32_t size, nfit_t *nfit)
{
	udi_ubit32_t at, len, type;
	const udi_ubit8_t *s;
	udi_ubit8_t sum = 0;

	udi_memset(nfit, 0, sizeof *nfit);
	if (size < NFIT_HEADER || nfit_length(table) != size)
		return "no NFIT, or its length is wrong";
	for (at = 0; at < size; at++)
		sum = (udi_ubit8_t)(sum + table[at]);
	if (sum != 0)
		return "bad checksum";

	/* Ranges first: the order of the structures is free. This pass also
	 * makes sure that the next one and identify() stay in the table. */
	for (at = NFIT_HEADER; at < size; at += len) {
		s = table + at;
		if (size - at < 4 || (len = le16(s + 2)) < 4 || len > size - at)
			return "a structure is not within the table";
		type = le16(s);
		if ((type == T_RANGE && len < T_RANGE_LEN) ||
		    (type == T_MODULE && len < T_MODULE_LEN) ||
		    (type == T_CONTROL && len < T_CONTROL_LEN) ||
		    (type == T_CAPS && len < T_CAPS_LEN))
			return "a structure is too short";
		if (type == T_RANGE && is_pmem(s))
			add_range(nfit, s);
		if (type == T_HINTS)
			nfit->have_hints = TRUE;
		if (type == T_CAPS) {
			/* byte 4 is the number of the highest valid bit */
			nfit->have_caps = TRUE;
			nfit->caps = le32(s + 8);
			if (s[4] < 31)
				nfit->caps &= ((udi_ubit32_t)2 << s[4]) - 1;
		}
	}
	for (at = NFIT_HEADER; at < size; at += le16(table + at + 2))
		if (le16(table + at) == T_MODULE)
			add_module(table, size, table + at, nfit);
	return NULL;
}

/* The last byte of a range that does not wrap around. */
static void
last_byte(const nfit_range_t *r, udi_ubit32_t *hi, udi_ubit32_t *lo)
{
	*lo = r->base_lo + (r->size_lo - 1);
	*hi = r->base_hi + (r->size_hi - (r->size_lo == 0)) + (*lo < r->base_lo);
}

static udi_boolean_t
before(udi_ubit32_t a_hi, udi_ubit32_t a_lo, udi_ubit32_t b_hi, udi_ubit32_t b_lo)
{
	return a_hi < b_hi || (a_hi == b_hi && a_lo < b_lo);
}

const char *
nfit_range_problem(const nfit_t *nfit, int n)
{
	const nfit_range_t *r = &nfit->range[n], *o;
	udi_ubit32_t hi, lo, o_hi, o_lo;

	if (r->index == 0)
		return "it has no index";
	if ((r->base_lo | r->base_hi) == 0 || (r->size_lo | r->size_hi) == 0)
		return "it is empty";
	if ((r->base_lo | r->size_lo) & 0xFFF)
		return "it does not consist of pages";
	if (r->size_hi != 0)
		return "it has 4 GiB or more";	/* PIO offsets have 32 bits */
	last_byte(r, &hi, &lo);
	if (before(hi, lo, r->base_hi, r->base_lo))
		return "it wraps around";
	if (r->state & NFIT_MAP_FAILED)
		return "the firmware could not map it";
	for (o = nfit->range; o < nfit->range + nfit->n_ranges; o++) {
		if (o == r)
			continue;
		if (o->index == r->index)
			return "its index is not unique";
		if ((o->size_lo | o->size_hi) == 0)
			continue;
		last_byte(o, &o_hi, &o_lo);
		if (!before(hi, lo, o->base_hi, o->base_lo) &&
		    !before(o_hi, o_lo, r->base_hi, r->base_lo))
			return "it overlaps another one";
	}
	return NULL;
}
