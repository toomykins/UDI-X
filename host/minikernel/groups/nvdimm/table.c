/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The driver's NFIT code, called directly with tables that QEMU never makes. */
#define UDI_VERSION 0x101
#include <udi.h>
#include "group.h"
#include "firmware.h"
#include "nfit.h"
#include "tests.h"

static mk_u8 t[4096];
static mk_u32 size;

static void
put(mk_u8 *p, mk_u64 v, int bytes)
{
	for (; bytes > 0; bytes--, v >>= 8)
		*p++ = (mk_u8)v;
}

static mk_u8 *
structure(unsigned type, unsigned len)
{
	mk_u8 *p = t + size;

	memset(p, 0, len);
	put(p, type, 2);
	put(p + 2, len, 2);
	size += len;
	return p;
}

static void
range(unsigned index, mk_u64 base, mk_u64 len, mk_u32 uuid)
{
	static const mk_u8 rest[12] = {
		0xF3, 0xB4, 0x74, 0x40, 0xAC, 0x43, 0x0D, 0x33, 0x18, 0xB7, 0x8C, 0xDB
	};
	mk_u8 *p = structure(0, 56);

	put(p + 4, index, 2);
	put(p + 16, uuid, 4);
	memcpy(p + 20, rest, 12);
	put(p + 32, base, 8);
	put(p + 40, len, 8);
}

static void
module(unsigned range_index, unsigned control, unsigned state)
{
	mk_u8 *p = structure(1, 48);

	put(p + 12, range_index, 2);
	put(p + 14, control, 2);
	put(p + 44, state, 2);
}

static void
control(unsigned index, unsigned vendor, mk_u32 serial)
{
	mk_u8 *p = structure(4, 32);

	put(p + 4, index, 2);
	put(p + 6, vendor, 2);
	put(p + 24, serial, 4);
}

static void
begin(void)
{
	memset(t, 0, sizeof t);
	memcpy(t, "NFIT", 4);
	size = 40;
}

static void
seal(void)
{
	mk_u8 sum = 0;
	mk_u32 i;

	put(t + 4, size, 4);
	t[9] = 0;
	for (i = 0; i < size; i++)
		sum = (mk_u8)(sum + t[i]);
	t[9] = (mk_u8)-sum;
}

#define PMEM	0x66F0D379U
#define GB	(1UL << 30)

/* What nfit_parse() has to find, whatever the order of the structures. */
static int
unusual(void)
{
	nfit_t n;
	const char *why;
	mk_u8 *p;

	begin();
	module(7, 3, 0);			/* before its range */
	control(3, 0x1234, 0xCAFE);
	range(9, 8 * GB, GB, 0x7305944F);	/* volatile memory */
	range(7, 4 * GB, GB, PMEM);
	module(7, 4, NFIT_NOT_ARMED);		/* interleaved with the first */
	(void)structure(6, 24);			/* a flush hint */
	(void)structure(200, 4);		/* from the future */
	range(8, 16 * GB, 4096, PMEM);
	p = structure(7, 16);
	p[4] = 1;				/* bits 0 and 1 are valid */
	put(p + 8, 0xFFFFFFFE, 4);
	seal();
	why = nfit_parse(t, size, &n);
	if (why)
		return mk_fail("nfit: an unusual table: %s", why);
	if (n.n_ranges != 2 || n.n_more != 0 || n.caps != 2 || !n.have_caps || !n.have_hints ||
	    n.range[0].index != 7 || n.range[0].base_hi != 1 || n.range[0].size_lo != GB ||
	    n.range[0].modules != 2 || n.range[0].state != NFIT_NOT_ARMED ||
	    n.range[0].vendor != 0x1234 || n.range[0].serial != 0xCAFE ||
	    n.range[1].index != 8 || n.range[1].modules != 0 ||
	    nfit_range_problem(&n, 0) || nfit_range_problem(&n, 1))
		return mk_fail("nfit: an unusual table is misread");
	begin();
	for (size = 40; size < 40 + 7 * 56;)
		range(1 + size / 56, GB * size, 4096, PMEM);
	seal();
	if (nfit_parse(t, size, &n) || n.n_ranges != NFIT_RANGES || n.n_more != 2)
		return mk_fail("nfit: %d and %d ranges of 7", n.n_ranges, n.n_more);
	return mk_pass("nfit: unusual tables are understood");
}

/* A sound table with ranges that nobody should use. */
static int
bad_ranges(void)
{
	static const struct { unsigned index; mk_u64 base, len; unsigned state; } bad[] = {
		{ 0, 4 * GB, GB, 0 }, { 1, 0, GB, 0 }, { 1, 4 * GB, 0, 0 },
		{ 1, 4 * GB + 512, GB, 0 }, { 1, 4 * GB, GB + 512, 0 },
		{ 1, 4 * GB, 4 * GB, 0 }, { 1, -4096UL, 8192, 0 },
		{ 1, 4 * GB, GB, NFIT_MAP_FAILED }, { 2, 4 * GB, GB, 0 },
		{ 1, 33 * GB - 4096, 8192, 0 }, { 1, 31 * GB, 3 * GB, 0 },
		{ 1, 32 * GB + 4096, 4096, 0 }
	};
	unsigned k;
	nfit_t n;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		begin();
		range(bad[k].index, bad[k].base, bad[k].len, PMEM);
		module(bad[k].index, 0, bad[k].state);
		range(2, 32 * GB, GB, PMEM);
		seal();
		if (nfit_parse(t, size, &n) || n.n_ranges != 2 || !nfit_range_problem(&n, 0))
			return mk_fail("nfit: bad range %u is accepted", k);
	}
	begin();				/* neighbours, up to the last byte */
	range(1, 31 * GB, GB, PMEM);
	range(2, 32 * GB, GB, PMEM);
	range(3, -4096UL, 4096, PMEM);
	seal();
	if (nfit_parse(t, size, &n) || nfit_range_problem(&n, 0) || nfit_range_problem(&n, 1) ||
	    nfit_range_problem(&n, 2))
		return mk_fail("nfit: a good range is refused");
	return mk_pass("nfit: %u bad ranges are refused", k);
}

/* Lengths that lead out of the table. Behind it are only bytes 0xFF, so that
 * a parser that goes there finds the longest possible structure. */
static int
bad_tables(void)
{
	mk_u32 good, k, refused = 0;
	nfit_t n;

	memcpy(t, nfit, nfit_size);		/* QEMU's own */
	size = good = nfit_size;
	if (nfit_parse(t, size, &n) || n.n_ranges != nvdimms)
		return mk_fail("nfit: QEMU's table is refused");
	for (k = 0; k < good; k++) {		/* no single wrong byte passes */
		t[k] ^= 0x40;
		if (!nfit_parse(t, good, &n))
			return mk_fail("nfit: wrong byte %u is accepted", k);
		t[k] ^= 0x40;
	}
	for (k = 0; k < good; k++) {		/* cut off, with a good checksum */
		memcpy(t, nfit, good);
		memset(t + k, 0xFF, sizeof t - k);
		size = k;
		if (k >= 40)
			seal();
		refused += nfit_parse(t, k, &n) != 0;
	}
	/* The cuts between structures leave sound tables. */
	for (k = 40, size = 0; k < good; k += t[k + 2] | t[k + 3] << 8) {
		memcpy(t, nfit, good);
		size++;
	}
	if (refused + size != good)
		return mk_fail("nfit: %u of %u cuts are refused", refused, good - size);
	begin();
	(void)structure(0, 56);
	put(t + 42, 0, 2);			/* a structure without length */
	seal();
	if (!nfit_parse(t, size, &n))
		return mk_fail("nfit: a structure of 0 bytes is accepted");
	begin();
	(void)structure(1, 47);
	seal();
	if (!nfit_parse(t, size, &n))
		return mk_fail("nfit: a short structure is accepted");
	return mk_pass("nfit: %u damaged tables are refused", good + refused + 2);
}

int
tables_test(void)
{
	return unusual() && bad_ranges() && bad_tables();
}
