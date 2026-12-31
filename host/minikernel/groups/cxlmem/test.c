/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's cxl-type3 and cxl-switch-mailbox-cci through udi_cxlmem. run.sh has the
 * devices, and drive.py looks at the files behind them. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "cxl_test.h"

#define LABELS	(128UL << 10)
#define TIME	1700000000000000000UL	/* set on the device */

static mk_u8 in[LABELS], want[LABELS], out[LABELS + 1];
static int m0, m1, m2;			/* units */

static int
find_units(void)
{
	m0 = cxl_unit(0x1122334455667788UL);
	m1 = cxl_unit(0xA1);
	m2 = cxl_unit(0xA2);
	return (m0 >= 0 && m1 >= 0 && m2 >= 0) ||
	       mk_fail("units %d %d %d", m0, m1, m2);
}

/* ---- information ----------------------------------------------------------- */

static int
info(int unit, mk_u64 volatile_part, mk_u64 persistent, mk_u64 labels)
{
	mk_u8 b[CXLMEM_INFO_SIZE];
	unsigned st = mk_gio(unit, CXLMEM_OP_INFO, 0, b, sizeof b, MS);

	if (st != UDI_OK || cxl_get(b + CXLMEM_INFO_TOTAL, 8) != volatile_part + persistent ||
	    cxl_get(b + CXLMEM_INFO_VOLATILE, 8) != volatile_part ||
	    cxl_get(b + CXLMEM_INFO_PERSISTENT, 8) != persistent ||
	    cxl_get(b + CXLMEM_INFO_LSA, 4) != labels || mk_gio_size(unit) != labels)
		return mk_fail("unit %d: status %x, %lx = %lx + %lx, labels %lx", unit, st,
			       cxl_get(b + 8, 8), cxl_get(b + 16, 8), cxl_get(b + 24, 8),
			       cxl_get(b + 32, 4));
	/* mailbox ready, media ready */
	if (cxl_get(b + CXLMEM_INFO_PAYLOAD, 4) != 2048 ||
	    cxl_get(b + CXLMEM_INFO_STATUS, 4) != 0x14 ||
	    cxl_get(b + CXLMEM_INFO_DECODERS, 4) != 4 ||
	    cxl_get(b + CXLMEM_INFO_COMMITTED, 4) != 0 ||
	    memcmp(b + CXLMEM_INFO_FIRMWARE, "BWFW VERSION 00", 16) != 0)
		return mk_fail("unit %d: payload %lu, status %lx, %lu of %lu decoders", unit,
			       cxl_get(b + 36, 4), cxl_get(b + 40, 4), cxl_get(b + 48, 4),
			       cxl_get(b + 44, 4));
	return 1;
}

/* ---- labels ---------------------------------------------------------------- */

static int
same(const char *what)
{
	unsigned long i;
	unsigned st;

	memset(in, 0xEE, sizeof in);
	st = mk_gio(m0, UDI_GIO_OP_READ, 0, in, LABELS, MS);
	for (i = 0; st == UDI_OK && i < LABELS; i++)
		if (in[i] != want[i])
			return mk_fail("labels %s: byte %lu is %02x, not %02x", what, i, in[i],
				       want[i]);
	return st == UDI_OK || mk_fail("labels %s: status %x", what, st);
}

static int
labels(void)
{
	static const struct { mk_u32 at, len; } p[] = {		/* see drive.py */
		{ 0, 1 }, { 5, 2039 }, { 2047, 2041 }, { 5000, 9001 }, { LABELS - 7, 7 }
	};
	unsigned k, st;

	cxl_fill(want, 1, LABELS);
	if (!same("contents"))
		return 0;
	mk_pass("READ of the %lu bytes in the label file", LABELS);
	for (k = 0; k < sizeof p / sizeof p[0]; k++) {
		cxl_fill(out, 10 + k, p[k].len);
		memcpy(want + p[k].at, out, p[k].len);
		if ((st = mk_gio(m0, UDI_GIO_OP_WRITE, p[k].at, out, p[k].len, MS)) != UDI_OK)
			return mk_fail("label WRITE %u: status %x", k, st);
	}
	if (!mk_host("labels", 0, 0) || !same("after WRITE"))
		return 0;
	for (k = 0; k < sizeof p / sizeof p[0]; k++) {
		st = mk_gio(m0, UDI_GIO_OP_READ, p[k].at, in, p[k].len, MS);
		if (st != UDI_OK || memcmp(in, want + p[k].at, p[k].len) != 0)
			return mk_fail("label READ %u: status %x or wrong data", k, st);
	}
	return mk_pass("%u label WRITEs and READs", k);
}

static int
refusals(void)
{
	static const struct { unsigned op; unsigned long at, len; unsigned want; } bad[] = {
		{ UDI_GIO_OP_WRITE, 0, LABELS + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1, LABELS, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 1UL << 32, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0xFFFFFFFF, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, LABELS, 0, UDI_OK },
		{ CXLMEM_OP(40), 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ CXLMEM_OP_SWITCH, 0, CXLMEM_SWITCH_SIZE, UDI_STAT_NOT_SUPPORTED },
		{ CXLMEM_OP_PORT, 0, CXLMEM_PORT_SIZE, UDI_STAT_NOT_SUPPORTED },
		{ CXLMEM_OP_INFO, 0, CXLMEM_INFO_SIZE - 1, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_EVENTS, 4, 1024, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_EVENTS, 0, 159, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_EVENTS_CLEAR, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_EVENTS_CLEAR, 0, 3, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_EVENTS_CLEAR, 0, 512, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_ERRORS, 0, 75, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_TIME_GET, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_TIME_SET, 0, 9, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_POISON_LIST, 0, 47, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_POISON_LIST, 32, 64, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_POISON_INJECT, 2 * BLOCK, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_POISON_INJECT, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_POISON_CLEAR, 0, 63, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_POISON_CLEAR, 1UL << 60, 64, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_SANITIZE, 0, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_BACKGROUND, 0, 7, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_MAP, 0, 31, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_DECODER, 4, 32, UDI_STAT_NOT_UNDERSTOOD },
		{ CXLMEM_OP_UNMAP, 0, 0, UDI_STAT_INVALID_STATE }
	};
	unsigned k, st;

	memset(out, 0x77, sizeof out);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(m0, bad[k].op, bad[k].at, out, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	/* a device without labels */
	if (mk_gio(m2, UDI_GIO_OP_READ, 0, out, 1, MS) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("READ of a device without labels");
	return same("after the refusals") && mk_pass("%u bad requests change nothing", k);
}

/* This host does PIO at once, so all of them can succeed. */
static int
queue(void)
{
	static mk_u8 r[MK_GIO_SLOTS][3000];
	mk_u64 end = mk_ticks + MS;
	unsigned st;
	int k;

	for (k = 0; k < MK_GIO_SLOTS; k++)
		if (mk_gio_start(m0, k, UDI_GIO_OP_READ, 3000UL * (unsigned)k, r[k], 3000) != 0)
			return mk_fail("queue: request %d not sent", k);
	for (k = 0; k < MK_GIO_SLOTS; k++) {
		while (!mk_gio_done(m0, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("queue: no answer to request %d", k);
			mk_udi_run(1);
		}
		if (st != UDI_OK || memcmp(r[k], want + 3000UL * (unsigned)k, 3000) != 0)
			return mk_fail("queue: request %d: status %x or wrong data", k, st);
	}
	return mk_pass("%d READs sent at once", k);
}

/* ---- the clock, events and errors --------------------------------------------- */

static int
clock(void)
{
	mk_u8 b[CXLMEM_TIME_SIZE];
	mk_u64 t[3];
	int k;

	for (k = 0; k < 3; k++) {
		if (k == 1) {
			cxl_put(b, TIME, 8);
			if (mk_gio(m0, CXLMEM_OP_TIME_SET, 0, b, 8, MS) != UDI_OK)
				return mk_fail("TIME_SET");
		}
		if (k == 2)
			mk_udi_run(200);
		if (mk_gio(m0, CXLMEM_OP_TIME_GET, 0, b, 8, MS) != UDI_OK)
			return mk_fail("TIME_GET");
		t[k] = cxl_get(b, 8);
	}
	if (t[0] != 0 || t[1] < TIME || t[2] < t[1] + 190000000UL ||
	    t[2] > TIME + 60000000000UL)
		return mk_fail("clock: %lu, %lu, %lu", t[0], t[1], t[2]);
	return mk_pass("the device's clock is 0, then runs from the time it was given");
}

static int
events(void)
{
	static const mk_u8 general_media[16] = {
		0xFB, 0xCD, 0x0A, 0x77, 0xC2, 0x60, 0x41, 0x7F,
		0x85, 0xA9, 0x08, 0x8B, 0x16, 0x21, 0xEB, 0xA6
	};
	static mk_u8 b[CXLMEM_EVENTS_HEADER + 15 * CXLMEM_EVENT_SIZE], *r = b + 32;
	unsigned before = mk_gio_events(m0, 0), n, k;
	mk_u8 handles[16], swapped[4];
	long len;

	if (cxl_ask(m0, CXLMEM_OP_EVENTS, 2, b, sizeof b) != 32 || b[20] || b[21])
		return mk_fail("the log is not empty at first");
	if (!mk_host("events", 0, 0) || !cxl_event(m0, before, CXLMEM_EVENT_LOG, 5000))
		return 0;
	if (mk_gio_events(m1, 0) || mk_gio_events(m2, 0))
		return mk_fail("another device reports the event");
	/* Another client hears of the same records. */
	if (!cxl_new_clients(3) || !find_units() || !cxl_event(m0, 0, CXLMEM_EVENT_LOG, 5000))
		return 0;

	len = cxl_ask(m0, CXLMEM_OP_EVENTS, 2, b, sizeof b);
	if (len != 32 + 128 || cxl_get(b + CXLMEM_EVENTS_COUNT, 2) != 1 ||
	    memcmp(r, general_media, 16) != 0 || r[16] != 128 || cxl_get(r + 17, 3) != 1 ||
	    cxl_get(r + 24, 8) < TIME || cxl_get(r + 48, 8) != 0x12345678000UL ||
	    r[56] != 3 || r[57] != 2 || r[58] != 4 || cxl_get(r + 59, 2) != 0xF ||
	    r[61] != 7 || r[62] != 9 || cxl_get(r + 63, 3) != 0xABCDEF ||
	    memcmp(r + 66, "udi-x part 1", 13) != 0)
		return mk_fail("failure log: %ld bytes, address %lx", len, cxl_get(r + 48, 8));
	if (mk_gio(m0, CXLMEM_OP_EVENTS_CLEAR, 2, r + CXLMEM_EVENT_HANDLE, 2, MS) != UDI_OK ||
	    cxl_ask(m0, CXLMEM_OP_EVENTS, 2, b, sizeof b) != 32)
		return mk_fail("the failure log cannot be cleared");

	/* Eleven were sent to the warning log, which has room for eight. */
	len = cxl_ask(m0, CXLMEM_OP_EVENTS, 1, b, 32 + 3 * 128 + 50);
	if (len != 32 + 3 * 128 || cxl_get(b + CXLMEM_EVENTS_COUNT, 2) != 3 ||
	    (b[CXLMEM_EVENTS_FLAGS] & 3) != 3 || cxl_get(b + CXLMEM_EVENTS_LOST, 2) != 3)
		return mk_fail("warning log: %ld bytes, flags %x, %lu lost", len, b[0],
			       cxl_get(b + 2, 2));
	len = cxl_ask(m0, CXLMEM_OP_EVENTS, 1, b, sizeof b);
	n = (unsigned)cxl_get(b + CXLMEM_EVENTS_COUNT, 2);
	if (len != 32 + 8 * 128 || n != 8)
		return mk_fail("warning log: %ld bytes, %u records", len, n);
	for (k = 0; k < n; k++) {
		if (cxl_get(r + 128 * k + 48, 8) != 0x1000UL * k)
			return mk_fail("warning %u: address %lx", k, cxl_get(r + 128 * k + 48, 8));
		memcpy(handles + 2 * k, r + 128 * k + CXLMEM_EVENT_HANDLE, 2);
	}
	/* Out of order the device takes none. */
	memcpy(swapped, handles + 2, 2);
	memcpy(swapped + 2, handles, 2);
	if (mk_gio(m0, CXLMEM_OP_EVENTS_CLEAR, 1, swapped, 4, MS) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("handles in the wrong order are accepted");
	/* A log that is not empty afterwards is reported again. */
	before = mk_gio_events(m0, 0);
	if (mk_gio(m0, CXLMEM_OP_EVENTS_CLEAR, 1, handles, 10, MS) != UDI_OK ||
	    !cxl_event(m0, before, CXLMEM_EVENT_LOG, 5000) ||
	    mk_gio(m0, CXLMEM_OP_EVENTS_CLEAR, 1, handles + 10, 6, MS) != UDI_OK ||
	    cxl_ask(m0, CXLMEM_OP_EVENTS, 1, b, sizeof b) != 32)
		return mk_fail("the warning log cannot be cleared in two steps");
	before = mk_gio_events(m0, 0);
	mk_udi_run(2500);
	if (mk_gio_events(m0, 0) != before)
		return mk_fail("events for empty logs");
	return mk_pass("event logs: %u records in order, 3 lost, all cleared", n + 1);
}

static int
errors(void)
{
	static const struct { mk_u32 all, corrected, first, header; } want_errors[] = {
		{ 1U << 7 | 1U << 14, 1U << 2, 7, 0xA0000000 },
		{ 1U << 14, 0, 14, 0xB0000000 },
		{ 0, 0, 63, 0 }
	};
	mk_u8 b[CXLMEM_ERRORS_SIZE];
	unsigned before = mk_gio_events(m0, 0), k, i;

	if (!mk_host("errors", 0, 0) || !cxl_event(m0, before, CXLMEM_EVENT_ERROR, 5000) ||
	    !cxl_new_clients(3) || !find_units() ||
	    !cxl_event(m0, 0, CXLMEM_EVENT_ERROR, 5000))
		return 0;
	for (k = 0; k < 3; k++) {
		if (mk_gio(m0, CXLMEM_OP_ERRORS, 0, b, sizeof b, MS) != UDI_OK ||
		    cxl_get(b + CXLMEM_ERRORS_FATAL, 4) != want_errors[k].all ||
		    cxl_get(b + CXLMEM_ERRORS_CORRECTED, 4) != want_errors[k].corrected ||
		    cxl_get(b + CXLMEM_ERRORS_FIRST, 4) != want_errors[k].first)
			return mk_fail("ERRORS %u: %lx, corrected %lx, first %lu", k,
				       cxl_get(b, 4), cxl_get(b + 4, 4), cxl_get(b + 8, 4));
		for (i = 0; i < 16 && want_errors[k].header; i++)
			if (cxl_get(b + CXLMEM_ERRORS_LOG + 4 * i, 4) != want_errors[k].header + i)
				return mk_fail("ERRORS %u: header word %u is %lx", k, i,
					       cxl_get(b + CXLMEM_ERRORS_LOG + 4 * i, 4));
	}
	return mk_pass("two uncorrectable errors one by one, one corrected");
}

/* ---- poison ------------------------------------------------------------------- */

/* The list from there on has these records, in any order. */
static int
poisoned(unsigned long from, const mk_u64 (*r)[2], unsigned n)
{
	mk_u8 b[CXLMEM_POISON_HEADER + 8 * CXLMEM_POISON_SIZE];
	unsigned i, k, found = 0;
	long len = cxl_ask(m0, CXLMEM_OP_POISON_LIST, from, b, sizeof b);

	if (len != (long)(32 + 16 * n) || cxl_get(b + CXLMEM_POISON_COUNT, 2) != n ||
	    b[CXLMEM_POISON_FLAGS] != 0)
		return mk_fail("poison from %lx: %ld bytes, flags %x", from, len, b[0]);
	for (i = 0; i < n; i++)
		for (k = 0; k < n; k++)
			found += cxl_get(b + 32 + 16 * i, 8) == r[k][0] &&
				 cxl_get(b + 40 + 16 * i, 4) == r[k][1];
	return found == n || mk_fail("poison from %lx: %u of %u records", from, found, n);
}

static int
poison(void)
{
	/* The type is in the lowest bits: 2 internal, 3 injected. */
	static const mk_u64 first[][2] = { { 0x40 | 3, 1 }, { (BLOCK + 0x4000) | 2, 3 } };
	static const mk_u64 second[][2] = {
		{ 0x40 | 3, 1 }, { (BLOCK + 0x4000) | 2, 1 }, { (BLOCK + 0x4080) | 2, 1 }
	};
	static const unsigned long lines[] = { 0x40, BLOCK + 0x4000, BLOCK + 0x4080 };
	mk_u8 b[CXLMEM_POISON_HEADER + CXLMEM_POISON_SIZE + 5];
	unsigned k;

	if (!poisoned(0, 0, 0) || cxl_do(m0, CXLMEM_OP_POISON_INJECT, 0x40) != UDI_OK ||
	    !mk_host("poison", 0, 0) || !poisoned(0, first, 2) ||
	    !poisoned(0x80, first + 1, 1) || !poisoned(2 * BLOCK - 64, 0, 0))
		return 0;
	if (cxl_ask(m0, CXLMEM_OP_POISON_LIST, 0, b, sizeof b) != 48 ||
	    b[CXLMEM_POISON_FLAGS] != 1 || cxl_get(b + CXLMEM_POISON_COUNT, 2) != 1)
		return mk_fail("poison: a short list has flags %x", b[0]);
	/* The line in the middle, with data for the file, then all others */
	cxl_fill(out, 30, 64);
	if (mk_gio(m0, CXLMEM_OP_POISON_CLEAR, BLOCK + 0x4040, out, 64, MS) != UDI_OK ||
	    !poisoned(0, second, 3) || !mk_host("cleared", 0, 0))
		return mk_fail("POISON_CLEAR");
	memset(out, 0, 64);
	for (k = 0; k < 3; k++)
		if (mk_gio(m0, CXLMEM_OP_POISON_CLEAR, lines[k], out, 64, MS) != UDI_OK)
			return mk_fail("POISON_CLEAR %u", k);
	return poisoned(0, 0, 0) && mk_pass("poison is listed and replaced by data");
}

/* ---- decoders ------------------------------------------------------------------- */

static int
decoders(void)
{
	static const cxl_map_t
		a = { 0x110000000, BLOCK, 0, 1, 256 },
		c = { 0x200000000, 2 * BLOCK, BLOCK, 2, 4096 },
		late = { 0x30000000000, BLOCK, BLOCK, 1, 256 };
	static const cxl_map_t bad[] = {
		{ 0x110000000, BLOCK, BLOCK, 1, 0 },	/* the same range */
		{ 0x100000000, BLOCK, BLOCK, 1, 0 },	/* below it */
		{ 0x200000000, BLOCK, 0, 1, 0 },	/* the same memory */
		{ 0x200000000, BLOCK, 2 * BLOCK, 1, 0 },	/* behind the end */
		{ 0x200000000, 2 * BLOCK, BLOCK, 1, 0 },
		{ 0x200000000, 0, BLOCK, 1, 0 },
		{ 0x208000000, BLOCK, BLOCK, 1, 0 },	/* not aligned */
		{ 0x200000000, BLOCK + 4096, BLOCK, 1, 0 },
		{ 0x200000000, BLOCK, BLOCK + 256, 1, 0 },
		{ 0x200000000, 3 * BLOCK, BLOCK, 3, 256 },	/* ways */
		{ 0x200000000, 16 * BLOCK, BLOCK, 16, 256 },
		{ 0x200000000, 0, BLOCK, 0, 256 },
		{ 0x200000000, BLOCK, BLOCK, 2, 256 },	/* half a block */
		{ 0x200000000, 2 * BLOCK, BLOCK, 2, 0 },	/* granularity */
		{ 0x200000000, 2 * BLOCK, BLOCK, 2, 300 },
		{ 0x200000000, 2 * BLOCK, BLOCK, 2, 32768 },
		{ 0x200000000, 8 * BLOCK, BLOCK, 8, 16384 },	/* bit 16 */
		{ 0xFFFFFFFFF0000000, 2 * BLOCK, BLOCK, 1, 0 }	/* wraps */
	};
	static const cxl_map_t both = { 0x110000000, 2 * BLOCK, 0, 1, 0 };
	volatile mk_u32 *hdm = cxl_component(mk_pci_by_id(0x8086, 0x0D93, 0)->bar[0].base, 5);
	volatile mk_u32 *d1 = hdm + (0x10 + 0x20) / 4;
	cxl_map_t m;
	unsigned k, st;

	if (cxl_map(m0, &both) != UDI_STAT_NOT_UNDERSTOOD)
		return mk_fail("one range for volatile and persistent memory");
	if ((st = cxl_map(m0, &a)) != UDI_OK || !cxl_decoder(m0, 0, &a) ||
	    !cxl_decoder(m0, 1, 0))
		return mk_fail("MAP: status %x", st);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++)
		if ((st = cxl_map(m0, bad + k)) != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("bad MAP %u: status %x", k, st);
	if ((st = cxl_map(m0, &c)) != UDI_OK || !cxl_decoder(m0, 0, &a) ||
	    !cxl_decoder(m0, 1, &c))
		return mk_fail("interleaved MAP: status %x", st);
	/* What the device has: enabled, base, size, 2 ways of 4 KiB committed */
	if (!(hdm[1] & 2) || d1[0] != 0 || d1[1] != 2 || d1[2] != 0x20000000 || d1[3] != 0 ||
	    (d1[4] & 0x6FF) != 0x614 || d1[5] != 0 || d1[6] != 0)
		return mk_fail("registers: %x: %x %x %x %x %x %x", hdm[1], d1[0], d1[1], d1[2],
			       d1[3], d1[4], d1[5]);
	if (cxl_do(m0, CXLMEM_OP_UNMAP, 0) != UDI_OK || (d1[4] & 0x600) || d1[1] || d1[2] ||
	    !cxl_decoder(m0, 1, 0) || cxl_do(m0, CXLMEM_OP_UNMAP, 0) != UDI_OK ||
	    cxl_do(m0, CXLMEM_OP_UNMAP, 0) != UDI_STAT_INVALID_STATE)
		return mk_fail("UNMAP");
	/* The second half of the device alone. This one stays for unbind(). */
	if ((st = cxl_map(m0, &late)) != UDI_OK || !cxl_decoder(m0, 0, &late) ||
	    hdm[4] != 0 || hdm[5] != 0x300 || hdm[9] != BLOCK || hdm[10] != 0)
		return mk_fail("MAP with a skip: status %x, %x%08x skips %x", st, hdm[5], hdm[4],
			       hdm[9]);
	/* All decoders of a device with more memory */
	for (k = 0; k < 5; k++) {
		m.base = 0x400000000UL + 2 * k * BLOCK;
		m.bytes = BLOCK;
		m.dpa = k * BLOCK;
		m.ways = 1;
		m.granularity = 256;
		st = cxl_map(m2, &m);
		if (st != (k < 4 ? UDI_OK : UDI_STAT_RESOURCE_UNAVAIL) ||
		    (k < 4 && !cxl_decoder(m2, k, &m)))
			return mk_fail("MAP number %u: status %x", k, st);
	}
	return mk_pass("decoders are set, refused and released in order");
}

/* ---- the end ---------------------------------------------------------------------- */

/* The driver is unloaded in the middle. */
static int
sanitize(void)
{
	static const cxl_map_t m = { 0x110000000, BLOCK, 0, 1, 0 };
	mk_u8 b[CXLMEM_BACKGROUND_SIZE];
	unsigned st, before;
	unsigned long i;

	if (cxl_map(m1, &m) != UDI_OK ||
	    cxl_do(m1, CXLMEM_OP_SANITIZE, 0) != UDI_STAT_INVALID_STATE ||
	    cxl_do(m1, CXLMEM_OP_UNMAP, 0) != UDI_OK)
		return mk_fail("SANITIZE of mapped memory");
	if ((st = cxl_do(m1, CXLMEM_OP_SANITIZE, 0)) != UDI_OK)
		return mk_fail("SANITIZE: status %x", st);
	if (cxl_do(m1, CXLMEM_OP_SANITIZE, 0) != UDI_STAT_BUSY || cxl_map(m1, &m) != UDI_STAT_BUSY ||
	    mk_gio(m1, UDI_GIO_OP_READ, 0, in, 100, MS) != UDI_STAT_BUSY)
		return mk_fail("the device is not busy");
	if (!cxl_reload(3) || !find_units())
		return 0;
	before = mk_gio_events(m1, 0);
	if (before != 0 || mk_gio(m1, CXLMEM_OP_BACKGROUND, 0, b, 8, MS) != UDI_OK ||
	    cxl_get(b, 2) != 0x4400 || cxl_get(b + 2, 2) >= 100 ||
	    cxl_do(m1, CXLMEM_OP_SANITIZE, 0) != UDI_STAT_BUSY)
		return mk_fail("BACKGROUND: %lx", cxl_get(b, 8));
	if (!cxl_event(m1, before, CXLMEM_EVENT_BACKGROUND, 10000))
		return 0;
	if (mk_gio(m1, CXLMEM_OP_BACKGROUND, 0, b, 8, MS) != UDI_OK ||
	    cxl_get(b, 8) != (100UL << 16 | 0x4400))
		return mk_fail("BACKGROUND at the end: %lx", cxl_get(b, 8));
	memset(in, 0xEE, LABELS);
	st = mk_gio(m1, UDI_GIO_OP_READ, 0, in, LABELS, MS);
	for (i = 0; st == UDI_OK && i < LABELS; i++)
		if (in[i] != 0)
			return mk_fail("label byte %lu is %x", i, in[i]);
	return st == UDI_OK && mk_host("sanitized", 0, 0) &&
	       mk_pass("SANITIZE outlives the driver, empties the labels and reports its end");
}

static int
reload(void)
{
	unsigned long heap = 0;
	int k;

	for (k = 0; k < 4; k++) {
		if (!cxl_reload(3) || !find_units() || !same("after loading again"))
			return 0;
		if (k == 0)
			heap = mk_udi_heap_used();
		else if (mk_udi_heap_used() != heap)
			return mk_fail("reload: heap %lu -> %lu", heap, mk_udi_heap_used());
	}
	return mk_pass("unloaded and loaded %d times, nothing leaked", k);
}

static int
unbind(void)
{
	static const cxl_map_t a = { 0x110000000, BLOCK, 0, 1, 0 },
			       b = { 0x120000000, BLOCK, BLOCK, 1, 0 };
	static mk_u8 r[4][LABELS];
	unsigned st, k, n;

	if ((st = cxl_map(m0, &a)) != UDI_OK || (st = cxl_map(m0, &b)) != UDI_OK)
		return mk_fail("MAP before the unbind: status %x, unit %d", st, m0);
	for (k = 0; k < 4; k++)
		if (mk_gio_start(m0, (int)k, UDI_GIO_OP_READ, 0, r[k], LABELS) != 0)
			return mk_fail("unbind: request %u not sent", k);
	for (n = 0; n < 3; n++)
		if (!mk_unbind("udi_cxlmem", MS))
			return mk_fail("unbind %u did not finish", n);
	for (k = 0; k < 4; k++)
		if (!mk_gio_done(m0, (int)k, &st, 0) ||
		    (st != UDI_STAT_TERMINATED &&
		     (st != UDI_OK || memcmp(r[k], want, LABELS) != 0)))
			return mk_fail("unbind: request %u", k);
	for (n = 0; n < 3; n++)
		if (!cxl_is_quiet(mk_pci_by_id(0x8086, 0x0D93, (int)n)))
			return 0;
	if (mk_bound("udi_cxlmem") || mk_bound("giomap"))
		return mk_fail("still bound");
	return mk_pass("unbind releases the decoders and masks the errors");
}

/* ---- the switch ---------------------------------------------------------------------- */

/* Ports 0 (up), 1 (with a memory device) and 9 (empty). Link widths and speeds
 * are not checked. */
static void
the_switch(void)
{
	static const struct { mk_u8 port, state, device; } p[] = {
		{ 0, 4, 0 }, { 1, 3, 5 }, { 9, 3, 0 }
	};
	mk_u8 b[CXLMEM_SWITCH_SIZE], info_b[CXLMEM_INFO_SIZE];
	int u = cxl_unit(0x51177C), i;
	unsigned k, st;

	if (u < 0 || mk_gio(u, CXLMEM_OP_INFO, 0, info_b, sizeof info_b, MS) != UDI_OK ||
	    cxl_get(info_b + CXLMEM_INFO_TOTAL, 8) != 0 || mk_gio_size(u) != 0 ||
	    cxl_get(info_b + CXLMEM_INFO_PAYLOAD, 4) != 2048) {
		mk_fail("no switch, or strange information");
		return;
	}
	mk_pass("the switch has the serial number of the upstream port");
	st = mk_gio(u, CXLMEM_OP_SWITCH, 0, b, sizeof b, MS);
	/* 3 ports, 1 virtual switch, ports 0, 1 and 9, that virtual switch, 3 bridges */
	if (st != UDI_OK || b[2] != 3 || b[3] != 1 || cxl_get(b + 4, 8) != 0x203 ||
	    cxl_get(b + 36, 8) != 1 || cxl_get(b + 68, 2) != 3 || cxl_get(b + 70, 2) != 3) {
		mk_fail("SWITCH: status %x, %u ports, %lx", st, b[2], cxl_get(b + 4, 8));
		return;
	}
	mk_pass("SWITCH: three ports");
	for (k = 0; k < 3; k++) {
		st = mk_gio(u, CXLMEM_OP_PORT, p[k].port, b, CXLMEM_PORT_SIZE, MS);
		if (st != UDI_OK || b[0] != p[k].port || (b[1] & 0xF) != p[k].state ||
		    b[4] != p[k].device) {
			mk_fail("PORT %u: status %x, port %u, state %x, device %x", p[k].port,
				st, b[0], b[1], b[4]);
			return;
		}
	}
	mk_pass("PORT: up, with a memory device, and empty");
	if (mk_gio(u, CXLMEM_OP_PORT, 5, b, 16, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(u, CXLMEM_OP_PORT, 256, b, 16, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(u, CXLMEM_OP_PORT, 0, b, 15, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(u, CXLMEM_OP_SWITCH, 0, b, 72, MS) != UDI_STAT_NOT_UNDERSTOOD ||
	    mk_gio(u, UDI_GIO_OP_READ, 0, b, 1, MS) != UDI_STAT_NOT_SUPPORTED ||
	    cxl_do(u, CXLMEM_OP_SANITIZE, 0) != UDI_STAT_NOT_SUPPORTED) {
		mk_fail("the switch accepts a bad request");
		return;
	}
	for (i = mk_bound("udi_cxlmem"); i > 0; i--)
		if (!mk_unbind("udi_cxlmem", MS)) {
			mk_fail("unbind");
			return;
		}
	mk_pass("bad requests are refused, and unbind");
}

static void
test(void)
{
	mk_udi_report();
	if (cxl_variant("switch")) {
		the_switch();
		return;
	}
	if (mk_gio_units() != 3 || !find_units())
		return;
	if (info(m0, BLOCK, BLOCK, LABELS) && info(m1, BLOCK, 0, LABELS) &&
	    info(m2, 5 * BLOCK, 0, 0) && mk_pass("INFO of three devices"))
		(void)(labels() && refusals() && queue() && clock() && events() && errors() &&
		       poison() && decoders() && sanitize() && reload() && unbind());
}

MK_GROUP = { .name = "cxlmem", .test = test };
