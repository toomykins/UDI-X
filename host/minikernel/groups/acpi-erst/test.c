/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Three acpi-erst devices through udi_erst and the shared GIO client. drive.py
 * compares the files behind them whenever the guest asks. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "erst_gio.h"

#define MS		10000UL
#define BIG_SIZE	262144

enum { BIG, LOG, SMALL, UNITS };	/* in the order of the PCI slots */
static const struct { const char *name; mk_u32 records, size; } unit_info[UNITS] = {
	{ "big", 0, BIG_SIZE }, { "log", 100, 8192 }, { "small", 0, 4096 }
};
#define LOG_RECORDS	100
#define WRITES		6

static mk_u8 out[BIG_SIZE], in[BIG_SIZE], many[WRITES][200];
static mk_u8 ids[8 * (LOG_RECORDS + 8)];

/* ---- records: drive.py has the same functions ------------------------------------ */

static mk_u64
log_id(unsigned n)
{
	return n == 7 ? 0x0001FFFF8000FFFFUL : (n + 1) * 0x9E3779B97F4A7C15UL;
}

static mk_u32
log_length(unsigned n)
{
	return n == 99 ? 8192 : 128 + n * 797 % 8000;
}

static void
put_le(mk_u8 *p, mk_u64 v, int bytes)
{
	while (bytes-- > 0) {
		*p++ = (mk_u8)v;
		v >>= 8;
	}
}

static mk_u64
get_le(const mk_u8 *p, int bytes)
{
	mk_u64 v = 0;

	while (bytes-- > 0)
		v = v << 8 | p[bytes];
	return v;
}

static void
make_record(mk_u8 *p, mk_u64 id, mk_u32 len, mk_u32 seed)
{
	mk_u32 i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, i);
	memcpy(p, "CPER", 4);
	put_le(p + 6, 0xFFFFFFFF, 4);
	put_le(p + 20, len, 4);
	put_le(p + 96, id, 8);
}

/* ---- requests -------------------------------------------------------------------- */

static unsigned
request(int unit, unsigned op, mk_u64 id, void *buf, unsigned long len,
	unsigned long *actual)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	if (mk_gio_start(unit, 0, op, id, buf, len) != 0)
		return MK_GIO_FAILED;
	while (!mk_gio_done(unit, 0, &st, actual)) {
		if (mk_ticks >= end)
			return MK_GIO_TIMEOUT;
		if (!mk_udi_poll())
			mk_idle();
	}
	return st;
}

static int
info_is(int unit, mk_u32 records)
{
	unsigned st = mk_gio(unit, ERST_OP_INFO, 0, in, ERST_INFO_SIZE, MS);

	if (st != UDI_OK || get_le(in, 4) != records ||
	    get_le(in + 4, 4) != unit_info[unit].size ||
	    get_le(in + 8, 4) != 10 || get_le(in + 12, 4) != 100)
		return mk_fail("erst %s: info status %x: %lu records of %lu bytes, %lu to %lu us",
			       unit_info[unit].name, st, get_le(in, 4), get_le(in + 4, 4),
			       get_le(in + 8, 4), get_le(in + 12, 4));
	return 1;
}

/* The store lists exactly these n IDs, in this order. */
static int
list_is(int unit, const mk_u64 *want, unsigned n)
{
	unsigned long actual = 0;
	unsigned st, i;

	memset(ids, 0, sizeof ids);
	st = request(unit, ERST_OP_LIST, 0, ids, sizeof ids, &actual);
	if (st != UDI_OK || actual != 8 * n)
		return mk_fail("erst %s: list status %x, %lu bytes instead of %u",
			       unit_info[unit].name, st, actual, 8 * n);
	for (i = 0; i < n; i++)
		if (get_le(ids + 8 * i, 8) != want[i])
			return mk_fail("erst %s: ID %u is %lx, not %lx", unit_info[unit].name,
				       i, get_le(ids + 8 * i, 8), want[i]);
	return 1;
}

static int
write_record(int unit, mk_u64 id, mk_u32 len, mk_u32 seed)
{
	unsigned st;

	make_record(out, id, len, seed);
	st = mk_gio(unit, ERST_OP_WRITE, 0, out, len, MS);
	return st == UDI_OK || mk_fail("erst %s: write of record %lx, %u bytes: status %x",
				       unit_info[unit].name, id, len, st);
}

/* Read with a buffer of room bytes and expect the record in out. */
static int
read_record(int unit, mk_u64 id, unsigned n, mk_u32 len, unsigned long room)
{
	unsigned long actual = 0;
	unsigned st;
	mk_u32 i;

	memset(in, 0xEE, room);
	st = request(unit, ERST_OP_READ, id, in, room, &actual);
	if (st != UDI_OK || actual != len)
		return mk_fail("erst %s: read of record %u: status %x, %lu bytes, not %u",
			       unit_info[unit].name, n, st, actual, len);
	for (i = 0; i < len; i++)
		if (in[i] != out[i])
			return mk_fail("erst %s: record %u differs at byte %u: %02x, not %02x",
				       unit_info[unit].name, n, i, in[i], out[i]);
	return 1;
}

static int
status_is(const char *what, unsigned st, unsigned want)
{
	return st == want || mk_fail("erst %s: status %x, not %x", what, st, want);
}

/* ---- the checks, in order ---------------------------------------------------------- */

static int
stores(void)
{
	static mk_u64 want[LOG_RECORDS];
	unsigned long actual = 0;
	unsigned k;

	for (k = 0; k < LOG_RECORDS; k++)
		want[k] = log_id(k);
	for (k = 0; k < UNITS; k++)
		if (!info_is((int)k, unit_info[k].records) ||
		    !list_is((int)k, want, unit_info[k].records))
			return 0;
	/* A short list starts from the first ID again, and so does the next. */
	for (k = 0; k < 2; k++)
		if (request(LOG, ERST_OP_LIST, 0, ids, 65 * 8, &actual) != UDI_OK ||
		    actual != 65 * 8 || get_le(ids, 8) != log_id(0) ||
		    get_le(ids + 64 * 8, 8) != log_id(64))
			return mk_fail("erst log: short list, %lu bytes", actual);
	return list_is(LOG, want, LOG_RECORDS) &&
	       mk_pass("erst: 3 stores, and the IDs of %u records", LOG_RECORDS);
}

/* Records that the host has written. Two of them are damaged. */
static int
read_log(void)
{
	unsigned long bytes = 0;
	unsigned n;
	mk_u32 len;

	for (n = 0; n < LOG_RECORDS; n++) {
		if (n == 40 || n == 41)
			continue;
		len = log_length(n);
		make_record(out, log_id(n), len, 1000 + n);
		if (!read_record(LOG, log_id(n), n, len, n & 1 ? len : 8192))
			return 0;
		bytes += len;
	}
	make_record(out, log_id(0), log_length(0), 1000);
	if (!read_record(LOG, 0, 0, log_length(0), 8192))	/* ID 0: the first */
		return 0;
	if (!status_is("record with an impossible length",
		       request(LOG, ERST_OP_READ, log_id(40), in, 8192, 0),
		       UDI_STAT_HW_PROBLEM) ||
	    !status_is("record with another ID",
		       request(LOG, ERST_OP_READ, log_id(41), in, 8192, 0),
		       UDI_STAT_DATA_ERROR) ||
	    !status_is("record longer than the buffer",
		       request(LOG, ERST_OP_READ, log_id(1), in, log_length(1) - 1, 0),
		       UDI_STAT_DATA_OVERRUN))
		return 0;
	return mk_host("log read", 0, 0) &&
	       mk_pass("erst log: 98 records of the host read, %lu bytes, 2 damaged ones refused",
		       bytes);
}

static int
change_log(void)
{
	static mk_u64 want[LOG_RECORDS];
	unsigned n, k = 0;

	if (!write_record(LOG, log_id(3), 5001, 2) ||
	    !read_record(LOG, log_id(3), 3, 5001, 8192) ||
	    !status_is("clear", mk_gio(LOG, ERST_OP_CLEAR, log_id(5), 0, 0, MS), UDI_OK) ||
	    !status_is("read of a cleared record",
		       request(LOG, ERST_OP_READ, log_id(5), in, 8192, 0),
		       UDI_STAT_INVALID_STATE) ||
	    !status_is("clear of a cleared record",
		       mk_gio(LOG, ERST_OP_CLEAR, log_id(5), 0, 0, MS),
		       UDI_STAT_INVALID_STATE) ||
	    !write_record(LOG, log_id(100), 130, 3) ||
	    !read_record(LOG, log_id(100), 100, 130, 130))
		return 0;
	/* The new one takes the first free slot, right after the first. */
	for (n = 0; n < LOG_RECORDS; n++) {
		if (n == 1)
			want[k++] = log_id(100);
		if (n != 5)
			want[k++] = log_id(n);
	}
	return list_is(LOG, want, LOG_RECORDS) && info_is(LOG, LOG_RECORDS) &&
	       mk_host("log changed", 0, 0) &&
	       mk_pass("erst log: a record replaced, cleared and added");
}

static int
fill_small(void)
{
	static const mk_u16 len[] = { 128, 129, 130, 131, 2048, 2049, 4096 };
	static const mk_u64 before[] = { 1, 2, 3, 4, 5, 6, 7 };
	static const mk_u64 after[] = { 1, 2, 9, 4, 5, 6, 7 };
	unsigned n;

	if (!status_is("read from an empty store",
		       request(SMALL, ERST_OP_READ, 1, in, 4096, 0),
		       UDI_STAT_INVALID_STATE) ||
	    !status_is("clear in an empty store", mk_gio(SMALL, ERST_OP_CLEAR, 1, 0, 0, MS),
		       UDI_STAT_INVALID_STATE))
		return 0;
	for (n = 0; n < 7; n++)
		if (!write_record(SMALL, n + 1, len[n], 10 + n))
			return 0;
	make_record(out, 8, 128, 17);
	if (!status_is("write to a full store", mk_gio(SMALL, ERST_OP_WRITE, 0, out, 128, MS),
		       UDI_STAT_RESOURCE_UNAVAIL) ||
	    !list_is(SMALL, before, 7) || !info_is(SMALL, 7))
		return 0;
	for (n = 0; n < 7; n++) {
		make_record(out, n + 1, len[n], 10 + n);
		if (!read_record(SMALL, n + 1, n + 1, len[n], 4096))
			return 0;
	}
	if (!mk_host("small full", 0, 0))
		return 0;
	mk_pass("erst small: 7 records fill the store, no room for another");

	/* A full store still takes a new version of a record. */
	return write_record(SMALL, 4, 4095, 20) && read_record(SMALL, 4, 4, 4095, 4096) &&
	       status_is("clear", mk_gio(SMALL, ERST_OP_CLEAR, 3, 0, 0, MS), UDI_OK) &&
	       write_record(SMALL, 9, 777, 21) && read_record(SMALL, 9, 9, 777, 777) &&
	       list_is(SMALL, after, 7) && mk_host("small reused", 0, 0) &&
	       mk_pass("erst small: a full store replaces records and uses a cleared slot again");
}

static int
write_big(void)
{
	static const mk_u32 len[] = { BIG_SIZE, 65535, 2047, 6144 };
	unsigned n;

	for (n = 0; n < 4; n++)
		if (!write_record(BIG, (mk_u64)(n + 1) << 32, len[n], 30 + n) ||
		    !read_record(BIG, (mk_u64)(n + 1) << 32, n, len[n], BIG_SIZE))
			return 0;
	return info_is(BIG, 4) && mk_host("big written", 0, 0) &&
	       mk_pass("erst big: records of up to %u bytes", BIG_SIZE);
}

static int
refusals(void)
{
	/* a value put into a record header first: at, bytes, value */
	static const struct { mk_u8 at, bytes; mk_u64 value; } header[] = {
		{ 0, 1, 'c' }, { 20, 4, 127 }, { 20, 4, 257 }, { 20, 4, 0xFFFFFFFF },
		{ 96, 8, 0 }, { 96, 8, ~0UL }
	};
	static const struct { mk_u32 op; mk_u64 id; unsigned long len; unsigned want; } bad[] = {
		{ ERST_OP_INFO, 0, 15, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_LIST, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_LIST, 0, 12, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_READ, 1, 127, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_READ, ~0UL, 4096, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_READ, 1UL << 32 | 1, 4096, UDI_STAT_INVALID_STATE },
		{ ERST_OP_WRITE, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_WRITE, 0, 127, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_WRITE, 0, 4097, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_CLEAR, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ ERST_OP_CLEAR, ~0UL, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 0, 4096, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 0, 4096, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 5, 0, 0, UDI_STAT_NOT_SUPPORTED }
	};
	unsigned k, st;

	for (k = 0; k < sizeof header / sizeof header[0]; k++) {
		make_record(out, 1, 256, 40);
		put_le(out + header[k].at, header[k].value, header[k].bytes);
		st = mk_gio(SMALL, ERST_OP_WRITE, 0, out, 256, MS);
		if (st != UDI_STAT_NOT_UNDERSTOOD)
			return mk_fail("erst: bad header %u: status %x", k, st);
	}
	make_record(out, 1, 4097, 41);
	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		memcpy(in, out, 4097);
		st = request(SMALL, bad[k].op, bad[k].id, in, bad[k].len, 0);
		if (st != bad[k].want)
			return mk_fail("erst refusal %u: status %x, not %x", k, st, bad[k].want);
	}
	return mk_host("refused", 0, 0) &&
	       mk_pass("erst: %u bad headers and %u bad requests change nothing",
		       (unsigned)(sizeof header / sizeof header[0]),
		       (unsigned)(sizeof bad / sizeof bad[0]));
}

/* With memory decoding off, no register answers. */
static int
gone(void)
{
	const mk_pci_dev_t *dev = mk_pci_by_id(0x1b36, 0x0012, SMALL);
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);
	unsigned st[4];

	make_record(out, 1, 256, 42);
	mk_pci_write(dev->bdf, 4, 2, cmd & ~2U);
	st[0] = mk_gio(SMALL, ERST_OP_INFO, 0, in, ERST_INFO_SIZE, MS);
	st[1] = mk_gio(SMALL, ERST_OP_WRITE, 0, out, 256, MS);
	st[2] = request(SMALL, ERST_OP_READ, 1, in, 4096, 0);
	st[3] = mk_gio(SMALL, ERST_OP_CLEAR, 1, 0, 0, MS);
	mk_pci_write(dev->bdf, 4, 2, cmd);
	if (st[0] != UDI_STAT_HW_PROBLEM || st[1] != UDI_STAT_HW_PROBLEM ||
	    st[2] != UDI_STAT_HW_PROBLEM || st[3] != UDI_STAT_HW_PROBLEM)
		return mk_fail("erst without its registers: status %x %x %x %x", st[0], st[1],
			       st[2], st[3]);
	make_record(out, 1, 128, 10);
	return info_is(SMALL, 7) && read_record(SMALL, 1, 1, 128, 4096) &&
	       mk_host("gone and back", 0, 0) &&
	       mk_pass("erst: requests fail while the device does not answer, and work again");
}

/* The requests of an unbound client come back and leave no trace. An unbind in
 * the middle of an operation is in the group acpi-erst-busy. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	unsigned st, k;

	for (k = 0; k < WRITES; k++) {
		make_record(many[k], 0x200 + k, 200, 50 + k);
		if (mk_gio_start(BIG, (int)k, ERST_OP_WRITE, 0, many[k], 200) != 0)
			return mk_fail("erst unbind: write %u not sent", k);
		if (k == WRITES / 2 - 1)
			mk_udi_run(20);
	}
	if (!mk_unbind("udi_erst", MS))
		return mk_fail("erst unbind did not finish");
	for (k = 0; k < WRITES; k++)
		if (!mk_gio_done(BIG, (int)k, &st, 0) ||
		    st != (k < WRITES / 2 ? UDI_OK : UDI_STAT_TERMINATED))
			return mk_fail("erst unbind: write %u: status %x", k, st);
	if (mk_bound("udi_erst") != 2 || mk_gio_units() != 2 || mk_udi_heap_used() >= heap)
		return mk_fail("erst unbind: %d bound, heap %lu -> %lu", mk_bound("udi_erst"),
			       heap, mk_udi_heap_used());
	return mk_host("unbound", 0, 0) &&
	       mk_pass("erst big: %u writes done and %u terminated by the unbind", WRITES / 2,
		       WRITES - WRITES / 2);
}

static int
others(void)
{
	make_record(out, log_id(99), 8192, 1099);
	if (!read_record(LOG, log_id(99), 99, 8192, 8192))
		return 0;
	if (!mk_unbind("udi_erst", MS) || !mk_unbind("udi_erst", MS) ||
	    mk_bound("udi_erst") || mk_bound("giomap"))
		return mk_fail("erst: %d still bound", mk_bound("udi_erst"));
	return mk_pass("erst: the other stores still work, then unbind too");
}

static void
test(void)
{
	mk_udi_report();
	if (mk_gio_units() != UNITS) {
		mk_fail("erst: %d of %d stores", mk_gio_units(), UNITS);
		return;
	}
	(void)(stores() && read_log() && change_log() && fill_small() && write_big() &&
	       refusals() && gone() && unbind() && others());
}

MK_GROUP = { .name = "acpi-erst", .test = test };
