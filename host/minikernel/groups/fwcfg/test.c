/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's fw_cfg through udi_fwcfg and the shared GIO client. run.sh makes the
 * files, drive.py looks at the notes and IDs from the host. The group fwcfg-move
 * compiles this file too, with MOVE. */
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "fwcfg_gio.h"

#ifdef MOVE
#define NAME		"fwcfg-move"
#else
#define NAME		"fwcfg"
#endif
#define MS		20000UL
#define PREFIX		"opt/org.udi-x/"
#define LONG_NAME	PREFIX "0123456789abcdef0123456789abcdef012345678"
#define PATTERN_SEED	11
#define PATTERN_SIZE	100000U
#define BIG_SIZE	0x400000U
#define QUEUE		8		/* requests that wait, by fwcfg_gio.h */
#define LAST		4		/* requests around the unbind */
#define KEY_SIGNATURE	0x0000UL
#define KEY_ABSENT	0x3FFFUL
#define GUARD		0xEE

#define NOTE_NAME	"UDI-X"		/* 6 bytes with the 0, 8 with padding */
#define NOTE_CONTENT	20		/* where the content starts */

static mk_u8 *buf;			/* BIG_SIZE bytes */
static int items = -1, vmci = -1, genid = -1;		/* giomap units */
static int dma;
static mk_u32 pattern_key, big_key, vmci_key;

static unsigned
item(unsigned op, mk_u32 key, mk_u32 off, void *p, unsigned long len)
{
	return mk_gio(items, op, (unsigned long)key << 32 | off, p, len, MS);
}

static mk_u32
le32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

/* The size of a file and its key, which is 0 if there is none. -1: failed */
static long
lookup(const char *name, mk_u32 *key)
{
	mk_u8 e[FWCFG_ENTRY_SIZE];
	unsigned st;

	memset(e, 0xFF, sizeof e);		/* the answer has all of it */
	udi_strcpy((char *)e, name);
	st = mk_gio(items, FWCFG_OP_LOOKUP, 0, e, sizeof e, MS);
	if (st != UDI_OK || udi_strcmp((char *)e, name) != 0) {
		mk_fail("fwcfg lookup of %s: status %x", name, st);
		return -1;
	}
	*key = le32(e + FWCFG_ENTRY_KEY);
	return (long)le32(e + FWCFG_ENTRY_LENGTH);
}

/* The operations differ in the direction, so each unit accepts only one. */
static int
find_units(void)
{
	mk_u8 b[FWCFG_ENTRY_SIZE];
	int u, n = mk_gio_units();

	for (u = 0; u < n; u++) {
		memset(b, 'x', sizeof b);
		b[1] = 0;
		if (mk_gio(u, FWCFG_OP_LOOKUP, 0, b, FWCFG_ENTRY_SIZE, MS) == UDI_OK)
			items = u;
		else if (mk_gio(u, VMGENID_OP_GET, 0, b, VMGENID_SIZE, MS) == UDI_OK)
			genid = u;
		else if (mk_gio(u, VMCOREINFO_OP_SET, 0, 0, 0, MS) == UDI_OK)
			vmci = u;
	}
	dma = udi_strcmp(mk_variant(), "nodma") != 0;
	if (items < 0 || (vmci >= 0) != dma || n != 1 + (vmci >= 0) + (genid >= 0))
		return mk_fail("fwcfg: %d units: items %d, vmcoreinfo %d, vmgenid %d", n,
			       items, vmci, genid);
	return 1;
}

static int
files(void)
{
	static const struct { const char *name, *text; } small[] = {
		{ PREFIX "group", NAME }, { PREFIX "one", "Z" }, { LONG_NAME, "long" }
	};
	mk_u32 key;
	unsigned k, st;
	long size;

	for (k = 0; k < sizeof small / sizeof small[0]; k++) {
		mk_u8 b[16];		/* two more than the longest text */
		unsigned long n = strlen(small[k].text);

		size = lookup(small[k].name, &key);
		if (size != (long)n || key < 0x20)
			return mk_fail("fwcfg %s: size %ld, key %x", small[k].name, size, key);
		/* past the end there are zeroes */
		memset(b, GUARD, sizeof b);
		st = item(UDI_GIO_OP_READ, key, 0, b, n + 2);
		if (st != UDI_OK || memcmp(b, small[k].text, n + 1) != 0 || b[n + 1] ||
		    b[n + 2] != GUARD)
			return mk_fail("fwcfg %s: status %x or wrong text", small[k].name, st);
	}
	if (lookup(PREFIX "pattern", &pattern_key) != (long)PATTERN_SIZE ||
	    lookup(PREFIX "big", &big_key) != (long)BIG_SIZE)
		return mk_fail("fwcfg: a size is wrong");
	/* parts of names, and more than a name */
	if (lookup(PREFIX "patter", &key) != 0 || key != 0 ||
	    lookup(PREFIX "pattern2", &key) != 0 || key != 0)
		return mk_fail("fwcfg: a file that does not exist has key %x", key);
	return mk_pass("fwcfg finds files, not others, and reads short ones");
}

/* Read a part of the pattern file. The byte behind it must stay. */
static int
part(mk_u32 off, mk_u32 len)
{
	unsigned st;
	mk_u32 i;
	mk_u8 want;

	memset(buf, GUARD, len + 1);
	st = item(UDI_GIO_OP_READ, pattern_key, off, buf, len);
	if (st != UDI_OK)
		return mk_fail("fwcfg pattern: %u bytes at %u: status %x", len, off, st);
	for (i = 0; i < len; i++) {
		want = off + i < PATTERN_SIZE ? mk_pattern(PATTERN_SEED, off + i) : 0;
		if (buf[i] != want)
			return mk_fail("fwcfg pattern: byte %u is %02x, not %02x", off + i,
				       buf[i], want);
	}
	return buf[len] == GUARD || mk_fail("fwcfg pattern: a byte too many");
}

static int
contents(void)
{
	/* around the driver's blocks of 1024 and 3984 bytes, and the end */
	static const struct { mk_u32 off, len; } parts[] = {
		{ 0, 1 }, { 1, 1 }, { 1023, 2 }, { 1024, 1024 }, { 1025, 3984 }, { 3983, 2 },
		{ 3984, 3985 }, { 5000, 7969 }, { 99999, 1 }, { 99990, 20 }, { 100000, 7 }
	};
	unsigned k;

	if (!mk_host("read 10000", 0, 0) || !part(0, 10000) || !mk_host("read done", 0, 0))
		return 0;
	if (!part(0, PATTERN_SIZE))
		return 0;
	for (k = 0; k < sizeof parts / sizeof parts[0]; k++)
		if (!part(parts[k].off, parts[k].len))
			return 0;
	return mk_pass("fwcfg reads %u bytes, and %u parts of them", PATTERN_SIZE, k);
}

/* The kernel selects items too, between the driver's requests. */
static int
shared(void)
{
	char text[16];
	mk_u8 sig[4];

	if (item(UDI_GIO_OP_READ, KEY_SIGNATURE, 0, sig, 2) != UDI_OK ||
	    mk_option("one", text, sizeof text) != 1 || text[0] != 'Z' ||
	    item(UDI_GIO_OP_READ, KEY_SIGNATURE, 2, sig + 2, 2) != UDI_OK ||
	    memcmp(sig, "QEMU", 4) != 0)
		return mk_fail("fwcfg does not work next to the kernel's own access");
	return mk_pass("fwcfg works next to the kernel's own access");
}

static int
refusals(void)
{
	const struct { int unit; unsigned op; mk_u32 key, off; unsigned len, want; } bad[] = {
		{ items, UDI_GIO_OP_READ, 0x10000, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ items, UDI_GIO_OP_READ, 0x4000, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ items, UDI_GIO_OP_READ, 0, 0xFFFFFFFE, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ items, UDI_GIO_OP_READ, pattern_key, FWCFG_PIO_MAX, 1,
		  dma ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD },
		{ items, FWCFG_OP_LOOKUP, 0, 0, FWCFG_ENTRY_SIZE - 1, UDI_STAT_NOT_UNDERSTOOD },
		/* a name without its end, as buf is full of x */
		{ items, FWCFG_OP_LOOKUP, 0, 0, FWCFG_ENTRY_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ items, VMGENID_OP_GET, 0, 0, VMGENID_SIZE, UDI_STAT_NOT_SUPPORTED },
		{ items, VMCOREINFO_OP_SET, 0, 0, 0, UDI_STAT_NOT_SUPPORTED },
		{ items, UDI_GIO_OP_WRITE, pattern_key, 0, FWCFG_WRITE_MAX + 1,
		  dma ? UDI_STAT_NOT_UNDERSTOOD : UDI_STAT_NOT_SUPPORTED },
		/* the device's own refusals: read-only, and no such item */
		{ items, UDI_GIO_OP_WRITE, pattern_key, 0, 8,
		  dma ? UDI_STAT_DATA_ERROR : UDI_STAT_NOT_SUPPORTED },
		{ items, UDI_GIO_OP_WRITE, KEY_ABSENT, 0, 8,
		  dma ? UDI_STAT_DATA_ERROR : UDI_STAT_NOT_SUPPORTED },
		{ vmci, VMGENID_OP_GET, 0, 0, VMGENID_SIZE, UDI_STAT_NOT_SUPPORTED },
		/* not a note, too short for one, and too long */
		{ vmci, VMCOREINFO_OP_SET, 0, 0, 64, UDI_STAT_NOT_UNDERSTOOD },
		{ vmci, VMCOREINFO_OP_SET, 0, 0, 11, UDI_STAT_NOT_UNDERSTOOD },
		{ vmci, VMCOREINFO_OP_SET, 0, 0, VMCOREINFO_MAX + 4, UDI_STAT_NOT_UNDERSTOOD },
		{ genid, UDI_GIO_OP_READ, 0, 0, VMGENID_SIZE, UDI_STAT_NOT_SUPPORTED },
		{ genid, VMGENID_OP_GET, 0, 0, VMGENID_SIZE - 1, UDI_STAT_NOT_UNDERSTOOD }
	};
	unsigned k, st, n = 0;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		if (bad[k].unit < 0)		/* not in this boot */
			continue;
		memset(buf, 'x', bad[k].len);
		st = mk_gio(bad[k].unit, bad[k].op, (unsigned long)bad[k].key << 32 | bad[k].off,
			    buf, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("fwcfg refusal %u: status %x, not %x", k, st, bad[k].want);
		n++;
	}
	if (!part(0, 100))			/* and it still works */
		return 0;
	return mk_pass("fwcfg answers %u odd requests as it should", n);
}

/* ---- vmcoreinfo and vmgenid ------------------------------------------------------- */

static int
note(mk_u32 seed, mk_u32 size)
{
	mk_u32 header[3] = { sizeof NOTE_NAME, size, seed };
	mk_u32 i, len = NOTE_CONTENT + ((size + 3) & ~3U);
	unsigned st;

	memset(buf, 0, len);
	memcpy(buf, header, sizeof header);
	memcpy(buf + sizeof header, NOTE_NAME, sizeof NOTE_NAME);
	for (i = 0; i < size; i++)
		buf[NOTE_CONTENT + i] = mk_pattern(seed, i);
	st = mk_gio(vmci, VMCOREINFO_OP_SET, 0, buf, len, MS);
	return st == UDI_OK || mk_fail("vmcoreinfo: note of %u bytes: status %x", size, st);
}

/* The host makes a dump and looks for this note, or none. */
static int
dump(mk_u32 seed, mk_u32 size)
{
	char text[40];

	udi_snprintf(text, sizeof text, "note %u %u", seed, size);
	return mk_host(text, 0, 0);
}

#ifndef MOVE
static int
coreinfo(void)
{
	mk_u8 record[16];
	mk_u32 key;
	unsigned st;

	if (!note(21, 5001) || !dump(21, 5001) || !note(22, 64000) || !dump(22, 64000))
		return 0;
	mk_pass("vmcoreinfo: the host dumps a note, then a longer one");

	/* The file takes writes, but the host accepts only a complete record. */
	if (lookup("etc/vmcoreinfo", &vmci_key) != sizeof record ||
	    item(UDI_GIO_OP_READ, vmci_key, 0, record, sizeof record) != UDI_OK)
		return mk_fail("vmcoreinfo: no record");
	key = vmci_key;
	if (record[0] != 1 || record[2] != 1 || le32(record + 4) != 64000 + NOTE_CONTENT)
		return mk_fail("vmcoreinfo: formats %u and %u, size %u", record[0], record[2],
			       le32(record + 4));
	st = item(UDI_GIO_OP_WRITE, key, 8, record, sizeof record);
	if (st != UDI_STAT_DATA_ERROR)
		return mk_fail("fwcfg write past the end: status %x", st);
	memset(record, 0x5A, 8);
	st = item(UDI_GIO_OP_WRITE, key, 8, record, 8);
	memset(record, 0, sizeof record);
	if (st != UDI_OK || item(UDI_GIO_OP_READ, key, 0, record, sizeof record) != UDI_OK ||
	    record[2] != 1 || record[7] != 0 || record[8] != 0x5A || record[15] != 0x5A)
		return mk_fail("fwcfg write: status %x, or it reads differently", st);
	if (!dump(0, 0))
		return 0;
	mk_pass("fwcfg writes a part of a file, and not past its end");

	if (!note(23, 1))
		return 0;
	st = mk_gio(vmci, VMCOREINFO_OP_SET, 0, 0, 0, MS);
	if (st != UDI_OK)
		return mk_fail("vmcoreinfo withdrawal: status %x", st);
	return dump(0, 0) && mk_pass("vmcoreinfo: a withdrawn note is not in the dump");
}

#endif

static int
generation(mk_u8 *id)
{
	char text[3 + 2 * VMGENID_SIZE + 1];
	unsigned st, i;

	memset(id, 0, VMGENID_SIZE);
	st = mk_gio(genid, VMGENID_OP_GET, 0, id, VMGENID_SIZE, MS);
	if (st != UDI_OK)
		return mk_fail("vmgenid: status %x", st);
	udi_strcpy(text, "id ");
	for (i = 0; i < VMGENID_SIZE; i++)
		udi_snprintf(text + 3 + 2 * i, 3, "%02x", id[i]);
	return mk_host(text, 0, 0);
}

#ifdef MOVE
static void
moved(void)
{
	mk_u8 before[VMGENID_SIZE], after[VMGENID_SIZE];

	if (!note(24, 777) || !dump(24, 777) || (genid >= 0 && !generation(before)) ||
	    !mk_host("move", 0, 0))
		return;
	mk_pass("fwcfg: the guest goes on in another QEMU");
	/* The driver knows nothing of it. Its note is still there. */
	if (!dump(24, 777) || !part(0, PATTERN_SIZE))
		return;
	mk_pass("fwcfg and vmcoreinfo work there");
	if (genid >= 0 && generation(after)) {
		if (memcmp(before, after, sizeof before) == 0)
			mk_fail("vmgenid: the ID is still the same");
		else
			mk_pass("vmgenid: the ID has changed");
	}
}

#else
/* ---- many requests, and the end ------------------------------------------------------ */

static int
busy(void)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st, k, done = 0, refused = 0;

	/* Each takes long enough for the driver to let others in. */
	for (k = 0; k < MK_GIO_SLOTS; k++)
		if (mk_gio_start(items, (int)k, UDI_GIO_OP_READ, (unsigned long)big_key << 32,
				 buf, 0x80000) != 0)
			return mk_fail("fwcfg: request %u not sent", k);
	for (k = 0; k < MK_GIO_SLOTS; k++) {
		while (!mk_gio_done(items, (int)k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("fwcfg: no answer to request %u", k);
			mk_udi_run(1);
		}
		if (st == UDI_OK)
			done++;
		else if (st == UDI_STAT_BUSY)
			refused++;
		else
			return mk_fail("fwcfg: request %u: status %x", k, st);
	}
	if (done != 1 + QUEUE)
		return mk_fail("fwcfg: %u requests done, %u refused", done, refused);
	return mk_pass("fwcfg: %u requests at once, %u get BUSY", done, refused);
}

static unsigned
reload(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	_udi_MA_destroy_driver_by_name("udi_fwcfg");
	while (udi_strcmp(m->name, "udi_fwcfg") != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

static int
rebind(void)
{
	udi_size_t heap[2];
	unsigned st;
	int k, n = mk_gio_units();

	/* A note must go when the driver does, and the one that it replaced
	 * before that. */
	for (k = 0; k < 2; k++) {
		if (dma && k == 1 && (!note(26, 7) || !note(25, 3000) || !dump(25, 3000)))
			return 0;
		st = reload();
		if (st != UDI_OK || mk_bound("udi_fwcfg") != 1 || mk_gio_units() != n)
			return mk_fail("fwcfg bound again: status %x, %d units", st,
				       mk_gio_units());
		heap[k] = mk_udi_heap_used();
		/* find_units() would withdraw it. */
		if (dma && k == 1 && !dump(0, 0))
			return 0;
		items = vmci = genid = -1;
		if (!find_units() || !part(0, 5000))
			return 0;
	}
	if (heap[0] != heap[1])
		return mk_fail("fwcfg bound again: heap %lu -> %lu", (unsigned long)heap[0],
			       (unsigned long)heap[1]);
	return mk_pass("fwcfg bound again, twice, with the same heap in use");
}

static int
unbind(void)
{
	udi_size_t heap = mk_udi_heap_used();
	unsigned st = MK_GIO_TIMEOUT;
	int k;

	for (k = 0; k < LAST; k++)
		if (mk_gio_start(items, k, UDI_GIO_OP_READ, (unsigned long)big_key << 32, buf,
				 BIG_SIZE) != 0)
			return mk_fail("fwcfg: request %d not sent", k);
	(void)mk_udi_poll();
	if (mk_gio_done(items, 0, &st, 0))
		return mk_fail("fwcfg unbind: the first request is over already");
	if (!mk_unbind("udi_fwcfg", MS))
		return mk_fail("fwcfg unbind did not finish");
	for (k = 0; k < LAST; k++)
		if (!mk_gio_done(items, k, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("fwcfg unbind: request %d: status %x", k, st);
	if (mk_bound("udi_fwcfg") || mk_bound("giomap") || mk_udi_heap_used() >= heap)
		return mk_fail("fwcfg unbind: %d still bound, heap %lu -> %lu",
			       mk_bound("giomap"), (unsigned long)heap,
			       (unsigned long)mk_udi_heap_used());
	return mk_pass("fwcfg unbound during a request, %d terminated", LAST);
}

#endif

static void
test(void)
{
#ifndef MOVE
	mk_u8 id[VMGENID_SIZE];
#endif

	mk_udi_report();
	buf = mk_heap_alloc(BIG_SIZE, 16);
	if (!buf) {
		mk_fail("fwcfg: no memory");
		return;
	}
	if (!find_units() || !files() || !contents())
		return;
#ifdef MOVE
	moved();
#else
	if (!shared() || !refusals() || (dma && !coreinfo()))
		return;
	if (genid >= 0 && (!generation(id) || !mk_pass("vmgenid: the ID is the host's")))
		return;
	(void)(busy() && rebind() && unbind());
#endif
}

#ifdef __x86_64__
/* The second one is not there. The driver has to notice that. */
static const mk_isa_dev_t isa[] = {
	{ .vendor = 0x5145, .device = 0x0002, .reg = { { 0x510, 12, 0 } } },
	{ .vendor = 0x5145, .device = 0x0002, .reg = { { 0x540, 12, 0 } } },
	{ 0 }
};
MK_GROUP = { .name = NAME, .test = test, .isa = isa };
#else
MK_GROUP = { .name = NAME, .test = test, .compatible = "qemu,fw-cfg-mmio" };
#endif
