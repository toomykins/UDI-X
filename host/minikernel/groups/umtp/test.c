/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's usb-mtp through udi_umtp and the shared GIO client. drive.py looks at
 * the exported directory: each HOST request names one of its functions. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "umtp_gio.h"

#define MS		20000UL		/* more than any request takes */
#define ROOM		0x110000U	/* the largest object, and more */
#define STORAGE		0x00010001U
#define DATE		"20260102T030405"

enum { DEVICE_INFO = 0x1001, OPEN_SESSION, CLOSE_SESSION, STORAGE_IDS, STORAGE_INFO,
       NUM_OBJECTS, OBJECT_HANDLES, OBJECT_INFO, GET_OBJECT, DELETE_OBJECT = 0x100B,
       SEND_INFO, SEND_OBJECT, RESET_DEVICE = 0x1010, POWER_DOWN = 0x1013,
       PARTIAL_OBJECT = 0x101B };
enum { OK = 0x2001, UNSUPPORTED = 0x2005, BAD_STORAGE = 0x2008, BAD_HANDLE = 0x2009,
       READ_ONLY = 0x200E, BAD_PARENT = 0x201A };
enum { ADDED = 0x4002, REMOVED = 0x4003, CHANGED = 0x4007 };
enum { UNDEFINED = 0x3000, FOLDER = 0x3001 };

typedef struct {
	const char *name;
	unsigned seed, size;		/* as in run.sh. seed 0: a folder */
	unsigned handle;
} file_t;
static file_t files[] = {
	{ "empty.bin", 1, 0, 0 }, { "tiny.bin", 2, 1, 0 }, { "packet.bin", 3, 500, 0 },
	{ "pages.bin", 4, 8180, 0 }, { "large.bin", 5, 300001, 0 }, { "sub", 0, 0, 0 },
	{ "nested.bin", 6, 4097, 0 }
};
#define N_ROOT	6
#define LARGE	(&files[4])
#define SUB	(&files[5])
#define NESTED	(&files[6])

static const mk_pci_dev_t *hc;
static int full_speed;
static mk_u8 buf[UMTP_HEADER + ROOM];
static unsigned long got;		/* bytes in the last answer */
static unsigned param[5];		/* its response parameters */
static unsigned cancels = 2;		/* cancel requests so far, two at bind */
static unsigned timeout;		/* in ms, for transact(). 0: the driver's */
#define data	(buf + UMTP_HEADER)

/* ---- helpers ------------------------------------------------------------- */

static int
host(const char *fmt, ...)
{
	char text[320];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(text, sizeof text, fmt, ap);
	va_end(ap);
	return mk_host(text, 0, 0);
}

static unsigned
get16(const mk_u8 *p)
{
	return p[0] | p[1] << 8;
}

static unsigned
get32(const mk_u8 *p)
{
	return get16(p) | get16(p + 2) << 16;
}

static void
put32(mk_u8 *p, unsigned v)
{
	p[0] = (mk_u8)v;
	p[1] = (mk_u8)(v >> 8);
	p[2] = (mk_u8)(v >> 16);
	p[3] = (mk_u8)(v >> 24);
}

static unsigned
finish(int slot)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	while (!mk_gio_done(0, slot, &st, &got)) {
		if (mk_ticks > end)
			return MK_GIO_TIMEOUT;
		if (!mk_udi_poll())
			mk_idle();
	}
	return st;
}

static void
header(mk_u8 *p, unsigned code, unsigned p1, unsigned p2, unsigned p3)
{
	memset(p, 0, UMTP_HEADER);
	put32(p, code);
	put32(p + 4, p1);
	put32(p + 8, p2);
	put32(p + 12, p3);
}

/*
 * A transaction with size bytes of data, or of room for it. The result is the
 * response code (0x2000 and up) or the driver's status (below that, or
 * MK_GIO_*). got becomes the size of the answer's data.
 */
static unsigned
transact(unsigned op, unsigned code, unsigned p1, unsigned p2, unsigned p3, unsigned size)
{
	unsigned st, i;

	header(buf, code, p1, p2, p3);
	/* timeout_ms is where the shared client puts the low half of an offset */
	if (mk_gio_start(0, 0, op, timeout, buf, UMTP_HEADER + size) != 0)
		return MK_GIO_FAILED;
	st = finish(0);
	if (st != UDI_OK)
		return st;
	if (got < UMTP_HEADER || got > UMTP_HEADER + size)
		return MK_GIO_SHORT;
	got -= UMTP_HEADER;
	for (i = 0; i < 5; i++)
		param[i] = get32(buf + 4 + 4 * i);
	return get32(buf);
}

static unsigned
command(unsigned code, unsigned p1, unsigned p2, unsigned p3)
{
	return transact(UMTP_OP_COMMAND, code, p1, p2, p3, ROOM);
}

static int
expect(const char *what, unsigned have, unsigned want)
{
	return have == want || mk_fail("umtp: %s: %x, not %x", what, have, want);
}

/* An MTP string is a count and UTF-16 with a final 0. The next one, or 0. */
static const mk_u8 *
string(const mk_u8 *p, char *text, unsigned size)
{
	unsigned n, i;

	if (!p || p >= data + got)
		return 0;
	n = *p++;
	if (p + 2 * n > data + got || n > size)
		return 0;
	text[0] = 0;
	for (i = 0; i < n; i++)
		text[i] = p[2 * i + 1] ? '?' : (char)p[2 * i];
	return n && text[n - 1] ? 0 : p + 2 * n;
}

static int
same(const char *a, const char *b)
{
	return strlen(a) == strlen(b) && memcmp(a, b, strlen(a)) == 0;
}

static int
content(const char *name, unsigned seed, unsigned from, unsigned size)
{
	unsigned i;

	if (got != size)
		return mk_fail("umtp: %s: %lu bytes, not %u", name, got, size);
	for (i = 0; i < size; i++)
		if (data[i] != mk_pattern(seed, from + i))
			return mk_fail("umtp: %s: byte %u is %02x, not %02x", name, from + i,
				       data[i], mk_pattern(seed, from + i));
	return 1;
}

/* What the device says about an object: its format, size, parent and name. */
typedef struct {
	unsigned format, size, parent;
	char name[256], created[32], modified[32];
} info_t;

static int
info(unsigned handle, info_t *f)
{
	const mk_u8 *p;

	if (!expect("GetObjectInfo", command(OBJECT_INFO, handle, 0, 0), OK))
		return 0;
	if (got < 56 || get32(data) != STORAGE)
		return mk_fail("umtp: ObjectInfo of %lu bytes", got);
	f->format = get16(data + 4);
	f->size = get32(data + 8);
	f->parent = get32(data + 38);
	p = string(data + 52, f->name, sizeof f->name);
	p = string(p, f->created, sizeof f->created);
	p = string(p, f->modified, sizeof f->modified);
	return p || mk_fail("umtp: ObjectInfo: bad strings");
}

/* Find the n objects of f in parent, which has no others. */
static int
list(unsigned parent, file_t *f, unsigned n)
{
	static mk_u8 handles[4 * 16];
	unsigned count, i, k;
	info_t x;

	if (!expect("GetNumObjects", command(NUM_OBJECTS, STORAGE, 0, parent), OK) ||
	    !expect("number of objects", param[0], n) ||
	    !expect("GetObjectHandles", command(OBJECT_HANDLES, STORAGE, 0, parent), OK))
		return 0;
	count = get32(data);
	if (count != n || got != 4 + 4 * n || n > 16)
		return mk_fail("umtp: %u handles in %lu bytes, not %u", count, got, n);
	memcpy(handles, data + 4, 4 * n);
	for (i = 0; i < n; i++) {
		if (!info(get32(handles + 4 * i), &x))
			return 0;
		for (k = 0; k < n && !same(f[k].name, x.name); k++)
			;
		if (k == n || f[k].handle)
			return mk_fail("umtp: unexpected object \"%s\"", x.name);
		f[k].handle = get32(handles + 4 * i);
		if (x.format != (f[k].seed ? UNDEFINED : FOLDER) ||
		    (f[k].seed && (x.size != f[k].size || !same(x.modified, DATE))))
			return mk_fail("umtp: \"%s\": format %x, %u bytes, modified %s", x.name,
				       x.format, x.size, x.modified);
	}
	return 1;
}

/* ---- the checks, in order ------------------------------------------------ */

static int
describe(void)
{
	char name[4][64];
	const mk_u8 *p = data + 8;
	unsigned i, n, access, found = 0;

	if (!expect("GetDeviceInfo", command(DEVICE_INFO, 0, 0, 0), OK))
		return 0;
	p = string(p, name[0], 64);		/* the vendor extension */
	if (!p)
		return mk_fail("umtp: DeviceInfo of %lu bytes", got);
	p += 2;
	for (i = 0; i < 5; i++) {		/* operations first */
		for (n = get32(p), p += 4; n && p < data + got; n--, p += 2)
			found |= i == 0 && get16(p) == PARTIAL_OBJECT;
	}
	for (i = 0; i < 4; i++)
		p = string(p, name[i], 64);
	if (!p || !found || !same(name[0], "QEMU") || !same(name[1], "QEMU filesharing"))
		return mk_fail("umtp: DeviceInfo is wrong");
	if (!expect("GetStorageIDs", command(STORAGE_IDS, 0, 0, 0), OK) ||
	    !expect("storage", get32(data + 4), STORAGE) ||
	    !expect("GetStorageInfo", command(STORAGE_INFO, STORAGE, 0, 0), OK))
		return 0;
	p = string(data + 26, name[2], 64);
	access = get16(data + 4);		/* 0 read and write, 1 read only */
	if (!p || !same(name[2], "files") || access != (unsigned)same(mk_variant(), "readonly"))
		return mk_fail("umtp: storage \"%s\", access %u", name[2], access);
	return mk_pass("umtp: \"%s\", storage \"%s\"", name[1], name[2]);
}

static int
listing(void)
{
	return list(0xFFFFFFFF, files, N_ROOT) && list(SUB->handle, NESTED, 1) &&
	       mk_pass("umtp: %u files and a folder, with sizes and dates", N_ROOT);
}

static int
reading(void)
{
	static const struct { unsigned at, size, want; } part[] = {
		{ 0, 1, 1 }, { 1, 500, 500 }, { 4095, 4084, 4084 }, { 12345, 70000, 70000 },
		{ 300000, 100, 1 }, { 300001, 100, 0 }, { 400000, 5, 0 }, { 7, 0, 0 }
	};
	mk_u64 before = mk_irq_count(hc->irq);
	unsigned i;

	for (i = 0; i < 7; i++) {
		if (!files[i].seed)
			continue;
		memset(data, 0xEE, files[i].size);
		if (!expect(files[i].name, command(GET_OBJECT, files[i].handle, 0, 0), OK) ||
		    !content(files[i].name, files[i].seed, 0, files[i].size))
			return 0;
		/* room for exactly that much */
		if (!expect(files[i].name, transact(UMTP_OP_COMMAND, GET_OBJECT, files[i].handle,
						    0, 0, files[i].size), OK) ||
		    !content(files[i].name, files[i].seed, 0, files[i].size))
			return 0;
	}
	for (i = 0; i < sizeof part / sizeof part[0]; i++)
		if (!expect("GetPartialObject", command(PARTIAL_OBJECT, LARGE->handle,
							part[i].at, part[i].size), OK) ||
		    !content("part of large.bin", LARGE->seed, part[i].at, part[i].want) ||
		    !expect("its response", param[0], part[i].want))
			return 0;
	if (mk_irq_count(hc->irq) == before)
		return mk_fail("umtp: no interrupt on line %d", hc->irq);
	return mk_pass("umtp: 6 files of 0 to 300001 bytes and 8 parts of one");
}

/* An ObjectInfo of size bytes that promises a name of n characters. */
static unsigned
promise(unsigned n, unsigned size)
{
	memset(data, 0, size);
	put32(data, STORAGE);
	data[52] = (mk_u8)n;
	return transact(UMTP_OP_SEND, SEND_INFO, STORAGE, 0, 0, size);
}

/* The device says no, or the driver does. */
static int
errors(void)
{
	return expect("bad handle", command(GET_OBJECT, 4711, 0, 0), BAD_HANDLE) &&
	       expect("its data", (unsigned)got, 0) &&
	       expect("a folder's data", command(GET_OBJECT, SUB->handle, 0, 0), BAD_HANDLE) &&
	       expect("bad storage", command(STORAGE_INFO, 5, 0, 0), BAD_STORAGE) &&
	       expect("a file's children", command(OBJECT_HANDLES, STORAGE, 0, LARGE->handle),
		      BAD_PARENT) &&
	       expect("unknown operation", command(0x9999, 0, 0, 0), UNSUPPORTED) &&
	       expect("with a little data", transact(UMTP_OP_SEND, 0x9999, 0, 0, 0, 100),
		      UNSUPPORTED) &&
	       expect("with much data", transact(UMTP_OP_SEND, 0x9999, 0, 0, 0, 20000),
		      UNSUPPORTED) &&
	       expect("OpenSession", command(OPEN_SESSION, 2, 0, 0), UDI_STAT_NOT_SUPPORTED) &&
	       expect("CloseSession", command(CLOSE_SESSION, 0, 0, 0), UDI_STAT_NOT_SUPPORTED) &&
	       expect("ResetDevice", command(RESET_DEVICE, 0, 0, 0), UDI_STAT_NOT_SUPPORTED) &&
	       expect("PowerDown", command(POWER_DOWN, 0, 0, 0), UDI_STAT_NOT_SUPPORTED) &&
	       expect("operation 11001", command(0x11001, 0, 0, 0), UDI_STAT_NOT_UNDERSTOOD) &&
	       expect("SendObject alone", transact(UMTP_OP_SEND, SEND_OBJECT, 0, 0, 0, 5),
		      UDI_STAT_INVALID_STATE) &&
	       expect("short ObjectInfo", transact(UMTP_OP_SEND, SEND_INFO, 0, 0, 0, 55),
		      UDI_STAT_NOT_UNDERSTOOD) &&
	       expect("long ObjectInfo", transact(UMTP_OP_SEND, SEND_INFO, 0, 0, 0, 2097),
		      UDI_STAT_NOT_UNDERSTOOD) &&
	       expect("name of 2 in 59 bytes", promise(2, 59), UDI_STAT_NOT_UNDERSTOOD) &&
	       expect("name of 255 in 100 bytes", promise(255, 100), UDI_STAT_NOT_UNDERSTOOD) &&
	       expect("READ", mk_gio(0, UDI_GIO_OP_READ, 0, buf, 100, MS),
		      UDI_STAT_NOT_SUPPORTED) &&
	       expect("no header", mk_gio(0, UMTP_OP_COMMAND, 0, buf, 23, MS),
		      UDI_STAT_NOT_UNDERSTOOD) &&
	       expect("no buffer", mk_gio(0, UMTP_OP_COMMAND, 0, 0, 0, MS),
		      UDI_STAT_NOT_UNDERSTOOD) &&
	       expect("short event", mk_gio(0, UMTP_OP_EVENT, 0, buf, 19, MS),
		      UDI_STAT_NOT_UNDERSTOOD) &&
	       mk_pass("umtp: errors of the device passed on, bad requests refused");
}

/* Data that does not fit cancels the transaction, not the session. A device
 * that still had it would answer the next command with a stall. */
static int
overrun(void)
{
	return expect("one byte too many", transact(UMTP_OP_COMMAND, GET_OBJECT, LARGE->handle, 0,
						    0, LARGE->size - 1), UDI_STAT_DATA_OVERRUN) &&
	       expect("no room", transact(UMTP_OP_COMMAND, GET_OBJECT, NESTED->handle, 0, 0, 0),
		      UDI_STAT_DATA_OVERRUN) &&
	       expect("afterwards", command(GET_OBJECT, NESTED->handle, 0, 0), OK) &&
	       content("nested.bin", NESTED->seed, 0, NESTED->size) &&
	       host("cancelled %u", cancels += 2) &&
	       mk_pass("umtp: two transactions cancelled, the next one is fine");
}

static unsigned
announce(unsigned parent, const char *name, unsigned format, unsigned size)
{
	unsigned n = (unsigned)strlen(name), i;
	mk_u8 *p = data;

	memset(p, 0, 52);
	put32(p, STORAGE);
	p[4] = (mk_u8)format;
	p[5] = (mk_u8)(format >> 8);
	put32(p + 8, size);
	put32(p + 38, parent);
	p += 52;
	*p++ = (mk_u8)(n + 1);
	for (i = 0; i <= n; i++) {
		*p++ = (mk_u8)name[i];		/* and the final 0 */
		*p++ = 0;
	}
	*p++ = 0;				/* two dates and keywords */
	*p++ = 0;
	*p++ = 0;
	return transact(UMTP_OP_SEND, SEND_INFO, STORAGE, parent, 0, (unsigned)(p - data));
}

static unsigned
store(unsigned seed, unsigned size)
{
	unsigned i;

	for (i = 0; i < size; i++)
		data[i] = mk_pattern(seed, i);
	return transact(UMTP_OP_SEND, SEND_OBJECT, 0, 0, 0, size);
}

/*
 * In the slow boot 4 KiB take 64 ms and a packet takes 1 ms. The controller's
 * driver makes 30 to 40 ms of a timeout of 30 ms. So a command gets through and
 * 4 KiB of data do not, in either direction. If the host is so busy that some
 * do, more follow. If it is so busy that the command does not get through, the
 * capture shows no data, and the transaction is tried again.
 */
#define TRIES	20

static int
in_data(const char *request)
{
	char reply[8];

	cancels++;
	return mk_host(request, reply, sizeof reply) && same(reply, "yes");
}

static int
late(void)
{
	unsigned out, in, i;

	for (i = 0; i < TRIES; i++) {
		timeout = 0;
		if (!expect("ObjectInfo", announce(0, "late.bin", UNDEFINED, 60000), OK))
			return 0;
		timeout = 30;
		out = store(1, 60000);
		timeout = 300;
		if (!expect("SendObject in 30 ms", out, UDI_STAT_TIMEOUT))
			return 0;
		if (in_data("in_data SEND"))
			break;
	}
	if (i == TRIES)
		return mk_fail("umtp: no SendObject timed out in its data");
	if (!expect("reading after it", command(GET_OBJECT, NESTED->handle, 0, 0), OK) ||
	    !content("nested.bin", NESTED->seed, 0, NESTED->size))
		return 0;
	for (i = 0; i < TRIES; i++) {
		timeout = 30;
		in = command(GET_OBJECT, LARGE->handle, 0, 0);
		timeout = 0;
		if (!expect("GetObject in 30 ms", in, UDI_STAT_TIMEOUT))
			return 0;
		if (in_data("in_data GET"))
			break;
	}
	if (i == TRIES)
		return mk_fail("umtp: no GetObject timed out in its data");
	return expect("reading after it", command(GET_OBJECT, NESTED->handle, 0, 0), OK) &&
	       content("nested.bin", NESTED->seed, 0, NESTED->size) &&
	       expect("the object again", store(1, 60000), UDI_STAT_INVALID_STATE) &&
	       host("missing late.bin") &&
	       expect("ObjectInfo", announce(0, "late.bin", UNDEFINED, 5000), OK) &&
	       expect("SendObject", store(1, 5000), OK) && host("written late.bin 1 5000") &&
	       host("cancelled %u", cancels) &&
	       mk_pass("umtp: two transactions timed out, the next ones are fine");
}

/*
 * Files of sizes around the ends of packets, pages and QEMU's buffer. Those
 * that its device cannot take are refused before it gets anything: large ones,
 * and at full speed all that fill the last packet.
 */
static int
writing(void)
{
	static const unsigned size[] = {
		0, 1, 51, 53, 57, 63, 64, 52, 499, 500, 501, 4083, 4084, 4085, 4090, 8176, 12281,
		524275, 524276, 524277, 524287, 524288, 524345, 528377, 600000,
		524340, 1048569
	};
	unsigned i, n, left = 0, st, large;
	char name[3];

	for (i = 0; i < sizeof size / sizeof size[0]; i++) {
		n = size[i] + 12;
		large = size[i] >= 524288;
		name[0] = 'w';
		name[1] = (char)('a' + i);
		name[2] = 0;
		if (!expect("SendObjectInfo", announce(0, name, UNDEFINED, size[i]), OK) ||
		    !expect("its storage", param[0], STORAGE))
			return 0;
		st = OK;
		if (full_speed ? n % 64 == 0 || (large && n % 64 < 12) :
				 large && (n % 64 == 0 || n % 524288 < 12))
			st = UDI_STAT_NOT_SUPPORTED;
		if (store(100 + i, size[i]) != st)
			return mk_fail("umtp: writing %u bytes: not %x", size[i], st);
		if (st != OK)
			left++;
		else if (!host("written %s %u %u", name, 100 + i, size[i]))
			return 0;
	}
	cancels += left;		/* the ObjectInfos of those refused */
	return mk_pass("umtp: %u files written, %u refused", i - left, left);
}

/*
 * Names of many lengths. At full speed some of the datasets end with a packet
 * that QEMU would take for a shorter name.
 */
static int
names(void)
{
	static const mk_u8 more[] = { 60, 61, 62, 100, 220, 221, 222, 250 };
	char name[256];
	unsigned n, i;

	for (i = 0; i < 40 + sizeof more; i++) {
		n = i < 40 ? i + 3 : more[i - 40];
		memset(name, 'n', n);
		name[n] = 0;
		if (!expect("SendObjectInfo", announce(0, name, UNDEFINED, 0), OK) ||
		    !expect("SendObject", store(0, 0), OK))
			return 0;
	}
	return host("names 3 42 60 61 62 100 220 221 222 250") &&
	       mk_pass("umtp: %u files with names of 3 to 250 characters", i);
}

static unsigned last;			/* the file announced last */

/* What becomes of an ObjectInfo without its object, or with another one. */
static int
announcements(void)
{
	return expect("first ObjectInfo", announce(0, "lost.bin", UNDEFINED, 10), OK) &&
	       expect("second ObjectInfo", announce(0, "kept.bin", UNDEFINED, 100), OK) &&
	       expect("another size", store(50, 99), UDI_STAT_NOT_UNDERSTOOD) &&
	       expect("the right one", store(50, 100), OK) &&
	       expect("once more", store(50, 100), UDI_STAT_INVALID_STATE) &&
	       host("written kept.bin 50 100") && host("missing lost.bin") &&
	       expect("size not known", announce(0, "unknown.bin", UNDEFINED, 0xFFFFFFFF), OK) &&
	       (last = param[2], 1) &&
	       expect("its data", store(52, 5001), OK) && host("written unknown.bin 52 5001") &&
	       host("cancelled %u", ++cancels) &&
	       mk_pass("umtp: a second ObjectInfo replaces the first, wrong sizes are refused");
}

/* ---- events -------------------------------------------------------------- */

static unsigned event[UMTP_EVENT_SIZE / 4];

static int
next_event(void)
{
	mk_u8 b[UMTP_EVENT_SIZE];
	unsigned i, st;

	st = mk_gio(0, UMTP_OP_EVENT, 0, b, sizeof b, MS);
	for (i = 0; i < UMTP_EVENT_SIZE / 4; i++)
		event[i] = get32(b + 4 * i);
	return expect("EVENT", st, UDI_OK);
}

/* Wait for an event for the object, or for any if handle is 0. The other ones
 * come from what the guest did before. */
static int
wait_event(unsigned code, unsigned handle)
{
	mk_u64 end = mk_ticks + MS;

	while (mk_ticks < end) {
		if (!next_event())
			return 0;
		if (event[0] == code && (!handle || event[1] == handle))
			return 1;
		if (!event[0])
			mk_udi_run(5);
	}
	return mk_fail("umtp: no event %x for %x", code, handle);
}

static unsigned
format(char *to, unsigned long size, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(to, size, fmt, ap);
	va_end(ap);
	return (unsigned)strlen(to);
}

/*
 * All that has happened so far came in many more events than fit. The xHCI model
 * hands out one per 64 ms, so on a fast host most are still to come, and a client
 * that reads at once misses none. drive.py waits until the last file's event has
 * been on the wire and the next transfer finds none. Then the driver must have the
 * last ones on the wire, in order, and the number of the others.
 */
static int
drain(void)
{
	char text[16 * UMTP_MAX_EVENTS] = "";
	unsigned n = 0, lost = 0, at = 0;

	if (!host("events_sent %u", last))
		return 0;
	if (mk_gio_events(0, 0) == 0)
		return mk_fail("umtp: no event indication");
	for (;;) {
		if (!next_event())
			return 0;
		lost += event[4];
		if (!event[0])
			break;
		if (n++ == UMTP_MAX_EVENTS)
			return mk_fail("umtp: more than %u events in the queue", UMTP_MAX_EVENTS);
		at += format(text + at, sizeof text - at, " %x:%x", event[0], event[1]);
	}
	return host("events_read %u%s", lost, text) &&
	       mk_pass("umtp: the last %u events read, %u older ones lost", n, lost);
}

static int
folder(void)
{
	unsigned made, inner;

	if (!expect("new folder", announce(0, "made", FOLDER, 0), OK))
		return 0;
	made = param[2];
	if (!wait_event(ADDED, made) || !host("folder made") ||
	    !expect("SendObject for a folder", store(0, 0), UDI_STAT_INVALID_STATE) ||
	    !expect("file in it", announce(made, "inner.bin", UNDEFINED, 1234), OK) ||
	    !expect("its folder", param[1], made) ||
	    !expect("its data", store(51, 1234), OK) || !host("written made/inner.bin 51 1234") ||
	    !expect("folder's handles", command(OBJECT_HANDLES, STORAGE, 0, made), OK) ||
	    !expect("their number", get32(data), 1))
		return 0;
	inner = get32(data + 4);
	return expect("reading it", command(GET_OBJECT, inner, 0, 0), OK) &&
	       content("inner.bin", 51, 0, 1234) &&
	       expect("deleting it", command(DELETE_OBJECT, inner, 0, 0), OK) &&
	       host("missing made/inner.bin") &&
	       expect("deleting the folder", command(DELETE_OBJECT, made, 0, 0), OK) &&
	       host("missing made") &&
	       mk_pass("umtp: folder and file in it made and deleted");
}

/* The host makes, changes and deletes a file. */
static int
changes(void)
{
	unsigned before = mk_gio_events(0, 0), handle, code;
	info_t x;

	if (!host("create new.bin 60 5000") || !wait_event(ADDED, 0))
		return 0;
	handle = event[1];
	if (!info(handle, &x))
		return 0;
	if (!same(x.name, "new.bin") || x.size != 5000)
		return mk_fail("umtp: new object \"%s\" of %u bytes", x.name, x.size);
	if (!expect("GetObject", command(GET_OBJECT, handle, 0, 0), OK) ||
	    !content("new.bin", 60, 0, 5000) ||
	    !host("change new.bin 61 5000") || !wait_event(CHANGED, handle) ||
	    !expect("GetObject", command(GET_OBJECT, handle, 0, 0), OK) ||
	    !content("changed new.bin", 61, 0, 5000) ||
	    !host("delete new.bin") || !wait_event(REMOVED, handle) ||
	    !expect("deleted object", command(GET_OBJECT, handle, 0, 0), BAD_HANDLE))
		return 0;
	if (mk_gio_events(0, &code) < before + 3 || code != UMTP_EVENT_QUEUED)
		return mk_fail("umtp: %u indications", mk_gio_events(0, 0) - before);
	return mk_pass("umtp: events for a file that the host makes, changes and deletes");
}

/* ---- several requests ---------------------------------------------------- */

static mk_u8 many[UMTP_QUEUE + 2][UMTP_HEADER + 500];

static int
queue(void)
{
	unsigned k, st, want;

	for (k = 0; k < UMTP_QUEUE + 2; k++) {
		header(many[k], PARTIAL_OBJECT, LARGE->handle, 1000 * k, 500);
		if (mk_gio_start(0, (int)k, UMTP_OP_COMMAND, 0, many[k], sizeof many[k]) != 0)
			return mk_fail("umtp: request %u not sent", k);
	}
	for (k = 0; k < UMTP_QUEUE + 2; k++) {
		want = k <= UMTP_QUEUE ? UDI_OK : UDI_STAT_BUSY;
		st = finish((int)k);
		if (st != want)
			return mk_fail("umtp: request %u: status %x, not %x", k, st, want);
		if (st != UDI_OK)
			continue;
		memcpy(buf, many[k], sizeof many[k]);
		got -= UMTP_HEADER;
		if (!expect("queued request", get32(buf), OK) ||
		    !content("queued part", LARGE->seed, 1000 * k, 500))
			return 0;
	}
	return mk_pass("umtp: queue of %u requests", UMTP_QUEUE + 1);
}

static unsigned long heap;		/* used without a device */

static int gone(void) { return !mk_bound("udi_umtp") && !mk_bound("giomap"); }
static int ready(void) { return mk_gio_units() == 1; }

/* The plug is pulled while the guest reads all the time. */
static int
unplug(void)
{
	static mk_u8 second[UMTP_HEADER + 300001];
	unsigned st = UDI_OK, st2 = UDI_OK, reads = 0;
	mk_u64 end = mk_ticks + 30000;

	mk_printf("HOST: unplug\n");		/* like mk_host(), but go on */
	while (st == UDI_OK && st2 == UDI_OK) {
		header(buf, GET_OBJECT, LARGE->handle, 0, 0);
		header(second, GET_OBJECT, LARGE->handle, 0, 0);
		if (mk_ticks > end ||
		    mk_gio_start(0, 0, UMTP_OP_COMMAND, 0, buf, sizeof second) != 0 ||
		    mk_gio_start(0, 1, UMTP_OP_COMMAND, 0, second, sizeof second) != 0)
			return mk_fail("umtp: nothing noticed after %u reads", reads);
		st = finish(0);
		st2 = finish(1);
		reads++;
	}
	if (st != UDI_STAT_NOT_RESPONDING && st != UDI_OK)
		return mk_fail("umtp: unplugged: status %x", st);
	if (!expect("waiting request", st2, UDI_STAT_NOT_RESPONDING))
		return 0;
	if (!mk_wait(gone, MS))
		return mk_fail("umtp: still bound after the unplugging");
	mk_udi_run(500);
	heap = mk_udi_heap_used();
	return mk_pass("umtp: unplugged during a transaction");
}

/* Unbind another device's driver when it has requests, or an ObjectInfo. */
static int
unbind(int round)
{
	static const char *const what[] = {
		"reading", "writing", "holding an ObjectInfo"
	};
	static file_t again = { "again.bin", 7, 300001, 0 };
	unsigned k, st, n = round < 2 ? 4 : 0;
	mk_u64 irqs;

	if (!host("plug") || !mk_wait(ready, MS))
		return mk_fail("umtp: the next device is not bound");
	again.handle = 0;
	if (!list(0xFFFFFFFF, &again, 1))
		return 0;
	if (round > 0 && !expect("ObjectInfo", announce(0, "half.bin", UNDEFINED, 600000), OK))
		return 0;
	irqs = mk_irq_count(hc->irq);
	header(buf, round ? SEND_OBJECT : GET_OBJECT, again.handle, 0, 0);
	for (k = 0; k < n; k++) {
		if (k > 0)
			header(many[k], GET_OBJECT, again.handle, 0, 0);
		if (mk_gio_start(0, (int)k, k || !round ? UMTP_OP_COMMAND : UMTP_OP_SEND, 0,
				 k ? many[k] : buf, k ? sizeof many[k] :
				 UMTP_HEADER + (round ? 600000 : 300001)) != 0)
			return mk_fail("umtp: request %u not sent", k);
	}
	while (n && mk_irq_count(hc->irq) < irqs + 6)
		(void)mk_udi_poll();
	if (!mk_unbind("udi_umtp", MS))
		return mk_fail("umtp: unbind did not finish");
	for (k = 0; k < n; k++)
		if (!mk_gio_done(0, (int)k, &st, 0) || st != UDI_STAT_TERMINATED)
			return mk_fail("umtp: unbind: request %u: status %x", k, st);
	if (!host("closed") || !host("unplug"))
		return 0;
	mk_udi_run(1000);
	if (!gone() || mk_udi_heap_used() > heap)
		return mk_fail("umtp: heap grew from %lu to %lu bytes", heap, mk_udi_heap_used());
	return mk_pass("umtp: unbound while %s, session closed, nothing left", what[round]);
}

/* A device that is read only. */
static int
refusals(void)
{
	return expect("DeleteObject", command(DELETE_OBJECT, LARGE->handle, 0, 0), READ_ONLY) &&
	       /* QEMU halts the endpoint here instead of saying the same. */
	       expect("SendObjectInfo", announce(0, "new.bin", UNDEFINED, 5),
		      UDI_STAT_HW_PROBLEM) &&
	       expect("SendObject", store(1, 5), UDI_STAT_INVALID_STATE) &&
	       expect("GetObject", command(GET_OBJECT, NESTED->handle, 0, 0), OK) &&
	       content("nested.bin", NESTED->seed, 0, NESTED->size) &&
	       host("cancelled %u", ++cancels) &&
	       mk_pass("umtp: nothing written to a store that is read only");
}

static void
test(void)
{
	static const mk_u16 id[4][2] = {	/* xHCI, EHCI, UHCI, OHCI */
		{ 0x1b36, 0x000d }, { 0x8086, 0x293a }, { 0x8086, 0x7020 }, { 0x106b, 0x003f }
	};
	int i;

	for (i = 0; !hc && i < 4; i++) {
		hc = mk_pci_by_id(id[i][0], id[i][1], 0);
		full_speed = i >= 2;
	}
	if (!hc || !mk_wait(ready, MS)) {
		mk_fail("umtp: no device bound");
		return;
	}
	mk_udi_report();
	if (!describe() || !listing())
		return;
	if (same(mk_variant(), "slow")) {
		if (late())
			(void)host("bye");
		return;
	}
	if (!reading())
		return;
	if (same(mk_variant(), "readonly")) {
		if (refusals())
			(void)host("bye");
		return;
	}
	if (!errors() || !overrun() || !writing() || !names() || !announcements() || !drain() ||
	    !folder() || !changes() || !queue() || !unplug())
		return;
	for (i = 0; i < 3; i++)
		if (!unbind(i))
			return;
	(void)host("bye");
}

MK_GROUP = { .name = "umtp", .test = test };
