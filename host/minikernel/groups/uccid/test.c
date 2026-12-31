/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's usb-ccid through udi_uccid and the shared GIO client. drive.py is the
 * card, or checks what QEMU's own card says. Each HOST request names one of
 * its methods. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "uccid_gio.h"

#define MS		20000UL		/* more than any request takes */
#define FILE_SIZE	8192U
#define ROOM		(UCCID_MAX_TPDU + 4)

/* streams, as in drive.py */
enum { READ = 1, WRITE, INFO };

/* the card's instructions: class 00 as in ISO 7816-4, 80 for the test */
enum { SELECT = 0xA4, READ_BINARY = 0xB0, GET_RESPONSE = 0xC0, UPDATE_BINARY = 0xD6 };
enum { LONG = 0x10, FAIL = 0x20, EMPTY = 0x30, SLOW = 0x40, SILENT = 0x50, PLAIN = 0x60 };

static const mk_pci_dev_t *hc;
static mk_u8 buf[ROOM];
static unsigned long got;		/* bytes in the last answer */

/* ---- helpers ------------------------------------------------------------- */

static const char digits[] = "0123456789abcdef";

static int
host(const char *fmt, ...)
{
	char text[120];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(text, sizeof text, fmt, ap);
	va_end(ap);
	return mk_host(text, 0, 0);
}

static unsigned
get32(const mk_u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (unsigned)p[3] << 24;
}

static unsigned
finish(int slot)
{
	mk_u64 end = mk_ticks + MS;
	unsigned st;

	while (!mk_gio_done(0, slot, &st, &got)) {
		if (mk_ticks > end)
			return MK_GIO_TIMEOUT;
		mk_udi_run(1);
	}
	return st;
}

/* An operation with room for size bytes in buf. */
static unsigned
op(unsigned what, unsigned long size)
{
	return mk_gio_start(0, 0, what, 0, buf, size) != 0 ? MK_GIO_FAILED : finish(0);
}

/* Send n bytes of p, which has room for size. */
static int
send(int slot, mk_u8 *p, unsigned n, unsigned long size, unsigned long timeout)
{
	return mk_gio_start(0, slot, UCCID_OP_EXCHANGE, n | timeout << 32, p, size) == 0;
}

static void
header(mk_u8 *p, unsigned cla, unsigned ins, unsigned p12, unsigned p3)
{
	p[0] = (mk_u8)cla;
	p[1] = (mk_u8)ins;
	p[2] = (mk_u8)(p12 >> 8);
	p[3] = (mk_u8)p12;
	p[4] = (mk_u8)p3;
}

/* A command whose data, if any, is in buf behind the header. */
static unsigned
command(unsigned cla, unsigned ins, unsigned p12, unsigned p3, unsigned data,
	unsigned long timeout)
{
	header(buf, cla, ins, p12, p3);
	return send(0, buf, 5 + data, ROOM, timeout) ? finish(0) : MK_GIO_FAILED;
}

/* The answer to command() has n bytes and these status bytes. */
static int
expect(const char *what, unsigned st, unsigned n, unsigned sw)
{
	if (st == UDI_OK && got == n + 2 && (unsigned)(buf[n] << 8 | buf[n + 1]) == sw)
		return 1;
	return mk_fail("uccid: %s: status %x, %lu bytes: %02x %02x ...", what, st, got,
		       buf[0], buf[1]);
}

/* Give the host n bytes: "name offset hex", in pieces that fit on a line. */
static int
show(const char *name, const mk_u8 *p, unsigned n)
{
	char hex[2 * 40 + 1];
	unsigned at, i;

	for (at = 0; at < n; at += i) {
		for (i = 0; i < 40 && at + i < n; i++) {
			hex[2 * i] = digits[p[at + i] >> 4];
			hex[2 * i + 1] = digits[p[at + i] & 15];
		}
		hex[2 * i] = 0;
		if (!host("%s %u %s", name, at, hex))
			return 0;
	}
	return 1;
}

static int
refused(const char *what, unsigned st, unsigned want)
{
	return st == want || mk_fail("uccid: %s: status %x, not %x", what, st, want);
}

static int
plain(void)
{
	return expect("plain command", command(0x80, PLAIN, 0x1234, 0, 0, 0), 0, 0x9000);
}

/* ---- the slot ------------------------------------------------------------ */

static unsigned changes;		/* as this test expects them */
static unsigned events;

static int event_came(void) { return mk_gio_events(0, 0) != events; }

static int
slot(unsigned state)
{
	unsigned st = op(UCCID_OP_STATUS, UCCID_STATUS_SIZE);

	if (st != UDI_OK || got != UCCID_STATUS_SIZE || get32(buf) != state ||
	    get32(buf + 4) != changes)
		return mk_fail("uccid: slot status %x: state %u after %u changes, not %u and %u",
			       st, get32(buf), get32(buf + 4), state, changes);
	return 1;
}

/* Wait for the event of one more change. */
static int
changed(unsigned state)
{
	unsigned code;

	if (!mk_wait(event_came, MS))
		return mk_fail("uccid: no event for a changed slot");
	mk_udi_run(5);
	if (mk_gio_events(0, &code) != ++events || code != UCCID_EVENT_SLOT)
		return mk_fail("uccid: %u events instead of 1, code %u",
			       mk_gio_events(0, 0) - events + 1, code);
	changes++;
	return slot(state);
}

/* The host compares the ATR with the card's. */
static int
power_on(void)
{
	unsigned st = op(UCCID_OP_POWER_ON, UCCID_MAX_ATR);

	if (st != UDI_OK)
		return mk_fail("uccid: power on: status %x", st);
	return show("atr", buf, (unsigned)got) && slot(UCCID_ACTIVE);
}

/* The model derives the protocol from the ATR and leaves the rest 0. */
static int
parameters(unsigned protocol)
{
	unsigned st = op(UCCID_OP_PARAMETERS, UCCID_MAX_PARAMETERS), i, sum = 0;

	for (i = 1; i < 6; i++)
		sum |= buf[i];
	if (st != UDI_OK || got != (protocol ? 8 : 6) || buf[0] != protocol || sum != 0)
		return mk_fail("uccid: parameters: status %x, %lu bytes, protocol %u", st, got,
			       buf[0]);
	return 1;
}

/* ---- the tests ----------------------------------------------------------- */

static int
describe(void)
{
	static const unsigned want[UCCID_INFO_WORDS] = {
		UCCID_GIO_VERSION, 0x0110, 7, 1, 4000, 0x10000, 9600, 115200, 0x000104FE
	};
	unsigned st = op(UCCID_OP_INFO, UCCID_INFO_SIZE), i;

	if (st != UDI_OK || got != UCCID_INFO_SIZE)
		return mk_fail("uccid: INFO: status %x, %lu bytes", st, got);
	for (i = 0; i < UCCID_INFO_WORDS; i++)
		if (get32(buf + 4 * i) != want[i])
			return mk_fail("uccid: INFO word %u is %x, not %x", i,
				       get32(buf + 4 * i), want[i]);
	return mk_pass("uccid: the reader's description");
}

static int
no_card(void)
{
	if (!slot(UCCID_ABSENT) ||
	    !refused("power on without a card", op(UCCID_OP_POWER_ON, UCCID_MAX_ATR),
		     UDI_STAT_INVALID_STATE) ||
	    !refused("exchange without a card", command(0x80, PLAIN, 0, 0, 0, 0),
		     UDI_STAT_INVALID_STATE) ||
	    !refused("parameters without a card",
		     op(UCCID_OP_PARAMETERS, UCCID_MAX_PARAMETERS), UDI_STAT_INVALID_STATE))
		return 0;
	if (op(UCCID_OP_STATUS, UCCID_STATUS_SIZE) != UDI_OK || get32(buf + 8) != 0xFE)
		return mk_fail("uccid: the reader's error is %x, not ICC_MUTE",
			       get32(buf + 8));
	return mk_pass("uccid: without a card");
}

static int
insert(void)
{
	return host("insert 0") && changed(UCCID_PRESENT) && power_on() && parameters(0) &&
	       mk_pass("uccid: card inserted and powered on, T=0");
}

static int
read_file(unsigned at, unsigned n)
{
	unsigned i;

	if (!expect("read", command(0x00, READ_BINARY, at, n & 0xFF, 0, 0), n, 0x9000))
		return 0;
	for (i = 0; i < n; i++)
		if (buf[i] != mk_pattern(READ, at + i))
			return mk_fail("uccid: byte %u from the card is %02x, expected %02x",
				       at + i, buf[i], mk_pattern(READ, at + i));
	return 1;
}

static int
write_file(unsigned at, unsigned n)
{
	unsigned i;

	for (i = 0; i < n; i++)
		buf[5 + i] = mk_pattern(WRITE, at + i);
	return expect("write", command(0x00, UPDATE_BINARY, at, n, n, 0), 0, 0x9000);
}

/* Sizes around those of whole packets: an answer has 10 + n + 2 bytes and a
 * written block 10 + 5 + n. */
static int
transfer(void)
{
	static const mk_u16 in[] = { 1, 51, 52, 53, 115, 116, 117, 180, 243, 244, 245, 255, 256 };
	static const mk_u8 out[] = { 1, 48, 49, 50, 112, 113, 114, 177, 240, 241, 242, 255 };
	mk_u64 irqs = mk_irq_count(hc->irq);
	unsigned at, n, k, exchanges = 0;

	for (at = k = 0; at < FILE_SIZE; at += n, k++, exchanges++) {
		n = in[k % (sizeof in / sizeof in[0])];
		if (n > FILE_SIZE - at)
			n = FILE_SIZE - at;
		if (!read_file(at, n))
			return 0;
	}
	for (at = k = 0; at < FILE_SIZE; at += n, k++, exchanges++) {
		n = out[k % sizeof out];
		if (n > FILE_SIZE - at)
			n = FILE_SIZE - at;
		if (!write_file(at, n))
			return 0;
	}
	irqs = mk_irq_count(hc->irq) - irqs;
	if (irqs < exchanges)
		return mk_fail("uccid: %u interrupts for %u exchanges", (unsigned)irqs, exchanges);
	return host("written %u", FILE_SIZE) &&
	       mk_pass("uccid: %u bytes read and written in 1 to 256 bytes, %u interrupts",
		       FILE_SIZE, (unsigned)irqs);
}

/* The procedures of T=0 are the client's: 61xx and 6Cxx pass through. */
static int
procedures(void)
{
	static const mk_u8 aid[] = { 0xF0, 'U', 'D', 'I', '-', 'X' };
	unsigned i;

	memcpy(buf + 5, aid, sizeof aid);
	if (!expect("select", command(0x00, SELECT, 0x0400, sizeof aid, sizeof aid, 0), 0, 0x6110) ||
	    !expect("get response", command(0x00, GET_RESPONSE, 0, 0x10, 0, 0), 16, 0x9000))
		return 0;
	for (i = 0; i < 16; i++)
		if (buf[i] != mk_pattern(INFO, i))
			return mk_fail("uccid: byte %u of the GET RESPONSE is wrong", i);
	if (!expect("wrong length", command(0x00, READ_BINARY, 0x9000, 3, 0, 0), 0, 0x6C08) ||
	    !expect("right length", command(0x00, READ_BINARY, 0x9000, 8, 0, 0), 8, 0x9000))
		return 0;
	/* four bytes, without P3 */
	header(buf, 0x80, PLAIN, 0xBEEF, 0);
	if (!send(0, buf, 4, ROOM, 0) || !expect("short command", finish(0), 0, 0x9000))
		return 0;
	return host("short") && mk_pass("uccid: GET RESPONSE, a corrected length, a short command");
}

static int
bad_requests(void)
{
	header(buf, 0x80, PLAIN, 0, 0);
	if (!send(0, buf, 3, ROOM, 0) ||
	    !refused("3 bytes", finish(0), UDI_STAT_NOT_UNDERSTOOD) ||
	    !send(0, buf, UCCID_MAX_TPDU + 1, ROOM, 0) ||
	    !refused("261 bytes", finish(0), UDI_STAT_NOT_UNDERSTOOD) ||
	    !send(0, buf, 9, 8, 0) ||
	    !refused("more than the buffer", finish(0), UDI_STAT_NOT_UNDERSTOOD) ||
	    !refused("READ", op(UDI_GIO_OP_READ, 16), UDI_STAT_NOT_SUPPORTED) ||
	    !refused("WRITE", op(UDI_GIO_OP_WRITE, 16), UDI_STAT_NOT_SUPPORTED) ||
	    !refused("unknown operation", op((UDI_GIO_OP_CUSTOM + 6) | UDI_GIO_DIR_READ, 16),
		     UDI_STAT_NOT_SUPPORTED) ||
	    !refused("STATUS without a buffer", op(UCCID_OP_STATUS, 0),
		     UDI_STAT_NOT_UNDERSTOOD) ||
	    !refused("INFO with a small buffer", op(UCCID_OP_INFO, 4), UDI_STAT_DATA_OVERRUN))
		return 0;
	return host("refused") && plain() && mk_pass("uccid: bad requests never reach the card");
}

/* Answers that make no sense, and one that says "failed". */
static int
bad_answers(void)
{
	header(buf, 0x00, READ_BINARY, 0, 100);
	if (!send(0, buf, 5, 101, 0) ||
	    !refused("answer longer than the buffer", finish(0), UDI_STAT_DATA_OVERRUN) ||
	    !read_file(100, 100) ||
	    !refused("answer of 261 bytes", command(0x80, LONG, 261, 0, 0, 0),
		     UDI_STAT_DATA_OVERRUN) ||
	    !read_file(200, 100) ||
	    !refused("answer of 374 bytes", command(0x80, LONG, 374, 0, 0, 0),
		     UDI_STAT_DATA_OVERRUN) ||
	    !read_file(300, 100) ||
	    !refused("failed command", command(0x80, FAIL, 0, 0, 0, 0), UDI_STAT_HW_PROBLEM) ||
	    !read_file(400, 100) ||
	    !refused("empty answer", command(0x80, EMPTY, 0, 0, 0, 0), UDI_STAT_HW_PROBLEM) ||
	    !read_file(500, 100))
		return 0;
	return mk_pass("uccid: answers too long, failed and empty");
}

/* One request with the card, eight waiting, and no room for more. */
static int
queue(void)
{
	static mk_u8 b[11][ROOM];
	unsigned st, i;

	for (i = 0; i < 11; i++) {
		header(b[i], 0x80, SLOW, i ? i : 1500, 0);
		if (!send((int)i, b[i], 5, ROOM, 0))
			return mk_fail("uccid: request %u not accepted", i);
		mk_udi_run(5);
	}
	if (!refused("request 10", finish(9), UDI_STAT_BUSY) ||
	    !refused("request 11", finish(10), UDI_STAT_BUSY))
		return 0;
	for (i = 0; i < 9; i++) {
		st = finish((int)i);
		if (st != UDI_OK || got != 2 || b[i][0] != 0x90 || b[i][1] != 0)
			return mk_fail("uccid: queued request %u: status %x", i, st);
	}
	return host("queued 9") && mk_pass("uccid: 9 requests in order, 2 more refused");
}

/*
 * A card that does not answer in time. The model cannot abort, so the answer
 * comes later: before the next command, and then with one waiting already.
 * That one must not get it.
 */
static int
timeouts(void)
{
	mk_u64 start = mk_ticks;

	if (!refused("silent card", command(0x80, SILENT, 0, 0, 0, 300), UDI_STAT_TIMEOUT))
		return 0;
	if (mk_ticks - start < 290 || mk_ticks - start > 3000)
		return mk_fail("uccid: timeout after %u ms, not 300", (unsigned)(mk_ticks - start));
	if (!slot(UCCID_ACTIVE) || !host("late"))
		return 0;
	mk_udi_run(300);
	if (!read_file(600, 200) || !read_file(800, 200) ||
	    !refused("silent card", command(0x80, SILENT, 0, 0, 0, 300), UDI_STAT_TIMEOUT) ||
	    !power_on() || !read_file(600, 200) || !read_file(800, 200))
		return 0;
	return mk_pass("uccid: timeouts, and the late answers are dropped");
}

/* The card is pulled out during a command, and another one put in. */
static int
removal(void)
{
	mk_u64 start;

	if (!send(0, (header(buf, 0x80, SILENT, 0, 0), buf), 5, ROOM, 0))
		return mk_fail("uccid: request not accepted");
	mk_udi_run(100);
	if (!host("remove"))
		return 0;
	start = mk_ticks;
	if (!refused("card pulled out", finish(0), UDI_STAT_ABORTED))
		return 0;
	if (mk_ticks - start > 2000)
		return mk_fail("uccid: removal noticed after %u ms", (unsigned)(mk_ticks - start));
	if (!changed(UCCID_ABSENT) || !host("insert 1") || !changed(UCCID_PRESENT) ||
	    !refused("exchange with an unpowered card", command(0x80, PLAIN, 0, 0, 0, 0),
		     UDI_STAT_INVALID_STATE) ||
	    !power_on() || !parameters(1) || !read_file(1000, 256))
		return 0;

	/* The same after a timeout: the slot is free again. */
	if (!refused("silent card", command(0x80, SILENT, 0, 0, 0, 100), UDI_STAT_TIMEOUT) ||
	    !host("remove") || !changed(UCCID_ABSENT))
		return 0;
	mk_udi_run(1000);
	if (!refused("power on without a card", op(UCCID_OP_POWER_ON, UCCID_MAX_ATR),
		     UDI_STAT_INVALID_STATE) ||
	    !host("insert 0") || !changed(UCCID_PRESENT) || !power_on() || !parameters(0) ||
	    !read_file(2000, 256))
		return 0;
	return mk_pass("uccid: card removed during a command and after a timeout, then replaced");
}

static int
power_off_on(void)
{
	if (!refused("power off", op(UCCID_OP_POWER_OFF, 0), UDI_OK) || !slot(UCCID_PRESENT) ||
	    !refused("exchange after power off", command(0x80, PLAIN, 0, 0, 0, 0),
		     UDI_STAT_INVALID_STATE) ||
	    !power_on())
		return 0;
	return mk_pass("uccid: power off and on");
}

static unsigned long heap;		/* used without a reader */

static int gone(void) { return !mk_bound("udi_uccid") && !mk_bound("giomap"); }
static int ready(void) { return mk_gio_units() == 1; }

/* The plug is pulled during a command. Then there is another reader. */
static int
unplug(void)
{
	static mk_u8 waiting[ROOM];
	unsigned st;

	header(buf, 0x80, SILENT, 0, 0);
	header(waiting, 0x80, PLAIN, 0, 0);
	if (!send(0, buf, 5, ROOM, 0) || !send(1, waiting, 5, ROOM, 0))
		return mk_fail("uccid: requests not accepted");
	mk_udi_run(100);
	if (!host("unplug"))
		return 0;
	/* The model removes the card first. Whether the driver hears of that
	 * before the reader has gone depends on the USB controller. */
	st = finish(0);
	if (st != UDI_STAT_NOT_RESPONDING && st != UDI_STAT_ABORTED)
		return mk_fail("uccid: running request: status %x", st);
	st = finish(1);
	if (st != UDI_STAT_NOT_RESPONDING && st != UDI_STAT_INVALID_STATE)
		return mk_fail("uccid: waiting request: status %x", st);
	if (!mk_wait(gone, MS))
		return mk_fail("uccid: still bound after the unplugging");
	mk_udi_run(500);
	heap = mk_udi_heap_used();
	if (!host("plug") || !mk_wait(ready, MS))
		return mk_fail("uccid: the second reader is not bound");
	events = changes = 0;
	return host("insert 0") && changed(UCCID_PRESENT) && power_on() && read_file(3000, 256) &&
	       mk_pass("uccid: reader unplugged during a command, another one plugged in");
}

/* The answer comes 0.2 s after the unbind began, and the driver should wait for
 * it and switch the card off. drive.py looks for both. */
static int
unbind(void)
{
	static mk_u8 b[4][ROOM];
	int i;

	for (i = 0; i < 4; i++) {
		header(b[i], 0x80, i ? PLAIN : SILENT, 0, 0);
		if (!send(i, b[i], 5, ROOM, 0))
			return mk_fail("uccid: request %d not accepted", i);
	}
	mk_udi_run(100);
	if (!mk_unbind_start("udi_uccid") || !host("late 200") || !mk_wait(mk_unbind_done, MS) ||
	    !gone())
		return mk_fail("uccid: the unbind did not finish");
	for (i = 0; i < 4; i++)
		if (!refused("request at unbind", finish(i), UDI_STAT_TERMINATED))
			return 0;
	mk_pass("uccid: driver unbound with 4 requests outstanding");

	/* Now memory is as it was after the first reader. */
	if (!host("unplug"))
		return 0;
	mk_udi_run(1000);
	if (mk_udi_heap_used() > heap)
		return mk_fail("uccid: heap grew from %lu to %lu bytes", heap,
			       mk_udi_heap_used());
	return mk_pass("uccid: nothing left on the heap");
}

/* ---- ccid-card-emulated: libcacard's Common Access Card ------------------ */

/*
 * QEMU's thread for this card loses a command that comes just before it goes to
 * sleep. The next command wakes it up, and then it answers both. So give it
 * time, and start a step over after a timeout.
 */
static int lost;			/* a timeout in this step */
static int n_timeouts;			/* in all steps */

/* A command whose data is in buf, and the n bytes that it announces with 61xx.
 * With n 0 it has none. */
static int
cac(unsigned cla, unsigned ins, unsigned p12, unsigned data, unsigned n)
{
	unsigned st, sw = n ? 0x6100 | (n & 0xFF) : 0x9000;

	mk_udi_run(20);
	st = command(cla, ins, p12, data, data, 3000);
	if (st == UDI_OK && got == 2 && (unsigned)(buf[0] << 8 | buf[1]) == sw) {
		if (n == 0)
			return 1;
		mk_udi_run(20);
		st = command(0x00, GET_RESPONSE, 0, n & 0xFF, 0, 3000);
		if (st == UDI_OK && got == n + 2 && buf[n] == 0x90 && buf[n + 1] == 0)
			return 1;
	}
	if (st == UDI_STAT_TIMEOUT) {
		lost = 1;
		n_timeouts++;
	}
	return lost ? 0 : mk_fail("uccid: command %02x: status %x, %lu bytes: %02x %02x ...",
				  ins, st, got, buf[0], buf[1]);
}

static int
cac_select(void)
{
	static const mk_u8 aid[] = { 0xA0, 0, 0, 0, 0x79, 1, 0 };

	memcpy(buf + 5, aid, sizeof aid);
	return cac(0x00, SELECT, 0x0400, sizeof aid, 13);
}

static int
cac_read(unsigned at, unsigned n)
{
	buf[5] = 2;			/* the values, not the tags */
	buf[6] = (mk_u8)n;
	return cac(0x80, 0x52, at, 2, n);
}

/* The PKI object: its size, a byte that says "not compressed", and the
 * certificate. */
static mk_u8 object[2048];
static unsigned object_size;

static int
get_object(void)
{
	unsigned at, n;

	if (!cac_select() || !cac_read(0, 3))
		return 0;
	object_size = (buf[0] | buf[1] << 8) + 2;
	if (buf[2] != 0 || object_size < 256 || object_size > sizeof object)
		return mk_fail("uccid: PKI object of %u bytes, type %02x", object_size, buf[2]);
	for (at = 0; at < object_size; at += n) {
		n = object_size - at < 200 ? object_size - at : 200;
		if (!cac_read(at, n))
			return 0;
		memcpy(object + at, buf, n);
	}
	return 1;
}

static mk_u8 block[256];

static int
sign(void)
{
	if (!cac_select())
		return 0;
	memcpy(buf + 5, block, 200);
	if (!cac(0x80, 0x42, 0x8000, 200, 0))
		return 0;
	memcpy(buf + 5, block + 200, 56);
	return cac(0x80, 0x42, 0, 56, 256);
}

static int
step(int (*what)(void))
{
	int i;

	for (i = 0; i < 5; i++) {
		lost = 0;
		if (what())
			return 1;
		if (!lost)
			return 0;
		/* the command that wakes it up, and time for the old one */
		if (command(0x80, 0xFF, 0, 0, 0, 3000) == UDI_STAT_TIMEOUT)
			n_timeouts++;
	}
	return mk_fail("uccid: the card lost commands five times");
}

static int
certificate(void)
{
	return step(get_object) && show("certificate", object + 3, object_size - 3) &&
	       mk_pass("uccid: certificate of %u bytes read from the card", object_size - 3);
}

static unsigned
nibble(char c)
{
	return (unsigned)(c <= '9' ? c - '0' : c - 'a' + 10);
}

/* A PKCS #1 signature of a digest that the host made up. */
static int
signature(void)
{
	static const mk_u8 sha256[] = {
		0x30, 0x31, 0x30, 0x0D, 0x06, 0x09, 0x60, 0x86, 0x48, 0x01,
		0x65, 0x03, 0x04, 0x02, 0x01, 0x05, 0x00, 0x04, 0x20
	};
	char digest[2 * 32 + 1];
	unsigned i;

	if (!mk_host("digest", digest, sizeof digest))
		return 0;
	memset(block, 0xFF, sizeof block);
	block[0] = 0;
	block[1] = 1;
	block[204] = 0;
	memcpy(block + 205, sha256, sizeof sha256);
	for (i = 0; i < 32; i++)
		block[224 + i] = (mk_u8)(nibble(digest[2 * i]) << 4 | nibble(digest[2 * i + 1]));
	return step(sign) && show("signature", buf, 256) &&
	       mk_pass("uccid: signature of 256 bytes by the card");
}

static void
emulated(void)
{
	/* QEMU inserts the card when it starts. */
	if (!describe() || !changed(UCCID_PRESENT) || !power_on() || !parameters(0))
		return;
	mk_pass("uccid: emulated card powered on, T=0");
	if (!certificate() || !signature() || !power_off_on())
		return;
	if (!mk_unbind("udi_uccid", MS) || !gone()) {
		mk_fail("uccid: the unbind did not finish");
		return;
	}
	mk_pass("uccid: driver unbound");
	mk_printf("mk: %d timeouts for commands that QEMU lost\n", n_timeouts);
	(void)host("closed %d", n_timeouts);
}

static void
test(void)
{
	int i;

	for (i = 0; (hc = mk_pci_dev(i)) != 0; i++)
		if (hc->cls == 0x0c && hc->sub == 3)
			break;
	if (!hc || hc->irq >= 16) {
		mk_fail("uccid: no USB controller with an interrupt line");
		return;
	}
	if (!mk_wait(ready, MS)) {
		mk_fail("uccid: no reader bound");
		return;
	}
	mk_udi_report();
	if (mk_variant()[0] == 'e') {		/* emulated */
		emulated();
		return;
	}
	if (!describe() || !no_card() || !insert() || !transfer() || !procedures() ||
	    !bad_requests() || !bad_answers() || !queue() || !timeouts() || !removal() ||
	    !power_off_on() || !plain() || !unplug() || !unbind())
		return;
	(void)host("bye");
}

MK_GROUP = { .name = "uccid", .test = test };
