/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What QEMU's cxl-type3 never does: take time, fail, or go away. fault.c is
 * between the driver and the device. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include "cxl_test.h"
#include "fault.h"

#define LABELS	(128UL << 10)
#define FOREVER	0xFFFFFFFFU

static mk_u8 want[LABELS];
static const cxl_map_t map_a = { 0x110000000, BLOCK, 0, 1, 256 };

static void
set(int kind, unsigned nth, unsigned times, unsigned value)
{
	fault.kind = kind;
	fault.nth = nth;
	fault.times = times;
	fault.value = value;
	fault.mask = 0xFFFFFFFF;
	fault.hits = 0;
}

static unsigned
get_time(void)
{
	mk_u8 b[8];

	return mk_gio(0, CXLMEM_OP_TIME_GET, 0, b, 8, MS);
}

/* The driver works again. */
static int
healthy(const char *after)
{
	static mk_u8 b[5000];
	unsigned st;

	set(FAULT_NONE, 0, 0, 0);
	st = mk_gio(0, UDI_GIO_OP_READ, 77, b, sizeof b, MS);
	if (st != UDI_OK || memcmp(b, want + 77, sizeof b) != 0)
		return mk_fail("%s: then a READ has status %x or wrong data", after, st);
	return 1;
}

static int
codes(void)
{
	static const struct { mk_u8 code, st; } c[] = {
		{ 0x02, UDI_STAT_NOT_UNDERSTOOD }, { 0x03, UDI_STAT_NOT_SUPPORTED },
		{ 0x04, UDI_STAT_HW_PROBLEM }, { 0x05, UDI_STAT_BUSY },
		{ 0x06, UDI_STAT_BUSY }, { 0x07, UDI_STAT_HW_PROBLEM },
		{ 0x0E, UDI_STAT_NOT_UNDERSTOOD }, { 0x0F, UDI_STAT_NOT_UNDERSTOOD },
		{ 0x10, UDI_STAT_RESOURCE_UNAVAIL }, { 0x11, UDI_STAT_HW_PROBLEM },
		{ 0x15, UDI_STAT_NOT_SUPPORTED }, { 0x16, UDI_STAT_NOT_UNDERSTOOD },
		{ 0xFF, UDI_STAT_HW_PROBLEM }
	};
	unsigned k, st;

	for (k = 0; k < sizeof c / sizeof c[0]; k++) {
		set(FAULT_RETURN, 1, 1, c[k].code);
		st = get_time();
		if (st != c[k].st || fault.hits != 1)
			return mk_fail("return code %02x: status %x", c[k].code, st);
	}
	return healthy("return codes") && mk_pass("%u return codes have their status", k);
}

static int
lengths(void)
{
	static const unsigned bad[] = { 0, 7, 2049, 0xFFFFF };
	static mk_u8 b[4096];
	unsigned k, st;

	for (k = 0; k < 4; k++) {
		set(FAULT_LENGTH, 1, 1, bad[k]);
		if ((st = get_time()) != UDI_STAT_HW_PROBLEM)
			return mk_fail("an answer of %u bytes: status %x", bad[k], st);
	}
	/* 8 records announced, but only one sent. The second READ command short */
	set(FAULT_LENGTH, 1, 1, 31);
	if ((st = mk_gio(0, CXLMEM_OP_EVENTS, 0, b, 1024, MS)) != UDI_STAT_HW_PROBLEM)
		return mk_fail("a short list: status %x", st);
	set(FAULT_LENGTH, 2, 1, 2047);
	if ((st = mk_gio(0, UDI_GIO_OP_READ, 0, b, 4096, MS)) != UDI_STAT_HW_PROBLEM)
		return mk_fail("short labels: status %x", st);
	/* More than was asked for is no harm. */
	set(FAULT_LENGTH, 1, 1, 9);
	if ((st = get_time()) != UDI_OK)
		return mk_fail("an answer with one byte more: status %x", st);
	return healthy("lengths") && mk_pass("answers with wrong lengths are refused");
}

/* The device's list has 40 records, and there is room for 30 in what the driver
 * reads of the mailbox. */
static int
long_list(void)
{
	static mk_u8 b[CXLMEM_POISON_HEADER + 60 * CXLMEM_POISON_SIZE], zero[64];
	unsigned k, n, st, round, seen[40] = { 0 };
	mk_u64 at;
	long len;

	for (k = 0; k < 40; k++)
		if ((st = cxl_do(0, CXLMEM_OP_POISON_INJECT, 256 * k)) != UDI_OK)
			return mk_fail("POISON_INJECT %u: status %x", k, st);
	for (round = 0; round < 3; round++) {
		len = cxl_ask(0, CXLMEM_OP_POISON_LIST, 0, b, sizeof b);
		n = (unsigned)cxl_get(b + CXLMEM_POISON_COUNT, 2);
		if (n != (round == 0 ? 30 : round == 1 ? 10 : 0) || len != (long)(32 + 16 * n) ||
		    b[CXLMEM_POISON_FLAGS] != (round == 0))
			return mk_fail("long list %u: %ld bytes, %u records, flags %x", round,
				       len, n, b[0]);
		for (k = 0; k < n; k++) {
			at = cxl_get(b + 32 + 16 * k, 8) & ~7UL;
			if (at % 256 != 0 || at / 256 >= 40 || seen[at / 256]++ ||
			    cxl_get(b + 40 + 16 * k, 4) != 1)
				return mk_fail("long list %u: record %u has %lx", round, k, at);
			st = mk_gio(0, CXLMEM_OP_POISON_CLEAR, at, zero, 64, MS);
			if (st != UDI_OK)
				return mk_fail("POISON_CLEAR %lx: status %x", at, st);
		}
	}
	return mk_pass("a list longer than the driver's buffer comes in two parts");
}

static int
doorbell(void)
{
	mk_u64 t = mk_ticks;
	unsigned st;

	set(FAULT_WAIT, 1, 5, 0);
	if ((st = get_time()) != UDI_OK || mk_ticks - t < 40)
		return mk_fail("a slow command: status %x after %lu ms", st, mk_ticks - t);
	t = mk_ticks;
	set(FAULT_WAIT, 1, FOREVER, 0);
	if ((st = get_time()) != UDI_STAT_TIMEOUT || mk_ticks - t < 1900 || mk_ticks - t > 4000)
		return mk_fail("no answer: status %x after %lu ms", st, mk_ticks - t);
	set(FAULT_REFUSED, 1, 1, 0);
	if ((st = get_time()) != UDI_STAT_BUSY)
		return mk_fail("the doorbell is still set: status %x", st);
	return healthy("timeout") && mk_pass("slow commands, a timeout, and the time after it");
}

static int
gone(void)
{
	mk_u8 b[CXLMEM_ERRORS_SIZE];
	unsigned events = mk_gio_events(0, 0), st[6], k;

	set(FAULT_ONES, 1, FOREVER, 0);
	st[0] = get_time();
	st[1] = mk_gio(0, CXLMEM_OP_INFO, 0, b, CXLMEM_INFO_SIZE, MS);
	st[2] = mk_gio(0, CXLMEM_OP_ERRORS, 0, b, sizeof b, MS);
	st[3] = mk_gio(0, CXLMEM_OP_BACKGROUND, 0, b, 8, MS);
	st[4] = mk_gio(0, UDI_GIO_OP_READ, 0, b, 1, MS);
	mk_udi_run(2500);
	st[5] = mk_gio_events(0, 0) - events;
	set(FAULT_NONE, 0, 0, 0);
	for (k = 0; k < 6; k++)
		if (st[k] != (k < 5 ? UDI_STAT_NOT_RESPONDING : 0))
			return mk_fail("all ones, case %u: %x", k, st[k]);
	return healthy("all ones") && mk_pass("registers of all ones are no answer and no event");
}

/* Every list of a request fails once. The next request always works. */
static int
pio(void)
{
	static mk_u8 b[5000];
	volatile mk_u32 *hdm = cxl_component(mk_pci_by_id(0x8086, 0x0D93, 0)->bar[0].base, 5);
	unsigned k, total = 0, op, st = 0;

	for (op = 0; op < 5; op++)
		for (k = 1;; k++) {
			set(FAULT_PIO, k, 1, 0);
			switch (op) {
			case 0: st = mk_gio(0, UDI_GIO_OP_READ, 0, b, sizeof b, MS); break;
			case 1: st = mk_gio(0, UDI_GIO_OP_WRITE, 0, want, sizeof b, MS); break;
			case 2: st = mk_gio(0, CXLMEM_OP_ERRORS, 0, b, 76, MS); break;
			case 3: st = cxl_map(0, &map_a); break;
			case 4: st = cxl_do(0, CXLMEM_OP_UNMAP, 0); break;
			}
			if (fault.hits == 0)
				break;
			total++;
			if (st != UDI_STAT_HW_PROBLEM || !healthy("a PIO error"))
				return mk_fail("operation %u, list %u: status %x", op, k, st);
			if (op == 3 && ((hdm[8] & 0x400) || !cxl_decoder(0, 0, 0)))
				return mk_fail("the decoder is on after list %u failed", k);
			if (op == 4 && !cxl_decoder(0, 0, &map_a))
				return 0;
		}
	set(FAULT_NONE, 0, 0, 0);
	if (st != UDI_OK || total < 41 || (hdm[8] & 0x400))
		return mk_fail("%u PIO errors, UNMAP has status %x", total, st);
	return mk_pass("an error in each of %u trans lists", total);
}

static int
commit(void)
{
	volatile mk_u32 *hdm = cxl_component(mk_pci_by_id(0x8086, 0x0D93, 0)->bar[0].base, 5);
	mk_u64 t;
	unsigned st;

	set(FAULT_BITS, 1, 1, 0x800);		/* error */
	fault.mask = ~0x400U;
	if ((st = cxl_map(0, &map_a)) != UDI_STAT_HW_PROBLEM || fault.hits != 1 ||
	    (hdm[8] & 0x600))
		return mk_fail("a refused decoder: status %x, control %x", st, hdm[8]);
	t = mk_ticks;
	set(FAULT_BITS, 1, FOREVER, 0);		/* never committed */
	fault.mask = ~0x400U;
	if ((st = cxl_map(0, &map_a)) != UDI_STAT_HW_PROBLEM || mk_ticks - t < 95 ||
	    (hdm[8] & 0x600))
		return mk_fail("a decoder that does not start: status %x", st);
	set(FAULT_BITS, 1, 3, 0);		/* late */
	fault.mask = ~0x400U;
	if ((st = cxl_map(0, &map_a)) != UDI_OK || !cxl_decoder(0, 0, &map_a))
		return mk_fail("a slow decoder: status %x", st);
	set(FAULT_BITS, 1, FOREVER, 0x400);	/* never released */
	if ((st = cxl_do(0, CXLMEM_OP_UNMAP, 0)) != UDI_STAT_HW_PROBLEM ||
	    !cxl_decoder(0, 0, &map_a))
		return mk_fail("a decoder that does not stop: status %x", st);
	set(FAULT_NONE, 0, 0, 0);
	if ((st = cxl_do(0, CXLMEM_OP_UNMAP, 0)) != UDI_OK || !cxl_decoder(0, 0, 0))
		return mk_fail("UNMAP again: status %x", st);
	return mk_pass("decoders that refuse, start late, or do not stop");
}

/* PIO that takes time: one request is served and eight wait. */
static int
queue(void)
{
	static mk_u8 r[MK_GIO_SLOTS][2500];
	mk_u64 end = mk_ticks + MS;
	unsigned st, ok = 0, busy = 0;
	int k;

	/* the 64 bytes for the media, which QEMU 8.2.2 loses, as they are sent */
	if (mk_gio(0, CXLMEM_OP_POISON_CLEAR, BLOCK + 0x40, want, 64, MS) != UDI_OK ||
	    cxl_get(fault.payload, 8) != BLOCK + 0x40 || memcmp(fault.payload + 8, want, 64) != 0)
		return mk_fail("POISON_CLEAR sends the wrong data");
	fault.ms = 5;
	for (k = 0; k < MK_GIO_SLOTS; k++)
		if (mk_gio_start(0, k, UDI_GIO_OP_READ, 2500UL * (unsigned)k, r[k], 2500) != 0)
			return mk_fail("queue: request %d not sent", k);
	for (k = 0; k < MK_GIO_SLOTS; k++) {
		while (!mk_gio_done(0, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("queue: no answer to request %d", k);
			mk_udi_run(1);
		}
		if (st == UDI_STAT_BUSY)
			busy++;
		else if (st == UDI_OK && memcmp(r[k], want + 2500UL * (unsigned)k, 2500) == 0)
			ok++;
		else
			return mk_fail("queue: request %d: status %x or wrong data", k, st);
	}
	fault.ms = 0;
	if (ok != 9 || busy != 3)
		return mk_fail("queue: %u done, %u refused", ok, busy);
	return mk_pass("slow PIO: 9 requests are taken, 3 refused");
}

static unsigned lists_before;
static int underway(void) { return fault.lists - lists_before >= 6; }

static int unloaded(void) { return !mk_bound("udi_cxlmem") && !mk_bound("giomap"); }

/* Unbind in the middle of a long WRITE and with a decoder on, then in the middle of
 * a command that never ends. */
static int
unbind(void)
{
	static mk_u8 b[60000];
	unsigned st, round;
	int k;

	for (round = 0; round < 2; round++) {
		mk_u64 t;

		if ((st = cxl_map(0, &map_a)) != UDI_OK)
			return mk_fail("MAP before the unbind: status %x", st);
		fault.ms = 5;
		lists_before = fault.lists;
		if (round == 1) {
			set(FAULT_WAIT, 1, FOREVER, 0);
			lists_before = fault.lists - 4;
		}
		for (k = 0; k < 4; k++)
			if (mk_gio_start(0, k, k ? UDI_GIO_OP_READ : UDI_GIO_OP_WRITE, 0,
					 k ? b : want, sizeof b) != 0)
				return mk_fail("unbind: request %d not sent", k);
		if (!mk_wait(underway, MS))
			return mk_fail("unbind: the first request does not go on");
		t = mk_ticks;
		_udi_MA_destroy_driver_by_name("udi_cxlmem");
		if (!mk_wait(unloaded, MS))
			return mk_fail("unbind %u did not finish", round);
		t = mk_ticks - t;
		set(FAULT_NONE, 0, 0, 0);
		fault.ms = 0;
		for (k = 0; k < 4; k++)
			if (!mk_gio_done(0, k, &st, 0) ||
			    st != (round == 1 && k == 0 ? UDI_STAT_TIMEOUT : UDI_STAT_TERMINATED))
				return mk_fail("unbind %u: request %d: status %x", round, k, st);
		if (round == 0 ? t > 1000 : t < 1500 || t > 4000)
			return mk_fail("unbind %u took %lu ms", round, t);
		if (!cxl_is_quiet(mk_pci_by_id(0x8086, 0x0D93, 0)))
			return 0;
		if (mk_load("udi_cxlmem") != UDI_OK || mk_gio_units() != 1)
			return mk_fail("unbind %u: the driver does not load again", round);
		if (!healthy("unbind"))
			return 0;
	}
	return mk_pass("unbind in the middle of a WRITE and of a command without an answer");
}

/* Every list of the bind fails once. Only the last four, for the error masks and
 * the background status, do not stop it. */
static int
bind(void)
{
	unsigned long heap = 0;
	unsigned k, failed = 0, bound = 0;

	for (k = 1;; k++) {
		_udi_MA_destroy_driver_by_name("udi_cxlmem");
		mk_udi_run(20);
		if (k == 3)
			heap = mk_udi_heap_used();
		else if (k > 3 && mk_udi_heap_used() != heap)
			return mk_fail("bind without list %u: heap %lu -> %lu", k - 1, heap,
				       mk_udi_heap_used());
		set(FAULT_PIO, k, 1, 0);
		(void)mk_load("udi_cxlmem");
		mk_udi_run(20);
		if (fault.hits == 0)
			break;
		if (!mk_bound("udi_cxlmem"))
			failed++;
		else if (healthy("a bind with a fault"))
			bound++;
		else
			return 0;
		if (!mk_bound("udi_cxlmem") != !mk_bound("giomap"))
			return mk_fail("bind without list %u: half bound", k);
	}
	if (!healthy("the last bind"))
		return 0;
	if (failed < 22 || bound != 4)
		return mk_fail("%u binds failed, %u did not", failed, bound);
	return mk_pass("%u binds failed and leaked nothing, %u went on", failed, bound);
}

static void
test(void)
{
	mk_udi_report();
	cxl_fill(want, 1, LABELS);
	if (mk_gio_units() != 1 || !healthy("nothing"))
		return;
	(void)(codes() && lengths() && long_list() && doorbell() && gone() && pio() && commit() && queue() &&
	       unbind() && bind());
}

MK_GROUP = { .name = "cxlmem-faults", .test = test };
