/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_erst with a device that stays busy with an operation while erst_hold is set
 * (busy.c). */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "erst_gio.h"

#define MS	5000UL
#define LEN	300U

extern int erst_hold;
static mk_u8 rec[MK_GIO_SLOTS][LEN], in[LEN];

static void
make_record(mk_u8 *p, unsigned id)
{
	unsigned i;

	for (i = 0; i < LEN; i++)
		p[i] = mk_pattern(id, i);
	memcpy(p, "CPER", 4);
	p[20] = LEN & 0xFF;
	p[21] = LEN >> 8;
	p[22] = p[23] = 0;
	memset(p + 96, 0, 8);
	p[96] = (mk_u8)id;
}

static unsigned
write_record(unsigned id)
{
	make_record(rec[0], id);
	return mk_gio(0, ERST_OP_WRITE, 0, rec[0], LEN, MS);
}

static int
reads_back(unsigned id)
{
	unsigned st = mk_gio(0, ERST_OP_READ, id, in, LEN, MS);

	make_record(rec[0], id);
	return (st == UDI_OK && memcmp(in, rec[0], LEN) == 0) ||
	       mk_fail("erst busy: read of record %u: status %x", id, st);
}

/* A request in slot k has been sent. Was it answered with this status? */
static int
answered(unsigned k, unsigned want)
{
	unsigned st = 0;

	return (mk_gio_done(0, (int)k, &st, 0) && st == want) ||
	       mk_fail("erst busy: request %u: status %x, not %x", k, st, want);
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
slow(void)
{
	mk_u64 start = mk_ticks;

	make_record(rec[0], 1);
	erst_hold = 1;
	if (mk_gio_start(0, 0, ERST_OP_WRITE, 0, rec[0], LEN) != 0)
		return mk_fail("erst busy: write not sent");
	mk_udi_run(300);
	if (mk_gio_done(0, 0, 0, 0))
		return mk_fail("erst busy: write answered too early");
	erst_hold = 0;
	mk_udi_run(100);
	return answered(0, UDI_OK) && reads_back(1) &&
	       mk_pass("erst busy: a write of %lu ms", mk_ticks - start);
}

static int
timeout(void)
{
	mk_u64 start = mk_ticks, took;
	unsigned st;

	erst_hold = 1;
	st = write_record(2);
	took = mk_ticks - start;
	if (st != UDI_STAT_TIMEOUT || took < 900 || took > 4000)
		return mk_fail("erst busy: status %x after %lu ms", st, took);
	mk_pass("erst busy: a write times out");

	/* Nothing reaches the exchange buffer until the device is ready. */
	start = mk_ticks;
	st = write_record(3);
	took = mk_ticks - start;
	if (st != UDI_STAT_HW_PROBLEM || took > 500)
		return mk_fail("erst still busy: status %x after %lu ms", st, took);
	erst_hold = 0;
	st = mk_gio(0, ERST_OP_READ, 3, in, LEN, MS);
	if (st != UDI_STAT_INVALID_STATE)
		return mk_fail("erst busy: read of a refused record: status %x", st);
	return reads_back(2) && mk_pass("erst busy: requests are refused until it is ready");
}

/* One request runs, ERST_QUEUE wait, the others are turned away. */
static int
queue(void)
{
	unsigned k;

	erst_hold = 1;
	make_record(rec[0], 1);
	if (mk_gio_start(0, 0, ERST_OP_WRITE, 0, rec[0], LEN) != 0)
		return mk_fail("erst queue: write not sent");
	mk_udi_run(30);
	for (k = 1; k < MK_GIO_SLOTS; k++)
		if (mk_gio_start(0, (int)k, ERST_OP_READ, 1, rec[k], LEN) != 0)
			return mk_fail("erst queue: read %u not sent", k);
	mk_udi_run(30);
	for (k = ERST_QUEUE + 1; k < MK_GIO_SLOTS; k++)
		if (!answered(k, UDI_STAT_BUSY))
			return 0;
	for (k = 0; k <= ERST_QUEUE; k++)
		if (mk_gio_done(0, (int)k, 0, 0))
			return mk_fail("erst queue: request %u answered too early", k);
	erst_hold = 0;
	mk_udi_run(100);
	for (k = 0; k <= ERST_QUEUE; k++)
		if (!answered(k, UDI_OK) || memcmp(rec[k], rec[0], LEN) != 0)
			return mk_fail("erst queue: request %u failed", k);
	return mk_pass("erst queue: %u requests wait, %u are refused", ERST_QUEUE,
		       MK_GIO_SLOTS - 1 - ERST_QUEUE);
}

/* The device has the write already and finishes it, but nobody waits. */
static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	mk_u64 start = mk_ticks;
	unsigned k;

	erst_hold = 1;
	for (k = 0; k < 4; k++) {
		make_record(rec[k], 4 + k);
		if (mk_gio_start(0, (int)k, ERST_OP_WRITE, 0, rec[k], LEN) != 0)
			return mk_fail("erst unbind: write %u not sent", k);
	}
	mk_udi_run(50);
	for (k = 0; k < 4; k++)
		if (mk_gio_done(0, (int)k, 0, 0))
			return mk_fail("erst unbind: write %u answered too early", k);
	if (!mk_unbind("udi_erst", MS) || mk_ticks - start > 800)
		return mk_fail("erst unbind took %lu ms", mk_ticks - start);
	for (k = 0; k < 4; k++)
		if (!answered(k, UDI_STAT_TERMINATED))
			return 0;
	mk_udi_run(100);			/* would a timer still run? */
	if (mk_bound("udi_erst") || mk_bound("giomap") || mk_udi_heap_used() >= heap)
		return mk_fail("erst unbind: %d bound, heap %lu -> %lu", mk_bound("udi_erst"),
			       heap, mk_udi_heap_used());
	return mk_pass("erst unbind during an operation, 4 requests terminated");
}

static void
test(void)
{
	mk_udi_report();
	if (mk_gio_units() != 1) {
		mk_fail("erst busy: %d stores", mk_gio_units());
		return;
	}
	(void)(slow() && timeout() && queue() && unbind());
}

MK_GROUP = { .name = "acpi-erst-busy", .test = test };
