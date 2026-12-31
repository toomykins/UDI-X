/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_erst with a device that stays busy or fails, as busy.c makes it look. */
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_modules.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "erst_gio.h"
#include "fault.h"

#define MS	5000UL
#define LEN	300U

extern udi_init_t erst_busy_init_info;	/* the other udi_erst has it without "busy" */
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

/* Each fault spoils one request, and the one after it works. */
static int
faults(void)
{
	static const struct { int fault; unsigned op, id, want; } t[] = {
		{ F_READY_IO, ERST_OP_READ, 1, UDI_STAT_HW_PROBLEM },
		{ F_PUT_IO, ERST_OP_WRITE, 3, UDI_STAT_HW_PROBLEM },
		{ F_EXECUTE_IO, ERST_OP_READ, 1, UDI_STAT_HW_PROBLEM },
		{ F_GET_IO, ERST_OP_READ, 1, UDI_STAT_HW_PROBLEM },
		{ F_SCAN_IO, ERST_OP_LIST, 0, UDI_STAT_HW_PROBLEM },
		{ F_STATUS_FAILED, ERST_OP_READ, 1, UDI_STAT_HW_PROBLEM },
		{ F_STATUS_ONES, ERST_OP_READ, 1, UDI_STAT_HW_PROBLEM },
		{ F_LENGTH_SMALL, ERST_OP_READ, 1, UDI_STAT_DATA_ERROR },
		{ F_LENGTH_OVER, ERST_OP_READ, 1, UDI_STAT_DATA_ERROR },
		{ F_LENGTH_ONES, ERST_OP_READ, 1, UDI_STAT_DATA_ERROR },
		{ F_LIST_ENDLESS, ERST_OP_LIST, 0, UDI_STAT_HW_PROBLEM },
		{ F_LIST_ZERO, ERST_OP_LIST, 0, UDI_STAT_HW_PROBLEM }
	};
	unsigned k, st;

	for (k = 0; k < sizeof t / sizeof t[0]; k++) {
		make_record(rec[1], t[k].id);
		erst_fault = t[k].fault;
		st = mk_gio(0, t[k].op, t[k].id, rec[1],
			    t[k].op == ERST_OP_LIST ? 296 : LEN, MS);
		erst_fault = F_NONE;
		if (st != t[k].want)
			return mk_fail("erst fault %d: status %x, not %x", t[k].fault, st,
				       t[k].want);
		if (!reads_back(1))
			return 0;
	}
	st = mk_gio(0, ERST_OP_READ, 3, in, LEN, MS);
	if (st != UDI_STAT_INVALID_STATE)
		return mk_fail("erst faults: read of a failed write: status %x", st);
	return mk_pass("erst faults: %u requests fail, and those after them work", k);
}

/* Unbind and unload the driver, then load it and offer it the device again. */
static unsigned
reload(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	_udi_MA_destroy_driver_by_name("udi_erst");
	while (m->info != &erst_busy_init_info)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info,
							  props));
}

/* A bind that fails, at any point, frees everything. So does an unbind. */
static int
binds(void)
{
	unsigned long heap[3];
	unsigned st;
	int f, k;

	for (f = F_BUS; f <= F_NVRAM; f++) {
		erst_fault = f;
		for (k = 0; k < 3; k++) {
			st = reload();
			if (st == UDI_OK || mk_bound("udi_erst") || mk_gio_units())
				return mk_fail("erst bind fault %d: status %x, %d bound", f, st,
					       mk_bound("udi_erst"));
			heap[k] = mk_udi_heap_used();
		}
		if (heap[1] != heap[2])
			return mk_fail("erst bind fault %d: heap %lu -> %lu", f, heap[1],
				       heap[2]);
	}
	erst_fault = F_NONE;
	mk_pass("erst bind: refused with each of %d faults, and nothing kept", F_NVRAM);

	for (k = 0; k < 3; k++) {
		st = reload();
		if (st != UDI_OK || mk_bound("udi_erst") != 1 || mk_gio_units() != 1)
			return mk_fail("erst bound again: status %x", st);
		if (!reads_back(1))
			return 0;
		heap[k] = mk_udi_heap_used();
	}
	if (heap[1] != heap[2])
		return mk_fail("erst bound again: heap %lu -> %lu", heap[1], heap[2]);
	return mk_pass("erst bound again three times, with the same heap in use");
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
	(void)(slow() && timeout() && queue() && faults() && binds() && unbind());
}

MK_GROUP = { .name = "acpi-erst-busy", .test = test };
