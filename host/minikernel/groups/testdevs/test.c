/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Two of QEMU's pci-testdev through udi_qtestdev and the shared GIO client.
 * drive.py compares QEMU's trace of the writes with what was asked for. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "qtestdev_gio.h"

#define MS	20000UL
#define UNITS	2

/* What the device says of its tests. With an "eventfd", QEMU takes the
 * matching writes out before the device sees them, so they are not counted. */
static const struct {
	const char *name;
	mk_u16	offset;
	mk_u8	value, counts;
} tests[QTD_TESTS] = {
	{ "mmio-no-eventfd", 0x800, 0xFA, 1 },
	{ "mmio-wildcard-eventfd", 0x801, 0xCE, 0 },
	{ "mmio-datamatch-eventfd", 0x802, 0xFA, 0 },
	{ "portio-no-eventfd", 0x83, 0xFA, 1 },
	{ "portio-wildcard-eventfd", 0x84, 0xCE, 0 },
	{ "portio-datamatch-eventfd", 0x85, 0xFA, 0 }
};

static const mk_pci_dev_t *card[UNITS];

static mk_u32
le32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

static void
request(mk_u8 *b, unsigned t, unsigned flags, mk_u32 writes)
{
	int i;

	memset(b, 0xEE, QTD_RUN_SIZE);
	b[0] = (mk_u8)t;
	b[1] = (mk_u8)flags;
	for (i = 0; i < 4; i++)
		b[4 + i] = (mk_u8)(writes >> 8 * i);
}

/* Is b the device's answer to test t with this count? */
static int
answer_ok(int unit, unsigned t, const mk_u8 *b, mk_u32 count)
{
	unsigned i, end = 0;

	for (i = 16; i < QTD_RUN_SIZE; i++) {
		if (!tests[t].name[i - 16])
			end = 1;
		if (b[i] != (end ? 0 : (mk_u8)tests[t].name[i - 16]))
			break;
	}
	if (i == QTD_RUN_SIZE && b[0] == t && b[1] == 1 && !b[2] && !b[3] &&
	    le32(b + 8) == tests[t].offset && le32(b + 12) == tests[t].value &&
	    le32(b + 4) == count)
		return 1;
	return mk_fail("pci-testdev %d test %u: number %u, width %u, %u writes "
		       "instead of %u, offset %x, value %x, name to byte %u", unit, t,
		       b[0], b[1], le32(b + 4), count, le32(b + 8), le32(b + 12), i);
}

static int
run(int unit, unsigned t, unsigned flags, mk_u32 writes)
{
	mk_u8 b[QTD_RUN_SIZE];
	unsigned st;

	request(b, t, flags, writes);
	st = mk_gio(unit, QTD_OP_RUN, 0, b, sizeof b, MS);
	if (st != UDI_OK)
		return mk_fail("pci-testdev %d test %u: status %x", unit, t, st);
	return answer_ok(unit, t, b, tests[t].counts && !flags ? writes : 0);
}

/* ---- the checks, in order ------------------------------------------------------ */

static int
functions(void)
{
	int i;

	for (i = 0; i < UNITS; i++) {
		card[i] = mk_pci_by_id(0x1b36, 0x0005, i);
		if (!card[i] || card[i]->irq != 0xFF || card[i]->bar[0].size != 0x1000 ||
		    card[i]->bar[0].io || card[i]->bar[1].size != 0x100 ||
		    !card[i]->bar[1].io ||
		    card[i]->bar[2].size != (i ? 64UL << 20 : 0) || mk_gio_size(i) != 0)
			return mk_fail("pci-testdev %d: wrong function", i);
	}
	if (mk_gio_units() != UNITS || (mk_pci_read(card[1]->bdf, 0x18, 4) & 0xF) != 0xC)
		return mk_fail("pci-testdev: %d units", mk_gio_units());
	return mk_pass("pci-testdev without and with a 64 MiB 64-bit BAR");
}

/* Every test with the value that it wants and with another one. The numbers
 * of writes differ, so that drive.py can tell them apart in the trace. */
static int
all_tests(void)
{
	unsigned t;
	int i;

	if (!mk_host("trace on", 0, 0))
		return 0;
	for (i = 0; i < UNITS; i++)
		for (t = 0; t < QTD_TESTS; t++)
			if (!run(i, t, 0, 5 + 20 * i + t) ||
			    !run(i, t, QTD_OTHER_VALUE, 40 + 20 * i + t))
				return 0;
	return mk_host("trace off", 0, 0) &&
	       mk_pass("pci-testdev: 6 tests on 2 functions, right and wrong value");
}

/* More writes than fit in one trans list. Both devices keep their test, for
 * drive.py to read. */
static int
long_runs(void)
{
	return run(0, 0, 0, 0) && run(0, 0, 0, 1) && run(0, 3, 0, 2048) &&
	       run(0, 3, 0, 5000) && run(1, 0, 0, 2049) &&
	       mk_host("selected 3 5000 0 2049", 0, 0) &&
	       mk_pass("pci-testdev counts up to 5000 writes");
}

static int
refusals(void)
{
	static const struct { mk_u32 op; mk_u8 test, flags; mk_u32 writes, len, want; } bad[] = {
		{ QTD_OP_RUN, QTD_TESTS, 0, 1, QTD_RUN_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_RUN, 0xFF, 0, 1, QTD_RUN_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_RUN, 0, 2, 1, QTD_RUN_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_RUN, 0, 0, QTD_MAX_WRITES + 1, QTD_RUN_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_RUN, 0, 0, 0xFFFFFFFF, QTD_RUN_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_RUN, 0, 0, 1, QTD_RUN_SIZE - 1, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_RUN, 0, 0, 1, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ QTD_OP_INTERRUPT, 0, 0, 1, QTD_INTERRUPT_SIZE, UDI_STAT_NOT_SUPPORTED },
		{ QTD_OP_LATCH, 0, 0, 1, QTD_LATCH_SIZE, UDI_STAT_NOT_SUPPORTED },
		{ QTD_OP_FLUSH, 0, 0, 1, 16, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_READ, 0, 0, 1, 16, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_WRITE, 0, 0, 1, 16, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 0, 1, 16, UDI_STAT_NOT_SUPPORTED }
	};
	mk_u8 b[QTD_RUN_SIZE];
	unsigned k, st;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		request(b, bad[k].test, bad[k].flags, bad[k].writes);
		st = mk_gio(0, bad[k].op, 0, b, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("pci-testdev refusal %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	/* Nothing of that has reached the device. */
	return mk_host("selected 3 5000 0 2049", 0, 0) &&
	       mk_pass("pci-testdev: bad tests, counts, lengths and operations refused");
}

/* A long request runs, QTD_QUEUE wait and the next one is turned away. */
static int
queue(void)
{
	static mk_u8 b[QTD_QUEUE + 2][QTD_RUN_SIZE];
	mk_u64 end = mk_ticks + MS;
	unsigned st;
	int k;

	for (k = 0; k < QTD_QUEUE + 2; k++) {
		request(b[k], k ? 3 : 0, 0, k ? (mk_u32)k : QTD_MAX_WRITES);
		if (mk_gio_start(0, k, QTD_OP_RUN, 0, b[k], QTD_RUN_SIZE) != 0)
			return mk_fail("pci-testdev queue: request %d not sent", k);
	}
	for (k = 0; k < QTD_QUEUE + 2; k++) {
		while (!mk_gio_done(0, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("pci-testdev queue: no answer to %d", k);
			mk_udi_run(1);
		}
		if (st != (k <= QTD_QUEUE ? UDI_OK : UDI_STAT_BUSY))
			return mk_fail("pci-testdev queue: request %d: status %x", k, st);
		if (st == UDI_OK &&
		    !answer_ok(0, k ? 3 : 0, b[k], k ? (mk_u32)k : QTD_MAX_WRITES))
			return 0;
	}
	return mk_pass("pci-testdev queue of %d requests", QTD_QUEUE + 1);
}

static mk_u32
count_now(const volatile mk_u8 *reg)
{
	return reg[12] | (mk_u32)reg[13] << 8 | (mk_u32)reg[14] << 16 | (mk_u32)reg[15] << 24;
}

/* Unbind the first function during a long request. The second one goes on. */
static int
unbind(void)
{
	static mk_u8 b[3][QTD_RUN_SIZE];
	unsigned long heap = mk_udi_heap_used();
	const volatile mk_u8 *reg = mk_mmio_map(card[0]->bar[0].base, 0x1000);
	unsigned st[3] = { 0, 0, 0 };
	mk_u32 before;
	int k;

	for (k = 0; k < 3; k++) {
		request(b[k], 0, 0, QTD_MAX_WRITES);
		if (mk_gio_start(0, k, QTD_OP_RUN, 0, b[k], QTD_RUN_SIZE) != 0)
			return mk_fail("pci-testdev unbind: request %d not sent", k);
	}
	(void)mk_udi_poll();
	before = count_now(reg);
	if (!mk_unbind("udi_qtestdev", MS))
		return mk_fail("pci-testdev unbind did not finish");
	for (k = 0; k < 3; k++)
		if (!mk_gio_done(0, k, &st[k], 0) || st[k] != UDI_STAT_TERMINATED)
			return mk_fail("pci-testdev unbind: request %d: status %x", k, st[k]);
	if (before == 0 || before >= QTD_MAX_WRITES)
		return mk_fail("pci-testdev unbind: %u writes before it", before);
	/* A deselected device reads 0. The name says which test is selected. */
	if (reg[16] != 0 || mk_bound("udi_qtestdev") != 1 || mk_bound("giomap") != 1 ||
	    mk_udi_heap_used() >= heap)
		return mk_fail("pci-testdev unbind: name %x, %d bound, heap %lu -> %lu",
			       reg[16], mk_bound("udi_qtestdev"), heap, mk_udi_heap_used());
	return run(1, 4, 0, 3) && run(1, 3, 0, 77) &&
	       mk_pass("pci-testdev unbound during a request, the other one works");
}

/* A read of the device empties the eventfd of the selected test. A request that
 * an unbind cuts short reads nothing after its writes, so that drive.py finds
 * their number in the eventfd. */
static int
eventfd(void)
{
	static mk_u8 b[QTD_RUN_SIZE];
	const volatile mk_u8 *reg = mk_mmio_map(card[1]->bar[0].base, 0x1000);
	unsigned st = 0;

	request(b, 5, 0, QTD_MAX_WRITES);
	if (mk_gio_start(1, 0, QTD_OP_RUN, 0, b, QTD_RUN_SIZE) != 0)
		return mk_fail("pci-testdev eventfd: request not sent");
	(void)mk_udi_poll();
	if (!mk_unbind("udi_qtestdev", MS) || !mk_gio_done(1, 0, &st, 0) ||
	    st != UDI_STAT_TERMINATED || mk_bound("udi_qtestdev") || mk_bound("giomap") ||
	    reg[16] != 0)
		return mk_fail("pci-testdev eventfd: status %x, %d bound, name %x", st,
			       mk_bound("udi_qtestdev"), reg[16]);
	return mk_host("eventfd", 0, 0) &&
	       mk_pass("pci-testdev unbound during writes to an eventfd");
}

static void
test(void)
{
	mk_udi_report();
	(void)(functions() && all_tests() && long_runs() && refusals() && queue() &&
	       unbind() && eventfd());
}

MK_GROUP = { .name = "testdevs", .test = test };
