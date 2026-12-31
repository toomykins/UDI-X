/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's virtio-mem through udi_viomem and the shared GIO client. This file is
 * the OS that chooses blocks and uses them. drive.py is the host that asks for
 * memory, and compares every step with QEMU's own records and its RAM. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_modules.h"
#include "mk_gio.h"
#include "viomem_gio.h"

#define MS	10000UL
#define DRIVER	"udi_viomem"
#define EDGE	8192UL		/* bytes written at both ends of a block */
#define MASTER	0x4U		/* bits of the PCI command register */
#define NO_INTX	0x400U

/* What QEMU makes usable beyond the requested size, in bytes. */
#ifdef __aarch64__
#define EXTRA	(1UL << 30)
#else
#define EXTRA	(256UL << 20)
#endif

static const mk_pci_dev_t *dev;
static unsigned long heap_before;

typedef struct {
	mk_u64 addr, block;
	mk_u32 range, usable, plugged, requested, flags, node;
} state_t;
static state_t now;			/* from state() */
static mk_u8 *mem;			/* the first device's range */

/* The driver is gone. Has it freed at least its DMA pages, the queue's and
 * that for requests, on each device? The variant rebind compares exactly. */
static int
freed(int units)
{
	return mk_udi_heap_used() + (unsigned long)units * 2 * 4096 <= heap_before;
}

static int
variant_is(const char *name)
{
	return udi_strcmp(mk_variant(), name) == 0;
}

/* These two run in virtual time, without drive.py. See run.sh. */
static int alone(void) { return variant_is("odd") || variant_is("dead"); }

static const char *
text(const char *fmt, ...)
{
	static char line[80];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	return line;
}

static mk_u64
le(const mk_u8 *b, int bytes)
{
	mk_u64 v = 0;

	while (bytes-- > 0)
		v = v << 8 | b[bytes];
	return v;
}

static void
put(mk_u8 *b, mk_u64 v, int bytes)
{
	for (; bytes > 0; bytes--, v >>= 8)
		*b++ = (mk_u8)v;
}

/* ---- requests -------------------------------------------------------------------- */

static int
state(int unit, const char *when)
{
	mk_u8 b[VIOMEM_STATE_SIZE];
	unsigned st = mk_gio(unit, UDI_GIO_OP_READ, 0, b, sizeof b, MS);

	if (st != UDI_OK)
		return mk_fail("memory %s: state: status %x", when, st);
	now.addr = le(b + VIOMEM_STATE_ADDR, 8);
	now.block = le(b + VIOMEM_STATE_BLOCK, 8);
	now.range = (mk_u32)le(b + VIOMEM_STATE_RANGE, 4);
	now.usable = (mk_u32)le(b + VIOMEM_STATE_USABLE, 4);
	now.plugged = (mk_u32)le(b + VIOMEM_STATE_PLUGGED, 4);
	now.requested = (mk_u32)le(b + VIOMEM_STATE_REQUESTED, 4);
	now.flags = (mk_u32)le(b + VIOMEM_STATE_FLAGS, 4);
	now.node = (mk_u32)le(b + VIOMEM_STATE_NODE, 4);
	return 1;
}

/* The state has to show these numbers. */
static int
expect(int unit, const char *when, mk_u32 usable, mk_u32 plugged, mk_u32 requested)
{
	if (!state(unit, when))
		return 0;
	if (now.usable != usable || now.plugged != plugged || now.requested != requested)
		return mk_fail("memory %s: usable %u, plugged %u, requested %u, not %u, %u, %u",
			       when, now.usable, now.plugged, now.requested, usable, plugged,
			       requested);
	return 1;
}

static unsigned
request(int unit, unsigned op, mk_u32 first, mk_u32 count, mk_u32 *answer)
{
	mk_u8 b[8];
	unsigned st;

	if (op == VIOMEM_OP_UNPLUG_ALL)
		return mk_gio(unit, op, 0, 0, 0, MS);
	put(b, first, 4);
	put(b + 4, count, 4);
	st = mk_gio(unit, op, 0, b, sizeof b, MS);
	if (answer)
		*answer = (mk_u32)le(b, 4);
	return st;
}

static int
change(int unit, unsigned op, mk_u32 first, mk_u32 count, unsigned want)
{
	unsigned st = request(unit, op, first, count, 0);

	if (st != want)
		return mk_fail("memory %s %u+%u: status %x, not %x",
			       op == VIOMEM_OP_PLUG ? "plug" : op == VIOMEM_OP_UNPLUG ?
			       "unplug" : "unplug all", first, count, st, want);
	return 1;
}

static int
plug(mk_u32 first, mk_u32 count)
{
	return change(0, VIOMEM_OP_PLUG, first, count, UDI_OK);
}

static int
unplug(mk_u32 first, mk_u32 count)
{
	return change(0, VIOMEM_OP_UNPLUG, first, count, UDI_OK);
}

static int
query(int unit, mk_u32 first, mk_u32 count, mk_u32 want)
{
	mk_u32 is = 99;
	unsigned st = request(unit, VIOMEM_OP_QUERY, first, count, &is);

	if (st != UDI_OK || is != want)
		return mk_fail("memory query %u+%u: status %x, %u, not %u", first, count, st,
			       is, want);
	return 1;
}

/* n requests from slot 0 on. Each must have ended with the status in want[]. */
static int
answers(const char *what, unsigned n, const unsigned *want, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	unsigned st, k;

	for (k = 0; k < n; k++) {
		while (!mk_gio_done(0, (int)k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("memory %s: no answer to request %u", what, k);
			mk_udi_run(1);
		}
		if (st != want[k])
			return mk_fail("memory %s: request %u: status %x, not %x", what, k,
				       st, want[k]);
	}
	return 1;
}

/* ---- events ------------------------------------------------------------------------ */

static int event_unit;
static unsigned events_seen;

static int
event_here(void)
{
	unsigned code = 0;

	return mk_gio_events(event_unit, &code) != events_seen && code == VIOMEM_EV_REQUESTED;
}

/* The host asks for this many blocks. */
static int
resize(int unit, mk_u32 blocks)
{
	event_unit = unit;
	events_seen = mk_gio_events(unit, 0);
	return mk_host(text("request %d %u", unit, blocks), 0, 0) &&
	       (mk_wait(event_here, MS) || mk_fail("memory: no event for a new size"));
}

static mk_u32
usable_for(mk_u32 requested)
{
	mk_u64 n = requested + EXTRA / now.block;

	return n < now.range ? (mk_u32)n : now.range;
}

/* ---- the memory ---------------------------------------------------------------------- */

static int
map(void)
{
#ifdef __aarch64__
	/* The kernel maps nothing from 2 GiB on. Add the third entry of its
	 * first-level table: 1 GiB of normal memory, like that for the RAM. */
	mk_u64 *l1;

	if (now.addr != 2UL << 30)
		return mk_fail("memory at %lx, not at 2 GiB", now.addr);
	__asm__ volatile ("mrs %0, ttbr0_el1" : "=r" (l1));
	l1[2] = now.addr | 0x0060000000000705UL;
	__asm__ volatile ("dsb sy; isb");
	mem = (mk_u8 *)now.addr;
#else
	mem = mk_mmio_map(now.addr, 256UL << 20);
#endif
	return mem != 0 || mk_fail("memory: cannot map %lx", now.addr);
}

/* Write 8 KiB at both ends of these blocks, or compare them. drive.py knows
 * the same bytes. */
static void
fill(mk_u32 first, mk_u32 count)
{
	mk_u32 b, i;

	for (b = first; b < first + count; b++)
		for (i = 0; i < EDGE; i++) {
			mem[b * now.block + i] = mk_pattern(b + 1, i);
			mem[(b + 1) * now.block - EDGE + i] = mk_pattern(b + 1, EDGE + i);
		}
}

static int
intact(const char *when, mk_u32 first, mk_u32 count)
{
	mk_u32 b, i;

	for (b = first; b < first + count; b++)
		for (i = 0; i < EDGE; i++)
			if (mem[b * now.block + i] != mk_pattern(b + 1, i) ||
			    mem[(b + 1) * now.block - EDGE + i] != mk_pattern(b + 1, EDGE + i))
				return mk_fail("memory %s: block %u has changed at %u", when,
					       b, i);
	return 1;
}

/* ---- the checks of the plain boot, in order --------------------------------------------- */

/* The address and sizes are QEMU's. */
static int
bound(int units, mk_u32 requested)
{
	mk_u32 want = VIOMEM_F_NODE | VIOMEM_F_INACCESSIBLE;
	int u;

#ifndef __aarch64__
	if (variant_is("dead"))		/* see run.sh */
		want = VIOMEM_F_NODE;
#endif
	if (mk_gio_units() != units || mk_gio_size(0) != VIOMEM_STATE_SIZE)
		return mk_fail("memory: %d unit(s) of %lu bytes", mk_gio_units(), mk_gio_size(0));
	for (u = units; u-- > 0;) {
		if (!state(u, "at the start") ||
		    !expect(u, "at the start", requested ? usable_for(requested) : 0, 0,
			    requested))
			return 0;
		if (now.flags != want)
			return mk_fail("memory: flags %x, not %x", now.flags, want);
		if (!alone() && !mk_host(text("range %d %lx %lx %u %u", u, now.addr, now.block, now.range,
				  now.node), 0, 0))
			return 0;
	}
	return mk_pass("memory of %u blocks bound, flags %x", now.range, now.flags);
}

static int
grow(void)
{
	mk_u64 irqs = mk_irq_count(dev->irq);

	if (!resize(0, 32) || !expect(0, "with a new size", usable_for(32), 0, 32))
		return 0;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (irqs == 0)
		return mk_fail("memory: the new size came without an interrupt");
	mk_pass("memory: the host asks for 32 blocks, by event and %lu interrupt(s)", irqs);

	irqs = mk_irq_count(dev->irq);
	if (!plug(0, 4) || !plug(10, 6) || !plug(100, 1) || !map())
		return 0;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (irqs == 0)
		return mk_fail("memory plugged without interrupts");
	fill(0, 4);
	fill(10, 6);
	fill(100, 1);
	return expect(0, "plugged", usable_for(32), 11, 32) && query(0, 0, 4, VIOMEM_PLUGGED) &&
	       query(0, 4, 6, VIOMEM_UNPLUGGED) && query(0, 0, 16, VIOMEM_MIXED) &&
	       query(0, 100, 1, VIOMEM_PLUGGED) &&
	       query(0, 0, now.usable, VIOMEM_MIXED) && mk_host("plugged", 0, 0) &&
	       intact("plugged", 0, 4) && intact("plugged", 10, 6) && intact("plugged", 100, 1) &&
	       mk_pass("memory: 11 blocks plugged and used, %lu interrupts", irqs);
}

static int
refusals(void)
{
	const mk_u32 u = now.usable, r = now.range;
	const struct { unsigned op; mk_u32 first, count; unsigned want; } blocks[] = {
		{ VIOMEM_OP_PLUG, 3, 1, UDI_STAT_INVALID_STATE },
		{ VIOMEM_OP_PLUG, 8, 4, UDI_STAT_INVALID_STATE },	/* half plugged */
		{ VIOMEM_OP_PLUG, u, 1, UDI_STAT_INVALID_STATE },	/* not usable */
		{ VIOMEM_OP_PLUG, u - 1, 2, UDI_STAT_INVALID_STATE },
		{ VIOMEM_OP_PLUG, 40, 22, UDI_STAT_RESOURCE_UNAVAIL },	/* 33 of 32 */
		{ VIOMEM_OP_UNPLUG, 4, 1, UDI_STAT_INVALID_STATE },
		{ VIOMEM_OP_UNPLUG, 3, 2, UDI_STAT_INVALID_STATE },
		{ VIOMEM_OP_QUERY, u, 1, UDI_STAT_INVALID_STATE },
		{ VIOMEM_OP_PLUG, 4, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_PLUG, 4, 0x10001, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_PLUG, r, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_PLUG, r - 1, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_UNPLUG, 0xFFFFFFFF, 2, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_QUERY, 0x80000000, 1, UDI_STAT_NOT_UNDERSTOOD }
	};
	static const struct { unsigned op; unsigned long at, len; unsigned want; } raw[] = {
		{ UDI_GIO_OP_READ, 0, VIOMEM_STATE_SIZE + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, VIOMEM_STATE_SIZE, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 1UL << 32, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, VIOMEM_STATE_SIZE, 0, UDI_OK },
		{ UDI_GIO_OP_WRITE, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 8, UDI_STAT_NOT_SUPPORTED },
		{ VIOMEM_OP_PLUG, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_PLUG, 0, 7, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_UNPLUG, 0, 12, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_QUERY, 0, 4, UDI_STAT_NOT_UNDERSTOOD },
		{ VIOMEM_OP_UNPLUG_ALL, 0, 8, UDI_STAT_NOT_UNDERSTOOD }
	};
	static mk_u8 b[VIOMEM_STATE_SIZE + 1];
	unsigned k, st;

	for (k = 0; k < sizeof blocks / sizeof blocks[0]; k++) {
		/* On AArch64 the whole range may be usable. */
		if (u == r && (blocks[k].first == u || blocks[k].first == u - 1) &&
		    blocks[k].want == UDI_STAT_INVALID_STATE)
			return mk_fail("memory: the test needs an unusable part");
		st = request(0, blocks[k].op, blocks[k].first, blocks[k].count, 0);
		if (st != blocks[k].want)
			return mk_fail("memory refusal %u: status %x, not %x", k, st,
				       blocks[k].want);
	}
	for (k = 0; k < sizeof raw / sizeof raw[0]; k++) {
		st = mk_gio(0, raw[k].op, raw[k].at, b, raw[k].len, MS);
		if (st != raw[k].want)
			return mk_fail("memory raw refusal %u: status %x, not %x", k, st,
				       raw[k].want);
	}
	/* a part of the state */
	st = mk_gio(0, UDI_GIO_OP_READ, VIOMEM_STATE_PLUGGED - 1, b, 3, MS);
	if (st != UDI_OK || b[0] != 0 || b[1] != 11 || b[2] != 0)
		return mk_fail("memory: 3 bytes of the state: status %x, %x %x %x", st, b[0],
			       b[1], b[2]);
	return expect(0, "after refusals", u, 11, 32) && mk_host("refused", 0, 0) &&
	       mk_pass("memory: bad requests refused, nothing changed");
}

static int
shrink(void)
{
	mk_u32 i;

	if (!unplug(2, 2) || !unplug(100, 1) || !expect(0, "unplugged", usable_for(32), 8, 32) ||
	    !query(0, 0, 2, VIOMEM_PLUGGED) || !query(0, 2, 2, VIOMEM_UNPLUGGED) ||
	    !mk_host("unplugged", 0, 0) || !intact("unplugged", 0, 2) ||
	    !intact("unplugged", 10, 6) || !plug(2, 1))
		return 0;
	/* QEMU has dropped the pages, so this is a new block. */
	for (i = 0; i < now.block; i++)
		if (mem[2 * now.block + i])
			return mk_fail("memory: block 2 still has old contents at %u", i);
	return unplug(2, 1) && mk_pass("memory: 3 blocks unplugged, the others are intact");
}

/* A migration keeps the device from changing anything. */
static int
busy(void)
{
	return mk_host("migrate", 0, 0) &&
	       change(0, VIOMEM_OP_PLUG, 20, 1, UDI_STAT_BUSY) &&
	       change(0, VIOMEM_OP_UNPLUG, 0, 1, UDI_STAT_BUSY) &&
	       change(0, VIOMEM_OP_UNPLUG_ALL, 0, 0, UDI_STAT_BUSY) &&
	       query(0, 0, 2, VIOMEM_PLUGGED) && query(0, 20, 1, VIOMEM_UNPLUGGED) &&
	       mk_host("cancel", 0, 0) && plug(20, 1) &&
	       expect(0, "after a migration", usable_for(32), 9, 32) &&
	       mk_pass("memory: the device is busy during a migration");
}

static void
intx(int on)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2) & ~NO_INTX;

	mk_pci_write(dev->bdf, 4, 2, on ? cmd : cmd | NO_INTX);
}

/* With INTx off in the PCI command register the timer has to notice the
 * answer. Meanwhile VIOMEM_QUEUE requests wait. The next one is refused. */
static int
no_interrupt(void)
{
	static mk_u8 b[VIOMEM_QUEUE + 2][VIOMEM_STATE_SIZE];
	unsigned want[VIOMEM_QUEUE + 2] = { UDI_OK }, k;
	mk_u64 irqs = mk_irq_count(dev->irq), start = mk_ticks;
	int ok = 1;

	intx(0);
	put(b[0], 30, 4);
	put(b[0] + 4, 1, 4);
	want[VIOMEM_QUEUE + 1] = UDI_STAT_BUSY;
	for (k = 0; ok && k < VIOMEM_QUEUE + 2; k++)
		if (mk_gio_start(0, (int)k, k ? UDI_GIO_OP_READ : VIOMEM_OP_PLUG, 0, b[k],
				 k ? VIOMEM_STATE_SIZE : 8) != 0)
			ok = mk_fail("memory queue: request %u not sent", k);
	ok = ok && answers("queue", VIOMEM_QUEUE + 2, want, MS);
	irqs = mk_irq_count(dev->irq) - irqs;
	start = mk_ticks - start;
	intx(1);
	if (!ok)
		return 0;
	for (k = 1; k <= VIOMEM_QUEUE; k++)
		if (le(b[k] + VIOMEM_STATE_PLUGGED, 4) != 10)
			return mk_fail("memory queue: request %u was not done in order", k);
	if (irqs != 0 || start < 900)
		return mk_fail("memory without INTx: %lu interrupts, %lu ms", irqs, start);
	return mk_pass("memory works without interrupts, %d requests queued", VIOMEM_QUEUE);
}

static int
empty(void)
{
	return resize(0, 4) && expect(0, "with less requested", usable_for(32), 10, 4) &&
	       change(0, VIOMEM_OP_PLUG, 50, 1, UDI_STAT_RESOURCE_UNAVAIL) &&
	       intact("before all is unplugged", 0, 2) &&
	       change(0, VIOMEM_OP_UNPLUG_ALL, 0, 0, UDI_OK) &&
	       expect(0, "empty", usable_for(4), 0, 4) &&
	       query(0, 0, now.usable, VIOMEM_UNPLUGGED) && mk_host("empty", 0, 0) &&
	       mk_pass("memory: all unplugged at once, %u blocks stay usable", now.usable);
}

/* Without INTx, so that the driver does not know about the device's answer. */
static int
unbind(void)
{
	static const unsigned want[3] = {
		UDI_STAT_TERMINATED, UDI_STAT_TERMINATED, UDI_STAT_TERMINATED
	};
	static mk_u8 b[3][8];
	unsigned k;

	if (!plug(0, 2))
		return 0;
	fill(0, 2);
	intx(0);
	for (k = 0; k < 3; k++) {
		put(b[k], 2 + k, 4);
		put(b[k] + 4, 1, 4);
		if (mk_gio_start(0, (int)k, VIOMEM_OP_PLUG, 0, b[k], 8) != 0)
			return mk_fail("memory: request %u not sent", k);
	}
	while (mk_udi_poll())			/* the first goes to the device */
		;
	if (!mk_unbind(DRIVER, MS))
		return mk_fail("memory unbind did not finish");
	if (!answers("unbind", 3, want, 0) || !mk_host("unbound", 0, 0) ||
	    !intact("after unbind", 0, 2))
		return 0;
	if (mk_bound(DRIVER) || mk_bound("giomap") || !freed(1))
		return mk_fail("memory unbind: %d bound, heap %lu -> %lu", mk_bound(DRIVER),
			       heap_before, mk_udi_heap_used());
	return mk_pass("memory unbound during 3 requests, plugged blocks are intact");
}

/* ---- the variant nodes ------------------------------------------------------------------- */

/* Two devices. QEMU removes the memory of each from the address space while
 * none of its blocks is plugged. */
static int
nodes(void)
{
	if (!mk_host("absent 0 1", 0, 0) || !resize(1, 8) || !resize(0, 6) ||
	    !change(1, VIOMEM_OP_PLUG, 5, 3, UDI_OK) || !mk_host("absent 0", 0, 0) ||
	    !change(0, VIOMEM_OP_PLUG, 1, 2, UDI_OK) || !expect(1, "second", usable_for(8), 3, 8) ||
	    !expect(0, "first", usable_for(6), 2, 6) || !query(0, 5, 1, VIOMEM_UNPLUGGED) ||
	    !query(1, 5, 3, VIOMEM_PLUGGED) || !mk_host("present", 0, 0) || !map())
		return 0;
	fill(1, 2);
	if (!mk_host("filled", 0, 0))
		return 0;
	mk_pass("memory of two devices plugged");
	if (!change(1, VIOMEM_OP_UNPLUG, 5, 3, UDI_OK) || !mk_host("absent 1", 0, 0) ||
	    !intact("next to the other device", 1, 2) ||
	    !change(0, VIOMEM_OP_UNPLUG_ALL, 0, 0, UDI_OK) || !mk_host("absent 0 1", 0, 0))
		return 0;
	mk_pass("memory of two devices unplugged");
	if (!mk_unbind(DRIVER, MS) || mk_bound(DRIVER) != 1 || mk_gio_units() != 1 ||
	    !mk_unbind(DRIVER, MS) || mk_bound(DRIVER) || !freed(2))
		return mk_fail("memory unbind: %d bound, heap %lu -> %lu", mk_bound(DRIVER),
			       heap_before, mk_udi_heap_used());
	return mk_pass("memory: both devices unbound");
}

/* ---- the variant rebind ------------------------------------------------------------------ */

/* Load a driver again, as mk_udi_start() does. The status of the bind. The
 * image can have a giomap for each group. */
static unsigned
load(const char *name)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	while (udi_strcmp(m->name, name) != 0 || !mk_word_in("viomem", m->groups))
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info, props));
}

static int unit_here(void) { return mk_gio_units() == 1; }

/* The client leaves while the device has its request and another one waits. The
 * driver stays, and the next client must not see the old answer. */
static int
new_client(void)
{
	static const unsigned want[2] = { UDI_STAT_TERMINATED, UDI_STAT_TERMINATED };
	static mk_u8 b[2][8];
	unsigned long heap[2];
	unsigned k, i;

	for (k = 0; k < 2; k++) {
		intx(0);
		for (i = 0; i < 2; i++) {
			put(b[i], 10 + 2 * k + i, 4);
			put(b[i] + 4, 1, 4);
			if (mk_gio_start(0, (int)i, VIOMEM_OP_PLUG, 0, b[i], 8) != 0)
				return mk_fail("memory: request %u not sent", i);
		}
		while (mk_udi_poll())
			;
		_udi_MA_destroy_driver_by_name("giomap");
		if (mk_gio_units() || mk_bound(DRIVER) != 1 || !answers("old client", 2, want, 0))
			return mk_fail("memory: the client has not left");
		if (load("giomap") != UDI_OK || !mk_wait(unit_here, MS))
			return mk_fail("memory: no new client");
		/* The first request was executed, the second was not. */
		if (!query(0, 10 + 2 * k, 2, VIOMEM_MIXED) ||
		    !expect(0, "with a new client", usable_for(8), 5 + k, 8))
			return 0;
		intx(1);
		mk_udi_run(20);			/* the interrupt that was held back */
		heap[k] = mk_udi_heap_used();
	}
	if (heap[0] != heap[1])
		return mk_fail("memory with new clients: heap %lu -> %lu", heap[0], heap[1]);
	return mk_pass("memory: a new client replaces one with requests, twice");
}

/* The device keeps the blocks and their contents. */
static int
rebind(void)
{
	static const unsigned want[2] = { UDI_STAT_TERMINATED, UDI_STAT_TERMINATED };
	static mk_u8 b[2][8];
	unsigned long heap[2];
	int k, i;

	if (!resize(0, 8) || !plug(4, 4) || !map())
		return 0;
	fill(4, 4);
	for (k = 0; k < 2; k++) {
		/* One request is in the device and one waits. */
		intx(0);
		for (i = 0; i < 2; i++) {
			put(b[i], 4, 4);
			put(b[i] + 4, 4, 4);
			if (mk_gio_start(0, i, VIOMEM_OP_QUERY, 0, b[i], 8) != 0)
				return mk_fail("memory: query %d not sent", i);
		}
		while (mk_udi_poll())
			;
		_udi_MA_destroy_driver_by_name(DRIVER);
		intx(1);
		if (!answers("unloaded", 2, want, 0))
			return 0;
		if (mk_gio_units() || mk_bound(DRIVER) || !mk_host("unloaded", 0, 0))
			return mk_fail("memory: not unloaded");
		if (load(DRIVER) != UDI_OK || !mk_wait(unit_here, MS))
			return mk_fail("memory: not bound again");
		if (!expect(0, "bound again", usable_for(8), 4, 8) ||
		    !query(0, 4, 4, VIOMEM_PLUGGED) || !query(0, 0, 4, VIOMEM_UNPLUGGED) ||
		    !intact("bound again", 4, 4))
			return 0;
		heap[k] = mk_udi_heap_used();
	}
	if (heap[0] != heap[1])
		return mk_fail("memory bound again: heap %lu -> %lu", heap[0], heap[1]);
	mk_pass("memory bound again, twice, with 4 blocks plugged");
	if (!unplug(4, 1) || !plug(0, 1) || !expect(0, "after a new bind", usable_for(8), 4, 8) ||
	    !new_client() || !resize(0, 0) || !change(0, VIOMEM_OP_UNPLUG_ALL, 0, 0, UDI_OK) ||
	    !expect(0, "given back", 0, 0, 0) || !mk_host("empty", 0, 0))
		return 0;
	return mk_pass("memory: a new driver can unplug what the old one left");
}

/* ---- the variant odd ------------------------------------------------------------------------- */

/* The memory of an ivshmem device takes the place of the registers. The test
 * writes the configuration and answers the requests, as QEMU never would. The
 * layout is that of QEMU's BAR 4. There are no interrupts, so the driver's
 * timer finds the answers. */
#define CONFIG	0x2000		/* the device configuration */
static volatile mk_u8 *fake;

static mk_u32 fake32(mk_u32 at) { return *(volatile mk_u32 *)(fake + at); }

static void
configure(mk_u64 block, mk_u64 addr, mk_u64 range, mk_u64 usable, mk_u64 plugged,
	  mk_u64 requested)
{
	const mk_u64 v[7] = { block, 0, addr, range, usable, plugged, requested };
	volatile mk_u32 *reg = (volatile mk_u32 *)fake;
	int i;

	for (i = 0; i < 0x4000 / 4; i++)
		reg[i] = 0;
	reg[1] = 0xFFFFFFFF;		/* device_feature */
	reg[4] = 1U << 16;		/* num_queues */
	reg[6] = 64;			/* queue_size */
	for (i = 0; i < 7; i++) {
		reg[(CONFIG + 8 * i) / 4] = (mk_u32)v[i];
		reg[(CONFIG + 8 * i) / 4 + 1] = (mk_u32)(v[i] >> 32);
	}
}

static unsigned
load_fake(void)
{
	const mk_pci_dev_t *ram = mk_pci_by_id(0x1af4, 0x1110, 0);
	mk_pci_dev_t *d = (mk_pci_dev_t *)dev;	/* the kernel's table */
	mk_u64 base = d->bar[4].base;
	unsigned st;

	d->bar[4].base = ram->bar[2].base;
	st = load(DRIVER);
	d->bar[4].base = base;
	mk_udi_run(10);
	return st;
}

static int
impossible(void)
{
	const mk_u64 M = 1UL << 20, top = ~0UL - 4 * M + 1;
	const struct { mk_u64 block, addr, range; unsigned want; } odd[] = {
		{ 0, 0, 64 * M, UDI_STAT_CANNOT_BIND },
		{ 3 * M, 0, 63 * M, UDI_STAT_CANNOT_BIND },
		{ (1UL << 33) + 1, 0, 1UL << 40, UDI_STAT_CANNOT_BIND },
		{ 2 * M, M, 64 * M, UDI_STAT_CANNOT_BIND },
		{ 2 * M, 0, 63 * M, UDI_STAT_CANNOT_BIND },
		{ 1UL << 33, 1UL << 32, 1UL << 40, UDI_STAT_CANNOT_BIND },
		{ 2 * M, 0, 0, UDI_STAT_CANNOT_BIND },
		{ 2 * M, top, 6 * M, UDI_STAT_CANNOT_BIND },
		{ 4096, 0, 1UL << 44, UDI_STAT_NOT_SUPPORTED }		/* 2^32 blocks */
	};
	unsigned long heap = 0;
	unsigned k, st;

	for (k = 0; k < sizeof odd / sizeof odd[0]; k++) {
		configure(odd[k].block, odd[k].addr, odd[k].range, 0, 0, 0);
		st = load_fake();
		if (st != odd[k].want || mk_bound(DRIVER) || mk_gio_units())
			return mk_fail("memory: odd device %u: status %x, %d bound", k, st,
				       mk_bound(DRIVER));
		if ((fake32(20) & 0xFF) != 0)	/* device_status */
			return mk_fail("memory: odd device %u left in state %x", k,
				       fake32(20) & 0xFF);
		if (k == 0)
			heap = mk_udi_heap_used();
		else if (mk_udi_heap_used() != heap)
			return mk_fail("memory: odd device %u: heap %lu -> %lu", k, heap,
				       mk_udi_heap_used());
	}
	return mk_pass("memory: %u impossible devices refused", k);
}

static mk_u16 used_idx;

/* Look at the request in the queue, and answer it. */
static int
answer(mk_u32 type, mk_u64 addr, mk_u32 blocks, mk_u32 resp, mk_u32 is, mk_u32 len)
{
	volatile mk_u8 *desc = (volatile mk_u8 *)(mk_uptr)fake32(32);
	volatile mk_u8 *avail = (volatile mk_u8 *)(mk_uptr)fake32(40);
	volatile mk_u8 *used = (volatile mk_u8 *)(mk_uptr)fake32(48);
	mk_u32 size = fake32(24) & 0xFFFF, head;
	mk_u8 *req, *out, *second;

	head = avail[4 + 2 * (used_idx % size)];
	req = (mk_u8 *)(mk_uptr)le((const mk_u8 *)desc + 16 * head, 8);
	second = (mk_u8 *)desc + 16 * le((const mk_u8 *)desc + 16 * head + 14, 2);
	out = (mk_u8 *)(mk_uptr)le(second, 8);
	if (le((const mk_u8 *)avail + 2, 2) != (mk_u16)(used_idx + 1) ||
	    le((const mk_u8 *)desc + 16 * head + 8, 4) != 24 || le(second + 8, 4) != 10 ||
	    le(req, 8) != type || le(req + 8, 8) != addr || le(req + 16, 8) != blocks)
		return mk_fail("memory: request type %lx for %lx, %lx blocks, not %x, %lx, %x",
			       le(req, 8), le(req + 8, 8), le(req + 16, 8), type, addr, blocks);
	put(out, resp, 2);
	put(out + 8, is, 2);
	put((mk_u8 *)used + 4 + 8 * (used_idx % size), head, 4);
	put((mk_u8 *)used + 8 + 8 * (used_idx % size), len, 4);
	__atomic_thread_fence(__ATOMIC_SEQ_CST);
	put((mk_u8 *)used + 2, ++used_idx, 2);
	return 1;
}

static int
ask(unsigned op, mk_u32 first, mk_u32 count)
{
	static mk_u8 b[8];

	put(b, first, 4);
	put(b + 4, count, 4);
	if (mk_gio_start(0, 0, op, 0, op == VIOMEM_OP_UNPLUG_ALL ? 0 : b,
			 op == VIOMEM_OP_UNPLUG_ALL ? 0 : 8) != 0)
		return mk_fail("memory: request not sent");
	mk_udi_run(20);
	return 1;
}

static int
odd(void)
{
	const mk_u64 G8 = 1UL << 33, base = 0x7F0000000000UL;
	const mk_pci_dev_t *ram = mk_pci_by_id(0x1af4, 0x1110, 0);
	static const struct { unsigned op; mk_u32 type, resp, is, len; unsigned want; } odd[] = {
		{ VIOMEM_OP_QUERY, 3, 0, 2, 10, UDI_OK },
		{ VIOMEM_OP_QUERY, 3, 0, 3, 10, UDI_STAT_HW_PROBLEM },	/* no such state */
		{ VIOMEM_OP_QUERY, 3, 0, 1, 8, UDI_STAT_HW_PROBLEM },	/* no state */
		{ VIOMEM_OP_PLUG, 0, 4, 0, 10, UDI_STAT_HW_PROBLEM },	/* no such answer */
		{ VIOMEM_OP_PLUG, 0, 0, 0, 0, UDI_STAT_HW_PROBLEM },	/* empty */
		{ VIOMEM_OP_UNPLUG, 1, 0, 0, 10, UDI_OK }
	};
	unsigned k, st;
	const unsigned ok[1] = { UDI_OK };

	_udi_MA_destroy_driver_by_name(DRIVER);
	if (!ram || !ram->bar[2].size || !dev->bar[4].base)
		return mk_fail("memory: no ivshmem device, or no BAR 4");
	mk_pci_write(ram->bdf, 4, 2, mk_pci_read(ram->bdf, 4, 2) | 2);
	fake = mk_mmio_map(ram->bar[2].base, ram->bar[2].size);
	if (!impossible())
		return 0;

	/* Blocks of 8 GiB, and numbers that exceed the range. */
	configure(G8, base, 1000 * G8, 2000 * G8, ~0UL, 3 * G8 + 5);
	if ((st = load_fake()) != UDI_OK || !mk_wait(unit_here, MS))
		return mk_fail("memory: big device: status %x", st);
	if (!expect(0, "of a big device", 1000, 1000, 3))
		return 0;
	if (now.addr != base || now.block != G8 || now.range != 1000)
		return mk_fail("memory: big device: %u blocks of %lx at %lx", now.range,
			       now.block, now.addr);
	for (k = 0; k < sizeof odd / sizeof odd[0]; k++)
		if (!ask(odd[k].op, 990 + k, 4) ||
		    !answer(odd[k].type, base + (990 + k) * G8, 4, odd[k].resp, odd[k].is,
			    odd[k].len) || !answers("odd answer", 1, &odd[k].want, 2000))
			return 0;
	mk_pass("memory: %u answers of an odd device", k);

	/* An answer that comes long after the driver has given up. */
	if (!ask(VIOMEM_OP_UNPLUG_ALL, 0, 0))
		return 0;
	mk_udi_run(1000 * VIOMEM_TIMEOUT + 500);
	if (!mk_gio_done(0, 0, &st, 0) || st != UDI_STAT_TIMEOUT)
		return mk_fail("memory: no timeout, status %x", st);
	if ((st = request(0, VIOMEM_OP_QUERY, 0, 1, 0)) != UDI_STAT_HW_PROBLEM)
		return mk_fail("memory: request to a silent device: status %x", st);
	if (!answer(2, 0, 0, 0, 0, 10) || !ask(VIOMEM_OP_PLUG, 7, 1) ||
	    !answer(0, base + 7 * G8, 1, 0, 0, 10) || !answers("late answer", 1, ok, 2000))
		return 0;
	mk_pass("memory: a device that answers late works again");

	/* A used entry for a request that does not exist. */
	{
		const unsigned want[1] = { UDI_STAT_HW_PROBLEM };
		volatile mk_u8 *used = (volatile mk_u8 *)(mk_uptr)fake32(48);

		if (!ask(VIOMEM_OP_PLUG, 8, 1) || !answer(0, base + 8 * G8, 1, 0, 0, 10))
			return 0;
		put((mk_u8 *)used + 4 + 8 * ((used_idx - 1) % (fake32(24) & 0xFFFF)), 77, 4);
		if (!answers("bad queue", 1, want, 2000))
			return 0;
	}
	if ((st = request(0, VIOMEM_OP_QUERY, 0, 1, 0)) != UDI_STAT_HW_PROBLEM ||
	    !mk_unbind(DRIVER, MS) || mk_bound(DRIVER) || (fake32(20) & 0xFF) != 0)
		return mk_fail("memory: broken device: status %x, %d bound, state %x", st,
			       mk_bound(DRIVER), fake32(20) & 0xFF);
	return mk_pass("memory: a device that breaks the queue is given up");
}

/* ---- the variant dead --------------------------------------------------------------------- */

/* A device that may not use DMA never answers. */
static int
dead(void)
{
	static const unsigned want[3] = {
		UDI_STAT_TIMEOUT, UDI_STAT_HW_PROBLEM, UDI_STAT_HW_PROBLEM
	};
	static mk_u8 b[3][8];
	mk_u64 start = mk_ticks;
	unsigned k, st;

	mk_pci_write(dev->bdf, 4, 2, mk_pci_read(dev->bdf, 4, 2) & ~MASTER);
	for (k = 0; k < 3; k++) {
		put(b[k], k, 4);
		put(b[k] + 4, 1, 4);
		if (mk_gio_start(0, (int)k, VIOMEM_OP_PLUG, 0, b[k], 8) != 0)
			return mk_fail("memory: request %u not sent", k);
	}
	if (!answers("dead", 3, want, 1000 * VIOMEM_TIMEOUT + 5000))
		return 0;
	if (mk_ticks - start < 1000 * VIOMEM_TIMEOUT - 1500)
		return mk_fail("memory gave up after %lu ms", mk_ticks - start);
	mk_pass("memory gives up on a dead device");
	start = mk_ticks;
	st = mk_gio(0, UDI_GIO_OP_READ, 0, b[0], 4, MS);
	if (st != UDI_STAT_HW_PROBLEM || !mk_unbind(DRIVER, MS) || mk_bound(DRIVER) ||
	    mk_ticks - start > 2000 || !freed(1))
		return mk_fail("memory after the timeout: status %x, %d bound", st,
			       mk_bound(DRIVER));
	return mk_pass("memory refuses more requests and unbinds");
}

static void
test(void)
{
	mk_udi_report();
	heap_before = mk_udi_heap_used();
	dev = mk_pci_by_id(0x1af4, 0x1058, 0);
	if (!dev) {
		mk_fail("memory: no device");
		return;
	}
	if (variant_is("nodes"))
		(void)(bound(2, 0) && nodes());
	else if (variant_is("rebind"))
		(void)(bound(1, 0) && rebind());
	else if (variant_is("odd"))
		(void)(bound(1, 0) && odd());
	else if (variant_is("dead"))
		(void)(bound(1, 16) && dead());
	else
		(void)(bound(1, 0) && grow() && refusals() && shrink() && busy() &&
		       no_interrupt() && empty() && unbind());
}

static void
setup(void)
{
	if (alone())
		mk_idle_poll();
}

MK_GROUP = { .name = "viomem", .test = test, .setup = setup };
