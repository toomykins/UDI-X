/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's memory balloon through udi_vioballoon and the shared GIO client.
 * This file is the policy that an OS would have. drive.py is the host that
 * asks for memory, and checks every step against QEMU's own records. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include <udi_std_sprops.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_modules.h"
#include "mk_gio.h"
#include "balloon_gio.h"

#define MS	10000UL
#define DRIVER	"udi_vioballoon"
#define HOLD	(64UL << 10)	/* memory in use, as drive.py knows */
#define MASTER	0x4U		/* bits of the PCI command register */
#define NO_INTX	0x400U

static const mk_pci_dev_t *dev;
static mk_u8 *hold;
static unsigned long heap_before;	/* with an empty balloon */
static mk_u32 flags;			/* from state() */

static int
variant_is(const char *name)
{
	const char *v = mk_variant();

	while (*v && *v == *name)
		v++, name++;
	return *v == *name;
}

static const char *
text(const char *fmt, ...)
{
	static char line[40];
	va_list ap;

	va_start(ap, fmt);
	mk_vsnprintf(line, sizeof line, fmt, ap);
	va_end(ap);
	return line;
}

static mk_u32
le32(const mk_u8 *b)
{
	return b[0] | (mk_u32)b[1] << 8 | (mk_u32)b[2] << 16 | (mk_u32)b[3] << 24;
}

static void
put(mk_u8 *b, mk_u64 v, int bytes)
{
	for (; bytes > 0; bytes--, v >>= 8)
		*b++ = (mk_u8)v;
}

/* Read the state, which has to show these numbers, and take the flags. */
static int
state(const char *when, mk_u32 want_target, mk_u32 want_actual)
{
	mk_u8 b[BALLOON_STATE_SIZE];
	mk_u32 target, actual;
	unsigned st = mk_gio(0, UDI_GIO_OP_READ, 0, b, sizeof b, MS);

	if (st != UDI_OK)
		return mk_fail("balloon %s: state: status %x", when, st);
	target = le32(b + BALLOON_STATE_TARGET);
	actual = le32(b + BALLOON_STATE_ACTUAL);
	flags = le32(b + BALLOON_STATE_FLAGS);
	if (target != want_target || actual != want_actual)
		return mk_fail("balloon %s: %u pages of %u, not %u of %u", when, actual,
			       target, want_actual, want_target);
	return 1;
}

/* Ask for pages and expect the driver to move this many. */
static int
resize(unsigned op, mk_u32 pages, mk_u32 want)
{
	mk_u8 b[4];
	unsigned st;

	put(b, pages, 4);
	st = mk_gio(0, op, 0, b, 4, MS);
	if (st != UDI_OK || le32(b) != want)
		return mk_fail("balloon %s by %u: status %x, %u pages, not %u",
			       op == BALLOON_OP_INFLATE ? "inflate" : "deflate", pages, st,
			       le32(b), want);
	return 1;
}

static unsigned events_seen;
static unsigned event_wanted;

static int
event_here(void)
{
	unsigned code = 0, n = mk_gio_events(0, &code);

	if (n == events_seen)
		return 0;
	events_seen = n;
	return (code & event_wanted) != 0;
}

static int
wait_event(unsigned what)
{
	event_wanted = what;
	return mk_wait(event_here, MS) || mk_fail("balloon: no event %x", what);
}

static int
new_target(mk_u32 pages, mk_u32 have)
{
	events_seen = mk_gio_events(0, 0);
	return mk_host(text("target %u", pages), 0, 0) && wait_event(BALLOON_EV_TARGET) &&
	       state("with a new target", pages, have);
}

/* ---- the checks, in order ---------------------------------------------- */

static int
bound(void)
{
	mk_u32 want = BALLOON_F_STATS | BALLOON_F_STATS_WANTED;

	if (variant_is("modern"))
		want |= BALLOON_F_BELOW_TARGET;
	if (mk_gio_units() != 1 || mk_gio_size(0) != BALLOON_STATE_SIZE)
		return mk_fail("balloon: %d unit(s) of %lu bytes", mk_gio_units(),
			       mk_gio_size(0));
	if (!state("start", 0, 0))
		return 0;
	if (flags != want)
		return mk_fail("balloon: flags %x, not %x", flags, want);
	return mk_pass("balloon bound, empty, flags %x", flags);
}

static int
inflate(void)
{
	mk_u64 irqs = mk_irq_count(dev->irq);
	unsigned long heap = mk_udi_heap_used();
	unsigned i;

	hold = mk_heap_alloc(HOLD, 32);
	if (!hold)
		return mk_fail("balloon: no memory for the test");
	for (i = 0; i < HOLD; i++)
		hold[i] = mk_pattern(1, i);
	if (!new_target(1000, 0))
		return 0;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (irqs == 0)
		return mk_fail("balloon: the target came without an interrupt");
	mk_pass("balloon target of 1000 pages, by event and %lu interrupt(s)", irqs);

	irqs = mk_irq_count(dev->irq);
	if (!resize(BALLOON_OP_INFLATE, 0, 0) || !resize(BALLOON_OP_INFLATE, 1, 1) ||
	    !resize(BALLOON_OP_INFLATE, 300, 300) ||
	    !resize(BALLOON_OP_INFLATE, 5000, 699) ||	/* no more than the target */
	    !resize(BALLOON_OP_INFLATE, 1, 0) || !state("inflated", 1000, 1000) ||
	    !mk_host("inflated 1000", 0, 0))
		return 0;
	irqs = mk_irq_count(dev->irq) - irqs;
	if (irqs == 0 || mk_udi_heap_used() < heap + HOLD + 1000 * MK_PAGE)
		return mk_fail("balloon: %lu interrupts, heap %lu -> %lu", irqs, heap,
			       mk_udi_heap_used());
	return mk_pass("balloon inflated to 1000 pages, %lu interrupts", irqs);
}

/* Use all the memory that is left. None of it may be in the balloon. */
static int
exclusive(mk_u32 seed)
{
	static mk_u8 *block[4096];
	const unsigned long size = MK_PAGE - 32;	/* no gap between two */
	unsigned n, i, bad = 0;
	unsigned long k;
	char reply[24];
	mk_u64 gpa = 0;
	char *p;
	int ok;

	for (i = 0; i < HOLD; i++)
		hold[i] = mk_pattern(seed, i);
	for (n = 0; n < 4096 && (block[n] = mk_heap_alloc(size, 32)) != 0; n++)
		;
	for (i = 0; i < n; i++)
		for (k = 0; k < size; k++)
			block[i][k] = (mk_u8)(i + k) | 1;
	/* UDI needs some to run. The largest blocks went first. */
	for (i = 0; i < 64 && n > 0; i++)
		mk_heap_free(block[--n]);

	ok = n >= 500 || mk_fail("balloon: only %u free pages to fill", n);
	ok = ok && mk_host(text("filled %lx", (unsigned long)hold), reply, sizeof reply);
	if (ok) {
		for (p = reply; *p; p++)
			gpa = gpa << 4 | (mk_u64)(*p <= '9' ? *p - '0' : *p - 'a' + 10);
		*(volatile mk_u8 *)gpa = 0x5A;
		ok = mk_host("poked", 0, 0);
		*(volatile mk_u8 *)gpa = 0;
	}
	for (i = 0; i < n; i++) {
		for (k = 0; k < size; k++)
			bad += block[i][k] != ((mk_u8)(i + k) | 1);
		mk_heap_free(block[i]);
	}
	for (i = 0; i < HOLD; i++)
		bad += hold[i] != mk_pattern(seed, i);
	if (!ok)
		return 0;
	if (bad)
		return mk_fail("balloon: %u bytes of memory in use have changed", bad);
	return mk_pass("balloon next to %u pages in use, all intact", n);
}

static int
refusals(void)
{
	static const struct { mk_u32 op; unsigned long at, len; unsigned want; } bad[] = {
		{ UDI_GIO_OP_READ, 0, BALLOON_STATE_SIZE + 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, BALLOON_STATE_SIZE, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, 1UL << 32, 1, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_WRITE, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ UDI_GIO_OP_CUSTOM + 9, 0, 4, UDI_STAT_NOT_SUPPORTED },
		{ BALLOON_OP_INFLATE, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ BALLOON_OP_INFLATE, 0, 8, UDI_STAT_NOT_UNDERSTOOD },
		{ BALLOON_OP_DEFLATE, 0, 3, UDI_STAT_NOT_UNDERSTOOD },
		{ BALLOON_OP_STATS, 0, 0, UDI_STAT_NOT_UNDERSTOOD },
		{ BALLOON_OP_STATS, 0, 15, UDI_STAT_NOT_UNDERSTOOD },
		{ BALLOON_OP_STATS, 0, 33 * BALLOON_STAT_SIZE, UDI_STAT_NOT_UNDERSTOOD },
		{ UDI_GIO_OP_READ, BALLOON_STATE_SIZE, 0, UDI_OK }
	};
	static mk_u8 big[400];
	unsigned k, st;

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		st = mk_gio(0, bad[k].op, bad[k].at, big, bad[k].len, MS);
		if (st != bad[k].want)
			return mk_fail("balloon refusal %u: status %x, not %x", k, st,
				       bad[k].want);
	}
	/* a part of the state */
	st = mk_gio(0, UDI_GIO_OP_READ, 3, big, 3, MS);
	if (st != UDI_OK || big[0] != 0 || big[1] != (300 & 0xFF) || big[2] != 300 >> 8)
		return mk_fail("balloon: bytes 3 to 5 of the state: status %x, %x %x %x", st,
			       big[0], big[1], big[2]);
	return mk_pass("balloon bad requests refused");
}

static int
deflate(void)
{
	unsigned long heap = mk_udi_heap_used();

	/* Where deflating below the target is allowed, 5000 would empty it. */
	if (!new_target(300, 1000) || !resize(BALLOON_OP_INFLATE, 1, 0) ||
	    !resize(BALLOON_OP_DEFLATE, variant_is("modern") ? 700 : 5000, 700) ||
	    !state("deflated", 300, 300) ||
	    !mk_host("deflated 300", 0, 0))
		return 0;
	if (mk_udi_heap_used() + 700 * MK_PAGE > heap)
		return mk_fail("balloon deflated: heap %lu -> %lu", heap, mk_udi_heap_used());
	return mk_pass("balloon deflated to 300 pages, the memory is free again");
}

/* Below the target only if the host has agreed (deflate-on-oom). */
static int
below(void)
{
	if (!variant_is("modern"))
		return resize(BALLOON_OP_DEFLATE, 10, 0) && state("at the target", 300, 300) &&
		       mk_pass("balloon does not shrink below the target");
	return resize(BALLOON_OP_DEFLATE, 10, 10) && state("below", 300, 290) &&
	       mk_host("below 290", 0, 0) && resize(BALLOON_OP_INFLATE, 10, 10) &&
	       state("back", 300, 300) && mk_host("inflated 300", 0, 0) &&
	       mk_pass("balloon shrinks below the target when that is allowed");
}

/* A set of values that drive.py can calculate, and an unknown tag. */
static unsigned
send_stats(unsigned which)
{
	static mk_u8 b[7 * BALLOON_STAT_SIZE];
	unsigned k, tag;

	for (k = 0; k < 7; k++) {
		tag = k < 6 ? 7 - k : 0x7777;
		put(b + k * BALLOON_STAT_SIZE, tag, 2);
		put(b + k * BALLOON_STAT_SIZE + 2, ((mk_u64)tag << 33) + which * 1000 + tag, 8);
	}
	return mk_gio(0, BALLOON_OP_STATS, 0, b, sizeof b, MS);
}

static int
statistics(void)
{
	unsigned st = send_stats(1), again = send_stats(9);

	if (st != UDI_OK || again != UDI_STAT_BUSY)
		return mk_fail("balloon statistics: status %x, then %x", st, again);
	if (!mk_host("statistics 1", 0, 0) || !state("statistics", 300, 300))
		return 0;
	if (flags & BALLOON_F_STATS_WANTED)
		return mk_fail("balloon: the host wants statistics that it has");
	events_seen = mk_gio_events(0, 0);
	if (!mk_host("poll", 0, 0) || !wait_event(BALLOON_EV_STATS) ||
	    !state("poll", 300, 300))
		return 0;
	if (!(flags & BALLOON_F_STATS_WANTED) || (st = send_stats(2)) != UDI_OK)
		return mk_fail("balloon statistics: flags %x, status %x", flags, st);
	return mk_host("statistics 2", 0, 0) && mk_pass("balloon statistics, sent on request");
}

/* Inflate by 10 to 310. Meanwhile BALLOON_QUEUE requests wait, and the next
 * one is turned away. */
static int
queue(void)
{
	static mk_u8 b[BALLOON_QUEUE + 2][BALLOON_STATE_SIZE];
	mk_u64 end = mk_ticks + MS;
	unsigned k, st, want;

	put(b[0], 10, 4);
	for (k = 0; k < BALLOON_QUEUE + 2; k++)
		if (mk_gio_start(0, (int)k, k ? UDI_GIO_OP_READ : BALLOON_OP_INFLATE, 0, b[k],
				 k ? BALLOON_STATE_SIZE : 4) != 0)
			return mk_fail("balloon queue: request %u not sent", k);
	for (k = 0; k < BALLOON_QUEUE + 2; k++) {
		while (!mk_gio_done(0, (int)k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("balloon queue: no answer to request %u", k);
			mk_udi_run(1);
		}
		want = k <= BALLOON_QUEUE ? UDI_OK : UDI_STAT_BUSY;
		if (st != want)
			return mk_fail("balloon queue: request %u: status %x, not %x", k, st,
				       want);
		if (st == UDI_OK && le32(b[k] + (k ? BALLOON_STATE_ACTUAL : 0)) != (k ? 310 : 10))
			return mk_fail("balloon queue: request %u was not done in order", k);
	}
	return 1;
}

/* With INTx off in the PCI command register the timer has to notice, and a
 * new target shows when the state is read. */
static int
no_interrupt(void)
{
	mk_u32 cmd = mk_pci_read(dev->bdf, 4, 2);
	mk_u64 start, irqs, took;
	unsigned seen;
	int ok;

	if (!new_target(310, 300))
		return 0;
	mk_pci_write(dev->bdf, 4, 2, cmd | NO_INTX);
	start = mk_ticks;
	irqs = mk_irq_count(dev->irq);
	ok = queue();
	took = mk_ticks - start;
	seen = mk_gio_events(0, 0);
	ok = ok && mk_host("inflated 310", 0, 0) && mk_host("target 300 unseen", 0, 0);
	mk_udi_run(20);
	if (ok && mk_gio_events(0, 0) != seen)
		ok = mk_fail("balloon: an event without an interrupt");
	ok = ok && state("without INTx", 300, 310);
	irqs = mk_irq_count(dev->irq) - irqs;
	mk_pci_write(dev->bdf, 4, 2, cmd);	/* the pending one arrives now */
	if (!ok)
		return 0;
	if (irqs != 0 || took < 1000 * BALLOON_TIMEOUT - 100)
		return mk_fail("balloon without INTx: %lu interrupts, %lu ms", irqs, took);
	start = mk_ticks;
	if (!resize(BALLOON_OP_DEFLATE, 10, 10) || !mk_host("deflated 300", 0, 0))
		return 0;
	if (mk_ticks - start > 1000)
		return mk_fail("balloon needed %lu ms with interrupts back on", mk_ticks - start);
	return mk_pass("balloon works without interrupts, %d requests queued", BALLOON_QUEUE);
}

/* QEMU's register layout in BAR 4 */
#define BAR_QSELECT	0x16
#define BAR_QNOTIFY_OFF	0x1E
#define BAR_QDRIVER	0x28
#define BAR_QDEVICE	0x30
#define BAR_NOTIFY	0x3000		/* 4 bytes for each queue */
#define ENTRIES		4		/* in each of the driver's queues */

static volatile mk_u16 *used;		/* the used ring of the inflate queue */
static volatile mk_u16 *doorbell;

/* Make the driver believe that the device will look at the inflate queue by
 * itself (VIRTIO 1.2 section 2.7.10). It does not, so the next request stays
 * where it is until somebody rings the doorbell. */
static void
no_doorbell(void)
{
	mk_u8 *bar = mk_mmio_map(dev->bar[4].base, dev->bar[4].size);
	volatile mk_u16 *avail;

	*(volatile mk_u16 *)(bar + BAR_QSELECT) = 0;
	avail = (volatile mk_u16 *)(mk_u64)*(volatile mk_u32 *)(bar + BAR_QDRIVER);
	used = (volatile mk_u16 *)(mk_u64)*(volatile mk_u32 *)(bar + BAR_QDEVICE);
	doorbell = (volatile mk_u16 *)(bar + BAR_NOTIFY +
				       4 * *(volatile mk_u16 *)(bar + BAR_QNOTIFY_OFF));
	used[2 + 4 * ENTRIES] = (mk_u16)(avail[1] + 0x4000);	/* avail_event */
}

static mk_u16 used_before;
static int used_moved(void) { return used[1] != used_before; }

/* The device answers after the driver has given up on it. The pages are in
 * the balloon then, and the driver works again. */
static int
late(void)
{
	mk_u8 b[BALLOON_STATE_SIZE];
	unsigned st[2];

	if (!new_target(310, 300))
		return 0;
	no_doorbell();
	used_before = used[1];
	put(b, 10, 4);
	st[0] = mk_gio(0, BALLOON_OP_INFLATE, 0, b, 4, MS);
	st[1] = mk_gio(0, UDI_GIO_OP_READ, 0, b, sizeof b, MS);
	if (st[0] != UDI_STAT_TIMEOUT || st[1] != UDI_STAT_HW_PROBLEM || used_moved())
		return mk_fail("balloon without an answer: status %x, then %x", st[0], st[1]);
	*doorbell = 0;
	if (!mk_wait(used_moved, MS))
		return mk_fail("balloon: QEMU ignores the doorbell");
	mk_udi_run(500);		/* the interrupt alone has to do it */
	return mk_host("inflated 310", 0, 0) && state("after a late answer", 310, 310) &&
	       new_target(300, 310) && resize(BALLOON_OP_DEFLATE, 10, 10) &&
	       mk_host("deflated 300", 0, 0) &&
	       mk_pass("balloon recovers when an answer is late");
}

/* The device returns a descriptor that it does not have. */
static int
rogue(void)
{
	static mk_u8 b[2][4];
	unsigned st, k;

	if (!new_target(100, 0) || !resize(BALLOON_OP_INFLATE, 50, 50) ||
	    !mk_host("inflated 50", 0, 0))
		return 0;
	no_doorbell();
	for (k = 0; k < 2; k++) {
		put(b[k], 10, 4);
		if (mk_gio_start(0, (int)k, BALLOON_OP_INFLATE, 0, b[k], 4) != 0)
			return mk_fail("balloon: request %u not sent", k);
	}
	mk_udi_run(200);
	k = 2 + 4 * (used[1] % ENTRIES);
	used[k] = 0xFFFF;			/* id and length, 32 bits each */
	used[k + 1] = used[k + 2] = used[k + 3] = 0;
	used[1]++;
	mk_udi_run(1000 * BALLOON_TIMEOUT + 500);
	for (k = 0; k < 2; k++)
		if (!mk_gio_done(0, (int)k, &st, 0) || st != UDI_STAT_HW_PROBLEM)
			return mk_fail("balloon, bad descriptor: request %u: status %x", k, st);
	st = mk_gio(0, UDI_GIO_OP_READ, 0, b[0], 4, MS);
	if (st != UDI_STAT_HW_PROBLEM)
		return mk_fail("balloon: read after a bad descriptor: status %x", st);
	return mk_pass("balloon gives up on a device that returns a bad descriptor");
}

/* A device that may not use DMA never answers. */
static int
dead(void)
{
	static mk_u8 b[3][4];
	unsigned st[3], want[3], k;
	int waits = variant_is("modern");

	if (!new_target(400, 300))
		return 0;
	mk_pci_write(dev->bdf, 4, 2, mk_pci_read(dev->bdf, 4, 2) & ~MASTER);
	for (k = 0; k < 3; k++) {
		put(b[k], 100, 4);
		if (mk_gio_start(0, (int)k, BALLOON_OP_INFLATE, 0, b[k], 4) != 0)
			return mk_fail("balloon: request %u not sent", k);
		want[k] = waits ? UDI_STAT_TERMINATED :
			  k == 0 ? UDI_STAT_TIMEOUT : UDI_STAT_HW_PROBLEM;
	}
	/* Either unbind with the first in the device, or let it time out. */
	mk_udi_run(waits ? 200 : 1000 * BALLOON_TIMEOUT + 500);
	if (waits && !mk_unbind(DRIVER, MS))
		return mk_fail("balloon unbind did not finish");
	for (k = 0; k < 3; k++)
		if (!mk_gio_done(0, (int)k, &st[k], 0) || st[k] != want[k])
			return mk_fail("balloon, dead device: request %u: status %x, not %x", k,
				       st[k], want[k]);
	if (!waits) {
		st[0] = mk_gio(0, UDI_GIO_OP_READ, 0, b[0], 4, MS);
		if (st[0] != UDI_STAT_HW_PROBLEM)
			return mk_fail("balloon: read from a dead device: status %x", st[0]);
	}
	return 1;
}

static int
unbind(void)
{
	int kill = variant_is("modern") || variant_is("transitional");

	if (kill && !dead())
		return 0;
	if (mk_bound(DRIVER) && !mk_unbind(DRIVER, MS))
		return mk_fail("balloon unbind did not finish");
	mk_heap_free(hold);			/* or 0 */
	if (!mk_host("unbound", 0, 0))
		return 0;
	if (mk_bound(DRIVER) || mk_bound("giomap") || mk_udi_heap_used() > heap_before)
		return mk_fail("balloon unbind: %d bound, heap %lu -> %lu", mk_bound(DRIVER),
			       heap_before, mk_udi_heap_used());
	return mk_pass("balloon unbound%s, all memory is back",
		       kill ? " from a dead device" : "");
}

/* ---- the variant rebind ------------------------------------------------ */

/* Load the driver again, as mk_udi_start() does. The status of the bind. */
static unsigned
load(void)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T props;

	while (udi_strcmp(m->name, DRIVER) != 0)
		m++;
	props.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	return _udi_MA_install_driver(_udi_MA_driver_load(m->name, (udi_init_t *)m->info, props));
}

/* The memory of an ivshmem device takes the place of the registers. It can
 * look like a device that the driver must not bind to. */
static int
refused(void)
{
	static const struct { mk_u32 features, queues, size_notify; unsigned want; } odd[] = {
		{ 0, 0, 0, UDI_STAT_NOT_SUPPORTED },		/* no VERSION_1 */
		{ 0xFFFFFFFF, 2U << 16, 4, UDI_STAT_NOT_SUPPORTED },	/* no statsq */
		{ 0xFFFFFFFF, 3U << 16, 0, UDI_STAT_NOT_SUPPORTED },	/* no entries */
		{ 0xFFFFFFFF, 3U << 16, 128, UDI_STAT_NOT_UNDERSTOOD }	/* notify outside */
	};
	const mk_pci_dev_t *ram = mk_pci_by_id(0x1af4, 0x1110, 0);
	mk_pci_dev_t *d = (mk_pci_dev_t *)dev;	/* the kernel's table */
	mk_u64 base = d->bar[4].base;
	unsigned long heap, grown[4];
	volatile mk_u32 *reg;
	unsigned round, k, st;

	if (!ram || !ram->bar[2].size || !base)
		return mk_fail("balloon: no ivshmem device, or no BAR 4");
	mk_pci_write(ram->bdf, 4, 2, mk_pci_read(ram->bdf, 4, 2) | 2);
	reg = mk_mmio_map(ram->bar[2].base, ram->bar[2].size);
	for (round = 0; round < 2; round++)
		for (k = 0; k < 4; k++) {
			reg[1] = odd[k].features;	/* device_feature */
			reg[4] = odd[k].queues;		/* num_queues */
			reg[6] = odd[k].size_notify;	/* queue_size */
			reg[7] = 0xFFFFU << 16;		/* queue_notify_off */
			heap = mk_udi_heap_used();
			d->bar[4].base = ram->bar[2].base;
			st = load();
			d->bar[4].base = base;
			mk_udi_run(10);
			grown[k] = mk_udi_heap_used() - heap;
			if (st != odd[k].want || mk_bound(DRIVER) || mk_gio_units())
				return mk_fail("balloon: odd device %u: status %x, %d bound", k,
					       st, mk_bound(DRIVER));
			if ((reg[5] & 0xFF) != 0)	/* device_status */
				return mk_fail("balloon: odd device %u left in state %x", k,
					       reg[5] & 0xFF);
			/* env/common may lose the region of a driver that fails to
			 * bind. The first device fails before the driver has any
			 * DMA pages, the last one after that. */
			if (grown[k] >= grown[0] + MK_PAGE)
				return mk_fail("balloon: odd devices: heap grows by %lu and %lu",
					       grown[0], grown[k]);
		}
	return mk_pass("balloon: 4 odd devices refused, twice");
}

static int unit_here(void) { return mk_gio_units() == 1; }

static int
rebind(void)
{
	unsigned long heap[2], empty = 0;
	int k;

	_udi_MA_destroy_driver_by_name(DRIVER);
	if (mk_gio_units() || !mk_host("unloaded", 0, 0) || !refused())
		return 0;
	for (k = 0; k < 2; k++) {
		if (k)
			_udi_MA_destroy_driver_by_name(DRIVER);
		empty = mk_udi_heap_used();
		if (load() != UDI_OK || !mk_wait(unit_here, MS) || !state("bound again", 0, 0))
			return mk_fail("balloon: not bound again");
		heap[k] = mk_udi_heap_used();
	}
	if (heap[0] != heap[1])
		return mk_fail("balloon bound again: heap %lu -> %lu", heap[0], heap[1]);
	mk_pass("balloon bound again, twice");
	if (!new_target(100, 0) || !resize(BALLOON_OP_INFLATE, 100, 100) ||
	    !mk_host("inflated 100", 0, 0))
		return 0;
	_udi_MA_destroy_driver_by_name(DRIVER);
	if (mk_udi_heap_used() != empty)	/* not even one page is lost */
		return mk_fail("balloon with 100 pages unbound: heap %lu -> %lu", empty,
			       mk_udi_heap_used());
	return unbind();
}

static void
test(void)
{
	mk_udi_report();
	heap_before = mk_udi_heap_used();
	dev = mk_pci_by_id(0x1af4, 0x1002, 0);
	if (!dev)
		dev = mk_pci_by_id(0x1af4, 0x1045, 0);
	if (!dev) {
		mk_fail("balloon: no device");
		return;
	}
	if (variant_is("rebind")) {
		(void)(bound() && rebind());
		return;
	}
	if (variant_is("rogue")) {
		(void)(bound() && rogue() && unbind());
		return;
	}
	(void)(bound() && inflate() && exclusive(1) && deflate() && exclusive(2) &&
	       refusals() && below() && statistics() && no_interrupt() && late() && unbind());
}

MK_GROUP = { .name = "virtio-balloon", .test = test };
