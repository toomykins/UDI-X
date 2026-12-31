/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* QEMU's virtio IOMMU through udi_vioiommu and the shared GIO client. Two edu
 * devices are the endpoints. The test starts their DMA itself, and drive.py
 * looks at the memory and at QEMU's trace from outside. The group
 * vioiommu-mmio builds this file with IOMMU_MMIO, for the device in a
 * virtio-MMIO slot. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "group.h"
#include "mk_udi.h"
#include "mk_gio.h"
#include "viommu_gio.h"

#define MS	10000UL
#define PAGE	4096U
#define RW	(VIOMMU_MAP_READ | VIOMMU_MAP_WRITE)

/* Above 4 GiB, so that the upper halves of the addresses matter. */
#define IOVA	0x123456789000UL
#define EDU_MEM	0x40000UL
#define HIGH	0x9876543000UL		/* a physical address without RAM */

static mk_u8 ram[6][PAGE] __attribute__((aligned(4096)));
#ifndef IOMMU_MMIO
static const mk_pci_dev_t *iommu;
#endif
static const mk_pci_dev_t *edu[2];
static int irq_line;				/* the IOMMU's interrupt */

#define PA(i)	((mk_u64)(mk_uptr)ram[i])

static void
print(char *line, unsigned long size, const char *format, ...)
{
	__builtin_va_list ap;

	__builtin_va_start(ap, format);
	(void)mk_vsnprintf(line, size, format, ap);
	__builtin_va_end(ap);
}

static int
same(const char *a, const char *b)
{
	for (; *a && *a == *b; a++, b++)
		;
	return *a == *b;
}

/* ---- requests ------------------------------------------------------------------- */

static void
put(mk_u8 *p, mk_u64 v, int bytes)
{
	for (; bytes > 0; bytes--, v >>= 8)
		*p++ = (mk_u8)v;
}

static mk_u64
get(const mk_u8 *p, int bytes)
{
	mk_u64 v = 0;

	while (bytes-- > 0)
		v = v << 8 | p[bytes];
	return v;
}

static unsigned
attach(mk_u32 domain, mk_u32 endpoint, mk_u32 flags)
{
	mk_u8 a[VIOMMU_ATTACH_SIZE];

	put(a, domain, 4);
	put(a + 4, endpoint, 4);
	put(a + 8, flags, 4);
	return mk_gio(0, VIOMMU_OP_ATTACH, 0, a, sizeof a, MS);
}

static unsigned
detach(mk_u32 domain, mk_u32 endpoint)
{
	mk_u8 a[VIOMMU_DETACH_SIZE];

	put(a, domain, 4);
	put(a + 4, endpoint, 4);
	return mk_gio(0, VIOMMU_OP_DETACH, 0, a, sizeof a, MS);
}

static void
map_args(mk_u8 *a, mk_u32 domain, mk_u32 flags, mk_u64 start, mk_u64 size, mk_u64 phys)
{
	put(a, domain, 4);
	put(a + 4, flags, 4);
	put(a + 8, start, 8);
	put(a + 16, start + size - 1, 8);
	put(a + 24, phys, 8);
}

static unsigned
map(mk_u32 domain, mk_u32 flags, mk_u64 start, mk_u64 size, mk_u64 phys)
{
	mk_u8 a[VIOMMU_MAP_SIZE];

	map_args(a, domain, flags, start, size, phys);
	return mk_gio(0, VIOMMU_OP_MAP, 0, a, sizeof a, MS);
}

static unsigned
unmap(mk_u32 domain, mk_u64 start, mk_u64 size)
{
	mk_u8 a[VIOMMU_MAP_SIZE];

	map_args(a, domain, 0, start, size, 0);
	return mk_gio(0, VIOMMU_OP_UNMAP, 0, a, VIOMMU_UNMAP_SIZE, MS);
}

static unsigned
bypass(mk_u32 on)
{
	mk_u8 a[4];

	put(a, on, 4);
	return mk_gio(0, VIOMMU_OP_BYPASS, 0, a, 4, MS);
}

typedef struct {
	mk_u32 reason, flags, endpoint, lost;
	mk_u64 address;
} fault_t;

static fault_t
fault(void)
{
	fault_t f = { 0x5A5A, 0, 0, 0, 0 };
	mk_u8 a[VIOMMU_FAULT_SIZE];

	if (mk_gio(0, VIOMMU_OP_FAULT, 0, a, sizeof a, MS) == UDI_OK) {
		f.reason = (mk_u32)get(a, 4);
		f.flags = (mk_u32)get(a + 4, 4);
		f.endpoint = (mk_u32)get(a + 8, 4);
		f.lost = (mk_u32)get(a + 12, 4);
		f.address = get(a + 16, 8);
	}
	return f;
}

/* No fault is waiting. */
static int
quiet(const char *where)
{
	fault_t f = fault();

	return f.reason == (mk_u32)VIOMMU_FAULT_NONE ||
	       mk_fail("iommu %s: fault %x flags %x of %x at %lx", where, f.reason, f.flags,
		       f.endpoint, f.address);
}

/* Exactly this one is, and QEMU agrees. */
static int
faulted(const char *where, mk_u32 reason, mk_u32 flags, mk_u32 endpoint, mk_u64 address)
{
	fault_t f = fault();
	char line[80];

	if (f.reason != reason || f.flags != (flags | VIOMMU_FAULT_ADDRESS) ||
	    f.endpoint != endpoint || f.address != address || f.lost != 0)
		return mk_fail("iommu %s: fault %x flags %x of %x at %lx, %u lost", where,
			       f.reason, f.flags, f.endpoint, f.address, f.lost);
	print(line, sizeof line, "fault %x %x %x %lx", reason, f.flags, endpoint, address);
	return quiet(where) && mk_host(line, 0, 0);
}

/* ---- the endpoints ------------------------------------------------------------------ */

static volatile mk_u8 *
regs(int e)
{
	return mk_mmio_map(edu[e]->bar[0].base, 0x1000);
}

static int
dma_ended(void)
{
	return !((*(volatile mk_u32 *)(regs(0) + 0x98) | *(volatile mk_u32 *)(regs(1) + 0x98)) & 1);
}

/* A transfer between the device's buffer and this address on the bus. The
 * 4 bytes of an access that is to fail go to the end of the buffer, as a
 * failed read spoils it. */
static int
dma(int e, int to_ram, mk_u64 address, unsigned len)
{
	volatile mk_u8 *r = regs(e);
	mk_u64 inside = len == 4 ? EDU_MEM + PAGE - 4 : EDU_MEM;

	*(volatile mk_u64 *)(r + 0x80) = to_ram ? inside : address;
	*(volatile mk_u64 *)(r + 0x88) = to_ram ? address : inside;
	*(volatile mk_u64 *)(r + 0x90) = len;
	*(volatile mk_u32 *)(r + 0x98) = to_ram ? 3 : 1;
	return mk_wait(dma_ended, MS) || mk_fail("iommu: edu %d does not finish", e);
}

static void
fill(mk_u8 *p, mk_u32 seed, unsigned len)
{
	unsigned i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, i);
}

static void
clear(void)
{
	memset(ram, 0xEE, sizeof ram);
}

/* Page i holds a stream from offset at on, and 0xEE elsewhere. */
static int
holds(const char *where, int i, mk_u32 seed, unsigned skip, unsigned at, unsigned len)
{
	unsigned k;
	mk_u8 want;

	for (k = 0; k < PAGE; k++) {
		want = k >= at && k < at + len ? mk_pattern(seed, skip + k - at) : 0xEE;
		if (ram[i][k] != want)
			return mk_fail("iommu %s: page %d, byte %u is %02x, not %02x",
				       where, i, k, ram[i][k], want);
	}
	return 1;
}

static int
untouched(const char *where)
{
	int i;

	for (i = 0; i < 6; i++)
		if (!holds(where, i, 0, 0, 0, 0))
			return 0;
	return 1;
}

/* Load the device's buffer from a physical address. Needs bypass. */
static int
load(int e, mk_u32 seed)
{
	fill(ram[5], seed, PAGE);
	return dma(e, 0, PA(5), PAGE);
}

/* ---- the checks, in order -------------------------------------------------------------- */

static int
geometry(int open)
{
	mk_u8 g[VIOMMU_GEOMETRY_SIZE];
	unsigned st = mk_gio(0, VIOMMU_OP_GEOMETRY, 0, g, sizeof g, MS);

	if (st != UDI_OK || get(g, 8) != ~0xFFFUL || get(g + 8, 8) != 0 || get(g + 16, 8) != ~0UL ||
	    get(g + 24, 4) != 0 || get(g + 28, 4) != 0xFFFFFFFF || get(g + 32, 4) != 0xF ||
	    get(g + 36, 4) != (mk_u64)open)
		return mk_fail("iommu geometry: status %x, pages %lx, features %lx, bypass %lx", st,
			       get(g, 8), get(g + 32, 4), get(g + 36, 4));
	return mk_pass("iommu geometry: 4 KiB pages, 64-bit addresses, bypass %s",
		       open ? "on" : "off");
}

static int
probe(void)
{
	mk_u8 a[VIOMMU_PROBE_SIZE(2)], none[VIOMMU_PROBE_SIZE(0)];
#ifdef IOMMU_MMIO
	/* nobody gave the bare device a reserved range */
	const mk_u64 start = 0, end = 0, kind = 0, ranges = 0;
#elif defined __aarch64__
	const mk_u64 start = 0x08020000, end = 0x08020FFF, kind = VIOMMU_RANGE_MSI, ranges = 1;
#else
	const mk_u64 start = 0xFEE00000, end = 0xFEEFFFFF, kind = VIOMMU_RANGE_MSI, ranges = 1;
#endif
	unsigned st;

	memset(a, 0xFF, sizeof a);
	put(a, edu[0]->bdf, 4);
	st = mk_gio(0, VIOMMU_OP_PROBE, 0, a, sizeof a, MS);
	if (st != UDI_OK || get(a, 8) != ranges || get(a + 8, 8) != kind ||
	    get(a + 16, 8) != start || get(a + 24, 8) != end || get(a + 32, 8) != 0 ||
	    get(a + 40, 8) != 0 || get(a + 48, 8) != 0)
		return mk_fail("iommu probe: status %x, %lx ranges, kind %lx, %lx-%lx", st,
			       get(a, 8), get(a + 8, 8), get(a + 16, 8), get(a + 24, 8));
	put(none, edu[0]->bdf, 4);
	st = mk_gio(0, VIOMMU_OP_PROBE, 0, none, sizeof none, MS);
	if (st != UDI_OK || get(none, 8) != ranges)
		return mk_fail("iommu probe without room: status %x, %lx ranges", st, get(none, 8));
	put(none, 0xFFF8, 4);
	st = mk_gio(0, VIOMMU_OP_PROBE, 0, none, sizeof none, MS);
	if (st != VIOMMU_STAT(VIOMMU_S_NOENT))
		return mk_fail("iommu probe of a missing endpoint: status %x", st);
	return ranges ? mk_pass("iommu probe: the MSI doorbell at %lx is reserved", start) :
	       mk_pass("iommu probe: nothing is reserved");
}

/* Pages 0 to 3 in another order at IOVA. Reads and writes cross from one page
 * to another that is not next to it. */
static int
translation(void)
{
	static const mk_u8 place[4] = { 2, 0, 3, 1 };
	mk_u64 irqs = mk_irq_count(irq_line);
	unsigned st = attach(7, edu[0]->bdf, 0);
	char line[100];
	int i;

	for (i = 0; i < 4 && st == UDI_OK; i++) {
		mk_u32 flags = i < 2 ? VIOMMU_MAP_READ : VIOMMU_MAP_WRITE;
		mk_u64 at = IOVA + (mk_u64)i * PAGE;

		st = map(7, flags, at, PAGE, PA(place[i]));
		print(line, sizeof line, "mapped 7 %lx %lx %lx %x", at, at + PAGE - 1,
			       PA(place[i]), flags);
		if (st == UDI_OK && !mk_host(line, 0, 0))
			return 0;
	}
	if (st != UDI_OK)
		return mk_fail("iommu translation: request %d, status %x", i, st);
	clear();
	for (i = 0; i < (int)PAGE; i++)
		ram[place[(i + 0x800) / PAGE]][(i + 0x800) % PAGE] = mk_pattern(21, i);
	if (!dma(0, 0, IOVA + 0x800, PAGE))
		return 0;
	clear();
	if (!dma(0, 1, IOVA + 2 * PAGE + 0x400, PAGE) ||
	    !holds("translation", 0, 0, 0, 0, 0) || !holds("translation", 2, 0, 0, 0, 0) ||
	    !holds("translation", 3, 21, 0, 0x400, PAGE - 0x400) ||
	    !holds("translation", 1, 21, PAGE - 0x400, 0, 0x400) || !quiet("translation"))
		return 0;
	print(line, sizeof line, "memory %x %x %lx %lx", 21, 0x400, PA(3), PA(1));
	if (!mk_host(line, 0, 0))
		return 0;
	irqs = mk_irq_count(irq_line) - irqs;
	if (irqs < 5)
		return mk_fail("iommu: %lu interrupts for 5 requests", irqs);
	return mk_pass("iommu translation of 4 scattered pages, %lu interrupts", irqs);
}

/* After translation(): the first two pages are read-only, the others
 * write-only. */
static int
protection(void)
{
	unsigned events = mk_gio_events(0, 0), code = 0;
	mk_u64 irqs = mk_irq_count(irq_line);
	mk_u32 e = edu[0]->bdf;

	clear();
	if (!dma(0, 1, IOVA + 0x10, 4) ||
	    !faulted("write to a read-only page", VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_WRITE, e,
		     IOVA + 0x10) ||
	    !dma(0, 0, IOVA + 2 * PAGE + 0x20, 4) ||
	    !faulted("read of a write-only page", VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_READ, e,
		     IOVA + 2 * PAGE + 0x20) ||
	    !dma(0, 1, IOVA + 4 * PAGE, 4) ||
	    !faulted("write next to the mappings", VIOMMU_FAULT_MAPPING, 0, e, IOVA + 4 * PAGE) ||
	    /* The physical address of a mapped page is no address here. */
	    !dma(0, 1, PA(3), 4) ||
	    !faulted("write to a physical address", VIOMMU_FAULT_MAPPING, 0, e, PA(3)) ||
	    !untouched("protection"))
		return 0;
	events = mk_gio_events(0, &code) - events;
	irqs = mk_irq_count(irq_line) - irqs;
	if (events != 4 || code != VIOMMU_EVENT_FAULT || irqs < 4)
		return mk_fail("iommu: %u events, code %u, %lu interrupts for 4 faults", events,
			       code, irqs);
	return mk_pass("iommu protection: 4 wrong accesses stopped, each with an event");
}

/* The same address means another page to another endpoint. */
static int
domains(void)
{
	unsigned st;

	if (!load(1, 31))			/* it has no domain yet */
		return 0;
	if ((st = attach(8, edu[1]->bdf, 0)) != UDI_OK ||
	    (st = map(8, RW, IOVA + 2 * PAGE, PAGE, PA(4))) != UDI_OK)
		return mk_fail("iommu domains: status %x", st);
	clear();
	if (!dma(1, 1, IOVA + 2 * PAGE, 256) || !holds("domains", 4, 31, 0, 0, 256) ||
	    !holds("domains", 3, 0, 0, 0, 0) ||
	    !dma(0, 1, IOVA + 2 * PAGE, 128) || !holds("domains", 3, 21, 0, 0, 128) ||
	    !holds("domains", 4, 31, 0, 0, 256) || !quiet("domains"))
		return 0;
	/* Both in one domain: they share its mappings. */
	if ((st = attach(7, edu[1]->bdf, 0)) != UDI_OK)
		return mk_fail("iommu domains: status %x for the move", st);
	clear();
	if (!dma(1, 1, IOVA + 2 * PAGE, 256) || !holds("domains", 3, 31, 0, 0, 256) ||
	    !holds("domains", 4, 0, 0, 0, 0) || !quiet("domains"))
		return 0;
	/* Domain 8 lost its last endpoint, and is gone. */
	st = map(8, RW, IOVA, PAGE, PA(4));
	if (st != VIOMMU_STAT(VIOMMU_S_NOENT) || (st = detach(7, edu[1]->bdf)) != UDI_OK)
		return mk_fail("iommu domains: status %x at the end", st);
	return mk_pass("iommu domains: two endpoints, apart and together");
}

static int
unmapping(void)
{
	char line[100];
	unsigned st;

	/* pages 2 and 3, and unmapped ones behind them */
	if ((st = unmap(7, IOVA + 2 * PAGE, 16 * PAGE)) != UDI_OK)
		return mk_fail("iommu unmap: status %x", st);
	clear();
	if (!dma(0, 1, IOVA + 3 * PAGE + 8, 4) ||
	    !faulted("access after unmap", VIOMMU_FAULT_MAPPING, 0, edu[0]->bdf,
		     IOVA + 3 * PAGE + 8) || !untouched("unmap"))
		return 0;
	/* page 0 is still there: read it and bring it back elsewhere */
	fill(ram[2], 41, PAGE);
	if ((st = map(7, VIOMMU_MAP_WRITE, IOVA + 9 * PAGE, 2 * PAGE, PA(3))) != UDI_OK)
		return mk_fail("iommu map after unmap: status %x", st);
	if (!dma(0, 0, IOVA, PAGE) || !dma(0, 1, IOVA + 10 * PAGE, PAGE) ||
	    !holds("unmap", 4, 41, 0, 0, PAGE) || !quiet("unmap"))
		return 0;
	/* No RAM is above 4 GiB here, so look at QEMU's record for the upper
	 * half of a physical address. */
	if ((st = map(7, RW, IOVA + 0x30000, PAGE, HIGH)) != UDI_OK)
		return mk_fail("iommu map above 4 GiB: status %x", st);
	print(line, sizeof line, "mapped 7 %lx %lx %lx %x", IOVA + 0x30000,
	      IOVA + 0x30000 + PAGE - 1, HIGH, RW);
	if (!mk_host(line, 0, 0) || (st = unmap(7, IOVA + 0x30000, PAGE)) != UDI_OK)
		return mk_fail("iommu map above 4 GiB: status %x", st);
	return mk_pass("iommu unmap stops access to two pages, and to no others");
}

/* What the device refuses. */
static int
device_errors(void)
{
	struct { const char *what; unsigned st, want; } r[] = {
		{ "map in a missing domain", map(99, RW, IOVA, PAGE, PA(0)), VIOMMU_S_NOENT },
		{ "map over a mapping", map(7, RW, IOVA, 2 * PAGE, PA(0)), VIOMMU_S_INVAL },
		{ "unmap of half a mapping", unmap(7, IOVA + 9 * PAGE, PAGE), VIOMMU_S_RANGE },
		{ "unmap in a missing domain", unmap(99, IOVA, PAGE), VIOMMU_S_NOENT },
		{ "attach of a missing endpoint", attach(7, 0xC0, 0), VIOMMU_S_NOENT },
		{ "detach from another domain", detach(99, edu[0]->bdf), VIOMMU_S_INVAL },
		{ "bypass for a mapped domain", attach(7, edu[1]->bdf, VIOMMU_ATTACH_BYPASS),
		  VIOMMU_S_INVAL }
	};
	unsigned k;

	for (k = 0; k < sizeof r / sizeof r[0]; k++)
		if (r[k].st != VIOMMU_STAT(r[k].want))
			return mk_fail("iommu %s: status %x, not %x", r[k].what, r[k].st,
				       VIOMMU_STAT(r[k].want));
	return mk_pass("iommu: %u requests refused by the device", k);
}

/* What the driver refuses. The device must not see any of it. */
static int
driver_refusals(void)
{
	static mk_u8 big[VIOMMU_PROBE_SIZE(VIOMMU_MAX_RANGES + 1)];
	char before[16], after[16];
	unsigned k;

	if (!mk_host("requests", before, sizeof before))
		return 0;
	{
		struct { unsigned st, want; } r[] = {
			{ map(7, RW, IOVA + 0x20000 + 1, PAGE, PA(0)), UDI_STAT_NOT_UNDERSTOOD },
			{ map(7, RW, IOVA + 0x20000, PAGE - 1, PA(0)), UDI_STAT_NOT_UNDERSTOOD },
			{ map(7, RW, IOVA + 0x20000, PAGE, PA(0) + 8), UDI_STAT_NOT_UNDERSTOOD },
			{ map(7, RW, IOVA + 0x20000, 0, PA(0)), UDI_STAT_NOT_UNDERSTOOD },
			{ map(7, RW, IOVA + 0x20000, 2 * PAGE, ~0xFFFUL), UDI_STAT_NOT_UNDERSTOOD },
			{ map(7, 8, IOVA + 0x20000, PAGE, PA(0)), UDI_STAT_NOT_SUPPORTED },
			{ unmap(7, IOVA + 4, PAGE), UDI_STAT_NOT_UNDERSTOOD },
			{ unmap(7, IOVA + 2 * PAGE, 0UL - PAGE), UDI_STAT_NOT_UNDERSTOOD },
			{ attach(7, edu[0]->bdf, 2), UDI_STAT_NOT_SUPPORTED },
			{ bypass(2), UDI_STAT_NOT_UNDERSTOOD },
			{ mk_gio(0, VIOMMU_OP_ATTACH, 0, big, 8, MS), UDI_STAT_NOT_UNDERSTOOD },
			{ mk_gio(0, VIOMMU_OP_MAP, 0, 0, 0, MS), UDI_STAT_NOT_UNDERSTOOD },
			{ mk_gio(0, VIOMMU_OP_FAULT, 0, big, 25, MS), UDI_STAT_NOT_UNDERSTOOD },
			{ mk_gio(0, VIOMMU_OP_PROBE, 0, big, 4, MS), UDI_STAT_NOT_UNDERSTOOD },
			{ mk_gio(0, VIOMMU_OP_PROBE, 0, big, 9, MS), UDI_STAT_NOT_UNDERSTOOD },
			{ mk_gio(0, VIOMMU_OP_PROBE, 0, big, sizeof big, MS), UDI_STAT_NOT_UNDERSTOOD },
			{ mk_gio(0, UDI_GIO_OP_READ, 0, big, 8, MS), UDI_STAT_NOT_SUPPORTED },
			{ mk_gio(0, UDI_GIO_OP_CUSTOM + 9, 0, 0, 0, MS), UDI_STAT_NOT_SUPPORTED }
		};

		for (k = 0; k < sizeof r / sizeof r[0]; k++)
			if (r[k].st != r[k].want)
				return mk_fail("iommu refusal %u: status %x, not %x", k, r[k].st,
					       r[k].want);
	}
	if (!mk_host("requests", after, sizeof after))
		return 0;
	if (before[0] == 0 || !same(before, after))
		return mk_fail("iommu refusals: QEMU has %s requests, then %s", before, after);
	return mk_pass("iommu: %u bad requests refused by the driver", k);
}

/* Without a domain the bypass setting decides. */
static int
bypassing(void)
{
	mk_u32 e = edu[0]->bdf;
	unsigned st;

	if ((st = detach(7, e)) != UDI_OK)
		return mk_fail("iommu detach: status %x", st);
	clear();
	if (!load(0, 51) || !dma(0, 1, PA(0), PAGE) || !holds("bypass", 0, 51, 0, 0, PAGE) ||
	    !quiet("bypass"))
		return 0;
	if ((st = bypass(0)) != UDI_OK)
		return mk_fail("iommu bypass off: status %x", st);
	clear();
	if (!dma(0, 1, PA(0), 4) || !untouched("bypass off") ||
	    !faulted("access without a domain", VIOMMU_FAULT_DOMAIN, 0, e, PA(0)))
		return 0;
	/* A domain of its own kind. The other endpoint stays locked out. */
	if ((st = attach(5, e, VIOMMU_ATTACH_BYPASS)) != UDI_OK)
		return mk_fail("iommu bypass domain: status %x", st);
	if (!dma(0, 1, PA(1), PAGE) || !holds("bypass domain", 1, 51, 0, 0, PAGE) ||
	    !quiet("bypass domain") || !dma(1, 1, PA(2), 4) ||
	    !holds("bypass domain", 2, 0, 0, 0, 0) ||
	    !faulted("the other endpoint", VIOMMU_FAULT_DOMAIN, 0, edu[1]->bdf, PA(2)))
		return 0;
	if ((st = map(5, RW, IOVA, PAGE, PA(0))) != VIOMMU_STAT(VIOMMU_S_INVAL) ||
	    (st = detach(5, e)) != UDI_OK || (st = bypass(1)) != UDI_OK)
		return mk_fail("iommu bypass domain: status %x at the end", st);
	clear();
	if (!dma(1, 1, PA(2), 16) || !holds("bypass on", 2, 31, 0, 0, 16) || !quiet("bypass on"))
		return 0;
	return mk_pass("iommu bypass: off, on and for one domain");
}

/* A large transfer faults at every few bytes. */
static int
flood(void)
{
	mk_u32 e = edu[0]->bdf, lost = 0;
	fault_t f;
	unsigned st, n, round;

	if ((st = attach(7, e, 0)) != UDI_OK)
		return mk_fail("iommu flood: status %x", st);
	clear();
	for (round = 0; round < 2; round++) {
		/* The second round shows that the device got its buffers back. */
		if (!dma(0, 1, IOVA + round * PAGE, PAGE))
			return 0;
		mk_udi_run(20);
		for (n = 0; (f = fault()).reason != (mk_u32)VIOMMU_FAULT_NONE; n++) {
			if (n == 0 && f.address != IOVA + round * PAGE)
				return mk_fail("iommu flood: first fault at %lx", f.address);
			if (f.reason != VIOMMU_FAULT_MAPPING || f.endpoint != e ||
			    f.address - IOVA - round * PAGE >= PAGE || n > VIOMMU_FAULTS ||
			    (f.lost != 0 && n != VIOMMU_FAULTS - 1))
				return mk_fail("iommu flood: fault %u: %x of %x at %lx, %u lost", n,
					       f.reason, f.endpoint, f.address, f.lost);
			lost = f.lost;
		}
		if (n != VIOMMU_FAULTS || lost == 0)
			return mk_fail("iommu flood: %u faults, %u lost", n, lost);
	}
	if (!untouched("flood"))
		return 0;
	return mk_pass("iommu flood: the first %u faults kept, %u counted as lost", n, lost);
}

/* Hold the IOMMU's interrupts back, or let them through again. */
static void
intx(int on)
{
#ifdef IOMMU_MMIO
	/* no such bit: mask the line at the interrupt controller */
	if (on)
		mk_irq_claim(irq_line, !(mk_plat_by_compatible("virtio,mmio", 0)->edge & 1));
	else
		mk_irq_release(irq_line);
#else
	mk_u32 cmd = mk_pci_read(iommu->bdf, 4, 2);

	mk_pci_write(iommu->bdf, 4, 2, on ? cmd & ~0x400U : cmd | 0x400);
#endif
}

static int
start_maps(int n)
{
	static mk_u8 a[VIOMMU_REQUESTS + 1][VIOMMU_MAP_SIZE];
	int k;

	for (k = 0; k < n; k++) {
		map_args(a[k], 7, RW, IOVA + (mk_u64)k * PAGE, PAGE, PA(k % 4));
		if (mk_gio_start(0, k, VIOMMU_OP_MAP, 0, a[k], VIOMMU_MAP_SIZE) != 0)
			return mk_fail("iommu: request %d not sent", k);
	}
	return 1;
}

static int
answers(const char *what, int n, unsigned want, unsigned last, mk_u64 ms)
{
	mk_u64 end = mk_ticks + ms;
	unsigned st = 0;
	int k;

	for (k = 0; k < n; k++) {
		while (!mk_gio_done(0, k, &st, 0)) {
			if (mk_ticks > end)
				return mk_fail("iommu %s: no answer to request %d", what, k);
			mk_udi_run(1);
		}
		if (st != (k == n - 1 ? last : want))
			return mk_fail("iommu %s: request %d: status %x", what, k, st);
	}
	return 1;
}

static int
no_interrupt(void)
{
	mk_u64 irqs = mk_irq_count(irq_line), start = mk_ticks;
	unsigned st;

	intx(0);
	if (!start_maps(VIOMMU_REQUESTS + 1) ||
	    !answers("without INTx", VIOMMU_REQUESTS + 1, UDI_OK, UDI_STAT_BUSY, MS))
		return 0;
	irqs = mk_irq_count(irq_line) - irqs;
	if (irqs != 0 || mk_ticks - start < 900)
		return mk_fail("iommu without INTx: %lu interrupts, %lu ms", irqs, mk_ticks - start);
	/* A fault as well: only a client that asks gets it. */
	if (!dma(0, 1, IOVA + VIOMMU_REQUESTS * PAGE, 4) ||
	    !faulted("fault without INTx", VIOMMU_FAULT_MAPPING, 0, edu[0]->bdf,
		     IOVA + VIOMMU_REQUESTS * PAGE))
		return 0;
	intx(1);
	start = mk_ticks;
	if ((st = unmap(7, IOVA, 64 * PAGE)) != UDI_OK || mk_ticks - start > 800)
		return mk_fail("iommu with INTx again: status %x, %lu ms", st, mk_ticks - start);
	return mk_pass("iommu: %d requests at once, found without interrupts", VIOMMU_REQUESTS);
}

static int
unbind(void)
{
	unsigned long heap = mk_udi_heap_used();
	char before[16], after[16];

	if (!mk_host("resets", before, sizeof before))
		return 0;
	intx(0);				/* the requests stay unfinished */
	if (!start_maps(3))
		return 0;
	while (mk_udi_poll())
		;
	if (!mk_unbind("vioiommu", MS))
		return mk_fail("iommu unbind did not finish");
	if (!answers("unbind", 3, UDI_STAT_TERMINATED, UDI_STAT_TERMINATED, 0) ||
	    !mk_host("resets", after, sizeof after))
		return 0;
	if (mk_bound("vioiommu") || mk_bound("giomap") || same(before, after) ||
	    mk_udi_heap_used() + 4 * PAGE > heap)
		return mk_fail("iommu unbind: %d bound, resets %s, then %s, heap %lu -> %lu",
			       mk_bound("vioiommu"), before, after, heap, mk_udi_heap_used());
	/* The reset removed the domain, and bypass was on. */
	clear();
	if (!load(0, 61) || !dma(0, 1, PA(0), PAGE) || !holds("unbind", 0, 61, 0, 0, PAGE))
		return 0;
	return mk_pass("iommu unbound during 3 requests, and the endpoint is free again");
}

/* boot-bypass=off: nothing passes before a client says so. */
static int
closed(void)
{
	mk_u32 e = edu[0]->bdf;
	unsigned st;

	clear();
	if (!dma(0, 1, PA(0), 4) || !untouched("closed") ||
	    !faulted("access before attach", VIOMMU_FAULT_UNKNOWN, 0, e, PA(0)))
		return 0;
	mk_pass("iommu stops an endpoint that was never attached");
	/* Now a large identity mapping, the simplest use of an IOMMU. */
	if ((st = attach(0xFFFFFFFF, e, 0)) != UDI_OK ||
	    (st = map(0xFFFFFFFF, RW, 0, 1UL << 40, 0)) != UDI_OK)
		return mk_fail("iommu identity: status %x", st);
	if (!load(0, 71) || !dma(0, 1, PA(1), PAGE) || !holds("identity", 1, 71, 0, 0, PAGE) ||
	    !quiet("identity"))
		return 0;
	mk_pass("iommu identity mapping of 1 TiB in the last domain");
	if (!mk_unbind("vioiommu", MS))
		return mk_fail("iommu unbind did not finish");
	clear();
	if (!dma(0, 1, PA(1), 4) || !untouched("closed after unbind"))
		return 0;
	return mk_pass("iommu is closed again after the unbind");
}

#ifndef IOMMU_MMIO
/* Without bus mastering the device cannot read its queue any more. */
static int
dead(void)
{
	mk_u64 start = mk_ticks;
	unsigned st, st2;

	mk_pci_write(iommu->bdf, 4, 2, mk_pci_read(iommu->bdf, 4, 2) & ~4U);
	if (!start_maps(2) || !answers("timeout", 2, UDI_STAT_TIMEOUT, UDI_STAT_TIMEOUT, 20000))
		return 0;
	if (mk_ticks - start < VIOMMU_SECONDS * 1000UL - 100)
		return mk_fail("iommu gave up after %lu ms", mk_ticks - start);
	mk_pass("iommu driver gives up on a dead device");
	start = mk_ticks;
	st = attach(7, edu[0]->bdf, 0);
	st2 = bypass(0);
	if (st != UDI_STAT_HW_PROBLEM || st2 != UDI_STAT_HW_PROBLEM ||
	    !mk_unbind("vioiommu", MS) || mk_ticks - start > 2000)
		return mk_fail("iommu after the timeout: status %x and %x, %d bound", st, st2,
			       mk_bound("vioiommu"));
	return mk_pass("iommu driver refuses more requests and unbinds");
}
#endif

static void
checks(void)
{
	const char *variant = mk_variant();
	int k;

	mk_udi_report();
#ifdef IOMMU_MMIO
	if (mk_plat_by_compatible("virtio,mmio", 0))
		irq_line = mk_plat_by_compatible("virtio,mmio", 0)->irq[0];
#else
	iommu = mk_pci_by_id(0x1af4, 0x1057, 0);
	if (iommu)
		irq_line = iommu->irq;
#endif
	for (k = 0; k < 2; k++) {
		edu[k] = mk_pci_by_id(0x1234, 0x11e8, k);
		if (edu[k])		/* memory and bus master, no INTx */
			mk_pci_write(edu[k]->bdf, 4, 2,
				     (mk_pci_read(edu[k]->bdf, 4, 2) & ~1U) | 0x406);
	}
	if (irq_line <= 0 || irq_line == 0xFF || !edu[0] || !edu[1] || mk_gio_units() != 1 || mk_gio_size(0) != 0) {
		mk_fail("iommu: %d unit(s) of %lu bytes", mk_gio_units(), mk_gio_size(0));
		return;
	}
	if (!geometry(!same(variant, "closed")) || !probe())
		return;
	if (same(variant, "closed"))
		(void)closed();
#ifndef IOMMU_MMIO
	else if (same(variant, "dead"))
		(void)dead();
#endif
	else
		(void)(translation() && protection() && domains() && unmapping() &&
		       device_errors() && driver_refusals() && bypassing() && flood() &&
		       no_interrupt() && unbind());
}

static void
test(void)
{
	checks();
	(void)mk_host("end", 0, 0);
}

#ifdef IOMMU_MMIO
MK_GROUP = { .name = "vioiommu-mmio", .test = test, .compatible = "virtio,mmio" };
#else
MK_GROUP = { .name = "vioiommu", .test = test };
#endif
