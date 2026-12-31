/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* intel-iommu and amd-iommu on q35. The endpoints are edu cards, whose DMA the
 * test programs itself. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define UDI_VERSION 0x101
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "qtest.h"
#include "mk_gio.h"
#include "../../drivers/udi_vioiommu/viommu_gio.h"

#define VTD		0xfed90000ull
#define VTD_GSTS	(VTD + 0x1c)
#define VTD_RTADDR	(VTD + 0x20)
#define VTD_FSTS	(VTD + 0x34)
#define VTD_FECTL	(VTD + 0x38)
#define VTD_ICS		(VTD + 0x9c)
#define VTD_IQT		(VTD + 0x88)
#define VTD_IQA		(VTD + 0x90)
#define VTD_IECTL	(VTD + 0xa0)
#define VTD_VECTOR	0x51u
#define AMD		0xfed80000ull
#define AMD_DEVTAB	(AMD + 0x00)
#define AMD_EVENTS	(AMD + 0x10)
#define AMD_CONTROL	(AMD + 0x18)
#define AMD_EVENT_HEAD	(AMD + 0x2010)
#define AMD_EVENT_TAIL	(AMD + 0x2018)
#define AMD_STATUS	(AMD + 0x2020)

#define MS	10000
#define PAGE	4096u
#define MIB	(1ull << 20)
#define GIB	(1ull << 30)
#define IOVA	0x2345678000ull		/* 38 bits */
#define EP	0x28u			/* 00:05.0 */
#define EP2	0x30u			/* 00:06.0 */
#define EP3	0x100u			/* 01:00.0, behind a root port */
#define EDU_MEM	0x40000u

static bool amd;
/* The number of EP3. QEMU's AMD unit takes the bus number when it is created,
 * before anybody has numbered the buses, and looks at the entry of bus 0. */
static uint32_t id3 = EP3;
static const char *node;		/* the device's name here */

static uint32_t r32(uint64_t reg) { return (uint32_t)qt_read(reg, 4, QT_LITTLE); }
static uint64_t r64(uint64_t reg) { return qt_read(reg, 8, QT_LITTLE); }

/* ---- interrupts: both units send a message ------------------------------------------ */

/* VT-d's goes to the local APIC, where only one can be seen, as no CPU takes it.
 * So the condition is the unit's, and message_arrived() looks at the APIC. */
static bool vtd_asserted(void)
{
	return (r32(VTD_FSTS) & 0x73 && !(r32(VTD_FECTL) >> 31)) ||
	       (r32(VTD_ICS) & 1 && !(r32(VTD_IECTL) >> 31));
}

static bool message_arrived(void)
{
	const char *lapic = qt_qmp("{\"execute\":\"human-monitor-command\","
				   "\"arguments\":{\"command-line\":\"info lapic\"}}");
	const char *irr = strstr(lapic, "IRR");
	char vector[8];

	snprintf(vector, sizeof vector, " %u", VTD_VECTOR);
	return irr && strstr(irr, vector);
}

/* The AMD function's goes to a word of RAM: that is the host's choice. Each
 * message is one interrupt, as with any MSI. The model ignores writes to its
 * status register, so the bits there stay set and cannot be the condition. */
#define DOORBELL	0x8000u
#define MESSAGE		0x4d53u
static unsigned messages;
static bool played;

static bool amd_asserted(void)
{
	uint8_t *bell = qt_ram(DOORBELL, 4);

	if (played) {		/* a test plays a part of the unit */
		played = false;
		return true;
	}
	if (bell[0] != (MESSAGE & 0xff) || bell[1] != MESSAGE >> 8)
		return false;
	memset(bell, 0, 4);
	messages++;
	return true;
}

/* ---- the board ------------------------------------------------------------------------- */

static const struct qt_pci_host q35_pci = {
	.name = "PC configuration ports", .read = qt_port_pair_read, .write = qt_port_pair_write,
	.config = 0xcf8, .data = 0xcfc,
	.mem = { .cpu = 0xe0000000, .bus = 0xe0000000, .size = 0x10000000 },
	.io = { .cpu = 0xc000, .bus = 0xc000, .size = 0x4000 }, .io_ports = true,
};

static unsigned amd_function(void)
{
	unsigned bdf;

	for (bdf = 0; bdf < 256; bdf += 8)
		if (qt_pci_read(bdf, 0, 4) == 0x00001022)
			return bdf;
	qt_fatal("no AMDVI-PCI function");
}

/* What the firmware and the host do for the AMD unit: its MSI. */
static void setup(void)
{
	unsigned bdf, cap, found = 0;

	if (strncmp(qt_case->name, "amd", 3))
		return;
	bdf = amd_function();
	for (cap = qt_pci_read(bdf, 0x34, 1); cap; cap = qt_pci_read(bdf, cap + 1, 1)) {
		if (qt_pci_read(bdf, cap, 1) != 5 || !(qt_pci_read(bdf, cap + 2, 2) & 0x80))
			continue;
		found = cap;
	}
	if (!found)
		qt_fatal("AMDVI-PCI has no 64-bit MSI");
	qt_pci_write(bdf, found + 4, 4, DOORBELL);
	qt_pci_write(bdf, found + 8, 4, 0);
	qt_pci_write(bdf, found + 12, 2, MESSAGE);
	qt_pci_write(bdf, found + 2, 2, 1);
}

static const struct qt_board q35 = {
	.name = "q35", .qemu = "x86_64", .machine = "q35", .ram_size = 64 << 20,
	.pci = &q35_pci, .setup = setup,
};

static const struct qt_device vtd_node = {
	.name = "dmar0", .compatible = { "intel,vt-d" },
	.regs = { { .base = VTD, .size = 0x1000, .widths = 4 } }, .irqs = { QT_ASSERTED(vtd_asserted) },
	.attrs = { QT_U32("msi_address", 0xfee00000), QT_U32("msi_data", VTD_VECTOR) },
};
static const struct qt_device vtd_silent_node = {
	.name = "dmar0", .compatible = { "intel,vt-d" },
	.regs = { { .base = VTD, .size = 0x1000, .widths = 4 } },
};
static const struct qt_device amd_node = {
	.name = "ivhd0", .compatible = { "amd,iommu" },
	.regs = { { .base = AMD, .size = 0x4000, .widths = 4 } }, .irqs = { QT_ASSERTED(amd_asserted) },
};

/* ---- requests ------------------------------------------------------------------- */

static void put(uint8_t *p, uint64_t v, int bytes)
{
	for (; bytes > 0; bytes--, v >>= 8)
		*p++ = (uint8_t)v;
}

static uint64_t get(const uint8_t *p, int bytes)
{
	uint64_t v = 0;

	while (bytes-- > 0)
		v = v << 8 | p[bytes];
	return v;
}

static unsigned attach_as(uint32_t domain, uint32_t ep, uint32_t flags)
{
	uint8_t a[VIOMMU_ATTACH_SIZE];

	put(a, domain, 4);
	put(a + 4, ep, 4);
	put(a + 8, flags, 4);
	return mk_gio(0, VIOMMU_OP_ATTACH, 0, a, sizeof a, MS);
}

static unsigned attach(uint32_t domain, uint32_t ep) { return attach_as(domain, ep, 0); }

static unsigned detach(uint32_t domain, uint32_t ep)
{
	uint8_t a[VIOMMU_DETACH_SIZE];

	put(a, domain, 4);
	put(a + 4, ep, 4);
	return mk_gio(0, VIOMMU_OP_DETACH, 0, a, sizeof a, MS);
}

static void map_args(uint8_t a[VIOMMU_MAP_SIZE], uint32_t domain, uint32_t flags, uint64_t start,
		     uint64_t size, uint64_t phys)
{
	put(a, domain, 4);
	put(a + 4, flags, 4);
	put(a + 8, start, 8);
	put(a + 16, start + size - 1, 8);
	put(a + 24, phys, 8);
}

static unsigned map(uint32_t domain, uint32_t flags, uint64_t start, uint64_t size, uint64_t phys)
{
	uint8_t a[VIOMMU_MAP_SIZE];

	map_args(a, domain, flags, start, size, phys);
	return mk_gio(0, VIOMMU_OP_MAP, 0, a, sizeof a, MS);
}

static unsigned unmap(uint32_t domain, uint64_t start, uint64_t size)
{
	uint8_t a[VIOMMU_UNMAP_SIZE] = { 0 };

	put(a, domain, 4);
	put(a + 8, start, 8);
	put(a + 16, start + size - 1, 8);
	return mk_gio(0, VIOMMU_OP_UNMAP, 0, a, sizeof a, MS);
}

static unsigned bypass(uint32_t on)
{
	uint8_t a[VIOMMU_BYPASS_SIZE];

	put(a, on, 4);
	return mk_gio(0, VIOMMU_OP_BYPASS, 0, a, sizeof a, MS);
}

struct fault {
	unsigned status;
	uint32_t reason, flags, ep, lost;
	uint64_t address;
};

static struct fault fault(void)
{
	uint8_t f[VIOMMU_FAULT_SIZE] = { 0 };
	struct fault r;

	r.status = mk_gio(0, VIOMMU_OP_FAULT, 0, f, sizeof f, MS);
	r.reason = (uint32_t)get(f, 4);
	r.flags = (uint32_t)get(f + 4, 4);
	r.ep = (uint32_t)get(f + 8, 4);
	r.lost = (uint32_t)get(f + 12, 4);
	r.address = get(f + 16, 8);
	return r;
}

/* The next fault is this one, and the last. The hardware tells the page. QEMU
 * 8.2.2's AMD unit never writes its event log: there is nothing to read. */
static bool only_fault(uint32_t reason, uint32_t flag, uint32_t ep, uint64_t address)
{
	struct fault f = fault();

	if (amd)
		return f.status == UDI_OK && f.reason == VIOMMU_FAULT_NONE;
	if (f.status == UDI_OK && f.reason == reason && f.flags == (flag | VIOMMU_FAULT_ADDRESS) &&
	    f.ep == ep && f.address == (address & ~0xfffull) && fault().reason == VIOMMU_FAULT_NONE)
		return true;
	qt_log("fault: status %x reason %x flags %x endpoint %x address %llx", f.status, f.reason,
	       f.flags, f.ep, (unsigned long long)f.address);
	return false;
}

/* ---- the endpoints and their memory ---------------------------------------------------- */

static uint64_t page(int i) { return MIB + (uint64_t)i * PAGE; }

/* Between a card's buffer and a bus address. It takes 100 ms. */
static void dma(uint32_t ep, bool to_ram, uint64_t address, unsigned size)
{
	uint64_t edu = qt_pci_read(ep, 0x10, 4) & ~0xfu;

	qt_write(edu + 0x80, 8, QT_LITTLE, to_ram ? EDU_MEM : address);
	qt_write(edu + 0x88, 8, QT_LITTLE, to_ram ? address : EDU_MEM);
	qt_write(edu + 0x90, 8, QT_LITTLE, size);
	qt_write(edu + 0x98, 4, QT_LITTLE, to_ram ? 3 : 1);
	if (!QT_WAIT(!(qt_read(edu + 0x98, 4, QT_LITTLE) & 1), 1000))
		qt_fatal("edu does not finish");
	qt_run(2000);
}

/* Have a card copy a new pattern from one bus address to another. TRUE: it was
 * read from physical page "from", and written to page "to" and not next to it. */
static bool copies(uint32_t ep, uint64_t read, int from, uint64_t write, int to)
{
	static uint32_t seed = 7;
	uint8_t want[PAGE], *in = qt_ram(page(from), PAGE), *out = qt_ram(page(to - 1), 3 * PAGE);
	unsigned i, same = 0;

	qt_pattern(want, PAGE, seed++);
	memset(out, 0xee, 3 * PAGE);
	memcpy(in, want, PAGE);
	dma(ep, false, read, PAGE);
	dma(ep, true, write, PAGE);
	for (i = 0; i < PAGE; i++)
		same += out[i] == 0xee && out[PAGE + i] == want[i] && out[2 * PAGE + i] == 0xee;
	if (same != PAGE)
		qt_log("%u of %u bytes are right", same, PAGE);
	return same == PAGE;
}

/* TRUE: a write of the card to a bus address does not arrive in the page. */
static unsigned stops;
static bool stopped(uint32_t ep, uint64_t write, int to)
{
	uint8_t *out = qt_ram(page(to), PAGE);
	unsigned i, same = 0;

	stops++;
	/* a pattern that the page does not have */
	qt_pattern(qt_ram(page(30), PAGE), PAGE, 99);
	memset(out, 0xee, PAGE);
	dma(ep, true, write, PAGE);
	for (i = 0; i < PAGE; i++)
		same += out[i] == 0xee;
	return same == PAGE;
}

/* The model's log has a line for each word that was stopped, and nothing else. A
 * write that went to a wrong place in RAM, or another complaint, would show. */
static void rejections(void)
{
	FILE *f = fopen(qt_path("guest-errors.log"), "r");
	unsigned lines = 0, others = 0;
	char line[256];

	if (!f)
		qt_fatal("no log of guest errors");
	while (fgets(line, sizeof line, f))
		if (!strncmp(line, "Invalid write at addr 0x", 24) && strstr(line, "reason: rejected"))
			lines++;
		else if (others++ < 5)
			qt_log("model: %s", line);
	fclose(f);
	qt_check(lines == stops * (PAGE / 4) && !others,
		 "the unit rejected %u words, all of %u writes, and the model has no other complaint (%u)",
		 lines, stops, others);
}

/* ---- the tables, read from memory without the driver ---------------------------------- */

static uint64_t word(uint64_t table, uint64_t index)
{
	return get(qt_ram(table + 8 * index, 8), 8);
}

/* The size of the page that translates an address, 0 if there is none. */
static uint64_t walk(uint32_t ep, uint64_t iova, uint64_t *phys)
{
	const uint64_t bits = 0xffffffffff000ull;
	uint64_t e, size;
	int level;

	if (amd) {
		e = word((r64(AMD_DEVTAB) & bits) + 32 * ep, 0);
		if ((e & 3) != 3)
			return 0;
		level = (int)(e >> 9 & 7);
	} else {
		uint64_t context = word(r64(VTD_RTADDR) & bits, 2 * (ep >> 8)) & bits;

		e = word(context, 2 * (ep & 0xff));
		if ((e & 0xd) != 1)
			return 0;
		level = (int)(word(context, 2 * (ep & 0xff) + 1) & 7) + 2;
	}
	for (; level > 0; level--) {
		size = 1ull << (12 + 9 * (level - 1));
		e = word(e & bits, iova / size & 511);
		if (!e)
			return 0;
		if (level == 1 || (amd ? !(e >> 9 & 7) : e >> 7 & 1)) {
			*phys = (e & bits) + (iova & (size - 1));
			return size;
		}
		if (amd && (int)(e >> 9 & 7) != level - 1)
			return 0;
	}
	return 0;
}

/* VT-d: the domain in the context entry of an endpoint, 0 if it is not present. */
static unsigned context_domain(uint32_t ep)
{
	uint64_t context = word(r64(VTD_RTADDR) & 0xffffffffff000ull, 2 * (ep >> 8)) & 0xffffffffff000ull;

	return word(context, 2 * (ep & 0xff)) & 1 ?
	       (unsigned)(word(context, 2 * (ep & 0xff) + 1) >> 8 & 0xffff) : 0;
}

/* VT-d: the newest commands in the ring forgot the context entry of an endpoint
 * twice: under the domain that it had, and then under domain 0, which a unit in
 * caching mode gives to an entry that was not present. An IOTLB command comes after
 * each. QEMU's model does not look at the domain, so the ring is what can be seen. */
static bool forgotten(uint32_t ep, unsigned had)
{
	uint64_t ring = r64(VTD_IQA) & 0xffffffffff000ull, c;
	unsigned slot = r32(VTD_IQT) / 16, i, n = 0, last = 0, domain[2] = { ~0u, ~0u };

	for (i = 0; i < 16 && n < 2; i++) {
		slot = (slot + 255) % 256;
		c = word(ring, 2 * slot);
		if ((c & 0xf) == 1) {
			if ((c >> 4 & 3) != 3 || (c >> 32 & 0xffff) != ep || last != 2)
				return false;
			domain[n++] = (unsigned)(c >> 16 & 0xffff);
		}
		last = c & 0xf;
	}
	if (domain[0] == 0 && domain[1] == had)
		return true;
	qt_log("forgotten under domains %x and %x, not %x and 0", domain[1], domain[0], had);
	return false;
}

/* ---- the cases ------------------------------------------------------------------------ */

#define RW	(VIOMMU_MAP_READ | VIOMMU_MAP_WRITE)

static bool find_cards(void)
{
	static const uint32_t eps[] = { EP, EP2, EP3 };
	unsigned i, n = 0;

	for (i = 0; i < 3; i++) {
		qt_pci_write(eps[i], 4, 2, 6);
		n += qt_pci_read(eps[i], 0, 4) == 0x11e81234 && qt_pci_read(eps[i], 0x10, 4) & ~0xfu;
	}
	return qt_check(n == 3, "the cards are there");
}

static bool translating(void)
{
	return amd ? (r32(AMD_CONTROL) & 0x1005) == 0x1005 && (r32(AMD_STATUS) & 0x18) == 0x18 :
		     (r32(VTD_GSTS) & 0xc4000000) == 0xc4000000;
}

static bool off(void)
{
	return amd ? !(r32(AMD_CONTROL) & 0x1001) && !(r32(AMD_STATUS) & 0x18) :
		     !(r32(VTD_GSTS) & 0x84000000);
}

static void limits(unsigned width)
{
	uint8_t g[VIOMMU_GEOMETRY_SIZE], p[VIOMMU_PROBE_SIZE(2)] = { 0 };
	unsigned st;

	st = mk_gio(0, VIOMMU_OP_GEOMETRY, 0, g, sizeof g, MS);
	qt_check(st == UDI_OK && get(g, 8) == (PAGE | 2 * MIB | GIB) && get(g + 8, 8) == 0 &&
		 get(g + 16, 8) == (1ull << width) - 1 && get(g + 24, 4) == 0 &&
		 get(g + 28, 4) == 0xffffffff && get(g + 32, 4) ==
		 (VIOMMU_CAN_MAP | VIOMMU_CAN_PROBE | VIOMMU_CAN_BYPASS) && get(g + 36, 4) == 1,
		 "pages of 4 KiB, 2 MiB and 1 GiB, %u bits, others pass: status %x", width, st);
	put(p, EP, 4);
	st = mk_gio(0, VIOMMU_OP_PROBE, 0, p, sizeof p, MS);
	qt_check(st == UDI_OK && get(p, 4) == 1 && get(p + 8, 4) == VIOMMU_RANGE_MSI &&
		 get(p + 16, 8) == 0xfee00000 && get(p + 24, 8) == 0xfeefffff && get(p + 32, 8) == 0,
		 "the range of the interrupt messages is reserved: status %x", st);
}

static void translate(void)
{
	unsigned long interrupts;
	unsigned st, events, code = 0;
	uint64_t iova = IOVA;

	qt_check(copies(EP, page(0), 0, page(2), 2), "an endpoint without a domain reaches memory");
	interrupts = qt_interrupts(node);
	events = mk_gio_events(0, NULL);
	if (!amd)
		code = context_domain(EP);
	st = attach(3, EP);
	if (!amd)
		qt_check(code && forgotten(EP, code), "ATTACH has the old entry forgotten under its domain");
	code = 0;
	qt_check(st == UDI_OK && stopped(EP, page(2), 2) && stopped(EP, iova, 2),
		 "in an empty domain it reaches nothing: status %x", st);
	if (!amd) {
		struct fault f1 = fault(), f2 = fault();

		events = mk_gio_events(0, &code) - events;
		qt_check(f1.reason == VIOMMU_FAULT_MAPPING && f1.address == page(2) && f1.ep == EP &&
			 f1.flags == (VIOMMU_FAULT_WRITE | VIOMMU_FAULT_ADDRESS) &&
			 f2.reason == VIOMMU_FAULT_MAPPING && f2.address == iova &&
			 events >= 1 && code == VIOMMU_EVENT_FAULT,
			 "both writes are reported, with %u events", events);
		while (fault().reason != VIOMMU_FAULT_NONE)
			;
	}

	/* The unit looks at the permissions of a page that it has not cached. */
	st = map(3, VIOMMU_MAP_READ, iova, PAGE, page(0));
	qt_check(st == UDI_OK && stopped(EP, iova, 0) &&
		 only_fault(VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_WRITE, EP, iova),
		 amd ? "a write to a read-only page is stopped (the model does not report it)" :
		       "a write to a read-only page is stopped and reported");
	if (st == UDI_OK)
		st = map(3, VIOMMU_MAP_WRITE, iova + PAGE, PAGE, page(qt_fault("other-page") ? 3 : 2));
	qt_check(st == UDI_OK && copies(EP, iova, 0, iova + PAGE, 2),
		 "two mapped pages lead to the right memory, status %x", st);
	interrupts = qt_interrupts(node) - interrupts;
	qt_check(interrupts >= 3, "%lu interrupts for 3 requests", interrupts);
	qt_check(stopped(EP, iova, 0), "a write to the read-only page is still stopped");
	if (amd)		/* where a fault would show */
		qt_log("AMDVI-PCI: PCI status %04x, unit status %08x, event tail %x",
		       qt_pci_read(amd_function(), 6, 2), r32(AMD_STATUS), r32(AMD_EVENT_TAIL));
	qt_check(stopped(EP, iova + 2 * PAGE, 3) &&
		 only_fault(VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_WRITE, EP, iova + 2 * PAGE),
		 "so is one to the page after them");
	st = map(3, RW, iova + PAGE, PAGE, page(5));
	qt_check(st == VIOMMU_STAT(VIOMMU_S_INVAL) && copies(EP, iova, 0, iova + PAGE, 2),
		 "a page that is in use is not mapped again: status %x", st);

	/* The hardware has cached the translation by now. */
	st = qt_fault("no-unmap") ? UDI_OK : unmap(3, iova + PAGE, PAGE);
	qt_check(st == UDI_OK && stopped(EP, iova + PAGE, 2) &&
		 only_fault(VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_WRITE, EP, iova + PAGE),
		 "after UNMAP nothing arrives: status %x", st);
	st = map(3, VIOMMU_MAP_WRITE, iova + PAGE, PAGE, page(5));
	qt_check(st == UDI_OK && copies(EP, iova, 0, iova + PAGE, 5), "mapped again, to another page");
	st = unmap(3, iova & ~(GIB - 1), GIB);
	qt_check(st == UDI_OK && stopped(EP, iova + PAGE, 5), "UNMAP of a large range takes both");
	while (fault().reason != VIOMMU_FAULT_NONE)
		;
}

static void pages(void)
{
	uint64_t at = 5 * GIB, phys = 0, a, b, c;
	unsigned st, st2;

	/* All sizes in one request: 4 KiB pages up to 2 MiB, one of 1 GiB. */
	st = map(3, RW, at - PAGE, GIB + 2 * MIB + 2 * PAGE, 0x40000000ull - PAGE);
	a = walk(EP, at - PAGE, &phys);
	b = walk(EP, at + 0x12345678, &phys);
	c = walk(EP, at + GIB + 0x1234, &phys);
	qt_check(st == UDI_OK && a == PAGE && b == GIB && c == 2 * MIB && phys == 0x80001234,
		 "a range uses pages of 0x%llx, 0x%llx and 0x%llx, status %x", (unsigned long long)a,
		 (unsigned long long)b, (unsigned long long)c, st);
	st = unmap(3, at, GIB / 2);
	st2 = map(3, RW, at + 77 * PAGE, PAGE, 0);
	qt_check(st == VIOMMU_STAT(VIOMMU_S_RANGE) && st2 == VIOMMU_STAT(VIOMMU_S_INVAL) &&
		 walk(EP, at + 77 * PAGE, &phys) == GIB,
		 "a part of a large page is neither unmapped nor mapped: status %x and %x", st, st2);
	st = unmap(3, at - PAGE, GIB + 2 * MIB + 2 * PAGE);
	qt_check(st == UDI_OK && !walk(EP, at, &phys) && !walk(EP, at - PAGE, &phys), "all of it is gone");

	/* An identity map with one page, over all RAM. */
	st = map(3, RW, 0, GIB, 0);
	qt_check(st == UDI_OK && walk(EP, page(2), &phys) == GIB && phys == page(2) &&
		 copies(EP, page(0), 0, page(2), 2), "one page of 1 GiB maps RAM to itself: status %x", st);
	st = unmap(3, 0, GIB);
	st2 = map(3, RW, 6 * MIB, 2 * MIB, 0);
	qt_check(st == UDI_OK && st2 == UDI_OK && walk(EP, 6 * MIB, &phys) == 2 * MIB &&
		 copies(EP, 6 * MIB + page(0), 0, 6 * MIB + page(2), 2) && stopped(EP, page(2), 2),
		 "one of 2 MiB leads to its place, and the large one is forgotten");
	(void)unmap(3, 6 * MIB, 2 * MIB);

	/* More tables than the driver has memory for at first, and than it ever
	 * takes. Addresses and memory are out of step, so all pages are small. */
	st = map(3, RW, 16 * GIB + PAGE, 256 * MIB, 0);
	a = 16 * GIB + PAGE;
	qt_check(st == UDI_OK && walk(EP, a, &phys) == PAGE && copies(EP, a + page(0), 0, a + page(2), 2) &&
		 walk(EP, a + 255 * MIB, &phys) == PAGE && phys == 255 * MIB,
		 "65536 small pages: status %x", st);
	st = map(3, RW, 20 * GIB + PAGE, 2 * GIB, 0);
	qt_check(st == VIOMMU_STAT(VIOMMU_S_NOMEM) && !walk(EP, 20 * GIB + PAGE, &phys) &&
		 copies(EP, a + page(0), 0, a + page(2), 2),
		 "too many tables: status %x, and the rest still works", st);
	st = unmap(3, a, 256 * MIB);
	st2 = map(3, RW, 20 * GIB + PAGE, 256 * MIB, 0);
	qt_check(st == UDI_OK && st2 == UDI_OK && walk(EP, 20 * GIB + PAGE + MIB, &phys) == PAGE,
		 "their memory is used again: status %x and %x", st, st2);
	(void)unmap(3, 20 * GIB + PAGE, 256 * MIB);
	while (fault().reason != VIOMMU_FAULT_NONE)
		;
}

static void domains(void)
{
	unsigned st, st2, i, n;

	st = map(3, RW, IOVA, 3 * PAGE, page(6));
	st2 = attach(0xfffffff0, EP2);
	if (st2 == UDI_OK)
		st2 = map(0xfffffff0, RW, IOVA, 3 * PAGE, page(10));
	qt_check(st == UDI_OK && st2 == UDI_OK && copies(EP, IOVA, 6, IOVA + 2 * PAGE, 8) &&
		 copies(EP2, IOVA, 10, IOVA + 2 * PAGE, 12) && copies(EP, IOVA, 6, IOVA + 2 * PAGE, 8),
		 "the same address in two domains leads to different pages");
	st = attach(3, id3);
	qt_check(st == UDI_OK && copies(EP3, IOVA, 6, IOVA + 2 * PAGE, 8),
		 "a card on another bus shares the first domain: status %x", st);
	st = attach(0xfffffff0, EP);
	qt_check(st == UDI_OK && copies(EP, IOVA, 10, IOVA + 2 * PAGE, 12) &&
		 copies(EP3, IOVA, 6, IOVA + 2 * PAGE, 8), "an endpoint moves to the other domain: status %x", st);
	st = detach(3, EP);
	i = amd ? 0 : context_domain(id3);
	st2 = detach(3, id3);
	if (!amd)
		qt_check(i >= 2 && forgotten(id3, i), "so does DETACH");
	qt_check(st == VIOMMU_STAT(VIOMMU_S_INVAL) && st2 == UDI_OK && copies(EP3, page(0), 0, page(2), 2),
		 "detached, the card reaches memory again: status %x and %x", st, st2);
	st = map(3, RW, IOVA, PAGE, 0);
	qt_check(st == VIOMMU_STAT(VIOMMU_S_NOENT), "the domain has ended with it: status %x", st);

	st = bypass(0);
	qt_check(st == UDI_OK && stopped(EP3, page(2), 2) &&
		 only_fault(VIOMMU_FAULT_DOMAIN, VIOMMU_FAULT_WRITE, id3, page(2)) &&
		 copies(EP, IOVA, 10, IOVA + 2 * PAGE, 12),
		 "without bypass only those with a domain work: status %x", st);
	st = attach_as(8, id3, VIOMMU_ATTACH_BYPASS);
	qt_check(st == UDI_OK && copies(EP3, page(0), 0, page(2), 2),
		 "a bypass domain reaches memory: status %x", st);
	st = map(8, RW, IOVA, PAGE, 0);
	st2 = attach(8, EP2);
	qt_check(st == VIOMMU_STAT(VIOMMU_S_INVAL) && st2 == st, "it takes no mappings: status %x, %x", st, st2);
	st = detach(8, id3);
	qt_check(st == UDI_OK && stopped(EP3, page(2), 2) &&
		 only_fault(VIOMMU_FAULT_DOMAIN, VIOMMU_FAULT_WRITE, id3, page(2)),
		 "detached, the card is stopped: status %x", st);
	st = bypass(1);
	qt_check(st == UDI_OK && copies(EP3, page(0), 0, page(2), 2), "and passes after BYPASS: status %x", st);

	for (n = 0; n < 20 && attach(100 + n, 0x80 + n) == UDI_OK; n++)
		;
	st = attach(200, 0xf0);
	qt_check(n == 13 && st == VIOMMU_STAT(VIOMMU_S_NOMEM), "%u more domains fit: status %x", n, st);
	for (i = 0, st = UDI_OK; i < n; i++)
		st |= detach(100 + i, 0x80 + i);
	qt_check(st == UDI_OK && copies(EP2, IOVA, 10, IOVA + 2 * PAGE, 12), "and leave again");
}

static void refused(void)
{
	uint8_t a[64] = { 0 };
	unsigned st[8];

	st[0] = map(0xfffffff0, RW, IOVA + 1, PAGE, 0);
	st[1] = map(0xfffffff0, RW, GIB, PAGE, 0x800);
	st[2] = map(0xfffffff0, RW, 1ull << 48, PAGE, 0);
	st[3] = map(0xfffffff0, RW, GIB, 0, 0);
	st[4] = map(0xfffffff0, 0, GIB, PAGE, 0);
	st[5] = map(0xfffffff0, RW, GIB, 2 * MIB, 0xfee00000);
	st[6] = map(0xfffffff0, RW, GIB, PAGE, 1ull << 52);
	st[7] = mk_gio(0, VIOMMU_OP_MAP, 0, a, 31, MS);
	qt_check(st[0] == UDI_STAT_NOT_UNDERSTOOD && st[1] == st[0] && st[2] == st[0] && st[3] == st[0] &&
		 st[4] == st[0] && st[5] == st[0] && st[6] == st[0] && st[7] == st[0],
		 "impossible mappings are refused: %x %x %x %x %x %x %x %x", st[0], st[1], st[2], st[3],
		 st[4], st[5], st[6], st[7]);
	st[0] = map(0xfffffff0, RW | VIOMMU_MAP_MMIO, GIB, PAGE, 0);
	st[1] = attach_as(9, id3, 2);
	st[2] = mk_gio(0, (UDI_GIO_OP_CUSTOM + 8) | UDI_GIO_DIR_READ, 0, a, 4, MS);
	st[3] = attach(9, 0x10000);
	st[4] = unmap(9, IOVA, PAGE);
	st[5] = detach(9, id3);
	st[6] = bypass(2);
	qt_check(st[0] == UDI_STAT_NOT_SUPPORTED && st[1] == st[0] && st[2] == st[0] &&
		 st[3] == VIOMMU_STAT(VIOMMU_S_NOENT) && st[4] == st[3] && st[5] == st[3] &&
		 st[6] == UDI_STAT_NOT_UNDERSTOOD, "and what is unknown: %x %x %x %x %x %x %x", st[0], st[1],
		 st[2], st[3], st[4], st[5], st[6]);
}

/* Several requests at once, and more commands than the ring has room for. */
static void many(void)
{
	uint8_t a[8][VIOMMU_MAP_SIZE];
	unsigned st = UDI_OK, status, i;
	unsigned long actual;

	for (i = 0; i < 8; i++) {
		map_args(a[i], 0xfffffff0, RW, 9 * GIB + i * PAGE, PAGE, page(20));
		if (mk_gio_start(0, 1 + (int)i, VIOMMU_OP_MAP, 0, a[i], VIOMMU_MAP_SIZE))
			st = 0xbad;
	}
	for (i = 0; i < 8; i++)
		st |= QT_WAIT(mk_gio_done(0, 1 + (int)i, &status, &actual), 1000) ? status : 0xbad;
	qt_check(st == UDI_OK && copies(EP2, 9 * GIB + 7 * PAGE, 20, IOVA + 2 * PAGE, 12),
		 "eight requests at once: status %x", st);
	st = unmap(0xfffffff0, 9 * GIB, 8 * PAGE);
	for (i = 0; i < 200; i++) {
		st |= map(0xfffffff0, RW, 9 * GIB, PAGE, page(i & 1 ? 22 : 20));
		st |= unmap(0xfffffff0, 9 * GIB, PAGE);
	}
	qt_check(st == UDI_OK && copies(EP2, IOVA, 10, IOVA + 2 * PAGE, 12) && stopped(EP2, 9 * GIB, 22) &&
		 only_fault(VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_WRITE, EP2, 9 * GIB),
		 "400 requests, one after the other: status %x", st);
}

/* The queue is switched off behind the driver's back. */
static void hangs(void)
{
	uint64_t start = qt_now();
	unsigned st, st2, ms;

	if (amd)
		qt_write(AMD_CONTROL, 4, QT_LITTLE, r32(AMD_CONTROL) & ~0x1000u);
	else
		qt_write(VTD + 0x18, 4, QT_LITTLE, 0x80000000);
	st = map(0xfffffff0, RW, 11 * GIB, PAGE, 0);
	ms = (unsigned)((qt_now() - start) / 1000000);
	st2 = map(0xfffffff0, RW, 11 * GIB, PAGE, 0);
	qt_check(st == UDI_STAT_TIMEOUT && st2 == UDI_STAT_HW_PROBLEM && ms >= 900 && ms < 3000,
		 "without the queue the driver gives up after %u ms: status %x and %x", ms, st, st2);
	qt_unbind("iommu");
	qt_check(off() && copies(EP2, page(0), 0, page(2), 2), "unbind switches the translation off");
}

static void rebind(void)
{
	qt_rescan();
	if (!qt_check(QT_WAIT(mk_gio_units() == 1, 1000) && qt_bound("iommu") == 1 && translating(),
		      "bound again"))
		qt_fatal("cannot go on");
	find_cards();
}

/* Unbind while requests wait. */
static void leave(void)
{
	uint8_t a[4][VIOMMU_MAP_SIZE];
	unsigned st, status, i, answered = 0;
	unsigned long actual;

	st = attach(5, EP);
	for (i = 0; i < 4; i++) {
		map_args(a[i], 5, RW, GIB + i * PAGE, PAGE, page(9));
		if (mk_gio_start(0, 1 + (int)i, VIOMMU_OP_MAP, 0, a[i], VIOMMU_MAP_SIZE))
			st = 0xbad;
	}
	qt_unbind("iommu");
	for (i = 0; i < 4; i++)
		if (mk_gio_done(0, 1 + (int)i, &status, &actual) &&
		    (status == UDI_OK || status == UDI_STAT_TERMINATED))
			answered++;
	qt_check(st == UDI_OK && answered == 4 && off() && copies(EP, page(0), 0, page(2), 2),
		 "unbind with requests running: %u answered, and all endpoints pass", answered);
}

/* QEMU 8.2.2's unit does not write its event log, because of a mistake in the
 * test of the overflow bit. The test plays the unit: it puts events into the
 * log, moves the tail, and has the status register say so. */
static void event_log(void)
{
	uint8_t *log = qt_ram(r64(AMD_EVENTS) & 0xffffffffff000ull, 256 * 16);
	unsigned events = mk_gio_events(0, NULL);
	struct fault f1, f2, f3;

	memset(log, 0, 64);
	put(log, EP, 4);				/* a write without permission */
	put(log + 4, 0x20300002, 4);
	put(log + 8, IOVA, 8);
	put(log + 16, EP2, 4);				/* an endpoint without a domain */
	put(log + 20, 0x20000000, 4);
	put(log + 24, page(2), 8);
	qt_write(AMD_EVENT_TAIL, 4, QT_LITTLE, 32);
	qt_inject(node, 0, 0x2020, 2 | 0x18, 1);
	played = true;
	qt_run(5000);
	events = mk_gio_events(0, NULL) - events;
	f1 = fault();
	f2 = fault();
	f3 = fault();
	qt_check(!qt_injections_left() && events >= 1 && f1.reason == VIOMMU_FAULT_MAPPING && f1.ep == EP &&
		 f1.address == IOVA && f1.flags == (VIOMMU_FAULT_ADDRESS | VIOMMU_FAULT_WRITE) &&
		 f2.reason == VIOMMU_FAULT_DOMAIN && f2.ep == EP2 && f2.address == page(2) &&
		 f2.flags == VIOMMU_FAULT_ADDRESS && f3.reason == VIOMMU_FAULT_NONE &&
		 r32(AMD + 0x2010) == 32, "a played event log is read, with %u events", events);

	put(log + 32, EP, 4);
	put(log + 36, 0x20100002, 4);
	put(log + 40, IOVA, 8);
	qt_write(AMD_EVENT_TAIL, 4, QT_LITTLE, 48);
	qt_inject(node, 0, 0x2020, 1 | 0x18, 1);
	f1 = fault();
	qt_check(f1.reason == VIOMMU_FAULT_MAPPING && f1.lost == 1 && r32(AMD_EVENT_TAIL) == 0 &&
		 r32(AMD + 0x2010) == 0 && translating(), "after an overflow it starts again, %u lost", f1.lost);

	/* The same, but the interrupt has already cleared the overflow bit when the
	 * driver looks at the log. */
	put(log, EP2, 4);
	put(log + 4, 0x20300003, 4);
	put(log + 8, GIB, 8);
	qt_write(AMD_EVENT_TAIL, 4, QT_LITTLE, 16);
	qt_inject(node, 0, 0x2020, 1 | 0x18, 1);
	played = true;
	qt_run(5000);
	qt_check(!qt_injections_left() && r32(AMD_EVENT_TAIL) == 0 && r32(AMD_EVENT_HEAD) == 0 && translating(),
		 "and without anybody asking");
	f1 = fault();
	f2 = fault();
	qt_check(f1.reason == VIOMMU_FAULT_MAPPING && f1.ep == EP2 && f1.address == GIB && f1.lost == 1 &&
		 f2.reason == VIOMMU_FAULT_NONE, "with the event from before it, %u lost", f1.lost);
}

/* Two cards write to where nothing is, while the driver hears nothing. The unit
 * has one register for faults, so it loses the second. */
static void fault_overflow(void)
{
	struct fault f1, f2;
	bool both;

	qt_hold_interrupts(true);
	both = stopped(EP, 9 * GIB, 20) && stopped(EP2, 10 * GIB, 20);
	qt_check(both && (r32(VTD_FSTS) & 3) == 3, "two cards at fault overflow the register");
	qt_hold_interrupts(false);
	qt_run(2000);
	f1 = fault();
	f2 = fault();
	qt_check(f1.reason == VIOMMU_FAULT_MAPPING && f1.ep == EP && f1.address == 9 * GIB && f1.lost == 1 &&
		 f2.reason == VIOMMU_FAULT_NONE && !(r32(VTD_FSTS) & 0x73), "the first is reported, and %u lost",
		 f1.lost);
	qt_check(stopped(EP2, 10 * GIB, 20) &&
		 only_fault(VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_WRITE, EP2, 10 * GIB), "later ones are seen again");
}

/* Put a command that VT-d does not know at the end of its ring. */
static void spoil_queue(void)
{
	uint8_t *slot = qt_ram((r64(VTD_IQA) & 0xffffffffff000ull) + r32(VTD_IQT), 16);

	memset(slot, 0, 16);
	slot[0] = 0xf;
	qt_write(VTD_IQT, 8, QT_LITTLE, (r32(VTD_IQT) + 16) % PAGE);
	qt_check(r32(VTD_FSTS) & 0x10, "the unit finds an error in its queue");
}

/* The unit finds a command that it does not know, while MAP waits for it and FAULT
 * waits for MAP. For VT-d that is real: the test puts the command into the ring. For
 * AMD it plays the event, as in event_log(). */
static void bad_command(void)
{
	uint8_t a[VIOMMU_MAP_SIZE], f[VIOMMU_FAULT_SIZE] = { 0 };
	unsigned st, status[2] = { 0xbad, 0xbad };
	unsigned long actual;
	uint64_t start;

	st = attach(3, EP) | map(3, RW, IOVA, PAGE, page(2));
	qt_hold_interrupts(true);
	if (amd)
		qt_write(AMD_CONTROL, 4, QT_LITTLE, r32(AMD_CONTROL) & ~0x1000u);
	else
		spoil_queue();
	map_args(a, 3, RW, IOVA + PAGE, PAGE, page(3));
	if (mk_gio_start(0, 1, VIOMMU_OP_MAP, 0, a, sizeof a) ||
	    mk_gio_start(0, 2, VIOMMU_OP_FAULT, 0, f, sizeof f))
		st = 0xbad;
	qt_run(500);
	if (mk_gio_done(0, 1, &status[0], &actual))
		st = 0xbad;
	start = qt_now();
	if (amd) {
		uint8_t *log = qt_ram(r64(AMD_EVENTS) & 0xffffffffff000ull, 16);

		memset(log, 0, 16);
		put(log + 4, 0x50000000, 4);
		qt_write(AMD_EVENT_TAIL, 4, QT_LITTLE, 16);
		qt_inject(node, 0, 0x2020, 2 | 0x18, 1);
		played = true;
	}
	qt_hold_interrupts(false);
	qt_check(QT_WAIT(mk_gio_done(0, 1, &status[0], &actual) && mk_gio_done(0, 2, &status[1], &actual), 50) &&
		 st == UDI_OK && status[0] == UDI_STAT_HW_PROBLEM && status[1] == UDI_OK &&
		 get(f, 4) == VIOMMU_FAULT_NONE,
		 "a bad command ends the request that waits, after %llu us: status %x, then %x and reason %x",
		 (unsigned long long)(qt_now() - start) / 1000, status[0], status[1], (unsigned)get(f, 4));
	qt_run(2000);
	if (amd)
		qt_check(r32(AMD_EVENT_HEAD) == 16, "the event is taken from the log, head %x", r32(AMD_EVENT_HEAD));
	st = map(3, RW, IOVA + PAGE, PAGE, page(3));
	qt_check(st == UDI_STAT_HW_PROBLEM, "requests are refused after that: status %x", st);
	qt_unbind("iommu");
	qt_check(off() && copies(EP, page(0), 0, page(2), 2), "unbind switches the unit off");
	rebind();
	st = attach(3, EP) | map(3, RW, IOVA, 3 * PAGE, page(0));
	qt_check(st == UDI_OK && copies(EP, IOVA, 0, IOVA + 2 * PAGE, 2), "and it works again: status %x", st);
	qt_unbind("iommu");
}

/* Units that QEMU does not have: the driver reads other capabilities. */
static void other_units(void)
{
	uint8_t g[VIOMMU_GEOMETRY_SIZE];
	uint64_t phys = 0;
	struct fault f1, f2;
	unsigned st, i;

	if (amd) {
		qt_inject(node, 0, 0x30, r32(AMD + 0x30) & ~0x40u, 1);
		qt_rescan();
		qt_run(10000);
		qt_check(!qt_injections_left() && !qt_bound("iommu") && !mk_gio_units() && off() &&
			 copies(EP, page(0), 0, page(2), 2), "a unit without INVALIDATE_ALL is refused");
		rejections();
		return;
	}
	qt_inject(node, 0, 0xc, (r32(VTD + 0xc) & ~0xcu) | 0x100, 1);
	rebind();
	st = mk_gio(0, VIOMMU_OP_GEOMETRY, 0, g, sizeof g, MS);
	qt_check(!qt_injections_left() && st == UDI_OK && get(g, 8) == PAGE, "a unit without large pages: 0x%llx",
		 (unsigned long long)get(g, 8));
	st = attach(3, EP) | map(3, RW, 0, 4 * MIB, 0);
	qt_check(st == UDI_OK && walk(EP, page(2), &phys) == PAGE && phys == page(2) &&
		 copies(EP, page(0), 0, page(2), 2), "it gets small ones: status %x", st);
	rejections();

	/* It also has two registers for faults. A real fault is in the first, and the
	 * test plays the second, where the model complains about the driver's write. As both were in use, the driver must look at the
	 * status a second time: that is the third read, after the interrupt's. */
	for (i = 0; i < 4; i++) {
		static const uint32_t record[] = { 0x5000, 0x12, EP2, 0xc0000006 };

		(i ? qt_inject_also : qt_inject)(node, 0, 0x230 + 4 * i, record[i], 1);
	}
	qt_inject_also(node, 0, 0x34, 0, 1);
	qt_inject_skip(2);
	st = stopped(EP, 9 * GIB, 20);
	qt_check(st && !qt_injections_left(), "with two registers in use the driver looks again");
	f1 = fault();
	f2 = fault();
	qt_check(f1.reason == VIOMMU_FAULT_MAPPING && f1.ep == EP && f1.address == 9 * GIB &&
		 f2.reason == VIOMMU_FAULT_MAPPING && f2.ep == EP2 && f2.address == 0x1200005000ull &&
		 f2.flags == (VIOMMU_FAULT_READ | VIOMMU_FAULT_ADDRESS) && fault().reason == VIOMMU_FAULT_NONE,
		 "and reports the faults of both");
}

static void all(unsigned width)
{
	node = qt_case->devices[0]->name;
	if (!qt_check(qt_bound("iommu") == 1 && mk_gio_units() == 1 && translating(),
		      "the driver is bound and translates") || !find_cards())
		return;
	limits(width);
	translate();
	if (amd)
		qt_check(messages >= 3, "AMDVI-PCI has sent %u messages", messages);
	else if (qt_case->devices[0]->irqs[0].kind)
		qt_check(message_arrived(), "the messages arrived at the local APIC");
	pages();
	domains();
	refused();
	many();
	if (amd)
		event_log();
	else
		fault_overflow();
	hangs();
	rebind();
	leave();
	rebind();
	bad_command();
	other_units();
}

static void vtd(void) { all(39); }
static void vtd48(void) { all(48); }

static void amdvi(void)
{
	unsigned bdf = amd_function(), cap;

	amd = true;
	id3 = 0;
	for (cap = qt_pci_read(bdf, 0x34, 1); cap && qt_pci_read(bdf, cap, 1) != 0xf;
	     cap = qt_pci_read(bdf, cap + 1, 1))
		;
	qt_check(cap && qt_pci_read(bdf, 0xa, 2) == 0x0806, "AMDVI-PCI is an IOMMU, registers at %08x",
		 qt_pci_read(bdf, cap + 4, 4) | qt_pci_read(bdf, cap + 8, 4) << 16);
	all(48);
}

/* No interrupt, and no message to send: the driver looks at the memory itself. */
static void vtd_silent(void)
{
	uint64_t start = qt_now();
	unsigned st, st2;

	node = "dmar0";
	if (!qt_check(mk_gio_units() == 1, "bound without an interrupt") || !find_cards())
		return;
	st = attach(3, EP) | map(3, RW, IOVA, 3 * PAGE, page(0));
	qt_check(st == UDI_OK && qt_now() - start < 100000000 && copies(EP, IOVA, 0, IOVA + 2 * PAGE, 2),
		 "it translates: status %x", st);
	qt_check(stopped(EP, page(2), 2) &&
		 only_fault(VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_WRITE, EP, page(2)),
		 "faults are there for those who ask");
	qt_inject("dmar0", 0, 0x34, 0x10, 1);
	(void)fault();
	st = map(3, RW, GIB, PAGE, 0);
	qt_check(st == UDI_STAT_HW_PROBLEM, "after an error of the queue requests are refused: status %x", st);
	qt_unbind("iommu");
	qt_check(off(), "and unbind switches it off");

	/* A real error. Without an interrupt only the timeout finds it. */
	rebind();
	spoil_queue();
	st = attach(3, EP);
	st2 = map(3, RW, GIB, PAGE, 0);
	qt_check(st == UDI_STAT_TIMEOUT && st2 == UDI_STAT_HW_PROBLEM,
		 "a request ends when the queue has stopped: status %x, then %x", st, st2);
	qt_unbind("iommu");
	qt_check(off() && copies(EP, page(0), 0, page(2), 2), "unbind switches that off too");

	/* An earlier system has left the unit on, with empty tables and an empty
	 * queue of its own: no card reaches memory. */
	memset(qt_ram(page(40), 2 * PAGE), 0, 2 * PAGE);
	qt_write(VTD_RTADDR, 8, QT_LITTLE, page(40));
	qt_write(VTD + 0x18, 4, QT_LITTLE, 0x40000000);
	qt_write(VTD + 0x88, 8, QT_LITTLE, 0);
	qt_write(VTD + 0x90, 8, QT_LITTLE, page(41));
	qt_write(VTD + 0x18, 4, QT_LITTLE, 0x04000000);
	qt_write(VTD + 0x18, 4, QT_LITTLE, 0x84000000);
	qt_check(!off() && stopped(EP, page(2), 2), "an earlier system has left the unit on");
	qt_check(r32(VTD_FSTS) & 2, "and a fault that nobody read");
	rebind();
	qt_check(fault().reason == VIOMMU_FAULT_NONE && !(r32(VTD_FSTS) & 0x73),
		 "that fault is dropped, as it is not the client's");
	st = attach(3, EP) | map(3, RW, IOVA, 3 * PAGE, page(0));
	qt_check(st == UDI_OK && copies(EP, IOVA, 0, IOVA + 2 * PAGE, 2), "a unit that was on is taken over");
	qt_check(stopped(EP, page(2), 2) &&
		 only_fault(VIOMMU_FAULT_MAPPING, VIOMMU_FAULT_WRITE, EP, page(2)), "new faults are reported");
	rejections();
}

static void vtd_no_pass(void)
{
	qt_check(!qt_bound("iommu") && !mk_gio_units() && off(), "a unit without pass-through is refused");
}

#define CARDS	"-device", "edu,bus=pcie.0,addr=5.0,dma_mask=0xffffffffffffffff", \
		"-device", "edu,bus=pcie.0,addr=6.0,dma_mask=0xffffffffffffffff", \
		"-device", "pcie-root-port,id=rp,bus=pcie.0,addr=7.0,chassis=1", \
		"-device", "edu,bus=rp,addr=0.0,dma_mask=0xffffffffffffffff"
#define STOPPED	"the cards write to where they may not"
const struct qt_case qt_cases[] = {
	{ .name = "vtd", .board = &q35, .devices = QT_DEVICES(&vtd_node),
	  .args = QT_LIST("-device", "intel-iommu", CARDS), .run = vtd, .guest_errors = STOPPED,
	  .max_step_us = 10000 },
	{ .name = "vtd48", .board = &q35, .devices = QT_DEVICES(&vtd_node),
	  .args = QT_LIST("-device", "intel-iommu,aw-bits=48,caching-mode=on", CARDS), .run = vtd48,
	  .guest_errors = STOPPED, .max_step_us = 10000 },
	{ .name = "vtd-silent", .board = &q35, .devices = QT_DEVICES(&vtd_silent_node),
	  .args = QT_LIST("-device", "intel-iommu", CARDS), .run = vtd_silent, .guest_errors = STOPPED },
	{ .name = "vtd-no-pass", .board = &q35, .devices = QT_DEVICES(&vtd_node),
	  .args = QT_LIST("-device", "intel-iommu,pt=off"), .run = vtd_no_pass },
	{ .name = "amd", .board = &q35, .devices = QT_DEVICES(&amd_node),
	  .args = QT_LIST("-device", "amd-iommu", CARDS), .run = amdvi, .guest_errors = STOPPED,
	  .max_step_us = 10000 },
	{0}
};
