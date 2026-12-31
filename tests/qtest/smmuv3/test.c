/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The SMMUv3 of the Arm boards "virt" and "sbsa-ref". The endpoints are edu
 * cards on the PCI bus, which the test programs past the driver. */
#include <string.h>
#define UDI_VERSION 0x101
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/arm-virt.h"
#include "mk_gio.h"
#include "../../drivers/udi_vioiommu/viommu_gio.h"

/* ---- the boards -------------------------------------------------------- */

#define VIRT_SMMU	0x09050000
#define SBSA_SMMU	0x60050000
#define PULSES(n)	.irqs = { QT_EDGE(n), QT_EDGE((n) + 1), QT_EDGE((n) + 2), QT_EDGE((n) + 3) }
#define SMMU(address, bytes)	.name = "smmu", .compatible = { "arm,smmu-v3" }, \
				.regs = { { .base = (address), .size = (bytes), .widths = 4 } }

/* events, page requests, the ends of commands, errors */
static const struct qt_device virt_smmu = { SMMU(VIRT_SMMU, 0x20000), PULSES(74) };
static const struct qt_device sbsa_smmu = { SMMU(SBSA_SMMU, 0x20000), PULSES(12) };
static const struct qt_device no_lines = { SMMU(VIRT_SMMU, 0x20000) };
static const struct qt_device one_page = { SMMU(VIRT_SMMU, 0x10000), PULSES(74) };

/* The page tables for the largest request need 16 MiB, with their guards. */
#define VIRT(id, arch, cpu) static const struct qt_board id = { \
	.name = "virt-" arch, .qemu = arch, .machine = "virt,highmem=off,gic-version=2,iommu=smmuv3", \
	.args = QT_LIST("-cpu", cpu), .ram_base = 0x40000000, .ram_size = 64 << 20, \
	.dma_base = 0x41000000, .dma_size = 40 << 20, \
	.intercept = { .path = "/machine/unattached/device[1]" }, .pci = &arm_virt_pci }
VIRT(virt_arm, "arm", "cortex-a15");
VIRT(virt_aarch64, "aarch64", "cortex-a57");

static const struct qt_pci_host sbsa_pci = {
	.name = "ECAM", .read = qt_ecam_read, .write = qt_ecam_write, .config = 0xf0000000,
	.mem = { .cpu = 0x80000000, .bus = 0x80000000, .size = 0x70000000 },
	.io = { .cpu = 0x7fff1000, .bus = 0x1000, .size = 0xf000 },
};
/* All its RAM is above 1 TiB. */
static const struct qt_board sbsa_ref = {
	.name = "sbsa-ref", .qemu = "aarch64", .machine = "sbsa-ref",
	.ram_base = 0x10000000000, .ram_size = 1 << 30, .dma_base = 0x10001000000, .dma_size = 40 << 20,
	.intercept = { .path = "/machine/unattached/device[4]" }, .pci = &sbsa_pci,
};

/* ---- registers --------------------------------------------------------- */

#define IDR0		0x00
#define IDR1		0x04
#define IDR5		0x14
#define CR0		0x20
#define CR0ACK		0x24
#define GBPA		0x44
#define IRQ_CTRL	0x50
#define GERROR		0x60
#define GERRORN		0x64
#define CMDQ_BASE	0x90
#define CMDQ_PROD	0x98
#define STRTAB_BASE_CFG	0x88

#define ALL_ON		0x0d		/* CR0: commands, events, translation */
#define NO_COMMANDS	0x05
#define ABORT		0x00100000u	/* GBPA */

static uint64_t base(void) { return qt_case->devices[0]->regs[0].base; }
static uint32_t reg(unsigned offset) { return (uint32_t)qt_read(base() + offset, 4, QT_LITTLE); }
static void set_reg(unsigned offset, uint32_t v) { qt_write(base() + offset, 4, QT_LITTLE, v); }
static bool stage2(void) { return !(reg(IDR0) & 2); }

/* ---- requests ---------------------------------------------------------- */

#define MS	10000
#define PAGE	4096u
#define MB	(1ull << 20)
#define GB	(1ull << 30)
#define IOVA	0x23456789000ull	/* 42 bits */
#define R	VIOMMU_MAP_READ
#define W	VIOMMU_MAP_WRITE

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

static unsigned attach_flags(uint32_t domain, uint32_t endpoint, uint32_t flags)
{
	uint8_t a[VIOMMU_ATTACH_SIZE];

	put(a, domain, 4);
	put(a + 4, endpoint, 4);
	put(a + 8, flags, 4);
	return mk_gio(0, VIOMMU_OP_ATTACH, 0, a, sizeof a, MS);
}

static unsigned attach(uint32_t domain, uint32_t endpoint) { return attach_flags(domain, endpoint, 0); }

static unsigned detach(uint32_t domain, uint32_t endpoint)
{
	uint8_t a[VIOMMU_DETACH_SIZE];

	put(a, domain, 4);
	put(a + 4, endpoint, 4);
	return mk_gio(0, VIOMMU_OP_DETACH, 0, a, sizeof a, MS);
}

static unsigned map(uint32_t domain, uint32_t flags, uint64_t start, uint64_t size, uint64_t phys)
{
	uint8_t a[VIOMMU_MAP_SIZE];

	put(a, domain, 4);
	put(a + 4, flags, 4);
	put(a + 8, start, 8);
	put(a + 16, start + size - 1, 8);
	put(a + 24, phys, 8);
	return mk_gio(0, VIOMMU_OP_MAP, 0, a, sizeof a, MS);
}

static void unmap_arg(uint8_t a[VIOMMU_UNMAP_SIZE], uint32_t domain, uint64_t start, uint64_t size)
{
	put(a, domain, 4);
	put(a + 4, 0, 4);
	put(a + 8, start, 8);
	put(a + 16, start + size - 1, 8);
}

static unsigned unmap(uint32_t domain, uint64_t start, uint64_t size)
{
	uint8_t a[VIOMMU_UNMAP_SIZE];

	unmap_arg(a, domain, start, size);
	return mk_gio(0, VIOMMU_OP_UNMAP, 0, a, sizeof a, MS);
}

static unsigned bypass(uint32_t on)
{
	uint8_t a[VIOMMU_BYPASS_SIZE];

	put(a, on, 4);
	return mk_gio(0, VIOMMU_OP_BYPASS, 0, a, sizeof a, MS);
}

static uint8_t fault[VIOMMU_FAULT_SIZE];

/* Take the oldest fault and return its reason. */
static uint32_t next_fault(void)
{
	if (mk_gio(0, VIOMMU_OP_FAULT, 0, fault, sizeof fault, MS) != UDI_OK)
		qt_fatal("FAULT failed");
	return (uint32_t)get(fault, 4);
}

static bool fault_is(uint32_t reason, uint32_t flags, uint32_t endpoint, uint64_t address)
{
	bool ok = next_fault() == reason && get(fault + 4, 4) == flags && get(fault + 8, 4) == endpoint &&
		  get(fault + 16, 8) == address;

	if (!ok)
		qt_log("fault %u, flags %x, endpoint %x, address %llx", (unsigned)get(fault, 4),
		       (unsigned)get(fault + 4, 4), (unsigned)get(fault + 8, 4),
		       (unsigned long long)get(fault + 16, 8));
	return ok;
}

#define STOPPED_WRITE	(VIOMMU_FAULT_WRITE | VIOMMU_FAULT_ADDRESS)
#define STOPPED_READ	(VIOMMU_FAULT_READ | VIOMMU_FAULT_ADDRESS)
static bool no_fault(void) { return next_fault() == VIOMMU_FAULT_NONE; }

/* ---- the endpoints and their memory ------------------------------------ */

#define EDU_MEM	0x40000u
#define NEAR	0x28u			/* 00:05.0 */
#define TWIN	0x30u			/* 00:06.0, in the same group of the stream table */
#define FAR	0x100u			/* 01:00.0, behind a port */

static uint64_t page(int i) { return qt_case->board->ram_base + 0x100000 + (uint64_t)i * PAGE; }
static uint8_t *ram(uint64_t phys) { return qt_ram(phys, PAGE); }

static uint64_t bar(uint32_t endpoint)
{
	uint64_t at = qt_pci_read(endpoint, 0x10, 4) & ~0xfu;

	if (qt_pci_read(endpoint, 0, 4) != 0x11e81234 || !at)
		qt_fatal("no edu card at %x", endpoint);
	qt_pci_write(endpoint, 4, 2, 6);
	return at;
}

/* Between the card's buffer and a bus address. It takes 100 ms. */
static void dma(uint32_t endpoint, bool to_ram, uint64_t address, unsigned size)
{
	uint64_t edu = bar(endpoint);

	qt_write(edu + 0x80, 8, QT_LITTLE, to_ram ? EDU_MEM : address);
	qt_write(edu + 0x88, 8, QT_LITTLE, to_ram ? address : EDU_MEM);
	qt_write(edu + 0x90, 8, QT_LITTLE, size);
	qt_write(edu + 0x98, 4, QT_LITTLE, to_ram ? 3 : 1);
	if (!QT_WAIT(!(qt_read(edu + 0x98, 4, QT_LITTLE) & 1), 1000))
		qt_fatal("edu does not finish");
	qt_run(1000);
}

/* New data at from, the card copies them through two bus addresses. Whether
 * they arrived at to, and only there. */
static bool copies(uint32_t endpoint, uint64_t in, uint64_t from, uint64_t out, uint64_t to)
{
	static uint32_t seed = 100;
	uint8_t want[PAGE], *around = qt_ram(to - PAGE, 3 * PAGE);
	unsigned i, same = 0;

	memset(around, 0xee, 3 * PAGE);
	qt_pattern(want, PAGE, seed++);
	memcpy(ram(from), want, PAGE);
	dma(endpoint, false, in, PAGE);
	dma(endpoint, true, out, PAGE);
	for (i = 0; i < PAGE; i++)
		same += around[i] == 0xee && around[PAGE + i] == want[i] && around[2 * PAGE + i] == 0xee;
	return same == PAGE;
}

/* Whether a write to this bus address does not reach the page. QEMU splits what
 * it cannot translate into words, with a fault for each: this is one. */
static bool stopped(uint32_t endpoint, uint64_t out, uint64_t to)
{
	unsigned i, same = 0;
	uint8_t *p = ram(to);

	memset(p, 0x5a, PAGE);
	dma(endpoint, true, out, 4);
	for (i = 0; i < PAGE; i++)
		same += p[i] == 0x5a;
	return same == PAGE;
}

/* ---- the cases --------------------------------------------------------- */

static void bound(void)
{
	uint8_t g[VIOMMU_GEOMETRY_SIZE];
	unsigned st;

	if (!qt_check(qt_bound("smmuv3") == 1 && mk_gio_units() == 1, "the driver and its client are bound"))
		qt_fatal("nothing to test");
	st = mk_gio(0, VIOMMU_OP_GEOMETRY, 0, g, sizeof g, MS);
	qt_check(st == UDI_OK && get(g, 8) == 0x40201000 && get(g + 8, 8) == 0 &&
		 get(g + 16, 8) == (stage2() ? 1ull << 44 : 1ull << 48) - 1 && get(g + 24, 4) == 0 &&
		 get(g + 28, 4) == 0xffffffff && get(g + 36, 4) == 1 &&
		 get(g + 32, 4) == (VIOMMU_CAN_MAP | VIOMMU_CAN_MMIO | VIOMMU_CAN_BYPASS),
		 "geometry of stage %d, last address %llx", stage2() ? 2 : 1, (unsigned long long)get(g + 16, 8));
	qt_check(reg(CR0ACK) == ALL_ON && reg(IRQ_CTRL) == 5, "the SMMU is on: %x", reg(CR0ACK));
}

static void translate(void)
{
	unsigned st, events, code = 0;
	unsigned long interrupts;

	qt_check(copies(NEAR, page(0), page(0), page(4), page(4)), "a card that is not attached reaches all memory");
	st = attach(3, NEAR);
	if (st == UDI_OK)
		st = map(3, R, IOVA, PAGE, page(0));
	if (st == UDI_OK)
		st = map(3, R | W, IOVA + PAGE, PAGE, page(qt_fault("other-page") ? 7 : 4));
	qt_check(st == UDI_OK, "attached with two mappings, status %x", st);
	qt_check(copies(NEAR, IOVA, page(0), IOVA + PAGE, page(4)), "it copies between the mapped pages only");
	qt_check(no_fault(), "without a fault");

	interrupts = qt_interrupts("smmu");
	events = mk_gio_events(0, NULL);
	qt_check(stopped(NEAR, IOVA, page(0)), "a write to the read-only page is stopped");
	events = mk_gio_events(0, &code) - events;
	interrupts = qt_interrupts("smmu") - interrupts;
	qt_check(events == 1 && code == VIOMMU_EVENT_FAULT && interrupts >= 1, "%u event(s) after %lu interrupt(s)",
		 events, interrupts);
	qt_check(fault_is(VIOMMU_FAULT_MAPPING, STOPPED_WRITE, NEAR, IOVA) && no_fault(), "and reported once");
	qt_check(stopped(NEAR, page(4), page(4)) &&
		 fault_is(VIOMMU_FAULT_MAPPING, STOPPED_WRITE, NEAR, page(4)), "the old addresses are gone");
	dma(NEAR, false, IOVA + 5 * PAGE, 4);
	qt_check(fault_is(VIOMMU_FAULT_MAPPING, STOPPED_READ, NEAR, IOVA + 5 * PAGE), "a read is reported as one");

	/* The SMMU has cached this page by now. */
	st = unmap(3, IOVA + PAGE, PAGE);
	qt_check(st == UDI_OK && stopped(NEAR, IOVA + PAGE, page(4)) &&
		 fault_is(VIOMMU_FAULT_MAPPING, STOPPED_WRITE, NEAR, IOVA + PAGE), "unmapped, status %x", st);
	st = map(3, R | W, IOVA + PAGE, PAGE, page(8));
	qt_check(st == UDI_OK && copies(NEAR, IOVA, page(0), IOVA + PAGE, page(8)), "mapped to another page");

	/* Only stage 2 has pages that cannot be read. */
	st = map(3, W, IOVA + 2 * PAGE, PAGE, page(12));
	dma(NEAR, false, IOVA + 2 * PAGE, 4);
	qt_check(st == UDI_OK && copies(NEAR, IOVA, page(0), IOVA + 2 * PAGE, page(12)) &&
		 (stage2() ? fault_is(VIOMMU_FAULT_MAPPING, STOPPED_READ, NEAR, IOVA + 2 * PAGE) : no_fault()),
		 "a page to write to %s", stage2() ? "cannot be read" : "can be read as well");
	st = map(3, R | W | VIOMMU_MAP_MMIO, IOVA + 3 * PAGE, PAGE, page(16));
	qt_check(st == UDI_OK && copies(NEAR, IOVA, page(0), IOVA + 3 * PAGE, page(16)), "a mapping as registers");
}

/* Blocks of 2 MiB and 1 GiB, many pages, and ranges that hit parts of them. */
static void sizes(void)
{
	uint64_t ram_base = qt_case->board->ram_base, iova = 5 * GB, big = 9 * GB;
	unsigned long before;
	unsigned st, st2;

	/* one table, for this GiB */
	before = qt_dma_in_use();
	st = map(3, R | W, iova, 4 * MB, ram_base + 4 * MB);
	qt_check(st == UDI_OK && qt_dma_in_use() - before <= 2 * (PAGE + 64) &&
		 copies(NEAR, iova + 3 * PAGE, ram_base + 4 * MB + 3 * PAGE, iova + 4 * MB - 2 * PAGE,
			ram_base + 8 * MB - 2 * PAGE), "two blocks of 2 MiB, %lu bytes of tables",
		 qt_dma_in_use() - before);
	st = unmap(3, iova, 2 * MB);
	st2 = unmap(3, iova + PAGE, 4 * MB - PAGE);
	qt_check(st == VIOMMU_STAT(VIOMMU_S_RANGE) && st2 == st, "half of it is not unmapped: %x and %x", st, st2);
	st = unmap(3, iova, PAGE);
	qt_check(st == VIOMMU_STAT(VIOMMU_S_RANGE) && copies(NEAR, iova, ram_base + 4 * MB, iova + 3 * MB,
							      ram_base + 7 * MB), "nor a page of a block: %x", st);
	st = unmap(3, iova - 4 * PAGE, 8 * MB);
	qt_check(st == UDI_OK && stopped(NEAR, iova + 3 * MB, ram_base + 7 * MB) &&
		 fault_is(VIOMMU_FAULT_MAPPING, STOPPED_WRITE, NEAR, iova + 3 * MB), "all of it is: %x", st);

	before = qt_dma_in_use();
	st = map(3, R | W, big, GB, ram_base);
	qt_check(st == UDI_OK && qt_dma_in_use() - before <= PAGE + 64 &&
		 copies(NEAR, big + 0x100000, page(0), big + 0x104000, page(4)), "a block of 1 GiB");
	st = unmap(3, big, GB);
	qt_check(st == UDI_OK && stopped(NEAR, big + 0x104000, page(4)) && !no_fault(), "is unmapped: %x", st);

	/* Nothing but pages, over the end of a table: the offsets differ. */
	st = map(3, R | W, iova + 2 * MB - 300 * PAGE, 900 * PAGE, ram_base + 4 * MB + PAGE);
	qt_check(st == UDI_OK && copies(NEAR, iova + 2 * MB - 300 * PAGE, ram_base + 4 * MB + PAGE,
					iova + 2 * MB + 599 * PAGE, ram_base + 4 * MB + 900 * PAGE),
		 "900 pages, status %x", st);
	st = unmap(3, iova, GB);
	qt_check(st == UDI_OK && stopped(NEAR, iova + 2 * MB + 599 * PAGE, ram_base + 4 * MB + 900 * PAGE) &&
		 !no_fault(), "are unmapped with a larger range, status %x", st);

	/* More page tables than the driver allows: it takes everything back. */
	before = qt_dma_in_use();
	st = map(3, R | W, 32 * GB, 16 * GB, PAGE);
	qt_check(st == VIOMMU_STAT(VIOMMU_S_NOMEM) && qt_dma_in_use() == before,
		 "16 GiB in pages are too much, and their tables are freed: %x", st);
	st = unmap(3, 32 * GB, PAGE);
	st2 = map(3, R | W, 32 * GB, 2 * MB, ram_base + 4 * MB) | unmap(3, 32 * GB, 2 * MB);
	qt_check(st == UDI_OK && st2 == UDI_OK && qt_dma_in_use() == before, "nothing of them is left: %x and %x", st,
		 st2);
	qt_check(stopped(NEAR, 32 * GB + ram_base % GB, page(0)) && !no_fault(), "the card cannot use them");
	qt_check(copies(NEAR, IOVA, page(0), IOVA + PAGE, page(8)) && no_fault(), "the other mappings still work");
}

static void domains(void)
{
	unsigned long with;
	unsigned st;

	st = attach(4, TWIN) | attach(3, FAR);
	if (st == UDI_OK)
		st = map(4, R | W, IOVA, 4 * PAGE, page(20));
	qt_check(st == UDI_OK && copies(TWIN, IOVA, page(20), IOVA + 3 * PAGE, page(23)) &&
		 copies(NEAR, IOVA, page(0), IOVA + PAGE, page(8)), "two domains with the same addresses, status %x", st);
	qt_check(copies(FAR, IOVA, page(0), IOVA + PAGE, page(8)), "two cards in one domain, one behind a port");
	st = detach(3, NEAR);
	qt_check(st == UDI_OK && copies(NEAR, page(0), page(0), page(4), page(4)) &&
		 copies(FAR, IOVA, page(0), IOVA + PAGE, page(8)), "the first leaves, status %x", st);
	st = attach(3, NEAR);
	qt_check(st == UDI_OK && copies(NEAR, IOVA, page(0), IOVA + PAGE, page(8)), "and comes back, status %x", st);

	with = qt_dma_in_use();
	st = attach(4, FAR) | attach(4, NEAR);
	qt_check(st == UDI_OK && copies(NEAR, IOVA, page(20), IOVA + 3 * PAGE, page(23)) &&
		 copies(FAR, IOVA, page(20), IOVA + 3 * PAGE, page(23)), "both move to the other domain, status %x", st);
	qt_check(map(3, R, IOVA, PAGE, page(0)) == VIOMMU_STAT(VIOMMU_S_NOENT) && qt_dma_in_use() + 4 * PAGE <= with,
		 "the empty domain has ended: %lu bytes, then %lu", with, qt_dma_in_use());
	/* The driver gives it the tag of the old one. The SMMU has cached a page
	 * of that, to which the card could write. */
	st = attach(3, NEAR);
	qt_check(st == UDI_OK && stopped(NEAR, IOVA + PAGE, page(8)) &&
		 fault_is(VIOMMU_FAULT_MAPPING, STOPPED_WRITE, NEAR, IOVA + PAGE),
		 "a new one with its number is empty");
	qt_check(no_fault(), "no other faults");
}

static void unattached(void)
{
	uint64_t iova = page(4);
	unsigned st;

	st = bypass(0) | detach(3, NEAR);
	qt_check(st == UDI_OK && stopped(NEAR, iova, page(4)) && fault_is(VIOMMU_FAULT_DOMAIN, 0, NEAR, 0),
		 "without bypass a card in no domain is stopped, status %x", st);
	qt_check(copies(TWIN, IOVA, page(20), IOVA + 3 * PAGE, page(23)) && no_fault(), "the others go on");
	st = attach_flags(9, NEAR, VIOMMU_ATTACH_BYPASS);
	qt_check(st == UDI_OK && copies(NEAR, page(0), page(0), iova, page(4)), "a domain with bypass, status %x", st);
	qt_check(map(9, R, IOVA, PAGE, page(0)) == VIOMMU_STAT(VIOMMU_S_INVAL) &&
		 attach(9, TWIN) == VIOMMU_STAT(VIOMMU_S_INVAL), "has no mappings");
	st = detach(9, NEAR) | detach(4, FAR);
	qt_check(st == UDI_OK && stopped(FAR, iova, page(4)) && fault_is(VIOMMU_FAULT_DOMAIN, 0, FAR, 0),
		 "a card behind the port, status %x", st);
	st = bypass(1);
	qt_check(st == UDI_OK && copies(NEAR, page(0), page(0), iova, page(4)) &&
		 copies(FAR, page(0), page(0), iova, page(4)) &&
		 copies(TWIN, IOVA, page(20), IOVA + 3 * PAGE, page(23)), "with bypass again, status %x", st);
	st = detach(4, TWIN);
	qt_check(st == UDI_OK && copies(TWIN, page(0), page(0), iova, page(4)) && no_fault(), "nobody is attached");
}

static void refusals(void)
{
	uint8_t a[VIOMMU_MAP_SIZE] = { 0 };
	uint64_t last = stage2() ? 1ull << 44 : 1ull << 48;
	uint32_t prod;
	unsigned i, wrong = 0;

	if (attach(5, NEAR) || map(5, R | W, IOVA, 4 * PAGE, page(0)))
		qt_fatal("cannot start");
	prod = reg(CMDQ_PROD);
	const struct { unsigned got, want; } answers[] = {
		{ map(5, R, IOVA + 3 * PAGE, PAGE, page(0)), VIOMMU_STAT(VIOMMU_S_INVAL) },
		{ map(5, R, IOVA - PAGE, 2 * PAGE, page(0)), VIOMMU_STAT(VIOMMU_S_INVAL) },
		{ unmap(5, IOVA, 3 * PAGE), VIOMMU_STAT(VIOMMU_S_RANGE) },
		{ unmap(5, IOVA + PAGE, 3 * PAGE), VIOMMU_STAT(VIOMMU_S_RANGE) },
		{ unmap(5, IOVA + 4 * PAGE, PAGE), UDI_OK },
		{ map(6, R, IOVA, PAGE, page(0)), VIOMMU_STAT(VIOMMU_S_NOENT) },
		{ unmap(6, IOVA, PAGE), VIOMMU_STAT(VIOMMU_S_NOENT) },
		{ detach(6, NEAR), VIOMMU_STAT(VIOMMU_S_NOENT) },
		{ detach(5, TWIN), VIOMMU_STAT(VIOMMU_S_INVAL) },
		{ attach(5, NEAR), UDI_OK },
		{ attach_flags(5, TWIN, VIOMMU_ATTACH_BYPASS), VIOMMU_STAT(VIOMMU_S_INVAL) },
		{ attach(5, 0x10000), VIOMMU_STAT(VIOMMU_S_NOENT) },
		{ attach(5, 0xffffffff), VIOMMU_STAT(VIOMMU_S_NOENT) },
		{ attach_flags(5, NEAR, 2), UDI_STAT_NOT_SUPPORTED },
		{ map(5, 8, 0, PAGE, 0), UDI_STAT_NOT_SUPPORTED },
		{ map(5, 0, 0, PAGE, 0), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, 0, 0, 0), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, 1, PAGE, 0), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, 0, PAGE - 1, 0), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, 0, PAGE, 0x800), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, last, PAGE, 0), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, last - PAGE, 2 * PAGE, 0), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, 0, PAGE, 1ull << 44), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, 0, 2 * PAGE, (1ull << 44) - PAGE), UDI_STAT_NOT_UNDERSTOOD },
		{ map(5, R, 0, 2 * PAGE, 0ull - PAGE), UDI_STAT_NOT_UNDERSTOOD },
		{ bypass(2), UDI_STAT_NOT_UNDERSTOOD },
		{ mk_gio(0, VIOMMU_OP_MAP, 0, a, sizeof a - 1, MS), UDI_STAT_NOT_UNDERSTOOD },
		{ mk_gio(0, VIOMMU_OP_FAULT, 0, a, 8, MS), UDI_STAT_NOT_UNDERSTOOD },
		{ mk_gio(0, VIOMMU_OP_GEOMETRY, 0, NULL, 0, MS), UDI_STAT_NOT_UNDERSTOOD },
		{ mk_gio(0, VIOMMU_OP_PROBE, 0, a, VIOMMU_PROBE_SIZE(1), MS), UDI_STAT_NOT_SUPPORTED },
		{ mk_gio(0, UDI_GIO_OP_READ, 0, a, 4, MS), UDI_STAT_NOT_SUPPORTED },
	};

	for (i = 0; i < sizeof answers / sizeof answers[0]; i++)
		if (answers[i].got != answers[i].want) {
			qt_log("answer %u is %x, not %x", i, answers[i].got, answers[i].want);
			wrong++;
		}
	qt_check(!wrong && reg(CMDQ_PROD) == prod, "%u of %u wrong requests got a wrong answer, none a command",
		 wrong, i);
	/* the highest addresses */
	i = map(5, R | W, last - PAGE, PAGE, page(4)) | map(5, R, 0, PAGE, (1ull << 44) - PAGE);
	qt_check(i == UDI_OK && copies(NEAR, IOVA, page(0), last - PAGE, page(4)), "the last page works, status %x", i);
}

static void many_domains(void)
{
	uint32_t n = 0;
	unsigned st, bad = 0;

	/* The numbers of endpoints that do not exist will do. */
	while ((st = attach(1000 + n, 0x800 + n)) == UDI_OK && n < 100)
		n++;
	qt_check(n == 63 && st == VIOMMU_STAT(VIOMMU_S_NOMEM), "%u more domains, then %x", n, st);
	while (n-- > 0)
		bad += detach(1000 + n, 0x800 + n) != UDI_OK;
	st = attach(1000, 0x800) | detach(1000, 0x800);
	qt_check(!bad && st == UDI_OK, "and all can end, status %x", st);
}

/* The client keeps the first faults and learns how many it missed. */
static void many_faults(void)
{
	unsigned i, bad = 0;

	qt_hold_interrupts(true);
	for (i = 0; i < 20; i++)
		dma(NEAR, true, 0x10000 + i * PAGE, 4);
	qt_hold_interrupts(false);
	for (i = 0; i < 16; i++)
		bad += !fault_is(VIOMMU_FAULT_MAPPING, STOPPED_WRITE, NEAR, 0x10000 + i * PAGE) ||
		       get(fault + 12, 4) != (i == 15 ? 4 : 0);
	qt_check(!bad && no_fault(), "the first 16 of 20 faults, %u are wrong", bad);

	/* 1024 at once, for a queue of 128. The SMMU reports an error as well. */
	dma(NEAR, true, 0x10000, PAGE);
	for (i = bad = 0; i < 16; i++)
		bad += !fault_is(VIOMMU_FAULT_MAPPING, STOPPED_WRITE, NEAR, 0x10000 + i * 4);
	qt_check(!bad && get(fault + 12, 4) == 128 - 16 + 1 && no_fault() && reg(GERROR) == reg(GERRORN) &&
		 reg(GERROR) & 4, "a flood of them: %u are wrong, %u were lost", bad, (unsigned)get(fault + 12, 4));
	i = map(5, R | W, 0x10000, PAGE, page(8));
	qt_check(i == UDI_OK && copies(NEAR, IOVA, page(0), 0x10000, page(8)) && no_fault(), "then it goes on");
}

static void leave(void)
{
	unsigned st;

	/* The SMMU knows by now that this card may pass. */
	qt_check(copies(TWIN, page(0), page(0), page(4), page(4)), "a card in no domain");
	st = bypass(0);
	qt_check(st == UDI_OK && stopped(TWIN, page(4), page(4)) && fault_is(VIOMMU_FAULT_DOMAIN, 0, TWIN, 0),
		 "is stopped, status %x", st);
	qt_unbind("smmuv3");
	qt_check(!reg(CR0ACK) && !reg(IRQ_CTRL) && reg(GBPA) & ABORT &&
		 stopped(NEAR, page(4), page(4)), "off, and cards stay stopped");
	qt_rescan();
	QT_WAIT(mk_gio_units() == 1, 1000);
	st = bypass(1);
	qt_check(st == UDI_OK && copies(NEAR, page(0), page(0), page(4), page(4)), "bound again, status %x", st);
	qt_unbind("smmuv3");
	qt_check(!(reg(GBPA) & ABORT) && copies(NEAR, page(0), page(0), page(4), page(4)), "off, and cards pass");
}

static void whole(void)
{
	bound();
	translate();
	sizes();
	domains();
	unattached();
	refusals();
	many_domains();
	many_faults();
	leave();
}

/* ---- errors ------------------------------------------------------------ */

static void bind_again(void)
{
	qt_rescan();
	QT_WAIT(mk_gio_units() == 1, 3000);
	if (mk_gio_units() != 1 || qt_injections_left())
		qt_fatal("not bound");
}

#define SLOTS	10
static uint8_t slot_arg[SLOTS][VIOMMU_UNMAP_SIZE];

/* Send an UNMAP while the SMMU does not take commands. */
static void start_unmap(int slot, uint32_t domain, uint64_t iova)
{
	unmap_arg(slot_arg[slot], domain, iova, PAGE);
	if (mk_gio_start(0, slot, VIOMMU_OP_UNMAP, 0, slot_arg[slot], VIOMMU_UNMAP_SIZE))
		qt_fatal("not sent");
	qt_run(200);
}

/* Wait for it. The time is in us. */
static unsigned wait_unmap(int slot, unsigned *us)
{
	unsigned st = MK_GIO_TIMEOUT;
	unsigned long actual;
	uint64_t start = qt_now();

	QT_WAIT(mk_gio_done(0, slot, &st, &actual), MS);
	if (us != NULL)
		*us = (unsigned)((qt_now() - start) / 1000);
	return st;
}

/* A page that the SMMU has cached. */
static void prepare_page(void)
{
	if (attach(3, NEAR) || map(3, R | W, IOVA, PAGE, page(4)))
		qt_fatal("cannot start");
	dma(NEAR, true, IOVA, PAGE);
	if (!no_fault())
		qt_fatal("the page does not work");
}

static void late_commands(void)
{
	unsigned st, us;

	prepare_page();
	set_reg(CR0, NO_COMMANDS);
	start_unmap(0, 3, IOVA);
	set_reg(CR0, ALL_ON);
	st = wait_unmap(0, &us);
	qt_check(st == UDI_OK && us < 5000, "an interrupt ends a command: status %x after %u us", st, us);
	qt_hold_interrupts(true);
	st = map(3, R | W, IOVA, PAGE, page(4));
	set_reg(CR0, NO_COMMANDS);
	start_unmap(0, 3, IOVA);
	set_reg(CR0, ALL_ON);
	st |= wait_unmap(0, &us);
	qt_check(st == UDI_OK && us > 20000 && us < 150000, "or else the timer: status %x after %u us", st, us);
	qt_hold_interrupts(false);
	qt_run(1000);
}

/* One request runs and eight wait. */
static void busy(void)
{
	unsigned st = 0, last = 0, i, bad = 0;
	unsigned long actual;

	if (map(3, R | W, IOVA, PAGE, page(4)))
		qt_fatal("cannot map");
	set_reg(CR0, NO_COMMANDS);
	for (i = 0; i < SLOTS; i++)
		start_unmap((int)i, 3, IOVA);
	i = (unsigned)mk_gio_done(0, SLOTS - 1, &last, &actual);
	set_reg(CR0, ALL_ON);
	for (st = 0; st < SLOTS - 1; st++)
		bad += wait_unmap((int)st, NULL) != UDI_OK;
	qt_check(i && last == UDI_STAT_BUSY && !bad, "nine requests at once, the tenth is refused: %x", last);
}

/* The command is damaged in memory. The SMMU stops at it. */
static void bad_command(void)
{
	uint32_t prod;
	uint64_t queue;
	unsigned st;

	st = map(3, R | W, IOVA, PAGE, page(4));
	dma(NEAR, true, IOVA, PAGE);
	prod = reg(CMDQ_PROD);
	queue = ((uint64_t)reg(CMDQ_BASE + 4) << 32 | reg(CMDQ_BASE)) & 0xfffffffff000ull;
	set_reg(CR0, NO_COMMANDS);
	start_unmap(0, 3, IOVA);
	*(uint8_t *)qt_ram(queue + (prod & 0xff) * 16, 1) = 0xff;
	set_reg(CR0, ALL_ON);
	st |= wait_unmap(0, NULL);
	qt_check(st == UDI_OK && reg(GERROR) & 1, "an illegal command is replaced: status %x, errors %x", st,
		 reg(GERROR));
	qt_check(stopped(NEAR, IOVA, page(4)) && !no_fault(), "and sent again: the page is not cached");
}

/* The queue is out of the SMMU's reach. */
static void lost_queue(void)
{
	uint8_t g[VIOMMU_GEOMETRY_SIZE];
	uint32_t base_hi = reg(CMDQ_BASE + 4);
	unsigned st, st2;

	st = map(3, R | W, IOVA, PAGE, page(4));
	set_reg(CMDQ_BASE + 4, 0x40000f00);
	st |= unmap(3, IOVA, PAGE);
	st2 = attach(3, TWIN);
	qt_check(st == UDI_STAT_HW_PROBLEM && st2 == UDI_STAT_HW_PROBLEM, "commands cannot be read: %x and %x", st, st2);
	st = mk_gio(0, VIOMMU_OP_GEOMETRY, 0, g, sizeof g, MS);
	qt_check(st == UDI_OK && no_fault(), "the driver still answers");
	set_reg(CMDQ_BASE + 4, base_hi);
	qt_unbind("smmuv3");
	qt_check(!reg(CR0ACK), "the SMMU is off");
}

static void timeouts(void)
{
	unsigned st, st2, us;

	bind_again();
	prepare_page();
	set_reg(CR0, NO_COMMANDS);
	start_unmap(0, 3, IOVA);
	st = wait_unmap(0, &us);
	st2 = attach(3, TWIN);
	qt_check(st == UDI_STAT_TIMEOUT && us > 4900000 && us < 5400000 && st2 == UDI_STAT_HW_PROBLEM,
		 "no answer: %x after %u ms, then %x", st, us / 1000, st2);
	qt_unbind("smmuv3");

	bind_again();
	prepare_page();
	set_reg(CR0, NO_COMMANDS);
	start_unmap(0, 3, IOVA);
	start_unmap(1, 3, IOVA);
	start_unmap(2, 3, IOVA);
	qt_check(!mk_gio_done(0, 0, &st, &(unsigned long){ 0 }), "a request waits");
	qt_unbind_start("smmuv3");
	qt_check(QT_WAIT(qt_unbound(), 1000), "unbound with three requests outstanding");
	qt_check(!qt_bound("smmuv3") && !reg(CR0ACK), "the SMMU is off");
}

/* A card writes after the SMMU was switched on, and before there is a client:
 * the driver waits 5 ms for the acknowledgement. */
static void early_fault(void)
{
	uint64_t edu = bar(NEAR);
	unsigned events, code = 0;

	(void)bypass(0);
	qt_unbind("smmuv3");
	/* nobody's tables, so all cards are stopped */
	set_reg(CR0, ALL_ON);
	qt_write(edu + 0x80, 8, QT_LITTLE, EDU_MEM);
	qt_write(edu + 0x88, 8, QT_LITTLE, page(4));
	qt_write(edu + 0x90, 8, QT_LITTLE, 4);
	qt_write(edu + 0x98, 4, QT_LITTLE, 3);
	qt_run(98000);
	qt_inject("smmu", 0, CR0ACK, 0x0c, 5);
	qt_inject_skip(6);
	bind_again();
	events = mk_gio_events(0, NULL);
	(void)detach(77, NEAR);
	qt_run(1000);
	events = mk_gio_events(0, &code) - events;
	qt_check(!(qt_read(edu + 0x98, 4, QT_LITTLE) & 1) && events == 1 && code == VIOMMU_EVENT_FAULT,
		 "a new client hears of an earlier fault: %u event(s)", events);
	qt_check(fault_is(VIOMMU_FAULT_DOMAIN, 0, NEAR, 0) && no_fault(), "and reads it");
	(void)bypass(1);
}

static void odd_registers(void)
{
	unsigned st, st2;

	bind_again();
	prepare_page();
	qt_inject("smmu", 0, GERROR, 0x100 ^ reg(GERROR), 1);
	st = unmap(3, IOVA, PAGE);
	st2 = attach(3, TWIN);
	qt_check(st == UDI_STAT_HW_PROBLEM && st2 == UDI_STAT_HW_PROBLEM, "service failure mode: %x and %x", st, st2);
	qt_unbind("smmuv3");

	bind_again();
	prepare_page();
	qt_inject("smmu", 0, GERROR, 0xffffffff, 1);
	st = unmap(3, IOVA, PAGE);
	st2 = attach(3, TWIN);
	qt_check(st == UDI_STAT_NOT_RESPONDING && st2 == st, "it is gone: %x and %x", st, st2);
	qt_unbind("smmuv3");
	qt_check(!reg(CR0ACK), "it answers again, and is switched off before its tables are freed");
	/* as firmware might leave it */
	set_reg(CR0, ALL_ON);
	bind_again();
	qt_check(stopped(NEAR, page(4), page(4)) && fault_is(VIOMMU_FAULT_DOMAIN, 0, NEAR, 0),
		 "after somebody else's tables all cards are stopped");
	st = attach(3, NEAR) | map(3, R | W, IOVA, 4 * PAGE, page(0));
	qt_check(st == UDI_OK && copies(NEAR, IOVA, page(0), IOVA + 3 * PAGE, page(3)), "and work once attached: %x", st);
	early_fault();
	qt_unbind("smmuv3");
}

static void refused(void)
{
	uint32_t id0 = reg(IDR0), id1 = reg(IDR1), id5 = reg(IDR5);
	const struct { uint32_t reg, value; const char *what; } odd[] = {
		{ IDR0, 0xffffffff, "nothing there" },
		{ IDR0, id0 & ~3u, "no translation" },
		{ IDR0, (id0 & ~0xcu) | 4, "AArch32 tables only" },
		{ IDR0, id0 | 0x600000, "big-endian tables only" },
		{ IDR0, (id0 & ~0x3000000u) | 0x2000000, "it always stalls" },
		{ IDR0, id0 & ~0x18000000u, "a linear table for 64 Ki endpoints" },
		{ IDR1, id1 | 0x20000000, "queues at preset addresses" },
		{ IDR1, id1 & ~0x3e00000u, "a queue of one command" },
		{ IDR5, id5 & ~0x10u, "no pages of 4 KiB" },
		{ IDR5, id5 | 7, "an unknown address size" },
	};
	unsigned i, bad = 0;

	for (i = 0; i < sizeof odd / sizeof odd[0]; i++) {
		qt_inject("smmu", 0, odd[i].reg, odd[i].value, 1);
		qt_rescan();
		qt_run(2000);
		if (qt_injections_left() || qt_bound("smmuv3") || mk_gio_units() || reg(CR0ACK)) {
			qt_log("bound with %s", odd[i].what);
			bad++;
		}
	}
	qt_check(!bad, "%u of %u unsuitable devices were bound", bad, i);

	/* It never acknowledges that it is off. */
	qt_inject("smmu", 0, CR0ACK, ALL_ON, 1000);
	qt_rescan();
	QT_WAIT(!qt_injections_left(), 3000);
	qt_run(5000);
	qt_check(!qt_injections_left() && !qt_bound("smmuv3"), "nor one that does not react");
	/* Nor that it takes commands, reports events, or is on. */
	for (i = bad = 0; i < 3; i++) {
		static const unsigned accesses[] = { 2, 3, 5 };

		qt_inject("smmu", 0, CR0ACK, 0x10, 1000);
		qt_inject_skip(accesses[i]);
		qt_rescan();
		QT_WAIT(!qt_injections_left(), 3000);
		qt_run(5000);
		bad += qt_injections_left() || qt_bound("smmuv3") || reg(CR0ACK);
	}
	qt_check(!bad, "nor one that stops halfway");
	/* It does so slowly. */
	qt_inject("smmu", 0, CR0ACK, ALL_ON, 5);
	bind_again();
	qt_check(qt_bound("smmuv3") == 1, "a slow one is");
	qt_unbind("smmuv3");
}

static void errors(void)
{
	bound();
	late_commands();
	busy();
	bad_command();
	lost_queue();
	timeouts();
	odd_registers();
	refused();
}

/* ---- other configurations ---------------------------------------------- */

/* Bind to a device that says this about itself. */
static void bind_as(uint32_t id0, uint32_t id1, uint32_t id5)
{
	uint32_t near = (uint32_t)bar(NEAR), twin = (uint32_t)bar(TWIN);

	qt_unbind("smmuv3");
	/* QEMU keeps the two levels of the stream table until a reset. */
	(void)qt_qmp("{\"execute\": \"system_reset\"}");
	qt_run(1000);
	qt_pci_write(NEAR, 0x10, 4, near);
	qt_pci_write(TWIN, 0x10, 4, twin);
	qt_inject("smmu", 0, IDR0, id0, 1);
	qt_inject_also("smmu", 0, IDR1, id1, 1);
	qt_inject_also("smmu", 0, IDR5, id5, 1);
	bind_again();
}

static uint64_t last_address(void)
{
	uint8_t g[VIOMMU_GEOMETRY_SIZE];

	if (mk_gio(0, VIOMMU_OP_GEOMETRY, 0, g, sizeof g, MS) != UDI_OK)
		qt_fatal("no geometry");
	return get(g + 16, 8);
}

/* Both cards through two mappings at the end of the address space. */
static void ends(const char *what)
{
	uint64_t last = last_address();
	unsigned st, i;

	st = attach(3, NEAR) | attach(4, TWIN);
	st |= map(3, R | W, last + 1 - 4 * PAGE, 4 * PAGE, page(0)) | map(4, R | W, last + 1 - 4 * PAGE, 4 * PAGE, page(8));
	qt_check(st == UDI_OK && copies(NEAR, last + 1 - 4 * PAGE, page(0), last + 1 - PAGE, page(3)) &&
		 copies(TWIN, last + 1 - 4 * PAGE, page(8), last + 1 - PAGE, page(11)),
		 "%s: status %x, last address %llx", what, st, (unsigned long long)last);
	/* few single pages, then a number that a short queue does not hold */
	for (i = 1; i <= 8; i += 7) {
		st = map(3, R | W, 0, i * PAGE, page(16));
		dma(NEAR, true, (i - 1) * PAGE, PAGE);
		st |= unmap(3, 0, i * PAGE);
		qt_check(st == UDI_OK && no_fault() && stopped(NEAR, (i - 1) * PAGE, page(16 + (int)i - 1)) &&
			 !no_fault(), "%s: %u page(s) mapped and unmapped, status %x", what, i, st);
	}
}

static void small(void)
{
	uint32_t id0 = reg(IDR0), id1 = reg(IDR1), id5 = reg(IDR5);
	unsigned i, lost = 0, n = 0, st;

	bound();
	/* 64 endpoints in one level, 4 commands, 2 events */
	bind_as(id0 & ~0x18000000u, (id1 & ~0x3ff003fu) | 2 << 21 | 1 << 16 | 6, id5);
	qt_check(reg(STRTAB_BASE_CFG) == 6 && (reg(CMDQ_BASE) & 31) == 2, "a linear table of 64 entries");
	ends("linear");
	st = attach(3, 64);
	qt_check(st == VIOMMU_STAT(VIOMMU_S_NOENT), "endpoint 64 does not exist: %x", st);
	st = bypass(0);
	qt_check(st == UDI_OK && copies(TWIN, last_address() + 1 - 4 * PAGE, page(8), last_address() + 1 - PAGE,
					page(11)),
		 "without bypass attached cards go on: %x", st);
	qt_hold_interrupts(true);
	for (i = 0; i < 5; i++)
		dma(NEAR, true, 0x10000 + i * PAGE, 4);
	qt_hold_interrupts(false);
	while (next_fault() != VIOMMU_FAULT_NONE) {
		n++;
		lost += (unsigned)get(fault + 12, 4);
	}
	/* QEMU says that events were lost, and not how many. */
	qt_check(n == 2 && lost == 1, "%u faults fit, and %u time(s) some were lost", n, lost);
	st = map(3, R | W, 0x10000, PAGE, page(0));
	qt_check(st == UDI_OK && copies(NEAR, 0x10000, page(0), last_address() + 1 - PAGE, page(3)), "it goes on");

	bind_as(id0 & ~0x10u, id1, id5);
	ends("tables past the caches");
}

static void short_addresses(void)
{
	uint32_t id0 = reg(IDR0), id1 = reg(IDR1), id5 = reg(IDR5) & ~7u;

	bound();
	bind_as(id0, id1, id5 | 2);
	ends("40 bits");
	bind_as(id0, id1, id5 | 1);
	ends("36 bits");
	bind_as(id0, id1, id5);
	ends("32 bits");
	qt_check(map(3, R, 0, PAGE, 1ull << 32) == UDI_STAT_NOT_UNDERSTOOD, "nothing beyond");
}

/* Nobody connected the interrupts. */
static void silent(void)
{
	unsigned st, us;

	qt_check(qt_bound("smmuv3") == 1 && mk_gio_units() == 1, "bound without interrupts");
	prepare_page();
	qt_check(stopped(NEAR, IOVA + PAGE, page(5)) && !mk_gio_events(0, NULL) &&
		 fault_is(VIOMMU_FAULT_MAPPING, STOPPED_WRITE, NEAR, IOVA + PAGE), "a client that asks finds the fault");
	set_reg(CR0, NO_COMMANDS);
	start_unmap(0, 3, IOVA);
	set_reg(CR0, ALL_ON);
	st = wait_unmap(0, &us);
	qt_check(st == UDI_OK && us < 150000, "the timer ends a command: status %x after %u us", st, us);
	qt_unbind("smmuv3");
}

static void half(void)
{
	qt_check(!qt_bound("smmuv3") && !reg(CR0ACK), "a device with one page of registers is refused");
}

#define EDU(id, bus, at)	"-device", "edu,id=" id ",bus=" bus ",addr=" at ",dma_mask=0xffffffffffffffff"
#define CARDS	"-device", "pcie-root-port,id=bridge,bus=pcie.0,addr=4.0,chassis=1", \
		EDU("near", "pcie.0", "5.0"), EDU("twin", "pcie.0", "6.0"), EDU("far", "bridge", "0.0")
#define STAGE2	"-global", "arm-smmuv3.stage=2"
#define CASE(id, on, device, why, function, ...) { .name = id, .board = &on, .devices = QT_DEVICES(&device), \
	.args = QT_LIST(CARDS, ##__VA_ARGS__), .run = function, .guest_errors = why }
#define STOPPED	"the cards use addresses that are not mapped"
const struct qt_case qt_cases[] = {
	CASE("stage1", virt_aarch64, virt_smmu, STOPPED, whole),
	CASE("stage2", virt_aarch64, virt_smmu, STOPPED, whole, STAGE2),
	CASE("arm", virt_arm, virt_smmu, STOPPED, whole),
	CASE("sbsa", sbsa_ref, sbsa_smmu, STOPPED, whole),
	CASE("sbsa-stage2", sbsa_ref, sbsa_smmu, STOPPED, whole, STAGE2),
	CASE("errors", virt_aarch64, virt_smmu, "the test damages a command", errors),
	CASE("small", virt_aarch64, virt_smmu, STOPPED, small),
	CASE("short-addresses", virt_aarch64, virt_smmu, STOPPED, short_addresses, STAGE2),
	CASE("no-lines", virt_aarch64, no_lines, STOPPED, silent),
	CASE("one-page", virt_aarch64, one_page, NULL, half),
	{0}
};
