/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* virtio-iommu-device in a virtio-MMIO slot of the Arm and RISC-V boards
 * "virt". The endpoint is QEMU's edu card on the PCI bus. */
#include <string.h>
#define UDI_VERSION 0x101
#define UDI_GIO_VERSION 0x101
#include <udi.h>
#include "boards/arm-virt.h"
#include "mk_gio.h"
#include "../../drivers/udi_vioiommu/viommu_gio.h"

static const struct qt_device arm_slot = {
	.name = "slot0", .compatible = { "virtio,mmio" },
	.regs = { { .base = 0x0a000000, .size = 0x200 } }, .irqs = { QT_LINE(16) },
};
static const struct qt_device riscv_slot = {
	.name = "slot0", .compatible = { "virtio,mmio" },
	.regs = { { .base = 0x10001000, .size = 0x200 } }, .irqs = { QT_LINE(1) },
};

static const struct qt_pci_host riscv_pci = {
	.name = "ECAM", .read = qt_ecam_read, .write = qt_ecam_write, .config = 0x30000000,
	.mem = { .cpu = 0x40000000, .bus = 0x40000000, .size = 0x40000000 },
	.io = { .cpu = 0x03001000, .bus = 0x1000, .size = 0xf000 },
};
static const struct qt_board riscv_virt = {
	.name = "riscv-virt", .qemu = "riscv64", .machine = "virt",
	.ram_base = 0x80000000, .ram_size = 64 << 20,
	.intercept = { .path = "/machine/unattached/device[0]" },	/* the PLIC */
	.pci = &riscv_pci,
};

/* Registers, VIRTIO 1.2 section 4.2.2. */
#define VERSION		0x04
#define DEVICE_ID	0x08
#define ISR		0x60
#define STATUS		0x70
#define CONFIG		0x100

#define MS	10000
#define PAGE	4096u
#define IOVA	0x123456789000ull
#define EP	0x28u			/* 00:05.0 */
#define EDU_MEM	0x40000u

static uint32_t reg(unsigned offset)
{
	return (uint32_t)qt_read(qt_case->devices[0]->regs[0].base + offset, 4, QT_LITTLE);
}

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

static unsigned attach(uint32_t domain)
{
	uint8_t a[VIOMMU_ATTACH_SIZE] = { 0 };

	put(a, domain, 4);
	put(a + 4, EP, 4);
	return mk_gio(0, VIOMMU_OP_ATTACH, 0, a, sizeof a, MS);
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

static unsigned probe(uint8_t a[VIOMMU_PROBE_SIZE(1)])
{
	put(a, EP, 4);
	return mk_gio(0, VIOMMU_OP_PROBE, 0, a, VIOMMU_PROBE_SIZE(1), MS);
}

/* ---- the endpoint and its memory ---------------------------------------------------- */

static uint64_t edu;

static uint64_t page(int i)
{
	return qt_case->board->ram_base + 0x100000 + (uint64_t)i * PAGE;
}

/* Between the card's buffer and a bus address. It takes 100 ms. */
static void dma(bool to_ram, uint64_t address, unsigned size)
{
	qt_write(edu + 0x80, 8, QT_LITTLE, to_ram ? EDU_MEM : address);
	qt_write(edu + 0x88, 8, QT_LITTLE, to_ram ? address : EDU_MEM);
	qt_write(edu + 0x90, 8, QT_LITTLE, size);
	qt_write(edu + 0x98, 4, QT_LITTLE, to_ram ? 3 : 1);
	if (!QT_WAIT(!(qt_read(edu + 0x98, 4, QT_LITTLE) & 1), 1000))
		qt_fatal("edu does not finish");
	qt_run(1000);
}

static bool find_card(void)
{
	edu = qt_pci_read(EP, 0x10, 4) & ~0xfu;
	qt_pci_write(EP, 4, 2, 6);
	return qt_check(qt_pci_read(EP, 0, 4) == 0x11e81234 && edu, "the card is there");
}

/* ---- the cases ------------------------------------------------------------------------ */

static void translate(void)
{
	uint8_t want[PAGE], a[VIOMMU_PROBE_SIZE(1)], f[VIOMMU_FAULT_SIZE], *in = qt_ram(page(0), 4 * PAGE);
	unsigned long interrupts = qt_interrupts("slot0");
	uint64_t start = qt_now();
	unsigned st, events, code = 0, i, same = 0;

	/* Without reserved regions, as nobody gave the bare device any. */
	st = probe(a);
	qt_check(st == UDI_OK && get(a, 8) == 0, "no reserved ranges, status %x", st);
	st = attach(3);
	if (st == UDI_OK)
		st = map(3, VIOMMU_MAP_READ, IOVA, PAGE, page(0));
	if (st == UDI_OK)
		st = map(3, VIOMMU_MAP_WRITE, IOVA + PAGE, PAGE, page(qt_fault("other-page") ? 3 : 2));
	qt_check(st == UDI_OK, "attached with two mappings, status %x", st);
	interrupts = qt_interrupts("slot0") - interrupts;
	qt_check(interrupts >= 4 && qt_now() - start < 100000000, "%lu interrupts for 4 requests, in %u us",
		 interrupts, (unsigned)((qt_now() - start) / 1000));

	memset(in, 0xee, 4 * PAGE);
	qt_pattern(want, PAGE, 5);
	memcpy(in, want, PAGE);
	dma(false, IOVA, PAGE);
	dma(true, IOVA + PAGE, PAGE);
	for (i = 0; i < PAGE; i++)
		same += in[PAGE + i] == 0xee && in[2 * PAGE + i] == want[i] && in[3 * PAGE + i] == 0xee;
	qt_check(same == PAGE, "%u of %u bytes went to the mapped page only", same, PAGE);

	events = mk_gio_events(0, NULL);
	dma(true, IOVA + 8, 4);
	events = mk_gio_events(0, &code) - events;
	st = mk_gio(0, VIOMMU_OP_FAULT, 0, f, sizeof f, MS);
	qt_check(st == UDI_OK && events == 1 && code == VIOMMU_EVENT_FAULT && !memcmp(in, want, PAGE) &&
		 get(f, 4) == VIOMMU_FAULT_MAPPING && get(f + 4, 4) == (VIOMMU_FAULT_WRITE | VIOMMU_FAULT_ADDRESS) &&
		 get(f + 8, 4) == EP && get(f + 16, 8) == IOVA + 8,
		 "a write to the read-only page is stopped and reported: %u events, status %x", events, st);
	st = map(4, VIOMMU_MAP_READ, IOVA, PAGE, page(0));
	qt_check(st == VIOMMU_STAT(VIOMMU_S_NOENT), "a domain that does not exist: status %x", st);
}

/* 2 is no value for the bypass field. QEMU's device then stops and asks for a
 * reset, with a configuration interrupt. */
static void needs_reset(void)
{
	unsigned st;

	qt_write(qt_case->devices[0]->regs[0].base + CONFIG + 36, 1, QT_LITTLE, 2);
	qt_run(1000);
	qt_check(reg(STATUS) == 0x4f, "the device needs a reset, status 0x%x", reg(STATUS));
	st = attach(3);
	qt_check(st == UDI_STAT_HW_PROBLEM, "the driver refuses requests: status %x", st);
	qt_unbind("vioiommu");
	qt_check(!reg(STATUS), "the device is reset");
	/* QEMU's device holds its line from then until the reset, although its
	 * interrupt status is 0. No handler can claim that. */
	(void)qt_unclaimed();
}

/* Bind again, with this value in the device's configuration. */
static void bind_with(unsigned offset, uint32_t value)
{
	qt_inject("slot0", 0, CONFIG + offset, value, 1);
	qt_rescan();
	QT_WAIT(mk_gio_units() == 1, 1000);
	if (mk_gio_units() != 1 || qt_injections_left())
		qt_fatal("not bound with a changed configuration");
}

static void odd_configurations(void)
{
	uint8_t a[VIOMMU_PROBE_SIZE(1)];
	unsigned st, st2;

	bind_with(32, 8192);
	st = probe(a);
	st2 = attach(3);
	qt_check(st == UDI_STAT_NOT_SUPPORTED && st2 == UDI_OK,
		 "with answers of 8 KiB there is no PROBE: status %x, attach %x", st, st2);
	qt_unbind("vioiommu");

	/* The lowest page size is in the upper half of the field. */
	bind_with(0, 0);
	st = attach(3) | map(3, VIOMMU_MAP_READ, 5ull << 32, 1ull << 32, 3ull << 32);
	st2 = map(3, VIOMMU_MAP_READ, 7ull << 32, PAGE, 0);
	qt_check(st == UDI_OK && st2 == UDI_STAT_NOT_UNDERSTOOD,
		 "with pages of 4 GiB, one is mapped and 4 KiB are not: status %x and %x", st, st2);
	st = map(3, VIOMMU_MAP_READ, 7ull << 32, 1ull << 32, 1ull << 31);
	qt_check(st == UDI_STAT_NOT_UNDERSTOOD, "nor to the middle of one: status %x", st);
	qt_unbind("vioiommu");

	/* The first address that the device translates, upper half */
	bind_with(12, 0x100);
	st = attach(3) | map(3, VIOMMU_MAP_READ, 0x100ull << 32, PAGE, 0);
	st2 = map(3, VIOMMU_MAP_READ, (0x100ull << 32) - PAGE, PAGE, 0);
	qt_check(st == UDI_OK && st2 == UDI_STAT_NOT_UNDERSTOOD,
		 "nothing is mapped below the first address: status %x and %x", st, st2);
	qt_unbind("vioiommu");

	bind_with(28, 9);
	st = attach(9);
	st2 = attach(10);
	qt_check(st == UDI_OK && st2 == UDI_STAT_NOT_UNDERSTOOD,
		 "nor is there a domain above the last: status %x and %x", st, st2);
}

/* All ones in the interrupt status mean that the device is gone. */
static void gone(void)
{
	unsigned st, st2;

	qt_inject("slot0", 0, ISR, 0xffffffff, 1);
	st = attach(9);
	st2 = attach(9);
	qt_check(!qt_injections_left() && st == UDI_STAT_NOT_RESPONDING && st2 == UDI_STAT_NOT_RESPONDING,
		 "requests to a device that was removed: status %x and %x", st, st2);
	qt_unbind("vioiommu");
}

static void mmio(void)
{
	if (!qt_check(qt_bound("vioiommu") == 1 && mk_gio_units() == 1, "the driver and its client are bound") ||
	    !find_card())
		return;
	qt_check(reg(DEVICE_ID) == 23 && reg(VERSION) == 2 && reg(STATUS) == 0x0f, "status 0x%x of an IOMMU",
		 reg(STATUS));
	translate();
	needs_reset();
	odd_configurations();
	gone();
}

/* The register layout from before VIRTIO 1.0, QEMU's default for these slots. */
static void legacy(void)
{
	qt_check(reg(DEVICE_ID) == 23 && reg(VERSION) == 1, "an IOMMU behind the legacy registers");
	qt_check(!qt_bound("vioiommu") && !mk_gio_units(), "the driver refuses it");
}

#define IOMMU	"-device", "virtio-iommu-device,bus=virtio-mmio-bus.0,primary-bus=pcie.0", \
		"-device", "edu,bus=pcie.0,addr=5.0,dma_mask=0xffffffffffffffff"
#define STOPPED	"the card writes to a page that it may only read"
const struct qt_case qt_cases[] = {
	{ .name = "arm", .board = &arm_virt, .devices = QT_DEVICES(&arm_slot),
	  .args = QT_LIST("-global", "virtio-mmio.force-legacy=off", IOMMU), .run = mmio,
	  .guest_errors = STOPPED },
	{ .name = "riscv", .board = &riscv_virt, .devices = QT_DEVICES(&riscv_slot),
	  .args = QT_LIST("-global", "virtio-mmio.force-legacy=off", IOMMU), .run = mmio,
	  .guest_errors = STOPPED },
	{ .name = "legacy", .board = &arm_virt, .devices = QT_DEVICES(&arm_slot),
	  .args = QT_LIST("-global", "virtio-mmio.force-legacy=on", IOMMU), .run = legacy },
	{0}
};
