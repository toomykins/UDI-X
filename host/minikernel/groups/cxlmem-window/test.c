/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The memory of QEMU's cxl-type3, mapped with udi_cxlmem and used by the
 * processor. The decoders in the host bridge and in the switch are the platform's
 * and not the driver's: this test sets them itself. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi.h>
#include "cxl_test.h"

/* Where QEMU 8.2.2 puts them with 256 MiB of RAM, as its CEDT table says */
#define HOST_BRIDGE	0x100000000UL	/* component registers */
#define WINDOW		0x110000000UL

#define SIZE		65536UL
#define LAST		(BLOCK - SIZE)

/* Let decoder n of a bridge send a range to `ways' ports, taking turns every KiB
 * if there are two. targets has a byte for each. */
static int
route(mk_u64 component, unsigned n, mk_u64 base, mk_u64 bytes, unsigned ways, mk_u32 targets)
{
	volatile mk_u32 *hdm = cxl_component(component, 5), *d = hdm + 4 + 8 * n;

	hdm[1] = 2;
	d[0] = (mk_u32)base;
	d[1] = (mk_u32)(base >> 32);
	d[2] = (mk_u32)bytes;
	d[3] = (mk_u32)(bytes >> 32);
	d[5] = targets;
	d[6] = 0;
	d[4] = 0x200 | (ways == 2 ? 0x12 : 0);
	return (d[4] & 0x400) || mk_fail("a bridge does not take decoder %u", n);
}

/* 64 bits at a time */
static void
store(volatile mk_u8 *to, mk_u32 seed, unsigned long len)
{
	unsigned long i;
	mk_u8 b[8];

	for (i = 0; i < len; i++) {
		b[i % 8] = mk_pattern(seed, (mk_u32)i);
		if (i % 8 == 7)
			*(volatile mk_u64 *)(to + i - 7) = cxl_get(b, 8);
	}
}

static int
load(volatile mk_u8 *from, mk_u32 seed, unsigned long len, const char *what)
{
	unsigned long i;
	mk_u8 v;

	for (i = 0; i < len; i++)
		if ((v = from[i]) != mk_pattern(seed, (mk_u32)i))
			return mk_fail("%s: byte %lu is %02x, not %02x", what, i, v,
				       mk_pattern(seed, (mk_u32)i));
	return 1;
}

static volatile mk_u8 *
window(void)
{
	volatile mk_u8 *w = mk_mmio_map(WINDOW, 2 * BLOCK);

	if (!w)
		mk_panic("cxlmem-window: no page tables");
	return w;
}

/* One device with volatile and persistent memory below the only root port, where
 * the host bridge needs no decoder. */
static void
direct(void)
{
	static const cxl_map_t a = { WINDOW, BLOCK, 0, 1, 256 },
			       b = { WINDOW + BLOCK, BLOCK, BLOCK, 1, 256 },
			       swapped = { WINDOW, BLOCK, BLOCK, 1, 256 };
	int m0 = cxl_unit(0xC0);
	volatile mk_u8 *w = window();
	unsigned st;

	if (m0 < 0 || (st = cxl_map(m0, &a)) != UDI_OK || (st = cxl_map(m0, &b)) != UDI_OK) {
		mk_fail("MAP, unit %d", m0);
		return;
	}
	if (!load(w, 1, SIZE, "volatile memory") ||
	    !load(w + BLOCK, 1, SIZE, "persistent memory"))
		return;
	mk_pass("the processor reads what the files have");
	store(w + SIZE, 5, SIZE);
	store(w + LAST, 6, SIZE);
	store(w + BLOCK + SIZE, 7, SIZE);
	store(w + BLOCK + LAST, 8, SIZE);
	if (!load(w + SIZE, 5, SIZE, "after a store") ||
	    !load(w + BLOCK + LAST, 8, SIZE, "after a store") || !mk_host("stored", 0, 0))
		return;
	mk_pass("the processor's stores reach both files");

	/* Unmapped memory takes no stores. Then map the persistent half where the
	 * volatile one was. */
	if (cxl_do(m0, CXLMEM_OP_UNMAP, 0) != UDI_OK) {
		mk_fail("UNMAP");
		return;
	}
	store(w + BLOCK, 9, 64);
	if (!load(w, 1, 64, "the first range alone") ||
	    cxl_do(m0, CXLMEM_OP_UNMAP, 0) != UDI_OK) {
		mk_fail("the second UNMAP");
		return;
	}
	store(w, 9, 64);
	if (!mk_host("unmapped", 0, 0) || (st = cxl_map(m0, &swapped)) != UDI_OK ||
	    !load(w + SIZE, 7, SIZE, "the second half alone")) {
		mk_fail("MAP with a skip");
		return;
	}
	mk_pass("UNMAP takes the memory away, and MAP can skip half of it");
	/* Unbind with the memory mapped */
	if (!mk_unbind("udi_cxlmem", MS) || !cxl_is_quiet(mk_pci_by_id(0x8086, 0x0D93, 0)))
		return;
	mk_pass("unbind takes the memory away");
}

/* Two devices below two root ports share a range. */
static void
interleave(void)
{
	static const cxl_map_t m = { WINDOW, 2 * BLOCK, 0, 2, 1024 };
	int m0 = cxl_unit(0xC0), m1 = cxl_unit(0xC1);
	volatile mk_u8 *w = window();

	if (m0 < 0 || m1 < 0 || !route(HOST_BRIDGE, 0, WINDOW, 2 * BLOCK, 2, 0x0100) ||
	    cxl_map(m0, &m) != UDI_OK || cxl_map(m1, &m) != UDI_OK ||
	    !cxl_decoder(m1, 0, &m)) {
		mk_fail("MAP, units %d and %d", m0, m1);
		return;
	}
	if (!load(w, 1, 1024, "the first KiB") || !load(w + 1024, 1, 1024, "the second KiB"))
		return;
	store(w + 2 * SIZE, 5, 2 * SIZE);
	store(w + 2 * BLOCK - 2048, 5, 2048);
	if (!load(w + 2 * SIZE, 5, 2 * SIZE, "after a store") || !mk_host("stored", 0, 0))
		return;
	mk_pass("two devices take turns every KiB");
	if (mk_unbind("udi_cxlmem", MS) && mk_unbind("udi_cxlmem", MS) &&
	    cxl_is_quiet(mk_pci_by_id(0x8086, 0x0D93, 0)) &&
	    cxl_is_quiet(mk_pci_by_id(0x8086, 0x0D93, 1)))
		mk_pass("unbind takes the memory away");
}

/* Two devices below a switch, each with a range of its own. The second one is
 * erased. */
static void
behind_switch(void)
{
	static const cxl_map_t a = { WINDOW, BLOCK, 0, 1, 256 },
			       b = { WINDOW + BLOCK, BLOCK, 0, 1, 256 };
	const mk_pci_dev_t *up = mk_pci_by_id(0x19E5, 0xA128, 0);
	int m0 = cxl_unit(0xC0), m1 = cxl_unit(0xC1), sw = cxl_unit(0x51177C);
	volatile mk_u8 *w = window();
	mk_u64 regs;
	mk_u8 port[CXLMEM_PORT_SIZE];
	unsigned long i;

	if (!up || m0 < 0 || m1 < 0 || sw < 0) {
		mk_fail("units %d, %d and %d", m0, m1, sw);
		return;
	}
	for (i = 1; i <= 2; i++)
		if (mk_gio(sw, CXLMEM_OP_PORT, i, port, sizeof port, MS) != UDI_OK ||
		    port[4] != 5) {
			mk_fail("PORT %lu: device type %x", i, port[4]);
			return;
		}
	mk_pass("the switch sees both devices");
	regs = (mk_pci_read(up->bdf, 0x10, 4) & ~0xFU) |
	       (mk_u64)mk_pci_read(up->bdf, 0x14, 4) << 32;
	if (!route(regs, 0, WINDOW, BLOCK, 1, 1) || !route(regs, 1, WINDOW + BLOCK, BLOCK, 1, 2) ||
	    cxl_map(m0, &a) != UDI_OK || cxl_map(m1, &b) != UDI_OK) {
		mk_fail("MAP behind a switch");
		return;
	}
	store(w + SIZE, 5, SIZE);
	store(w + BLOCK, 6, SIZE);
	if (!load(w, 1, SIZE, "the first device") || !load(w + SIZE, 5, SIZE, "after a store") ||
	    !load(w + BLOCK, 6, SIZE, "the second device") || !mk_host("stored", 0, 0))
		return;
	mk_pass("memory behind both ports of the switch");

	if (cxl_do(m1, CXLMEM_OP_SANITIZE, 0) != UDI_STAT_INVALID_STATE ||
	    cxl_do(m1, CXLMEM_OP_UNMAP, 0) != UDI_OK ||
	    cxl_do(m1, CXLMEM_OP_SANITIZE, 0) != UDI_OK) {
		mk_fail("SANITIZE");
		return;
	}
	if (!cxl_event(m1, 0, CXLMEM_EVENT_BACKGROUND, 10000) || cxl_map(m1, &b) != UDI_OK) {
		mk_fail("MAP after SANITIZE");
		return;
	}
	for (i = 0; i < SIZE; i++)
		if (w[BLOCK + i] != 0) {
			mk_fail("byte %lu is %02x after SANITIZE", i, w[BLOCK + i]);
			return;
		}
	if (load(w + SIZE, 5, SIZE, "the other device"))
		mk_pass("SANITIZE erases the memory of one device");
}

/* Set up the device's memory as firmware may do it, and see what the driver makes
 * of it. What was on stays on and works without the driver. */
static void
firmware(void)
{
	static const cxl_map_t a = { WINDOW, BLOCK, 0, 1, 256 },
			       b = { WINDOW + BLOCK, BLOCK, BLOCK, 1, 256 };
	static const mk_u64 bad[][2] = {
		{ WINDOW, 3 * BLOCK },			/* the device has two */
		{ 0xFFFFFFFFF0000000, 2 * BLOCK }	/* wraps */
	};
	const mk_pci_dev_t *dev = mk_pci_by_id(0x8086, 0x0D93, 0);
	volatile mk_u32 *hdm = cxl_component(dev->bar[0].base, 5), *d = hdm + 4;
	volatile mk_u8 *w = window();
	mk_u32 at = cxl_control(dev), off = mk_pci_read(dev->bdf, at, 2);
	unsigned k, st;

	/* the first half by a decoder */
	if (!cxl_unload() || !route(dev->bar[0].base, 0, WINDOW, BLOCK, 1, 0))
		return;
	mk_pci_write(dev->bdf, at, 2, off | 4);
	if (!cxl_load(1) || !cxl_decoder(0, 0, &a) || !load(w, 1, SIZE, "volatile memory"))
		return;
	if (cxl_do(0, CXLMEM_OP_UNMAP, 0) != UDI_STAT_INVALID_STATE ||
	    cxl_do(0, CXLMEM_OP_SANITIZE, 0) != UDI_STAT_INVALID_STATE ||
	    (st = cxl_map(0, &a)) != UDI_STAT_NOT_UNDERSTOOD ||
	    (st = cxl_map(0, &b)) != UDI_OK || !cxl_decoder(0, 0, &a) || !cxl_decoder(0, 1, &b) ||
	    !load(w + BLOCK, 1, SIZE, "persistent memory")) {
		mk_fail("next to the firmware's decoder");
		return;
	}
	store(w + SIZE, 5, SIZE);
	if (!cxl_unload())
		return;
	if (hdm[1] != 2 || !(mk_pci_read(dev->bdf, at, 2) & 4) || !(d[4] & 0x400) ||
	    (d[8 + 4] & 0x600)) {
		mk_fail("after the driver: %x, decoders %x and %x", hdm[1], d[4], d[8 + 4]);
		return;
	}
	if (!load(w, 1, SIZE, "without the driver") ||
	    !load(w + SIZE, 5, SIZE, "without the driver"))
		return;
	mk_pass("the firmware's decoder outlives the driver, the client's does not");

	for (k = 0; k < sizeof bad / sizeof bad[0]; k++) {
		d[4] = 0;
		if (!route(dev->bar[0].base, 0, bad[k][0], bad[k][1], 1, 0))
			return;
		(void)mk_load("udi_cxlmem");
		mk_udi_run(20);
		if (mk_bound("udi_cxlmem") || !(d[4] & 0x400)) {
			mk_fail("impossible decoder %u: bound, or changed", k);
			return;
		}
		if (!cxl_unload())
			return;
	}
	mk_pass("%u impossible decoders are refused", k);

	/* CXL.mem without decoders: the range registers count. */
	d[4] = d[0] = d[1] = d[2] = d[3] = 0;
	hdm[1] = 0;
	if (!cxl_load(1))
		return;
	if ((st = cxl_map(0, &a)) != UDI_STAT_INVALID_STATE ||
	    (st = cxl_do(0, CXLMEM_OP_SANITIZE, 0)) != UDI_STAT_INVALID_STATE ||
	    !cxl_unload() || hdm[1] != 0 || !(mk_pci_read(dev->bdf, at, 2) & 4)) {
		mk_fail("range registers: status %x", st);
		return;
	}
	mk_pass("memory that range registers map is left alone");

	/* CXL.mem off, and the other bit of the decoders' control on */
	mk_pci_write(dev->bdf, at, 2, off);
	hdm[1] = 1;
	if (!cxl_load(1) || (st = cxl_map(0, &a)) != UDI_OK || !load(w, 1, SIZE, "MAP") ||
	    !cxl_unload() || hdm[1] != 1 || mk_pci_read(dev->bdf, at, 2) != off) {
		mk_fail("control registers are not restored: %x, %x", hdm[1],
			mk_pci_read(dev->bdf, at, 2));
		return;
	}
	mk_pci_write(dev->bdf, at + 8, 2, 1);
	if (!(mk_pci_read(dev->bdf, at + 8, 2) & 1) || !cxl_load(1) ||
	    (st = cxl_map(0, &a)) != UDI_STAT_HW_PROBLEM || !cxl_decoder(0, 0, 0) ||
	    !cxl_unload() || !cxl_is_quiet(dev)) {
		mk_fail("MAP with CXL.mem locked off: status %x", st);
		return;
	}
	mk_pass("control registers are restored, and a lock is respected");
}

/* Without extended configuration space the driver finds no registers. */
static void
refuse(void)
{
	unsigned long heap = 0;
	int k;

	for (k = 0; k < 4; k++) {
		if (mk_bound("udi_cxlmem") || mk_bound("giomap")) {
			mk_fail("bound without registers");
			return;
		}
		if (k == 2)
			heap = mk_udi_heap_used();
		else if (k > 2 && mk_udi_heap_used() != heap) {
			mk_fail("heap %lu -> %lu", heap, mk_udi_heap_used());
			return;
		}
		if (k < 3 && mk_load("udi_cxlmem") == UDI_OK && mk_bound("udi_cxlmem")) {
			mk_fail("loaded without registers");
			return;
		}
		mk_udi_run(20);
	}
	mk_pass("refused %d times, nothing leaked", k);
}

static void
test(void)
{
	mk_udi_report();
	if (cxl_variant("interleave"))
		interleave();
	else if (cxl_variant("switch"))
		behind_switch();
	else if (cxl_variant("firmware"))
		firmware();
	else if (cxl_variant("pc"))
		refuse();
	else
		direct();
}

MK_GROUP = { .name = "cxlmem-window", .test = test };
