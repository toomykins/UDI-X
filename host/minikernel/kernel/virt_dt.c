/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Devices of the virt boards from the device tree that QEMU generates. Only
 * the nodes a drop-in group asks for by a `compatible' string get this far.
 * Everything else, and what the kernel uses itself, stays alone. */
#include "mk.h"
#include "group.h"
#include "fdt.h"

#define MAX_PLAT	32
#define VIRTIO_MAGIC	0x74726976U

static mk_plat_dev_t devs[MAX_PLAT];
static int ndevs;
static const void *tree;

const void *mk_plat_tree(void) { return tree; }
const mk_plat_dev_t *mk_plat_dev(int i) { return i >= 0 && i < ndevs ? &devs[i] : 0; }

const mk_plat_dev_t *
mk_plat_find(mk_u32 bdf)
{
	return bdf >= MK_PLAT_BASE ? mk_plat_dev((int)(bdf - MK_PLAT_BASE)) : 0;
}

static int
same(const char *a, const char *b)
{
	return fdt_strcmp(a, b) == 0;
}

const mk_plat_dev_t *
mk_plat_by_compatible(const char *compatible, int n)
{
	int i;

	for (i = 0; i < ndevs; i++)
		if (same(devs[i].compatible, compatible) && n-- == 0)
			return &devs[i];
	return 0;
}

/* fw_cfg is not in the list: the kernel reads it before UDI starts, and
 * later only in mk_option(). */
static void
check_free(const char *name, mk_u64 base, mk_u64 size)
{
	static const struct { mk_u64 base, size; } own[] = {
		VIRT_OWN, { VIRT_ECAM, 0x1000000 }
	};
	unsigned i;

	if (mk_console_on_board() && base == VIRT_UART)
		mk_panic("%s has the kernel's log: set LOG=pci in run.sh", name);
	for (i = 0; i < sizeof own / sizeof own[0]; i++)
		if (base < own[i].base + own[i].size && own[i].base < base + size)
			mk_panic("%s belongs to the kernel", name);
}

/* The number at the interrupt controller. 0: not one that a device can use. */
static mk_u32
source(int node, int i, int *edge)
{
	fdt_u32 cell[4];
	int ctrl, n = fdt_irq(tree, node, i, &ctrl, cell, 4);

	*edge = 0;
#ifdef __aarch64__
	/* GIC: type, number, flags (1 rising edge, 4 high level) */
	if (n != 3 || !fdt_hasprop(tree, ctrl, "interrupt-controller") || cell[0] != 0 ||
	    ((cell[2] & 15) != 1 && (cell[2] & 15) != 4))
		return 0;
	*edge = (cell[2] & 15) == 1;
	return cell[1] + 32;
#else
	return n == 1 && fdt_hasprop(tree, ctrl, "riscv,ndev") ? cell[0] : 0;
#endif
}

/* A device can belong to one of the two worlds of an Arm machine. The secure
 * one goes by `secure-status', if the node has it. */
static int
enabled(int node)
{
#ifdef __aarch64__
	int len;
	const char *s = mk_arm64_secure ? fdt_getprop(tree, node, "secure-status", &len) : 0;

	if (s)
		return same(s, "okay");
#endif
	return fdt_node_enabled(tree, node);
}

static void
add(int node, const char *compatible)
{
	mk_plat_dev_t *d = &devs[ndevs];
	fdt_u64 base, size;
	int i, edge;

	if (ndevs == MAX_PLAT)
		mk_panic("more than %d devices of the board", MAX_PLAT);
	memset(d, 0, sizeof *d);
	d->node = node;
	d->name = fdt_node_name(tree, node);
	d->compatible = compatible;
	d->bdf = MK_PLAT_BASE + (mk_u32)ndevs;
	for (i = 0; i < MK_PLAT_REGS && fdt_reg(tree, node, i, &base, &size) == 0; i++) {
		d->reg[i].base = (mk_u64)base.hi << 32 | base.lo;
		d->reg[i].size = (mk_u64)size.hi << 32 | size.lo;
		check_free(d->name, d->reg[i].base, d->reg[i].size);
	}
	if (same(compatible, "virtio,mmio") && d->reg[0].size >= 0x100) {
		/* An empty slot has device ID 0. */
		if (REG32(d->reg[0].base) == VIRTIO_MAGIC)
			d->virtio = REG32(d->reg[0].base + 8);
		if (d->virtio == 0)
			return;
	}
	mk_printf("plat %s %s", d->name, compatible);
	for (i = 0; i < MK_PLAT_REGS && d->reg[i].size; i++)
		mk_printf(" reg%d %lx+%lx", i, d->reg[i].base, d->reg[i].size);
	for (i = 0; i < MK_PLAT_IRQS && i < fdt_nirq(tree, node); i++) {
		mk_u32 id = source(node, i, &edge);

		d->irq[i] = (mk_u8)mk_irq_route(id, edge);
		d->edge |= (mk_u8)(edge << i);
		if (d->irq[i])
			mk_printf(" irq %d (%s %u)", d->irq[i], edge ? "edge" : "level", id);
		else
			mk_printf(" irq unusable");
	}
	if (d->virtio)
		mk_printf(" virtio %u", d->virtio);
	mk_printf("\n");
	ndevs++;
}

void
mk_plat_init(mk_uptr dtb, const char *wanted)
{
	int node, depth, i;
	const char *s;

	tree = (const void *)dtb;
	if (dtb < VIRT_RAM || dtb >= VIRT_RAM_END ||
	    fdt_check(tree, (fdt_u32)(VIRT_RAM_END - dtb)) != 0)
		mk_panic("no device tree at %lx", dtb);
	for (node = fdt_next_node(tree, -1, &depth); node >= 0;
	     node = fdt_next_node(tree, node, &depth)) {
		if (!enabled(node))
			continue;
		for (i = 0; (s = fdt_stringlist(tree, node, "compatible", i)) != 0; i++)
			if (mk_word_in(s, wanted)) {
				add(node, s);
				break;
			}
	}
	if (node != FDT_ERR_NOTFOUND)
		mk_panic("bad device tree: %d", node);
	if (ndevs == 0)
		mk_printf("plat: no device for \"%s\"\n", wanted);
}
