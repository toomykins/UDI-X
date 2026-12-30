/* SPDX-License-Identifier: BSD-2-Clause
 * QEMU virt PCI host bridge. Without firmware we own BAR assignment.
 */
#include "mk.h"

static mk_uptr
cfg_addr(mk_u32 bdf, mk_u32 off, mk_u32 width)
{
	if (bdf >= 256 || off >= 4096 || (off & (width - 1)))
		mk_panic("invalid ECAM access %x:%x width %u", bdf, off, width);
	return VIRT_ECAM + ((mk_uptr)bdf << 12) + off;
}

mk_u32
mk_pci_read(mk_u32 bdf, mk_u32 off, mk_u32 width)
{
	mk_uptr addr = cfg_addr(bdf, off, width);
	mk_u32 v;

	mk_io_fence();
	v = width == 1 ? REG8(addr) : width == 2 ? REG16(addr) : REG32(addr);
	mk_io_fence();
	return v;
}

void
mk_pci_write(mk_u32 bdf, mk_u32 off, mk_u32 width, mk_u32 val)
{
	mk_uptr addr = cfg_addr(bdf, off, width);

	mk_io_fence();
	if (width == 1)
		REG8(addr) = val;
	else if (width == 2)
		REG16(addr) = val;
	else
		REG32(addr) = val;
	mk_io_fence();
}

void
virt_assign_pci(mk_pci_dev_t *d)
{
	static mk_u64 mem = VIRT_MMIO, io = 0x1000;
	mk_u32 pin = mk_pci_read(d->bdf, 0x3d, 1);
	mk_u32 cmd = mk_pci_read(d->bdf, 4, 2);
	int i;

	/* Swizzle INTx by slot number on the root bus. */
	if (pin) {
		d->irq = PCI_IRQ + (((d->bdf >> 3) + pin - 1) & 3);
		mk_pci_write(d->bdf, 0x3c, 1, d->irq);
	}
	mk_pci_write(d->bdf, 4, 2, cmd & ~3U);
	for (i = 0; i < 6; i++) {
		mk_u64 size = d->bar[i].size;
		mk_u64 *next = d->bar[i].io ? &io : &mem;
		mk_u64 limit = d->bar[i].io ? 0x10000UL : VIRT_MMIO_END;
		mk_u32 off = 0x10 + 4 * i;
		mk_u64 base;

		if (!size)
			continue;
		if ((size & (size - 1)) || size > limit)
			mk_panic("bad BAR size %lx", size);
		base = (*next + size - 1) & ~(size - 1);
		if (base > limit - size)
			mk_panic("PCI address space exhausted");
		*next = base + size;
		d->bar[i].base = base;
		mk_pci_write(d->bdf, off, 4, (mk_u32)base);
		if ((mk_pci_read(d->bdf, off, 4) & 7) == 4)
			mk_pci_write(d->bdf, off + 4, 4, 0);
	}
	mk_pci_write(d->bdf, 4, 2, cmd);
}
