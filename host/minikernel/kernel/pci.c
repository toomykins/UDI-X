/*
 * Probe PCI functions and size their BARs with decoding disabled.
 * On x86 SeaBIOS assigns addresses. On virt the kernel assigns them.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-2-Clause
 */
#include "mk.h"

#define MAX_DEVS	264			/* a full root bus, eight ISA devices */
static mk_pci_dev_t devs[MAX_DEVS];
static int ndevs;

#ifdef MK_VIRT
#define NUM_BUSES 1
void virt_assign_pci(mk_pci_dev_t *devs, int n);
#else
#define NUM_BUSES 256
/*
 * Offsets from 256 on exist only in PCI Express's memory-mapped configuration
 * space. SeaBIOS sets that up on Q35, whose host bridge has the address in
 * PCIEXBAR (60h). The address of a register there, or 0 if there is none.
 */
static mk_uptr
extended(mk_u32 bdf, mk_u32 off)
{
	mk_u32 bar, buses;

	if (mk_pci_read(0, 0, 4) != 0x29C08086)
		return 0;
	bar = mk_pci_read(0, 0x60, 4);
	buses = 256U >> (bar >> 1 & 3);
	if (!(bar & 1) || off >= 4096 || bdf >> 8 >= buses)
		return 0;
	bar &= ~((buses << 20) - 1);
	return (mk_uptr)mk_mmio_map(bar + ((mk_u64)bdf << 12) + off, 4);
}

static void
cfg_addr(mk_u32 bdf, mk_u32 off)
{
	mk_outl(0xCF8, 0x80000000U | (bdf << 8) | (off & 0xFC));
}

mk_u32
mk_pci_read(mk_u32 bdf, mk_u32 off, mk_u32 width)
{
	mk_u16 port = (mk_u16)(0xCFC + (off & 3));

	if (off & (width - 1))
		mk_panic("pci: unaligned %u-byte config read at %x", width, off);
	if (off >= 256) {
		mk_uptr a = extended(bdf, off);

		if (a == 0)				/* as if nobody answered */
			return 0xFFFFFFFFU >> (32 - 8 * width);
		return width == 1 ? *(volatile mk_u8 *)a :
		       width == 2 ? *(volatile mk_u16 *)a : *(volatile mk_u32 *)a;
	}
	cfg_addr(bdf, off);
	switch (width) {
	case 1:  return mk_inb(port);
	case 2:  return mk_inw(port);
	default: return mk_inl(0xCFC);
	}
}

void
mk_pci_write(mk_u32 bdf, mk_u32 off, mk_u32 width, mk_u32 val)
{
	mk_u16 port = (mk_u16)(0xCFC + (off & 3));

	if (off & (width - 1))
		mk_panic("pci: unaligned %u-byte config write at %x", width, off);
	if (off >= 256) {
		mk_uptr a = extended(bdf, off);

		if (a == 0)
			return;
		if (width == 1)
			*(volatile mk_u8 *)a = (mk_u8)val;
		else if (width == 2)
			*(volatile mk_u16 *)a = (mk_u16)val;
		else
			*(volatile mk_u32 *)a = val;
		return;
	}
	cfg_addr(bdf, off);
	switch (width) {
	case 1:  mk_outb(port, (mk_u8)val); break;
	case 2:  mk_outw(port, (mk_u16)val); break;
	default: mk_outl(0xCFC, val); break;
	}
}

#endif

static void
size_bars(mk_pci_dev_t *d)
{
	mk_u32 cmd = mk_pci_read(d->bdf, 0x04, 2);
	int i;

	mk_pci_write(d->bdf, 0x04, 2, cmd & ~3U);	/* decode off */
	for (i = 0; i < 6; i++) {
		mk_u32 off = 0x10 + 4 * i, v = mk_pci_read(d->bdf, off, 4), m;
		mk_u64 base, mask;

		mk_pci_write(d->bdf, off, 4, 0xFFFFFFFFU);
		m = mk_pci_read(d->bdf, off, 4);
		mk_pci_write(d->bdf, off, 4, v);
		if (m == 0 || m == 0xFFFFFFFFU)
			continue;
		if (v & 1) {				/* I/O */
			d->bar[i].io = 1;
			d->bar[i].base = v & ~3U;
			d->bar[i].size = (~(m & ~3U) + 1) & 0xFFFF;
			continue;
		}
		base = v & ~0xFU;
		mask = m & ~0xFU;
		if (((v >> 1) & 3) == 2 && i < 5) {	/* 64-bit memory */
			mk_u32 hv = mk_pci_read(d->bdf, off + 4, 4), hm;

			mk_pci_write(d->bdf, off + 4, 4, 0xFFFFFFFFU);
			hm = mk_pci_read(d->bdf, off + 4, 4);
			mk_pci_write(d->bdf, off + 4, 4, hv);
			base |= (mk_u64)hv << 32;
			mask |= (mk_u64)hm << 32;
			d->bar[i].base = base;
			d->bar[i].size = ~mask + 1;
			i++;				/* upper half */
			continue;
		}
		d->bar[i].base = base;
		d->bar[i].size = (mk_u32)(~(mk_u32)mask + 1);
	}
	mk_pci_write(d->bdf, 0x04, 2, cmd);
}

/*
 * PIIX4's power management function decodes its 16 SMBus registers through
 * SMBBA (90h) and SMBHSTCFG (D2h) in configuration space. It has no BARs, so
 * a UDI driver could not name them. Show them as BAR 4, where the later Intel
 * chipsets have the same registers.
 */
static void
piix4_smbus(mk_pci_dev_t *d)
{
	mk_u32 smbba;

	if (d->vendor != 0x8086 || d->device != 0x7113)
		return;
	smbba = mk_pci_read(d->bdf, 0x90, 4);
	if (!(smbba & 1) || !(mk_pci_read(d->bdf, 0xD2, 1) & 1))
		return;					/* not set up */
	d->bar[4].io = 1;
	d->bar[4].base = smbba & 0xFFF0;
	d->bar[4].size = 16;
}

static void
report(const mk_pci_dev_t *d)
{
	int i;

	mk_printf("pci %02x:%02x.%x %04x:%04x class %02x%02x%02x irq %d",
		  d->bdf >> 8, (d->bdf >> 3) & 31, d->bdf & 7, d->vendor, d->device,
		  d->cls, d->sub, d->progif, d->irq == 0xFF ? -1 : d->irq);
	for (i = 0; i < 6; i++)
		if (d->bar[i].size)
			mk_printf(" bar%d %s %lx+%lx", i, d->bar[i].io ? "io" : "mem",
				  d->bar[i].base, d->bar[i].size);
	mk_printf("\n");
}

void
mk_pci_scan(void)
{
	mk_u32 bus, dev, fn;
	int i;

	for (bus = 0; bus < NUM_BUSES; bus++)
		for (dev = 0; dev < 32; dev++)
			for (fn = 0; fn < 8; fn++) {
				mk_u32 bdf = bus << 8 | dev << 3 | fn;
				mk_u32 id = mk_pci_read(bdf, 0, 4), c, s;
				mk_pci_dev_t *d;

#ifdef MK_VIRT
				if (dev == 31 && !mk_console_on_board())
					break;		/* the kernel's log */
#endif
				if ((id & 0xFFFF) == 0xFFFF) {
					if (fn == 0)
						break;
					continue;
				}
				if (ndevs == MAX_DEVS)
					mk_panic("pci: more than %d functions", MAX_DEVS);
				d = &devs[ndevs++];
				c = mk_pci_read(bdf, 0x08, 4);
				s = mk_pci_read(bdf, 0x2C, 4);
				d->bdf = bdf;
				d->vendor = (mk_u16)id;
				d->device = (mk_u16)(id >> 16);
				d->rev = (mk_u8)c;
				d->progif = (mk_u8)(c >> 8);
				d->sub = (mk_u8)(c >> 16);
				d->cls = (mk_u8)(c >> 24);
				d->svid = (mk_u16)s;
				d->sid = (mk_u16)(s >> 16);
				d->irq = mk_pci_read(bdf, 0x3D, 1) ?
					 (mk_u8)mk_pci_read(bdf, 0x3C, 1) : 0xFF;
				if ((mk_pci_read(bdf, 0x0E, 1) & 0x7F) == 0)
					size_bars(d);
				piix4_smbus(d);
				if (fn == 0 && !(mk_pci_read(bdf, 0x0E, 1) & 0x80))
					break;		/* single-function */
			}
#ifdef MK_VIRT
	virt_assign_pci(devs, ndevs);
#endif
	for (i = 0; i < ndevs; i++)
		report(&devs[i]);
}

int mk_pci_count(void) { return ndevs; }
const mk_pci_dev_t *mk_pci_dev(int i) { return i >= 0 && i < ndevs ? &devs[i] : 0; }

const mk_pci_dev_t *
mk_pci_find(mk_u32 bdf)
{
	int i;

	for (i = 0; i < ndevs; i++)
		if (devs[i].bdf == bdf)
			return &devs[i];
	return 0;
}

#ifdef __x86_64__
/* Ports that the kernel itself uses. Channel 2 of the timer and the speaker
 * gate at 0x61 are free, and so are the 8237 registers and fw_cfg at 0x510,
 * which the kernel reads before UDI starts and in mk_option(). */
static const struct { mk_u16 first, last; } own_ports[] = {
	{ 0x20, 0x21 }, { 0x40, 0x40 }, { 0xA0, 0xA1 },	/* 8259, timer, 8259 */
	{ 0xF4, 0xF4 },					/* isa-debug-exit */
	{ 0x3F8, 0x3FF }, { 0x4D0, 0x4D1 },		/* console, ELCR */
	{ 0xCF8, 0xCFF },				/* PCI */
};

static void
check_reg(const mk_isa_dev_t *isa, mk_u32 base, mk_u32 size, int mem)
{
	unsigned i;
	int k;

	for (k = 0; k < ndevs; k++)
		for (i = 0; i < 6; i++)
			if (devs[k].bar[i].size && devs[k].bar[i].io == !mem &&
			    devs[k].bar[i].base < (mk_u64)base + size &&
			    base < devs[k].bar[i].base + devs[k].bar[i].size)
				mk_panic("isa %04x:%04x: %x+%x overlaps %04x:%04x",
					 isa->vendor, isa->device, base, size,
					 devs[k].vendor, devs[k].device);
	if (mem) {
		/* Devices of the chip set are above all PCI windows. The ISA VGA has
		 * its framebuffer at 0xE0000000, far above RAM, and what SeaBIOS
		 * gave to PCI has been looked at. The board microvm has no PCI,
		 * and devices from 0xC0000000 up. */
		mk_u32 lowest = ndevs && !devs[0].isa ? 0xE0000000 : 0xC0000000;

		if (base >= lowest && size - 1 <= 0xFFFFFFFF - base)
			return;
		if (base < 0xA0000 || base > 0x100000 || size > 0x100000 - base)
			mk_panic("isa %04x:%04x: %x+%x is not ISA memory", isa->vendor,
				 isa->device, base, size);
		return;
	}
	if (base > 0xFFFF || size > 0x10000 - base)
		mk_panic("isa %04x:%04x: bad ports %x+%x", isa->vendor, isa->device,
			 base, size);
	for (i = 0; i < sizeof own_ports / sizeof own_ports[0]; i++)
		if (base <= own_ports[i].last && own_ports[i].first < base + size)
			mk_panic("isa %04x:%04x: ports %x+%x belong to the kernel",
				 isa->vendor, isa->device, base, size);
}

/* Edge triggered lines cannot be shared, and the 8259 has one trigger mode for
 * a line, of which PCI needs the other one. */
static void
check_irq(const mk_isa_dev_t *isa, int irq)
{
	int i, k;

	if (irq == 2 || irq >= MK_IRQ_LINES)
		mk_panic("isa %04x:%04x: there is no irq %d", isa->vendor, isa->device,
			 irq);
	for (k = 0; k < ndevs; k++) {
		if (!devs[k].isa) {
			if (devs[k].irq == irq)
				mk_panic("isa %04x:%04x: irq %d belongs to PCI",
					 isa->vendor, isa->device, irq);
			continue;
		}
		for (i = 0; i < MK_ISA_IRQS; i++)
			if (devs[k].isa->irq[i] == irq)
				mk_panic("isa %04x:%04x: irq %d belongs to isa %04x:%04x",
					 isa->vendor, isa->device, irq, devs[k].vendor,
					 devs[k].device);
	}
}

void
mk_isa_add(const mk_isa_dev_t *isa)
{
	static mk_u32 next = MK_ISA_BASE;
	mk_pci_dev_t *d;
	int i;

	if (ndevs == MAX_DEVS)
		mk_panic("bridge: no room for isa %04x:%04x", isa->vendor, isa->device);
	d = &devs[ndevs];
	d->isa = isa;
	d->bdf = next++;
	d->vendor = isa->vendor;
	d->device = isa->device;
	d->svid = isa->svid;
	d->sid = isa->sid;
	d->cls = isa->cls;
	d->sub = isa->sub;
	d->progif = isa->progif;
	d->rev = isa->rev;
	d->irq = isa->irq[0] ? isa->irq[0] : 0xFF;
	mk_printf("isa %04x:%04x", isa->vendor, isa->device);
	for (i = 0; i < 6; i++) {
		if (isa->reg[i].size == 0)
			continue;
		check_reg(isa, isa->reg[i].base, isa->reg[i].size, isa->reg[i].mem);
		d->bar[i].base = isa->reg[i].base;
		d->bar[i].size = isa->reg[i].size;
		d->bar[i].io = !isa->reg[i].mem;
		mk_printf(" reg%d %s %x+%x", i, isa->reg[i].mem ? "mem" : "io",
			  isa->reg[i].base, isa->reg[i].size);
	}
	for (i = 0; i < MK_ISA_IRQS; i++) {
		if (isa->irq[i] == 0)
			continue;
		check_irq(isa, isa->irq[i]);
		mk_printf(" irq %d", isa->irq[i]);
	}
	for (i = 0; i < ndevs; i++)
		if (devs[i].isa && devs[i].isa->dma & isa->dma)
			mk_panic("isa %04x:%04x: a DMA channel belongs to isa %04x:%04x",
				 isa->vendor, isa->device, devs[i].vendor, devs[i].device);
	if (isa->dma & 0x10)
		mk_panic("isa %04x:%04x: DMA channel 4 is the cascade", isa->vendor,
			 isa->device);
	if (isa->dma) {				/* connect channels 0 to 3 */
		mk_outb(0xD6, 0xC0);
		mk_outb(0xD4, 0);
	}
	for (i = 0; i < 8; i++)
		if (isa->dma >> i & 1) {	/* masked until programmed */
			mk_outb(i < 4 ? 0x0A : 0xD4, (mk_u8)(4 | (i & 3)));
			mk_printf(" dma %d", i);
		}
	mk_printf("\n");
	ndevs++;
}

/* The devices of the mk=pc boot, under the IDs in their drivers' manifests. */
void
mk_pc_devices(void)
{
	static const mk_isa_dev_t rtc = {
		.vendor = 0x434d, .device = 0x4f44,
		.reg = { [1] = { 0x70, 2, 0 } },
	}, kbd = {
		.vendor = MK_ISA_VENDOR, .device = 0x0303,
		.reg = { { 0x60, 5, 0 } }, .irq = { 1, 12 },
	};

	mk_isa_add(&rtc);
	mk_isa_add(&kbd);
}
#endif
