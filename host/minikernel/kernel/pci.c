/*
 * Probe PCI functions and size their BARs with decoding disabled.
 * On x86 SeaBIOS assigns addresses. On virt the kernel assigns them.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-2-Clause
 */
#include "mk.h"

#define MAX_DEVS	258			/* a full root bus, two PC devices */
static mk_pci_dev_t devs[MAX_DEVS];
static int ndevs;

#ifdef MK_VIRT
#define NUM_BUSES 1
void virt_assign_pci(mk_pci_dev_t *devs, int n);
#else
#define NUM_BUSES 256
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
/*
 * Expose the PC's fixed I/O ports under the bridge identities specified
 * by the RTC and i8042 manifests. They have no PCI configuration space.
 */
void
mk_pc_devices(void)
{
	mk_pci_dev_t *rtc, *kbd;

	if (ndevs > MAX_DEVS - 2)
		mk_panic("bridge: no room for PC devices");
	rtc = &devs[ndevs++];
	rtc->bdf = MK_ISA_BASE;
	rtc->vendor = 0x434d;
	rtc->device = 0x4f44;
	rtc->irq = 0xff;
	rtc->bar[1].io = 1;
	rtc->bar[1].base = 0x70;
	rtc->bar[1].size = 2;

	kbd = &devs[ndevs++];
	kbd->bdf = MK_ISA_BASE + 1;
	kbd->vendor = 0x5043;
	kbd->device = 0x0303;
	kbd->irq = 1;
	kbd->aux_irq = 12;
	kbd->bar[0].io = 1;
	kbd->bar[0].base = 0x60;
	kbd->bar[0].size = 5;
}
#endif
