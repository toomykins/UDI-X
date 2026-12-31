/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The registers of Bochs' display interface, after QEMU's docs/specs/standard-vga.rst,
 * and ramfb by way of groups/ramfb/firmware.c. */
#include "fwfb.h"
#include "firmware.h"

#define DISPI		0x500		/* in BAR 2, 16 bits each */
enum { ID, XRES, YRES, BPP, ENABLE, BANK, VIRT_WIDTH, VIRT_HEIGHT, X_OFFSET, Y_OFFSET };
#define ENABLED		0x01
#define LFB		0x40
#define NOCLEARMEM	0x80

static volatile mk_u16 *
regs(const mk_pci_dev_t *p)
{
	return (volatile mk_u16 *)mk_mmio_map(p->bar[2].base, p->bar[2].size) + DISPI / 2;
}

int
bochs_get(bochs_t *b)
{
	volatile mk_u16 *r;

	b->pci = mk_pci_by_id(0x1234, 0x1111, 0);
	if (!b->pci)
		return 0;
	/* on, for the kernel. The bridge does the same when a driver maps a BAR. */
	mk_pci_write(b->pci->bdf, 4, 2, mk_pci_read(b->pci->bdf, 4, 2) | 2);
	r = regs(b->pci);
	b->w = r[XRES];
	b->h = r[YRES];
	b->bpp = r[BPP];
	b->virt_w = r[VIRT_WIDTH];
	b->x = r[X_OFFSET];
	b->y = r[Y_OFFSET];
	return 1;
}

void
bochs_set(const bochs_t *b)
{
	volatile mk_u16 *r = regs(b->pci);

	r[ENABLE] = 0;
	r[XRES] = (mk_u16)b->w;
	r[YRES] = (mk_u16)b->h;
	r[BPP] = (mk_u16)b->bpp;
	r[ENABLE] = ENABLED | LFB | NOCLEARMEM;
	r[VIRT_WIDTH] = (mk_u16)b->virt_w;
	r[X_OFFSET] = (mk_u16)b->x;
	r[Y_OFFSET] = (mk_u16)b->y;
}

static void
be32(mk_u8 *p, mk_u32 v)
{
	p[0] = (mk_u8)(v >> 24);
	p[1] = (mk_u8)(v >> 16);
	p[2] = (mk_u8)(v >> 8);
	p[3] = (mk_u8)v;
}

int
ramfb_set(const mk_fb_t *fb, mk_u32 fourcc)
{
	mk_u8 p[28];

	memset(p, 0, sizeof p);
	be32(p, (mk_u32)(fb->base >> 32));
	be32(p + 4, (mk_u32)fb->base);
	be32(p + 8, fourcc);
	be32(p + 16, fb->width);
	be32(p + 20, fb->height);
	be32(p + 24, fb->stride);
	return firmware_put(p);
}

int
ramfb_get(unsigned *w, unsigned *h, unsigned *stride, unsigned long *base)
{
	mk_u8 p[28];
	mk_u32 v[7];
	unsigned i;

	if (!firmware_get(p))
		return 0;
	for (i = 0; i < 7; i++)
		v[i] = (mk_u32)p[4 * i] << 24 | (mk_u32)p[4 * i + 1] << 16 |
		       (mk_u32)p[4 * i + 2] << 8 | p[4 * i + 3];
	*base = (unsigned long)v[0] << 32 | v[1];
	*w = v[4];
	*h = v[5];
	*stride = v[6];
	return v[2] == 0x34325258;		/* DRM's XRGB8888 */
}
