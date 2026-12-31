/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The devices of the platform bus. virt_dt.c adds those in the device tree of a
 * virt board. A framebuffer that somebody has set up before UDI starts can be on any
 * machine. osdep/mk_platform.c turns them into UDI nodes. */
#include "mk.h"
#include "fdt.h"

#define MAX_PLAT	32

static mk_plat_dev_t devs[MAX_PLAT];
static int ndevs;

mk_plat_dev_t *
mk_plat_new(void)
{
	mk_plat_dev_t *d = &devs[ndevs];

	if (ndevs == MAX_PLAT)
		mk_panic("more than %d devices of the board", MAX_PLAT);
	d->bdf = MK_PLAT_BASE + (mk_u32)ndevs++;
	return d;
}

const mk_plat_dev_t *mk_plat_dev(int i) { return i >= 0 && i < ndevs ? &devs[i] : 0; }

const mk_plat_dev_t *
mk_plat_find(mk_u32 bdf)
{
	return bdf >= MK_PLAT_BASE ? mk_plat_dev((int)(bdf - MK_PLAT_BASE)) : 0;
}

const mk_plat_dev_t *
mk_plat_by_compatible(const char *compatible, int n)
{
	int i;

	for (i = 0; i < ndevs; i++)
		if (!devs[i].gone && fdt_strcmp(devs[i].compatible, compatible) == 0 &&
		    n-- == 0)
			return &devs[i];
	return 0;
}

/* ---- the framebuffer ------------------------------------------------------------ */

static mk_plat_dev_t *fb_dev;		/* once there was one, its place is kept */
static mk_fb_t fb_desc;

const mk_fb_t *
mk_plat_fb_of(const mk_plat_dev_t *d)
{
	return d == fb_dev && !d->tree ? &fb_desc : 0;
}

const mk_plat_dev_t *
mk_plat_fb(const mk_fb_t *fb, const void *tree)
{
	static const char compatible[] = "simple-framebuffer";
	fdt_u64 base, size;
	const char *s;
	int node = -1, depth, i, found = fb != 0;
	mk_u32 bdf;

	if (!fb_dev)
		fb_dev = mk_plat_new();
	bdf = fb_dev->bdf;
	memset(fb_dev, 0, sizeof *fb_dev);
	fb_dev->bdf = bdf;
	fb_dev->name = "framebuffer";
	fb_dev->compatible = compatible;
	while (!fb && tree && !found &&
	       (node = fdt_next_node(tree, node, &depth)) >= 0) {
		for (i = 0; (s = fdt_stringlist(tree, node, "compatible", i)) != 0; i++)
			found |= fdt_strcmp(s, compatible) == 0;
		found = found && fdt_node_enabled(tree, node);
	}
	if (!found) {
		fb_dev->gone = 1;
		return 0;
	}
	if (fb) {
		fb_desc = *fb;
		fb_dev->reg[0].base = fb->base;
		fb_dev->reg[0].size = fb->size;
	} else {
		fb_dev->tree = tree;
		fb_dev->node = node;
		fb_dev->name = fdt_node_name(tree, node);
		if (fdt_reg(tree, node, 0, &base, &size) == 0) {
			fb_dev->reg[0].base = (mk_u64)base.hi << 32 | base.lo;
			fb_dev->reg[0].size = (mk_u64)size.hi << 32 | size.lo;
		}
	}
	return fb_dev;
}
