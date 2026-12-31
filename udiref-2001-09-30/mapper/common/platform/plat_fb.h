/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * mapper/common/platform/plat_fb.h -- a framebuffer that firmware has set up,
 * as the enumeration attributes that drivers/udi_fwfb reads. Its PROVENANCE.md
 * defines them (a draft) and tells how to fill plat_fb_t from GOP, VBE or
 * multiboot. A simple-framebuffer node of a device tree gets them from
 * plat_dt_attrs(). Needs only <udi.h> types, no environment calls.
 */
#ifndef PLAT_FB_H
#define PLAT_FB_H

#define PLAT_FB_COMPATIBLE	"simple-framebuffer"

typedef struct {
	udi_ubit32_t	base_lo, base_hi;	/* of the first pixel */
	udi_ubit32_t	size;		/* of the memory from there on, 0xFFFFFFFF: or more */
	udi_ubit32_t	width, height;		/* pixels */
	udi_ubit32_t	stride;			/* bytes */
	udi_ubit32_t	bpp;			/* bits, unused ones included */
	udi_ubit32_t	red, green, blue;	/* masks */
} plat_fb_t;

/* The picture's attributes alone, at most max. Returns how many. */
#define PLAT_FB_PICTURE	7
udi_ubit32_t plat_fb_picture(const plat_fb_t *fb, udi_instance_attr_list_t *attrs,
			     udi_ubit32_t max);

/* All attributes of the node, for a description from anywhere but a device tree.
 * path is the physical_locator, such as "/framebuffer", and address the
 * address_locator. */
#define PLAT_FB_ATTRS	(PLAT_FB_PICTURE + 10)
udi_ubit32_t plat_fb_attrs(const plat_fb_t *fb, const char *path, const char *address,
			   udi_instance_attr_list_t *attrs, udi_ubit32_t max);

/* The picture of a simple-framebuffer node. What the node does not tell, or not
 * in a way that makes sense, becomes 0, which the driver refuses. */
void plat_fb_from_dt(const void *blob, int node, plat_fb_t *fb);

#endif
