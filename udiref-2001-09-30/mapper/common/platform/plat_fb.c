/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See plat_fb.h. Nothing is checked here: that is the driver's job, which has to
 * do it in any case. */
#include <udi.h>
#ifndef UDI_X_PLATFORM_VERSION
#define UDI_X_PLATFORM_VERSION 0x091
#endif
#include "udi_x_platform.h"
#include "fdt.h"
#include "plat_fb.h"

/* ---- attribute writers --------------------------------------------------------- */

static void
copy(char *to, const char *from, udi_ubit32_t size)
{
	udi_ubit32_t i;

	for (i = 0; i < size - 1 && from[i] != '\0'; i++)
		to[i] = from[i];
	to[i] = '\0';
}

/* The next free entry, all zero but for name and type */
static udi_instance_attr_list_t *
slot(udi_instance_attr_list_t *a, const char *name, udi_instance_attr_type_t type)
{
	udi_ubit32_t i;

	for (i = 0; i < UDI_MAX_ATTR_SIZE; i++)
		a->attr_value[i] = 0;
	copy(a->attr_name, name, UDI_MAX_ATTR_NAMELEN);
	a->attr_type = type;
	a->attr_length = 0;
	return a;
}

static void
put_u32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	a = slot(a, name, UDI_ATTR_UBIT32);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = 4;
}

static void
put_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	a = slot(a, name, UDI_ATTR_STRING);
	copy((char *)a->attr_value, v, UDI_MAX_ATTR_SIZE);
	a->attr_length = (udi_ubit8_t)(fdt_strlen((char *)a->attr_value) + 1);
}

/* ---- a description to attributes ------------------------------------------------- */

udi_ubit32_t
plat_fb_picture(const plat_fb_t *fb, udi_instance_attr_list_t *attrs, udi_ubit32_t max)
{
	if (max < PLAT_FB_PICTURE)
		return 0;
	put_u32(&attrs[0], "fb_width", fb->width);
	put_u32(&attrs[1], "fb_height", fb->height);
	put_u32(&attrs[2], "fb_stride", fb->stride);
	put_u32(&attrs[3], "fb_bpp", fb->bpp);
	put_u32(&attrs[4], "fb_red_mask", fb->red);
	put_u32(&attrs[5], "fb_green_mask", fb->green);
	put_u32(&attrs[6], "fb_blue_mask", fb->blue);
	return PLAT_FB_PICTURE;
}

udi_ubit32_t
plat_fb_attrs(const plat_fb_t *fb, const char *path, const char *address,
	      udi_instance_attr_list_t *attrs, udi_ubit32_t max)
{
	udi_instance_attr_list_t *base;

	if (max < PLAT_FB_ATTRS)
		return 0;
	put_str(&attrs[0], "bus_type", UDI_X_PLAT_BUS_TYPE);
	put_str(&attrs[1], UDI_X_PLAT_A_FIRMWARE, "boot");
	put_str(&attrs[2], UDI_X_PLAT_A_COMPATIBLE, PLAT_FB_COMPATIBLE);
	put_str(&attrs[3], "identifier", PLAT_FB_COMPATIBLE);
	put_str(&attrs[4], "address_locator", address);
	put_str(&attrs[5], "physical_locator", path);
	put_u32(&attrs[6], UDI_X_PLAT_A_NREG, 1);
	put_u32(&attrs[7], "plat_reg0_size", fb->size);
	base = slot(&attrs[8], "plat_reg0_base", UDI_ATTR_ARRAY8);
	UDI_ATTR32_SET(base->attr_value, fb->base_lo);
	UDI_ATTR32_SET(base->attr_value + 4, fb->base_hi);
	base->attr_length = 8;
	put_u32(&attrs[9], UDI_X_PLAT_A_NIRQ, 0);
	return 10 + plat_fb_picture(fb, attrs + 10, max - 10);
}

/* ---- a device tree node to a description ------------------------------------------- */

/* The `format' property names the fields from the highest bit down: "r5g6b5" or
 * "x8r8g8b8". */
static void
format(const char *s, plat_fb_t *fb)
{
	udi_ubit32_t bits[128], n, total = 0, at, mask;
	const char *p;

	fb->bpp = fb->red = fb->green = fb->blue = 0;
	for (p = s; *p != '\0';) {
		at = (udi_ubit32_t)(udi_ubit8_t)*p++;
		for (n = 0; *p >= '0' && *p <= '9' && n <= 32; p++)
			n = n * 10 + (udi_ubit32_t)(*p - '0');
		if (at >= 128 || n == 0 || total + n > 32)
			return;
		total += n;
		bits[at] = n;		/* read below for the same letters only */
	}
	fb->bpp = total;
	for (p = s, at = total; *p != '\0'; p++) {
		if (*p >= '0' && *p <= '9')
			continue;
		n = bits[(udi_ubit8_t)*p];
		if (n > at)			/* a letter twice */
			return;
		at -= n;
		mask = (0xFFFFFFFFUL >> (32 - n)) << at;
		if (*p == 'r')
			fb->red |= mask;
		else if (*p == 'g')
			fb->green |= mask;
		else if (*p == 'b')
			fb->blue |= mask;
	}
}

void
plat_fb_from_dt(const void *blob, int node, plat_fb_t *fb)
{
	const char *s = fdt_stringlist(blob, node, "format", 0);
	fdt_u64 base, size;

	base.lo = base.hi = size.lo = size.hi = 0;
	if (fdt_reg(blob, node, 0, &base, &size) != 0)
		base.lo = base.hi = size.lo = size.hi = 0;
	fb->base_lo = base.lo;
	fb->base_hi = base.hi;
	fb->size = size.hi != 0 ? 0xFFFFFFFFUL : size.lo;
	fb->width = fdt_getprop_u32(blob, node, "width", 0);
	fb->height = fdt_getprop_u32(blob, node, "height", 0);
	fb->stride = fdt_getprop_u32(blob, node, "stride", 0);
	format(s != 0 ? s : "", fb);
}
