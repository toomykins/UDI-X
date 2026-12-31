/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_fwfb/fwfb_desc.h -- the description of a framebuffer that
 * firmware has set up, and the checks that it has to pass. See PROVENANCE.md
 * for the attributes and how to get them from GOP, VBE, multiboot or a device
 * tree. Everything here is static, so an OS can include it for an early console
 * of its own.
 */
#ifndef FWFB_DESC_H
#define FWFB_DESC_H

/* Enumeration attributes of the parent, all UDI_ATTR_UBIT32. DRAFT, a convention
 * of this project. The memory itself is register set 0 of the platform bus. */
#define FWFB_A_WIDTH	"fb_width"		/* pixels in a line */
#define FWFB_A_HEIGHT	"fb_height"		/* lines */
#define FWFB_A_STRIDE	"fb_stride"		/* bytes from line to line */
#define FWFB_A_BPP	"fb_bpp"		/* bits from pixel to pixel */
#define FWFB_A_RED	"fb_red_mask"		/* of a little-endian pixel */
#define FWFB_A_GREEN	"fb_green_mask"
#define FWFB_A_BLUE	"fb_blue_mask"
#define FWFB_REGSET	0

#define FWFB_MAX_SIDE	0x7FFF	/* a mode has 16 bits for this and its blanking */

typedef struct {
	udi_ubit32_t	size;			/* of the memory, 0xFFFFFFFF: or more */
	udi_ubit32_t	width, height, stride, bpp;
	udi_ubit32_t	red, green, blue;
	udi_ubit32_t	base_lo, base_hi;	/* address of the first pixel */
	udi_boolean_t	have_base;		/* the bus told it */
} fwfb_desc_t;

/* How a pixel lies in the memory */
enum { FWFB_BGRX, FWFB_RGBX, FWFB_BGR, FWFB_RGB, FWFB_RGB565 };

typedef struct {
	udi_ubit8_t	layout;			/* FWFB_* */
	udi_ubit8_t	bytes;			/* of a pixel */
	udi_ubit32_t	line;			/* bytes of a line that are pixels */
	udi_ubit32_t	used;			/* from the first to behind the last pixel */
} fwfb_shape_t;

/* Are the bits of a mask next to each other? */
static udi_boolean_t
fwfb_solid(udi_ubit32_t mask)
{
	udi_ubit32_t low = mask & (~mask + 1);

	return ((mask + low) & mask) == 0;
}

static udi_boolean_t
fwfb_is(const fwfb_desc_t *d, udi_ubit32_t red, udi_ubit32_t green, udi_ubit32_t blue)
{
	return d->red == red && d->green == green && d->blue == blue;
}

/* NULL if the description makes sense, and *s says what follows from it.
 * Otherwise the reason why not. Nothing is computed before it is known to fit. */
static const char *
fwfb_check(const fwfb_desc_t *d, fwfb_shape_t *s)
{
	if (d->size == 0)
		return "no memory";
	if (d->width == 0 || d->height == 0)
		return "no pixels";
	if (d->stride == 0)
		return "the stride is 0";
	if (d->bpp != 16 && d->bpp != 24 && d->bpp != 32)
		return "not 16, 24 or 32 bits per pixel";
	if (d->red == 0 || d->green == 0 || d->blue == 0)
		return "a colour mask is 0";
	if ((d->red & d->green) || (d->red & d->blue) || (d->green & d->blue))
		return "the colour masks overlap";
	if (d->bpp < 32 && ((d->red | d->green | d->blue) >> d->bpp) != 0)
		return "a colour mask is outside the pixel";
	if (!fwfb_solid(d->red) || !fwfb_solid(d->green) || !fwfb_solid(d->blue))
		return "a colour mask has a gap";
	s->bytes = (udi_ubit8_t)(d->bpp / 8);
	if (d->bpp == 16 && fwfb_is(d, 0xF800, 0x07E0, 0x001F))
		s->layout = FWFB_RGB565;
	else if (d->bpp != 16 && fwfb_is(d, 0xFF0000UL, 0xFF00, 0xFF))
		s->layout = d->bpp == 32 ? FWFB_BGRX : FWFB_BGR;
	else if (d->bpp != 16 && fwfb_is(d, 0xFF, 0xFF00, 0xFF0000UL))
		s->layout = d->bpp == 32 ? FWFB_RGBX : FWFB_RGB;
	else
		return "an unknown pixel layout";
	if (d->width > FWFB_MAX_SIDE || d->height > FWFB_MAX_SIDE)
		return "too many pixels in a line, or lines";
	s->line = d->width * s->bytes;
	if (d->stride < s->line)
		return "the stride is shorter than a line";
	if (s->bytes != 3 && d->stride % s->bytes != 0)
		return "the stride is not a whole number of pixels";
	/* used = stride * (height - 1) + line, with 32 bits */
	if (d->height > 1 && d->stride > (0xFFFFFFFFUL - s->line) / (d->height - 1))
		return "stride * height overflows";
	s->used = d->stride * (d->height - 1) + s->line;
	if (s->used > d->size)
		return "the picture is larger than the memory";
	if (d->have_base) {
		if (s->bytes != 3 && d->base_lo % s->bytes != 0)
			return "the address is not aligned to a pixel";
		if (d->base_hi == 0xFFFFFFFFUL && d->base_lo > 0xFFFFFFFFUL - (s->used - 1))
			return "the memory ends after the last address";
	}
	return NULL;
}

#endif
