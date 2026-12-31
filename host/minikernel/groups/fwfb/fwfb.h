/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef FWFB_H
#define FWFB_H
#include "group.h"

/* ---- device.c: pictures that this kernel sets up, in the place of firmware ----- */

/* QEMU's bochs-display or VGA, by its registers */
typedef struct {
	const mk_pci_dev_t *pci;
	unsigned w, h, bpp;		/* what is on the screen */
	unsigned virt_w;		/* pixels from line to line */
	unsigned x, y;			/* of the first pixel in the memory */
} bochs_t;
int	bochs_get(bochs_t *b);		/* 0: there is no such device */
void	bochs_set(const bochs_t *b);

/* QEMU's ramfb. fourcc is a DRM format. */
int	ramfb_set(const mk_fb_t *fb, mk_u32 fourcc);
/* What the firmware told it. 0: nothing, or not XRGB8888 */
int	ramfb_get(unsigned *w, unsigned *h, unsigned *stride, unsigned long *base);

/* ---- tree.c -------------------------------------------------------------------- */

/* A flattened device tree with the node /chosen/framebuffer@... for this memory. Its
 * format is as in the binding of simple-framebuffer. The next call overwrites it. */
const void *tree_with(const mk_fb_t *fb, const char *format);

/* ---- pc.c: the image for a real PC ------------------------------------------------ */
void	pc_setup(void);			/* the kernel's log on the screen */
void	pc_test(void);

/* ---- test.c -------------------------------------------------------------------------- */
int	bind_fb(const mk_fb_t *fb, const void *tree);

#endif
