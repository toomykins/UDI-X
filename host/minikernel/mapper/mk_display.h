/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef MK_DISPLAY_H
#define MK_DISPLAY_H

/* Client for connector 0 of one udi_x_display provider. Every call but
 * mk_display_info waits for the provider's answer, with a deadline. */

/* The values of UDI_X_DISPLAY_FMT_*, a mask of them, and UDI_X_DISPLAY_CAP_*. */
#define MK_DISPLAY_XRGB8888	1
#define MK_DISPLAY_RGB565	2
#define MK_DISPLAY_FORMAT(f)	(1U << (f))
#define MK_DISPLAY_MAPPABLE	0x0001
#define MK_DISPLAY_FLUSH_DATA	0x0004
#define MK_DISPLAY_FLIP		0x0010

/* Errors. After a timeout the client stays busy until the answer comes. */
#define MK_DISPLAY_NONE		(-1)	/* no provider, or no such mode */
#define MK_DISPLAY_BUSY		(-2)
#define MK_DISPLAY_FAILED	(-3)
#define MK_DISPLAY_UNSUPPORTED	(-4)	/* UDI_STAT_NOT_SUPPORTED */
#define MK_DISPLAY_TIMEOUT	(-5)

struct mk_display_info {
	unsigned vendor, device;
	unsigned caps, formats;
	unsigned max_width, max_height, pitch_align;
	unsigned connectors;
	unsigned fb_bar;		/* these three if MK_DISPLAY_MAPPABLE */
	unsigned long fb_offset, fb_size;
};

struct mk_display_connector {
	int connected, active;
	unsigned modes;
	unsigned long edid_size;	/* 0: none */
};

/* 0 once a client is bound to the driver. */
int mk_display_info(struct mk_display_info *info);

int mk_display_connector(struct mk_display_connector *connector);

/* Set a mode from the connector's list. *pitch 0 lets the provider choose;
 * it returns the actual one. */
int mk_display_modeset(unsigned width, unsigned height, unsigned format,
		       unsigned long offset, unsigned *pitch);

/* Turn the connector off. */
int mk_display_off(void);

/* Flush one rectangle of the scanout buffer: size bytes of unpadded rows at
 * pixels, or what was drawn into the mapped framebuffer if pixels is null.
 * pixels must stay valid until the client is no longer busy. */
int mk_display_flush(unsigned x, unsigned y, unsigned width, unsigned height,
		     const void *pixels, unsigned long size);

int mk_display_flip(unsigned long offset);

#endif
