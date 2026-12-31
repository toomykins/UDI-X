/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What arm64/efi.c tells the kernel about the screen, in the page before it */
#ifndef FBINFO_H
#define FBINFO_H

#define FBINFO_AT	0x401FF000UL
#define FBINFO_MAGIC	0x42465855U		/* "UXFB" */
typedef struct {
	unsigned magic, width, height, stride, bpp, red, green, blue;
	unsigned long base, size;
} fbinfo_t;

#endif
