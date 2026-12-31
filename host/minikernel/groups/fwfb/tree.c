/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A writer for one small device tree, version 17 of the Devicetree Specification's
 * format. The reader is mapper/common/platform/fdt.c. */
#include "fwfb.h"

enum { BEGIN = 1, END = 2, PROP = 3, FINISH = 9 };

static mk_u32 blob[256];
static mk_u8 *const start = (mk_u8 *)blob;
#define HEADER	40
#define NOTHING	16			/* the empty list of reserved memory */
static unsigned at, names_len;
static char names[256];

static void
cell(mk_u32 v)
{
	start[at++] = (mk_u8)(v >> 24);
	start[at++] = (mk_u8)(v >> 16);
	start[at++] = (mk_u8)(v >> 8);
	start[at++] = (mk_u8)v;
}

static void
bytes(const char *s, unsigned n)
{
	memcpy(start + at, s, n);
	at += n;
	while (at % 4)
		start[at++] = 0;
}

static void
begin(const char *name)
{
	cell(BEGIN);
	bytes(name, (unsigned)strlen(name) + 1);
}

static void
prop(const char *name, unsigned length)
{
	unsigned n = (unsigned)strlen(name) + 1;

	cell(PROP);
	cell(length);
	cell(names_len);
	memcpy(names + names_len, name, n);
	names_len += n;
}

static void
number(const char *name, mk_u32 v)
{
	prop(name, 4);
	cell(v);
}

static void
string(const char *name, const char *v)
{
	prop(name, (unsigned)strlen(v) + 1);
	bytes(v, (unsigned)strlen(v) + 1);
}

const void *
tree_with(const mk_fb_t *fb, const char *format)
{
	char name[40];
	unsigned strings, total, i;

	memset(blob, 0, sizeof blob);
	names_len = 0;
	at = HEADER + NOTHING;
	begin("");
	number("#address-cells", 2);
	number("#size-cells", 2);
	begin("chosen");
	number("#address-cells", 2);
	number("#size-cells", 2);
	prop("ranges", 0);
	/* framebuffer@ and the address in hexadecimal */
	memcpy(name, "framebuffer@", 12);
	for (i = 15; i > 0 && !(fb->base >> (4 * i)); i--)
		;
	for (total = 12; ; i--) {
		name[total++] = "0123456789abcdef"[fb->base >> (4 * i) & 15];
		if (i == 0)
			break;
	}
	name[total] = 0;
	begin(name);
	string("compatible", "simple-framebuffer");
	prop("reg", 16);
	cell((mk_u32)(fb->base >> 32));
	cell((mk_u32)fb->base);
	cell((mk_u32)(fb->size >> 32));
	cell((mk_u32)fb->size);
	number("width", fb->width);
	number("height", fb->height);
	number("stride", fb->stride);
	string("format", format);
	cell(END);
	cell(END);
	cell(END);
	cell(FINISH);
	strings = at;
	bytes(names, names_len);
	total = at;
	at = 0;
	cell(0xD00DFEED);
	cell(total);
	cell(HEADER + NOTHING);		/* the structure */
	cell(strings);
	cell(HEADER);			/* reserved memory */
	cell(17);
	cell(16);			/* compatible with this version */
	cell(0);			/* the processor */
	cell(names_len);
	cell(strings - (HEADER + NOTHING));
	return blob;
}
