/*
 * mapper/common/platform/plat_dt.c -- one device-tree node to
 * udi_x_platform enumeration attributes.  See plat_dt.h and
 * meta/platform/udi_x_platform.h (section A) for what each attribute
 * means.  Uses no environment service, so an OS kernel can link it too.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#include <udi.h>
#ifndef UDI_X_PLATFORM_VERSION
#define UDI_X_PLATFORM_VERSION 0x091
#endif
#include "udi_x_platform.h"
#include "plat_dt.h"
#include "plat_fb.h"

/* ---- attribute writers ------------------------------------------------- */

typedef struct {
	udi_instance_attr_list_t *a;
	udi_ubit32_t	n, max;
} out_t;

/* name = prefix + decimal idx + suffix (idx < 0: prefix only) */
static void
mkname(char *dst, const char *prefix, int idx, const char *suffix)
{
	udi_ubit32_t i = 0;
	char d[4];
	int nd = 0;

	while (*prefix != '\0' && i < UDI_MAX_ATTR_NAMELEN - 1)
		dst[i++] = *prefix++;
	if (idx >= 0) {
		do {
			d[nd++] = (char)('0' + idx % 10);
			idx /= 10;
		} while (idx > 0 && nd < 3);
		while (nd > 0 && i < UDI_MAX_ATTR_NAMELEN - 1)
			dst[i++] = d[--nd];
	}
	while (suffix != 0 && *suffix != '\0' && i < UDI_MAX_ATTR_NAMELEN - 1)
		dst[i++] = *suffix++;
	dst[i] = '\0';
}

static udi_instance_attr_list_t *
slot(out_t *o, const char *prefix, int idx, const char *suffix,
     udi_instance_attr_type_t type)
{
	udi_instance_attr_list_t *a;
	udi_ubit32_t i;

	if (o->n >= o->max)
		return NULL;
	a = &o->a[o->n++];
	for (i = 0; i < UDI_MAX_ATTR_SIZE; i++)
		a->attr_value[i] = 0;
	mkname(a->attr_name, prefix, idx, suffix);
	a->attr_type = type;
	a->attr_length = 0;
	return a;
}

static void
put_str(out_t *o, const char *prefix, int idx, const char *v)
{
	udi_instance_attr_list_t *a;
	fdt_u32 len = fdt_strlen(v), i;

	if (len >= UDI_MAX_ATTR_SIZE)
		len = UDI_MAX_ATTR_SIZE - 1;	/* truncated, still a string */
	a = slot(o, prefix, idx, 0, UDI_ATTR_STRING);
	if (a == NULL)
		return;
	for (i = 0; i < len; i++)
		a->attr_value[i] = (udi_ubit8_t)v[i];
	a->attr_value[len] = 0;
	a->attr_length = (udi_ubit8_t)(len + 1);
}

static void
put_u32(out_t *o, const char *prefix, int idx, const char *suffix,
	udi_ubit32_t v)
{
	udi_instance_attr_list_t *a = slot(o, prefix, idx, suffix,
					   UDI_ATTR_UBIT32);

	if (a == NULL)
		return;
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = 4;
}

static void
put_bool(out_t *o, const char *name, int v)
{
	udi_instance_attr_list_t *a = slot(o, name, -1, 0, UDI_ATTR_BOOLEAN);

	if (a == NULL)
		return;
	a->attr_value[0] = (udi_ubit8_t)(v != 0);
	a->attr_length = 1;
}

static void
put_u64(out_t *o, const char *prefix, int idx, const char *suffix,
	fdt_u64 v)
{
	udi_instance_attr_list_t *a = slot(o, prefix, idx, suffix,
					   UDI_ATTR_ARRAY8);

	if (a == NULL)
		return;
	UDI_ATTR32_SET(a->attr_value, v.lo);
	UDI_ATTR32_SET(a->attr_value + 4, v.hi);
	a->attr_length = 8;
}

/* ---- node facts ---------------------------------------------------------- */

const char *
plat_dt_unit(const void *blob, int node)
{
	const char *n = fdt_node_name(blob, node);

	if (n == NULL)
		return "";
	while (*n != '\0' && *n != '@')
		n++;
	return *n == '@' ? n + 1 : n;
}

int
plat_dt_candidate(const void *blob, int node)
{
	int p;

	if (fdt_getprop(blob, node, "compatible", NULL) == NULL)
		return 0;
	for (p = node; p >= 0; p = fdt_parent(blob, p))
		if (!fdt_node_enabled(blob, p))
			return 0;
	return 1;
}

/* `dma-coherent' / `dma-noncoherent' on the node or a bus above it */
static int
dma_coherent(const void *blob, int node, int dflt)
{
	int p;

	for (p = node; p >= 0; p = fdt_parent(blob, p)) {
		if (fdt_hasprop(blob, p, "dma-coherent"))
			return 1;
		if (fdt_hasprop(blob, p, "dma-noncoherent"))
			return 0;
	}
	return dflt;
}

/* clock-frequency, else the first clock's rate: a fixed-clock, or what
 * the OS's clock framework says */
static udi_ubit32_t
clock_hz(const void *blob, int node, const plat_dt_opts_t *opts)
{
	int prov, nargs;
	fdt_u32 args[8];
	const char *c;

	if (fdt_hasprop(blob, node, "clock-frequency"))
		return fdt_getprop_u32(blob, node, "clock-frequency", 0);
	nargs = fdt_phandle_args(blob, node, "clocks", "#clock-cells", 0,
				 &prov, args, 8);
	if (nargs < 0)
		return 0;
	c = fdt_stringlist(blob, prov, "compatible", 0);
	if (c != NULL && fdt_strcmp(c, "fixed-clock") == 0)
		return fdt_getprop_u32(blob, prov, "clock-frequency", 0);
	if (opts->clock_rate != NULL)
		return opts->clock_rate(blob, prov, args, nargs);
	return 0;
}

/* "/soc/serial@10000000" into buf (truncated at the front if long) */
static void
node_path(const void *blob, int node, char *buf, udi_ubit32_t size)
{
	int chain[FDT_MAX_DEPTH + 1], n = 0, p;
	char tmp[256];
	udi_ubit32_t len = 0, i, skip;

	for (p = node; p >= 0 && n <= FDT_MAX_DEPTH; p = fdt_parent(blob, p))
		chain[n++] = p;
	/* chain[n-1] is the root */
	for (i = (udi_ubit32_t)n - 1; i-- > 0;) {
		const char *s = fdt_node_name(blob, chain[i]);

		if (len < sizeof (tmp) - 1)
			tmp[len++] = '/';
		while (s != NULL && *s != '\0' && len < sizeof (tmp) - 1)
			tmp[len++] = *s++;
	}
	if (len == 0)
		tmp[len++] = '/';
	skip = len > size - 1 ? len - (size - 1) : 0;
	for (i = 0; i + skip < len; i++)
		buf[i] = tmp[i + skip];
	buf[i] = '\0';
}

udi_ubit32_t
plat_dt_attrs(const void *blob, int node, udi_instance_attr_list_t *attrs,
	      udi_ubit32_t max, const plat_dt_opts_t *opts)
{
	out_t o;
	int i, k, nreg, ncompat;
	const char *s;
	char path[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t hz = clock_hz(blob, node, opts);
	plat_fb_t fb;

	o.a = attrs;
	o.n = 0;
	o.max = max;

	put_str(&o, "bus_type", -1, UDI_X_PLAT_BUS_TYPE);
	put_str(&o, UDI_X_PLAT_A_FIRMWARE, -1, "dt");

	ncompat = fdt_stringlist_count(blob, node, "compatible");
	for (i = 0, k = 0; i < ncompat && k < UDI_X_PLAT_MAX_COMPATIBLE; i++) {
		s = fdt_stringlist(blob, node, "compatible", i);
		if (fdt_strlen(s) >= UDI_MAX_ATTR_SIZE)
			continue;	/* would not match once truncated */
		if (k == 0) {
			put_str(&o, UDI_X_PLAT_A_COMPATIBLE, -1, s);
			put_str(&o, "identifier", -1, s);
		} else {
			put_str(&o, UDI_X_PLAT_A_COMPATIBLE, k, s);
		}
		k++;
	}
	put_u32(&o, UDI_X_PLAT_A_NCOMPATIBLE, -1, 0, (udi_ubit32_t)ncompat);
	put_str(&o, "address_locator", -1, plat_dt_unit(blob, node));
	node_path(blob, node, path, sizeof (path));
	put_str(&o, "physical_locator", -1, path);

	nreg = fdt_nreg(blob, node);
	put_u32(&o, UDI_X_PLAT_A_NREG, -1, 0, (udi_ubit32_t)nreg);
	for (i = 0; i < nreg && i < UDI_X_PLAT_MAX_REG; i++) {
		fdt_u64 base, size;

		if (fdt_reg(blob, node, i, &base, &size) != 0)
			break;
		put_u32(&o, "plat_reg", i, "_size",
			size.hi != 0 ? 0xFFFFFFFFU : size.lo);
		put_u64(&o, "plat_reg", i, "_base", base);
	}
	put_u32(&o, UDI_X_PLAT_A_NIRQ, -1, 0, (udi_ubit32_t)fdt_nirq(blob, node));

	if (fdt_hasprop(blob, node, "reg-shift"))
		put_u32(&o, UDI_X_PLAT_A_REG_SHIFT, -1, 0,
			fdt_getprop_u32(blob, node, "reg-shift", 0));
	if (fdt_hasprop(blob, node, "reg-io-width"))
		put_u32(&o, UDI_X_PLAT_A_REG_IO_WIDTH, -1, 0,
			fdt_getprop_u32(blob, node, "reg-io-width", 1));
	if (fdt_hasprop(blob, node, "big-endian"))
		put_bool(&o, UDI_X_PLAT_A_BIG_ENDIAN, 1);
	if (hz != 0)
		put_u32(&o, UDI_X_PLAT_A_CLOCK_FREQUENCY, -1, 0, hz);
	put_bool(&o, UDI_X_PLAT_A_DMA_COHERENT,
		 dma_coherent(blob, node, opts->coherent_default));
	put_u32(&o, UDI_X_PLAT_A_NCLOCKS, -1, 0, (udi_ubit32_t)
		fdt_phandle_count(blob, node, "clocks", "#clock-cells"));
	put_u32(&o, UDI_X_PLAT_A_NRESETS, -1, 0, (udi_ubit32_t)
		fdt_phandle_count(blob, node, "resets", "#reset-cells"));
	put_u32(&o, UDI_X_PLAT_A_NPHYS, -1, 0, (udi_ubit32_t)
		fdt_phandle_count(blob, node, "phys", "#phy-cells"));
	put_bool(&o, UDI_X_PLAT_A_RES_READY, 1);
	for (i = 0; i < ncompat; i++)
		if (fdt_strcmp(fdt_stringlist(blob, node, "compatible", i),
			       PLAT_FB_COMPATIBLE) == 0) {
			plat_fb_from_dt(blob, node, &fb);
			o.n += plat_fb_picture(&fb, o.a + o.n, o.max - o.n);
			break;
		}
	return o.n;
}
