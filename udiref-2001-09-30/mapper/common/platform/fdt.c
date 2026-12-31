/*
 * mapper/common/platform/fdt.c -- freestanding read-only FDT parser.
 * See fdt.h.  Written from the Devicetree Specification v0.4 (chapter 2
 * for #address-cells/#size-cells, ranges, interrupts and phandles;
 * chapter 5 for the blob format).  No code was taken from libfdt or any
 * other parser.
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
#include "fdt.h"

#define FDT_MAGIC	0xd00dfeedU
#define TOK_BEGIN	1U
#define TOK_END_NODE	2U
#define TOK_PROP	3U
#define TOK_NOP		4U
#define TOK_END		9U

#define HDR_TOTALSIZE	4
#define HDR_OFF_STRUCT	8
#define HDR_OFF_STRINGS	12
#define HDR_VERSION	20
#define HDR_LAST_COMP	24
#define HDR_SIZE_STRINGS 32
#define HDR_SIZE_STRUCT	36
#define HDR_LEN		40

typedef const unsigned char *bp_t;

fdt_u32
fdt_cell(const void *val, int i)
{
	bp_t p = (bp_t)val + 4 * i;

	return ((fdt_u32)p[0] << 24) | ((fdt_u32)p[1] << 16) |
	       ((fdt_u32)p[2] << 8) | (fdt_u32)p[3];
}

static fdt_u32
hdr(const void *blob, int off)
{
	return fdt_cell((bp_t)blob + off, 0);
}

int
fdt_strcmp(const char *a, const char *b)
{
	while (*a != '\0' && *a == *b) {
		a++;
		b++;
	}
	return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

fdt_u32
fdt_strlen(const char *s)
{
	fdt_u32 n = 0;

	while (s[n] != '\0')
		n++;
	return n;
}

fdt_u32
fdt_totalsize(const void *blob)
{
	return hdr(blob, HDR_TOTALSIZE);
}

int
fdt_check(const void *blob, fdt_u32 size)
{
	fdt_u32 tot, os, ss, ostr, sstr;

	if (blob == 0 || size < HDR_LEN)
		return FDT_ERR_TRUNCATED;
	if (hdr(blob, 0) != FDT_MAGIC)
		return FDT_ERR_BADMAGIC;
	/* size_dt_struct is a v17 field: older blobs are refused */
	if (hdr(blob, HDR_VERSION) < 17 || hdr(blob, HDR_LAST_COMP) > 17)
		return FDT_ERR_BADVERSION;
	tot = hdr(blob, HDR_TOTALSIZE);
	os = hdr(blob, HDR_OFF_STRUCT);
	ss = hdr(blob, HDR_SIZE_STRUCT);
	ostr = hdr(blob, HDR_OFF_STRINGS);
	sstr = hdr(blob, HDR_SIZE_STRINGS);
	if (tot > size || tot < HDR_LEN)
		return FDT_ERR_TRUNCATED;
	if (os > tot || ss > tot - os || ostr > tot || sstr > tot - ostr)
		return FDT_ERR_TRUNCATED;
	if ((os & 3) != 0 || (ss & 3) != 0 || ss < 8)
		return FDT_ERR_BADSTRUCT;
	return 0;
}

/* ---- the structure block ----------------------------------------------- */

static bp_t
sblk(const void *blob)
{
	return (bp_t)blob + hdr(blob, HDR_OFF_STRUCT);
}

static fdt_u32
ssize(const void *blob)
{
	return hdr(blob, HDR_SIZE_STRUCT);
}

/* bytes of the NUL-terminated string at p, at most max; max+1 if none */
static fdt_u32
bounded_strlen(bp_t p, fdt_u32 max)
{
	fdt_u32 n;

	for (n = 0; n < max; n++)
		if (p[n] == '\0')
			return n;
	return max + 1;
}

/*
 * The token at `off'; *next gets the offset after it (and after its
 * payload).  Returns the token, or 0 on corruption.
 */
static fdt_u32
token(const void *blob, fdt_u32 off, fdt_u32 *next)
{
	fdt_u32 sz = ssize(blob), t, n, len;
	bp_t s = sblk(blob);

	if (off > sz - 4 || (off & 3) != 0)
		return 0;
	t = fdt_cell(s + off, 0);
	off += 4;
	switch (t) {
	case TOK_BEGIN:
		n = bounded_strlen(s + off, sz - off);
		if (n > sz - off - 1)
			return 0;
		off += (n + 1 + 3) & ~3U;
		break;
	case TOK_PROP:
		if (off > sz - 8)
			return 0;
		len = fdt_cell(s + off, 0);
		off += 8;
		if (len > sz - off)
			return 0;
		off += (len + 3) & ~3U;
		break;
	case TOK_END_NODE:
	case TOK_NOP:
	case TOK_END:
		break;
	default:
		return 0;
	}
	if (off > sz)
		return 0;
	*next = off;
	return t;
}

int
fdt_next_node(const void *blob, int node, int *depth)
{
	fdt_u32 off, next, t;
	int d;

	if (node < 0) {
		off = 0;
		for (;;) {
			t = token(blob, off, &next);
			if (t == TOK_NOP) {
				off = next;
				continue;
			}
			if (t != TOK_BEGIN)
				return FDT_ERR_BADSTRUCT;
			*depth = 0;
			return (int)off;
		}
	}
	d = *depth;
	if (token(blob, (fdt_u32)node, &off) != TOK_BEGIN)
		return FDT_ERR_BADSTRUCT;
	for (;;) {
		t = token(blob, off, &next);
		switch (t) {
		case TOK_BEGIN:
			d++;
			if (d > FDT_MAX_DEPTH)
				return FDT_ERR_DEPTH;
			*depth = d;
			return (int)off;
		case TOK_END_NODE:
			d--;
			if (d < 0)
				return FDT_ERR_NOTFOUND;
			break;
		case TOK_PROP:
		case TOK_NOP:
			break;
		case TOK_END:
			return FDT_ERR_NOTFOUND;
		default:
			return FDT_ERR_BADSTRUCT;
		}
		off = next;
	}
}

const char *
fdt_node_name(const void *blob, int node)
{
	fdt_u32 next;

	if (node < 0 || token(blob, (fdt_u32)node, &next) != TOK_BEGIN)
		return 0;
	return (const char *)sblk(blob) + node + 4;
}

int
fdt_parent(const void *blob, int node)
{
	int stack[FDT_MAX_DEPTH + 1];
	int n, d = 0;

	for (n = fdt_next_node(blob, -1, &d); n >= 0;
	     n = fdt_next_node(blob, n, &d)) {
		stack[d] = n;
		if (n == node)
			return d > 0 ? stack[d - 1] : FDT_ERR_NOTFOUND;
	}
	return n;
}

/* `name' equals `comp' (len bytes), or equals it up to an '@' */
static int
name_match(const char *name, const char *comp, fdt_u32 len)
{
	fdt_u32 i;

	for (i = 0; i < len; i++)
		if (name[i] != comp[i])
			return 0;
	return name[len] == '\0' || name[len] == '@';
}

int
fdt_path(const void *blob, const char *path)
{
	int node, d = 0, want;
	const char *c;
	fdt_u32 len;

	node = fdt_next_node(blob, -1, &d);
	if (node < 0 || *path != '/')
		return FDT_ERR_NOTFOUND;
	want = 0;
	while (*path != '\0') {
		int found = FDT_ERR_NOTFOUND;

		while (*path == '/')
			path++;
		if (*path == '\0')
			break;
		for (c = path, len = 0; c[len] != '\0' && c[len] != '/'; len++)
			;
		/* the children of `node' are the next nodes at want+1 */
		for (;;) {
			node = fdt_next_node(blob, node, &d);
			if (node < 0 || d <= want)
				break;
			if (d == want + 1 &&
			    name_match(fdt_node_name(blob, node), path, len)) {
				found = node;
				break;
			}
		}
		if (found < 0)
			return FDT_ERR_NOTFOUND;
		want++;
		path += len;
	}
	return node;
}

const void *
fdt_getprop(const void *blob, int node, const char *name, int *len)
{
	fdt_u32 off, next, t, nameoff, plen;
	bp_t s = sblk(blob);
	fdt_u32 strsz = hdr(blob, HDR_SIZE_STRINGS);
	bp_t strs = (bp_t)blob + hdr(blob, HDR_OFF_STRINGS);

	if (node < 0 || token(blob, (fdt_u32)node, &off) != TOK_BEGIN)
		return 0;
	for (;;) {
		t = token(blob, off, &next);
		if (t == TOK_NOP) {
			off = next;
			continue;
		}
		if (t != TOK_PROP)
			return 0;	/* properties precede subnodes */
		plen = fdt_cell(s + off + 4, 0);
		nameoff = fdt_cell(s + off + 8, 0);
		if (nameoff < strsz &&
		    bounded_strlen(strs + nameoff, strsz - nameoff) <
		    strsz - nameoff &&
		    fdt_strcmp((const char *)strs + nameoff, name) == 0) {
			if (len)
				*len = (int)plen;
			return s + off + 12;
		}
		off = next;
	}
}

int
fdt_hasprop(const void *blob, int node, const char *name)
{
	return fdt_getprop(blob, node, name, 0) != 0;
}

fdt_u32
fdt_getprop_u32(const void *blob, int node, const char *name, fdt_u32 dflt)
{
	int len;
	const void *v = fdt_getprop(blob, node, name, &len);

	return (v != 0 && len == 4) ? fdt_cell(v, 0) : dflt;
}

const char *
fdt_stringlist(const void *blob, int node, const char *name, int idx)
{
	int len, i = 0;
	const char *v = fdt_getprop(blob, node, name, &len);
	fdt_u32 off = 0, n;

	if (v == 0 || len <= 0 || v[len - 1] != '\0')
		return 0;
	while (off < (fdt_u32)len) {
		n = fdt_strlen(v + off);
		if (i++ == idx)
			return v + off;
		off += n + 1;
	}
	return 0;
}

int
fdt_stringlist_count(const void *blob, int node, const char *name)
{
	int n = 0;

	while (fdt_stringlist(blob, node, name, n) != 0)
		n++;
	return n;
}

int
fdt_node_enabled(const void *blob, int node)
{
	int len;
	const char *v = fdt_getprop(blob, node, "status", &len);

	if (v == 0)
		return 1;
	if (len <= 0 || v[len - 1] != '\0')
		return 0;
	return fdt_strcmp(v, "okay") == 0 || fdt_strcmp(v, "ok") == 0;
}

int
fdt_node_by_phandle(const void *blob, fdt_u32 ph)
{
	int n, d = 0;

	if (ph == 0 || ph == 0xFFFFFFFFU)
		return FDT_ERR_NOTFOUND;
	for (n = fdt_next_node(blob, -1, &d); n >= 0;
	     n = fdt_next_node(blob, n, &d))
		if (fdt_getprop_u32(blob, n, "phandle", 0) == ph ||
		    fdt_getprop_u32(blob, n, "linux,phandle", 0) == ph)
			return n;
	return n;
}

/* ---- addresses ------------------------------------------------------------ */

/* cells -> 64-bit value (the low two cells; higher ones must be 0) */
static int
cells64(const void *v, int n, fdt_u64 *out)
{
	int i;

	out->hi = out->lo = 0;
	for (i = 0; i < n - 2; i++)
		if (fdt_cell(v, i) != 0)
			return FDT_ERR_NOTRANSLATE;
	if (n >= 2)
		out->hi = fdt_cell(v, n - 2);
	if (n >= 1)
		out->lo = fdt_cell(v, n - 1);
	return 0;
}

static int
u64_lt(fdt_u64 a, fdt_u64 b)
{
	return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo);
}

static fdt_u64
u64_add(fdt_u64 a, fdt_u64 b)
{
	fdt_u64 r;

	r.lo = a.lo + b.lo;
	r.hi = a.hi + b.hi + (r.lo < a.lo);
	return r;
}

static fdt_u64
u64_sub(fdt_u64 a, fdt_u64 b)
{
	fdt_u64 r;

	r.lo = a.lo - b.lo;
	r.hi = a.hi - b.hi - (a.lo < b.lo);
	return r;
}

/* cell counts, clamped so that arithmetic on them cannot overflow: a
 * value past FDT_MAX_CELLS comes back as FDT_MAX_CELLS + 1 and every
 * caller refuses it */
static int
clamp_cells(fdt_u32 v)
{
	return v > FDT_MAX_CELLS ? FDT_MAX_CELLS + 1 : (int)v;
}

static int
addr_cells(const void *blob, int bus)
{
	return clamp_cells(fdt_getprop_u32(blob, bus, "#address-cells", 2));
}

static int
size_cells(const void *blob, int bus)
{
	return clamp_cells(fdt_getprop_u32(blob, bus, "#size-cells", 1));
}

/* translate `a' (an address on `bus') to the root's address space */
static int
translate(const void *blob, int bus, fdt_u64 *a)
{
	while (bus >= 0) {
		int up = fdt_parent(blob, bus), len, ac, pac, sc, ent, i;
		const void *r;

		if (up < 0)
			return 0;		/* bus is the root */
		r = fdt_getprop(blob, bus, "ranges", &len);
		if (r == 0)
			return FDT_ERR_NOTRANSLATE;	/* private bus */
		if (len > 0) {
			ac = addr_cells(blob, bus);
			sc = size_cells(blob, bus);
			pac = addr_cells(blob, up);
			if (ac > FDT_MAX_CELLS || pac > FDT_MAX_CELLS ||
			    sc > 2 || ac + pac + sc == 0)
				return FDT_ERR_BADVALUE;
			ent = 4 * (ac + pac + sc);
			if (len % ent != 0)
				return FDT_ERR_BADVALUE;
			for (i = 0; i < len / ent; i++) {
				const unsigned char *e =
					(const unsigned char *)r + i * ent;
				fdt_u64 c, p, s;

				if (cells64(e, ac, &c) != 0 ||
				    cells64(e + 4 * ac, pac, &p) != 0 ||
				    cells64(e + 4 * (ac + pac), sc, &s) != 0)
					continue;
				if (!u64_lt(*a, c) &&
				    u64_lt(u64_sub(*a, c), s)) {
					*a = u64_add(u64_sub(*a, c), p);
					break;
				}
			}
			if (i == len / ent)
				return FDT_ERR_NOTRANSLATE;
		}
		bus = up;
	}
	return 0;
}

int
fdt_nreg(const void *blob, int node)
{
	int bus = fdt_parent(blob, node), len, ent;

	if (bus < 0 || fdt_getprop(blob, node, "reg", &len) == 0)
		return 0;
	if (addr_cells(blob, bus) > FDT_MAX_CELLS || size_cells(blob, bus) > 2)
		return 0;
	ent = 4 * (addr_cells(blob, bus) + size_cells(blob, bus));
	return (ent > 0 && len % ent == 0) ? len / ent : 0;
}

int
fdt_reg(const void *blob, int node, int idx, fdt_u64 *base, fdt_u64 *size)
{
	int bus = fdt_parent(blob, node), len, ac, sc, ent, e;
	const unsigned char *v;

	if (bus < 0)
		return FDT_ERR_NOTFOUND;
	v = fdt_getprop(blob, node, "reg", &len);
	if (v == 0)
		return FDT_ERR_NOTFOUND;
	ac = addr_cells(blob, bus);
	sc = size_cells(blob, bus);
	if (ac > FDT_MAX_CELLS || sc > 2)
		return FDT_ERR_BADVALUE;
	ent = 4 * (ac + sc);
	if (ent == 0 || len % ent != 0)
		return FDT_ERR_BADVALUE;
	if (idx < 0 || idx >= len / ent)
		return FDT_ERR_NOTFOUND;
	v += idx * ent;
	if ((e = cells64(v, ac, base)) != 0 ||
	    (e = cells64(v + 4 * ac, sc, size)) != 0)
		return e;
	return translate(blob, bus, base);
}

/* ---- interrupts ----------------------------------------------------------- */

static int
irq_parent(const void *blob, int node)
{
	int n = node;

	while (n >= 0) {
		int len;
		const void *v = fdt_getprop(blob, n, "interrupt-parent", &len);

		if (v != 0 && len == 4)
			return fdt_node_by_phandle(blob, fdt_cell(v, 0));
		n = fdt_parent(blob, n);
	}
	return FDT_ERR_NOTFOUND;
}

int
fdt_irq(const void *blob, int node, int idx, int *ctrl, fdt_u32 *cells,
	int max)
{
	int len, ic, i, k, pos, p;
	const void *v;

	v = fdt_getprop(blob, node, "interrupts-extended", &len);
	if (v != 0) {
		if (len % 4 != 0)
			return FDT_ERR_BADVALUE;
		for (pos = 0, i = 0; pos < len / 4; i++) {
			p = fdt_node_by_phandle(blob, fdt_cell(v, pos));
			if (p < 0)
				return FDT_ERR_BADVALUE;
			ic = (int)fdt_getprop_u32(blob, p, "#interrupt-cells",
						  0xFFFFFFFFU);
			if (ic < 0 || ic > 8 || pos + 1 + ic > len / 4)
				return FDT_ERR_BADVALUE;
			if (i == idx) {
				*ctrl = p;
				for (k = 0; k < ic && k < max; k++)
					cells[k] = fdt_cell(v, pos + 1 + k);
				return ic;
			}
			pos += 1 + ic;
		}
		return FDT_ERR_NOTFOUND;
	}
	v = fdt_getprop(blob, node, "interrupts", &len);
	if (v == 0)
		return FDT_ERR_NOTFOUND;
	p = irq_parent(blob, node);
	if (p < 0)
		return FDT_ERR_BADVALUE;
	ic = (int)fdt_getprop_u32(blob, p, "#interrupt-cells", 0xFFFFFFFFU);
	if (ic <= 0 || ic > 8 || len % (4 * ic) != 0)
		return FDT_ERR_BADVALUE;
	if (idx < 0 || idx >= len / (4 * ic))
		return FDT_ERR_NOTFOUND;
	*ctrl = p;
	for (k = 0; k < ic && k < max; k++)
		cells[k] = fdt_cell(v, idx * ic + k);
	return ic;
}

int
fdt_nirq(const void *blob, int node)
{
	int n = 0, c;
	fdt_u32 cells[8];

	while (fdt_irq(blob, node, n, &c, cells, 8) >= 0)
		n++;
	return n;
}

/* ---- phandle lists (clocks, resets, phys, ...) ----------------------------- */

int
fdt_phandle_args(const void *blob, int node, const char *list,
		 const char *cells_name, int idx, int *provider,
		 fdt_u32 *args, int max)
{
	int len, pos, i, n, k, p;
	const void *v = fdt_getprop(blob, node, list, &len);

	if (v == 0)
		return FDT_ERR_NOTFOUND;
	if (len % 4 != 0)
		return FDT_ERR_BADVALUE;
	for (pos = 0, i = 0; pos < len / 4; i++) {
		fdt_u32 ph = fdt_cell(v, pos);

		p = ph == 0 ? FDT_ERR_NOTFOUND : fdt_node_by_phandle(blob, ph);
		n = p < 0 ? 0 : (int)fdt_getprop_u32(blob, p, cells_name, 0);
		if (n < 0 || n > 8 || pos + 1 + n > len / 4)
			return FDT_ERR_BADVALUE;
		if (i == idx) {
			if (p < 0)
				return FDT_ERR_NOTFOUND;	/* empty slot */
			*provider = p;
			for (k = 0; k < n && k < max; k++)
				args[k] = fdt_cell(v, pos + 1 + k);
			return n;
		}
		pos += 1 + n;
	}
	return FDT_ERR_NOTFOUND;
}

int
fdt_phandle_count(const void *blob, int node, const char *list,
		  const char *cells_name)
{
	int len, pos, i, n, p;
	const void *v = fdt_getprop(blob, node, list, &len);

	if (v == 0 || len % 4 != 0)
		return 0;
	for (pos = 0, i = 0; pos < len / 4; i++) {
		fdt_u32 ph = fdt_cell(v, pos);

		p = ph == 0 ? FDT_ERR_NOTFOUND : fdt_node_by_phandle(blob, ph);
		n = p < 0 ? 0 : (int)fdt_getprop_u32(blob, p, cells_name, 0);
		if (n < 0 || n > 8 || pos + 1 + n > len / 4)
			return i;
		pos += 1 + n;
	}
	return i;
}
