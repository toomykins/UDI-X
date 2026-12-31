/*
 * mapper/common/platform/fdt.h -- a small, freestanding, read-only parser
 * for flattened device trees (FDT / .dtb, Devicetree Specification
 * v0.4, chapter 5), for the udi_x_platform enumeration.
 *
 * C90, no libc, no allocation, no recursion.  Every access is bounds
 * checked against the blob's header, so a corrupt blob yields errors,
 * never wild reads.  Node handles are byte offsets of FDT_BEGIN_NODE
 * tokens inside the structure block (as in libfdt; >= 0), errors < 0.
 *
 * 64-bit quantities are carried as two 32-bit halves so that the code
 * stays C90 on ILP32 targets (i686, rv32) without `long long'.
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
#ifndef FDT_PLAT_H
#define FDT_PLAT_H

typedef unsigned int	fdt_u32;	/* 32 bits on every target here */

typedef struct {
	fdt_u32	hi, lo;
} fdt_u64;

#define FDT_ERR_BADMAGIC	(-1)
#define FDT_ERR_BADVERSION	(-2)
#define FDT_ERR_TRUNCATED	(-3)	/* an offset or length past the end */
#define FDT_ERR_BADSTRUCT	(-4)	/* unknown token, bad nesting */
#define FDT_ERR_NOTFOUND	(-5)
#define FDT_ERR_BADVALUE	(-6)	/* a property with an impossible size */
#define FDT_ERR_DEPTH		(-7)	/* deeper than FDT_MAX_DEPTH */
#define FDT_ERR_NOTRANSLATE	(-8)	/* address outside every `ranges' */

#define FDT_MAX_DEPTH		16	/* nesting levels we walk */
#define FDT_MAX_CELLS		4	/* #address-cells we translate */

/* 0 if `blob' (at most `size' bytes readable) is a usable FDT, else < 0. */
int fdt_check(const void *blob, fdt_u32 size);
fdt_u32 fdt_totalsize(const void *blob);

/*
 * Depth-first walk.  fdt_next_node(blob, -1, &depth) is the root (depth
 * 0); each later call returns the next node in document order and sets
 * depth; < 0 at the end (FDT_ERR_NOTFOUND) or on corruption.
 */
int fdt_next_node(const void *blob, int node, int *depth);
/* "serial@10000000" (the root is ""); NULL on error */
const char *fdt_node_name(const void *blob, int node);
/* parent of `node', or < 0 for the root */
int fdt_parent(const void *blob, int node);
/* "/soc/serial@10000000": the node, or < 0 */
int fdt_path(const void *blob, const char *path);
int fdt_node_by_phandle(const void *blob, fdt_u32 phandle);

/* value and length of a property, NULL if absent */
const void *fdt_getprop(const void *blob, int node, const char *name,
			int *len);
/* a 1-cell property; `dflt' if absent or not 4 bytes */
fdt_u32 fdt_getprop_u32(const void *blob, int node, const char *name,
			fdt_u32 dflt);
int fdt_hasprop(const void *blob, int node, const char *name);
/* Nth string of a string list property (`compatible'), NULL past end */
const char *fdt_stringlist(const void *blob, int node, const char *name,
			   int idx);
int fdt_stringlist_count(const void *blob, int node, const char *name);
/* 1 if `status' is absent, "okay" or "ok" */
int fdt_node_enabled(const void *blob, int node);

/* big-endian cell i of a property value */
fdt_u32 fdt_cell(const void *val, int i);

/*
 * `reg' entry `idx' of `node', translated through every parent's
 * `ranges' to a CPU physical address.  Returns 0, FDT_ERR_NOTFOUND past
 * the last entry, or another error.  fdt_nreg counts the entries.
 */
int fdt_reg(const void *blob, int node, int idx, fdt_u64 *base,
	    fdt_u64 *size);
int fdt_nreg(const void *blob, int node);

/*
 * Interrupt `idx' of `node' (`interrupts' with `interrupt-parent', or
 * `interrupts-extended'): the controller node and its specifier cells
 * (at most `max').  Returns the cell count, FDT_ERR_NOTFOUND past the
 * end, or another error.  `interrupt-map' nexus nodes are not followed:
 * the controller returned is then the nexus.
 */
int fdt_irq(const void *blob, int node, int idx, int *ctrl,
	    fdt_u32 *cells, int max);
int fdt_nirq(const void *blob, int node);

/*
 * Entry `idx' of a phandle-with-arguments list such as `clocks' or
 * `resets' (cells counted by the provider's `cells_name', e.g.
 * "#clock-cells").  Returns the argument count and sets *provider.
 */
int fdt_phandle_args(const void *blob, int node, const char *list,
		     const char *cells_name, int idx, int *provider,
		     fdt_u32 *args, int max);
int fdt_phandle_count(const void *blob, int node, const char *list,
		      const char *cells_name);

/* string helpers (no libc) */
int fdt_strcmp(const char *a, const char *b);
fdt_u32 fdt_strlen(const char *s);

#endif /* FDT_PLAT_H */
