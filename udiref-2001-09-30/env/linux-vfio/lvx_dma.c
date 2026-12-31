/*
 * env/linux-vfio/lvx_dma.c -- contract group (e): DMA.
 *
 * Memory.  The DMA backend (lvx_dma_be_t) hands out CHUNKS that are
 * contiguous in the device's address space and already mapped for it:
 *   type1 IOMMU   anonymous memory mapped at an IOVA the backend picks
 *                 below 4 GiB (VFIO_IOMMU_MAP_DMA): any size;
 *   no-IOMMU      a hugepage: physically contiguous, its physical address
 *                 from /proc/self/pagemap, refused if above max_bus;
 *   mock          heap memory at a fake bus address that is NOT its VA.
 * This file carves chunks into blocks.  The allocator's bookkeeping lives
 * in the heap, never inside DMA memory, so a device cannot corrupt it.
 * Chunks are kept until the process ends (the pool only grows to its
 * high-water mark: no IOMMU map/unmap churn per frame).
 *
 * Addresses.  A block has a CPU address (blk_va) and a bus address
 * (blk_bus).  Only blk_bus ever reaches a scatter/gather element; only
 * blk_va is ever dereferenced.  The mock backend makes them differ, so a
 * mix-up shows as a device-side bus error in the tests.
 *
 * udi_dma_mem_alloc: one block, filled into the s/g list (one element per
 * UDI_DMA_ELEMENT_LENGTH_BITS run).  udi_dma_buf_map: the buffer bytes are
 * BOUNCED through one block (copied in for UDI_DMA_OUT, zeroed otherwise
 * so no stale host data is exposed to the device); udi_dma_buf_unmap
 * copies UDI_DMA_IN data back into the buffer.
 *
 * C90, freestanding.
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
#include <udi_env.h>
#include "lvx_core.h"

#define LVX_PAGE	4096UL
#define LVX_CHUNK_MIN	(64UL * 1024UL)	/* smallest chunk asked of the backend */
#define LVX_BLK_ALIGN	64UL		/* no two blocks share a cache line */
#define LVX_MAX_ALIGN	(2UL * 1024UL * 1024UL)

typedef struct lvx_chunk {
	struct lvx_chunk *next;
	unsigned char *va;
	unsigned long bus;
	unsigned long size;
	struct lvx_blk *blks;		/* sorted by offset */
} lvx_chunk_t;

typedef struct lvx_blk {
	struct lvx_blk *next;
	lvx_chunk_t *chunk;
	unsigned long off;
	unsigned long size;
} lvx_blk_t;

static const lvx_dma_be_t *dma_be;
static lvx_chunk_t *chunks;
static unsigned long pool_bytes, live_bytes;

void
lvx_dma_backend(const lvx_dma_be_t *be)
{
	dma_be = be;
}

unsigned long
lvx_dma_pool_bytes(void)
{
	return pool_bytes;
}

unsigned long
lvx_dma_live_bytes(void)
{
	return live_bytes;
}

void
lvx_dma_fence(void)
{
	__sync_synchronize();
}

static unsigned char *
blk_va(lvx_blk_t *b)
{
	return b->chunk->va + b->off;
}

static unsigned long
blk_bus(lvx_blk_t *b)
{
	return b->chunk->bus + b->off;
}

/* Place `size' bytes in chunk c, aligned on the BUS address, ending at or
 * below max_bus.  Returns the new block or NULL. */
static lvx_blk_t *
chunk_place(lvx_chunk_t *c, unsigned long size, unsigned long align,
	    unsigned long max_bus)
{
	lvx_blk_t **pp, *b;
	unsigned long gap_start = 0, gap_end, off;

	for (pp = &c->blks;; pp = &(*pp)->next) {
		gap_end = *pp != NULL ? (*pp)->off : c->size;
		off = ((c->bus + gap_start + align - 1) & ~(align - 1)) - c->bus;
		if (off >= gap_start && off <= gap_end && gap_end - off >= size &&
		    c->bus + off + (size - 1) >= c->bus + off &&
		    c->bus + off + (size - 1) <= max_bus) {
			b = lvx_mem_alloc(sizeof *b, 0, UDI_WAITOK);
			b->chunk = c;
			b->off = off;
			b->size = size;
			b->next = *pp;
			*pp = b;
			live_bytes += size;
			return b;
		}
		if (*pp == NULL)
			return NULL;
		gap_start = (*pp)->off + (*pp)->size;
	}
}

static lvx_blk_t *
blk_alloc(unsigned long size, unsigned long align, unsigned long max_bus)
{
	lvx_chunk_t *c;
	lvx_blk_t *b;
	unsigned long want, bus = 0, got = 0;
	void *va;

	if (size == 0)
		size = 1;
	if (align < LVX_BLK_ALIGN)
		align = LVX_BLK_ALIGN;
	for (c = chunks; c != NULL; c = c->next)
		if ((b = chunk_place(c, size, align, max_bus)) != NULL)
			return b;
	if (dma_be == NULL)
		return NULL;
	want = size + (align > LVX_PAGE ? align : 0);
	if (want < LVX_CHUNK_MIN)
		want = LVX_CHUNK_MIN;
	want = (want + LVX_PAGE - 1) & ~(LVX_PAGE - 1);
	va = dma_be->alloc(dma_be->ctx, want, max_bus, &bus, &got);
	if (va == NULL)
		return NULL;
	if ((bus & (LVX_PAGE - 1)) != 0 || got < want ||
	    bus + (got - 1) < bus || bus + (got - 1) > max_bus) {
		lvx_printf("linux-vfio: DMA backend %s returned a bad chunk\n",
			   dma_be->name);
		dma_be->free(dma_be->ctx, va, bus, got);
		return NULL;
	}
	c = lvx_mem_alloc(sizeof *c, 0, UDI_WAITOK);
	c->va = va;
	c->bus = bus;
	c->size = got;
	c->blks = NULL;
	c->next = chunks;
	chunks = c;
	pool_bytes += got;
	return chunk_place(c, size, align, max_bus);
}

static void
blk_free(lvx_blk_t *b)
{
	lvx_blk_t **pp;

	if (b == NULL)
		return;
	for (pp = &b->chunk->blks; *pp != NULL; pp = &(*pp)->next)
		if (*pp == b) {
			*pp = b->next;
			live_bytes -= b->size;
			lvx_mem_free(b);
			return;
		}
	lvx_assert_fail("DMA block not in its chunk", __FILE__, __LINE__);
}

/* ---- constraints --------------------------------------------------------- */

#define CV(attr, code)	_UDI_CONSTRAINT_VAL(attr, code)

static unsigned long
bits_mask(udi_ubit32_t bits)
{
	if (bits >= 8 * sizeof (unsigned long))
		return ~0UL;
	return (1UL << bits) - 1;
}

static unsigned long
bits_align(udi_ubit32_t bits)
{
	unsigned long a;

	if (bits > 21)
		bits = 21;		/* 2 MiB: a hugepage chunk */
	a = 1UL << bits;
	return a > LVX_MAX_ALIGN ? LVX_MAX_ALIGN : a;
}

udi_status_t
lvx_dma_prepare(_udi_dma_handle_t *dmah)
{
	lvx_dma_t *o = &dmah->dma_osinfo;
	udi_ubit32_t *attr = dmah->dma_constraints->attributes;
	udi_ubit32_t dbits = CV(attr, UDI_DMA_DATA_ADDRESSABLE_BITS);
	udi_ubit32_t sbits = CV(attr, UDI_DMA_SCGTH_ADDRESSABLE_BITS);
	udi_ubit32_t lbits = CV(attr, UDI_DMA_ELEMENT_LENGTH_BITS);

	udi_memset(o, 0, sizeof *o);
	o->max_bus = bits_mask(dbits < sbits ? dbits : sbits);
	o->align = bits_align(CV(attr, UDI_DMA_ELEMENT_ALIGNMENT_BITS));
	/* 0 means no limit; keep each element's start aligned */
	o->max_elem = lbits == 0 || lbits >= 31 ? 0x80000000UL
					        : (1UL << lbits) - 1;
	if (o->max_elem >= o->align)
		o->max_elem &= ~(o->align - 1);
	o->max_elems = CV(attr, UDI_DMA_SCGTH_MAX_ELEMENTS);
	o->no_partial = (udi_ubit8_t)CV(attr, UDI_DMA_NO_PARTIAL);
	return UDI_OK;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v, int swap)
{
	int i;

	for (i = 0; i < 4; i++)
		p[swap ? 3 - i : i] = (udi_ubit8_t)(v >> (8 * i));
}

/* Describe [bus, bus+len) in dmah->dma_scgth.  Returns 0, or -1 if the s/g
 * list itself cannot be placed. */
static int
fill_scgth(_udi_dma_handle_t *dmah, unsigned long bus, udi_size_t len)
{
	lvx_dma_t *o = &dmah->dma_osinfo;
	udi_scgth_t *sg = &dmah->dma_scgth;
	udi_ubit32_t *attr = dmah->dma_constraints->attributes;
	int wide, swap = sg->scgth_must_swap ? 1 : 0;
	unsigned long n, i, esz, chunk_len, end = bus + (len ? len - 1 : 0);
	udi_ubit8_t *el;
	lvx_blk_t *lb = NULL;

	if (o->elems != NULL || o->list_blk != NULL)
		lvx_dma_scgth_free(dmah);	/* never leak an older list */
	if (!(sg->scgth_format & (UDI_SCGTH_32 | UDI_SCGTH_64)))
		sg->scgth_format |= end > 0xffffffffUL ? UDI_SCGTH_64
						       : UDI_SCGTH_32;
	wide = (sg->scgth_format & UDI_SCGTH_32) == 0;
	if (!wide && end > 0xffffffffUL)
		return -1;		/* the pool honours max_bus; paranoia */
	esz = wide ? sizeof (udi_scgth_element_64_t)
		   : sizeof (udi_scgth_element_32_t);
	n = len == 0 ? 1 : (len + o->max_elem - 1) / o->max_elem;
	if (sg->scgth_format & UDI_SCGTH_DMA_MAPPED) {
		/* the device reads the list: it lives in DMA memory */
		lb = blk_alloc(n * esz,
			       bits_align(CV(attr, UDI_DMA_SCGTH_ALIGNMENT_BITS)),
			       bits_mask(CV(attr, UDI_DMA_SCGTH_ADDRESSABLE_BITS)));
		if (lb == NULL)
			return -1;
		el = blk_va(lb);
	} else {
		el = lvx_mem_alloc(n * esz, 0, UDI_WAITOK);
	}
	udi_memset(el, 0, n * esz);
	for (i = 0; i < n; i++) {
		chunk_len = len - i * o->max_elem;
		if (chunk_len > o->max_elem)
			chunk_len = o->max_elem;
		if (wide) {
			udi_scgth_element_64_t *e =
				(udi_scgth_element_64_t *)(el + i * esz);
			unsigned long a = bus + i * o->max_elem;
			udi_ubit8_t *ab = (udi_ubit8_t *)&e->block_busaddr;

			/* little-endian 64-bit value (swapped as a whole) */
			put32(ab + (swap ? 4 : 0), (udi_ubit32_t)a, swap);
			put32(ab + (swap ? 0 : 4), (udi_ubit32_t)
			      (sizeof (unsigned long) > 4 ? a >> 16 >> 16 : 0),
			      swap);
			put32((udi_ubit8_t *)&e->block_length,
			      (udi_ubit32_t)chunk_len, swap);
		} else {
			udi_scgth_element_32_t *e =
				(udi_scgth_element_32_t *)(el + i * esz);

			put32((udi_ubit8_t *)&e->block_busaddr,
			      (udi_ubit32_t)(bus + i * o->max_elem), swap);
			put32((udi_ubit8_t *)&e->block_length,
			      (udi_ubit32_t)chunk_len, swap);
		}
	}
	sg->scgth_num_elements = (udi_ubit16_t)n;
	if (wide)
		sg->scgth_elements.el64p = (udi_scgth_element_64_t *)el;
	else
		sg->scgth_elements.el32p = (udi_scgth_element_32_t *)el;
	udi_memset(&sg->scgth_first_segment, 0,
		   sizeof sg->scgth_first_segment);
	if (lb != NULL) {
		/* DMA_MAPPED: where the device finds the list */
		if (wide) {
			udi_ubit8_t *ab = (udi_ubit8_t *)
				&sg->scgth_first_segment.el64.block_busaddr;

			put32(ab, (udi_ubit32_t)blk_bus(lb), 0);
			put32(ab + 4, (udi_ubit32_t)(sizeof (unsigned long) > 4
				      ? blk_bus(lb) >> 16 >> 16 : 0), 0);
			sg->scgth_first_segment.el64.block_length =
				(udi_ubit32_t)(n * esz);
		} else {
			sg->scgth_first_segment.el32.block_busaddr =
				(udi_ubit32_t)blk_bus(lb);
			sg->scgth_first_segment.el32.block_length =
				(udi_ubit32_t)(n * esz);
		}
		o->list_blk = lb;
		o->elems = NULL;
	} else {
		o->elems = el;
		o->list_blk = NULL;
	}
	lvx_dma_fence();
	return 0;
}

void
lvx_dma_scgth_free(_udi_dma_handle_t *dmah)
{
	lvx_dma_t *o = &dmah->dma_osinfo;

	if (o->elems != NULL)
		lvx_mem_free(o->elems);
	blk_free(o->list_blk);
	o->elems = NULL;
	o->list_blk = NULL;
	dmah->dma_scgth.scgth_num_elements = 0;
	dmah->dma_scgth.scgth_elements.el32p = NULL;
}

/* ---- udi_dma_mem_alloc ----------------------------------------------- */

void *
lvx_dma_mem_alloc(_udi_dma_handle_t *dmah, udi_size_t size, int flags)
{
	lvx_dma_t *o = &dmah->dma_osinfo;
	lvx_blk_t *b = blk_alloc(size, o->align, o->max_bus);

	/* the env reports this allocation as one bus-contiguous object and
	 * cannot take NULL back (R5): without memory the process stops */
	if (b == NULL || fill_scgth(dmah, blk_bus(b), size) < 0) {
		lvx_printf("linux-vfio: no DMA memory for %u bytes below "
			   "bus 0x%x (hugepages reserved?)\n",
			   (udi_ubit32_t)size, (udi_ubit32_t)o->max_bus);
		lvx_env_quiesce();
		lvx_host_abort();
	}
	if (!(flags & UDI_MEM_NOZERO))
		udi_memset(blk_va(b), 0, size);
	o->mem_blk = b;
	lvx_dma_fence();
	return blk_va(b);
}

void
lvx_dma_mem_free(_udi_dma_handle_t *dmah)
{
	blk_free(dmah->dma_osinfo.mem_blk);
	dmah->dma_osinfo.mem_blk = NULL;
}

/* ---- udi_dma_buf_map / unmap ----------------------------------------- */

static udi_size_t
buf_held(_udi_buf_t *buf)
{
	_udi_buf_dataseg_t *s;
	udi_size_t n = 0;

	for (s = buf->buf_contents; s != NULL; s = s->bd_next)
		n += s->bd_end - s->bd_start;
	return n;
}

/* Copy logical bytes [off, off+len) the buffer stores into dst; bytes it
 * does not store read as zero. */
static void
buf_get(_udi_buf_t *buf, udi_size_t off, udi_ubit8_t *dst, udi_size_t len)
{
	_udi_buf_dataseg_t *s;
	udi_size_t pos = 0, n, a, b;

	udi_memset(dst, 0, len);
	for (s = buf->buf_contents; s != NULL && pos < off + len;
	     s = s->bd_next) {
		n = s->bd_end - s->bd_start;
		a = pos > off ? pos : off;
		b = pos + n < off + len ? pos + n : off + len;
		if (a < b)
			udi_memcpy(dst + (a - off), s->bd_start + (a - pos),
				   b - a);
		pos += n;
	}
}

static void
heap_xfree(void *context, udi_ubit8_t *space, udi_size_t size)
{
	(void)context;
	(void)size;
	lvx_mem_free(space);
}

/* env/common/udi_buf.c (not in a header) */
void _udi_mem_overwrite_buf(const void *src_mem, udi_size_t src_len,
			    _udi_buf_t *dst_buf, udi_size_t dst_off,
			    udi_size_t dst_len);

/* Does the buffer's data live in memory the env does not own (the
 * first non-empty segment decides, as in udi_buf.c)? */
static udi_boolean_t
buf_external(_udi_buf_t *buf)
{
	_udi_buf_dataseg_t *s;

	for (s = buf->buf_contents; s != NULL; s = s->bd_next)
		if (s->bd_start != s->bd_end)
			return s->bd_memblk->bm_external ? TRUE : FALSE;
	return FALSE;
}

static _udi_xbops_t heap_xbops = { heap_xfree, NULL, NULL };

/* Copy a UDI_DMA_IN bounce back into the buffer. */
static void
bounce_back(_udi_dma_handle_t *dmah)
{
	lvx_dma_t *o = &dmah->dma_osinfo;
	_udi_buf_t *buf = dmah->dma_buf;
	udi_ubit8_t *src = blk_va(o->bounce), *mem;
	udi_size_t off = o->map_off, len = o->map_len, held, total, z0, z1,
		   size;

	if (buf == NULL || len == 0)
		return;
	held = buf_held(buf);
	if (off + len <= held) {
		_udi_mem_overwrite_buf(src, len, buf, off, len);
		return;
	}
	if (buf_external(buf)) {
		/* not ours to replace: keep what fits */
		lvx_printf("linux-vfio: DMA_IN into an external buffer "
			   "holding %u of %u bytes: truncated\n",
			   (udi_ubit32_t)held, (udi_ubit32_t)(off + len));
		if (off < held)
			_udi_mem_overwrite_buf(src, held - off, buf, off,
					       held - off);
		return;
	}
	/*
	 * The buffer does not store those bytes yet (an Rx buffer that was
	 * only reserved): give it heap memory holding [0, off+len).
	 * _udi_buf_write_sync sets buf_size to that length; keep the size
	 * udi_dma_buf_unmap asked for.
	 */
	size = buf->buf.buf_size;
	total = off + len;
	mem = lvx_mem_alloc(total, UDI_MEM_NOZERO, UDI_WAITOK);
	buf_get(buf, 0, mem, off);
	udi_memcpy(mem + off, src, len);
	z0 = z1 = 0;
	_udi_buf_write_sync(mem, total, total, buf, &z0, &z1, &heap_xbops,
			    NULL);
	buf->buf.buf_size = size;
}

static void
bounce_drop(_udi_dma_handle_t *dmah)
{
	blk_free(dmah->dma_osinfo.bounce);
	dmah->dma_osinfo.bounce = NULL;
	dmah->dma_osinfo.map_len = 0;
}

udi_boolean_t
lvx_dma_buf_map(_udi_dma_handle_t *dmah, _udi_alloc_marshal_t *allocm,
		int waitflag)
{
	lvx_dma_t *o = &dmah->dma_osinfo;
	udi_size_t start, end, len, cap;
	udi_status_t st = UDI_OK;
	lvx_blk_t *b;

	/* a partial mapping continues: finish the previous piece first */
	if (o->bounce != NULL) {
		if (dmah->dma_buf_flags & UDI_DMA_IN)
			bounce_back(dmah);
		bounce_drop(dmah);
		lvx_dma_scgth_free(dmah);
	}
	start = dmah->dma_buf_offset;
	end = dmah->dma_buf_base + dmah->dma_maplen;
	len = end > start ? end - start : 0;
	cap = len;
	if (o->max_elems != 0 && o->max_elem <= ((udi_size_t)-1) / o->max_elems &&
	    cap > o->max_elem * o->max_elems)
		cap = o->max_elem * o->max_elems;
	if (cap < len && o->no_partial) {
		st = UDI_STAT_RESOURCE_UNAVAIL;
		goto done;
	}
	b = blk_alloc(cap, o->align, o->max_bus);
	if (b == NULL) {
		if (waitflag == UDI_NOWAIT)
			return FALSE;	/* retried from the alloc daemon */
		st = UDI_STAT_RESOURCE_UNAVAIL;
		goto done;
	}
	if (dmah->dma_buf_flags & UDI_DMA_OUT)
		buf_get(dmah->dma_buf, start, blk_va(b), cap);
	else
		udi_memset(blk_va(b), 0, cap);
	o->bounce = b;
	o->map_off = start;
	o->map_len = cap;
	if (fill_scgth(dmah, blk_bus(b), cap) < 0) {
		bounce_drop(dmah);
		st = UDI_STAT_RESOURCE_UNAVAIL;
		goto done;
	}
	dmah->dma_buf_offset = start + cap;
done:
	allocm->_u.dma_buf_map_result.scgth = &dmah->dma_scgth;
	allocm->_u.dma_buf_map_result.complete =
		st == UDI_OK && dmah->dma_buf_offset >= end;
	allocm->_u.dma_buf_map_result.status = st;
	allocm->_u.dma_buf_map_request.state = 255;
	return TRUE;
}

void
lvx_dma_buf_map_discard(_udi_alloc_marshal_t *allocm)
{
	_udi_dma_handle_t *dmah = allocm->_u.dma_buf_map_result.dmah;

	bounce_drop(dmah);
	lvx_dma_scgth_free(dmah);
}

void
lvx_dma_buf_unmap(_udi_dma_handle_t *dmah)
{
	if (dmah->dma_osinfo.bounce == NULL)
		return;
	if (dmah->dma_buf_flags & UDI_DMA_IN)
		bounce_back(dmah);
	bounce_drop(dmah);
}

void
lvx_dma_release(_udi_dma_handle_t *dmah)
{
	bounce_drop(dmah);
	lvx_dma_scgth_free(dmah);
	lvx_dma_mem_free(dmah);
}
