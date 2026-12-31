/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Page tables in memory, for both kinds of hardware. An entry is empty (its
 * low half is 0), a page, or a link to a table that is not empty. The
 * functions go down one level at a time, so they call themselves up to three
 * times deep. What they visit is limited by the tables that exist: 512 entries
 * in each of up to MAX_CHUNKS * CHUNK_PAGES.
 */
#include "iommu.h"

#define ENTRIES	512

/* ---- 64 bits in C90 --------------------------------------------------------- */

udi_boolean_t
below(u64_t a, u64_t b)
{
	return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo);
}

u64_t
plus(u64_t a, u64_t b)
{
	a.lo += b.lo;
	a.hi += b.hi + (a.lo < b.lo);
	return a;
}

u64_t
minus(u64_t a, u64_t b)
{
	u64_t d;

	d.lo = a.lo - b.lo;
	d.hi = a.hi - b.hi - (a.lo < b.lo);
	return d;
}

u64_t
size_mask(int level)
{
	int bits = 12 + 9 * (level - 1);
	u64_t m;

	m.lo = bits < 32 ? (1UL << bits) - 1 : 0xFFFFFFFFUL;
	m.hi = bits < 32 ? 0 : (1UL << (bits - 32)) - 1;
	return m;
}

/* The entry for an address in a table of this level. */
static int
entry_of(u64_t a, int level)
{
	int bits = 12 + 9 * (level - 1);

	if (bits >= 32)
		return (int)(a.hi >> (bits - 32) & (ENTRIES - 1));
	return (int)((a.lo >> bits | (a.hi << 1) << (31 - bits)) & (ENTRIES - 1));
}

static udi_boolean_t
aligned(u64_t a, u64_t mask)
{
	return !(a.lo & mask.lo) && !(a.hi & mask.hi);
}

/* The last byte of [from, end] in the entry that holds from. */
static u64_t
entry_end(u64_t from, u64_t end, u64_t mask)
{
	from.lo |= mask.lo;
	from.hi |= mask.hi;
	return below(from, end) ? from : end;
}

static u64_t
after(u64_t a)
{
	u64_t one;

	one.hi = 0;
	one.lo = 1;
	return plus(a, one);
}

/* ---- pages ------------------------------------------------------------------- */

static chunk_t *
chunk_of(rdata_t *rd, udi_ubit32_t bus, int *page)
{
	int i;

	for (i = 0; i < rd->n_chunks; i++)
		if (bus - rd->chunk[i].mem.bus < CHUNK_PAGES * PAGE) {
			*page = (int)((bus - rd->chunk[i].mem.bus) / PAGE);
			return &rd->chunk[i];
		}
	udi_assert(0);		/* only addresses of page_alloc() are in tables */
	return NULL;
}

udi_ubit32_t *
page_va(rdata_t *rd, udi_ubit32_t bus)
{
	int page;
	chunk_t *c = chunk_of(rd, bus, &page);

	return (udi_ubit32_t *)((udi_ubit8_t *)c->mem.va + (udi_ubit32_t)page * PAGE);
}

udi_dma_handle_t
page_handle(rdata_t *rd, udi_ubit32_t bus)
{
	int page;

	return chunk_of(rd, bus, &page)->mem.dmah;
}

udi_ubit32_t
page_alloc(rdata_t *rd)
{
	int i, page = 0;
	chunk_t *c;

	for (i = 0; i < rd->n_chunks; i++) {
		c = &rd->chunk[i];
		if (c->free == 0)
			continue;
		while (!(c->free >> page & 1))
			page++;
		c->free &= ~(1UL << page);
		udi_memset((udi_ubit8_t *)c->mem.va + (udi_ubit32_t)page * PAGE, 0, PAGE);
		udi_dma_mem_barrier(c->mem.dmah);	/* before a link to it */
		return c->mem.bus + (udi_ubit32_t)page * PAGE;
	}
	return 0;
}

void
page_stale(rdata_t *rd, udi_ubit32_t bus)
{
	int page;
	chunk_t *c = chunk_of(rd, bus, &page);

	c->stale |= 1UL << page;
}

void
pages_forgotten(rdata_t *rd)
{
	int i;

	for (i = 0; i < rd->n_chunks; i++) {
		rd->chunk[i].free |= rd->chunk[i].stale;
		rd->chunk[i].stale = 0;
	}
}

/* ---- entries ------------------------------------------------------------------- */

/* The low half makes an entry valid. It comes last and goes first. */
void
entry_set(udi_ubit32_t *e, udi_ubit32_t lo, udi_ubit32_t hi, udi_dma_handle_t dmah)
{
	volatile udi_ubit32_t *v = e;

	v[1] = to_le32(hi);
	udi_dma_mem_barrier(dmah);
	v[0] = to_le32(lo);
}

void
entry_clear(udi_ubit32_t *e)
{
	volatile udi_ubit32_t *v = e;

	v[0] = 0;
	v[1] = 0;
}

static udi_ubit32_t
low_half(const udi_ubit32_t *table, int i)
{
	return from_le32(table[2 * i]);
}

/* ---- ranges ---------------------------------------------------------------------- */

static udi_boolean_t
used(rdata_t *rd, udi_ubit32_t bus, int level, u64_t start, u64_t end)
{
	const udi_ubit32_t *table = page_va(rd, bus);
	u64_t mask = size_mask(level), last;
	udi_ubit32_t lo;

	for (;; start = after(last)) {
		last = entry_end(start, end, mask);
		lo = low_half(table, entry_of(start, level));
		if (lo != 0 && (rd->hw->is_leaf(lo, level) ||
				used(rd, lo & ~0xFFFUL, level - 1, start, last)))
			return TRUE;
		if (!below(last, end))
			return FALSE;
	}
}

udi_boolean_t
range_used(rdata_t *rd, const domain_t *dom, u64_t start, u64_t end)
{
	return used(rd, dom->root, rd->levels, start, end);
}

/* The size of the page that holds an address, less 1. 0 if there is none. */
static u64_t
page_mask(rdata_t *rd, const domain_t *dom, u64_t a)
{
	udi_ubit32_t bus = dom->root, lo;
	u64_t none;
	int level;

	for (level = rd->levels; level > 0; level--) {
		lo = low_half(page_va(rd, bus), entry_of(a, level));
		if (lo == 0)
			break;
		if (rd->hw->is_leaf(lo, level))
			return size_mask(level);
		bus = lo & ~0xFFFUL;
	}
	none.hi = none.lo = 0;
	return none;
}

udi_boolean_t
range_splits(rdata_t *rd, const domain_t *dom, u64_t start, u64_t end)
{
	return !aligned(start, page_mask(rd, dom, start)) ||
	       !aligned(after(end), page_mask(rd, dom, end));
}

/* Nothing is mapped in the range yet, so each entry that it covers is empty. */
static udi_boolean_t
map(rdata_t *rd, udi_ubit32_t bus, int level, u64_t start, u64_t end, u64_t phys,
    udi_ubit32_t flags)
{
	udi_ubit32_t *table = page_va(rd, bus), e[2], next;
	u64_t mask = size_mask(level), last;
	int i;

	for (;; start = after(last)) {
		last = entry_end(start, end, mask);
		i = entry_of(start, level);
		if (level <= rd->leaf_level && aligned(start, mask) &&
		    aligned(after(last), mask) && aligned(phys, mask)) {
			rd->hw->leaf(e, phys, flags, level);
			entry_set(table + 2 * i, e[0], e[1], page_handle(rd, bus));
		} else {
			next = low_half(table, i) & ~0xFFFUL;
			if (next == 0) {
				next = page_alloc(rd);
				if (next == 0)
					return FALSE;
				rd->hw->link(e, next, level - 1);
				entry_set(table + 2 * i, e[0], e[1], page_handle(rd, bus));
			}
			if (!map(rd, next, level - 1, start, last, phys, flags))
				return FALSE;
		}
		if (!below(last, end))
			return TRUE;
		phys = plus(phys, after(minus(last, start)));
	}
}

/* Empty the entries. TRUE: so is the table now. */
static udi_boolean_t
unmap(rdata_t *rd, udi_ubit32_t bus, int level, u64_t start, u64_t end)
{
	udi_ubit32_t *table = page_va(rd, bus), lo;
	u64_t mask = size_mask(level), last;
	int i;

	for (;; start = after(last)) {
		last = entry_end(start, end, mask);
		i = entry_of(start, level);
		lo = low_half(table, i);
		if (lo != 0 && rd->hw->is_leaf(lo, level))
			entry_clear(table + 2 * i);
		else if (lo != 0 && unmap(rd, lo & ~0xFFFUL, level - 1, start, last)) {
			entry_clear(table + 2 * i);
			page_stale(rd, lo & ~0xFFFUL);
		}
		if (!below(last, end))
			break;
	}
	for (i = 0; i < ENTRIES; i++)
		if (table[2 * i] != 0)
			return FALSE;
	return TRUE;
}

void
range_unmap(rdata_t *rd, const domain_t *dom, u64_t start, u64_t end)
{
	(void)unmap(rd, dom->root, rd->levels, start, end);
}

udi_boolean_t
range_map(rdata_t *rd, const domain_t *dom, u64_t start, u64_t end, u64_t phys,
	  udi_ubit32_t flags)
{
	if (map(rd, dom->root, rd->levels, start, end, phys, flags))
		return TRUE;
	range_unmap(rd, dom, start, end);	/* the part that was done */
	return FALSE;
}

void
tables_drop(rdata_t *rd, const domain_t *dom)
{
	u64_t start, end = size_mask(rd->levels + 1);

	start.hi = start.lo = 0;
	range_unmap(rd, dom, start, end);
	page_stale(rd, dom->root);
}
