/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The heap: the memory of kit_start() and of host_more_memory(). First fit in a list of
 * free blocks in the order of their addresses, as in the minikernel. It also looks at the
 * memory that the kernel hands over, because an allocator that is wrong shows much later
 * and somewhere else.
 */
#include "kit.h"

#define UNIT	32UL			/* of blocks, and the size of their headers */
#define USED	0x55444955UL
#define FREE	0x46524545UL
#define MIN_START	(128UL * 1024)	/* less is not enough for any driver */
#define MIN_MORE	(64UL * 1024)	/* what we ask for at a time, at least */

struct block { size_t size; struct block *next; unsigned long mark; size_t need; };
struct area { struct area *next; uintptr_t end; };	/* at the start of each */

static struct block *free_blocks;
static struct area *areas;
static size_t used, most, total;
static size_t refused, short_of;	/* the last request without memory, and what drivers wait for */
static int alloc_waits;

size_t kit_heap_used(void) { return used; }
size_t kit_heap_most(void) { return most; }
size_t kit_heap_size(void) { return total; }
size_t kit_heap_short(void) { return short_of; }

/* ---- memory from the kernel ---- */

void
kit_check_memory(const char *from, void *memory, size_t size, unsigned align)
{
	static const char here[] = "";
	uintptr_t start = (uintptr_t)memory, end = start + size, p;
	size_t at;
	const struct area *a;
	const char *what = NULL;

	if (start & (align - 1))
		kit_stop("%s gave memory at %s, which is not aligned to %u bytes.\n"
			 "  Round the address up before you hand it over.",
			 from, kit_address(start), (udi_ubit32_t)align);
	if (end < start)
		kit_stop("%s gave %s bytes at %s: that goes past the last address.", from,
			 kit_number(size), kit_address(start));
	if ((uintptr_t)&start >= start && (uintptr_t)&start < end)
		what = "the stack that your kernel is running on";
	else if (((uintptr_t)&areas >= start && (uintptr_t)&areas < end) ||
		 ((uintptr_t)here >= start && (uintptr_t)here < end) ||
		 ((uintptr_t)kit_check_memory >= start && (uintptr_t)kit_check_memory < end))
		what = "a part of your kernel itself";
	for (a = areas; a != NULL && what == NULL; a = a->next)
		if (start < a->end && (uintptr_t)a < end)
			what = "memory that the kit already has";
	if (what == NULL && kit_dma_has(start, end))
		what = "memory that the kit has for DMA";
	if (what != NULL)
		kit_stop("%s gave %s bytes at %s, and %s is in there.\n"
			 "  Your allocator hands out memory that is in use.",
			 from, kit_number(size), kit_address(start), what);
	/* All pages first, then the check: this also finds memory that is there twice. */
	for (at = 0; at < size && size - at >= sizeof p; at += 4096) {
		p = start + at;
		*(volatile uintptr_t *)p = p ^ 0x5A5A5A5AUL;
	}
	cpu_fence();
	for (at = 0; at < size && size - at >= sizeof p; at += 4096) {
		p = start + at;
		if (*(volatile uintptr_t *)p != (p ^ 0x5A5A5A5AUL))
			kit_stop("%s gave %s bytes at %s, but the memory at %s does not keep what the\n"
				 "  kit writes. Is there RAM, and is it mapped to be written to?",
				 from, kit_number(size), kit_address(start), kit_address(p));
	}
}

static void
insert(struct block *b)
{
	struct block **p, *before = NULL;

	b->mark = FREE;
	for (p = &free_blocks; *p != NULL && *p < b; p = &(*p)->next)
		before = *p;
	b->next = *p;
	*p = b;
	if (b->next != NULL && (uintptr_t)b + b->size == (uintptr_t)b->next) {
		b->size += b->next->size;
		b->next = b->next->next;
	}
	if (before != NULL && (uintptr_t)before + before->size == (uintptr_t)b) {
		before->size += b->size;
		before->next = b->next;
	}
}

static void
add_area(void *memory, size_t size)
{
	struct area *a = memory;
	uintptr_t start = ((uintptr_t)memory + sizeof *a + UNIT - 1) & ~(UNIT - 1);
	struct block *b = (struct block *)start;

	a->end = (uintptr_t)memory + size;
	a->next = areas;
	areas = a;
	total += size;
	b->size = (a->end - start) & ~(UNIT - 1);
	insert(b);
}

void
kit_heap_start(void *memory, size_t size)
{
	if (memory == NULL)
		kit_stop("kit_start() got no memory (NULL). Did your allocator fail?");
	if (size < MIN_START)
		kit_stop("kit_start() got only %s bytes of memory. The kit needs at least %s,\n"
			 "  and 1 MiB is a good start.", kit_number(size), kit_number(MIN_START));
	kit_check_memory("the caller of kit_start()", memory, size, 16);
	add_area(memory, size);
}

static int
more(size_t need)
{
	size_t want = need + UNIT + sizeof(struct area) + 16, got = 0;
	void *memory;

	if (want < MIN_MORE)
		want = MIN_MORE;
	memory = host_more_memory(want, &got);
	if (memory == NULL)
		return 0;
	if (got < want)
		kit_stop("host_more_memory(%s, &got) returned memory, but set got to %s.\n"
			 "  It must be the size of the memory, and that at least what was asked for.",
			 kit_number(want), kit_number(got));
	kit_check_memory("host_more_memory()", memory, got, 16);
	add_area(memory, got);
	return 1;
}

/* ---- blocks ---- */

static struct block **
find(size_t need)
{
	struct block **p;

	for (p = &free_blocks; *p != NULL; p = &(*p)->next) {
		if ((*p)->mark != FREE)
			kit_stop("the heap is damaged at %s. Something wrote to memory that belongs to\n"
				 "  the kit: your kernel, a stack that is too small, or a driver.",
				 kit_address((uintptr_t)*p));
		if ((*p)->size >= need)
			return p;
	}
	return NULL;
}

static void *
take(size_t size)
{
	size_t need = UNIT + ((size + UNIT - 1) & ~(UNIT - 1));
	struct block **p, *b, *rest;

	if (need < size || ((p = find(need)) == NULL && (!more(need) || (p = find(need)) == NULL)))
		return NULL;
	b = *p;
	if (b->size >= need + 2 * UNIT) {
		rest = (struct block *)((uintptr_t)b + need);
		rest->size = b->size - need;
		rest->next = b->next;
		rest->mark = FREE;
		b->size = need;
		*p = rest;
	} else {
		*p = b->next;
	}
	b->mark = USED;
	b->need = need;
	used += need;
	if (used > most)
		most = used;
	return (void *)((uintptr_t)b + UNIT);
}

void
kit_free(void *memory)
{
	struct block *b = (struct block *)((uintptr_t)memory - UNIT);

	if (memory == NULL)
		return;
	if (b->mark != USED)
		kit_stop("the memory at %s was freed twice, or something wrote over the kit's heap:\n"
			 "  your kernel, a stack that is too small, or a driver.",
			 kit_address((uintptr_t)memory));
	used -= b->need;
	insert(b);
}

static void __attribute__((noreturn))
heap_full(size_t size)
{
	kit_stop("the heap is full: %s bytes wanted, %s of %s in use.\n  %s", kit_number(size),
		 kit_number(used), kit_number(total), host_more_memory == kit_no_memory ?
		 "Give kit_start() more, or write host_more_memory()." :
		 "host_more_memory() returned NULL.");
}

void *
osdep_mem_alloc(udi_size_t size, int flags, int sleep_ok)
{
	void *memory = take(size);

	if (memory == NULL) {
		if (sleep_ok != UDI_NOWAIT)
			heap_full(size);
		refused = size;
		return NULL;
	}
	if (!(flags & UDI_MEM_NOZERO))
		udi_memset(memory, 0, size);
	return memory;
}

void osdep_mem_free(void *memory) { kit_free(memory); }
void *kit_alloc(size_t size) { return osdep_mem_alloc(size, 0, UDI_WAITOK); }

/* The environment has put a driver's request into its queue, mostly because there was no
 * memory for it. Others who were refused, as kit_net_send() can be, do not wait. */
void
osdep_new_alloc(void)
{
	alloc_waits = 1;
	if (refused > short_of) {
		if (short_of == 0)
			kit_print(KIT_SAYS "the heap is full: a driver waits for %s bytes, %s of %s in use.\n",
				  kit_number(refused), kit_number(used), kit_number(total));
		short_of = refused;
	}
	refused = 0;
}

/* The environment's queue of allocations. It takes a block for each and cannot wait, so
 * look first whether there is one. */
int
kit_alloc_work(void)
{
	int did = 0;

	while (alloc_waits) {
		if (short_of != 0 && find(short_of + 2 * UNIT) == NULL)
			break;
		if (!_udi_alloc_daemon_work())
			alloc_waits = 0, short_of = 0;
		else
			did = 1;
	}
	return did;
}

void
kit_heap_give_up(void)
{
	if (short_of != 0)
		heap_full(short_of);
}
