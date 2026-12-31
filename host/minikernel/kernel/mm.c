/*
 * host/minikernel/kernel/mm.c -- physical page allocator and MMIO mapping.
 *
 * A bitmap over the first 4 GiB (one bit per 4 KiB page, 1 = in use),
 * seeded from the platform RAM map.  Allocation is first-fit over
 * contiguous runs, so callers get physically contiguous memory; with the
 * identity map from boot.S, a pointer is also the bus address.  Every
 * allocation is below 4 GiB, which satisfies every 32-bit DMA engine.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mk.h"

#define MAX_PAGES	(1UL << 20)		/* 4 GiB */
static mk_u32 bitmap[MAX_PAGES / 32];
static unsigned long npages, nfree, hint;

extern char _kernel_end[];
extern mk_u64 boot_pml4[], boot_pdpt[], boot_pd[];

#define USED(i)		((bitmap[(i) >> 5] >> ((i) & 31)) & 1U)
#define SET(i)		(bitmap[(i) >> 5] |= 1U << ((i) & 31))
#define CLR(i)		(bitmap[(i) >> 5] &= ~(1U << ((i) & 31)))

static void
add_ram(mk_u64 addr, mk_u64 len)
{
	mk_u64 a = (addr + MK_PAGE - 1) / MK_PAGE;
	mk_u64 z = (addr + len) / MK_PAGE;

	for (; a < z && a < MAX_PAGES; a++) {
		CLR(a);
		nfree++;
		if (a + 1 > npages)
			npages = a + 1;
	}
}

void
mk_mm_init(mk_u32 addr, mk_u32 len)
{
	unsigned long i, first;

	memset(bitmap, 0xFF, sizeof bitmap);
#ifdef MK_VIRT
	add_ram(addr, len);
#else
	/* Multiboot v1 memory map. The size precedes each entry. */
	mk_uptr p = addr, end = (mk_uptr)addr + len;
	struct mb_mmap { mk_u32 size; mk_u64 addr, len; mk_u32 type; } __attribute__((packed));

	while (p < end) {
		const struct mb_mmap *e = (const struct mb_mmap *)p;

		if (e->type == 1)
			add_ram(e->addr, e->len);
		p += e->size + 4;
	}
#endif
	/* Reserve the kernel and everything below it. */
	first = ((mk_uptr)_kernel_end + MK_PAGE - 1) / MK_PAGE;
	for (i = 0; i < first && i < npages; i++)
		if (!USED(i)) {
			SET(i);
			nfree--;
		}
	hint = first;
}

void *
mk_pages_alloc(unsigned long n)
{
	unsigned long i, run = 0, start = 0, pass;

	if (n == 0)
		return 0;
	for (pass = 0; pass < 2; pass++) {
		for (i = pass ? 0 : hint; i < npages; i++) {
			if (USED(i)) {
				run = 0;
				continue;
			}
			if (run++ == 0)
				start = i;
			if (run == n) {
				for (i = start; i < start + n; i++)
					SET(i);
				nfree -= n;
				hint = start + n;
				memset((void *)(start * MK_PAGE), 0, n * MK_PAGE);
				return (void *)(start * MK_PAGE);
			}
		}
		run = 0;
	}
	return 0;
}

void
mk_pages_free(void *p, unsigned long n)
{
	unsigned long i = (mk_uptr)p / MK_PAGE;

	for (; n; n--, i++) {
		if (!USED(i))
			mk_panic("mk_pages_free: page %lx not in use", i);
		CLR(i);
		nfree++;
	}
}

#ifdef MK_VIRT
#define KERNEL_FROM	(VIRT_RAM / MK_PAGE)
#else
#define KERNEL_FROM	0
#endif

int
mk_pages_reserve(mk_u64 pa, mk_u64 len)
{
	/* The numbers may come from firmware: the sum must not wrap. */
	mk_u64 last = len - 1 > ~pa ? ~(mk_u64)0 : pa + len - 1;
	mk_u64 i, first = pa / MK_PAGE, end = last / MK_PAGE + 1;

	if (first < ((mk_uptr)_kernel_end + MK_PAGE - 1) / MK_PAGE && end > KERNEL_FROM)
		return 0;
	/* What is in use here is no free RAM in the memory map, where firmware has
	 * its pictures as a rule. */
	for (i = first; i < end && i < npages; i++)
		if (!USED(i)) {
			SET(i);
			nfree--;
		}
	return 1;
}

unsigned long
mk_pages_free_count(void)
{
	return nfree;
}

#ifdef MK_VIRT
#ifdef __aarch64__
extern mk_u64 _l1[];		/* one entry for each GiB */
#endif

void *
mk_mmio_map(mk_u64 pa, mk_u64 len)
{
	/* Devices are below RAM, and always mapped. */
	if (pa < VIRT_RAM && len <= VIRT_RAM - pa)
		return (void *)pa;
	/* So is RAM, for a table or a picture that the firmware left there. */
	if (pa >= VIRT_RAM && pa < VIRT_RAM_END && len <= VIRT_RAM_END - pa)
		return (void *)pa;
#ifdef __aarch64__
	/* QEMU puts memory devices such as NVDIMMs from 2 GiB up. boot.S leaves
	 * the upper half of the 4 GiB address space empty: map whole GiB there,
	 * with the attributes that it uses for devices. */
	if (pa >= 0x80000000UL && pa < 0x100000000UL && len <= 0x100000000UL - pa) {
		mk_u64 a;

		for (a = pa & ~0x3FFFFFFFUL; a < pa + len; a += 0x40000000UL)
			_l1[a >> 30] = a | 0x0060000000000401UL;
		__asm__ __volatile__("dsb ishst; isb" ::: "memory");
		return (void *)pa;
	}
#endif
	return 0;
}
#else
/*
 * Identity-map [pa, pa+len) with uncached 2 MiB pages.  Below 4 GiB the
 * boot map already covers it (PCD from 3 GiB up, where firmware puts
 * BARs); a BAR below 3 GiB gets PCD set; above 4 GiB, page directories
 * (and a PDPT, past 512 GiB) are added on demand.
 */
void *
mk_mmio_map(mk_u64 pa, mk_u64 len)
{
	mk_u64 a, *pdpt, *pd;

	/* ISA memory shares its large page with the kernel. The MTRRs that the
	 * firmware sets keep it uncached. */
	if (pa + len <= 0x100000)
		return (void *)pa;
	for (a = pa & ~0x1FFFFFUL; a < pa + len; a += 0x200000UL) {
		unsigned long i4 = (a >> 39) & 511, i3 = (a >> 30) & 511,
			      i2 = (a >> 21) & 511;

		if (!(boot_pml4[i4] & 1)) {
			pdpt = mk_pages_alloc(1);
			if (pdpt == 0)
				return 0;
			boot_pml4[i4] = (mk_uptr)pdpt | 3;
		}
		pdpt = (mk_u64 *)(boot_pml4[i4] & ~0xFFFUL);
		if (!(pdpt[i3] & 1)) {
			pd = mk_pages_alloc(1);
			if (pd == 0)
				return 0;
			pdpt[i3] = (mk_uptr)pd | 3;
		}
		pd = (mk_u64 *)(pdpt[i3] & ~0xFFFUL);
		if ((pd[i2] & 0x19) != 0x19) {
			pd[i2] = a | 0x83 | 0x18;	/* P RW PS PWT PCD */
			__asm__ __volatile__("invlpg (%0)" :: "r"(a) : "memory");
		}
	}
	(void)boot_pdpt;
	(void)boot_pd;
	return (void *)pa;
}
#endif
