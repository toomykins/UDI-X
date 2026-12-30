/*
 * host/minikernel/kernel/main.c -- boot: console, memory, interrupts,
 * PCI, then the UDI environment and the device tests (test.c).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-2-Clause
 */
#include "mk.h"
#include "mk_udi.h"

void mk_console_init(void);
void mk_mm_init(mk_u32 mmap_addr, mk_u32 mmap_len);
void mk_intr_init(void);
void mk_pci_scan(void);
int  mk_tests(void);

#ifndef __riscv
struct mb_info {
	mk_u32 flags, mem_lower, mem_upper, boot_device, cmdline;
	mk_u32 mods_count, mods_addr, syms[4], mmap_length, mmap_addr;
};
#endif

void
kmain(mk_u32 mbi_pa)
{
#ifndef __riscv
	const struct mb_info *mbi = (const struct mb_info *)(mk_uptr)mbi_pa;
#endif
	mk_u64 t0;
	int fails;

	mk_console_init();
#ifdef __riscv
	(void)mbi_pa;
	mk_printf("\nmk: minikernel (rv64, QEMU virt), UDI hosted in-kernel\n");
	mk_mm_init(VIRT_RAM, VIRT_LIMIT - VIRT_RAM);
#else
	mk_printf("\nmk: minikernel (x86_64, monolithic), UDI hosted in-kernel\n");
	if (!(mbi->flags & (1U << 6)))
		mk_panic("no multiboot memory map");
	mk_mm_init(mbi->mmap_addr, mbi->mmap_length);
#endif
	mk_printf("mk: %lu KiB free\n", mk_pages_free_count() * 4);
	mk_intr_init();
	mk_pci_scan();

	t0 = mk_ticks;
	if (mk_udi_start() != 0)
		mk_panic("UDI environment failed to start");
	mk_printf("mk: UDI started in %lu ms\n", (unsigned long)(mk_ticks - t0));
	fails = mk_tests();
	mk_exit(fails ? 1 : 0);
}
