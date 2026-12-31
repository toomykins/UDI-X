/*
 * host/minikernel/kernel/main.c -- boot: console, memory, interrupts,
 * PCI, then the UDI environment and the device tests (test.c).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mk.h"
#include "mk_udi.h"
#include "group.h"

void mk_console_init(void);
void mk_mm_init(mk_u32 mmap_addr, mk_u32 mmap_len);
void mk_intr_init(void);
void mk_pci_scan(void);
int  mk_tests(void);

/* The PC always has an IDE controller. Only the ATA test loads it. */
static int ata;

int
mk_ata_boot(void)
{
	return ata;
}

#ifdef __x86_64__
struct mb_info {
	mk_u32 flags, mem_lower, mem_upper, boot_device, cmdline;
	mk_u32 mods_count, mods_addr, syms[4], mmap_length, mmap_addr;
};

/* The QEMU multiboot loader prepends the image name to -append. */
static const char *
boot_option(const struct mb_info *mbi)
{
	const char *cmd;

	if (!(mbi->flags & (1U << 2)))
		return "";
	cmd = (const char *)(mk_uptr)mbi->cmdline;
	while (*cmd && *cmd != ' ')
		cmd++;
	while (*cmd == ' ')
		cmd++;
	return cmd;
}
#endif

void
kmain(mk_uptr boot_info)		/* multiboot information or device tree */
{
#ifdef __x86_64__
	const struct mb_info *mbi = (const struct mb_info *)boot_info;
	const char *option = boot_option(mbi);
	int pc = strlen(option) == 5 && !memcmp(option, "mk=pc", 5);
#elif defined(__aarch64__)
	int i;
#endif
	mk_u64 t0;
	int fails;

	mk_console_init();
#ifdef MK_VIRT
	mk_printf("\nmk: minikernel (" VIRT_ARCH ", QEMU virt), UDI hosted in-kernel\n");
	mk_mm_init(VIRT_RAM, VIRT_LIMIT - VIRT_RAM);
#else
	mk_printf("\nmk: minikernel (x86_64, monolithic), UDI hosted in-kernel\n");
	if (!(mbi->flags & (1U << 6)))
		mk_panic("no multiboot memory map");
	ata = strlen(option) == 6 && !memcmp(option, "mk=ata", 6);
	mk_mm_init(mbi->mmap_addr, mbi->mmap_length);
#endif
	mk_printf("mk: %lu KiB free\n", mk_pages_free_count() * 4);
	mk_intr_init();
	mk_pci_scan();
	mk_group_init();
#ifdef MK_VIRT
	if (mk_group() && mk_group()->compatible)
		mk_plat_init(boot_info, mk_group()->compatible);
#endif
#ifdef __x86_64__
	if (pc)
		mk_pc_devices();
#elif defined(__aarch64__)
	/* Only the HD Audio boot uses -icount with sleep disabled. */
	for (i = 0; !mk_group() && i < mk_pci_count(); i++) {
		const mk_pci_dev_t *p = mk_pci_dev(i);

		if (p->cls == 4 && p->sub == 3)
			mk_arm64_poll_idle = 1;
	}
#endif

	t0 = mk_ticks;
	if (mk_udi_start() != 0)
		mk_panic("UDI environment failed to start");
	mk_printf("mk: UDI started in %lu ms\n", (unsigned long)(mk_ticks - t0));
	fails = mk_tests();
	mk_exit(fails ? 1 : 0);
}
