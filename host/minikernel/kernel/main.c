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

int mk_standalone;
static mk_fb_t boot_fb;

const mk_fb_t *mk_boot_fb(void) { return boot_fb.size ? &boot_fb : 0; }

#ifdef __x86_64__
struct mb_info {
	mk_u32 flags, mem_lower, mem_upper, boot_device, cmdline;
	mk_u32 mods_count, mods_addr, syms[4], mmap_length, mmap_addr;
	mk_u32 drives_length, drives_addr, config_table, boot_loader_name, apm_table;
	mk_u32 vbe_control_info, vbe_mode_info;
	mk_u16 vbe_mode, vbe_interface_seg, vbe_interface_off, vbe_interface_len;
	mk_u32 fb_addr_lo, fb_addr_hi, fb_pitch, fb_width, fb_height;
	mk_u8 fb_bpp, fb_type;
	/* Red, green, blue: lowest bit, bits. The specification has them here, but
	 * its multiboot.h and GRUB have two unused bytes first. */
	mk_u8 fb_colour[8];
};
#define MB_CMDLINE	(1U << 2)
#define MB_MMAP		(1U << 6)
#define MB_FRAMEBUFFER	(1U << 12)
#define MB_FB_RGB	1

/* A copy: the boot loader's may lie in memory that the kernel allocates later. The
 * image's path in front can be long. */
static char cmdline[4096 + 256];

/* The QEMU multiboot loader prepends the image name to -append. */
static const char *
boot_option(void)
{
	const char *cmd = cmdline;

	while (*cmd && *cmd != ' ')
		cmd++;
	while (*cmd == ' ')
		cmd++;
	return cmd;
}

/* The value of the word NAME=VALUE. Its length, or -1 without the word. */
int
mk_boot_word(const char *name, char *buf, unsigned long size)
{
	const char *p = cmdline;
	unsigned long n = strlen(name), len = 0;

	for (;;) {
		while (*p == ' ')
			p++;
		if (!*p)
			return -1;
		if (memcmp(p, name, n) == 0 && p[n] == '=')
			break;
		while (*p && *p != ' ')
			p++;
	}
	for (p += n + 1; p[len] && p[len] != ' '; len++)
		if (len + 1 < size)
			buf[len] = p[len];
	if (size)
		buf[len < size ? len : size - 1] = 0;
	return (int)len;
}

static mk_u32
colour(const mk_u8 *field)
{
	return field[0] > 31 || field[1] == 0 || field[1] > 32U - field[0] ? 0 :
	       (0xFFFFFFFFU >> (32 - field[1])) << field[0];
}

/* What the boot loader says about the screen. Multiboot does not tell how much
 * memory there is: count on the lines alone. */
static void
find_fb(const struct mb_info *mbi)
{
	/* No colour has 0 bits, so that tells the two places apart. */
	const mk_u8 *c = mbi->fb_colour + (mbi->fb_colour[1] ? 0 : 2);
	mk_fb_t *fb = &boot_fb;

	if (!(mbi->flags & MB_FRAMEBUFFER) || mbi->fb_type != MB_FB_RGB)
		return;
	fb->base = (mk_u64)mbi->fb_addr_hi << 32 | mbi->fb_addr_lo;
	fb->size = (mk_u64)mbi->fb_pitch * mbi->fb_height;
	fb->width = mbi->fb_width;
	fb->height = mbi->fb_height;
	fb->stride = mbi->fb_pitch;
	fb->bpp = mbi->fb_bpp;
	fb->red = colour(c);
	fb->green = colour(c + 2);
	fb->blue = colour(c + 4);
}
#else
#ifdef __aarch64__
#include "fbinfo.h"
static void
find_fb(void)
{
	const fbinfo_t *i = (const fbinfo_t *)FBINFO_AT;

	if (i->magic != FBINFO_MAGIC)
		return;
	boot_fb.base = i->base;
	boot_fb.size = i->size;
	boot_fb.width = i->width;
	boot_fb.height = i->height;
	boot_fb.stride = i->stride;
	boot_fb.bpp = i->bpp;
	boot_fb.red = i->red;
	boot_fb.green = i->green;
	boot_fb.blue = i->blue;
}
#endif

int
mk_boot_word(const char *name, char *buf, unsigned long size)
{
	(void)name; (void)buf; (void)size;
	return -1;
}
#endif

void
kmain(mk_uptr boot_info)		/* multiboot information or device tree */
{
#ifdef __x86_64__
	const struct mb_info *mbi = (const struct mb_info *)boot_info;
	const char *option;
	unsigned long i;
	int pc;
#elif defined(__aarch64__)
	int i;
#endif
	mk_u64 t0;
	int fails;

#ifdef __x86_64__
	if (mbi->flags & MB_CMDLINE)
		for (i = 0; i < sizeof cmdline - 1 &&
			    ((const char *)(mk_uptr)mbi->cmdline)[i]; i++)
			cmdline[i] = ((const char *)(mk_uptr)mbi->cmdline)[i];
	option = boot_option();
	pc = strlen(option) == 5 && !memcmp(option, "mk=pc", 5);
	mk_standalone = mk_boot_word("group", 0, 0) >= 0;
	find_fb(mbi);
#elif defined(__aarch64__)
	find_fb();
#endif
	mk_console_init();
#ifdef MK_VIRT
	mk_printf("\nmk: minikernel (" VIRT_ARCH ", QEMU virt), UDI hosted in-kernel\n");
	mk_mm_init(VIRT_RAM, VIRT_LIMIT - VIRT_RAM);
#else
	mk_printf("\nmk: minikernel (x86_64, monolithic), UDI hosted in-kernel\n");
	if (!(mbi->flags & MB_MMAP))
		mk_panic("no multiboot memory map");
	ata = strlen(option) == 6 && !memcmp(option, "mk=ata", 6);
	mk_mm_init(mbi->mmap_addr, mbi->mmap_length);
#endif
	mk_printf("mk: %lu KiB free\n", mk_pages_free_count() * 4);
	if (boot_fb.size) {
		mk_printf("mk: framebuffer at %lx: %ux%u, %u bits, stride %u, masks %x %x %x\n",
			  boot_fb.base, boot_fb.width, boot_fb.height, boot_fb.bpp,
			  boot_fb.stride, boot_fb.red, boot_fb.green, boot_fb.blue);
		if (!mk_pages_reserve(boot_fb.base, boot_fb.size))
			mk_panic("the framebuffer is where the kernel is");
	}
	if (mk_standalone) {
		/* Somebody's PC. The group comes first, to have a screen for what
		 * goes wrong, and nobody touches the PCI devices. */
		mk_group_init();
		mk_intr_init();
	} else {
		mk_intr_init();
		mk_pci_scan();
		mk_group_init();
	}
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
