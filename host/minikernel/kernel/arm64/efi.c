/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A UEFI program that starts the AArch64 kernel, for the test groups that boot from
 * firmware. It notes where the firmware's framebuffer is, ends the boot services and
 * leaves the machine as QEMU's ELF loader would: MMU off, the kernel at its address
 * and the device tree at the start of RAM. uefi_image.py builds it. After the UEFI
 * Specification 2.10, and only for QEMU's virt board. */
#include "../fbinfo.h"

typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned int u32;
typedef unsigned long u64;
typedef struct { u32 a; u16 b, c; u8 d[8]; } guid_t;

typedef struct text_out { void *reset; u64 (*string)(struct text_out *, const u16 *); } text_out_t;

typedef struct {			/* 4.4 */
	u8	header[24];
	void	*raise_tpl, *restore_tpl, *allocate_pages, *free_pages;
	u64	(*memory_map)(u64 *size, void *map, u64 *key, u64 *each, u32 *version);
	void	*others[21];
	u64	(*exit_boot_services)(void *image, u64 key);
	void	*more[10];
	u64	(*locate_protocol)(const guid_t *, void *, void **);
} boot_services_t;

typedef struct {			/* 4.3 */
	u8	header[24];
	void	*vendor;
	u64	revision;
	void	*in_handle, *in, *out_handle;
	text_out_t *out;
	void	*err_handle, *err, *runtime;
	boot_services_t *boot;
	u64	tables;
	struct { guid_t id; const u8 *table; } *table;
} system_table_t;

typedef struct {			/* 12.9 */
	void	*query, *set, *blt;
	struct {
		u32	max, mode;
		struct {
			u32	version, width, height, format, red, green, blue, reserved, scan_line;
		} *info;
		u64	info_size, base, size;
	} *mode;
} gop_t;

#pragma GCC visibility push(hidden)		/* or their addresses come from a table */
typedef struct { struct { u64 from, to, size; } copy[3]; } handoff_t;
extern void leave(const handoff_t *, u64 pc) __attribute__((noreturn));
extern u8 kernel[], kernel_end[], stub_start[], stub_end[];
#pragma GCC visibility pop

#define RAM		0x40000000UL
#define LOAD_AT		0x40200000UL
#define END		(LOAD_AT + KERNEL_SIZE)	/* with its .bss, from uefi_image.py */

static const guid_t gop_id = { 0x9042a9de, 0x23dc, 0x4a38,
	{ 0x96, 0xfb, 0x7a, 0xde, 0xd0, 0x80, 0x51, 0x6a } };
static const guid_t tree_id = { 0xb1b621d5, 0xf19c, 0x41a5,
	{ 0x83, 0x0b, 0xd9, 0x15, 0x2c, 0x69, 0xaa, 0xe0 } };
static u8 map[65536] __attribute__((aligned(16)));
static fbinfo_t info __attribute__((aligned(16)));
static handoff_t handoff;

static int
same(const guid_t *a, const guid_t *b)
{
	const u8 *p = (const u8 *)a, *q = (const u8 *)b;
	int i;

	for (i = 0; i < 16; i++)
		if (p[i] != q[i])
			return 0;
	return 1;
}

static u64
stop(system_table_t *st, const u16 *why)
{
	st->out->string(st->out, L"UDI-X: ");
	st->out->string(st->out, why);
	st->out->string(st->out, L"\r\n");
	return 1UL << 63 | 3;			/* EFI_UNSUPPORTED */
}

static void
clean(u64 from, u64 to)
{
	u64 ctr, line;

	__asm__ ("mrs %0, ctr_el0" : "=r"(ctr));
	line = 4UL << (ctr >> 16 & 15);
	for (from &= ~(line - 1); from < to; from += line)
		__asm__ __volatile__("dc civac, %0" :: "r"(from) : "memory");
	__asm__ __volatile__("dsb sy" ::: "memory");
}

static int
in_the_way(u64 from, u64 to)
{
	return from < END && to > RAM;
}

u64
efi_main(void *image, system_table_t *st)
{
	const u8 *tree = 0;
	u64 el, i, size, key, each, tree_size;
	u32 version;
	gop_t *gop;

	__asm__ ("mrs %0, CurrentEL" : "=r"(el));
	if (el != 1 << 2)
		return stop(st, L"not at EL1");
	for (i = 0; i < st->tables; i++)
		if (same(&st->table[i].id, &tree_id))
			tree = st->table[i].table;
	if (!tree)
		return stop(st, L"no device tree. QEMU needs acpi=off");
	tree_size = (u64)tree[4] << 24 | tree[5] << 16 | tree[6] << 8 | tree[7];
	if (tree_size > LOAD_AT - RAM - 4096)
		return stop(st, L"the device tree is too large");

	/* 0 is RGBX, 1 is BGRX, 2 has masks, 3 no memory to write to */
	if (st->boot->locate_protocol(&gop_id, 0, (void **)&gop) == 0 &&
	    gop->mode->info->format < 3) {
		info.magic = FBINFO_MAGIC;
		info.base = gop->mode->base;
		info.size = gop->mode->size;
		info.width = gop->mode->info->width;
		info.height = gop->mode->info->height;
		info.stride = gop->mode->info->scan_line * 4;
		info.bpp = 32;
		info.red = gop->mode->info->format == 0 ? 0xFF : 0xFF0000;
		info.green = 0xFF00;
		info.blue = gop->mode->info->format == 0 ? 0xFF0000 : 0xFF;
		if (gop->mode->info->format == 2) {
			info.red = gop->mode->info->red;
			info.green = gop->mode->info->green;
			info.blue = gop->mode->info->blue;
		}
	}
	/* The copies must not overwrite what they still need, or the picture. */
	if (in_the_way((u64)stub_start, (u64)stub_end) ||
	    (tree != (const u8 *)RAM && in_the_way((u64)tree, (u64)tree + tree_size)) ||
	    (info.magic && in_the_way(info.base, info.base + info.size)))
		return stop(st, L"the kernel's memory is in use");

	handoff.copy[0].from = (u64)kernel;
	handoff.copy[0].to = LOAD_AT;
	handoff.copy[0].size = (u64)(kernel_end - kernel);
	if (tree != (const u8 *)RAM) {
		handoff.copy[1].from = (u64)tree;
		handoff.copy[1].to = RAM;
		handoff.copy[1].size = (tree_size + 15) & ~15UL;
	}
	handoff.copy[2].from = (u64)&info;
	handoff.copy[2].to = FBINFO_AT;
	handoff.copy[2].size = (sizeof info + 15) & ~15UL;

	/* The map may change between the two calls. Then once more. */
	for (i = 0; ; i++) {
		size = sizeof map;
		if (st->boot->memory_map(&size, map, &key, &each, &version) != 0)
			return stop(st, L"no memory map");
		if (st->boot->exit_boot_services(image, key) == 0)
			break;
		if (i == 4)
			return 1UL << 63 | 7;	/* EFI_DEVICE_ERROR, and no console any more */
	}
	clean(RAM, END);			/* nothing old may be written back later */
	clean((u64)stub_start, (u64)stub_end);
	clean((u64)tree, (u64)tree + tree_size + 16);
	leave(&handoff, LOAD_AT);
}
