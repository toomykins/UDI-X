/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* For boottop.S: linked to the top, and loaded at 1 MiB as one plain piece */
ENTRY(_start)
KERNEL = 0xffffffff80000000;
SECTIONS
{
	. = 0x100000;
	_low_start = .;
	.low : { *(.low) }
	. = ALIGN(4096) + KERNEL;
	.text : AT(ADDR(.text) - KERNEL) { *(.text*) }
	.rodata : AT(ADDR(.rodata) - KERNEL) { *(.rodata*) }
	.data : AT(ADDR(.data) - KERNEL) { *(.data*) . = ALIGN(4096); }
	_load_end = . - KERNEL;
	_bss_physical = . - KERNEL;
	.bss : AT(ADDR(.bss) - KERNEL) { *(.bss*) *(COMMON) . = ALIGN(4096); }
	_end_physical = . - KERNEL;
}
