/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
ENTRY(_start)
SECTIONS
{
	. = 0x100000;
	.text : { *(.multiboot) *(.text) }
	.rodata : { *(.rodata .rodata.*) }
	.data : { *(.data) }
	_bss_start = .;
	.bss : { *(.bss) }
	_bss_end = .;
	/DISCARD/ : { *(.comment) *(.eh_frame) *(.note.*) }
}
