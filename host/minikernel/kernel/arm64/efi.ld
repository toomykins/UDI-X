/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) 2026 the UDI-X port authors.
 * One section, which uefi_image.py puts behind a PE header. The code finds its data
 * relative to itself, so it can run at any page.
 */
OUTPUT_ARCH(aarch64)
ENTRY(efi_main)
SECTIONS
{
	. = 0x1000;
	stub_start = .;
	.text : { *(.text .text.*) *(.rodata .rodata.*) *(.data .data.*) *(.bss .bss.* COMMON)
		  . = ALIGN(4096); }
	stub_end = .;
	.got : { *(.got .got.*) }
	ASSERT(SIZEOF(.got) == 0, "absolute addresses in the stub")
	/DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }
}
