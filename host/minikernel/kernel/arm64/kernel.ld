/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) 2026 the UDI-X port authors.
 */
OUTPUT_ARCH(aarch64)
ENTRY(_start)
SECTIONS
{
	/* Leave the bottom 2 MiB for QEMU's device tree. */
	. = 0x40200000;
	.text : { KEEP(*(.text.boot)) *(.text .text.*) }
	.rodata : { *(.rodata .rodata.*) }
	. = ALIGN(4096);
	.data : { *(.data .data.*) }
	.bss (NOLOAD) : {
		. = ALIGN(16);
		_bss_start = .;
		*(.bss .bss.* COMMON)
		. = ALIGN(4096);
		_l1 = .;
		. += 4096;
		_l2 = .;
		. += 4096;
		_bss_end = .;
		. += 128K;
		_stack_top = .;
	}
	_kernel_end = ALIGN(4096);
	ASSERT(_kernel_end < 0x50000000, "kernel exceeds virt RAM")
	/DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }
}
