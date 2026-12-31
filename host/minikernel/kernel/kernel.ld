/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* host/minikernel/kernel/kernel.ld -- flat image at 1 MiB, identity mapped. */
OUTPUT_FORMAT("elf64-x86-64")
ENTRY(_start32)
SECTIONS
{
	. = 0x100000;
	_load_start = .;
	.text : {
		KEEP(*(.multiboot))
		*(.text.boot)
		*(.text .text.*)
	}
	.rodata : { *(.rodata .rodata.*) }
	.data : { *(.data .data.*) }
	_load_end = .;
	.bss : {
		_bss_start = .;
		*(.bss.low_mem)		/* mk_osdep.c: memory for ISA DMA */
		_low_mem_end = .;
		*(.bss .bss.*)
		*(COMMON)
		. = ALIGN(4096);
		_bss_end = .;
	}
	_kernel_end = .;
	ASSERT(_low_mem_end <= 0x1000000, "ISA DMA does not reach low_mem")
	/DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }
}
