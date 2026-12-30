/* SPDX-License-Identifier: BSD-2-Clause */
OUTPUT_ARCH(riscv)
ENTRY(_start)
SECTIONS
{
	. = 0x80000000;
	.text : { KEEP(*(.text.boot)) *(.text .text.*) }
	.rodata : { *(.rodata .rodata.* .srodata .srodata.*) }
	. = ALIGN(4096);
	.data : {
		*(.data .data.*)
		__global_pointer$ = . + 0x800;
		*(.sdata .sdata.*)
	}
	.bss (NOLOAD) : {
		. = ALIGN(8);
		_bss_start = .;
		*(.sbss .sbss.* .bss .bss.* COMMON)
		. = ALIGN(16);
		_bss_end = .;
		. += 128K;
		_stack_top = .;
	}
	_kernel_end = ALIGN(4096);
	/DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) }
}
