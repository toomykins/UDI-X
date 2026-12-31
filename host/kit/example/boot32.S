/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The start of the 32-bit example. QEMU's -kernel and GRUB load it (multiboot 1) in
 * protected mode, without paging and with interrupts off, and it stays that way. */
	.section .multiboot, "a"
	.align	4
	.long	0x1BADB002, 0, -0x1BADB002

	.text
	.globl	_start, stack_top
_start:
	/* The loader does not promise that .bss is 0. */
	movl	$_bss_start, %edi
	movl	$_bss_end, %ecx
	subl	%edi, %ecx
	xorl	%eax, %eax
	cld
	rep stosb
	movl	$stack_top, %esp
	call	kernel_main
1:	hlt
	jmp	1b

	.bss
	.align	16
	.skip	16384
stack_top:
	.section .note.GNU-stack, "", @progbits
