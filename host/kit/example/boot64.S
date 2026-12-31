/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The start of the 64-bit example: from the 32-bit mode in which a multiboot loader leaves
 * the CPU to 64 bits, with the first 4 GiB mapped where they are. Interrupts stay off. */
	.section .multiboot, "a"
	.align	4
	.long	0x1BADB002, 0, -0x1BADB002

	.text
	.code32
	.globl	_start, stack_top
_start:
	/* The loader does not promise that .bss is 0. */
	movl	$_bss_start, %edi
	movl	$_bss_end, %ecx
	subl	%edi, %ecx
	xorl	%eax, %eax
	cld
	rep stosb

	/* 2048 pages of 2 MiB. The last GiB has the devices, so it is not cached. */
	movl	$directories, %edi
	xorl	%ecx, %ecx
1:	movl	%ecx, %eax
	shll	$21, %eax
	orl	$0x83, %eax
	cmpl	$1536, %ecx
	jb	2f
	orl	$0x18, %eax
2:	movl	%eax, (%edi,%ecx,8)
	incl	%ecx
	cmpl	$2048, %ecx
	jb	1b
	movl	$directories + 0x0003, level3
	movl	$directories + 0x1003, level3 + 8
	movl	$directories + 0x2003, level3 + 16
	movl	$directories + 0x3003, level3 + 24
	movl	$level3 + 3, level4

	movl	$level4, %eax
	movl	%eax, %cr3
	movl	%cr4, %eax
	orl	$0x20, %eax			/* PAE */
	movl	%eax, %cr4
	movl	$0xC0000080, %ecx		/* EFER: long mode */
	rdmsr
	orl	$0x100, %eax
	wrmsr
	movl	%cr0, %eax
	orl	$0x80000000, %eax		/* paging */
	movl	%eax, %cr0
	lgdt	gdt_pointer
	ljmp	$8, $start64

	.code64
start64:
	movl	$16, %eax
	movl	%eax, %ds
	movl	%eax, %es
	movl	%eax, %ss
	movq	$stack_top, %rsp
	call	kernel_main
3:	hlt
	jmp	3b

	.section .rodata
	.align	8
gdt:	.quad	0, 0x00AF9A000000FFFF, 0x00CF92000000FFFF
gdt_pointer:
	.word	. - gdt - 1
	.long	gdt

	.bss
	.align	4096
level4:	.skip	4096
level3:	.skip	4096
directories:
	.skip	4 * 4096
	.skip	16384
stack_top:
	.section .note.GNU-stack, "", @progbits
