/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The start of a 64-bit kernel that is linked to the top of the addresses, while it lies at
 * 1 MiB. All physical memory is mapped a second time at 0xffff800000000000, for devices.
 * When C begins, nothing is at the low addresses any more: so whoever takes a physical address
 * for one of the CPU, or the other way round, stops at once. */
	.set	KERNEL, 0xffffffff80000000

	.section .low, "ax"
	.code32
	.align	4
	/* A multiboot loader puts the file where these numbers say. */
header:	.long	0x1BADB002, 0x10000, -(0x1BADB002 + 0x10000)
	.long	header, _low_start, _load_end, _end_physical, _start
	.globl	_start
_start:
	movl	$_bss_physical, %edi
	movl	$_end_physical, %ecx
	subl	%edi, %ecx
	xorl	%eax, %eax
	cld
	rep stosb

	movl	$directories - KERNEL, %edi	/* 4 GiB in pages of 2 MiB */
	xorl	%ecx, %ecx
1:	movl	%ecx, %eax
	shll	$21, %eax
	orl	$0x83, %eax
	movl	%eax, (%edi,%ecx,8)
	incl	%ecx
	cmpl	$2048, %ecx
	jb	1b
	movl	$directories - KERNEL + 0x0003, level3 - KERNEL
	movl	$directories - KERNEL + 0x1003, level3 - KERNEL + 8
	movl	$directories - KERNEL + 0x2003, level3 - KERNEL + 16
	movl	$directories - KERNEL + 0x3003, level3 - KERNEL + 24
	movl	$directories - KERNEL + 0x0003, level3_top - KERNEL + 510 * 8
	movl	$level3 - KERNEL + 3, level4 - KERNEL
	movl	$level3 - KERNEL + 3, level4 - KERNEL + 256 * 8
	movl	$level3_top - KERNEL + 3, level4 - KERNEL + 511 * 8

	movl	$level4 - KERNEL, %eax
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
	lgdt	low_pointer
	ljmp	$8, $start64

	.code64
start64:
	movl	$16, %eax
	movl	%eax, %ds
	movl	%eax, %es
	movl	%eax, %ss
	movabsq	$stack_top, %rsp
	movabsq	$at_the_top, %rax
	jmp	*%rax
low_pointer:
	.word	3 * 8 - 1
	.long	gdt - KERNEL

	.text
at_the_top:
	lgdt	top_pointer(%rip)
	movq	$0, level4(%rip)		/* the low addresses go */
	movq	%cr3, %rax
	movq	%rax, %cr3
	call	kernel_main
3:	hlt
	jmp	3b

	.section .rodata
	.align	8
gdt:	.quad	0, 0x00AF9A000000FFFF, 0x00CF92000000FFFF
top_pointer:
	.word	3 * 8 - 1
	.quad	gdt

	.bss
	.align	4096
level4:	.skip	4096
level3:	.skip	4096
level3_top:
	.skip	4096
directories:
	.skip	4 * 4096
	.skip	16384
stack_top:
	.section .note.GNU-stack, "", @progbits
