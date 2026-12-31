/*
 * host/minikernel/kernel/boot.S -- multiboot (v1) entry, 32 -> 64-bit.
 *
 * QEMU's -kernel loader speaks multiboot v1 only (not v2), and loads a
 * 64-bit ELF only through the a.out kludge, so the kernel is a flat binary
 * at 1 MiB whose header carries its own load addresses.  The 32-bit stub
 * identity-maps the first 4 GiB with 2 MiB pages (3-4 GiB, the PCI hole,
 * uncached), enters long mode and calls kmain(multiboot_info).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
	.set	MB_MAGIC, 0x1BADB002
	.set	MB_FLAGS, (1 << 0) | (1 << 1) | (1 << 16)

	.section .multiboot, "a"
	.align	4
mb_header:
	.long	MB_MAGIC
	.long	MB_FLAGS
	.long	-(MB_MAGIC + MB_FLAGS)
	.long	mb_header		/* header_addr */
	.long	_load_start		/* load_addr */
	.long	_load_end		/* load_end_addr */
	.long	_bss_end		/* bss_end_addr */
	.long	_start32		/* entry_addr */
	/* A graphics mode: type, width, height, depth. QEMU's loader knows none and
	 * would complain about the flag. uefi_image.py sets flag and mode in the
	 * copy for a boot loader that has them. */
	.long	0, 0, 0, 0

	.section .text.boot, "ax"
	.code32
	.globl	_start32
_start32:
	cli
	movl	%ebx, mb_info_ptr
	/* zero .bss (the page tables and the boot stack live there) */
	movl	$_bss_start, %edi
	movl	$_bss_end, %ecx
	subl	%edi, %ecx
	xorl	%eax, %eax
	cld
	rep stosb
	movl	$boot_stack_top, %esp

	/* 2048 x 2 MiB pages: P|RW|PS, plus PCD|PWT from 3 GiB up */
	movl	$boot_pd, %edi
	xorl	%ecx, %ecx
1:	movl	%ecx, %eax
	shll	$21, %eax
	orl	$0x83, %eax
	cmpl	$1536, %ecx
	jb	2f
	orl	$0x18, %eax
2:	movl	%eax, (%edi,%ecx,8)
	movl	$0, 4(%edi,%ecx,8)
	incl	%ecx
	cmpl	$2048, %ecx
	jb	1b
	/* PDPT[0..3] -> the four page directories; PML4[0] -> PDPT */
	xorl	%ecx, %ecx
3:	movl	%ecx, %eax
	shll	$12, %eax
	addl	$boot_pd, %eax
	orl	$3, %eax
	movl	%eax, boot_pdpt(,%ecx,8)
	incl	%ecx
	cmpl	$4, %ecx
	jb	3b
	movl	$boot_pdpt, %eax
	orl	$3, %eax
	movl	%eax, boot_pml4

	movl	$boot_pml4, %eax
	movl	%eax, %cr3
	movl	%cr4, %eax
	orl	$0x20, %eax		/* PAE */
	movl	%eax, %cr4
	movl	$0xC0000080, %ecx	/* EFER */
	rdmsr
	orl	$0x100, %eax		/* LME */
	wrmsr
	movl	%cr0, %eax
	orl	$0x80000001, %eax	/* PG | PE */
	movl	%eax, %cr0
	lgdt	gdt_ptr
	ljmp	$0x08, $_start64

	.code64
_start64:
	movw	$0x10, %ax
	movw	%ax, %ds
	movw	%ax, %es
	movw	%ax, %ss
	movw	%ax, %fs
	movw	%ax, %gs
	movq	$boot_stack_top, %rsp
	movl	mb_info_ptr, %edi
	call	kmain
4:	cli
	hlt
	jmp	4b

/* ---------------------------------------------- interrupt entry stubs */
	.text
	.macro	ISR_NOERR n
isr\n:	pushq	$0
	pushq	$\n
	jmp	isr_common
	.endm
	.macro	ISR_ERR n
isr\n:	pushq	$\n
	jmp	isr_common
	.endm

	ISR_NOERR 0
	ISR_NOERR 1
	ISR_NOERR 2
	ISR_NOERR 3
	ISR_NOERR 4
	ISR_NOERR 5
	ISR_NOERR 6
	ISR_NOERR 7
	ISR_ERR   8
	ISR_NOERR 9
	ISR_ERR   10
	ISR_ERR   11
	ISR_ERR   12
	ISR_ERR   13
	ISR_ERR   14
	ISR_NOERR 15
	ISR_NOERR 16
	ISR_ERR   17
	ISR_NOERR 18
	ISR_NOERR 19
	.irp n, 20,21,22,23,24,25,26,27,28,29,30,31
	ISR_NOERR \n
	.endr
	.irp n, 32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47
	ISR_NOERR \n
	.endr

isr_common:
	pushq	%rax
	pushq	%rbx
	pushq	%rcx
	pushq	%rdx
	pushq	%rsi
	pushq	%rdi
	pushq	%rbp
	pushq	%r8
	pushq	%r9
	pushq	%r10
	pushq	%r11
	pushq	%r12
	pushq	%r13
	pushq	%r14
	pushq	%r15
	movq	%rsp, %rdi
	cld
	call	isr_dispatch
	popq	%r15
	popq	%r14
	popq	%r13
	popq	%r12
	popq	%r11
	popq	%r10
	popq	%r9
	popq	%r8
	popq	%rbp
	popq	%rdi
	popq	%rsi
	popq	%rdx
	popq	%rcx
	popq	%rbx
	popq	%rax
	addq	$16, %rsp
	iretq

	.section .rodata
	.align	8
	.globl	isr_table
isr_table:
	.irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23
	.quad	isr\n
	.endr
	.irp n, 24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47
	.quad	isr\n
	.endr

	.align	8
gdt:
	.quad	0
	.quad	0x00AF9A000000FFFF	/* 0x08: 64-bit code */
	.quad	0x00CF92000000FFFF	/* 0x10: data */
gdt_end:
gdt_ptr:
	.word	gdt_end - gdt - 1
	.quad	gdt

	.data
	.align	4
mb_info_ptr:
	.long	0

	.bss
	.align	4096
	.globl	boot_pml4, boot_pdpt, boot_pd
boot_pml4:	.skip	4096
boot_pdpt:	.skip	4096
boot_pd:	.skip	4 * 4096
boot_stack:	.skip	65536
boot_stack_top:
	.section .note.GNU-stack, "", @progbits
