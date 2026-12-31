/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * void leave(handoff *h, u64 pc): the end of efi.c. Everything it reads is
 * clean in the caches. From here on no memory of the firmware is needed, neither its
 * page tables nor the stack, as the copies may overwrite them.
 */
	.section .text.leave, "ax"
	.globl	leave
leave:
	msr	daifset, #0xf
	mov	x19, x0
	mov	x20, x1
	mrs	x0, sctlr_el1
	mov	x1, #0x1005		/* M, C, I */
	bic	x0, x0, x1
	msr	sctlr_el1, x0
	isb
	tlbi	vmalle1
	dsb	sy
	isb
	/* three copies: from, to, bytes in multiples of 16 */
	mov	x9, #3
1:	ldp	x1, x2, [x19], #16
	ldr	x3, [x19], #8
	cbz	x3, 3f
2:	ldp	x4, x5, [x1], #16
	stp	x4, x5, [x2], #16
	subs	x3, x3, #16
	b.ne	2b
3:	subs	x9, x9, #1
	b.ne	1b
	dsb	sy
	ic	iallu
	dsb	sy
	isb
	br	x20

	/* The kernel's image, see uefi_image.py */
	.section .rodata.kernel, "a"
	.balign	16
	.globl	kernel, kernel_end
kernel:
	.incbin	KERNEL
	.balign	16
kernel_end:
	.section .note.GNU-stack, "", %progbits
