/*
 * host/minikernel/kernel/arm64/vectors.S -- EL1 exception vectors.
 * boot.S points VBAR_EL1 at mk_vectors and runs the kernel at EL1h.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/* Fatal: the stack may be the problem, so keep x16 in a system register. */
	.macro	FAULT vec
	.balign	0x80
	msr	tpidr_el1, x16
	mov	x16, #\vec
	b	fault_entry
	.endm

	.text
	.balign	0x800
	.globl	mk_vectors
	.type	mk_vectors, %object
mk_vectors:
	/* Current EL with SP_EL0: unused */
	FAULT	0
	FAULT	1
	FAULT	2
	FAULT	3
	/* Current EL with SP_EL1: the kernel */
	FAULT	4
	.balign	0x80
	b	irq_entry
	FAULT	6
	FAULT	7
	/* EL0, AArch64 then AArch32: unused */
	FAULT	8
	FAULT	9
	FAULT	10
	FAULT	11
	FAULT	12
	FAULT	13
	FAULT	14
	FAULT	15
	.balign	0x80
	.size	mk_vectors, . - mk_vectors

/*
 * The C handler preserves x19-x28.  The kernel is built with
 * -mgeneral-regs-only, so there is no FP/SIMD state to save.
 */
	.type	irq_entry, %function
irq_entry:
	sub	sp, sp, #192
	stp	x0, x1, [sp, #0]
	stp	x2, x3, [sp, #16]
	stp	x4, x5, [sp, #32]
	stp	x6, x7, [sp, #48]
	stp	x8, x9, [sp, #64]
	stp	x10, x11, [sp, #80]
	stp	x12, x13, [sp, #96]
	stp	x14, x15, [sp, #112]
	stp	x16, x17, [sp, #128]
	stp	x18, x29, [sp, #144]
	mrs	x0, elr_el1
	mrs	x1, spsr_el1
	stp	x30, x0, [sp, #160]
	str	x1, [sp, #176]
	bl	mk_arm64_irq
	ldr	x1, [sp, #176]
	ldp	x30, x0, [sp, #160]
	msr	spsr_el1, x1
	msr	elr_el1, x0
	ldp	x18, x29, [sp, #144]
	ldp	x16, x17, [sp, #128]
	ldp	x14, x15, [sp, #112]
	ldp	x12, x13, [sp, #96]
	ldp	x10, x11, [sp, #80]
	ldp	x8, x9, [sp, #64]
	ldp	x6, x7, [sp, #48]
	ldp	x4, x5, [sp, #32]
	ldp	x2, x3, [sp, #16]
	ldp	x0, x1, [sp, #0]
	add	sp, sp, #192
	eret
	.size	irq_entry, . - irq_entry

/* x16: vector number.  Builds struct fault_frame (intr.c); no return. */
	.type	fault_entry, %function
fault_entry:
	msr	tpidr_el0, x17
	msr	tpidrro_el0, x16
	mov	x17, sp
	adrp	x16, fault_stack_top
	add	x16, x16, :lo12:fault_stack_top
	mov	sp, x16
	sub	sp, sp, #256
	stp	x0, x1, [sp, #0]
	stp	x2, x3, [sp, #16]
	stp	x4, x5, [sp, #32]
	stp	x6, x7, [sp, #48]
	stp	x8, x9, [sp, #64]
	stp	x10, x11, [sp, #80]
	stp	x12, x13, [sp, #96]
	stp	x14, x15, [sp, #112]
	stp	x18, x19, [sp, #144]
	stp	x20, x21, [sp, #160]
	stp	x22, x23, [sp, #176]
	stp	x24, x25, [sp, #192]
	stp	x26, x27, [sp, #208]
	stp	x28, x29, [sp, #224]
	stp	x30, x17, [sp, #240]
	mrs	x0, tpidr_el1
	mrs	x1, tpidr_el0
	stp	x0, x1, [sp, #128]
	mov	x0, sp
	mrs	x1, tpidrro_el0
	mov	x29, xzr
	bl	mk_arm64_fault
	b	.
	.size	fault_entry, . - fault_entry

	.bss
	.balign	16
	.space	4096
fault_stack_top:

	.section .note.GNU-stack, "", %progbits
