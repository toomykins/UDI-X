/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * void pd_switch(void **save, void *to);
 *
 * Leave this stack, with its pointer in *save, and go on where `to' was left. Both
 * stacks belong to one thread. The floating-point registers that a function must
 * keep (d8 to d15) are not saved: nothing on the second stack may use them, and
 * build.sh compiles it with -mgeneral-regs-only.
 */
	.text
	.global	pd_switch
	.type	pd_switch, %function
pd_switch:
	stp	x29, x30, [sp, #-96]!
	stp	x19, x20, [sp, #16]
	stp	x21, x22, [sp, #32]
	stp	x23, x24, [sp, #48]
	stp	x25, x26, [sp, #64]
	stp	x27, x28, [sp, #80]
	mov	x9, sp
	str	x9, [x0]
	mov	sp, x1
	ldp	x19, x20, [sp, #16]
	ldp	x21, x22, [sp, #32]
	ldp	x23, x24, [sp, #48]
	ldp	x25, x26, [sp, #64]
	ldp	x27, x28, [sp, #80]
	ldp	x29, x30, [sp], #96
	ret
	.size	pd_switch, . - pd_switch

	.section .note.GNU-stack, "", %progbits
