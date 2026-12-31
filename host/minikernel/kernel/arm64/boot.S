/* SPDX-License-Identifier: BSD-3-Clause
 * Copyright (c) 2026 the UDI-X port authors.
 * QEMU's ELF loader enters at EL1 with the MMU off, or at EL3 on a machine
 * with secure=on. One CPU, no firmware.
 */
	.section .text.boot, "ax"
	.globl _start
_start:
	msr	daifset, #0xf
	msr	spsel, #1
	mov	w19, wzr
	mrs	x0, CurrentEL
	cmp	x0, #(3 << 2)
	b.ne	.Lel1
	/* Go to EL1 and stay in the secure world, which reaches all devices. */
	mov	w19, #1
	mov	x0, #0x430		/* SCR_EL3: AArch64 below, NS clear */
	msr	scr_el3, x0
	msr	cptr_el3, xzr
	mov	x0, #0x3c5		/* EL1h, all interrupts masked */
	msr	spsr_el3, x0
	adr	x0, .Lel1
	msr	elr_el3, x0
	eret
.Lel1:
	ldr	x0, =_stack_top
	mov	sp, x0
	ldr	x0, =mk_vectors
	msr	vbar_el1, x0
	isb

	ldr	x0, =_bss_start
	ldr	x1, =_bss_end
.Lclear:
	stp	xzr, xzr, [x0], #16
	cmp	x0, x1
	b.lo	.Lclear

	/* Identity map, 4 KiB granule. The first GiB holds the GIC, PL011,
	 * PCI windows and ECAM. Use Device-nGnRnE and prohibit execution. */
	ldr	x0, =_l1
	ldr	x1, =0x0060000000000401	/* UXN | PXN | AF | block */
	str	x1, [x0]

	/* The next 256 MiB are coherent RAM. 128 2 MiB blocks, normal
	 * write-back, inner shareable. Leave everything higher unmapped. */
	ldr	x1, =_l2
	orr	x2, x1, #3
	str	x2, [x0, #8]
	ldr	x2, =0x40000705		/* PA | AF | ISH | AttrIdx 1 | block */
	mov	x3, #128
.Lram:
	str	x2, [x1], #8
	add	x2, x2, #0x200000
	subs	x3, x3, #1
	b.ne	.Lram

	dsb	sy
	mov	x1, #0xff00		/* Attr0 device, Attr1 normal WBWA */
	msr	mair_el1, x1
	ldr	x1, =0x803520		/* EPD1, ISH, WBWA walks, 32-bit VA */
	msr	tcr_el1, x1
	msr	ttbr0_el1, x0
	isb
	tlbi	vmalle1
	dsb	sy
	isb
	mrs	x0, sctlr_el1
	bic	x0, x0, #2		/* permit unaligned normal memory accesses */
	orr	x0, x0, #1		/* M */
	orr	x0, x0, #4		/* C */
	orr	x0, x0, #0x1000		/* I */
	msr	sctlr_el1, x0
	isb

	ldr	x0, =mk_arm64_secure
	str	w19, [x0]

	/* For an ELF file QEMU puts the device tree at the start of RAM. */
	ldr	x0, =0x40000000
	bl	kmain
.Lpark:
	wfi
	b	.Lpark

	.section .note.GNU-stack, "", %progbits
