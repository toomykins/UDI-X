/* SPDX-License-Identifier: BSD-3-Clause
 * QEMU virt, -bios none. The reset ROM enters in M-mode with a0 = hart and
 * a1 = the device tree.
 */
	.section .text.boot, "ax"
	.globl _start
_start:
	csrw	mie, zero
	bnez	a0, .Lpark
	.option push
	.option norelax
	la	gp, __global_pointer$
	.option pop
	la	sp, _stack_top
	la	t0, _bss_start
	la	t1, _bss_end
.Lzero:
	bgeu	t0, t1, .Lrun
	sd	zero, 0(t0)
	addi	t0, t0, 8
	j	.Lzero
.Lrun:
	mv	a0, a1			/* the device tree */
	call	kmain
.Lpark:
	wfi
	j	.Lpark
