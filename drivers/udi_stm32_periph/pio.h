/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Short names for trans lists. */
#ifndef PIO_H
#define PIO_H

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }	/* clears bits 16 to 31 */
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define DEC(r)		ADDI(r, 0xFFFF)
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define IN_AT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUT_AT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }
#define OUTI(reg, v)	IMM(R7, v), OUT(R7, reg)
/* CPU register <- word of the trans memory, and back. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

/*
 * Interrupt preprocessing. A list starts with the first, looks at its device,
 * and ends with the result, or goes to label 9 of the second if it did not
 * interrupt.
 */
#define INTR_ARM \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),				\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, ENDI(0),	\
	LABEL(1), LABEL(2), LABEL(3)
#define INTR_UNCLAIMED \
	LABEL(9), IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),		\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, ENDI(0)

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

#endif
