/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Shorthand for the PIO lists of drivers that use gio_platform.h. The memory
 * block of a list counts in 32-bit words. R6 is its address.
 */
#ifndef GIO_PLATFORM_PIO_H
#define GIO_PLATFORM_PIO_H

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
#define MOVE(to, from)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (to), B4, (from) }
#define AND(r, by)	{ UDI_PIO_AND + (r), B4, (by) }
#define OR(r, by)	{ UDI_PIO_OR + (r), B4, (by) }
#define ADD(r, by)	{ UDI_PIO_ADD + (r), B4, (by) }
#define SUB(r, by)	{ UDI_PIO_SUB + (r), B4, (by) }
#define XOR(r, by)	{ UDI_PIO_XOR + (r), B4, (by) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }

#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* device registers of w bytes, at a fixed offset or at the one in register at */
#define IN(r, w, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (w), (reg) }
#define OUT(r, w, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (w), (reg) }
#define IN_AT(r, w, at)	{ UDI_PIO_IN_IND + (r), (w), (at) }
#define OUT_AT(r, w, at) { UDI_PIO_OUT_IND + (r), (w), (at) }

/* The memory block: a word at a fixed place, or w bytes at the address in at. */
#define LOAD(r, word)	IMM(R6, (word) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(word, r)	IMM(R6, (word) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define LOAD_AT(r, w, at)  { UDI_PIO_LOAD + UDI_PIO_MEM + (at), (w), (r) }
#define STORE_AT(at, w, r) { UDI_PIO_STORE + UDI_PIO_MEM + (at), (w), (r) }

/* Interrupt preprocessing: the start of a list, and what the label is for that
 * it goes to if the interrupt is not the device's. Uses R0 and R1. */
#define INTR_BEGIN \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),			/* 0: arming */ \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3)
#define INTR_UNCLAIMED(label) \
	LABEL(label), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0)

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

#endif
