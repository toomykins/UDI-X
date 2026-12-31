/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* drivers/common/pcmring/pcmring_pio.h -- short names for the elements of the
 * drivers' trans lists. */
#ifndef PCMRING_PIO_H
#define PCMRING_PIO_H

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B2, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B2, (rs) }
#define OR(rd, rs)	{ UDI_PIO_OR + (rd), B2, (rs) }
#define XOR(rd, rs)	{ UDI_PIO_XOR + (rd), B2, (rs) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B2, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B2, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_Z }
#define IN(r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (off) }
#define OUT(r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (off) }
#define IN2(r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B2, (off) }
#define OUT2(r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B2, (off) }
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- byte or word of the trans memory at the address in m */
#define LOAD1(r, m)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (m), B1, (r) }
#define LOAD2(r, m)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (m), B2, (r) }
/* interrupt preprocessing: no event for the driver, and why */
#define NO_EVENT(why)	IMM(R0, (why)), IMM(R1, 0), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, ENDI(0)

#endif
