/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_xlnx_can/lists.c -- the register accesses of both controllers.
 * Labels and memory words are in lists.h.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "xlnx_can.h"
#include "lists.h"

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
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define ADD(r, s)	{ UDI_PIO_ADD + (r), B4, (s) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* memory word <-> register r, through R6 */
#define LDW(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STW(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(reg, w)	LDW(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), STW(w, R1)
#define SET(reg, v)	IMM(R0, v), OUT(R0, reg)
/* n words between memory at R3 and registers at R4, n in R5 */
#define COPY_IN \
	{ UDI_PIO_REP_IN_IND, B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R4, 1, R5) }
#define COPY_OUT \
	{ UDI_PIO_REP_OUT_IND, B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R4, 1, R5) }

/*
 * A reset takes 16 cycles of the bus clock, and the clock domain of the bus
 * follows a few of its own later. Give up after 200 us, with result 1.
 */
#define RESET(l) \
	SET(X_SRR, SRR_SRST), IMM(R2, 100), \
	LABEL(l), \
	DELAY(2), \
	IN(R1, X_SR), ANDI(R1, SR_CONFIG), \
	SKIPZ(R1), BR((l) + 1), \
	ADDI(R2, MINUS(1)), SKIPZ(R2), BR(l), \
	ENDI(1), \
	LABEL((l) + 1)

/* Clear what is left in ISR. The reset has disabled the interrupts. */
#define CLEAR_ALL \
	IN(R0, X_ISR), OUT(R0, X_ICR)

/*
 * There is no identification register. A device that is not all ones is reset,
 * and then has to show the configuration mode and a prescaler that can be
 * written.
 */
#define COMMON(filters) \
	LABEL(L_PROBE), \
	IN(R0, X_SR), ADDI(R0, 1), SKIPNZ(R0), ENDI(1), \
	RESET(20), \
	SET(X_BRPR, 0x5A), IN(R1, X_BRPR), XOR(R1, R0), SKIPZ(R1), ENDI(1), \
	SET(X_BRPR, 0), \
	ENDI(0), \
	\
	LABEL(L_START), \
	RESET(22), \
	PUT(X_BRPR, M_BRPR), \
	PUT(X_BTR, M_BTR), \
	filters, \
	PUT(X_MSR, M_MODE), \
	CLEAR_ALL, \
	PUT(X_IER, M_IER), \
	SET(X_SRR, SRR_CEN), \
	ENDI(0), \
	\
	LABEL(L_STOP), \
	RESET(24), \
	ENDI(0), \
	\
	LABEL(L_ENABLE), \
	PUT(X_IER, M_IER), \
	ENDI(0)

#define SERVICE \
	IMM(R0, 0), STW(M_TAKEN, R0), STW(M_MORE, R0), \
	IN(R2, X_ISR), STW(M_ISR, R2), \
	MOV(R0, R2), ADDI(R0, 1), SKIPNZ(R0), ENDI(0), \
	OUT(R2, X_ICR), \
	GET(M_SR, X_SR), \
	GET(M_ECR, X_ECR)

udi_pio_trans_t xcan_fifo_list[] = {
	COMMON(SET(F_AFR, 0)),

	LABEL(L_SEND),
	SET(X_ICR, INT_TXOK),
	IMM(R3, M_TXFRAME * 4), IMM(R4, F_TXFIFO), IMM(R5, 4), COPY_OUT,
	ENDI(0),

	/* A frame in the FIFO cannot be taken back. */
	LABEL(L_CANCEL),
	LABEL(L_SERVICE),
	SERVICE,
	/* RXNEMP stays set, or is set again, while there are frames. */
	ANDI(R2, INT_RXNEMP), STW(M_MORE, R2),
	SKIPNZ(R2), ENDI(0),
	LDW(R0, M_ROOM), SKIPNZ(R0), ENDI(0),
	IMM(R3, M_RXFRAME * 4), IMM(R4, F_RXFIFO), IMM(R5, 4), COPY_IN,
	IMM(R0, 1), STW(M_TAKEN, R0),
	SET(X_ICR, INT_RXNEMP),
	IN(R2, X_ISR), ANDI(R2, INT_RXNEMP), STW(M_MORE, R2),
	ENDI(0)
};

/* One filter that lets everything pass, into the first ring. */
#define FD_FILTERS \
	PUT(D_F_BRPR, M_F_BRPR), \
	PUT(D_F_BTR, M_F_BTR), \
	SET(D_AFR, 0), \
	SET(D_AFMR, 0), \
	SET(D_AFIR, 0), \
	SET(D_AFR, 1), \
	IMM(R0, WMR_RXFP), SHL(R0, 16), OUT(R0, D_WMR)

udi_pio_trans_t xcan_fd_list[] = {
	COMMON(FD_FILTERS),

	LABEL(L_SEND),
	SET(X_ICR, INT_TXOK),
	IMM(R3, M_TXFRAME * 4), IMM(R4, D_TXMSG), LDW(R5, M_TXN), COPY_OUT,
	SET(D_TRR, 1),
	ENDI(0),

	/* The request is cleared when the frame has been sent or cancelled. It
	 * is read before ISR: if the frame was sent, TXOK is set by then. */
	LABEL(L_CANCEL),
	IN(R0, D_TRR), ANDI(R0, 1), SKIPNZ(R0), BR(L_SERVICE),
	SET(D_TCR, 1),
	LABEL(L_SERVICE),
	IN(R0, D_TRR), ANDI(R0, 1), STW(M_PENDING, R0),
	SERVICE,
	/* RXOK was cleared before the level is read, so that no frame is missed. */
	IN(R2, D_FSR), MOV(R1, R2), ANDI(R1, FSR_FL), STW(M_MORE, R1),
	SKIPNZ(R1), ENDI(0),
	LDW(R0, M_ROOM), SKIPNZ(R0), ENDI(0),
	/* D_RXMSG + index * 72 */
	ANDI(R2, FSR_RI), SHL(R2, 3), MOV(R4, R2), SHL(R2, 3), ADD(R4, R2),
	ADDI(R4, D_RXMSG),
	IMM(R3, M_RXFRAME * 4), IMM(R5, 2), COPY_IN,
	LDW(R2, M_RXFRAME + 1), SHR(R2, DLC_SHIFT), ADDI(R2, M_DLC_WORDS * 4),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R2, B1, R5 },
	SKIPNZ(R5), BR(30),
	ADDI(R4, 8), IMM(R3, (M_RXFRAME + 2) * 4), COPY_IN,
	LABEL(30),
	IMM(R0, 1), STW(M_TAKEN, R0),
	SET(D_FSR, FSR_IRI),
	LDW(R1, M_MORE), ADDI(R1, MINUS(0x100)), STW(M_MORE, R1),
	ENDI(0)
};

/*
 * Interrupt preprocessing: disable the interrupts until the driver has run
 * L_SERVICE and L_ENABLE.
 */
udi_pio_trans_t xcan_intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, X_ISR), MOV(R1, R0), ADDI(R1, 1), SKIPNZ(R1), BR(9),
	IN(R1, X_IER), AND(R0, R1), SKIPNZ(R0), BR(9),
	SET(X_IER, 0),
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
const udi_ubit16_t xcan_fifo_n = NELEM(xcan_fifo_list);
const udi_ubit16_t xcan_fd_n = NELEM(xcan_fd_list);
const udi_ubit16_t xcan_intr_n = NELEM(xcan_intr_list);
