/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The controller's trans list. sja1000.c includes this file once per register
 * spacing, with LIST the array's name and S the bytes from one register to
 * the next: PIO offsets are constants in a trans list.
 */
static udi_pio_trans_t LIST[] = {
	/* Reset mode and PeliCAN, then prove that a chip is there by its
	 * acceptance filter, which is plain memory in reset mode. */
	LABEL(L_PROBE),
	OUTI(MOD, MOD_RM),		/* the bit is the same in BasicCAN */
	OUTI(CDR, CDR_VALUE),
	OUTI(MOD, MOD_RM),
	OUTI(IER, 0), IN(R0, IR),
	OUTI(FILTER, 0x5A), OUTI(FILTER + 7, 0xC3),
	GET(M_MOD, MOD),
	GET(M_FRAME, FILTER), GET(M_FRAME + 1, FILTER + 7),
	ENDI(0),

	/* Leave the bus. The result is 0 if the chip agrees. */
	LABEL(L_STOP),
	OUTI(MOD, MOD_RM),
	OUTI(IER, 0),
	IMM(R4, RETRIES),
	LABEL(10),
	IN(R0, MOD), MOV(R1, R0), ANDI(R1, MOD_ZERO), SKIPZ(R1), ENDI(1),
	ANDI(R0, MOD_RM), SKIPZ(R0), BR(11),
	DELAY(10), ADDI(R4, 0xFFFF), SKIPZ(R4), BR(10),
	ENDI(1),
	LABEL(11),
	IN(R0, IR),			/* QEMU drops the line only here */
	ENDI(0),

	/* Join the bus with M_BTR0, M_BTR1 and M_MOD. */
	LABEL(L_START),
	OUTI(MOD, MOD_RM),
	OUTI(IER, 0),
	IMM(R4, RETRIES),
	LABEL(12),
	IN(R0, MOD), MOV(R1, R0), ANDI(R1, MOD_ZERO), SKIPZ(R1), ENDI(1),
	ANDI(R0, MOD_RM), SKIPZ(R0), BR(13),
	DELAY(10), ADDI(R4, 0xFFFF), SKIPZ(R4), BR(12),
	ENDI(1),
	LABEL(13),
	OUTI(CDR, CDR_VALUE),
	OUTI(OCR, OCR_VALUE),
	PUT(BTR0, M_BTR0), PUT(BTR1, M_BTR1),
	/* accept everything: the driver filters */
	OUTI(FILTER, 0), OUTI(FILTER + 1, 0),
	OUTI(FILTER + 2, 0), OUTI(FILTER + 3, 0),
	OUTI(FILTER + 4, 0xFF), OUTI(FILTER + 5, 0xFF),
	OUTI(FILTER + 6, 0xFF), OUTI(FILTER + 7, 0xFF),
	OUTI(RXERR, 0), OUTI(TXERR, 0),	/* also ends bus-off */
	IN(R0, ECC),			/* rearm the error capture */
	/* The chip empties its FIFO in reset mode. QEMU's does not. */
	IMM(R4, FIFO_FRAMES),
	LABEL(14),
	IN(R0, SR), ANDI(R0, SR_RBS), SKIPNZ(R0), BR(15),
	OUTI(CMR, CMR_RRB),
	ADDI(R4, 0xFFFF), SKIPZ(R4), BR(14),
	LABEL(15),
	OUTI(CMR, CMR_CDO),
	IN(R0, IR),
	PUT(MOD, M_MOD),
	IMM(R4, RETRIES),
	LABEL(16),
	IN(R0, MOD), ANDI(R0, MOD_RM), SKIPNZ(R0), BR(17),
	DELAY(10), PUT(MOD, M_MOD), ADDI(R4, 0xFFFF), SKIPZ(R4), BR(16),
	OUTI(MOD, MOD_RM),
	ENDI(1),
	LABEL(17),
	OUTI(IER, IER_VALUE),
	ENDI(0),

	/* Send M_FRAME. The chip ignores the bytes a short frame lacks. */
	LABEL(L_SEND),
	PUT(FRAME + 0, M_FRAME + 0), PUT(FRAME + 1, M_FRAME + 1),
	PUT(FRAME + 2, M_FRAME + 2), PUT(FRAME + 3, M_FRAME + 3),
	PUT(FRAME + 4, M_FRAME + 4), PUT(FRAME + 5, M_FRAME + 5),
	PUT(FRAME + 6, M_FRAME + 6), PUT(FRAME + 7, M_FRAME + 7),
	PUT(FRAME + 8, M_FRAME + 8), PUT(FRAME + 9, M_FRAME + 9),
	PUT(FRAME + 10, M_FRAME + 10), PUT(FRAME + 11, M_FRAME + 11),
	PUT(FRAME + 12, M_FRAME + 12),
	OUTI(CMR, CMR_TR),
	ENDI(0),

	/* Collect the state and at most one received frame. The interrupt
	 * register first: what happens after that read sets a bit again. */
	LABEL(L_SERVICE),
	GET(M_IR, IR), GET(M_MOD, MOD),
	GET(M_RXERR, RXERR), GET(M_TXERR, TXERR),
	GET(M_SR, SR), MOV(R3, R1), IMM(R2, CMR_CDO),
	ANDI(R1, SR_DOS), SKIPZ(R1), OUT(R2, CMR),
	MOV(R1, R3), ANDI(R1, SR_RBS), SKIPNZ(R1), BR(18),
	GET(M_FRAME + 0, FRAME + 0), GET(M_FRAME + 1, FRAME + 1),
	GET(M_FRAME + 2, FRAME + 2), GET(M_FRAME + 3, FRAME + 3),
	GET(M_FRAME + 4, FRAME + 4), GET(M_FRAME + 5, FRAME + 5),
	GET(M_FRAME + 6, FRAME + 6), GET(M_FRAME + 7, FRAME + 7),
	GET(M_FRAME + 8, FRAME + 8), GET(M_FRAME + 9, FRAME + 9),
	GET(M_FRAME + 10, FRAME + 10), GET(M_FRAME + 11, FRAME + 11),
	GET(M_FRAME + 12, FRAME + 12),
	OUTI(CMR, CMR_RRB),
	LABEL(18),
	ENDI(0),

	/* The status register alone, which changes nothing in the chip. */
	LABEL(L_PEEK),
	GET(M_SR, SR),
	ENDI(0)
};
#undef LIST
#undef S
