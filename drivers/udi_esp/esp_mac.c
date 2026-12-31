/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_esp/esp_mac.c -- the SCSI port of the Macintosh Quadra 800 and
 * its relatives with an IOSB: an NCR 53C96 without a DMA controller, as a
 * front end for drivers/common/esp.
 *
 * The chip believes in DMA. The CPU moves the data through a port that answers
 * the chip's DMA requests ("pseudo DMA"), two bytes at a time. An access that
 * the chip did not ask for ends in a bus error on the real machine. So this
 * front end uses the port only for as many bytes as the chip's FIFO is known
 * to have, or, going out, when it is empty.
 *
 * Register set 0 is the chip with the port behind its registers.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/esp/esp.h"

#define ESP_REG(n)	((n) * 16)
#define ESP_MHZ		17		/* 16.5 */
#define PORT		0x100
#define REG_LEN		0x102

/* A power of two, as QEMU 8.2 hands the data of a disk to the chip in pieces of
 * 128 KiB and interrupts too early if one ends within a transfer. */
#define WINDOW		2048

#define FIFO_WORDS	8		/* that it holds */
#define PATIENCE	20		/* looks at an idle chip, 2 us each */

#define ESP_ENGINE_LIST
#define FE_CHIP_INIT	P_SET(ESP_CFG3, 0)
#include "../common/esp/esp_pio.h"

#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1		/* place in the memory block */
#define R2	UDI_PIO_R2		/* bytes in the FIFO */
#define R3	UDI_PIO_R3		/* bytes to go */
#define R4	UDI_PIO_R4		/* words, or bytes, to move now */
#define R5	UDI_PIO_R5		/* patience */
#define R7	UDI_PIO_R7		/* PORT */
#define P_MOVE(r, r2)	P_IMM(r, 0), P_ORR(r, r2)
#define P_ADDR(r, r2)	{ UDI_PIO_ADD + (r), UDI_PIO_4BYTE, (r2) }
#define P_SUBR(r, r2)	{ UDI_PIO_SUB + (r), UDI_PIO_4BYTE, (r2) }
#define P_HALF(r)	{ UDI_PIO_SHIFT_RIGHT + (r), UDI_PIO_4BYTE, 1 }
#define P_SKIPNEG(r)	{ UDI_PIO_CSKIP + (r), UDI_PIO_4BYTE, UDI_PIO_NEG }
#define P_FIFO		P_IN(R2, ESP_FFLAGS), P_AND(R2, 0x1F)
#define P_PORT(op, size) \
	{ (op), (size), UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R7, 0, R4) }
#define P_BEGIN \
	P_LOAD(R1, ESP_M_ADDR), P_LOAD(R3, ESP_M_LEFT), P_IMM(R7, PORT)
/* R4 = min(R4, R3 / 2) */
#define P_LIMIT \
	P_MOVE(R0, R3), P_HALF(R0), P_SUBR(R0, R4), \
	P_SKIPNEG(R0), P_IMM(R0, 0), P_ADDR(R4, R0)
/* R4 words have been moved */
#define P_COUNT \
	P_SHL(R4, 1), P_ADDR(R1, R4), P_SUBR(R3, R4)
/* one look at an idle chip: to `end' if it interrupts, to `late' if patience
 * is at an end, else to `again' */
#define P_WAIT(again, late, end) \
	P_IN(R0, ESP_STAT), P_AND(R0, ESP_S_INT), P_SKIPZ(R0), P_BR(end), \
	P_USEC(2), P_DEC(R5), P_SKIPZ(R5), P_BR(again), P_BR(late)

static udi_pio_trans_t engine[] = {
	/* ESP_E_RESET */
	P_END(0),

	P_LABEL(ESP_E_START),
	P_LOAD(R0, ESP_M_COUNT), P_STORE(ESP_M_LEFT, R0),
	P_END(0),

	P_LABEL(ESP_E_MOVE),
	P_BEGIN, P_IMM(R5, PATIENCE),
	P_LOAD(R0, ESP_M_IN), P_SKIPNZ(R0), P_BR(49),

	P_LABEL(40),				/* in */
	P_SKIPNZ(R3), P_BR(61),
	P_FIFO, P_MOVE(R4, R2), P_HALF(R4),
	P_SKIPNZ(R4), P_BR(42),
	P_LIMIT, P_SKIPNZ(R4), P_BR(43),
	P_PORT(UDI_PIO_REP_IN_IND, UDI_PIO_2BYTE), P_COUNT,
	P_IMM(R5, PATIENCE), P_BR(40),
	P_LABEL(42),				/* less than a word: is it the end? */
	P_MOVE(R0, R3), P_DEC(R0), P_SKIPZ(R0), P_BR(44),
	P_SKIPNZ(R2), P_BR(44),
	P_LABEL(43),				/* the last byte of an odd number */
	P_IMM(R4, 1), P_PORT(UDI_PIO_REP_IN_IND, UDI_PIO_1BYTE),
	P_ADDR(R1, R4), P_IMM(R3, 0), P_BR(61),
	P_LABEL(44),
	P_WAIT(40, 60, 61),

	/* Out. If the timer called just after the chip's interrupt was fetched,
	 * ESP_S_INT is gone and the FIFO can be empty, but nobody takes data any
	 * more. The bus phase shows that. During a selection it means nothing. */
	P_LABEL(49),
	P_LOAD(R0, ESP_M_CMD), P_AND(R0, ESP_C_XFER), P_SKIPNZ(R0), P_BR(50),
	P_IN(R0, ESP_STAT), P_AND(R0, ESP_S_PHASE), P_SKIPZ(R0), P_BR(60),
	P_LABEL(50),
	P_SKIPNZ(R3), P_BR(61),
	P_IN(R0, ESP_STAT), P_AND(R0, ESP_S_INT), P_SKIPZ(R0), P_BR(61),
	P_FIFO, P_SKIPZ(R2), P_BR(54),
	P_IMM(R4, FIFO_WORDS), P_LIMIT, P_SKIPNZ(R4), P_BR(53),
	P_PORT(UDI_PIO_REP_OUT_IND, UDI_PIO_2BYTE), P_COUNT,
	P_IMM(R5, PATIENCE), P_BR(50),
	P_LABEL(53),
	P_IMM(R4, 1), P_PORT(UDI_PIO_REP_OUT_IND, UDI_PIO_1BYTE),
	P_ADDR(R1, R4), P_IMM(R3, 0), P_BR(61),
	P_LABEL(54),
	P_WAIT(50, 60, 61),

	P_LABEL(60),
	P_IMM(R0, 1), P_BR(62),
	P_LABEL(61),
	P_IMM(R0, 0),
	P_LABEL(62),
	P_STORE(ESP_M_MORE, R0), P_STORE(ESP_M_ADDR, R1), P_STORE(ESP_M_LEFT, R3),
	P_END(0),

	/* Coming in, the end of the data can still be in the FIFO. The odd last
	 * byte of a short reply makes no DMA request. Going out, what is there was not sent. */
	P_LABEL(ESP_E_END),
	P_BEGIN, P_FIFO,
	P_LOAD(R0, ESP_M_IN), P_SKIPNZ(R0), P_BR(72),
	P_MOVE(R4, R2), P_HALF(R4), P_LIMIT,
	P_SKIPNZ(R4), P_BR(70),
	P_PORT(UDI_PIO_REP_IN_IND, UDI_PIO_2BYTE), P_COUNT,
	P_LABEL(70),
	P_SKIPNZ(R3), P_BR(73),
	P_FIFO, P_SKIPNZ(R2), P_BR(73),
	P_IN(R0, ESP_FIFO),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R1, UDI_PIO_1BYTE, R0 },
	P_DEC(R3), P_BR(73),
	P_LABEL(72),
	P_ADDR(R3, R2),
	P_LABEL(73),
	P_STORE(ESP_M_LEFT, R3),
	P_END(0),

	P_LABEL(ESP_E_OFF),
	P_END(0)
};

static udi_pio_trans_t regs[] = { ESP_PIO_REGS };
static udi_pio_trans_t intr[] = { ESP_PIO_INTR };

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

const esp_front_t esp_front = {
	"Macintosh 53C96",
	regs, NELEM(regs), intr, NELEM(intr),
	0, REG_LEN, UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER,
	NULL, 0, WINDOW,
	engine, NELEM(engine), 0, REG_LEN,
	UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER
};
