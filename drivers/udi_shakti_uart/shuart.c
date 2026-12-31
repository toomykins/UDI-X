/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_shakti_uart/shuart.c -- the UART of the SHAKTI C and E class
 * SoCs, which is a front end for drivers/common/uart.
 *
 * The registers have 8, 16 or 32 bits and are accessed as wide as they are.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_SERIAL_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>
#include "../common/uart/uart_core.h"

#define R_BAUD		0x00	/* 16 bits */
#define R_TX		0x04	/* 32 */
#define R_RX		0x08	/* 32; the read takes the byte out */
#define R_STATUS	0x0C	/* 8 */
#define R_CONTROL	0x14	/* 16 */
#define R_IEN		0x18	/* 8 */
#define R_RX_THRESHOLD	0x20	/* 8 */
#define REGS_LEN	0x24

/* STATUS, and the same in IEN */
#define TX_EMPTY	0x01
#define TX_FULL		0x02
#define RX_NOT_EMPTY	0x04
#define PARITY_ERROR	0x10
#define OVERRUN		0x20
#define FRAME_ERROR	0x40
#define BREAK_ERROR	0x80

#define CONTROL_STOP	1	/* shifts: 0, 1 and 2 are 1, 1.5 and 2 bits */
#define CONTROL_PARITY	3	/* none, odd and even */
#define CONTROL_BITS	5
#define CONTROL_RSVD	0xF801

#define FIFO		16
#define THRESHOLD_TEST	5

#define IN(r, reg, w)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), w, (reg) }
#define OUT(r, reg, w)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), w, (reg) }

static udi_pio_trans_t reg_list[] = {
	/* The transmit FIFO cannot be cleared. */
	LABEL(UART_L_SERVICE),
	IN(R1, R_STATUS, B1), STM(R1, UART_M_ERRORS),
	IMM(R2, 0xFF), XOR(R1, R2),		/* empty and full? */
	SKIPNZ(R1), BR(20),
	LDM(R5, UART_M_CLEAR),
	LABEL(11),
	SKIPNZ(R5), BR(12),
	IN(R1, R_STATUS, B1), ANDI(R1, RX_NOT_EMPTY), SKIPNZ(R1), BR(12),
	IN(R3, R_RX, B4), DEC(R5),
	BR(11),
	LABEL(12),
	IMM(R4, 0), LDM(R5, UART_M_RXROOM), IMM(R0, UART_M_RX),
	LABEL(13),
	SKIPNZ(R5), BR(14),
	IN(R1, R_STATUS, B1), ANDI(R1, RX_NOT_EMPTY), SKIPNZ(R1), BR(14),
	IN(R3, R_RX, B4), STB(R0, R3),
	INC(R0), INC(R4), DEC(R5),
	BR(13),
	LABEL(14),
	STM(R4, UART_M_RXN),
	IMM(R4, 0), LDM(R5, UART_M_TXN), IMM(R0, UART_M_TX),
	LABEL(15),
	SKIPNZ(R5), BR(16),
	IN(R1, R_STATUS, B1), ANDI(R1, TX_FULL), SKIPZ(R1), BR(16),
	IMM(R3, 0), LDB(R3, R0), OUT(R3, R_TX, B4),
	INC(R0), INC(R4), DEC(R5),
	BR(15),
	LABEL(16),
	STM(R4, UART_M_TXDONE),
	IN(R1, R_STATUS, B1), STM(R1, UART_M_STATUS),
	LDM(R3, UART_M_IE), OUT(R3, R_IEN, B1),
	END,
	LABEL(20),
	IMM(R2, 1), STM(R2, UART_M_GONE),
	END,

	LABEL(UART_L_LINE),
	LDM(R3, UART_M_LINE(0)), OUT(R3, R_BAUD, B2),
	LDM(R3, UART_M_LINE(1)), OUT(R3, R_CONTROL, B2),
	LDM(R5, UART_M_CLEAR),
	LABEL(17),
	SKIPNZ(R5), BR(18),
	IN(R1, R_STATUS, B1), ANDI(R1, RX_NOT_EMPTY), SKIPNZ(R1), BR(18),
	IN(R3, R_RX, B4), DEC(R5),
	BR(17),
	LABEL(18),
	LDM(R3, UART_M_IE), OUT(R3, R_IEN, B1),
	END,

	/* Nothing switches the receiver off. The next client throws away what
	 * the FIFO holds then. */
	LABEL(UART_L_CLOSE),
	IMM(R3, 0), OUT(R3, R_IEN, B1),
	END,

	/* The block has no ID, but some bits are reserved, and a threshold that
	 * nothing uses keeps what it is given. */
	LABEL(UART_L_PROBE),
	IN(R1, R_STATUS, B1), IMM(R2, 0xFF), XOR(R1, R2), SKIPNZ(R1), BR(20),
	IN(R1, R_CONTROL, B2), ANDI(R1, CONTROL_RSVD), SKIPZ(R1), BR(20),
	IMM(R3, 0), OUT(R3, R_IEN, B1),
	IN(R4, R_RX_THRESHOLD, B1),
	IMM(R3, THRESHOLD_TEST), OUT(R3, R_RX_THRESHOLD, B1),
	IN(R1, R_RX_THRESHOLD, B1), XOR(R1, R3),
	OUT(R4, R_RX_THRESHOLD, B1),
	SKIPZ(R1), BR(20),
	END
};

/* interrupt preprocessing */
static udi_pio_trans_t isr_list[] = {
	INTR_ANSWER(UDI_INTR_NO_EVENT), END,
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_STATUS, B1), IN(R1, R_IEN, B1),
	AND(R0, R1), SKIPNZ(R0), BR(9),
	IMM(R0, 0), OUT(R0, R_IEN, B1),
	END,
	LABEL(9), INTR_ANSWER(UDI_INTR_UNCLAIMED), END
};

/* The rate is clk / 16 / BAUD. */
static udi_ubit32_t
line(udi_ubit32_t clk, const uart_line_t *l, udi_ubit32_t *regs)
{
	udi_ubit32_t units = clk / 16, div, rate;

	if (l->data_bits < 5 || l->data_bits > 8 ||
	    l->parity > UDI_X_SERIAL_PARITY_EVEN ||
	    l->stop_bits > UDI_X_SERIAL_STOP_2 || l->baud == 0 || l->baud > units)
		return 0;
	div = units / l->baud;
	if (units % l->baud >= l->baud - units % l->baud)
		div++;
	rate = units / div;
	if (div > 0xFFFF || (rate > l->baud ? rate - l->baud : l->baud - rate) >
	    l->baud / 32)
		return 0;
	regs[0] = div;
	regs[1] = (udi_ubit32_t)l->data_bits << CONTROL_BITS |
		(udi_ubit32_t)l->parity << CONTROL_PARITY |
		(udi_ubit32_t)l->stop_bits << CONTROL_STOP;
	return rate;
}

static void
rates(udi_ubit32_t clk, udi_ubit32_t *min, udi_ubit32_t *max)
{
	*min = clk / 16 / 0xFFFF + 1;
	*max = clk / 16;
}

/* The manual does not say what clears the errors, so only a new one counts. */
const uart_hw_t uart_hw = {
	"shuart", "shakti-uart", REGS_LEN, FIFO, FIFO, 0,
	reg_list, NELEM(reg_list),
	1, 0, { { 0, isr_list, NELEM(isr_list) }, { 0, NULL, 0 } },
	RX_NOT_EMPTY, TX_EMPTY,
	TX_EMPTY, TX_FULL,
	{ OVERRUN, PARITY_ERROR, FRAME_ERROR, BREAK_ERROR }, TRUE,
	line, rates
};
