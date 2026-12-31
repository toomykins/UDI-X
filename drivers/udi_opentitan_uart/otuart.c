/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_opentitan_uart/otuart.c -- the UART of OpenTitan, which is a
 * front end for drivers/common/uart.
 *
 * The device has an interrupt line for each kind of event, and the driver uses
 * two of them. Most events are edges: receiving sets its bit when the first
 * byte comes into an empty FIFO, so the service empties the FIFO after it has
 * cleared the bit.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_SERIAL_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>
#include "../common/uart/uart_core.h"

#define R_INTR_STATE	0x00	/* write 1 to clear */
#define R_INTR_ENABLE	0x04
#define R_CTRL		0x10
#define R_STATUS	0x14
#define R_RDATA		0x18	/* the read takes the byte out */
#define R_WDATA		0x1C
#define R_FIFO_CTRL	0x20
#define R_OVRD		0x28
#define REGS_LEN	0x34

#define INTR_RX		0x02	/* RXILVL is reached: a byte */
#define INTR_TX_EMPTY	0x04	/* the FIFO has run empty, or sending has ended */
#define INTR_OVERFLOW	0x08
#define INTR_FRAME	0x10
#define INTR_BREAK	0x20
#define INTR_PARITY	0x80
#define INTR_ALL	0x1FF

#define CTRL_TX		0x01
#define CTRL_RX		0x02
#define CTRL_PARITY	0x40
#define CTRL_ODD	0x80
#define CTRL_NCO	16	/* the shift: the rate is clk * NCO / 2^20 */

#define STATUS_TXFULL	0x01
#define STATUS_TXEMPTY	0x04
#define STATUS_TXIDLE	0x08
#define STATUS_RXEMPTY	0x20
#define STATUS_RSVD	0xFFC0

/* FIFO_CTRL: the levels in it are 1 byte if they are 0. There is an RXRST too,
 * but a few reads do the same. */
#define FIFO_TXRST	0x02
#define FIFO_LEVEL	0x04	/* for the probe */
#define FIFO_MASK	0x1C

/* A smaller divider would be off by more than 1/32. */
#define NCO_MIN		16
#define NCO_MAX		0xFFFFUL

#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
#define WRM(reg, off)	LDM(R3, off), OUT(R3, reg)

static udi_pio_trans_t reg_list[] = {
	LABEL(UART_L_SERVICE),
	IN(R1, R_STATUS),
	INC(R1), SKIPNZ(R1), BR(20),		/* all ones */
	IN(R2, R_INTR_STATE), OUT(R2, R_INTR_STATE), STM(R2, UART_M_ERRORS),
	LDM(R1, UART_M_TXRESET),
	SKIPNZ(R1), BR(10),
	OUTI(R_FIFO_CTRL, FIFO_TXRST),
	LABEL(10),
	LDM(R5, UART_M_CLEAR),
	LABEL(11),
	SKIPNZ(R5), BR(12),
	IN(R1, R_STATUS), ANDI(R1, STATUS_RXEMPTY), SKIPZ(R1), BR(12),
	IN(R3, R_RDATA), DEC(R5),
	BR(11),
	LABEL(12),
	IMM(R4, 0), LDM(R5, UART_M_RXROOM), IMM(R0, UART_M_RX),
	LABEL(13),
	SKIPNZ(R5), BR(14),
	IN(R1, R_STATUS), ANDI(R1, STATUS_RXEMPTY), SKIPZ(R1), BR(14),
	IN(R3, R_RDATA), STB(R0, R3),
	INC(R0), INC(R4), DEC(R5),
	BR(13),
	LABEL(14),
	STM(R4, UART_M_RXN),
	IMM(R4, 0), LDM(R5, UART_M_TXN), IMM(R0, UART_M_TX),
	LABEL(15),
	SKIPNZ(R5), BR(16),
	IN(R1, R_STATUS), ANDI(R1, STATUS_TXFULL), SKIPZ(R1), BR(16),
	IMM(R3, 0), LDB(R3, R0), OUT(R3, R_WDATA),
	INC(R0), INC(R4), DEC(R5),
	BR(15),
	LABEL(16),
	STM(R4, UART_M_TXDONE),
	IN(R1, R_STATUS), STM(R1, UART_M_STATUS),
	WRM(R_INTR_ENABLE, UART_M_IE),
	END,
	LABEL(20),
	IMM(R2, 1), STM(R2, UART_M_GONE),
	END,

	/* With UART_M_CLEAR the receiver was off, and what is in its FIFO is not
	 * for this client. */
	LABEL(UART_L_LINE),
	LDM(R5, UART_M_CLEAR),
	SKIPNZ(R5), BR(19),
	LABEL(17),
	SKIPNZ(R5), BR(18),
	IN(R1, R_STATUS), ANDI(R1, STATUS_RXEMPTY), SKIPZ(R1), BR(18),
	IN(R3, R_RDATA), DEC(R5),
	BR(17),
	LABEL(18),
	OUTI(R_FIFO_CTRL, 0), OUTI(R_OVRD, 0), OUTI(R_INTR_STATE, INTR_ALL),
	LABEL(19),
	WRM(R_CTRL, UART_M_LINE(0)),
	WRM(R_INTR_ENABLE, UART_M_IE),
	END,

	LABEL(UART_L_CLOSE),
	OUTI(R_INTR_ENABLE, 0), OUTI(R_OVRD, 0),
	IN(R1, R_CTRL), MOV(R2, R1), ANDI(R2, CTRL_RX), XOR(R1, R2),
	OUT(R1, R_CTRL),
	END,

	/* The block has no ID, but its reserved bits read as zeros, and the
	 * level of the receive interrupt keeps what it is given. */
	LABEL(UART_L_PROBE),
	IN(R1, R_STATUS), MOV(R4, R1), ANDI(R4, STATUS_RSVD),
	SHR(R1, 16), OR(R4, R1),
	IN(R1, R_INTR_ENABLE), SHR(R1, 9), OR(R4, R1),
	SKIPZ(R4), BR(20),
	OUTI(R_INTR_ENABLE, 0),
	OUTI(R_FIFO_CTRL, FIFO_LEVEL),
	IN(R1, R_FIFO_CTRL), ANDI(R1, FIFO_MASK), XOR(R1, R3),
	OUTI(R_FIFO_CTRL, 0),
	IN(R2, R_FIFO_CTRL), ANDI(R2, FIFO_MASK), OR(R1, R2),
	SKIPZ(R1), BR(20),
	END,

	LABEL(UART_L_BREAK),
	LDM(R3, UART_M_BREAK), OUT(R3, R_OVRD),	/* 1: low, as TXVAL is 0 */
	END
};

/* Interrupt preprocessing: mask this event only, the other has its own line. */
#define ISR(bit) { \
	INTR_ANSWER(UDI_INTR_NO_EVENT), END, \
	LABEL(1), LABEL(2), LABEL(3), \
	IN(R0, R_INTR_STATE), IN(R1, R_INTR_ENABLE), \
	AND(R0, R1), ANDI(R0, bit), SKIPNZ(R0), BR(9), \
	XOR(R1, R0), OUT(R1, R_INTR_ENABLE), \
	END, \
	LABEL(9), INTR_ANSWER(UDI_INTR_UNCLAIMED), END \
}
static udi_pio_trans_t rx_isr[] = ISR(INTR_RX);
static udi_pio_trans_t tx_isr[] = ISR(INTR_TX_EMPTY);

static udi_ubit32_t
line(udi_ubit32_t clk, const uart_line_t *l, udi_ubit32_t *regs)
{
	udi_ubit32_t nco = 0, rest = l->baud, ctrl = CTRL_TX | CTRL_RX;
	int i;

	if (l->data_bits != 8 || l->stop_bits != UDI_X_SERIAL_STOP_1)
		return 0;
	switch (l->parity) {
	case UDI_X_SERIAL_PARITY_NONE:
		break;
	case UDI_X_SERIAL_PARITY_ODD:
		ctrl |= CTRL_ODD;	/* fall through */
	case UDI_X_SERIAL_PARITY_EVEN:
		ctrl |= CTRL_PARITY;
		break;
	default:
		return 0;
	}
	if (clk > 0x7FFFFFFFUL || l->baud > clk / 16)
		return 0;
	/* nco = baud * 2^20 / clk, one bit at a time */
	for (i = 0; i < 20; i++) {
		rest <<= 1;
		nco <<= 1;
		if (rest >= clk) {
			rest -= clk;
			nco |= 1;
		}
	}
	if (rest >= clk - rest)
		nco++;
	if (nco > NCO_MAX)
		nco = NCO_MAX;		/* clk / 16 */
	if (nco < NCO_MIN)
		return 0;
	regs[0] = nco << CTRL_NCO | ctrl;
	regs[1] = 0;
	/* clk * nco / 2^20 */
	return (nco * (clk >> 16) + (nco * (clk & 0xFFFF) >> 16)) >> 4;
}

static void
rates(udi_ubit32_t clk, udi_ubit32_t *min, udi_ubit32_t *max)
{
	*min = clk / 65536UL + 1;
	*max = clk / 16;
}

const uart_hw_t uart_hw = {
	"otuart", "opentitan-uart", REGS_LEN, 32, 64, UDI_X_SERIAL_CAP_BREAK,
	reg_list, NELEM(reg_list),
	2, 1, { { 1, rx_isr, NELEM(rx_isr) }, { 2, tx_isr, NELEM(tx_isr) } },
	INTR_RX, INTR_TX_EMPTY,
	STATUS_TXEMPTY | STATUS_TXIDLE, 0,
	{ INTR_OVERFLOW, INTR_PARITY, INTR_FRAME, INTR_BREAK }, FALSE,
	line, rates
};
