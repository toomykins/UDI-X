/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/uart/uart_core.h -- what a driver for a simple UART of the
 * platform bus gives to the core.
 *
 * A driver package is uart_core.c, the whole udi_x_serial provider, and one
 * front end, which knows the registers and defines uart_hw. Its manifest
 * needs these numbers:
 *
 *   meta 1 udi_bridge
 *   meta 2 udi_x_serial
 *   parent_bind_ops 1 0 1 1
 *   child_bind_ops 2 0 2
 *
 * It suits UARTs with FIFOs, a divisor and no modem lines.
 */
#ifndef UART_CORE_H
#define UART_CORE_H

#define UART_TXMAX	32	/* bytes offered to the FIFO at a time */
#define UART_RXMAX	64	/* bytes taken at a time */
#define UART_REGS	2	/* registers that hold the settings of the line */

/*
 * The trans list for the registers. Every label ends with UDI_PIO_END_IMM 0.
 *
 * UART_L_SERVICE: throw away up to UART_M_CLEAR received bytes, and what waits
 *   in the transmitter if UART_M_TXRESET is not 0. Take up to UART_M_RXROOM
 *   bytes, send up to UART_M_TXN, give the status and set the interrupt enables.
 *   Acknowledge events before looking at the FIFOs, not after.
 * UART_L_LINE: throw away up to UART_M_CLEAR received bytes, program the line,
 *   switch transmitter and receiver on and set the interrupt enables.
 * UART_L_CLOSE: interrupts and receiver off. The FIFO may still be sending, so
 *   neither stop the transmitter nor touch its rate.
 * UART_L_PROBE: is it there? UART_M_GONE is not 0 if not. Firmware may be using
 *   it for its messages, so do no more than switch its interrupts off.
 * UART_L_BREAK: the output is low if UART_M_BREAK is 1, and normal if it is 0.
 *   Only with UDI_X_SERIAL_CAP_BREAK.
 */
#define UART_L_SERVICE	1
#define UART_L_LINE	2
#define UART_L_PROBE	3
#define UART_L_CLOSE	4
#define UART_L_BREAK	5

/* trans memory: 32-bit words in native order, then bytes */
#define UART_M_IE	0	/* interrupt enables */
#define UART_M_LINE(n)	(4 + 4 * (n))	/* what uart_hw.line said */
#define UART_M_CLEAR	12
#define UART_M_TXRESET	16
#define UART_M_TXN	20	/* bytes at UART_M_TX */
#define UART_M_RXROOM	24	/* bytes wanted at UART_M_RX */
#define UART_M_BREAK	28
#define UART_M_TXDONE	32	/* results from here on: bytes sent */
#define UART_M_RXN	36	/* bytes received */
#define UART_M_STATUS	40	/* after sending */
#define UART_M_ERRORS	44
#define UART_M_GONE	48	/* not 0: it has gone. Cleared by the core */
#define UART_M_TX	52
#define UART_M_RX	(UART_M_TX + UART_TXMAX)
#define UART_M_SIZE	(UART_M_RX + UART_RXMAX)

typedef struct {			/* as in a SET_LINE */
	udi_ubit32_t	baud;
	udi_ubit8_t	data_bits, parity, stop_bits;
} uart_line_t;

typedef struct {
	const char	*name;		/* for messages */
	const char	*identifier;	/* the child's attribute */
	udi_ubit32_t	regs_len;	/* bytes of registers */
	udi_ubit16_t	fifo;		/* of the transmitter, in bytes */
	udi_ubit16_t	rx_fifo;	/* the largest there is */
	udi_ubit16_t	caps;		/* UDI_X_SERIAL_CAP_* */

	udi_pio_trans_t	*list;
	udi_ubit16_t	list_len;

	/*
	 * Interrupts of the device, the receiver's first. The preprocessing
	 * switches all enables off if the interrupt is this one's. rx_ie and
	 * tx_ie are the enables for "a byte is there" and "the FIFO is empty",
	 * tx_irq says to which of them the latter belongs.
	 */
	udi_ubit8_t	n_irq, tx_irq;
	struct {
		udi_index_t	index;
		udi_pio_trans_t	*list;
		udi_ubit16_t	list_len;
	} irq[2];
	udi_ubit32_t	rx_ie, tx_ie;

	/*
	 * UART_M_STATUS: all of these bits say that the FIFO is empty. The core
	 * adds the time of a character for the shift register. If tx_full is
	 * not 0 the core does not rely on them: unless tx_full is set, the time
	 * that a full FIFO takes will do.
	 */
	udi_ubit32_t	tx_empty, tx_full;

	/*
	 * UART_M_ERRORS: overrun, parity, framing, break. If errors_stay is
	 * TRUE, reading does not clear them, and only a change counts.
	 */
	udi_ubit32_t	error[4];
	udi_boolean_t	errors_stay;

	/* The registers for a line, and its real rate. 0: it cannot. */
	udi_ubit32_t	(*line)(udi_ubit32_t clk, const uart_line_t *line,
				udi_ubit32_t *regs);
	void		(*rates)(udi_ubit32_t clk, udi_ubit32_t *min,
				 udi_ubit32_t *max);
} uart_hw_t;

extern const uart_hw_t uart_hw;

/* ---- for the lists ------------------------------------------------------- */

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
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define AND(r, rs)	{ UDI_PIO_AND + (r), B4, (rs) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }	/* clears bits 16 to 31 */
#define OR(r, rs)	{ UDI_PIO_OR + (r), B4, (rs) }
#define XOR(r, rs)	{ UDI_PIO_XOR + (r), B4, (rs) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define INC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 1 }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define END		{ UDI_PIO_END_IMM, B2, 0 }
/* CPU register <- word of the trans memory, and back. R6 is the address. */
#define LDM(r, off)	IMM(R6, off), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, off), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* a byte at the address in CPU register at */
#define LDB(r, at)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (at), B1, (r) }
#define STB(at, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (at), B1, (r) }
/* preprocessing: the answer in the first byte of the scratch space */
#define INTR_ANSWER(v)	IMM(R0, v), IMM(R1, 0), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

#endif
