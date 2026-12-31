/*
 * drivers/udi_pl011/pl011.c -- UDI driver for the ARM PrimeCell UART
 * (PL011), as a udi_x_serial provider (meta/serial/udi_x_serial.h).
 *
 * Parent: the platform bus (meta/platform/udi_x_platform.h, 0.9 draft),
 *         a udi_bridge provider: register set 0 is the node's first
 *         `reg' entry (the PL011's 4 KiB of 32-bit registers, or less:
 *         the BCM2835 describes 0x200 bytes), interrupt 0 its first
 *         `interrupts' entry, plat_clock_frequency its UARTCLK.
 * Child:  one, through udi_x_serial.
 *
 * Written from the ARM PrimeCell UART (PL011) Technical Reference
 * Manual (ARM DDI 0183): the register map, UARTDR's per-character error
 * bits (FE, PE, BE, OE in bits 8-11), UARTRSR/UARTECR, UARTFR (CTS,
 * DSR, DCD, BUSY, RXFE, TXFF, RXFF, TXFE, RI), the baud divisor
 * BAUDDIV = UARTCLK / (16 x baud) split into UARTIBRD and the 6-bit
 * fraction UARTFBRD (= round(64 x fraction)), the rule that a UARTLCR_H
 * write latches both divisor registers, UARTLCR_H (BRK, PEN, EPS, STP2,
 * FEN, WLEN, SPS stick parity), UARTCR (UARTEN, TXE, RXE, DTR, RTS,
 * RTSEn, CTSEn: the bits are the complements of the active-low pins, so
 * 1 = asserted), the reprogramming sequence for UARTCR (disable, wait
 * for the current character, flush the transmit FIFO by clearing FEN,
 * reprogram, enable), UARTIFLS trigger levels, the interrupt registers
 * (IMSC, RIS, MIS, ICR) and how each source clears, and the PrimeCell
 * identification registers at 0xFE0-0xFFC.  No code was taken from any
 * other driver (PROVENANCE.md).
 *
 * Structure: the same io engine as drivers/udi_uart16550 (same authors):
 * one trans at a time on io_gcb; the preprocessing list reads UARTMIS
 * and, if anything is pending, masks the UART (UARTIMSC = 0, which drops
 * the interrupt line) and hands the event to the region, whose service
 * trans clears the latched sources (UARTICR), drains the receive FIFO
 * with each character's error bits, reads UARTRSR, refills the transmit
 * FIFO while UARTFR.TXFF is clear and restores UARTIMSC.  The transmit
 * interrupt is unmasked only while there is data the flow control lets
 * out.  A 20 ms timer runs the same service (lost interrupts, DRAIN,
 * the receive timeout on parts or models that do not raise it, polled
 * environments).
 *
 * The device going away: UARTFR bits 31:9 are reserved and read as
 * zero, so a UARTFR with any of them set (all ones from a dead bus) ends
 * the service at once; the driver stops touching the registers, fails
 * outstanding requests with UDI_STAT_NOT_RESPONDING and sends the client
 * one last rx_ind with UDI_X_SERIAL_RX_GONE.
 *
 * As drivers/udi_uart16550: udi_channel_op_abort ends a queued ctrl or
 * tx request, a DRAIN or a running BREAK with UDI_STAT_ABORTED, acting
 * from a 1 ms timer.  UDI_DMGMT_SUSPEND
 * holds everything (transmitter, requests, rx_inds; the tick stops);
 * RESUME re-programs UARTIBRD/FBRD/LCR_H/IFLS/CR/IMSC from the driver's
 * copy and the client's first rx_ind carries UDI_X_SERIAL_RX_STATE_LOST
 * (META_CATALOGUE.md 1.8).
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define P_META_BUS	1	/* udi_bridge: parent */
#define P_META_SER	2	/* udi_x_serial: child (we provide) */

#define P_OPS_BUS	1
#define P_OPS_SER	2
#define P_OPS_IRQ	3

#define P_CB_BIND	1	/* named by parent_bind_ops */
#define P_CB_RX		2
#define P_CB_INTR	3
#define P_CB_INTR_EVENT	4
#define P_CB_DETACH	5
#define P_CB_GCB	6

#define P_REGSET	0	/* the node's reg[0] */
#define P_N_RX		4	/* rx cbs we own */
#define P_N_EVENT	4	/* interrupt event cbs */
#define P_TXQ		32	/* tx_reqs queued */
#define P_CTRLQ		8	/* ctrl_reqs queued */
#define P_ABORTQ	16	/* op_aborts waiting for the 1 ms timer */
#define P_RING		1024	/* receive buffer */
#define P_HIGH		(P_RING * 3 / 4)
#define P_LOW		(P_RING / 4)
#define P_RXMAX		64	/* characters drained per service */
#define P_TXMAX		32	/* characters offered per service */
#define P_TICK_MS	20
#define P_LINE_WAIT	25	/* ticks SET_LINE waits for the FIFO */
#define P_NLOG		8	/* log records queued */
#define P_MEMSIZE	512

/* ---- the PL011 (TRM DDI 0183, "Programmers model") ---------------------- */

#define R_DR		0x000
#define R_RSR		0x004	/* UARTECR on write */
#define R_FR		0x018
#define R_IBRD		0x024
#define R_FBRD		0x028
#define R_LCRH		0x02C
#define R_CR		0x030
#define R_IFLS		0x034
#define R_IMSC		0x038
#define R_RIS		0x03C
#define R_MIS		0x040
#define R_ICR		0x044
#define R_PERIPHID0	0xFE0	/* .. 3 at 0xFEC; PCellID0..3 at 0xFF0 */
#define R_PCELLID0	0xFF0

#define REGS_LEN	0x048	/* through UARTICR */
#define ID_LEN		0x1000	/* through PCellID3 */

#define DR_FE		0x100
#define DR_PE		0x200
#define DR_BE		0x400
#define DR_OE		0x800
#define RSR_OE		0x08

#define FR_CTS		0x001
#define FR_DSR		0x002
#define FR_DCD		0x004
#define FR_BUSY		0x008
#define FR_RXFE		0x010
#define FR_TXFF		0x020
#define FR_TXFE		0x080
#define FR_RI		0x100
#define FR_RSVD_SHIFT	9	/* bits 31:9 read as zero */

#define LCRH_BRK	0x01
#define LCRH_PEN	0x02
#define LCRH_EPS	0x04
#define LCRH_STP2	0x08
#define LCRH_FEN	0x10
#define LCRH_WLEN_SHIFT	5
#define LCRH_SPS	0x80

#define CR_UARTEN	0x0001
#define CR_TXE		0x0100
#define CR_RXE		0x0200
#define CR_DTR		0x0400
#define CR_RTS		0x0800
#define CR_RTSEN	0x4000
#define CR_CTSEN	0x8000

/* UARTIFLS: transmit and receive interrupts at 1/2 full */
#define IFLS_HALF	((2 << 3) | 2)

#define INT_RI		0x001
#define INT_CTS		0x002
#define INT_DCD		0x004
#define INT_DSR		0x008
#define INT_RX		0x010
#define INT_TX		0x020
#define INT_RT		0x040
#define INT_FE		0x080
#define INT_PE		0x100
#define INT_BE		0x200
#define INT_OE		0x400
#define INT_ALL		0x7FF
#define INT_MIS_RSVD_SHIFT 11
#define INT_BASE	(INT_RI | INT_CTS | INT_DCD | INT_DSR | INT_RX | \
			 INT_RT | INT_FE | INT_PE | INT_BE | INT_OE)

#define XON		0x11
#define XOFF		0x13

/* trans memory: 32-bit words in native order, then bytes */
#define M_IMSC		0
#define M_CR		4
#define M_CR0		8	/* UARTCR with the UART disabled */
#define M_LCRH		12
#define M_LCRH0		16	/* UARTLCR_H with FEN clear */
#define M_IBRD		20
#define M_FBRD		24
#define M_IFLS		28
#define M_TXN		32
#define M_TXDONE	36
#define M_RXN		40
#define M_GONE		44
#define M_FR		48
#define M_RSR		52
#define M_RIS		56
#define M_ID		60	/* 8 words: PeriphID0..3, PCellID0..3 */
#define M_P_FR		92
#define M_P_IBRD	96
#define M_P_FBRD	100
#define M_TX		128	/* P_TXMAX bytes */
#define M_RX		160	/* P_RXMAX words: UARTDR as read */

/* ---- PIO -------------------------------------------------------------- */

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
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* every PL011 register is a 32-bit word */
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* r = mem word at off / mem word at off = r, through R6 */
#define LDM(r, off)	IMM(R6, (off)), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, (off)), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* register = mem word at off */
#define WRM(reg, off)	LDM(R3, off), OUT(R3, reg)
/* register = v (16 bits) */
#define WRI(reg, v)	IMM(R3, (v)), OUT(R3, reg)
/* r = register, also stored at off */
#define RDM(r, reg, off) IN(r, reg), STM(r, off)

/*
 * Entry labels:
 *   1  service: gone check, ICR = RIS except RX and RT (reading the
 *      FIFO clears those; cleared by hand they would stay away if the
 *      drain stops at its limit), drain RX (UARTDR words at M_RX,
 *      count M_RXN), RSR to M_RSR (ECR if non-zero), write up to M_TXN
 *      bytes from M_TX while TXFF is clear (M_TXDONE says how many),
 *      UARTFR to M_FR, IMSC = M_IMSC
 *   2  line (TRM "UARTCR" programming sequence): CR = M_CR0 (disabled),
 *      wait for !BUSY (bounded), LCR_H = M_LCRH0 (FEN clear: flushes
 *      the transmit FIFO), IBRD, FBRD, LCR_H (latches the divisor),
 *      IFLS, ICR = all, CR, IMSC
 *   3  CR = M_CR, IMSC = M_IMSC
 *   4  LCR_H = M_LCRH (break on / off)
 *   5  probe: IMSC = 0, CR = 0, ICR = all, FR, IBRD/FBRD echo, drain
 *      stale RX, ECR
 *   6  ID registers to M_ID (only mapped when the window holds them)
 *   7  RX flush: read UARTDR until RXFE (bounded), ECR
 */
static udi_pio_trans_t pl_list[] = {
	LABEL(1),
	IN(R1, R_FR),
	MOV(R2, R1), SHR(R2, FR_RSVD_SHIFT),
	SKIPZ(R2), BR(19),			/* reserved bits: gone */
	IN(R1, R_RIS), STM(R1, M_RIS),
	ANDI(R1, INT_ALL & ~(INT_RX | INT_RT)),
	OUT(R1, R_ICR),				/* clear what is latched */
	IMM(R4, 0),				/* characters */
	IMM(R5, P_RXMAX),
	IMM(R0, M_RX),				/* word pointer */
	LABEL(10),
	IN(R1, R_FR), STM(R1, M_FR),
	MOV(R2, R1), ANDI(R2, FR_RXFE),
	SKIPZ(R2), BR(11),			/* receive FIFO empty */
	IN(R3, R_DR),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B4, R3 },
	ADDI(R0, 4),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(10),
	LABEL(11),
	STM(R4, M_RXN),
	RDM(R1, R_RSR, M_RSR),
	SKIPZ(R1), OUT(R1, R_RSR),		/* any write clears */
	IMM(R4, 0),
	LDM(R5, M_TXN),
	IMM(R0, M_TX),
	LABEL(12),
	SKIPNZ(R5), BR(13),
	IN(R1, R_FR),
	MOV(R2, R1), ANDI(R2, FR_TXFF),
	SKIPZ(R2), BR(13),			/* transmit FIFO full */
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, R_DR),
	ADDI(R0, 1),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(12),
	LABEL(13),
	STM(R4, M_TXDONE),
	RDM(R1, R_FR, M_FR),
	WRM(R_IMSC, M_IMSC),
	ENDI(0),
	LABEL(19),
	IMM(R2, 1), STM(R2, M_GONE),
	ENDI(0),

	LABEL(2),
	WRM(R_CR, M_CR0),
	IMM(R5, 256),
	LABEL(20),
	IN(R1, R_FR), ANDI(R1, FR_BUSY),
	SKIPNZ(R1), BR(21),
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(20),
	LABEL(21),
	WRM(R_LCRH, M_LCRH0),
	WRM(R_IBRD, M_IBRD),
	WRM(R_FBRD, M_FBRD),
	WRM(R_LCRH, M_LCRH),
	WRM(R_IFLS, M_IFLS),
	WRI(R_ICR, INT_ALL),
	WRM(R_CR, M_CR),
	WRM(R_IMSC, M_IMSC),
	ENDI(0),

	LABEL(3),
	WRM(R_CR, M_CR),
	WRM(R_IMSC, M_IMSC),
	ENDI(0),

	LABEL(4),
	WRM(R_LCRH, M_LCRH),
	ENDI(0),

	LABEL(5),
	WRI(R_IMSC, 0),
	WRI(R_CR, 0),
	WRI(R_ICR, INT_ALL),
	RDM(R1, R_FR, M_P_FR),
	WRI(R_IBRD, 0x5A5), RDM(R1, R_IBRD, M_P_IBRD),
	WRI(R_FBRD, 0x2A), RDM(R1, R_FBRD, M_P_FBRD),
	/* FALLTHROUGH into the RX flush */
	LABEL(7),
	IMM(R5, 64),
	LABEL(70),
	IN(R1, R_FR), ANDI(R1, FR_RXFE),
	SKIPZ(R1), BR(71),
	IN(R1, R_DR),
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(70),
	LABEL(71),
	WRI(R_RSR, 0),				/* UARTECR: clear errors */
	ENDI(0),

	LABEL(6),
	RDM(R1, R_PERIPHID0, M_ID),
	RDM(R1, R_PERIPHID0 + 4, M_ID + 4),
	RDM(R1, R_PERIPHID0 + 8, M_ID + 8),
	RDM(R1, R_PERIPHID0 + 12, M_ID + 12),
	RDM(R1, R_PCELLID0, M_ID + 16),
	RDM(R1, R_PCELLID0 + 4, M_ID + 20),
	RDM(R1, R_PCELLID0 + 8, M_ID + 24),
	RDM(R1, R_PCELLID0 + 12, M_ID + 28),
	ENDI(0)
};

#define L_SERVICE	1
#define L_LINE		2
#define L_CR		3
#define L_LCRH		4
#define L_PROBE		5
#define L_ID		6
#define L_RXFLUSH	7

/*
 * Interrupt preprocessing: anything pending -> mask (UARTIMSC = 0) and
 * hand UARTMIS to the region; nothing, or a UARTMIS with reserved bits
 * set (the device is gone: the region finds out from UARTFR) -> not
 * ours.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_MIS),
	MOV(R1, R0), SHR(R1, INT_MIS_RSVD_SHIFT),
	SKIPZ(R1), BR(9),
	SKIPNZ(R0), BR(9),
	IMM(R2, 0), OUT(R2, R_IMSC),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------- */

struct p_rdata;

typedef struct {
	struct p_rdata	*rd;
	udi_ubit32_t	child_ID;
} p_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };
enum { E_IDLE, E_PROBE, E_ID, E_RUN };	/* what the trans on io_gcb is */
/* ctrl request in progress */
enum { K_NONE, K_WRITE, K_LINE_DRAIN, K_DRAIN, K_BREAK_DRAIN, K_BREAK_ON,
       K_BREAK_WAIT, K_BREAK_OFF, K_DONE };

typedef struct {
	udi_ubit8_t	severity;
	udi_ubit16_t	msg;
	udi_ubit32_t	a[6];
} p_log_t;

typedef struct p_rdata {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*active_cb;
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio, isr;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tick_gcb, *brk_gcb, *log_gcb;
	udi_cb_t	*abort_gcb;	/* deferred op_abort timer */
	udi_cb_t	*abort_orig[P_ABORTQ]; /* cbs udi_channel_op_abort
					   named, not yet acted on */
	int		n_abort;
	udi_boolean_t	abort_timing;
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	int		init_i;
	udi_boolean_t	bound;

	/* platform attributes */
	udi_ubit32_t	clk;		/* UARTCLK, Hz */
	udi_ubit32_t	reg_size;	/* reg[0]'s size, 0 if not given */
	udi_ubit32_t	io_width;	/* plat_reg_io_width, 0 if not given */
	udi_boolean_t	big_endian;
	udi_boolean_t	id_win;		/* the ID registers are mapped */
	udi_ubit8_t	attr[64];	/* udi_instance_attr_get buffer */

	/* hardware */
	udi_ubit32_t	periph_id, pcell_id;
	unsigned	fifo;		/* FIFO entries */
	udi_ubit32_t	cr, lcrh, imsc;
	udi_ubit32_t	ibrd, fbrd;
	udi_ubit8_t	flow;		/* UDI_X_SERIAL_FLOW_* bits */
	udi_ubit8_t	xon_c, xoff_c;	/* flow characters */
	unsigned	r_high, r_low;	/* ring levels for XOFF/XON, RTS */
	udi_ubit8_t	msr_delta;	/* inputs changed since last rx_ind */
	udi_ubit32_t	fr;		/* last UARTFR */
	udi_boolean_t	tx_idle;	/* last seen: TXFE and not BUSY */
	udi_boolean_t	tx_wait;	/* a batch went out: wait for the TX
					   interrupt or the tick */
	udi_boolean_t	gone;
	udi_boolean_t	flush_tx;	/* the FLUSH in progress clears TX */

	/* the io engine */
	int		eng;
	int		pending;	/* P_* writes to run before service */
	udi_boolean_t	svc_due;
	udi_boolean_t	tick_on;
	udi_ubit32_t	ticks;
	udi_ubit32_t	drain_t0;	/* ticks when a DRAIN/BREAK began */
	udi_ubit32_t	line_t0;	/* tick a K_LINE_DRAIN began */

	/* transmit */
	udi_x_serial_data_cb_t *txq[P_TXQ];
	int		tx_head, tx_len;
	unsigned	tx_off;		/* bytes of txq[tx_head] sent */
	udi_ubit8_t	tx_prio;	/* XON/XOFF to send, 0 if none */
	udi_boolean_t	peer_xoff;	/* the far end said XOFF */
	unsigned	b_prio, b_q;	/* the batch in mem */
	udi_boolean_t	breaking;

	/* receive */
	udi_ubit8_t	ring[P_RING];
	udi_ubit8_t	ringf[P_RING];
	unsigned	r_head, r_len;
	udi_boolean_t	pend_oe, pend_sw, pend_modem, pend_gone, pend_lost;
	udi_boolean_t	rsr_oe;		/* overrun seen in UARTRSR first */
	udi_boolean_t	throttled;	/* RTS dropped / XOFF sent */
	udi_x_serial_data_cb_t *rx_free[P_N_RX];
	int		n_rx, n_rx_free;

	/* control */
	udi_x_serial_ctrl_cb_t *ctrlq[P_CTRLQ];
	int		c_head, c_len;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;		/* K_* */
	udi_boolean_t	brk_timer_on;
	udi_status_t	cur_st;		/* BREAK: ABORTED if cut short */

	/* stats */
	udi_ubit32_t	st_rx, st_tx, st_oe, st_sw, st_pe, st_fe, st_brk;
	udi_ubit32_t	st_cts, st_dsr, st_rng, st_dcd;

	/* power */
	udi_boolean_t	suspended;
	udi_boolean_t	tick_held;	/* tick stopped by SUSPEND */
	udi_mgmt_cb_t	*suspend_mgmt;	/* acked once the engine is idle */

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_serial_bind_cb_t *child_bind;
	udi_x_serial_bind_cb_t *child_unbind;

	/* log records waiting for log_gcb */
	p_log_t		logq[P_NLOG];
	int		log_head, log_len;
	udi_boolean_t	log_busy;

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
	int		n_event;
	udi_boolean_t	detaching;
} p_rdata_t;

/* rd->pending bits, run in this order (P_LINE writes CR and IMSC too) */
#define P_LINE		0x01
#define P_CR		0x02

static void eng_kick(p_rdata_t *rd);
static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void ctrl_next(p_rdata_t *rd);
static void child_unbind_try(p_rdata_t *rd);
static void teardown_try(p_rdata_t *rd);
static void rx_flush(p_rdata_t *rd);

/* the little-endian word at off of the trans memory (native order) */
static udi_ubit32_t
mword(p_rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
mset(p_rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- logging (message catalog, udiprops 200..) ----------------------- */

static void log_next(p_rdata_t *rd);

static void
log_done(udi_cb_t *gcb, udi_status_t st)
{
	p_rdata_t *rd = gcb->context;

	(void)st;
	rd->log_busy = FALSE;
	log_next(rd);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

static void
log_next(p_rdata_t *rd)
{
	p_log_t *l;

	if (rd->log_busy || rd->log_len == 0 || rd->log_gcb == NULL)
		return;
	l = &rd->logq[rd->log_head];
	rd->log_head = (rd->log_head + 1) % P_NLOG;
	rd->log_len--;
	rd->log_busy = TRUE;
	udi_log_write(log_done, rd->log_gcb, UDI_TREVENT_LOG, l->severity,
		      0, UDI_OK, l->msg, l->a[0], l->a[1], l->a[2], l->a[3],
		      l->a[4], l->a[5]);
}

static void
plog(p_rdata_t *rd, udi_ubit8_t sev, udi_ubit16_t msg, udi_ubit32_t a0,
     udi_ubit32_t a1, udi_ubit32_t a2, udi_ubit32_t a3, udi_ubit32_t a4,
     udi_ubit32_t a5)
{
	p_log_t *l;

	if (rd->log_len == P_NLOG)
		return;		/* a burst: drop the newest */
	l = &rd->logq[(rd->log_head + rd->log_len) % P_NLOG];
	l->severity = sev;
	l->msg = msg;
	l->a[0] = a0;
	l->a[1] = a1;
	l->a[2] = a2;
	l->a[3] = a3;
	l->a[4] = a4;
	l->a[5] = a5;
	rd->log_len++;
	log_next(rd);
}

/* ---- baud ------------------------------------------------------------ */

/*
 * BAUDDIV = UARTCLK / (16 x baud), in 64ths: IBRD = d64 >> 6, FBRD =
 * d64 & 63, rounded to the nearest 64th (the TRM's "integer((fraction x
 * 64) + 0.5)").  0 if out of range: IBRD must be 1..65535, and FBRD 0
 * when IBRD is 65535.
 */
static udi_ubit32_t
div64(udi_ubit32_t clk, udi_ubit32_t baud)
{
	udi_ubit32_t q, r, d;

	if (baud == 0)
		return 0;
	q = clk / baud;
	r = clk % baud;
	if (q > 0x3FFFFFFUL)
		return 0;
	/* 4 x clk / baud, rounded; r < baud, so 4r + baud/2 fits */
	d = 4 * q + (4 * r + baud / 2) / baud;
	if (d < 64 || d > 0xFFFFUL * 64)
		return 0;
	return d;
}

/* the rate a divisor of d64 / 64 gives, rounded */
static udi_ubit32_t
rate64(udi_ubit32_t clk, udi_ubit32_t d64)
{
	udi_ubit32_t q = clk / d64, r = clk % d64;

	return 4 * q + (4 * r + d64 / 2) / d64;
}

/* ---- the io engine ----------------------------------------------------------- */

static void svc_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
run(p_rdata_t *rd, udi_index_t label)
{
	rd->eng = E_RUN;
	udi_pio_trans(label == L_SERVICE ? svc_trans_done : trans_done,
		      rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

/* may the transmitter take queued client data now? */
static udi_boolean_t
tx_allowed(p_rdata_t *rd)
{
	if (rd->gone || rd->breaking || rd->k == K_BREAK_ON ||
	    rd->k == K_BREAK_WAIT || rd->k == K_BREAK_OFF ||
	    rd->k == K_LINE_DRAIN)
		return FALSE;
	if ((rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) && rd->peer_xoff)
		return FALSE;
	if ((rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) && !(rd->fr & FR_CTS))
		return FALSE;
	return TRUE;
}

/* the UARTIMSC for now: the transmit interrupt only with work for it */
static udi_ubit32_t
want_imsc(p_rdata_t *rd, udi_boolean_t tx)
{
	if (rd->child != C_BOUND || rd->gone)
		return 0;
	return INT_BASE | (tx ? INT_TX : 0);
}

/* put the next transmit batch and UARTIMSC in mem */
static void
build_batch(p_rdata_t *rd)
{
	udi_ubit8_t *m = rd->mem;
	unsigned n = 0, off;
	int i, q;

	rd->b_prio = rd->b_q = 0;
	if (rd->child == C_BOUND && rd->tx_prio != 0 && !rd->breaking &&
	    rd->k != K_BREAK_ON && rd->k != K_BREAK_WAIT &&
	    rd->k != K_LINE_DRAIN) {
		m[M_TX + n++] = rd->tx_prio;
		rd->b_prio = 1;
	}
	if (rd->child == C_BOUND && tx_allowed(rd)) {
		off = rd->tx_off;
		for (i = 0; i < rd->tx_len && n < P_TXMAX; i++) {
			udi_x_serial_data_cb_t *cb =
				rd->txq[(rd->tx_head + i) % P_TXQ];

			while (off < cb->count && n < P_TXMAX) {
				m[M_TX + n++] = cb->data[off++];
				rd->b_q++;
			}
			off = 0;
		}
	}
	mset(rd, M_TXN, n);
	mset(rd, M_GONE, 0);
	q = n > 0 || (rd->child == C_BOUND && rd->tx_len > 0 &&
		      tx_allowed(rd));
	rd->imsc = want_imsc(rd, (udi_boolean_t)q);
	mset(rd, M_IMSC, rd->imsc);
}

/*
 * Every ctrl/tx ack goes through these: a deferred op_abort (abort_orig,
 * see p_ser_channel_event_ind) must not act on the cb once it is back
 * with the client, which may already have reused it for a new request.
 */
static void
abort_forget(p_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < rd->n_abort; i++)
		if (rd->abort_orig[i] == gcb) {
			rd->abort_orig[i] = rd->abort_orig[--rd->n_abort];
			return;
		}
}

static void
ser_ctrl_ack(p_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	udi_x_serial_ctrl_ack(cb, st);
}

static void
ser_tx_ack(p_rdata_t *rd, udi_x_serial_data_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	udi_x_serial_tx_ack(cb, st);
}

/* the service wrote n bytes of the batch build_batch made */
static void
tx_sent(p_rdata_t *rd, unsigned n)
{
	if (rd->b_prio && n > 0) {
		rd->tx_prio = 0;
		n--;
	}
	if (n > rd->b_q)
		n = rd->b_q;	/* the queue was flushed meanwhile */
	rd->b_prio = rd->b_q = 0;
	rd->st_tx += n;
	while (n > 0 && rd->tx_len > 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];
		unsigned left = cb->count - rd->tx_off;

		if (n < left) {
			rd->tx_off += n;
			return;
		}
		n -= left;
		rd->tx_off = 0;
		rd->tx_head = (rd->tx_head + 1) % P_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, UDI_OK);
	}
	/* zero-length requests at the head are done too */
	while (rd->tx_len > 0 && rd->txq[rd->tx_head]->count == 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];

		rd->tx_head = (rd->tx_head + 1) % P_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, UDI_OK);
	}
}

/* every queued tx_req answered `st' (count: bytes sent) */
static void
tx_abort_all(p_rdata_t *rd, udi_status_t st)
{
	rd->b_q = 0;
	while (rd->tx_len > 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];

		cb->count = (udi_ubit8_t)rd->tx_off;
		rd->tx_off = 0;
		rd->tx_head = (rd->tx_head + 1) % P_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, st);
	}
}

/* ---- receive ---------------------------------------------------------------- */

static void
ring_put(p_rdata_t *rd, udi_ubit8_t c, udi_ubit8_t f)
{
	unsigned i;

	if (rd->r_len == P_RING) {
		rd->pend_sw = TRUE;
		rd->st_sw++;
		return;
	}
	i = (rd->r_head + rd->r_len) % P_RING;
	if (rd->pend_sw) {
		f |= UDI_X_SERIAL_RX_SW_OVERRUN;
		rd->pend_sw = FALSE;
	}
	rd->ring[i] = c;
	rd->ringf[i] = f;
	rd->r_len++;
	rd->st_rx++;
}

/* flow control from the ring's level; TRUE if UARTCR must change */
static udi_boolean_t
throttle_check(p_rdata_t *rd)
{
	udi_boolean_t cr = FALSE;

	if (!rd->throttled && rd->r_len >= rd->r_high) {
		rd->throttled = TRUE;
		if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
			rd->cr &= ~CR_RTS;
			cr = TRUE;
		}
		if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
			rd->tx_prio = rd->xoff_c;
	} else if (rd->throttled && rd->r_len <= rd->r_low) {
		rd->throttled = FALSE;
		if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
			rd->cr |= CR_RTS;
			cr = TRUE;
		}
		if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
			rd->tx_prio = rd->xon_c;
	}
	return cr;
}

/* the modem byte of udi_x_serial: outputs from UARTCR, inputs from FR */
static udi_ubit8_t
modem_now(p_rdata_t *rd)
{
	udi_ubit8_t m = 0;

	if (rd->cr & CR_DTR)
		m |= UDI_X_SERIAL_DTR;
	if (rd->cr & CR_RTS)
		m |= UDI_X_SERIAL_RTS;
	if (rd->fr & FR_CTS)
		m |= UDI_X_SERIAL_CTS;
	if (rd->fr & FR_DSR)
		m |= UDI_X_SERIAL_DSR;
	if (rd->fr & FR_RI)
		m |= UDI_X_SERIAL_RI;
	if (rd->fr & FR_DCD)
		m |= UDI_X_SERIAL_DCD;
	return m;
}

/* hand buffered bytes (and pending flags) to the client */
static void
rx_flush(p_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;
	udi_ubit16_t f;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 && !rd->suspended &&
	       (rd->r_len > 0 || rd->pend_modem || rd->pend_gone ||
		rd->pend_lost)) {
		cb = rd->rx_free[--rd->n_rx_free];
		n = 0;
		f = 0;
		while (rd->r_len > 0 && n < UDI_X_SERIAL_DATA_MAX) {
			udi_ubit8_t ef = rd->ringf[rd->r_head];

			/* a byte flagged SW_OVERRUN starts a batch */
			if (n > 0 && (ef & UDI_X_SERIAL_RX_SW_OVERRUN))
				break;
			cb->data[n++] = rd->ring[rd->r_head];
			f |= ef;
			rd->r_head = (rd->r_head + 1) % P_RING;
			rd->r_len--;
			if (ef & (UDI_X_SERIAL_RX_PARITY |
				  UDI_X_SERIAL_RX_FRAMING |
				  UDI_X_SERIAL_RX_BREAK |
				  UDI_X_SERIAL_RX_OVERRUN))
				break;	/* errors end a batch */
		}
		if (rd->pend_modem) {
			f |= UDI_X_SERIAL_RX_MODEM;
			rd->pend_modem = FALSE;
		}
		if (rd->pend_lost) {
			/* the first batch after a RESUME */
			f |= UDI_X_SERIAL_RX_STATE_LOST;
			rd->pend_lost = FALSE;
		}
		if (n == 0 && rd->r_len == 0 && rd->pend_gone) {
			f |= UDI_X_SERIAL_RX_GONE;	/* the last one */
			rd->pend_gone = FALSE;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = f;
		cb->modem = modem_now(rd);
		cb->modem_delta = rd->msr_delta;
		rd->msr_delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* no env clock yet */
		udi_x_serial_rx_ind(cb);
	}
	if (!rd->gone && throttle_check(rd))
		rd->pending |= P_CR;
}

/* the device went away: no register access from now on */
static void
gone_now(p_rdata_t *rd)
{
	if (rd->gone)
		return;
	rd->gone = TRUE;
	rd->pending = 0;
	plog(rd, UDI_LOG_ERROR, 208, 0, 0, 0, 0, 0, 0);
	if (rd->child != C_BOUND)
		return;
	tx_abort_all(rd, UDI_STAT_NOT_RESPONDING);
	rd->pend_gone = TRUE;
	rx_flush(rd);
}

/* the service trans finished: account for what it found */
static void
service_done(p_rdata_t *rd)
{
	unsigned n = mword(rd, M_RXN), i;
	udi_ubit32_t fr, ris, rsr;
	udi_boolean_t dr_oe = FALSE;

	if (mword(rd, M_GONE) != 0) {
		rd->b_prio = rd->b_q = 0;
		gone_now(rd);
		return;
	}
	for (i = 0; i < n && i < P_RXMAX; i++) {
		udi_ubit32_t dr = mword(rd, M_RX + 4 * i);
		udi_ubit8_t c = (udi_ubit8_t)(dr & 0xFF), f = 0;

		if (dr & DR_OE) {
			/* lost characters just before this one; UARTRSR
			 * may have told us first */
			dr_oe = TRUE;
			if (!rd->rsr_oe)
				rd->st_oe++;
			rd->rsr_oe = FALSE;
			rd->pend_oe = TRUE;
		}
		if (dr & DR_BE) {
			f = UDI_X_SERIAL_RX_BREAK;
			c = 0;
			rd->st_brk++;
		} else if (dr & DR_FE) {
			f = UDI_X_SERIAL_RX_FRAMING;
			rd->st_fe++;
		} else if (dr & DR_PE) {
			f = UDI_X_SERIAL_RX_PARITY;
			rd->st_pe++;
		}
		if (rd->child != C_BOUND)
			continue;	/* nobody to give it to */
		if (f == 0 && (rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon_c || c == rd->xoff_c)) {
			rd->peer_xoff = c == rd->xoff_c;
			continue;
		}
		if (rd->pend_oe) {
			f |= UDI_X_SERIAL_RX_OVERRUN;
			rd->pend_oe = FALSE;
		}
		ring_put(rd, c, f);
	}
	/*
	 * UARTRSR.OE is set at the overrun itself; UARTDR.OE comes with
	 * the next character into the FIFO.  Count it once, flag the next
	 * byte delivered.
	 */
	rsr = mword(rd, M_RSR);
	if ((rsr & RSR_OE) && !dr_oe && !rd->rsr_oe) {
		rd->rsr_oe = TRUE;
		rd->pend_oe = TRUE;
		rd->st_oe++;
	}
	fr = mword(rd, M_FR);
	ris = mword(rd, M_RIS);
	rd->tx_idle = (fr & (FR_TXFE | FR_BUSY)) == FR_TXFE &&
		mword(rd, M_TXDONE) == 0;
	if (mword(rd, M_TXDONE) != 0)
		rd->tx_wait = TRUE;
	tx_sent(rd, mword(rd, M_TXDONE));
	if (((fr ^ rd->fr) & (FR_CTS | FR_DSR | FR_DCD | FR_RI)) ||
	    (ris & (INT_RI | INT_CTS | INT_DCD | INT_DSR))) {
		/* edges: the raw modem interrupts catch a pulse shorter
		   than the service period */
		udi_ubit32_t x = (fr ^ rd->fr) & (FR_CTS | FR_DSR |
						  FR_DCD | FR_RI);
		udi_ubit8_t d = (udi_ubit8_t)(
			((x & FR_CTS) || (ris & INT_CTS) ? UDI_X_SERIAL_CTS : 0) |
			((x & FR_DSR) || (ris & INT_DSR) ? UDI_X_SERIAL_DSR : 0) |
			((x & FR_RI) || (ris & INT_RI) ? UDI_X_SERIAL_RI : 0) |
			((x & FR_DCD) || (ris & INT_DCD) ? UDI_X_SERIAL_DCD : 0));

		rd->st_cts += (d & UDI_X_SERIAL_CTS) != 0;
		rd->st_dsr += (d & UDI_X_SERIAL_DSR) != 0;
		rd->st_rng += (d & UDI_X_SERIAL_RI) != 0;
		rd->st_dcd += (d & UDI_X_SERIAL_DCD) != 0;
		if (rd->child == C_BOUND) {
			rd->pend_modem = TRUE;
			rd->msr_delta |= d;
		}
	}
	rd->fr = fr;
	rx_flush(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	p_rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->svc_due = TRUE;
	rd->tx_wait = FALSE;
	eng_kick(rd);
	if (rd->k == K_LINE_DRAIN || rd->k == K_DRAIN ||
	    rd->k == K_BREAK_DRAIN)
		ctrl_next(rd);
}

/* mem for L_LINE from rd */
static void
line_mem(p_rdata_t *rd)
{
	mset(rd, M_CR0, rd->cr & ~(CR_UARTEN | CR_TXE | CR_RXE));
	mset(rd, M_LCRH0, rd->lcrh & ~LCRH_FEN);
	mset(rd, M_IBRD, rd->ibrd);
	mset(rd, M_FBRD, rd->fbrd);
	/* a RESUME's re-program keeps a break that is still on */
	mset(rd, M_LCRH, rd->lcrh | (rd->breaking ? LCRH_BRK : 0));
	mset(rd, M_IFLS, IFLS_HALF);
	mset(rd, M_CR, rd->cr);
	mset(rd, M_IMSC, rd->imsc);
}

static void
eng_kick(p_rdata_t *rd)
{
	if (rd->eng != E_IDLE || rd->mem == NULL)
		return;
	if (rd->suspend_mgmt != NULL) {
		/* the access in flight at SUSPEND is over */
		udi_mgmt_cb_t *m = rd->suspend_mgmt;

		rd->suspend_mgmt = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
	if (rd->suspended) {
		/* a client unbinding meanwhile need not wait for RESUME:
		   its register writes are dropped, RESUME writes the line */
		if (rd->child == C_UNBINDING) {
			rd->pending = 0;
			child_unbind_try(rd);
		}
		return;
	}
	if (rd->gone) {
		rd->pending = 0;
		rd->svc_due = FALSE;
	}
	if (rd->pending != 0) {
		/* the mem values are taken from rd now, not when queued */
		if (rd->pending & P_LINE) {
			rd->pending &= ~(P_LINE | P_CR);
			line_mem(rd);
			run(rd, L_LINE);
		} else {
			rd->pending &= ~P_CR;
			mset(rd, M_CR, rd->cr);
			mset(rd, M_IMSC, rd->imsc);
			run(rd, L_CR);
		}
		return;
	}
	if (rd->k == K_WRITE || rd->k == K_BREAK_ON || rd->k == K_BREAK_OFF) {
		/* ctrl_next set up mem for its write */
		ctrl_next(rd);
		if (rd->eng != E_IDLE)
			return;
	}
	/*
	 * Transmit work starts a service only while the transmitter was
	 * last seen able to take data and no batch is waiting to drain;
	 * after a batch the TX interrupt (unmasked while there is more) or
	 * the tick brings us back.  (A trans may complete synchronously:
	 * kicking on "data pending" alone would keep the region writing the
	 * whole queue in one go, or spin while the FIFO is full.)
	 */
	if (!rd->gone && (rd->svc_due || (rd->child == C_BOUND &&
	    !rd->tx_wait && !(rd->fr & FR_TXFF) && (rd->tx_prio != 0 ||
	    (rd->tx_len > 0 && rd->b_q == 0 && tx_allowed(rd)))))) {
		rd->svc_due = FALSE;
		build_batch(rd);
		run(rd, L_SERVICE);
		return;
	}
	if (rd->child == C_UNBINDING)
		child_unbind_try(rd);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

/* ---- control requests --------------------------------------------------------- */

static void
ctrl_ack(p_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	rd->cur_st = UDI_OK;
	ser_ctrl_ack(rd, cb, st);
}

static void
brk_timer(udi_cb_t *gcb)
{
	p_rdata_t *rd = gcb->context;

	rd->brk_timer_on = FALSE;
	if (rd->k != K_BREAK_WAIT) {
		/* the request was taken away meanwhile (unbind, gone) */
		if (rd->unbind_mgmt != NULL)
			teardown_try(rd);
		return;
	}
	rd->k = K_BREAK_OFF;
	eng_kick(rd);
}

/* SET_LINE's line from cb into rd; FALSE if it cannot be had.  `say':
 * log the divisor and its error */
static udi_boolean_t
line_from(p_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb, udi_boolean_t say)
{
	udi_ubit32_t d, got, diff, err;
	udi_ubit32_t lcrh;

	if (cb->data_bits < 5 || cb->data_bits > 8 ||
	    cb->parity > UDI_X_SERIAL_PARITY_SPACE ||
	    (cb->stop_bits != UDI_X_SERIAL_STOP_1 &&
	     cb->stop_bits != UDI_X_SERIAL_STOP_2) ||
	    (cb->flow & ~(UDI_X_SERIAL_FLOW_RTS_CTS |
			  UDI_X_SERIAL_FLOW_XON_XOFF)) || cb->baud == 0 ||
	    cb->xoff_limit > P_RING || cb->xon_limit > P_RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit != 0 &&
	     cb->xon_limit >= cb->xoff_limit))
		return FALSE;
	d = div64(rd->clk, cb->baud);
	if (d == 0) {
		plog(rd, UDI_LOG_WARNING, 207, cb->baud, rd->clk, 0, 0, 0, 0);
		return FALSE;
	}
	got = rate64(rd->clk, d);
	diff = got > cb->baud ? got - cb->baud : cb->baud - got;
	/* hundredths of a percent */
	err = cb->baud >= 100 && diff < 0x2000000UL ?
		diff * 100 / (cb->baud / 100) : 9999;
	if (say || err > 200)
		plog(rd, err > 200 ? UDI_LOG_WARNING : UDI_LOG_INFORMATION,
		     206, cb->baud, d >> 6, d & 63, got, err / 100, err % 100);
	lcrh = LCRH_FEN | ((udi_ubit32_t)(cb->data_bits - 5) << LCRH_WLEN_SHIFT);
	if (cb->stop_bits == UDI_X_SERIAL_STOP_2)
		lcrh |= LCRH_STP2;
	switch (cb->parity) {
	case UDI_X_SERIAL_PARITY_ODD:	lcrh |= LCRH_PEN; break;
	case UDI_X_SERIAL_PARITY_EVEN:	lcrh |= LCRH_PEN | LCRH_EPS; break;
	case UDI_X_SERIAL_PARITY_MARK:	lcrh |= LCRH_PEN | LCRH_SPS; break;
	case UDI_X_SERIAL_PARITY_SPACE:
		lcrh |= LCRH_PEN | LCRH_EPS | LCRH_SPS;
		break;
	default:			break;
	}
	rd->ibrd = d >> 6;
	rd->fbrd = d & 63;
	rd->lcrh = lcrh;
	if (cb->flow != rd->flow) {
		/* leaving a flow mode releases its holds */
		rd->peer_xoff = FALSE;
		if (rd->throttled && (rd->flow & UDI_X_SERIAL_FLOW_XON_IN))
			rd->tx_prio = rd->xon_c;
		rd->throttled = FALSE;
		rd->flow = cb->flow;
		rd->cr |= CR_RTS;
	}
	rd->xon_c = cb->xon_char != 0 ? cb->xon_char : XON;
	rd->xoff_c = cb->xoff_char != 0 ? cb->xoff_char : XOFF;
	rd->r_high = cb->xoff_limit != 0 ? cb->xoff_limit : P_HIGH;
	rd->r_low = cb->xon_limit != 0 ? cb->xon_limit : P_LOW;
	if (rd->r_low >= rd->r_high)
		rd->r_low = rd->r_high / 2;
	/* RTS/CTS: the transmitter itself stops on CTS (CTSEn); RTS is
	 * ours (the receive ring's level), so RTSEn stays clear */
	if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS)
		rd->cr |= CR_CTSEN;
	else
		rd->cr &= ~CR_CTSEN;
	return TRUE;
}

/*
 * Start the next queued request, or move the current one along.  Called
 * with the engine idle when cur needs the engine (K_WRITE, K_BREAK_ON,
 * K_BREAK_OFF), after each trans and service, and from the tick.
 */
static void
ctrl_next(p_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_time_t t;

	for (;;) {
		if (rd->suspended)
			return;	/* held: RESUME carries on */
		if (rd->cur == NULL) {
			if (rd->c_len == 0)
				return;
			rd->cur = rd->ctrlq[rd->c_head];
			rd->c_head = (rd->c_head + 1) % P_CTRLQ;
			rd->c_len--;
			rd->k = K_NONE;
			rd->cur_st = UDI_OK;
		}
		cb = rd->cur;
		if (rd->gone && rd->k != K_BREAK_WAIT) {
			ctrl_ack(rd, UDI_STAT_NOT_RESPONDING);
			continue;
		}
		switch (rd->k) {
		case K_NONE:
			break;
		case K_LINE_DRAIN:
			/* the TRM: no divisor or format change while a
			 * character is going out; the FIFO empties first */
			if ((rd->b_q > 0 || !rd->tx_idle) &&
			    rd->ticks - rd->line_t0 < P_LINE_WAIT)
				return;
			rd->k = K_WRITE;
			/* FALLTHROUGH */
		case K_WRITE:
			if (rd->eng != E_IDLE)
				return;
			rd->k = K_DONE;
			switch (cb->op) {
			case UDI_X_SERIAL_CTRL_SET_LINE:
				line_mem(rd);
				run(rd, L_LINE);
				return;
			case UDI_X_SERIAL_CTRL_SET_MODEM:
				mset(rd, M_CR, rd->cr);
				mset(rd, M_IMSC, rd->imsc);
				run(rd, L_CR);
				return;
			default:	/* FLUSH */
				if (rd->flush_tx) {
					/* only a disabled UART with FEN
					 * clear lets go of its TX FIFO */
					line_mem(rd);
					run(rd, L_LINE);
				} else {
					run(rd, L_RXFLUSH);
				}
				return;
			}
		case K_DONE:
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE)
				cb->baud = rate64(rd->clk,
						  (rd->ibrd << 6) | rd->fbrd);
			cb->modem = modem_now(rd);
			ctrl_ack(rd, rd->cur_st);
			continue;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (rd->tx_len > 0 || rd->tx_prio != 0 ||
			    rd->b_q > 0 || !rd->tx_idle) {
				/* REVIEW_SMALL S1: bounded, so nothing waits
				   forever on the far end's flow control */
				udi_ubit32_t lim = rd->k == K_DRAIN ? cb->arg :
					UDI_X_SERIAL_BREAK_DRAIN_MS;

				if (lim != 0 && (rd->ticks - rd->drain_t0) *
				    P_TICK_MS >= lim) {
					cb->modem = modem_now(rd);
					ctrl_ack(rd, UDI_STAT_TIMEOUT);
					continue;
				}
				return;	/* the service and tick move it */
			}
			if (rd->k == K_DRAIN) {
				cb->modem = modem_now(rd);
				ctrl_ack(rd, UDI_OK);
				continue;
			}
			rd->k = K_BREAK_ON;
			/* FALLTHROUGH */
		case K_BREAK_ON:
			if (rd->eng != E_IDLE)
				return;
			rd->breaking = TRUE;
			mset(rd, M_LCRH, rd->lcrh | LCRH_BRK);
			rd->k = K_BREAK_WAIT;
			run(rd, L_LCRH);
			t.seconds = cb->arg / 1000;
			t.nanoseconds = (cb->arg % 1000) * 1000000UL;
			rd->brk_timer_on = TRUE;
			udi_timer_start(brk_timer, rd->brk_gcb, t);
			return;
		case K_BREAK_WAIT:
			return;
		case K_BREAK_OFF:
			if (rd->eng != E_IDLE)
				return;
			mset(rd, M_LCRH, rd->lcrh);
			rd->breaking = FALSE;
			rd->k = K_DONE;
			run(rd, L_LCRH);
			return;
		}
		/* K_NONE: a new request */
		switch (cb->op) {
		case UDI_X_SERIAL_CTRL_SET_LINE:
			if (!line_from(rd, cb, TRUE)) {
				ctrl_ack(rd, UDI_STAT_INVALID_STATE);
				continue;
			}
			rd->k = K_LINE_DRAIN;
			rd->line_t0 = rd->ticks;
			rd->svc_due = TRUE;
			continue;
		case UDI_X_SERIAL_CTRL_SET_MODEM: {
			udi_ubit32_t mask = 0, set = 0;

			if (cb->modem_mask & UDI_X_SERIAL_DTR)
				mask |= CR_DTR;
			if ((cb->modem_mask & UDI_X_SERIAL_RTS) &&
			    rd->flow != UDI_X_SERIAL_FLOW_RTS_CTS)
				mask |= CR_RTS;		/* else ours */
			if (cb->modem & UDI_X_SERIAL_DTR)
				set |= CR_DTR;
			if (cb->modem & UDI_X_SERIAL_RTS)
				set |= CR_RTS;
			rd->cr = (rd->cr & ~mask) | (set & mask);
			rd->k = K_WRITE;
			continue;
		}
		case UDI_X_SERIAL_CTRL_GET_MODEM:
			cb->modem = modem_now(rd);
			ctrl_ack(rd, UDI_OK);
			continue;
		case UDI_X_SERIAL_CTRL_BREAK:
			if (cb->arg < 1 || cb->arg > 10000) {
				ctrl_ack(rd, UDI_STAT_INVALID_STATE);
				continue;
			}
			rd->k = K_BREAK_DRAIN;
			rd->drain_t0 = rd->ticks;
			rd->svc_due = TRUE;
			continue;
		case UDI_X_SERIAL_CTRL_FLUSH:
			if (cb->arg & UDI_X_SERIAL_FLUSH_RX) {
				rd->r_head = rd->r_len = 0;
				rd->pend_oe = rd->pend_sw = FALSE;
			}
			if (cb->arg & UDI_X_SERIAL_FLUSH_TX)
				tx_abort_all(rd, UDI_STAT_ABORTED);
			if (cb->arg & (UDI_X_SERIAL_FLUSH_RX |
				       UDI_X_SERIAL_FLUSH_TX)) {
				rd->flush_tx = (cb->arg &
						UDI_X_SERIAL_FLUSH_TX) != 0;
				rd->k = K_WRITE;
				continue;
			}
			ctrl_ack(rd, UDI_OK);
			continue;
		case UDI_X_SERIAL_CTRL_DRAIN:
			rd->k = K_DRAIN;
			rd->drain_t0 = rd->ticks;
			rd->svc_due = TRUE;
			continue;
		default:	/* incl. 6 (0.90 GET_STATS: info_req now) */
			ctrl_ack(rd, UDI_STAT_NOT_SUPPORTED);
			continue;
		}
	}
}

/*
 * udi_channel_op_abort on a ctrl_req or tx_req (META_CATALOGUE.md 1.3,
 * as drivers/udi_uart16550): a DRAIN or a BREAK's drain ends ABORTED, a
 * running break is cut short (ABORTED when it is over), a queued
 * request is taken out and answered ABORTED.  A request already writing
 * the chip (SET_LINE, SET_MODEM, FLUSH) finishes, and so does a tx_req
 * already partly handed to the hardware.
 */
static void
op_abort(p_rdata_t *rd, udi_cb_t *orig)
{
	int i, j;
	unsigned before;

	if (rd->cur != NULL && UDI_GCB(rd->cur) == orig) {
		switch (rd->k) {
		case K_DRAIN:
		case K_BREAK_DRAIN:
			rd->cur->modem = modem_now(rd);
			ctrl_ack(rd, UDI_STAT_ABORTED);
			ctrl_next(rd);
			break;
		case K_BREAK_WAIT:
			if (rd->brk_timer_on) {
				rd->brk_timer_on = FALSE;
				udi_timer_cancel(rd->brk_gcb);
			}
			rd->cur_st = UDI_STAT_ABORTED;
			rd->k = K_BREAK_OFF;
			break;
		default:
			break;	/* finishing anyway */
		}
		eng_kick(rd);
		return;
	}
	for (i = 0; i < rd->c_len; i++) {
		udi_x_serial_ctrl_cb_t *c =
			rd->ctrlq[(rd->c_head + i) % P_CTRLQ];

		if (UDI_GCB(c) != orig)
			continue;
		for (j = i; j + 1 < rd->c_len; j++)
			rd->ctrlq[(rd->c_head + j) % P_CTRLQ] =
				rd->ctrlq[(rd->c_head + j + 1) % P_CTRLQ];
		rd->c_len--;
		c->modem = modem_now(rd);
		ser_ctrl_ack(rd, c, UDI_STAT_ABORTED);
		return;
	}
	for (i = 0, before = 0; i < rd->tx_len; i++) {
		udi_x_serial_data_cb_t *d = rd->txq[(rd->tx_head + i) % P_TXQ];

		if (UDI_GCB(d) != orig) {
			/* bytes of the queue ahead of entry i+1 not sent */
			before += d->count - (i == 0 ? rd->tx_off : 0);
			continue;
		}
		/* partly sent, or (part of) the batch the service is
		 * writing now (build_batch takes bytes from several
		 * entries): it finishes */
		if ((i == 0 && rd->tx_off > 0) || before < rd->b_q)
			return;
		for (j = i; j + 1 < rd->tx_len; j++)
			rd->txq[(rd->tx_head + j) % P_TXQ] =
				rd->txq[(rd->tx_head + j + 1) % P_TXQ];
		rd->tx_len--;
		d->count = 0;
		ser_tx_ack(rd, d, UDI_STAT_ABORTED);
		return;
	}
}

/* ---- trans completion ------------------------------------------------------------ */

static void bind_probe_done(p_rdata_t *rd);
static void bind_id_done(p_rdata_t *rd);

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	p_rdata_t *rd = gcb->context;
	int was = rd->eng;

	(void)buf; (void)st; (void)result;
	rd->eng = E_IDLE;
	if (was == E_PROBE) {
		bind_probe_done(rd);
		return;
	}
	if (was == E_ID) {
		bind_id_done(rd);
		return;
	}
	ctrl_next(rd);
	eng_kick(rd);
}

/* the service entry finishes through here (distinct from writes) */
static void
svc_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	p_rdata_t *rd = gcb->context;

	(void)buf; (void)st; (void)result;
	rd->eng = E_IDLE;
	service_done(rd);
	ctrl_next(rd);
	eng_kick(rd);
}

/* ---- interrupts ------------------------------------------------------------------ */

static void
p_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);		/* UARTIMSC is 0 until the service */
	rd->svc_due = TRUE;
	rd->tx_wait = FALSE;
	eng_kick(rd);
}

static void
p_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------------------ */

/* the deferred op_abort is dropped (the client's cbs go away) */
static void
abort_stop(p_rdata_t *rd)
{
	if (rd->abort_timing) {
		rd->abort_timing = FALSE;
		udi_timer_cancel(rd->abort_gcb);
	}
	rd->n_abort = 0;
}

/*
 * The client is gone without an unbind_req: its end of the channel
 * closed (UDI_CHANNEL_CLOSED), or the management agent unbound its node
 * before ours (our UDI_DMGMT_UNBIND finds it still bound; the MA always
 * unbinds children first).  Every cb of its we hold is freed, not
 * answered: there is nobody to answer.  Our rx cbs out at the client
 * went with its region.
 */
static void
child_closed(p_rdata_t *rd)
{
	if (rd->child == C_NONE)
		return;
	abort_stop(rd);	/* its cbs are freed below */
	while (rd->tx_len > 0) {
		udi_cb_free(UDI_GCB(rd->txq[rd->tx_head]));
		rd->tx_head = (rd->tx_head + 1) % P_TXQ;
		rd->tx_len--;
	}
	rd->tx_off = 0;
	rd->b_q = rd->b_prio = 0;
	while (rd->c_len > 0) {
		udi_cb_free(UDI_GCB(rd->ctrlq[rd->c_head]));
		rd->c_head = (rd->c_head + 1) % P_CTRLQ;
		rd->c_len--;
	}
	if (rd->cur != NULL) {
		udi_cb_free(UDI_GCB(rd->cur));
		rd->cur = NULL;
	}
	rd->k = K_NONE;
	if (rd->breaking) {
		rd->breaking = FALSE;
		if (!rd->gone)
			rd->pending |= P_LINE;	/* LCR_H without BRK */
	}
	if (rd->child == C_BINDING) {
		/* still allocating rx cbs: rx_got finishes the job */
		rd->child = C_NONE;
		return;
	}
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
	if (rd->child_unbind != NULL) {
		udi_cb_free(UDI_GCB(rd->child_unbind));
		rd->child_unbind = NULL;
	}
	rd->child = C_NONE;
	rd->imsc = 0;
	rd->cr = CR_UARTEN | CR_TXE;
	if (!rd->gone)
		rd->pending |= P_CR;
	eng_kick(rd);
}

static void
abort_timer(udi_cb_t *gcb)
{
	p_rdata_t *rd = gcb->context;

	rd->abort_timing = FALSE;
	/* each op_abort acks (and so forgets) its cb or leaves it to
	 * finish: take them one by one */
	while (rd->n_abort > 0 && rd->child == C_BOUND) {
		udi_cb_t *orig = rd->abort_orig[--rd->n_abort];

		op_abort(rd, orig);
	}
	rd->n_abort = 0;
}

/*
 * UDI_CHANNEL_OP_ABORTED: complete the event first and act a moment
 * later.  env/common's op-abort bookkeeping (_udi_op_abort_q_remove)
 * breaks if the aborted op is completed from inside the event handler,
 * before the management agent has taken the event back
 * (drivers/udi_uart16550 does the same).
 * Every abort is remembered (env/common sends the OP_ABORTED events of
 * several aborts back to back, and each is gone once completed), up to
 * P_ABORTQ; one named while the timer runs rides on that timer.
 */
static void
p_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	p_chan_t *ch = UDI_GCB(cb)->context;
	p_rdata_t *rd = ch != NULL ? ch->rd : NULL;
	udi_time_t t;

	if (cb->event == UDI_CHANNEL_CLOSED && rd != NULL &&
	    UDI_GCB(cb)->channel == rd->child_chan) {
		child_closed(rd);
		if (rd->unbind_mgmt != NULL)
			teardown_try(rd);
	} else if (cb->event == UDI_CHANNEL_OP_ABORTED && rd != NULL &&
		   rd->child == C_BOUND && rd->abort_gcb != NULL) {
		if (rd->n_abort < P_ABORTQ)
			rd->abort_orig[rd->n_abort++] = cb->params.orig_cb;
		else
			udi_debug_printf("pl011: op_abort dropped (%d "
					 "waiting)\n", rd->n_abort);
		if (!rd->abort_timing) {
			t.seconds = 0;
			t.nanoseconds = 1000000UL;
			rd->abort_timing = TRUE;
			udi_timer_start(abort_timer, rd->abort_gcb, t);
		}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	p_chan_t *ch = gcb->context;
	p_rdata_t *rd = ch->rd;
	udi_x_serial_bind_cb_t *b = UDI_MCB(gcb, udi_x_serial_bind_cb_t);
	udi_x_serial_ctrl_cb_t line;

	if (new_cb != NULL) {
		new_cb->context = ch;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->child == C_NONE) {
		/* the client went while we were allocating */
		while (rd->n_rx_free > 0)
			udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
		rd->n_rx = 0;
		rd->child_bind = NULL;
		udi_cb_free(gcb);	/* its bind cb */
		if (rd->unbind_mgmt != NULL)
			teardown_try(rd);
		return;
	}
	if (rd->n_rx < P_N_RX) {
		udi_cb_alloc(rx_got, gcb, P_CB_RX, rd->child_chan);
		return;
	}
	rd->child_bind = NULL;
	/* 9600 8N1, no flow control, DTR and RTS up, interrupts on */
	rd->flow = UDI_X_SERIAL_FLOW_NONE;
	rd->xon_c = XON;
	rd->xoff_c = XOFF;
	rd->r_high = P_HIGH;
	rd->r_low = P_LOW;
	rd->peer_xoff = rd->throttled = FALSE;
	rd->tx_prio = 0;
	rd->r_head = rd->r_len = 0;
	rd->pend_oe = rd->pend_sw = rd->pend_modem = rd->pend_lost = FALSE;
	rd->msr_delta = 0;
	rd->rsr_oe = FALSE;
	rd->st_rx = rd->st_tx = rd->st_oe = rd->st_sw = 0;
	rd->st_pe = rd->st_fe = rd->st_brk = 0;
	rd->st_cts = rd->st_dsr = rd->st_rng = rd->st_dcd = 0;
	rd->cr = CR_UARTEN | CR_TXE | CR_RXE | CR_DTR | CR_RTS;
	udi_memset(&line, 0, sizeof line);
	line.baud = 9600;
	line.data_bits = 8;
	line.stop_bits = UDI_X_SERIAL_STOP_1;
	line.parity = UDI_X_SERIAL_PARITY_NONE;
	line.flow = UDI_X_SERIAL_FLOW_NONE;
	if (!line_from(rd, &line, FALSE)) {
		/* a clock too slow or fast for 9600: keep the divisor the
		 * probe found legal (IBRD 1), the client sets its own */
		rd->ibrd = 1;
		rd->fbrd = 0;
		rd->lcrh = LCRH_FEN | (3 << LCRH_WLEN_SHIFT);
	}
	rd->child = C_BOUND;
	build_batch(rd);	/* UARTIMSC for a bound child */
	mset(rd, M_TXN, 0);
	rd->pending = 0;
	b->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
	b->max_req = P_TXQ;
	b->n_ind = P_N_RX;
	b->instance_flags = 0;
	b->kind = UDI_X_SERIAL_KIND_UART;
	b->type = UDI_X_SERIAL_TYPE_OTHER;
	b->caps = UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF |
		UDI_X_SERIAL_CAP_MODEM | UDI_X_SERIAL_CAP_BREAK |
		UDI_X_SERIAL_CAP_ERR_PRECISE;
	b->fifo_size = (udi_ubit16_t)rd->fifo;
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = rd->clk / 16;
	/* IBRD 0xFFFF, FBRD 63: the slowest divisor */
	b->min_baud = rd->clk / (16UL * 0xFFFFUL) + 1;
	udi_x_serial_bind_ack(b, UDI_OK);
	rd->pending |= P_LINE;
	eng_kick(rd);
	rd->svc_due = TRUE;	/* pick up the modem lines */
	eng_kick(rd);
}

static void
p_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	p_chan_t *ch = UDI_GCB(cb)->context;
	p_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_SERIAL_VERSION_CURRENT) {
		cb->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->bound || rd->unbind_mgmt != NULL ||
	    rd->gone) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_bind = cb;
	rd->n_rx = rd->n_rx_free = 0;
	rx_got(UDI_GCB(cb), NULL);
}

static void
child_unbind_try(p_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->n_rx_free < rd->n_rx || rd->cur != NULL ||
	    rd->c_len > 0 || rd->eng != E_IDLE || rd->pending != 0 ||
	    rd->k != K_NONE || rd->brk_timer_on)
		return;
	rd->child_unbind = NULL;
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
	rd->child = C_NONE;
	udi_x_serial_unbind_ack(cb);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

static void
p_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	p_chan_t *ch = UDI_GCB(cb)->context;
	p_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	abort_stop(rd);
	/* META_CATALOGUE.md 1.5: what the unbind cuts short is TERMINATED */
	tx_abort_all(rd, UDI_STAT_TERMINATED);
	/* queued ctrl requests fail; a running one finishes */
	while (rd->c_len > 0) {
		udi_x_serial_ctrl_cb_t *c = rd->ctrlq[rd->c_head];

		rd->c_head = (rd->c_head + 1) % P_CTRLQ;
		rd->c_len--;
		ser_ctrl_ack(rd, c, UDI_STAT_TERMINATED);
	}
	if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN ||
	    rd->k == K_LINE_DRAIN)
		ctrl_ack(rd, UDI_STAT_TERMINATED);
	/* DTR and RTS down, receiver and interrupts off; the transmitter
	 * stays on so what is in its FIFO still leaves */
	rd->cr = CR_UARTEN | CR_TXE;
	rd->imsc = 0;
	if (!rd->gone)
		rd->pending = (rd->pending & ~P_LINE) | P_CR;
	eng_kick(rd);
	child_unbind_try(rd);
}

static void
p_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	p_chan_t *ch = UDI_GCB(cb)->context;
	p_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		ser_ctrl_ack(rd, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->gone) {
		ser_ctrl_ack(rd, cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->c_len == P_CTRLQ) {
		ser_ctrl_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	rd->ctrlq[(rd->c_head + rd->c_len) % P_CTRLQ] = cb;
	rd->c_len++;
	if (rd->cur == NULL)
		ctrl_next(rd);
	eng_kick(rd);
}

static void
p_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	p_chan_t *ch = UDI_GCB(cb)->context;
	p_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX) {
		cb->count = 0;
		ser_tx_ack(rd, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->gone) {
		cb->count = 0;
		ser_tx_ack(rd, cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->tx_len == P_TXQ) {
		cb->count = 0;
		ser_tx_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	rd->txq[(rd->tx_head + rd->tx_len) % P_TXQ] = cb;
	rd->tx_len++;
	if (cb->count == 0 && rd->tx_len == 1 && rd->b_q == 0) {
		tx_sent(rd, 0);
		return;
	}
	eng_kick(rd);
}

static void
p_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	p_chan_t *ch = UDI_GCB(cb)->context;
	p_rdata_t *rd = ch->rd;

	if (rd->n_rx_free < P_N_RX)
		rd->rx_free[rd->n_rx_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));
	if (rd->child == C_UNBINDING) {
		child_unbind_try(rd);
		return;
	}
	rx_flush(rd);
	eng_kick(rd);
}

/* ---- parent (bridge) bind ------------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

/*
 * Give back what the bind got so far, then fail it.  The log cb stays
 * until its records are out; final cleanup frees it.
 */
static void
bind_fail(p_rdata_t *rd, udi_status_t st)
{
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->brk_gcb != NULL)
		udi_cb_free(rd->brk_gcb);
	if (rd->abort_gcb != NULL)
		udi_cb_free(rd->abort_gcb);
	rd->io_gcb = rd->tick_gcb = rd->brk_gcb = rd->abort_gcb = NULL;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->pio);
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
	rd->active_cb = NULL;
}

static void
p_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_bus_bind_cb_t);
		udi_bus_bind_req(rd->bind_cb);
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	p_rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, P_CB_GCB, UDI_NULL_CHANNEL);
}

static udi_ubit32_t
pio_attrs(p_rdata_t *rd)
{
	return (rd->big_endian ? UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN) |
		UDI_PIO_STRICTORDER;
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	p_rdata_t *rd = gcb->context;

	if (rd->init_i++ == 0) {
		rd->pio = h;
		udi_pio_map(bind_pio_got, gcb, P_REGSET, 0, REGS_LEN,
			    isr_list, NELEM(isr_list), pio_attrs(rd), 0, 0);
		return;
	}
	rd->isr = h;
	udi_mem_alloc(bind_mem_got, gcb, P_MEMSIZE, UDI_MEM_MOVABLE);
}

/* the platform attributes the driver reads, in order (udi_x_platform.h) */
static const char *const plat_attr_names[] = {
	"bus_type", "plat_clock_frequency", "plat_reg0_size",
	"plat_reg_io_width", "plat_big_endian"
};

static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);

static void
bind_attr_next(udi_cb_t *gcb)
{
	p_rdata_t *rd = gcb->context;

	udi_instance_attr_get(bind_attr_got, gcb, plat_attr_names[rd->init_i],
			      0, rd->attr, sizeof (rd->attr));
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	p_rdata_t *rd = gcb->context;
	udi_ubit32_t v = (type == UDI_ATTR_UBIT32 && len == 4) ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->init_i) {
	case 0:
		if (type != UDI_ATTR_STRING ||
		    udi_strcmp((char *)rd->attr, "platform") != 0) {
			bind_fail(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case 1:
		rd->clk = v;
		break;
	case 2:
		rd->reg_size = v;
		break;
	case 3:
		rd->io_width = v;
		break;
	default:
		rd->big_endian = type == UDI_ATTR_BOOLEAN && len >= 1 &&
			rd->attr[0] != 0;
		break;
	}
	if (++rd->init_i < (int)NELEM(plat_attr_names)) {
		bind_attr_next(gcb);
		return;
	}
	if (rd->clk < 16) {
		plog(rd, UDI_LOG_ERROR, 205, 0, 0, 0, 0, 0, 0);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->io_width != 0 && rd->io_width != 4) {
		plog(rd, UDI_LOG_ERROR, 210, rd->io_width, 0, 0, 0, 0, 0);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->reg_size != 0 && rd->reg_size < REGS_LEN) {
		plog(rd, UDI_LOG_ERROR, 204, rd->reg_size, REGS_LEN, 0, 0, 0, 0);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* the ID registers only when the window holds them (the BCM2835
	 * describes 0x200 bytes: they are not ours to read there) */
	rd->id_win = rd->reg_size >= ID_LEN;
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, P_REGSET, 0,
		    rd->id_win ? ID_LEN : REGS_LEN, pl_list, NELEM(pl_list),
		    pio_attrs(rd), 0, 0);
}

static void
bind_log_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	p_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->log_gcb = new_cb;
	bind_attr_next(gcb);
}

static void
p_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
					   udi_channel_event_cb_t), st);
		rd->active_cb = NULL;
		return;
	}
	rd->clk = 0;
	rd->reg_size = 0;
	rd->io_width = 0;
	rd->big_endian = FALSE;
	rd->init_i = 0;
	if (rd->log_gcb != NULL) {
		bind_attr_next(UDI_GCB(cb));
		return;
	}
	/* the log cb first: a failing bind has something to say */
	udi_cb_alloc(bind_log_got, UDI_GCB(cb), P_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	p_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	switch (rd->init_i++) {
	case 0:
		rd->io_gcb = new_cb;
		break;
	case 1:
		rd->tick_gcb = new_cb;
		break;
	case 2:
		rd->brk_gcb = new_cb;
		break;
	default:
		rd->abort_gcb = new_cb;
		rd->eng = E_PROBE;
		udi_pio_trans(trans_done, rd->io_gcb, rd->pio, L_PROBE, NULL,
			      rd->mem);
		return;
	}
	udi_cb_alloc(bind_gcb_got, gcb, P_CB_GCB, UDI_NULL_CHANNEL);
}

/* what the probe found (label 5): fail the bind if no PL011 answers */
static void
bind_probe_done(p_rdata_t *rd)
{
	udi_ubit32_t fr = mword(rd, M_P_FR);
	udi_ubit32_t ib = mword(rd, M_P_IBRD), fb = mword(rd, M_P_FBRD);

	/* UARTFR bits 31:9 read as zero; IBRD is 16 bits, FBRD 6 */
	if ((fr >> FR_RSVD_SHIFT) != 0 || ib != 0x5A5 || fb != 0x2A) {
		plog(rd, UDI_LOG_ERROR, 203, fr, ib, fb, 0, 0, 0);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->id_win) {
		rd->eng = E_ID;
		udi_pio_trans(trans_done, rd->io_gcb, rd->pio, L_ID, NULL,
			      rd->mem);
		return;
	}
	rd->periph_id = rd->pcell_id = 0;
	rd->fifo = 16;
	plog(rd, UDI_LOG_INFORMATION, 201, rd->reg_size, rd->fifo, rd->clk,
	     0, 0, 0);
	bind_id_done(rd);
}

/* the ID registers are read (or cannot be): go on to the interrupt */
static void
bind_id_done(p_rdata_t *rd)
{
	if (rd->id_win) {
		unsigned i;
		udi_ubit32_t rev;

		rd->periph_id = rd->pcell_id = 0;
		for (i = 0; i < 4; i++) {
			rd->periph_id |= (mword(rd, M_ID + 4 * i) & 0xFF) <<
				(8 * i);
			rd->pcell_id |= (mword(rd, M_ID + 16 + 4 * i) & 0xFF) <<
				(8 * i);
		}
		/* PartNumber 0x011, Designer 0x41 (ARM): PeriphID 0x?41011
		 * with the revision in bits 23:20; r1p5 (revision 3) has
		 * 32-entry FIFOs, earlier ones 16 */
		rev = (rd->periph_id >> 20) & 0xF;
		rd->fifo = rev >= 3 ? 32 : 16;
		/* The UART of the Stellaris chips has 0x01180011 and FIFOs
		 * of 16. */
		if (((rd->periph_id & 0x000FFFFFUL) != 0x41011UL &&
		     rd->periph_id != 0x01180011UL) ||
		    rd->pcell_id != 0xB105F00DUL) {
			rd->fifo = 16;
			plog(rd, UDI_LOG_WARNING, 202, rd->periph_id,
			     rd->pcell_id, rd->fifo, 0, 0, 0);
		} else {
			plog(rd, UDI_LOG_INFORMATION, 200, rev, rd->periph_id,
			     rd->fifo, rd->clk, 0, 0);
		}
	}
	rd->cr = CR_UARTEN | CR_TXE;
	rd->lcrh = LCRH_FEN | (3 << LCRH_WLEN_SHIFT);
	rd->imsc = 0;
	rd->fr = FR_TXFE | FR_RXFE;
	rd->tx_idle = TRUE;
	rd->tx_wait = FALSE;
	udi_channel_spawn(bind_intr_chan, rd->active_cb,
			  rd->active_cb->channel, 0, P_OPS_IRQ, rd);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	p_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, P_CB_INTR,
		     UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	p_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
p_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* run polled: the tick services the chip */
		plog(rd, UDI_LOG_WARNING, 209, (udi_ubit32_t)st, P_TICK_MS,
		     0, 0, 0, 0);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		bind_event_cb(rd->active_cb, NULL);
		return;
	}
	rd->intr_attached = TRUE;
	/* the bridge owns the preprocessing handle now (unmaps it at
	   detach); after a failed attach it stays ours */
	rd->isr = UDI_NULL_PIO_HANDLE;
	rd->n_event = 0;
	udi_cb_alloc(bind_event_cb, rd->active_cb, P_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	p_rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = rd;
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_event < P_N_EVENT) {
			udi_cb_alloc(bind_event_cb, gcb, P_CB_INTR_EVENT,
				     rd->intr_chan);
			return;
		}
	}
	t.seconds = 0;
	t.nanoseconds = P_TICK_MS * 1000000UL;
	rd->tick_on = TRUE;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->bound = TRUE;
	rd->eng = E_IDLE;
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
}

static void
p_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
p_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->detaching = FALSE;
	teardown_try(rd);
}

/* ---- management ------------------------------------------------------------------ */

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	p_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/*
 * UDI_DMGMT_UNBIND: the child gone, the engine idle and no timer or log
 * record in flight, detach the interrupt (the bridge closes its channel
 * and frees the event cbs), free ours and unbind from the bridge;
 * devmgmt_ack at bus_unbind_ack.
 */
static void
teardown_try(p_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE ||
	    rd->eng != E_IDLE ||
	    rd->pending != 0 || rd->bind_cb == NULL)
		return;
	if (rd->tick_on) {
		rd->tick_on = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
	if (rd->brk_timer_on) {
		rd->brk_timer_on = FALSE;
		udi_timer_cancel(rd->brk_gcb);
	}
	if (rd->detaching)
		return;
	if (rd->intr_attached) {
		/* the tick gcb is free now: it carries the allocation */
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, P_CB_DETACH,
			     UDI_GCB(rd->bind_cb)->channel);
		return;
	}
	rd->log_len = 0;	/* what has not gone out stays unsaid */
	if (rd->log_busy)
		return;		/* log_done comes back here */
	udi_cb_free(rd->io_gcb);
	udi_cb_free(rd->tick_gcb);
	udi_cb_free(rd->brk_gcb);
	abort_stop(rd);
	udi_cb_free(rd->abort_gcb);
	udi_cb_free(rd->log_gcb);
	rd->io_gcb = rd->tick_gcb = rd->brk_gcb = rd->log_gcb = NULL;
	rd->abort_gcb = NULL;
	udi_mem_free(rd->mem);
	rd->mem = NULL;
	udi_pio_unmap(rd->pio);
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);	/* still ours if attach failed */
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	rd->bound = FALSE;
	udi_bus_unbind_req(rd->bind_cb);
	rd->bind_cb = NULL;
}

static void
p_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
p_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->bound) {
			rd->enum_pos = 1;
			attrstr(a++, "identifier", "pl011");
			attrstr(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, P_OPS_SER);
			return;
		}
		rd->enum_pos = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* RESUME (or UNBIND while suspended): what SUSPEND stopped runs again */
static void
resume_timers(p_rdata_t *rd)
{
	udi_time_t t;

	if (rd->tick_held) {
		rd->tick_held = FALSE;
		t.seconds = 0;
		t.nanoseconds = P_TICK_MS * 1000000UL;
		rd->tick_on = TRUE;
		udi_timer_start_repeating(tick, rd->tick_gcb, t);
	}
}

static void
p_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		/*
		 * META_CATALOGUE.md 1.8, as drivers/udi_uart16550: hold
		 * everything (the transmitter stops after the batch in
		 * flight, requests wait, nothing goes to the client); ack once
		 * the access in flight is over (eng_kick).  The tick stops; a
		 * BREAK's length runs on, the break ends at RESUME.
		 */
		if (!rd->bound || rd->suspended) {
			udi_devmgmt_ack(cb, 0, UDI_OK);
			return;
		}
		rd->suspended = TRUE;
		rd->suspend_mgmt = cb;
		if (rd->tick_on) {
			rd->tick_on = FALSE;
			rd->tick_held = TRUE;
			udi_timer_cancel(rd->tick_gcb);
		}
		eng_kick(rd);
		return;
	case UDI_DMGMT_RESUME:
		if (rd->suspended) {
			/*
			 * The chip may have lost everything: re-program the
			 * line from our copy (UARTIBRD, UARTFBRD, UARTLCR_H,
			 * UARTIFLS, UARTCR, UARTIMSC: L_LINE, which also
			 * flushes the transmit FIFO), then look at the chip;
			 * the client's first rx_ind carries STATE_LOST.
			 */
			rd->suspended = FALSE;
			if (!rd->gone) {
				rd->pending |= P_LINE;
				rd->svc_due = TRUE;
				rd->tx_wait = FALSE;
			}
			if (rd->child == C_BOUND)
				rd->pend_lost = TRUE;
			/* a DRAIN's bound (and SET_LINE's wait for the
			   FIFO) starts over: no ticks ran while suspended */
			rd->drain_t0 = rd->line_t0 = rd->ticks;
			resume_timers(rd);
		}
		udi_devmgmt_ack(cb, 0, UDI_OK);
		eng_kick(rd);		/* P_LINE first */
		ctrl_next(rd);		/* the held requests */
		rx_flush(rd);		/* STATE_LOST */
		eng_kick(rd);
		return;
	case UDI_DMGMT_UNBIND:
		break;
	default:	/* PREPARE_TO_SUSPEND, SHUTDOWN, PARENT_SUSPENDED */
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->unbind_mgmt != NULL || rd->bind_cb == NULL || !rd->bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->suspended) {
		rd->suspended = FALSE;
		resume_timers(rd);
	}
	rd->unbind_mgmt = cb;
	child_closed(rd);	/* a child still bound has been unbound */
	teardown_try(rd);
}

static void
p_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	p_rdata_t *rd = UDI_GCB(cb)->context;

	/* a failed bind leaves the log cb (its last records were going
	 * out); nothing else is ours by now */
	if (rd->log_gcb != NULL && !rd->log_busy) {
		udi_cb_free(rd->log_gcb);
		rd->log_gcb = NULL;
	}
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------ */

static udi_mgmt_ops_t p_mgmt_ops = {
	p_usage_ind,
	p_enumerate_req,
	p_devmgmt_req,
	p_final_cleanup_req
};

static udi_bus_device_ops_t p_bus_ops = {
	p_bus_channel_event_ind,
	p_bus_bind_ack,
	p_bus_unbind_ack,
	p_intr_attach_ack,
	p_intr_detach_ack
};

static udi_intr_handler_ops_t p_intr_ops = {
	p_intr_channel_event_ind,
	p_intr_event_ind
};

/* the counters (udi_x_serial 0.91: info_req, was CTRL_GET_STATS) */
static void
p_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	p_chan_t *ch = UDI_GCB(cb)->context;
	p_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_serial_info_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	cb->overruns = rd->st_oe;
	cb->sw_overruns = rd->st_sw;
	cb->parity_errs = rd->st_pe;
	cb->framing_errs = rd->st_fe;
	cb->breaks = rd->st_brk;
	cb->cts = rd->st_cts;
	cb->dsr = rd->st_dsr;
	cb->rng = rd->st_rng;
	cb->dcd = rd->st_dcd;
	udi_x_serial_info_ack(cb, UDI_OK);
}

static udi_x_serial_provider_ops_t p_ser_ops = {
	p_ser_channel_event_ind,
	p_ser_bind_req,
	p_ser_unbind_req,
	p_ser_ctrl_req,
	p_ser_tx_req,
	p_ser_rx_res,
	p_ser_info_req
};

static udi_ubit8_t p_flags[8] = { 0 };

static udi_primary_init_t p_primary_init = {
	&p_mgmt_ops,
	p_flags,
	0,
	2,			/* enumeration attrs */
	sizeof (p_rdata_t),
	0,
	0
};

static udi_ops_init_t p_ops_init_list[] = {
	{ P_OPS_BUS, P_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&p_bus_ops, p_flags },
	{ P_OPS_SER, P_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (p_chan_t), (udi_ops_vector_t *)&p_ser_ops, p_flags },
	{ P_OPS_IRQ, P_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&p_intr_ops, p_flags },
	{ 0 }
};

static udi_cb_init_t p_cb_init_list[] = {
	{ P_CB_BIND, P_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ P_CB_GCB, 0, 0, 0, 0, NULL },
	{ P_CB_RX, P_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ P_CB_INTR, P_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ P_CB_INTR_EVENT, P_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ P_CB_DETACH, P_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&p_primary_init,
	NULL,
	p_ops_init_list,
	p_cb_init_list,
	NULL,
	NULL
};
