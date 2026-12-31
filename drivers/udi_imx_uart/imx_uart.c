/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_imx_uart/imx_uart.c -- UDI driver for the UART of the
 * Freescale/NXP i.MX processors, as a udi_x_serial provider
 * (meta/serial/udi_x_serial.h).
 *
 * Parent: the platform bus (meta/platform/udi_x_platform.h), a udi_bridge
 *         provider: register set 0 holds the UART's 32-bit registers,
 *         interrupt 0 is its combined interrupt, and plat_clock_frequency
 *         is the rate of its "per" clock, from which the baud rate is made.
 * Child:  one, through udi_x_serial.
 *
 * The register layout is that of the i.MX21 and later: the test register
 * is at 0xB4 and one interrupt line covers all sources. The i.MX1 differs
 * in both and is not matched. The UART runs as DCE, its state after reset.
 * Its pins are named from the far end: RTS_B is an input, our CTS, and
 * CTS_B an output, our RTS. DSR_B is an output too, our DTR.
 *
 * Structure: the io engine of drivers/udi_pl011 (same project), with one
 * trans at a time on io_gcb. If the interrupt is ours, the preprocessing
 * list clears the enable bits in UCR1, which drops the line, and hands the
 * event to the region. The region's service trans drains the receive FIFO
 * with each character's error bits, refills the transmit FIFO and restores
 * the enables. The transmit interrupt is a level that is on whenever the
 * FIFO is below its threshold, so it is enabled only while there is data
 * that flow control lets out. A 20 ms timer runs the same service (lost
 * interrupts, DRAIN, environments without interrupts).
 *
 * URXD may be read only while the receiver is on, and UTXD written only
 * while the transmitter is on: otherwise the bus access itself fails.
 *
 * Bits 31:16 of the status registers read as zero. A USR2 with any of them
 * set, such as all ones from a dead bus, or a register access that the
 * environment reports as failed, means that the device is gone: the driver
 * stops touching the registers, fails outstanding requests with
 * UDI_STAT_NOT_RESPONDING and sends a last rx_ind with UDI_X_SERIAL_RX_GONE.
 *
 * PROVENANCE.md has the sources and the limits.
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

#define P_CB_GCB	1
#define P_CB_RX		2
#define P_CB_INTR	3
#define P_CB_INTR_EVENT	4
#define P_CB_DETACH	5
#define P_CB_BIND	6	/* named by udiprops.txt */

#define P_REGSET	0	/* the node's reg[0] */
#define P_N_RX		4	/* rx cbs we own */
#define P_N_EVENT	4	/* interrupt event cbs */
#define P_TXQ		32	/* tx_reqs queued */
#define P_CTRLQ		8	/* ctrl_reqs queued */
#define P_ABORTQ	16	/* op_aborts waiting for the 1 ms timer */
#define P_RING		1024	/* receive buffer */
#define P_HIGH		(P_RING * 3 / 4)
#define P_LOW		(P_RING / 4)
#define P_FIFO		32	/* characters in each FIFO */
#define P_RXMAX		64	/* characters drained per service */
#define P_TXMAX		32	/* characters offered per service */
#define P_TICK_MS	20
#define P_LINE_WAIT	25	/* ticks SET_LINE waits for the FIFO */
#define P_NLOG		8	/* log records queued */
#define P_MEMSIZE	512

/* ---- the UART ----------------------------------------------------------- */

#define R_URXD		0x00	/* receive one character */
#define R_UTXD		0x40	/* transmit one character */
#define R_UCR1		0x80
#define R_UCR2		0x84
#define R_UCR3		0x88
#define R_UCR4		0x8C
#define R_UFCR		0x90
#define R_USR1		0x94
#define R_USR2		0x98
#define R_UBIR		0xA4
#define R_UBMR		0xA8
#define R_UTS		0xB4

#define REGS_LEN	0xB8	/* through UTS */

#define RXD_CHARRDY	0x8000
#define RXD_OVRRUN	0x2000	/* it filled the FIFO's last entry */
#define RXD_FRMERR	0x1000
#define RXD_BRK		0x0800
#define RXD_PRERR	0x0400

#define UCR1_TRDYEN	0x2000
#define UCR1_RRDYEN	0x0200
#define UCR1_RTSDEN	0x0020
#define UCR1_SNDBRK	0x0010
#define UCR1_UARTEN	0x0001

#define UCR2_IRTS	0x4000	/* transmit whatever RTS_B says */
#define UCR2_CTS	0x1000	/* assert CTS_B (while CTSC is clear) */
#define UCR2_PREN	0x0100
#define UCR2_PROE	0x0080	/* odd */
#define UCR2_STPB	0x0040	/* 2 stop bits */
#define UCR2_WS		0x0020	/* 8 data bits, else 7 */
#define UCR2_ATEN	0x0008	/* interrupt on USR1_AGTIM */
#define UCR2_TXEN	0x0004
#define UCR2_RXEN	0x0002
#define UCR2_SRST	0x0001	/* write 0: reset; reads 0 meanwhile */

#define UCR3_DSR	0x0400	/* DSR_B high: not asserted */
#define UCR3_DCD	0x0200	/* the same for DCD_B and RI_B */
#define UCR3_RI		0x0100
#define UCR3_ADNIMP	0x0080	/* no autobaud improvements */
#define UCR3_RXDMUXSEL	0x0004	/* must be set on all of these chips */

#define UCR4_CTSTL	(32 << 10)	/* its reset value; CTSC is unused */

/* UFCR: a transmit interrupt below 16 characters, a receive interrupt from
 * 16, fewer wait for the ageing timer (8 character times without a new
 * one). RFDIV is 6 - n for a division by n from 1 to 6, and 6 for 7. */
#define UFCR_LEVELS	((16 << 10) | 16)
#define UFCR_RFDIV_SHIFT 7
#define UFCR_PROBE	0x0A81	/* another legal value, to read back */

#define USR1_RTSS	0x4000	/* RTS_B is asserted */
#define USR1_TRDY	0x2000
#define USR1_RTSD	0x1000	/* RTS_B changed; write 1 to clear */
#define USR1_RRDY	0x0200
#define USR1_AGTIM	0x0100	/* write 1 to clear */

#define USR2_TXFE	0x4000
#define USR2_TXDC	0x0008	/* FIFO and shift register are empty */
#define USR2_BRCD	0x0004	/* write 1 to clear */
#define USR2_ORE	0x0002	/* write 1 to clear */
#define USR2_RDR	0x0001	/* the receive FIFO is not empty */
#define USR_RSVD_SHIFT	16	/* bits 31:16 read as zero */

#define UTS_TXFULL	0x0010

/* UCR1's interrupt enables that we use. AGTIM's is UCR2_ATEN. */
#define INT_ALL		(UCR1_TRDYEN | UCR1_RRDYEN | UCR1_RTSDEN)
#define INT_BASE	(UCR1_RRDYEN | UCR1_RTSDEN)

#define XON		0x11
#define XOFF		0x13

/* trans memory: 32-bit words in native order, then bytes */
#define M_UCR1		0
#define M_UCR2		4
#define M_UCR3		8
#define M_UCR4		12
#define M_UFCR		16
#define M_UBIR		20
#define M_UBMR		24
#define M_RXLIM		28	/* most characters to drain, 0: receiver off */
#define M_TXN		32
#define M_TXDONE	36
#define M_RXN		40
#define M_GONE		44
#define M_RST		48	/* service: empty the transmit FIFO too;
				 * after it: the FIFOs were reset */
#define M_USR1		52	/* before its latched bits were cleared */
#define M_USR2		56
#define M_USR1E		60	/* at the end */
#define M_USR2E		64
#define M_UTSE		68
#define M_P_UCR2	72
#define M_P_UFCR	76
#define M_P_UBMR	80
#define M_P_USR1	84
#define M_P_USR2	88
#define M_TX		128	/* P_TXMAX bytes */
#define M_RX		160	/* P_RXMAX words: URXD as read */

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
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define OR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* every register is a 32-bit word */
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
 *   1  service: gone check; clear what is latched in USR1 and USR2 before
 *      draining, so that a character arriving meanwhile latches it again;
 *      drain RX (URXD words at M_RX, count M_RXN); write up to M_TXN
 *      bytes from M_TX until the FIFO is full (M_TXDONE says how many);
 *      then UCR1 = M_UCR1, or with M_RST set and characters left in the
 *      transmit FIFO go on at 8. Only a reset removes them, and it takes
 *      along a character that is just being received
 *   2  line: transmitter and receiver off, everything from mem, UCR2 and
 *      UCR1 last. UBMR must follow UBIR, which makes the pair effective
 *   3  UCR3, UCR2 and UCR1 from mem
 *   5  probe: all off, reset, read back UFCR and UBMR
 *   8  reset both FIFOs and the state machines, then line (the reset
 *      clears UBIR and UBMR at least)
 */
static udi_pio_trans_t pl_list[] = {
	LABEL(1),
	IN(R1, R_USR2), STM(R1, M_USR2),
	MOV(R2, R1), SHR(R2, USR_RSVD_SHIFT),
	SKIPZ(R2), BR(19),			/* reserved bits: gone */
	ANDI(R1, USR2_ORE | USR2_BRCD), OUT(R1, R_USR2),
	IN(R1, R_USR1), STM(R1, M_USR1),
	ANDI(R1, USR1_RTSD | USR1_AGTIM), OUT(R1, R_USR1),
	IMM(R4, 0),				/* characters */
	LDM(R5, M_RXLIM),
	IMM(R0, M_RX),				/* word pointer */
	LABEL(10),
	SKIPNZ(R5), BR(11),
	IN(R1, R_USR2), ANDI(R1, USR2_RDR),
	SKIPNZ(R1), BR(11),			/* receive FIFO empty */
	IN(R3, R_URXD),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B4, R3 },
	ADDI(R0, 4),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(10),
	LABEL(11),
	STM(R4, M_RXN),
	IMM(R4, 0),
	LDM(R5, M_TXN),
	IMM(R0, M_TX),
	LABEL(12),
	SKIPNZ(R5), BR(13),
	IN(R1, R_UTS), ANDI(R1, UTS_TXFULL),
	SKIPZ(R1), BR(13),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, R_UTXD),
	ADDI(R0, 1),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(12),
	LABEL(13),
	STM(R4, M_TXDONE),
	RDM(R1, R_USR1, M_USR1E),
	RDM(R1, R_UTS, M_UTSE),
	RDM(R1, R_USR2, M_USR2E),
	ANDI(R1, USR2_TXFE),
	LDM(R2, M_RST),
	SKIPNZ(R2), BR(14),
	SKIPNZ(R1), BR(8),
	IMM(R1, 0), STM(R1, M_RST),		/* nothing there to reset */
	LABEL(14),
	WRM(R_UCR1, M_UCR1),
	ENDI(0),
	LABEL(19),
	IMM(R2, 1), STM(R2, M_GONE),
	ENDI(0),

	LABEL(8),
	WRI(R_UCR2, 0),
	IMM(R5, 100),
	LABEL(80),
	IN(R1, R_UCR2), ANDI(R1, UCR2_SRST),
	SKIPZ(R1), BR(2),
	DELAY(1),
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(80),
	/* FALLTHROUGH */
	LABEL(2),
	WRI(R_UCR1, UCR1_UARTEN),
	LDM(R3, M_UCR2),			/* the outputs keep their levels */
	ANDI(R3, 0xFFFF & ~(UCR2_TXEN | UCR2_RXEN | UCR2_ATEN)),
	OUT(R3, R_UCR2),
	WRM(R_UCR3, M_UCR3),
	WRM(R_UCR4, M_UCR4),
	WRM(R_UFCR, M_UFCR),
	WRM(R_UBIR, M_UBIR),
	WRM(R_UBMR, M_UBMR),
	WRM(R_UCR2, M_UCR2),
	WRM(R_UCR1, M_UCR1),
	ENDI(0),

	LABEL(3),
	WRM(R_UCR3, M_UCR3),
	WRM(R_UCR2, M_UCR2),
	WRM(R_UCR1, M_UCR1),
	ENDI(0),

	LABEL(5),
	WRI(R_UCR1, 0),
	WRI(R_UCR4, UCR4_CTSTL),		/* no interrupt enabled here */
	WRI(R_UCR2, 0),
	IMM(R5, 100),
	LABEL(50),
	IN(R1, R_UCR2), STM(R1, M_P_UCR2),
	ANDI(R1, UCR2_SRST),
	SKIPZ(R1), BR(51),
	DELAY(1),
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(50),
	LABEL(51),
	WRI(R_UCR3, UCR3_DSR | UCR3_DCD | UCR3_RI | UCR3_ADNIMP |
	    UCR3_RXDMUXSEL),
	WRI(R_UFCR, UFCR_PROBE), RDM(R1, R_UFCR, M_P_UFCR),
	WRI(R_UBMR, 0x5A5), RDM(R1, R_UBMR, M_P_UBMR),
	RDM(R1, R_USR1, M_P_USR1),
	RDM(R1, R_USR2, M_P_USR2),
	ENDI(0)
};

#define L_SERVICE	1
#define L_LINE		2
#define L_CR		3
#define L_PROBE		5

/*
 * Interrupt preprocessing. A source is ours if its status and its enable
 * are both set. Then clear the enables and hand the sources to the region.
 * AGTIM is cleared instead: its enable is in UCR2, and characters still in
 * the FIFO latch it again. Without a source, or with reserved bits set (the
 * device is gone, which the region finds out by itself), it is not ours.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_USR1),
	MOV(R1, R0), SHR(R1, USR_RSVD_SHIFT),
	SKIPZ(R1), BR(9),
	IN(R2, R_UCR1),
	MOV(R3, R2), ANDI(R3, UCR1_TRDYEN | UCR1_RRDYEN), /* as in USR1 */
	MOV(R4, R2), ANDI(R4, UCR1_RTSDEN), SHL(R4, 7),	/* USR1_RTSD */
	OR(R3, R4),
	IN(R4, R_UCR2), ANDI(R4, UCR2_ATEN), SHL(R4, 5), /* USR1_AGTIM */
	OR(R3, R4),
	AND(R0, R3),
	SKIPNZ(R0), BR(9),
	ANDI(R2, 0xFFFF & ~INT_ALL), OUT(R2, R_UCR1),
	MOV(R3, R0), ANDI(R3, USR1_AGTIM), OUT(R3, R_USR1),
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
enum { E_IDLE, E_PROBE, E_RUN };	/* what the trans on io_gcb is */
/* ctrl request in progress */
enum { K_NONE, K_WRITE, K_LINE_DRAIN, K_DRAIN, K_BREAK_DRAIN, K_BREAK_ON,
       K_BREAK_WAIT, K_BREAK_OFF, K_DONE };

typedef struct {
	udi_ubit8_t	severity;
	udi_ubit16_t	msg;
	udi_ubit32_t	a[6];
} p_log_t;

/* what makes the rate and the character format */
typedef struct {
	udi_ubit32_t	fmt;		/* bits of UCR2 */
	udi_ubit32_t	ufcr, ubir, ubmr;
	udi_ubit32_t	rate;		/* what the divisor gives */
} p_line_t;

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
	udi_ubit32_t	clk;		/* the "per" clock, Hz */
	udi_ubit32_t	reg_size;	/* reg[0]'s size, 0 if not given */
	udi_ubit32_t	io_width;	/* plat_reg_io_width, 0 if not given */
	udi_boolean_t	big_endian;
	udi_ubit8_t	attr[64];	/* udi_instance_attr_get buffer */

	/* hardware */
	udi_ubit32_t	ucr1;		/* without interrupts and break */
	udi_ubit32_t	ucr2, ucr3;	/* UCR2 without the format */
	p_line_t	line;		/* in the hardware */
	p_line_t	next;		/* SET_LINE's, until the FIFO drained */
	udi_ubit32_t	ien;		/* the UCR1 interrupt enables */
	udi_boolean_t	relined;	/* SET_LINE changed rate or format */
	udi_ubit8_t	flow;		/* UDI_X_SERIAL_FLOW_* bits */
	udi_ubit8_t	xon_c, xoff_c;	/* flow characters */
	unsigned	r_high, r_low;	/* ring levels for XOFF/XON, RTS */
	udi_ubit8_t	msr_delta;	/* inputs changed since last rx_ind */
	udi_ubit32_t	usr1;		/* USR1 at the last service's end */
	udi_boolean_t	tx_full;	/* the transmit FIFO then */
	udi_boolean_t	tx_idle;	/* last seen: all sent */
	udi_boolean_t	tx_wait;	/* a batch went out: wait for the TX
					   interrupt or the tick */
	udi_boolean_t	gone;
	udi_boolean_t	flush_tx;	/* P_FLUSH resets the FIFOs */
	udi_boolean_t	drop_rx;	/* P_FLUSH discards what it drains */
	udi_boolean_t	drop_now;	/* and so does the service running */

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
	udi_ubit16_t	tx_xchar;	/* SEND_XCHAR's byte | 0x100, or 0 */
	udi_boolean_t	peer_xoff;	/* the far end said XOFF */
	unsigned	b_prio, b_q;	/* the batch in mem */
	udi_ubit8_t	m_prio;		/* tx_prio in it */
	udi_boolean_t	breaking;

	/* receive */
	udi_ubit8_t	ring[P_RING];
	udi_ubit8_t	ringf[P_RING];
	unsigned	r_head, r_len;
	udi_boolean_t	pend_oe, pend_sw, pend_modem, pend_gone, pend_lost;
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
	udi_ubit32_t	st_cts;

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

/* rd->pending bits, run in this order (P_LINE does P_CR's work too) */
#define P_LINE		0x01
#define P_CR		0x02
#define P_FLUSH		0x04

static void eng_kick(p_rdata_t *rd);
static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void ctrl_next(p_rdata_t *rd);
static void child_unbind_try(p_rdata_t *rd);
static void teardown_try(p_rdata_t *rd);
static void rx_flush(p_rdata_t *rd);

/* the word at off of the trans memory */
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
 * The rate is clk / (16 x div) x (UBIR + 1) / (UBMR + 1): RFDIV divides by
 * div (1..7), and the rate multiplier passes UBIR + 1 of UBMR + 1 clocks,
 * each 1..65536. A small div keeps the multiplier's jitter small, so take
 * the smallest that reaches the rate, and the best fraction for it: the
 * last convergent of num / den's continued fraction that fits, or the
 * intermediate one after it if that is nearer.
 * FALSE if the rate cannot be made.
 */
#define BRM_MAX		65536UL

static udi_boolean_t
brm_from(udi_ubit32_t clk, udi_ubit32_t baud, unsigned *div,
	 udi_ubit32_t *mul, udi_ubit32_t *mod)
{
	udi_ubit32_t num, den, a, t, max;
	udi_ubit32_t p0, q0, p1, q1;
	unsigned d;

	if (baud == 0 || baud > clk / 16)
		return FALSE;
	for (d = 1; d <= 7; d++) {
		if (baud > clk / 16 / d)
			return FALSE;
		if (16 * d * baud >= clk / BRM_MAX + 1)
			break;		/* num / den is at least 1 / 65536 */
	}
	if (d > 7)
		return FALSE;
	num = 16 * d * baud;
	den = clk;
	p0 = 0, q0 = 1;
	p1 = 1, q1 = 0;
	while (den != 0) {
		a = num / den;
		t = num % den;
		num = den;
		den = t;
		max = q1 != 0 ? (BRM_MAX - q0) / q1 : a;
		if (a > max) {
			if (max > a / 2) {
				p1 = max * p1 + p0;
				q1 = max * q1 + q0;
			}
			break;
		}
		t = a * p1 + p0;
		p0 = p1;
		p1 = t;
		t = a * q1 + q0;
		q0 = q1;
		q1 = t;
	}
	if (p1 == 0)
		return FALSE;
	*div = d;
	*mul = p1;
	*mod = q1;
	return TRUE;
}

/* the rate that these give, rounded: clk x mul / (16 x div x mod) without
 * a 64-bit product */
static udi_ubit32_t
brm_rate(udi_ubit32_t clk, unsigned div, udi_ubit32_t mul, udi_ubit32_t mod)
{
	udi_ubit32_t den = 16UL * div * mod;	/* below 2^23 */
	udi_ubit32_t q = clk / den, r = clk % den, quot = 0, rem = 0;
	int bit;

	for (bit = 16; bit >= 0; bit--) {
		quot = 2 * quot;
		rem = 2 * rem;
		if ((mul >> bit) & 1) {
			quot += q;
			rem += r;
		}
		quot += rem / den;
		rem %= den;
	}
	return quot + (2 * rem >= den);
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
	if ((rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) && !(rd->usr1 & USR1_RTSS))
		return FALSE;
	return TRUE;
}

/* may a flow character or SEND_XCHAR's byte go out now? */
static udi_boolean_t
prio_allowed(p_rdata_t *rd)
{
	return rd->child == C_BOUND && !rd->breaking &&
		rd->k != K_BREAK_ON && rd->k != K_BREAK_WAIT &&
		rd->k != K_LINE_DRAIN;
}

/* the interrupt enables for now: the transmit interrupt only with work */
static udi_ubit32_t
want_ien(p_rdata_t *rd, udi_boolean_t tx)
{
	if (rd->child != C_BOUND || rd->gone)
		return 0;
	return INT_BASE | (tx ? UCR1_TRDYEN : 0);
}

/* UCR1 to UCR3 in mem from rd */
static void
cr_mem(p_rdata_t *rd)
{
	mset(rd, M_UCR1, rd->ucr1 | rd->ien |
	     (rd->breaking ? UCR1_SNDBRK : 0));
	mset(rd, M_UCR2, rd->ucr2 | rd->line.fmt);
	mset(rd, M_UCR3, rd->ucr3);
}

/* mem for L_LINE from rd */
static void
line_mem(p_rdata_t *rd)
{
	cr_mem(rd);
	mset(rd, M_UCR4, UCR4_CTSTL);
	mset(rd, M_UFCR, rd->line.ufcr);
	mset(rd, M_UBIR, rd->line.ubir);
	mset(rd, M_UBMR, rd->line.ubmr);
}

/* put the next transmit batch and the rest of a service in mem */
static void
build_batch(p_rdata_t *rd)
{
	udi_ubit8_t *m = rd->mem;
	unsigned n = 0, off;
	int i, q;

	rd->b_prio = rd->b_q = 0;
	if (prio_allowed(rd)) {
		rd->m_prio = rd->tx_prio;
		if (rd->tx_prio != 0)
			m[M_TX + n++] = rd->tx_prio;
		if (rd->tx_xchar != 0)
			m[M_TX + n++] = (udi_ubit8_t)rd->tx_xchar;
		rd->b_prio = n;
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
	q = n > 0 || (rd->child == C_BOUND && rd->tx_len > 0 &&
		      tx_allowed(rd));
	rd->ien = want_ien(rd, (udi_boolean_t)q);
	line_mem(rd);
	mset(rd, M_TXN, n);
	mset(rd, M_GONE, 0);
	mset(rd, M_RST, 0);
	mset(rd, M_RXLIM, (rd->ucr2 & UCR2_RXEN) ? P_RXMAX : 0);
}

/* the service that a FLUSH asks for: send nothing, drain, reset */
static void
build_flush(p_rdata_t *rd)
{
	build_batch(rd);
	rd->b_prio = rd->b_q = 0;
	mset(rd, M_TXN, 0);
	mset(rd, M_RST, rd->flush_tx);
	if (rd->flush_tx)
		rd->tx_wait = FALSE;	/* there will be room */
	rd->flush_tx = FALSE;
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
	unsigned prio = n < rd->b_prio ? n : rd->b_prio;

	n -= prio;
	if (prio > 0 && rd->m_prio != 0) {
		/* the level may have asked for the other one meanwhile */
		if (rd->tx_prio == rd->m_prio)
			rd->tx_prio = 0;
		prio--;
	}
	if (prio > 0)
		rd->tx_xchar = 0;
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

/* flow control from the ring's level; TRUE if UCR2 must change */
static udi_boolean_t
throttle_check(p_rdata_t *rd)
{
	udi_boolean_t cr = FALSE;

	if (!rd->throttled && rd->r_len >= rd->r_high) {
		rd->throttled = TRUE;
		if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
			rd->ucr2 &= ~(udi_ubit32_t)UCR2_CTS;
			cr = TRUE;
		}
		if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
			rd->tx_prio = rd->xoff_c;
	} else if (rd->throttled && rd->r_len <= rd->r_low) {
		rd->throttled = FALSE;
		if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
			rd->ucr2 |= UCR2_CTS;
			cr = TRUE;
		}
		if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
			rd->tx_prio = rd->xon_c;
	}
	return cr;
}

/* the modem byte of udi_x_serial. As DCE the UART has no DSR, DCD or RI
 * input. */
static udi_ubit8_t
modem_now(p_rdata_t *rd)
{
	udi_ubit8_t m = 0;

	if (!(rd->ucr3 & UCR3_DSR))
		m |= UDI_X_SERIAL_DTR;
	if (rd->ucr2 & UCR2_CTS)
		m |= UDI_X_SERIAL_RTS;
	if (rd->usr1 & USR1_RTSS)
		m |= UDI_X_SERIAL_CTS;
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
	udi_ubit32_t usr1, usr2;
	udi_boolean_t lost, drop = rd->drop_now;

	rd->drop_now = FALSE;
	if (mword(rd, M_GONE) != 0) {
		rd->b_prio = rd->b_q = 0;
		gone_now(rd);
		return;
	}
	/*
	 * An overrun lost what came after the character in the FIFO's last
	 * entry. URXD marks that entry whether or not more came, so only
	 * USR2_ORE tells. Flag the character behind the gap: the one after
	 * the marked one, which may still be to come.
	 */
	usr2 = mword(rd, M_USR2);
	lost = (usr2 & USR2_ORE) != 0;
	if (lost)
		rd->st_oe++;
	for (i = 0; i < n && i < P_RXMAX; i++) {
		udi_ubit32_t rx = mword(rd, M_RX + 4 * i);
		udi_ubit8_t c = (udi_ubit8_t)(rx & 0xFF), f = 0;

		if (!(rx & RXD_CHARRDY))
			continue;
		if (rx & RXD_BRK) {
			f = UDI_X_SERIAL_RX_BREAK;
			c = 0;
			rd->st_brk++;
		} else if (rx & RXD_FRMERR) {
			f = UDI_X_SERIAL_RX_FRAMING;
			rd->st_fe++;
		} else if (rx & RXD_PRERR) {
			f = UDI_X_SERIAL_RX_PARITY;
			rd->st_pe++;
		}
		if (rd->pend_oe)
			f |= UDI_X_SERIAL_RX_OVERRUN;
		rd->pend_oe = lost && (rx & RXD_OVRRUN);
		if (rd->pend_oe)
			lost = FALSE;
		if (rd->child != C_BOUND)
			continue;	/* nobody to give it to */
		if (f == 0 && (rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon_c || c == rd->xoff_c)) {
			rd->peer_xoff = c == rd->xoff_c;
			continue;
		}
		if (drop)
			continue;
		ring_put(rd, c, f);
	}
	if (lost)
		rd->pend_oe = TRUE;
	if (drop)
		rd->pend_oe = FALSE;
	usr1 = mword(rd, M_USR1E);
	usr2 = mword(rd, M_USR2E);
	/* a reset took what was in the FIFO */
	rd->tx_idle = mword(rd, M_RST) != 0 ||
		((usr2 & USR2_TXDC) && mword(rd, M_TXDONE) == 0);
	rd->tx_full = mword(rd, M_RST) == 0 &&
		(mword(rd, M_UTSE) & UTS_TXFULL) != 0;
	if (mword(rd, M_TXDONE) != 0)
		rd->tx_wait = TRUE;
	tx_sent(rd, mword(rd, M_TXDONE));
	if (((usr1 ^ rd->usr1) & USR1_RTSS) ||
	    (mword(rd, M_USR1) & USR1_RTSD)) {
		/* RTSD catches a pulse shorter than the service period */
		rd->st_cts++;
		if (rd->child == C_BOUND) {
			rd->pend_modem = TRUE;
			rd->msr_delta |= UDI_X_SERIAL_CTS;
		}
	}
	rd->usr1 = usr1;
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
		} else if (rd->pending & P_CR) {
			rd->pending &= ~P_CR;
			cr_mem(rd);
			run(rd, L_CR);
		} else {
			rd->pending &= ~P_FLUSH;
			build_flush(rd);
			rd->drop_now = rd->drop_rx;
			rd->drop_rx = FALSE;
			run(rd, L_SERVICE);
		}
		return;
	}
	if (rd->k == K_WRITE || rd->k == K_BREAK_ON || rd->k == K_BREAK_OFF) {
		/* its write waited for the engine */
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
	    !rd->tx_wait && !rd->tx_full &&
	    (((rd->tx_prio != 0 || rd->tx_xchar != 0) && prio_allowed(rd)) ||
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
	udi_ubit32_t mul, mod;
	p_line_t l;
	unsigned div;

	if ((cb->data_bits != 7 && cb->data_bits != 8) ||
	    cb->parity > UDI_X_SERIAL_PARITY_EVEN ||
	    (cb->stop_bits != UDI_X_SERIAL_STOP_1 &&
	     cb->stop_bits != UDI_X_SERIAL_STOP_2) ||
	    (cb->flow & ~(UDI_X_SERIAL_FLOW_RTS_CTS |
			  UDI_X_SERIAL_FLOW_XON_XOFF)) ||
	    cb->xoff_limit > P_RING || cb->xon_limit > P_RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit != 0 &&
	     cb->xon_limit >= cb->xoff_limit))
		return FALSE;
	if (!brm_from(rd->clk, cb->baud, &div, &mul, &mod)) {
		plog(rd, UDI_LOG_WARNING, 207, cb->baud, rd->clk, 0, 0, 0, 0);
		return FALSE;
	}
	l.rate = brm_rate(rd->clk, div, mul, mod);
	if (say)
		plog(rd, UDI_LOG_INFORMATION, 206, cb->baud, div, mul, mod,
		     l.rate, 0);
	l.fmt = 0;
	if (cb->data_bits == 8)
		l.fmt |= UCR2_WS;
	if (cb->stop_bits == UDI_X_SERIAL_STOP_2)
		l.fmt |= UCR2_STPB;
	if (cb->parity != UDI_X_SERIAL_PARITY_NONE)
		l.fmt |= UCR2_PREN;
	if (cb->parity == UDI_X_SERIAL_PARITY_ODD)
		l.fmt |= UCR2_PROE;
	l.ufcr = UFCR_LEVELS | ((div < 7 ? 6 - div : 6) << UFCR_RFDIV_SHIFT);
	l.ubir = mul - 1;
	l.ubmr = mod - 1;
	/* writing even the same divisor restarts it, which would break a
	 * character on the line: a change of flow control leaves it alone */
	rd->relined = l.fmt != rd->line.fmt || l.ufcr != rd->line.ufcr ||
		l.ubir != rd->line.ubir || l.ubmr != rd->line.ubmr;
	rd->next = l;
	if (cb->flow != rd->flow) {
		/* leaving a flow mode releases its holds */
		rd->peer_xoff = FALSE;
		if (rd->throttled && (rd->flow & UDI_X_SERIAL_FLOW_XON_IN))
			rd->tx_prio = rd->xon_c;
		rd->throttled = FALSE;
		rd->flow = cb->flow;
		rd->ucr2 |= UCR2_CTS;
	}
	rd->xon_c = cb->xon_char != 0 ? cb->xon_char : XON;
	rd->xoff_c = cb->xoff_char != 0 ? cb->xoff_char : XOFF;
	rd->r_high = cb->xoff_limit != 0 ? cb->xoff_limit : P_HIGH;
	rd->r_low = cb->xon_limit != 0 ? cb->xon_limit : P_LOW;
	if (rd->r_low >= rd->r_high)
		rd->r_low = rd->r_high / 2;
	/* RTS/CTS: the transmitter itself stops on RTS_B (IRTS clear);
	 * our output follows the receive ring's level (CTSC stays clear) */
	if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS)
		rd->ucr2 &= ~(udi_ubit32_t)UCR2_IRTS;
	else
		rd->ucr2 |= UCR2_IRTS;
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
			/* no divisor or format change while a character is
			 * going out; the FIFO empties first */
			if (rd->relined && (rd->b_q > 0 || !rd->tx_idle) &&
			    rd->ticks - rd->line_t0 < P_LINE_WAIT)
				return;
			rd->k = K_WRITE;
			/* FALLTHROUGH */
		case K_WRITE:
			if (rd->eng != E_IDLE)
				return;
			rd->k = K_DONE;
			rd->line = rd->next;
			if (rd->relined) {
				line_mem(rd);
				run(rd, L_LINE);
			} else {
				cr_mem(rd);
				run(rd, L_CR);
			}
			return;
		case K_DONE:
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE)
				cb->baud = rd->line.rate;
			cb->modem = modem_now(rd);
			ctrl_ack(rd, rd->cur_st);
			continue;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (rd->tx_len > 0 || rd->tx_prio != 0 ||
			    rd->tx_xchar != 0 ||
			    rd->b_q > 0 || !rd->tx_idle) {
				/* bounded, so nothing waits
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
			cr_mem(rd);
			rd->k = K_BREAK_WAIT;
			run(rd, L_CR);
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
			rd->breaking = FALSE;
			cr_mem(rd);
			rd->k = K_DONE;
			run(rd, L_CR);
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
		case UDI_X_SERIAL_CTRL_BREAK:
			if (cb->arg < 1 || cb->arg > 10000) {
				ctrl_ack(rd, UDI_STAT_INVALID_STATE);
				continue;
			}
			rd->k = K_BREAK_DRAIN;
			rd->drain_t0 = rd->ticks;
			rd->svc_due = TRUE;
			continue;
		case UDI_X_SERIAL_CTRL_DRAIN:
			rd->k = K_DRAIN;
			rd->drain_t0 = rd->ticks;
			rd->svc_due = TRUE;
			continue;
		default:	/* RS-485, wake, reserved ones */
			ctrl_ack(rd, UDI_STAT_NOT_SUPPORTED);
			continue;
		}
	}
}

/* FLUSH: arg UDI_X_SERIAL_FLUSH_* */
static void
do_flush(p_rdata_t *rd, udi_ubit32_t arg)
{
	if (arg & UDI_X_SERIAL_FLUSH_RX) {
		rd->r_head = rd->r_len = 0;
		rd->pend_oe = rd->pend_sw = FALSE;
		rd->drop_rx = TRUE;
		if (rd->eng != E_IDLE)
			rd->drop_now = TRUE;	/* what it reads is older */
		rd->pending |= P_FLUSH;
	}
	if (arg & UDI_X_SERIAL_FLUSH_TX) {
		tx_abort_all(rd, UDI_STAT_ABORTED);
		rd->flush_tx = TRUE;
		rd->pending |= P_FLUSH;
		/* a DRAIN, or a BREAK still waiting for the drain, is
		 * flushed with the data it waited for */
		if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN) {
			rd->cur->modem = modem_now(rd);
			ctrl_ack(rd, UDI_STAT_ABORTED);
			ctrl_next(rd);
		}
	}
}

/*
 * The immediate requests (FLUSH, SET_MODEM, GET_MODEM, SEND_XCHAR) are
 * answered at once and never wait behind a DRAIN or BREAK. TRUE if cb was
 * one of them. What they change in the hardware is written before any later
 * request (rd->pending).
 */
static udi_boolean_t
ctrl_immediate(p_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_FLUSH:
		do_flush(rd, cb->arg);
		break;
	case UDI_X_SERIAL_CTRL_SET_MODEM:
		if (cb->modem_mask & UDI_X_SERIAL_DTR) {
			rd->ucr3 &= ~(udi_ubit32_t)UCR3_DSR;
			if (!(cb->modem & UDI_X_SERIAL_DTR))
				rd->ucr3 |= UCR3_DSR;
		}
		if ((cb->modem_mask & UDI_X_SERIAL_RTS) &&
		    !(rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS)) { /* else ours */
			rd->ucr2 &= ~(udi_ubit32_t)UCR2_CTS;
			if (cb->modem & UDI_X_SERIAL_RTS)
				rd->ucr2 |= UCR2_CTS;
		}
		rd->pending |= P_CR;
		break;
	case UDI_X_SERIAL_CTRL_GET_MODEM:
		break;
	case UDI_X_SERIAL_CTRL_SEND_XCHAR:
		if (cb->arg > 0xFF)
			st = UDI_STAT_INVALID_STATE;
		else if (rd->tx_xchar != 0)
			st = UDI_STAT_BUSY;
		else
			rd->tx_xchar = (udi_ubit16_t)(0x100 | cb->arg);
		break;
	default:
		return FALSE;
	}
	cb->modem = modem_now(rd);
	ser_ctrl_ack(rd, cb, st);
	return TRUE;
}

/*
 * udi_channel_op_abort on a ctrl_req or tx_req (META_CATALOGUE.md 1.3,
 * as drivers/udi_uart16550): a DRAIN or a BREAK's drain ends ABORTED, a
 * running break is cut short (ABORTED when it is over), a queued
 * request is taken out and answered ABORTED.  A request already writing
 * the chip (SET_LINE) finishes, and so does a tx_req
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

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	p_rdata_t *rd = gcb->context;
	int was = rd->eng;

	(void)buf; (void)result;
	rd->eng = E_IDLE;
	if (was == E_PROBE) {
		if (st != UDI_OK)
			mset(rd, M_P_UCR2, ~(udi_ubit32_t)0);
		bind_probe_done(rd);
		return;
	}
	if (st != UDI_OK)
		gone_now(rd);
	ctrl_next(rd);
	eng_kick(rd);
}

/* the service entry finishes through here (distinct from writes) */
static void
svc_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	p_rdata_t *rd = gcb->context;

	(void)buf; (void)result;
	rd->eng = E_IDLE;
	if (st != UDI_OK)
		mset(rd, M_GONE, 1);	/* the rest is an old service's */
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
	udi_intr_event_rdy(cb);		/* its enables stay clear until the service */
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

/* DTR and RTS down, receiver and interrupts off; the transmitter stays on
 * so that what is in its FIFO still leaves */
static void
quiesce(p_rdata_t *rd)
{
	rd->ien = 0;
	rd->ucr2 = (rd->ucr2 | UCR2_IRTS) &
		~(udi_ubit32_t)(UCR2_CTS | UCR2_RXEN | UCR2_ATEN);
	rd->ucr3 |= UCR3_DSR;
	if (!rd->gone)
		rd->pending |= P_CR;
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
	if (rd->brk_timer_on) {
		/* or it would end the next client's break */
		rd->brk_timer_on = FALSE;
		udi_timer_cancel(rd->brk_gcb);
	}
	if (rd->breaking) {
		rd->breaking = FALSE;
		if (!rd->gone)
			rd->pending |= P_CR;	/* UCR1 without SNDBRK */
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
	quiesce(rd);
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
			udi_debug_printf("imxuart: op_abort dropped (%d "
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
	rd->tx_xchar = 0;
	rd->flush_tx = rd->drop_rx = rd->drop_now = FALSE;
	rd->r_head = rd->r_len = 0;
	rd->pend_oe = rd->pend_sw = rd->pend_modem = rd->pend_lost = FALSE;
	rd->msr_delta = 0;
	rd->st_rx = rd->st_tx = rd->st_oe = rd->st_sw = 0;
	rd->st_pe = rd->st_fe = rd->st_brk = 0;
	rd->st_cts = 0;
	rd->ucr1 = UCR1_UARTEN;
	rd->ucr2 = UCR2_IRTS | UCR2_CTS | UCR2_ATEN | UCR2_TXEN | UCR2_RXEN |
		UCR2_SRST;
	rd->ucr3 = UCR3_DCD | UCR3_RI | UCR3_ADNIMP | UCR3_RXDMUXSEL;
	udi_memset(&line, 0, sizeof line);
	line.baud = 9600;
	line.data_bits = 8;
	line.stop_bits = UDI_X_SERIAL_STOP_1;
	line.parity = UDI_X_SERIAL_PARITY_NONE;
	line.flow = UDI_X_SERIAL_FLOW_NONE;
	if (!line_from(rd, &line, FALSE)) {
		/* a clock that cannot make 9600: the fastest rate, until the
		 * client sets its own */
		rd->next.fmt = UCR2_WS;
		rd->next.ufcr = UFCR_LEVELS | (5 << UFCR_RFDIV_SHIFT);
		rd->next.ubir = rd->next.ubmr = 0;
		rd->next.rate = rd->clk / 16;
	}
	rd->line = rd->next;
	rd->child = C_BOUND;
	rd->ien = want_ien(rd, FALSE);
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
	b->fifo_size = P_FIFO;
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = rd->clk / 16;
	/* the slowest: divided by 7, and one clock in 65536 */
	b->min_baud = rd->clk / (16UL * 7) / BRM_MAX + 1;
	udi_x_serial_bind_ack(b, UDI_OK);
	/* what the last client left in the receive FIFO is not for this one */
	rd->drop_rx = TRUE;
	rd->pending |= P_LINE | P_FLUSH;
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
	quiesce(rd);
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
	if (ctrl_immediate(rd, cb)) {
		eng_kick(rd);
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

/* The management agent unbinds a driver whose bind failed. So teardown_try
 * gives back what the bind got so far. */
static void
bind_fail(p_rdata_t *rd, udi_status_t st)
{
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
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, P_REGSET, 0,
		    REGS_LEN, pl_list, NELEM(pl_list), pio_attrs(rd), 0, 0);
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
		rd->bind_cb = NULL;
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, st);
		return;
	}
	rd->clk = 0;
	rd->reg_size = 0;
	rd->io_width = 0;
	rd->big_endian = FALSE;
	rd->init_i = 0;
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

/* what the probe found (label 5): fail the bind if no i.MX UART answers */
static void
bind_probe_done(p_rdata_t *rd)
{
	udi_ubit32_t ucr2 = mword(rd, M_P_UCR2), usr2 = mword(rd, M_P_USR2);
	udi_ubit32_t ufcr = mword(rd, M_P_UFCR), ubmr = mword(rd, M_P_UBMR);

	/* the reset is over, nothing is left to send, two registers hold
	 * what was written, and no reserved bit is set */
	if (((ucr2 | usr2) >> USR_RSVD_SHIFT) != 0 || !(ucr2 & UCR2_SRST) ||
	    (usr2 & (USR2_TXFE | USR2_TXDC)) != (USR2_TXFE | USR2_TXDC) ||
	    ufcr != UFCR_PROBE || ubmr != 0x5A5) {
		plog(rd, UDI_LOG_ERROR, 203, ucr2, usr2, ufcr, ubmr, 0, 0);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	plog(rd, UDI_LOG_INFORMATION, 200, P_FIFO, rd->clk, 0, 0, 0, 0);
	/* off until a client binds */
	rd->ucr1 = 0;
	rd->ucr2 = UCR2_IRTS | UCR2_SRST;
	rd->ucr3 = UCR3_DSR | UCR3_DCD | UCR3_RI | UCR3_ADNIMP |
		UCR3_RXDMUXSEL;
	udi_memset(&rd->line, 0, sizeof rd->line);
	rd->ien = 0;
	rd->usr1 = mword(rd, M_P_USR1);
	rd->tx_full = FALSE;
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

static void
free_gcb(udi_cb_t **gcb)
{
	if (*gcb != NULL)
		udi_cb_free(*gcb);
	*gcb = NULL;
}

/*
 * UDI_DMGMT_UNBIND: the child gone, the engine idle and no timer or log
 * record in flight, detach the interrupt (the bridge closes its channel
 * and frees the event cbs), free ours and unbind from the bridge;
 * devmgmt_ack at bus_unbind_ack. After a bind that failed, some of these do
 * not exist.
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
	abort_stop(rd);
	free_gcb(&rd->io_gcb);
	free_gcb(&rd->tick_gcb);
	free_gcb(&rd->brk_gcb);
	free_gcb(&rd->abort_gcb);
	free_gcb(&rd->log_gcb);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->pio != UDI_NULL_PIO_HANDLE)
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
			attrstr(a++, "identifier", "imx-uart");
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
			 * The chip may have lost everything: re-program it
			 * from our copy (L_LINE), then look at it; the
			 * client's first rx_ind carries STATE_LOST.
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
	if (rd->unbind_mgmt != NULL || rd->bind_cb == NULL) {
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
	cb->dsr = cb->rng = cb->dcd = 0;	/* no such inputs */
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
	{ P_CB_GCB, 0, 0, 0, 0, NULL },
	{ P_CB_RX, P_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ P_CB_INTR, P_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ P_CB_INTR_EVENT, P_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ P_CB_DETACH, P_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ P_CB_BIND, P_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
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
