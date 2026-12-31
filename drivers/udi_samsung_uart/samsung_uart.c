/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_samsung_uart/samsung_uart.c -- UDI driver for the UART of the
 * Samsung Exynos 4210, as a udi_x_serial provider
 * (meta/serial/udi_x_serial.h).
 *
 * Parent: the platform bus (meta/platform/udi_x_platform.h): register set
 *         0, interrupt 0, plat_clock_frequency the UART's source clock.
 * Child:  one, through udi_x_serial.
 *
 * PROVENANCE.md lists the sources of the hardware facts. The io engine,
 * receive ring, control-request state machine and bridge/provider
 * skeletons come from drivers/udi_cadence_uart, drivers/udi_pl011 and
 * drivers/udi_uart16550 of this project.
 *
 * Structure: one trans at a time on io_gcb. The preprocessing list masks
 * the UART if an enabled interrupt is pending and hands the event to the
 * region. The service trans drains the receive FIFO, acknowledges what is
 * latched, refills the transmit FIFO and unmasks. The transmit interrupt
 * is unmasked only while data waits. A 20 ms timer runs the same service
 * for lost interrupts, DRAIN, CTS and polled environments.
 *
 * Interrupt status is latched. The controller sets the receive bit when the
 * FIFO reaches its trigger level, or once when characters below that level
 * have waited for a while. That second kind does not come back. So the
 * service empties the FIFO, clears the bit and looks at the FIFO again. If
 * it stops at its limit it leaves the bit, and the interrupt comes again.
 *
 * Each character has its own error bits, which UERSTAT shows while the
 * character is at the head of the FIFO. Reading clears them.
 *
 * Trigger levels are eighths of the FIFO, which has 16, 64 or 256 entries
 * depending on the channel. The driver uses the count and full bits and does
 * not need to know the size.
 *
 * RTS/CTS is the controller's automatic flow control. It holds the
 * transmitter by CTS, and drops RTS when the receive FIFO fills up, which
 * happens when the driver stops reading. There are no other modem lines.
 *
 * Bits 31:25 of the FIFO status register read as zero. If any is set, or
 * the environment reports a failed register access, the device has gone: the
 * driver stops touching the registers, fails requests with
 * UDI_STAT_NOT_RESPONDING and sends UDI_X_SERIAL_RX_GONE.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define SU_META_BUS	1	/* udi_bridge: parent */
#define SU_META_SER	2	/* udi_x_serial: child (we provide) */

#define SU_OPS_BUS	1
#define SU_OPS_SER	2
#define SU_OPS_IRQ	3

#define SU_CB_BIND	1	/* udiprops: the parent's bind cb */
#define SU_CB_GCB	2
#define SU_CB_RX	3
#define SU_CB_INTR	4
#define SU_CB_INTR_EVENT 5
#define SU_CB_DETACH	6

#define SU_REGSET	0
#define SU_FIFO		16	/* entries that every channel's FIFO has */
#define SU_N_RX		4	/* rx cbs we own */
#define SU_N_EVENT	4	/* interrupt event cbs */
#define SU_TXQ		32	/* tx_reqs queued */
#define SU_CTRLQ	8	/* ctrl_reqs queued */
#define SU_ABORTQ	16	/* op_aborts waiting for the 1 ms timer */
#define SU_RING		1024	/* receive buffer */
#define SU_HIGH		(SU_RING * 3 / 4)
#define SU_LOW		(SU_RING / 4)
#define SU_RXMAX	64	/* characters drained per service */
#define SU_TXMAX	64	/* characters offered per service */
#define SU_TICK_MS	20
#define SU_NOROOM	4	/* one may come by chance, with a receive
				   interrupt; more: the transmitter sticks */
#define SU_LINE_WAIT	25	/* ticks SET_LINE waits for the FIFO */
#define SU_NLOG		8	/* log records queued */
#define SU_MEMSIZE	512
#define SU_MIN_CLOCK	307200UL /* above, the bind's 9600 baud is always
				   within 3 % */
#define SU_MAX_CLOCK	0x3FFFFFFFUL	/* keeps line_div in 32 bits */

/* ---- registers --------------------------------------------------------- */

#define R_LCON		0x00	/* line control */
#define R_CON		0x04	/* control */
#define R_FCON		0x08	/* FIFO control */
#define R_MCON		0x0C	/* modem control */
#define R_TRSTAT	0x10	/* transmit and receive status */
#define R_ERSTAT	0x14	/* errors of the next character; read clears */
#define R_FSTAT		0x18	/* FIFO status */
#define R_MSTAT		0x1C	/* modem status; read clears the delta */
#define R_TXH		0x20	/* transmit, one byte */
#define R_RXH		0x24	/* receive, one byte */
#define R_BRDIV		0x28	/* baud rate divisor - 1 */
#define R_FRACVAL	0x2C	/* sixteenths of it */
#define R_INTP		0x30	/* interrupts pending, write 1 to clear */
#define R_INTM		0x38	/* interrupts masked */
#define REGS_LEN	0x3C

#define LCON_BITS(n)	((n) - 5)
#define LCON_2STOP	0x04
#define LCON_ODD	0x20
#define LCON_EVEN	0x28
#define LCON_MARK	0x30
#define LCON_SPACE	0x38

#define CON_RXON	0x0001	/* read by the CPU; 0: receiver disabled */
#define CON_TXON	0x0004	/* written by the CPU; 0: disabled */
#define CON_BREAK	0x0010	/* send one break; clears itself */
#define CON_ERRINT	0x0040	/* errors raise INT_ERR */
#define CON_TIMEOUT	0x0080	/* characters below the trigger level raise
				   INT_RX when no more come for a while */
#define CON_RXLEVEL	0x0100	/* level, not pulse, interrupts */
#define CON_TXLEVEL	0x0200
#define CON_IDLE	0x1000	/* bits 15:12: how long that while is */
#define CON_SETUP	(CON_ERRINT | CON_TIMEOUT | CON_RXLEVEL | \
			 CON_TXLEVEL | CON_IDLE)

#define FCON_ENABLE	0x001
#define FCON_RXRES	0x002	/* clears itself */
#define FCON_TXRES	0x004	/* clears itself */
#define FCON_RXTRIG	0x030	/* INT_RX from half full */
#define FCON_TXTRIG	0x200	/* INT_TX down to a quarter */
#define FCON_SETUP	(FCON_ENABLE | FCON_RXTRIG | FCON_TXTRIG)

#define MCON_RTS	0x01	/* 1: asserted */
#define MCON_AFC	0x10	/* automatic flow control */
#define MCON_LEVEL	0x40	/* it drops RTS at three quarters */

#define TRSTAT_IDLE	0x04	/* FIFO and shifter empty */
#define TRSTAT_TIMEOUT	0x08	/* write 1 to clear */

#define ERSTAT_OVERRUN	0x1
#define ERSTAT_PARITY	0x2
#define ERSTAT_FRAMING	0x4
#define ERSTAT_BREAK	0x8

#define FSTAT_RX	0x000001FFUL	/* count, full */
#define FSTAT_TX	0x01FF0000UL
#define FSTAT_TFUL_SHIFT 24
#define FSTAT_TFUL	0x01000000UL
#define FSTAT_RSVD_SHIFT 25

#define MSTAT_CTS	0x01	/* 1: asserted */
#define MSTAT_DCTS	0x10	/* it changed since the last read */

/* INTP, INTM */
#define INT_RX		0x1
#define INT_ERR		0x2
#define INT_TX		0x4
#define INT_ALL		0xF
#define INT_RSVD_SHIFT	4

#define XON		0x11
#define XOFF		0x13

/* trans memory: 32-bit words in native order, then bytes */
#define M_INTM		0
#define M_CON		4
#define M_CONW		8	/* L_CR: write CON as well */
#define M_LCON		12
#define M_BRDIV		16
#define M_FRACVAL	20
#define M_FCON		24
#define M_MCON		28
#define M_TXN		32
#define M_TXDONE	36
#define M_RXLIM		40	/* characters to read at most */
#define M_RXN		44
#define M_GONE		48
#define M_FSTAT		52
#define M_TRSTAT	56
#define M_MSTAT		60
#define M_P_FSTAT	64
#define M_P_BRDIV	68
#define M_P_FRACVAL	72
#define M_TX		96	/* SU_TXMAX bytes */
#define M_RX		160	/* SU_RXMAX words */

/* a received character: data, ERSTAT bits */
#define RXW_ERR_SHIFT	8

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
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define AND(r, rs)	{ UDI_PIO_AND + (r), B4, (rs) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define OR(r, rs)	{ UDI_PIO_OR + (r), B4, (rs) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* every register is a 32-bit word, except TXH and RXH, which take bytes */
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
 *   1  service: gone check, modem status, drain up to M_RXLIM characters to
 *      M_RX (count M_RXN), acknowledge, write up to M_TXN bytes from M_TX
 *      (count M_TXDONE), status to M_FSTAT and M_TRSTAT, mask M_INTM
 *   2  line: disable, format, divisor, FCON = M_FCON, wait for a FIFO reset
 *      in it, modem control, clear the status, CON, mask M_INTM
 *   3  CON = M_CON if M_CONW, FCON = M_FCON, wait for a FIFO reset in it,
 *      MCON, mask M_INTM
 *   4  probe: mask, disable, reset the FIFOs, read FSTAT, write the divisor
 *      and its fraction and read them back
 */
static udi_pio_trans_t su_list[] = {
	LABEL(1),
	RDM(R1, R_FSTAT, M_FSTAT),
	SHR(R1, FSTAT_RSVD_SHIFT),
	SKIPZ(R1), BR(19),			/* reserved bits: gone */
	RDM(R1, R_MSTAT, M_MSTAT),
	IMM(R4, 0),				/* characters */
	LDM(R5, M_RXLIM),
	IMM(R0, M_RX),				/* word pointer */
	LABEL(10),
	SKIPNZ(R5), BR(13),			/* limit: INT_RX stays latched */
	IN(R1, R_FSTAT), ANDI(R1, FSTAT_RX),
	SKIPNZ(R1), BR(11),
	IN(R2, R_ERSTAT), ANDI(R2, 0xF),	/* before the character */
	SHL(R2, RXW_ERR_SHIFT),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R3, B1, R_RXH },
	ANDI(R3, 0xFF),
	OR(R3, R2),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B4, R3 },
	ADDI(R0, 4),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(10),
	LABEL(11),				/* empty */
	WRI(R_TRSTAT, TRSTAT_TIMEOUT),
	WRI(R_INTP, INT_RX | INT_ERR),
	IN(R1, R_FSTAT), ANDI(R1, FSTAT_RX),
	SKIPZ(R1), BR(10),			/* came before the clear */
	LABEL(13),
	STM(R4, M_RXN),
	IMM(R4, 0),
	LDM(R5, M_TXN),
	IMM(R0, M_TX),
	LABEL(14),
	SKIPNZ(R5), BR(15),
	IN(R1, R_FSTAT), SHR(R1, FSTAT_TFUL_SHIFT), ANDI(R1, 1),
	SKIPZ(R1), BR(15),
	IMM(R3, 0),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R3, B1, R_TXH },
	ADDI(R0, 1),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(14),
	LABEL(15),
	STM(R4, M_TXDONE),
	/* after the writes: set again at once if still below the level */
	WRI(R_INTP, INT_TX),
	RDM(R1, R_FSTAT, M_FSTAT),
	RDM(R1, R_TRSTAT, M_TRSTAT),
	WRM(R_INTM, M_INTM),
	ENDI(0),
	LABEL(19),
	IMM(R2, 1), STM(R2, M_GONE),
	ENDI(0),

	LABEL(2),
	WRI(R_INTM, INT_ALL),
	WRI(R_CON, CON_SETUP),
	WRM(R_LCON, M_LCON),
	WRM(R_BRDIV, M_BRDIV),
	WRM(R_FRACVAL, M_FRACVAL),
	WRM(R_FCON, M_FCON),
	IMM(R5, 256),
	LABEL(20),
	IN(R1, R_FCON), ANDI(R1, FCON_RXRES | FCON_TXRES),
	SKIPNZ(R1), BR(21),
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(20),
	LABEL(21),
	WRM(R_MCON, M_MCON),
	LDM(R1, M_FCON), ANDI(R1, FCON_RXRES),
	SKIPZ(R1), IN(R1, R_ERSTAT),		/* of what is gone now */
	WRI(R_TRSTAT, TRSTAT_TIMEOUT),
	WRI(R_INTP, INT_ALL),
	WRM(R_CON, M_CON),
	WRM(R_INTM, M_INTM),
	ENDI(0),

	LABEL(3),
	LDM(R1, M_CONW),
	SKIPNZ(R1), BR(32),
	WRM(R_CON, M_CON),
	LABEL(32),
	WRM(R_FCON, M_FCON),
	IMM(R5, 256),
	LABEL(30),
	IN(R1, R_FCON), ANDI(R1, FCON_RXRES | FCON_TXRES),
	SKIPNZ(R1), BR(31),
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(30),
	LABEL(31),
	WRM(R_MCON, M_MCON),
	WRM(R_INTM, M_INTM),
	ENDI(0),

	LABEL(4),
	WRI(R_INTM, INT_ALL),
	WRI(R_CON, 0),
	WRI(R_FCON, FCON_SETUP | FCON_RXRES | FCON_TXRES),
	RDM(R1, R_FSTAT, M_P_FSTAT),
	WRI(R_BRDIV, 0x5A5), RDM(R1, R_BRDIV, M_P_BRDIV),
	WRI(R_FRACVAL, 0xA), RDM(R1, R_FRACVAL, M_P_FRACVAL),
	WRI(R_INTP, INT_ALL),
	ENDI(0)
};

#define L_SERVICE	1
#define L_LINE		2
#define L_CR		3
#define L_PROBE		4

/*
 * Interrupt preprocessing. INTP shows enabled sources only. Anything there:
 * mask and hand it to the region. Nothing, or reserved bits set (gone: the
 * region finds out from FSTAT): not ours.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_INTP),
	SKIPNZ(R0), BR(9),
	MOV(R1, R0), SHR(R1, INT_RSVD_SHIFT),
	SKIPZ(R1), BR(9),
	IMM(R2, INT_ALL), OUT(R2, R_INTM),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------- */

struct su_rdata;

typedef struct {
	struct su_rdata	*rd;
	udi_ubit32_t	child_ID;
} su_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };
enum { E_IDLE, E_PROBE, E_RUN };	/* what the trans on io_gcb is */
/* ctrl request in progress */
enum { K_NONE, K_WRITE, K_LINE_DRAIN, K_DRAIN, K_BREAK_DRAIN, K_BREAK_ON,
       K_BREAK_WAIT, K_BREAK_OFF, K_DONE };

/* rd->prio: our own XON or XOFF, and the client's SEND_XCHAR. One must not
 * replace the other: the far end would wait for a lost XON forever. */
enum { P_FLOW, P_CLIENT, N_PRIO };
#define PRIO		0x100	/* an entry holds a byte, perhaps 0 */

typedef struct {
	udi_ubit8_t	severity;
	udi_ubit16_t	msg;
	udi_ubit32_t	a[6];
} su_log_t;

typedef struct su_rdata {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*active_cb;
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio, isr;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tick_gcb, *brk_gcb, *log_gcb;
	udi_cb_t	*abort_gcb;	/* deferred op_abort timer */
	udi_cb_t	*abort_orig[SU_ABORTQ]; /* cbs udi_channel_op_abort
					   named, not yet acted on */
	int		n_abort;
	udi_boolean_t	abort_timing;
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	int		init_i;
	udi_boolean_t	bound;

	/* platform attributes */
	udi_ubit32_t	clk;		/* source clock, Hz */
	udi_ubit32_t	reg_size;	/* reg[0]'s size, 0 if not given */
	udi_ubit32_t	io_width;	/* plat_reg_io_width, 0 if not given */
	udi_boolean_t	big_endian;
	udi_ubit8_t	attr[64];	/* udi_instance_attr_get buffer */

	/* hardware */
	udi_ubit32_t	con;		/* CON without a break */
	udi_boolean_t	con_due;	/* the next L_CR writes CON */
	udi_ubit32_t	rst;		/* FIFO resets for the next L_CR */
	udi_ubit32_t	lcon, mcon, ier;
	udi_ubit32_t	div, rate;	/* source clocks per bit, and the rate
					   that gives */
	udi_ubit8_t	flow;		/* UDI_X_SERIAL_FLOW_* bits */
	udi_ubit8_t	xon_c, xoff_c;	/* flow characters */
	unsigned	r_high, r_low;	/* ring levels for XOFF/XON, RTS */
	udi_ubit8_t	cts_delta;	/* CTS changed since the last rx_ind */
	udi_ubit32_t	fstat, mstat;	/* last seen */
	udi_boolean_t	tx_idle;	/* last seen: nothing left to send */
	udi_boolean_t	tx_wait;	/* a batch went out: wait for the TX
					   interrupt or the tick */
	udi_ubit8_t	tx_noroom;	/* batches in a row without room. At
					   SU_NOROOM the TX interrupt waits
					   for the tick */
	udi_boolean_t	gone;

	/* the io engine */
	int		eng;
	int		pending;	/* W_*: writes to run before service */
	udi_boolean_t	svc_due;
	udi_boolean_t	tick_on;
	udi_ubit32_t	ticks;
	udi_ubit32_t	drain_t0;	/* ticks when a DRAIN/BREAK began */
	udi_ubit32_t	line_t0;	/* tick a K_LINE_DRAIN began */

	/* transmit */
	udi_x_serial_data_cb_t *txq[SU_TXQ];
	int		tx_head, tx_len;
	unsigned	tx_off;		/* bytes of txq[tx_head] sent */
	udi_ubit16_t	prio[N_PRIO];	/* PRIO + a byte to send first, or 0 */
	udi_boolean_t	peer_xoff;	/* the far end said XOFF */
	udi_ubit16_t	b_prio[N_PRIO];	/* the batch in mem: from prio, */
	unsigned	b_q;		/* and bytes of txq */
	udi_boolean_t	breaking;

	/* receive */
	udi_ubit8_t	ring[SU_RING];
	udi_ubit8_t	ringf[SU_RING];
	unsigned	r_head, r_len;
	udi_boolean_t	pend_oe, pend_sw, pend_modem, pend_gone, pend_lost;
	udi_boolean_t	throttled;	/* reading stopped / XOFF sent */
	udi_boolean_t	drop_rx;	/* flushed: not what the service under
					   way reads */
	udi_x_serial_data_cb_t *rx_free[SU_N_RX];
	int		n_rx, n_rx_free;

	/* control */
	udi_x_serial_ctrl_cb_t *ctrlq[SU_CTRLQ];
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
	su_log_t	logq[SU_NLOG];
	int		log_head, log_len;
	udi_boolean_t	log_busy;

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		enum_pos;
	int		n_event;
	udi_boolean_t	detaching;
} su_rdata_t;

/* rd->pending bits, run in this order (W_LINE does what W_CR does) */
#define W_LINE		0x01
#define W_CR		0x02

static void eng_kick(su_rdata_t *rd);
static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void ctrl_next(su_rdata_t *rd);
static void child_unbind_try(su_rdata_t *rd);
static void teardown_try(su_rdata_t *rd);
static void rx_flush(su_rdata_t *rd);

/* the word at off of the trans memory */
static udi_ubit32_t
mword(su_rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
mset(su_rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- logging (message catalog, udiprops 200..) ----------------------- */

static void log_next(su_rdata_t *rd);

static void
log_done(udi_cb_t *gcb, udi_status_t st)
{
	su_rdata_t *rd = gcb->context;

	(void)st;
	rd->log_busy = FALSE;
	log_next(rd);
	if (rd->unbind_mgmt != NULL)
		teardown_try(rd);
}

static void
log_next(su_rdata_t *rd)
{
	su_log_t *l;

	if (rd->log_busy || rd->log_len == 0 || rd->log_gcb == NULL)
		return;
	l = &rd->logq[rd->log_head];
	rd->log_head = (rd->log_head + 1) % SU_NLOG;
	rd->log_len--;
	rd->log_busy = TRUE;
	udi_log_write(log_done, rd->log_gcb, UDI_TREVENT_LOG, l->severity,
		      0, UDI_OK, l->msg, l->a[0], l->a[1], l->a[2], l->a[3],
		      l->a[4], l->a[5]);
}

static void
plog(su_rdata_t *rd, udi_ubit8_t sev, udi_ubit16_t msg, udi_ubit32_t a0,
     udi_ubit32_t a1, udi_ubit32_t a2, udi_ubit32_t a3, udi_ubit32_t a4,
     udi_ubit32_t a5)
{
	su_log_t *l;

	if (rd->log_len == SU_NLOG)
		return;		/* a burst: drop the newest */
	l = &rd->logq[(rd->log_head + rd->log_len) % SU_NLOG];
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
 * The rate is clk / d with d = 16 x (BRDIV + 1) + FRACVAL. FRACVAL has no
 * effect while BRDIV is 0. Returns the rate of the nearest d, or 0 if that is
 * more than 3 % off.
 */
static udi_ubit32_t
line_div(udi_ubit32_t clk, udi_ubit32_t baud, udi_ubit32_t *div)
{
	udi_ubit32_t d, got;

	if (baud == 0 || baud > clk / 12)
		return 0;
	d = clk / baud;
	if (clk % baud >= baud - baud / 2)
		d++;
	if (d < 32)
		d = d < 24 ? 16 : 32;
	if (d > 16 * 65536UL + 15)
		return 0;
	got = d * baud;
	if ((got > clk ? got - clk : clk - got) > clk / 33)
		return 0;
	*div = d;
	return (clk + d / 2) / d;
}

/* ---- the io engine ----------------------------------------------------------- */

static void svc_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
run(su_rdata_t *rd, udi_index_t label)
{
	rd->eng = E_RUN;
	udi_pio_trans(label == L_SERVICE ? svc_trans_done : trans_done,
		      rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

/*
 * May priority characters go now? They pass a stopped queue, but not a break
 * or a change of the line.
 */
static udi_boolean_t
prio_allowed(su_rdata_t *rd)
{
	return !(rd->gone || rd->breaking || rd->k == K_BREAK_ON ||
		 rd->k == K_BREAK_WAIT || rd->k == K_BREAK_OFF ||
		 rd->k == K_LINE_DRAIN);
}

static udi_boolean_t
prio_waits(su_rdata_t *rd)
{
	return rd->prio[P_FLOW] != 0 || rd->prio[P_CLIENT] != 0;
}

/*
 * May the transmitter take queued client data now? With RTS/CTS the
 * controller itself waits for CTS.
 */
static udi_boolean_t
tx_allowed(su_rdata_t *rd)
{
	return prio_allowed(rd) &&
		!((rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) && rd->peer_xoff);
}

/* The client's buffer space is used up: leave characters in the FIFO, which
 * drops RTS. */
static udi_boolean_t
rx_stopped(su_rdata_t *rd)
{
	return (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS) && rd->throttled;
}

/* the interrupts for now: transmit only with work for it */
static udi_ubit32_t
want_ier(su_rdata_t *rd, udi_boolean_t tx)
{
	udi_ubit32_t ier;

	if (rd->child != C_BOUND || rd->gone)
		return 0;
	ier = 0;
	if (!rx_stopped(rd))
		ier |= INT_RX | INT_ERR;
	if (tx && rd->tx_noroom < SU_NOROOM)
		ier |= INT_TX;
	return ier;
}

/* INTM for the interrupts in ier */
static udi_ubit32_t
intm(udi_ubit32_t ier)
{
	return INT_ALL & ~ier;
}

/* put the next transmit batch and what else the service needs in mem */
static void
build_batch(su_rdata_t *rd)
{
	udi_ubit8_t *m = rd->mem;
	unsigned n = 0, off;
	int i, q;

	rd->b_q = 0;
	for (i = 0; i < N_PRIO; i++) {
		rd->b_prio[i] = 0;
		if (rd->child == C_BOUND && rd->prio[i] != 0 &&
		    prio_allowed(rd)) {
			m[M_TX + n++] = (udi_ubit8_t)rd->prio[i];
			rd->b_prio[i] = rd->prio[i];
			rd->prio[i] = 0;
		}
	}
	if (rd->child == C_BOUND && tx_allowed(rd)) {
		off = rd->tx_off;
		for (i = 0; i < rd->tx_len && n < SU_TXMAX; i++) {
			udi_x_serial_data_cb_t *cb =
				rd->txq[(rd->tx_head + i) % SU_TXQ];

			while (off < cb->count && n < SU_TXMAX) {
				m[M_TX + n++] = cb->data[off++];
				rd->b_q++;
			}
			off = 0;
		}
	}
	mset(rd, M_TXN, n);
	mset(rd, M_GONE, 0);
	rd->drop_rx = FALSE;
	q = n > 0 || (rd->child == C_BOUND && rd->tx_len > 0 &&
		      tx_allowed(rd));
	rd->ier = want_ier(rd, (udi_boolean_t)q);
	mset(rd, M_INTM, intm(rd->ier));
	/* what a disabled receiver still holds is nobody's */
	mset(rd, M_RXLIM, (rd->con & CON_RXON) && !rx_stopped(rd) ?
	     SU_RXMAX : 0);
}

/*
 * Every ctrl/tx ack goes through these: a deferred op_abort (abort_orig,
 * see su_ser_channel_event_ind) must not act on the cb once it is back
 * with the client, which may already have reused it for a new request.
 */
static void
abort_forget(su_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < rd->n_abort; i++)
		if (rd->abort_orig[i] == gcb) {
			rd->abort_orig[i] = rd->abort_orig[--rd->n_abort];
			return;
		}
}

static void
ser_ctrl_ack(su_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	udi_x_serial_ctrl_ack(cb, st);
}

static void
ser_tx_ack(su_rdata_t *rd, udi_x_serial_data_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	udi_x_serial_tx_ack(cb, st);
}

/* zero-length requests at the head are done */
static void
tx_reap(su_rdata_t *rd)
{
	while (rd->tx_len > 0 && rd->txq[rd->tx_head]->count == 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];

		rd->tx_head = (rd->tx_head + 1) % SU_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, UDI_OK);
	}
}

/* the service wrote n bytes of the batch build_batch made */
static void
tx_sent(su_rdata_t *rd, unsigned n)
{
	int i;

	for (i = 0; i < N_PRIO; i++) {
		if (rd->b_prio[i] == 0)
			continue;
		if (n > 0)
			n--;
		else if (rd->prio[i] == 0)	/* else a newer one goes */
			rd->prio[i] = rd->b_prio[i];
		rd->b_prio[i] = 0;
	}
	if (n > rd->b_q)
		n = rd->b_q;	/* the queue was flushed meanwhile */
	rd->b_q = 0;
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
		rd->tx_head = (rd->tx_head + 1) % SU_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, UDI_OK);
	}
	tx_reap(rd);
}

/* every queued tx_req answered `st' (count: bytes sent) */
static void
tx_abort_all(su_rdata_t *rd, udi_status_t st)
{
	rd->b_q = 0;
	while (rd->tx_len > 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];

		cb->count = (udi_ubit8_t)rd->tx_off;
		rd->tx_off = 0;
		rd->tx_head = (rd->tx_head + 1) % SU_TXQ;
		rd->tx_len--;
		ser_tx_ack(rd, cb, st);
	}
}

/* ---- receive ---------------------------------------------------------------- */

static void
ring_put(su_rdata_t *rd, udi_ubit8_t c, udi_ubit8_t f)
{
	unsigned i;

	if (rd->r_len == SU_RING) {
		rd->pend_sw = TRUE;
		rd->st_sw++;
		return;
	}
	i = (rd->r_head + rd->r_len) % SU_RING;
	if (rd->pend_sw) {
		f |= UDI_X_SERIAL_RX_SW_OVERRUN;
		rd->pend_sw = FALSE;
	}
	rd->ring[i] = c;
	rd->ringf[i] = f;
	rd->r_len++;
	rd->st_rx++;
}

/* flow control from the ring's level */
static void
throttle_check(su_rdata_t *rd)
{
	if (!rd->throttled && rd->r_len >= rd->r_high) {
		rd->throttled = TRUE;
		if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
			rd->prio[P_FLOW] = PRIO | rd->xoff_c;
	} else if (rd->throttled && rd->r_len <= rd->r_low) {
		if (rx_stopped(rd))
			rd->svc_due = TRUE;	/* read on */
		rd->throttled = FALSE;
		if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
			rd->prio[P_FLOW] = PRIO | rd->xon_c;
	}
}

/* the modem byte of udi_x_serial: CTS and RTS are all there is */
static udi_ubit8_t
modem_now(su_rdata_t *rd)
{
	udi_ubit8_t m = 0;

	if (rd->mstat & MSTAT_CTS)
		m |= UDI_X_SERIAL_CTS;
	if ((rd->mcon & MCON_RTS) && !rx_stopped(rd))
		m |= UDI_X_SERIAL_RTS;
	return m;
}

/* hand buffered bytes (and pending flags) to the client */
static void
rx_flush(su_rdata_t *rd)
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
			rd->r_head = (rd->r_head + 1) % SU_RING;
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
		cb->modem_delta = rd->cts_delta;
		rd->cts_delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* no env clock yet */
		udi_x_serial_rx_ind(cb);
	}
	if (!rd->gone)
		throttle_check(rd);
}

/* the device went away: no register access from now on */
static void
gone_now(su_rdata_t *rd)
{
	if (rd->gone)
		return;
	rd->gone = TRUE;
	rd->pending = 0;
	plog(rd, UDI_LOG_ERROR, 206, 0, 0, 0, 0, 0, 0);
	if (rd->child != C_BOUND)
		return;
	tx_abort_all(rd, UDI_STAT_NOT_RESPONDING);
	rd->pend_gone = TRUE;
	rx_flush(rd);
}

/* a break or a character error, for one received character */
static udi_ubit8_t
count_error(su_rdata_t *rd, udi_ubit32_t err)
{
	if (err & ERSTAT_BREAK) {
		rd->st_brk++;
		return UDI_X_SERIAL_RX_BREAK;
	}
	if (err & ERSTAT_FRAMING) {
		rd->st_fe++;
		return UDI_X_SERIAL_RX_FRAMING;
	}
	if (err & ERSTAT_PARITY) {
		rd->st_pe++;
		return UDI_X_SERIAL_RX_PARITY;
	}
	return 0;
}

/* the service trans finished: account for what it found */
static void
service_done(su_rdata_t *rd)
{
	unsigned n = mword(rd, M_RXN), i;
	udi_ubit32_t mstat;
	udi_boolean_t oe = FALSE;

	if (mword(rd, M_GONE) != 0) {
		rd->b_q = 0;
		gone_now(rd);
		return;
	}
	for (i = 0; i < n && i < SU_RXMAX; i++) {
		udi_ubit32_t w = mword(rd, M_RX + 4 * i);
		udi_ubit8_t c = (udi_ubit8_t)(w & 0xFF), f;

		w >>= RXW_ERR_SHIFT;
		oe |= (w & ERSTAT_OVERRUN) != 0;
		f = count_error(rd, w);
		if (rd->child != C_BOUND)
			continue;	/* nobody to give it to */
		if (f == 0 && (rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon_c || c == rd->xoff_c)) {
			rd->peer_xoff = c == rd->xoff_c;
			continue;
		}
		if (rd->drop_rx)
			continue;
		if (rd->pend_oe) {
			f |= UDI_X_SERIAL_RX_OVERRUN;
			rd->pend_oe = FALSE;
		}
		ring_put(rd, c, f);
	}
	/* Characters are lost while the FIFO is full, so behind all those
	 * just read: flag the next one. */
	if (oe) {
		rd->pend_oe = TRUE;
		rd->st_oe++;
	}
	rd->fstat = mword(rd, M_FSTAT);
	rd->tx_idle = (rd->fstat & FSTAT_TX) == 0 &&
		(mword(rd, M_TRSTAT) & TRSTAT_IDLE) != 0 &&
		mword(rd, M_TXDONE) == 0;
	if (mword(rd, M_TXDONE) != 0) {
		rd->tx_wait = TRUE;
		rd->tx_noroom = 0;
	} else if (mword(rd, M_TXN) != 0 && rd->tx_noroom < SU_NOROOM)
		rd->tx_noroom++;
	tx_sent(rd, mword(rd, M_TXDONE));
	mstat = mword(rd, M_MSTAT);
	/* the delta bit catches a pulse shorter than the service period */
	if (((mstat ^ rd->mstat) & MSTAT_CTS) || (mstat & MSTAT_DCTS)) {
		rd->st_cts++;
		if (rd->child == C_BOUND) {
			rd->pend_modem = TRUE;
			rd->cts_delta = UDI_X_SERIAL_CTS;
		}
	}
	rd->mstat = mstat;
	rx_flush(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	su_rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->svc_due = TRUE;
	rd->tx_wait = FALSE;
	rd->tx_noroom = 0;
	eng_kick(rd);
	if (rd->k == K_LINE_DRAIN || rd->k == K_DRAIN ||
	    rd->k == K_BREAK_DRAIN)
		ctrl_next(rd);
}

/* the interrupts for after a write: a service that is due unmasks later */
static udi_ubit32_t
intm_now(su_rdata_t *rd)
{
	return intm(rd->svc_due ? 0 : rd->ier);
}

/* mem for L_LINE from rd. It ends a break. */
static void
line_mem(su_rdata_t *rd)
{
	mset(rd, M_FCON, FCON_SETUP | rd->rst);
	rd->rst = 0;
	rd->con_due = FALSE;
	mset(rd, M_LCON, rd->lcon);
	mset(rd, M_BRDIV, rd->div / 16 - 1);
	mset(rd, M_FRACVAL, rd->div % 16);
	mset(rd, M_CON, rd->con);
	mset(rd, M_MCON, rd->mcon);
	mset(rd, M_INTM, intm_now(rd));
}

/*
 * mem for L_CR from rd. CON only if asked for: while CON_BREAK is on, a
 * second write would send another break.
 */
static void
cr_mem(su_rdata_t *rd)
{
	mset(rd, M_CONW, rd->con_due);
	mset(rd, M_CON, rd->con | (rd->breaking ? CON_BREAK : 0));
	rd->con_due = FALSE;
	mset(rd, M_FCON, FCON_SETUP | rd->rst);
	rd->rst = 0;
	mset(rd, M_MCON, rd->mcon);
	mset(rd, M_INTM, intm_now(rd));
}

static void
eng_kick(su_rdata_t *rd)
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
		if (rd->pending & W_LINE) {
			rd->pending &= ~(W_LINE | W_CR);
			line_mem(rd);
			run(rd, L_LINE);
		} else {
			rd->pending &= ~W_CR;
			cr_mem(rd);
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
	    !rd->tx_wait && !(rd->fstat & FSTAT_TFUL) &&
	    ((prio_waits(rd) && prio_allowed(rd)) ||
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
ctrl_ack(su_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	rd->cur_st = UDI_OK;
	ser_ctrl_ack(rd, cb, st);
}

static void
brk_timer_stop(su_rdata_t *rd)
{
	if (rd->brk_timer_on) {
		rd->brk_timer_on = FALSE;
		udi_timer_cancel(rd->brk_gcb);
	}
}

static void
brk_timer(udi_cb_t *gcb)
{
	su_rdata_t *rd = gcb->context;

	rd->brk_timer_on = FALSE;
	rd->k = K_BREAK_OFF;	/* the timer runs in K_BREAK_WAIT only */
	eng_kick(rd);
}

/* SET_LINE's line from cb into rd, if the hardware can do it */
static udi_status_t
line_from(su_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	udi_ubit32_t div = 0, lcon, rate, diff;
	unsigned hi, lo;

	if (cb->flow & ~(UDI_X_SERIAL_FLOW_RTS_CTS |
			 UDI_X_SERIAL_FLOW_XON_XOFF))
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data_bits < 5 || cb->data_bits > 8 ||
	    cb->parity > UDI_X_SERIAL_PARITY_SPACE ||
	    (cb->stop_bits != UDI_X_SERIAL_STOP_1 &&
	     cb->stop_bits != UDI_X_SERIAL_STOP_2))
		return UDI_STAT_INVALID_STATE;
	hi = cb->xoff_limit != 0 ? cb->xoff_limit : SU_HIGH;
	lo = cb->xon_limit != 0 ? cb->xon_limit : SU_LOW;
	if (hi > SU_RING)
		return UDI_STAT_INVALID_STATE;
	if (cb->xon_limit == 0 && lo >= hi)
		lo = hi / 2;
	if (lo >= hi)
		return UDI_STAT_INVALID_STATE;
	/* one more service may come in after the level is reached */
	if (hi > SU_RING - SU_RXMAX)
		hi = SU_RING - SU_RXMAX;
	if (lo >= hi)
		lo = hi - 1;
	rate = line_div(rd->clk, cb->baud, &div);
	if (rate == 0) {
		plog(rd, UDI_LOG_WARNING, 205, cb->baud, rd->clk, 0, 0, 0, 0);
		return UDI_STAT_INVALID_STATE;
	}
	diff = rate > cb->baud ? rate - cb->baud : cb->baud - rate;
	if (diff > cb->baud / 50)
		plog(rd, UDI_LOG_WARNING, 204, cb->baud, rate, div / 16 - 1,
		     div % 16, 0, 0);
	lcon = LCON_BITS((udi_ubit32_t)cb->data_bits);
	if (cb->stop_bits == UDI_X_SERIAL_STOP_2)
		lcon |= LCON_2STOP;
	switch (cb->parity) {
	case UDI_X_SERIAL_PARITY_ODD:	lcon |= LCON_ODD; break;
	case UDI_X_SERIAL_PARITY_EVEN:	lcon |= LCON_EVEN; break;
	case UDI_X_SERIAL_PARITY_MARK:	lcon |= LCON_MARK; break;
	case UDI_X_SERIAL_PARITY_SPACE:	lcon |= LCON_SPACE; break;
	default:			break;
	}
	rd->div = div;
	rd->rate = rate;
	rd->lcon = lcon;
	if (cb->flow != rd->flow) {
		/* leaving a flow mode releases its holds */
		rd->peer_xoff = FALSE;
		if (rd->throttled && (rd->flow & UDI_X_SERIAL_FLOW_XON_IN))
			rd->prio[P_FLOW] = PRIO | rd->xon_c;
		rd->throttled = FALSE;
		rd->flow = cb->flow;
		rd->mcon |= MCON_RTS;
	}
	if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS)
		rd->mcon |= MCON_AFC | MCON_LEVEL;
	else
		rd->mcon &= ~(udi_ubit32_t)(MCON_AFC | MCON_LEVEL);
	rd->xon_c = cb->xon_char != 0 ? cb->xon_char : XON;
	rd->xoff_c = cb->xoff_char != 0 ? cb->xoff_char : XOFF;
	rd->r_high = hi;
	rd->r_low = lo;
	return UDI_OK;
}

/* FLUSH: arg UDI_X_SERIAL_FLUSH_* */
static void
do_flush(su_rdata_t *rd, udi_ubit32_t arg)
{
	if (arg & UDI_X_SERIAL_FLUSH_RX) {
		rd->r_head = rd->r_len = 0;
		rd->pend_oe = rd->pend_sw = FALSE;
		rd->drop_rx = TRUE;
		rd->rst |= FCON_RXRES;
		rd->pending |= W_CR;
		throttle_check(rd);
	}
	if (arg & UDI_X_SERIAL_FLUSH_TX) {
		tx_abort_all(rd, UDI_STAT_ABORTED);
		rd->rst |= FCON_TXRES;
		rd->pending |= W_CR;
		rd->svc_due = TRUE;	/* to see it empty */
		/* a DRAIN, or a BREAK still waiting for the drain, is
		 * flushed with the data it waited for */
		if (rd->cur != NULL &&
		    (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN)) {
			rd->cur->modem = modem_now(rd);
			ctrl_ack(rd, UDI_STAT_ABORTED);
		}
	}
}

/*
 * The immediate requests are answered at once and never queue behind a
 * DRAIN or BREAK. TRUE if cb was one of them, and is answered.
 */
static udi_boolean_t
ctrl_immediate(su_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_FLUSH:
		do_flush(rd, cb->arg);
		break;
	case UDI_X_SERIAL_CTRL_SET_MODEM:
		/* no DTR here; with flow control RTS is the controller's */
		if ((cb->modem_mask & UDI_X_SERIAL_RTS) &&
		    !(rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS)) {
			if (cb->modem & UDI_X_SERIAL_RTS)
				rd->mcon |= MCON_RTS;
			else
				rd->mcon &= ~(udi_ubit32_t)MCON_RTS;
		}
		rd->pending |= W_CR;
		break;
	case UDI_X_SERIAL_CTRL_GET_MODEM:
		break;
	case UDI_X_SERIAL_CTRL_SEND_XCHAR:
		rd->prio[P_CLIENT] = (udi_ubit16_t)(PRIO | (cb->arg & 0xFF));
		rd->svc_due = TRUE;
		break;
	default:
		return FALSE;
	}
	cb->modem = modem_now(rd);
	ser_ctrl_ack(rd, cb, UDI_OK);
	return TRUE;
}

/*
 * Start the next queued request, or move the current one along.  Called
 * with the engine idle when cur needs the engine (K_WRITE, K_BREAK_ON,
 * K_BREAK_OFF), after each trans and service, and from the tick.
 */
static void
ctrl_next(su_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_status_t st;
	udi_time_t t;

	for (;;) {
		if (rd->suspended)
			return;	/* held: RESUME carries on */
		if (rd->cur == NULL) {
			if (rd->c_len == 0)
				return;
			rd->cur = rd->ctrlq[rd->c_head];
			rd->c_head = (rd->c_head + 1) % SU_CTRLQ;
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
			 * going out; the FIFO empties first.  A service
			 * under way may be filling it. */
			if ((rd->eng != E_IDLE || !rd->tx_idle) &&
			    rd->ticks - rd->line_t0 < SU_LINE_WAIT)
				return;
			rd->k = K_WRITE;
			/* FALLTHROUGH */
		case K_WRITE:
			if (rd->eng != E_IDLE)
				return;
			rd->k = K_DONE;		/* SET_LINE */
			/* characters may wait in the FIFO, held by RTS, and
			 * L_LINE clears their interrupt */
			rd->svc_due = TRUE;
			line_mem(rd);
			run(rd, L_LINE);
			return;
		case K_DONE:
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE)
				cb->baud = rd->rate;
			cb->modem = modem_now(rd);
			ctrl_ack(rd, rd->cur_st);
			continue;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (rd->tx_len > 0 || prio_waits(rd) ||
			    rd->b_prio[P_FLOW] != 0 ||
			    rd->b_prio[P_CLIENT] != 0 ||
			    rd->b_q > 0 || !rd->tx_idle) {
				/* bounded, so nothing waits forever on the
				   far end's flow control */
				udi_ubit32_t lim = rd->k == K_DRAIN ? cb->arg :
					UDI_X_SERIAL_BREAK_DRAIN_MS;

				if (lim != 0 && (rd->ticks - rd->drain_t0) *
				    SU_TICK_MS >= lim) {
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
			rd->con_due = TRUE;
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
			rd->con_due = TRUE;
			cr_mem(rd);
			rd->k = K_DONE;
			run(rd, L_CR);
			return;
		}
		/* K_NONE: a new request */
		switch (cb->op) {
		case UDI_X_SERIAL_CTRL_SET_LINE:
			st = line_from(rd, cb);
			if (st != UDI_OK) {
				ctrl_ack(rd, st);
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
 * request is taken out and answered ABORTED.  A SET_LINE already writing
 * the chip finishes, and so does a tx_req already partly handed to the
 * hardware.
 */
static void
op_abort(su_rdata_t *rd, udi_cb_t *orig)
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
			brk_timer_stop(rd);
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
			rd->ctrlq[(rd->c_head + i) % SU_CTRLQ];

		if (UDI_GCB(c) != orig)
			continue;
		for (j = i; j + 1 < rd->c_len; j++)
			rd->ctrlq[(rd->c_head + j) % SU_CTRLQ] =
				rd->ctrlq[(rd->c_head + j + 1) % SU_CTRLQ];
		rd->c_len--;
		c->modem = modem_now(rd);
		ser_ctrl_ack(rd, c, UDI_STAT_ABORTED);
		return;
	}
	for (i = 0, before = 0; i < rd->tx_len; i++) {
		udi_x_serial_data_cb_t *d = rd->txq[(rd->tx_head + i) % SU_TXQ];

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
			rd->txq[(rd->tx_head + j) % SU_TXQ] =
				rd->txq[(rd->tx_head + j + 1) % SU_TXQ];
		rd->tx_len--;
		d->count = 0;
		ser_tx_ack(rd, d, UDI_STAT_ABORTED);
		return;
	}
}

/* ---- trans completion ------------------------------------------------------------ */

static void bind_probe_done(su_rdata_t *rd);

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	su_rdata_t *rd = gcb->context;
	int was = rd->eng;

	(void)buf; (void)result;
	rd->eng = E_IDLE;
	if (was == E_PROBE) {
		if (st != UDI_OK)
			mset(rd, M_P_FSTAT, ~(udi_ubit32_t)0);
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
	su_rdata_t *rd = gcb->context;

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
su_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);		/* masked until the service */
	rd->svc_due = TRUE;
	rd->tx_wait = FALSE;
	eng_kick(rd);
}

static void
su_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------------------ */

/* the deferred op_abort is dropped (the client's cbs go away) */
static void
abort_stop(su_rdata_t *rd)
{
	if (rd->abort_timing) {
		rd->abort_timing = FALSE;
		udi_timer_cancel(rd->abort_gcb);
	}
	rd->n_abort = 0;
}

/*
 * No client: RTS down, receiver and interrupts off. The transmitter stays
 * on so that what is in its FIFO still leaves.
 */
static void
quiet(su_rdata_t *rd)
{
	rd->con = CON_SETUP | CON_TXON;
	rd->con_due = TRUE;
	rd->rst = FCON_RXRES;
	rd->mcon = 0;
	rd->ier = 0;
	rd->svc_due = FALSE;
	if (!rd->gone)
		rd->pending |= W_CR;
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
child_closed(su_rdata_t *rd)
{
	if (rd->child == C_NONE)
		return;
	abort_stop(rd);	/* its cbs are freed below */
	while (rd->tx_len > 0) {
		udi_cb_free(UDI_GCB(rd->txq[rd->tx_head]));
		rd->tx_head = (rd->tx_head + 1) % SU_TXQ;
		rd->tx_len--;
	}
	rd->tx_off = 0;
	rd->b_q = 0;
	while (rd->c_len > 0) {
		udi_cb_free(UDI_GCB(rd->ctrlq[rd->c_head]));
		rd->c_head = (rd->c_head + 1) % SU_CTRLQ;
		rd->c_len--;
	}
	if (rd->cur != NULL) {
		udi_cb_free(UDI_GCB(rd->cur));
		rd->cur = NULL;
	}
	rd->k = K_NONE;
	brk_timer_stop(rd);	/* the next client's break needs it */
	if (rd->breaking) {
		rd->breaking = FALSE;
		if (!rd->gone)
			rd->pending |= W_LINE;	/* ends it */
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
	quiet(rd);
	eng_kick(rd);
}

static void
abort_timer(udi_cb_t *gcb)
{
	su_rdata_t *rd = gcb->context;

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
 * SU_ABORTQ; one named while the timer runs rides on that timer.
 */
static void
su_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	su_chan_t *ch = UDI_GCB(cb)->context;
	su_rdata_t *rd = ch != NULL ? ch->rd : NULL;
	udi_time_t t;

	if (cb->event == UDI_CHANNEL_CLOSED && rd != NULL &&
	    UDI_GCB(cb)->channel == rd->child_chan) {
		child_closed(rd);
		if (rd->unbind_mgmt != NULL)
			teardown_try(rd);
	} else if (cb->event == UDI_CHANNEL_OP_ABORTED && rd != NULL &&
		   rd->child == C_BOUND && rd->abort_gcb != NULL) {
		if (rd->n_abort < SU_ABORTQ)
			rd->abort_orig[rd->n_abort++] = cb->params.orig_cb;
		else
			udi_debug_printf("samsung_uart: op_abort dropped "
					 "(%d waiting)\n", rd->n_abort);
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
	su_chan_t *ch = gcb->context;
	su_rdata_t *rd = ch->rd;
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
	if (rd->n_rx < SU_N_RX) {
		udi_cb_alloc(rx_got, gcb, SU_CB_RX, rd->child_chan);
		return;
	}
	rd->child_bind = NULL;
	/* 9600 8N1, no flow control, RTS up, interrupts on */
	rd->flow = UDI_X_SERIAL_FLOW_NONE;
	rd->xon_c = XON;
	rd->xoff_c = XOFF;
	rd->r_high = SU_HIGH;
	rd->r_low = SU_LOW;
	rd->peer_xoff = rd->throttled = FALSE;
	rd->prio[P_FLOW] = rd->prio[P_CLIENT] = 0;
	rd->b_prio[P_FLOW] = rd->b_prio[P_CLIENT] = 0;
	rd->r_head = rd->r_len = 0;
	rd->pend_oe = rd->pend_sw = rd->pend_modem = rd->pend_lost = FALSE;
	rd->cts_delta = 0;
	rd->st_rx = rd->st_tx = rd->st_oe = rd->st_sw = 0;
	rd->st_pe = rd->st_fe = rd->st_brk = 0;
	rd->st_cts = 0;
	rd->con = CON_SETUP | CON_TXON | CON_RXON;
	rd->mcon = MCON_RTS;
	udi_memset(&line, 0, sizeof line);
	line.baud = 9600;
	line.data_bits = 8;
	line.stop_bits = UDI_X_SERIAL_STOP_1;
	line.parity = UDI_X_SERIAL_PARITY_NONE;
	line.flow = UDI_X_SERIAL_FLOW_NONE;
	(void)line_from(rd, &line);	/* SU_MIN_CLOCK makes it possible */
	/* what the FIFOs hold is not this client's */
	rd->rst = FCON_RXRES | FCON_TXRES;
	rd->child = C_BOUND;
	rd->ier = want_ier(rd, FALSE);
	rd->pending = 0;
	b->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
	b->max_req = SU_TXQ;
	b->n_ind = SU_N_RX;
	b->instance_flags = 0;
	b->kind = UDI_X_SERIAL_KIND_UART;
	b->type = UDI_X_SERIAL_TYPE_OTHER;
	/* no CAP_MODEM: RTS and CTS are the only modem lines */
	b->caps = UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF |
		UDI_X_SERIAL_CAP_BREAK | UDI_X_SERIAL_CAP_ERR_PRECISE;
	b->fifo_size = SU_FIFO;
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = rd->clk / 16;
	b->min_baud = rd->clk / (16 * 65536UL + 15) + 1;
	udi_x_serial_bind_ack(b, UDI_OK);
	rd->pending |= W_LINE;
	eng_kick(rd);
	rd->svc_due = TRUE;	/* pick up CTS */
	eng_kick(rd);
}

static void
su_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	su_chan_t *ch = UDI_GCB(cb)->context;
	su_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_SERIAL_VERSION_CURRENT) {
		cb->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || rd->child_bind != NULL || !rd->bound ||
	    rd->unbind_mgmt != NULL ||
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
child_unbind_try(su_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->n_rx_free < rd->n_rx || rd->cur != NULL ||
	    rd->c_len > 0 || rd->eng != E_IDLE || rd->pending != 0 ||
	    rd->k != K_NONE)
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
su_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	su_chan_t *ch = UDI_GCB(cb)->context;
	su_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	abort_stop(rd);
	/* META_CATALOGUE.md 1.5: what the unbind cuts short is TERMINATED */
	tx_abort_all(rd, UDI_STAT_TERMINATED);
	/* so do ctrl requests, except one whose last write is under way */
	while (rd->c_len > 0) {
		udi_x_serial_ctrl_cb_t *c = rd->ctrlq[rd->c_head];

		rd->c_head = (rd->c_head + 1) % SU_CTRLQ;
		rd->c_len--;
		ser_ctrl_ack(rd, c, UDI_STAT_TERMINATED);
	}
	if (rd->cur != NULL && (rd->k != K_DONE || rd->eng == E_IDLE)) {
		brk_timer_stop(rd);
		rd->breaking = FALSE;	/* quiet() ends a break */
		ctrl_ack(rd, UDI_STAT_TERMINATED);
	}
	rd->pending = 0;
	quiet(rd);
	eng_kick(rd);
	child_unbind_try(rd);
}

static void
su_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	su_chan_t *ch = UDI_GCB(cb)->context;
	su_rdata_t *rd = ch->rd;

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
	if (rd->c_len == SU_CTRLQ) {
		ser_ctrl_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	rd->ctrlq[(rd->c_head + rd->c_len) % SU_CTRLQ] = cb;
	rd->c_len++;
	if (rd->cur == NULL)
		ctrl_next(rd);
	eng_kick(rd);
}

static void
su_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	su_chan_t *ch = UDI_GCB(cb)->context;
	su_rdata_t *rd = ch->rd;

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
	if (rd->tx_len == SU_TXQ) {
		cb->count = 0;
		ser_tx_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	rd->txq[(rd->tx_head + rd->tx_len) % SU_TXQ] = cb;
	rd->tx_len++;
	if (cb->count == 0 && rd->tx_len == 1 && rd->b_q == 0) {
		tx_reap(rd);
		return;
	}
	eng_kick(rd);
}

static void
su_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	su_chan_t *ch = UDI_GCB(cb)->context;
	su_rdata_t *rd = ch->rd;

	if (rd->n_rx_free < SU_N_RX)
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
 * Give back what the bind got so far, then fail it.  The management agent
 * unbinds next, which releases the log cb and the bus (teardown_try).
 */
static void
bind_fail(su_rdata_t *rd, udi_status_t st)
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
su_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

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
	su_rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, gcb, SU_CB_GCB, UDI_NULL_CHANNEL);
}

#define PIO_ATTRS	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	su_rdata_t *rd = gcb->context;

	if (rd->init_i++ == 0) {
		rd->pio = h;
		udi_pio_map(bind_pio_got, gcb, SU_REGSET, 0, REGS_LEN,
			    isr_list, NELEM(isr_list), PIO_ATTRS, 0, 0);
		return;
	}
	rd->isr = h;
	udi_mem_alloc(bind_mem_got, gcb, SU_MEMSIZE, UDI_MEM_MOVABLE);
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
	su_rdata_t *rd = gcb->context;

	udi_instance_attr_get(bind_attr_got, gcb, plat_attr_names[rd->init_i],
			      0, rd->attr, sizeof (rd->attr));
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	su_rdata_t *rd = gcb->context;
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
	if (rd->clk < SU_MIN_CLOCK || rd->clk > SU_MAX_CLOCK) {
		plog(rd, UDI_LOG_ERROR, 203, rd->clk, 0, 0, 0, 0, 0);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* 1 stands for the width of TXH and RXH */
	if (rd->io_width > 1 || rd->big_endian ||
	    (rd->reg_size != 0 && rd->reg_size < REGS_LEN)) {
		plog(rd, UDI_LOG_ERROR, 202, rd->reg_size, rd->io_width,
		     rd->big_endian, 0, 0, 0);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, SU_REGSET, 0, REGS_LEN, su_list,
		    NELEM(su_list), PIO_ATTRS, 0, 0);
}

static void
bind_log_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	su_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->log_gcb = new_cb;
	bind_attr_next(gcb);
}

static void
su_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		rd->bind_cb = NULL;
		udi_cb_free(UDI_GCB(cb));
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
	udi_cb_alloc(bind_log_got, UDI_GCB(cb), SU_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	su_rdata_t *rd = gcb->context;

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
	udi_cb_alloc(bind_gcb_got, gcb, SU_CB_GCB, UDI_NULL_CHANNEL);
}

/* what the probe found: fail the bind if no such UART answers */
static void
bind_probe_done(su_rdata_t *rd)
{
	udi_ubit32_t fstat = mword(rd, M_P_FSTAT), div = mword(rd, M_P_BRDIV),
		frac = mword(rd, M_P_FRACVAL);

	if ((fstat >> FSTAT_RSVD_SHIFT) != 0 || div != 0x5A5 || frac != 0xA) {
		plog(rd, UDI_LOG_ERROR, 201, fstat, div, frac, 0, 0, 0);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	plog(rd, UDI_LOG_INFORMATION, 200, rd->clk, 0, 0, 0, 0, 0);
	rd->con = CON_SETUP;
	rd->div = 16;		/* for a RESUME before there is a client */
	rd->mcon = rd->ier = 0;
	rd->fstat = rd->mstat = 0;
	rd->tx_idle = TRUE;
	rd->tx_wait = FALSE;
	rd->tx_noroom = 0;
	udi_channel_spawn(bind_intr_chan, rd->active_cb,
			  rd->active_cb->channel, 0, SU_OPS_IRQ, rd);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	su_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, SU_CB_INTR,
		     UDI_GCB(rd->bind_cb)->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	su_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
su_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* run polled: the tick services the chip */
		plog(rd, UDI_LOG_WARNING, 207, (udi_ubit32_t)st, SU_TICK_MS,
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
	udi_cb_alloc(bind_event_cb, rd->active_cb, SU_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	su_rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = rd;
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		if (++rd->n_event < SU_N_EVENT) {
			udi_cb_alloc(bind_event_cb, gcb, SU_CB_INTR_EVENT,
				     rd->intr_chan);
			return;
		}
	}
	t.seconds = 0;
	t.nanoseconds = SU_TICK_MS * 1000000UL;
	rd->tick_on = TRUE;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->bound = TRUE;
	rd->eng = E_IDLE;
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->active_cb = NULL;
}

static void
su_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
su_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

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
	su_rdata_t *rd = gcb->context;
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
teardown_try(su_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE ||
	    rd->child_bind != NULL ||	/* rx_got comes back here */
	    rd->eng != E_IDLE ||
	    rd->pending != 0 || rd->bind_cb == NULL)
		return;
	if (!rd->bound) {	/* the bind failed: the rest is freed */
		if (rd->log_busy)
			return;		/* log_done comes back here */
		if (rd->log_gcb != NULL)
			udi_cb_free(rd->log_gcb);
		rd->log_gcb = NULL;
		udi_bus_unbind_req(rd->bind_cb);
		rd->bind_cb = NULL;
		return;
	}
	if (rd->tick_on) {
		rd->tick_on = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
	if (rd->detaching)
		return;
	if (rd->intr_attached) {
		/* the tick gcb is free now: it carries the allocation */
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, SU_CB_DETACH,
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
su_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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
su_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->bound) {
			rd->enum_pos = 1;
			attrstr(a++, "identifier", "samsung_uart");
			attrstr(a++, "address_locator", "0");
			cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SU_OPS_SER);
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
resume_timers(su_rdata_t *rd)
{
	udi_time_t t;

	if (rd->tick_held) {
		rd->tick_held = FALSE;
		t.seconds = 0;
		t.nanoseconds = SU_TICK_MS * 1000000UL;
		rd->tick_on = TRUE;
		udi_timer_start_repeating(tick, rd->tick_gcb, t);
	}
}

static void
su_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	su_rdata_t *rd = UDI_GCB(cb)->context;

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
			 * line from our copy (L_LINE, which also resets the
			 * FIFOs), then look at the chip;
			 * the client's first rx_ind carries STATE_LOST.
			 */
			rd->suspended = FALSE;
			if (!rd->gone) {
				rd->rst = FCON_RXRES | FCON_TXRES;
				rd->pending |= W_LINE;
				rd->svc_due = TRUE;
				rd->tx_wait = FALSE;
				rd->tx_noroom = 0;
			}
			if (rd->child == C_BOUND)
				rd->pend_lost = TRUE;
			/* a DRAIN's bound (and SET_LINE's wait for the
			   FIFO) starts over: no ticks ran while suspended */
			rd->drain_t0 = rd->line_t0 = rd->ticks;
			resume_timers(rd);
		}
		udi_devmgmt_ack(cb, 0, UDI_OK);
		eng_kick(rd);		/* W_LINE first */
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
su_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);	/* unbinding has freed everything */
}

/* ---- init tables ------------------------------------------------------------------ */

static udi_mgmt_ops_t su_mgmt_ops = {
	su_usage_ind,
	su_enumerate_req,
	su_devmgmt_req,
	su_final_cleanup_req
};

static udi_bus_device_ops_t su_bus_ops = {
	su_bus_channel_event_ind,
	su_bus_bind_ack,
	su_bus_unbind_ack,
	su_intr_attach_ack,
	su_intr_detach_ack
};

static udi_intr_handler_ops_t su_intr_ops = {
	su_intr_channel_event_ind,
	su_intr_event_ind
};

/* the counters (udi_x_serial 0.91: info_req, was CTRL_GET_STATS) */
static void
su_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	su_chan_t *ch = UDI_GCB(cb)->context;
	su_rdata_t *rd = ch->rd;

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
	cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, UDI_OK);
}

static udi_x_serial_provider_ops_t su_ser_ops = {
	su_ser_channel_event_ind,
	su_ser_bind_req,
	su_ser_unbind_req,
	su_ser_ctrl_req,
	su_ser_tx_req,
	su_ser_rx_res,
	su_ser_info_req
};

static udi_ubit8_t su_flags[8] = { 0 };

static udi_primary_init_t su_primary_init = {
	&su_mgmt_ops,
	su_flags,
	0,
	2,			/* enumeration attrs */
	sizeof (su_rdata_t),
	0,
	0
};

static udi_ops_init_t su_ops_init_list[] = {
	{ SU_OPS_BUS, SU_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&su_bus_ops, su_flags },
	{ SU_OPS_SER, SU_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (su_chan_t), (udi_ops_vector_t *)&su_ser_ops, su_flags },
	{ SU_OPS_IRQ, SU_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&su_intr_ops, su_flags },
	{ 0 }
};

static udi_cb_init_t su_cb_init_list[] = {
	{ SU_CB_BIND, SU_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ SU_CB_GCB, 0, 0, 0, 0, NULL },
	{ SU_CB_RX, SU_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ SU_CB_INTR, SU_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ SU_CB_INTR_EVENT, SU_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ SU_CB_DETACH, SU_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&su_primary_init,
	NULL,
	su_ops_init_list,
	su_cb_init_list,
	NULL,
	NULL
};
