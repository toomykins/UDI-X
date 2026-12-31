/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI driver for the UART module of the ColdFire microprocessors, a udi_x_serial
 * provider (meta/serial/udi_x_serial.h) below the platform bus
 * (meta/platform/udi_x_platform.h). The references "UM" are to sections of the
 * MCF5206 User's Manual.
 *
 * The receiver has a FIFO of three characters, the transmitter one holding
 * register. All registers are bytes, four addresses apart. One interrupt covers
 * everything and follows UISR as long as UIMR lets it. RxRDY falls when the FIFO
 * is empty, TxRDY when a character is written, COS when UIPCR is read.
 *
 * UIMR cannot be read. The preprocessing list clears it, which drops the line,
 * and the region then runs one "service": empty the receiver, send what the
 * transmitter takes, write the mask that is wanted now. TxRDY is only unmasked
 * while there is something to send, as it is the idle state. A 20 ms tick runs
 * the same service for DRAIN, whose end has no interrupt, and if an interrupt
 * cannot be attached.
 *
 * With RTS/CTS the hardware drops RTS while its receive FIFO is full. So the
 * driver leaves characters there when its buffer has filled up to xoff_limit.
 *
 * The queues, the receive ring, the deferred op_abort and the power handling
 * follow drivers/udi_pl011, drivers/udi_uart16550 and drivers/udi_stm32_usart of
 * this project.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define META_BUS	1
#define META_SER	2

#define OPS_BUS		1
#define OPS_SER		2
#define OPS_IRQ		3

#define CB_GCB		1
#define CB_RX		2
#define CB_INTR		3
#define CB_INTR_EVENT	4
#define CB_DETACH	5

#define REGSET		0
#define N_RX		4	/* rx cbs we own */
#define N_EVENT		4	/* interrupt event cbs */
#define TXQ		32	/* tx_reqs queued */
#define CTRLQ		8	/* ctrl_reqs queued */
#define XQ		8	/* characters of SEND_XCHAR queued */
#define ABORTQ		16	/* op_aborts waiting for their timer */
#define RING		1024	/* receive buffer */
#define HIGH		(RING * 3 / 4)
#define LOW		(RING / 4)
#define RXMAX		32	/* characters taken per service */
#define TXMAX		32	/* characters offered per service */
#define TICK_MS		20
#define LINE_WAIT	25	/* ticks SET_LINE waits for the last byte */
#define NLOG		4	/* log records queued */

/* ---- the device ----------------------------------------------------------- */

#define UMR		0x00	/* mode registers 1 and 2, one after the other */
#define USR		0x04	/* read */
#define UCSR		0x04	/* write */
#define UCR		0x08	/* write. A read has side effects. */
#define UBUF		0x0C	/* URB, UTB */
#define UIPCR		0x10	/* read */
#define UACR		0x10	/* write */
#define UISR		0x14	/* read */
#define UIMR		0x14	/* write */
#define UBG1		0x18	/* write: the divisor's high byte */
#define UBG2		0x1C	/* write: its low byte */
#define UOP1		0x38	/* write 1: assert RTS */
#define UOP0		0x3C	/* write 1: negate RTS */
#define REGS_LEN	0x3D

#define UMR1_RXRTS	0x80	/* RTS follows the FIFO */
#define UMR1_NO_PARITY	0x10
#define UMR1_MARK	0x0C
#define UMR1_SPACE	0x08
#define UMR1_ODD	0x04
#define UMR1_EVEN	0x00
#define UMR2_TXCTS	0x10	/* CTS holds the transmitter */
#define UMR2_SB_1_063	0x00	/* with 5 data bits */
#define UMR2_SB_1	0x07	/* or 1.5 with 5 data bits */
#define UMR2_SB_2	0x0F

#define USR_RXRDY	0x01
#define USR_FFULL	0x02
#define USR_TXRDY	0x04
#define USR_TXEMP	0x08
#define USR_OE		0x10	/* stays until RESET_ERROR */
#define USR_PE		0x20	/* these are about the first character of the FIFO */
#define USR_FE		0x40
#define USR_RB		0x80
#define FIFO		3

#define UCSR_TIMER	0xDD	/* both directions: the divisor */
#define UACR_IEC	0x01	/* COS reaches UISR */

#define UCR_RXEN	0x01
#define UCR_TXEN	0x04
#define UCR_RESET_MR	0x10	/* the next access to UMR is to UMR1 */
#define UCR_RESET_RX	0x20	/* disables it and empties the FIFO */
#define UCR_RESET_TX	0x30	/* disables it */
#define UCR_RESET_ERROR	0x40
#define UCR_START_BREAK	0x60
#define UCR_STOP_BREAK	0x70

#define UIPCR_CTS	0x01	/* the level of the pin, 0: asserted */
#define UIPCR_COS	0x10

#define INT_TXRDY	0x01	/* UISR, UIMR */
#define INT_RXRDY	0x02
#define INT_COS		0x80
#define INT_USED	(INT_TXRDY | INT_RXRDY | INT_COS)
#define UISR_RSVD	0x78	/* read as zero */

#define DIVISOR_MIN	2
#define DIVISOR_MAX	0xFFFFUL

#define TEST_UMR1	0x13	/* 8 bits, no parity */
#define TEST_UMR2	0x07	/* 1 stop bit */

#define XON		0x11
#define XOFF		0x13

/* trans memory: 32-bit words in native order, then bytes */
#define M_IMR		0
#define M_MR1		4
#define M_MR2		8
#define M_BG1		12
#define M_BG2		16
#define M_RTS		20	/* 0: negate */
#define M_BREAK		24	/* UCR_START_BREAK or UCR_STOP_BREAK */
#define M_SETLINE	28	/* the service ends with L_LINE */
#define M_TXN		32
#define M_TXDONE	36
#define M_RXLIM		40
#define M_RXN		44
#define M_GONE		48
#define M_SR		52	/* USR after the last character */
#define M_IPCR		56
#define M_ISR		60	/* the probe's results */
#define M_ECHO1		64
#define M_ECHO2		68
#define M_TX		72	/* TXMAX bytes */
#define M_RX		(M_TX + TXMAX)	/* RXMAX pairs of bytes: USR, URB */
#define MEMSIZE		(M_RX + 2 * RXMAX)

/* ---- PIO ------------------------------------------------------------------ */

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
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define END0		{ UDI_PIO_END_IMM, B2, 0 }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
/* r = the word at off, or the reverse, through R6 */
#define LDM(r, off)	IMM(R6, (off)), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, (off)), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* the byte at R0, which moves on */
#define PUT(r)		{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B1, (r) }, ADDI(R0, 1)
/* reg = the word at off, or v, through R3 */
#define WRM(reg, off)	LDM(R3, off), OUT(R3, reg)
#define WRI(reg, v)	IMM(R3, (v)), OUT(R3, reg)

#define L_SERVICE	1
#define L_LINE		2
#define L_RTS		3
#define L_BREAK		4
#define L_RXFLUSH	5
#define L_QUIET		6
#define L_PROBE		7

static udi_pio_trans_t reg_list[] = {
	/* M_GONE, M_RXN and M_TXDONE are cleared by the region. */
	LABEL(L_SERVICE),
	IN(R1, UISR), ANDI(R1, UISR_RSVD),
	SKIPZ(R1), BR(19),			/* gone */
	IN(R1, UIPCR), STM(R1, M_IPCR),
	LDM(R5, M_RXLIM),
	IMM(R4, 0),
	IMM(R0, M_RX),
	LABEL(10),
	IN(R1, USR),
	MOV(R2, R1), ANDI(R2, USR_RXRDY),
	SKIPNZ(R2), BR(11),
	SKIPNZ(R5), BR(12),
	IN(R3, UBUF),
	PUT(R1), PUT(R3),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(10),
	LABEL(11),
	/* The command also clears the flags of a character in the FIFO, so it
	 * waits until that is empty. */
	MOV(R2, R1), ANDI(R2, USR_OE),
	SKIPNZ(R2), BR(12),
	WRI(UCR, UCR_RESET_ERROR),
	LABEL(12),
	STM(R1, M_SR),
	STM(R4, M_RXN),
	LDM(R1, M_SETLINE),
	SKIPZ(R1), BR(L_LINE),
	LDM(R5, M_TXN),
	IMM(R4, 0),
	IMM(R0, M_TX),
	LABEL(13),
	SKIPNZ(R5), BR(14),
	IN(R1, USR), ANDI(R1, USR_TXRDY),
	SKIPNZ(R1), BR(14),
	IMM(R3, 0),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, UBUF),
	ADDI(R0, 1),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(13),
	LABEL(14),
	STM(R4, M_TXDONE),
	WRM(UIMR, M_IMR),
	END0,
	LABEL(19),
	IMM(R2, 1), STM(R2, M_GONE),
	END0,

	/* Both directions have to be reset before the mode, the clock and UACR
	 * change (UM 11.4.1). */
	LABEL(L_LINE),
	WRI(UIMR, 0),
	WRI(UCR, UCR_RESET_RX),
	WRI(UCR, UCR_RESET_TX),
	WRI(UCR, UCR_RESET_ERROR),
	WRI(UCR, UCR_RESET_MR),
	WRM(UMR, M_MR1),
	WRM(UMR, M_MR2),
	WRI(UCSR, UCSR_TIMER),
	WRM(UBG1, M_BG1),
	WRM(UBG2, M_BG2),
	WRI(UACR, UACR_IEC),
	WRI(UCR, UCR_TXEN | UCR_RXEN),
	WRM(UCR, M_BREAK),
	WRM(UIMR, M_IMR),
	/* FALLTHROUGH */
	LABEL(L_RTS),
	IMM(R3, 1),
	LDM(R1, M_RTS),
	SKIPNZ(R1), BR(30),
	OUT(R3, UOP1),
	END0,
	LABEL(30),
	OUT(R3, UOP0),
	END0,

	LABEL(L_BREAK),
	WRM(UCR, M_BREAK),
	END0,

	LABEL(L_RXFLUSH),
	WRI(UCR, UCR_RESET_RX),
	WRI(UCR, UCR_RESET_ERROR),
	WRI(UCR, UCR_RXEN),
	END0,

	/* No client. The transmitter stays on for what it still holds. */
	LABEL(L_QUIET),
	WRI(UIMR, 0),
	WRI(UCR, UCR_RESET_RX),
	WRI(UCR, UCR_RESET_ERROR),
	WRI(UCR, UCR_STOP_BREAK),
	WRI(UOP0, 1),
	END0,

	/*
	 * Firmware may still be printing. Its last two characters take 2.1 ms at
	 * 9600 baud, so wait at most 3 ms for TxEMP. A transmitter that is off
	 * never sets it. Only the mode registers can be read back.
	 */
	LABEL(L_PROBE),
	IN(R1, UISR), STM(R1, M_ISR), ANDI(R1, UISR_RSVD),
	SKIPZ(R1), END0,
	IMM(R5, 30),
	LABEL(50),
	IN(R1, USR), ANDI(R1, USR_TXEMP),
	SKIPZ(R1), BR(51),
	{ UDI_PIO_DELAY, 0, 100 },
	ADDI(R5, MINUS(1)),
	SKIPZ(R5), BR(50),
	LABEL(51),
	WRI(UIMR, 0),
	WRI(UCR, UCR_RESET_RX),
	WRI(UCR, UCR_RESET_TX),
	WRI(UCR, UCR_RESET_ERROR),
	WRI(UCR, UCR_RESET_MR),
	WRI(UMR, TEST_UMR1),
	WRI(UMR, TEST_UMR2),
	IN(R1, UMR), STM(R1, M_ECHO2),
	WRI(UCR, UCR_RESET_MR),
	IN(R1, UMR), STM(R1, M_ECHO1),
	WRI(UOP0, 1),
	END0
};

/*
 * Interrupt preprocessing. The mask cannot be read, so any source that the
 * driver ever unmasks counts. Among devices that share a line this may claim an
 * interrupt of another one, but the ColdFire's UARTs have a line each. If
 * reserved bits are set the device is gone, and the tick will find out.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END0,
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, UISR),
	MOV(R1, R0), ANDI(R1, UISR_RSVD),
	SKIPZ(R1), BR(9),
	ANDI(R0, INT_USED),
	SKIPNZ(R0), BR(9),
	IMM(R1, 0), OUT(R1, UIMR),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END0
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ---------------------------------------------------------------- */

struct rdata;

typedef struct {
	struct rdata	*rd;
	udi_ubit32_t	child_ID;
} chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };
enum { E_IDLE, E_PROBE, E_RUN, E_SERVICE };	/* the trans on io_gcb */
/* the ctrl_req in progress */
enum { K_NONE, K_LINE_DRAIN, K_WRITE, K_DRAIN, K_BREAK_DRAIN, K_BREAK_ON,
       K_BREAK_WAIT, K_BREAK_OFF, K_DONE };

/* rd->pending: register writes to do before the next service */
#define P_LINE		0x01	/* all of them, from rd->line. Empties the FIFO. */
#define P_NEXT		0x02	/* a service that ends with rd->next */
#define P_RTS		0x04
#define P_BREAK		0x08	/* start or stop, see rd->breaking */
#define P_QUIET		0x10	/* the client has gone */

/* What SET_LINE sets. It is checked at once and takes effect after the last
 * byte sent before it. */
typedef struct {
	udi_ubit32_t	divisor;
	udi_ubit32_t	mr1, mr2;
	udi_ubit8_t	mask;		/* data bits */
	udi_ubit8_t	flow;		/* UDI_X_SERIAL_FLOW_* */
	udi_ubit8_t	xon, xoff;
	unsigned	high, low;	/* fill levels of the ring */
} line_t;

typedef struct {
	udi_ubit8_t	severity;
	udi_ubit16_t	msg;
	udi_ubit32_t	a[3];
} log_t;

typedef struct {
	udi_x_serial_ctrl_cb_t *cb[CTRLQ];
	int		n;
} ctrlq_t;

typedef struct rdata {
	udi_init_context_t init_context;

	/* parent */
	udi_channel_event_cb_t *bound_cb;	/* while binding */
	udi_bus_bind_cb_t *bus;
	udi_pio_handle_t pio, isr;
	udi_ubit8_t	*mem;
	udi_cb_t	*log_gcb, *io_gcb, *tick_gcb, *abort_gcb, *break_gcb;
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	int		n_event;
	int		init_i;
	udi_boolean_t	bound;
	udi_ubit32_t	attr[4];	/* as plat_attr[] */
	udi_ubit8_t	attr_buf[16];

	/* device */
	udi_ubit32_t	clk;
	udi_boolean_t	rts;		/* what the client wants */
	udi_boolean_t	cts, cts_known;
	udi_boolean_t	gone;
	line_t		line, next;	/* next: of the SET_LINE in progress */

	/* the io engine */
	int		eng;
	unsigned	pending;
	udi_boolean_t	taking;		/* the running service writes rd->next */
	udi_boolean_t	svc_due;
	udi_boolean_t	tick_on, tick_held;
	udi_ubit32_t	ticks;

	/* transmit */
	udi_x_serial_data_cb_t *txq[TXQ];
	int		tx_head, tx_len;
	unsigned	tx_off;		/* bytes of the first one sent */
	/* what the batch in mem consists of: b_xchar, then b_x and b_q bytes */
	unsigned	b_prio, b_x, b_q;
	udi_ubit8_t	b_xchar;	/* if b_prio */
	udi_boolean_t	x_due;		/* our XON or XOFF goes out first, */
	udi_ubit8_t	xchar;
	udi_ubit8_t	xq[XQ];		/* then SEND_XCHAR's, then the queue */
	unsigned	x_len;
	udi_boolean_t	peer_xoff;	/* the far end said XOFF */
	udi_boolean_t	tx_wait;	/* a batch was offered: the interrupt or
					   the tick starts the next */
	udi_boolean_t	tx_busy;	/* the last byte may not be out yet */

	/* receive */
	udi_ubit8_t	ring[RING];
	udi_ubit8_t	ringf[RING];
	unsigned	r_head, r_len;
	udi_boolean_t	pend_oe, pend_sw, pend_gone, pend_lost;
	udi_boolean_t	pend_modem;
	udi_boolean_t	oe_seen;	/* USR_OE is counted and not reset yet */
	unsigned	oe_gap;		/* characters that come before the loss */
	udi_boolean_t	throttled;
	udi_x_serial_data_cb_t *rx_free[N_RX];
	int		n_rx, n_rx_free;

	/* control */
	ctrlq_t		ctrlq;		/* in order */
	ctrlq_t		immq;		/* FLUSH, SEND_XCHAR, SET_MODEM */
	udi_x_serial_ctrl_cb_t *cur;
	int		k;
	udi_ubit32_t	k_t0;		/* the tick it began to wait at */
	udi_status_t	k_st;		/* K_DONE: the answer */
	udi_boolean_t	breaking;
	udi_boolean_t	break_timing;
	udi_cb_t	*abort_orig[ABORTQ];
	int		n_abort;
	udi_boolean_t	abort_timing;

	udi_ubit32_t	st_rx, st_tx, st_oe, st_sw, st_pe, st_fe, st_brk;
	udi_ubit32_t	st_cts;

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_serial_bind_cb_t *child_unbind;

	/* log records waiting for log_gcb */
	log_t		logq[NLOG];
	int		log_head, log_len;
	udi_boolean_t	log_busy;

	/* management */
	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*suspend_mgmt;	/* answered once the engine is idle */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_boolean_t	leaving;	/* the teardown is on its way */
	udi_boolean_t	enumerated;
} rdata_t;

static void eng_kick(rdata_t *rd);
static void ctrl_next(rdata_t *rd);
static void teardown_try(rdata_t *rd);
static void probe_done(rdata_t *rd, udi_status_t st);
static void throttle_check(rdata_t *rd);

static udi_ubit32_t
mword(rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
mset(rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- logging (udiprops.txt, messages 200..) -------------------------------- */

static void log_next(rdata_t *rd);

static void
log_done(udi_cb_t *gcb, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	(void)st;
	rd->log_busy = FALSE;
	log_next(rd);
	teardown_try(rd);
}

static void
log_next(rdata_t *rd)
{
	log_t *l;

	if (rd->log_busy || rd->log_len == 0 || rd->log_gcb == NULL)
		return;
	l = &rd->logq[rd->log_head];
	rd->log_head = (rd->log_head + 1) % NLOG;
	rd->log_len--;
	rd->log_busy = TRUE;
	udi_log_write(log_done, rd->log_gcb, UDI_TREVENT_LOG, l->severity, 0,
		      UDI_OK, l->msg, l->a[0], l->a[1], l->a[2]);
}

static void
say(rdata_t *rd, udi_ubit8_t severity, udi_ubit16_t msg, udi_ubit32_t a0,
    udi_ubit32_t a1, udi_ubit32_t a2)
{
	log_t *l;

	if (rd->log_len == NLOG)
		return;		/* a burst: drop the newest */
	l = &rd->logq[(rd->log_head + rd->log_len) % NLOG];
	l->severity = severity;
	l->msg = msg;
	l->a[0] = a0;
	l->a[1] = a1;
	l->a[2] = a2;
	rd->log_len++;
	log_next(rd);
}

/* ---- line settings --------------------------------------------------------- */

/*
 * The baud rate is clock / (32 * divisor). 0 if that is out of range, or more
 * than 3 % off.
 */
static udi_ubit32_t
rate(udi_ubit32_t clk, udi_ubit32_t divisor)
{
	return (clk / 16 / divisor + 1) / 2;
}

static udi_ubit32_t
divisor(udi_ubit32_t clk, udi_ubit32_t baud)
{
	udi_ubit32_t d, got;

	if (baud == 0 || baud > clk / 16)
		return 0;
	d = (clk / 16 / baud + 1) / 2;
	if (d < DIVISOR_MIN || d > DIVISOR_MAX)
		return 0;
	got = rate(clk, d);
	return (got > baud ? got - baud : baud - got) > baud / 33 ? 0 : d;
}

/* Check SET_LINE's settings and put them in rd->next. */
static udi_status_t
line_check(rdata_t *rd, const udi_x_serial_ctrl_cb_t *cb)
{
	line_t *l = &rd->next;
	udi_ubit32_t got, off;

	if ((cb->flow & ~(UDI_X_SERIAL_FLOW_RTS_CTS |
			  UDI_X_SERIAL_FLOW_XON_XOFF)) || cb->data_bits == 9)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data_bits < 5 || cb->data_bits > 8)
		return UDI_STAT_INVALID_STATE;
	l->mask = (udi_ubit8_t)(0xFF >> (8 - cb->data_bits));

	switch (cb->parity) {
	case UDI_X_SERIAL_PARITY_NONE:
		l->mr1 = UMR1_NO_PARITY;
		break;
	case UDI_X_SERIAL_PARITY_ODD:
		l->mr1 = UMR1_ODD;
		break;
	case UDI_X_SERIAL_PARITY_EVEN:
		l->mr1 = UMR1_EVEN;
		break;
	case UDI_X_SERIAL_PARITY_MARK:
		l->mr1 = UMR1_MARK;
		break;
	case UDI_X_SERIAL_PARITY_SPACE:
		l->mr1 = UMR1_SPACE;
		break;
	default:
		return UDI_STAT_INVALID_STATE;
	}
	l->mr1 |= cb->data_bits - 5U;

	/* With 5 data bits a stop bit is at least 17/16 bits long. */
	if (cb->stop_bits == UDI_X_SERIAL_STOP_1)
		l->mr2 = cb->data_bits == 5 ? UMR2_SB_1_063 : UMR2_SB_1;
	else if (cb->stop_bits == UDI_X_SERIAL_STOP_1_5 && cb->data_bits == 5)
		l->mr2 = UMR2_SB_1;
	else if (cb->stop_bits == UDI_X_SERIAL_STOP_2)
		l->mr2 = UMR2_SB_2;
	else
		return UDI_STAT_INVALID_STATE;

	l->flow = cb->flow;
	if (cb->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
		l->mr1 |= UMR1_RXRTS;
		l->mr2 |= UMR2_TXCTS;
	}
	l->xon = cb->xon_char != 0 ? cb->xon_char : XON;
	l->xoff = cb->xoff_char != 0 ? cb->xoff_char : XOFF;
	l->high = cb->xoff_limit != 0 ? cb->xoff_limit : HIGH;
	l->low = cb->xon_limit != 0 ? cb->xon_limit : LOW;
	if (cb->xon_limit == 0 && l->low >= l->high)
		l->low = l->high / 2;
	if (l->high > RING || l->low >= l->high)
		return UDI_STAT_INVALID_STATE;

	l->divisor = divisor(rd->clk, cb->baud);
	if (l->divisor == 0)
		return UDI_STAT_INVALID_STATE;
	got = rate(rd->clk, l->divisor);
	off = got > cb->baud ? got - cb->baud : cb->baud - got;
	if (off > cb->baud / 50)
		say(rd, UDI_LOG_WARNING, 205, cb->baud, l->divisor, got);
	return UDI_OK;
}

/* Let rd->next count from now on. */
static void
line_take(rdata_t *rd)
{
	if (rd->next.flow != rd->line.flow) {
		/* leaving a flow mode releases what it held */
		rd->peer_xoff = FALSE;
		if (rd->throttled &&
		    (rd->line.flow & UDI_X_SERIAL_FLOW_XON_IN)) {
			rd->xchar = rd->line.xon;
			rd->x_due = TRUE;
		}
		rd->throttled = FALSE;
		/* RTS/CTS works only with RTS asserted, and leaves it so */
		rd->rts = TRUE;
	}
	rd->line = rd->next;
	throttle_check(rd);	/* the buffer may be over the new limit */
}

/* ---- the io engine --------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(rdata_t *rd, int what, udi_index_t label)
{
	rd->eng = what;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

/* With RTS/CTS a full buffer means: leave what follows in the FIFO. */
static udi_boolean_t
rx_held(rdata_t *rd)
{
	return rd->throttled && (rd->line.flow & UDI_X_SERIAL_FLOW_RTS_CTS);
}

/* Nothing is sent before a change of the line, or during a break. */
static udi_boolean_t
tx_closed(rdata_t *rd)
{
	return rd->child != C_BOUND || rd->gone || rd->breaking ||
		rd->k == K_LINE_DRAIN || rd->k == K_WRITE ||
		rd->k == K_BREAK_ON || rd->k == K_BREAK_OFF ||
		(rd->pending & (P_LINE | P_NEXT | P_BREAK));
}

/* May the characters go out that pass the queue, and are there any? */
static udi_boolean_t
prio_ready(rdata_t *rd)
{
	return (rd->x_due || rd->x_len > 0) && !tx_closed(rd);
}

/* May queued data go out now? */
static udi_boolean_t
tx_allowed(rdata_t *rd)
{
	return !tx_closed(rd) &&
		!((rd->line.flow & UDI_X_SERIAL_FLOW_XON_OUT) && rd->peer_xoff);
}

static udi_ubit32_t
imr_now(rdata_t *rd, udi_boolean_t tx)
{
	udi_ubit32_t v = INT_COS;

	if (rd->child != C_BOUND)
		return 0;
	if (!rx_held(rd))
		v |= INT_RXRDY;
	return tx ? v | INT_TXRDY : v;
}

/* What L_LINE writes. */
static void
line_mem(rdata_t *rd, const line_t *l)
{
	mset(rd, M_MR1, l->mr1);
	mset(rd, M_MR2, l->mr2);
	mset(rd, M_BG1, l->divisor >> 8);
	mset(rd, M_BG2, l->divisor & 0xFF);
	mset(rd, M_BREAK, rd->breaking ? UCR_START_BREAK : UCR_STOP_BREAK);
	mset(rd, M_RTS, rd->rts || l->flow != rd->line.flow);
	mset(rd, M_IMR, imr_now(rd, FALSE));
}

static void
service(rdata_t *rd)
{
	udi_ubit8_t *m = rd->mem + M_TX;
	unsigned n = 0, off = rd->tx_off, room = RXMAX;
	int i;

	rd->svc_due = FALSE;
	rd->b_prio = rd->b_x = rd->b_q = 0;
	if (prio_ready(rd)) {
		if (rd->x_due) {
			m[n++] = rd->b_xchar = rd->xchar;
			rd->b_prio = 1;
			rd->x_due = FALSE;
		}
		while (rd->b_x < rd->x_len)
			m[n++] = rd->xq[rd->b_x++];
	}
	if (tx_allowed(rd)) {
		for (i = 0; i < rd->tx_len && n < TXMAX; i++) {
			udi_x_serial_data_cb_t *cb =
				rd->txq[(rd->tx_head + i) % TXQ];

			while (off < cb->count && n < TXMAX) {
				m[n++] = cb->data[off++] & rd->line.mask;
				rd->b_q++;
			}
			off = 0;
		}
	}
	mset(rd, M_TXN, n);
	mset(rd, M_TXDONE, 0);
	/* With RTS/CTS never more than fits, as the rest can wait in the FIFO. */
	if (rx_held(rd))
		room = 0;
	else if ((rd->line.flow & UDI_X_SERIAL_FLOW_RTS_CTS) &&
		 rd->line.high - rd->r_len < RXMAX)
		room = rd->line.high - rd->r_len;
	mset(rd, M_RXLIM, room);
	mset(rd, M_RXN, 0);
	mset(rd, M_GONE, 0);
	mset(rd, M_SETLINE, 0);
	/* n > 0: also after the last batch, to learn that there is room */
	mset(rd, M_IMR, imr_now(rd, (udi_boolean_t)(n > 0)));
	run(rd, E_SERVICE, L_SERVICE);
}

/* SET_LINE resets the receiver, so the FIFO is emptied first, held or not. */
static void
service_next(rdata_t *rd)
{
	rd->b_prio = rd->b_x = rd->b_q = 0;
	mset(rd, M_TXN, 0);
	mset(rd, M_TXDONE, 0);
	mset(rd, M_RXLIM, RXMAX);
	mset(rd, M_RXN, 0);
	mset(rd, M_GONE, 0);
	line_mem(rd, &rd->next);
	mset(rd, M_SETLINE, 1);
	rd->taking = TRUE;
	run(rd, E_SERVICE, L_SERVICE);
}

/*
 * Every answer to a ctrl_req or tx_req goes through these: a deferred op_abort
 * must not act on a cb that is back with the client, which may have used it
 * again.
 */
static void
abort_forget(rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < rd->n_abort; i++)
		if (rd->abort_orig[i] == gcb) {
			rd->abort_orig[i] = rd->abort_orig[--rd->n_abort];
			return;
		}
}

/* RTS and CTS are the only modem lines. */
static udi_ubit8_t
modem_now(rdata_t *rd)
{
	return (udi_ubit8_t)((rd->rts && !rx_held(rd) ? UDI_X_SERIAL_RTS : 0) |
			     (rd->cts ? UDI_X_SERIAL_CTS : 0));
}

static void
ctrl_ack(rdata_t *rd, udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	cb->modem = modem_now(rd);
	udi_x_serial_ctrl_ack(cb, st);
}

static void
cur_ack(rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	ctrl_ack(rd, cb, st);
}

static void
tx_ack(rdata_t *rd, udi_x_serial_data_cb_t *cb, udi_status_t st)
{
	abort_forget(rd, UDI_GCB(cb));
	udi_x_serial_tx_ack(cb, st);
}

static udi_x_serial_data_cb_t *
tx_pop(rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb = rd->txq[rd->tx_head];

	rd->tx_head = (rd->tx_head + 1) % TXQ;
	rd->tx_len--;
	rd->tx_off = 0;
	return cb;
}

/* The service has sent n bytes of its batch. */
static void
tx_sent(rdata_t *rd, unsigned n)
{
	unsigned left, i, x;

	if (rd->b_prio || rd->b_x > 0 || rd->b_q > 0)
		rd->tx_wait = TRUE;	/* TxRDY is unmasked */
	if (n > 0)
		rd->tx_busy = TRUE;
	if (rd->b_prio && n > 0) {
		n--;
	} else if (rd->b_prio && !rd->x_due) {
		rd->xchar = rd->b_xchar;	/* and no later one */
		rd->x_due = TRUE;
	}
	x = n < rd->b_x ? n : rd->b_x;
	n -= x;
	if (x > 0) {
		rd->x_len -= x;
		for (i = 0; i < rd->x_len; i++)
			rd->xq[i] = rd->xq[i + x];
	}
	if (n > rd->b_q)
		n = rd->b_q;
	rd->b_prio = rd->b_x = rd->b_q = 0;
	rd->st_tx += n;
	/* requests without data end here as well */
	while (rd->tx_len > 0) {
		left = rd->txq[rd->tx_head]->count - rd->tx_off;
		if (n < left) {
			rd->tx_off += n;
			return;
		}
		n -= left;
		tx_ack(rd, tx_pop(rd), UDI_OK);
	}
}

/* Only while the engine is idle, so count is what has really been sent. */
static void
tx_abort_all(rdata_t *rd, udi_status_t st)
{
	while (rd->tx_len > 0) {
		rd->txq[rd->tx_head]->count = (udi_ubit8_t)rd->tx_off;
		tx_ack(rd, tx_pop(rd), st);
	}
}

/* ---- receive --------------------------------------------------------------- */

static void
ring_put(rdata_t *rd, udi_ubit8_t c, udi_ubit8_t f)
{
	unsigned i;

	if (rd->r_len == RING) {
		rd->pend_sw = TRUE;
		rd->st_sw++;
		return;
	}
	if (rd->pend_sw) {
		f |= UDI_X_SERIAL_RX_SW_OVERRUN;
		rd->pend_sw = FALSE;
	}
	if (rd->pend_oe) {
		f |= UDI_X_SERIAL_RX_OVERRUN;
		rd->pend_oe = FALSE;
	}
	i = (rd->r_head + rd->r_len) % RING;
	rd->ring[i] = c;
	rd->ringf[i] = f;
	rd->r_len++;
	rd->st_rx++;
}

/* Flow control follows the level of the ring. */
static void
throttle_check(rdata_t *rd)
{
	if (rd->throttled ? rd->r_len > rd->line.low :
			    rd->r_len < rd->line.high)
		return;
	rd->throttled = !rd->throttled;
	if (rd->line.flow & UDI_X_SERIAL_FLOW_XON_IN) {
		rd->xchar = rd->throttled ? rd->line.xoff : rd->line.xon;
		rd->x_due = TRUE;
	}
	rd->svc_due = TRUE;	/* RxRDY is masked with RTS/CTS */
}

/* Hand buffered bytes and pending flags to the client. */
static void
rx_flush(rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;
	udi_ubit16_t f;
	udi_ubit8_t ef, delta;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 && !rd->suspended &&
	       (rd->r_len > 0 || rd->pend_modem || rd->pend_gone ||
		rd->pend_lost)) {
		cb = rd->rx_free[--rd->n_rx_free];
		n = 0;
		f = 0;
		while (rd->r_len > 0 && n < UDI_X_SERIAL_DATA_MAX) {
			ef = rd->ringf[rd->r_head];
			/* SW_OVERRUN is about the first byte of a batch, */
			if (n > 0 && (ef & UDI_X_SERIAL_RX_SW_OVERRUN))
				break;
			cb->data[n++] = rd->ring[rd->r_head];
			f |= ef;
			rd->r_head = (rd->r_head + 1) % RING;
			rd->r_len--;
			/* the others about the last. */
			if (ef & ~UDI_X_SERIAL_RX_SW_OVERRUN)
				break;
		}
		delta = 0;
		if (rd->pend_modem) {
			f |= UDI_X_SERIAL_RX_MODEM;
			delta = UDI_X_SERIAL_CTS;
			rd->pend_modem = FALSE;
		}
		if (rd->pend_lost) {
			f |= UDI_X_SERIAL_RX_STATE_LOST;
			rd->pend_lost = FALSE;
		}
		if (n == 0 && rd->pend_gone) {
			f |= UDI_X_SERIAL_RX_GONE;	/* the last one */
			rd->pend_gone = FALSE;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = f;
		cb->modem = modem_now(rd);
		cb->modem_delta = delta;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* no clock */
		udi_x_serial_rx_ind(cb);
	}
	throttle_check(rd);
}

/* No register is touched from now on. */
static void
gone_now(rdata_t *rd)
{
	if (rd->gone)
		return;
	rd->gone = TRUE;
	say(rd, UDI_LOG_ERROR, 206, 0, 0, 0);
	if (rd->child != C_BOUND)
		return;
	tx_abort_all(rd, UDI_STAT_NOT_RESPONDING);
	rd->pend_gone = TRUE;
	rx_flush(rd);
}

/*
 * USR_OE: a character was lost because the FIFO was full. What was in the FIFO
 * then comes before the loss.
 */
static void
overrun(rdata_t *rd, unsigned before)
{
	if (rd->oe_seen)
		return;
	rd->oe_seen = TRUE;
	rd->st_oe++;
	rd->oe_gap = before;
	if (before == 0)
		rd->pend_oe = TRUE;
}

static unsigned
fifo_level(udi_ubit8_t sr)
{
	return sr & USR_FFULL ? FIFO : sr & USR_RXRDY ? 1 : 0;
}

static void
received(rdata_t *rd, udi_ubit8_t sr, udi_ubit8_t c)
{
	udi_ubit8_t f = 0;

	if (sr & USR_OE)
		overrun(rd, fifo_level(sr));
	if (sr & USR_RB) {
		f = UDI_X_SERIAL_RX_BREAK;
		c = 0;
		rd->st_brk++;
	} else if (sr & USR_FE) {
		f = UDI_X_SERIAL_RX_FRAMING;
		rd->st_fe++;
	} else if (sr & USR_PE) {
		f = UDI_X_SERIAL_RX_PARITY;
		rd->st_pe++;
	}
	if (f == 0 && (rd->line.flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
	    (c == rd->line.xon || c == rd->line.xoff))
		rd->peer_xoff = c == rd->line.xoff;
	else
		ring_put(rd, c, f);
	if (rd->oe_gap > 0 && --rd->oe_gap == 0)
		rd->pend_oe = TRUE;
}

static void
cts_check(rdata_t *rd)
{
	udi_ubit32_t ipcr = mword(rd, M_IPCR);
	udi_boolean_t cts = !(ipcr & UIPCR_CTS);

	if (!rd->cts_known) {
		/* the first look for this client is not a change */
		rd->cts_known = TRUE;
		rd->cts = cts;
		return;
	}
	if (cts == rd->cts && !(ipcr & UIPCR_COS))
		return;
	rd->cts = cts;
	rd->st_cts++;
	rd->pend_modem = TRUE;
}

static void
service_done(rdata_t *rd, udi_status_t st)
{
	const udi_ubit8_t *rx = rd->mem + M_RX;
	udi_boolean_t taking = rd->taking;
	udi_ubit8_t sr;
	unsigned n, i;

	rd->taking = FALSE;
	if (st != UDI_OK || mword(rd, M_GONE) != 0) {
		tx_sent(rd, 0);
		gone_now(rd);
		return;
	}
	sr = (udi_ubit8_t)mword(rd, M_SR);
	n = mword(rd, M_TXDONE);
	if (n == 0 && (sr & USR_TXEMP))
		rd->tx_busy = FALSE;
	tx_sent(rd, n);
	if (rd->child == C_BOUND) {
		n = mword(rd, M_RXN);
		for (i = 0; i < n && i < RXMAX; i++)
			received(rd, rx[2 * i], rx[2 * i + 1]);
		if (sr & USR_OE)
			overrun(rd, fifo_level(sr));
		if (!(sr & USR_RXRDY) || taking) {
			/* the FIFO is empty and the flag was reset */
			rd->oe_seen = FALSE;
			if (rd->oe_gap > 0)
				rd->pend_oe = TRUE;
			rd->oe_gap = 0;
		}
		cts_check(rd);
	}
	if (taking) {
		line_take(rd);
		rd->svc_due = TRUE;	/* for the mask */
		rd->tx_wait = FALSE;
	}
	rx_flush(rd);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->eng;

	(void)buf;
	(void)result;
	rd->eng = E_IDLE;
	if (was == E_PROBE) {
		probe_done(rd, st);
		return;
	}
	if (was == E_SERVICE)
		service_done(rd, st);
	else if (st != UDI_OK)
		gone_now(rd);
	ctrl_next(rd);
	eng_kick(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->svc_due = TRUE;
	rd->tx_wait = FALSE;
	eng_kick(rd);
	ctrl_next(rd);		/* a wait may be over */
}

/* ---- control requests ------------------------------------------------------- */

static udi_x_serial_ctrl_cb_t *
ctrl_take(ctrlq_t *q, int i)
{
	udi_x_serial_ctrl_cb_t *cb = q->cb[i];

	for (q->n--; i < q->n; i++)
		q->cb[i] = q->cb[i + 1];
	return cb;
}

static void
ctrl_fail_all(rdata_t *rd, ctrlq_t *q, udi_status_t st)
{
	while (q->n > 0)
		ctrl_ack(rd, ctrl_take(q, 0), st);
}

/* FLUSH, SEND_XCHAR and SET_MODEM do not wait for a DRAIN, BREAK or SET_LINE,
 * only for the register access that is under way. */
static void
immediate(rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	udi_ubit32_t what = cb->arg;

	if (cb->op == UDI_X_SERIAL_CTRL_SEND_XCHAR) {
		if (rd->x_len == XQ) {
			ctrl_ack(rd, cb, UDI_STAT_BUSY);
			return;
		}
		rd->xq[rd->x_len++] = (udi_ubit8_t)(what & rd->line.mask);
		ctrl_ack(rd, cb, UDI_OK);
		return;
	}
	if (cb->op == UDI_X_SERIAL_CTRL_SET_MODEM) {
		/* with RTS/CTS it is the hardware's */
		if ((cb->modem_mask & UDI_X_SERIAL_RTS) &&
		    !(rd->line.flow & UDI_X_SERIAL_FLOW_RTS_CTS)) {
			rd->rts = (cb->modem & UDI_X_SERIAL_RTS) != 0;
			rd->pending |= P_RTS;
		}
		ctrl_ack(rd, cb, UDI_OK);
		return;
	}
	if (what & UDI_X_SERIAL_FLUSH_TX) {
		tx_abort_all(rd, UDI_STAT_ABORTED);
		if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN) {
			cur_ack(rd, UDI_STAT_ABORTED);
			rd->svc_due = TRUE;	/* leads to the next one */
		}
	}
	ctrl_ack(rd, cb, UDI_OK);
	if (what & UDI_X_SERIAL_FLUSH_RX) {
		rd->r_head = rd->r_len = 0;
		rd->pend_oe = rd->pend_sw = rd->oe_seen = FALSE;
		rd->oe_gap = 0;
		throttle_check(rd);
		run(rd, E_RUN, L_RXFLUSH);
	}
}

static void
break_stop(rdata_t *rd)
{
	if (rd->break_timing) {
		rd->break_timing = FALSE;
		udi_timer_cancel(rd->break_gcb);
	}
}

static void
break_timer(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->break_timing = FALSE;	/* it only runs in K_BREAK_WAIT */
	rd->k = K_BREAK_OFF;
	ctrl_next(rd);
}

/* Start the next queued request, or move the current one along. */
static void
ctrl_next(rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_ubit32_t waited, limit;
	udi_status_t st;
	udi_time_t t;

	while (!rd->suspended && rd->child == C_BOUND) {
		if (rd->cur == NULL) {
			if (rd->ctrlq.n == 0)
				return;
			rd->cur = ctrl_take(&rd->ctrlq, 0);
			rd->k = K_NONE;
		}
		cb = rd->cur;
		if (rd->gone) {
			break_stop(rd);
			rd->breaking = FALSE;
			cur_ack(rd, UDI_STAT_NOT_RESPONDING);
			continue;
		}
		switch (rd->k) {
		case K_LINE_DRAIN:
			/* The format must not change within a character. A
			 * transmitter stopped by CTS never ends, so this has a
			 * limit. */
			if (rd->eng == E_SERVICE || (rd->tx_busy &&
			    rd->ticks - rd->k_t0 < LINE_WAIT))
				return;
			rd->k = K_WRITE;
			/* FALLTHROUGH */
		case K_WRITE:
			if (rd->eng != E_IDLE)
				return;		/* trans_done comes back */
			rd->k = K_DONE;
			rd->k_st = UDI_OK;
			rd->pending |= P_NEXT;
			eng_kick(rd);
			return;
		case K_DONE:
			if (rd->eng != E_IDLE ||
			    (rd->pending & (P_LINE | P_NEXT | P_BREAK)))
				return;
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE)
				cb->baud = rate(rd->clk, rd->line.divisor);
			cur_ack(rd, rd->k_st);
			continue;
		case K_BREAK_ON:
			if (rd->eng != E_IDLE)
				return;
			rd->breaking = TRUE;
			rd->k = K_BREAK_WAIT;
			rd->k_st = UDI_OK;
			t.seconds = cb->arg / 1000;
			t.nanoseconds = cb->arg % 1000 * 1000000UL;
			rd->break_timing = TRUE;
			udi_timer_start(break_timer, rd->break_gcb, t);
			rd->pending |= P_BREAK;
			eng_kick(rd);
			return;
		case K_BREAK_WAIT:
			return;
		case K_BREAK_OFF:
			if (rd->eng != E_IDLE)
				return;
			rd->breaking = FALSE;
			rd->k = K_DONE;
			rd->pending |= P_BREAK;
			eng_kick(rd);
			return;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (rd->tx_len == 0 && !rd->x_due &&
			    rd->x_len == 0 && !rd->tx_busy &&
			    rd->eng != E_SERVICE) {
				if (rd->k == K_BREAK_DRAIN)
					rd->k = K_BREAK_ON;
				else
					cur_ack(rd, UDI_OK);
				continue;
			}
			limit = rd->k == K_DRAIN ? cb->arg :
				UDI_X_SERIAL_BREAK_DRAIN_MS;
			waited = rd->ticks - rd->k_t0;
			/* the first tick may have come at once */
			if (limit == 0 || waited == 0 ||
			    (waited - 1) * TICK_MS < limit)
				return;
			cur_ack(rd, UDI_STAT_TIMEOUT);
			continue;
		default:
			break;
		}
		rd->k_t0 = rd->ticks;
		switch (cb->op) {
		case UDI_X_SERIAL_CTRL_SET_LINE:
			st = line_check(rd, cb);
			if (st != UDI_OK) {
				cur_ack(rd, st);
				continue;
			}
			rd->k = K_LINE_DRAIN;
			rd->svc_due = TRUE;
			continue;
		case UDI_X_SERIAL_CTRL_DRAIN:
			rd->k = K_DRAIN;
			rd->svc_due = TRUE;
			continue;
		case UDI_X_SERIAL_CTRL_BREAK:
			if (cb->arg < 1 || cb->arg > 10000) {
				cur_ack(rd, UDI_STAT_INVALID_STATE);
				continue;
			}
			rd->k = K_BREAK_DRAIN;
			rd->svc_due = TRUE;
			continue;
		default:
			cur_ack(rd, UDI_STAT_NOT_SUPPORTED);
			continue;
		}
	}
}

/* What the client's unbind cuts short, once the engine is idle. */
static void
unbind_cut(rdata_t *rd)
{
	break_stop(rd);
	rd->breaking = FALSE;
	rd->pending &= P_QUIET;
	tx_abort_all(rd, UDI_STAT_TERMINATED);
	ctrl_fail_all(rd, &rd->immq, UDI_STAT_TERMINATED);
	if (rd->cur != NULL)
		cur_ack(rd, UDI_STAT_TERMINATED);
	ctrl_fail_all(rd, &rd->ctrlq, UDI_STAT_TERMINATED);
	rd->x_due = FALSE;
	rd->x_len = 0;
}

static void
child_unbind_try(rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->n_rx_free < rd->n_rx || rd->eng != E_IDLE ||
	    rd->pending != 0)
		return;
	rd->child_unbind = NULL;
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
	rd->child = C_NONE;
	udi_x_serial_unbind_ack(cb);
	teardown_try(rd);
}

/* Start whatever is to be done with the registers, one trans at a time. */
static void
eng_kick(rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	udi_index_t label;

	if (rd->eng != E_IDLE || !rd->bound)
		return;
	if (rd->suspend_mgmt != NULL) {
		m = rd->suspend_mgmt;
		rd->suspend_mgmt = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
	if (rd->child == C_UNBINDING)
		unbind_cut(rd);
	if (rd->gone) {
		rd->svc_due = FALSE;
		ctrl_fail_all(rd, &rd->immq, UDI_STAT_NOT_RESPONDING);
	}
	if (rd->gone || rd->suspended) {
		/* RESUME writes every register, from rd->line */
		if (rd->pending & P_NEXT)
			line_take(rd);
		rd->pending = 0;
	} else {
		while (rd->immq.n > 0 && rd->eng == E_IDLE)
			immediate(rd, ctrl_take(&rd->immq, 0));
		if (rd->eng != E_IDLE)
			return;
		if (rd->pending != 0) {
			if (rd->pending & P_QUIET) {
				label = L_QUIET;
				rd->pending = 0;
			} else if (rd->pending & P_LINE) {
				label = L_LINE;
				rd->pending &= P_NEXT;
				line_mem(rd, &rd->line);
				rd->svc_due = TRUE;	/* unmasks TxRDY */
				rd->tx_wait = FALSE;
			} else if (rd->pending & P_NEXT) {
				rd->pending &= ~(unsigned)P_NEXT;
				service_next(rd);
				return;
			} else if (rd->pending & P_BREAK) {
				label = L_BREAK;
				rd->pending &= ~(unsigned)P_BREAK;
				mset(rd, M_BREAK, rd->breaking ?
				     UCR_START_BREAK : UCR_STOP_BREAK);
			} else {
				label = L_RTS;
				rd->pending = 0;
				mset(rd, M_RTS, rd->rts);
			}
			run(rd, E_RUN, label);
			return;
		}
		/*
		 * Data starts a service unless a batch was offered already.
		 * Then TxRDY or the tick does. A trans may complete within the
		 * call, so this would otherwise send the whole queue in one
		 * go, or spin while the transmitter is full.
		 */
		if (rd->svc_due || (!rd->tx_wait && (prio_ready(rd) ||
		    (rd->tx_len > 0 && tx_allowed(rd))))) {
			service(rd);
			return;
		}
	}
	child_unbind_try(rd);
	teardown_try(rd);
}

/*
 * udi_channel_op_abort of a ctrl_req or tx_req: what waits is taken out and
 * answered ABORTED. A break is cut short. A SET_LINE under way, or a tx_req of
 * which bytes are sent or being sent, finishes.
 */
static void
op_abort(rdata_t *rd, udi_cb_t *orig)
{
	udi_x_serial_data_cb_t *d;
	ctrlq_t *q;
	unsigned before = 0;
	int i, j;

	if (rd->cur != NULL && UDI_GCB(rd->cur) == orig) {
		if (rd->k == K_DRAIN || rd->k == K_BREAK_DRAIN) {
			cur_ack(rd, UDI_STAT_ABORTED);
		} else if (rd->k == K_BREAK_WAIT) {
			break_stop(rd);
			rd->k = K_BREAK_OFF;
			rd->k_st = UDI_STAT_ABORTED;
		}
		ctrl_next(rd);
		eng_kick(rd);
		return;
	}
	for (q = &rd->ctrlq; q != NULL; q = q == &rd->ctrlq ? &rd->immq : NULL)
		for (i = 0; i < q->n; i++)
			if (UDI_GCB(q->cb[i]) == orig) {
				ctrl_ack(rd, ctrl_take(q, i),
					 UDI_STAT_ABORTED);
				return;
			}
	for (i = 0; i < rd->tx_len; i++) {
		d = rd->txq[(rd->tx_head + i) % TXQ];
		if (UDI_GCB(d) != orig) {
			before += d->count - (i == 0 ? rd->tx_off : 0);
			continue;
		}
		if ((i == 0 && rd->tx_off > 0) || before < rd->b_q)
			return;
		for (j = i; j + 1 < rd->tx_len; j++)
			rd->txq[(rd->tx_head + j) % TXQ] =
				rd->txq[(rd->tx_head + j + 1) % TXQ];
		rd->tx_len--;
		d->count = 0;
		tx_ack(rd, d, UDI_STAT_ABORTED);
		return;
	}
}

/* ---- interrupts ------------------------------------------------------------- */

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);		/* masked in UIMR until the service */
	rd->svc_due = TRUE;
	rd->tx_wait = FALSE;
	eng_kick(rd);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider --------------------------------------------------- */

static void
abort_stop(rdata_t *rd)
{
	if (rd->abort_timing) {
		rd->abort_timing = FALSE;
		udi_timer_cancel(rd->abort_gcb);
	}
	rd->n_abort = 0;
}

static void
abort_timer(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->abort_timing = FALSE;
	while (rd->n_abort > 0 && rd->child == C_BOUND)
		op_abort(rd, rd->abort_orig[--rd->n_abort]);
	rd->n_abort = 0;
}

static void
free_ctrls(ctrlq_t *q)
{
	while (q->n > 0)
		udi_cb_free(UDI_GCB(ctrl_take(q, 0)));
}

/*
 * The client went without an unbind_req. There is nobody to answer, so the cbs
 * we hold are freed. Our rx cbs that it held went with its region.
 */
static void
child_closed(rdata_t *rd)
{
	if (rd->child == C_NONE)
		return;
	abort_stop(rd);
	while (rd->tx_len > 0)
		udi_cb_free(UDI_GCB(tx_pop(rd)));
	rd->b_x = rd->b_q = 0;
	rd->x_due = FALSE;
	rd->x_len = 0;
	free_ctrls(&rd->immq);
	free_ctrls(&rd->ctrlq);
	if (rd->cur != NULL)
		udi_cb_free(UDI_GCB(rd->cur));
	rd->cur = NULL;
	rd->k = K_NONE;
	break_stop(rd);
	rd->breaking = FALSE;
	if (rd->child == C_BINDING) {
		rd->child = C_NONE;	/* rx_got does the rest */
		return;
	}
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
	if (rd->child_unbind != NULL)
		udi_cb_free(UDI_GCB(rd->child_unbind));
	rd->child_unbind = NULL;
	rd->child = C_NONE;
	rd->pending = P_QUIET;
	eng_kick(rd);
}

/*
 * An op_abort is acted on 1 ms later. The environment breaks if the aborted
 * request is completed within the event (see drivers/udi_uart16550).
 */
static void
ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch != NULL ? ch->rd : NULL;
	udi_time_t t;

	if (rd == NULL) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	if (cb->event == UDI_CHANNEL_CLOSED &&
	    UDI_GCB(cb)->channel == rd->child_chan) {
		child_closed(rd);
		teardown_try(rd);
	} else if (cb->event == UDI_CHANNEL_OP_ABORTED &&
		   rd->child == C_BOUND) {
		if (rd->n_abort < ABORTQ)
			rd->abort_orig[rd->n_abort++] = cb->params.orig_cb;
		if (!rd->abort_timing) {
			t.seconds = 0;
			t.nanoseconds = 1000000UL;
			rd->abort_timing = TRUE;
			udi_timer_start(abort_timer, rd->abort_gcb, t);
		}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

/* The rx cbs come first, then the line as the metalanguage defines it. */
static void
rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	chan_t *ch = gcb->context;
	rdata_t *rd = ch->rd;
	udi_x_serial_bind_cb_t *b = UDI_MCB(gcb, udi_x_serial_bind_cb_t);
	udi_x_serial_ctrl_cb_t line;

	if (new_cb != NULL) {
		new_cb->context = ch;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->child == C_NONE) {
		/* the client went meanwhile */
		while (rd->n_rx_free > 0)
			udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
		rd->n_rx = 0;
		udi_cb_free(gcb);
		teardown_try(rd);
		return;
	}
	if (rd->n_rx < N_RX) {
		udi_cb_alloc(rx_got, gcb, CB_RX, rd->child_chan);
		return;
	}
	udi_memset(&line, 0, sizeof line);
	line.baud = 9600;
	line.data_bits = 8;
	(void)line_check(rd, &line);	/* the bind made sure of the clock */
	rd->line = rd->next;
	rd->peer_xoff = rd->throttled = rd->x_due = FALSE;
	rd->x_len = 0;
	rd->r_head = rd->r_len = 0;
	rd->pend_oe = rd->pend_sw = rd->pend_gone = rd->pend_lost = FALSE;
	rd->pend_modem = rd->oe_seen = FALSE;
	rd->oe_gap = 0;
	rd->rts = TRUE;
	rd->cts = rd->cts_known = FALSE;
	rd->breaking = FALSE;
	rd->st_rx = rd->st_tx = rd->st_oe = rd->st_sw = 0;
	rd->st_pe = rd->st_fe = rd->st_brk = rd->st_cts = 0;
	rd->child = C_BOUND;
	rd->pending = P_LINE;

	b->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
	b->max_req = TXQ;
	b->n_ind = N_RX;
	b->instance_flags = 0;
	b->kind = UDI_X_SERIAL_KIND_UART;
	b->type = UDI_X_SERIAL_TYPE_OTHER;
	/* no CAP_MODEM: RTS and CTS are the only modem lines */
	b->caps = UDI_X_SERIAL_CAP_XON_XOFF | UDI_X_SERIAL_CAP_ERR_PRECISE |
		UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_BREAK;
	b->fifo_size = 1;
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = rate(rd->clk, DIVISOR_MIN);
	b->min_baud = rate(rd->clk, DIVISOR_MAX) + 1;
	udi_x_serial_bind_ack(b, UDI_OK);
	eng_kick(rd);
}

static void
ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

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
	rd->n_rx = rd->n_rx_free = 0;
	rx_got(UDI_GCB(cb), NULL);
}

/* The receiver, the interrupts and RTS go off. The transmitter stays on for what
 * it still holds. */
static void
ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	if (rd->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	abort_stop(rd);
	rd->pending |= P_QUIET;
	eng_kick(rd);
}

static void
ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;
	ctrlq_t *q = &rd->ctrlq;

	if (rd->child != C_BOUND) {
		ctrl_ack(rd, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->gone) {
		ctrl_ack(rd, cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_GET_MODEM:
		ctrl_ack(rd, cb, UDI_OK);
		return;
	case UDI_X_SERIAL_CTRL_SET_MODEM:
	case UDI_X_SERIAL_CTRL_FLUSH:
	case UDI_X_SERIAL_CTRL_SEND_XCHAR:
		q = &rd->immq;
		break;
	default:
		break;
	}
	if (q->n == CTRLQ) {
		ctrl_ack(rd, cb, UDI_STAT_BUSY);
		return;
	}
	q->cb[q->n++] = cb;
	ctrl_next(rd);
	eng_kick(rd);
}

static void
ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->tx_len == TXQ)
		st = UDI_STAT_BUSY;
	else if (cb->count > 0 || rd->tx_len > 0) {
		rd->txq[(rd->tx_head + rd->tx_len) % TXQ] = cb;
		rd->tx_len++;
		eng_kick(rd);
		return;
	}
	cb->count = 0;
	tx_ack(rd, cb, st);
}

static void
ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	if (rd->n_rx_free == N_RX) {
		udi_cb_free(UDI_GCB(cb));
		return;
	}
	rd->rx_free[rd->n_rx_free++] = cb;
	rx_flush(rd);
	eng_kick(rd);
}

static void
ser_info_req(udi_x_serial_info_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	cb->overruns = rd->st_oe;
	cb->sw_overruns = rd->st_sw;
	cb->parity_errs = rd->st_pe;
	cb->framing_errs = rd->st_fe;
	cb->breaks = rd->st_brk;
	cb->cts = rd->st_cts;
	cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, rd->child == C_BOUND ? UDI_OK :
			      UDI_STAT_INVALID_STATE);
}

/* ---- binding to the bus ------------------------------------------------------ */

/* The management agent unbinds a device that fails, and that frees
 * everything. */
static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
event_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = rd;
		udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
		rd->n_event++;
	}
	if (rd->intr_attached && rd->n_event < N_EVENT) {
		udi_cb_alloc(event_got, gcb, CB_INTR_EVENT, rd->intr_chan);
		return;
	}
	t.seconds = 0;
	t.nanoseconds = TICK_MS * 1000000UL;
	rd->tick_on = TRUE;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->bound = TRUE;
	bind_done(rd, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->n_event = 0;
	if (st == UDI_OK) {
		rd->intr_attached = TRUE;
		rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge's until the detach */
	} else {
		say(rd, UDI_LOG_WARNING, 207, st, TICK_MS, 0);
	}
	event_got(UDI_GCB(rd->bound_cb), NULL);
}

static void
attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
intr_chan_got(udi_cb_t *gcb, udi_channel_t ch)
{
	rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(attach_got, gcb, CB_INTR, UDI_GCB(rd->bus)->channel);
}

static void
probe_done(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t isr = mword(rd, M_ISR), mr1 = mword(rd, M_ECHO1),
		mr2 = mword(rd, M_ECHO2);

	if (st != UDI_OK || (isr & UISR_RSVD) || mr1 != TEST_UMR1 ||
	    mr2 != TEST_UMR2) {
		say(rd, UDI_LOG_ERROR, 201, isr, mr1, mr2);
		bind_done(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	say(rd, UDI_LOG_INFORMATION, 200, rd->clk, 0, 0);
	udi_channel_spawn(intr_chan_got, UDI_GCB(rd->bound_cb),
			  UDI_GCB(rd->bound_cb)->channel, 0, OPS_IRQ, rd);
}

static void
gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->tick_gcb == NULL)
		rd->tick_gcb = new_cb;
	else if (rd->abort_gcb == NULL)
		rd->abort_gcb = new_cb;
	else
		rd->break_gcb = new_cb;
	if (rd->break_gcb == NULL)
		udi_cb_alloc(gcb_got, gcb, CB_GCB, UDI_NULL_CHANNEL);
	else
		run(rd, E_PROBE, L_PROBE);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;		/* zeroed */
	udi_cb_alloc(gcb_got, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (rd->pio == UDI_NULL_PIO_HANDLE) {
		rd->pio = h;
		/* the same serialization domain: both write UIMR */
		udi_pio_map(pio_got, gcb, REGSET, 0, REGS_LEN, isr_list,
			    NELEM(isr_list),
			    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	rd->isr = h;
	udi_mem_alloc(mem_got, gcb, MEMSIZE, UDI_MEM_MOVABLE);
}

static const char *const plat_attr[] = {
	"plat_clock_frequency", "plat_reg0_size", "plat_reg_io_width",
	"plat_reg_shift"
};

static void
attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	if (rd->init_i >= 0)
		rd->attr[rd->init_i] = type == UDI_ATTR_UBIT32 && len == 4 ?
			UDI_ATTR32_GET(rd->attr_buf) : 0;
	if (++rd->init_i < (int)NELEM(plat_attr)) {
		udi_instance_attr_get(attr_got, gcb, plat_attr[rd->init_i], 0,
				      rd->attr_buf, sizeof (rd->attr_buf));
		return;
	}
	rd->clk = rd->attr[0];
	if (divisor(rd->clk, 9600) == 0)	/* every client starts there */
		say(rd, UDI_LOG_ERROR, 203, rd->clk, 0, 0);
	else if (rd->attr[1] != 0 && rd->attr[1] < REGS_LEN)
		say(rd, UDI_LOG_ERROR, 202, rd->attr[1], REGS_LEN, 0);
	else if (rd->attr[2] > 1 || (rd->attr[3] != 0 && rd->attr[3] != 2))
		say(rd, UDI_LOG_ERROR, 204, rd->attr[2], rd->attr[3], 0);
	else {
		udi_pio_map(pio_got, gcb, REGSET, 0, REGS_LEN, reg_list,
			    NELEM(reg_list),
			    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	bind_done(rd, UDI_STAT_CANNOT_BIND);
}

static void
log_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->log_gcb = new_cb;
	rd->init_i = -1;
	attr_got(gcb, UDI_ATTR_NONE, 0);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->bus = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(rd->bus);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		rd->bus = NULL;		/* there is nothing to unbind from */
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, st);
		return;
	}
	udi_dma_constraints_free(constraints);
	udi_cb_alloc(log_got, UDI_GCB(rd->bound_cb), CB_GCB, UDI_NULL_CHANNEL);
}

/* ---- unbinding from it -------------------------------------------------------- */

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	rd->leaving = FALSE;
	teardown_try(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/* Called whenever something ends that an unbind may wait for. */
static void
teardown_try(rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->leaving || rd->child != C_NONE ||
	    rd->eng != E_IDLE || rd->pending != 0)
		return;
	if (rd->tick_on) {
		rd->tick_on = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
	if (rd->intr_attached) {
		rd->leaving = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, CB_DETACH,
			     UDI_GCB(rd->bus)->channel);
		return;
	}
	if (rd->log_busy)
		return;		/* log_done comes back */
	rd->leaving = TRUE;
	rd->bound = FALSE;
	udi_bus_unbind_req(rd->bus);
}

static void
free_gcb(udi_cb_t **gcb)
{
	if (*gcb != NULL)
		udi_cb_free(*gcb);
	*gcb = NULL;
}

/* After a bind that failed, some of these do not exist. */
static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	if (rd->intr_chan != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	udi_pio_unmap(rd->pio);
	udi_pio_unmap(rd->isr);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	free_gcb(&rd->io_gcb);
	free_gcb(&rd->tick_gcb);
	free_gcb(&rd->abort_gcb);
	free_gcb(&rd->break_gcb);
	free_gcb(&rd->log_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus = NULL;
	rd->unbind_mgmt = NULL;
	rd->leaving = FALSE;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management --------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr_string(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enumerated = FALSE;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enumerated || !rd->bound) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		rd->enumerated = TRUE;
		attr_string(&cb->attr_list[0], "identifier", "mcfuart");
		attr_string(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SER);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* RESUME, or UNBIND while suspended */
static void
wake(rdata_t *rd)
{
	udi_time_t t;

	rd->suspended = FALSE;
	if (!rd->gone)
		rd->pending |= P_QUIET;	/* unless RESUME finds the client */
	if (rd->tick_held) {
		rd->tick_held = FALSE;
		rd->tick_on = TRUE;
		t.seconds = 0;
		t.nanoseconds = TICK_MS * 1000000UL;
		udi_timer_start_repeating(tick, rd->tick_gcb, t);
	}
}

/*
 * SUSPEND holds the transmitter, the requests and the receive indications.
 * RESUME writes the registers from the driver's copy, as the device may have
 * lost them.
 */
static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		if (!rd->bound || rd->suspended)
			break;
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
		if (!rd->suspended)
			break;
		wake(rd);
		rd->k_t0 = rd->ticks;	/* no tick ran meanwhile */
		rd->tx_busy = FALSE;	/* what was in the shifter is gone */
		if (rd->child == C_BOUND) {
			rd->pend_lost = TRUE;
			rd->oe_seen = FALSE;
			rd->oe_gap = 0;
			rd->pending = P_LINE;
		}
		udi_devmgmt_ack(cb, 0, UDI_OK);
		eng_kick(rd);
		ctrl_next(rd);
		rx_flush(rd);
		eng_kick(rd);
		return;
	case UDI_DMGMT_UNBIND:
		if (rd->unbind_mgmt != NULL || rd->bus == NULL)
			break;
		if (rd->suspended)
			wake(rd);
		rd->unbind_mgmt = cb;
		child_closed(rd);	/* children unbind first, normally */
		eng_kick(rd);
		teardown_try(rd);
		return;
	default:
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init --------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};

static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};

static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};

static udi_x_serial_provider_ops_t ser_ops = {
	ser_channel_event_ind, ser_bind_req, ser_unbind_req, ser_ctrl_req,
	ser_tx_req, ser_rx_res, ser_info_req
};

static udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0,
	2,			/* enumeration attributes */
	sizeof (rdata_t), 0, 0
};

static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_SER, META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&ser_ops, op_flags },
	{ OPS_IRQ, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};

static udi_cb_init_t cb_init_list[] = {
	{ CB_GCB, 0, 0, 0, 0, NULL },
	{ CB_RX, META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ CB_INTR, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
