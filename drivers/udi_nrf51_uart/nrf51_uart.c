/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_nrf51_uart/nrf51_uart.c -- UDI driver for the UART of Nordic's
 * nRF51, a udi_x_serial provider on the platform bus. See PROVENANCE.md. Strict
 * ISO C90, one region.
 *
 * The UART receives into a FIFO of 6 bytes and sends one at a time. An event is
 * a register that becomes 1 and that software clears. RXDRDY says that RXD holds
 * the next byte and is cleared before that is read. TXDRDY says that the byte
 * written to TXD has been sent, and only then may the next be written: so the
 * driver has to remember whether there is one (tx_busy).
 *
 * One trans runs at a time, on io_gcb. The interrupt's preprocessing masks the
 * UART and passes the event on. The service trans then empties the FIFO, sends
 * what it can and unmasks what is wanted. While a client is bound a tick of
 * NU_TICK_MS runs the same service, for lost interrupts, for the time limits,
 * and for a platform without the interrupt.
 *
 * When the ring is full the driver leaves bytes in the FIFO. With RTS/CTS the
 * hardware then stops the far end. Without, it loses what does not fit, and
 * reports an overrun.
 *
 * The device is gone when bits of ENABLE read as ones that do not exist.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_SERIAL_VERSION
#define UDI_X_SERIAL_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>

#define NU_META_BUS	1
#define NU_META_SER	2

#define NU_OPS_BUS	1
#define NU_OPS_SER	2
#define NU_OPS_INTR	3

#define NU_CB_BUS_BIND		1
#define NU_CB_INTR_ATTACH	2
#define NU_CB_INTR_EVENT	3
#define NU_CB_INTR_DETACH	4
#define NU_CB_GCB		5
#define NU_CB_RX		6

#define NU_N_EVENT	4	/* interrupt event cbs */
#define NU_N_RX		4	/* rx cbs we own */
#define NU_TXQ		32	/* tx_reqs outstanding (max_req) */
#define NU_RING		1024	/* receive buffer */
#define NU_RXMAX	32	/* bytes taken per service */
#define NU_TXMAX	32	/* bytes offered per service */
#define NU_TICK_MS	20
#define NU_LINE_WAIT	25	/* ticks that SET_LINE waits for the last byte */

/* ---- the hardware -------------------------------------------------------- */

#define NU_FIFO		6	/* of the receiver */

/* tasks: a 1 starts them */
#define STARTRX		0x000
#define STOPRX		0x004
#define STARTTX		0x008
#define STOPTX		0x00C
/* events */
#define CTS		0x100
#define NCTS		0x104
#define RXDRDY		0x108
#define TXDRDY		0x11C
#define ERROR		0x124
#define RXTO		0x144

#define INTEN		0x300
#define  IE_RX		0x004
#define  IE_TX		0x080
#define  IE_ERROR	0x200
#define ERRORSRC	0x480	/* a 1 clears */
#define  E_OVERRUN	1
#define  E_PARITY	2
#define  E_FRAMING	4
#define  E_BREAK	8
#define  E_ALL		15
#define ENABLE		0x500
#define  OFF		0
#define  ON		4
/* pin numbers. They may only change while the UART is off. */
#define PSELRTS		0x508
#define PSELTXD		0x50C
#define PSELCTS		0x510
#define PSELRXD		0x514
#define  NO_PIN		0xFFFFFFFFUL
#define  PINS		32
#define RXD		0x518
#define TXD		0x51C
#define BAUDRATE	0x524
#define CONFIG		0x56C
#define  HWFC		0x01	/* RTS and CTS */
#define  EVEN_PARITY	0x0E
#define REGS_LEN	0x570

/* Chapter 29.11 has a value for each of these rates and no rule for others. */
static const struct {
	udi_ubit32_t	baud, value;
} rates[] = {
	{ 1200, 0x0004F000UL }, { 2400, 0x0009D000UL }, { 4800, 0x0013B000UL },
	{ 9600, 0x00275000UL }, { 14400, 0x003B0000UL }, { 19200, 0x004EA000UL },
	{ 28800, 0x0075F000UL }, { 38400, 0x009D5000UL }, { 57600, 0x00EBF000UL },
	{ 76800, 0x013A9000UL }, { 115200, 0x01D7E000UL }, { 230400, 0x03AFB000UL },
	{ 250000, 0x04000000UL }, { 460800, 0x075F7000UL }, { 921600, 0x0EBEDFA4UL },
	{ 1000000, 0x10000000UL }
};
#define N_RATES		(sizeof (rates) / sizeof ((rates)[0]))
#define FIRST_RATE	3

/* pins in the order of the registers */
enum { P_RTS, P_TXD, P_CTS, P_RXD, N_PINS };

/* trans memory: 32-bit words in native order, then bytes */
#define M_IE		0
#define M_TXIE		4	/* also this while a byte is being sent */
#define M_CONFIG	8
#define M_BAUD		12
#define M_CLEAR		16	/* bytes to throw away first */
#define M_TXN		20	/* bytes at M_TX */
#define M_RXROOM	24	/* bytes wanted at M_RX */
#define M_BUSY		28	/* a byte is being sent: in and out */
#define M_TXDONE	32	/* results */
#define M_RXN		36
#define M_ERRORS	40	/* ERRORSRC */
#define M_SETPINS	44	/* PROBE: write the pins first */
#define M_PIN		48	/* N_PINS words */
#define M_TX		64
#define M_RX		(M_TX + NU_TXMAX)
#define M_SIZE		(M_RX + NU_RXMAX)

/* what a trans returns */
#define DONE		0
#define GONE		1

/* ---- PIO ----------------------------------------------------------------- */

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
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define OR(r, rs)	{ UDI_PIO_OR + (r), B4, (rs) }
#define INC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 1 }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define XOR(r, rs)	{ UDI_PIO_XOR + (r), B4, (rs) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define END		ENDI(DONE)
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* r = word at off, word at off = r, both through R6 */
#define LDM(r, off)	IMM(R6, off), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, off), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define WRM(reg, off)	LDM(R3, off), OUT(R3, reg)

#define L_SERVICE	1
#define L_LINE		2
#define L_PROBE		3
#define L_CLOSE		4
#define L_OPEN		5

/* Is it there? ENABLE has three bits. Do not compare it with ON: QEMU's always
 * reads as 0. */
#define CHECK(r)	IN(r, ENABLE), SHR(r, 3), SKIPZ(r), ENDI(GONE)

static udi_pio_trans_t nu_list[] = {
	/*
	 * Collect the errors, throw away up to M_CLEAR bytes, take up to
	 * M_RXROOM, send up to M_TXN, set INTEN. R7 is M_BUSY.
	 */
	LABEL(L_SERVICE),
	CHECK(R1),
	IMM(R2, 0),
	IN(R1, ERROR), SKIPNZ(R1), BR(10),
	OUTI(ERROR, 0),
	IN(R2, ERRORSRC), OUT(R2, ERRORSRC),
	LABEL(10),
	STM(R2, M_ERRORS),
	LDM(R5, M_CLEAR),
	LABEL(11),
	SKIPNZ(R5), BR(12),
	IN(R1, RXDRDY), SKIPNZ(R1), BR(12),
	OUTI(RXDRDY, 0),
	IN(R1, RXD),
	DEC(R5),
	BR(11),
	LABEL(12),
	IMM(R4, 0),
	LDM(R5, M_RXROOM),
	IMM(R0, M_RX),
	LABEL(13),
	SKIPNZ(R5), BR(14),
	IN(R1, RXDRDY), SKIPNZ(R1), BR(14),
	OUTI(RXDRDY, 0),			/* before the read of RXD */
	IN(R1, RXD),
	{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B1, R1 },
	INC(R0), INC(R4), DEC(R5),
	BR(13),
	LABEL(14),
	STM(R4, M_RXN),
	IMM(R4, 0),
	LDM(R5, M_TXN),
	LDM(R7, M_BUSY),
	IMM(R0, M_TX),
	LABEL(15),
	SKIPNZ(R7), BR(16),
	IN(R1, TXDRDY), SKIPNZ(R1), BR(17),
	OUTI(TXDRDY, 0),
	IMM(R7, 0),
	LABEL(16),
	SKIPNZ(R5), BR(17),
	IMM(R3, 0),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, R3 },
	OUT(R3, TXD),
	IMM(R7, 1),
	INC(R0), INC(R4), DEC(R5),
	BR(15),
	LABEL(17),
	STM(R4, M_TXDONE),
	STM(R7, M_BUSY),
	LDM(R1, M_IE), LDM(R2, M_TXIE),
	SKIPZ(R7), OR(R1, R2),
	OUT(R1, INTEN),
	END,

	/* A new client. What the FIFO holds is not for it. */
	LABEL(L_OPEN),
	CHECK(R1),
	OUTI(STARTRX, 1), OUTI(STARTTX, 1),
	IMM(R5, NU_FIFO),
	LABEL(20),
	IN(R1, RXDRDY), SKIPNZ(R1), BR(21),
	OUTI(RXDRDY, 0),
	IN(R1, RXD),
	DEC(R5), SKIPZ(R5), BR(20),
	LABEL(21),
	OUTI(ERROR, 0), OUTI(ERRORSRC, E_ALL),
	/* FALLTHROUGH */
	LABEL(L_LINE),
	CHECK(R1),
	WRM(BAUDRATE, M_BAUD),
	WRM(CONFIG, M_CONFIG),
	WRM(INTEN, M_IE),
	END,

	/*
	 * The client leaves. A byte may still be on its way, so do not stop the
	 * transmitter.
	 */
	LABEL(L_CLOSE),
	OUTI(INTEN, 0), OUTI(STOPRX, 1),
	END,

	/*
	 * Is it there? Firmware may be using it for its messages. Give its last
	 * byte the time that it takes at 9600 baud.
	 */
	LABEL(L_PROBE),
	IN(R1, ENABLE), SKIPNZ(R1), BR(41),
	ADDI(R1, 0x10000L - ON), SKIPZ(R1), ENDI(GONE),
	IMM(R5, 12),
	LABEL(40),
	IN(R1, TXDRDY), SKIPZ(R1), BR(41),
	DELAY(100),
	DEC(R5), SKIPZ(R5), BR(40),
	LABEL(41),
	OUTI(INTEN, 0), OUTI(STOPTX, 1), OUTI(STOPRX, 1), OUTI(ENABLE, OFF),
	LDM(R1, M_SETPINS), SKIPNZ(R1), BR(42),
	WRM(PSELRTS, M_PIN + 4 * P_RTS), WRM(PSELTXD, M_PIN + 4 * P_TXD),
	WRM(PSELCTS, M_PIN + 4 * P_CTS), WRM(PSELRXD, M_PIN + 4 * P_RXD),
	LABEL(42),
	OUTI(ENABLE, ON),
	CHECK(R1),
	WRM(BAUDRATE, M_BAUD), IN(R1, BAUDRATE), XOR(R1, R3),
	SKIPZ(R1), ENDI(GONE),
	OUTI(CTS, 0), OUTI(NCTS, 0), OUTI(RXDRDY, 0), OUTI(TXDRDY, 0),
	OUTI(ERROR, 0), OUTI(RXTO, 0), OUTI(ERRORSRC, E_ALL),
	IN(R1, PSELRTS), STM(R1, M_PIN + 4 * P_RTS),
	IN(R1, PSELTXD), STM(R1, M_PIN + 4 * P_TXD),
	IN(R1, PSELCTS), STM(R1, M_PIN + 4 * P_CTS),
	IN(R1, PSELRXD), STM(R1, M_PIN + 4 * P_RXD),
	END
};

/* Interrupt preprocessing: is there an event that is enabled? */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END,
	LABEL(1), LABEL(2), LABEL(3),
	IN(R1, INTEN),
	IMM(R2, 0),
	MOV(R0, R1), ANDI(R0, IE_RX), SKIPZ(R0), IN(R0, RXDRDY), OR(R2, R0),
	MOV(R0, R1), ANDI(R0, IE_TX), SKIPZ(R0), IN(R0, TXDRDY), OR(R2, R0),
	MOV(R0, R1), ANDI(R0, IE_ERROR), SKIPZ(R0), IN(R0, ERROR), OR(R2, R0),
	SKIPNZ(R2), BR(9),
	OUTI(INTEN, 0),
	END,
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state --------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} nu_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* the control request in cur; K_LAST: it is over when the trans is */
enum { K_NONE, K_SETTLE, K_LAST, K_DRAIN };

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bind_event;
	udi_bus_bind_cb_t *bus_cb;
	udi_pio_handle_t pio, isr;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tick_gcb;
	udi_channel_t	intr_chan;
	udi_boolean_t	attached, detaching;
	int		step;
	udi_boolean_t	set_pins, rts_cts;
	udi_ubit32_t	pin[N_PINS];
	udi_ubit8_t	attr[64];
	udi_boolean_t	running;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_enumerate_cb_t *enum_new;

	/* the engine */
	int		label;		/* the trans that runs, 0 if none */
	udi_boolean_t	due;		/* a service is wanted */
	udi_boolean_t	gone;
	udi_ubit8_t	clear, clearing; /* UDI_X_SERIAL_FLUSH_*: wanted, and
					    being done */
	udi_boolean_t	ticking;
	udi_ubit32_t	ticks;

	/* the line */
	udi_ubit32_t	rate, config;	/* for BAUDRATE and CONFIG */
	udi_ubit8_t	flow, xon, xoff;
	unsigned	high, low;	/* ring levels for XOFF and XON, or RTS */
	udi_boolean_t	throttled;	/* the far end is to wait */
	udi_boolean_t	held;		/* the far end did */

	/* child */
	int		child;
	udi_channel_t	child_chan;
	udi_x_serial_bind_cb_t *child_cb;	/* bind or unbind request */
	udi_boolean_t	closed;		/* C_UNBINDING: the UART is off */

	/* receive */
	udi_ubit8_t	ring[NU_RING];
	udi_ubit8_t	ringf[NU_RING];	/* flags, UDI_X_SERIAL_RX_* */
	unsigned	r_head, r_len;
	udi_ubit8_t	rx_flags;	/* for the next byte in the ring */
	udi_boolean_t	pend_gone;
	udi_x_serial_data_cb_t *rx_free[NU_N_RX];
	int		n_rx, n_rx_free;

	/* transmit */
	udi_x_serial_data_cb_t *txq[NU_TXQ];
	int		t_head, t_n;
	unsigned	t_off;		/* bytes sent of the first one */
	int		t_flush;	/* the first so many are to be aborted */
	udi_ubit8_t	flow_char;	/* XON or XOFF to send, 0 if none */
	udi_boolean_t	batch_flow;	/* the batch begins with it */
	udi_boolean_t	tx_wait;	/* for the interrupt after a batch */
	udi_boolean_t	tx_busy;	/* a byte is being sent */
	udi_boolean_t	tx_idle;	/* none was at the end of a service */

	/* control */
	udi_x_serial_ctrl_cb_t *ctrlq[UDI_X_SERIAL_CTRL_MAX];
	int		c_head, c_n;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;
	udi_ubit32_t	k_ticks;	/* when it began to wait */
	udi_x_serial_ctrl_cb_t *flushq[UDI_X_SERIAL_CTRL_MAX];
	int		f_n, f_run;	/* f_run: the service will do them */

	/* since the client's bind */
	udi_ubit32_t	st_rx, st_tx, st_overrun, st_parity, st_framing, st_break;
} nu_rdata_t;

#define CHAN_RD(cb)	((nu_rdata_t *)((nu_chan_t *)UDI_GCB(cb)->context)->rdata)

static void kick(nu_rdata_t *rd);
static void ctrl_step(nu_rdata_t *rd);
static void bind_probed(nu_rdata_t *rd, udi_boolean_t there);
static void child_bind_done(nu_rdata_t *rd);
static void child_close(nu_rdata_t *rd);
static void teardown_try(nu_rdata_t *rd);

static udi_ubit32_t
get(nu_rdata_t *rd, unsigned off)
{
	return *(udi_ubit32_t *)(void *)(rd->mem + off);
}

static void
put(nu_rdata_t *rd, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(rd->mem + off) = v;
}

/* ---- transmit ------------------------------------------------------------ */

static void
tx_ack_first(nu_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_data_cb_t *cb = rd->txq[rd->t_head];

	cb->count = (udi_ubit8_t)rd->t_off;
	rd->t_off = 0;
	rd->t_head = (rd->t_head + 1) % NU_TXQ;
	rd->t_n--;
	if (rd->t_flush > 0)
		rd->t_flush--;
	udi_x_serial_tx_ack(cb, st);
}

/* may the client's data go out? */
static udi_boolean_t
tx_open(nu_rdata_t *rd)
{
	return rd->child == C_BOUND && !rd->held && rd->t_flush == 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN);
}

static udi_boolean_t
flow_char_open(nu_rdata_t *rd)
{
	return rd->child == C_BOUND && rd->flow_char != 0 &&
		(rd->k == K_NONE || rd->k == K_DRAIN);
}

/* copy what goes out next, and say how much */
static unsigned
tx_batch(nu_rdata_t *rd)
{
	udi_ubit8_t *to = rd->mem + M_TX;
	unsigned n = 0, off = rd->t_off, k;
	int i;

	rd->batch_flow = flow_char_open(rd);
	if (rd->batch_flow)
		to[n++] = rd->flow_char;
	if (!tx_open(rd))
		return n;
	for (i = 0; i < rd->t_n && n < NU_TXMAX; i++, off = 0) {
		udi_x_serial_data_cb_t *cb = rd->txq[(rd->t_head + i) % NU_TXQ];

		k = cb->count - off;
		if (k > NU_TXMAX - n)
			k = NU_TXMAX - n;
		udi_memcpy(to + n, cb->data + off, k);
		n += k;
	}
	return n;
}

/* the UART took the first n bytes of the batch */
static void
tx_sent(nu_rdata_t *rd, unsigned n)
{
	unsigned left;

	if (rd->batch_flow && n > 0) {
		/* XON may have become due while the XOFF was on its way */
		if (rd->flow_char == rd->mem[M_TX])
			rd->flow_char = 0;
		n--;
	}
	rd->st_tx += n;
	while (n > 0) {
		left = rd->txq[rd->t_head]->count - rd->t_off;
		if (n < left) {
			rd->t_off += n;
			return;
		}
		n -= left;
		rd->t_off += left;
		tx_ack_first(rd, UDI_OK);
	}
}

/* ---- receive ------------------------------------------------------------- */

/* tell the far end when the ring fills up and when there is room again */
static void
throttle(nu_rdata_t *rd)
{
	if (rd->throttled ? rd->r_len > rd->low : rd->r_len < rd->high)
		return;
	rd->throttled = !rd->throttled;
	if (rd->flow & UDI_X_SERIAL_FLOW_XON_IN)
		rd->flow_char = rd->throttled ? rd->xoff : rd->xon;
	if (!rd->throttled)
		rd->due = TRUE;		/* the FIFO may hold bytes */
}

/* How many bytes may be taken now? With RTS/CTS the rest waits in the FIFO, and
 * the hardware drops RTS. */
static unsigned
rx_room(nu_rdata_t *rd)
{
	if (rd->child != C_BOUND)
		return 0;
	if (rd->flow & UDI_X_SERIAL_FLOW_RTS_CTS)
		return rd->throttled ? 0 : rd->high - rd->r_len;
	return NU_RING - rd->r_len;
}

static void
rx_deliver(nu_rdata_t *rd)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;
	udi_ubit8_t flags;

	while (rd->child == C_BOUND && rd->n_rx_free > 0 &&
	       (rd->r_len > 0 || rd->pend_gone)) {
		cb = rd->rx_free[--rd->n_rx_free];
		flags = 0;
		for (n = 0; n < UDI_X_SERIAL_DATA_MAX && rd->r_len > 0 &&
		     flags == 0; n++) {
			cb->data[n] = rd->ring[rd->r_head];
			flags = rd->ringf[rd->r_head];
			rd->r_head = (rd->r_head + 1) % NU_RING;
			rd->r_len--;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = flags;
		if (n == 0) {
			rd->pend_gone = FALSE;
			cb->flags = UDI_X_SERIAL_RX_GONE;
		}
		cb->modem = 0;
		cb->modem_delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* unknown */
		udi_x_serial_rx_ind(cb);
	}
	throttle(rd);
}

/* The hardware does not say which byte an error belongs to. */
static void
rx_errors(nu_rdata_t *rd, udi_ubit32_t errors)
{
	if (errors & E_OVERRUN) {
		rd->st_overrun++;
		rd->rx_flags |= UDI_X_SERIAL_RX_OVERRUN;
	}
	if (errors & E_PARITY) {
		rd->st_parity++;
		rd->rx_flags |= UDI_X_SERIAL_RX_PARITY;
	}
	/* a break is a framing error too */
	if (errors & E_BREAK) {
		rd->st_break++;
		rd->rx_flags |= UDI_X_SERIAL_RX_BREAK;
	} else if (errors & E_FRAMING) {
		rd->st_framing++;
		rd->rx_flags |= UDI_X_SERIAL_RX_FRAMING;
	}
	if (rd->rx_flags != 0)
		rd->rx_flags |= UDI_X_SERIAL_RX_ERR_IMPRECISE;
}

static void
rx_store(nu_rdata_t *rd, unsigned n)
{
	unsigned i, last = NU_RING;
	udi_ubit8_t c;

	for (i = 0; i < n; i++) {
		c = rd->mem[M_RX + i];
		if ((rd->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
		    (c == rd->xon || c == rd->xoff)) {
			rd->held = c == rd->xoff;
			continue;
		}
		last = (rd->r_head + rd->r_len) % NU_RING;
		rd->ring[last] = c;
		rd->ringf[last] = 0;
		rd->r_len++;
		rd->st_rx++;
	}
	if (last != NU_RING) {
		rd->ringf[last] = rd->rx_flags;
		rd->rx_flags = 0;
	}
}

/* ---- the engine ---------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static void
run(nu_rdata_t *rd, udi_index_t label)
{
	rd->label = label;
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, label, NULL, rd->mem);
}

static udi_ubit32_t
rx_interrupt(nu_rdata_t *rd)
{
	if (!rd->attached || rd->child != C_BOUND)
		return 0;
	return rx_room(rd) > 0 ? IE_RX | IE_ERROR : IE_ERROR;
}

/* program the line as rd has it */
static void
run_line(nu_rdata_t *rd, udi_index_t label)
{
	put(rd, M_BAUD, rd->rate);
	put(rd, M_CONFIG, rd->config);
	put(rd, M_IE, rx_interrupt(rd));
	run(rd, label);
}

static void
run_service(nu_rdata_t *rd)
{
	unsigned n, room = rx_room(rd);

	rd->due = FALSE;
	rd->clearing = rd->clear;
	rd->clear = 0;
	rd->f_run = rd->f_n;
	n = tx_batch(rd);
	put(rd, M_CLEAR, rd->clearing & UDI_X_SERIAL_FLUSH_RX ? NU_FIFO : 0);
	put(rd, M_RXROOM, room > NU_RXMAX ? NU_RXMAX : room);
	put(rd, M_TXN, n);
	put(rd, M_BUSY, rd->tx_busy);
	/* without a handler the line has to stay low */
	put(rd, M_IE, rx_interrupt(rd));
	put(rd, M_TXIE, rd->attached ? IE_TX : 0);
	run(rd, L_SERVICE);
}

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	cb->modem = 0;
	udi_x_serial_ctrl_ack(cb, st);
}

/* the request in cur is over */
static void
cur_done(nu_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	rd->k = K_NONE;
	if (cb != NULL)
		ctrl_ack(cb, st);
}

/* answer everything that the client waits for */
static void
abort_all(nu_rdata_t *rd, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb;

	while (rd->t_n > 0)
		tx_ack_first(rd, st);
	cur_done(rd, st);
	while (rd->c_n > 0) {
		cb = rd->ctrlq[rd->c_head];
		rd->c_head = (rd->c_head + 1) % UDI_X_SERIAL_CTRL_MAX;
		rd->c_n--;
		ctrl_ack(cb, st);
	}
	while (rd->f_n > 0)
		ctrl_ack(rd->flushq[--rd->f_n], st);
	rd->f_run = 0;
	rd->clear = 0;
	rd->flow_char = 0;
}

static void
tick_stop(nu_rdata_t *rd)
{
	if (rd->ticking) {
		rd->ticking = FALSE;
		udi_timer_cancel(rd->tick_gcb);
	}
}

static void
gone(nu_rdata_t *rd)
{
	udi_debug_printf("nrf51uart: the UART has gone away\n");
	rd->gone = TRUE;
	tick_stop(rd);
	abort_all(rd, UDI_STAT_NOT_RESPONDING);
	if (rd->child == C_BINDING) {
		child_bind_done(rd);
		return;
	}
	rd->pend_gone = TRUE;
	rx_deliver(rd);
}

/* the FLUSH requests that the service carried out */
static void
flush_done(nu_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	int i;

	if (rd->clearing & UDI_X_SERIAL_FLUSH_RX) {
		rd->r_head = rd->r_len = 0;
		rd->rx_flags = 0;
	}
	if (rd->clearing & UDI_X_SERIAL_FLUSH_TX) {
		while (rd->t_flush > 0)
			tx_ack_first(rd, UDI_STAT_ABORTED);
	}
	rd->clearing = 0;
	while (rd->f_run > 0) {
		cb = rd->flushq[0];
		rd->f_run--;
		rd->f_n--;
		for (i = 0; i < rd->f_n; i++)
			rd->flushq[i] = rd->flushq[i + 1];
		ctrl_ack(cb, UDI_OK);
	}
}

static void
service_done(nu_rdata_t *rd)
{
	rd->tx_busy = get(rd, M_BUSY) != 0;
	rd->tx_wait = rd->tx_busy;
	rd->tx_idle = !rd->tx_busy;
	tx_sent(rd, (unsigned)get(rd, M_TXDONE));
	flush_done(rd);
	rx_errors(rd, get(rd, M_ERRORS));
	rx_store(rd, (unsigned)get(rd, M_RXN));
	rx_deliver(rd);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	nu_rdata_t *rd = gcb->context;
	int label = rd->label;

	(void)buf;
	rd->label = 0;
	if (label == L_PROBE) {
		bind_probed(rd, st == UDI_OK && result == DONE);
		return;
	}
	if (label != L_CLOSE && (st != UDI_OK || result != DONE))
		gone(rd);
	else if (label == L_SERVICE)
		service_done(rd);
	else if (rd->k == K_LAST && rd->child == C_BINDING)
		child_bind_done(rd);
	else if (rd->k == K_LAST)
		cur_done(rd, UDI_OK);
	kick(rd);
}

/* start the next trans, if one is wanted and none runs */
static void
kick(nu_rdata_t *rd)
{
	if (rd->label != 0 || !rd->running)
		return;
	if (rd->child == C_UNBINDING) {
		child_close(rd);
		return;
	}
	if (rd->child == C_NONE) {
		teardown_try(rd);
		return;
	}
	if (rd->gone)
		return;
	ctrl_step(rd);
	if (rd->label != 0 || rd->gone)
		return;
	/*
	 * New data starts a service unless a byte is being sent and its
	 * interrupt is still to come.
	 */
	if (rd->due || (!rd->tx_wait && (flow_char_open(rd) ||
					 (rd->t_n > 0 && tx_open(rd)))))
		run_service(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	nu_rdata_t *rd = context;

	rd->ticks += 1 + nmissed;
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

/* ---- control ------------------------------------------------------------- */

/* the entry in rates[], or N_RATES */
static unsigned
rate_find(udi_ubit32_t baud)
{
	unsigned i;

	for (i = 0; i < N_RATES && rates[i].baud != baud; i++)
		;
	return i;
}

/* take SET_LINE's values over, all or none */
static udi_status_t
line_set(nu_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	unsigned high = cb->xoff_limit != 0 ? cb->xoff_limit : NU_RING * 3 / 4;
	unsigned low = cb->xon_limit != 0 ? cb->xon_limit : NU_RING / 4;
	unsigned rate = rate_find(cb->baud);
	unsigned flows = UDI_X_SERIAL_FLOW_XON_XOFF |
		(rd->rts_cts ? UDI_X_SERIAL_FLOW_RTS_CTS : 0);

	if (cb->data_bits == 9 || (cb->flow & ~flows))
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data_bits != 8 || (cb->parity != UDI_X_SERIAL_PARITY_NONE &&
				   cb->parity != UDI_X_SERIAL_PARITY_EVEN) ||
	    cb->stop_bits != UDI_X_SERIAL_STOP_1 || high > NU_RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit != 0 && low >= high) ||
	    rate == N_RATES)
		return UDI_STAT_INVALID_STATE;
	if (low >= high)		/* one of them is the default */
		low = high / 2;
	rd->rate = rates[rate].value;
	rd->config = (cb->parity == UDI_X_SERIAL_PARITY_EVEN ? EVEN_PARITY : 0) |
		(cb->flow & UDI_X_SERIAL_FLOW_RTS_CTS ? HWFC : 0);
	/* do not leave the far end stopped by a character of the old mode */
	if (rd->throttled && (rd->flow & UDI_X_SERIAL_FLOW_XON_IN) &&
	    !(cb->flow & UDI_X_SERIAL_FLOW_XON_IN))
		rd->flow_char = rd->xon;
	rd->throttled = FALSE;
	if (!(cb->flow & UDI_X_SERIAL_FLOW_XON_OUT))
		rd->held = FALSE;
	rd->flow = cb->flow;
	rd->xon = cb->xon_char != 0 ? cb->xon_char : 0x11;
	rd->xoff = cb->xoff_char != 0 ? cb->xoff_char : 0x13;
	rd->high = high;
	rd->low = low;
	throttle(rd);			/* the ring may be over the new limit */
	return UDI_OK;
}

/* at least so long has passed since the current request began to wait */
static udi_boolean_t
waited(nu_rdata_t *rd, udi_ubit32_t ms)
{
	return rd->ticks - rd->k_ticks > ms / NU_TICK_MS + (ms % NU_TICK_MS != 0);
}

/* move the current request along, or start the next one. No trans runs. */
static void
ctrl_step(nu_rdata_t *rd)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_status_t st;

	for (;;) {
		cb = rd->cur;
		switch (rd->k) {
		case K_NONE:
			if (rd->c_n == 0)
				return;
			cb = rd->cur = rd->ctrlq[rd->c_head];
			rd->c_head = (rd->c_head + 1) % UDI_X_SERIAL_CTRL_MAX;
			rd->c_n--;
			rd->k_ticks = rd->ticks;
			/* idle has to be seen after what went before */
			rd->tx_idle = FALSE;
			rd->due = TRUE;
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE) {
				st = line_set(rd, cb);
				if (st != UDI_OK) {
					cur_done(rd, st);
					continue;
				}
				rd->k = K_SETTLE;
			} else {
				rd->k = K_DRAIN;
			}
			return;
		case K_SETTLE:
			/* let the last byte go out at the old rate */
			if (!rd->tx_idle && !waited(rd, NU_LINE_WAIT * NU_TICK_MS))
				return;
			rd->k = K_LAST;
			run_line(rd, rd->child == C_BINDING ? L_OPEN : L_LINE);
			return;
		case K_DRAIN:
			if (rd->t_n > 0 || rd->flow_char != 0 || !rd->tx_idle) {
				if (cb->arg == 0 || !waited(rd, cb->arg))
					return;
				cur_done(rd, UDI_STAT_TIMEOUT);
				continue;
			}
			cur_done(rd, UDI_OK);
			continue;
		default:
			return;
		}
	}
}

/* ---- interrupts ---------------------------------------------------------- */

static void
nu_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	nu_rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);		/* INTEN is 0 until the service */
	rd->due = TRUE;
	rd->tx_wait = FALSE;
	kick(rd);
}

static void
nu_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops ------------------------------------------- */

/* (udi_channel_op_abort is not acted on: the operation runs its course) */
static void
nu_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rx_cbs_free(nu_rdata_t *rd)
{
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
}

/* the line is set up, or the UART went away meanwhile */
static void
child_bind_done(nu_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_cb;

	rd->child_cb = NULL;
	rd->k = K_NONE;
	if (rd->gone) {
		rx_cbs_free(rd);
		rd->child = C_NONE;
		udi_x_serial_bind_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	rd->child = C_BOUND;
	rd->due = TRUE;			/* it unmasks the interrupt */
	cb->meta_version = UDI_X_SERIAL_VERSION;
	cb->max_req = NU_TXQ;
	cb->n_ind = NU_N_RX;
	cb->instance_flags = 0;
	cb->kind = UDI_X_SERIAL_KIND_UART;
	cb->type = UDI_X_SERIAL_TYPE_OTHER;
	cb->caps = UDI_X_SERIAL_CAP_XON_XOFF |
		(rd->rts_cts ? UDI_X_SERIAL_CAP_RTS_CTS : 0);
	cb->fifo_size = 1;
	cb->max_xfer = UDI_X_SERIAL_DATA_MAX;
	cb->max_baud = rates[N_RATES - 1].baud;
	cb->min_baud = rates[0].baud;
	udi_x_serial_bind_ack(cb, UDI_OK);
}

static void
nu_rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nu_rdata_t *rd = ((nu_chan_t *)gcb->context)->rdata;
	udi_time_t t;

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		rd->rx_free[rd->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < NU_N_RX) {
		udi_cb_alloc(nu_rx_got, gcb, NU_CB_RX, rd->child_chan);
		return;
	}
	/* the initial line, 8N1, once the last client's last byte is out */
	rd->rate = rates[FIRST_RATE].value;
	rd->config = 0;
	rd->flow = 0;
	rd->xon = rd->xoff = 0;
	rd->high = NU_RING * 3 / 4;
	rd->low = NU_RING / 4;
	rd->throttled = rd->held = FALSE;
	rd->r_head = rd->r_len = 0;
	rd->rx_flags = 0;
	rd->st_rx = rd->st_tx = rd->st_overrun = 0;
	rd->st_parity = rd->st_framing = rd->st_break = 0;
	rd->tx_idle = rd->tx_wait = FALSE;
	rd->k = K_SETTLE;
	rd->k_ticks = rd->ticks;
	rd->due = TRUE;
	rd->ticking = TRUE;
	t.seconds = 0;
	t.nanoseconds = NU_TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	kick(rd);
}

static void
nu_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	nu_chan_t *ch = UDI_GCB(cb)->context;
	nu_rdata_t *rd = ch->rdata;

	if (cb->meta_version != UDI_X_SERIAL_VERSION) {
		cb->meta_version = UDI_X_SERIAL_VERSION;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || rd->gone || rd->child != C_NONE ||
	    rd->unbind_mgmt != NULL || ch->child_ID != 0) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->child_cb = cb;
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->n_rx = rd->n_rx_free = 0;
	nu_rx_got(UDI_GCB(cb), NULL);
}

/*
 * The client leaves and no trans runs. Answer its requests and stop the
 * receiver. The transmitter stays on for its last byte, which the client was
 * told is sent. The unbind ends once every rx cb is back.
 */
static void
child_close(nu_rdata_t *rd)
{
	udi_x_serial_bind_cb_t *cb = rd->child_cb;

	if (!rd->closed) {
		rd->closed = TRUE;
		tick_stop(rd);
		abort_all(rd, UDI_STAT_TERMINATED);
		if (!rd->gone) {
			run(rd, L_CLOSE);
			return;		/* trans_done comes back here */
		}
	}
	if (rd->n_rx_free < rd->n_rx)
		return;
	rx_cbs_free(rd);
	rd->child_cb = NULL;
	rd->child = C_NONE;
	rd->pend_gone = FALSE;
	udi_x_serial_unbind_ack(cb);
	teardown_try(rd);
}

static void
nu_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	nu_rdata_t *rd = CHAN_RD(cb);

	if (rd->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->child_cb = cb;
	rd->closed = FALSE;
	kick(rd);
}

static void
flush_req(nu_rdata_t *rd, udi_x_serial_ctrl_cb_t *cb)
{
	rd->clear |= (udi_ubit8_t)cb->arg;
	if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
		/* The byte in the transmitter still goes out.
		   t_flush: not what the client asks for later */
		rd->t_flush = rd->t_n;
		if (rd->k == K_DRAIN)
			cur_done(rd, UDI_STAT_ABORTED);
	}
	rd->flushq[rd->f_n++] = cb;
	rd->due = TRUE;
	kick(rd);
}

static void
nu_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	nu_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_SET_LINE:
	case UDI_X_SERIAL_CTRL_DRAIN:
		break;
	case UDI_X_SERIAL_CTRL_FLUSH:
		if (cb->arg & ~(udi_ubit32_t)(UDI_X_SERIAL_FLUSH_RX |
					      UDI_X_SERIAL_FLUSH_TX))
			st = UDI_STAT_INVALID_STATE;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (rd->child != C_BOUND)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (st == UDI_OK && rd->c_n + rd->f_n + (rd->cur != NULL) >=
		 UDI_X_SERIAL_CTRL_MAX)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		ctrl_ack(cb, st);
		return;
	}
	if (cb->op == UDI_X_SERIAL_CTRL_FLUSH) {
		flush_req(rd, cb);
		return;
	}
	rd->ctrlq[(rd->c_head + rd->c_n) % UDI_X_SERIAL_CTRL_MAX] = cb;
	rd->c_n++;
	kick(rd);
}

static void
nu_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	nu_rdata_t *rd = CHAN_RD(cb);
	udi_status_t st = UDI_OK;

	if (rd->child != C_BOUND || cb->count > UDI_X_SERIAL_DATA_MAX)
		st = UDI_STAT_INVALID_STATE;
	else if (rd->gone)
		st = UDI_STAT_NOT_RESPONDING;
	else if (rd->t_n == NU_TXQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK || cb->count == 0) {
		cb->count = 0;
		udi_x_serial_tx_ack(cb, st);
		return;
	}
	rd->txq[(rd->t_head + rd->t_n) % NU_TXQ] = cb;
	rd->t_n++;
	kick(rd);
}

static void
nu_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	nu_rdata_t *rd = CHAN_RD(cb);
	udi_boolean_t full = rx_room(rd) == 0;

	rd->rx_free[rd->n_rx_free++] = cb;
	rx_deliver(rd);
	if (full && rx_room(rd) > 0)
		rd->due = TRUE;		/* the FIFO may hold bytes */
	kick(rd);
}

static void
nu_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	nu_rdata_t *rd = CHAN_RD(cb);

	cb->rx_bytes = rd->st_rx;
	cb->tx_bytes = rd->st_tx;
	cb->overruns = rd->st_overrun;
	cb->sw_overruns = 0;		/* the ring never overflows */
	cb->parity_errs = rd->st_parity;
	cb->framing_errs = rd->st_framing;
	cb->breaks = rd->st_break;
	cb->cts = cb->dsr = cb->rng = cb->dcd = 0;
	udi_x_serial_info_ack(cb, rd->child != C_BOUND ? UDI_STAT_INVALID_STATE :
			      rd->gone ? UDI_STAT_NOT_RESPONDING : UDI_OK);
}

/* ---- parent bind --------------------------------------------------------- */

/* give back everything but the bus bind cb */
static void
release(nu_rdata_t *rd)
{
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	rd->io_gcb = rd->tick_gcb = NULL;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->pio);
	if (rd->isr != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->isr);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
}

static void
bind_end(nu_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *event = rd->bind_event;

	if (st != UDI_OK)
		release(rd);
	rd->bind_event = NULL;
	udi_channel_event_complete(UDI_MCB(event, udi_channel_event_cb_t), st);
}

static void
bind_event_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nu_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->step < NU_N_EVENT) {
		udi_cb_alloc(bind_event_got, gcb, NU_CB_INTR_EVENT, rd->intr_chan);
		return;
	}
	rd->running = TRUE;
	bind_end(rd, UDI_OK);
}

static void
nu_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	nu_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("nrf51uart: no interrupt (status %u), polling every %u ms\n",
				 (unsigned)st, NU_TICK_MS);
		udi_channel_close(rd->intr_chan);
		rd->intr_chan = UDI_NULL_CHANNEL;
		rd->running = TRUE;
		bind_end(rd, UDI_OK);
		return;
	}
	rd->attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge unmaps it at detach */
	rd->step = 0;
	udi_cb_alloc(bind_event_got, rd->bind_event, NU_CB_INTR_EVENT,
		     rd->intr_chan);
}

static void
bind_attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nu_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
bind_chan_got(udi_cb_t *gcb, udi_channel_t ch)
{
	nu_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(bind_attach_got, gcb, NU_CB_INTR_ATTACH,
		     UDI_GCB(rd->bus_cb)->channel);
}

static void
bind_failed(nu_rdata_t *rd, const char *problem)
{
	udi_debug_printf("nrf51uart: %s\n", problem);
	bind_end(rd, UDI_STAT_CANNOT_BIND);
}

static void
bind_probed(nu_rdata_t *rd, udi_boolean_t there)
{
	unsigned i;

	if (!there) {
		bind_failed(rd, "no UART");
		return;
	}
	for (i = 0; i < N_PINS && !rd->set_pins; i++)
		rd->pin[i] = get(rd, M_PIN + 4 * i);
	if (rd->pin[P_TXD] == NO_PIN || rd->pin[P_RXD] == NO_PIN) {
		bind_failed(rd, "it has no pins");
		return;
	}
	rd->rts_cts = rd->pin[P_RTS] != NO_PIN && rd->pin[P_CTS] != NO_PIN;
	udi_channel_spawn(bind_chan_got, rd->bind_event,
			  rd->bind_event->channel, 0, NU_OPS_INTR, rd);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nu_rdata_t *rd = gcb->context;
	unsigned i;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(bind_gcb_got, gcb, NU_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->tick_gcb = new_cb;
	put(rd, M_BAUD, rates[FIRST_RATE].value);
	put(rd, M_SETPINS, rd->set_pins);
	for (i = 0; i < N_PINS; i++)
		put(rd, M_PIN + 4 * i, rd->pin[i]);
	run(rd, L_PROBE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	nu_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_cb_alloc(bind_gcb_got, gcb, NU_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	nu_rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_failed(rd, "no registers");
		return;
	}
	rd->isr = h;
	udi_mem_alloc(bind_mem_got, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	nu_rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_failed(rd, "no registers");
		return;
	}
	rd->pio = h;
	udi_pio_map(bind_isr_got, gcb, 0, 0, REGS_LEN, isr_list, NELEM(isr_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* pins in the order of P_* */
static const char *const attr_names[1 + N_PINS] = {
	"plat_reg0_size", "nrf51_pin_rts", "nrf51_pin_txd", "nrf51_pin_cts",
	"nrf51_pin_rxd"
};

/* A pin has one signal. Without the attributes the firmware's choice stays. */
static udi_boolean_t
pins_good(nu_rdata_t *rd)
{
	unsigned i, k;

	rd->set_pins = FALSE;
	for (i = 0; i < N_PINS; i++) {
		if (rd->pin[i] == NO_PIN)
			continue;
		rd->set_pins = TRUE;
		if (rd->pin[i] >= PINS)
			return FALSE;
		for (k = 0; k < i; k++)
			if (rd->pin[k] == rd->pin[i])
				return FALSE;
	}
	return !rd->set_pins ||
		(rd->pin[P_TXD] != NO_PIN && rd->pin[P_RXD] != NO_PIN);
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	nu_rdata_t *rd = gcb->context;
	udi_boolean_t valid = type == UDI_ATTR_UBIT32 && len == 4;

	if (rd->step == 0) {
		if (!valid || UDI_ATTR32_GET(rd->attr) < REGS_LEN) {
			bind_failed(rd, "the registers are missing or too few");
			return;
		}
	} else {
		rd->pin[rd->step - 1] = valid ? UDI_ATTR32_GET(rd->attr) : NO_PIN;
	}
	if (++rd->step <= N_PINS) {
		udi_instance_attr_get(bind_attr_got, gcb, attr_names[rd->step],
				      0, rd->attr, sizeof (rd->attr));
		return;
	}
	if (!pins_good(rd)) {
		bind_failed(rd, "the pins are wrong");
		return;
	}
	udi_pio_map(bind_pio_got, gcb, 0, 0, REGS_LEN, nu_list, NELEM(nu_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
nu_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	nu_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		rd->bus_cb = NULL;
		bind_end(rd, st);
		return;
	}
	rd->step = 0;
	udi_instance_attr_get(bind_attr_got, UDI_GCB(cb), attr_names[0], 0,
			      rd->attr, sizeof (rd->attr));
}

static void
nu_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	nu_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bind_event = UDI_GCB(cb);
	rd->pio = rd->isr = UDI_NULL_PIO_HANDLE;
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(rd->bus_cb);
}

/* ---- teardown ------------------------------------------------------------ */

static void
nu_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	nu_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->attached = rd->detaching = FALSE;
	teardown_try(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nu_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/*
 * UDI_DMGMT_UNBIND, once the client has gone: its unbind left the UART
 * masked. The transmitter stays on, as it may still be sending a byte.
 */
static void
teardown_try(nu_rdata_t *rd)
{
	if (rd->unbind_mgmt == NULL || rd->child != C_NONE || rd->label != 0 ||
	    rd->detaching)
		return;
	if (rd->attached) {
		rd->detaching = TRUE;
		udi_cb_alloc(detach_got, rd->tick_gcb, NU_CB_INTR_DETACH,
			     UDI_GCB(rd->bus_cb)->channel);
		return;
	}
	rd->running = FALSE;
	release(rd);
	udi_bus_unbind_req(rd->bus_cb);
	rd->bus_cb = NULL;
}

static void
nu_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	nu_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->unbind_mgmt = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- enumeration and management ------------------------------------------ */

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
nu_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	nu_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "identifier", "nrf51-uart");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, NU_OPS_SER);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;	/* no child ever appears later */
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

static void
nu_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
nu_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	nu_rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	/* (a bind that failed left the driver bound to the bus) */
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bus_cb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (e != NULL) {
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	teardown_try(rd);
}

static void
nu_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t nu_mgmt_ops = {
	nu_usage_ind,
	nu_enumerate_req,
	nu_devmgmt_req,
	nu_final_cleanup_req
};

static udi_bus_device_ops_t nu_bus_ops = {
	nu_bus_channel_event_ind,
	nu_bus_bind_ack,
	nu_bus_unbind_ack,
	nu_intr_attach_ack,
	nu_intr_detach_ack
};

static udi_intr_handler_ops_t nu_intr_ops = {
	nu_intr_channel_event_ind,
	nu_intr_event_ind
};

static udi_x_serial_provider_ops_t nu_ser_ops = {
	nu_ser_channel_event_ind,
	nu_ser_bind_req,
	nu_ser_unbind_req,
	nu_ser_ctrl_req,
	nu_ser_tx_req,
	nu_ser_rx_res,
	nu_ser_info_req
};

static const udi_ubit8_t nu_flags[8] = { 0 };

static udi_primary_init_t nu_primary_init = {
	&nu_mgmt_ops,
	nu_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (nu_rdata_t),
	0,
	0
};

static udi_ops_init_t nu_ops_init_list[] = {
	{ NU_OPS_BUS, NU_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nu_bus_ops, nu_flags },
	{ NU_OPS_SER, NU_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (nu_chan_t), (udi_ops_vector_t *)&nu_ser_ops, nu_flags },
	{ NU_OPS_INTR, NU_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nu_intr_ops, nu_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t nu_cb_init_list[] = {
	{ NU_CB_BUS_BIND, NU_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ NU_CB_INTR_ATTACH, NU_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ NU_CB_INTR_EVENT, NU_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ NU_CB_INTR_DETACH, NU_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ NU_CB_RX, NU_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t nu_gcb_init_list[] = {
	{ NU_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&nu_primary_init,
	NULL,
	nu_ops_init_list,
	nu_cb_init_list,
	nu_gcb_init_list,
	NULL
};
