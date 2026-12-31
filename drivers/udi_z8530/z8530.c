/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_z8530/z8530.c -- UDI driver for the Zilog Z8530 serial
 * communications controller (SCC) and its successors Z85C30 and Z85230
 * (ESCC), asynchronous mode, on the boards in variants[].
 *
 * Parent: the platform bus (meta/platform/udi_x_platform.h): register set 0
 *         with both channels, one or two interrupts.
 * Child:  one per channel, 0 for A and 1 for B: a udi_x_serial port, or on a
 *         Sun, if the node has the property "keyboard", a udi_x_input keyboard
 *         on A and mouse on B.
 *
 * Structure: one region for the chip and one state block per channel. Each
 * channel has at most one trans in flight, on its io_gcb. The interrupt
 * preprocessing list masks both channels and hands the event to the region.
 * The service of a channel enables its interrupts, then empties its receiver
 * and refills its transmitter. What happens after that interrupts again, so
 * nothing is missed. A 20 ms timer runs the same service for lost
 * interrupts, drains, the end of a break, and polled environments.
 *
 * All registers but data are behind one address per channel: a write of the
 * number, then the access. Every list starts and ends with number 0
 * selected, and all are in one serialization domain.
 *
 * QEMU's model has no master interrupt enable, and looks at its interrupt
 * only when the data register or two of the commands are used. Hence the
 * masking by WR1, and Reset Highest IUS on both channels at the end of each
 * list. Neither should harm a real chip.
 *
 * PROVENANCE.md has the sources and the limits.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_SERIAL_VERSION	0x091
#define UDI_X_INPUT_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_serial.h>
#include <udi_x_input.h>
#include "sun_input.h"

#define Z_META_BUS	1	/* udi_bridge: parent */
#define Z_META_SER	2	/* udi_x_serial: children (we provide) */
#define Z_META_IN	3	/* udi_x_input: children (we provide) */

#define Z_OPS_BUS	1
#define Z_OPS_SER	2
#define Z_OPS_IRQ	3
#define Z_OPS_IN	4

#define Z_CB_BIND	1	/* udiprops: the parent's bind cb */
#define Z_CB_GCB	2
#define Z_CB_RX		3
#define Z_CB_INTR	4
#define Z_CB_INTR_EVENT	5
#define Z_CB_DETACH	6
#define Z_CB_INPUT	7

#define N_PORT		2
#define N_INTR		2	/* interrupts of the chip, at most */
#define N_RX		4	/* rx cbs we own, per channel */
#define N_EV		8	/* input event cbs we own, per channel */
#define N_EVENT		4	/* interrupt event cbs, per interrupt */
#define N_TXQ		32	/* tx_reqs queued, per channel */
#define N_CTRLQ		UDI_X_SERIAL_CTRL_MAX
#define N_ABORTQ	8	/* op_aborts waiting for the 1 ms timer */
#define N_LED		8	/* LED requests waiting */
#define N_OUT		16	/* bytes for the keyboard */
#define RING		1024	/* receive buffer */
#define RING_HIGH	(RING * 3 / 4)
#define RING_LOW	(RING / 4)
#define RXMAX		16	/* characters drained per service */
#define TXMAX		32	/* characters offered per service */
#define TICK_MS		20
#define TICKS(ms)	((ms) / TICK_MS)
#define LINE_WAIT	TICKS(2000) /* SET_LINE waits for the transmitter */
#define PACKET_GAP	TICKS(100)  /* a mouse packet is complete by then */
#define KBD_ANSWER	TICKS(1000)
#define KBD_TRIES	3
#define KBD_STUCK	TICKS(1000) /* the transmitter takes nothing */
#define KBD_BAUD	1200UL

/* ---- the boards ----------------------------------------------------------- */

typedef struct {
	const char	*compatible;
	udi_ubit8_t	ctl[N_PORT], dat[N_PORT]; /* offsets of A and B */
	udi_ubit8_t	len;		/* of the register set */
	udi_ubit8_t	flags;		/* V_* */
	udi_ubit32_t	clock;		/* the generator's, unless the node
					 * says */
} variant_t;

#define V_DSR		0x01	/* SYNC is wired to DSR */
#define V_CTS_LOW	0x02	/* the CTS bit is 0 while CTS is asserted */
#define V_RTXC		0x04	/* the clock is at RTxC, and PCLK has another */

static const variant_t variants[] = {
	/* Sun: the PROM's name, as its nodes have no "compatible" */
	{ "zs", { 4, 0 }, { 6, 2 }, 8, V_DSR, 4915200UL },
	/* Power Macintosh, in the mac-io chip */
	{ "escc", { 0x20, 0 }, { 0x30, 0x10 }, 0x40, V_CTS_LOW | V_RTXC,
	  3686400UL },
	/* These have no firmware tables. The names are ours. */
	{ "apple,quadra-scc", { 2, 0 }, { 6, 4 }, 8, V_CTS_LOW | V_RTXC,
	  3686400UL },
	{ "next,scc", { 1, 0 }, { 3, 2 }, 4, 0, 3686400UL }
};

/* ---- the chip ------------------------------------------------------------- */

/* WR0 commands */
#define CMD_RES_EXT	0x10	/* reset external/status interrupts */
#define CMD_RES_TX	0x28	/* reset transmit interrupt pending */
#define CMD_RES_ERR	0x30
#define CMD_RES_IUS	0x38	/* reset highest interrupt under service */

#define WR1_EXT		0x01
#define WR1_TX		0x02
#define WR1_RX		0x10	/* on every character */

#define WR3_RX_ON	0x01
#define WR4_PARITY	0x01
#define WR4_EVEN	0x02
#define WR4_STOP_1	0x04
#define WR4_STOP_1_5	0x08
#define WR4_STOP_2	0x0C
#define WR4_X16		0x40
#define WR5_RTS		0x02
#define WR5_TX_ON	0x08
#define WR5_BREAK	0x10
#define WR5_DTR		0x80

#define WR9_NV		0x02	/* no vector */
#define WR9_MIE		0x08
#define WR9_RESET	0xC0
#define WR11_BRG	0x50	/* both clocks from the generator */
#define WR14_BRG_PCLK	0x02	/* else from RTxC */
#define WR14_BRG_ON	0x01

/* RR0. DCD, SYNC, CTS and BREAK are the enables in WR15 as well. */
#define RR0_RX		0x01	/* a character is there */
#define RR0_TX		0x04	/* the transmit buffer is empty */
#define RR0_DCD		0x08
#define RR0_SYNC	0x10
#define RR0_CTS		0x20
#define RR0_BREAK	0x80

#define RR1_ALL_SENT	0x01
#define RR1_PARITY	0x10
#define RR1_OVERRUN	0x20
#define RR1_FRAMING	0x40
#define RR1_ERRORS	(RR1_PARITY | RR1_OVERRUN | RR1_FRAMING)

#define RR3_PENDING	0x3F	/* channel A has it for both */

#define XON		0x11
#define XOFF		0x13

/* ---- PIO ------------------------------------------------------------------ */

/* A channel's trans memory: words in native order, then bytes */
#define M_CTL		0	/* the offsets of its registers */
#define M_DAT		4
#define M_CTLA		8	/* ... and of both control registers */
#define M_CTLB		12
#define M_WR1		16
#define M_WR15		20
#define M_TXN		24
#define M_TXDONE	28
#define M_RXN		32
#define M_GONE		36
#define M_ST		40	/* RR0 as latched */
#define M_ST2		44	/* and at the end */
#define M_RR1		48
#define M_NW		52
#define M_W		56	/* WMAX pairs of register and value */
#define WMAX		24
#define M_TX		(M_W + 2 * WMAX)
#define M_RX		(M_TX + TXMAX)	/* RXMAX pairs of RR1 and data */
#define M_SIZE		(M_RX + 2 * RXMAX)

/* The chip's own: M_CTLA, M_CTLB and these */
#define M_PROBE		16	/* L_RESET: 4 words read back */
#define M_WR5A		16	/* L_OFF: what WR5 gets */
#define M_WR5B		20
#define M_CHIP_SIZE	32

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
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define OR(r, rs)	{ UDI_PIO_OR + (r), B4, (rs) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define USEC(n)		{ UDI_PIO_DELAY, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* r = mem word at off, mem word at off = r, through R6 */
#define LDM(r, off)	IMM(R6, (off)), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STM(r, off)	IMM(R6, (off)), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
/* the byte that R0 points to, and R0 to the next */
#define LDB(r)		{ UDI_PIO_LOAD + UDI_PIO_MEM + R0, B1, (r) }, ADDI(R0, 1)
#define STB(r)		{ UDI_PIO_STORE + UDI_PIO_MEM + R0, B1, (r) }, ADDI(R0, 1)
/*
 * An access to the register whose offset is in p. The chip needs some cycles
 * of its clock before the next: six and a little of the slowest here are 2 us.
 */
#define IN(r, p)	{ UDI_PIO_IN_IND + (r), B1, (p) }, USEC(2)
#define OUT(r, p)	{ UDI_PIO_OUT_IND + (r), B1, (p) }, USEC(2)
/* the control register of the channel in R7. WR and CMD use R3. */
#define RD(r, n)	IMM(r, (n)), OUT(r, R7), IN(r, R7)
#define WR(n, r)	IMM(R3, (n)), OUT(R3, R7), OUT(r, R7)
#define CMD(v)		IMM(R3, (v)), OUT(R3, R7)
/* the end of a list that may change what is pending. Uses R1 and R3. */
#define IUS_BOTH	IMM(R3, CMD_RES_IUS), LDM(R1, M_CTLA), OUT(R3, R1), \
			LDM(R1, M_CTLB), OUT(R3, R1)

#define L_SERVICE	1
#define L_WRITE		2
#define L_RESET		3
#define L_OFF		4

/*
 *   L_SERVICE  set WR1, drain the receiver into M_RX, write up to M_TXN bytes
 *              from M_TX, take the status
 *   L_WRITE    M_NW registers from M_W. Register 0 is a command.
 *   L_RESET    reset the chip, write other values to two registers of each
 *              channel, and read them back
 *   L_OFF      both receivers and all interrupts off, WR5 as given
 */
static udi_pio_trans_t chip_list[] = {
	LABEL(L_SERVICE),
	/* RR3 has two bits that are always 0: all ones means that nothing
	 * answers */
	LDM(R7, M_CTLA), RD(R1, 3),
	ADDI(R1, MINUS(0xFF)),
	SKIPNZ(R1), BR(19),
	LDM(R7, M_CTL),
	/* First, so that whatever comes after the last look interrupts. */
	LDM(R1, M_WR1), WR(1, R1),
	IN(R1, R7), STM(R1, M_ST),
	CMD(CMD_RES_EXT),

	IMM(R4, 0),
	IMM(R0, M_RX),
	LABEL(10),
	IN(R1, R7), ANDI(R1, RR0_RX),
	SKIPNZ(R1), BR(12),
	RD(R1, 1), STB(R1),			/* belongs to the character */
	LDM(R6, M_DAT), IN(R2, R6), STB(R2),
	ANDI(R1, RR1_ERRORS),
	SKIPNZ(R1), BR(11),
	CMD(CMD_RES_ERR),
	LABEL(11),
	ADDI(R4, 1),
	MOV(R2, R4), ADDI(R2, MINUS(RXMAX)),
	SKIPZ(R2), BR(10),
	LABEL(12),
	STM(R4, M_RXN),

	IMM(R4, 0),
	LDM(R5, M_TXN),
	IMM(R0, M_TX),
	/* without anything to send the interrupt has to be taken away */
	SKIPZ(R5), BR(14),
	CMD(CMD_RES_TX),
	LABEL(14),
	SKIPNZ(R5), BR(15),
	IN(R1, R7), ANDI(R1, RR0_TX),
	SKIPNZ(R1), BR(15),
	LDB(R3),
	LDM(R6, M_DAT), OUT(R3, R6),
	ADDI(R4, 1),
	ADDI(R5, MINUS(1)),
	BR(14),
	LABEL(15),
	STM(R4, M_TXDONE),

	RD(R1, 1), STM(R1, M_RR1),
	IN(R1, R7), STM(R1, M_ST2),
	/* The model asserts its interrupt for as long as a break lasts. So the
	 * timer has to find its end. */
	LDM(R2, M_WR15),
	ANDI(R1, RR0_BREAK),
	SKIPZ(R1), ANDI(R2, 0xFF & ~RR0_BREAK),
	WR(15, R2),
	IUS_BOTH,
	ENDI(0),
	LABEL(19),
	IMM(R1, 1), STM(R1, M_GONE),
	ENDI(0),

	LABEL(L_WRITE),
	LDM(R7, M_CTL),
	IN(R1, R7),
	LDM(R5, M_NW),
	IMM(R0, M_W),
	LABEL(20),
	SKIPNZ(R5), BR(22),
	LDB(R1), LDB(R2),
	SKIPNZ(R1), BR(21),
	OUT(R1, R7),
	LABEL(21),
	OUT(R2, R7),
	ADDI(R5, MINUS(1)),
	BR(20),
	LABEL(22),
	IUS_BOTH,
	ENDI(0),

	LABEL(L_RESET),
	LDM(R7, M_CTLB), IN(R1, R7),		/* selects register 0 */
	LDM(R7, M_CTLA), IN(R1, R7),
	IMM(R1, WR9_RESET), WR(9, R1), USEC(20),
	IMM(R1, 0xA5), WR(12, R1),
	IMM(R1, 0x5A), WR(13, R1),
	LDM(R7, M_CTLB),
	IMM(R1, 0x3C), WR(12, R1),
	IMM(R1, 0xC3), WR(13, R1),
	RD(R1, 12), STM(R1, M_PROBE + 8),
	RD(R1, 13), STM(R1, M_PROBE + 12),
	LDM(R7, M_CTLA),
	RD(R1, 12), STM(R1, M_PROBE),
	RD(R1, 13), STM(R1, M_PROBE + 4),
	IMM(R1, WR9_MIE | WR9_NV), WR(9, R1),
	ENDI(0),

	LABEL(L_OFF),
	IMM(R2, 0),
	LDM(R7, M_CTLB), IN(R1, R7),
	WR(1, R2), WR(15, R2), WR(3, R2),
	LDM(R1, M_WR5B), WR(5, R1),
	LDM(R7, M_CTLA), IN(R1, R7),
	WR(1, R2), WR(15, R2), WR(3, R2),
	LDM(R1, M_WR5A), WR(5, R1),
	IMM(R1, WR9_NV), WR(9, R1),
	IUS_BOTH,
	ENDI(0)
};

/*
 * Interrupt preprocessing. Bind puts the offsets of the control registers
 * into ISR_CTLA and ISR_CTLB. With something pending: mask both channels.
 * A break of the model is not in RR3, and only WR15 ends its interrupt. A
 * real chip must keep WR15, or it forgets what it has latched.
 */
#define ISR_CTLA	7
#define ISR_CTLB	8
#define BOTH(n, r)	IMM(R3, (n)), OUT(R3, R7), OUT(r, R7), \
			OUT(R3, R5), OUT(r, R5)
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R7, 0), IMM(R5, 0),
	IMM(R2, 0),
	RD(R0, 3),
	MOV(R1, R0), ADDI(R1, MINUS(0xFF)),
	SKIPNZ(R1), BR(9),
	ANDI(R0, RR3_PENDING),
	SKIPZ(R0), BR(5),
	IN(R0, R7), IN(R1, R5),
	OR(R0, R1), ANDI(R0, RR0_BREAK),
	SKIPNZ(R0), BR(9),
	BOTH(15, R2),
	LABEL(5),
	BOTH(1, R2),
	IMM(R3, CMD_RES_IUS), OUT(R3, R7), OUT(R3, R5),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ---------------------------------------------------------------- */

struct chip;

/* A child's channel context. child_ID is the channel, 0 for A. */
typedef struct {
	struct chip	*chip;
	udi_ubit32_t	child_ID;
} z_chan_t;

enum { P_SERIAL, P_KBD, P_MOUSE };
enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };
/* control request in progress */
enum { K_NONE, K_LINE_DRAIN, K_LINE, K_DRAIN, K_BREAK_DRAIN, K_BREAK_ON,
       K_BREAK_WAIT, K_BREAK_OFF, K_DONE };

/* pending: writes to run before the next service, in this order */
#define W_OFF		0x01	/* for SUSPEND */
#define W_LINE		0x02	/* everything, from our copy */
#define W_CTL		0x04	/* WR3 and WR5, and the interrupts if off */

typedef struct port {
	struct chip	*chip;
	int		index;
	int		kind;		/* P_* */
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *brk_gcb, *abort_gcb;
	udi_boolean_t	busy;		/* a trans is in flight */

	/* hardware */
	udi_ubit8_t	wr4;
	udi_ubit8_t	bits;		/* per character */
	udi_ubit16_t	tc;		/* the generator's time constant */
	udi_ubit32_t	rate;		/* and what it gives */
	udi_boolean_t	dtr, rts;
	udi_ubit8_t	lines;		/* modem inputs, UDI_X_SERIAL_* */
	udi_boolean_t	in_break;	/* a break is arriving */
	udi_boolean_t	break_nul;	/* its zero character is still to come */

	/* the engine */
	int		pending;
	udi_boolean_t	svc_due;
	udi_boolean_t	drop_rx;	/* the next service's input is old */
	udi_boolean_t	tx_wait;	/* the transmitter took what it could:
					 * wait for its interrupt or the tick */
	udi_boolean_t	tx_idle;	/* last seen: all has left */
	udi_ubit32_t	t0;		/* ticks when a drain began */
	unsigned	b_prio, b_q, b_n; /* the batch in mem: its priority
					 * character as in tx_prio, queued
					 * bytes, and all */

	/* child */
	int		child;
	udi_channel_t	chan;

	/* ---- a serial port ---- */
	udi_ubit8_t	flow;		/* UDI_X_SERIAL_FLOW_* */
	udi_ubit8_t	xon_c, xoff_c;
	unsigned	r_high, r_low;	/* ring levels for flow control */
	udi_x_serial_data_cb_t *txq[N_TXQ];
	int		tx_head, tx_len;
	unsigned	tx_off;		/* bytes of the first one sent */
	unsigned	tx_prio;	/* 0x100 | a character to send first */
	udi_boolean_t	peer_xoff;	/* the far end said XOFF */
	udi_boolean_t	breaking;

	udi_ubit8_t	ring[RING], ringf[RING];
	unsigned	r_head, r_len;
	udi_boolean_t	pend_sw, pend_modem, pend_gone, pend_lost;
	udi_ubit8_t	delta;		/* inputs that changed */
	udi_boolean_t	throttled;
	udi_x_serial_data_cb_t *rx_free[N_RX];
	int		n_rx, n_rx_free;

	udi_x_serial_ctrl_cb_t *ctrlq[N_CTRLQ];
	int		c_head, c_len;
	udi_x_serial_ctrl_cb_t *cur;
	int		k;		/* K_* */
	udi_status_t	cur_st;
	udi_boolean_t	brk_timing;
	udi_cb_t	*abort_orig[N_ABORTQ];
	int		n_abort;
	udi_boolean_t	abort_timing;
	udi_x_serial_bind_cb_t *unbind_cb;

	udi_ubit32_t	st_rx, st_tx, st_oe, st_sw, st_pe, st_fe, st_brk;
	udi_ubit32_t	st_cts, st_dsr, st_dcd;
} port_t;

/* what an input port has as well */
typedef struct {
	sun_kbd_t	kbd;
	sun_mouse_t	mouse;
	udi_x_input_event_cb_t *ev_free[N_EV];
	int		n_ev, n_ev_free;
	udi_boolean_t	held;		/* changes wait for an event cb */
	udi_boolean_t	dropped;	/* the next batch says so */
	udi_boolean_t	state_lost;
	udi_boolean_t	pend_gone;
	udi_ubit16_t	frame;
	udi_x_input_bind_cb_t *unbind_cb;

	udi_ubit8_t	out[N_OUT];	/* for the keyboard */
	unsigned	out_head, out_len;
	udi_ubit32_t	out_t0;		/* ticks when it last took one */
	udi_boolean_t	asked;		/* we sent a RESET */
	int		tries;
	udi_ubit32_t	ask_t0;
	udi_ubit8_t	leds;		/* as the client set them */
	udi_x_input_ctrl_cb_t *led_cb;	/* its bytes are in out[] */
	udi_x_input_ctrl_cb_t *ledq[N_LED];
	int		led_head, led_len;

	udi_ubit32_t	last_byte;	/* ticks, of the mouse */
	udi_ubit32_t	last_error;
	int		baud_i;
} input_t;

typedef struct {
	udi_channel_t	chan;
	udi_pio_handle_t isr;
	udi_boolean_t	attached;
	int		n_event;
} intr_t;

typedef struct chip {
	udi_init_context_t init_context;

	udi_cb_t	*active_cb;	/* the parent's channel event */
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio;
	void		*isr_mem;	/* isr_list with the offsets */
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tick_gcb;
	udi_boolean_t	busy;		/* a trans on io_gcb is in flight */
	intr_t		intr[N_INTR];
	int		n_intr;
	udi_boolean_t	bound, gone;

	const variant_t	*variant;
	udi_ubit32_t	clock;
	udi_ubit32_t	reg_size;
	udi_boolean_t	keyboard;
	int		at;		/* what bind and unbind work on */
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	port_t		*port[N_PORT];
	input_t		*input[N_PORT];

	udi_boolean_t	tick_on;
	udi_ubit32_t	ticks;

	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*suspend_mgmt, *resume_mgmt, *unbind_mgmt;
	int		teardown;	/* T_* */
	int		enum_pos;
} chip_t;

enum { T_NONE, T_OFF, T_DETACH, T_FREE };

static void eng_kick(port_t *p);
static void ctrl_next(port_t *p);
static void ctrl_ack(port_t *p, udi_status_t st);
static void rx_flush(port_t *p);
static void child_unbind_try(port_t *p);
static void in_child_gone(port_t *p);
static void in_receive(port_t *p, udi_ubit8_t rr1, udi_ubit8_t ch);
static void in_sent(port_t *p, unsigned n);
static void in_chip_gone(port_t *p);
static void in_tick(port_t *p);
static void in_resume(port_t *p);
static void mouse_next_baud(port_t *p);
static void teardown_try(chip_t *c);

#define INPUT(p)	((p)->chip->input[(p)->index])

static udi_ubit32_t
mget(const udi_ubit8_t *mem, unsigned off)
{
	return *(const udi_ubit32_t *)(const void *)(mem + off);
}

static void
mset(udi_ubit8_t *mem, unsigned off, udi_ubit32_t v)
{
	*(udi_ubit32_t *)(void *)(mem + off) = v;
}

/* ---- registers from our copy ---------------------------------------------- */

/* Is the channel in use? A keyboard or mouse always is, so that keys which are
 * down already are known when a client comes. */
static udi_boolean_t
port_on(port_t *p)
{
	return p->kind != P_SERIAL || p->child == C_BOUND;
}

/* the number of bits, as WR3 has it from bit 6 and WR5 from bit 5 */
static udi_ubit8_t
bits_code(port_t *p)
{
	static const udi_ubit8_t code[] = { 0, 2, 1, 3 };	/* 5 to 8 */

	return code[p->bits - 5];
}

static udi_ubit8_t
wr3(port_t *p)
{
	return (udi_ubit8_t)(bits_code(p) << 6 | (port_on(p) ? WR3_RX_ON : 0));
}

/* The transmitter stays on: its last characters leave after the client. */
static udi_ubit8_t
wr5(port_t *p)
{
	return (udi_ubit8_t)(bits_code(p) << 5 | WR5_TX_ON |
			     (p->dtr ? WR5_DTR : 0) | (p->rts ? WR5_RTS : 0) |
			     (p->breaking ? WR5_BREAK : 0));
}

static udi_ubit8_t
wr15(port_t *p)
{
	if (!port_on(p))
		return 0;
	if (p->kind != P_SERIAL)
		return RR0_BREAK;
	return (udi_ubit8_t)(RR0_BREAK | RR0_CTS | RR0_DCD |
			     (p->chip->variant->flags & V_DSR ? RR0_SYNC : 0));
}

/* The time constant for a rate, or 0xFFFFFFFF if none comes within 3 %. The
 * rate is clock / (2 * 16 * (constant + 2)). */
static udi_ubit32_t
time_constant(udi_ubit32_t clock, udi_ubit32_t baud, udi_ubit32_t *rate)
{
	udi_ubit32_t n;

	if (baud == 0 || baud > clock / 32)
		return 0xFFFFFFFFUL;
	n = (clock + 16 * baud) / (32 * baud);
	if (n < 2 || n > 0xFFFFUL + 2)
		return 0xFFFFFFFFUL;
	*rate = (clock + 16 * n) / (32 * n);
	if ((*rate > baud ? *rate - baud : baud - *rate) > baud / 33)
		return 0xFFFFFFFFUL;
	return n - 2;
}

/* ---- the engine ----------------------------------------------------------- */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void svc_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		     udi_ubit16_t result);

static void
run(port_t *p, udi_index_t label)
{
	p->busy = TRUE;
	udi_pio_trans(label == L_SERVICE ? svc_done : trans_done, p->io_gcb,
		      p->chip->pio, label, NULL, p->mem);
}

/* one more register for L_WRITE. Its uses need WMAX at most. */
static void
put(port_t *p, unsigned reg, unsigned v)
{
	udi_ubit32_t n = mget(p->mem, M_NW);

	p->mem[M_W + 2 * n] = (udi_ubit8_t)reg;
	p->mem[M_W + 2 * n + 1] = (udi_ubit8_t)v;
	mset(p->mem, M_NW, n + 1);
}

/* Could queued data go out now? */
static udi_boolean_t
tx_allowed(port_t *p)
{
	return p->child == C_BOUND && !p->breaking && p->k != K_BREAK_ON &&
		p->k != K_LINE_DRAIN && p->k != K_LINE &&
		!((p->flow & UDI_X_SERIAL_FLOW_XON_OUT) && p->peer_xoff) &&
		!((p->flow & UDI_X_SERIAL_FLOW_RTS_CTS) &&
		  !(p->lines & UDI_X_SERIAL_CTS));
}

static udi_boolean_t
prio_allowed(port_t *p)
{
	return p->tx_prio != 0 && p->child == C_BOUND && !p->breaking &&
		p->k != K_BREAK_ON && p->k != K_LINE_DRAIN && p->k != K_LINE;
}

/* Is there something that could be sent? */
static udi_boolean_t
tx_ready(port_t *p)
{
	if (p->kind != P_SERIAL)
		return INPUT(p)->out_len > 0;
	return prio_allowed(p) || (p->tx_len > 0 && tx_allowed(p));
}

/* the next bytes to send */
static void
build_batch(port_t *p)
{
	udi_ubit8_t *m = p->mem, mask = (udi_ubit8_t)(0xFF >> (8 - p->bits));
	unsigned n = 0, off;
	int i;

	p->b_prio = p->b_q = 0;
	if (p->kind != P_SERIAL) {
		input_t *in = INPUT(p);

		while (n < in->out_len) {
			m[M_TX + n] = in->out[(in->out_head + n) % N_OUT];
			n++;
		}
		p->b_q = n;
	}
	if (prio_allowed(p)) {
		m[M_TX + n++] = (udi_ubit8_t)(p->tx_prio & mask);
		p->b_prio = p->tx_prio;
		p->tx_prio = 0;		/* another may come meanwhile */
	}
	if (p->kind == P_SERIAL && tx_allowed(p)) {
		off = p->tx_off;
		for (i = 0; i < p->tx_len && n < TXMAX; i++) {
			udi_x_serial_data_cb_t *cb =
				p->txq[(p->tx_head + i) % N_TXQ];

			/* five bits need zeroes above them */
			while (off < cb->count && n < TXMAX) {
				m[M_TX + n++] = cb->data[off++] & mask;
				p->b_q++;
			}
			off = 0;
		}
	}
	p->b_n = n;
	mset(m, M_TXN, n);
	mset(m, M_WR1, !port_on(p) ? 0 : (udi_ubit32_t)
	     (WR1_EXT | WR1_RX | (n > 0 ? WR1_TX : 0)));
	mset(m, M_WR15, wr15(p));
	mset(m, M_GONE, 0);
}

/*
 * Every ctrl and tx ack goes through these: a deferred op_abort must not act
 * on a cb that is back with the client, which may use it again.
 */
static void
abort_forget(port_t *p, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < p->n_abort; i++)
		if (p->abort_orig[i] == gcb) {
			p->abort_orig[i] = p->abort_orig[--p->n_abort];
			return;
		}
}

static udi_ubit8_t
modem_now(port_t *p)
{
	return (udi_ubit8_t)(p->lines | (p->rts ? UDI_X_SERIAL_RTS : 0) |
			     (p->dtr ? UDI_X_SERIAL_DTR : 0));
}

static void
ser_ctrl_ack(port_t *p, udi_x_serial_ctrl_cb_t *cb, udi_status_t st)
{
	abort_forget(p, UDI_GCB(cb));
	cb->modem = modem_now(p);
	udi_x_serial_ctrl_ack(cb, st);
}

static void
ser_tx_ack(port_t *p, udi_x_serial_data_cb_t *cb, udi_status_t st)
{
	abort_forget(p, UDI_GCB(cb));
	udi_x_serial_tx_ack(cb, st);
}

/* take the first tx_req off the queue */
static udi_x_serial_data_cb_t *
tx_pop(port_t *p)
{
	udi_x_serial_data_cb_t *cb = p->txq[p->tx_head];

	p->tx_head = (p->tx_head + 1) % N_TXQ;
	p->tx_len--;
	p->tx_off = 0;
	return cb;
}

/* the service wrote n bytes of the batch */
static void
tx_sent(port_t *p, unsigned n)
{
	if (p->b_prio && n > 0)
		n--;
	else if (p->tx_prio == 0)
		p->tx_prio = p->b_prio;	/* the transmitter was full */
	if (n > p->b_q)
		n = p->b_q;		/* flushed meanwhile */
	p->b_prio = p->b_q = 0;
	p->st_tx += n;
	/* also completes requests without data at the head */
	while (p->tx_len > 0) {
		unsigned left = p->txq[p->tx_head]->count - p->tx_off;

		if (n < left) {
			p->tx_off += n;
			return;
		}
		n -= left;
		ser_tx_ack(p, tx_pop(p), UDI_OK);
	}
}

/* answer every queued tx_req with st. count: the bytes sent */
static void
tx_abort_all(port_t *p, udi_status_t st)
{
	p->b_q = p->b_prio = 0;
	while (p->tx_len > 0) {
		udi_ubit8_t sent = (udi_ubit8_t)p->tx_off;
		udi_x_serial_data_cb_t *cb = tx_pop(p);

		cb->count = sent;
		ser_tx_ack(p, cb, st);
	}
}

/* ---- receive -------------------------------------------------------------- */

static void
ring_put(port_t *p, udi_ubit8_t ch, udi_ubit8_t f)
{
	unsigned i;

	if (p->r_len == RING) {
		p->pend_sw = TRUE;
		p->st_sw++;
		return;
	}
	if (p->pend_sw) {
		f |= UDI_X_SERIAL_RX_SW_OVERRUN;
		p->pend_sw = FALSE;
	}
	i = (p->r_head + p->r_len++) % RING;
	p->ring[i] = ch;
	p->ringf[i] = f;
	p->st_rx++;
}

/* RTS and XOFF, from the ring's level */
static void
throttle_check(port_t *p)
{
	if (!p->throttled && p->r_len >= p->r_high) {
		p->throttled = TRUE;
		if (p->flow & UDI_X_SERIAL_FLOW_XON_IN)
			p->tx_prio = 0x100U | p->xoff_c;
	} else if (p->throttled && p->r_len <= p->r_low) {
		p->throttled = FALSE;
		if (p->flow & UDI_X_SERIAL_FLOW_XON_IN)
			p->tx_prio = 0x100U | p->xon_c;
	} else {
		return;
	}
	if (p->flow & UDI_X_SERIAL_FLOW_RTS_CTS) {
		p->rts = !p->throttled;
		p->pending |= W_CTL;
	}
}

#define RX_ENDS		(UDI_X_SERIAL_RX_PARITY | UDI_X_SERIAL_RX_FRAMING | \
			 UDI_X_SERIAL_RX_BREAK | UDI_X_SERIAL_RX_OVERRUN)

/* hand buffered bytes and pending flags to the client */
static void
rx_flush(port_t *p)
{
	udi_x_serial_data_cb_t *cb;
	unsigned n;
	udi_ubit16_t f;

	while (p->child == C_BOUND && p->n_rx_free > 0 &&
	       !p->chip->suspended && (p->r_len > 0 || p->pend_modem ||
				       p->pend_gone || p->pend_lost)) {
		cb = p->rx_free[--p->n_rx_free];
		n = 0;
		f = 0;
		while (p->r_len > 0 && n < UDI_X_SERIAL_DATA_MAX) {
			udi_ubit8_t ef = p->ringf[p->r_head];

			/* SW_OVERRUN belongs to a batch's first byte */
			if (n > 0 && (ef & UDI_X_SERIAL_RX_SW_OVERRUN))
				break;
			cb->data[n++] = p->ring[p->r_head];
			f |= ef;
			p->r_head = (p->r_head + 1) % RING;
			p->r_len--;
			if (ef & RX_ENDS)
				break;
		}
		if (p->pend_modem)
			f |= UDI_X_SERIAL_RX_MODEM;
		if (p->pend_lost)
			f |= UDI_X_SERIAL_RX_STATE_LOST;
		p->pend_modem = p->pend_lost = FALSE;
		if (n == 0 && p->pend_gone) {
			f |= UDI_X_SERIAL_RX_GONE;	/* the last one */
			p->pend_gone = FALSE;
		}
		cb->count = (udi_ubit8_t)n;
		cb->flags = f;
		cb->modem = modem_now(p);
		cb->modem_delta = p->delta;
		p->delta = 0;
		cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
		cb->time.sec = cb->time.nsec = 0;
		udi_x_serial_rx_ind(cb);
	}
	if (!p->chip->gone)
		throttle_check(p);
}

/* Nothing answers any more: no register access from now on. */
static void
chip_gone(chip_t *c)
{
	int i;

	if (c->gone)
		return;
	c->gone = TRUE;
	udi_debug_printf("udi_z8530: the chip has gone\n");
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		p->pending = 0;
		p->svc_due = FALSE;
		if (p->kind != P_SERIAL) {
			in_chip_gone(p);
			continue;
		}
		if (p->child != C_BOUND)
			continue;
		tx_abort_all(p, UDI_STAT_NOT_RESPONDING);
		p->pend_gone = TRUE;
		rx_flush(p);
		ctrl_next(p);
	}
}

static void
break_put(port_t *p)
{
	p->st_brk++;
	ring_put(p, 0, UDI_X_SERIAL_RX_BREAK);
}

/* a received character of a serial port */
static void
receive(port_t *p, udi_ubit8_t rr1, udi_ubit8_t ch)
{
	udi_ubit8_t f = 0;

	/* the bits above are the parity and stop bits */
	ch &= (udi_ubit8_t)(0xFF >> (8 - p->bits));
	if (rr1 & RR1_FRAMING) {
		f = UDI_X_SERIAL_RX_FRAMING;
		p->st_fe++;
	} else if (rr1 & RR1_PARITY) {
		f = UDI_X_SERIAL_RX_PARITY;
		p->st_pe++;
	}
	if (rr1 & RR1_OVERRUN) {
		f |= UDI_X_SERIAL_RX_OVERRUN;
		p->st_oe++;
	}
	if (f == 0 && (p->flow & UDI_X_SERIAL_FLOW_XON_OUT) &&
	    (ch == p->xon_c || ch == p->xoff_c)) {
		p->peer_xoff = ch == p->xoff_c;
		return;
	}
	ring_put(p, ch, f);
}

/* the modem inputs in RR0 */
static udi_ubit8_t
lines_of(port_t *p, udi_ubit32_t rr0)
{
	unsigned flags = p->chip->variant->flags;

	if (flags & V_CTS_LOW)
		rr0 ^= RR0_CTS;
	return (udi_ubit8_t)((rr0 & RR0_CTS ? UDI_X_SERIAL_CTS : 0) |
			     (rr0 & RR0_DCD ? UDI_X_SERIAL_DCD : 0) |
			     ((flags & V_DSR) && (rr0 & RR0_SYNC) ?
			      UDI_X_SERIAL_DSR : 0));
}

static void
service_done(port_t *p)
{
	udi_ubit8_t *m = p->mem, now, delta;
	unsigned n = mget(m, M_RXN), done = mget(m, M_TXDONE), i;
	udi_ubit32_t st = mget(m, M_ST), st2 = mget(m, M_ST2);
	udi_boolean_t drop = p->drop_rx || !port_on(p), report;

	if (mget(m, M_GONE)) {
		p->b_prio = p->b_q = 0;
		chip_gone(p->chip);
		return;
	}
	p->drop_rx = FALSE;
	p->tx_idle = (mget(m, M_RR1) & RR1_ALL_SENT) != 0 &&
		(st2 & RR0_TX) != 0;
	p->tx_wait = done < p->b_n;

	/*
	 * A break shows in RR0 while it lasts, and leaves one zero character in
	 * the FIFO when it ends. That character is not data. If all is over by
	 * now, its place is where the break was.
	 */
	report = !p->in_break && ((st | st2) & RR0_BREAK) != 0;
	p->in_break = (st2 & RR0_BREAK) != 0;
	if (report)
		p->break_nul = TRUE;
	for (i = 0; i < n && i < RXMAX; i++) {
		udi_ubit8_t rr1 = m[M_RX + 2 * i], ch = m[M_RX + 2 * i + 1];

		if (p->break_nul && !p->in_break && ch == 0) {
			p->break_nul = FALSE;
			if (report && !drop && p->kind == P_SERIAL)
				break_put(p);
			report = FALSE;
			continue;
		}
		if (drop)
			continue;
		if (p->kind == P_SERIAL)
			receive(p, rr1, ch);
		else
			in_receive(p, rr1, ch);
	}
	if (p->kind != P_SERIAL) {
		if (report && p->kind == P_MOUSE)
			mouse_next_baud(p);
		in_sent(p, done);
		return;
	}
	if (report && !drop)
		break_put(p);

	now = lines_of(p, st2);
	delta = (udi_ubit8_t)((lines_of(p, st) ^ p->lines) | (now ^ p->lines));
	p->lines = now;
	if (delta != 0 && p->child == C_BOUND) {
		p->st_cts += (delta & UDI_X_SERIAL_CTS) != 0;
		p->st_dsr += (delta & UDI_X_SERIAL_DSR) != 0;
		p->st_dcd += (delta & UDI_X_SERIAL_DCD) != 0;
		p->delta |= delta;
		p->pend_modem = TRUE;
	}
	tx_sent(p, done);
	rx_flush(p);
}

/* what W_LINE writes, from our copy. Modes, clock and rate come before
 * the enables. */
static void
line_run(port_t *p)
{
	udi_boolean_t on = port_on(p);
	unsigned brg = p->chip->variant->flags & V_RTXC ? 0 : WR14_BRG_PCLK;

	mset(p->mem, M_NW, 0);
	put(p, 1, 0);
	put(p, 15, 0);
	put(p, 4, p->wr4);
	put(p, 3, wr3(p) & ~WR3_RX_ON);
	put(p, 5, wr5(p) & ~WR5_TX_ON);
	put(p, 10, 0);
	put(p, 11, WR11_BRG);
	put(p, 14, brg);
	put(p, 12, p->tc & 0xFF);
	put(p, 13, p->tc >> 8);
	put(p, 14, brg | WR14_BRG_ON);
	put(p, 3, wr3(p));
	put(p, 5, wr5(p));
	put(p, 0, CMD_RES_EXT);		/* it latches twice */
	put(p, 0, CMD_RES_EXT);
	put(p, 0, CMD_RES_ERR);
	put(p, 0, CMD_RES_TX);
	put(p, 15, wr15(p));
	put(p, 1, on ? WR1_EXT | WR1_RX : 0);
	p->svc_due = on;
	p->tx_wait = FALSE;
	run(p, L_WRITE);
}

static void
suspend_try(chip_t *c)
{
	udi_mgmt_cb_t *m = c->suspend_mgmt;
	int i;

	if (m == NULL || c->busy)
		return;
	for (i = 0; i < N_PORT; i++)
		if (c->port[i]->busy || (c->port[i]->pending & W_OFF))
			return;
	c->suspend_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
eng_kick(port_t *p)
{
	chip_t *c = p->chip;

	if (p->busy)
		return;
	if (c->gone) {
		p->pending = 0;
		p->svc_due = FALSE;
	}
	if (p->pending & W_OFF) {
		p->pending &= ~W_OFF;
		mset(p->mem, M_NW, 0);
		put(p, 1, 0);
		put(p, 15, 0);
		put(p, 3, wr3(p) & ~WR3_RX_ON);
		run(p, L_WRITE);
		return;
	}
	if (c->suspended) {
		/* a client that leaves meanwhile need not wait: RESUME writes
		 * everything */
		if (p->child == C_UNBINDING && p->kind == P_SERIAL) {
			p->pending = 0;
			p->breaking = FALSE;
			if (p->cur != NULL)
				ctrl_ack(p, UDI_STAT_TERMINATED);
			child_unbind_try(p);
		}
		suspend_try(c);
		return;
	}
	if (p->pending & W_LINE) {
		p->pending = 0;
		line_run(p);
		return;
	}
	if (p->pending & W_CTL) {
		p->pending = 0;
		mset(p->mem, M_NW, 0);
		if (!port_on(p)) {
			put(p, 1, 0);
			put(p, 15, 0);
			put(p, 0, CMD_RES_TX);
		}
		put(p, 3, wr3(p));
		put(p, 5, wr5(p));
		run(p, L_WRITE);
		return;
	}
	if (p->k == K_LINE || p->k == K_BREAK_ON || p->k == K_BREAK_OFF) {
		ctrl_next(p);
		if (p->busy)
			return;
	}
	if (!c->gone && (p->svc_due || (!p->tx_wait && tx_ready(p)))) {
		p->svc_due = FALSE;
		build_batch(p);
		run(p, L_SERVICE);
		return;
	}
	if (p->child == C_UNBINDING && p->kind == P_SERIAL)
		child_unbind_try(p);
	if (c->unbind_mgmt != NULL)
		teardown_try(c);
}

/* ---- the timer ------------------------------------------------------------ */

static void
tick(void *context, udi_ubit32_t nmissed)
{
	chip_t *c = context;
	int i;

	c->ticks += 1 + nmissed;
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (!port_on(p))
			continue;
		if (p->kind != P_SERIAL)
			in_tick(p);
		p->svc_due = TRUE;
		p->tx_wait = FALSE;
		eng_kick(p);
		if (p->k == K_LINE_DRAIN || p->k == K_DRAIN ||
		    p->k == K_BREAK_DRAIN) {
			ctrl_next(p);
			eng_kick(p);
		}
	}
}

static void
tick_start(chip_t *c)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = TICK_MS * 1000000UL;
	c->tick_on = TRUE;
	udi_timer_start_repeating(tick, c->tick_gcb, t);
}

static void
tick_stop(chip_t *c)
{
	if (c->tick_on)
		udi_timer_cancel(c->tick_gcb);
	c->tick_on = FALSE;
}

/* ---- control requests ----------------------------------------------------- */

static void
ctrl_ack(port_t *p, udi_status_t st)
{
	udi_x_serial_ctrl_cb_t *cb = p->cur;

	p->cur = NULL;
	p->k = K_NONE;
	p->cur_st = UDI_OK;
	ser_ctrl_ack(p, cb, st);
}

static void
brk_timer(udi_cb_t *gcb)
{
	port_t *p = gcb->context;

	p->brk_timing = FALSE;
	if (p->k == K_BREAK_WAIT)
		p->k = K_BREAK_OFF;
	eng_kick(p);
}

static void
brk_timer_stop(port_t *p)
{
	if (p->brk_timing)
		udi_timer_cancel(p->brk_gcb);
	p->brk_timing = FALSE;
}

/* Can SET_LINE's settings be used? If so and with apply, they go into p. */
static udi_status_t
line_from(port_t *p, const udi_x_serial_ctrl_cb_t *cb, udi_boolean_t apply)
{
	udi_ubit32_t tc, rate = 0;
	udi_ubit8_t mode = WR4_X16;

	if (cb->flow & ~(UDI_X_SERIAL_FLOW_RTS_CTS |
			 UDI_X_SERIAL_FLOW_XON_XOFF))
		return UDI_STAT_NOT_SUPPORTED;
	tc = time_constant(p->chip->clock, cb->baud, &rate);
	if (tc > 0xFFFF || cb->data_bits < 5 || cb->data_bits > 8 ||
	    cb->xoff_limit > RING || cb->xon_limit > RING ||
	    (cb->xoff_limit != 0 && cb->xon_limit >= cb->xoff_limit))
		return UDI_STAT_INVALID_STATE;
	if (cb->parity == UDI_X_SERIAL_PARITY_ODD)
		mode |= WR4_PARITY;
	else if (cb->parity == UDI_X_SERIAL_PARITY_EVEN)
		mode |= WR4_PARITY | WR4_EVEN;
	else if (cb->parity != UDI_X_SERIAL_PARITY_NONE)
		return UDI_STAT_INVALID_STATE;	/* the chip has no other */
	if (cb->stop_bits == UDI_X_SERIAL_STOP_1)
		mode |= WR4_STOP_1;
	else if (cb->stop_bits == UDI_X_SERIAL_STOP_2)
		mode |= WR4_STOP_2;
	else if (cb->stop_bits == UDI_X_SERIAL_STOP_1_5 && cb->data_bits == 5)
		mode |= WR4_STOP_1_5;
	else
		return UDI_STAT_INVALID_STATE;
	if (!apply)
		return UDI_OK;

	p->wr4 = mode;
	p->bits = cb->data_bits;
	p->tc = (udi_ubit16_t)tc;
	p->rate = rate;
	if (cb->flow != p->flow) {
		/* leaving a flow mode releases what it held */
		p->peer_xoff = FALSE;
		if (p->throttled && (p->flow & UDI_X_SERIAL_FLOW_XON_IN))
			p->tx_prio = 0x100U | p->xon_c;
		if (p->flow & UDI_X_SERIAL_FLOW_RTS_CTS)
			p->rts = TRUE;
		p->throttled = FALSE;
		p->flow = cb->flow;
	}
	p->xon_c = cb->xon_char != 0 ? cb->xon_char : XON;
	p->xoff_c = cb->xoff_char != 0 ? cb->xoff_char : XOFF;
	p->r_high = cb->xoff_limit != 0 ? cb->xoff_limit : RING_HIGH;
	p->r_low = cb->xon_limit != 0 ? cb->xon_limit : RING_LOW;
	if (p->r_low >= p->r_high)
		p->r_low = p->r_high / 2;
	return UDI_OK;
}

/* everything queued has left the wire */
static udi_boolean_t
tx_drained(port_t *p)
{
	return p->tx_len == 0 && p->tx_prio == 0 && p->b_prio == 0 &&
		p->tx_idle;
}

/* Start the next queued request, or move the current one along. */
static void
ctrl_next(port_t *p)
{
	udi_x_serial_ctrl_cb_t *cb;
	udi_ubit32_t limit;
	udi_status_t st;
	udi_time_t t;

	for (;;) {
		if (p->chip->suspended)
			return;
		if (p->cur == NULL) {
			if (p->c_len == 0)
				return;
			p->cur = p->ctrlq[p->c_head];
			p->c_head = (p->c_head + 1) % N_CTRLQ;
			p->c_len--;
			p->k = K_NONE;
			p->cur_st = UDI_OK;
		}
		cb = p->cur;
		if (p->chip->gone) {
			brk_timer_stop(p);
			p->breaking = FALSE;
			ctrl_ack(p, UDI_STAT_NOT_RESPONDING);
			continue;
		}
		switch (p->k) {
		case K_NONE:
			switch (cb->op) {
			case UDI_X_SERIAL_CTRL_SET_LINE:
				st = line_from(p, cb, FALSE);
				if (st != UDI_OK) {
					ctrl_ack(p, st);
					continue;
				}
				p->k = K_LINE_DRAIN;
				break;
			case UDI_X_SERIAL_CTRL_BREAK:
				if (cb->arg < 1 || cb->arg > 10000) {
					ctrl_ack(p, UDI_STAT_INVALID_STATE);
					continue;
				}
				p->k = K_BREAK_DRAIN;
				break;
			case UDI_X_SERIAL_CTRL_DRAIN:
				p->k = K_DRAIN;
				break;
			default:
				ctrl_ack(p, UDI_STAT_NOT_SUPPORTED);
				continue;
			}
			p->t0 = p->chip->ticks;
			p->tx_idle = FALSE;	/* the next service knows */
			p->svc_due = TRUE;
			continue;
		case K_LINE_DRAIN:
			/* new settings must not hit a character on its way.
			 * The queue waits. */
			if ((!p->tx_idle || p->busy) &&
			    p->chip->ticks - p->t0 < LINE_WAIT)
				return;
			p->k = K_LINE;
			/* FALLTHROUGH */
		case K_LINE:
			if (p->busy)
				return;
			p->k = K_DONE;
			/* not earlier: SET_MODEM writes WR5 from our copy */
			(void)line_from(p, cb, TRUE);
			line_run(p);
			return;
		case K_DRAIN:
		case K_BREAK_DRAIN:
			if (!tx_drained(p)) {
				limit = p->k == K_DRAIN ? cb->arg :
					UDI_X_SERIAL_BREAK_DRAIN_MS;
				if (limit == 0 || (p->chip->ticks - p->t0) *
				    TICK_MS < limit)
					return;
				ctrl_ack(p, UDI_STAT_TIMEOUT);
				continue;
			}
			if (p->k == K_DRAIN) {
				ctrl_ack(p, UDI_OK);
				continue;
			}
			p->k = K_BREAK_ON;
			/* FALLTHROUGH */
		case K_BREAK_ON:
			if (p->busy)
				return;
			p->breaking = TRUE;
			p->k = K_BREAK_WAIT;
			t.seconds = cb->arg / 1000;
			t.nanoseconds = (cb->arg % 1000) * 1000000UL;
			p->brk_timing = TRUE;
			udi_timer_start(brk_timer, p->brk_gcb, t);
			mset(p->mem, M_NW, 0);
			put(p, 5, wr5(p));
			run(p, L_WRITE);
			return;
		case K_BREAK_WAIT:
			return;
		case K_BREAK_OFF:
			if (p->busy)
				return;
			p->breaking = FALSE;
			p->k = K_DONE;
			mset(p->mem, M_NW, 0);
			put(p, 5, wr5(p));
			run(p, L_WRITE);
			return;
		default:		/* K_DONE */
			if (cb->op == UDI_X_SERIAL_CTRL_SET_LINE)
				cb->baud = p->rate;
			ctrl_ack(p, p->cur_st);
			continue;
		}
	}
}

/* The requests that never wait behind a DRAIN or a BREAK. TRUE if cb was one. */
static udi_boolean_t
ctrl_immediate(port_t *p, udi_x_serial_ctrl_cb_t *cb)
{
	switch (cb->op) {
	case UDI_X_SERIAL_CTRL_SET_MODEM:
		if (cb->modem_mask & UDI_X_SERIAL_DTR)
			p->dtr = (cb->modem & UDI_X_SERIAL_DTR) != 0;
		/* with RTS/CTS flow control RTS is ours */
		if ((cb->modem_mask & UDI_X_SERIAL_RTS) &&
		    !(p->flow & UDI_X_SERIAL_FLOW_RTS_CTS))
			p->rts = (cb->modem & UDI_X_SERIAL_RTS) != 0;
		p->pending |= W_CTL;
		break;
	case UDI_X_SERIAL_CTRL_GET_MODEM:
		break;
	case UDI_X_SERIAL_CTRL_SEND_XCHAR:
		p->tx_prio = 0x100U | (cb->arg & 0xFF);
		break;
	case UDI_X_SERIAL_CTRL_FLUSH:
		if (cb->arg & UDI_X_SERIAL_FLUSH_RX) {
			p->r_head = p->r_len = 0;
			p->pend_sw = FALSE;
			p->drop_rx = p->svc_due = TRUE;
		}
		if (cb->arg & UDI_X_SERIAL_FLUSH_TX) {
			/* The chip's few characters leave: a reset of the
			 * channel would be the only way to stop them. */
			p->tx_prio = 0;
			tx_abort_all(p, UDI_STAT_ABORTED);
			if (p->k == K_DRAIN || p->k == K_BREAK_DRAIN)
				ctrl_ack(p, UDI_STAT_ABORTED);
		}
		throttle_check(p);
		break;
	default:
		return FALSE;
	}
	eng_kick(p);
	ser_ctrl_ack(p, cb, UDI_OK);
	return TRUE;
}

/*
 * udi_channel_op_abort on a ctrl_req or tx_req: a drain ends, a running break
 * is cut short, a queued request is taken out, all ABORTED. What the chip is
 * already working on finishes.
 */
static void
op_abort(port_t *p, udi_cb_t *orig)
{
	int i, j;
	unsigned before;

	if (p->cur != NULL && UDI_GCB(p->cur) == orig) {
		if (p->k == K_DRAIN || p->k == K_BREAK_DRAIN) {
			ctrl_ack(p, UDI_STAT_ABORTED);
			ctrl_next(p);
		} else if (p->k == K_BREAK_WAIT) {
			brk_timer_stop(p);
			p->cur_st = UDI_STAT_ABORTED;
			p->k = K_BREAK_OFF;
		}
		eng_kick(p);
		return;
	}
	for (i = 0; i < p->c_len; i++) {
		udi_x_serial_ctrl_cb_t *cb = p->ctrlq[(p->c_head + i) % N_CTRLQ];

		if (UDI_GCB(cb) != orig)
			continue;
		for (j = i; j + 1 < p->c_len; j++)
			p->ctrlq[(p->c_head + j) % N_CTRLQ] =
				p->ctrlq[(p->c_head + j + 1) % N_CTRLQ];
		p->c_len--;
		ser_ctrl_ack(p, cb, UDI_STAT_ABORTED);
		return;
	}
	for (i = 0, before = 0; i < p->tx_len; i++) {
		udi_x_serial_data_cb_t *cb = p->txq[(p->tx_head + i) % N_TXQ];

		if (UDI_GCB(cb) != orig) {
			before += cb->count - (i == 0 ? p->tx_off : 0);
			continue;
		}
		/* partly sent, or in the batch being written */
		if ((i == 0 && p->tx_off > 0) || before < p->b_q)
			return;
		for (j = i; j + 1 < p->tx_len; j++)
			p->txq[(p->tx_head + j) % N_TXQ] =
				p->txq[(p->tx_head + j + 1) % N_TXQ];
		p->tx_len--;
		cb->count = 0;
		ser_tx_ack(p, cb, UDI_STAT_ABORTED);
		return;
	}
}

/* ---- trans completion ----------------------------------------------------- */

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	port_t *p = gcb->context;

	(void)buf; (void)result;
	p->busy = FALSE;
	if (st != UDI_OK)
		chip_gone(p->chip);
	ctrl_next(p);
	eng_kick(p);
}

static void
svc_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	port_t *p = gcb->context;

	(void)buf; (void)result;
	p->busy = FALSE;
	if (st != UDI_OK)		/* mem has old results */
		mset(p->mem, M_GONE, 1);
	service_done(p);
	ctrl_next(p);
	eng_kick(p);
}

/* ---- interrupts ----------------------------------------------------------- */

static void
z_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	chip_t *c = UDI_GCB(cb)->context;
	int i;

	(void)flags;
	udi_intr_event_rdy(cb);
	/* Both are masked now, whoever interrupted. */
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (!port_on(p) || c->gone || c->teardown != T_NONE)
			continue;
		p->svc_due = TRUE;
		p->tx_wait = FALSE;
		eng_kick(p);
	}
}

static void
z_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_serial provider ops -------------------------------------------- */

/* the port a child's channel belongs to */
static port_t *
port_of(udi_cb_t *gcb)
{
	z_chan_t *ch = gcb->context;

	return ch->chip->port[ch->child_ID];
}

static void
abort_stop(port_t *p)
{
	if (p->abort_timing)
		udi_timer_cancel(p->abort_gcb);
	p->abort_timing = FALSE;
	p->n_abort = 0;
}

static void
abort_timer(udi_cb_t *gcb)
{
	port_t *p = gcb->context;

	p->abort_timing = FALSE;
	while (p->n_abort > 0 && p->child == C_BOUND)
		op_abort(p, p->abort_orig[--p->n_abort]);
	p->n_abort = 0;
}

/* The client has gone without an unbind_req. Its cbs are freed, as there is
 * nobody to answer. */
static void
ser_child_closed(port_t *p)
{
	if (p->child == C_NONE)
		return;
	abort_stop(p);
	while (p->tx_len > 0)
		udi_cb_free(UDI_GCB(tx_pop(p)));
	p->b_q = p->b_prio = 0;
	p->tx_prio = 0;
	while (p->c_len > 0) {
		udi_cb_free(UDI_GCB(p->ctrlq[p->c_head]));
		p->c_head = (p->c_head + 1) % N_CTRLQ;
		p->c_len--;
	}
	if (p->cur != NULL)
		udi_cb_free(UDI_GCB(p->cur));
	p->cur = NULL;
	p->k = K_NONE;
	brk_timer_stop(p);
	p->breaking = FALSE;
	if (p->child == C_BINDING) {
		p->child = C_NONE;	/* rx_got finishes the job */
		return;
	}
	while (p->n_rx_free > 0)
		udi_cb_free(UDI_GCB(p->rx_free[--p->n_rx_free]));
	p->n_rx = 0;
	if (p->unbind_cb != NULL)
		udi_cb_free(UDI_GCB(p->unbind_cb));
	p->unbind_cb = NULL;
	p->child = C_NONE;
	p->dtr = p->rts = FALSE;
	p->pending = p->chip->gone ? 0 : W_CTL;	/* also ends a break */
	eng_kick(p);
}

static void
z_ser_channel_event_ind(udi_channel_event_cb_t *cb)
{
	port_t *p = UDI_GCB(cb)->context != NULL ? port_of(UDI_GCB(cb)) : NULL;
	udi_time_t t;

	if (cb->event == UDI_CHANNEL_CLOSED && p != NULL &&
	    UDI_GCB(cb)->channel == p->chan) {
		ser_child_closed(p);
		if (p->chip->unbind_mgmt != NULL)
			teardown_try(p->chip);
	} else if (cb->event == UDI_CHANNEL_OP_ABORTED && p != NULL &&
		   p->child == C_BOUND) {
		/* Complete the event first and act a moment later: env/common
		 * cannot take the answer to the aborted request from inside
		 * this handler. */
		if (p->n_abort < N_ABORTQ)
			p->abort_orig[p->n_abort++] = cb->params.orig_cb;
		if (!p->abort_timing) {
			t.seconds = 0;
			t.nanoseconds = 1000000UL;
			p->abort_timing = TRUE;
			udi_timer_start(abort_timer, p->abort_gcb, t);
		}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

/* 8 data bits, no parity, one stop bit */
static void
line_default(port_t *p, udi_ubit32_t baud)
{
	p->wr4 = WR4_X16 | WR4_STOP_1;
	p->bits = 8;
	/* bind has made sure of 9600, and the slower ones come closer */
	p->tc = (udi_ubit16_t)time_constant(p->chip->clock, baud, &p->rate);
	p->flow = UDI_X_SERIAL_FLOW_NONE;
	p->xon_c = XON;
	p->xoff_c = XOFF;
	p->r_high = RING_HIGH;
	p->r_low = RING_LOW;
}

static void
rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	port_t *p = port_of(gcb);
	udi_x_serial_bind_cb_t *b = UDI_MCB(gcb, udi_x_serial_bind_cb_t);

	if (new_cb != NULL) {
		new_cb->context = gcb->context;
		p->rx_free[p->n_rx_free++] =
			UDI_MCB(new_cb, udi_x_serial_data_cb_t);
		p->n_rx++;
	}
	if (p->child == C_NONE) {	/* the client went meanwhile */
		while (p->n_rx_free > 0)
			udi_cb_free(UDI_GCB(p->rx_free[--p->n_rx_free]));
		p->n_rx = 0;
		udi_cb_free(gcb);
		if (p->chip->unbind_mgmt != NULL)
			teardown_try(p->chip);
		return;
	}
	if (p->n_rx < N_RX) {
		udi_cb_alloc(rx_got, gcb, Z_CB_RX, p->chan);
		return;
	}
	line_default(p, 9600);
	p->peer_xoff = p->throttled = FALSE;
	p->tx_prio = 0;
	p->r_head = p->r_len = 0;
	p->pend_sw = p->pend_modem = p->pend_lost = FALSE;
	p->pend_gone = p->chip->gone;
	p->in_break = p->break_nul = FALSE;
	p->delta = 0;
	p->st_rx = p->st_tx = p->st_oe = p->st_sw = 0;
	p->st_pe = p->st_fe = p->st_brk = 0;
	p->st_cts = p->st_dsr = p->st_dcd = 0;
	p->dtr = p->rts = TRUE;
	p->drop_rx = TRUE;	/* what is left from before */
	p->child = C_BOUND;
	b->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
	b->max_req = N_TXQ;
	b->n_ind = N_RX;
	b->instance_flags = 0;
	b->kind = UDI_X_SERIAL_KIND_UART;
	b->type = UDI_X_SERIAL_TYPE_OTHER;
	b->caps = UDI_X_SERIAL_CAP_RTS_CTS | UDI_X_SERIAL_CAP_XON_XOFF |
		UDI_X_SERIAL_CAP_MODEM | UDI_X_SERIAL_CAP_BREAK |
		UDI_X_SERIAL_CAP_ERR_PRECISE;
	b->fifo_size = 1;	/* 4 in a Z85230 */
	b->max_xfer = UDI_X_SERIAL_DATA_MAX;
	b->max_baud = p->chip->clock / 64;
	b->min_baud = p->chip->clock / (32 * 0x10001UL) + 1;
	udi_x_serial_bind_ack(b, UDI_OK);
	p->pending |= W_LINE;
	eng_kick(p);
	rx_flush(p);
}

static void
z_ser_bind_req(udi_x_serial_bind_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_SERIAL_VERSION_CURRENT) {
		cb->meta_version = UDI_X_SERIAL_VERSION_CURRENT;
		udi_x_serial_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (p->child != C_NONE || !p->chip->bound || p->chip->gone ||
	    p->chip->unbind_mgmt != NULL) {
		udi_x_serial_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	p->child = C_BINDING;
	p->chan = UDI_GCB(cb)->channel;
	p->n_rx = p->n_rx_free = 0;
	rx_got(UDI_GCB(cb), NULL);
}

static void
child_unbind_try(port_t *p)
{
	udi_x_serial_bind_cb_t *cb = p->unbind_cb;

	if (cb == NULL || p->n_rx_free < p->n_rx || p->cur != NULL ||
	    p->busy || p->pending != 0)
		return;
	p->unbind_cb = NULL;
	while (p->n_rx_free > 0)
		udi_cb_free(UDI_GCB(p->rx_free[--p->n_rx_free]));
	p->n_rx = 0;
	p->child = C_NONE;
	udi_x_serial_unbind_ack(cb);
	if (p->chip->unbind_mgmt != NULL)
		teardown_try(p->chip);
}

static void
z_ser_unbind_req(udi_x_serial_bind_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (p->child != C_BOUND) {
		udi_x_serial_unbind_ack(cb);
		return;
	}
	p->child = C_UNBINDING;
	p->unbind_cb = cb;
	abort_stop(p);
	p->tx_prio = 0;
	tx_abort_all(p, UDI_STAT_TERMINATED);
	while (p->c_len > 0) {
		udi_x_serial_ctrl_cb_t *ctrl = p->ctrlq[p->c_head];

		p->c_head = (p->c_head + 1) % N_CTRLQ;
		p->c_len--;
		ser_ctrl_ack(p, ctrl, UDI_STAT_TERMINATED);
	}
	/* A break ends now. What the chip is working on finishes. */
	if (p->k == K_DRAIN || p->k == K_BREAK_DRAIN || p->k == K_LINE_DRAIN) {
		ctrl_ack(p, UDI_STAT_TERMINATED);
	} else if (p->k == K_BREAK_WAIT) {
		brk_timer_stop(p);
		p->cur_st = UDI_STAT_TERMINATED;
		p->k = K_BREAK_OFF;
	}
	p->dtr = p->rts = FALSE;
	p->svc_due = FALSE;
	if (!p->chip->gone)
		p->pending |= W_CTL;
	eng_kick(p);
	child_unbind_try(p);
}

static void
z_ser_ctrl_req(udi_x_serial_ctrl_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (p->child != C_BOUND) {
		ser_ctrl_ack(p, cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (p->chip->gone) {
		ser_ctrl_ack(p, cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (ctrl_immediate(p, cb))
		return;
	if (p->c_len == N_CTRLQ) {
		ser_ctrl_ack(p, cb, UDI_STAT_BUSY);
		return;
	}
	p->ctrlq[(p->c_head + p->c_len) % N_CTRLQ] = cb;
	p->c_len++;
	if (p->cur == NULL)
		ctrl_next(p);
	eng_kick(p);
}

static void
z_ser_tx_req(udi_x_serial_data_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));
	udi_status_t st = p->child != C_BOUND ||
		cb->count > UDI_X_SERIAL_DATA_MAX ? UDI_STAT_INVALID_STATE :
		p->chip->gone ? UDI_STAT_NOT_RESPONDING :
		p->tx_len == N_TXQ ? UDI_STAT_BUSY : UDI_OK;

	if (st != UDI_OK) {
		cb->count = 0;
		ser_tx_ack(p, cb, st);
		return;
	}
	p->txq[(p->tx_head + p->tx_len) % N_TXQ] = cb;
	p->tx_len++;
	eng_kick(p);
}

static void
z_ser_rx_res(udi_x_serial_data_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (p->n_rx_free < N_RX)
		p->rx_free[p->n_rx_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));
	if (p->child == C_UNBINDING) {
		child_unbind_try(p);
		return;
	}
	rx_flush(p);
	eng_kick(p);
}

static void
z_ser_info_req(udi_x_serial_info_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	cb->rx_bytes = p->st_rx;
	cb->tx_bytes = p->st_tx;
	cb->overruns = p->st_oe;
	cb->sw_overruns = p->st_sw;
	cb->parity_errs = p->st_pe;
	cb->framing_errs = p->st_fe;
	cb->breaks = p->st_brk;
	cb->cts = p->st_cts;
	cb->dsr = p->st_dsr;
	cb->rng = 0;
	cb->dcd = p->st_dcd;
	udi_x_serial_info_ack(cb, p->child == C_BOUND ? UDI_OK :
			      UDI_STAT_INVALID_STATE);
}

/* ---- keyboard and mouse: events ------------------------------------------- */

/*
 * Tell the client what it does not know yet. Without a free cb the changes
 * wait, and the next batch says DROPPED as intermediate states may be gone.
 */
static void
in_report(port_t *p)
{
	input_t *in = INPUT(p);
	udi_x_input_event_cb_t *cb;
	udi_boolean_t changed;

	while (p->child == C_BOUND) {
		in->held = FALSE;
		changed = in->state_lost || (p->kind == P_KBD ?
			sun_kbd_pending(&in->kbd) :
			sun_mouse_pending(&in->mouse));
		if (!changed && !in->pend_gone)
			return;
		if (in->n_ev_free == 0) {
			in->held = TRUE;
			in->dropped |= changed;
			return;
		}
		cb = in->ev_free[--in->n_ev_free];
		cb->count = cb->flags = 0;
		if (changed) {
			cb->count = (udi_ubit8_t)(p->kind == P_KBD ?
				sun_kbd_events(&in->kbd, cb->ev) :
				sun_mouse_events(&in->mouse, cb->ev));
			cb->flags = (udi_ubit8_t)
				((in->dropped ? UDI_X_INPUT_DROPPED : 0) |
				 (in->state_lost ? UDI_X_INPUT_STATE_LOST : 0));
			in->dropped = in->state_lost = FALSE;
		} else {
			cb->flags = UDI_X_INPUT_GONE;	/* the last one */
			in->pend_gone = FALSE;
		}
		cb->frame_seq = in->frame++;
		cb->ev_time.sec = cb->ev_time.nsec = 0;
		udi_x_input_event_ind(cb);
	}
}

/* everything is released, and the client is told */
static void
in_lost(port_t *p)
{
	input_t *in = INPUT(p);

	sun_kbd_reset(&in->kbd);
	sun_mouse_reset(&in->mouse);
	in->state_lost = p->child == C_BOUND;
	in_report(p);
}

/* ---- keyboard: commands --------------------------------------------------- */

/* The keyboard does not acknowledge a command. More than N_OUT bytes only
 * come together if it restarts all the time, and then nothing matters. */
static void
kbd_send(port_t *p, udi_ubit8_t b)
{
	input_t *in = INPUT(p);

	if (in->out_len == N_OUT)
		return;
	if (in->out_len == 0)
		in->out_t0 = p->chip->ticks;
	in->out[(in->out_head + in->out_len++) % N_OUT] = b;
}

static void
kbd_leds(port_t *p)
{
	kbd_send(p, SUN_C_LEDS);
	kbd_send(p, sun_kbd_leds(INPUT(p)->leds));
}

/* Ask who is there. A keyboard that is plugged in later says so itself. */
static void
kbd_ask(port_t *p)
{
	input_t *in = INPUT(p);

	in->asked = TRUE;
	in->ask_t0 = p->chip->ticks;
	kbd_send(p, SUN_C_RESET);
}

/* one LED request at a time, behind what is under way */
static void
led_next(port_t *p)
{
	input_t *in = INPUT(p);

	if (in->led_cb != NULL || in->led_len == 0 || in->out_len > 0 ||
	    p->chip->suspended)
		return;
	in->led_cb = in->ledq[in->led_head];
	in->led_head = (in->led_head + 1) % N_LED;
	in->led_len--;
	in->leds = in->led_cb->arg;
	kbd_leds(p);
}

static void
led_ack(port_t *p, udi_status_t st)
{
	input_t *in = INPUT(p);
	udi_x_input_ctrl_cb_t *cb = in->led_cb;

	in->led_cb = NULL;
	if (cb != NULL)
		udi_x_input_ctrl_ack(cb, st);
}

/* the chip took n bytes */
static void
in_sent(port_t *p, unsigned n)
{
	input_t *in = INPUT(p);

	if (n > p->b_q)
		n = p->b_q;
	if (n > in->out_len)
		n = in->out_len;	/* given up meanwhile */
	p->b_q = 0;
	if (n > 0) {
		in->out_head = (in->out_head + n) % N_OUT;
		in->out_len -= n;
		in->out_t0 = p->chip->ticks;
	}
	if (in->out_len == 0) {
		led_ack(p, UDI_OK);
		led_next(p);
	}
}

static void
in_tick(port_t *p)
{
	input_t *in = INPUT(p);
	udi_ubit32_t now = p->chip->ticks;

	if (p->kind != P_KBD)
		return;
	if (in->out_len > 0 && now - in->out_t0 > KBD_STUCK && !p->busy) {
		udi_debug_printf("udi_z8530: the transmitter for the keyboard "
				 "is stuck\n");
		in->out_len = 0;
		led_ack(p, UDI_STAT_TIMEOUT);
		led_next(p);
	}
	if (in->asked && in->out_len == 0 && now - in->ask_t0 > KBD_ANSWER) {
		if (++in->tries < KBD_TRIES) {
			kbd_ask(p);
		} else {
			in->asked = FALSE;
			udi_debug_printf("udi_z8530: no keyboard answers\n");
		}
	}
}

/* ---- keyboard and mouse: bytes -------------------------------------------- */

/* A mouse has one of these rates and does not say which. */
static const udi_ubit16_t mouse_baud[] = { 1200, 2400, 4800, 9600 };
#define MOUSE_BAUD_FIRST	2	/* that of a type 5 */

/* It sends at another rate: framing errors, or what looks like a break. */
static void
mouse_next_baud(port_t *p)
{
	input_t *in = INPUT(p);

	in->mouse.n = 0;
	/* those of a new rate's first moment are leftovers */
	if (p->chip->ticks - in->last_error <= PACKET_GAP)
		return;
	in->last_error = p->chip->ticks;
	in->baud_i = (in->baud_i + 1) % (int)NELEM(mouse_baud);
	line_default(p, mouse_baud[in->baud_i]);
	p->drop_rx = TRUE;
	p->pending |= W_LINE;
}

static void
in_receive(port_t *p, udi_ubit8_t rr1, udi_ubit8_t ch)
{
	input_t *in = INPUT(p);

	if (p->kind == P_MOUSE) {
		if (rr1 & RR1_FRAMING) {
			mouse_next_baud(p);
			return;
		}
		/* A lost byte must not shift all later ones. */
		if ((rr1 & RR1_OVERRUN) ||
		    p->chip->ticks - in->last_byte > PACKET_GAP)
			in->mouse.n = 0;
		in->last_byte = p->chip->ticks;
		if (sun_mouse_byte(&in->mouse, ch) == SUN_CHANGED)
			in_report(p);
		return;
	}
	if (rr1 & RR1_FRAMING)
		return;
	switch (sun_kbd_byte(&in->kbd, ch)) {
	case SUN_CHANGED:
		in_report(p);
		return;
	case SUN_RESTARTED:
		if (!in->asked) {
			udi_debug_printf("udi_z8530: the keyboard restarted\n");
			in_lost(p);
		}
		in->asked = FALSE;
		in->tries = 0;
		udi_debug_printf("udi_z8530: a type %d keyboard\n",
				 in->kbd.type);
		kbd_leds(p);
		kbd_send(p, SUN_C_NOCLICK);
		in_report(p);
		return;
	default:
		return;
	}
}

static void
in_chip_gone(port_t *p)
{
	input_t *in = INPUT(p);
	udi_x_input_ctrl_cb_t *cb;

	in->out_len = 0;
	in->asked = FALSE;
	led_ack(p, UDI_STAT_NOT_RESPONDING);
	while (in->led_len > 0) {
		cb = in->ledq[in->led_head];
		in->led_head = (in->led_head + 1) % N_LED;
		in->led_len--;
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
	}
	sun_kbd_reset(&in->kbd);
	sun_mouse_reset(&in->mouse);
	in->pend_gone = p->child == C_BOUND;
	in_report(p);
}

/* also the first start */
static void
in_resume(port_t *p)
{
	input_t *in = INPUT(p);

	in->out_len = 0;
	in->tries = 0;
	in_lost(p);
	if (p->kind == P_KBD) {
		if (in->led_cb != NULL)
			kbd_leds(p);	/* they did not get through */
		kbd_ask(p);
	}
}

/* ---- udi_x_input provider ops --------------------------------------------- */

static void
z_in_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	port_t *p = port_of(gcb);
	input_t *in = INPUT(p);
	udi_x_input_bind_cb_t *b = UDI_MCB(gcb, udi_x_input_bind_cb_t);
	udi_boolean_t kbd = p->kind == P_KBD;

	new_cb->context = gcb->context;
	in->ev_free[in->n_ev_free++] = UDI_MCB(new_cb, udi_x_input_event_cb_t);
	if (++in->n_ev < N_EV) {
		udi_cb_alloc(ev_got, gcb, Z_CB_INPUT, p->chan);
		return;
	}
	b->meta_version = UDI_X_INPUT_VERSION;
	b->max_req = (udi_ubit8_t)(kbd ? N_LED : 0);
	b->n_ind = N_EV;
	b->instance_flags = 0;
	b->kinds = (udi_ubit8_t)(kbd ? UDI_X_INPUT_KIND_KEYBOARD :
				 UDI_X_INPUT_KIND_POINTER);
	b->n_buttons = (udi_ubit8_t)(kbd ? 0 : 3);
	b->leds = (udi_ubit8_t)(!kbd ? 0 : UDI_X_INPUT_LED_NUM_LOCK |
				UDI_X_INPUT_LED_CAPS_LOCK |
				UDI_X_INPUT_LED_SCROLL_LOCK |
				UDI_X_INPUT_LED_COMPOSE);
	b->max_contacts = 0;
	b->vendor_id = b->product_id = b->version = 0;
	b->bus_type = UDI_X_INPUT_BUS_PLATFORM;
	b->props = (udi_ubit16_t)(kbd ? 0 : UDI_X_INPUT_PROP_POINTER);
	b->n_desc = 0;
	sun_kbd_new_client(&in->kbd);
	sun_mouse_new_client(&in->mouse);
	in->held = in->dropped = in->state_lost = FALSE;
	in->frame = 0;
	p->child = C_BOUND;
	udi_x_input_bind_ack(b, UDI_OK);
	in->pend_gone = p->chip->gone;
	in_report(p);		/* keys that are down already */
}

static void
z_in_bind_req(udi_x_input_bind_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));

	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (p->child != C_NONE || !p->chip->bound || p->chip->gone ||
	    p->chip->unbind_mgmt != NULL) {
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	p->child = C_BINDING;
	p->chan = UDI_GCB(cb)->channel;
	INPUT(p)->n_ev = INPUT(p)->n_ev_free = 0;
	udi_cb_alloc(ev_got, UDI_GCB(cb), Z_CB_INPUT, p->chan);
}

/* once all event cbs are back */
static void
in_child_gone(port_t *p)
{
	input_t *in = INPUT(p);
	udi_x_input_bind_cb_t *cb = in->unbind_cb;

	if (in->n_ev_free < in->n_ev)
		return;
	while (in->n_ev_free > 0)
		udi_cb_free(UDI_GCB(in->ev_free[--in->n_ev_free]));
	in->n_ev = 0;
	in->unbind_cb = NULL;
	p->child = C_NONE;
	udi_x_input_unbind_ack(cb);
	if (p->chip->unbind_mgmt != NULL)
		teardown_try(p->chip);
}

static void
z_in_unbind_req(udi_x_input_bind_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));
	input_t *in = INPUT(p);

	if (p->child != C_BOUND) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	p->child = C_UNBINDING;
	in->unbind_cb = cb;
	/* its bytes go on, and nobody waits for them */
	led_ack(p, UDI_STAT_TERMINATED);
	while (in->led_len > 0) {
		udi_x_input_ctrl_cb_t *ctrl = in->ledq[in->led_head];

		in->led_head = (in->led_head + 1) % N_LED;
		in->led_len--;
		udi_x_input_ctrl_ack(ctrl, UDI_STAT_TERMINATED);
	}
	in_child_gone(p);
}

static void
z_in_ctrl_req(udi_x_input_ctrl_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));
	input_t *in = INPUT(p);

	if (cb->op != UDI_X_INPUT_CTRL_SET_LEDS || p->kind != P_KBD) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
	} else if (p->child != C_BOUND) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
	} else if (p->chip->gone) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
	} else if (in->led_len == N_LED) {
		udi_x_input_ctrl_ack(cb, UDI_STAT_BUSY);
	} else {
		in->ledq[(in->led_head + in->led_len++) % N_LED] = cb;
		led_next(p);
		eng_kick(p);
	}
}

static void
z_in_event_res(udi_x_input_event_cb_t *cb)
{
	port_t *p = port_of(UDI_GCB(cb));
	input_t *in = INPUT(p);

	in->ev_free[in->n_ev_free++] = cb;
	if (p->child == C_UNBINDING)
		in_child_gone(p);
	else if (in->held)
		in_report(p);
}

/* ---- parent (bridge) bind ------------------------------------------------- */

/* With less than this the 2 us between accesses are too short. 20 MHz is for
 * the fastest Z85230. */
#define CLOCK_MIN	3500000UL
#define CLOCK_MAX	20000000UL

static void bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_port(udi_cb_t *gcb, void *mem);
static void bind_intr_next(chip_t *c);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

/* The management agent unbinds next, and teardown_try frees what there is. */
static void
bind_end(chip_t *c, udi_status_t st)
{
	udi_cb_t *cb = c->active_cb;

	c->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(cb, udi_channel_event_cb_t), st);
}

static void
z_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	chip_t *c = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	c->active_cb = UDI_GCB(cb);
	c->pio = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < N_INTR; i++) {
		c->intr[i].isr = UDI_NULL_PIO_HANDLE;
		c->intr[i].chan = UDI_NULL_CHANNEL;
	}
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
				 udi_bus_bind_cb_t));
}

/* The first four name the board: the earliest that we know counts. */
static const char *const attr_names[] = {
	"compatible", "compatible1", "compatible2", "compatible3",
	"plat_clock_frequency", "plat_reg0_size", "plat_nirq", "keyboard"
};

static void
bind_attr_next(chip_t *c)
{
	udi_instance_attr_get(bind_attr_got, UDI_GCB(c->bind_cb),
			      attr_names[c->at], 0, c->attr, sizeof c->attr);
}

static void
z_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	chip_t *c = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_end(c, st);
		return;
	}
	c->bind_cb = cb;
	c->at = 0;
	bind_attr_next(c);
}

/* what L_RESET read back */
static udi_boolean_t
answers(chip_t *c)
{
	return mget(c->mem, M_PROBE) == 0xA5 &&
		mget(c->mem, M_PROBE + 4) == 0x5A &&
		mget(c->mem, M_PROBE + 8) == 0x3C &&
		mget(c->mem, M_PROBE + 12) == 0xC3;
}

static void
bind_probe_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		udi_ubit16_t result)
{
	chip_t *c = gcb->context;

	(void)buf; (void)result;
	c->busy = FALSE;
	if (st != UDI_OK || !answers(c)) {
		udi_debug_printf("udi_z8530: no Z8530 answers (%x %x %x %x)\n",
				 (unsigned)mget(c->mem, M_PROBE),
				 (unsigned)mget(c->mem, M_PROBE + 4),
				 (unsigned)mget(c->mem, M_PROBE + 8),
				 (unsigned)mget(c->mem, M_PROBE + 12));
		c->gone = TRUE;
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->at = 0;
	udi_mem_alloc(bind_port, UDI_GCB(c->bind_cb), sizeof (port_t), 0);
}

static void
bind_tick_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	chip_t *c = gcb->context;

	new_cb->context = c;
	c->tick_gcb = new_cb;
	c->busy = TRUE;
	udi_pio_trans(bind_probe_done, c->io_gcb, c->pio, L_RESET, NULL, c->mem);
}

static void
bind_io_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	chip_t *c = gcb->context;

	new_cb->context = c;
	c->io_gcb = new_cb;
	udi_cb_alloc(bind_tick_gcb, gcb, Z_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	chip_t *c = gcb->context;

	c->mem = mem;
	mset(c->mem, M_CTLA, c->variant->ctl[0]);
	mset(c->mem, M_CTLB, c->variant->ctl[1]);
	udi_cb_alloc(bind_io_gcb, gcb, Z_CB_GCB, UDI_NULL_CHANNEL);
}

static udi_boolean_t
mapped(chip_t *c, udi_pio_handle_t h)
{
	if (!UDI_HANDLE_IS_NULL(h, udi_pio_handle_t))
		return TRUE;
	udi_debug_printf("udi_z8530: the registers cannot be mapped\n");
	bind_end(c, UDI_STAT_RESOURCE_UNAVAIL);
	return FALSE;
}

/* one byte wide: there is no byte order */
#define MAP(got, gcb, c, list, n) \
	udi_pio_map(got, gcb, 0, 0, (c)->variant->len, list, n, \
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0)

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	chip_t *c = gcb->context;

	c->pio = h;
	if (!mapped(c, h))
		return;
	udi_mem_alloc(bind_mem_got, gcb, M_CHIP_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_isr_mem(udi_cb_t *gcb, void *mem)
{
	chip_t *c = gcb->context;
	udi_pio_trans_t *list = mem;
	udi_ubit16_t a = c->variant->ctl[0], b = c->variant->ctl[1];

	c->isr_mem = mem;
	udi_memcpy(mem, isr_list, sizeof isr_list);
	/* the type is const, the memory is not */
	udi_memcpy((void *)&list[ISR_CTLA].operand, &a, sizeof a);
	udi_memcpy((void *)&list[ISR_CTLB].operand, &b, sizeof b);
	MAP(bind_pio_got, gcb, c, chip_list, NELEM(chip_list));
}

static void
bind_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	chip_t *c = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(c->attr) : 0;
	udi_ubit32_t rate;
	unsigned i;

	switch (c->at) {
	case 4:
		c->clock = v;
		break;
	case 5:
		c->reg_size = v;
		break;
	case 6:
		c->n_intr = v > N_INTR ? N_INTR : (int)v;
		break;
	case 7:
		c->keyboard = type == UDI_ATTR_BOOLEAN && len >= 1 &&
			c->attr[0] != 0;
		break;
	default:
		for (i = 0; i < NELEM(variants) && c->variant == NULL; i++)
			if (type == UDI_ATTR_STRING &&
			    udi_strcmp((char *)c->attr,
				       variants[i].compatible) == 0)
				c->variant = &variants[i];
		break;
	}
	if (++c->at < (int)NELEM(attr_names)) {
		bind_attr_next(c);
		return;
	}
	if (c->variant == NULL) {
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (c->clock == 0)
		c->clock = c->variant->clock;
	/* a client starts at 9600 baud */
	if (c->clock < CLOCK_MIN || c->clock > CLOCK_MAX ||
	    time_constant(c->clock, 9600, &rate) > 0xFFFFUL ||
	    (c->reg_size != 0 && c->reg_size < c->variant->len)) {
		udi_debug_printf("udi_z8530: %u bytes of registers and a clock "
				 "of %u Hz cannot be used\n",
				 (unsigned)c->reg_size, (unsigned)c->clock);
		bind_end(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_mem_alloc(bind_isr_mem, gcb, sizeof isr_list, UDI_MEM_NOZERO);
}

/* Port by port, on the bus bind cb: state, trans memory, cbs. */

static void
bind_port_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	chip_t *c = gcb->context;
	port_t *p = c->port[c->at];

	new_cb->context = p;
	if (p->io_gcb == NULL)
		p->io_gcb = new_cb;
	else if (p->brk_gcb == NULL)
		p->brk_gcb = new_cb;
	else
		p->abort_gcb = new_cb;
	if (p->abort_gcb == NULL) {
		udi_cb_alloc(bind_port_gcb, gcb, Z_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	if (++c->at < N_PORT) {
		udi_mem_alloc(bind_port, gcb, sizeof (port_t), 0);
		return;
	}
	c->at = 0;
	bind_intr_next(c);
}

static void
bind_port_mem(udi_cb_t *gcb, void *mem)
{
	chip_t *c = gcb->context;
	port_t *p = c->port[c->at];

	p->mem = mem;
	mset(p->mem, M_CTL, c->variant->ctl[p->index]);
	mset(p->mem, M_DAT, c->variant->dat[p->index]);
	mset(p->mem, M_CTLA, c->variant->ctl[0]);
	mset(p->mem, M_CTLB, c->variant->ctl[1]);
	udi_cb_alloc(bind_port_gcb, gcb, Z_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_input(udi_cb_t *gcb, void *mem)
{
	chip_t *c = gcb->context;

	c->input[c->at] = mem;
	c->input[c->at]->baud_i = MOUSE_BAUD_FIRST;
	udi_mem_alloc(bind_port_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

/* mem: zeroed state for port c->at */
static void
bind_port(udi_cb_t *gcb, void *mem)
{
	chip_t *c = gcb->context;
	port_t *p = mem;

	p->chip = c;
	p->index = c->at;
	p->kind = !c->keyboard ? P_SERIAL : c->at == 0 ? P_KBD : P_MOUSE;
	line_default(p, p->kind == P_KBD ? KBD_BAUD : p->kind == P_MOUSE ?
		     mouse_baud[MOUSE_BAUD_FIRST] : 9600UL);
	c->port[c->at] = p;
	if (c->keyboard)
		udi_mem_alloc(bind_input, gcb, sizeof (input_t), 0);
	else
		udi_mem_alloc(bind_port_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	chip_t *c = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = c;
	a->interrupt_idx = (udi_index_t)c->at;
	a->min_event_pend = 2;
	a->preprocessing_handle = c->intr[c->at].isr;
	udi_intr_attach_req(a);
}

static void
bind_intr_chan(udi_cb_t *gcb, udi_channel_t ch)
{
	chip_t *c = gcb->context;

	c->intr[c->at].chan = ch;
	udi_cb_alloc(bind_intr_attach, gcb, Z_CB_INTR,
		     UDI_GCB(c->bind_cb)->channel);
}

static void
bind_isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	chip_t *c = gcb->context;

	c->intr[c->at].isr = h;
	if (!mapped(c, h))
		return;
	udi_channel_spawn(bind_intr_chan, c->active_cb, c->active_cb->channel,
			  (udi_index_t)c->at, Z_OPS_IRQ, c);
}

/* the interrupts one after the other, then go */
static void
bind_intr_next(chip_t *c)
{
	int i;

	if (c->at < c->n_intr) {
		MAP(bind_isr_got, UDI_GCB(c->bind_cb), c, c->isr_mem,
		    NELEM(isr_list));
		return;
	}
	c->bound = TRUE;
	tick_start(c);
	for (i = 0; i < N_PORT; i++) {
		if (c->port[i]->kind != P_SERIAL)
			in_resume(c->port[i]);
		c->port[i]->pending = W_LINE;
		eng_kick(c->port[i]);
	}
	bind_end(c, UDI_OK);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	chip_t *c = gcb->context;
	intr_t *it = &c->intr[c->at];

	new_cb->context = c;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++it->n_event < N_EVENT) {
		udi_cb_alloc(bind_event_cb, gcb, Z_CB_INTR_EVENT, it->chan);
		return;
	}
	c->at++;
	bind_intr_next(c);
}

static void
z_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	chip_t *c = UDI_GCB(cb)->context;
	intr_t *it = &c->intr[c->at];

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* The timer has to do. The list stays ours. */
		udi_debug_printf("udi_z8530: no interrupt %d (status %x), "
				 "polling\n", c->at, (unsigned)st);
		udi_channel_close(it->chan);
		it->chan = UDI_NULL_CHANNEL;
		c->at++;
		bind_intr_next(c);
		return;
	}
	it->attached = TRUE;
	it->isr = UDI_NULL_PIO_HANDLE;	/* the bridge unmaps it at detach */
	udi_cb_alloc(bind_event_cb, c->active_cb, Z_CB_INTR_EVENT, it->chan);
}

/* ---- teardown ------------------------------------------------------------- */

static void
z_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	chip_t *c = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = c->unbind_mgmt;
	int i;

	udi_cb_free(UDI_GCB(cb));
	/* not before: callers up the stack may still look at a port */
	for (i = 0; i < N_PORT; i++) {
		if (c->port[i] != NULL)
			udi_mem_free(c->port[i]);
		if (c->input[i] != NULL)
			udi_mem_free(c->input[i]);
		c->port[i] = NULL;
		c->input[i] = NULL;
	}
	c->unbind_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	chip_t *c = gcb->context;

	new_cb->context = c;
	UDI_MCB(new_cb, udi_intr_detach_cb_t)->interrupt_idx =
		(udi_index_t)c->at;
	udi_intr_detach_req(UDI_MCB(new_cb, udi_intr_detach_cb_t));
}

static void
detach_next(chip_t *c)
{
	while (c->at < N_INTR && !c->intr[c->at].attached)
		c->at++;
	if (c->at < N_INTR) {
		c->teardown = T_DETACH;
		/* the tick cb is idle by now */
		udi_cb_alloc(detach_got, c->tick_gcb, Z_CB_DETACH,
			     UDI_GCB(c->bind_cb)->channel);
		return;
	}
	c->teardown = T_FREE;
	teardown_try(c);
}

static void
z_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	chip_t *c = UDI_GCB(cb)->context;
	intr_t *it = &c->intr[c->at];

	udi_cb_free(UDI_GCB(cb));
	it->attached = FALSE;
	udi_channel_close(it->chan);
	it->chan = UDI_NULL_CHANNEL;
	detach_next(c);
}

static void
off_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	chip_t *c = gcb->context;

	(void)buf; (void)st; (void)result;
	c->busy = FALSE;
	c->at = 0;
	detach_next(c);
}

static void
free_gcb(udi_cb_t **gcb)
{
	if (*gcb != NULL)
		udi_cb_free(*gcb);
	*gcb = NULL;
}

/*
 * UDI_DMGMT_UNBIND, also after a failed bind. Once the children have gone and
 * nothing is in flight: the chip's interrupts off, detach (the bridge frees
 * the event cbs), free everything, unbind from the bridge.
 */
static void
teardown_try(chip_t *c)
{
	udi_bus_bind_cb_t *cb = c->bind_cb;
	int i;

	if (c->unbind_mgmt == NULL || cb == NULL || c->busy ||
	    c->teardown == T_OFF || c->teardown == T_DETACH)
		return;
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (p != NULL && (p->child != C_NONE || p->busy))
			return;
		/* a serial port's modem lines go down first */
		if (p != NULL && p->kind == P_SERIAL && p->pending != 0)
			return;
	}
	if (c->teardown == T_NONE) {
		tick_stop(c);
		c->teardown = T_OFF;
		if (c->bound && !c->gone) {
			c->busy = TRUE;
			/* A client that left during SUSPEND may have left a
			 * break and its modem lines behind. */
			mset(c->mem, M_WR5A, wr5(c->port[0]));
			mset(c->mem, M_WR5B, wr5(c->port[1]));
			udi_pio_trans(off_done, c->io_gcb, c->pio, L_OFF, NULL,
				      c->mem);
		} else {
			c->at = 0;
			detach_next(c);
		}
		return;		/* detach_next comes back here */
	}
	free_gcb(&c->io_gcb);
	free_gcb(&c->tick_gcb);
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		if (p == NULL)
			continue;
		abort_stop(p);
		free_gcb(&p->io_gcb);
		free_gcb(&p->brk_gcb);
		free_gcb(&p->abort_gcb);
		if (p->mem != NULL)
			udi_mem_free(p->mem);
		p->mem = NULL;
	}
	if (c->pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(c->pio);
	c->pio = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < N_INTR; i++) {
		if (c->intr[i].isr != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(c->intr[i].isr);
		c->intr[i].isr = UDI_NULL_PIO_HANDLE;
	}
	if (c->isr_mem != NULL)
		udi_mem_free(c->isr_mem);
	c->isr_mem = NULL;
	if (c->mem != NULL)
		udi_mem_free(c->mem);
	c->mem = NULL;
	c->bound = FALSE;
	c->bind_cb = NULL;
	udi_bus_unbind_req(cb);
}

/* ---- management ----------------------------------------------------------- */

static void
z_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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
z_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	static const char *const names[] = { "z8530", "sun-keyboard",
					     "sun-mouse" };
	chip_t *c = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	port_t *p;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		c->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!c->bound || c->enum_pos == N_PORT) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		p = c->port[c->enum_pos++];
		attrstr(a++, "identifier", names[p->kind]);
		attrstr(a++, "address_locator", p->index == 0 ? "a" : "b");
		if (p->kind != P_SERIAL) {
			udi_strcpy(a->attr_name, "input_kinds");
			UDI_ATTR32_SET(a->attr_value, p->kind == P_KBD ?
				       UDI_X_INPUT_KIND_KEYBOARD :
				       UDI_X_INPUT_KIND_POINTER);
			a->attr_length = 4;
			a->attr_type = UDI_ATTR_UBIT32;
			a++;
		}
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = (udi_ubit32_t)p->index;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK,
				  p->kind == P_SERIAL ? Z_OPS_SER : Z_OPS_IN);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
}

/* The chip is reset and set up again: every port from our copy, then go on. */
static void
resume_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	chip_t *c = gcb->context;
	udi_mgmt_cb_t *m = c->resume_mgmt;
	int i;

	(void)buf; (void)result;
	c->busy = FALSE;
	c->suspended = FALSE;
	c->resume_mgmt = NULL;
	if (st != UDI_OK || !answers(c))
		chip_gone(c);
	tick_start(c);
	udi_devmgmt_ack(m, 0, UDI_OK);
	for (i = 0; i < N_PORT; i++) {
		port_t *p = c->port[i];

		p->t0 = c->ticks;	/* a drain's limit starts again */
		if (!c->gone) {
			p->pending |= W_LINE;
			p->drop_rx = TRUE;
			if (p->kind != P_SERIAL)
				in_resume(p);
		}
		p->pend_lost = p->child == C_BOUND && !c->gone;
		eng_kick(p);
		ctrl_next(p);
		if (p->kind == P_SERIAL)
			rx_flush(p);
		eng_kick(p);
	}
}

static void
z_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	chip_t *c = UDI_GCB(cb)->context;
	int i;

	(void)parent_id;
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		/* Hold everything. A break's time runs on, and it ends at
		 * RESUME. */
		if (!c->bound || c->suspended)
			break;
		c->suspended = TRUE;
		c->suspend_mgmt = cb;
		tick_stop(c);
		for (i = 0; i < N_PORT; i++)
			c->port[i]->pending |= W_OFF;
		for (i = 0; i < N_PORT; i++)
			eng_kick(c->port[i]);
		suspend_try(c);
		return;
	case UDI_DMGMT_RESUME:
		if (!c->suspended)
			break;
		c->resume_mgmt = cb;
		c->busy = TRUE;
		udi_pio_trans(resume_done, c->io_gcb, c->pio, L_RESET, NULL,
			      c->mem);
		return;
	case UDI_DMGMT_UNBIND:
		if (c->unbind_mgmt != NULL || c->bind_cb == NULL)
			break;
		c->unbind_mgmt = cb;
		c->suspended = FALSE;
		for (i = 0; i < N_PORT; i++)	/* normally unbound by now */
			if (c->port[i] != NULL && c->port[i]->kind == P_SERIAL)
				ser_child_closed(c->port[i]);
		teardown_try(c);
		return;
	default:		/* PREPARE_TO_SUSPEND, SHUTDOWN, ... */
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
z_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------- */

static udi_mgmt_ops_t z_mgmt_ops = {
	z_usage_ind,
	z_enumerate_req,
	z_devmgmt_req,
	z_final_cleanup_req
};

static udi_bus_device_ops_t z_bus_ops = {
	z_bus_channel_event_ind,
	z_bus_bind_ack,
	z_bus_unbind_ack,
	z_intr_attach_ack,
	z_intr_detach_ack
};

static udi_intr_handler_ops_t z_intr_ops = {
	z_intr_channel_event_ind,
	z_intr_event_ind
};

static udi_x_serial_provider_ops_t z_ser_ops = {
	z_ser_channel_event_ind,
	z_ser_bind_req,
	z_ser_unbind_req,
	z_ser_ctrl_req,
	z_ser_tx_req,
	z_ser_rx_res,
	z_ser_info_req
};

static udi_x_input_provider_ops_t z_in_ops = {
	z_in_channel_event_ind,
	z_in_bind_req,
	z_in_unbind_req,
	z_in_ctrl_req,
	z_in_event_res
};

static udi_ubit8_t z_flags[8] = { 0 };

static udi_primary_init_t z_primary_init = {
	&z_mgmt_ops,
	z_flags,
	0,
	3,			/* enumeration attributes */
	sizeof (chip_t),
	0,
	0
};

static udi_ops_init_t z_ops_init_list[] = {
	{ Z_OPS_BUS, Z_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&z_bus_ops, z_flags },
	{ Z_OPS_SER, Z_META_SER, UDI_X_SERIAL_PROVIDER_OPS_NUM,
	  sizeof (z_chan_t), (udi_ops_vector_t *)&z_ser_ops, z_flags },
	{ Z_OPS_IRQ, Z_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&z_intr_ops, z_flags },
	{ Z_OPS_IN, Z_META_IN, UDI_X_INPUT_PROVIDER_OPS_NUM,
	  sizeof (z_chan_t), (udi_ops_vector_t *)&z_in_ops, z_flags },
	{ 0 }
};

static udi_cb_init_t z_cb_init_list[] = {
	{ Z_CB_BIND, Z_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ Z_CB_GCB, 0, 0, 0, 0, NULL },
	{ Z_CB_RX, Z_META_SER, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL },
	{ Z_CB_INTR, Z_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ Z_CB_INTR_EVENT, Z_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ Z_CB_DETACH, Z_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ Z_CB_INPUT, Z_META_IN, UDI_X_INPUT_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&z_primary_init,
	NULL,
	z_ops_init_list,
	z_cb_init_list,
	NULL,
	NULL
};
