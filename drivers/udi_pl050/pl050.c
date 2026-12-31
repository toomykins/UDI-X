/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pl050/pl050.c -- UDI driver for the ARM PrimeCell PS2
 * Keyboard/Mouse Interface (PL050, "KMI") with the keyboard or mouse behind
 * it, a udi_x_input provider (meta/input/udi_x_input.h).
 *
 * Parent: the platform bus. Register set 0 holds the KMI registers,
 *         interrupt 0 is KMIINTR.
 * Child:  0, the device that answered at bind. The two ports of a board look
 *         alike, so the driver asks the device what it is.
 *
 * Each byte of the device arrives with an interrupt, also during the set-up.
 * drivers/common/ps2 turns those that answer no command into events.
 * PROVENANCE.md names the hardware documents and the limits.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_INPUT_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_input.h>
#include "../common/ps2/ps2.h"

#define K_META_BUS	1	/* udi_bridge: parent */
#define K_META_IN	2	/* udi_x_input: child */

#define K_OPS_BUS	1
#define K_OPS_IN	2
#define K_OPS_IRQ	3

#define K_CB_BUS	1	/* parent_bind_ops names it */
#define K_CB_GCB	2
#define K_CB_EVENT	3
#define K_CB_INTR	4
#define K_CB_INTR_EVENT	5
#define K_CB_DETACH	6

#define N_EV		4	/* event cbs of the child */
#define N_INTR_EV	4	/* interrupt event cbs */
#define N_CMD		8	/* commands queued: a set-up and one for the LEDs */
#define N_LED		8	/* SET_LEDS requests queued */

/* Milliseconds. A device answers within 20 and sends the next byte of an
 * answer within 20. The self-test takes up to 750. */
#define T_ANSWER	100
#define T_GAP		50
#define T_SELF_TEST	1500
#define T_TX		100	/* for the transmit register to empty */
#define N_TRIES		3

/* registers */
#define KMICR		0x00
#define KMISTAT		0x04
#define KMIDATA		0x08
#define KMICLKDIV	0x0C
#define KMIIR		0x10
#define REGS_LEN	0x14
#define KMI_ID		0xFE0	/* PeriphID0-3, PCellID0-3 */
#define ID_LEN		0x1000

#define CR_EN		0x04
#define CR_RXINTREN	0x10
#define STAT_RXFULL	0x10
#define STAT_TXEMPTY	0x40
#define IR_RX		0x01

/* the divided clock, nominally 8 MHz; the manual gives these limits */
#define KMI_CLOCK_MAX	8533000UL
#define KMI_CLOCK_MIN	6000000UL
#define CLKDIV_MAX	15

/* ---- register access -------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(reg, r)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* the byte at mem[at], zero-extended */
#define LOAD(r, at)	IMM(r, 0), IMM(R6, at), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, (r) }

/* what the driver leaves in mem */
#define M_BYTE		0	/* the byte to send */
#define M_SET_DIV	1	/* the reference clock is known: */
#define M_DIV		2	/* its divisor */
#define M_CR		3	/* KMICR for L_START */
#define M_ID		4	/* 8 ID bytes */
#define MEM_LEN		12

#define L_START		1
#define L_SEND		2
#define L_OFF		3

static udi_pio_trans_t io_list[] = {
	/* turn the port on, drop what it holds */
	LABEL(L_START),
	IMM(R0, 0), OUT(KMICR, R0),
	LOAD(R0, M_SET_DIV),
	SKIPNZ(R0), BR(10),
	LOAD(R0, M_DIV), OUT(KMICLKDIV, R0),
	LABEL(10),
	IMM(R0, CR_EN), OUT(KMICR, R0),
	IMM(R5, 32),
	LABEL(11),
	IN(R0, KMISTAT), AND(R0, STAT_RXFULL),
	SKIPNZ(R0), BR(12),
	IN(R0, KMIDATA),
	{ UDI_PIO_ADD_IMM + R5, B4, 0xFFFF },
	SKIPZ(R5), BR(11),
	LABEL(12),
	LOAD(R0, M_CR), OUT(KMICR, R0),
	ENDI(0),

	/* send mem[M_BYTE]; 1: the last byte is still there */
	LABEL(L_SEND),
	IN(R0, KMISTAT), AND(R0, STAT_TXEMPTY),
	SKIPZ(R0), BR(20),
	ENDI(1),
	LABEL(20),
	LOAD(R0, M_BYTE), OUT(KMIDATA, R0),
	ENDI(0),

	/* the port and its interrupt off */
	LABEL(L_OFF),
	IMM(R0, 0), OUT(KMICR, R0),
	IN(R0, KMICR),
	ENDI(0)
};

/* the eight ID registers to mem[M_ID] */
static udi_pio_trans_t id_list[] = {
	IMM(R6, M_ID), IMM(R7, KMI_ID),
	IMM(R5, 8),
	LABEL(1),
	{ UDI_PIO_IN_IND + R0, B4, R7 },
	{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B1, R0 },
	{ UDI_PIO_ADD_IMM + R6, B4, 1 },
	{ UDI_PIO_ADD_IMM + R7, B4, 4 },
	{ UDI_PIO_ADD_IMM + R5, B4, 0xFFFF },
	SKIPZ(R5), BR(1),
	ENDI(0)
};

/*
 * Interrupt preprocessing. Label 1 takes one byte per event: the port holds
 * no more, and the device waits until it is read. With the last event cb
 * (2, 3) the byte stays in the port and the interrupt goes off. The bridge
 * starts at 0 when it has event cbs again, which turns it on, so no byte is
 * lost.
 *
 * The bridge may do that after L_OFF. KMICR tells: a port that is off stays
 * off. One whose interrupt is off has not interrupted, whatever KMIIR says.
 */
#define FLAG(f)		IMM(R1, 0), IMM(R2, (f)), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R2 }
#define UNLESS_OURS(n)	IN(R0, KMICR), AND(R0, CR_RXINTREN), \
			SKIPNZ(R0), BR(n), \
			IN(R0, KMIIR), AND(R0, IR_RX), \
			SKIPNZ(R0), BR(n)
static udi_pio_trans_t isr_list[] = {
	IN(R0, KMICR), AND(R0, CR_EN),
	SKIPNZ(R0), BR(8),
	IMM(R0, CR_EN | CR_RXINTREN), OUT(KMICR, R0),
	LABEL(8),
	FLAG(UDI_INTR_NO_EVENT),
	ENDI(0),

	LABEL(1),
	UNLESS_OURS(9),
	IN(R0, KMIDATA), AND(R0, 0xFF),
	{ UDI_PIO_END, B2, R0 },

	LABEL(2), LABEL(3),
	UNLESS_OURS(9),
	IMM(R0, CR_EN), OUT(KMICR, R0),
	FLAG(UDI_INTR_NO_EVENT),
	ENDI(0),

	LABEL(9),
	FLAG(UDI_INTR_UNCLAIMED),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------ */

struct k_rdata;

typedef struct {
	struct k_rdata	*rd;
	udi_ubit32_t	child_ID;
} k_chan_t;

enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* the command engine: what the head of the queue waits for */
enum {
	E_IDLE,
	E_SEND,		/* the register access that sends a byte */
	E_TX_FULL,	/* a timer, then the same again */
	E_ACK,
	E_ANSWER,
	E_POWER		/* no command: SUSPEND or RESUME uses io_gcb */
};

typedef void k_done_t(struct k_rdata *rd, udi_status_t st,
		      const udi_ubit8_t *answer, int n);

typedef struct {
	udi_ubit8_t	b[2];
	udi_ubit8_t	nb;
	udi_ubit8_t	min, max;	/* bytes of the answer after the ACK */
	udi_ubit16_t	timeout;	/* for the first of them */
	k_done_t	*done;
} k_cmd_t;

typedef struct k_rdata {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bound_ev;	/* the bind in progress */
	udi_bus_bind_cb_t *bind_cb;
	udi_pio_handle_t pio, id_pio, isr;
	udi_ubit8_t	*mem;
	udi_cb_t	*io_gcb, *tmo_gcb;
	udi_channel_t	intr_chan;
	udi_boolean_t	attached;
	int		n_intr_ev;
	int		attr_i;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t	clock, reg_size;

	/* management */
	udi_boolean_t	up;		/* bound, the child may bind */
	udi_boolean_t	leaving;	/* unbind, or a bind that failed */
	udi_boolean_t	off;		/* the port is, or was not touched yet */
	udi_boolean_t	on_bus;
	udi_status_t	bind_status;	/* a bind that failed: why */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_mgmt_cb_t	*power_mgmt;	/* SUSPEND in progress, or RESUME */
	udi_boolean_t	suspended;
	udi_boolean_t	enumerated;

	/* the command engine */
	k_cmd_t		q[N_CMD];
	int		q_head, q_len;
	int		eng;		/* E_* */
	int		sent;		/* bytes of the head sent */
	int		tries, tx_waits;
	int		early;		/* an ACK or RESEND during E_SEND, or 0 */
	udi_ubit8_t	answer[2];
	int		n_answer;

	/* the device */
	udi_boolean_t	is_mouse;
	udi_boolean_t	greeted;	/* its self-test ended like that of a mouse */
	udi_boolean_t	running;	/* set up: its bytes are input */
	udi_boolean_t	in_setup;
	ps2_kbd_t	kbd;
	ps2_mouse_t	mouse;
	udi_boolean_t	wheel;		/* as the client was told */

	/* the child */
	int		child;		/* C_* */
	udi_channel_t	chan;
	udi_x_input_bind_cb_t *unbind_cb;
	udi_x_input_event_cb_t *ev_free[N_EV];
	int		n_ev, n_ev_free;
	udi_boolean_t	held;		/* changes wait for an event cb */
	udi_boolean_t	dropped;	/* the next batch says so */
	udi_boolean_t	state_lost;
	udi_ubit16_t	frame;

	udi_ubit8_t	leds;		/* as the client set them */
	udi_x_input_ctrl_cb_t *led_cb;	/* on its way to the keyboard */
	udi_x_input_ctrl_cb_t *ledq[N_LED];
	int		led_head, led_len;
	udi_boolean_t	led_busy;	/* the command, also without its cb */
} k_rdata_t;

static void eng_kick(k_rdata_t *rd);
static void led_next(k_rdata_t *rd);
static void leave(k_rdata_t *rd);
static void bind_fail(k_rdata_t *rd, udi_status_t st);
static void setup(k_rdata_t *rd);
static void power_try(k_rdata_t *rd);

/* ---- events ------------------------------------------------------------------- */

/*
 * Tell the client what it does not know yet. Without a free cb the changes
 * wait, and the next batch says DROPPED as intermediate states may be gone.
 */
static void
report(k_rdata_t *rd)
{
	udi_x_input_event_cb_t *cb;
	int n;

	while (rd->child == C_BOUND) {
		rd->held = FALSE;
		if (!rd->wheel)
			rd->mouse.wheel = 0;	/* the client knows of none */
		if (!rd->state_lost &&
		    !(rd->is_mouse ? ps2_mouse_pending(&rd->mouse) :
		      ps2_kbd_pending(&rd->kbd)))
			return;
		if (rd->n_ev_free == 0) {
			rd->held = rd->dropped = TRUE;
			return;
		}
		cb = rd->ev_free[--rd->n_ev_free];
		n = rd->is_mouse ? ps2_mouse_events(&rd->mouse, cb->ev) :
			ps2_kbd_events(&rd->kbd, cb->ev);
		cb->count = (udi_ubit8_t)n;
		cb->flags = (udi_ubit8_t)
			((rd->dropped ? UDI_X_INPUT_DROPPED : 0) |
			 (rd->state_lost ? UDI_X_INPUT_STATE_LOST : 0));
		cb->frame_seq = rd->frame++;
		cb->ev_time.sec = cb->ev_time.nsec = 0;
		rd->dropped = rd->state_lost = FALSE;
		udi_x_input_event_ind(cb);
	}
}

/* everything is released, and the client has to set the LEDs again */
static void
lost_state(k_rdata_t *rd)
{
	ps2_kbd_reset(&rd->kbd);
	ps2_mouse_reset(&rd->mouse);
	rd->state_lost = rd->child == C_BOUND;
	report(rd);
}

static void
input_byte(k_rdata_t *rd, udi_ubit8_t b)
{
	ps2_result_t r = rd->is_mouse ? ps2_mouse_byte(&rd->mouse, b) :
		ps2_kbd_byte(&rd->kbd, b);

	switch (r) {
	case PS2_NOTHING:
		return;
	case PS2_PULSE:
		report(rd);
		ps2_kbd_pulse_end(&rd->kbd);
		/* FALLTHROUGH */
	case PS2_CHANGED:
		report(rd);
		return;
	default:
		/* plugged in again, or its supply failed */
		udi_debug_printf("pl050: the %s restarted%s\n",
				 rd->is_mouse ? "mouse" : "keyboard",
				 r == PS2_BROKEN ? ", its self-test failed" : "");
		lost_state(rd);
		if (r == PS2_RESTARTED && !rd->in_setup)
			setup(rd);
		return;
	}
}

/* ---- commands to the device ------------------------------------------------------ */

static void trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);
static void timer_done(udi_cb_t *gcb);

/* The queue has room for all that can be under way: see N_CMD. */
static void
command(k_rdata_t *rd, int b0, int b1, int min, int max, int timeout,
	k_done_t *done)
{
	k_cmd_t *c = &rd->q[(rd->q_head + rd->q_len) % N_CMD];

	c->b[0] = (udi_ubit8_t)b0;
	c->b[1] = (udi_ubit8_t)(b1 < 0 ? 0 : b1);
	c->nb = (udi_ubit8_t)(b1 < 0 ? 1 : 2);
	c->min = (udi_ubit8_t)min;
	c->max = (udi_ubit8_t)max;
	c->timeout = (udi_ubit16_t)timeout;
	c->done = done;
	rd->q_len++;
}

static void
send(k_rdata_t *rd)
{
	rd->eng = E_SEND;
	rd->early = 0;
	rd->mem[M_BYTE] = rd->q[rd->q_head].b[rd->sent];
	udi_pio_trans(trans_done, rd->io_gcb, rd->pio, L_SEND, NULL, rd->mem);
}

/* send the next command, unless one is under way */
static void
eng_kick(k_rdata_t *rd)
{
	if (rd->eng != E_IDLE || rd->q_len == 0 || rd->leaving)
		return;
	rd->sent = rd->tries = rd->tx_waits = rd->n_answer = 0;
	send(rd);
}

static void
wait_ms(k_rdata_t *rd, int state, unsigned ms)
{
	udi_time_t t;

	rd->eng = state;
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(timer_done, rd->tmo_gcb, t);
}

static void
finish(k_rdata_t *rd, udi_status_t st)
{
	k_done_t *done = rd->q[rd->q_head].done;

	rd->eng = E_IDLE;
	rd->q_head = (rd->q_head + 1) % N_CMD;
	rd->q_len--;
	if (done != NULL)
		done(rd, st, rd->answer, rd->n_answer);
	eng_kick(rd);
	power_try(rd);
}

/* the ACK or RESEND for the last byte */
static void
acknowledged(k_rdata_t *rd, int b)
{
	k_cmd_t *c = &rd->q[rd->q_head];

	if (b == PS2_RESEND) {
		/* The whole command: a new one replaces a missing argument,
		 * but a device that has the argument takes no second one. */
		if (++rd->tries >= N_TRIES) {
			finish(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->sent = 0;
		send(rd);
	} else if (rd->sent < c->nb) {
		send(rd);
	} else if (c->max == 0) {
		finish(rd, UDI_OK);
	} else {
		wait_ms(rd, E_ANSWER, c->min > 0 ? c->timeout : T_GAP);
	}
}

static void
byte_sent(k_rdata_t *rd, udi_status_t st, udi_ubit16_t result)
{
	if (st != UDI_OK) {
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (result != 0) {
		if (++rd->tx_waits > T_TX)
			finish(rd, UDI_STAT_TIMEOUT);
		else
			wait_ms(rd, E_TX_FULL, 1);
		return;
	}
	rd->tx_waits = 0;
	rd->sent++;
	if (rd->early != 0)
		acknowledged(rd, rd->early);
	else
		wait_ms(rd, E_ACK, T_ANSWER);
}

static void
timer_done(udi_cb_t *gcb)
{
	k_rdata_t *rd = gcb->context;

	switch (rd->eng) {
	case E_TX_FULL:
		send(rd);
		return;
	case E_ACK:
		if (++rd->tries >= N_TRIES) {
			finish(rd, UDI_STAT_TIMEOUT);
			return;
		}
		rd->sent = 0;
		send(rd);
		return;
	case E_ANSWER:
		finish(rd, rd->n_answer >= rd->q[rd->q_head].min ? UDI_OK :
		       UDI_STAT_TIMEOUT);
		return;
	default:
		return;
	}
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	   udi_ubit16_t result)
{
	k_rdata_t *rd = gcb->context;

	(void)buf;
	if (rd->leaving) {
		rd->eng = E_IDLE;
		leave(rd);
		return;
	}
	byte_sent(rd, st, result);
}

static void
k_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit8_t b = (udi_ubit8_t)cb->intr_result;
	k_cmd_t *c = &rd->q[rd->q_head];

	(void)flags;
	udi_intr_event_rdy(cb);
	if (rd->leaving || rd->off)
		return;			/* it was on its way at the SUSPEND */
	if (b == PS2_ACK || b == PS2_RESEND) {
		if (rd->eng == E_SEND) {
			/* faster than the end of the access that sent it */
			rd->early = b;
			return;
		}
		if (rd->eng == E_ACK) {
			udi_timer_cancel(rd->tmo_gcb);
			acknowledged(rd, b);
			return;
		}
	}
	if (rd->eng == E_ANSWER) {
		udi_timer_cancel(rd->tmo_gcb);
		rd->answer[rd->n_answer++] = b;
		if (rd->n_answer == c->max)
			finish(rd, UDI_OK);
		else
			wait_ms(rd, E_ANSWER, rd->n_answer >= c->min ? T_GAP :
				c->timeout);
		return;
	}
	if (rd->running)
		input_byte(rd, b);
}

static void
k_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- finding out what the device is, and its set-up --------------------------------- */

static void
bind_done(k_rdata_t *rd)
{
	udi_cb_t *ev = rd->bound_ev;

	rd->bound_ev = NULL;
	rd->up = TRUE;
	rd->wheel = rd->is_mouse && rd->mouse.id == PS2_ID_WHEEL;
	udi_debug_printf("pl050: a %s\n", !rd->is_mouse ? "keyboard" :
			 rd->wheel ? "wheel mouse" : "mouse");
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t), UDI_OK);
}

/* the last command of a set-up, "send" */
static void
setup_done(k_rdata_t *rd, udi_status_t st, const udi_ubit8_t *answer, int n)
{
	(void)answer;
	(void)n;
	rd->in_setup = FALSE;
	if (rd->bound_ev != NULL) {
		if (st != UDI_OK) {
			udi_debug_printf("pl050: the device cannot be set up "
					 "(%d)\n", (int)st);
			bind_fail(rd, st);
			return;
		}
		rd->running = TRUE;
		bind_done(rd);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("pl050: the %s does not answer (%d)\n",
				 rd->is_mouse ? "mouse" : "keyboard", (int)st);
	/* also then: it announces its return, which begins the next set-up */
	rd->running = TRUE;
}

static void
mouse_id_done(k_rdata_t *rd, udi_status_t st, const udi_ubit8_t *answer, int n)
{
	rd->mouse.id = st == UDI_OK && n > 0 ? answer[0] : 0;
}

/*
 * Many of the commands are optional in old devices, which refuse them. Only
 * the last must succeed. The rates 200, 100 and 80 turn a wheel on, which the
 * ID then shows.
 */
static void
setup(k_rdata_t *rd)
{
	rd->running = FALSE;
	rd->in_setup = TRUE;
	command(rd, PS2_C_OFF, -1, 0, 0, 0, NULL);
	if (rd->is_mouse) {
		command(rd, PS2_C_RATE, 200, 0, 0, 0, NULL);
		command(rd, PS2_C_RATE, 100, 0, 0, 0, NULL);
		command(rd, PS2_C_RATE, 80, 0, 0, 0, NULL);
		command(rd, PS2_C_IDENTIFY, -1, 1, 1, T_ANSWER, mouse_id_done);
		command(rd, PS2_C_RATE, 100, 0, 0, 0, NULL);
	} else {
		command(rd, PS2_C_SCAN_SET, 2, 0, 0, 0, NULL);
		command(rd, PS2_C_LEDS, ps2_kbd_leds(rd->leds), 0, 0, 0, NULL);
	}
	command(rd, PS2_C_ON, -1, 0, 0, 0, setup_done);
	eng_kick(rd);
}

/* A keyboard has a two-byte ID from 0xAB up, or none. That of a mouse is one
 * small byte. */
static void
identified(k_rdata_t *rd, udi_status_t st, const udi_ubit8_t *answer, int n)
{
	rd->is_mouse = st == UDI_OK && n > 0 ? answer[0] < 0x10 : rd->greeted;
	setup(rd);
}

static void
reset_done(k_rdata_t *rd, udi_status_t st, const udi_ubit8_t *answer, int n)
{
	if (st != UDI_OK || answer[0] != PS2_BAT_OK) {
		if (st == UDI_OK)
			udi_debug_printf("pl050: the self-test of the device "
					 "failed (0x%x)\n", answer[0]);
		else
			udi_debug_printf("pl050: no device answers\n");
		bind_fail(rd, st == UDI_OK ? UDI_STAT_HW_PROBLEM :
			  UDI_STAT_NOT_RESPONDING);
		return;
	}
	rd->greeted = n > 1 && answer[1] == 0;
	command(rd, PS2_C_IDENTIFY, -1, 0, 2, T_ANSWER, identified);
}

/* ---- the child: udi_x_input -------------------------------------------------------------- */

static void
k_in_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_chan_t *ch = gcb->context;
	k_rdata_t *rd = ch->rd;
	udi_x_input_bind_cb_t *b = UDI_MCB(gcb, udi_x_input_bind_cb_t);

	new_cb->context = ch;
	rd->ev_free[rd->n_ev_free++] = UDI_MCB(new_cb, udi_x_input_event_cb_t);
	if (++rd->n_ev < N_EV) {
		udi_cb_alloc(ev_got, gcb, K_CB_EVENT, rd->chan);
		return;
	}
	b->meta_version = UDI_X_INPUT_VERSION;
	b->max_req = (udi_ubit8_t)(rd->is_mouse ? 0 : N_LED);
	b->n_ind = N_EV;
	b->instance_flags = 0;
	b->kinds = (udi_ubit8_t)(!rd->is_mouse ? UDI_X_INPUT_KIND_KEYBOARD :
				 UDI_X_INPUT_KIND_POINTER |
				 (rd->wheel ? UDI_X_INPUT_KIND_WHEEL : 0));
	b->n_buttons = (udi_ubit8_t)(rd->is_mouse ? 3 : 0);
	b->leds = (udi_ubit8_t)(rd->is_mouse ? 0 : UDI_X_INPUT_LED_NUM_LOCK |
				UDI_X_INPUT_LED_CAPS_LOCK |
				UDI_X_INPUT_LED_SCROLL_LOCK);
	b->max_contacts = 0;
	b->vendor_id = b->product_id = b->version = 0;
	b->bus_type = UDI_X_INPUT_BUS_PLATFORM;
	b->props = (udi_ubit16_t)(rd->is_mouse ? UDI_X_INPUT_PROP_POINTER : 0);
	b->n_desc = 0;
	ps2_kbd_new_client(&rd->kbd);
	ps2_mouse_new_client(&rd->mouse);
	rd->held = rd->dropped = rd->state_lost = FALSE;
	rd->frame = 0;
	rd->child = C_BOUND;
	udi_x_input_bind_ack(b, UDI_OK);
	report(rd);		/* keys that are down already */
}

static void
k_in_bind_req(udi_x_input_bind_cb_t *cb)
{
	k_chan_t *ch = UDI_GCB(cb)->context;
	k_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || !rd->up) {
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->chan = UDI_GCB(cb)->channel;
	rd->n_ev = rd->n_ev_free = 0;
	udi_cb_alloc(ev_got, UDI_GCB(cb), K_CB_EVENT, rd->chan);
}

/* once all event cbs are back */
static void
child_gone(k_rdata_t *rd)
{
	udi_x_input_bind_cb_t *cb = rd->unbind_cb;

	if (rd->n_ev_free < rd->n_ev)
		return;
	while (rd->n_ev_free > 0)
		udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
	rd->n_ev = 0;
	rd->unbind_cb = NULL;
	rd->child = C_NONE;
	udi_x_input_unbind_ack(cb);
	if (rd->unbind_mgmt != NULL)
		leave(rd);
}

static void
k_in_unbind_req(udi_x_input_bind_cb_t *cb)
{
	k_chan_t *ch = UDI_GCB(cb)->context;
	k_rdata_t *rd = ch->rd;
	udi_x_input_ctrl_cb_t *c;

	if (rd->child != C_BOUND) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	rd->child = C_UNBINDING;
	rd->unbind_cb = cb;
	/* a command under way goes on, and nobody waits for it */
	if ((c = rd->led_cb) != NULL) {
		rd->led_cb = NULL;
		udi_x_input_ctrl_ack(c, UDI_STAT_TERMINATED);
	}
	while (rd->led_len > 0) {
		c = rd->ledq[rd->led_head];
		rd->led_head = (rd->led_head + 1) % N_LED;
		rd->led_len--;
		udi_x_input_ctrl_ack(c, UDI_STAT_TERMINATED);
	}
	child_gone(rd);
}

static void
k_in_event_res(udi_x_input_event_cb_t *cb)
{
	k_chan_t *ch = UDI_GCB(cb)->context;
	k_rdata_t *rd = ch->rd;

	rd->ev_free[rd->n_ev_free++] = cb;
	if (rd->child == C_UNBINDING)
		child_gone(rd);
	else if (rd->held)
		report(rd);
}

static void
leds_done(k_rdata_t *rd, udi_status_t st, const udi_ubit8_t *answer, int n)
{
	udi_x_input_ctrl_cb_t *cb = rd->led_cb;

	(void)answer;
	(void)n;
	rd->led_busy = FALSE;
	rd->led_cb = NULL;
	if (cb != NULL)
		udi_x_input_ctrl_ack(cb, st);
	led_next(rd);
}

/* One request at a time. During a set-up, which sends the LEDs itself, the
 * command waits behind it. */
static void
led_next(k_rdata_t *rd)
{
	if (rd->led_busy || rd->led_len == 0 || rd->suspended)
		return;
	rd->led_cb = rd->ledq[rd->led_head];
	rd->led_head = (rd->led_head + 1) % N_LED;
	rd->led_len--;
	rd->led_busy = TRUE;
	/* also if the keyboard misses it: it gets them after its restart */
	rd->leds = rd->led_cb->arg;
	command(rd, PS2_C_LEDS, ps2_kbd_leds(rd->leds), 0, 0, 0, leds_done);
	eng_kick(rd);
}

static void
k_in_ctrl_req(udi_x_input_ctrl_cb_t *cb)
{
	k_chan_t *ch = UDI_GCB(cb)->context;
	k_rdata_t *rd = ch->rd;

	if (cb->op != UDI_X_INPUT_CTRL_SET_LEDS || rd->is_mouse)
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
	else if (rd->child != C_BOUND)
		udi_x_input_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
	else if (rd->led_len == N_LED)
		udi_x_input_ctrl_ack(cb, UDI_STAT_BUSY);
	else {
		rd->ledq[(rd->led_head + rd->led_len++) % N_LED] = cb;
		led_next(rd);
	}
}

/* ---- bind ------------------------------------------------------------------------------------ */

static void
k_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_ev = UDI_GCB(cb);
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_bus_bind_cb_t);
	rd->pio = rd->id_pio = rd->isr = UDI_NULL_PIO_HANDLE;
	rd->intr_chan = UDI_NULL_CHANNEL;
	rd->off = TRUE;
	udi_bus_bind_req(rd->bind_cb);
}

static void k_bus_unbind_ack(udi_bus_bind_cb_t *cb);

/* Give everything back, then fail the bind. */
static void
bind_fail(k_rdata_t *rd, udi_status_t st)
{
	rd->bind_status = st;
	rd->leaving = TRUE;
	leave(rd);
}

static const char *const attr_names[] = {
	"plat_clock_frequency", "plat_reg0_size"
};

static void attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
		     udi_size_t len);
static void mem_got(udi_cb_t *gcb, void *mem);
static void gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void tmo_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void isr_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void id_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void id_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);
static void port_start(k_rdata_t *rd, unsigned cr, udi_pio_trans_call_t *done);
static void started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);
static void intr_chan_got(udi_cb_t *gcb, udi_channel_t ch);
static void attach_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void intr_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
k_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->on_bus = TRUE;
	rd->attr_i = 0;
	udi_instance_attr_get(attr_got, UDI_GCB(cb), attr_names[0], 0,
			      rd->attr, sizeof rd->attr);
}

static void
attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	k_rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;

	if (rd->attr_i++ == 0) {
		rd->clock = v;
		udi_instance_attr_get(attr_got, gcb, attr_names[1], 0,
				      rd->attr, sizeof rd->attr);
		return;
	}
	rd->reg_size = v;
	if (v != 0 && v < REGS_LEN) {
		udi_debug_printf("pl050: %u bytes of registers are too few\n",
				 (unsigned)v);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_mem_alloc(mem_got, gcb, MEM_LEN, UDI_MEM_MOVABLE);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	k_rdata_t *rd = gcb->context;
	udi_ubit32_t div;

	rd->mem = mem;
	/* The fastest clock that is allowed. Without a known reference clock
	 * the firmware's divisor stays. */
	if (rd->clock != 0) {
		div = (rd->clock - 1) / KMI_CLOCK_MAX;
		if (div > CLKDIV_MAX) {
			udi_debug_printf("pl050: a clock of %u Hz is too "
					 "fast\n", (unsigned)rd->clock);
			bind_fail(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		if (rd->clock / (div + 1) < KMI_CLOCK_MIN)
			udi_debug_printf("pl050: no divisor suits a clock of "
					 "%u Hz, the port may fail\n",
					 (unsigned)rd->clock);
		rd->mem[M_SET_DIV] = 1;
		rd->mem[M_DIV] = (udi_ubit8_t)div;
	}
	udi_cb_alloc(gcb_got, gcb, K_CB_GCB, UDI_NULL_CHANNEL);
}

static void
gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_cb_alloc(tmo_got, gcb, K_CB_GCB, UDI_NULL_CHANNEL);
}

#define MAP(got, gcb, len, list) \
	udi_pio_map(got, gcb, 0, 0, len, list, NELEM(list), \
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0)

static void
tmo_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->tmo_gcb = new_cb;
	MAP(pio_got, gcb, REGS_LEN, io_list);
}

static void
pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	k_rdata_t *rd = gcb->context;

	rd->pio = h;
	MAP(isr_got, gcb, REGS_LEN, isr_list);
}

static void
isr_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	k_rdata_t *rd = gcb->context;

	rd->isr = h;
	if (rd->reg_size < ID_LEN) {
		port_start(rd, CR_EN, started);	/* the device tree is trusted */
		return;
	}
	MAP(id_got, gcb, ID_LEN, id_list);
}

static void
id_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	k_rdata_t *rd = gcb->context;

	rd->id_pio = h;
	udi_pio_trans(id_read, rd->io_gcb, h, 0, NULL, rd->mem);
}

static void
id_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	k_rdata_t *rd = gcb->context;
	const udi_ubit8_t *id = rd->mem + M_ID;

	(void)buf;
	(void)result;
	/* part 0x050 of designer 0x41, any revision; cell ID 0xB105F00D */
	if (st != UDI_OK || id[0] != 0x50 || id[1] != 0x10 ||
	    (id[2] & 0x0F) != 0x04 || id[4] != 0x0D || id[5] != 0xF0 ||
	    id[6] != 0x05 || id[7] != 0xB1) {
		udi_debug_printf("pl050: not a PL050 (ID %x %x %x)\n", id[0],
				 id[1], id[2]);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	port_start(rd, CR_EN, started);
}

static void
port_start(k_rdata_t *rd, unsigned cr, udi_pio_trans_call_t *done)
{
	rd->off = FALSE;
	rd->mem[M_CR] = (udi_ubit8_t)cr;
	udi_pio_trans(done, rd->io_gcb, rd->pio, L_START, NULL, rd->mem);
}

static void
started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	k_rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		bind_fail(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_channel_spawn(intr_chan_got, rd->bound_ev, rd->bound_ev->channel, 0,
			  K_OPS_IRQ, rd);
}

static void
intr_chan_got(udi_cb_t *gcb, udi_channel_t ch)
{
	k_rdata_t *rd = gcb->context;

	rd->intr_chan = ch;
	udi_cb_alloc(attach_got, gcb, K_CB_INTR, UDI_GCB(rd->bind_cb)->channel);
}

static void
attach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
k_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("pl050: no interrupt (%d)\n", (int)st);
		bind_fail(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->attached = TRUE;
	rd->isr = UDI_NULL_PIO_HANDLE;	/* the bridge unmaps it at the detach */
	rd->n_intr_ev = 0;
	udi_cb_alloc(intr_ev_got, rd->bound_ev, K_CB_INTR_EVENT, rd->intr_chan);
}

static void
intr_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_ev < N_INTR_EV) {
		udi_cb_alloc(intr_ev_got, gcb, K_CB_INTR_EVENT, rd->intr_chan);
		return;
	}
	/* An unbind may have left the device waiting for the argument of a
	 * command, and it would take RESET for that. So first one that does
	 * not matter. Then a keyboard answers AA, a mouse AA 00. */
	command(rd, PS2_C_OFF, -1, 0, 0, 0, NULL);
	command(rd, PS2_C_RESET, -1, 1, 2, T_SELF_TEST, reset_done);
	eng_kick(rd);
}

/* ---- unbind, and the end of a failed bind ------------------------------------------------------- */

static void
port_off(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	k_rdata_t *rd = gcb->context;

	(void)buf;
	(void)st;
	(void)result;
	rd->off = TRUE;
	leave(rd);
}

static void
detach_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	k_rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
k_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->attached = FALSE;
	leave(rd);
}

/*
 * Each step ends in another call: a command under way ends, the port goes
 * off, the interrupt is detached, all is freed.
 */
static void
leave(k_rdata_t *rd)
{
	if (rd->child != C_NONE)
		return;
	rd->leaving = TRUE;
	rd->running = FALSE;
	rd->q_len = 0;
	if (rd->eng == E_SEND || rd->eng == E_POWER)
		return;			/* the end of the access calls again */
	if (rd->eng != E_IDLE) {
		udi_timer_cancel(rd->tmo_gcb);
		rd->eng = E_IDLE;
	}
	if (rd->pio != UDI_NULL_PIO_HANDLE && !rd->off) {
		udi_pio_trans(port_off, rd->io_gcb, rd->pio, L_OFF, NULL,
			      rd->mem);
		return;
	}
	if (rd->attached) {
		udi_cb_alloc(detach_got, rd->tmo_gcb, K_CB_DETACH,
			     UDI_GCB(rd->bind_cb)->channel);
		return;
	}
	if (rd->intr_chan != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_chan);
	rd->intr_chan = UDI_NULL_CHANNEL;
	udi_pio_unmap(rd->pio);
	udi_pio_unmap(rd->id_pio);
	udi_pio_unmap(rd->isr);
	rd->pio = rd->id_pio = rd->isr = UDI_NULL_PIO_HANDLE;
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->tmo_gcb != NULL)
		udi_cb_free(rd->tmo_gcb);
	rd->io_gcb = rd->tmo_gcb = NULL;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	rd->up = FALSE;
	if (rd->on_bus)
		udi_bus_unbind_req(rd->bind_cb);
	else
		k_bus_unbind_ack(rd->bind_cb);	/* it refused the bind */
}

static void
k_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;
	udi_cb_t *ev = rd->bound_ev;

	udi_cb_free(UDI_GCB(cb));
	rd->bind_cb = NULL;
	rd->on_bus = FALSE;
	rd->unbind_mgmt = NULL;
	rd->bound_ev = NULL;
	if (ev != NULL)
		udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
					   rd->bind_status);
	else if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management ------------------------------------------------------------------------------------- */

static void
k_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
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
k_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enumerated = FALSE;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enumerated || !rd->up) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		rd->enumerated = TRUE;
		attr32(a++, "input_kinds", !rd->is_mouse ?
		       UDI_X_INPUT_KIND_KEYBOARD : UDI_X_INPUT_KIND_POINTER |
		       (rd->wheel ? UDI_X_INPUT_KIND_WHEEL : 0));
		attrstr(a++, "identifier", rd->is_mouse ? "ps2-mouse" :
			"ps2-keyboard");
		attrstr(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, K_OPS_IN);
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
power_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	k_rdata_t *rd = gcb->context;
	udi_mgmt_cb_t *m = rd->power_mgmt;

	(void)buf;
	(void)st;
	(void)result;
	rd->eng = E_IDLE;
	rd->power_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
	if (rd->leaving) {
		leave(rd);
		return;
	}
	if (rd->off)
		return;			/* it was SUSPEND */
	/* The device may have lost its supply, and its state with it. */
	rd->suspended = FALSE;
	lost_state(rd);
	if (!rd->in_setup)
		setup(rd);
	else
		eng_kick(rd);
	led_next(rd);
}

/* SUSPEND: the port goes off when the commands under way have ended. LED
 * requests wait for RESUME. */
static void
power_try(k_rdata_t *rd)
{
	if (rd->power_mgmt == NULL || rd->eng != E_IDLE || rd->q_len > 0 ||
	    rd->leaving)
		return;
	rd->eng = E_POWER;
	rd->off = TRUE;
	udi_pio_trans(power_done, rd->io_gcb, rd->pio, L_OFF, NULL, rd->mem);
}

static void
k_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	k_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (rd->up && rd->power_mgmt == NULL)
		switch (op) {
		case UDI_DMGMT_SUSPEND:
			if (rd->suspended)
				break;
			rd->suspended = TRUE;
			rd->power_mgmt = cb;
			power_try(rd);
			return;
		case UDI_DMGMT_RESUME:
			if (!rd->suspended)
				break;
			rd->power_mgmt = cb;
			rd->eng = E_POWER;
			port_start(rd, CR_EN | CR_RXINTREN, power_done);
			return;
		case UDI_DMGMT_UNBIND:
			rd->unbind_mgmt = cb;
			leave(rd);
			return;
		default:
			break;
		}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
k_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------------- */

static udi_mgmt_ops_t k_mgmt_ops = {
	k_usage_ind,
	k_enumerate_req,
	k_devmgmt_req,
	k_final_cleanup_req
};

static udi_bus_device_ops_t k_bus_ops = {
	k_bus_channel_event_ind,
	k_bus_bind_ack,
	k_bus_unbind_ack,
	k_intr_attach_ack,
	k_intr_detach_ack
};

static udi_intr_handler_ops_t k_intr_ops = {
	k_intr_channel_event_ind,
	k_intr_event_ind
};

static udi_x_input_provider_ops_t k_in_ops = {
	k_in_channel_event_ind,
	k_in_bind_req,
	k_in_unbind_req,
	k_in_ctrl_req,
	k_in_event_res
};

static udi_ubit8_t k_flags[8] = { 0 };

static udi_primary_init_t k_primary_init = {
	&k_mgmt_ops,
	k_flags,
	0,
	3,			/* enumeration attributes */
	sizeof (k_rdata_t),
	0,
	0
};

static udi_ops_init_t k_ops_init_list[] = {
	{ K_OPS_BUS, K_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&k_bus_ops, k_flags },
	{ K_OPS_IN, K_META_IN, UDI_X_INPUT_PROVIDER_OPS_NUM,
	  sizeof (k_chan_t), (udi_ops_vector_t *)&k_in_ops, k_flags },
	{ K_OPS_IRQ, K_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&k_intr_ops, k_flags },
	{ 0 }
};

static udi_cb_init_t k_cb_init_list[] = {
	{ K_CB_BUS, K_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ K_CB_GCB, 0, 0, 0, 0, NULL },
	{ K_CB_EVENT, K_META_IN, UDI_X_INPUT_EVENT_CB_NUM, 0, 0, NULL },
	{ K_CB_INTR, K_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ K_CB_INTR_EVENT, K_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ K_CB_DETACH, K_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&k_primary_init,
	NULL,
	k_ops_init_list,
	k_cb_init_list,
	NULL,
	NULL
};
