/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ipmi/bt.c -- the Block Transfer interface, IPMI 2.0 chapter 11.
 * Three byte registers. A whole message goes through a FIFO, with a length
 * byte in front and a sequence number that the response repeats:
 *
 *   length, NetFn/LUN, sequence, command, data			request
 *   length, NetFn/LUN, sequence, command, completion code, data	response
 *
 * A response that comes after its request has timed out is known by its number
 * and dropped.
 */
#include "ipmi.h"

#define B_CTRL		0
#define  CLR_WR		0x01		/* write 1: rewind the FIFO pointers */
#define  CLR_RD		0x02
#define  H2B_ATN	0x04		/* write 1: the request is complete */
#define  B2H_ATN	0x08		/* the response is, write 1 to clear */
#define  SMS_ATN	0x10		/* write 1 to clear */
#define  H_BUSY		0x40		/* write 1 to toggle */
#define  B_BUSY		0x80
#define B_FIFO		1
#define B_INTMASK	2
#define  IRQ_ON		0x01
#define  IRQ		0x02		/* pending, write 1 to clear */

enum { START = IPMI_START, WAIT };

#define L_SEND		(L_OWN + 0)	/* M_WORD bytes at 0 */

#define FIFO(op) \
	IMM(R2, B_FIFO), IMM(R3, 0), \
	{ (op), B1, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R2, 0, R7) }

/* The control register. SMS_ATN is cleared as it is seen, so that each one is
 * reported once. */
#define LOOK \
	IN1(R0, B_CTRL), \
	MOV(R1, R0), ANDI(R1, SMS_ATN), \
	SKIPZ(R1), OUT1(R1, B_CTRL), \
	ENDR(R0)

static udi_pio_trans_t reg_list[] = {
	/* L_PEEK */
	IN1(R0, B_CTRL),
	ENDR(R0),
	LABEL(L_INIT),
	/* left over from the firmware or an earlier driver */
	IN1(R0, B_CTRL), ANDI(R0, H_BUSY),
	SKIPZ(R0), OUT1(R0, B_CTRL),
	PUT1(B_CTRL, CLR_WR | CLR_RD | B2H_ATN),
	/* The line may be shared, and nobody listens for us yet. */
	PUT1(B_INTMASK, IRQ),
	LOOK,
	LABEL(L_ARM),
	PUT1(B_INTMASK, IRQ_ON | IRQ),
	LABEL(L_LOOK),
	LOOK,
	LABEL(L_QUIET),
	PUT1(B_INTMASK, IRQ),
	ENDI(0),
	LABEL(L_SEND),
	PUT1(B_CTRL, CLR_WR),
	GETWORD(R7), FIFO(UDI_PIO_REP_OUT_IND),
	PUT1(B_CTRL, H2B_ATN),
	ENDI(0),
	LABEL(L_RECEIVE),		/* length to M_WORD, the rest to 0 */
	PUT1(B_CTRL, H_BUSY),
	PUT1(B_CTRL, B2H_ATN),
	PUT1(B_CTRL, CLR_RD),
	IN1(R7, B_FIFO), SETWORD(R7),
	FIFO(UDI_PIO_REP_IN_IND),
	PUT1(B_CTRL, H_BUSY),
	/* The device does not raise an interrupt while another is pending, so
	 * end one that a look has overtaken. SMS_ATN may have shared it.
	 * Written back, IRQ clears itself and IRQ_ON stays as it is. */
	IN1(R1, B_INTMASK), OUT1(R1, B_INTMASK),
	LOOK
};

static udi_pio_trans_t intr_list[] = {
	INTR_ARMING,
	LABEL(1), LABEL(2), LABEL(3),
	IN1(R0, B_INTMASK),
	IFGONE(R0, R1), BR(9),
	ANDI(R0, IRQ),
	SKIPNZ(R0), BR(9),
	PUT1(B_INTMASK, IRQ_ON | IRQ),
	LOOK,
	LABEL(9),
	INTR_UNCLAIMED
};

static udi_boolean_t
absent(udi_ubit16_t status)
{
	return status == 0xFF;
}

static void
event(ipmi_state_t *s, udi_ubit16_t status)
{
	if (status & SMS_ATN)
		ipmi_attention(s);
}

static udi_boolean_t
waiting(ipmi_state_t *s, udi_ubit16_t status)
{
	(void)s;
	return !(status & B2H_ATN);
}

/* The next look that finds the BMC ready ends this. */
static void
recover(ipmi_state_t *s)
{
	s->phase = WAIT;
}

static void
send(ipmi_state_t *s)
{
	udi_ubit8_t *b = (udi_ubit8_t *)s->mem;

	s->seq++;
	b[0] = (udi_ubit8_t)(s->req_len + 1);
	b[1] = s->req[0];
	b[2] = s->seq;
	udi_memcpy(b + 3, s->req + 1, s->req_len - 1U);
	s->mem[M_WORD] = s->req_len + 2UL;
	s->phase = WAIT;
	s->want = L_SEND;
}

/* FALSE if it was not the response to the current request. */
static udi_boolean_t
received(ipmi_state_t *s)
{
	const udi_ubit8_t *b = (const udi_ubit8_t *)s->mem;
	udi_ubit32_t len = s->mem[M_WORD];

	if (s->mode != IPMI_ACTIVE || s->phase != WAIT ||
	    (len >= 2 && b[1] != s->seq)) {
		udi_debug_printf("udi_ipmi: bt: late response dropped\n");
		return FALSE;
	}
	s->rsp_len = 0;
	if (len >= 2) {
		s->rsp[0] = b[0];
		udi_memcpy(s->rsp + 1, b + 2, len - 2);
		s->rsp_len = (udi_ubit16_t)(len - 1);
	}
	ipmi_finish(s);
	return TRUE;
}

static void
done(ipmi_state_t *s, udi_index_t label, udi_ubit16_t result)
{
	if (label == L_SEND)
		return;
	event(s, result);
	if (label == L_RECEIVE) {
		/* One response at a time: a device that never clears the flag
		 * has to wait for the timer. */
		if (received(s) || (result & B2H_ATN))
			return;
	}
	if (result & B2H_ATN)
		s->want = L_RECEIVE;
	else if (result & (B_BUSY | H2B_ATN))
		return;
	else if (s->mode == IPMI_RECOVER)
		ipmi_recovered(s);
	else if (s->mode == IPMI_ACTIVE && s->phase == START)
		send(s);
}

ipmi_protocol_t ipmi_bt = {
	"bt", reg_list, intr_list,
	sizeof reg_list / sizeof reg_list[0], sizeof intr_list / sizeof intr_list[0],
	3, absent, recover, event, waiting, done
};
