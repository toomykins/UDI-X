/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ipmi/kcs.c -- the Keyboard Controller Style interface, IPMI 2.0
 * chapter 9. Two byte registers. Every byte goes through a handshake:
 *
 *   IBF  set when the host writes, cleared once the BMC has taken the byte
 *   OBF  set when the BMC has put a byte in Data_Out, cleared by reading it.
 *        It is also the interrupt, so while the host writes, the BMC puts
 *        meaningless bytes there.
 *
 * A read of the status is always followed by a read of a waiting byte in the
 * same trans list. So each byte is taken once, by an interrupt or by a look,
 * and the status with it says whether it belongs to the response. An interrupt
 * result can be old when the region gets it. That is why only a look, which is
 * always recent, decides what to do.
 */
#include "ipmi.h"

#define K_DATA		0
#define K_STATUS	1
#define  ST_OBF		0x01
#define  ST_IBF		0x02
#define  ST_ATN		0x04
#define  ST_STATE	0xC0
#define   IDLE_STATE	0x00
#define   READ_STATE	0x40
#define   WRITE_STATE	0x80
#define K_COMMAND	1
#define  ABORT		0x60
#define  WRITE_START	0x61
#define  WRITE_END	0x62
#define READ_NEXT	0x68		/* to K_DATA */

/* phases */
enum { START = IPMI_START, WRITE, LAST, READ, ABORT_1, ABORT_2, ABORT_3, ABORT_4 };

#define L_COMMAND	(L_OWN + 0)
#define L_DATA		(L_OWN + 1)

/* status in the low byte, Data_Out in the high byte if OBF was set */
#define TAKE_BYTE \
	IN1(R2, K_DATA), { UDI_PIO_SHIFT_LEFT + R2, B4, 8 }, \
	{ UDI_PIO_OR + R0, B4, R2 }

static udi_pio_trans_t reg_list[] = {
	/* L_PEEK */
	IN1(R0, K_STATUS),
	ENDR(R0),
	LABEL(L_INIT), LABEL(L_LOOK), LABEL(L_ARM), LABEL(L_QUIET),
	IN1(R0, K_STATUS),
	MOV(R1, R0), ANDI(R1, ST_OBF),
	SKIPNZ(R1), ENDR(R0),
	TAKE_BYTE,
	ENDR(R0),
	LABEL(L_COMMAND),
	GETWORD(R0), OUT1(R0, K_COMMAND),
	ENDI(0),
	LABEL(L_DATA),
	GETWORD(R0), OUT1(R0, K_DATA),
	ENDI(0)
};

/* Reading the status ends the interrupt of SMS_ATN, reading the byte that of
 * OBF. There is no other sign of whose interrupt it was. */
static udi_pio_trans_t intr_list[] = {
	INTR_ARMING,
	LABEL(1), LABEL(2), LABEL(3),
	IN1(R0, K_STATUS),
	IFGONE(R0, R1), BR(9),
	MOV(R1, R0), ANDI(R1, ST_OBF | ST_ATN),
	SKIPNZ(R1), BR(9),
	ANDI(R1, ST_OBF),
	SKIPNZ(R1), ENDR(R0),
	TAKE_BYTE,
	ENDR(R0),
	LABEL(9),
	INTR_UNCLAIMED
};

static udi_boolean_t
absent(udi_ubit16_t status)
{
	return (status & 0xFF) == 0xFF;
}

static void
put(ipmi_state_t *s, udi_index_t label, udi_ubit8_t byte)
{
	s->mem[M_WORD] = byte;
	s->want = label;
}

static void
note(ipmi_state_t *s, udi_ubit16_t status)
{
	udi_ubit8_t state = (udi_ubit8_t)(status & ST_STATE);

	if ((status & ST_OBF) && state == READ_STATE &&
	    (s->phase == READ || s->phase == ABORT_3)) {
		s->byte = (udi_ubit8_t)(status >> 8);
		s->have_byte = TRUE;
	}
	if ((status & ST_ATN) && !s->attention)
		ipmi_attention(s);
	s->attention = (status & ST_ATN) != 0;
}

static void
event(ipmi_state_t *s, udi_ubit16_t status)
{
	/* Without a byte it was SMS_ATN, perhaps set again since the last look. */
	if (!(status & ST_OBF))
		s->attention = FALSE;
	note(s, status);
}

/* Between two bytes the BMC works on the last one. While it makes up a response
 * IBF is set, or there is no byte to read yet. */
static udi_boolean_t
waiting(ipmi_state_t *s, udi_ubit16_t status)
{
	note(s, status & ~ST_OBF);		/* the read has ended SMS_ATN's
						 * interrupt; no byte is taken */
	return (status & ST_IBF) ||
	       (s->phase == READ && (status & ST_STATE) == READ_STATE &&
		!(status & ST_OBF) && !s->have_byte);
}

static void
recover(ipmi_state_t *s)
{
	s->phase = ABORT_1;
}

/* Get Status/Abort. It works in every state, but only when IBF is clear. */
static void
aborting(ipmi_state_t *s, udi_ubit8_t state)
{
	switch (s->phase) {
	case ABORT_1:
		s->phase = ABORT_2;
		put(s, L_COMMAND, ABORT);
		return;
	case ABORT_2:
		s->phase = ABORT_3;
		s->have_byte = FALSE;
		put(s, L_DATA, 0);
		return;
	case ABORT_3:			/* one byte comes, the error code */
		if (state == READ_STATE) {
			if (s->have_byte) {
				s->phase = ABORT_4;
				put(s, L_DATA, READ_NEXT);
			}
			return;
		}
		break;
	default:
		break;
	}
	if (state == IDLE_STATE)
		ipmi_recovered(s);
	else
		s->phase = ABORT_1;	/* again, when the timer looks */
}

static void
done(ipmi_state_t *s, udi_index_t label, udi_ubit16_t result)
{
	udi_ubit8_t state = (udi_ubit8_t)(result & ST_STATE);

	if (label >= L_OWN)
		return;			/* a byte is written */
	note(s, result);
	if (s->mode == IPMI_IDLE || (result & ST_IBF))
		return;
	if (s->mode == IPMI_RECOVER) {
		aborting(s, state);
		return;
	}
	switch (s->phase) {
	case START:
		if (state != IDLE_STATE) {
			ipmi_restart(s);
			return;
		}
		s->phase = WRITE;
		s->req_pos = 0;
		put(s, L_COMMAND, WRITE_START);
		return;
	case WRITE:
	case LAST:
		if (state != WRITE_STATE)
			break;
		if (s->phase == WRITE && s->req_pos + 1 == s->req_len) {
			s->phase = LAST;
			put(s, L_COMMAND, WRITE_END);
			return;
		}
		if (s->phase == LAST) {
			s->phase = READ;
			s->have_byte = FALSE;
			s->rsp_len = 0;
		}
		put(s, L_DATA, s->req[s->req_pos++]);
		return;
	default:				/* READ */
		if (state == IDLE_STATE) {
			ipmi_finish(s);
			return;
		}
		if (state != READ_STATE)
			break;
		if (!s->have_byte)
			return;
		s->have_byte = FALSE;
		if (s->rsp_len < sizeof s->rsp)
			s->rsp[s->rsp_len] = s->byte;
		else if (s->rsp_len > 2 * sizeof s->rsp)
			break;			/* it does not end */
		s->rsp_len++;
		put(s, L_DATA, READ_NEXT);
		return;
	}
	udi_debug_printf("udi_ipmi: kcs: status %02x in phase %d\n",
			 (unsigned)(result & 0xFF), (int)s->phase);
	ipmi_fail(s, UDI_STAT_HW_PROBLEM);
}

ipmi_protocol_t ipmi_kcs = {
	"kcs", reg_list, intr_list,
	sizeof reg_list / sizeof reg_list[0], sizeof intr_list / sizeof intr_list[0],
	2, absent, recover, event, waiting, done
};
