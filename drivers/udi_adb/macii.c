/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_adb/macii.c -- the two VIAs of a Quadra 800.
 *
 * VIA1 has the ADB transceiver, as the Macintosh II had it, and the clock chip
 * with the parameter RAM. VIA2 switches the power off.
 *
 * Two lines to the transceiver say where in a transaction the host is: a new
 * command, an even or an odd byte, or idle. For each change it moves one byte
 * through the shift register and interrupts. Its line INT, active low, means
 * something else each time. When idle, the transceiver repeats the last Talk
 * command by itself, and interrupts if a device answers. If another device
 * wants to be asked, the driver has to do that.
 */
#include "adb.h"

#define ST_MASK		0x30
#define ST_NEW		0x00
#define ST_EVEN		0x10
#define ST_ODD		0x20
#define ST_IDLE		0x30
#define INT		0x08

#define RTC_DATA	0x01
#define RTC_CLOCK	0x02
#define RTC_ENABLE	0x04

/* commands to the clock chip. 0x80 makes it a read. */
#define RTC_READ	0x80
#define RTC_SECONDS(n)	(0x01 | (n) << 2)	/* 0 to 3, low to high */
#define RTC_PROTECT	0x35		/* one byte: */
#define RTC_PROTECTED	0x80
#define RTC_RAM(sector)	(0x38 | (sector))

#define T_BYTE		100
#define TRIES		4	/* to read the clock while it does not tick */

enum {
	IDLE,
	SENDING,
	POLLED,		/* taking what a device sent by itself */
	ANSWER,
	RTC_BUSY
};

#define DIRB_OUT	(ST_MASK | RTC_DATA | RTC_CLOCK | RTC_ENABLE)

/* ---- the clock chip ------------------------------------------------------------------- */

/* Up to three bytes to the chip, and one back */
static void
rtc(adb_rdata_t *rd, int n, unsigned b0, unsigned b1, unsigned b2,
    udi_boolean_t reply)
{
	rd->state = RTC_BUSY;
	rd->mem->rtc_n = (udi_ubit8_t)n;
	rd->mem->rtc[0] = (udi_ubit8_t)b0;
	rd->mem->rtc[1] = (udi_ubit8_t)b1;
	rd->mem->rtc[2] = (udi_ubit8_t)b2;
	rd->mem->rtc_read = reply;
	adb_trans(rd, L_RTC);
}

/* rd->sub counts the steps of a request, from 0. */
static void
rtc_step(adb_rdata_t *rd)
{
	const adb_req_t *q = &rd->req;
	unsigned at = (unsigned)q->value & 0xFF;
	unsigned ram = RTC_RAM(at >> 5), low = (at & 0x1F) << 2;

	switch (q->op) {
	case REQ_CLOCK_GET:
		rtc(rd, 1, RTC_READ | RTC_SECONDS(rd->sub & 3), 0, 0, TRUE);
		return;
	case REQ_CLOCK_SET:
		if (rd->sub == 0)
			rtc(rd, 2, RTC_PROTECT, 0, 0, FALSE);
		else if (rd->sub < 5)
			rtc(rd, 2, RTC_SECONDS(rd->sub - 1),
			    (unsigned)(q->value >> (8 * (rd->sub - 1))), 0, FALSE);
		else
			rtc(rd, 2, RTC_PROTECT, RTC_PROTECTED, 0, FALSE);
		return;
	case REQ_RAM_READ:
		rtc(rd, 2, RTC_READ | ram, low, 0, TRUE);
		return;
	default:
		if (rd->sub == 0)
			rtc(rd, 2, RTC_PROTECT, 0, 0, FALSE);
		else if (rd->sub == 1)
			rtc(rd, 3, ram, low, q->data[0], FALSE);
		else
			rtc(rd, 2, RTC_PROTECT, RTC_PROTECTED, 0, FALSE);
		return;
	}
}

static void
rtc_done(adb_rdata_t *rd, unsigned v)
{
	int last = 0;

	switch (rd->req.op) {
	case REQ_CLOCK_GET:
		if ((rd->sub & 3) == 0)
			rd->value = 0;
		rd->value |= (udi_ubit32_t)v << (8 * (rd->sub & 3));
		if ((rd->sub & 3) != 3)
			break;
		/* The bytes belong together if two readings are the same. */
		if (rd->sub > 3 && rd->value == rd->first)
			last = rd->sub;
		else if (rd->sub == 4 * TRIES - 1) {
			rd->state = IDLE;
			adb_complete(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->first = rd->value;
		break;
	case REQ_CLOCK_SET:
		last = 5;
		break;
	case REQ_RAM_WRITE:
		last = 2;
		break;
	default:
		rd->reply[0] = (udi_ubit8_t)v;
		break;
	}
	if ((rd->req.op == REQ_RAM_READ || last != 0) && rd->sub >= last) {
		rd->state = IDLE;
		adb_complete(rd, UDI_OK);
		return;
	}
	rd->sub++;
	rtc_step(rd);
}

/* ---- the transceiver -------------------------------------------------------------------- */

static void
line_state(adb_rdata_t *rd, unsigned acr, int out, unsigned st, unsigned read)
{
	adb_step(rd, 0, acr, out, ST_MASK & ~st, st, read);
}

/* from an even byte to an odd one, and back, or from the command to even */
static void
next_byte(adb_rdata_t *rd, unsigned b, unsigned acr, int out)
{
	adb_wait(rd, T_BYTE);
	line_state(rd, acr, out, (b & ST_MASK) == ST_EVEN ? ST_ODD : ST_EVEN,
		   out < 0 ? STEP_READ_FIRST : 0);
}

/* The transaction is over. The emulated transceiver interrupts for that,
 * real ones do not, so the step clears it. */
static void
go_idle(adb_rdata_t *rd)
{
	rd->state = IDLE;
	adb_wait_end(rd);
	line_state(rd, ACR_SR_IN, -1, ST_IDLE, STEP_READ_LAST);
}

static void
receive(adb_rdata_t *rd, int state, unsigned cmd)
{
	rd->state = state;
	rd->in[0] = (udi_ubit8_t)cmd;
	rd->n_in = 0;
	rd->timed_out = FALSE;
}

static void
begin(adb_rdata_t *rd)
{
	const adb_req_t *q = &rd->req;
	int i;

	rd->sub = 0;
	switch (q->op) {
	case REQ_SYNC:
		rd->last_talk = 0;
		rd->state = SENDING;
		rd->n_out = 0;
		adb_wait_once(rd, 1);
		line_state(rd, ACR_SR_IN, -1, ST_IDLE, STEP_READ_LAST);
		return;
	case REQ_ADB:
		rd->out[0] = q->cmd;
		for (i = 0; i < q->n; i++)
			rd->out[i + 1] = q->data[i];
		rd->n_out = q->n + 1;
		rd->at = 1;
		rd->state = SENDING;
		adb_wait(rd, T_BYTE);
		line_state(rd, ACR_SR_OUT, q->cmd, ST_NEW, 0);
		return;
	case REQ_POLL_ON:	/* it polls all the time */
	case REQ_POLL_OFF:
		adb_complete(rd, UDI_OK);
		return;
	case REQ_CLOCK_GET:
	case REQ_CLOCK_SET:
	case REQ_RAM_READ:
	case REQ_RAM_WRITE:
		rtc_step(rd);
		return;
	default:
		adb_complete(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
}

static void
access(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	(void)b;
	if (rd->state == RTC_BUSY)
		rtc_done(rd, sr);
}

/* rd->n_in counts the bytes of the register, which follow the command in
 * rd->in. */
static void
byte_in(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	int i, state = rd->state;

	if (!(b & INT)) {
		if (rd->n_in == 0) {
			rd->timed_out = TRUE;
		} else if (rd->n_in == 1) {
			rd->srq = TRUE;
		} else {
			/* the end. This byte is none of the device. */
			if (rd->timed_out)
				rd->n_in = 0;
			go_idle(rd);
			if (state == POLLED) {
				if (rd->n_in > 0 && ADB_IS_POLL(rd->in[0]))
					adb_input(rd, rd->in[0], rd->in + 1,
						  rd->n_in);
				return;		/* a request begins again */
			}
			for (i = 0; i < rd->n_in; i++)
				rd->reply[i] = rd->in[i + 1];
			rd->n_reply = rd->n_in;
			adb_complete(rd, UDI_OK);
			return;
		}
	}
	if (rd->n_in == ADB_DATA) {
		/* It should have ended. */
		go_idle(rd);
		if (state == ANSWER)
			adb_complete(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->in[++rd->n_in] = (udi_ubit8_t)sr;
	next_byte(rd, b, 0, -1);
}

static void
event(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	/* An interrupt from before the transaction. If a device was first, there
	 * is another one after the command. */
	if (rd->state != IDLE && (b & ST_MASK) == ST_IDLE)
		return;
	switch (rd->state) {
	case IDLE:
		if (!(b & INT)) {
			receive(rd, POLLED, sr);
			next_byte(rd, b, 0, -1);
		}
		return;
	case SENDING:
		if (rd->n_out == 0)
			return;			/* REQ_SYNC waits for the timer */
		if (rd->at == 1 && !(b & INT)) {
			/* A device was first. The byte that says which is
			 * lost, but it answered the last Talk. */
			receive(rd, POLLED, rd->last_talk);
			next_byte(rd, b, ACR_SR_IN, -1);
			return;
		}
		if (rd->at < rd->n_out) {
			next_byte(rd, b, 0, rd->out[rd->at++]);
			return;
		}
		if (ADB_IS_TALK(rd->out[0])) {
			rd->last_talk = rd->out[0];
			receive(rd, ANSWER, rd->out[0]);
			next_byte(rd, b, ACR_SR_IN, -1);
			return;
		}
		if (rd->out[0] == ADB_RESET)
			rd->last_talk = 0;
		go_idle(rd);
		rd->n_reply = 0;
		adb_complete(rd, UDI_OK);
		return;
	case POLLED:
	case ANSWER:
		byte_in(rd, b, sr);
		return;
	default:
		return;
	}
}

static void
timeout(adb_rdata_t *rd)
{
	udi_boolean_t sync = rd->state == SENDING && rd->n_out == 0;

	rd->state = IDLE;
	adb_complete(rd, sync ? UDI_OK : UDI_STAT_TIMEOUT);
}

/* After an autopoll that came first the request has to begin again. */
static udi_boolean_t
more(adb_rdata_t *rd)
{
	if (rd->state != IDLE || rd->req.op != REQ_ADB)
		return FALSE;
	begin(rd);
	return TRUE;
}

const adb_ctl_t adb_macii = {
	"apple,quadra800-via1", "Quadra VIA1",
	TRUE, TRUE, "nvram", ADB_RAM, 1,
	(udi_ubit8_t)~INT, DIRB_OUT, ST_IDLE | RTC_ENABLE, INT_SR,
	begin, access, event, timeout, TRUE, more
};

/* ---- VIA2 ----------------------------------------------------------------------------------- */

static void
via2_begin(adb_rdata_t *rd)
{
	if (rd->req.op == REQ_OFF)
		adb_trans(rd, L_POWER_OFF);
	else
		adb_complete(rd, rd->req.op == REQ_SYNC ? UDI_OK :
			     UDI_STAT_NOT_SUPPORTED);
}

static void
via2_access(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	(void)b;
	(void)sr;
	adb_complete(rd, UDI_OK);
}

static void
via2_event(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	(void)rd;
	(void)b;
	(void)sr;
}

static void
via2_timeout(adb_rdata_t *rd)
{
	(void)rd;
}

const adb_ctl_t adb_via2 = {
	"apple,quadra800-via2", "Quadra VIA2",
	FALSE, FALSE, "power", 0, 0,
	0, 0, 0, 0,
	via2_begin, via2_access, via2_event, via2_timeout, FALSE, NULL
};
