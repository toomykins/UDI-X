/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_adb/cuda.c -- Cuda, the microcontroller of older Power Macs.
 *
 * Both sides exchange packets through the VIA's shift register, which Cuda
 * clocks. Three lines of port B, all active low, frame them. Cuda pulls TREQ
 * low while it has a packet or more of one. The host pulls TIP low during a
 * transfer and toggles TACK for each byte. An interrupt follows each edge.
 *
 * The first byte is the kind of packet, the second a command, or in a reply
 * flags.
 */
#include "adb.h"

#define TREQ		0x08
#define TACK		0x10
#define TIP		0x20
#define KEEP		(0xFF & ~(TACK | TIP))

#define P_ADB		0
#define P_CUDA		1
#define P_ERROR		2

/* flags of an ADB reply */
#define F_POLLED	0x40
#define F_TIMEOUT	0x02

/* commands to Cuda itself */
#define CMD_AUTOPOLL	0x01
#define CMD_GET_TIME	0x03
#define CMD_SET_TIME	0x09
#define CMD_POWER_DOWN	0x0A
#define CMD_RESET	0x11
#define CMD_POLL_LIST	0x19

#define T_ANSWER	500
#define T_SETTLE	4

enum {
	IDLE,
	SETTLE,		/* sync: both lines high for a while */
	SYNC_LOW,	/* sync: TACK low without TIP, Cuda pulls TREQ low */
	SYNC_HIGH,	/* sync: TACK high, Cuda lets TREQ go */
	SENDING,
	WAITING,	/* for the reply */
	READING,
	READ_END	/* the interrupt after TIP went high */
};

static void
start(adb_rdata_t *rd)
{
	rd->at = 1;
	rd->sent = FALSE;
	rd->state = SENDING;
	adb_wait(rd, T_ANSWER);
	adb_step(rd, TREQ, ACR_SR_OUT, rd->out[0], TIP, 0, 0);
}

static void
packet(adb_rdata_t *rd, unsigned kind, unsigned cmd)
{
	rd->out[0] = (udi_ubit8_t)kind;
	rd->out[1] = (udi_ubit8_t)cmd;
	rd->n_out = 2;
}

static void
packet_byte(adb_rdata_t *rd, udi_ubit32_t b)
{
	rd->out[rd->n_out++] = (udi_ubit8_t)b;
}

static void
begin(adb_rdata_t *rd)
{
	const adb_req_t *q = &rd->req;
	int i;

	switch (q->op) {
	case REQ_SYNC:
		rd->state = SETTLE;
		adb_step(rd, 0, ACR_SR_IN, -1, 0, TIP | TACK, STEP_READ_FIRST);
		adb_wait_once(rd, T_SETTLE);
		return;
	case REQ_ADB:
		packet(rd, P_ADB, q->cmd);
		for (i = 0; i < q->n; i++)
			packet_byte(rd, q->data[i]);
		break;
	case REQ_POLL_ON:
		/* first which addresses, then on */
		packet(rd, P_CUDA, CMD_POLL_LIST);
		packet_byte(rd, q->value >> 8);
		packet_byte(rd, q->value);
		rd->sub = 0;
		break;
	case REQ_POLL_OFF:
		packet(rd, P_CUDA, CMD_AUTOPOLL);
		packet_byte(rd, 0);
		break;
	case REQ_CLOCK_GET:
		packet(rd, P_CUDA, CMD_GET_TIME);
		break;
	case REQ_CLOCK_SET:
		packet(rd, P_CUDA, CMD_SET_TIME);
		for (i = 24; i >= 0; i -= 8)
			packet_byte(rd, q->value >> i);
		break;
	case REQ_OFF:
		packet(rd, P_CUDA, CMD_POWER_DOWN);
		break;
	case REQ_RESET:
		packet(rd, P_CUDA, CMD_RESET);
		break;
	default:
		adb_complete(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	start(rd);
}

/* Cuda has something. */
static void
start_reading(adb_rdata_t *rd)
{
	rd->state = READING;
	rd->n_in = 0;
	adb_wait(rd, T_ANSWER);
	adb_step(rd, 0, ACR_SR_IN, -1, TIP, 0, STEP_READ_FIRST);
}

static void
access(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	(void)sr;
	/* The guard has stopped the transfer: read what Cuda has first. The
	 * request waits. */
	if (rd->state == SENDING && rd->at == 1 && (b & TIP) && !(b & TREQ))
		start_reading(rd);
}

static void
reply_to_adb(adb_rdata_t *rd)
{
	const udi_ubit8_t *p = rd->in + 2;
	int n = rd->n_in - 2, i;

	/* Real ones repeat the command before the data. The emulated one does
	 * not, except where there is no data. */
	if (n > 0 && p[0] == rd->req.cmd && (n == 1 || n > 2)) {
		p++;
		n--;
	}
	if (!ADB_IS_TALK(rd->req.cmd) || (rd->in[1] & F_TIMEOUT))
		n = 0;
	for (i = 0; i < n; i++)
		rd->reply[i] = p[i];
	rd->n_reply = n;
	adb_complete(rd, UDI_OK);
}

/* A packet of rd->n_in bytes is in. */
static void
received(adb_rdata_t *rd)
{
	const udi_ubit8_t *p = rd->in;
	udi_boolean_t mine;

	if (rd->n_in >= 3 && p[0] == P_ADB && (p[1] & F_POLLED)) {
		adb_input(rd, p[2], p + 3, rd->n_in - 3);
		mine = FALSE;
	} else {
		mine = rd->req.op != REQ_NONE && rd->sent && rd->n_in >= 2 &&
			(p[0] == P_ERROR || p[0] == rd->out[0]);
	}
	if (!mine) {
		if (rd->req.op == REQ_NONE)
			return;
		/* It came in between. Cuda must not get a request twice, as
		 * the second reply would be taken for that to the next one. */
		if (rd->sent) {
			rd->state = WAITING;
			adb_wait(rd, T_ANSWER);
		} else {
			start(rd);
		}
		return;
	}
	if (p[0] == P_ERROR && rd->req.op != REQ_POLL_ON) {
		adb_complete(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (rd->req.op) {
	case REQ_ADB:
		reply_to_adb(rd);
		return;
	case REQ_POLL_ON:
		/* An old Cuda may not know the list, and then polls all. */
		if (rd->sub++ == 0) {
			packet(rd, P_CUDA, CMD_AUTOPOLL);
			packet_byte(rd, 1);
			start(rd);
			return;
		}
		break;
	case REQ_CLOCK_GET:
		if (rd->n_in < 7) {
			adb_complete(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
		rd->value = (udi_ubit32_t)p[3] << 24 | (udi_ubit32_t)p[4] << 16 |
			(udi_ubit32_t)p[5] << 8 | p[6];
		break;
	default:
		break;
	}
	adb_complete(rd, p[0] == P_ERROR ? UDI_STAT_HW_PROBLEM : UDI_OK);
}

/* The other level of TACK is the clock for the next byte. */
static void
next_byte(adb_rdata_t *rd, unsigned b, int out)
{
	adb_wait(rd, T_ANSWER);
	adb_step(rd, 0, 0, out, b & TACK, ~b & TACK, 0);
}

/* The host's end of a transfer. Cuda interrupts once more. */
static void
end_transfer(adb_rdata_t *rd, int state)
{
	rd->state = state;
	adb_wait(rd, T_ANSWER);
	adb_step(rd, 0, ACR_SR_IN, -1, 0, TIP | TACK, STEP_READ_FIRST);
}

static void
event(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	switch (rd->state) {
	case IDLE:
	case WAITING:
		if (!(b & TREQ))
			start_reading(rd);
		return;
	case SYNC_LOW:
		if (!(b & TREQ)) {
			rd->state = SYNC_HIGH;
			adb_wait(rd, T_ANSWER);
			adb_step(rd, 0, 0, -1, 0, TACK, 0);
		}
		return;
	case SYNC_HIGH:
		if (b & TREQ) {
			rd->state = IDLE;
			adb_complete(rd, UDI_OK);
		}
		return;
	case SENDING:
		if (b & TIP)
			return;			/* from before the transfer */
		if (rd->at == 1 && !(b & TREQ))
			/* Both began at once. Cuda goes first. */
			end_transfer(rd, WAITING);
		else if (rd->at < rd->n_out)
			next_byte(rd, b, rd->out[rd->at++]);
		else {
			rd->sent = TRUE;
			end_transfer(rd, WAITING);
		}
		return;
	case READING:
		/* Cuda asked for this transfer just before it began. What the
		 * interrupt for that saw is no byte. */
		if (b & TIP)
			return;
		if (rd->n_in < N_PACKET)
			rd->in[rd->n_in] = (udi_ubit8_t)sr;
		if (++rd->n_in > 255) {
			/* It never ends. The lines are those of a transfer. */
			rd->state = IDLE;
			rd->resync = rd->retry = TRUE;
			adb_complete(rd, UDI_STAT_HW_PROBLEM);
		} else if (b & TREQ) {
			end_transfer(rd, READ_END);	/* it was the last */
		} else {
			next_byte(rd, b, -1);
		}
		return;
	case READ_END:
		rd->state = IDLE;
		adb_wait_end(rd);
		if (rd->n_in > N_PACKET)
			rd->n_in = N_PACKET;
		received(rd);
		if ((rd->state == IDLE || rd->state == WAITING) && !(b & TREQ))
			start_reading(rd);	/* there is more */
		return;
	default:
		return;
	}
}

static void
timeout(adb_rdata_t *rd)
{
	if (rd->state == SETTLE) {
		rd->state = SYNC_LOW;
		adb_wait(rd, T_ANSWER);
		adb_step(rd, 0, 0, -1, TACK, 0, STEP_READ_FIRST);
		return;
	}
	rd->state = IDLE;
	adb_complete(rd, UDI_STAT_TIMEOUT);
}

const adb_ctl_t adb_cuda = {
	"via-cuda", "Cuda",
	TRUE, TRUE, "power", 0, 1,
	(udi_ubit8_t)~TREQ, TACK | TIP, TACK | TIP, 0x7F,
	begin, access, event, timeout, FALSE, NULL
};
