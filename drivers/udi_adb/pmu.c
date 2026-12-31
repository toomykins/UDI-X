/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_adb/pmu.c -- the PMU, the power manager of newer Macs.
 *
 * The host sends a command with a fixed or a stated number of bytes, then
 * takes the reply, all through the VIA's shift register. TREQ (from the host)
 * and TACK (from the PMU), both active low, shake hands for each byte: TREQ
 * low, an interrupt of the shift register, TACK low, TREQ high, TACK high.
 *
 * The PMU never begins. It pulls another interrupt line when it has a message,
 * until INT_ACK has fetched all. Also the answers to ADB commands come so.
 */
#include "adb.h"

#define TACK		0x08
#define TREQ		0x10

#define CMD_ADB		0x20	/* a stated number of bytes, no reply */
#define CMD_POLL_OFF	0x21
#define CMD_SET_RTC	0x30
#define CMD_READ_RTC	0x38
#define CMD_INT_MASK	0x70
#define CMD_INT_ACK	0x78	/* the reply states its length */
#define CMD_SHUTDOWN	0x7E
#define CMD_RESET	0xD0
#define CMD_VERSION	0xEA

/* messages, also the bits of the mask */
#define INT_ADB_AUTO	0x04	/* with INT_ADB: not an answer */
#define INT_ADB		0x10

#define T_BYTE		100
#define T_ADB		500	/* a reset of the bus takes a while */
#define T_ACK		1	/* between two looks at TACK */
#define ACKS		100
#define DRAIN		40	/* more than any reply */
#define MESSAGES	32	/* in one go */

enum {
	IDLE,
	SENDING,
	READING,
	TACK_HIGH,	/* before anything: the PMU has to be ready */
	ADB_ANSWER	/* the command is through, its answer is a message */
};

/* what rd->sub says about the exchange under way */
enum {
	FOR_REQ,
	FOR_MESSAGE,
	SYNC_1, SYNC_2, SYNC_DRAIN, SYNC_MASK
};

#define STATED	-1

/* Send rd->out, then take that many bytes. */
static void
exchange(adb_rdata_t *rd, int what, int reply)
{
	rd->sub = what;
	rd->want = reply;
	rd->n_in = rd->at = 0;
	rd->looks = 0;
	rd->state = TACK_HIGH;
	adb_step(rd, 0, 0, -1, 0, TREQ, 0);
}

static void
command(adb_rdata_t *rd, unsigned cmd)
{
	rd->out[0] = (udi_ubit8_t)cmd;
	rd->n_out = 1;
}

static void
byte(adb_rdata_t *rd, udi_ubit32_t b)
{
	rd->out[rd->n_out++] = (udi_ubit8_t)b;
}

static void
get_messages(adb_rdata_t *rd)
{
	rd->attention = FALSE;
	command(rd, CMD_INT_ACK);
	exchange(rd, FOR_MESSAGE, STATED);
}

static void
send_adb(adb_rdata_t *rd)
{
	const adb_req_t *q = &rd->req;
	int i;

	rd->sent = TRUE;
	command(rd, CMD_ADB);
	byte(rd, 3U + q->n);
	byte(rd, q->cmd);
	byte(rd, rd->poll_mask != 0 ? 2 : 0);	/* go on polling */
	byte(rd, q->n);
	for (i = 0; i < q->n; i++)
		byte(rd, q->data[i]);
	exchange(rd, FOR_REQ, 0);
}

static void
begin(adb_rdata_t *rd)
{
	const adb_req_t *q = &rd->req;
	int i, reply = 0;

	rd->asked = rd->sent = FALSE;
	rd->messages = 0;
	switch (q->op) {
	case REQ_SYNC:
		command(rd, CMD_VERSION);
		exchange(rd, SYNC_1, 1);
		return;
	case REQ_ADB:
		/* The answer would take the place of a key that waits. */
		get_messages(rd);
		return;
	case REQ_POLL_ON:
		command(rd, CMD_ADB);
		byte(rd, 4);
		byte(rd, 0);
		byte(rd, 0x86);
		byte(rd, q->value >> 8);
		byte(rd, q->value);
		break;
	case REQ_POLL_OFF:
		command(rd, CMD_POLL_OFF);
		break;
	case REQ_CLOCK_GET:
		command(rd, CMD_READ_RTC);
		reply = 4;
		break;
	case REQ_CLOCK_SET:
		command(rd, CMD_SET_RTC);
		for (i = 24; i >= 0; i -= 8)
			byte(rd, q->value >> i);
		break;
	case REQ_OFF:
		command(rd, CMD_SHUTDOWN);
		byte(rd, 'M');
		byte(rd, 'A');
		byte(rd, 'T');
		byte(rd, 'T');
		reply = 1;
		break;
	case REQ_RESET:
		command(rd, CMD_RESET);
		break;
	default:
		adb_complete(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	exchange(rd, FOR_REQ, reply);
}

/* ---- what the PMU sent --------------------------------------------------------- */

static void
adb_answer(adb_rdata_t *rd, const udi_ubit8_t *p, int n)
{
	int i;

	if (!ADB_IS_TALK(rd->req.cmd) || n < 2) {
		n = 0;			/* nothing, or only the command */
	} else if (p[0] == 1 && n == 2 + p[1]) {
		p += 2;			/* so says the emulated one */
		n -= 2;
	} else {
		p++;
		n--;
	}
	for (i = 0; i < n; i++)
		rd->reply[i] = p[i];
	rd->n_reply = n;
	adb_complete(rd, UDI_OK);
}

/* An ADB command is on its way. The PMU will say when the answer is there. */
static void
wait_for_answer(adb_rdata_t *rd)
{
	if (rd->asked) {
		/* It is silent. So is one without a bus. */
		rd->state = IDLE;
		adb_complete(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	rd->state = ADB_ANSWER;
	adb_wait_once(rd, T_ADB);
}

/*
 * After a message the PMU may have more, which the interrupt does not say
 * again. Zero means that it has not.
 */
static void
message(adb_rdata_t *rd)
{
	const udi_ubit8_t *p = rd->in + 1;
	int n = rd->n_in - 1;
	udi_boolean_t waits = rd->req.op == REQ_ADB && rd->sent;

	if (n < 0 || rd->in[0] == 0 || ++rd->messages > MESSAGES) {
		/* or it never ends */
		rd->messages = 0;
		if (waits)
			wait_for_answer(rd);
		else if (rd->req.op == REQ_ADB)
			send_adb(rd);
		return;
	}
	rd->attention = TRUE;
	if ((rd->in[0] & INT_ADB) && n > 0) {
		/* The flag for polled data is still there if they came just
		 * before the command, whose answer then took their place. */
		if ((rd->in[0] & INT_ADB_AUTO) && ADB_IS_POLL(p[0])) {
			adb_input(rd, p[0], p + 1, n - 1);
		} else if (waits) {
			adb_answer(rd, p, n);
			return;
		}
	}
	if (rd->req.op == REQ_ADB)
		get_messages(rd);
}

/* An exchange has ended. */
static void
finished(adb_rdata_t *rd)
{
	const udi_ubit8_t *p = rd->in;

	rd->state = IDLE;
	switch (rd->sub) {
	case FOR_MESSAGE:
		message(rd);
		return;
	case SYNC_1:
	case SYNC_2:
		command(rd, CMD_INT_MASK);
		byte(rd, INT_ADB);
		exchange(rd, SYNC_MASK, 0);
		return;
	case SYNC_DRAIN:
		command(rd, CMD_VERSION);
		exchange(rd, SYNC_2, 1);
		return;
	case SYNC_MASK:
		rd->attention = TRUE;	/* it may have old ones */
		adb_complete(rd, UDI_OK);
		return;
	default:
		break;
	}
	if (rd->req.op == REQ_CLOCK_GET)
		rd->value = (udi_ubit32_t)p[0] << 24 | (udi_ubit32_t)p[1] << 16 |
			(udi_ubit32_t)p[2] << 8 | p[3];
	if (rd->req.op == REQ_ADB) {
		if (rd->attention) {
			get_messages(rd);
			return;
		}
		wait_for_answer(rd);
		return;
	}
	adb_complete(rd, UDI_OK);
}

/* ---- the handshake ---------------------------------------------------------------- */

/* Both lines are high. */
static void
next(adb_rdata_t *rd)
{
	if (rd->at < rd->n_out) {
		rd->state = SENDING;
		adb_wait(rd, T_BYTE);
		adb_step(rd, 0, ACR_SR_OUT, rd->out[rd->at++], TREQ, 0, 0);
	} else if (rd->want == STATED || rd->n_in < rd->want) {
		rd->state = READING;
		adb_wait(rd, T_BYTE);
		adb_step(rd, 0, ACR_SR_IN, -1, TREQ, 0, STEP_READ_FIRST);
	} else {
		if (rd->n_in > N_PACKET)
			rd->n_in = N_PACKET;
		finished(rd);
	}
}

static void
access(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	(void)sr;
	if (rd->state != TACK_HIGH)
		return;
	if ((b & (TACK | TREQ)) == (TACK | TREQ)) {
		rd->looks = 0;
		next(rd);
	} else if (++rd->looks < ACKS) {
		adb_wait_once(rd, T_ACK);
	} else {
		rd->state = IDLE;
		adb_complete(rd, UDI_STAT_TIMEOUT);
	}
}

/* A byte is through. The rest of its handshake is quick. */
static void
event(adb_rdata_t *rd, unsigned b, unsigned sr)
{
	if ((rd->state != SENDING && rd->state != READING) || (b & TREQ))
		return;
	adb_wait_end(rd);
	if (rd->state == READING) {
		if (rd->want == STATED) {
			rd->want = (int)sr;
		} else {
			if (rd->n_in < N_PACKET)
				rd->in[rd->n_in] = (udi_ubit8_t)sr;
			rd->n_in++;
		}
	}
	rd->state = TACK_HIGH;
	adb_trans(rd, L_PMU_ACK);
}

static void
timeout(adb_rdata_t *rd)
{
	switch (rd->state) {
	case TACK_HIGH:
		adb_trans(rd, L_PMU_ACK);
		return;
	case ADB_ANSWER:
		rd->asked = TRUE;
		get_messages(rd);
		return;
	default:
		break;
	}
	if (rd->sub == SYNC_1 || rd->sub == SYNC_DRAIN) {
		/* Perhaps it still has the reply to an earlier command. */
		rd->n_out = 0;
		if (rd->sub == SYNC_1)
			exchange(rd, SYNC_DRAIN, DRAIN);
		else
			finished(rd);
		return;
	}
	rd->state = IDLE;
	adb_complete(rd, UDI_STAT_TIMEOUT);
}

static udi_boolean_t
more(adb_rdata_t *rd)
{
	if (!rd->attention ||
	    !(rd->state == ADB_ANSWER ||
	      (rd->state == IDLE && rd->req.op == REQ_NONE)))
		return FALSE;
	adb_wait_end(rd);
	get_messages(rd);
	return TRUE;
}

const adb_ctl_t adb_pmu = {
	"via-pmu", "PMU",
	TRUE, TRUE, "power", 0, 2,
	(udi_ubit8_t)~TACK, TREQ, TREQ, 0x7F,
	begin, access, event, timeout, FALSE, more
};
