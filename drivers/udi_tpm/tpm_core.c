/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * See tpm_core.h. Written from the TCG PC Client Platform TPM Profile (PTP)
 * 1.05 and the TIS 1.3 specification. PROVENANCE.md has the details.
 *
 * One job runs at a time: the probe, a command or the stop. It is a chain of
 * states. A state looks at the register that was read last, asks the driver
 * for the next access and is continued by tpm_core_done(). Every wait has a
 * limit. A command that takes too long is cancelled, then aborted. If the TPM
 * ignores both the request fails and the next one tries the TPM again.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "tpm_core.h"

/* TPM_ACCESS, a byte */
#define ACCESS_VALID	0x80
#define ACCESS_ACTIVE	0x20		/* write: give it up */
#define ACCESS_REQUEST	0x02
/* TPM_STS: status, 16 bits of burst count, and for TPM 2.0 a control byte */
#define STS_VALID	0x80
#define STS_READY	0x40		/* write: get ready, or abort */
#define STS_GO		0x20
#define STS_DATA	0x10
#define STS_EXPECT	0x08
#define STS_BURST(v)	(((v) >> 8) & 0xFFFF)
#define STS_CONTROL	3		/* offset of the control byte */
#define CONTROL_CANCEL	0x01

/* the CRB of locality 0 */
#define C_LOC_STATE	0x00
#define  LOC_VALID	0x80
#define  LOC_ACTIVE(v)	(((v) >> 2) & 7)
#define  LOC_ASSIGNED	0x02
#define C_LOC_CTRL	0x08
#define  LOC_REQUEST	0x01
#define  LOC_RELINQUISH	0x02
#define C_INTF_ID	0x30
#define C_VENDOR	0x34
#define C_REQ		0x40		/* bits go back to 0 when done */
#define  REQ_READY	0x01
#define  REQ_IDLE	0x02
#define C_STS		0x44
#define  CSTS_FATAL	0x01
#define C_CANCEL	0x48
#define C_START		0x4C		/* goes back to 0 with the response */
#define C_CMD_SIZE	0x58
#define C_CMD_ADDR	0x5C
#define C_RSP_SIZE	0x64
#define C_RSP_ADDR	0x68
#define C_BUFFER	0x80
#define C_PAGE		0x1000

#define GONE		0xFFFFFFFFUL	/* nobody decodes the address */

/* Limits in ms. The profile's TIMEOUT_A and TIMEOUT_B defaults. */
#define T_LOCALITY	750
#define T_REPLY		2000

#define POLL_MAX	32		/* ms between looks at a command */
#define POLL_INTR	500		/* the same if interrupts work */

enum { JOB_NONE, JOB_PROBE, JOB_COMMAND, JOB_STOP };

enum {
	S_IDLE, S_ENDED, S_COPY,
	/* FIFO */
	S_LOCALITY, S_READY, S_FILL, S_FILLED, S_DRAIN, S_DRAINED, S_LAST,
	S_ID, S_REV, S_SUM_OUT, S_SUM_IN,
	/* CRB */
	S_LOC_ASKED, S_LOC_STATE, S_FREE, S_REQ_FREE, S_REQ_ASKED, S_REQ_READY,
	S_FATAL, S_LIMITS, S_VENDOR, S_INTF, S_WRITTEN, S_UNCANCELLED,
	S_FINISHED, S_UNCANCEL_END, S_HEADER, S_RESPONSE,
	/* both */
	S_GO, S_CANCELLING, S_EXEC
};

static void step(tpm_core_t *t);

/* ---- requests ------------------------------------------------------------------ */

static udi_ubit32_t
length_of(const udi_ubit8_t *header)
{
	return (udi_ubit32_t)header[2] << 24 | (udi_ubit32_t)header[3] << 16 |
	       (udi_ubit32_t)header[4] << 8 | (udi_ubit32_t)header[5];
}

/* Answer the current request, if its client still waits for it. */
static void
answer(tpm_core_t *t, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = t->cur;

	t->cur = NULL;
	if (cb == NULL)
		return;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
flush(tpm_core_t *t, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while (t->q_n > 0) {
		cb = t->q[t->q_head];
		t->q_head = (udi_ubit8_t)((t->q_head + 1) % TPM_GIO_QUEUE);
		t->q_n--;
		udi_gio_xfer_nak(cb, st);
	}
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	tpm_core_t *t = tpm_core_of(((tpm_chan_t *)gcb->context)->rdata);
	udi_gio_bind_cb_t *u = t->child_unbind;

	t->copying = FALSE;
	t->cur->data_buf = buf;
	answer(t, u == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	if (u != NULL) {
		t->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
	t->state = S_IDLE;
	step(t);
}

/* ---- the driver's services ------------------------------------------------------- */

static void
get(tpm_core_t *t, udi_ubit32_t reg)
{
	t->busy = TRUE;
	tpm_get(t, reg);
}

/* Write, and go on in that state. */
static void
put(tpm_core_t *t, udi_ubit8_t state, udi_ubit32_t reg, udi_ubit32_t size,
    udi_ubit32_t val)
{
	t->state = state;
	t->busy = TRUE;
	tpm_put(t, reg, size, val);
}

static void
restart_clock(tpm_core_t *t)
{
	t->since = udi_time_current();
	t->interval = 1;
}

/* Go to a state that looks at a register, as often as it takes. */
static void
look(tpm_core_t *t, udi_ubit8_t state, udi_ubit32_t reg)
{
	t->state = state;
	t->poll_reg = reg;
	restart_clock(t);
	get(t, reg);
}

static udi_ubit32_t
waited(tpm_core_t *t)
{
	udi_time_t d = udi_time_since(t->since);

	if (d.seconds >= 4000000UL)
		return 4000000000UL;
	return d.seconds * 1000 + d.nanoseconds / 1000000;
}

/* Read the register again after a while. */
static void
nap(tpm_core_t *t, udi_ubit32_t ms)
{
	t->busy = t->napping = TRUE;
	tpm_sleep(t, ms);
}

/* The same, unless this has gone on for too long. */
static udi_boolean_t
patience(tpm_core_t *t, udi_ubit32_t limit)
{
	udi_ubit32_t ms = t->interval;

	if (waited(t) >= limit)
		return FALSE;
	if (t->interval < POLL_MAX)
		t->interval *= 2;
	nap(t, ms);
	return TRUE;
}

/* ---- commands ----------------------------------------------------------------------- */

/* The end of a job, good or bad: leave the interface ready for the next. */
static void
finish(tpm_core_t *t, udi_status_t st)
{
	t->result = st;
	if (!t->have_locality)
		t->state = S_ENDED;
	else if (t->crb)
		put(t, S_ENDED, C_REQ, 4, REQ_IDLE);
	else
		put(t, S_ENDED, t->r_sts, 1, STS_READY);
}

static void
broken(tpm_core_t *t, const char *what)
{
	udi_debug_printf("%s: protocol error: %s\n", t->name, what);
	finish(t, UDI_STAT_HW_PROBLEM);
}

static void
hangs(tpm_core_t *t, const char *what)
{
	udi_debug_printf("%s: %s\n", t->name, what);
	t->result = UDI_STAT_TIMEOUT;
	t->state = S_ENDED;
	flush(t, UDI_STAT_HW_PROBLEM);
}

static void
request_locality(tpm_core_t *t)
{
	t->asked = FALSE;
	if (t->crb)
		put(t, S_LOC_ASKED, C_LOC_CTRL, 4, LOC_REQUEST);
	else
		look(t, S_LOCALITY, t->r_access);
}

/* Read the command and start with it. */
static void
start_command(tpm_core_t *t)
{
	udi_gio_xfer_cb_t *cb = t->q[t->q_head];
	udi_gio_rw_params_t *params = cb->tr_params;

	t->q_head = (udi_ubit8_t)((t->q_head + 1) % TPM_GIO_QUEUE);
	t->q_n--;
	t->cur = cb;
	t->job = JOB_COMMAND;
	udi_buf_read(cb->data_buf, 0, TPM_GIO_HEADER, t->bytes);
	t->len = length_of(t->bytes);		/* gio_xfer_req has checked it */
	udi_buf_read(cb->data_buf, 0, t->len, t->bytes);
	t->at = 0;
	t->limit = params->offset_lo != 0 ? params->offset_lo : TPM_GIO_LIMIT_MS;
	t->giving_up = 0;
	t->cancel = t->expired = t->event = t->interrupted = t->relied = FALSE;
	request_locality(t);
}

/* Between jobs. TRUE: the state has changed. */
static udi_boolean_t
idle(tpm_core_t *t)
{
	udi_boolean_t more = t->job == JOB_NONE &&
			     (t->q_n > 0 || (t->stopping && t->running && t->use_intr));

	if (t->have_locality && !more) {
		/* Others may want it: firmware, or a trusted hypervisor. */
		t->have_locality = FALSE;
		if (t->crb)
			put(t, S_IDLE, C_LOC_CTRL, 4, LOC_RELINQUISH);
		else
			put(t, S_IDLE, t->r_access, 1, ACCESS_ACTIVE);
		return TRUE;
	}
	if (t->job == JOB_PROBE) {
		t->job = JOB_NONE;
		t->running = t->result == UDI_OK;
		tpm_core_probed(t, t->result);
		return FALSE;
	}
	if (t->stopping) {
		if (more) {
			t->job = JOB_STOP;	/* switch the interrupt off */
			request_locality(t);
			return TRUE;
		}
		t->job = JOB_NONE;
		t->running = t->stopping = FALSE;
		tpm_core_stopped(t);
		return FALSE;
	}
	if (t->q_n == 0)
		return FALSE;
	start_command(t);
	return TRUE;
}

/* The TPM works on the command. Wait, or stop it. */
static void
exec_wait(tpm_core_t *t)
{
	udi_ubit32_t ms = waited(t), pause;

	if (t->event) {
		t->event = FALSE;
		get(t, t->poll_reg);
		return;
	}
	if (t->giving_up == 0) {
		if (!t->cancel && ms < t->limit) {
			pause = t->intr_works ? POLL_INTR : t->interval;
			t->relied = t->intr_works;
			if (t->interval < POLL_MAX)
				t->interval *= 2;
			nap(t, pause < t->limit - ms ? pause : t->limit - ms);
			return;
		}
		t->expired = !t->cancel;
		t->relied = FALSE;
		if (t->tpm2) {
			t->giving_up = 1;
			if (t->crb) {
				put(t, S_CANCELLING, C_CANCEL, 4, 1);
				return;
			}
			t->uncancel = TRUE;
			put(t, S_CANCELLING, t->r_sts + STS_CONTROL, 1,
			    CONTROL_CANCEL);
			return;
		}
	} else if (patience(t, T_REPLY))
		return;
	else if (t->crb || t->giving_up == 2) {
		hangs(t, "the TPM hangs in a command");
		return;
	}
	/* It cannot cancel, or has not: abort. There will be no response. */
	t->giving_up = 2;
	put(t, S_CANCELLING, t->r_sts, 1, STS_READY);
}

/* The TPM has finished. TRUE: and the response matters. */
static udi_boolean_t
executed(tpm_core_t *t)
{
	/* When it only looks often it may be quicker than the interrupt. */
	if (t->relied && !t->interrupted) {
		udi_debug_printf("%s: finished without an interrupt\n", t->name);
		t->intr_works = FALSE;
	}
	t->n_commands++;
	t->at = 0;
	t->len = TPM_GIO_HEADER;
	if (!t->expired)
		return TRUE;
	finish(t, UDI_STAT_TIMEOUT);
	return FALSE;
}

/* The header has arrived. FALSE: it makes no sense. */
static udi_boolean_t
measure(tpm_core_t *t)
{
	udi_ubit32_t n = length_of(t->bytes);

	if (n < TPM_GIO_HEADER || n > t->max) {
		udi_debug_printf("%s: response of %u bytes\n", t->name, (unsigned)n);
		finish(t, UDI_STAT_HW_PROBLEM);
		return FALSE;
	}
	t->len = n;
	return TRUE;
}

/* ---- the FIFO interface ---------------------------------------------------------------- */

/*
 * The burst count is what the FIFO takes or gives without wait states. A TPM
 * may have a static one: that reads as zero until all of a burst has been
 * moved. So what was announced and not used is still good.
 */
static udi_ubit32_t
burst(tpm_core_t *t)
{
	udi_ubit32_t n = STS_BURST(t->val);

	if (n > t->room)
		t->room = n;
	return t->room;
}

/* The command has ended: take a cancel request back, or a TPM may cancel the
 * next one too. TRUE: that is on its way, and then the status is read again. */
static udi_boolean_t
uncancel(tpm_core_t *t)
{
	if (!t->uncancel)
		return FALSE;
	t->uncancel = FALSE;
	t->napping = TRUE;
	put(t, t->state, t->r_sts + STS_CONTROL, 1, 0);
	return TRUE;
}

static void
go(tpm_core_t *t)
{
	t->poll_reg = t->r_sts;
	restart_clock(t);
	put(t, S_GO, t->r_sts, 1, STS_GO);
}

/* Does the TPM have the same checksum of what was moved? It is CRC-16/KERMIT
 * with the high byte first. FALSE: no, and the job is over. */
static udi_boolean_t
intact(tpm_core_t *t)
{
	udi_ubit32_t crc = 0, i;
	int bit;

	for (i = 0; i < t->len; i++) {
		crc ^= t->bytes[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc & 1) != 0 ? crc >> 1 ^ 0x8408 : crc >> 1;
	}
	crc = (crc >> 8 | crc << 8) & 0xFFFF;
	if ((t->val & 0xFFFF) == crc)
		return TRUE;
	udi_debug_printf("%s: wrong checksum\n", t->name);
	finish(t, UDI_STAT_DATA_ERROR);
	return FALSE;
}

static void
fifo(tpm_core_t *t)
{
	udi_ubit32_t v = t->val, n;

	switch (t->state) {
	case S_LOCALITY:
		v &= 0xFF;
		if (v == 0xFF) {
			finish(t, UDI_STAT_NOT_RESPONDING);
			return;
		}
		if ((v & (ACCESS_VALID | ACCESS_ACTIVE)) == (ACCESS_VALID | ACCESS_ACTIVE)) {
			t->have_locality = TRUE;
			if (t->job == JOB_STOP) {
				t->result = UDI_OK;
				t->state = S_ENDED;
				t->busy = TRUE;
				tpm_set_intr(t, FALSE);
				return;
			}
			t->asked = FALSE;
			look(t, S_READY, t->r_sts);
			return;
		}
		if (!t->asked && (v & ACCESS_VALID)) {
			t->asked = TRUE;
			t->napping = TRUE;	/* then look again */
			put(t, S_LOCALITY, t->r_access, 1, ACCESS_REQUEST);
			return;
		}
		if (patience(t, T_LOCALITY))
			return;
		/* Giving it up also withdraws the request. */
		t->have_locality = t->asked;
		t->result = v & ACCESS_VALID ? UDI_STAT_BUSY : UDI_STAT_TIMEOUT;
		t->state = S_ENDED;
		if (t->job == JOB_STOP) {
			t->busy = TRUE;		/* try it nevertheless */
			tpm_set_intr(t, FALSE);
		}
		return;

	case S_READY:
		if (v == GONE) {
			finish(t, UDI_STAT_NOT_RESPONDING);
			return;
		}
		if (v & STS_READY) {
			if (uncancel(t))	/* of a TPM that did hang */
				return;
			if (t->job == JOB_PROBE)
				look(t, S_ID, t->r_id);
			else
				t->state = S_FILL;	/* v has the burst count */
			t->room = 0;
			return;
		}
		if (!t->asked) {
			t->asked = TRUE;
			t->napping = TRUE;
			put(t, S_READY, t->r_sts, 1, STS_READY);
			return;
		}
		if (!patience(t, T_REPLY))
			hangs(t, "the TPM does not get ready");
		return;

	/* All bytes but the last. Then the TPM must want one more. */
	case S_FILL:
		if (t->at > 0 && (v & STS_VALID) && !(v & STS_EXPECT)) {
			broken(t, "the TPM wants a shorter command");
			return;
		}
		n = burst(t);
		if (n == 0 || (t->at > 0 && !(v & STS_VALID))) {
			if (!patience(t, T_REPLY))
				finish(t, UDI_STAT_TIMEOUT);
			return;
		}
		if (t->at < t->len - 1 && n > t->len - 1 - t->at)
			n = t->len - 1 - t->at;
		else if (t->at == t->len - 1)
			n = 1;
		t->state = S_FILLED;
		t->busy = TRUE;
		t->at += n;
		t->room -= n;
		tpm_out(t, t->r_fifo, t->at - n, n);
		return;
	case S_FILLED:
		if (t->at < t->len) {
			look(t, S_FILL, t->r_sts);
			return;
		}
		look(t, S_LAST, t->r_sts);
		return;
	case S_LAST:
		if (!(v & STS_VALID)) {
			if (!patience(t, T_REPLY))
				finish(t, UDI_STAT_TIMEOUT);
			return;
		}
		if (v & STS_EXPECT) {
			broken(t, "the TPM wants a longer command");
			return;
		}
		if (t->r_sum != 0)
			look(t, S_SUM_OUT, t->r_sum);
		else
			go(t);
		return;
	case S_SUM_OUT:
		if (intact(t))
			go(t);
		return;

	case S_EXEC:
		if (v == GONE) {
			finish(t, UDI_STAT_NOT_RESPONDING);
			return;
		}
		if ((v & (STS_VALID | STS_DATA)) == (STS_VALID | STS_DATA)) {
			if (uncancel(t))
				return;
			if (executed(t))
				t->state = S_DRAIN;
			t->room = 0;
			return;
		}
		if (t->giving_up == 2 && (v & STS_READY)) {
			if (uncancel(t))
				return;
			finish(t, t->expired ? UDI_STAT_TIMEOUT : UDI_STAT_ABORTED);
			return;
		}
		exec_wait(t);
		return;

	case S_DRAIN:
		n = burst(t);
		if (!(v & STS_VALID) || ((v & STS_DATA) && n == 0 && t->at < t->len)) {
			if (!patience(t, T_REPLY))
				finish(t, UDI_STAT_TIMEOUT);
			return;
		}
		if (t->at == t->len) {
			if (v & STS_DATA)
				broken(t, "the response goes on after its end");
			else if (t->r_sum != 0)
				look(t, S_SUM_IN, t->r_sum);
			else
				finish(t, UDI_OK);
			return;
		}
		if (!(v & STS_DATA)) {
			broken(t, "the response ends early");
			return;
		}
		if (n > t->len - t->at)
			n = t->len - t->at;
		t->state = S_DRAINED;
		t->busy = TRUE;
		t->at += n;
		t->room -= n;
		tpm_in(t, t->r_fifo, t->at - n, n);
		return;
	case S_DRAINED:
		if (t->at == TPM_GIO_HEADER && t->len == TPM_GIO_HEADER && !measure(t))
			return;
		look(t, S_DRAIN, t->r_sts);
		return;
	case S_SUM_IN:
		if (intact(t))
			finish(t, UDI_OK);
		return;

	case S_ID:
		t->id = v;
		look(t, S_REV, t->r_rev);
		return;
	default:					/* S_REV */
		t->rev = v & 0xFF;
		if (t->id == 0 || t->id == GONE) {
			finish(t, UDI_STAT_CANNOT_BIND);
			return;
		}
		t->result = UDI_OK;
		t->state = S_ENDED;
		if (t->use_intr) {
			t->busy = TRUE;
			tpm_set_intr(t, TRUE);
		}
		return;
	}
}

/* ---- the CRB interface --------------------------------------------------------------------- */

/* The buffer has to be where the profile puts it, as nothing else is mapped. */
static const udi_ubit8_t limit_regs[4] = {
	C_CMD_SIZE, C_CMD_ADDR, C_RSP_SIZE, C_RSP_ADDR
};

static void
crb(tpm_core_t *t)
{
	udi_ubit32_t v = t->val;

	switch (t->state) {
	case S_LOC_ASKED:
		look(t, S_LOC_STATE, C_LOC_STATE);
		return;
	case S_LOC_STATE:
		if (v == GONE) {
			finish(t, UDI_STAT_NOT_RESPONDING);
			return;
		}
		if ((v & (LOC_VALID | LOC_ASSIGNED)) == (LOC_VALID | LOC_ASSIGNED) &&
		    LOC_ACTIVE(v) == 0) {
			t->have_locality = TRUE;
			look(t, S_FREE, C_START);
			return;
		}
		if (patience(t, T_LOCALITY))
			return;
		t->result = v & LOC_VALID ? UDI_STAT_BUSY : UDI_STAT_TIMEOUT;
		t->have_locality = TRUE;		/* withdraw the request */
		t->state = S_ENDED;
		return;
	case S_FREE:			/* no command left over from before */
		if (!(v & 1))
			look(t, S_REQ_FREE, C_REQ);
		else if (!patience(t, T_REPLY))
			hangs(t, "the TPM does not get ready");
		return;
	case S_REQ_FREE:		/* nor a request to become idle */
		if (v == 0)
			put(t, S_REQ_ASKED, C_REQ, 4, REQ_READY);
		else if (!patience(t, T_REPLY))
			hangs(t, "the TPM does not get ready");
		return;
	case S_REQ_ASKED:
		look(t, S_REQ_READY, C_REQ);
		return;
	case S_REQ_READY:
		if (!(v & REQ_READY))
			look(t, S_FATAL, C_STS);
		else if (!patience(t, T_REPLY))
			hangs(t, "the TPM does not get ready");
		return;
	case S_FATAL:
		if (v & CSTS_FATAL) {
			udi_debug_printf("%s: the TPM reports a fatal error\n", t->name);
			finish(t, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (t->job == JOB_PROBE) {
			t->at = 0;
			look(t, S_LIMITS, limit_regs[0]);
			return;
		}
		t->state = S_WRITTEN;
		t->busy = TRUE;
		tpm_out(t, C_BUFFER, 0, t->len);
		return;

	case S_WRITTEN:
		put(t, S_UNCANCELLED, C_CANCEL, 4, 0);
		return;
	case S_UNCANCELLED:
		t->poll_reg = C_START;
		restart_clock(t);
		put(t, S_GO, C_START, 4, 1);
		return;
	case S_EXEC:
		if (v == GONE)
			finish(t, UDI_STAT_NOT_RESPONDING);
		else if (v & 1)
			exec_wait(t);
		else if (t->giving_up != 0)
			put(t, S_UNCANCEL_END, C_CANCEL, 4, 0);
		else
			look(t, S_FINISHED, C_STS);
		return;
	case S_UNCANCEL_END:
		look(t, S_FINISHED, C_STS);
		return;
	case S_FINISHED:
		if (v & CSTS_FATAL) {
			udi_debug_printf("%s: the TPM reports a fatal error\n", t->name);
			finish(t, UDI_STAT_HW_PROBLEM);
			return;
		}
		if (!executed(t))
			return;
		t->state = S_HEADER;
		t->busy = TRUE;
		tpm_in(t, C_BUFFER, 0, TPM_GIO_HEADER);
		return;
	case S_HEADER:
		if (!measure(t))
			return;
		if (t->len == TPM_GIO_HEADER) {
			finish(t, UDI_OK);
			return;
		}
		t->state = S_RESPONSE;
		t->busy = TRUE;
		tpm_in(t, C_BUFFER + TPM_GIO_HEADER, TPM_GIO_HEADER,
		       t->len - TPM_GIO_HEADER);
		return;
	case S_RESPONSE:
		finish(t, UDI_OK);
		return;

	case S_LIMITS:
		if (t->at & 1 ? v % C_PAGE != C_BUFFER : v < 128) {
			udi_debug_printf("%s: CRB register %02x is %08x\n",
					 t->name, limit_regs[t->at], (unsigned)v);
			finish(t, UDI_STAT_CANNOT_BIND);
			return;
		}
		if (!(t->at & 1) && v < t->max)
			t->max = v;
		if (++t->at < 4) {
			look(t, S_LIMITS, limit_regs[t->at]);
			return;
		}
		if (t->max > C_PAGE - C_BUFFER)
			t->max = C_PAGE - C_BUFFER;
		look(t, S_VENDOR, C_VENDOR);
		return;
	case S_VENDOR:
		t->id = v;
		look(t, S_INTF, C_INTF_ID);
		return;
	default:					/* S_INTF */
		t->rev = v >> 24;
		finish(t, UDI_OK);
		return;
	}
}

/* ---- the engine ------------------------------------------------------------------------------- */

/* Nothing is outstanding: go on until something is, or until there is nothing
 * to do. */
static void
advance(tpm_core_t *t)
{
	while (!t->busy && !t->copying) {
		if (t->io_status != UDI_OK) {
			/* The access failed. So would those of finish(). */
			t->napping = FALSE;
			if (t->state != S_IDLE && t->state != S_ENDED) {
				t->result = t->io_status;
				t->state = S_ENDED;
			}
			t->io_status = UDI_OK;
		}
		if (t->napping) {
			t->napping = FALSE;
			get(t, t->poll_reg);
			continue;
		}
		switch (t->state) {
		case S_IDLE:
			if (!idle(t))
				return;
			break;
		case S_GO:
			t->state = S_EXEC;
			exec_wait(t);
			break;
		case S_CANCELLING:
			t->state = S_EXEC;
			restart_clock(t);
			nap(t, 1);
			break;
		case S_ENDED:
			if (t->job != JOB_COMMAND) {
				if (t->job == JOB_STOP)
					t->use_intr = FALSE;
				t->state = S_IDLE;
				break;
			}
			t->job = JOB_NONE;
			if (t->cur != NULL && t->result == UDI_OK) {
				t->copying = TRUE;
				t->state = S_COPY;
				/* copied() may have run when this returns */
				udi_buf_write(copied, UDI_GCB(t->cur), t->bytes, t->len,
					      t->cur->data_buf, 0,
					      t->cur->data_buf->buf_size, t->path);
				break;
			}
			answer(t, t->result);
			t->state = S_IDLE;
			break;
		default:
			if (t->crb)
				crb(t);
			else
				fifo(t);
			break;
		}
	}
}

/* Callbacks may come before the call that asked for them returns. The loop
 * here keeps them from nesting deeper with every register access. */
static void
step(tpm_core_t *t)
{
	if (t->stepping) {
		t->again = TRUE;
		return;
	}
	t->stepping = TRUE;
	do {
		t->again = FALSE;
		advance(t);
	} while (t->again);
	t->stepping = FALSE;
}

void
tpm_core_done(tpm_core_t *t, udi_status_t st)
{
	t->busy = FALSE;
	t->io_status = st;
	step(t);
}

static void
wake(tpm_core_t *t)
{
	if (t->busy && t->napping && tpm_wake(t)) {
		t->busy = FALSE;
		step(t);
	}
}

void
tpm_core_event(tpm_core_t *t)
{
	if (t->job != JOB_COMMAND || (t->state != S_GO && t->state != S_EXEC))
		return;			/* late: the timer was quicker */
	t->event = t->interrupted = t->intr_works = TRUE;
	wake(t);
}

/* Cancel the running command, if there is one. */
static void
cancel(tpm_core_t *t)
{
	if (t->job != JOB_COMMAND)
		return;
	t->cancel = TRUE;
	if (t->state == S_EXEC && t->giving_up == 0)
		wake(t);
}

void
tpm_core_probe(tpm_core_t *t)
{
	t->job = JOB_PROBE;
	request_locality(t);
	step(t);
}

void
tpm_core_stop(tpm_core_t *t)
{
	t->stopping = TRUE;
	cancel(t);
	step(t);
}

/* ---- udi_gio provider --------------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	tpm_core_t *t = tpm_core_of(((tpm_chan_t *)UDI_GCB(cb)->context)->rdata);

	if (!t->running || t->child_bound || t->stopping) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	t->child_bound = TRUE;
	udi_gio_bind_ack(cb, t->max, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	tpm_core_t *t = tpm_core_of(((tpm_chan_t *)UDI_GCB(cb)->context)->rdata);

	t->child_bound = FALSE;
	flush(t, UDI_STAT_TERMINATED);
	if (t->copying) {
		t->child_unbind = cb;		/* copied() ends both */
		return;
	}
	/* The TPM finishes or cancels the command, and nobody gets the result. */
	answer(t, UDI_STAT_TERMINATED);
	udi_gio_unbind_ack(cb);
	cancel(t);
}

static udi_status_t
check(tpm_core_t *t, udi_gio_xfer_cb_t *cb)
{
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit8_t header[TPM_GIO_HEADER];
	udi_ubit32_t n;

	if (cb->op == TPM_GIO_OP_CANCEL)
		return t->child_bound ? UDI_OK : UDI_STAT_TERMINATED;
	if (cb->op != TPM_GIO_OP_TRANSMIT)
		return UDI_STAT_NOT_SUPPORTED;
	if (params == NULL || params->offset_hi != 0 || cb->data_buf == NULL ||
	    cb->data_buf->buf_size < TPM_GIO_HEADER)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_buf_read(cb->data_buf, 0, TPM_GIO_HEADER, header);
	n = length_of(header);
	if (n < TPM_GIO_HEADER || n > cb->data_buf->buf_size || n > t->max)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (!t->child_bound)
		return UDI_STAT_TERMINATED;
	return t->q_n == TPM_GIO_QUEUE ? UDI_STAT_BUSY : UDI_OK;
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	tpm_core_t *t = tpm_core_of(((tpm_chan_t *)UDI_GCB(cb)->context)->rdata);
	udi_status_t st = check(t, cb);

	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	if (cb->op == TPM_GIO_OP_CANCEL) {
		udi_gio_xfer_ack(cb);
		cancel(t);
		return;
	}
	t->q[(t->q_head + t->q_n) % TPM_GIO_QUEUE] = cb;
	t->q_n++;
	step(t);
}

udi_gio_provider_ops_t tpm_core_gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

/* ---- enumeration ----------------------------------------------------------------------------------- */

static void
attribute(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = udi_strlen(value) + 1;
	a->attr_type = UDI_ATTR_STRING;
}

void
tpm_core_enumerate(tpm_core_t *t, udi_enumerate_cb_t *cb, udi_ubit8_t level,
		   udi_index_t ops_idx)
{
	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!t->running)
			break;
		attribute(&cb->attr_list[0], "gio_type", TPM_GIO_TYPE);
		attribute(&cb->attr_list[1], "tpm_family", t->tpm2 ? "2.0" : "1.2");
		attribute(&cb->attr_list[2], "address_locator", "0");
		cb->attr_valid_length = 3;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, ops_idx);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}
