/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_uas/uas.c -- UDI driver for USB Attached SCSI (T10 UAS, USB
 * interface 08/06/62): a udi_scsi host adapter (HD) with one child per
 * logical unit. The parent is udi_usbd through udi_usbdi. ISO C90, one region.
 *
 * Four bulk pipes carry information units (IUs) and data:
 *
 *   command    COMMAND and TASK MANAGEMENT IUs to the device
 *   status     SENSE (the end of a command), RESPONSE (the end of a task
 *              management function), READ READY and WRITE READY IUs
 *   data-in, data-out
 *
 * A 16-bit tag connects the IUs of a command. At high speed the device says
 * with a READY IU whose data comes next on a data pipe, so many commands are
 * open while each pipe has one transfer. A SuperSpeed device uses the tag as
 * a bulk stream ID instead. udi_usbdi has no streams, so the driver refuses
 * to bind there.
 *
 * Up to CMDS commands are with the device, LUN_CMDS of them for one unit. Others
 * wait in a queue. Each has a deadline. When it passes, or the client gives the
 * command up, the driver ends its data transfer and sends ABORT TASK, or LOGICAL
 * UNIT RESET if that fails. If the reset fails as well, the device is out of
 * service until it is unplugged: udi_usbdi cannot reset a port.
 *
 * Every event changes some state and calls kick(), which does whatever can be
 * done next. CDBs are not filtered: access policy is the client's.
 */

#define UDI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#define UDI_USBDI_VERSION	0x091
#include <udi.h>
#include <udi_scsi.h>
#include <udi_usbdi.h>

/* ---- indices (udiprops.txt) ------------------------------------------------ */

#define META_DI		1
#define META_SCSI	2

#define OPS_DI		1
#define OPS_SCSI	2

#define CB_DI_BIND	1
#define CB_DI_INTFC	2
#define CB_DI_XFER	3
#define CB_DI_PIPE	4
#define CB_TIMER	5

#define N_ATTR		10

/* ---- UAS --------------------------------------------------------------------- */

/* pipe usage descriptor: follows each endpoint descriptor */
#define DESC_PIPE_USAGE		0x24

/* IU IDs, byte 0. Bytes 2 and 3 are the tag. All fields are big-endian. */
#define IU_COMMAND		0x01
#define IU_SENSE		0x03
#define IU_RESPONSE		0x04
#define IU_TASK_MGMT		0x05
#define IU_READ_READY		0x06
#define IU_WRITE_READY		0x07

#define IU_HEADER_LEN		4

/* COMMAND: task attribute in byte 4, bits 0 to 2 */
#define CMD_LUN			8
#define CMD_CDB			16
#define CMD_LEN			32
#define TASK_SIMPLE		0
#define TASK_HEAD_OF_QUEUE	1
#define TASK_ORDERED		2

/* SENSE */
#define SENSE_STATUS		6
#define SENSE_LENGTH		14
#define SENSE_DATA		16

/* RESPONSE */
#define RESP_CODE		7
#define RESP_LEN		8
#define RC_COMPLETE		0x00
#define RC_SUCCEEDED		0x08

/* TASK MANAGEMENT */
#define TM_FUNCTION		4
#define TM_TASK_TAG		6
#define TM_LUN			8
#define TM_LEN			16
#define TM_ABORT_TASK		0x01
#define TM_LUN_RESET		0x08

/* ---- limits ---------------------------------------------------------------------- */

#define CMDS		16	/* with the device; tags 1 to CMDS */
#define LUN_CMDS	12	/* of these for one unit: others need some too */
#define TM_TAG		0x100	/* and the next three: task management */
#define QUEUE		32	/* commands that wait */
#define LUNS		16
#define CTL_QUEUE	4
#define INQ_LEN		36
#define SENSE_MAX	64
#define SENSE_DEFAULT	18
#define STATUS_LEN	512	/* a packet: a status IU cannot overrun it */
#define DESC_MAX	512

#define TICK		100	/* ms */
#define DEF_TIMEOUT	30000	/* ms, if the client gives none */
#define OWN_TIMEOUT	10000	/* ms, commands of the driver itself */
#define IU_TIMEOUT	5000	/* ms, for the command pipe to take an IU */
#define TM_TIMEOUT	3000	/* ms, for the answer to a task management IU */
#define PIPE_ERRORS	4	/* in a row, then the device is out of service */

/* ---- state -------------------------------------------------------------------------- */

struct rdata;

/* a client's channel: starts like udi_child_chan_context_t */
typedef struct {
	struct rdata	*rd;
	udi_ubit32_t	child_ID;	/* index in lun[] */
} chan_t;

enum { P_COMMAND, P_STATUS, P_IN, P_OUT, PIPES };

/* pipe requests to be sent */
#define WANT_ABORT	1
#define WANT_CLEAR	2

typedef struct {
	udi_usbdi_xfer_cb_t *cb;
	udi_ubit8_t	ep;
	udi_ubit8_t	want;
	udi_boolean_t	busy;		/* a transfer is out, or being set up */
	udi_ubit8_t	slot;		/* whose, CMDS for task management. The
					 * command pipe's cb has length 0 while
					 * the IU has no buffer yet */
	udi_ubit8_t	errors;		/* in a row */
} pipe_t;

enum { C_FREE, C_ACTIVE, C_ANSWERING };

/* what happens to a command that must end. HELD: from the next tick on */
enum { K_NONE, K_HELD, K_WANTED };

typedef struct {
	udi_scsi_io_cb_t *io;		/* NULL: the driver's own */
	udi_buf_t	*buf;		/* data, unless the pipe has it */
	udi_ubit32_t	len, actual;
	udi_ubit32_t	left;		/* ms */
	udi_ubit32_t	seq;		/* of the command, then of its READY */
	udi_status_t	why;		/* the answer if it is made to end */
	udi_ubit8_t	state, kill, lun;
	udi_ubit8_t	dir;		/* P_IN, P_OUT or PIPES */
	udi_boolean_t	sending, sent;	/* the COMMAND IU */
	udi_boolean_t	ready;		/* the device waits for the data */
	udi_boolean_t	started;	/* it has had a transfer */
	udi_boolean_t	data_on;	/* which is running */
	udi_boolean_t	cut;		/* and was aborted or failed */
	udi_boolean_t	over;		/* the device has dropped it */
	udi_boolean_t	finished;	/* the SENSE IU has come */
	udi_ubit8_t	scsi_status, sense_len;
	udi_ubit8_t	sense[SENSE_MAX];
} cmd_t;

/* a LOGICAL UNIT RESET; RECOVER: it must succeed */
enum { R_NONE, R_ASKED, R_RECOVER };

typedef struct {
	udi_ubit8_t	addr[8];
	udi_ubit8_t	inq[INQ_LEN];
	udi_boolean_t	present, bound;
	udi_ubit8_t	reset;
	udi_ubit16_t	max_sense;
	udi_scsi_bind_cb_t *unbind;	/* waits for the commands */
} lun_t;

enum { TM_IDLE, TM_SEND, TM_SENDING, TM_WAIT };

enum { A_ALLOC, A_BIND, A_OPEN, A_LUNS, A_INQUIRY, A_DONE, A_FAILED };

enum { T_RUN, T_DRAIN, T_CLOSE, T_PIPES, T_UNBIND, T_DONE };

typedef struct {
	udi_scsi_io_cb_t *cb;
	udi_boolean_t	aborted;
} wait_t;

typedef struct rdata {
	udi_init_context_t init_context;
	udi_channel_event_cb_t *bound_cb;	/* completed after the INQUIRYs */
	udi_channel_t	di;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_pipe_cb_t *pipe_cb;
	udi_cb_t	*timer_cb;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_enumerate_cb_t *enum_new;	/* parked: units do not come later */

	udi_ubit8_t	running, again;	/* kick() */
	udi_ubit8_t	attach, teardown;
	udi_boolean_t	di_bound, opened;
	udi_boolean_t	gone;		/* unplugged */
	udi_boolean_t	dead;		/* out of service */
	udi_boolean_t	pipe_busy;	/* pipe_cb is out */
	udi_boolean_t	status_wait;	/* until the next tick */
	udi_boolean_t	timer_on;
	udi_ubit32_t	max_xfer;
	udi_ubit32_t	seq;

	pipe_t		pipe[PIPES];
	cmd_t		cmd[CMDS];
	wait_t		q[QUEUE];
	udi_ubit8_t	q_n;
	lun_t		lun[LUNS];
	udi_ubit8_t	n_luns, next_lun;
	udi_ubit8_t	own_cdb[16];

	/* the task management function under way */
	udi_ubit8_t	tm, tm_func, tm_slot, tm_lun;
	udi_ubit16_t	tm_tag;
	udi_ubit32_t	tm_left;

	/* control requests; the first is under way if ctl_on */
	udi_scsi_ctl_cb_t *ctl_q[CTL_QUEUE];
	udi_ubit8_t	ctl_n;
	udi_boolean_t	ctl_on;
	udi_ubit32_t	ctl_luns;	/* bit mask: held */
	udi_ubit32_t	ctl_resets;	/* still to be reset */
	udi_status_t	ctl_status;

	int		enum_pos;
	udi_ubit32_t	n_cmd, n_abort, n_reset;
	udi_ubit8_t	most;		/* commands at a time */
} rdata_t;

/* An environment need not allocate more than this at once. */
typedef char rdata_fits[sizeof (rdata_t) <= UDI_MIN_ALLOC_LIMIT ? 1 : -1];

static void kick(rdata_t *rd);

/* ---- helpers ------------------------------------------------------------------------- */

static udi_ubit32_t
be16(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] << 8 | p[1];
}

static udi_ubit32_t
be32(const udi_ubit8_t *p)
{
	return be16(p) << 16 | be16(p + 2);
}

static void
put16(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v >> 8);
	p[1] = (udi_ubit8_t)v;
}

/* the number in a single-level LUN, for people */
static int
lun_number(const lun_t *l)
{
	return (int)(be16(l->addr) & 0x3FFF);
}

static void
buf_drop(udi_buf_t **buf)
{
	if (*buf != NULL)
		udi_buf_free(*buf);
	*buf = NULL;
}

/* The device does not work. Its transfers are aborted, its commands fail. */
static void
out_of_service(rdata_t *rd, const char *why)
{
	int i;

	if (rd->dead || rd->gone)
		return;
	udi_debug_printf("udi_uas: out of service: %s\n", why);
	rd->dead = TRUE;
	for (i = 0; i < PIPES; i++)
		rd->pipe[i].want |= WANT_ABORT;
}

/* A transfer failed. The endpoint may be halted, so the pipe has to be cleared
 * before it is used again, unless the transfer never began. */
static void
pipe_error(rdata_t *rd, pipe_t *p, const char *name, udi_ubit8_t result)
{
	udi_debug_printf("udi_uas: %s pipe: usb result %d\n", name, (int)result);
	if (result != UDI_USB_NO_RESOURCES)
		p->want |= WANT_CLEAR;
	if (++p->errors >= PIPE_ERRORS)
		out_of_service(rd, "too many errors on a pipe");
}

/* Slots that a unit uses. */
static unsigned int
lun_cmds(const rdata_t *rd, unsigned int lun)
{
	unsigned int n = 0;
	const cmd_t *s;

	for (s = rd->cmd; s < rd->cmd + CMDS; s++)
		n += s->state != C_FREE && s->lun == lun;
	return n;
}

/* No new commands to this unit for now? */
static udi_boolean_t
lun_held(const rdata_t *rd, unsigned int lun)
{
	return rd->lun[lun].reset != R_NONE ||
	       (rd->ctl_on && (rd->ctl_luns >> lun & 1));
}

/* Remove entry i from the queue. */
static udi_scsi_io_cb_t *
dequeue(rdata_t *rd, unsigned int i)
{
	udi_scsi_io_cb_t *io = rd->q[i].cb;

	for (rd->q_n--; i < rd->q_n; i++)
		rd->q[i] = rd->q[i + 1];
	return io;
}

static udi_ubit8_t
lun_of(udi_scsi_io_cb_t *io)
{
	return (udi_ubit8_t)((chan_t *)UDI_GCB(io)->context)->child_ID;
}

/* End the commands of the units in the mask: at once those that wait, with
 * ABORT TASK those that the device has. */
static void
end_commands(rdata_t *rd, udi_ubit32_t luns, udi_status_t why)
{
	unsigned int i = 0;
	cmd_t *s;

	while (i < rd->q_n)
		if (luns >> lun_of(rd->q[i].cb) & 1)
			udi_scsi_io_nak(dequeue(rd, i), why, 0, UDI_OK, NULL);
		else
			i++;
	for (s = rd->cmd; s < rd->cmd + CMDS; s++)
		if (s->state == C_ACTIVE && (luns >> s->lun & 1)) {
			if (s->why == UDI_OK)
				s->why = why;
			s->kill = K_WANTED;
		}
}

/* ---- the answer to a command ------------------------------------------------------------ */

static void own_done(rdata_t *rd, cmd_t *s, udi_status_t st);

static cmd_t *
answering(rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < CMDS - 1; i++)
		if (rd->cmd[i].state == C_ANSWERING && rd->cmd[i].io != NULL &&
		    UDI_GCB(rd->cmd[i].io) == gcb)
			break;
	return &rd->cmd[i];
}

static void
cmd_free(cmd_t *s)
{
	s->state = C_FREE;
	s->io = NULL;
}

static void
sense_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rd;
	cmd_t *s = answering(rd, gcb);
	udi_scsi_io_cb_t *io = s->io;
	udi_ubit8_t status = s->scsi_status;

	cmd_free(s);
	udi_scsi_io_nak(io, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, status, UDI_OK, buf);
	kick(rd);
}

static void
data_trimmed(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rd;
	cmd_t *s = answering(rd, gcb);
	udi_scsi_io_cb_t *io = s->io;

	cmd_free(s);
	io->data_buf = buf;
	udi_scsi_io_ack(io);
	kick(rd);
}

/* The device is done with s: answer the client. A status other than UDI_OK is
 * the reason that it did not run to its end. */
static void
answer(rdata_t *rd, cmd_t *s, udi_status_t st)
{
	udi_scsi_io_cb_t *io = s->io;
	udi_ubit32_t n = s->sense_len, max;

	s->state = C_ANSWERING;
	s->ready = FALSE;
	if (st == UDI_OK && s->scsi_status == 0 && s->dir == P_OUT &&
	    s->actual < s->len)
		st = UDI_STAT_DATA_UNDERRUN;	/* it did not take all */
	if (io == NULL) {
		own_done(rd, s, st);
		return;
	}
	io->data_buf = s->buf;
	s->buf = NULL;
	if (st == UDI_OK && s->scsi_status != 0) {
		max = rd->lun[s->lun].max_sense;
		if (max == 0)
			max = SENSE_DEFAULT;
		if (n > max)
			n = max;
		if (n != 0) {
			/* may call back before it returns */
			udi_buf_write(sense_copied, UDI_GCB(io), s->sense, n, NULL,
				      0, 0, rd->path);
			return;
		}
		st = UDI_SCSI_STAT_NONZERO_STATUS_BYTE;
	}
	if (st != UDI_OK) {
		n = st == UDI_SCSI_STAT_NONZERO_STATUS_BYTE ? s->scsi_status : 0;
		cmd_free(s);
		udi_scsi_io_nak(io, st, (udi_ubit8_t)n, UDI_OK, NULL);
	} else if (s->dir == P_IN && s->actual < s->len && io->data_buf != NULL) {
		/* the size of the buffer says how much came */
		udi_buf_write(data_trimmed, UDI_GCB(io), NULL, 0, io->data_buf,
			      s->actual, io->data_buf->buf_size - s->actual,
			      UDI_NULL_BUF_PATH);
		return;
	} else {
		cmd_free(s);
		udi_scsi_io_ack(io);
	}
	kick(rd);
}

/* Is a task management function about to change what the device has of s? */
static udi_boolean_t
tm_covers(const rdata_t *rd, const cmd_t *s)
{
	if (rd->tm == TM_IDLE)
		return FALSE;
	return rd->tm_func == TM_ABORT_TASK ? &rd->cmd[rd->tm_slot] == s :
	       rd->tm_lun == s->lun;
}

static void
cmd_step(rdata_t *rd, cmd_t *s)
{
	udi_boolean_t end = s->kill == K_WANTED || s->over || rd->dead ||
			    rd->lun[s->lun].reset != R_NONE;

	if (s->data_on) {
		/* It has to stop before the device hears that the command is
		 * to end. After an error status no more data comes. */
		if (!s->cut && (end || (s->finished && s->scsi_status != 0))) {
			s->cut = TRUE;
			rd->pipe[s->dir].want |= WANT_ABORT;
		}
		return;
	}
	if (s->sending)
		return;
	if (rd->gone)
		answer(rd, s, UDI_SCSI_STAT_NOT_PRESENT);
	else if (rd->dead)
		answer(rd, s, s->why != UDI_OK ? s->why : UDI_STAT_HW_PROBLEM);
	else if (tm_covers(rd, s))
		return;
	else if (!s->sent) {
		if (s->kill == K_WANTED)
			answer(rd, s, s->why);
	} else if (s->finished)
		/* A command that ends before its abort is as good as any, unless
		 * its data was cut off. */
		answer(rd, s, s->scsi_status != 0 || !s->cut ? UDI_OK :
		       s->why != UDI_OK ? s->why : UDI_SCSI_STAT_HD_ABORTED);
	else if (s->over)
		answer(rd, s, s->why != UDI_OK ? s->why : UDI_STAT_HW_PROBLEM);
}

/* ---- the command pipe ---------------------------------------------------------------------- */

static void
xfer(rdata_t *rd, int pipe, udi_buf_t *buf, udi_ubit32_t len, udi_ubit32_t timeout)
{
	pipe_t *p = &rd->pipe[pipe];
	udi_usbdi_xfer_cb_t *x = p->cb;

	p->busy = TRUE;
	x->ep_addr = p->ep;
	x->flags = p->ep & 0x80 ? UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK : 0;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	x->data_buf = buf;
	x->length = len;
	x->actual = 0;
	x->timeout_ms = timeout;
	x->pkt_buf = NULL;
	x->n_pkts = 0;
	udi_usbdi_xfer_req(x);
}

static void
iu_ready(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	pipe_t *p = &rd->pipe[P_COMMAND];

	if (rd->teardown != T_RUN) {
		udi_buf_free(buf);
		p->busy = FALSE;
		kick(rd);
		return;
	}
	xfer(rd, P_COMMAND, buf, (udi_ubit32_t)buf->buf_size, IU_TIMEOUT);
	kick(rd);
}

static udi_ubit8_t
task_attribute(const cmd_t *s)
{
	switch (s->io != NULL ? s->io->attribute : UDI_SCSI_SIMPLE_TASK) {
	case UDI_SCSI_ORDERED_TASK:
		return TASK_ORDERED;
	case UDI_SCSI_HEAD_OF_Q_TASK:
		return TASK_HEAD_OF_QUEUE;
	default:
		return TASK_SIMPLE;
	}
}

/* The next IU, if the pipe is free: task management before commands. */
static void
send_step(rdata_t *rd)
{
	pipe_t *p = &rd->pipe[P_COMMAND];
	udi_ubit8_t iu[CMD_LEN];
	udi_size_t len;
	cmd_t *s, *next = NULL;

	if (p->busy || p->want != 0 || rd->dead || rd->gone || !rd->opened)
		return;
	udi_memset(iu, 0, sizeof iu);
	if (rd->tm == TM_SEND) {
		rd->tm = TM_SENDING;
		rd->tm_tag = (udi_ubit16_t)(TM_TAG + ((rd->tm_tag + 1) & 3));
		p->slot = CMDS;
		iu[0] = IU_TASK_MGMT;
		put16(iu + 2, rd->tm_tag);
		iu[TM_FUNCTION] = rd->tm_func;
		if (rd->tm_func == TM_ABORT_TASK)
			put16(iu + TM_TASK_TAG, (udi_ubit32_t)rd->tm_slot + 1);
		udi_memcpy(iu + TM_LUN, rd->lun[rd->tm_lun].addr, 8);
		len = TM_LEN;
	} else {
		for (s = rd->cmd; s < rd->cmd + CMDS; s++)
			if (s->state == C_ACTIVE && !s->sent && !s->sending &&
			    s->kill == K_NONE && !rd->lun[s->lun].reset &&
			    (next == NULL || s->seq < next->seq))
				next = s;
		if (next == NULL)
			return;
		next->sending = TRUE;
		p->slot = (udi_ubit8_t)(next - rd->cmd);
		iu[0] = IU_COMMAND;
		put16(iu + 2, (udi_ubit32_t)p->slot + 1);
		iu[4] = task_attribute(next);
		udi_memcpy(iu + CMD_LUN, rd->lun[next->lun].addr, 8);
		if (next->io != NULL)
			udi_memcpy(iu + CMD_CDB, next->io->cdb_ptr, next->io->cdb_len);
		else
			udi_memcpy(iu + CMD_CDB, rd->own_cdb, sizeof rd->own_cdb);
		len = CMD_LEN;
		rd->n_cmd++;
	}
	p->busy = TRUE;
	udi_buf_write(iu_ready, UDI_GCB(p->cb), iu, len, NULL, 0, 0, rd->path);
}

static void tm_result(rdata_t *rd, udi_boolean_t ok);

static void
command_ack(rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	pipe_t *p = &rd->pipe[P_COMMAND];
	udi_boolean_t ok = x->result == UDI_USB_OK;
	cmd_t *s = &rd->cmd[p->slot % CMDS];

	buf_drop(&x->data_buf);
	if (ok)
		p->errors = 0;
	else if (x->result != UDI_USB_NO_DEVICE && x->result != UDI_USB_ABORTED)
		pipe_error(rd, p, "command", x->result);
	if (p->slot == CMDS) {
		/* the answer may have been faster */
		if (rd->tm == TM_SENDING && ok) {
			rd->tm = TM_WAIT;
			rd->tm_left = TM_TIMEOUT + TICK;
		} else if (rd->tm == TM_SENDING)
			tm_result(rd, FALSE);
		return;
	}
	if (s->state != C_ACTIVE || !s->sending)
		return;
	s->sending = FALSE;
	/* After an error the device may have the command all the same. Its tag
	 * must not be used again before ABORT TASK. */
	s->sent = TRUE;
	if (!ok) {
		if (s->why == UDI_OK)
			s->why = UDI_SCSI_STAT_LINK_FAILURE;
		s->kill = K_WANTED;
	}
}

/* ---- the data pipes --------------------------------------------------------------------------- */

/* Start the transfer that the device has asked for first. */
static void
data_step(rdata_t *rd, udi_ubit8_t dir)
{
	pipe_t *p = &rd->pipe[dir];
	cmd_t *s, *next = NULL;
	udi_buf_t *buf;

	if (p->busy || p->want != 0 || rd->dead || rd->gone)
		return;
	for (s = rd->cmd; s < rd->cmd + CMDS; s++)
		if (s->state == C_ACTIVE && s->ready && s->dir == dir &&
		    s->kill != K_WANTED && !s->over && !s->finished &&
		    rd->lun[s->lun].reset == R_NONE &&
		    (next == NULL || s->seq < next->seq))
			next = s;
	if (next == NULL)
		return;
	next->ready = FALSE;
	next->data_on = TRUE;
	p->slot = (udi_ubit8_t)(next - rd->cmd);
	buf = next->buf;
	next->buf = NULL;
	xfer(rd, dir, buf, next->len, 0);	/* the command has a deadline */
}

static void
data_ack(rdata_t *rd, pipe_t *p, udi_usbdi_xfer_cb_t *x)
{
	cmd_t *s = &rd->cmd[p->slot];

	s->data_on = FALSE;
	s->buf = x->data_buf;
	x->data_buf = NULL;
	s->actual = x->actual < s->len ? x->actual : s->len;
	switch (x->result) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
		p->errors = 0;
		return;
	case UDI_USB_NO_DEVICE:
	case UDI_USB_ABORTED:
		s->cut = TRUE;
		return;
	case UDI_USB_STALL:
		/* The device has no more. The SENSE IU says whether that is an
		 * error. */
		p->want |= WANT_CLEAR;
		return;
	default:
		s->cut = TRUE;
		pipe_error(rd, p, "data", x->result);
		if (s->why == UDI_OK)
			s->why = x->result == UDI_USB_BABBLE ?
				 UDI_STAT_DATA_OVERRUN : UDI_SCSI_STAT_LINK_FAILURE;
		s->kill = K_WANTED;
	}
}

/* ---- the status pipe ---------------------------------------------------------------------------- */

/* The device wants to move data for s. */
static void
device_ready(rdata_t *rd, cmd_t *s, udi_ubit8_t dir)
{
	if (s->started || s->ready)
		return;
	if (s->dir == dir) {
		s->ready = s->started = TRUE;
		s->seq = rd->seq++;
		return;
	}
	/* The client gave no buffer, or for the other direction. */
	udi_debug_printf("udi_uas: LUN %d: unexpected data phase\n",
			 lun_number(&rd->lun[s->lun]));
	if (s->why == UDI_OK)
		s->why = s->dir == PIPES ? UDI_STAT_DATA_OVERRUN :
			 UDI_SCSI_STAT_DEVICE_PHASE_ERROR;
	s->kill = K_WANTED;
}

static void
status_iu(rdata_t *rd, const udi_ubit8_t *iu, udi_ubit32_t len)
{
	udi_ubit32_t tag, n;
	cmd_t *s = NULL;

	if (len < IU_HEADER_LEN) {
		udi_debug_printf("udi_uas: status of %u bytes ignored\n",
				 (unsigned)len);
		return;
	}
	tag = be16(iu + 2);
	if (tag >= 1 && tag <= CMDS && rd->cmd[tag - 1].state == C_ACTIVE &&
	    (rd->cmd[tag - 1].sent || rd->cmd[tag - 1].sending))
		s = &rd->cmd[tag - 1];
	if (iu[0] == IU_RESPONSE && len >= RESP_LEN && tag == rd->tm_tag &&
	    (rd->tm == TM_WAIT || rd->tm == TM_SENDING)) {
		if (iu[RESP_CODE] != RC_COMPLETE && iu[RESP_CODE] != RC_SUCCEEDED)
			udi_debug_printf("udi_uas: task management %02x: response "
					 "%02x\n", (unsigned)rd->tm_func,
					 (unsigned)iu[RESP_CODE]);
		tm_result(rd, iu[RESP_CODE] == RC_COMPLETE ||
			      iu[RESP_CODE] == RC_SUCCEEDED);
		return;
	}
	if (s == NULL || s->finished) {
		udi_debug_printf("udi_uas: IU %02x for unknown tag %u ignored\n",
				 (unsigned)iu[0], (unsigned)tag);
		return;
	}
	switch (iu[0]) {
	case IU_READ_READY:
		device_ready(rd, s, P_IN);
		return;
	case IU_WRITE_READY:
		device_ready(rd, s, P_OUT);
		return;
	case IU_SENSE:
		if (len < SENSE_DATA)
			break;
		n = be16(iu + SENSE_LENGTH);
		if (n > len - SENSE_DATA)
			n = len - SENSE_DATA;
		if (n > SENSE_MAX)
			n = SENSE_MAX;
		s->finished = TRUE;
		s->scsi_status = iu[SENSE_STATUS];
		s->sense_len = (udi_ubit8_t)n;
		udi_memcpy(s->sense, iu + SENSE_DATA, n);
		return;
	case IU_RESPONSE:
		if (len < RESP_LEN)
			break;
		udi_debug_printf("udi_uas: command refused, response %02x\n",
				 (unsigned)iu[RESP_CODE]);
		s->over = TRUE;
		return;
	default:
		break;
	}
	udi_debug_printf("udi_uas: IU %02x of %u bytes ignored\n", (unsigned)iu[0],
			 (unsigned)len);
}

static void
status_ack(rdata_t *rd, pipe_t *p, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t iu[SENSE_DATA + SENSE_MAX];
	udi_ubit32_t len = x->actual;

	switch (x->result) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
		p->errors = 0;
		if (x->data_buf == NULL)
			len = 0;
		else if (len > x->data_buf->buf_size)
			len = (udi_ubit32_t)x->data_buf->buf_size;
		if (len > sizeof iu)
			len = sizeof iu;
		if (len != 0)
			udi_buf_read(x->data_buf, 0, len, iu);
		buf_drop(&x->data_buf);
		status_iu(rd, iu, len);
		return;
	case UDI_USB_NO_DEVICE:
	case UDI_USB_ABORTED:
		break;
	default:
		pipe_error(rd, p, "status", x->result);
		rd->status_wait = TRUE;		/* not at once */
	}
	buf_drop(&x->data_buf);
}

/* A transfer is always waiting for the next status IU. */
static void
status_step(rdata_t *rd)
{
	pipe_t *p = &rd->pipe[P_STATUS];

	if (!p->busy && p->want == 0 && rd->opened && !rd->dead && !rd->gone &&
	    !rd->status_wait)
		xfer(rd, P_STATUS, NULL, STATUS_LEN, 0);
}

/* ---- task management ------------------------------------------------------------------------------ */

static void
tm_start(rdata_t *rd, udi_ubit8_t func, udi_ubit8_t lun, udi_ubit8_t slot)
{
	rd->tm = TM_SEND;
	rd->tm_func = func;
	rd->tm_lun = lun;
	rd->tm_slot = slot;
	if (func == TM_ABORT_TASK)
		rd->n_abort++;
	else
		rd->n_reset++;
}

static void
tm_result(rdata_t *rd, udi_boolean_t ok)
{
	lun_t *l = &rd->lun[rd->tm_lun];
	cmd_t *s = &rd->cmd[rd->tm_slot];

	rd->tm = TM_IDLE;
	if (rd->tm_func == TM_ABORT_TASK) {
		if (ok)
			s->over = TRUE;
		else if (!s->finished)
			l->reset = R_RECOVER;
		return;
	}
	if (ok) {
		for (s = rd->cmd; s < rd->cmd + CMDS; s++)
			if (s->state == C_ACTIVE && s->sent && s->lun == rd->tm_lun) {
				if (s->why == UDI_OK)
					s->why = UDI_SCSI_STAT_HD_ABORTED;
				s->over = TRUE;
			}
	} else if (l->reset == R_RECOVER)
		out_of_service(rd, "a logical unit reset failed");
	else
		rd->ctl_status = UDI_SCSI_CTL_STAT_FAILED;
	l->reset = R_NONE;
}

/* May its data transfer still reach the device? An aborted one has been answered,
 * but the controller is only done with it when the pipe request is. */
static udi_boolean_t
data_moving(const rdata_t *rd, const cmd_t *s)
{
	return s->data_on || (s->cut && (rd->pipe[s->dir].want & WANT_ABORT));
}

/* Is anything on its way for a command of this unit? */
static udi_boolean_t
lun_moving(const rdata_t *rd, unsigned int lun)
{
	const cmd_t *s;

	for (s = rd->cmd; s < rd->cmd + CMDS; s++)
		if (s->state == C_ACTIVE && s->lun == lun &&
		    (s->sending || data_moving(rd, s)))
			return TRUE;
	return FALSE;
}

static void
tm_step(rdata_t *rd)
{
	cmd_t *s, *next = NULL;
	udi_ubit8_t i;

	if (rd->gone || rd->dead) {
		for (i = 0; i < rd->n_luns; i++)
			rd->lun[i].reset = R_NONE;
		rd->tm = TM_IDLE;
		return;
	}
	if (rd->tm != TM_IDLE)
		return;
	for (i = 0; i < rd->n_luns; i++)
		if (rd->lun[i].reset != R_NONE && !lun_moving(rd, i)) {
			tm_start(rd, TM_LUN_RESET, i, 0);
			return;
		}
	/* the oldest first: QEMU waits for the I/O of a command it aborts */
	for (s = rd->cmd; s < rd->cmd + CMDS; s++)
		if (s->state == C_ACTIVE && s->kill == K_WANTED && s->sent &&
		    !data_moving(rd, s) && !s->finished && !s->over &&
		    rd->lun[s->lun].reset == R_NONE &&
		    (next == NULL || s->seq < next->seq))
			next = s;
	if (next != NULL)
		tm_start(rd, TM_ABORT_TASK, next->lun, (udi_ubit8_t)(next - rd->cmd));
}

/* ---- control requests -------------------------------------------------------------------------------- */

/* First the unit's commands are aborted one by one, so that a device without
 * LOGICAL UNIT RESET can still refuse it without harm. */
static void
ctl_step(rdata_t *rd)
{
	udi_scsi_ctl_cb_t *cb;
	udi_ubit8_t i;

	while (rd->ctl_n != 0) {
		cb = rd->ctl_q[0];
		if (!rd->ctl_on) {
			rd->ctl_on = TRUE;
			rd->ctl_status = UDI_OK;
			rd->ctl_luns = (udi_ubit32_t)1 <<
				((chan_t *)UDI_GCB(cb)->context)->child_ID;
			rd->ctl_resets = 0;
			switch (cb->ctrl_func) {
			case UDI_SCSI_CTL_ABORT_TASK_SET:
			case UDI_SCSI_CTL_CLEAR_TASK_SET:	/* no other initiator */
				end_commands(rd, rd->ctl_luns, UDI_STAT_ABORTED);
				break;
			case UDI_SCSI_CTL_TGT_RESET:
			case UDI_SCSI_CTL_BUS_RESET:
				for (i = 0; i < rd->n_luns; i++)
					if (rd->lun[i].present)
						rd->ctl_luns |= (udi_ubit32_t)1 << i;
				/* FALLTHROUGH */
			default:	/* LUN_RESET */
				rd->ctl_resets = rd->ctl_luns;
				end_commands(rd, rd->ctl_luns, cb->ctrl_func ==
					     UDI_SCSI_CTL_BUS_RESET ?
					     UDI_SCSI_STAT_ABORTED_REQ_BUS_RESET :
					     UDI_SCSI_STAT_ABORTED_REQ_TGT_RESET);
			}
			rd->again = TRUE;	/* some may be over already */
			return;
		}
		for (i = 0; i < rd->n_luns; i++)
			if ((rd->ctl_luns >> i & 1) &&
			    (rd->lun[i].reset != R_NONE || lun_cmds(rd, i) != 0))
				return;
		if (rd->ctl_resets != 0 && !rd->gone && !rd->dead) {
			for (i = 0; !(rd->ctl_resets >> i & 1); i++)
				;
			rd->ctl_resets &= ~((udi_ubit32_t)1 << i);
			rd->lun[i].reset = R_ASKED;
			rd->again = TRUE;
			return;
		}
		if (rd->gone)
			rd->ctl_status = UDI_SCSI_STAT_NOT_PRESENT;
		else if (rd->dead)
			rd->ctl_status = UDI_SCSI_CTL_STAT_FAILED;
		rd->ctl_on = FALSE;
		for (i = 1; i < rd->ctl_n; i++)
			rd->ctl_q[i - 1] = rd->ctl_q[i];
		rd->ctl_n--;
		rd->again = TRUE;
		udi_scsi_ctl_ack(cb, rd->ctl_status);
	}
}

/* ---- the engine ------------------------------------------------------------------------------------------ */

static cmd_t *
cmd_new(rdata_t *rd, udi_ubit8_t lun, udi_ubit8_t dir, udi_ubit32_t len, udi_ubit32_t ms)
{
	udi_ubit8_t i, n = 0;
	cmd_t *s = NULL;

	for (i = 0; i < CMDS; i++)
		if (rd->cmd[i].state != C_FREE)
			n++;
		else if (s == NULL)
			s = &rd->cmd[i];
	if (s == NULL)
		return NULL;
	if (n >= rd->most)
		rd->most = (udi_ubit8_t)(n + 1);
	udi_memset(s, 0, sizeof *s);
	s->state = C_ACTIVE;
	s->lun = lun;
	s->dir = dir;
	s->len = len;
	if (ms == 0)
		ms = DEF_TIMEOUT;
	s->left = ms < 0xFFFFFFFFUL - TICK ? ms + TICK : ms;
	s->seq = rd->seq++;
	return s;
}

/* Give free slots to the commands that wait. */
static void
queue_step(rdata_t *rd)
{
	udi_scsi_io_cb_t *io;
	udi_boolean_t aborted;
	unsigned int i = 0;
	udi_ubit32_t len;
	udi_ubit8_t dir;
	cmd_t *s;

	while (i < rd->q_n) {
		io = rd->q[i].cb;
		if (lun_cmds(rd, lun_of(io)) >= LUN_CMDS ||
		    (lun_held(rd, lun_of(io)) && !rd->gone && !rd->dead)) {
			i++;
			continue;
		}
		len = 0;
		dir = PIPES;
		if (io->data_buf != NULL && io->data_buf->buf_size != 0 &&
		    (io->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT))) {
			len = (udi_ubit32_t)io->data_buf->buf_size;
			dir = io->flags & UDI_SCSI_DATA_IN ? P_IN : P_OUT;
		}
		s = cmd_new(rd, lun_of(io), dir, len, io->timeout);
		if (s == NULL)
			return;
		aborted = rd->q[i].aborted;
		(void)dequeue(rd, i);
		s->io = io;
		s->buf = io->data_buf;
		io->data_buf = NULL;
		if (aborted) {
			s->why = UDI_STAT_ABORTED;
			s->kill = K_HELD;
		}
		rd->again = TRUE;
	}
}

static void
pipe_step(rdata_t *rd)
{
	udi_usbdi_pipe_cb_t *cb = rd->pipe_cb;
	pipe_t *p;

	if (rd->pipe_busy || !rd->opened)
		return;
	for (p = rd->pipe; p < rd->pipe + PIPES; p++) {
		if (!p->busy)
			p->want &= ~WANT_ABORT;		/* it is over already */
		if (p->want == 0 || (p == &rd->pipe[P_COMMAND] && p->busy &&
				     !p->cb->length))
			continue;
		cb->op = p->want & WANT_ABORT ? UDI_USBDI_PIPE_ABORT :
			 UDI_USBDI_PIPE_CLEAR_HALT;
		cb->ep_addr = p->ep;
		cb->result = UDI_USB_OK;
		rd->pipe_busy = TRUE;
		udi_usbdi_pipe_req(cb);
		return;
	}
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	unsigned int i = 0;
	cmd_t *s;

	rd->timer_on = FALSE;
	rd->status_wait = FALSE;
	while (i < rd->q_n)
		if (rd->q[i].aborted)
			udi_scsi_io_nak(dequeue(rd, i), UDI_STAT_ABORTED, 0, UDI_OK,
					NULL);
		else
			i++;
	for (s = rd->cmd; s < rd->cmd + CMDS; s++) {
		if (s->state != C_ACTIVE)
			continue;
		if (s->kill == K_HELD)
			s->kill = K_WANTED;
		if (s->left > TICK)
			s->left -= TICK;
		else if (s->kill == K_NONE) {
			udi_debug_printf("udi_uas: LUN %d: command timed out\n",
					 lun_number(&rd->lun[s->lun]));
			if (s->why == UDI_OK)
				s->why = UDI_STAT_TIMEOUT;
			s->kill = K_WANTED;
		}
	}
	if (rd->tm == TM_WAIT) {
		if (rd->tm_left > TICK)
			rd->tm_left -= TICK;
		else {
			udi_debug_printf("udi_uas: no answer to task management "
					 "%02x\n", (unsigned)rd->tm_func);
			tm_result(rd, FALSE);
		}
	}
	kick(rd);
}

static void
timer_step(rdata_t *rd)
{
	udi_time_t t;
	cmd_t *s;

	if (rd->timer_on)
		return;
	for (s = rd->cmd; s < rd->cmd + CMDS && s->state != C_ACTIVE; s++)
		;
	if (s == rd->cmd + CMDS && rd->tm != TM_WAIT && !rd->status_wait &&
	    rd->q_n == 0)
		return;
	t.seconds = 0;
	t.nanoseconds = TICK * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->timer_cb, t);
}

/* Clients that want to unbind have to wait for their commands. */
static void
unbind_step(rdata_t *rd)
{
	udi_scsi_bind_cb_t *u;
	udi_ubit8_t i, k;

	for (i = 0; i < rd->n_luns; i++) {
		if (rd->lun[i].unbind == NULL || lun_cmds(rd, i) != 0)
			continue;
		for (k = 0; k < rd->ctl_n; k++)
			if (((chan_t *)UDI_GCB(rd->ctl_q[k])->context)->child_ID == i)
				break;
		if (k < rd->ctl_n)
			continue;
		u = rd->lun[i].unbind;
		rd->lun[i].unbind = NULL;
		udi_scsi_unbind_ack(u);
	}
}

static void teardown_step(rdata_t *rd);

static void
kick(rdata_t *rd)
{
	int i;

	/* A step may get here again, directly or by a callback that does not
	 * wait. */
	rd->again = TRUE;
	if (rd->running)
		return;
	rd->running = TRUE;
	while (rd->again) {
		rd->again = FALSE;
		if (rd->teardown != T_RUN) {
			teardown_step(rd);
			continue;
		}
		for (i = 0; i < CMDS; i++)
			if (rd->cmd[i].state == C_ACTIVE)
				cmd_step(rd, &rd->cmd[i]);
		if (rd->teardown != T_RUN)
			continue;
		ctl_step(rd);
		tm_step(rd);
		queue_step(rd);
		send_step(rd);
		data_step(rd, P_IN);
		data_step(rd, P_OUT);
		status_step(rd);
		pipe_step(rd);
		unbind_step(rd);
		timer_step(rd);
	}
	rd->running = FALSE;
}

/* ---- attach: the interface, REPORT LUNS, an INQUIRY for each unit -------------------------------------------- */

static void
attach_fail(rdata_t *rd, const char *why)
{
	udi_debug_printf("udi_uas: not bound: %s\n", why);
	rd->attach = A_FAILED;
	if (rd->teardown == T_RUN)
		rd->teardown = T_DRAIN;		/* it completes bound_cb */
	kick(rd);
}

static void
own_command(rdata_t *rd, udi_ubit8_t opcode, udi_ubit8_t lun, udi_ubit32_t len)
{
	udi_memset(rd->own_cdb, 0, sizeof rd->own_cdb);
	rd->own_cdb[0] = opcode;
	/* the allocation length of REPORT LUNS is in bytes 6 to 9 */
	rd->own_cdb[opcode == 0x12 ? 4 : 9] = (udi_ubit8_t)len;
	/* nothing else is running: there is a slot */
	(void)cmd_new(rd, lun, P_IN, len, OWN_TIMEOUT);
	rd->again = TRUE;
}

/* The INQUIRY for the next unit, or the end of the attach. */
static void
next_inquiry(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	int i, n = 0;

	if (rd->next_lun < rd->n_luns) {
		own_command(rd, 0x12, rd->next_lun, INQ_LEN);
		return;
	}
	for (i = 0; i < rd->n_luns; i++)
		n += rd->lun[i].present;
	udi_debug_printf("udi_uas: %d logical unit%s\n", n, n == 1 ? "" : "s");
	rd->attach = A_DONE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_luns(rdata_t *rd, const udi_ubit8_t *d, udi_ubit32_t len)
{
	udi_ubit32_t n = len >= 8 ? be32(d) : 0, i;

	if (n > len - 8)
		n = len - 8;
	for (i = 0; len >= 8 && i + 8 <= n && rd->n_luns < LUNS; i += 8)
		udi_memcpy(rd->lun[rd->n_luns++].addr, d + 8 + i, 8);
	if (len >= 8 && be32(d) > LUNS * 8UL)
		udi_debug_printf("udi_uas: only the first %d of %u logical units\n",
				 LUNS, (unsigned)(be32(d) / 8));
	if (rd->n_luns == 0)
		rd->n_luns = 1;		/* LUN 0: the address is all zeros */
}

/* A command of the driver itself is over. */
static void
own_done(rdata_t *rd, cmd_t *s, udi_status_t st)
{
	lun_t *l = &rd->lun[rd->next_lun];
	udi_ubit8_t d[8 + LUNS * 8];
	udi_ubit32_t n = s->actual;
	udi_buf_t *buf = s->buf;

	if (buf == NULL || st != UDI_OK || s->scsi_status != 0)
		n = 0;
	else if (n > buf->buf_size)
		n = (udi_ubit32_t)buf->buf_size;
	if (n > sizeof d)
		n = sizeof d;
	if (n != 0)
		udi_buf_read(buf, 0, n, d);
	buf_drop(&s->buf);
	cmd_free(s);
	if (rd->teardown != T_RUN)
		return;
	if (rd->gone || rd->dead) {
		attach_fail(rd, rd->gone ? "unplugged" : "the device does not answer");
		return;
	}
	if (rd->attach == A_LUNS) {
		rd->n_luns = 0;		/* the entry that REPORT LUNS used */
		got_luns(rd, d, n);
		rd->attach = A_INQUIRY;
	} else {
		/* qualifier 0: a device is connected */
		if (n >= 5 && (d[0] & 0xE0) == 0 && (d[0] & 0x1F) != 0x1F) {
			udi_memcpy(l->inq, d, n < INQ_LEN ? n : INQ_LEN);
			l->present = TRUE;
			udi_debug_printf("udi_uas: LUN %d: device type %d\n",
					 lun_number(l), (int)(d[0] & 0x1F));
		} else
			udi_debug_printf("udi_uas: LUN %d: no device\n",
					 lun_number(l));
		rd->next_lun++;
	}
	next_inquiry(rd);
}

/* Find the four pipes in alternate setting 0 of our interface. Each endpoint
 * is followed by a pipe usage descriptor. */
static udi_boolean_t
parse_desc(rdata_t *rd, udi_buf_t *buf, udi_ubit8_t intfc, udi_ubit8_t alt)
{
	static const udi_ubit8_t in[PIPES] = { 0, 0x80, 0x80, 0 };
	udi_ubit8_t d[DESC_MAX];
	udi_size_t len = buf != NULL ? buf->buf_size : 0, o;
	udi_boolean_t ours = FALSE;
	udi_ubit8_t ep = 0;
	int id, k;

	if (len > sizeof d)
		len = sizeof d;
	if (len < 18)
		return FALSE;
	udi_buf_read(buf, 0, len, d);
	for (o = 18; o + 2 <= len && d[o] >= 2 && o + d[o] <= len; o += d[o]) {
		if (d[o + 1] == 4 && d[o] >= 9) {
			ours = d[o + 2] == intfc && d[o + 3] == alt;
			ep = 0;
		} else if (d[o + 1] == 5 && d[o] >= 7) {
			ep = 0;
			if (ours && (d[o + 3] & 3) == UDI_USB_EP_BULK &&
			    (d[o + 2] & 0x0F) != 0)
				ep = d[o + 2];
		} else if (d[o + 1] == DESC_PIPE_USAGE && d[o] >= 3 && ep != 0) {
			id = d[o + 2] - 1;
			if (id >= 0 && id < PIPES && in[id] == (ep & 0x80))
				rd->pipe[id].ep = ep;
			ep = 0;
		}
	}
	/* di_xfer_ack() finds the pipe by its address, so they must differ */
	for (id = 0; id < PIPES; id++) {
		if (rd->pipe[id].ep == 0)
			return FALSE;
		for (k = 0; k < id; k++)
			if (rd->pipe[k].ep == rd->pipe[id].ep)
				return FALSE;
	}
	return TRUE;
}

static void got_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->attach = A_BIND;
	rd->bind_cb->meta_version = UDI_USBDI_VERSION;
	udi_usbdi_bind_req(rd->bind_cb);
}

static void
alloc_step(rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < PIPES; i++)
		if (rd->pipe[i].cb == NULL) {
			udi_cb_alloc(got_cb, gcb, CB_DI_XFER, rd->di);
			return;
		}
	if (rd->intfc_cb == NULL)
		udi_cb_alloc(got_cb, gcb, CB_DI_INTFC, rd->di);
	else if (rd->pipe_cb == NULL)
		udi_cb_alloc(got_cb, gcb, CB_DI_PIPE, rd->di);
	else if (rd->timer_cb == NULL)
		udi_cb_alloc(got_cb, gcb, CB_TIMER, UDI_NULL_CHANNEL);
	else
		udi_buf_path_alloc(got_path, gcb);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	int i;

	new_cb->context = rd;
	for (i = 0; i < PIPES && rd->pipe[i].cb != NULL; i++)
		;
	if (i < PIPES) {
		rd->pipe[i].cb = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		rd->pipe[i].cb->data_buf = NULL;
		rd->pipe[i].cb->length = 0;
	} else if (rd->intfc_cb == NULL)
		rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
	else if (rd->pipe_cb == NULL)
		rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
	else
		rd->timer_cb = new_cb;
	alloc_step(rd, gcb);
}

/* ---- udi_usbdi client ops --------------------------------------------------------------------------------------- */

static void
di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->di = UDI_GCB(cb)->channel;
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_usbdi_bind_cb_t);
	alloc_step(rd, UDI_GCB(cb));
}

static void
di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_boolean_t ok = st == UDI_OK;

	rd->bind_cb = cb;
	rd->di_bound = ok;
	ok = ok && parse_desc(rd, cb->desc_buf, cb->intfc_num, cb->alt_setting);
	buf_drop(&cb->desc_buf);
	if (st != UDI_OK) {
		attach_fail(rd, "the USB bus refuses");
		return;
	}
	if (cb->speed >= UDI_USB_SPEED_SUPER) {
		attach_fail(rd, "SuperSpeed needs bulk streams, which udi_usbdi lacks");
		return;
	}
	if (!ok) {
		attach_fail(rd, "no four pipes with pipe usage descriptors");
		return;
	}
	rd->max_xfer = cb->max_xfer;
	udi_debug_printf("udi_uas: address %d, pipes %02x %02x %02x %02x\n",
			 (int)cb->address, (unsigned)rd->pipe[P_COMMAND].ep,
			 (unsigned)rd->pipe[P_STATUS].ep, (unsigned)rd->pipe[P_IN].ep,
			 (unsigned)rd->pipe[P_OUT].ep);
	rd->attach = A_OPEN;
	rd->intfc_cb->op = UDI_USBDI_INTFC_OPEN;
	rd->intfc_cb->alt_setting = cb->alt_setting;
	rd->intfc_cb->flags = 0;
	rd->intfc_cb->result = UDI_USB_OK;
	udi_usbdi_intfc_req(rd->intfc_cb);
}

static void
di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->bind_cb = cb;
	rd->di_bound = FALSE;
	rd->teardown = T_DONE;
	kick(rd);
}

static void
di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->intfc_cb = cb;
	if (rd->teardown == T_CLOSE) {
		rd->opened = FALSE;
		rd->teardown = T_PIPES;
		kick(rd);
		return;
	}
	if (st != UDI_OK) {
		attach_fail(rd, "the pipes do not open");
		return;
	}
	rd->opened = TRUE;
	rd->attach = A_LUNS;
	rd->n_luns = 1;			/* LUN 0 for REPORT LUNS */
	own_command(rd, 0xA0, 0, 8 + LUNS * 8);
	kick(rd);
}

static void
di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	pipe_t *p = rd->pipe;

	(void)st;			/* cb->result has the detail */
	while (p < rd->pipe + PIPES - 1 && p->ep != cb->ep_addr)
		p++;
	p->cb = cb;
	p->busy = FALSE;
	if (cb->result == UDI_USB_NO_DEVICE)
		rd->gone = TRUE;
	switch (p - rd->pipe) {
	case P_COMMAND:
		command_ack(rd, cb);
		break;
	case P_STATUS:
		status_ack(rd, p, cb);
		break;
	default:
		data_ack(rd, p, cb);
	}
	cb->length = 0;
	kick(rd);
}

static void
di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	pipe_t *p = rd->pipe;

	while (p < rd->pipe + PIPES - 1 && p->ep != cb->ep_addr)
		p++;
	rd->pipe_cb = cb;
	rd->pipe_busy = FALSE;
	p->want &= cb->op == UDI_USBDI_PIPE_ABORT ? ~WANT_ABORT : ~WANT_CLEAR;
	if (cb->result == UDI_USB_NO_DEVICE)
		rd->gone = TRUE;
	else if (st != UDI_OK && cb->op == UDI_USBDI_PIPE_CLEAR_HALT &&
		 ++p->errors >= PIPE_ERRORS)
		/* once may not matter: QEMU's device refuses the request, but
		 * has no halted endpoints either */
		out_of_service(rd, "a pipe cannot be cleared");
	kick(rd);
}

static void
di_event_ind(udi_usbdi_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED) {
		udi_debug_printf("udi_uas: unplugged\n");
		rd->gone = TRUE;
	}
	udi_usbdi_event_res(cb);
	kick(rd);
}

/* ---- udi_scsi host adapter ops ------------------------------------------------------------------------------------ */

/* Commands that their client gives up end with the next tick. The environment
 * has to take this event back before it sees them again. */
static void
scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;
	unsigned int i;
	cmd_t *s;

	if (cb->event == UDI_CHANNEL_OP_ABORTED) {
		for (i = 0; i < rd->q_n; i++)
			if (UDI_GCB(rd->q[i].cb) == cb->params.orig_cb)
				rd->q[i].aborted = TRUE;
		for (s = rd->cmd; s < rd->cmd + CMDS; s++)
			if (s->state == C_ACTIVE && s->io != NULL &&
			    UDI_GCB(s->io) == cb->params.orig_cb &&
			    s->kill == K_NONE) {
				s->kill = K_HELD;
				if (s->why == UDI_OK)
					s->why = UDI_STAT_ABORTED;
			}
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags, udi_ubit16_t queue_depth,
	      udi_ubit16_t max_sense_len, udi_ubit16_t aen_buf_size)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rd;

	(void)bind_flags;		/* a unit has one client anyway */
	(void)queue_depth;
	(void)aen_buf_size;
	if (ch->child_ID >= rd->n_luns || !rd->lun[ch->child_ID].present ||
	    rd->lun[ch->child_ID].bound || rd->gone || rd->dead ||
	    rd->teardown != T_RUN) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->lun[ch->child_ID].bound = TRUE;
	rd->lun[ch->child_ID].max_sense = max_sense_len;
	cb->events = 0;			/* none is ever sent */
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

static void
scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rd;

	if (ch->child_ID >= rd->n_luns || !rd->lun[ch->child_ID].bound) {
		udi_scsi_unbind_ack(cb);
		return;
	}
	rd->lun[ch->child_ID].bound = FALSE;
	rd->lun[ch->child_ID].unbind = cb;
	end_commands(rd, (udi_ubit32_t)1 << ch->child_ID, UDI_STAT_TERMINATED);
	kick(rd);
}

static void
scsi_io_req(udi_scsi_io_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rd;
	udi_ubit16_t dir = cb->flags & (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT);
	udi_status_t st = UDI_OK;

	if (rd->gone)
		st = UDI_SCSI_STAT_NOT_PRESENT;
	else if (rd->dead)
		st = UDI_STAT_HW_PROBLEM;
	else if (ch->child_ID >= rd->n_luns || !rd->lun[ch->child_ID].bound)
		st = UDI_STAT_TERMINATED;
	else if (cb->cdb_len == 0 || cb->cdb_len > 16 ||
		 dir == (UDI_SCSI_DATA_IN | UDI_SCSI_DATA_OUT))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (dir != 0 && cb->data_buf != NULL &&
		 cb->data_buf->buf_size > rd->max_xfer)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (rd->q_n == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_scsi_io_nak(cb, st, 0, UDI_OK, NULL);
		return;
	}
	rd->q[rd->q_n].cb = cb;
	rd->q[rd->q_n++].aborted = FALSE;
	kick(rd);
}

static void
scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	chan_t *ch = UDI_GCB(cb)->context;
	rdata_t *rd = ch->rd;
	udi_status_t st = UDI_OK;

	switch (cb->ctrl_func) {
	case UDI_SCSI_CTL_ABORT_TASK_SET:
	case UDI_SCSI_CTL_CLEAR_TASK_SET:
	case UDI_SCSI_CTL_LUN_RESET:
	case UDI_SCSI_CTL_TGT_RESET:
	case UDI_SCSI_CTL_BUS_RESET:
		break;
	default:			/* CLEAR_ACA, SET_QUEUE_DEPTH */
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (rd->gone || ch->child_ID >= rd->n_luns || !rd->lun[ch->child_ID].bound)
		st = UDI_SCSI_STAT_NOT_PRESENT;
	else if (rd->ctl_n == CTL_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_scsi_ctl_ack(cb, st);
		return;
	}
	rd->ctl_q[rd->ctl_n++] = cb;
	kick(rd);
}

static void
scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- teardown: a failed attach, or UDI_DMGMT_UNBIND after our clients --------------------------------------------------- */

static void
free_cb(udi_cb_t *cb)
{
	if (cb != NULL)
		udi_cb_free(cb);
}

static void
teardown_step(rdata_t *rd)
{
	udi_channel_event_cb_t *bound = rd->bound_cb;
	udi_mgmt_cb_t *mgmt = rd->unbind_mgmt;
	int i;

	switch (rd->teardown) {
	case T_DRAIN:
		if (rd->timer_on)
			udi_timer_cancel(rd->timer_cb);
		rd->timer_on = FALSE;
		/* usbd takes no interface request during a pipe request, and
		 * iu_ready() may still be to come */
		if (rd->pipe_busy || (rd->pipe[P_COMMAND].busy &&
				      rd->pipe[P_COMMAND].cb->length == 0))
			return;
		if (rd->opened) {
			/* this ends all transfers */
			rd->teardown = T_CLOSE;
			rd->intfc_cb->op = UDI_USBDI_INTFC_CLOSE;
			rd->intfc_cb->flags = 0;
			rd->intfc_cb->result = UDI_USB_OK;
			udi_usbdi_intfc_req(rd->intfc_cb);
			return;
		}
		rd->teardown = T_PIPES;
		/* FALLTHROUGH */
	case T_PIPES:
		for (i = 0; i < PIPES; i++)
			if (rd->pipe[i].busy)
				return;
		if (rd->di_bound) {
			rd->teardown = T_UNBIND;
			udi_usbdi_unbind_req(rd->bind_cb);
			return;
		}
		rd->teardown = T_DONE;
		/* FALLTHROUGH */
	case T_DONE:
		for (i = 0; i < CMDS; i++) {	/* only the driver's own */
			buf_drop(&rd->cmd[i].buf);
			rd->cmd[i].state = C_FREE;
		}
		for (i = 0; i < PIPES; i++) {
			if (rd->pipe[i].cb != NULL) {
				buf_drop(&rd->pipe[i].cb->data_buf);
				udi_cb_free(UDI_GCB(rd->pipe[i].cb));
			}
			rd->pipe[i].cb = NULL;
		}
		if (rd->intfc_cb != NULL)
			free_cb(UDI_GCB(rd->intfc_cb));
		if (rd->pipe_cb != NULL)
			free_cb(UDI_GCB(rd->pipe_cb));
		free_cb(rd->timer_cb);
		rd->intfc_cb = NULL;
		rd->pipe_cb = NULL;
		rd->timer_cb = NULL;
		if (rd->have_path)
			udi_buf_path_free(rd->path);
		rd->have_path = FALSE;
		rd->bound_cb = NULL;
		rd->unbind_mgmt = NULL;
		if (bound != NULL)
			udi_channel_event_complete(bound, UDI_STAT_CANNOT_BIND);
		if (mgmt == NULL)
			return;
		if (rd->bind_cb != NULL)
			udi_cb_free(UDI_GCB(rd->bind_cb));
		rd->bind_cb = NULL;
		udi_debug_printf("udi_uas: unbound: %u commands, %u at a time, "
				 "%u aborts, %u resets\n", (unsigned)rd->n_cmd,
				 (unsigned)rd->most, (unsigned)rd->n_abort,
				 (unsigned)rd->n_reset);
		udi_devmgmt_ack(mgmt, 0, UDI_OK);
		return;
	default:
		return;
	}
}

/* ---- management -------------------------------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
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

/* n characters of INQUIRY data without trailing blanks */
static void
attr_text(udi_instance_attr_list_t *a, const char *name, const udi_ubit8_t *p,
	  udi_ubit8_t n)
{
	while (n > 0 && (p[n - 1] == ' ' || p[n - 1] == 0))
		n--;
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, p, n);
	a->attr_value[n] = 0;
	a->attr_length = (udi_ubit8_t)(n + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
describe(rdata_t *rd, int i, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	const lun_t *l = &rd->lun[i];

	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", 0);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memcpy(a->attr_value, l->addr, 8);
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", l->inq[0] & 0x1F);
	attr32(a++, "scsi_dev_pqual", l->inq[0] >> 5);
	attr_text(a++, "scsi_vendor_id", l->inq + 8, 8);
	attr_text(a++, "scsi_product_id", l->inq + 16, 16);
	attr_text(a++, "scsi_product_rev", l->inq + 32, 4);
	attr_text(a++, "identifier", l->inq + 8, 28);	/* all three */
	udi_strcpy(a->attr_name, "address_locator");
	udi_snprintf((char *)a->attr_value, 8, "%d", lun_number(l));
	a->attr_length = (udi_ubit8_t)(udi_strlen((char *)a->attr_value) + 1);
	a->attr_type = UDI_ATTR_STRING;
	a++;
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = (udi_ubit32_t)i;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		while (rd->enum_pos < rd->n_luns && !rd->lun[rd->enum_pos].present)
			rd->enum_pos++;
		if (rd->enum_pos >= rd->n_luns || rd->gone || rd->dead) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		describe(rd, rd->enum_pos++, cb);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_SCSI);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL || rd->teardown != T_RUN)
			break;
		rd->enum_new = cb;
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		break;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->enum_new = NULL;
	if (e != NULL)
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	rd->unbind_mgmt = cb;
	if (rd->teardown == T_RUN)
		rd->teardown = T_DRAIN;
	kick(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind,
	enumerate_req,
	devmgmt_req,
	final_cleanup_req
};

static udi_usbdi_client_ops_t di_ops = {
	di_channel_event_ind,
	di_bind_ack,
	di_unbind_ack,
	di_intfc_ack,
	di_xfer_ack,
	di_pipe_ack,
	di_event_ind
};

static udi_scsi_hd_ops_t scsi_ops = {
	scsi_channel_event_ind,
	scsi_bind_req,
	scsi_unbind_req,
	scsi_io_req,
	scsi_ctl_req,
	scsi_event_res
};

static const udi_ubit8_t no_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops,
	no_flags,
	0,			/* mgmt scratch */
	N_ATTR,			/* enumeration attr list length */
	sizeof (rdata_t),
	0,
	0
};

static udi_ops_init_t ops_init_list[] = {
	{ OPS_DI, META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&di_ops, no_flags },
	{ OPS_SCSI, META_SCSI, UDI_SCSI_HD_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&scsi_ops, no_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t cb_init_list[] = {
	{ CB_DI_BIND, META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ CB_DI_INTFC, META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ CB_DI_XFER, META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ CB_DI_PIPE, META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t gcb_init_list[] = {
	{ CB_TIMER, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init,
	NULL,
	ops_init_list,
	cb_init_list,
	gcb_init_list,
	NULL
};
