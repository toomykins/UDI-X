/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ssif/ssif.c -- UDI driver for the SMBus system interface (SSIF)
 * of an IPMI management controller (BMC), IPMI 2.0 chapter 12. It is a client
 * of udi_i2cbus and a udi_gio provider like udi_ipmi (udi_ipmi/ipmi_gio.h).
 * See PROVENANCE.md. One region, strict C90.
 *
 * A request goes out in SMBus Block Writes of up to 32 bytes. The driver then
 * tries Block Reads until the BMC has the response. A longer response comes
 * in several blocks:
 *
 *   00 01, 30 bytes		first
 *   n, 31 bytes		middle, n counts from 0
 *   FF, 1 to 31 bytes		last
 *
 * A single block begins with the response's NetFn, which is never 0.
 *
 * The BMC keeps the response until the next request, so reads can be repeated.
 * A request is only sent again if the BMC did not acknowledge it. Nothing in a
 * response says which request it belongs to, but for the NetFn and command.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "../common/i2c/i2c_client.h"
#include "../common/gio/gio_children.h"
#include "../udi_ipmi/ipmi_gio.h"

#define OPS_GIO		2
#define CB_GIO_EVENT	3
#define CB_GCB		4

/* SMBus commands */
#define WRITE_SINGLE	0x02
#define READ_FIRST	0x03
#define WRITE_FIRST	0x06
#define WRITE_MIDDLE	0x07
#define WRITE_LAST	0x08
#define READ_NEXT	0x09
#define LAST_BLOCK	0xFF		/* instead of the number */

#define BLOCK		I2C_GIO_BLOCK_MAX

/* App requests, NetFn 06h */
#define NETFN_APP	(0x06 << 2)
#define GET_DEVICE_ID	0x01
#define GET_FLAGS	0x31
#define GET_IF_CAPS	0x57

#define READ_MS		10		/* between looks for a response */
#define WRITE_MS	60		/* before a refused request goes again */
#define WRITES		5		/* attempts */
#define READS		3		/* attempts at a damaged response */
#define DRAIN_MS	1000		/* for a response that is overdue */
#define IDLE_MS		1000		/* between looks at the message flags */
#define PROBE_MS	500		/* between attempts at bind */
#define PROBES		10

typedef struct rdata rdata_t;
typedef void then_t(rdata_t *rd, udi_status_t st);

/* DRAIN: read a response that nobody waits for any more. PROBE: a pause between
 * two attempts at bind. */
enum { IDLE, DRAIN, WRITE, READ, PROBE };

struct rdata {
	i2c_client_t	c;		/* first: i2c_client.h */
	gio_children_t	g;
	gio_child_t	child;

	/* the message on the way: a client's or one of the driver's own */
	udi_ubit8_t	phase;
	then_t		*then;
	udi_timestamp_t	started;
	udi_ubit32_t	limit_ms;
	udi_ubit8_t	req[IPMI_MAX_REQUEST];
	udi_ubit32_t	req_len, req_pos;
	udi_ubit8_t	rsp[IPMI_MAX_RESPONSE];
	udi_ubit32_t	rsp_len;
	udi_ubit8_t	command;	/* of the block being moved */
	udi_ubit8_t	block;		/* the number that comes next */
	udi_ubit8_t	tries;
	udi_boolean_t	paused;		/* not a transfer, but a wait */
	udi_boolean_t	reported;
	udi_ubit8_t	bytes[2 + BLOCK];
	udi_ubit8_t	last[BLOCK];	/* the last response in one block */
	udi_ubit32_t	last_len;	/* 0: it had more */
	udi_boolean_t	again;		/* reading it for the second time */

	/* a request that was given up after the BMC had it */
	udi_boolean_t	owed;
	udi_ubit8_t	owed_netfn, owed_command;

	udi_ubit32_t	max_request;
	udi_ubit8_t	probes;
	udi_boolean_t	waiting;	/* g.req, for the driver's own message */
	udi_boolean_t	hurry;		/* give up: the client or the bus goes */
	udi_mgmt_cb_t	*unbind;

	/* attention */
	udi_cb_t	*timer_gcb;
	udi_boolean_t	timer_on;
	udi_gio_event_cb_t *event_cb;	/* NULL: the client has it */
	udi_boolean_t	have_event_cb;
	udi_boolean_t	flagged;	/* flags were set when last seen */
	udi_boolean_t	attention;	/* to be indicated */
	udi_gio_bind_cb_t *child_unbind; /* waits for event_cb */
};

static void idle(rdata_t *rd);

/* ---- one message --------------------------------------------------------------- */

static udi_boolean_t
expired(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t = udi_time_since(rd->started);

	return t.seconds > ms / 1000 ||
	       (t.seconds == ms / 1000 && t.nanoseconds / 1000000UL >= ms % 1000);
}

static void
pause(rdata_t *rd, udi_ubit32_t ms)
{
	rd->paused = TRUE;
	rd->again = FALSE;
	i2c_client_wait(&rd->c, ms);
}

static void
finish(rdata_t *rd, udi_status_t st)
{
	/* A response may still come if the BMC can have all of the request. */
	if (st != UDI_OK &&
	    (rd->phase == READ ||
	     (rd->phase == WRITE && st != UDI_STAT_NOT_RESPONDING &&
	      rd->req_len - rd->req_pos <= BLOCK))) {
		rd->owed = TRUE;
		rd->owed_netfn = rd->req[0] | 4;
		rd->owed_command = rd->req[1];
	}
	rd->phase = IDLE;
	rd->hurry = FALSE;
	(*rd->then)(rd, st);
}

static void
write_block(rdata_t *rd)
{
	udi_ubit32_t n = rd->req_len - rd->req_pos;

	if (rd->req_pos == 0)
		rd->command = n > BLOCK ? WRITE_FIRST : WRITE_SINGLE;
	else
		rd->command = n > BLOCK ? WRITE_MIDDLE : WRITE_LAST;
	if (n > BLOCK)
		n = BLOCK;
	rd->bytes[0] = rd->command;
	rd->bytes[1] = (udi_ubit8_t)n;
	udi_memcpy(rd->bytes + 2, rd->req + rd->req_pos, n);
	i2c_client_start(&rd->c, rd->c.address, 2 + n, 0);
}

static void
read_block(rdata_t *rd, udi_ubit8_t command)
{
	if (command == READ_FIRST)
		rd->rsp_len = rd->block = 0;
	rd->command = rd->bytes[0] = command;
	i2c_client_start(&rd->c, rd->c.address | I2C_GIO_COUNTED, 1, 1 + BLOCK);
}

static void
send(rdata_t *rd)
{
	rd->phase = WRITE;
	rd->again = FALSE;
	rd->started = udi_time_current();
	rd->req_pos = 0;
	rd->tries = 0;
	write_block(rd);
}

/* Send rd->req and call then with the response in rd->rsp. */
static void
submit(rdata_t *rd, then_t *then, udi_ubit32_t limit_ms)
{
	rd->then = then;
	rd->limit_ms = limit_ms;
	rd->reported = FALSE;
	if (!rd->owed) {
		send(rd);
		return;
	}
	/* Else that response would be taken for the one to this request. */
	rd->phase = DRAIN;
	rd->again = FALSE;
	rd->tries = 0;
	rd->started = udi_time_current();
	read_block(rd, READ_FIRST);
}

static void
command(rdata_t *rd, udi_ubit8_t cmd, int data, then_t *then)
{
	rd->req[0] = NETFN_APP;
	rd->req[1] = cmd;
	rd->req[2] = (udi_ubit8_t)data;
	rd->req_len = data < 0 ? 2 : 3;
	submit(rd, then, IPMI_DEFAULT_MS);
}

/* The BMC accepted the driver's own request and sent n data bytes. */
static udi_boolean_t
accepted(rdata_t *rd, udi_status_t st, udi_ubit32_t n)
{
	return st == UDI_OK && rd->rsp[2] == 0 && rd->rsp_len >= 3 + n;
}

static void
written(rdata_t *rd, udi_status_t st)
{
	switch (st) {
	case UDI_OK:
		rd->req_pos += rd->bytes[1];
		if (rd->req_pos < rd->req_len) {
			write_block(rd);
			return;
		}
		rd->phase = READ;
		rd->tries = 0;
		read_block(rd, READ_FIRST);
		return;
	case UDI_STAT_NOT_RESPONDING:	/* refused, so not taken */
	case UDI_STAT_BUSY:		/* not sent */
		if (++rd->tries == WRITES || expired(rd, rd->limit_ms)) {
			finish(rd, UDI_STAT_NOT_RESPONDING);
			return;
		}
		rd->req_pos = 0;
		pause(rd, WRITE_MS);
		return;
	default:
		finish(rd, st == UDI_STAT_TERMINATED ? st : UDI_STAT_HW_PROBLEM);
		return;
	}
}

/* No response yet, or not a good one: again after a while. */
static void
read_later(rdata_t *rd)
{
	if (rd->phase == DRAIN) {
		if (expired(rd, DRAIN_MS)) {
			rd->owed = FALSE;
			send(rd);
			return;
		}
	} else if (expired(rd, rd->limit_ms)) {
		udi_debug_printf("udi_ssif: no response to %02x %02x\n",
				 (unsigned)rd->req[0], (unsigned)rd->req[1]);
		finish(rd, UDI_STAT_TIMEOUT);
		return;
	}
	pause(rd, READ_MS);
}

/* A block that does not fit in, or a transfer that failed. */
static void
damaged(rdata_t *rd)
{
	if (rd->phase == READ && ++rd->tries == READS) {
		udi_debug_printf("udi_ssif: damaged response to %02x %02x\n",
				 (unsigned)rd->req[0], (unsigned)rd->req[1]);
		finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	read_later(rd);
}

static void
got_response(rdata_t *rd)
{
	if (rd->phase == DRAIN) {
		if (rd->rsp_len < 3 || rd->rsp[0] != rd->owed_netfn ||
		    rd->rsp[1] != rd->owed_command) {
			read_later(rd);
			return;
		}
		udi_debug_printf("udi_ssif: late response dropped\n");
		rd->owed = FALSE;
		send(rd);
		return;
	}
	if (rd->rsp_len < 3 || rd->rsp[0] != (rd->req[0] | 4) ||
	    rd->rsp[1] != rd->req[1]) {
		if (!rd->reported)
			udi_debug_printf("udi_ssif: %u bytes that do not answer %02x %02x\n",
					 (unsigned)rd->rsp_len, (unsigned)rd->req[0],
					 (unsigned)rd->req[1]);
		rd->reported = TRUE;
		read_later(rd);
		return;
	}
	finish(rd, UDI_OK);
}

/*
 * QEMU's BMC does not refuse a read when it has no response yet, but sends what
 * is left in its buffer. The first such read after a request returns the last
 * block again, and the next one what lies behind it. So believe a response that
 * is equal to the previous one only if it is there twice.
 */
static udi_boolean_t
stale(rdata_t *rd, const udi_ubit8_t *b, udi_ubit32_t n)
{
	if (!rd->again && n == rd->last_len && udi_memcmp(b, rd->last, n) == 0) {
		rd->again = TRUE;
		return TRUE;
	}
	udi_memcpy(rd->last, b, n);
	rd->last_len = n;
	return FALSE;
}

static void
got_block(rdata_t *rd)
{
	udi_ubit32_t n = rd->bytes[1];
	const udi_ubit8_t *b = rd->bytes + 2;
	udi_boolean_t more = FALSE;

	if (n == 0 || n > BLOCK) {		/* the controller checks it too */
		damaged(rd);
		return;
	}
	if (rd->command == READ_FIRST) {
		if (n == BLOCK && b[0] == 0 && b[1] == 1) {
			b += 2;
			n -= 2;
			more = TRUE;
			rd->last_len = 0;
		} else if (stale(rd, b, n)) {
			read_block(rd, READ_FIRST);
			return;
		}
	} else {
		more = b[0] != LAST_BLOCK;
		if (n < 2 || (more && (b[0] != rd->block || n != BLOCK))) {
			damaged(rd);
			return;
		}
		rd->block++;
		b++;
		n--;
	}
	if (rd->rsp_len + n > sizeof rd->rsp) {
		if (rd->phase == DRAIN) {
			rd->owed = FALSE;
			send(rd);
			return;
		}
		finish(rd, UDI_STAT_DATA_OVERRUN);
		return;
	}
	udi_memcpy(rd->rsp + rd->rsp_len, b, n);
	rd->rsp_len += n;
	if (more)
		read_block(rd, READ_NEXT);
	else
		got_response(rd);
}

static void
read_done(rdata_t *rd, udi_status_t st)
{
	switch (st) {
	case UDI_OK:
		got_block(rd);
		return;
	case UDI_STAT_NOT_RESPONDING:	/* the BMC says that it is not ready */
	case UDI_STAT_BUSY:
	case UDI_STAT_DATA_ERROR:	/* QEMU's says it with a wrong count */
		if (rd->command == READ_FIRST)
			read_later(rd);
		else
			damaged(rd);
		return;
	case UDI_STAT_TERMINATED:
		finish(rd, st);
		return;
	default:
		damaged(rd);
		return;
	}
}

static void send_probe(rdata_t *rd);

/* A transfer or a pause has ended. */
void
i2c_client_done(i2c_client_t *c, udi_status_t st)
{
	rdata_t *rd = (rdata_t *)c;
	udi_boolean_t paused = rd->paused;

	rd->paused = FALSE;
	if (rd->hurry)
		finish(rd, UDI_STAT_TERMINATED);
	else if (rd->phase == PROBE)
		send_probe(rd);
	else if (rd->phase == WRITE && paused)
		write_block(rd);
	else if (rd->phase == WRITE)
		written(rd, st);
	else if (paused)
		read_block(rd, READ_FIRST);
	else
		read_done(rd, st);
}

/* ---- attention --------------------------------------------------------------------- */

/*
 * SSIF has no attention flag. A BMC can raise SMBALERT#, which no I2C
 * controller driver here passes on. So the driver asks for the message flags
 * when it has had nothing to do for a second.
 */

static void
indicate(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;

	if (!rd->attention || cb == NULL)
		return;
	rd->attention = FALSE;
	rd->event_cb = NULL;
	cb->event_code = IPMI_EVENT_ATTENTION;
	udi_gio_event_ind(cb);
}

static void
got_flags(rdata_t *rd, udi_status_t st)
{
	if (accepted(rd, st, 1)) {
		if (rd->rsp[3] != 0 && !rd->flagged)
			rd->attention = TRUE;
		rd->flagged = rd->rsp[3] != 0;
		indicate(rd);
	}
	idle(rd);
}

static void start_timer(rdata_t *rd);

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->phase != IDLE || !rd->child.bound)
		return;
	if (rd->g.req != NULL)		/* rsp is being copied */
		start_timer(rd);
	else
		command(rd, GET_FLAGS, -1, got_flags);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	if (rd->timer_on || !rd->child.bound)
		return;
	rd->timer_on = TRUE;
	t.seconds = IDLE_MS / 1000;
	t.nanoseconds = IDLE_MS % 1000 * 1000000UL;
	udi_timer_start(tick, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* ---- requests ------------------------------------------------------------------------ */

static void
request_done(rdata_t *rd, udi_status_t st)
{
	start_timer(rd);
	if (st == UDI_OK && rd->rsp_len > rd->g.req->data_buf->buf_size)
		st = UDI_STAT_DATA_OVERRUN;
	if (st != UDI_OK) {
		gio_children_done(&rd->g, st);
		return;
	}
	/* The client knows these flags now. */
	if (rd->req[0] == NETFN_APP && rd->req[1] == GET_FLAGS && accepted(rd, st, 1))
		rd->flagged = rd->rsp[3] != 0;
	gio_children_reply(&rd->g, rd->rsp, rd->rsp_len, rd->c.path);
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	ipmi_gio_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t ms;

	if (cb->op != IPMI_OP_COMMAND) {
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (params->request_length < 2 || params->request_length > rd->max_request ||
	    params->request_length > size) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->phase != IDLE) {		/* asking for the flags */
		rd->waiting = TRUE;
		return;
	}
	udi_buf_read(cb->data_buf, 0, params->request_length, rd->req);
	if (rd->req[0] & 4) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	stop_timer(rd);
	rd->req_len = params->request_length;
	ms = params->timeout_ms;
	submit(rd, request_done, ms == 0 ? IPMI_DEFAULT_MS :
	       ms > IPMI_MAX_MS ? IPMI_MAX_MS : ms);
}

/* One of the driver's own messages has ended. */
static void
idle(rdata_t *rd)
{
	udi_mgmt_cb_t *unbind = rd->unbind;

	if (unbind != NULL) {
		rd->unbind = NULL;
		udi_cb_free(rd->timer_gcb);
		rd->timer_gcb = NULL;
		i2c_client_release(&rd->c, unbind);
		return;
	}
	start_timer(rd);
	if (!rd->waiting)
		return;
	rd->waiting = FALSE;
	if (rd->child.unbind != NULL)
		gio_children_done(&rd->g, UDI_STAT_TERMINATED);
	else
		gio_children_start(rd);
}

/* ---- the client: gio_children.c with events ---------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	rd->event_cb->event_params = NULL;
	(*gio_children_ops.gio_bind_req_op)(UDI_MCB(gcb, udi_gio_bind_cb_t));
	rd->flagged = rd->attention = FALSE;
	start_timer(rd);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->g.open || rd->have_event_cb) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->have_event_cb = TRUE;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	if (rd->event_cb == NULL) {		/* gio_event_res() goes on */
		rd->child_unbind = cb;
		return;
	}
	udi_cb_free(UDI_GCB(rd->event_cb));
	rd->event_cb = NULL;
	rd->have_event_cb = FALSE;
	rd->attention = FALSE;
	stop_timer(rd);
	if (rd->phase != IDLE)
		rd->hurry = TRUE;
	(*gio_children_ops.gio_unbind_req_op)(cb);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_bind_cb_t *unbind = rd->child_unbind;

	rd->event_cb = cb;
	if (unbind == NULL) {
		indicate(rd);
		return;
	}
	rd->child_unbind = NULL;
	gio_unbind_req(unbind);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	(*gio_children_ops.gio_xfer_req_op)(cb);
}

/* ---- bind, in the order of the functions ----------------------------------------------------- */

static void
got_capabilities(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t max = BLOCK;

	/* Reserved, support for more than one block in the top bits of the next
	 * (1: a first and a last, 2: any number), longest request, longest
	 * response. BMCs without the command take single blocks. */
	if (accepted(rd, st, 4) && rd->rsp[4] >> 6 != 0) {
		max = rd->rsp[5];
		if (rd->rsp[4] >> 6 == 1 && max > 2 * BLOCK)
			max = 2 * BLOCK;
		if (max < BLOCK)
			max = BLOCK;
		if (max > IPMI_MAX_REQUEST)
			max = IPMI_MAX_REQUEST;
	}
	rd->max_request = max;
	udi_debug_printf("udi_ssif: address %02x: ready, requests of up to %u bytes\n",
			 (unsigned)rd->c.address, (unsigned)max);
	rd->g.child = &rd->child;
	rd->g.n = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->g.open = TRUE;
	i2c_client_bound(&rd->c, UDI_OK);
}

static void
got_device_id(rdata_t *rd, udi_status_t st)
{
	const udi_ubit8_t *b = rd->rsp;

	/* ID, revision, firmware (2), IPMI version, support, maker (3),
	 * product (2) */
	if (accepted(rd, st, 11)) {
		udi_debug_printf("udi_ssif: device %02x, IPMI %d.%d, maker %06x, "
				 "product %04x\n", (unsigned)b[3], (int)(b[7] & 0xF),
				 (int)(b[7] >> 4),
				 (unsigned)(b[9] | (udi_ubit32_t)b[10] << 8 |
					    (udi_ubit32_t)b[11] << 16),
				 (unsigned)(b[12] | b[13] << 8));
		command(rd, GET_IF_CAPS, 0, got_capabilities);	/* of an SSIF */
		return;
	}
	/* Without a response, more attempts would take minutes. */
	if (st != UDI_OK || rd->probes == PROBES) {
		udi_debug_printf("udi_ssif: bind failed: no BMC at address %02x\n",
				 (unsigned)rd->c.address);
		i2c_client_bound(&rd->c, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* a BMC that is starting up says so in the completion code */
	udi_debug_printf("udi_ssif: the BMC is not ready, code %02x\n", (unsigned)b[2]);
	rd->phase = PROBE;
	pause(rd, PROBE_MS);
}

static void
send_probe(rdata_t *rd)
{
	rd->probes++;
	command(rd, GET_DEVICE_ID, -1, got_device_id);
}

static void
got_timer_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	send_probe(rd);
}

void
i2c_client_ready(i2c_client_t *c)
{
	rdata_t *rd = (rdata_t *)c;

	c->bytes = rd->bytes;
	if (c->address == I2C_CLIENT_NO_ADDRESS || c->max < sizeof rd->bytes) {
		udi_debug_printf("udi_ssif: bind failed: no Block Read on this bus\n");
		i2c_client_bound(c, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_cb_alloc(got_timer_gcb, UDI_GCB(c->bind), CB_GCB, UDI_NULL_CHANNEL);
}

/* ---- management -------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->g.open)
			break;
		a = gio_children_string(a, "gio_type", "ipmi");
		a = gio_children_string(a, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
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

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child is gone by now. What may be left is a question of the
	 * driver's own. */
	rd->g.open = FALSE;
	if (rd->timer_gcb == NULL) {
		i2c_client_release(&rd->c, cb);
		return;
	}
	rd->unbind = cb;
	if (rd->phase == IDLE)
		idle(rd);
	else
		rd->hurry = TRUE;
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_gio_provider_ops_t gio_ops = {
	channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req, gio_event_res
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	I2C_CLIENT_OPS(op_flags),
	{ OPS_GIO, I2C_META, UDI_GIO_PROVIDER_OPS_NUM, sizeof (gio_child_chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	I2C_CLIENT_CBS,
	{ CB_GIO_EVENT, I2C_META, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
