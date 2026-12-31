/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_umtp/umtp.c -- UDI driver for USB devices that speak the Media
 * Transfer Protocol (PIMA 15740 over USB's still image class), a udi_gio
 * provider (umtp_gio.h). Its parent is udi_usbd through udi_usbdi. Strict ISO
 * C90, one region, one client.
 *
 * A transaction is a command on the bulk OUT endpoint, then at most one data
 * phase in either direction, then a response on bulk IN. Each part is a
 * container with a 12-byte header. The device runs one transaction at a time,
 * and so does the driver. The interrupt endpoint reports events.
 *
 * The first bulk IN transfer of a container asks for one packet, which has its
 * length. The following ones ask for no more than is left, because the next
 * container may follow without the empty packet that should separate them.
 *
 * What fails, or is not wanted any more, is cancelled: a request on the
 * default pipe, then both bulk endpoints are cleared.
 *
 * QEMU's device has rules of its own for data that it receives. See
 * qemu_tail(), qemu_info() and probe(). It is the only one that udiprops.txt
 * lists.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION	0x091
#endif
#include <udi.h>
#include <udi_usbdi.h>

#include "umtp_gio.h"

#define META_DI		1
#define META_GIO	2

#define OPS_DI		1
#define OPS_GIO		2

#define CB_BIND		1
#define CB_INTFC	2
#define CB_XFER		3
#define CB_PIPE		4
#define CB_GIO_EVENT	5
#define CB_GCB		6

#define CHUNK		4096	/* of a data phase, in one USB transfer */
#define HIGH_PACKET	512	/* the largest bulk packet that is handled */
#define INT_PACKET	64
#define OWN_MS		5000	/* the driver's own transactions */
#define LEAVE_MS	1000	/* those at unbind */
#define CANCEL_MS	1000
#define POLL_MS		100	/* see poll_expired() */
#define POLLS		3
#define PROBE_MS	1000	/* see probe() */
#define PROBE_GAP_MS	20
#define MAX_ERRORS	5	/* in a row on the interrupt endpoint */

/* containers */
#define CON_HEADER	12
#define CON_COMMAND	1
#define CON_DATA	2
#define CON_RESPONSE	3
#define CON_EVENT	4
#define N_PARAMS	5
#define COMMAND_LEN	(CON_HEADER + 4 * N_PARAMS)

/* operations */
#define MTP_GET_DEVICE_INFO	0x1001
#define MTP_OPEN_SESSION	0x1002
#define MTP_CLOSE_SESSION	0x1003
#define MTP_SEND_OBJECT_INFO	0x100C
#define MTP_SEND_OBJECT		0x100D
#define MTP_RESET_DEVICE	0x1010
#define MTP_POWER_DOWN		0x1013
#define RC_ALREADY_OPEN		0x201E
#define EV_CANCEL		0x4001
#define FMT_FOLDER		0x3001
#define VENDOR_MTP		6	/* VendorExtensionID in DeviceInfo */

/* the ObjectInfo dataset: 52 bytes and four strings of 0 to 255 characters */
#define INFO_FORMAT		4
#define INFO_SIZE		8
#define INFO_NAME		52	/* its count of characters */
#define INFO_MIN		56
#define INFO_MAX		(52 + 4 * (1 + 2 * 255))
#define SIZE_UNKNOWN		0xFFFFFFFFUL

#define REQ_CANCEL		0x64	/* class request */

/* QEMU's usb-mtp */
#define QEMU_VENDOR		0x46F4
#define QEMU_MTP		0x0004
#define QEMU_PACKET		64	/* what it takes for a packet's size */
#define QEMU_BUFFER		0x80000UL

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* the client */
enum { K_NONE, K_BINDING, K_BOUND, K_LEAVING };
/* the transaction: a message is made, sent, awaited, its data copied, the
 * answer to the client made. CLEAR: bulk OUT is halted, the response follows.
 * CANCEL and FIX: it has failed. PROBE: there is none, see probe(). */
enum { T_IDLE, T_BUILD, T_SEND, T_CLEAR, T_LISTEN, T_STORE, T_REPLY, T_CANCEL,
       T_FIX, T_PROBE };
/* the driver's own transactions. NONE: it is the client's */
enum { S_NONE, S_RESET, S_PROBE, S_INFO, S_OPEN, S_SHUT, S_UNDO, S_CLOSE };

#define PIPE_ABORT_OUT	0x01	/* carried out in this order */
#define PIPE_ABORT_IN	0x02
#define PIPE_ABORT_INT	0x04
#define PIPE_CLEAR_OUT	0x08
#define PIPE_CLEAR_IN	0x10
#define PIPE_CLEAR_INT	0x20
#define PIPE_ABORTS	(PIPE_ABORT_OUT | PIPE_ABORT_IN | PIPE_ABORT_INT)
#define PIPE_BULK	(PIPE_ABORT_OUT | PIPE_ABORT_IN | PIPE_CLEAR_OUT | \
			 PIPE_CLEAR_IN)

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_cb_t	*bound_cb;	/* UDI_CHANNEL_BOUND, not completed */
	udi_channel_t	di_chan;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_pipe_cb_t *pipe_cb;
	udi_usbdi_xfer_cb_t *ctl_x, *out_x, *in_x, *int_x;
	udi_cb_t	*copy_gcb;	/* for udi_buf_write */
	udi_cb_t	*poll_gcb;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_boolean_t	di_bound, opened, closing;
	udi_boolean_t	running;	/* bind done */
	udi_boolean_t	dead;		/* unplugged, or nothing works */
	udi_boolean_t	qemu;
	udi_ubit8_t	intfc;
	udi_ubit8_t	ep_out, ep_in, ep_int;
	udi_ubit16_t	packet;		/* bulk, both directions */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_boolean_t	left, shut, stopping;	/* shut: the session */
	udi_enumerate_cb_t *enum_new;

	/* endpoints */
	unsigned	pipe_want, pipe_now;	/* PIPE_* */
	udi_boolean_t	int_busy;
	udi_boolean_t	int_fix;	/* being cleared or aborted */
	udi_boolean_t	asks_once;	/* the controller does, see probe() */
	udi_boolean_t	polling;	/* poll_gcb's timer runs */
	int		polls;		/* since int_x was sent */
	udi_boolean_t	probe_in, probe_out;	/* not over yet */
	int		int_errors;

	/* the session */
	udi_ubit32_t	next_trans;
	udi_boolean_t	stale;		/* the device may hold an ObjectInfo */
	udi_boolean_t	info_ok;	/* and waits for the object, */
	udi_ubit32_t	info_size;	/* of this size */
	udi_boolean_t	folder;		/* none follows */

	/* the transaction */
	int		t;		/* T_* */
	udi_boolean_t	again;		/* it starts after T_FIX */
	int		step;		/* S_* */
	udi_boolean_t	kill;		/* the client has gone */
	udi_boolean_t	reopened;
	udi_status_t	why;		/* T_CANCEL and T_FIX */
	udi_ubit16_t	code;
	udi_ubit32_t	trans;
	udi_ubit32_t	param[N_PARAMS];
	udi_ubit32_t	timeout;
	udi_boolean_t	command_sent;
	/* the data phase to the device, in bytes of the container */
	udi_boolean_t	sending;
	udi_ubit32_t	len;		/* the client's data */
	udi_ubit32_t	grow;		/* zeros to make it longer */
	udi_ubit32_t	pad;		/* zeros behind the container */
	udi_ubit32_t	off;		/* sent */
	udi_ubit32_t	now;		/* in the running transfer */
	/* and from it */
	udi_ubit32_t	room, got;
	udi_ubit32_t	more;		/* expected in this container */
	udi_ubit32_t	asked;		/* by the running transfer */
	udi_boolean_t	had_data;	/* there is one data phase */
	udi_boolean_t	maybe_empty;	/* an empty packet may come */
	udi_ubit16_t	rcode;
	udi_ubit32_t	rparam[N_PARAMS];
	udi_ubit8_t	*mem;		/* CHUNK bytes */
	udi_ubit8_t	info[8];	/* the start of DeviceInfo */
	udi_ubit8_t	cancel[6];

	/* client */
	int		child;		/* K_* */
	udi_gio_bind_cb_t *child_unbind;
	udi_gio_event_cb_t *event_cb;	/* NULL: the client has it */
	udi_boolean_t	news;		/* UMTP_EVENT_QUEUED is due */
	udi_ubit32_t	event[UMTP_MAX_EVENTS][4];
	unsigned	ev_head, ev_n;
	udi_ubit32_t	ev_lost;
	udi_gio_xfer_cb_t *q[UMTP_QUEUE];
	unsigned	q_head, q_n;
	udi_gio_xfer_cb_t *cur;
	udi_ubit8_t	head[UMTP_HEADER];
} rdata_t;

#define CHAN_RD(cb)	((rdata_t *)((chan_t *)UDI_GCB(cb)->context)->rdata)

static void run(rdata_t *rd);
static void own_step(rdata_t *rd, udi_status_t st);
static void begin(rdata_t *rd);
static void poll_start(rdata_t *rd, udi_ubit32_t ms);
static void probe_over(rdata_t *rd);

static udi_ubit32_t
get16(const udi_ubit8_t *p)
{
	return p[0] | (udi_ubit32_t)p[1] << 8;
}

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return get16(p) | get16(p + 2) << 16;
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

static void
put_header(udi_ubit8_t *p, udi_ubit32_t len, udi_ubit32_t type,
	   udi_ubit32_t code, udi_ubit32_t trans)
{
	put32(p, len);
	put32(p + 4, type | code << 16);
	put32(p + 8, trans);
}

/* ---- the end of a transaction -------------------------------------------- */

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->cur;

	rd->cur = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
trans_end(rdata_t *rd, udi_status_t st)
{
	if (rd->sending && st == UDI_OK && rd->rcode == UMTP_RC_OK) {
		if (rd->code == MTP_SEND_OBJECT ||
		    (rd->code == MTP_SEND_OBJECT_INFO && rd->folder))
			rd->stale = FALSE;
		else if (rd->code == MTP_SEND_OBJECT_INFO)
			rd->info_ok = TRUE;
	}
	rd->sending = FALSE;
	rd->t = T_IDLE;
	rd->kill = FALSE;
	if (rd->step != S_NONE)
		own_step(rd, st);
	else
		answer(rd, st);
}

static void
replied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	rd->cur->data_buf = buf;
	trans_end(rd, rd->kill ? UDI_STAT_TERMINATED : UDI_OK);
	run(rd);
}

/* The device has sent its response. */
static void
responded(rdata_t *rd)
{
	udi_buf_t *buf;
	int i;

	if (rd->step != S_NONE) {
		trans_end(rd, UDI_OK);
		return;
	}
	buf = rd->cur->data_buf;
	buf->buf_size = UMTP_HEADER + rd->got;
	put32(rd->head, rd->rcode);
	for (i = 0; i < N_PARAMS; i++)
		put32(rd->head + 4 + 4 * i, rd->rparam[i]);
	rd->t = T_REPLY;
	udi_buf_write(replied, rd->copy_gcb, rd->head, UMTP_HEADER, buf, 0,
		      UMTP_HEADER, rd->path);
}

static void
xfer_go(udi_usbdi_xfer_cb_t *x, udi_ubit8_t ep, udi_ubit8_t flags,
	udi_buf_t *buf, udi_ubit32_t len, udi_ubit32_t ms)
{
	x->ep_addr = ep;
	x->flags = flags;
	x->result = UDI_USB_OK;
	x->data_buf = buf;
	x->length = len;
	x->actual = 0;
	x->timeout_ms = ms;
	udi_usbdi_xfer_req(x);
}

static void
cancel_built(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_usbdi_xfer_cb_t *x = rd->ctl_x;

	if (rd->dead) {
		udi_buf_free(buf);
		trans_end(rd, UDI_STAT_NOT_RESPONDING);
		run(rd);
		return;
	}
	udi_memset(x->setup, 0, sizeof x->setup);
	x->setup[0] = 0x21;		/* class, interface */
	x->setup[1] = REQ_CANCEL;
	x->setup[4] = rd->intfc;
	x->setup[6] = sizeof rd->cancel;
	xfer_go(x, 0, UDI_USBDI_XFER_SETUP, buf, sizeof rd->cancel,
		CANCEL_MS);
}

/* Give up the transaction. st is for whoever waits for it. */
static void
cancel(rdata_t *rd, udi_status_t st)
{
	rd->t = T_CANCEL;
	rd->why = st;
	rd->cancel[0] = (udi_ubit8_t)(EV_CANCEL & 0xFF);
	rd->cancel[1] = (udi_ubit8_t)(EV_CANCEL >> 8);
	put32(rd->cancel + 2, rd->trans);
	udi_buf_write(cancel_built, rd->copy_gcb, rd->cancel,
		      sizeof rd->cancel, NULL, 0, 0, rd->path);
}

static void
dev_dead(rdata_t *rd, const char *why)
{
	udi_gio_xfer_cb_t *cb;

	if (rd->dead)
		return;
	rd->dead = TRUE;
	udi_debug_printf("umtp: %s\n", why);
	while (rd->q_n > 0) {
		cb = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % UMTP_QUEUE;
		rd->q_n--;
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_RESPONDING);
	}
}

static void
cancel_done(rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	if (x->result == UDI_USB_OK)
		rd->stale = rd->info_ok = FALSE;
	else if (x->result == UDI_USB_STALL)
		udi_debug_printf("umtp: the device refuses to cancel\n");
	else if (x->result == UDI_USB_NO_DEVICE)
		dev_dead(rd, "the device has gone");
	else			/* nor will it answer anything else */
		dev_dead(rd, "the device does not answer any more");
	if (rd->dead) {
		trans_end(rd, UDI_STAT_NOT_RESPONDING);
		return;
	}
	rd->t = T_FIX;			/* goes on in fixed() */
	rd->pipe_want |= PIPE_CLEAR_OUT | PIPE_CLEAR_IN;
}

/* Both bulk endpoints are clear. */
static void
fixed(rdata_t *rd)
{
	udi_boolean_t again = rd->again;

	rd->again = FALSE;
	if (rd->dead)
		trans_end(rd, UDI_STAT_NOT_RESPONDING);
	else if (rd->kill)
		trans_end(rd, UDI_STAT_TERMINATED);
	else if (again && !rd->stale)
		begin(rd);
	else
		trans_end(rd, again ? UDI_STAT_HW_PROBLEM : rd->why);
}

/* What a failed transfer means for the client. */
static udi_status_t
failure(rdata_t *rd, udi_ubit8_t result)
{
	if (rd->kill)
		return UDI_STAT_TERMINATED;
	return result == UDI_USB_TIMEOUT ? UDI_STAT_TIMEOUT :
					   UDI_STAT_HW_PROBLEM;
}

/* May the transaction go on? If not, it is being ended. */
static udi_boolean_t
wanted(rdata_t *rd)
{
	if (rd->dead)
		trans_end(rd, UDI_STAT_NOT_RESPONDING);
	else if (rd->kill)
		cancel(rd, UDI_STAT_TERMINATED);
	else
		return TRUE;
	return FALSE;
}

/* ---- from the device ----------------------------------------------------- */

static void
listen(rdata_t *rd)
{
	udi_ubit32_t n = rd->packet;

	if (rd->more > 0) {
		n = rd->more < CHUNK ? rd->more : CHUNK;
		n = (n + rd->packet - 1) / rd->packet * rd->packet;
	}
	rd->asked = n;
	rd->t = T_LISTEN;
	xfer_go(rd->in_x, rd->ep_in,
		UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK, NULL, n,
		rd->timeout);
}

/* Data has been stored, or there was none. n: how much the transfer had. */
static void
data_taken(rdata_t *rd, udi_ubit32_t n)
{
	if (rd->more > 0 && n < rd->asked) {
		udi_debug_printf("umtp: data ends %u bytes early\n",
				 (unsigned)rd->more);
		cancel(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (rd->more == 0)
		rd->maybe_empty = n % rd->packet == 0;
	listen(rd);
}

static void
stored(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	rd->cur->data_buf = buf;
	if (wanted(rd))
		data_taken(rd, rd->now);
	run(rd);
}

/* len bytes of the device's data at p, from a transfer of n. */
static void
data_in(rdata_t *rd, udi_ubit8_t *p, udi_ubit32_t len, udi_ubit32_t n)
{
	udi_ubit32_t at = rd->got;

	rd->more -= len;
	rd->got += len;
	if (rd->step != S_NONE) {
		if (at == 0)
			udi_memcpy(rd->info, p, len < sizeof rd->info ? len :
							sizeof rd->info);
		data_taken(rd, n);
		return;
	}
	if (len == 0) {
		data_taken(rd, n);
		return;
	}
	rd->now = n;
	rd->t = T_STORE;
	udi_buf_write(stored, rd->copy_gcb, p, len, rd->cur->data_buf,
		      UMTP_HEADER + at, len, rd->path);
}

/* A transfer with n bytes in mem. */
static void
heard(rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit8_t *p = rd->mem;
	udi_ubit32_t len, type;
	int i;

	if (rd->more > 0) {
		data_in(rd, p, n < rd->more ? n : rd->more, n);
		return;
	}
	if (n == 0 && rd->maybe_empty) {
		rd->maybe_empty = FALSE;
		listen(rd);
		return;
	}
	len = n >= CON_HEADER ? get32(p) : 0;
	type = n >= CON_HEADER ? get16(p + 4) : 0;
	if (len < CON_HEADER || get32(p + 8) != rd->trans) {
		udi_debug_printf("umtp: a container of %u bytes makes no "
				 "sense\n", (unsigned)n);
		cancel(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (type == CON_RESPONSE && len <= COMMAND_LEN && len <= n) {
		rd->rcode = (udi_ubit16_t)get16(p + 6);
		for (i = 0; i < N_PARAMS; i++)
			rd->rparam[i] = CON_HEADER + 4 * (udi_ubit32_t)i + 4 <=
				len ? get32(p + CON_HEADER + 4 * i) : 0;
		responded(rd);
		return;
	}
	if (type != CON_DATA || get16(p + 6) != rd->code || rd->had_data ||
	    rd->sending) {
		udi_debug_printf("umtp: unexpected container, type %u code "
				 "0x%x\n", (unsigned)type,
				 (unsigned)get16(p + 6));
		cancel(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->had_data = TRUE;
	rd->more = len - CON_HEADER;
	if (rd->more > rd->room) {
		cancel(rd, UDI_STAT_DATA_OVERRUN);
		return;
	}
	len = n - CON_HEADER;
	data_in(rd, p + CON_HEADER, len < rd->more ? len : rd->more, n);
}

static void
in_done(rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_buf_t *buf = x->data_buf;
	udi_ubit32_t n = 0;

	x->data_buf = NULL;
	if (buf != NULL) {
		n = x->actual < rd->asked ? x->actual : rd->asked;
		if (n > buf->buf_size)
			n = buf->buf_size;
		if (n > 0)
			udi_buf_read(buf, 0, n, rd->mem);
		udi_buf_free(buf);
	}
	if (x->result == UDI_USB_NO_DEVICE)
		dev_dead(rd, "the device has gone");
	if (rd->t == T_PROBE) {
		rd->probe_in = FALSE;
		rd->asks_once = x->result != UDI_USB_OK || n == 0;
		probe_over(rd);
		return;
	}
	if (!wanted(rd))
		return;
	if (x->result == UDI_USB_OK)
		heard(rd, n);
	else {
		udi_debug_printf("umtp: bulk in failed (usb result %d)\n",
				 (int)x->result);
		cancel(rd, failure(rd, x->result));
	}
}

/* ---- to the device ------------------------------------------------------- */

static void
out_built(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	if (wanted(rd)) {
		rd->t = T_SEND;
		xfer_go(rd->out_x, rd->ep_out, 0, buf, rd->now,
			rd->timeout);
	} else
		udi_buf_free(buf);
	run(rd);
}

static void
build(rdata_t *rd, udi_ubit32_t n)
{
	rd->now = n;
	rd->t = T_BUILD;
	udi_buf_write(out_built, rd->copy_gcb, rd->mem, n, NULL, 0, 0,
		      rd->path);
}

/* The next piece of the data phase. */
static void
send_data(rdata_t *rd)
{
	udi_ubit32_t total = CON_HEADER + rd->len + rd->grow + rd->pad;
	udi_ubit32_t left = total - rd->off, n = left, at = 0, pos, part;

	if (left == 0) {
		if (total % rd->packet != 0) {
			listen(rd);
			return;
		}
		/* An empty packet ends the data. now 0: it was sent. */
		if (rd->now == 0) {
			listen(rd);
			return;
		}
		rd->now = 0;
		rd->t = T_SEND;
		xfer_go(rd->out_x, rd->ep_out, 0, NULL, 0, rd->timeout);
		return;
	}
	if (n > CHUNK) {
		n = CHUNK;
		/* QEMU refuses transfers shorter than a header. */
		if (left - n < CON_HEADER)
			n -= HIGH_PACKET;
	}
	if (rd->off == 0) {
		put_header(rd->mem, total - rd->pad, CON_DATA, rd->code,
			   rd->trans);
		at = CON_HEADER;
	}
	pos = rd->off + at - CON_HEADER;
	part = pos < rd->len ? rd->len - pos : 0;
	if (part > n - at)
		part = n - at;
	if (part > 0)
		udi_buf_read(rd->cur->data_buf, UMTP_HEADER + pos, part,
			     rd->mem + at);
	at += part;
	if (at < n)
		udi_memset(rd->mem + at, 0, n - at);
	build(rd, n);
}

static void
out_done(rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t result = x->result;

	if (x->data_buf != NULL)
		udi_buf_free(x->data_buf);
	x->data_buf = NULL;
	if (result == UDI_USB_NO_DEVICE)
		dev_dead(rd, "the device has gone");
	if (rd->t == T_PROBE) {
		rd->probe_out = FALSE;
		probe_over(rd);
		return;
	}
	if (!wanted(rd))
		return;
	if (result == UDI_USB_OK && x->actual < rd->now)
		result = UDI_USB_SHORT;
	if ((result == UDI_USB_STALL || result == UDI_USB_SHORT) &&
	    rd->command_sent) {
		/* It does not want the data, or not all of it. The response
		 * says why. */
		rd->t = T_CLEAR;	/* goes on in di_pipe_ack() */
		rd->pipe_want |= PIPE_CLEAR_OUT;
		return;
	}
	if (result != UDI_USB_OK) {
		udi_debug_printf("umtp: bulk out failed (usb result %d)\n",
				 (int)result);
		cancel(rd, failure(rd, result));
		return;
	}
	if (rd->command_sent)
		rd->off += rd->now;
	rd->command_sent = TRUE;
	if (rd->sending)
		send_data(rd);
	else
		listen(rd);
}

/*
 * Start the transaction. Always with five parameters: QEMU's device does not
 * check how many it gets, and uses what it finds in the place of others.
 */
static void
begin(rdata_t *rd)
{
	int i;

	rd->command_sent = FALSE;
	rd->off = rd->got = rd->more = 0;
	rd->had_data = rd->maybe_empty = FALSE;
	if (rd->sending && rd->code == MTP_SEND_OBJECT_INFO)
		rd->stale = TRUE;
	put_header(rd->mem, COMMAND_LEN, CON_COMMAND, rd->code, rd->trans);
	for (i = 0; i < N_PARAMS; i++)
		put32(rd->mem + CON_HEADER + 4 * i, rd->param[i]);
	build(rd, COMMAND_LEN);
}

/* ---- the driver's own transactions --------------------------------------- */

static void
own(rdata_t *rd, int step, udi_ubit16_t code, udi_ubit32_t trans,
    udi_ubit32_t param, udi_ubit32_t ms)
{
	rd->step = step;
	rd->code = code;
	rd->trans = trans;
	udi_memset(rd->param, 0, sizeof rd->param);
	rd->param[0] = param;
	rd->timeout = ms;
	rd->sending = FALSE;
	rd->len = 0;
	rd->room = CHUNK;
	begin(rd);
}

static void
own_cancel(rdata_t *rd, int step)
{
	rd->step = step;
	rd->code = 0;
	rd->trans = 0;
	cancel(rd, UDI_OK);
}

/*
 * QEMU's device does not tell the controller when it has something for a
 * transfer that waits. Most controllers ask it again all the time. The xHCI
 * model does not, and then events would never arrive. poll_expired() can help,
 * but at the risk of losing events elsewhere. So find out: let a transfer wait
 * for the answer to a command that is sent later. What the device still has
 * then is cancelled.
 */
static void
probe(rdata_t *rd)
{
	rd->t = T_PROBE;
	rd->probe_in = rd->probe_out = TRUE;
	poll_start(rd, PROBE_GAP_MS);
	rd->asked = rd->packet;
	xfer_go(rd->in_x, rd->ep_in,
		UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK, NULL, rd->packet,
		PROBE_MS);
}

static void
probe_built(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	xfer_go(rd->out_x, rd->ep_out, 0, buf, CON_HEADER, PROBE_MS);
}

static void
probe_command(rdata_t *rd)
{
	put_header(rd->head, CON_HEADER, CON_COMMAND, MTP_GET_DEVICE_INFO, 0);
	udi_buf_write(probe_built, rd->copy_gcb, rd->head, CON_HEADER, NULL, 0,
		      0, rd->path);
}

static void
probe_over(rdata_t *rd)
{
	if (!rd->probe_in && !rd->probe_out)
		own_cancel(rd, S_PROBE);
}

static void
bind_end(rdata_t *rd, const char *why)
{
	udi_channel_event_cb_t *cb = UDI_MCB(rd->bound_cb,
					     udi_channel_event_cb_t);

	rd->bound_cb = NULL;
	rd->step = S_NONE;
	if (why == NULL) {
		rd->running = TRUE;
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("umtp: bind failed: %s\n", why);
	udi_channel_event_complete(cb, UDI_STAT_CANNOT_BIND);
}

/* One of them is over. */
static void
own_step(rdata_t *rd, udi_status_t st)
{
	udi_boolean_t good = st == UDI_OK && rd->rcode == UMTP_RC_OK;

	if (rd->dead && rd->bound_cb != NULL) {
		bind_end(rd, "the device has gone");
		return;
	}
	switch (rd->step) {
	case S_RESET:
		if (rd->qemu) {
			probe(rd);
			return;
		}
		/* FALLTHROUGH */
	case S_PROBE:
		if (rd->asks_once)
			udi_debug_printf("umtp: the controller asks for events "
					 "only once\n");
		own(rd, S_INFO, MTP_GET_DEVICE_INFO, 0, 0, OWN_MS);
		return;
	case S_INFO:
		if (!good || rd->got < sizeof rd->info) {
			bind_end(rd, "no device information");
			return;
		}
		if (get16(rd->info) < 100 ||
		    get32(rd->info + 2) != VENDOR_MTP) {
			bind_end(rd, "the device does not speak MTP");
			return;
		}
		udi_debug_printf("umtp: MTP version %u.%02u, bulk packets of "
				 "%u bytes\n",
				 (unsigned)get16(rd->info + 6) / 100,
				 (unsigned)get16(rd->info + 6) % 100,
				 (unsigned)rd->packet);
		/* FALLTHROUGH */
	case S_SHUT:
		own(rd, S_OPEN, MTP_OPEN_SESSION, 0, 1, OWN_MS);
		return;
	case S_OPEN:
		if (good) {
			rd->next_trans = 1;
			bind_end(rd, NULL);
		} else if (st == UDI_OK && rd->rcode == RC_ALREADY_OPEN &&
			   !rd->reopened) {
			rd->reopened = TRUE;	/* somebody left it so */
			own(rd, S_SHUT, MTP_CLOSE_SESSION, 1, 0, OWN_MS);
		} else
			bind_end(rd, "no session");
		return;
	case S_UNDO:
		if (!rd->dead) {
			own(rd, S_CLOSE, MTP_CLOSE_SESSION, rd->next_trans, 0,
			    LEAVE_MS);
			return;
		}
		/* FALLTHROUGH */
	default:			/* S_CLOSE */
		rd->step = S_NONE;
		rd->left = TRUE;
		rd->shut = good && !rd->dead;
		return;
	}
}

/* ---- the client's requests ----------------------------------------------- */

/*
 * QEMU's device takes a packet that is not a multiple of 64 bytes for the end
 * of an object, whatever the length in the container. It refuses empty packets
 * and all below 12 bytes. While an object is shorter than its buffer it
 * ignores what follows the container. Beyond that it counts them, finds the
 * size wrong, and stops the virtual machine. At high speed a packet is, to it,
 * a whole transfer of ours. At full speed it is what is on the wire.
 *
 * So objects get a tail where one helps. FALSE: there is no way.
 */
static udi_boolean_t
qemu_tail(rdata_t *rd)
{
	udi_ubit32_t n = CON_HEADER + rd->len, rest = n % QEMU_PACKET;
	udi_boolean_t large = rd->len >= QEMU_BUFFER;

	if (rest >= CON_HEADER)
		return TRUE;
	if (rd->packet == QEMU_PACKET) {
		if (rest == 0 || large)
			return FALSE;
		rd->pad = CON_HEADER - rest;
		return TRUE;
	}
	if (rest == 0) {
		rd->pad = 1;
		return !large;
	}
	/* send_data() joins a short end with what comes before it. That must
	 * not be in another of the device's buffers. */
	return !large || n % QEMU_BUFFER >= CON_HEADER;
}

/*
 * It takes the size of the last packet for that of the dataset and cuts the
 * name accordingly. So end with a packet that is too short to contain a name,
 * but not too short for QEMU. Zeros behind the dataset are more empty strings.
 */
static void
qemu_info(rdata_t *rd)
{
	udi_ubit32_t n = CON_HEADER + rd->len, rest = n % QEMU_PACKET;

	if (n < QEMU_PACKET)
		return;
	if (rest < CON_HEADER)
		rd->grow = CON_HEADER - rest;
	else if (rest > 52)
		rd->grow = QEMU_PACKET - rest + CON_HEADER;
}

static void
event_out(rdata_t *rd)
{
	udi_ubit32_t *e = rd->event[rd->ev_head];
	int i;

	for (i = 0; i < 4; i++)
		put32(rd->head + 4 * i, rd->ev_n > 0 ? e[i] : 0);
	put32(rd->head + 16, rd->ev_lost);
	rd->ev_lost = 0;
	if (rd->ev_n > 0) {
		rd->ev_head = (rd->ev_head + 1) % UMTP_MAX_EVENTS;
		rd->ev_n--;
	}
	rd->code = 0;
	rd->sending = FALSE;
	rd->t = T_REPLY;
	udi_buf_write(replied, rd->copy_gcb, rd->head, UMTP_EVENT_SIZE,
		      rd->cur->data_buf, 0, rd->cur->data_buf->buf_size,
		      rd->path);
}

static void
request(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->cur;
	umtp_gio_params_t *params = cb->tr_params;
	udi_ubit8_t h[UMTP_HEADER], info[INFO_NAME + 1];
	udi_status_t st = UDI_OK;
	int i;

	if (cb->op == UMTP_OP_EVENT) {
		event_out(rd);
		return;
	}
	udi_buf_read(cb->data_buf, 0, UMTP_HEADER, h);
	rd->code = (udi_ubit16_t)get32(h);
	for (i = 0; i < N_PARAMS; i++)
		rd->param[i] = get32(h + 4 + 4 * i);
	rd->sending = cb->op == UMTP_OP_SEND;
	rd->room = rd->len = 0;
	rd->grow = rd->pad = 0;
	if (rd->sending)
		rd->len = (udi_ubit32_t)(cb->data_buf->buf_size - UMTP_HEADER);
	else
		rd->room = (udi_ubit32_t)(cb->data_buf->buf_size - UMTP_HEADER);
	/* A client whose control blocks have no room for it gets the default. */
	rd->timeout = params != NULL ? params->timeout_ms : 0;
	if (rd->timeout == 0)
		rd->timeout = UMTP_DEFAULT_MS;
	else if (rd->timeout > UMTP_MAX_MS)
		rd->timeout = UMTP_MAX_MS;

	if (get32(h) > 0xFFFF || cb->data_buf->buf_size > 0x7FFFFFFFUL)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (rd->code == MTP_OPEN_SESSION ||
		 rd->code == MTP_CLOSE_SESSION ||
		 rd->code == MTP_RESET_DEVICE || rd->code == MTP_POWER_DOWN)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (rd->sending && rd->code == MTP_SEND_OBJECT_INFO) {
		if (rd->len >= INFO_MIN)
			udi_buf_read(cb->data_buf, UMTP_HEADER, sizeof info,
				     info);
		/* With the zeros of qemu_info(), QEMU does not notice a name
		 * that is longer than the dataset, and reads on behind it. */
		if (rd->len < INFO_MIN || rd->len > INFO_MAX ||
		    rd->len < INFO_MIN + 2 * (udi_ubit32_t)info[INFO_NAME])
			st = UDI_STAT_NOT_UNDERSTOOD;
	} else if (rd->sending && rd->code == MTP_SEND_OBJECT) {
		/* QEMU stops the machine if it gets another size. */
		if (!rd->info_ok)
			st = UDI_STAT_INVALID_STATE;
		else if (rd->info_size != rd->len &&
			 rd->info_size != SIZE_UNKNOWN)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (rd->qemu && !qemu_tail(rd))
			st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st != UDI_OK) {
		answer(rd, st);
		return;
	}

	rd->trans = rd->next_trans++;
	if (rd->next_trans == 0xFFFFFFFFUL)
		rd->next_trans = 1;
	rd->info_ok = FALSE;
	if (rd->sending && rd->code == MTP_SEND_OBJECT_INFO) {
		rd->info_size = get32(info + INFO_SIZE);
		rd->folder = get16(info + INFO_FORMAT) == FMT_FOLDER;
		if (rd->qemu)
			qemu_info(rd);
		if (rd->stale) {
			/* A second ObjectInfo replaces the first, says MTP.
			 * QEMU stops the machine, but knows cancelling. */
			rd->again = TRUE;
			cancel(rd, UDI_OK);
			return;
		}
	}
	begin(rd);
}

static void
next(rdata_t *rd)
{
	while (rd->child == K_BOUND && rd->t == T_IDLE && rd->cur == NULL &&
	       rd->q_n > 0 && !rd->dead) {
		rd->cur = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % UMTP_QUEUE;
		rd->q_n--;
		request(rd);
	}
}

/* ---- the endpoints ------------------------------------------------------- */

/*
 * If the controller asks QEMU's device only once, replace the transfer now and
 * then. The device keeps its events until it is asked, so none is lost. With
 * any other controller an event could arrive while the transfer is aborted.
 *
 * The one time is up to 64 ms after the transfer was sent. A processor that was
 * held up can notice the timer before it notices the event. So abort only when
 * the timer has expired once more after the first time that is surely later.
 */
static void
poll_expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->polling = FALSE;
	if (rd->t == T_PROBE) {
		probe_command(rd);
		return;
	}
	if (!rd->int_busy || rd->int_fix || rd->dead || rd->stopping)
		return;
	if (++rd->polls < POLLS) {
		poll_start(rd, POLL_MS);
		return;
	}
	rd->int_fix = TRUE;
	rd->pipe_want |= PIPE_ABORT_INT;
	run(rd);
}

static void
poll_start(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	rd->polling = TRUE;
	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	udi_timer_start(poll_expired, rd->poll_gcb, t);
}

static void
int_listen(rdata_t *rd)
{
	if (!rd->running || rd->dead || rd->stopping || rd->int_busy ||
	    rd->int_fix)
		return;
	rd->int_busy = TRUE;
	xfer_go(rd->int_x, rd->ep_int,
		UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK, NULL, INT_PACKET,
		0);
	rd->polls = 0;
	if (rd->asks_once && !rd->polling)
		poll_start(rd, POLL_MS);
}

static void
event_in(rdata_t *rd, const udi_ubit8_t *p, unsigned n)
{
	udi_ubit32_t len, *e;
	int i;

	len = n >= CON_HEADER ? get32(p) : 0;
	if (len < CON_HEADER || len > n || get16(p + 4) != CON_EVENT) {
		udi_debug_printf("umtp: an event of %u bytes makes no sense\n",
				 n);
		return;
	}
	if (rd->child != K_BOUND)
		return;
	if (rd->ev_n == UMTP_MAX_EVENTS) {	/* the oldest goes */
		rd->ev_head = (rd->ev_head + 1) % UMTP_MAX_EVENTS;
		rd->ev_n--;
		rd->ev_lost++;
	}
	e = rd->event[(rd->ev_head + rd->ev_n++) % UMTP_MAX_EVENTS];
	e[0] = get16(p + 6);
	for (i = 0; i < 3; i++)
		e[1 + i] = CON_HEADER + 4 * (udi_ubit32_t)i + 4 <= len ?
			   get32(p + CON_HEADER + 4 * i) : 0;
	rd->news = TRUE;
}

static void
int_done(rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t p[INT_PACKET];
	udi_size_t n = 0;

	rd->int_busy = FALSE;
	if (x->data_buf != NULL) {
		n = x->actual;
		if (n > sizeof p)
			n = sizeof p;
		if (n > x->data_buf->buf_size)
			n = x->data_buf->buf_size;
		udi_buf_read(x->data_buf, 0, n, p);
		udi_buf_free(x->data_buf);
		x->data_buf = NULL;
	}
	if (rd->dead || rd->stopping)
		return;
	if (x->result == UDI_USB_OK) {
		rd->int_errors = 0;
		if (n > 0)
			event_in(rd, p, (unsigned)n);
		return;
	}
	if (x->result == UDI_USB_NO_DEVICE) {
		dev_dead(rd, "the device has gone");
		return;
	}
	if (x->result == UDI_USB_ABORTED && rd->int_fix) {
		if (n > 0)		/* it was almost done */
			event_in(rd, p, (unsigned)n);
		return;
	}
	udi_debug_printf("umtp: interrupt transfer failed (usb result %d)\n",
			 (int)x->result);
	if (++rd->int_errors > MAX_ERRORS) {
		dev_dead(rd, "too many errors, giving up");
		return;
	}
	rd->int_fix = TRUE;
	rd->pipe_want |= PIPE_CLEAR_INT;
}

/* Abort and clear requests, one at a time. */
static void
pipe_kick(rdata_t *rd)
{
	unsigned op;

	if (rd->pipe_now != 0 || rd->pipe_want == 0)
		return;
	op = rd->pipe_want & (0U - rd->pipe_want);	/* the lowest */
	rd->pipe_want &= ~op;
	rd->pipe_now = op;
	rd->pipe_cb->op = op & PIPE_ABORTS ? UDI_USBDI_PIPE_ABORT :
					     UDI_USBDI_PIPE_CLEAR_HALT;
	rd->pipe_cb->ep_addr =
		op & (PIPE_ABORT_OUT | PIPE_CLEAR_OUT) ? rd->ep_out :
		op & (PIPE_ABORT_IN | PIPE_CLEAR_IN) ? rd->ep_in : rd->ep_int;
	rd->pipe_cb->result = UDI_USB_OK;
	udi_usbdi_pipe_req(rd->pipe_cb);
}

/* ---- leaving ------------------------------------------------------------- */

/* The client has unbound: acknowledge once nothing of its is in use. */
static void
child_left(rdata_t *rd)
{
	udi_gio_bind_cb_t *cb = rd->child_unbind;

	if (rd->child != K_LEAVING || rd->cur != NULL || rd->event_cb == NULL)
		return;
	udi_cb_free(UDI_GCB(rd->event_cb));
	rd->event_cb = NULL;
	rd->child_unbind = NULL;
	rd->child = K_NONE;
	udi_gio_unbind_ack(cb);
}

static void
leave(rdata_t *rd)
{
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	if (m == NULL || rd->child != K_NONE || rd->t != T_IDLE || rd->closing)
		return;
	/* The next driver wants a device without a session or an ObjectInfo. */
	if (rd->running && !rd->dead && !rd->left) {
		if (rd->stale)
			own_cancel(rd, S_UNDO);
		else
			own(rd, S_CLOSE, MTP_CLOSE_SESSION, rd->next_trans, 0,
			    LEAVE_MS);
		return;
	}
	if (!rd->stopping) {
		rd->stopping = TRUE;
		if (rd->polling)
			udi_timer_cancel(rd->poll_gcb);
		rd->polling = FALSE;
		if (rd->int_busy)
			rd->pipe_want |= PIPE_ABORT_INT;
		pipe_kick(rd);
	}
	if (rd->int_busy || rd->pipe_now != 0 || rd->pipe_want != 0)
		return;
	if (rd->opened) {
		rd->closing = TRUE;
		rd->intfc_cb->op = UDI_USBDI_INTFC_CLOSE;
		rd->intfc_cb->result = UDI_USB_OK;
		udi_usbdi_intfc_req(rd->intfc_cb);
		return;
	}
	if (rd->di_bound) {
		rd->closing = TRUE;
		udi_usbdi_unbind_req(rd->bind_cb);
		return;
	}
	if (rd->int_x != NULL)
		udi_cb_free(UDI_GCB(rd->int_x));
	if (rd->in_x != NULL)
		udi_cb_free(UDI_GCB(rd->in_x));
	if (rd->out_x != NULL)
		udi_cb_free(UDI_GCB(rd->out_x));
	if (rd->ctl_x != NULL)
		udi_cb_free(UDI_GCB(rd->ctl_x));
	if (rd->pipe_cb != NULL)
		udi_cb_free(UDI_GCB(rd->pipe_cb));
	if (rd->intfc_cb != NULL)
		udi_cb_free(UDI_GCB(rd->intfc_cb));
	if (rd->copy_gcb != NULL)
		udi_cb_free(rd->copy_gcb);
	if (rd->poll_gcb != NULL)
		udi_cb_free(rd->poll_gcb);
	if (rd->bind_cb != NULL)
		udi_cb_free(UDI_GCB(rd->bind_cb));
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_debug_printf("umtp: released%s\n",
			 rd->shut ? ", session closed" : "");
	rd->unbind_mgmt = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
indicate(rdata_t *rd)
{
	udi_gio_event_cb_t *cb = rd->event_cb;

	if (!rd->news || rd->child != K_BOUND || cb == NULL)
		return;
	rd->news = FALSE;
	rd->event_cb = NULL;
	cb->event_code = UMTP_EVENT_QUEUED;
	udi_gio_event_ind(cb);
}

/* Something has changed: start whatever can start now. */
static void
run(rdata_t *rd)
{
	next(rd);
	int_listen(rd);
	pipe_kick(rd);
	indicate(rd);
	child_left(rd);
	leave(rd);
}

/* ---- udi_gio provider ops ------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	rd->event_cb->event_params = NULL;
	rd->child = K_BOUND;
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 0, 0, UDI_OK);
	run(rd);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);

	if (!rd->running || rd->dead || rd->child != K_NONE ||
	    rd->unbind_mgmt != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = K_BINDING;
	rd->news = rd->info_ok = FALSE;
	rd->ev_n = 0;
	rd->ev_lost = 0;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT,
		     UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);
	udi_gio_xfer_cb_t *x;

	if (rd->child != K_BOUND) {
		udi_gio_unbind_ack(cb);
		return;
	}
	rd->child = K_LEAVING;
	rd->child_unbind = cb;
	while (rd->q_n > 0) {
		x = rd->q[rd->q_head];
		rd->q_head = (rd->q_head + 1) % UMTP_QUEUE;
		rd->q_n--;
		udi_gio_xfer_nak(x, UDI_STAT_TERMINATED);
	}
	if (rd->cur != NULL) {
		rd->kill = TRUE;
		if (rd->t == T_SEND)
			rd->pipe_want |= PIPE_ABORT_OUT;
		else if (rd->t == T_LISTEN)
			rd->pipe_want |= PIPE_ABORT_IN;
	}
	run(rd);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);

	rd->event_cb = cb;
	run(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = CHAN_RD(cb);
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UMTP_OP_COMMAND:
	case UMTP_OP_SEND:
		if (size < UMTP_HEADER)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UMTP_OP_EVENT:
		if (size < UMTP_EVENT_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st == UDI_OK) {
		if (rd->child != K_BOUND)
			st = UDI_STAT_TERMINATED;
		else if (rd->dead)
			st = UDI_STAT_NOT_RESPONDING;
		else if (rd->q_n == UMTP_QUEUE)
			st = UDI_STAT_BUSY;
	}
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % UMTP_QUEUE] = cb;
	rd->q_n++;
	run(rd);
}

/* ---- udi_usbdi client ops ------------------------------------------------ */

static void
di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;			/* cb->result has the USB detail */
	if (cb == rd->int_x)
		int_done(rd, cb);
	else if (cb == rd->in_x)
		in_done(rd, cb);
	else if (cb == rd->out_x)
		out_done(rd, cb);
	else {
		if (cb->data_buf != NULL)
			udi_buf_free(cb->data_buf);
		cb->data_buf = NULL;
		cancel_done(rd, cb);
	}
	run(rd);
}

static void
di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	unsigned op = rd->pipe_now;

	(void)st;
	rd->pipe_now = 0;
	if (cb->result == UDI_USB_NO_DEVICE)
		dev_dead(rd, "the device has gone");
	/* If clearing failed, the next transfer will too, and it is noticed. */
	if (op == PIPE_CLEAR_INT ||
	    (op == PIPE_ABORT_INT && !(rd->pipe_want & PIPE_CLEAR_INT)))
		rd->int_fix = FALSE;
	else if (rd->t == T_CLEAR && op == PIPE_CLEAR_OUT) {
		if (wanted(rd))
			listen(rd);
	} else if (rd->t == T_FIX && !(rd->pipe_want & PIPE_BULK))
		fixed(rd);
	run(rd);
}

static void
di_event_ind(udi_usbdi_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED)
		dev_dead(rd, "the device has gone");
	udi_usbdi_event_res(cb);
	run(rd);
}

/* Alternate setting 0 of the interface. NULL, or what is wrong. */
static const char *
parse(rdata_t *rd, udi_buf_t *buf)
{
	udi_ubit8_t d[256];
	udi_size_t n = buf != NULL ? buf->buf_size : 0, at;
	udi_boolean_t ours = FALSE;
	const udi_ubit8_t *p;
	udi_ubit32_t size, in = 0, out = 0;

	if (n > sizeof d)
		n = sizeof d;
	if (n < 18)
		return "no descriptors";
	udi_buf_read(buf, 0, n, d);
	rd->qemu = get16(d + 8) == QEMU_VENDOR && get16(d + 10) == QEMU_MTP;
	for (at = 18; at + 2 <= n && d[at] >= 2 && at + d[at] <= n;
	     at += d[at]) {
		p = d + at;
		if (p[1] == 4 && p[0] >= 9)		/* INTERFACE */
			ours = p[2] == rd->intfc && p[3] == 0;
		if (!ours || p[1] != 5 || p[0] < 7)	/* ENDPOINT */
			continue;
		size = get16(p + 4) & 0x7FF;
		if ((p[3] & 3) == UDI_USB_EP_INTR && (p[2] & 0x80) &&
		    size > 0 && size <= INT_PACKET)
			rd->ep_int = p[2];
		else if ((p[3] & 3) == UDI_USB_EP_BULK && (p[2] & 0x80)) {
			rd->ep_in = p[2];
			in = size;
		} else if ((p[3] & 3) == UDI_USB_EP_BULK) {
			rd->ep_out = p[2];
			out = size;
		}
	}
	/* A command and a response fit into a packet of 64 or 512 bytes. */
	if (rd->ep_in == 0 || rd->ep_out == 0 || rd->ep_int == 0 || in != out ||
	    (in != 64 && in != HIGH_PACKET))
		return "endpoints are missing or odd";
	rd->packet = (udi_ubit16_t)in;
	return NULL;
}

static void
di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	const char *why = "no USB device";

	if (st == UDI_OK) {
		rd->di_bound = TRUE;
		rd->intfc = cb->intfc_num;
		why = parse(rd, cb->desc_buf);
		if (why == NULL && cb->max_xfer < CHUNK)
			why = "the bus driver's transfers are too short";
	}
	if (cb->desc_buf != NULL)
		udi_buf_free(cb->desc_buf);
	cb->desc_buf = NULL;
	if (why != NULL) {
		bind_end(rd, why);
		return;
	}
	rd->intfc_cb->op = UDI_USBDI_INTFC_OPEN;
	rd->intfc_cb->alt_setting = 0;
	rd->intfc_cb->result = UDI_USB_OK;
	rd->intfc_cb->flags = 0;
	udi_usbdi_intfc_req(rd->intfc_cb);
}

static void
di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->di_bound = rd->closing = FALSE;
	leave(rd);
}

static void
di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->closing) {
		rd->opened = rd->closing = FALSE;
		leave(rd);
		return;
	}
	if (st != UDI_OK) {
		bind_end(rd, "no pipes");
		return;
	}
	rd->opened = TRUE;
	/* Whoever had the device before may have left something unfinished. */
	own_cancel(rd, S_RESET);
}

/* the bind's allocations, one after the other */
static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->bind_cb->meta_version = UDI_USBDI_VERSION;
	udi_usbdi_bind_req(rd->bind_cb);
}

static void
mem_got(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_buf_path_alloc(path_got, gcb);
}

static void
cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_t chan = rd->di_chan;

	if (new_cb != NULL) {
		new_cb->context = rd;
		if (rd->intfc_cb == NULL)
			rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
		else if (rd->pipe_cb == NULL)
			rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
		else if (rd->copy_gcb == NULL)
			rd->copy_gcb = new_cb;
		else if (rd->poll_gcb == NULL)
			rd->poll_gcb = new_cb;
		else if (rd->ctl_x == NULL)
			rd->ctl_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		else if (rd->out_x == NULL)
			rd->out_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		else if (rd->in_x == NULL)
			rd->in_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		else
			rd->int_x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
	}
	if (rd->intfc_cb == NULL)
		udi_cb_alloc(cb_got, gcb, CB_INTFC, chan);
	else if (rd->pipe_cb == NULL)
		udi_cb_alloc(cb_got, gcb, CB_PIPE, chan);
	else if (rd->poll_gcb == NULL)
		udi_cb_alloc(cb_got, gcb, CB_GCB, UDI_NULL_CHANNEL);
	else if (rd->int_x == NULL)
		udi_cb_alloc(cb_got, gcb, CB_XFER, chan);
	else
		udi_mem_alloc(mem_got, gcb, CHUNK, 0);
}

static void
di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = UDI_GCB(cb);
	rd->di_chan = UDI_GCB(cb)->channel;
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_usbdi_bind_cb_t);
	cb_got(UDI_GCB(cb), NULL);
}

/* ---- enumeration and management ------------------------------------------ */

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running || rd->dead) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attrstr(&cb->attr_list[0], "gio_type", "mtp");
		attrstr(&cb->attr_list[1], "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:		/* there is never a second child */
		if (rd->enum_new != NULL) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
			return;
		}
		rd->enum_new = cb;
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
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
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
	if (e != NULL) {
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	run(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_usbdi_client_ops_t di_ops = {
	di_channel_event_ind, di_bind_ack, di_unbind_ack, di_intfc_ack,
	di_xfer_ack, di_pipe_ack, di_event_ind
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	gio_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_DI, META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&di_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BIND, META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTFC, META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ CB_XFER, META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ CB_PIPE, META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
