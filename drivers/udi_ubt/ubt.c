/*
 * drivers/udi_ubt/ubt.c -- UDI Bluetooth HCI USB transport driver.  One
 * instance per USB interface 0 of class E0 (wireless controller),
 * subclass 01 (RF), protocol 01 (Bluetooth programming interface):
 * Bluetooth Core Specification Vol 4 Part B.
 *
 * Parent: udi_usbd through udi_usbdi (we are its client).
 * Child:  one, through udi_x_bt (we are its provider): the host stack's
 *         HCI layer.
 *
 *   HCI commands   control endpoint, class request bmRequestType 0x20,
 *                  bRequest 0, wValue 0, wIndex 0, data = the packet
 *   HCI events     interrupt IN
 *   ACL data       bulk IN / bulk OUT
 *   SCO data       interface 1, isochronous: NOT SUPPORTED (udi_usbdi
 *                  and udi_usbhc have no isochronous transfers yet), so
 *                  bind_ack has no UDI_X_BT_CAP_SCO and SCO tx_req gets
 *                  UDI_STAT_NOT_SUPPORTED.  Interface 1 is left at its
 *                  alternate setting 0 (no bandwidth) by udi_usbd.
 *   DFU            a vendor firmware-upgrade interface (class FE/01/01)
 *                  on some modules: never touched.
 *
 * Ported from NetBSD sys/dev/usb/ubt.c 1.67 (Iain Hibbert for Itronix;
 * Lennart Augustsson and David Sainty for The NetBSD Foundation): the
 * endpoint discovery on interface 0 (ubt_attach), the command request
 * (ubt_xmit_cmd_start: UT_WRITE_CLASS_DEVICE, wIndex 0), one command and
 * one ACL write on the wire at a time in queue order, CLEAR_HALT on a
 * stalled ACL pipe and carry on (ubt_xmit_acl_complete,
 * ubt_recv_acl_complete).  Different from it: NetBSD hands each
 * completed USB transfer up as one packet; here the two IN pipes are
 * byte streams reassembled by the HCI header's length (first read one
 * wMaxPacketSize, then exactly the rest of the packet), so a device
 * that sends no zero-length packet after an event or ACL packet whose
 * length is a multiple of wMaxPacketSize, or splits a packet over
 * several transfers, still frames correctly.  NetBSD's SCO path
 * (isochronous) and its sysctl/stats are not ported.  The udi_usbdi
 * client and udi_x_bt provider skeleton follows drivers/udi_uhid (this
 * project).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 *
 * Portions derived from NetBSD ubt.c, which carries:
 *
 * Copyright (c) 2006 Itronix Inc.
 * All rights reserved.
 *
 * Written by Iain Hibbert for Itronix Inc.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. The name of Itronix Inc. may not be used to endorse
 *    or promote products derived from this software without specific
 *    prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY ITRONIX INC. ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL ITRONIX INC. BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * Copyright (c) 2002, 2003 The NetBSD Foundation, Inc.
 * All rights reserved.
 *
 * This code is derived from software contributed to The NetBSD Foundation
 * by Lennart Augustsson (lennart@augustsson.net) and
 * David Sainty (dsainty@NetBSD.org).
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
 * TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#define UDI_VERSION 0x101
#ifndef UDI_USBDI_VERSION
#define UDI_USBDI_VERSION 0x091
#endif
#ifndef UDI_X_BT_VERSION
#define UDI_X_BT_VERSION 0x091
#endif
#include <udi.h>
#include <udi_usbdi.h>
#include <udi_x_bt.h>

#define UBT_META_DI		1	/* udi_usbdi: parent */
#define UBT_META_BT		2	/* udi_x_bt: child (we provide) */

#define UBT_OPS_DI		1
#define UBT_OPS_BT		2

#define UBT_CB_DI_BIND		1
#define UBT_CB_DI_INTFC		2
#define UBT_CB_DI_XFER		3
#define UBT_CB_DI_PIPE		4
#define UBT_CB_BT_RX		5
#define UBT_CB_BT_EVENT		6

#define UBT_N_RX		8	/* rx cbs we own */
#define UBT_TXQ			8	/* tx queue per packet type */
#define UBT_WIN_CMD		4	/* tx windows given at bind_ack */
#define UBT_WIN_ACL		UBT_TXQ
#define UBT_ACL_MAX		2048	/* ACL packet, header included
					   (NetBSD: UBT_BUFSIZ_ACL 2047) */
#define UBT_N_ATTR		5	/* child enumeration attributes */
#define UBT_DESC_MAX		512
#define UBT_CMD_TIMEOUT		5000	/* ms; NetBSD USBD_DEFAULT_TIMEOUT */
#define UBT_BACKOFF_NS		100000000UL	/* 100 ms after repeated
						   errors */
#define UBT_FAST_RETRIES	3

/* Core Vol 4 Part B 2.1, USB 2.0 ch. 9 */
#define BT_CLASS		0xE0
#define BT_SUBCLASS		0x01
#define BT_PROTO		0x01
#define DFU_CLASS		0xFE
#define DFU_SUBCLASS		0x01
#define REQ_CLASS_DEVICE_OUT	0x20	/* NetBSD UT_WRITE_CLASS_DEVICE */
#define DESC_INTERFACE		4
#define DESC_ENDPOINT		5

/* HCI packet headers (Core Vol 2 Part E 5.4) */
#define EVT_HDR			2	/* event code, parameter length */
#define ACL_HDR			4	/* handle+flags, data length (LE) */
#define CMD_HDR			3	/* opcode (LE), parameter length */

#ifdef UBT_DEBUG
#define DPRINTF(args) udi_debug_printf args
#else
#define DPRINTF(args) ((void)0)
#endif

/* ---- state ------------------------------------------------------------- */

struct ubt_rdata;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct ubt_rdata *rd;
	udi_ubit32_t	child_ID;
} ubt_chan_t;

/* attach steps */
enum { A_NONE, A_BIND, A_OPEN, A_DONE, A_FAILED };

/* child channel */
enum { C_NONE, C_BINDING, C_BOUND, C_UNBINDING };

/* teardown (UDI_DMGMT_UNBIND) */
enum { T_RUN, T_DRAIN, T_CLOSE, T_UNBIND, T_DONE };

/* pipe operations waiting for the one pipe cb (bit per op and pipe) */
#define P_ABORT_EVT		0x01
#define P_ABORT_ACLIN		0x02
#define P_ABORT_ACLOUT		0x04
#define P_CLEAR_EVT		0x10
#define P_CLEAR_ACLIN		0x20
#define P_CLEAR_ACLOUT		0x40

/*
 * One IN pipe as a byte stream of HCI packets of one type.  Reads are
 * sized so that no read crosses a packet boundary: one wMaxPacketSize
 * while the header is unknown (a packet starts a USB packet), then
 * exactly the rest of the packet.  A read that ends short of what was
 * asked ended its USB transfer, so a packet still incomplete then was
 * truncated by the device: dropped.
 */
typedef struct {
	udi_usbdi_xfer_cb_t *x;
	udi_ubit8_t	type;		/* UDI_X_BT_PKT_EVT / _ACL */
	udi_ubit8_t	ep;
	udi_ubit16_t	mps;
	udi_ubit32_t	hdr;		/* header bytes */
	udi_ubit32_t	max;		/* buffer size */
	udi_ubit8_t	*buf;
	udi_ubit32_t	have;		/* bytes of the packet in buf */
	udi_ubit32_t	want;		/* its whole length, 0 = unknown */
	udi_ubit32_t	skip;		/* oversize packet: bytes to discard */
	udi_ubit32_t	extra;		/* bytes after the held packet: the
					   next packet's start */
	udi_boolean_t	extra_ended;	/* ... and their read ended short */
	udi_ubit32_t	asked;		/* length of the read in flight */
	udi_boolean_t	busy;		/* a read on the wire */
	udi_boolean_t	held;		/* a whole packet waits for an rx cb */
	udi_boolean_t	writing;	/* udi_buf_write in progress */
	udi_boolean_t	timer_busy;	/* backoff timer on x */
	udi_boolean_t	dropped;	/* flag the next rx_ind */
	unsigned	n_err;		/* consecutive errors */
	unsigned	n_err_logged;
	udi_ubit32_t	n_pkts, n_drops;
	udi_ubit32_t	abort_bit, clear_bit;
} ubt_in_t;

typedef struct {
	udi_x_bt_tx_cb_t *q[UBT_TXQ];
	int		head, len;
	udi_x_bt_tx_cb_t *cur;		/* on the wire */
	udi_ubit32_t	n_pkts;
} ubt_txq_t;

typedef struct ubt_rdata {
	udi_init_context_t init_context;

	/* parent (udi_usbdi) */
	udi_cb_t	*bound_cb;	/* parent channel event (BOUND) */
	udi_channel_t	di_chan;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_xfer_cb_t *ctl_x;	/* commands, ep 0 */
	udi_usbdi_xfer_cb_t *out_x;	/* ACL bulk OUT */
	udi_usbdi_pipe_cb_t *pipe_cb;
	int		attach;
	udi_boolean_t	di_bound;	/* usbdi bind_ack was OK */
	udi_boolean_t	opened;		/* interface open */
	udi_boolean_t	gone;		/* the device went away */

	/* the device */
	udi_ubit8_t	intfc, alt;
	udi_ubit8_t	ep_out;
	udi_ubit16_t	mps_out;
	udi_ubit16_t	vid, pid;
	int		sco_alts;	/* interface 1 alternate settings */
	int		dfu_intfc;	/* -1 if none */

	/* IN streams */
	ubt_in_t	evt, acl;
	udi_ubit8_t	evt_buf[UDI_X_BT_EVT_MAX];
	udi_ubit8_t	acl_buf[UBT_ACL_MAX];

	/* OUT */
	ubt_txq_t	cmdq, aclq;
	udi_boolean_t	ctl_busy;
	udi_boolean_t	out_busy;

	/* pipe operations */
	udi_ubit32_t	pipe_want;	/* P_* still to do */
	udi_ubit32_t	pipe_doing;	/* the P_* on the wire, 0 none */

	/* the child */
	int		child;		/* C_* */
	udi_channel_t	child_chan;
	udi_x_bt_bind_cb_t *child_bind;		/* bind_req being answered */
	udi_x_bt_bind_cb_t *child_unbind;	/* waits for cbs to return */
	udi_x_bt_rx_cb_t *rx_free[UBT_N_RX];
	int		n_rx;		/* allocated */
	int		n_rx_free;
	udi_x_bt_event_cb_t *ev_cb;	/* the event cb, NULL while out:
					   kept for GONE (META_CATALOGUE
					   1.4) */
	udi_boolean_t	ev_alloc;	/* ev_cb allocated (ours) */
	udi_boolean_t	gone_pending;	/* GONE owed, the cb was out */
	udi_boolean_t	gone_sent;

	/* RESET */
	udi_x_bt_ctrl_cb_t *reset_cb;	/* in progress */

	/* management */
	udi_mgmt_cb_t	*unbind_mgmt;
	int		teardown;	/* T_* */
	udi_enumerate_cb_t *enum_new;	/* parked NEW */
	int		enum_pos;
} ubt_rdata_t;

static void in_arm(ubt_rdata_t *rd, ubt_in_t *s);
static void in_deliver(ubt_rdata_t *rd, ubt_in_t *s);
static void tx_kick(ubt_rdata_t *rd);
static void pipe_kick(ubt_rdata_t *rd);
static void reset_try(ubt_rdata_t *rd);
static void teardown_step(ubt_rdata_t *rd);
static void child_unbind_try(ubt_rdata_t *rd);

/* ---- helpers ------------------------------------------------------------ */

static udi_ubit16_t
le16(const udi_ubit8_t *p)
{
	return (udi_ubit16_t)(p[0] | (p[1] << 8));
}

static udi_status_t
usb_status(udi_ubit8_t r)
{
	switch (r) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
		return UDI_OK;
	case UDI_USB_TIMEOUT:
		return UDI_STAT_TIMEOUT;
	case UDI_USB_NO_DEVICE:
		return UDI_STAT_NOT_RESPONDING;
	case UDI_USB_ABORTED:
		return UDI_STAT_ABORTED;
	case UDI_USB_NO_RESOURCES:
		return UDI_STAT_RESOURCE_UNAVAIL;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

static void
xfer_free_buf(udi_usbdi_xfer_cb_t *x)
{
	if (x != NULL && x->data_buf != NULL) {
		udi_buf_free(x->data_buf);
		x->data_buf = NULL;
	}
}

/* nothing may start: gone, tearing down, or a RESET draining */
static udi_boolean_t
stopped(ubt_rdata_t *rd)
{
	return rd->gone || rd->teardown != T_RUN || rd->reset_cb != NULL;
}

/* ---- pipe operations (abort, clear halt), one at a time ------------------ */

static void
pipe_want(ubt_rdata_t *rd, udi_ubit32_t bits)
{
	rd->pipe_want |= bits;
	pipe_kick(rd);
}

static void
pipe_kick(ubt_rdata_t *rd)
{
	static const udi_ubit32_t order[] = {
		P_ABORT_EVT, P_ABORT_ACLIN, P_ABORT_ACLOUT,
		P_CLEAR_EVT, P_CLEAR_ACLIN, P_CLEAR_ACLOUT
	};
	udi_usbdi_pipe_cb_t *p = rd->pipe_cb;
	udi_ubit32_t b = 0;
	unsigned i;

	if (rd->pipe_doing != 0 || rd->pipe_want == 0)
		return;
	if (rd->gone || !rd->opened) {
		rd->pipe_want = 0;
		return;
	}
	for (i = 0; i < sizeof order / sizeof order[0]; i++)
		if (rd->pipe_want & order[i]) {
			b = order[i];
			break;
		}
	rd->pipe_want &= ~b;
	/* an abort of a pipe with nothing on it is a no-op: skip it */
	if ((b == P_ABORT_EVT && !rd->evt.busy) ||
	    (b == P_ABORT_ACLIN && !rd->acl.busy) ||
	    (b == P_ABORT_ACLOUT && !rd->out_busy)) {
		pipe_kick(rd);
		return;
	}
	rd->pipe_doing = b;
	p->op = (b & 0x0F) ? UDI_USBDI_PIPE_ABORT : UDI_USBDI_PIPE_CLEAR_HALT;
	p->ep_addr = (b & (P_ABORT_EVT | P_CLEAR_EVT)) ? rd->evt.ep :
		(b & (P_ABORT_ACLIN | P_CLEAR_ACLIN)) ? rd->acl.ep : rd->ep_out;
	p->result = UDI_USB_OK;
	udi_usbdi_pipe_req(p);
}

/* every IN, OUT and pipe operation is idle (the control pipe too) */
static udi_boolean_t
quiet(ubt_rdata_t *rd)
{
	return !rd->evt.busy && !rd->acl.busy && !rd->out_busy &&
		!rd->ctl_busy && rd->pipe_doing == 0 && rd->pipe_want == 0 &&
		!rd->evt.timer_busy && !rd->acl.timer_busy;
}

/* ---- the child: rx cbs, GONE --------------------------------------------- */

static udi_x_bt_rx_cb_t *
rx_take(ubt_rdata_t *rd)
{
	if (rd->n_rx_free == 0)
		return NULL;
	return rd->rx_free[--rd->n_rx_free];
}

static void
rx_give(ubt_rdata_t *rd, udi_x_bt_rx_cb_t *cb)
{
	if (cb->pkt != NULL) {
		udi_buf_free(cb->pkt);
		cb->pkt = NULL;
	}
	if (rd->n_rx_free < UBT_N_RX)
		rd->rx_free[rd->n_rx_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));	/* not ours */
}

/* GONE: the last indication, once, on the event cb kept for it (every
   tx was answered NOT_RESPONDING before: tx_flush) */
static void
send_gone(ubt_rdata_t *rd)
{
	udi_x_bt_event_cb_t *cb = rd->ev_cb;

	if (rd->child != C_BOUND || rd->gone_sent)
		return;
	if (cb == NULL) {
		rd->gone_pending = TRUE;
		return;
	}
	rd->ev_cb = NULL;
	rd->gone_pending = FALSE;
	rd->gone_sent = TRUE;
	cb->event = UDI_X_BT_EV_GONE;
	cb->flags = 0;
	cb->reserved[0] = cb->reserved[1] = 0;
	cb->arg = 0;
	cb->time.sec = cb->time.nsec = 0;	/* unknown (1.6) */
	udi_x_bt_event_ind(cb);
}

/* ---- transmit ------------------------------------------------------------ */

static void
txq_put(ubt_txq_t *q, udi_x_bt_tx_cb_t *cb)
{
	q->q[(q->head + q->len) % UBT_TXQ] = cb;
	q->len++;
}

static udi_x_bt_tx_cb_t *
txq_get(ubt_txq_t *q)
{
	udi_x_bt_tx_cb_t *cb;

	if (q->len == 0)
		return NULL;
	cb = q->q[q->head];
	q->head = (q->head + 1) % UBT_TXQ;
	q->len--;
	return cb;
}

static void
tx_answer(udi_x_bt_tx_cb_t *cb, udi_status_t st)
{
	if (cb->pkt != NULL) {
		udi_buf_free(cb->pkt);
		cb->pkt = NULL;
	}
	udi_x_bt_tx_ack(cb, st);
}

/* fail every queued (not yet on the wire) tx */
static void
tx_flush(ubt_rdata_t *rd, udi_status_t st)
{
	udi_x_bt_tx_cb_t *cb;

	while ((cb = txq_get(&rd->cmdq)) != NULL)
		tx_answer(cb, st);
	while ((cb = txq_get(&rd->aclq)) != NULL)
		tx_answer(cb, st);
}

/* start the next command and the next ACL packet, if their pipes are free */
static void
tx_kick(ubt_rdata_t *rd)
{
	udi_x_bt_tx_cb_t *cb;
	udi_usbdi_xfer_cb_t *x;
	udi_ubit32_t len;

	if (stopped(rd))
		return;
	if (!rd->ctl_busy && (cb = txq_get(&rd->cmdq)) != NULL) {
		/* ubt_xmit_cmd_start */
		x = rd->ctl_x;
		len = (udi_ubit32_t)cb->pkt->buf_size;
		rd->cmdq.cur = cb;
		x->ep_addr = 0;
		x->flags = UDI_USBDI_XFER_SETUP;
		x->result = UDI_USB_OK;
		x->setup[0] = REQ_CLASS_DEVICE_OUT;
		x->setup[1] = 0;
		x->setup[2] = x->setup[3] = 0;		/* wValue */
		x->setup[4] = x->setup[5] = 0;		/* wIndex */
		x->setup[6] = (udi_ubit8_t)len;
		x->setup[7] = (udi_ubit8_t)(len >> 8);
		x->data_buf = cb->pkt;			/* ours till the ack */
		cb->pkt = NULL;
		x->length = len;
		x->actual = 0;
		x->timeout_ms = UBT_CMD_TIMEOUT;
		rd->ctl_busy = TRUE;
		udi_usbdi_xfer_req(x);
	}
	if (!rd->out_busy && rd->pipe_doing != P_CLEAR_ACLOUT &&
	    !(rd->pipe_want & P_CLEAR_ACLOUT) &&
	    (cb = txq_get(&rd->aclq)) != NULL) {
		/* ubt_xmit_acl_start */
		x = rd->out_x;
		len = (udi_ubit32_t)cb->pkt->buf_size;
		rd->aclq.cur = cb;
		x->ep_addr = rd->ep_out;
		x->flags = 0;
		x->result = UDI_USB_OK;
		udi_memset(x->setup, 0, sizeof x->setup);
		x->data_buf = cb->pkt;
		cb->pkt = NULL;
		x->length = len;
		x->actual = 0;
		x->timeout_ms = 0;	/* the controller NAKs while full;
					   RESET and unbind abort */
		rd->out_busy = TRUE;
		udi_usbdi_xfer_req(x);
	}
}

static void
ctl_done(ubt_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_x_bt_tx_cb_t *cb = rd->cmdq.cur;
	udi_ubit8_t r = x->result;

	rd->ctl_busy = FALSE;
	rd->cmdq.cur = NULL;
	xfer_free_buf(x);
	if (r != UDI_USB_OK)
		udi_debug_printf("ubt: HCI command failed (usb result %d)\n",
				 (int)r);
	else
		rd->cmdq.n_pkts++;
	if (cb != NULL)
		tx_answer(cb, usb_status(r));
	if (r == UDI_USB_NO_DEVICE) {
		rd->gone = TRUE;
		tx_flush(rd, UDI_STAT_NOT_RESPONDING);
		send_gone(rd);
	}
	tx_kick(rd);
	reset_try(rd);
	child_unbind_try(rd);
	teardown_step(rd);
}

static void
out_done(ubt_rdata_t *rd, udi_usbdi_xfer_cb_t *x)
{
	udi_x_bt_tx_cb_t *cb = rd->aclq.cur;
	udi_ubit8_t r = x->result;

	rd->out_busy = FALSE;
	rd->aclq.cur = NULL;
	xfer_free_buf(x);
	if (r == UDI_USB_OK)
		rd->aclq.n_pkts++;
	else if (r != UDI_USB_ABORTED && r != UDI_USB_NO_DEVICE)
		udi_debug_printf("ubt: ACL write failed (usb result %d)\n",
				 (int)r);
	if (cb != NULL)
		tx_answer(cb, usb_status(r));
	if (r == UDI_USB_NO_DEVICE) {
		rd->gone = TRUE;
		tx_flush(rd, UDI_STAT_NOT_RESPONDING);
		send_gone(rd);
	} else if (r == UDI_USB_STALL && !stopped(rd)) {
		/* ubt_xmit_acl_complete: clear the stall and go on */
		pipe_want(rd, P_CLEAR_ACLOUT);
	}
	tx_kick(rd);
	reset_try(rd);
	child_unbind_try(rd);
	teardown_step(rd);
}

/* ---- receive ------------------------------------------------------------- */

#define UBT_RESYNC	0xFFFFFFFFUL	/* skip to the next short packet */

static void
in_reset(ubt_in_t *s)
{
	s->have = s->want = s->skip = s->extra = 0;
	s->held = FALSE;
	s->n_err = 0;
}

static void
in_arm(ubt_rdata_t *rd, ubt_in_t *s)
{
	udi_usbdi_xfer_cb_t *x = s->x;
	udi_ubit32_t len;

	if (stopped(rd) || rd->child != C_BOUND || s->busy || s->held ||
	    s->writing || s->timer_busy || (rd->pipe_doing & s->clear_bit) ||
	    (rd->pipe_want & s->clear_bit))
		return;
	if (s->skip > 0)
		len = s->skip > s->max ? s->max : s->skip;
	else if (s->want > 0)
		len = s->want - s->have;
	else
		len = s->mps;
	x->ep_addr = s->ep;
	x->flags = UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK;
	x->result = UDI_USB_OK;
	udi_memset(x->setup, 0, sizeof x->setup);
	x->data_buf = NULL;
	x->length = len;
	x->actual = 0;
	x->timeout_ms = 0;
	s->asked = len;
	s->busy = TRUE;
	udi_usbdi_xfer_req(x);
}

static void
in_backoff_done(udi_cb_t *gcb)
{
	ubt_rdata_t *rd = gcb->context;
	ubt_in_t *s = UDI_MCB(gcb, udi_usbdi_xfer_cb_t) == rd->evt.x ?
		&rd->evt : &rd->acl;

	s->timer_busy = FALSE;
	if (rd->teardown != T_RUN) {
		teardown_step(rd);
		return;
	}
	reset_try(rd);
	in_arm(rd, s);
}

/* the packet in s->buf is whole: length of it */
static udi_ubit32_t
in_hdr_len(ubt_in_t *s)
{
	if (s->type == UDI_X_BT_PKT_EVT)
		return EVT_HDR + s->buf[1];
	return ACL_HDR + le16(s->buf + 2);
}

static void
in_drop(ubt_rdata_t *rd, ubt_in_t *s, const char *why)
{
	s->n_drops++;
	if (s->n_drops <= 4 || (s->n_drops & 255) == 0)
		udi_debug_printf("ubt: %s packet dropped (#%d): %s\n",
				 s->type == UDI_X_BT_PKT_EVT ? "event" : "ACL",
				 (int)s->n_drops, why);
	s->dropped = TRUE;
	s->have = s->want = s->extra = 0;
	(void)rd;
}

/*
 * s->buf holds s->have bytes from the start of a packet: complete?
 * `ended': the last read that added to them ended its USB transfer.
 */
static void
in_parse(ubt_rdata_t *rd, ubt_in_t *s, udi_boolean_t ended)
{
	udi_ubit32_t w, h;

	if (s->want == 0) {
		if (s->have < s->hdr) {
			if (ended)
				in_drop(rd, s, "shorter than its header");
			return;		/* the next read brings the rest */
		}
		s->want = in_hdr_len(s);
		if (s->want > s->max) {
			w = s->want;
			h = s->have;
			in_drop(rd, s, "longer than the transport buffer");
			if (!ended)
				s->skip = w - h;
			return;
		}
	}
	if (s->have >= s->want) {
		/* bytes past it (a device that packs the next packet into
		   the same USB packet) start the next one */
		s->extra = s->have - s->want;
		s->extra_ended = ended;
		s->held = TRUE;
		s->n_pkts++;
		in_deliver(rd, s);
		return;
	}
	if (ended)
		in_drop(rd, s, "truncated by a short USB packet");
}

/*
 * The read that asked s->asked bytes brought n: they are at
 * s->buf + s->have already, or were discarded (s->skip > 0).
 */
static void
in_got(ubt_rdata_t *rd, ubt_in_t *s, udi_ubit32_t n)
{
	udi_boolean_t ended = n < s->asked;	/* its USB transfer ended */

	if (s->skip > 0) {
		s->skip -= n > s->skip ? s->skip : n;
		if (ended)
			s->skip = 0;	/* the device moved on */
		return;
	}
	if (n == 0)
		return;		/* a zero-length packet between packets */
	s->have += n;
	in_parse(rd, s, ended);
}

/* the held packet is gone (up, or dropped): its successor's bytes */
static void
in_next(ubt_rdata_t *rd, ubt_in_t *s)
{
	udi_ubit32_t x = s->extra;

	s->held = FALSE;
	s->extra = 0;
	if (x == 0) {
		s->have = s->want = 0;
		return;
	}
	udi_memmove(s->buf, s->buf + s->want, x);
	s->have = x;
	s->want = 0;
	in_parse(rd, s, s->extra_ended);
}

static void
in_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	ubt_chan_t *ch = gcb->context;
	ubt_rdata_t *rd = ch->rd;
	udi_x_bt_rx_cb_t *cb = UDI_MCB(gcb, udi_x_bt_rx_cb_t);
	ubt_in_t *s = cb->type == UDI_X_BT_PKT_EVT ? &rd->evt : &rd->acl;

	s->writing = FALSE;
	cb->pkt = buf;
	if (rd->child != C_BOUND || rd->gone_sent) {
		rx_give(rd, cb);	/* nobody to give it to */
		s->held = FALSE;
		s->have = s->want = s->extra = 0;
		child_unbind_try(rd);
	} else {
		cb->flags = s->dropped ? UDI_X_BT_RX_DROPPED : 0;
		cb->reserved[0] = cb->reserved[1] = 0;
		cb->time.sec = cb->time.nsec = 0;	/* unknown (1.6) */
		s->dropped = FALSE;
		udi_x_bt_rx_ind(cb);
		if (!s->held || s->writing)
			return;		/* a RESET or unbind ran meanwhile */
		in_next(rd, s);
	}
	reset_try(rd);
	teardown_step(rd);
	in_arm(rd, s);
}

/* hand a whole packet up, if an rx cb is free (else it waits: the pipe
   is not re-armed, so the device NAKs and keeps the rest) */
static void
in_deliver(ubt_rdata_t *rd, ubt_in_t *s)
{
	udi_x_bt_rx_cb_t *cb;

	if (!s->held || s->writing)
		return;
	if (rd->child != C_BOUND || rd->gone_sent) {
		s->held = FALSE;
		s->have = s->want = s->extra = 0;
		return;
	}
	cb = rx_take(rd);
	if (cb == NULL)
		return;
	s->writing = TRUE;
	cb->type = s->type;
	cb->pkt = NULL;
	udi_buf_write(in_written, UDI_GCB(cb), s->buf, s->want, NULL, 0, 0,
		      rd->buf_path);
}

static void
in_done(ubt_rdata_t *rd, ubt_in_t *s, udi_usbdi_xfer_cb_t *x)
{
	udi_ubit8_t r = x->result;
	udi_ubit32_t n = 0;

	s->busy = FALSE;
	if (r == UDI_USB_OK || r == UDI_USB_SHORT) {
		if (x->data_buf != NULL) {
			n = x->actual;
			if (n > x->data_buf->buf_size)
				n = (udi_ubit32_t)x->data_buf->buf_size;
		}
		if (n > s->asked)
			n = s->asked;
		/* in_arm sized the read to fit: have + asked <= max */
		if (s->skip == 0 && n > 0)
			udi_buf_read(x->data_buf, 0, n, s->buf + s->have);
		s->n_err = 0;
	}
	/*
	 * Free it before in_got: a whole packet goes up through
	 * udi_buf_write, whose callback may run at once and re-arm the
	 * pipe on this same cb.
	 */
	xfer_free_buf(x);
	if (r == UDI_USB_OK || r == UDI_USB_SHORT)
		in_got(rd, s, n);
	if (r == UDI_USB_NO_DEVICE) {
		rd->gone = TRUE;
		tx_flush(rd, UDI_STAT_NOT_RESPONDING);
		send_gone(rd);
		reset_try(rd);
		child_unbind_try(rd);
		teardown_step(rd);
		return;
	}
	if (stopped(rd)) {
		reset_try(rd);
		teardown_step(rd);
		return;
	}
	switch (r) {
	case UDI_USB_OK:
	case UDI_USB_SHORT:
		in_arm(rd, s);
		return;
	case UDI_USB_STALL:
		/* ubt_recv_acl_complete: clear the stall, start again */
		if (s->have > 0 || s->skip > 0)
			in_drop(rd, s, "pipe stalled");
		s->skip = 0;
		pipe_want(rd, s->clear_bit);
		return;
	default:
		/* transient (or an abort we did not ask for): retry */
		if (s->have > 0 || s->skip > 0)
			in_drop(rd, s, "USB error");
		s->skip = 0;
		if (s->n_err_logged < 4 || (s->n_err_logged & 255) == 0)
			udi_debug_printf("ubt: %s IN failed (usb result %d)\n",
					 s->type == UDI_X_BT_PKT_EVT ? "event" :
					 "ACL", (int)r);
		s->n_err_logged++;
		if (++s->n_err <= UBT_FAST_RETRIES) {
			in_arm(rd, s);
		} else {
			udi_time_t t;

			t.seconds = 0;
			t.nanoseconds = UBT_BACKOFF_NS;
			s->timer_busy = TRUE;
			udi_timer_start(in_backoff_done, UDI_GCB(s->x), t);
		}
		return;
	}
}

/* ---- RESET (udi_x_bt ctrl) ---------------------------------------------- */

/*
 * The RESET in progress finishes once the IN pipes and the ACL OUT pipe
 * are aborted (pipe_kick) and the control pipe's command is back.  Then
 * partial packets are forgotten and reception starts again.
 */
static void
reset_try(ubt_rdata_t *rd)
{
	udi_x_bt_ctrl_cb_t *c = rd->reset_cb;

	if (c == NULL || !quiet(rd) || rd->evt.writing || rd->acl.writing)
		return;
	rd->reset_cb = NULL;
	in_reset(&rd->evt);
	in_reset(&rd->acl);
	rd->evt.skip = rd->acl.skip = 0;
	rd->evt.dropped = rd->acl.dropped = FALSE;
	udi_x_bt_ctrl_ack(c, rd->gone ? UDI_STAT_NOT_RESPONDING :
			  rd->teardown != T_RUN || rd->child == C_UNBINDING ?
			  UDI_STAT_TERMINATED : UDI_OK);
	child_unbind_try(rd);
	if (rd->teardown != T_RUN) {
		teardown_step(rd);
		return;
	}
	in_arm(rd, &rd->evt);
	in_arm(rd, &rd->acl);
	tx_kick(rd);
}

/* ---- udi_x_bt provider ops (child channel) ------------------------------ */

static void
ubt_bt_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void ev_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
rx_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ubt_chan_t *ch = gcb->context;
	ubt_rdata_t *rd = ch->rd;
	udi_x_bt_bind_cb_t *b = UDI_MCB(gcb, udi_x_bt_bind_cb_t);

	if (new_cb != NULL) {
		new_cb->context = ch;
		UDI_MCB(new_cb, udi_x_bt_rx_cb_t)->pkt = NULL;
		rd->rx_free[rd->n_rx_free++] = UDI_MCB(new_cb,
						       udi_x_bt_rx_cb_t);
		rd->n_rx++;
	}
	if (rd->n_rx < UBT_N_RX) {
		udi_cb_alloc(rx_got, gcb, UBT_CB_BT_RX, rd->child_chan);
		return;
	}
	if (!rd->ev_alloc) {
		udi_cb_alloc(ev_got, gcb, UBT_CB_BT_EVENT, rd->child_chan);
		return;
	}
	rd->child_bind = NULL;
	b->meta_version = UDI_X_BT_VERSION_CURRENT;
	b->max_req = 1;			/* one RESET at a time */
	b->n_ind = UBT_N_RX + 1;	/* rx cbs + the event cb */
	b->instance_flags = UDI_X_INST_REMOVABLE;	/* USB: GONE */
	b->transport = UDI_X_BT_TRANSPORT_USB;
	b->caps = UDI_X_BT_CAP_ACL;	/* no SCO: no isochronous USB yet;
					   no ISO: reassembly of the ISO
					   header not ported (B1) */
	b->n_tx_cmd = UBT_WIN_CMD;
	b->n_tx_acl = UBT_WIN_ACL;
	b->n_tx_sco = 0;
	b->n_tx_iso = 0;
	b->n_rx = UBT_N_RX;
	b->reserved0 = 0;
	b->max_acl = UBT_ACL_MAX;
	b->max_sco = 0;
	b->max_iso = 0;
	b->vendor_id = rd->vid;
	b->product_id = rd->pid;
	b->reserved1 = 0;
	b->quirks = 0;			/* no vendor setup (BT_DESIGN §6) */
	rd->gone_pending = FALSE;
	rd->gone_sent = FALSE;
	in_reset(&rd->evt);
	in_reset(&rd->acl);
	/* a read still out from before (a client that unbound and bound
	   again) may end mid-packet: discard up to a short packet */
	if (rd->evt.busy)
		rd->evt.skip = UBT_RESYNC;
	if (rd->acl.busy)
		rd->acl.skip = UBT_RESYNC;
	rd->evt.dropped = rd->acl.dropped = FALSE;
	rd->child = C_BOUND;
	udi_debug_printf("ubt: %04x:%04x bound to its HCI client\n",
			 (int)rd->vid, (int)rd->pid);
	udi_x_bt_bind_ack(b, UDI_OK);
	if (rd->gone) {
		send_gone(rd);
		return;
	}
	in_arm(rd, &rd->evt);
	in_arm(rd, &rd->acl);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ubt_chan_t *ch = gcb->context;
	ubt_rdata_t *rd = ch->rd;

	new_cb->context = ch;
	rd->ev_cb = UDI_MCB(new_cb, udi_x_bt_event_cb_t);
	rd->ev_alloc = TRUE;
	rx_got(gcb, NULL);
}

static void
ubt_bt_bind_req(udi_x_bt_bind_cb_t *cb)
{
	ubt_chan_t *ch = UDI_GCB(cb)->context;
	ubt_rdata_t *rd = ch->rd;

	if (cb->meta_version != UDI_X_BT_VERSION_CURRENT) {
		udi_debug_printf("ubt: client speaks udi_x_bt 0x%x, not "
				 "0x%x\n", (int)cb->meta_version,
				 UDI_X_BT_VERSION_CURRENT);
		udi_x_bt_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->child != C_NONE || rd->attach != A_DONE || rd->gone ||
	    rd->teardown != T_RUN || ch->child_ID != 0) {
		udi_x_bt_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_BINDING;
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_bind = cb;
	rx_got(UDI_GCB(cb), NULL);
}

/*
 * The client's unbind completes when every rx cb is back with us, every
 * tx_req it sent has been answered and a RESET it asked for is done.
 */
static void
child_unbind_try(ubt_rdata_t *rd)
{
	udi_x_bt_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->n_rx_free < rd->n_rx ||
	    (rd->ev_alloc && rd->ev_cb == NULL) ||
	    rd->cmdq.cur != NULL || rd->aclq.cur != NULL ||
	    rd->cmdq.len > 0 || rd->aclq.len > 0 || rd->reset_cb != NULL)
		return;
	rd->child_unbind = NULL;
	while (rd->n_rx_free > 0)
		udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
	rd->n_rx = 0;
	if (rd->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(rd->ev_cb));
		rd->ev_cb = NULL;
	}
	rd->ev_alloc = FALSE;
	rd->child = C_NONE;
	udi_x_bt_unbind_ack(cb);
	if (rd->teardown != T_RUN)
		teardown_step(rd);
}

static void
ubt_bt_unbind_req(udi_x_bt_bind_cb_t *cb)
{
	ubt_chan_t *ch = UDI_GCB(cb)->context;
	ubt_rdata_t *rd = ch->rd;

	if (rd->child != C_BOUND) {
		udi_x_bt_unbind_ack(cb);
		return;
	}
	udi_debug_printf("ubt: HCI client unbinds\n");
	rd->child = C_UNBINDING;
	rd->child_unbind = cb;
	tx_flush(rd, UDI_STAT_TERMINATED);
	/* a packet waiting for an rx cb: nobody wants it now */
	in_deliver(rd, &rd->evt);
	in_deliver(rd, &rd->acl);
	child_unbind_try(rd);
}

static void
ubt_bt_ctrl_req(udi_x_bt_ctrl_cb_t *cb)
{
	ubt_chan_t *ch = UDI_GCB(cb)->context;
	ubt_rdata_t *rd = ch->rd;

	if (cb->op != UDI_X_BT_CTRL_RESET) {
		/* RESET_DEVICE: udi_usbdi's RESET_DEVICE is not implemented
		   by udi_usbd yet; SCO: no isochronous transfers */
		udi_x_bt_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->gone) {
		udi_x_bt_ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->child != C_BOUND || rd->teardown != T_RUN) {
		udi_x_bt_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->reset_cb != NULL) {
		udi_x_bt_ctrl_ack(cb, UDI_STAT_BUSY);
		return;
	}
	DPRINTF(("ubt: transport reset\n"));
	rd->reset_cb = cb;
	tx_flush(rd, UDI_STAT_ABORTED);
	if (rd->evt.timer_busy) {
		udi_timer_cancel(UDI_GCB(rd->evt.x));
		rd->evt.timer_busy = FALSE;
	}
	if (rd->acl.timer_busy) {
		udi_timer_cancel(UDI_GCB(rd->acl.x));
		rd->acl.timer_busy = FALSE;
	}
	pipe_want(rd, P_ABORT_EVT | P_ABORT_ACLIN | P_ABORT_ACLOUT);
	reset_try(rd);
}

static void
ubt_bt_tx_req(udi_x_bt_tx_cb_t *cb)
{
	ubt_chan_t *ch = UDI_GCB(cb)->context;
	ubt_rdata_t *rd = ch->rd;
	udi_ubit8_t h[ACL_HDR];
	udi_size_t len = cb->pkt != NULL ? cb->pkt->buf_size : 0;
	ubt_txq_t *q;
	int win;

	if (cb->type == UDI_X_BT_PKT_SCO) {
		tx_answer(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->type == UDI_X_BT_PKT_ISO) {
		tx_answer(cb, UDI_STAT_NOT_SUPPORTED);	/* no CAP_ISO */
		return;
	}
	if (cb->type != UDI_X_BT_PKT_CMD && cb->type != UDI_X_BT_PKT_ACL) {
		tx_answer(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (rd->gone) {
		tx_answer(cb, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (rd->child != C_BOUND || rd->teardown != T_RUN) {
		tx_answer(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	if (rd->reset_cb != NULL) {
		tx_answer(cb, UDI_STAT_ABORTED);
		return;
	}
	/* a whole packet, whose header agrees with its length */
	if (cb->type == UDI_X_BT_PKT_CMD) {
		if (len < CMD_HDR || len > UDI_X_BT_CMD_MAX) {
			tx_answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_buf_read(cb->pkt, 0, CMD_HDR, h);
		if (len != (udi_size_t)CMD_HDR + h[2]) {
			tx_answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		q = &rd->cmdq;
		win = UBT_WIN_CMD;
	} else {
		if (len < ACL_HDR || len > UBT_ACL_MAX) {
			tx_answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_buf_read(cb->pkt, 0, ACL_HDR, h);
		if (len != (udi_size_t)ACL_HDR + le16(h + 2)) {
			tx_answer(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		q = &rd->aclq;
		win = UBT_WIN_ACL;
	}
	if (q->len + (q->cur != NULL ? 1 : 0) >= win || q->len == UBT_TXQ) {
		tx_answer(cb, UDI_STAT_BUSY);
		return;
	}
	txq_put(q, cb);
	tx_kick(rd);
}

static void
ubt_bt_event_res(udi_x_bt_event_cb_t *cb)
{
	ubt_chan_t *ch = UDI_GCB(cb)->context;
	ubt_rdata_t *rd = ch->rd;

	rd->ev_cb = cb;
	if (rd->child == C_UNBINDING) {
		child_unbind_try(rd);
		return;
	}
	if (rd->gone_pending)
		send_gone(rd);
}

static void
ubt_bt_rx_res(udi_x_bt_rx_cb_t *cb)
{
	ubt_chan_t *ch = UDI_GCB(cb)->context;
	ubt_rdata_t *rd = ch->rd;

	rx_give(rd, cb);
	if (rd->child == C_UNBINDING) {
		child_unbind_try(rd);
		return;
	}
	if (rd->gone_sent)
		return;
	/* a whole packet waited for this cb */
	in_deliver(rd, &rd->evt);
	in_deliver(rd, &rd->acl);
}

/* ---- attach ---------------------------------------------------------------- */

static void
attach_fail(ubt_rdata_t *rd, const char *why)
{
	udi_debug_printf("ubt: attach failed: %s\n", why);
	rd->attach = A_FAILED;
	udi_channel_event_complete(UDI_MCB(rd->bound_cb,
				   udi_channel_event_cb_t),
				   UDI_STAT_CANNOT_BIND);
	rd->bound_cb = NULL;
}

/*
 * Interface 0 (our bind's interface and alt) must have the three
 * endpoints of Core Vol 4 Part B 2.1: interrupt IN (events), bulk IN
 * and bulk OUT (ACL).  The rest of the configuration is looked at only
 * to log what is not driven: the SCO interface's alternate settings and
 * a DFU interface.
 */
static int
parse_desc(ubt_rdata_t *rd, udi_buf_t *buf)
{
	udi_ubit8_t d[UBT_DESC_MAX];
	udi_size_t len = buf != NULL ? buf->buf_size : 0;
	udi_size_t o;
	int in_ours = 0, ok_class = 0;

	if (len > sizeof d)
		len = sizeof d;
	if (len < 18)
		return 0;
	udi_buf_read(buf, 0, len, d);
	rd->vid = le16(d + 8);
	rd->pid = le16(d + 10);
	rd->evt.ep = rd->acl.ep = rd->ep_out = 0;
	rd->sco_alts = 0;
	rd->dfu_intfc = -1;
	for (o = 18; o + 2 <= len && d[o] >= 2 && o + d[o] <= len;
	     o += d[o]) {
		if (d[o + 1] == DESC_INTERFACE && d[o] >= 9) {
			in_ours = d[o + 2] == rd->intfc && d[o + 3] == rd->alt;
			if (in_ours)
				ok_class = d[o + 5] == BT_CLASS &&
					d[o + 6] == BT_SUBCLASS &&
					d[o + 7] == BT_PROTO;
			else if (d[o + 2] == rd->intfc + 1 &&
				 d[o + 5] == BT_CLASS)
				rd->sco_alts++;
			else if (d[o + 5] == DFU_CLASS &&
				 d[o + 6] == DFU_SUBCLASS)
				rd->dfu_intfc = d[o + 2];
		} else if (in_ours && d[o + 1] == DESC_ENDPOINT && d[o] >= 7) {
			udi_ubit8_t a = d[o + 2], t = (udi_ubit8_t)(d[o + 3] & 3);
			udi_ubit16_t m = (udi_ubit16_t)(le16(d + o + 4) & 0x7FF);

			/* ubt_attach's endpoint loop */
			if ((a & 0x80) && t == UDI_USB_EP_INTR &&
			    rd->evt.ep == 0) {
				rd->evt.ep = a;
				rd->evt.mps = m;
			} else if ((a & 0x80) && t == UDI_USB_EP_BULK &&
				   rd->acl.ep == 0) {
				rd->acl.ep = a;
				rd->acl.mps = m;
			} else if (!(a & 0x80) && t == UDI_USB_EP_BULK &&
				   rd->ep_out == 0) {
				rd->ep_out = a;
				rd->mps_out = m;
			}
		}
	}
	if (!ok_class) {
		udi_debug_printf("ubt: interface %d is not E0/01/01\n",
				 (int)rd->intfc);
		return 0;
	}
	if (rd->evt.ep == 0 || rd->acl.ep == 0 || rd->ep_out == 0 ||
	    rd->evt.mps == 0 || rd->acl.mps == 0 || rd->mps_out == 0) {
		udi_debug_printf("ubt: missing %s endpoint on interface %d\n",
				 rd->evt.ep == 0 ? "INTERRUPT" :
				 rd->acl.ep == 0 ? "BULK IN" : "BULK OUT",
				 (int)rd->intfc);
		return 0;
	}
	/* the first read of a packet holds its whole header */
	if (rd->evt.mps < EVT_HDR || rd->acl.mps < ACL_HDR ||
	    rd->evt.mps > rd->evt.max || rd->acl.mps > rd->acl.max)
		return 0;
	return 1;
}

static void
attach_done(ubt_rdata_t *rd)
{
	rd->attach = A_DONE;
	udi_debug_printf("ubt: Bluetooth HCI %04x:%04x interface %d: "
			 "events 0x%02x (%d), ACL in 0x%02x (%d) out 0x%02x "
			 "(%d)\n", (int)rd->vid, (int)rd->pid, (int)rd->intfc,
			 (int)rd->evt.ep, (int)rd->evt.mps, (int)rd->acl.ep,
			 (int)rd->acl.mps, (int)rd->ep_out, (int)rd->mps_out);
	if (rd->sco_alts > 0)
		udi_debug_printf("ubt: SCO interface %d (%d alternate "
				 "settings) not driven: no isochronous "
				 "transfers; ACL only\n", (int)rd->intfc + 1,
				 rd->sco_alts);
	if (rd->dfu_intfc >= 0)
		udi_debug_printf("ubt: DFU interface %d left alone\n",
				 rd->dfu_intfc);
	udi_channel_event_complete(UDI_MCB(rd->bound_cb,
				   udi_channel_event_cb_t), UDI_OK);
	rd->bound_cb = NULL;
}

/* ---- udi_usbdi client ops (parent channel) ------------------------------- */

static void alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb);
static void path_got(udi_cb_t *gcb, udi_buf_path_t path);

static void
alloc_step(ubt_rdata_t *rd, udi_cb_t *gcb)
{
	if (rd->intfc_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UBT_CB_DI_INTFC, rd->di_chan);
	else if (rd->evt.x == NULL || rd->acl.x == NULL ||
		 rd->ctl_x == NULL || rd->out_x == NULL)
		udi_cb_alloc(alloc_next, gcb, UBT_CB_DI_XFER, rd->di_chan);
	else if (rd->pipe_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, UBT_CB_DI_PIPE, rd->di_chan);
	else if (!rd->have_path)
		udi_buf_path_alloc(path_got, gcb);
	else {
		rd->attach = A_BIND;
		rd->bind_cb->meta_version = UDI_USBDI_VERSION;
		udi_usbdi_bind_req(rd->bind_cb);
	}
}

static void
alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ubt_rdata_t *rd = gcb->context;
	udi_usbdi_xfer_cb_t *x = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);

	new_cb->context = rd;
	if (rd->intfc_cb == NULL) {
		rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
	} else if (rd->evt.x == NULL) {
		x->data_buf = NULL;
		rd->evt.x = x;
	} else if (rd->acl.x == NULL) {
		x->data_buf = NULL;
		rd->acl.x = x;
	} else if (rd->ctl_x == NULL) {
		x->data_buf = NULL;
		rd->ctl_x = x;
	} else if (rd->out_x == NULL) {
		x->data_buf = NULL;
		rd->out_x = x;
	} else
		rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
	alloc_step(rd, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	ubt_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	alloc_step(rd, gcb);
}

static void
ubt_di_channel_event_ind(udi_channel_event_cb_t *cb)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->bound_cb = UDI_GCB(cb);
		rd->di_chan = UDI_GCB(cb)->channel;
		rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
				      udi_usbdi_bind_cb_t);
		rd->evt.type = UDI_X_BT_PKT_EVT;
		rd->evt.hdr = EVT_HDR;
		rd->evt.buf = rd->evt_buf;
		rd->evt.max = sizeof rd->evt_buf;
		rd->evt.abort_bit = P_ABORT_EVT;
		rd->evt.clear_bit = P_CLEAR_EVT;
		rd->acl.type = UDI_X_BT_PKT_ACL;
		rd->acl.hdr = ACL_HDR;
		rd->acl.buf = rd->acl_buf;
		rd->acl.max = sizeof rd->acl_buf;
		rd->acl.abort_bit = P_ABORT_ACLIN;
		rd->acl.clear_bit = P_CLEAR_ACLIN;
		alloc_step(rd, UDI_GCB(cb));
		return;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
}

static void
ubt_di_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;
	int ok;

	if (st != UDI_OK) {
		if (cb->desc_buf != NULL) {
			udi_buf_free(cb->desc_buf);
			cb->desc_buf = NULL;
		}
		attach_fail(rd, "usbdi bind");
		return;
	}
	rd->di_bound = TRUE;
	rd->intfc = cb->intfc_num;
	rd->alt = cb->alt_setting;
	ok = parse_desc(rd, cb->desc_buf);
	if (cb->desc_buf != NULL) {
		udi_buf_free(cb->desc_buf);
		cb->desc_buf = NULL;
	}
	if (!ok) {
		attach_fail(rd, "not a Bluetooth HCI interface");
		return;
	}
	rd->attach = A_OPEN;
	rd->intfc_cb->op = UDI_USBDI_INTFC_OPEN;
	rd->intfc_cb->alt_setting = rd->alt;
	rd->intfc_cb->result = UDI_USB_OK;
	udi_usbdi_intfc_req(rd->intfc_cb);
}

static void
ubt_di_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;

	rd->di_bound = FALSE;
	if (rd->teardown == T_UNBIND) {
		rd->teardown = T_DONE;
		teardown_step(rd);
	}
}

static void
ubt_di_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	rd->intfc_cb = cb;
	if (rd->teardown == T_CLOSE) {
		rd->opened = FALSE;
		rd->teardown = T_UNBIND;
		teardown_step(rd);
		return;
	}
	if (rd->attach != A_OPEN)
		return;
	if (cb->result != UDI_USB_OK) {
		if (cb->result == UDI_USB_NO_DEVICE)
			rd->gone = TRUE;
		attach_fail(rd, "interface open");
		return;
	}
	rd->opened = TRUE;
	if (rd->gone) {
		attach_fail(rd, "device gone");
		return;
	}
	attach_done(rd);
}

static void
ubt_di_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t st)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;

	(void)st;	/* the USB detail is in cb->result */
	/* the env may hand an ack back on another cb: match by endpoint */
	if (cb->ep_addr == 0) {
		rd->ctl_x = cb;
		ctl_done(rd, cb);
	} else if (cb->ep_addr == rd->ep_out) {
		rd->out_x = cb;
		out_done(rd, cb);
	} else if (cb->ep_addr == rd->evt.ep) {
		rd->evt.x = cb;
		in_done(rd, &rd->evt, cb);
	} else {
		rd->acl.x = cb;
		in_done(rd, &rd->acl, cb);
	}
}

static void
ubt_di_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit32_t b = rd->pipe_doing;

	(void)st;	/* the USB detail is in cb->result */
	rd->pipe_cb = cb;
	rd->pipe_doing = 0;
	if (cb->result == UDI_USB_NO_DEVICE) {
		rd->gone = TRUE;
		rd->pipe_want = 0;
		tx_flush(rd, UDI_STAT_NOT_RESPONDING);
		send_gone(rd);
	} else if (cb->result != UDI_USB_OK) {
		udi_debug_printf("ubt: %s of endpoint 0x%02x failed (usb "
				 "result %d)\n", (b & 0x0F) ? "abort" :
				 "clear halt", (int)cb->ep_addr,
				 (int)cb->result);
	}
	pipe_kick(rd);
	reset_try(rd);
	child_unbind_try(rd);
	if (rd->teardown != T_RUN) {
		teardown_step(rd);
		return;
	}
	if (b == P_CLEAR_EVT)
		in_arm(rd, &rd->evt);
	else if (b == P_CLEAR_ACLIN)
		in_arm(rd, &rd->acl);
	else if (b == P_CLEAR_ACLOUT)
		tx_kick(rd);
}

static void
ubt_di_event_ind(udi_usbdi_event_cb_t *cb)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event == UDI_USBDI_EV_DETACHED && !rd->gone) {
		udi_debug_printf("ubt: device gone\n");
		rd->gone = TRUE;
		tx_flush(rd, UDI_STAT_NOT_RESPONDING);
		send_gone(rd);
	}
	udi_usbdi_event_res(cb);
}

/* ---- teardown -------------------------------------------------------------- *
 *
 * UDI_DMGMT_UNBIND: abort the pipes, let every request in flight finish,
 * close the interface, unbind from udi_usbdi, free what we own, then ack.
 */
static void
teardown_step(ubt_rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	ubt_in_t *s;
	int i;

	switch (rd->teardown) {
	case T_RUN:
		return;
	case T_DRAIN:
		for (i = 0; i < 2; i++) {
			s = i == 0 ? &rd->evt : &rd->acl;
			if (s->timer_busy) {
				udi_timer_cancel(UDI_GCB(s->x));
				s->timer_busy = FALSE;
			}
		}
		if (!quiet(rd) || rd->evt.writing || rd->acl.writing ||
		    rd->child_unbind != NULL || rd->reset_cb != NULL)
			return;
		if (rd->opened) {
			rd->teardown = T_CLOSE;
			rd->intfc_cb->op = UDI_USBDI_INTFC_CLOSE;
			rd->intfc_cb->alt_setting = rd->alt;
			rd->intfc_cb->result = UDI_USB_OK;
			udi_usbdi_intfc_req(rd->intfc_cb);
			return;
		}
		rd->teardown = T_UNBIND;
		/* FALLTHROUGH */
	case T_UNBIND:
		if (rd->di_bound) {
			udi_usbdi_unbind_req(rd->bind_cb);
			return;
		}
		rd->teardown = T_DONE;
		/* FALLTHROUGH */
	case T_DONE:
		if (rd->unbind_mgmt == NULL)
			return;
		while (rd->n_rx_free > 0)
			udi_cb_free(UDI_GCB(rd->rx_free[--rd->n_rx_free]));
		rd->n_rx = 0;
		for (i = 0; i < 4; i++) {
			udi_usbdi_xfer_cb_t **xp = i == 0 ? &rd->evt.x :
				i == 1 ? &rd->acl.x : i == 2 ? &rd->ctl_x :
				&rd->out_x;

			if (*xp != NULL) {
				xfer_free_buf(*xp);
				udi_cb_free(UDI_GCB(*xp));
				*xp = NULL;
			}
		}
		if (rd->intfc_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->intfc_cb));
			rd->intfc_cb = NULL;
		}
		if (rd->pipe_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->pipe_cb));
			rd->pipe_cb = NULL;
		}
		if (rd->bind_cb != NULL) {
			udi_cb_free(UDI_GCB(rd->bind_cb));
			rd->bind_cb = NULL;
		}
		if (rd->have_path) {
			udi_buf_path_free(rd->buf_path);
			rd->have_path = FALSE;
		}
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		udi_debug_printf("ubt: unbound (cmd %d, acl out %d, events "
				 "%d, acl in %d, dropped %d/%d)\n",
				 (int)rd->cmdq.n_pkts, (int)rd->aclq.n_pkts,
				 (int)rd->evt.n_pkts, (int)rd->acl.n_pkts,
				 (int)rd->evt.n_drops, (int)rd->acl.n_drops);
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

/* ---- enumeration: one child, the HCI ------------------------------------- */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t v)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, v);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attrstr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
child_attrs(ubt_rdata_t *rd, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;
	char s[16];

	attr32(a++, "bt_transport", UDI_X_BT_TRANSPORT_USB);
	attr32(a++, "usb_vendor_id", rd->vid);
	attr32(a++, "usb_product_id", rd->pid);
	udi_snprintf(s, sizeof s, "%04x:%04x", (int)rd->vid, (int)rd->pid);
	attrstr(a++, "identifier", s);
	attrstr(a++, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
}

static void
ubt_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_pos == 0 && rd->attach == A_DONE && !rd->gone &&
		    rd->teardown == T_RUN) {
			rd->enum_pos = 1;
			child_attrs(rd, cb);
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, UBT_OPS_BT);
			return;
		}
		rd->enum_pos = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* the one child never changes: park it */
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

/* ---- management ------------------------------------------------------------ */

static void
ubt_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
ubt_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	ubt_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->teardown != T_RUN) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("ubt: unbind\n");
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	rd->teardown = T_DRAIN;
	tx_flush(rd, UDI_STAT_TERMINATED);
	pipe_want(rd, P_ABORT_EVT | P_ABORT_ACLIN | P_ABORT_ACLOUT);
	teardown_step(rd);
}

static void
ubt_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t ubt_mgmt_ops = {
	ubt_usage_ind,
	ubt_enumerate_req,
	ubt_devmgmt_req,
	ubt_final_cleanup_req
};

static udi_usbdi_client_ops_t ubt_di_ops = {
	ubt_di_channel_event_ind,
	ubt_di_bind_ack,
	ubt_di_unbind_ack,
	ubt_di_intfc_ack,
	ubt_di_xfer_ack,
	ubt_di_pipe_ack,
	ubt_di_event_ind
};

static udi_x_bt_provider_ops_t ubt_bt_ops = {
	ubt_bt_channel_event_ind,
	ubt_bt_bind_req,
	ubt_bt_unbind_req,
	ubt_bt_ctrl_req,
	ubt_bt_tx_req,
	ubt_bt_rx_res,
	ubt_bt_event_res
};

static udi_ubit8_t ubt_flags[8] = { 0 };

static udi_primary_init_t ubt_primary_init = {
	&ubt_mgmt_ops,
	ubt_flags,
	0,			/* mgmt scratch */
	UBT_N_ATTR,		/* enumeration attr list length */
	sizeof (ubt_rdata_t),
	0,
	0
};

static udi_ops_init_t ubt_ops_init_list[] = {
	{ UBT_OPS_DI, UBT_META_DI, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ubt_di_ops, ubt_flags },
	{ UBT_OPS_BT, UBT_META_BT, UDI_X_BT_PROVIDER_OPS_NUM,
	  sizeof (ubt_chan_t),
	  (udi_ops_vector_t *)&ubt_bt_ops, ubt_flags },
	{ 0 }
};

static udi_cb_init_t ubt_cb_init_list[] = {
	{ UBT_CB_DI_BIND, UBT_META_DI, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ UBT_CB_DI_INTFC, UBT_META_DI, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ UBT_CB_DI_XFER, UBT_META_DI, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ UBT_CB_DI_PIPE, UBT_META_DI, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ UBT_CB_BT_RX, UBT_META_BT, UDI_X_BT_RX_CB_NUM, 0, 0, NULL },
	{ UBT_CB_BT_EVENT, UBT_META_BT, UDI_X_BT_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&ubt_primary_init,
	NULL,
	ubt_ops_init_list,
	ubt_cb_init_list,
	NULL,
	NULL
};
