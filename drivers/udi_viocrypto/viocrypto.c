/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_viocrypto/viocrypto.c -- UDI driver for the virtio crypto
 * device (OASIS VIRTIO 1.2 section 5.9) over virtio-PCI, a udi_gio provider
 * (viocrypto_gio.h). The transport, initialisation and virtqueues are the
 * shared library in drivers/virtio. Strict ISO C90, one region.
 *
 * Scope: AES-CBC in sessions, one data queue. Without the feature
 * VIRTIO_CRYPTO_F_REVISION_1, which is not negotiated, every request has a
 * header of 72 bytes, whatever the operation.
 *
 * CRYPT requests run in VC_NSLOT slots, each with its own DMA pages. OPEN,
 * CLOSE and INFO go one at a time through `ctl', which owns the control
 * queue. Data is copied, so a client that leaves gets its requests back at
 * once, while the device finishes what it has.
 *
 * There is no way to cancel a request. One that takes too long is given
 * back to the client, but its slot, or `ctl', remains in use until the
 * device answers. If it does, the driver is as good as new.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>

#include "../virtio/virtio.h"
#include "viocrypto_gio.h"

/* ---- indices (udiprops.txt) ------------------------------------------- */

#define VC_META_BUS	1
#define VC_META_GIO	2

#define VC_OPS_DEV	1
#define VC_OPS_GIO	2
#define VC_OPS_INTR	3

#define VC_CB_BUS_BIND		1
#define VC_CB_INTR_ATTACH	2
#define VC_CB_INTR_EVENT	3
#define VC_CB_INTR_DETACH	4
#define VC_CB_GCB		5

/* ---- the device (section 5.9) ------------------------------------------ */

#define VIRTIO_ID_CRYPTO	20

/* The control queue comes after the data queues. The driver takes devices
 * with one data queue only. */
#define VC_VQ_DATA		0
#define VC_VQ_CTL		1
#define VC_NVQ			2

/* device configuration, le32 words */
#define VC_CFG_STATUS		0
#define  VC_S_HW_READY		1
#define VC_CFG_DATAQUEUES	4
#define VC_CFG_SERVICES		8
#define  VC_SERVICE_CIPHER	0	/* bit number */
#define VC_CFG_CIPHERS		12	/* bits 0-31 */
#define VC_CFG_MAX_KEY		36	/* cipher key bytes */
#define VC_CFG_MAX_SIZE		48	/* le64: one request's variable part */
#define VC_CFG_SIZE		56
#define VC_CFG_STEP		8	/* the library reads 4 or 8 as words */

/* control requests */
#define VC_CREATE_SESSION	0x0002
#define VC_DESTROY_SESSION	0x0003
#define VC_C_OPCODE		0
#define VC_C_ALGO		4
#define VC_C_QUEUE		12
#define VC_C_CIPHER		16	/* create: cipher, */
#define VC_C_KEYLEN		20
#define VC_C_DIRECTION		24
#define VC_C_OP_TYPE		64	/* then the key follows the header */
#define VC_C_SESSION		16	/* destroy: le64 */
#define VC_HDR_SIZE		72	/* also for data requests */

/* answer to a create request: le64 session, le32 status, padding. The one
 * to a destroy request, like that to a data request, is one status byte. */
#define VC_A_SESSION		0
#define VC_A_STATUS		8
#define VC_A_SIZE		16

/* data requests */
#define VC_ENCRYPT_OP		0x0000
#define VC_DECRYPT_OP		0x0001
#define VC_D_OPCODE		0
#define VC_D_ALGO		4
#define VC_D_SESSION		8	/* le64 */
#define VC_D_IV_LEN		24
#define VC_D_SRC_LEN		28
#define VC_D_DST_LEN		32
#define VC_D_OP_TYPE		64

#define VC_SYM_OP_CIPHER	1	/* op_type: no chained hash */

/* status codes */
#define VC_ST_OK		0
#define VC_ST_NOTSUPP		3
#define VC_ST_NOSPC		5
#define VC_ST_NONE		0xFF	/* ours: the device wrote none */

/* ---- the driver --------------------------------------------------------- */

#define VC_NSLOT	VIOCRYPTO_ACTIVE
#define VC_NDATA	(VIOCRYPTO_MAX_DATA / VIO_PAGE)	/* pages each way */
#define VC_NPAGE	(1 + 2 * VC_NDATA)
#define VC_STATUS_OFF	2048		/* the answer, in the header's page */
#define VC_DATA_DESC	(2 + 2 * VC_NDATA)	/* descriptors for a CRYPT */
#define VC_CTL_DESC	2			/* and for a session request */
#define VC_MAX_KEY	32

#define VC_TICK		500		/* ms */
#define VC_TIMEOUT	10		/* ticks: 5 s for a request */
#define VC_DRAIN	16		/* ticks: 8 s for an unbind */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} vc_chan_t;

typedef struct {
	udi_gio_xfer_cb_t *cb[VIOCRYPTO_QUEUE];
	udi_ubit8_t	head, n;
} vc_queue_t;

/* a session, in the device and for the client */
#define SS_FREE		0
#define SS_OPENING	1
#define SS_OPEN		2
#define SS_ORPHAN	3	/* its client is gone: to be closed */
#define SS_CLOSING	4

typedef struct {
	udi_ubit8_t	state;
	udi_ubit8_t	decrypt;
	udi_ubit8_t	users;		/* CRYPT requests, queued and active */
	udi_ubit16_t	serial;		/* tells old handles from new ones */
	udi_ubit32_t	id_lo, id_hi;	/* the device's */
} vc_sess_t;

/* where a request is */
#define RQ_FREE		0
#define RQ_DEVICE	1	/* on a virtqueue */
#define RQ_COPY		2	/* in udi_buf_write() */

typedef struct {
	udi_ubit8_t	state;
	udi_ubit8_t	ticks;		/* since it went to the device */
	udi_gio_xfer_cb_t *cb;		/* NULL: nobody waits for it */
	vc_sess_t	*sess;
	udi_ubit32_t	len, copied, chunk;	/* data bytes */
	vio_page_t	pg[VC_NPAGE];	/* header, data in, data out */
} vc_slot_t;

typedef struct {
	udi_ubit8_t	state;
	udi_ubit8_t	ticks;
	udi_gio_xfer_cb_t *cb;
	vc_sess_t	*sess;
	udi_ubit8_t	answer[VIOCRYPTO_INFO_SIZE];
	vio_page_t	pg;
} vc_ctl_t;

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	udi_ubit8_t	cfg[VC_CFG_SIZE];
	udi_ubit8_t	cfg_at;
	udi_boolean_t	ready;		/* VC_S_HW_READY */
	udi_ubit32_t	max_data;

	vc_slot_t	slot[VC_NSLOT];
	vc_ctl_t	ctl;
	vc_sess_t	sess[VIOCRYPTO_SESSIONS];
	vc_queue_t	dataq, ctlq;
	udi_ubit8_t	n_pages_got;	/* slots with pages, then ctl */
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;

	udi_boolean_t	timer_on;
	udi_boolean_t	tearing;	/* the library has taken over */
	udi_ubit8_t	drained;	/* ticks since the unbind request */

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;	/* waits for copies */
	udi_mgmt_cb_t	*unbind;	/* waits for the device */
	udi_enumerate_cb_t *enum_new;

	udi_ubit32_t	n_crypt, n_err, n_late, n_polled;
} vc_rdata_t;

#define RD(v)		((vc_rdata_t *)(v))
#define PAGE(p)		((udi_ubit8_t *)(p).va)

static void settle(vc_rdata_t *rd);

/* ---- requests of the client ---------------------------------------------- */

static udi_gio_xfer_cb_t *
dequeue(vc_queue_t *q)
{
	udi_gio_xfer_cb_t *cb;

	if (q->n == 0)
		return NULL;
	cb = q->cb[q->head];
	q->head = (udi_ubit8_t)((q->head + 1) % VIOCRYPTO_QUEUE);
	q->n--;
	return cb;
}

static void
answer(vc_rdata_t *rd, udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	if (st == UDI_OK) {
		udi_gio_xfer_ack(cb);
		return;
	}
	rd->n_err++;
	udi_gio_xfer_nak(cb, st);
}

static udi_size_t
length(const udi_gio_xfer_cb_t *cb)
{
	return cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
}

/* The open session a request names, or NULL. */
static vc_sess_t *
session(vc_rdata_t *rd, const udi_gio_xfer_cb_t *cb)
{
	const udi_gio_rw_params_t *p = cb->tr_params;
	udi_ubit32_t i = (p->offset_lo & 0xFFFF) - 1;

	if (i >= VIOCRYPTO_SESSIONS || rd->sess[i].state != SS_OPEN ||
	    rd->sess[i].serial != p->offset_lo >> 16)
		return NULL;
	return &rd->sess[i];
}

static udi_ubit32_t
handle(vc_rdata_t *rd, const vc_sess_t *s)
{
	return (udi_ubit32_t)s->serial << 16 | (udi_ubit32_t)(s - rd->sess + 1);
}

/* Nothing can be sent to the device now: why, or UDI_OK. */
static udi_status_t
out_of_service(vc_rdata_t *rd)
{
	if (rd->v.gone || !rd->ready)
		return UDI_STAT_NOT_RESPONDING;
	return rd->v.broken ? UDI_STAT_HW_PROBLEM : UDI_OK;
}

/* ---- the clock ------------------------------------------------------------ */

static void tick(udi_cb_t *gcb);

/* It runs while the device has a request or an unbind waits. */
static void
start_clock(vc_rdata_t *rd)
{
	udi_time_t t;

	if (rd->timer_on || rd->tearing)
		return;
	t.seconds = 0;
	t.nanoseconds = VC_TICK * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->v.d_gcb, t);
}

/* ---- CRYPT ------------------------------------------------------------------ */

/* The device has returned the slot. */
static void
slot_free(vc_slot_t *s)
{
	int k;

	/* leave neither plaintext behind nor an old answer for the next one */
	udi_memset(s->pg[0].va, 0, VC_HDR_SIZE + VIOCRYPTO_BLOCK);
	for (k = 0; k * VIO_PAGE < (int)s->len; k++) {
		udi_memset(s->pg[1 + k].va, 0, VIO_PAGE);
		udi_memset(s->pg[1 + VC_NDATA + k].va, 0, VIO_PAGE);
	}
	s->sess->users--;
	s->sess = NULL;
	s->cb = NULL;
	s->state = RQ_FREE;
}

static udi_status_t
device_status(udi_ubit32_t st)
{
	switch (st) {
	case VC_ST_OK:
		return UDI_OK;
	case VC_ST_NOTSUPP:
		return UDI_STAT_NOT_SUPPORTED;
	case VC_ST_NOSPC:
		return UDI_STAT_RESOURCE_UNAVAIL;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

/* Append n bytes in pages, first the ones at pg[0]. */
static int
add_pages(vio_seg_t *seg, const vio_page_t *pg, udi_ubit32_t n, udi_ubit8_t in)
{
	int k;

	for (k = 0; n > 0; k++) {
		seg[k].bus = pg[k].bus;
		seg[k].len = n > VIO_PAGE ? VIO_PAGE : n;
		seg[k].dev_writes = in;
		n -= seg[k].len;
	}
	return k;
}

static void
crypt_start(vc_rdata_t *rd, vc_slot_t *s, udi_gio_xfer_cb_t *cb)
{
	vio_seg_t seg[VC_DATA_DESC];
	udi_ubit8_t *h = PAGE(s->pg[0]);
	udi_ubit32_t at, n;
	int k;

	s->cb = cb;
	s->sess = session(rd, cb);
	s->len = (udi_ubit32_t)length(cb) - VIOCRYPTO_BLOCK;
	s->ticks = 0;
	s->state = RQ_DEVICE;

	vio_put32(h + VC_D_OPCODE, s->sess->decrypt ? VC_DECRYPT_OP :
						      VC_ENCRYPT_OP);
	vio_put32(h + VC_D_ALGO, VIOCRYPTO_AES_CBC);
	vio_put32(h + VC_D_SESSION, s->sess->id_lo);
	vio_put32(h + VC_D_SESSION + 4, s->sess->id_hi);
	vio_put32(h + VC_D_IV_LEN, VIOCRYPTO_BLOCK);
	vio_put32(h + VC_D_SRC_LEN, s->len);
	vio_put32(h + VC_D_DST_LEN, s->len);
	vio_put32(h + VC_D_OP_TYPE, VC_SYM_OP_CIPHER);
	udi_buf_read(cb->data_buf, 0, VIOCRYPTO_BLOCK, h + VC_HDR_SIZE);
	h[VC_STATUS_OFF] = VC_ST_NONE;
	for (at = 0; at < s->len; at += n) {
		n = s->len - at > VIO_PAGE ? VIO_PAGE : s->len - at;
		udi_buf_read(cb->data_buf, VIOCRYPTO_BLOCK + at, n,
			     s->pg[1 + at / VIO_PAGE].va);
	}

	seg[0].bus = s->pg[0].bus;
	seg[0].len = VC_HDR_SIZE + VIOCRYPTO_BLOCK;
	seg[0].dev_writes = 0;
	k = 1;
	k += add_pages(seg + k, &s->pg[1], s->len, 0);
	k += add_pages(seg + k, &s->pg[1 + VC_NDATA], s->len, 1);
	seg[k].bus = s->pg[0].bus + VC_STATUS_OFF;
	seg[k].len = 1;
	seg[k].dev_writes = 1;
	if (!vio_vq_add(&rd->v.vq[VC_VQ_DATA], seg, k + 1, s))
		udi_assert(0);		/* room for every slot: vc_start */
	rd->n_crypt++;
	start_clock(rd);
	vio_vq_publish(&rd->v, &rd->v.vq[VC_VQ_DATA]);
}

static void
crypt_next(vc_rdata_t *rd)
{
	udi_ubit8_t k;

	for (k = 0; k < VC_NSLOT && rd->dataq.n > 0; k++)
		if (rd->slot[k].state == RQ_FREE)
			crypt_start(rd, &rd->slot[k], dequeue(&rd->dataq));
}

static void
crypt_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	vc_rdata_t *rd = ((vc_chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);
	vc_slot_t *s = rd->slot;

	while (s->cb != cb)
		s++;
	cb->data_buf = buf;
	s->copied += s->chunk;
	if (s->copied < s->len) {
		s->chunk = s->len - s->copied > VIO_PAGE ? VIO_PAGE :
							   s->len - s->copied;
		/* may call back before it returns: nothing after this */
		udi_buf_write(crypt_copied, gcb,
			      s->pg[1 + VC_NDATA + s->copied / VIO_PAGE].va,
			      s->chunk, buf, VIOCRYPTO_BLOCK + s->copied,
			      s->chunk, rd->buf_path);
		return;
	}
	slot_free(s);
	answer(rd, cb, rd->child_unbind == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	settle(rd);
}

/* The device has finished the slot's request and says it wrote n bytes. */
static void
crypt_done(vc_rdata_t *rd, vc_slot_t *s, udi_ubit32_t n)
{
	udi_gio_xfer_cb_t *cb = s->cb;
	udi_status_t st = device_status(PAGE(s->pg[0])[VC_STATUS_OFF]);

	if (st == UDI_OK && n < s->len + 1)
		st = UDI_STAT_HW_PROBLEM;	/* part of the result is missing */
	if (cb == NULL)
		rd->n_late++;
	if (cb == NULL || st != UDI_OK) {
		slot_free(s);
		if (cb != NULL)
			answer(rd, cb, st);
		return;
	}
	s->state = RQ_COPY;
	s->copied = s->chunk = 0;
	crypt_copied(UDI_GCB(cb), cb->data_buf);
}

/* ---- OPEN, CLOSE and INFO ------------------------------------------------------ */

static void
ctl_send(vc_rdata_t *rd, udi_ubit32_t key_len, udi_ubit32_t answer_len)
{
	vio_seg_t seg[VC_CTL_DESC];

	udi_memset(PAGE(rd->ctl.pg) + VC_STATUS_OFF, VC_ST_NONE, VC_A_SIZE);
	seg[0].bus = rd->ctl.pg.bus;
	seg[0].len = VC_HDR_SIZE + key_len;
	seg[0].dev_writes = 0;
	seg[1].bus = rd->ctl.pg.bus + VC_STATUS_OFF;
	seg[1].len = answer_len;
	seg[1].dev_writes = 1;
	rd->ctl.state = RQ_DEVICE;
	rd->ctl.ticks = 0;
	if (!vio_vq_add(&rd->v.vq[VC_VQ_CTL], seg, VC_CTL_DESC, &rd->ctl))
		udi_assert(0);			/* one at a time: vc_start */
	start_clock(rd);
	vio_vq_publish(&rd->v, &rd->v.vq[VC_VQ_CTL]);
}

static void
close_start(vc_rdata_t *rd, vc_sess_t *s)
{
	udi_ubit8_t *h = PAGE(rd->ctl.pg);

	s->state = SS_CLOSING;
	rd->ctl.sess = s;
	vio_put32(h + VC_C_OPCODE, VC_DESTROY_SESSION);
	vio_put32(h + VC_C_ALGO, VIOCRYPTO_AES_CBC);
	vio_put32(h + VC_C_QUEUE, VC_VQ_DATA);
	vio_put32(h + VC_C_SESSION, s->id_lo);
	vio_put32(h + VC_C_SESSION + 4, s->id_hi);
	ctl_send(rd, 0, 1);
}

/* UDI_OK: it went to the device */
static udi_status_t
open_start(vc_rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	udi_ubit8_t w[VIOCRYPTO_OPEN_KEY], *h = PAGE(rd->ctl.pg);
	udi_ubit32_t direction, key_len, i;
	vc_sess_t *s;

	if (length(cb) < VIOCRYPTO_OPEN_KEY)
		return UDI_STAT_NOT_UNDERSTOOD;
	key_len = (udi_ubit32_t)length(cb) - VIOCRYPTO_OPEN_KEY;
	udi_buf_read(cb->data_buf, 0, VIOCRYPTO_OPEN_KEY, w);
	direction = vio_le32(w + 4);
	if (vio_le32(w) != VIOCRYPTO_AES_CBC ||
	    (direction != VIOCRYPTO_ENCRYPT && direction != VIOCRYPTO_DECRYPT) ||
	    (key_len != 16 && key_len != 24 && key_len != VC_MAX_KEY) ||
	    key_len > vio_le32(rd->cfg + VC_CFG_MAX_KEY))
		return UDI_STAT_NOT_SUPPORTED;
	for (i = 0; rd->sess[i].state != SS_FREE; )
		if (++i == VIOCRYPTO_SESSIONS)
			return UDI_STAT_RESOURCE_UNAVAIL;
	s = rd->ctl.sess = &rd->sess[i];
	s->state = SS_OPENING;
	s->decrypt = direction == VIOCRYPTO_DECRYPT;
	s->users = 0;
	s->serial++;

	vio_put32(h + VC_C_OPCODE, VC_CREATE_SESSION);
	vio_put32(h + VC_C_ALGO, VIOCRYPTO_AES_CBC);
	vio_put32(h + VC_C_QUEUE, VC_VQ_DATA);
	vio_put32(h + VC_C_CIPHER, VIOCRYPTO_AES_CBC);
	vio_put32(h + VC_C_KEYLEN, key_len);
	vio_put32(h + VC_C_DIRECTION, direction);
	vio_put32(h + VC_C_OP_TYPE, VC_SYM_OP_CIPHER);
	udi_buf_read(cb->data_buf, VIOCRYPTO_OPEN_KEY, key_len, h + VC_HDR_SIZE);
	ctl_send(rd, key_len, VC_A_SIZE);
	return UDI_OK;
}

static void
ctl_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	vc_rdata_t *rd = ((vc_chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = rd->ctl.cb;

	cb->data_buf = buf;
	rd->ctl.cb = NULL;
	rd->ctl.state = RQ_FREE;
	answer(rd, cb, rd->child_unbind == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	settle(rd);
}

/* Replace the request's buffer by n bytes of ctl.answer. */
static void
ctl_copy(vc_rdata_t *rd, udi_size_t n)
{
	udi_gio_xfer_cb_t *cb = rd->ctl.cb;

	rd->ctl.state = RQ_COPY;
	/* may call back before it returns: nothing after this */
	udi_buf_write(ctl_copied, UDI_GCB(cb), rd->ctl.answer, n, cb->data_buf,
		      0, length(cb), rd->buf_path);
}

static void
info(vc_rdata_t *rd)
{
	udi_ubit32_t open = 0;
	int i;

	for (i = 0; i < VIOCRYPTO_SESSIONS; i++)
		open += rd->sess[i].state != SS_FREE;
	vio_put32(rd->ctl.answer, VIOCRYPTO_GIO_VERSION);
	vio_put32(rd->ctl.answer + 4, 1UL << VIOCRYPTO_AES_CBC);
	vio_put32(rd->ctl.answer + 8, rd->max_data);
	vio_put32(rd->ctl.answer + 12, open);
	ctl_copy(rd, VIOCRYPTO_INFO_SIZE);
}

static void
ctl_next(vc_rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb;
	vc_sess_t *s;
	udi_status_t st;
	int i;

	if (out_of_service(rd) != UDI_OK)
		return;
	for (i = 0; i < VIOCRYPTO_SESSIONS && rd->ctl.state == RQ_FREE; i++)
		if (rd->sess[i].state == SS_ORPHAN && rd->sess[i].users == 0)
			close_start(rd, &rd->sess[i]);
	while (rd->ctl.state == RQ_FREE && (cb = dequeue(&rd->ctlq)) != NULL) {
		rd->ctl.cb = cb;
		if (cb->op == VIOCRYPTO_OP_INFO) {
			info(rd);
			return;
		}
		if (cb->op == VIOCRYPTO_OP_OPEN)
			st = open_start(rd, cb);
		else if ((s = session(rd, cb)) == NULL)
			st = UDI_STAT_INVALID_STATE;
		else if (s->users > 0)
			st = UDI_STAT_BUSY;
		else {
			close_start(rd, s);
			st = UDI_OK;
		}
		if (st != UDI_OK) {
			rd->ctl.cb = NULL;
			answer(rd, cb, st);
		}
	}
}

/* The device has finished the control request and says it wrote n bytes. */
static void
ctl_done(vc_rdata_t *rd, udi_ubit32_t n)
{
	const udi_ubit8_t *a = PAGE(rd->ctl.pg) + VC_STATUS_OFF;
	udi_gio_xfer_cb_t *cb = rd->ctl.cb;
	vc_sess_t *s = rd->ctl.sess;
	udi_boolean_t opening = s->state == SS_OPENING;
	udi_status_t st;

	st = device_status(opening ? vio_le32(a + VC_A_STATUS) : a[0]);
	if (opening) {
		if (st == UDI_OK && n < VC_A_STATUS + 4)
			st = UDI_STAT_HW_PROBLEM;	/* no session number */
		s->id_lo = vio_le32(a + VC_A_SESSION);
		s->id_hi = vio_le32(a + VC_A_SESSION + 4);
		/* a client that did not wait never learns the handle */
		s->state = st != UDI_OK ? SS_FREE : cb != NULL ? SS_OPEN :
								 SS_ORPHAN;
	} else {
		if (st != UDI_OK)
			udi_debug_printf("udi_viocrypto: close of session %u "
					 "failed\n", (unsigned)s->id_lo);
		s->state = SS_FREE;
	}
	udi_memset(rd->ctl.pg.va, 0, VC_HDR_SIZE + VC_MAX_KEY);
	rd->ctl.sess = NULL;
	rd->ctl.state = RQ_FREE;
	if (cb == NULL) {
		rd->n_late += rd->ctl.ticks >= VC_TIMEOUT;
		return;
	}
	if (opening && st == UDI_OK) {
		vio_put32(rd->ctl.answer, handle(rd, s));
		ctl_copy(rd, 4);
		return;
	}
	rd->ctl.cb = NULL;
	answer(rd, cb, st);
}

/* ---- progress --------------------------------------------------------------------- */

/* Return everything that waits in the queues. */
static void
flush(vc_rdata_t *rd, vc_queue_t *q, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while ((cb = dequeue(q)) != NULL) {
		if (q == &rd->dataq)
			session(rd, cb)->users--;
		answer(rd, cb, st);
	}
}

/* Return the requests that the device has had for `ticks' or longer. */
static void
give_up(vc_rdata_t *rd, udi_ubit8_t ticks, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;
	int k;

	for (k = 0; k < VC_NSLOT; k++)
		if (rd->slot[k].state == RQ_DEVICE &&
		    (cb = rd->slot[k].cb) != NULL &&
		    rd->slot[k].ticks >= ticks) {
			rd->slot[k].cb = NULL;
			answer(rd, cb, st);
		}
	if (rd->ctl.state == RQ_DEVICE && (cb = rd->ctl.cb) != NULL &&
	    rd->ctl.ticks >= ticks) {
		rd->ctl.cb = NULL;
		answer(rd, cb, st);
	}
}

/* All slots hold requests that nobody waits for any more. */
static udi_boolean_t
no_slot_left(vc_rdata_t *rd)
{
	int k;

	for (k = 0; k < VC_NSLOT; k++)
		if (rd->slot[k].state != RQ_DEVICE || rd->slot[k].cb != NULL)
			return FALSE;
	return TRUE;
}

static udi_boolean_t
ctl_stuck(vc_rdata_t *rd)
{
	return rd->ctl.state == RQ_DEVICE && rd->ctl.cb == NULL &&
	       rd->ctl.ticks >= VC_TIMEOUT;
}

static udi_boolean_t
device_busy(vc_rdata_t *rd)
{
	int k;

	for (k = 0; k < VC_NSLOT; k++)
		if (rd->slot[k].state == RQ_DEVICE)
			return TRUE;
	return rd->ctl.state == RQ_DEVICE;
}

static void
leave(vc_rdata_t *rd)
{
	udi_mgmt_cb_t *cb = rd->unbind;

	rd->tearing = TRUE;
	if (rd->timer_on)		/* the library frees its cb */
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
	rd->unbind = NULL;
	vio_teardown(&rd->v, cb);
}

/*
 * Something has ended: do what waited for it. An unbind waits until the
 * device has returned all requests and closed all sessions, because a reset
 * does neither in QEMU. It does not wait forever.
 */
static void
settle(vc_rdata_t *rd)
{
	udi_gio_bind_cb_t *u = rd->child_unbind;
	udi_boolean_t copying = rd->ctl.state == RQ_COPY;
	udi_status_t st = out_of_service(rd);
	int k;

	if (rd->tearing)
		return;
	if (st != UDI_OK) {
		give_up(rd, 0, st);
		flush(rd, &rd->dataq, st);
		flush(rd, &rd->ctlq, st);
	} else {
		crypt_next(rd);
		ctl_next(rd);
	}
	/* ctl_next may have come here again and finished the rest */
	if (rd->tearing)
		return;
	for (k = 0; k < VC_NSLOT; k++)
		copying |= rd->slot[k].state == RQ_COPY;
	if (u != NULL && u == rd->child_unbind && !copying) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
	}
	if (rd->unbind == NULL)
		return;
	if (rd->v.broken || rd->v.gone || !rd->v.running ||
	    rd->drained >= VC_DRAIN) {
		leave(rd);
		return;
	}
	for (k = 0; k < VIOCRYPTO_SESSIONS; k++)
		if (rd->sess[k].state != SS_FREE)
			break;
	if (k == VIOCRYPTO_SESSIONS && !device_busy(rd))
		leave(rd);
	else
		start_clock(rd);
}

/* Take back what the device has finished: the number of requests. */
static udi_ubit32_t
reap(vc_rdata_t *rd)
{
	udi_ubit32_t len, n = 0;
	vc_slot_t *s;

	while ((s = vio_vq_used(&rd->v, &rd->v.vq[VC_VQ_DATA], &len)) != NULL) {
		n++;
		crypt_done(rd, s, len);
	}
	while (vio_vq_used(&rd->v, &rd->v.vq[VC_VQ_CTL], &len) != NULL) {
		n++;
		ctl_done(rd, len);
	}
	return n;
}

static void
tick(udi_cb_t *gcb)
{
	vc_rdata_t *rd = gcb->context;
	int k;

	rd->timer_on = FALSE;
	rd->n_polled += reap(rd);	/* in case an interrupt got lost */
	for (k = 0; k < VC_NSLOT; k++)
		if (rd->slot[k].state == RQ_DEVICE &&
		    rd->slot[k].ticks <= VC_TIMEOUT &&
		    ++rd->slot[k].ticks == VC_TIMEOUT)
			udi_debug_printf("udi_viocrypto: request timed out\n");
	if (rd->ctl.state == RQ_DEVICE && rd->ctl.ticks <= VC_TIMEOUT &&
	    ++rd->ctl.ticks == VC_TIMEOUT)
		udi_debug_printf("udi_viocrypto: control request timed out\n");
	give_up(rd, VC_TIMEOUT, UDI_STAT_TIMEOUT);
	if (no_slot_left(rd))
		flush(rd, &rd->dataq, UDI_STAT_TIMEOUT);
	if (ctl_stuck(rd))
		flush(rd, &rd->ctlq, UDI_STAT_TIMEOUT);
	if (rd->unbind != NULL)
		rd->drained++;
	if (device_busy(rd))
		start_clock(rd);
	settle(rd);
}

/* ---- the library's hooks ------------------------------------------------------------ */

static void
vc_queue_intr(vio_dev_t *v)
{
	(void)reap(RD(v));
	settle(RD(v));
}

static void
vc_status_read(vio_dev_t *v, udi_status_t st)
{
	vc_rdata_t *rd = RD(v);

	rd->ready = st == UDI_OK &&
		    (vio_le32(rd->cfg + VC_CFG_STATUS) & VC_S_HW_READY) != 0;
	settle(rd);
}

static void
vc_config_changed(vio_dev_t *v)
{
	vc_rdata_t *rd = RD(v);

	/* Also called once the device runs, because a change during the bind
	 * raises no interrupt. Only the status can change. The library's PIO
	 * engine is free here: it has just finished a script. */
	if (!v->broken && !v->gone &&
	    vio_cfg_xfer(v, 0, NULL, 0, VC_CFG_STATUS, 4, rd->cfg, vc_status_read))
		return;
	settle(rd);
}

static void
vc_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	vc_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	vio_start_done(&rd->v, UDI_OK);
}

static void
vc_pages_got(vio_dev_t *v, udi_status_t st)
{
	vc_rdata_t *rd = RD(v);

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	if (++rd->n_pages_got < VC_NSLOT)
		vio_pages_alloc(v, rd->slot[rd->n_pages_got].pg, VC_NPAGE,
				vc_pages_got);
	else if (rd->n_pages_got == VC_NSLOT)
		vio_pages_alloc(v, &rd->ctl.pg, 1, vc_pages_got);
	else
		udi_buf_path_alloc(vc_path_got, v->d_gcb);
}

/* The configuration is complete: is it a device for this driver? */
static udi_status_t
vc_examine(vc_rdata_t *rd)
{
	udi_ubit32_t max = vio_le32(rd->cfg + VC_CFG_MAX_SIZE);

	udi_debug_printf("udi_viocrypto: %u data queue(s), services %x, "
			 "ciphers %x\n",
			 (unsigned)vio_le32(rd->cfg + VC_CFG_DATAQUEUES),
			 (unsigned)vio_le32(rd->cfg + VC_CFG_SERVICES),
			 (unsigned)vio_le32(rd->cfg + VC_CFG_CIPHERS));
	rd->ready = (vio_le32(rd->cfg + VC_CFG_STATUS) & VC_S_HW_READY) != 0;
	if (vio_le32(rd->cfg + VC_CFG_DATAQUEUES) != 1 ||
	    !(vio_le32(rd->cfg + VC_CFG_SERVICES) & 1UL << VC_SERVICE_CIPHER) ||
	    !(vio_le32(rd->cfg + VC_CFG_CIPHERS) & 1UL << VIOCRYPTO_AES_CBC))
		return UDI_STAT_NOT_SUPPORTED;
	/* the limit covers the IV, the data and the result */
	rd->max_data = VIOCRYPTO_MAX_DATA;
	if (vio_le32(rd->cfg + VC_CFG_MAX_SIZE + 4) == 0 &&
	    max < VIOCRYPTO_BLOCK + 2UL * VIOCRYPTO_MAX_DATA) {
		if (max < 3 * VIOCRYPTO_BLOCK)
			return UDI_STAT_NOT_SUPPORTED;
		rd->max_data = (max - VIOCRYPTO_BLOCK) / 2 &
			       ~(udi_ubit32_t)(VIOCRYPTO_BLOCK - 1);
	}
	return UDI_OK;
}

static void
vc_cfg_got(vio_dev_t *v, udi_status_t st)
{
	vc_rdata_t *rd = RD(v);

	if (st == UDI_OK) {
		rd->cfg_at += VC_CFG_STEP;
		if (rd->cfg_at < VC_CFG_SIZE) {
			if (vio_cfg_xfer(v, 0, NULL, 0, rd->cfg_at, VC_CFG_STEP,
					 rd->cfg + rd->cfg_at, vc_cfg_got))
				return;
			st = UDI_STAT_HW_PROBLEM;
		} else
			st = vc_examine(rd);
	}
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	vio_pages_alloc(v, rd->slot[0].pg, VC_NPAGE, vc_pages_got);
}

/* Bytes of device configuration that are mapped. */
static udi_ubit32_t
cfg_size(vio_dev_t *v)
{
	if (v->devcfg == UDI_NULL_PIO_HANDLE)
		return 0;
	return v->transport == VIO_T_PCI ? v->cap[VIRTIO_PCI_CAP_DEVICE_CFG].len :
	       v->mmio_size - VIRTIO_MMIO_CONFIG;
}

static void
vc_start(vio_dev_t *v)
{
	/* The device decides how large the queues and its configuration are. */
	if (v->vq[VC_VQ_DATA].size < VC_NSLOT * VC_DATA_DESC ||
	    v->vq[VC_VQ_CTL].size < VC_CTL_DESC ||
	    cfg_size(v) < VC_CFG_SIZE) {
		udi_debug_printf("udi_viocrypto: queues of %u and %u entries, "
				 "%u bytes of configuration: too small\n",
				 (unsigned)v->vq[VC_VQ_DATA].size,
				 (unsigned)v->vq[VC_VQ_CTL].size,
				 (unsigned)v->cap[VIRTIO_PCI_CAP_DEVICE_CFG].len);
		vio_start_done(v, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!vio_cfg_xfer(v, 0, NULL, 0, 0, VC_CFG_STEP, RD(v)->cfg, vc_cfg_got))
		vio_start_done(v, UDI_STAT_HW_PROBLEM);
}

/* The device was reset. That should end its access to memory, but QEMU still
 * completes what its backend holds. Such pages must not be used again. */
static void
vc_release(vio_dev_t *v)
{
	vc_rdata_t *rd = RD(v);
	int k, lost = 0;

	for (k = 0; k < VC_NSLOT; k++)
		if (rd->slot[k].state == RQ_DEVICE && !v->gone)
			lost += VC_NPAGE;
		else
			vio_pages_free(rd->slot[k].pg, VC_NPAGE);
	if (rd->ctl.state == RQ_DEVICE && !v->gone)
		lost++;
	else
		vio_pages_free(&rd->ctl.pg, 1);
	if (lost != 0)
		udi_debug_printf("udi_viocrypto: the device never answered, "
				 "%d DMA pages lost\n", lost);
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	udi_debug_printf("udi_viocrypto: released (%u requests to the cipher, "
			 "%u errors, %u late, %u without an interrupt)\n",
			 (unsigned)rd->n_crypt, (unsigned)rd->n_err,
			 (unsigned)rd->n_late, (unsigned)rd->n_polled);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_CRYPTO, "udi_viocrypto",
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	VC_NVQ, { 64, 8, 0 },		/* VC_NSLOT * VC_DATA_DESC, VC_CTL_DESC */
	VC_OPS_INTR, VC_CB_INTR_ATTACH, VC_CB_INTR_EVENT, VC_CB_INTR_DETACH,
	VC_CB_GCB,
	vc_start, vc_config_changed, vc_queue_intr, vc_config_changed, vc_release
};

/* ---- udi_gio provider ----------------------------------------------------------------- */

static void
vc_gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
vc_gio_bind_req(udi_gio_bind_cb_t *cb)
{
	vc_chan_t *ch = UDI_GCB(cb)->context;
	vc_rdata_t *rd = ch->rdata;

	if (!rd->v.running || rd->child_bound || rd->unbind != NULL ||
	    rd->tearing || ch->child_ID != 0) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);
}

static void
vc_gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	vc_rdata_t *rd = ((vc_chan_t *)UDI_GCB(cb)->context)->rdata;
	int i;

	rd->child_bound = FALSE;
	flush(rd, &rd->dataq, UDI_STAT_TERMINATED);
	flush(rd, &rd->ctlq, UDI_STAT_TERMINATED);
	give_up(rd, 0, UDI_STAT_TERMINATED);
	for (i = 0; i < VIOCRYPTO_SESSIONS; i++)
		if (rd->sess[i].state == SS_OPEN)
			rd->sess[i].state = SS_ORPHAN;
	rd->child_unbind = cb;
	settle(rd);
}

static void
vc_gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	vc_rdata_t *rd = ((vc_chan_t *)UDI_GCB(cb)->context)->rdata;
	const udi_gio_rw_params_t *p = cb->tr_params;
	udi_size_t len = length(cb);
	vc_queue_t *q = &rd->ctlq;
	vc_sess_t *s = NULL;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case VIOCRYPTO_OP_INFO:
		if (len != VIOCRYPTO_INFO_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case VIOCRYPTO_OP_OPEN:		/* the rest when its turn comes */
	case VIOCRYPTO_OP_CLOSE:
		break;
	case VIOCRYPTO_OP_CRYPT:
		q = &rd->dataq;
		if (len < 2 * VIOCRYPTO_BLOCK || len % VIOCRYPTO_BLOCK != 0 ||
		    len - VIOCRYPTO_BLOCK > rd->max_data)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if ((s = session(rd, cb)) == NULL)
			st = UDI_STAT_INVALID_STATE;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK && p->offset_hi != 0)
		st = UDI_STAT_NOT_UNDERSTOOD;
	if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK)
		st = out_of_service(rd);
	if (st == UDI_OK &&
	    (q == &rd->dataq ? no_slot_left(rd) : ctl_stuck(rd)))
		st = UDI_STAT_NOT_RESPONDING;
	if (st == UDI_OK && q->n == VIOCRYPTO_QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		answer(rd, cb, st);
		return;
	}
	if (s != NULL)
		s->users++;
	q->cb[(q->head + q->n) % VIOCRYPTO_QUEUE] = cb;
	q->n++;
	settle(rd);
}

/* ---- enumeration and management ---------------------------------------------------------- */

static void
vc_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->v.running || rd->v.gone) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, "crypto");
		a->attr_length = 7;
		a->attr_type = UDI_ATTR_STRING;
		a++;
		udi_strcpy(a->attr_name, "address_locator");
		udi_strcpy((char *)a->attr_value, "0");
		a->attr_length = 2;
		a->attr_type = UDI_ATTR_STRING;
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VC_OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL)
			break;
		rd->enum_new = cb;	/* parked: there is only one child */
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
vc_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
vc_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	vc_rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind != NULL || rd->tearing) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (e != NULL) {
		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind = cb;
	rd->drained = 0;
	settle(rd);
}

static void
vc_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ----------------------------------------------------------------------------- */

static udi_mgmt_ops_t vc_mgmt_ops = {
	vc_usage_ind,
	vc_enumerate_req,
	vc_devmgmt_req,
	vc_final_cleanup_req
};

static udi_gio_provider_ops_t vc_gio_ops = {
	vc_gio_channel_event_ind,
	vc_gio_bind_req,
	vc_gio_unbind_req,
	vc_gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t vc_flags[8] = { 0 };

static udi_primary_init_t vc_primary_init = {
	&vc_mgmt_ops,
	vc_flags,
	0,
	2,			/* enumeration attr list length */
	sizeof (vc_rdata_t),
	0,
	0
};

static udi_ops_init_t vc_ops_init_list[] = {
	{ VC_OPS_DEV, VC_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vc_flags },
	{ VC_OPS_GIO, VC_META_GIO, UDI_GIO_PROVIDER_OPS_NUM,
	  sizeof (vc_chan_t), (udi_ops_vector_t *)&vc_gio_ops, vc_flags },
	{ VC_OPS_INTR, VC_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, vc_flags },
	{ 0 }
};

static udi_cb_init_t vc_cb_init_list[] = {
	{ VC_CB_BUS_BIND, VC_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ VC_CB_INTR_ATTACH, VC_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ VC_CB_INTR_EVENT, VC_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ VC_CB_INTR_DETACH, VC_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t vc_gcb_init_list[] = {
	{ VC_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&vc_primary_init,
	NULL,
	vc_ops_init_list,
	vc_cb_init_list,
	vc_gcb_init_list,
	NULL
};
