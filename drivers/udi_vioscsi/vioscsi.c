/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vioscsi/vioscsi.c -- UDI driver for the virtio SCSI host
 * device (OASIS VIRTIO 1.2 §5.6) over virtio-PCI: a udi_scsi host adapter
 * (HD).  Transport, initialisation and virtqueues are the shared library
 * in drivers/virtio.  Strict ISO C90, one region.
 *
 * Scope: read-only, target 0 LUN 0, a disk or a CD/DVD drive.  At bind the
 * driver sends its own INQUIRY; only a connected device of type 0 or 5 is
 * enumerated.  The PD's commands run one at a time, in order, on the
 * first request queue.  The control and event queues are set up, as the
 * device wants, but not used: no task management (ctl requests are
 * refused), no hot-plug or change events.
 *
 * CDBs go to the device unchanged if cdb_check() knows them.  Others are
 * answered here with CHECK CONDITION: DATA PROTECT for the commands that
 * write, ILLEGAL REQUEST for the rest.  MODE SENSE data gets its WP bit
 * set, since nothing can be written through this driver.
 *
 * Data goes through VS_NDATA DMA pages.  A command is never split: one
 * that wants more than these pages, or than the device's seg_max and
 * max_sectors allow, is refused with UDI_STAT_NOT_SUPPORTED.  A short
 * transfer (residual) shortens the PD's buffer.
 *
 * Each command has a deadline (the PD's timeout, VS_TIMEOUT if 0).  There
 * is no abort, so when it passes the device still owns the DMA pages: the
 * adapter is then out of service until it is unbound, which resets it.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_scsi.h>

#include "../virtio/virtio.h"

/* ---- indices (udiprops.txt) ------------------------------------------- */

#define VS_META_BUS	1
#define VS_META_SCSI	2

#define VS_OPS_DEV	1
#define VS_OPS_SCSI	2
#define VS_OPS_INTR	3

#define VS_CB_BUS_BIND		1
#define VS_CB_INTR_ATTACH	2
#define VS_CB_INTR_EVENT	3
#define VS_CB_INTR_DETACH	4
#define VS_CB_GCB		5

#define VS_N_ATTR		10

/* ---- the device (§5.6) ------------------------------------------------ */

#define VIRTIO_ID_SCSI		8

#define VS_VQ_REQUEST		2	/* 0 control, 1 event */
#define VS_NVQ			3

/* device configuration */
#define VS_CFG_SEG_MAX		4	/* le32, then le32 max_sectors */
#define VS_CFG_SENSE_SIZE	20	/* le32, then le32 cdb_size */

/* the sizes a reset device uses; the driver does not change them */
#define VS_SENSE_SIZE		96
#define VS_CDB_SIZE		32

/* request header: lun[8], le64 id, task_attr, prio, crn, cdb[] */
#define VS_REQ_ID		8
#define VS_REQ_CDB		19
#define VS_REQ_LEN		(VS_REQ_CDB + VS_CDB_SIZE)

/* response: le32 sense_len, le32 residual, le16 status_qualifier, status,
 * response, sense[] */
#define VS_RSP_SENSE_LEN	0
#define VS_RSP_RESIDUAL		4
#define VS_RSP_STATUS		10
#define VS_RSP_RESPONSE		11
#define VS_RSP_SENSE		12
#define VS_RSP_LEN		(VS_RSP_SENSE + VS_SENSE_SIZE)

/* response codes */
#define VIRTIO_SCSI_S_OK		0
#define VIRTIO_SCSI_S_OVERRUN		1
#define VIRTIO_SCSI_S_ABORTED		2
#define VIRTIO_SCSI_S_BAD_TARGET	3
#define VIRTIO_SCSI_S_RESET		4
#define VIRTIO_SCSI_S_BUSY		5
#define VIRTIO_SCSI_S_TRANSPORT_FAILURE	6

/* ---- SCSI (SPC-4, SBC-3) ---------------------------------------------- */

#define SCSI_ST_CHECK		0x02
#define SCSI_ST_BUSY		0x08
#define SCSI_KEY_ILLEGAL	0x05
#define SCSI_KEY_PROTECT	0x07
#define SCSI_ASC_OPCODE		0x20	/* invalid command operation code */
#define SCSI_ASC_FIELD		0x24	/* invalid field in CDB */
#define SCSI_ASC_WP		0x27	/* write protected */
#define SCSI_FIXED_SENSE	18
#define SCSI_INQ_LEN		36
#define SCSI_TYPE_DISK		0x00	/* peripheral qualifier 0: connected */
#define SCSI_TYPE_CDROM		0x05

/* ---- the driver --------------------------------------------------------- */

#define VS_NDATA	16		/* data pages: 64 KiB per command */
#define VS_RSP_OFF	512		/* the response, in the control page */
#define VS_QLEN		8		/* PD commands waiting */
#define VS_TIMEOUT	30000		/* ms */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} vs_chan_t;

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	udi_ubit8_t	cfg[8];
	udi_ubit32_t	max_bytes;	/* per command */
	vio_page_t	pg[1 + VS_NDATA];	/* control, then data */
	udi_boolean_t	have_pages;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;

	/* enumeration */
	udi_boolean_t	probed;		/* our INQUIRY is over */
	udi_boolean_t	present;	/* and found a disk */
	udi_ubit8_t	inq[SCSI_INQ_LEN];
	udi_enumerate_cb_t *enum_wait;	/* START parked until probed */
	udi_enumerate_cb_t *enum_new;	/* NEW: parked (no hot-plug) */

	/* the PD */
	udi_boolean_t	child_bound;
	udi_ubit16_t	max_sense;
	udi_scsi_bind_cb_t *unbind_wait;	/* waits for cur */
	udi_mgmt_cb_t	*devmgmt_wait;	/* UNBIND waits for the PD */
	udi_scsi_io_cb_t *q[VS_QLEN];
	udi_ubit8_t	q_head, q_n;

	/* the command in progress; cur NULL while in_flight: our INQUIRY */
	udi_scsi_io_cb_t *cur;
	udi_boolean_t	in_flight;	/* on the queue */
	udi_boolean_t	timer_on;
	udi_ubit32_t	tag;
	udi_ubit32_t	len;		/* data-in bytes asked for */
	udi_ubit32_t	actual, copied, chunk;	/* got, copied out */
	udi_ubit8_t	status;		/* SCSI status with the sense data */
	udi_ubit8_t	sense[VS_SENSE_SIZE];

	udi_ubit32_t	n_cmd, n_err, n_refused;
} vs_rdata_t;

#define RD(v)	((vs_rdata_t *)(v))
#define CTL(rd)	((udi_ubit8_t *)(rd)->pg[0].va)

static void next_io(vs_rdata_t *rd);
static void enum_answer(vs_rdata_t *rd, udi_enumerate_cb_t *cb);

/* ---- answers to the PD -------------------------------------------------- */

static void
teardown(vs_rdata_t *rd, udi_mgmt_cb_t *cb)
{
	/* the library frees the timer's cb */
	if (rd->timer_on)
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
	vio_teardown(&rd->v, cb);
}

/* `cur' is answered: release a waiting unbind or start the next command */
static void
io_finish(vs_rdata_t *rd)
{
	udi_scsi_bind_cb_t *u = rd->unbind_wait;
	udi_mgmt_cb_t *m = rd->devmgmt_wait;

	rd->cur = NULL;
	if (u != NULL) {
		rd->unbind_wait = NULL;
		udi_scsi_unbind_ack(u);
	}
	if (m != NULL && !rd->child_bound) {
		rd->devmgmt_wait = NULL;
		teardown(rd, m);
		return;
	}
	next_io(rd);
}

/* fail `cur' without sense data */
static void
io_fail(vs_rdata_t *rd, udi_status_t st, udi_ubit8_t scsi_status)
{
	rd->n_err++;
	udi_scsi_io_nak(rd->cur, st, scsi_status, UDI_OK, NULL);
	io_finish(rd);
}

static void
sense_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	vs_rdata_t *rd = ((vs_chan_t *)gcb->context)->rdata;

	udi_scsi_io_nak(UDI_MCB(gcb, udi_scsi_io_cb_t),
			UDI_SCSI_STAT_NONZERO_STATUS_BYTE, rd->status, UDI_OK,
			buf);
	io_finish(rd);
}

/* fail `cur' with rd->status and n bytes of rd->sense */
static void
io_fail_sense(vs_rdata_t *rd, udi_ubit32_t n)
{
	udi_ubit32_t max = rd->max_sense ? rd->max_sense : SCSI_FIXED_SENSE;

	rd->n_err++;
	udi_buf_write(sense_written, UDI_GCB(rd->cur), rd->sense,
		      n < max ? n : max, NULL, 0, 0, rd->buf_path);
}

/* the driver's own CHECK CONDITION, in fixed format */
static void
io_refuse(vs_rdata_t *rd, udi_ubit8_t asc)
{
	udi_memset(rd->sense, 0, sizeof rd->sense);
	rd->sense[0] = 0x70;
	rd->sense[2] = asc == SCSI_ASC_WP ? SCSI_KEY_PROTECT : SCSI_KEY_ILLEGAL;
	rd->sense[7] = SCSI_FIXED_SENSE - 8;
	rd->sense[12] = asc;
	rd->status = SCSI_ST_CHECK;
	rd->n_refused++;
	io_fail_sense(rd, SCSI_FIXED_SENSE);
}

/* ---- commands to the device ---------------------------------------------- */

/* the command in flight will not complete */
static void
command_lost(vs_rdata_t *rd, udi_status_t st)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
	if (!rd->in_flight)
		return;
	rd->in_flight = FALSE;
	if (rd->cur != NULL) {
		io_fail(rd, st, 0);
		return;
	}
	rd->probed = TRUE;
	if (rd->enum_wait != NULL) {
		udi_enumerate_cb_t *e = rd->enum_wait;

		rd->enum_wait = NULL;
		enum_answer(rd, e);
	}
	next_io(rd);
}

static void
timed_out(udi_cb_t *gcb)
{
	vs_rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	udi_debug_printf("vioscsi: command 0x%02x timed out: out of service\n",
			 (unsigned)CTL(rd)[VS_REQ_CDB]);
	rd->v.broken = TRUE;		/* it still owns the pages */
	command_lost(rd, UDI_STAT_TIMEOUT);
}

/* one command to target 0 LUN 0 with len bytes of data-in */
static void
submit(vs_rdata_t *rd, const udi_ubit8_t *cdb, udi_ubit8_t cdb_len,
       udi_ubit32_t len, udi_ubit32_t ms)
{
	vio_seg_t seg[VS_NDATA + 2];
	udi_ubit8_t *c = CTL(rd);
	udi_ubit32_t left;
	udi_time_t t;
	int k = 2;

	udi_memset(c, 0, VS_RSP_OFF + VS_RSP_LEN);
	c[0] = 1;			/* §5.6.6.1: 1, target, LUN, 0 */
	c[2] = 0x40;			/* flat addressing, LUN 0 */
	vio_put32(c + VS_REQ_ID, ++rd->tag);
	udi_memcpy(c + VS_REQ_CDB, cdb, cdb_len);
	c[VS_RSP_OFF + VS_RSP_RESPONSE] = 0xFF;	/* to be overwritten */

	seg[0].bus = rd->pg[0].bus;
	seg[0].len = VS_REQ_LEN;
	seg[0].dev_writes = 0;
	seg[1].bus = rd->pg[0].bus + VS_RSP_OFF;
	seg[1].len = VS_RSP_LEN;
	seg[1].dev_writes = 1;
	for (left = len; left > 0; left -= seg[k++].len) {
		seg[k].bus = rd->pg[k - 1].bus;
		seg[k].len = left > VIO_PAGE ? VIO_PAGE : left;
		seg[k].dev_writes = 1;
	}
	rd->len = len;
	rd->in_flight = TRUE;
	rd->n_cmd++;
	if (ms == 0)
		ms = VS_TIMEOUT;
	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(timed_out, rd->v.d_gcb, t);
	if (!vio_vq_add(&rd->v.vq[VS_VQ_REQUEST], seg, k, &rd->tag)) {
		udi_assert(0);		/* one command at a time: room */
	}
	vio_vq_publish(&rd->v, &rd->v.vq[VS_VQ_REQUEST]);
}

static void data_copied(udi_cb_t *gcb, udi_buf_t *buf);

static void
data_trimmed(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	vs_rdata_t *rd = ((vs_chan_t *)gcb->context)->rdata;

	io->data_buf = buf;
	udi_scsi_io_ack(io);
	io_finish(rd);
}

/* copy the next page into the PD's buffer; at the end trim it and ack */
static void
data_copy(vs_rdata_t *rd)
{
	udi_scsi_io_cb_t *io = rd->cur;
	udi_ubit32_t left = rd->actual - rd->copied;

	/* either write may call back before it returns: nothing after them */
	if (left > 0) {
		rd->chunk = left > VIO_PAGE ? VIO_PAGE : left;
		udi_buf_write(data_copied, UDI_GCB(io),
			      rd->pg[1 + rd->copied / VIO_PAGE].va, rd->chunk,
			      io->data_buf, rd->copied, rd->chunk, rd->buf_path);
	} else if (rd->actual < rd->len) {
		udi_buf_write(data_trimmed, UDI_GCB(io), NULL, 0, io->data_buf,
			      rd->actual, rd->len - rd->actual,
			      UDI_NULL_BUF_PATH);
	} else {
		udi_scsi_io_ack(io);
		io_finish(rd);
	}
}

static void
data_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	vs_rdata_t *rd = ((vs_chan_t *)gcb->context)->rdata;

	rd->cur->data_buf = buf;
	rd->copied += rd->chunk;
	data_copy(rd);
}

/* our INQUIRY came back; ok: it transferred the standard data */
static void
probe_done(vs_rdata_t *rd, udi_boolean_t ok)
{
	udi_enumerate_cb_t *e = rd->enum_wait;

	if (ok)
		udi_memcpy(rd->inq, rd->pg[1].va, SCSI_INQ_LEN);
	rd->present = ok && (rd->inq[0] == SCSI_TYPE_DISK ||
			     rd->inq[0] == SCSI_TYPE_CDROM);
	rd->probed = TRUE;
	if (!rd->present)
		udi_debug_printf("vioscsi: no disk at target 0 LUN 0\n");
	if (e != NULL) {
		rd->enum_wait = NULL;
		enum_answer(rd, e);
	}
	next_io(rd);
}

static udi_status_t
response_status(udi_ubit8_t response)
{
	switch (response) {
	case VIRTIO_SCSI_S_OVERRUN:
		return UDI_STAT_DATA_OVERRUN;
	case VIRTIO_SCSI_S_ABORTED:
		return UDI_SCSI_STAT_HD_ABORTED;
	case VIRTIO_SCSI_S_BAD_TARGET:
		return UDI_SCSI_STAT_SELECTION_TIMEOUT;
	case VIRTIO_SCSI_S_RESET:
		return UDI_SCSI_STAT_ABORTED_RMT_BUS_RESET;
	case VIRTIO_SCSI_S_TRANSPORT_FAILURE:
		return UDI_SCSI_STAT_LINK_FAILURE;
	default:
		return UDI_STAT_HW_PROBLEM;
	}
}

/* the device finished the command; it says it wrote `used' bytes */
static void
command_done(vs_rdata_t *rd, udi_ubit32_t used)
{
	const udi_ubit8_t *r = CTL(rd) + VS_RSP_OFF;
	udi_ubit32_t residual = vio_le32(r + VS_RSP_RESIDUAL);
	udi_ubit32_t n = vio_le32(r + VS_RSP_SENSE_LEN);
	udi_ubit8_t response = r[VS_RSP_RESPONSE], op;
	udi_ubit8_t *d = rd->pg[1].va;

	rd->in_flight = FALSE;
	if (rd->timer_on)
		udi_timer_cancel(rd->v.d_gcb);
	rd->timer_on = FALSE;
	rd->status = r[VS_RSP_STATUS];
	/* (QEMU gives a negative residual when a READ's buffer is larger
	 * than the transfer its CDB asks for) */
	if (used < VS_RSP_SENSE || used > VS_RSP_LEN + rd->len ||
	    residual > rd->len || n > VS_SENSE_SIZE ||
	    (response == VIRTIO_SCSI_S_OK && rd->status == 0 &&
	     used < VS_RSP_LEN + rd->len - residual)) {
		udi_debug_printf("vioscsi: bad response: %u bytes, residual %u "
				 "of %u\n", (unsigned)used, (unsigned)residual,
				 (unsigned)rd->len);
		response = 0xFF;
	}
	if (rd->cur == NULL) {
		probe_done(rd, response == VIRTIO_SCSI_S_OK && rd->status == 0 &&
			   rd->len - residual >= SCSI_INQ_LEN);
		return;
	}
	if (response == VIRTIO_SCSI_S_BUSY) {
		io_fail(rd, UDI_SCSI_STAT_NONZERO_STATUS_BYTE, SCSI_ST_BUSY);
		return;
	}
	if (response != VIRTIO_SCSI_S_OK) {
		io_fail(rd, response_status(response), 0);
		return;
	}
	if (rd->status != 0) {
		if (n > VS_SENSE_SIZE)
			n = VS_SENSE_SIZE;
		if (n > used - VS_RSP_SENSE)
			n = used - VS_RSP_SENSE;
		if (n == 0) {
			io_fail(rd, UDI_SCSI_STAT_NONZERO_STATUS_BYTE,
				rd->status);
			return;
		}
		udi_memcpy(rd->sense, r + VS_RSP_SENSE, n);
		io_fail_sense(rd, n);
		return;
	}
	rd->actual = rd->len - residual;
	rd->copied = 0;
	/* the WP bit of the mode parameter header */
	op = rd->cur->cdb_ptr[0];
	if (op == 0x1A && rd->actual > 2)
		d[2] |= 0x80;
	if (op == 0x5A && rd->actual > 3)
		d[3] |= 0x80;
	data_copy(rd);
}

/* 0 if the CDB may go to a device of this type, else the ASC to refuse it
 * with */
static udi_ubit8_t
cdb_check(udi_ubit8_t type, const udi_ubit8_t *c, udi_ubit8_t len)
{
	udi_ubit8_t need;

	if (len == 0)
		return SCSI_ASC_FIELD;
	if (type == SCSI_TYPE_CDROM)
		switch (c[0]) {		/* MMC: none of these writes */
		case 0x1B:		/* START STOP UNIT */
		case 0x1E:		/* PREVENT ALLOW MEDIUM REMOVAL */
			return len == 6 ? 0 : SCSI_ASC_FIELD;
		case 0x43:		/* READ TOC/PMA/ATIP */
		case 0x46:		/* GET CONFIGURATION */
		case 0x4A:		/* GET EVENT STATUS NOTIFICATION */
			return len == 10 ? 0 : SCSI_ASC_FIELD;
		default:
			break;
		}
	switch (c[0]) {
	case 0x00:			/* TEST UNIT READY */
	case 0x03:			/* REQUEST SENSE */
	case 0x08:			/* READ(6) */
	case 0x12:			/* INQUIRY */
	case 0x1A:			/* MODE SENSE(6) */
		need = 6;
		break;
	case 0x25:			/* READ CAPACITY(10) */
	case 0x28:			/* READ(10) */
	case 0x5A:			/* MODE SENSE(10) */
		need = 10;
		break;
	case 0xA8:			/* READ(12) */
		need = 12;
		break;
	case 0x88:			/* READ(16) */
		need = 16;
		break;
	case 0x9E:			/* SERVICE ACTION IN: READ CAPACITY(16) */
		if (len == 16 && (c[1] & 0x1F) != 0x10)
			return SCSI_ASC_FIELD;
		need = 16;
		break;
	case 0x04:			/* FORMAT UNIT */
	case 0x0A: case 0x2A: case 0xAA: case 0x8A:	/* WRITE */
	case 0x2E: case 0xAE: case 0x8E:	/* WRITE AND VERIFY */
	case 0x41: case 0x93:		/* WRITE SAME */
	case 0x42:			/* UNMAP */
	case 0x89:			/* COMPARE AND WRITE */
		return SCSI_ASC_WP;
	default:
		return SCSI_ASC_OPCODE;
	}
	return len == need ? 0 : SCSI_ASC_FIELD;
}

/* start the PD's next command, if idle */
static void
next_io(vs_rdata_t *rd)
{
	udi_scsi_io_cb_t *io;
	udi_ubit32_t len = 0;
	udi_ubit8_t asc;

	if (rd->cur != NULL || rd->in_flight || rd->q_n == 0 || !rd->probed)
		return;
	io = rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VS_QLEN);
	rd->q_n--;
	if (rd->v.gone || rd->v.broken) {
		io_fail(rd, rd->v.gone ? UDI_SCSI_STAT_NOT_PRESENT :
			UDI_STAT_HW_PROBLEM, 0);
		return;
	}
	asc = cdb_check(rd->inq[0], io->cdb_ptr, io->cdb_len);
	if (asc == 0 && (io->flags & UDI_SCSI_DATA_OUT))
		asc = SCSI_ASC_FIELD;	/* none of these takes data */
	if (asc != 0) {
		io_refuse(rd, asc);
		return;
	}
	if ((io->flags & UDI_SCSI_DATA_IN) && io->data_buf != NULL) {
		if (io->data_buf->buf_size > rd->max_bytes) {
			rd->n_refused++;
			io_fail(rd, UDI_STAT_NOT_SUPPORTED, 0);
			return;
		}
		len = (udi_ubit32_t)io->data_buf->buf_size;
	}
	submit(rd, io->cdb_ptr, io->cdb_len, len, io->timeout);
}

/* ---- udi_scsi HD ops ---------------------------------------------------- */

static void
vs_scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
vs_scsi_bind_req(udi_scsi_bind_cb_t *cb, udi_ubit16_t bind_flags,
		 udi_ubit16_t queue_depth, udi_ubit16_t max_sense_len,
		 udi_ubit16_t aen_buf_size)
{
	vs_chan_t *ch = UDI_GCB(cb)->context;
	vs_rdata_t *rd = ch->rdata;

	(void)bind_flags; (void)queue_depth; (void)aen_buf_size;
	if (ch->child_ID != 0 || !rd->v.running || !rd->present ||
	    rd->child_bound) {
		udi_scsi_bind_ack(cb, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	rd->max_sense = max_sense_len;
	cb->events = 0;			/* none is ever sent */
	udi_scsi_bind_ack(cb, 0, UDI_OK);
}

/* waiting commands fail now; one in progress finishes first */
static void
vs_scsi_unbind_req(udi_scsi_bind_cb_t *cb)
{
	vs_rdata_t *rd = ((vs_chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_mgmt_cb_t *m = rd->devmgmt_wait;

	while (rd->q_n > 0) {
		udi_scsi_io_cb_t *io = rd->q[rd->q_head];

		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % VS_QLEN);
		rd->q_n--;
		udi_scsi_io_nak(io, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
	}
	rd->child_bound = FALSE;
	if (rd->cur != NULL) {
		udi_debug_printf("vioscsi: unbind waits for a command\n");
		rd->unbind_wait = cb;	/* io_finish goes on */
		return;
	}
	udi_scsi_unbind_ack(cb);
	if (m != NULL) {
		rd->devmgmt_wait = NULL;
		teardown(rd, m);
	}
}

static void
vs_scsi_io_req(udi_scsi_io_cb_t *cb)
{
	vs_rdata_t *rd = ((vs_chan_t *)UDI_GCB(cb)->context)->rdata;

	if (rd->v.gone || !rd->child_bound) {
		udi_scsi_io_nak(cb, UDI_SCSI_STAT_NOT_PRESENT, 0, UDI_OK, NULL);
		return;
	}
	if (rd->q_n == VS_QLEN) {
		udi_scsi_io_nak(cb, UDI_STAT_RESOURCE_UNAVAIL, 0, UDI_OK, NULL);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % VS_QLEN] = cb;
	rd->q_n++;
	next_io(rd);
}

/* aborts and resets would need the control queue */
static void
vs_scsi_ctl_req(udi_scsi_ctl_cb_t *cb)
{
	udi_scsi_ctl_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void
vs_scsi_event_res(udi_scsi_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- the library's hooks -------------------------------------------------- */

static void
vs_queue_intr(vio_dev_t *v)
{
	vs_rdata_t *rd = RD(v);
	udi_ubit32_t used;

	/* also with nothing in flight: a used entry is then an error, which
	 * vio_vq_used notices */
	while (vio_vq_used(v, &v->vq[VS_VQ_REQUEST], &used) != NULL)
		command_done(rd, used);
	if (v->broken)
		command_lost(rd, UDI_STAT_HW_PROBLEM);
}

static void
vs_config_changed(vio_dev_t *v)
{
	if (v->gone)
		command_lost(RD(v), UDI_SCSI_STAT_NOT_PRESENT);
	else if (v->broken)
		command_lost(RD(v), UDI_STAT_HW_PROBLEM);
}

static void
vs_running(vio_dev_t *v)
{
	udi_ubit8_t cdb[6];

	udi_memset(cdb, 0, sizeof cdb);
	cdb[0] = 0x12;
	cdb[4] = SCSI_INQ_LEN;
	submit(RD(v), cdb, sizeof cdb, SCSI_INQ_LEN, 0);
}

/* start: pages, buffer path, the two pairs of configuration fields */
static void st_pages(vio_dev_t *v, udi_status_t st);
static void st_path(udi_cb_t *gcb, udi_buf_path_t path);
static void st_limits(vio_dev_t *v, udi_status_t st);
static void st_sizes(vio_dev_t *v, udi_status_t st);

static void
vs_start(vio_dev_t *v)
{
	vio_pages_alloc(v, RD(v)->pg, 1 + VS_NDATA, st_pages);
}

static void
st_pages(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	RD(v)->have_pages = TRUE;
	udi_buf_path_alloc(st_path, v->d_gcb);
}

static void
st_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	vs_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	(void)vio_cfg_xfer(&rd->v, 0, NULL, 0, VS_CFG_SEG_MAX, 8, rd->cfg,
			   st_limits);
}

static void
st_limits(vio_dev_t *v, udi_status_t st)
{
	vs_rdata_t *rd = RD(v);
	udi_ubit32_t pages = vio_le32(rd->cfg), sectors = vio_le32(rd->cfg + 4);
	udi_ubit16_t room = v->vq[VS_VQ_REQUEST].size;

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	/* a chain also has the request and the response */
	if (pages == 0 || sectors == 0 || room < 3) {
		udi_debug_printf("vioscsi: unusable limits: seg_max %u, "
				 "max_sectors %u, queue %u\n", (unsigned)pages,
				 (unsigned)sectors, (unsigned)room);
		vio_start_done(v, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (pages > VS_NDATA)
		pages = VS_NDATA;
	if (pages > (udi_ubit32_t)room - 2)
		pages = (udi_ubit32_t)room - 2;
	rd->max_bytes = pages * VIO_PAGE;
	if (sectors < rd->max_bytes / 512)
		rd->max_bytes = sectors * 512;
	(void)vio_cfg_xfer(v, 0, NULL, 0, VS_CFG_SENSE_SIZE, 8, rd->cfg,
			   st_sizes);
}

static void
st_sizes(vio_dev_t *v, udi_status_t st)
{
	vs_rdata_t *rd = RD(v);
	udi_ubit32_t sense = vio_le32(rd->cfg), cdb = vio_le32(rd->cfg + 4);

	if (st == UDI_OK && (sense != VS_SENSE_SIZE || cdb != VS_CDB_SIZE)) {
		udi_debug_printf("vioscsi: sense size %u, CDB size %u not "
				 "supported\n", (unsigned)sense, (unsigned)cdb);
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK)
		udi_debug_printf("vioscsi: read-only, %u bytes per command\n",
				 (unsigned)rd->max_bytes);
	vio_start_done(v, st);
}

static void
vs_release(vio_dev_t *v)
{
	vs_rdata_t *rd = RD(v);

	rd->in_flight = FALSE;		/* the device is reset */
	if (rd->have_pages)
		vio_pages_free(rd->pg, 1 + VS_NDATA);
	rd->have_pages = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	udi_debug_printf("vioscsi: released (%u commands, %u errors, %u "
			 "refused)\n", (unsigned)rd->n_cmd, (unsigned)rd->n_err,
			 (unsigned)rd->n_refused);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_SCSI, "vioscsi",
	1UL << VIRTIO_F_EVENT_IDX, 0,
	VS_NVQ, { 8, 8, 32 },
	VS_OPS_INTR, VS_CB_INTR_ATTACH, VS_CB_INTR_EVENT, VS_CB_INTR_DETACH,
	VS_CB_GCB,
	vs_start, vs_running, vs_queue_intr, vs_config_changed, vs_release
};

/* ---- enumeration: target 0 LUN 0 ------------------------------------------ */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t val)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, val);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

/* n characters of INQUIRY data or of a literal, without trailing blanks */
static void
attr_str(udi_instance_attr_list_t *a, const char *name, const void *s,
	 udi_ubit8_t n)
{
	const udi_ubit8_t *p = s;

	while (n > 0 && (p[n - 1] == ' ' || p[n - 1] == 0))
		n--;
	udi_strcpy(a->attr_name, name);
	udi_memcpy(a->attr_value, p, n);
	a->attr_value[n] = 0;
	a->attr_length = (udi_ubit8_t)(n + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enum_answer(vs_rdata_t *rd, udi_enumerate_cb_t *cb)
{
	udi_instance_attr_list_t *a = cb->attr_list;

	if (!rd->v.running || rd->v.gone || !rd->present) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	attr32(a++, "scsi_bus", 0);
	attr32(a++, "scsi_target", 0);
	udi_strcpy(a->attr_name, "scsi_lun");
	udi_memset(a->attr_value, 0, 8);
	a->attr_length = 8;
	a->attr_type = UDI_ATTR_ARRAY8;
	a++;
	attr32(a++, "scsi_dev_type", rd->inq[0]);
	attr32(a++, "scsi_dev_pqual", 0);
	attr_str(a++, "scsi_vendor_id", rd->inq + 8, 8);
	attr_str(a++, "scsi_product_id", rd->inq + 16, 16);
	attr_str(a++, "scsi_product_rev", rd->inq + 32, 4);
	attr_str(a++, "identifier", rd->inq + 8, 28);	/* all three */
	attr_str(a++, "address_locator", "0", 1);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VS_OPS_SCSI);
}

static void
vs_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vs_rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->probed && rd->v.running && rd->enum_wait == NULL)
			rd->enum_wait = cb;	/* the INQUIRY first */
		else
			enum_answer(rd, cb);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL)
			break;
		rd->enum_new = cb;	/* nothing new comes */
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		break;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
}

/* ---- management ----------------------------------------------------------- */

static void
vs_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enum_drop(udi_enumerate_cb_t **p)
{
	udi_enumerate_cb_t *e = *p;

	*p = NULL;
	if (e != NULL)
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
}

static void
vs_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	vs_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->devmgmt_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	enum_drop(&rd->enum_wait);
	enum_drop(&rd->enum_new);
	if (rd->child_bound || rd->cur != NULL) {
		rd->devmgmt_wait = cb;	/* the PD's unbind first */
		return;
	}
	teardown(rd, cb);
}

static void
vs_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t vs_mgmt_ops = {
	vs_usage_ind,
	vs_enumerate_req,
	vs_devmgmt_req,
	vs_final_cleanup_req
};

static udi_scsi_hd_ops_t vs_scsi_ops = {
	vs_scsi_channel_event_ind,
	vs_scsi_bind_req,
	vs_scsi_unbind_req,
	vs_scsi_io_req,
	vs_scsi_ctl_req,
	vs_scsi_event_res
};

static const udi_ubit8_t vs_flags[8] = { 0 };

static udi_primary_init_t vs_primary_init = {
	&vs_mgmt_ops,
	vs_flags,
	0,			/* mgmt scratch */
	VS_N_ATTR,		/* enumeration attr list length */
	sizeof (vs_rdata_t),
	0,
	0
};

static udi_ops_init_t vs_ops_init_list[] = {
	{ VS_OPS_DEV, VS_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vs_flags },
	{ VS_OPS_SCSI, VS_META_SCSI, UDI_SCSI_HD_OPS_NUM, sizeof (vs_chan_t),
	  (udi_ops_vector_t *)&vs_scsi_ops, vs_flags },
	{ VS_OPS_INTR, VS_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, vs_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t vs_cb_init_list[] = {
	{ VS_CB_BUS_BIND, VS_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ VS_CB_INTR_ATTACH, VS_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ VS_CB_INTR_EVENT, VS_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ VS_CB_INTR_DETACH, VS_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t vs_gcb_init_list[] = {
	{ VS_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&vs_primary_init,
	NULL,
	vs_ops_init_list,
	vs_cb_init_list,
	vs_gcb_init_list,
	NULL
};
