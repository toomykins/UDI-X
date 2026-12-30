/*
 * drivers/udi_sd/sd.c -- SCSI disk component: a udi_scsi peripheral
 * driver (PD) for direct-access devices that offers one udi_x_blk (draft
 * 0.91) block device.  It is a child of any udi_scsi host adapter
 * (udi_umass, udi_ata, udi_dpt, future AHCI/NVMe front ends) and the
 * portable form of what the host SCSI mapper does OS-side.
 *
 * Written from SPC-3/SBC-3 (command and sense formats) and the
 * behaviour BSD sd(4) is known for (bring-up order, retry classes); no
 * code was ported.  See BLK_DESIGN.md section 2.3 and D7/D8.
 *
 * Bring-up (after udi_scsi_bind_ack), on the internal command slot:
 *   INQUIRY (removable bit, SPC version), TEST UNIT READY until ready
 *   (UNIT ATTENTION consumed, NOT READY waited out for up to 10 s, 02/3A
 *   = no medium), READ CAPACITY(10), READ CAPACITY(16) when the device
 *   is too large or claims SPC-3 (physical block exponent, lowest
 *   aligned LBA, LBPME = UNMAP), MODE SENSE(6) caching page (WP, DPOFUA,
 *   WCE; defaults WP 0, DPOFUA 0, WCE 1 if the device refuses).  The
 *   parent bind completes after bring-up, medium or not, and one child
 *   (blk_kind "disk") is enumerated.
 *
 * I/O: READ/WRITE(10), or (16) above 2^32 blocks or 65535 blocks; FUA
 * is the FUA bit when DPOFUA, else WRITE then SYNCHRONIZE CACHE; FLUSH
 * is SYNCHRONIZE CACHE(10) (a no-op without WCE; ILLEGAL REQUEST from it
 * clears WCE); DISCARD is UNMAP when LBPME.  SD_NSLOT commands in flight
 * to the HD, SD_QD requests accepted from the client.
 *
 * Errors (sense: fixed or descriptor format):
 *   06/29, 06/2A, ABORTED COMMAND, NO SENSE, transport errors, BUSY and
 *     TASK SET FULL: retried (bounded; BUSY after a pause; then TIMEOUT);
 *   02/04 (becoming ready etc.): retried after 200 ms, bounded (TIMEOUT);
 *   06/28 (medium may have changed) on a removable unit, 02/3A: the
 *     request fails MEDIA_CHANGED / NO_MEDIUM and the unit is probed
 *     again (TUR, capacity, mode) before any other request is sent; the
 *     generation is bumped and CHANGED is sent;
 *   03/xx MEDIUM ERROR: MEDIUM, `done' from the INFORMATION field;
 *   04/xx HARDWARE ERROR: retried twice, then HW_PROBLEM;
 *   05/21: RANGE; 05/20, 05/24: NOT_SUPPORTED; other 05: NOT_UNDERSTOOD;
 *   07/xx DATA PROTECT: READ_ONLY, the unit turns read-only (CHANGED);
 *   UDI_SCSI_STAT_NOT_PRESENT: gone: every request fails NOT_RESPONDING,
 *     and the GONE event follows once none is outstanding.
 * Removable units are polled with TEST UNIT READY every second when no
 * request is outstanding.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION 0x101
#ifndef UDI_SCSI_VERSION
#define UDI_SCSI_VERSION 0x101
#endif
#ifndef UDI_X_BLK_VERSION
#define UDI_X_BLK_VERSION 0x091
#endif
#include <udi.h>
#include <udi_scsi.h>
#include <udi_x_blk.h>

#define SD_SCSI_META		1
#define SD_BLK_META		2

#define SD_OPS_SCSI		1
#define SD_OPS_BLK		2

#define SD_CB_BIND		1
#define SD_CB_IO		2
#define SD_CB_EVENT		3
#define SD_CB_GCB		4

#define SD_NSLOT		4	/* client commands to the HD */
#define SD_INT			SD_NSLOT	/* the internal slot */
#define SD_QD			16	/* requests accepted per client */
#define SD_MAX_XFER		65536	/* bytes per READ/WRITE */
#define SD_MAX_UNMAP		65536	/* blocks per UNMAP */
#define SD_TIMEOUT		30000	/* ms, per command */
#define SD_RETRIES		4
#define SD_HW_RETRIES		2
#define SD_NOT_READY_TRIES	50	/* x 200 ms */
#define SD_POLL_MS		1000
#define SD_SENSE_LEN		32
#define SD_INQ_LEN		36
#define SD_IBUF			64

#ifdef SD_DEBUG
#define DPRINTF(args) udi_debug_printf args
#else
#define DPRINTF(args) ((void)0)
#endif

/* SCSI opcodes */
#define OP_TUR			0x00
#define OP_INQUIRY		0x12
#define OP_MODE_SENSE6		0x1A
#define OP_RC10			0x25
#define OP_READ10		0x28
#define OP_WRITE10		0x2A
#define OP_SYNC10		0x35
#define OP_UNMAP		0x42
#define OP_READ16		0x88
#define OP_WRITE16		0x8A
#define OP_SAI16		0x9E	/* READ CAPACITY(16) */

/* what a failed command means (classify) */
enum { C_OK, C_RETRY, C_RETRY_LATER, C_FAIL };

/* unit states */
enum { ST_BRINGUP, ST_READY, ST_NOMEDIUM, ST_GONE };

/* internal sequence steps */
enum { I_NONE, I_INQ, I_TUR, I_CAP10, I_CAP16, I_MODE, I_POLL };

struct sd_rdata;

typedef struct {
	udi_scsi_io_cb_t *io;		/* our cb to the HD */
	udi_x_blk_io_cb_t *req;		/* the client's request, or NULL */
	int		busy;
	int		tries, hw_tries, nr_tries;
	int		phase;		/* 1: FUA's SYNCHRONIZE CACHE */
	udi_ubit8_t	cdb[16];
	udi_ubit8_t	cdb_len;
	udi_ubit16_t	dir;		/* UDI_SCSI_DATA_IN/OUT or 0 */
	udi_ubit32_t	len;		/* data bytes */
	udi_ubit8_t	param[24];	/* UNMAP parameter list */
	/* last failure */
	udi_ubit32_t	sense;		/* key << 16 | asc << 8 | ascq */
	udi_ubit32_t	info;		/* INFORMATION (low 32 bits) */
	int		info_valid;
	udi_status_t	req_status;
	udi_ubit8_t	scsi_status;
} sd_slot_t;

/* child-bind channel context: starts like udi_child_chan_context_t */
typedef struct {
	struct sd_rdata *rd;
	udi_ubit32_t	child_ID;
} sd_chan_t;

typedef struct sd_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*bound_cb;	/* parent BOUND: completed after
					   bring-up */
	udi_scsi_bind_cb_t *bind_cb;
	udi_cb_t	*timer_cb;	/* media poll */
	int		poll_armed;
	udi_buf_path_t	path;
	int		have_path;
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_enumerate_cb_t *enum_new;
	int		enum_done;

	sd_slot_t	slot[SD_NSLOT + 1];
	int		nalloc;

	/* the unit */
	int		state;
	int		removable;
	udi_ubit8_t	inq_ver, dev_type;
	char		ident[UDI_X_BLK_IDENT_LEN];
	udi_ubit32_t	bs, blocks_lo, blocks_hi;
	udi_ubit8_t	phys_shift;
	udi_ubit16_t	align;
	int		wp, dpofua, wce, lbpme;
	udi_ubit32_t	gen;

	/* internal sequence */
	int		istep;
	int		reprobe;	/* a medium change: probe before I/O */
	int		reprobing;
	int		cap16_must;
	udi_ubit8_t	ibuf[SD_IBUF];

	/* the client */
	int		bound;		/* child bound */
	udi_x_blk_event_cb_t *ev_cb;
	int		ev_out;
	udi_ubit8_t	ev_pending;
	udi_x_blk_info_cb_t *cunbind;
	udi_x_blk_io_cb_t *q[SD_QD];
	int		qh, qn;
	int		outstanding;	/* accepted, not yet acked */
	unsigned	n_logged;
} sd_rdata_t;

/* ---- small helpers --------------------------------------------------------- */

static udi_ubit32_t
be32(const udi_ubit8_t *p)
{
	return ((udi_ubit32_t)p[0] << 24) | ((udi_ubit32_t)p[1] << 16) |
	       ((udi_ubit32_t)p[2] << 8) | p[3];
}

static void
put_be32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v >> 24);
	p[1] = (udi_ubit8_t)(v >> 16);
	p[2] = (udi_ubit8_t)(v >> 8);
	p[3] = (udi_ubit8_t)v;
}

static int
pow2_ok(udi_ubit32_t bs)
{
	return bs >= 512 && bs <= 65536 && (bs & (bs - 1)) == 0;
}

static sd_rdata_t *
rd_of_chan(udi_cb_t *gcb)
{
	return ((sd_chan_t *)gcb->context)->rd;
}

/* ---- events to the client -------------------------------------------------- */

static void
send_event(sd_rdata_t *rd, udi_ubit8_t ev)
{
	udi_x_blk_event_cb_t *cb;

	if (!rd->bound)
		return;
	/* GONE goes after the last outstanding request has been completed
	   (META_CATALOGUE.md 1.4); req_ack sends it then */
	if (rd->ev_out || rd->ev_cb == NULL ||
	    (ev == UDI_X_BLK_EV_GONE && rd->outstanding > 0)) {
		if (rd->ev_pending != UDI_X_BLK_EV_GONE)
			rd->ev_pending = ev;
		return;
	}
	cb = rd->ev_cb;
	rd->ev_cb = NULL;
	rd->ev_out = 1;
	cb->event = ev;
	cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
	cb->media_gen = rd->gen;
	cb->when.sec = cb->when.nsec = 0;	/* unknown (no env clock) */
	udi_x_blk_event_ind(cb);
}

/* ---- command issue (any slot) --------------------------------------------- */

static void slot_issue(sd_rdata_t *rd, sd_slot_t *s);

static void
issue_go(udi_cb_t *gcb, udi_buf_t *buf)
{
	sd_rdata_t *rd = gcb->context;
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	sd_slot_t *s = gcb->initiator_context;

	io->data_buf = buf;
	io->timeout = SD_TIMEOUT;
	io->flags = s->dir;
	io->attribute = UDI_SCSI_SIMPLE_TASK;
	io->cdb_len = s->cdb_len;
	udi_memcpy(io->cdb_ptr, s->cdb, s->cdb_len);
	(void)rd;
	udi_scsi_io_req(io);
}

/*
 * Send s->cdb.  Data: DATA_OUT takes io->data_buf as it is (the caller
 * put the client's buffer or the parameter list there); DATA_IN gets a
 * buffer of exactly s->len bytes.
 */
static void
slot_issue(sd_rdata_t *rd, sd_slot_t *s)
{
	udi_scsi_io_cb_t *io = s->io;
	udi_buf_t *b = io->data_buf;

	UDI_GCB(io)->initiator_context = s;
	if (s->dir == UDI_SCSI_DATA_IN) {
		if (b != NULL && b->buf_size == s->len) {
			issue_go(UDI_GCB(io), b);
			return;
		}
		io->data_buf = NULL;
		udi_buf_write(issue_go, UDI_GCB(io), NULL, s->len, b, 0,
			      b != NULL ? b->buf_size : 0, rd->path);
		return;
	}
	if (s->dir == 0 && b != NULL) {
		udi_buf_free(b);
		io->data_buf = NULL;
	}
	issue_go(UDI_GCB(io), io->data_buf);
}

static void
set_cdb(sd_slot_t *s, const udi_ubit8_t *c, udi_ubit8_t n, udi_ubit16_t dir,
	udi_ubit32_t len)
{
	udi_memset(s->cdb, 0, sizeof s->cdb);
	udi_memcpy(s->cdb, c, n);
	s->cdb_len = n;
	s->dir = dir;
	s->len = len;
}

/* ---- sense and classification ---------------------------------------------- */

static void
parse_sense(sd_slot_t *s, udi_buf_t *sb, udi_status_t sense_status)
{
	udi_ubit8_t b[SD_SENSE_LEN];
	udi_size_t n;

	s->sense = 0;
	s->info_valid = 0;
	if (sb == NULL)
		return;
	n = sb->buf_size < sizeof b ? sb->buf_size : sizeof b;
	udi_memset(b, 0, sizeof b);
	udi_buf_read(sb, 0, n, b);
	udi_buf_free(sb);
	if (sense_status != UDI_OK || n < 8)
		return;
	if ((b[0] & 0x7E) == 0x70 && n >= 14) {		/* fixed */
		s->sense = ((udi_ubit32_t)(b[2] & 0x0F) << 16) |
			   ((udi_ubit32_t)b[12] << 8) | b[13];
		if (b[0] & 0x80) {
			s->info = be32(b + 3);
			s->info_valid = 1;
		}
	} else if ((b[0] & 0x7E) == 0x72) {		/* descriptor */
		udi_size_t i = 8;

		s->sense = ((udi_ubit32_t)(b[1] & 0x0F) << 16) |
			   ((udi_ubit32_t)b[2] << 8) | b[3];
		while (i + 2 <= n && i + 2 + b[i + 1] <= n) {
			if (b[i] == 0x00 && b[i + 1] >= 10 && (b[i + 2] & 0x80)
			    && be32(b + i + 4) == 0) {
				s->info = be32(b + i + 8);
				s->info_valid = 1;
			}
			i += 2 + b[i + 1];
		}
	}
}

#define KEY(s)		((s) >> 16)
#define ASC(s)		(((s) >> 8) & 0xFF)

/*
 * What to do about a failed command: C_RETRY (now), C_RETRY_LATER (after
 * 200 ms), C_FAIL with *st.  Bounded by the slot's counters.  Medium
 * events are recorded in rd (reprobe, state).
 */
static int
classify(sd_rdata_t *rd, sd_slot_t *s, udi_status_t *st)
{
	udi_ubit32_t sn = s->sense;

	*st = UDI_STAT_HW_PROBLEM;
	if (s->req_status == UDI_SCSI_STAT_NOT_PRESENT) {
		*st = UDI_STAT_NOT_RESPONDING;	/* gone */
		return C_FAIL;
	}
	if (s->req_status == UDI_SCSI_STAT_NONZERO_STATUS_BYTE &&
	    (s->scsi_status == 0x08 || s->scsi_status == 0x28)) {
		/* BUSY, TASK SET FULL: wait and retry */
		*st = UDI_STAT_TIMEOUT;
		return ++s->tries <= SD_RETRIES ? C_RETRY_LATER : C_FAIL;
	}
	if (s->req_status == UDI_STAT_RESOURCE_UNAVAIL) {
		*st = UDI_STAT_RESOURCE_UNAVAIL;
		return ++s->tries <= SD_RETRIES ? C_RETRY_LATER : C_FAIL;
	}
	if (s->req_status != UDI_SCSI_STAT_NONZERO_STATUS_BYTE) {
		/* transport: timeout, phase error, link, resets */
		*st = s->req_status == UDI_STAT_TIMEOUT ? UDI_STAT_TIMEOUT :
			UDI_STAT_HW_PROBLEM;
		return ++s->tries <= SD_RETRIES ? C_RETRY : C_FAIL;
	}
	if (s->scsi_status != 0x02 || sn == 0) {
		/* odd status, or CHECK CONDITION without usable sense */
		return ++s->tries <= SD_RETRIES ? C_RETRY : C_FAIL;
	}
	switch (KEY(sn)) {
	case 0x0:				/* NO SENSE */
		return ++s->tries <= SD_RETRIES ? C_RETRY : C_FAIL;
	case 0x1:				/* RECOVERED ERROR */
		*st = UDI_OK;
		return C_OK;
	case 0x2:				/* NOT READY */
		if (ASC(sn) == 0x3A) {
			*st = UDI_X_BLK_STAT_NO_MEDIUM;
			if (rd->state == ST_READY)
				rd->reprobe = 1;
			return C_FAIL;
		}
		*st = UDI_STAT_TIMEOUT;		/* never became ready */
		return ++s->nr_tries <= SD_NOT_READY_TRIES ? C_RETRY_LATER :
			C_FAIL;
	case 0x3:				/* MEDIUM ERROR */
		*st = UDI_X_BLK_STAT_MEDIUM;
		return C_FAIL;
	case 0x4:				/* HARDWARE ERROR */
		*st = UDI_STAT_HW_PROBLEM;
		return ++s->hw_tries <= SD_HW_RETRIES ? C_RETRY : C_FAIL;
	case 0x5:				/* ILLEGAL REQUEST */
		*st = ASC(sn) == 0x21 ? UDI_X_BLK_STAT_RANGE :
		      ASC(sn) == 0x20 || ASC(sn) == 0x24 ?
		      UDI_STAT_NOT_SUPPORTED : UDI_STAT_NOT_UNDERSTOOD;
		return C_FAIL;
	case 0x6:				/* UNIT ATTENTION */
		if (ASC(sn) == 0x28 && rd->removable && s->req != NULL) {
			*st = UDI_X_BLK_STAT_MEDIA_CHANGED;
			rd->reprobe = 1;
			return C_FAIL;
		}
		if (ASC(sn) == 0x28 || ASC(sn) == 0x2A)
			rd->reprobe = s->req != NULL;	/* capacity may move */
		return ++s->tries <= SD_RETRIES ? C_RETRY : C_FAIL;
	case 0x7:				/* DATA PROTECT */
		*st = UDI_X_BLK_STAT_READ_ONLY;
		if (!rd->wp) {
			rd->wp = 1;
			send_event(rd, UDI_X_BLK_EV_CHANGED);
		}
		return C_FAIL;
	case 0xB:				/* ABORTED COMMAND */
		return ++s->tries <= SD_RETRIES ? C_RETRY : C_FAIL;
	default:
		return C_FAIL;
	}
}

/* ---- client requests ------------------------------------------------------- */

static void dispatch(sd_rdata_t *rd);
static void int_start(sd_rdata_t *rd, int step);
static void try_child_unbind(sd_rdata_t *rd);
static void try_unbind(sd_rdata_t *rd);
static void poll_arm(sd_rdata_t *rd);

static void
req_ack(sd_rdata_t *rd, udi_x_blk_io_cb_t *req, udi_status_t st,
	udi_ubit32_t done, udi_ubit32_t detail)
{
	req->done = st == UDI_OK ? req->count : done;
	req->detail = detail;
	rd->outstanding--;
	udi_x_blk_io_ack(req, st);
	if (rd->ev_pending == UDI_X_BLK_EV_GONE && rd->outstanding == 0 &&
	    rd->cunbind == NULL) {
		rd->ev_pending = 0;
		send_event(rd, UDI_X_BLK_EV_GONE);	/* re-pends if out */
	}
}

static udi_status_t
req_check(sd_rdata_t *rd, udi_x_blk_io_cb_t *io)
{
	udi_ubit32_t end_lo, end_hi;
	int wr = io->op == UDI_X_BLK_OP_WRITE ||
		 io->op == UDI_X_BLK_OP_DISCARD ||
		 io->op == UDI_X_BLK_OP_WRITE_ZEROES;

	switch (io->op) {
	case UDI_X_BLK_OP_FLUSH:
		if (io->lba_lo || io->lba_hi || io->count || io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_READ:
	case UDI_X_BLK_OP_DISCARD:
		if (io->flags)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_BLK_OP_WRITE:
	case UDI_X_BLK_OP_WRITE_ZEROES:
		if (io->flags & ~UDI_X_BLK_IO_FUA)
			return UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (rd->state == ST_GONE)
		return UDI_STAT_NOT_RESPONDING;
	if (io->media_gen != 0 && io->media_gen != rd->gen)
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (rd->state != ST_READY)
		return UDI_X_BLK_STAT_NO_MEDIUM;
	if (io->op == UDI_X_BLK_OP_FLUSH)
		return UDI_OK;
	if (io->count == 0)
		return UDI_X_BLK_STAT_RANGE;
	end_lo = io->lba_lo + io->count;
	end_hi = io->lba_hi + (end_lo < io->lba_lo);
	if (end_hi < io->lba_hi || end_hi > rd->blocks_hi ||
	    (end_hi == rd->blocks_hi && end_lo > rd->blocks_lo))
		return UDI_X_BLK_STAT_RANGE;
	if ((io->op == UDI_X_BLK_OP_READ || io->op == UDI_X_BLK_OP_WRITE) &&
	    io->count > SD_MAX_XFER / rd->bs)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (io->op == UDI_X_BLK_OP_WRITE_ZEROES)
		return UDI_STAT_NOT_SUPPORTED;
	if (io->op == UDI_X_BLK_OP_DISCARD) {
		if (!rd->lbpme)
			return UDI_STAT_NOT_SUPPORTED;
		if (io->count > SD_MAX_UNMAP)
			return UDI_STAT_NOT_UNDERSTOOD;
	}
	if (io->op == UDI_X_BLK_OP_WRITE &&
	    (io->data_buf == NULL ||
	     io->data_buf->buf_size != (udi_size_t)io->count * rd->bs))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (wr && rd->wp)
		return UDI_X_BLK_STAT_READ_ONLY;
	return UDI_OK;
}

static void
rw_cdb(sd_rdata_t *rd, sd_slot_t *s, udi_x_blk_io_cb_t *r)
{
	int w = r->op == UDI_X_BLK_OP_WRITE;
	udi_ubit8_t c[16];
	udi_ubit32_t len = r->count * rd->bs;

	udi_memset(c, 0, sizeof c);
	if (r->lba_hi == 0 && r->count <= 0xFFFF &&
	    r->lba_lo + r->count >= r->lba_lo) {
		c[0] = (udi_ubit8_t)(w ? OP_WRITE10 : OP_READ10);
		put_be32(c + 2, r->lba_lo);
		c[7] = (udi_ubit8_t)(r->count >> 8);
		c[8] = (udi_ubit8_t)r->count;
		if (w && (r->flags & UDI_X_BLK_IO_FUA) && rd->dpofua)
			c[1] = 0x08;
		set_cdb(s, c, 10, w ? UDI_SCSI_DATA_OUT : UDI_SCSI_DATA_IN,
			len);
	} else {
		c[0] = (udi_ubit8_t)(w ? OP_WRITE16 : OP_READ16);
		put_be32(c + 2, r->lba_hi);
		put_be32(c + 6, r->lba_lo);
		put_be32(c + 10, r->count);
		if (w && (r->flags & UDI_X_BLK_IO_FUA) && rd->dpofua)
			c[1] = 0x08;
		set_cdb(s, c, 16, w ? UDI_SCSI_DATA_OUT : UDI_SCSI_DATA_IN,
			len);
	}
}

static void
sync_cdb(sd_slot_t *s)
{
	udi_ubit8_t c[10];

	udi_memset(c, 0, sizeof c);
	c[0] = OP_SYNC10;
	set_cdb(s, c, 10, 0, 0);
}

static void unmap_go(udi_cb_t *gcb, udi_buf_t *buf);

/* start request r on client slot s */
static void
slot_start(sd_rdata_t *rd, sd_slot_t *s, udi_x_blk_io_cb_t *r)
{
	udi_ubit8_t c[10];

	s->busy = 1;
	s->req = r;
	s->tries = s->hw_tries = s->nr_tries = 0;
	s->phase = 0;
	switch (r->op) {
	case UDI_X_BLK_OP_READ:
		rw_cdb(rd, s, r);
		/* the client's buffer, if any, becomes the data buffer */
		if (s->io->data_buf != NULL)
			udi_buf_free(s->io->data_buf);
		s->io->data_buf = r->data_buf;
		r->data_buf = NULL;
		break;
	case UDI_X_BLK_OP_WRITE:
		rw_cdb(rd, s, r);
		if (s->io->data_buf != NULL)
			udi_buf_free(s->io->data_buf);
		s->io->data_buf = r->data_buf;
		r->data_buf = NULL;
		break;
	case UDI_X_BLK_OP_FLUSH:
		sync_cdb(s);
		break;
	case UDI_X_BLK_OP_DISCARD:
		udi_memset(s->param, 0, sizeof s->param);
		s->param[1] = 22;
		s->param[3] = 16;
		put_be32(s->param + 8, r->lba_hi);
		put_be32(s->param + 12, r->lba_lo);
		put_be32(s->param + 16, r->count);
		udi_memset(c, 0, sizeof c);
		c[0] = OP_UNMAP;
		c[8] = sizeof s->param;
		set_cdb(s, c, 10, UDI_SCSI_DATA_OUT, sizeof s->param);
		UDI_GCB(s->io)->initiator_context = s;
		udi_buf_write(unmap_go, UDI_GCB(s->io), s->param,
			      sizeof s->param, s->io->data_buf, 0,
			      s->io->data_buf != NULL ?
			      s->io->data_buf->buf_size : 0, rd->path);
		return;
	}
	slot_issue(rd, s);
}

static void
unmap_go(udi_cb_t *gcb, udi_buf_t *buf)
{
	sd_slot_t *s = gcb->initiator_context;

	s->io->data_buf = buf;
	issue_go(gcb, buf);
}

static void
slot_done(sd_rdata_t *rd, sd_slot_t *s, udi_status_t st, udi_ubit32_t done)
{
	udi_x_blk_io_cb_t *r = s->req;
	udi_scsi_io_cb_t *io = s->io;

	if (r->op == UDI_X_BLK_OP_READ && st == UDI_OK) {
		/* the data buffer goes to the client */
		r->data_buf = io->data_buf;
		io->data_buf = NULL;
	} else if (r->op == UDI_X_BLK_OP_WRITE && r->data_buf == NULL &&
		   io->data_buf != NULL) {
		r->data_buf = io->data_buf;	/* handed back */
		io->data_buf = NULL;
	}
	s->busy = 0;
	s->req = NULL;
	req_ack(rd, r, st, done, s->sense);
	dispatch(rd);
	try_child_unbind(rd);
	try_unbind(rd);
	poll_arm(rd);
}

static void
retry_tick(udi_cb_t *gcb)
{
	sd_rdata_t *rd = gcb->context;
	sd_slot_t *s = gcb->initiator_context;

	if (s == &rd->slot[SD_INT] || s->req != NULL)
		slot_issue(rd, s);
}

static void
retry_later(sd_slot_t *s)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = 200000000UL;
	udi_timer_start(retry_tick, UDI_GCB(s->io), t);
}

/* a client slot's command finished */
static void
client_result(sd_rdata_t *rd, sd_slot_t *s, int ok)
{
	udi_x_blk_io_cb_t *r = s->req;
	udi_status_t st = UDI_OK;
	udi_ubit32_t done = 0;
	int c;

	if (ok) {
		if (s->dir == UDI_SCSI_DATA_IN && (s->io->data_buf == NULL ||
		    s->io->data_buf->buf_size != s->len)) {
			/* short read: the device gave less than asked */
			s->req_status = UDI_STAT_DATA_UNDERRUN;
			s->scsi_status = 0;
			s->sense = 0;
			ok = 0;
		}
	}
	if (ok) {
		if (s->phase == 0 && r->op == UDI_X_BLK_OP_WRITE &&
		    (r->flags & UDI_X_BLK_IO_FUA) && !rd->dpofua && rd->wce) {
			/* FUA without DPOFUA: SYNCHRONIZE CACHE */
			r->data_buf = s->io->data_buf;
			s->io->data_buf = NULL;
			s->phase = 1;
			s->tries = s->hw_tries = s->nr_tries = 0;
			sync_cdb(s);
			slot_issue(rd, s);
			return;
		}
		slot_done(rd, s, UDI_OK, r->count);
		return;
	}
	c = classify(rd, s, &st);
	if (c == C_OK) {
		/* RECOVERED ERROR: as a success, with the same checks */
		client_result(rd, s, 1);
		return;
	}
	if ((r->op == UDI_X_BLK_OP_FLUSH || s->phase == 1) &&
	    KEY(s->sense) == 0x5) {
		/* no cache to synchronize */
		rd->wce = 0;
		slot_done(rd, s, UDI_OK, r->count);
		return;
	}
	if (c != C_FAIL && rd->state == ST_GONE)
		c = C_FAIL, st = UDI_STAT_NOT_RESPONDING;
	if (c == C_RETRY && (s->dir != UDI_SCSI_DATA_OUT ||
			     s->io->data_buf != NULL)) {
		slot_issue(rd, s);
		return;
	}
	if (c == C_RETRY_LATER && (s->dir != UDI_SCSI_DATA_OUT ||
				   s->io->data_buf != NULL)) {
		retry_later(s);
		return;
	}
	if (c != C_FAIL)
		st = UDI_STAT_HW_PROBLEM;	/* lost the data to retry */
	if (st == UDI_STAT_NOT_RESPONDING && rd->state != ST_GONE) {
		rd->state = ST_GONE;
		send_event(rd, UDI_X_BLK_EV_GONE);
	}
	if (st == UDI_X_BLK_STAT_MEDIUM && s->info_valid &&
	    r->lba_hi == 0 && s->info >= r->lba_lo &&
	    s->info - r->lba_lo < r->count)
		done = s->info - r->lba_lo;
	if (rd->n_logged++ < 8)
		udi_debug_printf("udi_sd: %s: op %d lba %u+%u failed: status "
				 "0x%x/0x%02x sense %06x -> 0x%x\n", rd->ident,
				 (int)r->op, (unsigned)r->lba_lo,
				 (unsigned)r->count, (unsigned)s->req_status,
				 (unsigned)s->scsi_status, (unsigned)s->sense,
				 (unsigned)st);
	slot_done(rd, s, st, done);
}

/* start queued requests on free slots, unless a reprobe must come first */
static void
dispatch(sd_rdata_t *rd)
{
	int i, busy = 0;

	for (i = 0; i < SD_NSLOT; i++)
		busy += rd->slot[i].busy;
	if (rd->reprobe && (rd->state == ST_GONE || rd->unbind_mgmt != NULL))
		rd->reprobe = 0;	/* nothing to probe: drain below */
	if (rd->reprobe) {
		/* drain, then probe the medium again */
		if (busy == 0 && !rd->slot[SD_INT].busy)
			int_start(rd, I_TUR);
		return;
	}
	if (rd->slot[SD_INT].busy && rd->reprobing)
		return;
	while (rd->qn > 0) {
		udi_x_blk_io_cb_t *r = rd->q[rd->qh];
		udi_status_t st;

		for (i = 0; i < SD_NSLOT && rd->slot[i].busy; i++)
			;
		if (i == SD_NSLOT)
			return;
		rd->qh = (rd->qh + 1) % SD_QD;
		rd->qn--;
		st = req_check(rd, r);	/* again: the medium may have moved */
		if (st != UDI_OK) {
			req_ack(rd, r, st, 0, 0);
			continue;
		}
		if (r->op == UDI_X_BLK_OP_FLUSH && !rd->wce) {
			req_ack(rd, r, UDI_OK, 0, 0);
			continue;
		}
		slot_start(rd, &rd->slot[i], r);
	}
}

/* ---- internal sequence: bring-up, reprobe, media poll ---------------------- */

static void int_step(sd_rdata_t *rd, int ok);

static void
ident_from_inq(sd_rdata_t *rd, const udi_ubit8_t *inq)
{
	static const struct { int off, n; } f[3] = { {8, 8}, {16, 16},
						      {32, 4} };
	int i, j, n, o = 0;

	udi_memset(rd->ident, 0, sizeof rd->ident);
	for (i = 0; i < 3; i++) {
		n = f[i].n;
		while (n > 0 && (inq[f[i].off + n - 1] == ' ' ||
				 inq[f[i].off + n - 1] == 0))
			n--;
		if (o > 0 && n > 0 && o < UDI_X_BLK_IDENT_LEN - 1)
			rd->ident[o++] = ' ';
		for (j = 0; j < n && o < UDI_X_BLK_IDENT_LEN - 1; j++) {
			char ch = (char)inq[f[i].off + j];

			rd->ident[o++] = ch >= 0x20 && ch < 0x7F ? ch : '?';
		}
	}
	if (o == 0)
		udi_strcpy(rd->ident, "SCSI disk");
}

static void
int_cmd(sd_rdata_t *rd, const udi_ubit8_t *c, udi_ubit8_t n, udi_ubit32_t len)
{
	sd_slot_t *s = &rd->slot[SD_INT];

	s->busy = 1;
	s->req = NULL;
	set_cdb(s, c, n, len ? UDI_SCSI_DATA_IN : 0, len);
	slot_issue(rd, s);
}

static void
int_start(sd_rdata_t *rd, int step)
{
	sd_slot_t *s = &rd->slot[SD_INT];
	udi_ubit8_t c[16];

	rd->istep = step;
	s->tries = s->hw_tries = s->nr_tries = 0;
	if (step == I_TUR && rd->state != ST_BRINGUP) {
		rd->reprobe = 0;
		rd->reprobing = 1;
	}
	udi_memset(c, 0, sizeof c);
	switch (step) {
	case I_INQ:
		c[0] = OP_INQUIRY;
		c[4] = SD_INQ_LEN;
		int_cmd(rd, c, 6, SD_INQ_LEN);
		return;
	case I_TUR:
	case I_POLL:
		int_cmd(rd, c, 6, 0);
		return;
	case I_CAP10:
		c[0] = OP_RC10;
		int_cmd(rd, c, 10, 8);
		return;
	case I_CAP16:
		c[0] = OP_SAI16;
		c[1] = 0x10;
		c[13] = 32;
		int_cmd(rd, c, 16, 32);
		return;
	case I_MODE:
		c[0] = OP_MODE_SENSE6;
		c[1] = 0x08;		/* DBD */
		c[2] = 0x08;		/* caching page, current values */
		c[4] = SD_IBUF;
		int_cmd(rd, c, 6, SD_IBUF);
		return;
	}
}

/* the internal sequence ends: publish the result */
static void
int_finish(sd_rdata_t *rd, int state)
{
	udi_cb_t *ev = rd->bound_cb;
	int first = rd->state == ST_BRINGUP;
	int was_gone = rd->state == ST_GONE;	/* GONE already sent */

	rd->slot[SD_INT].busy = 0;
	rd->istep = I_NONE;
	if (rd->state != ST_GONE)
		rd->state = state;
	if (state != ST_READY) {
		rd->blocks_lo = rd->blocks_hi = 0;
		rd->wp = 0;
	}
	if (was_gone)
		rd->reprobing = 0;
	if (first || rd->reprobing) {
		rd->gen++;
		if (rd->gen == 0)
			rd->gen = 1;
	}
	/* two calls: udi_debug_printf cuts lines at 100 bytes */
	udi_debug_printf("udi_sd: %s: %s%s: %u%s blocks of %u, ", rd->ident,
			 first ? "" : "re-probed: ",
			 rd->state == ST_READY ? "ready" :
			 rd->state == ST_GONE ? "gone" : "no medium",
			 (unsigned)rd->blocks_lo,
			 rd->blocks_hi ? " (+hi)" : "", (unsigned)rd->bs);
	udi_debug_printf("%s%s%s, gen %u\n", rd->wp ? "read-only" :
			 "writable", rd->wce ? ", write cache" : "",
			 rd->removable ? ", removable" : "",
			 (unsigned)rd->gen);
	if (first) {
		rd->bound_cb = NULL;
		udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
					   UDI_OK);
	} else if (rd->reprobing) {
		rd->reprobing = 0;
		if (rd->state == ST_GONE)
			send_event(rd, UDI_X_BLK_EV_GONE);
		else
			send_event(rd, UDI_X_BLK_EV_CHANGED);
	}
	dispatch(rd);
	try_unbind(rd);
	poll_arm(rd);
}

/*
 * The internal slot goes idle without a result to publish (a media poll):
 * every such exit comes here, so an unbind waiting for the slot goes on.
 */
static void
int_idle(sd_rdata_t *rd, int want_reprobe)
{
	rd->slot[SD_INT].busy = 0;
	rd->istep = I_NONE;
	if (want_reprobe && rd->unbind_mgmt == NULL && rd->state != ST_GONE)
		rd->reprobe = 1;
	dispatch(rd);
	try_unbind(rd);
	poll_arm(rd);
}

static void
int_step(sd_rdata_t *rd, int ok)
{
	sd_slot_t *s = &rd->slot[SD_INT];
	udi_ubit8_t *b = rd->ibuf;
	udi_status_t st;
	udi_size_t n = 0;
	int c = C_OK;

	if (ok && s->dir == UDI_SCSI_DATA_IN && s->io->data_buf != NULL) {
		n = s->io->data_buf->buf_size < SD_IBUF ?
			s->io->data_buf->buf_size : SD_IBUF;
		udi_memset(b, 0, SD_IBUF);
		udi_buf_read(s->io->data_buf, 0, n, b);
	}
	if (!ok) {
		int keep = rd->reprobe;

		if (s->req_status == UDI_SCSI_STAT_NOT_PRESENT) {
			int_finish(rd, ST_GONE);
			return;
		}
		/* the steps below act on medium changes themselves */
		c = classify(rd, s, &st);
		rd->reprobe = keep;
		if (c == C_OK)
			ok = 1;
	}
	switch (rd->istep) {
	case I_INQ:
		if (!ok || n < 36) {
			if (c == C_RETRY) {
				slot_issue(rd, s);
				return;
			}
			udi_memset(b, 0, 36);
			udi_debug_printf("udi_sd: INQUIRY failed\n");
		}
		rd->dev_type = b[0] & 0x1F;
		rd->removable = (b[1] & 0x80) != 0;
		rd->inq_ver = b[2];
		ident_from_inq(rd, b);
		int_start(rd, I_TUR);
		return;
	case I_TUR:
	case I_POLL:
		if (ok) {
			if (rd->istep == I_POLL) {
				/* NOMEDIUM: a medium went in */
				int_idle(rd, rd->state == ST_NOMEDIUM);
				return;
			}
			int_start(rd, I_CAP10);
			return;
		}
		if (KEY(s->sense) == 0x2 && ASC(s->sense) == 0x3A) {
			if (rd->istep == I_POLL && rd->state == ST_NOMEDIUM) {
				int_idle(rd, 0);
				return;
			}
			if (rd->istep == I_POLL)
				rd->reprobing = 1;	/* removed */
			int_finish(rd, ST_NOMEDIUM);
			return;
		}
		if (KEY(s->sense) == 0x6 && rd->istep == I_POLL) {
			/* the medium may have changed: probe it */
			int_idle(rd, 1);
			return;
		}
		if (c == C_RETRY) {
			slot_issue(rd, s);
			return;
		}
		if (c == C_RETRY_LATER) {
			retry_later(s);
			return;
		}
		if (rd->istep == I_POLL) {
			int_idle(rd, 0);
			return;
		}
		udi_debug_printf("udi_sd: %s: not ready (status 0x%x, sense "
				 "%06x)\n", rd->ident,
				 (unsigned)s->req_status, (unsigned)s->sense);
		int_finish(rd, ST_NOMEDIUM);
		return;
	case I_CAP10:
		if (!ok || n < 8) {
			if (c == C_RETRY) {
				slot_issue(rd, s);
				return;
			}
			int_finish(rd, ST_NOMEDIUM);
			return;
		}
		rd->bs = be32(b + 4);
		rd->phys_shift = 0;
		rd->align = 0;
		rd->lbpme = 0;
		rd->cap16_must = be32(b) == 0xFFFFFFFFUL;
		if (!rd->cap16_must) {
			rd->blocks_lo = be32(b) + 1;
			rd->blocks_hi = rd->blocks_lo == 0;
		}
		if (rd->cap16_must || rd->inq_ver >= 5) {
			int_start(rd, I_CAP16);
			return;
		}
		if (!pow2_ok(rd->bs)) {
			udi_debug_printf("udi_sd: %s: block size %u not "
					 "supported\n", rd->ident,
					 (unsigned)rd->bs);
			int_finish(rd, ST_NOMEDIUM);
			return;
		}
		int_start(rd, I_MODE);
		return;
	case I_CAP16:
		if (ok && n >= 16) {
			rd->blocks_hi = be32(b);
			rd->blocks_lo = be32(b + 4) + 1;
			if (rd->blocks_lo == 0)
				rd->blocks_hi++;
			rd->bs = be32(b + 8);
			rd->phys_shift = b[13] & 0x0F;
			rd->lbpme = (b[14] & 0x80) != 0;
			rd->align = (udi_ubit16_t)(((b[14] & 0x3F) << 8) |
						   b[15]);
		} else if (c == C_RETRY) {
			slot_issue(rd, s);
			return;
		} else if (rd->cap16_must) {
			int_finish(rd, ST_NOMEDIUM);
			return;
		}
		if (!pow2_ok(rd->bs)) {
			udi_debug_printf("udi_sd: %s: block size %u not "
					 "supported\n", rd->ident,
					 (unsigned)rd->bs);
			int_finish(rd, ST_NOMEDIUM);
			return;
		}
		int_start(rd, I_MODE);
		return;
	case I_MODE:
		if (c == C_RETRY && !ok) {
			slot_issue(rd, s);
			return;
		}
		if (ok && n >= 4) {
			udi_size_t pg = 4 + b[3];

			rd->wp = (b[2] & 0x80) != 0;
			rd->dpofua = (b[2] & 0x10) != 0;
			rd->wce = 1;
			if (pg + 3 <= n && (b[pg] & 0x3F) == 0x08)
				rd->wce = (b[pg + 2] & 0x04) != 0;
		} else {
			rd->wp = 0;
			rd->dpofua = 0;
			rd->wce = 1;
		}
		int_finish(rd, ST_READY);
		return;
	default:
		s->busy = 0;
		return;
	}
}

/* ---- media polling (removable units) --------------------------------------- */

static void
poll_tick(udi_cb_t *gcb)
{
	sd_rdata_t *rd = gcb->context;
	int i;

	rd->poll_armed = 0;
	if (rd->unbind_mgmt != NULL || rd->state == ST_GONE)
		return;
	for (i = 0; i <= SD_NSLOT; i++)
		if (rd->slot[i].busy) {
			poll_arm(rd);	/* busy: the I/O will tell */
			return;
		}
	if (rd->reprobe) {
		dispatch(rd);
		return;
	}
	int_start(rd, I_POLL);
}

static void
poll_arm(sd_rdata_t *rd)
{
	udi_time_t t;

	if (!rd->removable || rd->poll_armed || rd->unbind_mgmt != NULL ||
	    rd->state == ST_GONE || rd->state == ST_BRINGUP ||
	    rd->timer_cb == NULL)
		return;
	rd->poll_armed = 1;
	t.seconds = SD_POLL_MS / 1000;
	t.nanoseconds = (SD_POLL_MS % 1000) * 1000000UL;
	udi_timer_start(poll_tick, rd->timer_cb, t);
}

/* ---- udi_scsi PD ops ------------------------------------------------------ */

static void
sd_io_ack(udi_scsi_io_cb_t *io)
{
	sd_rdata_t *rd = UDI_GCB(io)->context;
	sd_slot_t *s = UDI_GCB(io)->initiator_context;

	s->req_status = UDI_OK;
	s->scsi_status = 0;
	s->sense = 0;
	if (s == &rd->slot[SD_INT])
		int_step(rd, 1);
	else
		client_result(rd, s, 1);
}

static void
sd_io_nak(udi_scsi_io_cb_t *io, udi_status_t req_status,
	  udi_ubit8_t scsi_status, udi_ubit8_t sense_status,
	  udi_buf_t *sense_buf)
{
	sd_rdata_t *rd = UDI_GCB(io)->context;
	sd_slot_t *s = UDI_GCB(io)->initiator_context;

	s->req_status = req_status;
	s->scsi_status = scsi_status;
	parse_sense(s, sense_buf, sense_status);
	if (req_status == UDI_SCSI_STAT_NOT_PRESENT && rd->state != ST_GONE &&
	    rd->state != ST_BRINGUP) {
		rd->state = ST_GONE;
		send_event(rd, UDI_X_BLK_EV_GONE);
	}
	if (s == &rd->slot[SD_INT])
		int_step(rd, 0);
	else
		client_result(rd, s, 0);
}

static void
sd_bind_ack(udi_scsi_bind_cb_t *cb, udi_ubit32_t hd_timeout_increase,
	    udi_status_t status)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;

	(void)hd_timeout_increase;
	if (status != UDI_OK) {
		udi_cb_t *ev = rd->bound_cb;

		udi_debug_printf("udi_sd: SCSI bind failed (0x%x)\n",
				 (unsigned)status);
		rd->bound_cb = NULL;
		udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t),
					   status);
		return;
	}
	int_start(rd, I_INQ);
}

static void
sd_unbind_ack(udi_scsi_bind_cb_t *cb)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->bind_cb = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
sd_ctl_ack(udi_scsi_ctl_cb_t *cb, udi_status_t status)
{
	(void)status;
	udi_cb_free(UDI_GCB(cb));
}

static void
sd_event_ind(udi_scsi_event_cb_t *cb)
{
	udi_scsi_event_res(cb);
}

static void alloc_step(sd_rdata_t *rd, udi_cb_t *gcb);

static void
io_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sd_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->slot[rd->nalloc].io = UDI_MCB(new_cb, udi_scsi_io_cb_t);
	rd->slot[rd->nalloc].io->data_buf = NULL;
	rd->nalloc++;
	alloc_step(rd, gcb);
}

static void
gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sd_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_cb = new_cb;
	alloc_step(rd, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	sd_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = 1;
	alloc_step(rd, gcb);
}

static void
alloc_step(sd_rdata_t *rd, udi_cb_t *gcb)
{
	if (rd->nalloc <= SD_NSLOT)
		udi_cb_alloc(io_got, gcb, SD_CB_IO,
			     UDI_GCB(rd->bind_cb)->channel);
	else if (rd->timer_cb == NULL)
		udi_cb_alloc(gcb_got, gcb, SD_CB_GCB, UDI_NULL_CHANNEL);
	else if (!rd->have_path)
		udi_buf_path_alloc(path_got, gcb);
	else
		udi_scsi_bind_req(rd->bind_cb, 0, SD_NSLOT + 1, SD_SENSE_LEN,
				  0);
}

static void
sd_scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = UDI_GCB(cb);
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_scsi_bind_cb_t);
	rd->state = ST_BRINGUP;
	rd->gen = 0;
	rd->bs = 512;
	udi_strcpy(rd->ident, "SCSI disk");
	alloc_step(rd, UDI_GCB(cb));
}

/* ---- udi_x_blk provider ops (the child) --------------------------------------- */

static void
fill_info(sd_rdata_t *rd, udi_x_blk_info_cb_t *cb)
{
	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = SD_QD;
	cb->n_ind = 1;
	cb->instance_flags = UDI_X_INST_REMOVABLE;	/* NOT_PRESENT: gone */
	cb->flags = (rd->wp ? UDI_X_BLK_F_READ_ONLY : 0) |
		    (rd->removable ? UDI_X_BLK_F_REMOVABLE : 0) |
		    (rd->state != ST_READY ? UDI_X_BLK_F_NO_MEDIUM : 0) |
		    (rd->state == ST_GONE ? UDI_X_BLK_F_GONE : 0) |
		    (rd->wce ? UDI_X_BLK_F_FLUSH : 0) |
		    (rd->dpofua ? UDI_X_BLK_F_FUA : 0) |
		    (rd->lbpme ? UDI_X_BLK_F_DISCARD : 0);
	cb->block_size = rd->bs;
	cb->blocks_lo = rd->state == ST_READY ? rd->blocks_lo : 0;
	cb->blocks_hi = rd->state == ST_READY ? rd->blocks_hi : 0;
	cb->media_gen = rd->gen;
	cb->max_transfer = SD_MAX_XFER / rd->bs;
	cb->opt_transfer = 0;
	cb->max_discard = rd->lbpme ? SD_MAX_UNMAP : 0;
	cb->discard_gran = 1;
	cb->align_offset = rd->align;
	cb->phys_shift = rd->phys_shift;
	cb->reserved = 0;
	udi_memcpy(cb->ident, rd->ident, UDI_X_BLK_IDENT_LEN);
}

static void
sd_blk_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sd_rdata_t *rd = rd_of_chan(gcb);
	udi_x_blk_info_cb_t *cb = UDI_MCB(gcb, udi_x_blk_info_cb_t);

	new_cb->context = gcb->context;
	rd->ev_cb = UDI_MCB(new_cb, udi_x_blk_event_cb_t);
	rd->bound = 1;
	rd->ev_pending = 0;
	fill_info(rd, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
}

static void
sd_blk_bind_req(udi_x_blk_info_cb_t *cb)
{
	sd_rdata_t *rd = rd_of_chan(UDI_GCB(cb));

	if (rd->bound || cb->meta_version != UDI_X_BLK_VERSION) {
		udi_status_t st = rd->bound ? UDI_STAT_CANNOT_BIND :
			UDI_STAT_ATTR_MISMATCH;

		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, st);
		return;
	}
	udi_cb_alloc(ev_got, UDI_GCB(cb), SD_CB_EVENT, UDI_GCB(cb)->channel);
}

static void
try_child_unbind(sd_rdata_t *rd)
{
	udi_x_blk_info_cb_t *cb = rd->cunbind;

	if (cb == NULL || rd->outstanding > 0 || rd->ev_out)
		return;
	rd->cunbind = NULL;
	if (rd->ev_cb != NULL) {
		udi_cb_free(UDI_GCB(rd->ev_cb));
		rd->ev_cb = NULL;
	}
	rd->bound = 0;
	rd->ev_pending = 0;
	udi_x_blk_unbind_ack(cb);
	try_unbind(rd);
}

static void
sd_blk_unbind_req(udi_x_blk_info_cb_t *cb)
{
	sd_rdata_t *rd = rd_of_chan(UDI_GCB(cb));
	udi_x_blk_io_cb_t *r;

	rd->cunbind = cb;
	/* queued requests end TERMINATED (META_CATALOGUE.md 1.5); those
	   at the HD finish */
	while (rd->qn > 0) {
		r = rd->q[rd->qh];
		rd->qh = (rd->qh + 1) % SD_QD;
		rd->qn--;
		req_ack(rd, r, UDI_STAT_TERMINATED, 0, 0);
	}
	try_child_unbind(rd);
}

static void
sd_blk_info_req(udi_x_blk_info_cb_t *cb)
{
	fill_info(rd_of_chan(UDI_GCB(cb)), cb);
	udi_x_blk_info_ack(cb, UDI_OK);
}

static void
sd_blk_io_req(udi_x_blk_io_cb_t *io)
{
	sd_rdata_t *rd = rd_of_chan(UDI_GCB(io));
	udi_status_t st;

	rd->outstanding++;
	if (rd->cunbind != NULL)
		st = UDI_STAT_TERMINATED;
	else if (rd->qn >= SD_QD || rd->outstanding > SD_QD)
		st = UDI_STAT_BUSY;
	else if ((rd->reprobe || rd->reprobing) && rd->state != ST_GONE)
		st = UDI_OK;		/* checked at dispatch */
	else
		st = req_check(rd, io);
	if (st != UDI_OK) {
		req_ack(rd, io, st, 0, 0);
		return;
	}
	rd->q[(rd->qh + rd->qn) % SD_QD] = io;
	rd->qn++;
	dispatch(rd);
}

static void
sd_blk_event_res(udi_x_blk_event_cb_t *cb)
{
	sd_rdata_t *rd = rd_of_chan(UDI_GCB(cb));
	udi_ubit8_t ev;

	rd->ev_out = 0;
	rd->ev_cb = cb;
	if (rd->ev_pending && rd->cunbind == NULL) {
		ev = rd->ev_pending;
		rd->ev_pending = 0;
		send_event(rd, ev);
		return;
	}
	try_child_unbind(rd);
}

/* ---- management -------------------------------------------------------------- */

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
sd_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
sd_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char id[UDI_X_BLK_IDENT_LEN + 1];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_memcpy(id, rd->ident, UDI_X_BLK_IDENT_LEN);
		id[UDI_X_BLK_IDENT_LEN] = 0;
		attr_str(a++, "blk_kind", "disk");
		attr_str(a++, "identifier", id);
		attr_str(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SD_OPS_BLK);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_NEW:
		/* the child never changes: park it */
		if (rd->enum_new != NULL || rd->unbind_mgmt != NULL) {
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
try_unbind(sd_rdata_t *rd)
{
	int i;

	if (rd->unbind_mgmt == NULL || rd->bind_cb == NULL ||
	    rd->bound || rd->outstanding > 0)
		return;
	for (i = 0; i <= SD_NSLOT; i++)
		if (rd->slot[i].busy)
			return;
	udi_scsi_unbind_req(rd->bind_cb);
}

static void
sd_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_cb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->enum_new != NULL) {
		udi_enumerate_cb_t *e = rd->enum_new;

		rd->enum_new = NULL;
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	}
	rd->unbind_mgmt = cb;
	rd->reprobe = 0;
	if (rd->poll_armed) {
		udi_timer_cancel(rd->timer_cb);
		rd->poll_armed = 0;
	}
	try_unbind(rd);
}

static void
sd_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	sd_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	for (i = 0; i < rd->nalloc; i++) {
		if (rd->slot[i].io->data_buf != NULL)
			udi_buf_free(rd->slot[i].io->data_buf);
		udi_cb_free(UDI_GCB(rd->slot[i].io));
	}
	rd->nalloc = 0;
	if (rd->timer_cb != NULL)
		udi_cb_free(rd->timer_cb);
	if (rd->ev_cb != NULL)
		udi_cb_free(UDI_GCB(rd->ev_cb));
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------- */

static udi_mgmt_ops_t sd_mgmt_ops = {
	sd_usage_ind,
	sd_enumerate_req,
	sd_devmgmt_req,
	sd_final_cleanup_req
};

static udi_scsi_pd_ops_t sd_scsi_ops = {
	sd_scsi_channel_event_ind,
	sd_bind_ack,
	sd_unbind_ack,
	sd_io_ack,
	sd_io_nak,
	sd_ctl_ack,
	sd_event_ind
};

static udi_x_blk_provider_ops_t sd_blk_ops = {
	sd_blk_channel_event_ind,
	sd_blk_bind_req,
	sd_blk_unbind_req,
	sd_blk_info_req,
	sd_blk_io_req,
	sd_blk_event_res
};

static const udi_ubit8_t sd_flags[7] = { 0 };

static udi_primary_init_t sd_primary_init = {
	&sd_mgmt_ops,
	sd_flags,
	0,
	3,			/* enumeration attributes */
	sizeof (sd_rdata_t),
	0,
	0
};

static udi_ops_init_t sd_ops_init_list[] = {
	{ SD_OPS_SCSI, SD_SCSI_META, UDI_SCSI_PD_OPS_NUM, 0,
	  (udi_ops_vector_t *)&sd_scsi_ops, sd_flags },
	{ SD_OPS_BLK, SD_BLK_META, UDI_X_BLK_PROVIDER_OPS_NUM,
	  sizeof (sd_chan_t), (udi_ops_vector_t *)&sd_blk_ops, sd_flags },
	{ 0 }
};

static udi_cb_init_t sd_cb_init_list[] = {
	{ SD_CB_BIND, SD_SCSI_META, UDI_SCSI_BIND_CB_NUM, 0, 0, NULL },
	{ SD_CB_IO, SD_SCSI_META, UDI_SCSI_IO_CB_NUM, 0, 16, NULL },
	{ SD_CB_EVENT, SD_BLK_META, UDI_X_BLK_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t sd_gcb_init_list[] = {
	{ SD_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&sd_primary_init,
	NULL,
	sd_ops_init_list,
	sd_cb_init_list,
	sd_gcb_init_list,
	NULL
};
