/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sr/sr.c -- UDI driver for CD, DVD and Blu-ray drives: a udi_scsi
 * peripheral driver for device type 5. It offers the disc as a read-only
 * udi_x_blk device and the tray as a udi_gio device (sr_tray.h). Written from
 * SPC-4 and MMC-6. See PROVENANCE.md. One region, strict C90.
 *
 * An optical drive has one head, so the driver sends one command at a time.
 * run() picks the next piece of work whenever that slot is free:
 *
 *   A_SCAN    looks at the drive: at bind, once a second, and when a command
 *             reported a medium change. GET EVENT STATUS NOTIFICATION and TEST
 *             UNIT READY say whether anything changed. If so the rest follows:
 *             GET CONFIGURATION, READ CAPACITY and the lock. The new state is
 *             published with a new media_gen.
 *   A_READ    one READ(10) for the block client.
 *   A_TRAY    one operation for the tray client.
 *   A_UNLOCK  releases the tray after its client has gone.
 *
 * Requests that wait while a changed medium is examined are checked against
 * the new one before they start, so a read never crosses a disc change.
 */

#define UDI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_BLK_VERSION	0x091
#include <udi.h>
#include <udi_scsi.h>
#include <udi_x_blk.h>
#include "sr_tray.h"

#define META_SCSI	1
#define META_BLK	2
#define META_GIO	3

#define OPS_SCSI	1
#define OPS_BLK		2
#define OPS_TRAY	3

#define CB_BIND		1
#define CB_IO		2
#define CB_BLK_EVENT	3
#define CB_TRAY_EVENT	4
#define CB_GCB		5

#define CHILD_BLK	0
#define CHILD_TRAY	1

#define QUEUE		16	/* block requests waiting */
#define MAX_XFER	65536UL	/* bytes per READ(10) */
#define CMD_MS		30000	/* a drive may retry a bad block for long */
#define SENSE_LEN	32
#define INQ_LEN		36
#define RETRIES		3	/* at once: transport and drive errors */
#define WAITS		10	/* 200 ms apart: busy, or spinning up */
#define WAIT_MS		200
#define POLL_MS		1000

/* SPC-4, MMC-6 */
#define TEST_UNIT_READY		0x00
#define INQUIRY			0x12
#define START_STOP_UNIT		0x1B
#define PREVENT_ALLOW		0x1E
#define READ_CAPACITY		0x25
#define READ_10			0x28
#define READ_TOC		0x43
#define GET_CONFIGURATION	0x46
#define GET_EVENT_STATUS	0x4A
#define SCSI_CHECK		0x02
#define SCSI_BUSY		0x08
#define SCSI_TASK_SET_FULL	0x28
#define DEV_TYPE_CDROM		5

enum { A_IDLE, A_SCAN, A_READ, A_TRAY, A_UNLOCK, A_CLOSED };
enum { S_INQUIRY, S_EVENT, S_READY, S_PROFILE, S_CAPACITY, S_LOCK };

/* DISC: readable. BAD: there is one, but its blocks cannot be used. */
enum { M_UNKNOWN, M_NONE, M_BAD, M_DISC, M_GONE };

/* what to do about a failed command */
enum { V_AGAIN, V_LATER, V_FAIL };

struct rdata;

typedef struct {
	struct rdata	*rd;		/* as in udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct rdata {
	udi_init_context_t init_context;
	udi_channel_event_cb_t *bound_cb;	/* until the first scan is over */
	udi_scsi_bind_cb_t *bind_cb;
	udi_boolean_t	scsi_bound;
	udi_scsi_io_cb_t *io;
	udi_cb_t	*poll_gcb, *wait_gcb;
	udi_boolean_t	polling, waiting;	/* their timers run */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_mgmt_cb_t	*unbind;
	udi_enumerate_cb_t *enum_new;
	udi_ubit32_t	enum_next;

	/* the command slot */
	int		act;
	udi_ubit8_t	cdb[10];
	udi_ubit8_t	cdb_len;
	udi_ubit32_t	len;		/* bytes from the drive */
	int		tries, waits;
	udi_ubit32_t	timeout;	/* ms */
	udi_status_t	status;		/* of the failed command, */
	udi_ubit8_t	scsi_status;
	udi_ubit32_t	sense;		/* key << 16 | asc << 8 | ascq */
	udi_ubit8_t	data[INQ_LEN];	/* the start of a scan's answer */
	udi_size_t	n_data;

	/* the scan */
	int		step;
	udi_boolean_t	want_scan;	/* a command noticed a change */
	udi_boolean_t	want_poll;
	udi_boolean_t	changed;	/* go on to the end and publish */
	int		restarts;
	udi_boolean_t	no_events, no_profile;	/* not supported */

	/* the drive */
	char		ident[UDI_X_BLK_IDENT_LEN];
	int		medium;
	udi_ubit32_t	gen, blocks, bs;
	udi_ubit16_t	profile;
	udi_boolean_t	open;
	udi_boolean_t	locked, want_lock;	/* in the drive; by the client */

	/* the block client */
	udi_boolean_t	blk_bound;
	udi_x_blk_info_cb_t *blk_unbind;
	udi_x_blk_io_cb_t *q[QUEUE];
	unsigned	q_head, q_n;
	udi_x_blk_io_cb_t *cur;
	udi_x_blk_event_cb_t *blk_ev;	/* NULL while the client has it */
	udi_ubit8_t	blk_pending;

	/* the tray client */
	udi_boolean_t	tray_bound;
	udi_gio_bind_cb_t *tray_unbind;
	udi_gio_xfer_cb_t *tq[SR_TRAY_QUEUE];
	unsigned	tq_head, tq_n;
	udi_gio_xfer_cb_t *tcur;
	udi_gio_event_cb_t *tray_ev;
	udi_ubit8_t	tray_pending;	/* a bit for each SR_EV_ code */
	udi_ubit8_t	answer[SR_STATUS_LEN];

	udi_ubit32_t	n_read, n_failed;
} rdata_t;

static void run(rdata_t *rd);
static void scan_step(rdata_t *rd, int step);
static void command_done(rdata_t *rd, udi_boolean_t ok);

static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] << 24 | (udi_ubit32_t)p[1] << 16 |
	       (udi_ubit32_t)p[2] << 8 | p[3];
}

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)(v >> 24);
	p[1] = (udi_ubit8_t)(v >> 16);
	p[2] = (udi_ubit8_t)(v >> 8);
	p[3] = (udi_ubit8_t)v;
}

static udi_time_t
ms_time(udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	return t;
}

/* ---- one command to the drive ---------------------------------------------- */

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_scsi_io_cb_t *io = rd->io;

	io->data_buf = buf;
	io->timeout = rd->timeout;
	io->flags = rd->len ? UDI_SCSI_DATA_IN : 0;
	io->attribute = UDI_SCSI_SIMPLE_TASK;
	io->cdb_len = rd->cdb_len;
	udi_memcpy(io->cdb_ptr, rd->cdb, rd->cdb_len);
	udi_scsi_io_req(io);
}

/* Send rd->cdb with a buffer of exactly rd->len bytes. Used for retries too. */
static void
issue(rdata_t *rd)
{
	udi_buf_t *buf = rd->io->data_buf;

	rd->io->data_buf = NULL;
	if (rd->len != 0 && (buf == NULL || buf->buf_size != rd->len)) {
		udi_buf_write(send, UDI_GCB(rd->io), NULL, rd->len, buf, 0,
			      buf != NULL ? buf->buf_size : 0, rd->path);
		return;
	}
	if (rd->len == 0 && buf != NULL) {
		udi_buf_free(buf);
		buf = NULL;
	}
	send(UDI_GCB(rd->io), buf);
}

/* A new command. Its CDB is all zero, apart from what the caller sets. */
static udi_ubit8_t *
new_cdb(rdata_t *rd, udi_ubit8_t op, udi_ubit8_t cdb_len, udi_ubit32_t len)
{
	udi_memset(rd->cdb, 0, sizeof rd->cdb);
	rd->cdb[0] = op;
	rd->cdb_len = cdb_len;
	rd->len = len;
	rd->tries = rd->waits = 0;
	return rd->cdb;
}

static void
lock_cmd(rdata_t *rd, udi_boolean_t lock)
{
	new_cdb(rd, PREVENT_ALLOW, 6, 0)[4] = lock ? 1 : 0;
	issue(rd);
}

static void
waited(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->waiting = FALSE;
	issue(rd);
}

/* The sense key and codes, from the fixed or the descriptor format. */
static udi_ubit32_t
sense_code(udi_buf_t *buf)
{
	udi_ubit8_t s[SENSE_LEN];
	udi_size_t n = buf->buf_size < sizeof s ? buf->buf_size : sizeof s;

	udi_memset(s, 0, sizeof s);
	udi_buf_read(buf, 0, n, s);
	if ((s[0] & 0x7E) == 0x70 && n >= 14)
		return (udi_ubit32_t)(s[2] & 0x0F) << 16 |
		       (udi_ubit32_t)s[12] << 8 | s[13];
	if ((s[0] & 0x7E) == 0x72 && n >= 4)
		return (udi_ubit32_t)(s[1] & 0x0F) << 16 |
		       (udi_ubit32_t)s[2] << 8 | s[3];
	return 0;
}

/*
 * The meaning of a failed command: what to do and, for V_FAIL and when the
 * attempts run out, the status for a client. A medium change is noted in
 * want_scan.
 */
static int
verdict(rdata_t *rd, udi_status_t *st)
{
	unsigned asc = (rd->sense >> 8) & 0xFF;

	*st = UDI_STAT_HW_PROBLEM;
	if (rd->medium == M_GONE) {
		*st = UDI_STAT_NOT_RESPONDING;
		return V_FAIL;
	}
	if (rd->status == UDI_STAT_NOT_SUPPORTED) {	/* the adapter */
		*st = UDI_STAT_NOT_SUPPORTED;
		return V_FAIL;
	}
	if (rd->status == UDI_STAT_RESOURCE_UNAVAIL ||
	    rd->scsi_status == SCSI_BUSY || rd->scsi_status == SCSI_TASK_SET_FULL) {
		*st = UDI_STAT_TIMEOUT;
		return V_LATER;
	}
	if (rd->status != UDI_SCSI_STAT_NONZERO_STATUS_BYTE) {
		if (rd->status == UDI_STAT_TIMEOUT)
			*st = UDI_STAT_TIMEOUT;
		return V_AGAIN;
	}
	if (rd->scsi_status != SCSI_CHECK)
		return V_AGAIN;
	if (asc == 0x53) {		/* medium removal prevented */
		*st = UDI_STAT_INVALID_STATE;
		return V_FAIL;
	}
	switch (rd->sense >> 16) {
	case 0x2:			/* NOT READY */
		if (asc == 0x3A) {
			*st = UDI_X_BLK_STAT_NO_MEDIUM;
			rd->want_scan = TRUE;
			return V_FAIL;
		}
		*st = UDI_STAT_TIMEOUT;
		return V_LATER;
	case 0x3:			/* MEDIUM ERROR: the drive has retried */
		*st = UDI_X_BLK_STAT_MEDIUM;
		return V_FAIL;
	case 0x5:			/* ILLEGAL REQUEST */
		*st = asc == 0x21 ? UDI_X_BLK_STAT_RANGE :
		      /* incompatible medium, audio track, copy protection */
		      asc == 0x30 || asc == 0x64 || asc == 0x6F ?
		      UDI_X_BLK_STAT_MEDIUM : UDI_STAT_NOT_SUPPORTED;
		return V_FAIL;
	case 0x6:			/* UNIT ATTENTION */
		if (asc == 0x28 || asc == 0x3A) {
			*st = UDI_X_BLK_STAT_MEDIA_CHANGED;
			rd->want_scan = TRUE;
			return V_FAIL;
		}
		if (asc == 0x29)
			rd->locked = FALSE;	/* a reset unlocks the tray */
		return V_AGAIN;
	case 0x7:			/* DATA PROTECT: a read-only adapter */
		*st = UDI_STAT_NOT_SUPPORTED;
		return V_FAIL;
	default:
		/* RECOVERED ERROR also comes without its data here. */
		return V_AGAIN;
	}
}

/* Repeat the failed command if its verdict and the limits allow. */
static udi_boolean_t
again(rdata_t *rd, int v)
{
	if (v == V_AGAIN && rd->tries < RETRIES) {
		rd->tries++;
		issue(rd);
		return TRUE;
	}
	if (v == V_LATER && rd->waits < WAITS) {
		rd->waits++;
		rd->waiting = TRUE;
		udi_timer_start(waited, rd->wait_gcb, ms_time(WAIT_MS));
		return TRUE;
	}
	return FALSE;
}

/* ---- events and answers to the clients -------------------------------------- */

static void
send_events(rdata_t *rd)
{
	udi_x_blk_event_cb_t *b = rd->blk_ev;
	udi_gio_event_cb_t *t = rd->tray_ev;
	udi_ubit8_t code;

	/* GONE follows the last answer. */
	if (rd->blk_pending && b != NULL && rd->blk_unbind == NULL &&
	    (rd->blk_pending != UDI_X_BLK_EV_GONE ||
	     (rd->q_n == 0 && rd->cur == NULL))) {
		b->event = rd->blk_pending;
		b->reserved[0] = b->reserved[1] = b->reserved[2] = 0;
		b->media_gen = rd->gen;
		b->when.sec = b->when.nsec = 0;
		rd->blk_pending = 0;
		rd->blk_ev = NULL;
		udi_x_blk_event_ind(b);
	}
	if (rd->tray_pending && t != NULL && rd->tray_unbind == NULL) {
		code = rd->tray_pending & (1 << SR_EV_MEDIA) ? SR_EV_MEDIA : SR_EV_EJECT;
		rd->tray_pending &= (udi_ubit8_t)~(1 << code);
		t->event_code = code;
		rd->tray_ev = NULL;
		udi_gio_event_ind(t);
	}
}

static void
media_event(rdata_t *rd)
{
	if (rd->blk_bound)
		rd->blk_pending = rd->medium == M_GONE ? UDI_X_BLK_EV_GONE :
			UDI_X_BLK_EV_CHANGED;
	if (rd->tray_bound)
		rd->tray_pending |= 1 << SR_EV_MEDIA;
}

static void
blk_answer(rdata_t *rd, udi_x_blk_io_cb_t *r, udi_status_t st)
{
	r->done = st == UDI_OK ? r->count : 0;
	r->detail = r == rd->cur && st != UDI_OK ? rd->sense : 0;
	if (r == rd->cur)
		rd->cur = NULL;
	udi_x_blk_io_ack(r, st);
}

static udi_x_blk_io_cb_t *
blk_take(rdata_t *rd)
{
	udi_x_blk_io_cb_t *r = rd->q[rd->q_head];

	rd->q_head = (rd->q_head + 1) % QUEUE;
	rd->q_n--;
	return r;
}

static void
tray_answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static udi_gio_xfer_cb_t *
tray_take(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->tq[rd->tq_head];

	rd->tq_head = (rd->tq_head + 1) % SR_TRAY_QUEUE;
	rd->tq_n--;
	return cb;
}

/* ---- the scan ------------------------------------------------------------------ */

static void
settle_bind(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* The scan found another state than before. */
static void
publish(rdata_t *rd, int medium)
{
	udi_boolean_t first = rd->medium == M_UNKNOWN;
	udi_boolean_t same = medium == M_NONE && rd->medium == M_NONE;

	rd->medium = medium;
	if (medium != M_DISC)
		rd->blocks = 0;
	if (medium == M_NONE)
		rd->profile = 0;
	if (!same) {
		if (++rd->gen == 0)
			rd->gen = 1;
		/* udi_debug_printf cuts lines at 100 bytes */
		if (medium == M_DISC)
			udi_debug_printf("udi_sr: %s: %u blocks of %u, profile "
					 "%04x, gen %u\n", rd->ident,
					 (unsigned)rd->blocks, (unsigned)rd->bs,
					 (unsigned)rd->profile, (unsigned)rd->gen);
		else
			udi_debug_printf("udi_sr: %s: %s, gen %u\n", rd->ident,
					 medium == M_BAD ? "unusable disc" :
					 "no disc", (unsigned)rd->gen);
		media_event(rd);
	}
	rd->act = A_IDLE;
	if (first)
		settle_bind(rd, UDI_OK);
	run(rd);
}

/* TEST UNIT READY is decided: does that differ from the last scan? */
static void
scan_ready(rdata_t *rd, udi_boolean_t disc)
{
	if (disc && rd->medium == M_NONE && !rd->changed) {
		rd->changed = TRUE;
		scan_step(rd, S_EVENT);		/* as in scan_done */
		return;
	}
	if (!disc && rd->medium != M_NONE)
		rd->changed = TRUE;
	if (rd->changed && disc) {
		scan_step(rd, S_PROFILE);
	} else if (rd->changed) {
		publish(rd, M_NONE);
	} else if (disc && rd->want_lock && !rd->locked) {
		scan_step(rd, S_LOCK);		/* the drive was reset */
	} else {
		rd->act = A_IDLE;
		run(rd);
	}
}

static void
save_ident(rdata_t *rd)
{
	const udi_ubit8_t *p = rd->data + 8;	/* vendor, product, revision */
	unsigned i, n = 0;
	udi_ubit8_t c;

	for (i = 0; i < 28 && n < sizeof rd->ident - 1; i++) {
		c = p[i] > ' ' && p[i] < 0x7F ? p[i] : ' ';
		/* runs of blanks, and the fields' ends, become one blank */
		if (c != ' ' && n > 0 && (p[i - 1] <= ' ' || i == 8 || i == 24))
			rd->ident[n++] = ' ';
		if (c != ' ' && n < sizeof rd->ident - 1)
			rd->ident[n++] = (char)c;
	}
	rd->ident[n] = 0;
}

static void
scan_step(rdata_t *rd, int step)
{
	udi_ubit8_t *c;

	if (step == S_EVENT && rd->no_events)
		step = S_READY;
	if (step == S_PROFILE && rd->no_profile)
		step = S_CAPACITY;
	rd->step = step;
	switch (step) {
	case S_INQUIRY:
		new_cdb(rd, INQUIRY, 6, INQ_LEN)[4] = INQ_LEN;
		break;
	case S_EVENT:
		c = new_cdb(rd, GET_EVENT_STATUS, 10, 8);
		c[1] = 0x01;		/* polled */
		c[4] = 0x10;		/* the media class */
		c[8] = 8;
		break;
	case S_READY:
		(void)new_cdb(rd, TEST_UNIT_READY, 6, 0);
		break;
	case S_PROFILE:
		c = new_cdb(rd, GET_CONFIGURATION, 10, 8);
		c[1] = 0x02;		/* one feature: we want the header */
		c[8] = 8;
		break;
	case S_CAPACITY:
		(void)new_cdb(rd, READ_CAPACITY, 10, 8);
		break;
	default:			/* S_LOCK */
		lock_cmd(rd, TRUE);
		return;
	}
	issue(rd);
}

static void
scan_start(rdata_t *rd)
{
	rd->act = A_SCAN;
	rd->changed = rd->want_scan;
	rd->want_scan = rd->want_poll = FALSE;
	rd->restarts = 0;
	/* The event comes first, so that a change is reported once. */
	scan_step(rd, S_EVENT);
}

static void
saw_event(rdata_t *rd)
{
	const udi_ubit8_t *d = rd->data;

	/* no event of class 4 (media) available, or an odd answer */
	if (rd->n_data < 8 || (d[2] & 0x87) != 0x04)
		return;
	rd->open = d[5] & 0x01;
	switch (d[4] & 0x0F) {
	case 1:				/* eject request */
		if (rd->tray_bound)
			rd->tray_pending |= 1 << SR_EV_EJECT;
		break;
	case 2: case 3: case 4:		/* new, removed, changed */
		rd->changed = TRUE;
		break;
	}
}

static void
saw_capacity(rdata_t *rd)
{
	udi_ubit32_t last = get32(rd->data);
	udi_ubit32_t bs = get32(rd->data + 4);

	/* Some drives report none, or the size of a raw sector. */
	if (bs == 0 || bs == 2336 || bs == 2340 || bs == 2352)
		bs = 2048;
	rd->bs = bs;
	rd->blocks = last + 1;
	/* No disc comes near 2^32 blocks. */
	if (last == 0xFFFFFFFFUL || bs < 512 || bs > MAX_XFER || (bs & (bs - 1))) {
		udi_debug_printf("udi_sr: %s: capacity %08x, block size %u\n",
				 rd->ident, (unsigned)last, (unsigned)bs);
		rd->bs = 2048;
		rd->blocks = 0;
	}
}

/* The disc went away while the scan examined it, or it changes all the time.
 * The next scan looks again, in a second: a drive that contradicts itself must
 * not keep the driver busy. */
static udi_boolean_t
scan_gave_up(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_X_BLK_STAT_MEDIA_CHANGED && st != UDI_X_BLK_STAT_NO_MEDIUM)
		return FALSE;
	publish(rd, M_NONE);
	return TRUE;
}

static void
scan_done(rdata_t *rd, udi_boolean_t ok)
{
	udi_status_t st = UDI_OK;
	int v = V_FAIL;

	if (!ok)
		v = verdict(rd, &st);
	if (rd->medium == M_GONE || rd->unbind != NULL) {
		if (rd->bound_cb != NULL) {
			udi_debug_printf("udi_sr: the drive went away\n");
			settle_bind(rd, UDI_STAT_NOT_RESPONDING);
		}
		rd->act = A_IDLE;
		run(rd);
		return;
	}
	if (rd->want_scan) {
		/* This very scan noticed a change. It goes on to the end. */
		rd->changed = TRUE;
		rd->want_scan = FALSE;
		/* The event for it came after S_EVENT. Fetch it, or the next
		 * scan takes it for another change. */
		if (rd->step > S_EVENT && st == UDI_X_BLK_STAT_MEDIA_CHANGED &&
		    rd->restarts < RETRIES) {
			rd->restarts++;
			scan_step(rd, S_EVENT);
			return;
		}
	}
	switch (rd->step) {
	case S_INQUIRY:
		if (!ok && again(rd, v == V_FAIL && st == UDI_X_BLK_STAT_MEDIA_CHANGED ?
				 V_AGAIN : v))
			return;
		if (!ok || rd->n_data < INQ_LEN || rd->data[0] != DEV_TYPE_CDROM) {
			udi_debug_printf("udi_sr: not a CD drive: INQUIRY %x, type "
					 "%02x\n", (unsigned)st, (unsigned)rd->data[0]);
			rd->act = A_IDLE;
			settle_bind(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		save_ident(rd);
		rd->changed = TRUE;
		scan_step(rd, S_EVENT);
		return;
	case S_EVENT:
		if (ok)
			saw_event(rd);
		else if (st == UDI_STAT_NOT_SUPPORTED) {
			udi_debug_printf("udi_sr: no media events\n");
			rd->no_events = TRUE;
		}
		scan_step(rd, S_READY);
		return;
	case S_READY:
		if (rd->no_events)
			rd->open = !ok && rd->sense == 0x023A02UL;
		if (ok || st == UDI_X_BLK_STAT_NO_MEDIUM) {
			scan_ready(rd, ok);
			return;
		}
		/* There may be several unit attentions in a row. */
		if (st == UDI_X_BLK_STAT_MEDIA_CHANGED)
			v = V_AGAIN;
		if (v == V_LATER && !rd->changed) {
			/* a routine look at a drive that is busy: next time */
			rd->act = A_IDLE;
			run(rd);
			return;
		}
		if (again(rd, v))
			return;
		/* Not ready for now. The next scans will find the disc. */
		scan_ready(rd, FALSE);
		return;
	case S_PROFILE:
		rd->profile = 0;
		if (ok && rd->n_data >= 8)
			rd->profile = (udi_ubit16_t)(rd->data[6] << 8 | rd->data[7]);
		else if (st == UDI_STAT_NOT_SUPPORTED)
			rd->no_profile = TRUE;
		scan_step(rd, S_CAPACITY);
		return;
	case S_CAPACITY:
		if (!ok && again(rd, v))
			return;
		if (scan_gave_up(rd, st))
			return;
		rd->blocks = 0;
		if (ok && rd->n_data >= 8)
			saw_capacity(rd);
		if (rd->want_lock) {
			scan_step(rd, S_LOCK);
			return;
		}
		break;
	case S_LOCK:
		if (scan_gave_up(rd, st))
			return;
		rd->locked = ok;
		if (rd->changed)
			break;
		rd->act = A_IDLE;
		run(rd);
		return;
	}
	publish(rd, rd->blocks != 0 ? M_DISC : M_BAD);
}

/* ---- reads ------------------------------------------------------------------------ */

/* UDI_OK if r may start (READ) or is done already (FLUSH). */
static udi_status_t
blk_check(const rdata_t *rd, const udi_x_blk_io_cb_t *r)
{
	if (r->op == UDI_X_BLK_OP_DISCARD || r->op == UDI_X_BLK_OP_WRITE_ZEROES ||
	    r->op < UDI_X_BLK_OP_READ || r->op > UDI_X_BLK_OP_WRITE_ZEROES)
		return UDI_STAT_NOT_SUPPORTED;
	if (r->flags & ~(r->op == UDI_X_BLK_OP_WRITE ? UDI_X_BLK_IO_FUA : 0))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (r->op == UDI_X_BLK_OP_FLUSH && (r->lba_lo || r->lba_hi || r->count))
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->medium == M_GONE)
		return UDI_STAT_NOT_RESPONDING;
	if (r->media_gen != 0 && r->media_gen != rd->gen)
		return UDI_X_BLK_STAT_MEDIA_CHANGED;
	if (rd->medium != M_DISC)
		return UDI_X_BLK_STAT_NO_MEDIUM;
	if (r->op == UDI_X_BLK_OP_FLUSH)
		return UDI_OK;			/* nothing is ever written */
	if (r->count == 0 || r->lba_hi != 0 || r->lba_lo >= rd->blocks ||
	    r->count > rd->blocks - r->lba_lo)
		return UDI_X_BLK_STAT_RANGE;
	if (r->count > MAX_XFER / rd->bs)
		return UDI_STAT_NOT_UNDERSTOOD;
	return r->op == UDI_X_BLK_OP_WRITE ? UDI_X_BLK_STAT_READ_ONLY : UDI_OK;
}

static void
read_start(rdata_t *rd, udi_x_blk_io_cb_t *r)
{
	udi_ubit8_t *c = new_cdb(rd, READ_10, 10, r->count * rd->bs);

	put32(c + 2, r->lba_lo);
	c[7] = (udi_ubit8_t)(r->count >> 8);
	c[8] = (udi_ubit8_t)r->count;
	rd->act = A_READ;
	rd->cur = r;
	if (r->data_buf != NULL) {	/* the client's buffer takes the data */
		if (rd->io->data_buf != NULL)
			udi_buf_free(rd->io->data_buf);
		rd->io->data_buf = r->data_buf;
		r->data_buf = NULL;
	}
	issue(rd);
}

static void
read_done(rdata_t *rd, udi_boolean_t ok)
{
	udi_x_blk_io_cb_t *r = rd->cur;
	udi_status_t st = UDI_OK;
	int v;

	if (ok && (rd->io->data_buf == NULL || rd->io->data_buf->buf_size != rd->len)) {
		ok = FALSE;		/* less than the drive was asked for */
		rd->status = UDI_STAT_DATA_UNDERRUN;
	}
	if (ok) {
		r->data_buf = rd->io->data_buf;
		rd->io->data_buf = NULL;
		rd->n_read++;
	} else {
		v = verdict(rd, &st);
		if (rd->blk_unbind == NULL && again(rd, v))
			return;
		if (rd->n_failed++ < 8)
			udi_debug_printf("udi_sr: read %u+%u failed: %x/%02x, sense "
					 "%06x\n", (unsigned)r->lba_lo,
					 (unsigned)r->count, (unsigned)rd->status,
					 (unsigned)rd->scsi_status,
					 (unsigned)rd->sense);
	}
	rd->act = A_IDLE;
	blk_answer(rd, r, st);
	run(rd);
}

/* ---- the tray ---------------------------------------------------------------------- */

static void
tray_finish(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->tcur;

	rd->tcur = NULL;
	rd->act = A_IDLE;
	tray_answer(cb, st);
	run(rd);
}

/* The answer to STATUS was written, or that to TOC cut to its length. */
static void
answer_ready(udi_cb_t *gcb, udi_buf_t *buf)
{
	UDI_MCB(gcb, udi_gio_xfer_cb_t)->data_buf = buf;
	tray_finish(((chan_t *)gcb->context)->rd, UDI_OK);
}

static void
tray_start(rdata_t *rd, udi_gio_xfer_cb_t *cb)
{
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit8_t *c, *a = rd->answer;

	rd->act = A_TRAY;
	rd->tcur = cb;
	switch (cb->op) {
	case SR_OP_LOCK:
		lock_cmd(rd, TRUE);
		return;
	case SR_OP_UNLOCK:
		lock_cmd(rd, FALSE);
		return;
	case SR_OP_EJECT:
	case SR_OP_LOAD:
		/* LOEJ, and START to load */
		new_cdb(rd, START_STOP_UNIT, 6, 0)[4] = cb->op == SR_OP_EJECT ? 2 : 3;
		issue(rd);
		return;
	case SR_OP_STATUS:
		if (size != SR_STATUS_LEN)
			break;
		a[0] = (udi_ubit8_t)((rd->medium == M_DISC ? SR_ST_DISC : 0) |
				     (rd->open ? SR_ST_OPEN : 0) |
				     (rd->locked ? SR_ST_LOCKED : 0));
		a[1] = 0;
		a[2] = (udi_ubit8_t)(rd->profile >> 8);
		a[3] = (udi_ubit8_t)rd->profile;
		put32(a + 4, rd->gen);
		put32(a + 8, rd->blocks);
		put32(a + 12, rd->bs);
		udi_buf_write(answer_ready, UDI_GCB(cb), a, SR_STATUS_LEN,
			      cb->data_buf, 0, size, rd->path);
		return;
	case SR_OP_TOC:
		if (size < 4 || size > SR_TOC_MAX)
			break;
		c = new_cdb(rd, READ_TOC, 10, (udi_ubit32_t)size);
		c[7] = (udi_ubit8_t)(size >> 8);
		c[8] = (udi_ubit8_t)size;
		issue(rd);
		return;
	default:
		tray_finish(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	tray_finish(rd, UDI_STAT_NOT_UNDERSTOOD);
}

static void
tray_done(rdata_t *rd, udi_boolean_t ok)
{
	udi_gio_xfer_cb_t *cb = rd->tcur;
	udi_status_t st = UDI_OK;
	udi_size_t got, n;
	int v;

	if (!ok) {
		v = verdict(rd, &st);
		if (rd->tray_unbind == NULL &&
		    again(rd, st == UDI_X_BLK_STAT_MEDIA_CHANGED ? V_AGAIN : v))
			return;
		if (st == UDI_X_BLK_STAT_NO_MEDIUM)
			st = UDI_STAT_INVALID_STATE;
		else if (st & UDI_STAT_META_SPECIFIC)	/* of udi_x_blk */
			st = UDI_STAT_HW_PROBLEM;
	} else if (cb->op == SR_OP_LOCK || cb->op == SR_OP_UNLOCK) {
		rd->locked = cb->op == SR_OP_LOCK;
		/* An unbind that waits for this answer waits for the unlock too. */
		rd->want_lock = rd->locked && rd->tray_unbind == NULL;
	} else if (cb->op == SR_OP_EJECT || cb->op == SR_OP_LOAD) {
		rd->want_poll = TRUE;		/* before the next request */
	} else if (rd->io->data_buf == NULL || rd->io->data_buf->buf_size < 4) {
		st = UDI_STAT_HW_PROBLEM;
	} else {			/* SR_OP_TOC */
		udi_buf_free(cb->data_buf);
		cb->data_buf = rd->io->data_buf;
		rd->io->data_buf = NULL;
		/* Drives may fill up the buffer behind the table. */
		udi_buf_read(cb->data_buf, 0, 2, rd->answer);
		n = (udi_size_t)(rd->answer[0] << 8 | rd->answer[1]) + 2;
		got = cb->data_buf->buf_size;
		if (n >= 4 && n < got) {
			udi_buf_write(answer_ready, UDI_GCB(cb), NULL, 0,
				      cb->data_buf, n, got - n, UDI_NULL_BUF_PATH);
			return;
		}
	}
	tray_finish(rd, st);
}

/* ---- what next --------------------------------------------------------------------- */

static void
poll_tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->polling = FALSE;
	rd->want_poll = TRUE;
	run(rd);
}

/* Something has ended: finish an unbind that waited for it, or start the next
 * piece of work. Nothing may follow a call of run(). */
static void
run(rdata_t *rd)
{
	udi_x_blk_info_cb_t *b = rd->blk_unbind;
	udi_gio_bind_cb_t *t = rd->tray_unbind;
	udi_x_blk_io_cb_t *r;
	udi_status_t st;

	if (rd->medium == M_GONE) {
		rd->locked = rd->want_lock = FALSE;
		while (rd->tq_n > 0)
			tray_answer(tray_take(rd), UDI_STAT_NOT_RESPONDING);
		while (rd->q_n > 0) {
			r = blk_take(rd);
			blk_answer(rd, r, blk_check(rd, r));
		}
	}
	send_events(rd);
	if (b != NULL && rd->cur == NULL && rd->blk_ev != NULL) {
		rd->blk_unbind = NULL;
		rd->blk_bound = FALSE;
		udi_cb_free(UDI_GCB(rd->blk_ev));
		rd->blk_ev = NULL;
		udi_x_blk_unbind_ack(b);
	}
	if (t != NULL && rd->tcur == NULL && rd->tray_ev != NULL && !rd->locked) {
		rd->tray_unbind = NULL;
		rd->tray_bound = FALSE;
		udi_cb_free(UDI_GCB(rd->tray_ev));
		rd->tray_ev = NULL;
		udi_gio_unbind_ack(t);
	}
	if (rd->act != A_IDLE)
		return;
	if (rd->locked && !rd->want_lock) {
		rd->act = A_UNLOCK;
		lock_cmd(rd, FALSE);
		return;
	}
	if (rd->unbind != NULL) {
		if (rd->blk_bound || rd->tray_bound)
			return;
		rd->act = A_CLOSED;
		if (rd->polling)
			udi_timer_cancel(rd->poll_gcb);
		rd->polling = FALSE;
		udi_scsi_unbind_req(rd->bind_cb);
		return;
	}
	if (rd->medium == M_GONE)
		return;
	if (rd->want_scan || rd->want_poll) {
		scan_start(rd);
		return;
	}
	if (rd->tq_n > 0) {
		tray_start(rd, tray_take(rd));
		return;
	}
	while (rd->q_n > 0) {
		r = blk_take(rd);
		st = blk_check(rd, r);
		if (st == UDI_OK && r->op == UDI_X_BLK_OP_READ) {
			read_start(rd, r);
			break;
		}
		blk_answer(rd, r, st);
	}
	if (!rd->polling) {
		rd->polling = TRUE;
		udi_timer_start(poll_tick, rd->poll_gcb, ms_time(POLL_MS));
	}
}

static void
command_done(rdata_t *rd, udi_boolean_t ok)
{
	udi_buf_t *buf = rd->io->data_buf;
	udi_status_t st;
	int v;

	switch (rd->act) {
	case A_SCAN:
		rd->n_data = 0;
		udi_memset(rd->data, 0, sizeof rd->data);
		if (ok && rd->len != 0 && buf != NULL) {
			rd->n_data = buf->buf_size < sizeof rd->data ?
				buf->buf_size : sizeof rd->data;
			udi_buf_read(buf, 0, rd->n_data, rd->data);
		}
		scan_done(rd, ok);
		return;
	case A_READ:
		read_done(rd, ok);
		return;
	case A_TRAY:
		tray_done(rd, ok);
		return;
	default:			/* A_UNLOCK */
		if (!ok) {
			/* it is refused while a unit attention is waiting */
			v = verdict(rd, &st);
			if (again(rd, st == UDI_X_BLK_STAT_MEDIA_CHANGED ? V_AGAIN : v))
				return;
		}
		rd->locked = FALSE;
		rd->act = A_IDLE;
		run(rd);
		return;
	}
}

/* An unbind does not sit out the pause before another attempt. */
static void
stop_waiting(rdata_t *rd, int act)
{
	if (!rd->waiting || rd->act != act)
		return;
	udi_timer_cancel(rd->wait_gcb);
	rd->waiting = FALSE;
	rd->act = A_IDLE;
	if (act == A_READ)
		blk_answer(rd, rd->cur, UDI_STAT_TERMINATED);
	if (act == A_TRAY) {
		tray_answer(rd->tcur, UDI_STAT_TERMINATED);
		rd->tcur = NULL;
	}
}

/* ---- udi_scsi, as the peripheral driver ----------------------------------------------- */

static void
scsi_io_ack(udi_scsi_io_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->status = UDI_OK;
	rd->scsi_status = 0;
	rd->sense = 0;
	command_done(rd, TRUE);
}

static void
scsi_io_nak(udi_scsi_io_cb_t *cb, udi_status_t status, udi_ubit8_t scsi_status,
	    udi_ubit8_t sense_status, udi_buf_t *sense)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->status = status;
	rd->scsi_status = status == UDI_SCSI_STAT_NONZERO_STATUS_BYTE ? scsi_status : 0;
	rd->sense = 0;
	if (sense != NULL) {
		if (sense_status == UDI_OK)
			rd->sense = sense_code(sense);
		udi_buf_free(sense);
	}
	if (status == UDI_SCSI_STAT_NOT_PRESENT && rd->medium != M_GONE) {
		udi_debug_printf("udi_sr: the drive is gone\n");
		rd->medium = M_GONE;
		rd->blocks = 0;
		media_event(rd);
	}
	command_done(rd, FALSE);
}

static void
scsi_bind_ack(udi_scsi_bind_cb_t *cb, udi_ubit32_t timeout_increase, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		udi_debug_printf("udi_sr: the adapter refused the bind: %x\n",
				 (unsigned)st);
		settle_bind(rd, st);
		return;
	}
	rd->scsi_bound = TRUE;
	rd->timeout = CMD_MS + timeout_increase;
	rd->act = A_SCAN;
	scan_step(rd, S_INQUIRY);
}

static void
scsi_unbind_ack(udi_scsi_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind;

	udi_debug_printf("udi_sr: unbound, %u reads, %u failed\n",
			 (unsigned)rd->n_read, (unsigned)rd->n_failed);
	rd->scsi_bound = FALSE;
	rd->unbind = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* None is ever sent. */
static void
scsi_ctl_ack(udi_scsi_ctl_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
scsi_event_ind(udi_scsi_event_cb_t *cb)
{
	udi_scsi_event_res(cb);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->bind_cb->events = 0;
	udi_scsi_bind_req(rd->bind_cb, 0, 1, SENSE_LEN, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->poll_gcb == NULL) {
		rd->poll_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->wait_gcb = new_cb;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_io(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io = UDI_MCB(new_cb, udi_scsi_io_cb_t);
	rd->io->data_buf = NULL;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
scsi_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_scsi_bind_cb_t);
	rd->bs = 2048;
	udi_cb_alloc(got_io, UDI_GCB(cb), CB_IO, UDI_GCB(rd->bind_cb)->channel);
}

/* ---- udi_x_blk, as the provider -------------------------------------------------------- */

static void
child_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
fill_info(const rdata_t *rd, udi_x_blk_info_cb_t *cb)
{
	cb->meta_version = UDI_X_BLK_VERSION;
	cb->max_req = QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = UDI_X_INST_REMOVABLE;
	cb->flags = UDI_X_BLK_F_READ_ONLY | UDI_X_BLK_F_REMOVABLE | UDI_X_BLK_F_ROTATIONAL;
	if (rd->medium != M_DISC)
		cb->flags |= UDI_X_BLK_F_NO_MEDIUM;
	if (rd->medium == M_GONE)
		cb->flags |= UDI_X_BLK_F_GONE;
	cb->block_size = rd->bs;
	cb->blocks_lo = rd->blocks;
	cb->blocks_hi = 0;
	cb->media_gen = rd->gen;
	cb->max_transfer = MAX_XFER / rd->bs;
	cb->opt_transfer = 0;
	cb->max_discard = 0;
	cb->discard_gran = 0;
	cb->align_offset = 0;
	cb->phys_shift = 0;
	cb->reserved = 0;
	udi_memcpy(cb->ident, rd->ident, UDI_X_BLK_IDENT_LEN);
}

static void
got_blk_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rd;
	udi_x_blk_info_cb_t *cb = UDI_MCB(gcb, udi_x_blk_info_cb_t);

	new_cb->context = gcb->context;
	rd->blk_ev = UDI_MCB(new_cb, udi_x_blk_event_cb_t);
	rd->blk_pending = 0;
	fill_info(rd, cb);
	udi_x_blk_bind_ack(cb, UDI_OK);
}

static void
blk_bind_req(udi_x_blk_info_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;
	udi_ubit16_t version = cb->meta_version;

	if (rd->blk_bound || version != UDI_X_BLK_VERSION) {
		cb->meta_version = UDI_X_BLK_VERSION;
		udi_x_blk_bind_ack(cb, rd->blk_bound ? UDI_STAT_CANNOT_BIND :
				   UDI_STAT_ATTR_MISMATCH);
		return;
	}
	rd->blk_bound = TRUE;
	udi_cb_alloc(got_blk_event, UDI_GCB(cb), CB_BLK_EVENT, UDI_GCB(cb)->channel);
}

static void
blk_unbind_req(udi_x_blk_info_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	rd->blk_unbind = cb;
	while (rd->q_n > 0)
		blk_answer(rd, blk_take(rd), UDI_STAT_TERMINATED);
	stop_waiting(rd, A_READ);
	run(rd);		/* now, or after the read in progress */
}

static void
blk_info_req(udi_x_blk_info_cb_t *cb)
{
	fill_info(((chan_t *)UDI_GCB(cb)->context)->rd, cb);
	udi_x_blk_info_ack(cb, UDI_OK);
}

static void
blk_io_req(udi_x_blk_io_cb_t *r)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(r)->context)->rd;

	if (rd->blk_unbind != NULL || rd->q_n == QUEUE) {
		blk_answer(rd, r, rd->blk_unbind != NULL ? UDI_STAT_TERMINATED :
			   UDI_STAT_BUSY);
		return;
	}
	rd->q[(rd->q_head + rd->q_n++) % QUEUE] = r;
	run(rd);
}

static void
blk_event_res(udi_x_blk_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	rd->blk_ev = cb;
	run(rd);
}

/* ---- udi_gio, as the provider ------------------------------------------------------------ */

static void
got_tray_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rd;

	new_cb->context = gcb->context;
	rd->tray_ev = UDI_MCB(new_cb, udi_gio_event_cb_t);
	rd->tray_pending = 0;
	udi_gio_bind_ack(UDI_MCB(gcb, udi_gio_bind_cb_t), 0, 0, UDI_OK);
}

static void
tray_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	if (rd->tray_bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->tray_bound = TRUE;
	udi_cb_alloc(got_tray_event, UDI_GCB(cb), CB_TRAY_EVENT, UDI_GCB(cb)->channel);
}

static void
tray_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	rd->tray_unbind = cb;
	while (rd->tq_n > 0)
		tray_answer(tray_take(rd), UDI_STAT_TERMINATED);
	stop_waiting(rd, A_TRAY);
	rd->want_lock = FALSE;
	run(rd);
}

static void
tray_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	if (rd->tray_unbind != NULL || rd->tq_n == SR_TRAY_QUEUE) {
		tray_answer(cb, rd->tray_unbind != NULL ? UDI_STAT_TERMINATED :
			    UDI_STAT_BUSY);
		return;
	}
	rd->tq[(rd->tq_head + rd->tq_n++) % SR_TRAY_QUEUE] = cb;
	run(rd);
}

static void
tray_event_res(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rd;

	rd->tray_ev = cb;
	run(rd);
}

/* ---- management ----------------------------------------------------------------------------- */

static udi_instance_attr_list_t *
attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
	a->attr_type = UDI_ATTR_STRING;
	return a + 1;
}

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
	udi_boolean_t blk;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_next = CHILD_BLK;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (rd->enum_next > CHILD_TRAY) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		blk = rd->enum_next == CHILD_BLK;
		a = attr_str(a, blk ? "blk_kind" : "gio_type",
			     blk ? "cdrom" : "cdrom_tray");
		a = attr_str(a, "identifier", rd->ident);
		a = attr_str(a, "address_locator", blk ? "0" : "1");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = rd->enum_next++;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, blk ? OPS_BLK : OPS_TRAY);
		return;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new != NULL || rd->unbind != NULL)
			break;
		rd->enum_new = cb;	/* the children never change */
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->unbind != NULL || !rd->scsi_bound) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->enum_new = NULL;
	if (e != NULL)
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	rd->unbind = cb;
	stop_waiting(rd, A_SCAN);
	run(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->io != NULL) {
		if (rd->io->data_buf != NULL)
			udi_buf_free(rd->io->data_buf);
		udi_cb_free(UDI_GCB(rd->io));
	}
	if (rd->poll_gcb != NULL)
		udi_cb_free(rd->poll_gcb);
	if (rd->wait_gcb != NULL)
		udi_cb_free(rd->wait_gcb);
	if (rd->bind_cb != NULL)
		udi_cb_free(UDI_GCB(rd->bind_cb));
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------ */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};

static udi_scsi_pd_ops_t scsi_ops = {
	scsi_channel_event_ind, scsi_bind_ack, scsi_unbind_ack, scsi_io_ack,
	scsi_io_nak, scsi_ctl_ack, scsi_event_ind
};

static udi_x_blk_provider_ops_t blk_ops = {
	child_channel_event_ind, blk_bind_req, blk_unbind_req, blk_info_req,
	blk_io_req, blk_event_res
};

static udi_gio_provider_ops_t tray_ops = {
	child_channel_event_ind, tray_bind_req, tray_unbind_req, tray_xfer_req,
	tray_event_res
};

static const udi_ubit8_t op_flags[7] = { 0 };

static udi_primary_init_t primary = {
	&mgmt_ops, op_flags,
	0,			/* management scratch */
	3,			/* enumeration attributes */
	sizeof (rdata_t), 0, 0
};

static udi_ops_init_t ops_list[] = {
	{ OPS_SCSI, META_SCSI, UDI_SCSI_PD_OPS_NUM, 0,
	  (udi_ops_vector_t *)&scsi_ops, op_flags },
	{ OPS_BLK, META_BLK, UDI_X_BLK_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&blk_ops, op_flags },
	{ OPS_TRAY, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&tray_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t cb_list[] = {
	{ CB_BIND, META_SCSI, UDI_SCSI_BIND_CB_NUM, 0, 0, NULL },
	{ CB_IO, META_SCSI, UDI_SCSI_IO_CB_NUM, 0, 16, NULL },
	{ CB_BLK_EVENT, META_BLK, UDI_X_BLK_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_TRAY_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t gcb_list[] = {
	{ CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary, NULL, ops_list, cb_list, gcb_list, NULL
};
