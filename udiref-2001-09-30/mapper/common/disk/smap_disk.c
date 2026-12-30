/*
 * smap_disk.c -- Common SCSI disk mapper: a udi_scsi
 * peripheral driver (PD) for direct-access devices, and the block API of
 * smap_disk.h.
 *
 * One region per SCSI child (each LUN binds its own instance), one "unit"
 * per region.  Bring-up, inside the region, after udi_scsi_bind_ack:
 * INQUIRY, TEST UNIT READY until ready (UNIT ATTENTION is consumed, NOT
 * READY waited out for up to 10 s), READ CAPACITY(10), and (16) if the
 * device has more than 2^32 blocks.  The bind completes after bring-up,
 * ready or not, so environment startup returning means the unit has settled.
 *
 * The host submits requests outside any region. smap_region_callback
 * queues a command in the device region. For blocking calls the host
 * supplies smap_wait() to poll and yield until io_ack or io_nak arrives.
 * The caller owns the buffer throughout.
 *
 * NOT READY is waited out, not failed: a command answered CHECK CONDITION
 * with sense key NOT READY (02), other than MEDIUM NOT PRESENT (02/3A),
 * is retried after TEST UNIT READY polling, every SMAP_NR_WAIT_MS, for up
 * to SMAP_NR_RETRIES waits (~2 s); a TEST UNIT READY that reports 02/3A or
 * a UNIT ATTENTION ends it at once (the medium is gone or changed).  The
 * EeePC 901's Alcor card reader (058f:6335) needs this: after a UNIT
 * ATTENTION 06/28/00 its next READ(10)s fail with 02/FF/FF (vendor ASC)
 * for a moment.  READ CAPACITY in bring-up is retried the same way.
 *
 * Removable units (INQUIRY RMB) are polled with TEST UNIT READY every
 * second while idle.  A medium that goes away (02/3A) or may have changed
 * (UNIT ATTENTION, 06/xx) retires the unit: it turns GONE (writes armed on
 * it are dropped) and the region carries on as a new unit number, not
 * ready, until TEST UNIT READY succeeds again; then READ CAPACITY and the
 * new unit turns READY.  So a unit's capacity and arming always belong to
 * one medium, and a card reader that enumerates with no card in it comes
 * up when the card goes in.
 *
 * Only commands this file builds reach the device: INQUIRY, TEST UNIT
 * READY, READ CAPACITY(10/16), READ(10/16) -- and WRITE(10/16) only to a
 * unit armed with smap_arm_write (a -DSCSIMAP_ARM build; the
 * caller must name the unit's INQUIRY ident and capacity exactly, and
 * the arm dies with the unit), or in a -DSCSIMAP_WRITABLE build (QEMU
 * scratch images: every unit).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */
#define UDI_VERSION 0x101
#define UDI_SCSI_VERSION 0x101

#include <udi_env.h>
#include <udi_scsi.h>
#include "smap_disk.h"

#define SMAP_SCSI_META		1
#define SMAP_OPS_SCSI		1
#define SMAP_CB_BIND		1
#define SMAP_CB_IO		2
#define SMAP_CB_GCB		3

#define SMAP_UNITS		8
#define SMAP_SENSE_LEN		18
#define SMAP_INQ_LEN		36
#define SMAP_TIMEOUT		20000	/* ms, per command */
#define SMAP_NOT_READY_TRIES	50	/* x 200 ms */
#define SMAP_MEDIA_POLL_MS	1000	/* removable units: TUR period */
#define SMAP_POLL_TIMEOUT	5000	/* ms */
#define SMAP_NR_WAIT_MS		100	/* NOT READY: wait, then TUR */
#define SMAP_NR_RETRIES		20	/*  waits per command (~2 s) */
#define SMAP_CAP_RETRIES	10	/* bring-up READ CAPACITY NOT READY */

struct smap_rdata;

typedef struct {
	struct smap_rdata *rd;		/* NULL: slot free */
	int		ready, gone;
	int		armed;		/* writes allowed (arm_write) */
	int		dead;		/* released: rd NULL, still GONE */
	udi_ubit8_t	inq[SMAP_INQ_LEN];
	udi_ubit32_t	bsize;
	udi_ubit32_t	blocks_lo, blocks_hi;
	/* the command in flight */
	int		busy, done;
	udi_ubit8_t	cdb[16];
	udi_ubit8_t	cdb_len;
	udi_ubit16_t	dir;		/* UDI_SCSI_DATA_IN/OUT or 0 */
	udi_ubit32_t	len;
	smap_u8		*user;
	int		result;		/* 0 ok, else a -N code */
	udi_ubit32_t	actual;
	udi_ubit32_t	sense;		/* key << 16 | asc << 8 | ascq */
	udi_ubit32_t	count;		/* blocks, for the API's answer */
	int		write;
} smap_blk_unit_t;

static smap_blk_unit_t smap_blk[SMAP_UNITS];
static int smap_blk_next;		/* round-robin: a new disk gets a new unit */

typedef struct smap_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*bound_cb;	/* channel event, completed after
					   bring-up */
	udi_scsi_bind_cb_t *bind_cb;
	udi_scsi_io_cb_t *io_cb;
	udi_cb_t	*timer_cb;
	udi_mgmt_cb_t	*unbind_mgmt;	/* devmgmt UNBIND waiting */
	udi_buf_path_t	path;
	int		unit;
	int		step, tries;
	void		(*done)(struct smap_rdata *);
	udi_ubit8_t	scratch[SMAP_INQ_LEN];	/* bring-up data */
	int		removable;	/* INQUIRY RMB: media polling */
	int		polling;	/* the poll's TUR is in flight */
	int		poll_armed;	/* timer_cb holds the poll timer */
	int		api_waiting;	/* an API command waits for the poll */
	int		medium_lost;	/* the unit is to be retired */
	int		stopping;	/* unbind: no more polling */
	int		bringup_armed;	/* timer_cb holds a bring-up wait */
	int		io_out;		/* io_cb is with the HD */
	int		bind_out;	/* bind_cb is with the HD */
	int		retry_n;	/* NOT READY waits for this command */
	int		retry_armed;	/* timer_cb holds a NOT READY wait */
	int		retry_tur;	/* the wait's TUR is in flight */
	int		cap_retry;	/* bring-up READ CAPACITY NOT READY */
	unsigned	n_failed;	/* failed commands logged */
	int		poll_last;	/* last poll result + sense, logged */
	udi_ubit32_t	poll_sense;	/*  when they change */
} smap_rdata_t;

/* ---- units --------------------------------------------------------------- */

/*
 * A new unit number, if there is one: a released unit stays GONE (a
 * tombstone) until every slot has been used, so a caller polling INFO
 * sees the removal even when another disk arrives at once.  -1: none.
 */
static int
slot_alloc(void)
{
	int n, j;

	for (n = 0; n < 2 * SMAP_UNITS; n++) {
		j = (smap_blk_next + n) % SMAP_UNITS;
		if (smap_blk[j].rd == NULL &&
		    (!smap_blk[j].dead || n >= SMAP_UNITS))
			return j;
	}
	return -1;
}

/* may this unit be written? */
static int
unit_writable(const smap_blk_unit_t *u)
{
#ifdef SCSIMAP_WRITABLE
	(void)u;
	return 1;
#else
	return u->armed && !u->gone;
#endif
}

static smap_blk_unit_t *
unit_of(smap_u32 unit)
{
	return unit < SMAP_UNITS && smap_blk[unit].rd != NULL ?
		&smap_blk[unit] : NULL;
}

/*
 * The region owning an io CB.  As in the GIO mapper, the env may hand an
 * ack back on a reallocated CB, so initiator_context (ours, left alone by
 * the env and the HD) names the region and io_cb is refreshed.
 */
static smap_rdata_t *
rd_of_io(udi_scsi_io_cb_t *io)
{
	smap_rdata_t *rd = UDI_GCB(io)->initiator_context;

	rd->io_cb = io;
	return rd;
}

/* the HD answered io (io_ack / io_nak) */
static smap_rdata_t *
rd_of_io_back(udi_scsi_io_cb_t *io)
{
	smap_rdata_t *rd = rd_of_io(io);

	rd->io_out = 0;
	return rd;
}

/* ---- region callback ---------------- */

static void
smap_region_callback(udi_cb_t *gcb, void (*cbfn)(udi_cb_t *))
{
	_udi_channel_t *chan = (_udi_channel_t *)gcb->channel;
	_udi_region_t *region = chan->chan_region;
	_udi_cb_t *_cb = _UDI_CB_TO_HEADER(gcb);

	_cb->cb_flags |= _UDI_CB_CALLBACK;
	_cb->cb_func = (_udi_callback_func_t *)cbfn;
	_cb->op_idx = _UDI_CT_CANCEL;

	REGION_LOCK(region);
	_UDI_REGION_Q_APPEND(region, &_cb->cb_qlink);
	if (!REGION_IS_ACTIVE(region) && !REGION_IN_SCHED_Q(region)) {
		_OSDEP_REGION_SCHEDULE(region);	/* releases the lock */
		return;
	}
	REGION_UNLOCK(region);
}

/* ---- one command (inside the region) --------------------------------------- */

static void
cmd_issue(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_scsi_io_cb_t *io = UDI_MCB(gcb, udi_scsi_io_cb_t);
	smap_rdata_t *rd = rd_of_io(io);
	smap_blk_unit_t *u = &smap_blk[rd->unit];

	io->data_buf = buf;
	io->timeout = SMAP_TIMEOUT;
	io->flags = u->dir;
	io->attribute = UDI_SCSI_SIMPLE_TASK;
	io->cdb_len = u->cdb_len;
	udi_memcpy(io->cdb_ptr, u->cdb, u->cdb_len);
	rd->io_out = 1;
	udi_scsi_io_req(io);
}

/* the io CB's data buffer, if the HD gave one back: done with it */
static void
io_buf_drop(udi_scsi_io_cb_t *io)
{
	if (io->data_buf != NULL) {
		udi_buf_free(io->data_buf);
		io->data_buf = NULL;
	}
}

/*
 * start u->cdb; data to/from u->user (len bytes); rd->done when over.
 * Every command gets a new buffer, freed when it is answered: rewriting
 * the previous one (udi_buf_write over its whole size) left the env
 * holding segments of every earlier size, ~140 KB per unit after a few
 * 64 KiB reads, and kept it while the unit sat idle.
 */
static void
cmd_start(smap_rdata_t *rd)
{
	udi_scsi_io_cb_t *io = rd->io_cb;
	smap_blk_unit_t *u = &smap_blk[rd->unit];

	io_buf_drop(io);
	u->result = 0;
	u->actual = 0;
	u->sense = 0;
	if (u->len == 0) {
		cmd_issue(UDI_GCB(io), NULL);
		return;
	}
	/* both directions: a fully instantiated buffer of len bytes */
	udi_buf_write(cmd_issue, UDI_GCB(io), u->user, u->len, NULL, 0, 0,
		      rd->path);
}

static void poll_done(smap_rdata_t *rd, int result, udi_ubit32_t sense);
static void retry_tur_done(smap_rdata_t *rd, int result,
			   udi_ubit32_t sense);

/* a TUR of our own (media poll or NOT READY wait) came back */
static void
tur_done(smap_rdata_t *rd, int result, udi_ubit32_t sense)
{
	if (rd->retry_tur)
		retry_tur_done(rd, result, sense);
	else
		poll_done(rd, result, sense);
}

/* NOT READY that may pass: not MEDIUM NOT PRESENT (02/3A) */
static int
not_ready_transient(udi_ubit32_t sense)
{
	return (sense >> 16) == 0x02 && ((sense >> 8) & 0xFF) != 0x3A;
}

static void
smap_io_ack(udi_scsi_io_cb_t *io)
{
	smap_rdata_t *rd = rd_of_io_back(io);
	smap_blk_unit_t *u = &smap_blk[rd->unit];

	if (rd->polling || rd->retry_tur) {
		io_buf_drop(io);
		tur_done(rd, 0, 0);
		return;
	}
	if (u->dir == UDI_SCSI_DATA_IN && io->data_buf != NULL) {
		udi_size_t n = io->data_buf->buf_size;

		if (n > u->len)
			n = u->len;
		udi_buf_read(io->data_buf, 0, n, u->user);
		u->actual = (udi_ubit32_t)n;
	} else
		u->actual = u->len;
	io_buf_drop(io);
	u->result = 0;
	rd->done(rd);
}

static void
smap_io_nak(udi_scsi_io_cb_t *io, udi_status_t req_status,
	    udi_ubit8_t scsi_status, udi_ubit8_t sense_status,
	    udi_buf_t *sense_buf)
{
	smap_rdata_t *rd = rd_of_io_back(io);
	smap_blk_unit_t *u = &smap_blk[rd->unit];
	udi_ubit8_t s[SMAP_SENSE_LEN];

	io_buf_drop(io);
	udi_memset(s, 0, sizeof s);
	if (rd->polling || rd->retry_tur) {
		udi_ubit32_t sn = 0;

		if (sense_buf != NULL) {
			udi_size_t n = sense_buf->buf_size;

			if (n > sizeof s)
				n = sizeof s;
			udi_memset(s, 0, sizeof s);
			udi_buf_read(sense_buf, 0, n, s);
			if (sense_status == UDI_OK && n >= 14 &&
			    (s[0] & 0x7E) == 0x70)
				sn = ((udi_ubit32_t)(s[2] & 0x0F) << 16) |
				     ((udi_ubit32_t)s[12] << 8) | s[13];
			udi_buf_free(sense_buf);
		}
		tur_done(rd, req_status == UDI_SCSI_STAT_NOT_PRESENT ? -6 :
			 -4, sn);
		return;
	}
	u->sense = 0;
	if (sense_buf != NULL) {
		udi_size_t n = sense_buf->buf_size;

		if (n > sizeof s)
			n = sizeof s;
		udi_memset(s, 0, sizeof s);
		udi_buf_read(sense_buf, 0, n, s);
		if (sense_status == UDI_OK && n >= 14 &&
		    (s[0] & 0x7E) == 0x70)
			u->sense = ((udi_ubit32_t)(s[2] & 0x0F) << 16) |
				   ((udi_ubit32_t)s[12] << 8) | s[13];
		udi_buf_free(sense_buf);
	}
	if (req_status == UDI_SCSI_STAT_NOT_PRESENT) {
		u->gone = 1;
		u->armed = 0;
		u->result = -6;
	} else if ((u->sense >> 16) == 0x07)
		u->result = -5;		/* DATA PROTECT */
	else
		u->result = -4;
	/* the device's own words, for the first few failures */
	if (u->result == -4 && rd->n_failed++ < 6) {
		/* two calls: udi_debug_printf cuts lines at 100 bytes */
		udi_debug_printf("scsimap: unit %d: opcode 0x%02x failed: "
				 "status 0x%04x/0x%02x, sense %s%06x ",
				 rd->unit, (int)u->cdb[0], (int)req_status,
				 (int)scsi_status, sense_buf == NULL ? "none " :
				 sense_status != UDI_OK ? "failed " : "",
				 (unsigned)u->sense);
		udi_debug_printf("[%02x %02x %02x .. %02x %02x %02x %02x %02x "
				 "%02x]\n", s[0], s[1], s[2], s[7], s[12],
				 s[13], s[14], s[15], s[16]);
	}
	rd->done(rd);
}

/* ---- bring-up -------------------------------------------------------------- */

enum { B_INQ, B_TUR, B_TUR_WAIT, B_CAP10, B_CAP16, B_DONE };

static void bringup(smap_rdata_t *rd);
static void poll_arm(smap_rdata_t *rd);

static void
bringup_timer(udi_cb_t *gcb)
{
	smap_rdata_t *rd = gcb->context;

	rd->bringup_armed = 0;
	bringup(rd);
}

static udi_ubit32_t
be32(const udi_ubit8_t *p)
{
	return ((udi_ubit32_t)p[0] << 24) | ((udi_ubit32_t)p[1] << 16) |
	       ((udi_ubit32_t)p[2] << 8) | p[3];
}

static void
set_cmd(smap_blk_unit_t *u, const udi_ubit8_t *cdb, udi_ubit8_t n,
	udi_ubit16_t dir, udi_ubit32_t len, smap_u8 *user)
{
	udi_memset(u->cdb, 0, sizeof u->cdb);
	udi_memcpy(u->cdb, cdb, n);
	u->cdb_len = n;
	u->dir = dir;
	u->len = len;
	u->user = user;
}

static void
bringup_finish(smap_rdata_t *rd, const char *why)
{
	smap_blk_unit_t *u = &smap_blk[rd->unit];
	char v[9], p[17], r[5];

	udi_memcpy(v, u->inq + 8, 8);
	v[8] = 0;
	udi_memcpy(p, u->inq + 16, 16);
	p[16] = 0;
	udi_memcpy(r, u->inq + 32, 4);
	r[4] = 0;
	if (why == NULL) {
		u->ready = 1;
		udi_debug_printf("scsimap: unit %d: \"%s\" \"%s\" \"%s\", "
				 "%u%s blocks of %u bytes, %s\n", rd->unit,
				 v, p, r, (unsigned)u->blocks_lo,
				 u->blocks_hi ? " (+hi)" : "",
				 (unsigned)u->bsize,
#if defined(SCSIMAP_WRITABLE)
				 "writable (scratch build)"
#elif defined(SCSIMAP_ARM)
				 "read-only until armed"
#else
				 "read-only"
#endif
				 );
	} else
		udi_debug_printf("scsimap: unit %d: not ready: %s (sense "
				 "%06x)%s\n", rd->unit, why, (unsigned)u->sense,
				 rd->removable && u->result != -6 ?
				 "; polling for a medium" : "");
	rd->step = B_DONE;
	if (rd->bound_cb != NULL) {
		udi_channel_event_complete(UDI_MCB(rd->bound_cb,
					   udi_channel_event_cb_t), UDI_OK);
		rd->bound_cb = NULL;
	}
	if (u->result != -6)
		poll_arm(rd);
}

static void
bringup(smap_rdata_t *rd)
{
	smap_blk_unit_t *u = &smap_blk[rd->unit];
	udi_ubit8_t c[16];

	udi_memset(c, 0, sizeof c);
	if (rd->stopping && rd->step != B_DONE) {
		/* unbinding: no new command for a device going away */
		u->result = -6;
		bringup_finish(rd, "unbinding");
		return;
	}
	switch (rd->step) {
	case B_INQ:
		c[0] = 0x12;
		c[4] = SMAP_INQ_LEN;
		set_cmd(u, c, 6, UDI_SCSI_DATA_IN, SMAP_INQ_LEN, rd->scratch);
		rd->step = B_TUR;
		rd->tries = 0;
		rd->cap_retry = 0;
		break;
	case B_TUR:
		if (rd->tries == 0) {
			/* INQUIRY just finished */
			if (u->result != 0) {
				bringup_finish(rd, "INQUIRY failed");
				return;
			}
			udi_memcpy(u->inq, rd->scratch, SMAP_INQ_LEN);
			rd->removable = (u->inq[1] & 0x80) != 0;
		} else if (u->result == 0) {
			rd->step = B_CAP10;
			bringup(rd);
			return;
		} else if (u->result == -6) {
			bringup_finish(rd, "device gone");
			return;
		} else if (rd->removable && (u->sense >> 8) == 0x023A) {
			bringup_finish(rd, "no medium");
			return;
		} else if (rd->tries > SMAP_NOT_READY_TRIES) {
			bringup_finish(rd, "TEST UNIT READY");
			return;
		} else if ((u->sense >> 16) != 0x06) {
			/* not UNIT ATTENTION: wait before asking again */
			udi_time_t t;

			rd->step = B_TUR_WAIT;
			t.seconds = 0;
			t.nanoseconds = 200000000UL;
			rd->bringup_armed = 1;
			udi_timer_start(bringup_timer, rd->timer_cb, t);
			return;
		}
		/* FALLTHROUGH */
	case B_TUR_WAIT:
		rd->step = B_TUR;
		rd->tries++;
		set_cmd(u, c, 6, 0, 0, NULL);
		break;
	case B_CAP10:
		if (rd->tries > 0 && u->cdb[0] == 0x00) {
			c[0] = 0x25;
			set_cmd(u, c, 10, UDI_SCSI_DATA_IN, 8, rd->scratch);
			rd->tries = -1;
			break;
		}
		if (u->result == -4 && not_ready_transient(u->sense) &&
		    rd->cap_retry < SMAP_CAP_RETRIES) {
			/* NOT READY (not 02/3A): TUR until ready, then again */
			udi_time_t t;

			if (rd->cap_retry++ == 0)
				udi_debug_printf("scsimap: unit %d: READ CAPACITY: "
						 "NOT READY (sense %06x): waiting\n",
						 rd->unit, (unsigned)u->sense);
			rd->step = B_TUR_WAIT;
			rd->tries = 1;
			t.seconds = 0;
			t.nanoseconds = 200000000UL;
			rd->bringup_armed = 1;
			udi_timer_start(bringup_timer, rd->timer_cb, t);
			return;
		}
		if (u->result != 0 || u->actual < 8) {
			bringup_finish(rd, "READ CAPACITY(10)");
			return;
		}
		u->bsize = be32(rd->scratch + 4);
		if (be32(rd->scratch) != 0xFFFFFFFFUL) {
			u->blocks_lo = be32(rd->scratch) + 1;
			u->blocks_hi = u->blocks_lo == 0;
			if (u->bsize == 0 || u->bsize > 65536 ||
			    (u->bsize & (u->bsize - 1)) != 0) {
				bringup_finish(rd, "odd block size");
				return;
			}
			bringup_finish(rd, NULL);
			return;
		}
		c[0] = 0x9E;
		c[1] = 0x10;
		c[13] = 32;
		set_cmd(u, c, 16, UDI_SCSI_DATA_IN, 32, rd->scratch);
		rd->step = B_CAP16;
		break;
	case B_CAP16:
		if (u->result == -4 && not_ready_transient(u->sense) &&
		    rd->cap_retry < SMAP_CAP_RETRIES) {
			udi_time_t t;

			rd->cap_retry++;
			rd->step = B_TUR_WAIT;
			rd->tries = 1;
			t.seconds = 0;
			t.nanoseconds = 200000000UL;
			rd->bringup_armed = 1;
			udi_timer_start(bringup_timer, rd->timer_cb, t);
			return;
		}
		if (u->result != 0 || u->actual < 12) {
			bringup_finish(rd, "READ CAPACITY(16)");
			return;
		}
		/* last LBA (64 bits) + 1 */
		u->blocks_hi = be32(rd->scratch);
		u->blocks_lo = be32(rd->scratch + 4) + 1;
		if (u->blocks_lo == 0)
			u->blocks_hi++;
		u->bsize = be32(rd->scratch + 8);
		if (u->bsize == 0 || u->bsize > 65536 ||
		    (u->bsize & (u->bsize - 1)) != 0) {
			bringup_finish(rd, "odd block size");
			return;
		}
		bringup_finish(rd, NULL);
		return;
	default:
		return;
	}
	rd->done = bringup;
	cmd_start(rd);
}

/* ---- udi_scsi PD ops -------------------------------------------------------- */

static void alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb);
static void path_got(udi_cb_t *gcb, udi_buf_path_t path);

static void
alloc_step(smap_rdata_t *rd, udi_cb_t *gcb)
{
	if (rd->io_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, SMAP_CB_IO,
			     UDI_GCB(rd->bind_cb)->channel);
	else if (rd->timer_cb == NULL)
		udi_cb_alloc(alloc_next, gcb, SMAP_CB_GCB, UDI_NULL_CHANNEL);
	else if (rd->path == UDI_NULL_BUF_PATH)
		udi_buf_path_alloc(path_got, gcb);
	else {
		rd->bind_out = 1;
		udi_scsi_bind_req(rd->bind_cb, 0, 1, SMAP_SENSE_LEN, 0);
	}
}

static void
alloc_next(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	smap_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_cb == NULL) {
		rd->io_cb = UDI_MCB(new_cb, udi_scsi_io_cb_t);
		rd->io_cb->data_buf = NULL;
		new_cb->initiator_context = rd;	/* see rd_of_io */
	} else
		rd->timer_cb = new_cb;
	alloc_step(rd, gcb);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	smap_rdata_t *rd = gcb->context;

	rd->path = path;
	alloc_step(rd, gcb);
}

static void
smap_channel_event_ind(udi_channel_event_cb_t *cb)
{
	smap_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	i = slot_alloc();
	if (i < 0) {
		udi_debug_printf("scsimap: too many units\n");
		udi_channel_event_complete(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_memset(&smap_blk[i], 0, sizeof smap_blk[i]);
	smap_blk[i].rd = rd;
	smap_blk_next = (i + 1) % SMAP_UNITS;
	rd->unit = i;
	rd->bound_cb = UDI_GCB(cb);
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			      udi_scsi_bind_cb_t);
	rd->path = UDI_NULL_BUF_PATH;
	alloc_step(rd, UDI_GCB(cb));
}

static void
smap_bind_ack(udi_scsi_bind_cb_t *cb, udi_ubit32_t hd_timeout_increase,
	      udi_status_t status)
{
	smap_rdata_t *rd = UDI_GCB(cb)->context;

	(void)hd_timeout_increase;
	rd->bind_out = 0;
	if (status != UDI_OK) {
		udi_debug_printf("scsimap: unit %d: bind failed (%d)\n",
				 rd->unit, (int)status);
		smap_blk[rd->unit].rd = NULL;
		udi_channel_event_complete(UDI_MCB(rd->bound_cb,
					   udi_channel_event_cb_t), status);
		rd->bound_cb = NULL;
		return;
	}
	rd->step = B_INQ;
	bringup(rd);
}

static void
smap_unbind_ack(udi_scsi_bind_cb_t *cb)
{
	smap_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind_mgmt;

	rd->bind_out = 0;
	rd->unbind_mgmt = NULL;
	if (m != NULL)
		udi_devmgmt_ack(m, 0, UDI_OK);
}

static void
smap_ctl_ack(udi_scsi_ctl_cb_t *cb, udi_status_t status)
{
	(void)status;
	udi_cb_free(UDI_GCB(cb));
}

static void
smap_event_ind(udi_scsi_event_cb_t *cb)
{
	udi_scsi_event_res(cb);
}

/* ---- media polling (removable units) ------------------------------------ */

/* 02/3A (no medium) or any UNIT ATTENTION (medium may have changed) */
static int
medium_sense(udi_ubit32_t sense)
{
	return (sense >> 8) == 0x023A || (sense >> 16) == 0x06;
}

/* the unit's medium is gone or changed: no more I/O, no arming */
static void
medium_lost(smap_rdata_t *rd, udi_ubit32_t sense)
{
	smap_blk_unit_t *u = &smap_blk[rd->unit];

	if (!rd->medium_lost)
		udi_debug_printf("scsimap: unit %d: medium %s (sense %06x): "
				 "GONE\n", rd->unit, (sense >> 16) == 0x06 ?
				 "may have changed" : "removed",
				 (unsigned)sense);
	u->gone = 1;
	u->armed = 0;
	rd->medium_lost = 1;
}

/*
 * Retire the unit (a GONE tombstone) and carry on as a new, not ready
 * unit number.  Only when no API command is outstanding on the unit.
 */
static void
slot_move(smap_rdata_t *rd)
{
	smap_blk_unit_t *o = &smap_blk[rd->unit], *u;
	int j = slot_alloc();

	rd->medium_lost = 0;
	if (j < 0) {
		/* every unit in use: keep this one, not ready */
		udi_debug_printf("scsimap: unit %d: no free unit: reused "
				 "for the next medium\n", rd->unit);
		o->ready = 0;
		o->gone = 0;
		o->armed = 0;
		o->blocks_lo = o->blocks_hi = 0;
		return;
	}
	u = &smap_blk[j];
	udi_memset(u, 0, sizeof *u);
	u->rd = rd;
	udi_memcpy(u->inq, o->inq, SMAP_INQ_LEN);
	smap_blk_next = (j + 1) % SMAP_UNITS;
	o->gone = 1;
	o->armed = 0;
	o->dead = 1;
	o->ready = 1;		/* INFO keeps answering (GONE) */
	o->rd = NULL;
	udi_debug_printf("scsimap: unit %d retired; the next medium will be "
			 "unit %d\n", rd->unit, j);
	rd->unit = j;
}

static void
poll_tick(udi_cb_t *gcb)
{
	smap_rdata_t *rd = gcb->context;
	smap_blk_unit_t *u = &smap_blk[rd->unit];
	udi_scsi_io_cb_t *io = rd->io_cb;

	rd->poll_armed = 0;
	if (rd->stopping)
		return;
	if (u->busy) {			/* the caller's turn */
		poll_arm(rd);
		return;
	}
	if (rd->medium_lost)
		slot_move(rd);
	io_buf_drop(io);
	rd->polling = 1;
	io->timeout = SMAP_POLL_TIMEOUT;
	io->flags = 0;
	io->attribute = UDI_SCSI_SIMPLE_TASK;
	io->cdb_len = 6;
	udi_memset(io->cdb_ptr, 0, 6);	/* TEST UNIT READY */
	rd->io_out = 1;
	udi_scsi_io_req(io);
}

static void
poll_arm(smap_rdata_t *rd)
{
	udi_time_t t;

	if (!rd->removable || rd->stopping || rd->poll_armed)
		return;
	rd->poll_armed = 1;
	t.seconds = SMAP_MEDIA_POLL_MS / 1000;
	t.nanoseconds = (SMAP_MEDIA_POLL_MS % 1000) * 1000000UL;
	udi_timer_start(poll_tick, rd->timer_cb, t);
}

static void api_done(smap_rdata_t *rd);

static void
poll_done(smap_rdata_t *rd, int result, udi_ubit32_t sense)
{
	smap_blk_unit_t *u = &smap_blk[rd->unit];

	rd->polling = 0;
	if (!u->ready && (result != rd->poll_last || sense != rd->poll_sense))
		udi_debug_printf("scsimap: unit %d: waiting for a medium: "
				 "TEST UNIT READY %s (sense %06x)\n", rd->unit,
				 result == 0 ? "ok" : result == -6 ? "gone" :
				 "failed", (unsigned)sense);
	rd->poll_last = result;
	rd->poll_sense = sense;
	if (result == -6) {
		u->gone = 1;
		u->armed = 0;
		rd->stopping = 1;	/* the device is gone: stop polling */
	} else if (u->ready && !u->gone && result != 0 &&
		   medium_sense(sense))
		medium_lost(rd, sense);
	else if (!u->ready && result == 0 && !rd->stopping) {
		/* a medium: READ CAPACITY, then READY */
		u->gone = 0;
		rd->step = B_CAP10;
		rd->tries = 1;
		rd->cap_retry = 0;
		u->cdb[0] = 0x00;
		bringup(rd);
		return;
	}
	if (rd->api_waiting) {
		rd->api_waiting = 0;
		if (u->gone || rd->stopping) {
			/* never sent: it was meant for the old medium */
			u->result = -6;
			api_done(rd);
		} else {
			rd->done = api_done;
			cmd_start(rd);
		}
	}
	if (rd->medium_lost && !u->busy)
		slot_move(rd);
	poll_arm(rd);
}

/* ---- host API -------------------------------------------------------------- */

static void retry_wait(smap_rdata_t *rd);

static void
api_done(smap_rdata_t *rd)
{
	smap_blk_unit_t *u = &smap_blk[rd->unit];

	if (u->result == -4 && not_ready_transient(u->sense) &&
	    !rd->stopping && rd->retry_n < SMAP_NR_RETRIES) {
		retry_wait(rd);
		return;
	}
	if (rd->retry_n > 0) {
		udi_debug_printf("scsimap: unit %d: opcode 0x%02x %s after %d "
				 "NOT READY wait%s (sense %06x)\n", rd->unit,
				 (int)u->cdb[0], u->result == 0 ? "done" :
				 "failed", rd->retry_n, rd->retry_n > 1 ? "s" :
				 "", (unsigned)u->sense);
		rd->retry_n = 0;
		poll_arm(rd);		/* retry_wait took the poll timer */
	}
	if (rd->removable && u->result == -4 && medium_sense(u->sense))
		medium_lost(rd, u->sense);
	u->done = 1;
}

/* ---- NOT READY: wait, TEST UNIT READY, then the command again ------------ */

static void
retry_timer(udi_cb_t *gcb)
{
	smap_rdata_t *rd = gcb->context;
	udi_scsi_io_cb_t *io = rd->io_cb;

	rd->retry_armed = 0;
	if (rd->stopping) {
		smap_blk[rd->unit].result = -6;
		api_done(rd);
		return;
	}
	io_buf_drop(io);
	rd->retry_tur = 1;
	io->timeout = SMAP_POLL_TIMEOUT;
	io->flags = 0;
	io->attribute = UDI_SCSI_SIMPLE_TASK;
	io->cdb_len = 6;
	udi_memset(io->cdb_ptr, 0, 6);	/* TEST UNIT READY */
	rd->io_out = 1;
	udi_scsi_io_req(io);
}

static void
retry_wait(smap_rdata_t *rd)
{
	smap_blk_unit_t *u = &smap_blk[rd->unit];
	udi_time_t t;

	if (rd->retry_n++ == 0)
		udi_debug_printf("scsimap: unit %d: opcode 0x%02x: NOT READY "
				 "(sense %06x): waiting up to %d ms\n", rd->unit,
				 (int)u->cdb[0], (unsigned)u->sense,
				 SMAP_NR_RETRIES * SMAP_NR_WAIT_MS);
	if (rd->poll_armed) {		/* one timer CB: the poll waits */
		udi_timer_cancel(rd->timer_cb);
		rd->poll_armed = 0;
	}
	rd->retry_armed = 1;
	t.seconds = 0;
	t.nanoseconds = SMAP_NR_WAIT_MS * 1000000UL;
	udi_timer_start(retry_timer, rd->timer_cb, t);
}

static void
retry_tur_done(smap_rdata_t *rd, int result, udi_ubit32_t sense)
{
	smap_blk_unit_t *u = &smap_blk[rd->unit];

	rd->retry_tur = 0;
	if (result == 0 && !rd->stopping) {
		/* ready: the command again (u->cdb is untouched) */
		rd->done = api_done;
		cmd_start(rd);
		return;
	}
	if (result == -6 || rd->stopping) {
		u->gone = 1;
		u->armed = 0;
		u->result = -6;
		u->sense = sense;
		api_done(rd);
		return;
	}
	/*
	 * Still NOT READY: wait again (api_done counts).  02/3A or a UNIT
	 * ATTENTION: the medium is gone or changed, the command fails with
	 * that sense (and api_done retires a removable unit).
	 */
	u->result = -4;
	u->sense = sense;
	api_done(rd);
}

static void
api_start(udi_cb_t *gcb)
{
	smap_rdata_t *rd = rd_of_io(UDI_MCB(gcb, udi_scsi_io_cb_t));

	if (rd->polling) {
		rd->api_waiting = 1;	/* poll_done starts it */
		return;
	}
	if (rd->stopping) {
		/* unbinding: never sent */
		smap_blk[rd->unit].result = -6;
		api_done(rd);
		return;
	}
	rd->done = api_done;
	cmd_start(rd);
}

smap_u32
smap_units(void)
{
	smap_u32 i, n = 0;

	for (i = 0; i < SMAP_UNITS; i++)
		if (smap_blk[i].rd != NULL || smap_blk[i].dead)
			n = i + 1;
	return n;
}

int
smap_ready(smap_u32 unit)
{
	smap_blk_unit_t *u = unit_of(unit);

	return u != NULL && u->ready && !u->gone;
}

int
smap_info(smap_u32 unit, smap_u32 *block_size, smap_u32 *blocks_lo,
		smap_u32 *blocks_hi, smap_u32 *flags)
{
	smap_blk_unit_t *u = unit < SMAP_UNITS && (smap_blk[unit].rd != NULL ||
						 smap_blk[unit].dead) ?
		&smap_blk[unit] : NULL;
	smap_u32 f = 0;

	if (u == NULL || (!u->ready && !u->dead))
		return -2;
	if (!unit_writable(u))
		f |= SMAP_READ_ONLY;
	if (u->inq[1] & 0x80)
		f |= SMAP_REMOVABLE;
	if (u->gone)
		f |= SMAP_GONE;
	if (block_size)
		*block_size = u->bsize;
	if (blocks_lo)
		*blocks_lo = u->blocks_lo;
	if (blocks_hi)
		*blocks_hi = u->blocks_hi;
	if (flags)
		*flags = f;
	return 0;
}

int
smap_ident(smap_u32 unit, char *out, smap_u32 len)
{
	smap_blk_unit_t *u = unit_of(unit);
	static const struct { int off, n; } f[3] = { {8, 8}, {16, 16},
						      {32, 4} };
	smap_u32 o = 0;
	int i, j, n;

	if (u == NULL || !u->ready || out == NULL || len == 0)
		return -2;
	for (i = 0; i < 3; i++) {
		n = f[i].n;
		while (n > 0 && (u->inq[f[i].off + n - 1] == ' ' ||
				 u->inq[f[i].off + n - 1] == 0))
			n--;
		if (i > 0 && o + 1 < len)
			out[o++] = ' ';
		for (j = 0; j < n && o + 1 < len; j++) {
			char ch = (char)u->inq[f[i].off + j];

			out[o++] = (ch >= 0x20 && ch < 0x7F) ? ch : '?';
		}
	}
	out[o] = 0;
	return 0;
}

int
smap_arm_write(smap_u32 unit, smap_u32 blocks_lo, smap_u32 blocks_hi,
		     const char *ident)
{
	smap_blk_unit_t *u = unit_of(unit);
	char id[40];

	if (u == NULL || !u->ready)
		return -2;
	if (u->gone)
		return -6;
#ifndef SCSIMAP_ARM
	(void)blocks_lo;
	(void)blocks_hi;
	(void)ident;
	udi_debug_printf("scsimap: unit %d: arm refused: not an arming "
			 "build\n", (int)unit);
	return -5;
#else
	smap_ident(unit, id, sizeof id);
	if (ident == NULL || udi_strcmp(id, ident) != 0 ||
	    blocks_lo != u->blocks_lo || blocks_hi != u->blocks_hi) {
		udi_debug_printf("scsimap: unit %d: arm refused: unit is "
				 "\"%s\", %u%s blocks\n", (int)unit, id,
				 (unsigned)u->blocks_lo,
				 u->blocks_hi ? " (+hi)" : "");
		return -8;
	}
	u->armed = 1;
	udi_debug_printf("scsimap: unit %d: WRITES ARMED: \"%s\", %u%s "
			 "blocks\n", (int)unit, id, (unsigned)u->blocks_lo,
			 u->blocks_hi ? " (+hi)" : "");
	return 0;
#endif
}

int
smap_disarm(smap_u32 unit)
{
	smap_blk_unit_t *u = unit < SMAP_UNITS ? &smap_blk[unit] : NULL;

	if (u == NULL)
		return -2;
	u->armed = 0;
	return 0;
}

/* range check: lba + count <= blocks, count * bsize <= max */
static int
check_range(smap_blk_unit_t *u, smap_u32 lba_lo, smap_u32 lba_hi, smap_u32 count)
{
	smap_u32 end_lo, end_hi;

	if (count == 0 || u->bsize == 0 ||
	    count > SMAP_MAX_XFER / u->bsize)
		return -3;
	end_lo = lba_lo + count;
	end_hi = lba_hi + (end_lo < lba_lo);
	if (end_hi < lba_hi)
		return -3;	/* wrapped */
	if (end_hi > u->blocks_hi ||
	    (end_hi == u->blocks_hi && end_lo > u->blocks_lo))
		return -3;
	return 0;
}

int
smap_start(smap_u32 unit, smap_u32 op, smap_u32 lba_lo, smap_u32 lba_hi,
		 smap_u32 count, smap_u8 *buf)
{
	smap_blk_unit_t *u = unit_of(unit);
	int write = op == SMAP_OP_WRITE;
	udi_ubit8_t c[16];

	if (op == SMAP_OP_FLUSH) {
		/* SYNCHRONIZE CACHE (10), the whole medium, no data */
		if (u == NULL || !u->ready)
			return -2;
		if (u->gone)
			return -6;
		if (u->busy)
			return -1;
		udi_memset(c, 0, sizeof c);
		c[0] = 0x35;
		set_cmd(u, c, 10, 0, 0, NULL);
		u->busy = 1;
		u->done = 0;
		u->count = 0;
		u->write = 1;
		smap_region_callback(UDI_GCB(u->rd->io_cb), api_start);
		return 0;
	}
	if (op != SMAP_OP_READ && !write)
		return -3;
	if (u == NULL || !u->ready)
		return write ? -5 : -2;
	if (u->gone)
		return -6;
	if (write && !unit_writable(u))
		return -5;	/* not armed: never reaches the HD */
	if (u->busy)
		return -1;
	if (buf == NULL || check_range(u, lba_lo, lba_hi, count) < 0)
		return -3;
	udi_memset(c, 0, sizeof c);
	if (lba_hi == 0 && count <= 0xFFFF) {
		c[0] = (udi_ubit8_t)(write ? 0x2A : 0x28);	/* (10) */
		c[2] = (udi_ubit8_t)(lba_lo >> 24);
		c[3] = (udi_ubit8_t)(lba_lo >> 16);
		c[4] = (udi_ubit8_t)(lba_lo >> 8);
		c[5] = (udi_ubit8_t)lba_lo;
		c[7] = (udi_ubit8_t)(count >> 8);
		c[8] = (udi_ubit8_t)count;
		set_cmd(u, c, 10, write ? UDI_SCSI_DATA_OUT : UDI_SCSI_DATA_IN,
			count * u->bsize, buf);
	} else {
		c[0] = (udi_ubit8_t)(write ? 0x8A : 0x88);	/* (16) */
		c[2] = (udi_ubit8_t)(lba_hi >> 24);
		c[3] = (udi_ubit8_t)(lba_hi >> 16);
		c[4] = (udi_ubit8_t)(lba_hi >> 8);
		c[5] = (udi_ubit8_t)lba_hi;
		c[6] = (udi_ubit8_t)(lba_lo >> 24);
		c[7] = (udi_ubit8_t)(lba_lo >> 16);
		c[8] = (udi_ubit8_t)(lba_lo >> 8);
		c[9] = (udi_ubit8_t)lba_lo;
		c[10] = (udi_ubit8_t)(count >> 24);
		c[11] = (udi_ubit8_t)(count >> 16);
		c[12] = (udi_ubit8_t)(count >> 8);
		c[13] = (udi_ubit8_t)count;
		set_cmd(u, c, 16, write ? UDI_SCSI_DATA_OUT : UDI_SCSI_DATA_IN,
			count * u->bsize, buf);
	}
	u->busy = 1;
	u->done = 0;
	u->count = count;
	u->write = write;
	smap_region_callback(UDI_GCB(u->rd->io_cb), api_start);
	return 0;
}

int
smap_poll(smap_u32 unit, smap_u32 *sense)
{
	smap_blk_unit_t *u = unit < SMAP_UNITS ? &smap_blk[unit] : NULL;

	if (sense)
		*sense = 0;
	if (u == NULL || !u->busy)
		return -2;
	if (!u->done)
		return -7;
	u->busy = 0;
	u->user = NULL;
	if (u->dead)
		u->rd = NULL;	/* released while this was unpolled */
	if (sense)
		*sense = u->sense;
	if (u->result < 0)
		return u->result;
	if (!u->write && u->actual < u->len)
		return -4;		/* short read: no sense */
	return (int)u->count;
}

static int
blk_rw(smap_u32 unit, smap_u32 op, smap_u32 lba_lo, smap_u32 lba_hi, smap_u32 count,
       smap_u8 *buf, smap_u32 *sense)
{
	int r;

	if (sense)
		*sense = 0;
	r = smap_start(unit, op, lba_lo, lba_hi, count, buf);
	if (r < 0) {
		if (r == -5 && sense)
			*sense = 0x072700;	/* as DATA PROTECT */
		return r;
	}
	while ((r = smap_poll(unit, sense)) == -7) {
		smap_wait();
	}
	return r;
}

int
smap_read(smap_u32 unit, smap_u32 lba_lo, smap_u32 lba_hi, smap_u32 count,
		smap_u8 *buf, smap_u32 *sense)
{
	return blk_rw(unit, SMAP_OP_READ, lba_lo, lba_hi, count, buf,
		      sense);
}

int
smap_write(smap_u32 unit, smap_u32 lba_lo, smap_u32 lba_hi, smap_u32 count,
		 const smap_u8 *buf, smap_u32 *sense)
{
	return blk_rw(unit, SMAP_OP_WRITE, lba_lo, lba_hi, count,
		      (smap_u8 *)buf, sense);
}

#ifdef SCSIMAP_PASSTHRU
/*
 * Test builds only: send any CDB (see smap_disk.h).  A data-out
 * command needs a writable unit, as smap_write does.
 */
int
smap_cdb(smap_u32 unit, const smap_u8 *cdb, smap_u32 cdb_len, smap_u32 dir,
	       smap_u8 *buf, smap_u32 len, smap_u32 *actual, smap_u32 *sense)
{
	smap_blk_unit_t *u = unit_of(unit);
	int r;

	if (actual)
		*actual = 0;
	if (sense)
		*sense = 0;
	if (u == NULL)
		return -2;
	if (u->gone)
		return -6;
	if (u->busy)
		return -1;
	if (cdb == NULL || cdb_len == 0 || cdb_len > 16 || dir > 2 ||
	    (len > 0 && (buf == NULL || dir == 0)) ||
	    len > SMAP_MAX_XFER)
		return -3;
	if (dir == 2 && !unit_writable(u))
		return -5;
	set_cmd(u, cdb, (udi_ubit8_t)cdb_len, dir == 1 ? UDI_SCSI_DATA_IN :
		dir == 2 ? UDI_SCSI_DATA_OUT : 0, len, buf);
	u->busy = 1;
	u->done = 0;
	u->count = 0;
	u->write = dir == 2;
	smap_region_callback(UDI_GCB(u->rd->io_cb), api_start);
	while (!u->done) {
		smap_wait();
	}
	u->busy = 0;
	u->user = NULL;
	if (u->dead)
		u->rd = NULL;
	if (actual)
		*actual = u->actual;
	if (sense)
		*sense = u->sense;
	r = u->result;
	return r;
}
#endif

int
smap_flush(smap_u32 unit, smap_u32 *sense)
{
	return blk_rw(unit, SMAP_OP_FLUSH, 0, 0, 0, NULL, sense);
}

/* ---- management ---------------------------------------------------------- */

static void
smap_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
smap_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}

static void
smap_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	smap_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op == UDI_DMGMT_UNBIND && (rd->bind_cb == NULL ||
				       rd->unbind_mgmt != NULL))
		udi_debug_printf("scsimap: unit %d: unbind ignored (%s)\n",
				 rd->unit, rd->bind_cb == NULL ? "not bound" :
				 "already unbinding");
	if (op == UDI_DMGMT_UNBIND) {
		rd->stopping = 1;
		if (rd->poll_armed) {
			udi_timer_cancel(rd->timer_cb);
			rd->poll_armed = 0;
		}
		if (rd->bringup_armed) {
			/* a bring-up waiting out NOT READY: end it here */
			udi_timer_cancel(rd->timer_cb);
			rd->bringup_armed = 0;
			bringup(rd);
		}
		if (rd->retry_armed) {
			/* an API command waiting out NOT READY: fails now */
			udi_timer_cancel(rd->timer_cb);
			rd->retry_armed = 0;
			smap_blk[rd->unit].result = -6;
			api_done(rd);
		}
	}
	if (op == UDI_DMGMT_UNBIND && rd->bind_cb != NULL &&
	    rd->unbind_mgmt == NULL) {
		if (rd->unit >= 0 && rd->unit < SMAP_UNITS &&
		    smap_blk[rd->unit].rd == rd) {
			smap_blk[rd->unit].gone = 1;
			smap_blk[rd->unit].armed = 0;
			udi_debug_printf("scsimap: unit %d: unbound: gone\n",
					 rd->unit);
		}
		rd->unbind_mgmt = cb;
		udi_scsi_unbind_req(rd->bind_cb);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
smap_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	smap_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->unit >= 0 && rd->unit < SMAP_UNITS &&
	    smap_blk[rd->unit].rd == rd) {
		smap_blk_unit_t *u = &smap_blk[rd->unit];

		u->gone = 1;
		u->armed = 0;
		u->dead = 1;
		if (!u->busy)
			u->rd = NULL;	/* else at its poll */
		udi_debug_printf("scsimap: unit %d: released%s\n", rd->unit,
				 smap_blk[rd->unit].busy ?
				 " (a transfer is still unpolled)" : "");
	}
	/*
	 * Free what the region owns: the io CB and its data buffer (up to
	 * SMAP_MAX_XFER, kept between commands), the timer CB, the
	 * buffer path and the bind CB.  Every unplug ends here, so anything
	 * left is lost for good.  A CB still with the HD (never, after a
	 * completed unbind) is left alone rather than freed under it.
	 */
	if (rd->poll_armed || rd->bringup_armed || rd->retry_armed) {
		udi_timer_cancel(rd->timer_cb);
		rd->poll_armed = rd->bringup_armed = rd->retry_armed = 0;
	}
	if (rd->io_cb != NULL && !rd->io_out) {
		if (rd->io_cb->data_buf != NULL)
			udi_buf_free(rd->io_cb->data_buf);
		udi_cb_free(UDI_GCB(rd->io_cb));
		rd->io_cb = NULL;
	} else if (rd->io_cb != NULL)
		udi_debug_printf("scsimap: unit %d: io CB still out at final "
				 "cleanup\n", rd->unit);
	if (rd->timer_cb != NULL) {
		udi_cb_free(rd->timer_cb);
		rd->timer_cb = NULL;
	}
	if (rd->path != UDI_NULL_BUF_PATH) {
		udi_buf_path_free(rd->path);
		rd->path = UDI_NULL_BUF_PATH;
	}
	if (rd->bind_cb != NULL && !rd->bind_out) {
		udi_cb_free(UDI_GCB(rd->bind_cb));
		rd->bind_cb = NULL;
	}
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t smap_mgmt_ops = {
	smap_usage_ind,
	smap_enumerate_req,
	smap_devmgmt_req,
	smap_final_cleanup_req
};

static udi_scsi_pd_ops_t smap_scsi_ops = {
	smap_channel_event_ind,
	smap_bind_ack,
	smap_unbind_ack,
	smap_io_ack,
	smap_io_nak,
	smap_ctl_ack,
	smap_event_ind
};

static udi_ubit8_t smap_flags[8] = { 0 };

static udi_primary_init_t smap_primary_init = {
	&smap_mgmt_ops,
	smap_flags,
	0,
	0,
	sizeof (smap_rdata_t),
	0,
	0
};

static udi_ops_init_t smap_ops_init_list[] = {
	{ SMAP_OPS_SCSI, SMAP_SCSI_META, UDI_SCSI_PD_OPS_NUM, 0,
	  (udi_ops_vector_t *)&smap_scsi_ops, smap_flags },
	{ 0 }
};

static udi_cb_init_t smap_cb_init_list[] = {
	{ SMAP_CB_BIND, SMAP_SCSI_META, UDI_SCSI_BIND_CB_NUM, 0, 0, NULL },
	{ SMAP_CB_IO, SMAP_SCSI_META, UDI_SCSI_IO_CB_NUM, 0, 16, NULL },
	{ 0 }
};

static udi_gcb_init_t smap_gcb_init_list[] = {
	{ SMAP_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&smap_primary_init,
	NULL,
	smap_ops_init_list,
	smap_cb_init_list,
	smap_gcb_init_list,
	NULL
};
