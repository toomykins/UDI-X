/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_viosnd/viosnd.c -- UDI driver for the virtio sound device
 * (OASIS VIRTIO 1.2 §5.14) over virtio-PCI: a udi_x_audio provider with
 * one audio function.  Transport, initialisation and virtqueues are the
 * shared library in drivers/virtio.  Strict ISO C90, one region.
 *
 * Mapping
 *   endpoint  a PCM stream of the device whose formats and rates have
 *             udi_x_audio names; a stream's id is its endpoint's
 *   terminal  a jack, or if the device describes none for a direction,
 *             one built-in terminal of unknown kind
 *   control   the presence of each jack (the device has no volume)
 * The device is asked for these when the client binds: for the streams
 * and channel maps once, for the jacks each time.
 *
 * Control requests go out one at a time.  Stream operations wait in a
 * queue of jobs, and a job is a short sequence of control requests.
 *
 * Samples go through DMA pages of the driver, one per period.  The slots
 * of a stream form a ring in the order in which the device got them.
 * Playback slots are filled from the client's buffers.  Capture slots are
 * always with the device while the stream runs, so that a late client
 * loses whole periods, which are counted.
 *
 * A period counts as played when the device returns it.  The device may
 * still have it in a buffer of its own then: virtio has no finer position.
 *
 * Only a RELEASE or a reset gets buffers back from the device.  A page it
 * may still use is never freed before that.  A control request without an
 * answer takes the whole device out of service until the driver is unbound,
 * which resets it.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_audio.h>

#include "../virtio/virtio.h"
#include "viosnd_hw.h"

/* ---- indices (udiprops.txt) ------------------------------------------- */

#define SN_META_BUS	1
#define SN_META_AUDIO	2

#define SN_OPS_DEV	1
#define SN_OPS_AUDIO	2
#define SN_OPS_INTR	3

#define SN_CB_BUS_BIND		1
#define SN_CB_INTR_ATTACH	2
#define SN_CB_INTR_EVENT	3
#define SN_CB_INTR_DETACH	4
#define SN_CB_GCB		5
#define SN_CB_EVENT		6

#define SN_N_ATTR	6

/* ---- limits ------------------------------------------------------------- */

#define SN_STREAMS	16		/* endpoints */
#define SN_JACKS	30		/* with two built-in ones: 32 bits */
#define SN_CHMAPS	32
#define SN_MIN_PERIODS	2
#define SN_PERIODS	8		/* slots of a stream */
#define SN_SEGS		3		/* descriptors of an I/O message */
#define SN_MAX_REQ	32		/* requests the client may have out */
#define SN_JOBS		(SN_MAX_REQ + SN_STREAMS)	/* a DRAIN gets in twice */
#define SN_EVENTS	4		/* event cbs */
#define SN_EVQ		16		/* events waiting for one */
#define SN_DEV_EVENTS	8		/* event buffers with the device */

#define SN_TICK		50		/* ms */
#define SN_CTL_TICKS	60		/* 3 s for a control request */
#define SN_STALL_TICKS	40		/* 2 s and two periods for a period */

/* the control page */
#define SN_REQ_OFF	0
#define SN_RSP_OFF	512
#define SN_EVT_OFF	2048
/* the last page of a stream: a header and a status for each slot */
#define SN_META_SIZE	32
#define SN_META_STATUS	16

#define SN_BIT(n)	((udi_ubit32_t)1 << (n))

/* ---- the driver ----------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} sn_chan_t;

#define SL_FREE		0
#define SL_DEVICE	1		/* the device has the page */
#define SL_DONE		2		/* and gave it back */
typedef struct {
	udi_x_audio_data_cb_t *cb;	/* playback; NULL: silence */
	udi_ubit32_t	used;		/* bytes the device says it wrote */
	udi_ubit8_t	stream;
	udi_ubit8_t	state;
} sn_slot_t;

/* the client's view of a stream */
#define S_FREE		0
#define S_OPENING	1
#define S_OPEN		2		/* stopped */
#define S_RUNNING	3
#define S_LOST		4		/* the device kept some pages */

typedef struct {
	udi_ubit16_t	id;		/* index in st[] */
	/* the endpoint, from the device */
	udi_ubit32_t	vid;		/* the device's stream id */
	udi_ubit32_t	nid, features;
	udi_ubit32_t	formats, rates;	/* UDI_X_AUDIO_* masks */
	udi_ubit32_t	terminals;
	udi_ubit8_t	dir, ch_min, ch_max;
	udi_ubit8_t	chmap[UDI_X_AUDIO_CH_MAX];

	/* the stream */
	udi_ubit8_t	state;
	udi_boolean_t	started;	/* the device's view */
	udi_boolean_t	stalled;	/* reported as standing still */
	udi_boolean_t	releasing;	/* what comes back now was not done */
	udi_boolean_t	last_seen;	/* the newest buffer has DF_LAST */
	udi_boolean_t	discont;	/* tell with the next data ack */
	udi_boolean_t	copying;	/* the oldest slot, to the client */
	udi_ubit8_t	vfmt, vrate, silence, channels;
	udi_ubit8_t	periods;
	udi_ubit32_t	period_frames, period_bytes, frame_bytes;
	udi_ubit32_t	pos_hi, pos_lo, xruns;
	udi_ubit32_t	ticks, stall;	/* since the last period; the limit */

	vio_page_t	pg[SN_PERIODS + 1];
	sn_slot_t	slot[SN_PERIODS];
	udi_ubit8_t	head, n;	/* slots in use, oldest first */
	udi_x_audio_data_cb_t *q[SN_MAX_REQ];	/* waiting for a slot */
	udi_ubit8_t	q_head, q_n;

	udi_x_audio_stream_cb_t *drain;	/* a DRAIN that waits */
	udi_boolean_t	drained;	/* and is back in the job queue */
} sn_stream_t;

typedef struct {
	udi_ubit32_t	nid, cfg, caps;
	udi_ubit8_t	dir;
	udi_boolean_t	present;
} sn_jack_t;

typedef struct {
	udi_ubit8_t	event, flags;
	udi_ubit16_t	id;
	udi_sbit32_t	value[2];
} sn_event_t;

#define C_NONE		0
#define C_BINDING	1
#define C_BOUND		2
#define C_UNBINDING	3

typedef struct sn_rdata sn_rdata_t;
typedef void sn_done_t(sn_rdata_t *rd, udi_status_t st);

struct sn_rdata {
	vio_dev_t	v;		/* first: the library's */

	udi_ubit8_t	cfg[VSND_CFG_LEN];
	udi_ubit32_t	n_stream, n_jack_cfg, n_chmap;	/* to be asked for */
	udi_ubit32_t	n_alloc;	/* of st[] */
	vio_page_t	ctl;
	udi_boolean_t	have_ctl;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_ubit8_t	evbuf[SN_DEV_EVENTS];	/* cookies: their index */

	/* the control request in progress */
	udi_boolean_t	ctl_busy;
	udi_ubit32_t	ctl_ticks;
	sn_done_t	*ctl_done;
	udi_boolean_t	tick_on;

	/* the device is out of service, and why */
	udi_boolean_t	failed;
	udi_status_t	fail_st;

	/* the function */
	udi_boolean_t	have_pcm, have_chmap;
	sn_stream_t	*st[SN_STREAMS];	/* n_stream of them */
	udi_ubit8_t	n_ep;
	sn_jack_t	jack[SN_JACKS];
	udi_ubit8_t	n_jack;
	udi_ubit32_t	plugged, unplugged;	/* by events since JACK_INFO */
	udi_ubit32_t	builtin[2];	/* endpoints without a jack, by dir */
	udi_ubit8_t	n_term;

	/* the client */
	udi_ubit8_t	client;		/* C_* */
	udi_channel_t	chan;
	udi_x_audio_bind_cb_t *bind_cb;	/* to be answered */
	udi_ubit8_t	step;		/* of the bind or the job */
	udi_boolean_t	job_busy;
	udi_x_audio_stream_cb_t *job;	/* NULL: closing for the unbind */
	udi_ubit8_t	job_st;		/* that stream */
	udi_boolean_t	job_wait;	/* until its stream's copy is over */
	udi_x_audio_stream_cb_t *jq[SN_JOBS];
	udi_ubit8_t	jq_head, jq_n;
	udi_x_audio_event_cb_t *ev_free[SN_EVENTS];
	udi_ubit8_t	n_ev, n_ev_free;
	sn_event_t	evq[SN_EVQ];
	udi_ubit8_t	evq_head, evq_n;
	udi_boolean_t	ev_lost;

	udi_mgmt_cb_t	*devmgmt_wait;	/* UNBIND waits for the client */
	udi_enumerate_cb_t *enum_new;	/* NEW: parked (nothing comes) */

	udi_ubit32_t	n_ctl, n_ctl_err, n_period, n_bad;
};

#define RD(v)		((sn_rdata_t *)(v))
#define REQ(rd)		((udi_ubit8_t *)(rd)->ctl.va + SN_REQ_OFF)
#define RSP(rd)		((udi_ubit8_t *)(rd)->ctl.va + SN_RSP_OFF)
#define IO_VQ(rd, s)	(&(rd)->v.vq[(s)->dir == UDI_X_AUDIO_DIR_PLAYBACK ? \
				     VSND_VQ_TX : VSND_VQ_RX])
#define META(s, i)	((udi_ubit8_t *)(s)->pg[SN_PERIODS].va + \
			 SN_META_SIZE * (i))

static void tick_arm(sn_rdata_t *rd);
static void service(sn_rdata_t *rd);
static void stream_advance(sn_rdata_t *rd, sn_stream_t *s);
static void stream_stop_with(sn_rdata_t *rd, sn_stream_t *s, udi_status_t st);
static void jobs_run(sn_rdata_t *rd);
static void job_step(sn_rdata_t *rd, udi_status_t st);
static void unbind_try(sn_rdata_t *rd);
static void device_failed(sn_rdata_t *rd);

/* the sample formats and rates that both sides know */
static const struct {
	udi_ubit8_t	audio, vsnd, bytes;
} sn_formats[] = {
	{ UDI_X_AUDIO_FMT_U8, VSND_FMT_U8, 1 },
	{ UDI_X_AUDIO_FMT_S16, VSND_FMT_S16, 2 },
	{ UDI_X_AUDIO_FMT_S20_3, VSND_FMT_S20_3, 3 },
	{ UDI_X_AUDIO_FMT_S24_3, VSND_FMT_S24_3, 3 },
	{ UDI_X_AUDIO_FMT_S24_LSB, VSND_FMT_S24, 4 },
	{ UDI_X_AUDIO_FMT_S32, VSND_FMT_S32, 4 },
	{ UDI_X_AUDIO_FMT_F32, VSND_FMT_FLOAT, 4 }
};
#define N_FORMATS	(sizeof sn_formats / sizeof sn_formats[0])

/* by the device's rate number; 5512 and 64000 Hz have no udi_x_audio bit */
static const struct {
	udi_ubit32_t	audio, hz;
} sn_rates[] = {
	{ 0, 5512 },
	{ UDI_X_AUDIO_RATE_8000, 8000 },
	{ UDI_X_AUDIO_RATE_11025, 11025 },
	{ UDI_X_AUDIO_RATE_16000, 16000 },
	{ UDI_X_AUDIO_RATE_22050, 22050 },
	{ UDI_X_AUDIO_RATE_32000, 32000 },
	{ UDI_X_AUDIO_RATE_44100, 44100 },
	{ UDI_X_AUDIO_RATE_48000, 48000 },
	{ 0, 64000 },
	{ UDI_X_AUDIO_RATE_88200, 88200 },
	{ UDI_X_AUDIO_RATE_96000, 96000 },
	{ UDI_X_AUDIO_RATE_176400, 176400 },
	{ UDI_X_AUDIO_RATE_192000, 192000 },
	{ UDI_X_AUDIO_RATE_384000, 384000 }
};
#define N_RATES		(sizeof sn_rates / sizeof sn_rates[0])

/* ---- events to the client ------------------------------------------------- */

static void
ev_flush(sn_rdata_t *rd)
{
	udi_x_audio_event_cb_t *cb;
	sn_event_t *e;

	while (rd->client == C_BOUND && rd->evq_n > 0 && rd->n_ev_free > 0) {
		e = &rd->evq[rd->evq_head];
		rd->evq_head = (udi_ubit8_t)((rd->evq_head + 1) % SN_EVQ);
		rd->evq_n--;
		cb = rd->ev_free[--rd->n_ev_free];
		cb->event = e->event;
		cb->flags = e->flags;
		if (rd->ev_lost)
			cb->flags |= UDI_X_AUDIO_EVF_OVERFLOW;
		rd->ev_lost = FALSE;
		cb->id = e->id;
		cb->value[0] = e->value[0];
		cb->value[1] = e->value[1];
		cb->time.sec = cb->time.nsec = 0;
		udi_x_audio_event_ind(cb);
	}
}

/* while an event waits, another of its kind is merged into it */
static void
ev_post(sn_rdata_t *rd, udi_ubit8_t event, udi_ubit16_t id, udi_sbit32_t v0,
	udi_sbit32_t v1)
{
	sn_event_t *e;
	udi_ubit8_t i;

	if (rd->client != C_BOUND)
		return;
	for (i = 0; i < rd->evq_n; i++) {
		e = &rd->evq[(rd->evq_head + i) % SN_EVQ];
		if (e->event != event || e->id != id)
			continue;
		e->flags |= UDI_X_AUDIO_EVF_COALESCED;
		if (event == UDI_X_AUDIO_EV_XRUN)	/* a sum, up to 2^31 - 1 */
			v0 = v0 > 0x7FFFFFFF - e->value[0] ? 0x7FFFFFFF :
			     v0 + e->value[0];
		e->value[0] = v0;
		e->value[1] = v1;
		return;
	}
	if (rd->evq_n == SN_EVQ) {
		rd->ev_lost = TRUE;
		return;
	}
	e = &rd->evq[(rd->evq_head + rd->evq_n++) % SN_EVQ];
	e->event = event;
	e->flags = 0;
	e->id = id;
	e->value[0] = v0;
	e->value[1] = v1;
	ev_flush(rd);
}

/* ---- control requests ------------------------------------------------------- */

static void
ctl_finish(sn_rdata_t *rd, udi_status_t st)
{
	rd->ctl_busy = FALSE;
	if (st != UDI_OK)
		rd->n_ctl_err++;
	rd->ctl_done(rd, st);
}

/* Send the request in REQ(rd), whose code is set here.  The answer has a
 * status and rsp_len more bytes, which are cleared first: QEMU 8.2 writes
 * them without counting them in the length it returns. */
static void
ctl_send(sn_rdata_t *rd, udi_ubit32_t code, udi_ubit32_t len,
	 udi_ubit32_t rsp_len, sn_done_t *done)
{
	vio_vq_t *q = &rd->v.vq[VSND_VQ_CONTROL];
	vio_seg_t seg[2];

	udi_assert(!rd->ctl_busy);
	rd->ctl_done = done;
	if (rd->failed) {
		done(rd, rd->fail_st);
		return;
	}
	vio_put32(REQ(rd), code);
	udi_memset(RSP(rd), 0, VSND_HDR_LEN + rsp_len);
	seg[0].bus = rd->ctl.bus + SN_REQ_OFF;
	seg[0].len = len;
	seg[0].dev_writes = 0;
	seg[1].bus = rd->ctl.bus + SN_RSP_OFF;
	seg[1].len = VSND_HDR_LEN + rsp_len;
	seg[1].dev_writes = 1;
	rd->ctl_busy = TRUE;
	rd->ctl_ticks = 0;
	rd->n_ctl++;
	if (!vio_vq_add(q, seg, 2, &rd->ctl))
		udi_assert(0);		/* one request at a time: room */
	udi_dma_mem_barrier(rd->ctl.dmah);
	vio_vq_publish(&rd->v, q);
	tick_arm(rd);
}

static void
ctl_answered(sn_rdata_t *rd, udi_ubit32_t used)
{
	udi_ubit32_t code, req = vio_le32(REQ(rd));
	udi_status_t st;

	udi_dma_mem_barrier(rd->ctl.dmah);
	code = used < VSND_HDR_LEN ? 0 : vio_le32(RSP(rd));
	switch (code) {
	case VSND_S_OK:
		st = UDI_OK;
		break;
	case VSND_S_NOT_SUPP:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	default:			/* BAD_MSG, IO_ERR or nonsense */
		st = UDI_STAT_HW_PROBLEM;
		break;
	}
	if (st != UDI_OK)
		udi_debug_printf("viosnd: request 0x%04x: status 0x%x\n",
				 (unsigned)req, (unsigned)code);
	ctl_finish(rd, st);
}

static void
pcm_send(sn_rdata_t *rd, sn_stream_t *s, udi_ubit32_t code, sn_done_t *done)
{
	vio_put32(REQ(rd) + VSND_P_STREAM, s->vid);
	ctl_send(rd, code, VSND_P_LEN, 0, done);
}

/* ---- data ------------------------------------------------------------------- */

static void
pos_add(sn_stream_t *s, udi_ubit32_t frames)
{
	udi_ubit32_t lo = s->pos_lo + frames;

	if (lo < s->pos_lo)
		s->pos_hi++;
	s->pos_lo = lo;
}

/* s NULL: a request that never belonged to a stream */
static void
data_ack(sn_stream_t *s, udi_x_audio_data_cb_t *cb, udi_status_t st,
	 udi_ubit32_t frames)
{
	cb->flags = 0;
	cb->frames = frames;
	cb->pos_hi = cb->pos_lo = 0;
	cb->pos_time.sec = cb->pos_time.nsec = 0;
	if (s != NULL) {
		if (st == UDI_OK && s->discont) {
			cb->flags = UDI_X_AUDIO_DF_DISCONT;
			s->discont = FALSE;
		}
		cb->pos_hi = s->pos_hi;
		cb->pos_lo = s->pos_lo;
	}
	udi_x_audio_data_ack(cb, st);
}

static udi_x_audio_data_cb_t *
q_take(sn_stream_t *s)
{
	udi_x_audio_data_cb_t *cb = s->q[s->q_head];

	s->q_head = (udi_ubit8_t)((s->q_head + 1) % SN_MAX_REQ);
	s->q_n--;
	return cb;
}

/* give the slot after the last one to the device; cb NULL: silence, or
 * for capture an empty page */
static void
slot_submit(sn_rdata_t *rd, sn_stream_t *s, udi_x_audio_data_cb_t *cb)
{
	udi_ubit8_t i = (udi_ubit8_t)((s->head + s->n) % s->periods);
	udi_ubit8_t *va = s->pg[i].va, *meta = META(s, i);
	udi_ubit32_t meta_bus = s->pg[SN_PERIODS].bus + SN_META_SIZE * i;
	udi_boolean_t in = s->dir == UDI_X_AUDIO_DIR_CAPTURE;
	udi_size_t n = 0;
	vio_seg_t seg[SN_SEGS];

	if (!in) {
		if (cb != NULL && cb->buf != NULL)
			n = cb->buf->buf_size;
		if (n > 0)
			udi_buf_read(cb->buf, 0, n, va);
		if (n < s->period_bytes)
			udi_memset(va + n, s->silence, s->period_bytes - n);
		if (cb != NULL)
			cb->frames = (udi_ubit32_t)(n / s->frame_bytes);
	}
	vio_put32(meta, s->vid);
	udi_memset(meta + SN_META_STATUS, 0, VSND_STATUS_LEN);
	seg[0].bus = meta_bus;
	seg[0].len = VSND_XFER_LEN;
	seg[0].dev_writes = 0;
	seg[1].bus = s->pg[i].bus;
	seg[1].len = s->period_bytes;
	seg[1].dev_writes = (udi_ubit8_t)in;
	seg[2].bus = meta_bus + SN_META_STATUS;
	seg[2].len = VSND_STATUS_LEN;
	seg[2].dev_writes = 1;
	s->slot[i].cb = cb;
	s->slot[i].stream = (udi_ubit8_t)s->id;
	s->slot[i].state = SL_DEVICE;
	s->slot[i].used = 0;
	s->n++;
	if (!vio_vq_add(IO_VQ(rd, s), seg, SN_SEGS, &s->slot[i]))
		udi_assert(0);		/* OPEN reserved the descriptors */
	udi_dma_mem_barrier(s->pg[i].dmah);
	udi_dma_mem_barrier(s->pg[SN_PERIODS].dmah);
}

/* give the device what it should have by now */
static void
stream_fill(sn_rdata_t *rd, sn_stream_t *s)
{
	udi_ubit8_t was = s->n;

	if (rd->failed)
		return;
	while (s->n < s->periods) {
		if (s->dir == UDI_X_AUDIO_DIR_CAPTURE)
			slot_submit(rd, s, NULL);
		else if (s->q_n > 0)
			slot_submit(rd, s, q_take(s));
		else
			break;
	}
	if (s->state == S_RUNNING && s->n == 0 && s->drain == NULL &&
	    !s->last_seen && !s->stalled) {
		/* an underrun: the clock runs on with a silent period */
		s->xruns++;
		s->discont = TRUE;
		slot_submit(rd, s, NULL);
		ev_post(rd, UDI_X_AUDIO_EV_XRUN, s->id,
			(udi_sbit32_t)s->period_frames, 0);
	}
	if (s->n != was)
		vio_vq_publish(&rd->v, IO_VQ(rd, s));
}

static void
slot_retire(sn_stream_t *s)
{
	s->slot[s->head].state = SL_FREE;
	s->slot[s->head].cb = NULL;
	s->head = (udi_ubit8_t)((s->head + 1) % s->periods);
	s->n--;
}

/* did the device do what the oldest slot asked for? */
static udi_boolean_t
slot_ok(sn_rdata_t *rd, sn_stream_t *s)
{
	sn_slot_t *sl = &s->slot[s->head];
	udi_ubit32_t want = VSND_STATUS_LEN, code;

	if (s->dir == UDI_X_AUDIO_DIR_CAPTURE)
		want += s->period_bytes;
	udi_dma_mem_barrier(s->pg[SN_PERIODS].dmah);
	code = vio_le32(META(s, s->head) + SN_META_STATUS);
	if (code == VSND_S_OK && sl->used >= want)
		return TRUE;
	rd->n_bad++;
	udi_debug_printf("viosnd: stream %d: period failed: status 0x%x, %u "
			 "bytes\n", (int)s->id, (unsigned)code,
			 (unsigned)sl->used);
	return FALSE;
}

static void
play_advance(sn_rdata_t *rd, sn_stream_t *s)
{
	udi_x_audio_data_cb_t *cb;
	udi_boolean_t ok;

	while (s->n > 0 && s->slot[s->head].state == SL_DONE) {
		cb = s->slot[s->head].cb;
		ok = slot_ok(rd, s);
		slot_retire(s);
		if (ok)
			pos_add(s, s->period_frames);
		else
			s->discont = TRUE;
		if (cb != NULL)
			data_ack(s, cb, ok ? UDI_OK : UDI_STAT_HW_PROBLEM,
				 ok ? cb->frames : 0);
		else if (!ok && s->state == S_RUNNING)
			/* do not send silence round in circles */
			stream_stop_with(rd, s, UDI_STAT_HW_PROBLEM);
	}
}

static void
cap_copied(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_x_audio_data_cb_t *cb = UDI_MCB(gcb, udi_x_audio_data_cb_t);
	sn_rdata_t *rd = ((sn_chan_t *)gcb->context)->rdata;
	sn_stream_t *s = rd->st[cb->stream];

	cb->buf = new_buf;
	s->copying = FALSE;
	pos_add(s, s->period_frames);
	data_ack(s, cb, UDI_OK, s->period_frames);
	slot_retire(s);
	if (rd->job_wait && s == rd->st[rd->job_st]) {
		rd->job_wait = FALSE;
		job_step(rd, UDI_OK);
		return;
	}
	if (s->state != S_LOST)
		stream_advance(rd, s);
	else if (rd->client == C_UNBINDING)
		jobs_run(rd);
}

/* at most one copy at a time; it may finish before udi_buf_write returns */
static void
cap_advance(sn_rdata_t *rd, sn_stream_t *s)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit8_t i, done = 0;

	while (!s->copying && s->n > 0 && s->q_n > 0 &&
	       s->slot[s->head].state == SL_DONE) {
		if (!slot_ok(rd, s)) {
			s->discont = TRUE;
			cb = q_take(s);
			slot_retire(s);
			data_ack(s, cb, UDI_STAT_HW_PROBLEM, 0);
			continue;
		}
		cb = q_take(s);
		s->copying = TRUE;
		udi_dma_mem_barrier(s->pg[s->head].dmah);
		udi_buf_write(cap_copied, UDI_GCB(cb), s->pg[s->head].va,
			      s->period_bytes, cb->buf, 0,
			      cb->buf != NULL ? cb->buf->buf_size : 0,
			      rd->buf_path);
		return;			/* cap_copied goes on */
	}
	if (s->copying)
		return;
	/* nobody reads: drop the oldest before the device runs dry */
	for (i = 0; i < s->n; i++)
		if (s->slot[(s->head + i) % s->periods].state == SL_DONE)
			done++;
	while (s->state == S_RUNNING && done >= s->periods - 1 &&
	       s->slot[s->head].state == SL_DONE) {
		slot_retire(s);
		done--;
		pos_add(s, s->period_frames);
		s->xruns++;
		s->discont = TRUE;
		ev_post(rd, UDI_X_AUDIO_EV_XRUN, s->id,
			(udi_sbit32_t)s->period_frames, 0);
	}
}

static void
drain_check(sn_rdata_t *rd, sn_stream_t *s)
{
	if (s->drain == NULL || s->drained || s->q_n > 0 || s->n > 0)
		return;
	/* all played: the DRAIN, still one of the client's SN_MAX_REQ
	 * requests, becomes a job again to stop the device */
	s->drained = TRUE;
	rd->jq[(rd->jq_head + rd->jq_n++) % SN_JOBS] = s->drain;
	jobs_run(rd);
}

/* deal with what the device returned and give it more */
static void
stream_advance(sn_rdata_t *rd, sn_stream_t *s)
{
	if ((s->state != S_OPEN && s->state != S_RUNNING) || s->releasing)
		return;
	if (s->dir == UDI_X_AUDIO_DIR_PLAYBACK)
		play_advance(rd, s);
	else
		cap_advance(rd, s);
	if (s->state == S_RUNNING)
		stream_fill(rd, s);
	drain_check(rd, s);
}

/* ---- stream operations --------------------------------------------------- */

/* s NULL: the request has no stream */
static void
stream_ack(sn_stream_t *s, udi_x_audio_stream_cb_t *cb, udi_status_t st)
{
	cb->pos_hi = s != NULL ? s->pos_hi : 0;
	cb->pos_lo = s != NULL ? s->pos_lo : 0;
	cb->xruns = s != NULL ? s->xruns : 0;
	cb->pos_time.sec = cb->pos_time.nsec = 0;
	cb->start_time.sec = cb->start_time.nsec = 0;
	cb->ring_region = UDI_X_REGION_NONE;
	cb->ring_bytes = cb->pos_region_off = 0;
	udi_x_audio_stream_ack(cb, st);
}

/* a DRAIN that waits ends with st */
static void
drain_cancel(sn_rdata_t *rd, sn_stream_t *s, udi_status_t st)
{
	udi_x_audio_stream_cb_t *cb = s->drain, *j;
	udi_ubit8_t i, n;

	if (cb == NULL)
		return;
	if (s->drained) {			/* out of the job queue */
		n = rd->jq_n;
		rd->jq_n = 0;
		for (i = 0; i < n; i++) {
			j = rd->jq[(rd->jq_head + i) % SN_JOBS];
			if (j != cb)
				rd->jq[(rd->jq_head + rd->jq_n++) %
				       SN_JOBS] = j;
		}
	}
	s->drain = NULL;
	s->drained = FALSE;
	stream_ack(s, cb, st);
}

/* the stream stopped by itself; START, FLUSH or CLOSE goes on from here */
static void
stream_stop_with(sn_rdata_t *rd, sn_stream_t *s, udi_status_t st)
{
	s->stalled = TRUE;
	s->state = S_OPEN;
	ev_post(rd, UDI_X_AUDIO_EV_STREAM_ERROR, s->id,
		(udi_sbit32_t)st, UDI_X_AUDIO_SE_HW);
	drain_cancel(rd, s, st);
}

static void
stream_free(sn_stream_t *s)
{
	vio_pages_free(s->pg, SN_PERIODS + 1);
	s->state = S_FREE;
}

/* return every request the client has with the stream; the slots that the
 * device still holds stay as they are */
static void
stream_abort(sn_stream_t *s, udi_status_t st)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit8_t i, k;

	for (i = 0; i < s->n; i++) {
		k = (udi_ubit8_t)((s->head + i) % s->periods);
		cb = s->slot[k].cb;
		s->slot[k].cb = NULL;
		if (cb != NULL)
			data_ack(s, cb, st, 0);
	}
	while (s->q_n > 0)
		data_ack(s, q_take(s), st, 0);
	s->last_seen = FALSE;
}

/* after a RELEASE: TRUE if the device kept no slot */
static udi_boolean_t
slots_back(sn_stream_t *s)
{
	udi_ubit8_t i;

	for (i = 0; i < SN_PERIODS; i++)
		if (s->slot[i].state == SL_DEVICE)
			return FALSE;
	for (i = 0; i < SN_PERIODS; i++)
		s->slot[i].state = SL_FREE;
	s->head = s->n = 0;
	return TRUE;
}

/* job steps.  STOP, RELEASE and what follows are the same for FLUSH, CLOSE
 * and the client's unbind */
#define J_FIRST		0
#define J_PAGES		1
#define J_PARAMS	2
#define J_PREPARE	3
#define J_RESTART	4
#define J_START		5
#define J_STOP		6
#define J_PRESTOP	7
#define J_RELEASE	8
#define J_COPY		9
#define J_AGAIN		10

static void
job_end(sn_rdata_t *rd, sn_stream_t *s, udi_status_t st)
{
	udi_x_audio_stream_cb_t *cb = rd->job;

	rd->job = NULL;
	rd->job_busy = FALSE;
	stream_ack(s, cb, st);
	jobs_run(rd);
}

static void
job_pages(vio_dev_t *v, udi_status_t st)
{
	job_step(RD(v), st);
}

static void
job_close(sn_rdata_t *rd, sn_stream_t *s, udi_status_t st)
{
	udi_ubit8_t op = rd->job != NULL ? rd->job->op : UDI_X_AUDIO_ST_CLOSE;
	udi_status_t why = rd->job != NULL ? UDI_STAT_ABORTED :
			   UDI_STAT_TERMINATED;

	switch (rd->step) {
	case J_FIRST:
		if (s->state == S_RUNNING)
			s->state = S_OPEN;
		rd->step = J_PRESTOP;
		if (s->started) {
			pcm_send(rd, s, VSND_R_PCM_STOP, job_step);
			return;
		}
		/* FALLTHROUGH */
	case J_PRESTOP:
		/* whatever a failed STOP means, RELEASE is what counts */
		s->started = FALSE;
		s->releasing = TRUE;
		rd->step = J_RELEASE;
		pcm_send(rd, s, VSND_R_PCM_RELEASE, job_step);
		return;
	case J_RELEASE:
		/* the device returns the buffers before it answers */
		rd->step = J_COPY;
		if (s->copying) {
			rd->job_wait = TRUE;
			return;
		}
		/* FALLTHROUGH */
	case J_COPY:
		drain_cancel(rd, s, why);
		stream_abort(s, why);
		s->releasing = FALSE;
		if (!slots_back(s)) {
			if (s->state != S_LOST)
				udi_debug_printf("viosnd: stream %d: the device "
						 "keeps %d periods\n",
						 (int)s->id, (int)s->n);
			s->state = S_LOST;
			st = rd->failed ? rd->fail_st : UDI_STAT_HW_PROBLEM;
		} else if (op == UDI_X_AUDIO_ST_FLUSH) {
			s->state = S_OPEN;
			s->pos_hi = s->pos_lo = 0;
			s->discont = s->stalled = FALSE;
			rd->step = J_AGAIN;
			pcm_send(rd, s, VSND_R_PCM_PREPARE, job_step);
			return;
		} else {
			stream_free(s);
			st = UDI_OK;
		}
		break;
	default:				/* J_AGAIN */
		break;
	}
	if (rd->job != NULL) {
		job_end(rd, op == UDI_X_AUDIO_ST_CLOSE && st == UDI_OK ? NULL :
			s, st);
		return;
	}
	rd->job_busy = FALSE;			/* the next stream, or done */
	jobs_run(rd);
}

static void
job_open(sn_rdata_t *rd, sn_stream_t *s, udi_status_t st)
{
	udi_ubit8_t *r = REQ(rd);

	if (st != UDI_OK) {			/* the device has no page yet */
		stream_free(s);
		job_end(rd, NULL, st);
		return;
	}
	switch (rd->step) {
	case J_FIRST:
		rd->step = J_PAGES;
		vio_pages_alloc(&rd->v, s->pg, SN_PERIODS + 1, job_pages);
		return;
	case J_PAGES:
		rd->step = J_PARAMS;
		udi_memset(r, 0, VSND_SP_LEN);
		vio_put32(r + VSND_P_STREAM, s->vid);
		vio_put32(r + VSND_SP_BUFFER, s->periods * s->period_bytes);
		vio_put32(r + VSND_SP_PERIOD, s->period_bytes);
		vio_put32(r + VSND_SP_FEATURES,
			  s->features & SN_BIT(VSND_PCM_F_EVT_XRUNS));
		r[VSND_SP_CHANNELS] = s->channels;
		r[VSND_SP_FORMAT] = s->vfmt;
		r[VSND_SP_RATE] = s->vrate;
		ctl_send(rd, VSND_R_PCM_SET_PARAMS, VSND_SP_LEN, 0, job_step);
		return;
	case J_PARAMS:
		rd->step = J_PREPARE;
		pcm_send(rd, s, VSND_R_PCM_PREPARE, job_step);
		return;
	default:				/* J_PREPARE */
		s->state = S_OPEN;
		job_end(rd, s, UDI_OK);
		return;
	}
}

/* the current job goes on; st: how the step before ended */
static void
job_step(sn_rdata_t *rd, udi_status_t st)
{
	udi_x_audio_stream_cb_t *cb = rd->job;
	sn_stream_t *s = rd->st[rd->job_st];

	if (cb == NULL) {
		job_close(rd, s, st);
		return;
	}
	switch (cb->op) {
	case UDI_X_AUDIO_ST_OPEN:
		job_open(rd, s, st);
		return;
	case UDI_X_AUDIO_ST_START:
		switch (rd->step) {
		case J_FIRST:
			if (s->state != S_OPEN) {
				job_end(rd, s, UDI_STAT_INVALID_STATE);
				return;
			}
			rd->step = J_RESTART;
			if (s->started) {	/* it stopped by itself */
				pcm_send(rd, s, VSND_R_PCM_STOP, job_step);
				return;
			}
			/* FALLTHROUGH */
		case J_RESTART:
			s->started = FALSE;
			s->stalled = FALSE;
			stream_fill(rd, s);
			rd->step = J_START;
			pcm_send(rd, s, VSND_R_PCM_START, job_step);
			return;
		default:
			if (st == UDI_OK) {
				s->started = TRUE;
				s->ticks = 0;
				s->state = S_RUNNING;
			}
			job_end(rd, s, st);
			stream_advance(rd, s);
			return;
		}
	case UDI_X_AUDIO_ST_STOP:
	case UDI_X_AUDIO_ST_DRAIN:
		if (rd->step == J_FIRST) {
			if (s->state != S_RUNNING) {
				/* nothing plays: drained, unless buffers wait
				 * for a START */
				if (cb->op == UDI_X_AUDIO_ST_DRAIN &&
				    s->state == S_OPEN && s->q_n == 0 &&
				    s->n == 0)
					job_end(rd, s, UDI_OK);
				else
					job_end(rd, s, UDI_STAT_INVALID_STATE);
				return;
			}
			if (cb->op == UDI_X_AUDIO_ST_STOP)
				drain_cancel(rd, s, UDI_STAT_ABORTED);
			else if (s->dir == UDI_X_AUDIO_DIR_PLAYBACK &&
				 s->drain != cb) {
				if (s->drain != NULL) {
					job_end(rd, s, UDI_STAT_INVALID_STATE);
					return;
				}
				s->drain = cb;
				s->drained = FALSE;
				rd->job = NULL;
				rd->job_busy = FALSE;
				drain_check(rd, s);
				jobs_run(rd);
				return;
			}
			s->drain = NULL;	/* it is this job */
			s->drained = FALSE;
			rd->step = J_STOP;
			pcm_send(rd, s, VSND_R_PCM_STOP, job_step);
			return;
		}
		if (st == UDI_OK) {
			s->started = FALSE;
			s->state = S_OPEN;
			if (cb->op == UDI_X_AUDIO_ST_DRAIN)
				s->last_seen = FALSE;
		}
		job_end(rd, s, st);
		return;
	default:				/* FLUSH, CLOSE */
		job_close(rd, s, st);
		return;
	}
}

/* start the next job, if none runs */
static void
jobs_run(sn_rdata_t *rd)
{
	udi_ubit8_t i;

	if (rd->job_busy)
		return;
	if (rd->client == C_UNBINDING) {
		for (i = 0; i < rd->n_ep; i++)
			if (rd->st[i]->state != S_FREE &&
			    rd->st[i]->state != S_LOST)
				break;
		if (i == rd->n_ep) {
			unbind_try(rd);
			return;
		}
		rd->job = NULL;
		rd->job_st = i;
	} else {
		if (rd->jq_n == 0)
			return;
		rd->job = rd->jq[rd->jq_head];
		rd->jq_head = (udi_ubit8_t)((rd->jq_head + 1) % SN_JOBS);
		rd->jq_n--;
		rd->job_st = (udi_ubit8_t)rd->job->stream;
		if (rd->st[rd->job_st]->state == S_FREE) {
			/* a CLOSE before it in the queue */
			rd->job_busy = TRUE;
			job_end(rd, NULL, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
	}
	rd->job_busy = TRUE;
	rd->step = J_FIRST;
	job_step(rd, UDI_OK);
}

/* ---- interrupts, time and failure ---------------------------------------- */

static void
device_event(sn_rdata_t *rd, udi_ubit32_t code, udi_ubit32_t data)
{
	udi_ubit8_t i;

	switch (code) {
	case VSND_EVT_JACK_CONNECTED:
	case VSND_EVT_JACK_DISCONNECTED:
		if (data < SN_JACKS) {	/* newer than an answer on its way */
			rd->plugged &= ~SN_BIT(data);
			rd->unplugged &= ~SN_BIT(data);
			if (code == VSND_EVT_JACK_CONNECTED)
				rd->plugged |= SN_BIT(data);
			else
				rd->unplugged |= SN_BIT(data);
		}
		if (data >= rd->n_jack)
			return;
		rd->jack[data].present = code == VSND_EVT_JACK_CONNECTED;
		ev_post(rd, UDI_X_AUDIO_EV_JACK, (udi_ubit16_t)data,
			rd->jack[data].present, 0);
		return;
	case VSND_EVT_PCM_XRUN:
		for (i = 0; i < rd->n_ep; i++)
			if (rd->st[i]->vid == data &&
			    rd->st[i]->state == S_RUNNING) {
				/* how much was lost, the device does not say */
				rd->st[i]->xruns++;
				rd->st[i]->discont = TRUE;
				ev_post(rd, UDI_X_AUDIO_EV_XRUN, i, 0, 0);
			}
		return;
	default:
		return;
	}
}

static void
event_submit(sn_rdata_t *rd, udi_ubit8_t i)
{
	vio_seg_t seg;

	seg.bus = rd->ctl.bus + SN_EVT_OFF + VSND_EVENT_LEN * i;
	seg.len = VSND_EVENT_LEN;
	seg.dev_writes = 1;
	(void)vio_vq_add(&rd->v.vq[VSND_VQ_EVENT], &seg, 1, &rd->evbuf[i]);
}

/* Look at all four queues.  The device returns a stream's buffers before it
 * answers a RELEASE, so the control queue is read before the I/O queues but
 * its answer dealt with last: the buffers are then known. */
static void
service(sn_rdata_t *rd)
{
	vio_dev_t *v = &rd->v;
	udi_ubit32_t used, ctl_used = 0, events = 0;
	udi_ubit8_t *ev, i, q;
	sn_slot_t *sl;
	void *ctl = NULL, *c;

	if (rd->failed || !v->running)
		return;
	if (rd->ctl_busy)
		ctl = vio_vq_used(v, &v->vq[VSND_VQ_CONTROL], &ctl_used);
	for (q = VSND_VQ_TX; q <= VSND_VQ_RX; q++)
		while ((c = vio_vq_used(v, &v->vq[q], &used)) != NULL) {
			sl = c;
			sl->state = SL_DONE;
			sl->used = used;
			rd->st[sl->stream]->ticks = 0;
			rd->n_period++;
		}
	while ((ev = vio_vq_used(v, &v->vq[VSND_VQ_EVENT], &used)) != NULL) {
		i = (udi_ubit8_t)(ev - rd->evbuf);
		ev = (udi_ubit8_t *)rd->ctl.va + SN_EVT_OFF +
		     VSND_EVENT_LEN * i;
		udi_dma_mem_barrier(rd->ctl.dmah);
		if (used >= VSND_EVENT_LEN)
			device_event(rd, vio_le32(ev), vio_le32(ev + 4));
		events |= SN_BIT(i);
	}
	if (events != 0) {		/* not in the loop: it would not end */
		for (i = 0; i < SN_DEV_EVENTS; i++)
			if (events & SN_BIT(i))
				event_submit(rd, i);
		vio_vq_publish(v, &v->vq[VSND_VQ_EVENT]);
	}
	if (v->broken || v->gone) {
		device_failed(rd);
		return;
	}
	for (i = 0; i < rd->n_ep; i++) {
		if (rd->st[i]->state == S_LOST &&
		    !(rd->job_busy && rd->job_st == i) &&
		    slots_back(rd->st[i]))
			stream_free(rd->st[i]);	/* late, but back */
		else
			stream_advance(rd, rd->st[i]);
		if (rd->failed)
			return;
	}
	if (ctl != NULL)
		ctl_answered(rd, ctl_used);
}

/* the device cannot be used any more: every request comes back now */
static void
device_failed(sn_rdata_t *rd)
{
	sn_stream_t *s;
	udi_ubit8_t i;

	if (rd->failed)
		return;
	rd->failed = TRUE;
	rd->fail_st = rd->v.gone ? UDI_STAT_NOT_RESPONDING :
		      UDI_STAT_HW_PROBLEM;
	udi_debug_printf("viosnd: out of service\n");
	for (i = 0; i < rd->n_ep; i++) {
		s = rd->st[i];
		if (s->state != S_OPEN && s->state != S_RUNNING)
			continue;
		if (s->state == S_RUNNING)
			ev_post(rd, UDI_X_AUDIO_EV_STREAM_ERROR, i,
				(udi_sbit32_t)rd->fail_st, UDI_X_AUDIO_SE_HW);
		drain_cancel(rd, s, rd->fail_st);
		stream_abort(s, rd->fail_st);
		s->state = S_LOST;
	}
	if (rd->ctl_busy)
		ctl_finish(rd, rd->fail_st);
}

static udi_boolean_t
tick_needed(sn_rdata_t *rd)
{
	udi_ubit8_t i;

	if (rd->failed || !rd->v.running)
		return FALSE;
	for (i = 0; i < rd->n_ep; i++)
		if (rd->st[i]->state == S_RUNNING)
			return TRUE;
	return rd->ctl_busy;
}

/* The tick finds what an interrupt should have told, and what will never
 * come.  It runs only while the device has something to do. */
static void
tick(udi_cb_t *gcb)
{
	sn_rdata_t *rd = gcb->context;
	sn_stream_t *s;
	udi_ubit8_t i;

	rd->tick_on = FALSE;
	service(rd);
	if (rd->ctl_busy && ++rd->ctl_ticks > SN_CTL_TICKS) {
		udi_debug_printf("viosnd: request 0x%04x: no answer\n",
				 (unsigned)vio_le32(REQ(rd)));
		rd->v.broken = TRUE;
		device_failed(rd);
	}
	for (i = 0; i < rd->n_ep; i++) {
		s = rd->st[i];
		if (s->state != S_RUNNING || s->n == 0 ||
		    s->slot[(s->head + s->n - 1) % s->periods].state !=
		    SL_DEVICE || ++s->ticks <= s->stall)
			continue;
		udi_debug_printf("viosnd: stream %d stands still\n", (int)i);
		stream_stop_with(rd, s, UDI_STAT_HW_PROBLEM);
	}
	tick_arm(rd);
}

static void
tick_arm(sn_rdata_t *rd)
{
	udi_time_t t;

	if (rd->tick_on || !tick_needed(rd))
		return;
	rd->tick_on = TRUE;
	t.seconds = 0;
	t.nanoseconds = SN_TICK * 1000000UL;
	udi_timer_start(tick, rd->v.d_gcb, t);
}

static void
sn_queue_intr(vio_dev_t *v)
{
	service(RD(v));
}

static void
sn_config_changed(vio_dev_t *v)
{
	if (v->broken || v->gone)
		device_failed(RD(v));
}

/* ---- what the device has ---------------------------------------------------- */

static void
parse_streams(sn_rdata_t *rd)
{
	const udi_ubit8_t *p = RSP(rd) + VSND_HDR_LEN;
	udi_ubit32_t i, k, fmt, rate;
	sn_stream_t *s;

	rd->n_ep = 0;
	for (i = 0; i < rd->n_stream; i++, p += VSND_PCM_LEN) {
		s = rd->st[rd->n_ep];
		fmt = vio_le32(p + VSND_PCM_FORMATS);	/* no high ones used */
		rate = vio_le32(p + VSND_PCM_RATES);
		s->formats = s->rates = 0;
		for (k = 0; k < N_FORMATS; k++)
			if (fmt & SN_BIT(sn_formats[k].vsnd))
				s->formats |= SN_BIT(sn_formats[k].audio);
		for (k = 0; k < N_RATES; k++)
			if (rate & SN_BIT(k))
				s->rates |= sn_rates[k].audio;
		s->vid = i;
		s->nid = vio_le32(p + VSND_INFO_NID);
		s->features = vio_le32(p + VSND_PCM_FEATURES);
		s->dir = p[VSND_PCM_DIR] == VSND_D_OUTPUT ?
			 UDI_X_AUDIO_DIR_PLAYBACK : UDI_X_AUDIO_DIR_CAPTURE;
		s->ch_min = p[VSND_PCM_CH_MIN];
		s->ch_max = p[VSND_PCM_CH_MAX];
		if (s->formats == 0 || s->rates == 0 ||
		    p[VSND_PCM_DIR] > VSND_D_INPUT || s->ch_min == 0 ||
		    s->ch_min > s->ch_max) {
			udi_debug_printf("viosnd: stream %u is not usable\n",
					 (unsigned)i);
			continue;
		}
		udi_memset(s->chmap, UDI_X_AUDIO_CH_UNKNOWN, sizeof s->chmap);
		if (s->ch_max == 1)
			s->chmap[0] = UDI_X_AUDIO_CH_MONO;
		else if (s->ch_max == 2) {
			s->chmap[0] = UDI_X_AUDIO_CH_FL;
			s->chmap[1] = UDI_X_AUDIO_CH_FR;
		}
		rd->n_ep++;
	}
}

/* a map fits a stream if group, direction and channels are the same */
static void
parse_chmaps(sn_rdata_t *rd)
{
	const udi_ubit8_t *p = RSP(rd) + VSND_HDR_LEN;
	udi_ubit32_t i;
	sn_stream_t *s;
	udi_ubit8_t k, c, pos;

	/* backwards, so that the first map that fits is the one that stays */
	for (i = rd->n_chmap; i-- > 0; )
		for (k = 0; k < rd->n_ep; k++) {
			const udi_ubit8_t *m = p + VSND_CHMAP_LEN * i;

			s = rd->st[k];
			if (vio_le32(m + VSND_INFO_NID) != s->nid ||
			    m[VSND_CHMAP_DIR] != s->dir ||
			    m[VSND_CHMAP_CHANNELS] != s->ch_max ||
			    s->ch_max > VSND_CHMAP_NPOS)
				continue;
			/* both sides number the positions as ALSA does */
			for (c = 0; c < s->ch_max && c < UDI_X_AUDIO_CH_MAX;
			     c++) {
				pos = m[VSND_CHMAP_POS + c];
				s->chmap[c] = pos <= UDI_X_AUDIO_CH_BRC ? pos :
					      UDI_X_AUDIO_CH_UNKNOWN;
			}
		}
}

static void
parse_jacks(sn_rdata_t *rd)
{
	const udi_ubit8_t *p = RSP(rd) + VSND_HDR_LEN;
	udi_ubit32_t i;
	sn_jack_t *j;

	for (i = 0; i < rd->n_jack_cfg; i++, p += VSND_JACK_LEN) {
		j = &rd->jack[i];
		j->nid = vio_le32(p + VSND_INFO_NID);
		j->cfg = vio_le32(p + VSND_JACK_DEFCONF);
		j->caps = vio_le32(p + VSND_JACK_CAPS);
		j->present = (rd->plugged & SN_BIT(i)) ||
			     (p[VSND_JACK_CONNECTED] != 0 &&
			      !(rd->unplugged & SN_BIT(i)));
		/* the default devices CD and Line In to Digital In */
		j->dir = HDCFG_DEVICE(j->cfg) == 3 ||
			 (HDCFG_DEVICE(j->cfg) >= 8 &&
			  HDCFG_DEVICE(j->cfg) <= 13) ?
			 UDI_X_AUDIO_DIR_CAPTURE : UDI_X_AUDIO_DIR_PLAYBACK;
	}
	rd->n_jack = (udi_ubit8_t)rd->n_jack_cfg;
}

/* which terminals each endpoint reaches: the jacks of its group and
 * direction, else a built-in one that stands for all the device does not
 * describe.  Terminal ids: the jacks, then the built-in ones. */
static void
connect_terminals(sn_rdata_t *rd)
{
	sn_stream_t *s;
	udi_ubit8_t i, k, d;

	rd->builtin[0] = rd->builtin[1] = 0;
	for (i = 0; i < rd->n_ep; i++) {
		s = rd->st[i];
		s->terminals = 0;
		for (k = 0; k < rd->n_jack; k++)
			if (rd->jack[k].nid == s->nid &&
			    rd->jack[k].dir == s->dir)
				s->terminals |= SN_BIT(k);
		if (s->terminals == 0)
			rd->builtin[s->dir] |= SN_BIT(i);
	}
	rd->n_term = rd->n_jack;
	for (d = 0; d < 2; d++) {
		if (rd->builtin[d] == 0)
			continue;
		for (i = 0; i < rd->n_ep; i++)
			if (rd->builtin[d] & SN_BIT(i))
				rd->st[i]->terminals = SN_BIT(rd->n_term);
		rd->n_term++;
	}
}

static udi_ubit32_t
term_endpoints(sn_rdata_t *rd, udi_ubit16_t id)
{
	udi_ubit32_t m = 0;
	udi_ubit8_t i;

	for (i = 0; i < rd->n_ep; i++)
		if (rd->st[i]->terminals & SN_BIT(id))
			m |= SN_BIT(i);
	return m;
}

/* ---- the client binds ---------------------------------------------------- */

#define P_STREAMS	0
#define P_JACKS		1
#define P_CHMAPS	2
#define P_EVENTS	3

static void
query(sn_rdata_t *rd, udi_ubit32_t code, udi_ubit32_t count,
      udi_ubit32_t size, sn_done_t *done)
{
	udi_ubit8_t *r = REQ(rd);

	vio_put32(r + VSND_Q_START, 0);
	vio_put32(r + VSND_Q_COUNT, count);
	vio_put32(r + VSND_Q_SIZE, size);
	ctl_send(rd, code, VSND_Q_LEN, count * size, done);
}

static void
bind_answer(sn_rdata_t *rd, udi_status_t st)
{
	udi_x_audio_bind_cb_t *b = rd->bind_cb;

	rd->bind_cb = NULL;
	if (st != UDI_OK) {
		while (rd->n_ev_free > 0)
			udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
		rd->n_ev = 0;
		rd->client = C_NONE;
		udi_x_audio_bind_ack(b, st);
		return;
	}
	b->max_req = SN_MAX_REQ;
	b->n_ind = SN_EVENTS;
	b->instance_flags = 0;
	b->function_id = ((udi_ubit32_t)VIRTIO_PCI_VENDOR << 16) |
			 rd->v.pci_device;
	b->function_rev = 0;
	b->subsystem_id = vio_le32(rd->v.pcicfg + 0x2C);
	b->n_endpoints = rd->n_ep;
	b->n_terminals = rd->n_term;
	b->n_controls = rd->n_jack;
	b->flags = 0;
	b->bus_type = UDI_X_AUDIO_BUS_UNKNOWN;
	b->reserved[0] = b->reserved[1] = b->reserved[2] = 0;
	rd->client = C_BOUND;
	udi_debug_printf("viosnd: %d endpoints, %d jacks\n", (int)rd->n_ep,
			 (int)rd->n_jack);
	udi_x_audio_bind_ack(b, UDI_OK);
}

static void
bind_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sn_rdata_t *rd = ((sn_chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	rd->ev_free[rd->n_ev_free++] = UDI_MCB(new_cb, udi_x_audio_event_cb_t);
	if (++rd->n_ev < SN_EVENTS) {
		udi_cb_alloc(bind_event, gcb, SN_CB_EVENT, rd->chan);
		return;
	}
	bind_answer(rd, rd->failed ? UDI_STAT_CANNOT_BIND : UDI_OK);
}

/* the answer to the question of the last step */
static void
bind_step(sn_rdata_t *rd, udi_status_t st)
{
	if (rd->failed) {
		bind_answer(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	switch (rd->step) {
	case P_STREAMS:
		/* asked for once: QEMU reports as the most channels those of
		 * the last SET_PARAMS */
		if (!rd->have_pcm && rd->n_stream > 0) {
			if (st == UDI_OK)
				parse_streams(rd);
			if (st != UDI_OK || rd->n_ep == 0) {
				bind_answer(rd, UDI_STAT_CANNOT_BIND);
				return;
			}
		}
		rd->have_pcm = TRUE;
		rd->step = P_JACKS;
		rd->n_jack = 0;
		if (rd->n_jack_cfg > 0) {
			rd->plugged = rd->unplugged = 0;
			query(rd, VSND_R_JACK_INFO, rd->n_jack_cfg,
			      VSND_JACK_LEN, bind_step);
			return;
		}
		/* FALLTHROUGH */
	case P_JACKS:
		/* sound works without knowing the jacks or the channel maps */
		if (st == UDI_OK && rd->n_jack_cfg > 0)
			parse_jacks(rd);
		connect_terminals(rd);
		rd->step = P_CHMAPS;
		if (!rd->have_chmap && rd->n_chmap > 0) {
			query(rd, VSND_R_CHMAP_INFO, rd->n_chmap,
			      VSND_CHMAP_LEN, bind_step);
			return;
		}
		/* FALLTHROUGH */
	case P_CHMAPS:
		if (st == UDI_OK && !rd->have_chmap && rd->n_chmap > 0) {
			parse_chmaps(rd);
			rd->have_chmap = TRUE;
		}
		rd->step = P_EVENTS;
		udi_cb_alloc(bind_event, UDI_GCB(rd->bind_cb), SN_CB_EVENT,
			     rd->chan);
		return;
	default:
		udi_assert(0);
	}
}

/* ---- udi_x_audio provider ops --------------------------------------------- */

#define RD_OF(cb)	((sn_rdata_t *)((sn_chan_t *) \
				       UDI_GCB(cb)->context)->rdata)

static void
sn_audio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
sn_bind_req(udi_x_audio_bind_cb_t *cb)
{
	sn_rdata_t *rd = RD_OF(cb);
	udi_ubit16_t version = cb->meta_version;

	cb->meta_version = UDI_X_AUDIO_VERSION;
	if (version != UDI_X_AUDIO_VERSION) {
		udi_x_audio_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->client != C_NONE || !rd->v.running || rd->failed ||
	    rd->ctl_busy || rd->devmgmt_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_x_audio_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->client = C_BINDING;
	rd->chan = UDI_GCB(cb)->channel;
	rd->bind_cb = cb;
	rd->evq_head = rd->evq_n = 0;
	rd->ev_lost = FALSE;
	rd->step = P_STREAMS;
	if (!rd->have_pcm && rd->n_stream > 0)
		query(rd, VSND_R_PCM_INFO, rd->n_stream, VSND_PCM_LEN,
		      bind_step);
	else
		bind_step(rd, UDI_OK);
}

static void
teardown(sn_rdata_t *rd, udi_mgmt_cb_t *cb)
{
	if (rd->tick_on)			/* its cb is the library's */
		udi_timer_cancel(rd->v.d_gcb);
	rd->tick_on = FALSE;
	vio_teardown(&rd->v, cb);
}

/* the streams are closed: wait for the events, then let the client go */
static void
unbind_try(sn_rdata_t *rd)
{
	udi_x_audio_bind_cb_t *cb = rd->bind_cb;
	udi_mgmt_cb_t *m = rd->devmgmt_wait;
	udi_ubit8_t i;

	if (cb == NULL || rd->n_ev_free < rd->n_ev)
		return;
	for (i = 0; i < rd->n_ep; i++)
		if (rd->st[i]->copying)
			return;			/* cap_copied calls again */
	rd->bind_cb = NULL;
	while (rd->n_ev_free > 0)
		udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
	rd->n_ev = 0;
	rd->client = C_NONE;
	udi_x_audio_unbind_ack(cb);
	if (m != NULL) {
		rd->devmgmt_wait = NULL;
		teardown(rd, m);
	}
}

static void
sn_unbind_req(udi_x_audio_bind_cb_t *cb)
{
	sn_rdata_t *rd = RD_OF(cb);
	udi_x_audio_stream_cb_t *j;
	udi_ubit8_t i;

	if (rd->client != C_BOUND) {
		udi_x_audio_unbind_ack(cb);
		return;
	}
	rd->client = C_UNBINDING;
	rd->bind_cb = cb;
	/* a job in progress ends first; the others never start */
	for (i = 0; i < rd->n_ep; i++)
		drain_cancel(rd, rd->st[i], UDI_STAT_TERMINATED);
	while (rd->jq_n > 0) {
		j = rd->jq[rd->jq_head];
		rd->jq_head = (udi_ubit8_t)((rd->jq_head + 1) % SN_JOBS);
		rd->jq_n--;
		if (j->op == UDI_X_AUDIO_ST_OPEN)	/* only reserved */
			rd->st[j->stream]->state = S_FREE;
		stream_ack(NULL, j, UDI_STAT_TERMINATED);
	}
	jobs_run(rd);
}

static void
sn_endpoint_req(udi_x_audio_endpoint_cb_t *cb)
{
	sn_rdata_t *rd = RD_OF(cb);
	udi_ubit32_t k, bytes = 1;
	sn_stream_t *s;

	if (rd->client != C_BOUND || cb->id >= rd->n_ep) {
		udi_x_audio_endpoint_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	s = rd->st[cb->id];
	for (k = 0; k < N_FORMATS; k++)
		if ((s->formats & SN_BIT(sn_formats[k].audio)) &&
		    sn_formats[k].bytes > bytes)
			bytes = sn_formats[k].bytes;
	cb->direction = s->dir;
	cb->excl_group = 0;
	cb->formats = s->formats;
	cb->valid_bits_max = (s->formats & SN_BIT(UDI_X_AUDIO_FMT_S32)) ?
			     32 : 0;
	cb->channels_min = s->ch_min;
	cb->channels_max = s->ch_max;
	cb->n_fmtsets = 0;
	cb->rates = s->rates;
	cb->rate_min = cb->rate_max = 0;
	udi_memcpy(cb->chmap, s->chmap, sizeof cb->chmap);
	cb->terminals = s->terminals;
	cb->period_min = 1;
	/* what fits a page in every format.  OPEN takes more frames if they
	 * are smaller. */
	cb->period_max = VIO_PAGE / (bytes * s->ch_max);
	cb->period_align = 1;
	cb->periods_max = SN_PERIODS;
	cb->ep_flags = 0;
	cb->hw_delay = 0;			/* unknown */
	cb->ext_delay_ns = 0;
	cb->clock_domain = UDI_X_AUDIO_CLK_UNKNOWN;
	cb->clock_flags = 0;
	udi_x_audio_endpoint_ack(cb, UDI_OK);
}

/* HD Audio's codes for jacks, in udi_x_audio's terms */
static void
jack_terminal(sn_jack_t *j, udi_x_audio_terminal_cb_t *cb)
{
	static const udi_ubit16_t usage[16] = {
		UDI_X_AUDIO_TT_LINE, UDI_X_AUDIO_TT_SPEAKER,
		UDI_X_AUDIO_TT_HEADPHONES, UDI_X_AUDIO_TT_CD,
		UDI_X_AUDIO_TT_SPDIF, UDI_X_AUDIO_TT_DIGITAL,
		UDI_X_AUDIO_TT_PHONE_LINE, UDI_X_AUDIO_TT_HANDSET,
		UDI_X_AUDIO_TT_LINE, UDI_X_AUDIO_TT_LEGACY,
		UDI_X_AUDIO_TT_MIC, UDI_X_AUDIO_TT_PHONE_LINE,
		UDI_X_AUDIO_TT_SPDIF, UDI_X_AUDIO_TT_DIGITAL,
		UDI_X_AUDIO_TT_UNDEFINED, UDI_X_AUDIO_TT_UNDEFINED
	};
	static const udi_ubit32_t color[16] = {
		0xFFFFFFFFUL, 0x000000UL, 0x808080UL, 0x0000FFUL,
		0x00FF00UL, 0xFF0000UL, 0xFFA500UL, 0xFFFF00UL,
		0x800080UL, 0xFFC0CBUL, 0xFFFFFFFFUL, 0xFFFFFFFFUL,
		0xFFFFFFFFUL, 0xFFFFFFFFUL, 0xFFFFFFUL, 0xFFFFFFFFUL
	};
	udi_ubit8_t loc = (udi_ubit8_t)HDCFG_LOCATION(j->cfg);

	cb->direction = j->dir;
	cb->usage = usage[HDCFG_DEVICE(j->cfg)];
	/* the place has the same numbers; sides above 6 mean special ones */
	cb->location = (udi_ubit8_t)((loc & 0x30) |
				     ((loc & 0xF) <= 6 ? loc & 0xF : 0));
	if (HDCFG_PORT(j->cfg) == 2)
		cb->flags = UDI_X_AUDIO_TF_FIXED | UDI_X_AUDIO_TF_PRESENT;
	else {
		cb->flags = UDI_X_AUDIO_TF_JACK_DETECT;
		if (j->present)
			cb->flags |= UDI_X_AUDIO_TF_PRESENT;
	}
	if (j->caps & HDCAP_HP_DRIVE)
		cb->flags |= UDI_X_AUDIO_TF_HP_DRIVE;
	cb->sequence = (udi_ubit8_t)HDCFG_SEQUENCE(j->cfg);
	cb->color = color[HDCFG_COLOR(j->cfg)];
	/* association 15: alone, like 0 here */
	cb->group = (udi_ubit16_t)(HDCFG_ASSOC(j->cfg) == 15 ? 0 :
				   HDCFG_ASSOC(j->cfg));
}

static void
sn_terminal_req(udi_x_audio_terminal_cb_t *cb)
{
	sn_rdata_t *rd = RD_OF(cb);

	if (rd->client != C_BOUND || cb->id >= rd->n_term) {
		udi_x_audio_terminal_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->id < rd->n_jack) {
		jack_terminal(&rd->jack[cb->id], cb);
		cb->jack_control = cb->id;
	} else {
		cb->direction = cb->id == rd->n_jack && rd->builtin[0] != 0 ?
				UDI_X_AUDIO_DIR_PLAYBACK :
				UDI_X_AUDIO_DIR_CAPTURE;
		cb->usage = UDI_X_AUDIO_TT_UNDEFINED;
		cb->location = UDI_X_AUDIO_LOC_INTERNAL;
		cb->flags = UDI_X_AUDIO_TF_FIXED | UDI_X_AUDIO_TF_PRESENT;
		cb->sequence = 0;
		cb->color = 0xFFFFFFFFUL;
		cb->jack_control = UDI_X_AUDIO_NONE;
		cb->group = 0;
	}
	cb->endpoints = term_endpoints(rd, cb->id);
	cb->sink_id = 0;
	udi_x_audio_terminal_ack(cb, UDI_OK);
}

/* control n is the presence of jack n */
static void
sn_control_req(udi_x_audio_control_cb_t *cb)
{
	sn_rdata_t *rd = RD_OF(cb);
	udi_ubit8_t i;

	if (cb->op > UDI_X_AUDIO_CTL_SET) {
		udi_x_audio_control_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->client != C_BOUND || cb->id >= rd->n_jack ||
	    (cb->op != UDI_X_AUDIO_CTL_INFO && cb->first_channel != 0)) {
		udi_x_audio_control_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->op == UDI_X_AUDIO_CTL_SET) {
		udi_x_audio_control_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->op == UDI_X_AUDIO_CTL_INFO) {
		cb->usage = UDI_X_AUDIO_CU_JACK_PRESENT;
		cb->target_kind = UDI_X_AUDIO_TGT_TERMINAL;
		cb->type = UDI_X_AUDIO_CT_BOOL;
		cb->target = cb->id;
		cb->flags = UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_EVENT;
		cb->n_values = 1;
		cb->min = 0;
		cb->max = cb->step = 1;
		cb->label_msg = cb->reserved = 0;
	}
	for (i = 1; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = 0;
	cb->value[0] = rd->jack[cb->id].present;
	udi_x_audio_control_ack(cb, UDI_OK);
}

/* check an OPEN and reserve its stream; the rest is a job */
static udi_status_t
open_check(sn_rdata_t *rd, udi_x_audio_stream_cb_t *cb)
{
	sn_stream_t *s;
	udi_ubit32_t f, r, room, i;

	if (cb->endpoint >= rd->n_ep)
		return UDI_STAT_NOT_UNDERSTOOD;
	s = rd->st[cb->endpoint];
	if (s->state != S_FREE)
		return UDI_STAT_RESOURCE_UNAVAIL;
	for (f = 0; f < N_FORMATS; f++)
		if (sn_formats[f].audio == cb->format &&
		    (s->formats & SN_BIT(cb->format)))
			break;
	for (r = 0; r < N_RATES; r++)
		if (sn_rates[r].hz == cb->rate && (s->rates & sn_rates[r].audio))
			break;
	if (f == N_FORMATS || r == N_RATES || cb->channels < s->ch_min ||
	    cb->channels > s->ch_max ||
	    (cb->flags & ~UDI_X_AUDIO_SF_NO_PERIOD_ACK))
		return UDI_STAT_NOT_SUPPORTED;
	s->frame_bytes = (udi_ubit32_t)sn_formats[f].bytes * cb->channels;
	if (cb->period_frames == 0 ||
	    cb->period_frames > VIO_PAGE / s->frame_bytes ||
	    cb->periods < SN_MIN_PERIODS || cb->periods > SN_PERIODS)
		return UDI_STAT_NOT_UNDERSTOOD;
	/* every period can then be with the device, whatever others do */
	room = IO_VQ(rd, s)->size / SN_SEGS;
	for (i = 0; i < rd->n_ep; i++)
		if (rd->st[i]->state != S_FREE && rd->st[i]->dir == s->dir)
			room -= rd->st[i]->periods;
	if (room < SN_MIN_PERIODS)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if (cb->periods > room)
		cb->periods = (udi_ubit16_t)room;
	if (cb->format == UDI_X_AUDIO_FMT_S32) {
		if (cb->valid_bits != 20 && cb->valid_bits != 24)
			cb->valid_bits = 32;
	} else
		cb->valid_bits = 0;

	s->vfmt = sn_formats[f].vsnd;
	s->vrate = (udi_ubit8_t)r;
	s->silence = cb->format == UDI_X_AUDIO_FMT_U8 ? 0x80 : 0;
	s->channels = cb->channels;
	s->periods = (udi_ubit8_t)cb->periods;
	s->period_frames = cb->period_frames;
	s->period_bytes = cb->period_frames * s->frame_bytes;
	s->stall = SN_STALL_TICKS +
		   2 * (s->period_frames * (1000 / SN_TICK) / cb->rate);
	s->started = s->stalled = s->last_seen = s->releasing = FALSE;
	s->discont = s->copying = s->drained = FALSE;
	s->drain = NULL;
	s->pos_hi = s->pos_lo = s->xruns = s->ticks = 0;
	s->head = s->n = s->q_head = s->q_n = 0;
	udi_memset(s->slot, 0, sizeof s->slot);
	s->state = S_OPENING;
	cb->stream = cb->endpoint;
	cb->hw_delay = 0;
	cb->transfer_frames = 0;
	return UDI_OK;
}

static void
sn_stream_req(udi_x_audio_stream_cb_t *cb)
{
	sn_rdata_t *rd = RD_OF(cb);
	sn_stream_t *s = NULL;
	udi_status_t st = UDI_OK;

	if (rd->client != C_BOUND)
		st = UDI_STAT_INVALID_STATE;
	else if (cb->op > UDI_X_AUDIO_ST_CLOSE)
		st = UDI_STAT_NOT_SUPPORTED;	/* START_LINKED, unknown */
	else if (cb->op != UDI_X_AUDIO_ST_OPEN) {
		if (cb->stream < rd->n_ep &&
		    rd->st[cb->stream]->state != S_FREE &&
		    rd->st[cb->stream]->state != S_OPENING)
			s = rd->st[cb->stream];
		else
			st = UDI_STAT_NOT_UNDERSTOOD;
	}
	if (st == UDI_OK && rd->failed)
		st = rd->fail_st;
	if (st == UDI_OK && cb->op == UDI_X_AUDIO_ST_POSITION) {
		stream_ack(s, cb, UDI_OK);
		return;
	}
	if (st == UDI_OK && rd->jq_n >= SN_MAX_REQ)
		st = UDI_STAT_BUSY;
	if (st == UDI_OK && cb->op == UDI_X_AUDIO_ST_OPEN)
		st = open_check(rd, cb);
	if (st != UDI_OK) {
		stream_ack(s, cb, st);
		return;
	}
	rd->jq[(rd->jq_head + rd->jq_n++) % SN_JOBS] = cb;
	jobs_run(rd);
}

static void
sn_data_req(udi_x_audio_data_cb_t *cb)
{
	sn_rdata_t *rd = RD_OF(cb);
	sn_stream_t *s = NULL;
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;
	udi_size_t n = cb->buf != NULL ? cb->buf->buf_size : 0;

	if (rd->client == C_BOUND && cb->stream < rd->n_ep)
		s = rd->st[cb->stream];
	if (s == NULL || s->state == S_FREE || s->state == S_OPENING ||
	    cb->dir != s->dir)
		;
	else if (rd->failed)
		st = rd->fail_st;
	else if (s->state == S_LOST)
		st = UDI_STAT_HW_PROBLEM;
	else if (s->drain != NULL)
		st = UDI_STAT_INVALID_STATE;
	else if (s->q_n == SN_MAX_REQ)
		st = UDI_STAT_BUSY;
	else if (s->dir == UDI_X_AUDIO_DIR_CAPTURE)
		st = UDI_OK;
	else if ((cb->flags & UDI_X_AUDIO_DF_LAST) ?
		 n <= s->period_bytes && n % s->frame_bytes == 0 :
		 n == s->period_bytes)
		st = UDI_OK;
	if (st != UDI_OK) {
		data_ack(NULL, cb, st, 0);
		return;
	}
	s->last_seen = (cb->flags & UDI_X_AUDIO_DF_LAST) != 0;
	s->q[(s->q_head + s->q_n++) % SN_MAX_REQ] = cb;
	stream_advance(rd, s);
}

static void
sn_event_res(udi_x_audio_event_cb_t *cb)
{
	sn_rdata_t *rd = RD_OF(cb);

	rd->ev_free[rd->n_ev_free++] = cb;
	if (rd->client == C_UNBINDING)
		jobs_run(rd);
	else
		ev_flush(rd);
}

/* ---- start and release, for the library ------------------------------------ */

static void st_page(vio_dev_t *v, udi_status_t st);
static void st_path(udi_cb_t *gcb, udi_buf_path_t path);
static void st_config(vio_dev_t *v, udi_status_t st);
static void st_chmaps(vio_dev_t *v, udi_status_t st);
static void st_stream(udi_cb_t *gcb, void *mem);

static void
sn_start(vio_dev_t *v)
{
	vio_pages_alloc(v, &RD(v)->ctl, 1, st_page);
}

static void
st_page(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	RD(v)->have_ctl = TRUE;
	udi_buf_path_alloc(st_path, v->d_gcb);
}

static void
st_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	sn_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	if (rd->v.cap[VIRTIO_PCI_CAP_DEVICE_CFG].len < VSND_CFG_LEN) {
		udi_debug_printf("viosnd: no sound configuration\n");
		vio_start_done(&rd->v, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->v.vq[VSND_VQ_CONTROL].size < 2 ||
	    rd->v.vq[VSND_VQ_TX].size < SN_SEGS * SN_MIN_PERIODS ||
	    rd->v.vq[VSND_VQ_RX].size < SN_SEGS * SN_MIN_PERIODS ||
	    !vio_cfg_xfer(&rd->v, 0, NULL, 0, VSND_CFG_JACKS, 8, rd->cfg,
			  st_config)) {
		udi_debug_printf("viosnd: the queues are too small\n");
		vio_start_done(&rd->v, UDI_STAT_NOT_SUPPORTED);
	}
}

static void
st_config(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	(void)vio_cfg_xfer(v, 0, NULL, 0, VSND_CFG_CHMAPS, 4, RD(v)->cfg + 8,
			   st_chmaps);
}

static void
st_chmaps(vio_dev_t *v, udi_status_t st)
{
	sn_rdata_t *rd = RD(v);

	if (st == UDI_OK) {
		rd->n_jack_cfg = vio_le32(rd->cfg);
		rd->n_stream = vio_le32(rd->cfg + 4);
		rd->n_chmap = vio_le32(rd->cfg + 8);
		udi_debug_printf("viosnd: %u streams, %u jacks, %u channel "
				 "maps\n", (unsigned)rd->n_stream,
				 (unsigned)rd->n_jack_cfg,
				 (unsigned)rd->n_chmap);
		/* the first ones, if there are more than fit */
		if (rd->n_stream > SN_STREAMS)
			rd->n_stream = SN_STREAMS;
		if (rd->n_jack_cfg > SN_JACKS)
			rd->n_jack_cfg = SN_JACKS;
		if (rd->n_chmap > SN_CHMAPS)
			rd->n_chmap = SN_CHMAPS;
	}
	if (st != UDI_OK || rd->n_stream == 0) {
		vio_start_done(v, st);
		return;
	}
	udi_mem_alloc(st_stream, v->d_gcb, sizeof (sn_stream_t), 0);
}

static void
st_stream(udi_cb_t *gcb, void *mem)
{
	sn_rdata_t *rd = gcb->context;

	rd->st[rd->n_alloc] = mem;
	rd->st[rd->n_alloc]->id = (udi_ubit16_t)rd->n_alloc;
	if (++rd->n_alloc < rd->n_stream)
		udi_mem_alloc(st_stream, gcb, sizeof (sn_stream_t), 0);
	else
		vio_start_done(&rd->v, UDI_OK);
}

static void
sn_running(vio_dev_t *v)
{
	sn_rdata_t *rd = RD(v);
	vio_vq_t *q = &v->vq[VSND_VQ_EVENT];
	udi_ubit8_t i;

	for (i = 0; i < SN_DEV_EVENTS && vio_vq_free(q) > 0; i++)
		event_submit(rd, i);
	vio_vq_publish(v, q);
}

/* the device is reset: every page is the driver's again */
static void
sn_release(vio_dev_t *v)
{
	sn_rdata_t *rd = RD(v);
	udi_ubit8_t i;

	for (i = 0; i < rd->n_alloc; i++) {
		if (rd->st[i]->state != S_FREE)
			stream_free(rd->st[i]);
		udi_mem_free(rd->st[i]);
	}
	rd->n_alloc = rd->n_ep = 0;
	if (rd->have_ctl)
		vio_pages_free(&rd->ctl, 1);
	rd->have_ctl = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	udi_debug_printf("viosnd: released (%u requests, %u refused, %u "
			 "periods, %u bad)\n", (unsigned)rd->n_ctl,
			 (unsigned)rd->n_ctl_err, (unsigned)rd->n_period,
			 (unsigned)rd->n_bad);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_SOUND, "viosnd",
	1UL << VIRTIO_F_EVENT_IDX, 0,
	VSND_NVQ, { 4, SN_DEV_EVENTS, 64, 64 },
	SN_OPS_INTR, SN_CB_INTR_ATTACH, SN_CB_INTR_EVENT, SN_CB_INTR_DETACH,
	SN_CB_GCB,
	sn_start, sn_running, sn_queue_intr, sn_config_changed, sn_release
};

/* ---- management ----------------------------------------------------------- */

static void
attr32(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t val)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, val);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void
attr_str(udi_instance_attr_list_t *a, const char *name, const char *val)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, val);
	a->attr_length = (udi_ubit8_t)(udi_strlen(val) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

/* one child: the audio function */
static void
sn_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sn_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit32_t id;
	char s[12];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->v.running || rd->failed || rd->n_stream == 0)
			break;
		id = ((udi_ubit32_t)VIRTIO_PCI_VENDOR << 16) |
		     rd->v.pci_device;
		attr32(a++, "audio_bus_type", UDI_X_AUDIO_BUS_UNKNOWN);
		attr32(a++, "audio_function_id", id);
		attr32(a++, "audio_subsystem_id",
		       vio_le32(rd->v.pcicfg + 0x2C));
		attr32(a++, "audio_locator", 0);
		udi_snprintf(s, sizeof s, "%08x", (unsigned)id);
		attr_str(a++, "identifier", s);
		attr_str(a++, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, SN_OPS_AUDIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_NEW:
		if (rd->enum_new == NULL) {
			rd->enum_new = cb;
			return;
		}
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
sn_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
sn_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	sn_rdata_t *rd = UDI_GCB(cb)->context;
	udi_enumerate_cb_t *e = rd->enum_new;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->devmgmt_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->enum_new = NULL;
	if (e != NULL)
		udi_enumerate_ack(e, UDI_ENUMERATE_FAILED, 0);
	if (rd->client != C_NONE) {
		rd->devmgmt_wait = cb;		/* the client's unbind first */
		return;
	}
	teardown(rd, cb);
}

static void
sn_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------ */

static udi_mgmt_ops_t sn_mgmt_ops = {
	sn_usage_ind,
	sn_enumerate_req,
	sn_devmgmt_req,
	sn_final_cleanup_req
};

static udi_x_audio_provider_ops_t sn_audio_ops = {
	sn_audio_channel_event_ind,
	sn_bind_req,
	sn_unbind_req,
	sn_endpoint_req,
	sn_terminal_req,
	sn_control_req,
	sn_stream_req,
	sn_data_req,
	sn_event_res
};

static const udi_ubit8_t sn_flags[9] = { 0 };

static udi_primary_init_t sn_primary_init = {
	&sn_mgmt_ops,
	sn_flags,
	0,			/* mgmt scratch */
	SN_N_ATTR,		/* enumeration attr list length */
	sizeof (sn_rdata_t),
	0,
	0
};

static udi_ops_init_t sn_ops_init_list[] = {
	{ SN_OPS_DEV, SN_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, sn_flags },
	{ SN_OPS_AUDIO, SN_META_AUDIO, UDI_X_AUDIO_PROVIDER_OPS_NUM,
	  sizeof (sn_chan_t), (udi_ops_vector_t *)&sn_audio_ops, sn_flags },
	{ SN_OPS_INTR, SN_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, sn_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t sn_cb_init_list[] = {
	{ SN_CB_BUS_BIND, SN_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ SN_CB_INTR_ATTACH, SN_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ SN_CB_INTR_EVENT, SN_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ SN_CB_INTR_DETACH, SN_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ SN_CB_EVENT, SN_META_AUDIO, UDI_X_AUDIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t sn_gcb_init_list[] = {
	{ SN_CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&sn_primary_init,
	NULL,
	sn_ops_init_list,
	sn_cb_init_list,
	sn_gcb_init_list,
	NULL
};
