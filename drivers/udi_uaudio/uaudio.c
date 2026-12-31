/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_uaudio/uaudio.c -- UDI driver for USB Audio Class 1.0 devices,
 * playback only. A udi_usbdi client on the AudioControl interface and a
 * udi_x_audio provider with one endpoint. See PROVENANCE.md. One region,
 * strict C90.
 *
 * Topology. The AudioControl header lists the streaming interfaces. The first
 * of them with a usable alternate setting becomes the endpoint and is claimed.
 * From its terminal the driver follows the units to the output terminal and
 * takes the volume and the mute of the feature units on the way.
 *
 * Requests. One USB request at a time (`busy'): each names the function that
 * goes on when it is through (`next'). pump() decides what is started when
 * none is under way, and is called whenever something has changed. Only the
 * isochronous transfers and the copies into them run next to that.
 *
 * Streams. While a stream runs, up to MAX_XFERS transfers of a few packets
 * each are queued at the host controller. One that completes is filled again
 * from the client's buffers, or with silence if the client is late, so the
 * device is always fed. Completed transfers drive everything. There is no
 * timer: the host controller drivers end transfers that make no progress.
 */

#define UDI_VERSION		0x101
#define UDI_USBDI_VERSION	0x091
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_usbdi.h>
#include <udi_x_audio.h>

#define META_USB	1
#define META_AUDIO	2

#define OPS_USB		1
#define OPS_AUDIO	2

#define CB_USB_BIND	1
#define CB_USB_INTFC	2
#define CB_USB_XFER	3
#define CB_USB_PIPE	4
#define CB_AUDIO_EVENT	5

/* ---- USB 2.0 chapter 9, Audio Class 1.0 --------------------------------- */

#define DESC_INTERFACE		4
#define DESC_ENDPOINT		5
#define DESC_CS_INTERFACE	0x24
#define DESC_CS_ENDPOINT	0x25

#define CLASS_AUDIO		1
#define SUB_CONTROL		1
#define SUB_STREAMING		2

/* class descriptors of the AudioControl interface */
#define AC_HEADER		1
#define AC_INPUT_TERMINAL	2
#define AC_OUTPUT_TERMINAL	3
#define AC_MIXER_UNIT		4
#define AC_SELECTOR_UNIT	5
#define AC_FEATURE_UNIT		6
#define AC_PROCESSING_UNIT	7
#define AC_EXTENSION_UNIT	8
/* of an AudioStreaming interface, and of its endpoint */
#define AS_GENERAL		1
#define AS_FORMAT_TYPE		2
#define EP_GENERAL		1
#define  EP_FREQUENCY		0x01	/* has a sampling frequency control */
#define  EP_MAX_PACKETS_ONLY	0x80

#define FORMAT_PCM		1	/* wFormatTag */
#define FORMAT_TYPE_I		1

#define REQ_SET_CUR		0x01
#define REQ_GET_CUR		0x81
#define REQ_GET_MIN		0x82
#define REQ_GET_MAX		0x83
#define REQ_GET_RES		0x84
#define REQ_IN			0x80	/* set in every GET */
#define TO_INTERFACE		0x21	/* bmRequestType without the direction */
#define TO_ENDPOINT		0x22
#define FU_MUTE			1
#define FU_VOLUME		2
#define EP_SAMPLING_FREQ	1

/* ---- limits ------------------------------------------------------------- */

#define MAX_ALTS	8
#define MAX_XFERS	8		/* isochronous transfers in flight */
#define MAX_PKTS	8		/* packets, that is milliseconds, in each */
#define MAX_PACKET	1023U		/* bytes, at full speed */
#define STAGE_SIZE	(MAX_PKTS * MAX_PACKET)
#define MAX_REQ		32		/* outstanding requests of the client */
#define EVENT_CBS	3		/* one is kept for EV_GONE */
#define PERIOD_MIN	16U		/* frames */
#define PERIOD_MAX	8192U
#define MAX_HOPS	16		/* units between two terminals */
#define CTL_TIMEOUT	1000		/* ms */
#define LATE_MS		20		/* tolerance before a gap on the bus counts */

/* ---- state -------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* An alternate setting that can play. */
typedef struct {
	udi_ubit8_t	alt, ep, delay;
	udi_ubit8_t	format;		/* UDI_X_AUDIO_FMT_* */
	udi_ubit8_t	channels, sample;	/* bytes of one sample */
	udi_boolean_t	set_rate;	/* there is a choice: tell the device */
	udi_ubit32_t	rates;		/* UDI_X_AUDIO_RATE_* */
	udi_ubit32_t	rate_min, rate_max;	/* with RATE_CONT */
} alt_t;

/* A control: `count' channels of a feature unit from channel `first' on. */
typedef struct {
	udi_ubit16_t	usage;
	udi_ubit8_t	unit, first, count;
	udi_sbit32_t	min, max, step;
} control_t;

typedef struct {
	udi_usbdi_xfer_cb_t *cb;
	udi_boolean_t	busy;		/* at the host controller */
	udi_ubit32_t	frames;		/* in it, and how many of them are data */
	udi_ubit32_t	data;
} xfer_t;

typedef struct {
	udi_boolean_t	open, running;
	udi_boolean_t	aborted;	/* the pipe was told, wait for the rest */
	udi_boolean_t	failed;		/* halt it and tell the client */
	const alt_t	*alt;
	udi_ubit32_t	rate, frames, periods;	/* frames of a period */
	udi_ubit32_t	bytes;		/* of a frame */
	udi_ubit32_t	phase;		/* of the packet sizes, see packet() */
	udi_ubit8_t	xfers, pkts;	/* in use; packets of a transfer */
	udi_ubit8_t	next, inflight, bad;
	udi_boolean_t	filling;	/* a transfer is being written */

	udi_x_audio_data_cb_t *q[MAX_REQ];
	udi_boolean_t	gap[MAX_REQ];	/* there was silence before it */
	udi_ubit8_t	q_head, q_n;
	/* frames from the start of the queue that are in transfers (or were),
	 * and that have been played */
	udi_ubit32_t	taken, played;
	udi_boolean_t	ended;		/* the last data was marked DF_LAST */
	udi_boolean_t	starved;	/* the client is late */
	udi_boolean_t	discont;	/* a gap before the next data */
	udi_x_audio_stream_cb_t *draining;

	udi_ubit32_t	pos_hi, pos_lo;
	udi_ubit32_t	xruns;
	udi_timestamp_t	seen;		/* the last completion, and for how */
	udi_ubit32_t	cover;		/* long the queue lasted then, ms */

	/* events that wait for a control block */
	udi_boolean_t	ev_error;
	udi_ubit8_t	ev_xruns;
	udi_ubit32_t	ev_frames;
} stream_t;

enum { CH_NONE, CH_BINDING, CH_BOUND, CH_UNBINDING };

typedef struct rdata rdata_t;
typedef void next_t(rdata_t *rd, udi_ubit8_t result);

struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_channel_t	usb;
	udi_usbdi_bind_cb_t *bind_cb;
	udi_usbdi_intfc_cb_t *intfc_cb;
	udi_usbdi_pipe_cb_t *pipe_cb;
	udi_usbdi_xfer_cb_t *ctl_cb;
	xfer_t		xfer[MAX_XFERS];
	udi_ubit8_t	*stage;		/* one transfer's frames */
	udi_ubit8_t	rec[MAX_PKTS * UDI_USB_ISOC_REC];
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_boolean_t	usb_bound, gone, gone_sent, leaving;

	udi_boolean_t	busy;
	next_t		*next;
	udi_ubit8_t	ctl[4];		/* data of a control request */

	/* the function */
	udi_ubit16_t	vendor, product, release;
	udi_ubit8_t	ac, as;		/* interface numbers */
	udi_ubit8_t	max_pkts;
	udi_ubit8_t	link;		/* the streaming interface's terminal */
	udi_ubit16_t	usage;		/* of the output terminal */
	udi_ubit8_t	chmap[UDI_X_AUDIO_CH_MAX];
	alt_t		alt[MAX_ALTS];
	udi_ubit8_t	n_alts;
	control_t	control[2];
	udi_ubit8_t	n_controls;

	/* the client */
	int		child;
	udi_boolean_t	lost;		/* it went without an unbind */
	udi_channel_t	child_chan;	/* unless CH_NONE */
	udi_x_audio_bind_cb_t *child_cb;	/* its bind or unbind */
	udi_cb_t	*job_q[MAX_REQ], *job;
	udi_boolean_t	is_control[MAX_REQ], job_control;
	udi_ubit8_t	job_head, job_n;
	udi_ubit8_t	step;		/* of the control request: a channel */
	udi_status_t	open_status;
	udi_x_audio_event_cb_t *ev[EVENT_CBS];
	udi_ubit8_t	ev_n;
	stream_t	st;
	udi_mgmt_cb_t	*unbind;
};

static void pump(rdata_t *rd);
static void fill(rdata_t *rd);
static void drain_check(rdata_t *rd);

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static udi_ubit16_t
le16(const udi_ubit8_t *p)
{
	return (udi_ubit16_t)(p[0] | p[1] << 8);
}

/* ---- events ------------------------------------------------------------- */

static void
send_event(rdata_t *rd, udi_ubit8_t event, udi_ubit8_t flags, udi_sbit32_t v0,
	   udi_sbit32_t v1)
{
	udi_x_audio_event_cb_t *cb = rd->ev[--rd->ev_n];

	cb->event = event;
	cb->flags = flags;
	cb->id = 0;
	cb->value[0] = v0;
	cb->value[1] = v1;
	cb->time.sec = cb->time.nsec = 0;
	udi_x_audio_event_ind(cb);
}

static void
ev_flush(rdata_t *rd)
{
	stream_t *st = &rd->st;

	if (rd->child != CH_BOUND || rd->gone)
		return;
	if (st->ev_xruns > 0 && rd->ev_n > 1) {
		send_event(rd, UDI_X_AUDIO_EV_XRUN,
			   st->ev_xruns > 1 ? UDI_X_AUDIO_EVF_COALESCED : 0,
			   (udi_sbit32_t)st->ev_frames, 0);
		st->ev_xruns = 0;
		st->ev_frames = 0;
	}
	if (st->ev_error && rd->ev_n > 1) {
		send_event(rd, UDI_X_AUDIO_EV_STREAM_ERROR, 0, UDI_STAT_HW_PROBLEM,
			   UDI_X_AUDIO_SE_HW);
		st->ev_error = FALSE;
	}
}

/* frames: of silence played, or lost */
static void
ev_xrun(rdata_t *rd, udi_ubit32_t frames)
{
	stream_t *st = &rd->st;

	if (st->ev_xruns < 255)
		st->ev_xruns++;
	if (frames < 0x7FFFFFFFUL && st->ev_frames < 0x7FFFFFFFUL - frames)
		st->ev_frames += frames;
	ev_flush(rd);
}

/* ---- answers ------------------------------------------------------------ */

/* Nobody is there to answer once the client is `lost'. Its control blocks are
 * freed instead. */

static void
data_ack(rdata_t *rd, udi_x_audio_data_cb_t *cb, udi_status_t status,
	 udi_ubit32_t frames, udi_boolean_t gap)
{
	cb->frames = frames;
	cb->flags = gap ? UDI_X_AUDIO_DF_DISCONT : 0;
	cb->pos_hi = rd->st.pos_hi;
	cb->pos_lo = rd->st.pos_lo;
	cb->pos_time.sec = cb->pos_time.nsec = 0;	/* no clock */
	if (rd->lost) {
		if (cb->buf != NULL)
			udi_buf_free(cb->buf);
		udi_cb_free(UDI_GCB(cb));
	} else
		udi_x_audio_data_ack(cb, status);
}

static void
stream_ack(rdata_t *rd, udi_x_audio_stream_cb_t *cb, udi_status_t status)
{
	stream_t *st = &rd->st;

	cb->pos_hi = st->pos_hi;
	cb->pos_lo = st->pos_lo;
	cb->xruns = st->xruns;
	cb->pos_time.sec = cb->pos_time.nsec = 0;
	cb->start_time.sec = cb->start_time.nsec = 0;
	cb->ring_region = UDI_X_REGION_NONE;
	cb->ring_bytes = cb->pos_region_off = 0;
	if (rd->lost)
		udi_cb_free(UDI_GCB(cb));
	else
		udi_x_audio_stream_ack(cb, status);
}

static void
drain_end(rdata_t *rd, udi_status_t status)
{
	udi_x_audio_stream_cb_t *cb = rd->st.draining;

	rd->st.draining = NULL;
	if (cb != NULL)
		stream_ack(rd, cb, status);
}

static udi_x_audio_data_cb_t *
data_pop(stream_t *st, udi_boolean_t *gap)
{
	udi_x_audio_data_cb_t *cb = st->q[st->q_head];

	*gap = st->gap[st->q_head];
	st->q_head = (udi_ubit8_t)((st->q_head + 1) % MAX_REQ);
	st->q_n--;
	return cb;
}

static void
data_abort(rdata_t *rd, udi_status_t status)
{
	stream_t *st = &rd->st;
	udi_boolean_t gap;

	st->taken = st->played = 0;
	st->ended = st->starved = st->discont = FALSE;
	while (st->q_n > 0)
		data_ack(rd, data_pop(st, &gap), status, 0, FALSE);
}

/* The status of a request that a USB result ended. */
static udi_status_t
usb_status(udi_ubit8_t result)
{
	return result == UDI_USB_OK ? UDI_OK :
	       result == UDI_USB_NO_DEVICE ? UDI_STAT_NOT_RESPONDING :
	       result == UDI_USB_NO_RESOURCES ? UDI_STAT_RESOURCE_UNAVAIL :
	       UDI_STAT_HW_PROBLEM;
}

/* ---- USB requests, one at a time ---------------------------------------- */

static void
usb_start(rdata_t *rd, next_t *next)
{
	udi_assert(!rd->busy);
	rd->busy = TRUE;
	rd->next = next;
}

static void
usb_done(rdata_t *rd, udi_ubit8_t result)
{
	next_t *next = rd->next;

	if (result == UDI_USB_NO_DEVICE)
		rd->gone = TRUE;
	rd->busy = FALSE;
	next(rd, result);
}

/* what comes next does not depend on the result */
static void
go_on(rdata_t *rd, udi_ubit8_t result)
{
	(void)result;
	pump(rd);
}

/* on the claimed streaming interface */
static void
usb_alt(rdata_t *rd, udi_ubit8_t alt, next_t *next)
{
	udi_usbdi_intfc_cb_t *cb = rd->intfc_cb;

	usb_start(rd, next);
	cb->op = UDI_USBDI_INTFC_SET_ALT;
	cb->alt_setting = alt;
	cb->flags = UDI_USBDI_INTFC_F_OTHER;
	cb->intfc_num = rd->as;
	cb->bandwidth = 0;
	udi_usbdi_intfc_req(cb);
}

static void
ctl_filled(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_usbdi_xfer_cb_t *cb = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);

	cb->data_buf = buf;
	udi_usbdi_xfer_req(cb);
}

/* A class request with len bytes from or to rd->ctl. */
static void
usb_ctl(rdata_t *rd, udi_ubit8_t to, udi_ubit8_t request, udi_ubit16_t value,
	udi_ubit16_t index, udi_ubit8_t len, next_t *next)
{
	udi_usbdi_xfer_cb_t *cb = rd->ctl_cb;

	usb_start(rd, next);
	cb->ep_addr = 0;
	cb->flags = UDI_USBDI_XFER_SETUP;
	cb->setup[0] = (udi_ubit8_t)(to | (request & REQ_IN));
	cb->setup[1] = request;
	cb->setup[2] = (udi_ubit8_t)(value & 0xFF);
	cb->setup[3] = (udi_ubit8_t)(value >> 8);
	cb->setup[4] = (udi_ubit8_t)(index & 0xFF);
	cb->setup[5] = (udi_ubit8_t)(index >> 8);
	cb->setup[6] = len;
	cb->setup[7] = 0;
	cb->length = len;
	cb->actual = 0;
	cb->timeout_ms = CTL_TIMEOUT;
	cb->pkt_buf = NULL;
	cb->frame = 0;
	cb->n_pkts = 0;
	cb->data_buf = NULL;
	if (request & REQ_IN) {
		cb->flags |= UDI_USBDI_XFER_IN;
		udi_usbdi_xfer_req(cb);
	} else
		udi_buf_write(ctl_filled, UDI_GCB(cb), rd->ctl, len, NULL, 0, 0, rd->path);
}

static void
ctl_ack(rdata_t *rd, udi_usbdi_xfer_cb_t *cb)
{
	udi_ubit8_t result = cb->result;

	if (cb->flags & UDI_USBDI_XFER_IN) {
		udi_memset(rd->ctl, 0, sizeof rd->ctl);
		if (result == UDI_USB_OK &&
		    (cb->actual != cb->length || cb->data_buf == NULL ||
		     cb->data_buf->buf_size < cb->length))
			result = UDI_USB_SHORT;
		if (result == UDI_USB_OK)
			udi_buf_read(cb->data_buf, 0, cb->length, rd->ctl);
	}
	if (cb->data_buf != NULL)
		udi_buf_free(cb->data_buf);
	cb->data_buf = NULL;
	usb_done(rd, result);
}

/* Control CS of channel cn of a feature unit. */
static void
usb_feature(rdata_t *rd, udi_ubit8_t request, const control_t *c, unsigned i, next_t *next)
{
	udi_boolean_t mute = c->usage == UDI_X_AUDIO_CU_MUTE;

	usb_ctl(rd, TO_INTERFACE, request, (udi_ubit16_t)
		((mute ? FU_MUTE : FU_VOLUME) << 8 | (c->first + i)),
		(udi_ubit16_t)(c->unit << 8 | rd->ac), mute ? 1 : 2, next);
}

/* The two bytes of a volume: signed, in 1/256 dB as in udi_x_audio. */
static udi_sbit32_t
ctl_volume(rdata_t *rd)
{
	udi_sbit32_t v = le16(rd->ctl);

	return v >= 0x8000 ? v - 0x10000 : v;
}

/* ---- playback: filling transfers ---------------------------------------- */

/* The size of the next packet in frames. Rates that are no multiple of 1000
 * take a larger packet now and then, so that none is off by a whole frame. */
static udi_ubit32_t
packet(stream_t *st)
{
	udi_ubit32_t n;

	st->phase += st->rate;
	n = st->phase / 1000;
	st->phase %= 1000;
	return n;
}

/* Up to `want' frames of the client's data to p. Returns how many there were. */
static udi_ubit32_t
take(stream_t *st, udi_ubit8_t *p, udi_ubit32_t want)
{
	udi_ubit32_t got = 0, n, at, from, len, have;
	udi_x_audio_data_cb_t *cb;
	unsigned e;

	while (got < want && st->taken < st->q_n * st->frames) {
		e = (unsigned)(st->q_head + st->taken / st->frames) % MAX_REQ;
		at = st->taken % st->frames;
		cb = st->q[e];
		if (at == 0) {
			st->gap[e] = st->gap[e] || st->discont;
			st->discont = st->starved = FALSE;
		}
		n = st->frames - at;
		if (n > want - got)
			n = want - got;
		/* the last buffer may be short: the period ends silent */
		from = at * st->bytes;
		len = n * st->bytes;
		have = cb->buf != NULL ? (udi_ubit32_t)cb->buf->buf_size : 0;
		have = have <= from ? 0 : have - from < len ? have - from : len;
		if (have > 0)
			udi_buf_read(cb->buf, from, have, p);
		if (have < len)
			udi_memset(p + have, 0, len - have);
		p += len;
		got += n;
		st->taken += n;
		st->ended = at + n == st->frames && (cb->flags & UDI_X_AUDIO_DF_LAST);
	}
	return got;
}

static void
filled(rdata_t *rd)
{
	stream_t *st = &rd->st;
	xfer_t *x = &rd->xfer[st->next];

	st->filling = FALSE;
	if (!st->running || rd->gone) {
		pump(rd);		/* it was waiting for this */
		return;
	}
	st->next = (udi_ubit8_t)((st->next + 1) % st->xfers);
	x->busy = TRUE;
	st->inflight++;
	udi_usbdi_xfer_req(x->cb);
	fill(rd);
}

static void
filled_records(udi_cb_t *gcb, udi_buf_t *buf)
{
	UDI_MCB(gcb, udi_usbdi_xfer_cb_t)->pkt_buf = buf;
	filled(gcb->context);
}

static void
filled_data(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_usbdi_xfer_cb_t *cb = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);
	udi_size_t len = (udi_size_t)cb->n_pkts * UDI_USB_ISOC_REC;

	cb->data_buf = buf;
	udi_buf_write(filled_records, gcb, rd->rec, len, cb->pkt_buf, 0,
		      cb->pkt_buf != NULL ? cb->pkt_buf->buf_size : 0, rd->path);
}

/* Fill the next transfer if it is free, and send it. */
static void
fill(rdata_t *rd)
{
	stream_t *st = &rd->st;
	xfer_t *x = &rd->xfer[st->next];
	udi_usbdi_xfer_cb_t *cb = x->cb;
	udi_ubit32_t n, len;
	udi_ubit8_t *r = rd->rec;
	int i;

	if (!st->running || st->filling || rd->gone || st->failed || x->busy)
		return;
	if (st->draining != NULL && st->taken == st->q_n * st->frames)
		return;			/* the rest plays out */
	x->frames = 0;
	udi_memset(rd->rec, 0, sizeof rd->rec);
	for (i = 0; i < st->pkts; i++, r += UDI_USB_ISOC_REC) {
		n = packet(st);
		x->frames += n;
		len = n * st->bytes;
		r[0] = (udi_ubit8_t)(len & 0xFF);
		r[1] = (udi_ubit8_t)(len >> 8);
	}
	x->data = take(st, rd->stage, x->frames);
	len = x->frames * st->bytes;
	n = x->frames - x->data;
	if (n > 0) {
		udi_memset(rd->stage + x->data * st->bytes, 0, n * st->bytes);
		if (!st->ended && st->draining == NULL) {
			if (!st->starved)
				st->xruns++;
			st->starved = st->discont = TRUE;
			ev_xrun(rd, n);
		}
	}
	cb->ep_addr = st->alt->ep;
	cb->flags = UDI_USBDI_XFER_ASAP;
	cb->result = UDI_USB_OK;
	cb->length = len;
	cb->actual = 0;
	cb->timeout_ms = 0;
	cb->frame = 0;
	cb->n_pkts = st->pkts;
	st->filling = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(filled_data, UDI_GCB(cb), rd->stage, len, cb->data_buf, 0,
		      cb->data_buf != NULL ? cb->data_buf->buf_size : 0, rd->path);
}

/* ---- playback: completed transfers -------------------------------------- */

/* If more time has passed since the last completion than the queue lasted, the
 * bus had nothing to send. Nobody else notices: the host controller drivers do
 * not report that their queue ran dry. */
static void
check_gap(rdata_t *rd)
{
	stream_t *st = &rd->st;
	udi_time_t t;
	udi_ubit32_t ms;

	if (st->cover == 0)
		return;			/* the first one */
	t = udi_time_since(st->seen);
	ms = t.seconds > 60 ? 60000UL :
	     (udi_ubit32_t)t.seconds * 1000 + (udi_ubit32_t)t.nanoseconds / 1000000;
	if (ms <= st->cover + LATE_MS)
		return;
	st->xruns++;
	st->discont = TRUE;
	ev_xrun(rd, (ms - st->cover) * (st->rate / 1000));
}

/* Frames that are over: move the position, return the buffers they end. */
static void
advance(rdata_t *rd, udi_ubit32_t frames, udi_ubit32_t data)
{
	stream_t *st = &rd->st;
	udi_x_audio_data_cb_t *cb;
	udi_boolean_t gap;

	st->pos_lo = (st->pos_lo + frames) & 0xFFFFFFFFUL;
	if (st->pos_lo < frames)
		st->pos_hi++;
	st->played += data;
	while (st->q_n > 0 && st->played >= st->frames) {
		st->played -= st->frames;
		st->taken -= st->frames;
		cb = data_pop(st, &gap);
		data_ack(rd, cb, UDI_OK, (udi_ubit32_t)
			 (cb->buf != NULL ? cb->buf->buf_size / st->bytes : 0), gap);
	}
}

/* The frames of a transfer's packets that went out, counted up to the first
 * one that did not, and those that did not. */
static udi_ubit32_t
sent(stream_t *st, udi_usbdi_xfer_cb_t *cb, udi_ubit32_t *lost)
{
	udi_ubit8_t r[MAX_PKTS * UDI_USB_ISOC_REC], *p = r;
	udi_size_t len = (udi_size_t)cb->n_pkts * UDI_USB_ISOC_REC;
	udi_ubit32_t good = 0;
	int i;

	*lost = 0;
	if (cb->pkt_buf == NULL || cb->pkt_buf->buf_size < len) {
		*lost = cb->length / st->bytes;
		return 0;
	}
	udi_buf_read(cb->pkt_buf, 0, len, r);
	for (i = 0; i < (int)cb->n_pkts; i++, p += UDI_USB_ISOC_REC) {
		if (p[4] != UDI_USB_OK || le16(p + 2) != le16(p))
			*lost += le16(p) / st->bytes;
		else if (*lost == 0)
			good += le16(p) / st->bytes;
	}
	return good;
}

static void
iso_ack(rdata_t *rd, xfer_t *x, udi_usbdi_xfer_cb_t *cb)
{
	stream_t *st = &rd->st;
	udi_ubit32_t good, lost;

	x->busy = FALSE;
	st->inflight--;
	good = sent(st, cb, &lost);
	if (cb->result == UDI_USB_NO_DEVICE)
		rd->gone = TRUE;
	if (!st->running || rd->gone || cb->result != UDI_USB_OK) {
		/* it was stopped, perhaps in the middle of this one */
		if (cb->result == UDI_USB_OK || cb->result == UDI_USB_ABORTED)
			advance(rd, good, good < x->data ? good : x->data);
		if (st->running && !rd->gone)
			st->failed = TRUE;
		pump(rd);
		return;
	}
	check_gap(rd);
	if (lost > 0) {
		/* there is no second try: their time is over */
		st->xruns++;
		if (st->q_n > 0)
			st->gap[st->q_head] = TRUE;
		ev_xrun(rd, lost);
		if (lost == x->frames && ++st->bad >= 2 * MAX_XFERS) {
			udi_debug_printf("udi_uaudio: no packet gets through\n");
			st->failed = TRUE;
			pump(rd);
			return;
		}
	}
	if (lost < x->frames)
		st->bad = 0;
	advance(rd, x->frames, x->data);
	fill(rd);
	st->seen = udi_time_current();
	st->cover = (udi_ubit32_t)st->inflight * st->pkts;
	drain_check(rd);
}

/* All queued data has been played, and nothing else was sent after it. */
static void
drain_check(rdata_t *rd)
{
	stream_t *st = &rd->st;

	if (st->draining == NULL || !st->running || st->inflight > 0 || st->filling ||
	    st->taken != st->q_n * st->frames)
		return;
	st->running = FALSE;
	drain_end(rd, UDI_OK);
}

/* TRUE once no transfer is out. Otherwise it has seen to it, and pump() runs
 * again later. */
static udi_boolean_t
halted(rdata_t *rd)
{
	stream_t *st = &rd->st;

	st->running = FALSE;
	if (st->inflight == 0 && !st->filling)
		return TRUE;
	if (st->inflight > 0 && !st->aborted && !rd->gone) {
		st->aborted = TRUE;
		usb_start(rd, go_on);
		rd->pipe_cb->op = UDI_USBDI_PIPE_ABORT;
		rd->pipe_cb->ep_addr = st->alt->ep;
		udi_usbdi_pipe_req(rd->pipe_cb);
	}
	return FALSE;
}

/* ---- stream requests ---------------------------------------------------- */

static void
job_done(rdata_t *rd, udi_status_t status)
{
	udi_cb_t *cb = rd->job;

	rd->job = NULL;
	if (!rd->job_control)
		stream_ack(rd, UDI_MCB(cb, udi_x_audio_stream_cb_t), status);
	else if (rd->lost)
		udi_cb_free(cb);
	else
		udi_x_audio_control_ack(UDI_MCB(cb, udi_x_audio_control_cb_t), status);
}

static const struct {
	udi_ubit32_t	hz, bit;
} rates[] = {
	{ 8000, UDI_X_AUDIO_RATE_8000 }, { 11025, UDI_X_AUDIO_RATE_11025 },
	{ 16000, UDI_X_AUDIO_RATE_16000 }, { 22050, UDI_X_AUDIO_RATE_22050 },
	{ 32000, UDI_X_AUDIO_RATE_32000 }, { 44100, UDI_X_AUDIO_RATE_44100 },
	{ 48000, UDI_X_AUDIO_RATE_48000 }, { 88200, UDI_X_AUDIO_RATE_88200 },
	{ 96000, UDI_X_AUDIO_RATE_96000 }
};

static udi_ubit32_t
rate_bit(udi_ubit32_t hz)
{
	unsigned i;

	for (i = 0; i < NELEM(rates); i++)
		if (rates[i].hz == hz)
			return rates[i].bit;
	return 0;
}

static udi_boolean_t
alt_has(const alt_t *a, udi_ubit32_t hz)
{
	return (a->rates & rate_bit(hz)) != 0 ||
	       ((a->rates & UDI_X_AUDIO_RATE_CONT) && hz >= a->rate_min && hz <= a->rate_max);
}

/*
 * How many transfers of how many packets to keep queued. The driver reads that
 * far ahead, and the client has a new period ready only when an old one has
 * come back. So the transfers in flight and the one that has just completed
 * must fit into one period less than the client keeps. More periods are asked
 * for if that leaves too little, and the client learns about it.
 */
static udi_boolean_t
depth(rdata_t *rd, udi_x_audio_stream_cb_t *cb)
{
	stream_t *st = &rd->st;
	udi_ubit32_t periods = cb->periods, room, n;
	udi_ubit8_t pkts;

	for (periods = periods < 2 ? 2 : periods; periods <= MAX_REQ; periods++) {
		room = (periods - 1) * cb->period_frames / ((cb->rate + 999) / 1000);
		for (pkts = rd->max_pkts; pkts > 0; pkts /= 2) {
			n = room / pkts;
			if (n < 5 && (pkts > 1 || n < 3))
				continue;
			st->pkts = pkts;
			st->xfers = (udi_ubit8_t)(n - 1 > MAX_XFERS ? MAX_XFERS : n - 1);
			cb->periods = (udi_ubit16_t)periods;
			return TRUE;
		}
	}
	return FALSE;
}

static udi_status_t
open_check(rdata_t *rd, udi_x_audio_stream_cb_t *cb)
{
	stream_t *st = &rd->st;
	const alt_t *a = rd->alt;
	unsigned i;

	if (cb->endpoint != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (st->open)
		return UDI_STAT_RESOURCE_UNAVAIL;
	for (i = 0; i < rd->n_alts; i++, a++)
		if (a->format == cb->format && a->channels == cb->channels &&
		    alt_has(a, cb->rate))
			break;
	if (i == rd->n_alts || cb->flags != 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->period_frames < PERIOD_MIN || cb->period_frames > PERIOD_MAX ||
	    cb->periods > MAX_REQ || !depth(rd, cb))
		return UDI_STAT_NOT_UNDERSTOOD;
	st->alt = a;
	return UDI_OK;
}

static void
open_failed(rdata_t *rd, udi_ubit8_t result)
{
	(void)result;
	job_done(rd, rd->open_status);
	pump(rd);
}

/* The alternate setting is selected, and the device knows the rate. */
static void
open_done(rdata_t *rd, udi_ubit8_t result)
{
	udi_x_audio_stream_cb_t *cb = UDI_MCB(rd->job, udi_x_audio_stream_cb_t);
	stream_t *st = &rd->st;

	if (result != UDI_USB_OK) {
		rd->open_status = usb_status(result);
		usb_alt(rd, 0, open_failed);
		return;
	}
	st->open = TRUE;
	st->rate = cb->rate;
	st->frames = cb->period_frames;
	st->periods = cb->periods;
	st->bytes = (udi_ubit32_t)st->alt->sample * st->alt->channels;
	st->pos_hi = st->pos_lo = st->xruns = 0;
	st->failed = st->ev_error = FALSE;
	st->ev_xruns = 0;
	st->ev_frames = 0;
	cb->stream = 0;
	cb->valid_bits = 0;
	cb->hw_delay = st->alt->delay * (st->rate / 1000);
	cb->transfer_frames = (udi_ubit32_t)st->xfers * st->pkts * ((st->rate + 999) / 1000);
	job_done(rd, UDI_OK);
	pump(rd);
}

static void
open_rate(rdata_t *rd, udi_ubit8_t result)
{
	udi_ubit32_t rate = UDI_MCB(rd->job, udi_x_audio_stream_cb_t)->rate;

	if (result != UDI_USB_OK || !rd->st.alt->set_rate) {
		open_done(rd, result);
		return;
	}
	rd->ctl[0] = (udi_ubit8_t)(rate & 0xFF);
	rd->ctl[1] = (udi_ubit8_t)(rate >> 8 & 0xFF);
	rd->ctl[2] = (udi_ubit8_t)(rate >> 16 & 0xFF);
	usb_ctl(rd, TO_ENDPOINT, REQ_SET_CUR, EP_SAMPLING_FREQ << 8, rd->st.alt->ep, 3,
		open_done);
}

static void
stream_start(rdata_t *rd)
{
	stream_t *st = &rd->st;

	st->running = TRUE;
	st->aborted = FALSE;
	st->pos_hi = st->pos_lo = st->phase = 0;
	st->next = st->bad = 0;
	st->cover = 0;
	st->ended = st->starved = st->discont = FALSE;
}

static void
closed(rdata_t *rd, udi_ubit8_t result)
{
	(void)result;			/* there is nothing left to do about it */
	job_done(rd, UDI_OK);
	pump(rd);
}

/* One stream request. FALSE: it waits for a USB request or a halt. DRAIN
 * leaves the queue at once, so that STOP, FLUSH or CLOSE can end it. */
static udi_boolean_t
stream_job(rdata_t *rd)
{
	udi_x_audio_stream_cb_t *cb = UDI_MCB(rd->job, udi_x_audio_stream_cb_t);
	stream_t *st = &rd->st;
	udi_status_t status = UDI_OK;

	if (cb->op > UDI_X_AUDIO_ST_CLOSE)
		status = UDI_STAT_NOT_SUPPORTED;
	else if (cb->op == UDI_X_AUDIO_ST_OPEN)
		status = open_check(rd, cb);
	else if (cb->stream != 0 || !st->open)
		status = UDI_STAT_NOT_UNDERSTOOD;
	if (status != UDI_OK) {
		job_done(rd, status);
		return TRUE;
	}
	switch (cb->op) {
	case UDI_X_AUDIO_ST_OPEN:
		usb_alt(rd, st->alt->alt, open_rate);
		return FALSE;
	case UDI_X_AUDIO_ST_START:
		if (st->running) {
			status = UDI_STAT_INVALID_STATE;
			break;
		}
		stream_start(rd);
		job_done(rd, UDI_OK);
		fill(rd);
		return TRUE;
	case UDI_X_AUDIO_ST_POSITION:
		break;
	case UDI_X_AUDIO_ST_DRAIN:
		if (!st->running || st->draining != NULL) {
			if (st->running || st->q_n > 0)
				status = UDI_STAT_INVALID_STATE;
			break;
		}
		st->draining = cb;
		rd->job = NULL;
		drain_check(rd);
		return TRUE;
	case UDI_X_AUDIO_ST_STOP:
		if (rd->step == 0 && !st->running) {
			status = UDI_STAT_INVALID_STATE;
			break;
		}
		rd->step = 1;
		if (!halted(rd))
			return FALSE;
		/* What was not played to its end stays queued, and START plays it
		 * again from its beginning. */
		st->taken = st->played = 0;
		drain_end(rd, UDI_STAT_ABORTED);
		break;
	default:				/* FLUSH, CLOSE */
		if (!halted(rd))
			return FALSE;
		drain_end(rd, UDI_STAT_ABORTED);
		data_abort(rd, UDI_STAT_ABORTED);
		if (cb->op == UDI_X_AUDIO_ST_CLOSE) {
			st->open = FALSE;
			usb_alt(rd, 0, closed);
			return FALSE;
		}
		st->pos_hi = st->pos_lo = 0;
		break;
	}
	job_done(rd, status);
	return TRUE;
}

/* ---- control requests --------------------------------------------------- */

static udi_x_audio_control_cb_t *
ctl_job(rdata_t *rd, const control_t **c, unsigned *count)
{
	udi_x_audio_control_cb_t *cb = UDI_MCB(rd->job, udi_x_audio_control_cb_t);

	*c = &rd->control[cb->id];
	*count = (unsigned)(*c)->count - cb->first_channel;
	if (*count > UDI_X_AUDIO_CH_MAX)
		*count = UDI_X_AUDIO_CH_MAX;
	return cb;
}

/* GET, and the end of a SET: what the device says is the answer. */
static void
ctl_got(rdata_t *rd, udi_ubit8_t result)
{
	const control_t *c;
	unsigned count;
	udi_x_audio_control_cb_t *cb = ctl_job(rd, &c, &count);

	if (result == UDI_USB_OK) {
		cb->value[rd->step++] = c->usage == UDI_X_AUDIO_CU_MUTE ?
			rd->ctl[0] != 0 : ctl_volume(rd);
		if (rd->step < count) {
			usb_feature(rd, REQ_GET_CUR, c, (unsigned)cb->first_channel + rd->step,
				    ctl_got);
			return;
		}
	}
	job_done(rd, usb_status(result));
	pump(rd);
}

static void
ctl_set(rdata_t *rd, udi_ubit8_t result)
{
	const control_t *c;
	unsigned count;
	udi_x_audio_control_cb_t *cb = ctl_job(rd, &c, &count);
	udi_sbit32_t v;

	if (result != UDI_USB_OK) {
		job_done(rd, usb_status(result));
		pump(rd);
		return;
	}
	if (rd->step == count) {
		rd->step = 0;
		usb_feature(rd, REQ_GET_CUR, c, cb->first_channel, ctl_got);
		return;
	}
	v = cb->value[rd->step];
	if (c->usage == UDI_X_AUDIO_CU_MUTE)
		v = v != 0;
	else {
		v = v < c->min ? c->min : v > c->max ? c->max : v;
		v = c->min + (v - c->min + c->step / 2) / c->step * c->step;
		v = (v > c->max ? c->max : v) & 0xFFFF;
	}
	rd->ctl[0] = (udi_ubit8_t)(v & 0xFF);
	rd->ctl[1] = (udi_ubit8_t)(v >> 8);
	usb_feature(rd, REQ_SET_CUR, c, (unsigned)cb->first_channel + rd->step++, ctl_set);
}

static void
ctl_start(rdata_t *rd)
{
	udi_x_audio_control_cb_t *cb = UDI_MCB(rd->job, udi_x_audio_control_cb_t);
	int i;

	if (cb->op == UDI_X_AUDIO_CTL_SET) {
		ctl_set(rd, UDI_USB_OK);
		return;
	}
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = 0;
	usb_feature(rd, REQ_GET_CUR, &rd->control[cb->id], cb->first_channel, ctl_got);
}

/* ---- what to do next ---------------------------------------------------- */

static udi_boolean_t
job_next(rdata_t *rd)
{
	if (rd->job_n == 0)
		return FALSE;
	rd->job = rd->job_q[rd->job_head];
	rd->job_control = rd->is_control[rd->job_head];
	rd->job_head = (udi_ubit8_t)((rd->job_head + 1) % MAX_REQ);
	rd->job_n--;
	rd->step = 0;
	return TRUE;
}

static void
finish_unbind(rdata_t *rd)
{
	udi_mgmt_cb_t *cb = rd->unbind;
	int i;

	for (i = 0; i < MAX_XFERS; i++) {
		if (rd->xfer[i].cb == NULL)
			continue;
		if (rd->xfer[i].cb->data_buf != NULL)
			udi_buf_free(rd->xfer[i].cb->data_buf);
		if (rd->xfer[i].cb->pkt_buf != NULL)
			udi_buf_free(rd->xfer[i].cb->pkt_buf);
		udi_cb_free(UDI_GCB(rd->xfer[i].cb));
	}
	if (rd->ctl_cb != NULL)
		udi_cb_free(UDI_GCB(rd->ctl_cb));
	if (rd->pipe_cb != NULL)
		udi_cb_free(UDI_GCB(rd->pipe_cb));
	if (rd->intfc_cb != NULL)
		udi_cb_free(UDI_GCB(rd->intfc_cb));
	if (rd->bind_cb != NULL)
		udi_cb_free(UDI_GCB(rd->bind_cb));
	if (rd->stage != NULL)
		udi_mem_free(rd->stage);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->unbind = NULL;
	udi_debug_printf("udi_uaudio: unbound\n");
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

/* The client, the device or the management agent wants out, and no transfer is
 * under way. Everything the client still has here goes back first. */
static void
wind_up(rdata_t *rd)
{
	udi_status_t status = rd->gone ? UDI_STAT_NOT_RESPONDING : UDI_STAT_TERMINATED;
	udi_x_audio_bind_cb_t *cb = rd->child_cb;

	drain_end(rd, status);
	data_abort(rd, status);
	rd->st.failed = FALSE;
	while (rd->job != NULL || job_next(rd))
		job_done(rd, status);
	if (rd->st.open) {
		rd->st.open = FALSE;
		if (!rd->gone) {
			usb_alt(rd, 0, go_on);
			return;
		}
	}
	if (rd->gone && rd->child == CH_BOUND && !rd->gone_sent) {
		rd->gone_sent = TRUE;
		send_event(rd, UDI_X_AUDIO_EV_GONE, 0, 0, 0);
	}
	if (rd->child == CH_UNBINDING) {
		if (rd->ev_n < EVENT_CBS && !rd->lost)
			return;			/* until event_res */
		while (rd->ev_n > 0)
			udi_cb_free(UDI_GCB(rd->ev[--rd->ev_n]));
		rd->child = CH_NONE;
		rd->child_cb = NULL;
		if (!rd->lost)
			udi_x_audio_unbind_ack(cb);
		else if (cb != NULL)
			udi_cb_free(UDI_GCB(cb));
		rd->lost = FALSE;
	}
	if (rd->unbind == NULL || rd->child != CH_NONE || rd->leaving)
		return;
	rd->leaving = TRUE;
	if (rd->usb_bound)
		udi_usbdi_unbind_req(rd->bind_cb);
	else
		finish_unbind(rd);
}

static void
pump(rdata_t *rd)
{
	stream_t *st = &rd->st;

	if (rd->busy || rd->bound_cb != NULL)
		return;
	if (rd->gone || rd->child == CH_UNBINDING || rd->unbind != NULL) {
		if (halted(rd))
			wind_up(rd);
		return;
	}
	if (st->failed) {
		/* The stream stays open and can start again. */
		if (!halted(rd))
			return;
		st->failed = FALSE;
		drain_end(rd, UDI_STAT_HW_PROBLEM);
		data_abort(rd, UDI_STAT_HW_PROBLEM);
		st->ev_error = TRUE;
		ev_flush(rd);
	}
	while (rd->job != NULL || job_next(rd)) {
		if (rd->job_control) {
			ctl_start(rd);
			return;
		}
		if (!stream_job(rd))
			return;
	}
}

/* ---- descriptors -------------------------------------------------------- */

/* The descriptor at *at into d (255 bytes), and on to the next one. FALSE at
 * the end, or where the lengths make no sense. */
static udi_boolean_t
desc_next(udi_buf_t *buf, udi_size_t *at, udi_ubit8_t *d)
{
	if (*at + 2 > buf->buf_size)
		return FALSE;
	udi_buf_read(buf, *at, 2, d);
	if (d[0] < 2 || *at + d[0] > buf->buf_size)
		return FALSE;
	udi_buf_read(buf, *at, d[0], d);
	*at += d[0];
	return TRUE;
}

#define DESC_START	18		/* behind the device descriptor */

/* The nth class descriptor of the AudioControl interface. */
static udi_boolean_t
ac_desc(rdata_t *rd, unsigned nth, udi_ubit8_t *d)
{
	udi_size_t at = DESC_START;
	udi_boolean_t ours = FALSE;

	while (desc_next(rd->bind_cb->desc_buf, &at, d)) {
		if (d[1] == DESC_INTERFACE && d[0] >= 9)
			ours = d[2] == rd->ac && d[3] == 0;
		else if (ours && d[1] == DESC_CS_INTERFACE && d[0] >= 4 && nth-- == 0)
			return TRUE;
	}
	return FALSE;
}

/* Does this unit or output terminal take its input from entity id? */
static udi_boolean_t
fed_by(const udi_ubit8_t *d, udi_ubit8_t id)
{
	unsigned pins = 0, i;

	switch (d[2]) {
	case AC_OUTPUT_TERMINAL:
		return d[0] >= 9 && d[7] == id;
	case AC_FEATURE_UNIT:
		return d[0] >= 7 && d[4] == id;
	case AC_MIXER_UNIT:
	case AC_SELECTOR_UNIT:
		pins = 4;
		break;
	case AC_PROCESSING_UNIT:
	case AC_EXTENSION_UNIT:
		pins = 6;
		break;
	default:
		return FALSE;
	}
	for (i = 1; pins < d[0] && i <= d[pins] && pins + i < d[0]; i++)
		if (d[pins + i] == id)
			return TRUE;
	return FALSE;
}

/* The control with this bit in a feature unit: one for each channel if the
 * unit has that, otherwise the master control. */
static void
find_control(rdata_t *rd, const udi_ubit8_t *d, udi_ubit16_t usage)
{
	unsigned size = d[5], channels, i;
	udi_ubit8_t bit = usage == UDI_X_AUDIO_CU_MUTE ? 1 : 2;
	udi_boolean_t master;
	control_t *c;

	if (size == 0 || d[0] < 7 + size)
		return;
	for (i = 0; i < rd->n_controls; i++)
		if (rd->control[i].usage == usage)
			return;			/* from an earlier unit */
	channels = (d[0] - 7U) / size - 1;
	master = (d[6] & bit) != 0;
	for (i = 1; i <= channels && (d[6 + i * size] & bit); i++)
		;
	/* a mute for all is what a mute is for */
	if (i == 1 || (master && bit == 1)) {
		if (!master)
			return;
		i = 2;
	} else
		master = FALSE;
	c = &rd->control[rd->n_controls++];
	c->usage = usage;
	c->unit = d[3];
	c->first = master ? 0 : 1;
	c->count = (udi_ubit8_t)(i - 1);
	c->min = 0;
	c->max = c->step = 1;
}

/* From the streaming interface's terminal to an output terminal. A signal that
 * is split is followed to the first one that takes it. */
static void
follow(rdata_t *rd)
{
	/* the bits of wChannelConfig */
	static const udi_ubit8_t position[] = {
		UDI_X_AUDIO_CH_FL, UDI_X_AUDIO_CH_FR, UDI_X_AUDIO_CH_FC, UDI_X_AUDIO_CH_LFE,
		UDI_X_AUDIO_CH_RL, UDI_X_AUDIO_CH_RR, UDI_X_AUDIO_CH_FLC, UDI_X_AUDIO_CH_FRC,
		UDI_X_AUDIO_CH_RC, UDI_X_AUDIO_CH_SL, UDI_X_AUDIO_CH_SR, UDI_X_AUDIO_CH_TC
	};
	udi_ubit8_t d[255], id = rd->link;
	unsigned hop, i, n, config;

	rd->usage = UDI_X_AUDIO_TT_UNDEFINED;
	for (i = 0; ac_desc(rd, i, d); i++)
		if (d[2] == AC_INPUT_TERMINAL && d[3] == id && d[0] >= 12) {
			config = le16(d + 8);
			for (i = n = 0; i < NELEM(position) && n < UDI_X_AUDIO_CH_MAX; i++)
				if (config >> i & 1)
					rd->chmap[n++] = position[i];
			break;
		}
	for (hop = 0; hop < MAX_HOPS; hop++) {
		for (i = 0; ac_desc(rd, i, d) && !fed_by(d, id); i++)
			;
		if (!ac_desc(rd, i, d))
			return;
		if (d[2] == AC_OUTPUT_TERMINAL) {
			rd->usage = le16(d + 4);
			return;
		}
		if (d[2] == AC_FEATURE_UNIT) {
			find_control(rd, d, UDI_X_AUDIO_CU_VOLUME);
			find_control(rd, d, UDI_X_AUDIO_CU_MUTE);
		}
		id = d[3];
	}
}

/* The rates of a Type I format descriptor that fit into `most' frames. */
static void
find_rates(alt_t *a, const udi_ubit8_t *d, udi_ubit32_t most)
{
	unsigned i, n = d[7] == 0 ? 2 : d[7];
	udi_ubit32_t hz;

	for (i = 0; i < n && 8 + 3 * i + 3 <= d[0]; i++) {
		hz = le16(d + 8 + 3 * i) | (udi_ubit32_t)d[10 + 3 * i] << 16;
		if (d[7] == 0 && i == 0)
			a->rate_min = hz;
		else if (d[7] == 0) {
			a->rate_max = hz < most * 1000 ? hz : most * 1000;
			if (a->rate_min >= 1000 && a->rate_min <= a->rate_max)
				a->rates = UDI_X_AUDIO_RATE_CONT;
		} else if (hz <= most * 1000)
			a->rates |= rate_bit(hz);
	}
	a->set_rate = d[7] != 1;
}

/* The alternate settings of interface number `as' that can play. */
static void
find_alts(rdata_t *rd, udi_ubit8_t as)
{
	udi_size_t at = DESC_START;
	udi_ubit8_t d[255], format[255];
	udi_boolean_t ours = FALSE, pcm = FALSE, usable = FALSE;
	alt_t *a = rd->alt;
	udi_ubit32_t most;

	rd->n_alts = 0;
	format[0] = 0;
	while (desc_next(rd->bind_cb->desc_buf, &at, d)) {
		if (d[1] == DESC_INTERFACE && d[0] >= 9) {
			if (usable && a->rates != 0)
				rd->n_alts++;
			usable = pcm = FALSE;
			format[0] = 0;
			if (rd->n_alts == MAX_ALTS)
				return;
			a = &rd->alt[rd->n_alts];
			udi_memset(a, 0, sizeof *a);
			ours = d[2] == as && d[3] != 0 && d[5] == CLASS_AUDIO &&
			       d[6] == SUB_STREAMING && d[7] == 0;
			a->alt = d[3];
		} else if (!ours)
			continue;
		else if (d[1] == DESC_CS_INTERFACE && d[0] >= 7 && d[2] == AS_GENERAL) {
			pcm = le16(d + 5) == FORMAT_PCM;
			a->delay = d[4];
			if (rd->n_alts == 0)
				rd->link = d[3];
		} else if (d[1] == DESC_CS_INTERFACE && d[0] >= 8 && d[2] == AS_FORMAT_TYPE &&
			   d[3] == FORMAT_TYPE_I)
			udi_memcpy(format, d, d[0]);
		else if (d[1] == DESC_ENDPOINT && d[0] >= 7 && pcm && format[0] != 0 &&
			 !usable) {
			/* An asynchronous endpoint wants to say how fast it takes
			 * the samples, and the driver does not listen. */
			if ((d[2] & 0x80) || (d[3] & 3) != UDI_USB_EP_ISOC ||
			    (d[3] >> 2 & 3) == 1 || d[6] != 1)
				continue;
			a->ep = d[2];
			a->channels = format[4];
			a->sample = format[5];
			if (a->sample == 2 && format[6] == 16)
				a->format = UDI_X_AUDIO_FMT_S16;
			else if (a->sample == 3 && format[6] == 24)
				a->format = UDI_X_AUDIO_FMT_S24_3;
			else
				continue;
			if (a->channels == 0)
				continue;
			most = le16(d + 4) & 0x7FF;
			most = (most > MAX_PACKET ? MAX_PACKET : most) /
			       ((udi_ubit32_t)a->sample * a->channels);
			find_rates(a, format, most);
			usable = TRUE;
		} else if (d[1] == DESC_CS_ENDPOINT && d[0] >= 4 && d[2] == EP_GENERAL && usable) {
			if (d[3] & EP_MAX_PACKETS_ONLY)
				usable = FALSE;
			if (!(d[3] & EP_FREQUENCY))
				a->set_rate = FALSE;
		}
	}
	if (usable && a->rates != 0)
		rd->n_alts++;
}

/* NULL, or why the device cannot be used. */
static const char *
find_function(rdata_t *rd)
{
	udi_ubit8_t d[255], header[255];
	unsigned i;

	if (rd->bind_cb->desc_buf->buf_size < DESC_START)
		return "no descriptors";
	udi_buf_read(rd->bind_cb->desc_buf, 0, DESC_START, d);
	rd->vendor = le16(d + 8);
	rd->product = le16(d + 10);
	rd->release = le16(d + 12);
	if (!ac_desc(rd, 0, header) || header[2] != AC_HEADER || header[0] < 9 ||
	    le16(header + 3) != 0x0100)
		return "no Audio Class 1.0 header";
	for (i = 0; i < header[7] && 8 + i < header[0]; i++) {
		rd->as = header[8 + i];
		find_alts(rd, rd->as);
		if (rd->n_alts > 0) {
			follow(rd);
			return NULL;
		}
	}
	return "no playback format that this driver knows";
}

/* ---- bind, in the order of the functions -------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t status)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_uaudio: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, status);
}

static void bind_alloc(rdata_t *rd);

static void
usb_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->usb = UDI_GCB(cb)->channel;
	rd->bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_usbdi_bind_cb_t);
	rd->bind_cb->desc_buf = NULL;
	bind_alloc(rd);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_usbdi_xfer_cb_t *cb;
	int i;

	new_cb->context = rd;
	if (rd->intfc_cb == NULL)
		rd->intfc_cb = UDI_MCB(new_cb, udi_usbdi_intfc_cb_t);
	else if (rd->pipe_cb == NULL)
		rd->pipe_cb = UDI_MCB(new_cb, udi_usbdi_pipe_cb_t);
	else {
		cb = UDI_MCB(new_cb, udi_usbdi_xfer_cb_t);
		cb->data_buf = cb->pkt_buf = NULL;
		new_cb->initiator_context = NULL;
		if (rd->ctl_cb == NULL)
			rd->ctl_cb = cb;
		else {
			for (i = 0; rd->xfer[i].cb != NULL; i++)
				;
			rd->xfer[i].cb = cb;
			new_cb->initiator_context = &rd->xfer[i];
		}
	}
	bind_alloc(rd);
}

static void
got_stage(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->stage = mem;
	bind_alloc(rd);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	bind_alloc(rd);
}

/* What is still missing, one after the other. */
static void
bind_alloc(rdata_t *rd)
{
	udi_cb_t *gcb = UDI_GCB(rd->bound_cb);

	if (rd->intfc_cb == NULL)
		udi_cb_alloc(got_cb, gcb, CB_USB_INTFC, rd->usb);
	else if (rd->pipe_cb == NULL)
		udi_cb_alloc(got_cb, gcb, CB_USB_PIPE, rd->usb);
	else if (rd->ctl_cb == NULL || rd->xfer[MAX_XFERS - 1].cb == NULL)
		udi_cb_alloc(got_cb, gcb, CB_USB_XFER, rd->usb);
	else if (rd->stage == NULL)
		udi_mem_alloc(got_stage, gcb, STAGE_SIZE, UDI_MEM_NOZERO);
	else if (!rd->have_path)
		udi_buf_path_alloc(got_path, gcb);
	else {
		rd->bind_cb->meta_version = UDI_USBDI_VERSION;
		udi_usbdi_bind_req(rd->bind_cb);
	}
}

static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	unsigned i, most = 0;

	for (i = 0; i < rd->n_alts; i++)
		if (rd->alt[i].channels > most)
			most = rd->alt[i].channels;
	udi_debug_printf("udi_uaudio: %04x:%04x, %d formats, up to %d channels, "
			 "%d controls\n", (int)rd->vendor, (int)rd->product,
			 (int)rd->n_alts, (int)most, (int)rd->n_controls);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
	pump(rd);			/* it may have gone meanwhile */
}

/* The volume's range, from its first channel. A device that does not tell has
 * no volume then. */
static void
bind_range(rdata_t *rd, udi_ubit8_t result)
{
	static const udi_ubit8_t requests[] = { REQ_GET_MIN, REQ_GET_MAX, REQ_GET_RES };
	control_t *c = rd->control, *end = c + rd->n_controls;
	udi_sbit32_t v = ctl_volume(rd);

	if (rd->gone) {
		bind_fail(rd, "the device has gone", UDI_STAT_CANNOT_BIND);
		return;
	}
	while (c < end && c->usage != UDI_X_AUDIO_CU_VOLUME)
		c++;
	if (c == end) {
		bind_done(rd);
		return;
	}
	switch (rd->step) {
	case 1:
		c->min = v;
		break;
	case 2:
		c->max = v;
		break;
	case 3:
		c->step = v > 0 ? v : 1;
		break;
	default:
		break;
	}
	if (result != UDI_USB_OK || (rd->step == 3 && c->min >= c->max)) {
		udi_debug_printf("udi_uaudio: no volume range\n");
		*c = rd->control[--rd->n_controls];
		bind_done(rd);
		return;
	}
	if (rd->step == NELEM(requests)) {
		bind_done(rd);
		return;
	}
	usb_feature(rd, requests[rd->step++], c, 0, bind_range);
}

static void
bind_claimed(rdata_t *rd, udi_ubit8_t result)
{
	if (result != UDI_USB_OK) {
		bind_fail(rd, "the streaming interface is taken", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->step = 0;
	bind_range(rd, UDI_USB_OK);
}

static void
usb_bind_ack(udi_usbdi_bind_cb_t *cb, udi_status_t status)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	const char *why = NULL;

	rd->bind_cb = cb;
	if (status != UDI_OK || cb->desc_buf == NULL)
		why = "refused by the bus driver";
	rd->usb_bound = status == UDI_OK;
	rd->ac = cb->intfc_num;
	if (why == NULL)
		why = find_function(rd);
	if (cb->desc_buf != NULL)
		udi_buf_free(cb->desc_buf);
	cb->desc_buf = NULL;
	if (why == NULL && cb->speed != UDI_USB_SPEED_FULL)
		why = "not a full-speed device";
	if (why == NULL && (cb->max_isoc_pkts == 0 || cb->max_xfer < MAX_PACKET))
		why = "no isochronous transfers on this host controller";
	if (why != NULL) {
		bind_fail(rd, why, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->max_pkts = MAX_PKTS;
	while (rd->max_pkts > cb->max_isoc_pkts || rd->max_pkts * MAX_PACKET > cb->max_xfer)
		rd->max_pkts /= 2;
	usb_start(rd, bind_claimed);
	rd->intfc_cb->op = UDI_USBDI_INTFC_CLAIM;
	rd->intfc_cb->flags = 0;
	rd->intfc_cb->intfc_num = rd->as;
	udi_usbdi_intfc_req(rd->intfc_cb);
}

/* ---- the other udi_usbdi operations ------------------------------------- */

static void
usb_unbind_ack(udi_usbdi_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->bind_cb = cb;
	rd->usb_bound = FALSE;
	finish_unbind(rd);
}

static void
usb_intfc_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t status)
{
	(void)status;			/* cb->result has the details */
	usb_done(UDI_GCB(cb)->context, cb->result);
}

static void
usb_xfer_ack(udi_usbdi_xfer_cb_t *cb, udi_status_t status)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	xfer_t *x = UDI_GCB(cb)->initiator_context;

	(void)status;
	if (x != NULL)
		iso_ack(rd, x, cb);
	else
		ctl_ack(rd, cb);
}

static void
usb_pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t status)
{
	(void)status;
	usb_done(UDI_GCB(cb)->context, cb->result);
}

static void
usb_event_ind(udi_usbdi_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_boolean_t detached = cb->event == UDI_USBDI_EV_DETACHED;

	udi_usbdi_event_res(cb);
	if (!detached)
		return;
	udi_debug_printf("udi_uaudio: the device has gone\n");
	rd->gone = TRUE;
	pump(rd);
}

/* ---- udi_x_audio provider ----------------------------------------------- */

static rdata_t *
rdata_of(udi_cb_t *gcb)
{
	return ((chan_t *)gcb->context)->rdata;
}

/*
 * The client has gone without an unbind request: its end of the channel is
 * closed, or the management agent, which always unbinds children first, has
 * come to this driver. The stream ends as in an unbind.
 */
static void
child_lost(rdata_t *rd)
{
	if (rd->child == CH_NONE || rd->lost)
		return;
	rd->lost = TRUE;
	if (rd->child == CH_BOUND)
		rd->child = CH_UNBINDING;
}

static void
audio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));

	if (cb->event == UDI_CHANNEL_CLOSED && rd->child != CH_NONE &&
	    UDI_GCB(cb)->channel == rd->child_chan) {
		child_lost(rd);
		pump(rd);
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = rdata_of(gcb);
	udi_x_audio_bind_cb_t *cb = rd->child_cb;

	new_cb->context = gcb->context;
	rd->ev[rd->ev_n++] = UDI_MCB(new_cb, udi_x_audio_event_cb_t);
	if (rd->ev_n < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_AUDIO_EVENT, gcb->channel);
		return;
	}
	if (rd->lost) {
		rd->child = CH_UNBINDING;
		pump(rd);
		return;
	}
	rd->child = CH_BOUND;
	rd->child_cb = NULL;
	cb->max_req = MAX_REQ;
	cb->n_ind = EVENT_CBS;
	cb->instance_flags = UDI_X_INST_REMOVABLE;
	cb->function_id = (udi_ubit32_t)rd->vendor << 16 | rd->product;
	cb->function_rev = rd->release;
	cb->subsystem_id = 0;
	cb->n_endpoints = cb->n_terminals = 1;
	cb->n_controls = rd->n_controls;
	cb->flags = 0;
	cb->bus_type = UDI_X_AUDIO_BUS_USB;
	cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
	udi_x_audio_bind_ack(cb, UDI_OK);
	pump(rd);			/* GONE, if it has gone meanwhile */
}

static void
audio_bind_req(udi_x_audio_bind_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_ubit16_t version = cb->meta_version;

	cb->meta_version = UDI_X_AUDIO_VERSION;
	if (rd->bound_cb != NULL || rd->gone || rd->unbind != NULL || rd->child != CH_NONE) {
		udi_x_audio_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (version != UDI_X_AUDIO_VERSION) {
		udi_x_audio_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	rd->child = CH_BINDING;
	rd->child_chan = UDI_GCB(cb)->channel;
	rd->child_cb = cb;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_AUDIO_EVENT, UDI_GCB(cb)->channel);
}

static void
audio_unbind_req(udi_x_audio_bind_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));

	if (rd->child != CH_BOUND) {
		/* a client whose bind was refused may send this too */
		udi_x_audio_unbind_ack(cb);
		return;
	}
	rd->child = CH_UNBINDING;
	rd->child_cb = cb;
	pump(rd);
}

/* What every request gets when the device or the client is on its way out. */
static udi_status_t
request_status(rdata_t *rd)
{
	return rd->gone ? UDI_STAT_NOT_RESPONDING :
	       rd->child != CH_BOUND ? UDI_STAT_TERMINATED : UDI_OK;
}

/* The interface has one set of formats, channels and rates for an endpoint, a
 * device one for each alternate setting. This is their union: OPEN refuses the
 * combinations that do not exist. */
static void
endpoint_req(udi_x_audio_endpoint_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_status_t status = request_status(rd);
	const alt_t *a = rd->alt;
	int i;

	if (status == UDI_OK && cb->id != 0)
		status = UDI_STAT_NOT_UNDERSTOOD;
	if (status != UDI_OK) {
		udi_x_audio_endpoint_ack(cb, status);
		return;
	}
	cb->direction = UDI_X_AUDIO_DIR_PLAYBACK;
	cb->excl_group = 0;
	cb->formats = cb->rates = cb->rate_min = cb->rate_max = 0;
	cb->valid_bits_max = 0;
	cb->channels_min = 255;
	cb->channels_max = 0;
	for (i = 0; i < rd->n_alts; i++, a++) {
		cb->formats |= 1UL << a->format;
		cb->rates |= a->rates;
		if (a->channels < cb->channels_min)
			cb->channels_min = a->channels;
		if (a->channels > cb->channels_max)
			cb->channels_max = a->channels;
		if (!(a->rates & UDI_X_AUDIO_RATE_CONT))
			continue;
		if (cb->rate_max == 0 || a->rate_min < cb->rate_min)
			cb->rate_min = a->rate_min;
		if (a->rate_max > cb->rate_max)
			cb->rate_max = a->rate_max;
	}
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->chmap[i] = i < cb->channels_max ? rd->chmap[i] : UDI_X_AUDIO_CH_NONE;
	cb->n_fmtsets = 0;
	cb->terminals = 1;
	cb->period_min = PERIOD_MIN;
	cb->period_max = PERIOD_MAX;
	cb->period_align = 1;
	cb->periods_max = MAX_REQ;
	cb->ep_flags = 0;
	cb->hw_delay = cb->ext_delay_ns = 0;	/* OPEN knows better */
	cb->clock_domain = UDI_X_AUDIO_CLK_OWN;
	cb->clock_flags = 0;
	udi_x_audio_endpoint_ack(cb, UDI_OK);
}

static void
terminal_req(udi_x_audio_terminal_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_status_t status = request_status(rd);

	if (status == UDI_OK && cb->id != 0)
		status = UDI_STAT_NOT_UNDERSTOOD;
	if (status == UDI_OK) {
		cb->direction = UDI_X_AUDIO_DIR_PLAYBACK;
		cb->location = UDI_X_AUDIO_LOC_EXTERNAL;
		cb->usage = rd->usage;
		cb->flags = UDI_X_AUDIO_TF_PRESENT;
		cb->sequence = 0;
		cb->color = 0xFFFFFFFFUL;
		cb->jack_control = UDI_X_AUDIO_NONE;
		cb->group = 0;
		cb->endpoints = 1;
		cb->sink_id = 0;
	}
	udi_x_audio_terminal_ack(cb, status);
}

static void
control_info(const control_t *c, udi_x_audio_control_cb_t *cb)
{
	int i;

	cb->usage = c->usage;
	cb->target_kind = UDI_X_AUDIO_TGT_TERMINAL;
	cb->target = 0;
	cb->type = c->usage == UDI_X_AUDIO_CU_MUTE ? UDI_X_AUDIO_CT_BOOL : UDI_X_AUDIO_CT_DB;
	cb->flags = UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_WRITE;
	if (c->first != 0)
		cb->flags |= UDI_X_AUDIO_CF_PER_CHANNEL;
	cb->n_values = c->count;
	cb->min = c->min;
	cb->max = c->max;
	cb->step = c->step;
	cb->label_msg = cb->reserved = 0;
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = 0;
}

static void
job_queue(rdata_t *rd, udi_cb_t *gcb, udi_boolean_t control)
{
	unsigned i = (unsigned)(rd->job_head + rd->job_n) % MAX_REQ;

	rd->job_q[i] = gcb;
	rd->is_control[i] = control;
	rd->job_n++;
	pump(rd);
}

static void
control_req(udi_x_audio_control_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_status_t status = request_status(rd);

	if (status != UDI_OK)
		;
	else if (cb->op > UDI_X_AUDIO_CTL_SET)
		status = UDI_STAT_NOT_SUPPORTED;
	else if (cb->id >= rd->n_controls || (cb->op != UDI_X_AUDIO_CTL_INFO &&
					      cb->first_channel >= rd->control[cb->id].count))
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->op == UDI_X_AUDIO_CTL_INFO)
		control_info(&rd->control[cb->id], cb);
	else if (rd->job_n == MAX_REQ)
		status = UDI_STAT_BUSY;
	else {
		job_queue(rd, UDI_GCB(cb), TRUE);
		return;
	}
	udi_x_audio_control_ack(cb, status);
}

static void
stream_req(udi_x_audio_stream_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_status_t status = request_status(rd);

	if (status == UDI_OK && rd->job_n == MAX_REQ)
		status = UDI_STAT_BUSY;
	if (status == UDI_OK)
		job_queue(rd, UDI_GCB(cb), FALSE);
	else
		stream_ack(rd, cb, status);
}

static void
data_req(udi_x_audio_data_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	stream_t *st = &rd->st;
	udi_size_t len = cb->buf != NULL ? cb->buf->buf_size : 0, full;
	udi_status_t status = request_status(rd);
	unsigned i;

	if (status != UDI_OK)
		;
	else if (cb->stream != 0 || !st->open || cb->dir != UDI_X_AUDIO_DIR_PLAYBACK)
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (st->draining != NULL)
		status = UDI_STAT_INVALID_STATE;
	else {
		full = (udi_size_t)st->frames * st->bytes;
		if ((cb->flags & UDI_X_AUDIO_DF_LAST) ? len > full || len % st->bytes != 0 :
		    len != full)
			status = UDI_STAT_NOT_UNDERSTOOD;
		else if (st->q_n == MAX_REQ)
			status = UDI_STAT_BUSY;
	}
	if (status != UDI_OK) {
		data_ack(rd, cb, status, 0, FALSE);
		return;
	}
	i = (unsigned)(st->q_head + st->q_n) % MAX_REQ;
	st->q[i] = cb;
	st->gap[i] = FALSE;
	st->q_n++;
}

static void
event_res(udi_x_audio_event_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));

	udi_assert(rd->ev_n < EVENT_CBS);
	rd->ev[rd->ev_n++] = cb;
	if (rd->child == CH_UNBINDING)
		pump(rd);
	else
		ev_flush(rd);
}

/* ---- management --------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
attr_word(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t value)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, value);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

#define ATTRS		5

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char id[12];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (rd->bound_cb != NULL || rd->n_alts == 0 || rd->gone || rd->unbind != NULL)
			break;
		attr_word(&a[0], "audio_bus_type", UDI_X_AUDIO_BUS_USB);
		attr_word(&a[1], "audio_function_id",
			  (udi_ubit32_t)rd->vendor << 16 | rd->product);
		attr_word(&a[2], "audio_locator", rd->ac);
		udi_snprintf(id, sizeof id, "%04x:%04x", (unsigned)rd->vendor,
			     (unsigned)rd->product);
		attr_string(&a[3], "identifier", id);
		attr_string(&a[4], "address_locator", "0");
		cb->attr_valid_length = ATTRS;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_AUDIO);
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
	switch (op) {
	case UDI_DMGMT_UNBIND:
		if (rd->bind_cb == NULL || rd->unbind != NULL)
			break;
		rd->unbind = cb;
		child_lost(rd);
		pump(rd);
		return;
	case UDI_DMGMT_PREPARE_TO_SUSPEND:
	case UDI_DMGMT_SUSPEND:
		udi_devmgmt_ack(cb, 0, UDI_STAT_NOT_SUPPORTED);
		return;
	default:
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_usbdi_client_ops_t usb_ops = {
	usb_channel_event_ind, usb_bind_ack, usb_unbind_ack, usb_intfc_ack, usb_xfer_ack,
	usb_pipe_ack, usb_event_ind
};
static udi_x_audio_provider_ops_t audio_ops = {
	audio_channel_event_ind, audio_bind_req, audio_unbind_req, endpoint_req,
	terminal_req, control_req, stream_req, data_req, event_res
};

static const udi_ubit8_t op_flags[9] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, ATTRS, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_USB, META_USB, UDI_USBDI_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&usb_ops, op_flags },
	{ OPS_AUDIO, META_AUDIO, UDI_X_AUDIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&audio_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_USB_BIND, META_USB, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL },
	{ CB_USB_INTFC, META_USB, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL },
	{ CB_USB_XFER, META_USB, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL },
	{ CB_USB_PIPE, META_USB, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL },
	{ CB_AUDIO_EVENT, META_AUDIO, UDI_X_AUDIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
