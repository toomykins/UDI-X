/* SPDX-License-Identifier: BSD-3-Clause */
/* USB driver for the Paz00 RT3070. The default build only loads its firmware
 * and leaves the radio off; RT_STATION sends and receives. */
#define UDI_VERSION 0x101
#define UDI_USBDI_VERSION 0x091
#define UDI_X_WLAN_VERSION 0x091
#include <udi.h>
#include <udi_usbdi.h>
#include <udi_x_wlan.h>
#include "boot.h"
#ifdef RT_STATION
#include "frames.h"
#endif

#define TX_LINE 32
#define USB_LIMIT 5000	/* ms, as USBD_DEFAULT_TIMEOUT and RUN_TX_TIMEOUT in OpenBSD */
struct radio {
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	udi_usbdi_bind_cb_t *parent;
	udi_usbdi_xfer_cb_t *x;
	udi_x_wlan_bind_cb_t *binding, *closing;
	udi_x_wlan_event_cb_t *notice;
	udi_x_wlan_ctrl_cb_t *tuning;
	unsigned fault;
	udi_mgmt_cb_t *unbinding;
	struct rt_boot *b;
	udi_buf_path_t path;
#ifdef RT_STATION
	udi_usbdi_xfer_cb_t *bulk;
	udi_usbdi_pipe_cb_t *pipe;
	udi_x_wlan_rx_cb_t *rx;
	udi_x_wlan_tx_cb_t *tx;
	unsigned in, out, online, switching, aborting, delivering, reading;
	udi_ubit8_t *input, *output;
#endif
	unsigned attached, bound, gone, notified, warned;
#if defined(RT_STATION) && !defined(RT_LISTEN)
	unsigned sent, heard;
	/* The frame being sent: its packet number and how often its report
	 * was asked for; mute counts reports that never came. */
	unsigned number, asked, mute;
	unsigned stale;		/* 1718 may hold reports that nobody asked for */
	unsigned refused;	/* log lines on frames not passed on */
	/* Frames wait for the one being sent and for settings; a setting
	 * waits for the frame being sent. */
	udi_x_wlan_tx_cb_t *line[TX_LINE];
	unsigned first, waiting;
	/* Endpoints cleared so far, and the removal is told to the client. */
	unsigned clearing, told;
	udi_x_wlan_ctrl_cb_t *later;
	/* Endpoints that wait to be cleared (1 bulk IN, 2 bulk OUT), the
	 * request for that is under way, and change() waits for it; failed
	 * transfers in a row. */
	unsigned halted, healing, postponed, bad_in, bad_out;
	/* A start or stop failed half way, so the MAC may be on; how often the
	 * end of the client has tried to stop it. */
	unsigned half, stops;
	/* Only with RT_WATCH: a look at the chip is under way. */
	unsigned looking;
#ifdef RT_WATCH
	/* The client has a network; when the last look was and when a frame
	 * came last; failed transfers since the start. */
	unsigned joined, looked, heard_at, failures;
#endif
#endif
#ifdef RT_LISTEN
	unsigned posted, done, bytes, dropped, told, shown;
#endif
};

static void finish(struct radio *r, udi_status_t st)
{
	udi_channel_event_cb_t *ev = r->event;
	r->event = NULL;
	udi_channel_event_complete(ev, st);
}

static void path_ready(udi_cb_t *cb, udi_buf_path_t path)
{
	struct radio *r = cb->context;
	r->path = path;
	finish(r, UDI_OK);
}

#ifdef RT_STATION
/* 2 ms apart: longer than 31 repeats at the lowest rate take. */
#define REPORT_TRIES 200
#include "queues.h"
#endif
static void allocated(udi_cb_t *cb, udi_cb_t *work)
{
	struct radio *r = cb->context;
	r->x = UDI_MCB(work, udi_usbdi_xfer_cb_t);
#ifdef RT_STATION
	udi_cb_alloc(bulk_allocated, cb, 2, cb->channel);
#else
	udi_buf_path_alloc(path_ready, cb);
#endif
}

#ifdef RT_STATION
static void open_pipes(udi_cb_t *cb, udi_cb_t *work)
{
	udi_usbdi_intfc_cb_t *i = UDI_MCB(work, udi_usbdi_intfc_cb_t);
	(void)cb;
	i->op = UDI_USBDI_INTFC_OPEN;
	i->flags = i->intfc_num = i->alt_setting = i->bandwidth = 0;
	udi_usbdi_intfc_req(i);
}
#endif
static void bound(udi_usbdi_bind_cb_t *cb, udi_status_t st)
{
	struct radio *r = UDI_GCB(cb)->context;
	udi_ubit8_t d[18];
	int valid = 0;
	if (cb->desc_buf && cb->desc_buf->buf_size >= sizeof d) {
		udi_buf_read(cb->desc_buf, 0, sizeof d, d);
		valid = d[0] == 18 && d[1] == 1 && d[8] == 0xb0 &&
		        d[9] == 13 && d[10] == 0x1b && d[11] == 0x87;
	}
#ifdef RT_STATION
	valid = valid && cb->max_xfer >= USB_ROOM && cb->max_req != 1 && pipes(r, cb->desc_buf);
#endif
	if (cb->desc_buf)
		udi_buf_free(cb->desc_buf);
	cb->desc_buf = NULL;
	if (st != UDI_OK) {
		finish(r, st);
		return;
	}
	r->attached = 1;
	if (!valid || cb->intfc_num || cb->alt_setting ||
	    cb->speed != UDI_USB_SPEED_HIGH || cb->max_ctrl < 512)
		udi_usbdi_unbind_req(cb);
	else
#ifdef RT_STATION
		udi_cb_alloc(open_pipes, UDI_GCB(cb), 7, UDI_GCB(cb)->channel);
#else
		udi_cb_alloc(allocated, UDI_GCB(cb), 2, UDI_GCB(cb)->channel);
#endif
}

static void bus_event(udi_channel_event_cb_t *ev)
{
	struct radio *r = UDI_GCB(ev)->context;
	if (ev->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(ev, UDI_OK);
		return;
	}
	r->event = ev;
	r->parent = UDI_MCB(ev->params.parent_bound.bind_cb, udi_usbdi_bind_cb_t);
	r->parent->meta_version = UDI_USBDI_VERSION;
	udi_usbdi_bind_req(r->parent);
}

static void close_client(udi_x_wlan_bind_cb_t *cb)
{
	struct radio *r = UDI_GCB(cb)->context;
	if (r->notified || r->tuning) {
		r->closing = cb;
		return;
	}
#ifdef RT_STATION
	r->closing = cb;
	send_next(r);
	if (r->tx || r->aborting || r->switching || r->delivering)
		return;
#ifndef RT_LISTEN
	if (r->healing || r->looking)
		return;
#endif
#ifndef RT_LISTEN
	if ((r->online || r->half) && !r->gone && r->stops < 2) {
		++r->stops;
		change(r);
		return;
	}
	r->stops = r->half = 0;
#else
	if (r->online && !r->gone) {
		change(r);
		return;
	}
#endif
	if (r->reading)
		return;
	udi_cb_free(UDI_GCB(r->rx));
	r->rx = NULL;
#endif
	if (r->notice)
		udi_cb_free(UDI_GCB(r->notice));
	r->notice = NULL;
	udi_mem_free(r->b);
	r->b = NULL;
	r->closing = NULL;
	r->bound = 0;
	udi_x_wlan_unbind_ack(cb);
}

#if defined(RT_STATION) && !defined(RT_LISTEN)
/* The adapter is gone, or a transfer failed and the client has to start the
 * radio again. */
static void tell(struct radio *r)
{
	if (!r->bound || r->closing || r->notified)
		return;
	r->notified = 1;
	r->told = r->gone;
	r->notice->event = r->gone ? UDI_X_WLAN_EV_GONE : UDI_X_WLAN_EV_RADIO;
	r->notice->flags = r->gone ? 0 : UDI_X_WLAN_EVF_STATE_LOST;
	udi_x_wlan_event_ind(r->notice);
}
static void trouble(struct radio *r, const char *what, udi_status_t st,
                    unsigned result, unsigned actual)
{
	if (r->fault || r->gone)
		return;
	r->fault = 1;
	udi_debug_printf("rt3070: %s failed: status %d usb %d bytes %d\n",
	                 what, (int)st, (int)result, (int)actual);
	tell(r);
}
#endif

static void notice_back(udi_x_wlan_event_cb_t *cb)
{
	struct radio *r = UDI_GCB(cb)->context;
	r->notified = 0;
#if defined(RT_STATION) && !defined(RT_LISTEN)
	if (r->gone && !r->told && !r->closing) {
		tell(r);
		return;
	}
#endif
	if (r->closing)
		close_client(r->closing);
}

static void detach(udi_usbdi_event_cb_t *cb)
{
	struct radio *r = UDI_GCB(cb)->context;
	if (cb->event == UDI_USBDI_EV_DETACHED && !r->gone) {
		r->gone = 1;
#if defined(RT_STATION) && !defined(RT_LISTEN)
		tell(r);
#else
		if (r->bound) {
			r->notified = 1;
			r->notice->event = UDI_X_WLAN_EV_GONE;
			udi_x_wlan_event_ind(r->notice);
		}
#endif
	}
	udi_usbdi_event_res(cb);
}

static void answer(struct radio *r, udi_status_t st)
{
	udi_x_wlan_bind_cb_t *cb = r->binding;
#ifdef RT_WATCH
	if (r->looking) {
		udi_x_wlan_ctrl_cb_t *c = r->later;
		r->looking = 0;
		r->later = NULL;
		if (st != UDI_OK)
			udi_debug_printf("rt3070: watch: not readable\n");
		if (c)
			control(c);
		send_next(r);
		resume_io(r);
		return;
	}
#endif
#ifdef RT_STATION
	if (r->switching || r->closing) {
#ifndef RT_LISTEN
		if (r->switching)
			r->half = st != UDI_OK;
#endif
		r->switching = 0;
		r->online = st == UDI_OK && !r->gone && r->b->running == 1;
		if (!r->tuning) {
			close_client(r->closing);
			return;
		}
	}
#endif
	if (r->tuning) {
		udi_x_wlan_ctrl_cb_t *t = r->tuning;
		r->tuning = NULL;
#if defined(RT_STATION) && !defined(RT_LISTEN)
		if (t->op == UDI_X_WLAN_CTRL_RADIO)
			r->fault = st != UDI_OK; /* off also ends a failure */
		else if (st != UDI_OK)
			trouble(r, "a setting", st, 0, t->op);
#else
		if (st != UDI_OK)
			r->fault = 1;
#endif
		udi_x_wlan_ctrl_ack(t, r->gone ? UDI_STAT_NOT_RESPONDING :
		                    r->closing ? UDI_STAT_TERMINATED : st);
#ifdef RT_STATION
		send_next(r);
		post(r);
#endif
		if (r->closing)
			close_client(r->closing);
		return;
	}
	r->binding = NULL;
	if (r->gone)
		st = UDI_STAT_NOT_RESPONDING;
	if (st == UDI_OK) {

		cb->max_req = cb->n_ind = cb->n_vifs = 1;
		cb->instance_flags = UDI_X_INST_REMOVABLE;
		cb->ext = NULL;
		cb->vendor_id = 0x0db0;
		cb->device_id = 0x871b;
		cb->hw_rev = 0x30700201u;
		cb->n_tx_chains = 1;
		cb->n_rx_chains = r->b->eeprom[52] & 15;
		cb->bands = UDI_X_WLAN_BAND_2GHZ;
#ifdef RT_STATION
		cb->n_ind = 2;
		/* The firmware staging area is idle after the last bootstrap request. */
		r->b->image = NULL;
		r->input = (udi_ubit8_t *)(r->b + 1);
		r->output = r->input + USB_ROOM;
		cb->max_frame = MAX_MPDU;
#ifdef RT_LISTEN
		cb->modes = cb->tx_queues = 0;
#else
		cb->modes = UDI_X_WLAN_MODE_STA;
		cb->tx_queues = 1;
#endif
		cb->rates_2ghz = 4095;
		cb->chan_2ghz = 0x3ffe;
		cb->caps = UDI_X_WLAN_CAP_SHORT_SLOT | UDI_X_WLAN_CAP_SHORT_PREAMBLE;
#else
		cb->modes = cb->tx_queues = 0;
#endif
		udi_memcpy(cb->mac_addr, r->b->eeprom+4, 6);
		r->bound = 1;
	} else if (r->notice) {
#ifdef RT_STATION
		if (r->rx) udi_cb_free(UDI_GCB(r->rx));
		r->rx = NULL;
#endif
		udi_cb_free(UDI_GCB(r->notice));
		r->notice = NULL;
	}
	if (st != UDI_OK && r->b) {
		udi_mem_free(r->b);
		r->b = NULL;
		r->fault = 1;
	}
	udi_x_wlan_bind_ack(cb, st);
}

static void drive(struct radio *, int);

static void elapsed(udi_cb_t *cb)
{
	struct radio *r = cb->context;
	drive(r, rt_complete(r->b, 1, 0));
}

static void buffered(udi_cb_t *cb, udi_buf_t *buf)
{
	struct radio *r = cb->context;
	if (r->gone) {
		udi_buf_free(buf);
		answer(r, UDI_STAT_NOT_RESPONDING);
		return;
	}
	r->x->data_buf = buf;
	udi_usbdi_xfer_req(r->x);
}

static void drive(struct radio *r, int result)
{
	struct rt_boot *b = r->b;
	udi_usbdi_xfer_cb_t *x = r->x;
	if (result == RT_FAILED || r->gone) {
		answer(r, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (result == RT_READY) {
		answer(r, UDI_OK);
		return;
	}
	if (result == RT_WAIT) {
		udi_time_t t;
		t.seconds = 0;
		t.nanoseconds = b->delay_ms * 1000000u;
		udi_timer_start(elapsed, UDI_GCB(x), t);
		return;
	}
	x->flags = UDI_USBDI_XFER_SETUP |
	           (b->input ? UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK : 0);
	x->ep_addr = x->actual = x->result = x->n_pkts = x->frame = 0;
	x->data_buf = x->pkt_buf = NULL;
	x->length = b->length;
	x->timeout_ms = USB_LIMIT;
	x->setup[0] = b->input ? 0xc0 : 0x40;
	x->setup[1] = b->request;
	x->setup[2] = b->value;
	x->setup[3] = b->value >> 8;
	x->setup[4] = b->index & 255;
	x->setup[5] = b->index >> 8;
	x->setup[6] = b->length & 255;
	x->setup[7] = b->length >> 8;
	if (!b->input && b->length)
		udi_buf_write(buffered, UDI_GCB(x), b->data, b->length, NULL,
		              0, 0, r->path);
	else
		udi_usbdi_xfer_req(x);
}

#ifdef RT_WATCH
/* No address in it. */
static void watch_log(struct radio *r)
{
	struct rt_boot *b = r->b;
	const unsigned *s = b->stat;
	if (r->joined && b->stats == RT_COUNTERS) {
		udi_debug_printf("rt3070: watch: last frame %d s ago, %d transfers failed, dropped %x %x %x\n",
		                 (int)(seconds() - r->heard_at), (int)r->failures, s[0], s[1], s[2]);
		udi_debug_printf("rt3070: watch: 1200 %x 0438 %x 02a0 %x 0208 %x 1004 %x 1328 %x 0228 %x 1114 %x 111c %x 1400 %x\n",
		                 s[6], s[7], s[8], s[9], s[10], s[11], s[12], s[13], s[14], s[15]);
	}
	if (b->looked) {
		if (r->joined)
			udi_debug_printf("rt3070: watch: bbp 66 %x 68 %x rf 7 %x\n",
			                 b->chip[0], b->chip[1], b->chip[2]);
		b->looked = 0;
		/* The first change of the channel after a link logs too. */
		if (!r->looking)
			r->joined = 0;
	}
}
#endif

static void completed(udi_usbdi_xfer_cb_t *x, udi_status_t st)
{
	struct radio *r = UDI_GCB(x)->context;
	struct rt_boot *b = r->b;
	unsigned index = b ? b->index : 0, request = b ? b->request : 0;
	unsigned command = b ? b->command : 0;
	int ok, i;
#ifdef RT_STATION
	if (x == r->bulk) {
		got_bulk(r,x,st);
		return;
	}
#ifndef RT_LISTEN
	if (r->tx) {
		udi_ubit8_t d[4] = {0, 0, 0, 0};
		unsigned report;
		ok = st == UDI_OK && !x->result && x->actual == x->length;
		if (ok && !x->ep_addr && x->data_buf && x->data_buf->buf_size >= 4)
			udi_buf_read(x->data_buf, 0, 4, d);
		report = d[0] | d[1] << 8 | (unsigned)d[2] << 16 | (unsigned)d[3] << 24;
		if (x->data_buf) udi_buf_free(x->data_buf);
		x->data_buf = NULL;
		if (ok && x->ep_addr)
			r->bad_out = 0;
		if (ok && x->ep_addr && !(r->tx->flags & UDI_X_WLAN_TX_NO_ACK) &&
		    !r->gone && r->mute < 3) {
			ask_report(r);
			return;
		}
		if (ok && !x->ep_addr && !got_report(r, report))
			return;
		if (!ok && x->ep_addr)
			failed(r, "sending", x, st);
		else if (!ok && !lost(x, st)) {
			/* What became of the frame stays unknown. */
			udi_debug_printf("rt3070: a report failed, going on: status %d usb %d bytes %d\n",
			                 (int)st, (int)x->result, (int)x->actual);
			++r->mute;
			ok = 1;
		} else if (!ok)
			trouble(r, "a report", st, x->result, x->actual);
		tx_done(r,ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
		return;
	}
#endif
#endif
	/* rt_complete judges a short answer. */
	ok = st == UDI_OK && !x->result && x->actual <= b->length;
	if (ok && b->input) {
		ok = x->data_buf && x->data_buf->buf_size >= x->actual;
		if (ok)
			udi_buf_read(x->data_buf, 0, x->actual, b->data);
	}
	if (x->data_buf)
		udi_buf_free(x->data_buf);
	x->data_buf = NULL;
	i = rt_complete(b, ok, x->actual);
#ifdef RT_WATCH
	watch_log(r);
#endif
#if defined(RT_STATION) && !defined(RT_LISTEN)
	if (b->stats == RT_COUNTERS) {
		const unsigned *s = b->stat;
		b->stats = 0;
		/* only channels on which this station sent or stayed */
		if (r->sent || r->heard > 20)
			udi_debug_printf("rt3070: %d sent %d ok %d again %d failed %d power %d, heard %d err %x\n",
			                 (int)b->freq, (int)r->sent, (int)(s[4] & 65535), (int)(s[4] >> 16),
			                 (int)(s[3] & 65535), (int)b->power, (int)r->heard, s[0]);
		r->sent = r->heard = 0;
	}
#endif
#ifdef RT_LISTEN
	if (b->stats == RT_COUNTERS) {
		const unsigned *s = b->stat;
		b->stats = 0;
		udi_debug_printf("rt3070: %d %d err %x cca %x dup %x queue %x idle %x busy %x usb %d/%d %d drop %d\n",
		                 (int)b->scan, (int)b->freq, s[0], s[1], s[2], s[3], s[4], s[5],
		                 (int)r->done, (int)r->posted, (int)r->bytes, (int)r->dropped);
		if (r->shown != b->scan) {
			udi_debug_printf("rt3070: scan %d 02a0 %08x 1004 %08x 1328 %08x 1400 %08x 0208 %08x\n",
			                 (int)b->scan, s[6], s[7], s[8], s[9], s[10]);
			udi_debug_printf("rt3070: scan %d 0400 %08x 0408 %08x 040c %08x 1018 %08x 02a4 %08x\n",
			                 (int)b->scan, s[11], s[12], s[13], s[14], s[15]);
			r->shown = b->scan;
			r->told = 0;
		}
		r->posted = r->done = r->bytes = r->dropped = 0;
	}
#endif
	/* The state before the first write, then only what stopped it. Station
	 * address and EEPROM contents stay out of the log. */
	if (b->differs && r->warned < 40)
		++r->warned;
	else
		b->differs = 0;
	if (i == RT_FAILED || b->differs || (b->at <= 6 && !b->offset))
		udi_debug_printf("rt3070: step %d part %d cmd %06x reg %04x read %08x want %08x bytes %d%s\n",
		                 (int)b->at, (int)b->part,
		                 index == 0x500 || index == 0x101c ? command : 0,
		                 index, request == 9 ||
		                 (index >= 0x590 && index <= 0x59c) ? 0 : b->seen, b->want,
		                 (int)x->actual, i == RT_FAILED ? " STOPPED" :
		                 b->differs ? " DIFFERS" : "");
	drive(r, i);
}

static void firmware(udi_x_wlan_fw_cb_t *cb, udi_status_t st)
{
	struct radio *r = UDI_GCB(cb)->context;
	unsigned char *p = (unsigned char *)(r->b + 1);
	int ok = st == UDI_OK && cb->image && cb->image->buf_size == 8192;
	if (ok)
		udi_buf_read(cb->image, 0, 8192, p);
	if (cb->image)
		udi_buf_free(cb->image);
	cb->image = NULL;
	udi_cb_free(UDI_GCB(cb));
	drive(r, ok ? rt_begin(r->b, p, 8192) : RT_FAILED);
}

static void fw_alloc(udi_cb_t *cb, udi_cb_t *work)
{
	udi_x_wlan_fw_cb_t *f = UDI_MCB(work, udi_x_wlan_fw_cb_t);
	(void)cb;
	udi_strcpy((char *)f->name, "rt2870.bin");
	f->image = NULL;
	f->max_len = 8192;
	udi_x_wlan_fw_req(f);
}

#ifdef RT_STATION
static void rx_alloc(udi_cb_t *cb, udi_cb_t *work)
{
	struct radio *r = cb->context;
	r->rx = UDI_MCB(work, udi_x_wlan_rx_cb_t);
	udi_cb_alloc(fw_alloc, cb, 3, cb->channel);
}
#endif
static void event_alloc(udi_cb_t *cb, udi_cb_t *work)
{
	struct radio *r = cb->context;
	r->notice = UDI_MCB(work, udi_x_wlan_event_cb_t);
#ifdef RT_STATION
	udi_cb_alloc(rx_alloc, cb, 5, cb->channel);
#else
	udi_cb_alloc(fw_alloc, cb, 3, cb->channel);
#endif
}

static void memory(udi_cb_t *cb, void *p)
{
	struct radio *r = cb->context;
	r->b = p;
	if (p)
		udi_cb_alloc(event_alloc, cb, 4, cb->channel);
	else
		answer(r, UDI_STAT_RESOURCE_UNAVAIL);
}

static void bind_client(udi_x_wlan_bind_cb_t *cb)
{
	struct radio *r = UDI_GCB(cb)->context;
	if (cb->meta_version != UDI_X_WLAN_VERSION) {
		cb->meta_version = UDI_X_WLAN_VERSION;
		udi_x_wlan_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
	} else if (r->binding || r->bound || r->gone || r->fault || r->unbinding)
		udi_x_wlan_bind_ack(cb, UDI_STAT_CANNOT_BIND);
	else {
		r->binding = cb;
		udi_mem_alloc(memory, UDI_GCB(cb), sizeof(struct rt_boot)+8192, 0);
	}
}

#ifndef RT_STATION
static void control(udi_x_wlan_ctrl_cb_t *cb)
{
	struct radio *r = UDI_GCB(cb)->context;
	unsigned f = cb->chan.freq;
	if (!r->bound || r->gone || r->fault)
		udi_x_wlan_ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
	else if (r->tuning || r->closing)
		udi_x_wlan_ctrl_ack(cb, UDI_STAT_BUSY);
	else if (cb->op != UDI_X_WLAN_CTRL_SET_CHANNEL ||
	         cb->chan.band != UDI_X_WLAN_BAND_2GHZ ||
	         cb->chan.width != UDI_X_WLAN_BW_20 || cb->chan.center2 ||
	         cb->chan.center1 != f || f < 2412 || f > 2472 || (f-2412)%5)
		udi_x_wlan_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
	else {
		r->tuning = cb;
		drive(r, rt_tune(r->b, f));
	}
}

static void transmit(udi_x_wlan_tx_cb_t *cb)
{
	cb->txs = UDI_X_WLAN_TXS_DROPPED;
	udi_x_wlan_tx_ack(cb, UDI_STAT_NOT_SUPPORTED);
}
static void received(udi_x_wlan_rx_cb_t *cb) { udi_cb_free(UDI_GCB(cb)); }
#endif
static void channel(udi_channel_event_cb_t *ev) { udi_channel_event_complete(ev, UDI_OK); }
static void unbound(udi_usbdi_bind_cb_t *cb)
{
	struct radio *r = UDI_GCB(cb)->context;
	r->attached = 0;
	if (r->event)
		finish(r, UDI_STAT_CANNOT_BIND);
	else
		udi_devmgmt_ack(r->unbinding, 0, UDI_OK);
}

static void manage(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	struct radio *r = UDI_GCB(cb)->context;
	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->attached) {
		if (r->binding || r->bound || r->event || r->unbinding) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_BUSY);
			return;
		}
		r->unbinding = cb;
		udi_buf_path_free(r->path);
#ifdef RT_STATION
		udi_cb_free(UDI_GCB(r->bulk));
		udi_cb_free(UDI_GCB(r->pipe));
#endif
		udi_cb_free(UDI_GCB(r->x));
		r->x = NULL;
		udi_usbdi_unbind_req(r->parent);
		return;
	}
	udi_devmgmt_ack(cb, 0, op == UDI_DMGMT_SUSPEND ? UDI_STAT_NOT_SUPPORTED : UDI_OK);
}

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	struct radio *r = UDI_GCB(cb)->context;
	if ((level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
	    && r->attached && !r->gone) {
		cb->child_ID = 0;
		cb->attr_valid_length = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, 2);
	} else
		udi_enumerate_ack(cb, level == UDI_ENUMERATE_RELEASE ?
		                  UDI_ENUMERATE_RELEASED : level == UDI_ENUMERATE_NEXT ?
		                  UDI_ENUMERATE_DONE : UDI_ENUMERATE_FAILED, 0);
}

static void cleanup(udi_mgmt_cb_t *cb) { udi_final_cleanup_ack(cb); }
#ifndef RT_STATION
static void pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}
#endif
static void interface_ack(udi_usbdi_intfc_cb_t *cb, udi_status_t st)
{
#ifdef RT_STATION
	struct radio *r = UDI_GCB(cb)->context;
	if (st == UDI_OK && !cb->result && !r->gone)
		udi_cb_alloc(allocated, UDI_GCB(r->parent), 2, UDI_GCB(cb)->channel);
	else
		udi_usbdi_unbind_req(r->parent);
#else
	(void)st;
#endif
	udi_cb_free(UDI_GCB(cb));
}
static udi_mgmt_ops_t mgmt = {usage, enumerate, manage, cleanup};
static udi_usbdi_client_ops_t client = {
	bus_event, bound, unbound, interface_ack, completed, pipe_ack, detach
};
static udi_x_wlan_provider_ops_t provider = {
	channel, bind_client, close_client, control, transmit, received, notice_back, firmware
};
static udi_ubit8_t flags[10];
static udi_primary_init_t primary = {&mgmt, flags, 0, 0, sizeof(struct radio), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_USBDI_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{2, 2, UDI_X_WLAN_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&provider, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{1, 1, UDI_USBDI_BIND_CB_NUM, 0, 0, NULL},
	{2, 1, UDI_USBDI_XFER_CB_NUM, 0, 0, NULL},
	{3, 2, UDI_X_WLAN_FW_CB_NUM, 0, 0, NULL},
	{4, 2, UDI_X_WLAN_EVENT_CB_NUM, 0, 0, NULL},
#ifdef RT_STATION
	{5, 2, UDI_X_WLAN_RX_CB_NUM, 0, 0, NULL},
	{6, 1, UDI_USBDI_PIPE_CB_NUM, 0, 0, NULL},
	{7, 1, UDI_USBDI_INTFC_CB_NUM, 0, 0, NULL},
#endif
	{0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
