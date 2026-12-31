/* SPDX-License-Identifier: BSD-3-Clause AND ISC */
/*
 * Copyright (c) 2026 the UDI-X port authors. BSD-3-Clause, see LICENSE.
 *
 * Parts follow OpenBSD sys/dev/usb/if_run.c 1.141, see PROVENANCE.md. They
 * have this notice:
 *
 * Copyright (c) 2008-2010 Damien Bergamini <damien.bergamini@free.fr>
 * Copyright (c) 2013-2014 Kevin Lo
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */


static void close_client(udi_x_wlan_bind_cb_t *);
static void send_next(struct radio *);
static void drive(struct radio *, int);
static void answer(struct radio *, udi_status_t);
#ifndef RT_LISTEN
static void trouble(struct radio *, const char *, udi_status_t, unsigned, unsigned);
#endif

static int pipes(struct radio *r, udi_buf_t *buf)
{
	udi_ubit8_t d[9];
	unsigned n, i, seen = 0, count = 0, outs = 0, in = 0, out = 0;
	if (!buf || buf->buf_size < 18+9+9+14 || buf->buf_size > 65553)
		return 0;
	udi_buf_read(buf,18,9,d);
	if (d[0] != 9 || d[1] != 2 || d[4] != 1 ||
	    d[2]+256u*d[3]+18 != buf->buf_size) return 0;
	udi_buf_read(buf,27,9,d);
	if (d[0] != 9 || d[1] != 4 || d[2] || d[3] || d[5] != 255)
		return 0;
	n = d[4];
	for (i=36; i < buf->buf_size; i+=7) {
		unsigned ep;
		if (buf->buf_size-i < 7) return 0;
		udi_buf_read(buf,i,7,d);
		ep = d[2];
		if (d[0] != 7 || d[1] != 5 || d[3] != 2 || d[4] || d[5] != 2)
			return 0;
		if (!(ep & 15) || (ep & 0x70)) return 0;
		if (ep & 128) {
			if (in) return 0;
			in = ep;
		} else {
			if (seen & (1u << ep)) return 0;
			seen |= 1u << ep;
			/* VO, VI, BE in descriptor order. Smaller endpoint
			 * sets share their final pipe across queues. */
			if (++outs <= 3) out = ep;
		}
		++count;
	}
	if (n != count || !in || !out) return 0;
	r->in = in;
	r->out = out;
	return 1;
}

static void pipe_allocated(udi_cb_t *cb, udi_cb_t *work)
{
	struct radio *r = cb->context;
	r->pipe = UDI_MCB(work, udi_usbdi_pipe_cb_t);
	udi_buf_path_alloc(path_ready, cb);
}

static void bulk_allocated(udi_cb_t *cb, udi_cb_t *work)
{
	struct radio *r = cb->context;
	r->bulk = UDI_MCB(work, udi_usbdi_xfer_cb_t);
	udi_cb_alloc(pipe_allocated, cb, 6, cb->channel);
}

static void post(struct radio *r)
{
	udi_usbdi_xfer_cb_t *x = r->bulk;
	if (!r->bound || r->gone || r->closing || r->fault || !r->online ||
	    r->aborting || r->tuning || r->reading || r->delivering)
		return;
#ifdef RT_LISTEN
	++r->posted;
#else
	if (r->halted & 1)
		return;
#endif
	r->reading = 1;
	x->flags = UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK;
	x->ep_addr = r->in;
	x->actual = x->result = x->n_pkts = x->frame = x->timeout_ms = 0;
	x->data_buf = x->pkt_buf = NULL;
	x->length = USB_ROOM;
	udi_usbdi_xfer_req(x);
}

#ifdef RT_WATCH
#define WATCH_SECONDS 10
static unsigned seconds(void)
{
	udi_x_mono_t now;
	udi_x_mono_now(&now);
	return now.sec;
}

/* Every 10 s, when a frame has come or gone and nothing waits. When nothing
 * comes and goes any more, the client's next change of the channel logs it. */
static void look(struct radio *r)
{
	if (!r->joined || !r->online || r->fault || r->gone || r->closing || r->tx || r->tuning ||
	    r->waiting || r->later || r->looking || seconds() - r->looked < WATCH_SECONDS)
		return;
	r->looked = seconds();
	r->looking = 1;
	drive(r, rt_look(r->b));
}
#endif

static void resume_io(struct radio *r)
{
	if (r->closing)
		close_client(r->closing);
	else
		post(r);
}

static void received(udi_x_wlan_rx_cb_t *cb)
{
	struct radio *r = UDI_GCB(cb)->context;
	if (cb->frame)
		udi_buf_free(cb->frame);
	cb->frame = NULL;
	r->delivering = 0;
	resume_io(r);
#ifdef RT_WATCH
	look(r);
#endif
}

static void copied_rx(udi_cb_t *cb, udi_buf_t *buf)
{
	struct radio *r = cb->context;
	r->rx->frame = buf;
	if (r->gone || r->closing || !r->online || r->switching || r->aborting || !buf)
		received(r->rx);
	else
		udi_x_wlan_rx_ind(r->rx);
}

#ifdef RT_LISTEN
static unsigned get_word(const unsigned char *p)
{
	return p[0] | p[1] << 8 | (unsigned)p[2] << 16 | (unsigned)p[3] << 24;
}
#endif

/* if_run.c's run_rssi2dbm. The board's offset is a signed byte. */
static int signal_dbm(const unsigned char *eeprom, unsigned v)
{
	int offset = eeprom[70] > 127 ? (int)eeprom[70] - 256 : (int)eeprom[70];
	int lna = eeprom[68] > 55 ? 0 : (int)eeprom[68];
	if (offset < -10 || offset > 10) offset = 0;
	v = 12 + v;
	offset = lna - offset - (int)v;
	return offset < -127 ? -127 : offset > 0 ? 0 : offset;
}

#ifndef RT_LISTEN
/* Failed transfers in a row that are worth another try. One that is sent may
 * take USB_LIMIT to fail. */
#define BAD_IN 32
#define BAD_OUT 8
/* Clear the next endpoint, one at a time. */
static void heal(struct radio *r)
{
	if (!r->halted || r->healing)
		return;
	r->healing = r->halted & 1 ? 1 : 2;
	r->pipe->op = UDI_USBDI_PIPE_CLEAR_HALT;
	r->pipe->ep_addr = r->halted & 1 ? r->in : r->out;
	udi_usbdi_pipe_req(r->pipe);
}

/* The device is gone or the transfer was ended from here. */
static int lost(udi_usbdi_xfer_cb_t *x, udi_status_t st)
{
	return x->result == UDI_USB_NO_DEVICE || x->result == UDI_USB_ABORTED ||
	       st == UDI_STAT_ABORTED;
}

/* The adapter may have the beginning of a frame and wait for the rest. What it
 * would send when another frame follows is not known. */
static int torn(udi_usbdi_xfer_cb_t *x)
{
	return !(x->flags & UDI_USBDI_XFER_IN) && x->length > 512 &&
	       (x->actual || x->result != UDI_USB_STALL);
}

/* As run_rxeof and run_txeof of if_run.c: clear a stall and go on. Without a
 * limit it would try for ever, so then the client starts the radio again.
 * Other errors are cleared too, as udi_usbdi.h asks: when a handshake was lost
 * the data toggles of the two ends can differ, and then a packet is dropped. */
static void failed(struct radio *r, const char *what, udi_usbdi_xfer_cb_t *x,
                   udi_status_t st)
{
	int in = x == r->bulk;
	if (r->fault || r->gone)
		return;
	if ((in ? ++r->bad_in > BAD_IN : ++r->bad_out > BAD_OUT) || lost(x, st) || torn(x)) {
		trouble(r, what, st, x->result, x->actual);
		return;
	}
#ifdef RT_WATCH
	++r->failures;
#endif
	udi_debug_printf("rt3070: %s failed, going on: status %d usb %d bytes %d\n",
	                 what, (int)st, (int)x->result, (int)x->actual);
	r->halted |= in ? 1 : 2;
	heal(r);
}
#endif

static void got_bulk(struct radio *r, udi_usbdi_xfer_cb_t *x, udi_status_t st)
{
	udi_x_wlan_rx_cb_t *cb = r->rx;
	unsigned n = 0, rate, i;
	r->reading = 0;
	if (!r->aborting && st == UDI_OK && !x->result && x->data_buf &&
	    x->actual <= USB_ROOM && x->actual <= x->data_buf->buf_size) {
		udi_buf_read(x->data_buf, 0, x->actual, r->input);
#ifdef RT_LISTEN
		++r->done;
		r->bytes += x->actual;
		i = x->actual;
		if (i >= 24 && i <= USB_ROOM) {
			const unsigned char *p = r->input;
			unsigned body = p[0] + p[1]*256u, tail = 0;
			unsigned len = p[6] + p[7]*256u, phy = p[10] + p[11]*256u, fc = p[20] + p[21]*256u;
			if (body + 8 <= i)
				tail = get_word(p + body + 4);
			n = unpack(r->input, i, &rate);
			/* sizes and flags of what is not passed on, no address */
			if (!n && r->told++ < 6)
				udi_debug_printf("rt3070: dropped %d bytes, body %04x len %04x phy %04x fc %04x flags %08x\n",
				                 (int)i, body, len, phy, fc, tail);
		}
		if (!n)
			++r->dropped;
#else
		r->bad_in = 0;
		n = unpack(r->input, x->actual, &rate);
#ifdef RT_WATCH
		if (n) r->heard_at = seconds();
#endif
		if (n) ++r->heard;
		else if (x->actual >= 48 && r->refused < 12 &&
		         !udi_memcmp(r->input + 24, r->b->eeprom + 4, 6)) {
			/* sizes and flags of a frame to this station that is
			 * not passed on, no address */
			const unsigned char *p = r->input;
			unsigned body = p[0] + p[1]*256u;
			++r->refused;
			udi_debug_printf("rt3070: refused %d bytes, body %04x len %04x phy %04x fc %04x flags %02x%02x\n",
			                 (int)x->actual, body, p[6] + p[7]*256u,
			                 p[10] + p[11]*256u, p[20] + p[21]*256u,
			                 body + 8 <= x->actual ? p[body+6] : 0,
			                 body + 8 <= x->actual ? p[body+5] : 0);
		}
#endif
	} else if (!r->aborting && (st != UDI_OK || x->result))
#ifdef RT_LISTEN
		r->fault = 1;
#else
		failed(r, "receiving", x, st);
	else if (r->aborting && x->result && !lost(x, st))
		r->halted |= 1;		/* it failed before the abort came */
#endif
	if (x->data_buf)
		udi_buf_free(x->data_buf);
	x->data_buf = NULL;
	if (!n || r->gone || r->closing || r->switching) {
		resume_io(r);
		return;
	}
	cb->flags = cb->tsf_lo = cb->tsf_hi = cb->ampdu_ref = 0;
	udi_x_mono_now(&cb->time);
	udi_memset(&cb->rate, 0, sizeof cb->rate);
	cb->rate.phy = UDI_X_WLAN_PHY_LEGACY;
	cb->rate.nss = 1;
	cb->rate.mcs = rate;
	cb->freq = r->b->freq;
	cb->band = UDI_X_WLAN_BAND_2GHZ;
	cb->sta_slot = UDI_X_WLAN_NO_SLOT;
	cb->vif_id = cb->link_id = cb->key_idx = 0;
	cb->noise = cb->rssi = UDI_X_WLAN_RSSI_NONE;
	for (i=0; i<4; ++i) cb->rssi_chain[i] = UDI_X_WLAN_RSSI_NONE;
	if (r->input[12])
		cb->rssi = cb->rssi_chain[0] = signal_dbm(r->b->eeprom, r->input[12]);
	r->delivering = 1;
	udi_buf_write(copied_rx, UDI_GCB(cb), r->input+20, n, NULL, 0, 0, r->path);
}

#ifdef RT_LISTEN
static void send_next(struct radio *r) { (void)r; }
static void transmit(udi_x_wlan_tx_cb_t *cb)
{
	cb->txs = UDI_X_WLAN_TXS_DROPPED;
	udi_x_wlan_tx_ack(cb, UDI_STAT_NOT_SUPPORTED);
}
#else
static void control(udi_x_wlan_ctrl_cb_t *);
static void send_frame(struct radio *, udi_x_wlan_tx_cb_t *);
/* 1718 holds one report for each frame that had a packet number: valid,
 * the number, acknowledged, and the rate that got through. A frame that
 * went out at a lower rate than asked for was repeated. */
static void ask_report(struct radio *r)
{
	udi_usbdi_xfer_cb_t *x = r->x;
	x->flags = UDI_USBDI_XFER_SETUP | UDI_USBDI_XFER_IN | UDI_USBDI_XFER_SHORT_OK;
	x->ep_addr = x->actual = x->result = x->n_pkts = x->frame = 0;
	x->data_buf = x->pkt_buf = NULL;
	x->length = 4;
	x->timeout_ms = USB_LIMIT;
	udi_memset(x->setup, 0, 8);
	x->setup[0] = 0xc0;
	x->setup[1] = 7;
	x->setup[4] = 0x18;
	x->setup[5] = 0x17;
	x->setup[6] = 4;
	udi_usbdi_xfer_req(x);
}

static void tx_done(struct radio *, udi_status_t);
static void ask_again(udi_cb_t *cb)
{
	struct radio *r = cb->context;
	if (r->gone)
		tx_done(r, UDI_STAT_NOT_RESPONDING);
	else
		ask_report(r);
}

/* 1 when the frame being sent is settled. */
static int got_report(struct radio *r, unsigned v)
{
	udi_x_wlan_tx_cb_t *t = r->tx;
	if (r->stale) {
		/* The numbers repeat after 15 frames, so an old report could be
		 * taken for this frame's. */
		if ((v & 1) && ++r->asked <= REPORT_TRIES) {
			ask_report(r);
			return 0;
		}
		r->stale = 0;
		if (r->asked)
			return 1;
	}
	if ((v & 1) && (v >> 1 & 15) == r->number) {
		unsigned mcs = v >> 16 & 127, phy = v >> 30;
		t->txs = v & 32 ? UDI_X_WLAN_TXS_ACKED : UDI_X_WLAN_TXS_FAILED;
		r->mute = 0;
		t->retries = mcs != r->output[6] || phy != r->output[7] >> 6;
		return 1;
	}
	if (++r->asked > REPORT_TRIES) {
		/* Stays unknown. Do not wait for a chip that never tells. */
		if (++r->mute == 3)
			udi_debug_printf("rt3070: no reports on sent frames\n");
		return 1;
	}
	if (v & 1)
		ask_report(r);	/* an older frame's */
	else {
		udi_time_t wait;
		wait.seconds = 0;
		wait.nanoseconds = 2000000;
		udi_timer_start(ask_again, UDI_GCB(r->x), wait);
	}
	return 0;
}

static void tx_done(struct radio *r, udi_status_t st)
{
	udi_x_wlan_tx_cb_t *t = r->tx;
	r->tx = NULL;
	r->asked = 0;
	if (r->gone) st = UDI_STAT_NOT_RESPONDING;
	else if (r->closing) st = UDI_STAT_TERMINATED;
	if (st != UDI_OK) t->txs = UDI_X_WLAN_TXS_DROPPED;
	udi_x_wlan_tx_ack(t, st);
	if (r->later) {
		udi_x_wlan_ctrl_cb_t *c = r->later;
		r->later = NULL;
		control(c);
	}
	send_next(r);
	resume_io(r);
#ifdef RT_WATCH
	look(r);
#endif
}

static void tx_ready(udi_cb_t *cb, udi_buf_t *buf)
{
	struct radio *r = cb->context;
	if (!buf || r->gone || r->closing || r->fault) {
		if (buf) udi_buf_free(buf);
		tx_done(r, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	r->x->data_buf = buf;
	udi_usbdi_xfer_req(r->x);
}

static void transmit(udi_x_wlan_tx_cb_t *cb)
{
	struct radio *r = UDI_GCB(cb)->context;
	if (r->waiting == TX_LINE) {
		cb->txs = UDI_X_WLAN_TXS_DROPPED;
		udi_x_wlan_tx_ack(cb, UDI_STAT_BUSY);
		return;
	}
	r->line[(r->first + r->waiting++) % TX_LINE] = cb;
	send_next(r);
}

static void send_next(struct radio *r)
{
	while (r->waiting && !r->tx && !r->tuning && !(r->halted & 2) && !r->looking) {
		udi_x_wlan_tx_cb_t *cb = r->line[r->first];
		r->first = (r->first + 1) % TX_LINE;
		--r->waiting;
		send_frame(r, cb);
	}
}

static void send_frame(struct radio *r, udi_x_wlan_tx_cb_t *cb)
{
	udi_usbdi_xfer_cb_t *x = r->x;
	unsigned rate, n = cb->frame ? cb->frame->buf_size : 0;
	udi_status_t st = UDI_OK;
	cb->txs = UDI_X_WLAN_TXS_DROPPED;
	cb->retries = 255;
	cb->ack_flags = 0;
	udi_memset(&cb->final_rate,0,sizeof cb->final_rate);
	cb->final_rate.phy = UDI_X_WLAN_PHY_NONE;
	if (r->gone || r->fault) st = UDI_STAT_NOT_RESPONDING;
	else if (!r->online || r->closing) st = UDI_STAT_INVALID_STATE;
	else if (n < 24 || n > MAX_MPDU) st = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->vif_id || cb->link_id || cb->flags & ~UDI_X_WLAN_TX_NO_ACK ||
	         (cb->queue != UDI_X_WLAN_Q_BE && cb->queue != UDI_X_WLAN_Q_MGMT) ||
	         (cb->rates[0].phy != UDI_X_WLAN_PHY_NONE &&
	          (cb->rates[0].phy != UDI_X_WLAN_PHY_LEGACY || cb->rates[0].bw ||
	           cb->rates[0].nss != 1 || cb->rates[0].rflags)))
		st = UDI_STAT_NOT_SUPPORTED;
	if (st == UDI_OK) {
		rate = cb->rates[0].phy == UDI_X_WLAN_PHY_NONE ? 2 : cb->rates[0].mcs;
		udi_buf_read(cb->frame,0,n,r->output+20);
		if (udi_memcmp(r->output+30,r->b->eeprom+4,6))
			st = UDI_STAT_NOT_SUPPORTED;
		else if (!(n = pack(r->output,n,rate,!(cb->flags & UDI_X_WLAN_TX_NO_ACK))))
			st = UDI_STAT_NOT_UNDERSTOOD;
	}
	if (st != UDI_OK) {
		udi_x_wlan_tx_ack(cb,st);
		return;
	}
	r->tx = cb;
	cb->txs = UDI_X_WLAN_TXS_UNKNOWN;
	cb->retries = 0;
	r->number = r->number % 15 + 1;
	if (cb->flags & UDI_X_WLAN_TX_NO_ACK)
		cb->txs = UDI_X_WLAN_TXS_SENT;
	else
		r->output[11] |= r->number << 4;
	++r->sent;
	x->ep_addr = r->out;
	x->flags = x->actual = x->result = x->n_pkts = x->frame = 0;
	x->length = n;
	x->timeout_ms = USB_LIMIT;
	x->pkt_buf = NULL;
	udi_buf_write(tx_ready, UDI_GCB(x), r->output, n, NULL, 0, 0, r->path);
}

#endif

static void change(struct radio *r)
{
	udi_x_wlan_ctrl_cb_t *c = r->tuning;
	unsigned f = 0;
#ifndef RT_LISTEN
	if (r->healing) {
		r->postponed = 1;
		return;
	}
	if (r->mute >= 3)
		r->stale = 1;
	r->mute = 0;
#endif
	if (r->reading) {
		r->aborting = 1;
		r->pipe->op = UDI_USBDI_PIPE_ABORT;
		r->pipe->ep_addr = r->in;
		udi_usbdi_pipe_req(r->pipe);
		return;
	}
#ifndef RT_LISTEN
	if (r->fault || r->half) {
		/* Both ends of each pipe start over, then the MAC. */
		if (r->clearing < 2) {
			r->aborting = 1;
			r->pipe->op = UDI_USBDI_PIPE_CLEAR_HALT;
			r->pipe->ep_addr = r->clearing ? r->out : r->in;
			udi_usbdi_pipe_req(r->pipe);
			return;
		}
		r->clearing = r->halted = r->bad_in = r->bad_out = 0;
		r->online = 0;
		r->switching = 1;
		drive(r,rt_restart(r->b));
		return;
	}
	if (r->halted) {
		r->postponed = 1;
		heal(r);
		return;
	}
#endif
	if (c && c->op == UDI_X_WLAN_CTRL_SET_CHANNEL)
		f = c->chan.freq;
	else if (c && c->val[0])
		f = 2412;
	r->online = 0;
	r->switching = 1;
	drive(r,rt_station(r->b,!!f,f,0,NULL));
}

static void pipe_ack(udi_usbdi_pipe_cb_t *cb, udi_status_t st)
{
	struct radio *r = UDI_GCB(cb)->context;
	r->aborting = 0;
#ifndef RT_LISTEN
	if (cb->op == UDI_USBDI_PIPE_CLEAR_HALT && !r->gone && (st != UDI_OK || cb->result))
		udi_debug_printf("rt3070: endpoint %x not cleared: status %d usb %d\n",
		                 (int)cb->ep_addr, (int)st, (int)cb->result);
	if (r->healing) {
		/* If that did not help, the next transfer fails too. */
		r->halted &= ~r->healing;
		r->healing = 0;
		if (!r->gone)
			heal(r);
		else
			r->halted = 0;
		if (r->postponed && !r->healing) {
			r->postponed = 0;
			change(r);
		} else if (!r->postponed) {
			send_next(r);
			resume_io(r);
		}
		return;
	}
	if (cb->op == UDI_USBDI_PIPE_CLEAR_HALT && !r->gone) {
		++r->clearing;
		change(r);
		return;
	}
#endif
	if (st != UDI_OK || cb->result || r->reading || r->gone) {
#ifndef RT_LISTEN
		r->half |= r->online;
#endif
		r->online = 0;
		r->fault = 1;
		answer(r,UDI_STAT_NOT_RESPONDING);
	} else
		change(r);
}

static void control(udi_x_wlan_ctrl_cb_t *c)
{
	struct radio *r = UDI_GCB(c)->context;
	unsigned val = c->val[0], f = c->chan.freq;
	udi_status_t st = UDI_STAT_NOT_SUPPORTED;
	if (r->gone || !r->bound || r->closing || (r->fault && c->op != UDI_X_WLAN_CTRL_RADIO))
		st = UDI_STAT_NOT_RESPONDING;
	else if (r->tuning)
		st = UDI_STAT_BUSY;
#ifndef RT_LISTEN
	else if (r->tx || r->looking) {
		if (!r->later) {
			r->later = c;
			return;
		}
		st = UDI_STAT_BUSY;
	}
#endif
	else if (c->vif_id || c->link_id)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (c->op == UDI_X_WLAN_CTRL_RADIO && val <= 1 && (!val || !r->fault)) {
		if (val != r->online || r->fault) {
			r->tuning = c;
			change(r);
			return;
		}
		st = UDI_OK;
	} else if (!r->online)
		st = UDI_STAT_INVALID_STATE;
	else if (c->op == UDI_X_WLAN_CTRL_SET_CHANNEL && f >= 2412 && f <= 2472 &&
	         !((f-2412)%5) && c->chan.center1 == f && !c->chan.center2 &&
	         !c->chan.width && c->chan.band == UDI_X_WLAN_BAND_2GHZ) {
		r->tuning = c;
		change(r);
		return;
#ifndef RT_LISTEN
	} else if (c->op == UDI_X_WLAN_CTRL_SET_BSSID ||
	           (c->op == UDI_X_WLAN_CTRL_SET_BSS && val && val <= 4095 &&
	            !c->val[1] && !(c->flags & ~3))) {
#ifdef RT_WATCH
		/* A client may clear the BSSID when it has lost the link. */
		if (c->op == UDI_X_WLAN_CTRL_SET_BSS)
			r->joined = 1;
#endif
		r->tuning = c;
		drive(r,rt_station(r->b,c->op == UDI_X_WLAN_CTRL_SET_BSSID ? 2 : 3,
		                   val,c->flags,c->addr));
		return;
	} else if ((c->op == UDI_X_WLAN_CTRL_SET_MODE && val == UDI_X_WLAN_MODE_STA) ||
	           (c->op == UDI_X_WLAN_CTRL_SET_MACADDR && !udi_memcmp(c->addr,r->b->eeprom+4,6)) ||
	           (c->op == UDI_X_WLAN_CTRL_SET_FILTER && val == UDI_X_WLAN_RXF_OTHER_BSS))
		st = UDI_OK;
#else
	}
#endif
	udi_x_wlan_ctrl_ack(c,st);
}
