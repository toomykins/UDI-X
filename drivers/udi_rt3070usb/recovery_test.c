/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
/* The station driver alone, with everything around it in random order: transfers
 * that fail, an adapter that is unplugged, a client that stops at any time.
 * What it checks: each control block and buffer has one owner, no transfer runs
 * while its endpoint is cleared, each request is answered once, no frame is
 * passed on twice, nothing is sent after a failure that asks for a new start or
 * behind a part of a frame, and the MAC is off at the end. It knows the driver
 * only, not the radio.
 *     recovery_test [RUNS [FIRST [anything, to log it]]] */
#include <stdarg.h>
#include <stddef.h>
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "radio.c"
#include "boot.c"

enum { XFER = 1, PIPE, TIMER, WRITTEN, RX_BACK, EVENT_BACK, DETACH };
static struct work { int kind; void *cb; udi_cb_t *gcb; udi_timer_expired_call_t *expired; udi_buf_write_call_t *written; udi_buf_t *buf; } work[256];
static unsigned n_work, seed, steps, verbose;
static struct radio *r;
static unsigned char reg[65536 + 64], bbp[256], rf[64];
static unsigned current;
static int gone, live, buffers, out_of_step[2], unsure, bad_rate, bad_kind, in_row[2], lost_state, radio_on;
static udi_x_wlan_ctrl_cb_t ctrl;
static udi_x_wlan_tx_cb_t tx[40];
static int ctrl_out, tx_out[40], unbinding, let_go;
static int write_lost;
static unsigned frames_in, frames_up, last_up, total[8];
static udi_usbdi_event_cb_t detached;
static udi_x_wlan_bind_cb_t bind_cb;

static unsigned pick(unsigned n) { static unsigned long long s; if (seed) { s = seed * 0x9E3779B97F4A7C15ull; seed = 0; }
	s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (unsigned)(s >> 20) % n; }
#define CHECK(x) do { if (!(x)) { printf("FAIL step %u: %s, line %d\n", steps, #x, __LINE__), printf("seed %u\n", current); abort(); } } while (0)
#define SAY(...) do { if (verbose) printf(__VA_ARGS__); } while (0)

static struct work *add(int kind, void *cb, udi_cb_t *gcb)
{
	struct work w;
	unsigned i;
	for (i = 0; i < n_work; i++)	/* nothing is handed over twice */
		CHECK(work[i].gcb != gcb);
	CHECK(n_work < 256);
	memset(&w, 0, sizeof w);
	w.kind = kind, w.cb = cb, w.gcb = gcb;
	work[n_work] = w;
	return &work[n_work++];
}
static int waits(int kind, int endpoint)
{
	unsigned i;
	for (i = 0; i < n_work; i++)
		if (work[i].kind == kind && (kind != XFER || ((udi_usbdi_xfer_cb_t *)work[i].cb)->ep_addr == endpoint) &&
		    (kind != PIPE || ((udi_usbdi_pipe_cb_t *)work[i].cb)->ep_addr == endpoint))
			return 1;
	return 0;
}

/* ---- the services of the environment --------------------------------------- */
static udi_buf_t *new_buffer(const void *data, unsigned n)
{
	udi_buf_t *b = calloc(1, sizeof *b + n + 16);
	b->buf_size = n;
	if (data) memcpy(b + 1, data, n);
	buffers++;
	return b;
}
void udi_buf_write(udi_buf_write_call_t *fn, udi_cb_t *gcb, const void *mem, udi_size_t n, udi_buf_t *dst,
		   udi_size_t off, udi_size_t len, udi_buf_path_t path)
{
	struct work *w;

	(void)off, (void)len, (void)path;
	CHECK(!dst);
	w = add(WRITTEN, gcb, gcb);
	w->written = fn;
	w->buf = new_buffer(mem, n);
}
void udi_buf_read(udi_buf_t *b, udi_size_t off, udi_size_t n, void *p) { CHECK(off + n <= b->buf_size); memcpy(p, (char *)(b + 1) + off, n); }
void udi_buf_free(udi_buf_t *b) { if (b) { buffers--; free(b); } }
void udi_timer_start(udi_timer_expired_call_t *fn, udi_cb_t *gcb, udi_time_t t) { (void)t; add(TIMER, gcb, gcb)->expired = fn; }
void udi_x_mono_now(udi_x_mono_t *t) { t->sec = steps / 50; t->nsec = 0; }
void udi_cb_free(udi_cb_t *cb) { unsigned i; for (i = 0; i < n_work; i++) CHECK(work[i].gcb != cb); live--; free(cb); }
void udi_mem_free(void *p) { free(p); }
udi_size_t udi_strlen(const char *s) { return strlen(s); }
char *udi_strcpy(char *a, const char *b) { return strcpy(a, b); }
void *udi_memcpy(void *a, const void *b, udi_size_t n) { return memcpy(a, b, n); }
void *udi_memset(void *a, udi_ubit8_t b, udi_size_t n) { return memset(a, b, n); }
udi_sbit8_t udi_memcmp(const void *a, const void *b, udi_size_t n) { int c = memcmp(a, b, n); return c < 0 ? -1 : c > 0; }
void udi_debug_printf(const char *f, ...) { va_list a; if (!verbose) return; va_start(a, f); vprintf(f, a); va_end(a); }
#define NEVER(name, args) void name args { CHECK(!"called " #name); }
NEVER(udi_cb_alloc, (udi_cb_alloc_call_t *a, udi_cb_t *b, udi_index_t c, udi_channel_t d))
NEVER(udi_mem_alloc, (udi_mem_alloc_call_t *a, udi_cb_t *b, udi_size_t c, udi_ubit8_t d))
NEVER(udi_buf_path_alloc, (udi_buf_path_alloc_call_t *a, udi_cb_t *b))
NEVER(udi_buf_path_free, (udi_buf_path_t a))
NEVER(udi_channel_event_complete, (udi_channel_event_cb_t *a, udi_status_t b))
NEVER(udi_devmgmt_ack, (udi_mgmt_cb_t *a, udi_ubit8_t b, udi_status_t c))
NEVER(udi_usage_res, (udi_usage_cb_t *a))
NEVER(udi_enumerate_ack, (udi_enumerate_cb_t *a, udi_ubit8_t b, udi_index_t c))
NEVER(udi_final_cleanup_ack, (udi_mgmt_cb_t *a))
NEVER(udi_usbdi_bind_req, (udi_usbdi_bind_cb_t *a))
NEVER(udi_usbdi_unbind_req, (udi_usbdi_bind_cb_t *a))
NEVER(udi_usbdi_intfc_req, (udi_usbdi_intfc_cb_t *a))
NEVER(udi_x_wlan_bind_ack, (udi_x_wlan_bind_cb_t *a, udi_status_t b))
NEVER(udi_x_wlan_fw_req, (udi_x_wlan_fw_cb_t *a))
void udi_usbdi_event_res(udi_usbdi_event_cb_t *cb) { (void)cb; }

/* ---- USB ------------------------------------------------------------------------ */
static unsigned word(unsigned at) { return reg[at] | reg[at+1] << 8 | reg[at+2] << 16 | (unsigned)reg[at+3] << 24; }
void udi_usbdi_xfer_req(udi_usbdi_xfer_cb_t *x)
{
	CHECK(!waits(PIPE, x->ep_addr) || !x->ep_addr);
	CHECK(!let_go);
	if (x->ep_addr) {
		CHECK(!waits(XFER, x->ep_addr));
		CHECK(!lost_state);		/* the client has to start the radio first */
		CHECK(out_of_step[x->ep_addr == 3] != 1);
		CHECK(word(0x1004) == 12);
	}
	if (x->ep_addr == 3) {
		CHECK(!unsure);
		CHECK((word(0x1328) & 15) == 2 && word(0x2a0) == 0xc00280);
		CHECK(x->length == x->data_buf->buf_size && x->length >= 48 && x->length <= USB_ROOM);
	}
	add(XFER, x, UDI_GCB(x));
}
void udi_usbdi_pipe_req(udi_usbdi_pipe_cb_t *p)
{
	if (p->op == UDI_USBDI_PIPE_CLEAR_HALT)
		CHECK(!waits(XFER, p->ep_addr));
	else
		CHECK(p->ep_addr == 0x81);
	add(PIPE, p, UDI_GCB(p));
}
static int failure(void)
{
	static const int kinds[] = { UDI_USB_STALL, UDI_USB_TIMEOUT, UDI_USB_BABBLE, UDI_USB_ERROR, UDI_USB_DATABUF };
	return (int)pick(100) < bad_rate ? kinds[bad_kind >= 0 ? (unsigned)bad_kind : pick(5)] : 0;
}
static void behind(unsigned at)
{
	unsigned v = word(at), i = v >> 8 & (at == 0x500 ? 63 : 255);
	unsigned char *file = at == 0x500 ? rf : bbp;
	if (!(v & 0x20000)) return;
	if (at == 0x500 ? v & 0x10000 : !(v & 0x10000)) file[i] = (unsigned char)v;
	reg[at] = file[i];
	reg[at+2] &= ~2;
}
static void end_transfer(udi_usbdi_xfer_cb_t *x, int result)
{
	static unsigned char frame[USB_ROOM];
	static unsigned report;
	unsigned at = x->setup[4] | x->setup[5] << 8, in = x->flags & UDI_USBDI_XFER_IN, side = x->ep_addr == 3;
	x->actual = 0;
	x->result = result;
	if (!x->ep_addr && !in && result) write_lost = 1;
	if (!x->ep_addr && !in && !result && at == 0x1004) write_lost = 0;
	if (x->ep_addr && result != UDI_USB_ABORTED && result != UDI_USB_NO_DEVICE) {
		if (result) {
			out_of_step[side] = 1;
			CHECK(++in_row[side] <= (side ? 9 : 33));
			total[side]++;
		} else
			in_row[side] = 0;
	}
	if (side && result && x->length > 512) {
		/* A packet that is stalled is refused; after another error it may have got there. */
		if (pick(2) && result != UDI_USB_ABORTED && result != UDI_USB_NO_DEVICE) x->actual = 512;
		if (x->actual || result != UDI_USB_STALL) unsure = 1;
	}
	if (side && !result) {
		udi_buf_read(x->data_buf, 0, x->length, frame);
		x->actual = x->length;
		report = !(frame[8] & 1) || pick(10) == 0 ? 0 : 1 | (frame[11] >> 4) << 1 | pick(2) << 5 | (frame[6] & 127u) << 16 | (unsigned)(frame[7] >> 6) << 30;
	}
	if (!in) {
		if (!x->ep_addr && !result) {
			if (x->setup[1] == 1 && x->setup[2] == 1) { CHECK(word(0x1004) == 3); unsure = 0; memset(bbp, 0, 256); bbp[0] = 18; memset(rf, 0, 64); }
			else if (x->length) {
				CHECK(x->length == x->data_buf->buf_size);
				udi_buf_read(x->data_buf, 0, x->length, reg + at);
				x->actual = x->length;
				if (at == 0x500 || at == 0x101c) behind(at);
				if (at == 0x208) memset(reg + at, 0, 4);
				if (at == 0x400) reg[0x400] |= 128;
			}
		}
		udi_buf_free(x->data_buf);
		x->data_buf = NULL;
	} else if (!result && !x->ep_addr) {
		if (at == 0x1718) { memcpy(reg + at, &report, 4); report = 0; }
		x->data_buf = new_buffer(reg + at, x->length);
		x->actual = x->length;
	} else if (!result) {
		memset(frame, 0, 100);
		frame[0] = 76; frame[6] = 60; frame[11] = 64; frame[12] = 40;
		frame[20] = 8; frame[21] = 2;
		memcpy(frame + 24, r->b->eeprom + 4, 6);
		if (pick(8)) { frames_in++; memcpy(frame + 50, &frames_in, 4); } else frame[81] = 1;	/* a bad check sum */
		x->data_buf = new_buffer(frame, 84);
		x->actual = 84;
	}
	SAY("  ends ep %x result %d\n", x->ep_addr, result);
	completed(x, UDI_USB_RESULT_STATUS(result));
}

/* ---- the client ------------------------------------------------------------------- */
void udi_x_wlan_ctrl_ack(udi_x_wlan_ctrl_cb_t *c, udi_status_t st)
{
	CHECK(ctrl_out && c == &ctrl && !let_go);
	ctrl_out = 0;
	SAY("  control %d: %d\n", c->op, (int)st);
	if (st && r->fault) radio_on = 0;	/* told that it did not work */
	if (c->op == UDI_X_WLAN_CTRL_RADIO && st == UDI_OK) {
		radio_on = c->val[0];
		CHECK(word(0x1004) == (radio_on ? 12u : 0u));
		CHECK((word(0x1328) & 15) == (radio_on ? 2u : 0u));
	}
	if (c->op == UDI_X_WLAN_CTRL_SET_CHANNEL && st == UDI_OK)
		CHECK(rf[2] == c->chan.freq / 10 && (rf[3] & 15) == c->chan.freq % 10 && word(0x1004) == 12);
}
void udi_x_wlan_tx_ack(udi_x_wlan_tx_cb_t *t, udi_status_t st)
{
	unsigned i = (unsigned)(t - tx);
	CHECK(tx_out[i] == 1 && !let_go);
	tx_out[i] = 0;
	CHECK((st == UDI_OK) == (t->txs != UDI_X_WLAN_TXS_DROPPED));
	udi_buf_free(t->frame);
	t->frame = NULL;
	total[2 + (st == UDI_OK)]++;
}
void udi_x_wlan_rx_ind(udi_x_wlan_rx_cb_t *c)
{
	unsigned id;
	CHECK(!let_go && !waits(RX_BACK, 0));
	udi_buf_read(c->frame, 30, 4, &id);
	CHECK(id > last_up);
	last_up = id;
	frames_up++;
	add(RX_BACK, c, UDI_GCB(c));
}
void udi_x_wlan_event_ind(udi_x_wlan_event_cb_t *c)
{
	CHECK(!let_go);
	SAY("  event %d flags %d\n", c->event, c->flags);
	if (c->event == UDI_X_WLAN_EV_RADIO) { CHECK(c->flags == UDI_X_WLAN_EVF_STATE_LOST); lost_state = 1; total[4]++; }
	else CHECK(gone);
	add(EVENT_BACK, c, UDI_GCB(c));
}
void udi_x_wlan_unbind_ack(udi_x_wlan_bind_cb_t *c)
{
	unsigned i;
	CHECK(c == &bind_cb && unbinding && !n_work && !ctrl_out);
	for (i = 0; i < 40; i++) CHECK(!tx_out[i]);
	CHECK(gone || word(0x1004) == 0 || write_lost);
	let_go = 1;
}
static void control_now(void)
{
	memset(&ctrl.op, 0, sizeof ctrl - offsetof(udi_x_wlan_ctrl_cb_t, op));
	ctrl_out = 1;
	switch (lost_state ? 0 : pick(5)) {
	case 0:
		ctrl.op = UDI_X_WLAN_CTRL_RADIO;
		ctrl.val[0] = lost_state ? 0 : pick(3) > 0;
		if (lost_state) lost_state = 0;
		break;
	case 1: case 2:
		ctrl.op = UDI_X_WLAN_CTRL_SET_CHANNEL;
		ctrl.chan.freq = ctrl.chan.center1 = 2412 + 5 * pick(13);
		ctrl.chan.band = UDI_X_WLAN_BAND_2GHZ;
		break;
	case 3: ctrl.op = UDI_X_WLAN_CTRL_SET_BSSID; ctrl.addr[0] = 2; break;
	case 4: ctrl.op = UDI_X_WLAN_CTRL_SET_BSS; ctrl.val[0] = 0x15f; ctrl.flags = pick(4); break;
	}
	SAY("control %d %d\n", ctrl.op, (int)ctrl.val[0]);
	control(&ctrl);
}
static void send_now(void)
{
	static unsigned char f[2352];
	unsigned i = pick(40), n = pick(4) ? 24 + pick(400) : 600 + pick(1700);
	if (tx_out[i]) return;
	f[0] = 8; f[1] = 1;
	memcpy(f + 10, r->b->eeprom + 4, 6);
	memset(&tx[i].frame, 0, sizeof tx[i] - offsetof(udi_x_wlan_tx_cb_t, frame));
	tx[i].frame = new_buffer(f, n);
	tx[i].flags = pick(5) ? 0 : UDI_X_WLAN_TX_NO_ACK;
	tx[i].rates[0].phy = UDI_X_WLAN_PHY_LEGACY;
	tx[i].rates[0].nss = 1;
	tx[i].rates[0].mcs = 12;
	tx_out[i] = 1;
	UDI_GCB(&tx[i])->context = r;
	transmit(&tx[i]);
}
static void go_on(unsigned i)
{
	struct work w = work[i];
	udi_usbdi_xfer_cb_t *x = w.cb;
	udi_usbdi_pipe_cb_t *p = w.cb;
	unsigned j;
	/* An abort ends the transfers first. */
	if (w.kind == PIPE && p->op == UDI_USBDI_PIPE_ABORT && waits(XFER, p->ep_addr)) {
		for (j = 0; work[j].kind != XFER || ((udi_usbdi_xfer_cb_t *)work[j].cb)->ep_addr != p->ep_addr; j++) {}
		x = work[j].cb;
		work[j] = work[--n_work];
		end_transfer(x, UDI_USB_ABORTED);
		return;
	}
	work[i] = work[--n_work];
	switch (w.kind) {
	case XFER: end_transfer(x, gone ? UDI_USB_NO_DEVICE : failure() && (x->ep_addr || !pick(6)) ? failure() ? failure() : UDI_USB_STALL : 0); break;
	case PIPE:
		p->result = gone ? UDI_USB_NO_DEVICE : failure();
		if (p->op == UDI_USBDI_PIPE_CLEAR_HALT) out_of_step[p->ep_addr == 3] = p->result ? 2 : 0;
		SAY("  pipe op %d ep %x result %d\n", p->op, p->ep_addr, p->result);
		if (p->op == UDI_USBDI_PIPE_ABORT && !gone) p->result = 0;
		pipe_ack(p, UDI_USB_RESULT_STATUS(p->result));
		break;
	case TIMER: w.expired(w.gcb); break;
	case WRITTEN: w.written(w.gcb, w.buf); break;
	case RX_BACK: received(w.cb); break;
	case EVENT_BACK: notice_back(w.cb); break;
	case DETACH: detach(w.cb); break;
	}
}
static void *made(unsigned size) { udi_cb_t *c = calloc(1, size); c->context = r; live++; return c; }

static void once(unsigned s)
{
	unsigned i, end, may_unplug, limit;
	unsigned char *e;
	current = s;
	seed = s + 1;
	n_work = steps = gone = unsure = lost_state = write_lost = radio_on = ctrl_out = unbinding = let_go = frames_in = frames_up = last_up = 0;
	memset(tx_out, 0, sizeof tx_out); memset(out_of_step, 0, sizeof out_of_step); memset(in_row, 0, sizeof in_row);
	memset(reg, 0, sizeof reg); memset(bbp, 0, sizeof bbp); memset(rf, 0, sizeof rf);
	reg[0x400] = 128;
	bad_rate = pick(3) == 0 ? 0 : pick(4) ? (int)pick(30) : 100;
	bad_kind = pick(2) ? (int)pick(5) : -1;
	r = calloc(1, sizeof *r);
	r->b = calloc(1, sizeof *r->b + 8192);
	e = r->b->eeprom;
	memset(e, 255, 512);
	memcpy(e + 4, "\2\0\0\0\0\2", 6);
	e[52] = 17; e[53] = 5; e[54] = 0; e[58] = 27; e[68] = 11; e[72] = 4;
	memset(e + 82, 9, 14);
	r->input = (udi_ubit8_t *)(r->b + 1);
	r->output = r->input + USB_ROOM;
	r->x = made(sizeof *r->x); r->bulk = made(sizeof *r->bulk); r->pipe = made(sizeof *r->pipe);
	r->rx = made(sizeof *r->rx); r->notice = made(sizeof *r->notice);
	r->attached = r->bound = 1; r->in = 0x81; r->out = 3;
	UDI_GCB(&ctrl)->context = UDI_GCB(&bind_cb)->context = UDI_GCB(&detached)->context = r;
	end = 200 + pick(3000);
	may_unplug = pick(3) ? 0 : 1 + pick(end);
	/* the first start without failures */
	i = (unsigned)bad_rate; bad_rate = 0;
	ctrl.op = UDI_X_WLAN_CTRL_RADIO; memset(ctrl.val, 0, sizeof ctrl.val); ctrl.val[0] = 1; ctrl.vif_id = ctrl.link_id = 0; ctrl_out = 1;
	control(&ctrl);
	while (ctrl_out) { CHECK(steps++ < 20000); CHECK(n_work); go_on(0); }
	CHECK(radio_on);
	bad_rate = (int)i;
	SAY("seed %u: failures %d%% kind %d, %u steps\n", s, bad_rate, bad_kind, end);
	for (limit = steps + 60000, end += steps, may_unplug += may_unplug ? steps : 0; !let_go; steps++) {
		CHECK(steps < limit);
		if (steps < end && !ctrl_out && !pick(lost_state ? 5 : 60)) control_now();
		if (steps < end && !pick(8)) send_now();
		if (may_unplug == steps && !gone) { SAY("unplugged\n"); gone = 1; }
		if (gone == 1 && !waits(XFER, 0) && !waits(XFER, 3) && !waits(XFER, 0x81) && !waits(PIPE, 3) && !waits(PIPE, 0x81)) {
			gone = 2;
			detached.event = UDI_USBDI_EV_DETACHED;
			add(DETACH, &detached, UDI_GCB(&detached));
		}
		if (steps >= end && !unbinding && !pick(20)) {
			SAY("unbind\n");
			unbinding = 1;
			close_client(&bind_cb);
			continue;
		}
		/* A receiver that waits for a frame may be all there is. */
		if (n_work)
			go_on(pick(n_work));
		else if (!unbinding)
			CHECK(!ctrl_out && !r->tx && !r->waiting && (gone || lost_state || !radio_on || r->fault || !r->online));
		else
			CHECK(let_go);
	}
	CHECK(!r->bound && !r->b && !buffers && live == 3);
	udi_cb_free(UDI_GCB(r->x)); udi_cb_free(UDI_GCB(r->bulk)); udi_cb_free(UDI_GCB(r->pipe));
	total[5] += frames_in; total[6] += frames_up; total[7] += gone > 0;
	free(r);
}
int main(int argc, char **argv)
{
	unsigned i, first = argc > 2 ? (unsigned)atoi(argv[2]) : 0, n = argc > 1 ? (unsigned)atoi(argv[1]) : 300;
	verbose = argc > 3;
	setvbuf(stdout, NULL, _IOLBF, 0);
	for (i = first; i < first + n; i++) once(i);
	printf("PASS %u runs: %u and %u failed transfers in and out, %u frames sent and %u not, %u restarts asked for, %u of %u frames passed on, %u unplugged\n",
	       n, total[0], total[1], total[3], total[2], total[4], total[6], total[5], total[7]);
	return 0;
}
