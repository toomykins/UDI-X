/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_x_wlan client, serving wlanctl.h. */
#define UDI_X_WLAN_VERSION 0x091
#include <udi_env.h>
#include <udi_x_wlan.h>
#include "region_callback.h"
#include "wlanctl.h"

enum { WL_META = 1, WL_OPS = 1 };
enum { WL_CB_BIND = 1, WL_CB_CTRL, WL_CB_TX };
#define N_TX 40
#define ROOM 4096

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;
	udi_x_wlan_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	udi_buf_path_t path;
	int has_path;
} region_t;

/* The host and all regions run on the same thread. */
unsigned char wl_firmware[65536];
unsigned wl_firmware_size;
static region_t *bound;
static unsigned char mac[6];
static udi_x_wlan_ctrl_cb_t *ctrl;		/* unless the driver has it */
static long ctrl_status;
static udi_x_wlan_tx_cb_t *idle[N_TX];
static unsigned n_idle, n_made;
static struct frame { udi_x_wlan_tx_cb_t *cb; unsigned n; unsigned char bytes[ROOM]; } frames[N_TX];

/* ---- wlanctl.h -------------------------------------------------------- */

const unsigned char *wl_mac(void) { return bound != NULL ? mac : NULL; }
long wl_controlled(void) { return ctrl_status; }

static void send_control(udi_cb_t *gcb) { udi_x_wlan_ctrl_req(UDI_MCB(gcb, udi_x_wlan_ctrl_cb_t)); }

int wl_control(unsigned op, unsigned flags, unsigned value, unsigned frequency, const unsigned char *address)
{
	udi_x_wlan_ctrl_cb_t *cb = ctrl;
	unsigned i;

	if (bound == NULL || cb == NULL)
		return -1;
	ctrl = NULL;
	ctrl_status = -1;
	cb->op = (udi_ubit8_t)op;
	cb->cipher = cb->key_idx = cb->slot = cb->vif_id = cb->link_id = cb->reserved0 = 0;
	cb->flags = (udi_ubit8_t)flags;
	cb->buf = NULL;
	udi_memset(cb->addr, 0, sizeof cb->addr);
	for (i = 0; i < 6 && address != NULL; i++)
		cb->addr[i] = address[i];
	cb->val[0] = value;
	cb->val[1] = cb->val[2] = cb->val[3] = 0;
	udi_memset(&cb->chan, 0, sizeof cb->chan);
	if (frequency) {
		cb->chan.freq = cb->chan.center1 = (udi_ubit16_t)frequency;
		cb->chan.width = UDI_X_WLAN_BW_20;
		cb->chan.band = UDI_X_WLAN_BAND_2GHZ;
	}
	region_callback(UDI_GCB(cb), send_control);
	return 0;
}

static void frame_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_x_wlan_tx_cb_t *cb = UDI_MCB(gcb, udi_x_wlan_tx_cb_t);

	cb->frame = buf;
	udi_x_wlan_tx_req(cb);
}

static void send_frame(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	unsigned i;

	for (i = 0; UDI_GCB(frames[i].cb) != gcb; i++)
		;
	udi_buf_write(frame_written, gcb, frames[i].bytes, frames[i].n, NULL, 0, 0, r->path);
}

int wl_send(const unsigned char *frame, unsigned n, unsigned rate, int management)
{
	udi_x_wlan_tx_cb_t *cb;
	unsigned i;

	if (bound == NULL || n_idle == 0 || n > ROOM)
		return -1;
	cb = idle[--n_idle];
	for (i = 0; frames[i].cb != cb; i++)
		;
	udi_memcpy(frames[i].bytes, frame, n);
	frames[i].n = n;
	cb->flags = frame[4] & 1 ? UDI_X_WLAN_TX_NO_ACK : 0;
	udi_memset(cb->rates, 0, sizeof cb->rates);
	for (i = 0; i < UDI_X_WLAN_N_RATES; i++)
		cb->rates[i].phy = UDI_X_WLAN_PHY_NONE;
	cb->rates[0].phy = UDI_X_WLAN_PHY_LEGACY;
	cb->rates[0].mcs = (udi_ubit8_t)rate;
	cb->rates[0].nss = 1;
	cb->sta_slot = UDI_X_WLAN_NO_SLOT;
	cb->queue = management ? UDI_X_WLAN_Q_MGMT : UDI_X_WLAN_Q_BE;
	cb->tid = cb->vif_id = cb->link_id = 0;
	region_callback(UDI_GCB(cb), send_frame);
	return 0;
}

/* ---- udi_x_wlan client ops ---------------------------------------------- */

static void path_made(udi_cb_t *gcb, udi_buf_path_t path)
{
	region_t *r = gcb->context;

	r->path = path;
	r->has_path = 1;
	r->bind->meta_version = UDI_X_WLAN_VERSION;
	udi_x_wlan_bind_req(r->bind);
}

static void channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_wlan_bind_cb_t);
	udi_buf_path_alloc(path_made, UDI_GCB(r->bind));
}

static void image_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_x_wlan_fw_cb_t *cb = UDI_MCB(gcb, udi_x_wlan_fw_cb_t);

	cb->image = buf;
	udi_x_wlan_fw_ack(cb, UDI_OK);
}

static void fw_req(udi_x_wlan_fw_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	cb->image = NULL;
	if (wl_firmware_size == 0 || wl_firmware_size > cb->max_len)
		udi_x_wlan_fw_ack(cb, UDI_STAT_RESOURCE_UNAVAIL);
	else
		udi_buf_write(image_written, UDI_GCB(cb), wl_firmware, wl_firmware_size, NULL, 0, 0, r->path);
}

static void got_tx(udi_cb_t *gcb, udi_cb_t *made)
{
	region_t *r = gcb->context;
	udi_x_wlan_tx_cb_t *cb = UDI_MCB(made, udi_x_wlan_tx_cb_t);

	made->context = r;
	cb->frame = NULL;
	frames[n_made++].cb = cb;
	idle[n_idle++] = cb;
	if (n_made < N_TX) {
		udi_cb_alloc(got_tx, gcb, WL_CB_TX, gcb->channel);
		return;
	}
	bound = r;
	udi_channel_event_complete(r->channel, UDI_OK);
}

static void got_ctrl(udi_cb_t *gcb, udi_cb_t *made)
{
	made->context = gcb->context;
	ctrl = UDI_MCB(made, udi_x_wlan_ctrl_cb_t);
	n_made = n_idle = 0;
	udi_cb_alloc(got_tx, gcb, WL_CB_TX, gcb->channel);
}

static void bind_ack(udi_x_wlan_bind_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	if (status == UDI_OK && bound != NULL)
		status = UDI_STAT_CANNOT_BIND;		/* a second one */
	if (status != UDI_OK) {
		udi_channel_event_complete(r->channel, status);
		return;
	}
	udi_memcpy(mac, cb->mac_addr, sizeof mac);
	udi_cb_alloc(got_ctrl, UDI_GCB(cb), WL_CB_CTRL, UDI_GCB(cb)->channel);
}

static void ctrl_ack(udi_x_wlan_ctrl_cb_t *cb, udi_status_t status)
{
	ctrl = cb;
	ctrl_status = (long)status;
}

static void tx_ack(udi_x_wlan_tx_cb_t *cb, udi_status_t status)
{
	if (cb->frame != NULL)
		udi_buf_free(cb->frame);
	cb->frame = NULL;
	idle[n_idle++] = cb;
	wl_sent(status, cb->txs, cb->retries);
}

static void rx_ind(udi_x_wlan_rx_cb_t *cb)
{
	static unsigned char bytes[ROOM];
	unsigned n = cb->frame->buf_size;

	udi_assert(n <= ROOM);
	udi_buf_read(cb->frame, 0, n, bytes);
	udi_buf_free(cb->frame);
	cb->frame = NULL;
	wl_received(bytes, n, cb->rate.mcs, cb->rssi, cb->freq);
	udi_x_wlan_rx_res(cb);
}

static void event_ind(udi_x_wlan_event_cb_t *cb)
{
	wl_event(cb->event, cb->flags);
	udi_x_wlan_event_res(cb);
}

static void unbind_ack(udi_x_wlan_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	/* The driver has returned all requests before it lets go. */
	udi_assert(ctrl != NULL && n_idle == N_TX);
	udi_cb_free(UDI_GCB(ctrl));
	ctrl = NULL;
	while (n_idle > 0)
		udi_cb_free(UDI_GCB(idle[--n_idle]));
	udi_devmgmt_ack(r->unbind, 0, UDI_OK);
}

/* ---- management ----------------------------------------------------------- */

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}

static void management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && bound == r) {
		bound = NULL;
		r->unbind = cb;
		udi_x_wlan_unbind_req(r->bind);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (r->has_path)
		udi_buf_path_free(r->path);
	r->has_path = 0;
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	r->bind = NULL;
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_wlan_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, ctrl_ack, tx_ack, rx_ind, event_ind, fw_req
};
static udi_ubit8_t flags[8];
static udi_primary_init_t primary = { &mgmt, flags, 0, 0, sizeof(region_t), 0, 0 };
static udi_ops_init_t ops[] = {
	{ WL_OPS, WL_META, UDI_X_WLAN_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags },
	{ 0 }
};
static udi_cb_init_t cbs[] = {
	{ WL_CB_BIND, WL_META, UDI_X_WLAN_BIND_CB_NUM, 0, 0, NULL },
	{ WL_CB_CTRL, WL_META, UDI_X_WLAN_CTRL_CB_NUM, 0, 0, NULL },
	{ WL_CB_TX, WL_META, UDI_X_WLAN_TX_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
