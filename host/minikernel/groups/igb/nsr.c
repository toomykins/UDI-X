/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The udi_nic client behind nsr.h. The kernel and every region run on one
 * thread, so the test and the region share `nsr'. */
#define UDI_NIC_VERSION 0x101
#include <udi_env.h>
#include <udi_nic.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "nsr.h"

#define META_NIC	1

#define OPS_CTRL	1
#define OPS_TX		2
#define OPS_RX		3

#define CB_BIND		1
#define CB_STD		2
#define CB_CTRL		3
#define CB_INFO		4
#define CB_RX		5

#define TX_IDX		1		/* spawn indices */
#define RX_IDX		2

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *bound;
	udi_nic_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	udi_buf_path_t path;
	udi_channel_t tx_ch, rx_ch;
	udi_nic_cb_t *std;		/* enable, later unbind */
	udi_cb_t *work;			/* for test calls */
	udi_cb_t *pump;			/* builds transmit chains */
	udi_nic_ctrl_cb_t *ctrl;
	udi_nic_info_cb_t *info;
	udi_nic_tx_cb_t *idle;
	udi_nic_tx_cb_t *chain, *chain_end;
	udi_nic_rx_cb_t *held;
	unsigned nrx;
	int pumping;
} region_t;

nsr_t nsr;
static region_t *me;
static nsr_frame_t tx_frame[NSR_FRAMES], rx_frame[NSR_FRAMES];
static struct { unsigned command, len; unsigned char data[1024]; } request;

/* Run fn in the region. The one cb for this has to be back first: a function
 * clears `working' when it is done with it. */
static int working;

static void
call(void (*fn)(udi_cb_t *))
{
	mk_u64 end = mk_ticks + 1000;

	while (working && mk_ticks < end)
		(void)mk_udi_poll();
	if (working || me == NULL)
		mk_panic("igbnsr: no request possible");
	working = 1;
	region_callback(me->work, fn);
}

/* ---- transmit ----------------------------------------------------------------- */

static void pump(udi_cb_t *gcb);

static void
got_tx_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	region_t *r = gcb->context;
	udi_nic_tx_cb_t *cb = r->idle;

	r->idle = cb->chain;
	nsr.tx_idle--;
	nsr.tx_out++;
	cb->chain = NULL;
	cb->tx_buf = buf;
	cb->completion_urgent = FALSE;
	if (r->chain == NULL)
		r->chain = cb;
	else {
		if (r->chain == r->chain_end)
			nsr.chains++;
		r->chain_end->chain = cb;
	}
	r->chain_end = cb;
	pump(gcb);
}

/* Turn queued frames into one chain, as far as the transmit cbs go. */
static void
pump(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	udi_nic_tx_cb_t *chain = r->chain;
	nsr_frame_t *f;

	if (nsr.enabled && r->idle != NULL && nsr.tx_in != nsr.tx_out) {
		f = &tx_frame[nsr.tx_out % NSR_FRAMES];
		UDI_BUF_ALLOC(got_tx_buf, gcb, f->data, f->len, r->path);
		return;
	}
	r->chain = NULL;
	r->pumping = 0;
	if (chain != NULL)
		udi_nd_tx_req(chain);
}

static void
start_pump(region_t *r)
{
	if (r->pumping || !nsr.enabled || r->idle == NULL || nsr.tx_in == nsr.tx_out)
		return;
	r->pumping = 1;
	pump(r->pump);
}

static void
tx_rdy(udi_nic_tx_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		if (cb->tx_buf != NULL)
			udi_buf_free(cb->tx_buf);
		cb->tx_buf = NULL;
		cb->chain = r->idle;
		r->idle = cb;
		nsr.tx_idle++;
	}
	start_pump(r);
}

unsigned char *
nsr_tx_room(void)
{
	return nsr.tx_in - nsr.tx_out < NSR_FRAMES ?
	       tx_frame[nsr.tx_in % NSR_FRAMES].data : NULL;
}

void
nsr_tx(unsigned len)
{
	tx_frame[nsr.tx_in++ % NSR_FRAMES].len = len;
}

static void
go(udi_cb_t *gcb)
{
	working = 0;
	start_pump(gcb->context);
}
void nsr_tx_go(void) { call(go); }

/* ---- receive ------------------------------------------------------------------- */

static void
rx_ind(udi_nic_rx_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_nic_rx_cb_t *c;
	nsr_frame_t *f;

	for (c = cb; ; c = c->chain) {
		if (nsr.rx_in - nsr.rx_out == NSR_FRAMES)
			nsr.rx_lost++;
		else {
			f = &rx_frame[nsr.rx_in++ % NSR_FRAMES];
			f->len = (unsigned)c->rx_buf->buf_size;
			f->match = c->addr_match;
			f->status = c->rx_status;
			udi_buf_read(c->rx_buf, 0, f->len < NSR_MAX ? f->len : NSR_MAX,
				     f->data);
		}
		if (nsr.hold)
			nsr.rx_held++;
		if (c->chain == NULL)
			break;
	}
	if (nsr.hold) {
		c->chain = r->held;
		r->held = cb;
	} else
		udi_nd_rx_rdy(cb);
}

static void
release(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	udi_nic_rx_cb_t *cb = r->held;

	working = 0;
	nsr.hold = 0;
	nsr.rx_held = 0;
	r->held = NULL;
	if (cb != NULL)
		udi_nd_rx_rdy(cb);
}
void nsr_release(void) { call(release); }

nsr_frame_t *
nsr_rx(void)
{
	return nsr.rx_in != nsr.rx_out ? &rx_frame[nsr.rx_out++ % NSR_FRAMES] : NULL;
}

/* ---- control ---------------------------------------------------------------------- */

static void
enable(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	udi_nic_cb_t *cb = r->std;

	working = 0;
	r->std = NULL;
	udi_nd_enable_req(cb);
}

void
nsr_enable(void)
{
	nsr.enabling = 1;
	call(enable);
}

static void
enable_ack(udi_nic_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	r->std = cb;
	nsr.enable_status = status;
	nsr.enabled = status == UDI_OK;
	nsr.enabling = 0;
	start_pump(r);
}

/* The driver frees this cb. The unused transmit cbs go back to it. */
static void
got_disable(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	udi_nic_tx_cb_t *idle = r->idle;

	working = 0;
	nsr.enabled = 0;
	nsr.link = -1;
	udi_nd_disable_req(UDI_MCB(new_cb, udi_nic_cb_t));
	r->idle = NULL;
	nsr.tx_idle = 0;
	if (idle != NULL)
		udi_nd_tx_req(idle);
}

static void
disable(udi_cb_t *gcb)
{
	udi_cb_alloc(got_disable, gcb, CB_STD, gcb->channel);
}
void nsr_disable(void) { call(disable); }

static void
got_ctrl_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	region_t *r = gcb->context;
	udi_nic_ctrl_cb_t *cb = r->ctrl;

	working = 0;
	cb->command = (udi_ubit8_t)request.command;
	cb->indicator = 0;
	cb->data_buf = buf;
	r->ctrl = NULL;
	udi_nd_ctrl_req(cb);
}

static void
ctrl(udi_cb_t *gcb)
{
	if (request.len == 0)
		got_ctrl_buf(gcb, NULL);
	else
		UDI_BUF_ALLOC(got_ctrl_buf, gcb, request.data, request.len,
			      ((region_t *)gcb->context)->path);
}

void
nsr_ctrl(unsigned command, const void *data, unsigned len)
{
	request.command = command;
	request.len = len;
	udi_memcpy(request.data, data, len);
	nsr.ctrl_busy = 1;
	call(ctrl);
}

static void
ctrl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->data_buf != NULL) {
		if (cb->data_buf->buf_size >= 6)
			udi_buf_read(cb->data_buf, 0, 6, nsr.ctrl_data);
		udi_buf_free(cb->data_buf);
		cb->data_buf = NULL;
	}
	r->ctrl = cb;
	nsr.ctrl_status = status;
	nsr.ctrl_busy = 0;
}

static void
info(udi_cb_t *gcb)
{
	working = 0;
	udi_nd_info_req(((region_t *)gcb->context)->info, FALSE);
}

void
nsr_info(void)
{
	nsr.info_busy = 1;
	call(info);
}

static void
info_ack(udi_nic_info_cb_t *cb)
{
	nsr.info.active = cb->interface_is_active;
	nsr.info.link = cb->link_is_active;
	nsr.info.full = cb->is_full_duplex;
	nsr.info.mbps = cb->link_mbps;
	nsr.info.tx = cb->tx_packets;
	nsr.info.rx = cb->rx_packets;
	nsr.info.rx_errors = cb->rx_errors;
	nsr.info.tx_discards = cb->tx_discards;
	nsr.info.rx_overrun = cb->rx_overrun;
	nsr.info_busy = 0;
}

static void
status_ind(udi_nic_status_cb_t *cb)
{
	nsr.link = cb->event == UDI_NIC_LINK_UP;
	nsr.links++;
	udi_cb_free(UDI_GCB(cb));
}

/* ---- bind, in the order of the functions --------------------------------------------- */

static void
channel_event(udi_channel_event_cb_t *cb)
{
	udi_channel_t channel = UDI_GCB(cb)->channel;
	udi_ubit8_t event = cb->event;

	udi_channel_event_complete(cb, UDI_OK);
	if (event == UDI_CHANNEL_CLOSED)
		udi_channel_close(channel);
}

static void
got_rx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	region_t *r = gcb->context;

	r->rx_ch = channel;
	udi_nd_bind_req(r->bind, TX_IDX, RX_IDX);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	region_t *r = gcb->context;

	r->tx_ch = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, RX_IDX, OPS_RX, r);
}

static void
ctrl_channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		channel_event(cb);
		return;
	}
	me = r;
	nsr.link = -1;
	r->bound = cb;
	r->path = cb->params.parent_bound.path_handles[0];
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_nic_bind_cb_t);
	udi_channel_spawn(got_tx_channel, UDI_GCB(r->bind), UDI_GCB(cb)->channel, TX_IDX,
			  OPS_TX, r);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	udi_channel_t channel = gcb->channel;
	udi_index_t next = CB_STD;
	udi_nic_rx_cb_t *rx;

	new_cb->context = r;
	if (r->std == NULL)
		r->std = UDI_MCB(new_cb, udi_nic_cb_t);
	else if (r->work == NULL)
		r->work = new_cb;
	else if (r->pump == NULL) {
		r->pump = new_cb;
		next = CB_CTRL;
	} else if (r->ctrl == NULL) {
		r->ctrl = UDI_MCB(new_cb, udi_nic_ctrl_cb_t);
		next = CB_INFO;
	} else if (r->info == NULL) {
		r->info = UDI_MCB(new_cb, udi_nic_info_cb_t);
		next = CB_RX;
		channel = r->rx_ch;
	} else {
		rx = UDI_MCB(new_cb, udi_nic_rx_cb_t);
		rx->rx_buf = NULL;
		rx->chain = r->held;
		r->held = rx;
		if (++r->nrx == NSR_RX_CBS) {
			r->held = NULL;
			udi_nd_rx_rdy(rx);
			nsr.bound = 1;
			udi_channel_event_complete(r->bound, UDI_OK);
			return;
		}
		next = CB_RX;
		channel = r->rx_ch;
	}
	udi_cb_alloc(got_cb, gcb, next, channel);
}

static void
bind_ack(udi_nic_bind_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	if (status != UDI_OK) {
		udi_channel_event_complete(r->bound, status);
		return;
	}
	udi_memcpy(nsr.bind_mac, cb->mac_addr, 6);
	udi_cb_alloc(got_cb, UDI_GCB(cb), CB_STD, UDI_GCB(cb)->channel);
}

/* ---- unbind and management -------------------------------------------------------------- */

static void
unbind_ack(udi_nic_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	r->std = cb;
	nsr.unbound = 1;
	udi_devmgmt_ack(r->unbind, 0, status);
}

static void
usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_nic_cb_t *std = r->std;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || std == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	nsr.bound = nsr.enabled = 0;
	r->unbind = cb;
	r->std = NULL;
	udi_nd_unbind_req(std);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *tx;
	udi_nic_rx_cb_t *rx;

	/* The driver has freed what it held, and we free the rest. */
	while ((tx = r->idle) != NULL) {
		r->idle = tx->chain;
		udi_cb_free(UDI_GCB(tx));
	}
	while ((rx = r->held) != NULL) {
		r->held = rx->chain;
		if (rx->rx_buf != NULL)
			udi_buf_free(rx->rx_buf);
		udi_cb_free(UDI_GCB(rx));
	}
	if (r->ctrl == NULL)
		mk_printf("FAIL: the driver kept a control request at unbind\n");
	else
		udi_cb_free(UDI_GCB(r->ctrl));
	udi_cb_free(UDI_GCB(r->std));
	udi_cb_free(UDI_GCB(r->info));
	udi_cb_free(r->work);
	udi_cb_free(r->pump);
	udi_cb_free(UDI_GCB(r->bind));
	me = NULL;
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_nsr_ctrl_ops_t ctrl_ops = {
	ctrl_channel_event, bind_ack, unbind_ack, enable_ack, ctrl_ack, info_ack,
	status_ind
};
static udi_nsr_tx_ops_t tx_ops = { channel_event, tx_rdy };
static udi_nsr_rx_ops_t rx_ops = { channel_event, rx_ind, rx_ind };
static udi_ubit8_t flags[8];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(region_t), 0, 1
};
static udi_ops_init_t ops[] = {
	{OPS_CTRL, META_NIC, UDI_NSR_CTRL_OPS_NUM, 0, (udi_ops_vector_t *)&ctrl_ops, flags},
	{OPS_TX, META_NIC, UDI_NSR_TX_OPS_NUM, 0, (udi_ops_vector_t *)&tx_ops, flags},
	{OPS_RX, META_NIC, UDI_NSR_RX_OPS_NUM, 0, (udi_ops_vector_t *)&rx_ops, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{CB_BIND, META_NIC, UDI_NIC_BIND_CB_NUM, 0, 0, NULL},
	{CB_STD, META_NIC, UDI_NIC_STD_CB_NUM, 0, 0, NULL},
	{CB_CTRL, META_NIC, UDI_NIC_CTRL_CB_NUM, 0, 0, NULL},
	{CB_INFO, META_NIC, UDI_NIC_INFO_CB_NUM, 0, 0, NULL},
	{CB_RX, META_NIC, UDI_NIC_RX_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
