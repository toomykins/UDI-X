/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_x_serial client for several ports, serving ports.h. The kernel and every
 * region run on one thread, so the test reads the unit table directly. */
#define UDI_X_SERIAL_VERSION 0x091
#include <udi_env.h>
#include <udi_x_serial.h>
#include "mk.h"
#include "mk_udi.h"
#include "region_callback.h"
#include "ports.h"

#define SER_META	1
#define SER_OPS		1
#define SER_CB_BIND	1
#define SER_CB_DATA	2
#define SER_CB_CTRL	3
#define SER_CB_INFO	4

#define N_TX	32
#define N_HELD	8
#define RING	4096U

enum { IDLE, SENT, DONE };

struct region;

/* What has to outlive the region. */
typedef struct {
	struct region *r;		/* NULL: the port has gone */
	int bdf;
	unsigned port;
	int bound;
	struct port_info info;
	struct port_totals total;
	udi_ubit8_t ring[RING];
	unsigned head, tail;
	int ctrl[PORTS_CTRL], counting;	/* IDLE, SENT, DONE */
	unsigned status[PORTS_CTRL], modem[PORTS_CTRL];
	struct port_counters counters;
} unit_t;
static unit_t units[PORTS_MAX];
static int n_units;

typedef struct region {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;	/* the first bind */
	udi_x_serial_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	unit_t *u;
	int busy;				/* binding or unbinding */
	udi_x_serial_data_cb_t *tx[N_TX];	/* free ones */
	unsigned n_tx, made_tx;
	udi_x_serial_data_cb_t *held[N_HELD];	/* received, no room yet */
	unsigned n_held;
	udi_x_serial_ctrl_cb_t *ctrl[PORTS_CTRL];
	int n_ctrl;
	udi_x_serial_info_cb_t *info;
	char locator[8];
} region_t;

/* ---- ports.h ------------------------------------------------------------------ */

int
ports_find(int bdf, unsigned port)
{
	int i;

	for (i = 0; i < n_units; i++)
		if (units[i].bdf == bdf && units[i].port == port)
			return i;
	return -1;
}

int
ports_bound(int unit)
{
	return units[unit].r != NULL && units[unit].bound && !units[unit].r->busy;
}

int
ports_unbound(int unit)
{
	return units[unit].r == NULL || (!units[unit].bound && !units[unit].r->busy);
}

const struct port_info *ports_info(int unit) { return &units[unit].info; }
const struct port_totals *ports_totals(int unit) { return &units[unit].total; }

static void
send_data(udi_cb_t *gcb)
{
	udi_x_serial_tx_req(UDI_MCB(gcb, udi_x_serial_data_cb_t));
}

unsigned long
ports_write(int unit, const void *p, unsigned long len)
{
	unit_t *u = &units[unit];
	const udi_ubit8_t *from = p;
	unsigned long done = 0, n;

	while (ports_bound(unit) && u->r->n_tx > 0 && done < len) {
		udi_x_serial_data_cb_t *cb = u->r->tx[--u->r->n_tx];

		n = len - done;
		if (n > u->info.max_xfer)
			n = u->info.max_xfer;
		udi_memcpy(cb->data, from + done, n);
		cb->count = (udi_ubit8_t)n;
		cb->flags = 0;
		done += n;
		u->total.waiting++;
		region_callback(UDI_GCB(cb), send_data);
	}
	return done;
}

static void
return_rx(udi_cb_t *gcb)
{
	udi_x_serial_rx_res(UDI_MCB(gcb, udi_x_serial_data_cb_t));
}

/* 1 if the ring had room for the cb's bytes */
static int
store(unit_t *u, const udi_x_serial_data_cb_t *cb)
{
	unsigned i;

	if (RING - (u->tail - u->head) < cb->count)
		return 0;
	for (i = 0; i < cb->count; i++)
		u->ring[u->tail++ % RING] = cb->data[i];
	return 1;
}

int ports_readable(int unit) { return units[unit].head != units[unit].tail; }

unsigned long
ports_read(int unit, void *p, unsigned long len)
{
	unit_t *u = &units[unit];
	region_t *r = u->r;
	udi_ubit8_t *to = p;
	unsigned long n = 0;
	unsigned i;

	while (n < len && u->head != u->tail)
		to[n++] = u->ring[u->head++ % RING];
	while (r != NULL && r->n_held > 0 && store(u, r->held[0])) {
		region_callback(UDI_GCB(r->held[0]), return_rx);
		r->n_held--;
		for (i = 0; i < r->n_held; i++)
			r->held[i] = r->held[i + 1];
	}
	return n;
}

static void
send_ctrl(udi_cb_t *gcb)
{
	udi_x_serial_ctrl_req(UDI_MCB(gcb, udi_x_serial_ctrl_cb_t));
}

int
ports_ctrl(int unit, int n, const struct port_ctrl *req)
{
	unit_t *u = &units[unit];
	udi_x_serial_ctrl_cb_t *cb;

	if (!ports_bound(unit) || u->ctrl[n] != IDLE)
		return -1;
	cb = u->r->ctrl[n];
	cb->op = (udi_ubit8_t)req->op;
	cb->arg = (udi_ubit32_t)req->arg;
	cb->baud = (udi_ubit32_t)req->baud;
	cb->data_bits = (udi_ubit8_t)req->data_bits;
	cb->parity = (udi_ubit8_t)req->parity;
	cb->stop_bits = (udi_ubit8_t)req->stop_bits;
	cb->flow = (udi_ubit8_t)req->flow;
	cb->xoff_limit = cb->xon_limit = 0;
	cb->modem_mask = UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS;
	cb->modem = (udi_ubit8_t)(req->arg & cb->modem_mask);
	u->ctrl[n] = SENT;
	region_callback(UDI_GCB(cb), send_ctrl);
	return 0;
}

int
ports_ctrl_done(int unit, int n, unsigned *status, unsigned *modem)
{
	unit_t *u = &units[unit];

	if (u->ctrl[n] != DONE)
		return 0;
	u->ctrl[n] = IDLE;
	*status = u->status[n];
	*modem = u->modem[n];
	return 1;
}

int
ports_ctrl_abort(int unit, int n)
{
	unit_t *u = &units[unit];

	if (!ports_bound(unit) || u->ctrl[n] != SENT)
		return -1;
	udi_channel_op_abort(UDI_GCB(u->r->bind)->channel,
			     UDI_GCB(u->r->ctrl[n]));
	return 0;
}

static void
send_info(udi_cb_t *gcb)
{
	udi_x_serial_info_req(UDI_MCB(gcb, udi_x_serial_info_cb_t));
}

int
ports_get_counters(int unit)
{
	unit_t *u = &units[unit];

	if (!ports_bound(unit) || u->counting != IDLE)
		return -1;
	u->counting = SENT;
	region_callback(UDI_GCB(u->r->info), send_info);
	return 0;
}

int
ports_counters_done(int unit, struct port_counters *c)
{
	unit_t *u = &units[unit];

	if (u->counting != DONE)
		return 0;
	u->counting = IDLE;
	*c = u->counters;
	return 1;
}

static void
start_unbind(udi_cb_t *gcb)
{
	region_t *r = gcb->context;

	/* the driver waits for its receive control blocks */
	while (r->n_held > 0)
		udi_x_serial_rx_res(r->held[--r->n_held]);
	udi_x_serial_unbind_req(r->bind);
}

static void
start_bind(udi_cb_t *gcb)
{
	udi_x_serial_bind_cb_t *cb = UDI_MCB(gcb, udi_x_serial_bind_cb_t);

	cb->meta_version = UDI_X_SERIAL_VERSION;
	udi_x_serial_bind_req(cb);
}

int
ports_unbind(int unit)
{
	region_t *r = units[unit].r;

	if (!ports_bound(unit))
		return -1;
	r->busy = 1;
	region_callback(UDI_GCB(r->bind), start_unbind);
	return 0;
}

int
ports_bind(int unit)
{
	region_t *r = units[unit].r;

	if (r == NULL || units[unit].bound || r->busy)
		return -1;
	r->busy = 1;
	region_callback(UDI_GCB(r->bind), start_bind);
	return 0;
}

extern void _udi_devmgmt_req(_udi_dev_node_t *node, udi_ubit8_t op, udi_ubit8_t parent_ID,
			     _udi_devmgmt_context_t *context);
static _udi_devmgmt_context_t power;
static int power_busy;

static void
power_done(_udi_devmgmt_context_t *context)
{
	(void)context;
	power_busy = 0;
}

int
ports_power(int unit, int suspend)
{
	_udi_channel_t *channel;

	if (!ports_bound(unit) || power_busy)
		return -1;
	channel = (_udi_channel_t *)UDI_GCB(units[unit].r->bind)->channel;
	power_busy = 1;
	power.callback = power_done;
	_udi_devmgmt_req(channel->chan_region->reg_node->parent_node,
			 suspend ? UDI_DMGMT_SUSPEND : UDI_DMGMT_RESUME, 0, &power);
	return 0;
}

int ports_power_done(void) { return !power_busy; }

/* ---- udi_x_serial client ops --------------------------------------------------- */

static void
got_locator(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	region_t *r = gcb->context;
	_udi_dev_node_t *node = ((_udi_channel_t *)gcb->channel)->chan_region->reg_node;
	udi_channel_event_cb_t *event = r->channel;
	unit_t *u;

	if (type != UDI_ATTR_STRING || len != 4 || r->locator[1] != '.' ||
	    n_units == PORTS_MAX) {
		r->channel = NULL;
		udi_channel_event_complete(event, UDI_STAT_CANNOT_BIND);
		return;
	}
	u = r->u = &units[n_units++];
	u->r = r;
	u->port = 8 * (unsigned)(r->locator[0] - '0') + (unsigned)(r->locator[2] - '0');
	u->bdf = mk_udi_node_bdf(node->parent_node);
	start_bind(UDI_GCB(r->bind));
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_serial_bind_cb_t);
	udi_instance_attr_get(got_locator, UDI_GCB(r->bind), "address_locator", 0,
			      r->locator, sizeof r->locator);
}

/* the first bind ends once every control block is allocated */
static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	udi_channel_event_cb_t *event = r->channel;
	unsigned want = r->u->info.max_req > 0 && r->u->info.max_req < N_TX ?
		r->u->info.max_req : N_TX;

	if (new_cb != NULL) {
		new_cb->context = r;
		if (r->made_tx < want) {
			r->tx[r->n_tx++] = UDI_MCB(new_cb, udi_x_serial_data_cb_t);
			r->made_tx++;
		} else if (r->n_ctrl < PORTS_CTRL)
			r->ctrl[r->n_ctrl++] = UDI_MCB(new_cb, udi_x_serial_ctrl_cb_t);
		else
			r->info = UDI_MCB(new_cb, udi_x_serial_info_cb_t);
	}
	if (r->info == NULL) {
		udi_cb_alloc(got_cb, gcb, r->made_tx < want ? SER_CB_DATA :
			     r->n_ctrl < PORTS_CTRL ? SER_CB_CTRL : SER_CB_INFO, gcb->channel);
		return;
	}
	r->u->bound = 1;
	r->channel = NULL;
	udi_channel_event_complete(event, UDI_OK);
}

static void
bind_ack(udi_x_serial_bind_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_channel_event_cb_t *event = r->channel;
	unit_t *u = r->u;

	if (status == UDI_OK && (cb->n_ind > N_HELD || cb->max_xfer == 0 ||
	    cb->max_xfer > UDI_X_SERIAL_DATA_MAX))
		status = UDI_STAT_CANNOT_BIND;
	r->busy = 0;
	if (status != UDI_OK) {
		r->channel = NULL;
		if (event != NULL)
			udi_channel_event_complete(event, status);
		return;
	}
	u->info.kind = cb->kind;
	u->info.type = cb->type;
	u->info.fifo = cb->fifo_size;
	u->info.max_req = cb->max_req;
	u->info.max_xfer = cb->max_xfer;
	u->info.max_baud = cb->max_baud;
	if (event != NULL)
		got_cb(UDI_GCB(cb), NULL);
	else
		u->bound = 1;
}

static void
unbind_ack(udi_x_serial_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = r->unbind;

	r->u->bound = r->busy = 0;
	if (m != NULL) {
		r->unbind = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
}

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	unit_t *u = r->u;
	int n = 0;

	while (r->ctrl[n] != cb)
		n++;
	u->status[n] = (unsigned)status;
	u->modem[n] = cb->modem;
	u->ctrl[n] = DONE;
}

static void
tx_ack(udi_x_serial_data_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	struct port_totals *t = &r->u->total;

	t->waiting--;
	t->tx_bytes += cb->count;
	if (status == UDI_OK)
		t->ok++;
	else if (status == UDI_STAT_TERMINATED)
		t->terminated++;
	else if (status == UDI_STAT_ABORTED)
		t->aborted++;
	else
		t->failed++;
	r->tx[r->n_tx++] = cb;
}

static void
rx_ind(udi_x_serial_data_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	r->u->total.rx_flags |= cb->flags;
	if (r->n_held > 0 || !store(r->u, cb))
		r->held[r->n_held++] = cb;
	else
		udi_x_serial_rx_res(cb);
}

static void
info_ack(udi_x_serial_info_cb_t *cb, udi_status_t status)
{
	unit_t *u = ((region_t *)UDI_GCB(cb)->context)->u;

	u->counters.rx = cb->rx_bytes;
	u->counters.tx = cb->tx_bytes;
	u->counters.breaks = cb->breaks;
	u->counters.errors = (unsigned long)cb->overruns + cb->sw_overruns +
		cb->parity_errs + cb->framing_errs + cb->breaks + (status != UDI_OK);
	u->counting = DONE;
}

/* ---- management ------------------------------------------------------------------ */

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

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->u != NULL && r->u->bound && r->unbind == NULL) {
		r->unbind = cb;
		if (!r->busy) {
			r->busy = 1;
			start_unbind(UDI_GCB(r->bind));
		}
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
cleanup(udi_mgmt_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (r->u != NULL)
		r->u->r = NULL;
	if (r->n_tx != r->made_tx)
		mk_printf("FAIL: octmap: the driver kept %u requests at unbind\n",
			  r->made_tx - r->n_tx);
	while (r->n_tx > 0)
		udi_cb_free(UDI_GCB(r->tx[--r->n_tx]));
	while (r->n_ctrl > 0)
		udi_cb_free(UDI_GCB(r->ctrl[--r->n_ctrl]));
	if (r->info != NULL)
		udi_cb_free(UDI_GCB(r->info));
	if (r->bind != NULL)
		udi_cb_free(UDI_GCB(r->bind));
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_x_serial_client_ops_t client = {
	channel_event, bind_ack, unbind_ack, ctrl_ack, tx_ack, rx_ind, info_ack
};
static udi_ubit8_t flags[7];
static udi_primary_init_t primary = {
	&mgmt, flags, 0, 0, sizeof(region_t), 0, 0
};
static udi_ops_init_t ops[] = {
	{SER_OPS, SER_META, UDI_X_SERIAL_CLIENT_OPS_NUM, 0, (udi_ops_vector_t *)&client, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{SER_CB_BIND, SER_META, UDI_X_SERIAL_BIND_CB_NUM, 0, 0, NULL},
	{SER_CB_DATA, SER_META, UDI_X_SERIAL_DATA_CB_NUM, 0, 0, NULL},
	{SER_CB_CTRL, SER_META, UDI_X_SERIAL_CTRL_CB_NUM, 0, 0, NULL},
	{SER_CB_INFO, SER_META, UDI_X_SERIAL_INFO_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
