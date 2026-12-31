/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_x_serial client for several ports, serving qt_serial.h. */
#include <string.h>
#define UDI_X_SERIAL_VERSION 0x091
#include <udi_env.h>
#include <udi_x_serial.h>
#include "host.h"
#include "region_callback.h"
#include "qt_serial.h"

/* env/common/udi_MA_util.c. No header declares it. */
void _udi_sync_devmgmt_req(_udi_dev_node_t *node, _OSDEP_EVENT_T *event, udi_status_t *status,
			   udi_ubit8_t *flags, udi_ubit8_t mgmt_op, udi_ubit8_t parent_ID);

#define SER_META	1
#define SER_OPS		1
#define SER_CB_BIND	1
#define SER_CB_DATA	2
#define SER_CB_CTRL	3
#define SER_CB_INFO	4

#define N_PORTS		16
#define N_TX		32
#define N_HELD		8
#define N_CTRL		MK_SERIAL_CTRLS
#define RING		1024U		/* small, for tests of flow control */

enum { IDLE, SENT, DONE };

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;	/* the first bind */
	udi_x_serial_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	int port;				/* -1: none */
	int busy;				/* binding or unbinding */
	udi_x_serial_data_cb_t *tx[N_TX];	/* those the driver has not */
	unsigned n_tx, made_tx;
	udi_x_serial_data_cb_t *held[N_HELD];	/* received, no room yet */
	unsigned n_held;
	udi_x_serial_ctrl_cb_t *ctrl[N_CTRL];
	unsigned n_ctrl;
	udi_x_serial_info_cb_t *info;
	char locator[8];
} region_t;

/* The host and all regions run on the same thread. */
static struct port {
	region_t *r;			/* NULL: the driver has gone */
	const char *device;
	char locator[8];
	int bound;
	struct mk_serial_info info;
	struct mk_serial_tx tx;
	unsigned flags;
	udi_ubit8_t ring[RING];
	unsigned head, tail;
	int ctrl[N_CTRL], counting;	/* IDLE, SENT, DONE */
	struct mk_serial_reply reply[N_CTRL];
	struct mk_serial_counters counters;
} ports[N_PORTS];
static int n_ports;

/* ---- qt_serial.h ---------------------------------------------------------- */

int
qt_serial(const char *device, const char *locator)
{
	int i;

	for (i = 0; i < n_ports; i++)
		if (!strcmp(ports[i].device, device) && !strcmp(ports[i].locator, locator))
			return i;
	return -1;
}

int
qt_serial_bound(int port)
{
	return port >= 0 && ports[port].r != NULL && ports[port].bound && !ports[port].r->busy;
}

const struct mk_serial_info *qt_serial_info(int port) { return &ports[port].info; }
const struct mk_serial_tx *qt_serial_tx(int port) { return &ports[port].tx; }

unsigned
qt_serial_flags(int port)
{
	unsigned flags = ports[port].flags;

	ports[port].flags = 0;
	return flags;
}

static void
send_data(udi_cb_t *gcb)
{
	udi_x_serial_tx_req(UDI_MCB(gcb, udi_x_serial_data_cb_t));
}

unsigned long
qt_serial_write(int port, const void *p, unsigned long len)
{
	struct port *u = &ports[port];
	const udi_ubit8_t *from = p;
	unsigned long done = 0, n;

	while (qt_serial_bound(port) && u->r->n_tx > 0 && done < len) {
		udi_x_serial_data_cb_t *cb = u->r->tx[--u->r->n_tx];

		n = len - done;
		if (n > u->info.max_xfer)
			n = u->info.max_xfer;
		udi_memcpy(cb->data, from + done, n);
		cb->count = (udi_ubit8_t)n;
		cb->flags = 0;
		done += n;
		u->tx.waiting++;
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
store(struct port *u, const udi_x_serial_data_cb_t *cb)
{
	unsigned i;

	if (RING - (u->tail - u->head) < cb->count)
		return 0;
	for (i = 0; i < cb->count; i++)
		u->ring[u->tail++ % RING] = cb->data[i];
	return 1;
}

unsigned long
qt_serial_read(int port, void *p, unsigned long len)
{
	struct port *u = &ports[port];
	region_t *r = u->r;
	udi_ubit8_t *to = p;
	unsigned long n = 0;
	unsigned i;

	while (n < len && u->head != u->tail)
		to[n++] = u->ring[u->head++ % RING];
	while (r != NULL && r->n_held > 0 && !r->busy && store(u, r->held[0])) {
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

static int
control(int port, unsigned slot, unsigned op, unsigned long arg, const struct mk_serial_line *line)
{
	struct port *u = &ports[port];
	udi_x_serial_ctrl_cb_t *cb;

	if (!qt_serial_bound(port) || u->ctrl[slot] == SENT)
		return -1;
	cb = u->r->ctrl[slot];
	cb->op = (udi_ubit8_t)op;
	cb->arg = (udi_ubit32_t)arg;
	cb->baud = (udi_ubit32_t)line->baud;
	cb->data_bits = (udi_ubit8_t)line->data_bits;
	cb->parity = (udi_ubit8_t)line->parity;
	cb->stop_bits = (udi_ubit8_t)line->stop_bits;
	cb->flow = (udi_ubit8_t)line->flow;
	cb->xoff_limit = (udi_ubit16_t)line->xoff_limit;
	cb->xon_limit = (udi_ubit16_t)line->xon_limit;
	cb->xon_char = cb->xoff_char = 0;
	cb->modem_mask = UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS;
	cb->modem = (udi_ubit8_t)(arg & cb->modem_mask);
	u->ctrl[slot] = SENT;
	region_callback(UDI_GCB(cb), send_ctrl);
	return 0;
}

int
qt_serial_ctrl(int port, unsigned slot, unsigned op, unsigned long arg)
{
	static const struct mk_serial_line line = {
		.baud = 9600, .data_bits = 8, .parity = UDI_X_SERIAL_PARITY_NONE, .stop_bits = UDI_X_SERIAL_STOP_1
	};

	return control(port, slot, op, arg, &line);
}

int
qt_serial_set_line(int port, unsigned slot, const struct mk_serial_line *line)
{
	return control(port, slot, UDI_X_SERIAL_CTRL_SET_LINE, 0, line);
}

const struct mk_serial_reply *
qt_serial_reply(int port, unsigned slot)
{
	return ports[port].ctrl[slot] == DONE ? &ports[port].reply[slot] : NULL;
}

int
qt_serial_abort(int port, unsigned slot)
{
	struct port *u = &ports[port];

	if (!qt_serial_bound(port) || u->ctrl[slot] != SENT)
		return -1;
	udi_channel_op_abort(UDI_GCB(u->r->bind)->channel, UDI_GCB(u->r->ctrl[slot]));
	return 0;
}

static void
send_info(udi_cb_t *gcb)
{
	udi_x_serial_info_req(UDI_MCB(gcb, udi_x_serial_info_cb_t));
}

int
qt_serial_ask_counters(int port)
{
	struct port *u = &ports[port];

	if (!qt_serial_bound(port) || u->counting == SENT)
		return -1;
	u->counting = SENT;
	region_callback(UDI_GCB(u->r->info), send_info);
	return 0;
}

const struct mk_serial_counters *
qt_serial_counters(int port)
{
	return ports[port].counting == DONE ? &ports[port].counters : NULL;
}

static void
start_unbind(udi_cb_t *gcb)
{
	region_t *r = gcb->context;

	/* The driver waits for its receive control blocks. */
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
qt_serial_unbind(int port)
{
	region_t *r = ports[port].r;

	if (!qt_serial_bound(port))
		return -1;
	r->busy = 1;
	region_callback(UDI_GCB(r->bind), start_unbind);
	return 0;
}

int
qt_serial_bind(int port)
{
	region_t *r = ports[port].r;

	if (r == NULL || ports[port].bound || r->busy)
		return -1;
	r->busy = 1;
	region_callback(UDI_GCB(r->bind), start_bind);
	return 0;
}

unsigned long
qt_serial_power(int port, int resume)
{
	_udi_channel_t *channel = UDI_GCB(ports[port].r->bind)->channel;
	_OSDEP_EVENT_T event;
	udi_status_t status;
	udi_ubit8_t ack_flags;

	_OSDEP_EVENT_INIT(&event);
	_udi_sync_devmgmt_req(channel->chan_region->reg_node->parent_node, &event, &status, &ack_flags,
			      resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0);
	return status;
}

/* ---- udi_x_serial client ops ---------------------------------------------- */

static void
got_locator(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	region_t *r = gcb->context;
	_udi_dev_node_t *driver = ((_udi_channel_t *)gcb->channel)->chan_region->reg_node->parent_node;
	const struct qt_child *child = qt_node_child(driver);
	const char *device = child != NULL ? qt_child_name(child) : "";
	int port;

	if (type != UDI_ATTR_STRING || len == 0)
		r->locator[0] = 0;
	port = qt_serial(device, r->locator);
	if (port < 0 && n_ports < N_PORTS) {
		port = n_ports++;
		ports[port].device = device;
		strcpy(ports[port].locator, r->locator);
	}
	if (port < 0 || ports[port].r != NULL) {
		udi_channel_event_complete(r->channel, UDI_STAT_CANNOT_BIND);
		return;
	}
	r->port = port;
	ports[port].r = r;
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
	r->port = -1;
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_serial_bind_cb_t);
	udi_instance_attr_get(got_locator, UDI_GCB(r->bind), "address_locator", 0, r->locator, sizeof r->locator);
}

/* The first bind ends once every control block is allocated. */
static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;
	udi_channel_event_cb_t *event = r->channel;
	unsigned most = ports[r->port].info.max_req, want = most > 0 && most < N_TX ? most : N_TX;

	if (new_cb != NULL) {
		new_cb->context = r;
		if (r->made_tx < want) {
			r->tx[r->n_tx++] = UDI_MCB(new_cb, udi_x_serial_data_cb_t);
			r->made_tx++;
		} else if (r->n_ctrl < N_CTRL)
			r->ctrl[r->n_ctrl++] = UDI_MCB(new_cb, udi_x_serial_ctrl_cb_t);
		else
			r->info = UDI_MCB(new_cb, udi_x_serial_info_cb_t);
	}
	if (r->info == NULL) {
		udi_cb_alloc(got_cb, gcb, r->made_tx < want ? SER_CB_DATA :
			     r->n_ctrl < N_CTRL ? SER_CB_CTRL : SER_CB_INFO, gcb->channel);
		return;
	}
	ports[r->port].bound = 1;
	r->channel = NULL;
	udi_channel_event_complete(event, UDI_OK);
}

static void
bind_ack(udi_x_serial_bind_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_channel_event_cb_t *event = r->channel;
	struct port *u = &ports[r->port];

	r->busy = 0;
	if (status != UDI_OK) {
		if (event != NULL) {
			r->channel = NULL;
			u->r = NULL;
			r->port = -1;
			udi_channel_event_complete(event, status);
		}
		return;
	}
	udi_assert(cb->n_ind <= N_HELD && cb->max_xfer > 0 && cb->max_xfer <= UDI_X_SERIAL_DATA_MAX);
	u->info.kind = cb->kind;
	u->info.type = cb->type;
	u->info.caps = cb->caps;
	u->info.fifo = cb->fifo_size;
	u->info.max_req = cb->max_req;
	u->info.max_xfer = cb->max_xfer;
	u->info.min_baud = cb->min_baud;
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

	/* The driver has returned all requests before it lets go. */
	udi_assert(r->n_tx == r->made_tx);
	ports[r->port].bound = r->busy = 0;
	if (m != NULL) {
		r->unbind = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
}

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	struct port *u = &ports[r->port];
	int n = 0;

	while (r->ctrl[n] != cb)
		n++;
	u->reply[n].status = (unsigned)status;
	u->reply[n].baud = cb->baud;
	u->reply[n].modem = cb->modem;
	u->ctrl[n] = DONE;
}

static void
tx_ack(udi_x_serial_data_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	struct mk_serial_tx *t = &ports[r->port].tx;

	t->waiting--;
	t->bytes += cb->count;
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
	struct port *u = &ports[r->port];

	u->flags |= cb->flags;
	if (!r->busy && (r->n_held > 0 || !store(u, cb)))
		r->held[r->n_held++] = cb;
	else
		udi_x_serial_rx_res(cb);
}

static void
info_ack(udi_x_serial_info_cb_t *cb, udi_status_t status)
{
	struct port *u = &ports[((region_t *)UDI_GCB(cb)->context)->port];

	(void)status;
	u->counters.rx = cb->rx_bytes;
	u->counters.tx = cb->tx_bytes;
	u->counters.errors = (unsigned long)cb->overruns + cb->sw_overruns + cb->parity_errs +
		cb->framing_errs + cb->breaks;
	u->counters.sw_overruns = cb->sw_overruns;
	u->counters.breaks = cb->breaks;
	u->counting = DONE;
}

/* ---- management ------------------------------------------------------------ */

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
	if (op == UDI_DMGMT_UNBIND && r->port >= 0 && ports[r->port].bound && r->unbind == NULL) {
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

	if (r->port >= 0)
		ports[r->port].r = NULL;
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
