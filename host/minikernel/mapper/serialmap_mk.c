/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Minimal udi_x_serial client, serving mk_serial.h. */
#define UDI_X_SERIAL_VERSION 0x091
#include <udi_env.h>
#include <udi_x_serial.h>
#include "region_callback.h"
#include "mk_serial.h"

#define SER_META	1
#define SER_OPS		1
#define SER_CB_BIND	1
#define SER_CB_DATA	2
#define SER_CB_CTRL	3
#define SER_CB_INFO	4

#define N_TX	32
#define N_HELD	8
#define RING	8192U

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *channel;	/* the first bind */
	udi_x_serial_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	int bound, busy;			/* busy: binding or unbinding */
	int refused;				/* after its bind_ack: unbinding */
	udi_x_serial_data_cb_t *tx[N_TX];	/* free ones */
	unsigned n_tx, made_tx;
	udi_x_serial_ctrl_cb_t *ctrl[MK_SERIAL_CTRLS];	/* by slot */
	unsigned made_ctrl;
	udi_x_serial_info_cb_t *info;
} serial_region_t;

/* The kernel and all regions run on the same thread. */
static serial_region_t *port;
static struct mk_serial_info info;
static struct mk_serial_tx tx;
static udi_ubit8_t ring[RING];
static unsigned head, tail, rx_flags;
static udi_x_serial_data_cb_t *held[N_HELD];
static unsigned n_held;
static udi_x_serial_data_cb_t *last_tx;	/* until it is answered */
static struct {
	int busy, done;
	enum mk_serial_status status;
	struct mk_serial_reply reply;
} ctrl[MK_SERIAL_CTRLS];
static struct { int busy, done; struct mk_serial_counters c; } counters;
static int removing, removed;

extern void _udi_MA_unbind(_udi_dev_node_t *node, _udi_generic_call_t *callback,
			   void *callbackarg);
/* env/common/udi_MA_util.c exports it, but no header declares it. */
extern void _udi_sync_devmgmt_req(_udi_dev_node_t *node, _OSDEP_EVENT_T *event,
				  udi_status_t *status, udi_ubit8_t *ack_flags,
				  udi_ubit8_t mgmt_op, udi_ubit8_t parent_id);

/* ---- mk_serial.h --------------------------------------------------------- */

int
mk_serial_ready(void)
{
	return port != NULL && port->bound && !port->busy;
}

const struct mk_serial_info *
mk_serial_info(void)
{
	return &info;
}

const struct mk_serial_tx *
mk_serial_tx(void)
{
	return &tx;
}

static void
send_data(udi_cb_t *gcb)
{
	udi_x_serial_tx_req(UDI_MCB(gcb, udi_x_serial_data_cb_t));
}

unsigned long
mk_serial_write(const void *p, unsigned long len)
{
	const udi_ubit8_t *from = p;
	unsigned long done = 0, n;

	while (mk_serial_ready() && port->n_tx > 0 && done < len) {
		udi_x_serial_data_cb_t *cb = port->tx[--port->n_tx];

		n = len - done;
		if (n > info.max_xfer)
			n = info.max_xfer;
		udi_memcpy(cb->data, from + done, n);
		cb->count = (udi_ubit8_t)n;
		cb->flags = 0;
		done += n;
		tx.waiting++;
		last_tx = cb;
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
store(const udi_x_serial_data_cb_t *cb)
{
	unsigned i;

	if (RING - (tail - head) < cb->count)
		return 0;
	for (i = 0; i < cb->count; i++)
		ring[tail++ % RING] = cb->data[i];
	return 1;
}

unsigned long
mk_serial_read(void *p, unsigned long len)
{
	udi_ubit8_t *to = p;
	unsigned long n = 0;
	unsigned i;

	while (n < len && head != tail)
		to[n++] = ring[head++ % RING];
	while (n_held > 0 && store(held[0])) {
		region_callback(UDI_GCB(held[0]), return_rx);
		n_held--;
		for (i = 0; i < n_held; i++)
			held[i] = held[i + 1];
	}
	return n;
}

unsigned
mk_serial_held(void)
{
	return n_held;
}

unsigned
mk_serial_rx_flags(void)
{
	return rx_flags;
}

static void
send_ctrl(udi_cb_t *gcb)
{
	udi_x_serial_ctrl_req(UDI_MCB(gcb, udi_x_serial_ctrl_cb_t));
}

static int
start_ctrl(unsigned slot, unsigned op, unsigned long arg, const struct mk_serial_line *line)
{
	udi_x_serial_ctrl_cb_t *cb;

	if (!mk_serial_ready() || slot >= MK_SERIAL_CTRLS || ctrl[slot].busy)
		return -1;
	cb = port->ctrl[slot];
	cb->op = (udi_ubit8_t)op;
	cb->arg = (udi_ubit32_t)arg;
	cb->baud = (udi_ubit32_t)line->baud;
	cb->data_bits = (udi_ubit8_t)line->data_bits;
	cb->parity = (udi_ubit8_t)line->parity;
	cb->stop_bits = (udi_ubit8_t)line->stop_bits;
	cb->flow = (udi_ubit8_t)line->flow;
	cb->xoff_limit = (udi_ubit16_t)line->xoff_limit;
	cb->xon_limit = (udi_ubit16_t)line->xon_limit;
	cb->modem_mask = UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS;
	cb->modem = (udi_ubit8_t)(arg & cb->modem_mask);
	ctrl[slot].busy = 1;
	ctrl[slot].done = 0;
	region_callback(UDI_GCB(cb), send_ctrl);
	return 0;
}

int
mk_serial_ctrl(unsigned slot, unsigned op, unsigned long arg)
{
	static const struct mk_serial_line line = {
		9600, 8, UDI_X_SERIAL_PARITY_NONE, UDI_X_SERIAL_STOP_1, UDI_X_SERIAL_FLOW_NONE, 0, 0
	};

	return start_ctrl(slot, op, arg, &line);
}

int
mk_serial_set_line(unsigned slot, const struct mk_serial_line *line)
{
	return start_ctrl(slot, UDI_X_SERIAL_CTRL_SET_LINE, 0, line);
}

const struct mk_serial_reply *
mk_serial_reply(unsigned slot)
{
	return &ctrl[slot].reply;
}

int
mk_serial_ctrl_done(unsigned slot, enum mk_serial_status *status)
{
	if (!ctrl[slot].busy || !ctrl[slot].done)
		return 0;
	*status = ctrl[slot].status;
	ctrl[slot].busy = 0;
	return 1;
}

static int
abort_op(udi_cb_t *gcb)
{
	udi_channel_op_abort(UDI_GCB(port->bind)->channel, gcb);
	return 0;
}

int
mk_serial_abort(unsigned slot)
{
	if (!mk_serial_ready() || slot >= MK_SERIAL_CTRLS || !ctrl[slot].busy || ctrl[slot].done)
		return -1;
	return abort_op(UDI_GCB(port->ctrl[slot]));
}

int
mk_serial_abort_write(void)
{
	if (!mk_serial_ready() || last_tx == NULL)
		return -1;
	return abort_op(UDI_GCB(last_tx));
}

static void
send_info(udi_cb_t *gcb)
{
	udi_x_serial_info_req(UDI_MCB(gcb, udi_x_serial_info_cb_t));
}

int
mk_serial_get_counters(void)
{
	if (!mk_serial_ready() || counters.busy)
		return -1;
	counters.busy = 1;
	counters.done = 0;
	region_callback(UDI_GCB(port->info), send_info);
	return 0;
}

int
mk_serial_counters_done(struct mk_serial_counters *c)
{
	if (!counters.busy || !counters.done)
		return 0;
	*c = counters.c;
	counters.busy = 0;
	return 1;
}

static void
start_unbind(udi_cb_t *gcb)
{
	serial_region_t *r = gcb->context;

	/* the driver waits for its receive control blocks */
	while (n_held > 0)
		udi_x_serial_rx_res(held[--n_held]);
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
mk_serial_unbind(void)
{
	/* bytes in held blocks would be lost */
	if (!mk_serial_ready() || n_held > 0)
		return -1;
	port->busy = 1;
	region_callback(UDI_GCB(port->bind), start_unbind);
	return 0;
}

int
mk_serial_bind(void)
{
	if (port == NULL || port->bound || port->busy)
		return -1;
	port->busy = 1;
	region_callback(UDI_GCB(port->bind), start_bind);
	return 0;
}

static void
remove_done(void *arg)
{
	(void)arg;
	removed = 1;
}

int
mk_serial_remove(void)
{
	_udi_channel_t *channel;

	if (!mk_serial_ready() || removing)
		return -1;
	removing = 1;
	channel = (_udi_channel_t *)UDI_GCB(port->bind)->channel;
	_udi_MA_unbind(channel->chan_region->reg_node->parent_node, remove_done, NULL);
	return 0;
}

unsigned long
mk_serial_power(int resume)
{
	_udi_channel_t *channel = (_udi_channel_t *)UDI_GCB(port->bind)->channel;
	_OSDEP_EVENT_T event;
	udi_status_t status;
	udi_ubit8_t ack_flags;

	_OSDEP_EVENT_INIT(&event);
	_udi_sync_devmgmt_req(channel->chan_region->reg_node->parent_node, &event, &status,
			      &ack_flags, resume ? UDI_DMGMT_RESUME : UDI_DMGMT_SUSPEND, 0);
	return status;
}

int
mk_serial_removed(void)
{
	return removed && port == NULL;
}

/* ---- udi_x_serial client ops --------------------------------------------- */

static void
channel_event(udi_channel_event_cb_t *cb)
{
	serial_region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_serial_bind_cb_t);
	start_bind(UDI_GCB(r->bind));
}

/* the first bind ends once every control block is allocated */
static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	serial_region_t *r = gcb->context;
	udi_channel_event_cb_t *event = r->channel;
	unsigned want_tx = info.max_req > 0 && info.max_req < N_TX ? info.max_req : N_TX;

	if (new_cb != NULL) {
		new_cb->context = r;
		if (r->made_tx < want_tx) {
			r->tx[r->n_tx++] = UDI_MCB(new_cb, udi_x_serial_data_cb_t);
			r->made_tx++;
		} else if (r->made_ctrl < MK_SERIAL_CTRLS) {
			r->ctrl[r->made_ctrl++] = UDI_MCB(new_cb, udi_x_serial_ctrl_cb_t);
		} else {
			r->info = UDI_MCB(new_cb, udi_x_serial_info_cb_t);
		}
	}
	if (r->info == NULL) {
		udi_cb_alloc(got_cb, gcb, r->made_tx < want_tx ? SER_CB_DATA :
			     r->made_ctrl < MK_SERIAL_CTRLS ? SER_CB_CTRL : SER_CB_INFO,
			     gcb->channel);
		return;
	}
	r->bound = 1;
	r->channel = NULL;
	udi_channel_event_complete(event, UDI_OK);
}

static void
bind_ack(udi_x_serial_bind_cb_t *cb, udi_status_t status)
{
	serial_region_t *r = UDI_GCB(cb)->context;

	/* Serve one port, with blocks no larger than ours. The driver is bound now, so it
	 * must hear that this one ends before the channel goes away. */
	if (status == UDI_OK && ((port != NULL && port != r) || cb->n_ind > N_HELD ||
	    cb->max_xfer == 0 || cb->max_xfer > UDI_X_SERIAL_DATA_MAX)) {
		r->refused = 1;
		udi_x_serial_unbind_req(cb);
		return;
	}
	r->busy = 0;
	if (status != UDI_OK) {
		if (r->channel != NULL)
			udi_channel_event_complete(r->channel, status);
		return;
	}
	info.kind = cb->kind;
	info.type = cb->type;
	info.caps = cb->caps;
	info.fifo = cb->fifo_size;
	info.max_req = cb->max_req;
	info.max_xfer = cb->max_xfer;
	info.min_baud = cb->min_baud;
	info.max_baud = cb->max_baud;
	port = r;
	if (r->channel != NULL)
		got_cb(UDI_GCB(cb), NULL);
	else
		r->bound = 1;
}

static void
unbind_ack(udi_x_serial_bind_cb_t *cb)
{
	serial_region_t *r = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = r->unbind;

	r->bound = r->busy = 0;
	if (r->refused) {
		r->refused = 0;
		if (r->channel != NULL)
			udi_channel_event_complete(r->channel, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (m != NULL) {
		r->unbind = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
}

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t status)
{
	serial_region_t *r = UDI_GCB(cb)->context;
	unsigned slot = cb == r->ctrl[0] ? 0 : 1;

	ctrl[slot].status = status == UDI_OK ? MK_SERIAL_OK :
		status == UDI_STAT_NOT_SUPPORTED ? MK_SERIAL_UNSUPPORTED :
		status == UDI_STAT_TIMEOUT ? MK_SERIAL_TIMEOUT :
		status == UDI_STAT_ABORTED ? MK_SERIAL_ABORTED : MK_SERIAL_OTHER;
	ctrl[slot].reply.status = (unsigned)status;
	ctrl[slot].reply.baud = cb->baud;
	ctrl[slot].reply.modem = cb->modem;
	ctrl[slot].done = 1;
}

static void
tx_ack(udi_x_serial_data_cb_t *cb, udi_status_t status)
{
	serial_region_t *r = UDI_GCB(cb)->context;

	tx.waiting--;
	if (cb == last_tx)
		last_tx = NULL;
	tx.bytes += cb->count;
	if (status == UDI_OK)
		tx.ok++;
	else if (status == UDI_STAT_ABORTED)
		tx.aborted++;
	else if (status == UDI_STAT_TERMINATED)
		tx.terminated++;
	else
		tx.failed++;
	r->tx[r->n_tx++] = cb;
}

static void
rx_ind(udi_x_serial_data_cb_t *cb)
{
	rx_flags |= cb->flags;
	if (n_held > 0 || !store(cb))
		held[n_held++] = cb;
	else
		udi_x_serial_rx_res(cb);
}

static void
info_ack(udi_x_serial_info_cb_t *cb, udi_status_t status)
{
	counters.c.rx = cb->rx_bytes;
	counters.c.tx = cb->tx_bytes;
	counters.c.errors = (unsigned long)cb->overruns + cb->sw_overruns +
		cb->parity_errs + cb->framing_errs + cb->breaks + (status != UDI_OK);
	counters.c.sw_overruns = cb->sw_overruns;
	counters.c.breaks = cb->breaks;
	counters.done = 1;
}

/* ---- management ----------------------------------------------------------- */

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
	serial_region_t *r = UDI_GCB(cb)->context;

	(void)parent;
	if (op == UDI_DMGMT_UNBIND && r->bound && r->unbind == NULL) {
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
	serial_region_t *r = UDI_GCB(cb)->context;
	unsigned i;

	if (port == r)
		port = NULL;
	while (r->n_tx > 0)
		udi_cb_free(UDI_GCB(r->tx[--r->n_tx]));
	for (i = 0; i < MK_SERIAL_CTRLS; i++)
		if (r->ctrl[i] != NULL)
			udi_cb_free(UDI_GCB(r->ctrl[i]));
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
	&mgmt, flags, 0, 0, sizeof(serial_region_t), 0, 0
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
