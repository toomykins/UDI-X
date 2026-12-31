/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The client behind ports.h. mapper/serialmap_mk.c serves one port only. */
#define UDI_X_SERIAL_VERSION 0x091
#include <udi_env.h>
#include <udi_x_serial.h>
#include "region_callback.h"
#include "ports.h"

#define SER_META	1
#define SER_OPS		1
#define SER_CB_BIND	1
#define SER_CB_DATA	2
#define SER_CB_CTRL	3
#define SER_CB_INFO	4

#define N_TX	32
#define N_CTRL	2
#define N_HELD	8

typedef struct {
	udi_init_context_t init;
	int id;					/* -1: refused */
	udi_channel_event_cb_t *channel;	/* the first bind */
	udi_x_serial_bind_cb_t *bind;
	udi_mgmt_cb_t *unbind;
	int bound, busy;			/* busy: binding or unbinding */
	int attr;				/* the one being read */
	char text[UDI_MAX_ATTR_SIZE];
	udi_x_serial_data_cb_t *tx[N_TX];	/* free ones */
	unsigned n_tx, made_tx;
	udi_x_serial_ctrl_cb_t *ctrl[N_CTRL];
	unsigned made_ctrl;
	udi_x_serial_info_cb_t *info;
	udi_x_serial_data_cb_t *held[N_HELD];
	struct {
		int busy, done;
		unsigned status, modem;
	} answer[N_CTRL];
} region_t;

struct port ports[N_PORTS];
static region_t *region[N_PORTS];

/* ---- ports.h ------------------------------------------------------------- */

static region_t *
bound(int port)
{
	region_t *r = port >= 0 && port < N_PORTS ? region[port] : NULL;

	return r != NULL && r->bound && !r->busy ? r : NULL;
}

static void
send_data(udi_cb_t *gcb)
{
	udi_x_serial_tx_req(UDI_MCB(gcb, udi_x_serial_data_cb_t));
}

unsigned long
port_write(int port, const void *data, unsigned long len)
{
	region_t *r = bound(port);
	unsigned long done = 0, n;

	while (r != NULL && r->n_tx > 0 && done < len) {
		udi_x_serial_data_cb_t *cb = r->tx[--r->n_tx];

		n = len - done;
		if (n > UDI_X_SERIAL_DATA_MAX)
			n = UDI_X_SERIAL_DATA_MAX;
		udi_memcpy(cb->data, (const udi_ubit8_t *)data + done, n);
		cb->count = (udi_ubit8_t)n;
		cb->flags = 0;
		done += n;
		ports[port].waiting++;
		region_callback(UDI_GCB(cb), send_data);
	}
	return done;
}

static void
return_rx(udi_cb_t *gcb)
{
	udi_x_serial_rx_res(UDI_MCB(gcb, udi_x_serial_data_cb_t));
}

/* 1 if the ring had room for the block, which is then used up */
static int
store(struct port *p, const udi_x_serial_data_cb_t *cb)
{
	unsigned i;

	if (PORT_RING - (p->got - p->read) < cb->count)
		return 0;
	for (i = 0; i < cb->count; i++)
		p->ring[p->got++ % PORT_RING] = cb->data[i];
	p->flags |= cb->flags;
	if (cb->flags & UDI_X_SERIAL_RX_GONE)
		p->gone++;
	if (cb->flags & UDI_X_SERIAL_RX_MODEM) {
		i = p->changes++ % PORT_CHANGES;
		p->change[i].at = p->got;
		p->change[i].modem = cb->modem;
		p->change[i].delta = cb->modem_delta;
	}
	return 1;
}

unsigned long
port_read(int port, void *data, unsigned long len)
{
	struct port *p = &ports[port];
	region_t *r = region[port];
	udi_ubit8_t *to = data;
	unsigned long n = 0;
	unsigned i;

	while (n < len && p->read != p->got)
		to[n++] = p->ring[p->read++ % PORT_RING];
	while (r != NULL && p->held > 0 && store(p, r->held[0])) {
		region_callback(UDI_GCB(r->held[0]), return_rx);
		p->held--;
		for (i = 0; i < p->held; i++)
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
port_ctrl(int port, int slot, unsigned op, unsigned long arg)
{
	region_t *r = bound(port);
	udi_x_serial_ctrl_cb_t *cb;

	if (r == NULL || r->answer[slot].busy)
		return -1;
	cb = r->ctrl[slot];
	cb->op = (udi_ubit8_t)op;
	cb->arg = (udi_ubit32_t)arg;
	cb->baud = 9600;
	cb->data_bits = 8;
	cb->parity = cb->stop_bits = cb->flow = 0;
	cb->modem_mask = UDI_X_SERIAL_DTR | UDI_X_SERIAL_RTS;
	cb->modem = (udi_ubit8_t)(arg & cb->modem_mask);
	r->answer[slot].busy = 1;
	r->answer[slot].done = 0;
	region_callback(UDI_GCB(cb), send_ctrl);
	return 0;
}

int
port_ctrl_done(int port, int slot, unsigned *status, unsigned *modem)
{
	region_t *r = region[port];

	if (r == NULL || !r->answer[slot].busy || !r->answer[slot].done)
		return 0;
	*status = r->answer[slot].status;
	*modem = r->answer[slot].modem;
	r->answer[slot].busy = 0;
	return 1;
}

static void
send_info(udi_cb_t *gcb)
{
	udi_x_serial_info_req(UDI_MCB(gcb, udi_x_serial_info_cb_t));
}

int
port_info(int port)
{
	region_t *r = bound(port);

	if (r == NULL || ports[port].asked != ports[port].answered)
		return -1;
	ports[port].asked++;
	region_callback(UDI_GCB(r->info), send_info);
	return 0;
}

static void
start_unbind(udi_cb_t *gcb)
{
	region_t *r = gcb->context;
	struct port *p = &ports[r->id];

	/* the driver waits for its receive blocks */
	while (p->held > 0)
		udi_x_serial_rx_res(r->held[--p->held]);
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
port_unbind(int port)
{
	region_t *r = bound(port);

	if (r == NULL)
		return -1;
	r->busy = 1;
	region_callback(UDI_GCB(r->bind), start_unbind);
	return 0;
}

int
port_bind(int port)
{
	region_t *r = region[port];

	if (r == NULL || r->bound || r->busy)
		return -1;
	r->busy = 1;
	region_callback(UDI_GCB(r->bind), start_bind);
	return 0;
}

/* ---- the first bind: attributes, bind_req, control blocks ------------------ */

static void
first_bind_done(region_t *r, udi_status_t status)
{
	udi_channel_event_cb_t *event = r->channel;

	r->channel = NULL;
	udi_channel_event_complete(event, status);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	static const char *const names[] = { "address_locator", "identifier", "serial_name" };
	region_t *r = gcb->context;
	udi_boolean_t text = type == UDI_ATTR_STRING && len > 0;

	switch (r->attr++) {
	case 0:			/* nothing read yet */
		break;
	case 1:
		if (!text || r->text[0] < '0' || r->text[0] >= '0' + N_PORTS ||
		    r->text[1] != '\0' || region[r->text[0] - '0'] != NULL) {
			first_bind_done(r, UDI_STAT_CANNOT_BIND);
			return;
		}
		r->id = r->text[0] - '0';
		region[r->id] = r;
		len = ports[r->id].plugged + 1;
		udi_memset(&ports[r->id], 0, sizeof(struct port));
		ports[r->id].plugged = (unsigned)len;
		ports[r->id].here = 1;
		break;
	case 2:
		if (text)
			udi_strcpy(ports[r->id].identifier, r->text);
		break;
	default:
		if (text)
			udi_strcpy(ports[r->id].name, r->text);
		r->busy = 1;
		start_bind(gcb);
		return;
	}
	udi_instance_attr_get(got_attr, gcb, names[r->attr - 1], 0, r->text, sizeof r->text);
}

static void
channel_event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->id = -1;
	r->channel = cb;
	r->bind = UDI_MCB(cb->params.parent_bound.bind_cb, udi_x_serial_bind_cb_t);
	got_attr(UDI_GCB(r->bind), UDI_ATTR_NONE, 0);
}

static void
got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	region_t *r = gcb->context;

	if (new_cb != NULL) {
		new_cb->context = r;
		if (r->made_tx < N_TX) {
			r->tx[r->n_tx++] = UDI_MCB(new_cb, udi_x_serial_data_cb_t);
			r->made_tx++;
		} else if (r->made_ctrl < N_CTRL) {
			r->ctrl[r->made_ctrl++] = UDI_MCB(new_cb, udi_x_serial_ctrl_cb_t);
		} else {
			r->info = UDI_MCB(new_cb, udi_x_serial_info_cb_t);
		}
	}
	if (r->info == NULL) {
		udi_cb_alloc(got_cb, gcb, r->made_tx < N_TX ? SER_CB_DATA :
			     r->made_ctrl < N_CTRL ? SER_CB_CTRL : SER_CB_INFO,
			     gcb->channel);
		return;
	}
	r->bound = ports[r->id].bound = 1;
	first_bind_done(r, UDI_OK);
}

/* ---- udi_x_serial client ops --------------------------------------------- */

static void
bind_ack(udi_x_serial_bind_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	struct port *p = &ports[r->id];

	if (status == UDI_OK && cb->n_ind > N_HELD)
		status = UDI_STAT_CANNOT_BIND;
	r->busy = 0;
	if (status != UDI_OK) {
		p->refused++;
		if (r->channel != NULL)
			first_bind_done(r, status);
		return;
	}
	p->kind = cb->kind;
	p->caps = cb->caps;
	p->max_req = cb->max_req;
	p->max_baud = cb->max_baud;
	if (r->channel != NULL)
		got_cb(UDI_GCB(cb), NULL);
	else
		r->bound = p->bound = 1;
}

static void
unbind_ack(udi_x_serial_bind_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = r->unbind;

	r->bound = r->busy = ports[r->id].bound = 0;
	if (m != NULL) {
		r->unbind = NULL;
		udi_devmgmt_ack(m, 0, UDI_OK);
	}
}

static void
ctrl_ack(udi_x_serial_ctrl_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	int slot = cb == r->ctrl[0] ? 0 : 1;

	r->answer[slot].status = (unsigned)status;
	r->answer[slot].modem = cb->modem;
	r->answer[slot].done = 1;
}

static void
tx_ack(udi_x_serial_data_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	struct port *p = &ports[r->id];

	p->waiting--;
	p->sent += cb->count;
	if (status == UDI_OK)
		p->ok++;
	else if (status == UDI_STAT_ABORTED)
		p->aborted++;
	else if (status == UDI_STAT_TERMINATED)
		p->terminated++;
	else if (status == UDI_STAT_NOT_RESPONDING)
		p->dead++;
	else
		p->other++;
	r->tx[r->n_tx++] = cb;
}

static void
rx_ind(udi_x_serial_data_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;
	struct port *p = &ports[r->id];

	if (p->held > 0 || !store(p, cb))
		r->held[p->held++] = cb;
	else
		udi_x_serial_rx_res(cb);
}

static void
info_ack(udi_x_serial_info_cb_t *cb, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;
	struct port *p = &ports[r->id];

	p->info_status = (unsigned)status;
	p->rx_bytes = cb->rx_bytes;
	p->tx_bytes = cb->tx_bytes;
	p->dcd = cb->dcd;
	p->answered++;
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
	region_t *r = UDI_GCB(cb)->context;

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
	region_t *r = UDI_GCB(cb)->context;

	if (r->id >= 0) {
		region[r->id] = NULL;
		ports[r->id].here = 0;
	}
	while (r->n_tx > 0)
		udi_cb_free(UDI_GCB(r->tx[--r->n_tx]));
	while (r->made_ctrl > 0)
		udi_cb_free(UDI_GCB(r->ctrl[--r->made_ctrl]));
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
