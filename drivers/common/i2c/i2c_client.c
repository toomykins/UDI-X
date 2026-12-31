/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See i2c_client.h. */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include "i2c_client.h"

udi_layout_t i2c_client_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};

/* ---- bind, in the order of the functions ------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	i2c_client_t *c = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	c->bound_cb = cb;
	udi_gio_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_gio_bind_cb_t));
}

void
i2c_client_bound(i2c_client_t *c, udi_status_t st)
{
	udi_channel_event_cb_t *cb = c->bound_cb;

	c->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
got_xfer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	i2c_client_t *c = gcb->context;

	new_cb->context = c;
	c->xfer = UDI_MCB(new_cb, udi_gio_xfer_cb_t);
	c->xfer->data_buf = NULL;
	i2c_client_ready(c);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	i2c_client_t *c = gcb->context;

	c->path = path;
	c->have_path = TRUE;
	udi_cb_alloc(got_xfer, gcb, I2C_CB_XFER, gcb->channel);
}

static void
got_read_only(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	i2c_client_t *c = gcb->context;

	(void)length;
	if (type != UDI_ATTR_BOOLEAN)
		c->read_only = FALSE;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_address(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	i2c_client_t *c = gcb->context;

	(void)length;
	c->address = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(c->attr) :
					       I2C_CLIENT_NO_ADDRESS;
	udi_instance_attr_get(got_read_only, gcb, "read_only", 0, &c->read_only,
			      sizeof c->read_only);
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	i2c_client_t *c = gcb->context;

	if (type != UDI_ATTR_STRING || length == 0)
		c->compatible[0] = 0;
	c->compatible[sizeof c->compatible - 1] = 0;
	udi_instance_attr_get(got_address, gcb, "i2c_address", 0, c->attr,
			      sizeof c->attr);
}

static void
bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t size_lo, udi_ubit32_t size_hi,
	 udi_status_t st)
{
	i2c_client_t *c = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		i2c_client_bound(c, st);
		return;
	}
	c->bind = cb;
	c->max = size_hi != 0 ? 0xFFFFFFFFUL : size_lo;
	udi_instance_attr_get(got_compatible, UDI_GCB(cb), "compatible", 0,
			      c->compatible, sizeof c->compatible);
}

/* ---- transfers ------------------------------------------------------------------ */

static void
send(udi_cb_t *gcb, udi_buf_t *buf)
{
	i2c_client_t *c = gcb->context;
	udi_gio_xfer_cb_t *cb = c->xfer;
	udi_gio_rw_params_t *params = cb->tr_params;

	c->xfer = NULL;
	cb->op = I2C_GIO_OP_XFER;
	params->offset_lo = c->xfer_address;
	params->offset_hi = c->n_out;
	cb->data_buf = buf;
	udi_gio_xfer_req(cb);
}

static void
transfer(i2c_client_t *c)
{
	if (c->n_out + c->n_in == 0)
		send(UDI_GCB(c->xfer), NULL);
	else
		UDI_BUF_ALLOC(send, UDI_GCB(c->xfer), c->bytes, c->n_out + c->n_in,
			      c->path);
}

void
i2c_client_start(i2c_client_t *c, udi_ubit32_t address, udi_ubit32_t n_out,
		 udi_ubit32_t n_in)
{
	udi_assert(!c->busy && n_out + n_in <= c->max);
	c->busy = TRUE;
	c->xfer_address = address;
	c->n_out = n_out;
	c->n_in = n_in;
	c->forwarding = FALSE;
	c->tries = 1;
	transfer(c);
}

void
i2c_client_forward(i2c_client_t *c, udi_ubit32_t address, udi_ubit32_t n_out,
		   udi_buf_t *buf)
{
	udi_assert(!c->busy);
	c->busy = TRUE;
	c->xfer_address = address;
	c->n_out = n_out;
	c->forwarding = TRUE;
	send(UDI_GCB(c->xfer), buf);
}

static void
ended(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	i2c_client_t *c = UDI_GCB(cb)->context;
	udi_buf_t *buf = cb->data_buf;

	cb->data_buf = NULL;
	c->xfer = cb;
	if (c->forwarding) {
		c->buf = buf;
		c->busy = FALSE;
		i2c_client_done(c, st);
		return;
	}
	if (st == UDI_OK && c->n_in != 0) {
		/* A counted read may return less. */
		if (buf == NULL || buf->buf_size <= c->n_out ||
		    buf->buf_size > c->n_out + c->n_in ||
		    (buf->buf_size != c->n_out + c->n_in &&
		     !(c->xfer_address & I2C_GIO_COUNTED)))
			st = UDI_STAT_HW_PROBLEM;
		else
			udi_buf_read(buf, c->n_out, buf->buf_size - c->n_out,
				     c->bytes + c->n_out);
	}
	if (buf != NULL)
		udi_buf_free(buf);
	if (st == UDI_STAT_ABORTED && c->tries < I2C_CLIENT_TRIES) {
		c->tries++;
		transfer(c);
		return;
	}
	c->busy = FALSE;
	i2c_client_done(c, st);
}

static void
xfer_ack(udi_gio_xfer_cb_t *cb)
{
	ended(cb, UDI_OK);
}

static void
xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	ended(cb, st);
}

static void
waited(udi_cb_t *gcb)
{
	i2c_client_t *c = gcb->context;

	c->busy = FALSE;
	i2c_client_done(c, UDI_OK);
}

void
i2c_client_wait(i2c_client_t *c, udi_ubit32_t ms)
{
	udi_time_t t;

	udi_assert(!c->busy);
	c->busy = TRUE;
	t.seconds = ms / 1000;
	t.nanoseconds = ms % 1000 * 1000000UL;
	udi_timer_start(waited, UDI_GCB(c->bind), t);
}

/* ---- unbind ------------------------------------------------------------------------ */

void
i2c_client_release(i2c_client_t *c, udi_mgmt_cb_t *cb)
{
	udi_gio_bind_cb_t *bind = c->bind;

	udi_assert(!c->busy);
	if (c->xfer != NULL)
		udi_cb_free(UDI_GCB(c->xfer));
	c->xfer = NULL;
	if (c->have_path)
		udi_buf_path_free(c->path);
	c->have_path = FALSE;
	c->bind = NULL;
	if (bind == NULL) {			/* the bus refused the bind */
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	c->unbind = cb;
	udi_gio_unbind_req(bind);
}

static void
unbind_ack(udi_gio_bind_cb_t *cb)
{
	i2c_client_t *c = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = c->unbind;

	udi_cb_free(UDI_GCB(cb));
	c->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

udi_gio_client_ops_t i2c_client_ops = {
	channel_event_ind, bind_ack, unbind_ack, xfer_ack, xfer_nak,
	udi_gio_event_ind_unused
};
