/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The minikernel's network client together with the calls of qt_nic.h. They
 * need its private data, so this file includes it. */
#include <udi_env.h>
#include "qtest.h"
#include "qt_nic.h"
static void netctl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t status);
#undef UDI_NIC_VERSION		/* netmap_mk.c defines it again */
#include "../../../minikernel/mapper/netmap_mk.c"

/* The host and all regions run on the same thread. */
static struct {
	bool done;
	unsigned status, command, size, indicator;
	void *data;
	udi_nic_info_cb_t *info;
	bool reset;
} io;

static void finish(udi_cb_t *gcb, udi_status_t status)
{
	(void)gcb;
	io.status = status;
	io.done = true;
}

/* Run start() in the client's region and wait for finish(). */
static unsigned call(int nic, void (*start)(udi_cb_t *))
{
	nsrmap_region_data_t *r = nic >= 0 && nic < MAX_NICS ? mk_nics[nic] : NULL;

	if (!r || !r->bind_cb)
		return QT_NIC_LATE;
	io.done = false;
	region_callback(r->bind_cb, start);
	return QT_WAIT(io.done, 1000) ? io.status : QT_NIC_LATE;
}

static void netctl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t status)
{
	udi_buf_t *b = cb->data_buf;

	if (b) {
		udi_buf_read(b, 0, b->buf_size < io.size ? b->buf_size : io.size, io.data);
		udi_buf_free(b);
	}
	udi_cb_free(UDI_GCB(cb));
	finish(NULL, status);
}

static void ctrl_send(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->command = (udi_ubit8_t)io.command;
	cb->indicator = io.indicator;
	cb->data_buf = buf;
	NSR_ctrl_req(cb);
}

static void ctrl_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nsrmap_region_data_t *r = gcb->context;

	if (io.size)
		udi_buf_write(ctrl_send, new_cb, io.data, io.size, NULL, 0, 0, r->buf_path);
	else
		ctrl_send(new_cb, NULL);
}

static void ctrl_start(udi_cb_t *gcb)
{
	udi_cb_alloc(ctrl_cb, gcb, NSRMAP_CTRL_CB_IDX, gcb->channel);
}

static void info_done(udi_cb_t *gcb)
{
	*io.info = *UDI_MCB(gcb, udi_nic_info_cb_t);
	udi_cb_free(gcb);
	finish(NULL, UDI_OK);
}

static void info_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nsrmap_region_data_t *r = gcb->context;

	r->next_func = info_done;
	udi_nd_info_req(UDI_MCB(new_cb, udi_nic_info_cb_t), io.reset);
}

static void info_start(udi_cb_t *gcb)
{
	udi_cb_alloc(info_cb, gcb, NSRMAP_INFO_CB_IDX, gcb->channel);
}

static void disable_start(udi_cb_t *gcb) { NSR_disable(gcb, finish); }
static void enable_start(udi_cb_t *gcb) { NSR_enable(gcb, finish); }

unsigned qt_nic_ctrl(int nic, unsigned command, void *data, unsigned size, unsigned indicator)
{
	io.command = command;
	io.data = data;
	io.size = size;
	io.indicator = indicator;
	return call(nic, ctrl_start);
}

unsigned qt_nic_info(int nic, udi_nic_info_cb_t *info, bool reset)
{
	io.info = info;
	io.reset = reset;
	return call(nic, info_start);
}

unsigned qt_nic_disable(int nic) { return call(nic, disable_start); }
unsigned qt_nic_enable(int nic) { return call(nic, enable_start); }
