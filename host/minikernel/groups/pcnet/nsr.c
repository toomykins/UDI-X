/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The shared network client together with the calls in nsr.h. They need its
 * private data, so this file includes it. Its functions stay in this group. */
#define UDI_NIC_VERSION 0x101
#include <udi_env.h>
#include <udi_nic.h>
static void nsr_ctrl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t st);
#include "netmap_mk.c"
#include "group.h"
#include "nsr.h"
#include "udi_std_sprops.h"
#include "mk_modules.h"

#define MS	5000UL

static int done;
static unsigned status, command, indicator, length;
static udi_ubit8_t *data;
static udi_nic_info_cb_t *info;
static int reset;

static int answered(void) { return done; }

/* Run start() in the client's region and wait for finish(). */
static unsigned
call(int nic, void (*start)(udi_cb_t *))
{
	nsrmap_region_data_t *r = nic >= 0 && nic < MAX_NICS ? mk_nics[nic] : NULL;

	if (r == NULL || r->bind_cb == NULL)
		return NSR_LATE;
	done = 0;
	region_callback(r->bind_cb, start);
	return mk_wait(answered, MS) ? status : NSR_LATE;
}

static void
finish(udi_cb_t *gcb, udi_status_t st)
{
	(void)gcb;
	status = st;
	done = 1;
}

static void
nsr_ctrl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t st)
{
	udi_buf_t *b = cb->data_buf;

	if (b != NULL) {
		udi_buf_read(b, 0, b->buf_size < length ? b->buf_size : length, data);
		udi_buf_free(b);
	}
	udi_cb_free(UDI_GCB(cb));
	finish(NULL, st);
}

static void
ctrl_send(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->command = (udi_ubit8_t)command;
	cb->indicator = indicator;
	cb->data_buf = buf;
	NSR_ctrl_req(cb);
}

static void
ctrl_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nsrmap_region_data_t *r = gcb->context;

	if (length != 0)
		udi_buf_write(ctrl_send, new_cb, data, length, NULL, 0, 0,
			      r->buf_path);
	else
		ctrl_send(new_cb, NULL);
}

static void
ctrl_start(udi_cb_t *gcb)
{
	udi_cb_alloc(ctrl_cb, gcb, NSRMAP_CTRL_CB_IDX, gcb->channel);
}

static void
info_done(udi_cb_t *gcb)
{
	*info = *UDI_MCB(gcb, udi_nic_info_cb_t);
	udi_cb_free(gcb);
	finish(NULL, UDI_OK);
}

static void
info_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nsrmap_region_data_t *r = gcb->context;

	r->next_func = info_done;
	udi_nd_info_req(UDI_MCB(new_cb, udi_nic_info_cb_t), (udi_boolean_t)reset);
}

static void
info_start(udi_cb_t *gcb)
{
	udi_cb_alloc(info_cb, gcb, NSRMAP_INFO_CB_IDX, gcb->channel);
}

static void disable_start(udi_cb_t *gcb) { NSR_disable(gcb, finish); }
static void enable_start(udi_cb_t *gcb) { NSR_enable(gcb, finish); }

unsigned
nsr_ctrl(int nic, unsigned cmd, void *p, unsigned len, unsigned ind)
{
	command = cmd;
	data = p;
	length = len;
	indicator = ind;
	return call(nic, ctrl_start);
}

unsigned
nsr_info(int nic, udi_nic_info_cb_t *p, int clear)
{
	info = p;
	reset = clear;
	return call(nic, info_start);
}

unsigned nsr_disable(int nic) { return call(nic, disable_start); }
unsigned nsr_enable(int nic) { return call(nic, enable_start); }

void
nsr_unload(const char *driver)
{
	_udi_MA_destroy_driver_by_name(driver);
}

unsigned
nsr_load(const char *driver)
{
	const mk_module_t *m;
	_OSDEP_DRIVER_T os;
	_udi_driver_t *drv;

	for (m = mk_modules; m < mk_modules + mk_nmodules; m++)
		if (!m->is_meta && udi_strcmp(m->name, driver) == 0)
			break;
	if (m == mk_modules + mk_nmodules)
		return NSR_LATE;
	os.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	drv = os.sprops ? _udi_MA_driver_load(m->name, (udi_init_t *)m->info, os) : NULL;
	return drv != NULL ? _udi_MA_install_driver(drv) : NSR_LATE;
}
