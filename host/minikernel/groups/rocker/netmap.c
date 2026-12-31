/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * mapper/netmap_mk.c includes this file in place of the common netmap.c,
 * because of the order of the -I options. It adds the calls of netctl.h: the
 * minikernel's mapper itself has no use for them. Only one runs at a time.
 */
#include "netctl.h"
#include "group.h"
#include "udi_std_sprops.h"
#include "mk_modules.h"

static struct {
	int	done, status;
	unsigned command, indicator, len;
	void	*data;
	netinfo_t info;
} call;

static void
netctl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t status)
{
	unsigned n;

	if (cb->data_buf != NULL) {
		n = (unsigned)cb->data_buf->buf_size;
		udi_buf_read(cb->data_buf, 0, n < call.len ? n : call.len,
			     call.data);
		udi_buf_free(cb->data_buf);
	}
	osnsr_ctrl_ack(cb, status);
	udi_cb_free(UDI_GCB(cb));
	call.status = (int)status;
	call.done = 1;
}

#define osnsr_ctrl_ack netctl_ack
#include_next "netmap.c"

static int call_done(void) { return call.done; }

/* Run fn in the mapper's region and wait until it sets done. */
static int
in_region(int nic, void (*fn)(udi_cb_t *))
{
	nsrmap_region_data_t *r = mk_nics[nic];

	if (r == NULL || r->bind_cb == NULL)
		return -1;
	call.done = 0;
	call.status = -1;
	region_callback(r->bind_cb, fn);
	return mk_wait(call_done, 5000) ? call.status : -1;
}

static void
got_ctrl_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	NSR_ctrl_req(cb);
}

static void
got_ctrl_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nsrmap_region_data_t *r = gcb->context;
	udi_nic_ctrl_cb_t *cb = UDI_MCB(new_cb, udi_nic_ctrl_cb_t);

	cb->command = (udi_ubit8_t)call.command;
	cb->indicator = call.indicator;
	cb->data_buf = NULL;
	if (call.len == 0)
		NSR_ctrl_req(cb);
	else
		udi_buf_write(got_ctrl_buf, new_cb, call.data, call.len, NULL, 0,
			      0, r->parent_buf_path);
}

static void
ctrl_start(udi_cb_t *gcb)
{
	udi_cb_alloc(got_ctrl_cb, gcb, NSRMAP_CTRL_CB_IDX, gcb->channel);
}

int
netctl(int nic, unsigned command, unsigned indicator, void *data, unsigned len)
{
	call.command = command;
	call.indicator = indicator;
	call.data = data;
	call.len = len;
	return in_region(nic, ctrl_start);
}

static void
info_done(udi_cb_t *gcb)
{
	nsrmap_region_data_t *r = gcb->context;
	udi_nic_info_cb_t *cb = UDI_MCB(gcb, udi_nic_info_cb_t);

	r->next_func = NULL;
	call.info.active = cb->interface_is_active;
	call.info.link = cb->link_is_active;
	call.info.mbps = cb->link_mbps;
	call.info.tx_packets = cb->tx_packets;
	call.info.rx_packets = cb->rx_packets;
	call.info.tx_errors = cb->tx_errors;
	call.info.rx_errors = cb->rx_errors;
	call.info.tx_discards = cb->tx_discards;
	call.info.rx_overrun = cb->rx_overrun;
	udi_cb_free(gcb);
	call.status = UDI_OK;
	call.done = 1;
}

static void
got_info_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nsrmap_region_data_t *r = gcb->context;

	r->next_func = info_done;
	udi_nd_info_req(UDI_MCB(new_cb, udi_nic_info_cb_t),
			(udi_boolean_t)call.command);
}

static void
info_start(udi_cb_t *gcb)
{
	udi_cb_alloc(got_info_cb, gcb, NSRMAP_INFO_CB_IDX, gcb->channel);
}

int
netctl_info(int nic, netinfo_t *info, int reset)
{
	int st;

	call.command = reset != 0;
	st = in_region(nic, info_start);
	*info = call.info;
	return st;
}

static void
state_done(udi_cb_t *gcb, udi_status_t status)
{
	(void)gcb;
	call.status = (int)status;
	call.done = 1;
}

static void enable_start(udi_cb_t *gcb) { NSR_enable(gcb, state_done); }
static void disable_start(udi_cb_t *gcb) { NSR_disable(gcb, state_done); }

int
netctl_enable(int nic, int on)
{
	return in_region(nic, on ? enable_start : disable_start);
}

int
netctl_load(const char *driver)
{
	const mk_module_t *m;
	_OSDEP_DRIVER_T os;
	_udi_driver_t *drv;

	for (m = mk_modules; m < mk_modules + mk_nmodules; m++)
		if (!m->is_meta && udi_strcmp(m->name, driver) == 0)
			break;
	if (m == mk_modules + mk_nmodules)
		return -1;
	os.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	drv = os.sprops != NULL ?
	      _udi_MA_driver_load(m->name, (udi_init_t *)m->info, os) : NULL;
	return drv != NULL ? (int)_udi_MA_install_driver(drv) : -1;
}

void
netctl_unload(const char *driver)
{
	_udi_MA_destroy_driver_by_name(driver);
}
