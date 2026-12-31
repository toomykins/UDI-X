/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The minikernel's network mapper with control requests: receive filter,
 * reset, statistics, and interface down and up. mk_nic.h has no calls for
 * these. A driver can also be unloaded and loaded again, as at boot. The
 * mapper is included, not changed, so that these tests run with the same data
 * path as the others. It replaces the ordinary "netmap" module in the boots of
 * the groups that build it. NICCTL_INIT is the name of its init structure,
 * which differs per group, as all groups share one image.
 */
/* not *_init_info, which the build makes visible to the other groups */
#define udi_init_info	plain_netmap_init
#include "../../mapper/netmap_mk.c"
#undef udi_init_info
#include "udi_std_sprops.h"
#include "group.h"
#include "mk_modules.h"
#include "nicctl.h"

static struct {
	nsrmap_region_data_t *r;
	int command, status, done;
	void *data;
	unsigned len, indicator;
	struct net_info *info;
} req;

static void
finish(udi_status_t st)
{
	req.status = (int)st;
	req.done = 1;
}

static int is_done(void) { return req.done; }

/* Run start() in the region of this NIC's mapper and wait for finish(). */
static int
request(int nic, void (*start)(udi_cb_t *))
{
	req.r = usable(nic);
	if (!req.r && nic >= 0 && nic < MAX_NICS && mk_nics[nic] &&
	    mk_nics[nic]->State == BOUND)
		req.r = mk_nics[nic];
	if (!req.r)
		return -1;
	req.done = 0;
	region_callback(req.r->bind_cb, start);
	return mk_wait(is_done, 5000) ? req.status : -1;
}

/* ---- udi_nd_ctrl_req ---- */

static void
ctrl_send(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	udi_nd_ctrl_req(cb);
}

static void
ctrl_got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(new_cb, udi_nic_ctrl_cb_t);

	(void)gcb;
	cb->command = (udi_ubit8_t)req.command;
	cb->indicator = req.indicator;
	if (req.len)
		udi_buf_write(ctrl_send, new_cb, req.data, req.len, NULL, 0, 0,
			      req.r->parent_buf_path);
	else
		ctrl_send(new_cb, NULL);
}

static void
ctrl_start(udi_cb_t *gcb)
{
	udi_cb_alloc(ctrl_got_cb, gcb, NSRMAP_CTRL_CB_IDX,
		     req.r->bind_info.bind_channel);
}

static void
ctrl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t status)
{
	if (cb->data_buf != NULL) {
		if ((req.command == UDI_NIC_GET_CURR_MAC ||
		     req.command == UDI_NIC_GET_FACT_MAC) &&
		    cb->data_buf->buf_size == 6)
			udi_buf_read(cb->data_buf, 0, 6, req.data);
		udi_buf_free(cb->data_buf);
	}
	udi_cb_free(UDI_GCB(cb));
	finish(status);
}

int
net_ctrl(int nic, int command, void *data, unsigned len, unsigned indicator)
{
	req.indicator = indicator;
	req.command = command;
	req.data = data;
	req.len = len;
	return request(nic, ctrl_start);
}

/* ---- udi_nd_info_req ---- */

static void
info_got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	(void)gcb;
	udi_nd_info_req(UDI_MCB(new_cb, udi_nic_info_cb_t), FALSE);
}

static void
info_start(udi_cb_t *gcb)
{
	udi_cb_alloc(info_got_cb, gcb, NSRMAP_INFO_CB_IDX,
		     req.r->bind_info.bind_channel);
}

static void
info_ack(udi_nic_info_cb_t *cb)
{
	struct net_info *i = req.info;

	i->tx = cb->tx_packets;
	i->rx = cb->rx_packets;
	i->tx_errors = cb->tx_errors;
	i->rx_errors = cb->rx_errors;
	i->tx_discards = cb->tx_discards;
	i->rx_discards = cb->rx_discards;
	i->rx_overruns = cb->rx_overrun;
	i->mbps = cb->link_mbps;
	i->active = cb->interface_is_active;
	i->link = cb->link_is_active;
	i->full = cb->is_full_duplex;
	udi_cb_free(UDI_GCB(cb));
	finish(UDI_OK);
}

int
net_info(int nic, struct net_info *info)
{
	req.info = info;
	return request(nic, info_start);
}

/* ---- down and up ---- */

static void
state_done(udi_cb_t *gcb, udi_status_t status)
{
	(void)gcb;
	finish(status);
}

static void enable_start(udi_cb_t *gcb) { NSR_enable(gcb, state_done); }
static void disable_start(udi_cb_t *gcb) { NSR_disable(gcb, state_done); }

int
net_enable(int nic, int on)
{
	return request(nic, on ? enable_start : disable_start);
}

/* ---- unload and load ---- */

void
net_unload(const char *driver)
{
	_udi_MA_destroy_driver_by_name(driver);
}

int
net_load(const char *driver)
{
	const mk_module_t *m = mk_modules;
	_OSDEP_DRIVER_T os;
	_udi_driver_t *drv;

	while (m->is_meta || udi_strcmp(m->name, driver) != 0)
		if (++m == mk_modules + mk_nmodules)
			return -1;
	os.sprops = udi_std_sprops_parse((char *)m->sprops, (int)m->sprops_len, NULL);
	if (os.sprops == NULL)
		return -1;
	drv = _udi_MA_driver_load(m->name, (udi_init_t *)m->info, os);
	return drv != NULL ? (int)_udi_MA_install_driver(drv) : -1;
}

/* ---- the mapper's init tables with the two answers above ---- */

static udi_nsr_ctrl_ops_t ctrl_ops = {
	nsrmap_channel_event, nsrmap_bind_ack, nsrmap_unbind_ack,
	nsrmap_enable_ack, ctrl_ack, info_ack, nsrmap_status_ind
};

static udi_ops_init_t ops_init[] = {
	{ NSRMAP_CTRL_IDX, NSRMAP_NIC_META, UDI_NSR_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ctrl_ops, nsrmap_default_op_flags },
	{ NSRMAP_TX_IDX, NSRMAP_NIC_META, UDI_NSR_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nsrmap_tx_ops, nsrmap_default_op_flags },
	{ NSRMAP_RX_IDX, NSRMAP_NIC_META, UDI_NSR_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nsrmap_rx_ops, nsrmap_default_op_flags },
	{ NSRMAP_GIO_TX_CLIENT_IDX, NSRMAP_GIO_META, UDI_GIO_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nsrmap_gio_Tx_client_ops, nsrmap_default_op_flags },
	{ NSRMAP_GIO_TX_PROV_IDX, NSRMAP_GIO_META, UDI_GIO_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nsrmap_gio_Tx_prov_ops, nsrmap_default_op_flags },
	{ 0 }
};

udi_init_t NICCTL_INIT = {
	&nsr_primary_init, nsr_secondary_init_list, ops_init, nsr_cb_init_list,
	nsr_gcb_init_list, nsr_cb_select_list
};
