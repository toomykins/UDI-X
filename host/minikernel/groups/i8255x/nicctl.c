/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The shared NIC client, netmap_mk.c, with control, statistics, disable and
 * enable. The requests run in the client's region like its own. */
#define udi_init_info shared_client	/* replaced at the end */
#include "netmap_mk.c"
#undef udi_init_info
#include "group.h"
#include "nicctl.h"

#define WAIT_MS	5000UL
#define MAX_DATA 512

static struct {
	int		done;
	unsigned	status, command, indicator, len;
	udi_ubit8_t	data[MAX_DATA];
	udi_nic_info_cb_t info;
} op;

static int finished(void) { return op.done; }

static nsrmap_region_data_t *
bound_nic(int i)
{
	nsrmap_region_data_t *r = i >= 0 && i < MAX_NICS ? mk_nics[i] : NULL;

	return r != NULL && r->bind_status == UDI_OK &&
	       (r->State == BOUND || r->State == ENABLED || r->State == ACTIVE) ? r : NULL;
}

/* ---- control ---- */

static void
ctrl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t status)
{
	op.status = status;
	if (cb->data_buf != NULL) {
		if (cb->data_buf->buf_size < op.len)
			op.len = (unsigned)cb->data_buf->buf_size;
		udi_buf_read(cb->data_buf, 0, op.len, op.data);
		udi_buf_free(cb->data_buf);
	} else
		op.len = 0;
	udi_cb_free(UDI_GCB(cb));
	op.done = 1;
}

static void
ctrl_send(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->command = (udi_ubit8_t)op.command;
	cb->indicator = op.indicator;
	cb->data_buf = buf;
	udi_nd_ctrl_req(cb);
}

static void
ctrl_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	nsrmap_region_data_t *r = gcb->context;

	if (op.len == 0)
		ctrl_send(new_cb, NULL);
	else
		udi_buf_write(ctrl_send, new_cb, op.data, op.len, NULL, 0, 0,
			      r->parent_buf_path);
}

static void
ctrl_start(udi_cb_t *gcb)
{
	nsrmap_region_data_t *r = gcb->context;

	udi_cb_alloc(ctrl_got, gcb, NSRMAP_CTRL_CB_IDX, r->bind_info.bind_channel);
}

unsigned
nicctl(int nic, unsigned command, unsigned indicator, void *data, unsigned len)
{
	nsrmap_region_data_t *r = bound_nic(nic);

	if (r == NULL || len > MAX_DATA)
		return NICCTL_TIMEOUT;
	op.done = 0;
	op.command = command;
	op.indicator = indicator;
	op.len = len;
	if (len != 0)
		udi_memcpy(op.data, data, len);
	region_callback(r->bind_cb, ctrl_start);
	if (!mk_wait(finished, WAIT_MS))
		return NICCTL_TIMEOUT;
	if (op.len != 0)
		udi_memcpy(data, op.data, op.len);
	return op.status;
}

/* ---- statistics ---- */

static void
info_ack(udi_nic_info_cb_t *cb)
{
	op.info = *cb;
	udi_cb_free(UDI_GCB(cb));
	op.done = 1;
}

static void
info_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	(void)gcb;
	udi_nd_info_req(UDI_MCB(new_cb, udi_nic_info_cb_t), FALSE);
}

static void
info_start(udi_cb_t *gcb)
{
	nsrmap_region_data_t *r = gcb->context;

	udi_cb_alloc(info_got, gcb, NSRMAP_INFO_CB_IDX, r->bind_info.bind_channel);
}

int
nicctl_info(int nic, nicctl_info_t *info)
{
	nsrmap_region_data_t *r = bound_nic(nic);

	if (r == NULL)
		return 0;
	op.done = 0;
	region_callback(r->bind_cb, info_start);
	if (!mk_wait(finished, WAIT_MS))
		return 0;
	info->active = op.info.interface_is_active;
	info->link = op.info.link_is_active;
	info->full_duplex = op.info.is_full_duplex;
	info->mbps = op.info.link_mbps;
	info->tx_packets = op.info.tx_packets;
	info->rx_packets = op.info.rx_packets;
	info->tx_errors = op.info.tx_errors;
	info->rx_errors = op.info.rx_errors;
	info->tx_discards = op.info.tx_discards;
	info->rx_discards = op.info.rx_discards;
	return 1;
}

/* ---- disable and enable ---- */

static void
switched(udi_cb_t *gcb, udi_status_t status)
{
	(void)gcb;
	op.status = status;
	op.done = 1;
}

static void disable_start(udi_cb_t *gcb) { NSR_disable(gcb, switched); }
static void enable_start(udi_cb_t *gcb) { NSR_enable(gcb, switched); }

int
nicctl_enable(int nic, int on)
{
	nsrmap_region_data_t *r = bound_nic(nic);

	if (r == NULL || (r->State == BOUND) != (on != 0))
		return 0;
	op.done = 0;
	region_callback(r->bind_cb, on ? enable_start : disable_start);
	return mk_wait(finished, WAIT_MS) && op.status == UDI_OK;
}

/* ---- the client's tables with the two acknowledgements above ---- */

static udi_nsr_ctrl_ops_t ctrl_ops = {
	nsrmap_channel_event, nsrmap_bind_ack, nsrmap_unbind_ack, nsrmap_enable_ack,
	ctrl_ack, info_ack, nsrmap_status_ind
};
#define OPS(index, meta, num, ops) \
	{ index, meta, num, 0, (udi_ops_vector_t *)&(ops), nsrmap_default_op_flags }
static udi_ops_init_t ops_init_list[] = {
	OPS(NSRMAP_CTRL_IDX, NSRMAP_NIC_META, UDI_NSR_CTRL_OPS_NUM, ctrl_ops),
	OPS(NSRMAP_TX_IDX, NSRMAP_NIC_META, UDI_NSR_TX_OPS_NUM, nsrmap_tx_ops),
	OPS(NSRMAP_RX_IDX, NSRMAP_NIC_META, UDI_NSR_RX_OPS_NUM, nsrmap_rx_ops),
	OPS(NSRMAP_GIO_TX_PROV_IDX, NSRMAP_GIO_META, UDI_GIO_PROVIDER_OPS_NUM,
	    nsrmap_gio_Tx_prov_ops),
	OPS(NSRMAP_GIO_TX_CLIENT_IDX, NSRMAP_GIO_META, UDI_GIO_CLIENT_OPS_NUM,
	    nsrmap_gio_Tx_client_ops),
	{ 0 }
};
udi_init_t nicctl_init_info = {
	&nsr_primary_init, nsr_secondary_init_list, ops_init_list, nsr_cb_init_list,
	nsr_gcb_init_list, nsr_cb_select_list
};
