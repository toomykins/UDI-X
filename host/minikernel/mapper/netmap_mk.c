/*
 * host/minikernel/mapper/netmap_mk.c -- the minikernel's NIC mapper: OS
 * glue for the common network mapper (mapper/common/net/netmap.c, which
 * is #included at the end), serving mk_nic.h.
 *
 * A monolithic kernel can have many NICs. Each instance has a slot
 * in the NIC table. Work inside the mapper region, such as sending a
 * frame or returning an Rx CB, runs on the next main-loop pass.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-2-Clause
 */
#define UDI_NIC_VERSION 0x101
#define UDI_GIO_VERSION 0x101

#include <udi_env.h>
#include <udi_nic.h>
#include "netmap_mk.h"
#include "netmap.h"
#include "mk_nic.h"

#ifndef STATIC
#define	STATIC static
#endif

STATIC void NSR_enable(udi_cb_t *, void (*)(udi_cb_t *, udi_status_t));
STATIC void NSR_return_packet(udi_nic_rx_cb_t *);
STATIC nsrmap_Tx_region_data_t *NSR_txdata(nsrmap_region_data_t *);
STATIC void osnsr_init(nsrmap_region_data_t *);
STATIC void osnsr_bind_done(udi_channel_event_cb_t *, udi_status_t);
STATIC void osnsr_unbind_done(udi_nic_cb_t *);
STATIC void osnsr_status_ind(udi_nic_status_cb_t *);
STATIC udi_ubit32_t osnsr_max_xfer_size(udi_ubit8_t);
STATIC udi_ubit32_t osnsr_min_xfer_size(udi_ubit8_t);
STATIC void osnsr_rx_packet(udi_nic_rx_cb_t *, udi_boolean_t);
STATIC void osnsr_ctrl_ack(udi_nic_ctrl_cb_t *, udi_status_t);
STATIC udi_ubit32_t osnsr_mac_addr_size(udi_ubit8_t);
STATIC void osnsr_final_cleanup(udi_mgmt_cb_t *);
#define osnsr_tx_rdy(x)

#define MAX_NICS	8
static nsrmap_region_data_t *mk_nics[MAX_NICS];
static int mk_nnics;

#define OS(r)	((r)->osdep_ptr)

static nsrmap_region_data_t *
usable(int i)
{
	nsrmap_region_data_t *r = (i >= 0 && i < MAX_NICS) ? mk_nics[i] : NULL;

	if (r == NULL || r->bind_status != UDI_OK ||
	    (r->State != ENABLED && r->State != ACTIVE))
		return NULL;
	return r;
}

/* Queue cbfn(gcb) to run in the region owning gcb's channel end. */
static void
region_callback(udi_cb_t *gcb, void (*cbfn)(udi_cb_t *))
{
	_udi_region_t *region = ((_udi_channel_t *)gcb->channel)->chan_region;
	_udi_cb_t *_cb = _UDI_CB_TO_HEADER(gcb);

	_cb->cb_flags |= _UDI_CB_CALLBACK;
	_cb->cb_func = (_udi_callback_func_t *)cbfn;
	_cb->op_idx = _UDI_CT_CANCEL;
	REGION_LOCK(region);
	_UDI_REGION_Q_APPEND(region, &_cb->cb_qlink);
	if (!REGION_IS_ACTIVE(region) && !REGION_IN_SCHED_Q(region)) {
		_OSDEP_REGION_SCHEDULE(region);		/* unlocks */
		return;
	}
	REGION_UNLOCK(region);
}

/* ------------------------------------------------------- mk_nic.h */

int mk_nic_count(void) { return mk_nnics; }

const char *
mk_nic_driver(int i)
{
	nsrmap_region_data_t *r = (i >= 0 && i < MAX_NICS) ? mk_nics[i] : NULL;
	_udi_channel_t *c;

	if (r == NULL || r->bind_cb == NULL)
		return "?";
	/* the other end of our bind channel is in the NIC driver */
	c = _UDI_GCB_TO_CHAN(r->bind_cb)->other_end;
	return c ? c->chan_region->reg_driver->drv_name : "?";
}

int
mk_nic_link(int i)
{
	nsrmap_region_data_t *r = usable(i);

	return r ? (BTST(r->NSR_state, NsrmapS_LinkUp) ? 1 : 0) : -2;
}

int
mk_nic_mac(int i, unsigned char *mac)
{
	nsrmap_region_data_t *r = (i >= 0 && i < MAX_NICS) ? mk_nics[i] : NULL;

	if (r == NULL || r->bind_status != UDI_OK || r->State == UNBOUND ||
	    r->State == BINDING || r->link_info.mac_addr_len < 6)
		return -2;
	udi_memcpy(mac, r->link_info.mac_addr, 6);
	return 0;
}

STATIC void tx_start(udi_cb_t *);
STATIC void tx_buf_ready(udi_cb_t *, udi_buf_t *);
STATIC void rx_return(udi_cb_t *);

int
mk_nic_tx(int i, const void *frame, unsigned int len)
{
	nsrmap_region_data_t *r = usable(i);
	nsrmap_Tx_region_data_t *tx;
	nsr_cb_t *pcb;
	void *copy;

	if (r == NULL || (tx = NSR_txdata(r)) == NULL ||
	    !BTST(tx->NSR_state, NsrmapS_Enabled))
		return -2;
	if (len == 0 || len > tx->buf_size)
		return -3;
	if (NSR_UDI_QUEUE_EMPTY(&tx->cbq) ||
	    (copy = _OSDEP_MEM_ALLOC(len, UDI_MEM_NOZERO, UDI_NOWAIT)) == NULL)
		return -1;
	udi_memcpy(copy, frame, len);
	pcb = (nsr_cb_t *)NSR_UDI_DEQUEUE_HEAD(&tx->cbq);
	NSR_SET_SCRATCH(pcb->cbp->scratch, pcb);
	NSR_SET_SCRATCH_1(pcb->cbp->scratch, copy);
	NSR_SET_SCRATCH_2(pcb->cbp->scratch, (void *)(udi_size_t)len);
	tx->n_packets++;
	OS(r)->tx_frames++;
	region_callback(pcb->cbp, tx_start);
	return 0;
}

int
mk_nic_rx(int i, void *buf, unsigned int max)
{
	nsrmap_region_data_t *r = usable(i);

	if (r == NULL)
		return -2;
	while (!NSR_UDI_QUEUE_EMPTY(&r->rxcbq)) {
		nsr_cb_t *pcb = (nsr_cb_t *)NSR_UDI_DEQUEUE_HEAD(&r->rxcbq);
		udi_nic_rx_cb_t *rx = UDI_MCB(pcb->cbp, udi_nic_rx_cb_t);
		udi_size_t n;

		OS(r)->rx_pending--;
		if (rx->rx_status != UDI_OK || rx->rx_buf == NULL) {
			region_callback(UDI_GCB(rx), rx_return);
			continue;
		}
		n = rx->rx_buf->buf_size < max ? rx->rx_buf->buf_size : max;
		udi_buf_read(rx->rx_buf, 0, n, buf);
		OS(r)->rx_frames++;
		region_callback(UDI_GCB(rx), rx_return);
		return (int)n;
	}
	return 0;
}

void
mk_nic_stats(int i, unsigned long *tx, unsigned long *rx)
{
	nsrmap_region_data_t *r = (i >= 0 && i < MAX_NICS) ? mk_nics[i] : NULL;

	*tx = r ? OS(r)->tx_frames : 0;
	*rx = r ? OS(r)->rx_frames : 0;
}

/* ------------------------------------------------- region-side work */

/* Tx region: a fresh buffer for the frame (see cloud/virtio's netmap fix). */
STATIC void
tx_start(udi_cb_t *gcb)
{
	nsrmap_Tx_region_data_t *tx = gcb->context;
	udi_nic_tx_cb_t *txcb = UDI_MCB(gcb, udi_nic_tx_cb_t);
	void *copy, *lenp;

	NSR_GET_SCRATCH_1(gcb->scratch, copy);
	NSR_GET_SCRATCH_2(gcb->scratch, lenp);
	if (txcb->tx_buf != NULL)
		udi_buf_free(txcb->tx_buf);
	txcb->tx_buf = NULL;
	udi_buf_write(tx_buf_ready, gcb, copy, (udi_size_t)lenp, NULL, 0, 0,
		      tx->buf_path);
}

STATIC void
tx_buf_ready(udi_cb_t *gcb, udi_buf_t *buf)
{
	nsrmap_Tx_region_data_t *tx = gcb->context;
	udi_nic_tx_cb_t *txcb = UDI_MCB(gcb, udi_nic_tx_cb_t);
	nsr_cb_t *pcb;
	void *copy;

	NSR_GET_SCRATCH(gcb->scratch, pcb);
	NSR_GET_SCRATCH_1(gcb->scratch, copy);
	_OSDEP_MEM_FREE(copy);
	txcb->tx_buf = buf;
	txcb->chain = NULL;
	NSR_UDI_ENQUEUE_TAIL(&tx->onq, (udi_queue_t *)pcb);
	udi_nd_tx_req(txcb);
}

STATIC void
rx_return(udi_cb_t *gcb)
{
	NSR_return_packet(UDI_MCB(gcb, udi_nic_rx_cb_t));
}

STATIC void
enable_done(udi_cb_t *gcb, udi_status_t status)
{
	(void)gcb;
	(void)status;
}

/* ------------------------------------------------ netmap.c's hooks */

STATIC void
osnsr_init(nsrmap_region_data_t *r)
{
	int i;

	r->osdep_ptr = (netmap_osdep_t *)&r->osdep[0];
	udi_memset(r->osdep_ptr, 0, sizeof (netmap_osdep_t));
	r->capabilities = UDI_NIC_CAP_USE_RX_CKSUM;
	for (i = 0; i < MAX_NICS && mk_nics[i] != NULL; i++)
		;
	udi_assert(i < MAX_NICS);
	mk_nics[i] = r;
	OS(r)->slot = i;
	if (i >= mk_nnics)
		mk_nnics = i + 1;
}

STATIC void
osnsr_final_cleanup(udi_mgmt_cb_t *cb)
{
	nsrmap_region_data_t *r = UDI_GCB(cb)->context;

	if (mk_nics[OS(r)->slot] == r)
		mk_nics[OS(r)->slot] = NULL;
}

/* Bound: enable at once (no open() here). */
STATIC void
osnsr_bind_done(udi_channel_event_cb_t *cb, udi_status_t status)
{
	nsrmap_region_data_t *r = UDI_GCB(cb)->context;

	udi_channel_event_complete(cb, status);
	if (status == UDI_OK && r != NULL && r->State == BOUND)
		NSR_enable(r->bind_cb, enable_done);
}

STATIC void osnsr_unbind_done(udi_nic_cb_t *cb) { (void)cb; }
STATIC void osnsr_status_ind(udi_nic_status_cb_t *cb) { (void)cb; }
STATIC void osnsr_ctrl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t s) { (void)cb; (void)s; }
STATIC udi_ubit32_t osnsr_max_xfer_size(udi_ubit8_t m) { return m == UDI_NIC_FDDI ? 4500 : 1514; }
STATIC udi_ubit32_t osnsr_min_xfer_size(udi_ubit8_t m) { (void)m; return 14; }
STATIC udi_ubit32_t osnsr_mac_addr_size(udi_ubit8_t m) { (void)m; return 6; }

/* Rx indication: one queue entry per CB of the chain. */
STATIC void
osnsr_rx_packet(udi_nic_rx_cb_t *rx, udi_boolean_t expedited)
{
	nsrmap_region_data_t *r = UDI_GCB(rx)->context;
	udi_nic_rx_cb_t *next;

	(void)expedited;
	for (; rx != NULL; rx = next) {
		nsr_cb_t *pcb = (nsr_cb_t *)NSR_UDI_DEQUEUE_HEAD(&r->rxonq);

		next = rx->chain;
		rx->chain = NULL;
		r->n_packets++;
		udi_assert(pcb != NULL);
		pcb->cbp = UDI_GCB(rx);
		NSR_SET_SCRATCH(pcb->cbp->scratch, pcb);
		NSR_UDI_ENQUEUE_TAIL(&r->rxcbq, &pcb->q);
		OS(r)->rx_pending++;
	}
}

#include "netmap.c"
