/*
 * mapper/linux-vfio/net/netmap_lvx.c -- linux-vfio glue for the common
 * network mapper (mapper/common/net/netmap.c): the NSR side of a UDI NIC,
 * ending in the frame interface of env/linux-vfio/lvx_nic.h, which the
 * TAP bridge (lvx_tap.c) connects to a Linux network interface.
 *
 * It implements the osnsr_* hooks netmap.c calls:
 *   - the link is enabled as soon as the mapper is bound (there is no
 *     open() to wait for: the TAP interface is the user);
 *   - received frames (each CB of a chained udi_nsr_rx_ind on its own)
 *     wait on rxcbq until lvx_nic_rx copies them out;
 *   - work that must run INSIDE a mapper region (sending a frame,
 *     returning an Rx CB to the driver) is queued as a callback on that
 *     region and runs from the env's run queue, never from the caller's
 *     stack: lvx_nic_* are called from the main loop with no region
 *     active, and only read mapper state directly.
 * A Tx CB comes back from the driver with its buffer still attached; it
 * is rewritten in place (udi_buf_write), so no buffer leaks per frame.
 *
 * C90.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
 * INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#define UDI_NIC_VERSION 0x101
#define UDI_GIO_VERSION 0x101

#include <udi_env.h>
#include <udi_nic.h>
#include "lvx_nic.h"
#include "netmap_lvx.h"
#include "netmap.h"

#ifndef STATIC
#define STATIC static
#endif

/* Defined by netmap.c, included at the end. */
STATIC void NSR_enable(udi_cb_t *, void (*)(udi_cb_t *, udi_status_t));
STATIC void NSR_return_packet(udi_nic_rx_cb_t *);
STATIC nsrmap_Tx_region_data_t *NSR_txdata(nsrmap_region_data_t *);

/* The hooks netmap.c calls. */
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

STATIC void lvx_in_region(udi_cb_t *, void (*)(udi_cb_t *));
STATIC void lvx_tx_start(udi_cb_t *);
STATIC void lvx_tx_written(udi_cb_t *, udi_buf_t *);
STATIC void lvx_rx_give_back(udi_cb_t *);
STATIC void lvx_enabled(udi_cb_t *, udi_status_t);

/* One NIC per mapper instance; this env runs one instance (the TAP). */
static nsrmap_region_data_t *the_nsr;

#define OSD(r)	((r)->osdep_ptr)

/* ---- the frame interface (main loop, no region active) --------------- */

static int
usable(void)
{
	return the_nsr != NULL && the_nsr->bind_status == UDI_OK &&
	       (the_nsr->State == ENABLED || the_nsr->State == ACTIVE);
}

int
lvx_nic_link(void)
{
	if (!usable())
		return LVX_NIC_NOTREADY;
	return BTST(the_nsr->NSR_state, NsrmapS_LinkUp) ? 1 : 0;
}

int
lvx_nic_mac(unsigned char *out6)
{
	if (the_nsr == NULL || the_nsr->bind_status != UDI_OK ||
	    the_nsr->State == UNBOUND || the_nsr->State == BINDING ||
	    the_nsr->link_info.mac_addr_len < 6)
		return LVX_NIC_NOTREADY;
	udi_memcpy(out6, the_nsr->link_info.mac_addr, 6);
	return 0;
}

unsigned long
lvx_nic_rx_pending(void)
{
	return usable() ? OSD(the_nsr)->rx_pending : 0;
}

void
lvx_nic_stats(unsigned long st[5])
{
	netmap_osdep_t *o = the_nsr != NULL ? OSD(the_nsr) : NULL;

	st[0] = o ? o->tx_queued : 0;
	st[1] = o ? o->tx_busy : 0;
	st[2] = o ? o->rx_delivered : 0;
	st[3] = o ? o->rx_errors : 0;
	st[4] = o ? o->rx_truncated : 0;
}

/*
 * Copy the frame now (the caller's memory is gone when we return), take a
 * free Tx CB, and let the Tx region do the rest.
 */
int
lvx_nic_tx(const unsigned char *frame, unsigned long len)
{
	nsrmap_Tx_region_data_t *tx;
	nsr_cb_t *pcb;
	udi_cb_t *gcb;
	void *copy;

	if (!usable())
		return LVX_NIC_NOTREADY;
	tx = NSR_txdata(the_nsr);
	if (tx == NULL || !BTST(tx->NSR_state, NsrmapS_Enabled))
		return LVX_NIC_NOTREADY;
	if (len == 0 || len > tx->buf_size)
		return LVX_NIC_BADLEN;
	if (NSR_UDI_QUEUE_EMPTY(&tx->cbq) ||
	    (copy = _OSDEP_MEM_ALLOC(len, UDI_MEM_NOZERO, UDI_NOWAIT)) == NULL) {
		OSD(the_nsr)->tx_busy++;
		return LVX_NIC_BUSY;
	}
	udi_memcpy(copy, frame, len);
	pcb = (nsr_cb_t *)NSR_UDI_DEQUEUE_HEAD(&tx->cbq);
	gcb = pcb->cbp;
	NSR_SET_SCRATCH(gcb->scratch, pcb);
	NSR_SET_SCRATCH_1(gcb->scratch, copy);
	NSR_SET_SCRATCH_2(gcb->scratch, (void *)(udi_size_t)len);
	tx->n_packets++;
	OSD(the_nsr)->tx_queued++;
	lvx_in_region(gcb, lvx_tx_start);
	return 0;
}

/* The oldest received frame (cut to max); its CB goes back to the driver
 * from the primary region.  Frames the driver marked bad are skipped. */
long
lvx_nic_rx(unsigned char *buf, unsigned long max)
{
	nsr_cb_t *pcb;
	udi_nic_rx_cb_t *rxcb;
	udi_size_t n;

	if (!usable())
		return LVX_NIC_NOTREADY;
	while (!NSR_UDI_QUEUE_EMPTY(&the_nsr->rxcbq)) {
		pcb = (nsr_cb_t *)NSR_UDI_DEQUEUE_HEAD(&the_nsr->rxcbq);
		OSD(the_nsr)->rx_pending--;
		rxcb = UDI_MCB(pcb->cbp, udi_nic_rx_cb_t);
		if (rxcb->rx_status != UDI_OK || rxcb->rx_buf == NULL) {
			OSD(the_nsr)->rx_errors++;
			lvx_in_region(UDI_GCB(rxcb), lvx_rx_give_back);
			continue;
		}
		n = rxcb->rx_buf->buf_size;
		if (n > max) {
			OSD(the_nsr)->rx_truncated++;
			n = max;
		}
		udi_buf_read(rxcb->rx_buf, 0, n, buf);
		OSD(the_nsr)->rx_delivered++;
		lvx_in_region(UDI_GCB(rxcb), lvx_rx_give_back);
		return (long)n;
	}
	return 0;
}

/* ---- region-side work ---------------------------------------------- */

/*
 * Run fn(gcb) inside the region at gcb's channel end.  The CB is idle and
 * ours, so its callback slot can carry the call: the env dispatches it as
 * a one-argument callback (_UDI_CT_CANCEL) when it drains the region's
 * queue.  An idle region not yet scheduled goes on the env run queue
 * (_OSDEP_REGION_SCHEDULE, which also releases the region lock).
 */
STATIC void
lvx_in_region(udi_cb_t *gcb, void (*fn)(udi_cb_t *))
{
	_udi_region_t *rgn = ((_udi_channel_t *)gcb->channel)->chan_region;
	_udi_cb_t *cb = _UDI_CB_TO_HEADER(gcb);

	cb->cb_flags |= _UDI_CB_CALLBACK;
	cb->cb_func = (_udi_callback_func_t *)fn;
	cb->op_idx = _UDI_CT_CANCEL;
	REGION_LOCK(rgn);
	_UDI_REGION_Q_APPEND(rgn, &cb->cb_qlink);
	if (!REGION_IS_ACTIVE(rgn) && !REGION_IN_SCHED_Q(rgn)) {
		_OSDEP_REGION_SCHEDULE(rgn);
		return;
	}
	REGION_UNLOCK(rgn);
}

/* Tx region: put the frame into the CB's buffer (reusing the old one). */
STATIC void
lvx_tx_start(udi_cb_t *gcb)
{
	nsrmap_Tx_region_data_t *tx = gcb->context;
	udi_nic_tx_cb_t *txcb = UDI_MCB(gcb, udi_nic_tx_cb_t);
	udi_buf_t *old = txcb->tx_buf;
	void *copy, *lenp;

	NSR_GET_SCRATCH_1(gcb->scratch, copy);
	NSR_GET_SCRATCH_2(gcb->scratch, lenp);
	udi_buf_write(lvx_tx_written, gcb, copy, (udi_size_t)lenp, old, 0,
		      old != NULL ? old->buf_size : 0, tx->buf_path);
}

STATIC void
lvx_tx_written(udi_cb_t *gcb, udi_buf_t *buf)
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
lvx_rx_give_back(udi_cb_t *gcb)
{
	NSR_return_packet(UDI_MCB(gcb, udi_nic_rx_cb_t));
}

STATIC void
lvx_enabled(udi_cb_t *gcb, udi_status_t status)
{
	(void)gcb;
	if (status != UDI_OK)
		_OSDEP_PRINTF("netmap_lvx: enable status %d\n",
			      (udi_sbit32_t)status);
}

/* ---- osnsr_* --------------------------------------------------------- */

STATIC void
osnsr_init(nsrmap_region_data_t *rdata)
{
	rdata->osdep_ptr = (netmap_osdep_t *)&rdata->osdep[0];
	udi_memset(rdata->osdep_ptr, 0, sizeof (netmap_osdep_t));
	rdata->capabilities = UDI_NIC_CAP_USE_RX_CKSUM;
	udi_assert(the_nsr == NULL);	/* one NIC per process */
	the_nsr = rdata;
}

STATIC void
osnsr_final_cleanup(udi_mgmt_cb_t *cb)
{
	if (the_nsr == UDI_GCB(cb)->context)
		the_nsr = NULL;
}

STATIC void
osnsr_bind_done(udi_channel_event_cb_t *cb, udi_status_t status)
{
	nsrmap_region_data_t *rdata = UDI_GCB(cb)->context;

	udi_channel_event_complete(cb, status);
	if (status == UDI_OK && rdata != NULL && rdata->State == BOUND)
		NSR_enable(rdata->bind_cb, lvx_enabled);
}

STATIC void
osnsr_unbind_done(udi_nic_cb_t *cb)
{
	(void)cb;
}

STATIC void
osnsr_status_ind(udi_nic_status_cb_t *cb)
{
	(void)cb;
}

STATIC udi_ubit32_t
osnsr_max_xfer_size(udi_ubit8_t media)
{
	return media == UDI_NIC_FDDI ? 4500 : 1514;
}

STATIC udi_ubit32_t
osnsr_min_xfer_size(udi_ubit8_t media)
{
	(void)media;
	return 14;
}

STATIC udi_ubit32_t
osnsr_mac_addr_size(udi_ubit8_t media)
{
	(void)media;
	return 6;
}

STATIC void
osnsr_rx_packet(udi_nic_rx_cb_t *rxcb, udi_boolean_t expedited)
{
	nsrmap_region_data_t *rdata = UDI_GCB(rxcb)->context;
	udi_nic_rx_cb_t *next;
	nsr_cb_t *pcb;

	(void)expedited;
	for (; rxcb != NULL; rxcb = next) {
		next = rxcb->chain;
		rxcb->chain = NULL;
		rdata->n_packets++;
		pcb = (nsr_cb_t *)NSR_UDI_DEQUEUE_HEAD(&rdata->rxonq);
		udi_assert(pcb != NULL);	/* one container per Rx CB */
		pcb->cbp = UDI_GCB(rxcb);
		NSR_SET_SCRATCH(pcb->cbp->scratch, pcb);
		NSR_UDI_ENQUEUE_TAIL(&rdata->rxcbq, &pcb->q);
		OSD(rdata)->rx_pending++;
	}
}

STATIC void
osnsr_ctrl_ack(udi_nic_ctrl_cb_t *cb, udi_status_t status)
{
	(void)cb;
	(void)status;
}

#include "netmap.c"
