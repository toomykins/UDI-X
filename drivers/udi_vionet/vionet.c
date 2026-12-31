/*
 * drivers/udi_vionet/vionet.c -- UDI network driver (ND, udi_nic) for the
 * virtio network device (OASIS VIRTIO 1.2 §5.1) over virtio-PCI.  The
 * transport, device initialisation and virtqueues are the shared library
 * in drivers/virtio (virtio.h).  Strict ISO C90, one region.
 *
 * Features: VIRTIO_F_VERSION_1 (always), VIRTIO_NET_F_MAC (the device's
 * address; else a locally administered one), VIRTIO_NET_F_STATUS (link
 * state, from the configuration-change interrupt; else always up),
 * VIRTIO_F_EVENT_IDX when offered.  No checksum or segmentation offload
 * (VIRTIO_NET_F_CSUM / GUEST_CSUM off), no mergeable receive buffers, no
 * control queue: the device stays in its reset receive mode
 * (promiscuous on QEMU), so the NSR's filter requests are accepted and
 * changed nothing.
 *
 * Queues: receiveq1 (0) and transmitq1 (1).  Every buffer is a 2 KiB
 * half of a 4 KiB DMA page: VNET_NRX receive buffers, VNET_NTX transmit
 * slots.  Each starts with the 12-byte struct virtio_net_hdr (§5.1.6,
 * VERSION_1 layout, num_buffers included); frames are copied, into a
 * transmit slot behind a zeroed header, and out of a receive buffer
 * into the NSR's udi_buf.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>

#include "../virtio/virtio.h"

/* ---- indices (udiprops.txt) ------------------------------------------- */

#define VN_META_BUS	1
#define VN_META_NIC	2

#define VN_OPS_DEV	1
#define VN_OPS_CTRL	2
#define VN_OPS_TX	3
#define VN_OPS_RX	4
#define VN_OPS_INTR	5

#define VN_CB_BUS_BIND		1
#define VN_CB_INTR_ATTACH	2
#define VN_CB_INTR_EVENT	3
#define VN_CB_INTR_DETACH	4
#define VN_CB_NIC_STATUS	5
#define VN_CB_NIC_TX		6
#define VN_CB_GCB		7

/* ---- the device (§5.1) -------------------------------------------------- */

#define VIRTIO_NET_F_CSUM	0
#define VIRTIO_NET_F_MAC	5
#define VIRTIO_NET_F_STATUS	16
#define VIRTIO_NET_S_LINK_UP	1
#define VNET_CFG_MAC		0	/* u8 mac[6] */
#define VNET_CFG_STATUS		6	/* le16 status */
/* struct virtio_net_hdr: 12 bytes (VERSION_1 always has num_buffers);
 * a legacy device without MRG_RXBUF (we never ask) uses 10 (§5.1.6.1) */
#define VNET_HDR_MODERN		12
#define VNET_HDR_LEGACY		10
#define VNET_HDR		(vio_legacy(&rd->v) ? VNET_HDR_LEGACY : \
				 VNET_HDR_MODERN)

#define VNET_Q_RX		0
#define VNET_Q_TX		1

#define VNET_NRX		16	/* receive buffers */
#define VNET_NTX		16	/* transmit slots */
#define VNET_BUF		2048
#define VNET_NPAGES		((VNET_NRX + VNET_NTX) / 2)
#define VNET_MTU		1500
#define VNET_MAX_FRAME		1514	/* without FCS */

typedef struct {
	vio_dev_t	v;		/* first: the library's */

	udi_ubit8_t	mac[6];
	udi_ubit8_t	cfg[8];
	udi_boolean_t	link_up, link_reported, status_busy;
	vio_page_t	pg[VNET_NPAGES];	/* rx buffers, then tx slots */
	udi_boolean_t	have_pages;
	udi_buf_path_t	buf_path;
	udi_boolean_t	have_path;
	udi_ubit8_t	tag[VNET_NRX + VNET_NTX];	/* cookies */

	/* NIC side */
	udi_channel_t	nic_ctrl_ch, tx_channel, rx_channel;
	udi_index_t	rx_chan_index;
	udi_boolean_t	nsr_bound, enabled;
	udi_mgmt_cb_t	*unbind_wait;	/* devmgmt waiting for the NSR */

	/* TX */
	udi_nic_tx_cb_t	*tx_free;	/* ours, not with the NSR */
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*txq_head, *txq_tail;	/* waiting for a slot */
	udi_nic_tx_cb_t	*slot_cb[VNET_NTX];
	udi_ubit8_t	slot_free[VNET_NTX];
	udi_ubit8_t	n_slot_free;

	/* RX */
	udi_ubit8_t	rxd_slot[VNET_NRX];	/* completed, not yet copied */
	udi_ubit16_t	rxd_len[VNET_NRX];
	udi_ubit8_t	rxd_head, rxd_n;
	udi_nic_rx_cb_t	*rx_head, *rx_tail;	/* the NSR's, empty */
	udi_boolean_t	rx_busy;	/* a copy into an rx cb in flight */
	udi_ubit8_t	rx_cur;		/* its slot */

	/* counters */
	udi_ubit32_t	tx_packets, rx_packets, tx_discards, rx_discards,
			rx_errors;
} vnet_rdata_t;

static void link_report(vnet_rdata_t *rd);
static void rx_kick(vnet_rdata_t *rd);
static void tx_start(vnet_rdata_t *rd);
static void tx_reclaim(vnet_rdata_t *rd);
static void broken_check(vnet_rdata_t *rd);

#define RD(v)		((vnet_rdata_t *)(v))
#define SLOT_VA(rd, s)	((udi_ubit8_t *)(rd)->pg[(s) / 2].va + \
			 ((s) & 1) * VNET_BUF)
#define SLOT_BUS(rd, s)	((rd)->pg[(s) / 2].bus + ((s) & 1) * VNET_BUF)
/* slots 0..NRX-1 receive, NRX.. transmit */
#define TX_SLOT(i)	(VNET_NRX + (i))

/* ---- receive ------------------------------------------------------------ */

/* give receive buffer s to the device */
static void
rx_post(vnet_rdata_t *rd, udi_ubit8_t s)
{
	vio_seg_t seg;

	seg.bus = SLOT_BUS(rd, s);
	seg.len = VNET_BUF;
	seg.dev_writes = 1;
	if (!vio_vq_add(&rd->v.vq[VNET_Q_RX], &seg, 1, &rd->tag[s]))
		udi_assert(0);		/* there is one entry per buffer */
}

/* collect what the device filled */
static void
rx_collect(vnet_rdata_t *rd)
{
	vio_vq_t *q = &rd->v.vq[VNET_Q_RX];
	udi_ubit8_t *c, s, re = 0;
	udi_ubit32_t len;

	while ((c = vio_vq_used(&rd->v, q, &len)) != NULL) {
		s = (udi_ubit8_t)(c - rd->tag);
		if (len < VNET_HDR + 14 || len > VNET_HDR + VNET_MAX_FRAME ||
		    !rd->enabled) {
			/* runt, oversized, or nobody to give it to */
			if (rd->enabled)
				rd->rx_errors++;
			else
				rd->rx_discards++;
			rx_post(rd, s);
			re = 1;
			continue;
		}
		rd->rxd_slot[(rd->rxd_head + rd->rxd_n) % VNET_NRX] = s;
		rd->rxd_len[(rd->rxd_head + rd->rxd_n) % VNET_NRX] =
			(udi_ubit16_t)(len - VNET_HDR);
		rd->rxd_n++;
	}
	if (re)
		vio_vq_publish(&rd->v, q);
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	vnet_rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	udi_ubit8_t *f = SLOT_VA(rd, rd->rx_cur) + VNET_HDR;

	cb->rx_buf = new_buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = (f[0] & f[1] & f[2] & f[3] & f[4] & f[5]) == 0xFF ?
			 UDI_NIC_RX_BROADCAST : (f[0] & 1) ? UDI_NIC_RX_HASH :
			 UDI_NIC_RX_EXACT;
	rd->rx_packets++;
	rd->rx_busy = FALSE;
	rx_post(rd, rd->rx_cur);
	vio_vq_publish(&rd->v, &rd->v.vq[VNET_Q_RX]);
	udi_nsr_rx_ind(cb);
	rx_kick(rd);
}

static void
rx_kick(vnet_rdata_t *rd)
{
	udi_nic_rx_cb_t *cb;
	udi_ubit8_t s;
	udi_ubit16_t len;

	if (rd->rx_busy || !rd->v.running)
		return;
	rx_collect(rd);
	if (rd->rxd_n == 0 || (cb = rd->rx_head) == NULL)
		return;			/* rx_rdy or the interrupt kicks */
	rd->rx_head = cb->chain;
	if (rd->rx_head == NULL)
		rd->rx_tail = NULL;
	cb->chain = NULL;
	s = rd->rxd_slot[rd->rxd_head];
	len = rd->rxd_len[rd->rxd_head];
	rd->rxd_head = (udi_ubit8_t)((rd->rxd_head + 1) % VNET_NRX);
	rd->rxd_n--;
	rd->rx_busy = TRUE;
	rd->rx_cur = s;
	/* may call back before it returns: nothing after this */
	udi_buf_write(rx_copied, UDI_GCB(cb), SLOT_VA(rd, s) + VNET_HDR, len,
		      cb->rx_buf, 0, cb->rx_buf != NULL ?
		      cb->rx_buf->buf_size : 0, rd->buf_path);
}

static void
vn_nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	vnet_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->rx_tail)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	while (cb->chain)
		cb = cb->chain;
	rd->rx_tail = cb;
	rx_kick(rd);
	broken_check(rd);
}

static void
vn_nd_rx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- transmit ------------------------------------------------------------ */

/* hand cbs back to the NSR (enabled) or keep them */
static void
tx_give_back(vnet_rdata_t *rd, udi_nic_tx_cb_t *head)
{
	udi_nic_tx_cb_t *t;

	if (head == NULL)
		return;
	if (rd->enabled) {
		udi_nsr_tx_rdy(head);
		return;
	}
	for (t = head; t->chain != NULL; t = t->chain)
		;
	t->chain = rd->tx_free;
	rd->tx_free = head;
}

static void
tx_reclaim(vnet_rdata_t *rd)
{
	vio_vq_t *q = &rd->v.vq[VNET_Q_TX];
	udi_nic_tx_cb_t *head = NULL, *tail = NULL, *cb;
	udi_ubit8_t *c, i;

	while ((c = vio_vq_used(&rd->v, q, NULL)) != NULL) {
		i = (udi_ubit8_t)(c - rd->tag - VNET_NRX);
		cb = rd->slot_cb[i];
		rd->slot_cb[i] = NULL;
		rd->slot_free[rd->n_slot_free++] = i;
		rd->tx_packets++;
		cb->chain = NULL;
		if (tail)
			tail->chain = cb;
		else
			head = cb;
		tail = cb;
	}
	tx_give_back(rd, head);
}

static void
tx_start(vnet_rdata_t *rd)
{
	vio_vq_t *q = &rd->v.vq[VNET_Q_TX];
	udi_nic_tx_cb_t *cb, *drop = NULL;
	udi_ubit8_t i, *p;
	udi_size_t len;
	vio_seg_t seg;
	udi_boolean_t any = FALSE;

	while (rd->v.running && !rd->v.broken && rd->link_up &&
	       rd->n_slot_free > 0 && (cb = rd->txq_head) != NULL) {
		rd->txq_head = cb->chain;
		if (rd->txq_head == NULL)
			rd->txq_tail = NULL;
		cb->chain = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (len == 0 || len > VNET_MAX_FRAME) {
			rd->tx_discards++;
			cb->chain = drop;
			drop = cb;
			continue;
		}
		i = rd->slot_free[--rd->n_slot_free];
		p = SLOT_VA(rd, TX_SLOT(i));
		udi_memset(p, 0, VNET_HDR);	/* no offload, no GSO */
		udi_buf_read(cb->tx_buf, 0, len, p + VNET_HDR);
		seg.bus = SLOT_BUS(rd, TX_SLOT(i));
		seg.len = (udi_ubit32_t)(VNET_HDR + len);
		seg.dev_writes = 0;
		rd->slot_cb[i] = cb;
		if (!vio_vq_add(q, &seg, 1, &rd->tag[TX_SLOT(i)]))
			udi_assert(0);	/* one entry per slot */
		any = TRUE;
	}
	if (any)
		vio_vq_publish(&rd->v, q);
	tx_give_back(rd, drop);
}

static void
vn_nd_tx_req(udi_nic_tx_cb_t *cb)
{
	vnet_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		if (rd->txq_tail)
			rd->txq_tail->chain = cb;
		else
			rd->txq_head = cb;
		rd->txq_tail = cb;
	}
	tx_reclaim(rd);
	tx_start(rd);
	broken_check(rd);
}

static void
vn_nd_exp_tx_req(udi_nic_tx_cb_t *cb)
{
	vn_nd_tx_req(cb);
}

static void
vn_nd_tx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* every queued frame back to its owner, dropped (disable, link loss) */
static void
txq_flush(vnet_rdata_t *rd)
{
	udi_nic_tx_cb_t *head = rd->txq_head, *t;

	rd->txq_head = rd->txq_tail = NULL;
	for (t = head; t != NULL; t = t->chain)
		rd->tx_discards++;
	tx_give_back(rd, head);
}

/* ---- the library's hooks -------------------------------------------------- */

static void
link_status_got(vio_dev_t *v, udi_status_t st)
{
	vnet_rdata_t *rd = RD(v);
	udi_boolean_t up;

	if (st != UDI_OK || v->gone)
		up = FALSE;
	else
		up = (vio_le16(rd->cfg) & VIRTIO_NET_S_LINK_UP) != 0;
	if (up != rd->link_up)
		udi_debug_printf("vionet: link %s\n", up ? "up" : "down");
	rd->link_up = up;
	link_report(rd);
	if (up)
		tx_start(rd);
}

static void
vn_config_changed(vio_dev_t *v)
{
	vnet_rdata_t *rd = RD(v);

	if (v->gone || v->broken) {
		link_status_got(v, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (!vio_has(v, VIRTIO_NET_F_STATUS))
		return;
	(void)vio_cfg_xfer(v, 0, NULL, 0, VNET_CFG_STATUS, 2, rd->cfg,
			   link_status_got);
}

/* vio_vq_used found an error of the device: no more frames, so no link */
static void
broken_check(vnet_rdata_t *rd)
{
	if (rd->v.broken && rd->link_up)
		link_status_got(&rd->v, UDI_STAT_HW_PROBLEM);
}

static void
vn_queue_intr(vio_dev_t *v)
{
	vnet_rdata_t *rd = RD(v);

	tx_reclaim(rd);
	tx_start(rd);
	rx_kick(rd);
	broken_check(rd);
}

static void
vn_running(vio_dev_t *v)
{
	vnet_rdata_t *rd = RD(v);

	vio_vq_publish(v, &v->vq[VNET_Q_RX]);	/* the buffers posted */
	link_report(rd);
}

/* start: pages, buffer path, MAC, link state, receive buffers */
static void start_pages(vio_dev_t *v, udi_status_t st);
static void start_path(udi_cb_t *gcb, udi_buf_path_t path);
static void start_mac(vio_dev_t *v, udi_status_t st);
static void start_status(vio_dev_t *v, udi_status_t st);

static void
vn_start(vio_dev_t *v)
{
	vnet_rdata_t *rd = RD(v);
	udi_ubit8_t i;

	for (i = 0; i < VNET_NRX + VNET_NTX; i++)
		rd->tag[i] = i;
	for (i = 0; i < VNET_NTX; i++)
		rd->slot_free[i] = i;
	rd->n_slot_free = VNET_NTX;
	vio_pages_alloc(v, rd->pg, VNET_NPAGES, start_pages);
}

static void
start_pages(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	RD(v)->have_pages = TRUE;
	udi_buf_path_alloc(start_path, v->d_gcb);
}

static void
start_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	vnet_rdata_t *rd = gcb->context;
	vio_dev_t *v = &rd->v;

	rd->buf_path = path;
	rd->have_path = TRUE;
	if (vio_has(v, VIRTIO_NET_F_MAC))
		(void)vio_cfg_xfer(v, 0, NULL, 0, VNET_CFG_MAC, 6, rd->mac,
				   start_mac);
	else {
		/* a locally administered address (§5.1.5: we may choose) */
		rd->mac[0] = 0x02; rd->mac[1] = 0x00; rd->mac[2] = 0x56;
		rd->mac[3] = 0x49; rd->mac[4] = 0x4F; rd->mac[5] = 0x01;
		start_mac(v, UDI_OK);
	}
}

static void
start_mac(vio_dev_t *v, udi_status_t st)
{
	vnet_rdata_t *rd = RD(v);

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	udi_debug_printf("vionet: mac %02x:%02x:%02x:%02x:%02x:%02x%s\n",
			 rd->mac[0], rd->mac[1], rd->mac[2], rd->mac[3],
			 rd->mac[4], rd->mac[5], vio_has(v, VIRTIO_NET_F_MAC) ?
			 "" : " (ours: the device has none)");
	if (vio_has(v, VIRTIO_NET_F_STATUS))
		(void)vio_cfg_xfer(v, 0, NULL, 0, VNET_CFG_STATUS, 2, rd->cfg,
				   start_status);
	else {
		vio_put16(rd->cfg, VIRTIO_NET_S_LINK_UP);
		start_status(v, UDI_OK);
	}
}

static void
start_status(vio_dev_t *v, udi_status_t st)
{
	vnet_rdata_t *rd = RD(v);
	udi_ubit8_t s;

	if (st != UDI_OK) {
		vio_start_done(v, st);
		return;
	}
	rd->link_up = (vio_le16(rd->cfg) & VIRTIO_NET_S_LINK_UP) != 0;
	/* the receive buffers, published once DRIVER_OK is set */
	for (s = 0; s < VNET_NRX; s++)
		rx_post(rd, s);
	vio_start_done(v, UDI_OK);
}

/* a tx cb we hold, with its frame if it was not given back */
static void
tx_cb_free(udi_nic_tx_cb_t *t)
{
	if (t->tx_buf != NULL)
		udi_buf_free(t->tx_buf);
	udi_cb_free(UDI_GCB(t));
}

/* the device is reset: free what we hold */
static void
vn_release(vio_dev_t *v)
{
	vnet_rdata_t *rd = RD(v);
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;
	udi_ubit8_t i, nrx = 0;

	for (i = 0; i < VNET_NTX; i++)
		if ((t = rd->slot_cb[i]) != NULL) {
			rd->slot_cb[i] = NULL;
			tx_cb_free(t);
		}
	while ((t = rd->txq_head) != NULL) {
		rd->txq_head = t->chain;
		tx_cb_free(t);
	}
	while ((t = rd->tx_free) != NULL) {
		rd->tx_free = t->chain;
		tx_cb_free(t);
	}
	while ((r = rd->rx_head) != NULL) {
		nrx++;
		rd->rx_head = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = NULL;
	rd->txq_tail = NULL;
	if (rd->have_pages)
		vio_pages_free(rd->pg, VNET_NPAGES);
	rd->have_pages = FALSE;
	if (rd->have_path)
		udi_buf_path_free(rd->buf_path);
	rd->have_path = FALSE;
	udi_debug_printf("vionet: released (%d rx cbs held)\n", (int)nrx);
	udi_debug_printf("vionet: tx %u rx %u, discarded tx %u rx "
			 "%u, rx errors %u\n", (unsigned)rd->tx_packets,
			 (unsigned)rd->rx_packets, (unsigned)rd->tx_discards,
			 (unsigned)rd->rx_discards, (unsigned)rd->rx_errors);
}

const vio_driver_t vio_driver = {
	VIRTIO_ID_NET, "vionet",
	(1UL << VIRTIO_NET_F_MAC) | (1UL << VIRTIO_NET_F_STATUS) |
	(1UL << VIRTIO_F_EVENT_IDX), 0,
	2, { VNET_NRX, VNET_NTX, 0 },
	VN_OPS_INTR, VN_CB_INTR_ATTACH, VN_CB_INTR_EVENT, VN_CB_INTR_DETACH,
	VN_CB_GCB,
	vn_start, vn_running, vn_queue_intr, vn_config_changed, vn_release
};

/* ---- link status to the NSR ----------------------------------------------- */

static void
status_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vnet_rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled) {
		udi_cb_free(new_cb);
		return;
	}
	rd->link_reported = rd->link_up;
	s->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	link_report(rd);
}

static void
link_report(vnet_rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy ||
	    rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(status_cb_got, rd->v.d_gcb, VN_CB_NIC_STATUS,
		     rd->nic_ctrl_ch);
}

/* ---- NIC control ---------------------------------------------------------- */

static void nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
vn_nd_ctrl_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
vn_nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	vnet_rdata_t *rd = gcb->context;

	if (!rd->v.running || rd->nsr_bound) {
		udi_nsr_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->nic_ctrl_ch = gcb->channel;
	rd->rx_chan_index = rx_idx;
	udi_channel_spawn(nic_bind_tx_ch, gcb, gcb->channel, tx_idx,
			  VN_OPS_TX, rd);
}

static void
nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	vnet_rdata_t *rd = gcb->context;

	rd->tx_channel = ch;
	udi_channel_spawn(nic_bind_rx_ch, gcb, gcb->channel, rd->rx_chan_index,
			  VN_OPS_RX, rd);
}

static void
nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	vnet_rdata_t *rd = gcb->context;

	rd->rx_channel = ch;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(nic_bind_tx_cb, gcb, VN_CB_NIC_TX, rd->tx_channel);
}

static void
nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vnet_rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->tx_buf = NULL;
	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < VNET_NTX) {
		udi_cb_alloc(nic_bind_tx_cb, gcb, VN_CB_NIC_TX,
			     rd->tx_channel);
		return;
	}
	rd->nsr_bound = TRUE;
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_GIGETHER;	/* nominal: virtio has none */
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;		/* checksum offload off */
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 0;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
vn_nd_unbind_req(udi_nic_cb_t *cb)
{
	vnet_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m;

	udi_debug_printf("vionet: NSR unbinds\n");
	rd->enabled = FALSE;
	rd->nsr_bound = FALSE;
	/*
	 * Close our ends of the Tx and Rx channels we spawned, while the
	 * NSR's regions are there to close theirs in answer (the env
	 * destroys only bind channels with a region).  The CBs we hold
	 * for them are freed in vn_release.
	 */
	if (rd->tx_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->tx_channel);
	if (rd->rx_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->rx_channel);
	rd->tx_channel = rd->rx_channel = UDI_NULL_CHANNEL;
	udi_nsr_unbind_ack(cb, UDI_OK);
	if ((m = rd->unbind_wait) != NULL) {
		rd->unbind_wait = NULL;
		vio_teardown(&rd->v, m);
	}
}

static void
vn_nd_enable_req(udi_nic_cb_t *cb)
{
	vnet_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *t;

	if (!rd->v.running || rd->v.broken) {
		udi_nsr_enable_ack(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->enabled = TRUE;
	rd->link_reported = FALSE;
	udi_nsr_enable_ack(cb, UDI_OK);
	t = rd->tx_free;
	rd->tx_free = NULL;
	if (t != NULL)
		udi_nsr_tx_rdy(t);
	link_report(rd);
	rx_kick(rd);
}

static void
vn_nd_disable_req(udi_nic_cb_t *cb)
{
	vnet_rdata_t *rd = UDI_GCB(cb)->context;

	udi_debug_printf("vionet: disabled\n");
	rd->enabled = FALSE;
	txq_flush(rd);
}

static void
vn_nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:
	case UDI_NIC_PROMISC_OFF:
	case UDI_NIC_ALLMULTI_ON:
	case UDI_NIC_ALLMULTI_OFF:
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		/* no control queue: the device receives everything */
		break;
	case UDI_NIC_HW_RESET:
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	udi_nsr_ctrl_ack(cb, st);
}

static void
vn_nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	vnet_rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = TRUE;
	cb->link_mbps = rd->link_up ? 1000 : 0;	/* nominal */
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = 0;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = 0;
	cb->rx_overrun = 0;
	cb->collisions = 0;
	if (reset_statistics) {
		rd->tx_packets = rd->rx_packets = rd->rx_errors = 0;
		rd->tx_discards = rd->rx_discards = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- management --------------------------------------------------------- */

static void
vn_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
set_attr_str(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
vn_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	vnet_rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	static const char hex[] = "0123456789ABCDEF";
	char id[13];
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "if_num");
		UDI_ATTR32_SET(a->attr_value, 0);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		set_attr_str(a, "if_media", "eth");
		a++;
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->mac[i] >> 4];
			id[2 * i + 1] = hex[rd->mac[i] & 15];
		}
		id[12] = 0;
		set_attr_str(a, "identifier", id);
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VN_OPS_CTRL);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

static void
vn_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	vnet_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->unbind_wait != NULL ||
	    rd->v.unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("vionet: unbind\n");
	rd->enabled = FALSE;
	if (rd->nsr_bound) {		/* the NSR's unbind comes first */
		rd->unbind_wait = cb;
		return;
	}
	vio_teardown(&rd->v, cb);
}

static void
vn_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t vn_mgmt_ops = {
	vn_usage_ind,
	vn_enumerate_req,
	vn_devmgmt_req,
	vn_final_cleanup_req
};
static udi_nd_ctrl_ops_t vn_nd_ctrl_ops = {
	vn_nd_ctrl_channel_event_ind,
	vn_nd_bind_req,
	vn_nd_unbind_req,
	vn_nd_enable_req,
	vn_nd_disable_req,
	vn_nd_ctrl_req,
	vn_nd_info_req
};
static udi_nd_tx_ops_t vn_nd_tx_ops = {
	vn_nd_tx_channel_event_ind,
	vn_nd_tx_req,
	vn_nd_exp_tx_req
};
static udi_nd_rx_ops_t vn_nd_rx_ops = {
	vn_nd_rx_channel_event_ind,
	vn_nd_rx_rdy
};

static const udi_ubit8_t vn_flags[8] = { 0 };

static udi_primary_init_t vn_primary_init = {
	&vn_mgmt_ops,
	vn_flags,		/* mgmt op flags */
	0,			/* mgmt scratch */
	4,			/* enumeration attr list length */
	sizeof (vnet_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t vn_ops_init_list[] = {
	{ VN_OPS_DEV, VN_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_bus_device_ops, vn_flags },
	{ VN_OPS_CTRL, VN_META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vn_nd_ctrl_ops, vn_flags },
	{ VN_OPS_TX, VN_META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vn_nd_tx_ops, vn_flags },
	{ VN_OPS_RX, VN_META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vn_nd_rx_ops, vn_flags },
	{ VN_OPS_INTR, VN_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vio_intr_handler_ops, vn_flags },
	{ 0 }
};

static udi_cb_init_t vn_cb_init_list[] = {
	{ VN_CB_BUS_BIND, VN_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ VN_CB_INTR_ATTACH, VN_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,
	  NULL },
	{ VN_CB_INTR_EVENT, VN_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ VN_CB_INTR_DETACH, VN_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ VN_CB_NIC_STATUS, VN_META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ VN_CB_NIC_TX, VN_META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t vn_gcb_init_list[] = {
	{ VN_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&vn_primary_init,
	NULL,			/* secondary regions */
	vn_ops_init_list,
	vn_cb_init_list,
	vn_gcb_init_list,
	NULL			/* cb_select_list */
};
