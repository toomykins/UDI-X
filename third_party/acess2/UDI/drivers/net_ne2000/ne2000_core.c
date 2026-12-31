/*
 * UDI Ne2000 NIC Driver
 * By John Hodge (thePowersGang)
 * Altered (2026) for the UDI port: see third_party/acess2/PROVENANCE.md
 *
 * ne2000_core.c
 * - UDI initialisation 
 */
#include "ne2000_common.h"

enum {
	NE2K_META_BUS = 1,
	NE2K_META_NIC,
};
enum {
	NE2K_OPS_DEV = 1,
	NE2K_OPS_CTRL,
	NE2K_OPS_TX,
	NE2K_OPS_RX,
	NE2K_OPS_IRQ,
};
enum {
	NE2K_CB_BUS_BIND = 1,
	NE2K_CB_INTR,
	NE2K_CB_INTR_EVENT,
	NE2K_CB_NIC_STATUS,	// [UDI port fix 4]
	NE2K_CB_NIC_TX,		// [UDI port fix 5]
};
#define NE2K_NUM_TX_CBS	4	// [UDI port fix 5]

#define NE2K_NUM_INTR_EVENT_CBS	4

// === GLOBALS ===
// --- Programmed IO ---
#include "ne2000_pio.h"

// === CODE ===
// --- Management
void ne2k_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;

	rdata->rx_next_page = NE2K_RX_FIRST_PG;
	
	udi_usage_res(cb);
}
void ne2k_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t enumeration_level)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *attr_list = cb->attr_list;
	
	switch(enumeration_level)
	{
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		// Emit the ND binding
		DPT_SET_ATTR32(attr_list, "if_num", 0);
		attr_list ++;
		DPT_SET_ATTR_STRING(attr_list, "if_media", "eth", 3);
		attr_list ++;
		NE2K_SET_ATTR_STRFMT(attr_list, "identifier", 2*6+1, "%02X%02X%02X%02X%02X%02X",
			rdata->macaddr[0], rdata->macaddr[1], rdata->macaddr[2],
			rdata->macaddr[3], rdata->macaddr[4], rdata->macaddr[5] );
		attr_list ++;
		cb->attr_valid_length = attr_list - cb->attr_list;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, NE2K_OPS_CTRL);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	// [UDI port fix 2] every level must be answered (as shrkudi does)
	case UDI_ENUMERATE_NEW:		// no hot-plugged children
	case UDI_ENUMERATE_DIRECTED:	// one child only
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	case UDI_ENUMERATE_RELEASE:	// nothing held per child
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_assert(!"invalid enumeration_level");
		break;
	}
}
void ne2k_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_ID)
{
}
void ne2k_final_cleanup_req(udi_mgmt_cb_t *cb)
{
}
// --- Bus
void ne2k_bus_dev_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_cb_t	*gcb = UDI_GCB(cb);
	ne2k_rdata_t	*rdata = gcb->context;
	
	switch(cb->event)
	{
	case UDI_CHANNEL_CLOSED:
		break;
	case UDI_CHANNEL_BOUND: {
		rdata->active_cb = gcb;
		udi_bus_bind_cb_t *bus_bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
		udi_bus_bind_req( bus_bind_cb );
		// continue at ne2k_bus_dev_bus_bind_ack
		return; }
	default:
		udi_assert(!"invalid channel event");
		break;
	}
}
// [UDI port fix 14] Answers the UDI_CHANNEL_BOUND event of the bus
static void ne2k_bound(ne2k_rdata_t *rdata, udi_status_t status)
{
	udi_cb_t	*gcb = rdata->active_cb;
	rdata->active_cb = NULL;
	udi_channel_event_complete( UDI_MCB(gcb, udi_channel_event_cb_t), status );
}
void ne2k_bus_dev_bus_bind_ack(udi_bus_bind_cb_t *cb,
	udi_dma_constraints_t dma_constraints, udi_ubit8_t perferred_endianness, udi_status_t status)
{
	udi_cb_t	*gcb = UDI_GCB(cb);
	ne2k_rdata_t	*rdata = gcb->context;
	
	// [UDI port fix 14] no DMA, so the constraints are not needed
	udi_dma_constraints_free(dma_constraints);
	if( status != UDI_OK )
	{
		ne2k_bound(rdata, UDI_STAT_CANNOT_BIND);
		return ;
	}
	// Set up PIO handles
	rdata->init.pio_index = -1;
	ne2k_bus_dev_bind__pio_map(gcb, UDI_NULL_PIO_HANDLE);
}
void ne2k_bus_dev_bind__pio_map(udi_cb_t *gcb, udi_pio_handle_t new_pio_handle)
{
	ne2k_rdata_t	*rdata = gcb->context;
	
	if( rdata->init.pio_index != (udi_index_t)-1 )
	{
		rdata->pio_handles[rdata->init.pio_index] = new_pio_handle;
	}
	rdata->init.pio_index ++;
	if( rdata->init.pio_index < NE2K_NUM_PIO_OPS )
	{
		udi_pio_map(ne2k_bus_dev_bind__pio_map, gcb,
			UDI_PCI_BAR_0, 0, 0x20,
			ne2k_pio_ops[rdata->init.pio_index].trans_list,
			ne2k_pio_ops[rdata->init.pio_index].list_length,
			UDI_PIO_LITTLE_ENDIAN, 0, 0
			);
		return ;
	}
	
	// [UDI port fix 3] reset the card BEFORE attaching the interrupt: the
	// attach arms it (label 0 of the IRQACK list sets IMR), and the reset
	// list clears IMR, so resetting after arming left IMR = 0 for good.
	// [UDI port fix 1] movable memory for the PIO lists' UDI_PIO_MEM
	udi_mem_alloc(ne2k_bus_dev_bind__mem_mac, gcb, 6, UDI_MEM_MOVABLE);
	// V V V V
}
void ne2k_bus_dev_bind__intr_chanel(udi_cb_t *gcb, udi_channel_t new_channel)
{
	ne2k_rdata_t	*rdata = gcb->context;
	
	rdata->interrupt_channel = new_channel;
	
	udi_cb_alloc(ne2k_bus_dev_bind__intr_attach, gcb, NE2K_CB_INTR, gcb->channel);
	// V V V V
}
void ne2k_bus_dev_bind__intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_intr_attach_cb_t	*intr_cb = UDI_MCB(new_cb, udi_intr_attach_cb_t);
	intr_cb->interrupt_idx = 0;
	intr_cb->min_event_pend = 2;
	intr_cb->preprocessing_handle = rdata->pio_handles[NE2K_PIO_IRQACK];
	udi_intr_attach_req(intr_cb);
	// continued in ne2k_bus_dev_intr_attach_ack
}
void ne2k_bus_dev_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
}
void ne2k_bus_dev_intr_attach_ack(udi_intr_attach_cb_t *intr_attach_cb, udi_status_t status)
{
	udi_cb_t	*gcb = UDI_GCB(intr_attach_cb);
	ne2k_rdata_t	*rdata = gcb->context;
	// continuing from ne2k_bus_dev_bind__intr_attach
	if( status != UDI_OK ) {
		udi_cb_free( UDI_GCB(intr_attach_cb) );
		ne2k_bound(rdata, UDI_STAT_CANNOT_BIND);	// [UDI port fix 14]
		return ;
	}
	
	rdata->intr_attach_cb = intr_attach_cb;
	
	rdata->init.n_intr_event_cb = 0;
	udi_cb_alloc(ne2k_bus_dev_bind__intr_event_cb, gcb, NE2K_CB_INTR_EVENT, rdata->interrupt_channel);
	// V V V V
}
void ne2k_bus_dev_bind__intr_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ne2k_rdata_t	*rdata = gcb->context;
	
	udi_intr_event_cb_t *intr_event_cb = UDI_MCB(new_cb, udi_intr_event_cb_t);
	udi_intr_event_rdy(intr_event_cb);
	rdata->init.n_intr_event_cb ++;
	
	if( rdata->init.n_intr_event_cb < NE2K_NUM_INTR_EVENT_CBS )
	{
		udi_cb_alloc(ne2k_bus_dev_bind__intr_event_cb, gcb,
			NE2K_CB_INTR_EVENT, rdata->interrupt_channel);
		// A A A A
		return ;
	}

	// Done! (Finally)  [UDI port fix 3: was after the card reset]
	udi_cb_free( UDI_GCB(rdata->intr_attach_cb) );	// [UDI port fix 14]
	rdata->intr_attach_cb = NULL;
	ne2k_bound(rdata, UDI_OK);
	// = = = =
}
void ne2k_bus_dev_bind__mem_mac(udi_cb_t *gcb, void *new_mem)
{
	ne2k_rdata_t	*rdata = gcb->context;
	rdata->pio_mem_mac = new_mem;
	udi_mem_alloc(ne2k_bus_dev_bind__mem_rx, gcb, 1, UDI_MEM_MOVABLE);
}
void ne2k_bus_dev_bind__mem_rx(udi_cb_t *gcb, void *new_mem)
{
	ne2k_rdata_t	*rdata = gcb->context;
	rdata->pio_mem_rx = new_mem;
	*rdata->pio_mem_rx = NE2K_RX_FIRST_PG;
	udi_mem_alloc(ne2k_bus_dev_bind__mem_tx, gcb, sizeof(udi_ubit16_t),
		UDI_MEM_MOVABLE);
}
void ne2k_bus_dev_bind__mem_tx(udi_cb_t *gcb, void *new_mem)
{
	ne2k_rdata_t	*rdata = gcb->context;
	rdata->pio_mem_tx = new_mem;
	udi_pio_trans(ne2k_bus_dev_bind__card_reset, gcb,
		rdata->pio_handles[NE2K_PIO_RESET], 0, NULL, rdata->pio_mem_mac);
	// V V V V
}

// An address that one station can have
static udi_boolean_t ne2k_station_addr(const udi_ubit8_t *a)
{
	return !(a[0] & 1) && (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]);
}
void ne2k_bus_dev_bind__card_reset(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t result)
{	
	ne2k_rdata_t	*rdata = gcb->context;
	udi_memcpy(rdata->macaddr, rdata->pio_mem_mac, 6);
	udi_mem_free(rdata->pio_mem_mac);
	rdata->pio_mem_mac = NULL;
	// [UDI port fix 14] no card, or none with an address
	if( status != UDI_OK || result != 0 || !ne2k_station_addr(rdata->macaddr) )
	{
		udi_debug_printf("ne2000: no usable card (status %x, result %d)\n",
			status, result);
		ne2k_bound(rdata, UDI_STAT_CANNOT_BIND);
		return ;
	}

	// Next: Bind interrupt  [UDI port fix 3: was before the card reset]
	// - spawn_idx = Interrupt number (0)
	udi_channel_spawn(ne2k_bus_dev_bind__intr_chanel, gcb, gcb->channel,
		0, NE2K_OPS_IRQ, rdata);
	// V V V V
}
void ne2k_bus_dev_intr_detach_ack(udi_intr_detach_cb_t *intr_detach_cb)
{
}
// --- ND Common
void ne2k_nd_ctrl_channel_event_ind(udi_channel_event_cb_t *cb)
{
}
void ne2k_nd_ctrl_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_chan_index, udi_index_t rx_chan_index)
{
	udi_cb_t	*gcb = UDI_GCB(cb);
	ne2k_rdata_t	*rdata = gcb->context;
	rdata->init.rx_chan_index = rx_chan_index;
	udi_channel_spawn(ne2k_nd_ctrl_bind__tx_chan_ok, gcb, gcb->channel, tx_chan_index, NE2K_OPS_TX, rdata);
	// V V V V
}
void ne2k_nd_ctrl_bind__tx_chan_ok(udi_cb_t *gcb, udi_channel_t new_channel)
{
	ne2k_rdata_t	*rdata = gcb->context;
	rdata->tx_channel = new_channel;
	udi_channel_spawn(ne2k_nd_ctrl_bind__rx_chan_ok, gcb, gcb->channel,
		rdata->init.rx_chan_index, NE2K_OPS_RX, rdata);
	// V V V V
}
void ne2k_nd_ctrl_bind__rx_chan_ok(udi_cb_t *gcb, udi_channel_t new_channel)
{
	ne2k_rdata_t	*rdata = gcb->context;
	rdata->rx_channel = new_channel;

	// [UDI port fix 5] the NSR can only transmit with Tx CBs from us
	rdata->n_tx_cbs = 0;
	udi_cb_alloc(ne2k_nd_ctrl_bind__tx_cb, gcb, NE2K_CB_NIC_TX,
		rdata->tx_channel);
}
void ne2k_nd_ctrl_bind__tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_nic_tx_cb_t	*tx_cb = UDI_MCB(new_cb, udi_nic_tx_cb_t);

	tx_cb->chain = rdata->tx_cbs;
	rdata->tx_cbs = tx_cb;
	if( ++rdata->n_tx_cbs < NE2K_NUM_TX_CBS ) {
		udi_cb_alloc(ne2k_nd_ctrl_bind__tx_cb, gcb, NE2K_CB_NIC_TX,
			rdata->tx_channel);
		return ;
	}
	
	udi_nic_bind_cb_t *cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_ETHER;
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 0;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rdata->macaddr, 6);
	udi_nsr_bind_ack( cb, UDI_OK );
	// = = = =
}
void ne2k_nd_ctrl_unbind_req(udi_nic_cb_t *cb)
{
}
void ne2k_nd_ctrl_enable_req(udi_nic_cb_t *cb)
{
	udi_cb_t	*gcb = UDI_GCB(cb);
	ne2k_rdata_t	*rdata = gcb->context;
	udi_pio_trans(ne2k_nd_ctrl_enable_req__trans_done, gcb,
		rdata->pio_handles[NE2K_PIO_ENABLE], 0, NULL, NULL);
}
void ne2k_nd_ctrl_enable_req__trans_done(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t res)
{
	if( status != UDI_OK ) {
		udi_nsr_enable_ack( UDI_MCB(gcb, udi_nic_cb_t), status );
		return ;
	}
	// [UDI port fix 4] report link up once enabled (QEMU's ne2k_pci has no
	// link state; the NSR keeps the link down until told otherwise)
	udi_cb_alloc(ne2k_nd_ctrl_enable_req__status_cb, gcb,
		NE2K_CB_NIC_STATUS, gcb->channel);
}
void ne2k_nd_ctrl_enable_req__status_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_nic_status_cb_t	*stat_cb = UDI_MCB(new_cb, udi_nic_status_cb_t);

	ne2k_rdata_t	*rdata = gcb->context;

	udi_nsr_enable_ack( UDI_MCB(gcb, udi_nic_cb_t), UDI_OK );
	// [UDI port fix 5] hand the NSR our Tx CBs (as shrkudi does at enable)
	if( rdata->tx_cbs ) {
		udi_nsr_tx_rdy(rdata->tx_cbs);
		rdata->tx_cbs = NULL;
	}
	stat_cb->event = UDI_NIC_LINK_UP;
	udi_nsr_status_ind(stat_cb);
}
void ne2k_nd_ctrl_disable_req(udi_nic_cb_t *cb)
{
}
void ne2k_nd_ctrl_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
}
void ne2k_nd_ctrl_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
}
// --- IRQ
void ne2k_bus_irq_channel_event_ind(udi_channel_event_cb_t *cb)
{
}
void ne2k_bus_irq_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	udi_debug_printf("ne2k_bus_irq_intr_event_ind: flags=%x, intr_result=%x\n",
		flags, cb->intr_result);
	if( cb->intr_result & 0x01 )
	{
		ne2k_intr__rx_ok( UDI_GCB(cb) );
	}
	if( cb->intr_result & 0x40 )
	{
		// ne2k_intr__rdma( UDI_GCB(cb) );
	}
	// TODO: TX IRQs
	udi_intr_event_rdy(cb);
}

// === Definition structures ===
udi_mgmt_ops_t	ne2k_mgmt_ops = {
	ne2k_usage_ind,
	ne2k_enumerate_req,
	ne2k_devmgmt_req,
	ne2k_final_cleanup_req
};
udi_ubit8_t	ne2k_mgmt_op_flags[4] = {0,0,0,0};
udi_bus_device_ops_t	ne2k_bus_dev_ops = {
	ne2k_bus_dev_channel_event_ind,
	ne2k_bus_dev_bus_bind_ack,
	ne2k_bus_dev_bus_unbind_ack,
	ne2k_bus_dev_intr_attach_ack,
	ne2k_bus_dev_intr_detach_ack
};
udi_ubit8_t	ne2k_bus_dev_ops_flags[5] = {0};
udi_nd_ctrl_ops_t	ne2k_nd_ctrl_ops = {
	ne2k_nd_ctrl_channel_event_ind,
	ne2k_nd_ctrl_bind_req,
	ne2k_nd_ctrl_unbind_req,
	ne2k_nd_ctrl_enable_req,
	ne2k_nd_ctrl_disable_req,
	ne2k_nd_ctrl_ctrl_req,
	ne2k_nd_ctrl_info_req
};
udi_ubit8_t	ne2k_nd_ctrl_ops_flags[7] = {0};
udi_nd_tx_ops_t	ne2k_nd_tx_ops = {
	ne2k_nd_tx_channel_event_ind,
	ne2k_nd_tx_tx_req,
	ne2k_nd_tx_exp_tx_req
};
udi_ubit8_t	ne2k_nd_tx_ops_flags[3] = {0};
udi_nd_rx_ops_t	ne2k_nd_rx_ops = {
	ne2k_nd_rx_channel_event_ind,
	ne2k_nd_rx_rx_rdy
};
udi_ubit8_t	ne2k_nd_rx_ops_flags[2] = {0};
udi_intr_handler_ops_t	ne2k_bus_irq_ops = {
	ne2k_bus_irq_channel_event_ind,
	ne2k_bus_irq_intr_event_ind
};
udi_ubit8_t	ne2k_bus_irq_ops_flags[2] = {0};

udi_primary_init_t	ne2k_pri_init = {
	.mgmt_ops = &ne2k_mgmt_ops,
	.mgmt_op_flags = ne2k_mgmt_op_flags,
	.mgmt_scratch_requirement = 0,
	.enumeration_attr_list_length = 4,
	.rdata_size = sizeof(ne2k_rdata_t),
	.child_data_size = 0,
	.per_parent_paths = 0
};
udi_ops_init_t	ne2k_ops_list[] = {
	{
		NE2K_OPS_DEV, NE2K_META_BUS, UDI_BUS_DEVICE_OPS_NUM,
		0,
		(udi_ops_vector_t*)&ne2k_bus_dev_ops,
		ne2k_bus_dev_ops_flags
	},
	{
		NE2K_OPS_CTRL, NE2K_META_NIC, UDI_ND_CTRL_OPS_NUM,
		0,
		(udi_ops_vector_t*)&ne2k_nd_ctrl_ops,
		ne2k_nd_ctrl_ops_flags
	},
	{
		NE2K_OPS_TX, NE2K_META_NIC, UDI_ND_TX_OPS_NUM,
		0,
		(udi_ops_vector_t*)&ne2k_nd_tx_ops,
		ne2k_nd_tx_ops_flags
	},
	{
		NE2K_OPS_RX, NE2K_META_NIC, UDI_ND_RX_OPS_NUM,
		0,
		(udi_ops_vector_t*)&ne2k_nd_rx_ops,
		ne2k_nd_rx_ops_flags
	},
	{
		NE2K_OPS_IRQ, NE2K_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM,
		0,
		(udi_ops_vector_t*)&ne2k_bus_irq_ops,
		ne2k_bus_irq_ops_flags
	},
	{0}
};
udi_cb_init_t ne2k_cb_init_list[] = {
	{NE2K_CB_BUS_BIND  , NE2K_META_BUS, UDI_BUS_BIND_CB_NUM       , 0, 0,NULL},
	{NE2K_CB_INTR      , NE2K_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0,NULL},
	{NE2K_CB_INTR_EVENT, NE2K_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM , 0, 0,NULL},
	{NE2K_CB_NIC_STATUS, NE2K_META_NIC, UDI_NIC_STATUS_CB_NUM     , 0, 0,NULL},	// [UDI port fix 4]
	{NE2K_CB_NIC_TX    , NE2K_META_NIC, UDI_NIC_TX_CB_NUM         , 0, 0,NULL},	// [UDI port fix 5]
	{0}
};
const udi_init_t	udi_init_info = {
	.primary_init_info = &ne2k_pri_init,
	.ops_init_list = ne2k_ops_list,
	.cb_init_list = ne2k_cb_init_list,
};
