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
	NE2K_CB_NIC_CTRL,	// [UDI port fix 17]
	NE2K_CB_ENGINE,		// [UDI port fix 17]
	NE2K_CB_INTR_DETACH,	// [UDI port fix 18]
};
#define NE2K_NUM_TX_CBS	4	// [UDI port fix 5]

#define NE2K_NUM_INTR_EVENT_CBS	4

// === GLOBALS ===
// --- Programmed IO ---
#include "ne2000_pio.h"

// === PROTOTYPES ===
static void	ne2k_go_down(ne2k_rdata_t *rdata);
static void	ne2k_stop(ne2k_rdata_t *rdata);
static udi_pio_trans_call_t	ne2k_stop__done;
static void	ne2k_start(ne2k_rdata_t *rdata);
static udi_pio_trans_call_t	ne2k_start__done;
static udi_timer_tick_call_t	ne2k_tick;
static void	ne2k_leave_bus(ne2k_rdata_t *rdata);
static udi_cb_alloc_call_t	ne2k_leave_bus__detach_cb;
static void	ne2k_free_nic(ne2k_rdata_t *rdata);
static void	ne2k_nd_unbind(ne2k_rdata_t *rdata);
static udi_buf_write_call_t	ne2k_nd_ctrl_ctrl_req__mac;
static void	ne2k_ctrl(ne2k_rdata_t *rdata);
static udi_pio_trans_call_t	ne2k_ctrl__done;
static void	ne2k_ctrl_ack(ne2k_rdata_t *rdata, udi_status_t status);
static udi_boolean_t	ne2k_station_addr(const udi_ubit8_t *a);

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
// [UDI port fix 18] These two were empty
void ne2k_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_ID)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_ubit8_t	flags = 0;

	switch(mgmt_op)
	{
	case UDI_DMGMT_PREPARE_TO_SUSPEND:
		flags = UDI_DMGMT_NONTRANSPARENT;
		break;
	case UDI_DMGMT_UNBIND:	// also after a bind that failed
		ne2k_go_down(rdata);
		rdata->removing = TRUE;
		rdata->mgmt_cb = cb;
		ne2k_ctl_run(rdata);
		return ;
	case UDI_DMGMT_SUSPEND:
	case UDI_DMGMT_SHUTDOWN:
		rdata->suspended = TRUE;
		rdata->mgmt_cb = cb;
		ne2k_ctl_run(rdata);
		return ;
	case UDI_DMGMT_RESUME:
		rdata->suspended = FALSE;
		rdata->want |= NE2K_WANT_RESET;
		ne2k_ctl_run(rdata);
		break;
	default:
		break;
	}
	udi_devmgmt_ack(cb, flags, UDI_OK);
}
void ne2k_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	// UDI_DMGMT_UNBIND has freed everything
	udi_final_cleanup_ack(cb);
}
// --- Control engine
// [UDI port fix 17] Enable, disable, filter changes, resets and unbind all
// program the whole chip. They run one after the other, in this order of
// importance. Whatever ends one calls ne2k_ctl_done.
void ne2k_ctl_run(ne2k_rdata_t *rdata)
{
	if( rdata->op != NE2K_OP_IDLE )
		return ;
	if( rdata->want & NE2K_WANT_DISABLE ) {
		if( rdata->up )
			ne2k_go_down(rdata);	// it came during an enable
		rdata->want = 0;
		rdata->op = NE2K_OP_DISABLE;
		ne2k_stop(rdata);
	}
	else if( rdata->unbind_cb ) {
		ne2k_nd_unbind(rdata);
	}
	else if( rdata->mgmt_cb ) {
		rdata->op = rdata->removing ? NE2K_OP_REMOVE : NE2K_OP_SUSPEND;
		ne2k_stop(rdata);
	}
	else if( rdata->enable_cb && !rdata->suspended ) {
		rdata->op = NE2K_OP_ENABLE;
		ne2k_start(rdata);
	}
	else if( rdata->want & NE2K_WANT_RESET ) {
		rdata->want &= ~NE2K_WANT_RESET;
		if( rdata->up && !rdata->suspended ) {
			rdata->op = NE2K_OP_RESET;
			ne2k_stop(rdata);
		}
	}
	else if( rdata->ctrl_cbs ) {
		rdata->op = NE2K_OP_CTRL;
		ne2k_ctrl(rdata);
	}
}
static void ne2k_ctl_done(ne2k_rdata_t *rdata)
{
	rdata->op = NE2K_OP_IDLE;
	ne2k_ctl_run(rdata);
}
void ne2k_reset_wanted(ne2k_rdata_t *rdata, const char *why)
{
	udi_debug_printf("ne2000: %s, reset\n", why);
	rdata->want |= NE2K_WANT_RESET;
	ne2k_ctl_run(rdata);
}
// From now on nothing goes to the NSR
static void ne2k_go_down(ne2k_rdata_t *rdata)
{
	udi_nic_cb_t	*cb = rdata->enable_cb;

	if( rdata->up ) {
		rdata->up = FALSE;
		udi_timer_cancel(rdata->tick_cb);
		rdata->want |= NE2K_WANT_DISABLE;
	}
	else if( rdata->op == NE2K_OP_ENABLE )
		rdata->want |= NE2K_WANT_DISABLE;	// as soon as it is up
	else if( cb ) {	// [UDI port fix 19]
		// it still waits, and must not come after this
		rdata->enable_cb = NULL;
		udi_nsr_enable_ack(cb, UDI_STAT_TERMINATED);
	}
}
// Reset the chip, which also takes the current frame off it
static void ne2k_stop(ne2k_rdata_t *rdata)
{
	rdata->running = FALSE;
	rdata->stop_wait = TRUE;
	ne2k_stop_try(rdata);
}
void ne2k_stop_try(ne2k_rdata_t *rdata)
{
	if( !rdata->stop_wait || rdata->rx_busy || rdata->tx_pio )
		return ;	// their callbacks call again
	rdata->stop_wait = FALSE;
	if( rdata->pio_mem_mac == NULL ) {
		// the bind failed before there was anything to stop
		ne2k_stop__done(rdata->bus_bind_cb ? UDI_GCB(rdata->bus_bind_cb) : UDI_GCB(rdata->mgmt_cb),
			NULL, UDI_OK, 0);
		return ;
	}
	udi_pio_trans(ne2k_stop__done, rdata->ctl_cb,
		rdata->pio_handles[NE2K_PIO_RESET], 0, NULL, rdata->pio_mem_mac);
}
static void ne2k_stop__done(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t result)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_nic_tx_cb_t	*cb = rdata->tx_cur;

	if( cb ) {
		rdata->tx_cur = NULL;
		rdata->stats.tx_discards ++;
		ne2k_tx_return(rdata, cb);
	}
	while( !rdata->up && (cb = rdata->tx_next_cb) != NULL ) {
		rdata->tx_next_cb = cb->chain;
		cb->chain = NULL;
		rdata->stats.tx_discards ++;
		ne2k_tx_return(rdata, cb);
	}
	switch(rdata->op)
	{
	case NE2K_OP_CTRL:	// UDI_NIC_HW_RESET
	case NE2K_OP_RESET:
		ne2k_start(rdata);
		break;
	case NE2K_OP_REMOVE:
		ne2k_leave_bus(rdata);
		break;
	case NE2K_OP_SUSPEND: {
		udi_mgmt_cb_t	*mgmt_cb = rdata->mgmt_cb;
		rdata->mgmt_cb = NULL;
		udi_devmgmt_ack(mgmt_cb, UDI_DMGMT_NONTRANSPARENT, UDI_OK);
		ne2k_ctl_done(rdata);
		break; }
	default:
		ne2k_ctl_done(rdata);
		break;
	}
}
// The filter as registers
static void ne2k_set_cfg(ne2k_rdata_t *rdata)
{
	udi_ubit8_t	*cfg = rdata->pio_mem_cfg;

	cfg[NE2K_CFG_RCR] = NE2K_RCR_BROADCAST;
	udi_memcpy(cfg + NE2K_CFG_PAR, rdata->curaddr, 6);
	udi_memcpy(cfg + NE2K_CFG_MAR, rdata->hash, 8);
	if( rdata->any_group )
		cfg[NE2K_CFG_RCR] |= NE2K_RCR_MULTICAST;
	if( rdata->all_groups || rdata->promisc ) {
		cfg[NE2K_CFG_RCR] |= NE2K_RCR_MULTICAST;
		udi_memset(cfg + NE2K_CFG_MAR, 0xFF, 8);
	}
	if( rdata->promisc )
		cfg[NE2K_CFG_RCR] |= NE2K_RCR_PROMISC;
}
static void ne2k_start(ne2k_rdata_t *rdata)
{
	*rdata->pio_mem_rx = NE2K_RX_FIRST_PG;
	ne2k_set_cfg(rdata);
	udi_pio_trans(ne2k_start__done, rdata->ctl_cb,
		rdata->pio_handles[NE2K_PIO_ENABLE], 0, NULL, rdata->pio_mem_cfg);
}
static void ne2k_start__done(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t result)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_nic_tx_cb_t	*tx_cbs;
	udi_nic_cb_t	*cb;
	udi_time_t	second = { 1, 0 };

	rdata->running = TRUE;
	rdata->tx_age = 0;
	rdata->rx_skipped = 0;
	switch(rdata->op)
	{
	case NE2K_OP_ENABLE:
		rdata->up = TRUE;
		cb = rdata->enable_cb;
		rdata->enable_cb = NULL;
		udi_nsr_enable_ack(cb, UDI_OK);
		// [UDI port fix 5] hand the NSR our Tx CBs (as shrkudi does at enable)
		tx_cbs = rdata->tx_cbs;
		rdata->tx_cbs = NULL;
		if( tx_cbs )
			udi_nsr_tx_rdy(tx_cbs);
		udi_timer_start_repeating(ne2k_tick, rdata->tick_cb, second);
		// [UDI port fix 4] report link up once enabled (QEMU's ne2k_pci has
		// no link state; the NSR keeps the link down until told otherwise)
		udi_cb_alloc(ne2k_nd_ctrl_enable_req__status_cb, gcb,
			NE2K_CB_NIC_STATUS, rdata->ctrl_channel);
		break;
	case NE2K_OP_CTRL:
		ne2k_ctrl_ack(rdata, UDI_OK);
		break;
	default:
		ne2k_ctl_done(rdata);
		break;
	}
	ne2k_rx_kick(rdata);
	ne2k_tx_run(rdata);
}
// Once per second: a frame that is not sent, a receive interrupt that is lost,
// and errors that ended with the chip stopped
static void ne2k_tick(void *context, udi_ubit32_t nmissed)
{
	ne2k_rdata_t	*rdata = context;

	if( rdata->tx_cur && !rdata->tx_pio && rdata->running && ++rdata->tx_age > 2 ) {
		rdata->stats.tx_errors ++;
		ne2k_reset_wanted(rdata, "transmitter stands still");
	}
	ne2k_rx_kick(rdata);
}
// --- Bus
void ne2k_bus_dev_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_cb_t	*gcb = UDI_GCB(cb);
	ne2k_rdata_t	*rdata = gcb->context;
	
	switch(cb->event)
	{
	case UDI_CHANNEL_BOUND: {
		rdata->active_cb = gcb;
		udi_bus_bind_cb_t *bus_bind_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
		udi_bus_bind_req( bus_bind_cb );
		// continue at ne2k_bus_dev_bus_bind_ack
		return; }
	default:	// [UDI port fix 18]
		udi_channel_event_complete(cb, UDI_OK);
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
	rdata->bus_bind_cb = cb;
	if( status != UDI_OK )
	{
		ne2k_bound(rdata, UDI_STAT_CANNOT_BIND);
		return ;
	}
	rdata->bus_bound = TRUE;
	// [UDI port fix 17] CBs for the engine
	udi_cb_alloc(ne2k_bus_dev_bind__engine_cb, gcb, NE2K_CB_ENGINE, UDI_NULL_CHANNEL);
	// V V V V
}
void ne2k_bus_dev_bind__engine_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ne2k_rdata_t	*rdata = gcb->context;

	if( !rdata->ctl_cb ) {
		rdata->ctl_cb = new_cb;
		udi_cb_alloc(ne2k_bus_dev_bind__engine_cb, gcb, NE2K_CB_ENGINE, UDI_NULL_CHANNEL);
		return ;
	}
	rdata->tick_cb = new_cb;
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
// [UDI port fix 18] Undo the bind, one step per call. The chip is stopped.
static void ne2k_leave_bus(ne2k_rdata_t *rdata)
{
	udi_mgmt_cb_t	*mgmt_cb = rdata->mgmt_cb;
	int	i;

	if( rdata->intr_attached ) {
		udi_cb_alloc(ne2k_leave_bus__detach_cb, UDI_GCB(rdata->bus_bind_cb),
			NE2K_CB_INTR_DETACH, UDI_GCB(rdata->bus_bind_cb)->channel);
		return ;	// continued in ne2k_bus_dev_intr_detach_ack
	}
	if( rdata->bus_bound ) {
		udi_bus_unbind_req(rdata->bus_bind_cb);
		return ;	// continued in ne2k_bus_dev_bus_unbind_ack
	}
	if( rdata->interrupt_channel != UDI_NULL_CHANNEL )
		udi_channel_close(rdata->interrupt_channel);
	rdata->interrupt_channel = UDI_NULL_CHANNEL;
	ne2k_free_nic(rdata);
	for( i = 0; i < N_NE2K_PIO; i ++ ) {
		udi_pio_unmap(rdata->pio_handles[i]);
		rdata->pio_handles[i] = UDI_NULL_PIO_HANDLE;
	}
	udi_mem_free(rdata->pio_mem_mac);
	udi_mem_free(rdata->pio_mem_rx);
	udi_mem_free(rdata->pio_mem_tx);
	udi_mem_free(rdata->pio_mem_cfg);
	rdata->pio_mem_mac = rdata->pio_mem_rx = rdata->pio_mem_cfg = NULL;
	rdata->pio_mem_tx = NULL;
	udi_cb_free(rdata->ctl_cb);
	udi_cb_free(rdata->tick_cb);
	rdata->ctl_cb = rdata->tick_cb = NULL;
	if( rdata->bus_bind_cb )
		udi_cb_free( UDI_GCB(rdata->bus_bind_cb) );
	rdata->bus_bind_cb = NULL;
	rdata->mgmt_cb = NULL;
	udi_devmgmt_ack(mgmt_cb, 0, UDI_OK);
}
static void ne2k_leave_bus__detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t	*cb = UDI_MCB(new_cb, udi_intr_detach_cb_t);
	cb->interrupt_idx = 0;
	udi_intr_detach_req(cb);
}
// The CBs and channels of the NSR
static void ne2k_free_nic(ne2k_rdata_t *rdata)
{
	udi_nic_tx_cb_t	*tx_cb;
	udi_nic_rx_cb_t	*rx_cb;

	while( (tx_cb = rdata->tx_cbs) != NULL ) {
		rdata->tx_cbs = tx_cb->chain;
		udi_cb_free( UDI_GCB(tx_cb) );
	}
	while( (rx_cb = rdata->rx_next_cb) != NULL ) {
		rdata->rx_next_cb = rx_cb->chain;
		if( rx_cb->rx_buf )
			udi_buf_free(rx_cb->rx_buf);
		udi_cb_free( UDI_GCB(rx_cb) );
	}
	if( rdata->tx_channel != UDI_NULL_CHANNEL )
		udi_channel_close(rdata->tx_channel);
	if( rdata->rx_channel != UDI_NULL_CHANNEL )
		udi_channel_close(rdata->rx_channel);
	rdata->tx_channel = rdata->rx_channel = UDI_NULL_CHANNEL;
}
void ne2k_bus_dev_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	rdata->bus_bound = FALSE;
	ne2k_leave_bus(rdata);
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
	// [UDI port fix 18] the dispatcher has taken the handle over
	rdata->pio_handles[NE2K_PIO_IRQACK] = UDI_NULL_PIO_HANDLE;
	rdata->intr_attached = TRUE;
	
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
	udi_mem_alloc(ne2k_bus_dev_bind__mem_cfg, gcb, NE2K_CFG_SIZE, UDI_MEM_MOVABLE);
}
void ne2k_bus_dev_bind__mem_cfg(udi_cb_t *gcb, void *new_mem)	// [UDI port fix 17]
{
	ne2k_rdata_t	*rdata = gcb->context;
	rdata->pio_mem_cfg = new_mem;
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
	udi_memcpy(rdata->curaddr, rdata->macaddr, 6);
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
	ne2k_rdata_t	*rdata = UDI_GCB(intr_detach_cb)->context;
	udi_cb_free( UDI_GCB(intr_detach_cb) );
	rdata->intr_attached = FALSE;
	ne2k_leave_bus(rdata);
}
// --- ND Common
void ne2k_nd_ctrl_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);	// [UDI port fix 18]
}
void ne2k_nd_ctrl_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_chan_index, udi_index_t rx_chan_index)
{
	udi_cb_t	*gcb = UDI_GCB(cb);
	ne2k_rdata_t	*rdata = gcb->context;
	rdata->ctrl_channel = gcb->channel;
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
	cb->max_total_multicast = (udi_ubit8_t)-1;	// [UDI port fix 17] a hash
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rdata->macaddr, 6);
	udi_nsr_bind_ack( cb, UDI_OK );
	// = = = =
}
void ne2k_nd_ctrl_unbind_req(udi_nic_cb_t *cb)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	ne2k_go_down(rdata);
	rdata->unbind_cb = cb;
	ne2k_ctl_run(rdata);
}
// [UDI port fix 18] The chip is stopped. Requests that still wait end here.
static void ne2k_nd_unbind(ne2k_rdata_t *rdata)
{
	udi_nic_cb_t	*cb;

	if( (cb = rdata->enable_cb) != NULL ) {
		rdata->enable_cb = NULL;
		udi_nsr_enable_ack(cb, UDI_STAT_TERMINATED);
	}
	while( rdata->ctrl_cbs ) {
		udi_nic_ctrl_cb_t	*ctrl_cb = rdata->ctrl_cbs;
		rdata->ctrl_cbs = *(udi_nic_ctrl_cb_t **)UDI_GCB(ctrl_cb)->scratch;
		udi_nsr_ctrl_ack(ctrl_cb, UDI_STAT_TERMINATED);
	}
	ne2k_free_nic(rdata);
	cb = rdata->unbind_cb;
	rdata->unbind_cb = NULL;
	udi_nsr_unbind_ack(cb, UDI_OK);
	ne2k_ctl_run(rdata);
}
void ne2k_nd_ctrl_enable_req(udi_nic_cb_t *cb)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	if( rdata->up || rdata->enable_cb || rdata->unbind_cb ) {
		udi_nsr_enable_ack(cb, UDI_STAT_INVALID_STATE);
		return ;
	}
	rdata->enable_cb = cb;
	ne2k_ctl_run(rdata);
}
void ne2k_nd_ctrl_enable_req__status_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_nic_status_cb_t	*stat_cb = UDI_MCB(new_cb, udi_nic_status_cb_t);

	stat_cb->event = UDI_NIC_LINK_UP;
	udi_nsr_status_ind(stat_cb);
	ne2k_ctl_done(rdata);
}
void ne2k_nd_ctrl_disable_req(udi_nic_cb_t *cb)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_cb_free( UDI_GCB(cb) );	// this request has no answer
	ne2k_go_down(rdata);
	ne2k_ctl_run(rdata);
}
void ne2k_nd_ctrl_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_nic_ctrl_cb_t	**last = &rdata->ctrl_cbs;

	switch(cb->command)
	{
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		if( cb->data_buf == NULL ) {	// [UDI port fix 19]
			// there is no buffer path here to allocate one
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			break;
		}
		udi_buf_write(ne2k_nd_ctrl_ctrl_req__mac, UDI_GCB(cb),
			cb->command == UDI_NIC_GET_CURR_MAC ? rdata->curaddr : rdata->macaddr,
			6, cb->data_buf, 0, cb->data_buf->buf_size,
			UDI_NULL_BUF_PATH);
		break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
	case UDI_NIC_ALLMULTI_ON:
	case UDI_NIC_ALLMULTI_OFF:
	case UDI_NIC_SET_CURR_MAC:
	case UDI_NIC_PROMISC_ON:
	case UDI_NIC_PROMISC_OFF:
	case UDI_NIC_HW_RESET:
		while( *last )
			last = UDI_GCB(*last)->scratch;
		*last = cb;
		*(udi_nic_ctrl_cb_t **)UDI_GCB(cb)->scratch = NULL;
		ne2k_ctl_run(rdata);
		break;
	case UDI_NIC_BAD_RXPKT:
		udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		break;
	default:
		udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		break;
	}
}
static void ne2k_nd_ctrl_ctrl_req__mac(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_nic_ctrl_cb_t	*cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);
	cb->data_buf = new_buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}
// Which bit of MAR0-7 a group has: the first six bits of its CRC
static udi_ubit8_t ne2k_hash(const udi_ubit8_t *addr)
{
	udi_ubit32_t	crc = 0xFFFFFFFF;
	int	i, bit;

	for( i = 0; i < 6; i ++ )
		for( bit = 0; bit < 8; bit ++ )
			crc = (crc << 1) ^
				(((crc >> 31) ^ (addr[i] >> bit)) & 1 ? 0x04C11DB7 : 0);
	return (udi_ubit8_t)(crc >> 26);
}
// The oldest request in the queue
static void ne2k_ctrl(ne2k_rdata_t *rdata)
{
	udi_nic_ctrl_cb_t	*cb = rdata->ctrl_cbs;
	udi_size_t	i, n = cb->data_buf ? cb->data_buf->buf_size / 6 : 0;
	udi_ubit8_t	addr[6];

	switch(cb->command)
	{
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		// first the changed addresses, then all that are wanted
		udi_memset(rdata->hash, 0, 8);
		rdata->any_group = FALSE;
		for( i = cb->indicator; i < n; i ++ ) {
			udi_buf_read(cb->data_buf, i * 6, 6, addr);
			rdata->hash[ne2k_hash(addr) >> 3] |= 1 << (ne2k_hash(addr) & 7);
			rdata->any_group = TRUE;
		}
		break;
	case UDI_NIC_SET_CURR_MAC:
		if( n != 0 )
			udi_buf_read(cb->data_buf, 0, 6, addr);
		if( n == 0 || !ne2k_station_addr(addr) ) {
			ne2k_ctrl_ack(rdata, UDI_STAT_NOT_UNDERSTOOD);
			return ;
		}
		udi_memcpy(rdata->curaddr, addr, 6);
		break;
	case UDI_NIC_ALLMULTI_ON:	rdata->all_groups = TRUE;	break;
	case UDI_NIC_ALLMULTI_OFF:	rdata->all_groups = FALSE;	break;
	case UDI_NIC_PROMISC_ON:	rdata->promisc = TRUE;	break;
	case UDI_NIC_PROMISC_OFF:	rdata->promisc = FALSE;	break;
	default:	// UDI_NIC_HW_RESET
		if( rdata->running ) {
			ne2k_stop(rdata);
			return ;
		}
		break;
	}
	if( !rdata->running ) {
		ne2k_ctrl_ack(rdata, UDI_OK);	// ne2k_start does the rest
		return ;
	}
	ne2k_set_cfg(rdata);
	udi_pio_trans(ne2k_ctrl__done, rdata->ctl_cb,
		rdata->pio_handles[NE2K_PIO_FILTER], 0, NULL, rdata->pio_mem_cfg);
}
static void ne2k_ctrl__done(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t result)
{
	ne2k_ctrl_ack(gcb->context, status);
}
static void ne2k_ctrl_ack(ne2k_rdata_t *rdata, udi_status_t status)
{
	udi_nic_ctrl_cb_t	*cb = rdata->ctrl_cbs;
	rdata->ctrl_cbs = *(udi_nic_ctrl_cb_t **)UDI_GCB(cb)->scratch;
	udi_nsr_ctrl_ack(cb, status);
	ne2k_ctl_done(rdata);
}
void ne2k_nd_ctrl_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;

	cb->interface_is_active = rdata->up;
	cb->link_is_active = rdata->running;
	cb->is_full_duplex = FALSE;
	cb->link_mbps = rdata->running ? 10 : 0;
	cb->link_bps = cb->link_mbps * 1000000;
	cb->tx_packets = rdata->stats.tx_packets;
	cb->tx_errors = rdata->stats.tx_errors;
	cb->tx_discards = rdata->stats.tx_discards;
	cb->tx_underrun = 0;
	cb->collisions = 0;
	cb->rx_packets = rdata->stats.rx_packets;
	cb->rx_errors = rdata->stats.rx_errors;
	cb->rx_discards = 0;
	cb->rx_overrun = rdata->stats.rx_overrun;
	if( reset_statistics )
		udi_memset(&rdata->stats, 0, sizeof(rdata->stats));
	udi_nsr_info_ack(cb);
}
// --- IRQ
void ne2k_bus_irq_channel_event_ind(udi_channel_event_cb_t *cb)
{
	// [UDI port fix 18]
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_channel_t	channel = UDI_GCB(cb)->channel;
	udi_ubit8_t	event = cb->event;

	udi_channel_event_complete(cb, UDI_OK);
	if( event == UDI_CHANNEL_CLOSED ) {
		rdata->interrupt_channel = UDI_NULL_CHANNEL;
		udi_channel_close(channel);
	}
}
void ne2k_bus_irq_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_ubit16_t	irqs = cb->intr_result;

	udi_intr_event_rdy(cb);
	if( irqs & NE2K_IRQ_RXE )
		rdata->stats.rx_errors ++;
	if( irqs & NE2K_IRQ_PRX )
		ne2k_rx_kick(rdata);
	// [UDI port fix 15] the chip is ready for the next frame
	if( irqs & (NE2K_IRQ_PTX | NE2K_IRQ_TXE) )
		ne2k_tx_done(rdata, (irqs & NE2K_IRQ_TXE) == 0);
	// [UDI port fix 17] the receiver has stopped in the middle of a frame
	if( irqs & NE2K_IRQ_OVW ) {
		rdata->stats.rx_overrun ++;
		ne2k_reset_wanted(rdata, "receive ring overflow");
	}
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
	// [UDI port fix 17] scratch links the requests that wait
	{NE2K_CB_NIC_CTRL  , NE2K_META_NIC, UDI_NIC_CTRL_CB_NUM       , sizeof(udi_nic_ctrl_cb_t *), 0,NULL},
	{NE2K_CB_INTR_DETACH, NE2K_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,NULL},	// [UDI port fix 18]
	{0}
};
// [UDI port fix 17]
udi_gcb_init_t ne2k_gcb_init_list[] = {
	{NE2K_CB_ENGINE, 0},
	{0}
};
const udi_init_t	udi_init_info = {
	.primary_init_info = &ne2k_pri_init,
	.ops_init_list = ne2k_ops_list,
	.cb_init_list = ne2k_cb_init_list,
	.gcb_init_list = ne2k_gcb_init_list,
};
