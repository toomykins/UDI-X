/*
 * UDI Ne2000 NIC Driver
 * By John Hodge (thePowersGang)
 * Altered (2026) for the UDI port: see third_party/acess2/PROVENANCE.md
 *
 * ne2000_common.h
 * - Shared definitions
 */
#ifndef _NE2000_COMMON_H_
#define _NE2000_COMMON_H_

#define UDI_VERSION	0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION 0x101
#define UDI_NIC_VERSION	0x101

#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>

#include "ne2000_hw.h"

#define ARRAY_SIZEOF(arr)	(sizeof(arr)/sizeof(arr[0]))

enum {
	NE2K_PIO_RESET,
	NE2K_PIO_ENABLE,
	NE2K_PIO_RX,
	NE2K_PIO_IRQACK,
	NE2K_PIO_FILTER,	// [UDI port fix 17]
	NE2K_PIO_TX,
	N_NE2K_PIO
};

/* [UDI port fix 17] offsets in pio_mem_cfg */
#define NE2K_CFG_RCR	0
#define NE2K_CFG_PAR	1
#define NE2K_CFG_MAR	7
#define NE2K_CFG_SIZE	15

/* [UDI port fix 17] what the control engine does now, and what it shall do */
enum {
	NE2K_OP_IDLE,
	NE2K_OP_DISABLE,
	NE2K_OP_ENABLE,
	NE2K_OP_CTRL,
	NE2K_OP_RESET,
	NE2K_OP_SUSPEND,
	NE2K_OP_REMOVE
};
#define NE2K_WANT_DISABLE	0x01
#define NE2K_WANT_RESET		0x02

typedef struct
{
	udi_init_context_t	init_context;

	udi_cb_t	*active_cb;

	udi_intr_attach_cb_t	*intr_attach_cb;

	struct {
		udi_index_t	pio_index;
		udi_index_t	n_intr_event_cb;
	
		udi_index_t	rx_chan_index;
	} init;
	
	udi_pio_handle_t	pio_handles[N_NE2K_PIO];
	udi_channel_t	interrupt_channel;
	udi_channel_t	rx_channel;
	udi_channel_t	tx_channel;
	
	udi_nic_rx_cb_t	*rx_next_cb;
	udi_nic_rx_cb_t	*rx_last_cb;
	udi_ubit8_t	rx_next_page;
	/* [UDI port fix 10] one ring read in flight; rx_more: there may be
	 * frames in the ring; rx_loop: ne2k_rx_run is at work */
	udi_boolean_t	rx_busy, rx_more, rx_loop;
	udi_ubit16_t	rx_skipped;	/* bad lengths in a row */
	
	udi_ubit8_t	macaddr[6];	/* from the PROM */

	/* [UDI port fix 1] udi_pio_trans mem_ptr must be movable memory (core
	 * spec 5.2.1), not region data or a buffer's fields */
	udi_ubit8_t	*pio_mem_mac;	/* reset: the PROM's MAC lands here */
	udi_ubit8_t	*pio_mem_rx;	/* rx: next RX page, owned by PIO */
	udi_ubit16_t	*pio_mem_tx;	/* tx: frame length */
	udi_ubit8_t	*pio_mem_cfg;	/* enable, filter: see NE2K_CFG_SIZE */

	/* [UDI port fix 5] Tx CBs for the NSR, chained; posted at enable */
	udi_nic_tx_cb_t	*tx_cbs;
	udi_index_t	n_tx_cbs;

	/* [UDI port fix 15] frames that wait, and the one in the chip */
	udi_nic_tx_cb_t	*tx_next_cb;
	udi_nic_tx_cb_t	*tx_cur;
	udi_boolean_t	tx_pio;		/* a service call has tx_cur's CB */
	udi_boolean_t	tx_sent;	/* the chip has finished it */
	udi_boolean_t	tx_loop;	/* ne2k_tx_run is at work */
	udi_ubit8_t	tx_age;		/* seconds that it has been there */

	/* [UDI port fix 17] control engine, see ne2k_ctl_run */
	udi_boolean_t	up;		/* the NSR has enabled it */
	udi_boolean_t	running;	/* the chip is started */
	udi_boolean_t	suspended;
	udi_boolean_t	stop_wait;	/* for rx_busy and tx_pio */
	udi_ubit8_t	op, want;
	udi_cb_t	*ctl_cb, *tick_cb;
	udi_channel_t	ctrl_channel;
	udi_nic_cb_t	*enable_cb, *unbind_cb;
	udi_nic_ctrl_cb_t	*ctrl_cbs;	/* linked through scratch */
	udi_mgmt_cb_t	*mgmt_cb;
	udi_boolean_t	removing;	/* it is UDI_DMGMT_UNBIND */
	udi_bus_bind_cb_t	*bus_bind_cb;
	udi_boolean_t	bus_bound, intr_attached;
	udi_ubit8_t	curaddr[6];	/* the address in use */
	udi_ubit8_t	hash[8];	/* groups, as in MAR0-7 */
	udi_boolean_t	any_group, all_groups, promisc;
	struct {
		udi_ubit32_t	tx_packets, tx_errors, tx_discards;
		udi_ubit32_t	rx_packets, rx_errors, rx_overrun;
	} stats;
} ne2k_rdata_t;

// === MACROS ===
/* Copied from http://projectudi.cvs.sourceforge.net/viewvc/projectudi/udiref/driver/udi_dpt/udi_dpt.h */
#define DPT_SET_ATTR_BOOLEAN(attr, name, val)	\
		udi_strcpy((attr)->attr_name, (name)); \
		(attr)->attr_type = UDI_ATTR_BOOLEAN; \
		(attr)->attr_length = sizeof(udi_boolean_t); \
		UDI_ATTR32_SET((attr)->attr_value, (val))

#define DPT_SET_ATTR32(attr, name, val)	\
		udi_strcpy((attr)->attr_name, (name)); \
		(attr)->attr_type = UDI_ATTR_UBIT32; \
		(attr)->attr_length = sizeof(udi_ubit32_t); \
		UDI_ATTR32_SET((attr)->attr_value, (val))

#define DPT_SET_ATTR_ARRAY8(attr, name, val, len) \
		udi_strcpy((attr)->attr_name, (name)); \
		(attr)->attr_type = UDI_ATTR_ARRAY8; \
		(attr)->attr_length = (len); \
		udi_memcpy((attr)->attr_value, (val), (len))

#define DPT_SET_ATTR_STRING(attr, name, val, len) \
		udi_strcpy((attr)->attr_name, (name)); \
		(attr)->attr_type = UDI_ATTR_STRING; \
		(attr)->attr_length = (len); \
		udi_strncpy_rtrim((char *)(attr)->attr_value, (val), (len))
#define NE2K_SET_ATTR_STRFMT(attr, name, maxlen, fmt, ...) \
		udi_strcpy((attr)->attr_name, (name)); \
		(attr)->attr_type = UDI_ATTR_STRING; \
		(attr)->attr_length = udi_snprintf((char *)(attr)->attr_value, (maxlen), (fmt) ,## __VA_ARGS__ )

extern udi_usage_ind_op_t	ne2k_usage_ind;
extern udi_enumerate_req_op_t	ne2k_enumerate_req;
extern udi_devmgmt_req_op_t	ne2k_devmgmt_req;
extern udi_final_cleanup_req_op_t	ne2k_final_cleanup_req;

extern udi_channel_event_ind_op_t	ne2k_bus_dev_channel_event_ind;
extern udi_bus_bind_ack_op_t	ne2k_bus_dev_bus_bind_ack;
extern udi_pio_map_call_t	ne2k_bus_dev_bind__pio_map;
extern udi_channel_spawn_call_t	ne2k_bus_dev_bind__intr_chanel;
extern udi_cb_alloc_call_t	ne2k_bus_dev_bind__intr_attach;
extern udi_bus_unbind_ack_op_t	ne2k_bus_dev_bus_unbind_ack;
extern udi_intr_attach_ack_op_t	ne2k_bus_dev_intr_attach_ack;
extern udi_cb_alloc_call_t	ne2k_bus_dev_bind__intr_event_cb;
extern udi_mem_alloc_call_t	ne2k_bus_dev_bind__mem_mac;
extern udi_mem_alloc_call_t	ne2k_bus_dev_bind__mem_rx;
extern udi_mem_alloc_call_t	ne2k_bus_dev_bind__mem_tx;
extern udi_pio_trans_call_t	ne2k_bus_dev_bind__card_reset;
extern udi_intr_detach_ack_op_t	ne2k_bus_dev_intr_detach_ack;

extern udi_channel_event_ind_op_t	ne2k_nd_ctrl_channel_event_ind;
extern udi_nd_bind_req_op_t	ne2k_nd_ctrl_bind_req;
extern udi_channel_spawn_call_t	ne2k_nd_ctrl_bind__tx_chan_ok;
extern udi_channel_spawn_call_t	ne2k_nd_ctrl_bind__rx_chan_ok;
extern udi_cb_alloc_call_t	ne2k_nd_ctrl_bind__tx_cb;
extern udi_nd_unbind_req_op_t	ne2k_nd_ctrl_unbind_req;
extern udi_nd_enable_req_op_t	ne2k_nd_ctrl_enable_req;
extern udi_cb_alloc_call_t	ne2k_nd_ctrl_enable_req__status_cb;
extern udi_nd_disable_req_op_t	ne2k_nd_ctrl_disable_req;
extern udi_nd_ctrl_req_op_t	ne2k_nd_ctrl_ctrl_req;
extern udi_nd_info_req_op_t	ne2k_nd_ctrl_info_req;

extern udi_channel_event_ind_op_t	ne2k_nd_tx_channel_event_ind;
extern udi_nd_tx_req_op_t	ne2k_nd_tx_tx_req;
extern udi_nd_exp_tx_req_op_t	ne2k_nd_tx_exp_tx_req;

extern udi_channel_event_ind_op_t	ne2k_nd_rx_channel_event_ind;
extern udi_nd_rx_rdy_op_t	ne2k_nd_rx_rx_rdy;

extern udi_channel_event_ind_op_t	ne2k_bus_irq_channel_event_ind;
extern udi_intr_event_ind_op_t	ne2k_bus_irq_intr_event_ind;

extern udi_cb_alloc_call_t	ne2k_bus_dev_bind__engine_cb;
extern udi_mem_alloc_call_t	ne2k_bus_dev_bind__mem_cfg;

extern void	ne2k_rx_kick(ne2k_rdata_t *rdata);
extern void	ne2k_rx_run(ne2k_rdata_t *rdata);
extern void	ne2k_tx_run(ne2k_rdata_t *rdata);
extern void	ne2k_tx_done(ne2k_rdata_t *rdata, udi_boolean_t ok);
extern void	ne2k_tx_return(ne2k_rdata_t *rdata, udi_nic_tx_cb_t *cb);
extern void	ne2k_ctl_run(ne2k_rdata_t *rdata);
extern void	ne2k_reset_wanted(ne2k_rdata_t *rdata, const char *why);
extern void	ne2k_stop_try(ne2k_rdata_t *rdata);

#endif

