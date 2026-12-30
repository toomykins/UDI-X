/*
 * UDI Ne2000 NIC Driver
 * By John Hodge (thePowersGang)
 * Altered (2026) for the UDI port: see third_party/acess2/PROVENANCE.md
 *
 * ne2000_rx.c
 * - Receive Code
 */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "ne2000_common.h"

// === PROTOTYPES ===
udi_buf_write_call_t	ne2k_rx__buf_allocated;
udi_pio_trans_call_t	ne2k_rx__complete;

// === CODE ===
void ne2k_nd_rx_channel_event_ind(udi_channel_event_cb_t *cb)
{
}
static void ne2k_rx_kick(ne2k_rdata_t *rdata);	// [UDI port fix 10]

void ne2k_nd_rx_rx_rdy(udi_nic_rx_cb_t *cb)
{
	udi_cb_t	*gcb = UDI_GCB(cb);
	ne2k_rdata_t	*rdata = gcb->context;
	
	// Add cb(s) to avaliable list
	if( rdata->rx_next_cb ) {
		rdata->rx_last_cb->chain = cb;
	}
	else {
		rdata->rx_next_cb = cb;
	}
	rdata->rx_last_cb = cb;
	// Follow new chain
	while( rdata->rx_last_cb->chain ) {
		rdata->rx_last_cb = rdata->rx_last_cb->chain;
	}
	// [UDI port fix 10] frames left in the ring for want of a CB
	if( rdata->rx_wait ) {
		rdata->rx_wait = FALSE;
		ne2k_rx_kick(rdata);
	}
	
}
// [UDI port fix 10] Called for every PRX interrupt, and again until the ring
// is empty: the original read one frame per interrupt, so a second frame
// already in the ring waited for the next one, and a frame that came with
// no Rx CB free was never read (the ring filled and the chip stopped).
void ne2k_intr__rx_ok(udi_cb_t *gcb)
{
	ne2k_rx_kick(gcb->context);
}
static void ne2k_rx_kick(ne2k_rdata_t *rdata)
{
	if( rdata->rx_busy )
	{
		rdata->rx_more = TRUE;
	}
	else if( rdata->rx_next_cb )
	{
		udi_nic_rx_cb_t	*rx_cb = rdata->rx_next_cb;
		rdata->rx_next_cb = rx_cb->chain;
		rx_cb->chain = NULL;
		rdata->rx_busy = TRUE;
		rdata->rx_more = FALSE;
		udi_debug_printf("ne2k_intr__rx_ok: Initialising buffer\n");
		// [UDI port fix 8] the PIO list copies whole 256-byte pages (252 bytes
		// of the first): a 1514-byte frame fills 1532 bytes, so 1520 overran
		udi_buf_write(ne2k_rx__buf_allocated, UDI_GCB(rx_cb), NULL, 1536, rx_cb->rx_buf, 0, rx_cb->rx_buf ? rx_cb->rx_buf->buf_size : 0, UDI_NULL_BUF_PATH);
	}
	else
	{
		// No CB: leave the frames in the ring until rx_rdy brings one
		// (the chip drops what does not fit)
		udi_debug_printf("ne2k_intr__rx_ok: no free rx cbs, frames wait\n");
		rdata->rx_wait = TRUE;
	}
}

void ne2k_rx__buf_allocated(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_nic_rx_cb_t	*rx_cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	
	udi_debug_printf("ne2k_rx__buf_allocated: Buffer ready, cb=%p\n", rx_cb);
	// [UDI port fix 7] the callback's buffer replaces the one passed in
	rx_cb->rx_buf = new_buf;
	udi_pio_trans(ne2k_rx__complete, gcb,
		rdata->pio_handles[NE2K_PIO_RX], 0, rx_cb->rx_buf, rdata->pio_mem_rx);
}

void ne2k_rx__complete(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t result)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_nic_rx_cb_t	*rx_cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	rx_cb->rx_buf = new_buf;	// [UDI port fix 7]
	rdata->rx_busy = FALSE;
	// [UDI port fix 10] 0: ring empty, 1: bad frame skipped; either way the
	// CB goes back to the head of the free list
	if( status != UDI_OK || result <= 1 )
	{
		rx_cb->chain = rdata->rx_next_cb;
		if( !rdata->rx_next_cb )
			rdata->rx_last_cb = rx_cb;
		rdata->rx_next_cb = rx_cb;
		if( status == UDI_OK && (result == 1 || rdata->rx_more) )
			ne2k_rx_kick(rdata);
		return;
	}
	// [UDI port fix 8] the chip's count includes its 4-byte receive header
	rx_cb->rx_buf->buf_size = result - 4;
	rx_cb->rx_status = 0;
	udi_nsr_rx_ind( rx_cb );	// rx_cb (and gcb) now belong to the NSR
	ne2k_rx_kick(rdata);	// [UDI port fix 10] until the ring is empty
}


