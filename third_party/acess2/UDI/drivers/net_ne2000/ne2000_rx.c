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
	// [UDI port fix 18]
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_channel_t	channel = UDI_GCB(cb)->channel;
	udi_ubit8_t	event = cb->event;

	udi_channel_event_complete(cb, UDI_OK);
	if( event == UDI_CHANNEL_CLOSED ) {
		rdata->rx_channel = UDI_NULL_CHANNEL;
		udi_channel_close(channel);
	}
}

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
	ne2k_rx_run(rdata);
}
// [UDI port fix 10] Called for every PRX interrupt: the original read one
// frame per interrupt, so a second frame already in the ring waited for the
// next one, and a frame that came with no Rx CB free was never read (the ring
// filled and the chip stopped).
void ne2k_rx_kick(ne2k_rdata_t *rdata)
{
	rdata->rx_more = TRUE;
	ne2k_rx_run(rdata);
}
// Read until the ring is empty. With no CB the frames stay there until rx_rdy
// brings one (the chip drops what does not fit).
// [UDI port fix 16] A loop: the callbacks may come before the service calls
// return, and then leave the next frame to it. Otherwise a full ring would
// need a deep stack.
void ne2k_rx_run(ne2k_rdata_t *rdata)
{
	if( rdata->rx_loop )
		return ;
	rdata->rx_loop = TRUE;
	while( rdata->running && rdata->rx_more && !rdata->rx_busy && rdata->rx_next_cb )
	{
		udi_nic_rx_cb_t	*rx_cb = rdata->rx_next_cb;
		rdata->rx_next_cb = rx_cb->chain;
		rx_cb->chain = NULL;
		rdata->rx_busy = TRUE;
		rdata->rx_more = FALSE;
		// [UDI port fix 8] the PIO list copies whole 256-byte pages (252 bytes
		// of the first): a 1514-byte frame fills 1532 bytes, so 1520 overran
		udi_buf_write(ne2k_rx__buf_allocated, UDI_GCB(rx_cb), NULL, 1536, rx_cb->rx_buf, 0, rx_cb->rx_buf ? rx_cb->rx_buf->buf_size : 0, UDI_NULL_BUF_PATH);
	}
	rdata->rx_loop = FALSE;
}

void ne2k_rx__buf_allocated(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_nic_rx_cb_t	*rx_cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	
	// [UDI port fix 7] the callback's buffer replaces the one passed in
	rx_cb->rx_buf = new_buf;
	udi_pio_trans(ne2k_rx__complete, gcb,
		rdata->pio_handles[NE2K_PIO_RX], 0, rx_cb->rx_buf, rdata->pio_mem_rx);
}

void ne2k_rx__complete(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t result)
{
	ne2k_rdata_t	*rdata = gcb->context;
	udi_nic_rx_cb_t	*rx_cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	udi_ubit8_t	dest[6];

	rx_cb->rx_buf = new_buf;	// [UDI port fix 7]
	rdata->rx_busy = FALSE;
	if( status == UDI_OK && result > 2 )
	{
		// [UDI port fix 8] the chip's count includes its 4-byte receive header
		rx_cb->rx_buf->buf_size = result - 4;
		rx_cb->rx_status = 0;
		// [UDI port fix 16] the rest of the CB is for the driver to set, too
		rx_cb->rx_valid = 0;
		udi_buf_read(rx_cb->rx_buf, 0, 6, dest);
		rx_cb->addr_match = udi_memcmp(dest, rdata->curaddr, 6) == 0 ?
			UDI_NIC_RX_EXACT : UDI_NIC_RX_UNKNOWN;
		rdata->rx_skipped = 0;
		rdata->rx_more = TRUE;	// [UDI port fix 10] until the ring is empty
		if( rdata->up ) {
			rdata->stats.rx_packets ++;
			udi_nsr_rx_ind( rx_cb );	// rx_cb (and gcb) now belong to the NSR
			rx_cb = NULL;
		}
	}
	// [UDI port fix 10] 0: ring empty, 1: bad frame skipped; either way the
	// CB goes back to the head of the free list
	if( rx_cb )
	{
		rx_cb->chain = rdata->rx_next_cb;
		if( !rdata->rx_next_cb )
			rdata->rx_last_cb = rx_cb;
		rdata->rx_next_cb = rx_cb;
	}
	if( status == UDI_OK && result == 1 )
	{
		rdata->stats.rx_errors ++;
		rdata->rx_more = TRUE;
	}
	// [UDI port fix 16] The ring has 64 pages, so it cannot hold more frames
	if( status != UDI_OK || result == 2 || (result == 1 && ++rdata->rx_skipped > 64) )
	{
		rdata->rx_skipped = 0;
		if( rdata->running ) {
			rdata->stats.rx_errors ++;
			ne2k_reset_wanted(rdata, "bad receive header");
		}
	}
	ne2k_stop_try(rdata);
	ne2k_rx_run(rdata);
}
