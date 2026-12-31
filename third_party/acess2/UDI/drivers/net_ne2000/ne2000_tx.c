/*
 * UDI Ne2000 NIC Driver
 * By John Hodge (thePowersGang)
 * Altered (2026) for the UDI port: see third_party/acess2/PROVENANCE.md
 *
 * ne2000_tx.c
 * - Transmit Code
 */
#define UDI_VERSION	0x101
#define UDI_NIC_VERSION	0x101
#include <udi.h>
#include <udi_nic.h>
#include "ne2000_common.h"

// === PROTOTYPES ===
udi_buf_write_call_t	ne2k_tx__padded;
static void ne2k_tx_send(ne2k_rdata_t *rdata);
static void ne2k_tx_finish(ne2k_rdata_t *rdata);
void ne2k_nd_tx_tx_req__trans_done(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t res);

#define NE2K_TX_MIN	60	// without the checksum
#define NE2K_TX_MAX	1514

// === CODE ===
void ne2k_nd_tx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	// [UDI port fix 18]
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_channel_t	channel = UDI_GCB(cb)->channel;
	udi_ubit8_t	event = cb->event;

	udi_channel_event_complete(cb, UDI_OK);
	if( event == UDI_CHANNEL_CLOSED ) {
		rdata->tx_channel = UDI_NULL_CHANNEL;
		udi_channel_close(channel);
	}
}

// [UDI port fix 15] The original wrote each frame into the chip at once, also
// over one that it was still sending, and ignored all but the first CB of a
// chain. Now frames wait in a list until the chip reports the end of the one
// before.
void ne2k_nd_tx_tx_req(udi_nic_tx_cb_t *cb)
{
	ne2k_rdata_t	*rdata = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t	**last = &rdata->tx_next_cb, *next;

	while( *last )
		last = &(*last)->chain;
	for( ; cb; cb = next )
	{
		next = cb->chain;
		cb->chain = NULL;
		if( !rdata->up || !cb->tx_buf ) {
			ne2k_tx_return(rdata, cb);	// not a frame, just the CB
			continue;
		}
		*last = cb;
		last = &cb->chain;
	}
	ne2k_tx_run(rdata);
}
// Give a CB back, or keep it for the next enable
void ne2k_tx_return(ne2k_rdata_t *rdata, udi_nic_tx_cb_t *cb)
{
	if( cb->tx_buf )
		udi_buf_free(cb->tx_buf);
	cb->tx_buf = NULL;
	if( rdata->up ) {
		udi_nsr_tx_rdy(cb);
	}
	else {
		cb->chain = rdata->tx_cbs;
		rdata->tx_cbs = cb;
	}
}
void ne2k_tx_run(ne2k_rdata_t *rdata)
{
	static const udi_ubit8_t	zeros[NE2K_TX_MIN];

	if( rdata->tx_loop )
		return ;	// called from a callback or from the NSR
	rdata->tx_loop = TRUE;
	while( rdata->running && !rdata->tx_cur && rdata->tx_next_cb )
	{
		udi_nic_tx_cb_t	*cb = rdata->tx_next_cb;
		udi_size_t	size = cb->tx_buf->buf_size;

		rdata->tx_next_cb = cb->chain;
		cb->chain = NULL;
		if( size < 14 || size > NE2K_TX_MAX ) {
			rdata->stats.tx_discards ++;
			ne2k_tx_return(rdata, cb);
			continue;
		}
		rdata->tx_cur = cb;
		rdata->tx_pio = TRUE;
		rdata->tx_sent = FALSE;
		rdata->tx_age = 0;
		if( size < NE2K_TX_MIN )	// the chip does not pad
			udi_buf_write(ne2k_tx__padded, UDI_GCB(cb), zeros,
				NE2K_TX_MIN - size, cb->tx_buf, size, 0, UDI_NULL_BUF_PATH);
		else
			ne2k_tx_send(rdata);
	}
	rdata->tx_loop = FALSE;
}
void ne2k_tx__padded(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	UDI_MCB(gcb, udi_nic_tx_cb_t)->tx_buf = new_buf;
	ne2k_tx_send(gcb->context);
}
static void ne2k_tx_send(ne2k_rdata_t *rdata)
{
	udi_nic_tx_cb_t	*cb = rdata->tx_cur;

	// [UDI port fix 1] the length goes in movable memory, not buf_size
	*rdata->pio_mem_tx = cb->tx_buf->buf_size;
	udi_pio_trans(ne2k_nd_tx_tx_req__trans_done, UDI_GCB(cb), rdata->pio_handles[NE2K_PIO_TX],
		0, cb->tx_buf, rdata->pio_mem_tx);
}
void ne2k_nd_tx_tx_req__trans_done(udi_cb_t *gcb, udi_buf_t *new_buf, udi_status_t status, udi_ubit16_t res)
{
	ne2k_rdata_t	*rdata = gcb->context;

	// [UDI port fix 7] the callback's buffer replaces the one passed in
	UDI_MCB(gcb, udi_nic_tx_cb_t)->tx_buf = new_buf;
	rdata->tx_pio = FALSE;
	if( (status != UDI_OK || res != 0) && rdata->running ) {
		rdata->stats.tx_errors ++;
		ne2k_reset_wanted(rdata, "remote DMA does not end");
	}
	ne2k_stop_try(rdata);
	ne2k_tx_finish(rdata);
}
// The chip has sent the frame, or given up
void ne2k_tx_done(ne2k_rdata_t *rdata, udi_boolean_t ok)
{
	if( !rdata->tx_cur || rdata->tx_sent )
		return ;
	if( ok )
		rdata->stats.tx_packets ++;
	else
		rdata->stats.tx_errors ++;
	rdata->tx_sent = TRUE;
	ne2k_tx_finish(rdata);
}
static void ne2k_tx_finish(ne2k_rdata_t *rdata)
{
	udi_nic_tx_cb_t	*cb = rdata->tx_cur;

	// the interrupt can come before the callback of its own PIO list
	if( cb && rdata->tx_sent && !rdata->tx_pio ) {
		rdata->tx_cur = NULL;
		ne2k_tx_return(rdata, cb);
	}
	ne2k_tx_run(rdata);
}

void ne2k_nd_tx_exp_tx_req(udi_nic_tx_cb_t *cb)
{
	// TODO: "expediant" TX reqest
	ne2k_nd_tx_tx_req(cb);
}
