/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The udi_nic client of the igb group. Unlike the ordinary mapper (mk_nic.h)
 * it gives the test every request of the interface. Requests return at once;
 * poll the fields of `nsr' while UDI runs. One instance.
 */
#ifndef NSR_H
#define NSR_H

#define NSR_FRAMES	256		/* queue lengths, both directions */
#define NSR_RX_CBS	40
#define NSR_MAX		2048

typedef struct {
	unsigned len, match, status;
	unsigned char data[NSR_MAX];
} nsr_frame_t;

typedef struct {
	int bound;
	int enabling, enabled;
	unsigned enable_status;
	int link;			/* the last indication, or -1 */
	unsigned links;			/* how many there were */
	unsigned char bind_mac[6];
	int ctrl_busy;
	unsigned ctrl_status;
	unsigned char ctrl_data[6];	/* the answer to a GET */
	int info_busy;
	struct {
		int active, link, full;
		unsigned mbps, tx, rx, rx_errors, tx_discards, rx_overrun;
	} info;
	unsigned tx_idle;		/* transmit cbs we hold */
	unsigned rx_held;		/* receive cbs we do not give back */
	unsigned chains;		/* requests with more than one frame */
	unsigned tx_in, tx_out;		/* frames queued, handed over */
	unsigned rx_in, rx_out;		/* frames received, taken */
	unsigned rx_lost;		/* no room in the queue */
	int hold;			/* keep the receive cbs */
	int unbound;
} nsr_t;
extern nsr_t nsr;

void	nsr_enable(void);
void	nsr_disable(void);
void	nsr_ctrl(unsigned command, const void *data, unsigned len);
void	nsr_info(void);
void	nsr_release(void);		/* end `hold' */
unsigned char *nsr_tx_room(void);	/* a buffer for a frame, or 0 */
void	nsr_tx(unsigned len);		/* queue it */
void	nsr_tx_go(void);		/* send what is queued */
nsr_frame_t *nsr_rx(void);		/* the next frame, or 0 */

#endif
