/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* drivers/udi_xlnx_can/lists.h -- how xlnx_can.c calls the lists in lists.c. */
#ifndef XLNX_CAN_LISTS_H
#define XLNX_CAN_LISTS_H

/* Labels in both lists. */
#define L_PROBE		1	/* result 0: a controller, now off the bus */
#define L_START		2	/* result 0: on the bus */
#define L_STOP		3
#define L_ENABLE	4
#define L_SEND		5
#define L_CANCEL	6	/* the frame in transmission, then as L_SERVICE */
#define L_SERVICE	7

/* Words of their memory. */
#define FRAME_WORDS	18
#define M_BRPR		0	/* in */
#define M_BTR		1
#define M_F_BRPR	2
#define M_F_BTR		3
#define M_MODE		4
#define M_IER		5	/* in: for L_START and L_ENABLE */
#define M_ROOM		6	/* in: 0 if no frame may be taken */
#define M_ISR		7	/* out: and cleared. All ones: no device */
#define M_SR		8
#define M_ECR		9
#define M_PENDING	10	/* out: 0 if the FD controller has nothing to send */
#define M_TAKEN		11	/* out: 1 if there is a frame in M_RXFRAME */
#define M_MORE		12	/* out: not 0 if there are more */
#define M_TXN		13	/* in: words in M_TXFRAME */
#define M_RXFRAME	14
#define M_TXFRAME	(M_RXFRAME + FRAME_WORDS)
#define M_DLC_WORDS	(M_TXFRAME + FRAME_WORDS)	/* in: 16 bytes, the
				 * words of data for each data length code */
#define M_WORDS		(M_DLC_WORDS + 4)

extern udi_pio_trans_t xcan_fifo_list[], xcan_fd_list[], xcan_intr_list[];
extern const udi_ubit16_t xcan_fifo_n, xcan_fd_n, xcan_intr_n;

#endif
