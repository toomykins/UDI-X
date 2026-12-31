/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pcnet/lance.h -- the initialization block, descriptor rings and
 * frame buffers of AMD's LANCE family. The Am7990 LANCE and the PCnet chips
 * share this memory format. Registers, interrupts and udi_nic stay with the
 * driver that includes this (pcnet.c), so that another front end can use it.
 *
 * Two layouts exist. The LANCE's has 16-bit words and 24-bit addresses, and
 * is also software style 0 of a PCnet. Software style 2 has 32-bit addresses.
 * Both are little-endian. A big-endian host of a LANCE, such as a SPARCstation,
 * sees the first one's 16-bit words with their bytes exchanged. Frames are not
 * affected: the chip exchanges their bytes if BSWP is set in CSR3.
 */
#ifndef LANCE_H
#define LANCE_H

#define LANCE_RX_LOG	5
#define LANCE_TX_LOG	4
#define LANCE_NRX	(1 << LANCE_RX_LOG)
#define LANCE_NTX	(1 << LANCE_TX_LOG)
#define LANCE_PAGE	4096
/* the first page: init block and rings. The others: two buffers each. */
#define LANCE_PAGES	(1 + (LANCE_NRX + LANCE_NTX) / 2)

#define LANCE_HEADER	14		/* the shortest frame we send */
#define LANCE_MAX_FRAME	1518		/* with a VLAN tag, without FCS */

/* mode word of the init block */
#define LANCE_PROMISC	0x8000

/* transmit errors: the upper half of TMD2, or TMD3 of a LANCE */
#define LANCE_TX_BUFF	0x8000
#define LANCE_TX_UFLO	0x4000		/* the transmitter has stopped */
#define LANCE_TX_LCOL	0x1000
#define LANCE_TX_LCAR	0x0800
#define LANCE_TX_RTRY	0x0400

/* where the layouts differ: byte offsets in a descriptor, before swapping */
typedef struct {
	udi_ubit8_t	size;
	udi_ubit8_t	flags;		/* OWN, ERR ... STP, ENP */
	udi_ubit8_t	count;		/* received length */
	udi_ubit8_t	errors;		/* transmit errors */
	udi_ubit8_t	addr_bits;
	udi_ubit8_t	swap;		/* 1: big-endian 16-bit words */
} lance_layout_t;

extern const lance_layout_t lance_16bit, lance_16bit_be, lance_32bit;

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} lance_page_t;

typedef struct {
	const lance_layout_t *lay;
	lance_page_t	page[LANCE_PAGES];
	udi_ubit8_t	rx_next;	/* the next one that the chip fills */
	udi_ubit8_t	tx_put;
	udi_ubit8_t	tx_n;		/* in use: the last ones before tx_put */
} lance_ring_t;

/* what lance_rx() found in the next receive descriptor */
#define LANCE_RX_NONE	0		/* the chip still has it */
#define LANCE_RX_FRAME	1
#define LANCE_RX_BAD	2		/* a frame with an error or a bad length */
#define LANCE_RX_PART	3		/* of a frame larger than a buffer */

/* Forget all frames and write the init block, which is at page[0].bus. Only
 * while the chip is stopped. */
void lance_rebuild(lance_ring_t *r, const udi_ubit8_t *mac,
		   const udi_ubit8_t *filter, udi_ubit16_t mode);
/* Are all pages in the reach of the layout's addresses? The upper 8 bits of
 * 24-bit addresses are the same for all: those of the init block's address in a
 * PCnet, a register beside a LANCE. */
udi_boolean_t lance_reachable(const lance_ring_t *r);

int lance_rx(lance_ring_t *r, udi_ubit8_t **frame, udi_ubit16_t *len);
/* Return the descriptor that lance_rx() showed to the chip. */
void lance_rx_next(lance_ring_t *r);

#define lance_tx_full(r)	((r)->tx_n == LANCE_NTX)
/* Copy len bytes of buf to the ring, which must not be full, and hand them to
 * the chip. The number of the slot. */
udi_ubit8_t lance_tx(lance_ring_t *r, udi_buf_t *buf, udi_size_t len);
/* The same for a frame of the driver's own. */
udi_ubit8_t lance_tx_bytes(lance_ring_t *r, const udi_ubit8_t *frame, udi_size_t len);
/* Take the oldest frame from the ring. FALSE if there is none, or if the chip
 * has not finished it and force is not set. errors is 0 if it was sent. */
udi_boolean_t lance_tx_done(lance_ring_t *r, udi_boolean_t force,
			    udi_ubit8_t *slot, udi_ubit16_t *errors,
			    udi_ubit8_t *collisions);

/* Let a multicast address through the 64-bit hash filter. */
void lance_filter_add(udi_ubit8_t *filter, const udi_ubit8_t *addr);

#endif
