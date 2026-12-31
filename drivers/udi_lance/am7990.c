/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_lance/am7990.c -- UDI network driver (udi_nic) for the LANCE of
 * Sun's sun4m machines: the Am7990 or a compatible core, behind the Ethernet
 * half of a DMA2 controller ("ledma"). Written from NCR's and AMD's documents,
 * see PROVENANCE.md. The rings are in ../udi_pcnet/lance.c, and the structure
 * follows that driver. One region, strict C90.
 *
 * run() decides what the hardware does next. Everything that happens sets
 * flags and calls it. One PIO list runs at a time:
 *   - rd->run says that the chip should be on, rd->up that it is. A change of
 *     address, filter or mode, and every error that stops the transmitter or
 *     the receiver, is a stop, a reset of both chips and a new start with a new
 *     init block.
 *   - Frames that a stop leaves unsent go back to the head of the queue.
 *     Received ones are delivered before the rings are used again.
 *   - An unbind waits until nothing holds one of the client's control blocks.
 *
 * Either chip can interrupt. The preprocessing therefore looks at the DMA2 only,
 * and turns its interrupt off. The region then reads and clears the causes in
 * the LANCE, and turns it on again.
 *
 * The LANCE does not know its station address and has no link state. The
 * address is an attribute of the device. The link counts as up until frames
 * fail for want of a carrier. Then a frame to ourselves, once a second, finds
 * out when it is back.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_nic.h>
#include "am7990_hw.h"
#include "../udi_pcnet/lance.h"

#define META_BUS	1
#define META_NIC	2

#define OPS_BUS		1
#define OPS_CTRL	2
#define OPS_TX		3
#define OPS_RX		4
#define OPS_INTR	5

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_STATUS	5
#define CB_TX		6
#define CB_GCB		7

#define REGSET_LANCE	0
#define REGSET_DMA2	1

#define EVENT_CBS	2
#define TX_CBS		24		/* more than the ring takes */
#define RX_CBS		16		/* what we ask the client for */
#define STALL_TICKS	3
#define NO_CARRIER	2		/* failed frames in a row: link down */

/* The memory of the PIO lists. */
typedef struct {
	udi_ubit32_t	csr;		/* out: the DMA2's CSR */
	udi_ubit32_t	csr_run;	/* in: what a reset leaves in it */
	udi_ubit32_t	base;		/* in: the upper address bits */
	udi_ubit16_t	iadr_lo;	/* in: the init block's address */
	udi_ubit16_t	iadr_hi;
	udi_ubit16_t	csr0;		/* out */
	udi_ubit16_t	rap;		/* out */
} pio_mem_t;

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define COPY(to, from)	IMM(to, 0), { UDI_PIO_OR + (to), B4, (from) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(size, r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (size), (reg) }
#define OUT(size, r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (size), (reg) }
#define END(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define FROM_MEM(size, r, field) IMM(R6, offsetof(pio_mem_t, field)), \
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, (size), (r) }
#define TO_MEM(size, field, r) IMM(R6, offsetof(pio_mem_t, field)), \
	{ UDI_PIO_STORE + UDI_PIO_MEM + R6, (size), (r) }
/* once more, up to R2 times and 10 us apart */
#define AGAIN(n) \
	DELAY(10), { UDI_PIO_ADD_IMM + R2, B2, 0xFFFF }, \
	{ UDI_PIO_CSKIP + R2, B2, UDI_PIO_Z }, BR(n)

#define SELECT(n)	IMM(R0, (n)), OUT(B2, R0, LE_RAP)
#define WRITE(v)	IMM(R0, (v)), OUT(B2, R0, LE_RDP)

#define L_PROBE		1
#define L_START		2
#define L_STOP		3
#define L_KICK		4
#define L_LOOK		5

/* The LANCE. Every list leaves CSR0 selected, as a reset does. */
static udi_pio_trans_t lance_list[] = {
	LABEL(L_PROBE),
	SELECT(3), IN(B2, R0, LE_RAP), TO_MEM(B2, rap, R0),
	SELECT(0), IN(B2, R0, LE_RDP), TO_MEM(B2, csr0, R0),
	END(0),

	/* After a reset: CSR1 to CSR3 can only be written while it is stopped. */
	LABEL(L_START),
	SELECT(1), FROM_MEM(B2, R0, iadr_lo), OUT(B2, R0, LE_RDP),
	SELECT(2), FROM_MEM(B2, R0, iadr_hi), OUT(B2, R0, LE_RDP),
	SELECT(3), WRITE(CSR3_BSWP | CSR3_ACON | CSR3_BCON),
	SELECT(0), WRITE(CSR0_INIT),
	IMM(R2, 100),
	LABEL(10),
	IN(B2, R0, LE_RDP), ANDI(R0, CSR0_IDON), SKIPZ(R0), BR(11),
	AGAIN(10),
	END(1),
	LABEL(11),
	WRITE(CSR0_IDON | CSR0_IENA | CSR0_STRT),
	END(0),

	LABEL(L_STOP),
	IN(B2, R0, LE_RDP), TO_MEM(B2, csr0, R0),
	WRITE(CSR0_STOP),
	END(0),

	LABEL(L_KICK),
	WRITE(CSR0_IENA | CSR0_TDMD),
	END(0),

	/* What happened? The read also makes the DMA2 write to memory what it
	 * still has of the frames that this is about. */
	LABEL(L_LOOK),
	IN(B2, R0, LE_RDP), TO_MEM(B2, csr0, R0),
	ANDI(R0, CSR0_EVENTS), { UDI_PIO_OR_IMM + R0, B2, CSR0_IENA },
	OUT(B2, R0, LE_RDP),
	END(0)
};

#define D_PROBE		1
#define D_RESET		2
#define D_UNMASK	3

static udi_pio_trans_t dma_list[] = {
	LABEL(D_PROBE),
	IN(B4, R0, DMA_CSR), TO_MEM(B4, csr, R0),
	END(0),

	/* Reset the DMA2 and with it the LANCE. The reset must neither begin nor
	 * end while the DMA2 writes to memory. It does not after an error, when
	 * the bits that tell mean nothing. */
	LABEL(D_RESET),
	IMM(R2, 100),
	LABEL(10),
	IN(B4, R0, DMA_CSR),
	COPY(R1, R0), ANDI(R1, DMA_ERR_PEND), SKIPZ(R1), BR(11),
	ANDI(R0, DMA_DRAINING), SKIPNZ(R0), BR(11),
	AGAIN(10),
	LABEL(11),
	IMM(R0, DMA_RESET), OUT(B4, R0, DMA_CSR),
	DELAY(20),
	IMM(R2, 100),
	LABEL(12),
	IN(B4, R0, DMA_CSR), ANDI(R0, DMA_DRAINING), SKIPNZ(R0), BR(13),
	AGAIN(12),
	LABEL(13),
	IMM(R0, 0), OUT(B4, R0, DMA_CSR),
	FROM_MEM(B4, R0, base), OUT(B4, R0, DMA_BASE),
	FROM_MEM(B4, R0, csr_run), OUT(B4, R0, DMA_CSR),
	DELAY(20),			/* for the port to settle */
	END(0),

	LABEL(D_UNMASK),
	FROM_MEM(B4, R0, csr_run), OUT(B4, R0, DMA_CSR),
	END(0)
};

/* Interrupt preprocessing on the DMA2: is it ours, and then no more of it
 * until D_UNMASK. That one or a reset also follows if this event gets lost. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(B4, R0, DMA_CSR),
	COPY(R1, R0), ANDI(R1, DMA_INT_EN), SKIPNZ(R1), BR(9),
	COPY(R1, R0), ANDI(R1, DMA_INT_PEND | DMA_ERR_PEND), SKIPNZ(R1), BR(9),
	COPY(R1, R0), { UDI_PIO_ADD_IMM + R1, B4, 0x10000 - DMA_INT_EN },
	OUT(B4, R1, DMA_CSR),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

/* the trans list that is running */
enum {
	IO_NONE,
	IO_PROBE, IO_START, IO_STOP, IO_KICK, IO_LOOK, IO_QUIET,	/* LANCE */
	IO_PROBE_DMA, IO_RESET, IO_UNMASK				/* DMA2 */
};

/* rd->want */
#define WANT_RESTART	1
#define WANT_KICK	2
#define WANT_LOOK	4
#define WANT_UNMASK	8

typedef struct {
	udi_init_context_t init_context;

	/* bus side */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *status_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs, dma;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit8_t	n;		/* the attribute being read */
	pio_mem_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	ready;		/* the bind has completed */
	udi_boolean_t	quiet;		/* unbind: the chip is off for good */
	udi_boolean_t	leaving;	/* unbind: nothing else may start */
	udi_mgmt_cb_t	*unbind;

	/* the chip */
	int		io;
	udi_ubit8_t	want;
	udi_boolean_t	run, up;
	udi_boolean_t	fresh;		/* started since the last tick */
	udi_boolean_t	hold;		/* do not start before the next one */
	udi_boolean_t	built;		/* the rings are valid */
	udi_ubit8_t	n_pages;
	lance_ring_t	ring;
	udi_ubit32_t	port;		/* the DMA2's choice of cable */
	udi_ubit8_t	mac[6], factory_mac[6];
	udi_ubit8_t	filter[8];
	udi_boolean_t	promisc, allmulti;
	udi_boolean_t	link_up, link_reported, status_busy;
	udi_ubit8_t	no_carrier;	/* frames in a row without one */
	udi_ubit8_t	stall;
	udi_ubit32_t	tx_done, tx_seen;

	/* the client */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_boolean_t	nsr_bound, enabled;
	udi_nic_cb_t	*enable_cb, *nsr_unbind;
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*tx_free;	/* ours while disabled */
	udi_nic_tx_cb_t	*tx_head, *tx_tail;	/* not in the ring yet */
	udi_nic_tx_cb_t	*slot_cb[LANCE_NTX];
	udi_nic_rx_cb_t	*rx_head, *rx_tail;	/* empty */
	udi_boolean_t	rx_busy;	/* a frame is being copied */
	udi_boolean_t	rx_loop;	/* rx_run() is active */

	udi_ubit32_t	tx_packets, tx_errors, tx_discards, tx_underruns, collisions;
	udi_ubit32_t	rx_packets, rx_errors, rx_discards, rx_overruns;
	udi_ubit32_t	n_intr, restarts;

	udi_ubit8_t	attr[8];
} rdata_t;

static void run(rdata_t *rd);
static void probed(rdata_t *rd, int what, udi_status_t st);

/* ---- chip access ------------------------------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, what >= IO_PROBE_DMA ? rd->dma : rd->regs,
		      label, NULL, rd->mem);
}

/* Stop both chips, or prepare them for L_START. */
static void
reset(rdata_t *rd, udi_boolean_t start)
{
	rd->mem->csr_run = start ? rd->port | DMA_INT_EN : rd->port;
	rd->mem->base = rd->ring.page[0].bus & 0xFF000000UL;
	io(rd, IO_RESET, D_RESET);
}

/* Something went wrong. Start again, but only once in a second. */
static void
restart(rdata_t *rd, const char *why)
{
	if (!rd->up || (rd->want & WANT_RESTART))
		return;
	udi_debug_printf("udi_lance: %s, restarting\n", why);
	rd->restarts++;
	rd->hold = rd->fresh;
	rd->want |= WANT_RESTART;
}

/* ---- link state to the client ------------------------------------------------ */

static void link_report(rdata_t *rd);

static void
got_status(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *cb = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled) {
		udi_cb_free(new_cb);
		run(rd);			/* an unbind may wait */
		return;
	}
	rd->link_reported = rd->link_up;
	cb->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(cb);
	link_report(rd);
}

static void
link_report(rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy || rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(got_status, rd->status_gcb, CB_STATUS, rd->ctrl_channel);
}

/* A frame has left, or found no carrier. One failure can be an accident, so
 * tick() then sends another one. */
static void
carrier(rdata_t *rd, udi_boolean_t there)
{
	udi_boolean_t up;

	if (!rd->enabled)
		return;
	if (there)
		rd->no_carrier = 0;
	else if (rd->no_carrier < NO_CARRIER)
		rd->no_carrier++;
	up = rd->no_carrier == 0 || (rd->link_up && rd->no_carrier < NO_CARRIER);
	if (up != rd->link_up)
		udi_debug_printf("udi_lance: %s\n", up ? "carrier" : "no carrier");
	rd->link_up = up;
	link_report(rd);
}

/* ---- transmit ---------------------------------------------------------------- */

/* Control blocks without work belong to an enabled client, else to us. */
static void
tx_give_back(rdata_t *rd, udi_nic_tx_cb_t *head)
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

/* Take finished frames from the ring. Those without a control block are ours. */
static void
tx_reclaim(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *cb;
	udi_ubit8_t slot, collisions;
	udi_ubit16_t errors;

	while (rd->built && lance_tx_done(&rd->ring, FALSE, &slot, &errors, &collisions)) {
		rd->tx_done++;
		if (errors == 0 || (errors & LANCE_TX_LCAR))
			carrier(rd, errors == 0);
		if (errors & (LANCE_TX_UFLO | LANCE_TX_BUFF)) {
			rd->tx_underruns++;
			rd->want |= WANT_LOOK;		/* the transmitter is off */
		}
		cb = rd->slot_cb[slot];
		if (cb == NULL)
			continue;
		rd->collisions += collisions;
		if (errors == 0)
			rd->tx_packets++;
		else
			rd->tx_errors++;
		rd->slot_cb[slot] = NULL;
		cb->chain = NULL;
		*end = cb;
		end = &cb->chain;
	}
	tx_give_back(rd, head);
}

static void
tx_start(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb;

	while (rd->up && !(rd->want & WANT_RESTART) && (cb = rd->tx_head) != NULL &&
	       !lance_tx_full(&rd->ring)) {
		rd->tx_head = cb->chain;
		if (rd->tx_head == NULL)
			rd->tx_tail = NULL;
		cb->chain = NULL;
		rd->slot_cb[lance_tx(&rd->ring, cb->tx_buf, cb->tx_buf->buf_size)] = cb;
		rd->want |= WANT_KICK;
	}
}

/* Is there a carrier again? A frame from us to us, which no other station
 * takes, with the type and contents of Ethernet's configuration test. */
static void
tx_probe(rdata_t *rd)
{
	static const udi_ubit8_t test[6] = { 0x90, 0x00, 0, 0, 1, 0 };
	udi_ubit8_t frame[18];

	udi_memcpy(frame, rd->mac, 6);
	udi_memcpy(frame + 6, rd->mac, 6);
	udi_memcpy(frame + 12, test, 6);
	rd->slot_cb[lance_tx_bytes(&rd->ring, frame, 18)] = NULL;
	rd->want |= WANT_KICK;
}

/* The chip has stopped: what it has not sent goes back to the queue. */
static void
tx_unsent(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *last = NULL, *cb;
	udi_ubit8_t slot, collisions;
	udi_ubit16_t errors;

	tx_reclaim(rd);
	while (rd->built && lance_tx_done(&rd->ring, TRUE, &slot, &errors, &collisions)) {
		cb = rd->slot_cb[slot];
		if (cb == NULL)
			continue;
		rd->slot_cb[slot] = NULL;
		*end = last = cb;
		end = &last->chain;
	}
	if (last == NULL)
		return;
	last->chain = rd->tx_head;
	if (rd->tx_head == NULL)
		rd->tx_tail = last;
	rd->tx_head = head;
}

static void
tx_flush(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = rd->tx_head, *t;

	rd->tx_head = rd->tx_tail = NULL;
	for (t = head; t != NULL; t = t->chain)
		rd->tx_discards++;
	tx_give_back(rd, head);
}

static void
tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;
	udi_size_t len;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (!rd->enabled || len < LANCE_HEADER || len > LANCE_MAX_FRAME) {
			/* without a frame the client just returns it */
			if (len != 0)
				rd->tx_discards++;
			tx_give_back(rd, cb);
			continue;
		}
		if (rd->tx_tail != NULL)
			rd->tx_tail->chain = cb;
		else
			rd->tx_head = cb;
		rd->tx_tail = cb;
	}
	tx_reclaim(rd);
	tx_start(rd);
	run(rd);
}

/* ---- receive ----------------------------------------------------------------- */

static void copied(udi_cb_t *gcb, udi_buf_t *buf);

/* Deliver what the ring holds, one frame at a time. */
static void
rx_run(rdata_t *rd)
{
	udi_nic_rx_cb_t *cb;
	udi_ubit8_t *frame;
	udi_ubit16_t len;
	int got;

	if (rd->rx_loop)
		return;			/* copied() came back at once */
	rd->rx_loop = TRUE;
	while (rd->built && rd->enabled && !rd->rx_busy &&
	       (got = lance_rx(&rd->ring, &frame, &len)) != LANCE_RX_NONE) {
		if (got != LANCE_RX_FRAME) {
			if (got == LANCE_RX_BAD)
				rd->rx_errors++;
			lance_rx_next(&rd->ring);
			continue;
		}
		cb = rd->rx_head;
		if (cb == NULL)
			break;		/* rx_rdy() goes on */
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		cb->rx_status = 0;
		cb->rx_valid = 0;
		cb->addr_match = !(frame[0] & 1) ?
			(udi_memcmp(frame, rd->mac, 6) == 0 ? UDI_NIC_RX_EXACT :
			 UDI_NIC_RX_UNKNOWN) :
			(frame[0] & frame[1] & frame[2] & frame[3] & frame[4] &
			 frame[5]) == 0xFF ? UDI_NIC_RX_BROADCAST : UDI_NIC_RX_HASH;
		rd->rx_busy = TRUE;
		udi_buf_write(copied, UDI_GCB(cb), frame, len, cb->rx_buf, 0,
			      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0,
			      rd->path);
	}
	rd->rx_loop = FALSE;
}

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = buf;
	rd->rx_busy = FALSE;
	lance_rx_next(&rd->ring);
	if (rd->enabled) {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	} else {			/* keep it for later, or to free it */
		rd->rx_discards++;
		cb->chain = rd->rx_head;
		if (rd->rx_head == NULL)
			rd->rx_tail = cb;
		rd->rx_head = cb;
	}
	rx_run(rd);
	run(rd);
}

static void
rx_rdy(udi_nic_rx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->rx_tail != NULL)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->rx_tail = cb;
	rx_run(rd);
	run(rd);
}

/* Whatever the client did not take in time is lost with the old rings. */
static void
rx_drop(rdata_t *rd)
{
	udi_ubit8_t *frame;
	udi_ubit16_t len;
	int got;

	while (rd->built && (got = lance_rx(&rd->ring, &frame, &len)) != LANCE_RX_NONE) {
		if (got == LANCE_RX_FRAME)
			rd->rx_discards++;
		lance_rx_next(&rd->ring);
	}
	rd->built = FALSE;
}

/* ---- the engine -------------------------------------------------------------- */

static void teardown(rdata_t *rd);

static void
start_chip(rdata_t *rd)
{
	static const udi_ubit8_t all[8] = {
		0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
	};

	rx_drop(rd);
	lance_rebuild(&rd->ring, rd->mac, rd->allmulti ? all : rd->filter,
		      rd->promisc ? LANCE_PROMISC : 0);
	rd->built = TRUE;
	rd->want = 0;
	rd->mem->iadr_lo = (udi_ubit16_t)(rd->ring.page[0].bus & 0xFFFF);
	rd->mem->iadr_hi = (udi_ubit16_t)((rd->ring.page[0].bus >> 16) & 0xFF);
	reset(rd, TRUE);			/* then L_START */
}

/* The client has gone and the chip is off: free what we hold and say so. */
static void
nsr_gone(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->nsr_unbind;
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;

	tx_flush(rd);
	while ((t = rd->tx_free) != NULL) {
		rd->tx_free = t->chain;
		if (t->tx_buf != NULL)
			udi_buf_free(t->tx_buf);
		udi_cb_free(UDI_GCB(t));
	}
	while ((r = rd->rx_head) != NULL) {
		rd->rx_head = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = NULL;
	udi_channel_close(rd->tx_channel);
	udi_channel_close(rd->rx_channel);
	rd->nsr_unbind = NULL;
	rd->nsr_bound = FALSE;
	udi_nsr_unbind_ack(cb, UDI_OK);
}

static void
run(rdata_t *rd)
{
	if (rd->io != IO_NONE || rd->leaving)
		return;
	if (rd->up) {
		if (!rd->run || (rd->want & WANT_RESTART)) {
			rd->want = 0;
			rd->up = FALSE;
			io(rd, IO_STOP, L_STOP);
		} else if (rd->want & WANT_LOOK) {
			rd->want &= (udi_ubit8_t)~WANT_LOOK;
			io(rd, IO_LOOK, L_LOOK);
		} else if (rd->want & WANT_KICK) {
			rd->want &= (udi_ubit8_t)~WANT_KICK;
			io(rd, IO_KICK, L_KICK);
		} else if (rd->want & WANT_UNMASK) {
			rd->want &= (udi_ubit8_t)~WANT_UNMASK;
			io(rd, IO_UNMASK, D_UNMASK);
		}
		return;
	}
	if (rd->rx_busy)
		return;
	if (rd->run) {
		if (!rd->hold)
			start_chip(rd);
		return;
	}
	if (rd->status_busy)
		return;
	if (rd->nsr_unbind != NULL)
		nsr_gone(rd);
	if (rd->unbind != NULL && !rd->nsr_bound)
		teardown(rd);
}

/* L_START has run. */
static void
started(rdata_t *rd, udi_boolean_t ok)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *t;

	rd->up = rd->fresh = TRUE;
	rd->stall = 0;
	if (!ok) {
		udi_debug_printf("udi_lance: the chip does not initialize\n");
		rd->want = WANT_RESTART;	/* stop it and wait */
		rd->hold = TRUE;
		if (cb != NULL)
			rd->run = FALSE;
	}
	rd->enable_cb = NULL;
	if (cb != NULL) {
		rd->enabled = ok;
		rd->link_up = ok;		/* until frames say otherwise */
		rd->link_reported = FALSE;
		rd->no_carrier = 0;
		udi_nsr_enable_ack(cb, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
		t = rd->tx_free;
		if (ok && t != NULL) {
			rd->tx_free = NULL;
			udi_nsr_tx_rdy(t);
		}
	}
	if (!ok || !rd->run)
		return;
	rd->want |= WANT_LOOK | WANT_UNMASK;	/* an interrupt may have come first */
	link_report(rd);
	tx_start(rd);
	rx_run(rd);
}

/* L_LOOK has run. */
static void
looked(rdata_t *rd)
{
	udi_ubit16_t csr0 = rd->mem->csr0;

	/* CERR is no error on a cable without a heartbeat, and BABL needs longer
	 * frames than we send. */
	if (csr0 & CSR0_MISS)
		rd->rx_overruns++;		/* at least one */
	if (csr0 & CSR0_MERR)
		restart(rd, "memory error");
	else if ((csr0 & CSR0_ON) != (CSR0_TXON | CSR0_RXON))
		restart(rd, "transmitter or receiver off");
	tx_reclaim(rd);
	tx_start(rd);
	rx_run(rd);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
	case IO_PROBE_DMA:
		probed(rd, was, st);
		return;
	case IO_RESET:
		if (rd->bound_cb != NULL) {
			probed(rd, was, st);
			return;
		}
		if (rd->leaving) {
			rd->quiet = TRUE;
			teardown(rd);
			return;
		}
		if (rd->run) {
			io(rd, IO_START, L_START);
			return;
		}
		break;
	case IO_START:
		started(rd, st == UDI_OK && result == 0);
		break;
	case IO_STOP:
		if (st == UDI_OK && (rd->mem->csr0 & (CSR0_STOP | CSR0_MISS)) == CSR0_MISS)
			rd->rx_overruns++;
		tx_unsent(rd);
		if (!rd->enabled)
			tx_flush(rd);
		rx_run(rd);
		break;
	case IO_LOOK:
		if (st == UDI_OK && rd->run)
			looked(rd);
		break;
	case IO_QUIET:
		reset(rd, FALSE);
		return;
	default:
		break;
	}
	run(rd);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	rdata_t *rd = context;

	(void)nmissed;
	rd->hold = rd->fresh = FALSE;
	if (rd->up && rd->run) {
		tx_reclaim(rd);
		if (rd->ring.tx_n == 0 || rd->tx_done != rd->tx_seen)
			rd->stall = 0;
		else if (++rd->stall >= STALL_TICKS)
			restart(rd, "transmitter stuck");
		rd->tx_seen = rd->tx_done;
		if (rd->no_carrier != 0 && rd->ring.tx_n == 0 && rd->tx_head == NULL &&
		    !(rd->want & WANT_RESTART))
			tx_probe(rd);
		rd->want |= WANT_LOOK | WANT_UNMASK;	/* if an event was lost */
	}
	run(rd);
}

/* ---- interrupts -------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t csr = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (!rd->up)
		return;			/* the next start turns it on again */
	if (csr & DMA_ERR_PEND)
		restart(rd, "DMA error");
	rd->want |= WANT_LOOK | WANT_UNMASK;
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_lance: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = rd->dma = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->ring.lay = &lance_16bit_be;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* All lists change the DMA2's CSR or RAP, so they must be in one serialization
 * domain. */
static void
map(rdata_t *rd, udi_pio_map_call_t *callback, udi_index_t regset, udi_size_t size,
    udi_pio_trans_t *list, udi_ubit16_t n)
{
	udi_pio_map(callback, rd->bus_gcb, regset, 0, size, list, n,
		    UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_dma(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->dma = h;
	io(rd, IO_PROBE_DMA, D_PROBE);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	map(rd, got_dma, REGSET_DMA2, DMA_SIZE, dma_list, NELEM(dma_list));
}

static const char *const attributes[] = {
	"plat_reg0_size", "plat_reg1_size", "local-mac-address"
};

static void
got_attribute(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t *m = rd->attr;
	udi_ubit32_t size = 0;

	if (rd->n < 2) {
		if (type == UDI_ATTR_UBIT32 && len == 4)
			size = UDI_ATTR32_GET(rd->attr);
		if (size < (rd->n == 0 ? LE_SIZE : DMA_SIZE)) {
			bind_fail(rd, rd->n == 0 ? "no LANCE registers" :
				  "no DMA2 as register set 1", UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_instance_attr_get(got_attribute, gcb, attributes[++rd->n], 0,
				      rd->attr, sizeof (rd->attr));
		return;
	}
	if (type != UDI_ATTR_ARRAY8 || len != 6 || (m[0] & 1) ||
	    (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) == 0) {
		bind_fail(rd, "no valid local-mac-address", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_memcpy(rd->factory_mac, m, 6);
	udi_memcpy(rd->mac, m, 6);
	map(rd, got_regs, REGSET_LANCE, LE_SIZE, lance_list, NELEM(lance_list));
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->n = 0;
	udi_instance_attr_get(got_attribute, gcb, attributes[0], 0, rd->attr,
			      sizeof (rd->attr));
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->timer_gcb == NULL)
		rd->timer_gcb = new_cb;
	else {
		rd->status_gcb = new_cb;
		udi_mem_alloc(got_mem, gcb, sizeof (pio_mem_t), UDI_MEM_MOVABLE);
		return;
	}
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	map(rd, intr_mapped, REGSET_DMA2, DMA_SIZE, intr_list, NELEM(intr_list));
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	lance_page_t *p;

	(void)gap;
	(void)must_swap;			/* lance.c writes bytes */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p = &rd->ring.page[rd->n_pages++];
	p->va = mem;
	p->dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < LANCE_PAGE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (rd->n_pages < LANCE_PAGES)
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_NEVERSWAP, 1, LANCE_PAGE, 0);
	else if (!lance_reachable(&rd->ring))
		bind_fail(rd, "DMA memory out of reach", UDI_STAT_RESOURCE_UNAVAIL);
	else
		udi_buf_path_alloc(got_path, gcb);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints, udi_status_t st)
{
	rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, "DMA constraints refused", st);
		return;
	}
	rd->constraints = constraints;
	udi_dma_mem_alloc(got_page, gcb, constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_NEVERSWAP, 1, LANCE_PAGE, 0);
}

/* Are these the chips that we know? D_PROBE, D_RESET and L_PROBE in turn. */
static void
probed(rdata_t *rd, int what, udi_status_t st)
{
	/* The upper 8 address bits are fixed, whatever they are. No allocation
	 * may cross a change of them, hence whole pages. That all pages agree is
	 * for lance_reachable() to check. */
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 }
	};
	pio_mem_t *mem = rd->mem;
	udi_ubit8_t *m = rd->mac;

	if (what == IO_PROBE_DMA) {
		if (st != UDI_OK || (mem->csr & DMA_ID_MASK) != DMA_ID_DMA2) {
			udi_debug_printf("udi_lance: CSR %08x\n", (unsigned)mem->csr);
			rd->quiet = TRUE;	/* do not touch it again */
			bind_fail(rd, "not a DMA2", UDI_STAT_CANNOT_BIND);
			return;
		}
		/* The firmware chose the cable. A reset forgets it. */
		rd->port = mem->csr & DMA_TP_AUI;
		reset(rd, FALSE);
		return;
	}
	if (what == IO_RESET) {
		io(rd, IO_PROBE, L_PROBE);
		return;
	}
	if (st != UDI_OK || mem->rap != 3 || mem->csr0 != CSR0_STOP) {
		udi_debug_printf("udi_lance: RAP %04x, CSR0 %04x\n", (unsigned)mem->rap,
				 (unsigned)mem->csr0);
		bind_fail(rd, "no LANCE", UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_debug_printf("udi_lance: %s port, MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
			 rd->port ? "TP" : "AUI", m[0], m[1], m[2], m[3], m[4], m[5]);
	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb;
	udi_time_t t;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	t.seconds = 1;
	t.nanoseconds = 0;
	udi_timer_start_repeating(tick, rd->timer_gcb, t);
	rd->ready = TRUE;
	cb = rd->bound_cb;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_channel_close(rd->intr_channel);
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ------------------------------------------------------------------ */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_channel);
	leave_bus(rd);
}

/* No client, no list running. Called again when the chips have been reset. */
static void
teardown(rdata_t *rd)
{
	rd->leaving = TRUE;
	if (rd->ready)
		udi_timer_cancel(rd->timer_gcb);
	rd->ready = FALSE;
	if (!rd->quiet && !UDI_HANDLE_IS_NULL(rd->dma, udi_pio_handle_t)) {
		io(rd, IO_QUIET, L_STOP);	/* and then D_RESET */
		return;
	}
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	while (rd->n_pages > 0)
		udi_dma_free(rd->ring.page[--rd->n_pages].dmah);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->dma);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	if (rd->status_gcb != NULL)
		udi_cb_free(rd->status_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_lance: unbound after %u interrupts, %u restarts\n",
			 (unsigned)rd->n_intr, (unsigned)rd->restarts);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_nic control --------------------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->tx_buf = NULL;
	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < TX_CBS) {
		udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_ETHER;
	cb->min_pdu_size = 0;		/* the usual limits */
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = RX_CBS;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 255;	/* a hash takes any number */
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
got_rx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->rx_channel = channel;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_channel);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->tx_channel = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, rd->rx_index, OPS_RX, rd);
}

static void
nic_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_index, udi_index_t rx_index)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->ready || rd->nsr_bound || rd->unbind != NULL) {
		udi_nsr_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->nsr_bound = TRUE;
	rd->ctrl_channel = UDI_GCB(cb)->channel;
	rd->rx_index = rx_index;
	udi_channel_spawn(got_tx_channel, UDI_GCB(cb), rd->ctrl_channel, tx_index,
			  OPS_TX, rd);
}

static void
nic_off(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;

	rd->enabled = rd->run = rd->hold = FALSE;
	rd->link_up = FALSE;
	rd->enable_cb = NULL;
	if (cb != NULL)
		udi_nsr_enable_ack(cb, UDI_STAT_ABORTED);
	tx_flush(rd);
	run(rd);
}

static void
nic_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->nsr_unbind = cb;
	nic_off(rd);
}

static void
nic_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->run || !rd->nsr_bound || rd->nsr_unbind != NULL) {
		udi_nsr_enable_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->run = TRUE;
	rd->enable_cb = cb;
	rd->want |= WANT_RESTART;	/* if a disable has not stopped it yet */
	run(rd);
}

static void
nic_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));	/* there is no acknowledgement */
	nic_off(rd);
}

static void
mac_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
nic_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, at;
	udi_ubit8_t a[6];

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:
	case UDI_NIC_PROMISC_OFF:
		rd->promisc = cb->command == UDI_NIC_PROMISC_ON;
		break;
	case UDI_NIC_ALLMULTI_ON:
	case UDI_NIC_ALLMULTI_OFF:
		rd->allmulti = cb->command == UDI_NIC_ALLMULTI_ON;
		break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		/* All addresses to receive from now on start at `indicator'. The
		 * ones before it are those added or removed. */
		if (cb->indicator > len / 6) {
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_memset(rd->filter, 0, 8);
		for (at = (udi_size_t)cb->indicator * 6; at + 6 <= len; at += 6) {
			udi_buf_read(cb->data_buf, at, 6, a);
			if (a[0] & 1)
				lance_filter_add(rd->filter, a);
		}
		break;
	case UDI_NIC_SET_CURR_MAC:
		if (len >= 6)
			udi_buf_read(cb->data_buf, 0, 6, a);
		if (len < 6 || (a[0] & 1)) {
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_memcpy(rd->mac, a, 6);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(mac_copied, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->factory_mac, 6, cb->data_buf, 0, len, rd->path);
		return;
	case UDI_NIC_HW_RESET:
		break;
	default:
		udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* All this is in the init block, which only a new start reads. It follows
	 * shortly after the acknowledgement. */
	rd->want |= WANT_RESTART;
	udi_nsr_ctrl_ack(cb, UDI_OK);
	run(rd);
}

static void
nic_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = FALSE;
	cb->link_mbps = rd->link_up ? 10 : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = rd->tx_underruns;
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = rd->collisions;
	if (reset) {
		rd->tx_packets = rd->tx_errors = rd->tx_discards = 0;
		rd->tx_underruns = rd->collisions = 0;
		rd->rx_packets = rd->rx_errors = rd->rx_discards = 0;
		rd->rx_overruns = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- management -------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	static const char hex[] = "0123456789ABCDEF";
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char id[13];
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->ready)
			break;
		udi_strcpy(a[0].attr_name, "if_num");
		UDI_ATTR32_SET(a[0].attr_value, 0);
		a[0].attr_length = sizeof (udi_ubit32_t);
		a[0].attr_type = UDI_ATTR_UBIT32;
		set_string(&a[1], "if_media", "eth");
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->factory_mac[i] >> 4];
			id[2 * i + 1] = hex[rd->factory_mac[i] & 15];
		}
		id[12] = 0;
		set_string(&a[2], "identifier", id);
		set_string(&a[3], "address_locator", "0");
		cb->attr_valid_length = 4;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CTRL);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;		/* run() waits for the client's */
	run(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
static udi_nd_ctrl_ops_t ctrl_ops = {
	channel_event_ind, nic_bind_req, nic_unbind_req, nic_enable_req,
	nic_disable_req, nic_ctrl_req, nic_info_req
};
static udi_nd_tx_ops_t tx_ops = {
	channel_event_ind, tx_req, tx_req
};
static udi_nd_rx_ops_t rx_ops = {
	channel_event_ind, rx_rdy
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 4, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_CTRL, META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ctrl_ops, op_flags },
	{ OPS_TX, META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&tx_ops, op_flags },
	{ OPS_RX, META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rx_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_STATUS, META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ CB_TX, META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
