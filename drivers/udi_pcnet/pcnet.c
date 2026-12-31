/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pcnet/pcnet.c -- UDI network driver (udi_nic) for the AMD
 * PCnet-PCI II (Am79C970A) and PCnet-FAST III (Am79C973). Written from AMD's
 * data sheets, see PROVENANCE.md. The rings are in lance.c. One region,
 * strict C90.
 *
 * run() decides what the chip does next. Everything that happens sets flags
 * and calls it. One PIO list runs at a time:
 *   - rd->run says that the chip should be on, rd->up that it is. A change of
 *     address, filter or mode, and every error that stops the transmitter or
 *     the receiver, is a stop and a new start with a new init block.
 *   - Frames that a stop leaves unsent go back to the head of the queue.
 *     Received ones are delivered before the rings are used again.
 *   - An unbind waits until nothing holds one of the client's control blocks.
 *
 * A look at the chip every second reads the link state, which has no
 * interrupt, and finds a stopped chip, a stuck transmitter or a lost interrupt.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>
#include "lance.h"

/* The software style. The minikernel test also builds the driver with the
 * LANCE's, which needs all DMA memory within one 16 MiB window. */
#ifdef PCNET_LANCE_STYLE
#define LAYOUT		lance_16bit
#define SWSTYLE		0
#define SWSTYLE_ACK	0x000
#else
#define LAYOUT		lance_32bit
#define SWSTYLE		2
#define SWSTYLE_ACK	0x102		/* with SSIZE32, set by the chip */
#endif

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

#define EVENT_CBS	2
#define TX_CBS		24		/* more than the ring takes */
#define RX_CBS		16		/* what we ask the client for */
#define STALL_TICKS	3

/* ---- registers, in 32-bit I/O mode ------------------------------------------- */

#define R_APROM		0x00		/* station address, then other bytes */
#define R_RDP		0x10		/* the CSR that RAP selects */
#define R_RAP		0x14
#define R_RESET		0x18		/* a read resets; at 0x14 in 16-bit mode */
#define R_BDP		0x1C		/* the BCR that RAP selects */
#define REG_SIZE	0x20

#define CSR0_INIT	0x0001
#define CSR0_STRT	0x0002
#define CSR0_STOP	0x0004
#define CSR0_TDMD	0x0008
#define CSR0_TXON	0x0010
#define CSR0_RXON	0x0020
#define CSR0_IENA	0x0040
#define CSR0_INTR	0x0080
#define CSR0_IDON	0x0100
#define CSR0_EVENTS	0x7F00		/* written back to clear them */
#define CSR0_ON		(CSR0_STOP | CSR0_TXON | CSR0_RXON)
#define CSR3_IDONM	0x0100		/* no interrupt for IDON */
#define BCR4_LED	0x00C0		/* LED 0 shows the link */
#define BCR4_LEDOUT	0x8000

#define CHIP_PCI2	0x2621		/* Am79C970A */
#define CHIP_FAST3	0x2625		/* Am79C973 */
#define PORT_MII	0x0180		/* the only legal PORTSEL of a FAST III */

/* words of the trans memory */
#define M_IADR_LO	0		/* in */
#define M_IADR_HI	1
#define M_CSR0		2		/* out, as all that follow */
#define M_BCR4		3
#define M_MISSED	4
#define M_ID_LO		5
#define M_ID_HI		6
#define M_STYLE		7
#define M_PROM		8		/* two words */
#define M_WORDS		10

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define COPY(to, from)	IMM(to, 0), { UDI_PIO_OR + (to), B4, (from) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define END(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define FROM_MEM(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define TO_MEM(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define SELECT(n)	IMM(R0, (n)), OUT(R0, R_RAP)
#define WRITE(v)	IMM(R0, (v)), OUT(R0, R_RDP)
#define READ(w)		IN(R0, R_RDP), TO_MEM(w, R0)
/* CSR0 again, where every list leaves RAP, and stop the chip. It may first
 * finish bus accesses that it has scheduled, so wait for the bit. */
#define STOP_CHIP(loop, done) \
	SELECT(0), WRITE(CSR0_STOP), IMM(R2, 100), \
	LABEL(loop), IN(R0, R_RDP), ANDI(R0, CSR0_STOP), \
	SKIPZ(R0), BR(done), DELAY(10), DEC(R2), SKIPZ(R2), BR(loop), \
	LABEL(done)

#define L_PROBE		1
#define L_START		2
#define L_STOP		3
#define L_KICK		4
#define L_CHECK		5
#define L_QUIET		6

static udi_pio_trans_t reg_list[] = {
	/* Reset, whichever I/O mode firmware has left, then set the 32-bit mode
	 * by a 32-bit write. A FAST III keeps the mode over the reset. */
	LABEL(L_PROBE),
	IN(R0, R_RESET),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, R_RAP },
	DELAY(10),
	WRITE(0),
	SELECT(88), READ(M_ID_LO),
	SELECT(89), READ(M_ID_HI),
	SELECT(20), IMM(R0, SWSTYLE), OUT(R0, R_BDP), IN(R0, R_BDP), TO_MEM(M_STYLE, R0),
	SELECT(4), IMM(R0, BCR4_LED), OUT(R0, R_BDP),
	IN(R0, R_APROM), TO_MEM(M_PROM, R0),
	IN(R0, R_APROM + 4), TO_MEM(M_PROM + 1, R0),
	SELECT(0),
	END(0),

	LABEL(L_START),
	SELECT(1), FROM_MEM(R0, M_IADR_LO), OUT(R0, R_RDP),
	SELECT(2), FROM_MEM(R0, M_IADR_HI), OUT(R0, R_RDP),
	SELECT(3), WRITE(CSR3_IDONM),
	SELECT(112), READ(M_MISSED),
	SELECT(0), WRITE(CSR0_INIT),
	IMM(R2, 100),
	LABEL(10),
	IN(R0, R_RDP), ANDI(R0, CSR0_IDON), SKIPZ(R0), BR(11),
	DELAY(10), DEC(R2), SKIPZ(R2), BR(10),
	END(1),
	LABEL(11),
	WRITE(CSR0_IDON | CSR0_IENA | CSR0_STRT),
	SELECT(4), IN(R0, R_BDP), TO_MEM(M_BCR4, R0),
	SELECT(0),
	END(0),

	LABEL(L_STOP),
	READ(M_CSR0),
	SELECT(112), READ(M_MISSED),
	STOP_CHIP(12, 13),
	END(0),

	LABEL(L_KICK),
	WRITE(CSR0_IENA | CSR0_TDMD),
	END(0),

	LABEL(L_CHECK),
	READ(M_CSR0),
	SELECT(112), READ(M_MISSED),
	SELECT(4), IN(R0, R_BDP), TO_MEM(M_BCR4, R0),
	SELECT(0),
	END(0),

	/* The reset also takes back a bus request, before memory is freed. The
	 * interrupt list may still run, so go back to the 32-bit mode. */
	LABEL(L_QUIET),
	STOP_CHIP(14, 15),
	IN(R0, R_RESET),
	DELAY(10),
	WRITE(0),
	END(0)
};

/* Interrupt preprocessing: clear what is pending and pass CSR0 on. A stopped
 * chip has no interrupt, and one that is gone reads as all ones. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0),
	LABEL(1), LABEL(2), LABEL(3),
	SELECT(0),
	IN(R0, R_RDP),
	COPY(R1, R0), ANDI(R1, CSR0_STOP), SKIPZ(R1), BR(9),
	COPY(R1, R0), ANDI(R1, CSR0_INTR), SKIPNZ(R1), BR(9),
	COPY(R1, R0), ANDI(R1, CSR0_EVENTS | CSR0_IENA), OUT(R1, R_RDP),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_START, IO_STOP, IO_KICK, IO_CHECK, IO_QUIET };

/* rd->want */
#define WANT_RESTART	1
#define WANT_KICK	2
#define WANT_CHECK	4

typedef struct {
	udi_init_context_t init_context;

	/* bus side */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *status_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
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
	udi_ubit16_t	chip;
	udi_ubit8_t	mac[6], factory_mac[6];
	udi_ubit8_t	filter[8];
	udi_boolean_t	promisc, allmulti;
	udi_boolean_t	link_up, link_reported, status_busy;
	udi_ubit16_t	missed;		/* CSR112 at the last look */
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
} rdata_t;

static void run(rdata_t *rd);
static void probed(rdata_t *rd, udi_status_t st);

/* ---- chip access ------------------------------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

/* Something went wrong. Start again, but only once in a second. */
static void
restart(rdata_t *rd, const char *why)
{
	if (!rd->up || (rd->want & WANT_RESTART))
		return;
	udi_debug_printf("udi_pcnet: %s, restarting\n", why);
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

static void
link_check(rdata_t *rd)
{
	udi_boolean_t up = (rd->mem[M_BCR4] & BCR4_LEDOUT) != 0;

	if (up != rd->link_up)
		udi_debug_printf("udi_pcnet: link %s\n", up ? "up" : "down");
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

/* Take finished frames from the ring. */
static void
tx_reclaim(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *cb;
	udi_ubit8_t slot, collisions;
	udi_ubit16_t errors;

	while (rd->built && lance_tx_done(&rd->ring, FALSE, &slot, &errors, &collisions)) {
		rd->tx_done++;
		rd->collisions += collisions;
		if (errors == 0)
			rd->tx_packets++;
		else {
			rd->tx_errors++;
			if (errors & (LANCE_TX_UFLO | LANCE_TX_BUFF))
				rd->tx_underruns++;
			rd->want |= WANT_CHECK;		/* link or transmitter */
		}
		cb = rd->slot_cb[slot];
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

/* The chip has stopped: what it has not sent goes back to the queue. */
static void
tx_unsent(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *last = NULL;
	udi_ubit8_t slot, collisions;
	udi_ubit16_t errors;

	tx_reclaim(rd);
	while (rd->built && lance_tx_done(&rd->ring, TRUE, &slot, &errors, &collisions)) {
		last = rd->slot_cb[slot];
		rd->slot_cb[slot] = NULL;
		*end = last;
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
	udi_ubit16_t mode = rd->chip == CHIP_FAST3 ? PORT_MII : 0;

	if (rd->promisc)
		mode |= LANCE_PROMISC;
	rx_drop(rd);
	lance_rebuild(&rd->ring, rd->mac, rd->allmulti ? all : rd->filter, mode);
	rd->built = TRUE;
	rd->want = 0;
	rd->mem[M_IADR_LO] = rd->ring.page[0].bus & 0xFFFF;
	rd->mem[M_IADR_HI] = rd->ring.page[0].bus >> 16;
	io(rd, IO_START, L_START);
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
		} else if (rd->want & WANT_KICK) {
			rd->want &= (udi_ubit8_t)~WANT_KICK;
			io(rd, IO_KICK, L_KICK);
		} else if (rd->want & WANT_CHECK) {
			rd->want &= (udi_ubit8_t)~WANT_CHECK;
			io(rd, IO_CHECK, L_CHECK);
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
	/* A stop clears the counter, but not QEMU's. */
	rd->missed = (udi_ubit16_t)(rd->mem[M_MISSED] & 0xFFFF);
	rd->stall = 0;
	if (!ok) {
		udi_debug_printf("udi_pcnet: the chip does not initialize\n");
		rd->want = WANT_RESTART;	/* stop it and wait */
		rd->hold = TRUE;
		if (cb != NULL)
			rd->run = FALSE;
	}
	rd->enable_cb = NULL;
	if (cb != NULL) {
		rd->enabled = ok;
		rd->link_reported = FALSE;
		udi_nsr_enable_ack(cb, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
		t = rd->tx_free;
		if (ok && t != NULL) {
			rd->tx_free = NULL;
			udi_nsr_tx_rdy(t);
		}
	}
	if (!ok || !rd->run)
		return;
	link_check(rd);
	tx_start(rd);
	rx_run(rd);
}

/* A list has read the counter of missed frames. */
static void
count_missed(rdata_t *rd)
{
	udi_ubit16_t missed = (udi_ubit16_t)(rd->mem[M_MISSED] & 0xFFFF);

	rd->rx_overruns += (udi_ubit16_t)(missed - rd->missed);
	rd->missed = missed;
}

/* L_CHECK has run. */
static void
checked(rdata_t *rd)
{
	udi_ubit32_t csr0 = rd->mem[M_CSR0];

	if ((csr0 & CSR0_ON) != (CSR0_TXON | CSR0_RXON)) {
		udi_debug_printf("udi_pcnet: CSR0 %04x\n", (unsigned)(csr0 & 0xFFFF));
		restart(rd, "transmitter or receiver off");
		return;
	}
	count_missed(rd);
	link_check(rd);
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
		probed(rd, st);
		return;
	case IO_START:
		started(rd, st == UDI_OK && result == 0);
		break;
	case IO_STOP:
		/* A chip that had stopped by itself has lost its count. */
		if (st == UDI_OK && !(rd->mem[M_CSR0] & CSR0_STOP))
			count_missed(rd);
		tx_unsent(rd);
		if (!rd->enabled)
			tx_flush(rd);
		rx_run(rd);
		break;
	case IO_CHECK:
		if (st == UDI_OK && rd->run)
			checked(rd);
		break;
	case IO_QUIET:
		rd->quiet = TRUE;
		teardown(rd);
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
		rd->want |= WANT_CHECK;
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
	udi_ubit16_t csr0 = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	/* First return the cb. Then the rings show what came meanwhile. */
	udi_intr_event_rdy(cb);
	if (!rd->up)
		return;
	if ((csr0 & CSR0_ON) != (CSR0_TXON | CSR0_RXON))
		rd->want |= WANT_CHECK;		/* this value may be old */
	tx_reclaim(rd);
	tx_start(rd);
	rx_run(rd);
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_pcnet: bind failed: %s\n", why);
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
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->ring.lay = &LAYOUT;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	io(rd, IO_PROBE, L_PROBE);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	/* All lists share RAP, so they must be in one serialization domain. */
	udi_pio_map(got_regs, gcb, UDI_PCI_BAR_1, 0, REG_SIZE, reg_list,
		    NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
		udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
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
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_1, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, LANCE_PAGE, 0);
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
			  UDI_DMA_LITTLE_ENDIAN, 1, LANCE_PAGE, 0);
}

/* L_PROBE has run: is this a chip that we know? */
static void
probed(rdata_t *rd, udi_status_t st)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 5 }
	};
	udi_ubit32_t id = (rd->mem[M_ID_LO] & 0xFFFF) | rd->mem[M_ID_HI] << 16;
	udi_ubit8_t *m = rd->factory_mac;
	int i;

	rd->chip = (udi_ubit16_t)((id >> 12) & 0xFFFF);
	if (st != UDI_OK || (id & 0xFFF) != 0x003 ||
	    (rd->chip != CHIP_PCI2 && rd->chip != CHIP_FAST3)) {
		udi_debug_printf("udi_pcnet: chip ID %08x\n", (unsigned)id);
		bind_fail(rd, "not an Am79C970A or Am79C973", UDI_STAT_CANNOT_BIND);
		return;
	}
	if ((rd->mem[M_STYLE] & 0x1FF) != SWSTYLE_ACK) {
		udi_debug_printf("udi_pcnet: BCR20 %08x\n", (unsigned)rd->mem[M_STYLE]);
		bind_fail(rd, "software style not accepted", UDI_STAT_HW_PROBLEM);
		return;
	}
	for (i = 0; i < 6; i++)
		m[i] = (udi_ubit8_t)(rd->mem[M_PROM + i / 4] >> 8 * (i % 4));
	udi_debug_printf("udi_pcnet: Am79C97%s, MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
			 rd->chip == CHIP_PCI2 ? "0A" : "3 (untested)",
			 m[0], m[1], m[2], m[3], m[4], m[5]);
	if ((m[0] & 1) || (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) == 0) {
		bind_fail(rd, "no valid MAC address", UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_memcpy(rd->mac, m, 6);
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
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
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

/* No client, no list running. Called again when the chip has been reset. */
static void
teardown(rdata_t *rd)
{
	rd->leaving = TRUE;
	if (rd->ready)
		udi_timer_cancel(rd->timer_gcb);
	rd->ready = FALSE;
	if (!rd->quiet && !UDI_HANDLE_IS_NULL(rd->regs, udi_pio_handle_t)) {
		io(rd, IO_QUIET, L_QUIET);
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
	udi_debug_printf("udi_pcnet: unbound after %u interrupts, %u restarts\n",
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
	cb->media_type = rd->chip == CHIP_PCI2 ? UDI_NIC_ETHER : UDI_NIC_FASTETHER;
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
	/* The registers for all this can only be written while the chip is
	 * stopped. It follows shortly after the acknowledgement. */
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
	cb->is_full_duplex = FALSE;		/* not read from a FAST III */
	cb->link_mbps = !rd->link_up ? 0 : rd->chip == CHIP_PCI2 ? 10 : 100;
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
		set_string(&a[1], "if_media", rd->chip == CHIP_PCI2 ? "eth" : "fe");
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
