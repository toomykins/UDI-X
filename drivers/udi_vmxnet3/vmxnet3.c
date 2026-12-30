/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vmxnet3/vmxnet3.c -- UDI network driver (udi_nic) for VMware's
 * vmxnet3 paravirtual adapter, revision 1. See PROVENANCE.md. One region,
 * strict C90. One transmit and one receive queue, INTx, no offloads.
 *
 * Memory: one page of rings, one page that holds the area shared with the
 * device, the queue descriptors and the multicast table, then pages of two
 * 2 KiB buffers. Descriptor i always uses buffer i, and frames are copied, so
 * the device only ever has addresses of these pages.
 *
 * Two trans lists use the device, each with its own control block:
 *   - ctl_list in BAR 1 runs one step of the current operation (op): start,
 *     stop, filters, events, statistics;
 *   - bell_list in BAR 0 rings the doorbells and unmasks the interrupt.
 * An operation that stops the device waits for the doorbell and for a frame
 * that is being copied, so neither can touch rings that have been reused.
 *
 * The device masks the interrupt when the preprocessing list reads its cause.
 * The region looks at the rings and unmasks it again.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>
#include "vmxnet3_hw.h"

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

/* ---- sizes -------------------------------------------------------------- */

#define N_TX		32	/* descriptors: multiples of RING_MULTIPLE */
#define N_RX		64
#define N_RX1		32	/* the second ring, which stays empty */
#define N_TX_CBS	(N_TX - 1)	/* one descriptor stays free */
#define BUF_SIZE	2048
#define PAGE		4096
#define MTU		1500
#define MIN_FRAME	14
#define MAX_TX_FRAME	1514	/* without FCS */
#define MAX_RX_FRAME	1518	/* with a VLAN tag */
#define MAX_MCAST	64

/* page 0 */
#define TX_RING		0
#define TX_COMP		(TX_RING + N_TX * DESC_SIZE)
#define RX_RING		(TX_COMP + N_TX * DESC_SIZE)
#define RX_RING1	(RX_RING + N_RX * DESC_SIZE)
#define RX_COMP		(RX_RING1 + N_RX1 * DESC_SIZE)
#define N_RX_COMP	(N_RX + N_RX1)
#define RINGS_END	(RX_COMP + N_RX_COMP * DESC_SIZE)
/* page 1 */
#define SHARED		0
#define TX_QUEUE	(6 * Q_ALIGN)
#define RX_QUEUE	(TX_QUEUE + Q_SIZE)
#define MCAST		(RX_QUEUE + Q_SIZE)
/* the others */
#define PG_RINGS	0
#define PG_SHARED	1
#define PG_RX		2
#define PG_TX		(PG_RX + N_RX / 2)
#define N_PAGES		(PG_TX + N_TX / 2)

typedef char check_rings[RINGS_END <= PAGE ? 1 : -1];
typedef char check_shared[DS_SIZE <= TX_QUEUE && MCAST + 6 * MAX_MCAST <= PAGE ? 1 : -1];

#define EVENT_CBS	4
#define TICK_NS		500000000UL
#define TX_STALL_TICKS	6	/* no progress for that long: reset */
#define RETRY_TICKS	10	/* after a reset that failed */

/* ---- PIO ---------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word of the trans memory, and back */
#define WORD(r, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(reg, w)	WORD(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }
#define CMD(kind, n)	IMM(R0, kind), { UDI_PIO_SHIFT_LEFT + R0, B4, 16 }, \
			{ UDI_PIO_ADD_IMM + R0, B4, (n) }, OUT(R0, R_CMD)

/* words of the ctl list's memory */
#define M_A		0
#define M_B		1
#define M_C		2
#define M_WORDS		3

/* the entry points: at most label 7 */
#define L_PROBE		0	/* A, B <- revisions */
#define L_IDENT		1	/* A, B <- permanent address. C <- interrupts */
#define L_OFF		2	/* reset, and forget the shared area */
#define L_STOP		3
#define L_START		4	/* A, B -> shared area. A <- 0: started */
#define L_FILTER	5	/* A, B -> address */
#define L_EVENT		6	/* A -> events seen. B <- link */
#define L_STATS		7

static udi_pio_trans_t ctl_list[] = {
	GET(M_A, R_VRRS), GET(M_B, R_UVRS),
	ENDI(0),
	LABEL(L_IDENT),
	IMM(R0, 1), OUT(R0, R_VRRS), OUT(R0, R_UVRS),
	CMD(CMD_GET, GET_PERM_MACL), GET(M_A, R_CMD),
	CMD(CMD_GET, GET_PERM_MACH), GET(M_B, R_CMD),
	CMD(CMD_GET, GET_INTR_CONF), GET(M_C, R_CMD),
	/* fall into L_OFF: firmware may have left the device running */
	LABEL(L_OFF),
	/* QEMU leaves INTx asserted over a reset. Clear the cause when no
	 * traffic can raise a new one: firmware may not have masked it. */
	CMD(CMD_SET, SET_QUIESCE), IN(R0, R_ICR), CMD(CMD_SET, SET_RESET),
	IMM(R0, 0), OUT(R0, R_DSAL), OUT(R0, R_DSAH),
	ENDI(0),
	LABEL(L_STOP),
	IN(R0, R_ICR),
	CMD(CMD_GET, GET_STATS),	/* the next start clears them */
	CMD(CMD_SET, SET_QUIESCE),
	ENDI(0),
	LABEL(L_START),
	IMM(R0, 1), OUT(R0, R_VRRS), OUT(R0, R_UVRS),
	PUT(R_DSAL, M_A), PUT(R_DSAH, M_B),
	CMD(CMD_SET, SET_ACTIVATE), GET(M_A, R_CMD),
	ENDI(0),
	LABEL(L_FILTER),
	PUT(R_MACL, M_A), PUT(R_MACH, M_B),
	CMD(CMD_SET, SET_RX_MODE), CMD(CMD_SET, SET_MAC_FILTER),
	CMD(CMD_SET, SET_VLAN_FILTER),
	ENDI(0),
	LABEL(L_EVENT),
	/* Clear first, then look: what comes later raises a new event. */
	PUT(R_ECR, M_A),
	CMD(CMD_GET, GET_QSTATUS),
	CMD(CMD_GET, GET_LINK), GET(M_B, R_CMD),
	ENDI(0),
	LABEL(L_STATS),
	CMD(CMD_GET, GET_STATS),
	ENDI(0)
};

/* words of the bell list's memory: a flag and a value for each doorbell */
#define BM_TX		0
#define BM_TX_PROD	1
#define BM_RX		2
#define BM_RX_PROD	3
#define BM_UNMASK	4
#define BM_WORDS	5

#define L_BELL		1
#define L_MASK		2

static udi_pio_trans_t bell_list[] = {
	LABEL(L_BELL),
	WORD(R0, BM_TX), SKIPNZ(R0), BR(11), PUT(R_TXPROD, BM_TX_PROD),
	LABEL(11),
	WORD(R0, BM_RX), SKIPNZ(R0), BR(12), PUT(R_RXPROD, BM_RX_PROD),
	LABEL(12),
	WORD(R0, BM_UNMASK), SKIPNZ(R0), BR(13), IMM(R0, 0), OUT(R0, R_IMR),
	LABEL(13),
	ENDI(0),
	LABEL(L_MASK),
	IMM(R0, 1), OUT(R0, R_IMR),
	ENDI(0)
};

/* Interrupt preprocessing, in BAR 1. No cause: the interrupt is not ours. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_ICR),
	SKIPNZ(R0), BR(9),
	ENDI(1),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------- */

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} page_t;

/* what ctl_gcb is doing, a step at a time */
enum { OP_NONE, OP_PROBE, OP_START, OP_STOP, OP_FILTER, OP_EVENT, OP_STATS,
       OP_OFF };
/* and what it has to do next */
#define REQ_RESET	0x1
#define REQ_FILTER	0x2
#define REQ_EVENT	0x4

typedef struct {
	udi_init_context_t init_context;

	/* the bus side */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*ctl_gcb, *bell_gcb, *tick_gcb, *misc_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t ctl_pio, bell_pio;
	udi_pio_handle_t intr_pio;	/* until the bridge takes it over */
	udi_ubit32_t	*ctl_mem, *bell_mem;
	page_t		pg[N_PAGES];
	udi_ubit8_t	n_pages;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	tick_on;
	udi_boolean_t	running;	/* bound to the device */
	udi_mgmt_cb_t	*unbind_mgmt;

	/* the device */
	udi_ubit8_t	op, step, req;
	udi_boolean_t	want_stop;
	udi_boolean_t	up;		/* active, and the rings are valid */
	udi_boolean_t	auto_mask;
	udi_boolean_t	bell_busy, unmask, rx_ring_bell;
	udi_ubit8_t	retry_ticks;
	udi_boolean_t	link_up;
	udi_ubit32_t	link_mbps;
	udi_ubit8_t	perm_mac[6], mac[6];
	udi_boolean_t	promisc, allmulti;
	udi_ubit16_t	n_mcast;	/* MAX_MCAST + 1: too many */

	/* the NSR */
	udi_channel_t	ctrl_ch, tx_ch, rx_ch;
	udi_index_t	rx_spawn;
	udi_boolean_t	nsr_bound, enabled;
	udi_boolean_t	link_reported, status_busy;
	udi_nic_cb_t	*enable_cb, *unbind_cb;
	udi_nic_info_cb_t *info_cb;
	udi_boolean_t	info_reset;

	/* transmit */
	udi_ubit8_t	n_tx_cbs;
	udi_nic_tx_cb_t	*tx_idle;	/* ours, while the NSR is not enabled */
	udi_nic_tx_cb_t	*txq_head, *txq_tail;	/* waiting for link or room */
	udi_nic_tx_cb_t	*tx_cb[N_TX];
	udi_ubit16_t	tx_prod, tx_cons, tx_rung, tx_comp;
	udi_ubit8_t	tx_gen, tx_comp_gen;
	udi_ubit16_t	tx_cons_seen;
	udi_ubit8_t	tx_stall;

	/* receive */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;	/* the NSR's, empty */
	udi_boolean_t	rx_busy;	/* a frame is being copied */
	udi_ubit16_t	rx_next;	/* the next descriptor to complete */
	udi_ubit16_t	rx_fill;	/* the one that the driver holds */
	udi_ubit16_t	rx_comp;
	udi_ubit8_t	rx_comp_gen;
	udi_ubit16_t	rx_cur;		/* the descriptor being copied from */

	/* counters */
	udi_ubit32_t	tx_packets, rx_packets, rx_errors, tx_discards;
	udi_ubit32_t	base_tx_errors, base_rx_nobuf;	/* the device's, at our 0 */
	udi_ubit32_t	n_intr, n_resets;
} rdata_t;

/* UDI_MIN_ALLOC_LIMIT: region data of any host may be this large */
typedef char check_rdata[sizeof (rdata_t) <= 4000 ? 1 : -1];

static void sched(rdata_t *rd);
static void op_step(rdata_t *rd, udi_status_t st);
static void bell(rdata_t *rd);
static void rx_kick(rdata_t *rd);
static void tx_start(rdata_t *rd);
static void tx_ring_drop(rdata_t *rd);
static void tx_queue_drop(rdata_t *rd);
static void link_report(rdata_t *rd);
static void info_answer(rdata_t *rd);
static void nsr_gone(rdata_t *rd);
static void teardown(rdata_t *rd);
static void bind_pages(rdata_t *rd);
static void bind_intr(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);

/* ---- little-endian memory ----------------------------------------------- */

static udi_ubit32_t
le32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
put16(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)(v & 0xFF);
	b[1] = (udi_ubit8_t)((v >> 8) & 0xFF);
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	put16(b, v);
	put16(b + 2, v >> 16);
}

/* All our DMA addresses are below 4 GiB. */
static void
put_addr(udi_ubit8_t *b, udi_ubit32_t bus)
{
	put32(b, bus);
	put32(b + 4, 0);
}

#define RINGS(rd)	((rd)->pg[PG_RINGS].va)
#define SHARED_VA(rd)	((rd)->pg[PG_SHARED].va)

static void
barrier(rdata_t *rd, int page)
{
	udi_dma_mem_barrier(rd->pg[page].dmah);
}

static udi_ubit8_t *
buf_va(rdata_t *rd, int first, unsigned i)
{
	return rd->pg[first + i / 2].va + (i & 1) * BUF_SIZE;
}

static udi_ubit32_t
buf_bus(rdata_t *rd, int first, unsigned i)
{
	return rd->pg[first + i / 2].bus + (i & 1) * BUF_SIZE;
}

/* ---- running the trans lists -------------------------------------------- */

static void
ctl_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	op_step(rd, st);
}

/* One step of the current operation. op_step() goes on after it. */
static void
ctl(rdata_t *rd, udi_index_t label, udi_ubit32_t a, udi_ubit32_t b)
{
	rd->ctl_mem[M_A] = a;
	rd->ctl_mem[M_B] = b;
	udi_pio_trans(ctl_done, rd->ctl_gcb, rd->ctl_pio, label, NULL,
		      rd->ctl_mem);
}

/* The same in BAR 0: mask the interrupt. */
static void
ctl_mask(rdata_t *rd)
{
	put32(SHARED_VA(rd) + DS_INTR_CTRL, INTR_ALL_OFF);
	barrier(rd, PG_SHARED);
	udi_pio_trans(ctl_done, rd->ctl_gcb, rd->bell_pio, L_MASK, NULL,
		      rd->ctl_mem);
}

static void
bell_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)st;
	(void)result;
	rd->bell_busy = FALSE;
	if (rd->up)
		bell(rd);
	else
		sched(rd);		/* it may have waited for this */
}

/* Tell the device what is new in the rings, and unmask if that is due. */
static void
bell(rdata_t *rd)
{
	udi_ubit32_t *m = rd->bell_mem;

	if (rd->bell_busy || !rd->up ||
	    (rd->tx_rung == rd->tx_prod && !rd->rx_ring_bell && !rd->unmask))
		return;
	m[BM_TX] = rd->tx_rung != rd->tx_prod;
	m[BM_TX_PROD] = rd->tx_rung = rd->tx_prod;
	m[BM_RX] = rd->rx_ring_bell;
	m[BM_RX_PROD] = rd->rx_fill;
	m[BM_UNMASK] = rd->unmask;
	rd->rx_ring_bell = rd->unmask = FALSE;
	rd->bell_busy = TRUE;
	barrier(rd, PG_RINGS);
	udi_pio_trans(bell_done, rd->bell_gcb, rd->bell_pio, L_BELL, NULL, m);
}

/* ---- the shared memory -------------------------------------------------- */

static void
rings_init(rdata_t *rd)
{
	udi_ubit8_t *r = RINGS(rd), *d;
	unsigned i;

	udi_memset(r, 0, RINGS_END);
	for (i = 0; i < N_RX; i++) {
		d = r + RX_RING + i * DESC_SIZE;
		put_addr(d, buf_bus(rd, PG_RX, i));
		put16(d + RXD_LEN, BUF_SIZE);
		/* The last one stays with the driver, so that a full ring and
		 * an empty one have different producer indices. */
		if (i < N_RX - 1)
			d[RXD_GEN_BYTE] = RXD_GEN;
	}
	/* Ring 1 is for the rest of frames larger than one buffer. Its
	 * descriptors are never valid, so the device finds it empty. */
	rd->rx_next = rd->rx_comp = 0;
	rd->rx_fill = N_RX - 1;
	rd->rx_comp_gen = 1;
	rd->rx_ring_bell = FALSE;
	rd->tx_prod = rd->tx_cons = rd->tx_rung = rd->tx_comp = 0;
	rd->tx_gen = rd->tx_comp_gen = 1;
	rd->tx_cons_seen = 0;
	rd->tx_stall = 0;
	barrier(rd, PG_RINGS);
}

static void
filter_init(rdata_t *rd)
{
	udi_ubit8_t *s = SHARED_VA(rd);
	udi_ubit32_t mode = RXM_UCAST | RXM_BCAST;

	if (rd->allmulti || rd->n_mcast > MAX_MCAST)
		mode |= RXM_ALLMULTI;
	else if (rd->n_mcast > 0)
		mode |= RXM_MCAST;
	if (rd->promisc)
		mode |= RXM_PROMISC;
	put32(s + DS_RX_MODE, mode);
	put16(s + DS_MCAST_LEN, mode & RXM_MCAST ? 6U * rd->n_mcast : 0);
	barrier(rd, PG_SHARED);
}

/* Everything but the multicast table, which nd_ctrl_req() keeps. */
static void
shared_init(rdata_t *rd)
{
	udi_ubit8_t *s = SHARED_VA(rd), *q;
	udi_ubit32_t rings = rd->pg[PG_RINGS].bus, shared = rd->pg[PG_SHARED].bus;

	udi_memset(s, 0, MCAST);
	put32(s + DS_MAGIC, DS_MAGIC_VALUE);
	put32(s + DS_DRV_VERSION, 0x00000100);
	put32(s + DS_GUEST_OS, sizeof (void *) > 4 ? GUEST_64BIT : GUEST_32BIT);
	put32(s + DS_REVISION, 1);
	put32(s + DS_UPT_VERSION, 1);
	put_addr(s + DS_QUEUES, shared + TX_QUEUE);
	put32(s + DS_QUEUES_LEN, 2 * Q_SIZE);
	put32(s + DS_MTU, MTU);
	put16(s + DS_MAX_RX_SG, 1);
	s[DS_N_TXQ] = s[DS_N_RXQ] = 1;
	s[DS_AUTO_MASK] = rd->auto_mask;
	s[DS_N_INTR] = 1;
	s[DS_INTR_LEVEL] = LEVEL_ADAPTIVE;
	put32(s + DS_INTR_CTRL, INTR_ALL_OFF);
	put_addr(s + DS_MCAST, shared + MCAST);
	/* The NIC interface has no VLAN filter: pass all, tag included. */
	udi_memset(s + DS_VLANS, 0xFF, VLANS_LEN);

	q = s + TX_QUEUE;
	put_addr(q + TQ_RING, rings + TX_RING);
	put_addr(q + TQ_COMP, rings + TX_COMP);
	put32(q + TQ_RING_LEN, N_TX);
	put32(q + TQ_COMP_LEN, N_TX);
	q[Q_STOPPED] = 1;
	q = s + RX_QUEUE;
	put_addr(q + RQ_RING0, rings + RX_RING);
	put_addr(q + RQ_RING1, rings + RX_RING1);
	put_addr(q + RQ_COMP, rings + RX_COMP);
	put32(q + RQ_RING0_LEN, N_RX);
	put32(q + RQ_RING1_LEN, N_RX1);
	put32(q + RQ_COMP_LEN, N_RX_COMP);
	q[Q_STOPPED] = 1;
	filter_init(rd);
}

/* ---- operations --------------------------------------------------------- */

static void
request(rdata_t *rd, udi_ubit8_t what)
{
	if (what == REQ_RESET)
		rd->up = FALSE;		/* leave the rings alone from now on */
	rd->req |= what;
	sched(rd);
}

static void
op_start(rdata_t *rd, udi_ubit8_t op)
{
	rd->op = op;
	rd->step = 0;
	op_step(rd, UDI_OK);
}

/* Start what is due, if nothing runs. */
static void
sched(rdata_t *rd)
{
	udi_boolean_t quiet = !rd->bell_busy && !rd->rx_busy;

	if (rd->op != OP_NONE)
		return;
	if (rd->info_cb != NULL && !rd->up)
		info_answer(rd);
	if (rd->want_stop) {
		if (quiet) {
			rd->want_stop = FALSE;
			rd->req = 0;
			op_start(rd, OP_STOP);
		}
	} else if (rd->unbind_cb != NULL) {
		nsr_gone(rd);
	} else if (rd->unbind_mgmt != NULL) {
		teardown(rd);
	} else if (rd->enable_cb != NULL ||
		   (rd->enabled && (rd->req & REQ_RESET))) {
		if (quiet) {
			rd->req = 0;
			op_start(rd, OP_START);
		}
	} else if (!rd->up) {
		rd->req = 0;		/* a start does all of it */
	} else if (rd->req & REQ_EVENT) {
		rd->req &= (udi_ubit8_t)~REQ_EVENT;
		op_start(rd, OP_EVENT);
	} else if (rd->req & REQ_FILTER) {
		rd->req &= (udi_ubit8_t)~REQ_FILTER;
		op_start(rd, OP_FILTER);
	} else if (rd->info_cb != NULL) {
		op_start(rd, OP_STATS);
	}
}

static void
op_end(rdata_t *rd)
{
	rd->op = OP_NONE;
	sched(rd);
}

static void
probe_step(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t a = rd->ctl_mem[M_A], b = rd->ctl_mem[M_B];
	int i;

	switch (rd->step++) {
	case 0:
		ctl(rd, L_PROBE, 0, 0);
		return;
	case 1:
		if (st != UDI_OK || !(a & 1) || !(b & 1) || a == 0xFFFFFFFFUL) {
			udi_debug_printf("udi_vmxnet3: revisions %08x, UPT %08x\n",
					 (unsigned)a, (unsigned)b);
			rd->op = OP_NONE;
			bind_fail(rd, "no revision 1 interface",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		ctl(rd, L_IDENT, 0, 0);
		return;
	default:
		rd->op = OP_NONE;
		for (i = 0; i < 4; i++)
			rd->perm_mac[i] = (udi_ubit8_t)((a >> 8 * i) & 0xFF);
		rd->perm_mac[4] = (udi_ubit8_t)(b & 0xFF);
		rd->perm_mac[5] = (udi_ubit8_t)((b >> 8) & 0xFF);
		if (st != UDI_OK || (rd->perm_mac[0] & 1) || (a | b) == 0) {
			bind_fail(rd, "no valid address", UDI_STAT_HW_PROBLEM);
			return;
		}
		udi_memcpy(rd->mac, rd->perm_mac, 6);
		rd->auto_mask = INTR_MASK_MODE(rd->ctl_mem[M_C]) == INTR_MASK_AUTO;
		udi_debug_printf("udi_vmxnet3: address %02x:%02x:%02x:%02x:%02x:%02x\n",
				 rd->mac[0], rd->mac[1], rd->mac[2],
				 rd->mac[3], rd->mac[4], rd->mac[5]);
		bind_intr(rd);
		return;
	}
}

static void
link_eval(rdata_t *rd, udi_ubit32_t link)
{
	udi_boolean_t up = (link & 1) != 0;

	if (up)
		rd->link_mbps = link >> 16;
	if (up && !rd->link_up)
		udi_debug_printf("udi_vmxnet3: link up, %u Mb/s\n",
				 (unsigned)rd->link_mbps);
	else if (!up && rd->link_up)
		udi_debug_printf("udi_vmxnet3: link down\n");
	rd->link_up = up;
}

static udi_ubit32_t
mac_low(const rdata_t *rd)
{
	return le32(rd->mac);
}

static udi_ubit32_t
mac_high(const rdata_t *rd)
{
	return (udi_ubit32_t)rd->mac[4] | (udi_ubit32_t)rd->mac[5] << 8;
}

/* The device's counters, as of the last L_STATS or L_STOP. */
static udi_ubit32_t
dev_tx_errors(rdata_t *rd)
{
	udi_ubit8_t *q = SHARED_VA(rd) + TX_QUEUE;

	barrier(rd, PG_SHARED);
	return le32(q + TQ_STAT_ERROR) + le32(q + TQ_STAT_DISCARD);
}

static udi_ubit32_t
dev_rx_nobuf(rdata_t *rd)
{
	barrier(rd, PG_SHARED);
	return le32(SHARED_VA(rd) + RX_QUEUE + RQ_STAT_NOBUF);
}

/* Is the device still to be started, or did a disable or unbind come in? */
static udi_boolean_t
wanted(const rdata_t *rd)
{
	return (rd->enable_cb != NULL || rd->enabled) && !rd->want_stop &&
	       rd->unbind_cb == NULL && rd->unbind_mgmt == NULL;
}

/* Reset the device and start it: for an enable request, or to recover. */
static void
start_step(rdata_t *rd, udi_status_t st)
{
	udi_nic_cb_t *cb;
	udi_nic_tx_cb_t *t;

	switch (rd->step++) {
	case 0:
		if (rd->enable_cb == NULL) {
			rd->n_resets++;
			udi_debug_printf("udi_vmxnet3: reset\n");
		}
		ctl_mask(rd);
		return;
	case 1:
		ctl(rd, L_STATS, 0, 0);
		return;
	case 2:
		ctl(rd, L_OFF, 0, 0);
		return;
	case 3:
		tx_ring_drop(rd);
		if (!wanted(rd)) {
			op_end(rd);
			return;
		}
		rd->req = 0;		/* this start answers them all */
		/* The device counts from 0 again. Our totals go on. */
		rd->base_tx_errors -= dev_tx_errors(rd);
		rd->base_rx_nobuf -= dev_rx_nobuf(rd);
		rings_init(rd);
		shared_init(rd);
		ctl(rd, L_START, rd->pg[PG_SHARED].bus, 0);
		return;
	case 4:
		if (st == UDI_OK && rd->ctl_mem[M_A] == 0) {
			ctl(rd, L_FILTER, mac_low(rd), mac_high(rd));
			return;
		}
		udi_debug_printf("udi_vmxnet3: not activated: %x\n",
				 (unsigned)rd->ctl_mem[M_A]);
		st = UDI_STAT_HW_PROBLEM;
		break;
	case 5:
		ctl(rd, L_EVENT, 0, 0);
		return;
	default:
		link_eval(rd, rd->ctl_mem[M_B]);
		break;
	}

	rd->up = st == UDI_OK && wanted(rd) && !(rd->req & REQ_RESET);
	if (rd->up) {
		put32(SHARED_VA(rd) + DS_INTR_CTRL, 0);
		barrier(rd, PG_SHARED);
		rd->unmask = TRUE;
	} else {
		rd->link_up = FALSE;
	}
	rd->retry_ticks = 0;
	if ((cb = rd->enable_cb) != NULL) {
		rd->enable_cb = NULL;
		rd->enabled = rd->up;
		rd->link_reported = FALSE;
		t = rd->tx_idle;
		if (rd->up)
			rd->tx_idle = NULL;
		udi_nsr_enable_ack(cb, st);
		if (rd->up && t != NULL)
			udi_nsr_tx_rdy(t);
	}
	link_report(rd);
	bell(rd);
	tx_start(rd);
	rx_kick(rd);
	op_end(rd);
}

/* A disable, or the NSR leaves. The shared area stays known to the device:
 * QEMU writes link events to it, or to address 0 without one. */
static void
stop_step(rdata_t *rd)
{
	switch (rd->step++) {
	case 0:
		ctl_mask(rd);
		return;
	case 1:
		ctl(rd, L_STOP, 0, 0);
		return;
	default:
		tx_ring_drop(rd);
		tx_queue_drop(rd);
		op_end(rd);
		return;
	}
}

static void
filter_step(rdata_t *rd)
{
	if (rd->step++ == 0) {
		filter_init(rd);
		ctl(rd, L_FILTER, mac_low(rd), mac_high(rd));
		return;
	}
	op_end(rd);
}

static void
event_step(rdata_t *rd, udi_status_t st)
{
	udi_ubit8_t *s = SHARED_VA(rd), *t = s + TX_QUEUE, *r = s + RX_QUEUE;
	udi_ubit32_t events;

	if (rd->step++ == 0) {
		barrier(rd, PG_SHARED);
		events = le32(s + DS_EVENTS);
		if (events == 0) {
			op_end(rd);
			return;
		}
		if (events & (EV_RXQ_ERROR | EV_TXQ_ERROR))
			rd->step = 2;
		ctl(rd, L_EVENT, events, 0);
		return;
	}
	if (st == UDI_OK)
		link_eval(rd, rd->ctl_mem[M_B]);
	if (rd->step == 3) {		/* the event was a queue error */
		barrier(rd, PG_SHARED);
		udi_debug_printf("udi_vmxnet3: queue error: tx %d %08x, rx %d %08x\n",
				 t[Q_STOPPED], (unsigned)le32(t + Q_ERROR),
				 r[Q_STOPPED], (unsigned)le32(r + Q_ERROR));
		rd->up = FALSE;
		rd->req |= REQ_RESET;
	}
	link_report(rd);
	tx_start(rd);
	op_end(rd);
}

static void
stats_step(rdata_t *rd)
{
	if (rd->step++ == 0) {
		ctl(rd, L_STATS, 0, 0);
		return;
	}
	info_answer(rd);
	op_end(rd);
}

/* The last operation: the device must not use our memory after it. */
static void
off_step(rdata_t *rd)
{
	switch (rd->step++) {
	case 0:
		ctl_mask(rd);
		return;
	case 1:
		ctl(rd, L_OFF, 0, 0);
		return;
	default:
		rd->op = OP_NONE;
		rd->running = FALSE;
		teardown(rd);
		return;
	}
}

static void
op_step(rdata_t *rd, udi_status_t st)
{
	switch (rd->op) {
	case OP_PROBE:	probe_step(rd, st); return;
	case OP_START:	start_step(rd, st); return;
	case OP_STOP:	stop_step(rd); return;
	case OP_FILTER:	filter_step(rd); return;
	case OP_EVENT:	event_step(rd, st); return;
	case OP_STATS:	stats_step(rd); return;
	default:	off_step(rd); return;
	}
}

/* ---- transmit ----------------------------------------------------------- */

/* Return control blocks: to the NSR if it is enabled, else keep them. */
static void
tx_return(rdata_t *rd, udi_nic_tx_cb_t *head)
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
	t->chain = rd->tx_idle;
	rd->tx_idle = head;
}

/* Take the oldest frame off the ring. */
static udi_nic_tx_cb_t *
tx_take(rdata_t *rd, udi_nic_tx_cb_t *chain)
{
	udi_nic_tx_cb_t *cb = rd->tx_cb[rd->tx_cons];

	rd->tx_cb[rd->tx_cons] = NULL;
	rd->tx_cons = (udi_ubit16_t)((rd->tx_cons + 1) % N_TX);
	cb->chain = chain;
	return cb;
}

static void
tx_reclaim(rdata_t *rd)
{
	udi_nic_tx_cb_t *done = NULL;
	udi_ubit8_t *c;
	udi_ubit32_t i;

	while (rd->up) {
		c = RINGS(rd) + TX_COMP + rd->tx_comp * DESC_SIZE;
		barrier(rd, PG_RINGS);
		if (c[COMP_GEN_BYTE] >> COMP_GEN_SHIFT != rd->tx_comp_gen)
			break;
		barrier(rd, PG_RINGS);
		i = le32(c + COMP_INDEX) & COMP_INDEX_MASK;
		if (i >= N_TX || (i + N_TX - rd->tx_cons) % N_TX >=
		    (udi_ubit32_t)(rd->tx_prod + N_TX - rd->tx_cons) % N_TX) {
			udi_debug_printf("udi_vmxnet3: completion of idle "
					 "transmit descriptor %u\n", (unsigned)i);
			request(rd, REQ_RESET);
			break;
		}
		if (++rd->tx_comp == N_TX) {
			rd->tx_comp = 0;
			rd->tx_comp_gen ^= 1;
		}
		do {			/* it stands for the ones before, too */
			done = tx_take(rd, done);
			rd->tx_packets++;
		} while (rd->tx_cons != (i + 1) % N_TX);
	}
	tx_return(rd, done);
}

static void
tx_start(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb, *bad = NULL;
	udi_ubit16_t i, next;
	udi_ubit8_t *d;
	udi_size_t len;

	while (rd->up && rd->link_up && (cb = rd->txq_head) != NULL) {
		i = rd->tx_prod;
		next = (udi_ubit16_t)((i + 1) % N_TX);
		if (next == rd->tx_cons)
			break;
		rd->txq_head = cb->chain;
		if (rd->txq_head == NULL)
			rd->txq_tail = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (len < MIN_FRAME || len > MAX_TX_FRAME) {
			rd->tx_discards++;
			cb->chain = bad;
			bad = cb;
			continue;
		}
		cb->chain = NULL;
		udi_buf_read(cb->tx_buf, 0, len, buf_va(rd, PG_TX, i));
		barrier(rd, PG_TX + i / 2);
		d = RINGS(rd) + TX_RING + i * DESC_SIZE;
		put_addr(d, buf_bus(rd, PG_TX, i));
		put32(d + TXD_FLAGS, TXD_EOP | TXD_CQ);
		d[TXD_LEN] = (udi_ubit8_t)(len & 0xFF);
		/* The device may look at any time. The byte with the
		 * generation goes last and makes the descriptor valid. */
		barrier(rd, PG_RINGS);
		d[TXD_GEN_BYTE] = (udi_ubit8_t)(len >> 8 |
				  (unsigned)rd->tx_gen << TXD_GEN_SHIFT);
		rd->tx_cb[i] = cb;
		rd->tx_prod = next;
		if (next == 0)
			rd->tx_gen ^= 1;
	}
	bell(rd);
	tx_return(rd, bad);
}

/* Frames that the device had when it was stopped. */
static void
tx_ring_drop(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL;

	while (rd->tx_cons != rd->tx_prod) {
		head = tx_take(rd, head);
		rd->tx_discards++;
	}
	tx_return(rd, head);
}

/* Frames that never got that far. */
static void
tx_queue_drop(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = rd->txq_head, *t;

	rd->txq_head = rd->txq_tail = NULL;
	for (t = head; t != NULL; t = t->chain)
		rd->tx_discards++;
	tx_return(rd, head);
}

static void
nd_tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->enabled) {
		tx_return(rd, cb);	/* the NSR hands them back */
		return;
	}
	if (rd->txq_tail != NULL)
		rd->txq_tail->chain = cb;
	else
		rd->txq_head = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->txq_tail = cb;
	tx_reclaim(rd);
	tx_start(rd);
}

/* ---- receive ------------------------------------------------------------ */

/*
 * Descriptor i has completed. Each completion gives the device the descriptor
 * that the driver has held longest. Its buffer and length never change, and
 * its generation bit alternates, so one byte does it. Normally i is rx_next.
 * If the device has skipped some, they are given back as well.
 */
static void
rx_consume(rdata_t *rd, udi_ubit16_t i)
{
	udi_ubit16_t end = (udi_ubit16_t)((i + 1) % N_RX);

	barrier(rd, PG_RX + i / 2);
	do {
		RINGS(rd)[RX_RING + rd->rx_fill * DESC_SIZE + RXD_GEN_BYTE] ^=
			RXD_GEN;
		rd->rx_fill = (udi_ubit16_t)((rd->rx_fill + 1) % N_RX);
		rd->rx_next = (udi_ubit16_t)((rd->rx_next + 1) % N_RX);
	} while (rd->rx_next != end);
	if (++rd->rx_comp == N_RX_COMP) {
		rd->rx_comp = 0;
		rd->rx_comp_gen ^= 1;
	}
	if (SHARED_VA(rd)[RX_QUEUE + RQ_USE_PROD])
		rd->rx_ring_bell = TRUE;
}

static udi_ubit8_t
addr_match(const rdata_t *rd, const udi_ubit8_t *a)
{
	int i, same = 0, ones = 0;

	for (i = 0; i < 6; i++) {
		same += a[i] == rd->mac[i];
		ones += a[i] == 0xFF;
	}
	return ones == 6 ? UDI_NIC_RX_BROADCAST : same == 6 ? UDI_NIC_RX_EXACT :
	       (a[0] & 1) ? UDI_NIC_RX_HASH : UDI_NIC_RX_UNKNOWN;
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = addr_match(rd, buf_va(rd, PG_RX, rd->rx_cur));
	rd->rx_busy = FALSE;
	/* The device has not been stopped meanwhile: that waits for rx_busy. */
	rx_consume(rd, rd->rx_cur);
	if (rd->enabled) {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	} else {
		cb->chain = rd->rx_head;	/* for the next enable */
		rd->rx_head = cb;
		if (rd->rx_tail == NULL)
			rd->rx_tail = cb;
	}
	if (rd->up)
		rx_kick(rd);
	else
		sched(rd);
}

/* Start to deliver the next frame, if there are one and a place for it. */
static void
rx_kick(rdata_t *rd)
{
	udi_nic_rx_cb_t *cb;
	udi_ubit8_t *c;
	udi_ubit32_t w, len;
	udi_ubit16_t i;

	while (rd->up && !rd->rx_busy) {
		c = RINGS(rd) + RX_COMP + rd->rx_comp * DESC_SIZE;
		barrier(rd, PG_RINGS);
		if (c[COMP_GEN_BYTE] >> COMP_GEN_SHIFT != rd->rx_comp_gen)
			break;
		barrier(rd, PG_RINGS);
		w = le32(c + COMP_INDEX);
		i = (udi_ubit16_t)(w & COMP_INDEX_MASK);
		if (i >= N_RX || i == rd->rx_fill || RXC_RING(w) != 0) {
			udi_debug_printf("udi_vmxnet3: completion of idle "
					 "receive descriptor %u, ring %u\n",
					 (unsigned)i, (unsigned)RXC_RING(w));
			request(rd, REQ_RESET);
			return;
		}
		w = (w & (RXC_SOP | RXC_EOP)) ^ (RXC_SOP | RXC_EOP);
		len = le32(c + RXC_LEN);
		w |= len & RXC_ERROR;
		len &= RXC_LEN_MASK;
		if (w != 0 || len < MIN_FRAME || len > MAX_RX_FRAME) {
			/* a bad one, or larger than any we asked for */
			rd->rx_errors++;
			rx_consume(rd, i);
			continue;
		}
		if ((cb = rd->rx_head) == NULL)
			break;			/* nd_rx_rdy() goes on */
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		rd->rx_busy = TRUE;
		rd->rx_cur = i;
		barrier(rd, PG_RX + i / 2);
		/* This may call back at once and come here again. */
		udi_buf_write(rx_copied, UDI_GCB(cb), buf_va(rd, PG_RX, i), len,
			      cb->rx_buf, 0, cb->rx_buf != NULL ?
			      cb->rx_buf->buf_size : 0, rd->path);
		return;
	}
	bell(rd);
}

static void
nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->rx_tail != NULL)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->rx_tail = cb;
	rx_kick(rd);
}

/* ---- interrupts and the timer ------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
look(rdata_t *rd)
{
	if (!rd->up)
		return;			/* a start unmasks */
	rd->unmask = TRUE;
	tx_reclaim(rd);
	tx_start(rd);
	rx_kick(rd);
	bell(rd);
	barrier(rd, PG_SHARED);
	if (rd->up && le32(SHARED_VA(rd) + DS_EVENTS) != 0)
		request(rd, REQ_EVENT);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	look(rd);
}

/* Twice a second: find a transmitter that stands still, and what an interrupt
 * should have told us. */
static void
tick(void *context, udi_ubit32_t missed)
{
	rdata_t *rd = context;

	(void)missed;
	if (!rd->up) {
		if (rd->enabled && rd->op == OP_NONE &&
		    ++rd->retry_ticks >= RETRY_TICKS) {
			rd->retry_ticks = 0;
			request(rd, REQ_RESET);
		}
		return;
	}
	look(rd);
	if (!rd->up || rd->tx_cons == rd->tx_prod ||
	    rd->tx_cons != rd->tx_cons_seen)
		rd->tx_stall = 0;
	else if (++rd->tx_stall >= TX_STALL_TICKS) {
		udi_debug_printf("udi_vmxnet3: transmit timeout\n");
		request(rd, REQ_RESET);
	}
	rd->tx_cons_seen = rd->tx_cons;
}

/* ---- bus bind, in the order of the functions ---------------------------- */

/* The management agent unbinds next, which releases everything. */
static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("udi_vmxnet3: bind failed: %s\n", why);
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
	rd->ctl_pio = rd->bell_pio = rd->intr_pio = UDI_NULL_PIO_HANDLE;
	rd->tx_ch = rd->rx_ch = rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_pio(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (rd->bell_pio == UDI_NULL_PIO_HANDLE) {
		rd->bell_pio = h;
		udi_pio_map(got_pio, gcb, UDI_PCI_BAR_1, 0, REG_SIZE, ctl_list,
			    NELEM(ctl_list), UDI_PIO_LITTLE_ENDIAN |
			    UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	if (rd->ctl_pio == UDI_NULL_PIO_HANDLE) {
		rd->ctl_pio = h;
		udi_pio_map(got_pio, gcb, UDI_PCI_BAR_1, 0, REG_SIZE, intr_list,
			    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN |
			    UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	rd->intr_pio = h;
	bind_pages(rd);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	if (rd->ctl_mem == NULL) {
		rd->ctl_mem = mem;
		udi_mem_alloc(got_mem, gcb, BM_WORDS * 4, UDI_MEM_MOVABLE);
		return;
	}
	rd->bell_mem = mem;
	udi_pio_map(got_pio, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, bell_list,
		    NELEM(bell_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->ctl_gcb == NULL)
		rd->ctl_gcb = new_cb;
	else if (rd->bell_gcb == NULL)
		rd->bell_gcb = new_cb;
	else if (rd->tick_gcb == NULL)
		rd->tick_gcb = new_cb;
	else {
		rd->misc_gcb = new_cb;
		udi_buf_path_alloc(got_path, gcb);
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
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	page_t *p = &rd->pg[rd->n_pages];

	(void)gap;
	(void)must_swap;			/* all of it is written in bytes */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE) {
		udi_dma_free(h);
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->va = mem;
	p->dmah = h;
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->n_pages < N_PAGES) {
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
		return;
	}
	rd->running = TRUE;
	op_start(rd, OP_PROBE);		/* bind_intr() or bind_fail() */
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
			  UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
}

static void
bind_pages(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, RING_ALIGN_BITS }
	};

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
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->intr_pio;
	rd->intr_pio = UDI_NULL_PIO_HANDLE;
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
bind_intr(rdata_t *rd)
{
	udi_channel_spawn(got_intr_channel, rd->bus_gcb, rd->bus_gcb->channel, 0,
			  OPS_INTR, rd);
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
	t.seconds = 0;
	t.nanoseconds = TICK_NS;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->tick_on = TRUE;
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
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- bus unbind --------------------------------------------------------- */

static void
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	leave_bus(rd);
}

/* Called until nothing is under way any more, then after OP_OFF. */
static void
teardown(rdata_t *rd)
{
	if (rd->op != OP_NONE || rd->bell_busy || rd->rx_busy || rd->status_busy ||
	    rd->unbind_cb != NULL)
		return;
	if (rd->running) {
		op_start(rd, OP_OFF);
		return;
	}
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->misc_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

static void
free_cbs(rdata_t *rd)
{
	udi_nic_rx_cb_t *r;
	udi_nic_tx_cb_t *t;

	while ((r = rd->rx_head) != NULL) {
		rd->rx_head = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = NULL;
	while ((t = rd->tx_idle) != NULL) {
		rd->tx_idle = t->chain;
		if (t->tx_buf != NULL)
			udi_buf_free(t->tx_buf);
		udi_cb_free(UDI_GCB(t));
	}
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind_mgmt;

	while (rd->n_pages > 0)
		udi_dma_free(rd->pg[--rd->n_pages].dmah);
	free_cbs(rd);
	/* A region's end destroys its bind channels only. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->bell_pio);
	udi_pio_unmap(rd->ctl_pio);
	udi_pio_unmap(rd->intr_pio);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->ctl_mem != NULL)
		udi_mem_free(rd->ctl_mem);
	if (rd->bell_mem != NULL)
		udi_mem_free(rd->bell_mem);
	if (rd->ctl_gcb != NULL)
		udi_cb_free(rd->ctl_gcb);
	if (rd->bell_gcb != NULL)
		udi_cb_free(rd->bell_gcb);
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->misc_gcb != NULL)
		udi_cb_free(rd->misc_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind_mgmt = NULL;
	udi_debug_printf("udi_vmxnet3: unbound: %u sent, %u received, %u dropped, "
			 "%u bad, %u interrupts, %u resets\n",
			 (unsigned)rd->tx_packets, (unsigned)rd->rx_packets,
			 (unsigned)rd->tx_discards, (unsigned)rd->rx_errors,
			 (unsigned)rd->n_intr, (unsigned)rd->n_resets);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- NIC control -------------------------------------------------------- */

static void
got_status_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *cb = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled) {
		udi_cb_free(new_cb);
		sched(rd);		/* an unbind may have waited */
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
	udi_cb_alloc(got_status_cb, rd->misc_gcb, CB_STATUS, rd->ctrl_ch);
}

static void
got_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb = UDI_MCB(gcb, udi_nic_bind_cb_t);

	t->tx_buf = NULL;
	t->chain = rd->tx_idle;
	rd->tx_idle = t;
	if (++rd->n_tx_cbs < N_TX_CBS) {
		udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_ch);
		return;
	}
	cb->media_type = UDI_NIC_GIGETHER;	/* nominal */
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;
	cb->max_perfect_multicast = MAX_MCAST;
	cb->max_total_multicast = MAX_MCAST;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
got_rx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->rx_ch = channel;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_ch);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->tx_ch = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, rd->rx_spawn, OPS_RX,
			  rd);
}

static void
nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_spawn, udi_index_t rx_spawn)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->running || rd->nsr_bound || rd->unbind_mgmt != NULL) {
		udi_nsr_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->nsr_bound = TRUE;
	rd->ctrl_ch = UDI_GCB(cb)->channel;
	rd->rx_spawn = rx_spawn;
	udi_channel_spawn(got_tx_channel, UDI_GCB(cb), rd->ctrl_ch, tx_spawn, OPS_TX,
			  rd);
}

static void
stop(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;

	rd->enabled = rd->up = rd->link_up = FALSE;
	rd->want_stop = TRUE;
	if (cb != NULL) {
		rd->enable_cb = NULL;
		udi_nsr_enable_ack(cb, UDI_STAT_ABORTED);
	}
	sched(rd);
}

/* The device is stopped. Free the control blocks that both sides have given
 * us and let the NSR go. */
static void
nsr_gone(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->unbind_cb;

	if (rd->bell_busy || rd->rx_busy || rd->status_busy)
		return;
	free_cbs(rd);
	/* Close our ends of the channels that we spawned, while the NSR's
	 * regions are still there to close theirs. */
	udi_channel_close(rd->tx_ch);
	udi_channel_close(rd->rx_ch);
	rd->tx_ch = rd->rx_ch = UDI_NULL_CHANNEL;
	rd->unbind_cb = NULL;
	rd->nsr_bound = FALSE;
	rd->promisc = rd->allmulti = FALSE;
	rd->n_mcast = 0;
	udi_memcpy(rd->mac, rd->perm_mac, 6);
	udi_nsr_unbind_ack(cb, UDI_OK);
	sched(rd);
}

static void
nd_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->unbind_cb = cb;
	stop(rd);
}

static void
nd_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->enabled) {
		udi_nsr_enable_ack(cb, UDI_OK);
		return;
	}
	rd->enable_cb = cb;
	sched(rd);
}

static void
nd_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));	/* this request has no answer */
	stop(rd);
}

static void
got_mac_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

/* ADD_MULTI and DEL_MULTI: the addresses from index `indicator' on are the
 * whole new set. The table goes straight to shared memory. */
static udi_status_t
set_mcast(rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_ubit8_t a[6];
	udi_size_t n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0, i;

	if (cb->indicator > n)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->n_mcast = 0;
	for (i = cb->indicator; i < n && rd->n_mcast <= MAX_MCAST; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		if (!(a[0] & 1))
			continue;		/* not a group address */
		if (rd->n_mcast < MAX_MCAST)
			udi_memcpy(SHARED_VA(rd) + MCAST + 6 * rd->n_mcast, a, 6);
		rd->n_mcast++;
	}
	return UDI_OK;
}

static udi_status_t
set_mac(rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_ubit8_t a[6];

	if (cb->data_buf == NULL || cb->data_buf->buf_size < 6)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_buf_read(cb->data_buf, 0, 6, a);
	if ((a[0] & 1) || (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) == 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_memcpy(rd->mac, a, 6);
	return UDI_OK;
}

static void
nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = set_mcast(rd, cb);
		break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_SET_CURR_MAC:
		st = set_mac(rd, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(got_mac_buf, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->perm_mac, 6, cb->data_buf, 0,
			      cb->data_buf != NULL ? cb->data_buf->buf_size : 0,
			      rd->path);
		return;
	case UDI_NIC_HW_RESET:
		udi_nsr_ctrl_ack(cb, UDI_OK);
		if (rd->enabled)
			request(rd, REQ_RESET);
		return;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	udi_nsr_ctrl_ack(cb, st);
	/* also while an enable request runs, which may be past the filters */
	if (st == UDI_OK)
		request(rd, REQ_FILTER);
}

/* Our counters, and the device's from the queue descriptors. */
static void
info_answer(rdata_t *rd)
{
	udi_nic_info_cb_t *cb = rd->info_cb;
	udi_ubit32_t tx_errors = dev_tx_errors(rd), rx_nobuf = dev_rx_nobuf(rd);

	rd->info_cb = NULL;
	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = TRUE;
	cb->link_mbps = rd->link_up ? rd->link_mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = tx_errors - rd->base_tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = 0;
	cb->tx_underrun = 0;
	cb->rx_overrun = rx_nobuf - rd->base_rx_nobuf;
	cb->collisions = 0;
	if (rd->info_reset) {
		rd->tx_packets = rd->rx_packets = 0;
		rd->tx_discards = rd->rx_errors = 0;
		rd->base_tx_errors = tx_errors;
		rd->base_rx_nobuf = rx_nobuf;
	}
	udi_nsr_info_ack(cb);
}

static void
nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->info_cb != NULL)
		info_answer(rd);	/* that one gets the older numbers */
	rd->info_cb = cb;
	rd->info_reset = reset_statistics;
	sched(rd);
	/* While an operation runs, it is answered after that. */
}

/* ---- management --------------------------------------------------------- */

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
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "if_num");
		UDI_ATTR32_SET(a[0].attr_value, 0);
		a[0].attr_length = sizeof (udi_ubit32_t);
		a[0].attr_type = UDI_ATTR_UBIT32;
		set_string(&a[1], "if_media", "eth");
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->perm_mac[i] >> 4];
			id[2 * i + 1] = hex[rd->perm_mac[i] & 15];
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
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL ||
	    rd->unbind_mgmt != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->tick_on)
		udi_timer_cancel(rd->tick_gcb);
	rd->tick_on = FALSE;
	rd->unbind_mgmt = cb;
	rd->enabled = rd->up = FALSE;
	sched(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	channel_event_ind, intr_event_ind
};
static udi_nd_ctrl_ops_t ctrl_ops = {
	channel_event_ind, nd_bind_req, nd_unbind_req, nd_enable_req,
	nd_disable_req, nd_ctrl_req, nd_info_req
};
static udi_nd_tx_ops_t tx_ops = {
	channel_event_ind, nd_tx_req, nd_tx_req
};
static udi_nd_rx_ops_t rx_ops = {
	channel_event_ind, nd_rx_rdy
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
