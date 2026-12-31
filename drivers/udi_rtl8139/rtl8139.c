/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_rtl8139/rtl8139.c -- UDI driver for the RealTek RTL8139 family
 * of Fast Ethernet controllers, a udi_nic provider. One region, strict C90.
 * Hardware references, tests and limits are in PROVENANCE.md.
 *
 * Registers are reached through one PIO trans list that interprets a small
 * script, so a whole sequence is a single udi_pio_trans. Three engines run
 * scripts independently: control, transmit and receive.
 *
 * The control engine moves the chip towards what is wanted (ctrl_sched).
 * "up" says that the transmit and receive flows may run. Before the chip is
 * reset, "up" is cleared and both flows finish what they have started, so
 * nothing looks at a ring that is being set up again.
 *
 * Receive: the chip writes frames one after the other into a 16 KiB ring,
 * across its end if need be. The mode that writes past the end instead is
 * not used: the chip's limit there is its longest frame, which is more than
 * the 1.5 KiB usually set aside. A frame is copied to the client's buffer in
 * one or two parts. The headers in the ring are checked, as everything after
 * a wrong length would be misread. The receiver is then started afresh.
 *
 * Transmit: four descriptors, each with its own buffer, used in turn. The
 * chip reports in registers, not in memory, which ones are done.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>
#include "rtl8139_hw.h"

/* ---- indices, as in udiprops.txt ------------------------------------------ */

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
#define CB_NIC_STATUS	5
#define CB_NIC_TX	6
#define CB_GCB		7
#define CB_NIC_CTRL	8

/* ---- sizes ---------------------------------------------------------------- */

#define RX_RING		16384U		/* with RCR_RBLEN_16K */
#define RX_RING_MEM	(RX_RING + 16)	/* what the data sheet asks for */
#define TX_SLOTS	4U
#define TX_SLOT_SIZE	2048U
#define TX_CBS		16
#define RX_CBS		16
#define MIN_FRAME	14
#define PAD_FRAME	60U	/* the chip does not pad short frames */
#define MAX_FRAME	1514
#define FCS		4U
#define VLAN		4U
#define MAX_MCAST	128
#define EVENT_CBS	4

#define TICK_MS		500
#define STALL_TICKS	4	/* without progress in transmit or receive */
#define RESET_MS	100

#define INT_USED	(INT_ROK | INT_RER | INT_TOK | INT_TER | INT_RXOVW | \
			 INT_PUN | INT_FOVW | INT_SERR)
#define TCR_USED	(TCR_IFG96 | TCR_MXDMA_1K)
/* Not the threshold "whole frames": then a frame longer than the 2 KiB FIFO
 * would block the receiver. */
#define RCR_USED	(RCR_RXFTH_1K | RCR_RBLEN_16K | RCR_MXDMA | RCR_AB | \
			 RCR_AM | RCR_APM)
/* The threshold and a DMA burst together must fit into the 2 KiB FIFO. */
#define ERTXTH_FIRST	8	/* 256 bytes */
#define ERTXTH_MAX	32	/* 1024 bytes */

/* ---- scripts --------------------------------------------------------------
 * mem[0] is the byte offset of the next entry. Entries are three words:
 * operation, register, value. A read replaces the value. */

enum { S_END, S_W8, S_W16, S_W32, S_R8, S_R16, S_R32, S_CLEAR8 };

#define S_MAX		24
#define S_WORDS		(1 + 3 * S_MAX)
#define S_BYTES		(4 * S_WORDS)

#define R_DONE		0
#define R_AGAIN		1	/* S_CLEAR8: a bit is still set */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LOAD(rd, ra)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define SAVE(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define DEC(r)		ADD(r, 0xFFFF)		/* sign extended: -1 */
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IF_ZERO(r, n)	SKIPNZ(r), BR(n)
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* R7: next entry, R6: address in mem, R0: operation, R1: register, R2: value */
static udi_pio_trans_t script_list[] = {
	IMM(R6, 0), LOAD(R7, R6),
	LABEL(1),
	MOV(R6, R7), LOAD(R0, R6),
	ADD(R6, 4), LOAD(R1, R6),
	ADD(R6, 4), LOAD(R2, R6),
	ADD(R7, 12),
	IF_ZERO(R0, 10),
	DEC(R0), IF_ZERO(R0, 11),
	DEC(R0), IF_ZERO(R0, 12),
	DEC(R0), IF_ZERO(R0, 13),
	DEC(R0), IF_ZERO(R0, 14),
	DEC(R0), IF_ZERO(R0, 15),
	DEC(R0), IF_ZERO(R0, 16),
	/* S_CLEAR8 */
	IMM(R3, 0), { UDI_PIO_IN_IND + R3, B1, R1 },
	{ UDI_PIO_AND + R3, B4, R2 },
	IF_ZERO(R3, 1),
	ADD(R7, 0x10000 - 12), IMM(R6, 0), SAVE(R6, R7),	/* resume here */
	ENDI(R_AGAIN),
	LABEL(11), { UDI_PIO_OUT_IND + R2, B1, R1 }, BR(1),
	LABEL(12), { UDI_PIO_OUT_IND + R2, B2, R1 }, BR(1),
	LABEL(13), { UDI_PIO_OUT_IND + R2, B4, R1 }, BR(1),
	LABEL(14), IMM(R2, 0), { UDI_PIO_IN_IND + R2, B1, R1 }, BR(17),
	LABEL(15), IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, BR(17),
	LABEL(16), { UDI_PIO_IN_IND + R2, B4, R1 },
	LABEL(17), SAVE(R6, R2), BR(1),
	LABEL(10), ENDI(R_DONE)
};

/* Interrupt preprocessing: acknowledge what is pending and enabled. If that is
 * nothing, another device on the line wants attention. An interrupt mask of
 * all ones means that the chip does not answer. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, RTL_ISR },
	IMM(R1, 0), { UDI_PIO_IN + UDI_PIO_DIRECT + R1, B2, RTL_IMR },
	{ UDI_PIO_AND + R0, B2, R1 },
	{ UDI_PIO_ADD_IMM + R1, B2, 1 },
	{ UDI_PIO_CSKIP + R1, B2, UDI_PIO_NZ }, BR(9),
	{ UDI_PIO_CSKIP + R0, B2, UDI_PIO_NZ }, BR(9),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B2, RTL_ISR },
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ---------------------------------------------------------------- */

struct rdata;
typedef void done_t(struct rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* the environment's while busy */
	udi_ubit8_t	n;
	udi_boolean_t	busy;
	udi_ubit16_t	patience;	/* ms left for S_CLEAR8 */
	done_t		*done;
} eng_t;

typedef struct {
	udi_dma_handle_t dmah;
	udi_ubit8_t	*va;		/* NULL: not allocated */
	udi_ubit32_t	bus;
} dma_t;

enum { ENG_CTRL, ENG_TX, ENG_RX, ENGINES };
enum { DMA_RX, DMA_TX, DMAS };
/* what the control engine runs */
enum { OP_NONE, OP_PROBE, OP_START, OP_STOP, OP_LINK };

typedef struct rdata {
	udi_init_context_t init_context;

	/* bind and unbind */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* the bus bind cb */
	udi_mgmt_cb_t	*unbind;
	udi_cb_t	*tick_gcb, *misc_gcb;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs, n_gcbs, n_mems;
	udi_boolean_t	running;		/* bound to the bus */
	eng_t		eng[ENGINES];
	dma_t		dma[DMAS];

	/* the chip */
	udi_ubit8_t	mac[6];
	int		op;
	udi_ubit8_t	val[8];		/* script entries that hold answers */
	udi_boolean_t	started;	/* it may do DMA */
	udi_boolean_t	up;
	udi_boolean_t	restart;	/* wanted, after an error */
	udi_boolean_t	dead;		/* a reset failed */
	udi_boolean_t	link_check;
	udi_boolean_t	link_up, link_full;
	udi_ubit32_t	link_mbps;

	/* the client */
	udi_channel_t	nic_channel, tx_channel, rx_channel;
	udi_index_t	rx_idx;
	udi_ubit8_t	n_tx_cbs;
	udi_boolean_t	nic_bound, enabled;
	udi_nic_cb_t	*enable_cb, *nic_unbind;
	udi_nic_ctrl_cb_t *ctrl_wait;	/* not answered, oldest first */
	udi_boolean_t	status_busy, link_told;
	udi_boolean_t	promisc, allmulti, mc_all;
	udi_ubit32_t	mar[2];

	/* transmit. prod and cons count frames; the slot is the count % 4 */
	udi_nic_tx_cb_t	*tx_free;		/* ours, not with the client */
	udi_nic_tx_cb_t	*txq_head, *txq_tail;	/* waiting for a slot */
	udi_nic_tx_cb_t	*tx_cb[TX_SLOTS];
	udi_ubit32_t	tx_prod, tx_cons, tx_cons_seen;
	udi_ubit8_t	tx_polled;		/* slots that the script reads */
	udi_boolean_t	tx_again;
	udi_ubit8_t	tx_stall;
	udi_ubit8_t	ertxth;

	/* receive */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	udi_boolean_t	rx_busy, rx_again;
	udi_boolean_t	rx_restart;	/* set the ring up again */
	udi_boolean_t	rcr_dirty, mar_dirty;
	udi_boolean_t	rx_used;	/* frames taken since CAPR was written */
	udi_boolean_t	rx_ovw;		/* may have to be told to go on */
	udi_boolean_t	rx_partial;	/* the next frame is not complete */
	udi_boolean_t	rx_filter;	/* the script sets the filter */
	udi_ubit8_t	rx_stall;
	udi_ubit32_t	rx_cur, rx_avail;	/* bytes */
	udi_ubit32_t	rx_len, rx_first;	/* the frame being copied */

	/* counters */
	udi_ubit32_t	tx_packets, tx_errors, tx_discards, tx_underruns;
	udi_ubit32_t	rx_packets, rx_errors, rx_missed, rx_overruns;
	udi_ubit32_t	n_wraps, n_rx_restarts, n_restarts, n_intr;
} rdata_t;

/* UDI guarantees no more than this for region data. */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];

static void ctrl_sched(rdata_t *rd);
static void ctrl_answer(rdata_t *rd);
static void probed(rdata_t *rd, udi_status_t st);
static void link_report(rdata_t *rd);
static void rx_kick(rdata_t *rd);
static void rx_poll(rdata_t *rd);
static void rx_next(rdata_t *rd);
static void tx_run(rdata_t *rd);
static void nic_unbound(rdata_t *rd);
static void teardown(rdata_t *rd);

/* ---- running scripts ------------------------------------------------------ */

/* Add an entry and return its number, for s_val(). */
static udi_ubit8_t
s_op(eng_t *e, udi_ubit32_t op, udi_ubit32_t reg, udi_ubit32_t val)
{
	udi_ubit32_t *w = e->mem + 1 + 3 * e->n;

	udi_assert(!e->busy && e->n < S_MAX);
	w[0] = op;
	w[1] = reg;
	w[2] = val;
	return e->n++;
}

static udi_ubit32_t
s_val(const eng_t *e, udi_ubit8_t entry)
{
	return e->mem[1 + 3 * entry + 2];
}

static void s_ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		  udi_ubit16_t result);

static void
s_go(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	eng_t *e = rd->eng;

	while (e->gcb != gcb)
		e++;
	udi_pio_trans(s_ran, gcb, rd->regs, 0, NULL, e->mem);
}

static void
s_ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	eng_t *e = rd->eng;
	udi_time_t t;

	(void)buf;
	while (e->gcb != gcb)
		e++;
	if (st == UDI_OK && result == R_AGAIN) {
		if (e->patience > 0) {
			e->patience--;
			t.seconds = 0;
			t.nanoseconds = 1000000;
			udi_timer_start(s_go, gcb, t);
			return;
		}
		st = UDI_STAT_TIMEOUT;
	}
	e->busy = FALSE;
	e->n = 0;
	e->done(rd, st);
}

static void
s_run(eng_t *e, udi_ubit16_t patience, done_t *done)
{
	(void)s_op(e, S_END, 0, 0);
	e->mem[0] = 4;
	e->patience = patience;
	e->busy = TRUE;
	e->done = done;
	s_go(e->gcb);
}

/* ---- the control engine --------------------------------------------------- */

static udi_boolean_t
flows_idle(const rdata_t *rd)
{
	return !rd->eng[ENG_TX].busy && !rd->rx_busy && !rd->status_busy;
}

static udi_ubit32_t
rcr(const rdata_t *rd)
{
	return RCR_USED | (rd->promisc ? RCR_AAP : 0);
}

static void
s_mar(const rdata_t *rd, eng_t *e)
{
	udi_boolean_t all = rd->promisc || rd->allmulti || rd->mc_all;

	(void)s_op(e, S_W32, RTL_MAR0, all ? 0xFFFFFFFFUL : rd->mar[0]);
	(void)s_op(e, S_W32, RTL_MAR4, all ? 0xFFFFFFFFUL : rd->mar[1]);
}

/* Start the receiver at the beginning of the ring. RealTek's chip starts there
 * when RE is set, QEMU's when RCR is written. */
static void
s_receiver(rdata_t *rd, eng_t *e)
{
	(void)s_op(e, S_W8, RTL_CR, CR_TE);
	(void)s_op(e, S_W32, RTL_RBSTART, rd->dma[DMA_RX].bus);
	(void)s_op(e, S_W16, RTL_CAPR, 0x10000UL - 16);
	(void)s_op(e, S_W8, RTL_CR, CR_TE | CR_RE);
	(void)s_op(e, S_W32, RTL_RCR, rcr(rd));
	rd->rx_cur = 0;
	rd->rx_used = rd->rx_ovw = rd->rx_partial = rd->rcr_dirty = rd->rx_restart = FALSE;
	rd->rx_stall = 0;
}

static void
s_reset(eng_t *e)
{
	(void)s_op(e, S_W16, RTL_IMR, 0);
	(void)s_op(e, S_W8, RTL_CR, CR_RST);
	(void)s_op(e, S_CLEAR8, RTL_CR, CR_RST);
}

static void
s_link(rdata_t *rd, eng_t *e)
{
	rd->val[0] = s_op(e, S_R8, RTL_MSR, 0);
	rd->val[1] = s_op(e, S_R16, RTL_BMCR, 0);
	rd->val[2] = s_op(e, S_R16, RTL_ANAR, 0);
	rd->val[3] = s_op(e, S_R16, RTL_ANLPAR, 0);
	rd->val[4] = s_op(e, S_R32, RTL_MPC, 0);
	(void)s_op(e, S_W32, RTL_MPC, 0);
}

static void
link_eval(rdata_t *rd, const eng_t *e)
{
	udi_ubit32_t msr = s_val(e, rd->val[0]), common;
	udi_boolean_t up = (msr & MSR_LINKB) == 0;

	rd->rx_missed += s_val(e, rd->val[4]) & 0xFFFFFFUL;
	rd->link_mbps = (msr & MSR_SPEED_10) ? 10 : 100;
	if (s_val(e, rd->val[1]) & BMCR_ANE) {
		common = s_val(e, rd->val[2]) & s_val(e, rd->val[3]);
		rd->link_full = (common & AN_100_FD) != 0 ||
				(common & (AN_100_HD | AN_10_FD)) == AN_10_FD;
	} else
		rd->link_full = (s_val(e, rd->val[1]) & BMCR_FD) != 0;
	if (up != rd->link_up) {
		if (up)
			udi_debug_printf("udi_rtl8139: link up, %d Mb/s %s duplex\n",
					 (int)rd->link_mbps,
					 rd->link_full ? "full" : "half");
		else
			udi_debug_printf("udi_rtl8139: link down\n");
	}
	rd->link_up = up;
}

static void
tx_give_back(rdata_t *rd, udi_nic_tx_cb_t *head, udi_nic_tx_cb_t *tail)
{
	if (head == NULL)
		return;
	if (rd->enabled && rd->enable_cb == NULL) {
		tail->chain = NULL;
		udi_nsr_tx_rdy(head);
	} else {
		tail->chain = rd->tx_free;
		rd->tx_free = head;
	}
}

/* The chip has been reset: nothing will be sent from the slots. Frames that
 * still wait for a slot stay, unless the interface went down too. */
static void
tx_drop(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb;

	for (; rd->tx_cons != rd->tx_prod; rd->tx_cons++) {
		cb = rd->tx_cb[rd->tx_cons % TX_SLOTS];
		rd->tx_discards++;
		tx_give_back(rd, cb, cb);
	}
	rd->tx_cons = rd->tx_prod = 0;		/* the chip starts at slot 0 */
	rd->tx_cons_seen = 0;
	rd->tx_stall = 0;
	while ((!rd->enabled || rd->dead) && (cb = rd->txq_head) != NULL) {
		rd->txq_head = cb->chain;
		rd->tx_discards++;
		tx_give_back(rd, cb, cb);
	}
	if (rd->txq_head == NULL)
		rd->txq_tail = NULL;
}

static void
op_done(rdata_t *rd, udi_status_t st)
{
	eng_t *e = &rd->eng[ENG_CTRL];
	udi_nic_cb_t *cb;
	udi_nic_tx_cb_t *tx;
	int op = rd->op;

	rd->op = OP_NONE;
	switch (op) {
	case OP_PROBE:
		probed(rd, st);
		return;
	case OP_STOP:
		if (rd->restart)
			rd->n_restarts++;
		rd->restart = FALSE;
		rd->started = FALSE;
		if (st != UDI_OK) {
			udi_debug_printf("udi_rtl8139: reset failed\n");
			rd->dead = TRUE;
			rd->started = TRUE;	/* DMA may go on: see teardown */
		}
		tx_drop(rd);
		ctrl_answer(rd);
		break;
	case OP_START:
		if (st != UDI_OK) {
			udi_debug_printf("udi_rtl8139: start failed\n");
			rd->dead = TRUE;
			tx_drop(rd);
			ctrl_answer(rd);
			break;
		}
		cb = rd->enable_cb;
		rd->enable_cb = NULL;
		rd->up = TRUE;
		link_eval(rd, e);
		if (cb != NULL)
			udi_nsr_enable_ack(cb, UDI_OK);
		ctrl_answer(rd);
		if (rd->enabled && (tx = rd->tx_free) != NULL) {
			rd->tx_free = NULL;
			udi_nsr_tx_rdy(tx);
		}
		break;
	case OP_LINK:
		if (st != UDI_OK)
			rd->restart = TRUE;
		else if (rd->up)
			link_eval(rd, e);
		ctrl_answer(rd);
		break;
	default:
		break;
	}
	ctrl_sched(rd);
	if (rd->up) {
		tx_run(rd);
		rx_kick(rd);
	}
}

/* The interface does not come up, or goes down again. "up" goes at once: if the
 * client enables it again before the control engine is free, the chip must
 * still be started anew, as that is what answers the request. */
static void
end_enable(rdata_t *rd, udi_status_t st)
{
	udi_nic_cb_t *cb = rd->enable_cb;

	rd->enabled = rd->link_told = FALSE;
	rd->up = rd->link_up = FALSE;
	rd->enable_cb = NULL;
	if (cb != NULL)
		udi_nsr_enable_ack(cb, st);
	ctrl_answer(rd);
}

/*
 * Answer the control requests that wait for the chip once it has the filter
 * and any reset asked for is over. A chip that is off or has failed gets the
 * filter when it is started. Without a link no frame comes, and the filter is
 * set when the link is back.
 */
static void
ctrl_answer(rdata_t *rd)
{
	udi_nic_ctrl_cb_t *cb;

	if (rd->enabled && !rd->dead &&
	    (!rd->up || rd->restart ||
	     (rd->link_up && (rd->mar_dirty || rd->rcr_dirty || rd->rx_filter))))
		return;
	while ((cb = rd->ctrl_wait) != NULL) {
		rd->ctrl_wait = *(udi_nic_ctrl_cb_t **)UDI_GCB(cb)->scratch;
		udi_nsr_ctrl_ack(cb, rd->dead && cb->command == UDI_NIC_HW_RESET ?
				 UDI_STAT_HW_PROBLEM : UDI_OK);
	}
}

/*
 * Do the next thing that brings the chip to the wanted state. Called whenever
 * a wish changes or something ends.
 */
static void
ctrl_sched(rdata_t *rd)
{
	eng_t *e = &rd->eng[ENG_CTRL];
	int i;

	if (!rd->running || rd->op != OP_NONE)
		return;
	if (rd->up && (!rd->enabled || rd->restart)) {
		rd->up = FALSE;
		rd->link_up = FALSE;
	}
	link_report(rd);
	if (rd->op != OP_NONE)
		return;			/* its callback has been here already */
	if (rd->up) {
		if (rd->link_check) {
			rd->link_check = FALSE;
			rd->op = OP_LINK;
			s_link(rd, e);
			s_run(e, 0, op_done);
		}
		return;
	}
	if (!flows_idle(rd))
		return;			/* they call again */
	if (rd->started && !rd->dead) {
		rd->op = OP_STOP;
		s_reset(e);
		s_run(e, RESET_MS, op_done);
		return;
	}
	if (rd->enabled && !rd->dead) {
		rd->op = OP_START;
		rd->started = TRUE;
		rd->restart = rd->mar_dirty = FALSE;
		s_reset(e);
		for (i = 0; i < (int)TX_SLOTS; i++)
			(void)s_op(e, S_W32, RTL_TSAD(i), rd->dma[DMA_TX].bus +
				   (udi_ubit32_t)i * TX_SLOT_SIZE);
		s_mar(rd, e);
		s_receiver(rd, e);
		(void)s_op(e, S_W32, RTL_TCR, TCR_USED);
		s_link(rd, e);
		(void)s_op(e, S_W16, RTL_IMR, INT_USED);
		s_run(e, RESET_MS, op_done);
		return;
	}
	if (rd->enable_cb != NULL)
		end_enable(rd, UDI_STAT_HW_PROBLEM);
	if (rd->nic_unbind != NULL)
		nic_unbound(rd);
	if (rd->unbind != NULL && !rd->nic_bound)
		teardown(rd);
}

/* ---- link status ---------------------------------------------------------- */

static void
got_status_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled) {
		udi_cb_free(new_cb);
		ctrl_sched(rd);
		return;
	}
	rd->link_told = rd->link_up;
	s->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	ctrl_sched(rd);
	rx_kick(rd);
}

/* Clients take frames only between LINK_UP and LINK_DOWN. So a frame that is
 * being copied goes first. */
static void
link_report(rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy || rd->rx_busy ||
	    rd->link_told == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(got_status_cb, rd->misc_gcb, CB_NIC_STATUS, rd->nic_channel);
}

/* ---- transmit ------------------------------------------------------------- */

static void
tx_done(rdata_t *rd, udi_status_t st)
{
	const eng_t *e = &rd->eng[ENG_TX];
	udi_nic_tx_cb_t *cb, *head = NULL, *tail = NULL;
	udi_ubit32_t v;
	udi_ubit8_t i;

	if (st != UDI_OK)
		rd->restart = TRUE;
	for (i = 0; st == UDI_OK && i < rd->tx_polled; i++) {
		v = s_val(e, i);
		/* After an underrun the chip reads the frame again, sends it
		 * and does not set TOK. */
		if (!(v & (TSD_TOK | TSD_TABT)) &&
		    (v & (TSD_TUN | TSD_OWN)) != (TSD_TUN | TSD_OWN))
			break;
		if (v & TSD_TUN) {
			rd->tx_underruns++;
			if (rd->ertxth < ERTXTH_MAX)
				rd->ertxth *= 2;
		}
		if (v & (TSD_TABT | TSD_OWC))
			rd->tx_errors++;
		else
			rd->tx_packets++;
		if (v & TSD_TABT)
			rd->restart = TRUE;
		cb = rd->tx_cb[rd->tx_cons++ % TX_SLOTS];
		cb->chain = NULL;
		if (tail != NULL)
			tail->chain = cb;
		else
			head = cb;
		tail = cb;
	}
	tx_give_back(rd, head, tail);
	if (!rd->up || rd->restart)
		ctrl_sched(rd);
	else if (rd->tx_again || (head != NULL && rd->txq_head != NULL))
		tx_run(rd);
}

/* Look at the slots in use, fill the free ones and start them. */
static void
tx_run(rdata_t *rd)
{
	eng_t *e = &rd->eng[ENG_TX];
	udi_nic_tx_cb_t *cb;
	udi_ubit8_t *slot;
	udi_ubit32_t i, len;

	if (e->busy) {
		rd->tx_again = TRUE;
		return;
	}
	rd->tx_again = FALSE;
	if (!rd->up)
		return;
	for (i = rd->tx_cons; i != rd->tx_prod; i++)
		(void)s_op(e, S_R32, RTL_TSD(i % TX_SLOTS), 0);
	rd->tx_polled = e->n;
	while (rd->link_up && rd->tx_prod - rd->tx_cons < TX_SLOTS &&
	       (cb = rd->txq_head) != NULL) {
		if ((rd->txq_head = cb->chain) == NULL)
			rd->txq_tail = NULL;
		cb->chain = NULL;
		i = rd->tx_prod++ % TX_SLOTS;
		rd->tx_cb[i] = cb;
		slot = rd->dma[DMA_TX].va + i * TX_SLOT_SIZE;
		len = (udi_ubit32_t)cb->tx_buf->buf_size;
		udi_buf_read(cb->tx_buf, 0, len, slot);
		if (len < PAD_FRAME) {
			udi_memset(slot + len, 0, PAD_FRAME - len);
			len = PAD_FRAME;
		}
		(void)s_op(e, S_W32, RTL_TSD(i), len | TSD_ERTXTH(rd->ertxth));
	}
	if (e->n == 0)
		return;
	udi_dma_mem_barrier(rd->dma[DMA_TX].dmah);
	s_run(e, 0, tx_done);
}

static void
nd_tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;
	udi_size_t len;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (!rd->enabled || rd->dead || len < MIN_FRAME || len > MAX_FRAME) {
			/* A client that goes away returns blocks without data. */
			if (len != 0)
				rd->tx_discards++;
			tx_give_back(rd, cb, cb);
			continue;
		}
		if (rd->txq_tail != NULL)
			rd->txq_tail->chain = cb;
		else
			rd->txq_head = cb;
		rd->txq_tail = cb;
	}
	if (rd->txq_head != NULL)
		tx_run(rd);
}

/* ---- receive -------------------------------------------------------------- */

static void
rx_end(rdata_t *rd)
{
	rd->rx_busy = FALSE;
	ctrl_sched(rd);
}

static void
rx_polled(rdata_t *rd, udi_status_t st)
{
	const eng_t *e = &rd->eng[ENG_RX];

	rd->rx_filter = FALSE;
	if (st != UDI_OK) {
		rd->restart = TRUE;
		rx_end(rd);
		return;
	}
	ctrl_answer(rd);
	rd->rx_avail = (s_val(e, rd->val[5]) & CR_BUFE) ? 0 :
		       (s_val(e, rd->val[6]) - rd->rx_cur) & (RX_RING - 1);
	/* Not empty, but nothing new: the chip has lost count. */
	rd->rx_partial = rd->rx_avail == 0 && !(s_val(e, rd->val[5]) & CR_BUFE);
	udi_dma_mem_barrier(rd->dma[DMA_RX].dmah);
	rx_next(rd);
}

/* Tell the chip what has been read and ask how far it has written. */
static void
rx_poll(rdata_t *rd)
{
	eng_t *e = &rd->eng[ENG_RX];

	rd->rx_again = FALSE;
	rd->rx_filter = rd->mar_dirty || rd->rcr_dirty;
	if (rd->mar_dirty) {
		rd->mar_dirty = FALSE;
		s_mar(rd, e);
	}
	if (rd->rx_restart) {
		rd->n_rx_restarts++;
		s_receiver(rd, e);
	} else {
		if (rd->rx_used)
			(void)s_op(e, S_W16, RTL_CAPR, (rd->rx_cur - 16) & 0xFFFF);
		/* After an overrun the chip goes on only when these are written,
		 * RXOVW for its FIFO too, and only after CAPR. What arrived
		 * before that is seen below. */
		if (rd->rx_ovw)
			(void)s_op(e, S_W16, RTL_ISR, INT_ROK | INT_RXOVW | INT_FOVW);
		rd->rx_used = rd->rx_ovw = FALSE;
		/* RCR can only change with the receiver off: see s_receiver.
		 * What is in the ring by then is delivered first. */
		if (rd->rcr_dirty)
			(void)s_op(e, S_W8, RTL_CR, CR_TE);
	}
	rd->val[5] = s_op(e, S_R8, RTL_CR, 0);
	rd->val[6] = s_op(e, S_R16, RTL_CBR, 0);
	s_run(e, 0, rx_polled);
}

static void
rx_kick(rdata_t *rd)
{
	if (rd->rx_busy) {
		rd->rx_again = TRUE;
		return;
	}
	if (!rd->up || rd->restart || !rd->link_told || rd->status_busy)
		return;
	rd->rx_busy = TRUE;
	rx_poll(rd);
}

/* What a frame of size bytes with its FCS takes in the ring. */
static udi_ubit32_t
rx_entry(udi_ubit32_t size)
{
	return (size + RXH_SIZE + 3) & ~(udi_ubit32_t)3;
}

static void
rx_advance(rdata_t *rd)
{
	udi_ubit32_t entry = rx_entry(rd->rx_len + FCS);

	rd->rx_cur = (rd->rx_cur + entry) & (RX_RING - 1);
	rd->rx_avail -= entry;
	rd->rx_used = TRUE;
	rd->rx_partial = FALSE;
	rd->rx_stall = 0;
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	const udi_ubit8_t *ring = rd->dma[DMA_RX].va, *to;
	udi_ubit32_t done = rd->rx_first;

	cb->rx_buf = new_buf;
	if (done < rd->rx_len) {		/* the rest is at the start */
		rd->rx_first = rd->rx_len;
		rd->n_wraps++;
		udi_buf_write(rx_copied, gcb, ring, rd->rx_len - done, new_buf,
			      done, 0, rd->path);
		return;
	}
	if (!rd->link_told) {			/* disabled: keep it for later */
		if ((cb->chain = rd->rx_head) == NULL)
			rd->rx_tail = cb;
		rd->rx_head = cb;
		rx_end(rd);
		return;
	}
	/* The header's flags for this are absent in promiscuous mode. */
	to = ring + ((rd->rx_cur + RXH_SIZE) & (RX_RING - 1));
	cb->addr_match = !(to[0] & 1) ? UDI_NIC_RX_EXACT :
			 to[0] == 0xFF ? UDI_NIC_RX_BROADCAST : UDI_NIC_RX_HASH;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	rd->rx_packets++;
	rx_advance(rd);
	udi_nsr_rx_ind(cb);
	rx_next(rd);
}

/* Take the next frame from the ring, or ask the chip for more. */
static void
rx_next(rdata_t *rd)
{
	const udi_ubit8_t *ring = rd->dma[DMA_RX].va, *h;
	udi_nic_rx_cb_t *cb;
	udi_ubit32_t flags, size, at;

	while (rd->up && !rd->restart && rd->rx_avail != 0) {
		/* never split: entries are aligned and so is the ring's end */
		h = ring + rd->rx_cur;
		flags = (udi_ubit32_t)h[0] | (udi_ubit32_t)h[1] << 8;
		size = (udi_ubit32_t)h[2] | (udi_ubit32_t)h[3] << 8;
		if (size != RXH_UNFINISHED &&
		    (!(flags & RXH_ROK) || size < MIN_FRAME + FCS ||
		     size > RX_RING - RXH_SIZE)) {
			udi_debug_printf("udi_rtl8139: bad receive header "
					 "%04x %04x\n", (unsigned)flags,
					 (unsigned)size);
			rd->rx_errors++;
			rd->rx_restart = TRUE;
			break;
		}
		if (size == RXH_UNFINISHED || rx_entry(size) > rd->rx_avail) {
			rd->rx_partial = TRUE;	/* tick() limits the wait */
			break;
		}
		rd->rx_len = size - FCS;
		if (rd->rx_len > MAX_FRAME + VLAN) {
			rd->rx_errors++;
			rx_advance(rd);
			continue;
		}
		if ((cb = rd->rx_head) == NULL)
			break;			/* nd_rx_rdy() calls again */
		if ((rd->rx_head = cb->chain) == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		at = (rd->rx_cur + RXH_SIZE) & (RX_RING - 1);
		rd->rx_first = rd->rx_len < RX_RING - at ? rd->rx_len : RX_RING - at;
		udi_buf_write(rx_copied, UDI_GCB(cb), ring + at, rd->rx_first,
			      cb->rx_buf, 0, cb->rx_buf != NULL ?
			      cb->rx_buf->buf_size : 0, rd->path);
		return;
	}
	if (!rd->up || rd->restart) {
		rx_end(rd);
		return;
	}
	if (rd->rcr_dirty && !rd->rx_used)
		rd->rx_restart = TRUE;
	if (rd->rx_used || rd->rx_restart || rd->rx_again || rd->mar_dirty)
		rx_poll(rd);
	else
		rx_end(rd);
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
	if (!rd->nic_bound)
		return;			/* teardown() frees them */
	rx_kick(rd);
}

/* ---- interrupts and the timer --------------------------------------------- */

static void
channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t isr = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (!rd->up)
		return;
	if (isr & INT_SERR) {
		udi_debug_printf("udi_rtl8139: PCI bus error\n");
		rd->restart = TRUE;
	}
	if (isr & INT_PUN)
		rd->link_check = TRUE;
	if (isr & INT_RER)
		rd->rx_errors++;
	if (isr & (INT_RXOVW | INT_FOVW)) {
		rd->rx_overruns++;
		rd->rx_ovw = TRUE;
	}
	if (isr & (INT_SERR | INT_PUN))
		ctrl_sched(rd);
	if (isr & (INT_TOK | INT_TER))
		tx_run(rd);
	if (isr & (INT_ROK | INT_RER | INT_RXOVW | INT_FOVW))
		rx_kick(rd);
}

/* Every half second: what interrupts should have told, and the watchdogs. */
static void
tick(void *context, udi_ubit32_t missed)
{
	rdata_t *rd = context;

	(void)missed;
	if (!rd->up)
		return;
	if (rd->link_up && rd->tx_cons != rd->tx_prod &&
	    rd->tx_cons == rd->tx_cons_seen) {
		if (++rd->tx_stall >= STALL_TICKS) {
			udi_debug_printf("udi_rtl8139: transmitter stalled\n");
			rd->restart = TRUE;
		}
	} else
		rd->tx_stall = 0;
	rd->tx_cons_seen = rd->tx_cons;
	if (!rd->rx_partial)
		rd->rx_stall = 0;
	else if (++rd->rx_stall >= STALL_TICKS) {
		udi_debug_printf("udi_rtl8139: receiver stalled\n");
		rd->rx_errors++;
		rd->rx_restart = TRUE;
	}
	rd->link_check = rd->rx_ovw = TRUE;
	ctrl_sched(rd);
	tx_run(rd);
	rx_kick(rd);
}

/* ---- bind, in the order of the functions ---------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_rtl8139: bind failed: %s\n", why);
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
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->ertxth = ERTXTH_FIRST;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	eng_t *e = &rd->eng[ENG_CTRL];

	rd->regs = h;
	s_reset(e);
	rd->val[0] = s_op(e, S_R32, RTL_IDR0, 0);
	rd->val[1] = s_op(e, S_R32, RTL_IDR4, 0);
	rd->val[2] = s_op(e, S_R32, RTL_TCR, 0);
	rd->op = OP_PROBE;
	s_run(e, RESET_MS, op_done);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->eng[rd->n_mems].mem = mem;
	if (++rd->n_mems < ENGINES) {
		udi_mem_alloc(got_mem, gcb, S_BYTES, UDI_MEM_MOVABLE);
		return;
	}
	udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_1, 0, RTL_REG_SIZE,
		    script_list, NELEM(script_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->n_gcbs < ENGINES)
		rd->eng[rd->n_gcbs].gcb = new_cb;
	else if (rd->n_gcbs == ENGINES)
		rd->tick_gcb = new_cb;
	else
		rd->misc_gcb = new_cb;
	if (++rd->n_gcbs < ENGINES + 2) {
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_mem_alloc(got_mem, gcb, S_BYTES, UDI_MEM_MOVABLE);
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

static void got_constraints(udi_cb_t *gcb, udi_dma_constraints_t constraints,
			    udi_status_t st);

static const char *
chip_name(udi_ubit32_t id)
{
	switch (id) {
	case 0x70000000UL: return "RTL8139A";
	case 0x78000000UL: return "RTL8139B";
	case 0x74000000UL: return "RTL8139C";
	case 0x74400000UL: return "RTL8139D";
	case 0x74800000UL: return "RTL8139C+";
	default: return "unknown RTL8139";
	}
}

static void
probed(rdata_t *rd, udi_status_t st)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 5 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 15 }
	};
	const eng_t *e = &rd->eng[ENG_CTRL];
	udi_ubit32_t lo, hi, tcr;
	int i;

	if (st != UDI_OK) {
		bind_fail(rd, "reset did not finish", UDI_STAT_CANNOT_BIND);
		return;
	}
	lo = s_val(e, rd->val[0]);
	hi = s_val(e, rd->val[1]) & 0xFFFF;
	tcr = s_val(e, rd->val[2]);
	for (i = 0; i < 6; i++)
		rd->mac[i] = (udi_ubit8_t)((i < 4 ? lo >> 8 * i : hi >> 8 * (i - 4)) &
					   0xFF);
	if (tcr == 0xFFFFFFFFUL || (rd->mac[0] & 1) || (lo == 0 && hi == 0)) {
		udi_debug_printf("udi_rtl8139: TCR %08x, address %08x %04x\n",
				 (unsigned)tcr, (unsigned)lo, (unsigned)hi);
		bind_fail(rd, "no chip or no station address", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("udi_rtl8139: %s, address %02x:%02x:%02x:%02x:%02x:%02x\n",
			 chip_name(tcr & TCR_HWVERID), rd->mac[0], rd->mac[1],
			 rd->mac[2], rd->mac[3], rd->mac[4], rd->mac[5]);
	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_1, 0, RTL_REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_dma(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	int k = rd->dma[DMA_RX].va == NULL ? DMA_RX : DMA_TX;
	dma_t *d = &rd->dma[k];

	(void)gap;
	(void)must_swap;			/* read and written as bytes */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	d->va = mem;
	d->dmah = h;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length <
	    (k == DMA_RX ? RX_RING_MEM : TX_SLOTS * TX_SLOT_SIZE)) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	d->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (k == DMA_RX)
		udi_dma_mem_alloc(got_dma, gcb, rd->constraints, UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1,
				  TX_SLOTS * TX_SLOT_SIZE, 0);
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
	udi_dma_mem_alloc(got_dma, gcb, constraints, UDI_DMA_IN |
			  UDI_DMA_LITTLE_ENDIAN, 1, RX_RING_MEM, 0);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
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
	t.seconds = 0;
	t.nanoseconds = TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->running = TRUE;
	cb = rd->bound_cb;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK)
		rd->intr_regs = cb->preprocessing_handle;	/* ours again */
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind --------------------------------------------------------------- */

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

/* The chip is quiet and the client has left, or the bind failed. */
static void
teardown(rdata_t *rd)
{
	if (rd->running)
		udi_timer_cancel(rd->tick_gcb);
	rd->running = FALSE;
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->misc_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

/* The control blocks that the client and the driver exchange end here. */
static void
free_nic_cbs(rdata_t *rd)
{
	udi_nic_rx_cb_t *rx;
	udi_nic_tx_cb_t *tx;

	while ((rx = rd->rx_head) != NULL) {
		rd->rx_head = rx->chain;
		if (rx->rx_buf != NULL)
			udi_buf_free(rx->rx_buf);
		udi_cb_free(UDI_GCB(rx));
	}
	rd->rx_tail = NULL;
	while ((tx = rd->tx_free) != NULL) {
		rd->tx_free = tx->chain;
		if (tx->tx_buf != NULL)
			udi_buf_free(tx->tx_buf);
		udi_cb_free(UDI_GCB(tx));
	}
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	free_nic_cbs(rd);
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	for (i = 0; i < DMAS; i++) {
		if (rd->dma[i].va == NULL)
			continue;
		if (rd->started)	/* the chip may still use it */
			udi_debug_printf("udi_rtl8139: reset failed, DMA memory lost\n");
		else
			udi_dma_free(rd->dma[i].dmah);
	}
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	for (i = 0; i < ENGINES; i++) {
		if (rd->eng[i].mem != NULL)
			udi_mem_free(rd->eng[i].mem);
		if (rd->eng[i].gcb != NULL)
			udi_cb_free(rd->eng[i].gcb);
	}
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->misc_gcb != NULL)
		udi_cb_free(rd->misc_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_rtl8139: %02x:%02x unbound: tx %u, %u errors, %u dropped; "
			 "rx %u, %u errors, %u missed, %u overruns, %u wraps\n",
			 rd->mac[4], rd->mac[5], (unsigned)rd->tx_packets,
			 (unsigned)rd->tx_errors, (unsigned)rd->tx_discards,
			 (unsigned)rd->rx_packets, (unsigned)rd->rx_errors,
			 (unsigned)rd->rx_missed, (unsigned)rd->rx_overruns,
			 (unsigned)rd->n_wraps);
	udi_debug_printf("udi_rtl8139: %02x:%02x had %u interrupts, %u restarts, "
			 "%u receiver restarts\n", rd->mac[4], rd->mac[5],
			 (unsigned)rd->n_intr, (unsigned)rd->n_restarts,
			 (unsigned)rd->n_rx_restarts);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_nic: control ----------------------------------------------------- */

static void
nd_bound(rdata_t *rd, udi_nic_bind_cb_t *cb)
{
	cb->media_type = UDI_NIC_FASTETHER;
	cb->min_pdu_size = 0;			/* the usual ones */
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = RX_CBS;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = MAX_MCAST;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	rd->nic_bound = TRUE;
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
got_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *tx = UDI_MCB(new_cb, udi_nic_tx_cb_t);

	tx->tx_buf = NULL;
	tx->chain = rd->tx_free;
	rd->tx_free = tx;
	if (++rd->n_tx_cbs < TX_CBS)
		udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, rd->tx_channel);
	else
		nd_bound(rd, UDI_MCB(gcb, udi_nic_bind_cb_t));
}

static void
got_rx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->rx_channel = channel;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, rd->tx_channel);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->tx_channel = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, rd->rx_idx, OPS_RX, rd);
}

static void
nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	rdata_t *rd = gcb->context;

	if (!rd->running || rd->nic_bound || rd->unbind != NULL) {
		udi_nsr_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->nic_channel = gcb->channel;
	rd->rx_idx = rx_idx;
	udi_channel_spawn(got_tx_channel, gcb, gcb->channel, tx_idx, OPS_TX, rd);
}

static void
nic_unbound(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->nic_unbind;

	free_nic_cbs(rd);
	/* The environment closes only bind channels by itself. */
	udi_channel_close(rd->tx_channel);
	udi_channel_close(rd->rx_channel);
	rd->nic_unbind = NULL;
	rd->nic_bound = FALSE;
	udi_nsr_unbind_ack(cb, UDI_OK);
}

static void
nd_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->nic_unbind = cb;
	end_enable(rd, UDI_STAT_ABORTED);
	ctrl_sched(rd);
}

static void
nd_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->enabled || !rd->running) {
		udi_nsr_enable_ack(cb, rd->enabled ? UDI_OK : UDI_STAT_INVALID_STATE);
		return;
	}
	rd->enabled = TRUE;
	rd->dead = FALSE;			/* try again */
	rd->enable_cb = cb;
	ctrl_sched(rd);
}

static void
nd_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));		/* there is no answer to this */
	end_enable(rd, UDI_STAT_ABORTED);
	ctrl_sched(rd);
}

/* The hash is the top six bits of the address's CRC, as Ethernet sends it. */
static void
mar_add(rdata_t *rd, const udi_ubit8_t *addr)
{
	udi_ubit32_t crc = 0xFFFFFFFFUL;
	udi_ubit8_t b;
	int i, bit;

	for (i = 0; i < 6; i++)
		for (b = addr[i], bit = 0; bit < 8; bit++, b >>= 1)
			crc = ((crc << 1) ^ (((crc >> 31) ^ (b & 1)) ?
			       0x04C11DB7UL : 0)) & 0xFFFFFFFFUL;
	crc >>= 26;
	rd->mar[crc >> 5] |= (udi_ubit32_t)1 << (crc & 31);
}

/* data_buf holds addresses. Those from number "indicator" on are the complete
 * new set. */
static udi_status_t
set_multicast(rdata_t *rd, const udi_nic_ctrl_cb_t *cb)
{
	udi_ubit32_t n = cb->data_buf != NULL ?
			 (udi_ubit32_t)cb->data_buf->buf_size / 6 : 0;
	udi_ubit32_t i;
	udi_ubit8_t addr[6];

	if (cb->indicator > n)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->mar[0] = rd->mar[1] = 0;
	rd->mc_all = n - cb->indicator > MAX_MCAST;
	for (i = cb->indicator; i < n && !rd->mc_all; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, addr);
		if (addr[0] & 1)
			mar_add(rd, addr);
	}
	return UDI_OK;
}

static void
wrote_mac(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = new_buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_ctrl_cb_t **last = &rd->ctrl_wait;
	udi_status_t st = UDI_OK;
	udi_ubit32_t was = rcr(rd);

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = set_multicast(rd, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(wrote_mac, UDI_GCB(cb), rd->mac, 6, cb->data_buf, 0,
			      cb->data_buf != NULL ? cb->data_buf->buf_size : 0,
			      rd->path);
		return;
	case UDI_NIC_HW_RESET:
		if (rd->enabled) {
			rd->restart = TRUE;
			rd->dead = FALSE;	/* try again */
		}
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st != UDI_OK) {
		udi_nsr_ctrl_ack(cb, st);
		return;
	}
	while (*last != NULL)
		last = UDI_GCB(*last)->scratch;
	*last = cb;
	*(udi_nic_ctrl_cb_t **)UDI_GCB(cb)->scratch = NULL;
	if (cb->command == UDI_NIC_HW_RESET) {
		ctrl_answer(rd);		/* if there is nothing to do */
		ctrl_sched(rd);
		return;
	}
	rd->mar_dirty = TRUE;
	if (rcr(rd) != was)
		rd->rcr_dirty = TRUE;
	ctrl_answer(rd);
	rx_kick(rd);
}

static void
nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_full;
	cb->link_mbps = rd->link_up ? rd->link_mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_missed;
	cb->tx_underrun = rd->tx_underruns;
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = 0;
	if (reset_statistics) {
		rd->tx_packets = rd->tx_errors = rd->tx_discards = 0;
		rd->tx_underruns = rd->rx_packets = rd->rx_errors = 0;
		rd->rx_missed = rd->rx_overruns = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- management ----------------------------------------------------------- */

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
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->mac[i] >> 4];
			id[2 * i + 1] = hex[rd->mac[i] & 15];
		}
		id[12] = 0;
		udi_strcpy(a[0].attr_name, "if_num");
		UDI_ATTR32_SET(a[0].attr_value, 0);
		a[0].attr_length = sizeof (udi_ubit32_t);
		a[0].attr_type = UDI_ATTR_UBIT32;
		set_string(&a[1], "if_media", "eth");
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
	rd->unbind = cb;
	if (!rd->running) {			/* the bind failed */
		teardown(rd);
		return;
	}
	end_enable(rd, UDI_STAT_ABORTED);
	ctrl_sched(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------- */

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
	{ CB_NIC_STATUS, META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ CB_NIC_TX, META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	/* a list link, see nd_ctrl_req() */
	{ CB_NIC_CTRL, META_NIC, UDI_NIC_CTRL_CB_NUM, sizeof (udi_nic_ctrl_cb_t *), 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
