/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI network driver for the 10/100 Ethernet MAC controller (EMC) of
 * Nuvoton's NPCM7xx BMC chips. It has the structure of udi_ftgmac100.
 *
 * Structure
 *   Everything that changes the state of the EMC is an operation (op_*). One
 *   runs at a time, and sched() picks the next. An operation is a chain of
 *   register scripts: lists of {operation, offset, a, b} that one PIO
 *   transaction interprets, so that a sequence of writes costs one call.
 *
 *   Frames move in three flows that run beside the operations: tx_* puts
 *   frames on the transmit ring, rec_* takes sent ones off, and rx_* empties
 *   the receive ring. Each is a chain of callbacks on its own control block
 *   and does nothing unless rd->up. An operation that touches the rings
 *   clears rd->up, stops the EMC and waits until all three have ended.
 *
 * Memory
 *   Frames are copied to and from 2 KiB buffers. Descriptor i always uses
 *   buffer i. The chips are not cache coherent, so each access is bracketed
 *   by udi_dma_sync(). The rings are linked lists, which lets descriptors be
 *   64 bytes apart. They are synchronized one by one: writing one back never
 *   overwrites what the EMC wrote to its neighbour in the same cache line.
 *
 * Interrupts
 *   The EMC has one for each direction, with its causes in one half of the
 *   status register. Their preprocessing lists acknowledge what is pending
 *   and enabled. A direction halts when it finds a descriptor that is not its
 *   own, and goes on when it is told to look again.
 *
 *   A tick every 500 ms polls the PHY, which has no interrupt line to the
 *   EMC. It also serves the rings, should an interrupt or a wake-up be lost,
 *   and restarts a transmitter that is stuck.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_nic.h>

#include "npcm_emc_hw.h"

/* ---- indices, as in udiprops.txt ----------------------------------------- */

#define META_BUS	1
#define META_NIC	2

#define OPS_BUS		1
#define OPS_CTRL	2
#define OPS_TX		3
#define OPS_RX		4
#define OPS_TX_INTR	5
#define OPS_RX_INTR	6

#define CB_BUS_BIND	1
#define CB_INTR		2
#define CB_EVENT	3
#define CB_STATUS	4
#define CB_TX		5
#define CB_PLAIN	6
#define CB_DETACH	7

#define REGSET_EMC	0

#define INTR_TX		0
#define INTR_RX		1
#define NINTRS		2

/* ---- sizes --------------------------------------------------------------- */

#define PAGE		4096
#define NTX		32	/* descriptors, each with a buffer */
#define NRX		32
#define DESC_SIZE	64	/* a cache line, of which 16 bytes are used */
#define BUF_SIZE	2048
#define RX_RING		(NTX * DESC_SIZE)	/* after the transmit ring */
#define PAGE_TX		1			/* page 0 has the rings */
#define PAGE_RX		(PAGE_TX + NTX / 2)
#define NPAGES		(PAGE_RX + NRX / 2)
typedef char rings_fit[RX_RING + NRX * DESC_SIZE <= PAGE ? 1 : -1];

#define FCS		4
#define HEADER		14
#define MIN_FRAME	60		/* without FCS */
#define MAX_TX		1514
#define MAX_RX		1518		/* with a VLAN tag */
#define VLAN_TAG	4
#define NEVENTS		4		/* for each interrupt */

#define TICK_MS		500
#define STUCK_TICKS	6

/* The causes the driver enables, as the interrupt lists return them. */
#define RX_CAUSES	(NE_RX_INTR | NE_RX_CRC | NE_RX_FIFO_FULL | NE_RX_GOOD | \
			 NE_RX_ALIGN | NE_RX_NO_DESC | NE_RX_BUS_ERR)
#define TX_CAUSES	(NE_TX_INTR | NE_TX_FIFO_EMPTY | NE_TX_DONE | \
			 NE_TX_DEFERRED | NE_TX_NO_CARRIER | NE_TX_ABORTED | \
			 NE_TX_LATE | NE_TX_BUS_ERR)

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- transaction lists --------------------------------------------------- */

/* Operations of a script. */
#define S_END	0
#define S_WRITE	1	/* [offset] = a */
#define S_READ	2	/* a = [offset] */
#define S_POLL	3	/* until ([offset] & a) == b */
#define S_WAIT	4	/* a milliseconds */

#define S_FIRST		16	/* bytes before the first entry; word 0 is the
				 * offset of the next one to run */
#define S_ENTRIES	64
#define S_SIZE		(S_FIRST + 16 * S_ENTRIES)
#define S_POLLS		100	/* reads before a millisecond of rest */

/* How the interpreter ends. */
#define R_DONE		0
#define R_WAIT		1
#define R_POLL		2
#define R_BAD		3

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MOVE(to, from)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (to), B4, (from) }
#define FETCH(at, r)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (at), B4, (r) }
#define STORE(at, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (at), B4, (r) }
#define CONST(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define GOTO(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define UNLESS_0(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define IF_0(r)		{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define END(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* R7 next entry, R6 address in memory, R0 operation, R1 offset, R2 a, R3 b. */
static udi_pio_trans_t script_list[] = {
	CONST(R6, 0), FETCH(R6, R7),
	LABEL(1),
	MOVE(R6, R7), FETCH(R6, R0),
	ADD(R6, 4), FETCH(R6, R1),
	ADD(R6, 8), FETCH(R6, R3),
	ADD(R6, MINUS(4)), FETCH(R6, R2),	/* and R6 = address of a */
	ADD(R7, 16),
	IF_0(R0), GOTO(10),
	ADD(R0, MINUS(1)), IF_0(R0), GOTO(11),
	ADD(R0, MINUS(1)), IF_0(R0), GOTO(12),
	ADD(R0, MINUS(1)), IF_0(R0), GOTO(13),
	ADD(R0, MINUS(1)), IF_0(R0), GOTO(14),
	END(R_BAD),
	LABEL(10),
	END(R_DONE),
	LABEL(11),
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, GOTO(1),
	LABEL(12),
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STORE(R6, R2), GOTO(1),
	LABEL(13),
	CONST(R5, S_POLLS),
	LABEL(2),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	IF_0(R4), GOTO(1),
	ADD(R5, MINUS(1)),
	UNLESS_0(R5), GOTO(2),
	CONST(R6, 0), STORE(R6, R7), END(R_POLL),
	LABEL(14),
	CONST(R6, 0), STORE(R6, R7), END(R_WAIT)
};

/* Label 0 is called when the interrupt is attached, 1 to 3 for interrupts. The
 * status register also shows causes that are not enabled, or that belong to
 * the other interrupt: they are no reason to claim a shared one. */
#define INTR_BEGIN \
	CONST(R0, UDI_INTR_NO_EVENT), CONST(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	END(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, NE_MISTA }, \
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B4, NE_MIEN }, \
	{ UDI_PIO_AND + R0, B4, R1 }
#define INTR_END \
	LABEL(9), \
	CONST(R0, UDI_INTR_UNCLAIMED), CONST(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	END(0)

static udi_pio_trans_t rx_intr_list[] = {
	INTR_BEGIN,
	{ UDI_PIO_AND_IMM + R0, B4, RX_CAUSES },
	IF_0(R0), GOTO(9),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, NE_MISTA },
	{ UDI_PIO_END, B2, R0 },
	INTR_END
};

static udi_pio_trans_t tx_intr_list[] = {
	INTR_BEGIN,
	SHR(R0, 16),
	{ UDI_PIO_AND_IMM + R0, B4, TX_CAUSES },
	IF_0(R0), GOTO(9),
	MOVE(R2, R0), SHL(R2, 16),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B4, NE_MISTA },
	{ UDI_PIO_END, B2, R0 },
	INTR_END
};

/* Tell the EMC that a ring has something for it. */
#define POLL_TX	0
#define POLL_RX	1
static udi_pio_trans_t poll_list[] = {
	CONST(R0, 1), { UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, NE_TSDR }, END(0),
	LABEL(POLL_RX),
	CONST(R0, 1), { UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, NE_RSDR }, END(0)
};

/* ---- the region ---------------------------------------------------------- */

/* control blocks of our own */
#define G_OP	0	/* operations */
#define G_AUX	1	/* allocates the status and detach control blocks */
#define G_TICK	2
#define G_TX	3
#define G_REC	4
#define G_RX	5
#define NGCB	6

/* what sched() has to do, in the order in which it does it */
#define REQ_RESTART	1	/* reset the EMC, start with empty rings */
#define REQ_FILTER	2	/* write address and filter again */
#define REQ_HUNG	4	/* see whether the receiver hangs */
#define REQ_LINK	8	/* read the PHY */

typedef struct rdata rdata_t;
typedef void step_t(rdata_t *rd, udi_status_t st);

struct rdata {
	udi_init_context_t init;	/* the environment fills it in */
	udi_cb_t	*bus_gcb;	/* bus bind, kept until unbind */
	udi_channel_event_cb_t *bound_cb;	/* while binding */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_cb_t	*gcb[NGCB];
	udi_index_t	n;		/* counts allocations while binding */

	udi_pio_handle_t regs, poll_regs, intr_regs[NINTRS];
	udi_boolean_t	have_regs, have_poll, have_intr[NINTRS];
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel[NINTRS];
	udi_index_t	intr;		/* the one being attached */
	udi_index_t	attached;	/* so many are */
	udi_boolean_t	ticking;
	udi_boolean_t	ready;		/* bound, and not being unbound */
	char		attr[UDI_MAX_ATTR_SIZE];

	struct {
		udi_ubit8_t	*va;
		udi_ubit32_t	bus;
		udi_dma_handle_t dmah;
	} page[NPAGES];
	udi_index_t	npages;
	udi_boolean_t	swap;		/* the CPU is big-endian */

	/* the running operation */
	udi_boolean_t	busy;
	udi_ubit32_t	*script;
	udi_ubit16_t	entries;
	udi_ubit16_t	patience;	/* ms to wait for one poll */
	udi_ubit16_t	waited;		/* ms that the last one took */
	udi_ubit32_t	waited_at;	/* its entry */
	step_t		*script_done;
	step_t		*stop_done;	/* after stop_emc() */
	udi_status_t	stop_status;
	udi_boolean_t	draining;	/* waits for the flows to end */
	udi_boolean_t	enabling;
	udi_ubit16_t	at[4];		/* entries whose results are wanted */
	udi_ubit8_t	req;

	/* hardware */
	udi_ubit8_t	fixed;		/* Mbit/s without a PHY to ask, or 0 */
	udi_ubit8_t	phy;		/* address, or the one to try next */
	udi_ubit8_t	mac[6], factory_mac[6];
	udi_boolean_t	promisc, allmulti, groups;
	udi_ubit8_t	mbps;		/* that the EMC is set to */
	udi_boolean_t	full;

	/* the client */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_nic_cb_t	*enable_cb, *unbind_cb;
	udi_boolean_t	nic_bound, enabled, want_disable;
	udi_boolean_t	up;		/* the EMC runs on these rings */
	udi_boolean_t	link_up, link_told, telling;
	udi_boolean_t	retry;		/* restart at the next tick */
	udi_boolean_t	restarted;	/* for a bus error since the last tick */
	udi_boolean_t	early_error;	/* a bus error before `up' */

	/* transmit: descriptors from cons to own are the EMC's, those up to
	 * prod filled in */
	udi_nic_tx_cb_t	*tx_queue, **tx_tail;	/* no room yet, or no link */
	udi_nic_tx_cb_t	*tx_cb[NTX];
	udi_nic_tx_cb_t	*tx_free;		/* ours while disabled */
	udi_nic_tx_cb_t	*rec_head, *rec_tail;	/* sent, to be returned */
	udi_index_t	tx_prod, tx_own, tx_cons;
	udi_boolean_t	tx_busy, tx_poll, rec_busy, rec_again;
	udi_boolean_t	rec_missed;	/* rec_run() came while tx_busy */
	udi_ubit8_t	stuck;
	udi_index_t	stuck_at;

	/* receive */
	udi_nic_rx_cb_t	*rx_free, **rx_tail;
	udi_nic_rx_cb_t	*rx_cb;		/* being filled */
	udi_index_t	rx_next;
	udi_ubit16_t	rx_len;
	udi_boolean_t	rx_busy, rx_again, rx_poll;
	udi_boolean_t	rx_halted;	/* or may be: tell it to look */

	udi_ubit32_t	tx_packets, tx_errors, tx_discards, tx_underruns;
	udi_ubit32_t	rx_packets, rx_errors, rx_overruns;
	udi_ubit32_t	restarts;
};
/* UDI guarantees no more than this to a region. */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];

static void sched(rdata_t *rd);
static void request(rdata_t *rd, udi_ubit8_t what);
static void flow_ended(rdata_t *rd);
static void tx_run(rdata_t *rd);
static void rx_run(rdata_t *rd);
static void tx_give(rdata_t *rd, udi_nic_tx_cb_t *first, udi_nic_tx_cb_t *last);
static void tell_link(rdata_t *rd);

/* ---- scripts ------------------------------------------------------------- */

static udi_ubit16_t
s_add(rdata_t *rd, udi_ubit32_t op, udi_ubit32_t offset, udi_ubit32_t a,
      udi_ubit32_t b)
{
	udi_ubit32_t *w = rd->script + S_FIRST / 4 + 4 * rd->entries;

	udi_assert(rd->entries < S_ENTRIES);
	w[0] = op;
	w[1] = offset;
	w[2] = a;
	w[3] = b;
	return rd->entries++;
}

#define WRITE(rd, offset, v)	((void)s_add(rd, S_WRITE, offset, v, 0))
#define READ(rd, offset)	s_add(rd, S_READ, offset, 0, 0)
#define POLL(rd, offset, m, v)	((void)s_add(rd, S_POLL, offset, m, v))
#define WAIT(rd, ms)		((void)s_add(rd, S_WAIT, 0, ms, 0))

/* What entry number i has read. */
static udi_ubit32_t
s_value(rdata_t *rd, udi_ubit16_t i)
{
	return rd->script[S_FIRST / 4 + 4 * i + 2];
}

static void script_ended(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			 udi_ubit16_t result);

static void
script_go(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	udi_pio_trans(script_ended, gcb, rd->regs, 0, NULL, rd->script);
}

static void
script_ended(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_time_t t;
	udi_ubit32_t ms = 0;

	(void)buf;
	if (st == UDI_OK && result == R_WAIT) {
		ms = rd->script[rd->script[0] / 4 - 2];		/* its a */
	} else if (st == UDI_OK && result == R_POLL) {
		rd->script[0] -= 16;				/* once more */
		if (rd->script[0] != rd->waited_at) {
			rd->waited_at = rd->script[0];
			rd->waited = 0;
		}
		if (rd->waited++ < rd->patience)
			ms = 1;
	}
	if (ms != 0) {
		t.seconds = 0;
		t.nanoseconds = ms * 1000000UL;
		udi_timer_start(script_go, gcb, t);
		return;
	}
	if (st == UDI_OK && result != R_DONE)
		st = UDI_STAT_HW_PROBLEM;
	rd->entries = 0;
	rd->script_done(rd, st);
}

/* Run what was added since the last script. Each poll in it may take up to
 * patience ms. */
static void
script_run(rdata_t *rd, udi_ubit16_t patience, step_t *done)
{
	(void)s_add(rd, S_END, 0, 0, 0);
	rd->script[0] = S_FIRST;
	rd->patience = patience;
	rd->waited_at = 0;		/* no entry */
	rd->script_done = done;
	script_go(rd->gcb[G_OP]);
}

/* ---- the PHY ------------------------------------------------------------- */

#define MII_PATIENCE	10	/* ms. One access takes 30 us. */

static udi_ubit16_t
mii_read(rdata_t *rd, udi_ubit32_t reg)
{
	WRITE(rd, NE_MIIDA, NE_MIIDA_CLOCK | NE_MIIDA_BUSY | NE_MIIDA_PHY(rd->phy) |
	      NE_MIIDA_REG(reg));
	POLL(rd, NE_MIIDA, NE_MIIDA_BUSY, 0);
	return READ(rd, NE_MIID);
}

static udi_ubit16_t
mii_value(rdata_t *rd, int i)
{
	return (udi_ubit16_t)(s_value(rd, rd->at[i]) & 0xffff);
}

static void
mii_write(rdata_t *rd, udi_ubit32_t reg, udi_ubit16_t v)
{
	WRITE(rd, NE_MIID, v);
	WRITE(rd, NE_MIIDA, NE_MIIDA_CLOCK | NE_MIIDA_BUSY | NE_MIIDA_WRITE |
	      NE_MIIDA_PHY(rd->phy) | NE_MIIDA_REG(reg));
	POLL(rd, NE_MIIDA, NE_MIIDA_BUSY, 0);
}

/* The registers that tell the state of the link, for link_look(). */
static void
link_ask(rdata_t *rd, step_t *done)
{
	(void)mii_read(rd, PHY_BMSR);		/* link loss stays until read */
	rd->at[0] = mii_read(rd, PHY_BMSR);
	rd->at[1] = mii_read(rd, PHY_BMCR);
	rd->at[2] = mii_read(rd, PHY_ANAR);
	rd->at[3] = mii_read(rd, PHY_ANLPAR);
	script_run(rd, MII_PATIENCE, done);
}

/* The best mode that both ends offer. TRUE if the EMC must change to it. */
static udi_boolean_t
link_look(rdata_t *rd)
{
	udi_ubit16_t status = mii_value(rd, 0), control = mii_value(rd, 1);
	udi_ubit16_t common = mii_value(rd, 2) & mii_value(rd, 3);
	udi_ubit8_t mbps = 0;
	udi_boolean_t full = FALSE, up;

	if (!(control & BMCR_AUTO)) {
		mbps = control & BMCR_100 ? 100 : 10;
		full = (control & BMCR_FULL) != 0;
	} else if (!(status & BMSR_AUTO_DONE)) {
		mbps = 0;
	} else if (common & (AN_100_FULL | AN_100_HALF)) {
		mbps = 100;
		full = (common & AN_100_FULL) != 0;
	} else if (common & (AN_10_FULL | AN_10_HALF)) {
		mbps = 10;
		full = (common & AN_10_FULL) != 0;
	}
	up = (status & BMSR_LINK) && mbps != 0;
	if (up != rd->link_up) {
		if (up)
			udi_debug_printf("npcm_emc: link up, %d Mbit/s %s duplex\n",
					 (int)mbps, full ? "full" : "half");
		else
			udi_debug_printf("npcm_emc: link down\n");
	}
	rd->link_up = up;
	if (!up || (mbps == rd->mbps && full == rd->full))
		return FALSE;
	rd->mbps = mbps;
	rd->full = full;
	return TRUE;
}

/* ---- the EMC ------------------------------------------------------------- */

static udi_ubit32_t
speed_bits(rdata_t *rd)
{
	return (rd->mbps == 100 ? NE_MCMDR_100 : 0) |
		(rd->full ? NE_MCMDR_FULL_DUPLEX : 0);
}

/* The CAM has room for few groups and QEMU's for none, so any one means all. */
static udi_ubit32_t
filter_bits(rdata_t *rd)
{
	udi_ubit32_t v = NE_CAMCMR_COMPARE | NE_CAMCMR_BROADCAST;

	if (rd->promisc)
		v |= NE_CAMCMR_UNICAST;
	if (rd->promisc || rd->allmulti || rd->groups)
		v |= NE_CAMCMR_MULTICAST;
	return v;
}

static void
s_address(rdata_t *rd, const udi_ubit8_t *mac)
{
	WRITE(rd, NE_CAM0M, (udi_ubit32_t)mac[0] << 24 | (udi_ubit32_t)mac[1] << 16 |
	      (udi_ubit32_t)mac[2] << 8 | mac[3]);
	WRITE(rd, NE_CAM0L, (udi_ubit32_t)mac[4] << 24 | (udi_ubit32_t)mac[5] << 16);
}

static udi_boolean_t
flows_idle(rdata_t *rd)
{
	return !rd->tx_busy && !rd->rec_busy && !rd->rx_busy;
}

static void
stopped(rdata_t *rd, udi_status_t st)
{
	rd->stop_status = st;
	rd->draining = !flows_idle(rd);
	if (!rd->draining)
		rd->stop_done(rd, st);
}

static void
flow_ended(rdata_t *rd)
{
	if (rd->draining && flows_idle(rd)) {
		rd->draining = FALSE;
		rd->stop_done(rd, rd->stop_status);
	}
}

/*
 * Stop and reset the EMC and wait until no flow uses the rings. The reset
 * clears the station address, which the next driver wants to find.
 */
static void
stop_emc(rdata_t *rd, step_t *done)
{
	rd->up = FALSE;
	WRITE(rd, NE_MIEN, 0);
	WRITE(rd, NE_MCMDR, speed_bits(rd));
	WAIT(rd, 2);		/* a frame at 10 Mbit/s takes 1.2 ms */
	WRITE(rd, NE_MCMDR, speed_bits(rd) | NE_MCMDR_RESET);
	/* All registers read 0 until it is over, the reset bit as well. */
	POLL(rd, NE_FFTCR, NE_FFTCR_AFTER_RESET, NE_FFTCR_AFTER_RESET);
	POLL(rd, NE_MCMDR, NE_MCMDR_RESET, 0);
	s_address(rd, rd->factory_mac);
	WRITE(rd, NE_MISTA, 0xffffffffUL);
	/* The PHY needs its clock, but not after we have left. */
	WRITE(rd, NE_MCMDR, rd->unbind_mgmt != NULL ? 0 :
	      speed_bits(rd) | NE_MCMDR_MDC);
	rd->stop_done = done;
	script_run(rd, 50, stopped);
}

/* ---- descriptors --------------------------------------------------------- */

static udi_ubit32_t *
tx_desc(rdata_t *rd, int i)
{
	return (udi_ubit32_t *)(void *)(rd->page[0].va + i * DESC_SIZE);
}

static udi_ubit32_t *
rx_desc(rdata_t *rd, int i)
{
	return (udi_ubit32_t *)(void *)(rd->page[0].va + RX_RING + i * DESC_SIZE);
}

/* Both swap when the CPU is big-endian. */
static udi_ubit32_t
le32(rdata_t *rd, udi_ubit32_t v)
{
	return rd->swap ? UDI_ENDIAN_SWAP_32(v) : v;
}

/* Empty rings. The caller synchronizes them. */
static void
rings_reset(rdata_t *rd)
{
	udi_ubit32_t *d;
	int i;

	udi_memset(rd->page[0].va, 0, PAGE);
	for (i = 0; i < NTX; i++) {
		d = tx_desc(rd, i);
		d[TD_BUFFER] = le32(rd, rd->page[PAGE_TX + i / 2].bus +
				    (udi_ubit32_t)(i % 2) * BUF_SIZE);
		d[TD_NEXT] = le32(rd, rd->page[0].bus +
				  (udi_ubit32_t)((i + 1) % NTX) * DESC_SIZE);
	}
	for (i = 0; i < NRX; i++) {
		d = rx_desc(rd, i);
		d[RD_BUFFER] = le32(rd, rd->page[PAGE_RX + i / 2].bus +
				    (udi_ubit32_t)(i % 2) * BUF_SIZE);
		d[RD_NEXT] = le32(rd, rd->page[0].bus + RX_RING +
				  (udi_ubit32_t)((i + 1) % NRX) * DESC_SIZE);
		d[RD_STATUS] = le32(rd, RD_OWN);
	}
	rd->tx_prod = rd->tx_own = rd->tx_cons = 0;
	rd->tx_poll = rd->rec_missed = FALSE;
	rd->stuck = 0;
	rd->rx_next = 0;
	rd->rx_poll = rd->rx_halted = FALSE;
}

/* Return the frames on the ring, unsent. With all, also those that wait. */
static void
tx_release(rdata_t *rd, udi_boolean_t all)
{
	udi_nic_tx_cb_t *cb;
	int i;

	for (i = 0; i < NTX; i++)
		if ((cb = rd->tx_cb[i]) != NULL) {
			rd->tx_cb[i] = NULL;
			rd->tx_discards++;
			tx_give(rd, cb, cb);
		}
	while (all && (cb = rd->tx_queue) != NULL) {
		rd->tx_queue = cb->chain;
		rd->tx_discards++;
		tx_give(rd, cb, cb);
	}
	if (rd->tx_queue == NULL)
		rd->tx_tail = &rd->tx_queue;
}

/* ---- operations ---------------------------------------------------------- */

static void
op_done(rdata_t *rd)
{
	rd->busy = FALSE;
	tell_link(rd);
	sched(rd);
}

/* The end of op_enable and of a restart. */
static void
started(rdata_t *rd, udi_status_t st)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *t;
	udi_boolean_t wanted = !rd->want_disable && rd->unbind_cb == NULL &&
		rd->unbind_mgmt == NULL;

	if (st != UDI_OK) {
		udi_debug_printf("npcm_emc: the EMC does not start\n");
		rd->link_up = FALSE;
	}
	if (rd->enabling) {
		rd->enabling = FALSE;
		rd->enable_cb = NULL;
		/* cb is NULL if an unbind has already answered it. After a
		 * disable the enabling is over as soon as it is answered. */
		if (cb != NULL) {
			rd->enabled = st == UDI_OK && wanted;
			t = rd->enabled ? rd->tx_free : NULL;
			if (t != NULL)
				rd->tx_free = NULL;
			udi_nsr_enable_ack(cb, st);
			if (t != NULL)
				udi_nsr_tx_rdy(t);
		}
	} else if (st != UDI_OK) {
		rd->retry = TRUE;
	}
	rd->up = st == UDI_OK && rd->enabled && wanted;
	if (rd->up && rd->early_error) {	/* since rings_synced() */
		rd->up = FALSE;
		rd->retry = TRUE;
	}
	if (rd->up) {
		if (rd->fixed)
			rd->link_up = TRUE;
		rx_run(rd);
		tx_run(rd);
	}
	op_done(rd);
}

static void
rings_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	WRITE(rd, NE_TXDLSA, rd->page[0].bus);
	WRITE(rd, NE_RXDLSA, rd->page[0].bus + RX_RING);
	WRITE(rd, NE_FFTCR, NE_FFTCR_USED);
	WRITE(rd, NE_DMARFC, MAX_RX + FCS);
	s_address(rd, rd->mac);
	WRITE(rd, NE_CAMEN, NE_CAMEN_0);
	WRITE(rd, NE_CAMCMR, filter_bits(rd));
	WRITE(rd, NE_MIEN, NE_TX(TX_CAUSES) | RX_CAUSES);
	WRITE(rd, NE_MCMDR, speed_bits(rd) | NE_MCMDR_MDC | NE_MCMDR_STRIP_FCS |
	      NE_MCMDR_LONG | NE_MCMDR_TXON | NE_MCMDR_RXON);
	WRITE(rd, NE_RSDR, 1);
	script_run(rd, 0, started);
}

/* The EMC is stopped and the flows have ended. */
static void
start_emc(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {	/* it may still use the rings */
		started(rd, st);
		return;
	}
	tx_release(rd, FALSE);
	rings_reset(rd);
	rd->early_error = FALSE;
	udi_dma_sync(rings_synced, rd->gcb[G_OP], rd->page[0].dmah, 0, PAGE,
		     UDI_DMA_OUT);
}

static void
op_restart(rdata_t *rd)
{
	rd->restarts++;
	stop_emc(rd, start_emc);
}

static void
enable_link(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		(void)link_look(rd);
	stop_emc(rd, start_emc);	/* the tick asks a deaf PHY again */
}

static void
enable_phy(rdata_t *rd, udi_status_t st)
{
	udi_ubit16_t control;

	if (st != UDI_OK) {
		enable_link(rd, st);
		return;
	}
	/* The firmware's link stays up if it was negotiated with the same
	 * offer: all speeds, and no pause frames. */
	control = mii_value(rd, 0);
	if (mii_value(rd, 1) != AN_ALL) {
		mii_write(rd, PHY_ANAR, AN_ALL);
		control = 0;
	}
	if (!(control & BMCR_AUTO) || (control & (BMCR_POWER_DOWN | BMCR_ISOLATE)))
		mii_write(rd, PHY_BMCR, BMCR_AUTO | BMCR_RESTART);
	link_ask(rd, enable_link);
}

static void
op_enable(rdata_t *rd)
{
	rd->enabling = TRUE;
	rd->link_up = FALSE;
	if (rd->fixed) {
		stop_emc(rd, start_emc);
		return;
	}
	rd->at[0] = mii_read(rd, PHY_BMCR);
	rd->at[1] = mii_read(rd, PHY_ANAR);
	script_run(rd, MII_PATIENCE, enable_phy);
}

static void
disabled(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("npcm_emc: the EMC does not stop\n");
	tx_release(rd, TRUE);
	op_done(rd);
}

static void
link_known(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->up) {
		if (link_look(rd)) {
			op_restart(rd);		/* for the other speed */
			return;
		}
		tx_run(rd);
	}
	op_done(rd);
}

/* Erratum 1.36 of the chips: the receiver can hang after it has run out of
 * descriptors. The vendor's driver recognizes it by this state, too, if 32
 * reads in a row show it. */
static void
receiver_known(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && rd->up &&
	    (s_value(rd, rd->at[0]) & NE_RXFSM_MASK) == NE_RXFSM_HUNG &&
	    (s_value(rd, rd->at[1]) & NE_RXFSM_MASK) == NE_RXFSM_HUNG) {
		udi_debug_printf("npcm_emc: the receiver hangs\n");
		op_restart(rd);
		return;
	}
	op_done(rd);
}

static void
filter_set(rdata_t *rd, udi_status_t st)
{
	(void)st;
	op_done(rd);
}

static void teardown(rdata_t *rd, udi_status_t st);
static void nic_unbound(rdata_t *rd);

/* Start the next operation. Called when one ends and when there is something
 * new to do. */
static void
sched(rdata_t *rd)
{
	if (rd->busy)
		return;
	rd->busy = TRUE;
	if (rd->want_disable) {
		rd->want_disable = FALSE;
		stop_emc(rd, disabled);
	} else if (rd->unbind_cb != NULL && !rd->telling) {
		rd->busy = FALSE;
		nic_unbound(rd);
	} else if (rd->unbind_cb == NULL && rd->unbind_mgmt != NULL && !rd->telling) {
		if (rd->ready) {
			rd->ready = FALSE;
			stop_emc(rd, teardown);
		} else {
			teardown(rd, UDI_OK);
		}
	} else if (rd->unbind_cb != NULL || rd->unbind_mgmt != NULL) {
		rd->busy = FALSE;	/* status_got() calls again */
	} else if (rd->enable_cb != NULL) {
		rd->req = 0;
		op_enable(rd);
	} else if (!rd->enabled) {
		rd->req = 0;
		rd->busy = FALSE;
	} else if (rd->req & REQ_RESTART) {
		rd->req = 0;		/* it does the others' work, too */
		op_restart(rd);
	} else if (rd->req & REQ_FILTER) {
		rd->req &= (udi_ubit8_t)~REQ_FILTER;
		s_address(rd, rd->mac);
		WRITE(rd, NE_CAMCMR, filter_bits(rd));
		script_run(rd, 0, filter_set);
	} else if (rd->req & REQ_HUNG) {
		rd->req &= (udi_ubit8_t)~REQ_HUNG;
		rd->at[0] = READ(rd, NE_RXFSM);
		WAIT(rd, 1);
		rd->at[1] = READ(rd, NE_RXFSM);
		script_run(rd, 0, receiver_known);
	} else if (rd->req & REQ_LINK) {
		rd->req &= (udi_ubit8_t)~REQ_LINK;
		link_ask(rd, link_known);
	} else {
		rd->busy = FALSE;
	}
}

static void
request(rdata_t *rd, udi_ubit8_t what)
{
	rd->req |= what;
	sched(rd);
}

/* ---- link state to the client -------------------------------------------- */

static void
status_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *cb = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->telling = FALSE;
	if (!rd->enabled) {
		udi_cb_free(new_cb);
		sched(rd);
		return;
	}
	rd->link_told = rd->link_up;
	cb->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(cb);
	tell_link(rd);
}

static void
tell_link(rdata_t *rd)
{
	if (!rd->enabled || rd->telling || rd->link_told == rd->link_up)
		return;
	rd->telling = TRUE;
	udi_cb_alloc(status_got, rd->gcb[G_AUX], CB_STATUS, rd->ctrl_channel);
}

/* ---- transmit ------------------------------------------------------------ */

/* Return control blocks: to the client, or while disabled to our list. */
static void
tx_give(rdata_t *rd, udi_nic_tx_cb_t *first, udi_nic_tx_cb_t *last)
{
	last->chain = NULL;
	if (rd->enabled) {
		udi_nsr_tx_rdy(first);
		return;
	}
	last->chain = rd->tx_free;
	rd->tx_free = first;
}

static void tx_next(udi_cb_t *gcb);
static void rec_run(rdata_t *rd);

static void
tx_polled(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	tx_next(gcb);
}

/* The descriptor has reached the memory. Only now rec_look() may read it back:
 * earlier, that could undo what is still on the way. */
static void
tx_given(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->tx_own = (udi_index_t)((rd->tx_own + 1) % NTX);
	rd->tx_poll = TRUE;
	tx_next(gcb);
}

/* The frame has reached the memory. Now the EMC may have the descriptor. */
static void
tx_frame_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_index_t i = rd->tx_own;
	udi_ubit32_t *d = tx_desc(rd, i);

	if (!rd->up) {
		tx_next(gcb);
		return;
	}
	udi_dma_mem_barrier(rd->page[0].dmah);
	d[TD_FLAGS] |= le32(rd, TD_OWN);
	udi_dma_sync(tx_given, gcb, rd->page[0].dmah, (udi_size_t)i * DESC_SIZE,
		     DESC_SIZE, UDI_DMA_OUT);
}

/* Hand over the next frame, or if there is none, tell the EMC. */
static void
tx_next(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_index_t i = rd->tx_own;

	if (rd->up && i != rd->tx_prod) {
		udi_dma_sync(tx_frame_synced, gcb, rd->page[PAGE_TX + i / 2].dmah,
			     (udi_size_t)(i % 2) * BUF_SIZE, BUF_SIZE, UDI_DMA_OUT);
		return;
	}
	if (rd->up && rd->tx_poll) {
		rd->tx_poll = FALSE;
		udi_pio_trans(tx_polled, gcb, rd->poll_regs, POLL_TX, NULL, NULL);
		return;
	}
	rd->tx_busy = FALSE;
	flow_ended(rd);
	if (rd->rec_missed) {
		rd->rec_missed = FALSE;
		rec_run(rd);
	}
}

/* Put a frame on the ring. */
static void
tx_fill(rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	int i = rd->tx_prod;
	udi_ubit32_t *d = tx_desc(rd, i);
	udi_ubit8_t *to = rd->page[PAGE_TX + i / 2].va + (i % 2) * BUF_SIZE;
	udi_size_t len = cb->tx_buf->buf_size;

	udi_buf_read(cb->tx_buf, 0, len, to);
	/* The EMC could pad, but QEMU's pads to 64 bytes, which should
	 * include an FCS and does not. */
	if (len < MIN_FRAME) {
		udi_memset(to + len, 0, MIN_FRAME - len);
		len = MIN_FRAME;
	}
	d[TD_STATUS] = le32(rd, (udi_ubit32_t)len);
	d[TD_FLAGS] = le32(rd, TD_INTR | TD_FCS);
	rd->tx_cb[i] = cb;
	rd->tx_prod = (udi_index_t)((i + 1) % NTX);
}

static void
tx_run(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb;

	/* Without a link the EMC would lose the frames. One descriptor stays
	 * free: a full ring looks like an empty one. */
	while (rd->up && rd->link_up && (cb = rd->tx_queue) != NULL &&
	       (rd->tx_prod + 1) % NTX != rd->tx_cons) {
		rd->tx_queue = cb->chain;
		if (rd->tx_queue == NULL)
			rd->tx_tail = &rd->tx_queue;
		cb->chain = NULL;
		tx_fill(rd, cb);
	}
	if (rd->up && (rd->tx_own != rd->tx_prod || rd->tx_poll) && !rd->tx_busy) {
		rd->tx_busy = TRUE;
		tx_next(rd->gcb[G_TX]);
	}
}

static void rec_look(udi_cb_t *gcb);

static void
rec_sync(rdata_t *rd)
{
	udi_dma_sync(rec_look, rd->gcb[G_REC], rd->page[0].dmah,
		     (udi_size_t)rd->tx_cons * DESC_SIZE, DESC_SIZE, UDI_DMA_IN);
}

/* Take the descriptors back that the EMC is done with. */
static void
rec_look(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *cb, *head;
	udi_index_t i = rd->tx_cons;

	if (rd->up && i != rd->tx_own &&
	    !(le32(rd, tx_desc(rd, i)[TD_FLAGS]) & TD_OWN)) {
		cb = rd->tx_cb[i];
		rd->tx_cb[i] = NULL;
		cb->chain = NULL;
		if (rd->rec_head == NULL)
			rd->rec_head = cb;
		else
			rd->rec_tail->chain = cb;
		rd->rec_tail = cb;
		/* The status is valid once the EMC has given up the flags. */
		udi_dma_mem_barrier(rd->page[0].dmah);
		if (le32(rd, tx_desc(rd, i)[TD_STATUS]) & TD_DONE)
			rd->tx_packets++;
		else
			rd->tx_errors++;
		rd->tx_cons = (udi_index_t)((i + 1) % NTX);
		if (rd->tx_cons != rd->tx_own) {
			rec_sync(rd);
			return;
		}
	}
	rd->rec_busy = FALSE;
	if ((head = rd->rec_head) != NULL) {
		rd->rec_head = NULL;
		tx_give(rd, head, rd->rec_tail);
	}
	flow_ended(rd);
	tx_run(rd);
	if (rd->rec_again)
		rec_run(rd);
}

static void
rec_run(rdata_t *rd)
{
	/* A frame can be sent before tx_given() has counted its descriptor. */
	if (rd->tx_busy)
		rd->rec_missed = TRUE;
	rd->rec_again = rd->rec_busy;
	if (rd->rec_busy || !rd->up || rd->tx_cons == rd->tx_own)
		return;
	rd->rec_busy = TRUE;
	rec_sync(rd);
}

static void
nd_tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		if (!rd->enabled) {
			/* the client returns them, with or without a frame */
			if (cb->tx_buf != NULL)
				rd->tx_discards++;
			tx_give(rd, cb, cb);
		} else if (cb->tx_buf == NULL || cb->tx_buf->buf_size < HEADER ||
			   cb->tx_buf->buf_size > MAX_TX) {
			rd->tx_errors++;
			tx_give(rd, cb, cb);
		} else {
			*rd->tx_tail = cb;
			rd->tx_tail = &cb->chain;
		}
	}
	tx_run(rd);
}

/* ---- receive ------------------------------------------------------------- */

static void rx_look(udi_cb_t *gcb);

static void
rx_sync(rdata_t *rd)
{
	udi_dma_sync(rx_look, rd->gcb[G_RX], rd->page[0].dmah,
		     (udi_size_t)RX_RING + (udi_size_t)rd->rx_next * DESC_SIZE,
		     DESC_SIZE, UDI_DMA_IN);
}

static void
rx_end(rdata_t *rd)
{
	udi_boolean_t again = rd->rx_again;

	rd->rx_busy = rd->rx_again = FALSE;
	flow_ended(rd);
	if (again)
		rx_run(rd);
}

static void
rx_polled(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	rx_end(gcb->context);
}

/* Nothing more to do. The EMC gets to know of the free descriptors. */
static void
rx_stop(rdata_t *rd)
{
	if (rd->up && rd->rx_poll) {
		rd->rx_poll = FALSE;
		udi_pio_trans(rx_polled, rd->gcb[G_RX], rd->poll_regs, POLL_RX,
			      NULL, NULL);
		return;
	}
	rx_end(rd);
}

static void
rx_recycled(udi_cb_t *gcb)
{
	rx_sync(gcb->context);
}

/* Give the descriptor back to the EMC and look at the next one. */
static void
rx_recycle(rdata_t *rd)
{
	udi_index_t i = rd->rx_next;

	rx_desc(rd, i)[RD_STATUS] = le32(rd, RD_OWN);
	rd->rx_next = (udi_index_t)((i + 1) % NRX);
	rd->rx_poll = TRUE;
	udi_dma_sync(rx_recycled, rd->gcb[G_RX], rd->page[0].dmah,
		     (udi_size_t)RX_RING + (udi_size_t)i * DESC_SIZE, DESC_SIZE,
		     UDI_DMA_OUT);
}

static void
rx_keep(rdata_t *rd, udi_nic_rx_cb_t *cb)
{
	*rd->rx_tail = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->rx_tail = &cb->chain;
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = rd->rx_cb;

	rd->rx_cb = NULL;
	cb->rx_buf = buf;
	if (rd->enabled) {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	} else {
		rx_keep(rd, cb);
	}
	rx_recycle(rd);
}

static void
rx_frame_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = rd->rx_cb;
	int i = rd->rx_next;
	udi_ubit8_t *from = rd->page[PAGE_RX + i / 2].va + (i % 2) * BUF_SIZE;

	/* The EMC takes any frame of up to MAX_RX bytes. */
	if (rd->rx_len > MAX_RX - VLAN_TAG &&
	    !((from[12] == 0x81 && from[13] == 0x00) ||
	      (from[12] == 0x88 && from[13] == 0xa8))) {
		rd->rx_errors++;
		rd->rx_cb = NULL;
		cb->chain = rd->rx_free;
		if (rd->rx_free == NULL)
			rd->rx_tail = &cb->chain;
		rd->rx_free = cb;
		rx_recycle(rd);
		return;
	}
	cb->rx_status = 0;
	cb->rx_valid = 0;
	if (!(from[0] & 1))
		cb->addr_match = udi_memcmp(from, rd->mac, 6) == 0 ?
			UDI_NIC_RX_EXACT : UDI_NIC_RX_UNKNOWN;
	else
		cb->addr_match = (from[0] & from[1] & from[2] & from[3] &
				  from[4] & from[5]) == 0xff ?
			UDI_NIC_RX_BROADCAST : UDI_NIC_RX_HASH;
	udi_buf_write(rx_copied, UDI_GCB(cb), from, rd->rx_len, cb->rx_buf, 0,
		      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0, rd->path);
}

static void
rx_look(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_index_t i = rd->rx_next;
	udi_ubit32_t status = le32(rd, rx_desc(rd, i)[RD_STATUS]), len;

	if (!rd->up || (status & RD_OWNER)) {
		/* It is the EMC's turn. Only now a halted one finds what it
		 * needs: told earlier, it would halt again at once. */
		if (rd->rx_halted) {
			rd->rx_halted = FALSE;
			rd->rx_poll = TRUE;
		}
		rx_stop(rd);
		return;
	}
	len = status & RD_LENGTH;
	if ((status & RD_ERRORS) || !(status & RD_GOOD) || len < HEADER || len > MAX_RX) {
		rd->rx_errors++;
		rx_recycle(rd);
		return;
	}
	if (rd->rx_free == NULL) {	/* nd_rx_rdy() looks again */
		rx_stop(rd);
		return;
	}
	rd->rx_cb = rd->rx_free;
	rd->rx_free = rd->rx_cb->chain;
	if (rd->rx_free == NULL)
		rd->rx_tail = &rd->rx_free;
	rd->rx_cb->chain = NULL;
	rd->rx_len = (udi_ubit16_t)len;
	udi_dma_sync(rx_frame_synced, gcb, rd->page[PAGE_RX + i / 2].dmah,
		     (udi_size_t)(i % 2) * BUF_SIZE, BUF_SIZE, UDI_DMA_IN);
}

static void
rx_run(rdata_t *rd)
{
	rd->rx_again = rd->rx_busy;
	if (rd->rx_busy || !rd->up)
		return;
	rd->rx_busy = TRUE;
	rx_sync(rd);
}

static void
nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rx_keep(rd, cb);
	rx_run(rd);
}

/* ---- interrupts and the tick --------------------------------------------- */

/* The EMC has given up. At most two restarts per tick, should the error
 * persist. */
static void
bus_error(rdata_t *rd)
{
	if (!rd->up) {
		rd->early_error = TRUE;		/* for started() */
		return;
	}
	udi_debug_printf("npcm_emc: DMA error\n");
	rd->up = FALSE;
	if (rd->restarted) {
		rd->retry = TRUE;
	} else {
		rd->restarted = TRUE;
		request(rd, REQ_RESTART);
	}
}

static void
tx_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t why = cb->intr_result;

	(void)flags;
	if (why & NE_TX_BUS_ERR) {
		bus_error(rd);
	} else if (rd->up) {
		if (why & NE_TX_FIFO_EMPTY)
			rd->tx_underruns++;
		rec_run(rd);		/* it counts the errors */
	}
	udi_intr_event_rdy(cb);
}

static void
rx_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t why = cb->intr_result;

	(void)flags;
	if (why & NE_RX_BUS_ERR) {
		bus_error(rd);
	} else if (rd->up) {
		if (why & (NE_RX_CRC | NE_RX_ALIGN))
			rd->rx_errors++;	/* it has no descriptor */
		if (why & NE_RX_NO_DESC)
			rd->rx_halted = TRUE;
		if (why & (NE_RX_NO_DESC | NE_RX_FIFO_FULL)) {
			rd->rx_overruns++;
			request(rd, REQ_HUNG);
		}
		rx_run(rd);
	}
	udi_intr_event_rdy(cb);
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	rdata_t *rd = context;

	(void)nmissed;
	rd->restarted = FALSE;
	if (!rd->up) {
		if (rd->retry && rd->enabled) {
			rd->retry = FALSE;
			request(rd, REQ_RESTART);
		}
		return;
	}
	/* A wake-up is lost if it comes just before the EMC halts. */
	rd->rx_halted = TRUE;
	rx_run(rd);
	rec_run(rd);
	if (rd->tx_cons != rd->tx_own) {
		rd->tx_poll = TRUE;
		tx_run(rd);
	}
	if (rd->tx_cons == rd->tx_own || !rd->link_up || rd->tx_cons != rd->stuck_at) {
		rd->stuck = 0;
		rd->stuck_at = rd->tx_cons;
	} else if (++rd->stuck >= STUCK_TICKS) {
		udi_debug_printf("npcm_emc: the transmitter is stuck\n");
		rd->stuck = 0;
		request(rd, REQ_RESTART);
		return;
	}
	if (!rd->fixed)
		request(rd, REQ_LINK);
}

/* ---- the client's control channel ---------------------------------------- */

static void
ignore_channel_event(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb = UDI_MCB(gcb, udi_nic_bind_cb_t);

	t->tx_buf = NULL;
	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n < NTX - 1) {
		udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_channel);
		return;
	}
	cb->media_type = UDI_NIC_FASTETHER;
	cb->min_pdu_size = 0;			/* that of the medium */
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 255;		/* any number: all pass */
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	rd->nic_bound = TRUE;
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
got_rx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->rx_channel = channel;
	rd->n = 0;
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
nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_index, udi_index_t rx_index)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	/* What an earlier client has set is not for this one. */
	rd->promisc = rd->allmulti = rd->groups = FALSE;
	udi_memcpy(rd->mac, rd->factory_mac, 6);
	rd->ctrl_channel = UDI_GCB(cb)->channel;
	rd->rx_index = rx_index;
	udi_channel_spawn(got_tx_channel, UDI_GCB(cb), UDI_GCB(cb)->channel, tx_index,
			  OPS_TX, rd);
}

/* Free the control blocks of both rings that are with us. */
static void
free_cbs(rdata_t *rd)
{
	udi_nic_rx_cb_t *r;
	udi_nic_tx_cb_t *t;

	while ((r = rd->rx_free) != NULL) {
		rd->rx_free = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = &rd->rx_free;
	while ((t = rd->tx_free) != NULL) {
		rd->tx_free = t->chain;
		if (t->tx_buf != NULL)
			udi_buf_free(t->tx_buf);
		udi_cb_free(UDI_GCB(t));
	}
}

/* The EMC is stopped and nothing is under way. */
static void
nic_unbound(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->unbind_cb;

	rd->unbind_cb = NULL;
	rd->nic_bound = FALSE;
	free_cbs(rd);
	/* The environment closes only bind channels by itself. */
	udi_channel_close(rd->tx_channel);
	udi_channel_close(rd->rx_channel);
	udi_nsr_unbind_ack(cb, UDI_OK);
	sched(rd);
}

/* From now on nothing goes to the client but answers. */
static void
nic_stop(rdata_t *rd)
{
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_up = rd->link_told = FALSE;
	rd->retry = FALSE;
	rd->req = 0;
	rd->want_disable = TRUE;
	sched(rd);
}

static void
nd_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_cb_t *enable = rd->enable_cb;

	rd->unbind_cb = cb;
	if (enable != NULL) {
		rd->enable_cb = NULL;
		udi_nsr_enable_ack(enable, UDI_STAT_ABORTED);
	}
	nic_stop(rd);
}

static void
nd_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->enable_cb = cb;
	sched(rd);
}

/* A disable has no answer. It wins over an enable that has not ended. */
static void
nd_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_cb_t *enable = rd->enable_cb;

	udi_cb_free(UDI_GCB(cb));
	if (enable != NULL && !rd->enabling) {
		rd->enable_cb = NULL;
		udi_nsr_enable_ack(enable, UDI_OK);
	}
	nic_stop(rd);
}

static void
address_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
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
		/* The complete set to receive from now on starts at address
		 * number `indicator'. Before it are the ones that changed. */
		if (cb->indicator > len / 6) {
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		rd->groups = cb->indicator < len / 6;
		break;
	case UDI_NIC_SET_CURR_MAC:
		if (len >= 6)
			udi_buf_read(cb->data_buf, 0, 6, a);
		if (len < 6 || (a[0] & 1) ||
		    (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) == 0) {
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_memcpy(rd->mac, a, 6);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(address_copied, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->factory_mac, 6, cb->data_buf, 0, len, rd->path);
		return;
	case UDI_NIC_HW_RESET:
		udi_nsr_ctrl_ack(cb, UDI_OK);
		request(rd, REQ_RESTART);
		return;
	default:
		udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* It takes effect shortly after the answer, or with the next enable. */
	udi_nsr_ctrl_ack(cb, UDI_OK);
	request(rd, REQ_FILTER);
}

static void
nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_up && rd->full;
	cb->link_mbps = rd->link_up ? rd->mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = 0;
	cb->tx_underrun = rd->tx_underruns;
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = 0;
	if (reset) {
		rd->tx_packets = rd->tx_errors = rd->tx_discards = 0;
		rd->tx_underruns = 0;
		rd->rx_packets = rd->rx_errors = rd->rx_overruns = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- bind ---------------------------------------------------------------- */

/* The management agent unbinds next, which releases everything. */
static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("npcm_emc: bind failed: %s\n", why);
	rd->busy = FALSE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void attach(rdata_t *rd);

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_time_t t;

	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n < NEVENTS) {
		udi_cb_alloc(got_event_cb, gcb, CB_EVENT, rd->intr_channel[rd->intr]);
		return;
	}
	if (++rd->intr < NINTRS) {
		attach(rd);
		return;
	}
	t.seconds = 0;
	t.nanoseconds = TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->gcb[G_TICK], t);
	rd->ticking = TRUE;
	rd->ready = TRUE;
	rd->busy = FALSE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
bus_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->attached++;
	rd->have_intr[rd->intr] = FALSE;	/* the bridge unmaps it */
	rd->n = 0;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_EVENT, rd->intr_channel[rd->intr]);
}

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *cb = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	cb->interrupt_idx = rd->intr;
	cb->min_event_pend = 2;
	cb->preprocessing_handle = rd->intr_regs[rd->intr];
	udi_intr_attach_req(cb);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel[rd->intr] = channel;
	udi_cb_alloc(got_intr_cb, gcb, CB_INTR, gcb->channel);
}

/* Attach interrupt number rd->intr. */
static void
attach(rdata_t *rd)
{
	udi_channel_spawn(got_intr_channel, rd->bus_gcb, rd->bus_gcb->channel, rd->intr,
			  rd->intr == INTR_TX ? OPS_TX_INTR : OPS_RX_INTR, rd);
}

static void probe_phy(rdata_t *rd, udi_status_t st);

/* Whether there is a PHY at this address: else the bus reads as ones, or in
 * QEMU as zeroes. */
static void
probe_id(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t id;

	if (st != UDI_OK) {
		bind_fail(rd, "the MDIO bus does not work", st);
		return;
	}
	id = (udi_ubit32_t)mii_value(rd, 0) << 16 | mii_value(rd, 1);
	if (id == 0 || id == 0xffffffffUL) {
		if (++rd->phy < 32)
			probe_phy(rd, UDI_OK);
		else
			bind_fail(rd, "no PHY", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("npcm_emc: %02x:%02x:%02x:%02x:%02x:%02x, PHY %08x at "
			 "address %d\n", rd->mac[0], rd->mac[1], rd->mac[2],
			 rd->mac[3], rd->mac[4], rd->mac[5], (unsigned)id, (int)rd->phy);
	attach(rd);
}

static void
probe_phy(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, "the EMC does not reset. Is its clock on?", st);
		return;
	}
	if (rd->fixed) {
		udi_debug_printf("npcm_emc: %02x:%02x:%02x:%02x:%02x:%02x, fixed link at "
				 "%d Mbit/s\n", rd->mac[0], rd->mac[1], rd->mac[2],
				 rd->mac[3], rd->mac[4], rd->mac[5], (int)rd->fixed);
		attach(rd);
		return;
	}
	rd->at[0] = mii_read(rd, PHY_ID1);
	rd->at[1] = mii_read(rd, PHY_ID2);
	script_run(rd, MII_PATIENCE, probe_id);
}

static void
probe_mac(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t high = s_value(rd, rd->at[0]), low = s_value(rd, rd->at[1]);
	udi_ubit8_t *mac = rd->factory_mac;

	mac[0] = (udi_ubit8_t)(high >> 24);
	mac[1] = (udi_ubit8_t)(high >> 16);
	mac[2] = (udi_ubit8_t)(high >> 8);
	mac[3] = (udi_ubit8_t)high;
	mac[4] = (udi_ubit8_t)(low >> 24);
	mac[5] = (udi_ubit8_t)(low >> 16);
	if (st != UDI_OK || (mac[0] & 1) || (high | low >> 16) == 0) {
		bind_fail(rd, "the firmware has not set a station address",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_memcpy(rd->mac, mac, 6);
	rd->mbps = rd->fixed ? rd->fixed : 100;
	rd->full = TRUE;
	/* The firmware may have left the receiver on. */
	stop_emc(rd, probe_phy);
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->page[rd->npages].va = mem;
	rd->page[rd->npages].dmah = h;
	rd->npages++;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->page[rd->npages - 1].bus = sg->scgth_elements.el32p[0].block_busaddr;
	rd->swap = must_swap;
	if (rd->npages < NPAGES) {
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
		return;
	}
	rd->busy = TRUE;
	rd->at[0] = READ(rd, NE_CAM0M);
	rd->at[1] = READ(rd, NE_CAM0L);
	script_run(rd, 0, probe_mac);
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
set_constraints(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 6 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
got_poll_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->poll_regs = h;
	rd->have_poll = TRUE;
	set_constraints(rd);
}

#define PIO_ATTRS	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

static void
got_rx_intr_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs[INTR_RX] = h;
	rd->have_intr[INTR_RX] = TRUE;
	udi_pio_map(got_poll_regs, gcb, REGSET_EMC, 0, NE_REGS, poll_list,
		    NELEM(poll_list), PIO_ATTRS, 0, 0);
}

static void
got_tx_intr_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs[INTR_TX] = h;
	rd->have_intr[INTR_TX] = TRUE;
	udi_pio_map(got_rx_intr_regs, gcb, REGSET_EMC, 0, NE_REGS, rx_intr_list,
		    NELEM(rx_intr_list), PIO_ATTRS, 0, 0);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	rd->have_regs = TRUE;
	udi_pio_map(got_tx_intr_regs, gcb, REGSET_EMC, 0, NE_REGS, tx_intr_list,
		    NELEM(tx_intr_list), PIO_ATTRS, 0, 0);
}

static const char *const attributes[] = { "plat_reg0_size", "emc_fixed_link_mbps" };

static void
got_attribute(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t v = 0;

	if (type == UDI_ATTR_UBIT32 && len == 4)
		v = UDI_ATTR32_GET((udi_ubit8_t *)rd->attr);
	if (rd->n == 0) {
		if (v < NE_ALL_REGS) {
			bind_fail(rd, "too few registers", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->n = 1;
		udi_instance_attr_get(got_attribute, gcb, attributes[1], 0, rd->attr,
				      sizeof (rd->attr));
		return;
	}
	if (len != 0 && v != 10 && v != 100) {
		bind_fail(rd, "a fixed link must have 10 or 100 Mbit/s",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->fixed = (udi_ubit8_t)v;
	udi_pio_map(got_regs, gcb, REGSET_EMC, 0, NE_ALL_REGS, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_script(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->script = mem;
	rd->n = 0;
	udi_instance_attr_get(got_attribute, gcb, attributes[0], 0, rd->attr,
			      sizeof (rd->attr));
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(got_script, gcb, S_SIZE, UDI_MEM_MOVABLE);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->gcb[rd->n] = new_cb;
	if (++rd->n < NGCB)
		udi_cb_alloc(got_gcb, gcb, CB_PLAIN, UDI_NULL_CHANNEL);
	else
		udi_buf_path_alloc(got_path, gcb);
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
	rd->tx_tail = &rd->tx_queue;
	rd->rx_tail = &rd->rx_free;
	rd->n = 0;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_PLAIN, UDI_NULL_CHANNEL);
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
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* ---- unbind -------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *cb = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	cb->interrupt_idx = (udi_index_t)(((rdata_t *)gcb->context)->attached - 1);
	udi_intr_detach_req(cb);
}

/* Detach what is attached, then leave the bus. */
static void
leave_bus(rdata_t *rd)
{
	if (rd->attached)
		udi_cb_alloc(got_detach, rd->gcb[G_AUX], CB_DETACH, rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->attached--;
	leave_bus(rd);
}

/* The EMC is stopped, or the bind failed before it was started. */
static void
teardown(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("npcm_emc: the EMC does not stop\n");
	leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind_mgmt;
	int i;

	if (rd->bound_cb == NULL && rd->gcb[NGCB - 1] != NULL)
		udi_debug_printf("npcm_emc: unbound after %u frames sent, %u "
				 "received, %u restarts\n", (unsigned)rd->tx_packets,
				 (unsigned)rd->rx_packets, (unsigned)rd->restarts);
	tx_release(rd, TRUE);		/* nothing, if the client has unbound */
	free_cbs(rd);
	for (i = 0; i < rd->npages; i++)
		udi_dma_free(rd->page[i].dmah);
	for (i = 0; i < NINTRS; i++) {
		if (rd->intr_channel[i] != UDI_NULL_CHANNEL)
			udi_channel_close(rd->intr_channel[i]);
		if (rd->have_intr[i])
			udi_pio_unmap(rd->intr_regs[i]);
	}
	if (rd->have_poll)
		udi_pio_unmap(rd->poll_regs);
	if (rd->have_regs)
		udi_pio_unmap(rd->regs);
	if (rd->script != NULL)
		udi_mem_free(rd->script);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	for (i = 0; i < NGCB; i++)
		if (rd->gcb[i] != NULL)
			udi_cb_free(rd->gcb[i]);
	rd->bus_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management ---------------------------------------------------------- */

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->ticking)
		udi_timer_cancel(rd->gcb[G_TICK]);
	rd->ticking = FALSE;
	rd->enabled = FALSE;
	rd->unbind_mgmt = cb;
	sched(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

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

#define NATTRS	4

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	static const char hex[] = "0123456789ABCDEF";
	char id[13];
	int i;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		udi_strcpy(a->attr_name, "if_num");
		UDI_ATTR32_SET(a->attr_value, 0);
		a->attr_length = sizeof (udi_ubit32_t);
		a->attr_type = UDI_ATTR_UBIT32;
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->factory_mac[i] >> 4];
			id[2 * i + 1] = hex[rd->factory_mac[i] & 15];
		}
		id[12] = 0;
		set_string(a + 1, "if_media", "eth");
		set_string(a + 2, "identifier", id);
		set_string(a + 3, "address_locator", "0");
		cb->attr_valid_length = NATTRS;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CTRL);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

/* ---- tables -------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, bus_intr_attach_ack,
	bus_intr_detach_ack
};
static udi_intr_handler_ops_t tx_intr_ops = { ignore_channel_event, tx_event_ind };
static udi_intr_handler_ops_t rx_intr_ops = { ignore_channel_event, rx_event_ind };
static udi_nd_ctrl_ops_t ctrl_ops = {
	ignore_channel_event, nd_bind_req, nd_unbind_req, nd_enable_req,
	nd_disable_req, nd_ctrl_req, nd_info_req
};
static udi_nd_tx_ops_t tx_ops = { ignore_channel_event, nd_tx_req, nd_tx_req };
static udi_nd_rx_ops_t rx_ops = { ignore_channel_event, nd_rx_rdy };

static udi_ubit8_t no_flags[8];

static udi_primary_init_t primary = {
	&mgmt_ops, no_flags, 0, NATTRS, sizeof (rdata_t), 0, 0
};

static udi_ops_init_t ops_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, no_flags },
	{ OPS_CTRL, META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ctrl_ops, no_flags },
	{ OPS_TX, META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&tx_ops, no_flags },
	{ OPS_RX, META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rx_ops, no_flags },
	{ OPS_TX_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&tx_intr_ops, no_flags },
	{ OPS_RX_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rx_intr_ops, no_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};

static udi_cb_init_t cb_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_STATUS, META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ CB_TX, META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ CB_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};

static udi_gcb_init_t gcb_list[] = { { CB_PLAIN, 0 }, { 0, 0 } };

udi_init_t udi_init_info = {
	&primary, NULL, ops_list, cb_list, gcb_list, NULL
};
