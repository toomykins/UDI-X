/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_igb/igb.c -- UDI network driver for the Intel 82576 Gigabit
 * Ethernet controller, QEMU's "igb". See PROVENANCE.md. One region, strict
 * C90. One receive and one transmit queue with advanced descriptors, INTx,
 * no offloads. The SR-IOV capability stays off.
 *
 * Register access. The region writes a script of {op, register, a, b} into
 * memory and one trans list, script_list, runs it. A script that waits or
 * whose poll does not succeed at once returns to the region, which resumes it
 * from a timer. Three engines run scripts: CTRL for everything slow, and one
 * each for the two tail registers, so that a slow CTRL script never delays a
 * frame.
 *
 * State. `enabled' is what the client wants and `up' says that the rings run.
 * control() compares the two whenever something ends and starts the next step.
 * The only way to stop the chip is a reset. A transmit hang takes the same
 * path: stop, then start again because the client still wants it.
 *
 * Memory. One DMA page has both rings. The others hold two 2 KiB buffers
 * each. Descriptor i always uses buffer i, and frames are copied.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>
#include "igb_hw.h"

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

/* Ring lengths must be multiples of 8. */
#define NRX		64
#define NTX		32
#define NTXCB		(NTX - 1)	/* a full ring keeps one free */
#define PAGE		4096
#define BUFSZ		2048
#define RX_RING_AT	2048		/* in page 0, after the TX ring */
#define RX_PAGE		1
#define TX_PAGE		(1 + NRX / 2)
#define NPAGES		(1 + NRX / 2 + NTX / 2)

#define MIN_FRAME	14
#define PAD_FRAME	60
#define MAX_FRAME	1514		/* without FCS */
#define MAX_RX_FRAME	(MAX_FRAME + 4)	/* one VLAN tag */
#define MAX_MCAST	128

#define EVENT_CBS	4
#define TICK_MS		500
#define TX_STALL_TICKS	6

/* ---- PIO ------------------------------------------------------------------- */

/* script operations */
#define OP_END		0
#define OP_W32		1	/* [reg] = a */
#define OP_R32		2	/* a = [reg] */
#define OP_RMW		3	/* [reg] = [reg] & a | b */
#define OP_POLL		4	/* until ([reg] & a) == b */
#define OP_GRAB		5	/* set the bits a until they stick */
#define OP_FILL		6	/* a registers from reg on = b */
#define OP_WAIT		7	/* a milliseconds */
#define OP_TRY		8	/* POLL, but go on after TRY_MS */

/* what the trans list returns */
#define ST_DONE		0
#define ST_WAIT		1
#define ST_POLL		2
#define ST_BAD		3

/* The script's memory: word 0 is the byte offset of the current entry. */
#define HDR		16
#define MAX_ENTRIES	200
#define SCRIPT_SIZE	(HDR + 16 * MAX_ENTRIES)
#define POLL_READS	20		/* before a poll goes to sleep */
#define TRY_MS		20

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
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define INI(rd, ra)	{ UDI_PIO_IN_IND + (rd), B4, (ra) }
#define OUTI(rs, ra)	{ UDI_PIO_OUT_IND + (rs), B4, (ra) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define AND(rd, rs)	{ UDI_PIO_AND + (rd), B4, (rs) }
#define OR(rd, rs)	{ UDI_PIO_OR + (rd), B4, (rs) }
#define SUB(rd, rs)	{ UDI_PIO_SUB + (rd), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define STOP(result)	IMM(R6, 0), STM(R6, R7), ENDI(result)
#define NEXT_OP(label)	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(label)

/* R7 current entry, R6 address, R0 op, R1 register, R2 a, R3 b (R6 points to
 * a while an op runs), R4 data, R5 reads left. */
static udi_pio_trans_t script_list[] = {
	IMM(R6, 0), LDM(R6, R7), BR(2),
	LABEL(1),				/* the next entry */
	ADDI(R7, 16),
	LABEL(2),
	MOV(R6, R7), LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 8), LDM(R6, R3),
	ADDI(R6, MINUS(4)), LDM(R6, R2),
	SKIPNZ(R0), BR(10),
	NEXT_OP(11), NEXT_OP(12), NEXT_OP(13), NEXT_OP(14),
	NEXT_OP(15), NEXT_OP(16), NEXT_OP(17), NEXT_OP(14),
	STOP(ST_BAD),
	LABEL(10),
	STOP(ST_DONE),
	LABEL(11),
	OUTI(R2, R1), BR(1),
	LABEL(12),
	INI(R2, R1), STM(R6, R2), BR(1),
	LABEL(13),
	INI(R4, R1), AND(R4, R2), OR(R4, R3), OUTI(R4, R1), BR(1),
	LABEL(14),
	IMM(R5, POLL_READS),
	LABEL(18),
	INI(R4, R1), AND(R4, R2), SUB(R4, R3),
	SKIPNZ(R4), BR(1),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(18),
	STOP(ST_POLL),
	LABEL(15),				/* a retry writes again */
	INI(R4, R1), OR(R4, R2), OUTI(R4, R1),
	MOV(R3, R2), IMM(R5, 1), BR(18),
	LABEL(16),
	OUTI(R3, R1), ADDI(R1, 4),
	ADDI(R2, MINUS(1)), SKIPZ(R2), BR(16),
	BR(1),
	LABEL(17),
	ADDI(R7, 16), STOP(ST_WAIT)
};

/*
 * Interrupt preprocessing. Reading ICR clears it. It also has the causes that
 * are switched off, so only those that IMS enables tell if the interrupt is
 * ours: the line may be shared. All ones: the device is gone.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R2, R_IMS), IN(R0, R_ICR),
	MOV(R1, R0), ADDI(R1, 1), SKIPNZ(R1), BR(9),
	AND(R0, R2), { UDI_PIO_AND_IMM + R0, B4, INT_USED },
	SKIPNZ(R0), BR(9),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define ALL_ONES	0xFFFFFFFFUL
#define BUT(bits)	((udi_ubit32_t)~(bits))	/* for OP_RMW */

/* ---- state ------------------------------------------------------------------- */

struct rdata;

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;
	unsigned	n;		/* entries written */
	udi_boolean_t	busy;
	udi_ubit32_t	poll_ms;	/* the limit for each poll */
	udi_ubit32_t	poll_at, poll_left;
	void		(*done)(struct rdata *, udi_status_t);
} engine_t;
enum { E_CTRL, E_TX, E_RX, NENGINES };

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} page_t;

/* what the CTRL engine is doing */
enum { C_IDLE, C_PROBE, C_LOCK, C_PHY, C_UNLOCK, C_START, C_STOP, C_FILTER,
       C_LINK };

typedef struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*tick_gcb, *status_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached, ticking, running;
	udi_ubit8_t	n_event_cbs, n_init;
	engine_t	eng[NENGINES];
	page_t		page[NPAGES];
	udi_ubit8_t	npages;

	/* the chip */
	int		ctrl;		/* C_... */
	udi_ubit16_t	at[4];		/* entries with values to look at */
	udi_ubit8_t	func;		/* port of the dual controller */
	udi_boolean_t	have_sync, phy_known;
	udi_boolean_t	phy_ok, phy_told;	/* it negotiates; or we said why not */
	udi_ubit8_t	factory_mac[6], mac[6];
	udi_ubit32_t	mta[MTA_WORDS];
	udi_boolean_t	promisc, allmulti, too_many;
	udi_boolean_t	live;		/* not reset since it last ran */
	udi_boolean_t	up;
	udi_boolean_t	starting;	/* start() follows the PHY's turn */
	udi_boolean_t	unsafe;		/* the last reset failed */
	udi_boolean_t	hold;		/* a failure: wait for the tick */
	udi_boolean_t	want_reset, want_filter, want_link, want_phy;
	udi_boolean_t	link, link_told, full;
	udi_ubit32_t	mbps;

	/* the client */
	udi_channel_t	nic_channel, tx_channel, rx_channel;
	udi_index_t	rx_spawn_idx;
	udi_boolean_t	nic_bound, enabled, status_busy;
	udi_nic_cb_t	*enable_cb, *nic_unbind;
	udi_mgmt_cb_t	*unbind;

	/* transmit: prod and cons count modulo NTX */
	udi_nic_tx_cb_t	*tx_idle;	/* not with the client */
	udi_nic_tx_cb_t	*txq_head, *txq_tail;
	udi_nic_tx_cb_t	*tx_cb[NTX];
	udi_ubit8_t	ntxcb, tx_prod, tx_cons, tx_tail;
	udi_ubit8_t	tx_seen, tx_stalled;

	/* receive */
	udi_nic_rx_cb_t	*rx_head, *rx_tail_cb;
	udi_ubit8_t	rx_next, rx_want, rx_tail;
	udi_boolean_t	rx_copying, rx_looping;

	udi_ubit32_t	tx_packets, rx_packets, rx_errors, tx_discards, rx_overruns;
	udi_ubit32_t	n_intr, n_resets;
} rdata_t;

/* UDI guarantees no more than 4000 bytes. */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];

static void control(rdata_t *rd);
static void ctrl_done(rdata_t *rd, udi_status_t st);
static void probed(rdata_t *rd);
static void teardown(rdata_t *rd);
static void tx_start(rdata_t *rd);
static void rx_poll(rdata_t *rd);

/* Descriptors are little-endian whatever the processor is. */
static udi_ubit32_t
get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

static void
put_desc(udi_ubit8_t *p, udi_ubit32_t w0, udi_ubit32_t w1, udi_ubit32_t w2,
	 udi_ubit32_t w3)
{
	udi_ubit32_t w[4];
	int i;

	w[0] = w0;
	w[1] = w1;
	w[2] = w2;
	w[3] = w3;
	for (i = 0; i < DESC_SIZE; i++)
		p[i] = (udi_ubit8_t)(w[i / 4] >> 8 * (i % 4) & 0xFF);
}

static udi_ubit8_t *
txd(rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->page[0].va + DESC_SIZE * i;
}

static udi_ubit8_t *
rxd(rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->page[0].va + RX_RING_AT + DESC_SIZE * i;
}

/* ---- scripts ------------------------------------------------------------------- */

static udi_ubit16_t
op(engine_t *e, udi_ubit32_t what, udi_ubit32_t reg, udi_ubit32_t a, udi_ubit32_t b)
{
	udi_ubit32_t *w = e->mem + HDR / 4 + 4 * e->n;

	udi_assert(e->n < MAX_ENTRIES);
	w[0] = what;
	w[1] = reg;
	w[2] = a;
	w[3] = b;
	return (udi_ubit16_t)e->n++;
}

static udi_ubit32_t
value(engine_t *e, udi_ubit16_t entry)
{
	return e->mem[HDR / 4 + 4 * entry + 2];
}

static void script_ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		       udi_ubit16_t result);

static engine_t *
engine_of(rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < NENGINES - 1 && rd->eng[i].gcb != gcb; i++)
		;
	return &rd->eng[i];
}

static void
resume(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	udi_pio_trans(script_ran, gcb, rd->regs, 0, NULL, engine_of(rd, gcb)->mem);
}

static void
resume_after(engine_t *e, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = ms % 1000 * 1000000UL;
	udi_timer_start(resume, e->gcb, t);
}

static void
script_ran(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	engine_t *e = engine_of(rd, gcb);
	udi_ubit32_t at = e->mem[0];

	(void)buf;
	if (st == UDI_OK && result == ST_WAIT) {
		resume_after(e, e->mem[at / 4 - 2]);
		return;
	}
	if (st == UDI_OK && result == ST_POLL) {
		if (e->poll_at != at) {
			e->poll_at = at;
			e->poll_left = e->mem[at / 4] == OP_TRY ? TRY_MS : e->poll_ms;
		}
		if (e->poll_left > 0) {
			e->poll_left--;
			resume_after(e, 1);
			return;
		}
		if (e->mem[at / 4] == OP_TRY) {
			e->mem[0] = at + 16;
			resume(gcb);
			return;
		}
		if (rd->ctrl != C_LOCK && !rd->unsafe)
			udi_debug_printf("udi_igb: register %04x timed out\n",
					 (unsigned)e->mem[at / 4 + 1]);
		st = UDI_STAT_TIMEOUT;
	}
	if (st == UDI_OK && result != ST_DONE)
		st = UDI_STAT_HW_PROBLEM;
	e->busy = FALSE;
	(*e->done)(rd, st);
}

static void
run(rdata_t *rd, int which, udi_ubit32_t poll_ms,
    void (*done)(rdata_t *, udi_status_t))
{
	engine_t *e = &rd->eng[which];

	udi_assert(!e->busy);
	(void)op(e, OP_END, 0, 0, 0);
	e->n = 0;
	e->mem[0] = HDR;
	e->poll_at = 0;
	e->poll_ms = poll_ms;
	e->done = done;
	e->busy = TRUE;
	resume(e->gcb);
}

static void
run_ctrl(rdata_t *rd, int what, udi_ubit32_t poll_ms)
{
	rd->ctrl = what;
	run(rd, E_CTRL, poll_ms, ctrl_done);
}

/* ---- the chip -------------------------------------------------------------------- */

/* Stop all DMA and reset. Afterwards the chip has reloaded its settings and
 * its address from the NVM and no interrupt is enabled. */
static void
reset(rdata_t *rd, int what)
{
	engine_t *e = &rd->eng[E_CTRL];

	rd->live = TRUE;
	rd->phy_ok = FALSE;
	op(e, OP_RMW, R_CTRL, ALL_ONES, CTRL_GIO_DIS);
	op(e, OP_W32, R_IMC, ALL_ONES, 0);
	op(e, OP_W32, R_RCTL, 0, 0);
	op(e, OP_W32, R_TCTL, TCTL_PSP, 0);
	op(e, OP_TRY, R_STATUS, STATUS_GIO_ON, 0);
	op(e, OP_WAIT, 0, 10, 0);		/* for frames under way */
	op(e, OP_RMW, R_CTRL_EXT, BUT(CTRL_EXT_DRV), 0);
	op(e, OP_RMW, R_CTRL, ALL_ONES, CTRL_RST);
	op(e, OP_WAIT, 0, 5, 0);
	op(e, OP_POLL, R_CTRL, CTRL_RST, 0);
	op(e, OP_TRY, R_EECD, EECD_AUTO_RD, EECD_AUTO_RD);
	op(e, OP_W32, R_IMC, ALL_ONES, 0);
	op(e, OP_R32, R_ICR, 0, 0);
	rd->at[0] = op(e, OP_R32, R_STATUS, 0, 0);
	rd->at[1] = op(e, OP_R32, R_CTRL_EXT, 0, 0);
	rd->at[2] = op(e, OP_R32, R_RAL0, 0, 0);
	rd->at[3] = op(e, OP_R32, R_RAH0, 0, 0);
	run_ctrl(rd, what, 100);
}

/*
 * A reset leaves the PHY without a link until it negotiates again. The PHY is
 * shared with the firmware: SWSM guards SW_FW_SYNC, which says who uses it. If
 * the locks are not free the rest goes on and the tick tries again.
 */
static void
lock_phy(rdata_t *rd)
{
	engine_t *e = &rd->eng[E_CTRL];

	rd->live = TRUE;
	rd->want_phy = rd->have_sync = FALSE;
	op(e, OP_POLL, R_SWSM, SWSM_SMBI, 0);
	op(e, OP_GRAB, R_SWSM, SWSM_SWESMBI, 0);
	rd->at[0] = op(e, OP_R32, R_SW_FW_SYNC, 0, 0);
	run_ctrl(rd, C_LOCK, 50);
}

static udi_ubit16_t
use_mdic(engine_t *e, udi_ubit32_t command)
{
	op(e, OP_W32, R_MDIC, command | MDIC_PHY1, 0);
	op(e, OP_POLL, R_MDIC, MDIC_READY, MDIC_READY);
	return op(e, OP_R32, R_MDIC, 0, 0);
}

static void
start_phy(rdata_t *rd)
{
	engine_t *e = &rd->eng[E_CTRL];

	rd->have_sync = TRUE;
	op(e, OP_RMW, R_SW_FW_SYNC, ALL_ONES, SYNC_PHY(rd->func));
	rd->at[0] = use_mdic(e, MDIC_REG(PHY_ID1) | MDIC_READ);
	rd->at[1] = use_mdic(e, MDIC_REG(PHY_ID2) | MDIC_READ);
	/* This also ends a power down. What it offers is up to the NVM. */
	rd->at[2] = use_mdic(e, MDIC_REG(PHY_BMCR) | MDIC_WRITE | BMCR_AUTONEG |
			     BMCR_RESTART);
	run_ctrl(rd, C_PHY, 10);
}

static void
unlock_phy(rdata_t *rd)
{
	engine_t *e = &rd->eng[E_CTRL];

	if (rd->have_sync)
		op(e, OP_RMW, R_SW_FW_SYNC, BUT(SYNC_PHY(rd->func)), 0);
	op(e, OP_RMW, R_SWSM, BUT(SWSM_SMBI | SWSM_SWESMBI), 0);
	run_ctrl(rd, C_UNLOCK, 0);
}

/* The part of a script that sets the receive filters. */
static void
filters(rdata_t *rd, engine_t *e)
{
	const udi_ubit8_t *m = rd->mac;
	udi_ubit32_t rctl = RCTL_EN | RCTL_BAM | RCTL_SECRC;
	int i;

	op(e, OP_W32, R_RAH0, 0, 0);		/* invalid while it changes */
	op(e, OP_W32, R_RAL0, get32(m), 0);
	op(e, OP_W32, R_RAH0, m[4] | (udi_ubit32_t)m[5] << 8 | RAH_AV, 0);
	for (i = 0; i < MTA_WORDS; i++)
		op(e, OP_W32, R_MTA + 4 * i, rd->mta[i], 0);
	if (rd->promisc)
		rctl |= RCTL_UPE | RCTL_MPE;
	if (rd->allmulti || rd->too_many)
		rctl |= RCTL_MPE;
	op(e, OP_W32, R_RCTL, rctl, 0);
}

static void
start(rdata_t *rd)
{
	engine_t *e = &rd->eng[E_CTRL];
	udi_ubit32_t bus = rd->page[0].bus;
	int i;

	udi_memset(rd->page[0].va, 0, PAGE);
	for (i = 0; i < NRX; i++)
		put_desc(rxd(rd, i), rd->page[RX_PAGE + i / 2].bus + i % 2 * BUFSZ,
			 0, 0, 0);
	udi_dma_mem_barrier(rd->page[0].dmah);
	rd->tx_prod = rd->tx_cons = rd->tx_tail = rd->tx_seen = rd->tx_stalled = 0;
	rd->rx_next = 0;
	rd->rx_want = rd->rx_tail = NRX - 1;

	rd->live = TRUE;
	rd->want_reset = rd->want_filter = rd->want_link = FALSE;
	/* The PHY negotiates and the MAC follows it. No pause frames. */
	op(e, OP_RMW, R_CTRL, BUT(CTRL_GIO_DIS | CTRL_FRCSPD | CTRL_FRCDPX |
	   CTRL_RFCE | CTRL_TFCE | CTRL_VME), CTRL_SLU);
	op(e, OP_RMW, R_CTRL_EXT, ALL_ONES, CTRL_EXT_DRV);
	op(e, OP_W32, R_FCT, 0, 0);
	op(e, OP_W32, R_FCTTV, 0, 0);
	/* No further addresses, one receive queue, no checksums. */
	op(e, OP_FILL, R_RA_REST, 30, 0);
	op(e, OP_FILL, R_RA2, 16, 0);
	op(e, OP_FILL, R_UTA, UTA_WORDS, 0);
	op(e, OP_W32, R_MRQC, 0, 0);
	op(e, OP_W32, R_RXCSUM, 0, 0);
	/* Transmit. Queue 0 is on after a reset. It takes its settings when it
	 * is switched on, and the receive tail only after that. */
	op(e, OP_W32, R_TXDCTL, 0, 0);
	op(e, OP_W32, R_TDBAL, bus, 0);
	op(e, OP_W32, R_TDBAH, 0, 0);
	op(e, OP_W32, R_TDLEN, NTX * DESC_SIZE, 0);
	op(e, OP_W32, R_TDWBAL, 0, 0);
	op(e, OP_W32, R_TDWBAH, 0, 0);
	op(e, OP_W32, R_TDH, 0, 0);
	op(e, OP_W32, R_TDT, 0, 0);
	op(e, OP_W32, R_TXDCTL, TXDCTL_THRESH | QUEUE_ENABLE, 0);
	op(e, OP_POLL, R_TXDCTL, QUEUE_ENABLE, QUEUE_ENABLE);
	op(e, OP_W32, R_TCTL, TCTL_EN | TCTL_PSP | TCTL_RETRY, 0);
	/* receive */
	op(e, OP_W32, R_RXDCTL, 0, 0);
	op(e, OP_W32, R_RDBAL, bus + RX_RING_AT, 0);
	op(e, OP_W32, R_RDBAH, 0, 0);
	op(e, OP_W32, R_RDLEN, NRX * DESC_SIZE, 0);
	op(e, OP_W32, R_SRRCTL, SRRCTL_2K_ADV, 0);
	op(e, OP_W32, R_RDH, 0, 0);
	op(e, OP_W32, R_RDT, 0, 0);
	op(e, OP_W32, R_RXDCTL, RXDCTL_THRESH | QUEUE_ENABLE, 0);
	op(e, OP_POLL, R_RXDCTL, QUEUE_ENABLE, QUEUE_ENABLE);
	/* The queues raise a cause only through a valid IVAR entry, INTx or
	 * not. */
	op(e, OP_W32, R_GPIE, 0, 0);
	op(e, OP_W32, R_IVAR0, IVAR0_QUEUE0, 0);
	op(e, OP_W32, R_EITR0, EITR_US(50), 0);
	filters(rd, e);
	op(e, OP_W32, R_RDT, NRX - 1, 0);
	op(e, OP_R32, R_ICR, 0, 0);
	op(e, OP_W32, R_IMS, INT_USED, 0);
	rd->at[0] = op(e, OP_R32, R_STATUS, 0, 0);
	run_ctrl(rd, C_START, 50);
}

/* ---- link state ------------------------------------------------------------------ */

static void tell_link(rdata_t *rd);

static void
got_status(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled || rd->enable_cb != NULL) {
		udi_cb_free(new_cb);
		control(rd);
		return;
	}
	rd->link_told = rd->link;
	s->event = rd->link ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	tell_link(rd);
}

static void
tell_link(rdata_t *rd)
{
	if (!rd->enabled || rd->enable_cb != NULL || rd->status_busy ||
	    rd->link_told == rd->link)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(got_status, rd->status_gcb, CB_NIC_STATUS, rd->nic_channel);
}

static void
set_link(rdata_t *rd, udi_ubit32_t status)
{
	udi_boolean_t link = (status & STATUS_LU) != 0;

	if (link) {
		rd->full = (status & STATUS_FD) != 0;
		rd->mbps = STATUS_SPEED(status) == 0 ? 10 :
			   STATUS_SPEED(status) == 1 ? 100 : 1000;
	}
	if (link && !rd->link)
		udi_debug_printf("udi_igb: link up, %u Mb/s %s duplex\n",
				 (unsigned)rd->mbps, rd->full ? "full" : "half");
	if (!link && rd->link)
		udi_debug_printf("udi_igb: link down\n");
	rd->link = link;
	tell_link(rd);
}

/* ---- transmit --------------------------------------------------------------------- */

/* Give a chain of cbs to the client, or keep it if there is none. */
static void
tx_return(rdata_t *rd, udi_nic_tx_cb_t *head)
{
	udi_nic_tx_cb_t *cb;

	if (head == NULL)
		return;
	if (rd->enabled && rd->enable_cb == NULL) {
		udi_nsr_tx_rdy(head);
		return;
	}
	for (cb = head; cb->chain != NULL; cb = cb->chain)
		;
	cb->chain = rd->tx_idle;
	rd->tx_idle = head;
}

static void
tx_told(rdata_t *rd, udi_status_t st)
{
	(void)st;
	if (rd->up)
		tx_start(rd);
	else
		control(rd);
}

/* Put queued frames on the ring and tell the chip. */
static void
tx_start(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb, *bad = NULL;
	engine_t *e = &rd->eng[E_TX];
	page_t *page;
	udi_ubit8_t *slot;
	udi_size_t len, padded;
	int i;

	/* Without a link the frames wait in the queue. */
	while (rd->up && rd->link && (cb = rd->txq_head) != NULL &&
	       (rd->tx_prod + 1) % NTX != rd->tx_cons) {
		rd->txq_head = cb->chain;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (len < MIN_FRAME || len > MAX_FRAME) {
			rd->tx_discards++;
			cb->chain = bad;
			bad = cb;
			continue;
		}
		cb->chain = NULL;
		i = rd->tx_prod;
		page = &rd->page[TX_PAGE + i / 2];
		slot = (udi_ubit8_t *)page->va + i % 2 * BUFSZ;
		udi_buf_read(cb->tx_buf, 0, len, slot);
		padded = len < PAD_FRAME ? PAD_FRAME : len;
		if (padded > len)	/* nothing of an old frame */
			udi_memset(slot + len, 0, padded - len);
		udi_dma_mem_barrier(page->dmah);
		put_desc(txd(rd, i), page->bus + i % 2 * BUFSZ, 0,
			 TXD_COMMAND | (udi_ubit32_t)padded, TXD_PAYLEN(padded));
		rd->tx_cb[i] = cb;
		rd->tx_prod = (udi_ubit8_t)((i + 1) % NTX);
	}
	if (rd->up && !e->busy && rd->tx_tail != rd->tx_prod) {
		udi_dma_mem_barrier(rd->page[0].dmah);
		rd->tx_tail = rd->tx_prod;
		op(e, OP_W32, R_TDT, rd->tx_tail, 0);
		run(rd, E_TX, 0, tx_told);
	}
	tx_return(rd, bad);
}

static void
tx_reclaim(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head;

	udi_dma_mem_barrier(rd->page[0].dmah);
	while (rd->tx_cons != rd->tx_prod &&
	       (get32(txd(rd, rd->tx_cons) + 12) & TXD_DD)) {
		*end = rd->tx_cb[rd->tx_cons];
		end = &(*end)->chain;
		rd->tx_cb[rd->tx_cons] = NULL;
		rd->tx_cons = (udi_ubit8_t)((rd->tx_cons + 1) % NTX);
		rd->tx_packets++;
	}
	*end = NULL;
	tx_return(rd, head);
}

/* The chip has stopped: what was on the ring is lost. */
static void
tx_drop_ring(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, *cb;
	int i;

	for (i = 0; i < NTX; i++)
		if ((cb = rd->tx_cb[i]) != NULL) {
			rd->tx_cb[i] = NULL;
			cb->chain = head;
			head = cb;
			rd->tx_discards++;
		}
	rd->tx_prod = rd->tx_cons = rd->tx_tail = 0;
	tx_return(rd, head);
}

static void
tx_drop_queue(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = rd->txq_head, *cb;

	for (cb = head; cb != NULL; cb = cb->chain)
		rd->tx_discards++;
	rd->txq_head = NULL;
	tx_return(rd, head);
}

static void
nd_tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->enabled) {
		/* The client returns unused cbs, or was too late. */
		tx_return(rd, cb);
		return;
	}
	if (rd->txq_head == NULL)
		rd->txq_head = cb;
	else
		rd->txq_tail->chain = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->txq_tail = cb;
	tx_start(rd);
}

/* ---- receive ------------------------------------------------------------------------ */

static void
rx_told(rdata_t *rd, udi_status_t st)
{
	(void)st;
	if (rd->up)
		rx_poll(rd);
	else
		control(rd);
}

/* Descriptor rx_next goes back to the chip. The write-back has replaced the
 * buffer's address. */
static void
rx_recycle(rdata_t *rd)
{
	int i = rd->rx_next;

	put_desc(rxd(rd, i), rd->page[RX_PAGE + i / 2].bus + i % 2 * BUFSZ, 0, 0, 0);
	rd->rx_want = (udi_ubit8_t)i;
	rd->rx_next = (udi_ubit8_t)((i + 1) % NRX);
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = buf;
	rd->rx_copying = FALSE;
	if (rd->up)
		rx_recycle(rd);
	/* (Otherwise start() makes a new ring. It waits for this copy.) */
	if (rd->enabled && rd->enable_cb == NULL) {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	} else {
		cb->chain = rd->rx_head;
		if (rd->rx_head == NULL)
			rd->rx_tail_cb = cb;
		rd->rx_head = cb;
	}
	if (!rd->up)
		control(rd);
	else if (!rd->rx_looping)
		rx_poll(rd);
}

static void
rx_poll(rdata_t *rd)
{
	engine_t *e = &rd->eng[E_RX];
	udi_nic_rx_cb_t *cb;
	udi_ubit8_t *d, *data;
	udi_ubit32_t status, len;
	page_t *page;

	if (rd->rx_looping)
		return;
	rd->rx_looping = TRUE;
	while (rd->up && !rd->rx_copying) {
		udi_dma_mem_barrier(rd->page[0].dmah);
		d = rxd(rd, rd->rx_next);
		if (!(get32(d + 8) & RXD_DD))
			break;
		/* The rest is valid only if it is read after DD. */
		udi_dma_mem_barrier(rd->page[0].dmah);
		status = get32(d + 8);
		len = get32(d + 12) & 0xFFFF;
		if (!(status & RXD_EOP) || (status & RXD_ERRORS) ||
		    len < MIN_FRAME || len > MAX_RX_FRAME) {
			rd->rx_errors++;
			rx_recycle(rd);
			continue;
		}
		if ((cb = rd->rx_head) == NULL)
			break;			/* nd_rx_rdy() goes on */
		rd->rx_head = cb->chain;
		page = &rd->page[RX_PAGE + rd->rx_next / 2];
		udi_dma_mem_barrier(page->dmah);
		data = (udi_ubit8_t *)page->va + rd->rx_next % 2 * BUFSZ;
		cb->chain = NULL;
		cb->rx_status = 0;
		cb->rx_valid = 0;
		cb->addr_match = !(data[0] & 1) ? UDI_NIC_RX_EXACT :
				 (data[0] & data[1] & data[2] & data[3] & data[4] &
				  data[5]) == 0xFF ? UDI_NIC_RX_BROADCAST :
				 UDI_NIC_RX_HASH;
		if (rd->promisc && !(data[0] & 1))
			cb->addr_match = UDI_NIC_RX_UNKNOWN;
		rd->rx_copying = TRUE;
		udi_buf_write(rx_copied, UDI_GCB(cb), data, len, cb->rx_buf, 0,
			      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0,
			      rd->path);
	}
	rd->rx_looping = FALSE;
	if (rd->up && !e->busy && rd->rx_tail != rd->rx_want) {
		udi_dma_mem_barrier(rd->page[0].dmah);
		rd->rx_tail = rd->rx_want;
		op(e, OP_W32, R_RDT, rd->rx_tail, 0);
		run(rd, E_RX, 0, rx_told);
	}
}

static void
nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->rx_head == NULL)
		rd->rx_head = cb;
	else
		rd->rx_tail_cb->chain = cb;
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->rx_tail_cb = cb;
	rx_poll(rd);
}

/* ---- control ------------------------------------------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_igb: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
enable_answer(rdata_t *rd, udi_status_t st)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *tx;

	rd->enable_cb = NULL;
	if (cb == NULL)
		return;
	if (st != UDI_OK)
		rd->enabled = FALSE;
	udi_nsr_enable_ack(cb, st);
	if (st == UDI_OK) {
		tx = rd->tx_idle;
		rd->tx_idle = NULL;
		tx_return(rd, tx);
	}
}

/* All flows have ended: finish the unbind that waits for it. */
static void
idle(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->nic_unbind;
	udi_nic_rx_cb_t *rx;
	udi_nic_tx_cb_t *tx;

	if (cb != NULL) {
		/* The transmit cbs are ours, and so are the receive cbs that
		 * the client has not got back. */
		while ((rx = rd->rx_head) != NULL) {
			rd->rx_head = rx->chain;
			if (rx->rx_buf != NULL)
				udi_buf_free(rx->rx_buf);
			udi_cb_free(UDI_GCB(rx));
		}
		while ((tx = rd->tx_idle) != NULL) {
			rd->tx_idle = tx->chain;
			if (tx->tx_buf != NULL)
				udi_buf_free(tx->tx_buf);
			udi_cb_free(UDI_GCB(tx));
		}
		udi_channel_close(rd->tx_channel);
		udi_channel_close(rd->rx_channel);
		rd->nic_unbind = NULL;
		rd->nic_bound = FALSE;
		udi_nsr_unbind_ack(cb, UDI_OK);
	}
	if (rd->unbind != NULL)
		teardown(rd);
}

/* Take the next step towards what the client wants. */
static void
control(rdata_t *rd)
{
	udi_boolean_t quiet;

	if (rd->ctrl != C_IDLE)
		return;
	quiet = !rd->eng[E_TX].busy && !rd->eng[E_RX].busy && !rd->rx_copying;
	if (!rd->enabled) {
		if (rd->live)
			reset(rd, C_STOP);
		else if (quiet && !rd->status_busy)
			idle(rd);
		return;
	}
	if (rd->hold)
		return;
	if (rd->live && (!rd->up || rd->want_reset)) {
		rd->up = FALSE;
		if (!rd->unsafe)
			udi_debug_printf("udi_igb: reset\n");
		rd->n_resets++;
		reset(rd, C_STOP);
	} else if (!rd->live) {
		if (quiet) {
			rd->starting = TRUE;
			lock_phy(rd);	/* goes on with start() */
		}
	} else if (rd->want_phy) {
		lock_phy(rd);
	} else if (rd->want_filter) {
		rd->want_filter = FALSE;
		filters(rd, &rd->eng[E_CTRL]);
		run_ctrl(rd, C_FILTER, 0);
	} else if (rd->want_link) {
		rd->want_link = FALSE;
		rd->at[0] = op(&rd->eng[E_CTRL], OP_R32, R_STATUS, 0, 0);
		run_ctrl(rd, C_LINK, 0);
	}
}

/* The client leaves or pauses. */
static void
disable(rdata_t *rd)
{
	enable_answer(rd, UDI_STAT_ABORTED);
	rd->enabled = rd->up = rd->hold = FALSE;
	rd->link = rd->link_told = FALSE;
	tx_drop_queue(rd);
	control(rd);
}

static void
identified(rdata_t *rd, udi_status_t st)
{
	engine_t *e = &rd->eng[E_CTRL];
	udi_ubit32_t status = value(e, rd->at[0]), lo = value(e, rd->at[2]);
	udi_ubit32_t hi = value(e, rd->at[3]);
	udi_ubit8_t *m = rd->mac;
	int i;

	if (st != UDI_OK || status == ALL_ONES) {
		bind_fail(rd, "no reset", UDI_STAT_HW_PROBLEM);
		return;
	}
	if ((value(e, rd->at[1]) & CTRL_EXT_MODE) != 0) {
		bind_fail(rd, "not a copper port", UDI_STAT_CANNOT_BIND);
		return;
	}
	for (i = 0; i < 4; i++)
		m[i] = (udi_ubit8_t)(lo >> 8 * i & 0xFF);
	m[4] = (udi_ubit8_t)(hi & 0xFF);
	m[5] = (udi_ubit8_t)(hi >> 8 & 0xFF);
	if (!(hi & RAH_AV) || (m[0] & 1) ||
	    (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) == 0) {
		bind_fail(rd, "no valid Ethernet address", UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_memcpy(rd->factory_mac, m, 6);
	rd->func = (udi_ubit8_t)(STATUS_FUNC(status) & 1);
	probed(rd);
}

/* A CTRL script has ended. */
static void
ctrl_done(rdata_t *rd, udi_status_t st)
{
	engine_t *e = &rd->eng[E_CTRL];
	udi_ubit32_t v;
	int was = rd->ctrl;

	rd->ctrl = C_IDLE;
	switch (was) {
	case C_PROBE:
		rd->live = FALSE;	/* and it has never seen our memory */
		identified(rd, st);
		return;
	case C_LOCK:
		if (st == UDI_OK && !(value(e, rd->at[0]) & 0x10001UL *
				      SYNC_PHY(rd->func))) {
			start_phy(rd);
			return;
		}
		if (!rd->phy_told)
			udi_debug_printf("udi_igb: the PHY is not free\n");
		rd->phy_told = TRUE;
		if (st == UDI_OK || e->mem[0] != HDR) {
			unlock_phy(rd);		/* we have the first lock */
			return;
		}
		break;
	case C_PHY:
		v = value(e, rd->at[0]) | value(e, rd->at[1]) | value(e, rd->at[2]);
		rd->phy_ok = st == UDI_OK && !(v & MDIC_ERROR);
		if (!rd->phy_ok && !rd->phy_told)
			udi_debug_printf("udi_igb: the PHY does not answer\n");
		if (rd->phy_ok && !rd->phy_known)
			udi_debug_printf("udi_igb: PHY %04x%04x\n",
				(unsigned)(value(e, rd->at[0]) & 0xFFFF),
				(unsigned)(value(e, rd->at[1]) & 0xFFFF));
		rd->phy_told = !rd->phy_ok;
		rd->phy_known |= rd->phy_ok;
		unlock_phy(rd);
		return;
	case C_UNLOCK:
		break;
	case C_START:
		if (st != UDI_OK) {
			rd->hold = rd->enabled && rd->enable_cb == NULL;
			enable_answer(rd, st);
			break;
		}
		rd->up = rd->enabled;
		enable_answer(rd, UDI_OK);
		if (rd->up) {
			set_link(rd, value(e, rd->at[0]));
			tx_start(rd);
			rx_poll(rd);
		}
		break;
	case C_STOP:
		if (st != UDI_OK && !rd->unsafe)
			udi_debug_printf("udi_igb: reset failed\n");
		rd->live = FALSE;
		rd->unsafe = st != UDI_OK;
		rd->link = FALSE;
		tx_drop_ring(rd);
		if (rd->unsafe) {
			rd->hold = rd->enabled && rd->enable_cb == NULL;
			rd->live = rd->hold;	/* then reset again */
			enable_answer(rd, UDI_STAT_HW_PROBLEM);
		}
		tell_link(rd);
		break;
	case C_LINK:
		if (rd->up) {
			set_link(rd, value(e, rd->at[0]));
			tx_start(rd);
		}
		break;
	default:				/* C_FILTER */
		break;
	}
	/* A running chip also gets here, when the tick tries the PHY again. If
	 * the client has restarted meanwhile, it needs a reset first. */
	if ((was == C_LOCK || was == C_UNLOCK) && rd->starting) {
		rd->starting = FALSE;
		if (rd->enabled) {
			start(rd);
			return;
		}
	}
	control(rd);
}

/* ---- interrupts and the timer ---------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t cause = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (!rd->up)
		return;
	if (cause & INT_RXO)
		rd->rx_overruns++;
	if (cause & (INT_RXDW | INT_RXDMT0 | INT_RXO))
		rx_poll(rd);
	if (cause & INT_TXDW) {
		tx_reclaim(rd);
		tx_start(rd);
	}
	if (cause & INT_LSC) {
		rd->want_link = TRUE;
		control(rd);
	}
}

/* Look after everything that a lost interrupt or a hung transmitter would
 * leave undone. */
static void
tick(void *context, udi_ubit32_t missed)
{
	rdata_t *rd = context;

	(void)missed;
	rd->hold = FALSE;
	if (!rd->up) {
		if (rd->enabled)
			control(rd);
		return;
	}
	rx_poll(rd);
	tx_reclaim(rd);
	tx_start(rd);
	if (rd->tx_cons == rd->tx_prod || rd->tx_cons != rd->tx_seen || !rd->link)
		rd->tx_stalled = 0;
	else if (++rd->tx_stalled >= TX_STALL_TICKS) {
		udi_debug_printf("udi_igb: the transmitter hangs\n");
		rd->want_reset = TRUE;
	}
	rd->tx_seen = rd->tx_cons;
	rd->want_link = TRUE;
	rd->want_phy = !rd->phy_ok;
	control(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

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
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	page_t *p = &rd->page[rd->npages];

	(void)gap;
	(void)must_swap;			/* all accesses are by byte */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->va = mem;
	p->dmah = h;
	rd->npages++;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (rd->npages < NPAGES)
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, PAGE, 0);
	else
		reset(rd, C_PROBE);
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
got_pio(udi_cb_t *gcb, udi_pio_handle_t h)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 7 }	/* the rings */
	};
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(rd->regs, udi_pio_handle_t)) {
		rd->regs = h;
		udi_pio_map(got_pio, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, intr_list,
			    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN |
			    UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	rd->intr_regs = h;
	udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints, attrs,
				     NELEM(attrs), 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->eng[rd->n_init++].mem = mem;
	if (rd->n_init < NENGINES)
		udi_mem_alloc(got_mem, gcb, SCRIPT_SIZE, UDI_MEM_MOVABLE);
	else
		udi_pio_map(got_pio, gcb, UDI_PCI_BAR_0, 0, REG_SIZE, script_list,
			    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN |
			    UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->n_init = 0;
	udi_mem_alloc(got_mem, gcb, SCRIPT_SIZE, UDI_MEM_MOVABLE);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->n_init < NENGINES)
		rd->eng[rd->n_init++].gcb = new_cb;
	else if (rd->tick_gcb == NULL)
		rd->tick_gcb = new_cb;
	else {
		rd->status_gcb = new_cb;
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
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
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

/* The chip and its address are known. */
static void
probed(rdata_t *rd)
{
	const udi_ubit8_t *m = rd->mac;

	udi_debug_printf("udi_igb: 82576 port %d, %02x:%02x:%02x:%02x:%02x:%02x\n",
			 rd->func, m[0], m[1], m[2], m[3], m[4], m[5]);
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
	t.seconds = TICK_MS / 1000;
	t.nanoseconds = TICK_MS % 1000 * 1000000UL;
	rd->ticking = TRUE;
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

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ---------------------------------------------------------------------------------- */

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
	udi_channel_close(rd->intr_channel);
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

/* The chip is quiet and no flow is left. */
static void
teardown(rdata_t *rd)
{
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->bus_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	if (rd->unsafe)			/* the chip may still write to it */
		udi_debug_printf("udi_igb: no reset, DMA memory lost\n");
	for (i = 0; i < rd->npages && !rd->unsafe; i++)
		udi_dma_free(rd->page[i].dmah);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	for (i = 0; i < NENGINES; i++) {
		if (rd->eng[i].mem != NULL)
			udi_mem_free(rd->eng[i].mem);
		if (rd->eng[i].gcb != NULL)
			udi_cb_free(rd->eng[i].gcb);
	}
	if (rd->tick_gcb != NULL)
		udi_cb_free(rd->tick_gcb);
	if (rd->status_gcb != NULL)
		udi_cb_free(rd->status_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_igb: unbound after %u interrupts, %u resets\n",
			 (unsigned)rd->n_intr, (unsigned)rd->n_resets);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_nic network driver ------------------------------------------------------------------ */

static void
nd_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *tx = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb = UDI_MCB(gcb, udi_nic_bind_cb_t);

	new_cb->context = rd;
	tx->tx_buf = NULL;
	tx->chain = rd->tx_idle;
	rd->tx_idle = tx;
	if (++rd->ntxcb < NTXCB) {
		udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, rd->tx_channel);
		return;
	}
	cb->media_type = UDI_NIC_GIGETHER;
	cb->min_pdu_size = 0;			/* the usual ones */
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = MAX_MCAST;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
got_rx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->rx_channel = channel;
	rd->ntxcb = 0;
	udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, rd->tx_channel);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->tx_channel = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, rd->rx_spawn_idx,
			  OPS_RX, rd);
}

static void
nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->running || rd->nic_bound || rd->unbind != NULL) {
		udi_nsr_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->nic_bound = TRUE;
	/* nothing of an earlier client */
	rd->promisc = rd->allmulti = rd->too_many = FALSE;
	udi_memset(rd->mta, 0, sizeof rd->mta);
	udi_memcpy(rd->mac, rd->factory_mac, 6);
	rd->nic_channel = UDI_GCB(cb)->channel;
	rd->rx_spawn_idx = rx_idx;
	udi_channel_spawn(got_tx_channel, UDI_GCB(cb), rd->nic_channel, tx_idx,
			  OPS_TX, rd);
}

static void
nd_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->nic_unbind = cb;
	disable(rd);
}

static void
nd_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->enabled || rd->nic_unbind != NULL) {
		udi_nsr_enable_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->enabled = TRUE;
	rd->enable_cb = cb;
	if (rd->unsafe)
		rd->live = TRUE;	/* the reset has failed: once more */
	control(rd);
}

static void
nd_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));	/* this request has no answer */
	disable(rd);
}

/* The complete new set of addresses is in the buffer, from `indicator' on.
 * With RCTL.MO = 0 the table is indexed by the upper 12 bits. */
static udi_status_t
set_multicast(rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_size_t n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0, i;
	udi_ubit8_t a[6];
	unsigned h;

	if (cb->indicator > n)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_memset(rd->mta, 0, sizeof rd->mta);
	rd->too_many = n - cb->indicator > MAX_MCAST;
	for (i = cb->indicator; i < n && !rd->too_many; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		if (!(a[0] & 1))
			continue;
		h = (unsigned)a[4] >> 4 | (unsigned)a[5] << 4;
		rd->mta[h >> 5] |= 1UL << (h & 31);
	}
	return UDI_OK;
}

static udi_status_t
set_mac(rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_ubit8_t a[6];

	if (cb->data_buf == NULL || cb->data_buf->buf_size != 6)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_buf_read(cb->data_buf, 0, 6, a);
	if ((a[0] & 1) || (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) == 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_memcpy(rd->mac, a, 6);
	return UDI_OK;
}

static void
mac_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

/* The answer does not wait for the registers, which follow at once. */
static void
nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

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
		st = set_multicast(rd, cb);
		break;
	case UDI_NIC_SET_CURR_MAC:
		st = set_mac(rd, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(mac_copied, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->factory_mac, 6, cb->data_buf, 0,
			      cb->data_buf != NULL ? cb->data_buf->buf_size : 0,
			      rd->path);
		return;
	case UDI_NIC_HW_RESET:
		if (!rd->up)
			st = UDI_STAT_INVALID_STATE;
		else
			rd->want_reset = TRUE;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	udi_nsr_ctrl_ack(cb, st);
	if (st == UDI_OK) {
		/* Also if not `up': start() may have read the old settings. */
		rd->want_filter = TRUE;
		control(rd);
	}
}

static void
nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link;
	cb->is_full_duplex = rd->link && rd->full;
	cb->link_mbps = rd->link ? rd->mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = 0;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = 0;
	cb->tx_underrun = 0;
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = 0;
	if (reset_statistics)
		rd->tx_packets = rd->rx_packets = rd->rx_errors =
			rd->tx_discards = rd->rx_overruns = 0;
	udi_nsr_info_ack(cb);
}

/* ---- management -------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
string_attr(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = (udi_ubit8_t)(udi_strlen(v) + 1);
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
		string_attr(&a[1], "if_media", "eth");
		for (i = 0; i < 12; i++)
			id[i] = hex[rd->factory_mac[i / 2] >> (i % 2 ? 0 : 4) & 15];
		id[12] = 0;
		string_attr(&a[2], "identifier", id);
		string_attr(&a[3], "address_locator", "0");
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
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	rd->running = FALSE;
	if (rd->ticking)
		udi_timer_cancel(rd->tick_gcb);
	rd->ticking = FALSE;
	disable(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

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
static udi_nd_ctrl_ops_t nd_ctrl_ops = {
	nd_channel_event_ind, nd_bind_req, nd_unbind_req, nd_enable_req,
	nd_disable_req, nd_ctrl_req, nd_info_req
};
static udi_nd_tx_ops_t nd_tx_ops = {
	nd_channel_event_ind, nd_tx_req, nd_tx_req
};
static udi_nd_rx_ops_t nd_rx_ops = {
	nd_channel_event_ind, nd_rx_rdy
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 4, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_CTRL, META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nd_ctrl_ops, op_flags },
	{ OPS_TX, META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nd_tx_ops, op_flags },
	{ OPS_RX, META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&nd_rx_ops, op_flags },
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
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
