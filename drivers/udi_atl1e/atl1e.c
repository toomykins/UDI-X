/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_atl1e/atl1e.c -- UDI network driver (ND) for the Atheros
 * L1E/L2E Ethernet controllers (AR8121, AR8113, AR8114).
 *
 * Written from a separate hardware description (see PROVENANCE.md).
 * Section numbers (§n) refer to that description.  Strict ISO C90, one region.
 *
 * Structure
 *   Register access goes through one generic PIO trans list, a tiny
 *   "register script" interpreter (vm_list): the region builds a script
 *   of 16-byte entries {op, offset, a, b} in movable memory and runs it
 *   with one udi_pio_trans.  Ops: write 8/16/32, read 32 (into the entry),
 *   poll 32 (mask/expect, bounded), read-modify-write 32, wait, end.  A
 *   wait ends the trans with result 1; the region sleeps with a UDI timer
 *   and resumes the script (the original host's PIO DELAY is a no-op, so
 *   millisecond waits must be timers).  A poll that runs out ends with
 *   result 2; the region retries it after 1 ms until the run's budget.
 *   Engines, each with its own gcb and script memory, keep independent
 *   flows from sharing a control block: CTRL (probe, bring-up, link,
 *   filter, reset), TX (doorbell + consumer index), RX (page valid bytes).
 *
 *   Interrupts: a preprocessing list (isr_list) does §7.3 steps 1-3 at
 *   interrupt level and folds the ISR into the 16-bit intr_result; the
 *   region does steps 4-7 and ungates (ISR = 0) with vm_list label 1.
 *
 *   DMA (§6.5): seven 4 KiB grants below 4 GiB.  A: 64-entry TPD ring at
 *   0, RX mailboxes at 1024/1056, TX CMB word at 1088.  B, C: RX pages
 *   (P = 2048).  D-G: TX bounce slots, two of 2 KiB each.  Frames are
 *   copied: TX into a slot (one TPD per frame), RX out of the page.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>

#include "atl1e_hw.h"

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define ATL_META_BUS	1
#define ATL_META_NIC	2

#define ATL_OPS_DEV	1
#define ATL_OPS_CTRL	2
#define ATL_OPS_TX	3
#define ATL_OPS_RX	4
#define ATL_OPS_IRQ	5

#define ATL_CB_BUS_BIND		1
#define ATL_CB_INTR		2
#define ATL_CB_INTR_EVENT	3
#define ATL_CB_NIC_STATUS	4
#define ATL_CB_NIC_TX		5
#define ATL_CB_GCB		6
#define ATL_CB_NIC_RX		7	/* listed only (UDI101_ERRATA E5) */

/* ---- sizes ------------------------------------------------------------ */

#define ATL_TPD_COUNT		64
#define ATL_RX_PAGE		2048	/* P (§6.3) */
#define ATL_GRANT		4096
#define ATL_NGRANT		7	/* A, B, C, D..G */
#define ATL_NSLOT		8	/* TX bounce slots, 2 KiB each */
#define ATL_SLOT_SIZE		2048
#define ATL_MBOX0_OFF		1024
#define ATL_MBOX1_OFF		1056
#define ATL_TXCMB_OFF		1088
#define ATL_MTU			1500
#define ATL_MAX_FRAME		(ATL_MTU + 22)	/* 1522 (§8.3) */
#define ATL_NUM_INTR_EVENT_CBS	4

/*
 * §12 item 16: one early sighting of the RX sequence number skipping
 * forward suggested the chip might count frames it drops when no page
 * is free.  Measured on the EeePC's L2E rev A (ATL_DIAG_STALL, 6 forced
 * overflows: ISR bit 4 raised, frames lost, sequence skipped 0): it
 * does not.  A skip is therefore a real desync, and the default is the
 * safe mode (0): any mismatch is a full reset, as the source drivers
 * do.  Tolerant (1), kept as an option for untested variants: a forward
 * skip of at most ATL_RX_SEQ_MAXSKIP with an otherwise plausible header
 * counts as dropped frames.
 */
#ifndef ATL_RX_SEQ_TOLERANT
#define ATL_RX_SEQ_TOLERANT	0
#endif
#define ATL_RX_SEQ_MAXSKIP	64

/*
 * Housekeeping period (link poll, RX/TX safety net, TX watchdog of 5
 * periods).  ATL_DIAG=1 logs, once per period while anything happened:
 * interrupt events received, and how often the tick itself found RX
 * records or TX completions waiting -- i.e. work no interrupt reported.
 * With working interrupts the "found" counts stay near 0.
 */
#ifndef ATL_TICK_MS
#define ATL_TICK_MS		1000
#endif
#ifndef ATL_DIAG
#define ATL_DIAG		0
#endif
/*
 * ATL_DIAG_STALL=n (needs ATL_DIAG): forced-overflow test for spec §12
 * item 16.  Every n-th tick the driver stops draining RX for one tick
 * period, so the chip runs out of pages under a modest flood.  After
 * the stall it logs the frames received, the sequence numbers skipped
 * (tolerant mode; safe mode logs "out of step" and resets instead) and
 * how many interrupt events carried ISR bit 3 (RX FIFO overflow) and
 * bit 4 (no host RX page).  Use with e.g. ATL_TICK_MS=100: a 100 ms
 * stall every n x 100 ms.
 */
#ifndef ATL_DIAG_STALL
#define ATL_DIAG_STALL		0
#endif

/* §7.2: recommended mask */
#define ATL_IMR_VAL		ATL_IMR_NORMAL

/* ---- the register-script interpreter ---------------------------------- */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4
#define OP_POLL		5
#define OP_RMW		6
#define OP_WAIT		7
#define OP_R16		8

#define VM_HDR		16	/* header: pc, (unused), poll loops, unused */
#define VM_MAXENT	96
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	200	/* register reads per poll round */

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2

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
/* Rd := Rs */
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/*
 * Labels 1..7 are start labels; internal branch targets use 8 and up.
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
 */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),				/* pc = hdr[0] */
	LABEL(8),				/* fetch */
	MOV(R6, R7),
	LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	ADDI(R6, MINUS(4)),			/* R6 = &entry.a */
	SKIPNZ(R0), BR(20),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(21),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(22),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(23),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(24),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(25),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(26),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(27),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(29),
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* W16 */
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(23),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(24),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(29),				/* R16: entry.a = [off] */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(25),				/* POLL: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(26),				/* RMW: [off] = [off] & a | b */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
	LABEL(27),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(20),				/* END */
	ENDI(VM_DONE),
	LABEL(1),				/* ungate: ISR = 0 (§7.3 9) */
	IMM(R0, 0),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, ATL_ISR },
	ENDI(0)
};

/*
 * Interrupt preprocessing (§7.3 steps 1-3).  Result folded into 16 bits:
 * bits 12:0 = ISR 12:0, bit 13 = ISR 16 (RX), bit 14 = ISR 17 (TX),
 * bit 15 = ISR 28 (PCIe link down).
 */
#define IR_RX		((1U << 13) | ATL_ISR_RXF_OV | ATL_ISR_HOST_RXF0_OV)
#define IR_TX		((1U << 14) | ATL_ISR_TXF_UR)
#define IR_LINK		(ATL_ISR_PHY | ATL_ISR_MANUAL)
#define IR_FATAL	((1U << 15) | ATL_ISR_DMAR_TO | ATL_ISR_DMAW_TO)

static udi_pio_trans_t isr_list[] = {
	/* 0: arming; touches nothing, raises no event */
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),		/* normal, flow-ctl, overrun */
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, ATL_ISR },
	MOV(R1, R0), { UDI_PIO_SHIFT_RIGHT + R1, B4, 31 },
	SKIPZ(R1), BR(9),			/* gated: not ours (now) */
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, ATL_IMR_VAL & 0xFFFF },
	MOV(R2, R0), { UDI_PIO_SHIFT_RIGHT + R2, B4, 16 },
	{ UDI_PIO_AND_IMM + R2, B4, ATL_IMR_VAL >> 16 },
	{ UDI_PIO_OR + R1, B4, R2 },
	SKIPNZ(R1), BR(9),			/* nothing enabled pending */
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, ATL_ISR_PHY },
	SKIPZ(R1), BR(10),			/* PHY: read reg 0x13 first */
	LABEL(11),
	IMM(R2, 0x8000), { UDI_PIO_SHIFT_LEFT + R2, B4, 16 },
	MOV(R1, R0), { UDI_PIO_OR + R1, B4, R2 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, ATL_ISR },	/* ack + gate */
	MOV(R3, R0), { UDI_PIO_AND_IMM + R3, B4, 0x1FFF },
	MOV(R2, R0), { UDI_PIO_SHIFT_RIGHT + R2, B4, 16 },
	{ UDI_PIO_AND_IMM + R2, B4, 3 }, { UDI_PIO_SHIFT_LEFT + R2, B4, 13 },
	{ UDI_PIO_OR + R3, B4, R2 },
	MOV(R2, R0), { UDI_PIO_SHIFT_RIGHT + R2, B4, 28 },
	{ UDI_PIO_AND_IMM + R2, B4, 1 }, { UDI_PIO_SHIFT_LEFT + R2, B4, 15 },
	{ UDI_PIO_OR + R3, B4, R2 },
	{ UDI_PIO_END, B2, R3 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(10),				/* MDIO read of PHY reg 0x13 */
	IMM(R4, (ATL_PHY_INT_STAT | 0xE0)),	/* (0x13 << 16 | 0xE00000) >> 16 */
	{ UDI_PIO_SHIFT_LEFT + R4, B4, 16 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R4, B4, ATL_MDIO_CTRL },
	IMM(R5, 1000),
	LABEL(12),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R4, B4, ATL_MDIO_CTRL },
	{ UDI_PIO_SHIFT_RIGHT + R4, B4, 16 },
	{ UDI_PIO_AND_IMM + R4, B4, 0x0880 },	/* busy (27), start (23) */
	SKIPNZ(R4), BR(11),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(12),
	BR(11)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

#define ENG_CTRL	0
#define ENG_TX		1
#define ENG_RX		2
#define ENG_STAT	3	/* status-cb allocation (no scripts) */
#define ENG_TICK	4	/* the repeating 1 s timer (no scripts) */
#define ENG_N		5

struct atl_rdata;
typedef void atl_done_t(struct atl_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_pio_handle_t pio;		/* handle of the running script */
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	atl_done_t	*done;
} atl_eng_t;

/* CTRL engine operations (a step machine each) */
#define C_NONE		0
#define C_PROBE		1
#define C_ENABLE	2
#define C_LINK		3
#define C_FILTER	4
#define C_RESET		5
#define C_DISABLE	6

#define REQ_LINK	0x1
#define REQ_FILTER	0x2
#define REQ_RESET	0x4

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} atl_grant_t;

typedef struct atl_rdata {
	udi_cb_t	*bind_gcb;	/* parent bind flow (channel event) */
	udi_cb_t	*active_cb;
	udi_pio_handle_t vm;		/* BAR0 */
	udi_pio_handle_t isr;		/* BAR0, interrupt preprocessing */
	udi_pio_handle_t cfg;		/* PCI configuration space */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;	/* for receive buffers */
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_index_t	init_i;
	atl_eng_t	eng[ENG_N];
	atl_grant_t	g[ATL_NGRANT];

	/* chip */
	udi_ubit8_t	rev;
	udi_boolean_t	l2e_b, l1e, eeprom;
	udi_ubit8_t	dmar, dmaw;
	udi_ubit8_t	mac[6];
	udi_boolean_t	mac_ok;

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_ubit8_t	req;
	udi_ubit16_t	e_tmp[4];	/* entry indices of reads */
	udi_ubit32_t	mac_ctrl;	/* last MAC_CTRL written */
	udi_boolean_t	promisc, allmulti;

	/* NIC side */
	udi_channel_t	nic_ctrl_ch, tx_channel, rx_channel;
	udi_index_t	rx_chan_index;
	udi_nic_cb_t	*enable_cb;
	udi_boolean_t	enabled, up, link_up, link_reported, status_busy;
	udi_ubit32_t	link_mbps;
	udi_boolean_t	link_full;

	/* TX */
	udi_nic_tx_cb_t	*tx_free;	/* our cbs not handed to the NSR */
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*txq_head, *txq_tail;	/* waiting for link/slot */
	udi_nic_tx_cb_t	*tpd_cb[ATL_TPD_COUNT];
	udi_ubit8_t	tpd_slot[ATL_TPD_COUNT];
	udi_ubit16_t	tx_prod, tx_cons;
	udi_ubit8_t	slot_free[ATL_NSLOT];
	udi_ubit8_t	n_slot_free;
	udi_boolean_t	tx_again;
	udi_ubit16_t	tx_cons_seen;
	udi_ubit8_t	tx_stall_ticks;

	/* RX */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	udi_ubit8_t	rx_page;
	udi_ubit32_t	rx_off;
	udi_ubit16_t	rx_seq;
	udi_boolean_t	rx_busy, rx_more, rx_flip;
	udi_ubit32_t	rx_gen;		/* bumped by every ring reset */
	udi_ubit32_t	rx_cb_gen, rx_cb_stride;	/* copy in flight */
	udi_ubit16_t	rx_cb_flags;
	udi_boolean_t	want_disable;

	/* counters */
	udi_ubit32_t	tx_packets, rx_packets, rx_errors, rx_discards;
	udi_ubit32_t	tx_discards, resets, rx_seq_skips;
	udi_ubit32_t	d_intr, d_tick_rx, d_tick_tx;	/* ATL_DIAG */
	udi_ubit32_t	d_ticks, d_skipped, d_isr3, d_isr4, d_rx0, d_sk0;
	udi_boolean_t	d_stall;
} atl_rdata_t;

static void ctrl_sched(atl_rdata_t *rd);
static void ctrl_step(atl_rdata_t *rd, udi_status_t st);
static void tx_kick(atl_rdata_t *rd);
static void tx_start_queued(atl_rdata_t *rd);
static void rx_kick(atl_rdata_t *rd);
static void link_report(atl_rdata_t *rd);
static void bind_continue(atl_rdata_t *rd);

/* ---- little-endian helpers ---------------------------------------------- */

static udi_ubit32_t
get_le32(const void *p)
{
	const udi_ubit8_t *b = p;

	return (udi_ubit32_t)b[0] | ((udi_ubit32_t)b[1] << 8) |
	       ((udi_ubit32_t)b[2] << 16) | ((udi_ubit32_t)b[3] << 24);
}

static void
put_le32(void *p, udi_ubit32_t v)
{
	udi_ubit8_t *b = p;

	b[0] = v & 0xFF;
	b[1] = (v >> 8) & 0xFF;
	b[2] = (v >> 16) & 0xFF;
	b[3] = (v >> 24) & 0xFF;
}

/* ---- script building and running ---------------------------------------- */

static void
s_begin(atl_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(atl_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(e->n < VM_MAXENT - 1);
	w = e->mem + VM_HDR / 4 + 4 * e->n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return e->n++;
}

#define W32(e, o, v)	s_op((e), OP_W32, (o), (v), 0)
#define W16(e, o, v)	s_op((e), OP_W16, (o), (v), 0)
#define W8(e, o, v)	s_op((e), OP_W8, (o), (v), 0)
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define R16(e, o)	s_op((e), OP_R16, (o), 0, 0)
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))
#define RMW(e, o, and, or) s_op((e), OP_RMW, (o), (and), (or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)

/* value an R32 entry read */
static udi_ubit32_t
s_val(atl_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

/* §5.1: MDIO write and read (read: returns the R32 entry) */
static void
s_mdio_w(atl_eng_t *e, udi_ubit32_t reg, udi_ubit32_t val)
{
	W32(e, ATL_MDIO_CTRL, (val & 0xFFFF) | (reg << 16) | 0x00C00000);
	POLL(e, ATL_MDIO_CTRL, ATL_MDIO_START | ATL_MDIO_BUSY, 0);
}

static udi_ubit16_t
s_mdio_r(atl_eng_t *e, udi_ubit32_t reg)
{
	W32(e, ATL_MDIO_CTRL, (reg << 16) | 0x00E00000);
	POLL(e, ATL_MDIO_CTRL, ATL_MDIO_START | ATL_MDIO_BUSY, 0);
	return R32(e, ATL_MDIO_CTRL);
}

static atl_eng_t *
eng_of(atl_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < ENG_N; i++)
		if (rd->eng[i].gcb == gcb)
			return &rd->eng[i];
	udi_assert(0);
	return NULL;
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	atl_rdata_t *rd = gcb->context;
	atl_eng_t *e = eng_of(rd, gcb);

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(atl_eng_t *e, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, e->gcb, t);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	atl_rdata_t *rd = gcb->context;
	atl_eng_t *e = eng_of(rd, gcb);
	udi_ubit32_t pc;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		pc = e->mem[0];
		eng_wait(e, e->mem[pc / 4 - 2]);	/* the WAIT entry's a */
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT && e->poll_ms > 0) {
		e->poll_ms--;
		e->mem[0] -= 16;			/* re-run that poll */
		eng_wait(e, 1);
		return;
	}
	if (st == UDI_OK && result != VM_DONE) {
		udi_debug_printf("atl1e: script failed (%d) at entry %d\n",
				 (int)result,
				 (int)((e->mem[0] - VM_HDR) / 16 - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script on handle pio; done(rd, status) when finished. */
static void
eng_run(atl_rdata_t *rd, atl_eng_t *e, udi_pio_handle_t pio,
	udi_ubit32_t poll_ms, atl_done_t *done)
{
	udi_assert(!e->busy);
	s_op(e, OP_END, 0, 0, 0);
	e->mem[0] = VM_HDR;
	e->mem[1] = 0;
	e->mem[2] = VM_POLL_LOOPS;
	e->mem[3] = 0;
	e->busy = TRUE;
	e->pio = pio;
	e->poll_ms = poll_ms;
	e->done = done;
	(void)rd;
	udi_pio_trans(eng_trans_done, e->gcb, pio, 0, NULL, e->mem);
}

/* ---- CTRL engine: probe (§3.1) --------------------------------------- */

static void
mac_from_regs(atl_rdata_t *rd, udi_ubit32_t lo, udi_ubit32_t hi)
{
	rd->mac[0] = (hi >> 8) & 0xFF;
	rd->mac[1] = hi & 0xFF;
	rd->mac[2] = (lo >> 24) & 0xFF;
	rd->mac[3] = (lo >> 16) & 0xFF;
	rd->mac[4] = (lo >> 8) & 0xFF;
	rd->mac[5] = lo & 0xFF;
	rd->mac_ok = (rd->mac[0] & 1) == 0 &&
		     (rd->mac[0] | rd->mac[1] | rd->mac[2] | rd->mac[3] |
		      rd->mac[4] | rd->mac[5]) != 0;
	if (!rd->mac_ok) {
		/* §4.1 step 5: a locally administered fallback */
		udi_debug_printf("atl1e: no usable MAC address, using a "
				 "locally administered one\n");
		rd->mac[0] = 0x02; rd->mac[1] = 0x00; rd->mac[2] = 0x4C;
		rd->mac[3] = 0x31; rd->mac[4] = 0x45; rd->mac[5] = 0x01;
	}
}

/* §5.2 PHY reset and initialisation */
static void
s_phy_init(atl_rdata_t *rd, atl_eng_t *e)
{
	static const udi_ubit16_t dbg[5][2] = {
		{ 0x0B, 0xBC00 }, { 0x00, 0x02EF }, { 0x12, 0x4C04 },
		{ 0x04, 0x8BBB }, { 0x05, 0x2C46 }
	};
	int i;

	W16(e, ATL_GPHY_CTRL, ATL_GPHY_RST1);
	WAIT(e, 2);
	W16(e, ATL_GPHY_CTRL, ATL_GPHY_RST2);
	WAIT(e, 2);
	for (i = 0; i < 5; i++) {
		s_mdio_w(e, ATL_PHY_DBG_ADDR, dbg[i][0]);
		s_mdio_w(e, ATL_PHY_DBG_DATA, dbg[i][1]);
	}
	WAIT(e, 1);
	s_mdio_w(e, ATL_PHY_INT_EN, 0x0C00);
	s_mdio_w(e, ATL_PHY_ANAR, 0x0DE1);
	if (rd->l1e)
		s_mdio_w(e, ATL_PHY_GBCR, 0x0200);
	else if (!rd->l2e_b)
		s_mdio_w(e, ATL_PHY_GBCR, 0x0000);
	s_mdio_w(e, ATL_PHY_BMCR, 0x9200);	/* 25 ms budget (§5.1) */
}

/* §3.2 MAC soft reset */
static void
s_soft_reset(atl_eng_t *e)
{
	RMW(e, ATL_PCIE_MAGIC, 0xFFFFFFFFU, ATL_PCIE_MAGIC_BIT);
	W32(e, ATL_MASTER_CTRL, ATL_MASTER_RESET_VAL);
	WAIT(e, 1);
	POLL(e, ATL_MASTER_CTRL, ATL_MASTER_SOFT_RST, 0);
	POLL(e, ATL_IDLE_STATUS, 0xFFFFFFFFU, 0);
}

static void
probe_step(atl_rdata_t *rd, udi_status_t st)
{
	atl_eng_t *e = &rd->eng[ENG_CTRL];

	if (st != UDI_OK) {
		udi_debug_printf("atl1e: probe step %d failed\n",
				 (int)rd->cstep);
		rd->cop = C_NONE;
		udi_channel_event_complete(UDI_MCB(rd->active_cb,
				udi_channel_event_cb_t), UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (rd->cstep++) {
	case 0:
		/* §3.1 step 2; revision (§1.2); PCIe caps (§4.1, §3.4) */
		s_begin(e);
		W32(e, 0x44, 0);
		WAIT(e, 1);
		rd->e_tmp[0] = R32(e, 0x08);
		rd->e_tmp[1] = R32(e, 0x58);
		rd->e_tmp[2] = R32(e, 0x60);
		eng_run(rd, e, rd->cfg, 0, ctrl_step);
		break;
	case 1: {
		udi_ubit32_t dc = s_val(e, rd->e_tmp[2]);

		rd->rev = s_val(e, rd->e_tmp[0]) & 0xFF;
		rd->l2e_b = rd->rev >= ATL_REV_L2E_B;
		rd->eeprom = (s_val(e, rd->e_tmp[1]) & 0xFF00) == 0x6C00;
		rd->dmaw = (udi_ubit8_t)((dc >> 5) & 7);
		rd->dmar = (udi_ubit8_t)((dc >> 12) & 7);
		if (rd->dmaw > 3) rd->dmaw = 3;
		if (rd->dmar > 3) rd->dmar = 3;
		s_begin(e);
		rd->e_tmp[0] = R32(e, ATL_PHY_STATUS);
		eng_run(rd, e, rd->vm, 0, ctrl_step);
		break; }
	case 2:
		rd->l1e = !rd->l2e_b &&
			  (s_val(e, rd->e_tmp[0]) & ATL_PHY_STATUS_L1E) != 0;
		/* §3.1 steps 4-7 */
		s_begin(e);
		s_phy_init(rd, e);
		s_soft_reset(e);
		RMW(e, ATL_SPI_FLASH_CTRL, ~ATL_SPI_VPD_EN, 0);
		if (rd->eeprom) {
			RMW(e, ATL_TWSI_CTRL, 0xFFFFFFFFU, ATL_TWSI_SW_LOAD);
			POLL(e, ATL_TWSI_CTRL, ATL_TWSI_SW_LOAD, 0);
		}
		rd->e_tmp[0] = R32(e, ATL_MAC_ADDR_LO);
		rd->e_tmp[1] = R32(e, ATL_MAC_ADDR_HI);
		W32(e, ATL_IMR, 0);
		eng_run(rd, e, rd->vm, 1000, ctrl_step);
		break;
	default:
		mac_from_regs(rd, s_val(e, rd->e_tmp[0]),
			      s_val(e, rd->e_tmp[1]));
		udi_debug_printf("atl1e: rev 0x%02x %s, mac "
				 "%02x:%02x:%02x:%02x:%02x:%02x\n",
				 rd->rev, rd->l1e ? "L1E" :
				 rd->l2e_b ? "L2E-B" : "L2E-A",
				 rd->mac[0], rd->mac[1], rd->mac[2],
				 rd->mac[3], rd->mac[4], rd->mac[5]);
		rd->cop = C_NONE;
		bind_continue(rd);
		ctrl_sched(rd);
		break;
	}
}

/* ---- CTRL engine: bring-up (§3.3) -------------------------------------- */

static void
rings_reset(atl_rdata_t *rd)
{
	udi_ubit8_t *a = rd->g[0].va;
	int i;

	udi_memset(a, 0, ATL_GRANT);
	udi_memset(rd->g[1].va, 0, ATL_GRANT);
	udi_memset(rd->g[2].va, 0, ATL_GRANT);
	rd->tx_prod = rd->tx_cons = rd->tx_cons_seen = 0;
	rd->tx_stall_ticks = 0;
	rd->rx_page = 0;
	rd->rx_off = 0;
	rd->rx_seq = 0;
	rd->rx_flip = FALSE;
	rd->rx_gen++;
	rd->rx_busy = FALSE;
	for (i = 0; i < ATL_NSLOT; i++)
		rd->slot_free[i] = (udi_ubit8_t)i;
	rd->n_slot_free = ATL_NSLOT;
	udi_dma_mem_barrier(rd->g[0].dmah);
}

static udi_ubit32_t
mac_ctrl_value(atl_rdata_t *rd, udi_boolean_t on)
{
	udi_ubit32_t v = ATL_MAC_BCAST | ATL_MAC_ADD_CRC | ATL_MAC_PAD |
			 ATL_MAC_PREAMBLE7;

	if (rd->promisc)
		v |= ATL_MAC_PROMISC;
	if (rd->allmulti)
		v |= ATL_MAC_ALLMULTI;
	if (on) {
		v |= ATL_MAC_TX_EN | ATL_MAC_RX_EN | ATL_MAC_TX_FLOW |
		     ATL_MAC_RX_FLOW;
		if (rd->link_full)
			v |= ATL_MAC_DUPLEX;
		v |= rd->link_mbps == 1000 ? ATL_MAC_SPEED_1000
					   : ATL_MAC_SPEED_10_100;
	}
	return v;
}

static void
s_bringup(atl_rdata_t *rd, atl_eng_t *e)
{
	udi_ubit32_t lo, hi;

	lo = ((udi_ubit32_t)rd->mac[2] << 24) | ((udi_ubit32_t)rd->mac[3] << 16)
	     | ((udi_ubit32_t)rd->mac[4] << 8) | rd->mac[5];
	hi = ((udi_ubit32_t)rd->mac[0] << 8) | rd->mac[1];
	rd->link_up = FALSE;
	rd->link_mbps = 0;
	rd->mac_ctrl = mac_ctrl_value(rd, FALSE);

	RMW(e, ATL_PCIE_MAGIC, 0xFFFFFFFFU, ATL_PCIE_MAGIC_BIT);
	W32(e, ATL_MCAST_HASH0, 0);
	W32(e, ATL_MCAST_HASH1, 0);
	W32(e, ATL_MAC_CTRL, rd->mac_ctrl);
	W32(e, ATL_ISR, 0xFFFFFFFFU);
	W32(e, ATL_MAC_ADDR_LO, lo);
	W32(e, ATL_MAC_ADDR_HI, hi);
	R32(e, ATL_WOL_CTRL);
	W32(e, ATL_WOL_CTRL, 0);
	/* rings (§3.3 step 9) */
	W32(e, ATL_RING_ADDR_HI, 0);
	W32(e, ATL_TPD_ADDR_LO, rd->g[0].bus);
	W32(e, ATL_TPD_RING_COUNT, ATL_TPD_COUNT);
	W32(e, ATL_TX_CMB_ADDR_LO, rd->g[0].bus + ATL_TXCMB_OFF);
	W32(e, ATL_RXF0_PAGE0_ADDR, rd->g[1].bus);
	W32(e, ATL_RXF0_PAGE1_ADDR, rd->g[2].bus);
	W32(e, ATL_RXF0_PAGE0_MBOX, rd->g[0].bus + ATL_MBOX0_OFF);
	W32(e, ATL_RXF0_PAGE1_MBOX, rd->g[0].bus + ATL_MBOX1_OFF);
	W8(e, ATL_RXF0_PAGE0_VALID, 1);
	W8(e, ATL_RXF0_PAGE1_VALID, 1);
	W32(e, ATL_RXF_PAGE_SIZE, ATL_RX_PAGE);
	W32(e, ATL_LOAD_PTR, 1);
	/* moderation, triggers (steps 10-12) */
	W16(e, ATL_IM_TIMER_TX, 100);
	W16(e, ATL_IM_TIMER_RX, 100);
	W32(e, ATL_MASTER_CTRL, ATL_MASTER_RUN_VAL);
	W16(e, ATL_TRIG_RRD_TH, 1);
	W16(e, ATL_TRIG_TPD_TH, ATL_TPD_COUNT / 2);
	W16(e, ATL_TRIG_RX_TIMER, 4);
	W16(e, ATL_TRIG_TX_TIMER, 133);
	W16(e, ATL_INT_CLEAR_TIMER, 50000U);
	W32(e, ATL_MAX_FRAME_SIZE, ATL_MAX_FRAME);
	/* TX queue (step 14) */
	if (!rd->l2e_b) {
		W32(e, ATL_TX_EARLY_TH, (ATL_MAX_FRAME + 7) / 8);
		W16(e, ATL_TXQ_CTRL_HI, 128U << rd->dmar);
	}
	W16(e, ATL_TXQ_CTRL, 0x0065);
	/* RX queue (step 15; pause thresholds left at reset values) */
	if (!rd->l2e_b)
		W16(e, ATL_RXQ_JUMBO_TH, ((ATL_MAX_FRAME + 7) / 8) | (1U << 11));
	W32(e, ATL_RSS_IDT0, 0);
	W32(e, ATL_RSS_BASE_CPU, 0);
	W32(e, ATL_RXQ_CTRL, ATL_RXQ_RUN_VAL);
	/* DMA (step 16): RX CMB (mailboxes) on, TX CMB off */
	W32(e, ATL_DMA_CTRL, 0x00200000U | ((udi_ubit32_t)rd->dmar << 4) |
	    ((udi_ubit32_t)rd->dmaw << 7) | 0x400 | 0x4 | (15U << 11) |
	    (4U << 16));
	W32(e, ATL_SMB_TIMER, 0);
	rd->e_tmp[0] = R32(e, ATL_ISR);		/* step 18, checked after */
	W32(e, ATL_ISR, 0x7FFFFFFFU);
	W32(e, ATL_ISR, 0);
	W32(e, ATL_IMR, ATL_IMR_VAL);
	R32(e, ATL_MASTER_CTRL);		/* flush */
	RMW(e, ATL_MASTER_CTRL, 0xFFFFFFFFU, ATL_MASTER_MANUAL_INT);
}

/* §9 quiesce (Linux style: mask, soft reset) */
static void
s_quiesce(atl_eng_t *e)
{
	W32(e, ATL_IMR, 0);
	W32(e, ATL_ISR, 0xFFFFFFFFU);
	R32(e, ATL_IMR);			/* flush */
	s_soft_reset(e);
	WAIT(e, 1);
}

static void tx_release_all(atl_rdata_t *rd);

static void
enable_step(atl_rdata_t *rd, udi_status_t st)
{
	atl_eng_t *e = &rd->eng[ENG_CTRL];
	udi_nic_cb_t *cb;

	if (st == UDI_OK && rd->cstep == 1 &&
	    (s_val(e, rd->e_tmp[0]) & ATL_ISR_PHY_LINKDOWN))
		st = UDI_STAT_HW_PROBLEM;	/* §3.3 step 18 */
	if (st != UDI_OK || rd->cstep == 1) {
		rd->cop = C_NONE;
		rd->up = st == UDI_OK;
		if (st != UDI_OK)
			udi_debug_printf("atl1e: bring-up failed\n");
		cb = rd->enable_cb;
		rd->enable_cb = NULL;
		if (cb != NULL) {
			udi_nic_tx_cb_t *t = rd->tx_free;

			rd->enabled = st == UDI_OK;
			udi_nsr_enable_ack(cb, st);
			if (st == UDI_OK && t != NULL) {
				/* hand the NSR our Tx CBs */
				rd->tx_free = NULL;
				udi_nsr_tx_rdy(t);
			}
		}
		if (st == UDI_OK)
			rx_kick(rd);
		link_report(rd);
		ctrl_sched(rd);
		return;
	}
	rd->cstep++;
	rings_reset(rd);
	s_begin(e);
	s_bringup(rd, e);
	eng_run(rd, e, rd->vm, 25, ctrl_step);
}

/* Full reset (§9): quiesce, release TX, bring up again. */
static void
reset_step(atl_rdata_t *rd, udi_status_t st)
{
	atl_eng_t *e = &rd->eng[ENG_CTRL];

	switch (rd->cstep++) {
	case 0:
		rd->resets++;
		rd->up = FALSE;
		udi_debug_printf("atl1e: full reset\n");
		s_begin(e);
		s_quiesce(e);
		eng_run(rd, e, rd->vm, 25, ctrl_step);
		break;
	case 1:
		(void)st;
		/* RX copies still in flight finish on their own */
		tx_release_all(rd);
		rd->cop = C_ENABLE;
		rd->cstep = 0;
		enable_step(rd, UDI_OK);
		break;
	}
}

/* ---- CTRL engine: link (§5.4) ----------------------------------------- */

static void
link_step(atl_rdata_t *rd, udi_status_t st)
{
	atl_eng_t *e = &rd->eng[ENG_CTRL];
	udi_ubit32_t bmsr, spec, v;
	udi_boolean_t up;

	if (st != UDI_OK) {
		rd->cop = C_NONE;
		ctrl_sched(rd);
		return;
	}
	switch (rd->cstep++) {
	case 0:
		s_begin(e);
		s_mdio_r(e, ATL_PHY_BMSR);	/* latched-low: read twice */
		rd->e_tmp[0] = s_mdio_r(e, ATL_PHY_BMSR);
		rd->e_tmp[1] = s_mdio_r(e, ATL_PHY_SPECSTAT);
		eng_run(rd, e, rd->vm, 25, ctrl_step);
		return;
	case 1:
		bmsr = s_val(e, rd->e_tmp[0]) & 0xFFFF;
		spec = s_val(e, rd->e_tmp[1]) & 0xFFFF;
		up = (bmsr & ATL_BMSR_LINK) != 0;
		if (up && !(spec & ATL_SPEC_RESOLVED))
			up = FALSE;		/* not finished: next tick */
		if (up && ATL_SPEC_SPEED(spec) == 3)
			up = FALSE;
		if (up && ATL_SPEC_SPEED(spec) == 2 && !rd->l1e)
			up = FALSE;
		s_begin(e);
		if (up) {
			rd->link_mbps = ATL_SPEC_SPEED(spec) == 2 ? 1000 :
					ATL_SPEC_SPEED(spec) == 1 ? 100 : 10;
			rd->link_full = (spec & ATL_SPEC_FULL) != 0;
			v = mac_ctrl_value(rd, TRUE);
			if (v != rd->mac_ctrl || !rd->link_up) {
				rd->mac_ctrl = v;
				W32(e, ATL_MAC_CTRL, v);
			}
		} else if (rd->link_up) {
			rd->mac_ctrl &= ~ATL_MAC_RX_EN;
			RMW(e, ATL_MAC_CTRL, ~ATL_MAC_RX_EN, 0);
		}
		if (up != rd->link_up && up)
			udi_debug_printf("atl1e: link up %d%s\n",
					 (int)rd->link_mbps,
					 rd->link_full ? " full" : " half");
		else if (up != rd->link_up)
			udi_debug_printf("atl1e: link down\n");
		rd->link_up = up;
		eng_run(rd, e, rd->vm, 0, ctrl_step);
		return;
	default:
		rd->cop = C_NONE;
		link_report(rd);
		if (rd->link_up)
			tx_start_queued(rd);
		ctrl_sched(rd);
		return;
	}
}

static void
filter_step(atl_rdata_t *rd, udi_status_t st)
{
	atl_eng_t *e = &rd->eng[ENG_CTRL];

	if (rd->cstep++ == 0) {
		rd->mac_ctrl = (rd->mac_ctrl & ~(ATL_MAC_PROMISC |
			ATL_MAC_ALLMULTI)) | (rd->promisc ? ATL_MAC_PROMISC : 0)
			| (rd->allmulti ? ATL_MAC_ALLMULTI : 0);
		s_begin(e);
		RMW(e, ATL_MAC_CTRL, ~(ATL_MAC_PROMISC | ATL_MAC_ALLMULTI),
		    rd->mac_ctrl & (ATL_MAC_PROMISC | ATL_MAC_ALLMULTI));
		eng_run(rd, e, rd->vm, 0, ctrl_step);
		return;
	}
	(void)st;
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

static void
disable_step(atl_rdata_t *rd, udi_status_t st)
{
	atl_eng_t *e = &rd->eng[ENG_CTRL];

	if (rd->cstep++ == 0) {
		s_begin(e);
		W32(e, ATL_MAC_CTRL, mac_ctrl_value(rd, FALSE));
		s_quiesce(e);
		eng_run(rd, e, rd->vm, 25, ctrl_step);
		return;
	}
	(void)st;
	tx_release_all(rd);
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

static void
ctrl_step(atl_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_PROBE:	probe_step(rd, st); break;
	case C_ENABLE:	enable_step(rd, st); break;
	case C_LINK:	link_step(rd, st); break;
	case C_FILTER:	filter_step(rd, st); break;
	case C_RESET:	reset_step(rd, st); break;
	case C_DISABLE:	disable_step(rd, st); break;
	default:	udi_assert(0);
	}
}

static void
ctrl_start(atl_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* Start the next pending CTRL request, if the engine is free. */
static void
ctrl_sched(atl_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng[ENG_CTRL].busy)
		return;
	if (rd->want_disable) {
		rd->want_disable = FALSE;
		rd->req = 0;
		ctrl_start(rd, C_DISABLE);
	} else if (rd->enable_cb != NULL) {
		rd->req &= ~REQ_RESET;
		ctrl_start(rd, C_ENABLE);
	} else if (!rd->enabled) {
		rd->req = 0;
	} else if (rd->req & REQ_RESET) {
		rd->req &= ~(REQ_RESET | REQ_LINK);
		ctrl_start(rd, C_RESET);
	} else if (rd->req & REQ_FILTER) {
		rd->req &= ~REQ_FILTER;
		ctrl_start(rd, C_FILTER);
	} else if (rd->req & REQ_LINK) {
		rd->req &= ~REQ_LINK;
		if (rd->up)
			ctrl_start(rd, C_LINK);
	}
}

static void
ctrl_request(atl_rdata_t *rd, udi_ubit8_t req)
{
	rd->req |= req;
	ctrl_sched(rd);
}

/* ---- link status to the NSR ------------------------------------------ */

static void
status_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	atl_rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	rd->link_reported = rd->link_up;
	s->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	link_report(rd);
}

static void
link_report(atl_rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy ||
	    rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(status_cb_got, rd->eng[ENG_STAT].gcb, ATL_CB_NIC_STATUS,
		     rd->nic_ctrl_ch);
}

/* ---- TX (§6.2) --------------------------------------------------------- */

static void tx_done(atl_rdata_t *rd, udi_status_t st);

static void
tx_kick(atl_rdata_t *rd)
{
	atl_eng_t *e = &rd->eng[ENG_TX];

	if (e->busy || e->gcb == NULL || !rd->up) {
		rd->tx_again = TRUE;
		return;
	}
	rd->tx_again = FALSE;
	udi_dma_mem_barrier(rd->g[0].dmah);	/* TPDs before the doorbell */
	s_begin(e);
	W32(e, ATL_TPD_PROD_IDX, rd->tx_prod);
	rd->e_tmp[3] = R16(e, ATL_TPD_CONS_IDX);	/* 16-bit (§2.1) */
	eng_run(rd, e, rd->vm, 0, tx_done);
}

/* Return completed TX cbs (from tx_cons up to hw) to the NSR. */
static void
tx_reclaim(atl_rdata_t *rd, udi_ubit16_t hw)
{
	udi_nic_tx_cb_t *head = NULL, *tail = NULL, *cb;

	while (rd->tx_cons != hw) {
		cb = rd->tpd_cb[rd->tx_cons];
		rd->tpd_cb[rd->tx_cons] = NULL;
		if (cb != NULL) {
			rd->slot_free[rd->n_slot_free++] =
				rd->tpd_slot[rd->tx_cons];
			cb->chain = NULL;
			if (tail)
				tail->chain = cb;
			else
				head = cb;
			tail = cb;
			rd->tx_packets++;
		}
		rd->tx_cons = (udi_ubit16_t)((rd->tx_cons + 1) % ATL_TPD_COUNT);
	}
	if (head != NULL) {
		if (rd->enabled)
			udi_nsr_tx_rdy(head);
		else {
			tail->chain = rd->tx_free;
			rd->tx_free = head;
		}
	}
}

static void
tx_done(atl_rdata_t *rd, udi_status_t st)
{
	udi_ubit16_t hw;

	if (st == UDI_OK) {
		hw = (udi_ubit16_t)(s_val(&rd->eng[ENG_TX], rd->e_tmp[3]) &
				    0xFFFF);
		if (hw < ATL_TPD_COUNT)
			tx_reclaim(rd, hw);
	}
	tx_start_queued(rd);
	if (rd->tx_again)
		tx_kick(rd);
}

/* Put one frame on the ring; FALSE if there is no room. */
static udi_boolean_t
tx_put(atl_rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	udi_ubit8_t *tpd, slot;
	udi_size_t len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
	udi_ubit16_t next = (udi_ubit16_t)((rd->tx_prod + 1) % ATL_TPD_COUNT);
	atl_grant_t *g;

	if (rd->n_slot_free == 0 || next == rd->tx_cons)
		return FALSE;
	slot = rd->slot_free[--rd->n_slot_free];
	g = &rd->g[3 + slot / 2];
	if (len > ATL_SLOT_SIZE || len > ATL_MAX_FRAME - 4) {
		rd->tx_discards++;
		len = 0;			/* sent as nothing: dropped */
	}
	if (len > 0)
		udi_buf_read(cb->tx_buf, 0, len,
			     (udi_ubit8_t *)g->va + (slot & 1) * ATL_SLOT_SIZE);
	tpd = (udi_ubit8_t *)rd->g[0].va + ATL_TPD_SIZE * rd->tx_prod;
	put_le32(tpd, g->bus + (slot & 1) * ATL_SLOT_SIZE);
	put_le32(tpd + 4, 0);
	put_le32(tpd + 8, (udi_ubit32_t)len & 0x3FFF);
	put_le32(tpd + 12, ATL_TPD_EOP);
	rd->tpd_cb[rd->tx_prod] = cb;
	rd->tpd_slot[rd->tx_prod] = slot;
	if (len == 0) {
		/* nothing to send: hand the cb straight back */
		rd->tpd_cb[rd->tx_prod] = NULL;
		rd->slot_free[rd->n_slot_free++] = slot;
		cb->chain = NULL;
		udi_nsr_tx_rdy(cb);
		return TRUE;
	}
	rd->tx_prod = next;
	return TRUE;
}

static void
tx_start_queued(atl_rdata_t *rd)
{
	udi_boolean_t any = FALSE;
	udi_nic_tx_cb_t *cb;

	/* §13b Q5: queue nothing while the link is down */
	while (rd->up && rd->link_up && (cb = rd->txq_head) != NULL) {
		rd->txq_head = cb->chain;
		if (rd->txq_head == NULL)
			rd->txq_tail = NULL;
		cb->chain = NULL;
		if (!tx_put(rd, cb)) {
			cb->chain = rd->txq_head;
			rd->txq_head = cb;
			if (rd->txq_tail == NULL)
				rd->txq_tail = cb;
			break;
		}
		any = TRUE;
	}
	if (any)
		tx_kick(rd);
}

/* Release every TX cb (reset/disable): in flight and queued. */
static void
tx_release_all(atl_rdata_t *rd)
{
	udi_nic_tx_cb_t *cb, *head = NULL;
	int i;

	for (i = 0; i < ATL_TPD_COUNT; i++)
		if ((cb = rd->tpd_cb[i]) != NULL) {
			rd->tpd_cb[i] = NULL;
			cb->chain = head;
			head = cb;
			rd->tx_discards++;
		}
	while ((cb = rd->txq_head) != NULL) {
		rd->txq_head = cb->chain;
		cb->chain = head;
		head = cb;
		rd->tx_discards++;
	}
	rd->txq_tail = NULL;
	rd->tx_cons = rd->tx_prod;
	if (head != NULL) {
		if (rd->enabled)
			udi_nsr_tx_rdy(head);
		else {
			cb = head;
			while (cb->chain)
				cb = cb->chain;
			cb->chain = rd->tx_free;
			rd->tx_free = head;
		}
	}
}

static void
atl_nd_tx_req(udi_nic_tx_cb_t *cb)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		if (rd->txq_tail)
			rd->txq_tail->chain = cb;
		else
			rd->txq_head = cb;
		rd->txq_tail = cb;
	}
	tx_start_queued(rd);
}

static void
atl_nd_exp_tx_req(udi_nic_tx_cb_t *cb)
{
	atl_nd_tx_req(cb);
}

static void
atl_nd_tx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- RX (§6.3) --------------------------------------------------------- */

static void rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf);
static void rx_flip_done(atl_rdata_t *rd, udi_status_t st);

static udi_ubit8_t *
rx_page_va(atl_rdata_t *rd, udi_ubit8_t c)
{
	return rd->g[1 + c].va;
}

static udi_ubit8_t *
rx_mbox(atl_rdata_t *rd, udi_ubit8_t c)
{
	return (udi_ubit8_t *)rd->g[0].va + (c ? ATL_MBOX1_OFF : ATL_MBOX0_OFF);
}

/* r >= P: give the page back (zero its mailbox first), go to the other */
static udi_boolean_t
rx_maybe_flip(atl_rdata_t *rd)
{
	atl_eng_t *e = &rd->eng[ENG_RX];

	if (rd->rx_off < ATL_RX_PAGE)
		return FALSE;
	if (e->busy) {			/* a flip from before a reset */
		rd->rx_busy = TRUE;
		return TRUE;
	}
	put_le32(rx_mbox(rd, rd->rx_page), 0);
	udi_dma_mem_barrier(rd->g[0].dmah);
	s_begin(e);
	W8(e, ATL_RXF0_PAGE0_VALID + rd->rx_page, 1);
	rd->rx_page ^= 1;
	rd->rx_off = 0;
	rd->rx_busy = TRUE;
	eng_run(rd, e, rd->vm, 0, rx_flip_done);
	return TRUE;
}

static void
rx_flip_done(atl_rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->rx_busy = FALSE;
	if (!rx_maybe_flip(rd))
		rx_kick(rd);
}

static void
rx_kick(atl_rdata_t *rd)
{
	udi_ubit8_t *rec;
	udi_ubit32_t w, w0, w1, w2, len, stride;
	udi_nic_rx_cb_t *cb;

	if (rd->rx_busy) {
		rd->rx_more = TRUE;
		return;
	}
	rd->rx_more = FALSE;
	if (rd->d_stall)		/* ATL_DIAG_STALL: hold the pages */
		return;
	while (rd->up) {
		if (rx_maybe_flip(rd))
			return;
		udi_dma_mem_barrier(rd->g[0].dmah);
		w = get_le32(rx_mbox(rd, rd->rx_page));
		if (rd->rx_off >= w)
			return;
		rec = rx_page_va(rd, rd->rx_page) + rd->rx_off;
		w0 = get_le32(rec);
		w1 = get_le32(rec + 4);
		w2 = get_le32(rec + 8);
		len = ATL_RRS_LEN(w1);
#if ATL_RX_SEQ_TOLERANT
		if (ATL_RRS_SEQ(w0) != rd->rx_seq) {
			udi_ubit16_t skip = (udi_ubit16_t)(ATL_RRS_SEQ(w0) -
							   rd->rx_seq);

			/* §12.16: plausible = 60 <= len <= max + 4, and
			 * the record ends inside the mailbox bound */
			if (skip <= ATL_RX_SEQ_MAXSKIP && len >= 60 &&
			    len <= ATL_MAX_FRAME + 4 &&
			    rd->rx_off + ATL_RRS_SIZE + len <= w) {
				if (rd->rx_seq_skips++ < 4)
					udi_debug_printf("atl1e: rx sequence "
						"skipped %d (frames dropped "
						"by the chip)\n", (int)skip);
				rd->rx_discards += skip;
				rd->d_skipped += skip;
				rd->rx_seq = ATL_RRS_SEQ(w0);
			}
		}
#endif
		if (ATL_RRS_SEQ(w0) != rd->rx_seq || len < 18 ||
		    rd->rx_off + ATL_RRS_SIZE + len > ATL_GRANT) {
			udi_debug_printf("atl1e: rx record out of step (seq "
					 "%d, want %d, len %d)\n",
					 (int)ATL_RRS_SEQ(w0), (int)rd->rx_seq,
					 (int)len);
			rd->up = FALSE;
			ctrl_request(rd, REQ_RESET);
			return;
		}
		stride = (ATL_RRS_SIZE + len + 31) & ~31U;
		if ((w2 & ATL_RRS_PKT_ERR) && (w2 & ATL_RRS_ERR_DROP)) {
			rd->rx_seq++;
			rd->rx_errors++;
			rd->rx_off += stride;
			if (rx_maybe_flip(rd))
				return;
			continue;
		}
		if ((cb = rd->rx_head) == NULL)
			return;			/* rx_rdy will kick */
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		rd->rx_seq++;
		rd->rx_busy = TRUE;
		rd->rx_cb_gen = rd->rx_gen;
		rd->rx_cb_stride = stride;
		rd->rx_cb_flags = (udi_ubit16_t)(w2 & 0xFFFF);
		/* the page stays ours until rx_off passes P: rec is stable.
		   Never a shrinking overwrite (UDI101_ERRATA E4, R4): cut
		   buf_size first, then overwrite or grow */
		if (cb->rx_buf != NULL && cb->rx_buf->buf_size > len - 4)
			cb->rx_buf->buf_size = len - 4;
		udi_buf_write(rx_buf_done, UDI_GCB(cb), rec + ATL_RRS_SIZE,
			      len - 4, cb->rx_buf, 0,
			      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0,
			      rd->buf_path);
		return;
	}
}

static void
rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	atl_rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	udi_ubit32_t w2 = rd->rx_cb_flags;

	cb->rx_buf = new_buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = (w2 & ATL_RRS_BCAST) ? UDI_NIC_RX_BROADCAST :
			 (w2 & ATL_RRS_MCAST) ? UDI_NIC_RX_HASH :
			 UDI_NIC_RX_EXACT;
	rd->rx_packets++;
	if (rd->rx_cb_gen != rd->rx_gen) {
		/* the rings were reset meanwhile: just deliver */
		udi_nsr_rx_ind(cb);
		return;
	}
	rd->rx_off += rd->rx_cb_stride;
	rd->rx_busy = FALSE;
	udi_nsr_rx_ind(cb);
	rx_kick(rd);
}

static void
atl_nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->rx_tail)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	while (cb->chain)
		cb = cb->chain;
	rd->rx_tail = cb;
	rx_kick(rd);
}

static void
atl_nd_rx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- interrupts --------------------------------------------------------- */

static void
ungate_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	    udi_ubit16_t result)
{
	atl_rdata_t *rd = gcb->context;

	(void)buf; (void)st; (void)result;
	udi_intr_event_rdy(UDI_MCB(gcb, udi_intr_event_cb_t));
	/*
	 * §7.3 step 7: re-check after ungating.  Under a level INTx line,
	 * status set between the acknowledge and the ungate re-asserts the
	 * line; under an edge-style MSI it may not send a new message, and
	 * that work would wait for the next tick.  RX costs one mailbox
	 * read in host memory; TX only runs while frames are outstanding.
	 */
	if (rd->up) {
		rx_kick(rd);
		if (rd->tx_cons != rd->tx_prod)
			tx_kick(rd);
	}
}

static void
atl_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	rd->d_intr++;
	if (r & ATL_ISR_RXF_OV)
		rd->d_isr3++;
	if (r & ATL_ISR_HOST_RXF0_OV)
		rd->d_isr4++;
	if (rd->up) {
		if (r & IR_FATAL) {
			rd->up = FALSE;
			ctrl_request(rd, REQ_RESET);
		} else {
			if (r & IR_LINK)
				ctrl_request(rd, REQ_LINK);
			if (r & IR_TX)
				tx_kick(rd);
			if (r & IR_RX)
				rx_kick(rd);
		}
	}
	/* §7.3 step 9: ISR = 0 ungates */
	udi_pio_trans(ungate_done, UDI_GCB(cb), rd->vm, 1, NULL, NULL);
}

static void
atl_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ATL_TICK_MS: link poll, mailbox re-read (§13 Q2), TX reclaim and watchdog. */
static void
atl_tick(void *context, udi_ubit32_t nmissed)
{
	atl_rdata_t *rd = context;

	(void)nmissed;
	if (!rd->up)
		return;
	ctrl_request(rd, REQ_LINK);
#if ATL_DIAG
	udi_dma_mem_barrier(rd->g[0].dmah);
	if (!rd->rx_busy &&
	    rd->rx_off < get_le32(rx_mbox(rd, rd->rx_page)))
		rd->d_tick_rx++;
	if (rd->tx_cons != rd->tx_prod)
		rd->d_tick_tx++;
	if (rd->d_intr || rd->d_tick_rx || rd->d_tick_tx)
		udi_debug_printf("atl1e: diag %dms: intr %d, tick found "
				 "rx %d tx %d\n", (int)ATL_TICK_MS,
				 (int)rd->d_intr, (int)rd->d_tick_rx,
				 (int)rd->d_tick_tx);
	rd->d_intr = rd->d_tick_rx = rd->d_tick_tx = 0;
#if ATL_DIAG_STALL
	if (rd->d_stall) {
		rd->d_stall = FALSE;
		rx_kick(rd);		/* drain what the chip kept */
	} else if (++rd->d_ticks % ATL_DIAG_STALL == 0) {
		udi_debug_printf("atl1e: stall: since last: rx %d, seq "
				 "skipped %d, isr3 %d, isr4 %d\n",
				 (int)(rd->rx_packets - rd->d_rx0),
				 (int)(rd->d_skipped - rd->d_sk0),
				 (int)rd->d_isr3, (int)rd->d_isr4);
		rd->d_rx0 = rd->rx_packets;
		rd->d_sk0 = rd->d_skipped;
		rd->d_isr3 = rd->d_isr4 = 0;
		rd->d_stall = TRUE;
		return;
	}
#endif
#endif
	rx_kick(rd);
	if (rd->tx_cons != rd->tx_prod) {
		if (rd->tx_cons == rd->tx_cons_seen) {
			if (++rd->tx_stall_ticks >= 5) {	/* §9 */
				rd->tx_stall_ticks = 0;
				rd->up = FALSE;
				ctrl_request(rd, REQ_RESET);
				return;
			}
		} else
			rd->tx_stall_ticks = 0;
		rd->tx_cons_seen = rd->tx_cons;
		tx_kick(rd);
	} else
		rd->tx_stall_ticks = 0;
}

/* ---- management --------------------------------------------------------- */

static void
atl_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
set_attr_str(udi_instance_attr_list_t *a, const char *name, const char *v)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, v);
	a->attr_length = udi_strlen(v) + 1;
	a->attr_type = UDI_ATTR_STRING;
}

static void
atl_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;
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
		a++;
		set_attr_str(a, "if_media", "eth");
		a++;
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->mac[i] >> 4];
			id[2 * i + 1] = hex[rd->mac[i] & 15];
		}
		id[12] = 0;
		set_attr_str(a, "identifier", id);
		a++;
		set_attr_str(a, "address_locator", "0");
		a++;
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, ATL_OPS_CTRL);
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

static void
atl_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	(void)parent_id;
	(void)mgmt_op;
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
atl_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c,
			     udi_status_t st);
static void bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem,
			 udi_size_t gap, udi_boolean_t single,
			 udi_scgth_t *sg, udi_boolean_t must_swap);
static void bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bind_fail(atl_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

static void
atl_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
atl_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		 udi_ubit8_t endianness, udi_status_t st)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, ATL_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	atl_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->eng[rd->init_i].gcb = new_cb;
	if (++rd->init_i < ENG_N) {
		udi_cb_alloc(bind_gcb_got, gcb, ATL_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	atl_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->init_i = 0;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	atl_rdata_t *rd = gcb->context;

	rd->eng[rd->init_i].mem = mem;
	if (++rd->init_i <= ENG_RX) {
		udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
		return;
	}
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0, ATL_BAR0_MAP_LEN,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	atl_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 5 },
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->vm = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_BAR_0, 0,
			    ATL_BAR0_MAP_LEN, isr_list, NELEM(isr_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 1:
		rd->isr = h;
		udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
			    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
		return;
	default:
		rd->cfg = h;
		udi_dma_constraints_attr_set(bind_constraints, gcb,
			rd->constraints, attrs, NELEM(attrs), 0);
		return;
	}
}

static void
bind_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	atl_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->init_i = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, ATL_GRANT, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	atl_rdata_t *rd = gcb->context;
	atl_grant_t *g = &rd->g[rd->init_i];

	(void)gap; (void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < ATL_GRANT) {
		udi_debug_printf("atl1e: DMA grant %d unusable\n",
				 (int)rd->init_i);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->va = mem;
	g->dmah = h;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->init_i < ATL_NGRANT) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, ATL_GRANT, 0);
		return;
	}
	/* chip probe on the CTRL engine; continues in bind_continue */
	ctrl_start(rd, C_PROBE);
}

static void
bind_continue(atl_rdata_t *rd)
{
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, ATL_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	atl_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, ATL_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	atl_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
atl_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, ATL_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	atl_rdata_t *rd = gcb->context;
	udi_time_t t;

	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_event_cb < ATL_NUM_INTR_EVENT_CBS) {
		udi_cb_alloc(bind_event_cb, gcb, ATL_CB_INTR_EVENT,
			     rd->intr_channel);
		return;
	}
	t.seconds = ATL_TICK_MS / 1000;
	t.nanoseconds = (ATL_TICK_MS % 1000) * 1000000UL;
	udi_timer_start_repeating(atl_tick, rd->eng[ENG_TICK].gcb, t);
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

static void
atl_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	(void)cb;
}

static void
atl_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	(void)cb;
}

/* ---- NIC control ---------------------------------------------------------- */

static void nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
atl_nd_ctrl_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
atl_nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	atl_rdata_t *rd = gcb->context;

	rd->nic_ctrl_ch = gcb->channel;
	rd->rx_chan_index = rx_idx;
	udi_channel_spawn(nic_bind_tx_ch, gcb, gcb->channel, tx_idx,
			  ATL_OPS_TX, rd);
}

static void
nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	atl_rdata_t *rd = gcb->context;

	rd->tx_channel = ch;
	udi_channel_spawn(nic_bind_rx_ch, gcb, gcb->channel, rd->rx_chan_index,
			  ATL_OPS_RX, rd);
}

static void
nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	atl_rdata_t *rd = gcb->context;

	rd->rx_channel = ch;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(nic_bind_tx_cb, gcb, ATL_CB_NIC_TX, rd->tx_channel);
}

static void
nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	atl_rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < ATL_NSLOT) {
		udi_cb_alloc(nic_bind_tx_cb, gcb, ATL_CB_NIC_TX,
			     rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = rd->l1e ? UDI_NIC_GIGETHER : UDI_NIC_FASTETHER;
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 0;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	udi_nsr_bind_ack(cb, UDI_OK);
}

static void
atl_nd_unbind_req(udi_nic_cb_t *cb)
{
	udi_nsr_unbind_ack(cb, UDI_OK);
}

static void
atl_nd_enable_req(udi_nic_cb_t *cb)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;

	rd->enable_cb = cb;
	ctrl_sched(rd);
}

static void
atl_nd_disable_req(udi_nic_cb_t *cb)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;

	(void)cb;
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_up = rd->link_reported = FALSE;
	rd->req = 0;
	rd->want_disable = TRUE;
	ctrl_sched(rd);
}

static void
atl_nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		/* no hash table yet: accept all multicast instead */
		rd->allmulti = TRUE;
		break;
	case UDI_NIC_HW_RESET:
		ctrl_request(rd, REQ_RESET);
		udi_nsr_ctrl_ack(cb, UDI_OK);
		return;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st == UDI_OK)
		ctrl_request(rd, REQ_FILTER);
	udi_nsr_ctrl_ack(cb, st);
}

static void
atl_nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	atl_rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_full;
	cb->link_mbps = rd->link_up ? rd->link_mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = 0;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = 0;
	cb->rx_overrun = 0;
	cb->collisions = 0;
	if (reset_statistics) {
		rd->tx_packets = rd->rx_packets = rd->rx_errors = 0;
		rd->tx_discards = rd->rx_discards = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t atl_mgmt_ops = {
	atl_usage_ind,
	atl_enumerate_req,
	atl_devmgmt_req,
	atl_final_cleanup_req
};
static udi_bus_device_ops_t atl_bus_dev_ops = {
	atl_bus_channel_event_ind,
	atl_bus_bind_ack,
	atl_bus_unbind_ack,
	atl_intr_attach_ack,
	atl_intr_detach_ack
};
static udi_intr_handler_ops_t atl_intr_ops = {
	atl_intr_channel_event_ind,
	atl_intr_event_ind
};
static udi_nd_ctrl_ops_t atl_nd_ctrl_ops = {
	atl_nd_ctrl_channel_event_ind,
	atl_nd_bind_req,
	atl_nd_unbind_req,
	atl_nd_enable_req,
	atl_nd_disable_req,
	atl_nd_ctrl_req,
	atl_nd_info_req
};
static udi_nd_tx_ops_t atl_nd_tx_ops = {
	atl_nd_tx_channel_event_ind,
	atl_nd_tx_req,
	atl_nd_exp_tx_req
};
static udi_nd_rx_ops_t atl_nd_rx_ops = {
	atl_nd_rx_channel_event_ind,
	atl_nd_rx_rdy
};

static const udi_ubit8_t atl_flags_8[8] = { 0 };

static udi_primary_init_t atl_primary_init = {
	&atl_mgmt_ops,
	atl_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	4,			/* enumeration attr list length */
	sizeof (atl_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t atl_ops_init_list[] = {
	{ ATL_OPS_DEV, ATL_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&atl_bus_dev_ops, atl_flags_8 },
	{ ATL_OPS_CTRL, ATL_META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&atl_nd_ctrl_ops, atl_flags_8 },
	{ ATL_OPS_TX, ATL_META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&atl_nd_tx_ops, atl_flags_8 },
	{ ATL_OPS_RX, ATL_META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&atl_nd_rx_ops, atl_flags_8 },
	{ ATL_OPS_IRQ, ATL_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&atl_intr_ops, atl_flags_8 },
	{ 0 }
};

static udi_cb_init_t atl_cb_init_list[] = {
	{ ATL_CB_BUS_BIND, ATL_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ ATL_CB_INTR, ATL_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ ATL_CB_INTR_EVENT, ATL_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ ATL_CB_NIC_STATUS, ATL_META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ ATL_CB_NIC_TX, ATL_META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	/* Rx cbs come from the NSR; listed so that a 2001-derived env sets
	   their chain offset */
	{ ATL_CB_NIC_RX, ATL_META_NIC, UDI_NIC_RX_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t atl_gcb_init_list[] = {
	{ ATL_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&atl_primary_init,
	NULL,			/* secondary regions */
	atl_ops_init_list,
	atl_cb_init_list,
	atl_gcb_init_list,
	NULL			/* cb_select_list */
};
