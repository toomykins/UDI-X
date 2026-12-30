/*
 * drivers/udi_rtl8168/rtl8168.c -- UDI network driver (ND) for the
 * Realtek RTL8168/RTL8111 PCIe gigabit family, revisions 8168G and later
 * (8168G, 8168GU, 8168EP, 8168H, 8168FP).  Strict ISO C90, one region,
 * provides udi_nic.
 *
 * Target: the RTL8168H (XID 0x541, PCI 10ec:8168 rev 0x15) of the
 * development host.  Tested against the host model only.
 *
 * Sources: the register map, the bring-up and stop order and the
 * per-revision flags are facts from OpenBSD's re(4)
 * (sys/dev/ic/re.c, sys/dev/ic/rtl81x9reg.h; BSD licence, Copyright (c)
 * 1997-2003 Bill Paul and the OpenBSD authors; see PROVENANCE.md).  No
 * code was copied: the sequences were re-expressed as register scripts.
 * No Linux source was read or used.  No firmware: the PHY parameter
 * patches some drivers load are not applied (see RTL8168_STATUS.md).
 *
 * The register-script interpreter and the UDI skeleton come from this
 * project's drivers/udi_em (and through it drivers/udi_atl1e).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause (see
 * rtl8168_hw.h for the text).
 *
 * Structure
 *   Register access goes through one generic PIO trans list (vm_list), a
 *   "register script" interpreter: the region builds a script of 16-byte
 *   entries {op, offset, a, b} in movable memory and runs it with one
 *   udi_pio_trans.  Ops: write 8/16/32, read 16/32 (into the entry),
 *   poll 32 (mask/expect, bounded), read-modify-write 32, wait, end.  A
 *   wait ends the trans and the region resumes the script from a UDI
 *   timer; a poll that runs out is retried every millisecond until the
 *   run's budget is spent.  Engines: CTRL (probe, bring-up, link,
 *   filter, reset, teardown) and TX (the transmit poll doorbell).
 *   Receive needs no register access: a descriptor goes back to the chip
 *   by setting its OWN bit.
 *
 *   Interrupts: the preprocessing list reads ISR, writes the bits back
 *   (write 1 to clear) and returns those of RT_INTRS as the event's
 *   intr_result, or unclaimed.
 *
 *   DMA: 4 KiB grants below 4 GiB.  Grant 0 holds both rings (TX at 0,
 *   RX at 2048, 16-byte descriptors, 256-byte aligned).  Then RT_NRXD / 2
 *   grants of two 2 KiB receive buffers, and RT_NTXD / 2 grants of two
 *   2 KiB transmit slots.  Frames are copied both ways.  Descriptor i
 *   always uses buffer or slot i.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_nic.h>

#include "rtl8168_hw.h"

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define RT_META_BUS	1
#define RT_META_NIC	2

#define RT_OPS_DEV	1
#define RT_OPS_CTRL	2
#define RT_OPS_TX	3
#define RT_OPS_RX	4
#define RT_OPS_IRQ	5

#define RT_CB_BUS_BIND		1
#define RT_CB_INTR		2
#define RT_CB_INTR_EVENT	3
#define RT_CB_NIC_STATUS	4
#define RT_CB_NIC_TX		5
#define RT_CB_GCB		6
#define RT_CB_INTR_DETACH	7

/* ---- sizes ------------------------------------------------------------ */

#ifndef RT_NRXD
#define RT_NRXD		32	/* receive descriptors = buffers (8..64) */
#endif
#ifndef RT_NTXD
#define RT_NTXD		32	/* transmit descriptors = slots (8..64) */
#endif
#if (RT_NRXD % 2) != 0 || RT_NRXD < 8 || RT_NRXD > 64
#error "RT_NRXD: even, 8..64 (the region data must fit 4000 bytes)"
#endif
#if (RT_NTXD % 2) != 0 || RT_NTXD < 8 || RT_NTXD > 64
#error "RT_NTXD: even, 8..64"
#endif
#define RT_GRANT	4096
#define RT_BUFSZ	2048
#define RT_RXRING_OFF	2048
#define RT_G_RXBUF	1			/* first RX buffer grant */
#define RT_G_TXBUF	(1 + RT_NRXD / 2)	/* first TX slot grant */
#define RT_NGRANT	(1 + RT_NRXD / 2 + RT_NTXD / 2)
#define RT_NTXCB	(RT_NTXD - 1)		/* the ring keeps one free */
#define RT_MAX_FRAME	1514			/* without FCS, no VLAN */
#define RT_MIN_FRAME	14
#define RT_PAD_FRAME	60			/* padded up to, before FCS */
#define RT_FCS		4
#define RT_NUM_INTR_EVENT_CBS	4
#define RT_MAX_MCAST	64	/* hashed; more turns on all-multicast */

#ifndef RT_TICK_MS
#define RT_TICK_MS	500
#endif
#define RT_TX_WATCHDOG	6	/* ticks without TX progress, link up */
#ifndef RT_DIAG
#define RT_DIAG		0	/* 1: log the state every tick */
#endif
#ifndef RT_LOOPBACK
#define RT_LOOPBACK	0	/* 1: MAC loopback (TXCFG): the silicon test
				 * without a cable; every frame sent comes
				 * back as received */
#endif

/* ---- supported revisions ------------------------------------------------ */

#define RF_TESTED	0x01	/* run on silicon */

typedef struct {
	udi_ubit32_t	hwrev;
	const char	*name;
	udi_ubit8_t	flags;
} rt_rev_t;

/*
 * re(4) gives these one set of flags (PHYWAKE, PAR, DESCV2, MACSTAT,
 * CMDSTOP, AUTOPAD, CMDSTOP_WAIT_TXQ, EARLYOFFV2, RXDV_GATED): the MAC
 * address is preloaded in IDR, stop is a STOPREQ plus a wait for the TX
 * queue, short frames are padded by the chip, and RXDV gating must be
 * cleared before receive works.
 */
static const rt_rev_t rt_revs[] = {
	{ RT_HWREV_8168G,  "8168G/8111G",   0 },
	{ RT_HWREV_8168GU, "8168GU/8111GU", 0 },
	{ RT_HWREV_8168EP, "8168EP/8111EP", 0 },
	{ RT_HWREV_8168H,  "8168H/8111H",   RF_TESTED },	/* laddy, MAC loopback */
	{ RT_HWREV_8168FP, "8168FP/8117",   0 },
	{ 0, NULL, 0 }
};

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
#define VM_MAXENT	200
#define VM_MEMSIZE	(VM_HDR + 16 * VM_MAXENT)
#define VM_POLL_LOOPS	50	/* register reads per poll round */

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
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
 * (The interpreter of drivers/udi_atl1e, unchanged but for the labels.)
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
	ENDI(VM_DONE)
};


/*
 * Interrupt preprocessing.  Label 0 arms (touches nothing); labels 1-3
 * (normal, flow-controlled, overrunning) read ISR and write the bits
 * read back (write 1 to clear: the line drops), toggle IMR to 0 and back
 * (MSI: see below), and return the bits we enabled.  In the overrunning state the events are lost; the tick picks
 * up their work.  A card that is gone reads 0xFFFF: unclaimed.
 */
static udi_pio_trans_t isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, RT_ISR },
	MOV(R2, R0), ADDI(R2, 1),			/* 0xFFFF + 1 = 0x10000 */
	{ UDI_PIO_AND_IMM + R2, B4, 0xFFFF },
	SKIPNZ(R2), BR(9),
	MOV(R1, R0), { UDI_PIO_AND_IMM + R1, B4, RT_INTRS },
	SKIPNZ(R1), BR(9),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B2, RT_ISR },
	/* An event that arrived after the ISR read is still set, so ISR &
	 * IMR never went to 0: with MSI (a message per 0 -> 1 change) the
	 * chip would never signal again, and only the tick would find the
	 * work (seen on the RTL8168H, 2026-12-15: MAC loopback, TX OK and
	 * RX OK back to back, ~0.4 s per frame).  Dropping IMR to 0 and
	 * back makes that change happen: a new message if anything is
	 * still pending (re(4) masks IMR in its handler for this reason).
	 * Harmless with INTx.  IMR goes back to what it was, not to
	 * RT_INTRS: a driver that masked it (reset, teardown) stays masked
	 * even if this runs for a shared line. */
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R3, B2, RT_IMR },
	IMM(R2, 0),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R2, B2, RT_IMR },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R3, B2, RT_IMR },
	/* claimed: say so in the scratch too (in the overrunning state
	 * the bridge reuses one cb whose scratch it does not reset) */
	IMM(R0, 0), IMM(R2, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R2, B1, R0 },
	{ UDI_PIO_END, B2, R1 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------ */

#define ENG_CTRL	0
#define ENG_TX		1
#define ENG_STAT	2	/* status-cb and detach-cb allocation */
#define ENG_TICK	3	/* the repeating timer */
#define ENG_N		4
#define ENG_SCRIPTS	2	/* engines 0..1 run scripts */

struct rt_rdata;
typedef void rt_done_t(struct rt_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;		/* script, movable */
	udi_ubit16_t	n;		/* entries built */
	udi_boolean_t	busy;
	udi_pio_handle_t pio;		/* handle of the running script */
	udi_ubit32_t	poll_ms;	/* budget left for timed-out polls */
	rt_done_t	*done;
} rt_eng_t;

/* CTRL engine operations (a step machine each) */
#define C_NONE		0
#define C_PROBE		1
#define C_ENABLE	2
#define C_LINK		3
#define C_FILTER	4
#define C_RESET		5
#define C_DISABLE	6
#define C_TEARDOWN	7

#define REQ_LINK	0x1
#define REQ_FILTER	0x2
#define REQ_RESET	0x4

/* teardown (UDI_DMGMT_UNBIND) */
#define TD_NONE		0
#define TD_WAIT		1
#define TD_QUIESCE	2
#define TD_DETACH	3
#define TD_UNBIND	4
#define TD_FREE		5

typedef struct {
	void		*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} rt_grant_t;

typedef struct rt_rdata {
	udi_cb_t	*bind_gcb;	/* parent bind cb (kept until unbind) */
	udi_cb_t	*active_cb;	/* the CHANNEL_BOUND event */
	udi_pio_handle_t vm;		/* BAR2 (MMIO) */
	udi_pio_handle_t isr;		/* BAR2, interrupt preprocessing */
	udi_pio_handle_t cfg;		/* PCI configuration space */
	udi_dma_constraints_t constraints;
	udi_buf_path_t	buf_path;
	udi_channel_t	intr_channel;
	udi_index_t	n_intr_event_cb;
	udi_index_t	init_i;
	udi_index_t	n_grant;	/* grants allocated */
	udi_boolean_t	intr_attached, tick_on, have_path;
	rt_eng_t	eng[ENG_N];
	rt_grant_t	g[RT_NGRANT];

	/* chip */
	udi_ubit16_t	devid;
	udi_ubit8_t	rev;		/* PCI revision */
	udi_ubit32_t	hwrev;		/* TXCFG & RT_TXCFG_HWREV */
	udi_ubit32_t	xid;		/* TXCFG bits 30:20 less IFG (the log) */
	const rt_rev_t	*rv;
	udi_ubit8_t	mac[6];
	udi_ubit32_t	phy_id;

	/* CTRL engine */
	udi_ubit8_t	cop, cstep;
	udi_ubit8_t	req;
	udi_ubit16_t	e_tmp[8];	/* entry indices of reads */
	udi_ubit32_t	rxcfg;		/* last RXCFG written */
	udi_ubit32_t	mar[2];		/* multicast hash (re(4) order) */
	udi_boolean_t	promisc, allmulti, mc_overflow;

	/* NIC side */
	udi_channel_t	nic_ctrl_ch, tx_channel, rx_channel;
	udi_index_t	rx_chan_index;
	udi_nic_cb_t	*enable_cb;
	udi_nic_cb_t	*unbind_cb;	/* udi_nd_unbind_req in progress */
	udi_mgmt_cb_t	*unbind_mgmt;	/* UDI_DMGMT_UNBIND in progress */
	udi_ubit8_t	td_step;
	udi_boolean_t	nic_bound, enabled, up, link_up, link_reported;
	udi_boolean_t	status_busy, want_disable;
	udi_ubit32_t	link_mbps;
	udi_boolean_t	link_full;

	/* TX */
	udi_nic_tx_cb_t	*tx_free;	/* our cbs not handed to the NSR */
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*txq_head, *txq_tail;	/* waiting for link/room */
	udi_nic_tx_cb_t	*txd_cb[RT_NTXD];
	udi_ubit16_t	tx_prod, tx_cons, tx_kicked;
	udi_boolean_t	tx_again;
	udi_ubit16_t	tx_cons_seen;
	udi_ubit8_t	tx_stall_ticks;

	/* RX */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	udi_ubit16_t	rx_next;	/* next descriptor to look at */
	udi_boolean_t	rx_busy, rx_more;
	udi_ubit32_t	rx_gen;		/* bumped by every ring reset */
	udi_ubit32_t	rx_cb_gen;
	udi_ubit8_t	rx_cb_match;

	/* counters */
	udi_ubit32_t	tx_packets, rx_packets, rx_errors, rx_discards;
	udi_ubit32_t	tx_discards, rx_overruns, resets, n_intr;
} rt_rdata_t;

/* UDI_MIN_ALLOC_LIMIT: the region data must fit 4000 bytes */
typedef char rt_rdata_fits[sizeof (rt_rdata_t) <= 4000 ? 1 : -1];

static void ctrl_sched(rt_rdata_t *rd);
static void ctrl_step(rt_rdata_t *rd, udi_status_t st);
static void tx_kick(rt_rdata_t *rd);
static void tx_start_queued(rt_rdata_t *rd);
static void tx_reclaim(rt_rdata_t *rd);
static void rx_kick(rt_rdata_t *rd);
static void link_report(rt_rdata_t *rd);
static void bind_continue(rt_rdata_t *rd);
static void bind_fail(rt_rdata_t *rd, udi_status_t st);
static void teardown_step(rt_rdata_t *rd);
static void unbind_try(rt_rdata_t *rd);
static void idle_check(rt_rdata_t *rd);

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
s_begin(rt_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(rt_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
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
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define R16(e, o)	s_op((e), OP_R16, (o), 0, 0)
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))
#define RMW(e, o, and, or) s_op((e), OP_RMW, (o), (and), (or))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)

/* value an R32/R16 entry read */
static udi_ubit32_t
s_val(rt_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static rt_eng_t *
eng_of(rt_rdata_t *rd, udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < ENG_SCRIPTS; i++)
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
	rt_rdata_t *rd = gcb->context;
	rt_eng_t *e = eng_of(rd, gcb);

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(rt_eng_t *e, udi_ubit32_t ms)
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
	rt_rdata_t *rd = gcb->context;
	rt_eng_t *e = eng_of(rd, gcb);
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
	if (st == UDI_OK && result != VM_DONE)
		st = UDI_STAT_HW_PROBLEM;	/* a poll ran out */
	e->busy = FALSE;
	e->done(rd, st);
}

/* Run the built script on handle pio; done(rd, status) when finished. */
static void
eng_run(rt_eng_t *e, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
	rt_done_t *done)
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
	udi_pio_trans(eng_trans_done, e->gcb, pio, 0, NULL, e->mem);
}

/* ---- script fragments ----------------------------------------------------- */

#define W8(e, o, v)	s_op((e), OP_W8, (o), (v), 0)
#define W16(e, o, v)	s_op((e), OP_W16, (o), (v), 0)

/* PHY register write: flag set starts it, clears when done */
static void
s_phy_w(rt_eng_t *e, udi_ubit32_t reg, udi_ubit32_t val)
{
	W32(e, RT_PHYAR, RT_PHYAR_FLAG | RT_PHYAR_REG(reg) |
	    (val & RT_PHYAR_DATA));
	POLL(e, RT_PHYAR, RT_PHYAR_FLAG, 0);
}

/* PHY register read: flag clear starts it, set when the data is valid;
 * returns the R32 entry (data 15:0) */
static udi_ubit16_t
s_phy_r(rt_eng_t *e, udi_ubit32_t reg)
{
	W32(e, RT_PHYAR, RT_PHYAR_REG(reg));
	POLL(e, RT_PHYAR, RT_PHYAR_FLAG, RT_PHYAR_FLAG);
	return R32(e, RT_PHYAR);
}

/*
 * Stop and reset, re_stop then re_reset: receive filter off, STOPREQ
 * with TX and RX still enabled, wait for the TX queue to drain, 1 ms,
 * interrupts off and acknowledged, then the soft reset (COMMAND bit 4,
 * self-clearing; polled through the 32-bit word at 0x34).
 */
static void
s_reset(rt_rdata_t *rd, rt_eng_t *e)
{
	(void)rd;
	RMW(e, RT_RXCFG, (udi_ubit32_t)~RT_RXCFG_FILTER, 0);
	W8(e, RT_COMMAND, RT_CMD_STOPREQ | RT_CMD_TX_ENB | RT_CMD_RX_ENB);
	POLL(e, RT_TXCFG, RT_TXCFG_QUEUE_EMPTY, RT_TXCFG_QUEUE_EMPTY);
	WAIT(e, 1);
	W16(e, RT_IMR, 0);
	W16(e, RT_ISR, 0xFFFF);
	W8(e, RT_COMMAND, RT_CMD_RESET);
	POLL(e, RT_CMD_REG32, (udi_ubit32_t)RT_CMD_RESET << RT_CMD_SHIFT, 0);
}

/* RXCFG value for the current filter state (re_iff) */
static udi_ubit32_t
rxcfg_value(rt_rdata_t *rd)
{
	udi_ubit32_t v = RT_RXCFG_CONFIG | RT_RXCFG_INDIV | RT_RXCFG_BROAD |
			 RT_RXCFG_MULTI;

	if (rd->promisc)
		v |= RT_RXCFG_ALLPHYS;
	return v;
}

static udi_ubit32_t
swap32(udi_ubit32_t v)
{
	return (v >> 24) | ((v >> 8) & 0xFF00UL) | ((v << 8) & 0xFF0000UL) |
	       ((v & 0xFF) << 24);
}

/* the multicast hash, written in the PCIe parts' reversed order */
static void
s_mar(rt_rdata_t *rd, rt_eng_t *e)
{
	udi_ubit32_t h0 = rd->mar[0], h1 = rd->mar[1];

	if (rd->promisc || rd->allmulti || rd->mc_overflow)
		h0 = h1 = 0xFFFFFFFFUL;
	W32(e, RT_MAR0, swap32(h1));
	W32(e, RT_MAR4, swap32(h0));
}

/* ---- CTRL engine: probe ------------------------------------------------- */

static udi_boolean_t
mac_valid(const udi_ubit8_t *m)
{
	return (m[0] & 1) == 0 &&
	       (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) != 0;
}

/*
 * Probe steps (the case labels are rd->cstep before the increment):
 *  0  config space: ids, revision
 *  1  check the ids; read TXCFG (hardware revision)
 *  2  classify; stop and reset
 *  3  after the reset: MAC from IDR, PHY wake (re(4): page 0, register
 *     0x0E cleared), PHY ID
 *  4  PHY: autonegotiation, all speeds (1000 full only), no pause;
 *     clears a power-down left by an earlier driver
 *  5  done
 */
#define PS_CFG		0
#define PS_IDS		1
#define PS_RESET	2
#define PS_MAC		3
#define PS_PHY		4
#define PS_DONE		5

static void probe_fail(rt_rdata_t *rd, const char *why);

static void
probe_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];
	const rt_rev_t *r;
	udi_ubit32_t v, lo, hi;
	int i;

	switch (rd->cstep) {
	case PS_CFG:
		s_begin(e);
		rd->e_tmp[0] = R32(e, 0x00);
		rd->e_tmp[1] = R32(e, 0x08);
		rd->cstep = PS_IDS;
		eng_run(e, rd->cfg, 0, ctrl_step);
		return;

	case PS_IDS:
		if (st != UDI_OK) {
			probe_fail(rd, "config space");
			return;
		}
		v = s_val(e, rd->e_tmp[0]);
		rd->rev = s_val(e, rd->e_tmp[1]) & 0xFF;
		rd->devid = (udi_ubit16_t)(v >> 16);
		if ((v & 0xFFFF) != 0x10EC || rd->devid != 0x8168) {
			probe_fail(rd, "not a Realtek 8168");
			return;
		}
		s_begin(e);
		rd->e_tmp[0] = R32(e, RT_TXCFG);
		rd->cstep = PS_RESET;
		eng_run(e, rd->vm, 0, ctrl_step);
		return;

	case PS_RESET:
		if (st != UDI_OK) {
			probe_fail(rd, "TXCFG");
			return;
		}
		v = s_val(e, rd->e_tmp[0]);
		rd->hwrev = v & RT_TXCFG_HWREV;
		rd->xid = (v >> 20) & 0x7CF;	/* bits 24-25 are IFG */
		for (r = rt_revs; r->name != NULL && r->hwrev != rd->hwrev; r++)
			;
		if (r->name == NULL) {
			udi_debug_printf("rtl8168: 10ec:8168 rev %02x XID %03x: "
					 "not supported (8168G and later "
					 "only)\n", (unsigned)rd->rev,
					 (unsigned)rd->xid);
			probe_fail(rd, "unsupported revision");
			return;
		}
		rd->rv = r;
		udi_debug_printf("rtl8168: 10ec:8168 rev %02x, XID %03x: %s%s\n",
				 (unsigned)rd->rev, (unsigned)rd->xid,
				 r->name, (r->flags & RF_TESTED) ? "" :
				 " (not yet run on silicon)");
		s_begin(e);
		s_reset(rd, e);
		rd->cstep = PS_MAC;
		eng_run(e, rd->vm, 100, ctrl_step);
		return;

	case PS_MAC:
		if (st != UDI_OK) {
			probe_fail(rd, "reset did not complete");
			return;
		}
		s_begin(e);
		rd->e_tmp[0] = R32(e, RT_IDR0);
		rd->e_tmp[1] = R32(e, RT_IDR4);
		s_phy_w(e, MII_PAGESEL, 0);
		s_phy_w(e, MII_RT_0E, 0);
		rd->e_tmp[2] = s_phy_r(e, MII_PHYID1);
		rd->e_tmp[3] = s_phy_r(e, MII_PHYID2);
		rd->cstep = PS_PHY;
		eng_run(e, rd->vm, 50, ctrl_step);
		return;

	case PS_PHY:
		if (st != UDI_OK) {
			probe_fail(rd, "PHY access timed out");
			return;
		}
		lo = s_val(e, rd->e_tmp[0]);
		hi = s_val(e, rd->e_tmp[1]);
		for (i = 0; i < 4; i++)
			rd->mac[i] = (udi_ubit8_t)(lo >> (8 * i));
		rd->mac[4] = (udi_ubit8_t)hi;
		rd->mac[5] = (udi_ubit8_t)(hi >> 8);
		if (!mac_valid(rd->mac)) {
			probe_fail(rd, "no MAC address in IDR");
			return;
		}
		rd->phy_id = ((s_val(e, rd->e_tmp[2]) & 0xFFFF) << 16) |
			     (s_val(e, rd->e_tmp[3]) & 0xFFFF);
		udi_debug_printf("rtl8168: PHY %08x\n", (unsigned)rd->phy_id);
		s_begin(e);
		s_phy_w(e, MII_ANAR, ANAR_ALL_10_100);
		s_phy_w(e, MII_GTCR, GTCR_1000FD);
		s_phy_w(e, MII_BMCR, BMCR_ANEN | BMCR_ANRESTART);
		rd->cstep = PS_DONE;
		eng_run(e, rd->vm, 50, ctrl_step);
		return;

	case PS_DONE:
		if (st != UDI_OK)
			udi_debug_printf("rtl8168: PHY setup timed out (going "
					 "on)\n");
		udi_debug_printf("rtl8168: mac %02x:%02x:%02x:%02x:%02x:%02x\n",
				 rd->mac[0], rd->mac[1], rd->mac[2],
				 rd->mac[3], rd->mac[4], rd->mac[5]);
		rd->cop = C_NONE;
		bind_continue(rd);
		ctrl_sched(rd);
		return;
	}
}

static void
probe_fail(rt_rdata_t *rd, const char *why)
{
	udi_debug_printf("rtl8168: probe failed: %s\n", why);
	rd->cop = C_NONE;
	bind_fail(rd, UDI_STAT_HW_PROBLEM);
}

/* ---- CTRL engine: bring-up ---------------------------------------------- */

static udi_ubit8_t *
txd(rt_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[0].va + RT_DESC_SIZE * i;
}

static udi_ubit8_t *
rxd(rt_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[0].va + RT_RXRING_OFF + RT_DESC_SIZE * i;
}

/* Hand receive descriptor i to the chip: address words stay, word 0
 * (OWN last) after the rest. */
static void
rx_arm(rt_rdata_t *rd, int i)
{
	udi_ubit8_t *d = rxd(rd, i);

	put_le32(d + 4, 0);
	udi_dma_mem_barrier(rd->g[0].dmah);
	put_le32(d, RT_DESC_OWN | RT_BUFSZ |
		 (i == RT_NRXD - 1 ? RT_DESC_EOR : 0));
}

static void
rings_reset(rt_rdata_t *rd)
{
	udi_ubit8_t *ring = rd->g[0].va, *d;
	rt_grant_t *g;
	int i;

	udi_memset(ring, 0, RT_GRANT);
	for (i = 0; i < RT_NRXD; i++) {
		g = &rd->g[RT_G_RXBUF + i / 2];
		d = rxd(rd, i);
		put_le32(d + 8, g->bus + (i & 1) * RT_BUFSZ);
		put_le32(d + 12, 0);
		rx_arm(rd, i);
	}
	/* the last TX descriptor carries EOR whenever it is used */
	rd->tx_prod = rd->tx_cons = rd->tx_cons_seen = rd->tx_kicked = 0;
	rd->tx_stall_ticks = 0;
	rd->rx_next = 0;
	rd->rx_gen++;		/* a copy in flight is from the old ring */
	udi_dma_mem_barrier(rd->g[0].dmah);
}

/*
 * re_init after re_stop/re_reset: C+ command, the MAC address (config
 * write window), ring addresses, RXDV gate off, TXCFG, early TX
 * threshold, RXCFG, TX and RX on, the filter (re_iff), interrupts,
 * missed-packet counter, maximum receive length; then the link state.
 */
static void
s_bringup(rt_rdata_t *rd, rt_eng_t *e)
{
	udi_ubit32_t lo, hi;

	lo = (udi_ubit32_t)rd->mac[0] | ((udi_ubit32_t)rd->mac[1] << 8) |
	     ((udi_ubit32_t)rd->mac[2] << 16) |
	     ((udi_ubit32_t)rd->mac[3] << 24);
	hi = (udi_ubit32_t)rd->mac[4] | ((udi_ubit32_t)rd->mac[5] << 8);
	rd->link_up = FALSE;
	rd->link_mbps = 0;

	s_reset(rd, e);
	W16(e, RT_CPLUS_CMD, RT_CPLUS_VALUE);
	W8(e, RT_EECMD, RT_EEMODE_WRITECFG);
	W32(e, RT_IDR4, hi);
	W32(e, RT_IDR0, lo);
	W8(e, RT_EECMD, RT_EEMODE_OFF);
	W32(e, RT_RXLIST_HI, 0);
	W32(e, RT_RXLIST_LO, rd->g[0].bus + RT_RXRING_OFF);
	W32(e, RT_TXLIST_HI, 0);
	W32(e, RT_TXLIST_LO, rd->g[0].bus);
	RMW(e, RT_MISC, (udi_ubit32_t)~RT_MISC_RXDV_GATED, 0);
	W32(e, RT_TXCFG, RT_TXCFG_CONFIG |
	    (RT_LOOPBACK ? RT_TXCFG_LOOPBACK : 0));
	W8(e, RT_EARLY_TX_THRESH, 16);
	rd->rxcfg = rxcfg_value(rd);
	W32(e, RT_RXCFG, rd->rxcfg);
	W8(e, RT_COMMAND, RT_CMD_TX_ENB | RT_CMD_RX_ENB);
	s_mar(rd, e);
	W32(e, RT_RXCFG, rd->rxcfg);
	W16(e, RT_IMR, RT_INTRS);
	W16(e, RT_ISR, 0xFFFF);
	W32(e, RT_MISSEDPKT, 0);
	W16(e, RT_MAXRXPKTLEN, RT_BUFSZ);
	rd->e_tmp[0] = R32(e, RT_PHYSTAT);
}

static void tx_release_all(rt_rdata_t *rd);
static void link_eval(rt_rdata_t *rd, udi_ubit32_t status);

static void
enable_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];
	udi_nic_cb_t *cb;
	udi_nic_tx_cb_t *t;

	if (rd->cstep == 0) {
		rd->cstep = 1;
		rings_reset(rd);
		s_begin(e);
		s_bringup(rd, e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	cb = rd->enable_cb;
	/* not up if a disable or an unbind came in meanwhile */
	rd->up = st == UDI_OK && (cb != NULL || rd->enabled) &&
		 !rd->want_disable && rd->unbind_cb == NULL;
	if (st != UDI_OK)
		udi_debug_printf("rtl8168: bring-up failed\n");
	rd->enable_cb = NULL;
	if (cb != NULL) {
		t = rd->tx_free;
		rd->enabled = st == UDI_OK;
		udi_nsr_enable_ack(cb, st);
		if (st == UDI_OK && t != NULL) {
			rd->tx_free = NULL;	/* the NSR's now */
			udi_nsr_tx_rdy(t);
		}
	}
	if (rd->up) {
		link_eval(rd, s_val(e, rd->e_tmp[0]));
		rx_kick(rd);
	}
	link_report(rd);
	ctrl_sched(rd);
}

/* Full reset: quiesce, release TX, bring up again. */
static void
reset_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep == 0) {
		rd->cstep = 1;
		rd->resets++;
		rd->up = FALSE;
		udi_debug_printf("rtl8168: full reset\n");
		s_begin(e);
		s_reset(rd, e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	/* an RX copy still in flight finishes on its own (rx_gen) */
	tx_release_all(rd);
	if (!rd->enabled || rd->want_disable || rd->unbind_cb != NULL) {
		rd->cop = C_NONE;	/* a disable/unbind came in */
		ctrl_sched(rd);
		return;
	}
	rd->cop = C_ENABLE;
	rd->cstep = 0;
	enable_step(rd, UDI_OK);
}

/* ---- CTRL engine: link ------------------------------------------------ */

static void
link_eval(rt_rdata_t *rd, udi_ubit32_t status)
{
	udi_boolean_t up = (status & RT_PHYSTAT_LINK) != 0;

#if RT_LOOPBACK
	/* MAC loopback: the frames never reach the PHY, so its link (no
	 * cable on the test bench) does not matter */
	if (!up)
		status = RT_PHYSTAT_LINK | RT_PHYSTAT_FDX | RT_PHYSTAT_1000;
	up = TRUE;
#endif
	if (up) {
		rd->link_mbps = (status & RT_PHYSTAT_1000) ? 1000 :
				(status & RT_PHYSTAT_100) ? 100 : 10;
		rd->link_full = (status & RT_PHYSTAT_FDX) != 0;
	}
	if (up && !rd->link_up)
		udi_debug_printf("rtl8168: link up %d Mb/s %s duplex\n",
				 (int)rd->link_mbps,
				 rd->link_full ? "full" : "half");
	else if (!up && rd->link_up)
		udi_debug_printf("rtl8168: link down\n");
	rd->link_up = up;
}

static void
link_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];

	switch (rd->cstep++) {
	case 0:
		s_begin(e);
		rd->e_tmp[0] = R32(e, RT_PHYSTAT);
		eng_run(e, rd->vm, 0, ctrl_step);
		return;
	default:
		if (st == UDI_OK && rd->up)
			link_eval(rd, s_val(e, rd->e_tmp[0]));
		rd->cop = C_NONE;
		link_report(rd);
		if (rd->link_up)
			tx_start_queued(rd);
		ctrl_sched(rd);
		return;
	}
}

static void
filter_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep++ == 0) {
		s_begin(e);
		s_mar(rd, e);
		rd->rxcfg = rxcfg_value(rd);
		W32(e, RT_RXCFG, rd->rxcfg);
		eng_run(e, rd->vm, 0, ctrl_step);
		return;
	}
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

/* disable, and the quiesce of udi_nd_unbind_req: reset the chip */
static void
disable_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];

	(void)st;
	if (rd->cstep++ == 0) {
		s_begin(e);
		s_reset(rd, e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	rd->link_up = FALSE;
	rd->up = FALSE;
	tx_release_all(rd);
	rd->cop = C_NONE;
	ctrl_sched(rd);
}

/* teardown: the same reset, for an unbind with no NSR in front */
static void
teardown_quiesce_step(rt_rdata_t *rd, udi_status_t st)
{
	rt_eng_t *e = &rd->eng[ENG_CTRL];

	if (rd->cstep++ == 0) {
		s_begin(e);
		s_reset(rd, e);
		eng_run(e, rd->vm, 100, ctrl_step);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("rtl8168: quiesce at unbind timed out\n");
	rd->cop = C_NONE;
	rd->td_step = TD_DETACH;
	teardown_step(rd);
}

static void
ctrl_step(rt_rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_PROBE:		probe_step(rd, st); break;
	case C_ENABLE:		enable_step(rd, st); break;
	case C_LINK:		link_step(rd, st); break;
	case C_FILTER:		filter_step(rd, st); break;
	case C_RESET:		reset_step(rd, st); break;
	case C_DISABLE:		disable_step(rd, st); break;
	case C_TEARDOWN:	teardown_quiesce_step(rd, st); break;
	default:		udi_assert(0);
	}
}

static void
ctrl_start(rt_rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* Start the next pending CTRL request, if the engine is free. */
static void
ctrl_sched(rt_rdata_t *rd)
{
	if (rd->cop != C_NONE || rd->eng[ENG_CTRL].busy)
		return;
	if (rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	if (rd->want_disable) {
		rd->want_disable = FALSE;
		rd->req = 0;
		ctrl_start(rd, C_DISABLE);
	} else if (rd->unbind_cb != NULL) {
		idle_check(rd);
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
ctrl_request(rt_rdata_t *rd, udi_ubit8_t req)
{
	rd->req |= req;
	ctrl_sched(rd);
}

/* ---- link status to the NSR ------------------------------------------ */

static void
status_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled || rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		udi_cb_free(new_cb);
		idle_check(rd);
		return;
	}
	rd->link_reported = rd->link_up;
	s->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	link_report(rd);
}

static void
link_report(rt_rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy || rd->unbind_cb != NULL ||
	    rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(status_cb_got, rd->eng[ENG_STAT].gcb, RT_CB_NIC_STATUS,
		     rd->nic_ctrl_ch);
}

/* ---- TX ------------------------------------------------------------------ */

static void tx_kick_done(rt_rdata_t *rd, udi_status_t st);

/* The transmit poll doorbell: the chip walks the ring from where it
 * stopped to the first descriptor it does not own. */
static void
tx_kick(rt_rdata_t *rd)
{
	rt_eng_t *e = &rd->eng[ENG_TX];

	if (e->busy || !rd->up) {
		rd->tx_again = TRUE;
		return;
	}
	rd->tx_again = FALSE;
	if (rd->tx_kicked == rd->tx_prod)
		return;
	udi_dma_mem_barrier(rd->g[0].dmah);	/* descriptors first */
	s_begin(e);
	W8(e, RT_GTXSTART, RT_TXSTART_START);
	rd->tx_kicked = rd->tx_prod;
	eng_run(e, rd->vm, 0, tx_kick_done);
}

static void
tx_kick_done(rt_rdata_t *rd, udi_status_t st)
{
	(void)st;
	if (rd->unbind_cb != NULL || rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	if (rd->tx_again)
		tx_kick(rd);
}

/* Return completed TX cbs (OWN cleared by the chip) to the NSR. */
static void
tx_reclaim(rt_rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, *tail = NULL, *cb;

	if (rd->tx_cons == rd->tx_prod)
		return;
	udi_dma_mem_barrier(rd->g[0].dmah);
	while (rd->tx_cons != rd->tx_prod) {
		if (get_le32(txd(rd, rd->tx_cons)) & RT_DESC_OWN)
			break;
		cb = rd->txd_cb[rd->tx_cons];
		rd->txd_cb[rd->tx_cons] = NULL;
		if (cb != NULL) {
			cb->chain = NULL;
			if (tail)
				tail->chain = cb;
			else
				head = cb;
			tail = cb;
			rd->tx_packets++;
		}
		rd->tx_cons = (udi_ubit16_t)((rd->tx_cons + 1) % RT_NTXD);
	}
	if (head != NULL) {
		if (rd->enabled && rd->unbind_cb == NULL)
			udi_nsr_tx_rdy(head);
		else {
			tail->chain = rd->tx_free;
			rd->tx_free = head;
		}
	}
}

/* Put one frame on the ring; FALSE if there is no room. */
static udi_boolean_t
tx_put(rt_rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	udi_ubit8_t *d, *slot;
	udi_size_t len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
	udi_ubit16_t next = (udi_ubit16_t)((rd->tx_prod + 1) % RT_NTXD);
	rt_grant_t *g;
	int i = rd->tx_prod;

	if (next == rd->tx_cons)
		return FALSE;
	if (len < RT_MIN_FRAME || len > RT_MAX_FRAME) {
		/* not sendable: hand the cb straight back */
		rd->tx_discards++;
		cb->chain = NULL;
		udi_nsr_tx_rdy(cb);
		return TRUE;
	}
	g = &rd->g[RT_G_TXBUF + i / 2];
	slot = (udi_ubit8_t *)g->va + (i & 1) * RT_BUFSZ;
	udi_buf_read(cb->tx_buf, 0, len, slot);
	if (len < RT_PAD_FRAME) {
		/* the 8168G+ pad on their own; this keeps the pad zero
		 * on any part that does not */
		udi_memset(slot + len, 0, RT_PAD_FRAME - len);
		len = RT_PAD_FRAME;
	}
	d = txd(rd, i);
	put_le32(d + 4, 0);
	put_le32(d + 8, g->bus + (i & 1) * RT_BUFSZ);
	put_le32(d + 12, 0);
	udi_dma_mem_barrier(rd->g[0].dmah);
	put_le32(d, RT_DESC_OWN | RT_DESC_FS | RT_DESC_LS |
		 (i == RT_NTXD - 1 ? RT_DESC_EOR : 0) | (udi_ubit32_t)len);
	rd->txd_cb[i] = cb;
	rd->tx_prod = next;
	return TRUE;
}

static void
tx_start_queued(rt_rdata_t *rd)
{
	udi_boolean_t any = FALSE;
	udi_nic_tx_cb_t *cb;

	/* nothing goes on the ring while the link is down */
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

/* Release every TX cb (reset/disable/unbind): on the ring and queued. */
static void
tx_release_all(rt_rdata_t *rd)
{
	udi_nic_tx_cb_t *cb, *head = NULL;
	int i;

	for (i = 0; i < RT_NTXD; i++)
		if ((cb = rd->txd_cb[i]) != NULL) {
			rd->txd_cb[i] = NULL;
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
	rd->tx_cons = rd->tx_prod = rd->tx_kicked = 0;
	if (head != NULL) {
		if (rd->enabled && rd->unbind_cb == NULL)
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
rt_nd_tx_req(udi_nic_tx_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *next;

	for (; cb != NULL; cb = next) {
		next = cb->chain;
		cb->chain = NULL;
		if (rd->unbind_cb != NULL || !rd->nic_bound) {
			/* the NSR is going: keep it, freed at unbind */
			cb->chain = rd->tx_free;
			rd->tx_free = cb;
			continue;
		}
		if (rd->txq_tail)
			rd->txq_tail->chain = cb;
		else
			rd->txq_head = cb;
		rd->txq_tail = cb;
	}
	tx_start_queued(rd);
}

static void
rt_nd_exp_tx_req(udi_nic_tx_cb_t *cb)
{
	rt_nd_tx_req(cb);
}

static void
rt_nd_tx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- RX ------------------------------------------------------------------ */

static void rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf);

static udi_ubit8_t *
rx_buf_va(rt_rdata_t *rd, int i)
{
	return (udi_ubit8_t *)rd->g[RT_G_RXBUF + i / 2].va +
	       (i & 1) * RT_BUFSZ;
}

/* Descriptor rx_next is consumed: give it back to the chip. */
static void
rx_recycle(rt_rdata_t *rd)
{
	rx_arm(rd, rd->rx_next);
	rd->rx_next = (udi_ubit16_t)((rd->rx_next + 1) % RT_NRXD);
}

static void
rx_kick(rt_rdata_t *rd)
{
	udi_ubit32_t w, len;
	udi_nic_rx_cb_t *cb;
	int i;

	if (rd->rx_busy) {
		rd->rx_more = TRUE;
		return;
	}
	rd->rx_more = FALSE;
	while (rd->up && rd->unbind_cb == NULL) {
		udi_dma_mem_barrier(rd->g[0].dmah);
		i = rd->rx_next;
		w = get_le32(rxd(rd, i));
		if (w & RT_DESC_OWN)
			break;
		len = w & RT_RXD_LEN;
		if ((w & (RT_DESC_FS | RT_DESC_LS)) !=
		    (RT_DESC_FS | RT_DESC_LS) || (w & RT_RXD_RES) ||
		    len < RT_MIN_FRAME + RT_FCS ||
		    len > RT_MAX_FRAME + 4 + RT_FCS) {
			/* errored, or part of a frame larger than a buffer
			 * (a VLAN-tagged 1518 is delivered whole) */
			rd->rx_errors++;
			rx_recycle(rd);
			continue;
		}
		len -= RT_FCS;
		if ((cb = rd->rx_head) == NULL)
			break;			/* rx_rdy will kick */
		rd->rx_head = cb->chain;
		if (rd->rx_head == NULL)
			rd->rx_tail = NULL;
		cb->chain = NULL;
		rd->rx_busy = TRUE;
		rd->rx_cb_gen = rd->rx_gen;
		{
			udi_ubit8_t *p = rx_buf_va(rd, i);

			rd->rx_cb_match = (p[0] & p[1] & p[2] & p[3] & p[4] &
					   p[5]) == 0xFF ? UDI_NIC_RX_BROADCAST :
					  (p[0] & 1) ? UDI_NIC_RX_HASH :
					  UDI_NIC_RX_EXACT;
			/* may call back before it returns */
			udi_buf_write(rx_buf_done, UDI_GCB(cb), p, len,
				      cb->rx_buf, 0, cb->rx_buf != NULL ?
				      cb->rx_buf->buf_size : 0, rd->buf_path);
		}
		return;
	}
}

static void
rx_buf_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	rt_rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = new_buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = rd->rx_cb_match;
	rd->rx_busy = FALSE;
	if (rd->rx_cb_gen != rd->rx_gen)	/* the ring was reset under the
						 * copy: the data may be torn */
		cb->rx_status = UDI_NIC_RX_OTHER_ERR;
	if (rd->unbind_cb != NULL || !rd->nic_bound) {
		/* the NSR is going: the cb is ours to free (netmap.c) */
		if (new_buf != NULL)
			udi_buf_free(new_buf);
		udi_cb_free(gcb);
		idle_check(rd);
		return;
	}
	rd->rx_packets++;
	if (rd->rx_cb_gen == rd->rx_gen)
		rx_recycle(rd);
	/* (else the rings were reset meanwhile: deliver it marked) */
	udi_nsr_rx_ind(cb);
	if (rd->td_step != TD_NONE) {
		idle_check(rd);
		return;
	}
	rx_kick(rd);
}

static void
rt_nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_rx_cb_t *next;

	if (rd->unbind_cb != NULL || !rd->nic_bound) {
		/* late (the NSR is going): free them */
		for (; cb != NULL; cb = next) {
			next = cb->chain;
			if (cb->rx_buf != NULL)
				udi_buf_free(cb->rx_buf);
			udi_cb_free(UDI_GCB(cb));
		}
		return;
	}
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
rt_nd_rx_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- interrupts --------------------------------------------------------- */

static void
rt_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t r = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	if (rd->up) {
		if (r & RT_ISR_SYSTEM_ERR) {
			udi_debug_printf("rtl8168: system error\n");
			rd->up = FALSE;
			ctrl_request(rd, REQ_RESET);
			udi_intr_event_rdy(cb);
			return;
		}
		if (r & RT_ISR_LINKCHG)
			ctrl_request(rd, REQ_LINK);
		if (r & (RT_ISR_RX_DESC_UNAVAIL | RT_ISR_FIFO_OFLOW))
			rd->rx_overruns++;
		if (r & (RT_ISR_RX_OK | RT_ISR_RX_ERR |
			 RT_ISR_RX_DESC_UNAVAIL | RT_ISR_FIFO_OFLOW))
			rx_kick(rd);
		if (r & (RT_ISR_TX_OK | RT_ISR_TX_ERR)) {
			tx_reclaim(rd);
			tx_start_queued(rd);
		}
	}
	udi_intr_event_rdy(cb);
}

static void
rt_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* RT_TICK_MS: link poll, RX/TX safety net, TX watchdog. */
static void
rt_tick(void *context, udi_ubit32_t nmissed)
{
	rt_rdata_t *rd = context;

	(void)nmissed;
#if RT_DIAG
	udi_debug_printf("rtl8168: diag up %d en %d link %d cop %d req %x "
			 "eng %d%d\n", rd->up, rd->enabled, rd->link_up,
			 rd->cop, rd->req, rd->eng[0].busy, rd->eng[1].busy);
	udi_debug_printf("rtl8168: diag rx_next %d busy %d head %d\n",
			 rd->rx_next, rd->rx_busy, rd->rx_head != NULL);
	udi_debug_printf("rtl8168: diag tx %d/%d kicked %d q %d free %d "
			 "intr %u\n", rd->tx_cons, rd->tx_prod,
			 rd->tx_kicked, rd->txq_head != NULL,
			 rd->tx_free != NULL, (unsigned)rd->n_intr);
#endif
	if (!rd->up || rd->unbind_cb != NULL)
		return;
	ctrl_request(rd, REQ_LINK);
	rx_kick(rd);
	tx_reclaim(rd);
	tx_start_queued(rd);
	if (rd->tx_cons != rd->tx_prod && rd->link_up) {
		if (rd->tx_cons == rd->tx_cons_seen) {
			if (++rd->tx_stall_ticks >= RT_TX_WATCHDOG) {
				udi_debug_printf("rtl8168: transmit stalled\n");
				rd->tx_stall_ticks = 0;
				rd->up = FALSE;
				ctrl_request(rd, REQ_RESET);
				return;
			}
		} else
			rd->tx_stall_ticks = 0;
		rd->tx_cons_seen = rd->tx_cons;
		/* re-ring the doorbell: a poll the chip missed */
		rd->tx_kicked = (udi_ubit16_t)((rd->tx_prod + RT_NTXD - 1) %
					       RT_NTXD);
		tx_kick(rd);
	} else
		rd->tx_stall_ticks = 0;
}

/* ---- management --------------------------------------------------------- */

static void
rt_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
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
rt_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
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
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, RT_OPS_CTRL);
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

/*
 * UDI_DMGMT_UNBIND (the NSR is gone): wait for the engines, quiesce the
 * chip (reset), stop the tick, detach the interrupt, unbind from the
 * bus, free everything, ack.
 */
static void td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static udi_boolean_t
engines_idle(rt_rdata_t *rd)
{
	int i;

	for (i = 0; i < ENG_SCRIPTS; i++)
		if (rd->eng[i].busy)
			return FALSE;
	return rd->cop == C_NONE && !rd->status_busy && !rd->rx_busy;
}

/* A flow finished: an unbind or a teardown may be waiting for that. */
static void
idle_check(rt_rdata_t *rd)
{
	if (rd->unbind_cb != NULL)
		unbind_try(rd);
	else if (rd->td_step == TD_WAIT)
		teardown_step(rd);
}

static void
teardown_step(rt_rdata_t *rd)
{
	udi_mgmt_cb_t *m;
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;
	int i;

	switch (rd->td_step) {
	case TD_WAIT:
		if (rd->tick_on) {
			udi_timer_cancel(rd->eng[ENG_TICK].gcb);
			rd->tick_on = FALSE;
		}
		rd->up = FALSE;
		rd->enabled = FALSE;
		if (!engines_idle(rd) || rd->unbind_cb != NULL)
			return;		/* idle_check calls again */
		rd->td_step = TD_QUIESCE;
		ctrl_start(rd, C_TEARDOWN);
		return;
	case TD_DETACH:
		if (rd->intr_attached) {
			udi_cb_alloc(td_detach_cb, rd->eng[ENG_STAT].gcb,
				     RT_CB_INTR_DETACH, rd->bind_gcb->channel);
			return;
		}
		rd->td_step = TD_UNBIND;
		/* FALLTHROUGH */
	case TD_UNBIND:
		rd->td_step = TD_FREE;
		udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
		return;
	case TD_FREE:
		for (i = 0; i < rd->n_grant; i++)
			udi_dma_free(rd->g[i].dmah);
		rd->n_grant = 0;
		if (rd->have_path)
			udi_buf_path_free(rd->buf_path);
		rd->have_path = FALSE;
		/* (the preprocessing handle went to the bridge with
		 * udi_intr_attach_req: not ours to unmap) */
		udi_pio_unmap(rd->vm);
		udi_pio_unmap(rd->cfg);
		udi_dma_constraints_free(rd->constraints);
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
		for (i = 0; i < ENG_N; i++) {
			if (rd->eng[i].mem != NULL)
				udi_mem_free(rd->eng[i].mem);
			rd->eng[i].mem = NULL;
			if (rd->eng[i].gcb != NULL)
				udi_cb_free(rd->eng[i].gcb);
			rd->eng[i].gcb = NULL;
		}
		m = rd->unbind_mgmt;
		rd->unbind_mgmt = NULL;
		rd->td_step = TD_NONE;
		udi_debug_printf("rtl8168: unbound (%u tx, %u rx, %u rx errors, "
				 "%u interrupts, %u resets)\n",
				 (unsigned)rd->tx_packets,
				 (unsigned)rd->rx_packets,
				 (unsigned)rd->rx_errors, (unsigned)rd->n_intr,
				 (unsigned)rd->resets);
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

static void
td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
rt_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	rd->td_step = TD_UNBIND;
	teardown_step(rd);
}

static void
rt_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->unbind_mgmt != NULL) {
		rd->bind_gcb = NULL;
		udi_cb_free(UDI_GCB(cb));
		teardown_step(rd);
	}
}

static void
rt_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->unbind_mgmt != NULL ||
	    rd->bind_gcb == NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	udi_debug_printf("rtl8168: unbind\n");
	rd->unbind_mgmt = cb;
	rd->want_disable = FALSE;
	rd->enable_cb = NULL;
	rd->req = 0;
	rd->td_step = TD_WAIT;
	teardown_step(rd);
}

static void
rt_final_cleanup_req(udi_mgmt_cb_t *cb)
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
bind_fail(rt_rdata_t *rd, udi_status_t st)
{
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), st);
}

static void
rt_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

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
rt_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->init_i = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, RT_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->eng[rd->init_i].gcb = new_cb;
	if (++rd->init_i < ENG_N) {
		udi_cb_alloc(bind_gcb_got, gcb, RT_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	rt_rdata_t *rd = gcb->context;

	rd->buf_path = path;
	rd->have_path = TRUE;
	rd->init_i = 0;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	rt_rdata_t *rd = gcb->context;

	if (rd->init_i < ENG_SCRIPTS) {
		rd->eng[rd->init_i].mem = mem;
		if (++rd->init_i < ENG_SCRIPTS) {
			udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE,
				      UDI_MEM_MOVABLE);
			return;
		}
	}
	rd->init_i = 0;
	udi_pio_map(bind_pio_got, gcb, RT_MMIO_BAR, 0, RT_MMIO_LEN,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rt_rdata_t *rd = gcb->context;
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 8 },	/* rings: 256 bytes */
		{ UDI_DMA_ELEMENT_LENGTH_BITS, 13 }
	};

	switch (rd->init_i++) {
	case 0:
		rd->vm = h;
		udi_pio_map(bind_pio_got, gcb, RT_MMIO_BAR, 0, RT_MMIO_LEN,
			    isr_list, NELEM(isr_list), UDI_PIO_LITTLE_ENDIAN,
			    0, 0);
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
	rt_rdata_t *rd = gcb->context;

	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->constraints = c;
	rd->n_grant = 0;
	udi_dma_mem_alloc(bind_dma_got, gcb, c, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, RT_GRANT, 0);
}

static void
bind_dma_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rt_rdata_t *rd = gcb->context;
	rt_grant_t *g = &rd->g[rd->n_grant];

	(void)gap; (void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < RT_GRANT) {
		udi_debug_printf("rtl8168: DMA grant %d unusable\n",
				 (int)rd->n_grant);
		if (mem != NULL)
			udi_dma_free(h);
		bind_fail(rd, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	g->va = mem;
	g->dmah = h;
	g->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++rd->n_grant < RT_NGRANT) {
		udi_dma_mem_alloc(bind_dma_got, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, RT_GRANT, 0);
		return;
	}
	/* chip probe on the CTRL engine; continues in bind_continue */
	ctrl_start(rd, C_PROBE);
}

static void
bind_continue(rt_rdata_t *rd)
{
	udi_channel_spawn(bind_intr_channel, rd->bind_gcb,
			  rd->bind_gcb->channel, 0, RT_OPS_IRQ, rd);
}

static void
bind_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	rt_rdata_t *rd = gcb->context;

	rd->intr_channel = ch;
	udi_cb_alloc(bind_intr_attach, gcb, RT_CB_INTR, gcb->channel);
}

static void
bind_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->isr;
	udi_intr_attach_req(a);
}

static void
rt_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, st);
		return;
	}
	rd->intr_attached = TRUE;
	rd->n_intr_event_cb = 0;
	udi_cb_alloc(bind_event_cb, rd->bind_gcb, RT_CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
bind_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;
	udi_time_t t;

	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_event_cb < RT_NUM_INTR_EVENT_CBS) {
		udi_cb_alloc(bind_event_cb, gcb, RT_CB_INTR_EVENT,
			     rd->intr_channel);
		return;
	}
	t.seconds = RT_TICK_MS / 1000;
	t.nanoseconds = (RT_TICK_MS % 1000) * 1000000UL;
	udi_timer_start_repeating(rt_tick, rd->eng[ENG_TICK].gcb, t);
	rd->tick_on = TRUE;
	udi_channel_event_complete(UDI_MCB(rd->active_cb,
				   udi_channel_event_cb_t), UDI_OK);
}

/* ---- NIC control ---------------------------------------------------------- */

static void nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch);
static void nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
rt_nd_ctrl_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rt_nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_idx, udi_index_t rx_idx)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	rt_rdata_t *rd = gcb->context;

	rd->nic_ctrl_ch = gcb->channel;
	rd->rx_chan_index = rx_idx;
	udi_channel_spawn(nic_bind_tx_ch, gcb, gcb->channel, tx_idx,
			  RT_OPS_TX, rd);
}

static void
nic_bind_tx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	rt_rdata_t *rd = gcb->context;

	rd->tx_channel = ch;
	udi_channel_spawn(nic_bind_rx_ch, gcb, gcb->channel, rd->rx_chan_index,
			  RT_OPS_RX, rd);
}

static void
nic_bind_rx_ch(udi_cb_t *gcb, udi_channel_t ch)
{
	rt_rdata_t *rd = gcb->context;

	rd->rx_channel = ch;
	rd->n_tx_cbs = 0;
	udi_cb_alloc(nic_bind_tx_cb, gcb, RT_CB_NIC_TX, rd->tx_channel);
}

static void
nic_bind_tx_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rt_rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *t = UDI_MCB(new_cb, udi_nic_tx_cb_t);
	udi_nic_bind_cb_t *cb;

	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < RT_NTXCB) {
		udi_cb_alloc(nic_bind_tx_cb, gcb, RT_CB_NIC_TX,
			     rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_GIGETHER;
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;		/* no checksum offload */
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = RT_MAX_MCAST;
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	rd->nic_bound = TRUE;
	udi_nsr_bind_ack(cb, UDI_OK);
}

/*
 * udi_nd_unbind_req: the NSR goes away.  Stop the chip (a reset: no DMA
 * after it), wait for every flow that holds one of the NSR's cbs, then
 * free the receive cbs we hold (theirs, handed to us: netmap.c expects
 * the ND to free them) and the transmit cbs we hold (ours).
 */
static void
unbind_try(rt_rdata_t *rd)
{
	udi_nic_rx_cb_t *r;
	udi_nic_tx_cb_t *t;
	udi_nic_cb_t *cb;

	if (rd->unbind_cb == NULL || !engines_idle(rd) || rd->want_disable)
		return;
	while ((r = rd->rx_head) != NULL) {
		rd->rx_head = r->chain;
		if (r->rx_buf != NULL)
			udi_buf_free(r->rx_buf);
		udi_cb_free(UDI_GCB(r));
	}
	rd->rx_tail = NULL;
	while ((t = rd->tx_free) != NULL) {
		rd->tx_free = t->chain;
		if (t->tx_buf != NULL)
			udi_buf_free(t->tx_buf);
		udi_cb_free(UDI_GCB(t));
	}
	cb = rd->unbind_cb;
	rd->unbind_cb = NULL;
	rd->nic_bound = FALSE;
	udi_nsr_unbind_ack(cb, UDI_OK);
	if (rd->unbind_mgmt != NULL)
		teardown_step(rd);
}

static void
rt_nd_unbind_req(udi_nic_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	rd->unbind_cb = cb;
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_up = rd->link_reported = FALSE;
	rd->req = 0;
	if (rd->enable_cb != NULL) {
		/* an enable not finished: refuse it (netmap frees the cb) */
		udi_nic_cb_t *e = rd->enable_cb;

		rd->enable_cb = NULL;
		udi_nsr_enable_ack(e, UDI_STAT_ABORTED);
	}
	rd->want_disable = TRUE;
	ctrl_sched(rd);
	unbind_try(rd);
}

static void
rt_nd_enable_req(udi_nic_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	rd->enable_cb = cb;
	ctrl_sched(rd);
}

static void
rt_nd_disable_req(udi_nic_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

	/* udi_nd_disable_req has no ack: the cb is ours to free (as
	 * shrkudi and pseudond do) */
	udi_cb_free(UDI_GCB(cb));
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_up = rd->link_reported = FALSE;
	rd->req = 0;
	rd->want_disable = TRUE;
	ctrl_sched(rd);
}

/*
 * The multicast hash (re_iff): the top 6 bits of the big-endian CRC-32
 * of the address pick one of 64 bits; 0-31 in mar[0], 32-63 in mar[1].
 */
static void
mar_add(rt_rdata_t *rd, const udi_ubit8_t *a)
{
	udi_ubit32_t crc = 0xFFFFFFFFUL, carry;
	udi_ubit8_t c;
	int i, j;

	for (i = 0; i < 6; i++) {
		c = a[i];
		for (j = 0; j < 8; j++) {
			carry = ((crc >> 31) & 1) ^ (c & 1);
			crc = (crc << 1) & 0xFFFFFFFFUL;
			c >>= 1;
			if (carry)
				crc = (crc ^ 0x04C11DB6UL) | carry;
		}
	}
	i = (int)(crc >> 26);
	rd->mar[i >> 5] |= 1UL << (i & 31);
}

/*
 * ADD_MULTI/DEL_MULTI: data_buf holds addresses; the ones from index
 * `indicator` on are the complete set to enable (shrkudi's reading of
 * the NIC spec; the original mapper sends the whole set with indicator 0).
 */
static udi_status_t
mcast_set(rt_rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_ubit8_t a[6];
	udi_size_t n, i;

	n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0;
	rd->mar[0] = rd->mar[1] = 0;
	rd->mc_overflow = FALSE;
	if (cb->indicator > n)
		return UDI_STAT_INVALID_STATE;
	if (n - cb->indicator > RT_MAX_MCAST) {
		rd->mc_overflow = TRUE;
		return UDI_OK;
	}
	for (i = cb->indicator; i < n; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		if (!(a[0] & 1))
			continue;		/* not a group address */
		mar_add(rd, a);
	}
	return UDI_OK;
}

static void
ctrl_mac_done(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = new_buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
rt_nd_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = mcast_set(rd, cb);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(ctrl_mac_done, UDI_GCB(cb), rd->mac, 6,
			      cb->data_buf, 0, cb->data_buf != NULL ?
			      cb->data_buf->buf_size : 0, rd->buf_path);
		return;
	case UDI_NIC_HW_RESET:
		if (rd->enabled)
			ctrl_request(rd, REQ_RESET);
		udi_nsr_ctrl_ack(cb, UDI_OK);
		return;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st == UDI_OK && rd->enabled)
		ctrl_request(rd, REQ_FILTER);
	udi_nsr_ctrl_ack(cb, st);
}

static void
rt_nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	rt_rdata_t *rd = UDI_GCB(cb)->context;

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
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = 0;
	if (reset_statistics) {
		rd->tx_packets = rd->rx_packets = rd->rx_errors = 0;
		rd->tx_discards = rd->rx_discards = rd->rx_overruns = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

static udi_mgmt_ops_t rt_mgmt_ops = {
	rt_usage_ind,
	rt_enumerate_req,
	rt_devmgmt_req,
	rt_final_cleanup_req
};
static udi_bus_device_ops_t rt_bus_dev_ops = {
	rt_bus_channel_event_ind,
	rt_bus_bind_ack,
	rt_bus_unbind_ack,
	rt_intr_attach_ack,
	rt_intr_detach_ack
};
static udi_intr_handler_ops_t rt_intr_ops = {
	rt_intr_channel_event_ind,
	rt_intr_event_ind
};
static udi_nd_ctrl_ops_t rt_nd_ctrl_ops = {
	rt_nd_ctrl_channel_event_ind,
	rt_nd_bind_req,
	rt_nd_unbind_req,
	rt_nd_enable_req,
	rt_nd_disable_req,
	rt_nd_ctrl_req,
	rt_nd_info_req
};
static udi_nd_tx_ops_t rt_nd_tx_ops = {
	rt_nd_tx_channel_event_ind,
	rt_nd_tx_req,
	rt_nd_exp_tx_req
};
static udi_nd_rx_ops_t rt_nd_rx_ops = {
	rt_nd_rx_channel_event_ind,
	rt_nd_rx_rdy
};

static const udi_ubit8_t rt_flags_8[8] = { 0 };

static udi_primary_init_t rt_primary_init = {
	&rt_mgmt_ops,
	rt_flags_8,		/* mgmt op flags */
	0,			/* mgmt scratch */
	4,			/* enumeration attr list length */
	sizeof (rt_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t rt_ops_init_list[] = {
	{ RT_OPS_DEV, RT_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rt_bus_dev_ops, rt_flags_8 },
	{ RT_OPS_CTRL, RT_META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rt_nd_ctrl_ops, rt_flags_8 },
	{ RT_OPS_TX, RT_META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rt_nd_tx_ops, rt_flags_8 },
	{ RT_OPS_RX, RT_META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rt_nd_rx_ops, rt_flags_8 },
	{ RT_OPS_IRQ, RT_META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rt_intr_ops, rt_flags_8 },
	{ 0 }
};

static udi_cb_init_t rt_cb_init_list[] = {
	{ RT_CB_BUS_BIND, RT_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ RT_CB_INTR, RT_META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ RT_CB_INTR_EVENT, RT_META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0,
	  NULL },
	{ RT_CB_NIC_STATUS, RT_META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ RT_CB_NIC_TX, RT_META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ RT_CB_INTR_DETACH, RT_META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0,
	  NULL },
	{ 0 }
};

static udi_gcb_init_t rt_gcb_init_list[] = {
	{ RT_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&rt_primary_init,
	NULL,			/* secondary regions */
	rt_ops_init_list,
	rt_cb_init_list,
	rt_gcb_init_list,
	NULL			/* cb_select_list */
};
