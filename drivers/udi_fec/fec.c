/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_fec/fec.c -- UDI network driver for the Fast Ethernet
 * Controller of Freescale's ColdFire MCF5208 and i.MX25, and for its
 * successor ENET in the i.MX6 and i.MX7. PROVENANCE.md says where the facts
 * about the hardware come from. One region, strict C90.
 *
 * The variants
 *   ColdFire: big-endian registers and descriptors, and an interrupt line for
 *   each event. i.MX: little-endian, one line for all. ENET: 32-byte
 *   ("enhanced") descriptors and more registers. The i.MX7 must not use the
 *   software reset while its AXI bus is busy, so the driver only disables it.
 *
 * Structure
 *   CTRL   Everything but the data path is a list of register operations in
 *          memory (struct entry) that one PIO transaction list, vm_list,
 *          carries out: probe, start, stop, PHY, filter. One operation runs
 *          at a time. ctrl_next() picks the next one.
 *   TX, RX, RECLAIM   The flows of the data path. Each has its own control
 *          block and runs alone. A flow ends by itself soon after rd->up
 *          is FALSE. CTRL waits for that before it touches the rings.
 *
 *   Frames are copied to and from 2 KiB slots in DMA memory. Descriptor N
 *   always uses slot N. A descriptor's owner bit is written last, after
 *   a barrier. The controller continues where it stopped when a doorbell
 *   (RDAR, TDAR) is written, so a ring that ran dry needs nothing else.
 *
 *   There is no use of the PHY's interrupt, which boards wire differently. A
 *   tick polls the PHY, and rings the doorbells again: some i.MX6 and i.MX7
 *   lose a write to TDAR (errata ERR006358 and ERR007885).
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_nic.h>

#include "fec_hw.h"

/* ---- indices of udiprops.txt ---------------------------------------------- */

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

/* ---- sizes -------------------------------------------------------------------- */

#define N_RX		32
#define N_TX		32
#define PAGE		4096
#define SLOT		2048
#define RX_RING_OFF	2048		/* in page 0, behind the transmit ring */
#define N_PAGES		(1 + (N_RX + N_TX) / 2)
#define N_TX_CBS	(N_TX - 1)	/* one descriptor stays free */

#define MIN_FRAME	14
#define PAD_FRAME	60		/* without checksum */
#define MAX_FRAME	1514
#define FCS		4
#define MAX_RX		1522		/* with a VLAN tag and checksum */
#define RX_BUF		1536		/* a multiple of 64, below 2 KiB */

#define MAX_IRQS	4
#define EVENT_CBS	4
#define TICK_MS		500
#define STALLED		4		/* ticks without a frame sent */
#define NO_PHY		0xff

#define EV_USED		(EV_TXF | EV_RXF | EV_EBERR)
/* the upper halves, as an interrupt reports them */
#define IR_TXF		((udi_ubit16_t)(EV_TXF >> 16))
#define IR_RXF		((udi_ubit16_t)(EV_RXF >> 16))
#define IR_EBERR	((udi_ubit16_t)(EV_EBERR >> 16))
#define IR_TX_ERRORS	((udi_ubit16_t)((EV_LC | EV_RL | EV_UN) >> 16))
#define IR_ALL		(IR_TXF | IR_RXF | IR_EBERR | IR_TX_ERRORS)

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- the variants ------------------------------------------------------------- */

#define V_ENET		0x01	/* ENET: enhanced descriptors, own MSCR formula */
#define V_BIG		0x02	/* big-endian */
#define V_GASKET	0x04	/* the MIIGSK block selects MII or RMII */
#define V_NO_RESET	0x08	/* ECR.RESET may hang the bus */
#define V_ALL_IRQS	0x10	/* all interrupts of the node are the MAC's */

static const struct {
	const char	*compatible;
	udi_ubit8_t	flags;
} variants[] = {
	{ "fsl,imx25-fec", V_GASKET },
	{ "fsl,imx6ul-fec", V_ENET },
	{ "fsl,imx6q-fec", V_ENET },
	{ "fsl,imx7d-fec", V_ENET | V_NO_RESET },
	{ "fsl,mcf-fec", V_BIG | V_ALL_IRQS }
};

/* ---- PIO ------------------------------------------------------------------------- */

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
#define IN4(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT4(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* An operation on a register. The names of its arguments are those of the
 * op_ functions below. */
struct entry {
	udi_ubit32_t	op, reg, a, b;
};
#define OP_END		0
#define OP_WRITE	1	/* reg = a */
#define OP_READ		2	/* a = reg */
#define OP_POLL		3	/* until (reg & a) == b */
#define OP_WAIT		4	/* a milliseconds */

#define MAX_ENTRIES	96	/* a start with its PHY setup needs about 50 */
/* the first entry of the memory holds the position and the poll count */
#define VM_SIZE		(sizeof (struct entry) * (1 + MAX_ENTRIES))
#define POLL_READS	50	/* of a register before the driver sleeps 1 ms */

/* how vm_list ends */
#define VM_DONE		0
#define VM_WAIT		1
#define VM_POLL		2

/* R7 position, R6 memory address, R0 op, R1 register, R2 a, R3 b */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0), LDM(R6, R7),
	LABEL(8),				/* the next entry */
	MOV(R6, R7), LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R6, MINUS(4)),			/* R6 = &a */
	ADDI(R7, 16),
	SKIPNZ(R0), ENDI(VM_DONE),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(1),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(2),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(3),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAIT),
	LABEL(1),
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(2),
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(3),
	IMM(R6, 4), LDM(R6, R5),
	LABEL(4),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(4),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL)
};

/* The doorbells. Any value will do. This is what they read as. */
#define L_RDAR		0
#define L_TDAR		1
static udi_pio_trans_t bell_list[] = {
	IMM(R0, 0x0100), SHL(R0, 16), OUT4(R0, R_RDAR), ENDI(0),
	LABEL(L_TDAR),
	IMM(R0, 0x0100), SHL(R0, 16), OUT4(R0, R_TDAR), ENDI(0)
};

/*
 * Interrupt preprocessing. Label 0 arms and touches nothing. The others
 * acknowledge what is there and return its upper half. The mask is read, too:
 * on a shared line the driver must not claim what it has switched off.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), BR(9),
	LABEL(1), LABEL(2), LABEL(3),
	IN4(R0, R_EIR), IN4(R1, R_EIMR),
	{ UDI_PIO_AND + R1, B4, R0 },
	SKIPNZ(R1), BR(8),
	SHR(R0, 16), { UDI_PIO_AND_IMM + R0, B4, IR_ALL },
	MOV(R1, R0), SHL(R1, 16), OUT4(R1, R_EIR),
	{ UDI_PIO_END, B2, R0 },
	LABEL(8), IMM(R0, UDI_INTR_UNCLAIMED),
	LABEL(9), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* ---- region data ------------------------------------------------------------------ */

typedef struct {
	udi_ubit8_t	*va;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
} page_t;

enum {	C_IDLE, C_PROBE, C_START, C_STOP, C_LINK, C_FILTER, C_QUIT };

#define REQ_LINK	0x1
#define REQ_FILTER	0x2
#define REQ_RESET	0x4

typedef struct rdata {
	udi_init_context_t	init;		/* the environment's, not zero */

	/* bind */
	udi_channel_event_cb_t	*bound_cb;
	udi_cb_t	*bus_gcb;		/* bound to the bus */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_dma_constraints_t	constraints;
	udi_boolean_t	have_constraints, have_path, swap, tick_on;
	udi_boolean_t	probed;			/* the registers answer */
	udi_buf_path_t	path;
	udi_pio_handle_t regs, bells, intr_regs;
	udi_channel_t	intr_channel[MAX_IRQS];
	udi_ubit8_t	n_irqs, n_attached, n_event_cbs, step, n_pages;
	page_t		page[N_PAGES];
	udi_ubit8_t	attr[64];

	/* control blocks */
	udi_cb_t	*ctrl_gcb, *tx_gcb, *rx_gcb, *reclaim_gcb;
	udi_cb_t	*status_gcb, *tick_gcb;

	/* what the node says */
	udi_ubit8_t	variant;
	udi_ubit32_t	reg_size, clock_hz, base;
	udi_ubit32_t	mode;			/* RCR_MII, _RMII or _RGMII */
	udi_boolean_t	mode_known;
	udi_ubit32_t	fixed_mbps;		/* 0: ask the PHY */
	udi_ubit8_t	phy, phy_last;
	udi_boolean_t	phy_1000;
	udi_ubit8_t	mac[6];

	/* CTRL */
	struct entry	*vm;
	udi_ubit16_t	n;
	udi_ubit16_t	polls;			/* ms left */
	udi_ubit16_t	got[8];			/* entries that read */
	udi_ubit8_t	cop, cstep, req;
	udi_boolean_t	running;		/* started and not stopped */
	udi_boolean_t	want_stop, phy_set_up, failed;
	udi_ubit32_t	mbps;			/* the MAC is set to */
	udi_boolean_t	full;
	udi_boolean_t	promisc, allmulti;
	udi_ubit32_t	hash[2];		/* GALR, GAUR */

	/* NIC */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_nic_cb_t	*enable_cb, *unbind_cb;
	udi_boolean_t	bound, enabled;
	udi_boolean_t	up;			/* the data path may run */
	udi_boolean_t	link, link_told, telling;

	/* transmit: cons <= given <= prod */
	udi_nic_tx_cb_t	*tx_free;
	udi_nic_tx_cb_t	*tx_head, *tx_tail;	/* not on the ring yet */
	udi_nic_tx_cb_t	*tx_cb[N_TX];
	udi_ubit8_t	n_tx_cbs;
	udi_ubit8_t	tx_cons, tx_given, tx_prod, tx_sync, tx_seen, stalled;
	udi_boolean_t	tx_busy, tx_again, tx_bell;
	udi_boolean_t	reclaim_busy, reclaim_again;

	/* receive */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	udi_ubit8_t	rx_next;		/* descriptor to look at */
	udi_ubit8_t	rx_back, rx_n_back;	/* handed back, not synced */
	udi_ubit8_t	rx_seen;		/* in this pass */
	udi_ubit16_t	rx_len;
	udi_boolean_t	rx_busy, rx_again, rx_bell;
	udi_boolean_t	rx_split;		/* inside a frame that is dropped */

	udi_ubit32_t	tx_packets, rx_packets, tx_errors, rx_errors;
	udi_ubit32_t	tx_discards, resets, n_intr;
} rdata_t;

/* What udi_mem_alloc and a region may always have. */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];

static void ctrl_next(rdata_t *rd);
static void ctrl_step(rdata_t *rd, udi_status_t st);
static void tx_start(rdata_t *rd);
static void rx_start(rdata_t *rd);
static void rx_scan(udi_cb_t *gcb);
static void reclaim(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);
static void bind_intr(rdata_t *rd);
static void leave_bus(rdata_t *rd);

/* ---- descriptors --------------------------------------------------------------------- */

static udi_ubit16_t
get16(rdata_t *rd, const void *p)
{
	udi_ubit16_t v = *(const volatile udi_ubit16_t *)p;

	return (udi_ubit16_t)(rd->swap ? UDI_ENDIAN_SWAP_16(v) : v);
}

static void
put16(rdata_t *rd, void *p, udi_ubit16_t v)
{
	*(volatile udi_ubit16_t *)p =
		(udi_ubit16_t)(rd->swap ? UDI_ENDIAN_SWAP_16(v) : v);
}

static udi_ubit32_t
get32(rdata_t *rd, const void *p)
{
	udi_ubit32_t v = *(const volatile udi_ubit32_t *)p;

	return rd->swap ? UDI_ENDIAN_SWAP_32(v) : v;
}

static void
put32(rdata_t *rd, void *p, udi_ubit32_t v)
{
	*(volatile udi_ubit32_t *)p = rd->swap ? UDI_ENDIAN_SWAP_32(v) : v;
}

#define BD_LEN(rd)	((rd)->variant & V_BIG ? 2 : 0)
#define BD_FLAGS(rd)	((rd)->variant & V_BIG ? 0 : 2)

static udi_ubit32_t
bd_size(rdata_t *rd)
{
	return rd->variant & V_ENET ? BD_SIZE_ENET : BD_SIZE;
}

static udi_ubit8_t *
tx_bd(rdata_t *rd, unsigned int i)
{
	return rd->page[0].va + i * bd_size(rd);
}

static udi_ubit8_t *
rx_bd(rdata_t *rd, unsigned int i)
{
	return rd->page[0].va + RX_RING_OFF + i * bd_size(rd);
}

/* slots 0 to N_RX - 1 receive, the others send */
#define SLOT_PAGE(rd, s)	(&(rd)->page[1 + (s) / 2])
#define SLOT_OFF(s)		((udi_ubit32_t)((s) % 2) * SLOT)
#define TX_SLOT(i)		(N_RX + (i))

static udi_ubit8_t *
slot_va(rdata_t *rd, unsigned int s)
{
	return SLOT_PAGE(rd, s)->va + SLOT_OFF(s);
}

static udi_ubit32_t
slot_bus(rdata_t *rd, unsigned int s)
{
	return SLOT_PAGE(rd, s)->bus + SLOT_OFF(s);
}

/* Give receive descriptor i to the controller. It adds its flags to those
 * that are there, so all are written. */
static void
rx_give(rdata_t *rd, unsigned int i)
{
	udi_ubit8_t *d = rx_bd(rd, i);

	put16(rd, d + BD_LEN(rd), 0);
	if (rd->variant & V_ENET)
		put32(rd, d + BD_ESC, BD_ESC_RX_INT);
	udi_dma_mem_barrier(rd->page[0].dmah);
	put16(rd, d + BD_FLAGS(rd), (udi_ubit16_t)
	      (BD_OWN | (i == N_RX - 1 ? BD_WRAP : 0)));
}

/* Both rings as they are after a start. */
static void
rings_init(rdata_t *rd)
{
	unsigned int i;

	udi_memset(rd->page[0].va, 0, PAGE);
	for (i = 0; i < N_TX; i++)
		put32(rd, tx_bd(rd, i) + BD_ADDR, slot_bus(rd, TX_SLOT(i)));
	for (i = 0; i < N_RX; i++) {
		put32(rd, rx_bd(rd, i) + BD_ADDR, slot_bus(rd, i));
		rx_give(rd, i);
	}
	put16(rd, tx_bd(rd, N_TX - 1) + BD_FLAGS(rd), BD_WRAP);
	rd->tx_cons = rd->tx_given = rd->tx_prod = rd->tx_seen = 0;
	rd->tx_bell = FALSE;
	rd->stalled = 0;
	rd->rx_next = rd->rx_back = rd->rx_n_back = 0;
	rd->rx_split = rd->rx_bell = FALSE;
}

/*
 * Sync n descriptors from the i-th on, where the ring may wrap around: first
 * the part up to its end, and the caller calls again for *n that are left.
 */
static void
ring_sync(rdata_t *rd, udi_dma_sync_call_t *next, udi_cb_t *gcb,
	  udi_ubit32_t ring_off, udi_ubit8_t *i, udi_ubit8_t *n,
	  udi_ubit8_t size, udi_ubit8_t direction)
{
	udi_ubit8_t k = (udi_ubit8_t)(size - *i);
	udi_ubit32_t from = ring_off + *i * bd_size(rd);

	if (k > *n)
		k = *n;
	*i = (udi_ubit8_t)((*i + k) % size);
	*n = (udi_ubit8_t)(*n - k);
	udi_dma_sync(next, gcb, rd->page[0].dmah, from, k * bd_size(rd),
		     direction);
}

/* ---- CTRL: lists of register operations -------------------------------------------- */

static udi_ubit16_t
op_add(rdata_t *rd, udi_ubit32_t op, udi_ubit32_t reg, udi_ubit32_t a,
       udi_ubit32_t b)
{
	struct entry *e;

	udi_assert(rd->n < MAX_ENTRIES);
	e = &rd->vm[1 + rd->n];
	e->op = op;
	e->reg = reg;
	e->a = a;
	e->b = b;
	return rd->n++;
}

#define op_begin(rd)		((void)((rd)->n = 0))
#define op_write(rd, reg, v)	((void)op_add(rd, OP_WRITE, reg, v, 0))
#define op_read(rd, reg)	op_add(rd, OP_READ, reg, 0, 0)
#define op_poll(rd, reg, m, v)	((void)op_add(rd, OP_POLL, reg, m, v))
#define op_wait(rd, ms)		((void)op_add(rd, OP_WAIT, 0, ms, 0))

/* what the i-th entry in got[] has read */
static udi_ubit32_t
value(rdata_t *rd, int i)
{
	return rd->vm[1 + rd->got[i]].a;
}

static void vm_ended(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		     udi_ubit16_t result);

static void
vm_continue(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	udi_pio_trans(vm_ended, gcb, rd->regs, 0, NULL, rd->vm);
}

static void
vm_sleep(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	udi_timer_start(vm_continue, rd->ctrl_gcb, t);
}

static void
vm_ended(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	struct entry *head = rd->vm;

	(void)buf;
	if (st == UDI_OK && result == VM_WAIT) {
		vm_sleep(rd, rd->vm[head->op / sizeof (struct entry) - 1].a);
		return;
	}
	if (st == UDI_OK && result == VM_POLL) {
		if (rd->polls > 0) {
			rd->polls--;
			head->op -= sizeof (struct entry);	/* once more */
			vm_sleep(rd, 1);
			return;
		}
		st = UDI_STAT_TIMEOUT;
	}
	ctrl_step(rd, st);
}

/* Carry out the list. ctrl_step() continues, with an error if a poll did
 * not come true in time. */
static void
op_run(rdata_t *rd)
{
	op_add(rd, OP_END, 0, 0, 0);
	rd->vm[0].op = sizeof (struct entry);	/* position */
	rd->vm[0].reg = POLL_READS;
	rd->polls = 20;
	vm_continue(rd->ctrl_gcb);
}

/* A management frame takes 26 us at 2.5 MHz. The event tells its end. */
static void
op_mdio(rdata_t *rd, udi_ubit32_t frame)
{
	op_write(rd, R_EIR, EV_MII);
	op_write(rd, R_MMFR, frame);
	op_poll(rd, R_EIR, EV_MII, EV_MII);
}

static void
op_phy_write(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	op_mdio(rd, MMFR_WRITE | MMFR_PHY(rd->phy) | MMFR_REG(reg) | v);
}

static udi_ubit16_t
op_phy_read(rdata_t *rd, udi_ubit8_t phy, udi_ubit32_t reg)
{
	op_mdio(rd, MMFR_READ | MMFR_PHY(phy) | MMFR_REG(reg));
	return op_read(rd, R_MMFR);
}

/* Off: no interrupt, no DMA, no event left. A frame being sent may end
 * first: at 10 Mbit/s that takes 1.3 ms. */
static void
op_quiet(rdata_t *rd)
{
	op_write(rd, R_EIMR, 0);
	if (rd->running) {
		op_write(rd, R_TCR, (rd->full ? TCR_FDEN : 0) | TCR_GTS);
		op_wait(rd, 2);
	}
	if (rd->variant & V_NO_RESET) {
		op_write(rd, R_ECR, 0);
		op_poll(rd, R_ECR, ECR_ETHEREN, 0);
	} else {
		op_write(rd, R_ECR, ECR_RESET);
		op_wait(rd, 1);
		op_poll(rd, R_ECR, ECR_RESET, 0);
	}
	op_write(rd, R_EIR, 0xffffffffUL);
}

/* The management clock, at most 2.5 MHz: clock / (2 * speed) on the FEC and
 * clock / (2 * (speed + 1)) on ENET, whose data hold time of 10 ns counts
 * clocks as well. An unknown clock gets the largest divisor. */
static udi_ubit32_t
mscr(rdata_t *rd)
{
	udi_ubit32_t speed = 63, hold = 0;

	if (rd->clock_hz != 0) {
		speed = (rd->clock_hz + 4999999UL) / 5000000UL;
		hold = (rd->clock_hz + 99999999UL) / 100000000UL - 1;
	}
	if (speed > 63)
		speed = 63;
	if (!(rd->variant & V_ENET))
		return speed << 1;
	if (rd->clock_hz != 0)
		speed--;
	if (speed == 0)
		speed = 1;		/* 0 stops the clock */
	if (hold > 7)
		hold = 7;
	return speed << 1 | hold << 8;
}

static udi_ubit32_t
rcr(rdata_t *rd)
{
	udi_ubit32_t v = RCR_MAX_FL(MAX_RX) | RCR_MII;

	if (!rd->full)
		v |= RCR_DRT;
	if (rd->promisc)
		v |= RCR_PROM;
	if (rd->variant & V_ENET) {
		v |= rd->mode & (RCR_RMII | RCR_RGMII);
		if (rd->mbps == 10)
			v |= RCR_10T;
	}
	return v;
}

static void
op_filter(rdata_t *rd)
{
	op_write(rd, R_GAUR, rd->allmulti ? 0xffffffffUL : rd->hash[1]);
	op_write(rd, R_GALR, rd->allmulti ? 0xffffffffUL : rd->hash[0]);
	op_write(rd, R_RCR, rcr(rd));
}

/* What firmware may have set for the board, and a reset undoes: the station
 * address and, on the i.MX25, the kind of interface. */
static void
op_board(rdata_t *rd)
{
	const udi_ubit8_t *m = rd->mac;

	op_write(rd, R_PALR, (udi_ubit32_t)m[0] << 24 | (udi_ubit32_t)m[1] << 16 |
		 (udi_ubit32_t)m[2] << 8 | m[3]);
	op_write(rd, R_PAUR, (udi_ubit32_t)m[4] << 24 | (udi_ubit32_t)m[5] << 16 |
		 0x8808);
	if (rd->variant & V_GASKET) {
		op_write(rd, R_MIIGSK_ENR, 0);
		op_poll(rd, R_MIIGSK_ENR, GSK_READY, 0);
		op_write(rd, R_MIIGSK_CFGR, (rd->mode & RCR_RMII ? GSK_RMII : 0) |
			 (rd->mbps == 10 ? GSK_10T : 0));
		op_write(rd, R_MIIGSK_ENR, GSK_EN);
		op_poll(rd, R_MIIGSK_ENR, GSK_READY, GSK_READY);
	}
}

static void
op_start(rdata_t *rd)
{
	op_write(rd, R_MSCR, mscr(rd));
	op_wait(rd, 1);		/* this can repeat the last management frame */
	op_board(rd);
	op_write(rd, R_IAUR, 0);
	op_write(rd, R_IALR, 0);
	op_write(rd, R_RDSR, rd->page[0].bus + RX_RING_OFF);
	op_write(rd, R_TDSR, rd->page[0].bus);
	op_write(rd, R_MRBR, RX_BUF);
	if (rd->variant & V_ENET) {
		op_write(rd, R_TFWR, TFWR_STRFWD);
		op_write(rd, R_FTRL, MAX_RX);
		/* The i.MX7 is not reset. An earlier user may have left the
		 * shift of received frames by two bytes switched on. */
		op_write(rd, R_TACC, 0);
		op_write(rd, R_RACC, 0);
	}
	op_filter(rd);
	op_write(rd, R_TCR, rd->full ? TCR_FDEN : 0);
	op_write(rd, R_ECR, ECR_ETHEREN |
		 (rd->variant & V_ENET ? ECR_EN1588 | ECR_DBSWP : 0));
	op_write(rd, R_RDAR, 0x01000000UL);
	op_write(rd, R_EIMR, EV_USED);
}

/* Offer 10 and 100 Mbit/s. The PHY is not reset: that would undo what
 * firmware set for the board, such as the delays of an RGMII. */
static void
op_phy_setup(rdata_t *rd)
{
	op_phy_write(rd, MII_ANAR, AN_802_3 | AN_10 | AN_10_FULL | AN_100 |
		     AN_100_FULL);
	if (rd->phy_1000)
		op_phy_write(rd, MII_CTRL1000, 0);
	op_phy_write(rd, MII_BMCR, BMCR_ANEN | BMCR_ANRESTART);
}

static void
op_phy_status(rdata_t *rd)
{
	(void)op_phy_read(rd, rd->phy, MII_BMSR);
	rd->got[0] = op_phy_read(rd, rd->phy, MII_BMSR);
	rd->got[1] = op_phy_read(rd, rd->phy, MII_BMCR);
	rd->got[2] = op_phy_read(rd, rd->phy, MII_ANAR);
	rd->got[3] = op_phy_read(rd, rd->phy, MII_ANLPAR);
}

/* ---- the link --------------------------------------------------------------------------- */

static void
got_status_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *s = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->telling = FALSE;
	if (!rd->enabled || rd->link == rd->link_told) {
		udi_cb_free(new_cb);
		ctrl_next(rd);
		return;
	}
	rd->link_told = rd->link;
	s->event = rd->link ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(s);
	ctrl_next(rd);
}

static void
link_tell(rdata_t *rd)
{
	if (!rd->enabled || rd->telling || rd->link == rd->link_told)
		return;
	rd->telling = TRUE;
	udi_cb_alloc(got_status_cb, rd->status_gcb, CB_NIC_STATUS,
		     rd->ctrl_channel);
}

/*
 * What op_phy_status() has read: the best that both ends offer, or what
 * is set if there is no negotiation. TRUE if the MAC has to change, which it
 * can do only while it is off.
 */
static udi_boolean_t
link_eval(rdata_t *rd)
{
	udi_ubit32_t bmsr, bmcr, both;
	udi_ubit32_t mbps = 10;
	udi_boolean_t up, full, changed;

	if (rd->fixed_mbps != 0) {
		rd->link = TRUE;
		return FALSE;
	}
	bmsr = value(rd, 0) & 0xffff;
	bmcr = value(rd, 1) & 0xffff;
	both = value(rd, 2) & value(rd, 3);
	up = bmsr != 0xffff && (bmsr & BMSR_LINK) != 0;
	if (bmcr & BMCR_ANEN) {
		full = FALSE;
		if (both & AN_100_FULL) {
			mbps = 100;
			full = TRUE;
		} else if (both & AN_100)
			mbps = 100;
		else if (both & AN_10_FULL)
			full = TRUE;
		else if (!(both & AN_10))
			up = FALSE;
		if (!(bmsr & BMSR_ACOMP))
			up = FALSE;
	} else {
		mbps = bmcr & BMCR_100 ? 100 : 10;
		full = (bmcr & BMCR_FULL) != 0;
	}
	if (up != rd->link)
		udi_debug_printf("udi_fec: link %s\n", !up ? "down" :
				 mbps == 100 ? full ? "100 Mbit/s full duplex" :
				 "100 Mbit/s half duplex" : full ?
				 "10 Mbit/s full duplex" : "10 Mbit/s half duplex");
	rd->link = up;
	if (!up)
		return FALSE;
	changed = mbps != rd->mbps || full != rd->full;
	rd->mbps = mbps;
	rd->full = full;
	return changed;
}

/* ---- CTRL: probe -------------------------------------------------------------------------- */

static void
phy_try(rdata_t *rd)
{
	op_begin(rd);
	rd->got[0] = op_phy_read(rd, rd->phy, MII_PHYID1);
	rd->got[1] = op_phy_read(rd, rd->phy, MII_BMSR);
	op_run(rd);
}

static void
probe_step(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t lo, hi, id;
	udi_ubit8_t *m = rd->mac;

	if (rd->cstep == 0) {
		rd->cstep = 1;
		op_begin(rd);
		rd->got[0] = op_read(rd, R_PALR);
		rd->got[1] = op_read(rd, R_PAUR);
		rd->got[2] = op_read(rd, rd->variant & V_GASKET ?
				     R_MIIGSK_CFGR : R_RCR);
		op_quiet(rd);
		/* a new speed can end the frame of an earlier user */
		op_write(rd, R_MSCR, mscr(rd));
		op_wait(rd, 1);
		op_run(rd);
		return;
	}
	if (rd->cstep == 1) {
		if (st != UDI_OK) {
			rd->cop = C_IDLE;
			bind_fail(rd, "no answer to a reset", st);
			return;
		}
		rd->cstep = 2;
		rd->probed = TRUE;
		lo = value(rd, 0);
		hi = value(rd, 1);
		m[0] = (udi_ubit8_t)(lo >> 24);
		m[1] = (udi_ubit8_t)(lo >> 16);
		m[2] = (udi_ubit8_t)(lo >> 8);
		m[3] = (udi_ubit8_t)lo;
		m[4] = (udi_ubit8_t)(hi >> 24);
		m[5] = (udi_ubit8_t)(hi >> 16);
		if ((m[0] & 1) || (lo == 0 && hi >> 16 == 0)) {
			/* locally administered, and different for each
			 * controller of a chip */
			m[0] = 0x02;
			m[1] = 0x46;
			m[2] = (udi_ubit8_t)(rd->base >> 24);
			m[3] = (udi_ubit8_t)(rd->base >> 16);
			m[4] = (udi_ubit8_t)(rd->base >> 8);
			m[5] = 0x01;
			udi_debug_printf("udi_fec: firmware set no address\n");
		}
		if (!rd->mode_known) {
			rd->mode = value(rd, 2) & (RCR_RMII | RCR_RGMII);
			if (rd->variant & V_GASKET)
				rd->mode = value(rd, 2) & GSK_RMII ? RCR_RMII : 0;
		}
		udi_debug_printf("udi_fec: %s, %02x:%02x:%02x:%02x:%02x:%02x\n",
				 rd->variant & V_ENET ? "ENET" : "FEC", m[0],
				 m[1], m[2], m[3], m[4], m[5]);
		if (rd->fixed_mbps == 0) {
			phy_try(rd);
			return;
		}
	} else if (rd->cstep == 2) {
		id = value(rd, 0) & 0xffff;
		if (st == UDI_OK && id != 0 && id != 0xffff) {
			rd->phy_1000 = (value(rd, 1) & BMSR_ESTATEN) != 0;
			udi_debug_printf("udi_fec: PHY %d\n", (int)rd->phy);
		} else if (rd->phy < rd->phy_last) {
			rd->phy++;
			phy_try(rd);
			return;
		} else {
			rd->phy = NO_PHY;
			udi_debug_printf("udi_fec: no PHY, so the link stays "
					 "down\n");
		}
	}
	rd->cop = C_IDLE;
	bind_intr(rd);
}

/* ---- CTRL: start and stop ------------------------------------------------------------------- */

/* Give back what is on the ring, and with all set what waits for it. */
static void
tx_flush(rdata_t *rd, udi_boolean_t all)
{
	udi_nic_tx_cb_t *cb, *head = NULL, **end = &head;

	while (rd->tx_cons != rd->tx_prod) {
		cb = rd->tx_cb[rd->tx_cons];
		rd->tx_cb[rd->tx_cons] = NULL;
		rd->tx_cons = (udi_ubit8_t)((rd->tx_cons + 1) % N_TX);
		*end = cb;
		end = &cb->chain;
		rd->tx_discards++;
	}
	while (all && (cb = rd->tx_head) != NULL) {
		rd->tx_head = cb->chain;
		*end = cb;
		end = &cb->chain;
		rd->tx_discards++;
	}
	if (rd->tx_head == NULL)
		rd->tx_tail = NULL;
	*end = NULL;
	if (head == NULL)
		return;
	if (rd->enabled) {
		udi_nsr_tx_rdy(head);
	} else {
		*end = rd->tx_free;
		rd->tx_free = head;
	}
}

static void
rings_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	op_begin(rd);
	op_start(rd);
	if (rd->phy != NO_PHY) {
		if (!rd->phy_set_up)
			op_phy_setup(rd);
		op_phy_status(rd);
	}
	rd->running = TRUE;
	op_run(rd);
}

/* Also the way out of an error and to another speed. */
static void
start_step(rdata_t *rd, udi_status_t st)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *t;

	if (rd->cstep++ == 0) {
		op_begin(rd);
		op_quiet(rd);
		op_run(rd);
		return;
	}
	if (rd->cstep == 2 && st == UDI_OK) {
		if (rd->enabled)
			rd->resets++;
		rd->running = FALSE;
		tx_flush(rd, FALSE);
		rings_init(rd);
		udi_dma_sync(rings_synced, rd->ctrl_gcb, rd->page[0].dmah, 0,
			     PAGE, UDI_DMA_OUT);
		return;
	}
	rd->cop = C_IDLE;
	if (st != UDI_OK) {
		if (!rd->failed)
			udi_debug_printf("udi_fec: start failed\n");
		rd->want_stop = TRUE;	/* tick() tries again */
	} else {
		rd->phy_set_up = TRUE;
		if (rd->phy == NO_PHY && rd->fixed_mbps == 0)
			rd->link = FALSE;
		else if (link_eval(rd))
			rd->req |= REQ_RESET;
	}
	rd->failed = st != UDI_OK;
	rd->enable_cb = NULL;
	if (cb != NULL && st == UDI_OK && !rd->want_stop) {
		rd->enabled = TRUE;
		udi_nsr_enable_ack(cb, UDI_OK);
		if ((t = rd->tx_free) != NULL) {
			rd->tx_free = NULL;
			udi_nsr_tx_rdy(t);
		}
	} else if (cb != NULL) {
		/* failed, or a disable that came meanwhile wins */
		udi_nsr_enable_ack(cb, st);
	}
	if (rd->enabled && !rd->want_stop && !(rd->req & REQ_RESET)) {
		rd->up = TRUE;
		link_tell(rd);
		rx_start(rd);
		tx_start(rd);
	}
	ctrl_next(rd);
}

static void
stop_step(rdata_t *rd, udi_status_t st)
{
	if (rd->cstep++ == 0) {
		op_begin(rd);
		op_quiet(rd);
		if (rd->cop == C_QUIT) {	/* for the next bind */
			op_board(rd);
			op_write(rd, R_RCR, rcr(rd));
		}
		op_run(rd);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("udi_fec: no answer to the stop\n");
	rd->running = FALSE;
	rd->link = FALSE;
	tx_flush(rd, TRUE);
	link_tell(rd);
	if (rd->cop == C_QUIT) {
		rd->cop = C_IDLE;
		leave_bus(rd);
		return;
	}
	rd->cop = C_IDLE;
	ctrl_next(rd);
}

/* ---- CTRL: the rest ---------------------------------------------------------------------------- */

static void
link_step(rdata_t *rd, udi_status_t st)
{
	if (rd->cstep++ == 0) {
		op_begin(rd);
		op_phy_status(rd);
		op_run(rd);
		return;
	}
	rd->cop = C_IDLE;
	if (st == UDI_OK && rd->up) {
		if (link_eval(rd)) {
			rd->up = FALSE;
			rd->req |= REQ_RESET;
		} else {
			link_tell(rd);
			tx_start(rd);
		}
	}
	ctrl_next(rd);
}

static void
filter_step(rdata_t *rd)
{
	if (rd->cstep++ == 0) {
		op_begin(rd);
		op_filter(rd);
		op_run(rd);
		return;
	}
	rd->cop = C_IDLE;
	ctrl_next(rd);
}

static void
ctrl_step(rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_PROBE:	probe_step(rd, st); break;
	case C_START:	start_step(rd, st); break;
	case C_LINK:	link_step(rd, st); break;
	case C_FILTER:	filter_step(rd); break;
	default:	stop_step(rd, st); break;	/* C_STOP, C_QUIT */
	}
}

static void
ctrl_start(rdata_t *rd, udi_ubit8_t op)
{
	rd->cop = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

static udi_boolean_t
flows_idle(rdata_t *rd)
{
	return !rd->tx_busy && !rd->rx_busy && !rd->reclaim_busy;
}

/* The network interface is leaving and all is quiet: free what is ours. */
static void
nic_unbound(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->unbind_cb;
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;

	tx_flush(rd, TRUE);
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
	rd->unbind_cb = NULL;
	rd->bound = FALSE;
	/* only bind channels close by themselves */
	udi_channel_close(rd->tx_channel);
	udi_channel_close(rd->rx_channel);
	udi_nsr_unbind_ack(cb, UDI_OK);
}

/* Start what is due, if nothing runs. Called whenever something ended or a
 * request came. */
static void
ctrl_next(rdata_t *rd)
{
	if (rd->cop != C_IDLE)
		return;
	if (rd->unbind_cb != NULL || rd->unbind_mgmt != NULL)
		rd->want_stop = TRUE;
	if (rd->want_stop || (rd->req & REQ_RESET)) {
		rd->up = FALSE;
		if (!flows_idle(rd))
			return;
	}
	if (rd->want_stop) {
		if (rd->running) {
			ctrl_start(rd, C_STOP);
			return;
		}
		rd->want_stop = FALSE;
		rd->req = 0;
		if (rd->telling)
			return;
		if (rd->unbind_cb != NULL)
			nic_unbound(rd);
		if (rd->unbind_mgmt != NULL) {
			if (rd->probed)
				ctrl_start(rd, C_QUIT);
			else
				leave_bus(rd);
			return;
		}
	}
	if (rd->enable_cb != NULL) {
		rd->req = 0;
		ctrl_start(rd, C_START);
	} else if (!rd->enabled) {
		rd->req = 0;
	} else if (rd->req & REQ_RESET) {
		rd->req = 0;
		ctrl_start(rd, C_START);
	} else if (rd->req & REQ_FILTER) {
		rd->req &= ~REQ_FILTER;
		ctrl_start(rd, C_FILTER);
	} else if (rd->req & REQ_LINK) {
		rd->req &= ~REQ_LINK;
		if (rd->up && rd->phy != NO_PHY)
			ctrl_start(rd, C_LINK);
	}
}

static void
request(rdata_t *rd, udi_ubit8_t what)
{
	rd->req |= what;
	ctrl_next(rd);
}

/* ---- transmit ------------------------------------------------------------------------------------ */

/* Copy a frame to the next slot. FALSE if there is none. */
static udi_boolean_t
tx_put(rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	udi_size_t len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
	udi_ubit8_t i = rd->tx_prod, *d = tx_bd(rd, i), *p;

	if ((i + 1) % N_TX == rd->tx_cons)
		return FALSE;
	if (len < MIN_FRAME || len > MAX_FRAME) {
		rd->tx_discards++;
		udi_nsr_tx_rdy(cb);
		return TRUE;
	}
	p = slot_va(rd, TX_SLOT(i));
	udi_buf_read(cb->tx_buf, 0, len, p);
	if (len < PAD_FRAME) {		/* hardware pads as well, QEMU does not */
		udi_memset(p + len, 0, PAD_FRAME - len);
		len = PAD_FRAME;
	}
	put16(rd, d + BD_LEN(rd), (udi_ubit16_t)len);
	if (rd->variant & V_ENET)
		put32(rd, d + BD_ESC, BD_ESC_TX_INT);
	rd->tx_cb[i] = cb;
	rd->tx_prod = (udi_ubit8_t)((i + 1) % N_TX);
	return TRUE;
}

static void
tx_rung(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)st;
	(void)result;
	rd->tx_busy = FALSE;
	if (rd->reclaim_again)
		reclaim(rd);
	if (rd->tx_again)
		tx_start(rd);
	ctrl_next(rd);
}

static void
tx_ring_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t n = (udi_ubit8_t)((rd->tx_given + N_TX - rd->tx_sync) % N_TX);

	if (n != 0) {
		ring_sync(rd, tx_ring_synced, gcb, 0, &rd->tx_sync, &n, N_TX,
			  UDI_DMA_OUT);
		return;
	}
	udi_pio_trans(tx_rung, gcb, rd->bells, L_TDAR, NULL, NULL);
}

static void
tx_slots_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t s, i;

	if (rd->tx_sync != rd->tx_prod) {
		s = (udi_ubit8_t)TX_SLOT(rd->tx_sync);
		rd->tx_sync = (udi_ubit8_t)((rd->tx_sync + 1) % N_TX);
		udi_dma_sync(tx_slots_synced, gcb, SLOT_PAGE(rd, s)->dmah,
			     SLOT_OFF(s), SLOT, UDI_DMA_OUT);
		return;
	}
	udi_dma_mem_barrier(rd->page[0].dmah);
	rd->tx_sync = rd->tx_given;
	for (i = rd->tx_given; i != rd->tx_prod; i = (udi_ubit8_t)((i + 1) % N_TX))
		put16(rd, tx_bd(rd, i) + BD_FLAGS(rd), (udi_ubit16_t)
		      (BD_OWN | BD_LAST | BD_TX_TC |
		       (i == N_TX - 1 ? BD_WRAP : 0)));
	rd->tx_given = rd->tx_prod;
	tx_ring_synced(gcb);
}

/* Send what waits, or ring the bell again if tx_bell says so. The ring and
 * tx_prod do not change while the flow runs. It takes turns with RECLAIM, whose
 * sync could undo what is written here and not synced yet. */
static void
tx_start(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb;

	if (rd->tx_busy || rd->reclaim_busy) {
		rd->tx_again = TRUE;
		return;
	}
	rd->tx_again = FALSE;
	if (!rd->up || !rd->link)
		return;
	while ((cb = rd->tx_head) != NULL) {
		udi_nic_tx_cb_t *next = cb->chain;

		cb->chain = NULL;
		if (!tx_put(rd, cb)) {
			cb->chain = next;
			break;
		}
		rd->tx_head = next;
		if (next == NULL)
			rd->tx_tail = NULL;
	}
	if (rd->tx_given == rd->tx_prod && !rd->tx_bell)
		return;
	rd->tx_bell = FALSE;
	rd->tx_busy = TRUE;
	rd->tx_sync = rd->tx_given;
	tx_slots_synced(rd->tx_gcb);
}

static void
reclaim_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *cb, *head = NULL, **end = &head;
	udi_ubit8_t *d;

	while (rd->up && rd->tx_cons != rd->tx_given) {
		d = tx_bd(rd, rd->tx_cons);
		if (get16(rd, d + BD_FLAGS(rd)) & BD_OWN)
			break;
		if ((rd->variant & V_ENET) &&
		    (get32(rd, d + BD_ESC) & BD_ESC_TX_ERROR))
			rd->tx_errors++;
		cb = rd->tx_cb[rd->tx_cons];
		rd->tx_cb[rd->tx_cons] = NULL;
		rd->tx_cons = (udi_ubit8_t)((rd->tx_cons + 1) % N_TX);
		*end = cb;
		end = &cb->chain;
		*end = NULL;
		rd->tx_packets++;
	}
	rd->reclaim_busy = FALSE;
	/* The controller should be at work on these. If it missed a doorbell,
	 * another one starts it. */
	if (rd->tx_cons != rd->tx_given)
		rd->tx_bell = TRUE;
	if (head != NULL)
		udi_nsr_tx_rdy(head);		/* up implies enabled */
	tx_start(rd);
	if (rd->reclaim_again)
		reclaim(rd);
	ctrl_next(rd);
}

static void
reclaim(rdata_t *rd)
{
	if (rd->reclaim_busy || rd->tx_busy) {
		rd->reclaim_again = TRUE;
		return;
	}
	rd->reclaim_again = FALSE;
	if (!rd->up || rd->tx_cons == rd->tx_given)
		return;
	rd->reclaim_busy = TRUE;
	udi_dma_sync(reclaim_synced, rd->reclaim_gcb, rd->page[0].dmah, 0,
		     N_TX * bd_size(rd), UDI_DMA_IN);
}

static void
nd_tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *last = cb;

	while (last->chain != NULL)
		last = last->chain;
	if (!rd->enabled) {		/* late: keep them for the next enable */
		last->chain = rd->tx_free;
		rd->tx_free = cb;
		return;
	}
	if (rd->tx_tail != NULL)
		rd->tx_tail->chain = cb;
	else
		rd->tx_head = cb;
	rd->tx_tail = last;
	tx_start(rd);
}

/* ---- receive ---------------------------------------------------------------------------------------- */

static void
rx_ended(rdata_t *rd)
{
	rd->rx_busy = FALSE;
	if (rd->rx_again)
		rx_start(rd);
	ctrl_next(rd);
}

static void
rx_rung(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	rx_ended(gcb->context);
}

/* The end of a pass: the descriptors go back to the controller. */
static void
rx_hand_back(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	if (rd->rx_n_back != 0) {
		rd->rx_bell = TRUE;
		ring_sync(rd, rx_hand_back, gcb, RX_RING_OFF, &rd->rx_back,
			  &rd->rx_n_back, N_RX, UDI_DMA_OUT);
		return;
	}
	if (rd->rx_bell && rd->up) {
		rd->rx_bell = FALSE;
		udi_pio_trans(rx_rung, gcb, rd->bells, L_RDAR, NULL, NULL);
		return;
	}
	rx_ended(rd);
}

static void
rx_next(rdata_t *rd)
{
	rx_give(rd, rd->rx_next);
	rd->rx_next = (udi_ubit8_t)((rd->rx_next + 1) % N_RX);
	rd->rx_n_back++;
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	const udi_ubit8_t *p = slot_va(rd, rd->rx_next);

	cb->rx_buf = buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = !(p[0] & 1) ? UDI_NIC_RX_EXACT :
		(p[0] & p[1] & p[2] & p[3] & p[4] & p[5]) == 0xff ?
		UDI_NIC_RX_BROADCAST : UDI_NIC_RX_HASH;
	rx_next(rd);
	if (rd->unbind_cb != NULL) {
		udi_buf_free(buf);
		udi_cb_free(gcb);
	} else {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	}
	rx_scan(rd->rx_gcb);
}

static void
rx_slot_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = rd->rx_head;

	rd->rx_head = cb->chain;
	if (rd->rx_head == NULL)
		rd->rx_tail = NULL;
	cb->chain = NULL;
	udi_buf_write(rx_copied, UDI_GCB(cb), slot_va(rd, rd->rx_next),
		      rd->rx_len, cb->rx_buf, 0,
		      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0, rd->path);
}

/* Look at the descriptors from rx_next on, one full ring at most. The ring
 * is synced once for a pass: a sync after rx_give() could undo it. */
static void
rx_scan(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_ubit16_t flags, len;
	udi_ubit8_t *d;

	for (; rd->up; rd->rx_seen++) {
		if (rd->rx_seen == N_RX) {
			rd->rx_again = TRUE;
			break;
		}
		d = rx_bd(rd, rd->rx_next);
		flags = get16(rd, d + BD_FLAGS(rd));
		if (flags & BD_OWN)
			break;
		udi_dma_mem_barrier(rd->page[0].dmah);
		len = get16(rd, d + BD_LEN(rd));
		/*
		 * A slot takes any legal frame. A longer one fills several,
		 * and its last descriptor has the total length and the error.
		 */
		if (rd->rx_split || !(flags & BD_LAST) ||
		    (flags & BD_RX_ERRORS) || len < MIN_FRAME + FCS ||
		    len > MAX_RX) {
			rd->rx_split = !(flags & BD_LAST);
			if (!rd->rx_split)
				rd->rx_errors++;
			rx_next(rd);
			continue;
		}
		if (rd->rx_head == NULL)
			break;			/* nd_rx_rdy() goes on */
		rd->rx_len = (udi_ubit16_t)(len - FCS);
		rd->rx_seen++;
		udi_dma_sync(rx_slot_synced, gcb,
			     SLOT_PAGE(rd, rd->rx_next)->dmah,
			     SLOT_OFF(rd->rx_next), SLOT, UDI_DMA_IN);
		return;
	}
	rx_hand_back(gcb);
}

static void
rx_start(rdata_t *rd)
{
	if (rd->rx_busy) {
		rd->rx_again = TRUE;
		return;
	}
	rd->rx_again = FALSE;
	if (!rd->up)
		return;
	rd->rx_busy = TRUE;
	rd->rx_seen = 0;
	rd->rx_back = rd->rx_next;
	udi_dma_sync(rx_scan, rd->rx_gcb, rd->page[0].dmah, RX_RING_OFF,
		     N_RX * bd_size(rd), UDI_DMA_IN);
}

static void
nd_rx_rdy(udi_nic_rx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_rx_cb_t *last = cb;

	while (last->chain != NULL)
		last = last->chain;
	if (rd->rx_tail != NULL)
		rd->rx_tail->chain = cb;
	else
		rd->rx_head = cb;
	rd->rx_tail = last;
	rx_start(rd);
}

/* ---- interrupts and the tick ------------------------------------------------------------------------- */

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t events = cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (rd->variant & V_ENET)
		events &= (udi_ubit16_t)~IR_TX_ERRORS;	/* see reclaim_synced() */
	if (events & IR_TX_ERRORS)
		rd->tx_errors++;
	if (!rd->up)
		return;
	/* The errata of the MCF5208 ask for a reset after these. */
	if (events & IR_TX_ERRORS && rd->variant & V_BIG) {
		udi_debug_printf("udi_fec: error while sending, starting again\n");
		request(rd, REQ_RESET);
		return;
	}
	if (events & IR_EBERR) {
		udi_debug_printf("udi_fec: bus error, starting again\n");
		request(rd, REQ_RESET);
		return;
	}
	if (events & IR_RXF)
		rx_start(rd);
	if (events & IR_TXF)
		reclaim(rd);
}

static void
tick(void *context, udi_ubit32_t missed)
{
	rdata_t *rd = context;

	(void)missed;
	if (!rd->up) {
		if (rd->failed && rd->enabled)
			request(rd, REQ_RESET);
		return;
	}
	if (rd->tx_cons == rd->tx_given || rd->tx_cons != rd->tx_seen || !rd->link)
		rd->stalled = 0;
	else if (++rd->stalled >= STALLED) {
		udi_debug_printf("udi_fec: nothing is sent, starting again\n");
		rd->stalled = 0;
		request(rd, REQ_RESET);
		return;
	}
	rd->tx_seen = rd->tx_cons;
	rd->rx_bell = TRUE;
	rx_start(rd);
	reclaim(rd);
	request(rd, REQ_LINK);
}

/* ---- the network interface ------------------------------------------------------------------------------ */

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

	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < N_TX_CBS) {
		udi_cb_alloc(got_tx_cb, gcb, CB_NIC_TX, rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_FASTETHER;
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = 2;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 64;		/* more is better with ALLMULTI */
	cb->mac_addr_len = 6;
	udi_memcpy(cb->mac_addr, rd->mac, 6);
	rd->bound = TRUE;
	udi_nsr_bind_ack(cb, UDI_OK);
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
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, rd->rx_index,
			  OPS_RX, rd);
}

static void
nd_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_index, udi_index_t rx_index)
{
	udi_cb_t *gcb = UDI_GCB(cb);
	rdata_t *rd = gcb->context;

	rd->ctrl_channel = gcb->channel;
	rd->rx_index = rx_index;
	udi_channel_spawn(got_tx_channel, gcb, gcb->channel, tx_index, OPS_TX,
			  rd);
}

/* Off, whatever was asked before. */
static void
disable(rdata_t *rd, udi_status_t st)
{
	udi_nic_cb_t *cb = rd->enable_cb;

	/* An enable that has not begun ends here, one that runs in
	 * start_step(), except that an unbind takes it back at once. */
	if (cb != NULL && (rd->cop != C_START || rd->unbind_cb != NULL)) {
		rd->enable_cb = NULL;
		udi_nsr_enable_ack(cb, st);
	}
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_told = FALSE;
	rd->want_stop = TRUE;
	ctrl_next(rd);
}

static void
nd_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->unbind_cb = cb;
	disable(rd, UDI_STAT_ABORTED);
}

static void
nd_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->enable_cb = cb;
	ctrl_next(rd);
}

static void
nd_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));		/* there is no answer */
	disable(rd, UDI_OK);
}

/* The upper 6 bits of the CRC-32 of the address select a bit of GAUR:GALR. */
static udi_ubit32_t
hash(const udi_ubit8_t *a)
{
	udi_ubit32_t crc = 0xffffffffUL;
	int i, b;

	for (i = 0; i < 6; i++) {
		crc ^= a[i];
		for (b = 0; b < 8; b++)
			crc = crc >> 1 ^ (crc & 1 ? 0xedb88320UL : 0);
	}
	return crc >> 26;
}

/* data_buf has the addresses. Those from the indicator on are the new set. */
static udi_status_t
set_multicast(rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_size_t n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0, i;
	udi_ubit8_t a[6];
	udi_ubit32_t h;

	if (cb->indicator > n)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->hash[0] = rd->hash[1] = 0;
	for (i = cb->indicator; i < n; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		h = hash(a);
		if (a[0] & 1)
			rd->hash[h >> 5] |= 1UL << (h & 31);
	}
	return UDI_OK;
}

static void
ctrl_mac_written(udi_cb_t *gcb, udi_buf_t *buf)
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
	udi_status_t st = UDI_OK;
	udi_ubit8_t what = REQ_FILTER;

	switch (cb->command) {
	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;
	case UDI_NIC_PROMISC_OFF:	rd->promisc = FALSE; break;
	case UDI_NIC_ALLMULTI_ON:	rd->allmulti = TRUE; break;
	case UDI_NIC_ALLMULTI_OFF:	rd->allmulti = FALSE; break;
	case UDI_NIC_ADD_MULTI:
	case UDI_NIC_DEL_MULTI:
		st = set_multicast(rd, cb);
		break;
	case UDI_NIC_HW_RESET:
		what = REQ_RESET;
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(ctrl_mac_written, UDI_GCB(cb), rd->mac, 6,
			      cb->data_buf, 0, cb->data_buf != NULL ?
			      cb->data_buf->buf_size : 0, rd->path);
		return;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	udi_nsr_ctrl_ack(cb, st);
	/* An enable that is under way may have used the old filter already. */
	if (st == UDI_OK)
		request(rd, what);
}

static void
nd_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset_statistics)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link;
	cb->is_full_duplex = rd->full;
	cb->link_mbps = rd->link ? rd->mbps : 0;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = 0;
	cb->tx_underrun = 0;
	cb->rx_overrun = 0;
	cb->collisions = 0;
	if (reset_statistics)
		rd->tx_packets = rd->rx_packets = rd->tx_errors =
			rd->rx_errors = rd->tx_discards = 0;
	udi_nsr_info_ack(cb);
}

/* ---- bind, in the order of the functions ------------------------------------------------------------------- */

/* The management agent unbinds next, which releases everything. */
static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("udi_fec: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = rd->bells = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < MAX_IRQS; i++)
		rd->intr_channel[i] = UDI_NULL_CHANNEL;
	rd->mbps = 100;
	rd->full = TRUE;
	rd->phy_last = 31;
	rd->n_irqs = 1;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	page_t *p = &rd->page[rd->n_pages];

	(void)gap;
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->va = mem;
	p->dmah = h;
	rd->n_pages++;
	rd->swap = must_swap;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (rd->n_pages < N_PAGES) {
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, (udi_ubit8_t)
				  (UDI_DMA_IN | UDI_DMA_OUT |
				   (rd->variant & V_BIG ? UDI_DMA_BIG_ENDIAN :
				    UDI_DMA_LITTLE_ENDIAN)), 1, PAGE, 0);
		return;
	}
	ctrl_start(rd, C_PROBE);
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
	udi_dma_mem_alloc(got_page, gcb, constraints, (udi_ubit8_t)
			  (UDI_DMA_IN | UDI_DMA_OUT |
			   (rd->variant & V_BIG ? UDI_DMA_BIG_ENDIAN :
			    UDI_DMA_LITTLE_ENDIAN)), 1, PAGE, 0);
}

static udi_ubit8_t
pio_order(rdata_t *rd)
{
	return (udi_ubit8_t)(UDI_PIO_STRICTORDER | (rd->variant & V_BIG ?
			     UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN));
}

/* The registers this variant uses. */
static udi_ubit32_t
map_size(rdata_t *rd)
{
	return rd->variant & V_GASKET ? R_MIIGSK_ENR + 4 : 0x200;
}

static void
bells_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 6 }
	};
	rdata_t *rd = gcb->context;

	rd->bells = h;
	udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_pio_map(bells_mapped, gcb, 0, 0, map_size(rd), bell_list,
		    NELEM(bell_list), pio_order(rd), 0, 0);
}

/*
 * The attributes of the node. The first eight, its compatible names from the
 * most specific on, tell the variant. The last three are this driver's own
 * (PROVENANCE.md).
 */
#define A_REG_SIZE	8
static const char *const attr_names[] = {
	"compatible", "compatible1", "compatible2", "compatible3",
	"compatible4", "compatible5", "compatible6", "compatible7",
	"plat_reg0_size", "plat_reg0_base", "plat_clock_frequency", "plat_nirq",
	"fec_phy_mode", "fec_phy_addr", "fec_fixed_link_mbps"
};

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	const char *s = (const char *)rd->attr;
	udi_boolean_t text = type == UDI_ATTR_STRING && len > 0 &&
		len <= sizeof (rd->attr) && s[len - 1] == 0;
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_ubit32_t v = number ? UDI_ATTR32_GET(rd->attr) : 0;
	unsigned int i;

	switch (rd->step) {
	default:			/* a compatible name */
		for (i = 0; text && i < NELEM(variants); i++)
			if (udi_strcmp(s, variants[i].compatible) == 0) {
				rd->variant = variants[i].flags;
				rd->step = A_REG_SIZE - 1;
				break;
			}
		break;
	case A_REG_SIZE:
		rd->reg_size = v;
		break;
	case A_REG_SIZE + 1:
		if (type == UDI_ATTR_ARRAY8 && len == 8)
			rd->base = UDI_ATTR32_GET(rd->attr);
		break;
	case A_REG_SIZE + 2:
		rd->clock_hz = v;
		break;
	case A_REG_SIZE + 3:
		if ((rd->variant & V_ALL_IRQS) && number)
			rd->n_irqs = (udi_ubit8_t)(v > MAX_IRQS ? MAX_IRQS : v);
		break;
	case A_REG_SIZE + 4:
		rd->mode_known = text;
		if (text)
			rd->mode = udi_strcmp(s, "rmii") == 0 ? RCR_RMII :
				udi_strncmp(s, "rgmii", 5) == 0 ? RCR_RGMII : 0;
		break;
	case A_REG_SIZE + 5:
		if (number && v < 32)
			rd->phy = rd->phy_last = (udi_ubit8_t)v;
		break;
	case A_REG_SIZE + 6:
		if (v == 10 || v == 100) {
			rd->fixed_mbps = rd->mbps = v;
			rd->phy = NO_PHY;
		}
		break;
	}
	if (++rd->step < NELEM(attr_names)) {
		udi_instance_attr_get(got_attr, gcb, attr_names[rd->step], 0,
				      rd->attr, sizeof (rd->attr));
		return;
	}
	if (rd->n_irqs == 0 || rd->reg_size < map_size(rd)) {
		bind_fail(rd, "interrupt or registers missing",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, map_size(rd), vm_list,
		    NELEM(vm_list), pio_order(rd), 0, 0);
}

static void
got_vm(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->vm = mem;
	rd->step = 0;
	udi_instance_attr_get(got_attr, gcb, attr_names[0], 0, rd->attr,
			      sizeof (rd->attr));
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(got_vm, gcb, VM_SIZE, UDI_MEM_MOVABLE);
}

/* the control block with this number */
static udi_cb_t **
own_gcb(rdata_t *rd, unsigned int i)
{
	switch (i) {
	case 0:	return &rd->ctrl_gcb;
	case 1:	return &rd->tx_gcb;
	case 2:	return &rd->rx_gcb;
	case 3:	return &rd->reclaim_gcb;
	case 4:	return &rd->status_gcb;
	case 5:	return &rd->tick_gcb;
	}
	return NULL;
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	*own_gcb(rd, rd->step++) = new_cb;
	if (own_gcb(rd, rd->step) != NULL)
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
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
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	rd->step = 0;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* The probe has passed. Attach n_irqs interrupts, one after the other. */

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = rd->n_attached;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;	/* the bus's from here on */
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel[rd->n_attached] = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, rd->n_attached,
			  OPS_INTR, rd);
}

static void
bind_intr(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_time_t t;

	if (rd->n_attached < rd->n_irqs) {
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, map_size(rd),
			    intr_list, NELEM(intr_list), pio_order(rd), 0, 0);
		return;
	}
	t.seconds = TICK_MS / 1000;
	t.nanoseconds = TICK_MS % 1000 * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->tick_on = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT,
			     rd->intr_channel[rd->n_attached - 1]);
		return;
	}
	bind_intr(rd);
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
	rd->n_event_cbs = 0;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT,
		     rd->intr_channel[rd->n_attached++]);
}

/* ---- unbind ---------------------------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = (udi_index_t)(rd->n_attached - 1);
	udi_intr_detach_req(d);
}

/* The hardware is quiet. Detach the interrupts, last first, then unbind. */
static void
leave_bus(rdata_t *rd)
{
	if (rd->tick_on) {
		udi_timer_cancel(rd->tick_gcb);
		rd->tick_on = FALSE;
	}
	if (rd->n_attached != 0)
		udi_cb_alloc(got_detach, rd->status_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->n_attached--;
	leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind_mgmt;
	unsigned int i;

	for (i = 0; i < rd->n_pages; i++)
		udi_dma_free(rd->page[i].dmah);
	/* The environment closes only bind channels by itself. */
	for (i = 0; i < MAX_IRQS; i++)
		if (rd->intr_channel[i] != UDI_NULL_CHANNEL)
			udi_channel_close(rd->intr_channel[i]);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->bells);
	udi_pio_unmap(rd->intr_regs);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->vm != NULL)
		udi_mem_free(rd->vm);
	for (i = 0; own_gcb(rd, i) != NULL; i++)
		if (*own_gcb(rd, i) != NULL)
			udi_cb_free(*own_gcb(rd, i));
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind_mgmt = NULL;
	udi_debug_printf("udi_fec: unbound, %u frames sent, %u received, %u and "
			 "%u errors\n", (unsigned)rd->tx_packets,
			 (unsigned)rd->rx_packets, (unsigned)rd->tx_errors,
			 (unsigned)rd->rx_errors);
	udi_debug_printf("udi_fec: %u interrupts, %u resets\n",
			 (unsigned)rd->n_intr, (unsigned)rd->resets);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management -------------------------------------------------------------------------------------------------- */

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
		udi_strcpy(a[0].attr_name, "if_num");
		UDI_ATTR32_SET(a[0].attr_value, 0);
		a[0].attr_length = 4;
		a[0].attr_type = UDI_ATTR_UBIT32;
		string_attr(&a[1], "if_media", "eth");
		for (i = 0; i < 12; i++)
			id[i] = hex[rd->mac[i / 2] >> (i % 2 ? 0 : 4) & 15];
		id[12] = 0;
		string_attr(&a[2], "identifier", id);
		string_attr(&a[3], "address_locator", "0");
		cb->attr_valid_length = 4;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CTRL);
		return;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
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
	rd->unbind_mgmt = cb;
	ctrl_next(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------------------------------------------------- */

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
static udi_nd_ctrl_ops_t nd_ctrl_ops = {
	channel_event_ind, nd_bind_req, nd_unbind_req, nd_enable_req,
	nd_disable_req, nd_ctrl_req, nd_info_req
};
static udi_nd_tx_ops_t nd_tx_ops = {
	channel_event_ind, nd_tx_req, nd_tx_req
};
static udi_nd_rx_ops_t nd_rx_ops = {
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
