/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_etsec/etsec.c -- UDI network driver for Freescale's enhanced
 * Three-Speed Ethernet Controller (eTSEC) in PowerQUICC III and QorIQ chips.
 * PROVENANCE.md says where the facts about the hardware come from. One region,
 * strict C90.
 *
 * Structure, as in udi_fec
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
 *   a barrier. Of the eight rings each way only the first is used.
 *
 *   A ring that runs dry halts. Sending goes on with a write to TSTAT after
 *   each frame that is added. For receiving, the end of each pass over the ring
 *   looks for a halt and lifts it. QEMU's model never receives again after
 *   a halt (PROVENANCE.md), so the driver goes a long way to avoid one: the
 *   ring has 256 descriptors, and if the client is too slow, frames are
 *   dropped while there is still room (rx_scan).
 *
 *   There is no use of the PHY's interrupt, which boards wire differently: a
 *   tick polls the PHY.
 *
 *   Registers and descriptors are big-endian.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_nic.h>

#include "etsec_hw.h"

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

#define N_RX		256
#define RX_CBS		32		/* asked of the client */
#define RX_SPARE	64		/* empty ones, however slow the client */
#define N_TX		32
#define PAGE		4096
#define SLOT		2048
#define RX_RING_OFF	2048		/* in page 0, behind the transmit ring */
#define N_PAGES		(1 + (N_RX + N_TX) / 2)
#define N_TX_CBS	(N_TX - 1)	/* one descriptor stays free */

#define MIN_FRAME	14
#define MAX_FRAME	1514
#define FCS		4
#define MAX_RX		1522		/* with a VLAN tag and checksum */
/* A multiple of 64, below 2 KiB, and more than MAX_RX: some eTSECs (erratum
 * eTSEC 74) mark frames of the maximum length and one less as cut off. */
#define RX_BUF		1536

#define N_IRQS		3		/* sending, receiving, errors */
#define EVENT_CBS	4
#define TICK_MS		500
#define STALLED		4		/* ticks without a frame sent */
#define NO_PHY		0xff

/* As an interrupt reports them: the upper half, whose bit for RXF, TXC, is not
 * used. */
#define IR_BSY		((udi_ubit16_t)(EV_BSY >> 16))
#define IR_EBERR	((udi_ubit16_t)(EV_EBERR >> 16))
#define IR_TXE		((udi_ubit16_t)(EV_TXE >> 16))
#define IR_TXF		((udi_ubit16_t)(EV_TXF >> 16))
#define IR_LC		((udi_ubit16_t)(EV_LC >> 16))
#define IR_CRL		((udi_ubit16_t)(EV_CRL >> 16))
#define IR_XFUN		((udi_ubit16_t)(EV_XFUN >> 16))
#define IR_RXF		((udi_ubit16_t)EV_RXF)
#define IR_TX_ERRORS	(IR_TXE | IR_LC | IR_CRL | IR_XFUN)
#define EV_USED		(EV_BSY | EV_EBERR | EV_TXE | EV_TXF | EV_LC | EV_CRL | \
			 EV_XFUN | EV_RXF)

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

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
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (udi_ubit16_t)(v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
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
#define OP_TRY		5	/* like OP_POLL, but goes on without it, too */

#define MAX_ENTRIES	96	/* a start with its PHY needs about 80 */
/* the first entry of the memory holds the position and the poll count */
#define VM_SIZE		(sizeof (struct entry) * (1 + MAX_ENTRIES))
#define POLL_READS	50	/* of a register before the driver sleeps 1 ms */
#define POLL_MS		20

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
	ADDI(R0, MINUS(1)), SKIPZ(R0), BR(3),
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

/*
 * The doorbells. L_RHALT lifts a halt of the receive ring, and writes only if
 * there is one. Hardware does not mind more writes, but QEMU crashes on the
 * first one after a halt was lifted (PROVENANCE.md).
 */
#define L_THALT		0
#define L_RHALT		1
static udi_pio_trans_t bell_list[] = {
	IMM(R0, TSTAT_THLT0 >> 16), SHL(R0, 16), OUT4(R0, R_TSTAT), ENDI(0),
	LABEL(L_RHALT),
	IN4(R0, R_RSTAT), SHR(R0, 16), ANDI(R0, RSTAT_QHLT0 >> 16),
	SKIPNZ(R0), ENDI(0),
	SHL(R0, 16), OUT4(R0, R_RSTAT), ENDI(1)
};

/*
 * Interrupt preprocessing, one list for each of the three lines. Label 0 arms
 * and touches nothing. The others acknowledge the events of this line that
 * are switched on, and return them. The events of the other two are left to
 * their own handlers.
 */
#define INTR_LIST(events)							\
	IMM(R0, UDI_INTR_NO_EVENT), BR(9),					\
	LABEL(1), LABEL(2), LABEL(3),						\
	IMM(R2, (events) >> 16), SHL(R2, 16), IMM(R3, (events) & 0xffff),	\
	{ UDI_PIO_OR + R2, B4, R3 },						\
	IN4(R0, R_IEVENT), IN4(R1, R_IMASK),					\
	{ UDI_PIO_AND + R0, B4, R1 }, { UDI_PIO_AND + R0, B4, R2 },		\
	SKIPNZ(R0), BR(8),							\
	OUT4(R0, R_IEVENT),							\
	MOV(R1, R0), SHR(R1, 16), ANDI(R0, IR_RXF), { UDI_PIO_OR + R0, B4, R1 }, \
	{ UDI_PIO_END, B2, R0 },						\
	LABEL(8), IMM(R0, UDI_INTR_UNCLAIMED),					\
	LABEL(9), IMM(R1, 0),							\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },			\
	ENDI(0)
static udi_pio_trans_t intr_tx_list[] = { INTR_LIST(EV_TXF) };
static udi_pio_trans_t intr_rx_list[] = { INTR_LIST(EV_RXF) };
static udi_pio_trans_t intr_err_list[] = { INTR_LIST(EV_USED & ~(EV_TXF | EV_RXF)) };
static udi_pio_trans_t *const intr_lists[N_IRQS] = {
	intr_tx_list, intr_rx_list, intr_err_list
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
	udi_channel_t	intr_channel[N_IRQS];
	udi_ubit8_t	n_attached, n_event_cbs, step, n_pages;
	page_t		*page;			/* N_PAGES of them */
	udi_ubit8_t	attr[64];

	/* control blocks */
	udi_cb_t	*ctrl_gcb, *tx_gcb, *rx_gcb, *reclaim_gcb;
	udi_cb_t	*status_gcb, *tick_gcb;

	/* what the node says */
	udi_ubit32_t	reg_size, base, n_irqs;
	udi_ubit32_t	fixed_mbps;		/* 0: ask the PHY */
	udi_ubit8_t	phy;
	udi_boolean_t	have_mac;
	udi_ubit8_t	mac[6], factory_mac[6];

	/* CTRL */
	struct entry	*vm;
	udi_ubit16_t	n;
	udi_ubit16_t	polls;			/* ms left */
	udi_ubit16_t	got[8];			/* entries that read */
	udi_ubit8_t	cop, cstep, req;
	udi_boolean_t	running;		/* started and not stopped */
	udi_boolean_t	want_stop, failed;
	udi_ubit32_t	ecntrl;			/* how the MAC is wired */
	udi_boolean_t	move_tbi;		/* it hides our PHY */
	udi_ubit32_t	mbps;			/* the MAC is set to */
	udi_boolean_t	full;
	udi_boolean_t	promisc, allmulti;
	udi_ubit32_t	hash[8];		/* GADDR0 to 7 */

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
	udi_ubit8_t	tx_cons, tx_given, tx_prod, tx_seen, stalled;
	udi_ubit16_t	tx_sync;
	udi_boolean_t	tx_busy, tx_again, tx_bell;
	udi_boolean_t	reclaim_busy, reclaim_again;

	/* receive */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	udi_ubit16_t	rx_next;		/* descriptor to look at */
	udi_ubit16_t	rx_back, rx_n_back;	/* handed back, not synced */
	udi_ubit16_t	rx_seen;		/* in this pass */
	udi_ubit16_t	rx_len;
	udi_boolean_t	rx_busy, rx_again, rx_bell;
	udi_boolean_t	rx_split;		/* inside a frame that is dropped */

	udi_ubit32_t	tx_packets, rx_packets, tx_errors, rx_errors;
	udi_ubit32_t	tx_discards, rx_discards, tx_underrun, resets, halts, n_intr;
} rdata_t;

/* What udi_mem_alloc and a region may always have. */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];
typedef char pages_fit[N_PAGES * sizeof (page_t) <= 4000 ? 1 : -1];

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

static void
put32(rdata_t *rd, void *p, udi_ubit32_t v)
{
	*(volatile udi_ubit32_t *)p = rd->swap ? UDI_ENDIAN_SWAP_32(v) : v;
}

static udi_ubit8_t *
tx_bd(rdata_t *rd, unsigned int i)
{
	return rd->page[0].va + i * BD_SIZE;
}

static udi_ubit8_t *
rx_bd(rdata_t *rd, unsigned int i)
{
	return rd->page[0].va + RX_RING_OFF + i * BD_SIZE;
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

/* Give receive descriptor i to the controller. */
static void
rx_give(rdata_t *rd, unsigned int i)
{
	udi_ubit8_t *d = rx_bd(rd, i);

	put16(rd, d + BD_LEN, 0);
	udi_dma_mem_barrier(rd->page[0].dmah);
	put16(rd, d, (udi_ubit16_t)(BD_OWN | BD_INT |
				    (i == N_RX - 1 ? BD_WRAP : 0)));
}

/* Whether the controller has finished with a receive descriptor. When only
 * checksum is left for one, QEMU does not take BD_OWN away. */
static udi_boolean_t
rx_done(udi_ubit16_t flags)
{
	return (flags & (BD_OWN | BD_LAST)) != BD_OWN;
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
	put16(rd, tx_bd(rd, N_TX - 1), BD_WRAP);
	rd->tx_cons = rd->tx_given = rd->tx_prod = rd->tx_seen = 0;
	rd->tx_bell = FALSE;
	rd->stalled = 0;
	rd->rx_next = rd->rx_back = rd->rx_n_back = 0;
	rd->rx_split = FALSE;
	rd->rx_bell = TRUE;		/* it may have halted before the start */
}

/*
 * Sync n descriptors from the i-th on, where the ring may wrap around: first
 * the part up to its end, and the caller calls again for *n that are left.
 */
static void
ring_sync(rdata_t *rd, udi_dma_sync_call_t *next, udi_cb_t *gcb,
	  udi_ubit32_t ring_off, udi_ubit16_t *i, udi_ubit16_t *n,
	  udi_ubit16_t size, udi_ubit8_t direction)
{
	udi_ubit16_t k = (udi_ubit16_t)(size - *i);
	udi_ubit32_t from = ring_off + (udi_ubit32_t)*i * BD_SIZE;

	if (k > *n)
		k = *n;
	*i = (udi_ubit16_t)((*i + k) % size);
	*n = (udi_ubit16_t)(*n - k);
	udi_dma_sync(next, gcb, rd->page[0].dmah, from,
		     (udi_size_t)k * BD_SIZE, direction);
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
#define op_try(rd, reg, m, v)	((void)op_add(rd, OP_TRY, reg, m, v))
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
	struct entry *head = rd->vm, *e;

	(void)buf;
	if (st != UDI_OK || result == VM_DONE) {
		ctrl_step(rd, st);
		return;
	}
	e = &rd->vm[head->op / sizeof (struct entry) - 1];	/* ended here */
	if (result == VM_WAIT) {
		vm_sleep(rd, e->a);
	} else if (rd->polls > 0) {
		rd->polls--;
		head->op -= sizeof (struct entry);		/* once more */
		vm_sleep(rd, 1);
	} else if (e->op == OP_TRY) {
		rd->polls = POLL_MS;
		vm_continue(gcb);
	} else {
		ctrl_step(rd, UDI_STAT_TIMEOUT);
	}
}

/* Carry out the list. ctrl_step() continues, with an error if a poll did
 * not come true in time. */
static void
op_run(rdata_t *rd)
{
	op_add(rd, OP_END, 0, 0, 0);
	rd->vm[0].op = sizeof (struct entry);	/* position */
	rd->vm[0].reg = POLL_READS;
	rd->polls = POLL_MS;
	vm_continue(rd->ctrl_gcb);
}

/* The PHYs on the management bus of this controller. The TBI is one of them, at
 * the address in TBIPA. */
static void
op_phy_write(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	op_write(rd, R_MIIMADD, (udi_ubit32_t)rd->phy << 8 | reg);
	op_write(rd, R_MIIMCON, v);
	op_poll(rd, R_MIIMIND, MIIMIND_BUSY, 0);
}

static udi_ubit16_t
op_phy_read(rdata_t *rd, udi_ubit32_t reg)
{
	op_write(rd, R_MIIMADD, (udi_ubit32_t)rd->phy << 8 | reg);
	op_write(rd, R_MIIMCOM, 0);		/* its rising edge starts */
	op_write(rd, R_MIIMCOM, MIIMCOM_READ);
	op_poll(rd, R_MIIMIND, MIIMIND_BUSY | MIIMIND_NOTVALID, 0);
	return op_read(rd, R_MIIMSTAT);
}

/*
 * Off: no interrupt, no DMA, no event left. A frame being sent or received
 * may end first: at 10 Mbit/s that takes 1.3 ms. The stop does not always
 * report its end: some eTSECs hang after a damaged frame (erratum A-002), and
 * QEMU does not while the receive ring is halted. After POLL_MS the driver
 * goes on without it.
 */
static void
op_quiet(rdata_t *rd)
{
	op_write(rd, R_IMASK, 0);
	op_write(rd, R_IEVENT, EV_GRSC | EV_GTSC);
	op_write(rd, R_DMACTRL, DMA_TDSEN | DMA_TBDSEN | DMA_WWR | DMA_WOP |
		 DMA_GRS | DMA_GTS);
	op_try(rd, R_IEVENT, EV_GRSC | EV_GTSC, EV_GRSC | EV_GTSC);
	op_write(rd, R_MACCFG1, 0);
	op_write(rd, R_MACCFG1, MAC1_RESET);
	op_wait(rd, 1);
	op_write(rd, R_MACCFG1, 0);		/* does not end by itself */
	op_poll(rd, R_MACCFG1, 0xffffffffUL, 0);
	op_write(rd, R_IEVENT, 0xffffffffUL);
}

static void
op_address(rdata_t *rd)
{
	const udi_ubit8_t *m = rd->mac;

	op_write(rd, R_MACSTNADDR1, (udi_ubit32_t)m[5] << 24 |
		 (udi_ubit32_t)m[4] << 16 | (udi_ubit32_t)m[3] << 8 | m[2]);
	op_write(rd, R_MACSTNADDR2, (udi_ubit32_t)m[1] << 24 |
		 (udi_ubit32_t)m[0] << 16);
}

static void
op_filter(rdata_t *rd)
{
	unsigned int i;

	op_address(rd);
	for (i = 0; i < 8; i++)
		op_write(rd, R_GADDR0 + i * 4,
			 rd->allmulti ? 0xffffffffUL : rd->hash[i]);
	op_write(rd, R_RCTRL, rd->promisc ? RCTRL_PROM : 0);
}

static void
op_start(rdata_t *rd)
{
	unsigned int i;

	op_write(rd, R_MACCFG2, MAC2_PREAMBLE | MAC2_PADCRC |
		 (rd->mbps == 1000 ? MAC2_GMII : MAC2_MII) |
		 (rd->full ? MAC2_FULL : 0));
	op_write(rd, R_ECNTRL, rd->ecntrl | (rd->mbps == 100 ? ECNTRL_R100 : 0));
	op_write(rd, R_MAXFRM, RX_BUF);
	op_write(rd, R_MRBLR, RX_BUF);
	op_write(rd, R_MINFLR, 64);
	for (i = 0; i < 8; i++)
		op_write(rd, R_IGADDR0 + i * 4, 0);
	op_filter(rd);
	op_write(rd, R_TCTRL, 0);
	op_write(rd, R_TXIC, 0);
	op_write(rd, R_RXIC, 0);
	op_write(rd, R_ATTR, ATTR_SNOOP);
	op_write(rd, R_TBDBPH, 0);
	op_write(rd, R_RBDBPH, 0);
	op_write(rd, R_TBASEH, 0);
	op_write(rd, R_RBASEH, 0);
	op_write(rd, R_TBASE0, rd->page[0].bus);
	op_write(rd, R_RBASE0, rd->page[0].bus + RX_RING_OFF);
	op_write(rd, R_TQUEUE, TQUEUE_EN0);
	op_write(rd, R_RQUEUE, RQUEUE_EX0 | RQUEUE_EN0);
	op_write(rd, R_DMACTRL, DMA_TDSEN | DMA_TBDSEN | DMA_WWR | DMA_WOP);
	op_write(rd, R_MACCFG1, MAC1_RX_EN | MAC1_TX_EN);
	op_write(rd, R_IMASK, EV_USED);
}

static void
op_phy_status(rdata_t *rd)
{
	(void)op_phy_read(rd, MII_BMSR);
	rd->got[0] = op_phy_read(rd, MII_BMSR);
	rd->got[1] = op_phy_read(rd, MII_BMCR);
	rd->got[2] = op_phy_read(rd, MII_ANAR);
	rd->got[3] = op_phy_read(rd, MII_ANLPAR);
	rd->got[4] = op_phy_read(rd, MII_CTRL1000);
	rd->got[5] = op_phy_read(rd, MII_STAT1000);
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
	udi_boolean_t up, full = FALSE, changed;

	if (rd->fixed_mbps != 0) {
		rd->link = TRUE;
		return FALSE;
	}
	bmsr = value(rd, 0) & 0xffff;
	bmcr = value(rd, 1) & 0xffff;
	both = value(rd, 2) & value(rd, 3);
	up = bmsr != 0xffff && (bmsr & BMSR_LINK) != 0;
	if (bmcr & BMCR_ANEN) {
		if (!(bmsr & BMSR_ACOMP))
			up = FALSE;
		/*
		 * The eTSEC has no half duplex at 1000 Mbit/s. A link without
		 * anything in common should not exist, but QEMU's PHY reports
		 * one: it gets the least.
		 */
		if ((bmsr & BMSR_ESTATEN) && (value(rd, 4) & CTRL1000_FULL) &&
		    (value(rd, 5) & STAT1000_FULL)) {
			mbps = 1000;
			full = TRUE;
		} else if (both & AN_100_FULL) {
			mbps = 100;
			full = TRUE;
		} else if (both & AN_100) {
			mbps = 100;
		} else if (both & AN_10_FULL) {
			full = TRUE;
		}
	} else {
		mbps = bmcr & BMCR_1000 ? 1000 : bmcr & BMCR_100 ? 100 : 10;
		full = mbps == 1000 || (bmcr & BMCR_FULL) != 0;
	}
	if (up != rd->link)
		udi_debug_printf("udi_etsec: link %s\n", !up ? "down" :
				 mbps == 1000 ? "1000 Mbit/s" :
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
probe_step(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t lo, hi, bmcr;
	udi_ubit8_t *m = rd->mac;

	switch (rd->cstep++) {
	case 0:
		op_begin(rd);
		rd->got[0] = op_read(rd, R_TSEC_ID);
		rd->got[1] = op_read(rd, R_MACSTNADDR1);
		rd->got[2] = op_read(rd, R_MACSTNADDR2);
		rd->got[3] = op_read(rd, R_ECNTRL);
		rd->got[4] = op_read(rd, R_TBIPA);
		op_run(rd);
		return;
	case 1:
		if (st != UDI_OK || value(rd, 0) >> 16 != ID_ETSEC) {
			rd->cop = C_IDLE;
			bind_fail(rd, "not an eTSEC", UDI_STAT_CANNOT_BIND);
			return;
		}
		lo = value(rd, 1);
		hi = value(rd, 2);
		if (!rd->have_mac) {
			m[0] = (udi_ubit8_t)(hi >> 16);
			m[1] = (udi_ubit8_t)(hi >> 24);
			m[2] = (udi_ubit8_t)lo;
			m[3] = (udi_ubit8_t)(lo >> 8);
			m[4] = (udi_ubit8_t)(lo >> 16);
			m[5] = (udi_ubit8_t)(lo >> 24);
		}
		if (!rd->have_mac && ((m[0] & 1) || (lo == 0 && hi >> 16 == 0))) {
			/* locally administered, and different for each
			 * controller of a chip */
			m[0] = 0x02;
			m[1] = 0x45;
			m[2] = (udi_ubit8_t)(rd->base >> 24);
			m[3] = (udi_ubit8_t)(rd->base >> 16);
			m[4] = (udi_ubit8_t)(rd->base >> 8);
			m[5] = 0x01;
			udi_debug_printf("udi_etsec: firmware set no address\n");
		}
		udi_memcpy(rd->factory_mac, m, 6);
		udi_debug_printf("udi_etsec: eTSEC, %02x:%02x:%02x:%02x:%02x:"
				 "%02x\n", m[0], m[1], m[2], m[3], m[4], m[5]);
		rd->ecntrl = value(rd, 3) & ~ECNTRL_R100;
		rd->move_tbi = rd->phy != NO_PHY &&
			(value(rd, 4) & 0x1f) == rd->phy;
		if (rd->ecntrl & (ECNTRL_TBIM | ECNTRL_SGMIIM))
			udi_debug_printf("udi_etsec: SGMII or TBI, set up by "
					 "firmware\n");
		rd->probed = TRUE;
		op_begin(rd);
		op_quiet(rd);
		if (rd->phy != NO_PHY) {
			op_write(rd, R_MIIMCFG, MIIMCFG_SLOW);
			if (rd->move_tbi)
				op_write(rd, R_TBIPA, rd->phy == 31 ? 30 : 31);
			rd->got[0] = op_phy_read(rd, MII_BMCR);
		}
		op_run(rd);
		return;
	case 2:
		if (st != UDI_OK) {
			rd->cop = C_IDLE;
			bind_fail(rd, "no answer to a reset", st);
			return;
		}
		bmcr = rd->phy != NO_PHY ? value(rd, 0) & 0xffff : 0;
		if (bmcr != 0xffff && (bmcr & (BMCR_PDOWN | BMCR_ISOLATE))) {
			/* An earlier user has switched it off. Otherwise it
			 * stays as firmware set it up for the board. */
			op_begin(rd);
			op_phy_write(rd, MII_BMCR, BMCR_ANEN | BMCR_ANRESTART);
			op_run(rd);
			return;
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
	if (rd->phy != NO_PHY)
		op_phy_status(rd);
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
	if (rd->want_stop)
		cb = NULL;		/* disabled: a new enable waits for the stop */
	if (st != UDI_OK) {
		if (!rd->failed)
			udi_debug_printf("udi_etsec: start failed\n");
		rd->want_stop = TRUE;	/* tick() tries again */
	} else if (link_eval(rd)) {
		rd->req |= REQ_RESET;
	}
	rd->failed = st != UDI_OK;
	if (cb != NULL) {
		rd->enable_cb = NULL;
		rd->enabled = st == UDI_OK;
		udi_nsr_enable_ack(cb, st);
		if (rd->enabled && (t = rd->tx_free) != NULL) {
			rd->tx_free = NULL;
			udi_nsr_tx_rdy(t);
		}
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
			udi_memcpy(rd->mac, rd->factory_mac, 6);
			op_address(rd);
		}
		op_run(rd);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("udi_etsec: no answer to the stop\n");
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
	udi_ubit8_t i = rd->tx_prod, *d = tx_bd(rd, i);

	if ((i + 1) % N_TX == rd->tx_cons)
		return FALSE;
	if (len < MIN_FRAME || len > MAX_FRAME) {
		rd->tx_discards++;
		udi_nsr_tx_rdy(cb);
		return TRUE;
	}
	udi_buf_read(cb->tx_buf, 0, len, slot_va(rd, TX_SLOT(i)));
	put16(rd, d + BD_LEN, (udi_ubit16_t)len);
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
	udi_ubit16_t n = (udi_ubit16_t)((rd->tx_given + N_TX - rd->tx_sync) % N_TX);

	if (n != 0) {
		ring_sync(rd, tx_ring_synced, gcb, 0, &rd->tx_sync, &n, N_TX,
			  UDI_DMA_OUT);
		return;
	}
	udi_pio_trans(tx_rung, gcb, rd->bells, L_THALT, NULL, NULL);
}

static void
tx_slots_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t s, i;

	if (rd->tx_sync != rd->tx_prod) {
		s = (udi_ubit8_t)TX_SLOT(rd->tx_sync);
		rd->tx_sync = (udi_ubit16_t)((rd->tx_sync + 1) % N_TX);
		udi_dma_sync(tx_slots_synced, gcb, SLOT_PAGE(rd, s)->dmah,
			     SLOT_OFF(s), SLOT, UDI_DMA_OUT);
		return;
	}
	udi_dma_mem_barrier(rd->page[0].dmah);
	rd->tx_sync = rd->tx_given;
	for (i = rd->tx_given; i != rd->tx_prod; i = (udi_ubit8_t)((i + 1) % N_TX))
		put16(rd, tx_bd(rd, i), (udi_ubit16_t)
		      (BD_OWN | BD_LAST | BD_TX_PADCRC | BD_INT |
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
	udi_ubit16_t flags;

	while (rd->up && rd->tx_cons != rd->tx_given) {
		flags = get16(rd, tx_bd(rd, rd->tx_cons));
		if (flags & BD_OWN)
			break;
		if (flags & BD_TX_ERRORS)
			rd->tx_errors++;
		else
			rd->tx_packets++;
		cb = rd->tx_cb[rd->tx_cons];
		rd->tx_cb[rd->tx_cons] = NULL;
		rd->tx_cons = (udi_ubit8_t)((rd->tx_cons + 1) % N_TX);
		*end = cb;
		end = &cb->chain;
		*end = NULL;
	}
	rd->reclaim_busy = FALSE;
	/* The controller should be at work on these. An error halts it. */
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
		     N_TX * BD_SIZE, UDI_DMA_IN);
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
	rdata_t *rd = gcb->context;

	(void)buf;
	if (st == UDI_OK && result != 0)
		rd->halts++;
	rx_ended(rd);
}

/* The end of a pass: the descriptors go back to the controller. If it halted
 * for want of them, it can go on. */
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
		udi_pio_trans(rx_rung, gcb, rd->bells, L_RHALT, NULL, NULL);
		return;
	}
	rx_ended(rd);
}

static void
rx_next(rdata_t *rd)
{
	rx_give(rd, rd->rx_next);
	rd->rx_next = (udi_ubit16_t)((rd->rx_next + 1) % N_RX);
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
	if (!rd->enabled) {
		/* Disabled during the copy. The next enable or nic_unbound()
		 * takes the control block. */
		cb->chain = rd->rx_head;
		if (rd->rx_head == NULL)
			rd->rx_tail = cb;
		rd->rx_head = cb;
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
		flags = get16(rd, d);
		if (!rx_done(flags))
			break;
		udi_dma_mem_barrier(rd->page[0].dmah);
		len = get16(rd, d + BD_LEN);
		/* A slot takes any legal frame. A longer one fills several.
		 * (The flag for the first one is missing in QEMU if that is
		 * the last one, too.) */
		if (rd->rx_split || !(flags & BD_LAST) ||
		    (flags & BD_RX_ERRORS) || len < MIN_FRAME + FCS ||
		    len > MAX_RX) {
			rd->rx_split = !(flags & BD_LAST);
			if (!rd->rx_split)
				rd->rx_errors++;
			rx_next(rd);
			continue;
		}
		if (rd->rx_head == NULL) {
			d = rx_bd(rd, (rd->rx_next + N_RX - RX_SPARE) % N_RX);
			if (!rx_done(get16(rd, d)))
				break;		/* nd_rx_rdy() goes on */
			rd->rx_discards++;
			rx_next(rd);
			continue;
		}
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
		     N_RX * BD_SIZE, UDI_DMA_IN);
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
	if (events & IR_XFUN)
		rd->tx_underrun++;
	if (events & IR_BSY)
		rd->rx_discards++;
	if (!rd->up)
		return;
	if (events & (IR_EBERR | IR_XFUN)) {
		udi_debug_printf("udi_etsec: %s, starting again\n",
				 events & IR_EBERR ? "bus error" : "underrun");
		request(rd, REQ_RESET);
		return;
	}
	if (events & IR_BSY)
		rd->rx_bell = TRUE;
	if (events & (IR_RXF | IR_BSY))
		rx_start(rd);
	if (events & (IR_TXF | IR_TX_ERRORS))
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
		udi_debug_printf("udi_etsec: nothing is sent, starting again\n");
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
	cb->media_type = UDI_NIC_GIGETHER;
	cb->min_pdu_size = 0;
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = RX_CBS;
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

/* Off, whatever was asked before. An enable without an answer ends here, also
 * if it has begun: start_step() then finds want_stop set. */
static void
disable(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;

	if (cb != NULL) {
		rd->enable_cb = NULL;
		udi_nsr_enable_ack(cb, UDI_STAT_ABORTED);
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
	disable(rd);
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
	disable(rd);
}

/* The bit of an address in GADDR0 to 7, counted from the highest of GADDR0:
 * the first 8 bits of its Ethernet checksum in the order of the wire. */
static udi_ubit32_t
hash(const udi_ubit8_t *a)
{
	udi_ubit32_t crc = 0xffffffffUL;
	int i, b;

	for (i = 0; i < 6; i++)
		for (b = 0; b < 8; b++)
			crc = crc << 1 ^
				(((crc >> 31) ^ (a[i] >> b)) & 1 ? 0x04c11db7UL : 0);
	return crc >> 24 & 0xff;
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
	udi_memset(rd->hash, 0, sizeof (rd->hash));
	for (i = cb->indicator; i < n; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		h = hash(a);
		if (a[0] & 1)
			rd->hash[h >> 5] |= 0x80000000UL >> (h & 31);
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
	udi_ubit8_t what = REQ_FILTER, a[6];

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
	case UDI_NIC_SET_CURR_MAC:
		if (cb->data_buf == NULL || cb->data_buf->buf_size < 6) {
			st = UDI_STAT_NOT_UNDERSTOOD;
			break;
		}
		udi_buf_read(cb->data_buf, 0, 6, a);
		if ((a[0] & 1) || (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) == 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		else
			udi_memcpy(rd->mac, a, 6);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(ctrl_mac_written, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->factory_mac, 6, cb->data_buf, 0,
			      cb->data_buf != NULL ? cb->data_buf->buf_size : 0,
			      rd->path);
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
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = rd->tx_underrun;
	cb->rx_overrun = 0;
	cb->collisions = 0;
	if (reset_statistics)
		rd->tx_packets = rd->rx_packets = rd->tx_errors =
			rd->rx_errors = rd->tx_discards =
			rd->rx_discards = rd->tx_underrun = 0;
	udi_nsr_info_ack(cb);
}

/* ---- bind, in the order of the functions ------------------------------------------------------------------- */

/* The management agent unbinds next, which releases everything. */
static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("udi_etsec: bind failed: %s\n", why);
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
	for (i = 0; i < N_IRQS; i++)
		rd->intr_channel[i] = UDI_NULL_CHANNEL;
	rd->mbps = 1000;
	rd->full = TRUE;
	rd->phy = NO_PHY;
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
		udi_dma_mem_alloc(got_page, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_BIG_ENDIAN,
				  1, PAGE, 0);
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
	udi_dma_mem_alloc(got_page, gcb, constraints,
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_BIG_ENDIAN, 1,
			  PAGE, 0);
}

#define PIO_ORDER	(UDI_PIO_STRICTORDER | UDI_PIO_BIG_ENDIAN)
#define MAP_SIZE	0x1000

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
	udi_pio_map(bells_mapped, gcb, 0, 0, MAP_SIZE, bell_list,
		    NELEM(bell_list), PIO_ORDER, 0, 0);
}

/* The attributes of the node. The last three are this driver's own
 * (PROVENANCE.md). */
static const char *const attr_names[] = {
	"plat_reg0_size", "plat_reg0_base", "plat_nirq",
	"etsec_mac_address", "etsec_phy_addr", "etsec_fixed_link_mbps"
};

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	const udi_ubit8_t *a = rd->attr;
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_ubit32_t v = number ? UDI_ATTR32_GET(a) : 0;

	switch (rd->step) {
	case 0:
		rd->reg_size = v;
		break;
	case 1:
		if (type == UDI_ATTR_ARRAY8 && len == 8)
			rd->base = UDI_ATTR32_GET(a);
		break;
	case 2:
		rd->n_irqs = v;
		break;
	case 3:
		if (type == UDI_ATTR_ARRAY8 && len == 6 && !(a[0] & 1) &&
		    (a[0] | a[1] | a[2] | a[3] | a[4] | a[5]) != 0) {
			udi_memcpy(rd->mac, a, 6);
			rd->have_mac = TRUE;
		}
		break;
	case 4:
		if (number && v < 32)
			rd->phy = (udi_ubit8_t)v;
		break;
	default:
		if (v == 10 || v == 100 || v == 1000) {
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
	if (rd->n_irqs < N_IRQS || rd->reg_size < MAP_SIZE) {
		bind_fail(rd, "interrupts or registers missing",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->phy == NO_PHY && rd->fixed_mbps == 0) {
		bind_fail(rd, "neither a PHY nor a fixed link",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, MAP_SIZE, vm_list, NELEM(vm_list),
		    PIO_ORDER, 0, 0);
}

static void
got_page_list(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->page = mem;
	rd->step = 0;
	udi_instance_attr_get(got_attr, gcb, attr_names[0], 0, rd->attr,
			      sizeof (rd->attr));
}

static void
got_vm(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->vm = mem;
	udi_mem_alloc(got_page_list, gcb, N_PAGES * sizeof (page_t), 0);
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
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	rd->step = 0;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* The probe has passed. Attach the interrupts, one after the other. */

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = rd->n_attached;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;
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

	if (rd->n_attached < N_IRQS) {
		udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, MAP_SIZE,
			    intr_lists[rd->n_attached], NELEM(intr_tx_list),
			    PIO_ORDER, 0, 0);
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
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bus's from now on */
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
	for (i = 0; i < N_IRQS; i++)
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
	if (rd->page != NULL)
		udi_mem_free(rd->page);
	for (i = 0; own_gcb(rd, i) != NULL; i++)
		if (*own_gcb(rd, i) != NULL)
			udi_cb_free(*own_gcb(rd, i));
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind_mgmt = NULL;
	udi_debug_printf("udi_etsec: unbound, %u frames sent, %u received, %u and "
			 "%u errors\n", (unsigned)rd->tx_packets,
			 (unsigned)rd->rx_packets, (unsigned)rd->tx_errors,
			 (unsigned)rd->rx_errors);
	udi_debug_printf("udi_etsec: %u interrupts, %u halts, %u resets\n",
			 (unsigned)rd->n_intr, (unsigned)rd->halts,
			 (unsigned)rd->resets);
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
