/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ethoc/ethoc.c -- UDI network driver for the OpenCores 10/100
 * Ethernet MAC, as found in OpenRISC systems and on the FPGA boards for
 * Xtensa processors. PROVENANCE.md says where the facts about the hardware
 * come from. One region, strict C90.
 *
 * Where the frames are
 *   The descriptors are registers of the MAC, not memory. The frames are in
 *   DMA memory, or in a packet memory next to the MAC if the node has a second
 *   register set. The driver copies frames to and from slots there: with the
 *   processor for DMA memory and with PIO for a packet memory. Descriptor N
 *   always uses slot N. Its address is written once, at the start.
 *
 * Structure
 *   CTRL   Everything but the data path is a list of register operations in
 *          memory (struct entry) that one PIO transaction list, vm_list,
 *          carries out: probe, start, stop, PHY, filter. One operation runs
 *          at a time. ctrl_next() picks the next one.
 *   TX, RX The flows of the data path. Each has its own control block and
 *          handles one descriptor after the other. A flow ends by itself soon
 *          after rd->up is FALSE. CTRL waits for that before it touches the
 *          rings.
 *
 *   The MAC keeps looking at the descriptor it waits for, so there is no
 *   doorbell and a ring that ran dry needs nothing else. Its place in both
 *   rings goes back to the beginning when RXEN and TXEN are set again.
 *
 *   The PHY's interrupt, which boards wire differently, is not used. A tick
 *   polls the PHY.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_nic.h>

#include "ethoc_hw.h"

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

#define MAX_RING	32		/* descriptors to send, and to receive */
#define N_TX_CBS	32
#define PAGE		4096
#define DMA_SLOT	2048
#define N_PAGES		(2 * MAX_RING * DMA_SLOT / PAGE)
#define RAM_SLOT	1536		/* in a packet memory, which is small */

#define MIN_FRAME	14
#define PAD_FRAME	60		/* without checksum */
#define MAX_FRAME	1514
#define FCS		4
#define MAX_RX		1522		/* with a VLAN tag and checksum */
/* The MAC cuts off what is longer than this. QEMU's does not mark such a
 * frame, and it writes up to 3 bytes more, so the limit is above MAX_RX and
 * those bytes still fit in a slot. */
#define MAX_FL		(MAX_RX + 2)

#define EVENT_CBS	4
#define TICK_MS		500
#define STALLED		4		/* ticks without a frame sent */
#define NO_PHY		0xff

#define INT_USED	(INT_TXB | INT_TXE | INT_RXB | INT_RXE | INT_BUSY)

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
/* the register whose offset is in ra */
#define INR(rd, ra)	{ UDI_PIO_IN_IND + (rd), B4, (ra) }
#define OUTR(rs, ra)	{ UDI_PIO_OUT_IND + (rs), B4, (ra) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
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

#define MAX_ENTRIES	240	/* a start needs 4 for each MAX_RING, and 60 */
/* the first entry of the memory holds the position and the poll count */
#define VM_SIZE		(sizeof (struct entry) * (1 + MAX_ENTRIES))
typedef char vm_fits[VM_SIZE <= 4000 ? 1 : -1];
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
	OUTR(R2, R1), BR(8),
	LABEL(2),
	INR(R2, R1), STM(R6, R2), BR(8),
	LABEL(3),
	IMM(R6, 4), LDM(R6, R5),
	LABEL(4),
	INR(R4, R1),
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(4),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL)
};

/* What a flow does with descriptors: write to one, then read one. An offset
 * of 0 leaves out that part. */
struct bd_access {
	udi_ubit32_t	give_at, give, look_at, seen;
};
static udi_pio_trans_t bd_list[] = {
	IMM(R6, 0), LDM(R6, R0),
	IMM(R6, 4), LDM(R6, R1),
	SKIPZ(R0), OUTR(R1, R0),
	IMM(R6, 8), LDM(R6, R0),
	SKIPNZ(R0), ENDI(0),
	INR(R1, R0),
	IMM(R6, 12), STM(R6, R1),
	ENDI(0)
};

/* A frame between memory and packet memory. */
struct copy {
	udi_ubit32_t	at, words;
	udi_ubit32_t	data[RAM_SLOT / 4];
};
#define L_OUT		0
#define L_IN		1
#define COPY(op)	{ (op), B4, \
			  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R0, 1, R1, 1, R2) }
static udi_pio_trans_t copy_list[] = {
	IMM(R0, 0), LDM(R0, R1), IMM(R0, 4), LDM(R0, R2), IMM(R0, 8),
	COPY(UDI_PIO_REP_OUT_IND), ENDI(0),
	LABEL(L_IN),
	IMM(R0, 0), LDM(R0, R1), IMM(R0, 4), LDM(R0, R2), IMM(R0, 8),
	COPY(UDI_PIO_REP_IN_IND), ENDI(0)
};

/*
 * Interrupt preprocessing. Label 0 arms and touches nothing. The others
 * acknowledge what is there and return it. INT_SOURCE also shows events that
 * are switched off, which must not be claimed on a shared line.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), BR(9),
	LABEL(1), LABEL(2), LABEL(3),
	IN4(R0, R_INT_SOURCE), IN4(R1, R_INT_MASK),
	{ UDI_PIO_AND + R0, B4, R1 }, { UDI_PIO_AND_IMM + R0, B4, INT_ALL },
	SKIPNZ(R0), BR(8),
	OUT4(R0, R_INT_SOURCE),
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
	udi_boolean_t	have_constraints, have_path, tick_on, attached;
	udi_boolean_t	probed;			/* the registers answer */
	udi_buf_path_t	path;
	udi_pio_handle_t regs, bds, ram, intr_regs;
	udi_channel_t	intr_channel;
	udi_ubit8_t	n_event_cbs, step, n_pages;
	page_t		page[N_PAGES];
	udi_ubit8_t	attr[64];

	/* control blocks */
	udi_cb_t	*ctrl_gcb, *tx_gcb, *rx_gcb, *status_gcb, *tick_gcb;

	/* what the node says */
	udi_boolean_t	big;
	udi_ubit32_t	reg_size, clock_hz, base;
	udi_ubit32_t	ram_size, ram_bus;	/* packet memory, 0: none */
	udi_boolean_t	ram_known;
	udi_ubit8_t	phy, phy_last;
	udi_boolean_t	phy_1000;
	udi_ubit8_t	mac[6], factory_mac[6];

	/* CTRL */
	struct entry	*vm;
	udi_ubit16_t	n;
	udi_ubit16_t	polls;			/* ms left */
	udi_ubit16_t	got[8];			/* entries that read */
	udi_ubit8_t	cop, cstep, req;
	udi_boolean_t	running;		/* started and not stopped */
	udi_boolean_t	want_stop, phy_set_up, failed;
	udi_ubit32_t	mbps;
	udi_boolean_t	full;			/* the MAC is set to */
	udi_boolean_t	promisc, allmulti;
	udi_ubit32_t	hash[2];

	/* NIC */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_nic_cb_t	*enable_cb;		/* waits for its start */
	udi_nic_cb_t	*start_cb;		/* the start that runs is for it */
	udi_nic_cb_t	*unbind_cb;
	udi_boolean_t	bound, enabled;
	udi_boolean_t	up;			/* the data path may run */
	udi_boolean_t	link, link_told, telling;

	/* transmit */
	udi_nic_tx_cb_t	*tx_free;
	udi_nic_tx_cb_t	*tx_head, *tx_tail;	/* not on the ring yet */
	udi_nic_tx_cb_t	*tx_cb[MAX_RING];
	struct bd_access *tx_bd;
	struct copy	*tx_copy;		/* only with packet memory */
	udi_ubit16_t	tx_len;
	udi_ubit8_t	n_tx, n_tx_cbs;
	udi_ubit8_t	tx_cons, tx_used;	/* the oldest, and how many */
	udi_ubit8_t	tx_seen, stalled;
	udi_boolean_t	tx_busy, tx_again, tx_check;

	/* receive */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	struct bd_access *rx_bd;
	struct copy	*rx_copy;
	udi_ubit16_t	rx_len;
	udi_ubit8_t	n_rx;
	udi_ubit8_t	rx_next;		/* descriptor to look at */
	udi_ubit8_t	rx_seen;		/* in this pass */
	udi_boolean_t	rx_busy, rx_again;

	udi_ubit32_t	tx_packets, rx_packets, tx_errors, rx_errors;
	udi_ubit32_t	tx_discards, collisions, overruns, resets, n_intr;
} rdata_t;

/* What udi_mem_alloc and a region may always have. */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];

static void ctrl_next(rdata_t *rd);
static void ctrl_step(rdata_t *rd, udi_status_t st);
static void tx_start(rdata_t *rd);
static void tx_step(rdata_t *rd);
static void rx_start(rdata_t *rd);
static void rx_look(rdata_t *rd);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);
static void bind_intr(rdata_t *rd);
static void leave_bus(rdata_t *rd);

/* ---- slots -------------------------------------------------------------------------- */

/* Slots 0 to n_tx - 1 send, the next n_rx receive, like the descriptors. */
#define RX_SLOT(rd, i)	((rd)->n_tx + (i))
#define SLOT_PAGE(rd, s) (&(rd)->page[(s) / 2])
#define SLOT_OFF(s)	((udi_ubit32_t)((s) % 2) * DMA_SLOT)

static udi_ubit32_t
slot_bus(rdata_t *rd, unsigned int s)
{
	if (rd->ram_size != 0)
		return rd->ram_bus + s * RAM_SLOT;
	return SLOT_PAGE(rd, s)->bus + SLOT_OFF(s);
}

/* An empty receive descriptor, and one that sends len bytes. */
static udi_ubit32_t
rx_flags(rdata_t *rd, unsigned int i)
{
	return BD_OWN | BD_IRQ | (i + 1U == rd->n_rx ? BD_WRAP : 0);
}

static udi_ubit32_t
tx_flags(rdata_t *rd, unsigned int i, udi_ubit32_t len)
{
	return BD_LEN(len) | BD_OWN | BD_IRQ | BD_TX_CRC |
		(i + 1U == rd->n_tx ? BD_WRAP : 0);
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

/* A management frame takes 26 us at 2.5 MHz, and 1.6 ms with the largest
 * divisor from a clock of 10 MHz. */
static void
op_mdio(rdata_t *rd, udi_ubit32_t command)
{
	op_write(rd, R_MIICOMMAND, command);
	op_poll(rd, R_MIISTATUS, MIISTAT_BUSY, 0);
	op_write(rd, R_MIICOMMAND, 0);
}

static void
op_phy_write(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	op_write(rd, R_MIIADDRESS, MIIADDR(rd->phy, reg));
	op_write(rd, R_MIITX_DATA, v);
	op_mdio(rd, MIICMD_WRITE);
}

static udi_ubit16_t
op_phy_read(rdata_t *rd, udi_ubit32_t reg)
{
	op_write(rd, R_MIIADDRESS, MIIADDR(rd->phy, reg));
	op_mdio(rd, MIICMD_READ);
	return op_read(rd, R_MIIRX_DATA);
}

/* Off: no interrupt, no DMA, no event left. There is no bit that tells the end
 * of a frame that has begun. At 10 Mbit/s it takes 1.3 ms at most. */
static void
op_quiet(rdata_t *rd)
{
	op_write(rd, R_INT_MASK, 0);
	op_write(rd, R_MODER, MODER_CRCEN | MODER_PAD);
	op_wait(rd, 2);
	op_write(rd, R_INT_SOURCE, INT_ALL);
}

/* The divisor of the management clock, which may have 2.5 MHz. */
static udi_ubit32_t
miimoder(rdata_t *rd)
{
	udi_ubit32_t div = (rd->clock_hz / 2 + 2499999UL) / 2500000UL * 2;

	if (rd->clock_hz == 0 || div > 254)
		return 254;
	return div < 2 ? 2 : div;
}

static udi_ubit32_t
moder(rdata_t *rd)
{
	return MODER_RXEN | MODER_TXEN | MODER_CRCEN | MODER_PAD |
		(rd->full ? MODER_FULLD : 0) | (rd->promisc ? MODER_PRO : 0);
}

static void
op_filter(rdata_t *rd)
{
	op_write(rd, R_HASH0, rd->allmulti ? 0xffffffffUL : rd->hash[0]);
	op_write(rd, R_HASH1, rd->allmulti ? 0xffffffffUL : rd->hash[1]);
	op_write(rd, R_MODER, moder(rd));
}

static void
op_address(rdata_t *rd, const udi_ubit8_t *m)
{
	op_write(rd, R_MAC_ADDR0, (udi_ubit32_t)m[2] << 24 |
		 (udi_ubit32_t)m[3] << 16 | (udi_ubit32_t)m[4] << 8 | m[5]);
	op_write(rd, R_MAC_ADDR1, (udi_ubit32_t)m[0] << 8 | m[1]);
}

/* All registers are written: the reset bit that some versions have is not in
 * the specification. */
static void
op_start(rdata_t *rd)
{
	unsigned int i;

	op_write(rd, R_IPGT, rd->full ? IPGT_FULL : IPGT_HALF);
	op_write(rd, R_IPGR1, IPGR1_USUAL);
	op_write(rd, R_IPGR2, IPGR2_USUAL);
	op_write(rd, R_PACKETLEN, (udi_ubit32_t)(PAD_FRAME + FCS) << 16 | MAX_FL);
	op_write(rd, R_COLLCONF, COLLCONF_USUAL);
	op_write(rd, R_CTRLMODER, 0);
	op_write(rd, R_TX_BD_NUM, rd->n_tx);
	op_address(rd, rd->mac);
	for (i = 0; i < rd->n_tx; i++) {
		op_write(rd, R_BD(i), 0);
		op_write(rd, R_BD(i) + 4, slot_bus(rd, i));
	}
	for (i = 0; i < rd->n_rx; i++) {
		op_write(rd, R_BD(RX_SLOT(rd, i)) + 4,
			 slot_bus(rd, RX_SLOT(rd, i)));
		op_write(rd, R_BD(RX_SLOT(rd, i)), rx_flags(rd, i));
	}
	op_filter(rd);			/* this switches it on */
	op_write(rd, R_INT_MASK, INT_USED);
}

/* Offer 10 and 100 Mbit/s. The PHY is not reset: that would undo what
 * firmware set for the board. */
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
	(void)op_phy_read(rd, MII_BMSR);
	rd->got[0] = op_phy_read(rd, MII_BMSR);
	rd->got[1] = op_phy_read(rd, MII_BMCR);
	rd->got[2] = op_phy_read(rd, MII_ANAR);
	rd->got[3] = op_phy_read(rd, MII_ANLPAR);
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
 * is set if there is no negotiation. TRUE if the MAC has to change to the
 * other duplex mode, which it can do only while it is off. It follows the
 * PHY's clock and needs not know the speed.
 */
static udi_boolean_t
link_eval(rdata_t *rd)
{
	udi_ubit32_t bmsr = value(rd, 0) & 0xffff;
	udi_ubit32_t bmcr = value(rd, 1) & 0xffff;
	udi_ubit32_t both = value(rd, 2) & value(rd, 3);
	udi_ubit32_t mbps = 10;
	udi_boolean_t up, full, changed;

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
		udi_debug_printf("udi_ethoc: link %s\n", !up ? "down" :
				 mbps == 100 ? full ? "100 Mbit/s full duplex" :
				 "100 Mbit/s half duplex" : full ?
				 "10 Mbit/s full duplex" : "10 Mbit/s half duplex");
	rd->link = up;
	if (!up)
		return FALSE;
	changed = full != rd->full;
	rd->mbps = mbps;
	rd->full = full;
	return changed;
}

/* ---- CTRL: probe -------------------------------------------------------------------------- */

static void
phy_try(rdata_t *rd)
{
	op_begin(rd);
	rd->got[0] = op_phy_read(rd, MII_PHYID1);
	rd->got[1] = op_phy_read(rd, MII_BMSR);
	op_run(rd);
}

static udi_boolean_t
good_address(const udi_ubit8_t *m)
{
	return !(m[0] & 1) && (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) != 0;
}

/* The node's address, or what firmware left in the MAC, or a local one. */
static void
choose_address(rdata_t *rd, udi_ubit32_t lo, udi_ubit32_t hi)
{
	udi_ubit8_t *m = rd->mac;

	if (!good_address(m)) {
		m[0] = (udi_ubit8_t)(hi >> 8);
		m[1] = (udi_ubit8_t)hi;
		m[2] = (udi_ubit8_t)(lo >> 24);
		m[3] = (udi_ubit8_t)(lo >> 16);
		m[4] = (udi_ubit8_t)(lo >> 8);
		m[5] = (udi_ubit8_t)lo;
	}
	if (!good_address(m)) {
		m[0] = 0x02;
		m[1] = 0x0c;
		m[2] = (udi_ubit8_t)(rd->base >> 24);
		m[3] = (udi_ubit8_t)(rd->base >> 16);
		m[4] = (udi_ubit8_t)(rd->base >> 8);
		m[5] = 0x01;
		udi_debug_printf("udi_ethoc: neither node nor firmware set an "
				 "address\n");
	}
	udi_memcpy(rd->factory_mac, m, 6);
	udi_debug_printf("udi_ethoc: %02x:%02x:%02x:%02x:%02x:%02x, %d and %d "
			 "buffers in %s memory\n", m[0], m[1], m[2], m[3], m[4],
			 m[5], (int)rd->n_tx, (int)rd->n_rx,
			 rd->ram_size != 0 ? "packet" : "DMA");
}

/* The MAC has no register that identifies it. Three that keep what is written
 * have to do. */
#define TRY_LEN		0x00400123UL
#define TRY_HASH0	0x5aa51234UL
#define TRY_HASH1	0xa55aedcbUL

static void
probe_step(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t id;

	if (rd->cstep == 0) {
		rd->cstep = 1;
		op_begin(rd);
		rd->got[0] = op_read(rd, R_MAC_ADDR0);
		rd->got[1] = op_read(rd, R_MAC_ADDR1);
		op_quiet(rd);
		op_write(rd, R_PACKETLEN, TRY_LEN);
		op_write(rd, R_HASH0, TRY_HASH0);
		op_write(rd, R_HASH1, TRY_HASH1);
		op_write(rd, R_MIIMODER, miimoder(rd));
		rd->got[2] = op_read(rd, R_PACKETLEN);
		rd->got[3] = op_read(rd, R_HASH0);
		rd->got[4] = op_read(rd, R_HASH1);
		op_run(rd);
		return;
	}
	if (rd->cstep == 1) {
		if (st != UDI_OK || value(rd, 2) != TRY_LEN ||
		    value(rd, 3) != TRY_HASH0 || value(rd, 4) != TRY_HASH1) {
			rd->cop = C_IDLE;
			bind_fail(rd, "no such MAC there",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->cstep = 2;
		rd->probed = TRUE;
		choose_address(rd, value(rd, 0), value(rd, 1));
		phy_try(rd);
		return;
	}
	id = value(rd, 0) & 0xffff;
	if (st == UDI_OK && id != 0 && id != 0xffff) {
		rd->phy_1000 = (value(rd, 1) & BMSR_ESTATEN) != 0;
		udi_debug_printf("udi_ethoc: PHY %d\n", (int)rd->phy);
	} else if (st == UDI_OK && rd->phy < rd->phy_last) {
		rd->phy++;
		phy_try(rd);
		return;
	} else {
		rd->phy = NO_PHY;
		udi_debug_printf("udi_ethoc: no PHY, so the link stays down\n");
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

	for (; rd->tx_used != 0; rd->tx_used--) {
		cb = rd->tx_cb[rd->tx_cons];
		rd->tx_cb[rd->tx_cons] = NULL;
		rd->tx_cons = (udi_ubit8_t)((rd->tx_cons + 1) % rd->n_tx);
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

/* Also the way out of an error and to the other duplex mode. */
static void
start_step(rdata_t *rd, udi_status_t st)
{
	udi_nic_cb_t *cb = rd->start_cb;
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
		tx_flush(rd, FALSE);
		rd->tx_cons = rd->tx_seen = rd->stalled = 0;
		rd->rx_next = 0;
		op_begin(rd);
		op_start(rd);
		if (rd->phy != NO_PHY) {
			if (!rd->phy_set_up)
				op_phy_setup(rd);
			op_phy_status(rd);
		}
		rd->running = TRUE;
		op_run(rd);
		return;
	}
	rd->cop = C_IDLE;
	if (st != UDI_OK) {
		if (!rd->failed)
			udi_debug_printf("udi_ethoc: start failed\n");
		rd->want_stop = TRUE;	/* tick() tries again */
	} else {
		rd->phy_set_up = TRUE;
		if (rd->phy == NO_PHY)
			rd->link = FALSE;
		else if (link_eval(rd))
			rd->req |= REQ_RESET;
	}
	rd->failed = st != UDI_OK;
	rd->start_cb = NULL;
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
		if (rd->cop == C_QUIT)		/* for the next bind */
			op_address(rd, rd->factory_mac);
		op_run(rd);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("udi_ethoc: no answer to the stop\n");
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
		if (rd->tx_busy || rd->rx_busy)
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
		rd->start_cb = rd->enable_cb;
		rd->enable_cb = NULL;
		ctrl_start(rd, C_START);
	} else if (!rd->enabled) {
		rd->req = 0;
	} else if (rd->req & REQ_RESET) {
		rd->req = 0;
		ctrl_start(rd, C_START);
	} else if (rd->req & REQ_FILTER) {
		rd->req &= ~REQ_FILTER;
		if (rd->running)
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

static void
tx_given(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	tx_step(gcb->context);
}

/* The frame is in its slot, the newest one in use. */
static void
tx_give(rdata_t *rd)
{
	unsigned int i = (rd->tx_cons + rd->tx_used - 1U) % rd->n_tx;

	if (!rd->up) {			/* tx_flush() takes it back */
		tx_step(rd);
		return;
	}
	rd->tx_bd->give_at = R_BD(i);
	rd->tx_bd->give = tx_flags(rd, i, rd->tx_len);
	rd->tx_bd->look_at = 0;
	udi_pio_trans(tx_given, rd->tx_gcb, rd->bds, 0, NULL, rd->tx_bd);
}

static void
tx_copied(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *cb;
	unsigned int i;

	(void)buf;
	(void)result;
	if (st != UDI_OK && rd->up) {
		/* The slot has something else in it. Do not send that. */
		rd->tx_used--;
		i = (rd->tx_cons + rd->tx_used) % rd->n_tx;
		cb = rd->tx_cb[i];
		rd->tx_cb[i] = NULL;
		rd->tx_errors++;
		udi_nsr_tx_rdy(cb);
		tx_step(rd);
		return;
	}
	tx_give(rd);
}

static void
tx_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	udi_dma_mem_barrier(rd->page[0].dmah);
	tx_give(rd);
}

/* Copy the frame to the next slot. There is one. */
static void
tx_put(rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	udi_size_t len = cb->tx_buf->buf_size;
	unsigned int i = (rd->tx_cons + rd->tx_used) % rd->n_tx;
	udi_ubit8_t *p;

	rd->tx_cb[i] = cb;
	rd->tx_used++;
	p = rd->ram_size != 0 ? (udi_ubit8_t *)rd->tx_copy->data :
		SLOT_PAGE(rd, i)->va + SLOT_OFF(i);
	udi_buf_read(cb->tx_buf, 0, len, p);
	/* The MAC can pad, too, but counts the checksum. QEMU's model does not
	 * and would make it 64 bytes. */
	if (len < PAD_FRAME) {
		udi_memset(p + len, 0, PAD_FRAME - len);
		len = PAD_FRAME;
	}
	rd->tx_len = (udi_ubit16_t)len;
	if (rd->ram_size != 0) {
		rd->tx_copy->at = i * RAM_SLOT;
		rd->tx_copy->words = (udi_ubit32_t)(len + 3) / 4;
		udi_pio_trans(tx_copied, rd->tx_gcb, rd->ram, L_OUT, NULL,
			      rd->tx_copy);
		return;
	}
	udi_dma_sync(tx_synced, rd->tx_gcb, SLOT_PAGE(rd, i)->dmah, SLOT_OFF(i),
		     DMA_SLOT, UDI_DMA_OUT);
}

/* The oldest descriptor in use has been read. */
static void
tx_looked(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t flags = rd->tx_bd->seen;
	udi_nic_tx_cb_t *cb;

	(void)buf;
	(void)result;
	if (st == UDI_OK && !(flags & BD_OWN) && rd->up) {
		cb = rd->tx_cb[rd->tx_cons];
		rd->tx_cb[rd->tx_cons] = NULL;
		rd->tx_cons = (udi_ubit8_t)((rd->tx_cons + 1) % rd->n_tx);
		rd->tx_used--;
		if (flags & BD_TX_ERRORS)
			rd->tx_errors++;
		else
			rd->tx_packets++;
		rd->collisions += BD_TX_RETRIES(flags);
		rd->tx_check = TRUE;
		udi_nsr_tx_rdy(cb);		/* up implies enabled */
	}
	tx_step(rd);
}

/* Take back a frame that was sent if tx_check asks to look for one, or else
 * send one that waits, or else end. */
static void
tx_step(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb;
	udi_size_t len;

	if (rd->up && rd->tx_check && rd->tx_used != 0) {
		rd->tx_check = FALSE;
		rd->tx_bd->give_at = 0;
		rd->tx_bd->look_at = R_BD(rd->tx_cons);
		udi_pio_trans(tx_looked, rd->tx_gcb, rd->bds, 0, NULL,
			      rd->tx_bd);
		return;
	}
	while (rd->up && rd->link && rd->tx_used < rd->n_tx &&
	       (cb = rd->tx_head) != NULL) {
		rd->tx_head = cb->chain;
		if (rd->tx_head == NULL)
			rd->tx_tail = NULL;
		cb->chain = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (len >= MIN_FRAME && len <= MAX_FRAME) {
			tx_put(rd, cb);
			return;
		}
		rd->tx_discards++;
		udi_nsr_tx_rdy(cb);
	}
	rd->tx_busy = FALSE;
	if (rd->tx_again)
		tx_start(rd);
	ctrl_next(rd);
}

static void
tx_start(rdata_t *rd)
{
	if (rd->tx_busy) {
		rd->tx_again = TRUE;
		return;
	}
	rd->tx_again = FALSE;
	if (!rd->up)
		return;
	rd->tx_busy = TRUE;
	tx_step(rd);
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

/* The descriptor goes back to the MAC in the transaction that reads the next. */
static void
rx_next(rdata_t *rd)
{
	rd->rx_bd->give_at = R_BD(RX_SLOT(rd, rd->rx_next));
	rd->rx_bd->give = rx_flags(rd, rd->rx_next);
	rd->rx_next = (udi_ubit8_t)((rd->rx_next + 1) % rd->n_rx);
	rd->rx_seen++;
	rx_look(rd);
}

static void
rx_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	unsigned int s = RX_SLOT(rd, rd->rx_next);
	const udi_ubit8_t *p = rd->ram_size != 0 ?
		(const udi_ubit8_t *)rd->rx_copy->data :
		SLOT_PAGE(rd, s)->va + SLOT_OFF(s);

	cb->rx_buf = buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = !(p[0] & 1) ? UDI_NIC_RX_EXACT :
		(p[0] & p[1] & p[2] & p[3] & p[4] & p[5]) == 0xff ?
		UDI_NIC_RX_BROADCAST : UDI_NIC_RX_HASH;
	if (rd->unbind_cb != NULL) {
		udi_buf_free(buf);
		udi_cb_free(gcb);
	} else {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	}
	rx_next(rd);
}

/* The frame can be read at p. Hand it to the client. */
static void
rx_deliver(rdata_t *rd, const void *p)
{
	udi_nic_rx_cb_t *cb = rd->rx_head;

	rd->rx_head = cb->chain;
	if (rd->rx_head == NULL)
		rd->rx_tail = NULL;
	cb->chain = NULL;
	udi_buf_write(rx_written, UDI_GCB(cb), p, rd->rx_len, cb->rx_buf, 0,
		      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0, rd->path);
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {		/* what is there is no frame */
		rd->rx_errors++;
		rx_next(rd);
		return;
	}
	rx_deliver(rd, rd->rx_copy->data);
}

static void
rx_synced(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	unsigned int s = RX_SLOT(rd, rd->rx_next);

	rx_deliver(rd, SLOT_PAGE(rd, s)->va + SLOT_OFF(s));
}

static void
rx_looked(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t flags = rd->rx_bd->seen, len = flags >> 16;
	unsigned int s = RX_SLOT(rd, rd->rx_next);

	(void)buf;
	(void)result;
	if (st != UDI_OK || !rd->up || (flags & BD_OWN)) {
		rx_ended(rd);
		return;
	}
	if (rd->rx_seen >= rd->n_rx) {		/* let others run */
		rd->rx_again = TRUE;
		rx_ended(rd);
		return;
	}
	if ((flags & BD_RX_ERRORS) || len < MIN_FRAME + FCS || len > MAX_RX) {
		rd->rx_errors++;
		rx_next(rd);
		return;
	}
	if (rd->rx_head == NULL) {		/* nd_rx_rdy() goes on */
		rx_ended(rd);
		return;
	}
	rd->rx_len = (udi_ubit16_t)(len - FCS);
	if (rd->ram_size != 0) {
		rd->rx_copy->at = s * RAM_SLOT;
		rd->rx_copy->words = (rd->rx_len + 3U) / 4;
		udi_pio_trans(rx_copied, gcb, rd->ram, L_IN, NULL, rd->rx_copy);
		return;
	}
	udi_dma_mem_barrier(SLOT_PAGE(rd, s)->dmah);
	udi_dma_sync(rx_synced, gcb, SLOT_PAGE(rd, s)->dmah, SLOT_OFF(s),
		     DMA_SLOT, UDI_DMA_IN);
}

static void
rx_look(rdata_t *rd)
{
	rd->rx_bd->look_at = R_BD(RX_SLOT(rd, rd->rx_next));
	udi_pio_trans(rx_looked, rd->rx_gcb, rd->bds, 0, NULL, rd->rx_bd);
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
	rd->rx_bd->give_at = 0;
	rx_look(rd);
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

/* The events are acknowledged and the descriptors not read yet, so a frame that
 * ends now is either seen or interrupts again. An interrupt that finds no
 * control block is lost, so each event looks at both rings. */
static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t events = cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
	if (events & INT_BUSY)
		rd->overruns++;
	if (!rd->up)
		return;
	rd->tx_check = TRUE;
	rx_start(rd);
	tx_start(rd);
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
	if (rd->tx_used == 0 || rd->tx_cons != rd->tx_seen || !rd->link)
		rd->stalled = 0;
	else if (++rd->stalled >= STALLED) {
		udi_debug_printf("udi_ethoc: nothing is sent, starting again\n");
		rd->stalled = 0;
		request(rd, REQ_RESET);
		return;
	}
	rd->tx_seen = rd->tx_cons;
	rd->tx_check = TRUE;
	rx_start(rd);
	tx_start(rd);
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
	rd->enable_cb = NULL;
	if (cb == NULL && rd->unbind_cb != NULL) {
		cb = rd->start_cb;
		rd->start_cb = NULL;
	}
	if (cb != NULL)
		udi_nsr_enable_ack(cb, st);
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

/* The bin of a group address: the upper 6 bits of its CRC-32, sent bit first
 * and not reflected. */
static udi_ubit32_t
hash(const udi_ubit8_t *a)
{
	udi_ubit32_t crc = 0xffffffffUL, bit;
	int i, b;

	for (i = 0; i < 6; i++)
		for (b = 0; b < 8; b++) {
			bit = (crc >> 31 ^ a[i] >> b) & 1;
			crc = (crc << 1 & 0xffffffffUL) ^ (bit ? 0x04c11db7UL : 0);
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
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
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
		udi_memset(a, 0, 6);
		if (len >= 6)
			udi_buf_read(cb->data_buf, 0, 6, a);
		if (good_address(a))
			udi_memcpy(rd->mac, a, 6);
		else
			st = UDI_STAT_NOT_UNDERSTOOD;
		what = REQ_RESET;
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(ctrl_mac_written, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->factory_mac, 6, cb->data_buf, 0, len,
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
	cb->rx_discards = 0;
	cb->tx_underrun = 0;
	cb->rx_overrun = rd->overruns;
	cb->collisions = rd->collisions;
	if (reset_statistics)
		rd->tx_packets = rd->rx_packets = rd->tx_errors =
			rd->rx_errors = rd->tx_discards = rd->collisions =
			rd->overruns = 0;
	udi_nsr_info_ack(cb);
}

/* ---- bind, in the order of the functions ------------------------------------------------------------------- */

/* The management agent unbinds next, which releases everything. */
static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("udi_ethoc: bind failed: %s\n", why);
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
	rd->regs = rd->bds = rd->ram = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->mbps = 100;
	rd->full = TRUE;
	rd->phy_last = 31;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	page_t *p = &rd->page[rd->n_pages];

	(void)gap;
	(void)must_swap;
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->va = mem;
	p->dmah = h;
	rd->n_pages++;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < PAGE) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (rd->n_pages < N_PAGES) {
		udi_dma_mem_alloc(got_page, gcb, rd->constraints,
				  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_NEVERSWAP,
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
			  UDI_DMA_IN | UDI_DMA_OUT | UDI_DMA_NEVERSWAP, 1, PAGE,
			  0);
}

static void
got_rx_copy(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->rx_copy = mem;
	ctrl_start(rd, C_PROBE);
}

static void
got_tx_copy(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->tx_copy = mem;
	udi_mem_alloc(got_rx_copy, gcb, sizeof (struct copy), UDI_MEM_MOVABLE);
}

static void
ram_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->ram = h;
	udi_mem_alloc(got_tx_copy, gcb, sizeof (struct copy), UDI_MEM_MOVABLE);
}

/* The order in which a word has the same bytes in the processor's memory. */
static udi_ubit8_t
own_order(void)
{
	udi_ubit32_t one = 1;

	return *(udi_ubit8_t *)&one ? UDI_PIO_LITTLE_ENDIAN : UDI_PIO_BIG_ENDIAN;
}

/* Room for the frames, in one memory or the other. */
static void
bds_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 6 }
	};
	rdata_t *rd = gcb->context;
	udi_ubit32_t n;

	rd->bds = h;
	if (rd->ram_size == 0) {
		rd->n_tx = rd->n_rx = MAX_RING;
		udi_dma_constraints_attr_set(got_constraints, gcb,
					     rd->constraints, attrs,
					     NELEM(attrs), 0);
		return;
	}
	/* Frames come whether there is room or not, so more of it receives. */
	n = rd->ram_size / RAM_SLOT;
	if (n > 2 * MAX_RING)
		n = 2 * MAX_RING;
	rd->n_tx = (udi_ubit8_t)(n * 2 / 5);
	rd->n_rx = (udi_ubit8_t)(n - rd->n_tx);
	if (rd->n_rx > MAX_RING)
		rd->n_rx = MAX_RING;
	udi_pio_map(ram_mapped, gcb, 1, 0, n * RAM_SLOT, copy_list,
		    NELEM(copy_list), (udi_ubit16_t)
		    (UDI_PIO_STRICTORDER | own_order()), 0, 0);
}

static udi_ubit16_t
pio_order(rdata_t *rd)
{
	return (udi_ubit16_t)(UDI_PIO_STRICTORDER | (rd->big ?
			      UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_pio_map(bds_mapped, gcb, 0, 0, R_END, bd_list, NELEM(bd_list),
		    pio_order(rd), 0, 0);
}

/* The attributes of the node. The last two are this driver's own
 * (PROVENANCE.md). */
static const char *const attr_names[] = {
	"plat_reg0_size", "plat_reg0_base", "plat_reg1_size", "plat_reg1_base",
	"plat_big_endian", "plat_clock_frequency", "ethoc_mac_address",
	"ethoc_phy_addr"
};

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_boolean_t bytes = type == UDI_ATTR_ARRAY8;
	udi_ubit32_t v = number || (bytes && len == 8) ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->step) {
	case 0:	rd->reg_size = v; break;
	case 1:	rd->base = v; break;
	case 2:	rd->ram_size = v; break;
	case 3:
		rd->ram_known = bytes && len == 8 &&
			UDI_ATTR32_GET(rd->attr + 4) == 0;
		rd->ram_bus = v;
		break;
	case 4:	rd->big = type == UDI_ATTR_BOOLEAN && len == 1 && rd->attr[0];
		break;
	case 5:	rd->clock_hz = v; break;
	case 6:
		if (bytes && len == 6)
			udi_memcpy(rd->mac, rd->attr, 6);
		break;
	default:
		if (number && v < 32)
			rd->phy = rd->phy_last = (udi_ubit8_t)v;
		break;
	}
	if (++rd->step < NELEM(attr_names)) {
		udi_instance_attr_get(got_attr, gcb, attr_names[rd->step], 0,
				      rd->attr, sizeof (rd->attr));
		return;
	}
	if (rd->reg_size < R_END) {
		bind_fail(rd, "registers missing", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->ram_size != 0 &&
	    (!rd->ram_known || rd->ram_size < 3 * RAM_SLOT)) {
		bind_fail(rd, "packet memory too small or its address unknown",
			  UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, R_END, vm_list, NELEM(vm_list),
		    pio_order(rd), 0, 0);
}

static void
got_rx_bd(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->rx_bd = mem;
	rd->step = 0;
	udi_instance_attr_get(got_attr, gcb, attr_names[0], 0, rd->attr,
			      sizeof (rd->attr));
}

static void
got_tx_bd(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->tx_bd = mem;
	udi_mem_alloc(got_rx_bd, gcb, sizeof (struct bd_access),
		      UDI_MEM_MOVABLE);
}

static void
got_vm(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->vm = mem;
	udi_mem_alloc(got_tx_bd, gcb, sizeof (struct bd_access),
		      UDI_MEM_MOVABLE);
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
	case 3:	return &rd->status_gcb;
	case 4:	return &rd->tick_gcb;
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

/* The probe has passed. */

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
	a->preprocessing_handle = rd->intr_regs;	/* the bus's from here on */
	rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach, gcb, CB_INTR_ATTACH, gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
bind_intr(rdata_t *rd)
{
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, R_END, intr_list,
		    NELEM(intr_list), pio_order(rd), 0, 0);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_time_t t;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT,
			     rd->intr_channel);
		return;
	}
	t.seconds = 0;
	t.nanoseconds = TICK_MS * 1000000UL;
	udi_timer_start_repeating(tick, rd->tick_gcb, t);
	rd->tick_on = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK)
		rd->intr_regs = cb->preprocessing_handle;	/* still ours */
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->attached = TRUE;
	rd->n_event_cbs = 0;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT,
		     rd->intr_channel);
}

/* ---- unbind ---------------------------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = rd;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/* The hardware is quiet. Detach the interrupt, then unbind. */
static void
leave_bus(rdata_t *rd)
{
	if (rd->tick_on) {
		udi_timer_cancel(rd->tick_gcb);
		rd->tick_on = FALSE;
	}
	if (rd->attached)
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
	rd->attached = FALSE;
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
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->bds);
	udi_pio_unmap(rd->ram);
	udi_pio_unmap(rd->intr_regs);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_mem_free(rd->vm);
	udi_mem_free(rd->tx_bd);
	udi_mem_free(rd->rx_bd);
	udi_mem_free(rd->tx_copy);
	udi_mem_free(rd->rx_copy);
	for (i = 0; own_gcb(rd, i) != NULL; i++)
		if (*own_gcb(rd, i) != NULL)
			udi_cb_free(*own_gcb(rd, i));
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind_mgmt = NULL;
	udi_debug_printf("udi_ethoc: unbound, %u frames sent, %u received, %u "
			 "and %u errors\n", (unsigned)rd->tx_packets,
			 (unsigned)rd->rx_packets, (unsigned)rd->tx_errors,
			 (unsigned)rd->rx_errors);
	udi_debug_printf("udi_ethoc: %u interrupts, %u resets\n",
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
			id[i] = hex[rd->factory_mac[i / 2] >> (i % 2 ? 0 : 4) & 15];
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
