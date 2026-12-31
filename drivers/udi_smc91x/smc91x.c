/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_smc91x/smc91x.c -- UDI network driver for the SMSC LAN91C111, a
 * 10/100 Ethernet controller for a simple processor bus. PROVENANCE.md says
 * where the facts about the hardware come from. One region, strict C90.
 *
 * The hardware
 *   There is no DMA. The chip has memory for four packets, which received
 *   frames and frames to send share. A window of 16 bytes shows one of four
 *   banks of registers, and a data register gives access to a packet.
 *
 * Structure
 *   The bank, the packet number and the pointer into a packet are state that
 *   every access depends on. So the driver does one thing at a time (rd->op).
 *   next() picks it, whenever something has ended or a request has come:
 *
 *   C_...   Probe, start, stop, link and filter are lists of register
 *           operations in memory (struct entry) that one PIO transaction list,
 *           vm_list, carries out.
 *   D_...   The data path. Each step is one run of frame_list, which moves a
 *           whole frame, takes back a sent one or sets the interrupt mask.
 *
 *   The environment does not run two transaction lists at once. Only the
 *   interrupt preprocessing can come between two of them. It selects its bank,
 *   and so does every other list first. It switches all interrupts off,
 *   as the chip takes back the receive interrupt only when the frames are gone.
 *   When next() finds nothing else to do it switches them on again.
 *
 *   Frames that wait in the chip for a client that takes none could keep
 *   it from sending for ever. In that case the driver drops them.
 *
 *   The link comes from the PHY, or without one from a pin of the chip. A
 *   tick looks at it.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_nic.h>

#include "smc91x_hw.h"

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

/* ---- sizes ------------------------------------------------------------------- */

#define REGS		16
#define N_TX_CBS	8
#define RX_CBS_WANTED	8		/* the chip has room for four frames only */
#define MAX_IN_CHIP	2		/* one is sent, the next is ready behind it */

#define MIN_FRAME	14
#define PAD_FRAME	60		/* without checksum */
#define MAX_FRAME	1514
#define MAX_RX		1518		/* with a VLAN tag, without checksum */

#define EVENT_CBS	4
#define TICK_MS		500
#define STALLED		4		/* ticks without progress */
#define NO_PHY		0xff
#define PHY_READY_MS	50		/* after a reset */

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- PIO ------------------------------------------------------------------------ */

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
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define OR(rd, rs)	{ UDI_PIO_OR + (rd), B4, (rs) }
#define AND(rd, rs)	{ UDI_PIO_AND + (rd), B4, (rs) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NEG }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* a register of the bank that is selected */
#define IN2(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B2, REG_OFFSET(reg) }
#define OUT2(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B2, REG_OFFSET(reg) }
#define BANK(r, n)	IMM(r, n), OUT2(r, R_BANK)

/* An operation on a register. The names of its arguments are those of the
 * op_ functions below. */
struct entry {
	udi_ubit32_t	op, reg, a, b;
};
#define OP_END		0
#define OP_WRITE	1	/* reg = a */
#define OP_READ		2	/* a = reg */
#define OP_POLL		3	/* until (reg & a) == b */
#define OP_MDIO		4	/* management frame a, which reads if b is set */
#define OP_WAIT		5	/* a milliseconds */

#define MAX_ENTRIES	48	/* a start needs about 30 */
/* the first entry of the memory holds the position and the poll count */
#define VM_SIZE		(sizeof (struct entry) * (1 + MAX_ENTRIES))
#define POLL_READS	50	/* of a register before the driver sleeps 1 ms */
#define POLL_MS		20

/* how vm_list ends */
#define VM_DONE		0
#define VM_WAIT		1
#define VM_POLL		2

/*
 * R7 position, R6 memory address, R0 op, R1 register, R2 a, R3 b.
 *
 * A management frame is 32 ones and 32 bits, the highest first. The pins are
 * set while the clock is low. The PHY drives the last 18 bits of a frame that
 * reads, and changes them after a rising edge.
 */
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
	MOV(R4, R1), SHR(R4, 4), OUT2(R4, R_BANK), ANDI(R1, 15),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(1),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(2),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(3),
	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(5),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAIT),
	LABEL(1),
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(2),
	{ UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(3),
	IMM(R6, 4), LDM(R6, R5),
	LABEL(4),
	{ UDI_PIO_IN_IND + R4, B2, R1 }, AND(R4, R2),
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(4),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL),
	LABEL(5),
	IN2(R4, R_MGMT), ANDI(R4, 0xfff0),	/* clock low, MDO not driven */
	IMM(R5, 64),				/* bits to go */
	LABEL(6),
	MOV(R0, R4),
	MOV(R1, R5), ADDI(R1, MINUS(33)), SKIPNEG(R1), BR(9),
	SKIPNZ(R3), BR(10),
	MOV(R1, R5), ADDI(R1, MINUS(19)), SKIPNEG(R1), BR(10),
	OUT2(R0, R_MGMT), DELAY(1),		/* a bit from the PHY */
	IN2(R1, R_MGMT), SHR(R1, 1), ANDI(R1, 1),
	SHL(R2, 1), OR(R2, R1), BR(11),
	LABEL(9),
	ORI(R0, MGMT_MDOE | MGMT_MDO), OUT2(R0, R_MGMT), DELAY(1), BR(11),
	LABEL(10),
	MOV(R1, R2), SHR(R1, 31), SHL(R2, 1),
	OR(R0, R1), ORI(R0, MGMT_MDOE), OUT2(R0, R_MGMT), DELAY(1),
	LABEL(11),
	ORI(R0, MGMT_MCLK), OUT2(R0, R_MGMT), DELAY(1),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(6),
	OUT2(R4, R_MGMT),
	ANDI(R2, 0xffff), STM(R6, R2), BR(8)
};

/* What frame_list works on. */
struct frame {
	udi_ubit32_t	status;		/* of the packet */
	udi_ubit32_t	words;		/* of data to write */
	udi_ubit32_t	tcr;		/* to go on after an error */
	udi_ubit32_t	mask;		/* for R_INT */
	udi_ubit16_t	data[PKT_SIZE / 2];
};
#define F_STATUS	0
#define F_WORDS		4
#define F_TCR		8
#define F_MASK		12
#define F_DATA		16

/* the labels where it starts */
#define L_RX		1	/* take the oldest received frame */
#define L_RX_DROP	2
#define L_TX_DONE	3	/* release the oldest sent one */
#define L_TX		4	/* allocate a packet, fill and send it */
#define L_TX_FILL	5	/* the same after FR_WAIT */
#define L_ARM		6	/* set the interrupt mask */

/* how it ends */
#define FR_OK		0
#define FR_NONE		1	/* there is no such frame */
#define FR_WAIT		2	/* no memory yet. An interrupt will tell */
#define FR_STUCK	3	/* the chip does not do its part */

/*
 * Data goes in 16-bit units in the byte order of this machine, see
 * to_bytes(). After a new pointer the chip needs 370 ns for the first word.
 */
static udi_pio_trans_t frame_list[] = {
	LABEL(L_RX),
	BANK(R0, 2),
	IN2(R0, R_INT), ANDI(R0, INT_RCV), SKIPNZ(R0), BR(20),
	IN2(R0, R_FIFO), ANDI(R0, FIFO_REMPTY), SKIPZ(R0), BR(20),
	IMM(R0, PTR_RCV | PTR_AUTO | PTR_READ), OUT2(R0, R_PTR), DELAY(1),
	IN2(R0, R_DATA), IMM(R6, F_STATUS), STM(R6, R0),
	/* The count is not trusted: whatever it is, what is read fits. */
	IN2(R1, R_DATA), ANDI(R1, PKT_SIZE - 2), SHR(R1, 1),
	ADDI(R1, MINUS(2)), SKIPNNEG(R1), IMM(R1, 0),
	IMM(R6, F_WORDS), STM(R6, R1),
	IMM(R2, REG_OFFSET(R_DATA)), IMM(R3, F_DATA),
	{ UDI_PIO_REP_IN_IND, B2,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R2, 0, R1) },
	IMM(R0, MMU_RX_RELEASE), OUT2(R0, R_MMUCR), BR(10),

	LABEL(L_RX_DROP),
	BANK(R0, 2),
	IN2(R0, R_INT), ANDI(R0, INT_RCV), SKIPNZ(R0), BR(20),
	IN2(R0, R_FIFO), ANDI(R0, FIFO_REMPTY), SKIPZ(R0), BR(20),
	IMM(R0, MMU_RX_RELEASE), OUT2(R0, R_MMUCR),
	LABEL(10),				/* until it is released */
	IMM(R5, POLL_READS),
	LABEL(11),
	IN2(R0, R_MMUCR), ANDI(R0, MMU_BUSY), SKIPNZ(R0), ENDI(FR_OK),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(11),
	ENDI(FR_STUCK),
	LABEL(20), ENDI(FR_NONE),

	LABEL(L_TX_DONE),
	BANK(R0, 2),
	IN2(R0, R_INT), ANDI(R0, INT_TX), SKIPNZ(R0), BR(20),
	IN2(R0, R_FIFO), MOV(R1, R0), ANDI(R1, FIFO_TEMPTY),
	SKIPZ(R1), BR(20),
	ANDI(R0, 0x7f), OUT2(R0, R_PNR),
	IMM(R0, PTR_AUTO | PTR_READ), OUT2(R0, R_PTR), DELAY(1),
	IN2(R4, R_DATA), IMM(R6, F_STATUS), STM(R6, R4),
	IMM(R0, MMU_RELEASE), OUT2(R0, R_MMUCR),
	IMM(R5, POLL_READS),
	LABEL(12),
	IN2(R0, R_MMUCR), ANDI(R0, MMU_BUSY), SKIPNZ(R0), BR(13),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(12),
	ENDI(FR_STUCK),
	LABEL(13),
	IMM(R0, INT_TX), OUT2(R0, R_INT),	/* off the completion FIFO */
	ANDI(R4, TS_TX_SUC), SKIPZ(R4), ENDI(FR_OK),
	/* The transmitter has stopped. Let it go on with the next frame. */
	BANK(R0, 0), IMM(R6, F_TCR), LDM(R6, R0), OUT2(R0, R_TCR),
	ENDI(FR_OK),

	LABEL(L_TX),
	BANK(R0, 2),
	IMM(R0, MMU_ALLOC), OUT2(R0, R_MMUCR),
	LABEL(L_TX_FILL),
	BANK(R0, 2),
	IMM(R5, 16),
	LABEL(14),
	IN2(R0, R_INT), ANDI(R0, INT_ALLOC), SKIPZ(R0), BR(15),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(14),
	ENDI(FR_WAIT),
	LABEL(15),
	IN2(R0, R_PNR), MOV(R1, R0), ANDI(R1, ARR_FAILED),
	SKIPZ(R1), ENDI(FR_STUCK),
	SHR(R0, 8), OUT2(R0, R_PNR),
	IMM(R0, PTR_AUTO), OUT2(R0, R_PTR),
	IMM(R6, F_WORDS), LDM(R6, R1),
	IMM(R2, REG_OFFSET(R_DATA)), IMM(R3, F_DATA),
	{ UDI_PIO_REP_OUT_IND, B2,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R2, 0, R1) },
	/* The pointer must not change before all is written. */
	IMM(R5, POLL_READS),
	LABEL(16),
	IN2(R0, R_PTR), ANDI(R0, PTR_NOT_EMPTY), SKIPNZ(R0), BR(17),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(16),
	ENDI(FR_STUCK),
	LABEL(17),
	IMM(R0, MMU_ENQUEUE), OUT2(R0, R_MMUCR),
	ENDI(FR_OK),

	LABEL(L_ARM),
	BANK(R0, 2),
	IMM(R6, F_MASK), LDM(R6, R0), OUT2(R0, R_INT),
	ENDI(FR_OK)
};

/*
 * Interrupt preprocessing. Label 0 arms and touches nothing. The others switch
 * the interrupts off and return those that were there. What the driver had
 * switched off is not ours to claim on a shared line.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), BR(9),
	LABEL(1), LABEL(2), LABEL(3),
	BANK(R0, 2),
	IN2(R1, R_INT), MOV(R0, R1), SHR(R0, 8), AND(R1, R0),
	SKIPNZ(R1), BR(8),
	IMM(R0, 0), OUT2(R0, R_INT),
	{ UDI_PIO_END, B2, R1 },
	LABEL(8), IMM(R0, UDI_INTR_UNCLAIMED),
	LABEL(9), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* ---- region data ------------------------------------------------------------------ */

enum {	OP_IDLE,
	C_PROBE, C_START, C_STOP, C_LINK, C_FILTER, C_QUIT, C_GONE,
	D_RX, D_RX_DROP, D_TX_DONE, D_TX, D_ARM };

#define REQ_LINK	0x1
#define REQ_FILTER	0x2
#define REQ_RESET	0x4

typedef struct rdata {
	udi_init_context_t	init;		/* the environment's, not zero */

	/* bind */
	udi_channel_event_cb_t	*bound_cb;
	udi_cb_t	*bus_gcb;		/* bound to the bus */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_boolean_t	have_path, tick_on, attached;
	udi_boolean_t	probed;			/* the chip answers */
	udi_buf_path_t	path;
	udi_pio_handle_t regs, frames, intr_regs;
	udi_channel_t	intr_channel;
	udi_ubit8_t	n_event_cbs, step;
	udi_ubit8_t	attr[64];
	udi_ubit32_t	base;

	/* control blocks */
	udi_cb_t	*gcb, *status_gcb, *tick_gcb;

	/* what runs, and what is asked for */
	udi_ubit8_t	op, cstep, req;
	udi_boolean_t	in_next, again;
	udi_boolean_t	running;		/* started and not stopped */
	udi_boolean_t	want_stop, failed;

	/* register lists */
	struct entry	*vm;
	udi_ubit16_t	n;
	udi_ubit16_t	polls;			/* ms left */
	udi_ubit16_t	got[8];			/* entries that read */

	/* the chip */
	udi_ubit16_t	config, leds;
	udi_ubit8_t	mac[6];
	udi_boolean_t	phy_known;
	udi_ubit8_t	phy;
	udi_boolean_t	full;
	udi_ubit16_t	tcr;			/* what it is set to */
	udi_ubit32_t	mbps;			/* 0: unknown */
	udi_boolean_t	promisc, allmulti;
	udi_ubit16_t	hash[4];

	/* NIC */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_nic_cb_t	*enable_cb, *unbind_cb;
	udi_boolean_t	enabled;
	udi_boolean_t	up;			/* the data path may run */
	udi_boolean_t	link, link_told, telling;

	/* interrupts */
	udi_ubit16_t	mask;			/* those that are on */
	udi_boolean_t	overrun;		/* to acknowledge */

	/* transmit */
	struct frame	*txf;
	udi_nic_tx_cb_t	*tx_free;
	udi_nic_tx_cb_t	*tx_head, *tx_tail;	/* not in the chip yet */
	udi_ubit8_t	n_tx_cbs;
	udi_ubit8_t	in_chip;		/* frames being sent */
	udi_boolean_t	tx_ready;		/* the first one is in txf */
	udi_boolean_t	allocating;		/* FR_WAIT */
	udi_boolean_t	alloc_look, tx_look;	/* an interrupt told */
	udi_boolean_t	tx_turn;
	udi_ubit32_t	progress, seen;
	udi_ubit8_t	stalled;

	/* receive */
	struct frame	*rxf;
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	udi_boolean_t	rx_look;		/* there may be frames */

	udi_ubit32_t	tx_packets, rx_packets, tx_errors, rx_errors;
	udi_ubit32_t	tx_discards, rx_discards, rx_overruns, resets, n_intr;
} rdata_t;

/* What udi_mem_alloc and a region may always have. */
typedef char rdata_fits[sizeof (rdata_t) <= 4000 ? 1 : -1];
typedef char frame_fits[sizeof (struct frame) == F_DATA + PKT_SIZE ? 1 : -1];

static void next(rdata_t *rd);
static void ctrl_step(rdata_t *rd, udi_status_t st);
static void bind_fail(rdata_t *rd, const char *why, udi_status_t st);
static void bind_intr(rdata_t *rd);
static void leave_bus(rdata_t *rd);

/* ---- C_...: lists of register operations -------------------------------------------- */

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
#define op_phy_read(rd, reg) \
	op_add(rd, OP_MDIO, R_MGMT, MII_READ((rd)->phy, reg), 1)
#define op_phy_write(rd, reg, v) \
	((void)op_add(rd, OP_MDIO, R_MGMT, MII_WRITE((rd)->phy, reg, v), 0))

/* what the i-th entry in got[] has read */
static udi_ubit16_t
value(rdata_t *rd, int i)
{
	return (udi_ubit16_t)rd->vm[1 + rd->got[i]].a;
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
	udi_timer_start(vm_continue, rd->gcb, t);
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
	next(rd);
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
	vm_continue(rd->gcb);
}

/* No interrupts, no new frames in either direction. */
static void
op_quiet(rdata_t *rd)
{
	op_write(rd, R_INT, 0);
	op_write(rd, R_RCR, 0);
	op_write(rd, R_TCR, 0);
}

static udi_ubit16_t
tcr(rdata_t *rd)
{
	return (udi_ubit16_t)(TCR_TXENA | (rd->full ? TCR_SWFDUP : 0));
}

static void
op_filter(rdata_t *rd)
{
	int i;

	for (i = 0; i < 4; i++)
		op_write(rd, R_MT(i), rd->hash[i]);
	op_write(rd, R_RCR, RCR_RXEN | RCR_STRIP_CRC |
		 (rd->promisc ? RCR_PRMS : 0) | (rd->allmulti ? RCR_ALMUL : 0));
	/* A write to TCR clears the status of the last frame, so only if due. */
	if (rd->tcr != tcr(rd)) {
		rd->tcr = tcr(rd);
		op_write(rd, R_TCR, rd->tcr);
	}
}

/* The reset takes the PHY along. It keeps CONFIG and the station address. */
static void
op_reset(rdata_t *rd)
{
	int i;

	op_quiet(rd);
	op_write(rd, R_CONFIG, rd->config | CONFIG_POWER);
	op_write(rd, R_RCR, RCR_SOFT_RST);
	op_wait(rd, 1);
	op_write(rd, R_RCR, 0);
	op_wait(rd, PHY_READY_MS);
	for (i = 0; i < 3; i++)
		op_write(rd, R_IA(i), rd->mac[2 * i] |
			 (udi_ubit32_t)rd->mac[2 * i + 1] << 8);
	op_write(rd, R_CTR, CTR_DEFAULT);
	op_write(rd, R_RPCR, RPCR_ANEG | rd->leds);
	op_write(rd, R_MMUCR, MMU_RESET);
	op_poll(rd, R_MMUCR, MMU_BUSY, 0);
}

static void
op_link(rdata_t *rd)
{
	if (rd->phy == NO_PHY) {
		rd->got[0] = op_read(rd, R_EPHSR);
		return;
	}
	(void)op_phy_read(rd, MII_BMSR);	/* a link that was lost */
	rd->got[0] = op_phy_read(rd, MII_BMSR);
	rd->got[1] = op_phy_read(rd, MII_ANLPAR);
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
	} else {
		rd->link_told = rd->link;
		s->event = rd->link ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
		udi_nsr_status_ind(s);
	}
	next(rd);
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

/* What op_link() has read. TRUE if the duplex mode has changed. */
static udi_boolean_t
link_eval(rdata_t *rd)
{
	udi_ubit16_t v = value(rd, 0), both;
	udi_boolean_t up, full = FALSE, changed;

	if (rd->phy == NO_PHY) {
		up = (v & EPH_LINK_OK) != 0;
		rd->mbps = 0;
	} else {
		up = v != 0xffff && (v & BMSR_LINK) != 0;
		/* This is all that the driver offers. */
		both = value(rd, 1) & (AN_10 | AN_10_FULL | AN_100 | AN_100_FULL);
		rd->mbps = both & (AN_100 | AN_100_FULL) ? 100 : 10;
		full = (both & AN_100_FULL) != 0 ||
			(both & (AN_100 | AN_10_FULL)) == AN_10_FULL;
	}
	if (up != rd->link)
		udi_debug_printf("udi_smc91x: link %s\n", up ? "up" : "down");
	rd->link = up;
	changed = up && full != rd->full;
	if (changed)
		rd->full = full;
	return changed;
}

/* ---- probe -------------------------------------------------------------------------------- */

static void
probe_step(rdata_t *rd)
{
	udi_ubit8_t *m = rd->mac;
	udi_ubit16_t rev;
	int i;

	if (rd->cstep++ == 0) {		/* read only: it may be something else */
		op_begin(rd);
		rd->got[0] = op_read(rd, REG(3, R_BANK));
		rd->got[1] = op_read(rd, R_REV);
		rd->got[2] = op_read(rd, R_CONFIG);
		for (i = 0; i < 3; i++)
			rd->got[3 + i] = op_read(rd, R_IA(i));
		rd->got[6] = op_read(rd, R_RPCR);
		op_run(rd);
		return;
	}
	if (rd->cstep == 2) {
		rev = value(rd, 1);
		if ((value(rd, 0) & 0xff07) != (BANK_ID | 3) ||
		    REV_CHIP(rev) != CHIP_91C111) {
			rd->op = OP_IDLE;
			bind_fail(rd, "not a LAN91C111", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->probed = TRUE;
		rd->config = value(rd, 2);
		rd->leds = value(rd, 6) & RPCR_LEDS;
		for (i = 0; i < 6; i++)
			m[i] = (udi_ubit8_t)(value(rd, 3 + i / 2) >> i % 2 * 8);
		if ((m[0] & 1) || !(m[0] | m[1] | m[2] | m[3] | m[4] | m[5])) {
			/* no EEPROM: locally administered, from the address */
			m[0] = 0x02;
			m[1] = 0x91;
			for (i = 0; i < 4; i++)
				m[2 + i] = (udi_ubit8_t)(rd->base >> (24 - 8 * i));
			udi_debug_printf("udi_smc91x: no station address\n");
		}
		udi_debug_printf("udi_smc91x: LAN91C111 revision %d, "
				 "%02x:%02x:%02x:%02x:%02x:%02x\n", rev & 15,
				 m[0], m[1], m[2], m[3], m[4], m[5]);
		op_begin(rd);
		op_quiet(rd);
		op_run(rd);
		return;
	}
	rd->op = OP_IDLE;
	bind_intr(rd);
}

/* ---- start and stop ------------------------------------------------------------------------- */

/* The driver is done with this one. */
static void
tx_give_back(rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	cb->chain = NULL;
	if (rd->enabled) {
		udi_nsr_tx_rdy(cb);
	} else {
		cb->chain = rd->tx_free;
		rd->tx_free = cb;
	}
}

static udi_nic_tx_cb_t *
tx_take(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb = rd->tx_head;

	rd->tx_head = cb->chain;
	if (rd->tx_head == NULL)
		rd->tx_tail = NULL;
	rd->tx_ready = FALSE;
	return cb;
}

/* The chip has forgotten its packets. */
static void
chip_empty(rdata_t *rd)
{
	rd->tx_discards += rd->in_chip;
	rd->in_chip = 0;
	rd->allocating = rd->alloc_look = rd->tx_look = rd->rx_look = FALSE;
	rd->overrun = FALSE;
	rd->mask = 0;
	rd->stalled = 0;
}

static void
phy_try(rdata_t *rd)
{
	op_begin(rd);
	rd->got[0] = op_phy_read(rd, MII_PHYID1);
	op_run(rd);
}

/* Also the way out of an error. */
static void
start_step(rdata_t *rd, udi_status_t st)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *t;
	udi_ubit16_t id;

	switch (rd->cstep) {
	case 0:
		rd->cstep = 1;
		op_begin(rd);
		op_reset(rd);
		op_run(rd);
		return;
	case 1:
		chip_empty(rd);
		if (st != UDI_OK)
			break;
		if (!rd->phy_known) {
			/* The internal PHY is number 0. */
			rd->phy = rd->config & CONFIG_EXT_PHY ? 1 : 0;
			rd->cstep = 2;
			phy_try(rd);
			return;
		}
		goto enable;
	case 2:
		id = value(rd, 0);
		if (id == 0 || id == 0xffff) {
			if (rd->phy != 0 && rd->phy < 31) {
				rd->phy++;
				phy_try(rd);
				return;
			}
			rd->phy = NO_PHY;
			udi_debug_printf("udi_smc91x: no PHY answers, the nLNK "
					 "pin tells the link\n");
		} else
			udi_debug_printf("udi_smc91x: PHY %d\n", (int)rd->phy);
		rd->phy_known = TRUE;
	enable:
		rd->cstep = 3;
		op_begin(rd);
		if (rd->phy != NO_PHY) {
			op_phy_write(rd, MII_ANAR, AN_802_3 | AN_10 | AN_10_FULL |
				     AN_100 | AN_100_FULL);
			/* This also connects the PHY to the MAC. */
			op_phy_write(rd, MII_BMCR, BMCR_ANEN | BMCR_ANRESTART);
		}
		rd->tcr = 0;
		op_filter(rd);
		op_link(rd);
		rd->running = TRUE;
		op_run(rd);
		return;
	default:
		break;
	}

	rd->op = OP_IDLE;
	if (st != UDI_OK) {
		if (!rd->failed)
			udi_debug_printf("udi_smc91x: start failed\n");
		rd->running = TRUE;	/* some of it may */
		rd->want_stop = TRUE;	/* tick() tries again */
	} else if (link_eval(rd))
		rd->req |= REQ_FILTER;
	rd->failed = st != UDI_OK;
	if (rd->enabled)
		rd->resets++;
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
	if (rd->enabled && !rd->want_stop) {
		rd->up = TRUE;
		link_tell(rd);
	}
}

static void
stop_step(rdata_t *rd, udi_status_t st)
{
	if (rd->cstep++ == 0) {
		op_begin(rd);
		op_quiet(rd);
		op_wait(rd, 2);		/* a frame at 10 Mbit/s takes 1.2 ms */
		op_write(rd, R_MMUCR, MMU_RESET);
		op_poll(rd, R_MMUCR, MMU_BUSY, 0);
		op_run(rd);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("udi_smc91x: no answer to the stop\n");
	rd->running = FALSE;
	rd->link = FALSE;
	chip_empty(rd);
	while (!rd->enabled && rd->tx_head != NULL) {
		rd->tx_discards++;
		tx_give_back(rd, tx_take(rd));
	}
	rd->tx_ready = FALSE;
	link_tell(rd);
	if (rd->op == C_QUIT) {
		rd->op = C_GONE;
		leave_bus(rd);
		return;
	}
	rd->op = OP_IDLE;
}

/* ---- link and filter ------------------------------------------------------------------------------ */

static void
link_step(rdata_t *rd, udi_status_t st)
{
	if (rd->cstep++ == 0) {
		op_begin(rd);
		op_link(rd);
		op_run(rd);
		return;
	}
	rd->op = OP_IDLE;
	if (st == UDI_OK && rd->up) {
		if (link_eval(rd))
			rd->req |= REQ_FILTER;	/* sets TCR, too */
		link_tell(rd);
	}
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
	rd->op = OP_IDLE;
}

/* An operation begins, or its list has ended. */
static void
ctrl_step(rdata_t *rd, udi_status_t st)
{
	switch (rd->op) {
	case C_PROBE:	probe_step(rd); break;
	case C_START:	start_step(rd, st); break;
	case C_LINK:	link_step(rd, st); break;
	case C_FILTER:	filter_step(rd); break;
	default:	stop_step(rd, st); break;	/* C_STOP, C_QUIT */
	}
}

static void
ctrl_start(rdata_t *rd, udi_ubit8_t op)
{
	rd->op = op;
	rd->cstep = 0;
	ctrl_step(rd, UDI_OK);
}

/* ---- D_...: the data path ------------------------------------------------------------------------ */

/* The chip's words are little-endian. A transaction list leaves them in the
 * order of this machine. */
static void
to_bytes(udi_ubit16_t *w, udi_size_t n)
{
	udi_ubit8_t *p = (udi_ubit8_t *)w;
	udi_ubit16_t v;

	for (; n != 0; n--) {
		v = *w++;
		*p++ = (udi_ubit8_t)v;
		*p++ = (udi_ubit8_t)(v >> 8);
	}
}

static void
to_words(udi_ubit16_t *w, udi_size_t n)
{
	const udi_ubit8_t *p = (const udi_ubit8_t *)w;

	for (; n != 0; n--, p += 2)
		*w++ = (udi_ubit16_t)(p[0] | p[1] << 8);
}

/* Put the first frame that waits into txf. FALSE if there is none. */
static udi_boolean_t
tx_prepare(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb;
	udi_ubit8_t *p = (udi_ubit8_t *)rd->txf->data;
	udi_size_t len, count;

	while (!rd->tx_ready && (cb = rd->tx_head) != NULL) {
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (len < MIN_FRAME || len > MAX_FRAME) {
			rd->tx_discards++;
			tx_give_back(rd, tx_take(rd));
			continue;
		}
		udi_buf_read(cb->tx_buf, 0, len, p + 4);
		/* The chip can pad, too. QEMU's model then pads to 64 bytes. */
		if (len < PAD_FRAME) {
			udi_memset(p + 4 + len, 0, PAD_FRAME - len);
			len = PAD_FRAME;
		}
		count = (len & ~(udi_size_t)1) + PKT_OVERHEAD;
		p[0] = p[1] = 0;
		p[2] = (udi_ubit8_t)count;
		p[3] = (udi_ubit8_t)(count >> 8);
		p[4 + len] = len & 1 ? CONTROL_ODD : 0;
		if (!(len & 1))
			p[4 + len + 1] = 0;
		rd->txf->words = (udi_ubit32_t)count / 2;
		to_words(rd->txf->data, count / 2);
		rd->tx_ready = TRUE;
	}
	return rd->tx_ready;
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);
	const udi_ubit8_t *p = (const udi_ubit8_t *)rd->rxf->data;

	rd->op = OP_IDLE;
	cb->rx_buf = buf;
	if (!rd->up) {				/* disabled meanwhile */
		cb->chain = rd->rx_head;
		if (rd->rx_head == NULL)
			rd->rx_tail = cb;
		rd->rx_head = cb;
	} else {
		cb->rx_status = 0;
		cb->rx_valid = 0;
		cb->addr_match = !(p[0] & 1) ? UDI_NIC_RX_EXACT :
			(p[0] & p[1] & p[2] & p[3] & p[4] & p[5]) == 0xff ?
			UDI_NIC_RX_BROADCAST : UDI_NIC_RX_HASH;
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	}
	next(rd);
}

/* rxf has a frame. Its last word has the control byte, which tells whether the
 * other half is data. (The first revision of the chip does not set
 * the bit for that in the status word.) */
static void
rx_frame(rdata_t *rd)
{
	struct frame *f = rd->rxf;
	udi_nic_rx_cb_t *cb = rd->rx_head;
	udi_size_t len;

	if (f->words == 0) {
		rd->rx_errors++;
		return;
	}
	len = (f->words - 1) * 2;
	if (f->data[f->words - 1] >> 8 & CONTROL_ODD)
		len++;
	if (f->status & (RS_ALGNERR | RS_BADCRC | RS_TOOSHORT) ||
	    len < MIN_FRAME || len > MAX_RX) {
		rd->rx_errors++;
		return;
	}
	if (cb == NULL || !rd->up)
		return;
	to_bytes(f->data, f->words);
	rd->rx_head = cb->chain;
	if (rd->rx_head == NULL)
		rd->rx_tail = NULL;
	cb->chain = NULL;
	rd->op = D_RX;				/* until rxf is free */
	udi_buf_write(rx_copied, UDI_GCB(cb), f->data, len, cb->rx_buf, 0,
		      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0, rd->path);
}

static void
frame_ended(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit8_t op = rd->op;

	(void)buf;
	rd->op = OP_IDLE;
	if (st != UDI_OK || result == FR_STUCK) {
		udi_debug_printf("udi_smc91x: the chip is stuck, starting "
				 "again\n");
		rd->req |= REQ_RESET;
		next(rd);
		return;
	}
	switch (op) {
	case D_RX:
		if (result == FR_OK)
			rx_frame(rd);
		else
			rd->rx_look = FALSE;
		break;
	case D_RX_DROP:
		if (result != FR_OK) {
			rd->rx_look = FALSE;
			break;
		}
		rd->rx_discards++;
		rd->alloc_look = rd->allocating;	/* it has memory now */
		break;
	case D_TX_DONE:
		if (result != FR_OK) {
			rd->tx_look = FALSE;
			break;
		}
		if (rd->in_chip != 0)
			rd->in_chip--;
		rd->progress++;
		if (rd->rxf->status & TS_TX_SUC)
			rd->tx_packets++;
		else
			rd->tx_errors++;
		break;
	case D_TX:
		rd->alloc_look = FALSE;
		rd->allocating = result == FR_WAIT;
		if (rd->allocating) {
			rd->rx_look = TRUE;	/* what fills the memory? */
			break;
		}
		rd->in_chip++;
		rd->progress++;
		tx_give_back(rd, tx_take(rd));
		break;
	}
	next(rd);
}

static void
frame_run(rdata_t *rd, udi_ubit8_t op, udi_index_t label, struct frame *f)
{
	rd->op = op;
	udi_pio_trans(frame_ended, rd->gcb, rd->frames, label, NULL, f);
}

static void
data_next(rdata_t *rd)
{
	udi_boolean_t tx, rx, starved;
	udi_ubit16_t mask;

	if (rd->tx_look) {
		rd->rxf->tcr = tcr(rd);
		frame_run(rd, D_TX_DONE, L_TX_DONE, rd->rxf);
		return;
	}
	tx = rd->link && rd->in_chip < MAX_IN_CHIP &&
		(!rd->allocating || rd->alloc_look) && tx_prepare(rd);
	/* Nothing but received frames can keep the memory. */
	starved = rd->allocating && rd->in_chip == 0 && rd->rx_head == NULL;
	rx = rd->rx_look && (rd->rx_head != NULL || (starved && !tx));
	if (rx && !(tx && rd->tx_turn)) {
		rd->tx_turn = TRUE;
		if (rd->rx_head != NULL)
			frame_run(rd, D_RX, L_RX, rd->rxf);
		else
			frame_run(rd, D_RX_DROP, L_RX_DROP, rd->rxf);
		return;
	}
	if (tx) {
		rd->tx_turn = FALSE;
		frame_run(rd, D_TX, rd->allocating ? L_TX_FILL : L_TX, rd->txf);
		return;
	}
	mask = INT_TX | INT_RX_OVRN;
	if (rd->rx_head != NULL || starved)
		mask |= INT_RCV;
	/* It stays until the next allocation. A frame that has its memory and
	 * waits for the link must not leave it on. */
	if (rd->allocating && !rd->alloc_look)
		mask |= INT_ALLOC;
	if (mask == rd->mask && !rd->overrun)
		return;
	/* An interrupt may come before this has ended, so note it now. */
	rd->rxf->mask = (udi_ubit32_t)mask << 8 | (rd->overrun ? INT_RX_OVRN : 0);
	rd->mask = mask;
	rd->overrun = FALSE;
	frame_run(rd, D_ARM, L_ARM, rd->rxf);
}

/* ---- what is next ----------------------------------------------------------------------------------- */

/* The network interface is leaving and all is quiet: free what is ours. */
static void
nic_unbound(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->unbind_cb;
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;

	while (rd->tx_head != NULL)
		tx_give_back(rd, tx_take(rd));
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
	/* the next one starts with the usual filter */
	rd->promisc = rd->allmulti = FALSE;
	udi_memset(rd->hash, 0, sizeof (rd->hash));
	/* only bind channels close by themselves */
	udi_channel_close(rd->tx_channel);
	udi_channel_close(rd->rx_channel);
	udi_nsr_unbind_ack(cb, UDI_OK);
}

static void
next_op(rdata_t *rd)
{
	if (rd->op != OP_IDLE)
		return;
	if (rd->unbind_cb != NULL || rd->unbind_mgmt != NULL)
		rd->want_stop = TRUE;
	if (rd->want_stop || (rd->req & REQ_RESET))
		rd->up = FALSE;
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
			if (rd->probed) {
				ctrl_start(rd, C_QUIT);
			} else {
				rd->op = C_GONE;
				leave_bus(rd);
			}
			return;
		}
	}
	if (rd->enable_cb != NULL || (rd->enabled && (rd->req & REQ_RESET))) {
		rd->req = 0;
		ctrl_start(rd, C_START);
	} else if (!rd->up) {
		rd->req = 0;
	} else if (rd->req & REQ_FILTER) {
		rd->req &= ~REQ_FILTER;
		ctrl_start(rd, C_FILTER);
	} else if (rd->req & REQ_LINK) {
		rd->req &= ~REQ_LINK;
		ctrl_start(rd, C_LINK);
	} else
		data_next(rd);
}

/* Start what is due, if nothing runs. An operation may end before the call
 * that starts it returns. The loop keeps that from nesting. */
static void
next(rdata_t *rd)
{
	rd->again = TRUE;
	if (rd->in_next)
		return;
	rd->in_next = TRUE;
	while (rd->again) {
		rd->again = FALSE;
		next_op(rd);
	}
	rd->in_next = FALSE;
}

static void
request(rdata_t *rd, udi_ubit8_t what)
{
	rd->req |= what;
	next(rd);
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
	rd->mask = 0;			/* intr_list did that */
	if (events & INT_RCV)
		rd->rx_look = TRUE;
	if (events & INT_TX)
		rd->tx_look = TRUE;
	if (events & INT_ALLOC)
		rd->alloc_look = TRUE;
	if (events & INT_RX_OVRN) {
		rd->overrun = TRUE;
		rd->rx_overruns++;
	}
	next(rd);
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
	if (rd->progress != rd->seen || !rd->link ||
	    (rd->in_chip == 0 && !rd->allocating))
		rd->stalled = 0;
	else if (++rd->stalled >= STALLED) {
		udi_debug_printf("udi_smc91x: nothing is sent, starting "
				 "again\n");
		request(rd, REQ_RESET);
		return;
	}
	rd->seen = rd->progress;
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
	cb->rx_hw_threshold = RX_CBS_WANTED;
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 64;		/* more is better with ALLMULTI */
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
	if (cb != NULL && (rd->op != C_START || rd->unbind_cb != NULL)) {
		rd->enable_cb = NULL;
		udi_nsr_enable_ack(cb, st);
	}
	rd->enabled = FALSE;
	rd->up = FALSE;
	rd->link_told = FALSE;
	rd->want_stop = TRUE;
	next(rd);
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
	next(rd);
}

static void
nd_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));		/* there is no answer */
	disable(rd, UDI_OK);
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
	next(rd);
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
	next(rd);
}

/* The upper six bits of the CRC-32 of the address, first bit first, select a
 * bit of the multicast table. The data sheet has examples in 8.2. */
static unsigned int
hash(const udi_ubit8_t *a)
{
	udi_ubit32_t crc = 0xffffffffUL;
	unsigned int h = 0;
	int i, b;

	for (i = 0; i < 6; i++) {
		crc ^= a[i];
		for (b = 0; b < 8; b++)
			crc = crc >> 1 ^ (crc & 1 ? 0xedb88320UL : 0);
	}
	for (b = 0; b < 6; b++)
		h = h << 1 | (unsigned int)(crc >> b & 1);
	return h;
}

/* data_buf has the addresses. Those from the indicator on are the new set. */
static udi_status_t
set_multicast(rdata_t *rd, udi_nic_ctrl_cb_t *cb)
{
	udi_size_t n = cb->data_buf != NULL ? cb->data_buf->buf_size / 6 : 0, i;
	udi_ubit8_t a[6];
	unsigned int h;

	if (cb->indicator > n)
		return UDI_STAT_NOT_UNDERSTOOD;
	udi_memset(rd->hash, 0, sizeof (rd->hash));
	for (i = cb->indicator; i < n; i++) {
		udi_buf_read(cb->data_buf, i * 6, 6, a);
		h = hash(a);
		if (a[0] & 1)
			rd->hash[h >> 4] |= (udi_ubit16_t)(1U << (h & 15));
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
	cb->tx_underrun = 0;
	cb->rx_overrun = rd->rx_overruns;
	cb->collisions = 0;
	if (reset_statistics)
		rd->tx_packets = rd->rx_packets = rd->tx_errors =
			rd->rx_errors = rd->tx_discards = rd->rx_discards =
			rd->rx_overruns = 0;
	udi_nsr_info_ack(cb);
}

/* ---- bind, in the order of the functions ------------------------------------------------------------------- */

/* The management agent unbinds next, which releases everything. */
static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("udi_smc91x: bind failed: %s\n", why);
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
	rd->regs = rd->frames = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->phy = NO_PHY;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

#define PIO_ORDER	(UDI_PIO_STRICTORDER | UDI_PIO_LITTLE_ENDIAN)

static void
frames_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->frames = h;
	ctrl_start(rd, C_PROBE);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_pio_map(frames_mapped, gcb, 0, 0, REGS, frame_list,
		    NELEM(frame_list), PIO_ORDER, 0, 0);
}

/* The attributes of the node. Only the first must be there. */
static const char *const attr_names[] = {
	"plat_reg0_size", "plat_reg0_base", "plat_reg_shift",
	"plat_reg_io_width", "plat_big_endian"
};

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
		UDI_ATTR32_GET(rd->attr) : 0;
	const char *why = NULL;

	switch (rd->step) {
	case 0:
		if (v < REGS)
			why = "registers missing";
		break;
	case 1:
		if (type == UDI_ATTR_ARRAY8 && len == 8)
			rd->base = UDI_ATTR32_GET(rd->attr);
		break;
	case 2:
		if (v != 0)
			why = "registers are spread out";
		break;
	case 3:				/* a sum of widths */
		if (v != 0 && !(v & 2))
			why = "the bus does not do 16 bits";
		break;
	case 4:
		if (type == UDI_ATTR_BOOLEAN && len == 1 && rd->attr[0])
			why = "registers are big-endian";
		break;
	}
	if (why != NULL) {
		bind_fail(rd, why, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (++rd->step < NELEM(attr_names)) {
		udi_instance_attr_get(got_attr, gcb, attr_names[rd->step], 0,
				      rd->attr, sizeof (rd->attr));
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, REGS, vm_list, NELEM(vm_list),
		    PIO_ORDER, 0, 0);
}

static void
got_rxf(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->rxf = mem;
	rd->step = 0;
	udi_instance_attr_get(got_attr, gcb, attr_names[0], 0, rd->attr,
			      sizeof (rd->attr));
}

static void
got_txf(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->txf = mem;
	udi_mem_alloc(got_rxf, gcb, sizeof (struct frame), UDI_MEM_MOVABLE);
}

static void
got_vm(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->vm = mem;
	udi_mem_alloc(got_txf, gcb, sizeof (struct frame), UDI_MEM_MOVABLE);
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
	case 0:	return &rd->gcb;
	case 1:	return &rd->status_gcb;
	case 2:	return &rd->tick_gcb;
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
	udi_dma_constraints_free(constraints);		/* no DMA */
	rd->bus_gcb = UDI_GCB(cb);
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
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REGS, intr_list,
		    NELEM(intr_list), PIO_ORDER, 0, 0);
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
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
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
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->attached = TRUE;
	rd->n_event_cbs = 0;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ---------------------------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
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

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->frames);
	udi_pio_unmap(rd->intr_regs);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->vm != NULL)
		udi_mem_free(rd->vm);
	if (rd->txf != NULL)
		udi_mem_free(rd->txf);
	if (rd->rxf != NULL)
		udi_mem_free(rd->rxf);
	for (i = 0; own_gcb(rd, i) != NULL; i++)
		if (*own_gcb(rd, i) != NULL)
			udi_cb_free(*own_gcb(rd, i));
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind_mgmt = NULL;
	udi_debug_printf("udi_smc91x: unbound, %u frames sent, %u received, "
			 "%u and %u errors\n", (unsigned)rd->tx_packets,
			 (unsigned)rd->rx_packets, (unsigned)rd->tx_errors,
			 (unsigned)rd->rx_errors);
	udi_debug_printf("udi_smc91x: %u interrupts, %u resets\n",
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
	next(rd);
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
