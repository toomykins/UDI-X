/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_emaclite/emaclite.c -- UDI network driver for Xilinx' Ethernet Lite
 * MAC, a small 10/100 core for FPGAs. PROVENANCE.md says where the facts about
 * the hardware come from. One region, strict C90.
 *
 * The hardware
 *   One or two buffers to send ("ping" and "pong") and one or two to receive, each
 *   with a status register behind it. There is no DMA. The core takes frames to its
 *   own address and broadcasts, nothing else, and cannot be switched off.
 *   It does not tell how long a received frame is: see frame_length().
 *
 * Structure
 *   CTRL   Everything but the data path is a list of register operations in
 *          memory (struct entry) that one PIO transaction list, vm_list,
 *          carries out: probe, start, stop, PHY. One operation runs at a time.
 *          ctrl_next() picks the next one.
 *   TX, RX The flows of the data path. Each has its own control block and
 *          handles one buffer after the other. A flow ends by itself soon
 *          after rd->up is FALSE. CTRL waits for that before it touches the
 *          buffers.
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

/* ---- the hardware --------------------------------------------------------- */

/* Buffer 0 is ping, 1 is pong. All accesses are 32 bits wide. */
#define TX_BUF(i)	(0x0000 + (udi_ubit32_t)(i) * 0x800)
#define RX_BUF(i)	(0x1000 + (udi_ubit32_t)(i) * 0x800)
#define R_MDIOADDR	0x07e4
#define  MDIOADDR_READ	0x400
#define R_MDIOWR	0x07e8
#define R_MDIORD	0x07ec
#define R_MDIOCTRL	0x07f0
#define  MDIO_BUSY	0x1
#define  MDIO_ENABLE	0x8
#define R_TPLR(i)	(TX_BUF(i) + 0x7f4)	/* length without checksum */
#define R_GIE		0x07f8
#define  GIE_BIT	31
#define R_TSR(i)	(TX_BUF(i) + 0x7fc)
#define  TSR_BUSY	0x1UL		/* write: send */
#define  TSR_PROGRAM	0x2UL		/* the buffer has the station address */
#define  TSR_IE		0x8UL
#define  TSR_ACTIVE	0x80000000UL	/* keeps what software writes: a frame was
					 * given and its interrupt not seen yet */
#define  TSR_RESERVED	0x7fffffe0UL
#define R_RSR(i)	(RX_BUF(i) + 0x7fc)
#define  RSR_DONE	0x1UL		/* a frame is there. 0: take the next */
#define  RSR_IE		0x8UL		/* that of ping is for both */
#define  RSR_BITS	4
#define R_END		0x2000

/* PHY, from IEEE 802.3 clause 22 */
#define MII_BMCR	0
#define  BMCR_100	0x2000
#define  BMCR_ANEN	0x1000
#define  BMCR_ANRESTART	0x0200
#define MII_BMSR	1
#define  BMSR_ESTATEN	0x0100		/* knows 1000 Mbit/s */
#define  BMSR_ACOMP	0x0020
#define  BMSR_LINK	0x0004		/* stays 0 after a loss until read */
#define MII_PHYID1	2
#define MII_ANAR	4
#define  AN_802_3	0x0001
#define  AN_10		0x0020
#define  AN_10_FULL	0x0040
#define  AN_100		0x0080
#define  AN_100_FULL	0x0100
#define MII_ANLPAR	5
#define MII_CTRL1000	9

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

#define MAX_BUFS	2
#define N_TX_CBS	8

#define MIN_FRAME	14
#define PAD_FRAME	60		/* without checksum */
#define MAX_FRAME	1514
#define VLAN_TAG	4
#define FCS		4
#define MAX_RX		(MAX_FRAME + VLAN_TAG + FCS)
#define HEAD		64		/* is copied first. The headers are in it */

#define EVENT_CBS	4
#define TICK_MS		500
#define STALLED		4		/* ticks without a frame sent */
#define NO_PHY		0xff

/* intr_result */
#define EV_TX		1
#define EV_RX		2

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
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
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

#define MAX_ENTRIES	80	/* a start needs 12, and 45 for the PHY */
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

/* What the flows do with status registers: write to one, then read. An offset of
 * 0 leaves out that part. */
struct tx_access {
	udi_ubit32_t	len_at, len, give, look_at, seen;
};
static udi_pio_trans_t tx_list[] = {
	IMM(R6, 0), LDM(R6, R0),
	SKIPNZ(R0), BR(1),
	IMM(R6, 4), LDM(R6, R1), OUTR(R1, R0),
	ADDI(R0, R_TSR(0) - R_TPLR(0)),
	IMM(R6, 8), LDM(R6, R1), OUTR(R1, R0),
	LABEL(1),
	IMM(R6, 12), LDM(R6, R0),
	SKIPNZ(R0), ENDI(0),
	INR(R1, R0), IMM(R6, 16), STM(R6, R1),
	ENDI(0)
};

struct rx_access {
	udi_ubit32_t	give_at, give, look_at, seen, look_at2, seen2;
};
static udi_pio_trans_t rx_list[] = {
	IMM(R6, 0), LDM(R6, R0),
	IMM(R6, 4), LDM(R6, R1),
	SKIPZ(R0), OUTR(R1, R0),
	IMM(R6, 8), LDM(R6, R0),
	INR(R1, R0), IMM(R6, 12), STM(R6, R1),
	IMM(R6, 16), LDM(R6, R0),
	SKIPNZ(R0), ENDI(0),
	INR(R1, R0), IMM(R6, 20), STM(R6, R1),
	ENDI(0)
};

/* Words between data, at the offset mem in this structure, and a buffer. */
struct copy {
	udi_ubit32_t	at, words, mem;
	udi_ubit32_t	data[(MAX_RX + 3) / 4];
};
#define COPY_DATA	12
#define L_OUT		0
#define L_IN		1
#define COPY(op)	IMM(R3, 0), LDM(R3, R1), IMM(R3, 4), LDM(R3, R2), \
			IMM(R3, 8), LDM(R3, R0), \
			{ (op), B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R0, 1, R1, 1, R2) }
static udi_pio_trans_t copy_list[] = {
	COPY(UDI_PIO_REP_OUT_IND), ENDI(0),
	LABEL(L_IN),
	COPY(UDI_PIO_REP_IN_IND), ENDI(0)
};

/*
 * Interrupt preprocessing. Label 0 arms and touches nothing. The core sends a pulse
 * for each frame, so there is nothing to acknowledge. A frame that has arrived is
 * the driver's until it has read it, and one that was sent is marked as seen here.
 * A core without second buffers reads as 0 there.
 */
#define SENT(i, l)	IN4(R0, R_TSR(i)), MOV(R1, R0), SHR(R1, 31), \
			SKIPNZ(R1), BR(l), \
			MOV(R1, R0), ANDI(R1, TSR_BUSY), SKIPZ(R1), BR(l), \
			SHL(R0, 1), SHR(R0, 1), OUT4(R0, R_TSR(i)), \
			ORI(R2, EV_TX), \
			LABEL(l)
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), BR(9),
	LABEL(1), LABEL(2), LABEL(3),
	/* off, or all ones? */
	IN4(R0, R_GIE), MOV(R1, R0), SHR(R1, GIE_BIT), SKIPNZ(R1), BR(8),
	SHL(R0, 1), SKIPZ(R0), BR(8),
	IMM(R2, 0),
	SENT(0, 10),
	SENT(1, 11),
	IN4(R0, R_RSR(0)), IN4(R1, R_RSR(1)),
	{ UDI_PIO_OR + R0, B4, R1 }, ANDI(R0, RSR_DONE),
	SKIPZ(R0), ORI(R2, EV_RX),
	SKIPNZ(R2), BR(8),
	{ UDI_PIO_END, B2, R2 },
	LABEL(8), IMM(R0, UDI_INTR_UNCLAIMED),
	LABEL(9), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/* ---- region data ------------------------------------------------------------------ */

enum {	C_IDLE, C_PROBE, C_START, C_STOP, C_LINK, C_QUIT };

#define REQ_LINK	0x1
#define REQ_RESET	0x2

typedef struct rdata {
	udi_init_context_t	init;		/* the environment's, not zero */

	/* bind */
	udi_channel_event_cb_t	*bound_cb;
	udi_cb_t	*bus_gcb;		/* bound to the bus */
	udi_mgmt_cb_t	*unbind_mgmt;
	udi_boolean_t	have_path, tick_on, attached;
	udi_boolean_t	probed;			/* the registers answer */
	udi_buf_path_t	path;
	udi_pio_handle_t regs, tx_regs, rx_regs, bufs, intr_regs;
	udi_channel_t	intr_channel;
	udi_ubit8_t	n_event_cbs, step;
	udi_ubit8_t	attr[64];

	/* control blocks */
	udi_cb_t	*ctrl_gcb, *tx_gcb, *rx_gcb, *status_gcb, *tick_gcb;

	/* what the node says */
	udi_boolean_t	big;
	udi_ubit32_t	reg_size, base;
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
	udi_boolean_t	full;			/* the core is built for it */

	/* NIC */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_nic_cb_t	*enable_cb;		/* waits for its start */
	udi_nic_cb_t	*start_cb;		/* the start that runs is for it */
	udi_nic_cb_t	*unbind_cb;
	udi_boolean_t	bound, enabled;
	udi_boolean_t	up;			/* the data path may run */
	udi_boolean_t	link, link_told, telling;

	/* transmit. The buffers are used in turn */
	udi_nic_tx_cb_t	*tx_free;
	udi_nic_tx_cb_t	*tx_head, *tx_tail;	/* have no buffer yet */
	udi_nic_tx_cb_t	*tx_cb[MAX_BUFS];
	struct tx_access *tx_acc;
	struct copy	*tx_copy;
	udi_ubit16_t	tx_len;
	udi_ubit8_t	n_tx, n_tx_cbs;
	udi_ubit8_t	tx_cons, tx_used;	/* the oldest, and how many */
	udi_ubit32_t	tx_done;		/* frames, never reset. tx_cons
						 * stays 0 with one buffer */
	udi_ubit32_t	tx_seen;		/* tx_done at the last tick */
	udi_ubit8_t	stalled;		/* ticks without progress */
	udi_boolean_t	tx_busy, tx_again, tx_check;

	/* receive */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;
	struct rx_access *rx_acc;
	struct copy	*rx_copy;
	udi_ubit16_t	rx_len;
	udi_ubit8_t	n_rx;
	udi_ubit8_t	rx_next;		/* buffer to look at first */
	udi_boolean_t	rx_search;		/* rx_len is only the most */
	udi_boolean_t	rx_busy, rx_again;

	udi_ubit32_t	tx_packets, rx_packets, tx_errors, rx_errors;
	udi_ubit32_t	tx_discards, resets, n_intr;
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

/* A management frame takes 26 us at 2.5 MHz. */
static void
op_mdio(rdata_t *rd)
{
	op_write(rd, R_MDIOCTRL, MDIO_ENABLE | MDIO_BUSY);
	op_poll(rd, R_MDIOCTRL, MDIO_BUSY, 0);
}

static void
op_phy_write(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	op_write(rd, R_MDIOADDR, (udi_ubit32_t)rd->phy << 5 | reg);
	op_write(rd, R_MDIOWR, v);
	op_mdio(rd);
}

static udi_ubit16_t
op_phy_read(rdata_t *rd, udi_ubit32_t reg)
{
	op_write(rd, R_MDIOADDR, MDIOADDR_READ | (udi_ubit32_t)rd->phy << 5 | reg);
	op_mdio(rd);
	return op_read(rd, R_MDIORD);
}

/* As far off as it goes: no interrupt, and nothing on its way out. The receiver
 * fills its buffers and stops by itself. */
static void
op_quiet(rdata_t *rd)
{
	unsigned int i;

	op_write(rd, R_GIE, 0);
	op_write(rd, R_RSR(0), 0);
	for (i = 0; i < rd->n_tx; i++)
		op_poll(rd, R_TSR(i), TSR_BUSY, 0);
}

/* Four bytes in the order of the buffers, as a register's value. */
static udi_ubit32_t
word(rdata_t *rd, udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c, udi_ubit32_t d)
{
	return rd->big ? a << 24 | b << 16 | c << 8 | d :
		d << 24 | c << 16 | b << 8 | a;
}

static void
op_start(rdata_t *rd)
{
	const udi_ubit8_t *m = rd->mac;

	/* the station address goes through a buffer */
	op_write(rd, TX_BUF(0), word(rd, m[0], m[1], m[2], m[3]));
	op_write(rd, TX_BUF(0) + 4, word(rd, m[4], m[5], 0, 0));
	op_write(rd, R_TPLR(0), 6);
	op_write(rd, R_TSR(0), TSR_PROGRAM | TSR_BUSY);
	op_poll(rd, R_TSR(0), TSR_PROGRAM | TSR_BUSY, 0);
	op_write(rd, R_TSR(0), TSR_IE);
	if (rd->n_tx == 2)
		op_write(rd, R_TSR(1), TSR_IE);
	/* what is there came before the start */
	if (rd->n_rx == 2)
		op_write(rd, R_RSR(1), 0);
	op_write(rd, R_RSR(0), RSR_IE);
	op_write(rd, R_GIE, 1UL << GIE_BIT);
}

/* Offer 10 and 100 Mbit/s in the only duplex mode that the core has. The PHY is
 * not reset: that would undo what firmware set for the board. */
static void
op_phy_setup(rdata_t *rd)
{
	op_phy_write(rd, MII_ANAR, AN_802_3 |
		     (rd->full ? AN_10_FULL | AN_100_FULL : AN_10 | AN_100));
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
 * What op_phy_status() has read: the best that both ends offer, or what is set if
 * there is no negotiation. The core follows the PHY's clock and needs not know the
 * speed. Without a PHY there is nothing to ask, so the link is up.
 */
static void
link_eval(rdata_t *rd)
{
	udi_ubit32_t bmsr, bmcr, both, mbps = 100;
	udi_boolean_t up = TRUE;

	if (rd->phy != NO_PHY) {
		bmsr = value(rd, 0) & 0xffff;
		bmcr = value(rd, 1) & 0xffff;
		both = value(rd, 2) & value(rd, 3);
		up = bmsr != 0xffff && (bmsr & BMSR_LINK) != 0;
		if (!(bmcr & BMCR_ANEN)) {
			mbps = bmcr & BMCR_100 ? 100 : 10;
		} else {
			if (!(both & (AN_100 | AN_100_FULL)))
				mbps = 10;
			if (!(both & (AN_10 | AN_10_FULL | AN_100 | AN_100_FULL)) ||
			    !(bmsr & BMSR_ACOMP))
				up = FALSE;
		}
	}
	if (up != rd->link)
		udi_debug_printf("emaclite: link %s\n", !up ? "down" :
				 mbps == 100 ? "100 Mbit/s" : "10 Mbit/s");
	rd->link = up;
	rd->mbps = mbps;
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

/* The node's address, or a local one. What firmware set cannot be read. */
static void
choose_address(rdata_t *rd)
{
	udi_ubit8_t *m = rd->mac;

	if (!good_address(m)) {
		m[0] = 0x02;
		m[1] = 0x0c;
		m[2] = (udi_ubit8_t)(rd->base >> 24);
		m[3] = (udi_ubit8_t)(rd->base >> 16);
		m[4] = (udi_ubit8_t)(rd->base >> 8);
		m[5] = 0x01;
		udi_debug_printf("emaclite: the node has no address\n");
	}
	udi_memcpy(rd->factory_mac, m, 6);
	udi_debug_printf("emaclite: %02x:%02x:%02x:%02x:%02x:%02x, %d and %d "
			 "buffers\n", m[0], m[1], m[2], m[3], m[4], m[5],
			 (int)rd->n_tx, (int)rd->n_rx);
}

/* The core has no register that identifies it. Reserved bits that are 0, and a
 * register and memory that keep what is written, have to do. */
#define TRY_LEN		0x25aUL
#define TRY_WORD	0x5aa5c396UL

static void
probe_step(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t id;

	switch (rd->cstep++) {
	case 0:			/* look, but do not touch */
		op_begin(rd);
		rd->got[0] = op_read(rd, R_TSR(0));
		rd->got[1] = op_read(rd, R_RSR(0));
		rd->got[2] = op_read(rd, R_GIE);
		op_run(rd);
		return;
	case 1:
		if ((value(rd, 0) & TSR_RESERVED) || value(rd, 1) >> RSR_BITS ||
		    (value(rd, 2) & ~(1UL << GIE_BIT)))
			break;
		op_begin(rd);
		op_quiet(rd);
		op_write(rd, R_TPLR(0), TRY_LEN);
		op_write(rd, TX_BUF(0), TRY_WORD);
		op_write(rd, TX_BUF(0) + 4, ~TRY_WORD & 0xffffffffUL);
		rd->got[0] = op_read(rd, R_TPLR(0));
		rd->got[1] = op_read(rd, TX_BUF(0));
		rd->got[2] = op_read(rd, TX_BUF(0) + 4);
		op_run(rd);
		return;
	case 2:
		if (st != UDI_OK || value(rd, 0) != TRY_LEN ||
		    value(rd, 1) != TRY_WORD ||
		    value(rd, 2) != (~TRY_WORD & 0xffffffffUL))
			break;
		rd->probed = TRUE;
		choose_address(rd);
		phy_try(rd);
		return;
	default:
		id = value(rd, 0) & 0xffff;
		if (st == UDI_OK && id != 0 && id != 0xffff) {
			rd->phy_1000 = (value(rd, 1) & BMSR_ESTATEN) != 0;
			udi_debug_printf("emaclite: PHY %d\n", (int)rd->phy);
		} else if (st == UDI_OK && rd->phy < rd->phy_last) {
			rd->phy++;
			phy_try(rd);
			return;
		} else {
			/* the management bus is an option of the core */
			rd->phy = NO_PHY;
			udi_debug_printf("emaclite: no PHY to ask, so the link "
					 "counts as up\n");
		}
		rd->cop = C_IDLE;
		bind_intr(rd);
		return;
	}
	rd->cop = C_IDLE;
	bind_fail(rd, "no such MAC there", UDI_STAT_CANNOT_BIND);
}

/* ---- CTRL: start and stop ------------------------------------------------------------------- */

/* Give back what is in the buffers, and with all set what waits for it. */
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

/* Also the way out of an error. */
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
		rd->tx_cons = rd->stalled = 0;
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
			udi_debug_printf("emaclite: start failed\n");
		rd->want_stop = TRUE;	/* tick() tries again */
	} else {
		rd->phy_set_up = TRUE;
		link_eval(rd);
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
		op_run(rd);
		return;
	}
	if (st != UDI_OK)
		udi_debug_printf("emaclite: no answer to the stop\n");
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
		link_eval(rd);
		link_tell(rd);
		tx_start(rd);
	}
	ctrl_next(rd);
}

static void
ctrl_step(rdata_t *rd, udi_status_t st)
{
	switch (rd->cop) {
	case C_PROBE:	probe_step(rd, st); break;
	case C_START:	start_step(rd, st); break;
	case C_LINK:	link_step(rd, st); break;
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

/* The frame is in its buffer, the newest one in use. */
static void
tx_give(rdata_t *rd)
{
	unsigned int i = (rd->tx_cons + rd->tx_used - 1U) % rd->n_tx;

	if (!rd->up) {			/* tx_flush() takes it back */
		tx_step(rd);
		return;
	}
	rd->tx_acc->len_at = R_TPLR(i);
	rd->tx_acc->len = rd->tx_len;
	/* Only ping needs the interrupt bit. In QEMU both do. */
	rd->tx_acc->give = TSR_ACTIVE | TSR_IE | TSR_BUSY;
	rd->tx_acc->look_at = 0;
	udi_pio_trans(tx_given, rd->tx_gcb, rd->tx_regs, 0, NULL, rd->tx_acc);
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
		/* The buffer has something else in it. Do not send that. */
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

/* Copy the frame to the next buffer. There is one. */
static void
tx_put(rdata_t *rd, udi_nic_tx_cb_t *cb)
{
	udi_size_t len = cb->tx_buf->buf_size;
	unsigned int i = (rd->tx_cons + rd->tx_used) % rd->n_tx;
	udi_ubit8_t *p = (udi_ubit8_t *)rd->tx_copy->data;

	rd->tx_cb[i] = cb;
	rd->tx_used++;
	udi_buf_read(cb->tx_buf, 0, len, p);
	if (len < PAD_FRAME) {
		udi_memset(p + len, 0, PAD_FRAME - len);
		len = PAD_FRAME;
	}
	rd->tx_len = (udi_ubit16_t)len;
	rd->tx_copy->at = TX_BUF(i);
	rd->tx_copy->words = (udi_ubit32_t)(len + 3) / 4;
	rd->tx_copy->mem = COPY_DATA;
	udi_pio_trans(tx_copied, rd->tx_gcb, rd->bufs, L_OUT, NULL, rd->tx_copy);
}

/* The oldest buffer's status has been read. It has no errors to tell. */
static void
tx_looked(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_nic_tx_cb_t *cb;

	(void)buf;
	(void)result;
	if (st == UDI_OK && !(rd->tx_acc->seen & TSR_BUSY) && rd->up) {
		cb = rd->tx_cb[rd->tx_cons];
		rd->tx_cb[rd->tx_cons] = NULL;
		rd->tx_cons = (udi_ubit8_t)((rd->tx_cons + 1) % rd->n_tx);
		rd->tx_used--;
		rd->tx_done++;
		rd->tx_packets++;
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
		rd->tx_acc->len_at = 0;
		rd->tx_acc->look_at = R_TSR(rd->tx_cons);
		udi_pio_trans(tx_looked, rd->tx_gcb, rd->tx_regs, 0, NULL,
			      rd->tx_acc);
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

/* The buffer goes back to the core in the transaction that looks for the next frame.
 * The core fills the two in turn. */
static void
rx_next(rdata_t *rd)
{
	rd->rx_acc->give_at = R_RSR(rd->rx_next);
	rd->rx_acc->give = rd->rx_next == 0 ? RSR_IE : 0;
	rd->rx_next = (udi_ubit8_t)((rd->rx_next + 1) % rd->n_rx);
	rx_look(rd);
}

static void
rx_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;
	udi_nic_rx_cb_t *cb = UDI_MCB(gcb, udi_nic_rx_cb_t);

	cb->rx_buf = buf;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = *(udi_ubit8_t *)rd->rx_copy->data & 1 ?
		UDI_NIC_RX_BROADCAST : UDI_NIC_RX_EXACT;
	if (!rd->enabled) {
		/* The client wants no more frames. The next enable uses this
		 * control block again, or nic_unbound() frees it. */
		cb->chain = rd->rx_head;
		if (rd->rx_head == NULL)
			rd->rx_tail = cb;
		rd->rx_head = cb;
	} else {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	}
	rx_next(rd);
}

/* The checksum over a frame and its checksum gives the same value for all frames.
 * So the first place where it does is the end. */
#define CRC_RESIDUE	0xdebb20e3UL

static udi_ubit16_t
find_end(const udi_ubit8_t *p)
{
	static const udi_ubit32_t table[16] = {		/* four bits at a time */
		0x00000000UL, 0x1db71064UL, 0x3b6e20c8UL, 0x26d930acUL,
		0x76dc4190UL, 0x6b6b51f4UL, 0x4db26158UL, 0x5005713cUL,
		0xedb88320UL, 0xf00f9344UL, 0xd6d6a3e8UL, 0xcb61b38cUL,
		0x9b64c2b0UL, 0x86d3d2d4UL, 0xa00ae278UL, 0xbdbdf21cUL
	};
	udi_ubit32_t crc = 0xffffffffUL;
	unsigned int i;

	for (i = 0; i < MAX_RX; i++) {
		crc ^= p[i];
		crc = crc >> 4 ^ table[crc & 15];
		crc = crc >> 4 ^ table[crc & 15];
		if (crc == CRC_RESIDUE && i + 1 >= PAD_FRAME + FCS)
			return (udi_ubit16_t)(i + 1 - FCS);
	}
	return 0;
}

/*
 * How long the frame at p is, without checksum, from its first HEAD bytes. The core
 * does not tell, but the common protocols do. For the others the answer is 0, and
 * find_end() looks for the checksum. Too much is told as MAX_RX.
 */
static udi_ubit16_t
frame_length(const udi_ubit8_t *p)
{
	udi_ubit32_t type = (udi_ubit32_t)p[12] << 8 | p[13], at = 14, n;

	if (type == 0x8100) {
		type = (udi_ubit32_t)p[16] << 8 | p[17];
		at += VLAN_TAG;
	}
	if (type == 0x0800)			/* IPv4 */
		n = (udi_ubit32_t)p[at + 2] << 8 | p[at + 3];
	else if (type == 0x86dd)		/* IPv6 */
		n = 40 + ((udi_ubit32_t)p[at + 4] << 8 | p[at + 5]);
	else if (type == 0x0806)		/* ARP */
		n = 28;
	else if (type <= 1500)			/* IEEE 802.3 */
		n = type;
	else
		return 0;
	if (n > 1500)
		return MAX_RX;
	n += at;
	return (udi_ubit16_t)(n < PAD_FRAME ? PAD_FRAME : n);
}

/* All of the frame is in memory. Hand it to the client. */
static void
rx_deliver(rdata_t *rd)
{
	const udi_ubit8_t *p = (const udi_ubit8_t *)rd->rx_copy->data;
	udi_nic_rx_cb_t *cb = rd->rx_head;

	/* QEMU's model stores no checksum. */
	if (rd->rx_search && (rd->rx_len = find_end(p)) == 0)
		rd->rx_len = MAX_FRAME;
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
	struct copy *c = rd->rx_copy;

	(void)buf;
	(void)result;
	if (c->mem == COPY_DATA && st == UDI_OK) {	/* the head */
		rd->rx_len = frame_length((const udi_ubit8_t *)c->data);
		rd->rx_search = rd->rx_len == 0;
		if (rd->rx_search)
			rd->rx_len = MAX_RX;
		else if (rd->rx_len == MAX_RX)
			st = UDI_STAT_DATA_ERROR;
		if (st == UDI_OK && rd->rx_len > HEAD) {
			c->at += HEAD;
			c->mem += HEAD;
			c->words = (rd->rx_len - HEAD + 3U) / 4;
			udi_pio_trans(rx_copied, gcb, rd->bufs, L_IN, NULL, c);
			return;
		}
	}
	if (st != UDI_OK) {		/* what is there is no frame */
		rd->rx_errors++;
		rx_next(rd);
		return;
	}
	rx_deliver(rd);
}

#define HAS_FRAME(rsr)	(((rsr) & RSR_DONE) && (rsr) >> RSR_BITS == 0)

static void
rx_looked(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	struct rx_access *a = rd->rx_acc;

	(void)buf;
	(void)result;
	/* After a start nobody knows which buffer is the next. */
	if (st == UDI_OK && !HAS_FRAME(a->seen) && HAS_FRAME(a->seen2)) {
		rd->rx_next ^= 1;
		a->seen = a->seen2;
	}
	/* nd_rx_rdy() goes on if there is nowhere to put it */
	if (st != UDI_OK || !rd->up || !HAS_FRAME(a->seen) || rd->rx_head == NULL) {
		rx_ended(rd);
		return;
	}
	rd->rx_copy->at = RX_BUF(rd->rx_next);
	rd->rx_copy->words = HEAD / 4;
	rd->rx_copy->mem = COPY_DATA;
	udi_pio_trans(rx_copied, gcb, rd->bufs, L_IN, NULL, rd->rx_copy);
}

static void
rx_look(rdata_t *rd)
{
	rd->rx_acc->look_at = R_RSR(rd->rx_next);
	rd->rx_acc->look_at2 = rd->n_rx == 2 ? R_RSR(rd->rx_next ^ 1) : 0;
	rd->rx_acc->seen2 = 0;
	udi_pio_trans(rx_looked, rd->rx_gcb, rd->rx_regs, 0, NULL, rd->rx_acc);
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
	rd->rx_acc->give_at = 0;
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

/* An interrupt that finds no control block is lost, so each event looks at all
 * buffers. */
static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);
	rd->n_intr++;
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
	if (rd->tx_used == 0 || rd->tx_done != rd->tx_seen || !rd->link)
		rd->stalled = 0;
	else if (++rd->stalled >= STALLED) {
		udi_debug_printf("emaclite: nothing is sent, starting again\n");
		rd->stalled = 0;
		request(rd, REQ_RESET);
		return;
	}
	rd->tx_seen = rd->tx_done;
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
	cb->rx_hw_threshold = 16;	/* one frame each. They come in bursts */
	cb->capabilities = 0;
	cb->max_perfect_multicast = 0;
	cb->max_total_multicast = 0;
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
	udi_ubit8_t a[6];

	switch (cb->command) {
	/* turning off what cannot be on */
	case UDI_NIC_PROMISC_OFF:
	case UDI_NIC_ALLMULTI_OFF:
		udi_nsr_ctrl_ack(cb, UDI_OK);
		return;
	case UDI_NIC_HW_RESET:
		break;
	case UDI_NIC_SET_CURR_MAC:
		udi_memset(a, 0, 6);
		if (len >= 6)
			udi_buf_read(cb->data_buf, 0, 6, a);
		if (good_address(a))
			udi_memcpy(rd->mac, a, 6);
		else
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(ctrl_mac_written, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->factory_mac, 6, cb->data_buf, 0, len,
			      rd->path);
		return;
	default:			/* and the core has no filter to set */
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	udi_nsr_ctrl_ack(cb, st);
	/* An enable that is under way may have used the old address already. */
	if (st == UDI_OK)
		request(rd, REQ_RESET);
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
	cb->rx_overrun = 0;		/* the core does not tell */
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

	udi_debug_printf("emaclite: bind failed: %s\n", why);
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
	rd->regs = rd->tx_regs = rd->rx_regs = rd->bufs = rd->intr_regs =
		UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->mbps = 100;
	rd->full = TRUE;
	rd->n_tx = rd->n_rx = 1;
	rd->phy_last = 31;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bufs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->bufs = h;
	ctrl_start(rd, C_PROBE);
}

/* The order in which a word has the same bytes in the processor's memory. */
static udi_ubit8_t
own_order(void)
{
	udi_ubit32_t one = 1;

	return *(udi_ubit8_t *)&one ? UDI_PIO_LITTLE_ENDIAN : UDI_PIO_BIG_ENDIAN;
}

static void
rx_regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->rx_regs = h;
	udi_pio_map(bufs_mapped, gcb, 0, 0, R_END, copy_list, NELEM(copy_list),
		    (udi_ubit16_t)(UDI_PIO_STRICTORDER | own_order()), 0, 0);
}

static udi_ubit16_t
pio_order(rdata_t *rd)
{
	return (udi_ubit16_t)(UDI_PIO_STRICTORDER | (rd->big ?
			      UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN));
}

static void
tx_regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->tx_regs = h;
	udi_pio_map(rx_regs_mapped, gcb, 0, 0, R_END, rx_list, NELEM(rx_list),
		    pio_order(rd), 0, 0);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_pio_map(tx_regs_mapped, gcb, 0, 0, R_END, tx_list, NELEM(tx_list),
		    pio_order(rd), 0, 0);
}

/* The attributes of the node. Those that begin with the driver's name are its own
 * (PROVENANCE.md). */
static const char *const attr_names[] = {
	"plat_reg0_size", "plat_reg0_base", "plat_big_endian",
	"emaclite_mac_address", "emaclite_tx_ping_pong", "emaclite_rx_ping_pong",
	"emaclite_half_duplex", "emaclite_phy_addr"
};

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_boolean_t bytes = type == UDI_ATTR_ARRAY8;
	udi_boolean_t yes = type == UDI_ATTR_BOOLEAN && len == 1 && rd->attr[0];
	udi_ubit32_t v = number || (bytes && len == 8) ?
		UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->step) {
	case 0:	rd->reg_size = v; break;
	case 1:	rd->base = v; break;
	case 2:	rd->big = yes; break;
	case 3:
		if (bytes && len == 6)
			udi_memcpy(rd->mac, rd->attr, 6);
		break;
	case 4:	rd->n_tx = yes ? 2 : 1; break;
	case 5:	rd->n_rx = yes ? 2 : 1; break;
	case 6:	rd->full = !yes; break;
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
	udi_pio_map(regs_mapped, gcb, 0, 0, R_END, vm_list, NELEM(vm_list),
		    pio_order(rd), 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	switch (rd->step++) {
	case 0:
		rd->tx_acc = mem;
		udi_mem_alloc(got_mem, gcb, sizeof (struct rx_access),
			      UDI_MEM_MOVABLE);
		return;
	case 1:
		rd->rx_acc = mem;
		udi_mem_alloc(got_mem, gcb, sizeof (struct copy), UDI_MEM_MOVABLE);
		return;
	case 2:
		rd->tx_copy = mem;
		udi_mem_alloc(got_mem, gcb, sizeof (struct copy), UDI_MEM_MOVABLE);
		return;
	default:
		rd->rx_copy = mem;
		rd->step = 0;
		udi_instance_attr_get(got_attr, gcb, attr_names[0], 0, rd->attr,
				      sizeof (rd->attr));
	}
}

static void
got_vm(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->vm = mem;
	rd->step = 0;
	udi_mem_alloc(got_mem, gcb, sizeof (struct tx_access), UDI_MEM_MOVABLE);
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
	udi_dma_constraints_free(constraints);		/* the core has no DMA */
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

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->tx_regs);
	udi_pio_unmap(rd->rx_regs);
	udi_pio_unmap(rd->bufs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_mem_free(rd->vm);
	udi_mem_free(rd->tx_acc);
	udi_mem_free(rd->rx_acc);
	udi_mem_free(rd->tx_copy);
	udi_mem_free(rd->rx_copy);
	for (i = 0; own_gcb(rd, i) != NULL; i++)
		if (*own_gcb(rd, i) != NULL)
			udi_cb_free(*own_gcb(rd, i));
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind_mgmt = NULL;
	udi_debug_printf("emaclite: unbound, %u frames sent, %u received, %u "
			 "and %u errors\n", (unsigned)rd->tx_packets,
			 (unsigned)rd->rx_packets, (unsigned)rd->tx_errors,
			 (unsigned)rd->rx_errors);
	udi_debug_printf("emaclite: %u interrupts, %u resets\n",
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
