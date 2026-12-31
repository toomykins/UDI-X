/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ctucan/ctucan.c -- UDI driver for the PCI card with two CTU CAN
 * FD cores (1760:ff00), a udi_gio provider with one child per core. The
 * operations are in drivers/common/can/can_gio.h. Written from the data sheet
 * of the core. See PROVENANCE.md. One region, strict C90.
 *
 * Each core runs one PIO trans list at a time and pump() picks the next one.
 * The cores share the interrupt line. Preprocessing switches off the
 * interrupts of the cores that have one pending and reports which they are.
 * L_SERVICE then acknowledges, collects the state and takes one received
 * frame. It repeats while there are frames and room for them, and L_ENABLE
 * switches the interrupts on again. Without room the frames stay in the
 * core's own buffer of several kilobytes.
 *
 * One frame at a time is in TXT buffer 1, so that frames stay in order.
 * Nothing but success ends its transmission on the bus, so a timer aborts it
 * after a second.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "can_gio.h"
#include "timing.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5

#define MAX_CORES	2
#define TX_QUEUE	8	/* WRITEs waiting behind the current one */
#define RX_QUEUE	16	/* READs waiting for a frame */
#define CTL_QUEUE	4	/* START, STOP and STATUS */
#define RING		32	/* received frames without a READ */
#define EVENT_CBS	4	/* at most two are in use, one per core */

#define TICK_NS		10000000UL	/* 10 ms */
#define TX_TICKS	100	/* a frame may take a second */
#define ABORT_TICKS	20	/* and its end 200 ms */

/* ---- registers ----------------------------------------------------------- */

/* BAR 0: the bus bridge of the FPGA */
#define BR_ID		0x0000	/* 0xC000000n: n cores */
#define BR_IRQ_ENABLE	0x4050	/* bit 0: the cores' interrupt to PCI */
#define BR_SIZE		0x4054

/* BAR 1: the cores. Offsets in each. */
#define CORE_SIZE	0x4000
#define CORE_USED	0x500
#define C_ID		0x00	/* version, device ID */
#define C_MODE		0x04	/* MODE, SETTINGS << 16 */
#define C_STATUS	0x08
#define C_COMMAND	0x0C
#define C_INT_STAT	0x10	/* write 1 to clear */
#define C_INT_ENA_SET	0x14	/* read: what is enabled */
#define C_INT_ENA_CLR	0x18
#define C_INT_MASK_SET	0x1C	/* masked causes do not reach INT_STAT */
#define C_INT_MASK_CLR	0x20
#define C_BTR		0x24
#define C_BTR_FD	0x28
#define C_FAULT		0x2C	/* limits, FAULT_STATE << 16 */
#define C_ERRORS	0x30	/* REC, TEC << 16 */
#define C_RX_STATUS	0x68
#define C_RX_DATA	0x6C
#define C_TX_STATUS	0x70
#define C_TX_COMMAND	0x74
#define C_TX_PRIORITY	0x78
#define C_SSP		0x80	/* TRV_DELAY, SSP_CFG << 16 */
#define C_TXT1		0x100

#define CORE_ID		0xCAFD

#define MODE_RST	0x1
#define MODE_BMM	0x2		/* bus monitoring */
#define MODE_FDE	0x10		/* CAN FD */
#define MODE_RXBAM	0x200		/* reading RX_DATA takes the word */
#define MODE_ENA	0x400000UL
#define MODE_PEX	0x1000000UL	/* tolerate newer frames */
#define MODE_TBFBO	0x2000000UL	/* bus-off ends transmissions */

#define STATUS_EWL	0x40
#define CMD_RRB		0x4		/* empty the receive buffer */
#define CMD_CDO		0x8		/* clear the overrun flag */

#define INT_RX		0x001
#define INT_EWL		0x004
#define INT_OVERRUN	0x008
#define INT_FCS		0x010		/* the error state has changed */
#define INT_TXB		0x800		/* a transmission has ended */
#define INT_ALL		0xFFF
#define INTS		(INT_RX | INT_EWL | INT_OVERRUN | INT_FCS | INT_TXB)

#define FAULT_ERA	0x10000UL
#define FAULT_ERP	0x20000UL
#define FAULT_BOF	0x40000UL

#define RXS_FRAMES	0x7FF0

#define TXC_READY	0x102		/* for TXT buffer 1 */
#define TXC_ABORT	0x104

/* states of a TXT buffer, 0 if it does not exist */
#define TXT_RDY		1
#define TXT_TRAN	2
#define TXT_ABTP	3
#define TXT_TOK		4
#define TXT_PER		9

/* the first word of a frame in the buffers */
#define FMT_DLC		0x0F
#define FMT_RTR		0x20
#define FMT_IDE		0x40
#define FMT_FDF		0x80
#define FMT_BRS		0x200
#define FMT_ESI		0x400
#define FMT_WORDS	11		/* shift: words that follow, 5 bits */
#define FRAME_WORDS	20
#define HEAD_WORDS	4		/* format, identifier, timestamp */

/* ---- PIO ----------------------------------------------------------------- */

/* words of the trans memory */
#define M_ID		0	/* out */
#define M_BTR		1	/* in */
#define M_BTR_FD	2
#define M_SSP		3
#define M_MODE		4
#define M_ROOM		5	/* in: 0 if no frame may be taken */
#define M_ISR		6	/* out */
#define M_TX		7
#define M_FAULT		8
#define M_ERRORS	9
#define M_STATUS	10
#define M_RXS		11
#define M_RXN		12	/* out: words in M_FRAME */
#define M_TXN		13	/* in: words in M_TXFRAME */
#define M_FRAME		14
#define M_TXFRAME	(M_FRAME + FRAME_WORDS)
#define M_WORDS		(M_TXFRAME + FRAME_WORDS)

#define RXN_BAD		0xFF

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
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define AND(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NEG }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* memory word <-> register r, through R6 */
#define LDW(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STW(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }
#define PUT(reg, w)	LDW(R1, w), OUT(R1, reg)
#define GET(w, reg)	IN(R1, reg), STW(w, R1)

#define L_START		1
#define L_STOP		2
#define L_ENABLE	3
#define L_SEND		4
#define L_ABORT		5
#define L_SERVICE	6
#define L_PROBE		7

#define L_NO_RX		20
#define L_BAD_RX	21
#define L_FREE		22	/* L_FREE + 7 is the last one */

/*
 * The model in QEMU connects both cores to one interrupt line without an OR.
 * Whichever core was written last sets the line's level, so a write to one
 * core can hide the interrupt of the other. Every list that writes to
 * registers therefore ends by looking at the other core (o). If that has an
 * interrupt pending, a write of 0 to INT_ENA_SET, which has no effect on
 * the core itself, restores the line.
 */
#define KICK(o, label) \
	IN(R0, (o) + C_INT_STAT), IN(R1, (o) + C_INT_ENA_SET), AND(R0, R1), \
	SKIPNZ(R0), BR(label), \
	IMM(R0, 0), OUT(R0, (o) + C_INT_ENA_SET), \
	LABEL(label)

#define CORE_LIST(c, o) { \
	LABEL(L_PROBE), \
	IMM(R0, MODE_RST), OUT(R0, (c) + C_MODE), \
	GET(M_ID, (c) + C_ID), \
	KICK(o, L_FREE), \
	ENDI(0), \
	\
	LABEL(L_START), \
	IMM(R0, MODE_RST), OUT(R0, (c) + C_MODE), \
	GET(M_ID, (c) + C_ID), \
	IMM(R0, INT_ALL & ~INTS), OUT(R0, (c) + C_INT_MASK_SET), \
	PUT((c) + C_BTR, M_BTR), \
	PUT((c) + C_BTR_FD, M_BTR_FD), \
	PUT((c) + C_SSP, M_SSP), \
	IMM(R0, 1), OUT(R0, (c) + C_TX_PRIORITY), \
	PUT((c) + C_MODE, M_MODE), \
	IMM(R0, INTS), OUT(R0, (c) + C_INT_ENA_SET), \
	KICK(o, L_FREE + 1), \
	ENDI(0), \
	\
	LABEL(L_STOP), \
	IMM(R0, INT_ALL), OUT(R0, (c) + C_INT_ENA_CLR), \
	IMM(R0, MODE_RXBAM), OUT(R0, (c) + C_MODE), \
	IMM(R0, INT_ALL), OUT(R0, (c) + C_INT_STAT), \
	KICK(o, L_FREE + 2), \
	ENDI(0), \
	\
	LABEL(L_ENABLE), \
	IMM(R0, INTS), OUT(R0, (c) + C_INT_ENA_SET), \
	KICK(o, L_FREE + 3), \
	ENDI(0), \
	\
	LABEL(L_SEND), \
	LDW(R2, M_TXN), IMM(R3, M_TXFRAME * 4), IMM(R4, (c) + C_TXT1), \
	{ UDI_PIO_REP_OUT_IND, B4, \
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R4, 1, R2) }, \
	IMM(R0, TXC_READY), OUT(R0, (c) + C_TX_COMMAND), \
	KICK(o, L_FREE + 4), \
	ENDI(0), \
	\
	LABEL(L_ABORT), \
	IMM(R0, TXC_ABORT), OUT(R0, (c) + C_TX_COMMAND), \
	GET(M_TX, (c) + C_TX_STATUS), \
	KICK(o, L_FREE + 5), \
	ENDI(0), \
	\
	LABEL(L_SERVICE), \
	IMM(R0, 0), STW(M_RXN, R0), \
	IN(R2, (c) + C_INT_STAT), STW(M_ISR, R2), \
	SKIPNEG(R2), BR(L_SERVICE + 100), \
	ENDI(0),				/* all ones: gone */ \
	LABEL(L_SERVICE + 100), \
	/* the flag first, as it would set the interrupt again */ \
	MOV(R0, R2), ANDI(R0, INT_OVERRUN), \
	SKIPNZ(R0), BR(L_SERVICE + 101), \
	IMM(R0, CMD_CDO), OUT(R0, (c) + C_COMMAND), \
	LABEL(L_SERVICE + 101), \
	OUT(R2, (c) + C_INT_STAT), \
	GET(M_TX, (c) + C_TX_STATUS), \
	GET(M_FAULT, (c) + C_FAULT), \
	GET(M_ERRORS, (c) + C_ERRORS), \
	GET(M_STATUS, (c) + C_STATUS), \
	GET(M_RXS, (c) + C_RX_STATUS), \
	ANDI(R1, RXS_FRAMES), SKIPNZ(R1), BR(L_NO_RX), \
	LDW(R0, M_ROOM), SKIPNZ(R0), BR(L_NO_RX), \
	IN(R2, (c) + C_RX_DATA), STW(M_FRAME, R2), \
	SHR(R2, FMT_WORDS), ANDI(R2, 0x1F),	/* words to come */ \
	MOV(R0, R2), ADDI(R0, MINUS(HEAD_WORDS - 1)), \
	SKIPNNEG(R0), BR(L_BAD_RX), \
	MOV(R0, R2), ADDI(R0, MINUS(FRAME_WORDS)), \
	SKIPNEG(R0), BR(L_BAD_RX), \
	MOV(R5, R2), IMM(R3, (M_FRAME + 1) * 4), IMM(R4, (c) + C_RX_DATA), \
	{ UDI_PIO_REP_IN_IND, B4, \
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R3, 1, R4, 0, R5) }, \
	ADDI(R2, 1), STW(M_RXN, R2), \
	BR(L_NO_RX), \
	LABEL(L_BAD_RX),			/* lost: start afresh */ \
	IMM(R0, CMD_RRB), OUT(R0, (c) + C_COMMAND), \
	IMM(R0, RXN_BAD), STW(M_RXN, R0), \
	LABEL(L_NO_RX), \
	KICK(o, L_FREE + 6), \
	ENDI(0) \
}

/* first core, second core, and a card with only one */
static udi_pio_trans_t core0_list[] = CORE_LIST(0, CORE_SIZE);
static udi_pio_trans_t core1_list[] = CORE_LIST(CORE_SIZE, 0);
static udi_pio_trans_t single_list[] = CORE_LIST(0, 0);

/*
 * Interrupt preprocessing. If core c has an enabled interrupt pending, switch
 * its interrupts off and set its bit in R2. All ones is an absent device.
 */
#define CHECK(c, bit, label) \
	IN(R0, (c) + C_INT_STAT), IN(R1, (c) + C_INT_ENA_SET), AND(R0, R1), \
	SKIPNZ(R0), BR(label), \
	SKIPNNEG(R0), BR(label), \
	IMM(R1, INT_ALL), OUT(R1, (c) + C_INT_ENA_CLR), \
	ORI(R2, bit), \
	LABEL(label)

#define INTR_LIST(checks) { \
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */ \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0), \
	LABEL(1), LABEL(2), LABEL(3), \
	IMM(R2, 0), \
	checks, \
	SKIPNZ(R2), BR(9), \
	{ UDI_PIO_END, B2, R2 }, \
	LABEL(9), \
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0), \
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 }, \
	ENDI(0) \
}

/* Core 0 twice: the write to core 1 can hide its interrupt, see KICK. */
#define CHECK_BOTH \
	CHECK(0, 1, 10), CHECK(CORE_SIZE, 2, 11), CHECK(0, 1, 12)
#define CHECK_ONE \
	CHECK(0, 1, 10)

static udi_pio_trans_t intr_both_list[] = INTR_LIST(CHECK_BOTH);
static udi_pio_trans_t intr_one_list[] = INTR_LIST(CHECK_ONE);

#define L_BR_PROBE	1
#define L_BR_ON		2
#define L_BR_OFF	3

/* L_BR_PROBE returns the number of cores. */
static udi_pio_trans_t bridge_list[] = {
	LABEL(L_BR_PROBE),
	IN(R0, BR_ID), MOV(R1, R0), SHR(R1, 28),
	ADDI(R1, MINUS(0xC)), SKIPNZ(R1), BR(10),
	ENDI(0),
	LABEL(10),
	ANDI(R0, 0xF), { UDI_PIO_END, B2, R0 },
	LABEL(L_BR_ON),
	IN(R0, BR_IRQ_ENABLE), ORI(R0, 1), OUT(R0, BR_IRQ_ENABLE),
	ENDI(0),
	LABEL(L_BR_OFF),
	IMM(R0, 0), OUT(R0, BR_IRQ_ENABLE),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state --------------------------------------------------------------- */

/* the trans list that is running */
enum { IO_NONE, IO_PROBE, IO_START, IO_STOP, IO_ENABLE, IO_SEND, IO_ABORT,
       IO_SERVICE };
/* the frame in c->tx */
enum { TX_SEND,			/* to be given to the core */
       TX_WIRE,			/* the core has it */
       TX_PAUSE,		/* returned unsent, try again soon */
       TX_ABORT };		/* the core is to give it up */
/* a STATUS request: needs fresh registers, waits for them, has them */
enum { FRESH_NO, FRESH_ASKED, FRESH_YES };

typedef struct {
	udi_ubit8_t	size;
	udi_ubit8_t	b[CAN_FD_FRAME_SIZE];
} record_t;

/* requests in order */
typedef struct {
	udi_gio_xfer_cb_t *cb[RX_QUEUE];
	udi_ubit8_t	head, n;
} queue_t;

struct rdata;

typedef struct {
	struct rdata	*rd;
	udi_ubit8_t	index;

	udi_cb_t	*io_gcb, *timer_gcb;
	udi_pio_handle_t regs;
	udi_ubit32_t	*mem;
	record_t	*ring;		/* RING entries */
	udi_ubit8_t	ring_head, ring_n;

	int		io;
	udi_boolean_t	pumping, again;
	udi_boolean_t	timer_on;

	udi_boolean_t	on;		/* between START and STOP */
	udi_boolean_t	leaving;	/* STOP or unbind has begun */
	udi_boolean_t	joined;		/* has been on the bus since START */
	udi_boolean_t	bus_off;
	udi_boolean_t	dead;		/* does not answer */
	udi_boolean_t	fd, listen;
	udi_ubit32_t	filter_id, filter_mask;

	udi_boolean_t	service;	/* an interrupt was reported */
	udi_boolean_t	irq_off;	/* ... and waits for L_ENABLE */
	udi_boolean_t	rx_more;	/* frames left in the core */
	udi_boolean_t	look;		/* run L_ABORT */

	udi_boolean_t	child_bound;
	udi_gio_bind_cb_t *child_unbind;

	queue_t		txq, rxq, ctlq;
	udi_gio_xfer_cb_t *tx;
	int		tx_state;
	udi_ubit16_t	tx_ticks;	/* since the first TX_SEND */
	udi_ubit16_t	abort_ticks;
	udi_boolean_t	delivering;
	udi_gio_xfer_cb_t *copying;	/* a READ in udi_buf_write() */
	int		fresh;
	udi_boolean_t	ctl_copying;	/* the STATUS at the head as well */

	udi_ubit32_t	count[CAN_STATUS_SIZE / 4];	/* as CAN_T_* */
	udi_ubit8_t	status[CAN_STATUS_SIZE];
	udi_ubit8_t	rec[CAN_FD_FRAME_SIZE];
} core_t;

typedef struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_pio_handle_t bridge;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	running;
	udi_ubit8_t	n_cores, setup, enum_pos;
	core_t		core[MAX_CORES];
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

static void pump(core_t *c);
static void deliver(core_t *c);
static void teardown(rdata_t *rd);
static void setup_core(rdata_t *rd);

static core_t *
core_of(udi_cb_t *gcb)
{
	chan_t *ch = gcb->context;

	return &((rdata_t *)ch->rdata)->core[ch->child_ID];
}

static udi_ubit32_t
get32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	b[0] = (udi_ubit8_t)(v & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 8 & 0xFF);
	b[2] = (udi_ubit8_t)(v >> 16 & 0xFF);
	b[3] = (udi_ubit8_t)(v >> 24 & 0xFF);
}

#define COUNT(c, field)	((c)->count[(field) / 4]++)

/* ---- queues -------------------------------------------------------------- */

static udi_boolean_t
enqueue(queue_t *q, udi_ubit8_t limit, udi_gio_xfer_cb_t *cb)
{
	if (q->n >= limit)
		return FALSE;
	q->cb[(q->head + q->n) % RX_QUEUE] = cb;
	q->n++;
	return TRUE;
}

static udi_gio_xfer_cb_t *
head(const queue_t *q)
{
	return q->n != 0 ? q->cb[q->head] : NULL;
}

static udi_gio_xfer_cb_t *
dequeue(queue_t *q)
{
	udi_gio_xfer_cb_t *cb = head(q);

	if (cb != NULL) {
		q->head = (udi_ubit8_t)((q->head + 1) % RX_QUEUE);
		q->n--;
	}
	return cb;
}

static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static void
flush(queue_t *q, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb;

	while ((cb = dequeue(q)) != NULL)
		udi_gio_xfer_nak(cb, st);
}

/* ---- frames -------------------------------------------------------------- */

static const udi_ubit8_t dlc_len[16] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
};

/* Is the record a frame that this controller can send now? */
static udi_status_t
check_record(const core_t *c, const udi_ubit8_t *b, udi_size_t size)
{
	udi_ubit32_t id = get32(b);
	udi_ubit32_t allowed = CAN_ID_REMOTE | CAN_ID_EXTENDED |
		(id & CAN_ID_EXTENDED ? CAN_ID_EXT_MASK : CAN_ID_STD_MASK);
	udi_ubit8_t len = b[CAN_F_LEN], flags = b[CAN_F_FLAGS];
	int i;

	if ((id & ~allowed) != 0 || b[CAN_F_RESERVED] != 0 ||
	    b[CAN_F_RESERVED + 1] != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (flags & CAN_FLAG_FD) {
		if (size != CAN_FD_FRAME_SIZE || (id & CAN_ID_REMOTE) ||
		    (flags & ~(CAN_FLAG_FD | CAN_FLAG_BRS)))
			return UDI_STAT_NOT_UNDERSTOOD;
		for (i = 0; i < 16 && dlc_len[i] != len; i++)
			;
		if (i == 16)
			return UDI_STAT_NOT_UNDERSTOOD;
		return c->fd ? UDI_OK : UDI_STAT_NOT_SUPPORTED;
	}
	return size == CAN_FRAME_SIZE && len <= CAN_MAX_LEN && flags == 0 ?
	       UDI_OK : UDI_STAT_NOT_UNDERSTOOD;
}

/* Lay out the frame of c->tx for L_SEND. */
static void
encode(core_t *c)
{
	udi_ubit32_t *w = &c->mem[M_TXFRAME];
	udi_ubit8_t *b = c->rec;
	udi_ubit32_t id, fmt;
	udi_ubit8_t len, dlc, i;

	udi_memset(b, 0, sizeof c->rec);
	udi_buf_read(c->tx->data_buf, 0, c->tx->data_buf->buf_size, b);
	id = get32(b);
	len = b[CAN_F_LEN];
	for (dlc = 0; dlc_len[dlc] != len; dlc++)
		;
	fmt = dlc;
	if (id & CAN_ID_EXTENDED)
		fmt |= FMT_IDE;
	if (id & CAN_ID_REMOTE) {
		fmt |= FMT_RTR;
		len = 0;
	}
	if (b[CAN_F_FLAGS] & CAN_FLAG_FD)
		fmt |= FMT_FDF;
	if (b[CAN_F_FLAGS] & CAN_FLAG_BRS)
		fmt |= FMT_BRS;
	w[0] = fmt;
	w[1] = id & CAN_ID_EXTENDED ? id & CAN_ID_EXT_MASK :
	       (id & CAN_ID_STD_MASK) << 18;
	w[2] = w[3] = 0;		/* no time: at once */
	for (i = len; i % 4 != 0; i++)
		b[CAN_F_DATA + i] = 0;
	for (i = 0; i < len; i += 4)
		w[HEAD_WORDS + i / 4] = get32(&b[CAN_F_DATA + i]);
	c->mem[M_TXN] = (udi_ubit32_t)HEAD_WORDS + (len + 3) / 4;
}

/* Put the frame that L_SERVICE has read into the ring, if it is wanted. */
static void
decode(core_t *c)
{
	const udi_ubit32_t *w = &c->mem[M_FRAME];
	udi_ubit32_t fmt = w[0], id;
	record_t *r = &c->ring[(c->ring_head + c->ring_n) % RING];
	udi_ubit8_t len = dlc_len[fmt & FMT_DLC], flags = 0, i;
	udi_boolean_t fd = (fmt & FMT_FDF) != 0;

	if (fmt & FMT_IDE)
		id = (w[1] & CAN_ID_EXT_MASK) | CAN_ID_EXTENDED;
	else
		id = w[1] >> 18 & CAN_ID_STD_MASK;
	if (fd) {
		if (!c->fd)
			return;
		flags = CAN_FLAG_FD;
		if (fmt & FMT_BRS)
			flags |= CAN_FLAG_BRS;
		if (fmt & FMT_ESI)
			flags |= CAN_FLAG_ESI;
	} else {
		if (len > CAN_MAX_LEN)
			len = CAN_MAX_LEN;
		if (fmt & FMT_RTR)
			id |= CAN_ID_REMOTE;
	}
	if ((id ^ c->filter_id) & c->filter_mask)
		return;
	r->size = fd ? CAN_FD_FRAME_SIZE : CAN_FRAME_SIZE;
	udi_memset(r->b, 0, sizeof r->b);
	put32(r->b, id);
	r->b[CAN_F_LEN] = len;
	r->b[CAN_F_FLAGS] = flags;
	if (!(id & CAN_ID_REMOTE)) {
		if (HEAD_WORDS + (len + 3U) / 4 > c->mem[M_RXN]) {
			udi_debug_printf("udi_ctucan: a frame without its data\n");
			return;
		}
		for (i = 0; i < len; i++)
			r->b[CAN_F_DATA + i] = (udi_ubit8_t)
				(w[HEAD_WORDS + i / 4] >> i % 4 * 8 & 0xFF);
	}
	c->ring_n++;
	COUNT(c, CAN_T_RECEIVED);
}

/* ---- answering READ and STATUS ------------------------------------------- */

static void
delivered(udi_cb_t *gcb, udi_buf_t *buf)
{
	core_t *c = core_of(gcb);
	udi_gio_xfer_cb_t *cb = c->copying;

	c->copying = NULL;
	c->ring_head = (udi_ubit8_t)((c->ring_head + 1) % RING);
	c->ring_n--;
	cb->data_buf = buf;
	answer(cb, c->child_unbind == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	deliver(c);
	pump(c);			/* there is room again */
}

/* Give the oldest frame to the oldest READ, one after the other. */
static void
deliver(core_t *c)
{
	const record_t *r;

	if (c->delivering)
		return;			/* the loop below goes on */
	c->delivering = TRUE;
	while (c->copying == NULL && c->ring_n != 0 && c->rxq.n != 0 &&
	       c->child_unbind == NULL) {
		c->copying = dequeue(&c->rxq);
		r = &c->ring[c->ring_head];
		udi_buf_write(delivered, UDI_GCB(c->copying), r->b, r->size,
			      c->copying->data_buf, 0,
			      c->copying->data_buf->buf_size, c->rd->path);
	}
	c->delivering = FALSE;
}

static void
status_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	core_t *c = core_of(gcb);
	udi_gio_xfer_cb_t *cb = dequeue(&c->ctlq);

	c->ctl_copying = FALSE;
	cb->data_buf = buf;
	answer(cb, c->child_unbind == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	pump(c);
}

static void
answer_status(core_t *c)
{
	udi_gio_xfer_cb_t *cb = head(&c->ctlq);
	udi_ubit32_t errors = c->on ? c->mem[M_ERRORS] : 0;
	udi_ubit32_t state;
	udi_ubit8_t i;

	c->fresh = FRESH_NO;
	if (!c->on)
		state = CAN_STATE_STOPPED;
	else if (c->dead)
		state = CAN_STATE_FAULT;
	else if (c->bus_off)
		state = CAN_STATE_BUS_OFF;
	else if ((c->mem[M_FAULT] & FAULT_ERP) || (c->mem[M_STATUS] & STATUS_EWL))
		state = CAN_STATE_WARNING;
	else
		state = CAN_STATE_ACTIVE;
	c->count[CAN_T_STATE / 4] = state;
	c->count[CAN_T_RX_ERRORS / 4] = c->dead ? 0 : errors & 0x1FF;
	c->count[CAN_T_TX_ERRORS / 4] = c->dead ? 0 : errors >> 16 & 0x1FF;
	for (i = 0; i < CAN_STATUS_SIZE / 4; i++)
		put32(&c->status[i * 4], c->count[i]);
	c->ctl_copying = TRUE;
	/* may call back before it returns: nothing after this */
	udi_buf_write(status_copied, UDI_GCB(cb), c->status, CAN_STATUS_SIZE,
		      cb->data_buf, 0, cb->data_buf->buf_size, c->rd->path);
}

/* ---- the engine ---------------------------------------------------------- */

static void tick(udi_cb_t *gcb);
static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
start_timer(core_t *c)
{
	udi_time_t t;

	if (c->timer_on)
		return;
	t.seconds = 0;
	t.nanoseconds = TICK_NS;
	c->timer_on = TRUE;
	udi_timer_start(tick, c->timer_gcb, t);
}

static void
io(core_t *c, int what, udi_index_t label)
{
	c->io = what;
	/* may call back before it returns: nothing after this */
	udi_pio_trans(io_done, c->io_gcb, c->regs, label, NULL, c->mem);
}

/* End the current transmission. */
static void
tx_done(core_t *c, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = c->tx;

	c->tx = NULL;
	c->look = FALSE;
	if (st == UDI_OK)
		COUNT(c, CAN_T_SENT);
	else if (st == UDI_STAT_TIMEOUT)
		COUNT(c, CAN_T_TIMEOUTS);
	answer(cb, st);
}

/* Nothing can be sent before STOP and START. */
static void
tx_fail(core_t *c)
{
	if (c->tx != NULL)
		tx_done(c, UDI_STAT_HW_PROBLEM);
	flush(&c->txq, UDI_STAT_HW_PROBLEM);
}

static void
died(core_t *c)
{
	udi_debug_printf("udi_ctucan: core %d does not answer\n", (int)c->index);
	c->dead = TRUE;
	tx_fail(c);
}

static void
tick(udi_cb_t *gcb)
{
	core_t *c = gcb->context;

	c->timer_on = FALSE;
	if (c->tx == NULL)
		return;
	c->tx_ticks++;
	switch (c->tx_state) {
	case TX_PAUSE:
		if (c->tx_ticks >= TX_TICKS)
			tx_done(c, UDI_STAT_TIMEOUT);
		else
			c->tx_state = TX_SEND;
		break;
	case TX_WIRE:
		if (c->tx_ticks >= TX_TICKS)
			c->look = TRUE;
		break;
	case TX_ABORT:
		c->abort_ticks++;
		c->look = TRUE;
		break;
	default:
		break;
	}
	if (c->tx != NULL)
		start_timer(c);
	pump(c);
}

/* An absent device reads as all ones, or as zero in some machines. No core
 * is without TXT buffer 1. */
static udi_boolean_t
absent(const core_t *c)
{
	udi_ubit32_t s = c->mem[M_TX] & 0xF;

	return s == 0 || s == 0xF;
}

/* L_SERVICE or L_ABORT has read the state of the TXT buffer. */
static void
tx_check(core_t *c)
{
	udi_ubit32_t s = c->mem[M_TX] & 0xF;

	if (c->tx == NULL || (c->tx_state != TX_WIRE && c->tx_state != TX_ABORT))
		return;
	switch (s) {
	case TXT_TOK:
		tx_done(c, UDI_OK);
		return;
	case TXT_RDY:
	case TXT_TRAN:
	case TXT_ABTP:
		if (c->tx_state != TX_ABORT || c->abort_ticks < ABORT_TICKS)
			return;
		if (c->leaving)			/* L_STOP cuts it off */
			tx_done(c, UDI_STAT_TERMINATED);
		else
			died(c);
		return;
	default:
		if (c->tx_state == TX_ABORT)
			tx_done(c, c->leaving ? UDI_STAT_TERMINATED :
				UDI_STAT_TIMEOUT);
		else if (s == TXT_PER)
			tx_done(c, UDI_STAT_HW_PROBLEM);
		else			/* e.g. not on the bus yet */
			c->tx_state = TX_PAUSE;
		return;
	}
}

static void
serviced(core_t *c)
{
	udi_ubit32_t fault = c->mem[M_FAULT];

	if (c->mem[M_ISR] == 0xFFFFFFFFUL || absent(c)) {
		died(c);
		return;
	}
	if (c->mem[M_ISR] & INT_OVERRUN)
		COUNT(c, CAN_T_OVERRUNS);
	c->rx_more = (c->mem[M_RXS] & RXS_FRAMES) != 0;
	if (c->mem[M_RXN] == RXN_BAD) {
		udi_debug_printf("udi_ctucan: receive buffer out of step\n");
		c->rx_more = FALSE;
	} else if (c->mem[M_RXN] != 0) {
		if ((c->mem[M_RXS] & RXS_FRAMES) == 0x10)
			c->rx_more = FALSE;	/* that was the only one */
		decode(c);
	}
	/* Bus-off is also the state between START and the first idle bus. */
	if (fault & (FAULT_ERA | FAULT_ERP))
		c->joined = TRUE;
	tx_check(c);
	if (c->joined && (fault & FAULT_BOF) && !c->bus_off) {
		udi_debug_printf("udi_ctucan: core %d is bus-off\n", (int)c->index);
		c->bus_off = TRUE;
		tx_fail(c);
	}
	/* Last: this can call pump(), which may start the next frame. The TXT
	 * buffer state in c->mem would then be taken for that frame's. */
	deliver(c);
}

static void
start(core_t *c)
{
	udi_gio_xfer_cb_t *cb = head(&c->ctlq);
	udi_ubit8_t *b = c->rec;
	udi_ubit32_t btr, btr_fd, rate, data_rate, mode;

	udi_buf_read(cb->data_buf, 0, CAN_START_SIZE, b);
	rate = get32(b + CAN_S_BITRATE);
	data_rate = get32(b + CAN_S_DATA_BITRATE);
	mode = get32(b + CAN_S_MODE);
	btr = ctucan_btr(rate);
	/* without FD the data rate has no effect, but the register needs one */
	btr_fd = ctucan_btr_fd(data_rate != 0 ? data_rate : 2000000UL);
	if (btr == 0 || btr_fd == 0 || (data_rate != 0 && data_rate < rate) ||
	    (mode & ~(udi_ubit32_t)CAN_MODE_LISTEN_ONLY)) {
		answer(dequeue(&c->ctlq), UDI_STAT_NOT_SUPPORTED);
		pump(c);
		return;
	}
	c->fd = data_rate != 0;
	c->listen = (mode & CAN_MODE_LISTEN_ONLY) != 0;
	c->filter_id = get32(b + CAN_S_FILTER_ID);
	c->filter_mask = get32(b + CAN_S_FILTER_MASK);
	c->ring_n = 0;
	c->joined = c->bus_off = c->dead = c->leaving = FALSE;
	c->service = c->irq_off = c->rx_more = c->look = FALSE;
	c->fresh = FRESH_NO;
	c->mem[M_BTR] = btr;
	c->mem[M_BTR_FD] = btr_fd;
	c->mem[M_SSP] = ctucan_ssp(btr_fd) << 16;
	c->mem[M_MODE] = MODE_ENA | MODE_TBFBO | MODE_RXBAM |
		(c->fd ? MODE_FDE : MODE_PEX) | (c->listen ? MODE_BMM : 0);
	io(c, IO_START, L_START);
}

/* Off the bus: START and an unbind go ahead only here. */
static void
step_off(core_t *c)
{
	udi_gio_bind_cb_t *u = c->child_unbind;
	udi_gio_xfer_cb_t *cb;

	if (c->copying != NULL || c->ctl_copying)
		return;
	if (u != NULL) {
		c->child_unbind = NULL;
		c->ring_n = 0;
		flush(&c->rxq, UDI_STAT_TERMINATED);
		flush(&c->ctlq, UDI_STAT_TERMINATED);
		udi_gio_unbind_ack(u);
		return;
	}
	cb = head(&c->ctlq);
	if (cb == NULL)
		return;
	if (cb->op == CAN_OP_START) {
		start(c);
	} else if (cb->op == CAN_OP_STATUS) {
		answer_status(c);
	} else {
		udi_gio_xfer_ack(dequeue(&c->ctlq));
		c->again = TRUE;
	}
}

/* On the bus: start the most urgent trans list, if there is one. */
static void
step_on(core_t *c)
{
	udi_gio_xfer_cb_t *cb = head(&c->ctlq);

	if (cb != NULL && cb->op == CAN_OP_START) {
		udi_gio_xfer_nak(dequeue(&c->ctlq), UDI_STAT_INVALID_STATE);
		c->again = TRUE;
		return;
	}
	if (!c->leaving && (c->child_unbind != NULL ||
			    (cb != NULL && cb->op == CAN_OP_STOP))) {
		c->leaving = TRUE;
		flush(&c->txq, UDI_STAT_TERMINATED);
		if (c->tx != NULL && c->tx_state == TX_WIRE)
			c->look = TRUE;
		else if (c->tx != NULL && c->tx_state != TX_ABORT)
			tx_done(c, UDI_STAT_TERMINATED);
	}
	if (c->look) {
		c->look = FALSE;
		if (c->tx_state == TX_WIRE) {
			c->tx_state = TX_ABORT;
			c->abort_ticks = 0;
		}
		io(c, IO_ABORT, L_ABORT);
		return;
	}
	if (c->leaving) {
		if (c->tx == NULL)
			io(c, IO_STOP, L_STOP);
		return;				/* or the timer goes on */
	}
	if (cb != NULL && !c->ctl_copying && (c->dead || c->fresh == FRESH_YES)) {
		answer_status(c);
		return;
	}
	if (c->dead)
		return;
	if (c->tx == NULL && c->txq.n != 0) {
		c->tx = dequeue(&c->txq);
		c->tx_state = TX_SEND;
		c->tx_ticks = 0;
	}
	/* Before L_SERVICE, so that heavy reception does not stop it. */
	if (c->tx != NULL && c->tx_state == TX_SEND) {
		encode(c);
		c->tx_state = TX_WIRE;
		start_timer(c);
		io(c, IO_SEND, L_SEND);
		return;
	}
	if (c->service || (c->rx_more && c->ring_n < RING) ||
	    (cb != NULL && c->fresh == FRESH_NO && !c->ctl_copying)) {
		c->service = FALSE;
		if (cb != NULL && !c->ctl_copying)
			c->fresh = FRESH_ASKED;
		c->mem[M_ROOM] = c->ring_n < RING;
		io(c, IO_SERVICE, L_SERVICE);
		return;
	}
	if (c->irq_off) {
		c->irq_off = FALSE;
		io(c, IO_ENABLE, L_ENABLE);
	}
}

/* Do what is to be done next. Callbacks can be immediate, so this loops
 * instead of recursing. */
static void
pump(core_t *c)
{
	if (c->pumping) {
		c->again = TRUE;
		return;
	}
	c->pumping = TRUE;
	do {
		c->again = FALSE;
		if (c->io != IO_NONE)
			break;
		if (c->on)
			step_on(c);
		else
			step_off(c);
	} while (c->again);
	c->pumping = FALSE;
}

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_ctucan: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	core_t *c = gcb->context;
	rdata_t *rd = c->rd;
	udi_ubit32_t id;
	int was = c->io;

	(void)buf;
	(void)result;
	c->io = IO_NONE;
	switch (was) {
	case IO_PROBE:
		id = c->mem[M_ID];
		if (st != UDI_OK || (id & 0xFFFF) != CORE_ID || id >> 24 != 2) {
			udi_debug_printf("udi_ctucan: core %d has ID %08x\n",
					 (int)c->index, (unsigned)id);
			bind_fail(rd, "not a CTU CAN FD core of version 2",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_debug_printf("udi_ctucan: core %d, version %d.%d\n",
				 (int)c->index, (int)(id >> 24),
				 (int)(id >> 16 & 0xFF));
		rd->setup++;
		setup_core(rd);
		return;
	case IO_START:
		if (st == UDI_OK && (c->mem[M_ID] & 0xFFFF) == CORE_ID)
			c->on = TRUE;
		else
			st = UDI_STAT_HW_PROBLEM;
		answer(dequeue(&c->ctlq), st);
		break;
	case IO_STOP:
		c->on = c->leaving = FALSE;
		if (c->timer_on)
			udi_timer_cancel(c->timer_gcb);
		c->timer_on = FALSE;
		if (head(&c->ctlq) != NULL && head(&c->ctlq)->op == CAN_OP_STOP &&
		    c->child_unbind == NULL)
			udi_gio_xfer_ack(dequeue(&c->ctlq));
		break;
	case IO_ABORT:
		if (st != UDI_OK || absent(c)) {
			died(c);
			break;
		}
		if ((c->mem[M_TX] & 0xF) == TXT_TOK && !c->leaving)
			udi_debug_printf("udi_ctucan: sent without an interrupt\n");
		tx_check(c);
		break;
	case IO_SERVICE:
		if (c->fresh == FRESH_ASKED)
			c->fresh = FRESH_YES;
		if (st != UDI_OK)
			died(c);
		else
			serviced(c);
		break;
	default:				/* IO_SEND, IO_ENABLE */
		if (st != UDI_OK)
			died(c);
		break;
	}
	pump(c);
}

/* ---- interrupts ---------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t cores = cb->intr_result;
	udi_ubit8_t i;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	for (i = 0; i < rd->n_cores; i++) {
		if (!(cores >> i & 1))
			continue;
		rd->core[i].service = rd->core[i].irq_off = TRUE;
		if (rd->core[i].on)
			pump(&rd->core[i]);
	}
}

/* ---- bind, in the order of the functions --------------------------------- */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->bridge = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->core[0].regs = rd->core[1].regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bridge_probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t cores)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	if (st != UDI_OK || cores == 0) {
		bind_fail(rd, "no cores on this card", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (cores > MAX_CORES) {
		udi_debug_printf("udi_ctucan: only %d of %d cores are used\n",
				 MAX_CORES, (int)cores);
		cores = MAX_CORES;
	}
	rd->n_cores = (udi_ubit8_t)cores;
	setup_core(rd);
}

static void
bridge_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->bridge = h;
	udi_pio_trans(bridge_probed, gcb, h, L_BR_PROBE, NULL, NULL);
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
	udi_dma_constraints_free(constraints);
	rd->bus_gcb = UDI_GCB(cb);
	udi_pio_map(bridge_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0, BR_SIZE, bridge_list,
		    NELEM(bridge_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
core_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	core_t *c = &rd->core[rd->setup];

	c->regs = h;
	io(c, IO_PROBE, L_PROBE);
}

static void
got_ring(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t size = (rd->n_cores - 1) * CORE_SIZE + CORE_USED;
	udi_pio_trans_t *list = rd->n_cores == 1 ? single_list :
		rd->setup == 0 ? core0_list : core1_list;

	rd->core[rd->setup].ring = mem;
	udi_pio_map(core_mapped, gcb, UDI_PCI_BAR_1, 0, size, list,
		    NELEM(core0_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->core[rd->setup].mem = mem;
	udi_mem_alloc(got_ring, gcb, RING * sizeof (record_t), 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	core_t *c = &rd->core[rd->setup];

	new_cb->context = c;
	if (c->io_gcb == NULL) {
		c->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	c->timer_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t one = rd->n_cores == 1;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_1, 0,
		    (rd->n_cores - 1) * CORE_SIZE + CORE_USED,
		    one ? intr_one_list : intr_both_list,
		    one ? NELEM(intr_one_list) : NELEM(intr_both_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* Prepare core number rd->setup. io_done() counts it and comes back. */
static void
setup_core(rdata_t *rd)
{
	core_t *c;

	if (rd->setup == rd->n_cores) {
		udi_buf_path_alloc(got_path, rd->bus_gcb);
		return;
	}
	c = &rd->core[rd->setup];
	c->rd = rd;
	c->index = rd->setup;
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

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
bridge_on(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		bind_fail(rd, "no access to the card", st);
		return;
	}
	rd->running = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS)
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
	else
		udi_pio_trans(bridge_on, gcb, rd->bridge, L_BR_ON, NULL, NULL);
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

/* ---- unbind -------------------------------------------------------------- */

/* The clients have unbound before, so every core is off the bus. */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
bridge_off(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	udi_cb_alloc(got_detach, gcb, CB_INTR_DETACH, gcb->channel);
}

static void
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	leave_bus(rd);
}

static void
teardown(rdata_t *rd)
{
	rd->running = FALSE;
	if (rd->intr_attached)
		udi_pio_trans(bridge_off, rd->bus_gcb, rd->bridge, L_BR_OFF, NULL, NULL);
	else
		leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	core_t *c;
	int i;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->bridge);
	udi_pio_unmap(rd->intr_regs);
	for (i = 0; i < MAX_CORES; i++) {
		c = &rd->core[i];
		udi_pio_unmap(c->regs);
		if (c->mem != NULL)
			udi_mem_free(c->mem);
		if (c->ring != NULL)
			udi_mem_free(c->ring);
		if (c->io_gcb != NULL)
			udi_cb_free(c->io_gcb);
		if (c->timer_gcb != NULL)
			udi_cb_free(c->timer_gcb);
	}
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_ctucan: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider ---------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	core_t *c = core_of(UDI_GCB(cb));

	if (!c->rd->running || c->child_bound || c->child_unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	c->child_bound = TRUE;
	udi_gio_bind_ack(cb, CAN_FD_FRAME_SIZE, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	core_t *c = core_of(UDI_GCB(cb));

	c->child_bound = FALSE;
	c->child_unbind = cb;		/* step_off() answers it */
	pump(c);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	core_t *c = core_of(UDI_GCB(cb));
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_OK;
	queue_t *q = &c->ctlq;
	udi_ubit8_t limit = CTL_QUEUE;

	switch (cb->op) {
	case UDI_GIO_OP_WRITE:
		q = &c->txq;
		limit = TX_QUEUE;
		if (len != CAN_FRAME_SIZE && len != CAN_FD_FRAME_SIZE) {
			st = UDI_STAT_NOT_UNDERSTOOD;
			break;
		}
		if (!c->on || c->leaving || c->listen) {
			st = UDI_STAT_INVALID_STATE;
			break;
		}
		udi_buf_read(cb->data_buf, 0, len, c->rec);
		st = check_record(c, c->rec, len);
		if (st == UDI_OK && (c->bus_off || c->dead))
			st = UDI_STAT_HW_PROBLEM;
		break;
	case UDI_GIO_OP_READ:
		q = &c->rxq;
		limit = RX_QUEUE;
		if (len < CAN_FD_FRAME_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case CAN_OP_START:
		if (len != CAN_START_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case CAN_OP_STOP:
		if (len != 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case CAN_OP_STATUS:
		if (len != CAN_STATUS_SIZE)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st == UDI_OK && !c->child_bound)
		st = UDI_STAT_TERMINATED;
	if (st == UDI_OK && !enqueue(q, limit, cb))
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	if (q == &c->rxq)
		deliver(c);
	else
		pump(c);
}

/* ---- management ---------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
attr_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!rd->running || rd->enum_pos >= rd->n_cores) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		attr_string(&cb->attr_list[0], "gio_type", CAN_GIO_TYPE);
		attr_string(&cb->attr_list[1], "address_locator",
			    rd->enum_pos == 0 ? "0" : "1");
		cb->attr_valid_length = 2;
		cb->child_ID = rd->enum_pos++;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the cores never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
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
	teardown(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------- */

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
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
