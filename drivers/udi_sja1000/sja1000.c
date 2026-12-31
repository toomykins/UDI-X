/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sja1000/sja1000.c -- UDI driver for PCI cards with NXP (Philips)
 * SJA1000 CAN controllers: Kvaser PCIcan, Advantech PCM-3680I and MIOe-3680.
 * Each controller is a udi_gio provider with the operations and frames of
 * ../common/can/can_gio.h. See PROVENANCE.md. One region, strict C90.
 *
 * All controllers of a card share one interrupt line, and on the Advantech
 * cards each has its own BAR, while an interrupt handler can reach only one.
 * So the handler closes a gate for the whole card, in PCI configuration space
 * or in Kvaser's PCI bridge. The region then does this, one trans list at a
 * time (step()):
 *   1. service every controller, again and again until none has news, but
 *      not for ever on a busy bus;
 *   2. start frames that wait;
 *   3. open the gate;
 *   4. look at every status register once more. A register read in 1 can
 *      withdraw an interrupt that another controller has just raised: QEMU
 *      connects them all to the line without an OR gate. 4 finds the event.
 *
 * A timer runs while a frame is being sent, or when 1 was cut short. It
 * rescues a lost interrupt and gives up a frame that cannot be sent.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "can_gio.h"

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

#define MAX_CH		4	/* controllers on a card */
#define QUEUE		8	/* requests that wait, of each kind */
#define RING		32	/* received frames that wait for a READ */
#define EVENT_CBS	2
#define MAX_PASSES	256	/* over the controllers for one interrupt */
#define MAX_ODD		256	/* passes with news other than a frame */
#define TICK_NS		500000000UL
#define TICKS_LOOK	2	/* look at a frame without an interrupt */
#define TICKS_GIVE_UP	4	/* 1.5 to 2 seconds */

/* ---- the SJA1000 in PeliCAN mode ------------------------------------------- */

#define MOD	0
#define  MOD_RM		0x01		/* reset mode: off the bus */
#define  MOD_LOM	0x02
#define  MOD_AFM	0x08		/* one long acceptance filter */
#define  MOD_ZERO	0xE0
#define CMR	1
#define  CMR_TR		0x01
#define  CMR_RRB	0x04
#define  CMR_CDO	0x08
#define SR	2
#define  SR_RBS		0x01
#define  SR_DOS		0x02
#define  SR_TBS		0x04		/* transmit buffer free */
#define  SR_TCS		0x08		/* the last frame was sent */
#define  SR_ES		0x40
#define  SR_BS		0x80
#define IR	3
#define IER	4
#define  IER_VALUE	0x2F		/* receive, transmit, error warning,
					 * overrun, error passive */
#define BTR0	6
#define BTR1	7
#define OCR	8
#define  OCR_VALUE	0xDA		/* normal mode, push-pull outputs */
#define ECC	12
#define RXERR	14
#define TXERR	15
#define FRAME	16
#define  FI_EXT		0x80
#define  FI_RTR		0x40
#define FILTER	16			/* in reset mode */
#define CDR	31
#define  CDR_VALUE	0xC7		/* PeliCAN, no input comparator. The
					 * clock output stays on: on some cards
					 * it drives the next controller */

#define FIFO_FRAMES	32
#define RETRIES		100		/* of 10 us */
#define CAN_CLOCK	8000000UL	/* half of the 16 MHz crystal */

/* PCI configuration space */
#define PCI_ID		0x00
#define PCI_COMMAND	0x04
#define  CMD_INTX_OFF	0x400
#define PCI_STATUS	0x06
#define  STATUS_INTX	0x08
#define PCI_BARS	0x10
/* AMCC S5920, Kvaser's PCI bridge, BAR 0 */
#define S5920_INTCSR	0x38
#define  INTCSR_ENABLE	0x2000		/* interrupts from the card */
#define  INTCSR_SHIFT	23		/* bit 23: interrupt asserted */
#define  INTCSR_KEEP	0xDFFF		/* not the enable, nor the bits above,
					 * which are cleared by writing 1 */
#define S5920_PTCR	0x60
#define S5920_SIZE	0x80

/* ---- PIO ------------------------------------------------------------------- */

/* The trans memory: words for the gate lists, bytes for the others. */
#define M_ID		0
#define M_BAR0		1
#define M_BAR1		2
#define M_CMD		3

#define M_IR		0
#define M_MOD		1
#define M_SR		2
#define M_RXERR		3
#define M_TXERR		4
#define M_BTR0		5
#define M_BTR1		6
#define M_FRAME		8		/* 13 bytes */
typedef union {
	udi_ubit32_t	w[6];
	udi_ubit8_t	b[24];
} pio_mem_t;

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* controller registers, S bytes apart */
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) * S }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) * S }
#define OUTI(reg, v)	IMM(R0, (v)), OUT(R0, reg)
#define GET(m, reg)	IN(R1, reg), IMM(R6, (m)), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B1, R1 }
#define PUT(reg, m)	IMM(R6, (m)), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B1, R1 }, OUT(R1, reg)
/* other registers, of any size */
#define XIN(r, sz, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), sz, (off) }
#define XOUT(r, sz, off) { UDI_PIO_OUT + UDI_PIO_DIRECT + (r), sz, (off) }
#define KEEP(w, r)	IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_PROBE		1
#define L_STOP		2
#define L_START		3
#define L_SEND		4
#define L_SERVICE	5
#define L_PEEK		6

#define LIST	regs_1
#define S	1
#include "sja1000_regs.h"
#define LIST	regs_4
#define S	4
#include "sja1000_regs.h"

/* The gate, in both forms. L_LEAVE is the state for the time without a
 * driver, when the controllers are off and silent. */
#define L_IDENTIFY	1	/* configuration space only */
#define L_GATE_TEST	2	/* M_CMD: 0 if there is no gate. Leaves it shut */
#define L_GATE_OPEN	3
#define L_GATE_LEAVE	4

static udi_pio_trans_t gate_pci[] = {
	LABEL(L_IDENTIFY),
	XIN(R1, B4, PCI_ID), KEEP(M_ID, R1),
	XIN(R1, B4, PCI_BARS), KEEP(M_BAR0, R1),
	XIN(R1, B4, PCI_BARS + 4), KEEP(M_BAR1, R1),
	ENDI(0),
	LABEL(L_GATE_TEST),
	XIN(R0, B2, PCI_COMMAND), ORI(R0, CMD_INTX_OFF),
	XOUT(R0, B2, PCI_COMMAND),
	XIN(R1, B2, PCI_COMMAND), ANDI(R1, CMD_INTX_OFF), KEEP(M_CMD, R1),
	ENDI(0),
	LABEL(L_GATE_OPEN),
	LABEL(L_GATE_LEAVE),
	XIN(R0, B2, PCI_COMMAND), ANDI(R0, 0xFFFF & ~CMD_INTX_OFF),
	XOUT(R0, B2, PCI_COMMAND),
	ENDI(0)
};
static udi_pio_trans_t gate_s5920[] = {
	LABEL(L_GATE_TEST),
	/* passive mode for all four regions, as the card's logic needs */
	IMM(R0, 0x8080), MOV(R1, R0),
	{ UDI_PIO_SHIFT_LEFT + R1, B4, 16 }, { UDI_PIO_OR + R0, B4, R1 },
	XOUT(R0, B4, S5920_PTCR),
	IMM(R1, 1), KEEP(M_CMD, R1),
	LABEL(L_GATE_LEAVE),
	XIN(R0, B4, S5920_INTCSR), ANDI(R0, INTCSR_KEEP),
	XOUT(R0, B4, S5920_INTCSR),
	ENDI(0),
	LABEL(L_GATE_OPEN),
	XIN(R0, B4, S5920_INTCSR), ANDI(R0, INTCSR_KEEP), ORI(R0, INTCSR_ENABLE),
	XOUT(R0, B4, S5920_INTCSR),
	ENDI(0)
};

/* Interrupt preprocessing: if the gate is open and our line is asserted, shut
 * the gate, which releases the line. Otherwise it is not ours. */
#define INTR_ARM							\
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),				\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },		\
	ENDI(0),							\
	LABEL(1), LABEL(2), LABEL(3)
#define INTR_NOT_OURS							\
	LABEL(9),							\
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),			\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },		\
	ENDI(0)

static udi_pio_trans_t intr_pci[] = {
	INTR_ARM,
	XIN(R0, B2, PCI_COMMAND), MOV(R1, R0),
	ANDI(R1, CMD_INTX_OFF), SKIPZ(R1), BR(9),
	XIN(R1, B2, PCI_STATUS), ANDI(R1, STATUS_INTX), SKIPNZ(R1), BR(9),
	ORI(R0, CMD_INTX_OFF), XOUT(R0, B2, PCI_COMMAND),
	ENDI(1),
	INTR_NOT_OURS
};
static udi_pio_trans_t intr_s5920[] = {
	INTR_ARM,
	XIN(R0, B4, S5920_INTCSR), MOV(R1, R0),
	ANDI(R1, INTCSR_ENABLE), SKIPNZ(R1), BR(9),
	MOV(R1, R0), SHR(R1, INTCSR_SHIFT), ANDI(R1, 1), SKIPNZ(R1), BR(9),
	ANDI(R0, INTCSR_KEEP), XOUT(R0, B4, S5920_INTCSR),
	ENDI(1),
	INTR_NOT_OURS
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- cards ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	id;		/* device << 16 | vendor */
	const char	*name;
	udi_ubit8_t	max_ch;
	udi_ubit8_t	bar;		/* of the first controller */
	udi_ubit8_t	bar_step;	/* from one controller to the next */
	udi_ubit8_t	offset_step;
	udi_ubit8_t	size;		/* of one controller's registers */
	udi_boolean_t	s5920;
	udi_pio_trans_t	*regs;
	udi_ubit16_t	n_regs;
} card_t;

static const card_t cards[] = {
	/* the PCIcan family has one to four controllers with the same ID */
	{ 0x840610E8UL, "Kvaser PCIcan", 4, 1, 0, 0x20, 0x20, TRUE,
	  regs_1, NELEM(regs_1) },
	{ 0xC00213FEUL, "Advantech PCM-3680I", 2, 0, 1, 0, 0x20, FALSE,
	  regs_1, NELEM(regs_1) },
	{ 0xC30213FEUL, "Advantech MIOe-3680", 2, 0, 1, 0, 0x80, FALSE,
	  regs_4, NELEM(regs_4) }
};

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_gio_xfer_cb_t *cb[QUEUE];
	udi_ubit8_t	head, n;
} queue_t;

/* what the controller is told next. TO_RESTART follows a frame that timed
 * out, TO_SILENCE a fault. */
enum { TO_NOTHING, TO_START, TO_STOP, TO_RESTART, TO_SILENCE };

typedef struct {
	udi_pio_handle_t regs;
	udi_boolean_t	bound;
	udi_ubit8_t	state;		/* CAN_STATE_*, WARNING excepted */
	udi_ubit8_t	todo;
	udi_gio_xfer_cb_t *control;	/* START or STOP */
	udi_gio_bind_cb_t *unbind;
	udi_boolean_t	left;		/* the bus, for unbind */

	udi_ubit8_t	btr0, btr1, mode;
	udi_ubit32_t	filter_id, filter_mask;

	udi_gio_xfer_cb_t *sending;
	udi_ubit8_t	ticks;		/* since it started */
	queue_t		writes, reads;

	udi_ubit8_t	ring[RING][CAN_FRAME_SIZE];
	udi_ubit8_t	ring_head, ring_n;

	udi_gio_xfer_cb_t *status;
	udi_boolean_t	status_ready;
	udi_gio_xfer_cb_t *copying;	/* is in udi_buf_write() */
	udi_boolean_t	pumping;
	udi_ubit8_t	out[CAN_STATUS_SIZE];

	udi_ubit16_t	odd;		/* passes in a row without a frame */
	udi_ubit8_t	sr, rx_err, tx_err;
	udi_ubit32_t	received, sent, dropped, overruns, timeouts;
} can_t;

/* the trans list that is running */
enum { IO_NONE, IO_IDENTIFY, IO_GATE_TEST, IO_PROBE, IO_GATE_OPEN, IO_TODO,
       IO_SEND, IO_SERVICE, IO_PEEK, IO_LEAVE };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t cfg, s5920;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	pio_mem_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;

	const card_t	*card;
	udi_ubit8_t	n_ch, n_mapped;
	udi_ubit8_t	enum_pos;
	udi_boolean_t	gated;		/* teardown has to undo it */
	udi_boolean_t	running;
	udi_ubit32_t	n_intr;

	/* the engine */
	udi_boolean_t	stepping;
	udi_ubit8_t	io, io_ch;
	udi_boolean_t	gate_shut;
	udi_boolean_t	service, peek;
	udi_boolean_t	news;		/* in this pass over the controllers */
	udi_boolean_t	cut_short;	/* the last round left news behind */
	udi_ubit8_t	at;		/* the next controller */
	udi_ubit16_t	passes;
	udi_boolean_t	timer_on;

	udi_mgmt_cb_t	*unbind;
	can_t		ch[MAX_CH];
} rdata_t;

static void run(rdata_t *rd);
static void bind_step(rdata_t *rd, int was);
static void teardown(rdata_t *rd);

/* ---- requests ------------------------------------------------------------------ */

static udi_ubit32_t
get32(const udi_ubit8_t *b)
{
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
put32(udi_ubit8_t *b, udi_ubit32_t v)
{
	int i;

	for (i = 0; i < 4; i++, v >>= 8)
		b[i] = (udi_ubit8_t)(v & 0xFF);
}

static void
answer(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	if (cb == NULL)
		return;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
}

static udi_status_t
put(queue_t *q, udi_gio_xfer_cb_t *cb)
{
	if (q->n == QUEUE)
		return UDI_STAT_BUSY;
	q->cb[(q->head + q->n) % QUEUE] = cb;
	q->n++;
	return UDI_OK;
}

static udi_gio_xfer_cb_t *
take(queue_t *q)
{
	udi_gio_xfer_cb_t *cb = q->cb[q->head];

	q->head = (udi_ubit8_t)((q->head + 1) % QUEUE);
	q->n--;
	return cb;
}

static void
flush(queue_t *q, udi_status_t st)
{
	while (q->n > 0)
		answer(take(q), st);
}

/* The frame in the controller, then those that wait. */
static void
flush_writes(can_t *ch, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = ch->sending;

	ch->sending = NULL;
	answer(cb, st);
	flush(&ch->writes, st);
}

static void
write_status(can_t *ch)
{
	udi_ubit32_t state = ch->state;

	if (state == CAN_STATE_ACTIVE && (ch->sr & SR_ES))
		state = CAN_STATE_WARNING;
	put32(ch->out + CAN_T_STATE, state);
	put32(ch->out + CAN_T_RX_ERRORS, ch->rx_err);
	put32(ch->out + CAN_T_TX_ERRORS, ch->tx_err);
	put32(ch->out + CAN_T_RECEIVED, ch->received);
	put32(ch->out + CAN_T_SENT, ch->sent);
	put32(ch->out + CAN_T_DROPPED, ch->dropped);
	put32(ch->out + CAN_T_OVERRUNS, ch->overruns);
	put32(ch->out + CAN_T_TIMEOUTS, ch->timeouts);
}

static void pump(rdata_t *rd, can_t *ch);

static void
copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	chan_t *c = gcb->context;
	rdata_t *rd = c->rdata;
	can_t *ch = &rd->ch[c->child_ID];
	udi_gio_xfer_cb_t *cb = ch->copying;

	ch->copying = NULL;
	cb->data_buf = buf;
	answer(cb, ch->unbind == NULL ? UDI_OK : UDI_STAT_TERMINATED);
	pump(rd, ch);
	run(rd);			/* an unbind may wait for this */
}

/* Answer STATUS and READ requests for which there is data. */
static void
pump(rdata_t *rd, can_t *ch)
{
	udi_gio_xfer_cb_t *cb;
	udi_size_t len;

	if (ch->pumping)
		return;			/* called back at once: loop there */
	ch->pumping = TRUE;
	while (ch->copying == NULL) {
		if (ch->status != NULL && ch->status_ready) {
			cb = ch->status;
			ch->status = NULL;
			ch->status_ready = FALSE;
			write_status(ch);
			len = CAN_STATUS_SIZE;
		} else if (ch->reads.n > 0 && ch->ring_n > 0) {
			cb = take(&ch->reads);
			len = CAN_FRAME_SIZE;
			udi_memcpy(ch->out, ch->ring[ch->ring_head], len);
			ch->ring_head = (udi_ubit8_t)((ch->ring_head + 1) % RING);
			ch->ring_n--;
		} else
			break;
		ch->copying = cb;
		udi_buf_write(copied, UDI_GCB(cb), ch->out, len, cb->data_buf, 0,
			      cb->data_buf->buf_size, rd->path);
	}
	ch->pumping = FALSE;
}

/* ---- frames -------------------------------------------------------------------- */

/* Check a WRITE's record. */
static udi_status_t
check_frame(const udi_ubit8_t *rec)
{
	udi_ubit32_t id = get32(rec + CAN_F_ID);

	if (rec[CAN_F_FLAGS] != 0 || rec[CAN_F_LEN] > CAN_MAX_LEN ||
	    rec[CAN_F_RESERVED] != 0 || rec[CAN_F_RESERVED + 1] != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	id &= ~CAN_ID_REMOTE;
	if (id & CAN_ID_EXTENDED ? (id & ~CAN_ID_EXTENDED) > CAN_ID_EXT_MASK :
	    id > CAN_ID_STD_MASK)
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

/* A record into the 13 bytes of the transmit buffer. */
static void
encode(const udi_ubit8_t *rec, udi_ubit8_t *f)
{
	udi_ubit32_t id = get32(rec + CAN_F_ID);
	udi_ubit8_t len = rec[CAN_F_LEN];
	int i, at;

	udi_memset(f, 0, 13);
	f[0] = len;
	if (id & CAN_ID_REMOTE)
		f[0] |= FI_RTR;
	if (id & CAN_ID_EXTENDED) {
		f[0] |= FI_EXT;
		f[1] = (udi_ubit8_t)((id >> 21) & 0xFF);
		f[2] = (udi_ubit8_t)((id >> 13) & 0xFF);
		f[3] = (udi_ubit8_t)((id >> 5) & 0xFF);
		f[4] = (udi_ubit8_t)((id << 3) & 0xFF);
		at = 5;
	} else {
		f[1] = (udi_ubit8_t)((id >> 3) & 0xFF);
		f[2] = (udi_ubit8_t)((id << 5) & 0xFF);
		at = 3;
	}
	if (id & CAN_ID_REMOTE)
		return;
	for (i = 0; i < len; i++)
		f[at + i] = rec[CAN_F_DATA + i];
}

/* The 13 bytes of the receive buffer into the ring. */
static void
receive(can_t *ch, const udi_ubit8_t *f)
{
	udi_ubit32_t id;
	udi_ubit8_t len, *rec;
	int i, at;

	if (f[0] & FI_EXT) {
		id = CAN_ID_EXTENDED | (udi_ubit32_t)f[1] << 21 |
		     (udi_ubit32_t)f[2] << 13 | (udi_ubit32_t)f[3] << 5 | f[4] >> 3;
		at = 5;
	} else {
		id = (udi_ubit32_t)f[1] << 3 | f[2] >> 5;
		at = 3;
	}
	if (f[0] & FI_RTR)
		id |= CAN_ID_REMOTE;
	if ((id ^ ch->filter_id) & ch->filter_mask)
		return;
	if (ch->ring_n == RING) {
		ch->dropped++;
		return;
	}
	/* On the bus the code can be up to 15, which also means 8 bytes. */
	len = f[0] & 0x0F;
	if (len > CAN_MAX_LEN)
		len = CAN_MAX_LEN;
	rec = ch->ring[(ch->ring_head + ch->ring_n) % RING];
	ch->ring_n++;
	ch->received++;
	udi_memset(rec, 0, CAN_FRAME_SIZE);
	put32(rec + CAN_F_ID, id);
	rec[CAN_F_LEN] = len;
	if (!(id & CAN_ID_REMOTE))
		for (i = 0; i < len; i++)
			rec[CAN_F_DATA + i] = f[at + i];
}

/* Bus timing for CAN_CLOCK. The sample point is at 87.5 % of the bit, or the
 * nearest one before it. FALSE: the rate cannot be made exactly. */
static udi_boolean_t
timing(can_t *ch, udi_ubit32_t rate)
{
	udi_ubit32_t quanta, brp, tseg2;
	int k;

	if (rate == 0 || rate > 1000000UL || CAN_CLOCK % rate != 0)
		return FALSE;
	/* 16 quanta first, the usual choice, then the most possible */
	for (k = 26; k >= 8; k--) {
		quanta = k == 26 ? 16 : (udi_ubit32_t)k;
		if (CAN_CLOCK / rate % quanta != 0)
			continue;
		brp = CAN_CLOCK / rate / quanta;
		if (brp > 64)
			continue;
		tseg2 = (quanta + 7) / 8;
		if (tseg2 < 2)
			tseg2 = 2;	/* the chip needs two to decide */
		if (quanta - 1 - tseg2 > 16)
			tseg2 = quanta - 17;
		ch->btr0 = (udi_ubit8_t)(brp - 1);	/* jump width 1 */
		ch->btr1 = (udi_ubit8_t)((tseg2 - 1) << 4 | (quanta - 2 - tseg2));
		return TRUE;
	}
	return FALSE;
}

/* ---- the engine ------------------------------------------------------------------ */

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result);

static void
io(rdata_t *rd, int what, udi_ubit8_t ch, udi_pio_handle_t h, udi_index_t label)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = (udi_ubit8_t)what;
	rd->io_ch = ch;
	udi_pio_trans(io_done, rd->io_gcb, h, label, NULL, rd->mem);
}

static void
gate(rdata_t *rd, int what, udi_index_t label)
{
	io(rd, what, 0, rd->card->s5920 ? rd->s5920 : rd->cfg, label);
}

/* An operational controller has news for us. */
static udi_boolean_t
has_news(const can_t *ch, udi_ubit8_t sr)
{
	return (sr & (SR_RBS | SR_DOS)) || ((sr & SR_TBS) && ch->sending != NULL);
}

static void
service_all(rdata_t *rd)
{
	rd->service = TRUE;
	rd->news = FALSE;
	rd->at = 0;
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	int i;

	rd->timer_on = FALSE;
	if (rd->cut_short)
		service_all(rd);
	for (i = 0; i < rd->n_ch; i++)
		if (rd->ch[i].sending != NULL && ++rd->ch[i].ticks >= TICKS_LOOK)
			service_all(rd);
	run(rd);
}

/* The controller is lost until its client stops and starts it. */
static void
fault(rdata_t *rd, can_t *ch, udi_ubit8_t state, const char *why)
{
	udi_debug_printf("udi_sja1000: controller %d %s\n", (int)(ch - rd->ch), why);
	ch->state = state;
	if (ch->todo == TO_NOTHING)
		ch->todo = TO_SILENCE;
	flush_writes(ch, UDI_STAT_HW_PROBLEM);
}

/* What to do next: start a trans list and return TRUE, or FALSE if there is
 * nothing to do. TRUE without a trans list means: ask again. */
static udi_boolean_t
step(rdata_t *rd)
{
	udi_ubit8_t i;
	can_t *ch;

	for (i = 0; i < rd->n_ch; i++) {
		ch = &rd->ch[i];
		if (ch->todo == TO_NOTHING) {
			if (ch->control != NULL)
				ch->todo = ch->control->op == CAN_OP_START ?
					   TO_START : TO_STOP;
			else if (ch->unbind != NULL && !ch->left)
				ch->todo = TO_STOP;
			else if (ch->unbind != NULL && ch->copying == NULL) {
				udi_gio_bind_cb_t *cb = ch->unbind;

				ch->unbind = NULL;
				ch->left = FALSE;
				udi_gio_unbind_ack(cb);
			}
		}
		if (ch->todo == TO_NOTHING)
			continue;
		rd->mem->b[M_BTR0] = ch->btr0;
		rd->mem->b[M_BTR1] = ch->btr1;
		rd->mem->b[M_MOD] = ch->mode;
		io(rd, IO_TODO, i, ch->regs, ch->todo == TO_START ||
		   ch->todo == TO_RESTART ? L_START : L_STOP);
		return TRUE;
	}

	if (rd->service) {
		while (rd->at < rd->n_ch) {
			i = rd->at++;
			if (rd->ch[i].state == CAN_STATE_ACTIVE) {
				io(rd, IO_SERVICE, i, rd->ch[i].regs, L_SERVICE);
				return TRUE;
			}
		}
		if (rd->news && ++rd->passes < MAX_PASSES) {
			service_all(rd);
			return TRUE;
		}
		/* On a bus that is faster than this machine there is always
		 * news. Then let the others in the system run. The line is
		 * still asserted and brings the driver back, or the timer
		 * does if another controller has withdrawn it. */
		rd->service = FALSE;
		rd->passes = 0;
		rd->peek = !rd->news;
		rd->cut_short = rd->news;
		rd->at = 0;
	}

	for (i = 0; i < rd->n_ch; i++) {
		udi_ubit8_t rec[CAN_FRAME_SIZE];

		ch = &rd->ch[i];
		if (ch->state != CAN_STATE_ACTIVE || ch->sending != NULL ||
		    ch->writes.n == 0)
			continue;
		ch->sending = take(&ch->writes);
		ch->ticks = 0;
		udi_buf_read(ch->sending->data_buf, 0, CAN_FRAME_SIZE, rec);
		encode(rec, rd->mem->b + M_FRAME);
		io(rd, IO_SEND, i, ch->regs, L_SEND);
		return TRUE;
	}

	if (rd->gate_shut) {
		rd->gate_shut = FALSE;
		gate(rd, IO_GATE_OPEN, L_GATE_OPEN);
		return TRUE;
	}

	while (rd->peek && rd->at < rd->n_ch) {
		i = rd->at++;
		if (rd->ch[i].state == CAN_STATE_ACTIVE) {
			io(rd, IO_PEEK, i, rd->ch[i].regs, L_PEEK);
			return TRUE;
		}
	}
	rd->peek = FALSE;

	/* The controllers have just been serviced: a STATUS is up to date. */
	for (i = 0; i < rd->n_ch; i++)
		if (rd->ch[i].status != NULL && !rd->ch[i].status_ready) {
			rd->ch[i].status_ready = TRUE;
			pump(rd, &rd->ch[i]);
		}
	return FALSE;
}

/* Callbacks can come before a service call returns. They come back here and
 * find stepping set, so that the loop does the work and not a recursion. */
static void
run(rdata_t *rd)
{
	udi_time_t t;
	int i;

	if (rd->stepping || !rd->running)
		return;
	rd->stepping = TRUE;
	while (rd->running && rd->io == IO_NONE && step(rd))
		;
	rd->stepping = FALSE;
	if (!rd->running)
		return;			/* unbound in the loop */
	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	for (i = 0; i < rd->n_ch && !rd->timer_on; i++)
		if (rd->cut_short || rd->ch[i].sending != NULL) {
			t.seconds = 0;
			t.nanoseconds = TICK_NS;
			rd->timer_on = TRUE;
			udi_timer_start(expired, rd->timer_gcb, t);
		}
}

static void
todo_done(rdata_t *rd, can_t *ch, udi_boolean_t ok)
{
	udi_ubit8_t what = ch->todo;
	udi_gio_xfer_cb_t *cb = ch->control;
	udi_status_t st = ok ? UDI_OK : UDI_STAT_HW_PROBLEM;

	ch->todo = TO_NOTHING;
	/* The line may have been withdrawn while another controller had it. */
	rd->peek = TRUE;
	rd->at = 0;
	switch (what) {
	case TO_START:
		ch->control = NULL;
		ch->ring_n = 0;
		/* A card that was gone for a while may have lost it. */
		rd->gate_shut = TRUE;
		ch->sr = ch->rx_err = ch->tx_err = 0;
		ch->state = ok ? CAN_STATE_ACTIVE : CAN_STATE_FAULT;
		if (ok)
			udi_debug_printf("udi_sja1000: controller %d on the bus, "
					 "BTR %02x %02x\n", (int)(ch - rd->ch),
					 (unsigned)ch->btr0, (unsigned)ch->btr1);
		answer(cb, st);
		return;
	case TO_STOP:
		ch->state = ok ? CAN_STATE_STOPPED : CAN_STATE_FAULT;
		flush_writes(ch, UDI_STAT_TERMINATED);
		if (ch->unbind != NULL) {
			ch->left = TRUE;
			ch->ring_n = 0;	/* not for the next client */
		}
		ch->control = NULL;
		answer(cb, st);
		return;
	case TO_RESTART:
		ch->timeouts++;
		cb = ch->sending;
		ch->sending = NULL;
		answer(cb, UDI_STAT_TIMEOUT);
		if (!ok)
			fault(rd, ch, CAN_STATE_FAULT, "does not restart");
		return;
	default:				/* TO_SILENCE */
		return;
	}
}

/* L_SERVICE has collected a controller's news. */
static void
serviced(rdata_t *rd, can_t *ch)
{
	const udi_ubit8_t *b = rd->mem->b;
	udi_ubit8_t sr = b[M_SR];
	udi_gio_xfer_cb_t *cb;

	if (b[M_MOD] & MOD_ZERO) {
		fault(rd, ch, CAN_STATE_FAULT, "does not answer");
		return;
	}
	ch->sr = sr;
	ch->rx_err = b[M_RXERR];
	ch->tx_err = b[M_TXERR];
	if (b[M_MOD] & MOD_RM) {
		if (sr & SR_BS)
			fault(rd, ch, CAN_STATE_BUS_OFF, "is bus-off");
		else
			fault(rd, ch, CAN_STATE_FAULT, "has left the bus");
		return;
	}
	if (b[M_IR] != 0 || has_news(ch, sr)) {
		rd->news = TRUE;
		/* Only frames can keep coming from a chip that works. */
		if (sr & SR_RBS)
			ch->odd = 0;
		else if (++ch->odd >= MAX_ODD) {
			ch->odd = 0;
			fault(rd, ch, CAN_STATE_FAULT, "is never done");
			return;
		}
	} else
		ch->odd = 0;
	if (sr & SR_DOS)
		ch->overruns++;
	if (sr & SR_RBS)
		receive(ch, b + M_FRAME);
	if (ch->sending != NULL) {
		if (sr & SR_TBS) {
			cb = ch->sending;
			ch->sending = NULL;
			if (ch->ticks >= TICKS_LOOK)
				udi_debug_printf("udi_sja1000: sent without an "
						 "interrupt\n");
			if (sr & SR_TCS)
				ch->sent++;
			answer(cb, sr & SR_TCS ? UDI_OK : UDI_STAT_HW_PROBLEM);
		} else if (ch->ticks >= TICKS_GIVE_UP && ch->todo == TO_NOTHING)
			ch->todo = TO_RESTART;
	}
	pump(rd, ch);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	can_t *ch = &rd->ch[rd->io_ch];
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_TODO:
		todo_done(rd, ch, st == UDI_OK && result == 0);
		break;
	case IO_SERVICE:
		if (st == UDI_OK)
			serviced(rd, ch);
		else
			fault(rd, ch, CAN_STATE_FAULT, "cannot be read");
		break;
	case IO_PEEK:
		/* 0xFF, a dead controller, is news as well */
		if (st == UDI_OK && has_news(ch, rd->mem->b[M_SR]))
			service_all(rd);
		break;
	case IO_IDENTIFY:
	case IO_GATE_TEST:
	case IO_PROBE:
		bind_step(rd, was);
		return;
	case IO_GATE_OPEN:
		if (rd->bound_cb != NULL) {	/* the last step of the bind */
			udi_channel_event_cb_t *cb = rd->bound_cb;

			rd->bound_cb = NULL;
			rd->running = TRUE;
			udi_channel_event_complete(cb, UDI_OK);
			return;
		}
		break;
	case IO_LEAVE:
		teardown(rd);
		return;
	default:				/* IO_SEND: wait */
		break;
	}
	run(rd);
}

/* ---- interrupts ---------------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	(void)flags;
	rd->n_intr++;
	rd->gate_shut = TRUE;
	service_all(rd);
	/* A lost controller that comes back is not in reset mode and could
	 * hold the line for ever. */
	for (i = 0; i < rd->n_ch; i++)
		if (rd->ch[i].state >= CAN_STATE_BUS_OFF &&
		    rd->ch[i].todo == TO_NOTHING)
			rd->ch[i].todo = TO_SILENCE;
	udi_intr_event_rdy(cb);
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_sja1000: bind failed: %s\n", why);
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
	rd->cfg = rd->s5920 = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < MAX_CH; i++)
		rd->ch[i].regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	io(rd, IO_IDENTIFY, 0, h, L_IDENTIFY);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, 256, gate_pci,
		    NELEM(gate_pci), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->timer_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, sizeof (pio_mem_t), UDI_MEM_MOVABLE);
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
	rd->constraints = constraints;		/* for unbind: no DMA */
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->ch[rd->n_mapped++].regs = h;
	io(rd, IO_PROBE, (udi_ubit8_t)(rd->n_mapped - 1), h, L_PROBE);
}

/* Map and probe the next controller. */
static void
map_regs(rdata_t *rd)
{
	const card_t *c = rd->card;
	udi_ubit32_t n = rd->n_mapped;

	udi_pio_map(regs_mapped, rd->bus_gcb, UDI_PCI_BAR_0 + c->bar + n * c->bar_step,
		    n * c->offset_step, c->size, c->regs, c->n_regs,
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
s5920_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->s5920 = h;
	gate(rd, IO_GATE_TEST, L_GATE_TEST);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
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

/* A trans list of the bind has finished. */
static void
bind_step(rdata_t *rd, int was)
{
	const udi_ubit32_t *w = rd->mem->w;
	const udi_ubit8_t *b = rd->mem->b;
	const card_t *c;
	unsigned i;

	switch (was) {
	case IO_IDENTIFY:
		for (i = 0; i < NELEM(cards); i++)
			if (cards[i].id == w[M_ID])
				rd->card = &cards[i];
		/* every card has two I/O BARs or more */
		if (rd->card == NULL || (w[M_BAR0] & ~3UL) == 0 ||
		    (w[M_BAR1] & ~3UL) == 0) {
			bind_fail(rd, "unknown card, or no I/O ports",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		if (rd->card->s5920)
			udi_pio_map(s5920_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0,
				    S5920_SIZE, gate_s5920, NELEM(gate_s5920),
				    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
				    0, 0);
		else
			gate(rd, IO_GATE_TEST, L_GATE_TEST);
		return;
	case IO_GATE_TEST:
		rd->gated = TRUE;
		if (w[M_CMD] == 0) {
			bind_fail(rd, "the card cannot disable its interrupt",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		map_regs(rd);
		return;
	default:				/* IO_PROBE */
		c = rd->card;
		if ((b[M_MOD] & (MOD_ZERO | MOD_RM)) == MOD_RM &&
		    b[M_FRAME] == 0x5A && b[M_FRAME + 1] == 0xC3)
			rd->n_ch++;
		else if (!c->s5920 || rd->n_ch == 0) {
			bind_fail(rd, "a controller does not answer",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		if (rd->n_ch == rd->n_mapped && rd->n_ch < c->max_ch) {
			map_regs(rd);
			return;
		}
		udi_debug_printf("udi_sja1000: %s, %d controller%s\n", c->name,
				 (int)rd->n_ch, rd->n_ch == 1 ? "" : "s");
		if (c->s5920)
			udi_pio_map(intr_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0,
				    S5920_SIZE, intr_s5920, NELEM(intr_s5920),
				    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
				    0, 0);
		else
			udi_pio_map(intr_mapped, rd->bus_gcb, UDI_PCI_CONFIG_SPACE,
				    0, 256, intr_pci, NELEM(intr_pci),
				    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
				    0, 0);
		return;
	}
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	gate(rd, IO_GATE_OPEN, L_GATE_OPEN);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (st != UDI_OK)		/* the handle is still ours */
		rd->intr_regs = cb->preprocessing_handle;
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

/* The clients have gone, so every controller is in reset mode. Called when the
 * engine is done, then again after the gate is in its final state. */
static void
teardown(rdata_t *rd)
{
	if (rd->io != IO_NONE)
		return;
	if (rd->timer_on) {
		udi_timer_cancel(rd->timer_gcb);
		rd->timer_on = FALSE;
	}
	rd->running = FALSE;
	if (rd->gated) {
		rd->gated = FALSE;
		gate(rd, IO_LEAVE, L_GATE_LEAVE);
		return;
	}
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	for (i = 0; i < MAX_CH; i++)
		udi_pio_unmap(rd->ch[i].regs);
	udi_pio_unmap(rd->cfg);
	udi_pio_unmap(rd->s5920);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_sja1000: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider -------------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *c = UDI_GCB(cb)->context;
	rdata_t *rd = c->rdata;

	if (!rd->running || rd->unbind != NULL || c->child_ID >= rd->n_ch ||
	    rd->ch[c->child_ID].bound) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->ch[c->child_ID].bound = TRUE;
	udi_gio_bind_ack(cb, CAN_FRAME_SIZE, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	chan_t *c = UDI_GCB(cb)->context;
	rdata_t *rd = c->rdata;
	can_t *ch = &rd->ch[c->child_ID];
	udi_gio_xfer_cb_t *status = ch->status;

	ch->bound = FALSE;
	ch->unbind = cb;
	ch->status = NULL;
	ch->status_ready = FALSE;
	answer(status, UDI_STAT_TERMINATED);
	flush(&ch->reads, UDI_STAT_TERMINATED);
	flush(&ch->writes, UDI_STAT_TERMINATED);
	run(rd);			/* stop, then acknowledge */
}

static udi_status_t
start_req(can_t *ch, udi_gio_xfer_cb_t *cb)
{
	udi_ubit8_t s[CAN_START_SIZE];
	udi_ubit32_t mode;

	if (ch->control != NULL)
		return UDI_STAT_BUSY;
	if (ch->state != CAN_STATE_STOPPED)
		return UDI_STAT_INVALID_STATE;
	udi_buf_read(cb->data_buf, 0, CAN_START_SIZE, s);
	mode = get32(s + CAN_S_MODE);
	if (get32(s + CAN_S_DATA_BITRATE) != 0 || (mode & ~(udi_ubit32_t)CAN_MODE_LISTEN_ONLY) ||
	    !timing(ch, get32(s + CAN_S_BITRATE)))
		return UDI_STAT_NOT_SUPPORTED;
	ch->mode = MOD_AFM;
	if (mode & CAN_MODE_LISTEN_ONLY)
		ch->mode |= MOD_LOM;
	ch->filter_id = get32(s + CAN_S_FILTER_ID);
	ch->filter_mask = get32(s + CAN_S_FILTER_MASK);
	ch->control = cb;
	return UDI_OK;
}

static udi_status_t
write_req(can_t *ch, udi_gio_xfer_cb_t *cb)
{
	udi_ubit8_t rec[CAN_FRAME_SIZE];
	udi_status_t st;

	udi_buf_read(cb->data_buf, 0, CAN_FRAME_SIZE, rec);
	st = check_frame(rec);
	if (st != UDI_OK)
		return st;
	if (ch->state >= CAN_STATE_BUS_OFF)
		return UDI_STAT_HW_PROBLEM;
	if (ch->state != CAN_STATE_ACTIVE || ch->control != NULL ||
	    (ch->mode & MOD_LOM))
		return UDI_STAT_INVALID_STATE;
	return put(&ch->writes, cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	chan_t *c = UDI_GCB(cb)->context;
	rdata_t *rd = c->rdata;
	can_t *ch = &rd->ch[c->child_ID];
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;

	if (!ch->bound) {
		udi_gio_xfer_nak(cb, UDI_STAT_TERMINATED);
		return;
	}
	switch (cb->op) {
	case UDI_GIO_OP_WRITE:
		if (len == CAN_FD_FRAME_SIZE)
			st = UDI_STAT_NOT_SUPPORTED;
		else if (len == CAN_FRAME_SIZE)
			st = write_req(ch, cb);
		break;
	case UDI_GIO_OP_READ:
		if (len >= CAN_FRAME_SIZE)
			st = put(&ch->reads, cb);
		if (st == UDI_OK)
			pump(rd, ch);
		break;
	case CAN_OP_START:
		if (len == CAN_START_SIZE)
			st = start_req(ch, cb);
		break;
	case CAN_OP_STOP:
		st = UDI_STAT_BUSY;
		if (ch->control == NULL) {
			ch->control = cb;
			st = UDI_OK;
		}
		break;
	case CAN_OP_STATUS:
		if (len < CAN_STATUS_SIZE)
			break;
		st = UDI_STAT_BUSY;
		if (ch->status == NULL) {
			ch->status = cb;
			service_all(rd);
			st = UDI_OK;
		}
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	run(rd);
}

/* ---- management -------------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->enum_pos = 0;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (!rd->running || rd->enum_pos >= rd->n_ch)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, CAN_GIO_TYPE);
		a[0].attr_length = sizeof CAN_GIO_TYPE;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		a[1].attr_value[0] = (udi_ubit8_t)('0' + rd->enum_pos);
		a[1].attr_value[1] = 0;
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = rd->enum_pos++;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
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
