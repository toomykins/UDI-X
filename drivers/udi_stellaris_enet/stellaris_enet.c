/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_stellaris_enet/stellaris_enet.c -- UDI network driver (udi_nic) for
 * the Ethernet controller of Stellaris LM3S microcontrollers. See PROVENANCE.md.
 * One region, strict C90.
 *
 * There is no DMA. Frames go word by word through a receive FIFO for up to 31
 * frames and a transmit FIFO for one.
 *
 * Everything but these frames is a script: C code writes the register accesses
 * into the trans memory, and one PIO list carries them out. A management
 * access that does not end at once ends the list, which then goes on a
 * millisecond later.
 *
 * run() is a state machine that has at most one PIO list, timer or buffer
 * copy on its way. Everything that happens sets flags and calls it, and
 * ST_IDLE decides what comes next:
 *   - rd->run says that the MAC should be on, rd->up that it is. Every start
 *     empties the FIFOs, which is also the cure for all errors.
 *   - A pass goes from ST_LOOKED over the sent frame and the received ones to
 *     the one that waits to be sent. It takes a limited number, so that other
 *     work gets its turn.
 *   - A frame that a stop leaves unsent is sent after the next start.
 *   - An unbind waits until nothing holds one of the client's control blocks.
 *
 * The interrupt preprocessing only switches the interrupts off. The first
 * step of a pass takes and clears the status and the last switches them on
 * again. So nobody else can see that a frame was sent, and a late interrupt
 * event cannot be taken for the end of a newer frame.
 *
 * Once a second the driver reads the PHY, and finds a stopped MAC, a stuck
 * transmitter or a lost interrupt.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_NIC_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_nic.h>
#include "stellaris_enet_hw.h"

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
#define CB_STATUS	5
#define CB_TX		6
#define CB_GCB		7

#define EVENT_CBS	2
#define TX_CBS		16
#define RX_CBS		16		/* what we ask the client for */
#define RX_PASS		16		/* frames in one pass */
#define N_MULTI		16		/* multicast addresses compared exactly */
#define STALL_TICKS	3
#define POLL_MS		100
#define CLOCK_MAX	50000000UL	/* of the family, Hz */

#define HEADER		14
#define FCS		4
#define MIN_FRAME	60		/* these two without FCS */
#define MAX_FRAME	1518		/* with a VLAN tag */
#define FIFO_SIZE	2048

/* ---- register access --------------------------------------------------------- */

/* words of the trans memory */
#define M_POS		0		/* where the script goes on */
#define M_WANT		1		/* in: take the first word of a received frame */
#define M_COUNT		2		/* in: words to move */
#define M_INTEN		3		/* in */
#define M_STATUS	4		/* out, as all that follow */
#define M_FRAMES	5
#define M_DATA		6		/* a frame with its length, or a script */
#define DATA_WORDS	((LEN_SIZE + MAX_FRAME + FCS + 3) / 4)
#define M_WORDS		(M_DATA + DATA_WORDS)

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define AND(to, r)	{ UDI_PIO_AND + (to), B4, (r) }
#define OR(to, r)	{ UDI_PIO_OR + (to), B4, (r) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define ANDI(r, v)	IMM(R6, (v)), AND(r, R6)
#define ORI(r, v)	IMM(R6, (v)), OR(r, R6)
#define COPY(to, from)	IMM(to, 0), OR(to, from)
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define END(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define LOAD(r, at)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (at), B4, (r) }
#define STORE(at, r)	{ UDI_PIO_STORE + UDI_PIO_MEM + (at), B4, (r) }
#define FROM_MEM(r, w)	IMM(R6, (w) * 4), LOAD(r, R6)
#define TO_MEM(w, r)	IMM(R6, (w) * 4), STORE(R6, r)
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define INAT(r, at)	{ UDI_PIO_IN_IND + (r), B4, (at) }
#define OUTAT(r, at)	{ UDI_PIO_OUT_IND + (r), B4, (at) }

/* Move M_COUNT words between the FIFOs and a word of the memory. */
#define FIFO(op, word, mem_stride) \
	IMM(R1, MAC_DATA), IMM(R2, (word) * 4), FROM_MEM(R4, M_COUNT), \
	{ op, B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, mem_stride, R1, 0, R4) }

/* Wait up to 100 us until these bits of a register are 0, with two labels.
 * R0 is 0 if they are. Changes R4. */
#define WAIT(reg, bits, loop, out) \
	IMM(R4, 20), \
	LABEL(loop), \
	DELAY(5), IN(R0, (reg)), ANDI(R0, (bits)), SKIPNZ(R0), BR(out), \
	DEC(R4), SKIPZ(R4), BR(loop), \
	LABEL(out)

/* The last management access has ended. Else come back later. */
#define MII_IDLE(loop, out) \
	WAIT(MAC_MCTL, MCTL_START, loop, out), SKIPZ(R0), BR(17)

/* A script entry is three words: operation and register, and two values. A
 * read stores its result in the second word. */
#define S_END		0
#define S_WRITE		1		/* value */
#define S_READ		2
#define S_MII_START	3		/* MAC_MCTL, MAC_MTXD */
#define S_MII_FETCH	4		/* what the last one has read */
#define S_DRAIN		5		/* read what the receive FIFO holds */
#define S_PAUSE		6		/* go on a millisecond later */
#define ENTRY		12		/* bytes */
#define SCRIPT_ENTRIES	(DATA_WORDS / 3)

/* results of L_SCRIPT */
#define DONE		0
#define AGAIN		1		/* the management port is busy */
#define PAUSED		2

#define L_SCRIPT	0		/* the start; 7 is the last allowed */
#define L_LOOK		1
#define L_RECEIVE	2
#define L_DROP		3
#define L_SEND		4
#define L_ENABLE	5

static udi_pio_trans_t reg_list[] = {
	FROM_MEM(R1, M_POS),
	LABEL(10),
	LOAD(R0, R1),
	COPY(R5, R0), SHL(R5, 16), SHR(R5, 16),		/* the register */
	COPY(R2, R1), ADDI(R2, 4), LOAD(R3, R2),	/* the first value */
	SHR(R0, 16),
	SKIPNZ(R0), END(DONE),
	DEC(R0), SKIPNZ(R0), BR(11),
	DEC(R0), SKIPNZ(R0), BR(12),
	DEC(R0), SKIPNZ(R0), BR(13),
	DEC(R0), SKIPNZ(R0), BR(14),
	DEC(R0), SKIPNZ(R0), BR(15),
	ADDI(R1, ENTRY), TO_MEM(M_POS, R1), END(PAUSED),
	LABEL(11),					/* S_WRITE */
	OUTAT(R3, R5), BR(19),
	LABEL(12),					/* S_READ */
	INAT(R0, R5), STORE(R2, R0), BR(19),
	LABEL(13),					/* S_MII_START */
	MII_IDLE(30, 31),
	ADDI(R2, 4), LOAD(R0, R2), OUT(R0, MAC_MTXD), OUT(R3, MAC_MCTL), BR(19),
	LABEL(14),					/* S_MII_FETCH */
	MII_IDLE(32, 33),
	IN(R0, MAC_MRXD), STORE(R2, R0), BR(19),
	LABEL(17),
	TO_MEM(M_POS, R1), END(AGAIN),
	LABEL(15),					/* S_DRAIN */
	IMM(R4, NP_MAX * (FIFO_SIZE / 4)),
	LABEL(16),
	IN(R0, MAC_NP), ANDI(R0, NP_MAX), SKIPNZ(R0), BR(19),
	IN(R0, MAC_DATA), DEC(R4), SKIPZ(R4), BR(16),
	LABEL(19),
	ADDI(R1, ENTRY), BR(10),

	/* Switch the interrupts off, take what has happened, and the first word
	 * of a received frame if wanted. New events set the status again. */
	LABEL(L_LOOK),
	IMM(R0, 0), OUT(R0, MAC_IM),
	IN(R0, MAC_RIS), OUT(R0, MAC_RIS), TO_MEM(M_STATUS, R0),
	IN(R0, MAC_NP), ANDI(R0, NP_MAX), TO_MEM(M_FRAMES, R0), SKIPNZ(R0), END(0),
	FROM_MEM(R0, M_WANT), SKIPNZ(R0), END(0),
	IN(R0, MAC_DATA), TO_MEM(M_DATA, R0),
	END(0),

	LABEL(L_RECEIVE),
	FIFO(UDI_PIO_REP_IN_IND, M_DATA + 1, 1),
	END(0),

	LABEL(L_DROP),
	FIFO(UDI_PIO_REP_IN_IND, M_DATA + 1, 0),
	END(0),

	LABEL(L_SEND),
	FIFO(UDI_PIO_REP_OUT_IND, M_DATA, 1),
	IMM(R0, TR_NEWTX), OUT(R0, MAC_TR),
	END(0),

	LABEL(L_ENABLE),
	FROM_MEM(R0, M_INTEN), OUT(R0, MAC_IM),
	END(0)
};

/* The two words of register set 1 */
static udi_pio_trans_t user_list[] = {
	IN(R0, 0), TO_MEM(M_DATA, R0),
	IN(R0, 4), TO_MEM(M_DATA + 1, R0),
	END(0)
};

/* Interrupt preprocessing: keep the MAC quiet until a pass has taken the
 * status. The read makes sure that the write has arrived. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* label 0 */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, MAC_RIS), IMM(R1, 0), OR(R1, R0), SHR(R1, 7), SKIPZ(R1), BR(9),
	IN(R1, MAC_IM), AND(R0, R1), SKIPNZ(R0), BR(9),
	IMM(R1, 0), OUT(R1, MAC_IM), IN(R1, MAC_IM),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define ATTRIBUTES	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

/* ---- state ------------------------------------------------------------------- */

enum {
	ST_BIND,			/* resources still come in */
	ST_USER,			/* the user registers were read */
	ST_SCANNED,			/* MAC and PHY have been asked */
	ST_READY,			/* the PHY negotiates */
	ST_IDLE,
	ST_STARTED, ST_STOPPED, ST_FILTERED, ST_TICKED,
	ST_LOOK, ST_LOOKED, ST_FRAME, ST_COPIED,	/* a pass */
	ST_TX,
	ST_LEAVE			/* unbind, and the MAC is off for good */
};

/* rd->want */
#define WANT_RESTART	0x01
#define WANT_FILTER	0x02
#define WANT_LOOK	0x04
#define WANT_TICK	0x08

typedef struct {
	udi_init_context_t init_context;

	/* bus side */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb, *status_gcb;
	udi_pio_handle_t regs;
	udi_pio_handle_t user_regs;	/* register set 1 */
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_ubit8_t	n_attr;
	udi_ubit8_t	attr[8];
	udi_boolean_t	known;		/* factory_mac is set */
	udi_ubit32_t	n_regs;		/* register sets */
	udi_ubit32_t	clock;		/* Hz */
	udi_boolean_t	ready;		/* the bind has completed */
	udi_mgmt_cb_t	*unbind;

	/* the state machine */
	int		st;
	udi_boolean_t	busy;		/* a call has not come back */
	udi_boolean_t	running, again;
	udi_boolean_t	ok;		/* the last list or script has succeeded */
	udi_ubit8_t	entries;	/* of the script */
	udi_ubit8_t	polls;		/* milliseconds that a poll takes */
	/* entries with a result */
	udi_ubit8_t	at_ia0, at_ia1, at_im, at_rctl, at_tctl;
	udi_ubit8_t	at_id, at_bmsr, at_diag;

	/* the controller */
	udi_boolean_t	have_phy;
	udi_ubit8_t	want;
	udi_boolean_t	run, up;
	udi_boolean_t	fresh;		/* started since the last tick */
	udi_boolean_t	hold;		/* do not start before the next one */
	udi_ubit16_t	int_on;		/* MAC_IM as far as we know */
	udi_ubit8_t	mac[6], factory_mac[6];
	udi_ubit8_t	multi[N_MULTI][6];
	udi_ubit8_t	n_multi;
	udi_boolean_t	multi_full;	/* there are more than that */
	udi_boolean_t	promisc, allmulti;
	udi_boolean_t	link_up, link_reported, status_busy;
	udi_boolean_t	link_100, link_fd;
	udi_ubit8_t	stall;
	udi_ubit32_t	tx_done, tx_seen;

	/* frames */
	udi_ubit8_t	rx_left;	/* in this pass */
	udi_ubit16_t	rx_len;		/* without FCS */

	/* the client */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_boolean_t	nsr_bound, enabled;
	udi_nic_cb_t	*enable_cb, *nsr_unbind;
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*tx_free;	/* ours while disabled */
	udi_nic_tx_cb_t	*tx_head, *tx_tail;	/* not in the FIFO yet */
	udi_nic_tx_cb_t	*tx_cb;		/* in it */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;	/* empty */
	udi_nic_rx_cb_t	*rx_cb;		/* for the frame in M_DATA */

	udi_ubit32_t	tx_packets, tx_errors, tx_discards;
	udi_ubit32_t	rx_packets, rx_errors, rx_discards, rx_overruns;
	udi_ubit32_t	n_intr, restarts;
} rdata_t;

static void run(rdata_t *rd);
static void user_read(rdata_t *rd);
static void scanned(rdata_t *rd);
static void phy_ready(rdata_t *rd);
static void leave(rdata_t *rd);

/* ---- the state machine's calls ------------------------------------------------ */

static void
next(rdata_t *rd, int st)
{
	rd->st = st;
	rd->again = TRUE;
}

static void script_go(udi_cb_t *gcb);

static void
pio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_time_t t;

	(void)buf;
	if (st == UDI_OK && (result == PAUSED || (result == AGAIN && rd->polls < POLL_MS))) {
		rd->polls = (udi_ubit8_t)(result == PAUSED ? 0 : rd->polls + 1);
		t.seconds = 0;
		t.nanoseconds = 1000000;
		udi_timer_start(script_go, gcb, t);
		return;
	}
	rd->ok = st == UDI_OK && result == DONE;
	rd->busy = FALSE;
	run(rd);
}

/* Run a PIO list, then go to state st. */
static void
pio(rdata_t *rd, udi_index_t label, int st)
{
	rd->st = st;
	rd->busy = TRUE;
	udi_pio_trans(pio_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

/* Something went wrong. Start again, but only once in a second. */
static void
restart(rdata_t *rd, const char *why)
{
	if (!rd->up || (rd->want & WANT_RESTART))
		return;
	udi_debug_printf("udi_stellaris_enet: %s, restarting\n", why);
	rd->restarts++;
	rd->hold = rd->fresh;
	rd->want |= WANT_RESTART;
}

/* ---- scripts ------------------------------------------------------------------- */

static void
script_go(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	udi_pio_trans(pio_done, rd->io_gcb, rd->regs, L_SCRIPT, NULL, rd->mem);
}

/* Add an entry and return its number, for result(). */
static udi_ubit8_t
add(rdata_t *rd, udi_ubit32_t op, udi_ubit32_t reg, udi_ubit32_t first, udi_ubit32_t second)
{
	udi_ubit32_t *e = rd->mem + M_DATA + rd->entries * 3;

	udi_assert(rd->entries < SCRIPT_ENTRIES);
	e[0] = op << 16 | reg;
	e[1] = first;
	e[2] = second;
	return rd->entries++;
}

static udi_ubit32_t
result(rdata_t *rd, udi_ubit8_t entry)
{
	return rd->mem[M_DATA + entry * 3 + 1];
}

/* Run the script, then go to state st. rd->ok says whether the management port
 * has answered. */
static void
script(rdata_t *rd, int st)
{
	add(rd, S_END, 0, 0, 0);
	rd->entries = 0;
	rd->polls = 0;
	rd->mem[M_POS] = M_DATA * 4;
	pio(rd, L_SCRIPT, st);
}

static void
wr(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t value)
{
	add(rd, S_WRITE, reg, value, 0);
}

static void
phy_rd(rdata_t *rd, unsigned reg, udi_ubit8_t *at)
{
	add(rd, S_MII_START, 0, MCTL_REG(reg) | MCTL_START, 0);
	*at = add(rd, S_MII_FETCH, 0, 0, 0);
}

static void
phy_wr(rdata_t *rd, unsigned reg, udi_ubit32_t value)
{
	add(rd, S_MII_START, 0, MCTL_REG(reg) | MCTL_WRITE | MCTL_START, value);
}

/* A frame on its way gets the time to leave: 1.2 ms at 10 Mbit/s. */
static void
stop(rdata_t *rd)
{
	rd->int_on = 0;
	wr(rd, MAC_IM, 0);
	wr(rd, MAC_RCTL, RCTL_BADCRC);
	if (rd->tx_cb != NULL) {
		add(rd, S_PAUSE, 0, 0, 0);
		add(rd, S_PAUSE, 0, 0, 0);
	}
	wr(rd, MAC_TCTL, 0);
}

static void
station(rdata_t *rd, const udi_ubit8_t *m)
{
	wr(rd, MAC_IA0, m[0] | (udi_ubit32_t)m[1] << 8 | (udi_ubit32_t)m[2] << 16 |
	   (udi_ubit32_t)m[3] << 24);
	wr(rd, MAC_IA1, m[4] | (udi_ubit32_t)m[5] << 8);
}

/* What depends on the link and the client, with the receiver on. It knows all
 * multicasts or none, so wanted() selects them. That also refuses what may come
 * between the two writes of the address. */
static void
settings(rdata_t *rd)
{
	udi_boolean_t multi = rd->allmulti || rd->multi_full || rd->n_multi != 0;

	station(rd, rd->mac);
	wr(rd, MAC_TCTL, TCTL_TXEN | TCTL_PADEN | TCTL_CRC |
	   (rd->link_fd ? TCTL_DUPLEX : 0));
	wr(rd, MAC_RCTL, RCTL_RXEN | RCTL_BADCRC | (multi ? RCTL_AMUL : 0) |
	   (rd->promisc ? RCTL_PRMS : 0));
}

static void
mdc_clock(rdata_t *rd)
{
	wr(rd, MAC_MDV, (rd->clock + 2 * MDC_MAX - 1) / (2 * MDC_MAX) - 1);
}

/* RCTL_RSTFIFO should be enough to empty the receive FIFO. But when QEMU's is
 * full, it only takes frames again after somebody has read all of them. */
static void
start(rdata_t *rd)
{
	stop(rd);
	add(rd, S_DRAIN, 0, 0, 0);
	wr(rd, MAC_RCTL, RCTL_BADCRC | RCTL_RSTFIFO);
	wr(rd, MAC_RIS, INT_BITS);		/* and an empty transmit FIFO */
	wr(rd, MAC_THR, THR_OFF);
	mdc_clock(rd);
	settings(rd);
	script(rd, ST_STARTED);
}

static void
filter(rdata_t *rd)
{
	settings(rd);
	script(rd, ST_FILTERED);
}

/* ---- link state to the client ------------------------------------------------ */

static void link_report(rdata_t *rd);

static void
got_status(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_nic_status_cb_t *cb = UDI_MCB(new_cb, udi_nic_status_cb_t);

	rd->status_busy = FALSE;
	if (!rd->enabled) {
		udi_cb_free(new_cb);
		run(rd);			/* an unbind may wait */
		return;
	}
	rd->link_reported = rd->link_up;
	cb->event = rd->link_up ? UDI_NIC_LINK_UP : UDI_NIC_LINK_DOWN;
	udi_nsr_status_ind(cb);
	link_report(rd);
}

static void
link_report(rdata_t *rd)
{
	if (!rd->enabled || rd->status_busy || rd->link_reported == rd->link_up)
		return;
	rd->status_busy = TRUE;
	udi_cb_alloc(got_status, rd->status_gcb, CB_STATUS, rd->ctrl_channel);
}

/* ST_TICKED: the registers that are read once a second. */
static void
ticked(rdata_t *rd)
{
	udi_ubit32_t bmsr, diag;
	udi_boolean_t up = TRUE, fd = TRUE, fast = TRUE;

	next(rd, ST_IDLE);
	if (!rd->ok) {
		restart(rd, "no answer from the management port");
		return;
	}
	if (!(result(rd, rd->at_rctl) & RCTL_RXEN) || !(result(rd, rd->at_tctl) & TCTL_TXEN))
		restart(rd, "transmitter or receiver off");

	if (rd->have_phy) {
		bmsr = result(rd, rd->at_bmsr) & 0xFFFF;
		diag = result(rd, rd->at_diag);
		up = (bmsr & (BMSR_LINK | BMSR_ANEGDONE)) == (BMSR_LINK | BMSR_ANEGDONE) &&
		     bmsr != 0xFFFF;
		fd = (diag & DIAG_DPLX) != 0;
		fast = (diag & DIAG_RATE) != 0;
	}
	if (up) {
		rd->link_100 = fast;
		if (fd != rd->link_fd) {
			rd->link_fd = fd;
			rd->want |= WANT_FILTER;
		}
	}
	if (up != rd->link_up) {
		rd->link_up = up;
		if (up)
			udi_debug_printf("udi_stellaris_enet: link up, %u Mbit/s, %s duplex\n",
					 rd->link_100 ? 100U : 10U,
					 rd->link_fd ? "full" : "half");
		else
			udi_debug_printf("udi_stellaris_enet: link down\n");
	}
	link_report(rd);
}

/* ---- transmit ---------------------------------------------------------------- */

/* The FIFOs take and give little-endian words. The PIO list moves them in the
 * host's order. */
static void
to_words(rdata_t *rd, udi_size_t words)
{
	udi_ubit8_t *b = (udi_ubit8_t *)(rd->mem + M_DATA);
	udi_ubit32_t *w = rd->mem + M_DATA;
	udi_size_t i;

	for (i = 0; i < words; i++, b += 4)
		w[i] = b[0] | (udi_ubit32_t)b[1] << 8 |
		       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

static void
from_words(rdata_t *rd, udi_size_t words)
{
	udi_ubit8_t *b = (udi_ubit8_t *)(rd->mem + M_DATA);
	udi_ubit32_t *w = rd->mem + M_DATA, v;
	udi_size_t i;

	for (i = 0; i < words; i++, b += 4) {
		v = w[i];
		b[0] = (udi_ubit8_t)v;
		b[1] = (udi_ubit8_t)(v >> 8);
		b[2] = (udi_ubit8_t)(v >> 16);
		b[3] = (udi_ubit8_t)(v >> 24);
	}
}

/* Control blocks without work belong to an enabled client, else to us. */
static void
tx_give_back(rdata_t *rd, udi_nic_tx_cb_t *head)
{
	udi_nic_tx_cb_t *t;

	if (head == NULL)
		return;
	if (rd->enabled) {
		udi_nsr_tx_rdy(head);
		return;
	}
	for (t = head; t->chain != NULL; t = t->chain)
		;
	t->chain = rd->tx_free;
	rd->tx_free = head;
}

/* What the status says about the frame in the FIFO */
static void
tx_reclaim(rdata_t *rd)
{
	udi_ubit32_t status = rd->mem[M_STATUS] & (INT_TXEMP | INT_TXER);
	udi_nic_tx_cb_t *cb = rd->tx_cb;

	if (cb == NULL || status == 0)
		return;
	rd->tx_cb = NULL;
	rd->tx_done++;
	if (status & INT_TXER)
		rd->tx_errors++;
	else
		rd->tx_packets++;
	tx_give_back(rd, cb);
}

/* The MAC has stopped: what it has not sent goes back to the queue. */
static void
tx_unsent(rdata_t *rd)
{
	if (rd->tx_cb == NULL)
		return;
	rd->tx_cb->chain = rd->tx_head;
	if (rd->tx_head == NULL)
		rd->tx_tail = rd->tx_cb;
	rd->tx_head = rd->tx_cb;
	rd->tx_cb = NULL;
}

static void
tx_flush(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = rd->tx_head, *t;

	rd->tx_head = rd->tx_tail = NULL;
	for (t = head; t != NULL; t = t->chain)
		rd->tx_discards++;
	tx_give_back(rd, head);
}

/* ST_TX: write the next frame that waits, if the FIFO is free. Without a link it
 * waits, as then it would only be lost. Then switch the interrupts on again.
 * Without a receive control block they must not report frames, which stay in
 * the FIFO. */
static void
tx_fill(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb = rd->tx_head;
	udi_ubit8_t *data = (udi_ubit8_t *)(rd->mem + M_DATA);
	udi_ubit16_t on;
	udi_size_t len, words;

	if (rd->up && rd->run && !(rd->want & WANT_RESTART) && rd->link_up &&
	    cb != NULL && rd->tx_cb == NULL) {
		rd->tx_head = cb->chain;
		if (rd->tx_head == NULL)
			rd->tx_tail = NULL;
		cb->chain = NULL;
		len = cb->tx_buf->buf_size;
		udi_buf_read(cb->tx_buf, 0, len, data + LEN_SIZE);
		/* The MAC could do it, but not say with what. */
		if (len < MIN_FRAME) {
			udi_memset(data + LEN_SIZE + len, 0, MIN_FRAME - len);
			len = MIN_FRAME;
		}
		data[0] = (udi_ubit8_t)(len - HEADER);
		data[1] = (udi_ubit8_t)((len - HEADER) >> 8);
		len += LEN_SIZE;
		words = (len + 3) / 4;
		udi_memset(data + len, 0, words * 4 - len);
		to_words(rd, words);
		rd->mem[M_COUNT] = (udi_ubit32_t)words;
		rd->tx_cb = cb;
		pio(rd, L_SEND, ST_TX);
		return;
	}
	on = INT_TXEMP | INT_TXER | INT_RXER;
	if (rd->rx_head != NULL)
		on |= INT_RX | INT_FOV;
	if (rd->up && !(rd->want & (WANT_RESTART | WANT_LOOK)) && rd->int_on != on) {
		rd->int_on = on;
		rd->mem[M_INTEN] = on;
		pio(rd, L_ENABLE, ST_IDLE);
	} else
		next(rd, ST_IDLE);
}

static void
tx_req(udi_nic_tx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_nic_tx_cb_t *after;
	udi_size_t len;

	for (; cb != NULL; cb = after) {
		after = cb->chain;
		cb->chain = NULL;
		len = cb->tx_buf != NULL ? cb->tx_buf->buf_size : 0;
		if (!rd->enabled || len < HEADER || len > MAX_FRAME) {
			/* without a frame the client just returns it */
			if (len != 0)
				rd->tx_discards++;
			tx_give_back(rd, cb);
			continue;
		}
		if (rd->tx_tail != NULL)
			rd->tx_tail->chain = cb;
		else
			rd->tx_head = cb;
		rd->tx_tail = cb;
	}
	rd->want |= WANT_LOOK;
	run(rd);
}

/* ---- receive ----------------------------------------------------------------- */

/* ST_LOOK */
static void
look(rdata_t *rd)
{
	rd->mem[M_WANT] = rd->up && rd->enabled && rd->rx_head != NULL && rd->rx_left > 0;
	rd->mem[M_STATUS] = 0;		/* if the list fails */
	rd->int_on = 0;
	if (rd->rx_left == 0)
		rd->want |= WANT_LOOK;
	pio(rd, L_LOOK, ST_LOOKED);
}

/* ST_LOOKED: what has happened is in the memory. */
static void
looked(rdata_t *rd)
{
	udi_ubit32_t status = rd->mem[M_STATUS];
	udi_size_t len = rd->mem[M_DATA] & 0xFFFF;

	if (rd->ok && (status & ~(udi_ubit32_t)INT_BITS)) {
		rd->mem[M_STATUS] = 0;		/* nothing answers */
		rd->ok = FALSE;
	}
	tx_reclaim(rd);
	if (!rd->up) {
		tx_unsent(rd);
		if (!rd->enabled)
			tx_flush(rd);
		next(rd, ST_IDLE);
		return;
	}
	if (!rd->ok) {
		restart(rd, "the status was not read");
		next(rd, ST_IDLE);
		return;
	}
	if (status & INT_FOV)
		rd->rx_overruns++;
	if (status & INT_RXER)
		rd->rx_errors++;
	if (!rd->mem[M_WANT] || rd->mem[M_FRAMES] == 0) {
		next(rd, ST_TX);
		return;
	}
	/* Then this is not where a frame begins, and nothing can tell where the
	 * next one does. */
	if (len < LEN_SIZE + HEADER + FCS || len > FIFO_SIZE) {
		restart(rd, "receive FIFO out of step");
		next(rd, ST_IDLE);
		return;
	}
	rd->rx_left--;
	rd->mem[M_COUNT] = (udi_ubit32_t)(len + 3) / 4 - 1;
	len -= LEN_SIZE + FCS;
	if (len < MIN_FRAME || len > MAX_FRAME) {
		rd->rx_errors++;
		pio(rd, L_DROP, ST_LOOK);
		return;
	}
	rd->rx_len = (udi_ubit16_t)len;
	pio(rd, L_RECEIVE, ST_FRAME);
}

/* The MAC cannot select multicasts, and QEMU's selects nothing, so look at the
 * address again. */
static udi_boolean_t
wanted(rdata_t *rd, const udi_ubit8_t *to, udi_ubit8_t *match)
{
	static const udi_ubit8_t all[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
	int i;

	*match = UDI_NIC_RX_EXACT;
	if (udi_memcmp(to, rd->mac, 6) == 0)
		return TRUE;
	if (udi_memcmp(to, all, 6) == 0) {
		*match = UDI_NIC_RX_BROADCAST;
		return TRUE;
	}
	if (to[0] & 1)
		for (i = 0; i < rd->n_multi; i++)
			if (udi_memcmp(to, rd->multi[i], 6) == 0)
				return TRUE;
	*match = UDI_NIC_RX_UNKNOWN;
	return rd->promisc || ((to[0] & 1) && (rd->allmulti || rd->multi_full));
}

static void
rx_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	rd->rx_cb->rx_buf = buf;
	rd->busy = FALSE;
	run(rd);
}

/* ST_FRAME: the frame is in the memory. */
static void
rx_copy(rdata_t *rd)
{
	const udi_ubit8_t *frame = (const udi_ubit8_t *)(rd->mem + M_DATA) + LEN_SIZE;
	udi_nic_rx_cb_t *cb = rd->rx_head;
	udi_ubit8_t match;

	if (!rd->ok) {
		next(rd, ST_IDLE);
		restart(rd, "a frame was not read");
		return;
	}
	from_words(rd, (LEN_SIZE + rd->rx_len + 3U) / 4);
	if (!wanted(rd, frame, &match)) {
		next(rd, ST_LOOK);
		return;
	}
	rd->rx_cb = cb;
	rd->rx_head = cb->chain;
	if (rd->rx_head == NULL)
		rd->rx_tail = NULL;
	cb->chain = NULL;
	cb->rx_status = 0;
	cb->rx_valid = 0;
	cb->addr_match = match;
	rd->st = ST_COPIED;
	rd->busy = TRUE;
	udi_buf_write(rx_copied, UDI_GCB(cb), frame, rd->rx_len, cb->rx_buf, 0,
		      cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0, rd->path);
}

/* ST_COPIED: deliver it. */
static void
rx_deliver(rdata_t *rd)
{
	udi_nic_rx_cb_t *cb = rd->rx_cb;

	rd->rx_cb = NULL;
	if (rd->enabled) {
		rd->rx_packets++;
		udi_nsr_rx_ind(cb);
	} else {			/* keep it for later, or to free it */
		rd->rx_discards++;
		cb->chain = rd->rx_head;
		if (rd->rx_head == NULL)
			rd->rx_tail = cb;
		rd->rx_head = cb;
	}
	next(rd, ST_LOOK);
}

static void
rx_rdy(udi_nic_rx_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->rx_tail != NULL)
		rd->rx_tail->chain = cb;
	else {
		rd->rx_head = cb;
		rd->want |= WANT_LOOK;		/* a frame may wait for it */
	}
	while (cb->chain != NULL)
		cb = cb->chain;
	rd->rx_tail = cb;
	run(rd);
}

/* ---- the engine -------------------------------------------------------------- */

/* The client has gone and the MAC is off: free what we hold and say so. */
static void
nsr_gone(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->nsr_unbind;
	udi_nic_tx_cb_t *t;
	udi_nic_rx_cb_t *r;

	tx_flush(rd);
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
	udi_channel_close(rd->tx_channel);
	udi_channel_close(rd->rx_channel);
	rd->nsr_unbind = NULL;
	rd->nsr_bound = FALSE;
	udi_nsr_unbind_ack(cb, UDI_OK);
}

/* ST_IDLE: what is next? */
static void
decide(rdata_t *rd)
{
	udi_ubit8_t want = rd->want;

	if (rd->up && (!rd->run || (want & WANT_RESTART))) {
		rd->want = 0;
		rd->up = FALSE;
		stop(rd);
		script(rd, ST_STOPPED);
	} else if (rd->up && (want & WANT_FILTER)) {
		rd->want &= (udi_ubit8_t)~WANT_FILTER;
		filter(rd);
	} else if (rd->up && (want & WANT_TICK)) {
		rd->want &= (udi_ubit8_t)~WANT_TICK;
		rd->at_rctl = add(rd, S_READ, MAC_RCTL, 0, 0);
		rd->at_tctl = add(rd, S_READ, MAC_TCTL, 0, 0);
		if (rd->have_phy) {
			phy_rd(rd, PHY_BMSR, &rd->at_bmsr);
			phy_rd(rd, PHY_DIAG, &rd->at_diag);
		}
		script(rd, ST_TICKED);
	} else if (rd->up && (want & WANT_LOOK)) {
		rd->want &= (udi_ubit8_t)~WANT_LOOK;
		rd->rx_left = RX_PASS;
		next(rd, ST_LOOK);
	} else if (rd->up) {
		return;
	} else if (rd->run) {
		if (rd->hold)
			return;
		rd->want = 0;
		start(rd);
	} else if (!rd->status_busy) {
		if (rd->nsr_unbind != NULL)
			nsr_gone(rd);
		if (rd->unbind != NULL && !rd->nsr_bound) {
			if (rd->ready)
				udi_timer_cancel(rd->timer_gcb);
			rd->ready = FALSE;
			stop(rd);
			if (rd->known)	/* The next driver finds it here. */
				station(rd, rd->factory_mac);
			script(rd, ST_LEAVE);
		}
	}
}

/* ST_STARTED */
static void
started(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;
	udi_nic_tx_cb_t *t;

	next(rd, ST_IDLE);
	rd->up = rd->fresh = TRUE;
	rd->stall = 0;
	rd->want |= WANT_LOOK | WANT_TICK;
	if (!rd->ok) {
		udi_debug_printf("udi_stellaris_enet: the MAC does not start\n");
		rd->want = WANT_RESTART;	/* stop it and wait */
		rd->hold = TRUE;
		if (cb != NULL)
			rd->run = FALSE;
	}
	rd->enable_cb = NULL;
	if (cb == NULL)
		return;
	rd->enabled = rd->ok;
	rd->link_reported = FALSE;
	udi_nsr_enable_ack(cb, rd->ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
	t = rd->tx_free;
	if (rd->ok && t != NULL) {
		rd->tx_free = NULL;
		udi_nsr_tx_rdy(t);
	}
	link_report(rd);
}

static void
step(rdata_t *rd)
{
	switch (rd->st) {
	case ST_USER:
		user_read(rd);
		break;
	case ST_SCANNED:
		scanned(rd);
		break;
	case ST_READY:
		phy_ready(rd);
		break;
	case ST_IDLE:
		decide(rd);
		break;
	case ST_STARTED:
		started(rd);
		break;
	case ST_STOPPED:
		/* Which frames were sent? */
		next(rd, ST_LOOK);
		break;
	case ST_FILTERED:
		next(rd, ST_IDLE);
		if (!rd->ok)
			restart(rd, "the settings were not written");
		break;
	case ST_TICKED:
		ticked(rd);
		break;
	case ST_LOOK:
		look(rd);
		break;
	case ST_LOOKED:
		looked(rd);
		break;
	case ST_FRAME:
		rx_copy(rd);
		break;
	case ST_COPIED:
		rx_deliver(rd);
		break;
	case ST_TX:
		tx_fill(rd);
		break;
	case ST_LEAVE:
		rd->busy = TRUE;		/* nothing else may start */
		leave(rd);
		break;
	default:			/* ST_BIND */
		break;
	}
}

/* Calls may come back at once, and the client may call from within. Both only
 * ask for another round, so the stack does not grow. */
static void
run(rdata_t *rd)
{
	rd->again = TRUE;
	if (rd->running)
		return;
	rd->running = TRUE;
	while (rd->again) {
		rd->again = FALSE;
		if (!rd->busy)
			step(rd);
	}
	rd->running = FALSE;
}

static void
tick(void *context, udi_ubit32_t nmissed)
{
	rdata_t *rd = context;

	(void)nmissed;
	rd->hold = rd->fresh = FALSE;
	if (rd->up && rd->run) {
		if (rd->tx_cb == NULL || rd->tx_done != rd->tx_seen || !rd->link_up)
			rd->stall = 0;
		else if (++rd->stall >= STALL_TICKS)
			restart(rd, "transmitter stuck");
		rd->tx_seen = rd->tx_done;
		rd->want |= WANT_TICK | WANT_LOOK;
	}
	run(rd);
}

/* ---- interrupts -------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->n_intr++;
	rd->int_on = 0;			/* the preprocessing did it */
	udi_intr_event_rdy(cb);
	if (!rd->up)			/* the start looks, too */
		return;
	rd->want |= WANT_LOOK;
	run(rd);
}

/* ---- bind, in the order of the functions ------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_stellaris_enet: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	rd->st = ST_IDLE;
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
	rd->regs = rd->user_regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* Is this a station address? */
static udi_boolean_t
is_station(const udi_ubit8_t *m)
{
	udi_ubit8_t any = 0;
	int i;

	for (i = 0; i < 6; i++)
		any |= m[i];
	return !(m[0] & 1) && any != 0;
}

/* Ask MAC and PHY, and keep the MAC quiet. */
static void
scan(rdata_t *rd)
{
	rd->at_im = add(rd, S_READ, MAC_IM, 0, 0);
	rd->at_rctl = add(rd, S_READ, MAC_RCTL, 0, 0);
	rd->at_tctl = add(rd, S_READ, MAC_TCTL, 0, 0);
	rd->at_ia0 = add(rd, S_READ, MAC_IA0, 0, 0);
	rd->at_ia1 = add(rd, S_READ, MAC_IA1, 0, 0);
	stop(rd);
	mdc_clock(rd);
	phy_rd(rd, PHY_ID1, &rd->at_id);
	phy_rd(rd, PHY_BMSR, &rd->at_bmsr);
	script(rd, ST_SCANNED);
}

/* ST_USER */
static void
user_read(rdata_t *rd)
{
	udi_ubit32_t v[2];
	udi_ubit8_t m[6];
	int i;

	v[0] = rd->mem[M_DATA];
	v[1] = rd->mem[M_DATA + 1];
	for (i = 0; i < 6; i++)
		m[i] = (udi_ubit8_t)(v[i / 3] >> 8 * (i % 3));
	if (rd->ok && !((v[0] | v[1]) & USER_NW) && is_station(m)) {
		udi_memcpy(rd->factory_mac, m, 6);
		rd->known = TRUE;
	}
	scan(rd);
}

static void
got_user_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->user_regs = h;
	rd->st = ST_USER;
	rd->busy = TRUE;
	udi_pio_trans(pio_done, rd->io_gcb, rd->user_regs, 0, NULL, rd->mem);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	if (!rd->known && rd->n_regs > 1)
		udi_pio_map(got_user_regs, gcb, 1, 0, USER_REGS, user_list,
			    NELEM(user_list), ATTRIBUTES, 0, 0);
	else
		scan(rd);
}

static const char *const attributes[] = {
	"stellaris_enet_mac_address",	/* this driver's own, see PROVENANCE.md */
	"plat_clock_frequency",
	"plat_nreg"
};

static void
got_attribute(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ? UDI_ATTR32_GET(rd->attr) : 0;

	switch (rd->n_attr++) {
	case 0:
		if (type == UDI_ATTR_ARRAY8 && len == 6 && is_station(rd->attr)) {
			udi_memcpy(rd->factory_mac, rd->attr, 6);
			rd->known = TRUE;
		}
		break;
	case 1:
		rd->clock = v != 0 && v <= CLOCK_MAX ? v : CLOCK_MAX;
		break;
	default:
		rd->n_regs = v;
		udi_pio_map(got_regs, gcb, 0, 0, ENET_REGS, reg_list, NELEM(reg_list),
			    ATTRIBUTES, 0, 0);
		return;
	}
	udi_instance_attr_get(got_attribute, gcb, attributes[rd->n_attr], 0, rd->attr,
			      sizeof rd->attr);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_instance_attr_get(got_attribute, gcb, attributes[0], 0, rd->attr,
			      sizeof rd->attr);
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
	if (rd->io_gcb == NULL)
		rd->io_gcb = new_cb;
	else if (rd->timer_gcb == NULL)
		rd->timer_gcb = new_cb;
	else {
		rd->status_gcb = new_cb;
		udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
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
		udi_cb_free(UDI_GCB(cb));
		bind_fail(rd, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* ST_SCANNED: is this the MAC, is there a PHY, and what is the station address? */
static void
scanned(rdata_t *rd)
{
	udi_ubit32_t ia0 = result(rd, rd->at_ia0), ia1 = result(rd, rd->at_ia1), id, bmsr;
	udi_ubit8_t *m = rd->factory_mac;
	int i;

	/* First, as an unbind writes it back, also after a bind that fails. */
	if (!rd->known) {			/* firmware may have set it */
		for (i = 0; i < 4; i++)
			m[i] = (udi_ubit8_t)(ia0 >> 8 * i);
		m[4] = (udi_ubit8_t)ia1;
		m[5] = (udi_ubit8_t)(ia1 >> 8);
		rd->known = is_station(m);
	}
	if (!rd->ok) {
		bind_fail(rd, "the management port does not answer", UDI_STAT_NOT_RESPONDING);
		return;
	}
	if ((result(rd, rd->at_im) | result(rd, rd->at_rctl) | result(rd, rd->at_tctl)) &
	    ~(udi_ubit32_t)INT_BITS) {
		bind_fail(rd, "no such controller", UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (!rd->known) {
		bind_fail(rd, "no station address", UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_memcpy(rd->mac, m, 6);
	id = result(rd, rd->at_id) & 0xFFFF;
	bmsr = result(rd, rd->at_bmsr) & 0xFFFF;
	rd->have_phy = id != 0 && id != 0xFFFF && bmsr != 0 && bmsr != 0xFFFF;
	udi_debug_printf("udi_stellaris_enet: MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
			 m[0], m[1], m[2], m[3], m[4], m[5]);
	if (rd->have_phy) {
		phy_wr(rd, PHY_BMCR, BMCR_ANENABLE);	/* and power */
		add(rd, S_PAUSE, 0, 0, 0);
		phy_wr(rd, PHY_ANAR, AN_ALL);
		phy_wr(rd, PHY_BMCR, BMCR_ANENABLE | BMCR_ANRESTART);
	} else {
		/* The PHY is on the chip, so this is QEMU. */
		udi_debug_printf("udi_stellaris_enet: no PHY, taking the link as up\n");
	}
	script(rd, ST_READY);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

/* ST_READY */
static void
phy_ready(rdata_t *rd)
{
	rd->st = ST_BIND;
	if (!rd->ok) {
		bind_fail(rd, "the PHY takes no commands", UDI_STAT_NOT_RESPONDING);
		return;
	}
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, ENET_REGS, intr_list,
		    NELEM(intr_list), ATTRIBUTES, 0, 0);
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
	t.seconds = 1;
	t.nanoseconds = 0;
	udi_timer_start_repeating(tick, rd->timer_gcb, t);
	rd->ready = TRUE;
	rd->bound_cb = NULL;
	next(rd, ST_IDLE);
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
		udi_channel_close(rd->intr_channel);
		bind_fail(rd, "no interrupt", st);
		return;
	}
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ------------------------------------------------------------------ */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

/* ST_LEAVE: no client, no list running, the MAC is off. */
static void
leave(rdata_t *rd)
{
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH, rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_channel_close(rd->intr_channel);
	leave(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->user_regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	if (rd->status_gcb != NULL)
		udi_cb_free(rd->status_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_stellaris_enet: unbound after %u interrupts, %u restarts\n",
			 (unsigned)rd->n_intr, (unsigned)rd->restarts);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_nic control --------------------------------------------------------- */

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

	t->tx_buf = NULL;
	t->chain = rd->tx_free;
	rd->tx_free = t;
	if (++rd->n_tx_cbs < TX_CBS) {
		udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_channel);
		return;
	}
	cb = UDI_MCB(gcb, udi_nic_bind_cb_t);
	cb->media_type = UDI_NIC_FASTETHER;
	cb->min_pdu_size = 0;		/* the usual limits */
	cb->max_pdu_size = 0;
	cb->rx_hw_threshold = RX_CBS;
	cb->capabilities = 0;
	cb->max_perfect_multicast = N_MULTI;
	cb->max_total_multicast = 255;	/* or any number */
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
	udi_cb_alloc(got_tx_cb, gcb, CB_TX, rd->tx_channel);
}

static void
got_tx_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->tx_channel = channel;
	udi_channel_spawn(got_rx_channel, gcb, gcb->channel, rd->rx_index, OPS_RX, rd);
}

static void
nic_bind_req(udi_nic_bind_cb_t *cb, udi_index_t tx_index, udi_index_t rx_index)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->ready || rd->nsr_bound || rd->unbind != NULL) {
		udi_nsr_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->nsr_bound = TRUE;
	/* What the last client has set is not for this one. */
	rd->promisc = rd->allmulti = FALSE;
	rd->n_multi = 0;
	rd->multi_full = FALSE;
	udi_memcpy(rd->mac, rd->factory_mac, 6);
	rd->ctrl_channel = UDI_GCB(cb)->channel;
	rd->rx_index = rx_index;
	udi_channel_spawn(got_tx_channel, UDI_GCB(cb), rd->ctrl_channel, tx_index,
			  OPS_TX, rd);
}

static void
nic_off(rdata_t *rd)
{
	udi_nic_cb_t *cb = rd->enable_cb;

	rd->enabled = rd->run = rd->hold = FALSE;
	rd->enable_cb = NULL;
	if (cb != NULL)
		udi_nsr_enable_ack(cb, UDI_STAT_ABORTED);
	tx_flush(rd);
	run(rd);
}

static void
nic_unbind_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!rd->nsr_bound) {
		/* A client whose bind was refused may send this too. */
		udi_nsr_unbind_ack(cb, UDI_OK);
		return;
	}
	rd->nsr_unbind = cb;
	nic_off(rd);
}

static void
nic_enable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->run || !rd->nsr_bound || rd->nsr_unbind != NULL) {
		udi_nsr_enable_ack(cb, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->run = TRUE;
	rd->enable_cb = cb;
	rd->want |= WANT_RESTART;	/* if a disable has not stopped it yet */
	run(rd);
}

static void
nic_disable_req(udi_nic_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));	/* there is no acknowledgement */
	nic_off(rd);
}

static void
mac_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_nic_ctrl_cb_t *cb = UDI_MCB(gcb, udi_nic_ctrl_cb_t);

	cb->data_buf = buf;
	cb->indicator = 6;
	udi_nsr_ctrl_ack(cb, UDI_OK);
}

static void
nic_ctrl_req(udi_nic_ctrl_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0, at;
	udi_ubit8_t a[6];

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
		/* All addresses to receive from now on start at `indicator'. The
		 * ones before it are those added or removed. */
		if (cb->indicator > len / 6) {
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		rd->n_multi = 0;
		at = (udi_size_t)cb->indicator * 6;
		rd->multi_full = (len - at) / 6 > N_MULTI;
		if (!rd->multi_full)
			for (; at + 6 <= len; at += 6)
				udi_buf_read(cb->data_buf, at, 6,
					     rd->multi[rd->n_multi++]);
		break;
	case UDI_NIC_SET_CURR_MAC:
		if (len >= 6)
			udi_buf_read(cb->data_buf, 0, 6, a);
		if (len < 6 || (a[0] & 1)) {
			udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		udi_memcpy(rd->mac, a, 6);
		break;
	case UDI_NIC_GET_CURR_MAC:
	case UDI_NIC_GET_FACT_MAC:
		udi_buf_write(mac_copied, UDI_GCB(cb),
			      cb->command == UDI_NIC_GET_CURR_MAC ? rd->mac :
			      rd->factory_mac, 6, cb->data_buf, 0, len, rd->path);
		return;
	case UDI_NIC_HW_RESET:
		rd->want |= WANT_RESTART;
		break;
	default:
		udi_nsr_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	/* The registers follow shortly after the acknowledgement. */
	rd->want |= WANT_FILTER;
	udi_nsr_ctrl_ack(cb, UDI_OK);
	run(rd);
}

static void
nic_info_req(udi_nic_info_cb_t *cb, udi_boolean_t reset)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	cb->interface_is_active = rd->enabled;
	cb->link_is_active = rd->link_up;
	cb->is_full_duplex = rd->link_up && rd->link_fd;
	cb->link_mbps = !rd->link_up ? 0 : rd->link_100 ? 100 : 10;
	cb->link_bps = 0;
	cb->tx_packets = rd->tx_packets;
	cb->rx_packets = rd->rx_packets;
	cb->tx_errors = rd->tx_errors;
	cb->rx_errors = rd->rx_errors;
	cb->tx_discards = rd->tx_discards;
	cb->rx_discards = rd->rx_discards;
	cb->tx_underrun = 0;
	cb->rx_overrun = rd->rx_overruns;	/* or more: one bit reports them */
	cb->collisions = 0;		/* not told */
	if (reset) {
		rd->tx_packets = rd->tx_errors = rd->tx_discards = 0;
		rd->rx_packets = rd->rx_errors = rd->rx_discards = 0;
		rd->rx_overruns = 0;
	}
	udi_nsr_info_ack(cb);
}

/* ---- management -------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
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
		if (!rd->ready)
			break;
		udi_strcpy(a[0].attr_name, "if_num");
		UDI_ATTR32_SET(a[0].attr_value, 0);
		a[0].attr_length = sizeof (udi_ubit32_t);
		a[0].attr_type = UDI_ATTR_UBIT32;
		set_string(&a[1], "if_media", "eth");
		for (i = 0; i < 6; i++) {
			id[2 * i] = hex[rd->factory_mac[i] >> 4];
			id[2 * i + 1] = hex[rd->factory_mac[i] & 15];
		}
		id[12] = 0;
		set_string(&a[2], "identifier", id);
		set_string(&a[3], "address_locator", "0");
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
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;		/* run() waits for the client's */
	run(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------- */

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
static udi_nd_ctrl_ops_t ctrl_ops = {
	channel_event_ind, nic_bind_req, nic_unbind_req, nic_enable_req,
	nic_disable_req, nic_ctrl_req, nic_info_req
};
static udi_nd_tx_ops_t tx_ops = {
	channel_event_ind, tx_req, tx_req
};
static udi_nd_rx_ops_t rx_ops = {
	channel_event_ind, rx_rdy
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 4, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_CTRL, META_NIC, UDI_ND_CTRL_OPS_NUM, 0,
	  (udi_ops_vector_t *)&ctrl_ops, op_flags },
	{ OPS_TX, META_NIC, UDI_ND_TX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&tx_ops, op_flags },
	{ OPS_RX, META_NIC, UDI_ND_RX_OPS_NUM, 0,
	  (udi_ops_vector_t *)&rx_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_STATUS, META_NIC, UDI_NIC_STATUS_CB_NUM, 0, 0, NULL },
	{ CB_TX, META_NIC, UDI_NIC_TX_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
