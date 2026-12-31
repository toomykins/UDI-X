/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sun4i_emac/sun4i_emac.c -- UDI network driver (udi_nic) for the
 * EMAC of the Allwinner A10, A10s and A20. See PROVENANCE.md for its sources.
 * One region, strict C90.
 *
 * The driver uses no DMA. Frames go through a receive FIFO and two transmit
 * channels of one frame each, word by word.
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
 *     begins with a reset, which is also the cure for all errors.
 *   - A pass goes from ST_LOOKED over sent and received frames to those that
 *     wait to be sent. It takes a limited number, so that other work gets
 *     its turn.
 *   - Frames that a stop leaves unsent are sent after the next start.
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
#include "sun4i_emac_hw.h"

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
#define NTX		2		/* channels of the transmitter */
#define TX_CBS		16
#define RX_CBS		16		/* what we ask the client for */
#define RX_PASS		16		/* frames in one pass */
#define N_MULTI		16		/* multicast addresses compared exactly */
#define STALL_TICKS	3
#define POLL_MS		100

#define HEADER		14
#define FCS		4
#define MIN_FRAME	60		/* these two without FCS */
#define MAX_FRAME	1518		/* with a VLAN tag */
#define MAX_DROP	2048		/* longer ones are not read, but flushed */

/* ---- register access --------------------------------------------------------- */

/* words of the trans memory */
#define M_POS		0		/* where the script goes on */
#define M_WANT		1		/* in: take the header of a received frame */
#define M_COUNT		2		/* in: words of frame data */
#define M_CHANNEL	3		/* in: for a frame to send, as the next two */
#define M_LEN		4
#define M_INTEN		5		/* in */
#define M_STATUS	6		/* out, as all that follow */
#define M_FRAMES	7
#define M_MAGIC		8
#define M_HEAD		9
#define M_DATA		10		/* a frame or a script */
#define DATA_WORDS	((MAX_FRAME + FCS + 3) / 4)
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

/* Move M_COUNT words between a FIFO port and M_DATA. */
#define FIFO(op, port, mem_stride) \
	IMM(R1, (port)), IMM(R2, M_DATA * 4), FROM_MEM(R4, M_COUNT), \
	{ op, B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, mem_stride, R1, 0, R4) }

/* Wait up to 100 us until these bits of a register are 0, with two labels.
 * R0 is 0 if they are. Changes R4. */
#define WAIT(reg, bits, loop, out) \
	IMM(R4, 20), \
	LABEL(loop), \
	DELAY(5), IN(R0, (reg)), ANDI(R0, (bits)), SKIPNZ(R0), BR(out), \
	DEC(R4), SKIPZ(R4), BR(loop), \
	LABEL(out)

/* A script entry is three words: operation and register, and two values. A
 * read stores its result in the second word. */
#define S_END		0
#define S_WRITE		1		/* value */
#define S_CHANGE	2		/* bits to keep, bits to set */
#define S_READ		3
#define S_MII_READ	4		/* PHY << 8 | register */
#define S_MII_WRITE	5		/* the same, value */
#define S_FLUSHED	6		/* wait for the end of RX_FLUSH */
#define S_PAUSE		7		/* go on a millisecond later */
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
	COPY(R4, R1), ADDI(R4, 8), LOAD(R4, R4),	/* the second */
	SHR(R0, 16),
	SKIPNZ(R0), END(DONE),
	DEC(R0), SKIPNZ(R0), BR(11),
	DEC(R0), SKIPNZ(R0), BR(12),
	DEC(R0), SKIPNZ(R0), BR(13),
	DEC(R0), SKIPNZ(R0), BR(14),
	DEC(R0), SKIPNZ(R0), BR(16),
	DEC(R0), SKIPNZ(R0), BR(18),
	ADDI(R1, ENTRY), TO_MEM(M_POS, R1), END(PAUSED),
	LABEL(11),					/* S_WRITE */
	OUTAT(R3, R5), BR(19),
	LABEL(12),					/* S_CHANGE */
	INAT(R0, R5), AND(R0, R3), OR(R0, R4), OUTAT(R0, R5), BR(19),
	LABEL(13),					/* S_READ */
	INAT(R0, R5), STORE(R2, R0), BR(19),
	/* A read starts when MII_CMD_READ changes to 1. If it does not end, the
	 * next try begins here again. */
	LABEL(14),					/* S_MII_READ */
	IMM(R0, 0), OUT(R0, MII_CMD),
	WAIT(MII_IND, MII_IND_BUSY, 30, 31), SKIPZ(R0), BR(17),
	OUT(R3, MII_ADDR), IMM(R0, MII_CMD_READ), OUT(R0, MII_CMD),
	WAIT(MII_IND, MII_IND_BUSY, 32, 33), SKIPZ(R0), BR(17),
	IMM(R0, 0), OUT(R0, MII_CMD),
	IN(R0, MII_READ), STORE(R2, R0), BR(19),
	LABEL(16),					/* S_MII_WRITE */
	COPY(R5, R4),
	IMM(R0, 0), OUT(R0, MII_CMD),
	WAIT(MII_IND, MII_IND_BUSY, 34, 35), SKIPZ(R0), BR(17),
	OUT(R3, MII_ADDR), OUT(R5, MII_WRITE),
	WAIT(MII_IND, MII_IND_BUSY, 36, 37), SKIPNZ(R0), BR(19),
	LABEL(17),
	TO_MEM(M_POS, R1), END(AGAIN),
	LABEL(18),					/* S_FLUSHED */
	WAIT(RX_CTL, RX_FLUSH, 38, 39),
	LABEL(19),
	ADDI(R1, ENTRY), BR(10),

	/* Switch the interrupts off, take what has happened, and the two words
	 * before a received frame if wanted. New events set the status again. */
	LABEL(L_LOOK),
	IMM(R0, 0), OUT(R0, INT_CTL),
	IN(R0, INT_STA), OUT(R0, INT_STA), TO_MEM(M_STATUS, R0),
	IN(R0, RX_COUNT), TO_MEM(M_FRAMES, R0), SKIPNZ(R0), END(0),
	FROM_MEM(R0, M_WANT), SKIPNZ(R0), END(0),
	IN(R0, RX_DATA), TO_MEM(M_MAGIC, R0),
	IN(R0, RX_DATA), TO_MEM(M_HEAD, R0),
	END(0),

	LABEL(L_RECEIVE),
	FIFO(UDI_PIO_REP_IN_IND, RX_DATA, 1),
	END(0),

	LABEL(L_DROP),
	FIFO(UDI_PIO_REP_IN_IND, RX_DATA, 0),
	END(0),

	LABEL(L_SEND),
	FROM_MEM(R3, M_CHANNEL), OUT(R3, TX_INS),
	FIFO(UDI_PIO_REP_OUT_IND, TX_DATA, 1),
	SHL(R3, 2), FROM_MEM(R0, M_LEN),
	ADDI(R3, TX_PL(0)), OUTAT(R0, R3),
	ADDI(R3, 0x10000 + TX_CTL(0) - TX_PL(0)),
	INAT(R0, R3), ORI(R0, TX_CTL_START), OUTAT(R0, R3),
	END(0),

	LABEL(L_ENABLE),
	FROM_MEM(R0, M_INTEN), OUT(R0, INT_CTL),
	END(0)
};

/* Interrupt preprocessing: keep the EMAC quiet until a pass has taken the
 * status. The read makes sure that the write has arrived. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* label 0 */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, INT_STA), IN(R1, INT_CTL), AND(R0, R1), SKIPNZ(R0), BR(9),
	IMM(R1, 0), OUT(R1, INT_CTL), IN(R1, INT_CTL),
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
	ST_SCANNED,			/* the PHYs have been asked */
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
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_ubit8_t	n_attr;
	udi_ubit8_t	attr[8];
	udi_boolean_t	have_mac;	/* factory_mac is from the attribute */
	udi_boolean_t	known;		/* factory_mac is set */
	udi_boolean_t	ready;		/* the bind has completed */
	udi_mgmt_cb_t	*unbind;

	/* the state machine */
	int		st;
	udi_boolean_t	busy;		/* a call has not come back */
	udi_boolean_t	running, again;
	udi_boolean_t	ok;		/* the last list or script has succeeded */
	udi_ubit8_t	entries;	/* of the script */
	udi_ubit8_t	polls;		/* milliseconds that a poll takes */
	udi_ubit8_t	at_high, at_low;	/* entries with a result */
	udi_ubit8_t	at_ctl, at_bmsr, at_partner;

	/* the EMAC */
	udi_ubit8_t	phy, phy_last;	/* phy_last > phy: search these */
	udi_ubit8_t	want;
	udi_boolean_t	run, up;
	udi_boolean_t	fresh;		/* started since the last tick */
	udi_boolean_t	hold;		/* do not start before the next one */
	udi_ubit16_t	int_on;		/* INT_CTL as far as we know */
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
	udi_ubit8_t	tx_first;	/* the channel that was filled first */
	udi_ubit8_t	tx_aborted;	/* INT_TX() of aborted frames */

	/* the client */
	udi_channel_t	ctrl_channel, tx_channel, rx_channel;
	udi_index_t	rx_index;
	udi_boolean_t	nsr_bound, enabled;
	udi_nic_cb_t	*enable_cb, *nsr_unbind;
	udi_index_t	n_tx_cbs;
	udi_nic_tx_cb_t	*tx_free;	/* ours while disabled */
	udi_nic_tx_cb_t	*tx_head, *tx_tail;	/* not in a channel yet */
	udi_nic_tx_cb_t	*tx_cb[NTX];	/* in the channels */
	udi_nic_rx_cb_t	*rx_head, *rx_tail;	/* empty */
	udi_nic_rx_cb_t	*rx_cb;		/* for the frame in M_DATA */

	udi_ubit32_t	tx_packets, tx_errors, tx_discards;
	udi_ubit32_t	rx_packets, rx_errors, rx_discards;
	udi_ubit32_t	n_intr, restarts;
} rdata_t;

static void run(rdata_t *rd);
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
	udi_debug_printf("udi_sun4i_emac: %s, restarting\n", why);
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

/* The bits that nobody has described stay as they are. */
static void
change(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t clear, udi_ubit32_t set)
{
	add(rd, S_CHANGE, reg, ~clear & 0xFFFFFFFFUL, set);
}

static udi_ubit8_t
phy_rd(rdata_t *rd, unsigned phy, unsigned reg)
{
	return add(rd, S_MII_READ, 0, phy << 8 | reg, 0);
}

static void
phy_wr(rdata_t *rd, unsigned reg, udi_ubit32_t value)
{
	add(rd, S_MII_WRITE, 0, (udi_ubit32_t)rd->phy << 8 | reg, value);
}

static void
stop(rdata_t *rd)
{
	rd->int_on = 0;
	wr(rd, INT_CTL, 0);
	change(rd, EMAC_CTL, CTL_TX | CTL_RX, 0);
}

/* Out of reset, with a management port that works. */
static void
reset(rdata_t *rd)
{
	stop(rd);
	wr(rd, EMAC_CTL, 0);
	add(rd, S_PAUSE, 0, 0, 0);
	wr(rd, EMAC_CTL, CTL_RUN);
	add(rd, S_PAUSE, 0, 0, 0);
	change(rd, MAC_CTL0, CTL0_RESET, CTL0_FLOW);
	change(rd, MII_CFG, MII_CFG_CLOCK, MII_CFG_DIV72);
}

static void
station(rdata_t *rd, const udi_ubit8_t *m)
{
	wr(rd, MAC_A1, (udi_ubit32_t)m[0] << 16 | (udi_ubit32_t)m[1] << 8 | m[2]);
	wr(rd, MAC_A0, (udi_ubit32_t)m[3] << 16 | (udi_ubit32_t)m[4] << 8 | m[5]);
}

/* What depends on the link and the client. The EMAC passes all multicasts, and
 * wanted() selects them: nobody has described its hash. */
static void
settings(rdata_t *rd)
{
	change(rd, MAC_CTL1, CTL1_FD, CTL1_CHECK_LEN | CTL1_CRC | CTL1_PAD |
	       (rd->link_fd ? CTL1_FD : 0));
	wr(rd, MAC_IPGT, rd->link_fd ? IPGT_FD : IPGT_HD);
	change(rd, MAC_SUPP, SUPP_100, rd->link_100 ? SUPP_100 : 0);
	station(rd, rd->mac);
	change(rd, RX_CTL, RX_KNOWN, RX_TYPED | RX_UNICAST | RX_DA_FILTER |
	       RX_MULTICAST | RX_BROADCAST | (rd->promisc ? RX_ALL : 0));
}

static void
start(rdata_t *rd)
{
	reset(rd);
	change(rd, RX_CTL, 0, RX_FLUSH);
	add(rd, S_FLUSHED, 0, 0, 0);
	wr(rd, RX_COUNT, 0);
	wr(rd, INT_STA, INT_ALL);
	change(rd, TX_MODE, TX_MODE_DMA, TX_MODE_ABORTED);
	wr(rd, MAC_IPGR, IPGR_VALUE);
	wr(rd, MAC_CLRT, CLRT_VALUE);
	wr(rd, MAC_MAXF, MAXF_VALUE);
	settings(rd);
	change(rd, EMAC_CTL, 0, CTL_TX | CTL_RX);
	script(rd, ST_STARTED);
}

/* Nothing arrives while the settings change. */
static void
filter(rdata_t *rd)
{
	change(rd, EMAC_CTL, CTL_RX, 0);
	settings(rd);
	change(rd, EMAC_CTL, 0, CTL_RX);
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
	udi_ubit32_t ctl = result(rd, rd->at_ctl), bmsr = result(rd, rd->at_bmsr),
		     partner = result(rd, rd->at_partner);
	udi_boolean_t up, fd, fast;

	next(rd, ST_IDLE);
	if (!rd->ok) {
		restart(rd, "no answer from the management port");
		return;
	}
	if ((ctl & (CTL_TX | CTL_RX)) != (CTL_TX | CTL_RX))
		restart(rd, "transmitter or receiver off");

	bmsr &= 0xFFFF;
	up = (bmsr & (BMSR_LINK | BMSR_ANEGDONE)) == (BMSR_LINK | BMSR_ANEGDONE) &&
	     bmsr != 0xFFFF;
	if (up) {
		fast = (partner & (AN_100FD | AN_100)) != 0;
		fd = (partner & AN_100FD) ||
		     (!(partner & AN_100) && (partner & AN_10FD));
		if (fd != rd->link_fd || fast != rd->link_100) {
			rd->link_fd = fd;
			rd->link_100 = fast;
			rd->want |= WANT_FILTER;
		}
	}
	if (up != rd->link_up) {
		rd->link_up = up;
		if (up)
			udi_debug_printf("udi_sun4i_emac: link up, %u Mbit/s, %s duplex\n",
					 rd->link_100 ? 100U : 10U,
					 rd->link_fd ? "full" : "half");
		else
			udi_debug_printf("udi_sun4i_emac: link down\n");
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

/* Take the oldest frame in `channels', which are INT_TX() bits, or NULL. */
static udi_nic_tx_cb_t *
tx_take(rdata_t *rd, unsigned channels, udi_boolean_t *aborted)
{
	int i, n = rd->tx_first;
	udi_nic_tx_cb_t *cb;

	for (i = 0; i < NTX; i++, n = (n + 1) % NTX) {
		cb = rd->tx_cb[n];
		if (cb == NULL || !(channels & INT_TX(n)))
			continue;
		rd->tx_cb[n] = NULL;
		rd->tx_first = (udi_ubit8_t)((n + 1) % NTX);
		cb->chain = NULL;
		*aborted = (rd->tx_aborted & INT_TX(n)) != 0;
		rd->tx_aborted &= (udi_ubit8_t)~INT_TX(n);
		return cb;
	}
	return NULL;
}

/* An aborted frame may still have an end, or not: that is not documented. So
 * its channel counts as in use until it ends or the MAC is reset. */
static void
tx_reclaim(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *cb;
	udi_ubit32_t status = rd->mem[M_STATUS];
	udi_boolean_t aborted;
	int n;

	for (n = 0; n < NTX; n++)
		if ((status & INT_ABORT(n)) && rd->tx_cb[n] != NULL)
			rd->tx_aborted |= (udi_ubit8_t)INT_TX(n);
	while ((cb = tx_take(rd, status, &aborted)) != NULL) {
		rd->tx_done++;
		if (aborted)
			rd->tx_errors++;
		else
			rd->tx_packets++;
		*end = cb;
		end = &cb->chain;
	}
	tx_give_back(rd, head);
}

/* The MAC has stopped: what it has not sent goes back to the queue. */
static void
tx_unsent(rdata_t *rd)
{
	udi_nic_tx_cb_t *head = NULL, **end = &head, *last = NULL, *cb;
	udi_boolean_t aborted;

	while ((cb = tx_take(rd, ~0U, &aborted)) != NULL) {
		if (aborted) {
			rd->tx_errors++;
			tx_give_back(rd, cb);
			continue;
		}
		last = cb;
		*end = cb;
		end = &cb->chain;
	}
	if (last == NULL)
		return;
	last->chain = rd->tx_head;
	if (rd->tx_head == NULL)
		rd->tx_tail = last;
	rd->tx_head = head;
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

/* ST_TX: write the next frame that waits into a free channel. Without a link it
 * waits, as then it would only be lost. After the last one, switch the
 * interrupts on again. Without a receive control block they must not report
 * frames, which stay in the FIFO. */
static void
tx_fill(rdata_t *rd)
{
	udi_nic_tx_cb_t *cb = rd->tx_head;
	udi_ubit8_t *data = (udi_ubit8_t *)(rd->mem + M_DATA);
	udi_ubit16_t on;
	udi_size_t len, words;
	int n = rd->tx_cb[0] == NULL ? 0 : 1;

	if (rd->up && rd->run && !(rd->want & WANT_RESTART) && rd->link_up &&
	    cb != NULL && rd->tx_cb[n] == NULL) {
		rd->tx_head = cb->chain;
		if (rd->tx_head == NULL)
			rd->tx_tail = NULL;
		cb->chain = NULL;
		len = cb->tx_buf->buf_size;
		udi_buf_read(cb->tx_buf, 0, len, data);
		if (len < MIN_FRAME) {
			udi_memset(data + len, 0, MIN_FRAME - len);
			len = MIN_FRAME;
		}
		words = (len + 3) / 4;
		udi_memset(data + len, 0, words * 4 - len);
		to_words(rd, words);
		rd->mem[M_COUNT] = (udi_ubit32_t)words;
		rd->mem[M_CHANNEL] = (udi_ubit32_t)n;
		rd->mem[M_LEN] = (udi_ubit32_t)len;
		if (rd->tx_cb[(n + 1) % NTX] == NULL)
			rd->tx_first = (udi_ubit8_t)n;
		rd->tx_cb[n] = cb;
		pio(rd, L_SEND, ST_TX);
		return;
	}
	on = rd->rx_head != NULL ? INT_ALL : INT_ALL & ~INT_RX;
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
	udi_ubit32_t head = rd->mem[M_HEAD];
	udi_size_t len = RXH_LEN(head);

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
	if (!rd->mem[M_WANT] || rd->mem[M_FRAMES] == 0) {
		next(rd, ST_TX);
		return;
	}
	/* Then the next words are not where a frame begins, and nothing can tell
	 * where the next one does. */
	if (rd->mem[M_MAGIC] != RX_MAGIC || len == 0 || len > MAX_DROP) {
		restart(rd, "receive FIFO out of step");
		next(rd, ST_IDLE);
		return;
	}
	rd->rx_left--;
	rd->mem[M_COUNT] = (udi_ubit32_t)(len + 3) / 4;
	if (!(head & RXH_OK) || len < MIN_FRAME + FCS || len > MAX_FRAME + FCS) {
		rd->rx_errors++;
		pio(rd, L_DROP, ST_LOOK);
		return;
	}
	rd->rx_len = (udi_ubit16_t)(len - FCS);
	pio(rd, L_RECEIVE, ST_FRAME);
}

/* The meaning of the EMAC's filter bits is known from other drivers only, and it
 * cannot select multicasts, so look at the address again. */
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
	udi_nic_rx_cb_t *cb = rd->rx_head;
	udi_ubit8_t match;

	if (!rd->ok) {
		next(rd, ST_IDLE);
		restart(rd, "a frame was not read");
		return;
	}
	from_words(rd, (rd->rx_len + 3U) / 4);
	if (!wanted(rd, (const udi_ubit8_t *)(rd->mem + M_DATA), &match)) {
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
	udi_buf_write(rx_copied, UDI_GCB(cb), rd->mem + M_DATA, rd->rx_len,
		      cb->rx_buf, 0, cb->rx_buf != NULL ? cb->rx_buf->buf_size : 0,
		      rd->path);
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
		rd->at_ctl = add(rd, S_READ, EMAC_CTL, 0, 0);
		rd->at_bmsr = phy_rd(rd, rd->phy, PHY_BMSR);
		rd->at_partner = phy_rd(rd, rd->phy, PHY_ANLPAR);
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
			wr(rd, EMAC_CTL, 0);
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
		udi_debug_printf("udi_sun4i_emac: the MAC does not start\n");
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
		if ((rd->tx_cb[0] == NULL && rd->tx_cb[1] == NULL) ||
		    rd->tx_done != rd->tx_seen || !rd->link_up)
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
	udi_debug_printf("udi_sun4i_emac: bind failed: %s\n", why);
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
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	unsigned phy;

	rd->regs = h;
	rd->at_high = add(rd, S_READ, MAC_A1, 0, 0);
	rd->at_low = add(rd, S_READ, MAC_A0, 0, 0);
	reset(rd);
	rd->at_bmsr = phy_rd(rd, rd->phy, PHY_BMSR);
	for (phy = rd->phy + 1U; phy <= rd->phy_last; phy++)
		(void)phy_rd(rd, phy, PHY_BMSR);	/* the entries follow */
	script(rd, ST_SCANNED);
}

/* This driver's own, see PROVENANCE.md. */
static const char *const attributes[] = {
	"sun4i_emac_mac_address",
	"sun4i_emac_phy_addr"
};

static void
got_attribute(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	if (rd->n_attr++ == 0) {
		if (type == UDI_ATTR_ARRAY8 && len == 6) {
			udi_memcpy(rd->factory_mac, rd->attr, 6);
			rd->have_mac = TRUE;
		}
	} else if (type == UDI_ATTR_UBIT32 && len == 4 && UDI_ATTR32_GET(rd->attr) < 32)
		rd->phy = rd->phy_last = rd->attr[0];
	if (rd->n_attr < NELEM(attributes))
		udi_instance_attr_get(got_attribute, gcb, attributes[rd->n_attr], 0,
				      rd->attr, sizeof rd->attr);
	else
		udi_pio_map(got_regs, gcb, 0, 0, EMAC_REGS, reg_list,
			    NELEM(reg_list), ATTRIBUTES, 0, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->phy_last = 31;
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

/* ST_SCANNED: is there a PHY, and what is the station address? */
static void
scanned(rdata_t *rd)
{
	udi_ubit32_t high = result(rd, rd->at_high), low = result(rd, rd->at_low), v = 0;
	udi_ubit8_t *m = rd->factory_mac, any = 0;
	udi_ubit8_t at = rd->at_bmsr;
	int i;

	/* First, as an unbind writes it back, also after a bind that fails. */
	if (!rd->have_mac)		/* firmware may have set it */
		for (i = 0; i < 3; i++) {
			m[i] = (udi_ubit8_t)(high >> (16 - 8 * i));
			m[i + 3] = (udi_ubit8_t)(low >> (16 - 8 * i));
		}
	for (i = 0; i < 6; i++)
		any |= m[i];
	rd->known = !(m[0] & 1) && any != 0;
	if (!rd->ok) {
		bind_fail(rd, "the management port does not answer", UDI_STAT_NOT_RESPONDING);
		return;
	}
	for (;; rd->phy++, at++) {
		v = result(rd, at) & 0xFFFF;
		if ((v != 0 && v != 0xFFFF) || rd->phy == rd->phy_last)
			break;
	}
	if (v == 0 || v == 0xFFFF) {
		bind_fail(rd, "no PHY", UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (!rd->known) {
		bind_fail(rd, "no station address", UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_memcpy(rd->mac, m, 6);
	udi_debug_printf("udi_sun4i_emac: MAC %02x:%02x:%02x:%02x:%02x:%02x, PHY %u\n",
			 m[0], m[1], m[2], m[3], m[4], m[5], (unsigned)rd->phy);
	phy_wr(rd, PHY_BMCR, BMCR_ANENABLE);	/* and power */
	add(rd, S_PAUSE, 0, 0, 0);
	phy_wr(rd, PHY_ANAR, AN_ALL);
	phy_wr(rd, PHY_BMCR, BMCR_ANENABLE | BMCR_ANRESTART);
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
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, EMAC_REGS, intr_list,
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
	udi_debug_printf("udi_sun4i_emac: unbound after %u interrupts, %u restarts\n",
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
	cb->rx_overrun = 0;		/* no known register counts these */
	cb->collisions = 0;
	if (reset) {
		rd->tx_packets = rd->tx_errors = rd->tx_discards = 0;
		rd->rx_packets = rd->rx_errors = rd->rx_discards = 0;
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
