/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pl181/pl181.c -- UDI driver for the ARM PrimeCell Multimedia
 * Card Interface, PL180 and PL181, as a udi_x_mmc provider.
 *
 * Parent: the platform bus (udi_x_platform.h): register set 0, interrupt 0
 *	   and plat_clock_frequency, the rate of MCLK.
 * Child:  one slot (mmc_kind "slot").  drivers/udi_sdmmc drives the card.
 *
 * Data moves through a FIFO of 16 words.  The controller cannot stop the
 * card clock when the FIFO is full or empty, so a late driver loses data
 * (RxOverrun, TxUnderrun).  That shapes the driver:
 * - The data of a whole command is kept in memory of the driver.  Nothing is
 *   allocated or copied between the first and the last word.
 * - One trans list moves words for as long as the FIFO has any, and gives up
 *   after FIFO_SPIN looks in vain.  An interrupt at half the FIFO then
 *   continues it.
 * - The card clock is at most MCLK / 2, and halves after each overrun or
 *   underrun.  The card driver repeats the failed command.
 *
 * What the driver cannot see:
 * - Card detect and write protect are signals of the board, not of this
 *   controller.  No CAP_CD, no CAP_WP: an empty slot shows as timeouts.
 * - The platform bus does not say how many data lines are wired.  Only one
 *   is used.
 * - The controller does not report the card's busy signal after a command.
 *   No CAP_BUSY_DETECT: the client polls with CMD13.
 *
 * Interrupts: all enabled causes go to the first of the two outputs, MASK0.
 * The preprocessing list masks them and the region reads the status itself.
 * A 10 ms tick does the same, so a lost interrupt costs time only.
 *
 * One command at a time is on the bus.  adv() runs the state machine: each
 * state starts one asynchronous step, and its callback calls adv() again.
 */

#ifndef UDI_VERSION
#define UDI_VERSION		0x101
#endif
#ifndef UDI_PHYSIO_VERSION
#define UDI_PHYSIO_VERSION	0x101
#endif
#ifndef UDI_X_MMC_VERSION
#define UDI_X_MMC_VERSION	0x091
#endif
#ifndef UDI_X_PLATFORM_VERSION
#define UDI_X_PLATFORM_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_mmc.h>
#include <udi_x_platform.h>
#include "pl181_reg.h"

#define META_BUS	1
#define META_MMC	2

#define OPS_BUS		1
#define OPS_MMC		2
#define OPS_IRQ		3

#define CB_BIND		1
#define CB_GCB		2
#define CB_INTR		3
#define CB_INTR_EVENT	4
#define CB_DETACH	5

#define BLOCK_MAX	512
#define BLOCKS_MAX	64		/* the length register has 16 bits */
#define CHUNK		2048		/* bytes; UDI promises 4000 at most */
#define N_CHUNKS	(BLOCKS_MAX * BLOCK_MAX / CHUNK)
#define FIFO_WORDS	16
#define FIFO_SPIN	64		/* status reads in vain per trans */
#define QD		4		/* cmd_reqs accepted (max_req) */
#define QLEN		8		/* these, ios_reqs and the power-off */
#define N_EVENT		2		/* interrupt event cbs */
#define TICK_MS		10
#define CMD_MS		100		/* longest command and response */
#define RAMP_MS		10		/* the slot's supply */
#define CLOCKS_MS	2		/* 74 clocks at the lowest rate */
#define OCR		0x00300000UL	/* 3.2-3.3 and 3.3-3.4 V */
#define F_MAX		25000000UL	/* default speed */
#define F_SLOW		1000000UL	/* overruns do not go below this */

/* ---- register access ------------------------------------------------------ */

/* Parameters and results are words in the scratch of the engine's cb. */
#define P_WORDS		8
#define P_ARG		0		/* L_COMMAND */
#define P_CMD		1
#define P_MASK		2
#define P_CTRL		3		/* DATACTRL to start with, or 0 */
#define P_TIMER		4
#define P_LENGTH	5
#define P_OFF		0		/* L_READ, L_WRITE: byte offset */
#define P_LEFT		1		/* words to move, and left */
#define P_STATUS	2		/* the last status seen */

/* where a trans may start: UDI allows labels up to 7 for that */
#define L_ID		0
#define L_QUIET		1
#define L_POWER		2
#define L_COMMAND	3
#define L_READ		4
#define L_WRITE		5
#define L_STATUS	6
#define L_ARM		7

#define B4		UDI_PIO_4BYTE
#define R0		UDI_PIO_R0
#define R1		UDI_PIO_R1
#define R3		UDI_PIO_R3
#define R4		UDI_PIO_R4
#define R5		UDI_PIO_R5
#define R6		UDI_PIO_R6
#define R7		UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define COPY(to, from)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (to), B4, (from) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (udi_ubit16_t)(v) }
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define GOTO(n)		{ UDI_PIO_BRANCH, 0, (n) }
/* skip the next operation if ... */
#define IF_ZERO(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define IF_NONZERO(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define IF_NEGATIVE(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define END		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }
/* R6 is the address register for the scratch, R7 the one for data. */
#define GET(r, p)	IMM(R6, 4 * (p)), \
			{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define PUT(p, r)	IMM(R6, 4 * (p)), \
			{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
/*
 * POWER, CLOCK, COMMAND and DATACTRL take a second write only after three
 * cycles of MCLK and two of PCLK.  MCLK_MIN makes that less than 2 us.
 */
#define SETTLE		{ UDI_PIO_DELAY, 0, 2 }
#define MCLK_MIN	2000000UL

#define ID_BYTE(n)	IN(R0, MCI_ID + 4 * (n)), PUT(n, R0)
#define READ_WORD	IN(R0, MCI_FIFO), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R7, B4, R0 }, ADD(R7, 4)
#define WRITE_WORD	{ UDI_PIO_LOAD + UDI_PIO_MEM + R7, B4, R0 }, \
			OUT(R0, MCI_FIFO), ADD(R7, 4)
#define EIGHT(op)	op, op, op, op, op, op, op, op

static udi_pio_trans_t main_list[] = {
	/* L_ID: the identification registers */
	ID_BYTE(0), ID_BYTE(1), ID_BYTE(2), ID_BYTE(3),
	ID_BYTE(4), ID_BYTE(5), ID_BYTE(6), ID_BYTE(7),
	END,

	/*
	 * Stop the data path and mask the interrupts.  P_LEFT is how many
	 * words may still come out of the receive FIFO.  They must not stay
	 * there for the next command.  A stopped data path empties the FIFO
	 * by itself, except in QEMU.
	 */
	LABEL(L_QUIET),
	IMM(R1, 0), OUT(R1, MCI_MASK0), OUT(R1, MCI_MASK1),
	GET(R5, P_LEFT),
	LABEL(20),
	IF_ZERO(R5), GOTO(21),
	ADD(R5, -1),
	IN(R0, MCI_STATUS), SHR(R0, ST_RXDATAAVLBL_BIT), AND(R0, 1),
	IF_ZERO(R0), GOTO(21),
	IN(R0, MCI_FIFO),
	GOTO(20),
	LABEL(21),
	OUT(R1, MCI_DATACTRL), OUT(R1, MCI_COMMAND),
	IMM(R0, ST_STATIC), OUT(R0, MCI_CLEAR),
	SETTLE,
	END,

	LABEL(L_POWER),
	GET(R0, 0), OUT(R0, MCI_POWER),
	GET(R0, 1), OUT(R0, MCI_CLOCK),
	SETTLE,
	END,

	/* A read has to be ready for data before the command goes out. */
	LABEL(L_COMMAND),
	IMM(R1, 0), OUT(R1, MCI_MASK0), OUT(R1, MCI_COMMAND),
	IMM(R0, ST_STATIC), OUT(R0, MCI_CLEAR),
	GET(R1, P_CTRL),
	IF_ZERO(R1), GOTO(22),
	GET(R0, P_TIMER), OUT(R0, MCI_DATATIMER),
	GET(R0, P_LENGTH), OUT(R0, MCI_DATALENGTH),
	OUT(R1, MCI_DATACTRL),
	LABEL(22),
	SETTLE,
	GET(R0, P_ARG), OUT(R0, MCI_ARGUMENT),
	GET(R0, P_CMD), OUT(R0, MCI_COMMAND),
	GET(R0, P_MASK), OUT(R0, MCI_MASK0),
	END,

	/* FIFO to memory: R3 status, R4 looks left, R5 words left */
	LABEL(L_READ),
	GET(R7, P_OFF), GET(R5, P_LEFT), IMM(R4, FIFO_SPIN),
	LABEL(23),
	IN(R3, MCI_STATUS),
	IF_ZERO(R5), GOTO(29),
	COPY(R0, R3), AND(R0, ST_DATA_ERROR),
	IF_NONZERO(R0), GOTO(29),
	COPY(R0, R3), SHR(R0, ST_RXHALFFULL_BIT), AND(R0, 1),
	IF_ZERO(R0), GOTO(24),
	COPY(R0, R5), ADD(R0, -8),
	IF_NEGATIVE(R0), GOTO(24),
	EIGHT(READ_WORD),
	ADD(R5, -8), GOTO(23),
	LABEL(24),
	COPY(R0, R3), SHR(R0, ST_RXDATAAVLBL_BIT), AND(R0, 1),
	IF_ZERO(R0), GOTO(25),
	READ_WORD,
	ADD(R5, -1), GOTO(23),
	LABEL(25),
	ADD(R4, -1),
	IF_NONZERO(R4), GOTO(23),
	LABEL(29),
	PUT(P_OFF, R7), PUT(P_LEFT, R5), PUT(P_STATUS, R3),
	END,

	/*
	 * Memory to FIFO, the first time with the start of the data path.
	 * Only "half empty" says that there is room: until the data path has
	 * started all flags are clear, "full" as well.
	 */
	LABEL(L_WRITE),
	GET(R1, P_CTRL),
	IF_ZERO(R1), GOTO(30),
	IMM(R0, ST_STATIC), OUT(R0, MCI_CLEAR),
	GET(R0, P_TIMER), OUT(R0, MCI_DATATIMER),
	GET(R0, P_LENGTH), OUT(R0, MCI_DATALENGTH),
	OUT(R1, MCI_DATACTRL),
	SETTLE,
	LABEL(30),
	GET(R7, P_OFF), GET(R5, P_LEFT), IMM(R4, FIFO_SPIN),
	LABEL(26),
	IN(R3, MCI_STATUS),
	IF_ZERO(R5), GOTO(29),
	COPY(R0, R3), AND(R0, ST_DATA_ERROR),
	IF_NONZERO(R0), GOTO(29),
	COPY(R0, R3), SHR(R0, ST_TXHALFEMPTY_BIT), AND(R0, 1),
	IF_ZERO(R0), GOTO(28),
	COPY(R0, R5), ADD(R0, -8),
	IF_NEGATIVE(R0), GOTO(27),
	EIGHT(WRITE_WORD),
	ADD(R5, -8), GOTO(26),
	LABEL(27),
	WRITE_WORD,
	ADD(R5, -1), GOTO(26),
	LABEL(28),
	ADD(R4, -1),
	IF_NONZERO(R4), GOTO(26),
	GOTO(29),

	/* the status and the response, with the interrupts masked */
	LABEL(L_STATUS),
	IMM(R1, 0), OUT(R1, MCI_MASK0),
	IN(R0, MCI_STATUS), PUT(0, R0),
	IN(R0, MCI_RESPONSE0), PUT(1, R0),
	IN(R0, MCI_RESPONSE0 + 4), PUT(2, R0),
	IN(R0, MCI_RESPONSE0 + 8), PUT(3, R0),
	IN(R0, MCI_RESPONSE0 + 12), PUT(4, R0),
	END,

	LABEL(L_ARM),
	GET(R0, 0), OUT(R0, MCI_MASK0),
	END
};

/*
 * Interrupt preprocessing.  Label 0 enables (nothing to do).  Labels 1 to 3:
 * not ours if no enabled cause is set, else mask them all.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END,
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, MCI_STATUS), IN(R1, MCI_MASK0),
	{ UDI_PIO_AND + R0, B4, R1 },
	IMM(R1, 0),
	IF_ZERO(R0), GOTO(9),
	OUT(R1, MCI_MASK0),
	END,
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_1BYTE, R0 },
	END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ---------------------------------------------------------------- */

enum { Q_NONE, Q_CMD, Q_IOS, Q_OFF };	/* Q_OFF: the child unbinds */

typedef struct {
	int		kind;
	void		*cb;
} req_t;

enum { CHILD_NONE, CHILD_BOUND, CHILD_UNBINDING };

enum {
	S_BIND_ID, S_BIND_QUIET, S_BIND_OFF, S_BIND_REST,
	S_IDLE,
	S_OFF, S_OFF_DONE,
	S_IOS, S_IOS_RAMP, S_IOS_ON, S_IOS_CLOCKS, S_IOS_DONE,
	S_CMD, S_ISSUE, S_WAIT, S_LOOK, S_MOVE, S_MOVED,
	S_QUIET, S_SLOWER, S_COPY, S_COPIED, S_ACK,
	S_LEAVE, S_LEAVE_POWER, S_LEAVE_INTR, S_LEAVE_FREE, S_GONE
};

typedef struct {
	udi_init_context_t init_context;

	/* bind and management */
	udi_channel_event_cb_t *bound_cb;	/* while binding */
	udi_bus_bind_cb_t *bus_cb;
	udi_mgmt_cb_t	*unbind_cb;
	udi_channel_t	intr_chan;
	udi_boolean_t	intr_attached;
	udi_boolean_t	bound;
	udi_boolean_t	enumerated;
	int		count;			/* loops of the bind */
	udi_ubit8_t	attr[8];

	/* resources */
	udi_cb_t	*eng, *tick_cb;
	udi_pio_handle_t pio, intr_pio;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit32_t	*chunk[N_CHUNKS];	/* data in FIFO words */

	/* the engine */
	int		state;
	udi_boolean_t	wait;		/* a callback will call adv() */
	udi_boolean_t	in_adv, again;
	udi_status_t	pio_status;	/* of the last trans */
	req_t		q[QLEN];
	int		q_head, q_len;
	int		n_cmds;		/* cmd_reqs not acknowledged */
	req_t		cur;

	/* the slot */
	udi_ubit32_t	mclk;
	int		child;
	udi_boolean_t	power;
	udi_ubit32_t	divider;
	udi_ubit32_t	hz;		/* card clock, 0: stopped */
	udi_ubit32_t	new_divider, new_hz;

	/* the command */
	udi_status_t	status;		/* the first error */
	udi_boolean_t	stopping;	/* CMD12 is under way */
	udi_boolean_t	cmd_open;	/* no response yet */
	udi_boolean_t	start;		/* a write whose data has to start */
	udi_boolean_t	slower;
	udi_ubit32_t	ctrl;		/* DATACTRL, 0: no data */
	udi_ubit32_t	bytes, words;
	udi_ubit32_t	pos;		/* words moved */
	udi_ubit32_t	data_ms;	/* longest pause in the data */
	udi_sbit32_t	left_ms;	/* until the step times out */
	udi_ubit32_t	resp[4], stop_resp, detail;
	udi_boolean_t	kick, due;	/* interrupt, tick */
	udi_boolean_t	ticking;
} mci_t;

typedef struct {
	mci_t		*m;
	udi_ubit32_t	child_ID;
} child_chan_t;

static void adv(mci_t *m);

/* ---- the engine's steps --------------------------------------------------- */

static void
put(mci_t *m, int i, udi_ubit32_t v)
{
	udi_memcpy((udi_ubit8_t *)m->eng->scratch + 4 * i, &v, 4);
}

static udi_ubit32_t
get(const mci_t *m, int i)
{
	udi_ubit32_t v;

	udi_memcpy(&v, (udi_ubit8_t *)m->eng->scratch + 4 * i, 4);
	return v;
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	mci_t *m = gcb->context;

	(void)buf;
	(void)result;
	m->pio_status = st;
	m->wait = FALSE;
	adv(m);
}

static void
run(mci_t *m, udi_index_t label, void *mem, int next)
{
	m->wait = TRUE;
	m->state = next;
	udi_pio_trans(trans_done, m->eng, m->pio, label, NULL, mem);
}

static void
slept(udi_cb_t *gcb)
{
	mci_t *m = gcb->context;

	m->wait = FALSE;
	adv(m);
}

static void
sleep_ms(mci_t *m, udi_ubit32_t ms, int next)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	m->wait = TRUE;
	m->state = next;
	udi_timer_start(slept, m->eng, t);
}

static void
set_power(mci_t *m, udi_ubit32_t power, udi_ubit32_t clock, int next)
{
	put(m, 0, power);
	put(m, 1, clock);
	run(m, L_POWER, NULL, next);
}

/* ---- wake-ups ------------------------------------------------------------- */

static void
tick(udi_cb_t *gcb);

static void
tick_start(mci_t *m)
{
	udi_time_t t;

	if (m->ticking)
		return;
	t.seconds = 0;
	t.nanoseconds = TICK_MS * 1000000UL;
	m->ticking = TRUE;
	udi_timer_start(tick, m->tick_cb, t);
}

/* Runs during commands.  The first one may come early: CMD_MS allows it. */
static void
tick(udi_cb_t *gcb)
{
	mci_t *m = gcb->context;

	m->ticking = FALSE;
	if (m->cur.kind != Q_CMD)
		return;
	if (m->left_ms > 0)
		m->left_ms -= TICK_MS;
	m->due = TRUE;
	tick_start(m);
	adv(m);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	mci_t *m = UDI_GCB(cb)->context;

	(void)flags;
	udi_intr_event_rdy(cb);
	m->kick = TRUE;
	adv(m);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- requests ------------------------------------------------------------- */

static udi_boolean_t
q_put(mci_t *m, int kind, void *cb)
{
	req_t *r;

	if (m->q_len == QLEN)
		return FALSE;
	r = &m->q[(m->q_head + m->q_len++) % QLEN];
	r->kind = kind;
	r->cb = cb;
	return TRUE;
}

static req_t
q_get(mci_t *m)
{
	req_t r = m->q[m->q_head];

	m->q_head = (m->q_head + 1) % QLEN;
	m->q_len--;
	return r;
}

/* answer a command that did not run */
static void
cmd_refuse(udi_x_mmc_cmd_cb_t *cb, udi_status_t st)
{
	cb->resp[0] = cb->resp[1] = cb->resp[2] = cb->resp[3] = 0;
	cb->done = cb->stop_resp = cb->detail = 0;
	udi_x_mmc_cmd_ack(cb, st);
}

static udi_ubit8_t
slot_state(const mci_t *m)
{
	return (udi_ubit8_t)(UDI_X_MMC_ST_PRESENT |
			     (m->power ? UDI_X_MMC_ST_POWERED : 0));
}

static void
ios_answer(mci_t *m, udi_x_mmc_ios_cb_t *cb, udi_status_t st)
{
	cb->clock = m->hz;
	cb->state = slot_state(m);
	cb->slot_gen = 1;
	udi_x_mmc_ios_ack(cb, st);
}

/* ---- bus settings --------------------------------------------------------- */

static udi_ubit32_t
f_min(const mci_t *m)
{
	return (m->mclk + 2 * CLOCK_DIV_MAX + 1) / (2 * (CLOCK_DIV_MAX + 1));
}

static udi_ubit32_t
f_max(const mci_t *m)
{
	return m->mclk / 2 < F_MAX ? m->mclk / 2 : F_MAX;
}

/* check an ios_req and start on it; FALSE: refused, nothing changed */
static udi_boolean_t
ios_begin(mci_t *m, const udi_x_mmc_ios_cb_t *cb)
{
	udi_ubit32_t want = cb->clock;

	if (cb->power == UDI_X_MMC_POWER_OFF) {
		m->new_hz = 0;
		set_power(m, 0, 0, S_IOS_DONE);
		return TRUE;
	}
	if (cb->power != UDI_X_MMC_POWER_ON || cb->vdd > 31 ||
	    !(OCR >> cb->vdd & 1) || cb->bus_width != 1 ||
	    cb->timing != UDI_X_MMC_TIMING_LEGACY ||
	    cb->signal != UDI_X_MMC_SIGNAL_330 ||
	    (want != 0 && want < f_min(m)))
		return FALSE;
	if (want > f_max(m))
		want = f_max(m);
	m->new_hz = 0;
	m->new_divider = 0;
	if (want != 0) {
		/* rounded up, so that the clock is not faster than asked */
		m->new_divider = (m->mclk + 2 * want - 1) / (2 * want) - 1;
		m->new_hz = m->mclk / (2 * (m->new_divider + 1));
	}
	if (m->power)
		m->state = S_IOS_ON;
	else
		set_power(m, POWER_UP, 0, S_IOS_RAMP);
	return TRUE;
}

/* ---- commands ------------------------------------------------------------- */

static udi_status_t
cmd_check(const mci_t *m, const udi_x_mmc_cmd_cb_t *cb)
{
	if (cb->slot_gen > 1)
		return UDI_X_MMC_STAT_CARD_CHANGED;
	if (!m->power || m->hz == 0)
		return UDI_STAT_INVALID_STATE;
	if (cb->opcode > 63 || cb->data > UDI_X_MMC_DATA_WRITE)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (cb->resp_type > UDI_X_MMC_RSP_R7)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data == UDI_X_MMC_DATA_NONE)
		return UDI_OK;
	if (cb->blksz == 0 || cb->blksz > BLOCK_MAX || cb->blocks == 0 ||
	    cb->blocks > BLOCKS_MAX || cb->resp_type == UDI_X_MMC_RSP_NONE)
		return UDI_STAT_NOT_UNDERSTOOD;
	/* the block length register holds a power of two */
	if ((cb->blksz & (cb->blksz - 1)) != 0 ||
	    (cb->data_flags & UDI_X_MMC_DATA_F_SET_COUNT))
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->data == UDI_X_MMC_DATA_WRITE && (cb->data_buf == NULL ||
	    cb->data_buf->buf_size != (udi_size_t)cb->blocks * cb->blksz))
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static udi_ubit32_t
chunk_bytes(const mci_t *m, int i)
{
	udi_ubit32_t left = m->bytes - (udi_ubit32_t)i * CHUNK;

	return left < CHUNK ? left : CHUNK;
}

/* The first byte on the card bus is the low byte of a FIFO word. */
static void
bytes_to_words(udi_ubit32_t *w, udi_ubit32_t bytes)
{
	udi_ubit32_t i;

	for (i = 0; i < (bytes + 3) / 4; i++) {
		const udi_ubit8_t *p = (const udi_ubit8_t *)&w[i];

		w[i] = p[0] | (udi_ubit32_t)p[1] << 8 |
			(udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
	}
}

static void
words_to_bytes(udi_ubit32_t *w, udi_ubit32_t bytes)
{
	udi_ubit32_t i, v;

	for (i = 0; i < (bytes + 3) / 4; i++) {
		udi_ubit8_t *p = (udi_ubit8_t *)&w[i];

		v = w[i];
		p[0] = (udi_ubit8_t)v;
		p[1] = (udi_ubit8_t)(v >> 8);
		p[2] = (udi_ubit8_t)(v >> 16);
		p[3] = (udi_ubit8_t)(v >> 24);
	}
}

static void
cmd_begin(mci_t *m)
{
	udi_x_mmc_cmd_cb_t *cb = m->cur.cb;
	udi_status_t st = cmd_check(m, cb);
	udi_ubit32_t log;
	int i;

	if (st != UDI_OK) {
		m->cur.kind = Q_NONE;
		m->state = S_IDLE;
		m->n_cmds--;
		cmd_refuse(cb, st);
		return;
	}
	m->status = UDI_OK;
	m->stopping = m->start = m->slower = FALSE;
	m->ctrl = m->bytes = m->words = m->pos = 0;
	m->resp[0] = m->resp[1] = m->resp[2] = m->resp[3] = 0;
	m->stop_resp = m->detail = 0;
	if (cb->data != UDI_X_MMC_DATA_NONE) {
		for (log = 0; (1UL << log) < cb->blksz; log++)
			;
		m->ctrl = DATACTRL_ENABLE | log << DATACTRL_BLOCK_SHIFT;
		m->bytes = cb->blocks * cb->blksz;
		m->words = (m->bytes + 3) / 4;
		m->data_ms = cb->timeout_ms != 0 ? cb->timeout_ms :
			cb->data == UDI_X_MMC_DATA_WRITE ? 3000 : 1000;
		if (m->data_ms > 0x3FFFFFFFUL)
			m->data_ms = 0x3FFFFFFFUL;
	}
	if (cb->data == UDI_X_MMC_DATA_READ)
		m->ctrl |= DATACTRL_READ;
	else if (cb->data == UDI_X_MMC_DATA_WRITE)
		for (i = 0; (udi_ubit32_t)i * CHUNK < m->bytes; i++) {
			m->chunk[i][(chunk_bytes(m, i) - 1) / 4] = 0;
			udi_buf_read(cb->data_buf, (udi_size_t)i * CHUNK,
				     chunk_bytes(m, i), m->chunk[i]);
			bytes_to_words(m->chunk[i], chunk_bytes(m, i));
		}
	tick_start(m);
	m->state = S_ISSUE;
}

/* the hardware's timeout in card clocks, a little before our own */
static udi_ubit32_t
data_timer(const mci_t *m)
{
	udi_ubit32_t khz = m->hz / 1000 + 1;

	return m->data_ms > 0xFFFFFFFFUL / khz ? 0xFFFFFFFFUL :
		m->data_ms * khz;
}

/*
 * The time until the next sign of progress: the pause allowed, and one block
 * on the bus.  The FIFO may take that long to become half full or empty.
 */
static void
expect_data(mci_t *m)
{
	m->left_ms = (udi_sbit32_t)(m->data_ms +
				    BLOCK_MAX * 8 / (m->hz / 1000 + 1) +
				    3 * TICK_MS);
}

/* the command, or the CMD12 that ends it */
static void
issue(mci_t *m)
{
	const udi_x_mmc_cmd_cb_t *cb = m->cur.cb;
	udi_ubit32_t cmd = COMMAND_ENABLE;

	if (m->stopping)
		cmd |= COMMAND_RESPONSE | 12;
	else {
		cmd |= cb->opcode;
		if (cb->resp_type != UDI_X_MMC_RSP_NONE)
			cmd |= COMMAND_RESPONSE;
		if (cb->resp_type == UDI_X_MMC_RSP_R2)
			cmd |= COMMAND_LONG;
	}
	put(m, P_ARG, m->stopping ? 0 : cb->arg);
	put(m, P_CMD, cmd);
	put(m, P_MASK, ST_CMD_ANY);
	put(m, P_CTRL, !m->stopping && (m->ctrl & DATACTRL_READ) ? m->ctrl : 0);
	put(m, P_TIMER, data_timer(m));
	put(m, P_LENGTH, m->bytes);
	m->cmd_open = TRUE;
	m->kick = m->due = FALSE;
	m->left_ms = CMD_MS;
	run(m, L_COMMAND, NULL, S_WAIT);
}

/* wait for the interrupt that the present phase of the command ends with */
static void
arm(mci_t *m)
{
	udi_ubit32_t mask = ST_CMD_ANY;

	if (!m->cmd_open) {
		mask = ST_DATA_ERROR;
		if (m->pos == m->words)
			mask |= ST_DATAEND;
		else if (!(m->ctrl & DATACTRL_READ))
			mask |= 1UL << ST_TXHALFEMPTY_BIT;
		else if (m->words - m->pos >= FIFO_WORDS / 2)
			mask |= 1UL << ST_RXHALFFULL_BIT;
		else
			mask |= 1UL << ST_RXDATAAVLBL_BIT;
	}
	put(m, 0, mask);
	run(m, L_ARM, NULL, S_WAIT);
}

/* the command failed: stop the card if it may be sending or receiving */
static void
cmd_error(mci_t *m, udi_status_t st)
{
	const udi_x_mmc_cmd_cb_t *cb = m->cur.cb;

	if (m->status == UDI_OK)
		m->status = st;
	m->state = S_QUIET;
	if (m->ctrl != 0 && st != UDI_STAT_TERMINATED)
		udi_debug_printf("pl181: CMD%u failed (0x%x), status 0x%x\n",
				 (unsigned)cb->opcode, (unsigned)st,
				 (unsigned)m->detail);
	if (m->ctrl != 0 && !m->stopping &&
	    (cb->data_flags & UDI_X_MMC_DATA_F_STOP) &&
	    st != UDI_X_MMC_STAT_CMD_TIMEOUT) {
		m->stopping = TRUE;
		m->state = S_ISSUE;
	}
}

/* TRUE if the status reports a data error, which ends the command */
static udi_boolean_t
data_error(mci_t *m, udi_ubit32_t status)
{
	if (!(status & ST_DATA_ERROR))
		return FALSE;
	m->detail = status;
	if (status & (ST_RXOVERRUN | ST_TXUNDERRUN))
		m->slower = TRUE;
	cmd_error(m, status & ST_DATACRCFAIL ? UDI_X_MMC_STAT_DATA_CRC :
		  status & ST_DATATIMEOUT ? UDI_X_MMC_STAT_DATA_TIMEOUT :
		  UDI_X_MMC_STAT_DATA_ERROR);
	return TRUE;
}

/* L_STATUS has run: what has happened? */
static void
look(mci_t *m)
{
	const udi_x_mmc_cmd_cb_t *cb = m->cur.cb;
	udi_ubit32_t status = get(m, 0);
	int i;

	if (!m->stopping)
		m->detail = status;
	if (m->pio_status != UDI_OK) {
		cmd_error(m, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (m->child == CHILD_UNBINDING && m->status == UDI_OK) {
		cmd_error(m, UDI_STAT_TERMINATED);
		return;
	}
	if (m->cmd_open) {
		if (status & ST_CMDTIMEOUT) {
			cmd_error(m, UDI_X_MMC_STAT_CMD_TIMEOUT);
			return;
		}
		/* R3 has no CRC, so the check of it fails */
		if ((status & ST_CMDCRCFAIL) &&
		    (m->stopping || cb->resp_type != UDI_X_MMC_RSP_R3)) {
			cmd_error(m, UDI_X_MMC_STAT_CMD_CRC);
			return;
		}
		if (!(status & ST_CMD_ANY)) {
			if (m->left_ms <= 0)
				cmd_error(m, UDI_STAT_HW_PROBLEM);
			else
				arm(m);
			return;
		}
		m->cmd_open = FALSE;
		if (m->stopping) {
			m->stop_resp = get(m, 1);
			m->state = S_QUIET;
			return;
		}
		if (cb->resp_type == UDI_X_MMC_RSP_R2) {
			for (i = 0; i < 4; i++)
				m->resp[i] = get(m, 1 + i);
			m->resp[3] &= 0xFFFFFF00UL;	/* its CRC */
		} else if (cb->resp_type != UDI_X_MMC_RSP_NONE)
			m->resp[0] = get(m, 1);
		if (m->ctrl == 0) {
			m->state = S_ACK;
			return;
		}
		expect_data(m);
		if (!(m->ctrl & DATACTRL_READ)) {
			/* only now may the data path send */
			m->start = TRUE;
			m->state = S_MOVE;
			return;
		}
	}
	if (data_error(m, status))
		return;
	if (m->pos == m->words && (status & ST_DATAEND)) {
		m->state = S_QUIET;
		if (cb->data_flags & UDI_X_MMC_DATA_F_STOP) {
			m->stopping = TRUE;
			m->state = S_ISSUE;
		}
	} else if (m->left_ms <= 0)
		cmd_error(m, UDI_X_MMC_STAT_DATA_TIMEOUT);
	else if (m->pos < m->words)
		m->state = S_MOVE;
	else
		arm(m);
}

static void
move(mci_t *m)
{
	udi_ubit32_t in_chunk = m->pos % (CHUNK / 4);
	udi_ubit32_t n = m->words - m->pos;

	if (n > CHUNK / 4 - in_chunk)
		n = CHUNK / 4 - in_chunk;
	put(m, P_OFF, in_chunk * 4);
	put(m, P_LEFT, n);
	put(m, P_CTRL, m->start ? m->ctrl : 0);
	put(m, P_TIMER, data_timer(m));
	put(m, P_LENGTH, m->bytes);
	m->start = FALSE;
	run(m, m->ctrl & DATACTRL_READ ? L_READ : L_WRITE,
	    m->chunk[m->pos / (CHUNK / 4)], S_MOVED);
}

static void
moved(mci_t *m)
{
	udi_ubit32_t before = m->pos;

	if (m->pio_status != UDI_OK) {
		cmd_error(m, UDI_STAT_HW_PROBLEM);
		return;
	}
	/* the offset where the list stopped is a multiple of 4, <= CHUNK */
	m->pos = before - before % (CHUNK / 4) + get(m, P_OFF) / 4;
	if (m->pos != before)
		expect_data(m);
	if (data_error(m, get(m, P_STATUS)))
		return;
	if (get(m, P_LEFT) != 0)
		arm(m);			/* the FIFO has to catch up */
	else if (m->pos < m->words)
		m->state = S_MOVE;
	else {
		m->kick = TRUE;		/* the end is near: look at once */
		m->state = S_WAIT;
	}
}

static void
copied(udi_cb_t *gcb, udi_buf_t *new_buf)
{
	mci_t *m = gcb->context;

	((udi_x_mmc_cmd_cb_t *)m->cur.cb)->data_buf = new_buf;
	m->count++;
	m->wait = FALSE;
	adv(m);
}

/* a chunk of what was read; the first replaces what the buffer had */
static void
copy(mci_t *m)
{
	udi_x_mmc_cmd_cb_t *cb = m->cur.cb;
	udi_ubit32_t n = chunk_bytes(m, m->count);

	words_to_bytes(m->chunk[m->count], n);
	m->wait = TRUE;
	m->state = S_COPIED;
	udi_buf_write(copied, m->eng, m->chunk[m->count], n, cb->data_buf,
		      (udi_size_t)m->count * CHUNK,
		      m->count == 0 && cb->data_buf != NULL ?
		      cb->data_buf->buf_size : 0, m->path);
}

static void
cmd_end(mci_t *m)
{
	udi_x_mmc_cmd_cb_t *cb = m->cur.cb;
	int i;

	for (i = 0; i < 4; i++)
		cb->resp[i] = m->resp[i];
	cb->done = m->status == UDI_OK ? cb->blocks : 0;
	cb->stop_resp = m->stop_resp;
	cb->detail = m->detail;
	m->cur.kind = Q_NONE;
	m->state = S_IDLE;
	m->n_cmds--;
	udi_x_mmc_cmd_ack(cb, m->status);
}

/* ---- the state machine ---------------------------------------------------- */

static void bind_step(mci_t *m);
static void leave_step(mci_t *m);

static void
step(mci_t *m)
{
	udi_x_mmc_info_cb_t *info;
	udi_x_mmc_ios_cb_t *ios;

	switch (m->state) {
	case S_IDLE:
		if (m->q_len > 0) {
			m->cur = q_get(m);
			m->state = m->cur.kind == Q_CMD ? S_CMD :
				m->cur.kind == Q_IOS ? S_IOS : S_OFF;
			break;
		}
		if (m->unbind_cb == NULL || m->child != CHILD_NONE)
			return;
		m->state = S_LEAVE;
		break;

	case S_OFF:
		set_power(m, 0, 0, S_OFF_DONE);
		return;
	case S_OFF_DONE:
		info = m->cur.cb;
		m->cur.kind = Q_NONE;
		m->state = S_IDLE;
		m->power = FALSE;
		m->hz = 0;
		m->child = CHILD_NONE;
		udi_x_mmc_unbind_ack(info);
		break;

	case S_IOS:
		if (!ios_begin(m, m->cur.cb)) {
			ios = m->cur.cb;
			m->cur.kind = Q_NONE;
			m->state = S_IDLE;
			ios_answer(m, ios, UDI_STAT_NOT_SUPPORTED);
		}
		break;
	case S_IOS_RAMP:
		sleep_ms(m, RAMP_MS, S_IOS_ON);
		return;
	case S_IOS_ON:
		set_power(m, POWER_ON, m->new_hz != 0 ?
			  CLOCK_ENABLE | m->new_divider : 0, S_IOS_CLOCKS);
		return;
	case S_IOS_CLOCKS:
		/* a card needs 74 clocks before its first command */
		if (m->hz == 0 && m->new_hz != 0) {
			sleep_ms(m, CLOCKS_MS, S_IOS_DONE);
			return;
		}
		m->state = S_IOS_DONE;
		break;
	case S_IOS_DONE:
		ios = m->cur.cb;
		m->cur.kind = Q_NONE;
		m->state = S_IDLE;
		m->power = ios->power == UDI_X_MMC_POWER_ON;
		m->divider = m->new_divider;
		m->hz = m->new_hz;
		ios_answer(m, ios, m->pio_status == UDI_OK ? UDI_OK :
			   UDI_STAT_HW_PROBLEM);
		break;

	case S_CMD:
		cmd_begin(m);
		break;
	case S_ISSUE:
		issue(m);
		return;
	case S_WAIT:
		if (!m->kick && !m->due &&
		    !(m->child == CHILD_UNBINDING && m->status == UDI_OK))
			return;
		m->kick = m->due = FALSE;
		run(m, L_STATUS, NULL, S_LOOK);
		return;
	case S_LOOK:
		look(m);
		break;
	case S_MOVE:
		move(m);
		return;
	case S_MOVED:
		moved(m);
		break;
	case S_QUIET:
		put(m, P_LEFT, m->ctrl & DATACTRL_READ ?
		    m->words - m->pos + FIFO_WORDS : 0);
		m->count = 0;
		run(m, L_QUIET, NULL, S_SLOWER);
		return;
	case S_SLOWER:
		m->state = m->status == UDI_OK && (m->ctrl & DATACTRL_READ) ?
			S_COPY : S_ACK;
		if (!m->slower || m->hz / 2 < F_SLOW)
			break;
		m->divider = 2 * m->divider + 1;
		m->hz = m->mclk / (2 * (m->divider + 1));
		udi_debug_printf("pl181: FIFO served too late, card clock "
				 "now %u Hz\n", (unsigned)m->hz);
		set_power(m, POWER_ON, CLOCK_ENABLE | m->divider, m->state);
		return;
	case S_COPY:
		copy(m);
		return;
	case S_COPIED:
		m->state = (udi_ubit32_t)m->count * CHUNK < m->bytes ? S_COPY :
			S_ACK;
		break;
	case S_ACK:
		cmd_end(m);
		break;

	case S_GONE:
		return;
	default:
		if (m->state < S_IDLE)
			bind_step(m);
		else
			leave_step(m);
		return;
	}
	m->again = TRUE;
}

/* Callbacks may come before the call that asked for them returns. */
static void
adv(mci_t *m)
{
	if (m->in_adv) {
		m->again = TRUE;
		return;
	}
	m->in_adv = TRUE;
	do {
		m->again = FALSE;
		if (!m->wait)
			step(m);
	} while (m->again);
	m->in_adv = FALSE;
}

/* ---- udi_x_mmc provider --------------------------------------------------- */

static mci_t *
mci_of(udi_cb_t *gcb)
{
	return ((child_chan_t *)gcb->context)->m;
}

static void
mmc_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
mmc_bind_req(udi_x_mmc_info_cb_t *cb)
{
	mci_t *m = mci_of(UDI_GCB(cb));
	udi_ubit16_t version = cb->meta_version;

	cb->meta_version = UDI_X_MMC_VERSION;
	if (version != UDI_X_MMC_VERSION) {
		udi_x_mmc_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (m->child != CHILD_NONE || !m->bound || m->unbind_cb != NULL) {
		udi_x_mmc_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	/* the slot is off since our own bind, or since the last child */
	m->child = CHILD_BOUND;
	cb->max_req = QD;
	cb->n_ind = 0;
	cb->instance_flags = UDI_X_INST_REMOVABLE;
	cb->slot = 0;
	cb->state = slot_state(m);
	cb->caps = 0;
	cb->ocr_avail = OCR;
	cb->f_min = f_min(m);
	cb->f_max = f_max(m);
	cb->max_blocks = BLOCKS_MAX;
	cb->max_blk_len = BLOCK_MAX;
	cb->slot_gen = 1;
	cb->reserved = cb->reserved2 = 0;
	udi_x_mmc_bind_ack(cb, UDI_OK);
}

static void
mmc_unbind_req(udi_x_mmc_info_cb_t *cb)
{
	mci_t *m = mci_of(UDI_GCB(cb));
	req_t r;

	if (m->child != CHILD_BOUND) {
		udi_x_mmc_unbind_ack(cb);
		return;
	}
	/* look() ends the command on the bus */
	m->child = CHILD_UNBINDING;
	while (m->q_len > 0) {
		r = q_get(m);
		if (r.kind == Q_CMD) {
			m->n_cmds--;
			cmd_refuse(r.cb, UDI_STAT_TERMINATED);
		} else
			ios_answer(m, r.cb, UDI_STAT_TERMINATED);
	}
	q_put(m, Q_OFF, cb);
	adv(m);
}

static void
mmc_cmd_req(udi_x_mmc_cmd_cb_t *cb)
{
	mci_t *m = mci_of(UDI_GCB(cb));

	if (m->child != CHILD_BOUND)
		cmd_refuse(cb, UDI_STAT_TERMINATED);
	else if (m->n_cmds == QD || !q_put(m, Q_CMD, cb))
		cmd_refuse(cb, UDI_STAT_BUSY);
	else {
		m->n_cmds++;
		adv(m);
	}
}

static void
mmc_ios_req(udi_x_mmc_ios_cb_t *cb)
{
	mci_t *m = mci_of(UDI_GCB(cb));

	if (m->child != CHILD_BOUND)
		ios_answer(m, cb, UDI_STAT_TERMINATED);
	else if (!q_put(m, Q_IOS, cb))
		ios_answer(m, cb, UDI_STAT_BUSY);
	else
		adv(m);
}

static void
mmc_event_res(udi_x_mmc_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));	/* we never send one */
}

/* ---- bind to the platform bus --------------------------------------------- */

static void
free_all(mci_t *m)
{
	int i;

	for (i = 0; i < N_CHUNKS; i++) {
		if (m->chunk[i] != NULL)
			udi_mem_free(m->chunk[i]);
		m->chunk[i] = NULL;
	}
	if (m->have_path)
		udi_buf_path_free(m->path);
	m->have_path = FALSE;
	if (m->intr_pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(m->intr_pio);
	if (m->pio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(m->pio);
	m->intr_pio = m->pio = UDI_NULL_PIO_HANDLE;
	if (m->eng != NULL)
		udi_cb_free(m->eng);
	if (m->tick_cb != NULL)
		udi_cb_free(m->tick_cb);
	m->eng = m->tick_cb = NULL;
}

/* bus_cb stays until final cleanup */
static void
bind_fail(mci_t *m, const char *why)
{
	udi_channel_event_cb_t *cb = m->bound_cb;

	udi_debug_printf("pl181: not bound: %s\n", why);
	m->bound_cb = NULL;
	m->state = S_GONE;
	free_all(m);
	udi_channel_event_complete(cb, UDI_STAT_CANNOT_BIND);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	mci_t *m = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	m->bound_cb = cb;
	m->bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb,
			    udi_bus_bind_cb_t);
	udi_bus_bind_req(m->bus_cb);
}

static void bind_got_cb(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_got_path(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_got_size(udi_cb_t *gcb, udi_instance_attr_type_t type,
			  udi_size_t len);
static void bind_got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type,
			   udi_size_t len);
static void bind_got_chunk(udi_cb_t *gcb, void *mem);
static void bind_got_pio(udi_cb_t *gcb, udi_pio_handle_t pio);
static void bind_got_intr_pio(udi_cb_t *gcb, udi_pio_handle_t pio);
static void bind_got_channel(udi_cb_t *gcb, udi_channel_t channel);
static void bind_got_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_got_event(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	mci_t *m = UDI_GCB(cb)->context;
	int i;

	(void)endianness;
	udi_dma_constraints_free(constraints);
	for (i = 0; i < N_CHUNKS; i++)
		m->chunk[i] = NULL;
	m->pio = m->intr_pio = UDI_NULL_PIO_HANDLE;
	m->eng = m->tick_cb = NULL;
	m->have_path = FALSE;
	if (st != UDI_OK) {
		bind_fail(m, "the bus refused");
		return;
	}
	udi_cb_alloc(bind_got_cb, UDI_GCB(cb), CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_got_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	mci_t *m = gcb->context;

	new_cb->context = m;
	if (m->eng == NULL) {
		m->eng = new_cb;
		udi_cb_alloc(bind_got_cb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	m->tick_cb = new_cb;
	udi_buf_path_alloc(bind_got_path, gcb);
}

static void
bind_got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	mci_t *m = gcb->context;

	m->path = path;
	m->have_path = TRUE;
	udi_instance_attr_get(bind_got_size, gcb, "plat_reg0_size", 0, m->attr,
			      sizeof (m->attr));
}

static void
bind_got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	mci_t *m = gcb->context;

	if (type != UDI_ATTR_UBIT32 || len != 4 ||
	    UDI_ATTR32_GET(m->attr) < MCI_REGS_LEN) {
		bind_fail(m, "register set too small");
		return;
	}
	udi_instance_attr_get(bind_got_clock, gcb, UDI_X_PLAT_A_CLOCK_FREQUENCY,
			      0, m->attr, sizeof (m->attr));
}

static void
bind_got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	mci_t *m = gcb->context;

	/* A guess could overclock the card, so there is no default. */
	if (type != UDI_ATTR_UBIT32 || len != 4) {
		bind_fail(m, "clock frequency unknown");
		return;
	}
	m->mclk = UDI_ATTR32_GET(m->attr);
	if (m->mclk < MCLK_MIN || m->mclk > 1000000000UL ||
	    f_min(m) > 400000UL) {
		bind_fail(m, "clock frequency out of range");
		return;
	}
	m->count = 0;
	udi_mem_alloc(bind_got_chunk, gcb, CHUNK, UDI_MEM_MOVABLE);
}

static void
bind_got_chunk(udi_cb_t *gcb, void *mem)
{
	mci_t *m = gcb->context;

	m->chunk[m->count] = mem;
	if (++m->count < N_CHUNKS) {
		udi_mem_alloc(bind_got_chunk, gcb, CHUNK, UDI_MEM_MOVABLE);
		return;
	}
	udi_pio_map(bind_got_pio, gcb, 0, 0, MCI_REGS_LEN, main_list,
		    NELEM(main_list), UDI_PIO_LITTLE_ENDIAN |
		    UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_got_pio(udi_cb_t *gcb, udi_pio_handle_t pio)
{
	mci_t *m = gcb->context;

	m->pio = pio;
	if (pio == UDI_NULL_PIO_HANDLE) {
		bind_fail(m, "registers not mapped");
		return;
	}
	udi_pio_map(bind_got_intr_pio, gcb, 0, 0, MCI_REGS_LEN, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN |
		    UDI_PIO_STRICTORDER, 0, 0);
}

static void
bind_got_intr_pio(udi_cb_t *gcb, udi_pio_handle_t pio)
{
	mci_t *m = gcb->context;

	m->intr_pio = pio;
	if (pio == UDI_NULL_PIO_HANDLE) {
		bind_fail(m, "registers not mapped");
		return;
	}
	run(m, L_ID, NULL, S_BIND_ID);
}

/* the part of the bind that talks to the controller */
static void
bind_step(mci_t *m)
{
	udi_ubit32_t id = 0, cell = 0;
	int i;

	if (m->pio_status != UDI_OK) {
		bind_fail(m, "register access failed");
		return;
	}
	switch (m->state) {
	case S_BIND_ID:
		for (i = 0; i < 4; i++) {
			id |= (get(m, i) & 0xFF) << (8 * i);
			cell |= (get(m, 4 + i) & 0xFF) << (8 * i);
		}
		if (cell != ID_PRIMECELL || (id & ID_MASK) != ID_PL180) {
			udi_debug_printf("pl181: ID 0x%x, 0x%x\n",
					 (unsigned)id, (unsigned)cell);
			bind_fail(m, "not a PL180 or PL181");
			return;
		}
		udi_debug_printf("pl181: PL%x r%u, MCLK %u Hz\n",
				 (unsigned)(id & 0xFFF),
				 (unsigned)(id >> 20 & 15), (unsigned)m->mclk);
		put(m, P_LEFT, FIFO_WORDS);
		run(m, L_QUIET, NULL, S_BIND_QUIET);
		return;
	case S_BIND_QUIET:
		set_power(m, 0, 0, S_BIND_OFF);
		return;
	case S_BIND_OFF:
		m->state = S_BIND_REST;
		m->wait = TRUE;
		udi_channel_spawn(bind_got_channel, UDI_GCB(m->bus_cb),
				  UDI_GCB(m->bus_cb)->channel, 0, OPS_IRQ, m);
		return;
	default:
		return;
	}
}

static void
bind_got_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	mci_t *m = gcb->context;

	m->intr_chan = channel;
	udi_cb_alloc(bind_got_attach, gcb, CB_INTR, gcb->channel);
}

static void
bind_got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	mci_t *m = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = m;
	a->interrupt_idx = 0;
	a->min_event_pend = N_EVENT;
	a->preprocessing_handle = m->intr_pio;
	udi_intr_attach_req(a);
}

static void
bind_done(mci_t *m)
{
	udi_channel_event_cb_t *cb = m->bound_cb;

	m->bound_cb = NULL;
	m->bound = TRUE;
	m->wait = FALSE;
	m->state = S_IDLE;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	mci_t *m = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_debug_printf("pl181: no interrupt (0x%x), polling\n",
				 (unsigned)st);
		udi_channel_close(m->intr_chan);
		m->intr_chan = UDI_NULL_CHANNEL;
		bind_done(m);
		return;
	}
	m->intr_attached = TRUE;
	m->intr_pio = UDI_NULL_PIO_HANDLE;	/* the bus unmaps it now */
	m->count = 0;
	udi_cb_alloc(bind_got_event, UDI_GCB(m->bus_cb), CB_INTR_EVENT,
		     m->intr_chan);
}

static void
bind_got_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	mci_t *m = gcb->context;

	new_cb->context = m;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++m->count < N_EVENT)
		udi_cb_alloc(bind_got_event, gcb, CB_INTR_EVENT, m->intr_chan);
	else
		bind_done(m);
}

/* ---- unbind from the platform bus ----------------------------------------- */

static void
leave_got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	mci_t *m = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = m;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	mci_t *m = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	m->intr_attached = FALSE;
	udi_channel_close(m->intr_chan);
	m->intr_chan = UDI_NULL_CHANNEL;
	m->wait = FALSE;
	adv(m);
}

/* No child, no request.  Errors of the last accesses change nothing. */
static void
leave_step(mci_t *m)
{
	switch (m->state) {
	case S_LEAVE:
		put(m, P_LEFT, 0);
		run(m, L_QUIET, NULL, S_LEAVE_POWER);
		return;
	case S_LEAVE_POWER:
		set_power(m, 0, 0, S_LEAVE_INTR);
		return;
	case S_LEAVE_INTR:
		if (m->ticking)
			udi_timer_cancel(m->tick_cb);
		m->ticking = FALSE;
		m->state = S_LEAVE_FREE;
		if (m->intr_attached) {
			m->wait = TRUE;
			udi_cb_alloc(leave_got_detach, UDI_GCB(m->bus_cb),
				     CB_DETACH, UDI_GCB(m->bus_cb)->channel);
		} else
			m->again = TRUE;
		return;
	default:
		m->state = S_GONE;
		m->bound = FALSE;
		free_all(m);
		udi_bus_unbind_req(m->bus_cb);
		return;
	}
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	mci_t *m = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *unbind = m->unbind_cb;

	udi_cb_free(UDI_GCB(cb));
	m->bus_cb = NULL;
	m->unbind_cb = NULL;
	udi_devmgmt_ack(unbind, 0, UDI_OK);
}

/* ---- management ----------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static udi_instance_attr_list_t *
attr_string(udi_instance_attr_list_t *a, const char *name, const char *s)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, s);
	a->attr_length = (udi_ubit8_t)(udi_strlen(s) + 1);
	a->attr_type = UDI_ATTR_STRING;
	return a + 1;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	mci_t *m = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		m->enumerated = FALSE;
		/* FALLTHROUGH */
	case UDI_ENUMERATE_NEXT:
		if (m->enumerated || !m->bound) {
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
			return;
		}
		m->enumerated = TRUE;
		a = attr_string(a, UDI_X_MMC_A_KIND, UDI_X_MMC_KIND_SLOT);
		udi_strcpy(a->attr_name, UDI_X_MMC_A_SLOT);
		UDI_ATTR32_SET(a->attr_value, 0);
		a->attr_length = 4;
		a->attr_type = UDI_ATTR_UBIT32;
		a++;
		udi_strcpy(a->attr_name, UDI_X_MMC_A_REMOVABLE);
		a->attr_value[0] = TRUE;
		a->attr_length = 1;
		a->attr_type = UDI_ATTR_BOOLEAN;
		a++;
		a = attr_string(a, "identifier", "mmc-slot");
		a = attr_string(a, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_MMC);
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
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_ID)
{
	mci_t *m = UDI_GCB(cb)->context;

	(void)parent_ID;
	if (op != UDI_DMGMT_UNBIND || !m->bound || m->unbind_cb != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	m->unbind_cb = cb;
	adv(m);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	mci_t *m = UDI_GCB(cb)->context;

	if (m->bus_cb != NULL)
		udi_cb_free(UDI_GCB(m->bus_cb));	/* of a failed bind */
	m->bus_cb = NULL;
	udi_final_cleanup_ack(cb);
}

/* ---- initialisation ------------------------------------------------------- */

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

static udi_x_mmc_provider_ops_t mmc_ops = {
	mmc_channel_event_ind, mmc_bind_req, mmc_unbind_req, mmc_cmd_req,
	mmc_ios_req, mmc_event_res
};

static udi_ubit8_t op_flags[6] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 5 /* enumeration attributes */, sizeof (mci_t),
	0, 0
};

static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_MMC, META_MMC, UDI_X_MMC_PROVIDER_OPS_NUM, sizeof (child_chan_t),
	  (udi_ops_vector_t *)&mmc_ops, op_flags },
	{ OPS_IRQ, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};

static udi_cb_init_t cb_init_list[] = {
	{ CB_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GCB, 0, 0, 4 * P_WORDS, 0, NULL },
	{ CB_INTR, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
