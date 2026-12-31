/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_via82xx/via82xx.c -- UDI driver for the AC'97 audio function of
 * VIA's VT82C686 south bridges and its primary codec, a udi_x_audio provider
 * with one playback endpoint. See PROVENANCE.md. One region, strict C90.
 *
 * BAR 0 has the registers of three channels (playback, capture, FM) and one
 * register that reaches the codec over a slow serial link. The link itself is
 * controlled in configuration space. Two state machines, each with its own
 * control block:
 *   codec_*  one codec access at a time;
 *   sio_*    one list for the playback channel at a time. pump() decides
 *            which is next.
 *
 * The stream. The channel walks a table with an entry for each of `periods'
 * periods, round and round. At the end of each entry it sets a status bit,
 * interrupts and pauses until the bit is cleared. So each bit that somebody
 * clears is one period, and no period can be missed. The driver counts them:
 * the current pointer register is one entry ahead on hardware, and is not in
 * QEMU, so it serves as a check only.
 *
 * The interrupt preprocessing list clears the bit, so that the channel goes on
 * at once, over silence if the client is late. If the driver itself is so late
 * that no event control block is left, the list pauses the channel instead.
 * The next look at the channel counts that period and lets it go on.
 *
 * A timer looks twice per ring. It keeps the stream going without interrupts
 * and notices a channel that makes no progress.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_audio.h>
#include "ac97_codec.h"

#define META_BUS	1
#define META_AUDIO	2

#define OPS_BUS		1
#define OPS_AUDIO	2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_AUDIO_EVENT	5
#define CB_GCB		6

/* ---- registers (BAR 0) --------------------------------------------------- */

#define PLAY		0x00	/* the channels */
#define CAPTURE		0x10
/* of each channel */
#define X_STATUS	0x00	/* one byte */
#define  ST_FLAG	0x01	/* write 1 to clear: an entry with TBL_FLAG ended */
#define  ST_EOL		0x02	/* the last entry */
#define  ST_ENDS	(ST_FLAG | ST_EOL)
#define  ST_CLEAR	0x07
#define  ST_PAUSED	0x40
#define  ST_ACTIVE	0x80
#define X_CONTROL	0x01	/* one byte */
#define  CTL_PAUSE	0x08
#define  CTL_TERMINATE	0x40
#define  CTL_START	0x80
#define X_TYPE		0x02	/* one byte */
#define  TY_INT_FLAG	0x01
#define  TY_INT_EOL	0x02
#define  TY_LAST_SAMPLE	0x04	/* when: as the last sample is sent */
#define  TY_STEREO	0x10
#define  TY_16BIT	0x20
#define  TY_AUTOSTART	0x80	/* go on with the first entry after the last */
#define X_TABLE		0x04	/* write: the table; read: the current entry */
#define X_COUNT		0x0C	/* bytes left in it, 24 bits */
#define CODEC		0x80
#define  CO_VALID	0x02000000UL	/* data of the primary codec */
#define  CO_BUSY	0x01000000UL
#define  CO_READ	0x00800000UL
#define  CO_REG_SHIFT	16
#define GPI_INTR	0x8C
#define BAR_SIZE	0x90

/* an entry: address, then these and the bytes */
#define TBL_FLAG	0x40000000UL
#define TBL_EOL		0x80000000UL

/* configuration space */
#define LINK		0x40	/* two bytes: */
#define LINK_STATUS	0
#define  LS_READY	0x01	/* primary codec */
#define LINK_CONTROL	1
#define  LC_PCM		0x04	/* slots for the playback channel */
#define  LC_VRA		0x08
#define  LC_SYNC	0x20	/* force SYNC high */
#define  LC_NO_RESET	0x40
#define  LC_ENABLE	0x80
#define  LC_RUN		(LC_ENABLE | LC_NO_RESET | LC_VRA | LC_PCM)

/* ---- limits ------------------------------------------------------------- */

#define PAGE		4096U
#define PERIODS_MIN	2U
#define PERIODS_MAX	16U
#define PERIOD_MIN	64U		/* frames */
#define PERIOD_MAX	(PAGE / 4)
#define DMA_SIZE	(PAGE * (1 + PERIODS_MAX))	/* tables, periods */
/* Runs of the channel take turns with two tables. The bit in the current
 * pointer tells an interrupt of the run before from one of this run. */
#define RUN_BIT		0x0800U

#define MAX_REQ		32		/* outstanding requests of the client */
#define EVENT_CBS	3		/* interrupts */
#define CLIENT_EVENTS	2
#define POLL_MS		10		/* waiting for the codec ... */
#define POLL_TRIES	100
#define HANG_MS		2000		/* a channel without progress */
#define ASTRAY_TICKS	3		/* or somewhere else than counted */
#define TICK_MIN	10
#define TICK_MAX	250

/* ---- PIO ---------------------------------------------------------------- */

/* words of the channel lists' memory */
#define M_TABLE		0		/* in */
#define M_TYPE		1
#define M_VOLUME	2		/* a write to the codec */
#define M_STATUS	3		/* out */
#define M_LOST		4		/* a period ended without an event */
#define M_COUNT		5
#define M_CURRENT	6
#define M_WORDS		7
/* of the codec list's */
#define N_CMD		0
#define N_VAL		1
#define N_WORDS		2

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define IN(w, r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (w), (off) }
#define OUT(w, r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (w), (off) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word, word <- register */
#define LD(r, w)	IMM(R7, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R7, B4, (r) }
#define ST(w, r)	IMM(R7, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R7, B4, (r) }
/* A narrow read may leave the rest of the register as it was. */
#define IN1(r, off)	IMM(r, 0), IN(B1, r, off)
#define OUT1(v, off)	IMM(R0, (v)), OUT(B1, R0, (off))

/* All lists on BAR 0 are in one serialization domain, so none of them can
 * come between the reading and clearing of a status in another. */
#define L_LOOK		0	/* status and position; lets a channel go on
				 * that the interrupt list has paused */
#define L_KICK		1	/* the same, and clear the status */
#define L_HALT		2	/* where it is, then stop it; result 1: runs on */
#define L_START		3
#define L_QUIET		4	/* whatever the firmware left running */

/* Wait until the codec register is free, with the registers R0 and R3, and
 * branch to `then'. Falls through after a millisecond. */
#define WAIT_FREE(again, then)						\
	IMM(R3, 100), LABEL(again), IN(B4, R0, CODEC), SHR(R0, 24),	\
	ANDI(R0, 1), SKIPNZ(R0), BR(then),				\
	DELAY(10), ADDI(R3, 0xFFFF), SKIPZ(R3), BR(again)

static udi_pio_trans_t sgd_list[] = {
	IMM(R6, 0), BR(10),
	LABEL(L_KICK),
	IMM(R6, 1),
	LABEL(10),
	IMM(R2, 0),
	IN1(R0, PLAY + X_STATUS), ST(M_STATUS, R0),
	MOV(R1, R0), ANDI(R1, ST_ENDS), SKIPZ(R1), BR(11),
	ANDI(R0, ST_PAUSED), SKIPNZ(R0), BR(12),
	IMM(R2, 1), OUT1(0, PLAY + X_CONTROL), BR(12),
	LABEL(11),
	SKIPZ(R6), OUT(B1, R1, PLAY + X_STATUS),
	LABEL(12),
	ST(M_LOST, R2),
	IN(B4, R0, PLAY + X_COUNT), ST(M_COUNT, R0),
	IN(B4, R0, PLAY + X_TABLE), ST(M_CURRENT, R0),
	ENDI(0),

	LABEL(L_HALT),
	IMM(R2, 0),
	IN1(R0, PLAY + X_STATUS),
	MOV(R1, R0), ANDI(R1, ST_ENDS), SKIPZ(R1), BR(20),
	ANDI(R0, ST_PAUSED), SKIPZ(R0), IMM(R2, 1),
	LABEL(20),
	ST(M_LOST, R2),
	OUT1(CTL_PAUSE, PLAY + X_CONTROL),
	IN1(R0, PLAY + X_STATUS), ST(M_STATUS, R0),
	IN(B4, R0, PLAY + X_COUNT), ST(M_COUNT, R0),
	IN(B4, R0, PLAY + X_TABLE), ST(M_CURRENT, R0),
	OUT1(CTL_TERMINATE, PLAY + X_CONTROL),
	IMM(R3, 100),
	LABEL(21),
	IN1(R0, PLAY + X_STATUS), ANDI(R0, ST_ACTIVE), SKIPNZ(R0), BR(22),
	DELAY(10), ADDI(R3, 0xFFFF), SKIPZ(R3), BR(21),
	/* It runs on. Without interrupts, and only to the end of the table. */
	OUT1(ST_CLEAR, PLAY + X_STATUS), OUT1(0, PLAY + X_TYPE),
	ENDI(1),
	LABEL(22),
	/* The status first: with the interrupts off, QEMU would keep the line. */
	OUT1(ST_CLEAR, PLAY + X_STATUS), OUT1(0, PLAY + X_TYPE),
	ENDI(0),

	LABEL(L_START),
	LD(R0, M_TABLE), OUT(B4, R0, PLAY + X_TABLE), DELAY(20),
	LD(R0, M_TYPE), OUT(B1, R0, PLAY + X_TYPE),
	/* QEMU forgets the volume when the type changes, so set it again. */
	WAIT_FREE(25, 26),
	BR(27),
	LABEL(26),
	LD(R0, M_VOLUME), OUT(B4, R0, CODEC),
	LABEL(27),
	OUT1(CTL_START, PLAY + X_CONTROL),
	ENDI(0),

	LABEL(L_QUIET),
	OUT1(CTL_TERMINATE, PLAY + X_CONTROL), OUT1(CTL_TERMINATE, CAPTURE + X_CONTROL),
	DELAY(50),
	OUT1(ST_CLEAR, PLAY + X_STATUS), OUT1(ST_CLEAR, CAPTURE + X_STATUS),
	OUT1(0, PLAY + X_TYPE), OUT1(0, CAPTURE + X_TYPE),
	IMM(R0, 0), OUT(B4, R0, GPI_INTR),
	IN1(R0, PLAY + X_STATUS), ANDI(R0, ST_ACTIVE), SKIPZ(R0), BR(30),
	ENDI(0),
	LABEL(30),
	ENDI(1)
};

#define L_WRITE		1	/* result 1: no answer */
#define L_READ		2

static udi_pio_trans_t codec_list[] = {
	LABEL(L_WRITE),
	WAIT_FREE(10, 11),
	ENDI(1),
	LABEL(11),
	LD(R0, N_CMD), OUT(B4, R0, CODEC), DELAY(20),
	WAIT_FREE(12, 13),
	ENDI(1),
	LABEL(13),
	ENDI(0),

	LABEL(L_READ),
	WAIT_FREE(20, 21),
	ENDI(1),
	LABEL(21),
	IMM(R6, 3),			/* a request may get lost */
	LABEL(22),
	LD(R0, N_CMD), OUT(B4, R0, CODEC), DELAY(20),
	IMM(R3, 100),
	LABEL(23),
	IN(B4, R0, CODEC), SHR(R0, 24), ANDI(R0, 3),
	/* bit 0: busy, bit 1: valid */
	MOV(R1, R0), ANDI(R1, 1), SKIPZ(R1), BR(24),
	ANDI(R0, 2), SKIPZ(R0), BR(25),
	LABEL(24),
	DELAY(10), ADDI(R3, 0xFFFF), SKIPZ(R3), BR(23),
	ADDI(R6, 0xFFFF), SKIPZ(R6), BR(22),
	ENDI(1),
	LABEL(25),
	DELAY(25), IN(B4, R0, CODEC), ANDI(R0, 0xFFFF), ST(N_VAL, R0),
	ENDI(0)
};

#define L_LINK		1	/* start the link; a cold reset if no codec is ready */
#define L_READY		2	/* the result is the status */

static udi_pio_trans_t link_list[] = {
	LABEL(L_LINK),
	IN1(R0, LINK_STATUS), ANDI(R0, LS_READY), SKIPZ(R0), BR(10),
	OUT1(LC_ENABLE | LC_NO_RESET | LC_SYNC, LINK_CONTROL), DELAY(100),
	OUT1(0, LINK_CONTROL), DELAY(100),
	LABEL(10),
	OUT1(LC_RUN, LINK_CONTROL), DELAY(100),
	ENDI(0),
	LABEL(L_READY),
	IN1(R0, LINK_STATUS),
	{ UDI_PIO_END, B2, R0 }
};

/*
 * Interrupt preprocessing. Label 1: clear the status, which lets the channel
 * go on. The result has the status, and the run's bit of the pointer.
 * 2 and 3: the last control block or none, which would lose the event. The
 * channel is paused until L_LOOK finds it like that.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1),
	IN1(R2, PLAY + X_STATUS), ANDI(R2, ST_ENDS), SKIPNZ(R2), BR(9),
	OUT(B1, R2, PLAY + X_STATUS),
	IN(B4, R0, PLAY + X_TABLE), ANDI(R0, RUN_BIT), ORR(R2, R0),
	{ UDI_PIO_END, B2, R2 },
	LABEL(2), LABEL(3),
	IN1(R2, PLAY + X_STATUS), ANDI(R2, ST_ENDS), SKIPNZ(R2), BR(9),
	OUT(B1, R2, PLAY + X_STATUS), OUT1(CTL_PAUSE, PLAY + X_CONTROL),
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_ubit8_t	*mem;		/* two tables, then the periods */
	udi_ubit32_t	bus[1 + PERIODS_MAX];	/* of each page */
	udi_dma_handle_t dmah;

	udi_boolean_t	open, running;
	udi_boolean_t	broken;		/* would not halt: hands off */
	udi_boolean_t	failed, drained;	/* reasons to halt it */
	udi_ubit32_t	rate, frames, periods;	/* frames of a period */
	udi_ubit32_t	size;		/* bytes of a frame */

	udi_x_audio_data_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_head, q_n;
	udi_ubit8_t	loaded;		/* so many are in the ring */
	udi_ubit16_t	run;		/* RUN_BIT or 0: the table in use */
	udi_ubit8_t	slot;		/* the current period */
	udi_ubit8_t	ahead;		/* periods from it on that are spoken for */
	udi_boolean_t	has[PERIODS_MAX];	/* data, not silence */
	udi_boolean_t	ended;		/* the last data was marked DF_LAST */
	udi_boolean_t	discont;	/* a gap before the next data */
	udi_x_audio_stream_cb_t *draining;

	udi_ubit32_t	pos_hi, pos_lo;	/* frames in completed periods */
	udi_ubit32_t	part;		/* and in the current one */
	udi_ubit32_t	xruns;
	udi_ubit32_t	mark_count, mark_pos;	/* the last tick's view, */
	udi_ubit32_t	still;		/* ms without change */
	udi_ubit8_t	astray;

	/* events that wait for a control block */
	udi_boolean_t	ev_error;
	udi_ubit8_t	ev_xruns;
	udi_ubit32_t	ev_frames;
} stream_t;

enum { SIO_NONE, SIO_BRING, SIO_LOOK, SIO_HALT, SIO_START, SIO_QUIET };
enum { CH_NONE, CH_BOUND, CH_UNBINDING };

struct rdata;
typedef void codec_done_t(struct rdata *rd, udi_boolean_t ok, udi_ubit16_t val);

typedef struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*sio_gcb, *codec_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t sgd_regs, codec_regs, link_regs;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit32_t	*m, *n;		/* memory of the lists */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;

	int		step, tries;	/* bringing it up */
	udi_boolean_t	up, leaving;
	ac97_codec_t	ac97;

	int		sio;
	udi_boolean_t	kicked;		/* the look cleared the status */
	udi_boolean_t	moved;		/* an event has overtaken the list */
	udi_boolean_t	servicing, look;
	udi_boolean_t	timer_on;
	udi_ubit32_t	tick_ms, ticked;	/* interval; ms since the last look */
	udi_boolean_t	irq_seen;	/* since the last tick */
	udi_boolean_t	no_irq;		/* there are none: the timer has to do */
	udi_ubit8_t	quiet;		/* ticks with progress, but no interrupt */
	udi_ubit32_t	n_intr;

	struct {
		udi_boolean_t	busy;
		int		how;
		udi_ubit16_t	reg;
		codec_done_t	*done;
	} codec;

	stream_t	st;

	int		child;
	udi_x_audio_stream_cb_t *op_q[MAX_REQ], *op;
	udi_ubit8_t	op_head, op_n, op_step;
	udi_x_audio_control_cb_t *ctl_q[MAX_REQ], *ctl;
	udi_ubit8_t	ctl_head, ctl_n;
	udi_x_audio_event_cb_t *ev[CLIENT_EVENTS];
	udi_ubit8_t	ev_n;
	udi_x_audio_bind_cb_t *child_cb;	/* its bind or unbind */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void pump(rdata_t *rd);
static void bring(rdata_t *rd, udi_ubit16_t result);
static void teardown(rdata_t *rd);
static void codec_next(rdata_t *rd);

/* ---- events ------------------------------------------------------------- */

static void
ev_flush(rdata_t *rd)
{
	udi_x_audio_event_cb_t *cb;
	stream_t *st = &rd->st;

	while (rd->child == CH_BOUND && rd->ev_n > 0 && (st->ev_xruns > 0 || st->ev_error)) {
		cb = rd->ev[--rd->ev_n];
		cb->id = 0;
		cb->flags = 0;
		cb->time.sec = cb->time.nsec = 0;
		if (st->ev_xruns > 0) {
			cb->event = UDI_X_AUDIO_EV_XRUN;
			if (st->ev_xruns > 1)
				cb->flags = UDI_X_AUDIO_EVF_COALESCED;
			cb->value[0] = (udi_sbit32_t)st->ev_frames;
			cb->value[1] = 0;
			st->ev_xruns = 0;
			st->ev_frames = 0;
		} else {
			cb->event = UDI_X_AUDIO_EV_STREAM_ERROR;
			cb->value[0] = UDI_STAT_HW_PROBLEM;
			cb->value[1] = UDI_X_AUDIO_SE_HW;
			st->ev_error = FALSE;
		}
		udi_x_audio_event_ind(cb);
	}
}

/* A period of silence was played because the client was late. */
static void
xrun(rdata_t *rd, stream_t *st)
{
	st->xruns++;
	st->discont = TRUE;
	if (st->ev_xruns < 255)
		st->ev_xruns++;
	if (st->ev_frames < 0x7FFFFFFFUL - st->frames)
		st->ev_frames += st->frames;
	ev_flush(rd);
}

/* ---- answers ------------------------------------------------------------ */

static void
data_ack(stream_t *st, udi_x_audio_data_cb_t *cb, udi_status_t status,
	 udi_ubit32_t frames)
{
	cb->frames = frames;
	cb->flags = 0;
	cb->pos_hi = cb->pos_lo = 0;
	cb->pos_time.sec = cb->pos_time.nsec = 0;	/* no clock */
	if (st != NULL) {
		if (status == UDI_OK && st->discont) {
			cb->flags = UDI_X_AUDIO_DF_DISCONT;
			st->discont = FALSE;
		}
		cb->pos_lo = st->pos_lo;
		cb->pos_hi = st->pos_hi;
	}
	udi_x_audio_data_ack(cb, status);
}

static void
stream_ack(stream_t *st, udi_x_audio_stream_cb_t *cb, udi_status_t status)
{
	cb->pos_hi = cb->pos_lo = cb->xruns = 0;
	if (st != NULL) {
		cb->pos_lo = (st->pos_lo + st->part) & 0xFFFFFFFFUL;
		cb->pos_hi = st->pos_hi + (cb->pos_lo < st->pos_lo);
		cb->xruns = st->xruns;
	}
	cb->pos_time.sec = cb->pos_time.nsec = 0;
	cb->start_time.sec = cb->start_time.nsec = 0;
	cb->hw_delay = cb->transfer_frames = 0;		/* unknown */
	cb->ring_region = UDI_X_REGION_NONE;
	cb->ring_bytes = cb->pos_region_off = 0;
	udi_x_audio_stream_ack(cb, status);
}

static void
drain_end(stream_t *st, udi_status_t status)
{
	udi_x_audio_stream_cb_t *cb = st->draining;

	st->draining = NULL;
	st->drained = FALSE;
	if (cb != NULL)
		stream_ack(st, cb, status);
}

static udi_x_audio_data_cb_t *
data_pop(stream_t *st)
{
	udi_x_audio_data_cb_t *cb = st->q[st->q_head];

	st->q_head = (udi_ubit8_t)((st->q_head + 1) % MAX_REQ);
	st->q_n--;
	return cb;
}

static void
data_abort(stream_t *st, udi_status_t status)
{
	st->loaded = 0;
	st->ended = st->discont = FALSE;
	while (st->q_n > 0)
		data_ack(st, data_pop(st), status, 0);
}

/* ---- the ring ----------------------------------------------------------- */

static udi_ubit8_t *
period_mem(stream_t *st, unsigned slot)
{
	return st->mem + PAGE * (1 + slot);
}

static void
put_le32(udi_ubit8_t *p, udi_ubit32_t v)
{
	int i;

	for (i = 0; i < 4; i++, v >>= 8)
		p[i] = (udi_ubit8_t)(v & 0xFF);
}

/* Queued frames into the free periods, in order. */
static void
load(stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	unsigned slot;

	while (st->loaded < st->q_n && st->ahead < st->periods) {
		cb = st->q[(st->q_head + st->loaded) % MAX_REQ];
		slot = (st->slot + st->ahead) % st->periods;
		/* it was silent, so a short one is padded already */
		if (cb->buf != NULL && cb->buf->buf_size > 0)
			udi_buf_read(cb->buf, 0, cb->buf->buf_size, period_mem(st, slot));
		st->has[slot] = TRUE;
		st->ahead++;
		st->loaded++;
	}
	udi_dma_mem_barrier(st->dmah);
}

/* The current period has begun without data. So will the next one, unless the
 * ring is too short: it may be due any moment. */
static void
skip(stream_t *st)
{
	if (st->loaded == 0)		/* in each silent period */
		st->ahead = st->periods > 2 ? 2 : 1;
}

/* The channel has finished its current period. */
static void
period_done(rdata_t *rd, stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	unsigned slot = st->slot;

	st->pos_lo = (st->pos_lo + st->frames) & 0xFFFFFFFFUL;
	if (st->pos_lo < st->frames)
		st->pos_hi++;
	st->part = 0;
	st->slot = (udi_ubit8_t)((slot + 1) % st->periods);
	if (st->ahead > 0)
		st->ahead--;
	if (st->has[slot]) {
		st->has[slot] = FALSE;
		st->loaded--;
		cb = data_pop(st);
		st->ended = (cb->flags & UDI_X_AUDIO_DF_LAST) != 0;
		data_ack(st, cb, UDI_OK, (udi_ubit32_t)
			 (cb->buf != NULL ? cb->buf->buf_size / st->size : 0));
	} else if (st->draining == NULL && !st->ended)
		xrun(rd, st);
	udi_memset(period_mem(st, slot), 0, st->frames * st->size);
}

/* So many periods have ended. */
static void
advance(rdata_t *rd, stream_t *st, unsigned n)
{
	if (n == 0)
		return;
	rd->servicing = TRUE;		/* the client may answer at once */
	for (; n > 0; n--)
		period_done(rd, st);
	skip(st);
	load(st);
	skip(st);
	if (st->draining != NULL && st->q_n == 0)
		st->drained = TRUE;
	rd->servicing = FALSE;
}

static unsigned
ends_in(udi_ubit32_t status)
{
	return ((status & ST_FLAG) != 0) + ((status & ST_EOL) != 0);
}

/* How far the current period is. */
static void
measure(rdata_t *rd, stream_t *st)
{
	udi_ubit32_t left = rd->m[M_COUNT] & 0xFFFFFF, part = 0;

	if (ends_in(rd->m[M_STATUS]) > 0)
		part = st->frames;		/* counted when the interrupt comes */
	else if (left != 0 && left < st->frames * st->size)
		part = st->frames - (left + st->size - 1) / st->size;
	/* An event on its way makes this look like the period before. */
	if (part > st->part)
		st->part = part;
}

/* Once per tick: does it move, and is it where the driver thinks it is? */
static void
watch(rdata_t *rd, stream_t *st)
{
	udi_ubit32_t at = rd->m[M_CURRENT] - (st->bus[0] + st->run), n;
	udi_ubit32_t left = rd->m[M_COUNT] & 0xFFFFFF;	/* the rest is reserved */
	udi_boolean_t good = TRUE;

	/* the entry it plays, or the next one; behind the last it is the first */
	if (at > 8 * st->periods || at % 8 != 0)
		good = FALSE;
	else {
		n = (at / 8 + st->periods - st->slot) % st->periods;
		if (n > 1)
			good = FALSE;
	}
	/* An event on its way can explain one or two ticks. */
	st->astray = good ? 0 : (udi_ubit8_t)(st->astray + 1);
	if (st->mark_count == left && st->mark_pos == st->pos_lo)
		st->still += rd->ticked;
	else
		st->still = 0;
	st->mark_count = left;
	st->mark_pos = st->pos_lo;
	if (st->still >= HANG_MS || st->astray >= ASTRAY_TICKS) {
		udi_debug_printf(st->still >= HANG_MS ?
				 "udi_via82xx: the channel stands still\n" :
				 "udi_via82xx: the channel has lost its place\n");
		st->failed = TRUE;
	}
}

/* ---- the timer ---------------------------------------------------------- */

static void ticked(udi_cb_t *gcb);

static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->tick_ms = ms;
	rd->timer_on = TRUE;
	udi_timer_start(ticked, rd->timer_gcb, t);
}

static void
start_tick(rdata_t *rd)
{
	stream_t *st = &rd->st;
	udi_ubit32_t ms;

	if (rd->timer_on || !st->running)
		return;
	/* Without interrupts, the channel waits for the timer after each period. */
	ms = (rd->no_irq ? 1 : st->periods) * st->frames * 500 / st->rate;
	start_timer(rd, rd->no_irq ? (ms > 1 ? ms : 1) : ms < TICK_MIN ? TICK_MIN :
		    ms > TICK_MAX ? TICK_MAX : ms);
}

/* ---- the channel -------------------------------------------------------- */

static void sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status,
		     udi_ubit16_t result);

static void
sio(rdata_t *rd, int what, udi_pio_handle_t regs, udi_index_t label)
{
	udi_assert(rd->sio == SIO_NONE);
	rd->sio = what;
	rd->moved = FALSE;
	udi_pio_trans(sio_done, rd->sio_gcb, regs, label, NULL,
		      regs == rd->link_regs ? NULL : rd->m);
}

/* L_LOOK or L_KICK is through. */
static void
looked(rdata_t *rd, stream_t *st)
{
	unsigned n = (unsigned)rd->m[M_LOST];

	if (rd->kicked)
		n += ends_in(rd->m[M_STATUS]);
	if (rd->irq_seen) {
		rd->quiet = 0;
		if (rd->no_irq)
			udi_debug_printf("udi_via82xx: interrupts again\n");
		rd->no_irq = FALSE;
	} else if (rd->kicked && n > 0 && !rd->no_irq && ++rd->quiet >= 3) {
		udi_debug_printf("udi_via82xx: no interrupts, polling\n");
		rd->no_irq = TRUE;
	}
	advance(rd, st, n);
	/* If an event has come since, the count belongs to the period before. */
	if (!rd->moved && (!rd->kicked || n == 0))
		measure(rd, st);
	if (rd->ticked != 0) {
		if (!st->failed)
			watch(rd, st);
		rd->irq_seen = FALSE;
	}
	rd->ticked = 0;
	rd->kicked = FALSE;
}

static void
sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	stream_t *st = &rd->st;
	int was = rd->sio;

	(void)buf;
	if (status != UDI_OK && was != SIO_LOOK)
		result = 1;
	rd->sio = SIO_NONE;
	switch (was) {
	case SIO_BRING:
		bring(rd, status == UDI_OK ? result : 0);
		return;
	case SIO_QUIET:			/* it may have ended in the meantime */
		st->broken = result != 0;
		break;
	case SIO_LOOK:
		if (status != UDI_OK)		/* nothing was read */
			st->failed = TRUE;
		else if (st->running)
			looked(rd, st);
		start_tick(rd);
		break;
	case SIO_HALT:
		rd->ticked = 0;
		if (result == 0) {
			advance(rd, st, (unsigned)rd->m[M_LOST] + ends_in(rd->m[M_STATUS]));
			if (!rd->moved && ends_in(rd->m[M_STATUS]) == 0)
				measure(rd, st);
		} else {
			udi_debug_printf("udi_via82xx: the channel does not halt\n");
			st->broken = st->failed = TRUE;
		}
		st->running = FALSE;
		break;
	default:			/* SIO_START */
		st->running = TRUE;
		start_tick(rd);
		pump(rd);
		codec_next(rd);
		return;
	}
	pump(rd);
}

/* An error stopped it. The stream stays open and can start again. */
static void
stream_failed(rdata_t *rd, stream_t *st)
{
	st->failed = FALSE;
	drain_end(st, UDI_STAT_HW_PROBLEM);
	data_abort(st, UDI_STAT_HW_PROBLEM);
	st->ev_error = TRUE;
	ev_flush(rd);
}

static void
op_done(rdata_t *rd, stream_t *st, udi_status_t status)
{
	udi_x_audio_stream_cb_t *cb = rd->op;

	rd->op = NULL;
	stream_ack(st, cb, status);
}

static void
ring_start(rdata_t *rd, stream_t *st)
{
	udi_ubit8_t *p;
	unsigned i;

	st->slot = st->ahead = st->loaded = st->astray = 0;
	st->pos_hi = st->pos_lo = st->part = 0;
	st->still = st->mark_count = st->mark_pos = 0;
	st->ended = st->discont = FALSE;
	udi_memset(st->mem, 0, DMA_SIZE);
	st->run ^= RUN_BIT;
	for (i = 0; i < st->periods; i++) {
		st->has[i] = FALSE;
		p = st->mem + st->run + 8 * i;
		put_le32(p, st->bus[1 + i]);
		put_le32(p + 4, st->frames * st->size |
			 (i == st->periods - 1 ? TBL_EOL : TBL_FLAG));
	}
	load(st);
	skip(st);
	if (rd->timer_on)		/* of the run before */
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
	rd->irq_seen = rd->look = FALSE;
	rd->quiet = 0;
	rd->ticked = 0;
	rd->m[M_TABLE] = st->bus[0] + st->run;
	rd->m[M_TYPE] = TY_AUTOSTART | TY_16BIT | TY_LAST_SAMPLE | TY_INT_EOL | TY_INT_FLAG |
			(st->size == 4 ? TY_STEREO : 0);
	rd->m[M_VOLUME] = (udi_ubit32_t)AC97_MASTER << CO_REG_SHIFT |
			  rd->ac97.shadow[AC97_CTL_MASTER];
	sio(rd, SIO_START, rd->sgd_regs, L_START);
}

static udi_status_t
open_check(rdata_t *rd, udi_x_audio_stream_cb_t *cb)
{
	if (cb->endpoint != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->st.open)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if (!(rd->ac97.rates[AC97_DAC] & ac97_rate_bit(cb->rate)) ||
	    cb->format != UDI_X_AUDIO_FMT_S16 || cb->channels < 1 ||
	    cb->channels > 2 || cb->flags != 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->period_frames < PERIOD_MIN || cb->period_frames > PERIOD_MAX ||
	    cb->periods < PERIODS_MIN || cb->periods > PERIODS_MAX)
		return UDI_STAT_NOT_UNDERSTOOD;
	return UDI_OK;
}

static void
opened(rdata_t *rd, udi_boolean_t ok, udi_ubit16_t val)
{
	udi_x_audio_stream_cb_t *cb = rd->op;
	stream_t *st = &rd->st;

	if (!ok || val != cb->rate) {
		op_done(rd, NULL, ok ? UDI_STAT_NOT_SUPPORTED : UDI_STAT_HW_PROBLEM);
		pump(rd);
		return;
	}
	st->open = TRUE;
	st->rate = cb->rate;
	st->frames = cb->period_frames;
	st->periods = cb->periods;
	st->size = 2UL * cb->channels;
	st->pos_hi = st->pos_lo = st->part = st->xruns = 0;
	st->failed = st->ev_error = FALSE;
	st->ev_xruns = 0;
	st->ev_frames = 0;
	cb->stream = 0;
	cb->valid_bits = 0;
	op_done(rd, st, UDI_OK);
	pump(rd);
}

/* Stream requests, in order. DRAIN leaves the queue at once, so that STOP,
 * FLUSH or CLOSE can end it. Returns with an operation started, or waiting
 * for one, or with nothing to do. */
static void
op_run(rdata_t *rd)
{
	udi_x_audio_stream_cb_t *cb;
	stream_t *st = &rd->st;
	udi_status_t status;

	while (rd->op != NULL || rd->op_n > 0) {
		if (rd->op == NULL) {
			rd->op = rd->op_q[rd->op_head];
			rd->op_head = (udi_ubit8_t)((rd->op_head + 1) % MAX_REQ);
			rd->op_n--;
			rd->op_step = 0;
		}
		cb = rd->op;
		if (cb->op == UDI_X_AUDIO_ST_OPEN) {
			if (rd->op_step != 0)
				return;		/* until opened() */
			if ((status = open_check(rd, cb)) != UDI_OK) {
				op_done(rd, NULL, status);
				continue;
			}
			rd->op_step = 1;
			codec_next(rd);
			return;
		}
		if (cb->op > UDI_X_AUDIO_ST_CLOSE) {
			op_done(rd, NULL, UDI_STAT_NOT_SUPPORTED);
			continue;
		}
		if (cb->stream != 0 || !st->open) {
			op_done(rd, NULL, UDI_STAT_NOT_UNDERSTOOD);
			continue;
		}
		switch (cb->op) {
		case UDI_X_AUDIO_ST_START:
			if (rd->op_step == 0 && (st->running || st->broken)) {
				op_done(rd, st, st->running ? UDI_STAT_INVALID_STATE :
					UDI_STAT_HW_PROBLEM);
				continue;
			}
			if (rd->op_step == 0) {
				if (rd->codec.busy)	/* a volume may change */
					return;
				rd->op_step = 1;
				ring_start(rd, st);
				return;
			}
			op_done(rd, st, UDI_OK);
			continue;
		case UDI_X_AUDIO_ST_POSITION:
			if (rd->op_step == 0 && st->running) {
				rd->op_step = 1;
				sio(rd, SIO_LOOK, rd->sgd_regs, L_LOOK);
				return;
			}
			op_done(rd, st, UDI_OK);
			continue;
		case UDI_X_AUDIO_ST_DRAIN:
			if (!st->running) {
				op_done(rd, st, st->q_n > 0 ? UDI_STAT_INVALID_STATE :
					UDI_OK);
				continue;
			}
			if (st->draining != NULL) {
				op_done(rd, st, UDI_STAT_INVALID_STATE);
				continue;
			}
			st->draining = cb;
			rd->op = NULL;
			if (st->q_n == 0) {
				st->drained = TRUE;
				sio(rd, SIO_HALT, rd->sgd_regs, L_HALT);
				return;
			}
			continue;
		case UDI_X_AUDIO_ST_STOP:
			if (rd->op_step == 0 && !st->running) {
				op_done(rd, st, UDI_STAT_INVALID_STATE);
				continue;
			}
			rd->op_step = 1;
			if (st->running) {
				sio(rd, SIO_HALT, rd->sgd_regs, L_HALT);
				return;
			}
			/* What was not played to its end stays queued. START
			 * loads it again. */
			st->loaded = 0;
			drain_end(st, UDI_STAT_ABORTED);
			op_done(rd, st, st->broken ? UDI_STAT_HW_PROBLEM : UDI_OK);
			continue;
		default:			/* FLUSH, CLOSE */
			if (st->running) {
				sio(rd, SIO_HALT, rd->sgd_regs, L_HALT);
				return;
			}
			drain_end(st, UDI_STAT_ABORTED);
			data_abort(st, UDI_STAT_ABORTED);
			if (cb->op == UDI_X_AUDIO_ST_CLOSE)
				st->open = FALSE;
			else
				st->pos_hi = st->pos_lo = st->part = 0;
			op_done(rd, st, UDI_OK);
			continue;
		}
	}
}

/* The client leaves: all it still has here goes back, then its unbind cb. */
static void
leave(rdata_t *rd)
{
	udi_x_audio_bind_cb_t *cb = rd->child_cb;

	/* a codec access ends by itself and comes back here */
	if (rd->ctl != NULL || (rd->op != NULL && rd->op->op == UDI_X_AUDIO_ST_OPEN &&
				rd->op_step == 2))
		return;
	if (rd->op != NULL)
		op_done(rd, NULL, UDI_STAT_TERMINATED);
	while (rd->op_n > 0) {
		rd->op = rd->op_q[rd->op_head];
		rd->op_head = (udi_ubit8_t)((rd->op_head + 1) % MAX_REQ);
		rd->op_n--;
		op_done(rd, NULL, UDI_STAT_TERMINATED);
	}
	while (rd->ctl_n > 0) {
		udi_x_audio_control_ack(rd->ctl_q[rd->ctl_head], UDI_STAT_TERMINATED);
		rd->ctl_head = (udi_ubit8_t)((rd->ctl_head + 1) % MAX_REQ);
		rd->ctl_n--;
	}
	drain_end(&rd->st, UDI_STAT_TERMINATED);
	data_abort(&rd->st, UDI_STAT_TERMINATED);
	rd->st.open = rd->st.failed = FALSE;
	if (rd->ev_n < CLIENT_EVENTS)
		return;			/* until event_res */
	while (rd->ev_n > 0)
		udi_cb_free(UDI_GCB(rd->ev[--rd->ev_n]));
	rd->child = CH_NONE;
	rd->child_cb = NULL;
	udi_x_audio_unbind_ack(cb);
}

/* Something has changed: start what comes next. */
static void
pump(rdata_t *rd)
{
	stream_t *st = &rd->st;

	if (rd->sio != SIO_NONE || rd->servicing)
		return;
	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (!rd->up)
		return;
	if (st->running && (st->failed || st->drained || rd->child == CH_UNBINDING)) {
		sio(rd, SIO_HALT, rd->sgd_regs, L_HALT);
		return;
	}
	if (st->running && rd->look) {
		rd->look = FALSE;
		/* only if there was no interrupt for a whole tick */
		rd->kicked = rd->ticked != 0 && !rd->irq_seen;
		sio(rd, SIO_LOOK, rd->sgd_regs, rd->kicked ? L_KICK : L_LOOK);
		return;
	}
	if (!st->running && st->failed)
		stream_failed(rd, st);
	if (!st->running && st->drained)
		drain_end(st, UDI_OK);
	if (rd->child == CH_UNBINDING)
		leave(rd);
	else
		op_run(rd);
}

/* ---- the codec ---------------------------------------------------------- */

static void codec_step(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status,
		       udi_ubit16_t result);

static void
codec_start(rdata_t *rd, udi_index_t label, udi_ubit16_t val)
{
	rd->n[N_CMD] = (udi_ubit32_t)rd->codec.reg << CO_REG_SHIFT | val |
		       (label == L_READ ? CO_READ | CO_VALID : 0);
	rd->n[N_VAL] = 0;
	udi_pio_trans(codec_step, rd->codec_gcb, rd->codec_regs, label, NULL, rd->n);
}

static void
codec(rdata_t *rd, int how, udi_ubit16_t reg, udi_ubit16_t val, codec_done_t *done)
{
	udi_assert(!rd->codec.busy);
	rd->codec.busy = TRUE;
	rd->codec.how = how;
	rd->codec.reg = reg;
	rd->codec.done = done;
	if (how == AC97_READ)
		codec_start(rd, L_READ, 0);
	else
		codec_start(rd, L_WRITE, val);
}

static void
codec_step(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t ok = status == UDI_OK && result == 0;

	(void)buf;
	if (rd->codec.how == AC97_SET && ok) {
		rd->codec.how = AC97_READ;
		codec_start(rd, L_READ, 0);
		return;
	}
	rd->codec.busy = FALSE;
	rd->codec.done(rd, ok, (udi_ubit16_t)(rd->n[N_VAL] & 0xFFFF));
}

/* A GET or SET is through: the register's content is the answer. */
static void
ctl_done(rdata_t *rd, udi_boolean_t ok, udi_ubit16_t val)
{
	udi_x_audio_control_cb_t *cb = rd->ctl;

	rd->ctl = NULL;
	if (ok)
		ac97_control_store(&rd->ac97, cb, val);
	udi_x_audio_control_ack(cb, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
	pump(rd);			/* a START waits for this */
	codec_next(rd);
}

/* The codec is free: a stream that opens goes first, then the controls. */
static void
codec_next(rdata_t *rd)
{
	udi_x_audio_control_cb_t *cb;
	udi_x_audio_stream_cb_t *op = rd->op;

	if (!rd->up || rd->codec.busy || rd->child != CH_BOUND || rd->sio == SIO_START)
		return;
	if (op != NULL && op->op == UDI_X_AUDIO_ST_OPEN && rd->op_step == 1) {
		rd->op_step = 2;
		if (rd->ac97.vra)
			codec(rd, AC97_SET, AC97_DAC_RATE, (udi_ubit16_t)op->rate, opened);
		else
			opened(rd, TRUE, (udi_ubit16_t)op->rate);
		return;
	}
	if (rd->ctl_n == 0)
		return;
	rd->ctl = cb = rd->ctl_q[rd->ctl_head];
	rd->ctl_head = (udi_ubit8_t)((rd->ctl_head + 1) % MAX_REQ);
	rd->ctl_n--;
	if (cb->op == UDI_X_AUDIO_CTL_GET)
		codec(rd, AC97_READ, ac97_control_reg(cb->id), 0, ctl_done);
	else
		codec(rd, AC97_SET, ac97_control_reg(cb->id), ac97_control_new(&rd->ac97, cb),
		      ctl_done);
}

/* ---- bringing it up ----------------------------------------------------- */

enum { B_QUIET, B_LINK, B_READY, B_CODEC };

static void bind_page(rdata_t *rd);

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_via82xx: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* Not yet: once more in a while. */
static void
bring_wait(rdata_t *rd)
{
	if (++rd->tries > POLL_TRIES)
		bind_fail(rd, "the codec does not get ready", UDI_STAT_CANNOT_BIND);
	else
		start_timer(rd, POLL_MS);
}

static void
bring_codec(rdata_t *rd, udi_boolean_t ok, udi_ubit16_t val)
{
	/* while it wakes up, it may not answer */
	if (!ok && rd->ac97.reg != AC97_POWER) {
		bind_fail(rd, "the codec does not answer", UDI_STAT_CANNOT_BIND);
		return;
	}
	switch (ac97_bring(&rd->ac97, ok ? val : 0)) {
	case AC97_ACCESS:
		codec(rd, rd->ac97.how, rd->ac97.reg, rd->ac97.val, bring_codec);
		return;
	case AC97_AGAIN:
		bring_wait(rd);
		return;
	case AC97_ABSENT:
		bind_fail(rd, "no codec", UDI_STAT_CANNOT_BIND);
		return;
	default:
		udi_debug_printf("udi_via82xx: codec %08x, rates %x, %d volume steps\n",
				 (unsigned)rd->ac97.id, (unsigned)rd->ac97.rates[AC97_DAC],
				 (int)rd->ac97.master_max);
		bind_page(rd);
	}
}

/* The step has finished with result. */
static void
bring(rdata_t *rd, udi_ubit16_t result)
{
	switch (rd->step) {
	case B_QUIET:
		if (result != 0) {
			bind_fail(rd, "the channel does not halt", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->step = B_LINK;
		sio(rd, SIO_BRING, rd->link_regs, L_LINK);
		return;
	case B_LINK:
		rd->step = B_READY;
		sio(rd, SIO_BRING, rd->link_regs, L_READY);
		return;
	default:			/* B_READY */
		if (result == 0xFF) {
			bind_fail(rd, "no controller", UDI_STAT_CANNOT_BIND);
			return;
		}
		if (!(result & LS_READY)) {
			bring_wait(rd);
			return;
		}
		rd->tries = 0;
		rd->step = B_CODEC;
		rd->ac97.converters = 1;
		bring_codec(rd, TRUE, 0);
	}
}

static void
ticked(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->up) {
		rd->ticked = rd->tick_ms;
		rd->look = TRUE;
		pump(rd);
	} else if (rd->step == B_READY)
		sio(rd, SIO_BRING, rd->link_regs, L_READY);
	else
		codec(rd, rd->ac97.how, rd->ac97.reg, rd->ac97.val, bring_codec);
}

/* ---- interrupts --------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	stream_t *st = &rd->st;
	udi_ubit16_t result = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	/* Of the run before this one? That has been stopped and answered. */
	if ((result & RUN_BIT) != st->run)
		return;
	rd->irq_seen = TRUE;
	if (st->running || rd->sio == SIO_START) {
		rd->moved = TRUE;
		advance(rd, st, ends_in(result));
	}
	/* The list has paused the channel if it had no control block left. */
	rd->look = TRUE;
	pump(rd);
}

/* ---- bind, in the order of the functions -------------------------------- */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->sgd_regs = rd->codec_regs = rd->link_regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

#define ATTRIBUTES	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

static void
link_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->link_regs = h;
	rd->step = B_QUIET;
	sio(rd, SIO_BRING, rd->sgd_regs, L_QUIET);
}

static void
codec_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->codec_regs = h;
	udi_pio_map(link_mapped, gcb, UDI_PCI_CONFIG_SPACE, LINK, 2, link_list,
		    NELEM(link_list), ATTRIBUTES, 0, 0);
}

static void
sgd_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->sgd_regs = h;
	udi_pio_map(codec_mapped, gcb, UDI_PCI_BAR_0, 0, BAR_SIZE, codec_list,
		    NELEM(codec_list), ATTRIBUTES, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	if (rd->m == NULL) {
		rd->m = mem;
		udi_mem_alloc(got_mem, gcb, N_WORDS * 4, UDI_MEM_MOVABLE);
		return;
	}
	rd->n = mem;
	udi_pio_map(sgd_mapped, gcb, UDI_PCI_BAR_0, 0, BAR_SIZE, sgd_list,
		    NELEM(sgd_list), ATTRIBUTES, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->sio_gcb == NULL)
		rd->sio_gcb = new_cb;
	else if (rd->codec_gcb == NULL)
		rd->codec_gcb = new_cb;
	else {
		rd->timer_gcb = new_cb;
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
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* ... the codec is brought up, then: */

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

/* The bus address of a page of the memory, which must be in one piece. */
static udi_boolean_t
page_bus(udi_scgth_t *sg, udi_ubit32_t at, udi_ubit32_t *bus)
{
	udi_scgth_element_32_t *e = sg->scgth_elements.el32p;
	unsigned i;

	if (!(sg->scgth_format & UDI_SCGTH_32))
		return FALSE;
	for (i = 0; i < sg->scgth_num_elements; i++) {
		if (at < e[i].block_length) {
			*bus = e[i].block_busaddr + at;
			/* RUN_BIT needs a whole page */
			return e[i].block_length - at >= PAGE && *bus % PAGE == 0;
		}
		at -= e[i].block_length;
	}
	return FALSE;
}

static void
got_pages(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	  udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	stream_t *st = &rd->st;
	unsigned i;

	(void)gap;
	(void)single;
	(void)must_swap;		/* everything is written in bytes */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	st->mem = mem;
	st->dmah = h;
	for (i = 0; i <= PERIODS_MAX; i++)
		if (!page_bus(sg, PAGE * i, &st->bus[i])) {
			bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
			return;
		}
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_0, 0, BAR_SIZE, intr_list,
		    NELEM(intr_list), ATTRIBUTES, 0, 0);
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
	udi_dma_mem_alloc(got_pages, gcb, constraints, UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN,
			  1, DMA_SIZE, 0);
}

static void
bind_page(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 + PERIODS_MAX },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};

	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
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
	udi_channel_event_cb_t *cb;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	rd->up = TRUE;
	cb = rd->bound_cb;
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
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's from now on */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

/* ---- unbind ------------------------------------------------------------- */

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
	udi_channel_close(rd->intr_channel);
	leave_bus(rd);
}

/* The child has gone, so the stream is closed. Once more after the channel has
 * been stopped again, to be sure. */
static void
teardown(rdata_t *rd)
{
	if (rd->codec.busy || rd->leaving)
		return;
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
	if (rd->up) {
		rd->up = FALSE;
		sio(rd, SIO_QUIET, rd->sgd_regs, L_HALT);
		return;
	}
	rd->leaving = TRUE;
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->sio_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else {
		if (rd->intr_channel != UDI_NULL_CHANNEL)
			udi_channel_close(rd->intr_channel);
		leave_bus(rd);
	}
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	if (rd->st.broken)		/* it may still read it */
		udi_debug_printf("udi_via82xx: DMA never ended, memory lost\n");
	else if (rd->st.mem != NULL)
		udi_dma_free(rd->st.dmah);
	udi_pio_unmap(rd->sgd_regs);
	udi_pio_unmap(rd->codec_regs);
	udi_pio_unmap(rd->link_regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->m != NULL)
		udi_mem_free(rd->m);
	if (rd->n != NULL)
		udi_mem_free(rd->n);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->sio_gcb != NULL)
		udi_cb_free(rd->sio_gcb);
	if (rd->codec_gcb != NULL)
		udi_cb_free(rd->codec_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_via82xx: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_x_audio provider ----------------------------------------------- */

static rdata_t *
rdata_of(udi_cb_t *gcb)
{
	return ((chan_t *)gcb->context)->rdata;
}

static void
audio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_client_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = rdata_of(gcb);
	udi_x_audio_bind_cb_t *cb = rd->child_cb;

	new_cb->context = gcb->context;
	rd->ev[rd->ev_n++] = UDI_MCB(new_cb, udi_x_audio_event_cb_t);
	if (rd->ev_n < CLIENT_EVENTS) {
		udi_cb_alloc(got_client_event, gcb, CB_AUDIO_EVENT, gcb->channel);
		return;
	}
	rd->child = CH_BOUND;
	rd->child_cb = NULL;
	cb->max_req = MAX_REQ;
	cb->n_ind = CLIENT_EVENTS;
	cb->instance_flags = 0;
	cb->function_id = rd->ac97.id;
	cb->function_rev = cb->subsystem_id = 0;
	cb->n_endpoints = 1;
	cb->n_terminals = 1;
	cb->n_controls = AC97_PLAY_CONTROLS;
	cb->flags = 0;
	cb->bus_type = UDI_X_AUDIO_BUS_UNKNOWN;	/* there is none for AC'97 */
	cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
	udi_x_audio_bind_ack(cb, UDI_OK);
}

static void
audio_bind_req(udi_x_audio_bind_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_ubit16_t version = cb->meta_version;

	cb->meta_version = UDI_X_AUDIO_VERSION;
	if (!rd->up || rd->child != CH_NONE || rd->child_cb != NULL || rd->unbind != NULL) {
		udi_x_audio_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (version != UDI_X_AUDIO_VERSION) {
		udi_x_audio_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	rd->child_cb = cb;
	udi_cb_alloc(got_client_event, UDI_GCB(cb), CB_AUDIO_EVENT, UDI_GCB(cb)->channel);
}

static void
audio_unbind_req(udi_x_audio_bind_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));

	rd->child = CH_UNBINDING;
	rd->child_cb = cb;
	pump(rd);
}

static void
endpoint_req(udi_x_audio_endpoint_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	int i;

	if (cb->id != 0) {
		udi_x_audio_endpoint_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->direction = UDI_X_AUDIO_DIR_PLAYBACK;
	cb->excl_group = 0;
	cb->formats = 1UL << UDI_X_AUDIO_FMT_S16;
	cb->valid_bits_max = 16;
	cb->channels_min = 1;
	cb->channels_max = 2;
	cb->n_fmtsets = 0;
	cb->rates = rd->ac97.rates[AC97_DAC];
	cb->rate_min = cb->rate_max = 0;
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->chmap[i] = UDI_X_AUDIO_CH_NONE;
	cb->chmap[0] = UDI_X_AUDIO_CH_FL;
	cb->chmap[1] = UDI_X_AUDIO_CH_FR;
	cb->terminals = 1UL << AC97_T_OUT;
	cb->period_min = PERIOD_MIN;
	cb->period_max = PERIOD_MAX;
	cb->period_align = 4;
	cb->periods_max = PERIODS_MAX;
	cb->ep_flags = 0;
	cb->hw_delay = cb->ext_delay_ns = 0;
	cb->clock_domain = 1;		/* the codec's crystal */
	cb->clock_flags = 0;
	udi_x_audio_endpoint_ack(cb, UDI_OK);
}

static void
terminal_req(udi_x_audio_terminal_cb_t *cb)
{
	if (cb->id != AC97_T_OUT) {
		udi_x_audio_terminal_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	/* What the board connects, and where, is not to be found out. */
	cb->direction = UDI_X_AUDIO_DIR_PLAYBACK;
	cb->location = UDI_X_AUDIO_LOC_EXTERNAL;
	cb->usage = UDI_X_AUDIO_TT_LINE;
	cb->flags = UDI_X_AUDIO_TF_PRESENT;
	cb->sequence = 0;
	cb->color = 0xFFFFFFFFUL;
	cb->jack_control = UDI_X_AUDIO_NONE;
	cb->group = 0;
	cb->endpoints = 1;
	cb->sink_id = 0;
	udi_x_audio_terminal_ack(cb, UDI_OK);
}

static void
control_req(udi_x_audio_control_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_status_t st;

	if (rd->child != CH_BOUND)
		st = UDI_STAT_TERMINATED;
	else if (cb->id >= AC97_PLAY_CONTROLS)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else
		st = ac97_control_check(cb, 0);
	if (st == UDI_OK && cb->op == UDI_X_AUDIO_CTL_INFO) {
		ac97_control_info(&rd->ac97, cb);
		udi_x_audio_control_ack(cb, UDI_OK);
		return;
	}
	if (st == UDI_OK && rd->ctl_n == MAX_REQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_x_audio_control_ack(cb, st);
		return;
	}
	rd->ctl_q[(rd->ctl_head + rd->ctl_n) % MAX_REQ] = cb;
	rd->ctl_n++;
	codec_next(rd);
}

static void
stream_req(udi_x_audio_stream_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));

	if (rd->child != CH_BOUND || rd->op_n == MAX_REQ) {
		stream_ack(NULL, cb, rd->child != CH_BOUND ? UDI_STAT_TERMINATED :
			   UDI_STAT_BUSY);
		return;
	}
	rd->op_q[(rd->op_head + rd->op_n) % MAX_REQ] = cb;
	rd->op_n++;
	pump(rd);
}

static void
data_req(udi_x_audio_data_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	stream_t *st = &rd->st;
	udi_size_t len = cb->buf != NULL ? cb->buf->buf_size : 0, full;
	udi_status_t status = UDI_OK;

	if (rd->child != CH_BOUND)
		status = UDI_STAT_TERMINATED;
	else if (cb->stream != 0 || !st->open || cb->dir != UDI_X_AUDIO_DIR_PLAYBACK)
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (st->draining != NULL)
		status = UDI_STAT_INVALID_STATE;
	else {
		full = st->frames * st->size;
		if ((cb->flags & UDI_X_AUDIO_DF_LAST) ?
		    len > full || len % st->size != 0 : len != full)
			status = UDI_STAT_NOT_UNDERSTOOD;
	}
	if (status == UDI_OK && st->q_n == MAX_REQ)
		status = UDI_STAT_BUSY;
	if (status != UDI_OK) {
		data_ack(NULL, cb, status, 0);
		return;
	}
	st->q[(st->q_head + st->q_n) % MAX_REQ] = cb;
	st->q_n++;
	if (st->running)
		load(st);
}

static void
event_res(udi_x_audio_event_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));

	udi_assert(rd->ev_n < CLIENT_EVENTS);
	rd->ev[rd->ev_n++] = cb;
	if (rd->child == CH_UNBINDING)
		pump(rd);
	else
		ev_flush(rd);
}

/* ---- management --------------------------------------------------------- */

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
attr_word(udi_instance_attr_list_t *a, const char *name, udi_ubit32_t value)
{
	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, value);
	a->attr_length = sizeof (udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

#define ATTRS		5

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	char id[12];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->up)
			break;
		attr_word(&a[0], "audio_bus_type", UDI_X_AUDIO_BUS_UNKNOWN);
		attr_word(&a[1], "audio_function_id", rd->ac97.id);
		attr_word(&a[2], "audio_locator", 0);
		udi_snprintf(id, sizeof id, "%08x", (unsigned)rd->ac97.id);
		attr_string(&a[3], "identifier", id);
		attr_string(&a[4], "address_locator", "0");
		cb->attr_valid_length = ATTRS;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_AUDIO);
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
	rd->unbind = cb;
	pump(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------- */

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
static udi_x_audio_provider_ops_t audio_ops = {
	audio_channel_event_ind, audio_bind_req, audio_unbind_req, endpoint_req,
	terminal_req, control_req, stream_req, data_req, event_res
};

static const udi_ubit8_t op_flags[9] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, ATTRS, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_AUDIO, META_AUDIO, UDI_X_AUDIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&audio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_AUDIO_EVENT, META_AUDIO, UDI_X_AUDIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
