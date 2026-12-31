/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sb16/sb16.c -- UDI driver for Creative's Sound Blaster 16 on
 * the ISA bus (DSP 4.xx, CT1745 mixer), a udi_x_audio provider with one
 * playback endpoint. See PROVENANCE.md. One region, strict C90.
 *
 * Registers. One PIO list runs at a time (sio), on the card's ports or on the
 * PC's DMA controllers, and pump() decides which is next. All lists, also the
 * one for interrupts, share a serialization domain, because they share the
 * mixer's index register.
 *
 * Stream. The DMA controller and the DSP both start over by themselves: the
 * controller at the end of the ring, the DSP after each period, when it also
 * interrupts. Nothing tells them which period is the last with data. So a
 * period that was played is silenced at once, and a client that is late is
 * heard as a gap. The controller's count is the position. If the driver itself
 * is late by more than the whole ring, the count alone cannot tell. The time
 * since the last look does. The client's frames are copied to the ring.
 *
 * A timer looks at the count too, twice per ring. It keeps the stream going
 * without interrupts and notices a card that makes no progress.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_audio.h>
#include "isadma.h"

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

/* ---- registers (I/O ports, register set 0) ------------------------------ */

#define MIXER_INDEX	0x04
#define MIXER_DATA	0x05
#define DSP_RESET	0x06
#define DSP_READ	0x0A
#define DSP_WRITE	0x0C		/* read: bit 7 is set while it is busy */
#define DSP_STATUS	0x0E		/* bit 7: a byte to read. Acknowledges
					 * the 8-bit interrupt */
#define ACK_16		0x0F
#define REGS_SIZE	0x10

/* DSP commands */
#define DSP_RATE	0x41		/* then the rate, high byte first */
#define DSP_PLAY_16	0xB6		/* over and over, with the FIFO; then */
#define DSP_PLAY_8	0xC6		/* the mode and the samples less one */
#define  MODE_SIGNED	0x10
#define  MODE_STEREO	0x20
#define DSP_PAUSE_8	0xD0
#define DSP_PAUSE_16	0xD5
#define DSP_VERSION	0xE1

/* mixer registers. A volume is 31 - attenuation, in bits 7 to 3. */
#define MIX_RESET	0x00
#define MIX_MASTER	0x30		/* pairs: left, right */
#define MIX_VOICE	0x32
#define MIX_FM		0x34
#define MIX_CD		0x36
#define MIX_LINE	0x38
#define MIX_MIC		0x3A
#define MIX_SPEAKER	0x3B
#define MIX_OUT_SWITCH	0x3C
#define MIX_OUT_GAIN	0x41
#define MIX_TREBLE	0x44
#define MIX_BASS	0x46
#define  FLAT		0x80
#define MIX_IRQ		0x80		/* which line, one bit each */
#define MIX_DMA		0x81		/* which channels: bit n is channel n */
#define MIX_STATUS	0x82		/* interrupts: bit 0 8-bit DMA, bit 1
					 * 16-bit DMA */

/* ---- limits ------------------------------------------------------------- */

#define RATE_MIN	5000U
#define RATE_MAX	45000U
#define PERIODS_MIN	2U
#define PERIODS_MAX	8U
/* The hardware could do less. QEMU moves the samples of about 10 ms at once,
 * so that a shorter period would not get its own interrupt. */
#define PERIOD_MIN	512U		/* frames */
#define PERIOD_MAX	1024U
#define RING_SIZE	(PERIODS_MAX * PERIOD_MAX * 4)	/* <= ISADMA_MAX */

#define MAX_REQ		32		/* outstanding requests of the client */
#define EVENT_CBS	2		/* interrupts */
#define CLIENT_EVENTS	2
#define HANG_MS		2000		/* a stream without progress */
#define TICK_MIN	10
#define TICK_MAX	250

/* ---- PIO ---------------------------------------------------------------- */

/* bytes of the trans memory */
#define M_REG		0		/* L_MIXER */
#define M_VALUE		1
#define M_COMMAND	2		/* L_COMMAND: words, 0 ends them */
#define COMMAND_MAX	7		/* bytes for the DSP */
#define M_SIZE		(M_COMMAND + 2 * (COMMAND_MAX + 1))

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R5	UDI_PIO_R5
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B2, (rs) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_Z }
#define IN(r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (off) }
#define OUT(r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (off) }
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- byte of the trans memory */
#define LD(r, m)	IMM(R7, (m)), { UDI_PIO_LOAD + UDI_PIO_MEM + R7, B1, (r) }

/* Wait until bit 7 of a DSP register is set (1) or clear (0), for 10 ms at
 * most, then go on at label `ready'. Otherwise the list ends with `result'. */
#define WAIT(reg, set, again, ready, result) \
	IMM(R5, 1000), \
	LABEL(again), \
	IN(R1, (reg)), ANDI(R1, 0x80), \
	{ UDI_PIO_CSKIP + R1, B2, (set) ? UDI_PIO_Z : UDI_PIO_NZ }, BR(ready), \
	DELAY(10), ADDI(R5, 0xFFFF), SKIPZ(R5), BR(again), \
	ENDI(result), \
	LABEL(ready)

/* R2: which interrupts are pending. Acknowledges them. */
#define ACKNOWLEDGE \
	IMM(R0, MIX_STATUS), OUT(R0, MIXER_INDEX), DELAY(10), \
	IN(R2, MIXER_DATA), ANDI(R2, 3), \
	MOV(R1, R2), ANDI(R1, 1), SKIPZ(R1), IN(R0, DSP_STATUS), \
	MOV(R1, R2), ANDI(R1, 2), SKIPZ(R1), IN(R0, ACK_16)

#define L_RESET		1	/* result: the DSP's version, or 0 */
#define L_MIXER		2	/* write a register. Result: what it reads */
#define L_COMMAND	3	/* result 1: the DSP stays busy */
#define L_ACK		4

static udi_pio_trans_t trans_list[] = {
	LABEL(L_RESET),
	IMM(R0, 1), OUT(R0, DSP_RESET), DELAY(10),
	IMM(R0, 0), OUT(R0, DSP_RESET), DELAY(100),
	WAIT(DSP_STATUS, 1, 10, 11, 0),
	IN(R0, DSP_READ), ADDI(R0, 0x10000 - 0xAA), SKIPZ(R0), ENDI(0),
	WAIT(DSP_WRITE, 0, 12, 13, 0),
	IMM(R0, DSP_VERSION), OUT(R0, DSP_WRITE),
	WAIT(DSP_STATUS, 1, 14, 15, 0),
	IN(R2, DSP_READ),
	WAIT(DSP_STATUS, 1, 16, 17, 0),
	IN(R3, DSP_READ),
	{ UDI_PIO_SHIFT_LEFT + R2, B2, 8 }, { UDI_PIO_OR + R2, B2, R3 },
	END(R2),

	LABEL(L_MIXER),
	LD(R0, M_REG), OUT(R0, MIXER_INDEX), DELAY(10),
	LD(R0, M_VALUE), OUT(R0, MIXER_DATA), DELAY(100),
	IN(R0, MIXER_DATA), END(R0),

	/* words: 0x100 | a byte for the DSP. 0 ends them. */
	LABEL(L_COMMAND),
	IMM(R3, M_COMMAND),
	LABEL(20),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R3, B2, R0 }, SKIPNZ(R0), ENDI(0),
	WAIT(DSP_WRITE, 0, 21, 22, 1),
	OUT(R0, DSP_WRITE),
	ADDI(R3, 2), BR(20),

	LABEL(L_ACK),
	ACKNOWLEDGE,
	END(R2)
};

/* Interrupt preprocessing */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	ACKNOWLEDGE,
	SKIPNZ(R2), BR(9),
	END(R2),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- what the client sees ----------------------------------------------- */

#define FUNCTION_ID	0x5043B003UL	/* as in udiprops.txt */

#define STEP		512		/* 2 dB */
#define STEPS		31		/* of attenuation */
enum { V_MASTER, V_VOICE, VOLUMES };	/* also the control IDs */

/* Written to the mixer at bind, after the two that configure() has. Only the
 * DAC is heard, as the interface has no controls for the other sources. */
static const udi_ubit8_t setup[][2] = {
	{ MIX_FM, 0 }, { MIX_FM + 1, 0 }, { MIX_CD, 0 }, { MIX_CD + 1, 0 },
	{ MIX_LINE, 0 }, { MIX_LINE + 1, 0 }, { MIX_MIC, 0 }, { MIX_SPEAKER, 0 },
	{ MIX_OUT_SWITCH, 0 }, { MIX_OUT_GAIN, 0 }, { MIX_OUT_GAIN + 1, 0 },
	{ MIX_TREBLE, FLAT }, { MIX_TREBLE + 1, FLAT }, { MIX_BASS, FLAT },
	{ MIX_BASS + 1, FLAT }
};
/* steps of the bind: reset the mixer, IRQ, DMA, setup[], volumes */
#define STEP_IRQ	1
#define STEP_DMA	2
#define STEP_SETUP	3
#define STEP_VOLUMES	(STEP_SETUP + NELEM(setup))

/* ---- state -------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_boolean_t	open, running;
	udi_boolean_t	failed, drained;	/* reasons to halt it */
	udi_boolean_t	wide;		/* 16 bits, on the other DMA channel */
	udi_ubit8_t	channels;
	udi_ubit8_t	frame;		/* bytes */
	udi_ubit32_t	rate, frames, periods;	/* frames of a period */

	udi_x_audio_data_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_head, q_n;
	udi_ubit8_t	loaded;		/* so many are in the ring */
	udi_ubit32_t	slot;		/* the period that plays */
	udi_ubit32_t	ahead;		/* periods from there on that hold data,
					 * or are left silent */
	udi_boolean_t	has[PERIODS_MAX];	/* data, not silence */
	udi_boolean_t	ended;		/* the last data was marked DF_LAST */
	udi_boolean_t	discont;	/* a gap before the next data */
	udi_x_audio_stream_cb_t *draining;

	udi_ubit32_t	pos_hi, pos_lo;	/* frames in completed periods */
	udi_ubit32_t	part;		/* and in the current one */
	udi_ubit32_t	xruns;
	udi_timestamp_t	looked, moved;	/* last look, last progress */
	udi_ubit32_t	still;		/* looks without progress */

	/* events that wait for a control block */
	udi_boolean_t	ev_error;
	udi_ubit8_t	ev_xruns;
	udi_ubit32_t	ev_frames;
} stream_t;

enum { SIO_NONE, SIO_BIND, SIO_VOLUME, SIO_PROGRAM, SIO_GO, SIO_PAUSE, SIO_RESET,
       SIO_STOP, SIO_ACK, SIO_LOOK, SIO_OFF };
enum { CH_NONE, CH_BOUND, CH_UNBINDING };
#define UNKNOWN		0xFFFFFFFFUL

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*sio_gcb, *timer_gcb;
	udi_ubit32_t	res[3];		/* interrupt line, two DMA channels */
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_boolean_t	have_regs;	/* and the card has answered */
	udi_pio_handle_t dma[2];	/* 8 and 16 bits */
	isadma_trans_t	dma_list[2][ISADMA_LIST];
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit8_t	*mem;		/* trans memory */
	udi_ubit8_t	*ring;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_ubit8_t	bind_step;
	udi_ubit16_t	version;	/* of the DSP */
	udi_boolean_t	up, leaving;

	int		sio;
	udi_boolean_t	servicing, look;
	udi_boolean_t	timer_on, ticked;
	udi_boolean_t	irq_seen, progress;	/* since the last tick */
	udi_boolean_t	no_irq;		/* reported */
	udi_ubit8_t	quiet;		/* ticks with progress, but no interrupt */
	udi_ubit32_t	n_intr;

	udi_ubit8_t	att[VOLUMES][2];	/* steps of attenuation */
	udi_ubit8_t	set[VOLUMES][2];	/* what the mixer has */

	stream_t	st;

	int		child;
	udi_x_audio_stream_cb_t *op_q[MAX_REQ], *op;
	udi_ubit8_t	op_head, op_n;
	udi_ubit8_t	op_step;
	udi_x_audio_control_cb_t *ctl_q[MAX_REQ];	/* SETs on their way */
	udi_ubit8_t	ctl_n;
	udi_x_audio_event_cb_t *ev[CLIENT_EVENTS];
	udi_ubit8_t	ev_n;
	udi_x_audio_bind_cb_t *child_cb;	/* its bind or unbind */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void pump(rdata_t *rd);
static void bring(rdata_t *rd, udi_ubit16_t result);
static void teardown(rdata_t *rd);

static udi_ubit32_t
ms_since(udi_timestamp_t then)
{
	udi_time_t t = udi_time_since(then);

	return t.seconds >= 3600 ? 3600000UL :
	       t.seconds * 1000 + t.nanoseconds / 1000000UL;
}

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

/* frames: of silence played */
static void
xrun(rdata_t *rd, stream_t *st, udi_ubit32_t frames)
{
	st->xruns++;
	st->discont = TRUE;
	if (st->ev_xruns < 255)
		st->ev_xruns++;
	if (st->ev_frames < 0x7FFFFFFFUL - frames)
		st->ev_frames += frames;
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
period_mem(rdata_t *rd, udi_ubit32_t slot)
{
	return rd->ring + slot * rd->st.frames * rd->st.frame;
}

/* Zero for 16 bits, the middle for 8. */
static void
silence(rdata_t *rd, udi_ubit32_t slot, udi_ubit32_t periods)
{
	udi_memset(period_mem(rd, slot), rd->st.wide ? 0 : 0x80,
		   periods * rd->st.frames * rd->st.frame);
}

/* Queued frames into the free periods, in order. If there are none, the card is
 * in a silent period, and may be close to the next: leave that one silent as
 * well, unless the ring is too short. */
static void
load(rdata_t *rd, stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit32_t slot;

	if (st->loaded == 0 && st->running)	/* in each silent period */
		st->ahead = st->periods > 2 ? 2 : 1;
	while (st->loaded < st->q_n && st->ahead < st->periods) {
		cb = st->q[(st->q_head + st->loaded) % MAX_REQ];
		slot = (st->slot + st->ahead) % st->periods;
		/* it was silent, so a short one is padded already */
		if (cb->buf != NULL && cb->buf->buf_size > 0)
			udi_buf_read(cb->buf, 0, cb->buf->buf_size, period_mem(rd, slot));
		st->has[slot] = TRUE;
		st->ahead++;
		st->loaded++;
	}
	if (st->ahead == 0)			/* it is about to start */
		st->ahead = 1;
	udi_dma_mem_barrier(rd->dmah);
}

static void
move(stream_t *st, udi_ubit32_t periods)
{
	udi_ubit32_t was = st->pos_lo;

	st->pos_lo = (was + periods * st->frames) & 0xFFFFFFFFUL;
	if (st->pos_lo < was)
		st->pos_hi++;
	st->slot = (st->slot + periods) % st->periods;
}

/* The card has finished n periods. */
static void
played(rdata_t *rd, stream_t *st, udi_ubit32_t n)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit32_t i, slot;

	for (i = 0; i < n && i < st->periods; i++) {
		slot = st->slot;
		move(st, 1);
		if (st->ahead > 0)
			st->ahead--;
		if (st->has[slot]) {
			st->has[slot] = FALSE;
			st->loaded--;
			silence(rd, slot, 1);
			cb = data_pop(st);
			st->ended = (cb->flags & UDI_X_AUDIO_DF_LAST) != 0;
			data_ack(st, cb, UDI_OK, (udi_ubit32_t)
				 (cb->buf != NULL ? cb->buf->buf_size / st->frame : 0));
		} else if (st->draining == NULL && !st->ended)
			xrun(rd, st, st->frames);
	}
	if (n > i) {		/* the same again, as nobody has silenced it */
		move(st, n - i);
		if (st->draining == NULL && !st->ended)
			xrun(rd, st, (n - i) * st->frames);
	}
}

/* left: the bytes to the end of the ring */
static void
service(rdata_t *rd, stream_t *st, udi_ubit32_t left)
{
	udi_ubit32_t ring = st->periods * st->frames;
	udi_ubit32_t at, n, went, could, ms;

	if (left > ring * st->frame) {
		if (!st->failed)
			udi_debug_printf("udi_sb16: bad DMA count, %u bytes left of %u\n",
					 (unsigned)left, (unsigned)(ring * st->frame));
		st->failed = TRUE;
		return;
	}
	at = (ring - (left + st->frame - 1) / st->frame) % ring;
	/* It may be in the same period as before, but earlier: nearly a lap. */
	went = (at + ring - (st->slot * st->frames + st->part)) % ring;
	n = (st->part + went) / st->frames;

	/* If there was time for it, it may have gone round before. Take the
	 * number of laps that fits best, as QEMU moves in steps of 10 ms. The
	 * timer looks after half a ring, which must not count as a lap. */
	ms = ms_since(st->looked);
	could = ms < 60000 ? ms * st->rate / 1000 : ms / 1000 * st->rate;
	if (could > ring / 4 * 3 && could > went)
		n += (could - went + ring / 2) / ring * st->periods;
	st->looked = udi_time_current();

	if (n > 0)
		rd->progress = TRUE;
	/* Once may be a coincidence, if the driver was late. */
	if (went != 0) {
		st->moved = st->looked;
		st->still = 0;
	} else if (++st->still >= 4 && ms_since(st->moved) >= HANG_MS && !st->failed) {
		udi_debug_printf("udi_sb16: the DMA channel stands still\n");
		st->failed = TRUE;
	}

	st->part = at % st->frames;
	played(rd, st, n);
	load(rd, st);
	if (st->draining != NULL && st->q_n == 0)
		st->drained = TRUE;
}

/* ---- the timer ---------------------------------------------------------- */

/* At a tick: did periods end since the last one, but without an interrupt? */
static void
watch_interrupts(rdata_t *rd)
{
	if (rd->irq_seen)
		rd->quiet = 0;
	else if (rd->progress && !rd->no_irq && ++rd->quiet == 3) {
		udi_debug_printf("udi_sb16: no interrupts, polling\n");
		rd->no_irq = TRUE;
	}
	rd->irq_seen = rd->progress = rd->ticked = FALSE;
}

static void
tick(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->ticked = rd->look = TRUE;
	pump(rd);
}

static void
start_tick(rdata_t *rd)
{
	udi_ubit32_t ms;
	udi_time_t t;

	if (rd->timer_on || !rd->st.running)
		return;
	ms = rd->st.periods * rd->st.frames * 500 / rd->st.rate;
	ms = ms < TICK_MIN ? TICK_MIN : ms > TICK_MAX ? TICK_MAX : ms;
	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->timer_gcb, t);
}

/* ---- the registers ------------------------------------------------------ */

static void sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status,
		     udi_ubit16_t result);

static void
sio(rdata_t *rd, int what, udi_pio_handle_t handle, udi_index_t label)
{
	udi_assert(rd->sio == SIO_NONE);
	rd->sio = what;
	udi_pio_trans(sio_done, rd->sio_gcb, handle, label, NULL, rd->mem);
}

/* a list on the stream's DMA channel */
static void
sio_dma(rdata_t *rd, int what, udi_index_t label)
{
	sio(rd, what, rd->dma[rd->st.wide != 0], label);
}

static void
mixer_write(rdata_t *rd, int what, unsigned reg, unsigned value)
{
	rd->mem[M_REG] = (udi_ubit8_t)reg;
	rd->mem[M_VALUE] = (udi_ubit8_t)value;
	sio(rd, what, rd->regs, L_MIXER);
}

static void
command(rdata_t *rd, int what, const udi_ubit8_t *bytes, unsigned n)
{
	udi_ubit16_t *word = (udi_ubit16_t *)(void *)(rd->mem + M_COMMAND);
	unsigned i;

	for (i = 0; i < n; i++)
		word[i] = (udi_ubit16_t)(0x100 | bytes[i]);
	word[n] = 0;
	sio(rd, what, rd->regs, L_COMMAND);
}

/* After an error the DSP may still wait for the rest of a command, and would
 * take the one to pause for that. A reset ends any command. */
static void
halt(rdata_t *rd, stream_t *st)
{
	udi_ubit8_t pause = st->wide ? DSP_PAUSE_16 : DSP_PAUSE_8;

	if (st->failed)
		sio(rd, SIO_RESET, rd->regs, L_RESET);
	else
		command(rd, SIO_PAUSE, &pause, 1);
}

/* Fill the ring, and open the DMA channel. */
static void
prepare(rdata_t *rd, stream_t *st)
{
	udi_ubit32_t size = st->periods * st->frames * st->frame;
	unsigned i;

	st->slot = st->ahead = 0;
	st->loaded = 0;
	st->pos_hi = st->pos_lo = st->part = 0;
	st->ended = st->discont = FALSE;
	for (i = 0; i < PERIODS_MAX; i++)
		st->has[i] = FALSE;
	silence(rd, 0, st->periods);
	load(rd, st);
	/* cannot fail: got_ring() has tried it with the whole ring */
	(void)isadma_setup(rd->sio_gcb->scratch, rd->res[st->wide ? 2 : 1], rd->bus, size,
			   ISADMA_SINGLE | ISADMA_AUTO | ISADMA_TO_DEVICE);
	sio_dma(rd, SIO_PROGRAM, ISADMA_PROGRAM);
}

static void
go(rdata_t *rd, stream_t *st)
{
	udi_ubit32_t samples = st->frames * st->channels - 1;
	udi_ubit8_t c[COMMAND_MAX];

	c[0] = DSP_RATE;
	c[1] = (udi_ubit8_t)(st->rate >> 8);
	c[2] = (udi_ubit8_t)(st->rate & 0xFF);
	c[3] = st->wide ? DSP_PLAY_16 : DSP_PLAY_8;
	c[4] = (udi_ubit8_t)((st->wide ? MODE_SIGNED : 0) |
			     (st->channels == 2 ? MODE_STEREO : 0));
	c[5] = (udi_ubit8_t)(samples & 0xFF);
	c[6] = (udi_ubit8_t)(samples >> 8);
	command(rd, SIO_GO, c, COMMAND_MAX);
}

/* Write the next volume that differs. FALSE: there is none. */
static udi_boolean_t
volume_sync(rdata_t *rd)
{
	int v, c;

	for (v = 0; v < VOLUMES; v++)
		for (c = 0; c < 2; c++)
			if (rd->set[v][c] != rd->att[v][c]) {
				rd->set[v][c] = rd->att[v][c];
				mixer_write(rd, SIO_VOLUME, MIX_MASTER + 2 * v + c,
					    (unsigned)(STEPS - rd->att[v][c]) << 3);
				return TRUE;
			}
	return FALSE;
}

static void
sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	stream_t *st = &rd->st;
	int was = rd->sio;

	(void)buf;
	rd->sio = SIO_NONE;
	switch (was) {
	case SIO_BIND:
		bring(rd, status == UDI_OK ? result : 0);
		return;
	case SIO_VOLUME:
		if (!rd->up) {
			bring(rd, result);
			return;
		}
		break;
	case SIO_GO:
		st->running = TRUE;
		st->looked = st->moved = udi_time_current();
		st->still = 0;
		if (status != UDI_OK || result != 0) {
			udi_debug_printf("udi_sb16: the DSP takes no commands\n");
			st->failed = TRUE;		/* pump() halts it */
		}
		start_tick(rd);
		break;
	case SIO_PAUSE:
		if (status != UDI_OK || result != 0) {
			sio(rd, SIO_RESET, rd->regs, L_RESET);
			return;
		}
		/* FALLTHROUGH */
	case SIO_RESET:
		sio_dma(rd, SIO_STOP, ISADMA_STOP);
		return;
	case SIO_ACK:
		sio_dma(rd, SIO_LOOK, ISADMA_COUNT);
		return;
	case SIO_STOP:
	case SIO_LOOK:
		rd->servicing = TRUE;	/* the client may call before it is over */
		if (status == UDI_OK)
			service(rd, st, isadma_left(rd->res[st->wide ? 2 : 1], result));
		rd->servicing = FALSE;
		if (was == SIO_STOP) {
			st->running = FALSE;
			break;
		}
		if (rd->ticked)
			watch_interrupts(rd);
		start_tick(rd);
		break;
	default:			/* SIO_PROGRAM, SIO_OFF */
		break;
	}
	pump(rd);
}

/* ---- stream requests ---------------------------------------------------- */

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

/* OPEN touches no register. START sets everything. */
static udi_status_t
open_stream(rdata_t *rd, udi_x_audio_stream_cb_t *cb)
{
	stream_t *st = &rd->st;

	if (cb->endpoint != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (st->open)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if ((cb->format != UDI_X_AUDIO_FMT_S16 && cb->format != UDI_X_AUDIO_FMT_U8) ||
	    cb->channels < 1 || cb->channels > 2 || cb->flags != 0 ||
	    cb->rate < RATE_MIN || cb->rate > RATE_MAX)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->period_frames < PERIOD_MIN || cb->period_frames > PERIOD_MAX ||
	    cb->periods < PERIODS_MIN || cb->periods > PERIODS_MAX)
		return UDI_STAT_NOT_UNDERSTOOD;
	st->wide = cb->format == UDI_X_AUDIO_FMT_S16;
	st->channels = cb->channels;
	st->frame = (udi_ubit8_t)(cb->channels * (st->wide ? 2 : 1));
	st->open = TRUE;
	st->rate = cb->rate;
	st->frames = cb->period_frames;
	st->periods = cb->periods;
	st->pos_hi = st->pos_lo = st->part = st->xruns = 0;
	st->failed = st->ev_error = FALSE;
	st->ev_xruns = 0;
	st->ev_frames = 0;
	cb->stream = 0;
	cb->valid_bits = 0;
	return UDI_OK;
}

/* Stream requests, in order. DRAIN leaves the queue at once, so that STOP,
 * FLUSH or CLOSE can end it. Returns with a PIO list started, or with nothing
 * to do. */
static void
op_run(rdata_t *rd)
{
	stream_t *st = &rd->st;
	udi_x_audio_stream_cb_t *cb;
	udi_status_t status;

	while (rd->sio == SIO_NONE && (rd->op != NULL || rd->op_n > 0)) {
		if (rd->op == NULL) {
			rd->op = rd->op_q[rd->op_head];
			rd->op_head = (udi_ubit8_t)((rd->op_head + 1) % MAX_REQ);
			rd->op_n--;
			rd->op_step = 0;
		}
		cb = rd->op;
		if (cb->op >= UDI_X_AUDIO_ST_START_LINKED) {	/* nothing to link */
			op_done(rd, NULL, UDI_STAT_NOT_SUPPORTED);
			continue;
		}
		if (cb->op == UDI_X_AUDIO_ST_OPEN) {
			status = open_stream(rd, cb);
			op_done(rd, status == UDI_OK ? st : NULL, status);
			continue;
		}
		if (cb->stream != 0 || !st->open) {
			op_done(rd, NULL, UDI_STAT_NOT_UNDERSTOOD);
			continue;
		}
		switch (cb->op) {
		case UDI_X_AUDIO_ST_START:
			if (rd->op_step == 0) {
				if (st->running) {
					op_done(rd, st, UDI_STAT_INVALID_STATE);
					continue;
				}
				rd->op_step = 1;
				prepare(rd, st);
				return;
			}
			if (rd->op_step == 1) {
				rd->op_step = 2;
				go(rd, st);
				return;
			}
			/* or it has failed and been stopped again */
			op_done(rd, st, st->running ? UDI_OK : UDI_STAT_HW_PROBLEM);
			continue;
		case UDI_X_AUDIO_ST_POSITION:
			if (rd->op_step == 0 && st->running) {
				rd->op_step = 1;
				sio_dma(rd, SIO_LOOK, ISADMA_COUNT);
				return;
			}
			op_done(rd, st, UDI_OK);
			continue;
		case UDI_X_AUDIO_ST_DRAIN:
			if (st->draining != NULL || (!st->running && st->q_n > 0)) {
				op_done(rd, st, UDI_STAT_INVALID_STATE);
				continue;
			}
			if (!st->running) {
				op_done(rd, st, UDI_OK);
				continue;
			}
			st->draining = cb;
			rd->op = NULL;
			if (st->q_n == 0) {
				st->drained = TRUE;
				halt(rd, st);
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
				halt(rd, st);
				return;
			}
			/* What was not played to its end stays queued. START
			 * loads it again. */
			st->loaded = 0;
			drain_end(st, UDI_STAT_ABORTED);
			op_done(rd, st, UDI_OK);
			continue;
		default:			/* FLUSH, CLOSE */
			if (st->running) {
				halt(rd, st);
				return;
			}
			drain_end(st, UDI_STAT_ABORTED);
			data_abort(st, UDI_STAT_ABORTED);
			if (cb->op == UDI_X_AUDIO_ST_CLOSE)
				st->open = FALSE;
			op_done(rd, st, UDI_OK);
			if (cb->op == UDI_X_AUDIO_ST_FLUSH)
				st->pos_hi = st->pos_lo = st->part = 0;
			continue;
		}
	}
}

/* All control requests ask for what att[] has, so they end together. */
static void
ctl_end(rdata_t *rd, udi_status_t status)
{
	udi_x_audio_control_cb_t *cb[MAX_REQ];
	unsigned i, n = rd->ctl_n;

	for (i = 0; i < n; i++)
		cb[i] = rd->ctl_q[i];
	rd->ctl_n = 0;
	for (i = 0; i < n; i++)
		udi_x_audio_control_ack(cb[i], status);
}

/* The client leaves: all it still has here goes back, then its unbind cb. */
static void
leave(rdata_t *rd)
{
	udi_x_audio_bind_cb_t *cb = rd->child_cb;
	stream_t *st = &rd->st;

	if (rd->op != NULL)
		op_done(rd, NULL, UDI_STAT_TERMINATED);
	while (rd->op_n > 0) {
		rd->op = rd->op_q[rd->op_head];
		rd->op_head = (udi_ubit8_t)((rd->op_head + 1) % MAX_REQ);
		rd->op_n--;
		op_done(rd, NULL, UDI_STAT_TERMINATED);
	}
	ctl_end(rd, UDI_STAT_TERMINATED);
	drain_end(st, UDI_STAT_TERMINATED);
	data_abort(st, UDI_STAT_TERMINATED);
	st->open = st->failed = FALSE;
	st->ev_error = FALSE;		/* not for the next client */
	st->ev_xruns = 0;
	if (rd->ev_n < CLIENT_EVENTS)
		return;			/* until event_res() */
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
	if (st->running) {
		if (st->failed || st->drained || rd->child == CH_UNBINDING) {
			halt(rd, st);
			return;
		}
		if (rd->look) {
			rd->look = FALSE;
			/* An interrupt that nobody took holds the line, and there
			 * would never be another edge. */
			if (rd->ticked && !rd->irq_seen)
				sio(rd, SIO_ACK, rd->regs, L_ACK);
			else
				sio_dma(rd, SIO_LOOK, ISADMA_COUNT);
			return;
		}
	} else {
		if (st->failed)
			stream_failed(rd, st);
		if (st->drained)
			drain_end(st, UDI_OK);
	}
	if (rd->child == CH_UNBINDING) {
		leave(rd);
		return;
	}
	if (volume_sync(rd))
		return;
	ctl_end(rd, UDI_OK);
	if (rd->sio == SIO_NONE)		/* the client may have called */
		op_run(rd);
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

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	rd->irq_seen = rd->look = TRUE;
	pump(rd);
}

/* ---- bind --------------------------------------------------------------- */

static void bind_next(rdata_t *rd);

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_sb16: bind failed: %s\n", why);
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
	rd->regs = rd->dma[0] = rd->dma[1] = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->res[0] = rd->res[1] = rd->res[2] = UNKNOWN;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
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
	bind_next(rd);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->sio_gcb == NULL)
		rd->sio_gcb = new_cb;
	else
		rd->timer_gcb = new_cb;
	bind_next(rd);
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	(void)len;
	if (type != UDI_ATTR_UBIT32) {
		bind_fail(rd, "interrupt line or DMA channel not known",
			  UDI_STAT_ATTR_MISMATCH);
		return;
	}
	bind_next(rd);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	bind_next(rd);
}

static void
got_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	bind_next(rd);
}

static void
got_dma_regs(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->dma[rd->dma[0] != UDI_NULL_PIO_HANDLE] = h;
	bind_next(rd);
}

static void
got_ring(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t bus;

	(void)gap;
	(void)single;
	(void)must_swap;		/* the driver never looks at samples */
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->ring = mem;
	rd->dmah = h;
	if (!(sg->scgth_format & UDI_SCGTH_32) || sg->scgth_num_elements != 1) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	bus = sg->scgth_elements.el32p[0].block_busaddr;
	/* The controller would wrap around in a wrong place, or read from a wrong
	 * one. The 16-bit channel is the pickier one. */
	if (!isadma_setup(rd->sio_gcb->scratch, rd->res[2], bus, RING_SIZE, 0)) {
		bind_fail(rd, "DMA memory out of reach", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->bus = bus;
	bind_next(rd);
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
	udi_dma_mem_alloc(got_ring, gcb, constraints, UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN,
			  1, RING_SIZE, 0);
}

/* The bits for MIX_IRQ and MIX_DMA, or 0 if the card cannot be set so. */
static unsigned
irq_bit(const rdata_t *rd)
{
	switch (rd->res[0]) {
	case 9:	 return 1;		/* the card calls it 2 */
	case 5:	 return 2;
	case 7:	 return 4;
	case 10: return 8;
	default: return 0;
	}
}

static unsigned
dma_bits(const rdata_t *rd)
{
	udi_ubit32_t low = rd->res[1], high = rd->res[2];

	if (low == 2 || low > 3 || high < 5 || high > 7)
		return 0;
	return 1U << low | 1U << high;
}

/* Get the next thing that is still missing, then turn to the card. */
static void
bind_next(rdata_t *rd)
{
	static const char *const names[3] = { "%isa_irq0", "%isa_dma0", "%isa_dma1" };
	static const udi_dma_constraints_attr_spec_t attrs[] = { ISADMA_CONSTRAINTS };
	udi_cb_t *gcb = rd->bus_gcb;
	int i;

	if (rd->timer_gcb == NULL) {
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	for (i = 0; i < 3; i++)
		if (rd->res[i] == UNKNOWN) {
			udi_instance_attr_get(got_attr, gcb, names[i], 0, &rd->res[i],
					      sizeof rd->res[i]);
			return;
		}
	if (irq_bit(rd) == 0 || dma_bits(rd) == 0) {
		bind_fail(rd, "not a line and channels of this card", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->mem == NULL) {
		udi_mem_alloc(got_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
		return;
	}
	if (rd->regs == UDI_NULL_PIO_HANDLE) {
		udi_pio_map(got_regs, gcb, UDI_PCI_BAR_0, 0, REGS_SIZE, trans_list,
			    NELEM(trans_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
		return;
	}
	for (i = 0; i < 2; i++)
		if (rd->dma[i] == UDI_NULL_PIO_HANDLE) {
			udi_pio_map(got_dma_regs, gcb, ISADMA_REGSET, 0, ISADMA_LENGTH,
				    (udi_pio_trans_t *)rd->dma_list[i],
				    isadma_list(rd->dma_list[i], rd->res[1 + i]),
				    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
			return;
		}
	if (rd->ring == NULL) {
		udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints, attrs,
					     NELEM(attrs), 0);
		return;
	}
	sio(rd, SIO_BIND, rd->regs, L_RESET);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

/* After the DSP's reset, and then after each write to the mixer. */
static void
bring(rdata_t *rd, udi_ubit16_t result)
{
	unsigned step = rd->bind_step++;

	if (step == 0) {
		if (result >> 8 != 4) {
			udi_debug_printf("udi_sb16: DSP version %u.%02u\n", result >> 8,
					 result & 0xFF);
			bind_fail(rd, "no Sound Blaster 16", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->have_regs = TRUE;
		rd->version = result;
		udi_memset(rd->att, STEPS, sizeof rd->att);
		udi_memset(rd->set, 0xFF, sizeof rd->set);
		mixer_write(rd, SIO_BIND, MIX_RESET, 0);
		return;
	}
	/* Cards with Plug and Play have their own idea of these. */
	if ((step == STEP_IRQ + 1 && !(result & irq_bit(rd))) ||
	    (step == STEP_DMA + 1 && (result & dma_bits(rd)) != dma_bits(rd))) {
		udi_debug_printf("udi_sb16: mixer register %x stays %02x\n",
				 step == STEP_IRQ + 1 ? MIX_IRQ : MIX_DMA, result);
		bind_fail(rd, "the card uses another line or channel", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (step == STEP_IRQ)
		mixer_write(rd, SIO_BIND, MIX_IRQ, irq_bit(rd));
	else if (step == STEP_DMA)
		mixer_write(rd, SIO_BIND, MIX_DMA, dma_bits(rd));
	else if (step < STEP_VOLUMES)
		mixer_write(rd, SIO_BIND, setup[step - STEP_SETUP][0],
			    setup[step - STEP_SETUP][1]);
	else if (!volume_sync(rd))
		udi_pio_map(intr_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0, REGS_SIZE, intr_list,
			    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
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
	udi_channel_event_cb_t *cb;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	rd->up = TRUE;
	udi_debug_printf("udi_sb16: DSP %u.%02u, IRQ %u, DMA %u and %u\n",
			 rd->version >> 8, rd->version & 0xFF, (unsigned)rd->res[0],
			 (unsigned)rd->res[1], (unsigned)rd->res[2]);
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

/* The child has gone, so no stream is open and the DMA channels are closed.
 * Comes here again after the reset. */
static void
teardown(rdata_t *rd)
{
	if (rd->leaving)
		return;
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
	rd->up = FALSE;
	if (rd->have_regs) {
		rd->have_regs = FALSE;
		sio(rd, SIO_OFF, rd->regs, L_RESET);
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

	if (rd->ring != NULL)
		udi_dma_free(rd->dmah);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->dma[0]);
	udi_pio_unmap(rd->dma[1]);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->sio_gcb != NULL)
		udi_cb_free(rd->sio_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_sb16: unbound after %u interrupts\n", (unsigned)rd->n_intr);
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
	cb->function_id = FUNCTION_ID;
	cb->function_rev = rd->version;
	cb->subsystem_id = 0;
	cb->n_endpoints = 1;
	cb->n_terminals = 1;
	cb->n_controls = VOLUMES;
	cb->flags = 0;
	cb->bus_type = UDI_X_AUDIO_BUS_UNKNOWN;	/* there is none for ISA */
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
	int i;

	if (cb->id != 0) {
		udi_x_audio_endpoint_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->direction = UDI_X_AUDIO_DIR_PLAYBACK;
	cb->excl_group = 0;
	cb->formats = 1UL << UDI_X_AUDIO_FMT_U8 | 1UL << UDI_X_AUDIO_FMT_S16;
	cb->valid_bits_max = 16;
	cb->channels_min = 1;
	cb->channels_max = 2;
	cb->n_fmtsets = 0;
	cb->rates = UDI_X_AUDIO_RATE_CONT | UDI_X_AUDIO_RATE_8000 | UDI_X_AUDIO_RATE_11025 |
		    UDI_X_AUDIO_RATE_16000 | UDI_X_AUDIO_RATE_22050 | UDI_X_AUDIO_RATE_32000 |
		    UDI_X_AUDIO_RATE_44100;
	cb->rate_min = RATE_MIN;
	cb->rate_max = RATE_MAX;
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->chmap[i] = UDI_X_AUDIO_CH_NONE;
	cb->chmap[0] = UDI_X_AUDIO_CH_FL;
	cb->chmap[1] = UDI_X_AUDIO_CH_FR;
	cb->terminals = 1;
	cb->period_min = PERIOD_MIN;
	cb->period_max = PERIOD_MAX;
	cb->period_align = 1;
	cb->periods_max = PERIODS_MAX;
	cb->ep_flags = 0;
	cb->hw_delay = cb->ext_delay_ns = 0;
	cb->clock_domain = UDI_X_AUDIO_CLK_OWN;
	cb->clock_flags = 0;
	udi_x_audio_endpoint_ack(cb, UDI_OK);
}

static void
terminal_req(udi_x_audio_terminal_cb_t *cb)
{
	if (cb->id != 0) {
		udi_x_audio_terminal_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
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

static udi_ubit8_t
from_db(udi_sbit32_t db)
{
	if (db >= 0)
		return 0;
	if (db <= -STEPS * STEP)
		return STEPS;
	return (udi_ubit8_t)((STEP / 2 - db) / STEP);
}

static void
ctl_info(udi_x_audio_control_cb_t *cb)
{
	cb->usage = UDI_X_AUDIO_CU_VOLUME;
	cb->type = UDI_X_AUDIO_CT_DB;
	cb->target_kind = cb->id == V_MASTER ? UDI_X_AUDIO_TGT_TERMINAL :
			  UDI_X_AUDIO_TGT_ENDPOINT;
	cb->target = 0;
	cb->flags = UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_WRITE | UDI_X_AUDIO_CF_PER_CHANNEL;
	cb->n_values = 2;
	cb->min = -STEPS * STEP;
	cb->max = 0;
	cb->step = STEP;
	cb->label_msg = cb->reserved = 0;
}

static void
control_req(udi_x_audio_control_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_status_t st = UDI_OK;
	int i, first = cb->op == UDI_X_AUDIO_CTL_INFO ? 0 : cb->first_channel;

	if (rd->child != CH_BOUND)
		st = UDI_STAT_TERMINATED;
	else if (cb->op > UDI_X_AUDIO_CTL_SET)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->id >= VOLUMES || first > 1)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->op == UDI_X_AUDIO_CTL_SET && rd->ctl_n == MAX_REQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_x_audio_control_ack(cb, st);
		return;
	}
	if (cb->op == UDI_X_AUDIO_CTL_INFO)
		ctl_info(cb);
	if (cb->op == UDI_X_AUDIO_CTL_SET)
		for (i = first; i < 2; i++)
			rd->att[cb->id][i] = from_db(cb->value[i - first]);
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = first + i < 2 ?
			       -(udi_sbit32_t)rd->att[cb->id][first + i] * STEP : 0;
	if (cb->op != UDI_X_AUDIO_CTL_SET) {
		udi_x_audio_control_ack(cb, UDI_OK);
		return;
	}
	rd->ctl_q[rd->ctl_n++] = cb;
	pump(rd);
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

	full = st->frames * st->frame;
	if (rd->child != CH_BOUND)
		status = UDI_STAT_TERMINATED;
	else if (cb->stream != 0 || !st->open || cb->dir != UDI_X_AUDIO_DIR_PLAYBACK)
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (st->draining != NULL)
		status = UDI_STAT_INVALID_STATE;
	else if ((cb->flags & UDI_X_AUDIO_DF_LAST) ? len > full || len % st->frame != 0 :
		 len != full)
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (st->q_n == MAX_REQ)
		status = UDI_STAT_BUSY;
	if (status != UDI_OK) {
		data_ack(NULL, cb, status, 0);
		return;
	}
	st->q[(st->q_head + st->q_n) % MAX_REQ] = cb;
	st->q_n++;
	if (st->running) {		/* where is the card now? */
		rd->look = TRUE;
		pump(rd);
	}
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

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->up)
			break;
		attr_word(&a[0], "audio_bus_type", UDI_X_AUDIO_BUS_UNKNOWN);
		attr_word(&a[1], "audio_function_id", FUNCTION_ID);
		attr_word(&a[2], "audio_locator", 0);
		attr_string(&a[3], "identifier", "5043b003");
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
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 1, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_AUDIO_EVENT, META_AUDIO, UDI_X_AUDIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, ISADMA_SCRATCH },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
