/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_aaci/aaci.c -- UDI driver for the Arm PrimeCell Advanced Audio
 * Codec Interface (PL041) and its primary AC'97 codec, a udi_x_audio provider
 * with one playback endpoint. See PROVENANCE.md. One region, strict C90.
 *
 * Playback uses channel 1. There is no DMA: the CPU writes stereo frames into
 * a FIFO ("compact mode", a 32-bit word is a frame), and an interrupt asks for
 * more when it is half empty. The preprocessing list masks the interrupt, as
 * only new data would clear it. The fill list enables it again. All register
 * access goes through sio(), one list at a time, and pump() decides which is
 * next.
 *
 * Frames are counted when they enter the FIFO. The flags of the FIFO say how
 * many may still be in it, so the position is up to half a FIFO behind.
 *
 * Some models of this device (QEMU's) let the codec take frames as fast as they
 * are written, in blocks, and hold back what does not fill a block. The
 * driver finds out when it binds: the FIFO is then empty at once. For such a
 * "greedy" codec, underruns that the hardware reports mean nothing, so the
 * clock tells whether a client is late, and silence pushes out the end.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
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

/* ---- registers, 32 bits (ARM DDI 0173B) ---------------------------------- */

/* of channel 1; the other three follow */
#define RXCR		0x00
#define TXCR		0x04
#define  CR_EN		0x00001UL
#define  CR_SLOTS	0x00018UL	/* 3 and 4: left and right */
#define  CR_COMPACT	0x08000UL	/* two samples of 16 bits in a word */
#define  CR_FIFO	0x10000UL
#define  CR_RUN		(CR_FIFO | CR_COMPACT | CR_SLOTS | CR_EN)
#define SR		0x08
#define  SR_TXFE	0x002		/* empty */
#define  SR_TXHE	0x008		/* half empty or more */
#define  SR_TXFF	0x020		/* full */
#define  SR_TXB		0x080		/* something in the FIFO or on the link */
#define  SR_TXU		0x200		/* underrun, sticky */
#define ISR		0x0C
#define IE		0x10
#define  I_TXC		0x01		/* nothing left to send */
#define  I_TX		0x04		/* SR_TXHE */
#define  I_ALL		0x7F
#define CHANNEL		0x14		/* from one to the next */
/* of the interface */
#define SL1RX		0x50
#define SL1TX		0x54		/* register number << 12, SL1_READ */
#define  SL1_READ	0x80000UL
#define SL2RX		0x58
#define SL2TX		0x5C		/* data << 4 */
#define SLFR		0x68
#define  SL_TXB		0x00A		/* slots 1 and 2 */
#define  SL_RXV		0x140
#define SLIEN		0x70
#define INTCLR		0x74
#define  IC_ALL		0x1FFF
#define  IC_TXU		0x20
#define MAINCR		0x78
#define  MAIN_FE	0x01		/* enable; 0 empties the FIFOs */
#define  MAIN_SLOTS	0x78		/* slots 1 and 2, both directions */
#define RESET		0x7C		/* the codec's reset line */
#define DR		0x90
#define PERIPHID	0xFE0		/* 4 registers of 8 bits, then PCELLID */
#define REG_SIZE	0x1000

/* Part 041 by Arm ('A'). The revision does not matter. */
#define PERIPHID_IS	0x00041041UL
#define PERIPHID_MASK	0x000FFFFFUL
#define PCELLID_IS	0xB105F00DUL

/* ---- limits --------------------------------------------------------------- */

#define FRAME		4U		/* bytes: two S16 channels */
#define DEPTH_MIN	8U		/* samples in the FIFO */
#define DEPTH_MAX	2048U
#define PERIOD_MIN	64U		/* frames */
#define PERIOD_MAX	4096U
#define PERIODS_MIN	2U
#define PERIODS_MAX	32U		/* = MAX_REQ: the queue is the ring */
#define STAGE		512U		/* frames on their way to the FIFO */
#define TAIL		1024U		/* silence that pushes out the end */

#define MAX_REQ		32		/* outstanding requests of the client */
#define EVENT_CBS	2		/* interrupts */
#define CLIENT_EVENTS	2
#define SETTLE_MS	100		/* a greedy codec plays 512 frames */
#define POLL_MS		15		/* waiting for the codec ... */
#define POLL_TRIES	100
#define TICK_MS		11		/* looks after a running stream; QEMU's
					 * interrupts come every 10 ms */
#define TICK_POLL_MS	3		/* without interrupts */
#define QUIET_TICKS	5		/* so many without one */
#define HANG_MS		2000		/* without progress */

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory, then STAGE frames */
#define M_BEFORE	0		/* out: SR before ... */
#define M_AFTER		1		/* ... and after the list did its work */
#define M_LEFT		2		/* in, out: frames to write */
#define M_PTR		3		/* in: offset of the first one here */
#define M_FULL		4		/* frames that fit when the FIFO is empty, */
#define M_HALF		5		/* ... and half empty */
#define M_REG		6		/* codec */
#define M_VAL		7
#define M_DEPTH		8		/* out */
#define M_ID		9		/* out: PERIPHID, PCELLID */
#define M_OFF		11		/* in */
#define M_DATA		12

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (udi_ubit16_t)(v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ANDR(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define ADDR(r, s)	{ UDI_PIO_ADD + (r), B4, (s) }
#define SUBR(r, s)	{ UDI_PIO_SUB + (r), B4, (s) }
#define ORR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define SKIPNNEG(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NNEG }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word, word <- register */
#define LD(r, w)	IMM(R7, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R7, B4, (r) }
#define ST(w, r)	IMM(R7, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R7, B4, (r) }
/* device register <- constant */
#define SET(reg, v)	IMM(R0, v), OUT(R0, reg)
/* TXCR <- constant with bit 16. Writes that follow within 4 clocks of the link
 * are ignored. */
#define SET_TXCR(v)	IMM(R0, (v) >> 16), SHL(R0, 16), IMM(R1, (v) & 0xFFFFUL), \
			ORR(R0, R1), OUT(R0, TXCR), DELAY(1)
/* Off and on. This is the only way to stop channel 1 while it has data: TXCR
 * must not change then. The delays are for a few clocks of the link, and
 * for two frames until the codec has seen it. */
#define RESTART		SET(MAINCR, MAIN_SLOTS), IN(R0, MAINCR), DELAY(2), \
			SET(TXCR, 0), SET(MAINCR, MAIN_SLOTS | MAIN_FE), \
			IN(R0, MAINCR), DELAY(42), SET(INTCLR, IC_ALL)
#define CHANNEL_OFF(n)	SET((n) * CHANNEL + IE, 0), SET((n) * CHANNEL + RXCR, 0), \
			SET((n) * CHANNEL + TXCR, 0)
#define ID(n)		IN(R0, PERIPHID + 4 * (n)), ANDI(R0, 0xFF), ORR(R1, R0)
#define FOUR_IDS(n, w)	IMM(R1, 0), ID((n) + 3), SHL(R1, 8), ID((n) + 2), \
			SHL(R1, 8), ID((n) + 1), SHL(R1, 8), ID(n), ST(w, R1)
/* Until the bits of SLFR are 0: eight frames. Falls through if they stay. */
#define WAIT_SENT(loop, done) \
	IMM(R3, 17), \
	LABEL(loop), \
	IN(R0, SLFR), ANDI(R0, SL_TXB), SKIPNZ(R0), BR(done), \
	DELAY(10), ADDI(R3, MINUS(1)), SKIPZ(R3), BR(loop)

#define L_IDENTIFY	0
#define L_RESET		1	/* everything, with the codec */
#define L_PROBE		2	/* the FIFO; result 1: it never gets full */
#define L_READ		3	/* codec; result 1: no answer */
#define L_WRITE		4
#define L_START		5
#define L_FILL		6
#define L_HALT		7	/* with M_OFF: for good */

static udi_pio_trans_t reg_list[] = {
	/* L_IDENTIFY, the start of the list */
	FOUR_IDS(0, M_ID),
	FOUR_IDS(4, M_ID + 1),
	ENDI(0),

	LABEL(L_RESET),
	SET(MAINCR, 0), SET(SLIEN, 0),
	CHANNEL_OFF(0), CHANNEL_OFF(1), CHANNEL_OFF(2), CHANNEL_OFF(3),
	SET(RESET, 0), DELAY(2), SET(RESET, 1), DELAY(50),
	RESTART,
	ENDI(0),

	/* Count what fits, as the depth differs and nothing tells it reliably.
	 * The channel has no slots yet, so nothing leaves. */
	LABEL(L_PROBE),
	IN(R0, SR), ST(M_BEFORE, R0),
	RESTART,
	SET_TXCR(CR_FIFO | CR_EN),
	IMM(R2, 0), IMM(R3, DEPTH_MAX + 1),
	LABEL(10),
	IN(R0, SR), ANDI(R0, SR_TXFF), SKIPZ(R0), BR(11),
	IMM(R0, 0), OUT(R0, DR), ADDI(R2, 1),
	ADDI(R3, MINUS(1)), SKIPZ(R3), BR(10),
	RESTART,
	ENDI(1),
	LABEL(11),
	ST(M_DEPTH, R2),
	RESTART,
	/* Now half as much, silence, with slots. Is it still there? What is
	 * stays for the next look, see bring(). */
	SET_TXCR(CR_RUN),
	SHR(R2, 2), IMM(R0, 0),
	LABEL(12),
	OUT(R0, DR), ADDI(R2, MINUS(1)), SKIPZ(R2), BR(12),
	IN(R0, SR), ST(M_AFTER, R0),
	ENDI(0),

	LABEL(L_READ),
	/* an old answer may still be there */
	IN(R0, SL2RX), IN(R0, SL1RX),
	LD(R4, M_REG), MOV(R0, R4), SHL(R0, 12),
	IMM(R1, SL1_READ >> 16), SHL(R1, 16), ORR(R0, R1), OUT(R0, SL1TX),
	DELAY(21),
	WAIT_SENT(20, 21),
	ENDI(1),
	LABEL(21),
	IMM(R3, 17),
	LABEL(22),
	IN(R0, SLFR), ANDI(R0, SL_RXV), ADDI(R0, MINUS(SL_RXV)), SKIPZ(R0), BR(23),
	/* The address comes back, above bits that ask for samples. */
	IN(R1, SL1RX), IN(R2, SL2RX),
	SHR(R1, 12), ANDI(R1, 0x7F), SUBR(R1, R4), SKIPNZ(R1), BR(24),
	LABEL(23),
	DELAY(10), ADDI(R3, MINUS(1)), SKIPZ(R3), BR(22),
	ENDI(1),
	LABEL(24),
	SHR(R2, 4), ANDI(R2, 0xFFFF), ST(M_VAL, R2),
	ENDI(0),

	LABEL(L_WRITE),			/* slot 1 sends both */
	LD(R0, M_VAL), SHL(R0, 4), OUT(R0, SL2TX),
	LD(R0, M_REG), SHL(R0, 12), OUT(R0, SL1TX),
	DELAY(21),
	WAIT_SENT(30, 31),
	ENDI(1),
	LABEL(31),
	ENDI(0),

	LABEL(L_START),
	RESTART,
	SET_TXCR(CR_RUN),
	ENDI(0),

	/* Write until the FIFO is more than half full or no frame is left. */
	LABEL(L_FILL),
	IN(R0, SR), ST(M_BEFORE, R0),
	LD(R3, M_LEFT), LD(R4, M_PTR),
	LABEL(40),
	SKIPNZ(R3), BR(42),
	IN(R0, SR),
	MOV(R1, R0), ANDI(R1, SR_TXHE), SKIPNZ(R1), BR(42),
	LD(R2, M_FULL),
	ANDI(R0, SR_TXFE), SKIPZ(R0), BR(41),
	LD(R2, M_HALF),
	LABEL(41),
	MOV(R1, R3), SUBR(R1, R2), SKIPNNEG(R1), MOV(R2, R3),
	IMM(R5, DR),
	{ UDI_PIO_REP_OUT_IND, B4, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R4, 1, R5, 0, R2) },
	SUBR(R3, R2), SHL(R2, 2), ADDR(R4, R2), BR(40),
	LABEL(42),
	ST(M_LEFT, R3),
	SET(INTCLR, IC_TXU),
	IN(R0, SR), ST(M_AFTER, R0),
	/* Which interrupt comes next: half empty, all sent, or none? */
	IMM(R1, I_TX),
	MOV(R2, R0), ANDI(R2, SR_TXHE), SKIPNZ(R2), BR(43),
	IMM(R1, I_TXC),
	ANDI(R0, SR_TXFE | SR_TXB), ADDI(R0, MINUS(SR_TXFE)), SKIPZ(R0), BR(43),
	IMM(R1, 0),
	LABEL(43),
	OUT(R1, IE),
	ENDI(0),

	LABEL(L_HALT),
	SET(IE, 0),
	IN(R0, SR), ST(M_AFTER, R0),
	RESTART,
	LD(R0, M_OFF), SKIPNZ(R0), ENDI(0),
	SET(MAINCR, 0), IN(R0, MAINCR),
	ENDI(0)
};

/* Interrupt preprocessing: is it one of channel 1, and enabled? Then mask it.
 * The status is raw in some versions. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	/* With no control block left the event is lost. The timer finds out. */
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, ISR), IN(R1, IE), ANDR(R0, R1), ANDI(R0, I_ALL), SKIPNZ(R0), BR(9),
	IMM(R1, 0), OUT(R1, IE),
	IN(R1, IE),			/* it has arrived */
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))
#define ATTRIBUTES	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

/* ---- state ----------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* Frames are counted from START in 32 bits, except for the position. */
typedef struct {
	udi_boolean_t	open, running;
	udi_boolean_t	failed, drained;	/* reasons to halt it */
	udi_ubit32_t	rate, frames;	/* frames of a period */

	udi_x_audio_data_cb_t *q[MAX_REQ];
	udi_ubit32_t	end[MAX_REQ];	/* its last frame */
	udi_ubit8_t	q_head, q_n;
	udi_ubit8_t	loaded;		/* so many were staged in full, */
	udi_ubit32_t	part;		/* and these frames of the next */
	udi_boolean_t	ended;		/* the last data was marked DF_LAST */
	udi_boolean_t	discont;	/* a gap before the next data */
	udi_x_audio_stream_cb_t *draining;

	udi_ubit32_t	staged;		/* frames in the stage buffer */
	udi_ubit32_t	total;		/* ever staged */
	udi_ubit32_t	had;		/* frames that the fill list was given */
	udi_ubit32_t	silence;	/* frames of it to stage first */
	udi_boolean_t	silent;		/* the client is late */
	udi_boolean_t	tail;		/* the silence is the tail; the data */
	udi_ubit32_t	data_end;	/* ... ended here */
	udi_boolean_t	fresh;		/* nothing was written since START */
	udi_boolean_t	plenty;		/* frames were waiting for the FIFO */
	udi_ubit32_t	burst;		/* frames written since the last tick */
	udi_boolean_t	follows;	/* the next frames follow others at once */

	udi_timestamp_t	since;		/* greedy: from here on it can play */
	udi_ubit32_t	due;		/* so many frames */

	udi_ubit32_t	pos_hi, pos_lo;	/* frames that have left the FIFO */
	udi_ubit32_t	xruns;
	udi_ubit32_t	mark, still;	/* the last tick's view, ms without change */

	/* events that wait for a control block */
	udi_boolean_t	ev_error;
	udi_ubit8_t	ev_xruns;
	udi_ubit32_t	ev_frames;
} stream_t;

enum { SIO_NONE, SIO_BRING, SIO_CODEC, SIO_START, SIO_FILL, SIO_HALT, SIO_OFF };
enum { CH_NONE, CH_BOUND, CH_UNBINDING };

struct rdata;
typedef void codec_done_t(struct rdata *rd, udi_boolean_t ok, udi_ubit16_t val);

typedef struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*sio_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the interrupt is attached */
	udi_ubit32_t	*m;		/* memory of the list */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;

	int		step, tries;	/* bringing it up */
	udi_boolean_t	live;		/* the interface may be enabled */
	udi_boolean_t	up, leaving;
	ac97_codec_t	ac97;
	udi_ubit32_t	depth;		/* of the FIFO, in frames */
	udi_boolean_t	greedy;		/* see the top */
	udi_ubit8_t	emptied;	/* looks in a row, see probed() */

	int		sio;
	udi_boolean_t	pumping, again;
	udi_boolean_t	look;		/* the FIFO may have room */
	udi_boolean_t	timer_on, ticked;
	udi_ubit32_t	tick;		/* ms, the last one */
	udi_boolean_t	irq_seen;	/* since the last tick */
	udi_boolean_t	no_irq;		/* reported */
	udi_ubit8_t	quiet;		/* ticks with progress, but no interrupt */
	udi_ubit32_t	n_intr;
	int		codec_how;
	codec_done_t	*codec_done;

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
static void bring(rdata_t *rd, udi_boolean_t ok);
static void teardown(rdata_t *rd);

/* ---- events ---------------------------------------------------------------- */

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

/* frames: of silence, 0 if nobody knows */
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

/* ---- answers --------------------------------------------------------------- */

/* A buffer that was played has its end as the position. */
static void
data_ack(stream_t *st, udi_x_audio_data_cb_t *cb, udi_status_t status,
	 udi_ubit32_t frames, udi_ubit32_t end)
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
		cb->pos_lo = end;
		cb->pos_hi = st->pos_hi - (st->pos_lo < end);
	}
	udi_x_audio_data_ack(cb, status);
}

static void
stream_ack(rdata_t *rd, stream_t *st, udi_x_audio_stream_cb_t *cb, udi_status_t status)
{
	cb->pos_hi = cb->pos_lo = cb->xruns = 0;
	cb->transfer_frames = 0;
	if (st != NULL) {
		cb->pos_lo = st->pos_lo;
		cb->pos_hi = st->pos_hi;
		cb->xruns = st->xruns;
		cb->transfer_frames = rd->depth;
	}
	cb->pos_time.sec = cb->pos_time.nsec = 0;
	cb->start_time.sec = cb->start_time.nsec = 0;
	cb->hw_delay = 0;		/* unknown */
	cb->ring_region = UDI_X_REGION_NONE;
	cb->ring_bytes = cb->pos_region_off = 0;
	udi_x_audio_stream_ack(cb, status);
}

static void
drain_end(rdata_t *rd, stream_t *st, udi_status_t status)
{
	udi_x_audio_stream_cb_t *cb = st->draining;

	st->draining = NULL;
	st->drained = FALSE;
	if (cb != NULL)
		stream_ack(rd, st, cb, status);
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
	st->part = 0;
	st->ended = st->discont = FALSE;
	while (st->q_n > 0)
		data_ack(st, data_pop(st), status, 0, st->pos_lo);
}

/* The position is n. Buffers that end there or before go back. */
static void
played(stream_t *st, udi_ubit32_t n)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit32_t end;

	if (n < st->pos_lo)
		st->pos_hi++;
	st->pos_lo = n;
	while (st->loaded > 0) {
		end = st->end[st->q_head];
		if (((n - end) & 0xFFFFFFFFUL) >= 0x80000000UL)
			break;
		st->loaded--;
		cb = data_pop(st);
		data_ack(st, cb, UDI_OK, (udi_ubit32_t)
			 (cb->buf != NULL ? cb->buf->buf_size / FRAME : 0), end);
	}
}

/* ---- frames ---------------------------------------------------------------- */

/* Frames that a greedy codec could have played since then. */
static udi_ubit32_t
elapsed(stream_t *st)
{
	udi_time_t t = udi_time_since(st->since);

	if (t.seconds > 3600)
		return 0xFFFFFFFFUL;
	return t.seconds * st->rate + t.nanoseconds / 100000UL * st->rate / 10000;
}

/* How many frames it has ahead of the clock. */
static udi_ubit32_t
ahead(stream_t *st)
{
	udi_ubit32_t e = elapsed(st);

	return e < st->due ? st->due - e : 0;
}

static void
wrote(stream_t *st, udi_ubit32_t n)
{
	/* It starts anew after a pause, and now and then for the numbers. */
	if (elapsed(st) >= st->due || st->due > 0x400000UL) {
		st->due = ahead(st);
		st->since = udi_time_current();
	}
	st->due += n;
}

static udi_boolean_t
has_frames(stream_t *st)
{
	return st->silence > 0 || st->loaded < st->q_n || st->silent;
}

/* Fill the stage buffer. A word is a frame, left in its low half. */
static void
stage(rdata_t *rd, stream_t *st)
{
	udi_ubit32_t *w = rd->m + M_DATA, n = 0, k, have, i;
	udi_ubit8_t *p;
	udi_x_audio_data_cb_t *cb;
	unsigned at;

	while (n < STAGE) {
		if (st->silence > 0) {
			k = st->silence < STAGE - n ? st->silence : STAGE - n;
			udi_memset(w + n, 0, k * FRAME);
			st->silence -= k;
		} else if (st->loaded < st->q_n) {
			at = (unsigned)(st->q_head + st->loaded) % MAX_REQ;
			cb = st->q[at];
			if (st->tail)
				st->discont = TRUE;	/* and in the position */
			st->silent = st->tail = FALSE;
			k = st->frames - st->part;
			if (k > STAGE - n)
				k = STAGE - n;
			/* the last one may be short, or empty */
			have = cb->buf != NULL ? (udi_ubit32_t)(cb->buf->buf_size / FRAME) : 0;
			have = have > st->part ? have - st->part : 0;
			if (have > k)
				have = k;
			udi_memset(w + n, 0, k * FRAME);
			p = (udi_ubit8_t *)(w + n);
			if (have > 0)
				udi_buf_read(cb->buf, st->part * FRAME, have * FRAME, p);
			for (i = 0; i < have; i++, p += 4)
				w[n + i] = p[0] | (udi_ubit32_t)p[1] << 8 |
					   (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
			st->part += k;
			if (st->part == st->frames) {
				st->part = 0;
				st->loaded++;
				st->end[at] = (st->total + k) & 0xFFFFFFFFUL;
				st->ended = (cb->flags & UDI_X_AUDIO_DF_LAST) != 0;
			}
		} else if (st->silent) {
			st->silence = st->frames;
			xrun(rd, st, st->frames);
			continue;
		} else
			break;
		n += k;
		st->total = (st->total + k) & 0xFFFFFFFFUL;
	}
	st->staged = n;
	rd->m[M_LEFT] = n;
}

/* The frames that have left the FIFO, by what its flags say. */
static udi_ubit32_t
gone(rdata_t *rd, stream_t *st, udi_ubit32_t sr)
{
	udi_ubit32_t n = st->total - rd->m[M_LEFT];
	udi_ubit32_t in = (sr & SR_TXFE) ? 0 : (sr & SR_TXHE) ? rd->depth / 2 : rd->depth;
	udi_ubit32_t most = (n - st->pos_lo) & 0xFFFFFFFFUL;

	return (n - (in < most ? in : most)) & 0xFFFFFFFFUL;
}

/* The fill list has run. */
static void
filled(rdata_t *rd, stream_t *st)
{
	udi_ubit32_t before = rd->m[M_BEFORE], sr = rd->m[M_AFTER];
	udi_ubit32_t left = rd->m[M_LEFT], had = st->had, n;

	if ((sr & (SR_TXFE | SR_TXFF)) == (SR_TXFE | SR_TXFF)) {
		udi_debug_printf("udi_aaci: impossible status %08x\n", (unsigned)sr);
		st->failed = TRUE;
		return;
	}
	if (st->follows && !st->fresh && !rd->greedy && (before & SR_TXU)) {
		/* The driver was late. All before this has been played. */
		played(st, (st->total - had) & 0xFFFFFFFFUL);
		xrun(rd, st, 0);
	}
	st->burst += had - left;
	if (had > left)
		st->fresh = FALSE;
	if (rd->greedy && had > left)
		wrote(st, had - left);
	n = gone(rd, st, sr);
	/* The tail is not part of the position. */
	if (st->tail && (((n - st->data_end) & 0xFFFFFFFFUL) < 0x80000000UL ||
			 (left == 0 && st->silence == 0)))
		n = st->data_end;
	played(st, n);

	st->plenty = left > 0 || has_frames(st);
	if (st->plenty) {
		/* A greedy codec that never has enough gets a quarter second.
		 * Any other takes no more than this between two ticks. If it
		 * does, it is broken, and must not keep the driver busy. */
		if ((sr & SR_TXHE) && (rd->greedy ? ahead(st) <= st->rate / 4 :
				       st->burst <= rd->depth + st->rate / 32))
			rd->look = TRUE;
		return;
	}
	/* Everything is in the FIFO. */
	if (st->draining != NULL || st->ended) {
		if (rd->greedy && !st->tail) {
			st->tail = TRUE;
			st->data_end = st->total;
			st->silence = TAIL;
			rd->look = TRUE;
		} else if (st->draining != NULL &&
			   (rd->greedy ? ahead(st) == 0 :
			    (sr & (SR_TXFE | SR_TXB)) == SR_TXFE))
			st->drained = TRUE;
	} else if (rd->greedy ? ahead(st) == 0 : (sr & SR_TXFE) != 0) {
		played(st, st->total);
		if (st->loaded < st->q_n)
			rd->look = TRUE;	/* it was just in time */
		else
			st->silent = rd->look = TRUE;
	}
}

/* ---- the timer --------------------------------------------------------------- */

static void ticked(udi_cb_t *gcb);

static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	rd->tick = ms;
	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(ticked, rd->timer_gcb, t);
}

/* After a look that a tick asked for: is it still alive? */
static void
watch(rdata_t *rd, stream_t *st)
{
	udi_ubit32_t view = (st->pos_lo + st->total - rd->m[M_LEFT]) & 0xFFFFFFFFUL;

	if (view == st->mark) {
		st->still += rd->tick;
		if (st->q_n == 0 && st->draining == NULL)
			st->still = 0;	/* nothing to do */
		if (st->still >= HANG_MS && !st->failed) {
			udi_debug_printf("udi_aaci: the FIFO stands still\n");
			st->failed = TRUE;
		}
	} else {
		st->still = 0;
		if (rd->irq_seen)
			rd->quiet = 0;
		else if (rd->quiet < QUIET_TICKS && ++rd->quiet == QUIET_TICKS && !rd->no_irq) {
			udi_debug_printf("udi_aaci: no interrupts, polling\n");
			rd->no_irq = TRUE;
		}
	}
	st->mark = view;
	rd->irq_seen = FALSE;
}

/* ---- the registers ----------------------------------------------------------- */

static void sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status,
		     udi_ubit16_t result);

static void
sio(rdata_t *rd, int what, udi_index_t label)
{
	udi_assert(rd->sio == SIO_NONE);
	rd->sio = what;
	udi_pio_trans(sio_done, rd->sio_gcb, rd->regs, label, NULL, rd->m);
}

static void
fill(rdata_t *rd, stream_t *st)
{
	rd->look = FALSE;
	/* also when they have come only now, unless the last were the end */
	st->follows = st->plenty || (st->loaded < st->q_n && !st->ended);
	if (rd->m[M_LEFT] == 0)
		stage(rd, st);
	rd->m[M_PTR] = (M_DATA + st->staged - rd->m[M_LEFT]) * 4;
	st->had = rd->m[M_LEFT];
	sio(rd, SIO_FILL, L_FILL);
}

static void
codec(rdata_t *rd, int how, udi_ubit16_t reg, udi_ubit16_t val, codec_done_t *done)
{
	rd->codec_how = how;
	rd->codec_done = done;
	rd->m[M_REG] = reg;
	rd->m[M_VAL] = val;
	sio(rd, SIO_CODEC, how == AC97_READ ? L_READ : L_WRITE);
}

/* The list has run. */
static void
react(rdata_t *rd, int was, udi_boolean_t ok)
{
	stream_t *st = &rd->st;

	switch (was) {
	case SIO_BRING:
		bring(rd, ok);
		return;
	case SIO_CODEC:
		if (rd->codec_how == AC97_SET && ok) {
			rd->codec_how = AC97_READ;
			sio(rd, SIO_CODEC, L_READ);
			return;
		}
		rd->codec_done(rd, ok, (udi_ubit16_t)(rd->m[M_VAL] & 0xFFFF));
		return;
	case SIO_START:
		st->running = rd->look = TRUE;
		break;
	case SIO_FILL:
		if (!ok) {
			st->failed = TRUE;
			break;
		}
		filled(rd, st);
		if (rd->ticked)
			watch(rd, st);
		rd->ticked = FALSE;
		break;
	case SIO_HALT:
		if (ok && !st->failed && !st->drained && !st->tail)
			played(st, gone(rd, st, rd->m[M_AFTER]));
		st->running = FALSE;
		break;
	default:			/* SIO_OFF */
		break;
	}
	if (st->running && !rd->timer_on)
		start_timer(rd, rd->quiet < QUIET_TICKS ? TICK_MS : TICK_POLL_MS);
}

static void
sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t pumping = rd->pumping;
	int was = rd->sio;

	(void)buf;
	rd->sio = SIO_NONE;
	rd->pumping = TRUE;		/* not from within, see pump() */
	react(rd, was, status == UDI_OK && result == 0);
	rd->pumping = pumping;
	pump(rd);
}

/* An error stopped it. The stream stays open and can start again. */
static void
stream_failed(rdata_t *rd, stream_t *st)
{
	st->failed = FALSE;
	drain_end(rd, st, UDI_STAT_HW_PROBLEM);
	data_abort(st, UDI_STAT_HW_PROBLEM);
	st->ev_error = TRUE;
	ev_flush(rd);
}

/* ---- stream requests ----------------------------------------------------------- */

static void
op_done(rdata_t *rd, stream_t *st, udi_status_t status)
{
	udi_x_audio_stream_cb_t *cb = rd->op;

	rd->op = NULL;
	stream_ack(rd, st, cb, status);
}

/* What was not played to its end is staged again from its start. */
static void
begin(rdata_t *rd, stream_t *st)
{
	st->loaded = 0;
	st->part = 0;
	st->ended = st->discont = st->silent = st->tail = st->plenty = FALSE;
	st->staged = st->total = st->silence = st->had = st->burst = 0;
	st->fresh = TRUE;
	st->due = ahead(st);		/* of what came before */
	st->since = udi_time_current();
	st->pos_hi = st->pos_lo = 0;
	st->still = st->mark = 0;
	rd->m[M_LEFT] = 0;
	rd->irq_seen = rd->ticked = FALSE;
	rd->quiet = 0;
	sio(rd, SIO_START, L_START);
}

static udi_status_t
open_check(rdata_t *rd, udi_x_audio_stream_cb_t *cb)
{
	if (cb->endpoint != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->st.open)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if (!(rd->ac97.rates[AC97_DAC] & ac97_rate_bit(cb->rate)) ||
	    cb->format != UDI_X_AUDIO_FMT_S16 || cb->channels != 2 || cb->flags != 0)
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
	if (st->rate != cb->rate)
		st->due = 0;		/* counts at the old rate */
	st->rate = cb->rate;
	st->frames = cb->period_frames;
	st->pos_hi = st->pos_lo = st->xruns = 0;
	st->failed = st->ev_error = FALSE;
	st->ev_xruns = 0;
	st->ev_frames = 0;
	cb->stream = 0;
	cb->valid_bits = 0;
	op_done(rd, st, UDI_OK);
	pump(rd);
}

/* Stream requests, in order. DRAIN leaves the queue at once, so that STOP,
 * FLUSH or CLOSE can end it. Returns TRUE with an operation started. */
static udi_boolean_t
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
			if ((status = open_check(rd, cb)) != UDI_OK) {
				op_done(rd, NULL, status);
				continue;
			}
			/* QEMU's codec stands still for good if its rate changes
			 * while it has frames that wait. */
			if (rd->greedy && cb->rate != st->rate && st->rate != 0 &&
			    elapsed(st) < st->due + st->rate / 20) {
				if (!rd->timer_on)
					start_timer(rd, TICK_MS);
				return TRUE;
			}
			if (rd->ac97.vra)
				codec(rd, AC97_SET, AC97_DAC_RATE, (udi_ubit16_t)cb->rate,
				      opened);
			else
				opened(rd, TRUE, (udi_ubit16_t)cb->rate);
			return TRUE;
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
			if (rd->op_step == 0 && st->running) {
				op_done(rd, st, UDI_STAT_INVALID_STATE);
				continue;
			}
			if (rd->op_step == 0) {
				rd->op_step = 1;
				begin(rd, st);
				return TRUE;
			}
			op_done(rd, st, UDI_OK);
			continue;
		case UDI_X_AUDIO_ST_POSITION:
			if (rd->op_step == 0 && st->running) {
				rd->op_step = 1;
				fill(rd, st);
				return TRUE;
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
			st->silent = FALSE;	/* no more of it */
			rd->op = NULL;
			fill(rd, st);
			return TRUE;
		case UDI_X_AUDIO_ST_STOP:
			if (rd->op_step == 0 && !st->running) {
				op_done(rd, st, UDI_STAT_INVALID_STATE);
				continue;
			}
			rd->op_step = 1;
			if (st->running) {
				sio(rd, SIO_HALT, L_HALT);
				return TRUE;
			}
			st->loaded = 0;		/* see begin() */
			drain_end(rd, st, UDI_STAT_ABORTED);
			op_done(rd, st, UDI_OK);
			continue;
		default:			/* FLUSH, CLOSE */
			if (st->running) {
				sio(rd, SIO_HALT, L_HALT);
				return TRUE;
			}
			drain_end(rd, st, UDI_STAT_ABORTED);
			data_abort(st, UDI_STAT_ABORTED);
			if (cb->op == UDI_X_AUDIO_ST_CLOSE)
				st->open = FALSE;
			else
				st->pos_hi = st->pos_lo = 0;
			op_done(rd, st, UDI_OK);
			continue;
		}
	}
	return FALSE;
}

/* ---- controls ------------------------------------------------------------------ */

/* A GET or SET is through: the register's content is the answer. */
static void
ctl_done(rdata_t *rd, udi_boolean_t ok, udi_ubit16_t val)
{
	udi_x_audio_control_cb_t *cb = rd->ctl;

	rd->ctl = NULL;
	if (ok)
		ac97_control_store(&rd->ac97, cb, val);
	udi_x_audio_control_ack(cb, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
	pump(rd);
}

static udi_x_audio_control_cb_t *
ctl_pop(rdata_t *rd)
{
	udi_x_audio_control_cb_t *cb = rd->ctl_q[rd->ctl_head];

	rd->ctl_head = (udi_ubit8_t)((rd->ctl_head + 1) % MAX_REQ);
	rd->ctl_n--;
	return cb;
}

static void
ctl_run(rdata_t *rd)
{
	udi_x_audio_control_cb_t *cb = ctl_pop(rd);

	rd->ctl = cb;
	if (cb->op == UDI_X_AUDIO_CTL_GET)
		codec(rd, AC97_READ, ac97_control_reg(cb->id), 0, ctl_done);
	else
		codec(rd, AC97_SET, ac97_control_reg(cb->id),
		      ac97_control_new(&rd->ac97, cb), ctl_done);
}

/* ---- what comes next ------------------------------------------------------------ */

/* The client leaves: all it still has here goes back, then its unbind cb. */
static void
leave(rdata_t *rd)
{
	udi_x_audio_bind_cb_t *cb = rd->child_cb;

	if (rd->op != NULL)
		op_done(rd, NULL, UDI_STAT_TERMINATED);
	while (rd->op_n > 0) {
		rd->op = rd->op_q[rd->op_head];
		rd->op_head = (udi_ubit8_t)((rd->op_head + 1) % MAX_REQ);
		rd->op_n--;
		op_done(rd, NULL, UDI_STAT_TERMINATED);
	}
	while (rd->ctl_n > 0)
		udi_x_audio_control_ack(ctl_pop(rd), UDI_STAT_TERMINATED);
	drain_end(rd, &rd->st, UDI_STAT_TERMINATED);
	data_abort(&rd->st, UDI_STAT_TERMINATED);
	rd->st.open = rd->st.failed = FALSE;
	if (cb == NULL || rd->ev_n < CLIENT_EVENTS)
		return;			/* until event_res */
	while (rd->ev_n > 0)
		udi_cb_free(UDI_GCB(rd->ev[--rd->ev_n]));
	rd->child = CH_NONE;
	rd->child_cb = NULL;
	udi_x_audio_unbind_ack(cb);
}

static void
next(rdata_t *rd)
{
	stream_t *st = &rd->st;

	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (!rd->up)
		return;
	if (st->running && (st->failed || st->drained || rd->child == CH_UNBINDING)) {
		sio(rd, SIO_HALT, L_HALT);
		return;
	}
	if (st->running && rd->look) {
		fill(rd, st);
		return;
	}
	if (!st->running && st->failed)
		stream_failed(rd, st);
	if (!st->running && st->drained)
		drain_end(rd, st, UDI_OK);
	if (rd->child == CH_UNBINDING)
		leave(rd);
	else if (!op_run(rd) && rd->sio == SIO_NONE && rd->ctl_n > 0)
		ctl_run(rd);
}

/* Something has changed: start what comes next. A list may complete before
 * udi_pio_trans() returns, and a client may answer an ack with a request, both
 * in the middle of something. So this is a loop and not a recursion. */
static void
pump(rdata_t *rd)
{
	rd->again = TRUE;
	if (rd->pumping)
		return;
	rd->pumping = TRUE;
	while (rd->again && rd->sio == SIO_NONE) {
		rd->again = FALSE;
		next(rd);
	}
	rd->pumping = FALSE;
}

/* ---- bringing it up --------------------------------------------------------------- */

enum { B_IDENTIFY, B_RESET, B_WAKE, B_PROBE, B_SETTLE, B_CODEC };

static void bind_interrupt(rdata_t *rd);

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_aaci: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* ticked() goes on, in the same step */
static void
bring_later(rdata_t *rd, const char *why)
{
	if (++rd->tries > POLL_TRIES)
		bind_fail(rd, why, UDI_STAT_CANNOT_BIND);
	else
		start_timer(rd, POLL_MS);
}

static void
bring_codec(rdata_t *rd, udi_boolean_t ok, udi_ubit16_t val)
{
	/* after its reset, it may not answer for a while */
	if (!ok && rd->ac97.reg != AC97_POWER) {
		bind_fail(rd, "the codec does not answer", UDI_STAT_CANNOT_BIND);
		return;
	}
	switch (ac97_bring(&rd->ac97, ok ? val : 0)) {
	case AC97_ACCESS:
		codec(rd, rd->ac97.how, rd->ac97.reg, rd->ac97.val, bring_codec);
		return;
	case AC97_AGAIN:
		bring_later(rd, "the codec does not get ready");
		return;
	case AC97_ABSENT:
		bind_fail(rd, "no codec", UDI_STAT_CANNOT_BIND);
		return;
	default:
		udi_debug_printf("udi_aaci: codec %08x, rates %x, %d volume steps, FIFO of %u"
				 " frames%s\n", (unsigned)rd->ac97.id,
				 (unsigned)rd->ac97.rates[AC97_DAC], (int)rd->ac97.master_max,
				 (unsigned)rd->depth, rd->greedy ? ", greedy" : "");
		bind_interrupt(rd);
	}
}

/* The link needs the codec's clock. */
static void
woken(rdata_t *rd, udi_boolean_t ok, udi_ubit16_t val)
{
	if (!ok || (val & AC97_POWER_READY) != AC97_POWER_READY) {
		bring_later(rd, "the codec does not wake up");
		return;
	}
	rd->step = B_PROBE;
	rd->tries = 0;
	sio(rd, SIO_BRING, L_PROBE);
}

static void
probed(rdata_t *rd)
{
	udi_ubit32_t *m = rd->m, depth = m[M_DEPTH];

	if (depth < DEPTH_MIN || depth % 4 != 0) {
		bind_fail(rd, "the FIFO has an odd size", UDI_STAT_CANNOT_BIND);
		return;
	}
	/* A codec that is greedy but full, from an earlier use, takes nothing
	 * for a while. Others empty the FIFO before the next look. So does a
	 * greedy one, but it is not full again twice in a row. */
	rd->greedy = (m[M_AFTER] & SR_TXFE) != 0;
	rd->emptied = rd->tries > 0 && (m[M_BEFORE] & SR_TXFE) ?
		      (udi_ubit8_t)(rd->emptied + 1) : 0;
	if (!rd->greedy && rd->emptied < 2) {
		bring_later(rd, "the FIFO does not empty");
		return;
	}
	/* One less than half and all of it. QEMU loses the last frame that
	 * should fit. */
	rd->depth = depth / 2;
	m[M_FULL] = depth / 2 - 1;
	m[M_HALF] = depth / 4 - 1;
	rd->tries = 0;
	if (rd->greedy) {		/* see op_run(), on the rate */
		rd->step = B_SETTLE;
		start_timer(rd, SETTLE_MS);
	} else {
		rd->step = B_CODEC;
		bring_codec(rd, TRUE, 0);
	}
}

/* A list has run. */
static void
bring(rdata_t *rd, udi_boolean_t ok)
{
	udi_ubit32_t *m = rd->m;

	switch (rd->step) {
	case B_IDENTIFY:
		if (!ok || (m[M_ID] & PERIPHID_MASK) != PERIPHID_IS || m[M_ID + 1] != PCELLID_IS) {
			udi_debug_printf("udi_aaci: identification %08x, %08x\n",
					 (unsigned)m[M_ID], (unsigned)m[M_ID + 1]);
			bind_fail(rd, "not a PL041", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->step = B_RESET;
		rd->live = TRUE;
		sio(rd, SIO_BRING, L_RESET);
		return;
	case B_RESET:
		rd->step = B_WAKE;
		rd->ac97.converters = 1;
		codec(rd, AC97_READ, AC97_POWER, 0, woken);
		return;
	default:			/* B_PROBE */
		if (ok)
			probed(rd);
		else
			bind_fail(rd, "the FIFO is never full", UDI_STAT_CANNOT_BIND);
	}
}

static void
ticked(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	if (rd->up) {
		rd->ticked = rd->look = rd->st.running;
		rd->st.burst = 0;
		pump(rd);
		return;
	}
	switch (rd->step) {
	case B_WAKE:
		codec(rd, AC97_READ, AC97_POWER, 0, woken);
		return;
	case B_PROBE:
		sio(rd, SIO_BRING, L_PROBE);
		return;
	case B_SETTLE:
		rd->step = B_CODEC;
		bring_codec(rd, TRUE, 0);
		return;
	default:
		codec(rd, rd->ac97.how, rd->ac97.reg, rd->ac97.val, bring_codec);
	}
}

/* ---- interrupts --------------------------------------------------------------------- */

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

/* ---- bind, in the order of the functions ----------------------------------------------- */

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
mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	rd->step = B_IDENTIFY;
	sio(rd, SIO_BRING, L_IDENTIFY);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->m = mem;
	udi_pio_map(mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list), ATTRIBUTES, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->sio_gcb == NULL) {
		rd->sio_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->timer_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, (M_DATA + STAGE) * 4, UDI_MEM_MOVABLE);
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

/* ... the device is brought up, then: */

static void
got_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = EVENT_CBS;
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
bind_interrupt(rdata_t *rd)
{
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REG_SIZE, intr_list, NELEM(intr_list),
		    ATTRIBUTES, 0, 0);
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

/* The child has gone, so the stream is closed. Once more after the interface is
 * off. */
static void
teardown(rdata_t *rd)
{
	if (rd->leaving)
		return;
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
	rd->up = FALSE;
	if (rd->live) {
		rd->live = FALSE;
		rd->m[M_OFF] = 1;
		sio(rd, SIO_OFF, L_HALT);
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

	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->m != NULL)
		udi_mem_free(rd->m);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->sio_gcb != NULL)
		udi_cb_free(rd->sio_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_aaci: unbound after %u interrupts\n",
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
	cb->channels_min = cb->channels_max = 2;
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
	cb->period_align = FRAME;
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
	pump(rd);
}

static void
stream_req(udi_x_audio_stream_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));

	if (rd->child != CH_BOUND || rd->op_n == MAX_REQ) {
		stream_ack(rd, NULL, cb, rd->child != CH_BOUND ? UDI_STAT_TERMINATED :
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
		full = st->frames * FRAME;
		if ((cb->flags & UDI_X_AUDIO_DF_LAST) ?
		    len > full || len % FRAME != 0 : len != full)
			status = UDI_STAT_NOT_UNDERSTOOD;
	}
	if (status == UDI_OK && st->q_n == MAX_REQ)
		status = UDI_STAT_BUSY;
	if (status != UDI_OK) {
		data_ack(NULL, cb, status, 0, 0);
		return;
	}
	st->q[(st->q_head + st->q_n) % MAX_REQ] = cb;
	st->q_n++;
	if (st->running) {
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
