/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ac97/ac97.c -- UDI driver for the AC'97 controller of Intel's
 * 82801AA (ICH) and its primary codec, a udi_x_audio provider with one
 * playback and one capture endpoint. See PROVENANCE.md. One region, strict
 * C90.
 *
 * Two register blocks: the codec's mixer (BAR 0), which is reached over a
 * slow serial link and guarded by a semaphore, and the bus master (BAR 1).
 * Each has its own state machine with its own control block:
 *   codec_*  one codec access at a time: semaphore, access, status;
 *   sio_*    one bus master list at a time. pump() decides which is next.
 *
 * Streams. An engine walks a ring of 32 descriptors and stops after the
 * "last valid" one. The driver keeps `periods' descriptors valid from the
 * current one on and moves the last valid index as periods complete, so the
 * engine runs on over silence when a client is late, but never plays or
 * overwrites a period that the driver has not dealt with yet. If the driver
 * itself is late, the engine halts and the new index starts it again.
 * The client's frames are copied to and from the periods.
 *
 * Interrupts are level triggered and cleared in the preprocessing list. A
 * timer looks at the engines too, twice per ring. It keeps streams going
 * without interrupts and notices an engine that makes no progress.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_AUDIO_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_audio.h>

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

/* ---- bus master registers (BAR 1) --------------------------------------- */

#define PI		0x00	/* PCM in */
#define PO		0x10	/* PCM out */
#define MC		0x20	/* microphone in, unused */
/* of each engine */
#define X_BDBAR		0x00
#define X_CIV		0x04	/* current index; with LVI and SR in one word */
#define X_LVI		0x05
#define X_SR		0x06
#define  SR_DCH		0x01	/* halted */
#define  SR_FIFOE	0x10
#define  SR_CLEAR	0x1C	/* the write-1-to-clear bits */
#define X_PICB		0x08	/* samples left; with PIV and CR in one word */
#define X_CR		0x0B
#define  CR_RUN		0x01
#define  CR_RESET	0x02
#define  CR_FEIE	0x08
#define  CR_IOCE	0x10
#define GLOB_CNT	0x2C
#define  CNT_LINK	0x02	/* AC-link out of cold reset */
#define GLOB_STA	0x30
#define  STA_ENGINES	0xE0	/* interrupts of PI, PO and MC */
#define  STA_READY	0x100	/* primary codec */
#define  STA_RCS	0x8000	/* a codec read timed out */
#define CAS		0x34	/* codec semaphore: reading 0 takes it */
#define BM_SIZE		0x40

/* ---- codec registers (BAR 0), all 16 bits ------------------------------- */

#define C_RESET		0x00
#define C_MASTER	0x02
#define C_PCM_OUT	0x18
#define C_REC_SELECT	0x1A
#define C_REC_GAIN	0x1C
#define  MUTE		0x8000
#define C_POWER		0x26
#define  POWER_READY	0x000F	/* ADC, DAC, mixer, reference */
#define C_EXT_ID	0x28
#define C_EXT_CTL	0x2A
#define  EXT_VRA	0x0001	/* variable rate audio */
#define C_DAC_RATE	0x2C
#define C_ADC_RATE	0x32
#define C_VENDOR1	0x7C
#define C_VENDOR2	0x7E
#define MIX_SIZE	0x80

/* ---- limits ------------------------------------------------------------- */

#define RING		32U		/* descriptors of an engine */
#define FRAME		4U		/* bytes: two S16 channels */
#define PAGE		4096U
#define PERIODS_MIN	2U
#define PERIODS_MAX	16U
#define PERIOD_MIN	64U		/* frames */
#define PERIOD_MAX	(PAGE / FRAME)
#define DMA_SIZE	(PAGE * (1 + PERIODS_MAX))	/* descriptors, periods */
#define BD_IOC		0x80000000UL

#define MAX_REQ		32		/* outstanding requests of the client */
#define EVENT_CBS	2		/* interrupts */
#define CLIENT_EVENTS	2
#define POLL_MS		10		/* waiting for the codec ... */
#define POLL_TRIES	100
#define HANG_MS		2000		/* an engine without progress */
#define TICK_MIN	10
#define TICK_MAX	250

/* ---- PIO ---------------------------------------------------------------- */

/* words of the bus master's trans memory */
#define M_BASE		0		/* in: PI, PO or MC */
#define M_BDBAR		1
#define M_LVI		2
#define M_SNAP		3		/* out: PI, then PO: CIV, PICB, CIV */
#define M_STA		9		/* out: GLOB_STA */
#define M_WORDS		10
/* of the codec's */
#define N_REG		0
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
#define R5	UDI_PIO_R5
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ORR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define IN(w, r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (w), (off) }
#define OUT(w, r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (w), (off) }
#define INI(w, r, ra)	{ UDI_PIO_IN_IND + (r), (w), (ra) }
#define OUTI(w, r, ra)	{ UDI_PIO_OUT_IND + (r), (w), (ra) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word, word <- register */
#define LD(r, w)	IMM(R7, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R7, B4, (r) }
#define ST(w, r)	IMM(R7, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R7, B4, (r) }
/* R4: a register of the engine whose base is in R5 */
#define AT(off)		MOV(R4, R5), ADDI(R4, (off))
#define SNAP(b, w)	IN(B4, R0, (b) + X_CIV), ST((w), R0), \
			IN(B4, R0, (b) + X_PICB), ST((w) + 1, R0), \
			IN(B4, R0, (b) + X_CIV), ST((w) + 2, R0)

#define L_KICK		0	/* clear the status of both engines, then L_SNAP */
#define L_HALT		1	/* stop an engine, read where it was, reset it */
#define L_START		2
#define L_LVI		3
#define L_SNAP		4	/* where both engines are, and GLOB_STA */
#define L_LINK		5
#define L_CAS		6	/* result 1: the semaphore stays taken */
#define L_RCS		7	/* result 1: the last codec read timed out */

static udi_pio_trans_t bm_list[] = {
	/* L_KICK, the start of the list. An engine that has a status already
	 * does not raise QEMU's interrupt line again, once clearing the other
	 * one's has dropped it. */
	IMM(R0, SR_CLEAR), OUT(B2, R0, PI + X_SR), OUT(B2, R0, PO + X_SR),
	LABEL(L_SNAP),
	SNAP(PI, M_SNAP),
	SNAP(PO, M_SNAP + 3),
	IN(B4, R0, GLOB_STA), ST(M_STA, R0),
	ENDI(0),

	LABEL(L_HALT),
	LD(R5, M_BASE),
	AT(X_CR), IMM(R0, 0), OUTI(B1, R0, R4),
	AT(X_SR), IMM(R3, 100),
	LABEL(10),
	INI(B2, R0, R4), ANDI(R0, SR_DCH), SKIPZ(R0), BR(11),
	DELAY(10), ADDI(R3, 0xFFFF), SKIPZ(R3), BR(10),
	ENDI(1),
	LABEL(11),
	AT(X_CIV), INI(B4, R0, R4), ST(M_SNAP, R0), ST(M_SNAP + 2, R0),
	AT(X_PICB), INI(B4, R0, R4), ST(M_SNAP + 1, R0),
	AT(X_CR), IMM(R0, CR_RESET), OUTI(B1, R0, R4),
	IMM(R3, 100),
	LABEL(12),
	INI(B1, R0, R4), ANDI(R0, CR_RESET), SKIPNZ(R0), BR(13),
	DELAY(10), ADDI(R3, 0xFFFF), SKIPZ(R3), BR(12),
	ENDI(1),
	LABEL(13),
	AT(X_SR), IMM(R0, SR_CLEAR), OUTI(B2, R0, R4),
	ENDI(0),

	LABEL(L_START),
	LD(R5, M_BASE),
	AT(X_BDBAR), LD(R0, M_BDBAR), OUTI(B4, R0, R4),
	AT(X_LVI), LD(R0, M_LVI), OUTI(B1, R0, R4),
	AT(X_CR), IMM(R0, CR_RUN | CR_IOCE | CR_FEIE), OUTI(B1, R0, R4),
	ENDI(0),

	LABEL(L_LVI),
	LD(R5, M_BASE),
	AT(X_LVI), LD(R0, M_LVI), OUTI(B1, R0, R4),
	ENDI(0),

	LABEL(L_LINK),
	IMM(R0, CNT_LINK), OUT(B4, R0, GLOB_CNT),
	ENDI(0),

	LABEL(L_CAS),
	IMM(R3, 100),
	LABEL(20),
	IN(B1, R0, CAS), ANDI(R0, 1), SKIPNZ(R0), BR(21),
	DELAY(10), ADDI(R3, 0xFFFF), SKIPZ(R3), BR(20),
	ENDI(1),
	LABEL(21),
	ENDI(0),

	LABEL(L_RCS),
	IN(B4, R0, GLOB_STA), MOV(R1, R0),
	ANDI(R1, STA_RCS), SKIPNZ(R1), BR(22),
	/* clear it, but keep the two bits that a modem driver owns (17:16) */
	SHR(R0, 16), ANDI(R0, 3), SHL(R0, 16), ORI(R0, STA_RCS),
	OUT(B4, R0, GLOB_STA),
	ENDI(1),
	LABEL(22),
	ENDI(0)
};

#define L_READ		1
#define L_WRITE		2

static udi_pio_trans_t mix_list[] = {
	LABEL(L_READ),
	LD(R4, N_REG), IMM(R0, 0), INI(B2, R0, R4), ST(N_VAL, R0),
	ENDI(0),
	LABEL(L_WRITE),
	LD(R4, N_REG), LD(R0, N_VAL), OUTI(B2, R0, R4),
	ENDI(0)
};

/*
 * Interrupt preprocessing: clear the status of every engine. The result has
 * PCM in's bits in its low byte and PCM out's in the high one. The global
 * status is looked at again, because QEMU drops the line when one engine is
 * cleared, even if another one still has something to say.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(B4, R0, GLOB_STA), ANDI(R0, STA_ENGINES),
	SKIPNZ(R0), BR(9),
	IMM(R2, 0), IMM(R3, 4),
	LABEL(10),
	IMM(R1, 0), IN(B2, R1, PI + X_SR), ANDI(R1, SR_CLEAR),
	OUT(B2, R1, PI + X_SR), ORR(R2, R1),
	IMM(R1, 0), IN(B2, R1, PO + X_SR), ANDI(R1, SR_CLEAR),
	OUT(B2, R1, PO + X_SR), SHL(R1, 8), ORR(R2, R1),
	IMM(R1, 0), IN(B2, R1, MC + X_SR), ANDI(R1, SR_CLEAR),
	OUT(B2, R1, MC + X_SR),
	IN(B4, R0, GLOB_STA), ANDI(R0, STA_ENGINES),
	SKIPNZ(R0), BR(11),
	ADDI(R3, 0xFFFF), SKIPZ(R3), BR(10),
	LABEL(11),
	{ UDI_PIO_END, B2, R2 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- what the client sees ----------------------------------------------- */

#define EP_PLAY		0		/* also the index in st[] and stream ID */
#define EP_CAPTURE	1
#define ENDPOINTS	2

/* Terminal 0 is the output. An input's ID is its Record Select code + 1. Left
 * out are the codec's own mixes (5 and 6), which are no connections, and the
 * phone (7). */
#define T_OUT		0
static const udi_ubit16_t terminal_usage[] = {
	UDI_X_AUDIO_TT_LINE, UDI_X_AUDIO_TT_MIC, UDI_X_AUDIO_TT_CD,
	UDI_X_AUDIO_TT_ANALOG, UDI_X_AUDIO_TT_LEGACY, UDI_X_AUDIO_TT_LINE
};
#define TERMINALS	NELEM(terminal_usage)
#define INPUTS		(((1UL << TERMINALS) - 1) & ~1UL)

#define STEP		384		/* 1.5 dB */
enum { CTL_MASTER, CTL_MASTER_MUTE, CTL_PCM, CTL_PCM_MUTE, CTL_GAIN,
       CTL_GAIN_MUTE, CTL_INPUT, CONTROLS };

static const struct {
	udi_ubit8_t	reg, tkind, target;
	udi_ubit16_t	usage;
	/* volumes: field value 0, in dB steps, and the largest field value;
	 * attenuations count down from the first, gains up */
	udi_sbit16_t	first;
	udi_ubit8_t	largest, gain;
} controls[CONTROLS] = {
	/* the master volume may have 63 steps, see B_WIDTH */
	{ C_MASTER, UDI_X_AUDIO_TGT_TERMINAL, T_OUT, UDI_X_AUDIO_CU_VOLUME, 0, 31, 0 },
	{ C_MASTER, UDI_X_AUDIO_TGT_TERMINAL, T_OUT, UDI_X_AUDIO_CU_MUTE, 0, 0, 0 },
	{ C_PCM_OUT, UDI_X_AUDIO_TGT_ENDPOINT, EP_PLAY, UDI_X_AUDIO_CU_VOLUME, 8, 31, 0 },
	{ C_PCM_OUT, UDI_X_AUDIO_TGT_ENDPOINT, EP_PLAY, UDI_X_AUDIO_CU_MUTE, 0, 0, 0 },
	{ C_REC_GAIN, UDI_X_AUDIO_TGT_ENDPOINT, EP_CAPTURE, UDI_X_AUDIO_CU_VOLUME, 0, 15, 1 },
	{ C_REC_GAIN, UDI_X_AUDIO_TGT_ENDPOINT, EP_CAPTURE, UDI_X_AUDIO_CU_MUTE, 0, 0, 0 },
	{ C_REC_SELECT, UDI_X_AUDIO_TGT_ENDPOINT, EP_CAPTURE, UDI_X_AUDIO_CU_INPUT_SELECT, 0, 0, 0 }
};

static const struct {
	udi_ubit16_t	hz;
	udi_ubit32_t	bit;
} rates[] = {
	{ 8000, UDI_X_AUDIO_RATE_8000 }, { 11025, UDI_X_AUDIO_RATE_11025 },
	{ 16000, UDI_X_AUDIO_RATE_16000 }, { 22050, UDI_X_AUDIO_RATE_22050 },
	{ 32000, UDI_X_AUDIO_RATE_32000 }, { 44100, UDI_X_AUDIO_RATE_44100 },
	{ 48000, UDI_X_AUDIO_RATE_48000 }	/* last: both converters stay there */
};

/* ---- state -------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_ubit8_t	*mem;		/* the descriptors, then the periods */
	udi_ubit32_t	bus[1 + PERIODS_MAX];	/* of each page */
	udi_dma_handle_t dmah;
	udi_ubit32_t	rates;		/* what the converter takes */

	udi_boolean_t	open, running;
	udi_boolean_t	broken;		/* would not halt: hands off */
	udi_boolean_t	failed, drained;	/* reasons to halt it */
	udi_ubit32_t	rate, frames, periods;	/* frames of a period */

	udi_x_audio_data_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_head, q_n;
	udi_ubit8_t	loaded;		/* playback: so many are in the ring */
	udi_ubit8_t	idx, slot;	/* the engine's current descriptor and
					 * the period memory it points to */
	udi_ubit8_t	ahead;		/* playback: periods from the current
					 * one on that are spoken for */
	udi_ubit8_t	pend;		/* capture: full, not copied yet */
	udi_ubit8_t	lvi;		/* as in the register */
	udi_boolean_t	has[PERIODS_MAX];	/* playback: data, not silence */
	udi_boolean_t	copying;	/* capture: udi_buf_write() runs */
	udi_boolean_t	ended;		/* the last data was marked DF_LAST */
	udi_boolean_t	discont;	/* a gap before the next data */
	udi_ubit8_t	gap;		/* capture: or after so many full periods */
	udi_x_audio_stream_cb_t *draining;

	udi_ubit32_t	pos_hi, pos_lo;	/* frames in completed periods */
	udi_ubit32_t	part;		/* and in the current one */
	udi_ubit32_t	xruns;
	udi_ubit32_t	mark, still;	/* the last tick's view, ms without change */

	/* events that wait for a control block */
	udi_boolean_t	ev_error;
	udi_ubit8_t	ev_xruns;
	udi_ubit32_t	ev_frames;
} stream_t;

enum { SIO_NONE, SIO_BRING, SIO_SNAP, SIO_HALT, SIO_START, SIO_LVI, SIO_QUIET };
enum { CO_READ, CO_WRITE, CO_SET };	/* SET: write and read back */
enum { AT_CAS, AT_ACCESS, AT_STATUS };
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
	udi_pio_handle_t bm_regs, mix_regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*bm, *mix;	/* trans memory */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;

	int		step, tries;	/* bringing it up */
	udi_boolean_t	up, leaving;
	udi_boolean_t	vra;		/* the codec has rate registers */
	udi_ubit32_t	codec_id;
	udi_ubit16_t	shadow[CONTROLS];	/* a register, at its first control */
	udi_ubit8_t	master_max;

	int		sio;
	stream_t	*sio_st;
	udi_boolean_t	servicing, look;
	udi_boolean_t	timer_on;
	udi_ubit32_t	tick_ms, ticked;	/* interval; ms since the last look */
	udi_boolean_t	irq_seen, no_irq;	/* since the last tick; reported */
	udi_ubit8_t	quiet;		/* ticks with progress, but no interrupt */
	udi_ubit32_t	n_intr;

	struct {
		udi_boolean_t	busy, ok;
		int		how, at;
		udi_ubit16_t	val;
		codec_done_t	*done;
	} codec;

	stream_t	st[ENDPOINTS];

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
static void bring(rdata_t *rd, udi_ubit16_t val);
static void teardown(rdata_t *rd);
static void codec_next(rdata_t *rd);

static int
index_of(rdata_t *rd, stream_t *st)
{
	return st == &rd->st[EP_PLAY] ? EP_PLAY : EP_CAPTURE;
}

static udi_ubit32_t
base_of(rdata_t *rd, stream_t *st)
{
	return index_of(rd, st) == EP_PLAY ? PO : PI;
}

/* ---- events ------------------------------------------------------------- */

static void
ev_flush(rdata_t *rd)
{
	udi_x_audio_event_cb_t *cb;
	stream_t *st;
	int i;

	for (i = 0; i < ENDPOINTS && rd->child == CH_BOUND; i++) {
		st = &rd->st[i];
		while (rd->ev_n > 0 && (st->ev_xruns > 0 || st->ev_error)) {
			cb = rd->ev[--rd->ev_n];
			cb->id = (udi_ubit16_t)i;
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
}

/* frames: of silence played, or of input dropped */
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
	udi_ubit32_t back = 0;

	cb->frames = frames;
	cb->flags = 0;
	cb->pos_hi = cb->pos_lo = 0;
	cb->pos_time.sec = cb->pos_time.nsec = 0;	/* no clock */
	if (st != NULL) {
		if (status == UDI_OK && st->discont) {
			cb->flags = UDI_X_AUDIO_DF_DISCONT;
			st->discont = FALSE;
		}
		if (st->pend > 1)	/* capture: other periods came after it */
			back = (st->pend - 1U) * st->frames;
		cb->pos_lo = (st->pos_lo - back) & 0xFFFFFFFFUL;
		cb->pos_hi = st->pos_hi - (st->pos_lo < back);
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
	st->pend = st->gap = 0;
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

static void
describe(stream_t *st, unsigned idx, unsigned slot)
{
	udi_ubit8_t *p = st->mem + 8 * (idx % RING);

	put_le32(p, st->bus[1 + slot]);
	put_le32(p + 4, BD_IOC | st->frames * 2);	/* in samples */
}

/* Playback: queued frames into the free periods, in order. */
static void
load(stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit8_t *p;
	unsigned slot;

	while (st->loaded < st->q_n && st->ahead < st->periods) {
		cb = st->q[(st->q_head + st->loaded) % MAX_REQ];
		slot = (st->slot + st->ahead) % st->periods;
		p = period_mem(st, slot);
		/* it was silent, so a short one is padded already */
		if (cb->buf != NULL && cb->buf->buf_size > 0)
			udi_buf_read(cb->buf, 0, cb->buf->buf_size, p);
		st->has[slot] = TRUE;
		st->ahead++;
		st->loaded++;
	}
	udi_dma_mem_barrier(st->dmah);
}

/* Playback: the current period has begun without data. So will the next one,
 * unless the ring is too short: it may be due any moment. */
static void
skip(stream_t *st)
{
	if (st->ahead == 0)
		st->ahead = st->periods > 2 ? 2 : 1;
}

/* The last valid descriptor: no period beyond it may be touched yet. */
static udi_ubit8_t
last_valid(stream_t *st)
{
	return (udi_ubit8_t)((st->idx + st->periods + RING - 1 - st->pend) % RING);
}

/* The oldest full period, copied or dropped, goes back to the engine. */
static void
cap_release(stream_t *st)
{
	unsigned idx = (st->idx + RING - st->pend) % RING;
	unsigned slot = (st->slot + st->periods - st->pend) % st->periods;

	describe(st, idx + st->periods, slot);
	udi_dma_mem_barrier(st->dmah);
	st->pend--;
	if (st->gap > 0 && --st->gap == 0)
		st->discont = TRUE;
}

static void cap_copied(udi_cb_t *gcb, udi_buf_t *buf);

static void
cap_copy(rdata_t *rd, stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	unsigned slot;

	if (st->copying || st->pend == 0 || st->q_n == 0)
		return;
	cb = data_pop(st);
	st->copying = TRUE;
	slot = (st->slot + st->periods - st->pend) % st->periods;
	udi_dma_mem_barrier(st->dmah);
	/* may call back before it returns: nothing after this */
	udi_buf_write(cap_copied, UDI_GCB(cb), period_mem(st, slot),
		      st->frames * FRAME, cb->buf, 0,
		      cb->buf != NULL ? cb->buf->buf_size : 0, rd->path);
}

static void
cap_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	stream_t *st = &rd->st[EP_CAPTURE];
	udi_x_audio_data_cb_t *cb = UDI_MCB(gcb, udi_x_audio_data_cb_t);

	cb->buf = buf;
	st->copying = FALSE;
	data_ack(st, cb, UDI_OK, st->frames);
	cap_release(st);
	cap_copy(rd, st);
	pump(rd);
}

/* The engine has finished its current period. */
static void
period_done(rdata_t *rd, stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	unsigned slot = st->slot, idx = st->idx;

	st->pos_lo = (st->pos_lo + st->frames) & 0xFFFFFFFFUL;
	if (st->pos_lo < st->frames)
		st->pos_hi++;
	st->idx = (udi_ubit8_t)((idx + 1) % RING);
	st->slot = (udi_ubit8_t)((slot + 1) % st->periods);
	if (st == &rd->st[EP_CAPTURE]) {
		st->pend++;
		return;
	}
	if (st->ahead > 0)
		st->ahead--;
	if (st->has[slot]) {
		st->has[slot] = FALSE;
		st->loaded--;
		cb = data_pop(st);
		st->ended = (cb->flags & UDI_X_AUDIO_DF_LAST) != 0;
		data_ack(st, cb, UDI_OK, (udi_ubit32_t)
			 (cb->buf != NULL ? cb->buf->buf_size / FRAME : 0));
	} else if (st->draining == NULL && !st->ended)
		xrun(rd, st, st->frames);
	udi_memset(period_mem(st, slot), 0, st->frames * FRAME);
	describe(st, idx + st->periods, slot);
}

/* Look at an engine's registers: CIV | LVI | SR, PICB, and the first again.
 * halted: the driver has just stopped it. */
static void
service(rdata_t *rd, stream_t *st, const udi_ubit32_t *snap, udi_boolean_t halted)
{
	unsigned civ = (unsigned)(snap[2] & (RING - 1));
	unsigned left = (unsigned)(snap[1] & 0xFFFF);	/* samples */
	unsigned valid = (st->lvi + RING - st->idx) % RING + 1;
	unsigned n = (civ + RING - st->idx) % RING;
	udi_boolean_t end, waits, discont;

	/* One behind: it halted after a period that has been counted already,
	 * and the new last valid index has not reached it yet. */
	waits = n == RING - 1;
	if (waits)
		n = 0;
	if (valid > st->periods)	/* the index is still to be written */
		valid = 0;
	/* Did it finish the last valid period? CIV stays there then. */
	end = !waits && civ == st->lvi && (snap[2] & ((udi_ubit32_t)SR_DCH << 16)) &&
	      (!halted || left == 0);
	n += end;
	if (snap[2] == 0xFFFFFFFFUL || n > valid) {
		if (!st->failed)
			udi_debug_printf("udi_ac97: stream %d: bad position %08x\n",
					 index_of(rd, st), (unsigned)snap[2]);
		st->failed = TRUE;
		return;
	}
	if (rd->irq_seen)
		rd->quiet = 0;
	else if (n > 0 && rd->ticked != 0 && ++rd->quiet >= 3 && !rd->no_irq) {
		udi_debug_printf("udi_ac97: no interrupts, polling\n");
		rd->no_irq = TRUE;
	}
	for (; n > 0; n--)
		period_done(rd, st);
	/* between the two reads of CIV a new period began: take its start */
	st->part = 0;
	if (!end && !waits && ((snap[0] ^ snap[2]) & (RING - 1)) == 0 && left < st->frames * 2)
		st->part = st->frames - (left + 1) / 2;
	/* The driver was late. Nobody knows for how long. */
	if (end && !halted && (st->q_n > 0 || !(st->ended || st->draining != NULL))) {
		discont = st->discont;
		xrun(rd, st, 0);
		if (st->pend > 0) {
			/* capture: it comes after all that is in the ring */
			st->discont = discont;
			st->gap = st->pend;
		}
	}

	if (rd->ticked != 0) {
		if (st->mark == (snap[1] << 16 | civ))
			st->still += rd->ticked;
		else
			st->still = 0;
		st->mark = (snap[1] << 16 | civ) & 0xFFFFFFFFUL;
		if (st->still >= HANG_MS && !st->failed) {
			udi_debug_printf("udi_ac97: stream %d stands still\n",
					 index_of(rd, st));
			st->failed = TRUE;
		}
	}

	if (st == &rd->st[EP_CAPTURE]) {
		/* Nobody takes the frames, and the engine is about to halt. */
		while (!st->copying && st->q_n == 0 && st->pend + 1U >= st->periods) {
			cap_release(st);
			xrun(rd, st, st->frames);
		}
		cap_copy(rd, st);
		return;
	}
	if (!end && !waits)		/* else the next period has not begun */
		skip(st);
	load(st);
	skip(st);
	if (st->draining != NULL && st->q_n == 0)
		st->drained = TRUE;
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
	udi_ubit32_t ms, best = 0;
	int i;

	if (rd->timer_on)
		return;
	for (i = 0; i < ENDPOINTS; i++) {
		if (!rd->st[i].running)
			continue;
		ms = rd->st[i].periods * rd->st[i].frames * 500 / rd->st[i].rate;
		if (best == 0 || ms < best)
			best = ms;
	}
	if (best != 0)
		start_timer(rd, best < TICK_MIN ? TICK_MIN :
			    best > TICK_MAX ? TICK_MAX : best);
}

/* ---- the bus master ----------------------------------------------------- */

static void sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status,
		     udi_ubit16_t result);

static void
sio(rdata_t *rd, int what, udi_index_t label, stream_t *st)
{
	udi_assert(rd->sio == SIO_NONE);
	rd->sio = what;
	rd->sio_st = st;
	if (st != NULL)
		rd->bm[M_BASE] = base_of(rd, st);
	udi_pio_trans(sio_done, rd->sio_gcb, rd->bm_regs, label, NULL, rd->bm);
}

static void
sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	stream_t *st = rd->sio_st;
	int was = rd->sio;

	(void)buf;
	if (status != UDI_OK)
		result = 1;
	rd->sio = SIO_NONE;
	switch (was) {
	case SIO_BRING:
		bring(rd, result);
		return;
	case SIO_QUIET:
		if (result != 0 && st != NULL)
			st->broken = TRUE;
		break;
	case SIO_SNAP:
		rd->servicing = TRUE;		/* pump() would reuse bm[] */
		if (rd->st[EP_CAPTURE].running)
			service(rd, &rd->st[EP_CAPTURE], &rd->bm[M_SNAP], FALSE);
		if (rd->st[EP_PLAY].running)
			service(rd, &rd->st[EP_PLAY], &rd->bm[M_SNAP + 3], FALSE);
		rd->servicing = FALSE;
		if (rd->ticked != 0)
			rd->irq_seen = FALSE;
		rd->ticked = 0;
		start_tick(rd);
		break;
	case SIO_HALT:
		rd->servicing = TRUE;
		rd->ticked = 0;
		if (result == 0)
			service(rd, st, &rd->bm[M_SNAP], TRUE);
		else {
			udi_debug_printf("udi_ac97: stream %d does not halt\n",
					 index_of(rd, st));
			st->broken = st->failed = TRUE;
		}
		rd->servicing = FALSE;
		st->running = FALSE;
		break;
	case SIO_START:
		st->running = TRUE;
		start_tick(rd);
		break;
	default:			/* SIO_LVI */
		break;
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
	unsigned i;

	st->idx = st->slot = st->ahead = st->pend = st->loaded = st->gap = 0;
	st->pos_hi = st->pos_lo = st->part = 0;
	st->still = st->mark = 0;
	st->ended = st->discont = FALSE;
	udi_memset(st->mem, 0, DMA_SIZE);
	for (i = 0; i < PERIODS_MAX; i++)
		st->has[i] = FALSE;
	for (i = 0; i < RING; i++)
		describe(st, i, i % (unsigned)st->periods);
	if (st == &rd->st[EP_PLAY]) {
		load(st);
		skip(st);
	} else
		udi_dma_mem_barrier(st->dmah);
	st->lvi = last_valid(st);
	rd->bm[M_BDBAR] = st->bus[0];
	rd->bm[M_LVI] = st->lvi;
	sio(rd, SIO_START, L_START, st);
}

static udi_status_t
open_check(rdata_t *rd, udi_x_audio_stream_cb_t *cb)
{
	unsigned i;

	if (cb->endpoint >= ENDPOINTS)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (rd->st[cb->endpoint].open)
		return UDI_STAT_RESOURCE_UNAVAIL;
	for (i = 0; i < NELEM(rates); i++)
		if (rates[i].hz == cb->rate && (rd->st[cb->endpoint].rates & rates[i].bit))
			break;
	if (i == NELEM(rates) || cb->format != UDI_X_AUDIO_FMT_S16 ||
	    cb->channels != 2 || cb->flags != 0)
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
	stream_t *st = &rd->st[cb->endpoint];

	if (!ok || val != cb->rate) {
		op_done(rd, NULL, ok ? UDI_STAT_NOT_SUPPORTED : UDI_STAT_HW_PROBLEM);
		pump(rd);
		return;
	}
	st->open = TRUE;
	st->rate = cb->rate;
	st->frames = cb->period_frames;
	st->periods = cb->periods;
	st->pos_hi = st->pos_lo = st->part = st->xruns = 0;
	st->failed = st->ev_error = FALSE;
	st->ev_xruns = 0;
	st->ev_frames = 0;
	cb->stream = cb->endpoint;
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
	udi_status_t status;
	stream_t *st;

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
		if (cb->stream >= ENDPOINTS || !rd->st[cb->stream].open) {
			op_done(rd, NULL, UDI_STAT_NOT_UNDERSTOOD);
			continue;
		}
		st = &rd->st[cb->stream];
		switch (cb->op) {
		case UDI_X_AUDIO_ST_START:
			if (rd->op_step == 0 && (st->running || st->broken)) {
				op_done(rd, st, st->running ? UDI_STAT_INVALID_STATE :
					UDI_STAT_HW_PROBLEM);
				continue;
			}
			if (rd->op_step == 0) {
				if (st->copying)	/* it failed just now */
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
				sio(rd, SIO_SNAP, L_SNAP, NULL);
				return;
			}
			op_done(rd, st, UDI_OK);
			continue;
		case UDI_X_AUDIO_ST_DRAIN:
			if (rd->op_step == 0 && !st->running) {
				op_done(rd, st, st->q_n > 0 ? UDI_STAT_INVALID_STATE :
					UDI_OK);
				continue;
			}
			if (st == &rd->st[EP_PLAY]) {
				if (st->draining != NULL) {
					op_done(rd, st, UDI_STAT_INVALID_STATE);
					continue;
				}
				st->draining = cb;
				rd->op = NULL;
				if (st->q_n == 0) {
					st->drained = TRUE;
					sio(rd, SIO_HALT, L_HALT, st);
					return;
				}
				continue;
			}
			/* capture has nothing to wait for */
			/* FALLTHROUGH */
		case UDI_X_AUDIO_ST_STOP:
			if (rd->op_step == 0 && !st->running) {
				op_done(rd, st, UDI_STAT_INVALID_STATE);
				continue;
			}
			rd->op_step = 1;
			if (st->running) {
				sio(rd, SIO_HALT, L_HALT, st);
				return;
			}
			/* full periods still go to those who wait for them */
			if (st->copying)
				return;
			st->pend = 0;
			/* What was not played to its end stays queued. START
			 * loads it again. */
			st->loaded = 0;
			drain_end(st, UDI_STAT_ABORTED);
			op_done(rd, st, UDI_OK);
			continue;
		default:			/* FLUSH, CLOSE */
			if (st->running) {
				sio(rd, SIO_HALT, L_HALT, st);
				return;
			}
			if (st->copying)
				return;
			drain_end(st, UDI_STAT_ABORTED);
			data_abort(st, UDI_STAT_ABORTED);
			if (cb->op == UDI_X_AUDIO_ST_CLOSE) {
				st->open = FALSE;
				op_done(rd, st, UDI_OK);
				continue;
			}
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
	int i;

	/* a codec access or a copy ends by itself and comes back here */
	if (rd->ctl != NULL || (rd->op != NULL && rd->op->op == UDI_X_AUDIO_ST_OPEN) ||
	    rd->st[EP_CAPTURE].copying)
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
	for (i = 0; i < ENDPOINTS; i++) {
		drain_end(&rd->st[i], UDI_STAT_TERMINATED);
		data_abort(&rd->st[i], UDI_STAT_TERMINATED);
		rd->st[i].open = rd->st[i].failed = FALSE;
	}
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
	stream_t *st;
	int i;

	if (rd->sio != SIO_NONE || rd->servicing)
		return;
	if (rd->unbind != NULL) {
		teardown(rd);
		return;
	}
	if (!rd->up)
		return;
	for (i = 0; i < ENDPOINTS; i++) {
		st = &rd->st[i];
		if (st->running && (st->failed || st->drained || rd->child == CH_UNBINDING)) {
			sio(rd, SIO_HALT, L_HALT, st);
			return;
		}
	}
	if (rd->look && (rd->st[0].running || rd->st[1].running)) {
		rd->look = FALSE;
		/* only if a whole tick had progress and no interrupt */
		sio(rd, SIO_SNAP, rd->ticked != 0 && rd->quiet != 0 ? L_KICK : L_SNAP,
		    NULL);
		return;
	}
	for (i = 0; i < ENDPOINTS; i++) {
		st = &rd->st[i];
		if (st->running && st->lvi != last_valid(st)) {
			rd->bm[M_LVI] = st->lvi = last_valid(st);
			sio(rd, SIO_LVI, L_LVI, st);
			return;
		}
	}
	for (i = 0; i < ENDPOINTS; i++) {
		st = &rd->st[i];
		if (!st->running && !st->copying && st->failed)
			stream_failed(rd, st);
		if (!st->running && st->drained)
			drain_end(st, UDI_OK);
	}
	if (rd->child == CH_UNBINDING)
		leave(rd);
	else
		op_run(rd);
}

/* ---- the codec ---------------------------------------------------------- */

static void codec_step(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status,
		       udi_ubit16_t result);

static void
codec(rdata_t *rd, int how, udi_ubit16_t reg, udi_ubit16_t val, codec_done_t *done)
{
	udi_assert(!rd->codec.busy);
	rd->codec.busy = rd->codec.ok = TRUE;
	rd->codec.how = how;
	rd->codec.val = val;
	rd->codec.done = done;
	rd->codec.at = AT_CAS;
	rd->mix[N_REG] = reg;
	udi_pio_trans(codec_step, rd->codec_gcb, rd->bm_regs, L_CAS, NULL, rd->bm);
}

/* The semaphore is for the next access to the mixer registers, which frees
 * it. If it never comes free, reading a register anyway is the way out. */
static void
codec_step(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	if (status != UDI_OK || result != 0)
		rd->codec.ok = FALSE;
	switch (rd->codec.at) {
	case AT_CAS:
		rd->codec.at = AT_ACCESS;
		rd->mix[N_VAL] = rd->codec.val;
		udi_pio_trans(codec_step, gcb, rd->mix_regs, rd->codec.ok &&
			      rd->codec.how != CO_READ ? L_WRITE : L_READ, NULL, rd->mix);
		return;
	case AT_ACCESS:
		if (rd->codec.how == CO_SET && rd->codec.ok) {
			rd->codec.how = CO_READ;
			rd->codec.at = AT_CAS;
			udi_pio_trans(codec_step, gcb, rd->bm_regs, L_CAS, NULL, rd->bm);
			return;
		}
		if (rd->codec.how == CO_WRITE)
			break;
		rd->codec.at = AT_STATUS;
		udi_pio_trans(codec_step, gcb, rd->bm_regs, L_RCS, NULL, rd->bm);
		return;
	default:
		break;
	}
	rd->codec.busy = FALSE;
	rd->codec.done(rd, rd->codec.ok, (udi_ubit16_t)(rd->mix[N_VAL] & 0xFFFF));
}

/* ---- controls ----------------------------------------------------------- */

/* The first control of a register has its shadow. */
static int
shadow_of(int id)
{
	return id == CTL_INPUT ? id : id & ~1;
}

static udi_sbit32_t
largest(rdata_t *rd, int id)
{
	return id == CTL_MASTER ? rd->master_max : controls[id].largest;
}

static udi_sbit32_t
to_db(int id, unsigned field)
{
	return controls[id].gain ? (udi_sbit32_t)field * STEP :
	       (controls[id].first - (udi_sbit32_t)field) * STEP;
}

static unsigned
from_db(rdata_t *rd, int id, udi_sbit32_t v)
{
	udi_sbit32_t top = largest(rd, id);
	udi_sbit32_t lo = controls[id].gain ? 0 : to_db(id, (unsigned)top);
	udi_sbit32_t hi = controls[id].gain ? top * STEP : to_db(id, 0);

	v = v < lo ? lo : v > hi ? hi : v;
	v = controls[id].gain ? v : hi - v;	/* now 0 or more */
	return (unsigned)((v + STEP / 2) / STEP);
}

static void
ctl_values(rdata_t *rd, udi_x_audio_control_cb_t *cb)
{
	udi_ubit16_t v = rd->shadow[shadow_of(cb->id)];
	unsigned mask = cb->id == CTL_MASTER ? 0x3F : 0x1F;
	int i;

	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = 0;
	switch (controls[cb->id].usage) {
	case UDI_X_AUDIO_CU_VOLUME:
		cb->value[0] = to_db(cb->id, (unsigned)v >> 8 & mask);
		cb->value[1] = to_db(cb->id, v & mask);
		break;
	case UDI_X_AUDIO_CU_MUTE:
		cb->value[0] = (v & MUTE) != 0;
		break;
	default:
		cb->value[0] = (v & 7) + 1;
	}
}

static void
ctl_info(rdata_t *rd, udi_x_audio_control_cb_t *cb)
{
	int id = cb->id;

	cb->usage = controls[id].usage;
	cb->target_kind = controls[id].tkind;
	cb->target = controls[id].target;
	cb->flags = UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_WRITE;
	cb->n_values = 1;
	cb->min = 0;
	cb->max = cb->step = 1;
	cb->label_msg = cb->reserved = 0;
	switch (cb->usage) {
	case UDI_X_AUDIO_CU_VOLUME:
		cb->type = UDI_X_AUDIO_CT_DB;
		cb->flags |= UDI_X_AUDIO_CF_PER_CHANNEL;
		cb->n_values = 2;
		cb->min = controls[id].gain ? 0 : to_db(id, (unsigned)largest(rd, id));
		cb->max = to_db(id, controls[id].gain ? controls[id].largest : 0);
		cb->step = STEP;
		break;
	case UDI_X_AUDIO_CU_MUTE:
		cb->type = UDI_X_AUDIO_CT_BOOL;
		break;
	default:
		cb->type = UDI_X_AUDIO_CT_ENUM;
		cb->max = 31;		/* a terminal ID, see the interface */
	}
	ctl_values(rd, cb);
}

/* A GET or SET is through: the register's content is the answer. */
static void
ctl_done(rdata_t *rd, udi_boolean_t ok, udi_ubit16_t val)
{
	udi_x_audio_control_cb_t *cb = rd->ctl;

	rd->ctl = NULL;
	if (ok) {
		rd->shadow[shadow_of(cb->id)] = val;
		ctl_values(rd, cb);
	}
	udi_x_audio_control_ack(cb, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
	codec_next(rd);
	pump(rd);
}

static void
ctl_run(rdata_t *rd, udi_x_audio_control_cb_t *cb)
{
	udi_ubit16_t v = rd->shadow[shadow_of(cb->id)];

	rd->ctl = cb;
	if (cb->op == UDI_X_AUDIO_CTL_GET) {
		codec(rd, CO_READ, controls[cb->id].reg, 0, ctl_done);
		return;
	}
	switch (controls[cb->id].usage) {
	case UDI_X_AUDIO_CU_VOLUME:
		v = (udi_ubit16_t)((v & MUTE) | from_db(rd, cb->id, cb->value[0]) << 8 |
				   from_db(rd, cb->id, cb->value[1]));
		break;
	case UDI_X_AUDIO_CU_MUTE:
		v = (udi_ubit16_t)((v & ~MUTE & 0xFFFF) | (cb->value[0] ? MUTE : 0));
		break;
	default:			/* checked in control_req() */
		v = (udi_ubit16_t)((cb->value[0] - 1) * 0x101);
	}
	codec(rd, CO_SET, controls[cb->id].reg, v, ctl_done);
}

/* The codec is free: a stream that opens goes first, then the controls. */
static void
codec_next(rdata_t *rd)
{
	udi_x_audio_control_cb_t *cb;
	udi_x_audio_stream_cb_t *op = rd->op;

	if (!rd->up || rd->codec.busy)
		return;
	if (op != NULL && op->op == UDI_X_AUDIO_ST_OPEN && rd->op_step == 1) {
		rd->op_step = 2;
		if (!rd->vra) {
			opened(rd, TRUE, (udi_ubit16_t)op->rate);
			return;
		}
		codec(rd, CO_SET, op->endpoint == EP_PLAY ? C_DAC_RATE : C_ADC_RATE,
		      (udi_ubit16_t)op->rate, opened);
		return;
	}
	if (rd->ctl_n > 0 && rd->child == CH_BOUND) {
		cb = rd->ctl_q[rd->ctl_head];
		rd->ctl_head = (udi_ubit8_t)((rd->ctl_head + 1) % MAX_REQ);
		rd->ctl_n--;
		ctl_run(rd, cb);
	}
}

/* ---- bringing it up ----------------------------------------------------- */

enum { B_HALT, B_LINK = B_HALT + 3, B_READY, B_RESET, B_POWER, B_VENDOR1,
       B_VENDOR2, B_EXT_ID, B_VRA, B_VRA_SET, B_RATE,
       B_WIDTH = B_RATE + 2 * NELEM(rates), B_MASTER, B_PCM, B_GAIN, B_SELECT, B_END };

static void bind_page(rdata_t *rd);

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_ac97: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bring_codec(rdata_t *rd, udi_boolean_t ok, udi_ubit16_t val)
{
	if (!ok && rd->step != B_POWER) {
		bind_fail(rd, "the codec does not answer", UDI_STAT_CANNOT_BIND);
		return;
	}
	bring(rd, ok ? val : 0);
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

/* The step named last has finished, with val: a register or a result. */
static void
bring(rdata_t *rd, udi_ubit16_t val)
{
	udi_ubit32_t w;
	int i;

	if (rd->step >= B_RATE && rd->step < (int)B_WIDTH) {
		/* A converter that cannot do a rate shows another one. */
		i = rd->step - B_RATE;
		if (rates[i / 2].hz == val)
			rd->st[i % 2].rates |= rates[i / 2].bit;
	}
	switch (rd->step) {
	case B_READY:
		w = rd->bm[M_STA];
		if (w == 0xFFFFFFFFUL) {
			bind_fail(rd, "no controller", UDI_STAT_CANNOT_BIND);
			return;
		}
		if (!(w & STA_READY)) {
			bring_wait(rd);
			return;
		}
		rd->tries = 0;
		break;
	case B_POWER:
		if ((val & POWER_READY) != POWER_READY) {
			bring_wait(rd);
			return;
		}
		break;
	case B_VENDOR1:
		rd->codec_id = (udi_ubit32_t)val << 16;
		break;
	case B_VENDOR2:
		rd->codec_id |= val;
		if (rd->codec_id == 0 || rd->codec_id == 0xFFFFFFFFUL) {
			bind_fail(rd, "no codec", UDI_STAT_CANNOT_BIND);
			return;
		}
		break;
	case B_EXT_ID:
		rd->vra = (val & EXT_VRA) != 0;
		if (!rd->vra) {			/* 48 kHz only */
			rd->st[0].rates = rd->st[1].rates = UDI_X_AUDIO_RATE_48000;
			rd->step = B_WIDTH - 1;
		}
		break;
	case B_WIDTH:
		rd->master_max = (val & 0x2020) == 0x2020 ? 63 : 31;
		break;
	case B_MASTER:
		rd->shadow[CTL_MASTER] = val;
		break;
	case B_PCM:
		rd->shadow[CTL_PCM] = val;
		break;
	case B_GAIN:
		rd->shadow[CTL_GAIN] = val;
		break;
	case B_SELECT:
		rd->shadow[CTL_INPUT] = val;
		break;
	default:
		if (rd->step <= B_LINK && val != 0) {
			bind_fail(rd, "an engine does not halt", UDI_STAT_CANNOT_BIND);
			return;
		}
	}

	rd->step++;
	if (rd->step >= B_RATE && rd->step < (int)B_WIDTH) {
		i = rd->step - B_RATE;
		codec(rd, CO_SET, i % 2 == EP_PLAY ? C_DAC_RATE : C_ADC_RATE,
		      rates[i / 2].hz, bring_codec);
		return;
	}
	switch (rd->step) {
	case B_HALT + 1:
	case B_HALT + 2:
		rd->bm[M_BASE] = rd->step == B_HALT + 1 ? PO : MC;
		sio(rd, SIO_BRING, L_HALT, NULL);
		return;
	case B_LINK:
		sio(rd, SIO_BRING, L_LINK, NULL);
		return;
	case B_READY:
		sio(rd, SIO_BRING, L_SNAP, NULL);
		return;
	case B_RESET:
		codec(rd, CO_WRITE, C_RESET, 0, bring_codec);
		return;
	case B_POWER:
		codec(rd, CO_READ, C_POWER, 0, bring_codec);
		return;
	case B_VENDOR1:
		codec(rd, CO_READ, C_VENDOR1, 0, bring_codec);
		return;
	case B_VENDOR2:
		codec(rd, CO_READ, C_VENDOR2, 0, bring_codec);
		return;
	case B_EXT_ID:
		codec(rd, CO_READ, C_EXT_ID, 0, bring_codec);
		return;
	case B_VRA:
		codec(rd, CO_READ, C_EXT_CTL, 0, bring_codec);
		return;
	case B_VRA_SET:
		codec(rd, CO_SET, C_EXT_CTL, (udi_ubit16_t)(val | EXT_VRA), bring_codec);
		return;
	case B_WIDTH:
		/* A codec with 31 steps does not keep the sixth bit. */
		codec(rd, CO_SET, C_MASTER, MUTE | 0x2020, bring_codec);
		return;
	/* As after the codec's reset: muted, and 0 dB. */
	case B_MASTER:
		codec(rd, CO_SET, C_MASTER, MUTE, bring_codec);
		return;
	case B_PCM:
		codec(rd, CO_SET, C_PCM_OUT, MUTE | 0x0808, bring_codec);
		return;
	case B_GAIN:
		codec(rd, CO_SET, C_REC_GAIN, MUTE, bring_codec);
		return;
	case B_SELECT:
		codec(rd, CO_SET, C_REC_SELECT, 0, bring_codec);
		return;
	default:
		udi_debug_printf("udi_ac97: codec %08x, rates %x and %x, %d volume steps\n",
				 (unsigned)rd->codec_id, (unsigned)rd->st[EP_PLAY].rates,
				 (unsigned)rd->st[EP_CAPTURE].rates, (int)rd->master_max);
		bind_page(rd);
		return;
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
		sio(rd, SIO_BRING, L_SNAP, NULL);
	else
		codec(rd, CO_READ, C_POWER, 0, bring_codec);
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
	udi_ubit16_t sr = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	/* the bus was too slow and samples were lost: nobody knows how many */
	if ((sr & SR_FIFOE) && rd->st[EP_CAPTURE].running)
		xrun(rd, &rd->st[EP_CAPTURE], 0);
	if ((sr >> 8 & SR_FIFOE) && rd->st[EP_PLAY].running)
		xrun(rd, &rd->st[EP_PLAY], 0);
	rd->irq_seen = rd->look = TRUE;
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
	rd->bm_regs = rd->mix_regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
mix_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->mix_regs = h;
	rd->step = B_HALT;
	rd->bm[M_BASE] = PI;
	sio(rd, SIO_BRING, L_HALT, NULL);
}

static void
bm_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->bm_regs = h;
	udi_pio_map(mix_mapped, gcb, UDI_PCI_BAR_0, 0, MIX_SIZE, mix_list,
		    NELEM(mix_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	if (rd->bm == NULL) {
		rd->bm = mem;
		udi_mem_alloc(got_mem, gcb, N_WORDS * 4, UDI_MEM_MOVABLE);
		return;
	}
	rd->mix = mem;
	udi_pio_map(bm_mapped, gcb, UDI_PCI_BAR_1, 0, BM_SIZE, bm_list,
		    NELEM(bm_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_1, 0, BM_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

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
			return e[i].block_length - at >= PAGE && (*bus & 7) == 0;
		}
		at -= e[i].block_length;
	}
	return FALSE;
}

static void
got_page(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	stream_t *st = &rd->st[rd->st[EP_PLAY].mem == NULL ? EP_PLAY : EP_CAPTURE];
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
	if (st == &rd->st[EP_PLAY])
		udi_dma_mem_alloc(got_page, gcb, rd->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, DMA_SIZE, 0);
	else
		udi_buf_path_alloc(got_path, gcb);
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
	udi_dma_mem_alloc(got_page, gcb, constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, DMA_SIZE, 0);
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

/* The child has gone, so no stream is open. Once more after each engine has
 * been reset, with step counting them. */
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
		rd->step = 0;
	}
	if (rd->step < ENDPOINTS && rd->st[EP_CAPTURE].mem != NULL) {
		sio(rd, SIO_QUIET, L_HALT, &rd->st[rd->step++]);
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
	int i;

	for (i = 0; i < ENDPOINTS; i++) {
		if (rd->st[i].mem == NULL)
			continue;
		if (rd->st[i].broken)	/* the engine may still write to it */
			udi_debug_printf("udi_ac97: DMA never ended, memory lost\n");
		else
			udi_dma_free(rd->st[i].dmah);
	}
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->bm_regs);
	udi_pio_unmap(rd->mix_regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->bm != NULL)
		udi_mem_free(rd->bm);
	if (rd->mix != NULL)
		udi_mem_free(rd->mix);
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
	udi_debug_printf("udi_ac97: unbound after %u interrupts\n",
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
	cb->function_id = rd->codec_id;
	cb->function_rev = cb->subsystem_id = 0;
	cb->n_endpoints = ENDPOINTS;
	cb->n_terminals = TERMINALS;
	cb->n_controls = CONTROLS;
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

	if (cb->id >= ENDPOINTS) {
		udi_x_audio_endpoint_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->direction = cb->id == EP_PLAY ? UDI_X_AUDIO_DIR_PLAYBACK : UDI_X_AUDIO_DIR_CAPTURE;
	cb->excl_group = 0;
	cb->formats = 1UL << UDI_X_AUDIO_FMT_S16;
	cb->valid_bits_max = 16;
	cb->channels_min = cb->channels_max = 2;
	cb->n_fmtsets = 0;
	cb->rates = rd->st[cb->id].rates;
	cb->rate_min = cb->rate_max = 0;
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->chmap[i] = UDI_X_AUDIO_CH_NONE;
	cb->chmap[0] = UDI_X_AUDIO_CH_FL;
	cb->chmap[1] = UDI_X_AUDIO_CH_FR;
	cb->terminals = cb->id == EP_PLAY ? 1UL << T_OUT : INPUTS;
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
	if (cb->id >= TERMINALS) {
		udi_x_audio_terminal_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	/* What the board connects, and where, is not to be found out. */
	cb->direction = cb->id == T_OUT ? UDI_X_AUDIO_DIR_PLAYBACK : UDI_X_AUDIO_DIR_CAPTURE;
	cb->location = UDI_X_AUDIO_LOC_EXTERNAL;
	cb->usage = terminal_usage[cb->id];
	cb->flags = UDI_X_AUDIO_TF_PRESENT;
	cb->sequence = 0;
	cb->color = 0xFFFFFFFFUL;
	cb->jack_control = UDI_X_AUDIO_NONE;
	cb->group = 0;
	cb->endpoints = cb->id == T_OUT ? 1UL << EP_PLAY : 1UL << EP_CAPTURE;
	cb->sink_id = 0;
	udi_x_audio_terminal_ack(cb, UDI_OK);
}

static void
control_req(udi_x_audio_control_cb_t *cb)
{
	rdata_t *rd = rdata_of(UDI_GCB(cb));
	udi_status_t st = UDI_OK;

	if (rd->child != CH_BOUND)
		st = UDI_STAT_TERMINATED;
	else if (cb->op > UDI_X_AUDIO_CTL_SET)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->id >= CONTROLS || (cb->op != UDI_X_AUDIO_CTL_INFO && cb->first_channel != 0))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->op == UDI_X_AUDIO_CTL_SET && cb->id == CTL_INPUT &&
		 (cb->value[0] <= T_OUT || cb->value[0] >= (udi_sbit32_t)TERMINALS))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->op == UDI_X_AUDIO_CTL_INFO) {
		ctl_info(rd, cb);
		udi_x_audio_control_ack(cb, UDI_OK);
		return;
	} else if (rd->ctl_n == MAX_REQ)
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
	stream_t *st = cb->stream < ENDPOINTS ? &rd->st[cb->stream] : NULL;
	udi_size_t len = cb->buf != NULL ? cb->buf->buf_size : 0, full;
	udi_status_t status = UDI_OK;

	if (rd->child != CH_BOUND)
		status = UDI_STAT_TERMINATED;
	else if (st == NULL || !st->open ||
		 cb->dir != (cb->stream == EP_PLAY ? UDI_X_AUDIO_DIR_PLAYBACK :
			     UDI_X_AUDIO_DIR_CAPTURE))
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (st->draining != NULL)
		status = UDI_STAT_INVALID_STATE;
	else if (cb->stream == EP_PLAY) {
		full = st->frames * FRAME;
		if ((cb->flags & UDI_X_AUDIO_DF_LAST) ? len > full || len % FRAME != 0 :
		    len != full)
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
	if (!st->running)
		return;
	if (cb->stream == EP_PLAY)
		load(st);
	else
		cap_copy(rd, st);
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
		attr_word(&a[1], "audio_function_id", rd->codec_id);
		attr_word(&a[2], "audio_locator", 0);
		udi_snprintf(id, sizeof id, "%08x", (unsigned)rd->codec_id);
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
