/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_es1370/es1370.c -- UDI driver for the Ensoniq AudioPCI ES1370
 * and its AK4531 codec, a udi_x_audio provider with two playback endpoints
 * (DAC1, DAC2) and one for capture (ADC). See PROVENANCE.md. One region,
 * strict C90.
 *
 * Registers. One PIO list runs at a time (sio_*), and pump() decides which is
 * next. All lists, also the one for interrupts, share a serialization domain,
 * because they share the memory page register and change bits of SERIAL.
 *
 * Streams. An engine walks round a buffer in one piece, for as long as it is
 * enabled, and interrupts after each period. It has no "last valid" mark. So
 * a period that was played is silenced at once, and a client that is late is
 * heard as a gap. If the driver itself is late by more than the whole ring,
 * the position alone cannot tell. The time since the last look does.
 * The client's frames are copied to and from the ring.
 *
 * A timer looks at the engines too, twice per ring. It keeps streams going
 * without interrupts and notices an engine that makes no progress.
 *
 * Codec. It can only be written. want[] holds what its registers should be,
 * have[] what they are, and pump() writes one difference at a time.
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

/* ---- registers (BAR 0, I/O) --------------------------------------------- */

#define CONTROL		0x00
#define  CTL_DIV_SHIFT	16		/* clock divider of DAC2 and ADC */
#define  CTL_DIV_MASK	0x1FFF0000UL
#define  CTL_DAC1_SHIFT	12		/* DAC1: 5.5, 11, 22 or 44 kHz */
#define  CTL_DAC1_MASK	0x3000UL
#define  CTL_DAC1	0x40		/* the engines run */
#define  CTL_DAC2	0x20
#define  CTL_ADC	0x10
#define  CTL_CODEC	0x02		/* codec interface on */
#define  CTL_NO_SERR	0x01
#define STATUS		0x04
#define  STA_CODEC	0x400		/* codec write in progress */
#define  STA_DAC1	0x04
#define  STA_DAC2	0x02
#define  STA_ADC	0x01
#define UART_CONTROL	0x09
#define UART_TEST	0x0A
#define MEM_PAGE	0x0C		/* selects what is at 0x30 to 0x3F */
#define  PAGE_DAC	0x0C
#define  PAGE_ADC	0x0D
#define CODEC		0x10		/* write only: register << 8 | value */
#define SERIAL		0x20
#define  SER_STEP_MASK	0x3F0000UL	/* DAC2: address steps in a frame */
#define  SER_STEP_SHIFT	19
#define  SER_HOLD	0x40		/* DAC2: repeats its last sample */
#define  SER_RELOAD	0x80		/* DAC1 */
#define DAC1_COUNT	0x24		/* frames to an interrupt, less 1 */
#define DAC2_COUNT	0x28
#define ADC_COUNT	0x2C
#define FRAME_A		0x30		/* ring address; at + 4 its size less 1 */
#define FRAME_B		0x38		/* and position (31:16), in dwords */
#define REGS_SIZE	0x40

/* Codec registers: volume pairs are left, right. 0x80 mutes. */
#define C_MASTER	0x00
#define C_VOICE		0x02		/* DAC2 */
#define C_FM		0x04		/* DAC1 */
#define C_CD		0x06
#define C_LINE		0x08
#define C_AUX		0x0A
#define C_MONO1		0x0C
#define C_MONO2		0x0D
#define C_MIC		0x0E
#define C_MONO_OUT	0x0F
#define C_OUT_SW1	0x10
#define  OUT_FM		0x60
#define C_OUT_SW2	0x11
#define  OUT_VOICE	0x0C
#define C_LEFT_SW1	0x12		/* what goes to the ADC, per channel */
#define C_RIGHT_SW1	0x13
#define C_LEFT_SW2	0x14
#define C_RIGHT_SW2	0x15
#define C_POWER		0x16
#define  POWER_ON	0x03		/* neither reset nor powered down */
#define C_CLOCK		0x17
#define C_AD_INPUT	0x18
#define C_MIC_BOOST	0x19
#define CODEC_REGS	0x1A
#define  MUTED		0x9F
#define  MONO_MUTED	0x87

/* ---- limits ------------------------------------------------------------- */

#define CRYSTAL		1411200UL	/* Hz, before the divider */
#define RATE_MIN	4000U
#define RATE_MAX	48000U
#define PERIODS_MIN	2U
#define PERIODS_MAX	16U
/* The hardware could do less. QEMU moves at most one period in 10 ms, so a
 * shorter one plays too slowly at the highest rate. */
#define PERIOD_MIN	512U		/* frames */
#define PERIOD_MAX	1024U
#define RING_SIZE	(PERIODS_MAX * PERIOD_MAX * 4)
#define PHANTOM_SIZE	16		/* behind the ring, see L_INIT */

#define MAX_REQ		32		/* outstanding requests of the client */
#define EVENT_CBS	2		/* interrupts */
#define CLIENT_EVENTS	2
#define HANG_MS		2000		/* an engine without progress */
#define TICK_MIN	10
#define TICK_MAX	250

/* ---- PIO ---------------------------------------------------------------- */

/* words of the trans memory */
#define M_PAGE		0		/* L_PREPARE */
#define M_FRAME		1
#define M_ADDR		2		/* and L_INIT */
#define M_SIZE		3
#define M_CNTREG	4
#define M_COUNT		5
#define M_SER_KEEP	6		/* new = old & keep | set */
#define M_SER_SET	7
#define M_CTL_KEEP	8
#define M_CTL_SET	9
#define M_POS		10		/* out: position and size of each engine */
#define M_CODEC		13
#define M_WORDS		14

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R7	UDI_PIO_R7
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define ORI(r, v)	{ UDI_PIO_OR_IMM + (r), B4, (v) }
#define ANDR(r, s)	{ UDI_PIO_AND + (r), B4, (s) }
#define ORR(r, s)	{ UDI_PIO_OR + (r), B4, (s) }
#define SUBR(r, s)	{ UDI_PIO_SUB + (r), B4, (s) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define IN(w, r, off)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), (w), (off) }
#define OUT(w, r, off)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), (w), (off) }
#define OUTI(w, r, ra)	{ UDI_PIO_OUT_IND + (r), (w), (ra) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word, word <- register */
#define LD(r, w)	IMM(R7, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R7, B4, (r) }
#define ST(w, r)	IMM(R7, (w) * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R7, B4, (r) }
/* a register <- itself & word | word */
#define CHANGE(reg, keep, set) \
			IN(B4, R0, (reg)), LD(R1, (keep)), ANDR(R0, R1), \
			LD(R1, (set)), ORR(R0, R1), OUT(B4, R0, (reg))
#define PAGE(n)		IMM(R0, (n)), OUT(B4, R0, MEM_PAGE)
#define GET(w, reg)	IN(B4, R0, (reg)), ST((w), R0)

#define L_INIT		1	/* result 1: the registers do not hold values */
#define L_CODEC		2	/* result 1: the codec stays busy */
#define L_PREPARE	3	/* an engine that is off */
#define L_CONTROL	4	/* turns engines on */
#define L_HALT		5	/* off, and where was it? */
#define L_LOOK		6	/* where are they? */
#define L_OFF		7

static udi_pio_trans_t trans_list[] = {
	LABEL(L_INIT),
	LD(R2, M_CTL_SET), OUT(B4, R2, CONTROL),
	IMM(R0, 0), OUT(B4, R0, SERIAL),
	OUT(B1, R0, UART_CONTROL), OUT(B1, R0, UART_TEST),
	/* Real chips have a fourth, unused engine that writes to memory now
	 * and then. Give it a place where it does no harm. */
	PAGE(PAGE_ADC),
	LD(R0, M_ADDR), OUT(B4, R0, FRAME_B),
	IMM(R0, 0), OUT(B4, R0, FRAME_B + 4),
	IN(B4, R0, CONTROL), SUBR(R0, R2), SKIPZ(R0), ENDI(1),
	IN(B4, R0, SERIAL), SKIPZ(R0), ENDI(1),
	IMM(R0, C_POWER << 8 | POWER_ON), OUT(B2, R0, CODEC),
	DELAY(100),
	ENDI(0),

	LABEL(L_CODEC),
	IMM(R3, 100),
	LABEL(10),
	IN(B4, R0, STATUS), ANDI(R0, STA_CODEC), SKIPNZ(R0), BR(11),
	DELAY(10), ADDI(R3, 0xFFFF), SKIPZ(R3), BR(10),
	ENDI(1),
	LABEL(11),
	LD(R0, M_CODEC), OUT(B2, R0, CODEC),
	ENDI(0),

	LABEL(L_PREPARE),
	LD(R0, M_PAGE), OUT(B4, R0, MEM_PAGE),
	LD(R4, M_FRAME), LD(R0, M_ADDR), OUTI(B4, R0, R4),
	ADDI(R4, 4), LD(R0, M_SIZE), OUTI(B4, R0, R4),
	CHANGE(SERIAL, M_SER_KEEP, M_SER_SET),
	LD(R4, M_CNTREG), LD(R0, M_COUNT), OUTI(B4, R0, R4),
	LABEL(L_CONTROL),
	CHANGE(CONTROL, M_CTL_KEEP, M_CTL_SET),
	ENDI(0),

	LABEL(L_HALT),
	CHANGE(CONTROL, M_CTL_KEEP, M_CTL_SET),
	CHANGE(SERIAL, M_SER_KEEP, M_SER_SET),
	LABEL(L_LOOK),
	PAGE(PAGE_DAC),
	GET(M_POS + 0, FRAME_A + 4), GET(M_POS + 1, FRAME_B + 4),
	PAGE(PAGE_ADC),
	GET(M_POS + 2, FRAME_A + 4),
	ENDI(0),

	LABEL(L_OFF),
	LD(R0, M_CTL_SET), OUT(B4, R0, CONTROL),
	IMM(R0, 0), OUT(B4, R0, SERIAL),
	DELAY(100),			/* a transfer on the bus may still end */
	ENDI(0)
};

/*
 * Interrupt preprocessing. An interrupt goes away when its enable bit in
 * SERIAL is cleared. Set the bit again at once for the next one.
 */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(B4, R0, STATUS), ANDI(R0, STA_DAC1 | STA_DAC2 | STA_ADC),
	SKIPNZ(R0), BR(9),
	IMM(R3, 0),
	MOV(R2, R0), ANDI(R2, STA_DAC1), SKIPZ(R2), ORI(R3, 0x100),
	MOV(R2, R0), ANDI(R2, STA_DAC2), SKIPZ(R2), ORI(R3, 0x200),
	MOV(R2, R0), ANDI(R2, STA_ADC), SKIPZ(R2), ORI(R3, 0x400),
	IN(B4, R1, SERIAL),
	ANDR(R3, R1), MOV(R2, R1), SUBR(R2, R3),	/* R2 = R1 & ~R3 */
	OUT(B4, R2, SERIAL), OUT(B4, R1, SERIAL),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- what the client sees ----------------------------------------------- */

#define EP_DAC1		0		/* also the index in st[] and stream ID */
#define EP_DAC2		1
#define EP_ADC		2
#define ENDPOINTS	3

static const struct {
	udi_ubit8_t	page, frame, count;	/* registers */
	udi_ubit8_t	run;			/* in CONTROL */
	udi_ubit8_t	format;			/* in SERIAL: the shift ... */
	udi_ubit16_t	intr;			/* ... the interrupt ... */
	udi_ubit32_t	clear;			/* ... and what else to clear */
} engines[ENDPOINTS] = {
	/* clear: loop select, pause, and the special modes above */
	{ PAGE_DAC, FRAME_A, DAC1_COUNT, CTL_DAC1, 0, 0x100, 0x2800 | SER_RELOAD },
	{ PAGE_DAC, FRAME_B, DAC2_COUNT, CTL_DAC2, 2, 0x200, 0x5000 | SER_HOLD |
	  SER_STEP_MASK },
	{ PAGE_ADC, FRAME_A, ADC_COUNT, CTL_ADC, 4, 0x400, 0x8000 }
};

static const struct {
	udi_ubit16_t	usage;
	/* inputs: volume registers, and switches in SW1 and SW2 of each side */
	udi_ubit8_t	left, right, sw1[2], sw2[2];
} terminals[] = {
	{ UDI_X_AUDIO_TT_LINE, 0, 0, { 0, 0 }, { 0, 0 } },	/* the output */
	{ UDI_X_AUDIO_TT_MIC, C_MIC, C_MIC, { 0x01, 0x01 }, { 0, 0 } },
	{ UDI_X_AUDIO_TT_LINE, C_LINE, C_LINE + 1, { 0x10, 0x08 }, { 0, 0 } },
	{ UDI_X_AUDIO_TT_CD, C_CD, C_CD + 1, { 0x04, 0x02 }, { 0, 0 } },
	{ UDI_X_AUDIO_TT_LEGACY, C_AUX, C_AUX + 1, { 0, 0 }, { 0x10, 0x08 } }
};
#define TERMINALS	NELEM(terminals)
#define T_OUT		0
#define T_MIC		1
#define INPUTS		(((1UL << TERMINALS) - 1) & ~1UL)

#define STEP		512		/* 2 dB */
#define STEPS		31		/* of attenuation */
enum { V_MASTER, V_DAC1, V_DAC2, V_ADC, VOLUMES };
/* a volume and a mute control for each, then the input selection */
#define CTL_INPUT	(2 * VOLUMES)
#define CONTROLS	(CTL_INPUT + 1)

static const struct {
	udi_ubit8_t	kind, target;
	udi_sbit16_t	top;		/* 1/256 dB, without attenuation */
} volumes[VOLUMES] = {
	{ UDI_X_AUDIO_TGT_TERMINAL, T_OUT, 0 },
	{ UDI_X_AUDIO_TGT_ENDPOINT, EP_DAC1, 6 * STEP },
	{ UDI_X_AUDIO_TGT_ENDPOINT, EP_DAC2, 6 * STEP },
	{ UDI_X_AUDIO_TGT_ENDPOINT, EP_ADC, 6 * STEP }
};

/* ---- state -------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_ubit8_t	*ring;
	udi_ubit32_t	bus;
	udi_dma_handle_t dmah;

	udi_boolean_t	open, running;
	udi_boolean_t	failed, drained;	/* reasons to halt it */
	udi_ubit8_t	mode;		/* bit 0: stereo, bit 1: 16 bits */
	udi_ubit8_t	frame;		/* bytes */
	udi_ubit32_t	clock;		/* its bits in CONTROL */
	udi_ubit32_t	rate, frames, periods;	/* frames of a period */

	udi_x_audio_data_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_head, q_n;
	udi_ubit8_t	loaded;		/* playback: so many are in the ring */
	udi_ubit32_t	slot;		/* the period the engine is in */
	udi_ubit32_t	ahead;		/* playback: periods from there on that
					 * hold data, or are left silent */
	udi_ubit32_t	pend;		/* capture: full, not copied yet */
	udi_boolean_t	has[PERIODS_MAX];	/* playback: data, not silence */
	udi_boolean_t	copying;	/* capture: udi_buf_write() runs */
	udi_boolean_t	torn;		/* and its source was overwritten */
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

enum { SIO_NONE, SIO_INIT, SIO_CODEC, SIO_PREPARE, SIO_GO, SIO_HALT, SIO_LOOK, SIO_OFF };
enum { CH_NONE, CH_BOUND, CH_UNBINDING };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*sio_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_boolean_t	have_regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;		/* trans memory */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	up, leaving;

	int		sio;
	stream_t	*sio_st;
	udi_boolean_t	servicing, look;
	udi_boolean_t	timer_on, ticked;
	udi_boolean_t	irq_seen, progress;	/* since the last tick */
	udi_boolean_t	no_irq;		/* reported */
	udi_ubit8_t	quiet;		/* ticks with progress, but no interrupt */
	udi_ubit32_t	n_intr;

	/* the codec */
	udi_ubit8_t	att[VOLUMES][2];	/* steps of attenuation */
	udi_ubit8_t	mute[VOLUMES], input;
	udi_ubit8_t	want[CODEC_REGS];
	udi_ubit16_t	have[CODEC_REGS];	/* 0x100: unknown */
	udi_ubit8_t	codec_reg;
	udi_boolean_t	codec_stuck;	/* until the next request */

	stream_t	st[ENDPOINTS];

	int		child;
	udi_x_audio_stream_cb_t *op_q[MAX_REQ], *op;
	udi_ubit8_t	op_head, op_n;
	udi_ubit8_t	op_step;
	udi_ubit8_t	op_mask;	/* START: these streams, not prepared yet */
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

static int
index_of(rdata_t *rd, stream_t *st)
{
	return (int)(st - rd->st);
}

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
			back = (st->pend - 1) * st->frames;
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
	st->pend = 0;
	st->ended = st->discont = FALSE;
	while (st->q_n > 0)
		data_ack(st, data_pop(st), status, 0);
}

/* ---- the ring ----------------------------------------------------------- */

static udi_ubit8_t *
period_mem(stream_t *st, udi_ubit32_t slot)
{
	return st->ring + slot * st->frames * st->frame;
}

/* Zero for 16 bits, the middle for 8. */
static void
silence(stream_t *st, udi_ubit32_t slot, udi_ubit32_t periods)
{
	udi_memset(period_mem(st, slot), (st->mode & 2) ? 0 : 0x80,
		   periods * st->frames * st->frame);
}

/* Playback: queued frames into the free periods, in order. If there are none,
 * the engine is in a silent period, and may be close to the next: leave that
 * one silent as well, unless the ring is too short. */
static void
load(stream_t *st)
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
			udi_buf_read(cb->buf, 0, cb->buf->buf_size, period_mem(st, slot));
		st->has[slot] = TRUE;
		st->ahead++;
		st->loaded++;
	}
	if (st->ahead == 0)			/* it is about to start */
		st->ahead = 1;
	udi_dma_mem_barrier(st->dmah);
}

static void cap_copied(udi_cb_t *gcb, udi_buf_t *buf);

static void
cap_copy(rdata_t *rd, stream_t *st)
{
	udi_x_audio_data_cb_t *cb;
	udi_ubit32_t slot;

	if (st->copying || st->pend == 0 || st->q_n == 0)
		return;
	cb = st->q[st->q_head];
	st->copying = TRUE;
	st->torn = FALSE;
	slot = (st->slot + st->periods - st->pend) % st->periods;
	udi_dma_mem_barrier(st->dmah);
	/* may call back before it returns: nothing after this */
	udi_buf_write(cap_copied, UDI_GCB(cb), period_mem(st, slot),
		      st->frames * st->frame, cb->buf, 0,
		      cb->buf != NULL ? cb->buf->buf_size : 0, rd->path);
}

static void
cap_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	stream_t *st = &rd->st[EP_ADC];
	udi_x_audio_data_cb_t *cb = UDI_MCB(gcb, udi_x_audio_data_cb_t);

	cb->buf = buf;
	st->copying = FALSE;
	if (!st->torn) {
		data_ack(st, data_pop(st), UDI_OK, st->frames);
		st->pend--;
	}
	cap_copy(rd, st);
	pump(rd);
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

/* Playback: the engine has finished n periods. */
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
			silence(st, slot, 1);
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

/* Capture: the engine has filled n periods. The oldest may be overwritten. */
static void
filled(rdata_t *rd, stream_t *st, udi_ubit32_t n)
{
	udi_ubit32_t lost;

	move(st, n);
	st->pend += n;
	if (st->pend >= st->periods) {
		lost = st->pend - (st->periods - 1);
		st->pend = st->periods - 1;
		st->torn = TRUE;
		xrun(rd, st, lost * st->frames);
	}
}

/* Look at an engine's position. */
static void
service(rdata_t *rd, stream_t *st, udi_ubit32_t pos)
{
	udi_ubit32_t dwords = st->periods * st->frames * st->frame / 4;
	udi_ubit32_t ring = st->periods * st->frames;
	udi_ubit32_t at, n, went, could, ms;

	at = pos >> 16;
	if (at == dwords)			/* about to wrap */
		at = 0;
	if ((pos & 0xFFFF) != dwords - 1 || at > dwords) {
		if (!st->failed)
			udi_debug_printf("udi_es1370: stream %d: bad position %08x\n",
					 index_of(rd, st), (unsigned)pos);
		st->failed = TRUE;
		return;
	}
	at = at * 4 / st->frame;		/* in frames */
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
		udi_debug_printf("udi_es1370: stream %d stands still\n", index_of(rd, st));
		st->failed = TRUE;
	}

	st->part = at % st->frames;
	if (st == &rd->st[EP_ADC]) {
		if (n > 0)
			filled(rd, st, n);
		cap_copy(rd, st);
		return;
	}
	played(rd, st, n);
	load(st);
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
		udi_debug_printf("udi_es1370: no interrupts, polling\n");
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
	udi_ubit32_t ms, best = 0;
	udi_time_t t;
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
	if (best == 0)
		return;
	best = best < TICK_MIN ? TICK_MIN : best > TICK_MAX ? TICK_MAX : best;
	t.seconds = 0;
	t.nanoseconds = best * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(tick, rd->timer_gcb, t);
}

/* ---- the registers ------------------------------------------------------ */

static void sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status,
		     udi_ubit16_t result);

static void
sio(rdata_t *rd, int what, udi_index_t label, stream_t *st)
{
	udi_assert(rd->sio == SIO_NONE);
	rd->sio = what;
	rd->sio_st = st;
	udi_pio_trans(sio_done, rd->sio_gcb, rd->regs, label, NULL, rd->mem);
}

static void
halt(rdata_t *rd, stream_t *st)
{
	int i = index_of(rd, st);

	rd->mem[M_CTL_KEEP] = 0xFFFFFFFFUL - engines[i].run;
	rd->mem[M_SER_KEEP] = 0xFFFFFFFFUL - engines[i].intr;
	rd->mem[M_CTL_SET] = rd->mem[M_SER_SET] = 0;
	sio(rd, SIO_HALT, L_HALT, st);
}

/* Fill the ring and tell the engine about it. */
static void
prepare(rdata_t *rd, stream_t *st)
{
	int e = index_of(rd, st);
	udi_ubit32_t *m = rd->mem;
	unsigned i;

	st->slot = st->ahead = st->pend = 0;
	st->loaded = 0;
	st->pos_hi = st->pos_lo = st->part = 0;
	st->ended = st->discont = FALSE;
	for (i = 0; i < PERIODS_MAX; i++)
		st->has[i] = FALSE;
	silence(st, 0, st->periods);
	if (e != EP_ADC)
		load(st);
	else
		udi_dma_mem_barrier(st->dmah);

	m[M_PAGE] = engines[e].page;
	m[M_FRAME] = engines[e].frame;
	m[M_ADDR] = st->bus;
	m[M_SIZE] = st->periods * st->frames * st->frame / 4 - 1;
	m[M_CNTREG] = engines[e].count;
	m[M_COUNT] = st->frames - 1;
	m[M_SER_KEEP] = 0xFFFFFFFFUL - (engines[e].clear | engines[e].intr |
					3UL << engines[e].format);
	m[M_SER_SET] = engines[e].intr | (udi_ubit32_t)st->mode << engines[e].format;
	if (e == EP_DAC2)
		m[M_SER_SET] |= ((st->mode & 2) ? 2UL : 1UL) << SER_STEP_SHIFT;
	m[M_CTL_KEEP] = 0xFFFFFFFFUL - (e == EP_DAC1 ? CTL_DAC1_MASK : CTL_DIV_MASK);
	m[M_CTL_SET] = st->clock;
	sio(rd, SIO_PREPARE, L_PREPARE, st);
}

/* Write the next codec register that differs. 0: there is none. */
static int
codec_sync(rdata_t *rd)
{
	int i;

	for (i = 0; i < CODEC_REGS && rd->have[i] == rd->want[i]; i++)
		;
	if (i == CODEC_REGS)
		return 0;
	rd->codec_reg = (udi_ubit8_t)i;
	rd->mem[M_CODEC] = (udi_ubit32_t)i << 8 | rd->want[i];
	sio(rd, SIO_CODEC, L_CODEC, NULL);
	return 1;
}

static void
sio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->sio, i;
	stream_t *st;

	(void)buf;
	if (status != UDI_OK)
		result = 1;
	rd->sio = SIO_NONE;
	switch (was) {
	case SIO_INIT:
		bring(rd, result);
		return;
	case SIO_CODEC:
		if (result == 0)
			rd->have[rd->codec_reg] = (udi_ubit16_t)(rd->mem[M_CODEC] & 0xFF);
		if (!rd->up) {
			bring(rd, result);
			return;
		}
		rd->codec_stuck = result != 0;
		break;
	case SIO_GO:
		for (i = 0; i < ENDPOINTS; i++) {
			st = &rd->st[i];
			if (!(rd->mem[M_CTL_SET] & engines[i].run))
				continue;
			st->running = TRUE;
			st->looked = st->moved = udi_time_current();
			st->still = 0;
		}
		start_tick(rd);
		break;
	case SIO_HALT:
		rd->servicing = TRUE;		/* pump() would reuse mem[] */
		if (result == 0)
			service(rd, rd->sio_st, rd->mem[M_POS + index_of(rd, rd->sio_st)]);
		rd->servicing = FALSE;
		rd->sio_st->running = FALSE;
		break;
	case SIO_LOOK:
		rd->servicing = TRUE;
		for (i = 0; i < ENDPOINTS; i++)
			if (rd->st[i].running)
				service(rd, &rd->st[i], rd->mem[M_POS + i]);
		rd->servicing = FALSE;
		if (rd->ticked)
			watch_interrupts(rd);
		start_tick(rd);
		break;
	default:			/* SIO_PREPARE, SIO_OFF */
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
	udi_ubit32_t clock, rate = cb->rate, divider;
	stream_t *st, *other;

	if (cb->endpoint >= ENDPOINTS)
		return UDI_STAT_NOT_UNDERSTOOD;
	st = &rd->st[cb->endpoint];
	if (st->open)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if ((cb->format != UDI_X_AUDIO_FMT_S16 && cb->format != UDI_X_AUDIO_FMT_U8) ||
	    cb->channels < 1 || cb->channels > 2 || cb->flags != 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->endpoint == EP_DAC1) {
		if (rate != 11025 && rate != 22050 && rate != 44100)
			return UDI_STAT_NOT_SUPPORTED;
		clock = (rate == 11025 ? 1UL : rate == 22050 ? 2UL : 3UL) << CTL_DAC1_SHIFT;
	} else {
		if (rate < RATE_MIN || rate > RATE_MAX)
			return UDI_STAT_NOT_SUPPORTED;
		divider = (CRYSTAL + rate / 2) / rate;
		rate = CRYSTAL / divider;
		clock = (divider - 2) << CTL_DIV_SHIFT;
	}
	if (cb->period_frames < PERIOD_MIN || cb->period_frames > PERIOD_MAX ||
	    cb->periods < PERIODS_MIN || cb->periods > PERIODS_MAX)
		return UDI_STAT_NOT_UNDERSTOOD;
	st->mode = (udi_ubit8_t)((cb->channels == 2) |
				 (cb->format == UDI_X_AUDIO_FMT_S16) << 1);
	st->frame = (udi_ubit8_t)(cb->channels * ((st->mode & 2) ? 2 : 1));
	if (cb->period_frames * st->frame % 4 != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	/* DAC2 and the ADC run from one divider. */
	other = &rd->st[cb->endpoint == EP_DAC2 ? EP_ADC : EP_DAC2];
	if (cb->endpoint != EP_DAC1 && other->open && other->clock != clock)
		return UDI_STAT_RESOURCE_UNAVAIL;

	st->open = TRUE;
	st->clock = clock;
	st->rate = cb->rate = rate;		/* what it really is */
	st->frames = cb->period_frames;
	st->periods = cb->periods;
	st->pos_hi = st->pos_lo = st->part = st->xruns = 0;
	st->failed = st->ev_error = FALSE;
	st->ev_xruns = 0;
	st->ev_frames = 0;
	cb->stream = cb->endpoint;
	cb->valid_bits = 0;
	return UDI_OK;
}

/* The streams that a START or START_LINKED names, or 0 and why not. */
static unsigned
start_set(rdata_t *rd, udi_x_audio_stream_cb_t *cb, udi_status_t *status)
{
	udi_ubit32_t set = 1UL << cb->stream;
	int i;

	if (cb->op == UDI_X_AUDIO_ST_START_LINKED)
		set |= cb->link_mask;
	*status = UDI_STAT_NOT_UNDERSTOOD;
	if (set >> ENDPOINTS)
		return 0;
	for (i = 0; i < ENDPOINTS; i++)
		if ((set >> i & 1) && !rd->st[i].open)
			return 0;
	*status = UDI_STAT_INVALID_STATE;
	for (i = 0; i < ENDPOINTS; i++)
		if ((set >> i & 1) && rd->st[i].running)
			return 0;
	return (unsigned)set;
}

/* One after the other, then all at once. TRUE: a PIO list runs, or it waits. */
static udi_boolean_t
start_streams(rdata_t *rd, stream_t *st, udi_x_audio_stream_cb_t *cb)
{
	udi_status_t status;
	unsigned set;
	int i;

	if (rd->op_step == 0) {
		if ((set = start_set(rd, cb, &status)) == 0) {
			op_done(rd, st, status);
			return FALSE;
		}
		/* The ADC has failed, and its last copy still runs: until
		 * cap_copied(), and then stream_failed(). */
		if ((set >> EP_ADC & 1) && rd->st[EP_ADC].copying)
			return TRUE;
		rd->op_mask = (udi_ubit8_t)set;
		rd->op_step = 1;
		cb->link_mask = set;
	}
	for (i = 0; i < ENDPOINTS; i++)
		if (rd->op_mask >> i & 1) {
			rd->op_mask = (udi_ubit8_t)(rd->op_mask & ~(1U << i));
			prepare(rd, &rd->st[i]);
			return TRUE;
		}
	if (rd->op_step == 1) {
		rd->op_step = 2;
		rd->mem[M_CTL_KEEP] = 0xFFFFFFFFUL;
		rd->mem[M_CTL_SET] = 0;
		for (i = 0; i < ENDPOINTS; i++)
			if (cb->link_mask >> i & 1)
				rd->mem[M_CTL_SET] |= engines[i].run;
		sio(rd, SIO_GO, L_CONTROL, NULL);
		return TRUE;
	}
	op_done(rd, st, UDI_OK);
	return FALSE;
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
		if (cb->op > UDI_X_AUDIO_ST_START_LINKED) {
			op_done(rd, NULL, UDI_STAT_NOT_SUPPORTED);
			continue;
		}
		if (cb->op == UDI_X_AUDIO_ST_OPEN) {
			status = open_stream(rd, cb);
			op_done(rd, status == UDI_OK ? &rd->st[cb->endpoint] : NULL, status);
			continue;
		}
		if (cb->stream >= ENDPOINTS || !rd->st[cb->stream].open) {
			op_done(rd, NULL, UDI_STAT_NOT_UNDERSTOOD);
			continue;
		}
		st = &rd->st[cb->stream];
		switch (cb->op) {
		case UDI_X_AUDIO_ST_START:
		case UDI_X_AUDIO_ST_START_LINKED:
			if (start_streams(rd, st, cb))
				return;
			continue;
		case UDI_X_AUDIO_ST_POSITION:
			if (rd->op_step == 0 && st->running) {
				rd->op_step = 1;
				sio(rd, SIO_LOOK, L_LOOK, NULL);
				return;
			}
			op_done(rd, st, UDI_OK);
			continue;
		case UDI_X_AUDIO_ST_DRAIN:
			if (st != &rd->st[EP_ADC]) {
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
				halt(rd, st);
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
				halt(rd, st);
				return;
			}
			if (st->copying)
				return;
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

/* The client leaves: all it still has here goes back, then its unbind cb. */
static void
leave(rdata_t *rd)
{
	udi_x_audio_bind_cb_t *cb = rd->child_cb;
	int i;

	if (rd->st[EP_ADC].copying)
		return;			/* until cap_copied() */
	if (rd->op != NULL)
		op_done(rd, NULL, UDI_STAT_TERMINATED);
	while (rd->op_n > 0) {
		rd->op = rd->op_q[rd->op_head];
		rd->op_head = (udi_ubit8_t)((rd->op_head + 1) % MAX_REQ);
		rd->op_n--;
		op_done(rd, NULL, UDI_STAT_TERMINATED);
	}
	while (rd->ctl_n > 0)
		udi_x_audio_control_ack(rd->ctl_q[--rd->ctl_n], UDI_STAT_TERMINATED);
	for (i = 0; i < ENDPOINTS; i++) {
		drain_end(&rd->st[i], UDI_STAT_TERMINATED);
		data_abort(&rd->st[i], UDI_STAT_TERMINATED);
		rd->st[i].open = rd->st[i].failed = FALSE;
		rd->st[i].ev_error = FALSE;	/* not for the next client */
		rd->st[i].ev_xruns = 0;
	}
	if (rd->ev_n < CLIENT_EVENTS)
		return;			/* until event_res() */
	while (rd->ev_n > 0)
		udi_cb_free(UDI_GCB(rd->ev[--rd->ev_n]));
	rd->child = CH_NONE;
	rd->child_cb = NULL;
	udi_x_audio_unbind_ack(cb);
}

/* All control requests ask for what want[] has, so they end together. */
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

/* Something has changed: start what comes next. */
static void
pump(rdata_t *rd)
{
	udi_boolean_t running = FALSE;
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
			halt(rd, st);
			return;
		}
		running |= st->running;
	}
	if (rd->look && running) {
		rd->look = FALSE;
		sio(rd, SIO_LOOK, L_LOOK, NULL);
		return;
	}
	for (i = 0; i < ENDPOINTS; i++) {
		st = &rd->st[i];
		if (!st->running && !st->copying && st->failed)
			stream_failed(rd, st);
		if (!st->running && st->drained)
			drain_end(st, UDI_OK);
	}
	if (rd->child == CH_UNBINDING) {
		leave(rd);
		return;
	}
	if (!rd->codec_stuck && codec_sync(rd))
		return;
	ctl_end(rd, rd->codec_stuck ? UDI_STAT_HW_PROBLEM : UDI_OK);
	if (rd->sio == SIO_NONE)		/* the client may have called */
		op_run(rd);
}

/* ---- the codec ---------------------------------------------------------- */

static void
codec_values(rdata_t *rd)
{
	static const udi_ubit8_t first[] = { C_MASTER, C_FM, C_VOICE };
	udi_ubit8_t *w = rd->want, att;
	unsigned i, c;

	for (i = 0; i < CODEC_REGS; i++)
		w[i] = i < C_MONO_OUT ? MUTED : 0;
	w[C_MONO_OUT] = MONO_MUTED;
	w[C_POWER] = POWER_ON;
	w[C_OUT_SW1] = OUT_FM;
	w[C_OUT_SW2] = OUT_VOICE;
	for (i = 0; i < NELEM(first); i++)
		for (c = 0; c < 2; c++)
			w[first[i] + c] = (udi_ubit8_t)(rd->att[i][c] | rd->mute[i] << 7);
	/* Of the inputs only the selected one is heard, by the ADC alone. The
	 * microphone has one channel and takes the left volume. */
	i = rd->input;
	att = (udi_ubit8_t)(rd->mute[V_ADC] << 7);
	w[terminals[i].right] = (udi_ubit8_t)(rd->att[V_ADC][1] | att);
	w[terminals[i].left] = (udi_ubit8_t)(rd->att[V_ADC][0] | att);
	w[C_LEFT_SW1] = terminals[i].sw1[0];
	w[C_RIGHT_SW1] = terminals[i].sw1[1];
	w[C_LEFT_SW2] = terminals[i].sw2[0];
	w[C_RIGHT_SW2] = terminals[i].sw2[1];
}

static udi_ubit8_t
from_db(int v, udi_sbit32_t db)
{
	udi_sbit32_t top = volumes[v].top;

	if (db >= top)
		return 0;
	if (db <= top - STEPS * STEP)
		return STEPS;
	return (udi_ubit8_t)((top - db + STEP / 2) / STEP);
}

static void
ctl_values(rdata_t *rd, udi_x_audio_control_cb_t *cb)
{
	int i, v = cb->id / 2, first = cb->op == UDI_X_AUDIO_CTL_INFO ? 0 : cb->first_channel;

	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->value[i] = 0;
	if (cb->id == CTL_INPUT)
		cb->value[0] = rd->input;
	else if (cb->id % 2)
		cb->value[0] = rd->mute[v];
	else
		for (i = first; i < 2; i++)
			cb->value[i - first] = volumes[v].top -
					       (udi_sbit32_t)rd->att[v][i] * STEP;
}

static void
ctl_info(udi_x_audio_control_cb_t *cb)
{
	int v = cb->id / 2;

	cb->flags = UDI_X_AUDIO_CF_READ | UDI_X_AUDIO_CF_WRITE;
	cb->n_values = 1;
	cb->min = 0;
	cb->max = cb->step = 1;
	cb->label_msg = cb->reserved = 0;
	if (cb->id == CTL_INPUT) {
		cb->usage = UDI_X_AUDIO_CU_INPUT_SELECT;
		cb->type = UDI_X_AUDIO_CT_ENUM;
		cb->target_kind = UDI_X_AUDIO_TGT_ENDPOINT;
		cb->target = EP_ADC;
		cb->max = 31;		/* a terminal ID, see the interface */
		return;
	}
	cb->target_kind = volumes[v].kind;
	cb->target = volumes[v].target;
	if (cb->id % 2) {
		cb->usage = UDI_X_AUDIO_CU_MUTE;
		cb->type = UDI_X_AUDIO_CT_BOOL;
		return;
	}
	cb->usage = UDI_X_AUDIO_CU_VOLUME;
	cb->type = UDI_X_AUDIO_CT_DB;
	cb->flags |= UDI_X_AUDIO_CF_PER_CHANNEL;
	cb->n_values = 2;
	cb->min = volumes[v].top - STEPS * STEP;
	cb->max = volumes[v].top;
	cb->step = STEP;
}

static void
ctl_set(rdata_t *rd, udi_x_audio_control_cb_t *cb)
{
	int i, v = cb->id / 2;

	if (cb->id == CTL_INPUT)
		rd->input = (udi_ubit8_t)cb->value[0];
	else if (cb->id % 2)
		rd->mute[v] = cb->value[0] != 0;
	else
		for (i = cb->first_channel; i < 2; i++)
			rd->att[v][i] = from_db(v, cb->value[i - cb->first_channel]);
	codec_values(rd);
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

/* ---- bind, in the order of the functions -------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_es1370: bind failed: %s\n", why);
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
	rd->regs = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	rd->mem[M_CTL_SET] = CTL_CODEC;
	rd->mem[M_ADDR] = rd->st[EP_ADC].bus + RING_SIZE;
	sio(rd, SIO_INIT, L_INIT, NULL);
}

static void
got_ring(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	 udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;
	stream_t *st = rd->st;

	(void)gap;
	(void)single;
	(void)must_swap;		/* the driver never looks at samples */
	while (st->ring != NULL)
		st++;
	if (mem == NULL) {
		bind_fail(rd, "no DMA memory", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	st->ring = mem;
	st->dmah = h;
	if (!(sg->scgth_format & UDI_SCGTH_32) || sg->scgth_num_elements != 1) {
		bind_fail(rd, "DMA memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	st->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (st < &rd->st[ENDPOINTS - 1])
		udi_dma_mem_alloc(got_ring, gcb, rd->constraints, UDI_DMA_IN | UDI_DMA_OUT |
				  UDI_DMA_LITTLE_ENDIAN, 1, RING_SIZE + PHANTOM_SIZE, 0);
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
	udi_dma_mem_alloc(got_ring, gcb, constraints, UDI_DMA_IN | UDI_DMA_OUT |
			  UDI_DMA_LITTLE_ENDIAN, 1, RING_SIZE + PHANTOM_SIZE, 0);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 4 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED }
	};
	rdata_t *rd = gcb->context;

	rd->regs = h;
	rd->have_regs = TRUE;
	udi_dma_constraints_attr_set(got_constraints, gcb, rd->constraints, attrs,
				     NELEM(attrs), 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(regs_mapped, gcb, UDI_PCI_BAR_0, 0, REGS_SIZE, trans_list,
		    NELEM(trans_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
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
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h);

/* After L_INIT, and then after a write to each codec register. */
static void
bring(rdata_t *rd, udi_ubit16_t result)
{
	int i;

	if (result != 0) {
		bind_fail(rd, rd->want[C_POWER] ? "the codec stays busy" :
			  "no such controller", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (rd->want[C_POWER] == 0) {
		/* All at 0 dB, but muted. */
		for (i = 0; i < VOLUMES; i++) {
			rd->att[i][0] = rd->att[i][1] = from_db(i, 0);
			rd->mute[i] = 1;
		}
		rd->input = T_MIC;
		codec_values(rd);
		for (i = 0; i < CODEC_REGS; i++)
			rd->have[i] = 0x100;
		rd->have[C_POWER] = POWER_ON;
	}
	if (!codec_sync(rd))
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

/* The child has gone, so no stream is open. Comes here again after L_OFF. */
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
		rd->mem[M_CTL_SET] = (CRYSTAL / 44100 - 2) << CTL_DIV_SHIFT | CTL_NO_SERR;
		sio(rd, SIO_OFF, L_OFF, NULL);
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

	for (i = 0; i < ENDPOINTS; i++)
		if (rd->st[i].ring != NULL)
			udi_dma_free(rd->st[i].dmah);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	udi_pio_unmap(rd->regs);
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
	udi_debug_printf("udi_es1370: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_x_audio provider ----------------------------------------------- */

#define FUNCTION_ID	0x12745000UL	/* the PCI IDs */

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
	cb->function_rev = cb->subsystem_id = 0;
	cb->n_endpoints = ENDPOINTS;
	cb->n_terminals = TERMINALS;
	cb->n_controls = CONTROLS;
	cb->flags = 0;
	cb->bus_type = UDI_X_AUDIO_BUS_UNKNOWN;	/* there is none for PCI */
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

	if (cb->id >= ENDPOINTS) {
		udi_x_audio_endpoint_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	cb->direction = cb->id == EP_ADC ? UDI_X_AUDIO_DIR_CAPTURE : UDI_X_AUDIO_DIR_PLAYBACK;
	cb->excl_group = 0;
	cb->formats = 1UL << UDI_X_AUDIO_FMT_U8 | 1UL << UDI_X_AUDIO_FMT_S16;
	cb->valid_bits_max = 16;
	cb->channels_min = 1;
	cb->channels_max = 2;
	cb->n_fmtsets = 0;
	/* DAC1's fourth rate, 5512.5 Hz, cannot be expressed. */
	cb->rates = UDI_X_AUDIO_RATE_11025 | UDI_X_AUDIO_RATE_22050 | UDI_X_AUDIO_RATE_44100;
	cb->rate_min = cb->rate_max = 0;
	cb->clock_domain = UDI_X_AUDIO_CLK_OWN;
	cb->clock_flags = 0;
	if (cb->id != EP_DAC1) {
		/* those that the divider meets, and near all others */
		cb->rates |= UDI_X_AUDIO_RATE_CONT;
		cb->rate_min = RATE_MIN;
		cb->rate_max = RATE_MAX;
		cb->clock_domain = 1;
		cb->clock_flags = UDI_X_AUDIO_CLKF_RATE_LOCKED;
	}
	for (i = 0; i < UDI_X_AUDIO_CH_MAX; i++)
		cb->chmap[i] = UDI_X_AUDIO_CH_NONE;
	cb->chmap[0] = UDI_X_AUDIO_CH_FL;
	cb->chmap[1] = UDI_X_AUDIO_CH_FR;
	cb->terminals = cb->id == EP_ADC ? INPUTS : 1UL << T_OUT;
	cb->period_min = PERIOD_MIN;
	cb->period_max = PERIOD_MAX;
	cb->period_align = 4;
	cb->periods_max = PERIODS_MAX;
	cb->ep_flags = 0;
	cb->hw_delay = cb->ext_delay_ns = 0;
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
	cb->usage = terminals[cb->id].usage;
	cb->flags = UDI_X_AUDIO_TF_PRESENT;
	cb->sequence = 0;
	cb->color = 0xFFFFFFFFUL;
	cb->jack_control = UDI_X_AUDIO_NONE;
	cb->group = 0;
	cb->endpoints = cb->id == T_OUT ? 1UL << EP_DAC1 | 1UL << EP_DAC2 : 1UL << EP_ADC;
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
	else if (cb->id >= CONTROLS ||
		 (cb->op != UDI_X_AUDIO_CTL_INFO && cb->first_channel != 0 &&
		  (cb->first_channel > 1 || cb->id == CTL_INPUT || cb->id % 2)))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->op == UDI_X_AUDIO_CTL_SET) {
		if (cb->id == CTL_INPUT &&
		    (cb->value[0] <= T_OUT || cb->value[0] >= (udi_sbit32_t)TERMINALS))
			st = UDI_STAT_NOT_UNDERSTOOD;
		else if (rd->ctl_n == MAX_REQ)
			st = UDI_STAT_BUSY;
		else
			ctl_set(rd, cb);
	} else if (cb->op == UDI_X_AUDIO_CTL_INFO)
		ctl_info(cb);
	if (st == UDI_OK)
		ctl_values(rd, cb);
	if (st != UDI_OK || cb->op != UDI_X_AUDIO_CTL_SET) {
		udi_x_audio_control_ack(cb, st);
		return;
	}
	rd->ctl_q[rd->ctl_n++] = cb;
	rd->codec_stuck = FALSE;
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
	stream_t *st = cb->stream < ENDPOINTS ? &rd->st[cb->stream] : NULL;
	udi_size_t len = cb->buf != NULL ? cb->buf->buf_size : 0, full;
	udi_status_t status = UDI_OK;

	if (rd->child != CH_BOUND)
		status = UDI_STAT_TERMINATED;
	else if (st == NULL || !st->open ||
		 cb->dir != (cb->stream == EP_ADC ? UDI_X_AUDIO_DIR_CAPTURE :
			     UDI_X_AUDIO_DIR_PLAYBACK))
		status = UDI_STAT_NOT_UNDERSTOOD;
	else if (st->draining != NULL)
		status = UDI_STAT_INVALID_STATE;
	else if (cb->stream != EP_ADC) {
		full = st->frames * st->frame;
		if ((cb->flags & UDI_X_AUDIO_DF_LAST) ? len > full || len % st->frame != 0 :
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
	if (st->running) {		/* where is the engine now? */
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
		attr_string(&a[3], "identifier", "12745000");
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
