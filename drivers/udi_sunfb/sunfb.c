/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sunfb/sunfb.c -- UDI display driver for the frame buffers TCX, S24
 * and cgthree of Sun's SPARCstations, a udi_x_display provider. See
 * PROVENANCE.md. One region, strict C90.
 *
 * The picture is in memory of the card, in a format that udi_x_display does not
 * have: 8 bits through a palette, or 24 bits in the order blue, green, red. So a
 * client cannot map it. Pixels come with flush_req in one of the formats of the
 * interface, and the driver converts them. With 8 bits it loads a palette of its
 * own at a modeset and picks the nearest colour.
 *
 * The PROM has set the video timing, for the one resolution that it reports.
 * The driver keeps both.
 *
 * Requests are served one at a time in order. set_control() brings the control
 * register in line with the fields that say what is wanted, and reads it back.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_display.h>
#include "sunfb_hw.h"

#define META_BUS	1
#define META_DISP	2

#define OPS_BUS		1
#define OPS_DISP	2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_DISP_EVENT	5
#define CB_GCB		6

#define INTR_CBS	4
#define EVENT_CBS	2		/* events with the client */
#define QUEUE		8		/* requests accepted at once */

#define MAX_WIDTH	2048
#define MAX_HEIGHT	2048
#define PIECE		512		/* pixels converted at once */
#define FILL_WORDS	2048		/* cleared by one trans list */
#define FILL_STIPPLES	1024

/* ---- trans lists ---------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define B8	UDI_PIO_8BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define IMM8(r, v)	{ UDI_PIO_LOAD_IMM + (r), B8, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define NEXT(n)		ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(n)
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define WORD(n, rd)	IMM(R6, 4 * (n)), LDM(R6, rd)
#define REP(op, size, mode, mem, mstride, pio, pstride, count) \
	{ (op), (size), UDI_PIO_REP_ARGS(mode, mem, mstride, pio, pstride, count) }

/*
 * Registers: a script of entries { operation, register, value } in the memory.
 * R6 is the place in it, R0 the operation, R1 the register, R2 the value.
 */
enum { OP_END, OP_W32, OP_R32, OP_W8, OP_R8 };
#define MAX_ENTRIES	16

static udi_pio_trans_t script_list[] = {
	IMM(R6, 0),
	LABEL(1),
	LDM(R6, R0), ADDI(R6, 4), LDM(R6, R1), ADDI(R6, 4), LDM(R6, R2),
	SKIPNZ(R0), ENDI(0),
	NEXT(2), NEXT(3), NEXT(4),
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B1, R1 }, BR(5),
	LABEL(2),
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, ADDI(R6, 4), BR(1),
	LABEL(3),
	{ UDI_PIO_IN_IND + R2, B4, R1 }, BR(5),
	LABEL(4),
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, ADDI(R6, 4), BR(1),
	LABEL(5),
	STM(R6, R2), ADDI(R6, 4), BR(1)
};

/* The palette from its first colour on: word 0 is the number of words. */
static udi_pio_trans_t palette_list[] = {
	WORD(0, R0),
	IMM(R1, 0), { UDI_PIO_OUT + UDI_PIO_DIRECT + R1, B4, DAC_ADDR },
	IMM(R1, 4), IMM(R2, DAC_CMAP),
	REP(UDI_PIO_REP_OUT_IND, B4, UDI_PIO_MEM, R1, 1, R2, 0, R0),
	ENDI(0)
};
#define PALETTE_WORDS	(256 * 3)
#define MEM_SIZE	(4 * (1 + PALETTE_WORDS))

/*
 * The picture. PIX_COPY writes up to three bytes, words, and up to three bytes.
 * Memory accesses have to be aligned, and a rectangle need not be.
 */
#define PIX_COPY	0
#define PIX_FILL	1
#define PIX_READ	2
#define M_AT		0		/* where in the picture */
#define M_HEAD		1		/* number of bytes, */
#define M_WORDS		2		/* words */
#define M_TAIL		3		/* and bytes */
#define M_HEAD_DATA	4
#define M_TAIL_DATA	5
#define M_DATA		6

static udi_pio_trans_t pixel_list[] = {
	WORD(M_AT, R3),
	WORD(M_HEAD, R0), IMM(R1, 4 * M_HEAD_DATA),
	REP(UDI_PIO_REP_OUT_IND, B1, UDI_PIO_MEM, R1, 1, R3, 1, R0),
	{ UDI_PIO_ADD + R3, B4, R0 },
	WORD(M_WORDS, R0), IMM(R1, 4 * M_DATA),
	REP(UDI_PIO_REP_OUT_IND, B4, UDI_PIO_MEM, R1, 1, R3, 1, R0),
	{ UDI_PIO_ADD + R3, B4, R0 }, { UDI_PIO_ADD + R3, B4, R0 },
	{ UDI_PIO_ADD + R3, B4, R0 }, { UDI_PIO_ADD + R3, B4, R0 },
	WORD(M_TAIL, R0), IMM(R1, 4 * M_TAIL_DATA),
	REP(UDI_PIO_REP_OUT_IND, B1, UDI_PIO_MEM, R1, 1, R3, 1, R0),
	ENDI(0),
	LABEL(PIX_FILL),			/* M_WORDS words of zero */
	WORD(M_AT, R3), WORD(M_WORDS, R0), IMM(R1, 0),
	REP(UDI_PIO_REP_OUT_IND, B4, UDI_PIO_DIRECT, R1, 0, R3, 1, R0),
	ENDI(0),
	LABEL(PIX_READ),			/* one word */
	WORD(M_AT, R3), IMM(R6, 4 * M_DATA),
	{ UDI_PIO_IN_IND + R1, B4, R3 }, STM(R6, R1),
	ENDI(0)
};

/* Black, for M_WORDS times 32 pixels. The second one is for an S24. */
#define STIPPLE(black) \
	IMM8(R2, 0xFFFF), IMM8(R2, 0xFFFF), IMM8(R2, 0), IMM8(R2, (black)), \
	BR(8)
static udi_pio_trans_t stipple_list[] = {
	STIPPLE(STIP_BLACK),
	LABEL(1),
	STIPPLE(STIP_BLACK_24),
	LABEL(8),
	WORD(M_AT, R3), WORD(M_WORDS, R0),
	LABEL(9),
	SKIPNZ(R0), ENDI(0),
	{ UDI_PIO_OUT_IND + R2, B8, R3 },
	ADDI(R3, STIP_STEP), ADDI(R0, MINUS(1)), BR(9)
};

/* Interrupt preprocessing for the cgthree: clear a pending vertical blank and
 * hand it to the region. If there is none, the interrupt is somebody else's. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B1, CG3_STATUS },
	{ UDI_PIO_AND_IMM + R0, B2, STATUS_INTR },
	{ UDI_PIO_CSKIP + R0, B2, UDI_PIO_NZ }, BR(9),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B1, CG3_STATUS },
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data ------------------------------------------------------------------ */

/* Kinds of client requests. */
enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

/* What the PROM says about the device: the attributes in this order. */
enum { A_COMPATIBLE, A_WIDTH, A_HEIGHT, A_LINEBYTES, A_8BIT, A_NREG, A_REG0,
       A_REG1, A_REG2, A_REG5, A_NIRQ, N_ATTRS };

/* The mappings, in the order in which they are made. */
enum { P_REGS, P_INTR, P_DAC, P_PIXELS, P_STIPPLE, N_PIO };

struct rdata;
typedef void step_t(struct rdata *rd, udi_status_t st);

typedef struct rdata {
	udi_init_context_t init_context;
	udi_channel_event_cb_t *bound_cb;	/* the bind in progress */
	udi_cb_t	*bus_gcb;		/* the bus bind cb */
	udi_mgmt_cb_t	*unbind;
	udi_boolean_t	running;		/* bound, not yet unbinding */
	udi_ubit8_t	attr;			/* the one being read */
	udi_ubit8_t	attr_value[64];
	udi_ubit32_t	prom[N_ATTRS];		/* a string: 1 for "cgthree" */

	/* resources */
	udi_pio_handle_t pio[N_PIO];
	udi_ubit8_t	mapping;		/* the one being made */
	udi_ubit32_t	*mem;			/* for the trans lists */
	udi_ubit8_t	*pixels;		/* a piece from the client */
	udi_cb_t	*io_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cbs;

	/* the card */
	udi_boolean_t	cg3, s24;
	udi_ubit32_t	w, h, line;		/* line: bytes in its memory */
	udi_ubit32_t	size;			/* of the picture there */
	udi_ubit32_t	control;		/* the PROM's other bits */
	udi_boolean_t	prom_video;		/* it has the video on */
	udi_ubit8_t	timing[N_TIMING];	/* cgthree */
	udi_boolean_t	intr_on;		/* it may interrupt */

	/* the engine */
	step_t		*io_done, *control_done, *fill_done, *light_done;
	udi_ubit16_t	entries;		/* of the script */
	udi_ubit32_t	fill_at, fill_left;
	udi_boolean_t	clear;			/* light() also clears the picture */
	udi_status_t	failure;		/* while the failed step is undone */

	/* What is wanted. Until the first modeset it is what the PROM shows. */
	udi_boolean_t	ours;
	udi_boolean_t	lit, dpms_off;
	udi_boolean_t	vblank_on;
	udi_ubit8_t	fmt;

	/* client requests: q[0] is being served if `serving' */
	udi_cb_t	*q[QUEUE];
	udi_ubit8_t	qk[QUEUE];
	udi_ubit8_t	qn;
	udi_boolean_t	serving;
	udi_ubit32_t	fl_rect, fl_row, fl_col, fl_at;	/* flush in progress */

	udi_boolean_t	child_bound;
	udi_x_display_bind_cb_t *child_unbind;

	/* events */
	udi_x_display_event_cb_t *event[EVENT_CBS];
	udi_ubit8_t	n_events;		/* here */
	udi_ubit8_t	n_event_cbs;		/* in all */
	udi_ubit32_t	frame_lo, frame_hi;

	/* power management */
	udi_mgmt_cb_t	*pm_cb;
	udi_ubit8_t	pm_op;
	udi_boolean_t	busy;			/* with that, or with an unbind */
	udi_boolean_t	suspended;
	udi_boolean_t	state_lost;		/* the client does not know yet */

	udi_ubit32_t	n_intr;
} rdata_t;

static void kick(rdata_t *rd);
static void tell_state_lost(rdata_t *rd);

/* ---- engine ----------------------------------------------------------------------- */

static void
trans_ended(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	rd->io_done(rd, st);
}

static void
run(rdata_t *rd, int pio, udi_index_t label, step_t *done)
{
	rd->io_done = done;
	udi_pio_trans(trans_ended, rd->io_gcb, rd->pio[pio], label, NULL, rd->mem);
}

static void
begin(rdata_t *rd)
{
	rd->entries = 0;
}

static void
entry(rdata_t *rd, udi_ubit32_t op, udi_ubit32_t reg, udi_ubit32_t v)
{
	udi_ubit32_t *e = rd->mem + 3 * rd->entries++;

	udi_assert(rd->entries <= MAX_ENTRIES);
	e[0] = op;
	e[1] = reg;
	e[2] = v;
}

#define VALUE(rd, i)	((rd)->mem[3 * (i) + 2])

static void
run_script(rdata_t *rd, step_t *done)
{
	rd->mem[3 * rd->entries] = OP_END;
	run(rd, P_REGS, 0, done);
}

/* ---- the control register ----------------------------------------------------------- */

static udi_ubit32_t
wanted_control(rdata_t *rd)
{
	udi_boolean_t video = !rd->suspended &&
		(rd->ours ? rd->lit && !rd->dpms_off : rd->prom_video);

	if (rd->cg3)
		return rd->control | (video ? CTRL_VIDEO : 0) |
		       (video && rd->vblank_on ? CTRL_IENAB : 0);
	return rd->control | (video ? MISC_VIDEO : MISC_VSYNC_OFF | MISC_HSYNC_OFF);
}

static void
control_set(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t mask = rd->cg3 ? CTRL_VIDEO | CTRL_IENAB : MISC_VIDEO;

	if (st == UDI_OK && ((VALUE(rd, 1) ^ wanted_control(rd)) & mask)) {
		udi_debug_printf("sunfb: control register 0x%x, not 0x%x\n",
				 (unsigned)VALUE(rd, 1),
				 (unsigned)wanted_control(rd));
		st = UDI_STAT_HW_PROBLEM;
	}
	rd->control_done(rd, st);
}

static void
set_control(rdata_t *rd, step_t *done)
{
	rd->control_done = done;
	rd->intr_on = rd->cg3 && (wanted_control(rd) & CTRL_IENAB);
	begin(rd);
	if (rd->cg3) {
		entry(rd, OP_W8, CG3_CTRL, wanted_control(rd));
		entry(rd, OP_R8, CG3_CTRL, 0);
		/* nobody would clear what is pending from before */
		if (!rd->intr_on)
			entry(rd, OP_W8, CG3_STATUS, STATUS_INTR);
	} else {
		entry(rd, OP_W32, THC_MISC, wanted_control(rd));
		entry(rd, OP_R32, THC_MISC, 0);
	}
	run_script(rd, control_set);
}

/* ---- black ---------------------------------------------------------------------------- */

static void
fill_next(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t n = rd->cg3 ? FILL_WORDS : FILL_STIPPLES;

	if (st != UDI_OK || rd->fill_left == 0) {
		rd->fill_done(rd, st);
		return;
	}
	if (n > rd->fill_left)
		n = rd->fill_left;
	rd->mem[M_AT] = rd->fill_at;
	rd->mem[M_WORDS] = n;
	rd->fill_left -= n;
	rd->fill_at += n * (rd->cg3 ? 4 : STIP_STEP);
	if (rd->cg3)
		run(rd, P_PIXELS, PIX_FILL, fill_next);
	else
		run(rd, P_STIPPLE, rd->s24 ? 1 : 0, fill_next);
}

/* An S24 also gets the control bits that make it show the 24-bit planes. */
static void
fill(rdata_t *rd, step_t *done)
{
	udi_ubit32_t pixels = rd->s24 ? rd->size / 4 : rd->size;

	rd->fill_done = done;
	rd->fill_at = 0;
	rd->fill_left = rd->cg3 ? rd->size / 4 : pixels / STIP_PIXELS;
	fill_next(rd, UDI_OK);
}

/* ---- colours ------------------------------------------------------------------------------ */

/*
 * The palette: six steps each of red, green and blue, then 40 greys. A cube alone
 * would show grey text and shades in four steps.
 */
#define CUBE		216
#define GREYS		40

static udi_ubit32_t
nearest(udi_ubit32_t v, udi_ubit32_t steps)	/* v is 0 to 255 */
{
	return (v * (steps - 1) + 127) / 255;
}

static udi_ubit8_t
index_of(udi_ubit32_t r, udi_ubit32_t g, udi_ubit32_t b)
{
	if (r == g && g == b)
		return (udi_ubit8_t)(CUBE + nearest(r, GREYS));
	return (udi_ubit8_t)(36 * nearest(r, 6) + 6 * nearest(g, 6) + nearest(b, 6));
}

static udi_ubit32_t
palette_byte(udi_ubit32_t n)			/* red, green, blue, red, ... */
{
	udi_ubit32_t i = n / 3;

	if (i >= CUBE)
		return ((i - CUBE) * 255 + (GREYS - 1) / 2) / (GREYS - 1);
	if (n % 3 == 0)
		i /= 36;
	else if (n % 3 == 1)
		i /= 6;
	return i % 6 * 51;
}

static void
load_palette(rdata_t *rd, step_t *done)
{
	udi_ubit32_t i, *p = rd->mem + 1;

	if (rd->cg3) {
		/* its RAMDAC takes four bytes at once */
		rd->mem[0] = PALETTE_WORDS / 4;
		for (i = 0; i < PALETTE_WORDS; i += 4)
			*p++ = palette_byte(i) << 24 | palette_byte(i + 1) << 16 |
			       palette_byte(i + 2) << 8 | palette_byte(i + 3);
	} else {
		rd->mem[0] = PALETTE_WORDS;
		for (i = 0; i < PALETTE_WORDS; i++)
			*p++ = palette_byte(i) << 24;
	}
	run(rd, P_DAC, 0, done);
}

/* ---- on ------------------------------------------------------------------------------------- */

static void
light_undone(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->light_done(rd, rd->failure);
}

static void
light_end(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK) {
		rd->light_done(rd, UDI_OK);
		return;
	}
	rd->failure = st;
	rd->lit = rd->dpms_off = FALSE;
	set_control(rd, light_undone);
}

static void
light_filled(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		light_end(rd, st);
	else
		set_control(rd, light_end);
}

static void
light_coloured(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || !rd->clear)
		light_filled(rd, st);
	else
		fill(rd, light_filled);
}

/* Show the picture, black if `clear'. `lit' and `dpms_off' are set before.
 * Afterwards it is as they say, or it is dark and `done' gets the reason. */
static void
light(rdata_t *rd, udi_boolean_t clear, step_t *done)
{
	rd->light_done = done;
	rd->clear = clear;
	if (!rd->s24) {
		load_palette(rd, light_coloured);
		return;
	}
	/* Direct colour needs no palette. The PROM or another system may have
	 * left the cursor on. A TCX has none, and no register for it. */
	begin(rd);
	entry(rd, OP_W32, THC_CURSXY, CURSOR_AWAY);
	run_script(rd, light_coloured);
}

/* ---- client requests: queue ------------------------------------------------------------------ */

/* Return a request to the client. Buffers travel one way only. */
static void
answer(udi_cb_t *gcb, udi_ubit8_t kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;

	switch (kind) {
	case Q_CONN:
		udi_x_display_connector_ack(UDI_MCB(gcb, udi_x_display_conn_cb_t),
					    st);
		break;
	case Q_MODES:
		udi_x_display_modes_ack(UDI_MCB(gcb, udi_x_display_modes_cb_t), st);
		break;
	case Q_MODESET:
		udi_x_display_modeset_ack(UDI_MCB(gcb, udi_x_display_modeset_cb_t),
					  st);
		break;
	case Q_FLIP:
		udi_x_display_flip_ack(UDI_MCB(gcb, udi_x_display_flip_cb_t), st);
		break;
	case Q_FLUSH:
		f = UDI_MCB(gcb, udi_x_display_flush_cb_t);
		if (f->data_buf != NULL)
			udi_buf_free(f->data_buf);
		f->data_buf = NULL;
		udi_x_display_flush_ack(f, st);
		break;
	default:
		udi_x_display_ctrl_ack(UDI_MCB(gcb, udi_x_display_ctrl_cb_t), st);
		break;
	}
}

static void
enqueue(rdata_t *rd, udi_cb_t *gcb, udi_ubit8_t kind)
{
	/* what an ack carries even if the request fails */
	if (kind == Q_CONN)
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
	else if (kind == Q_MODES)
		UDI_MCB(gcb, udi_x_display_modes_cb_t)->count = 0;
	if (!rd->child_bound || rd->child_unbind != NULL) {
		answer(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == QUEUE) {
		answer(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->q[rd->qn] = gcb;
	rd->qk[rd->qn++] = kind;
	kick(rd);
}

/* Unbinding: return what is not being served. */
static void
terminate(rdata_t *rd)
{
	udi_ubit8_t from = rd->serving ? 1 : 0;

	while (rd->qn > from) {
		rd->qn--;
		answer(rd->q[rd->qn], rd->qk[rd->qn], UDI_STAT_TERMINATED);
	}
}

static void
served(rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	udi_ubit8_t kind = rd->qk[0], i;

	rd->qn--;
	for (i = 0; i < rd->qn; i++) {
		rd->q[i] = rd->q[i + 1];
		rd->qk[i] = rd->qk[i + 1];
	}
	rd->serving = FALSE;
	answer(gcb, kind, st);
	kick(rd);
}

/* ---- connector and modes ------------------------------------------------------------------------ */

static void
serve_connector(rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	if (cb->connector != 0) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	/* The cards sense a code of the monitor. It is of no use here, because
	 * the PROM has acted on it. */
	cb->type = UDI_X_DISPLAY_CONN_UNKNOWN;
	cb->status = UDI_X_DISPLAY_STATUS_UNKNOWN;
	cb->flags = rd->lit && !rd->dpms_off ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->n_modes = 1;
	cb->width_mm = cb->height_mm = 0;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = 1;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_UNKNOWN;
	served(rd, UDI_OK);
}

static void
serve_modes(rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	udi_x_display_mode_t *m = &cb->mode[0];

	cb->total = 1;
	if (cb->connector != 0) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->start == 0) {
		/* Only the size is known. The blanking is made up, to be a valid
		 * modeline, and a clock of 0 says so. */
		udi_memset(m, 0, sizeof *m);
		m->hdisplay = (udi_ubit16_t)rd->w;
		m->hsync_start = (udi_ubit16_t)(rd->w + 16);
		m->hsync_end = (udi_ubit16_t)(rd->w + 32);
		m->htotal = (udi_ubit16_t)(rd->w + 48);
		m->vdisplay = (udi_ubit16_t)rd->h;
		m->vsync_start = (udi_ubit16_t)(rd->h + 1);
		m->vsync_end = (udi_ubit16_t)(rd->h + 2);
		m->vtotal = (udi_ubit16_t)(rd->h + 3);
		m->flags = UDI_X_DISPLAY_MODE_PREFERRED;
		cb->count = 1;
	}
	served(rd, UDI_OK);
}

/* ---- modeset, DPMS, events ------------------------------------------------------------------------ */

static udi_ubit32_t
bytes_per_pixel(udi_ubit8_t fmt)
{
	return fmt == UDI_X_DISPLAY_FMT_XRGB8888 ? 4 :
	       fmt == UDI_X_DISPLAY_FMT_RGB565 ? 2 : 0;
}

static void
modeset_lit(rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0],
						 udi_x_display_modeset_cb_t);

	if (st == UDI_OK) {
		rd->state_lost = FALSE;
		cb->pitch = rd->w * bytes_per_pixel(rd->fmt);
		cb->pipe = 0;
	}
	served(rd, st);
}

static void
serve_modeset(rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	const udi_x_display_mode_t *m = &cb->mode;
	udi_ubit32_t pitch;

	if (cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_MODESET_OFF)) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		rd->ours = TRUE;
		rd->lit = rd->dpms_off = rd->vblank_on = rd->state_lost = FALSE;
		set_control(rd, served);
		return;
	}
	pitch = rd->w * bytes_per_pixel(cb->format);
	if (pitch == 0 || m->hdisplay != rd->w || m->vdisplay != rd->h ||
	    cb->width != rd->w || cb->height != rd->h ||
	    (m->flags & (UDI_X_DISPLAY_MODE_INTERLACE | UDI_X_DISPLAY_MODE_DBLSCAN))) {
		served(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if ((cb->pitch != 0 && cb->pitch != pitch) || cb->fb_offset != 0) {
		served(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->fmt = cb->format;
	rd->ours = rd->lit = TRUE;
	rd->dpms_off = FALSE;
	light(rd, TRUE, modeset_lit);
}

static void
dpms_set(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)		/* dark, or it should be: try again */
		rd->dpms_off = TRUE;
	served(rd, st);
}

static void
vblank_set(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		rd->vblank_on = FALSE;
	served(rd, st);
}

static void
serve_ctrl(rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	if (cb->connector != 0) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	switch (cb->op) {
	case UDI_X_DISPLAY_CTRL_DPMS:
		if (cb->value > 3)
			served(rd, UDI_STAT_NOT_UNDERSTOOD);
		else if (!rd->lit)
			served(rd, UDI_STAT_INVALID_STATE);
		else {
			rd->dpms_off = cb->value != 0;
			set_control(rd, dpms_set);
		}
		return;
	case UDI_X_DISPLAY_CTRL_VBLANK_ON:
	case UDI_X_DISPLAY_CTRL_VBLANK_OFF:
		if (!rd->intr_attached)
			served(rd, UDI_STAT_NOT_SUPPORTED);
		else if (cb->op == UDI_X_DISPLAY_CTRL_VBLANK_ON && !rd->lit)
			served(rd, UDI_STAT_INVALID_STATE);
		else {
			rd->vblank_on = cb->op == UDI_X_DISPLAY_CTRL_VBLANK_ON;
			set_control(rd, vblank_set);
		}
		return;
	default:				/* there is no backlight either */
		served(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
}

/* ---- flush -------------------------------------------------------------------------------------------- */

/* Convert n pixels at rd->pixels into the data of a PIX_COPY to `at'. */
static void
convert(rdata_t *rd, udi_ubit32_t at, udi_ubit32_t n)
{
	const udi_ubit8_t *p = rd->pixels;
	udi_ubit32_t *mem = rd->mem, i, k, v, r, g, b, head, words;
	udi_ubit8_t *bytes, *head_data = (udi_ubit8_t *)&mem[M_HEAD_DATA];
	udi_ubit8_t *tail_data = (udi_ubit8_t *)&mem[M_TAIL_DATA];

	/* the bytes of an 8-bit picture before the first whole word */
	head = rd->s24 ? 0 : (4 - at % 4) % 4;
	if (head > n)
		head = n;
	words = rd->s24 ? n : (n - head) / 4;
	bytes = head_data;
	mem[M_AT] = at;
	mem[M_HEAD] = head;
	mem[M_WORDS] = words;
	mem[M_TAIL] = rd->s24 ? 0 : (n - head) % 4;
	for (i = 0; i < n; i++) {
		if (rd->fmt == UDI_X_DISPLAY_FMT_XRGB8888) {
			b = p[0];
			g = p[1];
			r = p[2];
			p += 4;
		} else {
			/* repeat the upper bits, so that white stays white */
			v = p[0] | (udi_ubit32_t)p[1] << 8;
			r = v >> 11;
			g = v >> 5 & 63;
			b = v & 31;
			r = r << 3 | r >> 2;
			g = g << 2 | g >> 4;
			b = b << 3 | b >> 2;
			p += 2;
		}
		if (rd->s24) {
			mem[M_DATA + i] = TCX_PIXEL(r, g, b);
			continue;
		}
		v = index_of(r, g, b);
		if (i < head) {
			*bytes++ = (udi_ubit8_t)v;
			continue;
		}
		k = i - head;
		if (k / 4 < words) {
			if (k % 4 == 0)
				mem[M_DATA + k / 4] = 0;
			mem[M_DATA + k / 4] |= v << (24 - 8 * (k % 4));
		} else
			tail_data[k % 4] = (udi_ubit8_t)v;
	}
}

static void
flush_next(rdata_t *rd, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0],
					       udi_x_display_flush_cb_t);
	udi_x_display_rect_t *r;
	udi_ubit32_t n, bpp = bytes_per_pixel(rd->fmt), at;

	if (st == UDI_OK && rd->child_unbind != NULL)
		st = UDI_STAT_TERMINATED;
	while (st == UDI_OK && rd->fl_rect < cb->n_rects &&
	       (cb->rect[rd->fl_rect].w == 0 ||
		rd->fl_row == cb->rect[rd->fl_rect].h)) {
		rd->fl_rect++;
		rd->fl_row = 0;
	}
	if (st != UDI_OK || rd->fl_rect == cb->n_rects) {
		served(rd, st);
		return;
	}
	r = &cb->rect[rd->fl_rect];
	n = r->w - rd->fl_col;
	if (n > PIECE)
		n = PIECE;
	udi_buf_read(cb->data_buf, rd->fl_at, n * bpp, rd->pixels);
	at = (r->y + rd->fl_row) * rd->line +
	     (r->x + rd->fl_col) * (rd->s24 ? 4UL : 1UL);
	convert(rd, at, n);
	rd->fl_at += n * bpp;
	rd->fl_col += n;
	if (rd->fl_col == r->w) {
		rd->fl_col = 0;
		rd->fl_row++;
	}
	run(rd, P_PIXELS, PIX_COPY, flush_next);
}

static void
serve_flush(rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_ubit32_t need = 0;
	udi_x_display_rect_t *r;
	int i;

	if (cb->connector != 0 || cb->n_rects == 0 ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->data_buf == NULL) {		/* the client has nothing mapped */
		served(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (!rd->lit) {
		served(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if ((udi_ubit32_t)r->x + r->w > rd->w ||
		    (udi_ubit32_t)r->y + r->h > rd->h) {
			served(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		/* at most 4 times 2048 x 2048 x 4 */
		need += (udi_ubit32_t)r->w * r->h * bytes_per_pixel(rd->fmt);
	}
	if (cb->data_buf->buf_size < need) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->fl_rect = rd->fl_row = rd->fl_col = rd->fl_at = 0;
	flush_next(rd, UDI_OK);
}

/* ---- scheduling ------------------------------------------------------------------------------------------ */

static void
serve(rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];

	rd->serving = TRUE;
	switch (rd->qk[0]) {
	case Q_CONN:
		serve_connector(rd, UDI_MCB(gcb, udi_x_display_conn_cb_t));
		break;
	case Q_MODES:
		serve_modes(rd, UDI_MCB(gcb, udi_x_display_modes_cb_t));
		break;
	case Q_MODESET:
		serve_modeset(rd, UDI_MCB(gcb, udi_x_display_modeset_cb_t));
		break;
	case Q_FLIP:				/* memory for one picture only */
		served(rd, UDI_STAT_NOT_SUPPORTED);
		break;
	case Q_FLUSH:
		serve_flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		serve_ctrl(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
}

/* ---- suspend and resume ------------------------------------------------------------------------------------ */

/*
 * The card may lose its power. A mark behind the picture tells whether its memory
 * did. If so, the picture is black after the resume, and the client is told.
 */
#define MARK		0x00A55AC3UL	/* the S24 does not keep the top byte */

static void
pm_done(rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *cb = rd->pm_cb;

	rd->pm_cb = NULL;
	rd->busy = FALSE;
	if (rd->pm_op == UDI_DMGMT_SUSPEND)
		st = UDI_OK;			/* there is nothing left to do */
	tell_state_lost(rd);
	udi_devmgmt_ack(cb, 0, st);
	kick(rd);
}

static void
resumed(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)			/* the client has to set a mode */
		rd->state_lost = TRUE;
	pm_done(rd, st);
}

static void
mark_read(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || (rd->mem[M_DATA] & TCX_PIXEL_MASK) != MARK)
		rd->state_lost = TRUE;
	light(rd, rd->state_lost, resumed);
}

static void
resume_picture(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {			/* no timing: stay dark */
		rd->light_done = resumed;
		light_end(rd, st);
		return;
	}
	if (!rd->lit) {
		set_control(rd, resumed);
		return;
	}
	rd->mem[M_AT] = rd->size;
	run(rd, P_PIXELS, PIX_READ, mark_read);
}

static void
suspend_dark(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->suspended = TRUE;			/* requests wait */
	set_control(rd, pm_done);
}

static void
pm_start(rdata_t *rd)
{
	udi_ubit32_t i;

	rd->busy = TRUE;
	if (rd->pm_op == UDI_DMGMT_RESUME) {
		rd->suspended = FALSE;
		if (!rd->cg3) {
			resume_picture(rd, UDI_OK);
			return;
		}
		begin(rd);
		for (i = 0; i < N_TIMING; i++)
			entry(rd, OP_W8, CG3_TIMING + i, rd->timing[i]);
		run_script(rd, resume_picture);
		return;
	}
	if (!rd->lit) {
		suspend_dark(rd, UDI_OK);
		return;
	}
	rd->mem[M_AT] = rd->size;
	rd->mem[M_HEAD] = rd->mem[M_TAIL] = 0;
	rd->mem[M_WORDS] = 1;
	rd->mem[M_DATA] = MARK;
	run(rd, P_PIXELS, PIX_COPY, suspend_dark);
}

static void teardown(rdata_t *rd);

/* unbind_ack, once every request and every event is back where it belongs */
static void
child_unbound(rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (rd->n_events != rd->n_event_cbs)
		return;				/* event_res comes here again */
	while (rd->n_events > 0)
		udi_cb_free(UDI_GCB(rd->event[--rd->n_events]));
	rd->n_event_cbs = 0;
	rd->child_unbind = NULL;
	rd->child_bound = FALSE;
	udi_x_display_unbind_ack(cb);
}

static void
intr_is_off(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->busy = FALSE;
	kick(rd);
}

/* Nothing runs: start what comes next. */
static void
kick(rdata_t *rd)
{
	if (rd->serving || rd->busy)
		return;
	if (rd->pm_cb != NULL) {
		pm_start(rd);
		return;
	}
	if (rd->child_unbind != NULL) {
		if (rd->intr_on) {
			/* The picture stays, but nobody counts its frames. */
			rd->busy = TRUE;
			set_control(rd, intr_is_off);
			return;
		}
		child_unbound(rd);
	}
	if (rd->unbind != NULL && !rd->child_bound && !rd->running) {
		rd->busy = TRUE;		/* the last thing it does */
		teardown(rd);
		return;
	}
	if (rd->qn > 0 && !rd->suspended)
		serve(rd);
}

/* ---- interrupts ---------------------------------------------------------------------------------------------- */

static void
send_event(rdata_t *rd, udi_ubit8_t kind, udi_ubit8_t status, udi_ubit8_t flags)
{
	udi_x_display_event_cb_t *ev = rd->event[--rd->n_events];

	ev->kind = kind;
	ev->connector = 0;
	ev->status = status;
	ev->flags = flags;
	ev->frame_lo = rd->frame_lo;
	ev->frame_hi = rd->frame_hi;
	ev->time.sec = ev->time.nsec = 0;	/* unknown */
	ev->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	ev->stamp = 0;				/* there are no flips */
	udi_x_display_event_ind(ev);
}

/* If the client has all the events, it hears of it when it returns one. */
static void
tell_state_lost(rdata_t *rd)
{
	if (!rd->state_lost || rd->n_event_cbs < EVENT_CBS ||
	    rd->child_unbind != NULL || rd->n_events == 0)
		return;
	rd->state_lost = FALSE;
	send_event(rd, UDI_X_DISPLAY_EV_HOTPLUG, UDI_X_DISPLAY_STATUS_UNKNOWN,
		   UDI_X_DISPLAY_EVF_STATE_LOST);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (!rd->vblank_on)
		return;
	if (++rd->frame_lo == 0)
		rd->frame_hi++;
	/* Without an event cb the next one shows the gap. After a resume the client
	 * has to hear of a lost picture first. */
	if (rd->n_events > 0 && !rd->state_lost)
		send_event(rd, UDI_X_DISPLAY_EV_VBLANK, 0, 0);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- udi_x_display provider ops ---------------------------------------------------------------------------------- */

static void
disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_x_display_bind_cb_t *cb = UDI_MCB(gcb, udi_x_display_bind_cb_t);

	new_cb->context = rd;
	rd->event[rd->n_events++] = UDI_MCB(new_cb, udi_x_display_event_cb_t);
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event, gcb, CB_DISP_EVENT, gcb->channel);
		return;
	}
	rd->state_lost = FALSE;			/* not this client's */
	cb->max_req = QUEUE;
	cb->n_ind = EVENT_CBS;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FLUSH_DATA;
	if (rd->intr_attached)
		cb->caps |= UDI_X_DISPLAY_CAP_VBLANK;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;
	cb->fb_size = rd->w * rd->h * 4;	/* one picture, at offset 0 */
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = (udi_ubit16_t)rd->w;
	cb->max_height = (udi_ubit16_t)rd->h;
	cb->pitch_align = 2;			/* it is always the width */
	cb->vendor_id = cb->device_id = 0;	/* not a PCI device */
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = UDI_X_DISPLAY_NO_REGSET;
	cb->fb_flags = 0;
	cb->n_planes = 1;
	cb->reserved = 0;
	udi_x_display_bind_ack(cb, UDI_OK);
}

static void
disp_bind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	/* No firmware table is of use here. The ack carries none. */
	if (cb->fw_buf != NULL)
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->running || rd->child_bound) {
		udi_x_display_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	rd->frame_lo = rd->frame_hi = 0;
	udi_cb_alloc(got_event, UDI_GCB(cb), CB_DISP_EVENT, UDI_GCB(cb)->channel);
}

/* The screen stays as it is, also when the driver itself is unbound. */
static void
disp_unbind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->child_unbind = cb;
	rd->vblank_on = FALSE;
	terminate(rd);
	kick(rd);
}

static void
disp_connector_req(udi_x_display_conn_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
disp_modes_req(udi_x_display_modes_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
disp_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
disp_flip_req(udi_x_display_flip_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
disp_flush_req(udi_x_display_flush_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
disp_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

static void
disp_event_res(udi_x_display_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->event[rd->n_events++] = cb;
	if (rd->child_unbind != NULL)
		kick(rd);
	else
		tell_state_lost(rd);
}

/* ---- bind ----------------------------------------------------------------------------------------------------------- */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("sunfb: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("sunfb: %s, %ux%u with %u bits%s\n",
			 rd->cg3 ? "cgthree" : rd->s24 ? "S24" : "TCX",
			 (unsigned)rd->w, (unsigned)rd->h, rd->s24 ? 24U : 8U,
			 rd->intr_attached ? ", vertical blank interrupt" : "");
	rd->bound_cb = NULL;
	rd->running = TRUE;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_intr_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_cbs < INTR_CBS)
		udi_cb_alloc(got_intr_event_cb, gcb, CB_INTR_EVENT,
			     rd->intr_channel);
	else
		bind_done(rd);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_done(rd);			/* without vertical blank events */
		return;
	}
	rd->intr_attached = TRUE;
	rd->pio[P_INTR] = UDI_NULL_PIO_HANDLE;	/* the bus has it now */
	udi_cb_alloc(got_intr_event_cb, rd->bus_gcb, CB_INTR_EVENT,
		     rd->intr_channel);
}

static void
got_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = rd->pio[P_INTR];
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_intr_attach, gcb, CB_INTR_ATTACH, gcb->channel);
}

static void
quieted(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		bind_fail(rd, "the control register does not work", st);
	else if (rd->cg3 && rd->prom[A_NIRQ] != 0)
		udi_channel_spawn(got_intr_channel, rd->bus_gcb,
				  rd->bus_gcb->channel, 0, OPS_INTR, rd);
	else
		bind_done(rd);
}

/* What the PROM shows stays until the first modeset. Its interrupts do not. */
static void
probed(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t v = VALUE(rd, 0), i;

	if (st != UDI_OK) {
		bind_fail(rd, "the registers cannot be read", st);
		return;
	}
	if (rd->cg3) {
		rd->prom_video = (v & CTRL_VIDEO) != 0;
		rd->control = v & ~(udi_ubit32_t)(CTRL_VIDEO | CTRL_IENAB |
						  CTRL_CURSOR);
		v = VALUE(rd, 1);
		for (i = 0; i < N_TIMING; i++)
			rd->timing[i] = (udi_ubit8_t)VALUE(rd, 2 + i);
		if ((v & STATUS_ID) != ID_COLOUR) {
			udi_debug_printf("sunfb: status 0x%02x\n", (unsigned)v);
			bind_fail(rd, "not a cgthree", UDI_STAT_CANNOT_BIND);
			return;
		}
	} else {
		if (v == 0xFFFFFFFFUL) {
			bind_fail(rd, "no TCX", UDI_STAT_CANNOT_BIND);
			return;
		}
		rd->prom_video = (v & MISC_VIDEO) != 0;
		rd->control = v & ~(MISC_VSYNC_OFF | MISC_HSYNC_OFF | MISC_VIDEO |
				    MISC_IENAB | MISC_ERR_IENAB);
	}
	set_control(rd, quieted);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t i;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	begin(rd);
	if (rd->cg3) {
		entry(rd, OP_R8, CG3_CTRL, 0);
		entry(rd, OP_R8, CG3_STATUS, 0);
		for (i = 0; i < N_TIMING; i++)
			entry(rd, OP_R8, CG3_TIMING + i, 0);
	} else
		entry(rd, OP_R32, THC_MISC, 0);
	run_script(rd, probed);
}

static void
got_pixels(udi_cb_t *gcb, void *mem)
{
	((rdata_t *)gcb->context)->pixels = mem;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	((rdata_t *)gcb->context)->mem = mem;
	udi_mem_alloc(got_pixels, gcb, PIECE * 4, 0);
}

static void got_pio(udi_cb_t *gcb, udi_pio_handle_t h);

static void
map(rdata_t *rd, udi_ubit32_t regset, udi_ubit32_t offset, udi_ubit32_t length,
    udi_pio_trans_t *list, udi_ubit16_t list_length)
{
	udi_pio_map(got_pio, rd->bus_gcb, regset, offset, length, list, list_length,
		    UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}
#define MAP(rd, regset, offset, length, list) \
	map(rd, regset, offset, length, list, (udi_ubit16_t)NELEM(list))

/* With the word for MARK behind the picture. */
#define PIXELS_LEN(rd)	((rd)->size + 4)

static void
map_next(rdata_t *rd)
{
	switch (rd->mapping) {
	case P_REGS:
		if (rd->cg3)
			MAP(rd, 0, CG3_REGS, CG3_REGS_LEN, script_list);
		else
			MAP(rd, TCX_THC, 0, rd->s24 ? THC_LEN_S24 : THC_LEN,
			    script_list);
		return;
	case P_INTR:
		if (rd->cg3)
			MAP(rd, 0, CG3_REGS, CG3_REGS_LEN, intr_list);
		else
			got_pio(rd->bus_gcb, UDI_NULL_PIO_HANDLE);
		return;
	case P_DAC:
		if (rd->cg3)
			MAP(rd, 0, CG3_REGS, DAC_LEN, palette_list);
		else if (!rd->s24)
			MAP(rd, TCX_CMAP, 0, DAC_LEN, palette_list);
		else
			got_pio(rd->bus_gcb, UDI_NULL_PIO_HANDLE);
		return;
	case P_PIXELS:
		if (rd->cg3)
			MAP(rd, 0, CG3_MEM, PIXELS_LEN(rd), pixel_list);
		else
			MAP(rd, rd->s24 ? TCX_DFB24 : TCX_DFB8, 0, PIXELS_LEN(rd),
			    pixel_list);
		return;
	case P_STIPPLE:
		if (rd->s24)
			MAP(rd, TCX_RSTIP, 0, rd->size * 2, stipple_list);
		else if (!rd->cg3)
			MAP(rd, TCX_STIP, 0, rd->size * 8, stipple_list);
		else
			got_pio(rd->bus_gcb, UDI_NULL_PIO_HANDLE);
		return;
	default:
		udi_mem_alloc(got_mem, rd->bus_gcb, MEM_SIZE, UDI_MEM_MOVABLE);
		return;
	}
}

static void
got_pio(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->pio[rd->mapping++] = h;
	map_next(rd);
}

static const char *const attr_names[N_ATTRS] = {
	"compatible", "width", "height", "linebytes", "tcx-8-bit", "plat_nreg",
	"plat_reg0_size", "plat_reg1_size", "plat_reg2_size", "plat_reg5_size",
	"plat_nirq"
};

/* The size of the picture, and whether all of it is there. */
static const char *
measure(rdata_t *rd)
{
	const udi_ubit32_t *a = rd->prom;
	udi_ubit32_t line = a[A_LINEBYTES] != 0 ? a[A_LINEBYTES] : a[A_WIDTH];
	udi_ubit32_t pixels;

	rd->cg3 = a[A_COMPATIBLE] != 0;
	rd->s24 = !rd->cg3 && !a[A_8BIT];
	rd->w = a[A_WIDTH];
	rd->h = a[A_HEIGHT];
	if (rd->w == 0 || rd->h == 0 || rd->w > MAX_WIDTH || rd->h > MAX_HEIGHT ||
	    line < rd->w || line > 2 * MAX_WIDTH || line % STIP_PIXELS != 0)
		return "no usable width, height and linebytes";
	pixels = line * rd->h;
	rd->line = rd->s24 ? 4 * line : line;
	rd->size = rd->line * rd->h;
	if (rd->cg3) {
		if (a[A_REG0] < CG3_MEM || a[A_REG0] - CG3_MEM < PIXELS_LEN(rd))
			return "a register set too small for a cgthree";
	} else if (a[A_NREG] < TCX_NREG ||
		   a[rd->s24 ? A_REG1 : A_REG0] < PIXELS_LEN(rd) ||
		   a[rd->s24 ? A_REG5 : A_REG2] / 8 < pixels)
		return "register sets missing, or too small for the picture";
	return NULL;
}

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	const char *problem;

	if (type == UDI_ATTR_UBIT32 && len == 4)
		rd->prom[rd->attr] = UDI_ATTR32_GET(rd->attr_value);
	else if (type == UDI_ATTR_BOOLEAN && len == 1)
		rd->prom[rd->attr] = rd->attr_value[0] != 0;
	else
		rd->prom[rd->attr] = type == UDI_ATTR_STRING &&
			udi_strcmp((char *)rd->attr_value, "cgthree") == 0;
	if (++rd->attr < N_ATTRS) {
		udi_instance_attr_get(got_attr, gcb, attr_names[rd->attr], 0,
				      rd->attr_value, sizeof rd->attr_value);
		return;
	}
	problem = measure(rd);
	if (problem != NULL) {
		bind_fail(rd, problem, UDI_STAT_CANNOT_BIND);
		return;
	}
	map_next(rd);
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
	udi_instance_attr_get(got_attr, rd->bus_gcb, attr_names[0], 0,
			      rd->attr_value, sizeof rd->attr_value);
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
	for (i = 0; i < N_PIO; i++)
		rd->pio[i] = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* ---- unbind ------------------------------------------------------------------------------------------------------------- */

static void
got_detach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	rd->intr_attached = FALSE;
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

/* The device does not interrupt, and there is no client. */
static void
teardown(rdata_t *rd)
{
	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->bus_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	rd->have_constraints = FALSE;
	for (i = 0; i < N_PIO; i++) {
		udi_pio_unmap(rd->pio[i]);
		rd->pio[i] = UDI_NULL_PIO_HANDLE;
	}
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->pixels != NULL)
		udi_mem_free(rd->pixels);
	rd->mem = NULL;
	rd->pixels = NULL;
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	rd->io_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("sunfb: unbound after %u interrupts\n",
			 (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management ----------------------------------------------------------------------------------------------------------- */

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

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running)
			break;
		cb->attr_valid_length = 0;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_DISP);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:				/* the one child never changes */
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
	switch (op) {
	case UDI_DMGMT_SUSPEND:
	case UDI_DMGMT_RESUME:
		if (!rd->running || rd->pm_cb != NULL ||
		    (op == UDI_DMGMT_SUSPEND) == rd->suspended)
			break;
		rd->pm_cb = cb;
		rd->pm_op = op;
		kick(rd);			/* after the request being served */
		return;
	case UDI_DMGMT_UNBIND:
		if (rd->bus_gcb == NULL || rd->unbind != NULL)
			break;
		rd->unbind = cb;
		rd->running = FALSE;
		kick(rd);			/* after the client's unbind */
		return;
	default:
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------------------------------------- */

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
static udi_x_display_provider_ops_t disp_ops = {
	disp_channel_event_ind, disp_bind_req, disp_unbind_req, disp_connector_req,
	disp_modes_req, disp_modeset_req, disp_flip_req, disp_flush_req,
	disp_ctrl_req, disp_event_res
};

static const udi_ubit8_t op_flags[10] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 0, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_DISP, META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&disp_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_DISP_EVENT, META_DISP, UDI_X_DISPLAY_EVENT_CB_NUM, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0, 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
