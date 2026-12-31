/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI display driver for the Silicon Motion SM501 (126f:0501, or "smi,sm501"
 * on the platform bus): one udi_x_display connector for the CRT, a second one
 * for a panel if the board describes it, the monitor's EDID, and a linear
 * framebuffer in the chip's own memory. PROVENANCE.md has the sources and the
 * limits.
 *
 * All register access is a script in movable memory that one PIO trans list
 * interprets. One job runs at a time: a request of the client, in order of
 * arrival, or a suspend or resume. The chip tells whether a flip is done, so
 * the driver uses no interrupt. That line also belongs to the chip's USB host
 * and serial ports, which have drivers of their own.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_display.h>
#include <udi_x_display_edid.h>
#include "sm501_hw.h"

/* indices of udiprops.txt and of the init tables */
#define META_BUS	1
#define META_DISP	2
#define OPS_BUS		1
#define OPS_DISP	2
#define CB_BUS_BIND	1
#define CB_DISP_EVENT	2
#define CB_GCB		3

/* the same on PCI and on the platform bus */
#define REGSET_MEMORY	0
#define REGSET_REGS	1

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- limits ---------------------------------------------------------------- */

#define MAX_WIDTH	1280		/* the databook's largest picture */
#define MAX_HEIGHT	1024
#define FB_ALIGN	16		/* bytes, for addresses and lines */
#define MIN_MEMORY	(2UL << 20)
/* The chip's USB host can reach nothing but this memory. On a platform bus,
 * where it has a driver of its own, it gets the end of it. */
#define USB_MEMORY	(256UL << 10)
#define MAX_MODES	24
#define NO_CLOCK	0xFFU

#define CLOCK_MS	17		/* the databook asks for 16 after each change */
#define PANEL_MS	10		/* between the steps of the panel's power */
#define FLIP_POLLS	100		/* of a millisecond: some frames */
#define I2C_POLLS	20		/* of a millisecond. 17 bytes take 1.6 */
#define EDID_TRIES	3
#define EDID_ADDRESS	0xA0		/* | 1 to read */

/* ---- register scripts ---------------------------------------------------------- */

/* mem: a word with the offset of the first entry, then the entries
 * { op, register, a, b }, then the data for the copies. */
#define MEM_SIZE	16384
#define MEM_ENTRIES	16
#define MEM_DATA	2048
#define MAX_ENTRIES	((MEM_DATA - MEM_ENTRIES) / 16)

#define OP_END		0
#define OP_WRITE	1
#define OP_READ		2	/* into a */
#define OP_WRITE1	3	/* the same for registers of a byte */
#define OP_READ1	4
#define OP_WORDS	5	/* b words at mem + a to increasing addresses */
#define OP_BYTES	6
#define END_BAD_OP	1

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define R7	UDI_PIO_R7
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define NEXT_OP(n)	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(n)
#define L_FETCH		8

/* R7 is the entry's offset in mem, R0 its op, R1 to R3 are the other words,
 * and R6 points to its word a. */
static udi_pio_trans_t script_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),
	LABEL(L_FETCH),
	MOV(R6, R7), LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 8), LDM(R6, R3),
	ADDI(R6, MINUS(4)), LDM(R6, R2),
	ADDI(R7, 16),
	SKIPNZ(R0), BR(20 + OP_END),
	NEXT_OP(20 + OP_WRITE), NEXT_OP(20 + OP_READ),
	NEXT_OP(20 + OP_WRITE1), NEXT_OP(20 + OP_READ1),
	NEXT_OP(20 + OP_WORDS), NEXT_OP(20 + OP_BYTES),
	ENDI(END_BAD_OP),
	LABEL(20 + OP_WRITE),
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(L_FETCH),
	LABEL(20 + OP_READ),
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(L_FETCH),
	LABEL(20 + OP_WRITE1),
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(L_FETCH),
	LABEL(20 + OP_READ1),
	{ UDI_PIO_IN_IND + R2, B1, R1 }, STM(R6, R2), BR(L_FETCH),
	LABEL(20 + OP_WORDS),
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) },
	BR(L_FETCH),
	LABEL(20 + OP_BYTES),
	{ UDI_PIO_REP_OUT_IND, B1,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) },
	BR(L_FETCH),
	LABEL(20 + OP_END),
	ENDI(0)
};

/* ---- state --------------------------------------------------------------------- */

#define HEAD_CRT	0		/* a head's number is its connector's */
#define HEAD_PANEL	1
#define HEADS		2

/* where the two differ */
static const struct {
	udi_ubit32_t	control, address, offset, timing, cursor, palette;
	udi_ubit32_t	flip;		/* in SYSTEM_CONTROL */
	udi_ubit8_t	clock_shift;
	udi_ubit8_t	clock_pll2;	/* the bit that selects PLL2 */
	udi_ubit8_t	clock_mask;	/* of the field with that bit */
	udi_ubit8_t	max_div;
} hw[HEADS] = {
	{ DC_CRT, DC_CRT + 0x04, DC_CRT + 0x08, DC_CRT + 0x0C, DC_CRT + 0x30,
	  DC + 0xC00, SYS_CRT_FLIP, 16, 0x10, 0x1F, 3 },
	/* 0x40 is the SM502's third PLL */
	{ DC_PANEL, DC_PANEL + 0x0C, DC_PANEL + 0x10, DC_PANEL + 0x24,
	  DC_PANEL + 0xF0, DC + 0x400, SYS_PANEL_FLIP, 24, 0x20, 0x7F, 5 }
};

typedef struct {
	udi_x_display_mode_t mode;
	udi_ubit32_t	pitch, offset;
	udi_ubit8_t	format;
} scanout_t;

typedef struct {
	udi_boolean_t	lit;		/* scan is the client's */
	udi_boolean_t	darkened;	/* by this driver */
	udi_ubit8_t	dpms;
	scanout_t	scan;
	udi_ubit8_t	n_modes;
} head_t;

/* A step ends with its status, a job with served(). */
typedef struct rdata rdata_t;
typedef void done_op_t(rdata_t *rd, udi_status_t st);

/* max_req at bind_ack */
#define QUEUE		8
enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

struct rdata {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_mgmt_cb_t	*unbind;
	udi_pio_handle_t cfg, regs, fb;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit32_t	*mem;
	udi_boolean_t	running;		/* the bind has succeeded */
	udi_boolean_t	platform;

	/* attributes */
	udi_ubit8_t	attr;
	udi_ubit8_t	attr_value[64];
	udi_ubit32_t	size[2];		/* of the register sets; platform */
	udi_ubit32_t	panel_w, panel_h;	/* 0: no panel */

	/* the script that is being built or running, and the timer */
	udi_ubit16_t	n;
	done_op_t	*done;
	done_op_t	*waited;

	udi_ubit32_t	fb_size;
	udi_ubit32_t	pll2;			/* kHz */
	udi_ubit32_t	id;

	/* a clock change */
	udi_ubit32_t	clk_mask, clk_value, clk_pll2, clk_gate;
	udi_ubit8_t	clk_step;
	done_op_t	*clk_done;

	/* the monitor */
	udi_ubit8_t	ddc_at, ddc_tries, ddc_polls;
	udi_boolean_t	ddc_reading;
	done_op_t	*ddc_done;
	udi_boolean_t	ddc_ok;
	udi_ubit8_t	ddc_buf[UDI_X_EDID_LEN];
	udi_boolean_t	have_edid;		/* edid is valid */
	udi_ubit8_t	edid[UDI_X_EDID_LEN];
	udi_ubit32_t	epoch;
	udi_ubit16_t	w_mm, h_mm;
	udi_x_display_mode_t modes[MAX_MODES];	/* of the CRT */
	udi_x_display_mode_t panel_mode;

	head_t		head[HEADS];
	udi_ubit8_t	n_heads;

	/* light() or dark() of one head */
	udi_ubit8_t	h;
	udi_ubit8_t	level;			/* DPMS, for dark() */
	udi_boolean_t	off;			/* dark(): also without syncs */
	udi_ubit8_t	power_step;
	udi_ubit32_t	control;		/* of the panel */
	done_op_t	*head_done;

	scanout_t	next;			/* of a modeset */
	udi_ubit8_t	flip_polls;
	udi_ubit32_t	fl_rect, fl_row, fl_at;	/* a flush: the next row */

	/* busy: with q[0] if serving, or else with a pm job or the last unbind */
	udi_cb_t	*q[QUEUE];
	udi_ubit8_t	kind[QUEUE];
	udi_ubit8_t	q_n;
	udi_boolean_t	busy, serving;
	udi_mgmt_cb_t	*pm;
	udi_ubit8_t	pm_op, pm_head;
	udi_status_t	pm_status;
	udi_boolean_t	suspended;

	udi_boolean_t	child_bound;
	udi_x_display_bind_cb_t *child_unbind;
	udi_x_display_event_cb_t *event;	/* NULL: with the client */
	udi_boolean_t	state_lost;		/* to be told */
};

/* ---- running scripts and waiting ------------------------------------------------- */

static void
op(rdata_t *rd, udi_ubit32_t what, udi_ubit32_t reg, udi_ubit32_t a, udi_ubit32_t b)
{
	udi_ubit32_t *e = rd->mem + MEM_ENTRIES / 4 + 4 * rd->n;

	udi_assert(rd->n < MAX_ENTRIES);
	e[0] = what;
	e[1] = reg;
	e[2] = a;
	e[3] = b;
	rd->n++;
}

static void begin(rdata_t *rd) { rd->n = 0; }

static void
put(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	op(rd, OP_WRITE, reg, v, 0);
}

static void
get(rdata_t *rd, udi_ubit32_t reg)
{
	op(rd, OP_READ, reg, 0, 0);
}

/* what the read in entry i returned */
static udi_ubit32_t
value(rdata_t *rd, udi_ubit32_t i)
{
	return rd->mem[MEM_ENTRIES / 4 + 4 * i + 2];
}

static void
script_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	if (st == UDI_OK && result != 0)
		st = UDI_STAT_HW_PROBLEM;
	rd->done(rd, st);
}

static void
run(rdata_t *rd, udi_pio_handle_t handle, done_op_t *done)
{
	op(rd, OP_END, 0, 0, 0);
	rd->mem[0] = MEM_ENTRIES;
	rd->done = done;
	udi_pio_trans(script_done, rd->io_gcb, handle, 0, NULL, rd->mem);
}

static void
timer_done(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->waited(rd, UDI_OK);
}

static void
wait_ms(rdata_t *rd, udi_ubit32_t ms, done_op_t *done)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->waited = done;
	udi_timer_start(timer_done, rd->timer_gcb, t);
}

/* ---- clocks --------------------------------------------------------------------------- */

/*
 * The chip runs in one of two power modes, each with registers for its clocks
 * and gates. The change goes to the mode that is not in use, then the chip
 * switches. The databook wants the source of a clock to change before its
 * divider, with a pause after each.
 */
static void clock_read(rdata_t *rd, udi_status_t st);

static void
clock_written(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		rd->clk_done(rd, st);
	else
		wait_ms(rd, CLOCK_MS, clock_read);
}

static void
clock_step(rdata_t *rd, udi_status_t st)
{
	const udi_ubit32_t gate = value(rd, 0), clock = value(rd, 1);
	const udi_ubit32_t mode = value(rd, 2) & 3;
	const udi_ubit32_t gates = gate | rd->clk_gate;
	udi_ubit32_t to, other;

	if (st == UDI_OK && mode == 3)		/* reserved */
		st = UDI_STAT_HW_PROBLEM;
	if (st != UDI_OK) {
		rd->clk_done(rd, st);
		return;
	}
	for (;;) {
		if (rd->clk_step == 2) {
			rd->clk_done(rd, UDI_OK);
			return;
		}
		to = rd->clk_step++ == 0 ? rd->clk_pll2 : rd->clk_mask;
		to = (clock & ~to) | (rd->clk_value & to);
		if (to != clock || gates != gate)
			break;
	}
	other = mode == 1 ? 0 : 1;
	begin(rd);
	put(rd, MODE_GATE(other), gates);
	put(rd, MODE_CLOCK(other), to);
	put(rd, POWER_MODE, other);
	run(rd, rd->regs, clock_written);
}

static void
clock_read(rdata_t *rd, udi_status_t st)
{
	(void)st;
	begin(rd);
	get(rd, CURRENT_GATE);
	get(rd, CURRENT_CLOCK);
	get(rd, POWER_MODE);
	run(rd, rd->regs, clock_step);
}

/* Enable these units, and set the clock field of a head if h is one. */
static void
set_clocks(rdata_t *rd, udi_ubit32_t gate, udi_ubit8_t h, udi_ubit8_t field,
	   done_op_t *done)
{
	rd->clk_gate = gate;
	rd->clk_mask = rd->clk_pll2 = rd->clk_value = 0;
	if (h < HEADS) {
		rd->clk_mask = (udi_ubit32_t)hw[h].clock_mask << hw[h].clock_shift;
		rd->clk_pll2 = (udi_ubit32_t)hw[h].clock_pll2 << hw[h].clock_shift;
		rd->clk_value = (udi_ubit32_t)field << hw[h].clock_shift;
	}
	rd->clk_step = 0;
	rd->clk_done = done;
	clock_read(rd, UDI_OK);
}

/* The nearest pixel clock to *khz that the dividers make. Its field, or NO_CLOCK
 * if it is more than an eighth away. */
static udi_ubit8_t
pick_clock(rdata_t *rd, udi_ubit8_t h, udi_ubit32_t *khz)
{
	const udi_ubit32_t want = *khz;
	udi_ubit32_t best = 0, diff = want / 8 + 1, source, div, shift, f, d;
	udi_ubit8_t field = NO_CLOCK;

	for (source = 0; source < 2; source++)
		for (div = 1; div <= hw[h].max_div; div += 2)
			for (shift = 0; shift < 8; shift++) {
				f = (source ? rd->pll2 : PLL1_MHZ * 1000UL) / (div << shift) / 2;
				d = f > want ? f - want : want - f;
				if (d >= diff)
					continue;
				diff = d;
				best = f;
				field = (udi_ubit8_t)(shift | (div == 3 ? DIV_BY_3 :
					div == 5 ? DIV_BY_5 : 0) |
					(source ? hw[h].clock_pll2 : 0));
			}
	if (field != NO_CLOCK)
		*khz = best;
	return field;
}

/* ---- the EDID, over I2C -------------------------------------------------------------- */

/* The I2C master moves 16 bytes at a time. For each part of the EDID the driver
 * writes the offset and then reads. */

static void ddc_part(rdata_t *rd, udi_boolean_t reading);

static void
ddc_failed(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && ++rd->ddc_tries < EDID_TRIES) {
		rd->ddc_at = 0;
		ddc_part(rd, FALSE);
		return;
	}
	rd->ddc_ok = FALSE;
	rd->ddc_done(rd, st);
}

static void
ddc_stopped(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t i;

	if (st != UDI_OK) {
		ddc_failed(rd, st);
		return;
	}
	if (rd->ddc_reading) {
		for (i = 0; i < I2C_FIFO; i++)
			rd->ddc_buf[rd->ddc_at++] = (udi_ubit8_t)value(rd, i);
		if (rd->ddc_at == UDI_X_EDID_LEN) {
			if (!udi_x_edid_valid(rd->ddc_buf)) {
				ddc_failed(rd, st);
				return;
			}
			rd->ddc_ok = TRUE;
			rd->ddc_done(rd, st);
			return;
		}
	}
	ddc_part(rd, !rd->ddc_reading);
}

static void ddc_status(rdata_t *rd, udi_status_t st);

static void
ddc_poll(rdata_t *rd, udi_status_t st)
{
	(void)st;
	begin(rd);
	op(rd, OP_READ1, I2C_STATUS, 0, 0);
	run(rd, rd->regs, ddc_status);
}

static void
ddc_reset(rdata_t *rd)
{
	op(rd, OP_WRITE1, I2C_CONTROL, I2C_ENABLE, 0);		/* stop */
	op(rd, OP_WRITE1, I2C_STATUS, 0, 0);
}

static void
ddc_status(rdata_t *rd, udi_status_t st)
{
	/* the last entry, also after the script that starts a transfer */
	const udi_ubit32_t status = value(rd, rd->n - 2UL);
	udi_ubit32_t i;

	if (st == UDI_OK && !(status & (I2C_ERROR | I2C_COMPLETE)) &&
	    rd->ddc_polls++ < I2C_POLLS) {
		wait_ms(rd, 1, ddc_poll);
		return;
	}
	begin(rd);
	if (st != UDI_OK || (status & (I2C_ERROR | I2C_COMPLETE)) != I2C_COMPLETE) {
		ddc_reset(rd);
		run(rd, rd->regs, ddc_failed);
		return;
	}
	if (rd->ddc_reading)
		for (i = 0; i < I2C_FIFO; i++)
			op(rd, OP_READ1, I2C_DATA + i, 0, 0);
	op(rd, OP_WRITE1, I2C_CONTROL, I2C_ENABLE, 0);		/* stop */
	run(rd, rd->regs, ddc_stopped);
}

static void
ddc_part(rdata_t *rd, udi_boolean_t reading)
{
	rd->ddc_reading = reading;
	rd->ddc_polls = 0;
	begin(rd);
	op(rd, OP_WRITE1, I2C_ADDRESS, EDID_ADDRESS | (reading ? 1 : 0), 0);
	op(rd, OP_WRITE1, I2C_COUNT, reading ? I2C_FIFO - 1 : 0, 0);
	if (!reading)
		op(rd, OP_WRITE1, I2C_DATA, rd->ddc_at, 0);
	op(rd, OP_WRITE1, I2C_CONTROL, I2C_ENABLE | I2C_START, 0);
	op(rd, OP_READ1, I2C_STATUS, 0, 0);
	run(rd, rd->regs, ddc_status);
}

static void
ddc_pins(rdata_t *rd, udi_status_t st)
{
	const udi_ubit32_t pins = value(rd, 0);

	if (st != UDI_OK) {
		rd->ddc_done(rd, st);
		return;
	}
	begin(rd);
	put(rd, GPIO63_32_CTL, pins | GPIO_I2C);
	ddc_reset(rd);				/* whatever was under way */
	run(rd, rd->regs, ddc_failed);		/* the first try */
}

static void
ddc_clocked(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		rd->ddc_done(rd, st);
		return;
	}
	begin(rd);
	get(rd, GPIO63_32_CTL);
	run(rd, rd->regs, ddc_pins);
}

/* Sets ddc_ok and ddc_buf. The status is not UDI_OK if a register access failed. */
static void
read_edid(rdata_t *rd, done_op_t *done)
{
	rd->ddc_done = done;
	rd->ddc_ok = FALSE;
	/* ddc_pins() begins with ddc_failed(), which counts this one up to 0 */
	rd->ddc_tries = 0xFF;
	set_clocks(rd, GATE_GPIO, HEADS, 0, ddc_clocked);
}

/* ---- modes ------------------------------------------------------------------------- */

static udi_ubit32_t
bytes_per_pixel(udi_ubit8_t format)
{
	return format == UDI_X_DISPLAY_FMT_XRGB8888 ? 4 :
	       format == UDI_X_DISPLAY_FMT_RGB565 ? 2 : 0;
}

/* Do the timings fit the fields? A line has a multiple of 16 bytes. */
static int
timing_ok(const udi_x_display_mode_t *m)
{
	return udi_x_mode_sane(m) && m->hdisplay % 8 == 0 && m->hskew == 0 &&
	       !(m->flags & (UDI_X_DISPLAY_MODE_INTERLACE | UDI_X_DISPLAY_MODE_DBLSCAN)) &&
	       m->hdisplay <= MAX_WIDTH && m->vdisplay <= MAX_HEIGHT &&
	       m->htotal <= 4096 && m->vtotal <= 2048 &&
	       m->hsync_end - m->hsync_start < 256 && m->vsync_end - m->vsync_start < 64;
}

/* Make *m a mode as the head shows it, with the clock that it really has. */
static int
adapt_mode(rdata_t *rd, udi_ubit8_t h, udi_x_display_mode_t *m)
{
	const udi_x_display_mode_t *slower;
	const udi_ubit16_t preferred = (udi_ubit16_t)(m->flags & UDI_X_DISPLAY_MODE_PREFERRED);

	if (pick_clock(rd, h, &m->clock_khz) == NO_CLOCK) {
		/* The monitor would like it faster. Does the size do at 60 Hz? */
		slower = udi_x_dmt_find(m->hdisplay, m->vdisplay);
		if (slower == NULL)
			return 0;
		*m = *slower;
		m->flags |= preferred;
		if (pick_clock(rd, h, &m->clock_khz) == NO_CLOCK)
			return 0;
	}
	m->vrefresh_mhz = udi_x_mode_vrefresh_mhz(m);
	return timing_ok(m) && (udi_ubit32_t)m->hdisplay * m->vdisplay * 2 <= rd->fb_size;
}

static int
add_mode(rdata_t *rd, int n, udi_x_display_mode_t m)
{
	return adapt_mode(rd, HEAD_CRT, &m) ? udi_x_mode_add(rd->modes, n, MAX_MODES, &m) : n;
}

/* The monitor's modes first, then all others that the memory has room for, at
 * least with 16 bits a pixel. */
static void
build_modes(rdata_t *rd)
{
	udi_x_display_mode_t m[MAX_MODES];
	int i, k = 0, n = 0;

	rd->w_mm = rd->h_mm = 0;
	if (rd->have_edid)
		k = udi_x_edid_modes(rd->edid, m, MAX_MODES, &rd->w_mm, &rd->h_mm);
	else
		m[k++] = *udi_x_dmt_find(1024, 768);
	for (i = 0; i < k; i++)
		n = add_mode(rd, n, m[i]);
	for (i = 0; i < UDI_X_DMT_N; i++)
		n = add_mode(rd, n, udi_x_dmt[i]);
	if (n > 0)
		rd->modes[0].flags |= UDI_X_DISPLAY_MODE_PREFERRED;
	rd->head[HEAD_CRT].n_modes = (udi_ubit8_t)n;
}

/* read_edid() is done: is this another monitor than before? */
static void
take_edid(rdata_t *rd)
{
	if (rd->epoch != 0 && rd->ddc_ok == rd->have_edid &&
	    (!rd->ddc_ok || udi_memcmp(rd->ddc_buf, rd->edid, UDI_X_EDID_LEN) == 0))
		return;
	rd->have_edid = rd->ddc_ok;
	udi_memcpy(rd->edid, rd->ddc_buf, UDI_X_EDID_LEN);
	rd->epoch++;
	build_modes(rd);
}

/* The panel shows its own size only. Its timing is the standard one. */
static void
describe_panel(rdata_t *rd)
{
	const udi_x_display_mode_t *m = udi_x_dmt_find(rd->panel_w, rd->panel_h);

	rd->n_heads = 1;
	if (rd->panel_w == 0 && rd->panel_h == 0)
		return;
	if (m != NULL) {
		rd->panel_mode = *m;
		if (adapt_mode(rd, HEAD_PANEL, &rd->panel_mode)) {
			rd->panel_mode.flags |= UDI_X_DISPLAY_MODE_PREFERRED |
						UDI_X_DISPLAY_MODE_NATIVE;
			rd->head[HEAD_PANEL].n_modes = 1;
			rd->n_heads = 2;
			return;
		}
	}
	udi_debug_printf("udi_sm501: no timing for a panel of %ux%u\n",
			 (unsigned)rd->panel_w, (unsigned)rd->panel_h);
}

/* ---- a head goes dark ------------------------------------------------------------------- */

static void
head_finish(rdata_t *rd, udi_status_t st)
{
	rd->head_done(rd, st);
}

/*
 * The CRT is blank and the chip leaves out the syncs that the DPMS level names.
 * "Off" also ends the timing and the DAC's power. Both heads end with eight bits
 * a pixel and a black palette, which is what QEMU shows: it knows none of the
 * other ways.
 */
static void
dark_now(rdata_t *rd, udi_ubit32_t system, udi_ubit32_t misc, udi_ubit32_t control)
{
	const udi_ubit8_t h = rd->h;

	begin(rd);
	udi_memset(rd->mem + MEM_DATA / 4, 0, 1024);
	op(rd, OP_WORDS, hw[h].palette, MEM_DATA, 256);
	if (h == HEAD_CRT) {
		control &= DC_HSYNC_LOW | DC_VSYNC_LOW | DC_TIMING;
		if (rd->off)
			control &= ~DC_TIMING;
		control |= CRT_BLANK;
		/* On QEMU this bit selects which head the one screen shows. */
		if (!rd->head[HEAD_PANEL].lit || rd->head[HEAD_PANEL].dpms != 0)
			control |= CRT_OWN_DATA;
	} else
		control &= PANEL_WIRING | DC_HSYNC_LOW | DC_VSYNC_LOW;
	put(rd, hw[h].cursor, 0);
	put(rd, hw[h].control, control | DC_FIFO | DC_PLANE | DC_8BPP);
	if (h == HEAD_CRT) {
		put(rd, SYSTEM_CONTROL, (system & ~SYS_DPMS(3)) | SYS_DPMS(rd->level));
		put(rd, MISC_CONTROL, rd->level == 3 ? misc | MISC_DAC_OFF :
						       misc & ~MISC_DAC_OFF);
	}
	rd->head[h].darkened = TRUE;
	run(rd, rd->regs, head_finish);
}

/* The panel's power goes in the reverse order in which it comes, with pauses. */
static const udi_ubit32_t power_order[4] = {
	PANEL_VDD, PANEL_SIGNALS, PANEL_BIAS, PANEL_ENABLE
};

static void power_down(rdata_t *rd, udi_status_t st);

static void
power_pause_down(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		head_finish(rd, st);
	else
		wait_ms(rd, PANEL_MS, power_down);
}

static void
power_down(rdata_t *rd, udi_status_t st)
{
	(void)st;
	while (rd->power_step > 0) {
		rd->power_step--;
		if (rd->control & power_order[rd->power_step]) {
			rd->control &= ~power_order[rd->power_step];
			begin(rd);
			put(rd, DC_PANEL, rd->control);
			run(rd, rd->regs, power_pause_down);
			return;
		}
	}
	dark_now(rd, 0, 0, rd->control);
}

static void
dark_read(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		head_finish(rd, st);
		return;
	}
	rd->control = value(rd, 0);
	rd->power_step = 4;
	if (rd->h == HEAD_PANEL)
		power_down(rd, UDI_OK);
	else
		dark_now(rd, value(rd, 1), value(rd, 2), rd->control);
}

static void
dark(rdata_t *rd, udi_ubit8_t h, udi_ubit8_t level, udi_boolean_t off, done_op_t *done)
{
	rd->h = h;
	rd->level = level;
	rd->off = off;
	rd->head_done = done;
	begin(rd);
	get(rd, hw[h].control);
	get(rd, SYSTEM_CONTROL);
	get(rd, MISC_CONTROL);
	run(rd, rd->regs, dark_read);
}

/* ---- a head is lit -------------------------------------------------------------------------- */

static void power_up(rdata_t *rd, udi_status_t st);

static void
power_pause_up(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		head_finish(rd, st);
	else
		wait_ms(rd, PANEL_MS, power_up);
}

static void
power_up(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || rd->power_step == NELEM(power_order)) {
		head_finish(rd, st);
		return;
	}
	rd->control |= power_order[rd->power_step++];
	begin(rd);
	put(rd, DC_PANEL, rd->control);
	run(rd, rd->regs, power_pause_up);
}

/* Write a register, and at the end of the script read it back. */
#define CHECKED		7
struct setting {
	udi_ubit32_t reg, value;
};

static void
settings(const scanout_t *s, udi_ubit8_t h, udi_ubit32_t control, struct setting *v)
{
	const udi_x_display_mode_t *m = &s->mode;
	const udi_ubit32_t t = hw[h].timing;

	v[0].reg = hw[h].address;
	v[0].value = s->offset;
	v[1].reg = hw[h].offset;
	v[1].value = (udi_ubit32_t)m->hdisplay * bytes_per_pixel(s->format) << 16 | s->pitch;
	v[2].reg = t + H_TOTAL;
	v[2].value = (m->htotal - 1UL) << 16 | (m->hdisplay - 1UL);
	v[3].reg = t + H_SYNC;
	v[3].value = (udi_ubit32_t)(m->hsync_end - m->hsync_start) << 16 |
		     (m->hsync_start - 1UL);
	v[4].reg = t + V_TOTAL;
	v[4].value = (m->vtotal - 1UL) << 16 | (m->vdisplay - 1UL);
	v[5].reg = t + V_SYNC;
	v[5].value = (udi_ubit32_t)(m->vsync_end - m->vsync_start) << 16 |
		     (m->vsync_start - 1UL);
	v[6].reg = hw[h].control;		/* the last: it starts the scanout */
	v[6].value = control;
}

static void
light_written(rdata_t *rd, udi_status_t st)
{
	struct setting v[CHECKED];
	udi_ubit32_t i, got;

	settings(&rd->head[rd->h].scan, rd->h, rd->control, v);
	for (i = 0; st == UDI_OK && i < CHECKED; i++) {
		got = value(rd, rd->n - 1UL - CHECKED + i);
		if (i == 0)
			got &= FB_ADDRESS;
		if (i == CHECKED - 1 && rd->h == HEAD_CRT)
			got &= ~CRT_VSYNC;
		if (got != v[i].value) {
			udi_debug_printf("udi_sm501: register %05x reads %08x, not %08x\n",
					 (unsigned)v[i].reg, (unsigned)got,
					 (unsigned)v[i].value);
			st = UDI_STAT_HW_PROBLEM;
		}
	}
	if (st != UDI_OK || rd->h == HEAD_CRT) {
		head_finish(rd, st);
		return;
	}
	rd->power_step = 0;
	power_up(rd, UDI_OK);
}

static void
light_read(rdata_t *rd, udi_status_t st)
{
	const udi_ubit8_t h = rd->h;
	const scanout_t *s = &rd->head[h].scan;
	const udi_ubit16_t flags = s->mode.flags;
	const udi_ubit32_t system = value(rd, 0), misc = value(rd, 1);
	const udi_ubit32_t old = value(rd, 2), crt = value(rd, 3);
	struct setting v[CHECKED];
	udi_ubit32_t i;

	if (st != UDI_OK) {
		head_finish(rd, st);
		return;
	}
	rd->control = DC_FIFO | DC_PLANE | DC_TIMING |
		      (s->format == UDI_X_DISPLAY_FMT_XRGB8888 ? DC_32BPP : DC_16BPP) |
		      (flags & UDI_X_DISPLAY_MODE_NHSYNC ? DC_HSYNC_LOW : 0) |
		      (flags & UDI_X_DISPLAY_MODE_NVSYNC ? DC_VSYNC_LOW : 0) |
		      (h == HEAD_CRT ? CRT_OWN_DATA : old & PANEL_WIRING);
	begin(rd);
	if (h == HEAD_CRT) {
		put(rd, SYSTEM_CONTROL, system & ~(SYS_DPMS(3) | SYS_CRT_OFF));
		put(rd, MISC_CONTROL, misc & ~MISC_DAC_OFF);
	} else {
		put(rd, SYSTEM_CONTROL, system & ~SYS_PANEL_OFF);
		put(rd, VIDEO_CONTROL, DC_FIFO);
		put(rd, VIDEO_ALPHA, DC_FIFO);
		put(rd, ALPHA_CONTROL, DC_FIFO);
		put(rd, PANEL_PANNING, 0);
		put(rd, PANEL_WIDTH, (udi_ubit32_t)s->mode.hdisplay << 16);
		put(rd, PANEL_HEIGHT, (udi_ubit32_t)s->mode.vdisplay << 16);
		put(rd, PANEL_TOP_LEFT, 0);
		put(rd, PANEL_BOTTOM_RIGHT, (s->mode.vdisplay - 1UL) << 16 |
		    (s->mode.hdisplay - 1UL));
		/* see dark_now() */
		if (rd->head[HEAD_CRT].darkened)
			put(rd, DC_CRT, crt & ~CRT_OWN_DATA);
	}
	put(rd, hw[h].cursor, 0);
	settings(s, h, rd->control, v);
	put(rd, v[0].reg, v[0].value | FB_FLIP);
	for (i = 1; i < CHECKED; i++)
		put(rd, v[i].reg, v[i].value);
	for (i = 0; i < CHECKED; i++)
		get(rd, v[i].reg);
	if (h == HEAD_CRT)
		rd->head[h].darkened = FALSE;
	run(rd, rd->regs, light_written);
}

static void
light_clocked(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		head_finish(rd, st);
		return;
	}
	begin(rd);
	get(rd, SYSTEM_CONTROL);
	get(rd, MISC_CONTROL);
	get(rd, hw[rd->h].control);
	get(rd, DC_CRT);
	run(rd, rd->regs, light_read);
}

/* Show head[h].scan. The head is dark. */
static void
light(rdata_t *rd, udi_ubit8_t h, done_op_t *done)
{
	udi_ubit32_t khz = rd->head[h].scan.mode.clock_khz;
	udi_ubit8_t field = pick_clock(rd, h, &khz);

	rd->h = h;
	rd->head_done = done;
	set_clocks(rd, GATE_DISPLAY, h, field, light_clocked);
}

/* ---- client requests ------------------------------------------------------------------ */

/* Answer a request. The fields of a successful one are already set. */
static void
ack(udi_cb_t *gcb, udi_ubit8_t kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;

	switch (kind) {
	case Q_CONN:
		udi_x_display_connector_ack(UDI_MCB(gcb, udi_x_display_conn_cb_t), st);
		break;
	case Q_MODES:
		udi_x_display_modes_ack(UDI_MCB(gcb, udi_x_display_modes_cb_t), st);
		break;
	case Q_MODESET:
		udi_x_display_modeset_ack(UDI_MCB(gcb, udi_x_display_modeset_cb_t), st);
		break;
	case Q_FLIP:
		udi_x_display_flip_ack(UDI_MCB(gcb, udi_x_display_flip_cb_t), st);
		break;
	case Q_FLUSH:
		/* the pixels travel one way */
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

static void kick(rdata_t *rd);

/* q[0] is done: answer it and go on. */
static void
served(rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	udi_ubit8_t kind = rd->kind[0];
	int i;

	rd->q_n--;
	for (i = 0; i < rd->q_n; i++) {
		rd->q[i] = rd->q[i + 1];
		rd->kind[i] = rd->kind[i + 1];
	}
	rd->busy = rd->serving = FALSE;
	ack(gcb, kind, st);
	kick(rd);
}

static void
got_edid_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = buf;
	served(rd, UDI_OK);
}

static void
connector_done(rdata_t *rd, udi_status_t st)
{
	udi_x_display_conn_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_conn_cb_t);
	const udi_ubit8_t h = cb->connector;
	const head_t *head = &rd->head[h];

	if (st != UDI_OK) {
		served(rd, st);
		return;
	}
	if (h == HEAD_CRT)
		take_edid(rd);
	cb->type = h == HEAD_CRT ? UDI_X_DISPLAY_CONN_VGA : UDI_X_DISPLAY_CONN_UNKNOWN;
	/* A monitor without an EDID cannot be told from none. */
	cb->status = h == HEAD_PANEL || rd->have_edid ? UDI_X_DISPLAY_CONNECTED :
		     UDI_X_DISPLAY_STATUS_UNKNOWN;
	cb->flags = (udi_ubit8_t)((head->lit && head->dpms == 0 ?
				   UDI_X_DISPLAY_CONN_ACTIVE : 0) |
				  (h == HEAD_PANEL ? UDI_X_DISPLAY_CONN_INTERNAL : 0));
	cb->pipe_mask = (udi_ubit8_t)(1 << h);
	cb->width_mm = h == HEAD_CRT ? rd->w_mm : 0;
	cb->height_mm = h == HEAD_CRT ? rd->h_mm : 0;
	cb->n_modes = head->n_modes;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = h == HEAD_CRT ? rd->epoch : 1;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	if (h == HEAD_CRT && rd->have_edid)
		UDI_BUF_ALLOC(got_edid_buf, UDI_GCB(cb), rd->edid, UDI_X_EDID_LEN, rd->path);
	else
		served(rd, UDI_OK);
}

static void
serve_modes(rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	const udi_ubit32_t n = rd->head[cb->connector].n_modes;
	udi_ubit32_t i;

	cb->count = 0;
	cb->total = (udi_ubit16_t)n;
	for (i = cb->start; i < n && cb->count < UDI_X_DISPLAY_MODES_PER_CB; i++)
		cb->mode[cb->count++] = cb->connector == HEAD_PANEL ? rd->panel_mode :
					rd->modes[i];
	served(rd, UDI_OK);
}

/* Is there memory for this picture, at an address the chip can do? */
static udi_boolean_t
place_ok(rdata_t *rd, const scanout_t *s)
{
	const udi_ubit32_t need = s->pitch * s->mode.vdisplay;

	return s->offset % FB_ALIGN == 0 && need <= rd->fb_size &&
	       s->offset <= rd->fb_size - need;
}

static void
modeset_lit(rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_modeset_cb_t);

	if (st != UDI_OK)
		rd->head[rd->h].lit = FALSE;
	cb->pitch = rd->next.pitch;
	cb->pipe = rd->h;
	served(rd, st);
}

static void
modeset_dark(rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_modeset_cb_t);
	head_t *head = &rd->head[cb->connector];

	if (st != UDI_OK || (cb->flags & UDI_X_DISPLAY_MODESET_OFF)) {
		served(rd, st);
		return;
	}
	head->scan = rd->next;
	head->dpms = 0;
	head->lit = TRUE;
	light(rd, cb->connector, modeset_lit);
}

static void
serve_modeset(rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	const udi_ubit32_t bytes = bytes_per_pixel(cb->format);
	udi_ubit32_t khz = cb->mode.clock_khz;
	scanout_t *s = &rd->next;

	if (cb->flags & ~UDI_X_DISPLAY_MODESET_OFF) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (!(cb->flags & UDI_X_DISPLAY_MODESET_OFF)) {
		if (bytes == 0 || !timing_ok(&cb->mode) || cb->width != cb->mode.hdisplay ||
		    cb->height != cb->mode.vdisplay ||
		    pick_clock(rd, cb->connector, &khz) == NO_CLOCK ||
		    (cb->connector == HEAD_PANEL && (cb->width != rd->panel_w ||
						     cb->height != rd->panel_h))) {
			served(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		s->mode = cb->mode;
		s->format = cb->format;
		s->offset = cb->fb_offset;
		s->pitch = cb->width * bytes;
		/* The chip could leave a gap between the lines. QEMU cannot, and shows
		 * a wrong picture, so this has never been seen to work. */
		if ((cb->pitch != 0 && cb->pitch != s->pitch) || !place_ok(rd, s)) {
			served(rd, UDI_STAT_INVALID_STATE);
			return;
		}
	}
	/* The clock may only change in the dark. */
	rd->head[cb->connector].lit = FALSE;
	dark(rd, cb->connector, 3, TRUE, modeset_dark);
}

/* ---- flips ------------------------------------------------------------------------------------ */

static void
flip_done(rdata_t *rd, udi_status_t st)
{
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flip_cb_t);

	cb->frame_lo = cb->frame_hi = 0;	/* nobody counts them */
	cb->time.sec = cb->time.nsec = 0;
	cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	served(rd, st);
}

static void
flip_undone(rdata_t *rd, udi_status_t st)
{
	(void)st;
	flip_done(rd, UDI_STAT_HW_PROBLEM);
}

static void flip_status(rdata_t *rd, udi_status_t st);

static void
flip_poll(rdata_t *rd, udi_status_t st)
{
	(void)st;
	begin(rd);
	get(rd, SYSTEM_CONTROL);
	run(rd, rd->regs, flip_status);
}

/* The chip has the new address from the next vertical blank on. */
static void
flip_status(rdata_t *rd, udi_status_t st)
{
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flip_cb_t);
	head_t *head = &rd->head[cb->connector];

	if (st == UDI_OK && (value(rd, rd->n - 2UL) & hw[cb->connector].flip) &&
	    !(cb->flags & UDI_X_DISPLAY_FLIP_ASYNC)) {
		if (rd->flip_polls++ < FLIP_POLLS) {
			wait_ms(rd, 1, flip_poll);
			return;
		}
		udi_debug_printf("udi_sm501: a flip does not end\n");
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st != UDI_OK) {			/* the old picture stays */
		begin(rd);
		put(rd, hw[cb->connector].address, head->scan.offset | FB_FLIP);
		run(rd, rd->regs, flip_undone);
		return;
	}
	head->scan.offset = cb->fb_offset;
	flip_done(rd, UDI_OK);
}

static void
serve_flip(rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	const head_t *head = &rd->head[cb->connector];

	if (cb->flags & ~UDI_X_DISPLAY_FLIP_ASYNC) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->next = head->scan;
	rd->next.offset = cb->fb_offset;
	if (!head->lit || head->dpms != 0 || !place_ok(rd, &rd->next)) {
		served(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	rd->flip_polls = 0;
	begin(rd);
	put(rd, hw[cb->connector].address, cb->fb_offset | FB_FLIP);
	get(rd, SYSTEM_CONTROL);
	run(rd, rd->regs, flip_status);
}

/* ---- pixels from the client --------------------------------------------------------------- */

/*
 * Copy as many rows of the client's data as fit in the script's memory. The data
 * is a string of bytes in the framebuffer's order. Words are four times as fast,
 * and have to have the value that the bytes have in this order.
 */
static void
flush_step(rdata_t *rd, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flush_cb_t);
	const scanout_t *s = &rd->head[cb->connector].scan;
	const udi_ubit32_t bytes = bytes_per_pixel(s->format);
	udi_ubit32_t row, to, i, data = MEM_DATA;
	const udi_x_display_rect_t *r;
	const udi_ubit8_t *b;

	if (st != UDI_OK || rd->fl_rect == cb->n_rects) {
		served(rd, st);
		return;
	}
	begin(rd);
	while (rd->fl_rect < cb->n_rects) {
		r = &cb->rect[rd->fl_rect];
		row = r->w * bytes;
		if (row > MEM_SIZE - data || rd->n == MAX_ENTRIES - 1)
			break;
		udi_buf_read(cb->data_buf, rd->fl_at, row, (char *)rd->mem + data);
		to = s->offset + (r->y + rd->fl_row) * s->pitch + r->x * bytes;
		if (((to | row) & 3) == 0) {
			for (i = 0; i < row / 4; i++) {
				b = (const udi_ubit8_t *)(rd->mem + data / 4 + i);
				rd->mem[data / 4 + i] = b[0] | (udi_ubit32_t)b[1] << 8 |
					(udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
			}
			op(rd, OP_WORDS, to, data, row / 4);
		} else
			op(rd, OP_BYTES, to, data, row);
		rd->fl_at += row;
		data += (row + 3) & ~(udi_ubit32_t)3;
		if (++rd->fl_row == r->h) {
			rd->fl_row = 0;
			rd->fl_rect++;
		}
	}
	run(rd, rd->fb, flush_step);
}

static void
serve_flush(rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	const head_t *head = &rd->head[cb->connector];
	const udi_x_display_rect_t *r;
	udi_ubit32_t i, need = 0;

	if (cb->n_rects == 0 || cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (!head->lit) {
		served(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 ||
		    (udi_ubit32_t)r->x + r->w > head->scan.mode.hdisplay ||
		    (udi_ubit32_t)r->y + r->h > head->scan.mode.vdisplay) {
			served(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		need += r->w * bytes_per_pixel(head->scan.format) * r->h;
	}
	if (cb->data_buf == NULL) {		/* the client drew in place */
		served(rd, UDI_OK);
		return;
	}
	if (cb->data_buf->buf_size < need) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->fl_rect = rd->fl_row = rd->fl_at = 0;
	flush_step(rd, UDI_OK);
}

/* ---- control ------------------------------------------------------------------------------- */

static void
dpms_done(rdata_t *rd, udi_status_t st)
{
	udi_x_display_ctrl_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_ctrl_cb_t);

	/* After a failure it counts as off, and the client may try again. */
	rd->head[cb->connector].dpms = st != UDI_OK ? 3 : (udi_ubit8_t)cb->value;
	served(rd, st);
}

static void
serve_ctrl(rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	head_t *head = &rd->head[cb->connector];

	if (cb->op != UDI_X_DISPLAY_CTRL_DPMS)
		served(rd, UDI_STAT_NOT_SUPPORTED);
	else if (cb->value > 3)
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
	else if (!head->lit)
		served(rd, UDI_STAT_INVALID_STATE);
	else if (cb->value == head->dpms)
		served(rd, UDI_OK);
	else if (cb->value == 0)
		light(rd, cb->connector, dpms_done);
	else
		dark(rd, cb->connector, (udi_ubit8_t)cb->value, FALSE, dpms_done);
}

/* ---- suspend and resume ----------------------------------------------------------------------- */

static void
tell_state_lost(rdata_t *rd)
{
	udi_x_display_event_cb_t *ev = rd->event;

	if (!rd->state_lost || ev == NULL || rd->child_unbind != NULL)
		return;
	rd->state_lost = FALSE;
	rd->event = NULL;
	ev->kind = UDI_X_DISPLAY_EV_HOTPLUG;
	ev->connector = HEAD_CRT;
	ev->status = rd->have_edid ? UDI_X_DISPLAY_CONNECTED : UDI_X_DISPLAY_STATUS_UNKNOWN;
	ev->flags = UDI_X_DISPLAY_EVF_STATE_LOST;
	ev->frame_lo = ev->frame_hi = ev->stamp = 0;
	ev->time.sec = ev->time.nsec = 0;
	ev->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	udi_x_display_event_ind(ev);
}

/* One head after the other. The memory keeps the pictures. A display that DPMS
 * has off goes all the way off as well, and comes back as DPMS had it, except
 * that the syncs stay away. */
static void
pm_next(rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *cb = rd->pm;
	const udi_boolean_t suspend = rd->pm_op == UDI_DMGMT_SUSPEND;
	head_t *head;
	udi_ubit8_t h;

	if (st != UDI_OK) {
		rd->head[rd->pm_head - 1].lit = FALSE;
		rd->pm_status = st;
	}
	while (rd->pm_head < rd->n_heads) {
		h = rd->pm_head++;
		head = &rd->head[h];
		if (!head->lit)
			continue;
		if (suspend)
			dark(rd, h, 3, TRUE, pm_next);
		else if (head->dpms == 0)
			light(rd, h, pm_next);
		else
			dark(rd, h, head->dpms, FALSE, pm_next);
		return;
	}
	rd->suspended = suspend && rd->pm_status == UDI_OK;
	rd->pm = NULL;
	rd->busy = FALSE;
	if (rd->pm_status != UDI_OK) {
		/* Nobody resumes a driver that did not suspend. It goes on, with
		 * everything dark. */
		if (suspend)
			for (h = 0; h < rd->n_heads; h++)
				rd->head[h].lit = FALSE;
		rd->state_lost = TRUE;
		tell_state_lost(rd);
	}
	udi_devmgmt_ack(cb, 0, rd->pm_status);
	kick(rd);
}

/* ---- what comes next ------------------------------------------------------------------------- */

/* Start q[0]. */
static void
serve(rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];
	udi_ubit8_t conn;

	rd->busy = rd->serving = TRUE;
	switch (rd->kind[0]) {
	case Q_CONN: conn = UDI_MCB(gcb, udi_x_display_conn_cb_t)->connector; break;
	case Q_MODES: conn = UDI_MCB(gcb, udi_x_display_modes_cb_t)->connector; break;
	case Q_MODESET: conn = UDI_MCB(gcb, udi_x_display_modeset_cb_t)->connector; break;
	case Q_FLIP: conn = UDI_MCB(gcb, udi_x_display_flip_cb_t)->connector; break;
	case Q_FLUSH: conn = UDI_MCB(gcb, udi_x_display_flush_cb_t)->connector; break;
	default: conn = UDI_MCB(gcb, udi_x_display_ctrl_cb_t)->connector; break;
	}
	if (conn >= rd->n_heads) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	switch (rd->kind[0]) {
	case Q_CONN:
		/* There is no hot-plug signal, so look each time. */
		if (conn == HEAD_CRT)
			read_edid(rd, connector_done);
		else
			connector_done(rd, UDI_OK);
		break;
	case Q_MODES: serve_modes(rd, UDI_MCB(gcb, udi_x_display_modes_cb_t)); break;
	case Q_MODESET: serve_modeset(rd, UDI_MCB(gcb, udi_x_display_modeset_cb_t)); break;
	case Q_FLIP: serve_flip(rd, UDI_MCB(gcb, udi_x_display_flip_cb_t)); break;
	case Q_FLUSH: serve_flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t)); break;
	default: serve_ctrl(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t)); break;
	}
}

/* Nothing runs: start what comes next. */
static void
kick(rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (rd->busy)
		return;
	if (rd->pm != NULL) {
		rd->busy = TRUE;
		rd->pm_head = 0;
		rd->pm_status = UDI_OK;
		pm_next(rd, UDI_OK);
		return;
	}
	if (cb != NULL) {
		if (rd->event == NULL)
			return;			/* event_res comes here again */
		udi_cb_free(UDI_GCB(rd->event));
		rd->event = NULL;
		rd->state_lost = FALSE;
		rd->child_unbind = NULL;
		rd->child_bound = FALSE;
		udi_x_display_unbind_ack(cb);
	}
	/* The screen keeps its picture, which is in the chip's own memory. */
	if (rd->unbind != NULL && !rd->child_bound) {
		rd->busy = TRUE;		/* the last thing it does */
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
		return;
	}
	if (rd->q_n > 0 && !rd->suspended)
		serve(rd);
}

/* ---- udi_x_display provider ----------------------------------------------------------- */

static void
enqueue(rdata_t *rd, udi_cb_t *gcb, udi_ubit8_t kind)
{
	if (rd->child_unbind != NULL) {
		ack(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->q_n == QUEUE) {
		ack(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->q[rd->q_n] = gcb;
	rd->kind[rd->q_n++] = kind;
	kick(rd);
}

static void
disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->event = UDI_MCB(new_cb, udi_x_display_event_cb_t);
	rd->child_bound = TRUE;
	udi_x_display_bind_ack(UDI_MCB(gcb, udi_x_display_bind_cb_t), UDI_OK);
}

static void
bind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_status_t st = UDI_OK;

	if (cb->fw_buf != NULL)			/* nothing for us */
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION)
		st = UDI_STAT_ATTR_MISMATCH;
	else if (!rd->running)
		st = UDI_STAT_CANNOT_BIND;
	cb->meta_version = UDI_X_DISPLAY_VERSION;
	cb->max_req = QUEUE;
	cb->n_ind = 1;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA |
		   UDI_X_DISPLAY_CAP_FLIP;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;
	cb->fb_size = rd->fb_size;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = MAX_WIDTH;
	cb->max_height = MAX_HEIGHT;
	cb->pitch_align = FB_ALIGN;
	cb->vendor_id = PCI_ID_SM501 & 0xFFFF;
	cb->device_id = PCI_ID_SM501 >> 16;
	cb->n_connectors = rd->n_heads;
	cb->n_pipes = rd->n_heads;
	cb->fb_regset = REGSET_MEMORY;
	cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	cb->n_planes = 1;
	cb->reserved = 0;
	if (st != UDI_OK) {
		udi_x_display_bind_ack(cb, st);
		return;
	}
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_DISP_EVENT, UDI_GCB(cb)->channel);
}

/* What q[0] has started ends first. */
static void
unbind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	const int first = rd->serving ? 1 : 0;

	rd->child_unbind = cb;
	while (rd->q_n > first) {
		rd->q_n--;
		ack(rd->q[rd->q_n], rd->kind[rd->q_n], UDI_STAT_TERMINATED);
	}
	kick(rd);
}

static void
connector_req(udi_x_display_conn_cb_t *cb)
{
	cb->edid_buf = NULL;
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
modes_req(udi_x_display_modes_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
modeset_req(udi_x_display_modeset_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
flip_req(udi_x_display_flip_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
flush_req(udi_x_display_flush_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	enqueue(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

static void
event_res(udi_x_display_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->event = cb;
	tell_state_lost(rd);
	kick(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_finish(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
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
	rd->cfg = rd->regs = rd->fb = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bind_edid(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	take_edid(rd);
	if (rd->head[HEAD_CRT].n_modes == 0) {
		bind_finish(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("udi_sm501: revision %02x, %u KiB, %u modes, %s%s\n",
			 (unsigned)(rd->id & 0xFF), (unsigned)(rd->fb_size >> 10),
			 (unsigned)rd->head[HEAD_CRT].n_modes,
			 rd->have_edid ? "EDID" : "no EDID",
			 rd->n_heads > 1 ? ", panel" : "");
	rd->running = TRUE;
	bind_finish(rd, UDI_OK);
}

static void
fb_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->fb = h;
	read_edid(rd, bind_edid);
}

static void
probe_done(rdata_t *rd, udi_status_t st)
{
	static const udi_ubit8_t mib[8] = { 4, 8, 16, 32, 64, 2, 0, 0 };
	const udi_ubit32_t dram = value(rd, 1);

	rd->id = value(rd, 0);
	rd->fb_size = (udi_ubit32_t)mib[DRAM_SIZE(dram)] << 20;
	rd->pll2 = PLL2_MHZ(value(rd, 2)) * 1000UL;
	if (rd->platform && rd->size[REGSET_MEMORY] < rd->fb_size)
		rd->fb_size = rd->size[REGSET_MEMORY] & ~(udi_ubit32_t)(FB_ALIGN - 1);
	if (st == UDI_OK && ((rd->id & ID_MASK) != ID_SM501 || rd->fb_size < MIN_MEMORY)) {
		udi_debug_printf("udi_sm501: ID %08x, memory %08x\n", (unsigned)rd->id,
				 (unsigned)dram);
		st = UDI_STAT_CANNOT_BIND;
	}
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	if (rd->platform)
		rd->fb_size -= USB_MEMORY;
	describe_panel(rd);
	udi_pio_map(fb_mapped, rd->bus_gcb, REGSET_MEMORY, 0, rd->fb_size, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	begin(rd);
	get(rd, DEVICE_ID);
	get(rd, DRAM_CONTROL);
	get(rd, MISC_TIMING);
	run(rd, h, probe_done);
}

static void
map_regs(rdata_t *rd)
{
	udi_pio_map(regs_mapped, rd->bus_gcb, REGSET_REGS, 0, REGS_LEN, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
config_done(rdata_t *rd, udi_status_t st)
{
	int i;

	/* A BAR that nobody has assigned can still have its type bits. */
	for (i = 0; st == UDI_OK && i < 3; i++)
		if (i == 0 ? value(rd, 0) != PCI_ID_SM501 :
			     !(value(rd, i) & ~0xFUL) || (value(rd, i) & 1)) {
			udi_debug_printf("udi_sm501: ID %08x, BARs %08x and %08x\n",
					 (unsigned)value(rd, 0), (unsigned)value(rd, 1),
					 (unsigned)value(rd, 2));
			st = UDI_STAT_CANNOT_BIND;
		}
	if (st != UDI_OK)
		bind_finish(rd, st);
	else
		map_regs(rd);
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	begin(rd);
	get(rd, 0);
	get(rd, PCI_BARS);
	get(rd, PCI_BARS + 4);
	run(rd, h, config_done);
}

/* The panel's size is the board's to say: the chip cannot find out. */
static const char *const attr_names[] = {
	"bus_type", "plat_reg0_size", "plat_reg1_size", "panel_width", "panel_height"
};

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
			       UDI_ATTR32_GET(rd->attr_value) : 0;

	switch (rd->attr) {
	case 0:
		rd->platform = type == UDI_ATTR_STRING &&
			       udi_strcmp((char *)rd->attr_value, "platform") == 0;
		break;
	case 1:
	case 2:
		rd->size[rd->attr - 1] = v;
		break;
	case 3:
		rd->panel_w = v;
		break;
	default:
		rd->panel_h = v;
		break;
	}
	if (++rd->attr < NELEM(attr_names)) {
		udi_instance_attr_get(got_attr, gcb, attr_names[rd->attr], 0,
				      rd->attr_value, sizeof rd->attr_value);
		return;
	}
	if (!rd->platform)
		udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, 256, script_list,
			    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
	else if (rd->size[REGSET_REGS] < REGS_LEN) {
		udi_debug_printf("udi_sm501: too few registers\n");
		bind_finish(rd, UDI_STAT_CANNOT_BIND);
	} else
		map_regs(rd);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->attr = 0;
	udi_instance_attr_get(got_attr, gcb, attr_names[0], 0, rd->attr_value,
			      sizeof rd->attr_value);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_mem_alloc(got_mem, gcb, MEM_SIZE, UDI_MEM_MOVABLE);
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
	udi_buf_path_alloc(got_path, gcb);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);	/* the driver uses no DMA */
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* the unbind will not see it */
		bind_finish(rd, st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* ---- unbind ------------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->fb);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->cfg);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* This device has no interrupt, so these two never come. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management --------------------------------------------------------------------------- */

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
		if (rd->running) {
			cb->attr_valid_length = 0;
			cb->child_ID = 0;
			udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_DISP);
			return;
		}
		/* fall through */
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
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
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	switch (mgmt_op) {
	case UDI_DMGMT_SUSPEND:
	case UDI_DMGMT_RESUME:
		if (!rd->running || rd->pm != NULL ||
		    (mgmt_op == UDI_DMGMT_SUSPEND) == rd->suspended)
			break;
		rd->pm = cb;
		rd->pm_op = mgmt_op;
		kick(rd);			/* after the request being served */
		return;
	case UDI_DMGMT_UNBIND:
		if (rd->bus_gcb == NULL || rd->unbind != NULL)
			break;
		rd->running = FALSE;
		rd->unbind = cb;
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

/* ---- init tables ---------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_x_display_provider_ops_t disp_ops = {
	disp_channel_event_ind, bind_req, unbind_req, connector_req, modes_req,
	modeset_req, flip_req, flush_req, ctrl_req, event_res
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
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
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
