/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pl11x/pl11x.c -- UDI display driver for the Arm PrimeCell colour
 * LCD controllers PL110 and PL111, a udi_x_display provider. See PROVENANCE.md.
 * One region, strict C90.
 *
 * The controller reads the picture from memory by itself. The driver allocates
 * that memory at bind, in one piece, with room for two pictures of the largest
 * mode. It is not in a register set, so a client cannot map it. Pixels come
 * with flush_req and are copied. A client may show any part of the memory.
 *
 * Register access. The region writes a list of registers to write or read into
 * memory, and one trans list, script_list, runs it.
 *
 * Requests are served one at a time in order. A request is a chain of steps,
 * each of which ends in a register script, a timer or the wait for a latch.
 * The hardware takes over a new base address at the next vertical sync and
 * says so with the interrupt LNBU. Flips, and modesets as their last step,
 * wait for it. The wait also looks at the raw interrupt status from a timer,
 * which makes the driver work without an interrupt.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_display.h>
#include "pl11x_hw.h"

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

#define REGSET_LCD	0
#define REGSET_SYS_CLCD	1

#define INTR_CBS	4
#define EVENT_CBS	2		/* events with the client */
#define QUEUE		8		/* requests accepted at once */
#define MODES		3

#define POWER_MS	20		/* between the steps of the power sequence */
#define POLL_MS		40		/* two frames: the interrupt comes first */
#define NO_INTR_POLL_MS	4
#define LATCH_MS	200		/* then the controller does not run */

/* ---- register scripts ----------------------------------------------------------- */

/* Word 0 is the number of entries. An entry is a register and its value. */
#define SCRIPT_READ	1		/* added to a register to be read */
#define MAX_ENTRIES	12
#define SCRIPT_SIZE	((1 + 2 * MAX_ENTRIES) * sizeof (udi_ubit32_t))

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define MINUS(n)	((udi_ubit16_t)(0x10000L - (n)))
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define LDM(ra, rd)	{ UDI_PIO_LOAD + UDI_PIO_MEM + (ra), B4, (rd) }
#define STM(ra, rs)	{ UDI_PIO_STORE + UDI_PIO_MEM + (ra), B4, (rs) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define ADDI(r, v)	{ UDI_PIO_ADD_IMM + (r), B4, (v) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* R0 entries left, R1 register, R3 value, R6 place in the script. */
static udi_pio_trans_t script_list[] = {
	IMM(R6, 0), LDM(R6, R0),
	LABEL(1),
	SKIPNZ(R0), ENDI(0),
	ADDI(R0, MINUS(1)),
	ADDI(R6, 4), LDM(R6, R1), ADDI(R6, 4),
	MOV(R2, R1), ANDI(R2, SCRIPT_READ), SKIPZ(R2), BR(2),
	LDM(R6, R3), { UDI_PIO_OUT_IND + R3, B4, R1 }, BR(1),
	LABEL(2),
	ADDI(R1, MINUS(SCRIPT_READ)),
	{ UDI_PIO_IN_IND + R3, B4, R1 }, STM(R6, R3), BR(1)
};

/* Interrupt preprocessing: clear what is pending and enabled, and hand it to
 * the region. Nothing pending means that the interrupt is somebody else's. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_MIS), ANDI(R0, INT_ALL),
	SKIPNZ(R0), BR(9),
	OUT(R0, R_ICR),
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

/* The wait for LNBU. */
enum { L_NONE, L_ARMING, L_WAIT, L_ENDING };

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

	/* resources */
	udi_pio_handle_t regs, sys_clcd, intr_regs;
	udi_ubit32_t	*script;
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cbs;

	/* the controller */
	udi_ubit32_t	clock_khz;		/* CLCDCLK */
	udi_ubit32_t	regs_size, n_regsets;
	udi_boolean_t	pl111, versatile;
	udi_ubit16_t	r_ctrl, r_imsc;
	udi_ubit32_t	ctrl;			/* LCDControl as last written */
	udi_ubit32_t	imsc;			/* and the interrupt mask */
	udi_ubit32_t	sys;			/* the other bits of SYS_CLCD */
	udi_boolean_t	ours;			/* it shows our memory */

	/* framebuffer */
	udi_dma_handle_t fb_dmah;
	udi_boolean_t	have_fb;
	udi_ubit8_t	*fb;
	udi_ubit32_t	fb_bus, fb_size;

	/* the engine: what to do after a script, a pause, ... */
	step_t		*io_done, *slept, *dark_done, *light_done, *latch_done;
	udi_ubit8_t	latch;			/* L_* */
	udi_boolean_t	latch_timer;		/* it sleeps until the next look */
	udi_ubit32_t	latch_seen;		/* INT_* */
	udi_ubit32_t	latch_ms;
	udi_status_t	failure;		/* while the failed step is undone */

	/* what is on the screen, or was before DPMS switched it off */
	udi_boolean_t	lit, dpms_off;
	udi_ubit16_t	w, h;
	udi_ubit8_t	fmt;
	udi_ubit32_t	pitch, off;
	udi_ubit32_t	timing[3];
	udi_ubit32_t	stamp;

	/* modes */
	udi_x_display_mode_t mode[MODES];
	udi_ubit8_t	n_modes;

	/* client requests: q[0] is being served if `serving' */
	udi_cb_t	*q[QUEUE];
	udi_ubit8_t	qk[QUEUE];
	udi_ubit8_t	qn;
	udi_boolean_t	serving;

	udi_boolean_t	child_bound;
	udi_x_display_bind_cb_t *child_unbind;

	/* events */
	udi_x_display_event_cb_t *event[EVENT_CBS];
	udi_ubit8_t	n_events;		/* here */
	udi_ubit8_t	n_event_cbs;		/* in all */
	udi_boolean_t	vblank_on;
	udi_ubit32_t	frame_lo, frame_hi;

	/* power management */
	udi_mgmt_cb_t	*pm_cb;
	udi_ubit8_t	pm_op;
	udi_boolean_t	pm_busy;		/* also while it unbinds */
	udi_boolean_t	suspended;
	udi_boolean_t	state_lost;		/* the client does not know yet */

	udi_ubit32_t	n_intr, n_polled;
} rdata_t;

static void kick(rdata_t *rd);
static void tell_state_lost(rdata_t *rd);

/* ---- engine ----------------------------------------------------------------------- */

static void
begin(rdata_t *rd)
{
	rd->script[0] = 0;
}

static void
entry(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	udi_ubit32_t *e = rd->script + 1 + 2 * rd->script[0]++;

	udi_assert(rd->script[0] <= MAX_ENTRIES);
	e[0] = reg;
	e[1] = v;
}

#define WR(rd, reg, v)	entry(rd, reg, v)
#define RD(rd, reg)	entry(rd, (udi_ubit32_t)(reg) + SCRIPT_READ, 0)
#define VALUE(rd, i)	((rd)->script[2 + 2 * (i)])

static void
set_mask(rdata_t *rd, udi_ubit32_t interrupts)
{
	rd->imsc = interrupts;
	WR(rd, rd->r_imsc, interrupts);
}

static void
script_ended(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	rd->io_done(rd, st);
}

static void
run(rdata_t *rd, udi_pio_handle_t pio, step_t *done)
{
	rd->io_done = done;
	udi_pio_trans(script_ended, rd->io_gcb, pio, 0, NULL, rd->script);
}

static void
timer(rdata_t *rd, udi_ubit32_t ms, udi_timer_expired_call_t *expired)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	udi_timer_start(expired, rd->timer_gcb, t);
}

static void
pause_over(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->slept(rd, UDI_OK);
}

static void
pause_ms(rdata_t *rd, udi_ubit32_t ms, step_t *done)
{
	rd->slept = done;
	timer(rd, ms, pause_over);
}

/* ---- the wait for the next frame ----------------------------------------------------- */

static udi_ubit32_t
wanted_interrupts(rdata_t *rd)
{
	return (rd->vblank_on ? INT_VCOMP : 0) |
	       (rd->latch == L_ARMING ? INT_LNBU | INT_MBERROR : 0);
}

static void
latch_masked(rdata_t *rd, udi_status_t st)
{
	rd->latch = L_NONE;
	if (rd->failure == UDI_OK)
		rd->failure = st;
	rd->latch_done(rd, rd->failure);
}

static void
latch_end(rdata_t *rd, udi_status_t st)
{
	rd->latch = L_ENDING;
	rd->failure = st;
	begin(rd);
	set_mask(rd, wanted_interrupts(rd));
	WR(rd, R_ICR, INT_LNBU | INT_MBERROR);
	run(rd, rd->regs, latch_masked);
}

static void latch_look(udi_cb_t *gcb);

static void
latch_check(rdata_t *rd)
{
	udi_ubit32_t ms = rd->intr_attached ? POLL_MS : NO_INTR_POLL_MS;

	if (rd->latch_seen & INT_MBERROR) {
		udi_debug_printf("pl11x: bus error while reading the picture\n");
		latch_end(rd, UDI_STAT_HW_PROBLEM);
	} else if (rd->latch_seen & INT_LNBU) {
		latch_end(rd, UDI_OK);
	} else if (rd->child_unbind != NULL && rd->serving) {
		/* not a resume, which the leaving client does not concern */
		latch_end(rd, UDI_STAT_TERMINATED);
	} else if (rd->latch_ms >= LATCH_MS) {
		udi_debug_printf("pl11x: no new frame for %u ms\n",
				 (unsigned)rd->latch_ms);
		latch_end(rd, UDI_STAT_HW_PROBLEM);
	} else {
		rd->latch_ms += ms;
		rd->latch_timer = TRUE;
		timer(rd, ms, latch_look);
	}
}

static void
latch_looked(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t raw = VALUE(rd, 0) & (INT_LNBU | INT_MBERROR);

	if (st != UDI_OK) {
		latch_end(rd, st);
		return;
	}
	if (raw & ~rd->latch_seen)
		rd->n_polled++;
	rd->latch_seen |= raw;
	latch_check(rd);
}

static void
latch_look(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->latch_timer = FALSE;
	begin(rd);
	RD(rd, R_RIS);
	run(rd, rd->regs, latch_looked);
}

/* Something has happened that may end the wait. */
static void
latch_poke(rdata_t *rd)
{
	if (rd->latch == L_WAIT && rd->latch_timer) {
		udi_timer_cancel(rd->timer_gcb);
		rd->latch_timer = FALSE;
		latch_check(rd);
	}
}

static void
latch_armed(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		latch_end(rd, st);
		return;
	}
	rd->latch = L_WAIT;
	latch_check(rd);
}

/*
 * Run the script that has been begun, then wait until the controller has taken
 * over the base address. LNBU is cleared after the address was written. If the
 * frame begins between the two, the wait takes one frame longer than needed.
 * In the other order it could end a frame early.
 */
static void
latch(rdata_t *rd, step_t *done)
{
	rd->latch = L_ARMING;
	rd->latch_seen = 0;
	rd->latch_ms = 0;
	rd->latch_timer = FALSE;
	rd->latch_done = done;
	WR(rd, R_ICR, INT_LNBU | INT_MBERROR);
	set_mask(rd, wanted_interrupts(rd));
	run(rd, rd->regs, latch_armed);
}

/* ---- power sequence --------------------------------------------------------------------- */

static void
dark_done(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->ours = FALSE;
	rd->dark_done(rd, UDI_OK);
}

static void
dark_disabled(rdata_t *rd, udi_status_t st)
{
	/* The DMA may finish the line or frame it was in. */
	(void)st;
	pause_ms(rd, POWER_MS, dark_done);
}

static void
dark_board(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK || !rd->versatile) {
		dark_disabled(rd, st);
		return;
	}
	begin(rd);
	WR(rd, 0, rd->sys);
	run(rd, rd->sys_clcd, dark_disabled);
}

static void
dark_unpowered(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->ctrl = 0;
	begin(rd);
	WR(rd, rd->r_ctrl, 0);
	run(rd, rd->regs, dark_board);
}

static void
dark_masked(rdata_t *rd, udi_status_t st)
{
	(void)st;
	pause_ms(rd, POWER_MS, dark_unpowered);
}

/* Switch the display off in the order that the manual demands. The controller
 * does not read our memory any more when `done' is called. */
static void
dark(rdata_t *rd, step_t *done)
{
	rd->dark_done = done;
	if (!(rd->ctrl & CR_EN)) {
		done(rd, UDI_OK);
		return;
	}
	rd->ctrl &= ~CR_PWR;
	begin(rd);
	set_mask(rd, 0);
	WR(rd, rd->r_ctrl, rd->ctrl);
	run(rd, rd->regs, dark_masked);
}

static void
light_undone(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->light_done(rd, rd->failure);
}

static void
light_failed(rdata_t *rd, udi_status_t st)
{
	rd->failure = st;
	dark(rd, light_undone);
}

static void
light_latched(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		light_failed(rd, st);
	else
		rd->light_done(rd, UDI_OK);
}

static void
light_power(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->ctrl |= CR_PWR;
	begin(rd);
	WR(rd, rd->r_ctrl, rd->ctrl);
	latch(rd, light_latched);
}

static void
light_enabled(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		light_failed(rd, st);
	else
		pause_ms(rd, POWER_MS, light_power);
}

static void
light_timing(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t bpp;

	if (st != UDI_OK) {
		light_failed(rd, st);
		return;
	}
	/* The pixels have red in their high bits. The controller takes red from
	 * the low bits unless BGR is set. The Versatile's logic behind the PL110
	 * expects 5:6:5 pixels as they are in memory. */
	if (rd->fmt == UDI_X_DISPLAY_FMT_XRGB8888)
		bpp = CR_BPP(BPP_888) | CR_BGR;
	else if (rd->pl111)
		bpp = CR_BPP(BPP_565) | CR_BGR;
	else
		bpp = CR_BPP(BPP_1555);
	rd->ctrl = CR_EN | CR_TFT | CR_VCOMP_FRONT | bpp;
	rd->ours = TRUE;
	begin(rd);
	set_mask(rd, 0);
	WR(rd, R_TIMING0, rd->timing[0]);
	WR(rd, R_TIMING1, rd->timing[1]);
	WR(rd, R_TIMING2, rd->timing[2]);
	WR(rd, R_TIMING3, 0);
	WR(rd, R_UPBASE, rd->fb_bus + rd->off);
	WR(rd, R_LPBASE, 0);
	WR(rd, R_ICR, INT_ALL);
	WR(rd, rd->r_ctrl, rd->ctrl);
	run(rd, rd->regs, light_enabled);
}

/* Switch the display on with what `rd' says, from the dark. Afterwards it runs,
 * or it is dark again and `done' gets the reason. */
static void
light(rdata_t *rd, step_t *done)
{
	rd->light_done = done;
	if (!rd->versatile) {
		light_timing(rd, UDI_OK);
		return;
	}
	begin(rd);
	WR(rd, 0, rd->sys | CLCD_IO_ON | CLCD_PWR3V5 |
	   (rd->fmt == UDI_X_DISPLAY_FMT_RGB565 ? CLCD_MODE_565 : CLCD_MODE_888));
	run(rd, rd->sys_clcd, light_timing);
}

/* ---- modes ---------------------------------------------------------------------------------- */

static udi_ubit32_t
distance(udi_ubit32_t a, udi_ubit32_t b)
{
	return a > b ? a - b : b - a;
}

/*
 * The divisor of CLCDCLK that comes closest to a pixel clock, or 0 if that is
 * off by more than 1/16. A 60 Hz mode then has 56 to 64 Hz, which displays
 * accept.
 */
static udi_ubit32_t
divisor_for(rdata_t *rd, udi_ubit32_t khz)
{
	udi_ubit32_t d;

	if (khz == 0)
		return 0;
	d = rd->clock_khz / khz;
	if (d == 0 || distance(rd->clock_khz / d, khz) >
		      distance(rd->clock_khz / (d + 1), khz))
		d++;
	if (d > MAX_DIVISOR || distance(rd->clock_khz / d, khz) > khz / 16)
		return 0;
	return d;
}

/* The timing registers for a mode, or FALSE if they cannot hold it. */
static udi_boolean_t
timing_for(rdata_t *rd, const udi_x_display_mode_t *m, udi_ubit32_t *t)
{
	udi_ubit32_t d, hsync, hfront, hback, vsync, vfront, vback;

	/* in this order, or the differences below are not what they seem */
	if (m->hdisplay == 0 || m->hdisplay >= m->hsync_start ||
	    m->hsync_start >= m->hsync_end || m->hsync_end >= m->htotal ||
	    m->vdisplay == 0 || m->vdisplay > m->vsync_start ||
	    m->vsync_start >= m->vsync_end || m->vsync_end > m->vtotal ||
	    m->hdisplay % 16 != 0 || m->hdisplay > MAX_WIDTH ||
	    m->vdisplay > MAX_HEIGHT ||
	    (m->flags & (UDI_X_DISPLAY_MODE_INTERLACE | UDI_X_DISPLAY_MODE_DBLSCAN)))
		return FALSE;
	d = divisor_for(rd, m->clock_khz);
	hsync = (udi_ubit32_t)m->hsync_end - m->hsync_start;
	hfront = (udi_ubit32_t)m->hsync_start - m->hdisplay;
	hback = (udi_ubit32_t)m->htotal - m->hsync_end;
	vsync = (udi_ubit32_t)m->vsync_end - m->vsync_start;
	vfront = (udi_ubit32_t)m->vsync_start - m->vdisplay;
	vback = (udi_ubit32_t)m->vtotal - m->vsync_end;
	if (d == 0 || hsync > MAX_HPORCH || hfront > MAX_HPORCH ||
	    hback > MAX_HPORCH || vsync > MAX_VSYNC || vfront > MAX_VPORCH ||
	    vback > MAX_VPORCH)
		return FALSE;
	t[0] = TIMING0((udi_ubit32_t)m->hdisplay, hsync, hfront, hback);
	t[1] = TIMING1((udi_ubit32_t)m->vdisplay, vsync, vfront, vback);
	t[2] = (d == 1 ? T2_BCD : T2_PCD(d - 2)) | T2_CPL((udi_ubit32_t)m->hdisplay);
	if (m->flags & UDI_X_DISPLAY_MODE_NHSYNC)
		t[2] |= T2_IHS;
	if (m->flags & UDI_X_DISPLAY_MODE_NVSYNC)
		t[2] |= T2_IVS;
	return TRUE;
}

/* The VESA modes of 60 Hz up to 1024x1024, largest first. */
#define NEG	(UDI_X_DISPLAY_MODE_NHSYNC | UDI_X_DISPLAY_MODE_NVSYNC)
#define POS	(UDI_X_DISPLAY_MODE_PHSYNC | UDI_X_DISPLAY_MODE_PVSYNC)
static const udi_x_display_mode_t vesa[MODES] = {
	{ 65000, 1024, 1048, 1184, 1344, 768, 771, 777, 806, NEG, 0, 0, 0, 0, 0 },
	{ 40000, 800, 840, 968, 1056, 600, 601, 605, 628, POS, 0, 0, 0, 0, 0 },
	{ 25175, 640, 656, 752, 800, 480, 490, 492, 525, NEG, 0, 0, 0, 0, 0 }
};

/* Those that the controller can do with its clock. */
static void
list_modes(rdata_t *rd)
{
	udi_ubit32_t t[3], line_hz, d;
	udi_x_display_mode_t *m;
	int i;

	rd->n_modes = 0;
	for (i = 0; i < MODES; i++) {
		if (!timing_for(rd, &vesa[i], t))
			continue;
		m = &rd->mode[rd->n_modes++];
		*m = vesa[i];
		/* as it will be, not as the standard has it */
		d = divisor_for(rd, m->clock_khz);
		m->clock_khz = rd->clock_khz / d;
		line_hz = m->clock_khz * 1000 / m->htotal;
		m->vrefresh_mhz = line_hz * 1000 / m->vtotal;
		if (rd->n_modes == 1)
			m->flags |= UDI_X_DISPLAY_MODE_PREFERRED;
	}
}

static udi_ubit32_t
bytes_per_pixel(rdata_t *rd, udi_ubit8_t fmt)
{
	if (fmt == UDI_X_DISPLAY_FMT_XRGB8888)
		return 4;
	/* An ordinary PL110 has 1:5:5:5 only, which the interface has not. */
	if (fmt == UDI_X_DISPLAY_FMT_RGB565 && (rd->pl111 || rd->versatile))
		return 2;
	return 0;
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
	/* The controller cannot see what is behind its pins, and the platform
	 * bus does not tell. */
	cb->type = UDI_X_DISPLAY_CONN_UNKNOWN;
	cb->status = UDI_X_DISPLAY_STATUS_UNKNOWN;
	cb->flags = rd->lit && !rd->dpms_off ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->n_modes = rd->n_modes;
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
	udi_ubit32_t i;

	cb->total = rd->n_modes;
	if (cb->connector != 0) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	for (i = cb->start; i < rd->n_modes &&
	     cb->count < UDI_X_DISPLAY_MODES_PER_CB; i++)
		cb->mode[cb->count++] = rd->mode[i];
	served(rd, UDI_OK);
}

/* ---- modeset, flip, DPMS --------------------------------------------------------------------------- */

/* A picture at this offset is inside our memory, where the DMA can start. */
static udi_boolean_t
fits(rdata_t *rd, udi_ubit32_t off, udi_ubit32_t size)
{
	return off % 8 == 0 && size <= rd->fb_size && off <= rd->fb_size - size;
}

static void
modeset_lit(rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0],
						 udi_x_display_modeset_cb_t);

	if (st == UDI_OK) {
		rd->lit = TRUE;
		rd->state_lost = FALSE;
		cb->pitch = rd->pitch;
		cb->pipe = 0;
	}
	served(rd, st);
}

static void
modeset_dark(rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0],
						 udi_x_display_modeset_cb_t);

	rd->lit = rd->dpms_off = FALSE;
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		rd->vblank_on = rd->state_lost = FALSE;
		served(rd, st);
		return;
	}
	rd->w = cb->width;
	rd->h = cb->height;
	rd->fmt = cb->format;
	rd->pitch = rd->w * bytes_per_pixel(rd, rd->fmt);
	rd->off = cb->fb_offset;
	rd->stamp = 0;
	(void)timing_for(rd, &cb->mode, rd->timing);	/* it was possible before */
	light(rd, modeset_lit);
}

static void
serve_modeset(rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	const udi_x_display_mode_t *m = &cb->mode;
	udi_ubit32_t t[3], pitch;
	udi_status_t st = UDI_OK;

	if (cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_MODESET_OFF))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!(cb->flags & UDI_X_DISPLAY_MODESET_OFF)) {
		pitch = m->hdisplay * bytes_per_pixel(rd, cb->format);
		if (pitch == 0 || cb->width != m->hdisplay ||
		    cb->height != m->vdisplay || !timing_for(rd, m, t))
			st = UDI_STAT_NOT_SUPPORTED;
		else if ((cb->pitch != 0 && cb->pitch != pitch) ||
			 !fits(rd, cb->fb_offset, pitch * m->vdisplay))
			st = UDI_STAT_INVALID_STATE;
	}
	if (st != UDI_OK)
		served(rd, st);
	else
		dark(rd, modeset_dark);
}

static void
flip_undone(rdata_t *rd, udi_status_t st)
{
	(void)st;
	served(rd, rd->failure);
}

static void
flip_latched(rdata_t *rd, udi_status_t st)
{
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flip_cb_t);

	if (st != UDI_OK) {
		rd->failure = st;
		begin(rd);
		WR(rd, R_UPBASE, rd->fb_bus + rd->off);
		run(rd, rd->regs, flip_undone);
		return;
	}
	rd->off = cb->fb_offset;
	rd->stamp = cb->stamp;
	/* The hardware has no counter. Ours runs while the client gets events. */
	cb->frame_lo = rd->vblank_on ? rd->frame_lo : 0;
	cb->frame_hi = rd->vblank_on ? rd->frame_hi : 0;
	cb->time.sec = cb->time.nsec = 0;	/* unknown */
	cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	served(rd, UDI_OK);
}

static void
serve_flip(rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	/* The hardware cannot latch before the vertical sync, so FLIP_ASYNC
	 * makes no difference. */
	if (cb->connector != 0 || (cb->flags & ~UDI_X_DISPLAY_FLIP_ASYNC)) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (!rd->lit || rd->dpms_off || !fits(rd, cb->fb_offset, rd->pitch * rd->h)) {
		served(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	begin(rd);
	WR(rd, R_UPBASE, rd->fb_bus + cb->fb_offset);
	latch(rd, flip_latched);
}

static void
dpms_dark(rdata_t *rd, udi_status_t st)
{
	rd->dpms_off = TRUE;
	served(rd, st);
}

static void
dpms_lit(rdata_t *rd, udi_status_t st)
{
	/* After a failure it is dark, and the client may try again. */
	rd->dpms_off = st != UDI_OK;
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
		else if ((cb->value != 0) == rd->dpms_off)
			served(rd, UDI_OK);
		else if (cb->value != 0)
			dark(rd, dpms_dark);
		else
			light(rd, dpms_lit);
		return;
	case UDI_X_DISPLAY_CTRL_VBLANK_ON:
	case UDI_X_DISPLAY_CTRL_VBLANK_OFF:
		if (!rd->intr_attached) {
			served(rd, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		if (cb->op == UDI_X_DISPLAY_CTRL_VBLANK_ON && !rd->lit) {
			served(rd, UDI_STAT_INVALID_STATE);
			return;
		}
		rd->vblank_on = cb->op == UDI_X_DISPLAY_CTRL_VBLANK_ON;
		if (!rd->lit || rd->dpms_off) {
			served(rd, UDI_OK);	/* light() sets the mask */
			return;
		}
		begin(rd);
		WR(rd, R_ICR, INT_VCOMP);
		set_mask(rd, wanted_interrupts(rd));
		run(rd, rd->regs, served);
		return;
	default:				/* there is no backlight either */
		served(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
}

/* ---- flush -------------------------------------------------------------------------------------------- */

static void
serve_flush(rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_ubit32_t bpp, need = 0, at = 0, n, y;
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
	bpp = bytes_per_pixel(rd, rd->fmt);
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if ((udi_ubit32_t)r->x + r->w > rd->w ||
		    (udi_ubit32_t)r->y + r->h > rd->h) {
			served(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		need += (udi_ubit32_t)r->w * r->h * bpp;
	}
	if (cb->data_buf->buf_size < need) {
		served(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		n = r->w * bpp;
		for (y = r->y; n != 0 && y < (udi_ubit32_t)r->y + r->h; y++) {
			udi_buf_read(cb->data_buf, at, n, rd->fb + rd->off +
				     y * rd->pitch + r->x * bpp);
			at += n;
		}
	}
	udi_dma_mem_barrier(rd->fb_dmah);
	served(rd, UDI_OK);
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
	case Q_FLIP:
		serve_flip(rd, UDI_MCB(gcb, udi_x_display_flip_cb_t));
		break;
	case Q_FLUSH:
		serve_flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		serve_ctrl(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
}

static void
pm_done(rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *cb = rd->pm_cb;

	rd->pm_cb = NULL;
	rd->pm_busy = FALSE;
	if (rd->pm_op == UDI_DMGMT_RESUME) {
		rd->suspended = FALSE;
		if (st != UDI_OK) {		/* the client has to set a mode */
			rd->lit = FALSE;
			rd->state_lost = TRUE;
			tell_state_lost(rd);
		}
	}
	udi_devmgmt_ack(cb, 0, st);
	kick(rd);
}

/* The memory keeps the picture. The registers may lose everything. */
static void
pm_start(rdata_t *rd)
{
	rd->pm_busy = TRUE;
	if (rd->pm_op == UDI_DMGMT_SUSPEND) {
		rd->suspended = TRUE;		/* requests wait */
		dark(rd, pm_done);
	} else if (rd->lit && !rd->dpms_off)
		light(rd, pm_done);
	else
		pm_done(rd, UDI_OK);
}

static void teardown(rdata_t *rd, udi_status_t st);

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
vblank_masked(rdata_t *rd, udi_status_t st)
{
	(void)st;
	rd->pm_busy = FALSE;
	kick(rd);
}

/* Nothing runs: start what comes next. */
static void
kick(rdata_t *rd)
{
	if (rd->serving || rd->pm_busy)
		return;
	if (rd->pm_cb != NULL) {
		pm_start(rd);
		return;
	}
	if (rd->child_unbind != NULL) {
		if (rd->imsc != 0) {
			/* The picture stays, but nobody counts its frames. */
			rd->pm_busy = TRUE;
			begin(rd);
			set_mask(rd, 0);
			WR(rd, R_ICR, INT_VCOMP);
			run(rd, rd->regs, vblank_masked);
			return;
		}
		child_unbound(rd);
	}
	if (rd->unbind != NULL && !rd->child_bound && !rd->running) {
		rd->pm_busy = TRUE;		/* the last thing it does */
		if (rd->ours)
			dark(rd, teardown);
		else
			teardown(rd, UDI_OK);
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
	ev->stamp = rd->stamp;
	udi_x_display_event_ind(ev);
}

/* A resume has failed. If the client has all the events, it hears of it when it
 * returns one. */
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
vblank(rdata_t *rd)
{
	if (!rd->vblank_on)
		return;
	if (++rd->frame_lo == 0)
		rd->frame_hi++;
	if (rd->n_events == 0 || rd->child_unbind != NULL)
		return;				/* the next one shows the gap */
	send_event(rd, UDI_X_DISPLAY_EV_VBLANK, 0, 0);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t cause = cb->intr_result;

	(void)flags;
	rd->n_intr++;
	udi_intr_event_rdy(cb);
	if (cause & INT_VCOMP)
		vblank(rd);
	if (rd->latch == L_ARMING || rd->latch == L_WAIT) {
		rd->latch_seen |= cause & (INT_LNBU | INT_MBERROR);
		if (rd->latch_seen != 0)
			latch_poke(rd);
	}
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
	cb->caps = UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP;
	if (rd->intr_attached)
		cb->caps |= UDI_X_DISPLAY_CAP_VBLANK;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888);
	if (bytes_per_pixel(rd, UDI_X_DISPLAY_FMT_RGB565) != 0)
		cb->formats |= UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;
	cb->fb_size = rd->fb_size;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = MAX_WIDTH;
	cb->max_height = MAX_HEIGHT;
	cb->pitch_align = 32;			/* 16 pixels: no gap after a line */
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

/* The screen stays as it is until the driver itself is unbound. */
static void
disp_unbind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->child_unbind = cb;
	rd->vblank_on = FALSE;
	terminate(rd);
	latch_poke(rd);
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
	udi_debug_printf("pl11x: bind failed: %s\n", why);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bind_done(rdata_t *rd)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	udi_debug_printf("pl11x: PL11%u%s, CLCDCLK %u kHz, %u modes up to %ux%u%s\n",
			 rd->pl111 ? 1U : 0U, rd->versatile ? " (Versatile)" : "",
			 (unsigned)rd->clock_khz, (unsigned)rd->n_modes,
			 (unsigned)rd->mode[0].hdisplay,
			 (unsigned)rd->mode[0].vdisplay,
			 rd->intr_attached ? "" : ", no interrupt");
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
		/* Our timer finds the new frames. */
		bind_done(rd);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bus has it now */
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
	a->preprocessing_handle = rd->intr_regs;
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
got_fb(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
       udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	rdata_t *rd = gcb->context;

	(void)gap;
	(void)must_swap;
	if (mem == NULL) {
		bind_fail(rd, "no memory for the picture", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->fb_dmah = h;
	rd->have_fb = TRUE;
	rd->fb = mem;
	if (!single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < rd->fb_size ||
	    sg->scgth_elements.el32p[0].block_busaddr % 8 != 0) {
		bind_fail(rd, "memory in pieces", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->fb_bus = sg->scgth_elements.el32p[0].block_busaddr;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
got_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t line, lines;

	rd->constraints = c;
	if (st != UDI_OK) {
		bind_fail(rd, "no suitable DMA", st);
		return;
	}
	/* Two pictures of the largest mode in 32 bits. The list starts with the
	 * mode of the greatest width and height. */
	line = rd->mode[0].hdisplay * 4UL;
	lines = rd->mode[0].vdisplay * 2UL;
	rd->fb_size = line * lines;
	udi_dma_mem_alloc(got_fb, gcb, c, UDI_DMA_OUT, (udi_ubit16_t)lines, line,
			  0);
}

static void
allocate(rdata_t *rd)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 3 }
	};

	udi_dma_constraints_attr_set(got_constraints, rd->bus_gcb, rd->constraints,
				     attrs, NELEM(attrs), 0);
}

static void
got_sys_clcd(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, "SYS_CLCD cannot be read", st);
		return;
	}
	rd->sys = VALUE(rd, 0) & ~CLCD_CONTROL;
	allocate(rd);
}

static void
quieted(rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		bind_fail(rd, "the registers cannot be used", st);
		return;
	}
	/* What the firmware shows stays until the first modeset. */
	rd->ctrl = VALUE(rd, 2);
	if (!rd->versatile) {
		allocate(rd);
		return;
	}
	begin(rd);
	RD(rd, 0);
	run(rd, rd->sys_clcd, got_sys_clcd);
}

static void
identified(rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t id = 0, cell = 0;
	int i;

	for (i = 0; i < 4; i++) {
		id |= (VALUE(rd, i) & 0xFF) << 8 * i;
		cell |= (VALUE(rd, 4 + i) & 0xFF) << 8 * i;
	}
	if (st != UDI_OK || cell != PCELLID ||
	    ((id & ID_MASK) != ID_PL110 && (id & ID_MASK) != ID_PL111)) {
		udi_debug_printf("pl11x: identification 0x%08x, 0x%08x\n",
				 (unsigned)id, (unsigned)cell);
		bind_fail(rd, "not a PL110 or PL111", UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->pl111 = (id & ID_MASK) == ID_PL111;
	/* The Versatile's PL110 does not say what it is. Its description does,
	 * by the register that only this board needs. */
	rd->versatile = !rd->pl111 && rd->sys_clcd != UDI_NULL_PIO_HANDLE;
	rd->r_ctrl = rd->pl111 || rd->versatile ? R_18 : R_1C;
	rd->r_imsc = rd->pl111 || rd->versatile ? R_1C : R_18;
	begin(rd);
	set_mask(rd, 0);
	WR(rd, R_ICR, INT_ALL);
	RD(rd, rd->r_ctrl);
	run(rd, rd->regs, quieted);
}

static void
got_script(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;
	int i;

	rd->script = mem;
	begin(rd);
	for (i = 0; i < 8; i++)
		RD(rd, R_PERIPHID0 + 4 * i);
	run(rd, rd->regs, identified);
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
	udi_mem_alloc(got_script, gcb, SCRIPT_SIZE, UDI_MEM_MOVABLE);
}

#define PIO_FLAGS	(UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER)

static void
got_pio(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (rd->regs == UDI_NULL_PIO_HANDLE) {
		rd->regs = h;
		udi_pio_map(got_pio, gcb, REGSET_LCD, 0, REGS_LEN, intr_list,
			    NELEM(intr_list), PIO_FLAGS, 0, 0);
		return;
	}
	if (rd->intr_regs == UDI_NULL_PIO_HANDLE) {
		rd->intr_regs = h;
		if (rd->n_regsets > REGSET_SYS_CLCD) {
			udi_pio_map(got_pio, gcb, REGSET_SYS_CLCD, 0, SYS_CLCD_LEN,
				    script_list, NELEM(script_list), PIO_FLAGS, 0,
				    0);
			return;
		}
	} else
		rd->sys_clcd = h;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static const char *const attr_names[] = {
	"plat_clock_frequency", "plat_reg0_size", "plat_nreg"
};

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t v = type == UDI_ATTR_UBIT32 && len == 4 ?
			 UDI_ATTR32_GET(rd->attr_value) : 0;

	switch (rd->attr) {
	case 0:
		rd->clock_khz = v / 1000;
		break;
	case 1:
		rd->regs_size = v;
		break;
	default:
		rd->n_regsets = v;
		break;
	}
	if (++rd->attr < NELEM(attr_names)) {
		udi_instance_attr_get(got_attr, gcb, attr_names[rd->attr], 0,
				      rd->attr_value, sizeof rd->attr_value);
		return;
	}
	if (rd->regs_size < REGS_LEN) {
		bind_fail(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	list_modes(rd);
	if (rd->n_modes == 0) {
		udi_debug_printf("pl11x: CLCDCLK %u kHz\n", (unsigned)rd->clock_khz);
		bind_fail(rd, "no mode for this clock", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(got_pio, gcb, REGSET_LCD, 0, REGS_LEN, script_list,
		    NELEM(script_list), PIO_FLAGS, 0, 0);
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
	rd->attr = 0;
	udi_instance_attr_get(got_attr, rd->bus_gcb, attr_names[0], 0,
			      rd->attr_value, sizeof rd->attr_value);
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
	rd->regs = rd->sys_clcd = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	rd->n_intr_cbs = 0;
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

/* The controller does not read our memory, and there is no client. */
static void
teardown(rdata_t *rd, udi_status_t st)
{
	(void)st;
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

	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	rd->intr_channel = UDI_NULL_CHANNEL;
	if (rd->have_fb)
		udi_dma_free(rd->fb_dmah);
	rd->have_fb = FALSE;
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	rd->have_constraints = FALSE;
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->sys_clcd);
	udi_pio_unmap(rd->intr_regs);
	rd->regs = rd->sys_clcd = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	if (rd->script != NULL)
		udi_mem_free(rd->script);
	rd->script = NULL;
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	rd->io_gcb = rd->timer_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("pl11x: unbound after %u interrupts, %u frames found "
			 "without\n", (unsigned)rd->n_intr, (unsigned)rd->n_polled);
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
