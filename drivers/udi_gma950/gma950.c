/*
 * drivers/udi_gma950/gma950.c -- UDI display driver (udi_x_display
 * provider) for the Intel GMA 950 display engine (945G/GM/GSE, gen3),
 * aimed at the ASUS EeePC 901: 945GSE IGD 8086:27ae, internal 1024x600
 * LVDS panel and a VGA socket.
 *
 * Minimal by design: modesetting and a linear framebuffer, nothing else.
 *   connector 0  LVDS panel, always on pipe B (as the VBIOS wires it)
 *   connector 1  VGA (analog port, ADPA), always on pipe A
 *   framebuffer  the stolen memory, seen through the aperture (BAR2) at
 *                graphics address 0..stolen size; the GTT entries that
 *                map it are checked and, if the firmware left them
 *                otherwise, rewritten 1:1 (the only GTT work done)
 *   planes       A on pipe A, B on pipe B, xRGB8888 or RGB565, linear
 *   EDID         GMBUS (pins: panel DDC 3, VGA DDC 2)
 *   panel mode   panel EDID > EDID override from the OS > VBT LFP DTD
 *                from the OS (fw_buf: option ROM / OpRegion) > the timing
 *                the firmware left on pipe B
 *   backlight    BLC_PWM_CTL duty cycle (legacy/combination mode: LBPC
 *                held at 0xff)
 *   vblank/flip  polled frame counter (no interrupts yet: the original host runs UDI
 *                drivers polled); flips latch at the next vblank
 *   hot plug     CRT hot-plug status, polled; force detect on probe
 * No 3D, no overlay, no cursor, no panel fitter (the LVDS only takes the
 * panel's own size; the firmware's fitter is turned off with pipe B),
 * no dual-channel test (code path exists).  The panel's native clock
 * reuses the firmware's own DPLL/FP (spread spectrum included).
 *
 * Sources: Intel 945 PRM Vol 3 (display registers), and the MIT-licensed
 * i915 driver (Linux 6.17 drivers/gpu/drm/i915/display): the pipe, PLL,
 * LVDS, panel power and panel fitter sequences (s_disable, s_pll_on,
 * s_enable) follow i9xx_crtc_enable/disable, i9xx_enable_pll,
 * intel_pre_enable_lvds, intel_enable/disable_lvds, i9xx_pfit_disable
 * and intel_pps_unlock_regs_wa -- see PROVENANCE.md.  Values the hardware must confirm are listed in
 * DISPLAY_STATUS.md.
 *
 * Structure: as drivers/udi_bochs_display (and udi_atl1e), registers are
 * driven by a register script interpreter in one PIO trans list.  Two
 * engines (own CB, own script memory): CTRL serves client requests in
 * order; TICK runs from a repeating timer (vblank events, flip latch,
 * hot plug).  A script WAIT hands back to the region, which resumes it
 * from a UDI timer; a POLL that runs out of loops is retried every
 * millisecond until the request's budget is spent.
 *
 * Build knob GMA950_PROBE_ONLY (first runs on new silicon): the bind
 * only reads -- config space, the firmware's pipe B / LVDS / panel
 * power state, the GTT, the page-table base -- and reports it (the
 * "gma950: ..." lines: panel source, stolen size, GTT placement).  No
 * register is written: no CRT detection cycle, no GTT rewrite, no
 * LBPC change, no GMBUS (EDID) traffic, and modeset, flip, flush and
 * control requests are refused (UDI_STAT_NOT_SUPPORTED).  The panel
 * keeps what the firmware lit, and the framebuffer stays mappable.
 *
 * GMA950_NO_TICK starts no periodic register reads (no vblank events,
 * flip latch or hot plug: probe runs only).
 * GMA950_TRACE logs the first three ticks and each request as it arrives, is served and (for
 * connectors) is answered; with the display mapper's DMAP_TRACE the two
 * show where a request stops.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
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

#include "gma950_hw.h"

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define G_META_BUS	1
#define G_META_DISP	2

#define G_OPS_DEV	1
#define G_OPS_DISP	2

#define G_CB_BUS_BIND	1
#define G_CB_GCB	2
#define G_CB_EVENT	3

#define G_MMIO_LEN	0x80000UL
#define G_NEVENT	4		/* event CBs we hold */
#define G_GTT_SAMPLES	200		/* bind: PTEs sampled (< VM_MAX_ENTRIES) */
#define G_MODESET_MS	6000		/* poll budget: PP_ON takes up to 5 s (i915) */
#define G_PIPE_OFF_MS	50		/* > one frame at 24 Hz */
#define G_TICK_MS	4		/* frame counter / hot-plug poll */
#define G_HPD_TICKS	64		/* hot-plug look every ~250 ms */
#define G_MAX_MODES	24
#define G_PITCH_ALIGN	64
#define G_BASE_ALIGN	4096

#define CONN_LVDS	0
#define CONN_VGA	1
#define N_CONN		2

/* ---- the register script interpreter ----------------------------------- */

#define VM_MEMSIZE	4096
#define VM_HDR		16		/* pc, -, poll loops, - */
#define VM_MAX_ENTRIES	((VM_MEMSIZE - VM_HDR) / 16 - 1)
#define VM_POLL_LOOPS	2000

#define OP_END		0
#define OP_W32		1
#define OP_R32		2
#define OP_POLL		3	/* until ([off] & a) == b */
#define OP_POLLNZ	4	/* until ([off] & a) != 0 */
#define OP_RMW		5	/* [off] = [off] & a | b */
#define OP_WAIT		6	/* a milliseconds, by a UDI timer */
#define OP_FILL		7	/* b dwords from off: a, a + 4096, ... */
#define OP_R8		8
#define OP_R16		9
#define OP_RMW8		10	/* 8-bit [off] = [off] & a | b */
#define OP_CP8		11	/* 8-bit [b] = [off] & a */

#define VM_DONE		0
#define VM_WAITING	1
#define VM_POLL_OUT	2

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R5	UDI_PIO_R5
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
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define NEXT(n)		ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(n)

/*
 * R7 = pc, R6 = &entry.a, R0 op, R1 offset, R2 a, R3 b, R4 data,
 * R5 poll counter.  Branch targets 8 and up.
 */
static udi_pio_trans_t vm_list[] = {
	IMM(R6, 0),
	LDM(R6, R7),				/* pc = hdr[0] */
	LABEL(8),				/* fetch */
	MOV(R6, R7),
	LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	ADDI(R6, MINUS(4)),			/* R6 = &entry.a */
	SKIPNZ(R0), BR(20),
	NEXT(21), NEXT(22), NEXT(23), NEXT(24), NEXT(25), NEXT(26),
	NEXT(27), NEXT(29), NEXT(31), NEXT(32), NEXT(33),
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(23),				/* POLL: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(28),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(28),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(24),				/* POLLNZ: ([off] & a) != 0 */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(30),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	SKIPZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(30),
	IMM(R6, 0), STM(R6, R7), ENDI(VM_POLL_OUT),
	LABEL(25),				/* RMW */
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B4, R1 }, BR(8),
	LABEL(26),				/* WAIT */
	IMM(R6, 0), STM(R6, R7), ENDI(VM_WAITING),
	LABEL(27),				/* FILL */
	SKIPNZ(R3), BR(8),
	{ UDI_PIO_OUT_IND + R2, B4, R1 },
	ADDI(R1, 4), ADDI(R2, 4096), ADDI(R3, MINUS(1)),
	BR(27),
	LABEL(29),				/* R8 */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B1, R1 }, STM(R6, R2), BR(8),
	LABEL(31),				/* R16 */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(32),				/* RMW8 */
	IMM(R4, 0), { UDI_PIO_IN_IND + R4, B1, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OR + R4, B4, R3 },
	{ UDI_PIO_OUT_IND + R4, B1, R1 }, BR(8),
	LABEL(33),				/* CP8 */
	IMM(R4, 0), { UDI_PIO_IN_IND + R4, B1, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_OUT_IND + R4, B1, R3 }, BR(8),
	LABEL(20),				/* END */
	ENDI(VM_DONE)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data --------------------------------------------------------- */

struct g_rdata;
typedef void g_done_t(struct g_rdata *rd, udi_status_t st);

typedef struct {
	udi_cb_t	*gcb;
	udi_ubit32_t	*mem;
	udi_pio_handle_t pio;
	int		busy;
	udi_ubit16_t	n;
	udi_ubit32_t	poll_ms;	/* poll retry budget, ms */
	g_done_t	*done;
} g_eng_t;

#define ENG_CTRL	0
#define ENG_TICK	1
#define ENG_N		2

#define G_QLEN		8
enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

typedef struct {
	udi_x_display_mode_t mode;	/* the pipe's current timing */
	udi_boolean_t	lit;		/* plane + pipe + port on */
	udi_boolean_t	dpms_off;
	udi_ubit8_t	fmt;
	udi_ubit32_t	pitch, base;
	udi_ubit32_t	dpll, fp;	/* programmed values */
	udi_boolean_t	vblank_on;	/* send VBLANK events */
	udi_ubit32_t	frame;		/* last frame counter seen (24 bit) */
	udi_ubit32_t	seq_lo, seq_hi;	/* 64-bit frame count (frame_lo/hi) */
	udi_boolean_t	flip_wait;	/* a flip waits for its latch */
	udi_ubit32_t	stamp;		/* the last latched flip's stamp */
	udi_ubit32_t	flip_frame;	/* frame when it was armed */
	udi_ubit32_t	flip_ms;	/* how long it has waited */
} g_pipe_t;

typedef struct g_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*active_cb;	/* bus channel event during bind */
	udi_cb_t	*bind_gcb;
	udi_buf_path_t	path;
	g_eng_t		eng[ENG_N];
	udi_pio_handle_t mmio, cfg, gtt;
	int		step;
	/* identity, memory */
	udi_ubit16_t	vendor, device, subvendor, subdevice;
	udi_ubit32_t	stolen, bsm;
	udi_ubit32_t	pgtbl;		/* PGTBL_CTL as the firmware left it */
	udi_ubit32_t	bios_src, bios_pfit;	/* PIPEBSRC, PFIT_CONTROL */
	udi_ubit32_t	bios_dpll, bios_fp;	/* the firmware's pipe B PLL */
	udi_ubit16_t	diag;		/* CTRL entry of the diag reads */
	udi_boolean_t	diag_done;	/* "lit" diagnostics logged once */
	udi_ubit32_t	dsparb;		/* the FIFO split, read at bind */
	udi_ubit32_t	gtt_stride;	/* bind: PTE sample spacing */
	udi_ubit32_t	n_pte;
	/* registers read at probe */
	udi_ubit32_t	lvds0, blc0, lbpc0;
	udi_boolean_t	bios_lvds;	/* firmware lit the panel on pipe B */
	udi_x_display_mode_t bios_mode;
	/* connectors */
	udi_ubit8_t	edid[N_CONN][UDI_X_EDID_LEN];
	udi_boolean_t	edid_ok[N_CONN];
	udi_x_display_mode_t panel;	/* the panel's native mode */
	udi_boolean_t	have_panel;
	udi_ubit8_t	panel_src;	/* 0 none 1 EDID 2 fw EDID 3 VBT 4 BIOS */
	udi_ubit16_t	panel_wmm, panel_hmm;
	udi_ubit8_t	vga_status, vga_reported;
	udi_x_display_mode_t modes[N_CONN][G_MAX_MODES];
	int		n_modes[N_CONN];
	udi_ubit16_t	wmm[N_CONN], hmm[N_CONN];
	udi_ubit32_t	epoch[N_CONN];	/* connector epochs */
	/* backlight */
	udi_ubit32_t	bl_max;		/* levels: duty = 2 * level */
	udi_ubit32_t	bl_level;
	/* pipes: 0 A (VGA), 1 B (LVDS) */
	g_pipe_t	pipe[2];
	/* client requests: q[0] is being served */
	udi_cb_t	*q[G_QLEN];
	int		qk[G_QLEN];
	int		qn;
	udi_x_display_bind_cb_t *child_bind;
	udi_x_display_bind_cb_t *child_unbind;	/* waits for event cbs */
	udi_channel_t	child_ch;
	udi_x_display_event_cb_t *ev_free[G_NEVENT];
	int		n_ev_free, n_ev_alloc;
	udi_boolean_t	hpd_pending;	/* a HOTPLUG waits for a CB */
	udi_boolean_t	ticking;
	udi_ubit32_t	ticks;
	/* request in progress */
	int		r_conn, r_pin;
	g_done_t	*edid_then;	/* after an EDID read */
	udi_cb_t	*timer_gcb;	/* the repeating tick's own CB */
	udi_ubit32_t	ms_pitch, ms_base, ms_dpll, ms_fp;
	udi_ubit8_t	ms_fmt;
	udi_x_display_mode_t ms_mode;
} g_rdata_t;

/* ---- engines ------------------------------------------------------------------ */

static void
s_begin(g_eng_t *e)
{
	e->n = 0;
}

static udi_ubit16_t
s_op(g_eng_t *e, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(e->n < VM_MAX_ENTRIES);
	w = e->mem + VM_HDR / 4 + 4 * e->n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return e->n++;
}

#define W32(e, o, v)	s_op((e), OP_W32, (o), (v), 0)
#define R32(e, o)	s_op((e), OP_R32, (o), 0, 0)
#define R16(e, o)	s_op((e), OP_R16, (o), 0, 0)
#define R8(e, o)	s_op((e), OP_R8, (o), 0, 0)
#define W8(e, o, v)	s_op((e), OP_RMW8, (o), 0, (v))
#define RMW8(e, o, a, o2) s_op((e), OP_RMW8, (o), (a), (o2))
#define CP8(e, o, a, d)	s_op((e), OP_CP8, (o), (a), (d))
#define POLL(e, o, m, x) s_op((e), OP_POLL, (o), (m), (x))
#define POLLNZ(e, o, m)	s_op((e), OP_POLLNZ, (o), (m), 0)
#define RMW(e, o, a, o2) s_op((e), OP_RMW, (o), \
			 (udi_ubit32_t)((a) & 0xFFFFFFFFUL), (o2))
#define WAIT(e, ms)	s_op((e), OP_WAIT, 0, (ms), 0)
#define FILL(e, o, v, n) s_op((e), OP_FILL, (o), (v), (n))

static udi_ubit32_t
s_val(g_eng_t *e, udi_ubit16_t i)
{
	return e->mem[VM_HDR / 4 + 4 * i + 2];
}

static g_eng_t *
eng_of(g_rdata_t *rd, udi_cb_t *gcb)
{
	return rd->eng[ENG_TICK].gcb == gcb ? &rd->eng[ENG_TICK] :
		&rd->eng[ENG_CTRL];
}

static void eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			   udi_ubit16_t result);

static void
eng_resume(udi_cb_t *gcb)
{
	g_rdata_t *rd = gcb->context;
	g_eng_t *e = eng_of(rd, gcb);

	udi_pio_trans(eng_trans_done, gcb, e->pio, 0, NULL, e->mem);
}

static void
eng_wait(g_eng_t *e, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(eng_resume, e->gcb, t);
}

static void
eng_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	       udi_ubit16_t result)
{
	g_rdata_t *rd = gcb->context;
	g_eng_t *e = eng_of(rd, gcb);
	udi_ubit32_t pc;

	(void)buf;
	if (st == UDI_OK && result == VM_WAITING) {
		pc = e->mem[0];
		eng_wait(e, e->mem[pc / 4 - 2]);	/* the WAIT's a */
		return;
	}
	if (st == UDI_OK && result == VM_POLL_OUT && e->poll_ms > 0) {
		e->poll_ms--;
		e->mem[0] -= 16;			/* re-run that poll */
		eng_wait(e, 1);
		return;
	}
	if (st == UDI_OK && result != VM_DONE)
		st = result == VM_POLL_OUT ? UDI_STAT_HW_PROBLEM :
		     UDI_STAT_NOT_UNDERSTOOD;
	e->busy = FALSE;
	e->done(rd, st);
}

/* run e's script on pio; done(rd, status), poll budget poll_ms */
static void
eng_run(g_rdata_t *rd, g_eng_t *e, udi_pio_handle_t pio,
	udi_ubit32_t poll_ms, g_done_t *done)
{
	udi_assert(!e->busy);
	(void)rd;
	s_op(e, OP_END, 0, 0, 0);
	e->mem[0] = VM_HDR;
	e->mem[1] = 0;
	e->mem[2] = VM_POLL_LOOPS;
	e->mem[3] = 0;
	e->busy = TRUE;
	e->pio = pio;
	e->poll_ms = poll_ms;
	e->done = done;
	udi_pio_trans(eng_trans_done, e->gcb, pio, 0, NULL, e->mem);
}

#define CTRL(rd)	(&(rd)->eng[ENG_CTRL])
#define TICK(rd)	(&(rd)->eng[ENG_TICK])

/* index of the failing entry, for messages */
static int
eng_pc(g_eng_t *e)
{
	return (int)((e->mem[0] - VM_HDR) / 16) - 1;
}

/* ---- PLL ---------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t n, m1, m2, p1, p2, dot;
} g_clock_t;

/*
 * Best gen3 divisors for dot (kHz): M = 5 (M1 + 2) + (M2 + 2),
 * VCO = 96 MHz * M / (N + 2), dot = VCO / (P1 * P2), within the limits
 * of gma950_hw.h and M1 > M2.  p2 is fixed by the port.  0 if none is
 * within 0.5 % (the VESA tolerance for a pixel clock).
 */
static int
pll_find(udi_ubit32_t dot, udi_ubit32_t p2, udi_ubit32_t pmin,
	 udi_ubit32_t pmax, g_clock_t *best)
{
	udi_ubit32_t n, m1, m2, p1, m, p, vco, d, err, best_err = 0xFFFFFFFFUL;

	if (dot < GMA_DOT_MIN || dot > GMA_DOT_MAX)
		return 0;
	for (m1 = GMA_M1_MIN; m1 <= GMA_M1_MAX; m1++)
		for (m2 = GMA_M2_MIN; m2 <= GMA_M2_MAX && m2 < m1; m2++) {
			m = 5 * (m1 + 2) + (m2 + 2);
			if (m < GMA_M_MIN || m > GMA_M_MAX)
				continue;
			for (n = GMA_N_MIN; n <= GMA_N_MAX; n++) {
				vco = GMA_REFCLK * m / (n + 2);
				if (vco < GMA_VCO_MIN || vco > GMA_VCO_MAX)
					continue;
				for (p1 = GMA_P1_MIN; p1 <= GMA_P1_MAX; p1++) {
					p = p1 * p2;
					if (p < pmin || p > pmax)
						continue;
					d = vco / p;
					err = d > dot ? d - dot : dot - d;
					if (err < best_err) {
						best_err = err;
						best->n = n;
						best->m1 = m1;
						best->m2 = m2;
						best->p1 = p1;
						best->p2 = p2;
						best->dot = d;
					}
				}
			}
		}
	return best_err != 0xFFFFFFFFUL && best_err * 200 <= dot;
}

/* DPLL and FP values for conn's port at dot kHz; 0 if impossible */
static int
pll_values(g_rdata_t *rd, int conn, udi_ubit32_t dot, udi_ubit32_t *dpll,
	   udi_ubit32_t *fp)
{
	g_clock_t c;
	udi_ubit32_t v = DPLL_VCO_ENABLE | DPLL_VGA_MODE_DIS |
			 PLL_REF_INPUT_DREFCLK;

	if (conn == CONN_LVDS && rd->bios_lvds &&
	    dot == rd->bios_mode.clock_khz) {
		/*
		 * The firmware's own clock for the panel: reuse its DPLL and
		 * FP as they are.  It may run the LVDS PLL from the spread-
		 * spectrum reference (the 901 does: DPLL_B bits 14:13 = 3),
		 * whose frequency (96 or 100 MHz on gen3) only the VBT says;
		 * i915 takes it from there (intel_panel_use_ssc).
		 */
		*dpll = rd->bios_dpll | DPLL_VCO_ENABLE | DPLL_VGA_MODE_DIS;
		*fp = rd->bios_fp;
		return 1;
	}
	if (conn == CONN_LVDS) {
		/* as i915 (i9xx_select_p2_div): keep the firmware's single
		 * or dual channel choice -- P2 14 single, 7 dual */
		int dual = (rd->lvds0 & LVDS_CLKB_POWER_UP) ==
			   LVDS_CLKB_POWER_UP;

		if (!pll_find(dot, dual ? 7 : 14, 7, 98, &c))
			return 0;
		v |= DPLLB_MODE_LVDS;
		if (c.p2 == 7)
			v |= 1UL << DPLL_P2_SHIFT;
	} else {
		if (!pll_find(dot, dot >= 200000UL ? 5 : 10, 5, 80, &c))
			return 0;
		v |= DPLLB_MODE_DAC_SERIAL;
		if (c.p2 == 5)
			v |= 1UL << DPLL_P2_SHIFT;
	}
	v |= (1UL << (c.p1 - 1)) << DPLL_P1_SHIFT;
	*dpll = v;
	*fp = (c.n << FP_N_SHIFT) | (c.m1 << FP_M1_SHIFT) | c.m2;
	return 1;
}

/* ---- VBT (fw_buf) ------------------------------------------------------------- */

static udi_ubit32_t
le16(const udi_ubit8_t *p)
{
	return p[0] | ((udi_ubit32_t)p[1] << 8);
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return le16(p) | (le16(p + 2) << 16);
}

/* find BDB block id in the BDB at b (len bytes); data, size or NULL */
static const udi_ubit8_t *
vbt_block(const udi_ubit8_t *b, udi_ubit32_t len, udi_ubit8_t id,
	  udi_ubit32_t *size)
{
	udi_ubit32_t off, hs, bs, sz;

	if (len < 22)
		return NULL;
	hs = le16(b + 18);
	bs = le16(b + 20);
	if (bs > len)
		bs = len;
	for (off = hs; off + 3 <= bs; off += 3 + sz) {
		sz = le16(b + off + 1);
		if (off + 3 + sz > bs)
			return NULL;
		if (b[off] == id) {
			*size = sz;
			return b + off + 3;
		}
	}
	return NULL;
}

/*
 * The LFP (panel) mode from a Video BIOS Table: "$VBT" header, BDB at
 * its bdb_offset; block 40 (LVDS options) names the panel type, block 41
 * (LFP data pointers) gives, per panel type, the BDB offset of the
 * panel's 18-byte DTD (the DVO timing, EDID DTD layout) inside block 42.
 */
static int
vbt_panel(const udi_ubit8_t *v, udi_ubit32_t len, udi_x_display_mode_t *m,
	  udi_ubit16_t *wmm, udi_ubit16_t *hmm)
{
	static const char vsig[4] = { '$', 'V', 'B', 'T' };
	static const char bsig[16] = { 'B', 'I', 'O', 'S', '_', 'D', 'A',
				       'T', 'A', '_', 'B', 'L', 'O', 'C',
				       'K', ' ' };
	const udi_ubit8_t *b, *opt, *ptrs, *data;
	udi_ubit32_t bo, blen, sz, psz, dsz, type, n, entry, dtd;
	int i;

	if (len < 32)
		return 0;
	for (i = 0; i < 4; i++)
		if (v[i] != (udi_ubit8_t)vsig[i])
			return 0;
	bo = le32(v + 28);
	if (bo >= len || len - bo < 22)
		return 0;
	b = v + bo;
	blen = len - bo;
	for (i = 0; i < 16; i++)
		if (b[i] != (udi_ubit8_t)bsig[i])
			return 0;
	opt = vbt_block(b, blen, 40, &sz);
	ptrs = vbt_block(b, blen, 41, &psz);
	data = vbt_block(b, blen, 42, &dsz);
	if (opt == NULL || sz < 1 || ptrs == NULL || psz < 1 || data == NULL)
		return 0;
	type = opt[0];
	n = ptrs[0];
	entry = 1 + 9 * type;		/* fp, dvo, pnp: {u16 offset, u8 size} */
	if (type >= 16 || type >= n || entry + 9 > psz)
		return 0;
	dtd = le16(ptrs + entry + 3);	/* the DVO timing's BDB offset */
	if (ptrs[entry + 5] < 18 || dtd < (udi_ubit32_t)(data - b) ||
	    dtd + 18 > (udi_ubit32_t)(data - b) + dsz)
		return 0;
	*wmm = *hmm = 0;
	return udi_x_edid_dtd(b + dtd, m, wmm, hmm);
}

/* ---- modes -------------------------------------------------------------------- */

static int
mode_ok(g_rdata_t *rd, int conn, const udi_x_display_mode_t *m)
{
	udi_ubit32_t d, f;

	if (!udi_x_mode_sane(m) || m->hdisplay > 2048 || m->vdisplay > 2048 ||
	    m->htotal > 4096 || m->vtotal > 4096)
		return 0;
	return pll_values(rd, conn, m->clock_khz, &d, &f);
}

static void
build_modes(g_rdata_t *rd, int conn)
{
	udi_x_display_mode_t tmp[G_MAX_MODES];
	int i, n = 0;

	rd->n_modes[conn] = 0;
	rd->wmm[conn] = rd->hmm[conn] = 0;
	if (conn == CONN_LVDS) {
		if (rd->have_panel) {
			rd->modes[conn][0] = rd->panel;
			rd->modes[conn][0].flags |=
				UDI_X_DISPLAY_MODE_PREFERRED |
				UDI_X_DISPLAY_MODE_NATIVE;
			rd->n_modes[conn] = 1;
			rd->wmm[conn] = rd->panel_wmm;
			rd->hmm[conn] = rd->panel_hmm;
		}
		return;
	}
	if (rd->vga_status != UDI_X_DISPLAY_CONNECTED)
		return;
	if (rd->edid_ok[conn])
		n = udi_x_edid_modes(rd->edid[conn], tmp, G_MAX_MODES,
				     &rd->wmm[conn], &rd->hmm[conn]);
	for (i = 0; i < n; i++)
		if (mode_ok(rd, conn, &tmp[i]))
			rd->n_modes[conn] = udi_x_mode_add(rd->modes[conn],
							   rd->n_modes[conn],
							   G_MAX_MODES,
							   &tmp[i]);
	if (rd->n_modes[conn] == 0)	/* no EDID: the safe DMT modes */
		for (i = 0; i < UDI_X_DMT_N; i++)
			if (udi_x_dmt[i].hdisplay <= 1280 &&
			    mode_ok(rd, conn, &udi_x_dmt[i]))
				rd->n_modes[conn] =
					udi_x_mode_add(rd->modes[conn],
						       rd->n_modes[conn],
						       G_MAX_MODES,
						       &udi_x_dmt[i]);
}

/* the timing a pipe's registers hold (read back: 7 values from i) */
static void
mode_from_regs(g_eng_t *e, udi_ubit16_t i, udi_x_display_mode_t *m)
{
	udi_ubit32_t ht = s_val(e, i), hs = s_val(e, (udi_ubit16_t)(i + 2));
	udi_ubit32_t vt = s_val(e, (udi_ubit16_t)(i + 3));
	udi_ubit32_t vs = s_val(e, (udi_ubit16_t)(i + 5));

	m->hdisplay = (udi_ubit16_t)((ht & 0xFFF) + 1);
	m->htotal = (udi_ubit16_t)(((ht >> 16) & 0x1FFF) + 1);
	m->hsync_start = (udi_ubit16_t)((hs & 0x1FFF) + 1);
	m->hsync_end = (udi_ubit16_t)(((hs >> 16) & 0x1FFF) + 1);
	m->vdisplay = (udi_ubit16_t)((vt & 0xFFF) + 1);
	m->vtotal = (udi_ubit16_t)(((vt >> 16) & 0x1FFF) + 1);
	m->vsync_start = (udi_ubit16_t)((vs & 0x1FFF) + 1);
	m->vsync_end = (udi_ubit16_t)(((vs >> 16) & 0x1FFF) + 1);
}

/* dot clock (kHz) of programmed DPLL/FP values; 0 if not decodable */
static udi_ubit32_t
pll_dot(udi_ubit32_t dpll, udi_ubit32_t fp, int lvds)
{
	udi_ubit32_t n = (fp >> FP_N_SHIFT) & 0x3F, m1 = (fp >> 8) & 0x3F;
	udi_ubit32_t m2 = fp & 0x3F, p1f = (dpll >> DPLL_P1_SHIFT) & 0xFF;
	udi_ubit32_t p1 = 0, p2, m;

	while (p1f != 0 && !(p1f & 1)) {
		p1f >>= 1;
		p1++;
	}
	if (p1f != 1)
		return 0;
	p1++;
	if (lvds)
		p2 = (dpll >> DPLL_P2_SHIFT) & 1 ? 7 : 14;
	else
		p2 = (dpll >> DPLL_P2_SHIFT) & 1 ? 5 : 10;
	m = 5 * (m1 + 2) + (m2 + 2);
	return GMA_REFCLK * m / (n + 2) / (p1 * p2);
}

/* choose the panel's native mode from what we know (see top) */
static void
panel_resolve(g_rdata_t *rd, const udi_ubit8_t *fw, udi_ubit32_t fw_len,
	      udi_ubit8_t fw_kind)
{
	udi_x_display_mode_t tmp[4];
	udi_ubit16_t w, h;

	rd->have_panel = FALSE;
	rd->panel_src = 0;
	if (rd->edid_ok[CONN_LVDS] &&
	    udi_x_edid_modes(rd->edid[CONN_LVDS], tmp, 4, &w, &h) > 0 &&
	    (tmp[0].flags & UDI_X_DISPLAY_MODE_PREFERRED)) {
		rd->panel = tmp[0];
		rd->panel_src = 1;
	} else if (fw_kind == UDI_X_DISPLAY_FW_EDID && fw_len >= 128 &&
		   udi_x_edid_valid(fw) &&
		   udi_x_edid_modes(fw, tmp, 4, &w, &h) > 0 &&
		   (tmp[0].flags & UDI_X_DISPLAY_MODE_PREFERRED)) {
		rd->panel = tmp[0];
		rd->panel_src = 2;
	} else if (fw_kind == UDI_X_DISPLAY_FW_INTEL_VBT &&
		   vbt_panel(fw, fw_len, &tmp[0], &w, &h)) {
		rd->panel = tmp[0];
		rd->panel_src = 3;
	} else if (rd->bios_lvds && udi_x_mode_sane(&rd->bios_mode)) {
		rd->panel = rd->bios_mode;
		w = h = 0;
		rd->panel_src = 4;
	} else
		return;
	rd->panel.flags &= ~(UDI_X_DISPLAY_MODE_PREFERRED |
			     UDI_X_DISPLAY_MODE_NATIVE);
	rd->panel.vrefresh_mhz = udi_x_mode_vrefresh_mhz(&rd->panel);
	rd->panel_wmm = w;
	rd->panel_hmm = h;
	rd->have_panel = mode_ok(rd, CONN_LVDS, &rd->panel);
	if (!rd->have_panel)
		udi_debug_printf("gma950: panel mode %ux%u %u kHz (source %d) "
				 "not drivable\n",
				 (unsigned)rd->panel.hdisplay,
				 (unsigned)rd->panel.vdisplay,
				 (unsigned)rd->panel.clock_khz,
				 (int)rd->panel_src);
}

/* ---- request queue ------------------------------------------------------------- */

static void q_serve(g_rdata_t *rd);

/* answer a request of kind with st without serving it */
static void
q_refuse(udi_cb_t *gcb, int kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;

	switch (kind) {
	case Q_CONN:
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
		udi_x_display_connector_ack(UDI_MCB(gcb,
					    udi_x_display_conn_cb_t), st);
		break;
	case Q_MODES:
		UDI_MCB(gcb, udi_x_display_modes_cb_t)->count = 0;
		udi_x_display_modes_ack(UDI_MCB(gcb,
					udi_x_display_modes_cb_t), st);
		break;
	case Q_MODESET:
		udi_x_display_modeset_ack(UDI_MCB(gcb,
					  udi_x_display_modeset_cb_t), st);
		break;
	case Q_FLIP:
		udi_x_display_flip_ack(UDI_MCB(gcb, udi_x_display_flip_cb_t),
				       st);
		break;
	case Q_FLUSH:
		f = UDI_MCB(gcb, udi_x_display_flush_cb_t);
		if (f->data_buf != NULL)
			udi_buf_free(f->data_buf);
		f->data_buf = NULL;
		udi_x_display_flush_ack(f, st);
		break;
	default:
		udi_x_display_ctrl_ack(UDI_MCB(gcb, udi_x_display_ctrl_cb_t),
				       st);
		break;
	}
}

static void
q_put(g_rdata_t *rd, udi_cb_t *gcb, int kind)
{
#ifdef GMA950_TRACE
	udi_debug_printf("gma950: request %d in (queue %d, ctrl %s)\n", kind,
			 rd->qn, CTRL(rd)->busy ? "busy" : "idle");
#endif
	if (rd->child_unbind != NULL) {	/* after unbind_req */
		q_refuse(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == G_QLEN) {
		/* more than max_req (G_QLEN): BUSY (META_CATALOGUE 1.3) */
		udi_debug_printf("gma950: request queue full\n");
		q_refuse(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->qk[rd->qn] = kind;
	rd->q[rd->qn++] = gcb;
	if (rd->qn == 1 && !CTRL(rd)->busy)
		q_serve(rd);
}

static void child_unbind_try(g_rdata_t *rd);

/* unbinding: answer q[from..] TERMINATED without serving (META_CATALOGUE 1.5) */
static void
q_terminate(g_rdata_t *rd, int from)
{
	while (rd->qn > from) {
		udi_cb_t *gcb = rd->q[--rd->qn];

		rd->q[rd->qn] = NULL;
		q_refuse(gcb, rd->qk[rd->qn], UDI_STAT_TERMINATED);
	}
}

static void
q_next(g_rdata_t *rd)
{
	int i;

	for (i = 1; i < rd->qn; i++) {
		rd->q[i - 1] = rd->q[i];
		rd->qk[i - 1] = rd->qk[i];
	}
	rd->q[--rd->qn] = NULL;
	if (rd->child_unbind != NULL) {	/* serve nothing more */
		q_terminate(rd, 0);
		child_unbind_try(rd);
		return;
	}
	if (rd->qn > 0 && !CTRL(rd)->busy)
		q_serve(rd);
}

/* ---- GMBUS EDID ---------------------------------------------------------------- */

static void edid_done1(g_rdata_t *rd, udi_status_t st);
static void edid_done2(g_rdata_t *rd, udi_status_t st);
static void edid_finish(g_rdata_t *rd, udi_status_t st);

/*
 * Read 128 EDID bytes from DDC pin pair rd->r_pin into
 * rd->edid[rd->r_conn]: an indexed read (offset 0) of 128 bytes, the
 * data register drained each time HW_RDY sets, then a STOP cycle.  A
 * NAK (no monitor, no DDC) ends it with edid_ok FALSE.  Then calls
 * then(rd, UDI_OK).
 */
static void
edid_start(g_rdata_t *rd, int conn, g_done_t *then)
{
	g_eng_t *e = CTRL(rd);

	rd->r_conn = conn;
	rd->r_pin = conn == CONN_LVDS ? GMBUS_PIN_PANEL : GMBUS_PIN_VGADDC;
	rd->edid_ok[conn] = FALSE;
	rd->edid_then = then;
	s_begin(e);
	W32(e, GMBUS0, (udi_ubit32_t)rd->r_pin);
	W32(e, GMBUS1, GMBUS_SW_RDY | GMBUS_CYCLE_INDEX | GMBUS_CYCLE_WAIT |
	    ((udi_ubit32_t)UDI_X_EDID_LEN << GMBUS_COUNT_SHIFT) |
	    (0UL << GMBUS_INDEX_SHIFT) | (DDC_ADDR << 1) | GMBUS_SLAVE_READ);
	POLLNZ(e, GMBUS2, GMBUS_HW_RDY | GMBUS_SATOER);
	R32(e, GMBUS2);				/* entry 3 */
	eng_run(rd, e, rd->mmio, 50, edid_done1);
}

static void
edid_stop(g_rdata_t *rd, g_done_t *done)
{
	g_eng_t *e = CTRL(rd);

	s_begin(e);
	W32(e, GMBUS1, GMBUS_SW_RDY | GMBUS_CYCLE_STOP);
	POLL(e, GMBUS2, GMBUS_ACTIVE, 0);
	W32(e, GMBUS1, GMBUS_SW_CLR_INT);	/* clears a NAK */
	W32(e, GMBUS1, 0);
	W32(e, GMBUS0, 0);
	eng_run(rd, e, rd->mmio, 50, done);
}

static void
edid_done1(g_rdata_t *rd, udi_status_t st)
{
	g_eng_t *e = CTRL(rd);
	int i;

	if (st != UDI_OK || (s_val(e, 3) & GMBUS_SATOER)) {
		edid_stop(rd, edid_finish);	/* no slave */
		return;
	}
	s_begin(e);
	R32(e, GMBUS3);				/* bytes 0..3 */
	for (i = 1; i < UDI_X_EDID_LEN / 4; i++) {
		POLLNZ(e, GMBUS2, GMBUS_HW_RDY | GMBUS_SATOER);
		R32(e, GMBUS3);			/* entry 2i */
	}
	POLLNZ(e, GMBUS2, GMBUS_HW_WAIT_PHASE | GMBUS_SATOER);
	eng_run(rd, e, rd->mmio, 50, edid_done2);
}

static void
edid_done2(g_rdata_t *rd, udi_status_t st)
{
	g_eng_t *e = CTRL(rd);
	udi_ubit8_t *d = rd->edid[rd->r_conn];
	udi_ubit32_t w;
	int i;

	if (st == UDI_OK) {
		for (i = 0; i < UDI_X_EDID_LEN / 4; i++) {
			w = s_val(e, (udi_ubit16_t)(i == 0 ? 0 : 2 * i));
			d[4 * i] = (udi_ubit8_t)w;
			d[4 * i + 1] = (udi_ubit8_t)(w >> 8);
			d[4 * i + 2] = (udi_ubit8_t)(w >> 16);
			d[4 * i + 3] = (udi_ubit8_t)(w >> 24);
		}
		rd->edid_ok[rd->r_conn] = udi_x_edid_valid(d);
		if (!rd->edid_ok[rd->r_conn])
			udi_debug_printf("gma950: connector %d: EDID "
					 "invalid\n", rd->r_conn);
	}
	edid_stop(rd, edid_finish);
}

static void
edid_finish(g_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("gma950: GMBUS did not go idle\n");
	rd->edid_then(rd, UDI_OK);
}

/* ---- events (provider -> client) ------------------------------------------------ */

/* pp: the pipe a VBLANK is about (NULL for other events) */
static void
ev_send(g_rdata_t *rd, udi_ubit8_t kind, udi_ubit8_t conn, udi_ubit8_t status,
	const g_pipe_t *pp)
{
	udi_x_display_event_cb_t *cb;

	if (rd->n_ev_free == 0 || rd->child_bind == NULL ||
	    rd->child_unbind != NULL)
		return;
	cb = rd->ev_free[--rd->n_ev_free];
	cb->kind = kind;
	cb->connector = conn;
	cb->status = status;
	cb->frame_lo = pp != NULL ? pp->seq_lo : 0;
	cb->frame_hi = pp != NULL ? pp->seq_hi : 0;
	/* noticed by the tick's poll; no env clock yet ({0, 0}) */
	cb->time.sec = cb->time.nsec = 0;
	cb->time_flags = pp != NULL ? UDI_X_DISPLAY_TIME_ESTIMATED : 0;
	cb->stamp = pp != NULL ? pp->stamp : 0;
	cb->flags = 0;
	cb->reserved[0] = cb->reserved[1] = cb->reserved[2] = 0;
	udi_x_display_event_ind(cb);
}

static void
hpd_report(g_rdata_t *rd)
{
	if (rd->vga_reported == rd->vga_status || rd->child_bind == NULL)
		return;
	if (rd->n_ev_free == 0) {
		rd->hpd_pending = TRUE;	/* when a CB comes back */
		return;
	}
	rd->hpd_pending = FALSE;
	rd->vga_reported = rd->vga_status;
	rd->epoch[CONN_VGA]++;		/* a monitor may have been swapped */
	ev_send(rd, UDI_X_DISPLAY_EV_HOTPLUG, CONN_VGA, rd->vga_status, NULL);
}

static void
g_event_res(udi_x_display_event_cb_t *cb)
{
	g_rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->child_unbind != NULL) {	/* unbinding: wait for all */
		udi_cb_free(UDI_GCB(cb));
		rd->n_ev_alloc--;
		child_unbind_try(rd);
		return;
	}
	rd->ev_free[rd->n_ev_free++] = cb;
	if (rd->hpd_pending)
		hpd_report(rd);
}

/* ---- tick: frame counters, flip latch, vblank events, hot plug ---------------- */

static udi_ubit32_t
frame_of(udi_ubit32_t high, udi_ubit32_t pixel)
{
	return ((high & 0xFFFF) << 8) | (pixel >> 24);
}

static void flip_latched(g_rdata_t *rd, int p, udi_status_t st);

/* the hardware's 24-bit frame counter moved to f: extend to 64 bits */
static void
frame_adv(g_pipe_t *pp, udi_ubit32_t f)
{
	udi_ubit32_t d = (f - pp->frame) & 0xFFFFFFUL;

	pp->seq_lo += d;
	if (pp->seq_lo < d)
		pp->seq_hi++;
	pp->frame = f;
}

static void
tick_done(g_rdata_t *rd, udi_status_t st)
{
	g_eng_t *e = TICK(rd);
	udi_ubit32_t f, s;
	int p;

#ifdef GMA950_TRACE
	if (rd->ticks <= 3)
		udi_debug_printf("gma950: tick %u done, status %d\n",
				 (unsigned)rd->ticks, (int)st);
#endif
	if (st != UDI_OK)
		return;
	for (p = 0; p < 2; p++) {
		g_pipe_t *pp = &rd->pipe[p];

		if (!pp->lit)
			continue;
		f = frame_of(s_val(e, (udi_ubit16_t)(2 * p)),
			     s_val(e, (udi_ubit16_t)(2 * p + 1)));
		if (f == pp->frame) {
			if (pp->flip_wait) {
				pp->flip_ms += G_TICK_MS;
				if (pp->flip_ms > 200)	/* pipe stuck */
					flip_latched(rd, p,
						     UDI_STAT_HW_PROBLEM);
			}
			continue;
		}
		frame_adv(pp, f);
		if (pp->flip_wait)
			flip_latched(rd, p, UDI_OK);
		if (pp->vblank_on)
			ev_send(rd, UDI_X_DISPLAY_EV_VBLANK,
				p == 1 ? CONN_LVDS : CONN_VGA, 0, pp);
	}
	if (e->n > 5) {			/* the hot-plug look ran */
		s = s_val(e, 4);
		s = (s >> CRT_HOTPLUG_MONITOR_SHIFT) & 3;
		rd->vga_status = s != 0 ? UDI_X_DISPLAY_CONNECTED :
				 UDI_X_DISPLAY_DISCONNECTED;
		hpd_report(rd);
	}
}

static void
g_tick(void *context, udi_ubit32_t nmissed)
{
	g_rdata_t *rd = context;
	g_eng_t *e = TICK(rd);
	int p;

	(void)nmissed;
	if (e->busy || rd->mmio == UDI_NULL_PIO_HANDLE)
		return;
	rd->ticks++;
#ifdef GMA950_NO_TICK
	return;		/* first runs on silicon: no periodic register reads */
#endif
#ifdef GMA950_TRACE
	if (rd->ticks <= 3)
		udi_debug_printf("gma950: tick %u (pipes lit %d %d)\n",
				 (unsigned)rd->ticks, (int)rd->pipe[0].lit,
				 (int)rd->pipe[1].lit);
#endif
	s_begin(e);
	/*
	 * Only a lit pipe's frame counter: a pipe whose DPLL is off has no
	 * clock, and reading its registers then is not something to do on
	 * hardware we have not tried (the unlit slots read as 0 here, and
	 * tick_done skips unlit pipes anyway).
	 */
	for (p = 0; p < 2; p++) {
		if (rd->pipe[p].lit) {
			R32(e, PIPEAFRAMEHIGH + p * PIPE_STRIDE);
			R32(e, PIPEAFRAMEPIXEL + p * PIPE_STRIDE);
		} else {
			R32(e, PORT_HOTPLUG_EN);	/* keeps the indices */
			R32(e, PORT_HOTPLUG_EN);
		}
	}
	if (rd->ticks % G_HPD_TICKS == 0) {
		R32(e, PORT_HOTPLUG_STAT);		/* 4 */
#ifndef GMA950_PROBE_ONLY
		W32(e, PORT_HOTPLUG_STAT, CRT_HOTPLUG_INT_STATUS);
#endif
	}
	eng_run(rd, e, rd->mmio, 0, tick_done);
}

static void
tick_start(g_rdata_t *rd)
{
	udi_time_t t;

	if (rd->ticking || rd->child_unbind != NULL)
		return;
	rd->ticking = TRUE;
	t.seconds = 0;
	t.nanoseconds = G_TICK_MS * 1000000UL;
	udi_timer_start_repeating(g_tick, rd->timer_gcb, t);
}

static void
tick_stop(g_rdata_t *rd)
{
	if (!rd->ticking)
		return;
	rd->ticking = FALSE;
	udi_timer_cancel(rd->timer_gcb);
}

/* ---- connector and modes ------------------------------------------------------- */

static void
conn_answer(g_rdata_t *rd, udi_status_t st)
{
	udi_x_display_conn_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_conn_cb_t);

#ifdef GMA950_TRACE
	udi_debug_printf("gma950: connector %d answered, status %d\n",
			 (int)cb->connector, (int)st);
#endif
	udi_x_display_connector_ack(cb, st);
	q_next(rd);
}

static void
conn_buf_got(udi_cb_t *gcb, udi_buf_t *buf)
{
	g_rdata_t *rd = gcb->context;

	UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = buf;
	conn_answer(rd, UDI_OK);
}

static void
conn_fill(g_rdata_t *rd, udi_status_t st)
{
	udi_x_display_conn_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_conn_cb_t);
	int c = cb->connector;

	(void)st;
	build_modes(rd, c);
	cb->type = c == CONN_LVDS ? UDI_X_DISPLAY_CONN_LVDS :
		   UDI_X_DISPLAY_CONN_VGA;
	if (c == CONN_LVDS)
		cb->status = rd->have_panel ? UDI_X_DISPLAY_CONNECTED :
			     UDI_X_DISPLAY_STATUS_UNKNOWN;
	else {
		cb->status = rd->vga_status;
		rd->vga_reported = rd->vga_status;	/* the client knows */
		rd->hpd_pending = FALSE;
	}
	cb->flags = (udi_ubit8_t)((c == CONN_LVDS ? UDI_X_DISPLAY_CONN_INTERNAL
				   : UDI_X_DISPLAY_CONN_HPD) |
				  (rd->pipe[c == CONN_LVDS ? 1 : 0].lit ?
				   UDI_X_DISPLAY_CONN_ACTIVE : 0));
	cb->pipe_mask = c == CONN_LVDS ? 2 : 1;
	cb->width_mm = rd->wmm[c];
	cb->height_mm = rd->hmm[c];
	cb->n_modes = (udi_ubit16_t)rd->n_modes[c];
	cb->backlight_max = c == CONN_LVDS ? (udi_ubit16_t)rd->bl_max : 0;
	cb->backlight = c == CONN_LVDS ? (udi_ubit16_t)rd->bl_level : 0;
	cb->epoch = rd->epoch[c];
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = c == CONN_LVDS ? UDI_X_DISPLAY_SUBPIXEL_HRGB :
		       UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = c == CONN_LVDS ? UDI_X_DISPLAY_ORIENT_NORMAL :
			  UDI_X_DISPLAY_ORIENT_UNKNOWN;
	cb->edid_buf = NULL;
	if (rd->edid_ok[c]) {
		UDI_BUF_ALLOC(conn_buf_got, UDI_GCB(cb), rd->edid[c],
			      UDI_X_EDID_LEN, rd->path);
		return;
	}
	conn_answer(rd, UDI_OK);
}

static void vga_ddc_done(g_rdata_t *rd, udi_status_t st);

static void
vga_detect_done(g_rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t s;

	if (st == UDI_OK) {
		s = (s_val(CTRL(rd), 2) >> CRT_HOTPLUG_MONITOR_SHIFT) & 3;
		rd->vga_status = s != 0 ? UDI_X_DISPLAY_CONNECTED :
				 UDI_X_DISPLAY_DISCONNECTED;
	} else
		rd->vga_status = UDI_X_DISPLAY_STATUS_UNKNOWN;
	edid_start(rd, CONN_VGA, vga_ddc_done);
}

static void
vga_ddc_done(g_rdata_t *rd, udi_status_t st)
{
	/* a monitor that answers DDC is there, whatever load detection
	 * said (and the other way round for a monitor without DDC) */
	if (rd->edid_ok[CONN_VGA])
		rd->vga_status = UDI_X_DISPLAY_CONNECTED;
	conn_fill(rd, st);
}

static void
serve_connector(g_rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	g_eng_t *e = CTRL(rd);

	cb->edid_buf = NULL;
	if (cb->connector >= N_CONN) {
		conn_answer(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->connector == CONN_LVDS) {
		/* the panel does not change: probed at bind */
		conn_fill(rd, UDI_OK);
		return;
	}
	/* VGA: force a CRT detection cycle, then DDC */
	s_begin(e);
	RMW(e, PORT_HOTPLUG_EN, ~0UL, CRT_HOTPLUG_FORCE_DETECT);
	POLL(e, PORT_HOTPLUG_EN, CRT_HOTPLUG_FORCE_DETECT, 0);
	R32(e, PORT_HOTPLUG_STAT);		/* 2 */
	eng_run(rd, e, rd->mmio, 200, vga_detect_done);
}

static void
serve_modes(g_rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	int i, c = cb->connector;

	cb->count = 0;
	cb->total = 0;
	if (c >= N_CONN) {
		udi_x_display_modes_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		q_next(rd);
		return;
	}
	cb->total = (udi_ubit16_t)rd->n_modes[c];
	for (i = cb->start; i < rd->n_modes[c] &&
	     cb->count < UDI_X_DISPLAY_MODES_PER_CB; i++)
		cb->mode[cb->count++] = rd->modes[c][i];
#ifdef GMA950_TRACE
	udi_debug_printf("gma950: modes %d from %d: %d of %d, acking\n", c,
			 (int)cb->start, (int)cb->count, (int)cb->total);
#endif
	udi_x_display_modes_ack(cb, UDI_OK);
#ifdef GMA950_TRACE
	udi_debug_printf("gma950: modes acked\n");
#endif
	q_next(rd);
}

/* ---- modeset ------------------------------------------------------------------- */

static udi_ubit32_t
fmt_bpp(udi_ubit8_t fmt)
{
	return fmt == UDI_X_DISPLAY_FMT_XRGB8888 ? 32 :
	       fmt == UDI_X_DISPLAY_FMT_RGB565 ? 16 : 0;
}

/*
 * FIFO watermarks, as i915's i9xx_update_wm (i9xx_wm.c) for the 945GM:
 * per plane, the FIFO entries a 5 us memory latency needs at the pipe's
 * pixel rate (intel_calculate_wm: method 1, 64-byte cachelines, guard
 * 2), the watermark the rest of the plane's FIFO share (DSPARB), at
 * most 0x3f and never below 8 ("the burst size"); an idle plane gets
 * its share less the guard.  Requests of 8 cachelines (burst field 1),
 * overlay watermark 2.  Self-refresh is left as the firmware set it.
 * Pipe p is about to run rd->ms_mode in rd->ms_fmt; the other plane
 * keeps what it runs.
 */
static void
s_watermarks(g_rdata_t *rd, g_eng_t *e, int p)
{
	udi_ubit32_t a = rd->dsparb & 0x7F;
	udi_ubit32_t fifo[2], wm[2];
	int q;

	fifo[0] = a;
	fifo[1] = ((rd->dsparb >> 7) & 0x7F) - a;
	for (q = 0; q < 2; q++) {
		const udi_x_display_mode_t *m = q == p ? &rd->ms_mode :
			&rd->pipe[q].mode;
		udi_ubit32_t Bpp = fmt_bpp(q == p ? rd->ms_fmt :
					   rd->pipe[q].fmt) / 8;
		udi_ubit32_t ent;
		long w;

		if (q != p && !rd->pipe[q].lit) {
			w = (long)fifo[q] - 2;
			wm[q] = w > 0x3F ? 0x3F : w < 1 ? 1 : (udi_ubit32_t)w;
			continue;
		}
		/* method 1: kHz * Bpp * 50 (5 us in 0.1 us) / 10000 */
		ent = (m->clock_khz * Bpp * 50UL + 9999) / 10000;
		ent = (ent + 63) / 64 + 2;
		w = (long)fifo[q] - (long)ent;
		if (w > 0x3F)
			w = 0x3F;
		if (w <= 0)
			w = 1;
		if (w <= 8)
			w = 8;
		wm[q] = (udi_ubit32_t)w;
	}
	W32(e, FW_BLC, (wm[1] << 16) | wm[0] | (1UL << 24) | (1UL << 8));
	W32(e, FW_BLC2, 2 | (1UL << 8));
}

/*
 * The VGA plane off, as i915's intel_vga_disable: the VGA screen off
 * first (sequencer SR01 bit 5, "screen off"), 300 us, then VGACNTRL
 * disable and a posting read.  i915 goes through the I/O ports; the
 * 945 also maps the VGA registers into MMADR at their I/O addresses.
 * Harmless when the plane is already off.
 *
 * Then VGA memory off: the MSR's RAM-enable bit cleared, as earlier
 * i915 did after the plane (i915_disable_vga_mem: MSR read at 0x3cc,
 * written at 0x3c2).  The legacy window (0xA0000-0xBFFFF) decodes to
 * the start of stolen memory, where our framebuffer lives: on the 901
 * the kernel's 0xB8000 boot-log mirror wrote odd/even text-mode bytes
 * into the panel's top rows.  With RAM disabled those writes are
 * dropped.  (Today's i915 turns the decode off at the bridge, GMCH
 * control, on the VGA arbiter's request: not ours to touch.)
 */
static void
s_vga_off(g_eng_t *e)
{
	W8(e, VGA_SEQ_I, 0x01);
	RMW8(e, VGA_SEQ_D, 0xFF, VGA_SR01_SCREEN_OFF);
	WAIT(e, 1);
	W32(e, VGACNTRL, VGA_DISP_DISABLE);
	R32(e, VGACNTRL);			/* posting read */
	CP8(e, VGA_MSR_READ, ~VGA_MSR_MEM_EN & 0xFF, VGA_MSR_WRITE);
}

/*
 * The display state that can put something other than plane B's
 * framebuffer on the panel (cursors, plane A, the VGA plane, the
 * overlay) or starve plane B (FIFO split, watermarks, underrun):
 * read for the logs, 11 entries; diag_log prints them.
 */
static udi_ubit16_t
diag_reads(g_eng_t *e)
{
	udi_ubit16_t i = R32(e, CURACNTR);

	R32(e, CURBCNTR);
	R32(e, DSPACNTR);
	R32(e, DSPACNTR + PLANE_STRIDE);
	R32(e, VGACNTRL);
	R32(e, OVADD);
	R32(e, DSPARB);
	R32(e, FW_BLC);
	R32(e, FW_BLC2);
	R32(e, FW_BLC_SELF);
	R32(e, PIPEBSTAT);
	return i;
}

static void
diag_log(g_eng_t *e, udi_ubit16_t i, const char *when)
{
	udi_debug_printf("gma950: %s CUR A 0x%08x B 0x%08x\n", when,
			 (unsigned)s_val(e, i), (unsigned)s_val(e, i + 1));
	udi_debug_printf("gma950: %s DSPCNTR A 0x%08x B 0x%08x\n", when,
			 (unsigned)s_val(e, i + 2), (unsigned)s_val(e, i + 3));
	udi_debug_printf("gma950: %s VGACNTRL 0x%08x OVADD 0x%08x\n", when,
			 (unsigned)s_val(e, i + 4), (unsigned)s_val(e, i + 5));
	udi_debug_printf("gma950: %s DSPARB 0x%08x FW_BLC 0x%08x\n", when,
			 (unsigned)s_val(e, i + 6), (unsigned)s_val(e, i + 7));
	udi_debug_printf("gma950: %s FW_BLC2 0x%08x SELF 0x%08x\n", when,
			 (unsigned)s_val(e, i + 8), (unsigned)s_val(e, i + 9));
	udi_debug_printf("gma950: %s PIPEBSTAT 0x%08x\n", when,
			 (unsigned)s_val(e, i + 10));
}

/* diagnostics after a pipe B modeset: underrun cleared, three frames
 * (hz: refresh), then read */
static void
s_diag(g_rdata_t *rd, g_eng_t *e, udi_ubit32_t hz)
{
	W32(e, PIPEBSTAT, PIPE_FIFO_UNDERRUN);
	WAIT(e, 3 * (1000UL / (hz >= 24 ? hz : 24) + 5));
	rd->diag = diag_reads(e);
}

/*
 * Turn pipe p and its port off, in i915's gen3 order (i9xx_crtc_disable
 * with the GMCH LVDS encoder, intel_lvds.c): plane off and a frame for
 * it to take; the panel's power sequencer off (wait for PP_ON to clear,
 * as intel_disable_lvds) and the LVDS port off -- or the DAC off; the
 * pipe off and a frame for it to stop (gen3 has no pipe-state bit:
 * i915 waits for the scanline counter, we wait the frame out); the PLL
 * off.
 */
static void
s_disable(g_rdata_t *rd, g_eng_t *e, int p)
{
	udi_ubit32_t po = (udi_ubit32_t)p * PIPE_STRIDE;

	RMW(e, DSPACNTR + po, ~DISPLAY_PLANE_ENABLE, 0);
	W32(e, DSPAADDR + po, rd->pipe[p].base);	/* latches it */
	WAIT(e, 20);				/* > one frame */
	if (p == 1) {
		RMW(e, PP_CONTROL, ~POWER_TARGET_ON, 0);
		POLL(e, PP_STATUS, PP_ON, 0);
		RMW(e, LVDS, ~LVDS_PORT_EN, 0);
		R32(e, LVDS);			/* posting read */
	} else
		RMW(e, ADPA, ~ADPA_DAC_ENABLE, ADPA_DPMS_OFF);
	RMW(e, PIPEACONF + po, ~PIPECONF_ENABLE, 0);
	WAIT(e, G_PIPE_OFF_MS);
	if (p == 1) {
		/* the panel fitter (gen3: pipe B's) off with its pipe, as
		 * i9xx_pfit_disable; the firmware leaves it scaling a VGA/VBE
		 * mode (the 901: 640x400 on the 1024x600 panel) and v1 never
		 * scales */
		W32(e, PFIT_CONTROL, 0);
	}
	RMW(e, p == 1 ? DPLL_B : DPLL_A, ~DPLL_VCO_ENABLE, 0);
	R32(e, p == 1 ? DPLL_B : DPLL_A);	/* posting read */
}

/*
 * The PLL on, as i915's i9xx_enable_pll: FP0/FP1, then DPLL first with
 * VGA mode still enabled ("otherwise the DPLL will keep using the old
 * dividers"), then as wanted; 150 us; again (the pixel multiplier
 * only updates on a running PLL); then three more writes with 150 us
 * each "for luck".  WAIT is in ms: 1 ms covers each 150 us.
 */
static void
s_pll_on(g_eng_t *e, int p, udi_ubit32_t dpll, udi_ubit32_t fp)
{
	udi_ubit32_t reg = p == 1 ? DPLL_B : DPLL_A;
	int i;

	W32(e, p == 1 ? FPB0 : FPA0, fp);
	W32(e, p == 1 ? FPB1 : FPA1, fp);
	W32(e, reg, dpll & ~DPLL_VGA_MODE_DIS);
	W32(e, reg, dpll);
	R32(e, reg);
	WAIT(e, 1);
	W32(e, reg, dpll);
	for (i = 0; i < 3; i++) {
		W32(e, reg, dpll);
		R32(e, reg);
		WAIT(e, 1);
	}
}

/*
 * The firmware's own pipe B already runs this timing (the 901 boots its
 * panel at its native mode): only the plane is programmed -- format,
 * stride, base -- and the VGA plane turned off.  No PLL, port or pipe
 * is touched, so nothing can fail to come back.  Needs the firmware's
 * pipe source to be the full mode (no panel fitter scaling up a VGA
 * mode).
 */
static int
fw_timing_matches(g_rdata_t *rd, int p, const udi_x_display_mode_t *m)
{
	const udi_x_display_mode_t *b = &rd->bios_mode;

	return p == 1 && rd->bios_lvds && !(rd->bios_pfit & PFIT_ENABLE) &&
	       rd->bios_src == (((m->hdisplay - 1UL) << 16) |
				(m->vdisplay - 1UL)) &&
	       m->hdisplay == b->hdisplay && m->hsync_start == b->hsync_start &&
	       m->hsync_end == b->hsync_end && m->htotal == b->htotal &&
	       m->vdisplay == b->vdisplay && m->vsync_start == b->vsync_start &&
	       m->vsync_end == b->vsync_end && m->vtotal == b->vtotal;
}

static void
s_plane_only(g_rdata_t *rd, g_eng_t *e, int p)
{
	udi_x_display_mode_t *m = &rd->ms_mode;
	udi_ubit32_t po = (udi_ubit32_t)p * PIPE_STRIDE, v;
	udi_ubit32_t Bpp = fmt_bpp(rd->ms_fmt) / 8;

	s_vga_off(e);
	s_watermarks(rd, e, p);
	W32(e, DSPASIZE + po,
	    ((m->vdisplay - 1UL) << 16) | (m->hdisplay - 1UL));
	W32(e, DSPAPOS + po, 0);
	W32(e, DSPASTRIDE + po, rd->ms_pitch);
	W32(e, DSPACNTR + po, DISPLAY_PLANE_ENABLE |
	    (Bpp == 4 ? DISPPLANE_32BPP_NO_ALPHA : DISPPLANE_16BPP) |
	    (p == 1 ? DISPPLANE_SEL_PIPE_B : 0));
	W32(e, DSPAADDR + po, rd->ms_base);	/* latches at the vblank */
	v = (udi_x_mode_vrefresh_mhz(m) + 500) / 1000;	/* Hz */
	WAIT(e, 1000UL / (v >= 24 ? v : 24) + 5);
	if (p == 1)
		s_diag(rd, e, v);
}

/*
 * Light pipe p with the saved request (rd->ms_*), in i915's gen3 order
 * (i9xx_crtc_enable): the LVDS port's pre-enable value (pipe B select,
 * A0-A2 and clock A powered, the firmware's A3 and dual-channel state,
 * no border, sync polarity: intel_pre_enable_lvds) while the PLL is
 * off; the PLL; timings and source size; the pipe, and a frame for it
 * to start; the plane; then the port and the panel's power sequencer
 * on, waiting for PP_ON (intel_enable_lvds; up to 5 s there, the
 * request's budget here) -- or the DAC on.
 */
static void
s_enable(g_rdata_t *rd, g_eng_t *e, int p)
{
	udi_x_display_mode_t *m = &rd->ms_mode;
	udi_ubit32_t po = (udi_ubit32_t)p * PIPE_STRIDE, v, hz;
	udi_ubit32_t Bpp = fmt_bpp(rd->ms_fmt) / 8;

	s_vga_off(e);
	if (p == 1) {
		v = (rd->lvds0 & ~(LVDS_PORT_EN | LVDS_BORDER_ENABLE |
				   LVDS_HSYNC_POLARITY | LVDS_VSYNC_POLARITY |
				   LVDS_CLKB_POWER_UP | LVDS_B0B3_POWER_UP)) |
		    LVDS_PIPEB_SELECT | LVDS_A0A2_CLKA_POWER_UP;
		if ((rd->lvds0 & LVDS_CLKB_POWER_UP) == LVDS_CLKB_POWER_UP)
			v |= LVDS_CLKB_POWER_UP | LVDS_B0B3_POWER_UP;
		if (m->flags & UDI_X_DISPLAY_MODE_NHSYNC)
			v |= LVDS_HSYNC_POLARITY;
		if (m->flags & UDI_X_DISPLAY_MODE_NVSYNC)
			v |= LVDS_VSYNC_POLARITY;
		W32(e, LVDS, v);
	}
	s_pll_on(e, p, rd->ms_dpll, rd->ms_fp);
	W32(e, HTOTAL_A + po, ((m->htotal - 1UL) << 16) | (m->hdisplay - 1UL));
	W32(e, HBLANK_A + po, ((m->htotal - 1UL) << 16) | (m->hdisplay - 1UL));
	W32(e, HSYNC_A + po,
	    ((m->hsync_end - 1UL) << 16) | (m->hsync_start - 1UL));
	W32(e, VTOTAL_A + po, ((m->vtotal - 1UL) << 16) | (m->vdisplay - 1UL));
	W32(e, VBLANK_A + po, ((m->vtotal - 1UL) << 16) | (m->vdisplay - 1UL));
	W32(e, VSYNC_A + po,
	    ((m->vsync_end - 1UL) << 16) | (m->vsync_start - 1UL));
	W32(e, PIPEASRC + po,
	    ((m->hdisplay - 1UL) << 16) | (m->vdisplay - 1UL));
	W32(e, PIPEACONF + po, PIPECONF_ENABLE);
	R32(e, PIPEACONF + po);			/* posting read */
	hz = (udi_x_mode_vrefresh_mhz(m) + 500) / 1000;
	if (hz < 24)
		hz = 24;
	WAIT(e, 1000UL / hz + 5);		/* the pipe starts */
	s_watermarks(rd, e, p);
	W32(e, DSPASIZE + po,
	    ((m->vdisplay - 1UL) << 16) | (m->hdisplay - 1UL));
	W32(e, DSPAPOS + po, 0);
	W32(e, DSPASTRIDE + po, rd->ms_pitch);
	W32(e, DSPACNTR + po, DISPLAY_PLANE_ENABLE |
	    (Bpp == 4 ? DISPPLANE_32BPP_NO_ALPHA : DISPPLANE_16BPP) |
	    (p == 1 ? DISPPLANE_SEL_PIPE_B : 0));
	W32(e, DSPAADDR + po, rd->ms_base);
	/* the base is double-buffered: in effect only after a vblank, and
	 * modeset_ack promises the state is in effect */
	WAIT(e, 1000UL / hz + 5);
	if (p == 1) {
		RMW(e, LVDS, ~0UL, LVDS_PORT_EN);
		RMW(e, PP_CONTROL, ~0UL, POWER_TARGET_ON);
		R32(e, LVDS);			/* posting read */
		POLL(e, PP_STATUS, PP_ON, PP_ON);
		s_diag(rd, e, hz);
	} else {
		v = ADPA_DAC_ENABLE;
		if (m->flags & UDI_X_DISPLAY_MODE_PHSYNC)
			v |= ADPA_HSYNC_ACTIVE_HIGH;
		if (m->flags & UDI_X_DISPLAY_MODE_PVSYNC)
			v |= ADPA_VSYNC_ACTIVE_HIGH;
		W32(e, ADPA, v);
	}
}

static void
modeset_done(g_rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0],
						 udi_x_display_modeset_cb_t);
	int p = cb->connector == CONN_LVDS ? 1 : 0;
	g_pipe_t *pp = &rd->pipe[p];

	if (st != UDI_OK) {
		udi_debug_printf("gma950: modeset on pipe %c failed at "
				 "entry %d (%d)\n", 'A' + p,
				 eng_pc(CTRL(rd)), (int)st);
		pp->lit = FALSE;
	} else if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		pp->lit = FALSE;
		pp->vblank_on = FALSE;
	} else {
		if (p == 1 && !rd->diag_done) {
			diag_log(CTRL(rd), rd->diag, "lit");
			rd->diag_done = TRUE;
		}
		pp->lit = TRUE;
		pp->dpms_off = FALSE;
		pp->mode = rd->ms_mode;
		pp->fmt = rd->ms_fmt;
		pp->pitch = rd->ms_pitch;
		pp->base = rd->ms_base;
		pp->dpll = rd->ms_dpll;
		pp->fp = rd->ms_fp;
		cb->pitch = pp->pitch;
		cb->pipe = (udi_ubit8_t)p;
		if (p == 1)
			rd->bios_lvds = FALSE;
	}
	udi_x_display_modeset_ack(cb, st);
	q_next(rd);
}

static udi_status_t
check_buffer(g_rdata_t *rd, udi_ubit8_t fmt, udi_ubit32_t w, udi_ubit32_t h,
	     udi_ubit32_t pitch, udi_ubit32_t base)
{
	udi_ubit32_t Bpp = fmt_bpp(fmt) / 8;

	if (Bpp == 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (pitch % G_PITCH_ALIGN != 0 || pitch < w * Bpp ||
	    pitch > 8192 || base % G_BASE_ALIGN != 0)
		return UDI_STAT_INVALID_STATE;
	if (base > rd->stolen || (h - 1) * pitch + w * Bpp > rd->stolen - base)
		return UDI_STAT_INVALID_STATE;
	return UDI_OK;
}

static void
serve_modeset(g_rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	udi_x_display_mode_t *m = &cb->mode;
	g_eng_t *e = CTRL(rd);
	int c = cb->connector, p = c == CONN_LVDS ? 1 : 0;
	udi_ubit32_t Bpp, pitch;
	udi_status_t st = UDI_OK;

	if (c >= N_CONN) {
		udi_x_display_modeset_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		q_next(rd);
		return;
	}
	s_begin(e);
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		if (rd->pipe[p].lit || (p == 1 && rd->bios_lvds))
			s_disable(rd, e, p);
		if (p == 1)
			rd->bios_lvds = FALSE;
		eng_run(rd, e, rd->mmio, G_MODESET_MS, modeset_done);
		return;
	}
	Bpp = fmt_bpp(cb->format) / 8;
	if (Bpp == 0)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->width != m->hdisplay || cb->height != m->vdisplay ||
		 !mode_ok(rd, c, m))
		st = UDI_STAT_NOT_SUPPORTED;
	else if (c == CONN_LVDS &&
		 (!rd->have_panel || m->hdisplay != rd->panel.hdisplay ||
		  m->vdisplay != rd->panel.vdisplay))
		st = UDI_STAT_NOT_SUPPORTED;	/* no panel fitter in v1 */
	else if (c == CONN_VGA &&
		 rd->vga_status == UDI_X_DISPLAY_DISCONNECTED)
		st = UDI_STAT_INVALID_STATE;
	pitch = cb->pitch;
	if (st == UDI_OK && pitch == 0)
		pitch = (m->hdisplay * Bpp + G_PITCH_ALIGN - 1) &
			~(udi_ubit32_t)(G_PITCH_ALIGN - 1);
	if (st == UDI_OK)
		st = check_buffer(rd, cb->format, m->hdisplay, m->vdisplay,
				  pitch, cb->fb_offset);
	if (st == UDI_OK &&
	    !pll_values(rd, c, m->clock_khz, &rd->ms_dpll, &rd->ms_fp))
		st = UDI_STAT_NOT_SUPPORTED;
	if (st != UDI_OK) {
		udi_x_display_modeset_ack(cb, st);
		q_next(rd);
		return;
	}
	rd->ms_mode = *m;
	rd->ms_fmt = cb->format;
	rd->ms_pitch = pitch;
	rd->ms_base = cb->fb_offset;
	rd->pipe[p].flip_wait = FALSE;
	if (!rd->pipe[p].lit && fw_timing_matches(rd, p, m)) {
		/* the firmware's pipe B runs this mode: plane only */
		udi_debug_printf("gma950: pipe B keeps the firmware's timing: "
				 "plane only\n");
		s_plane_only(rd, e, p);
		eng_run(rd, e, rd->mmio, G_MODESET_MS, modeset_done);
		return;
	}
	if (rd->pipe[p].lit || (p == 1 && rd->bios_lvds))
		s_disable(rd, e, p);
	s_enable(rd, e, p);
	eng_run(rd, e, rd->mmio, G_MODESET_MS, modeset_done);
}

/* ---- flip ---------------------------------------------------------------------- */

static void
flip_latched(g_rdata_t *rd, int p, udi_status_t st)
{
	g_pipe_t *pp = &rd->pipe[p];
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_flip_cb_t);

	pp->flip_wait = FALSE;
	if (st == UDI_OK)
		pp->stamp = cb->stamp;
	cb->frame_lo = pp->seq_lo;
	cb->frame_hi = pp->seq_hi;
	/* the tick polls the frame counter: the latch is an estimate, and
	 * the env has no machine clock yet ({0, 0}) */
	cb->time.sec = cb->time.nsec = 0;
	cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	udi_x_display_flip_ack(cb, st);
	q_next(rd);
}

static void
flip_armed(g_rdata_t *rd, udi_status_t st)
{
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_flip_cb_t);
	int p = cb->connector == CONN_LVDS ? 1 : 0;
	g_pipe_t *pp = &rd->pipe[p];
	g_eng_t *e = CTRL(rd);

	if (st != UDI_OK) {
		udi_x_display_flip_ack(cb, st);
		q_next(rd);
		return;
	}
	pp->base = cb->fb_offset;
	frame_adv(pp, frame_of(s_val(e, 0), s_val(e, 1)));
	if (cb->flags & UDI_X_DISPLAY_FLIP_ASYNC) {
		flip_latched(rd, p, UDI_OK);
		return;
	}
	if (rd->child_unbind != NULL) {	/* no tick waits for the latch */
		flip_latched(rd, p, UDI_STAT_TERMINATED);
		return;
	}
	/* the tick sees the frame counter move: the base is latched */
	pp->flip_wait = TRUE;
	pp->flip_ms = 0;
	tick_start(rd);
}

static void
serve_flip(g_rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	int p = cb->connector == CONN_LVDS ? 1 : 0;
	g_pipe_t *pp = &rd->pipe[p];
	g_eng_t *e = CTRL(rd);
	udi_ubit32_t po = (udi_ubit32_t)p * PIPE_STRIDE;
	udi_status_t st;

	if (cb->connector >= N_CONN)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!pp->lit)
		st = UDI_STAT_INVALID_STATE;
	else
		st = check_buffer(rd, pp->fmt, pp->mode.hdisplay,
				  pp->mode.vdisplay, pp->pitch,
				  cb->fb_offset);
	if (st != UDI_OK) {
		udi_x_display_flip_ack(cb, st);
		q_next(rd);
		return;
	}
	/* frame counter, then arm: the base latches at the next vblank */
	s_begin(e);
	R32(e, PIPEAFRAMEHIGH + po);
	R32(e, PIPEAFRAMEPIXEL + po);
	W32(e, DSPAADDR + po, cb->fb_offset);
	eng_run(rd, e, rd->mmio, 0, flip_armed);
}

/* ---- flush, control ------------------------------------------------------------- */

static void
serve_flush(g_rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	/* the planes scan the aperture directly: only a damage hint */
	udi_status_t st = cb->data_buf == NULL ? UDI_OK :
			  UDI_STAT_NOT_SUPPORTED;

	(void)rd;
	if (cb->data_buf != NULL)	/* travels one way: ours to free */
		udi_buf_free(cb->data_buf);
	cb->data_buf = NULL;
	udi_x_display_flush_ack(cb, st);
	q_next(rd);
}

static void
ctrl_done(g_rdata_t *rd, udi_status_t st)
{
	udi_x_display_ctrl_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_ctrl_cb_t);
	int p = cb->connector == CONN_LVDS ? 1 : 0;

	if (st == UDI_OK && cb->op == UDI_X_DISPLAY_CTRL_SET_BACKLIGHT)
		rd->bl_level = cb->value;
	if (st == UDI_OK && cb->op == UDI_X_DISPLAY_CTRL_DPMS)
		rd->pipe[p].dpms_off = cb->value != 0;
	udi_x_display_ctrl_ack(cb, st);
	q_next(rd);
}

static void
serve_ctrl(g_rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	g_eng_t *e = CTRL(rd);
	int c = cb->connector, p = c == CONN_LVDS ? 1 : 0;
	udi_status_t st = UDI_OK;

	if (c >= N_CONN) {
		udi_x_display_ctrl_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		q_next(rd);
		return;
	}
	s_begin(e);
	switch (cb->op) {
	case UDI_X_DISPLAY_CTRL_SET_BACKLIGHT:
		if (c != CONN_LVDS || rd->bl_max == 0)
			st = UDI_STAT_NOT_SUPPORTED;
		else if (cb->value > rd->bl_max)
			st = UDI_STAT_INVALID_STATE;
		else {
			/* (combination mode: LBPC was set to 0xff at
			 * bind, so the PWM duty alone sets the level) */
			RMW(e, BLC_PWM_CTL, ~BLC_DUTY_MASK,
			    (cb->value << 1) & BLC_DUTY_MASK);
		}
		break;
	case UDI_X_DISPLAY_CTRL_GET_BACKLIGHT:
		if (c != CONN_LVDS || rd->bl_max == 0)
			st = UDI_STAT_NOT_SUPPORTED;
		else
			cb->value = rd->bl_level;
		udi_x_display_ctrl_ack(cb, st);
		q_next(rd);
		return;
	case UDI_X_DISPLAY_CTRL_VBLANK_ON:
	case UDI_X_DISPLAY_CTRL_VBLANK_OFF:
		if (!rd->pipe[p].lit && cb->op == UDI_X_DISPLAY_CTRL_VBLANK_ON)
			st = UDI_STAT_INVALID_STATE;
		else {
			rd->pipe[p].vblank_on =
				cb->op == UDI_X_DISPLAY_CTRL_VBLANK_ON;
			if (rd->pipe[p].vblank_on)
				tick_start(rd);
		}
		udi_x_display_ctrl_ack(cb, st);
		q_next(rd);
		return;
	case UDI_X_DISPLAY_CTRL_DPMS:
		if (!rd->pipe[p].lit)
			st = UDI_STAT_INVALID_STATE;
		else if (p == 1) {
			RMW(e, PP_CONTROL, ~POWER_TARGET_ON,
			    cb->value == 0 ? POWER_TARGET_ON : 0);
			POLL(e, PP_STATUS, PP_ON, cb->value == 0 ? PP_ON : 0);
		} else
			RMW(e, ADPA, ~ADPA_DPMS_OFF,
			    cb->value == 0 ? 0 : ADPA_DPMS_OFF);
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st != UDI_OK) {
		udi_x_display_ctrl_ack(cb, st);
		q_next(rd);
		return;
	}
	eng_run(rd, e, rd->mmio, 1000, ctrl_done);
}

static void
q_serve(g_rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];

#ifdef GMA950_TRACE
	udi_debug_printf("gma950: serving request %d\n", rd->qk[0]);
#endif
#ifdef GMA950_PROBE_ONLY
	if (rd->qk[0] != Q_MODES &&
	    !(rd->qk[0] == Q_CONN && UDI_MCB(gcb,
	      udi_x_display_conn_cb_t)->connector == CONN_LVDS)) {
		q_refuse(gcb, rd->qk[0], UDI_STAT_NOT_SUPPORTED);
		q_next(rd);
		return;
	}
#endif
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

/* ---- udi_x_display provider ops ------------------------------------------------- */

static void
g_disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void child_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
child_bind_finish(g_rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_bind;

	build_modes(rd, CONN_LVDS);
	cb->caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_VBLANK |
		   UDI_X_DISPLAY_CAP_FLIP | UDI_X_DISPLAY_CAP_HOTPLUG |
		   (rd->bl_max != 0 ? UDI_X_DISPLAY_CAP_BACKLIGHT : 0);
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;		/* graphics address 0 = aperture 0 */
	cb->fb_size = rd->stolen;
	cb->max_width = 2048;
	cb->max_height = 2048;
	cb->pitch_align = G_PITCH_ALIGN;
	cb->vendor_id = rd->vendor;
	cb->device_id = rd->device;
	cb->n_connectors = N_CONN;
	cb->n_pipes = 2;
	cb->fb_regset = UDI_PCI_BAR_2;	/* GMADR */
	cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->n_planes = 1;
	cb->reserved = 0;
	cb->max_req = G_QLEN;
	cb->n_ind = G_NEVENT;
	cb->instance_flags = 0;		/* the 945's IGD: not removable */
	udi_debug_printf("gma950: panel %s: %ux%u %u kHz (source: %s)\n",
			 rd->have_panel ? "ok" : "unknown",
			 (unsigned)rd->panel.hdisplay,
			 (unsigned)rd->panel.vdisplay,
			 (unsigned)rd->panel.clock_khz,
			 rd->panel_src == 1 ? "EDID" : rd->panel_src == 2 ?
			 "EDID override" : rd->panel_src == 3 ? "VBT" :
			 rd->panel_src == 4 ? "firmware pipe B" : "none");
	/* udi_debug_printf keeps < 100 bytes a line: short records */
	udi_debug_printf("gma950: panel timing %u %u %u %u / %u %u %u %u\n",
			 (unsigned)rd->panel.hdisplay,
			 (unsigned)rd->panel.hsync_start,
			 (unsigned)rd->panel.hsync_end,
			 (unsigned)rd->panel.htotal,
			 (unsigned)rd->panel.vdisplay,
			 (unsigned)rd->panel.vsync_start,
			 (unsigned)rd->panel.vsync_end,
			 (unsigned)rd->panel.vtotal);
	udi_debug_printf("gma950: panel flags 0x%x, %u mHz, LVDS modes %d\n",
			 (unsigned)rd->panel.flags,
			 (unsigned)rd->panel.vrefresh_mhz,
			 (int)rd->n_modes[CONN_LVDS]);
	tick_start(rd);
	udi_x_display_bind_ack(cb, UDI_OK);
}

static void
child_fw_mem(udi_cb_t *gcb, void *mem)
{
	g_rdata_t *rd = gcb->context;
	udi_x_display_bind_cb_t *cb = rd->child_bind;
	udi_ubit32_t len = (udi_ubit32_t)cb->fw_buf->buf_size;

	udi_buf_read(cb->fw_buf, 0, len, mem);
	panel_resolve(rd, mem, len, cb->fw_kind);
	udi_mem_free(mem);
	udi_buf_free(cb->fw_buf);	/* travels one way: ours to free */
	cb->fw_buf = NULL;
	udi_cb_alloc(child_ev_got, UDI_GCB(cb), G_CB_EVENT, rd->child_ch);
}

static void
child_ev_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	g_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->ev_free[rd->n_ev_free++] = UDI_MCB(new_cb,
					       udi_x_display_event_cb_t);
	if (++rd->n_ev_alloc < G_NEVENT) {
		udi_cb_alloc(child_ev_got, gcb, G_CB_EVENT, rd->child_ch);
		return;
	}
	child_bind_finish(rd);
}

static void
g_bind_req(udi_x_display_bind_cb_t *cb)
{
	g_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		if (cb->fw_buf != NULL)	/* travels one way: ours to free */
			udi_buf_free(cb->fw_buf);
		cb->fw_buf = NULL;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	rd->child_bind = cb;
	rd->child_unbind = NULL;
	rd->child_ch = UDI_GCB(cb)->channel;
	rd->n_ev_free = rd->n_ev_alloc = 0;
	rd->vga_reported = rd->vga_status;
	if (cb->fw_buf != NULL && cb->fw_buf->buf_size > 0 &&
	    cb->fw_buf->buf_size <= 65536UL) {
		udi_mem_alloc(child_fw_mem, UDI_GCB(cb),
			      cb->fw_buf->buf_size, 0);
		return;
	}
	if (cb->fw_buf != NULL)		/* empty or too large: unused */
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	panel_resolve(rd, NULL, 0, UDI_X_DISPLAY_FW_NONE);
	udi_cb_alloc(child_ev_got, UDI_GCB(cb), G_CB_EVENT, rd->child_ch);
}

/*
 * unbind_ack once every event cb is back and every request is answered
 * (META_CATALOGUE.md 1.5)
 */
static void
child_unbind_try(g_rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	while (rd->n_ev_free > 0) {
		udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
		rd->n_ev_alloc--;
	}
	if (cb == NULL || rd->n_ev_alloc > 0 || rd->qn > 0)
		return;		/* g_event_res or q_next calls again */
	rd->child_unbind = NULL;
	rd->child_bind = NULL;
	udi_x_display_unbind_ack(cb);
}

static void
g_unbind_req(udi_x_display_bind_cb_t *cb)
{
	g_rdata_t *rd = UDI_GCB(cb)->context;

	int p;

	/* the scanout stays (a console may still show it); events stop */
	tick_stop(rd);
	rd->pipe[0].vblank_on = rd->pipe[1].vblank_on = FALSE;
	rd->hpd_pending = FALSE;
	rd->child_unbind = cb;
	/* only q[0] can be in service: refuse the rest */
	q_terminate(rd, 1);
	for (p = 0; p < 2; p++) {
		/* the stopped tick will not see this latch: answer it now
		 * (flip_latched's q_next finds the queue empty) */
		if (rd->pipe[p].flip_wait)
			flip_latched(rd, p, UDI_STAT_TERMINATED);
	}
	/* q[0] in an engine: its q_next calls child_unbind_try */
	child_unbind_try(rd);
}

static void
g_connector_req(udi_x_display_conn_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
g_modes_req(udi_x_display_modes_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
g_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
g_flip_req(udi_x_display_flip_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
g_flush_req(udi_x_display_flush_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
g_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

/* ---- management ----------------------------------------------------------------- */

static void
g_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
g_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		cb->attr_valid_length = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, G_OPS_DISP);
		break;
	case UDI_ENUMERATE_NEXT:
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		break;
	}
}

static void
g_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	(void)parent_id;
	(void)mgmt_op;
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
g_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	g_rdata_t *rd = UDI_GCB(cb)->context;
	int i;

	tick_stop(rd);
	if (rd->mmio != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->mmio);
	if (rd->cfg != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->cfg);
	if (rd->gtt != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->gtt);
	rd->mmio = rd->cfg = rd->gtt = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < ENG_N; i++) {
		if (rd->eng[i].mem != NULL)
			udi_mem_free(rd->eng[i].mem);
		if (rd->eng[i].gcb != NULL)
			udi_cb_free(rd->eng[i].gcb);
		rd->eng[i].mem = NULL;
		rd->eng[i].gcb = NULL;
	}
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	rd->timer_gcb = NULL;
	udi_buf_path_free(rd->path);
	rd->path = UDI_NULL_BUF_PATH;
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind: probe ---------------------------------------------------- */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static void probe_cfg_done(g_rdata_t *rd, udi_status_t st);
static void probe_regs_done(g_rdata_t *rd, udi_status_t st);
static void probe_gtt_done(g_rdata_t *rd, udi_status_t st);
static void probe_lbpc_done(g_rdata_t *rd, udi_status_t st);
static void probe_edid_done(g_rdata_t *rd, udi_status_t st);

static void
bind_finish(g_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *ev = rd->active_cb;

	rd->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t), st);
}

static void
g_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	g_rdata_t *rd = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		rd->active_cb = UDI_GCB(cb);
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void
g_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	       udi_ubit8_t endianness, udi_status_t st)
{
	g_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);	/* no DMA: scanout only */
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	rd->step = 0;
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, G_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	g_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	if (rd->step < ENG_N)
		rd->eng[rd->step].gcb = new_cb;
	else
		rd->timer_gcb = new_cb;
	if (++rd->step <= ENG_N) {
		udi_cb_alloc(bind_gcb_got, gcb, G_CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	g_rdata_t *rd = gcb->context;

	rd->path = path;
	rd->step = 0;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	g_rdata_t *rd = gcb->context;

	rd->eng[rd->step].mem = mem;
	if (++rd->step < ENG_N) {
		udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
		return;
	}
	rd->step = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	g_rdata_t *rd = gcb->context;
	g_eng_t *e = CTRL(rd);
	int p;

	switch (rd->step) {
	case 0:			/* config space */
		rd->cfg = h;
		s_begin(e);
		R32(e, GMA_CFG_ID);		/* 0 */
		R32(e, GMA_CFG_SUBSYS);		/* 1 */
		R16(e, GMA_CFG_GGC);		/* 2 */
		R32(e, GMA_CFG_BSM);		/* 3 */
		R8(e, GMA_CFG_LBPC);		/* 4 */
		eng_run(rd, e, rd->cfg, 0, probe_cfg_done);
		return;
	case 1:			/* MMADR: what the firmware left */
		rd->mmio = h;
		s_begin(e);
		R32(e, DPLL_B);			/* 0 */
		R32(e, FPB0);			/* 1 */
		R32(e, PIPEBCONF);		/* 2 */
		R32(e, LVDS);			/* 3 */
		R32(e, PP_STATUS);		/* 4 */
		R32(e, BLC_PWM_CTL);		/* 5 */
		for (p = 0; p < 6; p++)		/* 6..11: pipe B timing */
			R32(e, HTOTAL_A + PIPE_TIMING_STRIDE + 4 * p);
		R32(e, DSPAADDR + PLANE_STRIDE);		/* 12 */
#ifndef GMA950_PROBE_ONLY
		/* CRT hot-plug detection on, and one detection cycle */
		RMW(e, PORT_HOTPLUG_EN, ~0UL,
		    CRT_HOTPLUG_INT_EN | CRT_HOTPLUG_FORCE_DETECT);
		POLL(e, PORT_HOTPLUG_EN, CRT_HOTPLUG_FORCE_DETECT, 0);
#else
		R32(e, PORT_HOTPLUG_EN);	/* 13, 14: keep the indices */
		R32(e, PORT_HOTPLUG_EN);
#endif
		R32(e, PORT_HOTPLUG_STAT);	/* 15 */
		R32(e, PGTBL_CTL);		/* 16 */
		R32(e, PIPEASRC + PIPE_TIMING_STRIDE);	/* 17: PIPEBSRC */
		R32(e, FPB1);			/* 18 */
		R32(e, PFIT_CONTROL);		/* 19 */
		rd->diag = diag_reads(e);	/* 20..30 */
#ifndef GMA950_PROBE_ONLY
		/* the panel sequencer write-protects the PLL and pipe
		 * registers while the panel is on: unlock them, as i915 does
		 * at init (intel_pps_unlock_regs_wa) */
		RMW(e, PP_CONTROL, ~PANEL_UNLOCK_MASK, PANEL_UNLOCK_REGS);
#endif
#ifndef GMA950_PROBE_ONLY
		W32(e, PORT_HOTPLUG_STAT, CRT_HOTPLUG_INT_STATUS);
#endif
		eng_run(rd, e, rd->mmio, 200, probe_regs_done);
		return;
	default:		/* GTTADR: the PTEs of the stolen memory */
		rd->gtt = h;
		s_begin(e);
		/* a sample of the stolen PTEs, evenly spread, the last one
		 * last: rd->gtt_stride apart (1 for up to G_GTT_SAMPLES) */
		rd->gtt_stride = (rd->n_pte + G_GTT_SAMPLES - 2) /
				 (G_GTT_SAMPLES - 1);
		if (rd->gtt_stride == 0)
			rd->gtt_stride = 1;
		for (p = 0; (udi_ubit32_t)p * rd->gtt_stride < rd->n_pte - 1;
		     p++)
			R32(e, p * rd->gtt_stride * 4);
		R32(e, (rd->n_pte - 1) * 4);
		eng_run(rd, e, rd->gtt, 0, probe_gtt_done);
		return;
	}
}

static void
probe_cfg_done(g_rdata_t *rd, udi_status_t st)
{
	g_eng_t *e = CTRL(rd);
	udi_ubit32_t gms;

	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->vendor = (udi_ubit16_t)(s_val(e, 0) & 0xFFFF);
	rd->device = (udi_ubit16_t)(s_val(e, 0) >> 16);
	rd->subvendor = (udi_ubit16_t)(s_val(e, 1) & 0xFFFF);
	rd->subdevice = (udi_ubit16_t)(s_val(e, 1) >> 16);
	/* 945 GGC GMS: 1 = 1 MiB, 3 = 8 MiB stolen (others reserved) */
	gms = (s_val(e, 2) >> GGC_GMS_SHIFT) & GGC_GMS_MASK;
	rd->stolen = gms == 1 ? (1UL << 20) : gms == 3 ? (8UL << 20) : 0;
	rd->bsm = s_val(e, 3) & ~0xFFFUL;
	rd->lbpc0 = s_val(e, 4);
	if (rd->stolen == 0 || rd->bsm == 0) {
		udi_debug_printf("gma950: no stolen memory (GGC 0x%04x, BSM "
				 "0x%08x): no framebuffer\n",
				 (unsigned)s_val(e, 2), (unsigned)rd->bsm);
		bind_finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->n_pte = rd->stolen / 4096;
	rd->step = 1;
	udi_pio_map(bind_pio_got, rd->bind_gcb, UDI_PCI_BAR_0, 0, G_MMIO_LEN,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
probe_regs_done(g_rdata_t *rd, udi_status_t st)
{
	g_eng_t *e = CTRL(rd);
	udi_ubit32_t dpll, conf, lvds, pp, s;

	if (st != UDI_OK) {
		udi_debug_printf("gma950: register probe failed at entry "
				 "%d\n", eng_pc(e));
		bind_finish(rd, st);
		return;
	}
	dpll = s_val(e, 0);
	conf = s_val(e, 2);
	lvds = s_val(e, 3);
	pp = s_val(e, 4);
	rd->lvds0 = lvds;
	rd->blc0 = s_val(e, 5);
	rd->bios_lvds = (dpll & DPLL_VCO_ENABLE) && (conf & PIPECONF_ENABLE) &&
			(lvds & LVDS_PORT_EN) && (lvds & LVDS_PIPEB_SELECT) &&
			(pp & PP_ON);
	/* raw pipe B as the firmware left it (first runs on silicon) */
	/* udi_debug_printf keeps < 100 bytes a line: short records */
	udi_debug_printf("gma950: DPLL_B 0x%08x FPB0 0x%08x FPB1 0x%08x\n",
			 (unsigned)dpll, (unsigned)s_val(e, 1),
			 (unsigned)s_val(e, 18));
	udi_debug_printf("gma950: PIPEBCONF 0x%08x LVDS 0x%08x PP_STATUS "
			 "0x%08x\n", (unsigned)conf, (unsigned)lvds,
			 (unsigned)pp);
	udi_debug_printf("gma950: B HTOTAL 0x%08x HBLANK 0x%08x HSYNC "
			 "0x%08x\n", (unsigned)s_val(e, 6),
			 (unsigned)s_val(e, 7), (unsigned)s_val(e, 8));
	udi_debug_printf("gma950: B VTOTAL 0x%08x VBLANK 0x%08x VSYNC "
			 "0x%08x\n", (unsigned)s_val(e, 9),
			 (unsigned)s_val(e, 10), (unsigned)s_val(e, 11));
	udi_debug_printf("gma950: PIPEBSRC 0x%08x DSPBADDR 0x%08x\n",
			 (unsigned)s_val(e, 17), (unsigned)s_val(e, 12));
	rd->bios_src = s_val(e, 17);
	rd->bios_dpll = dpll;
	rd->bios_fp = s_val(e, 1);
	rd->bios_pfit = s_val(e, 19);
	rd->dsparb = s_val(e, rd->diag + 6);
	udi_debug_printf("gma950: PFIT_CONTROL 0x%08x\n",
			 (unsigned)rd->bios_pfit);
	diag_log(e, rd->diag, "fw");
	if (rd->bios_lvds) {
		mode_from_regs(e, 6, &rd->bios_mode);
		rd->bios_mode.clock_khz = pll_dot(dpll, s_val(e, 1), 1);
		rd->bios_mode.flags =
			(lvds & LVDS_HSYNC_POLARITY ? UDI_X_DISPLAY_MODE_NHSYNC :
			 UDI_X_DISPLAY_MODE_PHSYNC) |
			(lvds & LVDS_VSYNC_POLARITY ? UDI_X_DISPLAY_MODE_NVSYNC :
			 UDI_X_DISPLAY_MODE_PVSYNC);
		rd->pipe[1].base = s_val(e, 12);
	}
	/* backlight: frequency field = levels; duty = 2 * level */
	rd->bl_max = rd->blc0 >> BLC_FREQ_SHIFT;
	rd->bl_level = (rd->blc0 & BLC_DUTY_MASK) >> 1;
	if (rd->bl_level > rd->bl_max)
		rd->bl_level = rd->bl_max;
	s = (s_val(e, 15) >> CRT_HOTPLUG_MONITOR_SHIFT) & 3;
	rd->vga_status = s != 0 ? UDI_X_DISPLAY_CONNECTED :
			 UDI_X_DISPLAY_DISCONNECTED;
	/*
	 * Where the GTT itself lives (PGTBL_CTL: its physical base, bit 0
	 * enable).  On parts where the firmware puts it (and a page above
	 * it) at the top of the GMS stolen range, that top is not
	 * framebuffer: a client clearing all of fb_size would overwrite
	 * the live GTT -- scanout goes black and later aperture writes
	 * land wherever the garbage PTEs point.  So the framebuffer (and
	 * the 1:1 rewrite) stops below it.
	 */
	rd->pgtbl = s_val(e, 16);
	if ((rd->pgtbl & 1) && (rd->pgtbl & ~0xFFFUL) >= rd->bsm &&
	    (rd->pgtbl & ~0xFFFUL) - rd->bsm < rd->stolen) {
		rd->stolen = (rd->pgtbl & ~0xFFFUL) - rd->bsm;
		rd->n_pte = rd->stolen / 4096;
		udi_debug_printf("gma950: GTT at 0x%08x inside stolen memory: "
				 "framebuffer limited to %u KiB\n",
				 (unsigned)(rd->pgtbl & ~0xFFFUL),
				 (unsigned)(rd->stolen >> 10));
		if (rd->n_pte == 0) {
			bind_finish(rd, UDI_STAT_HW_PROBLEM);
			return;
		}
	}
	rd->step = 2;
	udi_pio_map(bind_pio_got, rd->bind_gcb, UDI_PCI_BAR_3, 0,
		    rd->n_pte * 4, vm_list, NELEM(vm_list),
		    UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
probe_gtt_done(g_rdata_t *rd, udi_status_t st)
{
	g_eng_t *e = CTRL(rd);
	udi_ubit32_t want0 = rd->bsm | 1, wantn;

	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	wantn = (rd->bsm + (rd->n_pte - 1) * 4096UL) | 1;
	{
		/* every sampled PTE: where the firmware's 1:1 map ends */
		udi_ubit32_t k, idx, nbad = 0, first = 0, firstv = 0;
		udi_ubit32_t ns = e->n - 1;	/* the reads (END last) */

		for (k = 0; k < ns; k++) {
			idx = k + 1 == ns ? rd->n_pte - 1 : k * rd->gtt_stride;
			if (s_val(e, (udi_ubit16_t)k) !=
			    ((rd->bsm + idx * 4096UL) | 1)) {
				if (nbad++ == 0) {
					first = idx;
					firstv = s_val(e, (udi_ubit16_t)k);
				}
			}
		}
		if (nbad != 0) {
			udi_debug_printf("gma950: GTT not 1:1: %u of %u "
					 "sampled PTEs differ (every %u)\n",
					 (unsigned)nbad, (unsigned)ns,
					 (unsigned)rd->gtt_stride);
			udi_debug_printf("gma950: first PTE %u = 0x%08x, last "
					 "= 0x%08x\n", (unsigned)first,
					 (unsigned)firstv,
					 (unsigned)s_val(e, (udi_ubit16_t)(ns - 1)));
		}
		(void)want0;
		(void)wantn;
	}
#ifdef GMA950_PROBE_ONLY
	probe_edid_done(rd, UDI_OK);	/* no GTT, LBPC or GMBUS writes */
	return;
#endif
	/* always (re)write all of them: identical values are harmless,
	 * and a sample cannot prove the middle is right */
	s_begin(e);
	FILL(e, 0, want0, rd->n_pte);
	R32(e, (rd->n_pte - 1) * 4);		/* posting read */
	eng_run(rd, e, rd->gtt, 0, probe_lbpc_done);
}

static void
probe_lbpc_done(g_rdata_t *rd, udi_status_t st)
{
	g_eng_t *e = CTRL(rd);

	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	if ((rd->blc0 & BLM_LEGACY_MODE) && rd->lbpc0 != 0xFF) {
		/* combination mode: the PWM duty alone sets the level */
		s_begin(e);
		RMW(e, GMA_CFG_LBPC & ~3UL, ~0xFFUL << ((GMA_CFG_LBPC & 3) * 8),
		    0xFFUL << ((GMA_CFG_LBPC & 3) * 8));
		rd->lbpc0 = 0xFF;
		eng_run(rd, e, rd->cfg, 0, probe_lbpc_done);
		return;
	}
	edid_start(rd, CONN_LVDS, probe_edid_done);
}

static void
probe_edid_done(g_rdata_t *rd, udi_status_t st)
{
	(void)st;
	/* udi_debug_printf keeps < 100 bytes a line: short records */
	udi_debug_printf("gma950: %04x:%04x (%04x:%04x), %u KiB stolen at "
			 "0x%08x, PGTBL_CTL 0x%08x\n", (unsigned)rd->vendor,
			 (unsigned)rd->device, (unsigned)rd->subvendor,
			 (unsigned)rd->subdevice,
			 (unsigned)(rd->stolen >> 10), (unsigned)rd->bsm,
			 (unsigned)rd->pgtbl);
	udi_debug_printf("gma950: panel DDC %s, firmware %s the panel, "
			 "backlight %u/%u, VGA %s\n",
			 rd->edid_ok[CONN_LVDS] ? "EDID" : "none",
			 rd->bios_lvds ? "lit" : "did not light",
			 (unsigned)rd->bl_level, (unsigned)rd->bl_max,
			 rd->vga_status == UDI_X_DISPLAY_CONNECTED ?
			 "connected" : "empty");
#ifdef GMA950_PROBE_ONLY
	udi_debug_printf("gma950: probe only: no register writes\n");
#endif
	bind_finish(rd, UDI_OK);
}

static void
g_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	(void)cb;
}

static void
g_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
g_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- init ------------------------------------------------------------------------- */

static udi_mgmt_ops_t g_mgmt_ops = {
	g_usage_ind,
	g_enumerate_req,
	g_devmgmt_req,
	g_final_cleanup_req
};

static udi_bus_device_ops_t g_bus_dev_ops = {
	g_bus_channel_event_ind,
	g_bus_bind_ack,
	g_bus_unbind_ack,
	g_intr_attach_ack,
	g_intr_detach_ack
};

static udi_x_display_provider_ops_t g_disp_ops = {
	g_disp_channel_event_ind,
	g_bind_req,
	g_unbind_req,
	g_connector_req,
	g_modes_req,
	g_modeset_req,
	g_flip_req,
	g_flush_req,
	g_ctrl_req,
	g_event_res
};

static udi_ubit8_t g_flags[10] = { 0 };

static udi_primary_init_t g_primary_init = {
	&g_mgmt_ops,
	g_flags,
	0,
	0,
	sizeof (g_rdata_t),
	0,
	0
};

static udi_ops_init_t g_ops_init_list[] = {
	{ G_OPS_DEV, G_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&g_bus_dev_ops, g_flags },
	{ G_OPS_DISP, G_META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&g_disp_ops, g_flags },
	{ 0 }
};

static udi_cb_init_t g_cb_init_list[] = {
	{ G_CB_BUS_BIND, G_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ G_CB_EVENT, G_META_DISP, UDI_X_DISPLAY_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t g_gcb_init_list[] = {
	{ G_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&g_primary_init,
	NULL,
	g_ops_init_list,
	g_cb_init_list,
	g_gcb_init_list,
	NULL
};
