/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_vga/vga.c -- a udi_x_display provider for a plain VGA whose
 * registers and memory window are memory-mapped, such as QEMU's vga-mmio.
 *
 * Without extensions a VGA has one mode with more than 16 colours that fits
 * its 64 KiB window: 320x200 in 256 colours, mode 13h of a PC's BIOS. The
 * client's pixels are XRGB8888 or RGB565. So the palette is set to a cube of
 * 8 reds, 8 greens and 4 blues, and flushes are rounded to it. A client cannot
 * map this framebuffer, as it does not have the format of the client's pixels.
 *
 * Register access goes through one PIO trans list that runs a script of
 * 16-byte entries {op, offset, a, b} in movable memory, as in
 * drivers/udi_bochs_display. A script is for one of the two register sets.
 *
 * Requests are served one at a time in order of arrival. The VGA of QEMU has
 * no interrupt, so there is no vertical blank and there are no events.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_display.h>

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define VG_META_BUS	1
#define VG_META_DISP	2

#define VG_OPS_DEV	1
#define VG_OPS_DISP	2

#define VG_CB_BUS_BIND	1
#define VG_CB_GCB	2

/* ---- hardware ------------------------------------------------------- */

#define VG_SET_REGS	0
#define VG_SET_WINDOW	1
#define VG_WINDOW_LEN	0x10000

/* Ports, as on a PC with a colour screen. */
#define VG_PORTS	0x3c0
#define VG_N_PORTS	0x20
#define P_ATTR		0x3c0		/* index, then data */
#define P_MISC_W	0x3c2
#define P_SEQ		0x3c4		/* index; data is the next port */
#define P_DAC_MASK	0x3c6
#define P_DAC_INDEX	0x3c8		/* then r, g, b of each colour, 6 bits */
#define P_DAC_DATA	0x3c9
#define P_MISC_R	0x3cc
#define P_GFX		0x3ce
#define P_CRTC		0x3d4
#define P_STATUS1	0x3da		/* a read makes P_ATTR expect an index */

#define SEQ_RESET	0
#define SEQ_CLOCKING	1
#define SEQ_SCREEN_OFF	0x20		/* SEQ_CLOCKING: no video, all time to the CPU */
#define SEQ_MEMORY	4
#define GFX_MODE	5
#define CRTC_H_DISP	1
#define CRTC_V_DISP	0x12
#define CRTC_PROTECT	0x11		/* bit 7 write protects 0 to 7 */
#define MISC_COLOUR	0x01		/* P_CRTC and P_STATUS1 are not at 0x3bx */
#define ATTR_ON		0x20		/* with the index: show the palette's colours */

#define VG_WIDTH	320
#define VG_HEIGHT	200

/* Mode 13h, as in the BIOS of the IBM VGA. */
#define VG_MISC		0x63
static const udi_ubit8_t vg_seq[] = { 0x03, 0x01, 0x0f, 0x00, 0x0e };
static const udi_ubit8_t vg_crtc[] = {
	0x5f, 0x4f, 0x50, 0x82, 0x54, 0x80, 0xbf, 0x1f,
	0x00, 0x41, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x9c, 0x0e, 0x8f, 0x28, 0x40, 0x96, 0xb9, 0xa3, 0xff
};
static const udi_ubit8_t vg_gfx[] = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x05, 0x0f, 0xff
};
/* The first 16 are the identity. */
static const udi_ubit8_t vg_attr[] = { 0x41, 0x00, 0x0f, 0x00, 0x00 };

/* ---- the register script interpreter ----------------------------------- */

#define VM_HDR		16
#define VM_DATA		4096		/* entries are below, bytes to copy above */
#define VM_ROWS		16		/* in one script, to share the processor */
#define VM_ROW		(VM_DATA + VM_ROWS * VG_WIDTH)	/* a row of the client's */
#define VM_MEMSIZE	(VM_ROW + VG_WIDTH * 4)
#define VM_MAX_ENTRIES	((VM_DATA - VM_HDR) / 16 - 1)

#define OP_END	0
#define OP_W8	1	/* [off] = a */
#define OP_R8	2	/* a = [off] */
#define OP_COPY	3	/* [off..] = b bytes at mem a */
#define OP_PUSH	4	/* [off] = b bytes at mem a, one after the other */
#define OP_COPY4 5	/* [off..] = b 32-bit words at mem a */
#define OP_FILL4 6	/* [off..] = a, b words */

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
#define NEXT(n)		ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(n)

/* R7 = the next entry, R6 = &entry.a, R0 op, R1 offset, R2 a, R3 b. */
static udi_pio_trans_t vm_list[] = {
	IMM(R7, VM_HDR),
	LABEL(8),				/* fetch */
	MOV(R6, R7),
	LDM(R6, R0),
	ADDI(R6, 4), LDM(R6, R1),
	ADDI(R6, 4), LDM(R6, R2),
	ADDI(R6, 4), LDM(R6, R3),
	ADDI(R7, 16),
	ADDI(R6, MINUS(4)),
	SKIPNZ(R0), BR(20),
	NEXT(21), NEXT(22), NEXT(23), NEXT(24), NEXT(25),
	NEXT(26),
	ENDI(1),				/* bad op */
	LABEL(21),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(22),				/* R8 */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B1, R1 }, STM(R6, R2), BR(8),
	LABEL(23),				/* COPY */
	{ UDI_PIO_REP_OUT_IND, B1,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) },
	BR(8),
	LABEL(24),				/* PUSH */
	{ UDI_PIO_REP_OUT_IND, B1,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 0, R3) },
	BR(8),
	LABEL(25),				/* COPY4 */
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) },
	BR(8),
	LABEL(26),				/* FILL4 */
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_DIRECT, R2, 0, R1, 1, R3) },
	BR(8),
	LABEL(20),				/* END */
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data --------------------------------------------------------- */

struct vg_rdata;
typedef void vg_done_t(struct vg_rdata *rd, udi_status_t st);

#define VG_QLEN		8

typedef struct vg_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*active_cb;	/* bus channel event during bind */
	udi_cb_t	*bind_gcb;	/* the bus bind cb, until unbound */
	udi_mgmt_cb_t	*unbind;	/* UDI_DMGMT_UNBIND in progress */
	udi_cb_t	*gcb;		/* for scripts */
	udi_ubit32_t	*mem;		/* script memory */
	udi_pio_handle_t regs, window;
	udi_ubit8_t	attr[4];
	udi_ubit32_t	shift;		/* of a port number */
	int		busy;
	vg_done_t	*done;
	udi_ubit16_t	n;		/* script entries */
	udi_ubit16_t	first;		/* first read of a script */
	udi_boolean_t	lit;		/* a mode is set */
	udi_boolean_t	dpms_off;	/* and the screen sleeps */
	udi_ubit8_t	fmt;		/* of the client's pixels */
	udi_ubit8_t	misc;		/* what P_MISC_W has */
	/* client requests: q[0] is being served */
	udi_cb_t	*q[VG_QLEN];
	int		qk[VG_QLEN];	/* Q_* kind of each */
	int		qn;
	udi_x_display_bind_cb_t *child_unbind;	/* waits for q[0] */
	/* flush in progress: the next row, and its place in the buffer */
	udi_ubit32_t	fl_rect, fl_row, fl_at;
} vg_rdata_t;

/* ---- engine ------------------------------------------------------------------ */

static udi_ubit16_t
s_op(vg_rdata_t *rd, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(rd->n < VM_MAX_ENTRIES);
	w = rd->mem + VM_HDR / 4 + 4 * rd->n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return rd->n++;
}

static udi_ubit8_t
s_val(vg_rdata_t *rd, udi_ubit32_t i)
{
	return (udi_ubit8_t)rd->mem[VM_HDR / 4 + 4 * i + 2];
}

/* where a port is in the mapped part of register set 0 */
static udi_ubit32_t
port(vg_rdata_t *rd, udi_ubit32_t p)
{
	return (p - VG_PORTS) << rd->shift;
}

static void
s_out(vg_rdata_t *rd, udi_ubit32_t p, udi_ubit32_t v)
{
	s_op(rd, OP_W8, port(rd, p), v, 0);
}

static udi_ubit16_t
s_in(vg_rdata_t *rd, udi_ubit32_t p)
{
	return s_op(rd, OP_R8, port(rd, p), 0, 0);
}

/* a register behind the index at port p, and its data at the next port */
static void
s_set(vg_rdata_t *rd, udi_ubit32_t p, udi_ubit32_t i, udi_ubit32_t v)
{
	s_out(rd, p, i);
	s_out(rd, p + 1, v);
}

static udi_ubit16_t
s_get(vg_rdata_t *rd, udi_ubit32_t p, udi_ubit32_t i)
{
	s_out(rd, p, i);
	return s_in(rd, p + 1);
}

static void
vm_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	vg_rdata_t *rd = gcb->context;

	(void)buf;
	if (st == UDI_OK && result != 0)
		st = UDI_STAT_HW_PROBLEM;
	rd->busy = FALSE;
	rd->done(rd, st);
}

/* run the script on a register set; done(rd, status) when finished */
static void
vm_run(vg_rdata_t *rd, udi_pio_handle_t pio, vg_done_t *done)
{
	udi_assert(!rd->busy);
	s_op(rd, OP_END, 0, 0, 0);
	rd->n = 0;			/* for the next one */
	rd->busy = TRUE;
	rd->done = done;
	udi_pio_trans(vm_done, rd->gcb, pio, 0, NULL, rd->mem);
}

/* ---- scripts ---------------------------------------------------------------- */

/* Dark: without the video signal, and with the overscan colour, which is
 * black, instead of the picture. QEMU looks only at the second. The memory
 * keeps the picture. The firmware may have left P_STATUS1 at 0x3ba. */
static void
s_dark(vg_rdata_t *rd)
{
	s_out(rd, P_MISC_W, rd->misc | MISC_COLOUR);
	s_set(rd, P_SEQ, SEQ_CLOCKING, vg_seq[SEQ_CLOCKING] | SEQ_SCREEN_OFF);
	s_in(rd, P_STATUS1);
	s_out(rd, P_ATTR, 0);
}

static void
s_light(vg_rdata_t *rd)
{
	s_in(rd, P_STATUS1);
	s_out(rd, P_ATTR, ATTR_ON);
	s_set(rd, P_SEQ, SEQ_CLOCKING, vg_seq[SEQ_CLOCKING]);
	rd->first = s_get(rd, P_SEQ, SEQ_CLOCKING);
	s_get(rd, P_SEQ, SEQ_MEMORY);
	s_get(rd, P_GFX, GFX_MODE);
	s_get(rd, P_CRTC, CRTC_H_DISP);
	s_get(rd, P_CRTC, CRTC_V_DISP);
}

/* what s_light() read is what the mode has */
static udi_boolean_t
is_light(vg_rdata_t *rd)
{
	udi_ubit32_t r = rd->first;	/* a read is every other entry */

	return s_val(rd, r) == vg_seq[SEQ_CLOCKING] &&
	       s_val(rd, r + 2) == vg_seq[SEQ_MEMORY] &&
	       s_val(rd, r + 4) == vg_gfx[GFX_MODE] &&
	       s_val(rd, r + 6) == vg_crtc[CRTC_H_DISP] &&
	       s_val(rd, r + 8) == vg_crtc[CRTC_V_DISP];
}

/* All registers and the palette, with the screen dark. */
static void
s_mode(vg_rdata_t *rd)
{
	udi_ubit8_t *dac = (udi_ubit8_t *)rd->mem + VM_DATA;
	udi_ubit32_t i;

	s_dark(rd);
	/* the clock may only change while the sequencer is stopped */
	s_set(rd, P_SEQ, SEQ_RESET, 0x01);
	rd->misc = VG_MISC;
	s_out(rd, P_MISC_W, rd->misc);
	for (i = SEQ_CLOCKING + 1; i < NELEM(vg_seq); i++)
		s_set(rd, P_SEQ, i, vg_seq[i]);
	s_set(rd, P_SEQ, SEQ_RESET, vg_seq[SEQ_RESET]);
	s_set(rd, P_CRTC, CRTC_PROTECT, vg_crtc[CRTC_PROTECT] & 0x7f);
	for (i = 0; i < NELEM(vg_crtc); i++)
		s_set(rd, P_CRTC, i, vg_crtc[i]);
	for (i = 0; i < NELEM(vg_gfx); i++)
		s_set(rd, P_GFX, i, vg_gfx[i]);
	s_in(rd, P_STATUS1);
	for (i = 0; i < 16 + NELEM(vg_attr); i++) {
		s_out(rd, P_ATTR, i);
		s_out(rd, P_ATTR, i < 16 ? i : vg_attr[i - 16]);
	}
	/* colour RRRGGGBB */
	for (i = 0; i < 256; i++) {
		dac[3 * i] = (udi_ubit8_t)((i >> 5) * 9);
		dac[3 * i + 1] = (udi_ubit8_t)((i >> 2 & 7) * 9);
		dac[3 * i + 2] = (udi_ubit8_t)((i & 3) * 21);
	}
	s_out(rd, P_DAC_MASK, 0xff);
	s_out(rd, P_DAC_INDEX, 0);
	s_op(rd, OP_PUSH, port(rd, P_DAC_DATA), VM_DATA, 3 * 256);
}

/* ---- client requests: queue --------------------------------------------- */

static void q_serve(vg_rdata_t *rd);

enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

/* answer a request, without its results if st is not UDI_OK */
static void
q_answer(udi_cb_t *gcb, int kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;

	switch (kind) {
	case Q_CONN:
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
		udi_x_display_connector_ack(UDI_MCB(gcb,
					    udi_x_display_conn_cb_t), st);
		break;
	case Q_MODES:
		if (st != UDI_OK)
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
		/* the pixels travel one way: the provider frees them */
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

/* unbinding: answer q[from..] TERMINATED without serving */
static void
q_terminate(vg_rdata_t *rd, int from)
{
	udi_cb_t *gcb;

	while (rd->qn > from) {
		gcb = rd->q[--rd->qn];
		rd->q[rd->qn] = NULL;
		q_answer(gcb, rd->qk[rd->qn], UDI_STAT_TERMINATED);
	}
}

/* unbind_ack once every request is answered */
static void
child_unbind_try(vg_rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->qn > 0)
		return;
	rd->child_unbind = NULL;
	udi_x_display_unbind_ack(cb);
}

static void
q_put(vg_rdata_t *rd, udi_cb_t *gcb, int kind)
{
	if (rd->child_unbind != NULL) {
		q_answer(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == VG_QLEN) {	/* more than max_req */
		q_answer(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->qk[rd->qn] = kind;
	rd->q[rd->qn++] = gcb;
	if (rd->qn == 1)
		q_serve(rd);
}

/* q[0] is done: answer it, and serve the next */
static void
q_done(vg_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	int kind = rd->qk[0], i;

	for (i = 1; i < rd->qn; i++) {
		rd->q[i - 1] = rd->q[i];
		rd->qk[i - 1] = rd->qk[i];
	}
	rd->q[--rd->qn] = NULL;
	q_answer(gcb, kind, st);
	if (rd->child_unbind != NULL) {
		q_terminate(rd, 0);
		child_unbind_try(rd);
	} else if (rd->qn > 0)
		q_serve(rd);
}

/* ---- connector and modes ------------------------------------------------- */

static udi_status_t
serve_connector(vg_rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	if (cb->connector != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	/* A VGA has no way to ask the monitor. */
	cb->type = UDI_X_DISPLAY_CONN_VGA;
	cb->status = UDI_X_DISPLAY_STATUS_UNKNOWN;
	cb->flags = rd->lit && !rd->dpms_off ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->width_mm = cb->height_mm = 0;
	cb->n_modes = 1;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = 1;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	return UDI_OK;
}

static udi_status_t
serve_modes(udi_x_display_modes_cb_t *cb)
{
	udi_x_display_mode_t *m = &cb->mode[0];

	if (cb->connector != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	cb->total = 1;
	cb->count = cb->start == 0;
	if (cb->count == 0)
		return UDI_OK;
	/* The VGA sends every line twice, 449 in all. Lists of 0.91 have no
	 * such modes, so this is only the size, without a timing. */
	udi_memset(m, 0, sizeof (*m));
	m->hdisplay = m->hsync_start = m->hsync_end = m->htotal = VG_WIDTH;
	m->vdisplay = m->vsync_start = m->vsync_end = m->vtotal = VG_HEIGHT;
	m->vrefresh_mhz = 70086;
	m->aspect = UDI_X_DISPLAY_ASPECT_4_3;
	m->flags = UDI_X_DISPLAY_MODE_PREFERRED;
	return UDI_OK;
}

/* ---- modeset ---------------------------------------------------------------- */

static udi_ubit32_t
fmt_bytes(udi_ubit8_t fmt)
{
	return fmt == UDI_X_DISPLAY_FMT_XRGB8888 ? 4 :
	       fmt == UDI_X_DISPLAY_FMT_RGB565 ? 2 : 0;
}

static void
modeset_lit(vg_rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0],
						 udi_x_display_modeset_cb_t);

	if (st == UDI_OK && !is_light(rd)) {
		udi_debug_printf("udi_vga: the mode is not in the registers\n");
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st == UDI_OK) {
		rd->lit = TRUE;
		rd->fmt = cb->format;
		cb->pitch = VG_WIDTH * fmt_bytes(cb->format);
		cb->pipe = 0;
	}
	q_done(rd, st);
}

static void
modeset_cleared(vg_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		q_done(rd, st);
		return;
	}
	s_light(rd);
	vm_run(rd, rd->regs, modeset_lit);
}

static void
modeset_set(vg_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK) {
		q_done(rd, st);
		return;
	}
	s_op(rd, OP_FILL4, 0, 0, VG_WIDTH * VG_HEIGHT / 4);
	vm_run(rd, rd->window, modeset_cleared);
}

static void
serve_modeset(vg_rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	udi_ubit32_t bytes = fmt_bytes(cb->format);

	if (cb->connector != 0) {
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		rd->lit = rd->dpms_off = FALSE;
		s_dark(rd);
		vm_run(rd, rd->regs, q_done);
		return;
	}
	if (bytes == 0 || cb->mode.hdisplay != VG_WIDTH ||
	    cb->mode.vdisplay != VG_HEIGHT || cb->width != VG_WIDTH ||
	    cb->height != VG_HEIGHT) {
		q_done(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (cb->fb_offset != 0 ||
	    (cb->pitch != 0 && cb->pitch != VG_WIDTH * bytes)) {
		q_done(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	/* until the new mode is there, no mode is */
	rd->lit = rd->dpms_off = FALSE;
	s_mode(rd);
	vm_run(rd, rd->regs, modeset_set);
}

/* ---- flush ------------------------------------------------------------------ */

/* v of 0 to 255 to the nearest of max + 1 levels */
#define LEVEL(v, max)	(((udi_ubit32_t)(v) * (max) + 127) / 255)

/* n of the client's pixels to colours of the palette */
static void
convert(udi_ubit8_t fmt, const udi_ubit8_t *from, udi_ubit8_t *to,
	udi_ubit32_t n)
{
	udi_ubit32_t r, g, b, v;

	for (; n > 0; n--) {
		if (fmt == UDI_X_DISPLAY_FMT_XRGB8888) {
			b = from[0];
			g = from[1];
			r = from[2];
			from += 4;
		} else {
			v = from[0] | (udi_ubit32_t)from[1] << 8;
			r = v >> 11;
			g = v >> 5 & 63;
			b = v & 31;
			r = r << 3 | r >> 2;
			g = g << 2 | g >> 4;
			b = b << 3 | b >> 2;
			from += 2;
		}
		*to++ = (udi_ubit8_t)(LEVEL(r, 7) << 5 | LEVEL(g, 7) << 2 |
				      LEVEL(b, 3));
	}
}

/* n bytes at mem from to place at in the window. Both have the same offset in
 * a 32-bit word. */
static void
s_copy(vg_rdata_t *rd, udi_ubit32_t at, udi_ubit32_t from, udi_ubit32_t n)
{
	udi_ubit32_t head = (0 - at) & 3, words;

	if (head > n)
		head = n;
	words = (n - head) / 4;
	if (head != 0)
		s_op(rd, OP_COPY, at, from, head);
	if (words != 0)
		s_op(rd, OP_COPY4, at + head, from + head, words);
	head += 4 * words;
	if (head != n)
		s_op(rd, OP_COPY, at + head, from + head, n - head);
}

/* Send the next rows, then go on. */
static void
flush_step(vg_rdata_t *rd, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0],
					       udi_x_display_flush_cb_t);
	udi_ubit8_t *mem = (udi_ubit8_t *)rd->mem;
	udi_ubit32_t to = VM_DATA, bytes = fmt_bytes(rd->fmt), at, i;
	udi_x_display_rect_t *r;

	if (st != UDI_OK) {
		q_done(rd, st);
		return;
	}
	for (i = 0; i < VM_ROWS && rd->fl_rect < cb->n_rects; i++) {
		r = &cb->rect[rd->fl_rect];
		at = (r->y + rd->fl_row) * VG_WIDTH + r->x;
		udi_buf_read(cb->data_buf, rd->fl_at, r->w * bytes,
			     mem + VM_ROW);
		convert(rd->fmt, mem + VM_ROW, mem + to + (at & 3), r->w);
		s_copy(rd, at, to + (at & 3), r->w);
		rd->fl_at += r->w * bytes;
		to += VG_WIDTH;		/* x + w is no more than that */
		if (++rd->fl_row == r->h) {
			rd->fl_row = 0;
			rd->fl_rect++;
		}
	}
	if (i == 0)
		q_done(rd, UDI_OK);
	else
		vm_run(rd, rd->window, flush_step);
}

static void
serve_flush(vg_rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_ubit32_t left, n, i;
	udi_x_display_rect_t *r;

	if (cb->connector != 0 || cb->n_rects == 0 ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (!rd->lit) {
		q_done(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	/* nobody can have drawn in a framebuffer that cannot be mapped */
	if (cb->data_buf == NULL) {
		q_done(rd, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	left = (udi_ubit32_t)cb->data_buf->buf_size;
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		n = (udi_ubit32_t)r->w * r->h * fmt_bytes(rd->fmt);
		if (n == 0 || (udi_ubit32_t)r->x + r->w > VG_WIDTH ||
		    (udi_ubit32_t)r->y + r->h > VG_HEIGHT || n > left) {
			q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		left -= n;
	}
	rd->fl_rect = rd->fl_row = rd->fl_at = 0;
	flush_step(rd, UDI_OK);
}

/* ---- control ------------------------------------------------------------------ */

static void
dpms_done(vg_rdata_t *rd, udi_status_t st)
{
	udi_boolean_t off = UDI_MCB(rd->q[0],
				    udi_x_display_ctrl_cb_t)->value != 0;

	if (st == UDI_OK && !off && !is_light(rd))
		st = UDI_STAT_HW_PROBLEM;
	if (st == UDI_OK)
		rd->dpms_off = off;
	q_done(rd, st);
}

static void
serve_ctrl(vg_rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	if (cb->connector != 0)
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
	else if (cb->op != UDI_X_DISPLAY_CTRL_DPMS)
		q_done(rd, UDI_STAT_NOT_SUPPORTED);
	else if (cb->value > 3)
		q_done(rd, UDI_STAT_NOT_UNDERSTOOD);
	else if (!rd->lit)
		q_done(rd, UDI_STAT_INVALID_STATE);
	else {
		if (cb->value != 0)
			s_dark(rd);
		else
			s_light(rd);
		vm_run(rd, rd->regs, dpms_done);
	}
}

static void
q_serve(vg_rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];

	switch (rd->qk[0]) {
	case Q_CONN:
		q_done(rd, serve_connector(rd, UDI_MCB(gcb,
					   udi_x_display_conn_cb_t)));
		break;
	case Q_MODES:
		q_done(rd, serve_modes(UDI_MCB(gcb,
					       udi_x_display_modes_cb_t)));
		break;
	case Q_MODESET:
		serve_modeset(rd, UDI_MCB(gcb, udi_x_display_modeset_cb_t));
		break;
	case Q_FLIP:			/* there is one buffer */
		q_done(rd, UDI_STAT_NOT_SUPPORTED);
		break;
	case Q_FLUSH:
		serve_flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		serve_ctrl(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
}

/* ---- udi_x_display provider ops -------------------------------------------- */

static void
vg_disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
vg_bind_req(udi_x_display_bind_cb_t *cb)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->fw_buf != NULL)		/* travels one way: ours to free */
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	rd->child_unbind = NULL;
	cb->max_req = VG_QLEN;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FLUSH_DATA;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;
	cb->fb_size = VG_WIDTH * VG_HEIGHT * 4;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = VG_WIDTH;
	cb->max_height = VG_HEIGHT;
	cb->pitch_align = 4;
	cb->vendor_id = cb->device_id = 0;
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->n_planes = 1;
	cb->fb_regset = UDI_X_DISPLAY_NO_REGSET;
	cb->fb_flags = 0;
	cb->reserved = 0;
	udi_x_display_bind_ack(cb, UDI_OK);
}

/* The picture stays. q[0] may be with the engine: it ends, and its q_done
 * sends the ack. The others are refused now. */
static void
vg_unbind_req(udi_x_display_bind_cb_t *cb)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

	rd->child_unbind = cb;
	q_terminate(rd, 1);
	child_unbind_try(rd);
}

static void
vg_connector_req(udi_x_display_conn_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
vg_modes_req(udi_x_display_modes_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
vg_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
vg_flip_req(udi_x_display_flip_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
vg_flush_req(udi_x_display_flush_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
vg_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

static void
vg_event_res(udi_x_display_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));	/* we send none; never reached */
}

/* ---- management ------------------------------------------------------------- */

static void
vg_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
vg_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		cb->attr_valid_length = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, VG_OPS_DISP);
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

/* The child is unbound, so nothing is in progress: leave the bus. */
static void
vg_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->bind_gcb == NULL ||
	    rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	udi_bus_unbind_req(UDI_MCB(rd->bind_gcb, udi_bus_bind_cb_t));
}

static void
vg_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	if (rd->regs != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->regs);
	if (rd->window != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->window);
	rd->regs = rd->window = UDI_NULL_PIO_HANDLE;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	rd->gcb = NULL;
	rd->bind_gcb = NULL;
	rd->unbind = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
vg_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind ------------------------------------------------------ */

static udi_cb_alloc_call_t bind_gcb_got;
static udi_mem_alloc_call_t bind_mem_got;
static udi_instance_attr_get_call_t bind_shift_got;
static udi_pio_map_call_t bind_regs_got, bind_window_got;

static void
bind_finish(vg_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *ev = rd->active_cb;

	rd->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t), st);
}

static void
vg_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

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
vg_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	vg_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);	/* no DMA on this device */
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, VG_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vg_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->gcb = new_cb;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	vg_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_instance_attr_get(bind_shift_got, gcb, "plat_reg_shift", 0,
			      rd->attr, sizeof (rd->attr));
}

static void
bind_shift_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	vg_rdata_t *rd = gcb->context;

	if (type == UDI_ATTR_UBIT32 && len == sizeof (rd->attr))
		rd->shift = UDI_ATTR32_GET(rd->attr);
	if (rd->shift > 3) {
		udi_debug_printf("udi_vga: registers 2^%u bytes apart\n",
				 (unsigned)rd->shift);
		bind_finish(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(bind_regs_got, gcb, VG_SET_REGS,
		    (udi_ubit32_t)VG_PORTS << rd->shift,
		    (udi_ubit32_t)VG_N_PORTS << rd->shift,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_regs_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	static const udi_ubit16_t one = 1;
	vg_rdata_t *rd = gcb->context;

	rd->regs = h;
	/* Pixels are bytes, but most go four at a time: the processor's own
	 * byte order keeps them as they are. */
	udi_pio_map(bind_window_got, gcb, VG_SET_WINDOW, 0, VG_WINDOW_LEN,
		    vm_list, NELEM(vm_list),
		    *(const udi_ubit8_t *)&one != 0 ? UDI_PIO_LITTLE_ENDIAN :
		    UDI_PIO_BIG_ENDIAN, 0, 0);
}

static void
probe_done(vg_rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && ((s_val(rd, 1) & 7) != 5 ||
			     (s_val(rd, 3) & 7) != 2)) {
		udi_debug_printf("udi_vga: no VGA (%02x, %02x)\n",
				 (unsigned)s_val(rd, 1),
				 (unsigned)s_val(rd, 3));
		st = UDI_STAT_CANNOT_BIND;
	}
	rd->misc = s_val(rd, 4);
	bind_finish(rd, st);
}

/* Is there a VGA? The sequencer's index keeps what is written, and leaves the
 * firmware's screen alone. */
static void
bind_window_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	vg_rdata_t *rd = gcb->context;

	rd->window = h;
	s_out(rd, P_SEQ, 5);
	s_in(rd, P_SEQ);
	s_out(rd, P_SEQ, 2);
	s_in(rd, P_SEQ);
	s_in(rd, P_MISC_R);
	vm_run(rd, rd->regs, probe_done);
}

static void
vg_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
vg_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- init ------------------------------------------------------------------ */

static udi_mgmt_ops_t vg_mgmt_ops = {
	vg_usage_ind,
	vg_enumerate_req,
	vg_devmgmt_req,
	vg_final_cleanup_req
};

static udi_bus_device_ops_t vg_bus_dev_ops = {
	vg_bus_channel_event_ind,
	vg_bus_bind_ack,
	vg_bus_unbind_ack,
	vg_intr_attach_ack,
	vg_intr_detach_ack
};

static udi_x_display_provider_ops_t vg_disp_ops = {
	vg_disp_channel_event_ind,
	vg_bind_req,
	vg_unbind_req,
	vg_connector_req,
	vg_modes_req,
	vg_modeset_req,
	vg_flip_req,
	vg_flush_req,
	vg_ctrl_req,
	vg_event_res
};

static udi_ubit8_t vg_flags[10] = { 0 };

static udi_primary_init_t vg_primary_init = {
	&vg_mgmt_ops,
	vg_flags,		/* mgmt op flags */
	0,			/* mgmt scratch */
	0,			/* enumeration attr list length */
	sizeof (vg_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t vg_ops_init_list[] = {
	{ VG_OPS_DEV, VG_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vg_bus_dev_ops, vg_flags },
	{ VG_OPS_DISP, VG_META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&vg_disp_ops, vg_flags },
	{ 0 }
};

static udi_cb_init_t vg_cb_init_list[] = {
	{ VG_CB_BUS_BIND, VG_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t vg_gcb_init_list[] = {
	{ VG_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&vg_primary_init,
	NULL,			/* secondary regions */
	vg_ops_init_list,
	vg_cb_init_list,
	vg_gcb_init_list,
	NULL			/* cb_select_list */
};
