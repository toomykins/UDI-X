/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI display driver for the Cirrus Logic GD5446 as QEMU emulates it
 * ("-device cirrus-vga", "-vga cirrus"): one udi_x_display connector with
 * a linear framebuffer. PROVENANCE.md has the sources and the limits.
 *
 * BAR0 is the video memory. BAR1 has the VGA registers 3C0-3DF at offset 0
 * and the BitBLT registers at 0x100, so the driver needs no legacy ports.
 * The chip scans out lines of at most 4088 bytes. A 1024 pixel mode
 * therefore exists in 16 bits only, and XRGB8888 ends at 800x600.
 *
 * All register access is a script in movable memory that one PIO trans list
 * interprets. Requests are served one at a time in order of arrival. There
 * is no interrupt, no vertical blank event and no EDID.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_X_DISPLAY_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_display.h>
#include <udi_x_display_edid.h>		/* the VESA timings */

/* indices of udiprops.txt and of the init tables */
#define META_BUS	1
#define META_DISP	2
#define OPS_BUS		1
#define OPS_DISP	2
#define CB_BUS_BIND	1
#define CB_GCB		2

/* ---- hardware ---------------------------------------------------------------- */

#define PCI_BARS	0x10
#define VENDOR_ID	0x1013
#define DEVICE_ID	0x00B8

#define REGS_LEN	0x200
#define VGA(port)	((port) - 0x3C0)	/* offset in BAR1 */
#define ATTR		VGA(0x3C0)	/* index and data in turn */
#define MISC_W		VGA(0x3C2)
#define SEQ		VGA(0x3C4)	/* index, data at + 1 */
#define PEL_MASK	VGA(0x3C6)	/* also the hidden DAC register */
#define DAC_INDEX	VGA(0x3C8)
#define DAC_DATA	VGA(0x3C9)
#define MISC_R		VGA(0x3CC)
#define GFX		VGA(0x3CE)
#define CRTC		VGA(0x3D4)
#define STATUS1		VGA(0x3DA)	/* a read makes ATTR expect an index */

#define MISC_COLOR	0x01		/* the CRTC is at 3D4, not at 3B4 */
#define MISC_RAM	0x02
#define MISC_CLOCK	0x0C
#define MISC_PAGE	0x20
#define MISC_NHSYNC	0x40
#define MISC_NVSYNC	0x80
#define ATTR_VIDEO	0x20		/* in the index: show the picture */

#define SR_UNLOCK	0x06		/* write 12 for the other SR >= 06 */
#define UNLOCKED	0x12
#define SR_MODE		0x07
#define SR_MODE_8	0x11
#define SR_MODE_16	0x17
#define SR_MODE_32	0x19
#define SR_DRAM		0x0F
#define DRAM_2BANKS	0x80
#define SR_CURSOR	0x12
#define SR_CONFIG	0x17
#define CONFIG_MMIO	0x44		/* BitBLT registers inside the memory */
#define GR_BANKING	0x0B
#define GR_BLT		0x31
#define BLT_RESET	0x04
#define CR_PART_ID	0x27
#define PART_GD5446	0xB8		/* bits 7:2; the others are the revision */

#define DAC_8		0x00		/* hidden DAC register */
#define DAC_565		0xC1
#define DAC_888		0xC5

#define PITCH_ALIGN	8
#define MAX_PITCH	0xFF8UL		/* nine bits of eight bytes */
#define MAX_VTOTAL	(1023 + 2)	/* ten bits, and the register has - 2 */
#define MAX_MODES	UDI_X_DMT_N

/* ---- register scripts ---------------------------------------------------------- */

/* mem: a word with the offset of the first entry, then the entries
 * { op, register, a, b }, then the data for OP_COPY. */
#define MEM_SIZE	16384
#define MEM_ENTRIES	16
#define MEM_DATA	2048
#define MAX_ENTRIES	((MEM_DATA - MEM_ENTRIES) / 16)

#define OP_END	0
#define OP_W8	1
#define OP_W16	2
#define OP_R8	3	/* into a */
#define OP_R32	4	/* into a */
#define OP_FILL	5	/* the byte a, b times into the same register */
#define OP_COPY	6	/* b bytes at mem + a to increasing addresses */
#define WANT	0x100	/* flag in b of OP_R8: a has to become b & 0xFF */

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
	NEXT_OP(20 + OP_W8), NEXT_OP(20 + OP_W16), NEXT_OP(20 + OP_R8),
	NEXT_OP(20 + OP_R32), NEXT_OP(20 + OP_FILL), NEXT_OP(20 + OP_COPY),
	{ UDI_PIO_END_IMM, B2, 1 },
	LABEL(20 + OP_W8),
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(L_FETCH),
	LABEL(20 + OP_W16),
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(L_FETCH),
	LABEL(20 + OP_R8),
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B1, R1 }, STM(R6, R2), BR(L_FETCH),
	LABEL(20 + OP_R32),
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(L_FETCH),
	LABEL(20 + OP_FILL),
	{ UDI_PIO_REP_OUT_IND, B1,
	  UDI_PIO_REP_ARGS(UDI_PIO_DIRECT, R2, 0, R1, 0, R3) },
	BR(L_FETCH),
	LABEL(20 + OP_COPY),
	{ UDI_PIO_REP_OUT_IND, B1,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) },
	BR(L_FETCH),
	LABEL(20 + OP_END),
	{ UDI_PIO_END_IMM, B2, 0 }
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state --------------------------------------------------------------------- */

typedef struct {
	udi_x_display_mode_t mode;
	udi_ubit32_t	pitch, offset;
	udi_ubit8_t	format;
} scanout_t;

/* max_req at bind_ack */
#define QUEUE		8

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb;
	udi_mgmt_cb_t	*unbind;
	udi_pio_handle_t cfg, regs, fb;
	udi_ubit32_t	*mem;
	udi_boolean_t	running;		/* the bind has succeeded */

	/* the script that is being built or running */
	udi_ubit16_t	n;
	void		(*done)(void *rdata, udi_status_t st);

	udi_ubit8_t	misc, config;		/* what the firmware left there */
	udi_ubit8_t	revision;
	udi_ubit32_t	vram;
	udi_ubit16_t	max_w, max_h;
	udi_ubit8_t	n_modes;
	udi_x_display_mode_t modes[MAX_MODES];

	udi_boolean_t	lit;			/* cur is set */
	udi_boolean_t	asleep;			/* but dark, by DPMS */
	scanout_t	cur, new_scan;

	/* q[0] is being served */
	udi_cb_t	*q[QUEUE];
	udi_ubit8_t	kind[QUEUE];
	udi_ubit8_t	q_n;
	udi_x_display_bind_cb_t *child_unbind;	/* waits for q[0] */

	/* flush in progress: the next row and its place in the data */
	udi_ubit32_t	fl_rect, fl_row, fl_at;
} rdata_t;

typedef void done_op_t(void *rdata, udi_status_t st);

/* ---- building and running scripts ----------------------------------------------- */

static void
op(rdata_t *rd, udi_ubit32_t what, udi_ubit32_t reg, udi_ubit32_t a,
   udi_ubit32_t b)
{
	udi_ubit32_t *e = rd->mem + MEM_ENTRIES / 4 + 4 * rd->n;

	udi_assert(rd->n < MAX_ENTRIES);
	e[0] = what;
	e[1] = reg;
	e[2] = a;
	e[3] = b;
	rd->n++;
}

/* what the read in entry i returned */
static udi_ubit32_t
value(rdata_t *rd, udi_ubit32_t i)
{
	return rd->mem[MEM_ENTRIES / 4 + 4 * i + 2];
}

/* Write an indexed register. The data port follows the index port, so one
 * 16-bit write does both. */
static void
put(rdata_t *rd, udi_ubit32_t port, udi_ubit32_t index, udi_ubit32_t v)
{
	op(rd, OP_W16, port, index | (v & 0xFF) << 8, 0);
}

/* Read one. b is 0, or WANT + the value that it must have. */
static void
get(rdata_t *rd, udi_ubit32_t port, udi_ubit32_t index, udi_ubit32_t b)
{
	op(rd, OP_W8, port, index, 0);
	op(rd, OP_R8, port + 1, 0, b);
}

static void
script_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *e = rd->mem + MEM_ENTRIES / 4;

	(void)buf;
	if (st == UDI_OK && result != 0)
		st = UDI_STAT_HW_PROBLEM;
	for (; st == UDI_OK && e[0] != OP_END; e += 4)
		if (e[0] == OP_R8 && (e[3] & WANT) && e[2] != (e[3] & 0xFF)) {
			udi_debug_printf("udi_cirrus: register %03x reads %02x, "
					 "not %02x\n", (unsigned)(0x3C0 + e[1]),
					 (unsigned)e[2], (unsigned)(e[3] & 0xFF));
			st = UDI_STAT_HW_PROBLEM;
		}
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

/* ---- modes ------------------------------------------------------------------------- */

static udi_ubit32_t
bytes_per_pixel(udi_ubit8_t format)
{
	return format == UDI_X_DISPLAY_FMT_XRGB8888 ? 4 :
	       format == UDI_X_DISPLAY_FMT_RGB565 ? 2 : 0;
}

static udi_ubit32_t
default_pitch(udi_ubit32_t width, udi_ubit32_t bytes)
{
	return (width * bytes + PITCH_ALIGN - 1) & ~(udi_ubit32_t)(PITCH_ALIGN - 1);
}

/* Do the timings fit the CRTC's fields? Characters have eight pixels. */
static int
timing_ok(const udi_x_display_mode_t *m)
{
	return udi_x_mode_sane(m) && m->hdisplay % 8 == 0 && m->hskew == 0 &&
	       !(m->flags & (UDI_X_DISPLAY_MODE_INTERLACE | UDI_X_DISPLAY_MODE_DBLSCAN)) &&
	       m->htotal / 8 >= 5 && m->htotal / 8 - 5 <= 0xFF &&
	       m->hsync_start / 8 <= 0xFF && m->hsync_end / 8 > m->hsync_start / 8 &&
	       m->hsync_end / 8 - m->hsync_start / 8 < 32 &&
	       m->vtotal >= 2 && m->vtotal <= MAX_VTOTAL && m->vsync_start <= 1023 &&
	       m->vsync_end - m->vsync_start < 16;
}

static void
build_modes(rdata_t *rd)
{
	udi_x_display_mode_t m;
	int i, n;

	/* There is no EDID to parse. These keep the compiler quiet about the
	 * unused functions of the header. */
	(void)udi_x_edid_valid;
	(void)udi_x_edid_modes;

	/* 800x600 is the largest mode in both pixel formats. A client that
	 * takes the preferred mode must not have to know that. */
	rd->modes[0] = *udi_x_dmt_find(800, 600);
	rd->modes[0].flags |= UDI_X_DISPLAY_MODE_PREFERRED;
	n = 1;
	for (i = 0; i < UDI_X_DMT_N; i++) {
		m = udi_x_dmt[i];
		if (timing_ok(&m) && m.hdisplay * 2UL <= MAX_PITCH &&
		    default_pitch(m.hdisplay, 2) * m.vdisplay <= rd->vram)
			n = udi_x_mode_add(rd->modes, n, MAX_MODES, &m);
	}
	rd->n_modes = (udi_ubit8_t)n;
	for (i = 0; i < n; i++) {
		if (rd->modes[i].hdisplay > rd->max_w)
			rd->max_w = rd->modes[i].hdisplay;
		if (rd->modes[i].vdisplay > rd->max_h)
			rd->max_h = rd->modes[i].vdisplay;
	}
}

/* ---- the register scripts of the display -------------------------------------------- */

/* The picture's first four bytes. */
static void
s_start(rdata_t *rd, const scanout_t *s)
{
	udi_ubit32_t at = s->offset / 4;

	put(rd, CRTC, 0x0C, at >> 8);
	put(rd, CRTC, 0x0D, at);
	/* Full memory addressing, extended blanking, pitch bit 8, start bits
	 * 16, 17 and 18. The 19th is alone in the overlay register. */
	put(rd, CRTC, 0x1B, 0x22 | (s->pitch / 8 >> 8 & 1) << 4 |
	    (at >> 16 & 1) | (at >> 17 & 3) << 2);
	put(rd, CRTC, 0x1D, (at >> 19 & 1) << 7);
}

/* The hidden DAC register shares its address with the pixel mask. The fourth
 * read of the mask in a row uncovers it for one access. Any access to another
 * DAC register starts the count again. */
static void
s_hidden_dac(rdata_t *rd)
{
	int i;

	op(rd, OP_R8, DAC_INDEX, 0, 0);
	for (i = 0; i < 4; i++)
		op(rd, OP_R8, PEL_MASK, 0, 0);
}

/* What stops the framebuffer from being plain memory: a BitBLT that waits for
 * data takes every write, the BitBLT registers can cover the last bytes, and
 * the extended write modes change what is written. */
static void
s_plain_memory(rdata_t *rd)
{
	put(rd, SEQ, SR_UNLOCK, UNLOCKED);
	put(rd, SEQ, SR_CONFIG, rd->config & ~(udi_ubit32_t)CONFIG_MMIO);
	put(rd, GFX, GR_BLT, BLT_RESET);
	put(rd, GFX, GR_BLT, 0);
	put(rd, GFX, GR_BANKING, 0);
}

/*
 * Program a scanout from scratch. If it is to be dark, show the memory in
 * eight bits with a black palette. The attribute controller could blank the
 * screen, but QEMU 8.2 then writes zeros over the video memory.
 */
static void
s_program(rdata_t *rd, const scanout_t *s, udi_boolean_t dark)
{
	const udi_x_display_mode_t *m = &s->mode;
	const udi_ubit32_t hd = m->hdisplay / 8 - 1, ht = m->htotal / 8 - 5;
	const udi_ubit32_t hbe = m->htotal / 8 - 1, vbe = m->vtotal - 1;
	const udi_ubit32_t vd = m->vdisplay - 1, vt = m->vtotal - 2;
	const udi_ubit32_t vs = m->vsync_start;
	udi_ubit32_t misc = (rd->misc & MISC_CLOCK) | MISC_COLOR | MISC_RAM | MISC_PAGE;
	udi_ubit32_t depth = SR_MODE_8, dac = DAC_8, i;

	if (!dark) {
		depth = s->format == UDI_X_DISPLAY_FMT_XRGB8888 ? SR_MODE_32 : SR_MODE_16;
		dac = s->format == UDI_X_DISPLAY_FMT_XRGB8888 ? DAC_888 : DAC_565;
	}
	if (m->flags & UDI_X_DISPLAY_MODE_NHSYNC)
		misc |= MISC_NHSYNC;
	if (m->flags & UDI_X_DISPLAY_MODE_NVSYNC)
		misc |= MISC_NVSYNC;

	s_plain_memory(rd);
	put(rd, SEQ, 0x00, 0x01);		/* hold the sequencer */
	put(rd, SEQ, 0x01, 0x21);		/* eight dots, screen off */
	op(rd, OP_W8, MISC_W, misc, 0);
	put(rd, SEQ, 0x02, 0x0F);		/* write all planes */
	put(rd, SEQ, 0x03, 0x00);
	put(rd, SEQ, 0x04, 0x0E);		/* chained, all of the memory */
	put(rd, SEQ, SR_MODE, depth);
	put(rd, SEQ, SR_CURSOR, 0x00);		/* no cursor, visible palette */
	put(rd, SEQ, 0x00, 0x03);

	/* No set/reset, rotation or bit mask; graphics at A0000. */
	for (i = 0; i <= 4; i++)
		put(rd, GFX, i, 0x00);
	put(rd, GFX, 0x05, 0x40);
	put(rd, GFX, 0x06, 0x05);
	put(rd, GFX, 0x07, 0x0F);
	put(rd, GFX, 0x08, 0xFF);
	put(rd, GFX, 0x09, 0x00);
	put(rd, GFX, 0x0A, 0x00);

	put(rd, CRTC, 0x11, 0x20 | (m->vsync_end & 0x0F));	/* unlocks 00-07 */
	put(rd, CRTC, 0x00, ht);
	put(rd, CRTC, 0x01, hd);
	put(rd, CRTC, 0x02, hd);
	put(rd, CRTC, 0x03, 0x80 | (hbe & 0x1F));
	put(rd, CRTC, 0x04, m->hsync_start / 8);
	put(rd, CRTC, 0x05, (hbe & 0x20) << 2 | (m->hsync_end / 8 & 0x1F));
	put(rd, CRTC, 0x06, vt);
	put(rd, CRTC, 0x07, (vt >> 8 & 1) | (vd >> 8 & 1) << 1 | (vs >> 8 & 1) << 2 |
	    (vd >> 8 & 1) << 3 | 0x10 | (vt >> 9 & 1) << 5 | (vd >> 9 & 1) << 6 |
	    (vs >> 9 & 1) << 7);
	put(rd, CRTC, 0x08, 0x00);
	/* The line compare value in 07, 09 and 18 is 3FF: no split screen. */
	put(rd, CRTC, 0x09, 0x40 | (vd >> 9 & 1) << 5);
	put(rd, CRTC, 0x0A, 0x20);			/* no text cursor */
	put(rd, CRTC, 0x0B, 0x00);
	put(rd, CRTC, 0x0E, 0x00);
	put(rd, CRTC, 0x0F, 0x00);
	put(rd, CRTC, 0x10, vs);
	put(rd, CRTC, 0x12, vd);
	put(rd, CRTC, 0x13, s->pitch / 8);
	put(rd, CRTC, 0x14, 0x00);
	put(rd, CRTC, 0x15, vd);
	put(rd, CRTC, 0x16, vbe);
	put(rd, CRTC, 0x17, 0xC3);
	put(rd, CRTC, 0x18, 0xFF);
	put(rd, CRTC, 0x19, 0x00);
	put(rd, CRTC, 0x1A, (hbe >> 6 & 3) << 4 | (vbe >> 8 & 3) << 6);
	s_start(rd, s);

	op(rd, OP_R8, DAC_INDEX, 0, 0);
	op(rd, OP_W8, PEL_MASK, 0xFF, 0);
	if (dark) {
		op(rd, OP_W8, DAC_INDEX, 0, 0);
		op(rd, OP_FILL, DAC_DATA, 0, 3 * 256);
	}
	s_hidden_dac(rd);
	op(rd, OP_W8, PEL_MASK, dac, 0);

	/* Attribute registers 10 to 14. ATTR_VIDEO stays set all the time. The
	 * 16 colours before them cannot be written that way, and no mode here
	 * uses them for anything but black. */
	op(rd, OP_R8, STATUS1, 0, 0);
	for (i = 0x10; i <= 0x14; i++) {
		op(rd, OP_W8, ATTR, ATTR_VIDEO | i, 0);
		op(rd, OP_W8, ATTR, i == 0x10 ? 0x41 : i == 0x12 ? 0x0F : 0, 0);
	}
	put(rd, SEQ, 0x01, 0x01);			/* screen on */

	/* Has the chip taken it? */
	get(rd, SEQ, SR_MODE, WANT | depth);
	get(rd, CRTC, 0x01, WANT | hd);
	get(rd, CRTC, 0x12, WANT | (vd & 0xFF));
	get(rd, CRTC, 0x13, WANT | (s->pitch / 8 & 0xFF));
	s_hidden_dac(rd);
	op(rd, OP_R8, PEL_MASK, 0, WANT | dac);
}

/* ---- client requests ------------------------------------------------------------------ */

enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

/* Answer a request. The fields of a successful one are already set. */
static void
ack(udi_cb_t *gcb, udi_ubit8_t kind, udi_status_t st)
{
	udi_x_display_flush_cb_t *f;

	switch (kind) {
	case Q_CONN:
		UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = NULL;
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

static void serve(rdata_t *rd);

/* q[0] is done: answer it and go on. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	udi_ubit8_t kind = rd->kind[0];
	udi_x_display_bind_cb_t *u = rd->child_unbind;
	int i;

	rd->q_n--;
	for (i = 0; i < rd->q_n; i++) {
		rd->q[i] = rd->q[i + 1];
		rd->kind[i] = rd->kind[i + 1];
	}
	ack(gcb, kind, st);
	if (u != NULL) {			/* unbind_req has emptied the rest */
		rd->child_unbind = NULL;
		udi_x_display_unbind_ack(u);
	} else if (rd->q_n > 0)
		serve(rd);
}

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
	if (rd->q_n == 1)
		serve(rd);
}

static udi_status_t
connector(rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	cb->type = UDI_X_DISPLAY_CONN_VIRTUAL;
	cb->status = UDI_X_DISPLAY_CONNECTED;
	cb->flags = rd->lit && !rd->asleep ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->width_mm = cb->height_mm = 0;
	cb->n_modes = rd->n_modes;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = 1;				/* the list never changes */
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	return UDI_OK;
}

static udi_status_t
modes(rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	int i;

	cb->count = 0;
	cb->total = rd->n_modes;
	for (i = cb->start; i < rd->n_modes && cb->count < UDI_X_DISPLAY_MODES_PER_CB; i++)
		cb->mode[cb->count++] = rd->modes[i];
	return UDI_OK;
}

/* Is there video memory for this picture, at an address the chip can do? */
static udi_status_t
place_ok(rdata_t *rd, const scanout_t *s)
{
	const udi_ubit32_t line = s->mode.hdisplay * bytes_per_pixel(s->format);

	if (s->pitch < line || s->pitch > MAX_PITCH || s->pitch % PITCH_ALIGN != 0 ||
	    s->offset % 4 != 0 || s->offset > rd->vram ||
	    (s->mode.vdisplay - 1UL) * s->pitch + line > rd->vram - s->offset)
		return UDI_STAT_INVALID_STATE;
	return UDI_OK;
}

static void
modeset_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_modeset_cb_t);

	rd->lit = FALSE;
	rd->asleep = FALSE;
	if (st == UDI_OK && !(cb->flags & UDI_X_DISPLAY_MODESET_OFF)) {
		rd->lit = TRUE;
		rd->cur = rd->new_scan;
		cb->pitch = rd->cur.pitch;
		cb->pipe = 0;
	}
	finish(rd, st);
}

/* The functions that start a request return its status, or RUNNING if a script
 * has been started and will finish it. No UDI status has this value. */
#define RUNNING		0xFFFFU

static udi_status_t
modeset(rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	scanout_t *s = &rd->new_scan;
	const udi_ubit32_t bytes = bytes_per_pixel(cb->format);
	udi_status_t st;

	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		/* dark, in whatever size there is */
		if (rd->lit)
			*s = rd->cur;
		else {
			s->mode = rd->modes[0];
			s->pitch = default_pitch(s->mode.hdisplay, 2);
			s->offset = 0;
		}
	} else {
		if (bytes == 0 || !timing_ok(&cb->mode) ||
		    cb->width != cb->mode.hdisplay || cb->height != cb->mode.vdisplay ||
		    cb->width > rd->max_w || cb->height > rd->max_h ||
		    cb->width * bytes > MAX_PITCH)
			return UDI_STAT_NOT_SUPPORTED;
		s->mode = cb->mode;
		s->format = cb->format;
		s->offset = cb->fb_offset;
		s->pitch = cb->pitch != 0 ? cb->pitch : default_pitch(cb->width, bytes);
		if ((st = place_ok(rd, s)) != UDI_OK)
			return st;
	}
	s_program(rd, s, (cb->flags & UDI_X_DISPLAY_MODESET_OFF) != 0);
	run(rd, rd->regs, modeset_done);
	return RUNNING;
}

static void
flip_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flip_cb_t);

	if (st == UDI_OK)
		rd->cur.offset = cb->fb_offset;
	/* no frame counter, and no clock in the environment yet */
	cb->frame_lo = cb->frame_hi = 0;
	cb->time.sec = cb->time.nsec = 0;
	cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	finish(rd, st);
}

static udi_status_t
flip(rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	udi_status_t st;

	if (!rd->lit)
		return UDI_STAT_INVALID_STATE;
	rd->new_scan = rd->cur;
	rd->new_scan.offset = cb->fb_offset;
	if ((st = place_ok(rd, &rd->new_scan)) != UDI_OK)
		return st;
	s_start(rd, &rd->new_scan);
	run(rd, rd->regs, flip_done);
	return RUNNING;
}

/* Copy as many rows of the client's data as fit in the script's memory. The
 * data is a string of bytes in the framebuffer's order, so it goes there in
 * bytes: on no host may the environment swap it. */
static void
flush_step(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flush_cb_t);
	const udi_ubit32_t bytes = bytes_per_pixel(rd->cur.format);
	udi_ubit32_t row, data = MEM_DATA;
	const udi_x_display_rect_t *r;

	if (st != UDI_OK || rd->fl_rect == cb->n_rects) {
		finish(rd, st);
		return;
	}
	rd->n = 0;
	while (rd->fl_rect < cb->n_rects) {
		r = &cb->rect[rd->fl_rect];
		row = r->w * bytes;
		if (row > MEM_SIZE - data || rd->n == MAX_ENTRIES - 1)
			break;
		udi_buf_read(cb->data_buf, rd->fl_at, row, (char *)rd->mem + data);
		op(rd, OP_COPY, rd->cur.offset + (r->y + rd->fl_row) * rd->cur.pitch +
		   r->x * bytes, data, row);
		rd->fl_at += row;
		data += row;
		if (++rd->fl_row == r->h) {
			rd->fl_row = 0;
			rd->fl_rect++;
		}
	}
	run(rd, rd->fb, flush_step);
}

static udi_status_t
flush(rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	const udi_ubit32_t bytes = bytes_per_pixel(rd->cur.format);
	const udi_x_display_rect_t *r;
	udi_ubit32_t i, need = 0;

	if (cb->n_rects == 0 || cb->n_rects > UDI_X_DISPLAY_MAX_RECTS)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (!rd->lit)
		return UDI_STAT_INVALID_STATE;
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 ||
		    (udi_ubit32_t)r->x + r->w > rd->cur.mode.hdisplay ||
		    (udi_ubit32_t)r->y + r->h > rd->cur.mode.vdisplay)
			return UDI_STAT_NOT_UNDERSTOOD;
		need += r->w * bytes * r->h;	/* at most the video memory */
	}
	if (cb->data_buf == NULL)
		return UDI_OK;			/* the client drew in place */
	if (cb->data_buf->buf_size < need)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->fl_rect = rd->fl_row = rd->fl_at = 0;
	flush_step(rd, UDI_OK);
	return RUNNING;
}

static void
dpms_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	if (st == UDI_OK)
		rd->asleep = UDI_MCB(rd->q[0], udi_x_display_ctrl_cb_t)->value != 0;
	finish(rd, st);
}

static udi_status_t
control(rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	if (cb->op != UDI_X_DISPLAY_CTRL_DPMS)
		return UDI_STAT_NOT_SUPPORTED;
	if (cb->value > 3)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (!rd->lit)
		return UDI_STAT_INVALID_STATE;
	s_program(rd, &rd->cur, cb->value != 0);
	run(rd, rd->regs, dpms_done);
	return RUNNING;
}

/* Start q[0]. */
static void
serve(rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];
	udi_ubit8_t conn;
	udi_status_t st;

	rd->n = 0;
	switch (rd->kind[0]) {
	case Q_CONN:
		conn = UDI_MCB(gcb, udi_x_display_conn_cb_t)->connector;
		st = conn ? UDI_STAT_NOT_UNDERSTOOD :
		     connector(rd, UDI_MCB(gcb, udi_x_display_conn_cb_t));
		break;
	case Q_MODES:
		conn = UDI_MCB(gcb, udi_x_display_modes_cb_t)->connector;
		st = conn ? UDI_STAT_NOT_UNDERSTOOD :
		     modes(rd, UDI_MCB(gcb, udi_x_display_modes_cb_t));
		break;
	case Q_MODESET:
		conn = UDI_MCB(gcb, udi_x_display_modeset_cb_t)->connector;
		st = conn ? UDI_STAT_NOT_UNDERSTOOD :
		     modeset(rd, UDI_MCB(gcb, udi_x_display_modeset_cb_t));
		break;
	case Q_FLIP:
		conn = UDI_MCB(gcb, udi_x_display_flip_cb_t)->connector;
		st = conn ? UDI_STAT_NOT_UNDERSTOOD :
		     flip(rd, UDI_MCB(gcb, udi_x_display_flip_cb_t));
		break;
	case Q_FLUSH:
		conn = UDI_MCB(gcb, udi_x_display_flush_cb_t)->connector;
		st = conn ? UDI_STAT_NOT_UNDERSTOOD :
		     flush(rd, UDI_MCB(gcb, udi_x_display_flush_cb_t));
		break;
	default:
		conn = UDI_MCB(gcb, udi_x_display_ctrl_cb_t)->connector;
		st = conn ? UDI_STAT_NOT_UNDERSTOOD :
		     control(rd, UDI_MCB(gcb, udi_x_display_ctrl_cb_t));
		break;
	}
	if (st != RUNNING)
		finish(rd, st);
}

/* ---- udi_x_display provider ----------------------------------------------------------- */

static void
disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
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
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA |
		   UDI_X_DISPLAY_CAP_FLIP;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;
	cb->fb_size = rd->vram;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = rd->max_w;
	cb->max_height = rd->max_h;
	cb->pitch_align = PITCH_ALIGN;
	cb->vendor_id = VENDOR_ID;
	cb->device_id = DEVICE_ID;
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = UDI_PCI_BAR_0;
	cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	cb->n_planes = 1;
	cb->reserved = 0;
	udi_x_display_bind_ack(cb, st);
}

/* The screen keeps its picture. A script that is running ends first. */
static void
unbind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (rd->q_n == 0) {
		udi_x_display_unbind_ack(cb);
		return;
	}
	rd->child_unbind = cb;
	while (rd->q_n > 1) {
		rd->q_n--;
		ack(rd->q[rd->q_n], rd->kind[rd->q_n], UDI_STAT_TERMINATED);
	}
}

static void
connector_req(udi_x_display_conn_cb_t *cb)
{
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
	udi_cb_free(UDI_GCB(cb));		/* n_ind is 0: never sent */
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
plain_memory_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	if (st == UDI_OK) {
		build_modes(rd);
		udi_debug_printf("udi_cirrus: GD5446 revision %u, %u KiB, %u modes\n",
				 (unsigned)rd->revision, (unsigned)(rd->vram >> 10),
				 (unsigned)rd->n_modes);
		rd->running = TRUE;
	}
	bind_finish(rd, st);
}

static void
fb_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->fb = h;
	/* A client may draw before it sets a mode. */
	rd->n = 0;
	s_plain_memory(rd);
	get(rd, SEQ, SR_UNLOCK, WANT | UNLOCKED);
	run(rd, rd->regs, plain_memory_done);
}

static void
probe_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	const udi_ubit32_t part = value(rd, 4), dram = value(rd, 6);

	if (st == UDI_OK && (part & 0xFC) != PART_GD5446) {
		udi_debug_printf("udi_cirrus: part ID %02x is not a GD5446\n",
				 (unsigned)part);
		st = UDI_STAT_CANNOT_BIND;
	}
	/* The width of the memory's data path says how large a bank is. */
	rd->vram = (dram & 0x18) == 0 ? 0 :
		   (256UL << 10 << (dram >> 3 & 3)) << (dram & DRAM_2BANKS ? 1 : 0);
	if (st == UDI_OK && rd->vram < (1UL << 20)) {
		udi_debug_printf("udi_cirrus: %u KiB of video memory\n",
				 (unsigned)(rd->vram >> 10));
		st = UDI_STAT_CANNOT_BIND;
	}
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->revision = (udi_ubit8_t)(part & 3);
	rd->config = (udi_ubit8_t)value(rd, 8);
	udi_pio_map(fb_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0, rd->vram, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
misc_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->misc = (udi_ubit8_t)value(rd, 0);
	/* After a reset the CRTC is at its monochrome address, outside BAR1. */
	rd->n = 0;
	op(rd, OP_W8, MISC_W, rd->misc | MISC_COLOR, 0);
	op(rd, OP_W16, SEQ, SR_UNLOCK | UNLOCKED << 8, 0);
	op(rd, OP_R8, STATUS1, 0, 0);
	get(rd, CRTC, CR_PART_ID, 0);
	get(rd, SEQ, SR_DRAM, 0);
	get(rd, SEQ, SR_CONFIG, 0);
	run(rd, rd->regs, probe_done);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	rd->n = 0;
	op(rd, OP_R8, MISC_R, 0, 0);
	run(rd, h, misc_done);
}

static void
bars_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	/* The first GD5446 revision has no register BAR. */
	if (st == UDI_OK && (!value(rd, 0) || (value(rd, 0) & 1) ||
			     !value(rd, 1) || (value(rd, 1) & 1))) {
		udi_debug_printf("udi_cirrus: BARs %08x and %08x\n",
				 (unsigned)value(rd, 0), (unsigned)value(rd, 1));
		st = UDI_STAT_CANNOT_BIND;
	}
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	udi_pio_map(regs_mapped, rd->bus_gcb, UDI_PCI_BAR_1, 0, REGS_LEN, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	rd->n = 0;
	op(rd, OP_R32, PCI_BARS, 0, 0);
	op(rd, OP_R32, PCI_BARS + 4, 0, 0);
	run(rd, h, bars_done);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	((rdata_t *)gcb->context)->mem = mem;
	udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, 256, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	new_cb->context = gcb->context;
	((rdata_t *)gcb->context)->io_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, MEM_SIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_finish(rd, st);
		return;
	}
	udi_dma_constraints_free(constraints);		/* the chip has no DMA */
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
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The chip has no interrupt, so these two are never called. */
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

/* The child is unbound by now, so no script is running. */
static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (mgmt_op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->running = FALSE;
	rd->unbind = cb;
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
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
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
