/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI display driver for the ATI Rage 128 Pro (1002:5046) and the Radeon VE
 * (RV100, 1002:5159) as QEMU emulates them ("-device ati-vga"): one
 * udi_x_display connector with a linear framebuffer, the monitor's EDID and
 * the vertical blank interrupt. PROVENANCE.md has the sources and the limits.
 *
 * BAR0 is the video memory and BAR2 has the registers. Both chips have the
 * same CRTC registers. They differ in the pins that lead to the monitor's I2C
 * lines (DDC).
 *
 * All register access is a script in movable memory that one PIO trans list
 * interprets. Requests are served one at a time in order of arrival. A flip
 * is done at the next vertical blank. The interrupt is only on while a flip
 * waits or the client wants the events.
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

/* indices of udiprops.txt and of the init tables */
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

/* ---- hardware ---------------------------------------------------------------- */

#define ID_RAGE128	0x50461002UL
#define ID_RV100	0x51591002UL
#define PCI_BARS	0x10

#define REGS_LEN	0x400
#define GEN_INT_CNTL	0x040
#define GEN_INT_STATUS	0x044		/* write 1 to clear */
#define  INT_VBLANK	0x001
#define  INT_CRTC	0x007		/* also a line and the sync pulse */
#define CRTC_GEN_CNTL	0x050
#define  GEN_8BPP	0x00000200UL
#define  GEN_16BPP	0x00000400UL
#define  GEN_32BPP	0x00000600UL
#define  GEN_EXT_DISP	0x01000000UL	/* this CRTC, not the VGA one */
#define  GEN_ENABLE	0x02000000UL
#define CRTC_EXT_CNTL	0x054
#define  EXT_LINEAR	0x00000048UL	/* no VGA addressing, wide counters */
#define  EXT_HSYNC_OFF	0x00000100UL
#define  EXT_VSYNC_OFF	0x00000200UL
#define  EXT_CRT_ON	0x00008000UL
#define DAC_CNTL	0x058
#define  DAC_NORMAL	0xFF000102UL	/* no pixel mask, 8 bits, PS/2 levels */
#define GPIO_DVI_DDC	0x064
#define GPIO_MONID	0x068
#define PALETTE_INDEX	0x0B0
#define PALETTE_DATA	0x0B4
#define CONFIG_CNTL	0x0E0
#define  CONFIG_SWAP	0x0000000FUL	/* byte swapping of both apertures */
#define CONFIG_MEMSIZE	0x0F8
#define CRTC_H_TOTAL	0x200		/* total, and displayed << 16 */
#define CRTC_H_SYNC	0x204		/* start, and width << 16 */
#define CRTC_V_TOTAL	0x208
#define CRTC_V_SYNC	0x20C
#define  SYNC_NEGATIVE	0x00800000UL
#define CRTC_OFFSET	0x224
#define CRTC_OFFSET_CTL	0x228
#define  FLIP_AT_HSYNC	0x00010000UL	/* do not wait for the blank */
#define CRTC_PITCH	0x22C

/* Four bits per GPIO line, eight apart. DDC pulls a line low by enabling its
 * output, which stays 0. */
#define GPIO_LEVEL(n)	(0x00000100UL << (n))
#define GPIO_LOW(n)	(0x00010000UL << (n))
#define GPIO_MASK(n)	(0x01000000UL << (n))

#define PITCH_ALIGN	64		/* eight pixels, and the Radeon's 64 bytes */
#define MAX_PITCH	(1023UL * 8)	/* pixels */
#define MAX_SIZE	2048		/* pixels, both ways */
#define MIN_VRAM	(4UL << 20)
#define MAX_VRAM	(64UL << 20)	/* what the start address can reach */
#define MAX_START_LINE	12000UL		/* QEMU goes to line 0 beyond this one */
#define MAX_MODES	24
#define FLIP_TIMEOUT	250000000UL	/* ns: many frames */
#define EDID_TRIES	3
#define DDC_ADDRESS	0xA0		/* of the EDID; | 1 to read */

/* ---- register scripts ---------------------------------------------------------- */

/* mem: a word with the offset of the first entry, then the entries
 * { op, register, a, b }, then the data for OP_PALETTE and OP_COPY. */
#define MEM_SIZE	16384
#define MEM_ENTRIES	16
#define MEM_DATA	2048
#define MAX_ENTRIES	((MEM_DATA - MEM_ENTRIES) / 16)

#define OP_END		0
#define OP_WRITE	1
#define OP_READ		2	/* into a */
#define OP_LINE		3	/* one step on the I2C bus, see below */
#define OP_PALETTE	4	/* b words at mem + a into the same register */
#define OP_COPY		5	/* b bytes at mem + a to increasing addresses */

/* OP_LINE writes a, waits 5 us, and reads the register back into a. If b is
 * not 0 it then waits until one of these bits is set, because a slow monitor
 * may hold the clock. If that takes over a millisecond, the script ends. */
#define LINE_POLLS	200
#define END_BAD_OP	1
#define END_STUCK	2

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
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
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
	NEXT_OP(20 + OP_WRITE), NEXT_OP(20 + OP_READ), NEXT_OP(20 + OP_LINE),
	NEXT_OP(20 + OP_PALETTE), NEXT_OP(20 + OP_COPY),
	ENDI(END_BAD_OP),
	LABEL(20 + OP_WRITE),
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(L_FETCH),
	LABEL(20 + OP_READ),
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(L_FETCH),
	LABEL(20 + OP_LINE),
	{ UDI_PIO_OUT_IND + R2, B4, R1 },
	IMM(R4, LINE_POLLS),
	LABEL(9),
	{ UDI_PIO_DELAY, 0, 5 },
	{ UDI_PIO_IN_IND + R5, B4, R1 }, STM(R6, R5),
	SKIPNZ(R3), BR(L_FETCH),
	{ UDI_PIO_AND + R5, B4, R3 },
	SKIPZ(R5), BR(L_FETCH),
	ADDI(R4, MINUS(1)),
	SKIPZ(R4), BR(9),
	ENDI(END_STUCK),
	LABEL(20 + OP_PALETTE),
	{ UDI_PIO_REP_OUT_IND, B4,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 0, R3) },
	BR(L_FETCH),
	LABEL(20 + OP_COPY),
	{ UDI_PIO_REP_OUT_IND, B1,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) },
	BR(L_FETCH),
	LABEL(20 + OP_END),
	ENDI(0)
};

/* Interrupt preprocessing: acknowledge what is pending and enabled. Nothing:
 * the interrupt is another device's. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, GEN_INT_STATUS), IN(R1, GEN_INT_CNTL),
	{ UDI_PIO_AND + R0, B4, R1 },
	SKIPNZ(R0), BR(9),
	OUT(R0, GEN_INT_STATUS),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state --------------------------------------------------------------------- */

typedef struct {
	udi_x_display_mode_t mode;
	udi_ubit32_t	pitch, offset;
	udi_ubit8_t	format;
} scanout_t;

typedef void done_op_t(void *rdata, udi_status_t st);

/* max_req and n_ind at bind_ack */
#define QUEUE		8
#define DISP_EVENTS	2

#define INTR_EVENTS	2

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_mgmt_cb_t	*unbind;
	udi_pio_handle_t cfg, regs, fb;
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_intr_cbs;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit32_t	*mem;
	udi_boolean_t	running;		/* the bind has succeeded */

	/* the script that is being built or running */
	udi_ubit16_t	n;
	done_op_t	*done;

	udi_ubit32_t	id;
	udi_ubit32_t	config;			/* what the firmware left there */
	udi_ubit32_t	vram;

	/* the monitor */
	udi_ubit32_t	ddc_reg, ddc_mask, ddc_data, ddc_clock;
	udi_ubit8_t	ddc_step, ddc_tries;
	udi_ubit16_t	ddc_sample;		/* the byte's first sampled entry */
	udi_ubit8_t	ddc_n;
	udi_boolean_t	ddc_ok, ddc_answered;
	done_op_t	*ddc_done;
	udi_ubit8_t	ddc_buf[UDI_X_EDID_LEN];
	udi_boolean_t	have_edid;		/* edid is valid */
	udi_ubit8_t	edid[UDI_X_EDID_LEN];
	udi_ubit32_t	epoch;
	udi_ubit16_t	w_mm, h_mm;
	udi_ubit8_t	n_modes;
	udi_x_display_mode_t modes[MAX_MODES];

	udi_boolean_t	lit;			/* cur is set */
	udi_ubit8_t	dpms;			/* 0: not dark */
	scanout_t	cur, new_scan;

	udi_boolean_t	vblank_on;		/* the client wants events */
	udi_boolean_t	flip_wait;		/* q[0], for the next blank */
	udi_boolean_t	flip_missed;		/* said so already */
	udi_boolean_t	quieting;		/* for child_unbind */
	udi_ubit32_t	frame_lo, frame_hi;	/* blanks counted */
	udi_ubit32_t	stamp;			/* of the flip on the screen */

	/* q[0] is being served */
	udi_cb_t	*q[QUEUE];
	udi_ubit8_t	kind[QUEUE];
	udi_ubit8_t	q_n;
	udi_x_display_bind_cb_t *child_unbind;	/* waits for q[0] and events */
	udi_x_display_event_cb_t *ev[DISP_EVENTS];
	udi_ubit8_t	ev_n;			/* here, in ev */
	udi_ubit8_t	ev_all;			/* and with the client */

	/* flush in progress: the next row and its place in the data */
	udi_ubit32_t	fl_rect, fl_row, fl_at;
} rdata_t;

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

static void
put(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	op(rd, OP_WRITE, reg, v, 0);
}

/* Read back. The register has to have this value: see verify(). */
static void
expect(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t v)
{
	op(rd, OP_READ, reg, 0, v);
}

/* The registers of the expect() entries, after the script. */
static udi_status_t
verify(rdata_t *rd)
{
	udi_ubit32_t *e;

	for (e = rd->mem + MEM_ENTRIES / 4; e[0] != OP_END; e += 4)
		if (e[0] == OP_READ && e[2] != e[3]) {
			udi_debug_printf("udi_ati: register %03x reads %08x, not %08x\n",
					 (unsigned)e[1], (unsigned)e[2], (unsigned)e[3]);
			return UDI_STAT_HW_PROBLEM;
		}
	return UDI_OK;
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

/* ---- the EDID, over I2C -------------------------------------------------------------- */

enum { DDC_RECOVER, DDC_WRITE, DDC_OFFSET, DDC_READ, DDC_DATA, DDC_STOP };

/* Set both lines: 1 releases one, so that it goes high. mask is for OP_LINE. */
static void
line(rdata_t *rd, int clock, int data, udi_ubit32_t mask)
{
	op(rd, OP_LINE, rd->ddc_reg, rd->ddc_mask | (clock ? 0 : GPIO_LOW(rd->ddc_clock)) |
	   (data ? 0 : GPIO_LOW(rd->ddc_data)), mask);
}

static void
clock_up(rdata_t *rd, int data)
{
	line(rd, 1, data, GPIO_LEVEL(rd->ddc_clock));
}

/* The byte's entries go down, up, down for each bit, then the monitor's
 * answer. The clock is low before and after. */
static void
send_byte(rdata_t *rd, udi_ubit32_t byte)
{
	int bit, data;

	for (bit = 7; bit >= -1; bit--) {
		data = bit < 0 || (byte >> bit & 1);
		line(rd, 0, data, 0);
		if (bit < 0)
			rd->ddc_sample = rd->n;
		clock_up(rd, data);
		line(rd, 0, data, 0);
	}
}

/* Eight bits from the monitor. It goes on after a 0 in the ninth. */
static void
receive_byte(rdata_t *rd, int last)
{
	int bit;

	line(rd, 0, 1, 0);
	rd->ddc_sample = rd->n;
	for (bit = 0; bit < 8; bit++) {
		clock_up(rd, 1);
		line(rd, 0, 1, 0);
	}
	line(rd, 0, last, 0);
	clock_up(rd, last);
	line(rd, 0, last, 0);
}

/* the data line, i clocks after the first sampled entry */
static udi_ubit32_t
sampled(rdata_t *rd, udi_ubit32_t i)
{
	return (value(rd, rd->ddc_sample + 2 * i) & GPIO_LEVEL(rd->ddc_data)) != 0;
}

static void ddc_ran(void *rdata, udi_status_t st);

static void
ddc_step(rdata_t *rd, udi_ubit8_t step)
{
	int i;

	rd->ddc_step = step;
	rd->n = 0;
	switch (step) {
	case DDC_RECOVER:
		/* An earlier transfer may have stopped anywhere. After nine
		 * clocks and a stop the monitor has let go of the data line. */
		line(rd, 1, 1, 0);
		for (i = 0; i < 9; i++) {
			line(rd, 0, 1, 0);
			clock_up(rd, 1);
		}
		line(rd, 0, 1, 0);
		line(rd, 0, 0, 0);
		clock_up(rd, 0);
		rd->ddc_sample = rd->n;
		line(rd, 1, 1, 0);
		break;
	case DDC_WRITE:
		line(rd, 1, 0, 0);		/* start */
		line(rd, 0, 0, 0);
		send_byte(rd, DDC_ADDRESS);
		break;
	case DDC_OFFSET:
		send_byte(rd, 0);
		break;
	case DDC_READ:
		line(rd, 0, 1, 0);
		clock_up(rd, 1);
		line(rd, 1, 0, 0);		/* start again */
		line(rd, 0, 0, 0);
		send_byte(rd, DDC_ADDRESS | 1);
		rd->ddc_n = 0;
		break;
	case DDC_DATA:
		receive_byte(rd, rd->ddc_n == UDI_X_EDID_LEN - 1);
		break;
	default:
		line(rd, 0, 0, 0);
		clock_up(rd, 0);
		line(rd, 1, 1, 0);		/* stop */
		break;
	}
	run(rd, rd->regs, ddc_ran);
}

static void
ddc_end(rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK && (!rd->ddc_ok || !udi_x_edid_valid(rd->ddc_buf))) {
		if (++rd->ddc_tries < EDID_TRIES) {
			ddc_step(rd, DDC_RECOVER);
			return;
		}
		rd->ddc_ok = FALSE;
	}
	if (st != UDI_OK)			/* the lines are stuck */
		rd->ddc_ok = FALSE;
	rd->ddc_done(rd, UDI_OK);
}

static void
ddc_ran(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	udi_ubit32_t i, byte = 0;

	if (st != UDI_OK) {
		ddc_end(rd, st);
		return;
	}
	switch (rd->ddc_step) {
	case DDC_RECOVER:
		rd->ddc_ok = FALSE;
		if (sampled(rd, 0))
			ddc_step(rd, DDC_WRITE);
		else
			ddc_end(rd, UDI_STAT_HW_PROBLEM);
		return;
	case DDC_WRITE:
	case DDC_OFFSET:
	case DDC_READ:
		if (sampled(rd, 0)) {		/* nobody answered */
			ddc_step(rd, DDC_STOP);
			return;
		}
		rd->ddc_answered = TRUE;
		ddc_step(rd, (udi_ubit8_t)(rd->ddc_step + 1));
		return;
	case DDC_DATA:
		for (i = 0; i < 8; i++)
			byte = byte << 1 | sampled(rd, i);
		rd->ddc_buf[rd->ddc_n++] = (udi_ubit8_t)byte;
		if (rd->ddc_n < UDI_X_EDID_LEN) {
			ddc_step(rd, DDC_DATA);
			return;
		}
		rd->ddc_ok = TRUE;
		ddc_step(rd, DDC_STOP);
		return;
	default:
		ddc_end(rd, UDI_OK);
		return;
	}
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
	       m->hdisplay <= MAX_SIZE && m->vdisplay <= MAX_SIZE &&
	       m->htotal <= 4096 && m->vtotal <= 2048 &&
	       (m->hsync_end - m->hsync_start + 7) / 8 < 64 &&
	       m->vsync_end - m->vsync_start < 32;
}

static int
add_mode(rdata_t *rd, int n, const udi_x_display_mode_t *m)
{
	if (!timing_ok(m) || default_pitch(m->hdisplay, 4) * m->vdisplay > rd->vram)
		return n;
	return udi_x_mode_add(rd->modes, n, MAX_MODES, m);
}

/* The monitor's modes first, then all others that the memory has room for. */
static void
build_modes(rdata_t *rd)
{
	udi_x_display_mode_t m[MAX_MODES];
	int i, k, n = 0;

	rd->w_mm = rd->h_mm = 0;
	if (rd->have_edid) {
		k = udi_x_edid_modes(rd->edid, m, MAX_MODES, &rd->w_mm, &rd->h_mm);
		for (i = 0; i < k; i++)
			n = add_mode(rd, n, &m[i]);
	}
	if (n == 0) {
		m[0] = *udi_x_dmt_find(1024, 768);
		m[0].flags |= UDI_X_DISPLAY_MODE_PREFERRED;
		n = add_mode(rd, 0, &m[0]);
	}
	for (i = 0; i < UDI_X_DMT_N; i++)
		n = add_mode(rd, n, &udi_x_dmt[i]);
	rd->n_modes = (udi_ubit8_t)n;
}

/* ddc_done has been called: is this another monitor than before? */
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

static void
read_edid(rdata_t *rd, done_op_t *done)
{
	rd->ddc_done = done;
	rd->ddc_tries = 0;
	rd->ddc_answered = FALSE;
	ddc_step(rd, DDC_RECOVER);
}

/* ---- the register scripts of the display -------------------------------------------- */

static void
s_interrupt(rdata_t *rd, udi_boolean_t on)
{
	if (!on)
		put(rd, GEN_INT_CNTL, 0);
	put(rd, GEN_INT_STATUS, INT_CRTC);
	if (on)
		put(rd, GEN_INT_CNTL, INT_VBLANK);
}

static udi_ubit32_t
ext_cntl(udi_ubit8_t dpms)
{
	/* VESA DPMS: standby has no hsync, suspend no vsync, off neither */
	return EXT_CRT_ON | EXT_LINEAR | (dpms & 1 ? EXT_HSYNC_OFF : 0) |
	       (dpms & 2 ? EXT_VSYNC_OFF : 0);
}

/* The start address. The chip takes it at the next blank, or at the next line.
 * QEMU only does when the control register is written, which changes nothing
 * for the chip. */
static void
s_start(rdata_t *rd, udi_ubit32_t offset, udi_ubit32_t when)
{
	put(rd, CRTC_OFFSET_CTL, when);
	put(rd, CRTC_OFFSET, offset);
	put(rd, CRTC_EXT_CNTL, ext_cntl(rd->dpms));
}

/*
 * Program a scanout from scratch. If it is to be dark, show the memory in
 * eight bits with a black palette. The chip has a bit that blanks the screen,
 * but QEMU 8.2 then writes zeros over the video memory.
 */
static void
s_program(rdata_t *rd, const scanout_t *s, udi_ubit8_t dpms)
{
	const udi_x_display_mode_t *m = &s->mode;
	const udi_ubit32_t pitch = s->pitch / bytes_per_pixel(s->format) / 8;
	udi_ubit32_t gen = GEN_EXT_DISP | GEN_ENABLE, h, v, i;

	if (dpms != 0)
		gen |= GEN_8BPP;
	else
		gen |= s->format == UDI_X_DISPLAY_FMT_XRGB8888 ? GEN_32BPP : GEN_16BPP;
	for (i = 0; i < 256; i++)
		rd->mem[MEM_DATA / 4 + i] = dpms != 0 ? 0 : i * 0x010101UL;

	h = (m->hdisplay / 8 - 1UL) << 16 | (m->htotal / 8 - 1UL);
	v = (m->vdisplay - 1UL) << 16 | (m->vtotal - 1UL);
	put(rd, CONFIG_CNTL, rd->config & ~CONFIG_SWAP);
	put(rd, DAC_CNTL, DAC_NORMAL);
	put(rd, PALETTE_INDEX, 0);
	op(rd, OP_PALETTE, PALETTE_DATA, MEM_DATA, 256);
	put(rd, CRTC_H_TOTAL, h);
	put(rd, CRTC_H_SYNC, (m->hsync_start - 8UL) |
	    (m->hsync_end - m->hsync_start + 7UL) / 8 << 16 |
	    (m->flags & UDI_X_DISPLAY_MODE_NHSYNC ? SYNC_NEGATIVE : 0));
	put(rd, CRTC_V_TOTAL, v);
	put(rd, CRTC_V_SYNC, (m->vsync_start - 1UL) |
	    (udi_ubit32_t)(m->vsync_end - m->vsync_start) << 16 |
	    (m->flags & UDI_X_DISPLAY_MODE_NVSYNC ? SYNC_NEGATIVE : 0));
	put(rd, CRTC_PITCH, pitch | pitch << 16);	/* the Radeon has it twice */
	put(rd, CRTC_GEN_CNTL, gen);			/* also no cursor */
	rd->dpms = dpms;
	s_start(rd, s->offset, 0);

	expect(rd, CRTC_GEN_CNTL, gen);
	expect(rd, CRTC_H_TOTAL, h);
	expect(rd, CRTC_V_TOTAL, v);
	expect(rd, CRTC_PITCH, pitch | pitch << 16);
	expect(rd, CRTC_OFFSET, s->offset);
	expect(rd, CRTC_EXT_CNTL, ext_cntl(dpms));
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
static void try_child_unbind(rdata_t *rd);

static void
child_quiet(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	(void)st;
	rd->quieting = FALSE;
	try_child_unbind(rd);
}

/* The unbind waits for q[0] and for the event cbs that the client has. */
static void
try_child_unbind(rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->q_n > 0 || rd->quieting)
		return;
	if (rd->vblank_on) {
		rd->vblank_on = FALSE;
		rd->quieting = TRUE;
		rd->n = 0;
		s_interrupt(rd, FALSE);
		run(rd, rd->regs, child_quiet);
		return;
	}
	while (rd->ev_n > 0) {
		udi_cb_free(UDI_GCB(rd->ev[--rd->ev_n]));
		rd->ev_all--;
	}
	if (rd->ev_all > 0)
		return;
	rd->child_unbind = NULL;
	udi_x_display_unbind_ack(cb);
}

/* q[0] is done: answer it and go on. */
static void
finish(rdata_t *rd, udi_status_t st)
{
	udi_cb_t *gcb = rd->q[0];
	udi_ubit8_t kind = rd->kind[0];
	int i;

	rd->q_n--;
	for (i = 0; i < rd->q_n; i++) {
		rd->q[i] = rd->q[i + 1];
		rd->kind[i] = rd->kind[i + 1];
	}
	ack(gcb, kind, st);
	if (rd->child_unbind != NULL)		/* it has emptied the queue */
		try_child_unbind(rd);
	else if (rd->q_n > 0)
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

/* The functions that start a request return its status, or RUNNING if something
 * has been started that will finish it. No UDI status has this value. */
#define RUNNING		0xFFFFU

static void
got_edid_buf(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	UDI_MCB(gcb, udi_x_display_conn_cb_t)->edid_buf = buf;
	finish(rd, UDI_OK);
}

static void
connector_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	udi_x_display_conn_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_conn_cb_t);

	take_edid(rd);
	cb->type = UDI_X_DISPLAY_CONN_VIRTUAL;
	/* A monitor without DDC cannot be told from none. */
	cb->status = rd->ddc_answered ? UDI_X_DISPLAY_CONNECTED : UDI_X_DISPLAY_STATUS_UNKNOWN;
	cb->flags = rd->lit && rd->dpms == 0 ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->width_mm = rd->w_mm;
	cb->height_mm = rd->h_mm;
	cb->n_modes = rd->n_modes;
	cb->backlight_max = cb->backlight = 0;
	cb->epoch = rd->epoch;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	if (rd->have_edid)
		UDI_BUF_ALLOC(got_edid_buf, UDI_GCB(cb), rd->edid, UDI_X_EDID_LEN, rd->path);
	else
		finish(rd, st);
}

/* There is no hot-plug signal, so look each time. */
static udi_status_t
connector(rdata_t *rd)
{
	read_edid(rd, connector_done);
	return RUNNING;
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

/* Is there video memory for this picture, at an address the chip can do? QEMU
 * wants room for all of the last line's pitch. */
static udi_status_t
place_ok(rdata_t *rd, const scanout_t *s)
{
	const udi_ubit32_t bytes = bytes_per_pixel(s->format);

	if (s->pitch < s->mode.hdisplay * bytes || s->pitch > MAX_PITCH * bytes ||
	    s->pitch % PITCH_ALIGN != 0 || s->offset % 8 != 0 || s->offset > rd->vram ||
	    s->mode.vdisplay * s->pitch > rd->vram - s->offset ||
	    s->offset / s->pitch > MAX_START_LINE)
		return UDI_STAT_INVALID_STATE;
	return UDI_OK;
}

static void
modeset_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_modeset_cb_t);

	if (st == UDI_OK)
		st = verify(rd);
	rd->lit = FALSE;
	if (st == UDI_OK && !(cb->flags & UDI_X_DISPLAY_MODESET_OFF)) {
		rd->lit = TRUE;
		rd->cur = rd->new_scan;
		rd->stamp = 0;
		cb->pitch = rd->cur.pitch;
		cb->pipe = 0;
	}
	finish(rd, st);
}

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
			s->format = UDI_X_DISPLAY_FMT_RGB565;
			s->pitch = default_pitch(s->mode.hdisplay, 2);
			s->offset = 0;
		}
		rd->vblank_on = FALSE;
		s_interrupt(rd, FALSE);
		s_program(rd, s, 3);
	} else {
		if (bytes == 0 || !timing_ok(&cb->mode) ||
		    cb->width != cb->mode.hdisplay || cb->height != cb->mode.vdisplay)
			return UDI_STAT_NOT_SUPPORTED;
		s->mode = cb->mode;
		s->format = cb->format;
		s->offset = cb->fb_offset;
		s->pitch = cb->pitch != 0 ? cb->pitch : default_pitch(cb->width, bytes);
		if ((st = place_ok(rd, s)) != UDI_OK)
			return st;
		s_program(rd, s, 0);
	}
	run(rd, rd->regs, modeset_done);
	return RUNNING;
}

/* ---- flips and the vertical blank ------------------------------------------------------- */

static void
flip_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flip_cb_t);

	cb->frame_lo = rd->frame_lo;
	cb->frame_hi = rd->frame_hi;
	cb->time.sec = cb->time.nsec = 0;	/* no clock in the environment yet */
	cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	finish(rd, st);
}

/* The blank has come, or should have long ago. */
static void
flip_latched(rdata_t *rd)
{
	rd->flip_wait = FALSE;
	if (rd->vblank_on) {
		flip_done(rd, UDI_OK);
		return;
	}
	rd->n = 0;
	s_interrupt(rd, FALSE);
	run(rd, rd->regs, flip_done);
}

static void
flip_late(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	if (!rd->flip_missed)
		udi_debug_printf("udi_ati: no vertical blank interrupt\n");
	rd->flip_missed = TRUE;
	flip_latched(rd);
}

static void
flip_written(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0], udi_x_display_flip_cb_t);
	udi_time_t t;

	if (st == UDI_OK) {
		rd->cur.offset = cb->fb_offset;
		rd->stamp = cb->stamp;
	}
	if (st != UDI_OK || !rd->intr_attached || (cb->flags & UDI_X_DISPLAY_FLIP_ASYNC)) {
		flip_done(rd, st);
		return;
	}
	/* An interrupt that came before may be from before the write. */
	rd->flip_wait = TRUE;
	t.seconds = 0;
	t.nanoseconds = FLIP_TIMEOUT;
	udi_timer_start(flip_late, rd->timer_gcb, t);
}

static udi_status_t
flip(rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	const udi_boolean_t async = (cb->flags & UDI_X_DISPLAY_FLIP_ASYNC) != 0;
	udi_status_t st;

	if (!rd->lit)
		return UDI_STAT_INVALID_STATE;
	rd->new_scan = rd->cur;
	rd->new_scan.offset = cb->fb_offset;
	if ((st = place_ok(rd, &rd->new_scan)) != UDI_OK)
		return st;
	s_start(rd, cb->fb_offset, async ? FLIP_AT_HSYNC : 0);
	if (!async && rd->intr_attached && !rd->vblank_on)
		s_interrupt(rd, TRUE);
	run(rd, rd->regs, flip_written);
	return RUNNING;
}

static void
vblank(rdata_t *rd)
{
	udi_x_display_event_cb_t *cb;

	if (++rd->frame_lo == 0)
		rd->frame_hi++;
	/* Without a free cb the client sees the gap in the next frame number. */
	if (rd->vblank_on && rd->child_unbind == NULL && rd->ev_n > 0) {
		cb = rd->ev[--rd->ev_n];
		cb->kind = UDI_X_DISPLAY_EV_VBLANK;
		cb->connector = 0;
		cb->status = 0;
		cb->flags = 0;
		cb->frame_lo = rd->frame_lo;
		cb->frame_hi = rd->frame_hi;
		cb->time.sec = cb->time.nsec = 0;
		cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
		cb->stamp = rd->stamp;
		udi_x_display_event_ind(cb);
	}
	if (rd->flip_wait) {
		udi_timer_cancel(rd->timer_gcb);
		flip_latched(rd);
	}
}

/* ---- pixels from the client --------------------------------------------------------------- */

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
		need += r->w * bytes * r->h;	/* at most 16 MiB each */
	}
	if (cb->data_buf == NULL)
		return UDI_OK;			/* the client drew in place */
	if (cb->data_buf->buf_size < need)
		return UDI_STAT_NOT_UNDERSTOOD;
	rd->fl_rect = rd->fl_row = rd->fl_at = 0;
	flush_step(rd, UDI_OK);
	return RUNNING;
}

/* ---- control ------------------------------------------------------------------------------- */

static void
dpms_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	finish(rd, st == UDI_OK ? verify(rd) : st);
}

static void
vblank_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	if (st == UDI_OK)
		rd->vblank_on = UDI_MCB(rd->q[0], udi_x_display_ctrl_cb_t)->op ==
				UDI_X_DISPLAY_CTRL_VBLANK_ON;
	finish(rd, st);
}

static udi_status_t
control(rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	const udi_boolean_t on = cb->op == UDI_X_DISPLAY_CTRL_VBLANK_ON;

	switch (cb->op) {
	case UDI_X_DISPLAY_CTRL_DPMS:
		if (cb->value > 3)
			return UDI_STAT_NOT_UNDERSTOOD;
		if (!rd->lit)
			return UDI_STAT_INVALID_STATE;
		s_program(rd, &rd->cur, (udi_ubit8_t)cb->value);
		run(rd, rd->regs, dpms_done);
		return RUNNING;
	case UDI_X_DISPLAY_CTRL_VBLANK_ON:
	case UDI_X_DISPLAY_CTRL_VBLANK_OFF:
		if (!rd->intr_attached)
			return UDI_STAT_NOT_SUPPORTED;
		if (on && !rd->lit)
			return UDI_STAT_INVALID_STATE;
		if (on == rd->vblank_on)
			return UDI_OK;
		s_interrupt(rd, on);
		run(rd, rd->regs, vblank_done);
		return RUNNING;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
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
		st = conn ? UDI_STAT_NOT_UNDERSTOOD : connector(rd);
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
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->ev[rd->ev_n++] = UDI_MCB(new_cb, udi_x_display_event_cb_t);
	if (++rd->ev_all < DISP_EVENTS)
		udi_cb_alloc(got_event_cb, gcb, CB_DISP_EVENT, gcb->channel);
	else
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
	cb->n_ind = DISP_EVENTS;
	cb->instance_flags = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE | UDI_X_DISPLAY_CAP_FLUSH_DATA |
		   UDI_X_DISPLAY_CAP_FLIP |
		   (rd->intr_attached ? UDI_X_DISPLAY_CAP_VBLANK : 0);
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;
	cb->fb_size = rd->vram;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->max_width = MAX_SIZE;
	cb->max_height = MAX_SIZE;
	cb->pitch_align = PITCH_ALIGN;
	cb->vendor_id = (udi_ubit16_t)(rd->id & 0xFFFF);
	cb->device_id = (udi_ubit16_t)(rd->id >> 16);
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = UDI_PCI_BAR_0;
	cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	cb->n_planes = 1;
	cb->reserved = 0;
	if (st != UDI_OK) {
		udi_x_display_bind_ack(cb, st);
		return;
	}
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_DISP_EVENT, UDI_GCB(cb)->channel);
}

/* The screen keeps its picture. What q[0] has started ends first. */
static void
unbind_req(udi_x_display_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	rd->child_unbind = cb;
	while (rd->q_n > 1) {
		rd->q_n--;
		ack(rd->q[rd->q_n], rd->kind[rd->q_n], UDI_STAT_TERMINATED);
	}
	try_child_unbind(rd);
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

	udi_assert(rd->ev_n < DISP_EVENTS);
	rd->ev[rd->ev_n++] = cb;
	try_child_unbind(rd);
}

/* ---- interrupts ------------------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_ubit16_t status = cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	if (rd->running && (status & INT_VBLANK))
		vblank(rd);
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
	rd->cfg = rd->regs = rd->fb = rd->intr_regs = UDI_NULL_PIO_HANDLE;
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bind_edid_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	take_edid(rd);
	udi_debug_printf("udi_ati: %s, %u KiB, %u modes, %s\n",
			 rd->id == ID_RV100 ? "RV100" : "Rage 128 Pro",
			 (unsigned)(rd->vram >> 10), (unsigned)rd->n_modes,
			 rd->have_edid ? "EDID" : rd->ddc_answered ? "bad EDID" : "no EDID");
	rd->running = TRUE;
	bind_finish(rd, st);
}

static void
got_intr_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_intr_cbs < INTR_EVENTS)
		udi_cb_alloc(got_intr_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
	else
		read_edid(rd, bind_edid_done);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* A picture is worth having without the vertical blank. */
		udi_debug_printf("udi_ati: no interrupt, status %x\n", (unsigned)st);
		read_edid(rd, bind_edid_done);
		return;
	}
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* now the bridge's */
	rd->intr_attached = TRUE;
	udi_cb_alloc(got_intr_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = rd;
	a->interrupt_idx = 0;
	a->min_event_pend = INTR_EVENTS;
	a->preprocessing_handle = rd->intr_regs;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	rdata_t *rd = gcb->context;

	rd->intr_channel = channel;
	udi_cb_alloc(got_attach_cb, gcb, CB_INTR_ATTACH, rd->bus_gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

static void
fb_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	((rdata_t *)gcb->context)->fb = h;
	udi_pio_map(intr_mapped, gcb, UDI_PCI_BAR_2, 0, REGS_LEN, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* The interrupt is off and the memory is plain: a client may draw before it
 * sets a mode. The screen is still the firmware's. */
static void
quiet_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	if (st == UDI_OK)
		st = verify(rd);
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	udi_pio_map(fb_mapped, rd->bus_gcb, UDI_PCI_BAR_0, 0, rd->vram, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
probe_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;
	const udi_ubit32_t size = value(rd, 0);

	if (st == UDI_OK && (size < MIN_VRAM || size % MIN_VRAM != 0)) {
		udi_debug_printf("udi_ati: %08x bytes of video memory\n", (unsigned)size);
		st = UDI_STAT_CANNOT_BIND;
	}
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->vram = size < MAX_VRAM ? size : MAX_VRAM;
	rd->config = value(rd, 1);
	rd->n = 0;
	s_interrupt(rd, FALSE);
	put(rd, CONFIG_CNTL, rd->config & ~CONFIG_SWAP);
	expect(rd, GEN_INT_CNTL, 0);
	run(rd, rd->regs, quiet_done);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	rd->n = 0;
	op(rd, OP_READ, CONFIG_MEMSIZE, 0, 0);
	op(rd, OP_READ, CONFIG_CNTL, 0, 0);
	run(rd, h, probe_done);
}

static void
config_done(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	rd->id = value(rd, 0);
	/* A BAR that nobody has assigned can still have its type bits. */
	if (st == UDI_OK && ((rd->id != ID_RAGE128 && rd->id != ID_RV100) ||
			     !(value(rd, 1) & ~0xFUL) || (value(rd, 1) & 1) ||
			     !(value(rd, 2) & ~0xFUL) || (value(rd, 2) & 1))) {
		udi_debug_printf("udi_ati: ID %08x, BARs %08x and %08x\n",
				 (unsigned)rd->id, (unsigned)value(rd, 1),
				 (unsigned)value(rd, 2));
		st = UDI_STAT_CANNOT_BIND;
	}
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	if (rd->id == ID_RV100) {
		rd->ddc_reg = GPIO_DVI_DDC;
		rd->ddc_data = 0;
	} else {
		/* two of the four monitor ID pins, which also have a mask bit */
		rd->ddc_reg = GPIO_MONID;
		rd->ddc_data = 1;
		rd->ddc_mask = GPIO_MASK(1) | GPIO_MASK(2);
	}
	rd->ddc_clock = rd->ddc_data + 1;
	udi_pio_map(regs_mapped, rd->bus_gcb, UDI_PCI_BAR_2, 0, REGS_LEN, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	rd->n = 0;
	op(rd, OP_READ, 0, 0, 0);
	op(rd, OP_READ, PCI_BARS, 0, 0);
	op(rd, OP_READ, PCI_BARS + 8, 0, 0);
	run(rd, h, config_done);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	((rdata_t *)gcb->context)->mem = mem;
	udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, 0, 256, script_list,
		    NELEM(script_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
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
leave_bus(rdata_t *rd)
{
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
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
	leave_bus(rd);
}

static void
unbind_quiet(void *rdata, udi_status_t st)
{
	rdata_t *rd = rdata;

	(void)st;
	udi_cb_alloc(got_detach_cb, rd->bus_gcb, CB_INTR_DETACH, rd->bus_gcb->channel);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (rd->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(rd->intr_channel);
	udi_pio_unmap(rd->intr_regs);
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

/* The child is unbound by now, so no script is running and no flip waits. */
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
	if (!rd->intr_attached) {
		leave_bus(rd);
		return;
	}
	rd->n = 0;
	s_interrupt(rd, FALSE);
	run(rd, rd->regs, unbind_quiet);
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
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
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
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_DISP_EVENT, META_DISP, UDI_X_DISPLAY_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
