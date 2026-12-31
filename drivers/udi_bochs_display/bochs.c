/*
 * drivers/udi_bochs_display/bochs.c -- UDI display driver for the Bochs
 * DISPI display interface as QEMU implements it: "-device bochs-display"
 * and the standard VGA ("-vga std", "-device VGA"), PCI 1234:1111, and
 * "-device isa-vga" at the PC's fixed addresses.
 *
 * The fully testable reference provider of udi_x_display (meta/display):
 * one virtual connector, one pipe, a linear framebuffer in register set 0.
 *
 * Written from the public interface descriptions: the Bochs VBE/DISPI
 * register set (index registers ID, XRES, YRES, BPP, ENABLE, BANK,
 * VIRT_WIDTH, VIRT_HEIGHT, X_OFFSET, Y_OFFSET, VIDEO_MEMORY_64K) and
 * QEMU's docs/specs/standard-vga.rst (the BAR2 MMIO layout: EDID blob at
 * 0x000, VGA ports 0x3c0-0x3df at 0x400, DISPI registers at 0x500 +
 * 2 * index, QEMU extended registers at 0x600).  A PCI device needs BAR2:
 * its legacy ports are not used (QEMU has had BAR2 on std VGA since 1.3,
 * and bochs-display has nothing else).
 *
 * The ISA card has I/O ports instead: DISPI's index and data ports from
 * 0x1ce in register set 1, and the VGA ports from 0x3c0 in set 2.  There is
 * no EDID and no extended register.  A script changes between the two sets
 * on its own (s_set).
 *
 * The standard VGA and secondary-vga have a VGA core next to DISPI.  Its
 * attribute controller blanks the screen, DISPI mode or not, until the
 * palette address source bit is set, and after a reset it is clear.
 * secondary-vga and bochs-display have the same IDs and class, so the
 * core is looked for in its registers.
 *
 * Structure (as drivers/udi_atl1e): register access goes through one
 * generic PIO trans list, a tiny "register script" interpreter (vm_list):
 * the region writes a script of 16-byte entries {op, offset, a, b} into
 * movable memory and runs it with one udi_pio_trans on the handle it
 * targets (registers, config space or the framebuffer).  Ops:
 * write 8/16/32, read 8/16/32 (into the entry), copy (repeated 16-bit
 * stores from the data area of the same memory, for flush with data), fill
 * (the same byte to one register again and again).
 *
 * Requests from the client are served one at a time in arrival order
 * (a small FIFO); the hardware has no interrupts and no vblank, so a
 * flip latches at once (no CAP_VBLANK) and there are no events.
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 3-clause.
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

/* ---- indices (udiprops.txt) ----------------------------------------- */

#define BX_META_BUS	1
#define BX_META_DISP	2

#define BX_OPS_DEV	1
#define BX_OPS_DISP	2

#define BX_CB_BUS_BIND	1
#define BX_CB_GCB	2

/* ---- hardware ------------------------------------------------------- */

#define BX_MMIO_LEN	4096
#define BX_EDID		0x000		/* EDID blob, 1 KiB window */
#define BX_VGA(port)	(0x400 + ((port) - 0x3c0))
#define BX_DISPI(i)	(0x500 + 2 * (i))
#define VGA_ATTR	0x3c0		/* attribute index, then data */
#define VGA_MISC_W	0x3c2
#define VGA_SEQ_INDEX	0x3c4
#define VGA_DAC_INDEX	0x3c8		/* then r, g, b for each colour */
#define VGA_DAC_DATA	0x3c9
#define VGA_MISC_R	0x3cc
#define VGA_STATUS1	0x3da		/* reading it resets VGA_ATTR to index */
#define VGA_MISC_COLOR	0x01		/* VGA_STATUS1 is here, not at 0x3ba */
#define VGA_ATTR_ON	0x20		/* palette address source: display on */
#define ISA_VGA(port)	((port) - 0x3c0)
#define ISA_DISPI	1		/* register sets of the ISA card */
#define ISA_DISPI_LEN	4
#define ISA_DISPI_INDEX	0		/* 0x1ce */
#define ISA_DISPI_DATA	2		/* 0x1d0: 0x1cf is the same, not aligned */
#define ISA_VGA_REGS	2
#define ISA_VGA_LEN	0x20
#define ISA_VENDOR	0x5043		/* a PC device at fixed addresses */
#define BX_EXT_SIZE	0x600		/* QEMU extended registers */
#define BX_EXT_ENDIAN	0x604

#define DISPI_ID	0
#define DISPI_XRES	1
#define DISPI_YRES	2
#define DISPI_BPP	3
#define DISPI_ENABLE	4
#define DISPI_BANK	5
#define DISPI_VIRT_W	6
#define DISPI_VIRT_H	7
#define DISPI_X_OFF	8
#define DISPI_Y_OFF	9
#define DISPI_VMEM_64K	10

#define DISPI_ID0	0xB0C0
#define DISPI_ENABLED	0x01
#define DISPI_GETCAPS	0x02
#define DISPI_LFB	0x40
#define DISPI_NOCLEAR	0x80

#define BX_ENDIAN_LE	0x1e1e1e1eUL

#define BX_PITCH_ALIGN	64		/* bytes; any multiple of 4 works */
#define BX_MAX_MODES	24

/* ---- the register script interpreter ----------------------------------- */

#define VM_MEMSIZE	16384
#define VM_HDR		16		/* pc, -, -, - */
#define VM_SCRIPT_END	2048		/* entries live in [VM_HDR, here) */
#define VM_DATA		VM_SCRIPT_END	/* copy data in [VM_DATA, MEMSIZE) */
#define VM_MAX_ENTRIES	((VM_SCRIPT_END - VM_HDR) / 16 - 1)

#define OP_END	0	/* stop with result a; a later run can go on behind it */
#define OP_W32	1
#define OP_W16	2
#define OP_W8	3
#define OP_R32	4
#define OP_R16	5
#define OP_R8	6
#define OP_COPY	7	/* [off..] = 16-bit words at mem a, b words */
#define OP_FILL	8	/* [off] = a, b times, 8 bits */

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
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define NEXT(n)		ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(n)

/*
 * R7 = pc (byte offset of the next entry in mem), R6 = &entry.a,
 * R0 op, R1 register offset, R2 a, R3 b.  Branch targets 8 and up.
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
	NEXT(27), NEXT(28),
	ENDI(3),				/* bad op */
	LABEL(21),				/* W32 */
	{ UDI_PIO_OUT_IND + R2, B4, R1 }, BR(8),
	LABEL(22),				/* W16 */
	{ UDI_PIO_OUT_IND + R2, B2, R1 }, BR(8),
	LABEL(23),				/* W8 */
	{ UDI_PIO_OUT_IND + R2, B1, R1 }, BR(8),
	LABEL(24),				/* R32: entry.a = [off] */
	{ UDI_PIO_IN_IND + R2, B4, R1 }, STM(R6, R2), BR(8),
	LABEL(25),				/* R16 */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B2, R1 }, STM(R6, R2), BR(8),
	LABEL(26),				/* R8 */
	IMM(R2, 0), { UDI_PIO_IN_IND + R2, B1, R1 }, STM(R6, R2), BR(8),
	LABEL(27),				/* COPY */
	{ UDI_PIO_REP_OUT_IND, B2,
	  UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R1, 1, R3) },
	BR(8),
	LABEL(28),				/* FILL */
	{ UDI_PIO_REP_OUT_IND, B1,
	  UDI_PIO_REP_ARGS(UDI_PIO_DIRECT, R2, 0, R1, 0, R3) },
	BR(8),
	LABEL(20),				/* END: hdr[0] = pc */
	IMM(R6, 0), STM(R6, R7),
	END(R2)
};

#define VM_SWITCH	0x10	/* result: go on with register set result - this */

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- region data --------------------------------------------------------- */

struct bx_rdata;
typedef void bx_done_t(struct bx_rdata *rd, udi_status_t st);

#define BX_QLEN		8

typedef struct bx_rdata {
	udi_init_context_t init_context;
	udi_cb_t	*active_cb;	/* bus channel event during bind */
	udi_cb_t	*bind_gcb;	/* the bus bind cb, until unbound */
	udi_mgmt_cb_t	*unbind;	/* UDI_DMGMT_UNBIND in progress */
	udi_cb_t	*gcb;		/* engine cb */
	udi_ubit32_t	*mem;		/* script memory */
	udi_boolean_t	isa;		/* ports, and no config space */
	udi_ubit8_t	attr[4];
	udi_pio_handle_t cfg, fb;
	udi_pio_handle_t regs[2];	/* SET_*; a PCI device has all in [0] */
	int		set, first;	/* of the script: the last and first set */
	udi_buf_path_t	path;		/* for EDID buffers */
	int		busy;
	bx_done_t	*done;
	udi_ubit16_t	n;		/* script entries */
	int		step;
	udi_ubit16_t	pr_dispi, pr_mmio, pr_vga;	/* first reads of the probe */
	/* identity and capabilities */
	udi_ubit16_t	vendor, device;
	udi_ubit32_t	class_code;
	udi_boolean_t	vga;		/* there is a VGA core */
	udi_ubit8_t	vga_misc;	/* its miscellaneous output register */
	udi_boolean_t	ext_endian;	/* QEMU endianness register */
	udi_ubit32_t	vram;
	udi_ubit16_t	max_w, max_h;
	udi_ubit8_t	edid[UDI_X_EDID_LEN];
	udi_boolean_t	edid_ok;
	udi_x_display_mode_t modes[BX_MAX_MODES];
	int		n_modes;
	udi_ubit16_t	w_mm, h_mm;
	udi_ubit32_t	epoch;		/* connector epoch: EDID/modes read */
	/* current scanout */
	udi_boolean_t	lit, dpms_off;
	udi_ubit16_t	w, h;
	udi_ubit8_t	fmt;
	udi_ubit32_t	pitch, fb_off;
	/* client requests: q[0] is being served */
	udi_cb_t	*q[BX_QLEN];
	int		qk[BX_QLEN];	/* Q_* kind of each */
	int		qn;
	udi_x_display_bind_cb_t *child_bind;
	udi_x_display_bind_cb_t *child_unbind;	/* waits for q[0] */
	/* flush with data in progress */
	udi_ubit32_t	fl_rect, fl_row, fl_col, fl_boff;
	/* modeset in progress (saved request) */
	udi_ubit32_t	ms_pitch, ms_off;
	udi_ubit16_t	ms_w, ms_h;
	udi_ubit8_t	ms_fmt;
} bx_rdata_t;

/* ---- engine ------------------------------------------------------------------ */

enum { SET_DISPI, SET_VGA, SET_NONE };

static void
s_begin(bx_rdata_t *rd)
{
	rd->n = 0;
	rd->set = rd->first = SET_NONE;
}

static udi_ubit16_t
s_op(bx_rdata_t *rd, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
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

#define W32(rd, o, v)	s_op((rd), OP_W32, (o), (v), 0)
#define W16(rd, o, v)	s_op((rd), OP_W16, (o), (v), 0)
#define W8(rd, o, v)	s_op((rd), OP_W8, (o), (v), 0)
#define R32(rd, o)	s_op((rd), OP_R32, (o), 0, 0)
#define R16(rd, o)	s_op((rd), OP_R16, (o), 0, 0)
#define R8(rd, o)	s_op((rd), OP_R8, (o), 0, 0)

/* The entries that follow are for this register set.  On PCI there is only
 * one.  Otherwise the script stops where the set changes, and vm_done runs
 * the rest on the other handle. */
static void
s_set(bx_rdata_t *rd, int set)
{
	if (!rd->isa || rd->set == set)
		return;
	if (rd->set == SET_NONE)
		rd->first = set;
	else
		s_op(rd, OP_END, 0, VM_SWITCH + (udi_ubit32_t)set, 0);
	rd->set = set;
}

/* DISPI registers.  On ISA each access takes two entries, so the values of
 * consecutive reads are two entries apart: see d_val. */
static void
dw(bx_rdata_t *rd, udi_ubit32_t i, udi_ubit32_t v)
{
	s_set(rd, SET_DISPI);
	if (rd->isa) {
		W16(rd, ISA_DISPI_INDEX, i);
		W16(rd, ISA_DISPI_DATA, v);
	} else
		W16(rd, BX_DISPI(i), v);
}

static udi_ubit16_t
dr(bx_rdata_t *rd, udi_ubit32_t i)
{
	s_set(rd, SET_DISPI);
	if (!rd->isa)
		return R16(rd, BX_DISPI(i));
	W16(rd, ISA_DISPI_INDEX, i);
	return R16(rd, ISA_DISPI_DATA);
}

/* VGA ports, by their number on a PC. */
static udi_ubit32_t
vga_reg(bx_rdata_t *rd, udi_ubit32_t port)
{
	s_set(rd, SET_VGA);
	return rd->isa ? ISA_VGA(port) : BX_VGA(port);
}

static udi_ubit32_t
s_val(bx_rdata_t *rd, udi_ubit16_t i)
{
	return rd->mem[VM_HDR / 4 + 4 * i + 2];
}

/* The value of the kth of several dr()s in a row, the first of which is r. */
static udi_ubit32_t
d_val(bx_rdata_t *rd, udi_ubit16_t r, int k)
{
	return s_val(rd, (udi_ubit16_t)(r + (rd->isa ? 2 * k : k)));
}

static void
vm_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	bx_rdata_t *rd = gcb->context;

	(void)buf;
	if (st == UDI_OK && result >= VM_SWITCH &&
	    result < VM_SWITCH + SET_NONE) {
		udi_pio_trans(vm_done, gcb, rd->regs[result - VM_SWITCH], 0,
			      NULL, rd->mem);
		return;
	}
	if (st == UDI_OK && result != 0) {
		udi_debug_printf("bochs: script failed (%d)\n", (int)result);
		st = UDI_STAT_HW_PROBLEM;
	}
	rd->busy = FALSE;
	rd->done(rd, st);
}

/* run the built script on handle pio; done(rd, status) when finished */
static void
vm_run(bx_rdata_t *rd, udi_pio_handle_t pio, bx_done_t *done)
{
	udi_assert(!rd->busy);
	s_op(rd, OP_END, 0, 0, 0);
	rd->mem[0] = VM_HDR;
	rd->mem[1] = rd->mem[2] = rd->mem[3] = 0;
	rd->busy = TRUE;
	rd->done = done;
	udi_pio_trans(vm_done, rd->gcb, pio, 0, NULL, rd->mem);
}

/* the same for a script on registers */
static void
vm_regs(bx_rdata_t *rd, bx_done_t *done)
{
	vm_run(rd, rd->regs[rd->first == SET_VGA ? SET_VGA : SET_DISPI], done);
}

/* ---- modes ---------------------------------------------------------------- */

static int
mode_fits(bx_rdata_t *rd, const udi_x_display_mode_t *m)
{
	return m->hdisplay <= rd->max_w && m->vdisplay <= rd->max_h &&
	       m->hdisplay != 0 && (m->hdisplay & 7) == 0 &&
	       m->vdisplay <= rd->vram / ((udi_ubit32_t)m->hdisplay * 4);
}

static void
build_modes(bx_rdata_t *rd)
{
	udi_x_display_mode_t tmp[BX_MAX_MODES];
	int i, n = 0;

	rd->n_modes = 0;
	rd->w_mm = rd->h_mm = 0;
	rd->epoch++;			/* a new EDID and mode list */
	if (rd->edid_ok)
		n = udi_x_edid_modes(rd->edid, tmp, BX_MAX_MODES, &rd->w_mm,
				     &rd->h_mm);
	for (i = 0; i < n; i++)
		if (mode_fits(rd, &tmp[i]))
			rd->n_modes = udi_x_mode_add(rd->modes, rd->n_modes,
						     BX_MAX_MODES, &tmp[i]);
	if (rd->n_modes == 0) {
		/* no (usable) EDID: 1024x768 preferred, then the DMT list */
		const udi_x_display_mode_t *p = udi_x_dmt_find(1024, 768);

		if (mode_fits(rd, p)) {
			rd->modes[0] = *p;
			rd->modes[0].flags |= UDI_X_DISPLAY_MODE_PREFERRED;
			rd->n_modes = 1;
		}
	}
	for (i = 0; i < UDI_X_DMT_N; i++)
		if (mode_fits(rd, &udi_x_dmt[i]))
			rd->n_modes = udi_x_mode_add(rd->modes, rd->n_modes,
						     BX_MAX_MODES,
						     &udi_x_dmt[i]);
}

/* ---- client requests: queue --------------------------------------------- */

static void q_serve(bx_rdata_t *rd);

enum { Q_CONN, Q_MODES, Q_MODESET, Q_FLIP, Q_FLUSH, Q_CTRL };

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

/* unbinding: answer q[from..] TERMINATED without serving (META_CATALOGUE 1.5) */
static void
q_terminate(bx_rdata_t *rd, int from)
{
	while (rd->qn > from) {
		udi_cb_t *gcb = rd->q[--rd->qn];

		rd->q[rd->qn] = NULL;
		q_refuse(gcb, rd->qk[rd->qn], UDI_STAT_TERMINATED);
	}
}

/* unbind_ack once every request is answered */
static void
child_unbind_try(bx_rdata_t *rd)
{
	udi_x_display_bind_cb_t *cb = rd->child_unbind;

	if (cb == NULL || rd->qn > 0)
		return;		/* q_next calls again */
	rd->child_unbind = NULL;
	rd->child_bind = NULL;
	udi_x_display_unbind_ack(cb);
}

static void
q_put(bx_rdata_t *rd, udi_cb_t *gcb, int kind)
{
	if (rd->child_unbind != NULL) {	/* after unbind_req */
		q_refuse(gcb, kind, UDI_STAT_TERMINATED);
		return;
	}
	if (rd->qn == BX_QLEN) {
		/* more than max_req (BX_QLEN) outstanding: BUSY
		 * (META_CATALOGUE.md 1.3) */
		udi_debug_printf("bochs: request queue full\n");
		q_refuse(gcb, kind, UDI_STAT_BUSY);
		return;
	}
	rd->qk[rd->qn] = kind;
	rd->q[rd->qn++] = gcb;
	if (rd->qn == 1 && !rd->busy)
		q_serve(rd);
}

/* the request at q[0] is answered: serve the next */
static void
q_next(bx_rdata_t *rd)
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
	if (rd->qn > 0 && !rd->busy)
		q_serve(rd);
}

/* ---- connector and modes ------------------------------------------------- */

static void
conn_edid_got(udi_cb_t *gcb, udi_buf_t *buf)
{
	bx_rdata_t *rd = gcb->context;
	udi_x_display_conn_cb_t *cb = UDI_MCB(gcb, udi_x_display_conn_cb_t);

	cb->edid_buf = buf;
	udi_x_display_connector_ack(cb, UDI_OK);
	q_next(rd);
}

static void
serve_connector(bx_rdata_t *rd, udi_x_display_conn_cb_t *cb)
{
	cb->edid_buf = NULL;
	if (cb->connector != 0) {
		udi_x_display_connector_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		q_next(rd);
		return;
	}
	cb->type = UDI_X_DISPLAY_CONN_VIRTUAL;
	cb->status = UDI_X_DISPLAY_CONNECTED;
	cb->flags = rd->lit && !rd->dpms_off ? UDI_X_DISPLAY_CONN_ACTIVE : 0;
	cb->pipe_mask = 1;
	cb->width_mm = rd->w_mm;
	cb->height_mm = rd->h_mm;
	cb->n_modes = (udi_ubit16_t)rd->n_modes;
	cb->backlight_max = 0;
	cb->backlight = 0;
	cb->epoch = rd->epoch;
	cb->sink_id = 0;
	cb->link_status = UDI_X_DISPLAY_LINK_GOOD;
	cb->subpixel = UDI_X_DISPLAY_SUBPIXEL_UNKNOWN;
	cb->orientation = UDI_X_DISPLAY_ORIENT_NORMAL;
	if (rd->edid_ok) {
		UDI_BUF_ALLOC(conn_edid_got, UDI_GCB(cb), rd->edid,
			      UDI_X_EDID_LEN, rd->path);
		return;
	}
	udi_x_display_connector_ack(cb, UDI_OK);
	q_next(rd);
}

static void
serve_modes(bx_rdata_t *rd, udi_x_display_modes_cb_t *cb)
{
	int i;

	cb->count = 0;
	cb->total = (udi_ubit16_t)rd->n_modes;
	if (cb->connector != 0) {
		udi_x_display_modes_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		q_next(rd);
		return;
	}
	for (i = cb->start; i < rd->n_modes &&
	     cb->count < UDI_X_DISPLAY_MODES_PER_CB; i++)
		cb->mode[cb->count++] = rd->modes[i];
	udi_x_display_modes_ack(cb, UDI_OK);
	q_next(rd);
}

/* ---- modeset, flip, dpms ---------------------------------------------- */

static udi_ubit32_t
fmt_bpp(udi_ubit8_t fmt)
{
	return fmt == UDI_X_DISPLAY_FMT_XRGB8888 ? 32 :
	       fmt == UDI_X_DISPLAY_FMT_RGB565 ? 16 : 0;
}

/* Let the VGA core show something, in a VGA or a DISPI mode. */
static void
s_vga_on(bx_rdata_t *rd)
{
	if (!rd->vga)
		return;
	/* only with colour addressing is VGA_STATUS1 where we look */
	W8(rd, vga_reg(rd, VGA_MISC_W), rd->vga_misc | VGA_MISC_COLOR);
	R8(rd, vga_reg(rd, VGA_STATUS1));
	W8(rd, vga_reg(rd, VGA_ATTR), VGA_ATTR_ON);
	R8(rd, vga_reg(rd, VGA_STATUS1));
}

/*
 * A dark screen.  With DISPI off a VGA core shows the video memory in some
 * VGA mode, and its own blanking makes QEMU 8.2 write zeros to the memory.
 * The client wants its pixels back after DPMS, so show them in 8 bits with
 * a black palette.  Without a VGA core DISPI is all there is.
 */
static void
s_dark(bx_rdata_t *rd)
{
	dw(rd, DISPI_ENABLE, 0);
	if (!rd->vga)
		return;
	W8(rd, vga_reg(rd, VGA_DAC_INDEX), 0);
	s_op(rd, OP_FILL, vga_reg(rd, VGA_DAC_DATA), 0, 3 * 256);
	dw(rd, DISPI_BPP, 8);
	dw(rd, DISPI_XRES, rd->w != 0 ? rd->w : 640);
	dw(rd, DISPI_YRES, rd->h != 0 ? rd->h : 480);
	dw(rd, DISPI_BANK, 0);
	dw(rd, DISPI_ENABLE, DISPI_ENABLED | DISPI_LFB | DISPI_NOCLEAR);
	s_vga_on(rd);
}

/* The scanout offset, and what the device made of it: it clamps values it
 * does not like instead of refusing them.  Returns the first read's index. */
static udi_ubit16_t
s_offset(bx_rdata_t *rd, udi_ubit32_t x, udi_ubit32_t y)
{
	udi_ubit16_t r;

	dw(rd, DISPI_X_OFF, x);
	dw(rd, DISPI_Y_OFF, y);
	r = dr(rd, DISPI_X_OFF);
	dr(rd, DISPI_Y_OFF);
	return r;
}

/*
 * The DISPI programming for the saved scanout (rd->ms_*):
 * disable, geometry, virtual size, offsets, enable with LFB and without
 * clearing (the client's pixels are already there), then read back.
 * Returns the index of the first read-back entry.
 */
static udi_ubit16_t
s_program(bx_rdata_t *rd)
{
	udi_ubit32_t bpp = fmt_bpp(rd->ms_fmt), Bpp = bpp / 8;
	udi_ubit32_t vw = rd->ms_pitch / Bpp, vh = rd->vram / rd->ms_pitch;
	udi_ubit32_t y = rd->ms_off / rd->ms_pitch;
	udi_ubit32_t x = (rd->ms_off % rd->ms_pitch) / Bpp;
	udi_ubit16_t r;

	if (vh > 0xFFFF)
		vh = 0xFFFF;
	dw(rd, DISPI_ENABLE, 0);
	if (rd->ext_endian)
		W32(rd, BX_EXT_ENDIAN, BX_ENDIAN_LE);
	dw(rd, DISPI_BPP, bpp);
	dw(rd, DISPI_XRES, rd->ms_w);
	dw(rd, DISPI_YRES, rd->ms_h);
	dw(rd, DISPI_BANK, 0);
	dw(rd, DISPI_VIRT_W, vw);
	dw(rd, DISPI_VIRT_H, vh);
	dw(rd, DISPI_X_OFF, x);
	dw(rd, DISPI_Y_OFF, y);
	dw(rd, DISPI_ENABLE, DISPI_ENABLED | DISPI_LFB | DISPI_NOCLEAR);
	/* enabling resets the virtual size and the offsets (QEMU and the
	 * Bochs interface derive them from XRES): set them again */
	dw(rd, DISPI_VIRT_W, vw);
	dw(rd, DISPI_VIRT_H, vh);
	r = s_offset(rd, x, y);
	dr(rd, DISPI_XRES);
	dr(rd, DISPI_YRES);
	dr(rd, DISPI_BPP);
	dr(rd, DISPI_VIRT_W);
	dr(rd, DISPI_ENABLE);
	s_vga_on(rd);
	return r;
}

/* the scanout in effect becomes the one to program */
static void
use_current(bx_rdata_t *rd)
{
	rd->ms_w = rd->w;
	rd->ms_h = rd->h;
	rd->ms_fmt = rd->fmt;
	rd->ms_pitch = rd->pitch;
	rd->ms_off = rd->fb_off;
}

/* the device has the saved scanout: s_program's reads from r on say so */
static int
programmed(bx_rdata_t *rd, udi_ubit16_t r)
{
	udi_ubit32_t Bpp = fmt_bpp(rd->ms_fmt) / 8;

	return d_val(rd, r, 0) == (rd->ms_off % rd->ms_pitch) / Bpp &&
	       d_val(rd, r, 1) == rd->ms_off / rd->ms_pitch &&
	       d_val(rd, r, 2) == rd->ms_w &&
	       d_val(rd, r, 3) == rd->ms_h &&
	       d_val(rd, r, 4) == Bpp * 8 &&
	       d_val(rd, r, 5) == rd->ms_pitch / Bpp &&
	       (d_val(rd, r, 6) & DISPI_ENABLED) != 0;
}

static void
modeset_answer(bx_rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_ack(UDI_MCB(rd->q[0],
					  udi_x_display_modeset_cb_t), st);
	q_next(rd);
}

/* the refused mode is gone from the device */
static void
modeset_undone(bx_rdata_t *rd, udi_status_t st)
{
	if (st != UDI_OK)
		rd->lit = FALSE;
	modeset_answer(rd, st == UDI_OK ? UDI_STAT_NOT_SUPPORTED : st);
}

static void
modeset_done(bx_rdata_t *rd, udi_status_t st)
{
	udi_x_display_modeset_cb_t *cb = UDI_MCB(rd->q[0],
						 udi_x_display_modeset_cb_t);

	if (st != UDI_OK) {
		rd->lit = FALSE;
		modeset_answer(rd, st);
		return;
	}
	if (!programmed(rd, (udi_ubit16_t)rd->step)) {
		udi_debug_printf("bochs: mode %dx%d-%d, pitch %u, offset %u "
				 "not taken\n", (int)rd->ms_w, (int)rd->ms_h,
				 (int)fmt_bpp(rd->ms_fmt),
				 (unsigned)rd->ms_pitch, (unsigned)rd->ms_off);
		s_begin(rd);
		if (rd->lit && !rd->dpms_off) {
			use_current(rd);
			(void)s_program(rd);
		} else
			s_dark(rd);
		vm_regs(rd, modeset_undone);
		return;
	}
	rd->lit = TRUE;
	rd->dpms_off = FALSE;
	rd->w = rd->ms_w;
	rd->h = rd->ms_h;
	rd->fmt = rd->ms_fmt;
	rd->pitch = rd->ms_pitch;
	rd->fb_off = rd->ms_off;
	cb->pitch = rd->pitch;
	cb->pipe = 0;
	modeset_answer(rd, UDI_OK);
}

static void
off_done(bx_rdata_t *rd, udi_status_t st)
{
	if (st == UDI_OK)
		rd->lit = rd->dpms_off = FALSE;
	modeset_answer(rd, st);
}

/* a scanout at fb_off of w x h with this pitch fits the DISPI model */
static udi_status_t
check_scanout(bx_rdata_t *rd, udi_ubit8_t fmt, udi_ubit32_t w,
	      udi_ubit32_t h, udi_ubit32_t pitch, udi_ubit32_t off)
{
	udi_ubit32_t Bpp = fmt_bpp(fmt) / 8;

	if (Bpp == 0)
		return UDI_STAT_NOT_SUPPORTED;
	if (pitch == 0 || pitch % BX_PITCH_ALIGN != 0 || pitch < w * Bpp ||
	    pitch / Bpp > 0xFFFF || off % 4 != 0)	/* the VGA core's unit */
		return UDI_STAT_INVALID_STATE;
	/* DISPI scans from (x, y) of a virt_width-wide screen: the visible
	 * width must not wrap */
	if ((off % pitch) / Bpp + w > pitch / Bpp)
		return UDI_STAT_INVALID_STATE;
	/* the device wants room for whole lines, the last one included */
	if (off > rd->vram || h > (rd->vram - off) / pitch)
		return UDI_STAT_INVALID_STATE;
	if (off / pitch + h > 0xFFFF)
		return UDI_STAT_INVALID_STATE;
	return UDI_OK;
}

static void
serve_modeset(bx_rdata_t *rd, udi_x_display_modeset_cb_t *cb)
{
	udi_x_display_mode_t *m = &cb->mode;
	udi_ubit32_t Bpp, pitch;
	udi_status_t st;

	if (cb->connector != 0) {
		udi_x_display_modeset_ack(cb, UDI_STAT_NOT_UNDERSTOOD);
		q_next(rd);
		return;
	}
	if (cb->flags & UDI_X_DISPLAY_MODESET_OFF) {
		s_begin(rd);
		s_dark(rd);
		vm_regs(rd, off_done);
		return;
	}
	Bpp = fmt_bpp(cb->format) / 8;
	st = UDI_OK;
	if (Bpp == 0)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->width != m->hdisplay || cb->height != m->vdisplay ||
		 m->hdisplay == 0 || m->vdisplay == 0 ||
		 m->hdisplay > rd->max_w || m->vdisplay > rd->max_h ||
		 (m->hdisplay & 7) != 0)
		st = UDI_STAT_NOT_SUPPORTED;
	pitch = cb->pitch;
	if (st == UDI_OK && pitch == 0)
		pitch = (m->hdisplay * Bpp + BX_PITCH_ALIGN - 1) &
			~(udi_ubit32_t)(BX_PITCH_ALIGN - 1);
	if (st == UDI_OK)
		st = check_scanout(rd, cb->format, m->hdisplay, m->vdisplay,
				   pitch, cb->fb_offset);
	if (st != UDI_OK) {
		udi_x_display_modeset_ack(cb, st);
		q_next(rd);
		return;
	}
	rd->ms_w = m->hdisplay;
	rd->ms_h = m->vdisplay;
	rd->ms_fmt = cb->format;
	rd->ms_pitch = pitch;
	rd->ms_off = cb->fb_offset;
	s_begin(rd);
	rd->step = s_program(rd);
	vm_regs(rd, modeset_done);
}

static void
flip_answer(bx_rdata_t *rd, udi_status_t st)
{
	udi_x_display_flip_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_flip_cb_t);

	/* no frame counter; latched at once: an estimate, and no env clock
	 * yet ({0, 0}, META_CATALOGUE.md 1.6) */
	cb->frame_lo = cb->frame_hi = 0;
	cb->time.sec = cb->time.nsec = 0;
	cb->time_flags = UDI_X_DISPLAY_TIME_ESTIMATED;
	udi_x_display_flip_ack(cb, st);
	q_next(rd);
}

static void
flip_undone(bx_rdata_t *rd, udi_status_t st)
{
	flip_answer(rd, st == UDI_OK ? UDI_STAT_NOT_SUPPORTED : st);
}

static void
s_flip(bx_rdata_t *rd, udi_ubit32_t off)
{
	s_begin(rd);
	rd->step = s_offset(rd, (off % rd->pitch) / (fmt_bpp(rd->fmt) / 8),
			    off / rd->pitch);
}

static void
flip_done(bx_rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t off = UDI_MCB(rd->q[0],
				   udi_x_display_flip_cb_t)->fb_offset;
	udi_ubit16_t r = (udi_ubit16_t)rd->step;

	if (st == UDI_OK &&
	    (d_val(rd, r, 0) != (off % rd->pitch) / (fmt_bpp(rd->fmt) / 8) ||
	     d_val(rd, r, 1) != off / rd->pitch)) {
		udi_debug_printf("bochs: offset %u not taken\n",
				 (unsigned)off);
		s_flip(rd, rd->fb_off);
		vm_regs(rd, flip_undone);
		return;
	}
	if (st == UDI_OK)
		rd->fb_off = off;
	flip_answer(rd, st);
}

static void
serve_flip(bx_rdata_t *rd, udi_x_display_flip_cb_t *cb)
{
	udi_status_t st;

	if (cb->connector != 0)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->lit)
		st = UDI_STAT_INVALID_STATE;
	else
		st = check_scanout(rd, rd->fmt, rd->w, rd->h, rd->pitch,
				   cb->fb_offset);
	if (st != UDI_OK) {
		flip_answer(rd, st);
		return;
	}
	/* takes effect at once: QEMU redraws from the new offset */
	s_flip(rd, cb->fb_offset);
	vm_regs(rd, flip_done);
}

/* ---- flush ------------------------------------------------------------------ */

static void flush_step(bx_rdata_t *rd, udi_status_t st);

static void
flush_finish(bx_rdata_t *rd, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0],
					       udi_x_display_flush_cb_t);

	/* the pixels travel one way: the provider frees them */
	if (cb->data_buf != NULL)
		udi_buf_free(cb->data_buf);
	cb->data_buf = NULL;
	udi_x_display_flush_ack(cb, st);
	q_next(rd);
}

/*
 * Copy the next rows of the flush data into the framebuffer: as much as
 * fits in the script's data area, one COPY entry for each row or part of
 * one.  A row can be longer than the data area.
 */
static void
flush_step(bx_rdata_t *rd, udi_status_t st)
{
	udi_x_display_flush_cb_t *cb = UDI_MCB(rd->q[0],
					       udi_x_display_flush_cb_t);
	udi_x_display_rect_t *r;
	udi_ubit32_t Bpp = fmt_bpp(rd->fmt) / 8, n, data = VM_DATA;

	if (st != UDI_OK) {
		flush_finish(rd, st);
		return;
	}
	s_begin(rd);
	while (rd->fl_rect < cb->n_rects) {
		r = &cb->rect[rd->fl_rect];
		n = (udi_ubit32_t)r->w * Bpp - rd->fl_col;
		if (n > VM_MEMSIZE - data)
			n = VM_MEMSIZE - data;
		if (n == 0 || rd->n + 1 >= VM_MAX_ENTRIES)
			break;
		udi_buf_read(cb->data_buf, rd->fl_boff, n,
			     (char *)rd->mem + data);
		s_op(rd, OP_COPY, rd->fb_off + (r->y + rd->fl_row) *
		     rd->pitch + (udi_ubit32_t)r->x * Bpp + rd->fl_col, data,
		     n / 2);
		data += (n + 3) & ~3UL;
		rd->fl_boff += n;
		rd->fl_col += n;
		if (rd->fl_col < (udi_ubit32_t)r->w * Bpp)
			continue;
		rd->fl_col = 0;
		if (++rd->fl_row == r->h) {
			rd->fl_row = 0;
			rd->fl_rect++;
		}
	}
	if (rd->n == 0) {
		flush_finish(rd, UDI_OK);
		return;
	}
	vm_run(rd, rd->fb, flush_step);
}

static void
serve_flush(bx_rdata_t *rd, udi_x_display_flush_cb_t *cb)
{
	udi_ubit32_t Bpp = fmt_bpp(rd->fmt) / 8, left, n, i;
	udi_x_display_rect_t *r;

	if (cb->connector != 0 || cb->n_rects == 0 ||
	    cb->n_rects > UDI_X_DISPLAY_MAX_RECTS) {
		flush_finish(rd, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	if (cb->data_buf == NULL) {
		/* the framebuffer is scanned directly: nothing to push */
		flush_finish(rd, UDI_OK);
		return;
	}
	if (!rd->lit) {
		flush_finish(rd, UDI_STAT_INVALID_STATE);
		return;
	}
	left = cb->data_buf->buf_size;
	for (i = 0; i < cb->n_rects; i++) {
		r = &cb->rect[i];
		if (r->w == 0 || r->h == 0 ||
		    (udi_ubit32_t)r->x + r->w > rd->w ||
		    (udi_ubit32_t)r->y + r->h > rd->h) {
			flush_finish(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		n = (udi_ubit32_t)r->w * r->h * Bpp;
		if (n > left) {
			flush_finish(rd, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		left -= n;
	}
	rd->fl_rect = rd->fl_row = rd->fl_col = rd->fl_boff = 0;
	flush_step(rd, UDI_OK);
}

/* ---- control ------------------------------------------------------------------ */

static void
dpms_done(bx_rdata_t *rd, udi_status_t st)
{
	udi_x_display_ctrl_cb_t *cb = UDI_MCB(rd->q[0],
					      udi_x_display_ctrl_cb_t);

	if (st == UDI_OK)
		rd->dpms_off = cb->value != 0;
	udi_x_display_ctrl_ack(cb, st);
	q_next(rd);
}

static void
serve_ctrl(bx_rdata_t *rd, udi_x_display_ctrl_cb_t *cb)
{
	udi_status_t st = UDI_STAT_NOT_SUPPORTED;

	if (cb->connector != 0) {
		st = UDI_STAT_NOT_UNDERSTOOD;
	} else if (cb->op == UDI_X_DISPLAY_CTRL_DPMS) {
		if (cb->value > 3) {
			st = UDI_STAT_NOT_UNDERSTOOD;
		} else if (!rd->lit) {
			st = UDI_STAT_INVALID_STATE;
		} else {
			/* off: DISPI disabled (the mode is kept here and
			 * programmed again for on) */
			s_begin(rd);
			if (cb->value != 0) {
				s_dark(rd);
			} else {
				use_current(rd);
				(void)s_program(rd);
			}
			vm_regs(rd, dpms_done);
			return;
		}
	}
	/* no backlight, no vblank on this device */
	udi_x_display_ctrl_ack(cb, st);
	q_next(rd);
}

/* serve q[0] */
static void
q_serve(bx_rdata_t *rd)
{
	udi_cb_t *gcb = rd->q[0];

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

/* ---- udi_x_display provider ops -------------------------------------------- */

static void
bx_disp_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
bx_bind_req(udi_x_display_bind_cb_t *cb)
{
	bx_rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->meta_version != UDI_X_DISPLAY_VERSION) {
		cb->meta_version = UDI_X_DISPLAY_VERSION;
		if (cb->fw_buf != NULL)	/* travels one way: ours to free */
			udi_buf_free(cb->fw_buf);
		cb->fw_buf = NULL;
		udi_x_display_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	/* nothing for us in a firmware table; it travels one way */
	if (cb->fw_buf != NULL)
		udi_buf_free(cb->fw_buf);
	cb->fw_buf = NULL;
	rd->child_bind = cb;
	rd->child_unbind = NULL;
	cb->max_req = BX_QLEN;
	cb->n_ind = 0;			/* sends no events */
	cb->instance_flags = 0;
	cb->fb_region = UDI_X_REGION_NONE;
	cb->n_planes = 1;
	cb->reserved = 0;
	cb->caps = UDI_X_DISPLAY_CAP_FB_MAPPABLE |
		   UDI_X_DISPLAY_CAP_FLUSH_DATA | UDI_X_DISPLAY_CAP_FLIP;
	cb->formats = UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_XRGB8888) |
		      UDI_X_DISPLAY_FMT_MASK(UDI_X_DISPLAY_FMT_RGB565);
	cb->fb_offset = 0;
	cb->fb_size = rd->vram;
	cb->max_width = rd->max_w;
	cb->max_height = rd->max_h;
	cb->pitch_align = BX_PITCH_ALIGN;
	cb->vendor_id = rd->vendor;
	cb->device_id = rd->device;
	cb->n_connectors = 1;
	cb->n_pipes = 1;
	cb->fb_regset = UDI_PCI_BAR_0;
	cb->fb_flags = UDI_X_DISPLAY_FB_WC;
	udi_x_display_bind_ack(cb, UDI_OK);
}

static void
bx_unbind_req(udi_x_display_bind_cb_t *cb)
{
	bx_rdata_t *rd = UDI_GCB(cb)->context;

	/*
	 * The scanout stays as it is (a console may still show it).  q[0]
	 * may be in the engine or waiting for UDI_BUF_ALLOC: it finishes
	 * and its q_next acks the unbind; the rest are refused now
	 * (META_CATALOGUE.md 1.5).
	 */
	rd->child_unbind = cb;
	q_terminate(rd, 1);
	child_unbind_try(rd);
}

static void
bx_connector_req(udi_x_display_conn_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CONN);
}

static void
bx_modes_req(udi_x_display_modes_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODES);
}

static void
bx_modeset_req(udi_x_display_modeset_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_MODESET);
}

static void
bx_flip_req(udi_x_display_flip_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLIP);
}

static void
bx_flush_req(udi_x_display_flush_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_FLUSH);
}

static void
bx_ctrl_req(udi_x_display_ctrl_cb_t *cb)
{
	q_put(UDI_GCB(cb)->context, UDI_GCB(cb), Q_CTRL);
}

static void
bx_event_res(udi_x_display_event_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));	/* we send none; never reached */
}

/* ---- management ------------------------------------------------------------- */

static void
bx_usage_ind(udi_usage_cb_t *cb, udi_ubit8_t resource_level)
{
	(void)resource_level;
	udi_usage_res(cb);
}

static void
bx_enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		cb->attr_valid_length = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, BX_OPS_DISP);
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
bx_devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t mgmt_op, udi_ubit8_t parent_id)
{
	bx_rdata_t *rd = UDI_GCB(cb)->context;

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
bx_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	bx_rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;
	int i;

	for (i = 0; i < 2; i++) {
		if (rd->regs[i] != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(rd->regs[i]);
		rd->regs[i] = UDI_NULL_PIO_HANDLE;
	}
	if (rd->cfg != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->cfg);
	if (rd->fb != UDI_NULL_PIO_HANDLE)
		udi_pio_unmap(rd->fb);
	rd->cfg = rd->fb = UDI_NULL_PIO_HANDLE;
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->path != UDI_NULL_BUF_PATH)
		udi_buf_path_free(rd->path);
	rd->path = UDI_NULL_BUF_PATH;
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	rd->gcb = NULL;
	rd->bind_gcb = NULL;
	rd->unbind = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
bx_final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- parent (bus) bind: probe ------------------------------------------------ */

static void bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);
static void bind_mem_got(udi_cb_t *gcb, void *mem);
static void bind_path_got(udi_cb_t *gcb, udi_buf_path_t path);
static udi_instance_attr_get_call_t bind_vendor_got, bind_device_got;
static void bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);

static void
bind_finish(bx_rdata_t *rd, udi_status_t st)
{
	udi_cb_t *ev = rd->active_cb;

	rd->active_cb = NULL;
	udi_channel_event_complete(UDI_MCB(ev, udi_channel_event_cb_t), st);
}

static void
bx_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	bx_rdata_t *rd = UDI_GCB(cb)->context;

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
bx_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		udi_ubit8_t endianness, udi_status_t st)
{
	bx_rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	udi_dma_constraints_free(constraints);	/* no DMA on this device */
	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->bind_gcb = UDI_GCB(cb);
	udi_cb_alloc(bind_gcb_got, rd->bind_gcb, BX_CB_GCB, UDI_NULL_CHANNEL);
}

static void
bind_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	bx_rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->gcb = new_cb;
	udi_buf_path_alloc(bind_path_got, gcb);
}

static void
bind_path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	bx_rdata_t *rd = gcb->context;

	rd->path = path;
	udi_mem_alloc(bind_mem_got, gcb, VM_MEMSIZE, UDI_MEM_MOVABLE);
}

static void
bind_mem_got(udi_cb_t *gcb, void *mem)
{
	bx_rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_instance_attr_get(bind_vendor_got, gcb, "pci_vendor_id", 0,
			      rd->attr, sizeof (rd->attr));
}

/* The bridge gives a PC's ISA devices the attributes of a PCI function, but
 * they have no configuration space: ask before it is mapped. */
static void
bind_vendor_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	bx_rdata_t *rd = gcb->context;

	if (type == UDI_ATTR_UBIT32 && len == sizeof (rd->attr) &&
	    UDI_ATTR32_GET(rd->attr) == ISA_VENDOR) {
		rd->isa = TRUE;
		rd->vendor = ISA_VENDOR;
		udi_instance_attr_get(bind_device_got, gcb, "pci_device_id", 0,
				      rd->attr, sizeof (rd->attr));
		return;
	}
	rd->step = 0;
	udi_pio_map(bind_pio_got, gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
bind_device_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	bx_rdata_t *rd = gcb->context;

	if (type == UDI_ATTR_UBIT32 && len == sizeof (rd->attr))
		rd->device = (udi_ubit16_t)UDI_ATTR32_GET(rd->attr);
	rd->class_code = 0x030000;		/* a VGA, by its device line */
	rd->step = 3;
	udi_pio_map(bind_pio_got, gcb, ISA_VGA_REGS, 0, ISA_VGA_LEN, vm_list,
		    NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void probe_cfg_done(bx_rdata_t *rd, udi_status_t st);
static void probe_done(bx_rdata_t *rd, udi_status_t st);

static void
bind_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	bx_rdata_t *rd = gcb->context;

	switch (rd->step) {
	case 0:			/* config space: identity, class */
		rd->cfg = h;
		s_begin(rd);
		R32(rd, 0x00);
		R32(rd, 0x08);
		R32(rd, 0x10);			/* BAR0 */
		R32(rd, 0x18);			/* BAR2 */
		vm_run(rd, rd->cfg, probe_cfg_done);
		return;
	case 1:			/* EDID, VGA ports, DISPI */
		rd->regs[SET_DISPI] = h;
		s_begin(rd);
		rd->pr_dispi = dr(rd, DISPI_ID);
		dr(rd, DISPI_VMEM_64K);
		dr(rd, DISPI_ENABLE);
		if (!rd->isa) {
			int i;

			rd->pr_mmio = R32(rd, BX_EXT_SIZE);
			for (i = 0; i < UDI_X_EDID_LEN; i += 4)
				R32(rd, BX_EDID + i);
		}
		/* A VGA core?  Its sequencer index keeps what is written.
		 * bochs-display has nothing at this offset. */
		W8(rd, vga_reg(rd, VGA_SEQ_INDEX), 5);
		rd->pr_vga = R8(rd, vga_reg(rd, VGA_SEQ_INDEX));
		W8(rd, vga_reg(rd, VGA_SEQ_INDEX), 2);
		R8(rd, vga_reg(rd, VGA_SEQ_INDEX));
		R8(rd, vga_reg(rd, VGA_MISC_R));
		vm_regs(rd, probe_done);
		return;
	case 3:			/* ISA: the VGA ports, then DISPI's */
		rd->regs[SET_VGA] = h;
		rd->step = 1;
		udi_pio_map(bind_pio_got, gcb, ISA_DISPI, 0, ISA_DISPI_LEN,
			    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0,
			    0);
		return;
	default:		/* set 0: the framebuffer, for flush data */
		rd->fb = h;
		build_modes(rd);
		udi_debug_printf("bochs: %04x:%04x %s, class %06x, %u KiB VRAM, max "
				 "%ux%u, %d modes%s\n", (unsigned)rd->vendor,
				 (unsigned)rd->device, rd->vga ? "VGA core" :
				 "no VGA core", (unsigned)rd->class_code,
				 (unsigned)(rd->vram >> 10),
				 (unsigned)rd->max_w, (unsigned)rd->max_h,
				 rd->n_modes, rd->edid_ok ? " (EDID)" : "");
		bind_finish(rd, UDI_OK);
		return;
	}
}

static void
probe_cfg_done(bx_rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t id = s_val(rd, 0), cls = s_val(rd, 1);

	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	rd->vendor = (udi_ubit16_t)(id & 0xFFFF);
	rd->device = (udi_ubit16_t)(id >> 16);
	rd->class_code = cls >> 8;
	/* QEMU leaves BAR2 out with mmio=off.  An address of 0 is a BAR that
	 * nobody has assigned: its low bits can still be set. */
	if ((s_val(rd, 2) & ~0xFUL) == 0 || (s_val(rd, 2) & 1) ||
	    (s_val(rd, 3) & ~0xFUL) == 0 || (s_val(rd, 3) & 1)) {
		udi_debug_printf("bochs: no framebuffer or no register BAR "
				 "(%08x, %08x)\n", (unsigned)s_val(rd, 2),
				 (unsigned)s_val(rd, 3));
		bind_finish(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->step = 1;
	udi_pio_map(bind_pio_got, rd->bind_gcb, UDI_PCI_BAR_2, 0, BX_MMIO_LEN,
		    vm_list, NELEM(vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
caps_done(bx_rdata_t *rd, udi_status_t st)
{
	static const udi_ubit16_t one = 1;

	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	/* rd->n == 0: no GETCAPS script ran; assume a limit */
	rd->max_w = rd->n == 0 ? 0 :
		(udi_ubit16_t)d_val(rd, (udi_ubit16_t)rd->step, 0);
	rd->max_h = rd->n == 0 ? 0 :
		(udi_ubit16_t)d_val(rd, (udi_ubit16_t)rd->step, 1);
	if (rd->max_w < 640 || rd->max_h < 480) {
		rd->max_w = 2560;
		rd->max_h = 1600;
	}
	rd->step = 2;
	/* Pixels are bytes in the device's order, but COPY takes them in
	 * pairs: the processor's own byte order keeps each pair as it is. */
	udi_pio_map(bind_pio_got, rd->bind_gcb, UDI_PCI_BAR_0, 0, rd->vram,
		    vm_list, NELEM(vm_list),
		    *(const udi_ubit8_t *)&one != 0 ? UDI_PIO_LITTLE_ENDIAN :
		    UDI_PIO_BIG_ENDIAN, 0, 0);
}

static void
probe_done(bx_rdata_t *rd, udi_status_t st)
{
	udi_ubit32_t id, i, w;
	udi_ubit16_t r = rd->pr_mmio;

	if (st != UDI_OK) {
		bind_finish(rd, st);
		return;
	}
	id = d_val(rd, rd->pr_dispi, 0);
	if ((id & 0xFFF0) != DISPI_ID0) {
		udi_debug_printf("bochs: no DISPI interface (ID 0x%04x)\n",
				 (unsigned)id);
		bind_finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->vram = d_val(rd, rd->pr_dispi, 1) << 16;
	if (rd->vram < (1UL << 20)) {
		udi_debug_printf("bochs: VRAM size %u KiB unusable\n",
				 (unsigned)(rd->vram >> 10));
		bind_finish(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->ext_endian = !rd->isa && s_val(rd, r) >= 8 &&
			 s_val(rd, r) != 0xFFFFFFFFUL;
	for (i = 0; !rd->isa && i < UDI_X_EDID_LEN / 4; i++) {
		w = s_val(rd, (udi_ubit16_t)(r + 1 + i));
		rd->edid[4 * i] = (udi_ubit8_t)w;
		rd->edid[4 * i + 1] = (udi_ubit8_t)(w >> 8);
		rd->edid[4 * i + 2] = (udi_ubit8_t)(w >> 16);
		rd->edid[4 * i + 3] = (udi_ubit8_t)(w >> 24);
	}
	rd->edid_ok = !rd->isa && udi_x_edid_valid(rd->edid);
	r = rd->pr_vga;
	rd->vga = s_val(rd, r) == 5 && s_val(rd, (udi_ubit16_t)(r + 2)) == 2;
	rd->vga_misc = (udi_ubit8_t)s_val(rd, (udi_ubit16_t)(r + 3));
	/*
	 * Maximum resolution: GETCAPS.  It leaves a screen that the firmware
	 * has lit alone, as ENABLED does not change.  bochs-display has no
	 * GETCAPS: it would return the size of the last mode.
	 */
	s_begin(rd);
	if (!rd->vga) {
		caps_done(rd, UDI_OK);
		return;
	}
	w = d_val(rd, rd->pr_dispi, 2) & ~(udi_ubit32_t)DISPI_GETCAPS;
	dw(rd, DISPI_ENABLE, w | DISPI_GETCAPS);
	rd->step = dr(rd, DISPI_XRES);
	dr(rd, DISPI_YRES);
	dw(rd, DISPI_ENABLE, w);
	vm_regs(rd, caps_done);
}

static void
bx_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
bx_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- init ------------------------------------------------------------------ */

static udi_mgmt_ops_t bx_mgmt_ops = {
	bx_usage_ind,
	bx_enumerate_req,
	bx_devmgmt_req,
	bx_final_cleanup_req
};

static udi_bus_device_ops_t bx_bus_dev_ops = {
	bx_bus_channel_event_ind,
	bx_bus_bind_ack,
	bx_bus_unbind_ack,
	bx_intr_attach_ack,
	bx_intr_detach_ack
};

static udi_x_display_provider_ops_t bx_disp_ops = {
	bx_disp_channel_event_ind,
	bx_bind_req,
	bx_unbind_req,
	bx_connector_req,
	bx_modes_req,
	bx_modeset_req,
	bx_flip_req,
	bx_flush_req,
	bx_ctrl_req,
	bx_event_res
};

static udi_ubit8_t bx_flags[10] = { 0 };

static udi_primary_init_t bx_primary_init = {
	&bx_mgmt_ops,
	bx_flags,		/* mgmt op flags */
	0,			/* mgmt scratch */
	0,			/* enumeration attr list length */
	sizeof (bx_rdata_t),
	0,			/* child data */
	0			/* per-parent paths */
};

static udi_ops_init_t bx_ops_init_list[] = {
	{ BX_OPS_DEV, BX_META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bx_bus_dev_ops, bx_flags },
	{ BX_OPS_DISP, BX_META_DISP, UDI_X_DISPLAY_PROVIDER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bx_disp_ops, bx_flags },
	{ 0 }
};

static udi_cb_init_t bx_cb_init_list[] = {
	{ BX_CB_BUS_BIND, BX_META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};

static udi_gcb_init_t bx_gcb_init_list[] = {
	{ BX_CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&bx_primary_init,
	NULL,			/* secondary regions */
	bx_ops_init_list,
	bx_cb_init_list,
	bx_gcb_init_list,
	NULL			/* cb_select_list */
};
