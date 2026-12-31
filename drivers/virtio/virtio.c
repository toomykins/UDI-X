/*
 * drivers/virtio/virtio.c -- the virtio transport (PCI and MMIO) and
 * split virtqueue library (see virtio.h for what it does and the
 * driver's side of the contract).  Written from the OASIS VIRTIO 1.2
 * specification; § numbers refer to it.  Strict ISO C90, one region.
 *
 * Transports
 *   The transport is chosen at bind from the enumeration attribute
 *   bus_type: "pci" (or none) is virtio-PCI (§4.1), "platform" is
 *   virtio-MMIO (§4.2; a device-tree `virtio,mmio' node, register set 0
 *   is its register block, interrupt 0 its interrupt).  Everything above
 *   the registers (initialisation order, feature negotiation, queues,
 *   interrupts, teardown) is the same code: each transport is a table
 *   that maps the logical registers (status, feature select, queue
 *   select, ...) to an offset and width in its "common" PIO handle, plus
 *   its notify and ISR trans lists.  A register a transport lacks is
 *   skipped when written and reads as 0.  MMIO version 2 is driven as
 *   modern; version 1 (legacy, QEMU's default for virtio-mmio) is
 *   accepted: no VERSION_1, no FEATURES_OK, queues by page frame number
 *   with QueueAlign 8, which with power-of-two queues of 4 entries and up
 *   puts the used ring exactly where the modern layout does (vq_init).
 *
 * Register access
 *   Every configuration structure the driver touches gets its own PIO
 *   handle (regset = the capability's BAR, base = its offset).  The
 *   common and device-specific structures and PCI configuration space
 *   are driven by one generic trans list, a small register-script
 *   interpreter (the same scheme as drivers/udi_atl1e): the region
 *   builds a script of 16-byte entries {op, offset, a, b} in movable
 *   memory and runs it with one udi_pio_trans.  Ops: write 8/16/32, read
 *   8/16/32 (the value lands in the entry), poll 8 (mask/expect, bounded:
 *   a run out is retried after 1 ms by a timer, within a budget), wait
 *   (a UDI timer), end.  The notify structure has a one-store list
 *   (value and offset from memory); the ISR structure has the interrupt
 *   preprocessing list (read, which acknowledges; zero: unclaimed).
 *
 * Copyright (c) 2026 the UDI-X port authors.  BSD 2-clause.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>

#include "virtio.h"

/* ---- the register-script interpreter ----------------------------------- */

#define OP_END		0
#define OP_W32		1
#define OP_W16		2
#define OP_W8		3
#define OP_R32		4
#define OP_R16		5
#define OP_R8		6
#define OP_POLL8	7
#define OP_WAIT		8
#define OP_POLL32	9

#define E_POLL_LOOPS	50	/* register reads per poll round */

#define E_DONE		0
#define E_WAITING	1
#define E_POLL_OUT	2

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
#define NEXTOP(l)	ADDI(R0, MINUS(1)), SKIPNZ(R0), BR(l)

/*
 * R7 = pc (byte offset of the next entry in mem), R6 = mem address,
 * R0 op, R1 register offset, R2 a, R3 b, R4 data, R5 poll counter.
 * Labels 8 and up are internal.
 */
static udi_pio_trans_t vio_vm_list[] = {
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
	NEXTOP(21), NEXTOP(22), NEXTOP(23), NEXTOP(24), NEXTOP(25),
	NEXTOP(26), NEXTOP(27), NEXTOP(28), NEXTOP(30),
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
	LABEL(27),				/* POLL8: ([off] & a) == b */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(29),
	IMM(R4, 0),
	{ UDI_PIO_IN_IND + R4, B1, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(29),
	IMM(R6, 0), STM(R6, R7), ENDI(E_POLL_OUT),
	LABEL(30),				/* POLL32: as POLL8 */
	IMM(R6, 8), LDM(R6, R5),
	LABEL(31),
	IMM(R4, 0),
	{ UDI_PIO_IN_IND + R4, B4, R1 },
	{ UDI_PIO_AND + R4, B4, R2 },
	{ UDI_PIO_SUB + R4, B4, R3 },
	SKIPNZ(R4), BR(8),
	ADDI(R5, MINUS(1)), SKIPZ(R5), BR(31),
	IMM(R6, 0), STM(R6, R7), ENDI(E_POLL_OUT),
	LABEL(28),				/* WAIT: hand back to region */
	IMM(R6, 0), STM(R6, R7), ENDI(E_WAITING),
	LABEL(20),				/* END */
	ENDI(E_DONE)
};

/* notify (§4.1.4.4): mem[0] = queue index, mem[1] = offset */
static udi_pio_trans_t vio_kick_list[] = {
	IMM(R6, 0), LDM(R6, R0),
	IMM(R6, 4), LDM(R6, R1),
	{ UDI_PIO_OUT_IND + R0, B2, R1 },
	ENDI(0)
};

/* MMIO notify (§4.2.2): QueueNotify is a 32-bit register */
static udi_pio_trans_t vio_mmio_kick_list[] = {
	IMM(R6, 0), LDM(R6, R0),
	IMM(R6, 4), LDM(R6, R1),
	{ UDI_PIO_OUT_IND + R0, B4, R1 },
	ENDI(0)
};

/*
 * Interrupt preprocessing (§4.1.4.5): reading the ISR status byte
 * returns and clears it and deasserts INTx.  Zero: not ours.  Else the
 * byte is the intr_result.
 */
static udi_pio_trans_t vio_isr_list[] = {
	/* 0: arming; touches nothing, raises no event */
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),		/* normal, flow-ctl, overrun */
	IMM(R0, 0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B1, 0 },
	SKIPNZ(R0), BR(9),
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

/*
 * MMIO interrupt preprocessing (§4.2.2): the handle starts at
 * InterruptStatus; the bits read are written back to InterruptACK (+4),
 * which deasserts the line.  The result is the low byte (bit 0 used
 * buffer, bit 1 configuration change, as the PCI ISR byte); all ones (a
 * device gone) gives 0xFF, which the event handler takes as removal.
 */
static udi_pio_trans_t vio_mmio_isr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IMM(R0, 0),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B4, 0 },
	SKIPNZ(R0), BR(9),
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, B4, 4 },
	IMM(R1, 0xFF),
	{ UDI_PIO_AND + R0, B4, R1 },
	{ UDI_PIO_END, B2, R0 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- the transports' register maps ---------------------------------------- */

/* {offset, width}; width 0: the transport has no such register */
static const vio_reg_t vio_regs_pci[VR_N] = {
	{ VIRTIO_PCI_STATUS, 1 },	{ VIRTIO_PCI_DFSELECT, 4 },
	{ VIRTIO_PCI_DF, 4 },		{ VIRTIO_PCI_GFSELECT, 4 },
	{ VIRTIO_PCI_GF, 4 },		{ VIRTIO_PCI_Q_SELECT, 2 },
	{ VIRTIO_PCI_Q_SIZE, 2 },	{ VIRTIO_PCI_Q_SIZE, 2 },
	{ VIRTIO_PCI_Q_ENABLE, 2 },	{ VIRTIO_PCI_Q_DESCLO, 4 },
	{ VIRTIO_PCI_Q_DESCHI, 4 },	{ VIRTIO_PCI_Q_AVAILLO, 4 },
	{ VIRTIO_PCI_Q_AVAILHI, 4 },	{ VIRTIO_PCI_Q_USEDLO, 4 },
	{ VIRTIO_PCI_Q_USEDHI, 4 },	{ VIRTIO_PCI_CFG_GENERATION, 1 },
	{ VIRTIO_PCI_NUM_QUEUES, 2 },	{ VIRTIO_PCI_Q_MSIX, 2 },
	{ VIRTIO_PCI_Q_NOFF, 2 },	{ 0, 0 }, { 0, 0 }, { 0, 0 }
};

static const vio_reg_t vio_regs_mmio[VR_N] = {
	{ VIRTIO_MMIO_STATUS, 4 },	{ VIRTIO_MMIO_DFSEL, 4 },
	{ VIRTIO_MMIO_DF, 4 },		{ VIRTIO_MMIO_GFSEL, 4 },
	{ VIRTIO_MMIO_GF, 4 },		{ VIRTIO_MMIO_QSEL, 4 },
	{ VIRTIO_MMIO_QNUM_MAX, 4 },	{ VIRTIO_MMIO_QNUM, 4 },
	{ VIRTIO_MMIO_QREADY, 4 },	{ VIRTIO_MMIO_QDESCLO, 4 },
	{ VIRTIO_MMIO_QDESCHI, 4 },	{ VIRTIO_MMIO_QAVAILLO, 4 },
	{ VIRTIO_MMIO_QAVAILHI, 4 },	{ VIRTIO_MMIO_QUSEDLO, 4 },
	{ VIRTIO_MMIO_QUSEDHI, 4 },	{ VIRTIO_MMIO_CFG_GENERATION, 4 },
	{ 0, 0 },			{ 0, 0 },
	{ 0, 0 },			{ 0, 0 }, { 0, 0 }, { 0, 0 }
};

/* MMIO version 1 (§4.2.4): queues by page frame number */
static const vio_reg_t vio_regs_mmio_legacy[VR_N] = {
	{ VIRTIO_MMIO_STATUS, 4 },	{ VIRTIO_MMIO_DFSEL, 4 },
	{ VIRTIO_MMIO_DF, 4 },		{ VIRTIO_MMIO_GFSEL, 4 },
	{ VIRTIO_MMIO_GF, 4 },		{ VIRTIO_MMIO_QSEL, 4 },
	{ VIRTIO_MMIO_QNUM_MAX, 4 },	{ VIRTIO_MMIO_QNUM, 4 },
	{ 0, 0 },			{ 0, 0 },
	{ 0, 0 },			{ 0, 0 },
	{ 0, 0 },			{ 0, 0 },
	{ 0, 0 },			{ 0, 0 },
	{ 0, 0 },			{ 0, 0 },
	{ 0, 0 },			{ VIRTIO_MMIO_GUEST_PAGE_SIZE, 4 },
	{ VIRTIO_MMIO_QALIGN, 4 },	{ VIRTIO_MMIO_QPFN, 4 }
};

#define VIO_LEGACY_QALIGN	8	/* see the header comment */

/* ---- little-endian helpers ------------------------------------------------- */

udi_ubit16_t
vio_le16(const void *p)
{
	const udi_ubit8_t *b = p;

	return (udi_ubit16_t)(b[0] | (b[1] << 8));
}

udi_ubit32_t
vio_le32(const void *p)
{
	const udi_ubit8_t *b = p;

	return (udi_ubit32_t)b[0] | ((udi_ubit32_t)b[1] << 8) |
	       ((udi_ubit32_t)b[2] << 16) | ((udi_ubit32_t)b[3] << 24);
}

void
vio_put16(void *p, udi_ubit16_t v)
{
	udi_ubit8_t *b = p;

	b[0] = (udi_ubit8_t)(v & 0xFF);
	b[1] = (udi_ubit8_t)(v >> 8);
}

void
vio_put32(void *p, udi_ubit32_t v)
{
	udi_ubit8_t *b = p;

	b[0] = (udi_ubit8_t)(v & 0xFF);
	b[1] = (udi_ubit8_t)((v >> 8) & 0xFF);
	b[2] = (udi_ubit8_t)((v >> 16) & 0xFF);
	b[3] = (udi_ubit8_t)(v >> 24);
}

/* ---- the engine ------------------------------------------------------------- */

static void
s_begin(vio_dev_t *v)
{
	v->e_n = 0;
}

static udi_ubit16_t
s_op(vio_dev_t *v, udi_ubit32_t op, udi_ubit32_t off, udi_ubit32_t a,
     udi_ubit32_t b)
{
	udi_ubit32_t *w;

	udi_assert(v->e_n < VIO_E_MAXENT - 1);
	w = v->e_mem + VIO_E_HDR / 4 + 4 * v->e_n;
	w[0] = op;
	w[1] = off;
	w[2] = a;
	w[3] = b;
	return v->e_n++;
}

#define W32(v, o, x)	s_op((v), OP_W32, (o), (x), 0)
#define W16(v, o, x)	s_op((v), OP_W16, (o), (x), 0)
#define W8(v, o, x)	s_op((v), OP_W8, (o), (x), 0)
#define RD32(v, o)	s_op((v), OP_R32, (o), 0, 0)
#define RD16(v, o)	s_op((v), OP_R16, (o), 0, 0)
#define RD8(v, o)	s_op((v), OP_R8, (o), 0, 0)
#define POLL8(v, o, m, x) s_op((v), OP_POLL8, (o), (m), (x))

#define S_NONE		0xFFFF	/* the index of a read not made */

static udi_ubit32_t
s_val(vio_dev_t *v, udi_ubit16_t i)
{
	if (i == S_NONE)
		return 0;
	return v->e_mem[VIO_E_HDR / 4 + 4 * i + 2];
}

/* logical register r of the transport: write, read, poll */
static void
s_wr(vio_dev_t *v, int r, udi_ubit32_t x)
{
	const vio_reg_t *g = &v->regs[r];

	if (g->width != 0)
		s_op(v, g->width == 4 ? OP_W32 : g->width == 2 ? OP_W16 :
		     OP_W8, g->off, x, 0);
}

static udi_ubit16_t
s_rd(vio_dev_t *v, int r)
{
	const vio_reg_t *g = &v->regs[r];

	if (g->width == 0)
		return S_NONE;
	return s_op(v, g->width == 4 ? OP_R32 : g->width == 2 ? OP_R16 :
		    OP_R8, g->off, 0, 0);
}

static void
s_poll(vio_dev_t *v, int r, udi_ubit32_t mask, udi_ubit32_t expect)
{
	const vio_reg_t *g = &v->regs[r];

	s_op(v, g->width == 4 ? OP_POLL32 : OP_POLL8, g->off, mask, expect);
}

static void e_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
			 udi_ubit16_t result);
static void config_event(vio_dev_t *v);
static void td_step(vio_dev_t *v);

static void
e_resume(udi_cb_t *gcb)
{
	vio_dev_t *v = gcb->context;

	udi_pio_trans(e_trans_done, gcb, v->e_pio, 0, NULL, v->e_mem);
}

static void
e_wait(vio_dev_t *v, udi_ubit32_t ms)
{
	udi_time_t t;

	t.seconds = ms / 1000;
	t.nanoseconds = (ms % 1000) * 1000000UL;
	udi_timer_start(e_resume, v->e_gcb, t);
}

/* the engine went idle: work that waited for it */
static void
e_idle(vio_dev_t *v)
{
	if (v->e_busy)
		return;
	if (v->unbind_mgmt != NULL && v->step == 0) {
		td_step(v);
		return;
	}
	if (v->cfg_pending && v->running && v->unbind_mgmt == NULL) {
		v->cfg_pending = FALSE;
		config_event(v);
	}
}

static void
e_trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
	     udi_ubit16_t result)
{
	vio_dev_t *v = gcb->context;
	udi_ubit32_t pc;
	vio_done_t *done;

	(void)buf;
	if (st == UDI_OK && result == E_WAITING) {
		pc = v->e_mem[0];
		e_wait(v, v->e_mem[pc / 4 - 2]);	/* the WAIT entry's a */
		return;
	}
	if (st == UDI_OK && result == E_POLL_OUT && v->e_poll_ms > 0) {
		v->e_poll_ms--;
		v->e_mem[0] -= 16;			/* run that poll again */
		e_wait(v, 1);
		return;
	}
	if (st == UDI_OK && result != E_DONE) {
		udi_debug_printf("%s: register script failed (%d) at entry "
				 "%d\n", v->drv->name, (int)result,
				 (int)((v->e_mem[0] - VIO_E_HDR) / 16 - 1));
		st = UDI_STAT_HW_PROBLEM;
	}
	v->e_busy = FALSE;
	done = v->e_done;
	v->e_done = NULL;
	done(v, st);
	e_idle(v);
}

/* Run the built script on pio; done(v, status) when it finishes. */
static void
e_run(vio_dev_t *v, udi_pio_handle_t pio, udi_ubit32_t poll_ms,
      vio_done_t *done)
{
	udi_assert(!v->e_busy);
	s_op(v, OP_END, 0, 0, 0);
	v->e_mem[0] = VIO_E_HDR;
	v->e_mem[1] = 0;
	v->e_mem[2] = E_POLL_LOOPS;
	v->e_mem[3] = 0;
	v->e_busy = TRUE;
	v->e_pio = pio;
	v->e_poll_ms = poll_ms;
	v->e_done = done;
	udi_pio_trans(e_trans_done, v->e_gcb, pio, 0, NULL, v->e_mem);
}

/* ---- notifications ------------------------------------------------------------ */

static void k_go(vio_dev_t *v);

static void
k_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	vio_dev_t *v = gcb->context;

	(void)buf; (void)st; (void)result;
	v->k_busy = FALSE;
	if (v->k_pending != 0 && v->running)
		k_go(v);
	else if (v->unbind_mgmt != NULL && v->step == 0)
		td_step(v);
}

static void
k_go(vio_dev_t *v)
{
	udi_ubit8_t i;

	for (i = 0; i < VIO_MAX_VQ; i++)
		if (v->k_pending & ((udi_ubit32_t)1 << i))
			break;
	v->k_pending &= ~((udi_ubit32_t)1 << i);
	v->k_busy = TRUE;
	v->vq[i].n_kicks++;
	v->k_mem[0] = v->vq[i].index;
	v->k_mem[1] = (udi_ubit32_t)v->vq[i].notify_off * v->notify_mult;
	udi_pio_trans(k_done, v->k_gcb, v->notify, 0, NULL, v->k_mem);
}

static void
kick(vio_dev_t *v, vio_vq_t *q)
{
	if (!v->running || v->broken || v->gone)
		return;
	v->k_pending |= (udi_ubit32_t)1 << (q - v->vq);
	if (!v->k_busy)
		k_go(v);
}

/* ---- virtqueues (§2.7) ------------------------------------------------------- */

#define DESC(q, i)	((udi_ubit8_t *)(q)->ring.va + VIRTQ_DESC_SIZE * (i))
#define AVAIL(q)	((udi_ubit8_t *)(q)->ring.va + (q)->avail_off)
#define USED(q)		((udi_ubit8_t *)(q)->ring.va + (q)->used_off)

/* lay the queue out in its page and thread the free list */
static void
vq_init(vio_vq_t *q)
{
	udi_ubit16_t i;

	q->avail_off = (udi_ubit16_t)(VIRTQ_DESC_SIZE * q->size);
	q->used_off = (udi_ubit16_t)((q->avail_off + 6 + 2 * q->size + 3) &
				     ~3);
	udi_assert(q->used_off + 6 + 8 * (udi_ubit32_t)q->size <= VIO_PAGE);
	udi_memset(q->ring.va, 0, VIO_PAGE);
	for (i = 0; i < q->size; i++) {
		vio_put16(DESC(q, i) + 14, (udi_ubit16_t)(i + 1));
		q->cookie[i] = NULL;
	}
	q->free_head = 0;
	q->num_free = q->size;
	q->avail_idx = q->kicked_idx = q->last_used = 0;
	udi_dma_mem_barrier(q->ring.dmah);
}

udi_ubit16_t
vio_vq_free(vio_vq_t *q)
{
	return q->num_free;
}

udi_boolean_t
vio_vq_add(vio_vq_t *q, const vio_seg_t *seg, int nseg, void *cookie)
{
	udi_ubit16_t head = q->free_head, i = head;
	udi_ubit8_t *d;
	int k;

	udi_assert(cookie != NULL && nseg > 0);
	if (q->size == 0 || nseg > (int)q->num_free)
		return FALSE;
	for (k = 0; k < nseg; k++) {
		d = DESC(q, i);
		vio_put32(d, seg[k].bus);
		vio_put32(d + 4, 0);
		vio_put32(d + 8, seg[k].len);
		vio_put16(d + 12, (udi_ubit16_t)((k + 1 < nseg ?
			VIRTQ_DESC_F_NEXT : 0) |
			(seg[k].dev_writes ? VIRTQ_DESC_F_WRITE : 0)));
		i = vio_le16(d + 14);
	}
	q->free_head = i;
	q->num_free = (udi_ubit16_t)(q->num_free - nseg);
	q->cookie[head] = cookie;
	vio_put16(AVAIL(q) + 4 + 2 * (q->avail_idx % q->size), head);
	q->avail_idx++;
	return TRUE;
}

void
vio_vq_publish(vio_dev_t *v, vio_vq_t *q)
{
	udi_ubit16_t ev, nw = q->avail_idx, old = q->kicked_idx;
	udi_boolean_t need;

	if (q->size == 0)
		return;
	udi_dma_mem_barrier(q->ring.dmah);	/* descriptors, ring entries */
	vio_put16(AVAIL(q) + 2, nw);
	udi_dma_mem_barrier(q->ring.dmah);	/* idx before the flags read */
	if (nw == old)
		return;
	if (v->event_idx) {
		/* §2.7.10: vring_need_event(avail_event, new, old) */
		ev = vio_le16(USED(q) + 4 + 8 * q->size);
		need = (udi_ubit16_t)(nw - ev - 1) < (udi_ubit16_t)(nw - old);
	} else
		need = !(vio_le16(USED(q)) & VIRTQ_USED_F_NO_NOTIFY);
	q->kicked_idx = nw;
	if (need)
		kick(v, q);
	else
		q->n_kicks_saved++;
}

void *
vio_vq_used(vio_dev_t *v, vio_vq_t *q, udi_ubit32_t *len)
{
	udi_ubit8_t *e;
	udi_ubit32_t id;
	udi_ubit16_t i, n;
	void *cookie;

	if (q->size == 0 || v->broken)
		return NULL;
	udi_dma_mem_barrier(q->ring.dmah);
	if (vio_le16(USED(q) + 2) == q->last_used)
		return NULL;
	/* the entry, and what the device wrote, after the index */
	udi_dma_mem_barrier(q->ring.dmah);
	e = USED(q) + 4 + 8 * (q->last_used % q->size);
	id = vio_le32(e);
	if (id >= q->size || q->cookie[id] == NULL) {
		udi_debug_printf("%s: queue %d: device returned bad id %u\n",
				 v->drv->name, (int)q->index, (unsigned)id);
		v->broken = TRUE;
		return NULL;
	}
	if (len != NULL)
		*len = vio_le32(e + 4);
	cookie = q->cookie[id];
	q->cookie[id] = NULL;
	/* the chain back on the free list */
	i = (udi_ubit16_t)id;
	for (n = 1; n < q->size &&
	     (vio_le16(DESC(q, i) + 12) & VIRTQ_DESC_F_NEXT); n++)
		i = vio_le16(DESC(q, i) + 14);
	vio_put16(DESC(q, i) + 14, q->free_head);
	q->free_head = (udi_ubit16_t)id;
	q->num_free = (udi_ubit16_t)(q->num_free + n);
	q->last_used++;
	if (v->event_idx)	/* interrupt me at the next one */
		vio_put16(AVAIL(q) + 4 + 2 * q->size, q->last_used);
	return cookie;
}

void *
vio_vq_drain(vio_vq_t *q)
{
	udi_ubit16_t i;
	void *c;

	if (q->size == 0 || q->cookie == NULL)
		return NULL;
	for (i = 0; i < q->size; i++)
		if ((c = q->cookie[i]) != NULL) {
			q->cookie[i] = NULL;
			return c;
		}
	return NULL;
}

/* ---- features ------------------------------------------------------------------ */

udi_boolean_t
vio_has(vio_dev_t *v, udi_ubit32_t bit)
{
	return (v->feat[bit / 32] >> (bit % 32)) & 1;
}

udi_boolean_t
vio_legacy(vio_dev_t *v)
{
	return v->legacy;
}

/* ---- DMA pages -------------------------------------------------------------------- */

static void
pg_got(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
       udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	vio_dev_t *v = gcb->context;
	vio_page_t *p = &v->pg_out[v->pg_i];

	(void)gap; (void)must_swap;
	if (mem == NULL || !single || sg->scgth_num_elements != 1 ||
	    !(sg->scgth_format & UDI_SCGTH_32) ||
	    sg->scgth_elements.el32p[0].block_length < VIO_PAGE) {
		udi_debug_printf("%s: DMA page unusable\n", v->drv->name);
		if (mem != NULL)
			udi_dma_free(h);
		vio_pages_free(v->pg_out, v->pg_i);
		v->pg_done(v, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->va = mem;
	p->dmah = h;
	p->bus = sg->scgth_elements.el32p[0].block_busaddr;
	if (++v->pg_i < v->pg_n) {
		udi_dma_mem_alloc(pg_got, gcb, v->constraints, UDI_DMA_IN |
				  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1,
				  VIO_PAGE, 0);
		return;
	}
	v->pg_done(v, UDI_OK);
}

void
vio_pages_alloc(vio_dev_t *v, vio_page_t *pages, udi_ubit16_t n,
		vio_done_t *done)
{
	udi_ubit16_t i;

	for (i = 0; i < n; i++)
		pages[i].va = NULL;
	v->pg_out = pages;
	v->pg_n = n;
	v->pg_i = 0;
	v->pg_done = done;
	if (n == 0) {
		done(v, UDI_OK);
		return;
	}
	udi_dma_mem_alloc(pg_got, v->a_gcb, v->constraints, UDI_DMA_IN |
			  UDI_DMA_OUT | UDI_DMA_LITTLE_ENDIAN, 1, VIO_PAGE, 0);
}

void
vio_pages_free(vio_page_t *pages, udi_ubit16_t n)
{
	udi_ubit16_t i;

	for (i = 0; i < n; i++)
		if (pages[i].va != NULL) {
			udi_dma_free(pages[i].dmah);
			pages[i].va = NULL;
		}
}

/* ---- device configuration (§4.1.4.3.1: config_generation) --------------------- */

static void x_step(vio_dev_t *v, udi_status_t st);
static void x_gen_done(vio_dev_t *v, udi_status_t st);

/* 4 aligned bytes to write are one 32-bit field (§4.1.3.1): one store, so
 * that the device never sees half of a new value */
static udi_boolean_t
x_word(vio_dev_t *v)
{
	return v->x_nw == 4 && !(v->x_woff & 3);
}

static void
x_read_gen(vio_dev_t *v, vio_done_t *done)
{
	s_begin(v);
	v->e_tmp[7] = s_rd(v, VR_GEN);	/* legacy MMIO: none, reads 0 */
	e_run(v, v->common, 0, done);
}

udi_boolean_t
vio_cfg_xfer(vio_dev_t *v, udi_ubit16_t woff, const udi_ubit8_t *w,
	     udi_ubit8_t nw, udi_ubit16_t roff, udi_ubit16_t rlen,
	     udi_ubit8_t *out, vio_done_t *done)
{
	udi_ubit8_t i;

	if (v->e_busy)
		return FALSE;
	udi_assert(nw <= 4 && rlen <= VIO_CFG_MAX);
	v->x_woff = woff;
	for (i = 0; i < nw; i++)
		v->x_w[i] = w[i];
	v->x_nw = nw;
	v->x_roff = roff;
	v->x_rlen = rlen;
	v->x_out = out;
	v->x_done = done;
	v->x_tries = 0;
	x_read_gen(v, x_gen_done);
	return TRUE;
}

static void
x_gen_done(vio_dev_t *v, udi_status_t st)
{
	udi_ubit16_t o, end;
	udi_ubit8_t i;

	if (st != UDI_OK) {
		v->x_done(v, st);
		return;
	}
	v->x_gen = (udi_ubit8_t)s_val(v, v->e_tmp[7]);
	s_begin(v);
	if (x_word(v))
		W32(v, v->x_woff, vio_le32(v->x_w));
	else
		for (i = 0; i < v->x_nw; i++)
			W8(v, v->x_woff + i, v->x_w[i]);
	o = v->x_roff;
	end = (udi_ubit16_t)(o + v->x_rlen);
	if (v->x_rlen == 2 && !(o & 1))
		RD16(v, o);
	else if ((v->x_rlen == 4 || v->x_rlen == 8) && !(o & 3))
		for (; o < end; o += 4)
			RD32(v, o);
	else
		for (; o < end; o++)
			RD8(v, o);
	e_run(v, v->devcfg, 0, x_step);
}

static void x_check(vio_dev_t *v, udi_status_t st);

static void
x_step(vio_dev_t *v, udi_status_t st)
{
	udi_ubit16_t k = x_word(v) ? 1 : v->x_nw, o = 0;
	udi_ubit32_t val;

	if (st != UDI_OK) {
		v->x_done(v, st);
		return;
	}
	/* the reads follow the writes; widths as x_gen_done chose */
	if (v->x_rlen == 2 && !(v->x_roff & 1))
		vio_put16(v->x_out, (udi_ubit16_t)s_val(v, k));
	else if ((v->x_rlen == 4 || v->x_rlen == 8) && !(v->x_roff & 3))
		for (; o < v->x_rlen; o += 4) {
			val = s_val(v, k++);
			vio_put32(v->x_out + o, val);
		}
	else
		for (; o < v->x_rlen; o++)
			v->x_out[o] = (udi_ubit8_t)s_val(v, k++);
	x_read_gen(v, x_check);
}

static void
x_check(vio_dev_t *v, udi_status_t st)
{
	if (st == UDI_OK && (udi_ubit8_t)s_val(v, v->e_tmp[7]) != v->x_gen &&
	    ++v->x_tries < 8) {
		x_gen_done(v, UDI_OK);		/* changed meanwhile: again */
		return;
	}
	v->x_done(v, st);
}

/* ---- configuration change and interrupts ------------------------------------- */

static void
cfg_status_done(vio_dev_t *v, udi_status_t st)
{
	if (st == UDI_OK) {
		v->status = (udi_ubit8_t)s_val(v, v->e_tmp[6]);
		if (v->status == 0xFF) {
			v->gone = TRUE;
			udi_debug_printf("%s: device gone\n", v->drv->name);
		} else if ((v->status & VIRTIO_STATUS_NEEDS_RESET) &&
			   !v->broken) {
			v->broken = TRUE;
			udi_debug_printf("%s: device needs a reset (status "
					 "0x%02x)\n", v->drv->name,
					 (unsigned)v->status);
		}
	}
	if (v->drv->config_changed != NULL)
		v->drv->config_changed(v);
}

static void
config_event(vio_dev_t *v)
{
	if (v->e_busy) {
		v->cfg_pending = TRUE;
		return;
	}
	s_begin(v);
	v->e_tmp[6] = s_rd(v, VR_STATUS);
	e_run(v, v->common, 0, cfg_status_done);
}

static void
vio_intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	vio_dev_t *v = UDI_GCB(cb)->context;
	udi_ubit16_t isr = cb->intr_result;

	(void)flags;
	v->n_intr++;
	udi_intr_event_rdy(cb);
	if (!v->running || v->unbind_mgmt != NULL || v->gone)
		return;
	if (isr == 0xFF) {			/* all ones: no device */
		v->gone = TRUE;
		udi_debug_printf("%s: ISR reads all ones: device gone\n",
				 v->drv->name);
		if (v->drv->config_changed != NULL)
			v->drv->config_changed(v);
		return;
	}
	if ((isr & VIRTIO_ISR_QUEUE) && v->drv->queue_intr != NULL)
		v->drv->queue_intr(v);
	if (isr & VIRTIO_ISR_CONFIG)
		config_event(v);
}

static void
vio_intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

udi_intr_handler_ops_t vio_intr_handler_ops = {
	vio_intr_channel_event_ind,
	vio_intr_event_ind
};

/* ---- bind (§3.1.1) -------------------------------------------------------------- */

/* bind steps */
#define B_GCBS		0
#define B_MEM		1
#define B_PIO		2
#define B_PCICFG	3
#define B_CAPS		4
#define B_RESET		5
#define B_FEATURES	6
#define B_QUEUE		7
#define B_QSIZE		8
#define B_QDONE		9
#define B_INTR		10
#define B_START		11
#define B_DRIVER_OK	12
#define B_CAPREAD	13
#define B_CAPMULT	14
#define B_ATTR		15	/* bus_type read: PCI from here */
#define B_MMIO_ID	16	/* MMIO identification registers read */

static void b_step(vio_dev_t *v, udi_status_t st);
static void b_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type,
		       udi_size_t len);
static void m_pio_got(udi_cb_t *gcb, udi_pio_handle_t h);
static udi_status_t parse_mmio(vio_dev_t *v);

static void
fail_written(vio_dev_t *v, udi_status_t st)
{
	(void)v; (void)st;
}

static void
bind_fail(vio_dev_t *v, udi_status_t st)
{
	udi_debug_printf("%s: bind failed (step %d, status %d)\n",
			 v->drv->name, (int)v->step, (int)st);
	v->broken = TRUE;
	/* (only a device we began to initialise: an MMIO slot holding
	 * another device type, or an empty one, is not ours to touch) */
	if (v->claimed && v->e_mem != NULL && !v->e_busy &&
	    v->common != UDI_NULL_PIO_HANDLE) {
		/* tell the device (§3.1.1 step 8), best effort */
		s_begin(v);
		s_wr(v, VR_STATUS, VIRTIO_STATUS_FAILED);
		e_run(v, v->common, 0, fail_written);
	}
	udi_channel_event_complete(UDI_MCB(v->active_cb,
				   udi_channel_event_cb_t), st);
}

static void
vio_bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	vio_dev_t *v = UDI_GCB(cb)->context;

	switch (cb->event) {
	case UDI_CHANNEL_BOUND:
		v->drv = &vio_driver;
		v->active_cb = UDI_GCB(cb);
		udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb,
					 udi_bus_bind_cb_t));
		break;
	default:
		udi_channel_event_complete(cb, UDI_OK);
		break;
	}
}

static void b_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
vio_bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
		 udi_ubit8_t endianness, udi_status_t st)
{
	vio_dev_t *v = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(v, st);
		return;
	}
	v->bind_gcb = UDI_GCB(cb);
	v->constraints = constraints;
	v->have_constraints = TRUE;
	v->step = B_GCBS;
	v->si = 0;
	udi_cb_alloc(b_gcb_got, v->bind_gcb, v->drv->cb_gcb, UDI_NULL_CHANNEL);
}

static void
b_gcb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vio_dev_t *v = gcb->context;

	new_cb->context = v;
	switch (v->si++) {
	case 0: v->e_gcb = new_cb; break;
	case 1: v->k_gcb = new_cb; break;
	case 2: v->a_gcb = new_cb; break;
	default: v->d_gcb = new_cb; break;
	}
	if (v->si < 4) {
		udi_cb_alloc(b_gcb_got, gcb, v->drv->cb_gcb, UDI_NULL_CHANNEL);
		return;
	}
	b_step(v, UDI_OK);
}

static void
b_mem_got(udi_cb_t *gcb, void *mem)
{
	vio_dev_t *v = gcb->context;

	if (v->e_mem == NULL) {
		v->e_mem = mem;
		udi_mem_alloc(b_mem_got, gcb, 8, UDI_MEM_MOVABLE);
		return;
	}
	v->k_mem = mem;
	b_step(v, UDI_OK);
}

static void
b_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	vio_dev_t *v = gcb->context;
	vio_cap_t *c;

	switch (v->n_pio++) {
	case 0:
		v->cfg = h;
		b_step(v, UDI_OK);	/* B_PCICFG */
		return;
	case 1:
		v->common = h;
		c = &v->cap[VIRTIO_PCI_CAP_NOTIFY_CFG];
		udi_pio_map(b_pio_got, gcb, c->bar, c->off, c->len,
			    vio_kick_list, NELEM(vio_kick_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 2:
		v->notify = h;
		c = &v->cap[VIRTIO_PCI_CAP_ISR_CFG];
		udi_pio_map(b_pio_got, gcb, c->bar, c->off, c->len,
			    vio_isr_list, NELEM(vio_isr_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 3:
		v->isr = h;
		c = &v->cap[VIRTIO_PCI_CAP_DEVICE_CFG];
		if (!c->found) {	/* e.g. a device type with none */
			v->n_pio++;
			b_step(v, UDI_OK);
			return;
		}
		udi_pio_map(b_pio_got, gcb, c->bar, c->off, c->len,
			    vio_vm_list, NELEM(vio_vm_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	default:
		v->devcfg = h;
		b_step(v, UDI_OK);	/* B_CAPS -> constraints */
		return;
	}
}

static void
b_constraints(udi_cb_t *gcb, udi_dma_constraints_t c, udi_status_t st)
{
	vio_dev_t *v = gcb->context;

	if (st != UDI_OK) {
		bind_fail(v, st);
		return;
	}
	v->constraints = c;
	b_step(v, UDI_OK);
}

/*
 * Parse what the B_PCIHDR/B_CAPREAD/B_CAPMULT scripts read of PCI
 * configuration space into v->pcicfg: the header and, of each
 * capability, its first 16 bytes (plus the notify multiplier).  Not all
 * of it: the data register of a VIRTIO_PCI_CAP_PCI_CFG capability is an
 * access window into a BAR (§4.1.4.9), reading it is an access.
 */
static udi_status_t
parse_caps(vio_dev_t *v)
{
	const udi_ubit8_t *c = v->pcicfg;
	udi_ubit16_t vendor, dev, subdev;
	udi_ubit8_t p, n, t;

	vendor = vio_le16(c);
	dev = vio_le16(c + 2);
	subdev = vio_le16(c + 0x2E);
	v->pci_device = dev;
	if (vendor != VIRTIO_PCI_VENDOR) {
		udi_debug_printf("%s: not a virtio device (%04x:%04x)\n",
				 v->drv->name, vendor, dev);
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	if (dev >= VIRTIO_PCI_TRANS_FIRST && dev <= VIRTIO_PCI_TRANS_LAST) {
		v->transitional = TRUE;
		t = (udi_ubit8_t)subdev;	/* §4.1.2.1: the device type */
	} else if (dev >= VIRTIO_PCI_MODERN_BASE &&
		   dev <= VIRTIO_PCI_MODERN_LAST)
		t = (udi_ubit8_t)(dev - VIRTIO_PCI_MODERN_BASE);
	else {
		udi_debug_printf("%s: unknown virtio PCI id %04x\n",
				 v->drv->name, dev);
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	if (t != v->drv->type) {
		udi_debug_printf("%s: device type %d, not %d\n", v->drv->name,
				 (int)t, (int)v->drv->type);
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	/* §4.1.4: the vendor capabilities; the first of each type wins */
	p = (c[0x06] & 0x10) ? (udi_ubit8_t)(c[0x34] & 0xFC) : 0;
	for (n = 0; p >= 0x40 && n < 48; n++) {
		if (c[p] == PCI_CAP_ID_VNDR && p <= 256 - 16) {
			t = c[p + VIRTIO_PCI_CAP_TYPE];
			if (t >= VIRTIO_PCI_CAP_COMMON_CFG &&
			    t <= VIRTIO_PCI_CAP_DEVICE_CFG && !v->cap[t].found &&
			    c[p + VIRTIO_PCI_CAP_BAR] <= 5) {
				v->cap[t].found = 1;
				v->cap[t].bar = c[p + VIRTIO_PCI_CAP_BAR];
				v->cap[t].off = vio_le32(c + p +
							 VIRTIO_PCI_CAP_OFFSET);
				v->cap[t].len = vio_le32(c + p +
							 VIRTIO_PCI_CAP_LENGTH);
				if (t == VIRTIO_PCI_CAP_NOTIFY_CFG &&
				    p <= 256 - 20)
					v->notify_mult = vio_le32(c + p +
						VIRTIO_PCI_NOTIFY_MULT);
			}
		}
		p = (udi_ubit8_t)(c[p + 1] & 0xFC);
	}
	if (!v->cap[VIRTIO_PCI_CAP_COMMON_CFG].found) {
		udi_debug_printf("%s: %04x:%04x is a legacy-only virtio device "
				 "(no modern capabilities): not supported\n",
				 v->drv->name, vendor, dev);
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (!v->cap[VIRTIO_PCI_CAP_NOTIFY_CFG].found ||
	    !v->cap[VIRTIO_PCI_CAP_ISR_CFG].found ||
	    v->cap[VIRTIO_PCI_CAP_COMMON_CFG].len < VIRTIO_PCI_COMMON_LEN ||
	    v->cap[VIRTIO_PCI_CAP_ISR_CFG].len < 1) {
		udi_debug_printf("%s: incomplete virtio capabilities\n",
				 v->drv->name);
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	/* (udi_debug_printf cuts at 100 bytes: several lines) */
	udi_debug_printf("%s: %04x:%04x, %s\n", v->drv->name, vendor, dev,
			 v->transitional ? "transitional, driven as modern" :
			 "modern");
	udi_debug_printf("%s: common BAR%d+0x%x, notify BAR%d+0x%x x%u\n",
			 v->drv->name, (int)v->cap[1].bar,
			 (unsigned)v->cap[1].off, (int)v->cap[2].bar,
			 (unsigned)v->cap[2].off, (unsigned)v->notify_mult);
	udi_debug_printf("%s: isr BAR%d+0x%x, device BAR%d+0x%x\n",
			 v->drv->name, (int)v->cap[3].bar,
			 (unsigned)v->cap[3].off, (int)v->cap[4].bar,
			 (unsigned)v->cap[4].off);
	return UDI_OK;
}

/* ---- the MMIO transport's bind steps ------------------------------------------- */

/* the attributes the bind reads: bus_type, then (platform) reg 0's size */
static void
b_attr_got(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	vio_dev_t *v = gcb->context;

	if (v->si == 0) {
		v->pcicfg[63] = 0;
		if (type == UDI_ATTR_STRING &&
		    udi_strcmp((char *)v->pcicfg, "platform") == 0) {
			v->transport = VIO_T_MMIO;
			v->si = 1;
			udi_instance_attr_get(b_attr_got, gcb, "plat_reg0_size",
					      0, v->pcicfg, 64);
			return;
		}
		/* "pci", or no bus_type: the PCI transport */
		v->transport = VIO_T_PCI;
		v->regs = vio_regs_pci;
		b_step(v, UDI_OK);			/* B_ATTR */
		return;
	}
	v->mmio_size = (type == UDI_ATTR_UBIT32 && len == 4) ?
		       UDI_ATTR32_GET(v->pcicfg) : VIRTIO_MMIO_CONFIG + 0x100;
	if (v->mmio_size < VIRTIO_MMIO_CONFIG) {
		udi_debug_printf("%s: MMIO register block of %u bytes is too "
				 "small\n", v->drv->name,
				 (unsigned)v->mmio_size);
		bind_fail(v, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	v->regs = vio_regs_mmio;		/* until the version is read */
	v->n_pio = 0;
	udi_pio_map(m_pio_got, gcb, 0, 0, VIRTIO_MMIO_CONFIG, vio_vm_list,
		    NELEM(vio_vm_list), UDI_PIO_LITTLE_ENDIAN, 0, 0);
}

static void
m_pio_got(udi_cb_t *gcb, udi_pio_handle_t h)
{
	vio_dev_t *v = gcb->context;

	switch (v->n_pio++) {
	case 0:
		/* §4.2.3.1.1: magic, version, device and vendor ids */
		v->common = h;
		v->step = B_MMIO_ID;
		s_begin(v);
		RD32(v, VIRTIO_MMIO_MAGIC);
		RD32(v, VIRTIO_MMIO_VERSION);
		RD32(v, VIRTIO_MMIO_DEVICE_ID);
		RD32(v, VIRTIO_MMIO_VENDOR_ID);
		e_run(v, v->common, 0, b_step);
		return;
	case 1:
		v->notify = h;
		udi_pio_map(m_pio_got, gcb, 0, VIRTIO_MMIO_ISR, 8,
			    vio_mmio_isr_list, NELEM(vio_mmio_isr_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case 2:
		v->isr = h;
		if (v->mmio_size > VIRTIO_MMIO_CONFIG) {
			udi_pio_map(m_pio_got, gcb, 0, VIRTIO_MMIO_CONFIG,
				    v->mmio_size - VIRTIO_MMIO_CONFIG,
				    vio_vm_list, NELEM(vio_vm_list),
				    UDI_PIO_LITTLE_ENDIAN, 0, 0);
			return;
		}
		v->step = B_CAPS;		/* no device configuration */
		b_step(v, UDI_OK);
		return;
	default:
		v->devcfg = h;
		v->step = B_CAPS;		/* -> constraints */
		b_step(v, UDI_OK);
		return;
	}
}

static udi_status_t
parse_mmio(vio_dev_t *v)
{
	udi_ubit32_t magic = s_val(v, 0), ver = s_val(v, 1);
	udi_ubit32_t dev = s_val(v, 2), vendor = s_val(v, 3);

	if (magic != VIRTIO_MMIO_MAGIC_VALUE) {
		udi_debug_printf("%s: no virtio-mmio magic (0x%08x)\n",
				 v->drv->name, (unsigned)magic);
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	if (ver != 1 && ver != 2) {
		udi_debug_printf("%s: virtio-mmio version %u not supported\n",
				 v->drv->name, (unsigned)ver);
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (dev != v->drv->type) {
		/* 0: an empty slot (QEMU's virt has a row of them) */
		udi_debug_printf("%s: virtio-mmio slot holds device type %u, "
				 "not %u\n", v->drv->name, (unsigned)dev,
				 (unsigned)v->drv->type);
		return UDI_STAT_NOT_UNDERSTOOD;
	}
	v->legacy = ver == 1;
	v->regs = v->legacy ? vio_regs_mmio_legacy : vio_regs_mmio;
	v->notify_mult = 0;
	udi_debug_printf("%s: virtio-mmio version %u (%s), vendor 0x%x, "
			 "%u bytes\n", v->drv->name, (unsigned)ver,
			 v->legacy ? "legacy" : "modern", (unsigned)vendor,
			 (unsigned)v->mmio_size);
	return UDI_OK;
}

static void b_ring_got(vio_dev_t *v, udi_status_t st);
static void b_intr_channel(udi_cb_t *gcb, udi_channel_t ch);
static void b_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb);
static void b_cookies_got(udi_cb_t *gcb, void *mem);

static void
b_step(vio_dev_t *v, udi_status_t st)
{
	static const udi_dma_constraints_attr_spec_t attrs[] = {
		{ UDI_DMA_ADDRESSABLE_BITS, 32 },
		{ UDI_DMA_SCGTH_MAX_ELEMENTS, 1 },
		{ UDI_DMA_SCGTH_FORMAT, UDI_SCGTH_32 | UDI_SCGTH_DRIVER_MAPPED },
		{ UDI_DMA_ELEMENT_ALIGNMENT_BITS, 12 }
	};
	vio_vq_t *q;
	vio_cap_t *c;
	udi_ubit32_t want, sz;
	udi_ubit8_t s, p;

	if (st != UDI_OK) {
		bind_fail(v, st);
		return;
	}
	switch (v->step) {
	case B_GCBS:
		v->step = B_MEM;
		udi_mem_alloc(b_mem_got, v->bind_gcb, VIO_E_MEMSIZE,
			      UDI_MEM_MOVABLE);
		return;
	case B_MEM:
		/* which transport: the bus binding says (b_attr_got) */
		v->step = B_ATTR;
		v->si = 0;
		udi_instance_attr_get(b_attr_got, v->bind_gcb, "bus_type", 0,
				      v->pcicfg, 64);
		return;
	case B_MMIO_ID:
		st = parse_mmio(v);
		if (st != UDI_OK) {
			bind_fail(v, st);
			return;
		}
		udi_pio_map(m_pio_got, v->bind_gcb, 0, VIRTIO_MMIO_QNOTIFY, 4,
			    vio_mmio_kick_list, NELEM(vio_mmio_kick_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case B_ATTR:
		v->step = B_PIO;
		v->n_pio = 0;
		udi_pio_map(b_pio_got, v->bind_gcb, UDI_PCI_CONFIG_SPACE, 0, 256,
			    vio_vm_list, NELEM(vio_vm_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case B_PIO:
		/* the configuration header (§4.1.4: then the capabilities) */
		v->step = B_CAPREAD;
		v->cap_p = 0;
		v->cap_n = 0;
		s_begin(v);
		for (s = 0; s < 16; s++)
			RD32(v, 4U * s);
		e_run(v, v->cfg, 0, b_step);
		return;
	case B_CAPREAD:
	case B_CAPMULT:
		/* what the last script read: header, capability or mult */
		if (v->step == B_CAPMULT)
			vio_put32(v->pcicfg + v->cap_p + VIRTIO_PCI_NOTIFY_MULT,
				  s_val(v, 0));
		else
			for (s = 0; s < (v->cap_p ? 4 : 16); s++)
				vio_put32(v->pcicfg + v->cap_p + 4 * s,
					  s_val(v, s));
		if (v->cap_p == 0)	/* header: the first capability */
			p = (v->pcicfg[0x06] & 0x10) ?
			    (udi_ubit8_t)(v->pcicfg[0x34] & 0xFC) : 0;
		else if (v->step == B_CAPREAD &&
			 v->pcicfg[v->cap_p] == PCI_CAP_ID_VNDR &&
			 v->pcicfg[v->cap_p + VIRTIO_PCI_CAP_TYPE] ==
			 VIRTIO_PCI_CAP_NOTIFY_CFG && v->cap_p <= 256 - 20) {
			v->step = B_CAPMULT;	/* its multiplier too */
			s_begin(v);
			RD32(v, (udi_ubit32_t)v->cap_p + VIRTIO_PCI_NOTIFY_MULT);
			e_run(v, v->cfg, 0, b_step);
			return;
		} else
			p = (udi_ubit8_t)(v->pcicfg[v->cap_p + 1] & 0xFC);
		if (p >= 0x40 && p <= 256 - 16 && ++v->cap_n < 48) {
			v->cap_p = p;
			v->step = B_CAPREAD;
			s_begin(v);
			for (s = 0; s < 4; s++)
				RD32(v, (udi_ubit32_t)p + 4U * s);
			e_run(v, v->cfg, 0, b_step);
			return;
		}
		st = parse_caps(v);
		if (st != UDI_OK) {
			bind_fail(v, st);
			return;
		}
		v->step = B_CAPS;
		c = &v->cap[VIRTIO_PCI_CAP_COMMON_CFG];
		udi_pio_map(b_pio_got, v->bind_gcb, c->bar, c->off, c->len,
			    vio_vm_list, NELEM(vio_vm_list),
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
		return;
	case B_CAPS:
		/* every handle mapped (b_pio_got): DMA constraints next */
		v->step = B_RESET;
		udi_dma_constraints_attr_set(b_constraints, v->bind_gcb,
			v->constraints, attrs, NELEM(attrs), 0);
		return;
	case B_RESET:
		/* §3.1.1 steps 1-3, and the device's features */
		v->step = B_FEATURES;
		v->claimed = TRUE;
		s_begin(v);
		s_wr(v, VR_STATUS, 0);
		s_poll(v, VR_STATUS, 0xFF, 0);
		s_wr(v, VR_STATUS, VIRTIO_STATUS_ACKNOWLEDGE);
		s_wr(v, VR_STATUS, VIRTIO_STATUS_ACKNOWLEDGE |
		     VIRTIO_STATUS_DRIVER);
		s_wr(v, VR_PAGESZ, VIO_PAGE);	/* legacy MMIO (§4.2.4) */
		s_wr(v, VR_DFSEL, 0);
		v->e_tmp[0] = s_rd(v, VR_DF);
		s_wr(v, VR_DFSEL, 1);
		v->e_tmp[1] = s_rd(v, VR_DF);
		v->e_tmp[2] = s_rd(v, VR_NUMQ);	/* MMIO: none */
		e_run(v, v->common, 1000, b_step);
		return;
	case B_FEATURES:
		v->dev_feat[0] = s_val(v, v->e_tmp[0]);
		v->dev_feat[1] = s_val(v, v->e_tmp[1]);
		v->num_queues = (udi_ubit16_t)s_val(v, v->e_tmp[2]);
		if (v->legacy)		/* 32 feature bits; no VERSION_1 */
			v->dev_feat[1] = 0;
		else if (!(v->dev_feat[1] & 1)) {
			udi_debug_printf("%s: the device does not offer "
					 "VIRTIO_F_VERSION_1\n", v->drv->name);
			bind_fail(v, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		/* the optional queues are the last ones */
		for (v->nvq = 0; v->nvq < v->drv->nvq; v->nvq++)
			if (v->drv->vq_size[v->nvq] & VIO_VQ_OPTIONAL)
				break;
		/* (MMIO has no count: each queue's size says, B_QSIZE) */
		if (v->regs[VR_NUMQ].width != 0 &&
		    v->num_queues < v->nvq) {
			udi_debug_printf("%s: %d queues, need %d\n",
					 v->drv->name, (int)v->num_queues,
					 (int)v->nvq);
			bind_fail(v, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		v->nvq = v->drv->nvq;
		if (v->regs[VR_NUMQ].width != 0 && v->num_queues < v->nvq)
			v->nvq = (udi_ubit8_t)v->num_queues;
		v->feat[0] = v->dev_feat[0] & v->drv->feat_lo;
		v->feat[1] = v->legacy ? 0 :
			     v->dev_feat[1] & (v->drv->feat_hi | 1U);
		v->event_idx = vio_has(v, VIRTIO_F_EVENT_IDX);
		udi_debug_printf("%s: features offered %08x:%08x, using "
				 "%08x:%08x\n", v->drv->name,
				 (unsigned)v->dev_feat[1],
				 (unsigned)v->dev_feat[0], (unsigned)v->feat[1],
				 (unsigned)v->feat[0]);
		/* steps 4-6 */
		v->step = B_QUEUE;
		s_begin(v);
		s_wr(v, VR_GFSEL, 0);
		s_wr(v, VR_GF, v->feat[0]);
		if (!v->legacy) {
			s_wr(v, VR_GFSEL, 1);
			s_wr(v, VR_GF, v->feat[1]);
			/* (legacy devices have no FEATURES_OK) */
			s_wr(v, VR_STATUS, VIRTIO_STATUS_ACKNOWLEDGE |
			     VIRTIO_STATUS_DRIVER | VIRTIO_STATUS_FEATURES_OK);
		}
		v->e_tmp[0] = s_rd(v, VR_STATUS);
		v->si = 0;
		e_run(v, v->common, 0, b_step);
		return;
	case B_QUEUE:
		if (v->si == 0 && !v->legacy &&
		    !(s_val(v, v->e_tmp[0]) & VIRTIO_STATUS_FEATURES_OK)) {
			udi_debug_printf("%s: the device refused our features\n",
					 v->drv->name);
			bind_fail(v, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		if (v->si == v->nvq) {
			v->step = B_INTR;
			b_step(v, UDI_OK);
			return;
		}
		/* step 7: queue si (§4.1.5.1.3) */
		v->step = B_QSIZE;
		s_begin(v);
		s_wr(v, VR_QSEL, v->si);
		v->e_tmp[0] = s_rd(v, VR_QMAX);
		e_run(v, v->common, 0, b_step);
		return;
	case B_QSIZE:
		q = &v->vq[v->si];
		sz = s_val(v, v->e_tmp[0]);
		want = v->drv->vq_size[v->si];
		if (sz == 0 && (want & VIO_VQ_OPTIONAL)) {
			v->nvq = v->si;		/* no more of them */
			v->step = B_INTR;
			b_step(v, UDI_OK);
			return;
		}
		want &= ~(udi_ubit32_t)VIO_VQ_OPTIONAL;
		if (want == 0 || want > VIO_VQ_MAX_SIZE)
			want = VIO_VQ_MAX_SIZE;
		if (sz < want)
			want = sz;
		/* a power of two no larger */
		for (sz = 1; sz * 2 <= want; sz *= 2)
			;
		if (want == 0 || (v->legacy && sz < 4)) {
			udi_debug_printf("%s: queue %d is not available\n",
					 v->drv->name, (int)v->si);
			bind_fail(v, UDI_STAT_NOT_SUPPORTED);
			return;
		}
		q->index = v->si;
		q->size = (udi_ubit16_t)sz;
		v->step = B_QDONE;
		udi_mem_alloc(b_cookies_got, v->bind_gcb,
			      sizeof (void *) * q->size, 0);
		return;
	case B_QDONE:
		q = &v->vq[v->si];
		q->notify_off = (udi_ubit16_t)s_val(v, v->e_tmp[0]);
		if (v->transport == VIO_T_PCI &&
		    (udi_ubit32_t)q->notify_off * v->notify_mult + 2 >
		    v->cap[VIRTIO_PCI_CAP_NOTIFY_CFG].len) {
			udi_debug_printf("%s: queue %d notify offset outside "
					 "the notify structure\n",
					 v->drv->name, (int)v->si);
			bind_fail(v, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		v->si++;
		v->step = B_QUEUE;
		b_step(v, UDI_OK);
		return;
	case B_INTR:
		v->step = B_START;
		udi_channel_spawn(b_intr_channel, v->bind_gcb,
				  v->bind_gcb->channel, 0, v->drv->ops_intr, v);
		return;
	case B_START:
		/* interrupts attached: the driver's turn */
		v->drv->start(v);
		return;
	case B_DRIVER_OK:
		v->running = TRUE;
		udi_debug_printf("%s: running (%d queues of %d", v->drv->name,
				 (int)v->nvq, (int)v->vq[0].size);
		for (s = 1; s < v->nvq; s++)
			udi_debug_printf("/%d", (int)v->vq[s].size);
		udi_debug_printf(" entries%s)\n", v->event_idx ?
				 ", event index" : "");
		udi_channel_event_complete(UDI_MCB(v->active_cb,
					   udi_channel_event_cb_t), UDI_OK);
		if (v->drv->running != NULL)
			v->drv->running(v);
		return;
	default:
		udi_assert(0);
	}
}

static void
b_cookies_got(udi_cb_t *gcb, void *mem)
{
	vio_dev_t *v = gcb->context;

	v->vq[v->si].cookie = mem;
	vio_pages_alloc(v, &v->vq[v->si].ring, 1, b_ring_got);
}

static void
b_ring_got(vio_dev_t *v, udi_status_t st)
{
	vio_vq_t *q = &v->vq[v->si];

	if (st != UDI_OK) {
		bind_fail(v, st);
		return;
	}
	vq_init(q);
	s_begin(v);
	s_wr(v, VR_QSEL, v->si);
	s_wr(v, VR_QNUM, q->size);
	s_wr(v, VR_QMSIX, VIRTIO_MSI_NO_VECTOR);
	s_wr(v, VR_QDESCLO, q->ring.bus);
	s_wr(v, VR_QDESCHI, 0);
	s_wr(v, VR_QAVAILLO, q->ring.bus + q->avail_off);
	s_wr(v, VR_QAVAILHI, 0);
	s_wr(v, VR_QUSEDLO, q->ring.bus + q->used_off);
	s_wr(v, VR_QUSEDHI, 0);
	/* legacy MMIO: the whole ring by page frame (§4.2.4) */
	s_wr(v, VR_QALIGN, VIO_LEGACY_QALIGN);
	s_wr(v, VR_QPFN, q->ring.bus / VIO_PAGE);
	v->e_tmp[0] = s_rd(v, VR_QNOFF);	/* MMIO: none, 0 */
	s_wr(v, VR_QENABLE, 1);
	e_run(v, v->common, 0, b_step);
}

static void
b_intr_channel(udi_cb_t *gcb, udi_channel_t ch)
{
	vio_dev_t *v = gcb->context;

	v->intr_channel = ch;
	udi_cb_alloc(b_intr_attach, gcb, v->drv->cb_intr_attach,
		     gcb->channel);
}

static void
b_intr_attach(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vio_dev_t *v = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	a->interrupt_idx = 0;
	a->min_event_pend = 2;
	a->preprocessing_handle = v->isr;
	udi_intr_attach_req(a);
}

static void b_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

static void
vio_intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	vio_dev_t *v = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		bind_fail(v, st);
		return;
	}
	v->intr_attached = TRUE;
	v->isr = UDI_NULL_PIO_HANDLE;	/* the bridge has it now */
	v->n_ev = 0;
	udi_cb_alloc(b_event_cb, v->bind_gcb, v->drv->cb_intr_event,
		     v->intr_channel);
}

static void
b_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	vio_dev_t *v = gcb->context;

	new_cb->context = v;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++v->n_ev < VIO_NUM_EVENT_CBS) {
		udi_cb_alloc(b_event_cb, gcb, v->drv->cb_intr_event,
			     v->intr_channel);
		return;
	}
	b_step(v, UDI_OK);		/* B_START */
}

void
vio_start_done(vio_dev_t *v, udi_status_t st)
{
	udi_ubit8_t s = VIRTIO_STATUS_ACKNOWLEDGE | VIRTIO_STATUS_DRIVER |
			VIRTIO_STATUS_FEATURES_OK | VIRTIO_STATUS_DRIVER_OK;

	if (st != UDI_OK) {
		bind_fail(v, st);
		return;
	}
	/* §3.1.1 step 8 */
	if (v->legacy)
		s &= ~VIRTIO_STATUS_FEATURES_OK;
	v->step = B_DRIVER_OK;
	s_begin(v);
	s_wr(v, VR_STATUS, s);
	e_run(v, v->common, 0, b_step);
}

/* ---- teardown -------------------------------------------------------------------- */

#define T_RESET		0	/* wait for the engine, reset the device */
#define T_RELEASE	1
#define T_DETACH	2
#define T_UNBIND	3
#define T_FREE		4
#define T_IDLE		5

static void td_reset_done(vio_dev_t *v, udi_status_t st);
static void td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb);

void
vio_teardown(vio_dev_t *v, udi_mgmt_cb_t *cb)
{
	if (v->bind_gcb == NULL) {		/* never bound */
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	v->unbind_mgmt = cb;
	v->step = T_RESET;
	td_step(v);
}

static void
td_step(vio_dev_t *v)
{
	udi_mgmt_cb_t *m;
	udi_ubit8_t i;

	switch (v->step) {
	case T_RESET:
		if (v->e_busy || v->k_busy)
			return;		/* e_idle / k_done call again */
		v->step = T_RELEASE;
		v->running = FALSE;
		v->k_pending = 0;
		if (v->common == UDI_NULL_PIO_HANDLE || v->e_mem == NULL ||
		    !v->claimed) {	/* (not ours: leave it alone) */
			td_reset_done(v, UDI_OK);
			return;
		}
		/* §4.1.4.3.2: write 0, wait until it reads 0 */
		s_begin(v);
		s_wr(v, VR_STATUS, 0);
		s_poll(v, VR_STATUS, 0xFF, 0);
		e_run(v, v->common, 100, td_reset_done);
		return;
	case T_DETACH:
		if (v->intr_attached) {
			udi_cb_alloc(td_detach_cb, v->a_gcb,
				     v->drv->cb_intr_detach,
				     v->bind_gcb->channel);
			return;
		}
		v->step = T_UNBIND;
		/* FALLTHROUGH */
	case T_UNBIND:
		v->step = T_FREE;
		udi_bus_unbind_req(UDI_MCB(v->bind_gcb, udi_bus_bind_cb_t));
		return;
	case T_FREE:
		for (i = 0; i < VIO_MAX_VQ; i++) {
			vio_pages_free(&v->vq[i].ring, 1);
			if (v->vq[i].cookie != NULL)
				udi_mem_free(v->vq[i].cookie);
			v->vq[i].cookie = NULL;
			v->vq[i].size = 0;
		}
		/* both are null unless the bind failed on the way */
		if (v->intr_channel != UDI_NULL_CHANNEL)
			udi_channel_close(v->intr_channel);
		v->intr_channel = UDI_NULL_CHANNEL;
		if (v->isr != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(v->isr);
		if (v->cfg != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(v->cfg);
		if (v->common != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(v->common);
		if (v->notify != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(v->notify);
		if (v->devcfg != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(v->devcfg);
		v->cfg = v->common = v->notify = v->isr = v->devcfg =
			UDI_NULL_PIO_HANDLE;
		if (v->have_constraints)
			udi_dma_constraints_free(v->constraints);
		v->have_constraints = FALSE;
		if (v->e_mem != NULL)
			udi_mem_free(v->e_mem);
		if (v->k_mem != NULL)
			udi_mem_free(v->k_mem);
		v->e_mem = NULL;
		v->k_mem = NULL;
		if (v->e_gcb != NULL)
			udi_cb_free(v->e_gcb);
		if (v->k_gcb != NULL)
			udi_cb_free(v->k_gcb);
		if (v->a_gcb != NULL)
			udi_cb_free(v->a_gcb);
		if (v->d_gcb != NULL)
			udi_cb_free(v->d_gcb);
		v->e_gcb = v->k_gcb = v->a_gcb = v->d_gcb = NULL;
		/* the bus bind cb came back with the unbind_ack: ours */
		udi_cb_free(v->bind_gcb);
		v->bind_gcb = NULL;
		v->step = T_IDLE;
		m = v->unbind_mgmt;
		v->unbind_mgmt = NULL;
		udi_debug_printf("%s: unbound (%u interrupts)\n", v->drv->name,
				 (unsigned)v->n_intr);
		udi_devmgmt_ack(m, 0, UDI_OK);
		return;
	default:
		return;
	}
}

static void
td_reset_done(vio_dev_t *v, udi_status_t st)
{
	if (st != UDI_OK)
		udi_debug_printf("%s: reset did not complete (device gone?)\n",
				 v->drv->name);
	if (v->drv->release != NULL)
		v->drv->release(v);
	v->step = T_DETACH;
	td_step(v);
}

static void
td_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	d->interrupt_idx = 0;
	udi_intr_detach_req(d);
}

static void
vio_intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	vio_dev_t *v = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	v->intr_attached = FALSE;
	/* the bridge closed its end of the spawned interrupt channel */
	udi_channel_close(v->intr_channel);
	v->intr_channel = UDI_NULL_CHANNEL;
	v->step = T_UNBIND;
	td_step(v);
}

static void
vio_bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	vio_dev_t *v = UDI_GCB(cb)->context;

	if (v->unbind_mgmt != NULL)
		td_step(v);
}

udi_bus_device_ops_t vio_bus_device_ops = {
	vio_bus_channel_event_ind,
	vio_bus_bind_ack,
	vio_bus_unbind_ack,
	vio_intr_attach_ack,
	vio_intr_detach_ack
};
