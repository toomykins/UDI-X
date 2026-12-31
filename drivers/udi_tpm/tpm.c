/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_tpm/tpm.c -- UDI driver for a TPM with memory-mapped registers,
 * a udi_gio provider (tpm_gio.h). It has the bus side: register access,
 * interrupts, bind and unbind. The protocols are in tpm_core.c. Only the
 * 4 KiB of locality 0 are mapped. One region, strict C90. See PROVENANCE.md.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "tpm_core.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_INTR_ATTACH	2
#define CB_INTR_EVENT	3
#define CB_INTR_DETACH	4
#define CB_GCB		5

/* FIFO registers of locality 0 */
#define R_ACCESS	0x000
#define R_INT_ENABLE	0x008
#define  INT_GLOBAL	0x80000000UL
#define  INT_POLARITY	0x18		/* the board's business */
#define R_INT_STATUS	0x010		/* write 1 to clear */
#define  INT_DATA	0x01
#define  INT_ALL	0x87
#define R_CAPABILITY	0x014
#define  CAP_VERSION(v)	(((v) >> 28) & 7)
#define  CAP_TPM2	3		/* interface 1.3 for TPM 2.0 */
#define R_STS		0x018
#define R_FIFO		0x024
#define R_INTERFACE	0x030		/* here also in a CRB */
#define  INTERFACE(v)	((v) & 0xF)
#define  INTERFACE_FIFO	0x0
#define  INTERFACE_CRB	0x1
#define  INTERFACE_TIS	0xF
#define R_ID		0xF00
#define R_REV		0xF04
#define REG_SIZE	0x1000

#define EVENT_CBS	2

/* ---- PIO ------------------------------------------------------------------- */

/* words of the trans memory, then the bytes of tpm_core_t */
#define M_REG		0
#define M_VAL		1
#define M_AT		2		/* offset in this memory */
#define M_N		3
#define M_WORDS		4
#define BYTES_AT	(M_WORDS * 4)

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R4	UDI_PIO_R4
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- word. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
/* R3 bytes between the device at R0 and memory at R2 */
#define MOVE(op, stride) \
	LOAD(R0, M_REG), LOAD(R2, M_AT), LOAD(R3, M_N), \
	{ (op), B1, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R2, 1, R0, (stride), R3) }

#define L_GET		0		/* the start of the list. 7 is the last. */
#define L_PUT1		1
#define L_PUT4		2
#define L_FIFO_IN	3		/* always the same register */
#define L_FIFO_OUT	4
#define L_BUFFER_IN	5		/* consecutive bytes */
#define L_BUFFER_OUT	6
#define L_SET_INTR	7

static udi_pio_trans_t reg_list[] = {
	LOAD(R0, M_REG), { UDI_PIO_IN_IND + R1, B4, R0 },
	IMM(R6, M_VAL * 4), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 },
	ENDI(0),
	LABEL(L_PUT1),
	LOAD(R0, M_REG), LOAD(R1, M_VAL), { UDI_PIO_OUT_IND + R1, B1, R0 },
	ENDI(0),
	LABEL(L_PUT4),
	LOAD(R0, M_REG), LOAD(R1, M_VAL), { UDI_PIO_OUT_IND + R1, B4, R0 },
	ENDI(0),
	LABEL(L_FIFO_IN),
	MOVE(UDI_PIO_REP_IN_IND, 0),
	ENDI(0),
	LABEL(L_FIFO_OUT),
	MOVE(UDI_PIO_REP_OUT_IND, 0),
	ENDI(0),
	LABEL(L_BUFFER_IN),
	MOVE(UDI_PIO_REP_IN_IND, 1),
	ENDI(0),
	LABEL(L_BUFFER_OUT),
	MOVE(UDI_PIO_REP_OUT_IND, 1),
	ENDI(0),
	LABEL(L_SET_INTR),
	/* the board's polarity, plus M_VAL */
	IN(R1, R_INT_ENABLE), { UDI_PIO_AND_IMM + R1, B4, INT_POLARITY },
	OUT(R1, R_INT_ENABLE),
	IMM(R0, INT_ALL), OUT(R0, R_INT_STATUS),
	LOAD(R0, M_VAL), { UDI_PIO_OR + R1, B4, R0 },
	OUT(R1, R_INT_ENABLE),
	ENDI(0)
};

/*
 * Interrupt preprocessing: clear what is pending. The line may be edge
 * triggered and falls only when everything is clear, so look again after
 * clearing, a limited number of times.
 */
#define CLEAR_MORE \
	IN(R0, R_INT_STATUS), { UDI_PIO_AND_IMM + R0, B4, INT_ALL }, \
	{ UDI_PIO_OR + R2, B4, R0 }, OUT(R0, R_INT_STATUS)

static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_INT_STATUS),
	/* all ones: the device is gone */
	IMM(R1, 1), { UDI_PIO_ADD + R1, B4, R0 }, SKIPNZ(R1), BR(9),
	IMM(R2, 0), { UDI_PIO_OR + R2, B4, R0 }, { UDI_PIO_AND_IMM + R2, B4, INT_ALL },
	SKIPNZ(R2), BR(9),
	OUT(R2, R_INT_STATUS),
	CLEAR_MORE, CLEAR_MORE,
	{ UDI_PIO_END, B2, R2 },
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

/* the trans list that is running */
enum { IO_NONE, IO_INTERFACE, IO_CAPABILITY, IO_CORE };

typedef struct {
	udi_init_context_t init_context;
	tpm_core_t	core;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_ubit32_t	*mem;
	udi_boolean_t	have_path;
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	int		io;
	udi_boolean_t	byte;		/* it reads a register of one byte */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	n_intr;
} rdata_t;

/* The core is a member of the region's data. */
tpm_core_t *
tpm_core_of(void *rdata)
{
	return &((rdata_t *)rdata)->core;
}

static rdata_t *
rdata_of(tpm_core_t *t)
{
	return UDI_BASE_STRUCT(t, rdata_t, core);
}

static void bind_step(rdata_t *rd, int was, udi_status_t st);

/* ---- register access for the core ------------------------------------------------ */

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	int was = rd->io;

	(void)buf;
	(void)result;
	rd->io = IO_NONE;
	if (was != IO_CORE) {
		bind_step(rd, was, st);
		return;
	}
	rd->core.val = rd->byte ? *(udi_ubit8_t *)&rd->mem[M_VAL] : rd->mem[M_VAL];
	rd->byte = FALSE;
	tpm_core_done(&rd->core, st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

static void
io(rdata_t *rd, int what, udi_index_t label, udi_ubit32_t reg, udi_ubit32_t val)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	rd->mem[M_REG] = reg;
	rd->mem[M_VAL] = val;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static void
move(tpm_core_t *t, udi_index_t label, udi_ubit32_t reg, udi_ubit32_t at,
     udi_ubit32_t n)
{
	rdata_t *rd = rdata_of(t);

	udi_assert(n <= t->max && at <= t->max - n);
	rd->mem[M_AT] = BYTES_AT + at;
	rd->mem[M_N] = n;
	io(rd, IO_CORE, label, reg, 0);
}

void
tpm_get(tpm_core_t *t, udi_ubit32_t reg)
{
	rdata_t *rd = rdata_of(t);

	if (t->crb || (reg != R_ACCESS && reg != R_REV)) {
		io(rd, IO_CORE, L_GET, reg, 0);
		return;
	}
	/* The profile asks for no access that is longer than the register. */
	rd->byte = TRUE;
	rd->mem[M_AT] = M_VAL * 4;
	rd->mem[M_N] = 1;
	io(rd, IO_CORE, L_BUFFER_IN, reg, 0);
}

void
tpm_put(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t size, udi_ubit32_t val)
{
	io(rdata_of(t), IO_CORE, size == 1 ? L_PUT1 : L_PUT4, reg, val);
}

void
tpm_in(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t at, udi_ubit32_t n)
{
	move(t, t->crb ? L_BUFFER_IN : L_FIFO_IN, reg, at, n);
}

void
tpm_out(tpm_core_t *t, udi_ubit32_t reg, udi_ubit32_t at, udi_ubit32_t n)
{
	move(t, t->crb ? L_BUFFER_OUT : L_FIFO_OUT, reg, at, n);
}

void
tpm_set_intr(tpm_core_t *t, udi_boolean_t on)
{
	io(rdata_of(t), IO_CORE, L_SET_INTR, 0, on ? INT_GLOBAL | INT_DATA : 0);
}

static void
slept(udi_cb_t *gcb)
{
	tpm_core_done(&((rdata_t *)gcb->context)->core, UDI_OK);
}

void
tpm_sleep(tpm_core_t *t, udi_ubit32_t ms)
{
	udi_time_t d;

	d.seconds = ms / 1000;
	d.nanoseconds = ms % 1000 * 1000000UL;
	udi_timer_start(slept, rdata_of(t)->timer_gcb, d);
}

udi_boolean_t
tpm_wake(tpm_core_t *t)
{
	udi_timer_cancel(rdata_of(t)->timer_gcb);
	return TRUE;
}

/* ---- interrupts ---------------------------------------------------------------------- */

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
	if (!(status & INT_DATA))
		return;
	rd->n_intr++;
	tpm_core_event(&rd->core);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_tpm: bind failed: %s\n", why);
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
	rd->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	io(rd, IO_INTERFACE, L_GET, R_INTERFACE, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->core.path = path;
	rd->have_path = TRUE;
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	rd->core.bytes = (udi_ubit8_t *)(rd->mem + M_WORDS);
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;
	udi_size_t limit = rd->init_context.limits.max_legal_alloc;

	new_cb->context = rd;
	rd->core.name = "udi_tpm";
	if (rd->io_gcb == NULL) {
		rd->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	rd->timer_gcb = new_cb;
	/* UDI promises no more than 4000 bytes. */
	rd->core.max = limit < BYTES_AT + TPM_MAX ?
		       (udi_ubit32_t)limit - BYTES_AT : TPM_MAX;
	udi_mem_alloc(got_mem, gcb, BYTES_AT + rd->core.max, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
		bind_fail(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++rd->n_event_cbs < EVENT_CBS) {
		udi_cb_alloc(got_event_cb, gcb, CB_INTR_EVENT, rd->intr_channel);
		return;
	}
	rd->core.use_intr = TRUE;
	tpm_core_probe(&rd->core);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		/* Firmware tables often have none for a TPM. Polling will do. */
		tpm_core_probe(&rd->core);
		return;
	}
	rd->intr_attached = TRUE;
	rd->intr_regs = UDI_NULL_PIO_HANDLE;	/* the bridge's now */
	udi_cb_alloc(got_event_cb, rd->bus_gcb, CB_INTR_EVENT, rd->intr_channel);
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

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_fail(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, 0, OPS_INTR, rd);
}

/* A trans list of the bind has ended. */
static void
bind_step(rdata_t *rd, int was, udi_status_t st)
{
	udi_ubit32_t v = rd->mem[M_VAL];
	tpm_core_t *t = &rd->core;

	if (st != UDI_OK) {
		bind_fail(rd, "access failed", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (was == IO_INTERFACE) {
		/* A TIS of a TPM 1.2 may return anything with 0xF, and all ones
		 * may also be an empty place: the core will see. */
		if (INTERFACE(v) == INTERFACE_CRB) {
			t->crb = t->tpm2 = TRUE;
			tpm_core_probe(t);	/* the CRB is polled */
			return;
		}
		if (INTERFACE(v) != INTERFACE_FIFO && INTERFACE(v) != INTERFACE_TIS) {
			udi_debug_printf("udi_tpm: interface %08x\n", (unsigned)v);
			bind_fail(rd, "unknown interface", UDI_STAT_CANNOT_BIND);
			return;
		}
		io(rd, IO_CAPABILITY, L_GET, R_CAPABILITY, 0);
		return;
	}
	t->tpm2 = CAP_VERSION(v) == CAP_TPM2;
	t->r_access = R_ACCESS;
	t->r_sts = R_STS;
	t->r_fifo = R_FIFO;
	t->r_id = R_ID;
	t->r_rev = R_REV;
	udi_pio_map(intr_mapped, rd->bus_gcb, 0, 0, REG_SIZE, intr_list,
		    NELEM(intr_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
		    0, 0);
}

void
tpm_core_probed(tpm_core_t *t, udi_status_t st)
{
	rdata_t *rd = rdata_of(t);
	udi_channel_event_cb_t *cb = rd->bound_cb;

	if (st != UDI_OK) {
		bind_fail(rd, "no TPM answers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("udi_tpm: TPM %s, %s, vendor %04x device %04x rev %02x, %s\n",
			 t->tpm2 ? "2.0" : "1.2", t->crb ? "CRB" : "FIFO",
			 (unsigned)(t->id & 0xFFFF), (unsigned)(t->id >> 16),
			 (unsigned)t->rev, t->use_intr ? "interrupts" : "polled");
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- unbind ---------------------------------------------------------------------------------- */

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
	leave_bus(rd);
}

void
tpm_core_stopped(tpm_core_t *t)
{
	rdata_t *rd = rdata_of(t);

	if (rd->intr_attached)
		udi_cb_alloc(got_detach, rd->io_gcb, CB_INTR_DETACH,
			     rd->bus_gcb->channel);
	else
		leave_bus(rd);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	/* The environment closes only bind channels by itself. */
	if (!UDI_HANDLE_IS_NULL(rd->intr_channel, udi_channel_t))
		udi_channel_close(rd->intr_channel);
	if (rd->have_path)
		udi_buf_path_free(rd->core.path);
	udi_pio_unmap(rd->regs);
	udi_pio_unmap(rd->intr_regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_tpm: unbound after %u commands and %u interrupts\n",
			 (unsigned)rd->core.n_commands, (unsigned)rd->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- management -------------------------------------------------------------------------------- */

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

	tpm_core_enumerate(&rd->core, cb, level, OPS_GIO);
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
	tpm_core_stop(&rd->core);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------------- */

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

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (tpm_chan_t),
	  (udi_ops_vector_t *)&tpm_core_gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
