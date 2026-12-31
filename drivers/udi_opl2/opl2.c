/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_opl2/opl2.c -- UDI driver for the Yamaha YM3812 (OPL2) FM
 * synthesizer of the AdLib card, a udi_gio provider (opl2_gio.h). See
 * PROVENANCE.md. One region, strict C90.
 *
 * The chip has an address and a data port, and its registers cannot be read.
 * Every request becomes a list of register values in the trans memory, which
 * goes out in bursts. The driver remembers the block and frequency number of
 * each voice, as the key bit shares a register with them.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "../common/gio/gio_children.h"
#include "opl2_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GCB		2

#define P_ADDRESS	0	/* reads as the status */
#define  ST_FLAGS	0xE0
#define  ST_TIMER1	0xC0	/* its flag and the sum of all */
#define P_DATA		1
#define P_SIZE		2
/* The chip needs 12 of its clocks after an address, 84 after a value. The
 * clock is 3.58 MHz. */
#define ADDRESS_US	4
#define DATA_US		24

#define R_WAVES		0x01
#define  WAVES_ON	0x20	/* registers 0xE0 work */
#define R_TIMER1	0x02
#define R_TIMERS	0x04
#define  TIMERS_MASK	0x60
#define  TIMERS_CLEAR	0x80
#define  TIMERS_START1	0x21
#define R_SPLIT		0x08
#define R_MULT		0x20	/* these five for each operator */
#define R_LEVEL		0x40
#define R_ATTACK	0x60
#define R_RELEASE	0x80
#define R_WAVE		0xE0
#define R_FNUM		0xA0	/* and these three for each voice */
#define R_KEY		0xB0
#define  KEY_ON		0x20
#define R_FEEDBACK	0xC0
#define R_RHYTHM	0xBD

#define OPERATORS	18
#define FNUM_MAX	1023
#define SAMPLE_MHZ	49715903UL	/* 3579545 Hz / 72, in millihertz */

#define BURST		16	/* registers, 450 us */
#define RESET_REGS	(3 + 5 * OPERATORS + 3 * OPL2_VOICES)	/* 120 */

/* ---- PIO ------------------------------------------------------------------- */

/* The memory: two words, then pairs of register and value. */
#define M_AT		0
#define M_COUNT		4
#define M_PAIRS		8
#define M_SIZE		(M_PAIRS + 2 * RESET_REGS)

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B1, UDI_PIO_Z }
#define SKIPZ2(r)	{ UDI_PIO_CSKIP + (r), B2, UDI_PIO_Z }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, (reg) }
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B1, (v) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B1, (s) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B2, (v) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define GET(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define WRITE(reg, v)	IMM(R0, reg), OUT(R0, P_ADDRESS), DELAY(ADDRESS_US), \
			IMM(R0, v), OUT(R0, P_DATA), DELAY(DATA_US)

#define L_PROBE		1
#define L_WRITE		2
#define L_NEXT		3

#define NO_CHIP		0xFFFF

static udi_pio_trans_t reg_list[] = {
	/* The usual test: timer 1 at its shortest, 80 us, sets two flags. The
	 * result is the status without flags, which differs between chips. */
	LABEL(L_PROBE),
	WRITE(R_TIMERS, TIMERS_MASK), WRITE(R_TIMERS, TIMERS_CLEAR),
	IN(R1, P_ADDRESS), AND(R1, ST_FLAGS),
	SKIPZ(R1), ENDI(NO_CHIP),
	WRITE(R_TIMER1, 0xFF), WRITE(R_TIMERS, TIMERS_START1),
	DELAY(100),
	IN(R1, P_ADDRESS), AND(R1, ST_FLAGS), IMM(R2, ST_TIMER1), XOR(R1, R2),
	WRITE(R_TIMERS, TIMERS_MASK), WRITE(R_TIMERS, TIMERS_CLEAR),
	SKIPZ(R1), ENDI(NO_CHIP),
	IN(R2, P_ADDRESS), IMM(R1, 0), XOR(R1, R2), AND(R1, ST_FLAGS),
	SKIPZ(R1), ENDI(NO_CHIP),
	END(R2),

	/* R2 points to the next pair, R3 counts them. */
	LABEL(L_WRITE),
	GET(R2, M_AT), GET(R3, M_COUNT),
	LABEL(L_NEXT),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R2, B1, R0 }, OUT(R0, P_ADDRESS),
	DELAY(ADDRESS_US), ADD(R2, 1),
	{ UDI_PIO_LOAD + UDI_PIO_MEM + R2, B1, R0 }, OUT(R0, P_DATA),
	DELAY(DATA_US), ADD(R2, 1),
	ADD(R3, 0xFFFF), SKIPZ2(R3), BR(L_NEXT),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

/* the job whose registers go out */
enum { JOB_NONE, JOB_PROBE, JOB_BIND, JOB_REQUEST, JOB_SILENCE };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t regs;
	udi_ubit8_t	*mem;

	int		job;
	udi_ubit32_t	n, at;		/* pairs in mem, and those given to the chip */
	udi_ubit8_t	key[OPL2_VOICES];	/* R_KEY without KEY_ON */

	gio_children_t	g;
	gio_child_t	child;
	udi_gio_bind_cb_t *child_unbind;	/* waits for JOB_SILENCE */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

#define WORD(rd, at)	(*(udi_ubit32_t *)(void *)((rd)->mem + (at)))

/* The register offset of operator 0 to 17. */
static udi_ubit32_t
operator_offset(udi_ubit32_t op)
{
	return op / 6 * 8 + op % 6;
}

/* The modulator of a voice. Its carrier is three further. */
static udi_ubit32_t
modulator(udi_ubit32_t voice)
{
	return voice / 3 * 8 + voice % 3;
}

/* ---- register lists ------------------------------------------------------------------ */

static void
put(rdata_t *rd, udi_ubit32_t reg, udi_ubit32_t value)
{
	udi_ubit8_t *p = rd->mem + M_PAIRS + 2 * rd->n++;

	p[0] = (udi_ubit8_t)reg;
	p[1] = (udi_ubit8_t)value;
}

/* Silence first: the fastest release, key off and the lowest level. */
static void
put_reset(rdata_t *rd)
{
	udi_ubit32_t i;

	for (i = 0; i < OPERATORS; i++)
		put(rd, R_RELEASE + operator_offset(i), 0xFF);
	put(rd, R_RHYTHM, 0);
	for (i = 0; i < OPL2_VOICES; i++) {
		put(rd, R_KEY + i, 0);
		rd->key[i] = 0;
	}
	for (i = 0; i < OPERATORS; i++)
		put(rd, R_LEVEL + operator_offset(i), 0x3F);
	put(rd, R_WAVES, WAVES_ON);
	put(rd, R_SPLIT, 0);
	for (i = 0; i < OPERATORS; i++) {
		put(rd, R_ATTACK + operator_offset(i), 0);
		put(rd, R_MULT + operator_offset(i), 0);
		put(rd, R_WAVE + operator_offset(i), 0);
	}
	for (i = 0; i < OPL2_VOICES; i++) {
		put(rd, R_FNUM + i, 0);
		put(rd, R_FEEDBACK + i, 0);
	}
}

/*
 * The chip plays fnum * 2^(block - 20) * SAMPLE_MHZ. Long division gives fnum
 * for block 7 after 13 bits and for each lower block after one more. The
 * lowest block that has room is the most precise.
 */
static void
put_note(rdata_t *rd, udi_ubit32_t voice, udi_ubit32_t mhz)
{
	udi_ubit32_t q = 0, r = mhz, fnum = 0, block = 0, bits, rounded;

	for (bits = 1; bits <= 20; bits++) {
		r <<= 1;
		q <<= 1;
		if (r >= SAMPLE_MHZ) {
			r -= SAMPLE_MHZ;
			q |= 1;
		}
		rounded = q + (2 * r >= SAMPLE_MHZ ? 1 : 0);
		if (rounded > FNUM_MAX)
			break;
		if (bits >= 13) {
			fnum = rounded;
			block = 20 - bits;
		}
	}
	put(rd, R_KEY + voice, rd->key[voice]);
	rd->key[voice] = (udi_ubit8_t)(block << 2 | fnum >> 8);
	put(rd, R_FNUM + voice, fnum & 0xFF);
	put(rd, R_KEY + voice, KEY_ON | rd->key[voice]);
}

static void
put_patch(rdata_t *rd, udi_ubit32_t voice, const udi_ubit8_t *patch)
{
	static const udi_ubit8_t reg[5] = {
		R_MULT, R_LEVEL, R_ATTACK, R_RELEASE, R_WAVE
	};
	udi_ubit32_t i;

	for (i = 0; i < 10; i++)
		put(rd, reg[i / 2] + modulator(voice) + (i % 2) * 3, patch[i]);
	put(rd, R_FEEDBACK + voice, patch[10]);
}

static udi_boolean_t
allowed(udi_ubit32_t reg, udi_ubit32_t value)
{
	if (reg == R_WAVES)
		return (value & ~(udi_ubit32_t)WAVES_ON) == 0;
	if (reg == R_SPLIT || reg == R_RHYTHM)
		return TRUE;
	switch (reg & 0xE0) {
	case R_MULT:
	case R_LEVEL:
	case R_ATTACK:
	case R_RELEASE:
	case R_WAVE:
		return (reg & 7) < 6 && (reg & 0x1F) < 0x16;
	case R_FNUM:				/* and R_KEY */
	case R_FEEDBACK:
		return (reg & 0x0F) < OPL2_VOICES && reg < R_FEEDBACK + 0x10;
	default:
		return FALSE;
	}
}

/* ---- jobs -------------------------------------------------------------------------- */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
burst(rdata_t *rd)
{
	udi_ubit32_t n = rd->n - rd->at;

	if (n > BURST)
		n = BURST;
	WORD(rd, M_AT) = M_PAIRS + 2 * rd->at;
	WORD(rd, M_COUNT) = n;
	rd->at += n;
	udi_pio_trans(io_done, rd->io_gcb, rd->regs, L_WRITE, NULL, rd->mem);
}

/* Send what has been put(). */
static void
start(rdata_t *rd, int job)
{
	rd->job = job;
	rd->at = 0;
	burst(rd);
}

static void
reset(rdata_t *rd, int job)
{
	rd->n = 0;
	put_reset(rd);
	start(rd, job);
}

static void
request(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t voice = params->offset_hi, f = params->offset_lo, i;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit8_t data[2 * OPL2_REGS_MAX];

	rd->n = 0;
	switch (cb->op) {
	case OPL2_OP_NOTE_ON:
		if (voice < OPL2_VOICES && f >= OPL2_FREQ_MIN && f <= OPL2_FREQ_MAX &&
		    len == 0)
			put_note(rd, voice, f);
		break;
	case OPL2_OP_NOTE_OFF:
		if (voice < OPL2_VOICES && len == 0)
			put(rd, R_KEY + voice, rd->key[voice]);
		break;
	case OPL2_OP_PATCH:
		if (voice < OPL2_VOICES && len == OPL2_PATCH_SIZE) {
			udi_buf_read(cb->data_buf, 0, len, data);
			put_patch(rd, voice, data);
		}
		break;
	case OPL2_OP_REGS:
		if (len > sizeof data || len % 2 != 0)
			break;
		if (len != 0)
			udi_buf_read(cb->data_buf, 0, len, data);
		for (i = 0; i < len; i += 2)
			if (!allowed(data[i], data[i + 1]))
				break;
		if (i < len)
			break;
		for (i = 0; i < len; i += 2) {
			put(rd, data[i], data[i + 1]);
			if (data[i] >= R_KEY && data[i] < R_KEY + OPL2_VOICES)
				rd->key[data[i] - R_KEY] =
					(udi_ubit8_t)(data[i + 1] & (KEY_ON - 1));
		}
		break;
	case OPL2_OP_RESET:
		if (len == 0)
			put_reset(rd);
		break;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (rd->n == 0)
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
	else
		start(rd, JOB_REQUEST);
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;

	if (rd->child_unbind != NULL)		/* do not play what is left */
		gio_children_done(&rd->g, UDI_STAT_TERMINATED);
	else
		request(rd);
}

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (problem != NULL)
		udi_debug_printf("udi_opl2: bind failed: %s\n", problem);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_gio_bind_cb_t *u;
	int job = rd->job;

	(void)buf;
	if (job == JOB_PROBE) {
		rd->job = JOB_NONE;
		if (st != UDI_OK || result == NO_CHIP) {
			bind_done(rd, "no OPL2 at this address", UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_debug_printf("udi_opl2: FM synthesizer, status %02x\n",
				 (unsigned)result);
		reset(rd, JOB_BIND);
		return;
	}
	if (st == UDI_OK && rd->at < rd->n &&
	    (job != JOB_REQUEST || rd->child_unbind == NULL)) {
		burst(rd);
		return;
	}
	rd->job = JOB_NONE;
	switch (job) {
	case JOB_BIND:
		if (st != UDI_OK) {
			bind_done(rd, "register access", st);
			break;
		}
		rd->g.open = TRUE;
		bind_done(rd, NULL, UDI_OK);
		break;
	case JOB_REQUEST:
		if (rd->child_unbind != NULL)
			st = UDI_STAT_TERMINATED;
		else if (st != UDI_OK)
			st = UDI_STAT_HW_PROBLEM;
		gio_children_done(&rd->g, st);	/* starts the next */
		if (rd->child_unbind != NULL && rd->job == JOB_NONE)
			reset(rd, JOB_SILENCE);
		break;
	default:				/* JOB_SILENCE */
		u = rd->child_unbind;
		rd->child_unbind = NULL;
		gio_children_ops.gio_unbind_req_op(u);
		break;
	}
}

/* ---- udi_gio provider, on top of gio_children.c ---------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	gio_children_ops.channel_event_ind_op(cb);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	gio_children_ops.gio_bind_req_op(cb);
}

/* No note may outlive its client. */
static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_unbind = cb;
	if (rd->job == JOB_NONE)
		reset(rd, JOB_SILENCE);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	gio_children_ops.gio_xfer_req_op(cb);
}


/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = UDI_NULL_PIO_HANDLE;
	rd->g.child = &rd->child;
	rd->g.n = 1;
	rd->g.only = GIO_CHILDREN_ANY;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->job = JOB_PROBE;
	udi_pio_trans(io_done, rd->io_gcb, h, L_PROBE, NULL, NULL);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(regs_mapped, gcb, 0, 0, P_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, M_SIZE, UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));	/* an unbind will not see it */
		bind_done(rd, "no bus", st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	rd->constraints = constraints;
	rd->have_constraints = TRUE;
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* The device has no interrupt. */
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

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->have_constraints)
		udi_dma_constraints_free(rd->constraints);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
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
	udi_instance_attr_list_t *a;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->g.open)
			break;
		a = gio_children_string(cb->attr_list, "gio_type", OPL2_GIO_TYPE);
		(void)gio_children_string(a, "address_locator", "0");
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the one child never changes */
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
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The client has gone and left the chip silent. */
	rd->g.open = FALSE;
	rd->unbind = cb;
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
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
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[5] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (gio_child_chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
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
