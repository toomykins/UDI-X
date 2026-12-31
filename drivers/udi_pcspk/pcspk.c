/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pcspk/pcspk.c -- UDI driver for the speaker of a PC, a udi_gio
 * provider (pcspk_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * Channel 2 of the 8254 timer makes a square wave (mode 3). Port 0x61 starts
 * the channel (its gate) and connects it to the speaker. The two are separate
 * register sets, as between them are the ports of the keyboard controller. So
 * a tone takes two trans lists: the count first, then the port.
 *
 * Port 0x61 also has two bits that mask NMIs and belong to someone else. A
 * trans list reads, changes and writes it in one go. Others who write to it
 * must not interrupt that.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "pcspk_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GCB		2

#define SET_PORT	0	/* 0x61 */
#define  PORT_GATE	0x01
#define  PORT_SPEAKER	0x02
#define  PORT_ON	(PORT_GATE | PORT_SPEAKER)
#define  PORT_OTHERS	0x0C	/* the NMI masks */
#define  PORT_OUT	0x20	/* the output of channel 2; read-only */
#define SET_TIMER	1	/* 0x42 */
#define T_COUNT		0
#define T_CONTROL	1	/* write-only, shared by all channels */
#define  CTL_SQUARE	0xB6	/* channel 2, low byte then high, mode 3 */
#define  CTL_STATUS	0xE8	/* read back the status of channel 2 */
#define  STATUS_MODE	0x3F	/* CTL_SQUARE without the channel */
#define TIMER_SIZE	2

#define TIMER_MHZ	1193181818UL	/* 14.31818 MHz / 12, in millihertz */
#define PROBE_COUNT	119		/* 100 us */
#define PROBE_POLLS	400		/* 1 us apart */

/* ---- PIO ------------------------------------------------------------------- */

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
#define OR(r, v)	{ UDI_PIO_OR_IMM + (r), B1, (v) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B1, (s) }
#define ADD(r, v)	{ UDI_PIO_ADD_IMM + (r), B2, (v) }
#define DELAY(us)	{ UDI_PIO_DELAY, 0, (us) }
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

/* All lists end with 0 if the hardware has done what it should. */

/* Set the count, which is the word in memory, and see that the mode took. */
static udi_pio_trans_t timer_list[] = {
	IMM(R6, 0), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 },
	IMM(R0, CTL_SQUARE), OUT(R0, T_CONTROL),
	OUT(R1, T_COUNT),
	{ UDI_PIO_SHIFT_RIGHT + R1, B2, 8 }, OUT(R1, T_COUNT),
	IMM(R0, CTL_STATUS), OUT(R0, T_CONTROL),
	IN(R0, T_COUNT), AND(R0, STATUS_MODE),
	IMM(R1, CTL_SQUARE & STATUS_MODE), XOR(R0, R1),
	END(R0)
};

#define L_OFF		1
#define L_ON		2
#define L_PROBE		3
#define L_POLL		4
#define L_DEAD		5
/* write the two bits and compare */
#define SET(bits)	IN(R0, 0), AND(R0, PORT_OTHERS), OR(R0, bits), OUT(R0, 0), \
			IN(R0, 0), AND(R0, PORT_ON), IMM(R1, bits), XOR(R0, R1)

static udi_pio_trans_t port_list[] = {
	LABEL(L_OFF),
	SET(0), END(R0),
	LABEL(L_ON),
	SET(PORT_ON), END(R0),

	/* Does channel 2 swing if this port starts it? The speaker stays off. */
	LABEL(L_PROBE),
	SET(PORT_GATE), SKIPZ(R0), BR(L_DEAD),
	IMM(R2, PROBE_POLLS),
	IN(R3, 0), AND(R3, PORT_OUT),
	LABEL(L_POLL),
	DELAY(1),
	IN(R0, 0), AND(R0, PORT_OUT), XOR(R0, R3),
	SKIPZ(R0), ENDI(0),
	ADD(R2, 0xFFFF), SKIPZ2(R2), BR(L_POLL),
	LABEL(L_DEAD),				/* close the gate again */
	SET(0), ENDI(1)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* the trans list that is running */
enum { IO_NONE, IO_PROBE_OFF, IO_PROBE_TIMER, IO_PROBE_PORT, IO_COUNT, IO_ON, IO_OFF };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_dma_constraints_t constraints;
	udi_boolean_t	have_constraints;
	udi_pio_handle_t port, timer;
	udi_ubit32_t	*mem;		/* the count for timer_list */
	udi_boolean_t	running;

	int		io;
	udi_ubit32_t	count;		/* what the timer should do; 0: silence */
	udi_boolean_t	change;		/* the hardware does not do it yet */

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *tone;	/* the request that is not answered */
	udi_ubit32_t	ms;		/* its time. 0: none, or it is over */
	udi_boolean_t	failed;
	udi_boolean_t	timer_on;

	udi_gio_bind_cb_t *child_unbind;	/* waits for silence */
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	tones;
} rdata_t;

static void next(rdata_t *rd);

/* ---- the engine ------------------------------------------------------------------ */

static void io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		    udi_ubit16_t result);

static void
io(rdata_t *rd, int what)
{
	udi_assert(rd->io == IO_NONE);
	rd->io = what;
	switch (what) {
	case IO_PROBE_TIMER:
	case IO_COUNT:
		udi_pio_trans(io_done, rd->io_gcb, rd->timer, 0, NULL, rd->mem);
		break;
	case IO_PROBE_PORT:
		udi_pio_trans(io_done, rd->io_gcb, rd->port, L_PROBE, NULL, NULL);
		break;
	case IO_ON:
		udi_pio_trans(io_done, rd->io_gcb, rd->port, L_ON, NULL, NULL);
		break;
	default:
		udi_pio_trans(io_done, rd->io_gcb, rd->port, L_OFF, NULL, NULL);
		break;
	}
}

static void
set(rdata_t *rd, udi_ubit32_t count)
{
	rd->count = count;
	rd->change = TRUE;
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->ms = 0;
	set(rd, 0);
	next(rd);
}

/* Do what is most urgent, if the registers are free. An answer to a client may
 * bring its next request before it returns, so it comes last. */
static void
next(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->tone;
	udi_gio_bind_cb_t *u = rd->child_unbind;
	udi_time_t t;

	if (rd->io != IO_NONE || !rd->running)
		return;
	if (rd->change) {
		rd->change = FALSE;
		*rd->mem = rd->count;
		io(rd, rd->count != 0 ? IO_COUNT : IO_OFF);
		return;
	}
	if (cb != NULL) {
		if (rd->ms != 0 && !rd->failed) {
			if (rd->timer_on)
				return;
			t.seconds = rd->ms / 1000;
			t.nanoseconds = rd->ms % 1000 * 1000000UL;
			rd->timer_on = TRUE;
			udi_timer_start(expired, rd->timer_gcb, t);
			return;
		}
		rd->tone = NULL;
		if (rd->failed)
			udi_gio_xfer_nak(cb, UDI_STAT_HW_PROBLEM);
		else
			udi_gio_xfer_ack(cb);
		return;
	}
	if (u != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(u);
		return;
	}
	if (rd->unbind != NULL) {
		rd->running = FALSE;
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
	}
}

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (problem != NULL)
		udi_debug_printf("udi_pcspk: bind failed: %s\n", problem);
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t ok = st == UDI_OK && result == 0;
	int was = rd->io;

	(void)buf;
	rd->io = IO_NONE;
	switch (was) {
	case IO_PROBE_OFF:
		if (!ok) {
			bind_done(rd, "no speaker port", UDI_STAT_CANNOT_BIND);
			return;
		}
		*rd->mem = PROBE_COUNT;
		io(rd, IO_PROBE_TIMER);
		return;
	case IO_PROBE_TIMER:
		if (!ok)
			bind_done(rd, "no timer", UDI_STAT_CANNOT_BIND);
		else
			io(rd, IO_PROBE_PORT);
		return;
	case IO_PROBE_PORT:
		if (!ok) {
			bind_done(rd, "the port does not start the timer",
				  UDI_STAT_CANNOT_BIND);
			return;
		}
		set(rd, 0);			/* the probe left the gate open */
		rd->running = TRUE;
		udi_debug_printf("udi_pcspk: speaker on timer channel 2\n");
		bind_done(rd, NULL, UDI_OK);
		break;
	default:
		if (ok && was == IO_COUNT && !rd->change) {
			io(rd, IO_ON);
			return;
		}
		if (!ok) {
			udi_debug_printf("udi_pcspk: the %s does not respond, status %x\n",
					 was == IO_COUNT ? "timer" : "speaker port",
					 (unsigned)st);
			if (!rd->change)
				rd->failed = TRUE;
			if (was != IO_OFF && !rd->change)
				set(rd, 0);
		}
	}
	next(rd);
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
	rd->port = rd->timer = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
port_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->port = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t))
		bind_done(rd, "no speaker register", UDI_STAT_RESOURCE_UNAVAIL);
	else
		io(rd, IO_PROBE_OFF);
}

static void
timer_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->timer = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no timer registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	udi_pio_map(port_mapped, gcb, SET_PORT, 0, 1, port_list, NELEM(port_list),
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(timer_mapped, gcb, SET_TIMER, 0, TIMER_SIZE, timer_list,
		    NELEM(timer_list), UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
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
	udi_mem_alloc(got_mem, gcb, sizeof *rd->mem, UDI_MEM_MOVABLE);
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

	udi_pio_unmap(rd->port);
	udi_pio_unmap(rd->timer);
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
	udi_debug_printf("udi_pcspk: unbound after %u tones\n", (unsigned)rd->tones);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* ---- udi_gio provider -------------------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);
}

/* Take the unanswered request away from the engine. */
static udi_gio_xfer_cb_t *
take_tone(rdata_t *rd)
{
	udi_gio_xfer_cb_t *cb = rd->tone;

	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
	rd->tone = NULL;
	return cb;
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_xfer_cb_t *old = take_tone(rd);

	rd->child_bound = FALSE;
	rd->child_unbind = cb;
	set(rd, 0);
	if (old != NULL)
		udi_gio_xfer_nak(old, UDI_STAT_TERMINATED);
	next(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_gio_rw_params_t *params = cb->tr_params;
	udi_gio_xfer_cb_t *old;
	udi_ubit32_t f;
	udi_status_t st = UDI_OK;

	if (cb->op != PCSPK_OP_TONE)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (params->offset_lo != 0 && (params->offset_lo < PCSPK_FREQ_MIN ||
					    params->offset_lo > PCSPK_FREQ_MAX))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (cb->data_buf != NULL && cb->data_buf->buf_size != 0)
		st = UDI_STAT_NOT_UNDERSTOOD;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	f = params->offset_lo;
	old = take_tone(rd);
	if (rd->failed)
		st = UDI_STAT_HW_PROBLEM;
	else if (rd->ms != 0 || rd->count != 0)	/* or it has not begun */
		st = UDI_STAT_ABORTED;
	rd->tone = cb;
	rd->ms = params->offset_hi;
	rd->failed = FALSE;
	set(rd, f != 0 ? (TIMER_MHZ + f / 2) / f : 0);
	if (f != 0)
		rd->tones++;
	if (old != NULL && st == UDI_OK)
		udi_gio_xfer_ack(old);
	else if (old != NULL)
		udi_gio_xfer_nak(old, st);
	next(rd);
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
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, PCSPK_GIO_TYPE);
		a[0].attr_length = sizeof PCSPK_GIO_TYPE;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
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
	rd->unbind = cb;
	if (rd->running)
		next(rd);
	else					/* the bind has failed */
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
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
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
