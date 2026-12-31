/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pcmisc/pcmisc.c -- UDI driver for three PC devices of one port
 * each: the debug console (0xE9), QEMU's debug exit device and system control
 * port A (0x92: address line 20 and fast reset). udi_gio providers, see
 * pcmisc_gio.h and PROVENANCE.md. One region, strict C90.
 *
 * common/gio/gio_children.c has the binds and queues of the children. It
 * serves one request at a time. None of these devices has an interrupt.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "gio_children.h"
#include "syscon_power_gio.h"
#include "pcmisc_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GCB		2

/* pci_device_id, see udiprops.txt */
#define ID_CONSOLE	0xDEB0UL
#define ID_EXIT		0xDEB1UL
#define ID_PORT_A	0x0092UL

#define CONSOLE_THERE	0xE9		/* what the console port reads as */
#define PORT_A_RESET	0x01		/* a change from 0 to 1 resets the CPU */
#define PORT_A_A20	0x02

#define CHUNK		512		/* bytes for the console at a time */
#define CHUNK_PAUSE_MS	1		/* so that others run in between */
#define END_POLL_MS	20		/* look for an unbind so often */
#define END_POLLS	50		/* and give up after a second */

/* ---- PIO ------------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define IN(r)		{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B1, 0 }
#define OUT(r)		{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, 0 }
#define AND(r, v)	{ UDI_PIO_AND_IMM + (r), B1, (v) }
#define OR(r, v)	{ UDI_PIO_OR_IMM + (r), B1, (v) }
#define END(r)		{ UDI_PIO_END, B2, (r) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* the 16-bit parameter in scratch */
#define PARAM(r)	IMM(R3, 0), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R3, B2, (r) }

#define L_READ		1	/* the result is what the port reads as */
#define L_WRITE		2	/* write the parameter */
#define L_PUTS		3	/* write that many bytes from memory */
#define L_A20		4	/* open the gate; the result is the port after it */
#define L_RESET		5	/* reset the CPU */

/* The other bits of port A belong to someone else (the disk light, a lock), so
 * they are written back as they were. */
static udi_pio_trans_t port_list[] = {
	LABEL(L_READ),
	IMM(R0, 0), IN(R0), END(R0),
	LABEL(L_WRITE),
	PARAM(R0), OUT(R0), ENDI(0),
	LABEL(L_PUTS),
	PARAM(R0), IMM(R1, 0), IMM(R2, 0),
	{ UDI_PIO_REP_OUT_IND, B1, UDI_PIO_REP_ARGS(UDI_PIO_MEM, R1, 1, R2, 0, R0) },
	ENDI(0),
	LABEL(L_A20),
	IMM(R0, 0), IN(R0), AND(R0, 0xFF & ~PORT_A_RESET), OR(R0, PORT_A_A20), OUT(R0),
	IN(R0), END(R0),
	LABEL(L_RESET),
	IMM(R0, 0), IN(R0), AND(R0, 0xFF & ~PORT_A_RESET), OUT(R0),
	OR(R0, PORT_A_RESET), OUT(R0), ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

/* the children of port A. The other devices have one, number 0. */
enum { PORT_A_POWER, PORT_A_GATE, MAX_CHILDREN };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* the bus bind cb; NULL: not bound */
	udi_cb_t	*gcb;			/* for the request being served */
	udi_pio_handle_t port;
	udi_ubit8_t	*mem;			/* CHUNK bytes for the console */
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit32_t	id;
	udi_mgmt_cb_t	*unbind;

	gio_children_t	gio;
	gio_child_t	child[MAX_CHILDREN];
	udi_size_t	done;			/* bytes of the request that are out */
	udi_ubit8_t	polls;
	udi_ubit8_t	level;			/* the answer about the gate */
} rdata_t;

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->gio;
}

/* ---- requests ------------------------------------------------------------------ */

static void
port(rdata_t *rd, udi_index_t label, udi_ubit32_t param,
     udi_pio_trans_call_t *callback)
{
	*(udi_ubit16_t *)rd->gcb->scratch = (udi_ubit16_t)param;
	udi_pio_trans(callback, rd->gcb, rd->port, label, NULL, rd->mem);
}

static void
pause(rdata_t *rd, udi_ubit32_t ms, udi_timer_expired_call_t *callback)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	udi_timer_start(callback, rd->gcb, t);
}

/* The client of the request has asked to unbind. */
static udi_boolean_t
unbinding(const rdata_t *rd)
{
	return rd->gio.child[rd->gio.from].unbind != NULL;
}

/* ---- the console ---- */

static void puts_next(udi_cb_t *gcb);

static void
puts_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK)
		gio_children_done(&rd->gio, UDI_STAT_HW_PROBLEM);
	else if (rd->done == rd->gio.req->data_buf->buf_size)
		gio_children_done(&rd->gio, UDI_OK);
	else
		pause(rd, CHUNK_PAUSE_MS, puts_next);
}

static void
puts_next(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;
	udi_buf_t *buf = rd->gio.req->data_buf;
	udi_size_t n = buf->buf_size - rd->done;

	if (unbinding(rd)) {
		gio_children_done(&rd->gio, UDI_STAT_TERMINATED);
		return;
	}
	if (n > CHUNK)
		n = CHUNK;
	udi_buf_read(buf, rd->done, n, rd->mem);
	rd->done += n;
	port(rd, L_PUTS, (udi_ubit32_t)n, puts_done);
}

/* ---- the end of the machine ---- */

/* It should be over, but nothing says when. So the answer, that it is not, has
 * to wait. */
static void
still_running(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	if (++rd->polls == END_POLLS || unbinding(rd))
		gio_children_done(&rd->gio, UDI_STAT_NOT_RESPONDING);
	else
		pause(rd, END_POLL_MS, still_running);
}

static void
end_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		gio_children_done(&rd->gio, UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->polls = 0;
	pause(rd, END_POLL_MS, still_running);
}

/* ---- address line 20 ---- */

static void
gate_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	rd->level = (result & PORT_A_A20) != 0;
	if (st != UDI_OK)
		gio_children_done(&rd->gio, UDI_STAT_HW_PROBLEM);
	else if (rd->gio.req->op == A20_GIO_OP_STATUS)
		gio_children_reply(&rd->gio, &rd->level, 1, rd->path);
	else
		gio_children_done(&rd->gio, rd->level ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

/* ---- all ---- */

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	const udi_gio_xfer_cb_t *cb = rd->gio.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t len = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_ubit32_t code = params->offset_lo;
	udi_boolean_t zero = params->offset_hi == 0 && code == 0;
	udi_status_t st = UDI_STAT_NOT_SUPPORTED;

	if (rd->id == ID_CONSOLE) {
		if (cb->op == UDI_GIO_OP_WRITE) {
			if (zero && len != 0) {
				rd->done = 0;
				puts_next(rd->gcb);
				return;
			}
			st = zero ? UDI_OK : UDI_STAT_NOT_UNDERSTOOD;
		}
	} else if (rd->id == ID_PORT_A && rd->gio.from == PORT_A_GATE) {
		if (cb->op == A20_GIO_OP_ENABLE || cb->op == A20_GIO_OP_STATUS) {
			if (zero && len == (cb->op == A20_GIO_OP_STATUS ? 1U : 0U)) {
				port(rd, cb->op == A20_GIO_OP_STATUS ? L_READ : L_A20,
				     0, gate_done);
				return;
			}
			st = UDI_STAT_NOT_UNDERSTOOD;
		}
	} else if (cb->op == POWER_GIO_OP_OFF || cb->op == POWER_GIO_OP_RESET ||
		   cb->op == POWER_GIO_OP_FAIL) {
		if (params->offset_hi != 0 || len != 0 ||
		    code > (cb->op == POWER_GIO_OP_FAIL ? 0xFFFFUL : 0)) {
			st = UDI_STAT_NOT_UNDERSTOOD;
		} else if (rd->id == ID_PORT_A) {
			if (cb->op == POWER_GIO_OP_RESET) {
				port(rd, L_RESET, 0, end_done);
				return;
			}
		} else if (cb->op != POWER_GIO_OP_RESET && code <= PCMISC_EXIT_MAX) {
			port(rd, L_WRITE, code, end_done);
			return;
		}
	}
	gio_children_done(&rd->gio, st);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_pcmisc: bind failed: %s\n", problem);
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
	rd->port = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* A read has no effect on any of the three. Where nothing decodes the port, it
 * gives 0xFF. */
static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const char *problem = NULL;

	(void)buf;
	if (st != UDI_OK)
		problem = "the port cannot be read";
	else if (rd->id == ID_CONSOLE && result != CONSOLE_THERE)
		problem = "no debug console";
	else if (rd->id == ID_EXIT && result != 0)
		problem = "no debug exit device";
	else if (rd->id == ID_PORT_A && result == 0xFF)
		problem = "no system control port";
	if (problem != NULL) {
		udi_debug_printf("udi_pcmisc: device %04x reads as %02x\n",
				 (unsigned)rd->id, (unsigned)result);
		bind_done(rd, problem, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->gio.child = rd->child;
	rd->gio.n = rd->id == ID_PORT_A ? 2 : 1;
	rd->gio.only = GIO_CHILDREN_ANY;
	rd->gio.open = TRUE;
	bind_done(rd, NULL, UDI_OK);
}

static void
port_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->port = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t))
		bind_done(rd, "no register", UDI_STAT_RESOURCE_UNAVAIL);
	else
		port(rd, L_READ, 0, probed);
}

static void
got_id(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type != UDI_ATTR_UBIT32 ||
	    (rd->id != ID_CONSOLE && rd->id != ID_EXIT && rd->id != ID_PORT_A)) {
		bind_done(rd, "unknown device", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(port_mapped, gcb, UDI_PCI_BAR_0, 0, 1, port_list, NELEM(port_list),
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_instance_attr_get(got_id, gcb, "pci_device_id", 0, &rd->id, sizeof rd->id);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_buf_path_alloc(got_path, gcb);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, CHUNK, UDI_MEM_MOVABLE);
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
	udi_dma_constraints_free(constraints);	/* no DMA */
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->port);
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->gcb != NULL)
		udi_cb_free(rd->gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* No device here has an interrupt, so neither of these is called. */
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

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static const char *
type_of(const rdata_t *rd, udi_ubit32_t child)
{
	if (rd->id == ID_CONSOLE)
		return PCMISC_CONSOLE_TYPE;
	return child == PORT_A_GATE ? PCMISC_A20_TYPE : POWER_GIO_TYPE;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit32_t child = 0;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		break;
	case UDI_ENUMERATE_NEXT:
		child = cb->child_ID + 1;
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:				/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->gio.open || child >= rd->gio.n) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	a = gio_children_string(a, "gio_type", type_of(rd, child));
	a = gio_children_string(a, "address_locator", child == 0 ? "0" : "1");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = child;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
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
	/* The children were unbound before, so nothing uses the port. */
	rd->unbind = cb;
	rd->gio.open = FALSE;
	udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};

static const udi_ubit8_t op_flags[5] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_CHILDREN_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, sizeof (udi_ubit16_t) },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
