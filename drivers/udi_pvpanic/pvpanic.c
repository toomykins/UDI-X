/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_pvpanic/pvpanic.c -- UDI driver for QEMU's pvpanic-pci device,
 * a udi_gio provider (pvpanic_gio.h). Written from QEMU's
 * docs/specs/pvpanic.rst. See PROVENANCE.md. One region, strict C90.
 *
 * The device is one byte in BAR 0. It reads as the set of events that the
 * device takes. Writing an event reports it to the host. There is no
 * interrupt, no DMA and nothing to wait for.
 *
 * Each request runs on its own control block and the environment serialises
 * the trans lists, so there is no queue here. A register write cannot be
 * called back: unbind waits for the requests that have started.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "pvpanic_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1

#define R_EVENTS	0	/* the only register, in BAR 0 */
#define REG_SIZE	1
#define KNOWN_EVENTS	(PVPANIC_PANICKED | PVPANIC_CRASH_LOADED | PVPANIC_SHUTDOWN)

/* ---- PIO ------------------------------------------------------------------- */

#define L_READ		0	/* the start of the list */
#define L_PANICKED	1
#define L_CRASH_LOADED	2
#define L_SHUTDOWN	3

#define NOTIFY(label, event) \
	{ UDI_PIO_LABEL, 0, (label) }, \
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, (event) }, \
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + UDI_PIO_R0, UDI_PIO_1BYTE, R_EVENTS }, \
	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }

static udi_pio_trans_t reg_list[] = {
	{ UDI_PIO_IN + UDI_PIO_DIRECT + UDI_PIO_R0, UDI_PIO_1BYTE, R_EVENTS },
	{ UDI_PIO_END, UDI_PIO_2BYTE, UDI_PIO_R0 },
	NOTIFY(L_PANICKED, PVPANIC_PANICKED),
	NOTIFY(L_CRASH_LOADED, PVPANIC_CRASH_LOADED),
	NOTIFY(L_SHUTDOWN, PVPANIC_SHUTDOWN)
};

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_boolean_t	running;
	udi_ubit8_t	events;			/* what the device takes */

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests that have started */
	udi_gio_bind_cb_t *child_unbind;	/* these two wait for them */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

/* ---- requests ------------------------------------------------------------------ */

/* Go on with an unbind once no request runs. */
static void
settle(rdata_t *rd)
{
	udi_gio_bind_cb_t *cb = rd->child_unbind;

	if (rd->busy != 0)
		return;
	if (cb != NULL) {
		rd->child_unbind = NULL;
		udi_gio_unbind_ack(cb);
	}
	if (rd->unbind != NULL)
		udi_bus_unbind_req(rd->bus_cb);
}

static void
notified(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	(void)buf;				/* the list has none */
	(void)result;
	rd->busy--;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, UDI_STAT_HW_PROBLEM);
	settle(rd);
}

static void
events_copied(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_xfer_cb_t *cb = UDI_MCB(gcb, udi_gio_xfer_cb_t);

	rd->busy--;
	cb->data_buf = buf;
	udi_gio_xfer_ack(cb);
	settle(rd);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_ubit8_t event = 0;
	udi_index_t label = L_READ;
	udi_status_t st = UDI_OK;

	if (cb->op != PVPANIC_OP_EVENTS && cb->op != PVPANIC_OP_NOTIFY)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (cb->data_buf == NULL || cb->data_buf->buf_size != 1)
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (cb->op == PVPANIC_OP_NOTIFY) {
		udi_buf_read(cb->data_buf, 0, 1, &event);
		/* The device acts on one event for each write. */
		switch (event) {
		case PVPANIC_PANICKED:
			label = L_PANICKED;
			break;
		case PVPANIC_CRASH_LOADED:
			label = L_CRASH_LOADED;
			break;
		case PVPANIC_SHUTDOWN:
			label = L_SHUTDOWN;
			break;
		default:
			st = UDI_STAT_NOT_UNDERSTOOD;
		}
		/* It ignores one that it does not know. The client must hear. */
		if (st == UDI_OK && !(rd->events & event))
			st = UDI_STAT_NOT_SUPPORTED;
	}
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->busy++;
	if (cb->op == PVPANIC_OP_NOTIFY)
		udi_pio_trans(notified, UDI_GCB(cb), rd->regs, label, NULL, NULL);
	else
		udi_buf_write(events_copied, UDI_GCB(cb), &rd->events, 1,
			      cb->data_buf, 0, 1, UDI_NULL_BUF_PATH);
}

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

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	rd->child_unbind = cb;
	settle(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------ */

static void
bind_done(rdata_t *rd, udi_status_t st)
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
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_events(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	/* A device that is gone reads as all ones. */
	if (st != UDI_OK || result == 0xFF || !(result & KNOWN_EVENTS)) {
		udi_debug_printf("udi_pvpanic: no usable device: status %x, events %02x\n",
				 (unsigned)st, (unsigned)result);
		bind_done(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->events = (udi_ubit8_t)(result & KNOWN_EVENTS);
	rd->running = TRUE;
	udi_debug_printf("udi_pvpanic: events %02x\n", (unsigned)result);
	bind_done(rd, UDI_OK);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	udi_pio_trans(got_events, gcb, h, L_READ, NULL, NULL);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;			/* the register is one byte */
	if (st != UDI_OK) {
		udi_debug_printf("udi_pvpanic: no bus: status %x\n", (unsigned)st);
		bind_done(rd, st);
		return;
	}
	udi_dma_constraints_free(constraints);
	rd->bus_cb = cb;
	udi_pio_map(regs_mapped, UDI_GCB(cb), UDI_PCI_BAR_0, 0, REG_SIZE, reg_list,
		    sizeof reg_list / sizeof reg_list[0],
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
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

/* ---- management ----------------------------------------------------------------- */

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
		udi_strcpy((char *)a[0].attr_value, "pvpanic");
		a[0].attr_length = 8;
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
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->running = FALSE;
	rd->unbind = cb;
	settle(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------ */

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

static const udi_ubit8_t op_flags[8] = { 0 };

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

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
