/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See plat_dev.h. */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "plat_dev.h"

static void take_down(plat_dev_t *d);

/* ---- bind, in the order of the functions ------------------------------------- */

static void
end_bind(plat_dev_t *d, udi_status_t st)
{
	udi_channel_event_cb_t *cb = d->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	d->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	plat_dev_t *d = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	d->bound_cb = cb;
	d->regs = d->intr_regs = UDI_NULL_PIO_HANDLE;
	d->intr_channel = UDI_NULL_CHANNEL;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	plat_dev_t *d = gcb->context;

	d->path = path;
	d->have_path = TRUE;
	plat_dev_ready(d);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	plat_dev_t *d = gcb->context;

	d->mem = mem;
	udi_buf_path_alloc(got_path, gcb);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	plat_dev_t *d = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		end_bind(d, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	d->intr_regs = h;
	udi_mem_alloc(got_mem, gcb, d->kind->mem_size, UDI_MEM_MOVABLE);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	plat_dev_t *d = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		end_bind(d, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	d->regs = h;
	if (d->kind->intr != NULL && d->n_irq != 0)
		udi_pio_map(intr_mapped, gcb, 0, 0, d->kind->size, d->kind->intr,
			    d->kind->n_intr, UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
	else
		udi_mem_alloc(got_mem, gcb, d->kind->mem_size, UDI_MEM_MOVABLE);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	plat_dev_t *d = gcb->context;

	(void)length;
	d->kind = plat_dev_kind(d);
	if (d->kind == NULL || (type == UDI_ATTR_UBIT32 &&
				UDI_ATTR32_GET(d->attr) < d->kind->size)) {
		udi_debug_printf("%s: no driver for this device\n", d->compatible);
		end_bind(d, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, d->kind->size, d->kind->regs,
		    d->kind->n_regs, UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	plat_dev_t *d = gcb->context;

	(void)length;
	d->n_irq = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(d->attr) : 0;
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, d->attr, sizeof d->attr);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	plat_dev_t *d = gcb->context;

	(void)length;
	d->clock = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(d->attr) : 0;
	udi_instance_attr_get(got_nirq, gcb, UDI_X_PLAT_A_NIRQ, 0, d->attr, sizeof d->attr);
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	plat_dev_t *d = gcb->context;

	if (type != UDI_ATTR_STRING || length == 0)
		d->compatible[0] = '\0';
	d->compatible[sizeof d->compatible - 1] = '\0';
	udi_instance_attr_get(got_clock, gcb, UDI_X_PLAT_A_CLOCK_FREQUENCY, 0, d->attr,
			      sizeof d->attr);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	plat_dev_t *d = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		end_bind(d, st);
		return;
	}
	d->constraints = constraints;
	d->bus_cb = cb;
	udi_instance_attr_get(got_compatible, UDI_GCB(cb), UDI_X_PLAT_A_COMPATIBLE, 0,
			      d->compatible, sizeof d->compatible);
}

/* ---- the interrupt ------------------------------------------------------------ */

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	plat_dev_t *d = gcb->context;

	new_cb->context = d;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++d->n_event_cbs < PLAT_DEV_EVENTS)
		udi_cb_alloc(got_event_cb, gcb, PLAT_CB_EVENT, d->intr_channel);
	else
		end_bind(d, UDI_OK);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	plat_dev_t *d = UDI_GCB(cb)->context;

	if (st != UDI_OK)
		d->intr_regs = cb->preprocessing_handle;	/* still ours */
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		end_bind(d, st);
		return;
	}
	d->intr_attached = TRUE;
	udi_cb_alloc(got_event_cb, UDI_GCB(d->bus_cb), PLAT_CB_EVENT, d->intr_channel);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	plat_dev_t *d = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = d;
	a->interrupt_idx = d->irq;
	a->min_event_pend = PLAT_DEV_EVENTS;
	a->preprocessing_handle = d->intr_regs;
	d->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	plat_dev_t *d = gcb->context;

	d->intr_channel = channel;
	udi_cb_alloc(got_attach_cb, gcb, PLAT_CB_ATTACH, gcb->channel);
}

void
plat_dev_bound(plat_dev_t *d, udi_status_t st)
{
	udi_cb_t *gcb = UDI_GCB(d->bus_cb);

	if (st != UDI_OK || UDI_HANDLE_IS_NULL(d->intr_regs, udi_pio_handle_t))
		end_bind(d, st);
	else
		udi_channel_spawn(got_intr_channel, gcb, gcb->channel, d->irq,
				  PLAT_OPS_INTR, d);
}

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	plat_dev_t *d = UDI_GCB(cb)->context;
	udi_ubit16_t result = cb->intr_result;

	(void)flags;
	udi_intr_event_rdy(cb);
	d->interrupts++;
	if (d->unbind == NULL)
		plat_dev_intr(d, result);
}

/* ---- registers and waits -------------------------------------------------------- */

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	plat_dev_t *d = gcb->context;

	(void)buf;
	d->busy = FALSE;
	if (d->unbind != NULL)
		take_down(d);
	else
		plat_dev_done(d, st, result);
}

void
plat_dev_io(plat_dev_t *d, udi_index_t label)
{
	udi_assert(!d->busy);
	d->busy = TRUE;
	udi_pio_trans(io_done, UDI_GCB(d->bus_cb), d->regs, label, NULL, d->mem);
}

static void
waited(udi_cb_t *gcb)
{
	plat_dev_t *d = gcb->context;

	d->busy = d->waiting = FALSE;
	plat_dev_done(d, UDI_OK, 0);
}

void
plat_dev_wait(plat_dev_t *d, udi_ubit32_t ms)
{
	udi_time_t t;

	udi_assert(!d->busy);
	d->busy = d->waiting = TRUE;
	t.seconds = ms / 1000;
	t.nanoseconds = ms % 1000 * 1000000UL;
	udi_timer_start(waited, UDI_GCB(d->bus_cb), t);
}

/* ---- unbind ------------------------------------------------------------------------ */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	plat_dev_t *d = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = d->unbind;

	/* The environment closes only bind channels by itself. */
	if (d->intr_channel != UDI_NULL_CHANNEL)
		udi_channel_close(d->intr_channel);
	d->intr_channel = UDI_NULL_CHANNEL;
	udi_pio_unmap(d->regs);
	udi_pio_unmap(d->intr_regs);
	d->regs = d->intr_regs = UDI_NULL_PIO_HANDLE;
	if (d->mem != NULL)
		udi_mem_free(d->mem);
	d->mem = NULL;
	if (d->have_path)
		udi_buf_path_free(d->path);
	d->have_path = FALSE;
	udi_dma_constraints_free(d->constraints);
	udi_cb_free(UDI_GCB(cb));
	d->bus_cb = NULL;
	d->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	plat_dev_t *d = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	d->intr_attached = FALSE;
	udi_bus_unbind_req(d->bus_cb);
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *detach = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = gcb->context;
	detach->interrupt_idx = ((plat_dev_t *)gcb->context)->irq;
	udi_intr_detach_req(detach);
}

static void
take_down(plat_dev_t *d)
{
	if (d->intr_attached)
		udi_cb_alloc(got_detach_cb, UDI_GCB(d->bus_cb), PLAT_CB_DETACH,
			     UDI_GCB(d->bus_cb)->channel);
	else
		udi_bus_unbind_req(d->bus_cb);
}

void
plat_dev_release(plat_dev_t *d, udi_mgmt_cb_t *cb)
{
	if (d->bus_cb == NULL || d->unbind != NULL) {	/* the bus refused the bind */
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	d->unbind = cb;
	if (d->waiting) {
		udi_timer_cancel(UDI_GCB(d->bus_cb));
		d->busy = d->waiting = FALSE;
	}
	if (!d->busy)
		take_down(d);
}

udi_bus_device_ops_t plat_dev_bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
udi_intr_handler_ops_t plat_dev_intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
