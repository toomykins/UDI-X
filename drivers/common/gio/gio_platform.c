/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See gio_platform.h. */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "gio_platform.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2
#define OPS_INTR	3

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2
#define CB_GIO_EVENT	3
#define CB_INTR_ATTACH	4
#define CB_INTR_EVENT	5
#define CB_INTR_DETACH	6
#define CB_GCB		7

#define INTR_CBS	3	/* for each interrupt */

/* ---- gio_children ------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((gio_platform_t *)rdata)->gio;
}

void
gio_children_start(void *rdata)
{
	gio_platform_t *p = rdata;

	/* The client is unbinding: what is still in the queue is not begun. */
	if (p->child_unbind != NULL)
		gio_children_done(&p->gio, UDI_STAT_TERMINATED);
	else
		p->kind->start(p);
}

/* ---- the client's unbind --------------------------------------------------------- */

static void
quiet(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	gio_platform_t *p = ((gio_child_chan_t *)gcb->context)->rdata;

	(void)buf;
	(void)st;
	(void)result;
	p->child_unbind = NULL;
	p->quieting = FALSE;
	gio_children_ops.gio_unbind_req_op(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

/* Go on with the unbind once the requests have ended and the event is back. */
static void
finish_unbind(gio_platform_t *p)
{
	udi_gio_bind_cb_t *cb = p->child_unbind;

	/* Requests that end inside each other come here more than once. */
	if (cb == NULL || p->quieting || p->gio.req != NULL || p->child.q_n != 0 ||
	    (p->kind->events && p->event_cb == NULL))
		return;
	if (p->event_cb != NULL)
		udi_cb_free(UDI_GCB(p->event_cb));
	p->event_cb = NULL;
	p->events = 0;
	p->quieting = TRUE;
	if (p->kind->forget != NULL)
		p->kind->forget(p);
	if (p->kind->quiet != 0)
		udi_pio_trans(quiet, UDI_GCB(cb), p->regs, p->kind->quiet, NULL, NULL);
	else
		quiet(UDI_GCB(cb), NULL, UDI_OK, 0);
}

/* ---- requests ------------------------------------------------------------------ */

void
gio_platform_done(gio_platform_t *p, udi_status_t st)
{
	gio_children_done(&p->gio, st);
	finish_unbind(p);
}

static void
replied(udi_cb_t *gcb, udi_buf_t *buf)
{
	gio_platform_t *p = ((gio_child_chan_t *)gcb->context)->rdata;

	p->gio.req->data_buf = buf;
	gio_platform_done(p, UDI_OK);
}

void
gio_platform_reply(gio_platform_t *p, const void *bytes, udi_size_t size)
{
	udi_buf_t *buf = p->gio.req->data_buf;

	udi_buf_write(replied, UDI_GCB(p->gio.req), bytes, size, buf, 0,
		      buf != NULL ? buf->buf_size : 0, UDI_NULL_BUF_PATH);
}

void
gio_platform_reply_word(gio_platform_t *p, udi_ubit32_t value)
{
	udi_ubit8_t i;

	for (i = 0; i < 4; i++)
		p->word[i] = (udi_ubit8_t)(value >> 8 * i);
	gio_platform_reply(p, p->word, 4);
}

udi_size_t
gio_platform_length(gio_platform_t *p)
{
	udi_buf_t *buf = p->gio.req->data_buf;

	return buf != NULL ? buf->buf_size : 0;
}

udi_ubit32_t
gio_platform_word(gio_platform_t *p, udi_size_t offset)
{
	udi_ubit8_t b[4];

	udi_buf_read(p->gio.req->data_buf, offset, 4, b);
	return (udi_ubit32_t)b[0] | (udi_ubit32_t)b[1] << 8 |
	       (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24;
}

/* ---- registers and time ------------------------------------------------------------ */

static void detach_line(gio_platform_t *p);

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	gio_platform_t *p = gcb->context;

	(void)buf;
	p->io_busy = FALSE;
	p->kind->io_done(p, st, result);
	/* The driver's unbind waits for the last transaction. */
	if (p->unbind != NULL && p->n_attached == 0 && !p->io_busy)
		detach_line(p);
}

void
gio_platform_io(gio_platform_t *p, udi_index_t label)
{
	udi_assert(!p->io_busy);
	p->io_busy = TRUE;
	udi_pio_trans(io_done, p->io_gcb, p->regs, label, NULL, p->mem);
}

static void
expired(udi_cb_t *gcb)
{
	gio_platform_t *p = gcb->context;

	p->timer_on = FALSE;
	p->kind->expired(p);
}

void
gio_platform_timer(gio_platform_t *p, udi_ubit32_t us)
{
	udi_time_t t;

	gio_platform_timer_stop(p);
	t.seconds = us / 1000000;
	t.nanoseconds = us % 1000000 * 1000;
	p->timer_on = TRUE;
	udi_timer_start(expired, p->timer_gcb, t);
}

void
gio_platform_timer_stop(gio_platform_t *p)
{
	if (p->timer_on)
		udi_timer_cancel(p->timer_gcb);
	p->timer_on = FALSE;
}

/* ---- events ------------------------------------------------------------------------- */

static void
send_event(gio_platform_t *p)
{
	udi_gio_event_cb_t *cb = p->event_cb;
	udi_ubit8_t i, code;

	if (cb == NULL)
		return;
	/* In turn, so that a busy code does not hide the others. */
	for (i = 1; i <= 32; i++) {
		code = (udi_ubit8_t)((p->last_event + i) % 32);
		if (p->events >> code & 1) {
			p->events &= ~(1UL << code);
			p->last_event = code;
			p->event_cb = NULL;
			cb->event_code = code;
			udi_gio_event_ind(cb);
			return;
		}
	}
}

void
gio_platform_event(gio_platform_t *p, udi_ubit8_t code)
{
	/* A late interrupt must not leave an event for the next client. */
	if (p->child_unbind != NULL || !p->child.bound)
		return;
	p->events |= 1UL << code;
	send_event(p);
}

void
gio_platform_drop_event(gio_platform_t *p, udi_ubit8_t code)
{
	p->events &= ~(1UL << code);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	gio_platform_t *p = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	p->event_cb = cb;
	/* An unbinding client gets no more of them. */
	if (p->child_unbind == NULL)
		send_event(p);
	finish_unbind(p);
}

/* ---- udi_gio provider --------------------------------------------------------------- */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	gio_platform_t *p = ((gio_child_chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	p->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	gio_children_ops.gio_bind_req_op(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	gio_platform_t *p = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	if (p->kind->events && p->gio.open && !p->child.bound)
		udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT,
			     UDI_GCB(cb)->channel);
	else
		gio_children_ops.gio_bind_req_op(cb);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	gio_platform_t *p = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	p->child_unbind = cb;
	finish_unbind(p);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	gio_children_ops.gio_xfer_req_op(cb);
}

/* ---- interrupts ------------------------------------------------------------------------ */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	gio_platform_t *p = UDI_GCB(cb)->context;

	(void)flags;
	p->n_intr++;
	p->kind->interrupt(p, cb);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(gio_platform_t *p, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = p->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("%s: bind failed: %s\n", gio_platform_name, problem);
	else
		udi_debug_printf("%s: %s\n", gio_platform_name, p->kind->compatible);
	p->running = p->gio.open = st == UDI_OK;
	p->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	gio_platform_t *p = UDI_GCB(cb)->context;
	udi_ubit8_t i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	p->bound_cb = cb;
	p->regs = p->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < GIO_PLATFORM_LINES; i++)
		p->intr_channel[i] = UDI_NULL_CHANNEL;
	p->gio.child = &p->child;
	p->gio.n = 1;
	p->gio.only = GIO_CHILDREN_ANY;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void attach_line(gio_platform_t *p);

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	gio_platform_t *p = gcb->context;

	new_cb->context = p;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++p->n_intr_cbs < INTR_CBS)
		udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT,
			     p->intr_channel[p->n_attached - 1]);
	else
		attach_line(p);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	gio_platform_t *p = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		p->intr_regs = cb->preprocessing_handle;	/* still ours */
		udi_cb_free(UDI_GCB(cb));
		bind_done(p, "no interrupt", st);
		return;
	}
	udi_cb_free(UDI_GCB(cb));
	p->n_intr_cbs = 0;
	udi_cb_alloc(got_intr_cb, UDI_GCB(p->bus_cb), CB_INTR_EVENT,
		     p->intr_channel[p->n_attached++]);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	gio_platform_t *p = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = p;
	a->interrupt_idx = p->n_attached;
	a->min_event_pend = INTR_CBS;
	a->preprocessing_handle = p->intr_regs;
	p->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	gio_platform_t *p = gcb->context;

	p->intr_channel[p->n_attached] = channel;
	udi_cb_alloc(got_attach_cb, gcb, CB_INTR_ATTACH, gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	gio_platform_t *p = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(p, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->intr_regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, p->n_attached, OPS_INTR, p);
}

/* Attach the next interrupt, if there is one. */
static void
attach_line(gio_platform_t *p)
{
	if (p->kind->intr_list == NULL || p->n_attached == p->n_lines) {
		bind_done(p, NULL, UDI_OK);
		return;
	}
	udi_pio_map(intr_mapped, UDI_GCB(p->bus_cb), 0, 0, p->kind->reg_size,
		    p->kind->intr_list, p->kind->n_intr_list,
		    (udi_ubit16_t)(p->kind->pio_attr | UDI_PIO_STRICTORDER), 0, 0);
}

void
gio_platform_probed(gio_platform_t *p, const char *problem)
{
	if (problem != NULL)
		bind_done(p, problem, UDI_STAT_CANNOT_BIND);
	else
		attach_line(p);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	gio_platform_t *p = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(p, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->regs = h;
	p->kind->probe(p);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	gio_platform_t *p = gcb->context;

	p->mem = mem;
	/* Some kinds have registers for as far as the bus says. */
	udi_pio_map(regs_mapped, gcb, 0, 0, p->reg_size, p->kind->list, p->kind->n_list,
		    (udi_ubit16_t)(p->kind->pio_attr | UDI_PIO_STRICTORDER), 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	gio_platform_t *p = gcb->context;

	new_cb->context = p;
	if (p->io_gcb == NULL) {
		p->io_gcb = new_cb;
		udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
		return;
	}
	p->timer_gcb = new_cb;
	if (p->kind->mem_size == 0)
		got_mem(gcb, NULL);
	else
		udi_mem_alloc(got_mem, gcb, p->kind->mem_size, UDI_MEM_MOVABLE);
}

static void
got_n_lines(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	gio_platform_t *p = gcb->context;
	udi_ubit32_t n = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(p->attr) : 0;

	(void)length;
	p->n_lines = (udi_ubit8_t)(n < GIO_PLATFORM_LINES ? n : GIO_PLATFORM_LINES);
	if (p->n_lines == 0 && p->kind->need_intr) {
		bind_done(p, "no interrupt", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	gio_platform_t *p = gcb->context;

	(void)length;
	p->clock_hz = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(p->attr) : 0;
	udi_instance_attr_get(got_n_lines, gcb, UDI_X_PLAT_A_NIRQ, 0, p->attr, sizeof p->attr);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	gio_platform_t *p = gcb->context;

	(void)length;
	p->reg_size = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(p->attr) : 0;
	if (p->reg_size < p->kind->reg_size) {
		bind_done(p, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_clock, gcb, UDI_X_PLAT_A_CLOCK_FREQUENCY, 0, p->attr,
			      sizeof p->attr);
}

/* The names of the device, the most specific first. */
static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	gio_platform_t *p = gcb->context;
	const gio_platform_kind_t *const *k;
	char name[sizeof "compatible1"];

	(void)length;
	for (k = gio_platform_kinds; type == UDI_ATTR_STRING && *k != NULL; k++)
		if (udi_strcmp((char *)p->attr, (*k)->compatible) == 0) {
			p->kind = *k;
			udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, p->attr,
					      sizeof p->attr);
			return;
		}
	if (++p->n_name == UDI_X_PLAT_MAX_COMPATIBLE) {
		bind_done(p, "unknown device", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_snprintf(name, sizeof name, UDI_X_PLAT_A_COMPATIBLE_N, (unsigned)p->n_name);
	udi_instance_attr_get(got_name, gcb, name, 0, p->attr, sizeof p->attr);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	gio_platform_t *p = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(p, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);	/* no DMA */
	p->bus_cb = cb;
	p->n_name = 0;
	udi_instance_attr_get(got_name, UDI_GCB(cb), UDI_X_PLAT_A_COMPATIBLE, 0, p->attr,
			      sizeof p->attr);
}

/* ---- unbind ---------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	gio_platform_t *p = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = p->unbind;
	udi_ubit8_t i;

	/* The environment closes only bind channels by itself. */
	for (i = 0; i < GIO_PLATFORM_LINES; i++)
		if (p->intr_channel[i] != UDI_NULL_CHANNEL)
			udi_channel_close(p->intr_channel[i]);
	udi_pio_unmap(p->regs);
	udi_pio_unmap(p->intr_regs);
	udi_mem_free(p->mem);
	if (p->io_gcb != NULL)
		udi_cb_free(p->io_gcb);
	if (p->timer_gcb != NULL)
		udi_cb_free(p->timer_gcb);
	p->io_gcb = p->timer_gcb = NULL;
	udi_cb_free(UDI_GCB(cb));
	p->bus_cb = NULL;
	p->unbind = NULL;
	udi_debug_printf("%s: unbound after %u interrupts\n", gio_platform_name,
			 (unsigned)p->n_intr);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	gio_platform_t *p = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = p;
	d->interrupt_idx = (udi_ubit8_t)(p->n_attached - 1);
	udi_intr_detach_req(d);
}

static void
detach_line(gio_platform_t *p)
{
	if (p->n_attached > 0)
		udi_cb_alloc(got_detach_cb, UDI_GCB(p->bus_cb), CB_INTR_DETACH,
			     UDI_GCB(p->bus_cb)->channel);
	else if (!p->io_busy)
		udi_bus_unbind_req(p->bus_cb);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	gio_platform_t *p = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	p->n_attached--;
	detach_line(p);
}

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	gio_platform_t *p = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!p->running)
			break;
		a = gio_children_string(a, "gio_type", p->kind->gio_type);
		a = gio_children_string(a, "address_locator", "0");
		cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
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
	gio_platform_t *p = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || p->bus_cb == NULL || p->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child was unbound before, so nothing uses the device. */
	p->unbind = cb;
	p->running = p->gio.open = FALSE;
	detach_line(p);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

udi_mgmt_ops_t gio_platform_mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	gio_event_res
};

const udi_ubit8_t gio_platform_op_flags[8] = { 0 };

udi_ops_init_t gio_platform_ops_init[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, gio_platform_op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (gio_child_chan_t),
	  (udi_ops_vector_t *)&gio_ops, gio_platform_op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, gio_platform_op_flags },
	{ 0 }
};
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
udi_cb_init_t gio_platform_cb_init[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 0,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM,
	  GIO_PLATFORM_INTR_WORDS * 4, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_gcb_init_t gio_platform_gcb_init[] = {
	{ CB_GCB, 0 },
	{ 0 }
};
