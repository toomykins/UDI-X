/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_stm32_periph/periph.c -- UDI driver for small devices of the
 * STM32F2 and F4: SPI, ADC, EXTI with SYSCFG, and general-purpose timers. A
 * udi_gio provider. See PROVENANCE.md, and periph.h for how it is divided.
 */
#include "periph.h"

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
#define CB_GIO_XFER	6
#define CB_GIO_EVENT	7

enum { BINDING, RUNNING, QUIETING, STOPPING, GONE };	/* phase */

static const kind_t *const kinds[] = {
	&spi_kind, &adc_kind, &exti_kind, &syscfg_kind, &timer_kind
};

/* The attributes for all kinds. After these come the kind's own. */
static const char *const common_attrs[] = {
	"compatible", "plat_clock_frequency", "plat_nreg", "plat_nirq"
};
#define N_COMMON	((int)NELEM(common_attrs))

void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

/* ---- lists and time ----------------------------------------------------------- */

static void bind_io_done(periph_t *p, udi_ubit16_t result);
static void teardown(periph_t *p);

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	periph_t *p = gcb->context;

	(void)buf;
	p->io_busy = FALSE;
	if (st != UDI_OK)
		result = PIO_ERROR;
	switch (p->phase) {
	case BINDING:
		bind_io_done(p, result);
		return;
	case QUIETING:			/* a client with events leaves */
		p->phase = RUNNING;
		if (p->kind->left != NULL)
			p->kind->left(p);
		periph_let_go(p);
		return;
	case STOPPING:
		p->phase = GONE;
		teardown(p);
		return;
	default:
		p->kind->ran(p, result);
		return;
	}
}

void
periph_io(periph_t *p, udi_pio_handle_t h, udi_index_t label)
{
	udi_assert(!p->io_busy);
	p->io_busy = TRUE;
	udi_pio_trans(io_done, UDI_GCB(p->bus_cb), h, label, NULL, p->mem);
}

static void
time_over(udi_cb_t *gcb)
{
	periph_t *p = gcb->context;

	p->kind->expired(p);
}

void
periph_after(periph_t *p, udi_ubit32_t us)
{
	udi_time_t t;

	t.seconds = us / 1000000UL;
	t.nanoseconds = us % 1000000UL * 1000;
	udi_timer_start(time_over, p->timer_cb, t);
}

/* ---- requests ------------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((periph_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	periph_t *p = rdata;
	udi_status_t st;

	/* A client that has asked to unbind gets no more done. */
	if (p->closing != NULL && UDI_GCB(p->closing)->channel == UDI_GCB(p->g.req)->channel)
		st = UDI_STAT_TERMINATED;
	else
		st = p->kind->start(p);
	if (st != UDI_OK)
		periph_done(p, st);
}

udi_boolean_t
periph_cancelled(periph_t *p)
{
	return p->g.child[p->g.from].unbind != NULL;
}

/* ---- events and the end of a client ------------------------------------------------ */

static void
send_event(periph_t *p)
{
	udi_gio_event_cb_t *cb = p->event_cb;
	udi_ubit8_t i, n;

	if (cb == NULL)
		return;
	/* In turn, so that a busy one does not hide the others. */
	for (i = 1; i <= 16; i++) {
		n = (udi_ubit8_t)((p->last_event + i) % 16);
		if (p->events >> n & 1) {
			p->events &= (udi_ubit16_t)~(1UL << n);
			p->last_event = n;
			p->event_cb = NULL;
			cb->event_code = n;
			udi_gio_event_ind(cb);
			return;
		}
	}
}

void
periph_events(periph_t *p, udi_ubit16_t events)
{
	p->events |= events & p->watched;
	send_event(p);
}

void
periph_let_go(periph_t *p)
{
	udi_gio_bind_cb_t *cb = p->closing;

	p->closing = NULL;
	if (p->event_cb != NULL) {
		udi_cb_free(UDI_GCB(p->event_cb));
		p->event_cb = NULL;
	}
	gio_children_ops.gio_unbind_req_op(cb);
}

/* A client that gets events goes when its request is over and the event is
 * back. Then the device is silenced. */
static void
close_client(periph_t *p)
{
	if (p->closing == NULL || p->g.req != NULL || p->event_cb == NULL ||
	    p->phase != RUNNING)
		return;
	p->phase = QUIETING;
	periph_io(p, p->regs, L_QUIET);
}

void
periph_done(periph_t *p, udi_status_t st)
{
	gio_children_done(&p->g, st);
	if (p->kind->intr != NULL)
		close_client(p);
}

/* gio_children_reply() without a way to know when it is over would leave an
 * unbind waiting, so the copy ends in periph_done(). */
static void
replied(udi_cb_t *gcb, udi_buf_t *buf)
{
	periph_t *p = ((gio_child_chan_t *)gcb->context)->rdata;

	p->g.req->data_buf = buf;
	periph_done(p, UDI_OK);
}

void
periph_reply(periph_t *p, udi_size_t size)
{
	udi_buf_write(replied, UDI_GCB(p->g.req), p->reply, size,
		      p->g.req->data_buf, 0, DATA_LEN(p), p->path);
}

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	gio_children_ops.channel_event_ind_op(cb);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	periph_t *p = ((gio_child_chan_t *)gcb->context)->rdata;

	new_cb->context = gcb->context;
	p->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	gio_children_ops.gio_bind_req_op(UDI_MCB(gcb, udi_gio_bind_cb_t));
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	periph_t *p = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	if (p->kind == NULL || p->kind->intr == NULL || !p->g.open || p->child[0].bound) {
		gio_children_ops.gio_bind_req_op(cb);
		return;
	}
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	gio_child_chan_t *chan = UDI_GCB(cb)->context;
	periph_t *p = chan->rdata;

	if (p->kind->intr != NULL) {
		p->watched = p->events = 0;
		p->closing = cb;
		close_client(p);
		return;
	}
	/* While another child is being released, this one holds nothing. */
	if (p->kind->release != NULL && p->g.req == NULL && p->closing == NULL) {
		p->closing = cb;
		if (p->kind->release(p, chan->child_ID))
			return;
		p->closing = NULL;
	}
	gio_children_ops.gio_unbind_req_op(cb);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	gio_children_ops.gio_xfer_req_op(cb);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	periph_t *p = ((gio_child_chan_t *)UDI_GCB(cb)->context)->rdata;

	p->event_cb = cb;
	send_event(p);
	close_client(p);
}

/* ---- interrupts --------------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	periph_t *p = UDI_GCB(cb)->context;

	(void)flags;
	p->intr_count++;
	p->kind->intr(p, cb);
}

/* ---- bind, in the order of the functions ---------------------------------------------- */

/* The management agent unbinds next, which releases everything. */
static void
bind_done(periph_t *p, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = p->bound_cb;

	if (st != UDI_OK)
		udi_debug_printf("udi_stm32_periph: %s: bind failed: %s\n",
				 p->kind != NULL ? p->kind->compatible : "?", problem);
	else
		udi_debug_printf("udi_stm32_periph: %s, %u interrupts\n",
				 p->kind->compatible, (unsigned)p->n_attached);
	p->phase = st == UDI_OK ? RUNNING : GONE;
	p->g.open = st == UDI_OK;
	p->g.size_lo = st == UDI_OK ? p->kind->bind_size : 0;
	p->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	periph_t *p = UDI_GCB(cb)->context;
	int i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	p->bound_cb = cb;
	p->phase = BINDING;
	p->regs = p->intr_regs = UDI_NULL_PIO_HANDLE;
	for (i = 0; i < MAX_EXTRA; i++)
		p->extra[i] = UDI_NULL_PIO_HANDLE;
	p->g.child = p->child;
	p->g.n = 1;
	p->g.only = GIO_CHILDREN_ANY;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
got_path(udi_cb_t *gcb, udi_buf_path_t path)
{
	periph_t *p = gcb->context;

	p->path = path;
	p->have_path = TRUE;
	bind_done(p, NULL, UDI_OK);
}

static void next_intr(periph_t *p);

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	periph_t *p = gcb->context;

	new_cb->context = p;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++p->n_intr_cbs < p->kind->intr_events) {
		udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT, p->intr_channel[p->intr_no]);
		return;
	}
	p->intr_no++;
	next_intr(p);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	periph_t *p = UDI_GCB(cb)->context;

	if (st != UDI_OK) {
		p->intr_regs = cb->preprocessing_handle;	/* still ours */
		udi_cb_free(UDI_GCB(cb));
		udi_channel_close(p->intr_channel[p->intr_no]);
		bind_done(p, "no interrupt", st);
		return;
	}
	udi_cb_free(UDI_GCB(cb));
	p->n_attached++;
	p->n_intr_cbs = 0;
	udi_cb_alloc(got_intr_cb, UDI_GCB(p->bus_cb), CB_INTR_EVENT,
		     p->intr_channel[p->intr_no]);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	periph_t *p = gcb->context;
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = p;
	a->interrupt_idx = (udi_index_t)(p->first_intr + p->intr_no);
	a->min_event_pend = p->kind->intr_events;
	a->preprocessing_handle = p->intr_regs;
	p->intr_regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	periph_t *p = gcb->context;

	p->intr_channel[p->intr_no] = channel;
	udi_cb_alloc(got_attach_cb, gcb, CB_INTR_ATTACH, gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	periph_t *p = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(p, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->intr_regs = h;
	/* The bridge's end has the number of the interrupt. */
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel,
			  (udi_index_t)(p->first_intr + p->intr_no), OPS_INTR, p);
}

static void
next_intr(periph_t *p)
{
	udi_cb_t *gcb = UDI_GCB(p->bus_cb);

	if (p->intr_no < p->n_intr)
		udi_pio_map(intr_mapped, gcb, 0, 0, p->kind->size,
			    p->kind->intr_list(p->intr_no), p->kind->n_intr_list,
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
	else
		udi_buf_path_alloc(got_path, gcb);
}

static void
bind_io_done(periph_t *p, udi_ubit16_t result)
{
	if (result != PIO_OK) {
		bind_done(p, "the registers do not answer", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (p->kind->bind_step == NULL || !p->kind->bind_step(p, p->step++))
		next_intr(p);
}

static void map_extra(periph_t *p, udi_ubit8_t n);

static void
extra_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	periph_t *p = gcb->context;
	udi_ubit8_t n = (udi_ubit8_t)p->step;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(p, "no second registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->extra[n] = h;
	map_extra(p, (udi_ubit8_t)(n + 1));
}

static void
map_extra(periph_t *p, udi_ubit8_t n)
{
	p->step = n;
	if (n < p->n_extra) {
		udi_pio_map(extra_mapped, UDI_GCB(p->bus_cb), n + 1U, 0,
			    p->kind->extra_size, p->kind->extra, p->kind->n_extra,
			    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	p->step = 0;
	periph_io(p, p->regs, L_PROBE);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	periph_t *p = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(p, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	p->regs = h;
	map_extra(p, 0);
}

static void next_attr(periph_t *p);

static void
got_attr(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	periph_t *p = gcb->context;
	const char *problem = NULL;
	udi_boolean_t number = type == UDI_ATTR_UBIT32 && len == 4;
	udi_ubit32_t value = number ? UDI_ATTR32_GET((udi_ubit8_t *)p->attr) : 0;
	udi_ubit8_t i;

	switch (p->attr_no) {
	case 0:
		for (i = 0; type == UDI_ATTR_STRING && i < NELEM(kinds); i++)
			if (udi_strcmp((char *)p->attr, kinds[i]->compatible) == 0)
				p->kind = kinds[i];
		if (p->kind == NULL)
			problem = "unknown device";
		break;
	case 1:
		p->clock = value;
		break;
	case 2:
		p->n_reg = value;
		break;
	case 3:
		p->n_irq = value;
		break;
	default:
		problem = p->kind->attr_got(p, type, len);
		break;
	}
	if (problem != NULL) {
		bind_done(p, problem, UDI_STAT_CANNOT_BIND);
		return;
	}
	p->attr_no++;
	next_attr(p);
}

static void
next_attr(periph_t *p)
{
	const char *problem;

	if (p->attr_no < N_COMMON)
		udi_strcpy(p->attr_name, common_attrs[p->attr_no]);
	else if (p->kind->attr_next == NULL || !p->kind->attr_next(p)) {
		problem = p->kind->configured(p);
		if (problem != NULL)
			bind_done(p, problem, UDI_STAT_CANNOT_BIND);
		else
			udi_pio_map(regs_mapped, UDI_GCB(p->bus_cb), 0, 0, p->kind->size,
				    p->kind->regs, p->kind->n_regs,
				    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	udi_instance_attr_get(got_attr, UDI_GCB(p->bus_cb), p->attr_name, 0, p->attr,
			      sizeof p->attr);
}

static void
got_timer_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	periph_t *p = gcb->context;

	new_cb->context = p;
	p->timer_cb = new_cb;
	next_attr(p);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	periph_t *p = gcb->context;

	p->mem = mem;
	udi_cb_alloc(got_timer_cb, gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	periph_t *p = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(p, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);		/* no DMA */
	p->bus_cb = cb;
	udi_mem_alloc(got_mem, UDI_GCB(cb), MEM_SIZE, UDI_MEM_MOVABLE);
}

/* ---- unbind ------------------------------------------------------------------------------ */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	periph_t *p = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = p->unbind;
	int i;

	udi_pio_unmap(p->regs);
	udi_pio_unmap(p->intr_regs);
	for (i = 0; i < MAX_EXTRA; i++)
		udi_pio_unmap(p->extra[i]);
	if (p->have_path)
		udi_buf_path_free(p->path);
	if (p->timer_cb != NULL)
		udi_cb_free(p->timer_cb);
	if (p->mem != NULL)
		udi_mem_free(p->mem);
	udi_cb_free(UDI_GCB(cb));
	p->bus_cb = NULL;
	p->unbind = NULL;
	udi_debug_printf("udi_stm32_periph: unbound after %u interrupts\n",
			 (unsigned)p->intr_count);
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	periph_t *p = gcb->context;
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = p;
	d->interrupt_idx = (udi_index_t)(p->first_intr + p->n_attached - 1);
	udi_intr_detach_req(d);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	periph_t *p = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	/* The environment closes only bind channels by itself. */
	udi_channel_close(p->intr_channel[--p->n_attached]);
	teardown(p);
}

static void
teardown(periph_t *p)
{
	if (p->n_attached != 0)
		udi_cb_alloc(got_detach_cb, UDI_GCB(p->bus_cb), CB_INTR_DETACH,
			     UDI_GCB(p->bus_cb)->channel);
	else
		udi_bus_unbind_req(p->bus_cb);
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
	periph_t *p = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	udi_ubit32_t n = 0;
	char number[12];

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		break;
	case UDI_ENUMERATE_NEXT:
		n = cb->child_ID + 1;
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!p->g.open || n >= p->g.n) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	udi_snprintf(number, sizeof number, "%u", (unsigned)n);
	a = gio_children_string(a, "gio_type", p->kind->gio_type);
	a = gio_children_string(a, "address_locator", number);
	if (p->kind->describe != NULL)
		a = p->kind->describe(p, n, a);
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = n;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	periph_t *p = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || p->bus_cb == NULL || p->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The children were unbound before, so nothing is under way. */
	p->unbind = cb;
	p->g.open = FALSE;
	if (p->phase == RUNNING) {
		p->phase = STOPPING;
		periph_io(p, p->regs, L_QUIET);
	} else
		teardown(p);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables -------------------------------------------------------------------------- */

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
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	gio_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	/* gio_type, address_locator, spi_cs, compatible */
	&mgmt_ops, op_flags, 0, 4, sizeof (periph_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (gio_child_chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, INTR_SCRATCH, 0, NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 0,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
