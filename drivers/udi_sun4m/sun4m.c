/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI driver for the system devices of Sun's sun4m workstations. This file has
 * what they share, from the platform bus to the udi_gio child. See sun4m.h.
 */
#include "sun4m.h"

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

/* The bridge takes the interrupt as overrun when it uses the last free one, and
 * tells nobody, so there are more than are ever in use. */
#define INTR_CBS	4
#define INTR_PEND	2

static const sun4m_kind_t *const kinds[] = {
	&sun4m_iommu, &sun4m_counter, &sun4m_power, &sun4m_auxio, &sun4m_apc,
	&sun4m_eccmemctl
};

typedef struct {
	sun4m_t		*s;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

static void next(sun4m_t *s);
static void detach_next(sun4m_t *s);

/* ---- for the kinds ---------------------------------------------------------- */

void
sun4m_put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

udi_ubit32_t
sun4m_get32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
		(udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

udi_size_t
sun4m_length(sun4m_t *s)
{
	return s->req->data_buf != NULL ? s->req->data_buf->buf_size : 0;
}

static void
pio_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	sun4m_t *s = sun4m_of(gcb);

	(void)buf;
	s->ok = st == UDI_OK && result == 0;
	s->then(s);
}

void
sun4m_pio(sun4m_t *s, udi_ubit8_t set, udi_index_t label, sun4m_fn_t *then)
{
	s->then = then;
	udi_pio_trans(pio_done, sun4m_gcb(s), s->regs[set], label, NULL, NULL);
}

static void
waited(udi_cb_t *gcb)
{
	sun4m_t *s = sun4m_of(gcb);

	s->waiting = FALSE;
	s->then(s);
}

/* Only a request may wait. An unbind ends it. */
void
sun4m_wait(sun4m_t *s, udi_ubit32_t seconds, sun4m_fn_t *then)
{
	udi_time_t t;

	if (!s->client) {	/* it went during the register access */
		sun4m_answer(s, UDI_STAT_TERMINATED);
		return;
	}
	t.seconds = seconds;
	t.nanoseconds = 0;
	s->then = then;
	s->waiting = TRUE;
	udi_timer_start(waited, sun4m_gcb(s), t);
}

void
sun4m_answer(sun4m_t *s, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = s->req;

	s->req = NULL;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	s->busy = FALSE;
	next(s);
}

static void
replied(udi_cb_t *gcb, udi_buf_t *buf)
{
	sun4m_t *s = sun4m_of(gcb);

	s->req->data_buf = buf;
	sun4m_answer(s, UDI_OK);
}

void
sun4m_reply(sun4m_t *s, udi_size_t size)
{
	udi_buf_t *buf = s->req->data_buf;

	udi_buf_write(replied, sun4m_gcb(s), s->reply, size, buf, 0,
		      buf != NULL ? buf->buf_size : 0, UDI_NULL_BUF_PATH);
}

void
sun4m_done(sun4m_t *s)
{
	s->done(s);
}

static void
bind_done(sun4m_t *s, udi_status_t st)
{
	udi_channel_event_cb_t *cb = s->bound_cb;

	s->busy = FALSE;
	s->running = st == UDI_OK;
	s->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

/* The management agent then unbinds, which frees the rest. */
void
sun4m_refuse(sun4m_t *s, const char *why, udi_status_t st)
{
	udi_debug_printf("udi_sun4m: %s: bind failed: %s\n",
			 s->kind != NULL ? s->kind->name : "?", why);
	bind_done(s, st);
}

/* ---- events ------------------------------------------------------------------- */

static void
send_event(sun4m_t *s)
{
	udi_gio_event_cb_t *cb = s->event_cb;
	udi_ubit8_t code = 0;

	/* A client that waits for its bind_ack is not ready for events. */
	if (cb == NULL || s->events_due == 0 || !s->client || s->client_cb != NULL)
		return;
	while (!(s->events_due >> code & 1))
		code++;
	s->events_due &= ~(1UL << code);
	s->event_cb = NULL;
	cb->event_code = code;
	udi_gio_event_ind(cb);
}

void
sun4m_event(sun4m_t *s, udi_ubit8_t code)
{
	if (!s->client)
		return;
	s->events_due |= 1UL << code;
	send_event(s);
}

static void
gio_event_res(udi_gio_event_cb_t *cb)
{
	sun4m_t *s = ((chan_t *)UDI_GCB(cb)->context)->s;

	s->event_cb = cb;
	send_event(s);
	next(s);
}

/* ---- interrupts ----------------------------------------------------------------- */

static void
intr_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
rearmed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	(void)st;
	(void)result;
	udi_intr_event_rdy(UDI_MCB(gcb, udi_intr_event_cb_t));
}

static void
intr_event_ind(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	struct sun4m_intr *intr = UDI_GCB(cb)->context;
	sun4m_t *s = intr->s;

	(void)flags;
	s->kind->intr(s, (udi_ubit8_t)(intr - s->intr), UDI_GCB(cb)->scratch);
	if (s->kind->rearm != 0)
		udi_pio_trans(rearmed, UDI_GCB(cb), s->regs[0], s->kind->rearm, NULL,
			      NULL);
	else
		udi_intr_event_rdy(cb);
}

/* ---- one thing at a time ------------------------------------------------------- */

void
sun4m_chore(sun4m_t *s)
{
	s->chore_due = TRUE;
	next(s);
}

static void
chore_done(sun4m_t *s)
{
	s->busy = FALSE;
	next(s);
}

static void
client_gone(sun4m_t *s)
{
	udi_gio_bind_cb_t *cb = s->client_cb;

	s->client_cb = NULL;
	s->busy = FALSE;
	udi_gio_unbind_ack(cb);
}

static void
client_ready(sun4m_t *s)
{
	udi_gio_bind_cb_t *cb = s->client_cb;

	s->client_cb = NULL;
	s->busy = FALSE;
	udi_gio_bind_ack(cb, s->size, 0, UDI_OK);
	send_event(s);
	next(s);
}

static void
client_changed(sun4m_t *s, sun4m_fn_t *done)
{
	s->busy = TRUE;
	s->done = done;
	if (s->kind->client != NULL)
		s->kind->client(s);
	else
		done(s);
}

/* Start whatever is due. FALSE if there is nothing. */
static udi_boolean_t
start_next(sun4m_t *s)
{
	udi_gio_xfer_cb_t *cb = s->first;

	if (s->unbind != NULL) {	/* the client is gone */
		s->busy = TRUE;
		s->i = 0;
		detach_next(s);
		return TRUE;
	}
	if (s->chore_due) {
		s->chore_due = FALSE;
		s->busy = TRUE;
		s->done = chore_done;
		s->kind->chore(s);
		return TRUE;
	}
	if (cb != NULL) {
		s->first = *(udi_gio_xfer_cb_t **)UDI_GCB(cb)->scratch;
		s->busy = TRUE;
		s->req = cb;
		if (s->client)
			s->kind->request(s);
		else
			sun4m_answer(s, UDI_STAT_TERMINATED);
		return TRUE;
	}
	if (s->client_cb != NULL && s->event_cb != NULL) {
		if (!s->client) {
			udi_cb_free(UDI_GCB(s->event_cb));
			s->event_cb = NULL;
		}
		client_changed(s, s->client ? client_ready : client_gone);
		return TRUE;
	}
	return FALSE;
}

/* Called whenever something has ended. What ends within start_next comes back
 * here, so this is a loop: the client decides how many requests wait. */
static void
next(sun4m_t *s)
{
	if (s->in_next)
		return;
	s->in_next = TRUE;
	while (!s->busy && start_next(s))
		;
	s->in_next = FALSE;
}

/* ---- udi_gio provider ------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_event_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sun4m_t *s = ((chan_t *)gcb->context)->s;

	new_cb->context = gcb->context;
	s->event_cb = UDI_MCB(new_cb, udi_gio_event_cb_t);
	s->client_cb = UDI_MCB(gcb, udi_gio_bind_cb_t);
	next(s);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	sun4m_t *s = ((chan_t *)UDI_GCB(cb)->context)->s;

	if (!s->running || s->client) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	s->client = TRUE;
	s->events_due = 0;
	udi_cb_alloc(got_event_cb, UDI_GCB(cb), CB_GIO_EVENT, UDI_GCB(cb)->channel);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	sun4m_t *s = ((chan_t *)UDI_GCB(cb)->context)->s;

	s->client = FALSE;
	s->events_due = 0;
	s->client_cb = cb;
	if (s->waiting) {
		s->waiting = FALSE;
		udi_timer_cancel(sun4m_gcb(s));
		sun4m_answer(s, UDI_STAT_TERMINATED);
		return;
	}
	next(s);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	sun4m_t *s = ((chan_t *)UDI_GCB(cb)->context)->s;

	*(udi_gio_xfer_cb_t **)UDI_GCB(cb)->scratch = NULL;
	if (s->first == NULL)
		s->first = cb;
	else
		*(udi_gio_xfer_cb_t **)UDI_GCB(s->last)->scratch = cb;
	s->last = cb;
	next(s);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	sun4m_t *s = UDI_GCB(cb)->context;
	udi_ubit8_t i;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	s->bound_cb = cb;
	s->busy = TRUE;
	for (i = 0; i < SUN4M_SETS; i++) {
		s->regs[i] = s->intr[i].regs = UDI_NULL_PIO_HANDLE;
		s->intr[i].channel = UDI_NULL_CHANNEL;
		s->intr[i].s = s;
	}
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
started(sun4m_t *s)
{
	udi_debug_printf("udi_sun4m: %s\n", s->kind->name);
	bind_done(s, UDI_OK);
}

static void attach_next(sun4m_t *s);

static void
got_intr_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sun4m_t *s = sun4m_of(gcb);
	struct sun4m_intr *intr = &s->intr[s->i];

	new_cb->context = intr;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++intr->n_cbs < INTR_CBS) {
		udi_cb_alloc(got_intr_cb, gcb, CB_INTR_EVENT, intr->channel);
		return;
	}
	s->i++;
	attach_next(s);
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	sun4m_t *s = sun4m_of(UDI_GCB(cb));
	struct sun4m_intr *intr = &s->intr[s->i];

	if (st != UDI_OK) {
		intr->regs = cb->preprocessing_handle;	/* still ours */
		udi_cb_free(UDI_GCB(cb));
		sun4m_refuse(s, "no interrupt", st);
		return;
	}
	udi_cb_free(UDI_GCB(cb));
	intr->attached = TRUE;
	udi_cb_alloc(got_intr_cb, sun4m_gcb(s), CB_INTR_EVENT, intr->channel);
}

static void
got_attach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sun4m_t *s = sun4m_of(gcb);
	udi_intr_attach_cb_t *a = UDI_MCB(new_cb, udi_intr_attach_cb_t);

	new_cb->context = s;
	a->interrupt_idx = s->i;
	a->min_event_pend = INTR_PEND;
	a->preprocessing_handle = s->intr[s->i].regs;
	s->intr[s->i].regs = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(a);
}

static void
got_intr_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	sun4m_t *s = sun4m_of(gcb);

	s->intr[s->i].channel = channel;
	udi_cb_alloc(got_attach_cb, gcb, CB_INTR_ATTACH, gcb->channel);
}

static void
intr_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	sun4m_t *s = sun4m_of(gcb);

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		sun4m_refuse(s, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	s->intr[s->i].regs = h;
	udi_channel_spawn(got_intr_channel, gcb, gcb->channel, s->i, OPS_INTR,
			  &s->intr[s->i]);
}

static void
attach_next(sun4m_t *s)
{
	if (s->i < s->n_intrs) {
		udi_pio_map(intr_mapped, sun4m_gcb(s), s->i, 0,
			    s->kind->set(s, s->i)->size, s->kind->intr_list,
			    s->kind->intr_length,
			    UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	s->done = started;
	s->started = TRUE;
	if (s->kind->start != NULL)
		s->kind->start(s);
	else
		started(s);
}

static void
got_nirq(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	sun4m_t *s = sun4m_of(gcb);
	udi_ubit32_t n = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(s->attr) : 0;

	(void)length;
	s->n_intrs = s->kind->interrupts != NULL ? s->kind->interrupts(s) : 0;
	if (n < s->n_intrs) {
		sun4m_refuse(s, "an interrupt is missing", UDI_STAT_CANNOT_BIND);
		return;
	}
	s->i = 0;
	attach_next(s);
}

static void
probed(sun4m_t *s)
{
	udi_instance_attr_get(got_nirq, sun4m_gcb(s), UDI_X_PLAT_A_NIRQ, 0, s->attr,
			      sizeof s->attr);
}

static void get_size(sun4m_t *s);

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	sun4m_t *s = sun4m_of(gcb);

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		sun4m_refuse(s, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	s->regs[s->n_mapped++] = h;
	get_size(s);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	sun4m_t *s = sun4m_of(gcb);
	const sun4m_set_t *set = s->kind->set(s, s->n_mapped);

	(void)length;
	if (type != UDI_ATTR_UBIT32 || UDI_ATTR32_GET(s->attr) < set->size) {
		sun4m_refuse(s, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(regs_mapped, gcb, s->n_mapped, 0, set->size, set->list,
		    set->length, UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
get_size(sun4m_t *s)
{
	if (s->n_mapped < s->n_sets) {
		udi_snprintf(s->attr_name, sizeof s->attr_name, UDI_X_PLAT_A_REG_SIZE,
			     (unsigned)s->n_mapped);
		udi_instance_attr_get(got_size, sun4m_gcb(s), s->attr_name, 0, s->attr,
				      sizeof s->attr);
		return;
	}
	s->done = probed;
	s->kind->probe(s);
}

static void
got_nreg(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	sun4m_t *s = sun4m_of(gcb);
	udi_ubit32_t n = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(s->attr) : 0;

	(void)length;
	if (n < s->kind->min_sets || n > SUN4M_SETS) {
		sun4m_refuse(s, "a wrong number of register sets", UDI_STAT_CANNOT_BIND);
		return;
	}
	/* The kind has no use for those from the first NULL on. */
	s->n_sets = (udi_ubit8_t)n;
	while (s->i < n && s->kind->set(s, s->i) != NULL)
		s->i++;
	s->n_sets = s->i;
	get_size(s);
}

static void
got_name(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	sun4m_t *s = sun4m_of(gcb);
	udi_ubit8_t i;

	(void)length;
	for (i = 0; type == UDI_ATTR_STRING && i < NELEM(kinds); i++)
		if (udi_strcmp((const char *)s->attr, kinds[i]->compatible) == 0)
			s->kind = kinds[i];
	if (s->kind == NULL) {
		sun4m_refuse(s, "an unknown device", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_nreg, gcb, UDI_X_PLAT_A_NREG, 0, s->attr,
			      sizeof s->attr);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	sun4m_t *s = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		sun4m_refuse(s, "no bus", st);
		return;
	}
	s->constraints = constraints;
	s->bus_cb = cb;
	udi_instance_attr_get(got_name, UDI_GCB(cb), UDI_X_PLAT_A_COMPATIBLE, 0,
			      s->attr, sizeof s->attr);
}

/* ---- unbind ---------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	sun4m_t *s = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = s->unbind;
	udi_ubit8_t i;

	for (i = 0; i < SUN4M_SETS; i++) {
		/* The environment closes only bind channels by itself. */
		if (s->intr[i].channel != UDI_NULL_CHANNEL)
			udi_channel_close(s->intr[i].channel);
		udi_pio_unmap(s->intr[i].regs);
		udi_pio_unmap(s->regs[i]);
	}
	udi_dma_constraints_free(s->constraints);
	udi_cb_free(UDI_GCB(cb));
	s->bus_cb = NULL;
	s->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

static void
finished(sun4m_t *s)
{
	udi_bus_unbind_req(s->bus_cb);
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	sun4m_t *s = UDI_GCB(cb)->context;

	udi_cb_free(UDI_GCB(cb));
	s->intr[s->i++].attached = FALSE;
	detach_next(s);
}

static void
got_detach_cb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	sun4m_t *s = sun4m_of(gcb);
	udi_intr_detach_cb_t *d = UDI_MCB(new_cb, udi_intr_detach_cb_t);

	new_cb->context = s;
	d->interrupt_idx = s->i;
	udi_intr_detach_req(d);
}

static void
detach_next(sun4m_t *s)
{
	while (s->i < SUN4M_SETS && !s->intr[s->i].attached)
		s->i++;
	if (s->i < SUN4M_SETS) {
		udi_cb_alloc(got_detach_cb, sun4m_gcb(s), CB_INTR_DETACH,
			     sun4m_gcb(s)->channel);
		return;
	}
	s->done = finished;
	if (s->kind != NULL && s->kind->finish != NULL)
		s->kind->finish(s);
	else
		finished(s);
}

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static udi_instance_attr_list_t *
set_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
	return a + 1;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	sun4m_t *s = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!s->running)
			break;
		a = set_string(a, "gio_type", s->kind->gio_type);
		(void)set_string(a, "address_locator", "0");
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
	sun4m_t *s = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || s->bus_cb == NULL || s->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	s->running = FALSE;
	s->unbind = cb;
	next(s);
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
static udi_intr_handler_ops_t intr_ops = {
	intr_channel_event_ind, intr_event_ind
};
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	gio_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (sun4m_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INTR, META_BUS, UDI_BUS_INTR_HANDLER_OPS_NUM, 0,
	  (udi_ops_vector_t *)&intr_ops, op_flags },
	{ 0 }
};
/* The second entry gives the clients' requests their scratch space: the queue. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, SUN4M_WORDS * 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, sizeof (udi_gio_xfer_cb_t *),
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ CB_GIO_EVENT, META_GIO, UDI_GIO_EVENT_CB_NUM, 0, 0, NULL },
	{ CB_INTR_ATTACH, META_BUS, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL },
	{ CB_INTR_EVENT, META_BUS, UDI_BUS_INTR_EVENT_CB_NUM, SUN4M_WORDS * 4, 0,
	  NULL },
	{ CB_INTR_DETACH, META_BUS, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
