/* SPDX-License-Identifier: BSD-2-Clause */
#include "adapter.h"

#define B2 UDI_PIO_2BYTE
#define B4 UDI_PIO_4BYTE
enum { STATUS_READ = 1, DATA_READ, WRITE, DELAY, GPIO, MAPPING };
#define REQUEST 0x100
/* Only WRITE consumes scratch, offset then value. A same-register
 * read drains each posted write before any following operation. */
static udi_pio_trans_t program[] = {
	{ UDI_PIO_LABEL, 0, STATUS_READ },
	{ UDI_PIO_IN + UDI_PIO_R0, B4, 0x28 },
	{ UDI_PIO_END, B2, UDI_PIO_R0 },
	{ UDI_PIO_LABEL, 0, DATA_READ },
	{ UDI_PIO_IN + UDI_PIO_R0, B4, 0x24 },
	{ UDI_PIO_END, B2, UDI_PIO_R0 },
	{ UDI_PIO_LABEL, 0, WRITE },
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, B2, 0 },
	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + UDI_PIO_R0, B4, UDI_PIO_R1 },
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, B2, 4 },
	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + UDI_PIO_R0, B4, UDI_PIO_R2 },
	{ UDI_PIO_OUT_IND + UDI_PIO_R2, B4, UDI_PIO_R1 },
	{ UDI_PIO_IN_IND + UDI_PIO_R2, B4, UDI_PIO_R1 },
	{ UDI_PIO_END_IMM, B2, 0 },
	{ UDI_PIO_LABEL, 0, DELAY },
	{ UDI_PIO_DELAY, 0, 33 },
	{ UDI_PIO_END_IMM, B2, 0 }
};

unsigned nvec_kinds(const struct nvec_adapter *a)
{
	return UDI_X_INPUT_KIND_KEYBOARD |
#ifdef NVEC_TOUCH
	       (a->core.pointer_enabled ? UDI_X_INPUT_KIND_TOUCH | UDI_X_INPUT_KIND_ABSOLUTE : 0) |
#elif defined(NVEC_ELAN)
	       (a->core.pointer_enabled ? UDI_X_INPUT_KIND_WHEEL : 0) |
#endif
	       (a->core.lid_enabled ? UDI_X_INPUT_KIND_SWITCH : 0) |
	       (a->core.pointer_enabled ? UDI_X_INPUT_KIND_POINTER : 0);
}

static void event(udi_x_input_event_t *e, unsigned page, unsigned code, int v)
{
	e->page = page;
	e->usage = code;
	e->slot = e->reserved[0] = e->reserved[1] = 0;
	e->flags = page == 1 ? UDI_X_INPUT_REL : 0;
	e->value = v;
}

#ifdef NVEC_TOUCH
static void digit(udi_x_input_event_t *e, unsigned slot, unsigned page, unsigned id, int value)
{
	event(e, page, id, value);
	e->slot = slot;
	e->flags = page == 1 ? UDI_X_INPUT_ABS : 0;
}

static unsigned touch_frame(struct nvec_adapter *a, udi_x_input_event_t *ev)
{
	struct nvec *n = &a->core;
	unsigned i, used = 0, count = n->fingers == 3 ? 1 : n->fingers;
	/* Version 3 gives ordered coordinates but no persistent IDs. Start
	 * a fresh set when the number of reported points changes. */
	if (a->contacts != count || a->dropped) {
		for (i = 0; i < a->contacts; ++i) {
			digit(&ev[used++], i, 13, 0x42, 0);
			digit(&ev[used++], i, 13, 0x51, -1);
		}
		a->contacts = 0;
	}
	for (i = 0; i < count; ++i) {
		if (!a->contacts) {
			a->serial = (a->serial + 1) & 65535;
			a->tracking[i] = a->serial;
			digit(&ev[used++], i, 13, 0x51, a->tracking[i]);
			digit(&ev[used++], i, 13, 0x42, 1);
		}
		digit(&ev[used++], i, 1, 0x30, n->point_x[i] * 32767u / n->xmax);
		digit(&ev[used++], i, 1, 0x31, (n->ymax - n->point_y[i]) * 32767u / n->ymax);
	}
	a->contacts = count;
	a->dirty = 0;
	return used;
}
#endif

/* Track the last delivered bitmap separately so a slow client can
 * recover after exhausting its credits. Reserve the last CB for GONE. */
static void flush(struct nvec_adapter *a)
{
	while (a->bound && !a->unbind && !a->gone && a->available > 1) {
		udi_x_input_event_cb_t *cb = a->pool[a->available - 1];
		unsigned key, count = 0;
		unsigned down, b;
#ifdef NVEC_TOUCH
		if (a->dirty || (a->dropped && a->contacts))
			count = touch_frame(a, cb->ev);
#endif
		if (a->core.lid_known && (!a->lid_seen || a->closed != a->core.closed)) {
			a->closed = a->core.closed;
			a->lid_seen = 1;
			event(&cb->ev[count++], 0xff4b, 1, a->closed);
		}
		for (down = 0; down < 2; ++down) {
			for (b = 0; b < 3 && count < UDI_X_INPUT_MAX_EVENTS; b++) {
				unsigned m = 1u << b;
				if (((a->buttons ^ a->core.buttons) & m) &&
				    !!(a->core.buttons & m) == down) {
					event(&cb->ev[count++], 9, b + 1, down);
					a->buttons ^= m;
				}
			}
			for (key = 1; key < 256 && count < UDI_X_INPUT_MAX_EVENTS; key++) {
				unsigned i = key / 8, m = 1u << (key % 8);
				if (((a->seen[i] ^ a->core.held[i]) & m) &&
				    !!(a->core.held[i] & m) == down) {
					event(&cb->ev[count++], 7, key, down);
					a->seen[i] ^= m;
				}
			}
		}
		if (a->dx && count < UDI_X_INPUT_MAX_EVENTS) {
			event(&cb->ev[count++], 1, 0x30, a->dx);
			a->dx = 0;
		}
		if (a->dy && count < UDI_X_INPUT_MAX_EVENTS) {
			event(&cb->ev[count++], 1, 0x31, a->dy);
			a->dy = 0;
		}
		if (a->wheel && count < UDI_X_INPUT_MAX_EVENTS) {
			event(&cb->ev[count++], 1, 0x38, a->wheel);
			a->wheel = 0;
		}
		if (!count && !a->dropped)
			return;
		--a->available;
		cb->count = count;
		cb->flags = a->dropped ? UDI_X_INPUT_DROPPED : 0;
		a->dropped = 0;
		cb->frame_seq = a->seq++;
		cb->ev_time.sec = cb->ev_time.nsec = 0;
		udi_x_input_event_ind(cb);
	}
}

static void key_change(void *arg, unsigned key, int down)
{
	struct nvec_adapter *a = arg;
	(void)key;
	(void)down;
	if (a->bound && !a->stopping) {
		if (a->available <= 1)
			a->dropped = 1;
		flush(a);
	}
}

static void lid_change(void *arg, int closed)
{
	key_change(arg, 0, closed);
}

#ifndef NVEC_TOUCH
static int accumulate(int value, int delta)
{
	if (delta > 0 && value > 2147483647 - delta)
		return 2147483647;
	if (delta < 0 && value < -2147483647 - delta)
		return -2147483647;
	return value + delta;
}
#endif

static void movement(void *arg, unsigned buttons, int dx, int dy)
{
	struct nvec_adapter *a = arg;
	if (a->bound && !a->stopping) {
#ifdef NVEC_TOUCH
		(void)dx;
		(void)dy;
		a->dirty = 1;
#else
		a->dx = accumulate(a->dx, dx);
		a->dy = accumulate(a->dy, dy);
#ifdef NVEC_ELAN
		a->wheel = accumulate(a->wheel, a->core.wheel);
#endif
#endif
		key_change(arg, buttons, 0);
	}
}

static void gone(struct nvec_adapter *a)
{
	if (a->bound && !a->unbind && !a->gone) {
		udi_x_input_event_cb_t *cb = a->pool[--a->available];
		a->gone = 1;
		cb->flags = UDI_X_INPUT_GONE;
		cb->count = 0;
		cb->frame_seq = a->seq++;
		cb->ev_time.sec = cb->ev_time.nsec = 0;
		udi_x_input_event_ind(cb);
	}
}

static struct nvec_adapter *child(udi_cb_t *gcb)
{
	return ((struct nvec_channel *)gcb->context)->adapter;
}

static void allocated(udi_cb_t *gcb, udi_cb_t *ev)
{
	struct nvec_adapter *a = child(gcb);
	udi_x_input_bind_cb_t *b = UDI_MCB(gcb, udi_x_input_bind_cb_t);
	if (ev) {
		ev->context = gcb->context;
		a->pool[a->available++] = UDI_MCB(ev, udi_x_input_event_cb_t);
	}
	if (!a->ready) {
		a->binding = 0;
		while (a->available)
			udi_cb_free(UDI_GCB(a->pool[--a->available]));
		udi_x_input_bind_ack(b, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (a->available < NVEC_EVENTS) {
		udi_cb_alloc(allocated, gcb, a->event_idx, gcb->channel);
		return;
	}
	b->meta_version = UDI_X_INPUT_VERSION;
	b->max_req = 1;
	b->instance_flags = 0;
	b->n_ind = NVEC_EVENTS;
	b->kinds = nvec_kinds(a);
	b->n_buttons = a->core.pointer_enabled ? 3 : 0;
#ifdef NVEC_ELAN
	if (b->n_buttons)
		b->n_buttons = 2;
#endif
	b->leds = UDI_X_INPUT_LED_CAPS_LOCK;
	b->max_contacts = 0;
	b->vendor_id = b->product_id = b->version = b->props = b->n_desc = 0;
#ifdef NVEC_TOUCH
	a->dirty = a->core.fingers != 0;
	a->contacts = 0;
	if (a->core.pointer_enabled) {
		b->max_contacts = 2;
		b->props = UDI_X_INPUT_PROP_POINTER;
	}
#endif
	b->bus_type = UDI_X_INPUT_BUS_I2C;
	a->binding = 0;
	a->bound = 1;
	a->buttons = a->lid_seen = 0;
	a->dx = a->dy = a->wheel = 0;
	a->seq = a->dropped = a->gone = 0;
	udi_memset(a->seen, 0, sizeof a->seen);
	udi_x_input_bind_ack(b, UDI_OK);
	flush(a);
}

static void bind_input(udi_x_input_bind_cb_t *cb)
{
	struct nvec_adapter *a = child(UDI_GCB(cb));
	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
	} else if (!a->ready || a->binding || a->bound)
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
	else {
		a->binding = 1;
		allocated(UDI_GCB(cb), NULL);
	}
}

static void drain(struct nvec_adapter *a)
{
	if (a->unbind && !a->control && a->available == NVEC_EVENTS) {
		udi_x_input_bind_cb_t *cb = a->unbind;
		a->unbind = NULL;
		a->bound = 0;
		while (a->available)
			udi_cb_free(UDI_GCB(a->pool[--a->available]));
		udi_x_input_unbind_ack(cb);
	}
}

static void unbind_input(udi_x_input_bind_cb_t *cb)
{
	struct nvec_adapter *a = child(UDI_GCB(cb));
	if (!a->bound || a->unbind) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	a->unbind = cb;
	drain(a);
}

static void returned(udi_x_input_event_cb_t *cb)
{
	struct nvec_adapter *a = child(UDI_GCB(cb));
	a->pool[a->available++] = cb;
	if (a->unbind)
		drain(a);
	else
		flush(a);
}

static void ctrl(udi_x_input_ctrl_cb_t *cb)
{
	struct nvec_adapter *a = child(UDI_GCB(cb));
	if (a->gone || !a->ready || a->led_failed)
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_RESPONDING);
	else if (!a->bound || a->unbind)
		udi_x_input_ctrl_ack(cb, UDI_STAT_INVALID_STATE);
	else if (cb->op != UDI_X_INPUT_CTRL_SET_LEDS ||
	         (cb->arg & ~UDI_X_INPUT_LED_CAPS_LOCK))
		udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
	else if (a->control || a->oem_done)
		udi_x_input_ctrl_ack(cb, UDI_STAT_BUSY);
	else {
		a->control = cb;
		a->core.led_cmd[0] = 3;
		a->core.led_cmd[1] = 5;
		a->core.led_cmd[2] = 0xed;
		a->core.led_cmd[3] = !!cb->arg;
		a->core.led = LED_QUEUED;
		nvec_irq(a);
	}
}

static void control_done(struct nvec_adapter *a, udi_status_t st)
{
	udi_x_input_ctrl_cb_t *cb = a->control;
	a->control = NULL;
	a->core.led = LED_IDLE;
	if (a->oem_done) {
		void (*done)(struct nvec_adapter *, udi_status_t) = a->oem_done;
		a->oem_done = NULL;
		done(a, st);
		return;
	}
	/* No transaction IDs on the wire. Never credit a late response to
	 * a new LED operation after a timeout. */
	if (st == UDI_STAT_TIMEOUT)
		a->led_failed = 1;
	udi_x_input_ctrl_ack(cb, st);
	drain(a);
}

static void channel(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

udi_x_input_provider_ops_t nvec_input_ops = {
	channel, bind_input, unbind_input, ctrl, returned
};

/* Each core step consumes one status sample and optional received byte.
 * Queue its side effects in order, and finish them before sampling again.
 * The largest batch is a recovery (idle, six registers, request). */
static unsigned long sample(void *arg, unsigned offset)
{
	struct nvec_adapter *a = arg;
	return offset == 0x28 ? a->status : a->data;
}

static void enqueue(void *arg, unsigned offset, unsigned value)
{
	struct nvec_adapter *a = arg;
	if (a->tail >= sizeof a->actions / sizeof a->actions[0]) {
		a->error = UDI_STAT_HW_PROBLEM;
		return;
	}
	a->actions[a->tail].offset = offset;
	a->actions[a->tail++].value = value;
}

static void request(void *arg, int on)
{
	enqueue(arg, REQUEST, on);
}

static const struct nvec_io io = {sample, enqueue, request, key_change, lid_change, movement};

static void next(struct nvec_adapter *);
static void complete(udi_cb_t *, udi_buf_t *, udi_status_t, udi_ubit16_t);

static void issue(struct nvec_adapter *a, unsigned op)
{
	a->op = op;
	udi_pio_trans(complete, a->work, a->map, op, NULL, NULL);
}

static void tick(void *arg, udi_ubit32_t missed)
{
	(void)missed;
	nvec_irq(arg);
}

static void next(struct nvec_adapter *a)
{
	if ((a->stopping || a->error != UDI_OK) && a->stopping != 2) {
		a->stopping = 2;
		a->ready = 0;
		if (a->ticking) {
			udi_timer_cancel(a->timer);
			a->ticking = 0;
		}
		if (a->control || a->oem_done)
			control_done(a, UDI_STAT_TERMINATED);
		gone(a);
		a->head = a->tail = 0;
		if (a->map != UDI_NULL_PIO_HANDLE)
			nvec_stop(&a->core);
	}
	if (a->head < a->tail) {
		unsigned i = a->head++;
		udi_ubit8_t *scratch = a->work->scratch;
		if (a->actions[i].offset == REQUEST) {
			a->op = GPIO;
			a->owner->request(a, a->actions[i].value);
			return;
		}
		UDI_ATTR32_SET(scratch, a->actions[i].offset);
		UDI_ATTR32_SET(scratch + 4, a->actions[i].value);
		issue(a, WRITE);
		return;
	}
	a->head = a->tail = 0;
	if (a->stopping) {
		if (a->map != UDI_NULL_PIO_HANDLE)
			udi_pio_unmap(a->map);
		a->map = UDI_NULL_PIO_HANDLE;
		a->busy = 0;
		a->owner->stopped(a, a->error);
		return;
	}
	if (!a->ticking) {
		udi_time_t interval;
		interval.seconds = 0;
		interval.nanoseconds = 1000000;
		a->ticking = 1;
		udi_timer_start_repeating(tick, a->timer, interval);
	}
	if (a->pending) {
		a->pending = 0;
		issue(a, STATUS_READ);
	} else
		a->busy = 0;
}

void nvec_gpio_done(struct nvec_adapter *a, udi_status_t status)
{
	if (a->op != GPIO)
		return;
	a->op = 0;
	if (status != UDI_OK)
		a->error = status;
	next(a);
}

static void complete(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status,
                     udi_ubit16_t result)
{
	struct nvec_adapter *a = gcb->context;
	enum nvec_result r;
	(void)buf;
	if (status != UDI_OK)
		a->error = status;
	if (a->error != UDI_OK || a->stopping || a->op == WRITE) {
		next(a);
		return;
	}
	if (a->op == STATUS_READ) {
		a->status = result & 0x1e;
		if ((a->status & 0x0a) == 0x08) {
			issue(a, DATA_READ);
			return;
		}
	} else if (a->op == DATA_READ)
		a->data = result & 255;
	/* Some environments ignore PIO_DELAY. Never infer elapsed time
	 * from completion or spin retrying an unsupported operation. */
	r = nvec_service(&a->core, a->owner->now_us(a));
	if ((a->control || a->oem_done) && a->core.led >= LED_OK)
		control_done(a, a->core.led == LED_OK ? UDI_OK :
		             a->core.led == LED_TIMEOUT ? UDI_STAT_TIMEOUT : UDI_STAT_HW_PROBLEM);
	if (r == NVEC_DELAY) {
		if (a->op == DELAY) {
			a->error = UDI_STAT_NOT_SUPPORTED;
			next(a);
			return;
		}
		issue(a, DELAY);
		return;
	}
	if (r == NVEC_RESET)
		a->error = UDI_STAT_HW_PROBLEM;
	if (r == NVEC_READY) {
		a->ready = 1;
		a->owner->ready(a);
	}
	next(a);
}

static void mapped(udi_cb_t *gcb, udi_pio_handle_t map)
{
	struct nvec_adapter *a = gcb->context;
	a->map = map;
	if (map == UDI_NULL_PIO_HANDLE)
		a->error = UDI_STAT_CANNOT_BIND;
	else
		nvec_start(&a->core, &io, a, a->owner->now_us(a));
	next(a);
}

void nvec_open(struct nvec_adapter *a, const struct nvec_owner *owner,
               udi_cb_t *work, udi_cb_t *timer, udi_index_t event_idx)
{
	udi_init_context_t init = a->init;
	udi_memset(a, 0, sizeof *a);
	a->init = init;
	a->work = work;
	a->timer = timer;
	work->context = timer->context = a;
	a->owner = owner;
	a->event_idx = event_idx;
	a->busy = 1;
	a->op = MAPPING;
	udi_pio_map(mapped, work, 0, 0, 0x100, program,
	            sizeof program / sizeof program[0],
	            UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

void nvec_irq(struct nvec_adapter *a)
{
	if (a->stopping)
		return;
	if (a->busy) {
		a->pending = 1;
		return;
	}
	a->busy = 1;
	issue(a, STATUS_READ);
}

void nvec_close(struct nvec_adapter *a)
{
	if (a->stopping)
		return;
	a->stopping = 1;
	a->ready = 0;
	if (!a->busy) {
		a->busy = 1;
		next(a);
	}
}
