/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_gpio_keys/gpio_keys.c -- keys and buttons on the pins of a GPIO
 * controller: a client of its driver (common/gpio/gpio_gio.h) and a udi_x_input
 * provider. See PROVENANCE.md. One region, strict C90.
 *
 * If the controller's driver can report edges (udi_pl061/pl061_gio.h), an edge
 * starts a timer, and the pins are read when the contacts have settled. If not,
 * the pins are read all the time. One request to the controller is under way at
 * a time.
 */

#define UDI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_INPUT_VERSION	0x091
#include <udi.h>
#include <udi_x_input.h>
#include "../common/gpio/gpio_gio.h"
#include "../udi_pl061/pl061_gio.h"

#define META_GIO	1
#define META_INPUT	2

#define OPS_GIO		1
#define OPS_INPUT	2

#define CB_GIO_BIND	1
#define CB_GIO_XFER	2
#define CB_EVENT	3
#define CB_TIMER	4

#define MAX_KEYS	16
#define N_EVENTS	4	/* event control blocks */
#define SETTLE_MS	5
#define POLL_MS		10

#define PAGE_KEYBOARD	0x07
#define PULL_LEAVE	0xFF	/* the resistor stays as it is */

typedef struct {
	udi_ubit32_t	pin;
	udi_ubit16_t	page, usage;	/* HID */
	udi_boolean_t	low;		/* pressed when the pin is low */
	udi_ubit8_t	pull;		/* GPIO_GIO_PULL_xxx or PULL_LEAVE */
	udi_boolean_t	down;		/* now */
	udi_boolean_t	seen;		/* what the client knows */
} key_t;

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* What is asked of the controller. The first four are done for each key. */
enum { S_FUNCTION, S_PULL, S_EDGES, S_NEXT, S_LEVELS };

enum { C_NONE, C_OPENING, C_BOUND, C_CLOSING };

typedef struct {
	udi_init_context_t init_context;

	/* parent */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_gio_bind_cb_t *bind;		/* NULL: not bound */
	udi_gio_xfer_cb_t *xfer;		/* NULL: the controller has it */
	udi_cb_t	*timer_gcb;
	udi_buf_path_t	path;
	udi_boolean_t	have_path;
	udi_ubit32_t	pins;
	char		text[UDI_MAX_ATTR_SIZE];
	char		name[UDI_MAX_ATTR_NAMELEN];

	key_t		key[MAX_KEYS];
	udi_ubit8_t	n;
	udi_ubit8_t	kinds;

	/* the request under way, or what is next */
	int		step;
	udi_ubit8_t	at;			/* the key */
	udi_boolean_t	busy;			/* setting up or reading */
	udi_boolean_t	ready;			/* the bind has succeeded */
	udi_boolean_t	running;		/* the pins are set up */
	udi_boolean_t	setting;		/* what runs began with that */
	udi_boolean_t	edges;			/* they are reported */
	udi_boolean_t	due;			/* read again */
	udi_boolean_t	timer_on;
	udi_boolean_t	failed;			/* said so already */
	udi_ubit8_t	word[4];

	/* the client */
	int		child;
	udi_x_input_bind_cb_t *child_cb;	/* bind or unbind to answer */
	udi_x_input_event_cb_t *ev_free[N_EVENTS];
	udi_ubit8_t	n_ev, n_ev_free;
	udi_ubit16_t	frame_seq;
	udi_ubit8_t	flags;			/* for the next batch */

	udi_boolean_t	suspended;
	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void work(rdata_t *rd);

/* ---- the description ------------------------------------------------------------ */

/* A hexadecimal number of up to four digits, and what comes after it */
static const char *
number(const char *p, udi_ubit32_t *value)
{
	udi_ubit32_t digits, digit;

	*value = 0;
	for (digits = 0; digits < 5; digits++, p++) {
		if (*p >= '0' && *p <= '9')
			digit = (udi_ubit32_t)(*p - '0');
		else if (*p >= 'a' && *p <= 'f')
			digit = (udi_ubit32_t)(*p - 'a') + 10;
		else
			break;
		*value = *value << 4 | digit;
	}
	return digits == 0 || digits == 5 ? NULL : p;
}

/* Take a word that begins with a comma. */
static udi_boolean_t
option(const char **p, const char *word)
{
	udi_size_t n = udi_strlen(word);

	if (udi_strncmp(*p, word, n) != 0 || ((*p)[n] != '\0' && (*p)[n] != ','))
		return FALSE;
	*p += n;
	return TRUE;
}

/* "<pin>,<page>,<usage>" and then ",low", ",up", ",down" */
static udi_boolean_t
parse(const char *p, key_t *k)
{
	udi_ubit32_t v[3];
	int i;

	for (i = 0; i < 3; i++) {
		if (i != 0 && *p++ != ',')
			return FALSE;
		p = number(p, &v[i]);
		if (p == NULL)
			return FALSE;
	}
	k->pin = v[0];
	k->page = (udi_ubit16_t)v[1];
	k->usage = (udi_ubit16_t)v[2];
	k->low = FALSE;
	k->pull = PULL_LEAVE;
	k->down = k->seen = FALSE;
	while (*p != '\0') {
		if (option(&p, ",low"))
			k->low = TRUE;
		else if (option(&p, ",up"))
			k->pull = GPIO_GIO_PULL_UP;
		else if (option(&p, ",down"))
			k->pull = GPIO_GIO_PULL_DOWN;
		else
			return FALSE;
	}
	return k->page != 0 && k->usage != 0;
}

/* ---- reports ---------------------------------------------------------------------- */

static udi_boolean_t
changed(const rdata_t *rd)
{
	udi_ubit8_t i;

	for (i = 0; i < rd->n; i++)
		if (rd->key[i].down != rd->key[i].seen)
			return TRUE;
	return FALSE;
}

/* Send one frame with what the client does not know yet, if anything. */
static void
report(rdata_t *rd)
{
	udi_x_input_event_cb_t *cb;
	udi_x_input_event_t *e;
	udi_ubit8_t i, down;
	key_t *k;

	if (rd->child != C_BOUND || rd->n_ev_free == 0 ||
	    (!changed(rd) && rd->flags == 0))
		return;
	cb = rd->ev_free[--rd->n_ev_free];
	cb->count = 0;
	for (down = 0; down < 2; down++)	/* releases come first */
		for (i = 0; i < rd->n; i++) {
			k = &rd->key[i];
			if (k->down == k->seen || k->down != down)
				continue;
			e = &cb->ev[cb->count++];
			e->page = k->page;
			e->usage = k->usage;
			e->flags = e->slot = 0;
			e->reserved[0] = e->reserved[1] = 0;
			e->value = down;
			k->seen = k->down;
		}
	cb->flags = rd->flags;
	rd->flags = 0;
	cb->frame_seq = rd->frame_seq++;
	cb->ev_time.sec = cb->ev_time.nsec = 0;	/* there is no clock yet */
	udi_x_input_event_ind(cb);
}

/* The client starts from nothing. */
static void
forget(rdata_t *rd)
{
	udi_ubit8_t i;

	for (i = 0; i < rd->n; i++)
		rd->key[i].seen = FALSE;
}

/* ---- the timer ---------------------------------------------------------------------- */

static void
timer_fired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->due = TRUE;
	work(rd);
}

static void
start_timer(rdata_t *rd, udi_ubit32_t ms)
{
	udi_time_t t;

	if (rd->timer_on)
		return;
	t.seconds = 0;
	t.nanoseconds = ms * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(timer_fired, rd->timer_gcb, t);
}

static void
stop_timer(rdata_t *rd)
{
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* ---- requests to the controller ------------------------------------------------------- */

static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
request(rdata_t *rd, udi_gio_op_t op, udi_ubit32_t lo, udi_ubit32_t hi, udi_buf_t *buf)
{
	udi_gio_xfer_cb_t *cb = rd->xfer;
	udi_gio_rw_params_t *params = cb->tr_params;

	rd->xfer = NULL;
	cb->op = op;
	params->offset_lo = lo;
	params->offset_hi = hi;
	cb->data_buf = buf;
	udi_gio_xfer_req(cb);
}

static void
ask_levels(udi_cb_t *gcb, udi_buf_t *buf)
{
	rdata_t *rd = gcb->context;

	request(rd, GPIO_GIO_OP_LEVELS, rd->key[rd->at].pin / 32, 0, buf);
}

/* An earlier key has the same bank: its levels are known. */
static udi_boolean_t
bank_read(const rdata_t *rd)
{
	udi_ubit8_t i;

	for (i = 0; i < rd->at; i++)
		if (rd->key[i].pin / 32 == rd->key[rd->at].pin / 32)
			return TRUE;
	return FALSE;
}

/* All that was asked is done. */
static void
finished(rdata_t *rd, udi_status_t st)
{
	rd->busy = FALSE;
	if (rd->bound_cb != NULL) {
		if (st != UDI_OK)
			udi_debug_printf("udi_gpio_keys: pin %u: status %x\n",
					 (unsigned)rd->key[rd->at % MAX_KEYS].pin, (unsigned)st);
		rd->running = rd->ready = st == UDI_OK;
		if (!rd->ready) {
			stop_timer(rd);
			bind_done(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		if (!rd->edges)
			start_timer(rd, POLL_MS);
		bind_done(rd, UDI_OK);
		work(rd);		/* a pin may have changed meanwhile */
		return;
	}
	if (st == UDI_OK) {
		if (rd->setting)	/* and no resume has come since */
			rd->running = TRUE;
		rd->failed = FALSE;
		report(rd);
	} else if (!rd->failed) {
		rd->failed = TRUE;
		udi_debug_printf("udi_gpio_keys: the pins cannot be read: status %x\n",
				 (unsigned)st);
	}
	if (rd->unbind == NULL && !rd->suspended && (!rd->edges || st != UDI_OK))
		start_timer(rd, POLL_MS);
	work(rd);
}

/* The next request of rd->step for rd->at. */
static void
advance(rdata_t *rd)
{
	const key_t *k = &rd->key[rd->at];

	if (rd->unbind != NULL || rd->suspended) {
		rd->busy = FALSE;
		work(rd);
		return;
	}
	switch (rd->step) {
	case S_FUNCTION:
		request(rd, GPIO_GIO_OP_SET_FUNCTION, k->pin, GPIO_GIO_INPUT, NULL);
		return;
	case S_PULL:
		if (k->pull != PULL_LEAVE) {
			request(rd, GPIO_GIO_OP_SET_PULL, k->pin, k->pull, NULL);
			return;
		}
		rd->step = S_EDGES;
		/* FALLTHROUGH */
	case S_EDGES:
		if (rd->edges) {
			request(rd, PL061_GIO_OP_SET_EDGES, k->pin,
				PL061_GIO_RISING | PL061_GIO_FALLING, NULL);
			return;
		}
		rd->step = S_NEXT;
		/* FALLTHROUGH */
	case S_NEXT:
		if (++rd->at < rd->n) {
			rd->step = S_FUNCTION;
			advance(rd);
			return;
		}
		rd->at = 0;
		rd->step = S_LEVELS;
		/* FALLTHROUGH */
	default:
		while (rd->at < rd->n && bank_read(rd))
			rd->at++;
		if (rd->at == rd->n)
			finished(rd, UDI_OK);
		else
			UDI_BUF_ALLOC(ask_levels, UDI_GCB(rd->xfer), rd->word, 4, rd->path);
		return;
	}
}

static void
set_levels(rdata_t *rd, udi_ubit32_t bank, udi_ubit32_t levels)
{
	udi_ubit8_t i;
	udi_boolean_t down;
	key_t *k;

	for (i = 0; i < rd->n; i++) {
		k = &rd->key[i];
		if (k->pin / 32 != bank)
			continue;
		down = (levels >> k->pin % 32 & 1) != k->low;
		/* The last change was never sent, and is now undone. */
		if (rd->child == C_BOUND && k->down != k->seen && down == k->seen)
			rd->flags |= UDI_X_INPUT_DROPPED;
		k->down = down;
	}
}

static void
ended(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_buf_t *buf = cb->data_buf;
	udi_ubit8_t b[4];

	cb->data_buf = NULL;
	rd->xfer = cb;
	if (rd->step == S_LEVELS && st == UDI_OK) {
		if (buf != NULL && buf->buf_size == 4) {
			udi_buf_read(buf, 0, 4, b);
			set_levels(rd, rd->key[rd->at].pin / 32,
				   b[0] | (udi_ubit32_t)b[1] << 8 |
				   (udi_ubit32_t)b[2] << 16 | (udi_ubit32_t)b[3] << 24);
		} else
			st = UDI_STAT_HW_PROBLEM;
	}
	if (buf != NULL)
		udi_buf_free(buf);
	if (rd->step == S_EDGES && st == UDI_STAT_NOT_SUPPORTED && rd->at == 0) {
		rd->edges = FALSE;		/* it is polled then */
		st = UDI_OK;
	}
	if (st != UDI_OK) {
		finished(rd, st);
		return;
	}
	if (rd->step == S_LEVELS)
		rd->at++;
	else
		rd->step++;
	advance(rd);
}

static void
xfer_ack(udi_gio_xfer_cb_t *cb)
{
	ended(cb, UDI_OK);
}

static void
xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	ended(cb, st);
}

static void
gio_event_ind(udi_gio_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if ((rd->ready || (rd->bound_cb != NULL && rd->timer_gcb != NULL)) &&
	    rd->unbind == NULL && !rd->suspended)
		start_timer(rd, SETTLE_MS);
	udi_gio_event_res(cb);
}

/* Set up the pins, or read them. */
static void
begin(rdata_t *rd, int step)
{
	rd->busy = TRUE;
	rd->setting = step == S_FUNCTION;
	rd->due = FALSE;
	rd->at = 0;
	rd->step = step;
	advance(rd);
}

/* Do what is to be done next. Called after every change. */
static void
work(rdata_t *rd)
{
	udi_x_input_bind_cb_t *cb = rd->child_cb;

	if (rd->child == C_CLOSING && rd->n_ev_free == rd->n_ev) {
		while (rd->n_ev_free > 0)
			udi_cb_free(UDI_GCB(rd->ev_free[--rd->n_ev_free]));
		rd->n_ev = 0;
		rd->child_cb = NULL;
		rd->child = C_NONE;
		udi_x_input_unbind_ack(cb);
	}
	if (rd->busy || rd->bound_cb != NULL || rd->bind == NULL)
		return;
	if (rd->unbind != NULL) {
		udi_gio_bind_cb_t *bind = rd->bind;

		if (rd->child != C_NONE)
			return;
		rd->bind = NULL;
		udi_gio_unbind_req(bind);
		return;
	}
	if (!rd->suspended && rd->due)
		begin(rd, rd->running ? S_LEVELS : S_FUNCTION);
}

/* ---- udi_x_input provider ------------------------------------------------------------- */

static void
in_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
event_cb_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_x_input_bind_cb_t *cb = rd->child_cb;

	rd->ev_free[rd->n_ev_free++] = UDI_MCB(new_cb, udi_x_input_event_cb_t);
	if (++rd->n_ev < N_EVENTS) {
		udi_cb_alloc(event_cb_got, gcb, CB_EVENT, gcb->channel);
		return;
	}
	rd->child_cb = NULL;
	rd->child = C_BOUND;
	cb->meta_version = UDI_X_INPUT_VERSION;
	cb->max_req = 1;
	cb->n_ind = N_EVENTS;
	cb->instance_flags = 0;
	cb->kinds = rd->kinds;
	cb->n_buttons = 0;			/* of a pointer */
	cb->leds = 0;
	cb->max_contacts = 0;
	cb->vendor_id = cb->product_id = 0;
	cb->version = 0;
	cb->bus_type = UDI_X_INPUT_BUS_PLATFORM;
	cb->props = 0;
	cb->n_desc = 0;
	udi_x_input_bind_ack(cb, UDI_OK);
	report(rd);				/* what is held already */
}

static void
in_bind_req(udi_x_input_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (cb->meta_version != UDI_X_INPUT_VERSION) {
		cb->meta_version = UDI_X_INPUT_VERSION;
		udi_x_input_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (rd->bind == NULL || rd->child != C_NONE || rd->unbind != NULL) {
		udi_x_input_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = C_OPENING;
	rd->child_cb = cb;
	forget(rd);
	rd->flags = 0;
	rd->frame_seq = 0;
	udi_cb_alloc(event_cb_got, UDI_GCB(cb), CB_EVENT, UDI_GCB(cb)->channel);
}

static void
in_unbind_req(udi_x_input_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (rd->child != C_BOUND) {
		udi_x_input_unbind_ack(cb);
		return;
	}
	rd->child = C_CLOSING;
	rd->child_cb = cb;
	work(rd);
}

/* No lights, no modes. */
static void
in_ctrl_req(udi_x_input_ctrl_cb_t *cb)
{
	udi_x_input_ctrl_ack(cb, UDI_STAT_NOT_SUPPORTED);
}

static void
in_event_res(udi_x_input_event_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (rd->n_ev_free < rd->n_ev)
		rd->ev_free[rd->n_ev_free++] = cb;
	else
		udi_cb_free(UDI_GCB(cb));	/* it is not one of ours */
	report(rd);
	work(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	udi_gio_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_gio_bind_cb_t));
}

static void
timer_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	rd->edges = TRUE;
	begin(rd, S_FUNCTION);
}

static void
xfer_got(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->xfer = UDI_MCB(new_cb, udi_gio_xfer_cb_t);
	rd->xfer->data_buf = NULL;
	udi_cb_alloc(timer_got, gcb, CB_TIMER, UDI_NULL_CHANNEL);
}

static void
path_got(udi_cb_t *gcb, udi_buf_path_t path)
{
	rdata_t *rd = gcb->context;

	rd->path = path;
	rd->have_path = TRUE;
	udi_cb_alloc(xfer_got, gcb, CB_GIO_XFER, gcb->channel);
}

static void got_key(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length);

static void
next_key(rdata_t *rd, udi_cb_t *gcb)
{
	udi_snprintf(rd->name, sizeof rd->name, "^gpio_key%u", (unsigned)rd->n);
	udi_instance_attr_get(got_key, gcb, rd->name, 0, rd->text, sizeof rd->text);
}

/* A wrong description of one key makes the board's description useless. */
static void
got_key(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	key_t *k = &rd->key[rd->n % MAX_KEYS];
	udi_ubit8_t i;

	if (type != UDI_ATTR_STRING || length == 0) {
		if (rd->n == 0) {
			/* Another client may want this controller. */
			udi_debug_printf("udi_gpio_keys: no keys are described\n");
			bind_done(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
		udi_buf_path_alloc(path_got, gcb);
		return;
	}
	rd->text[sizeof rd->text - 1] = '\0';
	if (rd->n == MAX_KEYS || !parse(rd->text, k) || k->pin >= rd->pins) {
		udi_debug_printf("udi_gpio_keys: key %u, %s, is not possible\n",
				 (unsigned)rd->n, rd->text);
		bind_done(rd, UDI_STAT_CANNOT_BIND);
		return;
	}
	for (i = 0; i < rd->n; i++)
		if (rd->key[i].pin == k->pin) {
			udi_debug_printf("udi_gpio_keys: pin %u has two keys\n", (unsigned)k->pin);
			bind_done(rd, UDI_STAT_CANNOT_BIND);
			return;
		}
	rd->kinds |= k->page == PAGE_KEYBOARD ? UDI_X_INPUT_KIND_KEYBOARD : UDI_X_INPUT_KIND_GAME;
	rd->n++;
	next_key(rd, gcb);
}

static void
gio_bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t size_lo, udi_ubit32_t size_hi,
	     udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)size_hi;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, st);
		return;
	}
	rd->bind = cb;
	rd->pins = size_lo;
	next_key(rd, UDI_GCB(cb));
}

static void
gio_unbind_ack(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *m = rd->unbind;

	if (rd->xfer != NULL)
		udi_cb_free(UDI_GCB(rd->xfer));
	rd->xfer = NULL;
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	rd->timer_gcb = NULL;
	if (rd->have_path)
		udi_buf_path_free(rd->path);
	rd->have_path = FALSE;
	udi_cb_free(UDI_GCB(cb));
	rd->unbind = NULL;
	udi_devmgmt_ack(m, 0, UDI_OK);
}

/* ---- management ---------------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
put_string(udi_instance_attr_list_t *a, const char *name, const char *value)
{
	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!rd->ready)
			break;
		udi_strcpy(a[0].attr_name, "input_kinds");
		UDI_ATTR32_SET(a[0].attr_value, rd->kinds);
		a[0].attr_length = sizeof (udi_ubit32_t);
		a[0].attr_type = UDI_ATTR_UBIT32;
		put_string(&a[1], "identifier", "gpio_keys");
		put_string(&a[2], "address_locator", "0");
		cb->attr_valid_length = 3;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_INPUT);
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
	if (rd->bind == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	switch (op) {
	case UDI_DMGMT_SUSPEND:
		rd->suspended = TRUE;
		stop_timer(rd);
		break;
	case UDI_DMGMT_RESUME:
		if (!rd->suspended)
			break;
		/* The controller may have lost what was set. */
		rd->suspended = FALSE;
		rd->running = rd->setting = FALSE;
		rd->due = TRUE;
		rd->flags |= UDI_X_INPUT_STATE_LOST;
		forget(rd);
		udi_devmgmt_ack(cb, 0, UDI_OK);
		work(rd);
		return;
	case UDI_DMGMT_UNBIND:
		rd->unbind = cb;
		stop_timer(rd);
		work(rd);
		return;
	default:
		break;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ----------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_gio_client_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_ack, gio_unbind_ack, xfer_ack, xfer_nak,
	gio_event_ind
};
static udi_x_input_provider_ops_t input_ops = {
	in_channel_event_ind, in_bind_req, in_unbind_req, in_ctrl_req, in_event_res
};

static const udi_ubit8_t op_flags[8] = { 0 };
static udi_layout_t params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 3, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_GIO, META_GIO, UDI_GIO_CLIENT_OPS_NUM, 0,
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ OPS_INPUT, META_INPUT, UDI_X_INPUT_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&input_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_GIO_BIND, META_GIO, UDI_GIO_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 0, sizeof (udi_gio_rw_params_t),
	  params_layout },
	{ CB_EVENT, META_INPUT, UDI_X_INPUT_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_TIMER, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
