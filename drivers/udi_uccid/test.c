/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * uccid.c with a random client and a random reader, for what QEMU's reader does
 * not do: accept an abort, ask for more time, halt an endpoint, send nonsense.
 *
 * Every run has its own seed and virtual clock. The UDI services and the bus
 * driver are the functions below. They answer at once or later, as an
 * environment may. Checked are the rules that hold whatever happens: each
 * request is completed once and in time, a client gets the answer to its own
 * command, the reader gets one command at a time, unbinding ends, and nothing
 * is left over.
 *
 *     test [FIRST-SEED [RUNS]]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

#include "uccid.c"

#define INTFC		3
#define EP_OUT		0x01
#define EP_IN		0x82
#define EP_INT		0x83
#define REQUESTS	16
#define ROOM		(UCCID_MAX_TPDU + 10)
#define FOREVER		20000	/* ms. Longer than any wait but a client's. */

static unsigned seed;
static unsigned long now;	/* ms */
static rdata_t *rd;

static void
check(int ok, const char *fmt, ...)
{
	va_list ap;

	if (ok)
		return;
	printf("FAIL: uccid model: seed %u, %lu ms: ", seed, now);
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	putchar('\n');
	exit(1);
}

/* what has happened in all runs: a check that never ran proves nothing */
static unsigned long answered, refused, aborts, extensions, halts, silent, busy_replies,
	distorted, unplugged;

/* ---- chance and time ------------------------------------------------------ */

static unsigned long long state;

/* 0 to n - 1 */
static unsigned
rnd(unsigned n)
{
	state = state * 6364136223846793005ULL + 1442695040888963407ULL;
	return (unsigned)(state >> 33) % n;
}

static int one_in(unsigned n) { return rnd(n) == 0; }

typedef void call_t(void *arg, unsigned n);
typedef struct event {
	struct event *next;
	unsigned long at;
	call_t *call;
	void *arg;
	unsigned n;
} event_t;

static event_t *events;

static event_t *
later(unsigned ms, call_t *call, void *arg, unsigned n)
{
	event_t *e = malloc(sizeof *e), **p = &events;

	e->at = now + ms;
	e->call = call;
	e->arg = arg;
	e->n = n;
	while (*p != NULL && (*p)->at <= e->at)
		p = &(*p)->next;
	e->next = *p;
	*p = e;
	return e;
}

static void
cancel(event_t *e)
{
	event_t **p = &events;

	while (*p != e)
		p = &(*p)->next;
	*p = e->next;
	free(e);
}

static void
first_event(void)
{
	event_t e = *events;

	free(events);
	events = e.next;
	now = e.at;
	e.call(e.arg, e.n);
}

static void
pass(unsigned ms)
{
	unsigned long end = now + ms;

	while (events != NULL && events->at <= end)
		first_event();
	now = end;
}

/* ---- UDI services --------------------------------------------------------- */

static int buffers, blocks, paths;	/* in use */

static udi_ubit8_t *bytes(udi_buf_t *buf) { return (udi_ubit8_t *)(buf + 1); }

static udi_buf_t *
buffer(const void *data, size_t n)
{
	udi_buf_t *buf = malloc(sizeof *buf + n);

	buf->buf_size = n;
	if (n > 0)
		memcpy(bytes(buf), data, n);
	buffers++;
	return buf;
}

void
udi_buf_free(udi_buf_t *buf)
{
	buffers -= buf != NULL;
	free(buf);
}

void
udi_buf_read(udi_buf_t *buf, udi_size_t at, udi_size_t n, void *to)
{
	check(at + n <= buf->buf_size, "read past the end of a buffer");
	memcpy(to, bytes(buf) + at, n);
}

typedef struct {
	udi_buf_write_call_t *call;
	udi_cb_t *gcb;
	const void *data;
	udi_size_t n;
	udi_buf_t *old;
} write_t;

/* The data is read as late as allowed. */
static void
written(void *arg, unsigned n)
{
	write_t w = *(write_t *)arg;
	udi_buf_t *buf = buffer(w.data, w.n);

	(void)n;
	free(arg);
	udi_buf_free(w.old);
	w.call(w.gcb, buf);
}

void
udi_buf_write(udi_buf_write_call_t *call, udi_cb_t *gcb, const void *data,
	      udi_size_t n, udi_buf_t *buf, udi_size_t at, udi_size_t replaced,
	      udi_buf_path_t path)
{
	write_t *w = malloc(sizeof *w);

	(void)path;
	check(paths == 1 && at == 0 && replaced == (buf ? buf->buf_size : 0),
	      "odd udi_buf_write");
	w->call = call;
	w->gcb = gcb;
	w->data = data;
	w->n = n;
	w->old = buf;
	if (one_in(2))
		written(w, 0);
	else
		later(rnd(3), written, w, 0);
}

void
udi_buf_path_alloc(udi_buf_path_alloc_call_t *call, udi_cb_t *gcb)
{
	paths++;
	call(gcb, (udi_buf_path_t)0);
}

void udi_buf_path_free(udi_buf_path_t path) { (void)path; paths--; }

typedef struct {
	udi_cb_alloc_call_t *call;
	udi_cb_t *gcb, *new_cb;
} alloc_t;

static void
allocated(void *arg, unsigned n)
{
	alloc_t a = *(alloc_t *)arg;

	(void)n;
	free(arg);
	a.call(a.gcb, a.new_cb);
}

static udi_cb_t *
block(void *context)
{
	udi_cb_t *cb = calloc(1, 256);	/* more than any of them has */

	cb->context = context;
	return cb;
}

void
udi_cb_alloc(udi_cb_alloc_call_t *call, udi_cb_t *gcb, udi_index_t idx, udi_channel_t chan)
{
	alloc_t *a = malloc(sizeof *a);

	(void)idx;
	(void)chan;
	blocks++;
	a->call = call;
	a->gcb = gcb;
	a->new_cb = block(gcb->context);
	if (one_in(2))
		allocated(a, 0);
	else
		later(rnd(3), allocated, a, 0);
}

void udi_cb_free(udi_cb_t *cb) { blocks--; free(cb); }

static struct {
	udi_cb_t *gcb;
	udi_timer_expired_call_t *call;
	event_t *event;
} timers[4];

static int
timer(const udi_cb_t *gcb)
{
	int i;

	for (i = 0; i < 4 && timers[i].gcb != gcb; i++)
		;
	return i;
}

static void
expired(void *arg, unsigned i)
{
	udi_cb_t *gcb = timers[i].gcb;

	(void)arg;
	timers[i].gcb = NULL;
	timers[i].call(gcb);
}

void
udi_timer_start(udi_timer_expired_call_t *call, udi_cb_t *gcb, udi_time_t t)
{
	int i;

	check(timer(gcb) == 4, "a control block in two timers");
	i = timer(NULL);
	check(i < 4, "too many timers");
	timers[i].gcb = gcb;
	timers[i].call = call;
	timers[i].event = later(t.seconds * 1000 + t.nanoseconds / 1000000, expired, NULL,
				(unsigned)i);
}

void
udi_timer_cancel(udi_cb_t *gcb)
{
	int i = timer(gcb);

	check(i < 4, "a timer cancelled that does not run");
	cancel(timers[i].event);
	timers[i].gcb = NULL;
}

void *udi_memset(void *s, udi_ubit8_t c, udi_size_t n) { return memset(s, c, n); }
void *udi_memcpy(void *d, const void *s, udi_size_t n) { return memcpy(d, s, n); }
char *udi_strcpy(char *d, const char *s) { return strcpy(d, s); }
udi_size_t udi_strlen(const char *s) { return strlen(s); }
void udi_debug_printf(const char *fmt, ...) { (void)fmt; }

/* ---- the reader ----------------------------------------------------------- */

/* what kind it is in this run */
static enum { REFUSES, ABORTS, PRETENDS } aborting;	/* PRETENDS: half of it */
static int halting;		/* endpoints halt now and then */
static int nonsense;		/* messages are distorted */
static int ends_empty;		/* whole packets are followed by an empty one */
static unsigned forgetful;	/* one in so many commands has no answer in time */

static int gone, opened;
static int present, active, changed;
static int halted_in, halted_out, halted_int;
static udi_usbdi_xfer_cb_t *ctl, *out, *in, *intr;	/* pending */
static event_t *out_event;

typedef struct packet {
	struct packet *next;
	unsigned n;
	udi_ubit8_t data[PACKET];
} packet_t;
static packet_t *packets;

static int busy;			/* with the command in task */
static udi_ubit8_t task[ROOM];
static event_t *work;			/* its answer, if there will be one */
static int abort_due, abort_seq;	/* the second half of an abort */
static unsigned long mute;		/* when a card last said nothing */

static void
ack(void *arg, unsigned result)
{
	udi_usbdi_xfer_cb_t *x = arg;

	if (!(x->flags & UDI_USBDI_XFER_IN) && one_in(2)) {
		udi_buf_free(x->data_buf);	/* the bus driver may do that */
		x->data_buf = NULL;
	}
	x->result = (udi_ubit8_t)result;
	di_xfer_ack(x, UDI_USB_RESULT_STATUS(result));
}

/* Give waiting IN transfers what there is. */
static void
deliver(void *arg, unsigned n)
{
	udi_usbdi_xfer_cb_t *x;
	packet_t *p;
	udi_ubit8_t report[4];
	unsigned i, size = 2;

	(void)arg;
	(void)n;
	if (gone)
		return;
	if (in != NULL && packets != NULL && !halted_in && halting && one_in(60)) {
		halted_in = 1;
		halts++;
	}
	if (in != NULL && halted_in) {
		x = in;
		in = NULL;
		later(1, ack, x, UDI_USB_STALL);
	} else if (in != NULL && packets != NULL) {
		p = packets;
		packets = p->next;
		x = in;
		in = NULL;
		x->data_buf = buffer(p->data, p->n);
		x->actual = p->n;
		free(p);
		later(rnd(2), ack, x, UDI_USB_OK);
	}
	if (intr != NULL && changed && !halted_int && halting && one_in(10)) {
		halted_int = 1;
		halts++;
	}
	if (intr != NULL && halted_int) {
		x = intr;
		intr = NULL;
		later(1, ack, x, UDI_USB_STALL);
	} else if (intr != NULL && changed) {
		report[0] = RDR_SLOT_CHANGE;
		report[1] = (udi_ubit8_t)(2 | present);
		if (nonsense && one_in(4)) {
			distorted++;
			report[0] = RDR_HW_ERROR;
			for (i = rnd(2); i < 4; i++)
				report[i] = (udi_ubit8_t)rnd(256);
			size = rnd(5);
		}
		changed = 0;
		x = intr;
		intr = NULL;
		x->data_buf = buffer(report, size);
		x->actual = size;
		later(rnd(2), ack, x, UDI_USB_OK);
	}
}

static void
transmit(const udi_ubit8_t *m, unsigned n)
{
	packet_t **end = &packets, *p;
	unsigned at = 0;

	while (*end != NULL)
		end = &(*end)->next;
	do {
		p = calloc(1, sizeof *p);
		p->n = n - at < PACKET ? n - at : PACKET;
		memcpy(p->data, m + at, p->n);
		at += p->n;
		*end = p;
		end = &p->next;
	} while (at < n || (p->n == PACKET && ends_empty));
	later(0, deliver, NULL, 0);
}

static void
distort(udi_ubit8_t *m, unsigned *n)
{
	unsigned i;

	distorted++;
	switch (rnd(5)) {
	case 0:
		m[rnd(HEADER)] = (udi_ubit8_t)rnd(256);
		break;
	case 1:
		put32(m + 1, one_in(2) ? 0xFFFFFFFFUL : rnd(70000));
		break;
	case 2:
		*n = rnd(*n);
		break;
	case 3:
		*n = HEADER + 1000;
		put32(m + 1, 1000);
		for (i = HEADER; i < *n; i++)
			m[i] = (udi_ubit8_t)rnd(256);
		break;
	default:
		for (i = 0; i < 3; i++)
			m[7 + i] = (udi_ubit8_t)rnd(256);
		break;
	}
}

/* Answer the command c. */
static void
respond(const udi_ubit8_t *c, unsigned status, unsigned error, const udi_ubit8_t *data,
	unsigned n)
{
	udi_ubit8_t m[HEADER + 1000] = { 0 };

	m[0] = c[0] == PC_POWER_ON || c[0] == PC_XFR_BLOCK ? RDR_DATA :
	       c[0] == PC_PARAMETERS ? RDR_PARAMETERS : RDR_SLOT_STATUS;
	put32(m + 1, n);
	m[6] = c[6];
	m[7] = (udi_ubit8_t)((present ? !active : ICC_ABSENT) | status << 6);
	m[8] = (udi_ubit8_t)error;
	if (n > 0)
		memcpy(m + HEADER, data, n);
	n += HEADER;
	if (nonsense && one_in(6))
		distort(m, &n);
	transmit(m, n);
}

/* The card's answer has P2 + 3 bytes: P1, P2, more that depend on P1, 90. */
static udi_ubit8_t
card_byte(unsigned p1, unsigned p2, unsigned i)
{
	return (udi_ubit8_t)(i == 0 ? p1 : i == 1 ? p2 : i == p2 + 2 ? 0x90 : 7 * p1 + i);
}

static void
finish(void *arg, unsigned n)
{
	static const udi_ubit8_t atr[] = { 0x3B, 1, 2 }, parameters[7];
	udi_ubit8_t data[UCCID_MAX_TPDU];
	unsigned i;

	(void)arg;
	(void)n;
	work = NULL;
	busy = 0;
	if (gone)
		return;
	if (task[0] == PC_POWER_ON)
		active = present;
	else if (task[0] == PC_POWER_OFF)
		active = 0;
	if (task[0] == PC_SLOT_STATUS || task[0] == PC_POWER_OFF)
		respond(task, 0, 0, NULL, 0);
	else if (!active) {
		mute = now;
		respond(task, COMMAND_FAILED, ERR_MUTE, NULL, 0);
	} else if (task[0] == PC_POWER_ON)
		respond(task, 0, 0, atr, sizeof atr);
	else if (task[0] == PC_PARAMETERS)
		respond(task, 0, 0, parameters, one_in(2) ? 5 : 7);
	else {
		for (i = 0; i < task[13] + 3U; i++)
			data[i] = card_byte(task[12], task[13], i);
		respond(task, 0, 0, data, i);
	}
}

static void
extend(void *arg, unsigned seq)
{
	(void)arg;
	if (!gone && busy && task[6] == seq) {
		extensions++;
		respond(task, COMMAND_EXTEND, 1, NULL, 0);
	}
}

static void
stop_work(void)
{
	if (work != NULL)
		cancel(work);
	work = NULL;
	busy = 0;
}

static void
command(const udi_ubit8_t *m, unsigned n)
{
	/* A reader that aborts is never to be asked too early. The driver breaks
	 * this rule only while it binds, to find out whether the reader lives. */
	int strict = aborting == ABORTS && !halting && !nonsense && m[0] != PC_SLOT_STATUS;
	unsigned ms;

	check(n == HEADER + get32(m + 1) && m[5] == 0, "message of %u bytes", n);
	if (abort_due) {
		if (m[0] == PC_ABORT && m[6] == abort_seq) {
			abort_due = 0;
			aborts++;
			respond(m, 0, 0, NULL, 0);
			return;
		}
		check(!strict, "command %02x between the halves of an abort", m[0]);
		respond(m, COMMAND_FAILED, 0xFF, NULL, 0);
		return;
	}
	if (m[0] == PC_ABORT) {
		respond(m, COMMAND_FAILED, ERR_UNSUPPORTED, NULL, 0);
		return;
	}
	if (busy) {
		check(!strict, "command %02x while %02x is running", m[0], task[0]);
		if (one_in(2)) {
			busy_replies++;
			respond(m, COMMAND_FAILED, 0xE0, NULL, 0);
			return;
		}
		stop_work();
	}
	memcpy(task, m, n);
	busy = 1;
	if (forgetful != 0 && one_in(forgetful)) {
		silent++;
		if (one_in(2))
			work = later(rnd(FOREVER), finish, NULL, 0);
		return;
	}
	ms = one_in(4) ? rnd(2000) : rnd(5);
	if (one_in(3))
		later(ms / 2, extend, NULL, m[6]);
	work = later(ms, finish, NULL, 0);
}

static void
out_ends(void *arg, unsigned n)
{
	udi_usbdi_xfer_cb_t *x = out;

	(void)arg;
	(void)n;
	out = NULL;
	if (gone) {
		ack(x, UDI_USB_NO_DEVICE);
		return;
	}
	if (halting && one_in(40)) {
		halted_out = 1;
		halts++;
	}
	if (halted_out) {
		ack(x, UDI_USB_STALL);
		return;
	}
	x->actual = x->length;
	command(bytes(x->data_buf), x->length);
	/* The answer may arrive before this does. */
	if (one_in(3))
		ack(x, UDI_USB_OK);
	else
		later(rnd(4), ack, x, UDI_USB_OK);
}

static void
ctl_ends(void *arg, unsigned n)
{
	udi_usbdi_xfer_cb_t *x = ctl;

	(void)arg;
	(void)n;
	ctl = NULL;
	check(x->setup[0] == 0x21 && x->setup[1] == REQ_ABORT && x->setup[2] == 0 &&
	      x->setup[4] == INTFC && x->setup[5] == 0 && x->setup[6] == 0 && x->setup[7] == 0,
	      "wrong abort request");
	if (gone) {
		ack(x, UDI_USB_NO_DEVICE);
		return;
	}
	if (aborting == REFUSES || (aborting == PRETENDS && one_in(2))) {
		ack(x, UDI_USB_STALL);
		return;
	}
	if (aborting == ABORTS) {
		/* the aborted command may still be answered */
		if (busy && one_in(2))
			respond(task, COMMAND_FAILED, 0xFF, NULL, 0);
		stop_work();
		abort_due = 1;
		abort_seq = x->setup[3];
	}
	ack(x, UDI_USB_OK);
}

static void
insert_or_remove(void)
{
	present = !present;
	active = 0;
	changed = 1;
	/* QEMU's reader forgets the command then */
	if (!present && one_in(2))
		stop_work();
	deliver(NULL, 0);
}

/* ---- the bus driver ------------------------------------------------------- */

static void
detached(void *arg, unsigned n)
{
	udi_usbdi_event_cb_t *cb;

	(void)arg;
	(void)n;
	if (rd == NULL)
		return;
	cb = (udi_usbdi_event_cb_t *)block(rd);
	cb->event = UDI_USBDI_EV_DETACHED;
	di_event_ind(cb);
}

void udi_usbdi_event_res(udi_usbdi_event_cb_t *cb) { free(cb); }

static void
unplug(void)
{
	if (gone)
		return;
	gone = 1;
	unplugged++;
	if (in != NULL)
		later(1, ack, in, UDI_USB_NO_DEVICE);
	if (intr != NULL)
		later(1, ack, intr, UDI_USB_NO_DEVICE);
	in = intr = NULL;
	later(60, detached, NULL, 0);
}

void
udi_usbdi_xfer_req(udi_usbdi_xfer_cb_t *x)
{
	check(opened, "a transfer without open pipes");
	if (gone) {
		later(rnd(3), ack, x, UDI_USB_NO_DEVICE);
	} else if (x->ep_addr == 0) {
		check(ctl == NULL, "two control requests");
		ctl = x;
		later(rnd(4), ctl_ends, NULL, 0);
	} else if (x->ep_addr == EP_OUT) {
		check(out == NULL && x->data_buf->buf_size == x->length, "bulk OUT request");
		out = x;
		out_event = later(rnd(4), out_ends, NULL, 0);
	} else {
		check(x->ep_addr == (x == rd->in_x ? EP_IN : EP_INT) && x->length == PACKET &&
		      x->data_buf == NULL && (x == rd->in_x ? in : intr) == NULL,
		      "IN request");
		*(x == rd->in_x ? &in : &intr) = x;
		later(0, deliver, NULL, 0);
	}
}

static void
pipe_ends(void *arg, unsigned n)
{
	udi_usbdi_pipe_cb_t *cb = arg;
	udi_usbdi_xfer_cb_t **p = cb->ep_addr == EP_OUT ? &out :
				  cb->ep_addr == EP_IN ? &in : &intr, *x = *p;

	(void)n;
	cb->result = UDI_USB_OK;
	if (cb->op == UDI_USBDI_PIPE_ABORT && x != NULL) {
		if (x == out)
			cancel(out_event);
		*p = NULL;
		ack(x, UDI_USB_ABORTED);
	} else if (cb->op == UDI_USBDI_PIPE_CLEAR_HALT) {
		if (gone)
			cb->result = UDI_USB_NO_DEVICE;
		*(cb->ep_addr == EP_OUT ? &halted_out :
		  cb->ep_addr == EP_IN ? &halted_in : &halted_int) = 0;
	}
	di_pipe_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
}

/* longer than a transfer that is about to end */
void udi_usbdi_pipe_req(udi_usbdi_pipe_cb_t *cb) { later(4 + rnd(4), pipe_ends, cb, 0); }

static void
interface_ends(void *arg, unsigned n)
{
	udi_usbdi_intfc_cb_t *cb = arg;

	(void)n;
	opened = cb->op == UDI_USBDI_INTFC_OPEN && !gone && !one_in(30);
	di_intfc_ack(cb, opened || cb->op == UDI_USBDI_INTFC_CLOSE ? UDI_OK :
								    UDI_STAT_HW_PROBLEM);
}

void
udi_usbdi_intfc_req(udi_usbdi_intfc_cb_t *cb)
{
	check(ctl == NULL && out == NULL && in == NULL && intr == NULL,
	      "pipes opened or closed with a transfer");
	later(rnd(3), interface_ends, cb, 0);
}

static const udi_ubit8_t descriptors[] = {
	18, 1, 0, 2, 0, 0, 0, 64, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1,
	9, 2, 93, 0, 1, 1, 0, 0x80, 50,
	9, 4, INTFC, 0, 3, 11, 0, 0, 0,
	54, CLASS_DESC, 0x10, 1, 0, 7, 3, 0, 0, 0, 0xA0, 0x0F, 0, 0, 0xA0, 0x0F, 0, 0, 0,
	0x80, 0x25, 0, 0, 0x80, 0x25, 0, 0, 0, 0xFE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0xFE, 4, 1, 0, 0x0F, 1, 0, 0, 0, 0, 0, 0, 0, 1,
	7, 5, EP_INT, 3, PACKET, 0, 255,
	7, 5, EP_IN, 2, PACKET, 0, 0,
	7, 5, EP_OUT, 2, PACKET, 0, 0
};

static void
bound(void *arg, unsigned n)
{
	udi_usbdi_bind_cb_t *cb = arg;

	(void)n;
	cb->desc_buf = buffer(descriptors, sizeof descriptors);
	cb->intfc_num = INTFC;
	cb->max_xfer = 4096;
	di_bind_ack(cb, one_in(50) ? UDI_STAT_CANNOT_BIND : UDI_OK);
}

static void unbound(void *arg, unsigned n) { (void)n; di_unbind_ack(arg); }

void udi_usbdi_bind_req(udi_usbdi_bind_cb_t *cb) { later(1, bound, cb, 0); }

void
udi_usbdi_unbind_req(udi_usbdi_bind_cb_t *cb)
{
	check(!opened, "unbound with open pipes");
	later(1, unbound, cb, 0);
}

/* Any damaged descriptor: refused, or the sizes are as the driver needs them. */
static void
damaged_descriptors(void)
{
	udi_ubit8_t d[sizeof descriptors];
	udi_buf_t *buf;
	unsigned i, k;

	rd = calloc(1, sizeof *rd);
	for (i = 0; i < 200000; i++) {
		memcpy(d, descriptors, sizeof d);
		for (k = rnd(5); k > 0; k--)
			d[18 + rnd(sizeof d - 18)] = (udi_ubit8_t)rnd(256);
		buf = buffer(d, one_in(3) ? rnd(sizeof d) : sizeof d);
		memset(rd, 0, sizeof *rd);
		rd->intfc = INTFC;
		if (parse(rd, buf) == NULL)
			check((rd->ep_in & 0x80) && (rd->ep_int & 0x80) && rd->ep_out != 0 &&
			      !(rd->ep_out & 0x80) && rd->int_len >= 2 && rd->int_len <= PACKET,
			      "endpoints %02x %02x %02x", rd->ep_out, rd->ep_in, rd->ep_int);
		udi_buf_free(buf);
	}
	free(rd);
}

/* ---- the client ----------------------------------------------------------- */

static enum { UNBOUND, BINDING, BOUND, UNBINDING } client;
static chan_t chan;
static udi_gio_event_cb_t *event_held;
static int waiting;

static struct request {
	udi_gio_xfer_cb_t *cb;		/* NULL: free */
	uccid_gio_params_t params;
	udi_ubit8_t p1, p2;
	unsigned long since;
} requests[REQUESTS];

static void
completed(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	struct request *r = UDI_GCB(cb)->initiator_context;
	unsigned i;

	check(r->cb == cb, "a request completed twice");
	check(now - r->since <= (UCCID_QUEUE + 1) * FOREVER, "a request took %lu ms",
	      now - r->since);
	if (st == UDI_OK && cb->op == UCCID_OP_EXCHANGE && !nonsense) {
		check(cb->data_buf->buf_size == r->p2 + 3U, "%u bytes instead of %u",
		      (unsigned)cb->data_buf->buf_size, r->p2 + 3U);
		for (i = 0; i < r->p2 + 3U; i++)
			check(bytes(cb->data_buf)[i] == card_byte(r->p1, r->p2, i),
			      "byte %u is not from the answer to this command", i);
		answered++;
	}
	/* A command takes 2 s at most, and the driver waits for 10. */
	check(st != UDI_STAT_TIMEOUT || cb->op != UCCID_OP_EXCHANGE || r->params.timeout_ms != 0 ||
	      halting || nonsense || forgetful != 0 || mute >= r->since,
	      "a timeout, but the reader did answer");
	refused += st != UDI_OK;
	r->cb = NULL;
	waiting--;
	udi_buf_free(cb->data_buf);
	free(cb);
}

void udi_gio_xfer_ack(udi_gio_xfer_cb_t *cb) { completed(cb, UDI_OK); }

void
udi_gio_xfer_nak(udi_gio_xfer_cb_t *cb, udi_status_t st)
{
	check(st != UDI_OK, "a request refused with UDI_OK");
	completed(cb, st);
}

static void
request_something(void)
{
	static const udi_gio_op_t ops[] = {
		UCCID_OP_INFO, UCCID_OP_STATUS, UCCID_OP_POWER_ON, UCCID_OP_POWER_ON,
		UCCID_OP_POWER_OFF, UCCID_OP_PARAMETERS, UDI_GIO_OP_READ, UCCID_OP_EXCHANGE,
		UCCID_OP_EXCHANGE, UCCID_OP_EXCHANGE, UCCID_OP_EXCHANGE, UCCID_OP_EXCHANGE
	};
	struct request *r = requests;
	udi_ubit8_t data[ROOM];
	unsigned i;

	while (r < requests + REQUESTS && r->cb != NULL)
		r++;
	if (r == requests + REQUESTS)
		return;
	for (i = 0; i < sizeof data; i++)
		data[i] = (udi_ubit8_t)rnd(256);
	r->p1 = data[2];
	r->p2 = data[3];
	r->params.request_length = 4 + rnd(UCCID_MAX_TPDU - 3);
	r->params.timeout_ms = one_in(3) ? 0 : 1 + rnd(3000);
	r->since = now;
	r->cb = (udi_gio_xfer_cb_t *)block(&chan);
	UDI_GCB(r->cb)->initiator_context = r;
	r->cb->op = ops[rnd(sizeof ops / sizeof ops[0])];
	r->cb->tr_params = &r->params;
	if (r->cb->op != UCCID_OP_POWER_OFF)
		r->cb->data_buf = buffer(data, sizeof data);
	waiting++;
	gio_xfer_req(r->cb);
}

static void
event_returned(void *arg, unsigned n)
{
	(void)n;
	event_held = NULL;
	gio_event_res(arg);
}

void
udi_gio_event_ind(udi_gio_event_cb_t *cb)
{
	check(client != UNBOUND && event_held == NULL && cb->event_code == UCCID_EVENT_SLOT,
	      "unexpected event");
	event_held = cb;
	later(one_in(3) ? rnd(500) : 1, event_returned, cb, 0);
}

static void
bind_client(void)
{
	client = BINDING;
	gio_bind_req((udi_gio_bind_cb_t *)block(&chan));
}

void
udi_gio_bind_ack(udi_gio_bind_cb_t *cb, udi_ubit32_t lo, udi_ubit32_t hi, udi_status_t st)
{
	(void)lo;
	(void)hi;
	client = st == UDI_OK ? BOUND : UNBOUND;
	free(cb);
}

static void
unbind_client(void)
{
	client = UNBINDING;
	gio_unbind_req((udi_gio_bind_cb_t *)block(&chan));
}

void
udi_gio_unbind_ack(udi_gio_bind_cb_t *cb)
{
	check(waiting == 0 && event_held == NULL, "unbind acknowledged with %d requests, %s",
	      waiting, event_held ? "an event" : "no event");
	client = UNBOUND;
	free(cb);
}

/* ---- the management agent ------------------------------------------------- */

static int bind_over, bind_ok, released;

void
udi_channel_event_complete(udi_channel_event_cb_t *cb, udi_status_t st)
{
	check(!bind_over, "the bind completed twice");
	bind_over = 1;
	bind_ok = st == UDI_OK;
	free(cb);
}

void
udi_devmgmt_ack(udi_mgmt_cb_t *cb, udi_ubit8_t flags, udi_status_t st)
{
	(void)cb;
	(void)flags;
	(void)st;
	released = 1;
}

void
udi_enumerate_ack(udi_enumerate_cb_t *cb, udi_ubit8_t result, udi_index_t idx)
{
	(void)cb;
	(void)result;
	(void)idx;
}

void udi_usage_res(udi_usage_cb_t *cb) { (void)cb; }
void udi_final_cleanup_ack(udi_mgmt_cb_t *cb) { (void)cb; }

/* ---- one run -------------------------------------------------------------- */

static void
use(void)
{
	unsigned steps = rnd(400), n;

	bind_client();
	while (steps-- > 0) {
		pass(one_in(5) ? rnd(3000) : rnd(20));
		n = rnd(100);
		if (n < 4) {
			insert_or_remove();
			if (one_in(2)) {	/* another card, quickly */
				pass(rnd(5));
				insert_or_remove();
			}
		} else if (n == 4 && client == BOUND)
			unbind_client();
		else if (n < 8 && client == UNBOUND && !gone)
			bind_client();
		else if (n == 8 && one_in(4))
			unplug();
		else if (client == BOUND)
			for (n = one_in(6) ? 1 + rnd(12) : 1; n > 0; n--)
				request_something();
	}
	if (one_in(2)) {
		pass((UCCID_QUEUE + 1) * FOREVER);
		check(waiting == 0, "%d requests never completed", waiting);
	}
	pass(10);			/* a bind ends */
	if (client == BOUND)
		unbind_client();
	pass(500);			/* the client returns the event */
	check(client == UNBOUND, "the client's unbind does not end");
}

static void
life(void)
{
	udi_channel_event_cb_t *cb = (udi_channel_event_cb_t *)block(NULL);
	udi_mgmt_cb_t mgmt;
	unsigned long start;
	event_t *e;
	packet_t *p;

	state = seed * 0x9E3779B97F4A7C15ULL + 1;
	now = 0;
	aborting = rnd(3);
	halting = one_in(3);
	nonsense = one_in(3);
	ends_empty = one_in(2);
	forgetful = one_in(2) ? 5 + rnd(40) : 0;
	gone = opened = active = halted_in = halted_out = halted_int = busy = abort_due = 0;
	present = changed = one_in(2);
	mute = 0;
	bind_over = released = 0;

	chan.rdata = rd = calloc(1, sizeof *rd);
	UDI_GCB(cb)->context = rd;
	cb->event = UDI_CHANNEL_BOUND;
	cb->params.parent_bound.bind_cb = block(rd);
	blocks++;
	di_channel_event_ind(cb);
	if (one_in(20)) {
		pass(rnd(20));
		unplug();
	}
	pass(FOREVER);
	check(bind_over, "the bind does not end");
	if (bind_ok)
		use();

	memset(&mgmt, 0, sizeof mgmt);
	UDI_GCB(&mgmt)->context = rd;
	start = now;
	devmgmt_req(&mgmt, UDI_DMGMT_UNBIND, 0);
	while (!released) {
		check(events != NULL && now - start < 5000, "the unbind does not end");
		first_event();
		if (one_in(400))
			unplug();
	}
	check(blocks == 0 && buffers == 0 && paths == 0 && timer(NULL) == 0,
	      "left over: %d control blocks, %d buffers, %d paths", blocks, buffers, paths);
	check(timers[1].gcb == NULL && timers[2].gcb == NULL && timers[3].gcb == NULL,
	      "a timer still runs");
	free(rd);
	rd = NULL;
	work = NULL;
	while ((e = events) != NULL) {
		events = e->next;
		free(e);
	}
	while ((p = packets) != NULL) {
		packets = p->next;
		free(p);
	}
}

int
main(int argc, char **argv)
{
	unsigned first = argc > 1 ? (unsigned)atoi(argv[1]) : 1;
	unsigned runs = argc > 2 ? (unsigned)atoi(argv[2]) : 1000;

	damaged_descriptors();
	for (seed = first; seed < first + runs; seed++)
		life();
	printf("uccid model: %u runs, %lu exchanges, %lu requests refused, %lu aborts, "
	       "%lu extensions, %lu halts,\n  %lu commands without an answer in time, "
	       "%lu refused as busy, %lu messages distorted, %lu readers unplugged\n",
	       runs, answered, refused, aborts, extensions, halts, silent, busy_replies,
	       distorted, unplugged);
	seed = 0;
	check(runs < 100 || (answered && refused && aborts && extensions && halts && silent &&
			     busy_replies && distorted && unplugged),
	      "something never happened");
	puts("PASS: uccid model");
	return 0;
}
