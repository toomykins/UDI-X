/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What shim_kernel.h declares: time, memory, autoconf, mbufs and the USB stack's
 * interface (usbdi.h) on the scripted device. Written from the manual pages
 * usbdi(9)-style use in the drivers and the declarations, not from the kernel.
 */
#include <sys/param.h>
#include <sys/queue.h>
#include <net/if_media.h>
#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdivar.h>
#include "usb.h"
#include "shim.h"

void *calloc(size_t, size_t);
int vsnprintf(char *, size_t, const char *, va_list);
size_t strlen(const char *);
#undef malloc
#undef free
void free(void *);

/* ---- library, memory, time --------------------------------------------------- */

/* The driver's own words, once per line. They are not compared. */
void k_printf(const char *format, ...)
{
	static char line[512];
	static size_t n;
	va_list ap;

	va_start(ap, format);
	vsnprintf(line + n, sizeof line - n, format, ap);
	va_end(ap);
	n = strlen(line);
	if (n && (line[n - 1] == '\n' || n > 400)) {
		line[n - 1] = 0;
		pc_log("# %s", line);
		n = 0;
	}
}

void panic(const char *format, ...)
{
	char text[256];
	va_list ap;

	va_start(ap, format);
	vsnprintf(text, sizeof text, format, ap);
	va_end(ap);
	pc_fatal("panic: %s", text);
}

size_t k_strlcpy(char *to, const char *from, size_t room)
{
	size_t n = strlen(from);

	if (room) {
		memcpy(to, from, n < room ? n + 1 : room);
		to[room - 1] = 0;
	}
	return n;
}

void *k_malloc(size_t n) { return calloc(1, n); }
void k_free(void *p) { free(p); }
int k_copyout(const void *from, void *to, size_t n) { memcpy(to, from, n); return 0; }
void k_delay(uint64_t us) { pc_delay(us * 1000); }

uint8_t shim_firmware[65536];
unsigned shim_firmware_size;
int loadfirmware(const char *name, u_char **data, size_t *size)
{
	(void)name;
	*data = NULL;
	*size = 0;
	if (!shim_firmware_size)
		return ENXIO;
	*data = k_malloc(shim_firmware_size);
	*size = shim_firmware_size;
	memcpy(*data, shim_firmware, *size);
	return 0;
}

int usbd_ratecheck(struct timeval *last) { (void)last; return 1; }

static struct timeout *timeouts;

void timeout_set(struct timeout *t, void (*fn)(void *), void *arg)
{
	t->fn = fn;
	t->arg = arg;
	t->pending = 0;
	t->set = 1;
}

int timeout_del(struct timeout *t)
{
	struct timeout **p;

	for (p = &timeouts; *p; p = &(*p)->next)
		if (*p == t) {
			*p = t->next;
			t->pending = 0;
			return 1;
		}
	return 0;
}

void k_timeout_add(struct timeout *t, uint64_t ms)
{
	timeout_del(t);
	t->due = pc_clock + ms * 1000000;
	t->pending = 1;
	t->next = timeouts;
	timeouts = t;
}

/* ---- autoconf ------------------------------------------------------------------- */

/* Children are PHYs: the driver's list of them is in shim_children. */
struct device *config_found_sm(struct device *parent, void *aux, cfprint_t print, cfmatch_t submatch)
{
	static long any[] = { -1, -1 };
	struct cfdata *best = NULL;
	struct device *d;
	int score = 0, i, n;

	(void)submatch;
	(void)print;
	for (i = 0; shim_children[i].cf_attach; i++) {
		shim_children[i].cf_loc = any;
		n = shim_children[i].cf_attach->ca_match(parent, &shim_children[i], aux);
		if (n > score) {
			score = n;
			best = &shim_children[i];
		}
	}
	if (!best)
		return NULL;
	d = k_malloc(best->cf_attach->ca_devsize);
	strlcpy(d->dv_xname, best->cf_driver->cd_name, sizeof d->dv_xname);
	d->dv_parent = parent;
	d->dv_cfdata = best;
	d->dv_flags = DVF_ACTIVE;
	printf("%s at %s", d->dv_xname, parent->dv_xname);
	best->cf_attach->ca_attach(parent, d, aux);
	return d;
}

int config_detach(struct device *d, int flags)
{
	int error = d->dv_cfdata->cf_attach->ca_detach(d, flags);

	free(d);
	return error;
}

/* ---- USB ------------------------------------------------------------------------- */

struct usbd_device shim_device;
struct usbd_interface shim_interface;
static struct usbd_endpoint endpoints[8];
static LIST_HEAD(, usbd_pipe) pipes = LIST_HEAD_INITIALIZER(pipes);
static TAILQ_HEAD(, usb_task) tasks = TAILQ_HEAD_INITIALIZER(tasks);

static usbd_status status_of(int result)
{
	static const usbd_status s[] = { USBD_NORMAL_COMPLETION, USBD_STALLED, USBD_TIMEOUT, USBD_IOERROR,
					 USBD_IOERROR };

	return s[result];
}

const char *usbd_errstr(usbd_status err)
{
	return err == USBD_STALLED ? "STALLED" : err == USBD_TIMEOUT ? "TIMEOUT" : err == USBD_CANCELLED ?
	       "CANCELLED" : err ? "IOERROR" : "no error";
}

/* The first interface of the configuration, with its endpoints. */
void shim_usb_start(void)
{
	unsigned at = 9, e = 0;

	shim_device.speed = pc_usb_speed == 3 ? USB_SPEED_SUPER : pc_usb_speed == 2 ? USB_SPEED_HIGH :
			    pc_usb_speed == 1 ? USB_SPEED_FULL : USB_SPEED_LOW;
	shim_interface.device = &shim_device;
	shim_interface.idesc = (usb_interface_descriptor_t *)(pc_usb_config + at);
	shim_interface.endpoints = endpoints;
	for (at += 9; at + 2 <= pc_usb_config_size; at += pc_usb_config[at])
		if (pc_usb_config[at + 1] == UDESC_ENDPOINT)
			endpoints[e++].edesc = (usb_endpoint_descriptor_t *)(pc_usb_config + at);
	shim_interface.nendpt = (uint8_t)e;
}

const struct usb_devno *usbd_match_device(const struct usb_devno *t, u_int n, u_int size, u_int16_t vendor, u_int16_t product)
{
	for (; n--; t = (const void *)((const char *)t + size))
		if (t->ud_vendor == vendor && t->ud_product == product)
			return t;
	return NULL;
}

usb_interface_descriptor_t *usbd_get_interface_descriptor(struct usbd_interface *i) { return i->idesc; }
usb_endpoint_descriptor_t *usbd_interface2endpoint_descriptor(struct usbd_interface *i, u_int8_t n)
{
	return n < i->nendpt ? i->endpoints[n].edesc : NULL;
}
int usbd_is_dying(struct usbd_device *d) { return d->dying; }
void usb_delay_ms(struct usbd_bus *bus, u_int ms) { (void)bus; pc_delay(ms * 1000000ull); }
void usb_detach_wait(struct device *d) { (void)d; }
void usb_detach_wakeup(struct device *d) { (void)d; }
void usbd_delay_ms(struct usbd_device *d, u_int ms) { (void)d; pc_delay(ms * 1000000ull); }

usbd_status usbd_do_request(struct usbd_device *d, usb_device_request_t *request, void *data)
{
	unsigned actual;

	(void)d;
	return status_of(pc_usb_control((uint8_t *)request, data, USBD_DEFAULT_TIMEOUT, &actual));
}

usbd_status usbd_open_pipe(struct usbd_interface *i, u_int8_t address, u_int8_t flags, struct usbd_pipe **pipe)
{
	unsigned e;

	(void)flags;
	for (e = 0; e < i->nendpt && endpoints[e].edesc->bEndpointAddress != address; e++)
		;
	if (e == i->nendpt)
		return USBD_BAD_ADDRESS;
	*pipe = k_malloc(sizeof **pipe);
	(*pipe)->device = i->device;
	(*pipe)->endpoint = &endpoints[e];
	SIMPLEQ_INIT(&(*pipe)->queue);
	LIST_INSERT_HEAD(&pipes, *pipe, next);
	return USBD_NORMAL_COMPLETION;
}

static unsigned address_of(struct usbd_pipe *p) { return p->endpoint->edesc->bEndpointAddress; }

static void complete(struct usbd_xfer *x, usbd_status status)
{
	SIMPLEQ_REMOVE_HEAD(&x->pipe->queue, next);	/* transfers end in order */
	x->status = status;
	if (x->callback)
		x->callback(x, x->priv, status);
}

void usbd_abort_pipe(struct usbd_pipe *p)
{
	if (!SIMPLEQ_EMPTY(&p->queue))
		pc_log("ABORT %02x", address_of(p));
	while (!SIMPLEQ_EMPTY(&p->queue))
		complete(SIMPLEQ_FIRST(&p->queue), USBD_CANCELLED);
}

usbd_status usbd_close_pipe(struct usbd_pipe *p)
{
	usbd_abort_pipe(p);
	LIST_REMOVE(p, next);
	free(p);
	return USBD_NORMAL_COMPLETION;
}

usbd_status usbd_clear_endpoint_stall_async(struct usbd_pipe *p)
{
	pc_usb_clear_halt(address_of(p));
	return USBD_NORMAL_COMPLETION;
}

struct usbd_xfer *usbd_alloc_xfer(struct usbd_device *d)
{
	struct usbd_xfer *x = k_malloc(sizeof *x);

	x->device = d;
	return x;
}

void *usbd_alloc_buffer(struct usbd_xfer *x, u_int32_t size) { return x->hcpriv = k_malloc(size); }

void usbd_free_xfer(struct usbd_xfer *x)
{
	free(x->hcpriv);
	free(x);
}

void usbd_setup_xfer(struct usbd_xfer *x, struct usbd_pipe *pipe, void *priv, void *buffer, u_int32_t length,
		     u_int16_t flags, u_int32_t timeout, usbd_callback callback)
{
	x->pipe = pipe;
	x->priv = priv;
	x->buffer = buffer;
	x->length = length;
	x->actlen = 0;
	x->flags = flags;
	x->timeout = timeout;
	x->callback = callback;
}

void usbd_get_xfer_status(struct usbd_xfer *x, void **priv, void **buffer, u_int32_t *count, usbd_status *status)
{
	if (priv)
		*priv = x->priv;
	if (buffer)
		*buffer = x->buffer;
	if (count)
		*count = x->actlen;
	if (status)
		*status = x->status;
}

/* An OUT transfer is on the wire at once and completes from the main loop. */
usbd_status usbd_transfer(struct usbd_xfer *x)
{
	unsigned a = address_of(x->pipe), mps = UGETW(x->pipe->endpoint->edesc->wMaxPacketSize) & 0x7ff;

	SIMPLEQ_INSERT_TAIL(&x->pipe->queue, x, next);
	x->status = USBD_IN_PROGRESS;
	if (!(a & UE_DIR_IN)) {
		int result = pc_usb_out(a, (uint8_t *)x->buffer, x->length, x->timeout);

		x->actlen = result ? 0 : x->length;
		x->status = status_of(result);
		if (!result && x->flags & USBD_FORCE_SHORT_XFER && x->length % mps == 0)
			pc_usb_out(a, NULL, 0, x->timeout);
	}
	return USBD_IN_PROGRESS;
}

void usb_add_task(struct usbd_device *d, struct usb_task *t)
{
	(void)d;
	if (t->state & USB_TASK_STATE_ONQ)
		return;
	t->state |= USB_TASK_STATE_ONQ;
	TAILQ_INSERT_TAIL(&tasks, t, next);
}

void usb_rem_task(struct usbd_device *d, struct usb_task *t)
{
	(void)d;
	if (t->state & USB_TASK_STATE_ONQ)
		TAILQ_REMOVE(&tasks, t, next);
	t->state &= ~USB_TASK_STATE_ONQ;
}

/* There is one thread, so what is awaited runs here. */
void usb_wait_task(struct usbd_device *d, struct usb_task *t)
{
	if (t->state & USB_TASK_STATE_ONQ) {
		usb_rem_task(d, t);
		t->fun(t->arg);
	}
}

void usb_rem_wait_task(struct usbd_device *d, struct usb_task *t) { usb_rem_task(d, t); }
void usbd_ref_incr(struct usbd_device *d) { (void)d; }
void usbd_ref_decr(struct usbd_device *d) { (void)d; }
void usbd_ref_wait(struct usbd_device *d) { (void)d; }

/* One finished transfer. */
static int transfers(void)
{
	struct usbd_pipe *p;
	struct usbd_xfer *x;
	unsigned actual;
	int result;

	LIST_FOREACH(p, &pipes, next) {
		x = SIMPLEQ_FIRST(&p->queue);
		if (!x)
			continue;
		if (address_of(p) & UE_DIR_IN) {
			if (!pc_usb_in(address_of(p), (uint8_t *)x->buffer, x->length, x->timeout, &actual, &result))
				continue;
			x->actlen = actual;
			x->status = status_of(result);
		}
		complete(x, x->status);
		return 1;
	}
	return 0;
}

/* ---- the main loop ------------------------------------------------------------------- */

void shim_run(uint64_t ns)
{
	uint64_t end = pc_clock + ns, next;
	struct timeout *t;
	struct usb_task *task;

	for (;;) {
		if (transfers())
			continue;
		if ((task = TAILQ_FIRST(&tasks))) {
			usb_rem_task(&shim_device, task);
			task->fun(task->arg);
			continue;
		}
		for (next = end, t = timeouts; t && t->due > pc_clock; t = t->next)
			if (t->due < next)
				next = t->due;
		if (t) {
			timeout_del(t);
			t->fn(t->arg);
			continue;
		}
		if (pc_clock >= end)
			return;
		pc_clock = next;
	}
}
