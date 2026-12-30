/* SPDX-License-Identifier: BSD-2-Clause */
#define UDI_GIO_VERSION 0x101
#include "adapter.h"
#include "../udi_tegra_gpio/gpio.h"
#define UDI_X_PLATFORM_VERSION 0x091
#include <udi_x_platform.h>

enum { BUS = 1, WORK, EVENT, ATTACH, INTERRUPT, DETACH };
struct device;
struct request_line {
	struct tg_line line;
	struct device *dev;
};
struct device {
	struct nvec_adapter a;
	struct request_line pv;
	struct tg_controller gpio;
	udi_channel_event_cb_t *event;
	udi_bus_bind_cb_t *bus;
	udi_mgmt_cb_t *unbinding;
	udi_cb_t *cb[3];
	udi_channel_t irq;
	udi_pio_handle_t isr;
	udi_status_t error;
	udi_ubit8_t attr[8];
	udi_buf_path_t path;
	udi_gio_bind_cb_t *closing;
	unsigned char snapshot[NVEC_POWER_BYTES];
	unsigned power_bound, reading, enumerated;
	udi_gio_xfer_cb_t *brightness;
	udi_gio_bind_cb_t *led_closing;
	unsigned led_bound, led_failed;
	unsigned index, allocated, credits, attached, running, ending;
};

static unsigned long now(struct nvec_adapter *a)
{
	udi_x_mono_t t;
	(void)a;
	udi_x_mono_now(&t);
	return (t.sec * 1000000UL + t.nsec / 1000) & 0xffffffffUL;
}

static void sent(struct tg_line *l, udi_status_t st, unsigned value)
{
	(void)value;
	nvec_gpio_done(&((struct request_line *)l)->dev->a, st);
}

static void request(struct nvec_adapter *a, int asserted)
{
	struct device *d = (struct device *)a;
	udi_status_t st = tg_set(&d->pv.line, asserted, sent);
	if (st != UDI_OK)
		nvec_gpio_done(a, st);
}

static void finish(struct device *d, udi_status_t st)
{
	udi_channel_event_cb_t *ev = d->event;
	d->event = NULL;
	udi_channel_event_complete(ev, st);
}

static void ready(struct nvec_adapter *a)
{
	finish((struct device *)a, UDI_OK);
}

static void released(struct tg_line *l, udi_status_t st, unsigned value)
{
	struct device *d = ((struct request_line *)l)->dev;
	(void)value;
	if (st != UDI_OK) {
		d->error = st;
		udi_debug_printf("nvec: PV2 restore failed, platform recovery required\n");
	}
	while (d->allocated)
		udi_cb_free(d->cb[--d->allocated]);
	d->ending = 0;
	if (d->event)
		finish(d, d->error);
	else if (d->unbinding)
		udi_bus_unbind_req(d->bus);
}

static void release(struct device *d)
{
	udi_status_t st = UDI_OK;
	if (tg_claimed(&d->pv.line)) {
		st = tg_release(&d->pv.line, released);
		if (st == UDI_OK)
			return;
	}
	released(&d->pv.line, st, 0);
}

static void detached(udi_intr_detach_cb_t *cb)
{
	struct device *d = UDI_GCB(cb)->context;
	udi_cb_free(UDI_GCB(cb));
	d->attached = 0;
	release(d);
}

static void detach(udi_cb_t *cb, udi_cb_t *new_cb)
{
	udi_intr_detach_cb_t *req = UDI_MCB(new_cb, udi_intr_detach_cb_t);
	new_cb->context = cb->context;
	req->interrupt_idx = 0;
	udi_intr_detach_req(req);
}

static void stopped(struct nvec_adapter *a, udi_status_t st)
{
	struct device *d = (struct device *)a;
	udi_cb_t *cb = UDI_GCB(d->bus);
	d->error = st;
	d->ending = 1;
	d->running = 0;
	if (d->attached)
		udi_cb_alloc(detach, cb, DETACH, cb->channel);
	else
		release(d);
}

static const struct nvec_owner owner = {now, request, ready, stopped};

static void credit(udi_cb_t *cb, udi_cb_t *new_cb)
{
	struct device *d = cb->context;
	new_cb->context = d;
	udi_intr_event_rdy(UDI_MCB(new_cb, udi_intr_event_cb_t));
	if (++d->credits < 4)
		udi_cb_alloc(credit, cb, INTERRUPT, d->irq);
	else {
		d->running = 1;
		nvec_open(&d->a, &owner, d->cb[0], d->cb[1], EVENT);
	}
}

static void attached(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	struct device *d = UDI_GCB(cb)->context;
	udi_cb_free(UDI_GCB(cb));
	if (st != UDI_OK) {
		udi_pio_unmap(d->isr);
		udi_channel_close(d->irq);
		stopped(&d->a, st);
		return;
	}
	d->attached = 1;
	udi_cb_alloc(credit, UDI_GCB(d->bus), INTERRUPT, d->irq);
}

static void attach(udi_cb_t *cb, udi_cb_t *new_cb)
{
	udi_intr_attach_cb_t *req = UDI_MCB(new_cb, udi_intr_attach_cb_t);
	new_cb->context = cb->context;
	req->interrupt_idx = 0;
	req->min_event_pend = 2;
	req->preprocessing_handle = ((struct device *)cb->context)->isr;
	udi_intr_attach_req(req);
}

static void spawned(udi_cb_t *cb, udi_channel_t ch)
{
	struct device *d = cb->context;
	d->irq = ch;
	udi_cb_alloc(attach, cb, ATTACH, cb->channel);
}

/* I2C3 has a dedicated IRQ. Wake the serialized adapter without
 * sampling SL_STATUS here. A second read may lose the address indication.
 * Leave the last event credit and overrun path to the timer fallback. */
static udi_pio_trans_t isr[] = {
	{UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, UDI_INTR_NO_EVENT},
	{UDI_PIO_BRANCH, 0, 4},
	{UDI_PIO_LABEL, 0, 1},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0},
	{UDI_PIO_LABEL, 0, 2}, {UDI_PIO_LABEL, 0, 3},
	{UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, UDI_INTR_UNCLAIMED},
	{UDI_PIO_LABEL, 0, 4},
	{UDI_PIO_LOAD_IMM + UDI_PIO_R1, UDI_PIO_2BYTE, 0},
	{UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_R0},
	{UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0}
};

static void mapped(udi_cb_t *cb, udi_pio_handle_t map)
{
	struct device *d = cb->context;
	d->isr = map;
	if (map == UDI_NULL_PIO_HANDLE)
		stopped(&d->a, UDI_STAT_CANNOT_BIND);
	else
		udi_channel_spawn(spawned, cb, cb->channel, 0, 3, d);
}

static void acquired(struct tg_line *l, udi_status_t st, unsigned value)
{
	struct device *d = ((struct request_line *)l)->dev;
	udi_cb_t *cb = UDI_GCB(d->bus);
	(void)value;
	if (st != UDI_OK)
		stopped(&d->a, st);
	else
		udi_pio_map(mapped, cb, 0, 0, 0x100, isr, sizeof isr / sizeof isr[0],
		            UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void allocated(udi_cb_t *cb, udi_cb_t *new_cb)
{
	struct device *d = cb->context;
	udi_status_t st;
	d->cb[d->allocated++] = new_cb;
	if (d->allocated < 3) {
		udi_cb_alloc(allocated, cb, WORK, cb->channel);
		return;
	}
	d->gpio.regset = 1;
	d->pv.dev = d;
	st = tg_acquire(&d->gpio, &d->pv.line, new_cb, 21 * 8 + 2, 1, 1, 0, acquired);
	if (st != UDI_OK)
		stopped(&d->a, st);
}

static const struct {
	const char *name;
	udi_ubit32_t value;
	int wide;
} attrs[] = {
	{"plat_reg0_base", 0x7000c500UL, 1}, {"plat_reg0_size", 0x100, 0},
	{"plat_reg1_base", 0x6000d000UL, 1}, {"plat_reg1_size", 0x1000, 0},
	{"plat_clock_frequency", 640000, 0}, {"plat_nirq", 1, 0}
};

static void got(udi_cb_t *cb, udi_instance_attr_type_t type, udi_size_t len)
{
	struct device *d = cb->context;
	unsigned i = d->index;
	if ((attrs[i].wide ?
	     type != UDI_ATTR_ARRAY8 || len != 8 || UDI_ATTR32_GET(d->attr + 4) :
	     type != UDI_ATTR_UBIT32 || len != 4) ||
	    (UDI_ATTR32_GET(d->attr) != attrs[i].value &&
	     !(attrs[i].value == 640000 && UDI_ATTR32_GET(d->attr) == 639053))) {
		udi_debug_printf("nvec: missing or invalid %s\n", attrs[i].name);
		finish(d, UDI_STAT_CANNOT_BIND);
		return;
	}
	if (++d->index < sizeof attrs / sizeof attrs[0])
		udi_instance_attr_get(got, cb, attrs[d->index].name, 0, d->attr, 8);
	else if (!now(&d->a))
		finish(d, UDI_STAT_CANNOT_BIND);
	else
		udi_cb_alloc(allocated, cb, WORK, cb->channel);
}

static void bus_event(udi_channel_event_cb_t *ev)
{
	struct device *d = UDI_GCB(ev)->context;
	if (ev->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(ev, UDI_OK);
		return;
	}
	d->event = ev;
	d->bus = UDI_MCB(ev->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_bus_bind_req(d->bus);
}

static void bound(udi_bus_bind_cb_t *b, udi_dma_constraints_t limits,
                  udi_ubit8_t endian, udi_status_t st)
{
	struct device *d = UDI_GCB(b)->context;
	(void)endian;
	udi_dma_constraints_free(limits);
	if (st != UDI_OK)
		finish(d, st);
	else
		udi_instance_attr_get(got, UDI_GCB(b), attrs[0].name, 0, d->attr, 8);
}

static void unbound(udi_bus_bind_cb_t *b)
{
	struct device *d = UDI_GCB(b)->context;
	udi_mgmt_cb_t *m = d->unbinding;
	d->bus = NULL;
	d->unbinding = NULL;
	udi_devmgmt_ack(m, 0, d->error);
}

static void irq_channel(udi_channel_event_cb_t *ev)
{
	udi_channel_event_complete(ev, UDI_OK);
}

static void irq(udi_intr_event_cb_t *cb, udi_ubit8_t flags)
{
	struct device *d = UDI_GCB(cb)->context;
	(void)flags;
	if (d->running)
		nvec_irq(&d->a);
	udi_intr_event_rdy(cb);
}

static void usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void path_allocated(udi_cb_t *cb, udi_buf_path_t path)
{
	struct device *d = cb->context;
	d->path = path;
	d->power_bound = 1;
	udi_gio_bind_ack(UDI_MCB(cb, udi_gio_bind_cb_t), NVEC_POWER_BYTES, 0, UDI_OK);
}

static void bind_power(udi_gio_bind_cb_t *cb)
{
	struct device *d = UDI_GCB(cb)->context;
	if (!d->a.ready || d->power_bound || d->unbinding)
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
	else
		udi_buf_path_alloc(path_allocated, UDI_GCB(cb));
}

static void unbind_power(udi_gio_bind_cb_t *cb)
{
	struct device *d = UDI_GCB(cb)->context;
	if (d->reading) {
		d->closing = cb;
		return;
	}
	d->closing = NULL;
	d->power_bound = 0;
	udi_buf_path_free(d->path);
	d->path = UDI_NULL_BUF_PATH;
	udi_gio_unbind_ack(cb);
}

static void copied(udi_cb_t *cb, udi_buf_t *buf)
{
	struct device *d = cb->context;
	udi_gio_xfer_cb_t *x = UDI_MCB(cb, udi_gio_xfer_cb_t);
	x->data_buf = buf;
	d->reading = 0;
	udi_gio_xfer_ack(x);
	if (d->closing)
		unbind_power(d->closing);
}

static void read_power(udi_gio_xfer_cb_t *cb)
{
	struct device *d = UDI_GCB(cb)->context;
	udi_gio_rw_params_t *rw = cb->tr_params;
	if (cb->op != UDI_GIO_OP_READ)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
	else if (!d->power_bound || !d->a.ready || d->closing)
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
	else if (d->reading)
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else if (!rw || rw->offset_lo || rw->offset_hi || !cb->data_buf ||
	         cb->data_buf->buf_size != NVEC_POWER_BYTES)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else {
		d->reading = 1;
		nvec_power_snapshot(&d->a.core, now(&d->a), d->snapshot);
		udi_buf_write(copied, UDI_GCB(cb), d->snapshot, NVEC_POWER_BYTES,
		              cb->data_buf, 0, NVEC_POWER_BYTES, d->path);
	}
}

static udi_gio_provider_ops_t power = {
	irq_channel, bind_power, unbind_power, read_power, udi_gio_event_res_unused
};

/* Separate write-only GIO child. No OEM writes during enumeration. */
static void bind_led(udi_gio_bind_cb_t *cb)
{
	struct device *d = UDI_GCB(cb)->context;
	if (!d->a.ready || d->led_bound || d->unbinding)
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
	else {
		d->led_bound = 1;
		udi_gio_bind_ack(cb, 1, 0, UDI_OK);
	}
}

static void unbind_led(udi_gio_bind_cb_t *cb)
{
	struct device *d = UDI_GCB(cb)->context;
	if (d->brightness) {
		d->led_closing = cb;
		return;
	}
	d->led_closing = NULL;
	d->led_bound = 0;
	udi_gio_unbind_ack(cb);
}

static void brightness_done(struct nvec_adapter *a, udi_status_t st)
{
	struct device *d = (struct device *)a;
	udi_gio_xfer_cb_t *cb = d->brightness;
	d->brightness = NULL;
	if (st == UDI_STAT_TIMEOUT)
		d->led_failed = 1;
	if (st == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, st);
	if (d->led_closing)
		unbind_led(d->led_closing);
}

static void write_led(udi_gio_xfer_cb_t *cb)
{
	struct device *d = UDI_GCB(cb)->context;
	struct nvec_adapter *a = &d->a;
	udi_gio_rw_params_t *rw = cb->tr_params;
	udi_ubit8_t level;
	static const unsigned char prefix[] = {5, 0x0d, 0x10, 0x45, 0x10};
	if (cb->op != UDI_GIO_OP_WRITE)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_SUPPORTED);
	else if (!a->ready || !d->led_bound || d->led_closing || d->led_failed)
		udi_gio_xfer_nak(cb, UDI_STAT_INVALID_STATE);
	else if (a->control || a->oem_done)
		udi_gio_xfer_nak(cb, UDI_STAT_BUSY);
	else if (!rw || rw->offset_lo || rw->offset_hi || !cb->data_buf ||
	         cb->data_buf->buf_size != 1)
		udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
	else {
		udi_buf_read(cb->data_buf, 0, 1, &level);
		if (level > 8) {
			udi_gio_xfer_nak(cb, UDI_STAT_NOT_UNDERSTOOD);
			return;
		}
		d->brightness = cb;
		a->oem_done = brightness_done;
		udi_memcpy(a->core.led_cmd, prefix, sizeof prefix);
		a->core.led_cmd[5] = level;
		a->core.led = LED_QUEUED;
		nvec_irq(a);
	}
}

static udi_gio_provider_ops_t led = {
	irq_channel, bind_led, unbind_led, write_led, udi_gio_event_res_unused
};

static void enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	struct device *d = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;
	if ((level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
	    && d->a.ready) {
		d->enumerated = 1;
		udi_strcpy(a->attr_name, "input_kinds");
		UDI_ATTR32_SET(a->attr_value, nvec_kinds(&d->a));
		a->attr_length = 4;
		a->attr_type = UDI_ATTR_UBIT32;
		++a;
		udi_strcpy(a->attr_name, "identifier");
		udi_strcpy((char *)a->attr_value, "nvec-keyboard");
		a->attr_length = sizeof "nvec-keyboard";
		a->attr_type = UDI_ATTR_STRING;
		cb->child_ID = 0;
		cb->attr_valid_length = 2;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, 2);
	} else if (level == UDI_ENUMERATE_NEXT && (d->enumerated == 1 || d->enumerated == 2) && d->a.ready) {
		unsigned light = d->enumerated++ == 2;
		udi_strcpy(a->attr_name, "gio_type");
		udi_strcpy((char *)a->attr_value, light ? "paz00-led" : "nvec-power");
		a->attr_length = light ? sizeof "paz00-led" : sizeof "nvec-power";
		a->attr_type = UDI_ATTR_STRING;
		cb->child_ID = light ? 2 : 1;
		cb->attr_valid_length = 1;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, light ? 5 : 4);
	} else
		udi_enumerate_ack(cb, level == UDI_ENUMERATE_RELEASE ?
		                  UDI_ENUMERATE_RELEASED : level == UDI_ENUMERATE_NEXT ?
		                  UDI_ENUMERATE_DONE : UDI_ENUMERATE_FAILED, 0);
}

static void manage(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	struct device *d = UDI_GCB(cb)->context;
	(void)parent;
	if (op == UDI_DMGMT_UNBIND && d->bus) {
		if (d->unbinding || d->event || d->a.bound || d->a.binding || d->power_bound || d->led_bound || d->ending) {
			udi_devmgmt_ack(cb, 0, UDI_STAT_BUSY);
			return;
		}
		d->unbinding = cb;
		if (d->running)
			nvec_close(&d->a);
		else
			udi_bus_unbind_req(d->bus);
		return;
	}
	udi_devmgmt_ack(cb, 0, op == UDI_DMGMT_SUSPEND ?
	                UDI_STAT_NOT_SUPPORTED : UDI_OK);
}

static void cleanup(udi_mgmt_cb_t *cb) { udi_final_cleanup_ack(cb); }
static udi_mgmt_ops_t mgmt = {usage, enumerate, manage, cleanup};
static udi_bus_device_ops_t bus = {bus_event, bound, unbound, attached, detached};
static udi_intr_handler_ops_t intr = {irq_channel, irq};
static udi_ubit8_t flags[10];
static udi_primary_init_t primary = {&mgmt, flags, 0, 2, sizeof(struct device), 0, 0};
static udi_ops_init_t ops[] = {
	{1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags},
	{2, 2, UDI_X_INPUT_PROVIDER_OPS_NUM, sizeof(struct nvec_channel),
	 (udi_ops_vector_t *)&nvec_input_ops, flags},
	{3, 1, UDI_BUS_INTR_HANDLER_OPS_NUM, 0, (udi_ops_vector_t *)&intr, flags},
	{4, 3, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&power, flags},
	{5, 3, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&led, flags},
	{0}
};
static udi_cb_init_t cbs[] = {
	{BUS, 1, UDI_BUS_BIND_CB_NUM, 0, 0, NULL},
	{WORK, 0, 0, TG_SCRATCH, 0, NULL},
	{EVENT, 2, UDI_X_INPUT_EVENT_CB_NUM, 0, 0, NULL},
	{ATTACH, 1, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL},
	{INTERRUPT, 1, UDI_BUS_INTR_EVENT_CB_NUM, 0, 0, NULL},
	{DETACH, 1, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL},
	{0}
};
udi_init_t udi_init_info = {&primary, NULL, ops, cbs, NULL, NULL};
