/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See usbdev.txt. It runs in one thread with the main loop, so pc_bus_* below
 * share its variables with the driver code. */
#include <udi_env.h>
#define UDI_PHYSIO_VERSION 0x101
#define UDI_USBDI_VERSION 0x091
#include <udi_physio.h>
#include <udi_usbdi.h>
#include <string.h>
#include "region_callback.h"
#include "qtest.h"
#include "../usb.h"
#include "bus.h"

enum { OPS_CHILD = 1, OPS_BUS };
enum { CB_BUS = 1, CB_EVENT };
#define PARKED 32

static udi_cb_t *bound_cb;
static udi_buf_path_t path;
static udi_bus_bind_cb_t *bus_cb;
static udi_enumerate_cb_t *new_cb;		/* waits for a new child */
static udi_usbdi_event_cb_t *event_cb;
static udi_usbdi_xfer_cb_t *parked[PARKED];	/* IN transfers, in order */
static unsigned n_parked;
static udi_usbdi_xfer_cb_t *sent_out[PARKED];	/* OUT transfers that the driver does not yet know the end of */
static unsigned n_sent_out;
static bool plugged, reported, refused, busy;
static uint8_t data[65536 + 512];

/* ---- where a transfer came from ------------------------------------------------ */

/* The wrapper around the driver has this: the table entry it works on, or NULL. */
const void *pc_where(void *context);
extern udi_usbdi_xfer_req_op_t __real_udi_usbdi_xfer_req, __wrap_udi_usbdi_xfer_req;
static struct { udi_usbdi_xfer_cb_t *cb; struct pc_trace trace; } sent[PARKED];
static unsigned next_sent;

/* The driver calls this: note its stack, for when the transfer arrives below. */
void __wrap_udi_usbdi_xfer_req(udi_usbdi_xfer_cb_t *cb)
{
	unsigned i;

	for (i = 0; i < PARKED && sent[i].cb != cb; i++)
		;
	if (i == PARKED)
		i = next_sent++ % PARKED;
	sent[i].cb = cb;
	pc_trace_take(&sent[i].trace);
	sent[i].trace.data = cb->ep_addr ? NULL : pc_where(UDI_GCB(cb)->context);
	__real_udi_usbdi_xfer_req(cb);
}

static const struct pc_trace *trace_of(udi_usbdi_xfer_cb_t *cb)
{
	unsigned i;

	for (i = 0; i < PARKED; i++)
		if (sent[i].cb == cb)
			return &sent[i].trace;
	return NULL;
}

/* ---- transfers -------------------------------------------------------------------- */

static void answer(udi_usbdi_xfer_cb_t *cb, int result)
{
	static const udi_ubit8_t code[] = { UDI_USB_OK, UDI_USB_STALL, UDI_USB_TIMEOUT, UDI_USB_ERROR,
					    UDI_USB_NO_DEVICE };

	cb->result = code[result];
	if (!result && cb->flags & UDI_USBDI_XFER_IN && cb->actual < cb->length)
		cb->result = cb->flags & UDI_USBDI_XFER_SHORT_OK ? UDI_USB_OK : UDI_USB_SHORT;
	udi_usbdi_xfer_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
}

static void data_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	udi_usbdi_xfer_cb_t *cb = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);

	cb->data_buf = buf;
	busy = false;
	answer(cb, PC_USB_OK);
}

/* data has cb->actual bytes for an IN transfer. */
static void answer_data(udi_usbdi_xfer_cb_t *cb)
{
	if (cb->data_buf)
		udi_buf_free(cb->data_buf);
	cb->data_buf = NULL;
	busy = true;
	udi_buf_write(data_written, UDI_GCB(cb), data, cb->actual, NULL, 0, 0, path);
}

static void xfer_req(udi_usbdi_xfer_cb_t *cb)
{
	unsigned actual = 0;
	int result;

	if (cb->length > 65536)
		pc_fatal("a transfer of %u bytes", (unsigned)cb->length);
	cb->actual = 0;
	if (cb->ep_addr && cb->flags & UDI_USBDI_XFER_IN) {
		if (n_parked == PARKED)
			pc_fatal("too many IN transfers");
		parked[n_parked++] = cb;
		return;
	}
	if (!(cb->flags & UDI_USBDI_XFER_IN) && cb->length)
		udi_buf_read(cb->data_buf, 0, cb->length, data);
	pc_trace = trace_of(cb);
	if (cb->ep_addr) {
		result = pc_usb_out(cb->ep_addr, data, cb->length, cb->timeout_ms);
		actual = result ? 0 : cb->length;
	} else {
		result = pc_usb_control(cb->setup, data, cb->timeout_ms, &actual);
	}
	pc_trace = NULL;
	cb->actual = actual;
	if (cb->ep_addr) {		/* it ends when nothing else goes on, so several wait at a time */
		if (n_sent_out == PARKED)
			pc_fatal("too many OUT transfers");
		cb->result = (udi_ubit8_t)result;
		sent_out[n_sent_out++] = cb;
		return;
	}
	if (!result && cb->flags & UDI_USBDI_XFER_IN)
		answer_data(cb);
	else
		answer(cb, result);
}

static void out_done(udi_cb_t *gcb)
{
	udi_usbdi_xfer_cb_t *cb = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);

	answer(cb, cb->result);
}

static udi_usbdi_xfer_cb_t *next_sent_out(void)
{
	udi_usbdi_xfer_cb_t *cb = sent_out[0];

	n_sent_out--;
	memmove(&sent_out[0], &sent_out[1], n_sent_out * sizeof sent_out[0]);
	return cb;
}

static udi_usbdi_xfer_cb_t *unpark(unsigned i)
{
	udi_usbdi_xfer_cb_t *cb = parked[i];

	n_parked--;
	memmove(&parked[i], &parked[i + 1], (n_parked - i) * sizeof parked[0]);
	return cb;
}

static void in_done(udi_cb_t *gcb)
{
	udi_usbdi_xfer_cb_t *cb = UDI_MCB(gcb, udi_usbdi_xfer_cb_t);

	if (cb->result) {
		busy = false;
		answer(cb, cb->result);
	} else {
		answer_data(cb);
	}
}

int pc_bus_poll(void)
{
	udi_usbdi_xfer_cb_t *cb;
	unsigned i, actual;
	int result;

	if (n_sent_out) {
		region_callback(UDI_GCB(next_sent_out()), out_done);
		return 1;
	}
	for (i = 0; !busy && i < n_parked; i++) {
		cb = parked[i];
		if (!pc_usb_in(cb->ep_addr, data, cb->length, cb->timeout_ms, &actual, &result))
			continue;
		unpark(i);
		cb->actual = actual;
		cb->result = (udi_ubit8_t)result;
		busy = true;
		region_callback(UDI_GCB(cb), in_done);
		return 1;
	}
	return 0;
}

static void pipe_req(udi_usbdi_pipe_cb_t *cb)
{
	unsigned i, some = 0;

	if (cb->op == UDI_USBDI_PIPE_ABORT) {
		while (n_sent_out && sent_out[0]->ep_addr == cb->ep_addr)
			out_done(UDI_GCB(next_sent_out()));
		for (i = 0; i < n_parked;) {
			udi_usbdi_xfer_cb_t *x = parked[i];

			if (x->ep_addr != cb->ep_addr) {
				i++;
				continue;
			}
			if (!some++)
				pc_log("ABORT %02x", cb->ep_addr);
			unpark(i);
			x->result = UDI_USB_ABORTED;
			udi_usbdi_xfer_ack(x, UDI_STAT_ABORTED);
		}
	} else if (cb->op == UDI_USBDI_PIPE_CLEAR_HALT) {
		pc_usb_clear_halt(cb->ep_addr);
	} else {
		pc_log("RESET");
	}
	cb->result = pc_usb_gone ? UDI_USB_NO_DEVICE : UDI_USB_OK;
	udi_usbdi_pipe_ack(cb, UDI_USB_RESULT_STATUS(cb->result));
}

static void intfc_req(udi_usbdi_intfc_cb_t *cb)
{
	bool known = cb->op == UDI_USBDI_INTFC_OPEN || cb->op == UDI_USBDI_INTFC_CLOSE;

	cb->result = known ? UDI_USB_OK : UDI_USB_ERROR;
	udi_usbdi_intfc_ack(cb, known ? UDI_OK : UDI_STAT_NOT_SUPPORTED);
}

/* ---- bind, unbind --------------------------------------------------------------- */

static void child_event(udi_channel_event_cb_t *cb)
{
	if (cb->event == UDI_CHANNEL_CLOSED) {
		refused = true;
		if (event_cb)
			udi_cb_free(UDI_GCB(event_cb));
		event_cb = NULL;
	}
	udi_channel_event_complete(cb, UDI_OK);
}

static void event_allocated(udi_cb_t *gcb, udi_cb_t *made)
{
	udi_usbdi_bind_cb_t *cb = UDI_MCB(gcb, udi_usbdi_bind_cb_t);

	event_cb = UDI_MCB(made, udi_usbdi_event_cb_t);
	cb->meta_version = UDI_USBDI_VERSION;
	cb->max_req = 0;
	cb->n_ind = 1;
	cb->instance_flags = UDI_X_INST_REMOVABLE;
	cb->speed = (udi_ubit8_t)pc_usb_speed;
	cb->intfc_num = pc_usb_config[9 + 2];
	cb->alt_setting = pc_usb_config[9 + 3];
	cb->address = 1;
	cb->max_xfer = 65536;
	cb->max_ctrl = 4096;
	cb->max_isoc_pkts = 0;
	cb->reserved = 0;
	udi_usbdi_bind_ack(cb, UDI_OK);
}

static void descriptors_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	UDI_MCB(gcb, udi_usbdi_bind_cb_t)->desc_buf = buf;
	udi_cb_alloc(event_allocated, gcb, CB_EVENT, gcb->channel);
}

static void bind_req(udi_usbdi_bind_cb_t *cb)
{
	memcpy(data, pc_usb_device, sizeof pc_usb_device);
	memcpy(data + sizeof pc_usb_device, pc_usb_config, pc_usb_config_size);
	udi_buf_write(descriptors_written, UDI_GCB(cb), data, sizeof pc_usb_device + pc_usb_config_size, NULL, 0, 0,
		      path);
}

static void unbind_req(udi_usbdi_bind_cb_t *cb)
{
	if (n_parked)
		pc_fatal("the driver unbinds with %u transfers out", n_parked);
	refused = true;
	udi_usbdi_unbind_ack(cb);
}

static void event_res(udi_usbdi_event_cb_t *cb) { event_cb = cb; }

static void send_detached(udi_cb_t *gcb)
{
	udi_usbdi_event_cb_t *cb = UDI_MCB(gcb, udi_usbdi_event_cb_t);

	event_cb = NULL;
	cb->event = UDI_USBDI_EV_DETACHED;
	cb->flags = 0;
	udi_usbdi_event_ind(cb);
}

/* ---- the child ------------------------------------------------------------------- */

static void add_u32(udi_enumerate_cb_t *cb, const char *name, udi_ubit32_t value)
{
	udi_instance_attr_list_t *a = &cb->attr_list[cb->attr_valid_length++];

	udi_strcpy(a->attr_name, name);
	UDI_ATTR32_SET(a->attr_value, value);
	a->attr_length = sizeof(udi_ubit32_t);
	a->attr_type = UDI_ATTR_UBIT32;
}

static void add_string(udi_enumerate_cb_t *cb, const char *name, const char *value)
{
	udi_instance_attr_list_t *a = &cb->attr_list[cb->attr_valid_length++];

	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

#define ATTRIBUTES 14
static void report_child(udi_enumerate_cb_t *cb)
{
	const uint8_t *d = pc_usb_device, *i = pc_usb_config + 9;

	reported = true;
	cb->attr_valid_length = 0;
	add_u32(cb, "usb_vendor_id", (udi_ubit32_t)(d[8] | d[9] << 8));
	add_u32(cb, "usb_product_id", (udi_ubit32_t)(d[10] | d[11] << 8));
	add_u32(cb, "usb_release", (udi_ubit32_t)(d[12] | d[13] << 8));
	add_u32(cb, "usb_dev_class", d[4]);
	add_u32(cb, "usb_dev_subclass", d[5]);
	add_u32(cb, "usb_dev_protocol", d[6]);
	add_u32(cb, "usb_intfc_number", i[2]);
	add_u32(cb, "usb_intfc_class", i[5]);
	add_u32(cb, "usb_intfc_subclass", i[6]);
	add_u32(cb, "usb_intfc_protocol", i[7]);
	add_u32(cb, "usb_address", 1);
	add_u32(cb, "usb_speed", (udi_ubit32_t)pc_usb_speed);
	add_string(cb, "identifier", "script");
	add_string(cb, "address_locator", "1.0");
	cb->child_ID = 1;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_CHILD);
}

static void report_new(udi_cb_t *gcb) { report_child(UDI_MCB(gcb, udi_enumerate_cb_t)); }

static void enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
	case UDI_ENUMERATE_NEXT:
		if (plugged && !reported)
			report_child(cb);
		else
			udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		break;
	case UDI_ENUMERATE_NEW:
		new_cb = cb;
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		break;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
	}
}

/* ---- for the class file ----------------------------------------------------------- */

void pc_bus_plug(void)
{
	udi_enumerate_cb_t *cb = new_cb;

	plugged = true;
	if (!cb)
		pc_fatal("the environment has not asked for new devices");
	new_cb = NULL;
	region_callback(UDI_GCB(cb), report_new);
}

int pc_bus_refused(void) { return refused; }

void pc_bus_unplug(void)
{
	pc_usb_gone = 1;
	/* The transfers that wait end first, from pc_bus_poll. */
	QT_WAIT(!n_parked && !n_sent_out && !busy && !qt_poll() && !pc_bus_poll(), 1000);
	if (event_cb)
		region_callback(UDI_GCB(event_cb), send_detached);
}

/* ---- the bus above and the tables ----------------------------------------------------- */

static void path_allocated(udi_cb_t *gcb, udi_buf_path_t made)
{
	(void)gcb;
	path = made;
	udi_bus_bind_req(bus_cb);
}

static void bus_event(udi_channel_event_cb_t *cb)
{
	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	bound_cb = UDI_GCB(cb);
	bus_cb = UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t);
	udi_buf_path_alloc(path_allocated, bound_cb);
}

static void bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints, udi_ubit8_t endianness,
			 udi_status_t status)
{
	(void)cb;
	(void)endianness;
	udi_dma_constraints_free(constraints);
	udi_channel_event_complete(UDI_MCB(bound_cb, udi_channel_event_cb_t), status);
}

static void bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	udi_mgmt_cb_t *m = UDI_GCB(cb)->initiator_context;

	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(m, 0, UDI_OK);
}

static void usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	(void)parent;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (new_cb)
		udi_enumerate_ack(new_cb, UDI_ENUMERATE_FAILED, 0);
	new_cb = NULL;
	UDI_GCB(bus_cb)->initiator_context = cb;
	udi_bus_unbind_req(bus_cb);
}

static void final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_buf_path_free(path);
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt_ops = { usage_ind, enumerate_req, devmgmt_req, final_cleanup_req };
static udi_usbdi_provider_ops_t child_ops = {
	child_event, bind_req, unbind_req, intfc_req, xfer_req, pipe_req, event_res
};
static udi_bus_device_ops_t bus_ops = {
	bus_event, bus_bind_ack, bus_unbind_ack, udi_intr_attach_ack_unused, udi_intr_detach_ack_unused
};
static const udi_ubit8_t flags[8] = { 0 };
static udi_primary_init_t primary_init = { &mgmt_ops, flags, 0, ATTRIBUTES, sizeof(udi_init_context_t), 0, 0 };
static udi_ops_init_t ops_init[] = {
	{ OPS_CHILD, 1, UDI_USBDI_PROVIDER_OPS_NUM, sizeof(udi_child_chan_context_t), (udi_ops_vector_t *)&child_ops,
	  flags },
	{ OPS_BUS, 2, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus_ops, flags },
	{ 0 }
};
static udi_cb_init_t cb_init[] = {
	{ CB_BUS, 2, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_EVENT, 1, UDI_USBDI_EVENT_CB_NUM, 0, 0, NULL },
	{ 0 }
};
udi_init_t udi_init_info = { &primary_init, NULL, ops_init, cb_init, NULL, NULL };
