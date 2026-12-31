/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A driver with the mistake that beginners make most: it never says that its bind is done.
 * One of its devices also has a timer that goes on for ever, and one an interrupt. */
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>

typedef struct { udi_init_context_t init; udi_channel_t interrupts; } region_t;

static void
again(udi_cb_t *gcb)
{
	udi_time_t second;

	second.seconds = 1;
	second.nanoseconds = 0;
	udi_timer_start(again, gcb, second);
}

static void
got_id(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t size)
{
	udi_ubit32_t *id = gcb->scratch;

	(void)type;
	(void)size;
	if (*id == 0x0998)
		again(gcb);
	else if (*id == 0x0997)
		udi_bus_bind_req(UDI_MCB(gcb, udi_bus_bind_cb_t));
	/* and here nothing follows */
}

static void
event(udi_channel_event_cb_t *cb)
{
	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	udi_instance_attr_get(got_id, cb->params.parent_bound.bind_cb, "pci_device_id", 0,
			      cb->params.parent_bound.bind_cb->scratch, 4);
}

static void
got_attach(udi_cb_t *gcb, udi_cb_t *cb)
{
	udi_intr_attach_cb_t *attach = UDI_MCB(cb, udi_intr_attach_cb_t);

	(void)gcb;
	attach->interrupt_idx = 0;
	attach->min_event_pend = 2;
	attach->preprocessing_handle = UDI_NULL_PIO_HANDLE;
	udi_intr_attach_req(attach);
}

static void
got_channel(udi_cb_t *gcb, udi_channel_t channel)
{
	region_t *r = gcb->context;

	r->interrupts = channel;
	udi_cb_alloc(got_attach, gcb, 2, gcb->channel);
}

static void
bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints, udi_ubit8_t endian, udi_status_t status)
{
	udi_cb_t *gcb = UDI_GCB(cb);

	udi_dma_constraints_free(constraints);
	(void)endian;
	if (status == UDI_OK)
		udi_channel_spawn(got_channel, gcb, gcb->channel, 0, 2, gcb->context);
}

static void
interrupt_channel_event(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void interrupt(udi_intr_event_cb_t *cb, udi_ubit8_t flags) { (void)cb; (void)flags; }

static void unbind_ack(udi_bus_bind_cb_t *cb) { (void)cb; }
static void intr_ack(udi_intr_attach_cb_t *cb, udi_status_t status) { (void)cb; (void)status; }
static void detach_ack(udi_intr_detach_cb_t *cb) { (void)cb; }

static void
usage(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_enumerate_ack(cb, UDI_ENUMERATE_LEAF, 0);
}

static void
management(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	(void)op;
	(void)parent;
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void cleanup(udi_mgmt_cb_t *cb) { udi_final_cleanup_ack(cb); }

static udi_mgmt_ops_t mgmt = { usage, enumerate, management, cleanup };
static udi_bus_device_ops_t bus = { event, bind_ack, unbind_ack, intr_ack, detach_ack };
static udi_intr_handler_ops_t interrupts = { interrupt_channel_event, interrupt };
static udi_ubit8_t flags[5];
static udi_primary_init_t primary = { &mgmt, flags, 0, 0, sizeof(region_t), 0, 0 };
static udi_ops_init_t ops[] = {
	{ 1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags },
	{ 2, 1, UDI_BUS_INTR_HANDLER_OPS_NUM, 0, (udi_ops_vector_t *)&interrupts, flags }, { 0 }
};
static udi_cb_init_t cbs[] = {
	{ 1, 1, UDI_BUS_BIND_CB_NUM, 16, 0, NULL }, { 2, 1, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL }, { 0 }
};
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
