/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* A driver whose device is a piece of the kernel's memory. It writes and reads registers of
 * each size, in both byte orders, and the kernel looks at the bytes. A third set of registers
 * wants a pause before each access. */
#define UDI_VERSION 0x101
#define UDI_PHYSIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>

typedef struct {
	udi_init_context_t init;
	udi_channel_event_cb_t *event;
	unsigned step;
} region_t;

#define R0 UDI_PIO_R0
#define R1 UDI_PIO_R1
static udi_pio_trans_t sizes[] = {
	{ UDI_PIO_LOAD_IMM + R0, UDI_PIO_8BYTE, 0x0201 }, { UDI_PIO_LOAD_IMM + R0, UDI_PIO_8BYTE, 0x0403 },
	{ UDI_PIO_LOAD_IMM + R0, UDI_PIO_8BYTE, 0x0605 }, { UDI_PIO_LOAD_IMM + R0, UDI_PIO_8BYTE, 0x0807 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_1BYTE, 0 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_2BYTE, 2 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_4BYTE, 4 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_8BYTE, 8 },
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, UDI_PIO_4BYTE, 16 },	/* the kernel wrote 11 22 33 44 */
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, UDI_PIO_1BYTE, 20 },	/* the lowest part of it */
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, UDI_PIO_2BYTE, 16 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R1, UDI_PIO_1BYTE, 21 },
	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }
};
static udi_pio_trans_t pauses[] = {
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_1BYTE, 0 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_1BYTE, 1 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_1BYTE, 2 },
	{ UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_1BYTE, 3 },
	{ UDI_PIO_DELAY, 0, 50000 },
	{ UDI_PIO_DELAY, 0, 50000 },
	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }
};

static udi_pio_map_call_t mapped;

static void
done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	region_t *r = gcb->context;

	(void)buf;
	(void)status;
	(void)result;
	if (r->step == 0)
		udi_pio_map(mapped, gcb, 0, 0, 32, sizes, sizeof sizes / sizeof sizes[0],
			    UDI_PIO_LITTLE_ENDIAN, 0, 0);
	else if (r->step == 1)
		udi_pio_map(mapped, gcb, 0, 32, 32, sizes, sizeof sizes / sizeof sizes[0],
			    UDI_PIO_BIG_ENDIAN, 0, 0);
	else if (r->step == 2)
		udi_pio_map(mapped, gcb, 0, 64, 32, pauses, sizeof pauses / sizeof pauses[0],
			    UDI_PIO_LITTLE_ENDIAN, 25000, 0);
	else
		udi_bus_bind_req(UDI_MCB(gcb, udi_bus_bind_cb_t));
	r->step++;
}

static void
mapped(udi_cb_t *gcb, udi_pio_handle_t handle)
{
	udi_pio_trans(done, gcb, handle, 0, NULL, NULL);
}

static void
event(udi_channel_event_cb_t *cb)
{
	region_t *r = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	r->event = cb;
	done(cb->params.parent_bound.bind_cb, NULL, UDI_OK, 0);
}

static void
bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints, udi_ubit8_t endian, udi_status_t status)
{
	region_t *r = UDI_GCB(cb)->context;

	(void)endian;
	udi_dma_constraints_free(constraints);
	udi_channel_event_complete(r->event, status);
}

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
static udi_ubit8_t flags[5];
static udi_primary_init_t primary = { &mgmt, flags, 0, 0, sizeof(region_t), 0, 0 };
static udi_ops_init_t ops[] = {
	{ 1, 1, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus, flags }, { 0 }
};
static udi_cb_init_t cbs[] = { { 1, 1, UDI_BUS_BIND_CB_NUM, 0, 0, NULL }, { 0 } };
udi_init_t udi_init_info = { &primary, NULL, ops, cbs, NULL, NULL };
