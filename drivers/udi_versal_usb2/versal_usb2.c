/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The wrapper of the USB 2.0 controller in AMD's Versal: bus settings around
 * a DWC_usb3, which is a node of its own with drivers/udi_xhci. Binding sets
 * what that driver relies on: little-endian registers and descriptors, and a
 * controller that may master the bus. The node has no interrupt, so the
 * wrapper's own stays masked, and its two errors are read on request.
 * Unbinding leaves the settings alone, as the controller may be in use.
 *
 * Parent: a platform node, register set 0. Child: one udi_gio client with the
 * operations of versal_usb2_gio.h.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "versal_usb2_gio.h"

#define META_BUS	1
#define META_GIO	2
#define OPS_BUS		1
#define OPS_GIO		2
#define CB_BIND		1
#define CB_GCB		2

#define BUS_FILTER	0x30
#define PORT		0x34
#define JITTER_ADJUST	0x38
#define BIGENDIAN	0x40
#define COHERENCY	0x44
#define XHC_BME		0x48	/* bit 0: the controller may master the bus */
#define IR_STATUS	0x64	/* write 1 to clear */
#define IR_MASK		0x68
#define IR_DISABLE	0x70	/* sets bits of IR_MASK */
#define REGS_LEN	0x74

/* The memory of a transaction: what it reads, in the order of VUSB2_OP_STATUS,
 * then the word it writes. */
#define M_BIGENDIAN	12
#define M_BME		20
#define M_MASK		28
#define M_ARG		VUSB2_STATUS_SIZE
#define MEMSIZE		(M_ARG + 4)

#define B4		UDI_PIO_4BYTE
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, (v) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define SAVE(reg, mem)	{ UDI_PIO_IN + UDI_PIO_DIRECT + UDI_PIO_R1, B4, (reg) }, IMM(UDI_PIO_R6, mem), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + UDI_PIO_R6, B4, UDI_PIO_R1 }
#define SAVE_ALL	SAVE(BUS_FILTER, 0), SAVE(PORT, 4), SAVE(JITTER_ADJUST, 8), SAVE(BIGENDIAN, M_BIGENDIAN), \
			SAVE(COHERENCY, 16), SAVE(XHC_BME, M_BME), SAVE(IR_STATUS, 24), SAVE(IR_MASK, M_MASK)
#define ARG(r)		IMM(UDI_PIO_R6, M_ARG), { UDI_PIO_LOAD + UDI_PIO_MEM + UDI_PIO_R6, B4, (r) }
#define END		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }

#define L_START		1
#define L_READ		2
#define L_CLEAR		3
#define L_COHERENCY	4
static udi_pio_trans_t usb2_list[] = {
	{ UDI_PIO_LABEL, 0, L_START },
	IMM(UDI_PIO_R0, VUSB2_ERRORS), OUT(UDI_PIO_R0, IR_DISABLE), OUT(UDI_PIO_R0, IR_STATUS),
	IMM(UDI_PIO_R0, 0), OUT(UDI_PIO_R0, BIGENDIAN),
	IMM(UDI_PIO_R0, 1), OUT(UDI_PIO_R0, XHC_BME),
	SAVE_ALL,
	END,

	{ UDI_PIO_LABEL, 0, L_READ },
	SAVE_ALL,
	END,

	{ UDI_PIO_LABEL, 0, L_CLEAR },
	ARG(UDI_PIO_R0), OUT(UDI_PIO_R0, IR_STATUS),
	SAVE_ALL,
	END,

	{ UDI_PIO_LABEL, 0, L_COHERENCY },
	ARG(UDI_PIO_R0), OUT(UDI_PIO_R0, COHERENCY),
	SAVE_ALL,
	END
};

typedef struct {
	udi_init_context_t init_context;
	udi_cb_t	*event;		/* the bind to answer */
	udi_bus_bind_cb_t *bus;
	udi_cb_t	*gcb;		/* for register transactions */
	udi_pio_handle_t pio;
	udi_ubit8_t	*mem;
	udi_ubit8_t	attr[4];
	udi_boolean_t	up;
	udi_gio_xfer_cb_t *xfer;	/* under way */
	udi_gio_bind_cb_t *leaving;	/* the client's unbind, after that */
	udi_mgmt_cb_t	*unbind;
} wrapper_t;

static udi_ubit32_t
word(const wrapper_t *p, unsigned offset)
{
	udi_ubit32_t v;

	udi_memcpy(&v, p->mem + offset, 4);
	return v;
}

static void
run(wrapper_t *p, udi_index_t label, udi_pio_trans_call_t *done)
{
	udi_pio_trans(done, p->gcb, p->pio, label, NULL, p->mem);
}

/* ---- unbind --------------------------------------------------------------- */

static void
release(wrapper_t *p)
{
	if (p->gcb != NULL)
		udi_cb_free(p->gcb);
	if (p->mem != NULL)
		udi_mem_free(p->mem);
	if (!UDI_HANDLE_IS_NULL(p->pio, udi_pio_handle_t))
		udi_pio_unmap(p->pio);
	p->gcb = NULL;
	p->mem = NULL;
	p->pio = UDI_NULL_PIO_HANDLE;
	udi_bus_unbind_req(p->bus);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	wrapper_t *p = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *unbind = p->unbind;

	p->unbind = NULL;
	p->bus = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(unbind, 0, UDI_OK);
}

/* What waited for the end of a transaction. */
static void
idle(wrapper_t *p)
{
	udi_gio_bind_cb_t *leaving = p->leaving;

	if (p->xfer != NULL)
		return;
	if (leaving != NULL) {
		p->leaving = NULL;
		udi_gio_unbind_ack(leaving);
	}
	if (p->unbind != NULL) {
		p->up = FALSE;
		release(p);
	}
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	wrapper_t *p = UDI_GCB(cb)->context;

	(void)parent;
	if (op != UDI_DMGMT_UNBIND || p->bus == NULL || p->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	p->unbind = cb;
	idle(p);
}

/* ---- the client ------------------------------------------------------------- */

static void
gio_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	wrapper_t *p = UDI_GCB(cb)->context;

	udi_gio_bind_ack(cb, 0, 0, p->up ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	wrapper_t *p = UDI_GCB(cb)->context;

	p->leaving = cb;
	idle(p);
}

static void
finish(wrapper_t *p, udi_status_t status)
{
	udi_gio_xfer_cb_t *cb = p->xfer;

	p->xfer = NULL;
	if (status == UDI_OK)
		udi_gio_xfer_ack(cb);
	else
		udi_gio_xfer_nak(cb, status);
	idle(p);
}

static void
status_written(udi_cb_t *gcb, udi_buf_t *buf)
{
	wrapper_t *p = gcb->context;

	p->xfer->data_buf = buf;
	finish(p, UDI_OK);
}

static void
xfer_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	wrapper_t *p = gcb->context;
	udi_ubit8_t i;

	(void)buf;
	(void)result;
	if (status != UDI_OK) {
		finish(p, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (word(p, M_BME) == 0xffffffffUL) {
		finish(p, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (p->xfer->op != VUSB2_OP_STATUS) {
		finish(p, UDI_OK);
		return;
	}
	for (i = 0; i < VUSB2_STATUS_SIZE; i += 4) {
		udi_ubit32_t v = word(p, i);

		p->mem[i] = (udi_ubit8_t)v;
		p->mem[i + 1] = (udi_ubit8_t)(v >> 8);
		p->mem[i + 2] = (udi_ubit8_t)(v >> 16);
		p->mem[i + 3] = (udi_ubit8_t)(v >> 24);
	}
	udi_buf_write(status_written, gcb, p->mem, VUSB2_STATUS_SIZE, p->xfer->data_buf, 0, VUSB2_STATUS_SIZE,
		      UDI_NULL_BUF_PATH);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	wrapper_t *p = UDI_GCB(cb)->context;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_index_t label = L_READ;
	udi_status_t refused = UDI_OK;
	udi_ubit8_t arg[4];
	udi_ubit32_t v;

	if (cb->op != VUSB2_OP_STATUS && cb->op != VUSB2_OP_CLEAR && cb->op != VUSB2_OP_COHERENCY) {
		refused = UDI_STAT_NOT_SUPPORTED;
	} else if (p->xfer != NULL) {
		refused = UDI_STAT_BUSY;
	} else if (!p->up || p->unbind != NULL) {
		refused = UDI_STAT_INVALID_STATE;
	} else if (size < (cb->op == VUSB2_OP_STATUS ? VUSB2_STATUS_SIZE : sizeof (arg))) {
		refused = UDI_STAT_NOT_UNDERSTOOD;
	} else if (cb->op != VUSB2_OP_STATUS) {
		udi_buf_read(cb->data_buf, 0, sizeof (arg), arg);
		label = cb->op == VUSB2_OP_CLEAR ? L_CLEAR : L_COHERENCY;
		v = arg[0];
		if (v > (cb->op == VUSB2_OP_CLEAR ? VUSB2_ERRORS : 1) || arg[1] || arg[2] || arg[3])
			refused = UDI_STAT_NOT_UNDERSTOOD;
		else
			udi_memcpy(p->mem + M_ARG, &v, 4);
	}
	if (refused != UDI_OK) {
		udi_gio_xfer_nak(cb, refused);
		return;
	}
	p->xfer = cb;
	run(p, label, xfer_done);
}

/* ---- bind --------------------------------------------------------------------- */

static void
bound(wrapper_t *p, udi_status_t status)
{
	udi_cb_t *event = p->event;

	p->event = NULL;
	p->up = status == UDI_OK;
	udi_channel_event_complete(UDI_MCB(event, udi_channel_event_cb_t), status);
}

/* There is no ID. The settings must have been taken. */
static void
started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	wrapper_t *p = gcb->context;

	(void)buf;
	(void)result;
	if (status != UDI_OK || word(p, M_BIGENDIAN) != 0 || word(p, M_BME) != 1 ||
	    (word(p, M_MASK) & VUSB2_ERRORS) != VUSB2_ERRORS) {
		udi_debug_printf("versal_usb2: endianness 0x%08x, bus master 0x%08x, mask 0x%08x: no wrapper\n",
				 word(p, M_BIGENDIAN), word(p, M_BME), word(p, M_MASK));
		bound(p, UDI_STAT_HW_PROBLEM);
		return;
	}
	bound(p, UDI_OK);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	wrapper_t *p = gcb->context;

	new_cb->context = p;
	p->gcb = new_cb;
	run(p, L_START, started);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	wrapper_t *p = gcb->context;

	p->mem = mem;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, gcb->channel);
}

static void
got_pio(udi_cb_t *gcb, udi_pio_handle_t pio)
{
	wrapper_t *p = gcb->context;

	p->pio = pio;
	udi_mem_alloc(got_mem, gcb, MEMSIZE, 0);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	wrapper_t *p = gcb->context;

	if (type == UDI_ATTR_UBIT32 && length == 4 && UDI_ATTR32_GET(p->attr) < REGS_LEN) {
		bound(p, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(got_pio, gcb, 0, 0, REGS_LEN, usb2_list, sizeof (usb2_list) / sizeof (usb2_list[0]),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bus_event_ind(udi_channel_event_cb_t *cb)
{
	wrapper_t *p = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	p->event = UDI_GCB(cb);
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints, udi_ubit8_t endianness, udi_status_t status)
{
	wrapper_t *p = UDI_GCB(cb)->context;

	(void)endianness;
	if (status != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bound(p, status);
		return;
	}
	udi_dma_constraints_free(constraints);
	p->bus = cb;
	udi_instance_attr_get(got_size, UDI_GCB(cb), "plat_reg0_size", 0, p->attr, sizeof (p->attr));
}

static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t status)
{
	(void)status;
	udi_cb_free(UDI_GCB(cb));	/* never asked for */
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management -------------------------------------------------------------- */

static void
attribute(udi_enumerate_cb_t *cb, const char *name, const char *value)
{
	udi_instance_attr_list_t *a = &cb->attr_list[cb->attr_valid_length++];

	udi_strcpy(a->attr_name, name);
	udi_strcpy((char *)a->attr_value, value);
	a->attr_length = (udi_ubit8_t)(udi_strlen(value) + 1);
	a->attr_type = UDI_ATTR_STRING;
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	wrapper_t *p = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!p->up)
			break;
		cb->attr_valid_length = 0;
		attribute(cb, "gio_type", "versal_usb2");
		attribute(cb, "address_locator", "0");
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
		return;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
}

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

static udi_mgmt_ops_t mgmt_ops = { usage_ind, enumerate_req, devmgmt_req, final_cleanup_req };
static udi_bus_device_ops_t bus_ops = {
	bus_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack, intr_detach_ack
};
static udi_gio_provider_ops_t gio_ops = {
	gio_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req, udi_gio_event_res_unused
};
static udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = { &mgmt_ops, op_flags, 0, 2, sizeof (wrapper_t), 0, 0 };
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0, (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, 0, (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0, 0, 0, 0, NULL, NULL }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ CB_GCB, 0, 0, 0, 0, NULL },
	{ 0, 0, 0, 0, 0, NULL }
};
udi_init_t udi_init_info = { &primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL };
