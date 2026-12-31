/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * USB 2.0 PHY of the i.MX6 (USBPHY). Binding resets it, turns on its clocks
 * and all of its receivers and transmitters, and lets the UTMI interface talk
 * to full- and low-speed devices behind a hub. The USB controller of the same
 * port takes its clock from here, so this driver has to be bound first.
 * Unbinding puts the PHY into reset again, which powers it down.
 *
 * Parent: a platform node, register set 0. Child: one udi_gio client with the
 * operations of mxs_usbphy_gio.h.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "mxs_usbphy_gio.h"

#define META_BUS	1
#define META_GIO	2
#define OPS_BUS		1
#define OPS_GIO		2
#define CB_BIND		1
#define CB_GCB		2

/* Registers. The words at +4 and +8 set and clear the bits written to them. */
#define PWD		0x00
#define CTRL		0x30
#define CTRL_SET	0x34
#define CTRL_CLR	0x38
#define STATUS		0x40
#define VERSION		0x80
#define REGS_LEN	0x84

#define CTRL_SFTRST	0x80000000UL
#define CTRL_CLKGATE	0x40000000UL
#define CTRL_UTMI	0x0000c000UL	/* ENUTMILEVEL2 and 3: hubs, low speed */
#define CTRL_DETECT	0x00000002UL	/* ENHOSTDISCONDETECT */

/* The memory of a transaction: what it reads, and one word to write. */
#define M_PWD		0
#define M_CTRL		4
#define M_STATUS	8
#define M_VERSION	12
#define M_VALUE		16
#define MEMSIZE		20

#define B4		UDI_PIO_4BYTE
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, (v) }
#define IMM32(r, v)	{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_4BYTE, (udi_ubit16_t)((v) & 0xffff) }, \
			{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_4BYTE, (udi_ubit16_t)((v) >> 16) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define SAVE(reg, mem)	{ UDI_PIO_IN + UDI_PIO_DIRECT + UDI_PIO_R1, B4, (reg) }, IMM(UDI_PIO_R6, mem), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + UDI_PIO_R6, B4, UDI_PIO_R1 }
#define SAVE_ALL	SAVE(PWD, M_PWD), SAVE(CTRL, M_CTRL), SAVE(STATUS, M_STATUS), SAVE(VERSION, M_VERSION)
#define END		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }

#define L_START		1
#define L_READ		2
#define L_SET		3
#define L_CLEAR		4
#define L_RESET		5
static udi_pio_trans_t phy_list[] = {
	/* A block of this family comes out of reset with its clock gated. */
	{ UDI_PIO_LABEL, 0, L_START },
	IMM32(UDI_PIO_R0, CTRL_SFTRST), OUT(UDI_PIO_R0, CTRL_SET),
	{ UDI_PIO_DELAY, 0, 2 },
	OUT(UDI_PIO_R0, CTRL_CLR),
	{ UDI_PIO_DELAY, 0, 2 },
	IMM32(UDI_PIO_R0, CTRL_CLKGATE), OUT(UDI_PIO_R0, CTRL_CLR),
	{ UDI_PIO_DELAY, 0, 2 },
	IMM(UDI_PIO_R0, 0), OUT(UDI_PIO_R0, PWD),
	IMM32(UDI_PIO_R0, CTRL_UTMI), OUT(UDI_PIO_R0, CTRL_SET),
	SAVE_ALL,
	END,

	{ UDI_PIO_LABEL, 0, L_READ },
	SAVE_ALL,
	END,

	{ UDI_PIO_LABEL, 0, L_SET },
	IMM32(UDI_PIO_R0, CTRL_DETECT), OUT(UDI_PIO_R0, CTRL_SET),
	SAVE_ALL,
	END,

	{ UDI_PIO_LABEL, 0, L_CLEAR },
	IMM32(UDI_PIO_R0, CTRL_DETECT), OUT(UDI_PIO_R0, CTRL_CLR),
	SAVE_ALL,
	END,

	{ UDI_PIO_LABEL, 0, L_RESET },
	IMM32(UDI_PIO_R0, CTRL_SFTRST), OUT(UDI_PIO_R0, CTRL_SET),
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
} phy_t;

static udi_ubit32_t
word(const phy_t *p, unsigned offset)
{
	udi_ubit32_t v;

	udi_memcpy(&v, p->mem + offset, 4);
	return v;
}

static void
run(phy_t *p, udi_index_t label, udi_pio_trans_call_t *done)
{
	udi_pio_trans(done, p->gcb, p->pio, label, NULL, p->mem);
}

/* ---- unbind --------------------------------------------------------------- */

static void
release(phy_t *p)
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
in_reset(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	(void)buf;
	(void)status;
	(void)result;
	release(gcb->context);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	phy_t *p = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *unbind = p->unbind;

	p->unbind = NULL;
	p->bus = NULL;
	udi_cb_free(UDI_GCB(cb));
	udi_devmgmt_ack(unbind, 0, UDI_OK);
}

/* What waited for the end of a transaction. */
static void
idle(phy_t *p)
{
	udi_gio_bind_cb_t *leaving = p->leaving;

	if (p->xfer != NULL)
		return;
	if (leaving != NULL) {
		p->leaving = NULL;
		udi_gio_unbind_ack(leaving);
	}
	if (p->unbind != NULL) {
		if (p->up) {
			p->up = FALSE;
			run(p, L_RESET, in_reset);
		} else {
			release(p);
		}
	}
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent)
{
	phy_t *p = UDI_GCB(cb)->context;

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
	phy_t *p = UDI_GCB(cb)->context;

	udi_gio_bind_ack(cb, 0, 0, p->up ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	phy_t *p = UDI_GCB(cb)->context;

	p->leaving = cb;
	idle(p);
}

static void
finish(phy_t *p, udi_status_t status)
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
	phy_t *p = gcb->context;

	p->xfer->data_buf = buf;
	finish(p, UDI_OK);
}

static void
xfer_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	phy_t *p = gcb->context;
	udi_ubit8_t i;

	(void)buf;
	(void)result;
	if (status != UDI_OK) {
		finish(p, UDI_STAT_HW_PROBLEM);
		return;
	}
	if (word(p, M_CTRL) == 0xffffffffUL) {
		finish(p, UDI_STAT_NOT_RESPONDING);
		return;
	}
	if (p->xfer->op != MXSPHY_OP_STATUS) {
		finish(p, UDI_OK);
		return;
	}
	for (i = 0; i < MXSPHY_STATUS_SIZE; i += 4) {
		udi_ubit32_t v = word(p, i);

		p->mem[i] = (udi_ubit8_t)v;
		p->mem[i + 1] = (udi_ubit8_t)(v >> 8);
		p->mem[i + 2] = (udi_ubit8_t)(v >> 16);
		p->mem[i + 3] = (udi_ubit8_t)(v >> 24);
	}
	udi_buf_write(status_written, gcb, p->mem, MXSPHY_STATUS_SIZE, p->xfer->data_buf, 0, MXSPHY_STATUS_SIZE,
		      UDI_NULL_BUF_PATH);
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	phy_t *p = UDI_GCB(cb)->context;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_index_t label = L_READ;
	udi_status_t refused = UDI_OK;
	udi_ubit8_t on[4];

	if (cb->op != MXSPHY_OP_STATUS && cb->op != MXSPHY_OP_DETECT) {
		refused = UDI_STAT_NOT_SUPPORTED;
	} else if (p->xfer != NULL) {
		refused = UDI_STAT_BUSY;
	} else if (!p->up || p->unbind != NULL) {
		refused = UDI_STAT_INVALID_STATE;
	} else if (size < (cb->op == MXSPHY_OP_STATUS ? MXSPHY_STATUS_SIZE : sizeof (on))) {
		refused = UDI_STAT_NOT_UNDERSTOOD;
	} else if (cb->op == MXSPHY_OP_DETECT) {
		udi_buf_read(cb->data_buf, 0, sizeof (on), on);
		label = on[0] ? L_SET : L_CLEAR;
		if (on[0] > 1 || on[1] || on[2] || on[3])
			refused = UDI_STAT_NOT_UNDERSTOOD;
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
bound(phy_t *p, udi_status_t status)
{
	udi_cb_t *event = p->event;

	p->event = NULL;
	p->up = status == UDI_OK;
	udi_channel_event_complete(UDI_MCB(event, udi_channel_event_cb_t), status);
}

/* An absent PHY reads as all ones, one without clock as zeroes. */
static void
started(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t status, udi_ubit16_t result)
{
	phy_t *p = gcb->context;
	udi_ubit32_t version = word(p, M_VERSION), ctrl = word(p, M_CTRL);

	(void)buf;
	(void)result;
	if (status != UDI_OK || version == 0 || version == 0xffffffffUL || word(p, M_PWD) != 0 ||
	    (ctrl & (CTRL_SFTRST | CTRL_CLKGATE | CTRL_UTMI)) != CTRL_UTMI) {
		udi_debug_printf("mxs_usbphy: version 0x%08x, control 0x%08x: not running\n", version, ctrl);
		bound(p, UDI_STAT_HW_PROBLEM);
		return;
	}
	udi_debug_printf("mxs_usbphy: version %d.%d, running\n", (int)(version >> 24), (int)(version >> 16 & 0xff));
	bound(p, UDI_OK);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	phy_t *p = gcb->context;

	new_cb->context = p;
	p->gcb = new_cb;
	run(p, L_START, started);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	phy_t *p = gcb->context;

	p->mem = mem;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, gcb->channel);
}

static void
got_pio(udi_cb_t *gcb, udi_pio_handle_t pio)
{
	phy_t *p = gcb->context;

	p->pio = pio;
	udi_mem_alloc(got_mem, gcb, MEMSIZE, 0);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	phy_t *p = gcb->context;

	if (type == UDI_ATTR_UBIT32 && length == 4 && UDI_ATTR32_GET(p->attr) < REGS_LEN) {
		bound(p, UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(got_pio, gcb, 0, 0, REGS_LEN, phy_list, sizeof (phy_list) / sizeof (phy_list[0]),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bus_event_ind(udi_channel_event_cb_t *cb)
{
	phy_t *p = UDI_GCB(cb)->context;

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
	phy_t *p = UDI_GCB(cb)->context;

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
	phy_t *p = UDI_GCB(cb)->context;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		if (!p->up)
			break;
		cb->attr_valid_length = 0;
		attribute(cb, "gio_type", "usbphy");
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

static udi_primary_init_t primary_init = { &mgmt_ops, op_flags, 0, 2, sizeof (phy_t), 0, 0 };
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
