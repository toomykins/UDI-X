/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * UDI driver for the board registers in the FPGA of the Renesas R2D-PLUS, a
 * child of the platform bus with two udi_gio children:
 *   "gpio"   the output port with the LEDs, 16 pins that are always outputs,
 *            with the operations of ../common/gpio/gpio_gio.h
 *   "power"  the switch that turns the board off, with POWER_GIO_OP_OFF of
 *            ../udi_syscon_power/syscon_power_gio.h
 *
 * ../common/gio/gio_children.c queues the requests of both and hands over one at
 * a time. A power-off holds the queue for the second that it takes to see that
 * the board still runs. Neither bind nor unbind changes a register.
 *
 * The FPGA also has the mask of the board's interrupts. That belongs to the
 * interrupt controller's driver, and this one does not touch it.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/gio/gio_children.h"
#include "../common/gpio/gpio_gio.h"
#include "../udi_syscon_power/syscon_power_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2

#define CHILD_GPIO	0
#define CHILD_POWER	1
#define CHILDREN	2

#define PINS		16
#define ATTRS		2

/* Registers, 16 bits wide in the processor's byte order */
#define R_POWOFF	0x30
#define  POWOFF_OFF	1
#define R_VERREG	0x32		/* bits 7 to 0: version and revision */
#define R_OUTPORT	0x36
#define REG_SIZE	0x38

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_KEEP		0	/* the pins that stay. Or a register read */
#define S_VALUE		1	/* the others */
#define S_WORDS		2

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B2, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B2, (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

#define L_VERSION	0
#define L_LEVELS	1
#define L_WRITE		2
#define L_OFF		3

static udi_pio_trans_t reg_list[] = {
	IN(R0, R_VERREG), STORE(S_KEEP, R0),
	ENDI(0),

	LABEL(L_LEVELS),
	IN(R0, R_OUTPORT), STORE(S_KEEP, R0),
	ENDI(0),

	LABEL(L_WRITE),
	IN(R0, R_OUTPORT),
	LOAD(R1, S_KEEP), { UDI_PIO_AND + R0, B4, R1 },
	LOAD(R1, S_VALUE), { UDI_PIO_OR + R0, B4, R1 },
	OUT(R0, R_OUTPORT),
	ENDI(0),

	LABEL(L_OFF),
	IMM(R0, POWOFF_OFF), OUT(R0, R_POWOFF),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_mgmt_cb_t	*unbind;
	udi_ubit32_t	next;			/* child to enumerate */

	gio_children_t	g;
	gio_child_t	child[CHILDREN];
	udi_ubit8_t	reply[4];
} rdata_t;

/* ---- requests ----------------------------------------------------------------- */

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

static void
reply_word(rdata_t *rd, udi_ubit32_t word)
{
	rd->reply[0] = (udi_ubit8_t)word;
	rd->reply[1] = (udi_ubit8_t)(word >> 8);
	rd->reply[2] = rd->reply[3] = 0;	/* there are 16 pins */
	gio_children_reply(&rd->g, rd->reply, 4, UDI_NULL_BUF_PATH);
}

static void
still_on(udi_cb_t *gcb)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;

	gio_children_done(&rd->g, UDI_STAT_NOT_RESPONDING);
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((gio_child_chan_t *)gcb->context)->rdata;
	const udi_ubit32_t *s = gcb->scratch;
	udi_time_t second;

	(void)buf;
	(void)result;
	if (st != UDI_OK) {
		gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
	} else if (rd->g.from == CHILD_POWER) {
		second.seconds = 1;
		second.nanoseconds = 0;
		udi_timer_start(still_on, gcb, second);
	} else if (rd->g.req->op == GPIO_GIO_OP_LEVELS) {
		reply_word(rd, s[S_KEEP]);
	} else {
		gio_children_done(&rd->g, UDI_OK);
	}
}

static void
start_io(rdata_t *rd, udi_index_t label)
{
	udi_pio_trans(io_done, UDI_GCB(rd->g.req), rd->regs, label, NULL, NULL);
}

/* Set the pins in mask as in levels, all in one step. */
static void
write_pins(rdata_t *rd, udi_ubit32_t mask, udi_ubit32_t levels)
{
	udi_ubit32_t *s = UDI_GCB(rd->g.req)->scratch;

	s[S_KEEP] = ~mask;
	s[S_VALUE] = mask & levels;
	start_io(rd, L_WRITE);
}

static udi_ubit32_t
le32(const udi_ubit8_t *p)
{
	return (udi_ubit32_t)p[0] | (udi_ubit32_t)p[1] << 8 |
	       (udi_ubit32_t)p[2] << 16 | (udi_ubit32_t)p[3] << 24;
}

/* These return UDI_OK if the request has started or is answered. */
static udi_status_t
serve_gpio(rdata_t *rd, udi_ubit32_t lo, udi_ubit32_t hi, udi_size_t size)
{
	const udi_gio_xfer_cb_t *cb = rd->g.req;
	udi_ubit8_t bytes[8];

	switch (cb->op) {
	case GPIO_GIO_OP_LEVELS:
		if (lo != 0 || hi != 0 || size != 4)
			break;
		start_io(rd, L_LEVELS);
		return UDI_OK;
	case GPIO_GIO_OP_WRITE:
		if (lo != 0 || hi != 0 || size != 8)
			break;
		udi_buf_read(cb->data_buf, 0, 8, bytes);
		if (le32(bytes) >> PINS != 0)
			break;
		write_pins(rd, le32(bytes), le32(bytes + 4));
		return UDI_OK;
	case GPIO_GIO_OP_FUNCTION:
		if (lo >= PINS || hi != 0 || size != 4)
			break;
		reply_word(rd, GPIO_GIO_OUTPUT);
		return UDI_OK;
	case GPIO_GIO_OP_SET_FUNCTION:
		/* The only function is there already. This sets the level. */
		if (lo >= PINS || size != 0 ||
		    (hi & ~(udi_ubit32_t)GPIO_GIO_HIGH) != GPIO_GIO_OUTPUT)
			break;
		write_pins(rd, 1UL << lo, hi & GPIO_GIO_HIGH ? 1UL << lo : 0);
		return UDI_OK;
	default:			/* SET_PULL too */
		return UDI_STAT_NOT_SUPPORTED;
	}
	return UDI_STAT_NOT_UNDERSTOOD;
}

static udi_status_t
serve_power(rdata_t *rd, udi_ubit32_t lo, udi_ubit32_t hi, udi_size_t size)
{
	udi_gio_op_t op = rd->g.req->op;

	if (op != POWER_GIO_OP_OFF)
		return UDI_STAT_NOT_SUPPORTED;
	if (lo != 0 || hi != 0 || size != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	start_io(rd, L_OFF);
	return UDI_OK;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	const udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_status_t st;

	if (rd->g.from == CHILD_POWER)
		st = serve_power(rd, params->offset_lo, params->offset_hi, size);
	else
		st = serve_gpio(rd, params->offset_lo, params->offset_hi, size);
	if (st != UDI_OK)
		gio_children_done(&rd->g, st);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_r2d_fpga: bind failed: %s\n", problem);
	rd->g.child = rd->child;
	rd->g.n = CHILDREN;
	rd->g.size_lo = PINS;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->g.open = st == UDI_OK;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, st);
}

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

/* The upper half is not described and reads as 0 in QEMU's model. */
static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t version = *(const udi_ubit32_t *)gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK || version == 0 || version > 0xFF) {
		bind_done(rd, "no version register", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_debug_printf("udi_r2d_fpga: version %u.%u\n", (unsigned)version >> 4,
			 (unsigned)version & 15);
	bind_done(rd, NULL, UDI_OK);
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->regs = h;
	udi_pio_trans(probed, gcb, h, L_VERSION, NULL, NULL);
}

static void
got_order(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t big = type == UDI_ATTR_BOOLEAN && length != 0 && rd->attr[0] != 0;

	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    (udi_ubit16_t)((big ? UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN) |
				   UDI_PIO_STRICTORDER), 0, 0);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) < REG_SIZE) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_order, gcb, UDI_X_PLAT_A_BIG_ENDIAN, 0, rd->attr,
			      sizeof rd->attr);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		udi_cb_free(UDI_GCB(cb));
		bind_done(rd, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);	/* no DMA */
	rd->bus_cb = cb;
	udi_instance_attr_get(got_size, UDI_GCB(cb), "plat_reg0_size", 0, rd->attr,
			      sizeof rd->attr);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_cb = NULL;
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver attaches no interrupt, so neither of these is called. */
static void
intr_attach_ack(udi_intr_attach_cb_t *cb, udi_status_t st)
{
	(void)st;
	udi_cb_free(UDI_GCB(cb));
}

static void
intr_detach_ack(udi_intr_detach_cb_t *cb)
{
	udi_cb_free(UDI_GCB(cb));
}

/* ---- management ----------------------------------------------------------------------- */

static void
usage_ind(udi_usage_cb_t *cb, udi_ubit8_t level)
{
	(void)level;
	udi_usage_res(cb);
}

static void
enumerate_req(udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_instance_attr_list_t *a = cb->attr_list;

	switch (level) {
	case UDI_ENUMERATE_START:
	case UDI_ENUMERATE_START_RESCAN:
		rd->next = 0;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the children never change */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->g.open || rd->next == CHILDREN) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	a = gio_children_string(a, "gio_type", rd->next == CHILD_GPIO ?
				GPIO_GIO_TYPE : POWER_GIO_TYPE);
	a = gio_children_string(a, "address_locator", rd->next == CHILD_GPIO ?
				"0" : "1");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = rd->next++;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The children were unbound before, so nothing uses the registers. */
	rd->unbind = cb;
	rd->g.open = FALSE;
	udi_bus_unbind_req(rd->bus_cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ---------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, ATTRS, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	GIO_CHILDREN_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
/* The second entry gives the clients' requests their scratch space. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, S_WORDS * 4,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
