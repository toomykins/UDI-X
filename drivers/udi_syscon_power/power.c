/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_syscon_power/power.c -- UDI driver for the register that ends an
 * emulated machine: SiFive's test finisher (QEMU's RISC-V and OpenRISC "virt"
 * boards) and QEMU's virt-ctrl (m68k "virt"). Also for the reset register of
 * Freescale's MPC8544, among its "global utilities". A udi_gio provider
 * (syscon_power_gio.h). See PROVENANCE.md. One region, strict C90.
 *
 * A request writes one word. If that works, nobody is there to answer it. So
 * the driver waits a second and then reports that the machine still runs.
 * Binding writes nothing.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "syscon_power_gio.h"

#define META_BUS	1
#define META_GIO	2

#define OPS_BUS		1
#define OPS_GIO		2

#define CB_BUS_BIND	1
#define CB_GIO_XFER	2

#define WAIT_MS		1000

/* SiFive test finisher: one register */
#define FINISHER	0x00
#define  FINISHER_FAIL	0x3333UL	/* the code in bits 31 to 16 */
#define  FINISHER_PASS	0x5555UL
#define  FINISHER_RESET	0x7777UL

/* virt-ctrl */
#define VC_FEATURES	0x00
#define  FEAT_POWER	1UL
#define VC_CMD		0x04
#define  CMD_RESET	1UL
#define  CMD_HALT	2UL
#define  CMD_PANIC	3UL

#define REG_SIZE	0x08

/* Global utilities of the MPC8544, always big-endian */
#define GUTS_RSTCR	0xB0
#define  RSTCR_HRESET	2UL	/* asks the board for a hard reset */
#define GUTS_SIZE	0xB4

/* ---- PIO ------------------------------------------------------------------- */

#define R0		UDI_PIO_R0
#define R1		UDI_PIO_R1
#define L_READ		1	/* scratch word 0 <- VC_FEATURES */
#define L_FINISH	2	/* FINISHER <- scratch word 0 */
#define L_COMMAND	3	/* VC_CMD <- scratch word 0 */
#define L_RSTCR		1	/* GUTS_RSTCR <- scratch word 0 */

#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ZERO(r)		{ UDI_PIO_LOAD_IMM + (r), UDI_PIO_2BYTE, 0 }
#define LOAD(r)		ZERO(R1), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R1, UDI_PIO_4BYTE, (r) }
#define STORE(r)	ZERO(R1), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, UDI_PIO_4BYTE, (r) }
#define END		{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, UDI_PIO_4BYTE, VC_FEATURES }, STORE(R0), END,
	LABEL(L_FINISH),
	LOAD(R0), { UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_4BYTE, FINISHER }, END,
	LABEL(L_COMMAND),
	LOAD(R0), { UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_4BYTE, VC_CMD }, END
};

/* Of its own, as each list must fit the registers that are mapped */
static udi_pio_trans_t guts_list[] = {
	LABEL(L_RSTCR),
	LOAD(R0), { UDI_PIO_OUT + UDI_PIO_DIRECT + R0, UDI_PIO_4BYTE, GUTS_RSTCR }, END
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

typedef enum { NONE, TEST0, TEST1, VIRT_CTRL, GUTS } kind_t;

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	attr_i;
	kind_t		kind;
	udi_boolean_t	running;

	udi_boolean_t	child_bound;
	udi_gio_xfer_cb_t *xfer;		/* the request */
	udi_boolean_t	waiting;		/* its timer runs */
	udi_gio_bind_cb_t *child_unbind;	/* waits for its transaction */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

/* ---- requests ------------------------------------------------------------------ */

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_gio_xfer_cb_t *cb = rd->xfer;

	rd->xfer = NULL;
	rd->waiting = FALSE;
	udi_gio_xfer_nak(cb, st);
}

static void
time_up(udi_cb_t *gcb)
{
	answer(((chan_t *)gcb->context)->rdata, UDI_STAT_NOT_RESPONDING);
}

static void
written(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_gio_bind_cb_t *u = rd->child_unbind;
	udi_time_t t;

	(void)buf;
	(void)result;
	if (u != NULL) {
		rd->child_unbind = NULL;
		answer(rd, UDI_STAT_TERMINATED);
		udi_gio_unbind_ack(u);
		return;
	}
	if (st != UDI_OK) {
		answer(rd, UDI_STAT_HW_PROBLEM);
		return;
	}
	t.seconds = WAIT_MS / 1000;
	t.nanoseconds = WAIT_MS % 1000 * 1000000UL;
	rd->waiting = TRUE;
	udi_timer_start(time_up, gcb, t);
}

/* The word for the register, or 0: the device does not have the operation. */
static udi_ubit32_t
word_for(kind_t kind, udi_gio_op_t op, udi_ubit32_t code)
{
	if (kind == GUTS)
		return op == POWER_GIO_OP_RESET ? RSTCR_HRESET : 0;
	switch (op) {
	case POWER_GIO_OP_OFF:
		return kind == VIRT_CTRL ? CMD_HALT : FINISHER_PASS;
	case POWER_GIO_OP_RESET:
		return kind == VIRT_CTRL ? CMD_RESET : kind == TEST1 ? FINISHER_RESET : 0;
	case POWER_GIO_OP_FAIL:
		if (kind == VIRT_CTRL)
			return code == 0 ? CMD_PANIC : 0;
		return code << 16 | FINISHER_FAIL;
	default:
		return 0;
	}
}

static void
gio_xfer_req(udi_gio_xfer_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_ubit32_t *s = UDI_GCB(cb)->scratch;
	udi_ubit32_t code = params->offset_lo, word;
	udi_status_t st = UDI_OK;

	word = word_for(rd->kind, cb->op, code & 0xFFFF);
	if (!rd->child_bound)
		st = UDI_STAT_TERMINATED;
	else if (params->offset_hi != 0 || code > (cb->op == POWER_GIO_OP_FAIL ? 0xFFFFUL : 0) ||
		 (cb->data_buf != NULL && cb->data_buf->buf_size != 0))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (word == 0)
		st = UDI_STAT_NOT_SUPPORTED;
	else if (rd->xfer != NULL)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		udi_gio_xfer_nak(cb, st);
		return;
	}
	rd->xfer = cb;
	s[0] = word;
	udi_pio_trans(written, UDI_GCB(cb), rd->regs,
		      rd->kind == VIRT_CTRL ? L_COMMAND : rd->kind == GUTS ? L_RSTCR :
		      L_FINISH, NULL, NULL);
}

/* ---- udi_gio provider ------------------------------------------------------------ */

static void
gio_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
gio_bind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_gio_bind_ack(cb, 0, 0, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	udi_gio_bind_ack(cb, 0, 0, UDI_OK);
}

static void
gio_unbind_req(udi_gio_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	if (rd->xfer != NULL && !rd->waiting) {
		rd->child_unbind = cb;		/* written() ends both */
		return;
	}
	if (rd->xfer != NULL) {
		udi_timer_cancel(UDI_GCB(rd->xfer));
		answer(rd, UDI_STAT_TERMINATED);
	}
	udi_gio_unbind_ack(cb);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("udi_syscon_power: bind failed: %s\n", problem);
	rd->running = st == UDI_OK;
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

/* virt-ctrl names its features. The finisher has nothing to read. */
static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *s = gcb->scratch;

	(void)buf;
	(void)result;
	if (st != UDI_OK || s[0] == 0xFFFFFFFFUL ||
	    (rd->kind == VIRT_CTRL && (s[0] & FEAT_POWER) == 0))
		bind_done(rd, "no power control", UDI_STAT_CANNOT_BIND);
	else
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
	/* RSTCR tells nothing, and the other registers there are not ours. */
	if (rd->kind == GUTS) {
		bind_done(rd, NULL, UDI_OK);
		return;
	}
	udi_pio_trans(probed, gcb, h, L_READ, NULL, NULL);
}

static void
got_endian(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	udi_boolean_t big = type == UDI_ATTR_BOOLEAN && length != 0 && rd->attr[0] != 0;

	if (rd->kind == GUTS) {
		udi_pio_map(regs_mapped, gcb, 0, 0, GUTS_SIZE, guts_list, NELEM(guts_list),
			    UDI_PIO_BIG_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
		return;
	}
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    (udi_ubit16_t)((big ? UDI_PIO_BIG_ENDIAN : UDI_PIO_LITTLE_ENDIAN) |
				   UDI_PIO_STRICTORDER), 0, 0);
}

static void
got_size(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 &&
	    UDI_ATTR32_GET(rd->attr) < (rd->kind == GUTS ? GUTS_SIZE : REG_SIZE)) {
		bind_done(rd, "too few registers", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_endian, gcb, UDI_X_PLAT_A_BIG_ENDIAN, 0, rd->attr,
			      sizeof rd->attr);
}

static const char *const compatible_names[UDI_X_PLAT_MAX_COMPATIBLE] = {
	"compatible", "compatible1", "compatible2", "compatible3", "compatible4",
	"compatible5", "compatible6", "compatible7"
};

/* The most specific name comes first, so "sifive,test1" before "sifive,test0". */
static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;
	const char *name = (const char *)rd->attr;

	if (type != UDI_ATTR_STRING || length == 0)
		rd->attr[0] = 0;
	rd->attr[sizeof rd->attr - 1] = 0;
	if (udi_strcmp(name, "sifive,test1") == 0)
		rd->kind = TEST1;
	else if (udi_strcmp(name, "sifive,test0") == 0)
		rd->kind = TEST0;
	else if (udi_strcmp(name, "qemu,virt-ctrl") == 0)
		rd->kind = VIRT_CTRL;
	else if (udi_strcmp(name, "fsl,mpc8544-guts") == 0)
		rd->kind = GUTS;
	else if (++rd->attr_i < UDI_X_PLAT_MAX_COMPATIBLE) {
		udi_instance_attr_get(got_compatible, gcb, compatible_names[rd->attr_i],
				      0, rd->attr, sizeof rd->attr);
		return;
	} else {
		bind_done(rd, "unknown device", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_instance_attr_get(got_size, gcb, "plat_reg0_size", 0, rd->attr, sizeof rd->attr);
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
	udi_instance_attr_get(got_compatible, UDI_GCB(cb), compatible_names[0], 0,
			      rd->attr, sizeof rd->attr);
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
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "gio_type");
		udi_strcpy((char *)a[0].attr_value, POWER_GIO_TYPE);
		a[0].attr_length = sizeof POWER_GIO_TYPE;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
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
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child was unbound before, so nothing uses the register. */
	rd->unbind = cb;
	rd->running = FALSE;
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
static udi_gio_provider_ops_t gio_ops = {
	gio_channel_event_ind, gio_bind_req, gio_unbind_req, gio_xfer_req,
	udi_gio_event_res_unused
};

static const udi_ubit8_t op_flags[8] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_GIO, META_GIO, UDI_GIO_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&gio_ops, op_flags },
	{ 0 }
};
/* The second entry gives the clients' requests their scratch space. */
static udi_layout_t rw_params_layout[] = {
	UDI_DL_UBIT32_T, UDI_DL_UBIT32_T, UDI_DL_END
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 4, 0, NULL },
	{ CB_GIO_XFER, META_GIO, UDI_GIO_XFER_CB_NUM, 4,
	  sizeof (udi_gio_rw_params_t), rw_params_layout },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, NULL, NULL
};
