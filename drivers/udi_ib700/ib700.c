/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_ib700/ib700.c -- UDI driver for the watchdog timer of the iBASE
 * IB700 single board computer, a udi_x_wdt provider. See PROVENANCE.md. One
 * region, strict C90.
 *
 * The hardware is two write-only ports. A write to one starts the timer, or
 * starts it again, with one of 16 timeouts. A write to the other stops it.
 * Nothing can be read back: not the count, not whether the timer runs, not
 * even whether the card is there. All that the driver reports is therefore
 * what it has written.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#ifndef UDI_X_WDT_VERSION
#define UDI_X_WDT_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_wdt.h>

#define META_BUS	1
#define META_WDT	2

#define OPS_BUS		1
#define OPS_WDT		2

#define CB_BUS_BIND	1
#define CB_GCB		2

/* register sets, one port each */
#define SET_STOP	0
#define SET_START	1
#define N_SETS		2

/* The value for the start port is 15 less the timeout in units of 2 s. */
#define STEP_MS		2000UL
#define MIN_MS		STEP_MS
#define MAX_MS		(15 * STEP_MS)
#define CODE_LONGEST	0
#define CODE_SHORTEST	14
#define CODE_NOW	15	/* 0 s */
#define CODE_UNKNOWN	0xFF

#define MAX_REQ		8

/* ---- PIO -------------------------------------------------------------------- */

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define OUTB(r)		{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B1, 0 }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }

static udi_pio_trans_t stop_list[] = {
	IMM(R0, 0), OUTB(R0),			/* any value will do */
	ENDI(0)
};

/* the value is in the scratch byte */
static udi_pio_trans_t start_list[] = {
	IMM(R1, 0),
	{ UDI_PIO_LOAD + UDI_PIO_SCRATCH + R1, B1, R0 },
	OUTB(R0),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------------- */

/* What the last successful write has done. Before the first one the timer may
 * run or not: firmware or an earlier driver can have started it. */
enum { UNKNOWN, STOPPED, RUNNING };

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb;
	udi_pio_handle_t port[N_SETS];
	int		n_ports;	/* mapped so far */
	udi_boolean_t	ready;		/* bound to the bus */

	/* the timer */
	int		state;
	udi_ubit8_t	code;		/* CODE_*, of the timeout in effect */

	/* the write in progress */
	udi_boolean_t	busy;
	int		new_state;
	udi_ubit8_t	new_code;

	/* the child */
	udi_boolean_t	child_bound;
	udi_x_wdt_bind_cb_t *child_unbind;
	udi_x_wdt_ctrl_cb_t *cur;
	udi_x_wdt_ctrl_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_head, q_n;

	/* power */
	udi_mgmt_cb_t	*power;		/* SUSPEND or RESUME, until it is done */
	udi_ubit8_t	power_op;
	udi_boolean_t	powering;	/* the write is for it */
	udi_boolean_t	suspended;	/* requests wait */
	udi_boolean_t	rearm;		/* was started before SUSPEND */

	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next(rdata_t *rd);

/* ---- timeouts -------------------------------------------------------------------- */

static udi_ubit8_t
ms_to_code(udi_ubit32_t ms)		/* rounds up; 1 <= ms <= MAX_MS */
{
	return (udi_ubit8_t)(15 - (ms + STEP_MS - 1) / STEP_MS);
}

static udi_ubit32_t
code_to_ms(udi_ubit8_t code)
{
	if (code == CODE_UNKNOWN)
		return 0;
	/* Nominally at once. How late the card can be is not documented, but
	 * less than with the next value. */
	if (code == CODE_NOW)
		return STEP_MS;
	return (15UL - code) * STEP_MS;
}

/* ---- requests --------------------------------------------------------------------- */

static void
fill_ack(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	cb->flags = rd->state != STOPPED ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->reserved = 0;
	cb->timeout_ms = code_to_ms(rd->code);
	cb->time_left_ms = 0;
}

/* The request or power change at hand is complete. */
static void
done(rdata_t *rd, udi_status_t st)
{
	udi_x_wdt_ctrl_cb_t *cb = rd->cur;
	udi_mgmt_cb_t *power = rd->power;

	if (st != UDI_OK)
		udi_debug_printf("udi_ib700: write failed, status %x\n", (unsigned)st);
	if (rd->powering) {
		rd->powering = FALSE;
		rd->power = NULL;
		if (rd->power_op == UDI_DMGMT_RESUME)
			rd->suspended = FALSE;
		else
			rd->suspended = st == UDI_OK;
		udi_devmgmt_ack(power, 0, st);
	} else {
		rd->cur = NULL;
		fill_ack(rd, cb);
		udi_x_wdt_ctrl_ack(cb, st);
	}
	next(rd);
}

static void
written(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	rd->busy = FALSE;
	if (st == UDI_OK) {
		rd->state = rd->new_state;
		rd->code = rd->new_code;
	}
	done(rd, st == UDI_OK ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

/* May call back before it returns: nothing after these two. */
static void
start(rdata_t *rd, udi_ubit8_t code)
{
	if (code == CODE_UNKNOWN)
		code = CODE_LONGEST;
	rd->busy = TRUE;
	rd->new_state = RUNNING;
	rd->new_code = code;
	*(udi_ubit8_t *)rd->io_gcb->scratch = code;
	udi_pio_trans(written, rd->io_gcb, rd->port[SET_START], 0, NULL, NULL);
}

static void
stop(rdata_t *rd, udi_ubit8_t code)
{
	rd->busy = TRUE;
	rd->new_state = STOPPED;
	rd->new_code = code;
	udi_pio_trans(written, rd->io_gcb, rd->port[SET_STOP], 0, NULL, NULL);
}

static void
request(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	udi_ubit8_t code = cb->timeout_ms != 0 ? ms_to_code(cb->timeout_ms) : rd->code;

	switch (cb->op) {
	case UDI_X_WDT_START:
		start(rd, code);
		return;
	case UDI_X_WDT_RESET_NOW:
		start(rd, CODE_NOW);
		return;
	case UDI_X_WDT_STOP:
		/* This ends a reset request. A later start must count the 2 s
		 * that the acknowledgements have named, not reset at once. */
		stop(rd, code == CODE_NOW ? CODE_SHORTEST : code);
		return;
	case UDI_X_WDT_SET_TIMEOUT:
	case UDI_X_WDT_PING:
		/* The only way to do either is a start, which a stopped timer
		 * must not get. */
		if (rd->state != STOPPED) {
			start(rd, code);
			return;
		}
		rd->code = code;
		break;
	default:				/* GET_STATUS */
		break;
	}
	done(rd, UDI_OK);
}

/*
 * The timer must not expire while nobody can restart it, so SUSPEND stops it.
 * RESUME starts only what this driver has started. If the state was unknown,
 * a start could reset a machine whose watchdog was never in use.
 */
static void
power(rdata_t *rd)
{
	rd->powering = TRUE;
	if (rd->power_op == UDI_DMGMT_SUSPEND) {
		rd->rearm = rd->state == RUNNING;
		stop(rd, rd->code);
	} else if (rd->rearm) {
		start(rd, rd->code);
	} else {
		done(rd, UDI_OK);
	}
}

/* Nothing is in progress: what now? */
static void
next(rdata_t *rd)
{
	udi_x_wdt_bind_cb_t *u = rd->child_unbind;

	if (rd->busy)
		return;
	if (u != NULL) {
		rd->child_unbind = NULL;
		udi_x_wdt_unbind_ack(u);
	}
	if (rd->power != NULL) {
		power(rd);
		return;
	}
	if (rd->unbind != NULL) {
		rd->ready = FALSE;
		udi_bus_unbind_req(UDI_MCB(rd->bus_gcb, udi_bus_bind_cb_t));
		return;
	}
	if (rd->q_n == 0 || rd->suspended)
		return;
	rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % MAX_REQ);
	rd->q_n--;
	request(rd, rd->cur);
}

/* ---- udi_x_wdt provider ------------------------------------------------------------ */

static void
wdt_channel_event_ind(udi_channel_event_cb_t *cb)
{
	udi_channel_event_complete(cb, UDI_OK);
}

static void
wdt_bind_req(udi_x_wdt_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	if (cb->meta_version != UDI_X_WDT_VERSION) {
		cb->meta_version = UDI_X_WDT_VERSION;
		udi_x_wdt_bind_ack(cb, UDI_STAT_ATTR_MISMATCH);
		return;
	}
	if (!rd->ready || rd->child_bound || rd->unbind != NULL) {
		udi_x_wdt_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	cb->max_req = MAX_REQ;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = UDI_X_WDT_CAP_SET_TIMEOUT | UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_RESET_NOW;
	/* A timer in an unknown state is reported as running. The client must
	 * then ping or stop it, and either makes the state known. */
	cb->flags = rd->state != STOPPED ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->min_timeout_ms = MIN_MS;
	cb->max_timeout_ms = MAX_MS;
	cb->step_ms = STEP_MS;
	cb->timeout_ms = code_to_ms(rd->code);
	udi_x_wdt_bind_ack(cb, UDI_OK);
}

/* The watchdog stays as it is: a client that wants it stopped says so first
 * (udi_x_wdt.h). */
static void
wdt_unbind_req(udi_x_wdt_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_x_wdt_ctrl_cb_t *q;

	rd->child_bound = FALSE;
	while (rd->q_n > 0) {
		q = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % MAX_REQ);
		rd->q_n--;
		fill_ack(rd, q);
		udi_x_wdt_ctrl_ack(q, UDI_STAT_TERMINATED);
	}
	rd->child_unbind = cb;		/* after the request that is running */
	next(rd);
}

static void
wdt_ctrl_req(udi_x_wdt_ctrl_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_status_t st = UDI_OK;

	switch (cb->op) {
	case UDI_X_WDT_SET_TIMEOUT:
		if (cb->timeout_ms == 0)
			st = UDI_STAT_NOT_UNDERSTOOD;
		/* FALLTHROUGH */
	case UDI_X_WDT_START:
		if (cb->timeout_ms > MAX_MS)
			st = UDI_STAT_NOT_UNDERSTOOD;
		break;
	case UDI_X_WDT_STOP:
	case UDI_X_WDT_PING:
	case UDI_X_WDT_GET_STATUS:
	case UDI_X_WDT_RESET_NOW:
		cb->timeout_ms = 0;		/* not an argument of these */
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
	}
	if (!rd->child_bound)
		st = UDI_STAT_INVALID_STATE;
	if (st == UDI_OK && rd->q_n == MAX_REQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		fill_ack(rd, cb);
		udi_x_wdt_ctrl_ack(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % MAX_REQ] = cb;
	rd->q_n++;
	next(rd);
}

/* ---- bind, in the order of the functions --------------------------------------------- */

static void
bus_channel_event_ind(udi_channel_event_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (cb->event != UDI_CHANNEL_BOUND) {
		udi_channel_event_complete(cb, UDI_OK);
		return;
	}
	rd->bound_cb = cb;
	rd->state = UNKNOWN;
	rd->code = CODE_UNKNOWN;
	rd->port[SET_STOP] = rd->port[SET_START] = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
port_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->port[rd->n_ports++] = h;
	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		/* The management agent unbinds next, which releases everything. */
		udi_debug_printf("udi_ib700: the ports cannot be mapped\n");
		rd->bound_cb = NULL;
		udi_channel_event_complete(cb, UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	if (rd->n_ports < N_SETS) {
		udi_pio_map(port_mapped, gcb, SET_START, 0, 1, start_list,
			    NELEM(start_list), UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER,
			    0, 0);
		return;
	}
	/* The timer is left alone: if it runs, it guards the system until a
	 * client takes over. */
	rd->bound_cb = NULL;
	rd->ready = TRUE;
	udi_channel_event_complete(cb, UDI_OK);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_pio_map(port_mapped, gcb, SET_STOP, 0, 1, stop_list, NELEM(stop_list),
		    UDI_PIO_NEVERSWAP | UDI_PIO_STRICTORDER, 0, 0);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_channel_event_cb_t *bound_cb = rd->bound_cb;

	(void)endianness;
	udi_dma_constraints_free(constraints);		/* no DMA */
	if (st != UDI_OK) {
		udi_debug_printf("udi_ib700: no bus\n");
		udi_cb_free(UDI_GCB(cb));	/* the unbind will not see it */
		rd->bound_cb = NULL;
		udi_channel_event_complete(bound_cb, st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->port[SET_STOP]);
	udi_pio_unmap(rd->port[SET_START]);
	udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_ib700: unbound, %s\n",
			 rd->state == RUNNING ? "left running" :
			 rd->state == STOPPED ? "stopped" : "never used");
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver never attaches an interrupt. */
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

/* ---- management -------------------------------------------------------------------------- */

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
		if (!rd->ready)
			break;
		udi_strcpy(a[0].attr_name, "identifier");
		udi_strcpy((char *)a[0].attr_value, "ib700");
		a[0].attr_length = 6;
		a[0].attr_type = UDI_ATTR_STRING;
		udi_strcpy(a[1].attr_name, "address_locator");
		udi_strcpy((char *)a[1].attr_value, "0");
		a[1].attr_length = 2;
		a[1].attr_type = UDI_ATTR_STRING;
		cb->attr_valid_length = 2;
		cb->child_ID = 0;
		udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_WDT);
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
	if (op == UDI_DMGMT_UNBIND && rd->bus_gcb != NULL && rd->unbind == NULL) {
		rd->unbind = cb;
		next(rd);
		return;
	}
	if ((op == UDI_DMGMT_SUSPEND || op == UDI_DMGMT_RESUME) && rd->ready &&
	    rd->power == NULL && rd->unbind == NULL &&
	    (op == UDI_DMGMT_SUSPEND) != rd->suspended) {
		rd->power = cb;
		rd->power_op = op;
		next(rd);
		return;
	}
	udi_devmgmt_ack(cb, 0, UDI_OK);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static udi_bus_device_ops_t bus_ops = {
	bus_channel_event_ind, bus_bind_ack, bus_unbind_ack, intr_attach_ack,
	intr_detach_ack
};
static udi_x_wdt_provider_ops_t wdt_ops = {
	wdt_channel_event_ind, wdt_bind_req, wdt_unbind_req, wdt_ctrl_req
};

static const udi_ubit8_t op_flags[5] = { 0 };

static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	{ OPS_BUS, META_BUS, UDI_BUS_DEVICE_OPS_NUM, 0,
	  (udi_ops_vector_t *)&bus_ops, op_flags },
	{ OPS_WDT, META_WDT, UDI_X_WDT_PROVIDER_OPS_NUM, sizeof (chan_t),
	  (udi_ops_vector_t *)&wdt_ops, op_flags },
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, 0, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, 1 },			/* the byte for start_list */
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
