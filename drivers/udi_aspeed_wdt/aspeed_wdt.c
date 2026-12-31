/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_aspeed_wdt/aspeed_wdt.c -- UDI driver for the watchdog timers of
 * the ASPEED AST2400, AST2500 and AST2600 (and AST1030), a udi_x_wdt provider.
 * See PROVENANCE.md. One region, strict C90.
 *
 * Each timer is a 32-bit down counter that is loaded from a reload register by
 * a magic write. The driver counts in microseconds. The AST2400 can also count
 * its bus clock, and does so after a reset, so there the driver selects the
 * 1 MHz clock. The later chips have no other.
 *
 * Every request is one trans list that ends by reading the control and reload
 * registers back, so an answer tells what the hardware holds.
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

/* 32-bit registers. The AST2400's device tree node ends after 0x1b. */
#define R_RELOAD	0x04
#define R_RESTART	0x08	/* write only */
#define  RESTART_MAGIC	0x4755	/* counter <- reload register */
#define R_CTRL		0x0C
#define  CTRL_SECOND	0x80UL	/* the reset boots from the second flash */
#define  CTRL_MODE	0x60UL	/* what is reset: */
#define  CTRL_MODE_CHIP	0x20UL	/*   everything, else the SoC or the CPU */
#define  CTRL_1MHZ	0x10UL	/* AST2400: not the bus clock */
#define  CTRL_EXT	0x08UL	/* pulse on a pin as well */
#define  CTRL_RESET	0x02UL	/* expiry resets */
#define  CTRL_ENABLE	0x01UL
#define REG_SIZE	0x10

#define MIN_MS		1UL
#define MAX_MS		4294967UL	/* 2^32 us */

#define MAX_REQ		8

/* ---- PIO -------------------------------------------------------------------- */

/* words of the trans memory */
#define M_CTRL		0	/* out: read back */
#define M_RELOAD	1	/* out: read back */
#define M_WCTRL		2	/* in */
#define M_WRELOAD	3	/* in */
#define M_WORDS		4

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word, word <- register */
#define PUT(reg, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, OUT(R1, reg)
#define GET(w, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B4, (reg) }, \
			IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }

#define L_STATE		1	/* only read both registers */
#define L_START		2	/* M_WRELOAD, M_WCTRL, count from the start */
#define L_SET		3	/* M_WRELOAD, while stopped */
#define L_PING		4
#define L_CTRL		5	/* M_WCTRL */

static udi_pio_trans_t trans_list[] = {
	LABEL(L_START),
	IMM(R0, 0), OUT(R0, R_CTRL),	/* no other clock or mode while it counts */
	PUT(R_RELOAD, M_WRELOAD),
	IMM(R0, RESTART_MAGIC), OUT(R0, R_RESTART),
	LABEL(L_CTRL),
	PUT(R_CTRL, M_WCTRL),
	BR(L_STATE),
	LABEL(L_SET),
	PUT(R_RELOAD, M_WRELOAD),
	LABEL(L_PING),
	IMM(R0, RESTART_MAGIC), OUT(R0, R_RESTART),
	LABEL(L_STATE),
	GET(M_CTRL, R_CTRL),
	GET(M_RELOAD, R_RELOAD),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state -------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* who waits for the trans list that runs */
enum { W_NONE, W_BIND, W_REQUEST, W_POWER };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;	/* the bus bind cb; NULL: not bound */
	udi_cb_t	*io_gcb;
	udi_pio_handle_t regs;
	udi_ubit32_t	*mem;
	udi_boolean_t	running;	/* the driver, not the timer */
	udi_boolean_t	ast2400;
	char		attr[64];

	/* the hardware, as last read */
	udi_ubit32_t	ctrl, reload;

	int		work;		/* W_* */
	udi_index_t	label;		/* L_*, of that work */

	/* the child */
	udi_boolean_t	child_bound;
	udi_x_wdt_bind_cb_t *child_unbind;
	udi_x_wdt_ctrl_cb_t *cur;
	udi_x_wdt_ctrl_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_head, q_n;

	/* power */
	udi_mgmt_cb_t	*power;		/* SUSPEND or RESUME, until it is done */
	udi_ubit8_t	power_op;
	udi_boolean_t	suspended;	/* requests wait */
	udi_ubit32_t	saved_ctrl, saved_reload;

	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next(rdata_t *rd);

/* ---- the hardware's state --------------------------------------------------------- */

static udi_boolean_t
counting(const rdata_t *rd)
{
	return (rd->ctrl & CTRL_ENABLE) != 0;
}

/* The timeout in effect. 0: not known, as an AST2400 counts its bus clock. */
static udi_ubit32_t
timeout_ms(const rdata_t *rd)
{
	if ((rd->ast2400 && !(rd->ctrl & CTRL_1MHZ)) || rd->reload == 0)
		return 0;
	return rd->reload < 1000 ? 1 : rd->reload / 1000;
}

static void
fill_ack(const rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	cb->flags = counting(rd) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->reserved = 0;
	cb->timeout_ms = timeout_ms(rd);
	cb->time_left_ms = 0;
}

/* ---- the engine ------------------------------------------------------------------ */

static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	rd->bound_cb = NULL;
	if (st == UDI_OK && rd->ctrl == 0xFFFFFFFFUL)
		st = UDI_STAT_NOT_RESPONDING;
	if (st == UDI_OK) {
		rd->running = TRUE;
		udi_debug_printf("udi_aspeed_wdt: %s, control 0x%x\n",
				 counting(rd) ? "left running" : "stopped",
				 (unsigned)rd->ctrl);
	} else {
		/* The management agent unbinds next, which releases everything. */
		udi_debug_printf("udi_aspeed_wdt: no timer, control 0x%x\n",
				 (unsigned)rd->ctrl);
	}
	udi_channel_event_complete(cb, st);
}

static void
power_done(rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *cb = rd->power;

	rd->power = NULL;
	/* A driver that failed to resume still answers requests. */
	rd->suspended = rd->power_op == UDI_DMGMT_SUSPEND && st == UDI_OK;
	udi_devmgmt_ack(cb, 0, st);
}

/* Do the registers hold what the list has written? */
static udi_boolean_t
took(const rdata_t *rd)
{
	udi_ubit32_t mask = CTRL_ENABLE | CTRL_RESET | CTRL_MODE;

	if (rd->ast2400)
		mask |= CTRL_1MHZ;
	switch (rd->label) {
	case L_START:
		return ((rd->ctrl ^ rd->mem[M_WCTRL]) & mask) == 0 &&
			rd->reload == rd->mem[M_WRELOAD];
	case L_SET:
		return rd->reload == rd->mem[M_WRELOAD];
	case L_CTRL:
		return ((rd->ctrl ^ rd->mem[M_WCTRL]) & mask) == 0;
	default:
		return TRUE;
	}
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_x_wdt_ctrl_cb_t *cb = rd->cur;
	int work = rd->work;

	(void)buf;
	(void)result;
	rd->work = W_NONE;
	if (st == UDI_OK) {
		rd->ctrl = rd->mem[M_CTRL];
		rd->reload = rd->mem[M_RELOAD];
	}
	if (st != UDI_OK || !took(rd)) {
		st = UDI_STAT_HW_PROBLEM;
		udi_debug_printf("udi_aspeed_wdt: control 0x%x, reload 0x%x after a write\n",
				 (unsigned)rd->ctrl, (unsigned)rd->reload);
	}
	switch (work) {
	case W_BIND:
		bind_done(rd, st);
		return;
	case W_POWER:
		power_done(rd, st);
		break;
	default:
		rd->cur = NULL;
		fill_ack(rd, cb);
		udi_x_wdt_ctrl_ack(cb, st);
		break;
	}
	next(rd);
}

/* ctrl and reload: for the labels that write them */
static void
begin(rdata_t *rd, int work, udi_index_t label, udi_ubit32_t ctrl, udi_ubit32_t reload)
{
	rd->work = work;
	rd->label = label;
	rd->mem[M_WCTRL] = ctrl;
	rd->mem[M_WRELOAD] = reload;
	/* may call back before it returns: nothing after this */
	udi_pio_trans(trans_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

/*
 * What START writes. A device tree can ask for less than a reset of the whole
 * chip, for a pulse on a pin, or for the second flash, but the platform bus
 * does not pass these properties on. The firmware's choice stays as it is.
 */
static udi_ubit32_t
start_ctrl(const rdata_t *rd)
{
	udi_ubit32_t ctrl = rd->ctrl & (CTRL_EXT | CTRL_SECOND);

	ctrl |= rd->ctrl & CTRL_RESET ? rd->ctrl & CTRL_MODE : CTRL_MODE_CHIP;
	if (rd->ast2400)
		ctrl |= CTRL_1MHZ;
	return ctrl | CTRL_RESET | CTRL_ENABLE;
}

static void
request(rdata_t *rd, const udi_x_wdt_ctrl_cb_t *cb)
{
	udi_ubit32_t ms = cb->timeout_ms, reload = ms * 1000;

	if (ms == 0)
		reload = timeout_ms(rd) != 0 ? rd->reload : MAX_MS * 1000;
	switch (cb->op) {
	case UDI_X_WDT_START:
		begin(rd, W_REQUEST, L_START, start_ctrl(rd), reload);
		return;
	case UDI_X_WDT_SET_TIMEOUT:
		if (counting(rd)) {
			/* The firmware may have started it with another clock. */
			begin(rd, W_REQUEST, L_START, start_ctrl(rd), reload);
			return;
		}
		if (rd->ast2400 && !(rd->ctrl & CTRL_1MHZ)) {
			/* The reload value is meant for the clock of START. */
			begin(rd, W_REQUEST, L_START, rd->ctrl | CTRL_1MHZ, reload);
			return;
		}
		begin(rd, W_REQUEST, L_SET, 0, reload);
		return;
	case UDI_X_WDT_RESET_NOW:
		begin(rd, W_REQUEST, L_START, start_ctrl(rd) & ~CTRL_SECOND, MIN_MS * 1000);
		return;
	case UDI_X_WDT_STOP:
		begin(rd, W_REQUEST, L_CTRL, rd->ctrl & ~CTRL_ENABLE, 0);
		return;
	case UDI_X_WDT_PING:
		begin(rd, W_REQUEST, L_PING, 0, 0);
		return;
	default:				/* GET_STATUS */
		begin(rd, W_REQUEST, L_STATE, 0, 0);
		return;
	}
}

/*
 * The timer must not expire while nobody can reload it, so SUSPEND stops it.
 * RESUME writes both registers again, as they may have lost their contents,
 * and starts a full count if it was counting.
 */
static void
power(rdata_t *rd)
{
	if (rd->power_op == UDI_DMGMT_SUSPEND) {
		rd->saved_ctrl = rd->ctrl;
		rd->saved_reload = rd->reload;
		begin(rd, W_POWER, L_CTRL, rd->ctrl & ~CTRL_ENABLE, 0);
	} else {
		begin(rd, W_POWER, L_START, rd->saved_ctrl, rd->saved_reload);
	}
}

/* The engine is free: what now? */
static void
next(rdata_t *rd)
{
	udi_x_wdt_bind_cb_t *u = rd->child_unbind;

	if (rd->work != W_NONE)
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
		rd->running = FALSE;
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
	if (!rd->running || rd->child_bound || rd->unbind != NULL) {
		udi_x_wdt_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child_bound = TRUE;
	cb->max_req = MAX_REQ;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_RESET_NOW |
		UDI_X_WDT_CAP_SET_TIMEOUT;
	cb->flags = counting(rd) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	cb->min_timeout_ms = MIN_MS;
	cb->max_timeout_ms = MAX_MS;
	cb->step_ms = 1;
	cb->timeout_ms = timeout_ms(rd);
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
	rd->regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
regs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->regs = h;
	begin(rd, W_BIND, L_STATE, 0, 0);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, trans_list, NELEM(trans_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, M_WORDS * 4, UDI_MEM_MOVABLE);
}

static void
got_compatible(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t len)
{
	rdata_t *rd = gcb->context;

	rd->ast2400 = type == UDI_ATTR_STRING && len <= sizeof (rd->attr) &&
		udi_strcmp(rd->attr, "aspeed,ast2400-wdt") == 0;
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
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
		udi_debug_printf("udi_aspeed_wdt: no bus\n");
		udi_cb_free(UDI_GCB(cb));	/* the unbind will not see it */
		rd->bound_cb = NULL;
		udi_channel_event_complete(bound_cb, st);
		return;
	}
	rd->bus_gcb = UDI_GCB(cb);
	udi_instance_attr_get(got_compatible, rd->bus_gcb, "compatible", 0,
			      rd->attr, sizeof (rd->attr));
}

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_aspeed_wdt: unbound, %s\n",
			 counting(rd) ? "left running" : "stopped");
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
		if (!rd->running)
			break;
		udi_strcpy(a[0].attr_name, "identifier");
		udi_strcpy((char *)a[0].attr_value, "aspeed-wdt");
		a[0].attr_length = 11;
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
	if ((op == UDI_DMGMT_SUSPEND || op == UDI_DMGMT_RESUME) && rd->running &&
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
	{ CB_GCB, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
