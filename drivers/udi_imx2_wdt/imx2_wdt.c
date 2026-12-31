/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_imx2_wdt/imx2_wdt.c -- UDI driver for the watchdog of NXP's
 * (Freescale's) i.MX processors from the i.MX21 on, a udi_x_wdt provider. See
 * PROVENANCE.md. One region, strict C90.
 *
 * The timer counts half seconds. A few things about it are unusual:
 *
 * - Once enabled, it runs until the next reset of the chip. So there is no
 *   STOP, and SUSPEND is refused while it counts: the driver cannot tell
 *   whether the system will reach a sleep state that halts the timer.
 * - Several bits of the control register keep what the first write to it gave
 *   them. The driver therefore leaves the register alone until START, and
 *   keeps a timeout that is set before in memory.
 * - After a reset a second counter runs, which pulls the pin WDOG_B after 16
 *   seconds. The driver turns it off when it binds.
 *
 * The interrupt before an expiry is not used, as udi_x_wdt has no warning.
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

/* 16-bit registers */
#define R_CTRL		0x00
#define  CTRL_COUNT	0xFF00U	/* timeout in half seconds, less one */
#define  CTRL_NO_PIN	0x20U	/* clear: pull WDOG_B now */
#define  CTRL_NO_RESET	0x10U	/* clear: reset the chip now */
#define  CTRL_EXPIRE_PIN 0x08U	/* expiry pulls WDOG_B as well */
#define  CTRL_ENABLE	0x04U	/* cannot be cleared */
#define R_SERVICE	0x02
#define  SERVICE1	0x5555	/* these two in a row restart the count */
#define  SERVICE2	0xAAAA
#define R_CAUSE		0x04	/* of the last reset, read only */
#define  CAUSE_POWER_ON	0x10U
#define  CAUSE_TIMEOUT	0x02U
#define  CAUSE_SOFTWARE	0x01U
#define R_MISC		0x08
#define  MISC_POWER_DOWN 0x01	/* the counter for the first 16 seconds */
#define REG_SIZE	0x0A

/* A count of 0, half a second, is what the register holds after a reset. QEMU
 * resets at once if the timer is enabled with it, so it only serves RESET_NOW. */
#define STEP_MS		500UL
#define MIN_MS		1000UL
#define MAX_MS		128000UL

#define MAX_REQ		8

/* ---- PIO -------------------------------------------------------------------- */

/* words of the trans memory */
#define M_CTRL		0	/* out: read back */
#define M_CAUSE		1	/* out */
#define M_WCTRL		2	/* in */
#define M_WORDS		3

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B2, (reg) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* register <- word, word <- register */
#define PUT(reg, w)	IMM(R6, (w) * 4), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, R1 }, OUT(R1, reg)
#define GET(w, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + R1, B2, (reg) }, \
			IMM(R6, (w) * 4), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }

#define L_STATE		1	/* only read */
#define L_BIND		2	/* power-down counter off, read all */
#define L_START		3	/* M_WCTRL, count from the start */
#define L_PING		4
#define L_RESET		5	/* M_WCTRL three times, count from the start */

#define SERVICE		IMM(R0, SERVICE1), OUT(R0, R_SERVICE), \
			IMM(R0, SERVICE2), OUT(R0, R_SERVICE)

static udi_pio_trans_t trans_list[] = {
	LABEL(L_BIND),
	GET(M_CAUSE, R_CAUSE),
	{ UDI_PIO_IN + UDI_PIO_DIRECT + R0, B2, R_MISC },
	{ UDI_PIO_AND_IMM + R0, B2, 0xFFFF & ~MISC_POWER_DOWN },
	OUT(R0, R_MISC),
	BR(L_STATE),
	LABEL(L_RESET),
	/* i.MX6 erratum ERR004346: a software reset takes two writes within
	 * one period of the 32 kHz clock. Of three, two are. */
	PUT(R_CTRL, M_WCTRL),
	OUT(R1, R_CTRL),
	LABEL(L_START),
	PUT(R_CTRL, M_WCTRL),
	LABEL(L_PING),
	SERVICE,
	LABEL(L_STATE),
	GET(M_CTRL, R_CTRL),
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
	udi_ubit32_t	ctrl;		/* the register, as last read */
	udi_ubit32_t	ms;		/* timeout in effect, 0: none yet */
	udi_ubit8_t	boot_status;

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

	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next(rdata_t *rd);
static void begin(rdata_t *rd, int work, udi_index_t label, udi_ubit32_t ctrl);

/* ---- the hardware's state --------------------------------------------------------- */

static udi_boolean_t
counting(const rdata_t *rd)
{
	return (rd->ctrl & CTRL_ENABLE) != 0;
}

/* A value for the control register: count for ms, which is in range. The rest
 * stays as the firmware left it. Zeroes in the NO bits would act at once. */
static udi_ubit32_t
ctrl_for(const rdata_t *rd, udi_ubit32_t ms)
{
	return (rd->ctrl & ~CTRL_COUNT) | ((ms + STEP_MS - 1) / STEP_MS - 1) << 8 |
		CTRL_NO_PIN | CTRL_NO_RESET | CTRL_ENABLE;
}

static void
fill_ack(const rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	cb->flags = counting(rd) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = rd->boot_status;
	cb->reserved = 0;
	cb->timeout_ms = rd->ms;
	cb->time_left_ms = 0;
}

/* ---- the engine ------------------------------------------------------------------ */

static void
bind_done(rdata_t *rd, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;
	udi_ubit32_t cause = rd->mem[M_CAUSE];

	rd->bound_cb = NULL;
	if (st == UDI_OK && rd->ctrl == 0xFFFF)
		st = UDI_STAT_NOT_RESPONDING;
	if (st != UDI_OK) {
		/* The management agent unbinds next, which releases everything. */
		udi_debug_printf("udi_imx2_wdt: no timer, control 0x%x\n",
				 (unsigned)rd->ctrl);
		udi_channel_event_complete(cb, st);
		return;
	}
	if (cause & CAUSE_TIMEOUT)
		rd->boot_status = UDI_X_WDT_BOOT_WATCHDOG;
	else if (cause & CAUSE_SOFTWARE)
		rd->boot_status = UDI_X_WDT_BOOT_OTHER;
	else if (cause & CAUSE_POWER_ON)
		rd->boot_status = UDI_X_WDT_BOOT_POWER_ON;
	else
		rd->boot_status = UDI_X_WDT_BOOT_UNKNOWN;
	rd->running = TRUE;
	udi_debug_printf("udi_imx2_wdt: %s, control 0x%x, reset cause 0x%x\n",
			 counting(rd) ? "left running" : "stopped",
			 (unsigned)rd->ctrl, (unsigned)cause);
	udi_channel_event_complete(cb, UDI_OK);
}

static void
power_done(rdata_t *rd, udi_status_t st)
{
	udi_mgmt_cb_t *cb = rd->power;

	rd->power = NULL;
	if (rd->power_op == UDI_DMGMT_SUSPEND && st == UDI_OK && counting(rd))
		st = UDI_STAT_NOT_SUPPORTED;	/* it would expire */
	/* A driver that failed to resume still answers requests. */
	rd->suspended = rd->power_op == UDI_DMGMT_SUSPEND && st == UDI_OK;
	udi_devmgmt_ack(cb, 0, st);
}

static void
trans_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_x_wdt_ctrl_cb_t *cb = rd->cur;
	udi_ubit32_t wrote = rd->mem[M_WCTRL];
	int work = rd->work;

	(void)buf;
	(void)result;
	rd->work = W_NONE;
	if (st == UDI_OK) {
		rd->ctrl = rd->mem[M_CTRL];
		if (counting(rd))
			rd->ms = (((rd->ctrl & CTRL_COUNT) >> 8) + 1) * STEP_MS;
	} else {
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st == UDI_OK && (rd->label == L_START || rd->label == L_RESET) &&
	    ((rd->ctrl ^ wrote) & (CTRL_COUNT | CTRL_ENABLE)) != 0) {
		if (rd->label == L_RESET && (wrote & (CTRL_NO_PIN | CTRL_NO_RESET)) != 0) {
			/* Neither a reset nor a timer that will bring one soon.
			 * As a last resort, ask the chip and the board together. */
			begin(rd, W_REQUEST, L_RESET, wrote & ~(CTRL_NO_PIN | CTRL_NO_RESET));
			return;
		}
		/* After RESET_NOW, too: a reset may still come, but nothing
		 * promises it, and the client can try another way. */
		st = UDI_STAT_HW_PROBLEM;
	}
	if (st != UDI_OK)
		udi_debug_printf("udi_imx2_wdt: control 0x%x after writing 0x%x\n",
				 (unsigned)rd->ctrl, (unsigned)wrote);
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

/* ctrl: for the labels that write it */
static void
begin(rdata_t *rd, int work, udi_index_t label, udi_ubit32_t ctrl)
{
	rd->work = work;
	rd->label = label;
	rd->mem[M_WCTRL] = ctrl;
	/* may call back before it returns: nothing after this */
	udi_pio_trans(trans_done, rd->io_gcb, rd->regs, label, NULL, rd->mem);
}

static void
request(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	udi_ubit32_t ms = cb->timeout_ms != 0 ? cb->timeout_ms : rd->ms, ctrl;

	if (ms == 0)
		ms = MAX_MS;
	if (ms < MIN_MS)
		ms = MIN_MS;
	switch (cb->op) {
	case UDI_X_WDT_SET_TIMEOUT:
		if (!counting(rd)) {
			rd->ms = (ms + STEP_MS - 1) / STEP_MS * STEP_MS;
			begin(rd, W_REQUEST, L_STATE, 0);
			return;
		}
		/* FALLTHROUGH */
	case UDI_X_WDT_START:
		ctrl = ctrl_for(rd, ms);
		/* A timer that counts to this already only starts again. */
		begin(rd, W_REQUEST, ctrl == rd->ctrl ? L_PING : L_START, ctrl);
		return;
	case UDI_X_WDT_RESET_NOW:
		/*
		 * A software reset, or the pin if the firmware has chosen that
		 * for an expiry. In any case the timer, with its shortest
		 * timeout, is to follow within half a second.
		 */
		ctrl = ctrl_for(rd, STEP_MS);
		ctrl &= ~(ctrl & CTRL_EXPIRE_PIN ? CTRL_NO_PIN : CTRL_NO_RESET);
		begin(rd, W_REQUEST, L_RESET, ctrl);
		return;
	case UDI_X_WDT_PING:
		begin(rd, W_REQUEST, L_PING, 0);
		return;
	default:				/* GET_STATUS */
		begin(rd, W_REQUEST, L_STATE, 0);
		return;
	}
}

static void
power(rdata_t *rd)
{
	/* RESUME turns the power-down counter off again, in case the chip has
	 * lost its state. */
	begin(rd, W_POWER, rd->power_op == UDI_DMGMT_SUSPEND ? L_STATE : L_BIND, 0);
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
	cb->caps = UDI_X_WDT_CAP_RESET_NOW | UDI_X_WDT_CAP_SET_TIMEOUT;
	if (rd->boot_status != UDI_X_WDT_BOOT_UNKNOWN)
		cb->caps |= UDI_X_WDT_CAP_BOOT_STATUS;
	cb->flags = counting(rd) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = rd->boot_status;
	cb->min_timeout_ms = MIN_MS;
	cb->max_timeout_ms = MAX_MS;
	cb->step_ms = STEP_MS;
	cb->timeout_ms = rd->ms;
	udi_x_wdt_bind_ack(cb, UDI_OK);
}

/* The watchdog stays as it is (udi_x_wdt.h). */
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
	case UDI_X_WDT_PING:
	case UDI_X_WDT_GET_STATUS:
	case UDI_X_WDT_RESET_NOW:
		break;
	default:			/* STOP, or unknown */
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
	begin(rd, W_BIND, L_BIND, 0);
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
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_channel_event_cb_t *bound_cb = rd->bound_cb;

	(void)endianness;
	udi_dma_constraints_free(constraints);		/* no DMA */
	if (st != UDI_OK) {
		udi_debug_printf("udi_imx2_wdt: no bus\n");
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

	udi_pio_unmap(rd->regs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->bus_gcb = NULL;
	rd->unbind = NULL;
	udi_debug_printf("udi_imx2_wdt: unbound, %s\n",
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
		udi_strcpy((char *)a[0].attr_value, "imx2-wdt");
		a[0].attr_length = 9;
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
