/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_itco/itco.c -- UDI driver for the TCO watchdog in the LPC
 * bridge of Intel's ICH9, a udi_x_wdt provider (meta/wdt, 0x091 draft).
 * Written from the ICH9 datasheet. See PROVENANCE.md. One region, strict C90.
 *
 * The timer counts down in ticks of 0.6 s. Reaching zero sets TIMEOUT and
 * starts it again. Reaching zero once more resets the system, unless the
 * chipset's No Reboot bit is set. So the timeout of this driver is twice the
 * value in TCO_TMR, and a ping also has to clear TIMEOUT.
 *
 * No Reboot is in another address window than the timer. A request is a short
 * program of PIO trans lists, one for each visit to a window.
 *
 * The watchdog is "running" if the timer counts and No Reboot is clear. The
 * chipset's reset state, counting with No Reboot set, is not: it is harmless.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#ifndef UDI_X_WDT_VERSION
#define UDI_X_WDT_VERSION	0x091
#endif
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include <udi_x_wdt.h>

#define META_BUS	1
#define META_WDT	2

#define OPS_BUS		1
#define OPS_WDT		2

#define CB_BUS_BIND	1
#define CB_GCB		2

/* configuration space, mapped from 40h */
#define CFG_FIRST	0x40
#define CFG_SIZE	0xB4
#define C_PMBASE	(0x40 - CFG_FIRST)
#define  PMBASE_MASK	0xFF80UL
#define C_ACPI_CNTL	(0x44 - CFG_FIRST)
#define  ACPI_EN	0x80
#define C_RCBA		(0xF0 - CFG_FIRST)
#define  RCBA_EN	0x1
#define  RCBA_MASK	0xFFFFC000UL

/* register set 0: the ACPI I/O window, mapped from SMI_EN to its end */
#define SET_PM		UDI_PCI_BAR_0
#define PM_FIRST	0x30
#define PM_SIZE		0x50
#define P_SMI_EN	(0x30 - PM_FIRST)
#define  SMI_TCO_EN	0x2000
#define P_TCO		(0x60 - PM_FIRST)
#define P_RLD		(P_TCO + 0x00)	/* read: count; any write reloads */
#define P_STS1		(P_TCO + 0x04)
#define  STS1_TIMEOUT	0x0008
#define P_STS2		(P_TCO + 0x06)
#define  STS2_SECOND_TO	0x0002
#define  STS2_BOOT	0x0004
#define P_CNT1		(P_TCO + 0x08)
#define  CNT1_NMI_NOW	0x0100		/* writing 1 has an effect */
#define  CNT1_HALT	0x0800
#define P_TMR		(P_TCO + 0x12)
#define  TMR_MASK	0x03FF

/* register set 1: the chipset configuration window */
#define SET_RCBA	UDI_PCI_BAR_1
#define RCBA_GCS	0x3410
#define  GCS_NO_REBOOT	0x20

#define TICK_MS		600UL
#define STEP_MS		(2 * TICK_MS)
#define MIN_TICKS	2UL		/* the chip ignores 0 and 1 */
#define MAX_TICKS	1023UL
#define MIN_MS		(MIN_TICKS * STEP_MS)
#define MAX_MS		(MAX_TICKS * STEP_MS)

#define QUEUE		8

/* ---- PIO ------------------------------------------------------------------- */

/* The trans memory. */
enum { W_PMBASE, W_ACPI_CNTL, W_RCBA, W_GCS, W_SMI_EN, N_W };
enum { H_RLD, H_STS1, H_STS2, H_CNT1, H_TMR, H_NEW_TMR /* in */, N_H };
typedef struct {
	udi_ubit32_t	w[N_W];
	udi_ubit16_t	h[N_H];
} mem_t;
#define AT_W(i)	((i) * 4)
#define AT_H(i)	(N_W * 4 + (i) * 2)

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define IN(r, sz, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), sz, (reg) }
#define OUT(r, sz, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), sz, (reg) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B2, (v) }
#define ORI(r, sz, v)	{ UDI_PIO_OR_IMM + (r), sz, (v) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
/* word or half-word of the trans memory <- register */
#define GETW(i, reg)	IN(R1, B4, reg), IMM(R6, AT_W(i)), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, R1 }
#define GETH(i, reg)	IN(R1, B2, reg), IMM(R6, AT_H(i)), \
			{ UDI_PIO_STORE + UDI_PIO_MEM + R6, B2, R1 }
#define PUT(reg, v)	IMM(R0, v), OUT(R0, B2, reg)

static udi_pio_trans_t cfg_list[] = {
	GETW(W_PMBASE, C_PMBASE),
	GETW(W_ACPI_CNTL, C_ACPI_CNTL),
	GETW(W_RCBA, C_RCBA),
	ENDI(0)
};

/* Each entry ends in L_READ. There are no labels above 7. */
#define L_FORGET	0	/* the reason of the last reset */
#define L_READ		1
#define L_PREPARE	2	/* halt, H_NEW_TMR, forget old timeouts */
#define L_GO		3	/* load the counter and let it run */
#define L_CHANGE	4	/* H_NEW_TMR, applied at once if running */
#define L_PING		5
#define L_STORE		6	/* H_NEW_TMR only */
#define L_HALT		7

#define SET_TMR		IMM(R6, AT_H(H_NEW_TMR)), \
			{ UDI_PIO_LOAD + UDI_PIO_MEM + R6, B2, R1 }, \
			OUT(R1, B2, P_TMR)
#define HALT		IN(R0, B2, P_CNT1), \
			ANDI(R0, 0xFFFF & ~CNT1_NMI_NOW), \
			ORI(R0, B2, CNT1_HALT), OUT(R0, B2, P_CNT1)

static udi_pio_trans_t tco_list[] = {
	/* The datasheet wants two writes in this order. */
	PUT(P_STS2, STS2_SECOND_TO),
	PUT(P_STS2, STS2_BOOT),
	BR(L_READ),
	LABEL(L_PREPARE),
	HALT,
	SET_TMR,
	PUT(P_STS1, STS1_TIMEOUT),
	BR(L_READ),
	LABEL(L_GO),
	PUT(P_RLD, 1),
	IN(R0, B2, P_CNT1),
	ANDI(R0, 0xFFFF & ~(CNT1_NMI_NOW | CNT1_HALT)),
	OUT(R0, B2, P_CNT1),
	BR(L_READ),
	LABEL(L_CHANGE),
	SET_TMR,
	LABEL(L_PING),
	/* In this order the counter is full when TIMEOUT goes away. */
	PUT(P_RLD, 1),
	PUT(P_STS1, STS1_TIMEOUT),
	BR(L_READ),
	LABEL(L_STORE),
	SET_TMR,
	BR(L_READ),
	LABEL(L_HALT),
	HALT,
	LABEL(L_READ),
	GETW(W_SMI_EN, P_SMI_EN),
	GETH(H_RLD, P_RLD),
	GETH(H_STS1, P_STS1),
	GETH(H_STS2, P_STS2),
	GETH(H_CNT1, P_CNT1),
	GETH(H_TMR, P_TMR),
	ENDI(0)
};

/* No Reboot. Entries 2 and 3 end in 1, which reads the register back. */
#define G_READ		1
#define G_ARM		2	/* let the second timeout reset the system */
#define G_SAFE		3

static udi_pio_trans_t gcs_list[] = {
	LABEL(G_ARM),
	IN(R0, B4, 0),
	/* AND_IMM would clear bits 31:16 as well. */
	ORI(R0, B4, GCS_NO_REBOOT),
	IMM(R1, GCS_NO_REBOOT),
	{ UDI_PIO_XOR + R0, B4, R1 },
	OUT(R0, B4, 0),
	BR(G_READ),
	LABEL(G_SAFE),
	IN(R0, B4, 0),
	ORI(R0, B4, GCS_NO_REBOOT),
	OUT(R0, B4, 0),
	LABEL(G_READ),
	GETW(W_GCS, 0),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* Programs: labels in tco_list, or with GCS added in gcs_list. */
#define GCS		0x80
#define END		0xFF
static const udi_ubit8_t p_read[] = { GCS | G_READ, L_READ, END };
static const udi_ubit8_t p_start[] = { L_PREPARE, GCS | G_ARM, L_GO, END };
static const udi_ubit8_t p_change[] = { L_CHANGE, GCS | G_READ, END };
static const udi_ubit8_t p_store[] = { L_STORE, END };
static const udi_ubit8_t p_ping[] = { L_PING, GCS | G_READ, END };
static const udi_ubit8_t p_stop[] = { L_HALT, GCS | G_SAFE, END };
static const udi_ubit8_t p_tidy[] = { L_FORGET, END };
static const udi_ubit8_t p_tidy_halt[] = { L_FORGET, L_HALT, END };

/* ---- state ------------------------------------------------------------------- */

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} chan_t;

/* what the running program is for */
enum { RUN_NONE, RUN_CONFIG, RUN_PROBE, RUN_TIDY, RUN_REQUEST, RUN_POWER };
enum { CHILD_NONE, CHILD_BOUND, CHILD_LEAVING };

typedef struct {
	udi_init_context_t init_context;

	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_cb_t	*bus_gcb;		/* NULL: not bound to the bus */
	udi_cb_t	*io_gcb;
	udi_pio_handle_t cfg, tco, gcs;
	mem_t		*mem;
	udi_boolean_t	ready;

	int		run;			/* RUN_* */
	const udi_ubit8_t *program;		/* the step in progress */
	udi_ubit8_t	boot_status;

	udi_x_wdt_ctrl_cb_t *cur;
	udi_x_wdt_ctrl_cb_t *q[QUEUE];
	udi_ubit8_t	q_head, q_n;

	int		child;			/* CHILD_* */
	udi_x_wdt_bind_cb_t *child_unbind;

	udi_mgmt_cb_t	*power;			/* SUSPEND or RESUME */
	udi_ubit8_t	power_op;
	udi_boolean_t	suspended, rearm;
	udi_ubit16_t	saved_tmr;

	udi_mgmt_cb_t	*unbind;
} rdata_t;

static void next(rdata_t *rd);

/* ---- the hardware as last read --------------------------------------------------- */

static udi_boolean_t
running(rdata_t *rd)
{
	return !(rd->mem->h[H_CNT1] & CNT1_HALT) && !(rd->mem->w[W_GCS] & GCS_NO_REBOOT);
}

static udi_ubit32_t
timeout_ms(rdata_t *rd)
{
	return (rd->mem->h[H_TMR] & TMR_MASK) * STEP_MS;
}

/* The state part of every ack. */
static void
fill(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	udi_ubit32_t ticks;

	cb->flags = 0;
	cb->boot_status = rd->boot_status;
	cb->reserved = 0;
	cb->timeout_ms = timeout_ms(rd);
	cb->time_left_ms = 0;
	if (!running(rd))
		return;
	ticks = rd->mem->h[H_RLD] & TMR_MASK;
	if (!(rd->mem->h[H_STS1] & STS1_TIMEOUT))
		ticks += rd->mem->h[H_TMR] & TMR_MASK;
	cb->flags = UDI_X_WDT_F_RUNNING | UDI_X_WDT_F_TIME_LEFT;
	cb->time_left_ms = ticks * TICK_MS;
}

/* The TCO_TMR value for a timeout in range, rounded up. Bits 15:10 are
 * reserved and keep their value. */
static udi_ubit16_t
tmr_for(rdata_t *rd, udi_ubit32_t ms)
{
	udi_ubit32_t ticks = (ms + STEP_MS - 1) / STEP_MS;

	if (ticks < MIN_TICKS)
		ticks = MIN_TICKS;
	return (udi_ubit16_t)((rd->mem->h[H_TMR] & ~TMR_MASK) | ticks);
}

/* ---- programs --------------------------------------------------------------------- */

static void step_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st,
		      udi_ubit16_t result);
static void finished(rdata_t *rd, udi_boolean_t ok);

static void
step(rdata_t *rd)
{
	udi_ubit8_t s = *rd->program;

	udi_pio_trans(step_done, rd->io_gcb, s & GCS ? rd->gcs : rd->tco,
		      (udi_index_t)(s & ~GCS), NULL, rd->mem);
}

static void
start(rdata_t *rd, int run, const udi_ubit8_t *program)
{
	udi_assert(rd->run == RUN_NONE);
	rd->run = run;
	rd->program = program;
	step(rd);
}

static void
step_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	/* Do not start the timer if the "No Reboot" strap wins. */
	if (st != UDI_OK || (*rd->program == (GCS | G_ARM) &&
			     (rd->mem->w[W_GCS] & GCS_NO_REBOOT))) {
		finished(rd, FALSE);
		return;
	}
	if (*++rd->program != END)
		step(rd);
	else
		finished(rd, TRUE);
}

/* Start counting with TCO_TMR = tmr. */
static void
arm(rdata_t *rd, int run, udi_ubit16_t tmr)
{
	rd->mem->h[H_NEW_TMR] = tmr;
	start(rd, run, running(rd) ? p_change : p_start);
}

/* ---- requests ------------------------------------------------------------------------ */

static void
answer(rdata_t *rd, udi_status_t st)
{
	udi_x_wdt_ctrl_cb_t *cb = rd->cur;

	rd->cur = NULL;
	fill(rd, cb);
	udi_x_wdt_ctrl_ack(cb, st);
}

static void
request(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	udi_ubit16_t tmr = rd->mem->h[H_TMR];

	switch (cb->op) {
	case UDI_X_WDT_START:
		if (cb->timeout_ms != 0)
			tmr = tmr_for(rd, cb->timeout_ms);
		else if ((tmr & TMR_MASK) < MIN_TICKS)
			tmr = tmr_for(rd, MIN_MS);
		arm(rd, RUN_REQUEST, tmr);
		return;
	case UDI_X_WDT_RESET_NOW:
		arm(rd, RUN_REQUEST, tmr_for(rd, MIN_MS));
		return;
	case UDI_X_WDT_SET_TIMEOUT:
		rd->mem->h[H_NEW_TMR] = tmr_for(rd, cb->timeout_ms);
		start(rd, RUN_REQUEST, running(rd) ? p_change : p_store);
		return;
	case UDI_X_WDT_STOP:
		start(rd, RUN_REQUEST, p_stop);
		return;
	case UDI_X_WDT_PING:
		/* A reload could start a timer that is not ours yet. */
		start(rd, RUN_REQUEST, running(rd) ? p_ping : p_read);
		return;
	default:				/* GET_STATUS */
		start(rd, RUN_REQUEST, p_read);
		return;
	}
}

/* Did the registers take what the request wrote? */
static udi_boolean_t
took(rdata_t *rd, udi_ubit8_t op)
{
	udi_boolean_t same = rd->mem->h[H_TMR] == rd->mem->h[H_NEW_TMR];

	switch (op) {
	case UDI_X_WDT_START:
	case UDI_X_WDT_RESET_NOW:
		return same && running(rd);
	case UDI_X_WDT_SET_TIMEOUT:
		return same;
	case UDI_X_WDT_STOP:
		return (rd->mem->h[H_CNT1] & CNT1_HALT) != 0;
	default:
		return TRUE;
	}
}

/* ---- power (udi_x_wdt.h "Power") --------------------------------------------------------- */

static void
power_start(rdata_t *rd)
{
	if (rd->power_op == UDI_DMGMT_SUSPEND) {
		rd->suspended = TRUE;
		rd->rearm = running(rd);
		rd->saved_tmr = rd->mem->h[H_TMR];
		start(rd, RUN_POWER, rd->rearm ? p_stop : p_read);
	} else if (rd->rearm) {
		arm(rd, RUN_POWER, rd->saved_tmr);
	} else {
		start(rd, RUN_POWER, p_read);
	}
}

static void
power_done(rdata_t *rd, udi_boolean_t ok)
{
	udi_mgmt_cb_t *cb = rd->power;

	if (rd->rearm)
		ok = ok && running(rd) == (rd->power_op == UDI_DMGMT_RESUME);
	/* After a failed suspend the watchdog may still run, so the client has
	 * to be able to ping it. */
	if (rd->power_op == UDI_DMGMT_RESUME || !ok)
		rd->suspended = rd->rearm = FALSE;
	rd->power = NULL;
	udi_devmgmt_ack(cb, 0, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

/* ---- bind ------------------------------------------------------------------------------------ */

static void
bind_fail(rdata_t *rd, const char *why, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* The management agent unbinds next, which releases everything. */
	udi_debug_printf("udi_itco: bind failed: %s\n", why);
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
	rd->cfg = rd->tco = rd->gcs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
gcs_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->gcs = h;
	start(rd, RUN_PROBE, p_read);
}

static void
tco_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->tco = h;
	udi_pio_map(gcs_mapped, gcb, SET_RCBA, RCBA_GCS, 4, gcs_list,
		    NELEM(gcs_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

/* The windows exist only if firmware has placed and enabled them. */
static void
cfg_read(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	const udi_ubit32_t *w = rd->mem->w;

	(void)buf;
	(void)result;
	rd->run = RUN_NONE;
	if (st != UDI_OK) {
		bind_fail(rd, "no configuration space", UDI_STAT_CANNOT_BIND);
		return;
	}
	if ((w[W_PMBASE] & PMBASE_MASK) == 0 || !(w[W_ACPI_CNTL] & ACPI_EN)) {
		bind_fail(rd, "the ACPI I/O window is off", UDI_STAT_CANNOT_BIND);
		return;
	}
	if ((w[W_RCBA] & RCBA_MASK) == 0 || !(w[W_RCBA] & RCBA_EN)) {
		bind_fail(rd, "the chipset window is off", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_pio_map(tco_mapped, rd->bus_gcb, SET_PM, PM_FIRST, PM_SIZE, tco_list,
		    NELEM(tco_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
cfg_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	rd->cfg = h;
	rd->run = RUN_CONFIG;
	udi_pio_trans(cfg_read, rd->io_gcb, h, 0, NULL, rd->mem);
}

static void
got_mem(udi_cb_t *gcb, void *mem)
{
	rdata_t *rd = gcb->context;

	rd->mem = mem;
	udi_pio_map(cfg_mapped, gcb, UDI_PCI_CONFIG_SPACE, CFG_FIRST, CFG_SIZE,
		    cfg_list, NELEM(cfg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->io_gcb = new_cb;
	udi_mem_alloc(got_mem, gcb, sizeof (mem_t), UDI_MEM_MOVABLE);
}

static void
bus_bind_ack(udi_bus_bind_cb_t *cb, udi_dma_constraints_t constraints,
	     udi_ubit8_t endianness, udi_status_t st)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)endianness;
	if (st != UDI_OK) {
		bind_fail(rd, "no bus", st);
		return;
	}
	udi_dma_constraints_free(constraints);
	rd->bus_gcb = UDI_GCB(cb);
	udi_cb_alloc(got_gcb, rd->bus_gcb, CB_GCB, UDI_NULL_CHANNEL);
}

/* The first look at the timer. */
static void
probed(rdata_t *rd, udi_boolean_t ok)
{
	const mem_t *m = rd->mem;
	udi_boolean_t idle;

	/* A port that nothing decodes reads as ones. */
	if (!ok || m->h[H_CNT1] == 0xFFFF || m->h[H_TMR] == 0xFFFF) {
		bind_fail(rd, "no TCO timer", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (m->h[H_STS2] & STS2_SECOND_TO)
		rd->boot_status = UDI_X_WDT_BOOT_WATCHDOG;
	udi_debug_printf("udi_itco: CNT1 %04x TMR %04x STS %04x %04x GCS %08x: %s\n",
			 (unsigned)m->h[H_CNT1], (unsigned)m->h[H_TMR], (unsigned)m->h[H_STS1],
			 (unsigned)m->h[H_STS2], (unsigned)m->w[W_GCS],
			 running(rd) ? "left running" : "stopped");
	if (m->w[W_SMI_EN] & SMI_TCO_EN)
		udi_debug_printf("udi_itco: firmware takes the timer's SMI and may "
				 "keep the watchdog from expiring\n");
	/* A timer that counts without effect would record a second timeout
	 * that no reset followed. Halt it, unless firmware uses it. */
	idle = (m->w[W_GCS] & GCS_NO_REBOOT) && !(m->h[H_CNT1] & CNT1_HALT) &&
	       !(m->w[W_SMI_EN] & SMI_TCO_EN);
	start(rd, RUN_TIDY, idle ? p_tidy_halt : p_tidy);
}

static void
bound(rdata_t *rd, udi_boolean_t ok)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	if (!ok) {
		bind_fail(rd, "PIO", UDI_STAT_HW_PROBLEM);
		return;
	}
	rd->ready = TRUE;
	rd->bound_cb = NULL;
	udi_channel_event_complete(cb, UDI_OK);
}

/* ---- the engine --------------------------------------------------------------------------------- */

static void
finished(rdata_t *rd, udi_boolean_t ok)
{
	int was = rd->run;

	rd->run = RUN_NONE;
	switch (was) {
	case RUN_PROBE:
		probed(rd, ok);
		return;
	case RUN_TIDY:
		bound(rd, ok);
		return;
	case RUN_REQUEST:
		ok = ok && took(rd, rd->cur->op);
		if (!ok)
			udi_debug_printf("udi_itco: request %u failed: CNT1 %04x TMR "
					 "%04x GCS %08x\n", (unsigned)rd->cur->op,
					 (unsigned)rd->mem->h[H_CNT1],
					 (unsigned)rd->mem->h[H_TMR],
					 (unsigned)rd->mem->w[W_GCS]);
		answer(rd, ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
		break;
	default:				/* RUN_POWER */
		power_done(rd, ok);
		break;
	}
	next(rd);
}

/* Look for work after anything has ended. */
static void
next(rdata_t *rd)
{
	udi_x_wdt_bind_cb_t *leaving = rd->child_unbind;

	if (rd->run != RUN_NONE)
		return;
	if (leaving != NULL) {			/* its queue is empty */
		rd->child_unbind = NULL;
		rd->child = CHILD_NONE;
		udi_x_wdt_unbind_ack(leaving);
	}
	if (rd->unbind != NULL) {
		if (rd->bus_gcb != NULL) {
			udi_cb_t *gcb = rd->bus_gcb;

			rd->ready = FALSE;
			rd->bus_gcb = NULL;
			udi_bus_unbind_req(UDI_MCB(gcb, udi_bus_bind_cb_t));
		}
		return;
	}
	if (rd->power != NULL) {
		power_start(rd);
		return;
	}
	if (rd->q_n == 0 || rd->suspended)
		return;
	rd->cur = rd->q[rd->q_head];
	rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
	rd->q_n--;
	request(rd, rd->cur);
}

/* ---- udi_x_wdt provider ---------------------------------------------------------------------------- */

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
	if (!rd->ready || rd->child != CHILD_NONE || rd->unbind != NULL) {
		udi_x_wdt_bind_ack(cb, UDI_STAT_CANNOT_BIND);
		return;
	}
	rd->child = CHILD_BOUND;
	cb->max_req = QUEUE;
	cb->n_ind = 0;
	cb->instance_flags = 0;
	cb->caps = UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_TIME_LEFT |
		   UDI_X_WDT_CAP_BOOT_STATUS | UDI_X_WDT_CAP_RESET_NOW |
		   UDI_X_WDT_CAP_SET_TIMEOUT;
	cb->flags = running(rd) ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = rd->boot_status;
	cb->min_timeout_ms = MIN_MS;
	cb->max_timeout_ms = MAX_MS;
	cb->step_ms = STEP_MS;
	cb->timeout_ms = timeout_ms(rd);
	udi_x_wdt_bind_ack(cb, UDI_OK);
}

/* The watchdog stays as it is (udi_x_wdt.h). */
static void
wdt_unbind_req(udi_x_wdt_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_x_wdt_ctrl_cb_t *q;

	rd->child = CHILD_LEAVING;
	while (rd->q_n > 0) {
		q = rd->q[rd->q_head];
		rd->q_head = (udi_ubit8_t)((rd->q_head + 1) % QUEUE);
		rd->q_n--;
		fill(rd, q);
		udi_x_wdt_ctrl_ack(q, UDI_STAT_TERMINATED);
	}
	rd->child_unbind = cb;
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
		break;
	}
	if (rd->child != CHILD_BOUND)
		st = UDI_STAT_INVALID_STATE;
	else if (st == UDI_OK && rd->q_n == QUEUE)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		if (rd->mem != NULL)
			fill(rd, cb);
		udi_x_wdt_ctrl_ack(cb, st);
		return;
	}
	rd->q[(rd->q_head + rd->q_n) % QUEUE] = cb;
	rd->q_n++;
	next(rd);
}

/* ---- management ------------------------------------------------------------------------------------- */

static void
bus_unbind_ack(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;
	udi_mgmt_cb_t *mgmt = rd->unbind;

	udi_pio_unmap(rd->cfg);
	udi_pio_unmap(rd->tco);
	udi_pio_unmap(rd->gcs);
	if (rd->mem != NULL)
		udi_mem_free(rd->mem);
	rd->mem = NULL;
	if (rd->io_gcb != NULL)
		udi_cb_free(rd->io_gcb);
	udi_cb_free(UDI_GCB(cb));
	rd->unbind = NULL;
	udi_devmgmt_ack(mgmt, 0, UDI_OK);
}

/* The driver does not attach the interrupt. */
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
		udi_strcpy((char *)a[0].attr_value, "ich9-tco");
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
	if ((op == UDI_DMGMT_SUSPEND || op == UDI_DMGMT_RESUME) && rd->ready &&
	    rd->power == NULL && rd->unbind == NULL &&
	    (op == UDI_DMGMT_SUSPEND) != rd->suspended) {
		rd->power = cb;
		rd->power_op = op;
		next(rd);
		return;
	}
	if (op != UDI_DMGMT_UNBIND || rd->bus_gcb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	rd->unbind = cb;
	next(rd);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables --------------------------------------------------------------------------------------- */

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

static const udi_ubit8_t op_flags[8] = { 0 };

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
