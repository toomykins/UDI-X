/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sifive_wdt/sfwdt.c -- UDI driver for the watchdog in the
 * always-on (AON) block of SiFive's FE310: a udi_x_wdt provider
 * (meta/wdt/udi_x_wdt.h, 0x091 draft). See PROVENANCE.md. One region, strict
 * C90.
 *
 * A 31-bit counter runs at about 32768 Hz. 16 of its bits, from a chosen one
 * on, are compared with a register, and the chip resets once they are as
 * large. Each register write needs a key before it.
 *
 * Every request is one PIO transaction, with its parameters in the scratch
 * space of its own control block. The interrupt is not used: it comes at the
 * same moment as the reset. The other parts of the block, a clock that counts
 * from power-on and the power management, are left alone.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_X_WDT_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_wdt.h>

#define META_BUS	1
#define META_WDT	2

#define OPS_BUS		1
#define OPS_WDT		2

#define CB_BUS_BIND	1
#define CB_CTRL		2
#define CB_GCB		3

#define CLOCK		32768UL		/* if the platform does not say */
#define CLOCK_MIN	1000UL
#define CLOCK_MAX	1000000UL
/* The registers need a tick or two to change. This is far above that. */
#define MIN_MS		10UL
#define DEFAULT_MS	60000UL		/* START before anybody set a time */
#define MAX_REQ		8		/* at once */

/* Registers, 32 bits wide */
#define CFG		0x00
#define  CFG_SCALE	0x0000000FUL	/* the lowest bit that is compared */
#define  CFG_RSTEN	0x00000100UL	/* reset the chip */
#define  CFG_ZEROCMP	0x00000200UL	/* or start again instead */
#define  CFG_ALWAYS	0x00001000UL
#define  CFG_AWAKE	0x00002000UL	/* count, except while the CPU sleeps */
#define  CFG_ENABLE	(CFG_ALWAYS | CFG_AWAKE)
#define  CFG_RESERVED	0xEFFFCCF0UL
#define COUNT		0x08
#define FEED		0x18
#define  FOOD		0xD09F00DUL
#define KEY		0x1C
#define  KEY_VALUE	0x51F15EUL	/* allows one write */
#define CMP		0x20		/* 16 bits */
#define PMUCAUSE	0x144
#define  CAUSE_WAKEUP	0x003		/* 0: it was a reset */
#define  CAUSE_RESET(v)	((v) >> 8 & 3)
#define REG_SIZE	0x148

/* ---- PIO ------------------------------------------------------------------- */

/* Words of the scratch space */
#define S_CFG		0	/* in: to write and to compare */
#define S_CMP		1
#define S_KEY		2
#define S_FOOD		3
#define S_CFG_NOW	4	/* out */
#define S_CMP_NOW	5
#define S_COUNT		6
#define S_CAUSE		7
#define S_WORDS		8

#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
/* CPU register <- word, word <- CPU register. R6 is the address. */
#define LOAD(r, w)	IMM(R6, (w) * 4), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define STORE(w, r)	IMM(R6, (w) * 4), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }
#define SAVE(w, reg)	IN(R0, reg), STORE(w, R0)
/* register <- word, after the key */
#define PUT(reg, w)	LOAD(R0, S_KEY), LOAD(R1, w), OUT(R0, KEY), OUT(R1, reg)

#define L_READ		1
#define L_SET		2	/* the comparator and CFG */
#define L_CFG		3
#define L_FEED		4

static udi_pio_trans_t reg_list[] = {
	/* The counter is 0 while the comparator and the scale do not match
	 * each other, so a running watchdog does not fire in between. */
	LABEL(L_SET),
	PUT(FEED, S_FOOD), PUT(CMP, S_CMP),
	LABEL(L_CFG),
	PUT(CFG, S_CFG),
	LABEL(L_FEED),
	PUT(FEED, S_FOOD),
	LABEL(L_READ),
	SAVE(S_CFG_NOW, CFG), SAVE(S_CMP_NOW, CMP), SAVE(S_COUNT, COUNT),
	ENDI(0)
};

/* Why the chip was last reset */
static udi_pio_trans_t cause_list[] = {
	SAVE(S_CAUSE, PMUCAUSE),
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

/* ---- state ------------------------------------------------------------------- */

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
	udi_pio_handle_t cause_regs;
	udi_ubit32_t	clock;
	udi_ubit8_t	boot;			/* UDI_X_WDT_BOOT_xxx */
	udi_boolean_t	running;

	/* What the registers get, or have. Nobody else writes them. */
	udi_ubit32_t	enable;			/* CFG_ENABLE bits, 0: stopped */
	udi_ubit32_t	shift, cmp;
	udi_boolean_t	known;			/* these two are set */

	udi_cb_t	*pm_gcb;
	udi_mgmt_cb_t	*pm;			/* a suspend or resume */
	udi_ubit8_t	pm_op;
	udi_boolean_t	suspended;		/* requests wait in q */
	udi_x_wdt_ctrl_cb_t *q[MAX_REQ];
	udi_ubit8_t	q_n;

	udi_boolean_t	child_bound;
	udi_ubit32_t	busy;			/* requests not answered */
	udi_x_wdt_bind_cb_t *child_unbind;	/* waits for them */
	udi_mgmt_cb_t	*unbind;
} rdata_t;

/* ---- requests ------------------------------------------------------------------ */

static udi_ubit32_t scale(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c);

static udi_ubit32_t
timeout_ms(rdata_t *rd)
{
	return rd->known ? scale(rd->cmp << rd->shift, 1000, rd->clock) : 0;
}

static udi_ubit32_t
max_ms(rdata_t *rd)
{
	return scale(0xFFFFUL << CFG_SCALE, 1000, rd->clock);
}

/* The last thing done with a request. Nothing may follow it. */
static void
answer(udi_x_wdt_ctrl_cb_t *cb, udi_status_t st)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_x_wdt_bind_cb_t *u = rd->child_unbind;

	if (rd->enable != 0)
		cb->flags |= UDI_X_WDT_F_RUNNING;
	cb->boot_status = rd->boot;
	cb->reserved = 0;
	cb->timeout_ms = timeout_ms(rd);
	udi_x_wdt_ctrl_ack(cb, st);
	if (--rd->busy == 0 && u != NULL) {
		rd->child_unbind = NULL;
		udi_x_wdt_unbind_ack(u);
	}
}

/* a * b / c, rounded down. All ones if that is too large. c is at most
 * 10^9, so that nothing here overflows. */
static udi_ubit32_t
scale(udi_ubit32_t a, udi_ubit32_t b, udi_ubit32_t c)
{
	udi_ubit32_t whole = b / c, q = 0, r = 0, bit;

	b %= c;
	for (bit = 0x80000000UL; bit != 0; bit >>= 1) {
		r = 2 * r + (a & bit ? b : 0);
		q = 2 * q + r / c;
		r %= c;
	}
	if (whole != 0 && (a > 0xFFFFFFFFUL / whole ||
			   a * whole > 0xFFFFFFFFUL - q))
		return 0xFFFFFFFFUL;
	return a * whole + q;
}

/* Set the shortest time that is not below this. */
static void
set_timeout(rdata_t *rd, udi_ubit32_t ms)
{
	udi_ubit32_t ticks;

	if (ms < MIN_MS)
		ms = MIN_MS;
	ticks = scale(ms, rd->clock, 1000);
	if (scale(ticks, 1000, rd->clock) < ms)
		ticks++;
	for (rd->shift = 0; (ticks - 1) >> rd->shift > 0xFFFE; rd->shift++)
		;
	rd->cmp = ((ticks - 1) >> rd->shift) + 1;
	rd->known = TRUE;
}

/* The words that every transaction needs. */
static void
fill(rdata_t *rd, udi_ubit32_t *s)
{
	s[S_CFG] = rd->shift | rd->enable | (rd->enable != 0 ? CFG_RSTEN : 0);
	s[S_CMP] = rd->cmp;
	s[S_KEY] = KEY_VALUE;
	s[S_FOOD] = FOOD;
}

/* The registers have what they should. As long as nobody has set a time they
 * can have anything, and the watchdog is off or somebody's plain timer. */
static udi_boolean_t
right(rdata_t *rd, const udi_ubit32_t *s)
{
	if (!rd->known)
		return (s[S_CFG_NOW] & CFG_RESERVED) == 0;
	return ((s[S_CFG_NOW] ^ s[S_CFG]) & (CFG_RESERVED | CFG_ENABLE | CFG_RSTEN |
					     CFG_ZEROCMP | CFG_SCALE)) == 0 &&
		s[S_CMP_NOW] == s[S_CMP];
}

static void
io_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	udi_x_wdt_ctrl_cb_t *cb = UDI_MCB(gcb, udi_x_wdt_ctrl_cb_t);
	rdata_t *rd = ((chan_t *)gcb->context)->rdata;
	udi_ubit32_t *s = gcb->scratch, end = s[S_CMP] << (s[S_CFG] & CFG_SCALE);

	(void)buf;
	(void)result;
	if (st != UDI_OK || !right(rd, s)) {
		udi_debug_printf("sfwdt: op %u: CFG %x, comparator %x\n",
				 (unsigned)cb->op, (unsigned)s[S_CFG_NOW],
				 (unsigned)s[S_CMP_NOW]);
		answer(cb, UDI_STAT_HW_PROBLEM);
		return;
	}
	if ((s[S_CFG] & CFG_ENABLE) && s[S_COUNT] <= end) {
		cb->flags = UDI_X_WDT_F_TIME_LEFT;
		cb->time_left_ms = scale(end - s[S_COUNT], 1000, rd->clock);
	}
	answer(cb, UDI_OK);
}

static void
start(rdata_t *rd, udi_x_wdt_ctrl_cb_t *cb)
{
	udi_index_t label = L_SET;

	switch (cb->op) {
	case UDI_X_WDT_SET_TIMEOUT:
		set_timeout(rd, cb->timeout_ms);
		break;
	case UDI_X_WDT_RESET_NOW:
		set_timeout(rd, MIN_MS);
		rd->enable = CFG_ALWAYS;
		break;
	case UDI_X_WDT_START:
		if (cb->timeout_ms != 0)
			set_timeout(rd, cb->timeout_ms);
		else if (!rd->known)
			set_timeout(rd, DEFAULT_MS);
		rd->enable = CFG_ALWAYS;
		break;
	case UDI_X_WDT_STOP:
		rd->enable = 0;
		label = L_CFG;
		break;
	case UDI_X_WDT_PING:
		label = L_FEED;
		break;
	default:				/* GET_STATUS */
		label = L_READ;
		break;
	}
	cb->time_left_ms = 0;
	fill(rd, UDI_GCB(cb)->scratch);
	udi_pio_trans(io_done, UDI_GCB(cb), rd->regs, label, NULL, NULL);
}

/* ---- power -------------------------------------------------------------------------- */

static void
pm_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_mgmt_cb_t *cb = rd->pm;
	udi_ubit8_t i, n = rd->q_n;

	(void)buf;
	(void)result;
	if (st == UDI_OK && !right(rd, gcb->scratch))
		st = UDI_STAT_HW_PROBLEM;
	rd->pm = NULL;
	if (rd->pm_op == UDI_DMGMT_RESUME || st != UDI_OK) {
		rd->suspended = FALSE;
		rd->q_n = 0;
		for (i = 0; i < n; i++)
			start(rd, rd->q[i]);
	}
	udi_devmgmt_ack(cb, 0, st);
}

/* While the system sleeps nobody can feed the watchdog, so it has to stop.
 * enable remembers whether it ran. */
static void
pm_start(rdata_t *rd, udi_mgmt_cb_t *cb, udi_ubit8_t op)
{
	udi_ubit32_t *s = rd->pm_gcb->scratch;
	udi_index_t label = rd->enable != 0 ? L_CFG : L_READ;

	rd->pm = cb;
	rd->pm_op = op;
	rd->suspended = TRUE;			/* until a resume, or a failure */
	fill(rd, s);
	if (op == UDI_DMGMT_SUSPEND)
		s[S_CFG] &= ~(CFG_ENABLE | CFG_RSTEN);
	else if (rd->enable != 0)
		label = L_SET;
	udi_pio_trans(pm_done, rd->pm_gcb, rd->regs, label, NULL, NULL);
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
	cb->caps = UDI_X_WDT_CAP_STOP | UDI_X_WDT_CAP_TIME_LEFT |
		UDI_X_WDT_CAP_RESET_NOW | UDI_X_WDT_CAP_SET_TIMEOUT;
	if (rd->boot != UDI_X_WDT_BOOT_UNKNOWN)
		cb->caps |= UDI_X_WDT_CAP_BOOT_STATUS;
	cb->flags = rd->enable != 0 ? UDI_X_WDT_F_RUNNING : 0;
	cb->boot_status = rd->boot;
	cb->min_timeout_ms = MIN_MS;
	cb->max_timeout_ms = max_ms(rd);
	cb->step_ms = 0;			/* it grows with the time */
	cb->timeout_ms = timeout_ms(rd);
	udi_x_wdt_bind_ack(cb, UDI_OK);
}

/* The watchdog goes on. That is a rule of udi_x_wdt.h. */
static void
wdt_unbind_req(udi_x_wdt_bind_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;

	rd->child_bound = FALSE;
	while (rd->q_n > 0)
		answer(rd->q[--rd->q_n], UDI_STAT_TERMINATED);
	/* A transaction takes microseconds. It is not cut short. */
	if (rd->busy != 0)
		rd->child_unbind = cb;
	else
		udi_x_wdt_unbind_ack(cb);
}

static void
wdt_ctrl_req(udi_x_wdt_ctrl_cb_t *cb)
{
	rdata_t *rd = ((chan_t *)UDI_GCB(cb)->context)->rdata;
	udi_status_t st = UDI_OK;

	cb->flags = 0;
	rd->busy++;				/* answer() takes it off */
	if (!rd->child_bound)
		st = UDI_STAT_INVALID_STATE;
	else if (cb->op > UDI_X_WDT_RESET_NOW)
		st = UDI_STAT_NOT_SUPPORTED;
	else if ((cb->op == UDI_X_WDT_SET_TIMEOUT && cb->timeout_ms == 0) ||
		 ((cb->op == UDI_X_WDT_SET_TIMEOUT || cb->op == UDI_X_WDT_START) &&
		  cb->timeout_ms > max_ms(rd)))
		st = UDI_STAT_NOT_UNDERSTOOD;
	else if (rd->busy > MAX_REQ)
		st = UDI_STAT_BUSY;
	if (st != UDI_OK) {
		cb->time_left_ms = 0;
		answer(cb, st);
	} else if (rd->suspended)
		rd->q[rd->q_n++] = cb;
	else
		start(rd, cb);
}

/* ---- bind, in the order of the functions ------------------------------------------- */

static void
bind_done(rdata_t *rd, const char *problem, udi_status_t st)
{
	udi_channel_event_cb_t *cb = rd->bound_cb;

	/* After a failure the management agent unbinds, which frees the rest. */
	if (st != UDI_OK)
		udi_debug_printf("sfwdt: bind failed: %s\n", problem);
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
	rd->regs = rd->cause_regs = UDI_NULL_PIO_HANDLE;
	udi_bus_bind_req(UDI_MCB(cb->params.parent_bound.bind_cb, udi_bus_bind_cb_t));
}

static void
probed(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t *s = gcb->scratch, cfg = s[S_CFG_NOW];

	(void)buf;
	(void)result;
	/* An absent block reads as all ones. */
	if (st != UDI_OK || (cfg & CFG_RESERVED) || s[S_CMP_NOW] >> 16 ||
	    s[S_COUNT] >> 31) {
		bind_done(rd, "no watchdog", UDI_STAT_CANNOT_BIND);
		return;
	}
	/* Firmware may have started it. If it is off, or used as a plain timer,
	 * the other bits and the comparator can be anything. */
	if ((cfg & CFG_ENABLE) && (cfg & CFG_RSTEN)) {
		rd->enable = cfg & CFG_ENABLE;
		rd->shift = cfg & CFG_SCALE;
		rd->cmp = s[S_CMP_NOW];
		rd->known = TRUE;
	}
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
	udi_pio_trans(probed, gcb, h, L_READ, NULL, NULL);
}

static void
got_cause(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;
	udi_ubit32_t cause = ((udi_ubit32_t *)gcb->scratch)[S_CAUSE];

	(void)buf;
	(void)result;
	rd->boot = UDI_X_WDT_BOOT_UNKNOWN;
	if (st == UDI_OK && (cause & CAUSE_WAKEUP) == 0)
		rd->boot = CAUSE_RESET(cause) == 0 ? UDI_X_WDT_BOOT_POWER_ON :
			   CAUSE_RESET(cause) == 1 ? UDI_X_WDT_BOOT_OTHER :
			   CAUSE_RESET(cause) == 2 ? UDI_X_WDT_BOOT_WATCHDOG :
						     UDI_X_WDT_BOOT_UNKNOWN;
	udi_pio_map(regs_mapped, gcb, 0, 0, REG_SIZE, reg_list, NELEM(reg_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
cause_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bind_done(rd, "no registers", UDI_STAT_RESOURCE_UNAVAIL);
		return;
	}
	rd->cause_regs = h;
	udi_pio_trans(got_cause, gcb, h, 0, NULL, NULL);
}

static void
got_gcb(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->pm_gcb = new_cb;
	udi_pio_map(cause_mapped, gcb, 0, 0, REG_SIZE, cause_list,
		    NELEM(cause_list),
		    UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER, 0, 0);
}

static void
got_clock(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	rd->clock = type == UDI_ATTR_UBIT32 ? UDI_ATTR32_GET(rd->attr) : CLOCK;
	if (rd->clock < CLOCK_MIN || rd->clock > CLOCK_MAX) {
		bind_done(rd, "impossible clock frequency", UDI_STAT_CANNOT_BIND);
		return;
	}
	udi_cb_alloc(got_gcb, gcb, CB_GCB, UDI_NULL_CHANNEL);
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
	udi_instance_attr_get(got_clock, gcb, "plat_clock_frequency", 0, rd->attr,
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
	udi_pio_unmap(rd->cause_regs);
	if (rd->pm_gcb != NULL)
		udi_cb_free(rd->pm_gcb);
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
		udi_strcpy(a[0].attr_name, "identifier");
		udi_strcpy((char *)a[0].attr_value, "sifive-wdt");
		a[0].attr_length = sizeof "sifive-wdt";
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
	if ((op == UDI_DMGMT_SUSPEND || op == UDI_DMGMT_RESUME) && rd->running &&
	    rd->pm == NULL && (op == UDI_DMGMT_SUSPEND) != rd->suspended) {
		pm_start(rd, cb, op);
		return;
	}
	if (op != UDI_DMGMT_UNBIND || rd->bus_cb == NULL || rd->unbind != NULL) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	/* The child was unbound before, so nothing uses the registers. */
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
/* The second entry gives the clients' requests their scratch space. */
static udi_cb_init_t cb_init_list[] = {
	{ CB_BUS_BIND, META_BUS, UDI_BUS_BIND_CB_NUM, S_WORDS * 4, 0, NULL },
	{ CB_CTRL, META_WDT, UDI_X_WDT_CTRL_CB_NUM, S_WORDS * 4, 0, NULL },
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_GCB, S_WORDS * 4 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
