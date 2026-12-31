/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_stellaris_adc/stellaris_adc.c -- UDI driver for the analog-to-
 * digital converter of the Stellaris LM3S microcontrollers, a udi_gio provider
 * with the operations of hwmon_gio.h: the voltages at the input pins, then the
 * temperature of the chip. See PROVENANCE.md. One region, strict C90.
 *
 * A sequencer takes samples when its trigger comes and then interrupts. This uses
 * the first of the four for one sample at a time. The trigger is a write to a
 * register, or a timer of the chip if the platform bus gives one to the driver.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#define UDI_X_PLATFORM_VERSION	0x091
#include <udi.h>
#include <udi_physio.h>
#include <udi_x_platform.h>
#include "../common/platform/plat_dev.h"
#include "../common/gio/gio_children.h"
#include "../common/hwmon/hwmon_gio.h"

#define META_GIO	2
#define OPS_GIO		3
#define CB_TIMER	5

/* registers, 32 bits. Those of sequencer 0 where there are several */
#define R_ACTSS		0x00	/* sequencers that are on, 4 bits */
#define R_IM		0x08
#define R_ISC		0x0C	/* interrupts, 4 bits. Write 1 to clear */
#define R_OSTAT		0x10
#define R_EMUX		0x14	/* triggers, 4 bits each */
#define  EMUX_SOFTWARE	0
#define  EMUX_TIMER	5
#define R_SSPRI		0x20	/* priorities, which must differ */
#define  PRIORITIES	0x3210
#define  OTHER_WAY	0x0123
#define R_PSSI		0x28	/* the software trigger */
#define R_SAC		0x30
#define  AVERAGE_16	4
#define R_SSMUX0	0x40	/* the input of the first sample */
#define R_SSCTL0	0x44
#define  CTL_END	0x2	/* it is also the last */
#define  CTL_INTR	0x4
#define  CTL_TEMP	0x8	/* the sensor, not an input */
#define R_SSFIFO0	0x48
#define  SAMPLE		0x3FF
#define R_SSFSTAT0	0x4C
#define  FSTAT_EMPTY	0x100
#define REG_SIZE	0xB0
#define FIFO		16	/* more than there is room for */

/* registers of the timer, a GPTM */
#define T_CFG		0x00
#define T_TAMR		0x04
#define T_CTL		0x0C
#define  CTL_TRIGGER	0x21	/* on, with the trigger for the converter */
#define T_IMR		0x18
#define T_ICR		0x24
#define T_TAILR		0x28
#define TIMER_SIZE	0x50

#define INPUTS		4
#define CHANNELS	(INPUTS + 1)
#define FULL_MV		3000UL	/* at SAMPLE */

#define CLOCK_MAX	50000000UL
#define LOOK_MS		5	/* a sample takes 20 us */
#define LOOKS		3

/* ---- PIO ------------------------------------------------------------------- */

typedef struct {
	udi_ubit32_t	trigger;	/* EMUX_xxx */
	udi_ubit32_t	mux, ctl;
	udi_ubit32_t	delay;		/* of the timer, ticks */
	udi_ubit32_t	sample;		/* out */
} mem_t;
#define M_TRIGGER	0
#define M_MUX		4
#define M_CTL		8
#define M_DELAY		12
#define M_SAMPLE	16

#define B1	UDI_PIO_1BYTE
#define B2	UDI_PIO_2BYTE
#define B4	UDI_PIO_4BYTE
#define R0	UDI_PIO_R0
#define R1	UDI_PIO_R1
#define R2	UDI_PIO_R2
#define R3	UDI_PIO_R3
#define R6	UDI_PIO_R6
#define IMM(r, v)	{ UDI_PIO_LOAD_IMM + (r), B2, (v) }
#define MOV(rd, rs)	{ UDI_PIO_STORE + UDI_PIO_DIRECT + (rd), B4, (rs) }
#define ANDI(r, v)	{ UDI_PIO_AND_IMM + (r), B4, (v) }
#define SHR(r, n)	{ UDI_PIO_SHIFT_RIGHT + (r), B4, (n) }
#define XOR(r, s)	{ UDI_PIO_XOR + (r), B4, (s) }
#define DEC(r)		{ UDI_PIO_ADD_IMM + (r), B4, 0xFFFF }
#define LABEL(n)	{ UDI_PIO_LABEL, 0, (n) }
#define BR(n)		{ UDI_PIO_BRANCH, 0, (n) }
#define SKIPNZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_NZ }
#define SKIPZ(r)	{ UDI_PIO_CSKIP + (r), B4, UDI_PIO_Z }
#define ENDI(v)		{ UDI_PIO_END_IMM, B2, (v) }
#define IN(r, reg)	{ UDI_PIO_IN + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUT(r, reg)	{ UDI_PIO_OUT + UDI_PIO_DIRECT + (r), B4, (reg) }
#define OUTI(reg, v)	IMM(R3, v), OUT(R3, reg)
/* CPU register <- memory, memory <- CPU register. R6 is the address. */
#define LOAD(r, at)	IMM(R6, at), { UDI_PIO_LOAD + UDI_PIO_MEM + R6, B4, (r) }
#define STORE(at, r)	IMM(R6, at), { UDI_PIO_STORE + UDI_PIO_MEM + R6, B4, (r) }

#define L_PROBE		1
#define L_BEGIN		2
#define L_GET		3	/* NOT_YET: there is no sample */
#define L_OFF		4
#define ABSENT		1
#define NOT_YET		2

#define QUIET	OUTI(R_ACTSS, 0), OUTI(R_IM, 0), OUTI(R_ISC, 0xF)

static udi_pio_trans_t reg_list[] = {
	/* There is no identification. */
	LABEL(L_PROBE),
	IN(R0, R_ACTSS), SHR(R0, 4), SKIPZ(R0), ENDI(ABSENT),
	QUIET,
	OUTI(R_SSPRI, OTHER_WAY), IN(R0, R_SSPRI), XOR(R0, R3), SKIPZ(R0), ENDI(ABSENT),
	OUTI(R_SSPRI, PRIORITIES), IN(R0, R_SSPRI), XOR(R0, R3), SKIPZ(R0), ENDI(ABSENT),
	OUTI(R_SAC, AVERAGE_16),
	ENDI(0),

	LABEL(L_BEGIN),
	OUTI(R_ACTSS, 0),
	LOAD(R0, M_TRIGGER), OUT(R0, R_EMUX),
	LOAD(R1, M_MUX), OUT(R1, R_SSMUX0),
	LOAD(R1, M_CTL), OUT(R1, R_SSCTL0),
	IMM(R2, FIFO),				/* what an earlier one has left */
	LABEL(10),
	IN(R1, R_SSFSTAT0), ANDI(R1, FSTAT_EMPTY), SKIPZ(R1), BR(11),
	IN(R1, R_SSFIFO0),
	DEC(R2), SKIPZ(R2), BR(10),
	LABEL(11),
	OUTI(R_OSTAT, 0xF), OUTI(R_ISC, 0xF),
	OUTI(R_IM, 1), OUTI(R_ACTSS, 1),
	SKIPNZ(R0), OUT(R3, R_PSSI),
	ENDI(0),

	LABEL(L_GET),
	IN(R0, R_SSFSTAT0),
	MOV(R1, R0), SHR(R1, 13), SKIPZ(R1), ENDI(ABSENT),
	ANDI(R0, FSTAT_EMPTY), SKIPZ(R0), ENDI(NOT_YET),
	IN(R0, R_SSFIFO0), ANDI(R0, SAMPLE), STORE(M_SAMPLE, R0),
	QUIET,
	ENDI(0),

	LABEL(L_OFF),
	QUIET,
	ENDI(0)
};

static udi_pio_trans_t timer_list[] = {
	OUTI(T_CTL, 0), OUTI(T_IMR, 0), OUTI(T_ICR, 1),
	OUTI(T_CFG, 0), OUTI(T_TAMR, 1),	/* 32 bits, once */
	LOAD(R0, M_DELAY), OUT(R0, T_TAILR),
	IN(R1, T_TAILR), XOR(R1, R0), SKIPZ(R1), ENDI(ABSENT),
	SKIPZ(R0), OUTI(T_CTL, CTL_TRIGGER),
	ENDI(0)
};

/* Interrupt preprocessing: clear the only interrupt that is on. */
static udi_pio_trans_t intr_list[] = {
	IMM(R0, UDI_INTR_NO_EVENT), IMM(R1, 0),		/* 0: arming */
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0),
	LABEL(1), LABEL(2), LABEL(3),
	IN(R0, R_ISC), DEC(R0),				/* exactly 1 */
	SKIPZ(R0), BR(9),
	OUTI(R_ISC, 1),
	ENDI(1),
	LABEL(9),
	IMM(R0, UDI_INTR_UNCLAIMED), IMM(R1, 0),
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + R1, B1, R0 },
	ENDI(0)
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static const plat_dev_kind_t kind = {
	reg_list, NELEM(reg_list), REG_SIZE, intr_list, NELEM(intr_list), sizeof (mem_t)
};

/* ---- state ------------------------------------------------------------------- */

/* the list that runs */
enum { NOTHING, PROBE, TIMER_PROBE, BEGIN, TIMER, GET, GIVE_UP, OFF };

typedef struct {
	plat_dev_t	d;		/* first: plat_dev.h */
	gio_children_t	g;
	gio_child_t	child[1];
	udi_boolean_t	enumerated;
	udi_pio_handle_t timer_regs;
	udi_boolean_t	have_timer;
	udi_cb_t	*timer_gcb;
	udi_boolean_t	timer_on;	/* of the environment */
	udi_mgmt_cb_t	*unbind;	/* waits for OFF */

	int		io;
	udi_boolean_t	waiting;	/* for a sample */
	udi_boolean_t	due;		/* its interrupt or the timer has come */
	udi_ubit32_t	looks;
	udi_ubit32_t	channel;
	udi_ubit8_t	attr[4];
	udi_ubit8_t	bytes[8];
} rdata_t;

static void
io(rdata_t *rd, int what, udi_index_t label)
{
	rd->io = what;
	plat_dev_io(&rd->d, label);
}

static void
timer_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	(void)buf;
	plat_dev_done(gcb->context, st, result);
}

/* plat_dev has no list under way then. */
static void
timer_io(rdata_t *rd, int what)
{
	rd->io = what;
	udi_pio_trans(timer_done, UDI_GCB(rd->d.bus_cb), rd->timer_regs, 0, NULL, rd->d.mem);
}

/* ---- waiting -------------------------------------------------------------------- */

static void
look(rdata_t *rd)
{
	if (!rd->waiting || !rd->due || rd->io != NOTHING)
		return;
	rd->due = FALSE;
	io(rd, GET, L_GET);
}

static void
expired(udi_cb_t *gcb)
{
	rdata_t *rd = gcb->context;

	rd->timer_on = FALSE;
	rd->looks++;
	rd->due = TRUE;
	look(rd);
}

static void
start_timer(rdata_t *rd)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = LOOK_MS * 1000000UL;
	rd->timer_on = TRUE;
	udi_timer_start(expired, rd->timer_gcb, t);
}

static void
stop_waiting(rdata_t *rd)
{
	rd->waiting = FALSE;
	if (rd->timer_on)
		udi_timer_cancel(rd->timer_gcb);
	rd->timer_on = FALSE;
}

/* ---- requests --------------------------------------------------------------------- */

static void
put32(udi_ubit8_t *p, udi_ubit32_t v)
{
	p[0] = (udi_ubit8_t)v;
	p[1] = (udi_ubit8_t)(v >> 8);
	p[2] = (udi_ubit8_t)(v >> 16);
	p[3] = (udi_ubit8_t)(v >> 24);
}

gio_children_t *
gio_children_of(void *rdata)
{
	return &((rdata_t *)rdata)->g;
}

void
gio_children_start(void *rdata)
{
	rdata_t *rd = rdata;
	mem_t *mem = rd->d.mem;
	udi_gio_xfer_cb_t *cb = rd->g.req;
	const udi_gio_rw_params_t *params = cb->tr_params;
	udi_size_t size = cb->data_buf != NULL ? cb->data_buf->buf_size : 0;
	udi_size_t need = 0;		/* limits: there are none */

	switch (cb->op) {
	case HWMON_GIO_OP_CHANNEL:
		need = 4;
		break;
	case HWMON_GIO_OP_READ:
		need = 8;
		break;
	case HWMON_GIO_OP_LIMIT:
	case HWMON_GIO_OP_SET_LIMIT:
		break;
	default:
		gio_children_done(&rd->g, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (need == 0 || size != need || params->offset_lo >= CHANNELS ||
	    params->offset_hi != 0) {
		gio_children_done(&rd->g, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	rd->channel = params->offset_lo;
	if (cb->op == HWMON_GIO_OP_CHANNEL) {
		put32(rd->bytes, rd->channel < INPUTS ? HWMON_VOLTAGE : HWMON_TEMPERATURE);
		gio_children_reply(&rd->g, rd->bytes, 4, rd->d.path);
		return;
	}
	mem->trigger = rd->have_timer ? EMUX_TIMER : EMUX_SOFTWARE;
	mem->mux = rd->channel < INPUTS ? rd->channel : 0;
	mem->ctl = CTL_END | CTL_INTR | (rd->channel < INPUTS ? 0 : CTL_TEMP);
	rd->waiting = TRUE;
	rd->due = FALSE;
	rd->looks = 0;
	io(rd, BEGIN, L_BEGIN);
}

static void
have_sample(rdata_t *rd)
{
	udi_ubit32_t sample = ((const mem_t *)rd->d.mem)->sample, value, flags = 0;

	if (rd->channel < INPUTS) {
		value = (sample * FULL_MV + SAMPLE / 2) / SAMPLE;
		if (sample == SAMPLE)		/* or more */
			flags = HWMON_RANGE;
	} else
		/* The sensor gives 2.7 V - (T + 55) / 75. */
		value = 147500UL - (sample * FULL_MV * 75 + SAMPLE / 2) / SAMPLE;
	put32(rd->bytes, flags != 0 ? 0 : value);
	put32(rd->bytes + 4, flags);
	gio_children_reply(&rd->g, rd->bytes, 8, rd->d.path);
}

static void
got(rdata_t *rd, udi_status_t st, udi_ubit16_t result)
{
	if (st == UDI_OK && result == NOT_YET && rd->looks < LOOKS) {
		if (!rd->timer_on)
			start_timer(rd);
		look(rd);
		return;
	}
	stop_waiting(rd);
	if (st == UDI_OK && result == 0) {
		have_sample(rd);
		return;
	}
	udi_debug_printf("udi_stellaris_adc: no sample\n");
	io(rd, GIVE_UP, L_OFF);
}

/* ---- the device ---------------------------------------------------------------------- */

static void
bound(rdata_t *rd, udi_boolean_t ok)
{
	if (!ok)
		udi_debug_printf("udi_stellaris_adc: no converter or no timer\n");
	rd->g.open = ok;
	plat_dev_bound(&rd->d, ok ? UDI_OK : UDI_STAT_CANNOT_BIND);
}

void
plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;
	udi_boolean_t good = st == UDI_OK && result == 0;
	udi_ubit32_t clock;
	int was = rd->io;

	rd->io = NOTHING;
	switch (was) {
	case PROBE:
		if (good && rd->have_timer) {
			((mem_t *)d->mem)->delay = 0;	/* stop it only */
			timer_io(rd, TIMER_PROBE);
			return;
		}
		bound(rd, good);
		return;
	case TIMER_PROBE:
		clock = d->clock != 0 && d->clock < CLOCK_MAX ? d->clock : CLOCK_MAX;
		((mem_t *)d->mem)->delay = clock / 1000000UL + 1;	/* a microsecond */
		bound(rd, good);
		return;
	case BEGIN:
		if (good && rd->have_timer) {
			timer_io(rd, TIMER);
			return;
		}
		/* FALLTHROUGH */
	case TIMER:
		if (!good) {
			stop_waiting(rd);
			io(rd, GIVE_UP, L_OFF);
			return;
		}
		start_timer(rd);
		look(rd);
		return;
	case GET:
		got(rd, st, result);
		return;
	case GIVE_UP:
		gio_children_done(&rd->g, UDI_STAT_HW_PROBLEM);
		return;
	case OFF:
		udi_pio_unmap(rd->timer_regs);
		rd->timer_regs = UDI_NULL_PIO_HANDLE;
		plat_dev_release(d, rd->unbind);
		return;
	default:
		return;
	}
}

void
plat_dev_intr(plat_dev_t *d, udi_ubit16_t result)
{
	rdata_t *rd = (rdata_t *)d;

	(void)result;
	rd->due = TRUE;
	look(rd);
}

/* ---- bind, in the order of the functions ------------------------------------------------ */

const plat_dev_kind_t *
plat_dev_kind(plat_dev_t *d)
{
	return d->n_irq == 0 ? NULL : &kind;
}

static void
timer_mapped(udi_cb_t *gcb, udi_pio_handle_t h)
{
	rdata_t *rd = gcb->context;

	if (UDI_HANDLE_IS_NULL(h, udi_pio_handle_t)) {
		bound(rd, FALSE);
		return;
	}
	rd->timer_regs = h;
	rd->have_timer = TRUE;
	io(rd, PROBE, L_PROBE);
}

static void
got_nreg(udi_cb_t *gcb, udi_instance_attr_type_t type, udi_size_t length)
{
	rdata_t *rd = gcb->context;

	(void)length;
	if (type == UDI_ATTR_UBIT32 && UDI_ATTR32_GET(rd->attr) > 1)
		udi_pio_map(timer_mapped, gcb, 1, 0, TIMER_SIZE, timer_list,
			    NELEM(timer_list), UDI_PIO_LITTLE_ENDIAN | UDI_PIO_STRICTORDER,
			    0, 0);
	else
		io(rd, PROBE, L_PROBE);
}

static void
got_timer(udi_cb_t *gcb, udi_cb_t *new_cb)
{
	rdata_t *rd = gcb->context;

	new_cb->context = rd;
	rd->timer_gcb = new_cb;
	udi_instance_attr_get(got_nreg, gcb, UDI_X_PLAT_A_NREG, 0, rd->attr, sizeof rd->attr);
}

void
plat_dev_ready(plat_dev_t *d)
{
	rdata_t *rd = (rdata_t *)d;

	rd->g.child = rd->child;
	rd->g.n = 1;
	rd->g.size_lo = CHANNELS;
	rd->g.only = GIO_CHILDREN_ANY;
	rd->timer_regs = UDI_NULL_PIO_HANDLE;
	udi_cb_alloc(got_timer, UDI_GCB(d->bus_cb), CB_TIMER, UDI_NULL_CHANNEL);
}

/* ---- management -------------------------------------------------------------------- */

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
		rd->enumerated = FALSE;
		break;
	case UDI_ENUMERATE_NEXT:
		break;
	case UDI_ENUMERATE_RELEASE:
		udi_enumerate_ack(cb, UDI_ENUMERATE_RELEASED, 0);
		return;
	default:			/* the child never changes */
		udi_enumerate_ack(cb, UDI_ENUMERATE_FAILED, 0);
		return;
	}
	if (!rd->g.open || rd->enumerated) {
		udi_enumerate_ack(cb, UDI_ENUMERATE_DONE, 0);
		return;
	}
	rd->enumerated = TRUE;
	a = gio_children_string(a, "gio_type", HWMON_GIO_TYPE);
	a = gio_children_string(a, "address_locator", "0");
	cb->attr_valid_length = (udi_ubit8_t)(a - cb->attr_list);
	cb->child_ID = 0;
	udi_enumerate_ack(cb, UDI_ENUMERATE_OK, OPS_GIO);
}

static void
devmgmt_req(udi_mgmt_cb_t *cb, udi_ubit8_t op, udi_ubit8_t parent_id)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	(void)parent_id;
	if (op != UDI_DMGMT_UNBIND) {
		udi_devmgmt_ack(cb, 0, UDI_OK);
		return;
	}
	if (rd->timer_gcb != NULL)
		udi_cb_free(rd->timer_gcb);
	rd->timer_gcb = NULL;
	rd->unbind = cb;
	if (rd->g.open) {
		/* The child is gone by now, after the end of its last request. */
		rd->g.open = FALSE;
		io(rd, OFF, L_OFF);
		return;
	}
	if (rd->have_timer)
		udi_pio_unmap(rd->timer_regs);
	plat_dev_release(&rd->d, cb);
}

static void
final_cleanup_req(udi_mgmt_cb_t *cb)
{
	udi_final_cleanup_ack(cb);
}

/* ---- init tables ------------------------------------------------------------------- */

static udi_mgmt_ops_t mgmt_ops = {
	usage_ind, enumerate_req, devmgmt_req, final_cleanup_req
};
static const udi_ubit8_t op_flags[8] = { 0 };
static udi_primary_init_t primary_init = {
	&mgmt_ops, op_flags, 0, 2, sizeof (rdata_t), 0, 0
};
static udi_ops_init_t ops_init_list[] = {
	PLAT_DEV_OPS(op_flags),
	GIO_CHILDREN_OPS(OPS_GIO, META_GIO, op_flags),
	{ 0 }
};
static udi_cb_init_t cb_init_list[] = {
	PLAT_DEV_CBS,
	{ 0 }
};
static udi_gcb_init_t gcb_init_list[] = {
	{ CB_TIMER, 0 },
	{ 0 }
};

udi_init_t udi_init_info = {
	&primary_init, NULL, ops_init_list, cb_init_list, gcb_init_list, NULL
};
