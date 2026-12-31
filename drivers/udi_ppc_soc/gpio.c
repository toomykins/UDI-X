/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The 32 pins of a GPIO controller of Freescale's QorIQ chips, with the shared
 * operations (../common/gpio/gpio_gio.h) and events for edges
 * (qoriq_gpio_gio.h). Pin 0 is bit 31 of each register.
 *
 * The interrupt preprocessing masks all pins. The transaction that takes the
 * edges over (L_COLLECT) unmasks them. The controller keeps edges until then,
 * so none is lost. If a request that changes the mask overlaps with this, a pin
 * is unmasked a little early, which only causes one more interrupt.
 *
 * The pins belong to the board: neither bind nor unbind changes any.
 */

#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/gio/gio_platform.h"
#include "../common/gio/gio_platform_pio.h"
#include "../common/gpio/gpio_gio.h"
#include "qoriq_gpio_gio.h"
#include "ppc_soc.h"

#define PINS		32

/* Registers of 32 bits, a bit for each pin */
#define GPDIR		0x00	/* 1: output */
#define GPDAT		0x08	/* the levels */
#define GPIER		0x0C	/* 1: there was an edge. Write 1 to clear */
#define GPIMR		0x10	/* 1: interrupt enabled */
#define GPICR		0x14	/* 0: both edges, 1: falling only */
#define GPIBE		0x18	/* 1: the input buffer works */
#define REG_SIZE	0x1C

/* The memory block */
#define M_VALUE		0	/* L_READ: a register, then what was read */
#define M_MASK		0	/* L_WRITE: the pins, */
#define M_LEVELS	1	/* and their levels */
#define M_BIT		0	/* L_FUNCTION, L_EDGES: the pin, */
#define M_KEEP		1	/* all others, and the pin or 0 */
#define M_HIGH		2	/* for GPDAT, */
#define M_DIR		3	/* GPDIR, */
#define M_ICR		2	/* GPICR */
#define M_ENABLE	3	/* and GPIMR */
#define M_WORDS		4

#define L_READ		1
#define L_WRITE		2
#define L_FUNCTION	3
#define L_EDGES		4
#define L_COLLECT	5
#define L_QUIET		6
#define L_PROBE		7

#define ONES(r)		IMM(r, 0xFFFF), MOVE(R7, r), SHL(r, 16), OR(r, R7)
#define QUIET		IMM(R0, 0), OUT(R0, B4, GPIMR), ONES(R0), OUT(R0, B4, GPIER)
/* Of the bits of a register, keep those in R2 and set those in a word. */
#define CHANGE(reg, word) \
	IN(R1, B4, reg), AND(R1, R2), LOAD(R3, word), OR(R1, R3), OUT(R1, B4, reg)
/* The only word of the scratch space */
#define SCRATCH_LOAD(r)	 IMM(R6, 0), { UDI_PIO_LOAD + UDI_PIO_SCRATCH + R6, B4, (r) }
#define SCRATCH_STORE(r) IMM(R6, 0), { UDI_PIO_STORE + UDI_PIO_SCRATCH + R6, B4, (r) }

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	LOAD(R0, M_VALUE), IN_AT(R1, B4, R0), STORE(M_VALUE, R1),
	ENDI(0),

	/* The new value differs from the old one in the pins that are to change, are
	 * outputs and have the other level. */
	LABEL(L_WRITE),
	LOAD(R0, M_MASK), LOAD(R1, M_LEVELS),
	IN(R2, B4, GPDIR), AND(R0, R2),
	IN(R2, B4, GPDAT), XOR(R1, R2), AND(R1, R0), XOR(R2, R1),
	OUT(R2, B4, GPDAT),
	ENDI(0),

	/* The level is there before the pin becomes an output. */
	LABEL(L_FUNCTION),
	LOAD(R2, M_KEEP), LOAD(R3, M_DIR),
	SKIPNZ(R3), BR(10),
	CHANGE(GPDAT, M_HIGH),
	LABEL(10),
	CHANGE(GPDIR, M_DIR),
	ENDI(0),

	/* Masked while its kind changes, and earlier edges are cleared */
	LABEL(L_EDGES),
	LOAD(R2, M_KEEP), IN(R1, B4, GPIMR), AND(R1, R2), OUT(R1, B4, GPIMR),
	CHANGE(GPICR, M_ICR),
	LOAD(R0, M_BIT), OUT(R0, B4, GPIER),
	CHANGE(GPIMR, M_ENABLE),
	ENDI(0),

	/* Its word holds the pins that are watched, then those with an edge. */
	LABEL(L_COLLECT),
	SCRATCH_LOAD(R3), IN(R4, B4, GPIER), AND(R4, R3), SCRATCH_STORE(R4),
	OUT(R4, B4, GPIER), OUT(R3, B4, GPIMR),
	ENDI(0),

	LABEL(L_QUIET),
	QUIET,
	ENDI(0),

	LABEL(L_PROBE),
	QUIET, OUT(R0, B4, GPIBE),
	IN(R1, B4, GPIMR), STORE(M_VALUE, R1),
	ENDI(0)
};

static udi_pio_trans_t intr_list[] = {
	INTR_BEGIN,
	IN(R0, B4, GPIMR), IN(R1, B4, GPIER), AND(R0, R1),
	SKIPNZ(R0), BR(9),
	IMM(R0, 0), OUT(R0, B4, GPIMR),
	ENDI(0),
	INTR_UNCLAIMED(9)
};

/* From pins to register bits, and the same back */
static udi_ubit32_t
reversed(udi_ubit32_t v)
{
	udi_ubit32_t r = 0;
	udi_ubit8_t i;

	for (i = 0; i < 32; i++)
		if (v >> i & 1)
			r |= 0x80000000UL >> i;
	return r;
}

/* The PowerPC chips have no other name. Those with an ARM core have one before
 * it. Some of them have little-endian registers, which their node says with a
 * property that the platform bus does not pass on. */
static void
gpio_probe(gio_platform_t *p)
{
	if (p->n_name != 0)
		gio_platform_probed(p, "not a PowerPC chip");
	else
		gio_platform_io(p, L_PROBE);
}

/* ---- requests -------------------------------------------------------------------- */

/* The operations that change one pin */
static udi_status_t
prepare_pin(gio_platform_t *p, udi_ubit32_t arg, udi_index_t *label)
{
	ppc_soc_t *rd = (ppc_soc_t *)p;
	udi_ubit32_t bit = p->mem[M_BIT];

	if (p->gio.req->op == GPIO_GIO_OP_SET_FUNCTION) {
		if (arg != GPIO_GIO_INPUT &&
		    (arg & ~(udi_ubit32_t)GPIO_GIO_HIGH) != GPIO_GIO_OUTPUT)
			return UDI_STAT_NOT_UNDERSTOOD;
		p->mem[M_DIR] = arg != GPIO_GIO_INPUT ? bit : 0;
		p->mem[M_HIGH] = arg & GPIO_GIO_HIGH ? bit : 0;
		*label = L_FUNCTION;
		return UDI_OK;
	}
	if ((arg & ~(udi_ubit32_t)(QORIQ_GPIO_GIO_RISING | QORIQ_GPIO_GIO_FALLING)) != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	if (p->n_lines == 0 || arg == QORIQ_GPIO_GIO_RISING)
		return UDI_STAT_NOT_SUPPORTED;
	p->mem[M_ICR] = arg == QORIQ_GPIO_GIO_FALLING ? bit : 0;
	p->mem[M_ENABLE] = arg != 0 ? bit : 0;
	/* Before the registers change, so that no new edge is missed */
	gio_platform_drop_event(p, (udi_ubit8_t)gio_platform_params(p)->offset_lo);
	rd->u.gpio.watched = (rd->u.gpio.watched & ~bit) | p->mem[M_ENABLE];
	*label = L_EDGES;
	return UDI_OK;
}

static void
gpio_start(gio_platform_t *p)
{
	const udi_gio_rw_params_t *params = gio_platform_params(p);
	udi_size_t len = gio_platform_length(p);
	udi_ubit32_t n = params->offset_lo, arg = params->offset_hi;
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;
	udi_index_t label = L_READ;

	switch (p->gio.req->op) {
	case GPIO_GIO_OP_LEVELS:
		if (n == 0 && arg == 0 && len == 4)
			st = UDI_OK;
		p->mem[M_VALUE] = GPDAT;
		break;
	case GPIO_GIO_OP_WRITE:
		if (n != 0 || arg != 0 || len != 8)
			break;
		p->mem[M_MASK] = reversed(gio_platform_word(p, 0));
		p->mem[M_LEVELS] = reversed(gio_platform_word(p, 4));
		label = L_WRITE;
		st = UDI_OK;
		break;
	case GPIO_GIO_OP_FUNCTION:
		if (n < PINS && arg == 0 && len == 4)
			st = UDI_OK;
		p->mem[M_VALUE] = GPDIR;
		break;
	case GPIO_GIO_OP_SET_FUNCTION:
	case QORIQ_GPIO_GIO_OP_SET_EDGES:
		if (n >= PINS || len != 0)
			break;
		p->mem[M_BIT] = 0x80000000UL >> n;
		p->mem[M_KEEP] = ~p->mem[M_BIT];
		st = prepare_pin(p, arg, &label);
		break;
	default:
		st = UDI_STAT_NOT_SUPPORTED;
		break;
	}
	if (st != UDI_OK)
		gio_platform_done(p, st);
	else
		gio_platform_io(p, label);
}

static void
gpio_io_done(gio_platform_t *p, udi_status_t st, udi_ubit16_t result)
{
	(void)result;
	if (p->gio.req == NULL) {	/* the probe */
		p->gio.size_lo = PINS;
		gio_platform_probed(p, st != UDI_OK || p->mem[M_VALUE] != 0 ?
				       "nothing there" : NULL);
		return;
	}
	if (st != UDI_OK) {
		gio_platform_done(p, UDI_STAT_HW_PROBLEM);
		return;
	}
	switch (p->gio.req->op) {
	case GPIO_GIO_OP_LEVELS:
		gio_platform_reply_word(p, reversed(p->mem[M_VALUE]));
		return;
	case GPIO_GIO_OP_FUNCTION:
		gio_platform_reply_word(p, reversed(p->mem[M_VALUE]) >>
					   gio_platform_params(p)->offset_lo & 1 ?
					   GPIO_GIO_OUTPUT : GPIO_GIO_INPUT);
		return;
	default:
		gio_platform_done(p, UDI_OK);
		return;
	}
}

/* ---- edges ------------------------------------------------------------------------- */

static void
collected(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	gio_platform_t *p = gcb->context;
	udi_ubit32_t edges = *(udi_ubit32_t *)gcb->scratch &
			     ((ppc_soc_t *)p)->u.gpio.watched;
	udi_ubit8_t pin;

	(void)buf;
	(void)result;
	/* After a failed access the pins stay masked, as nothing else ends the
	 * interrupt. SET_EDGES fails then too, or makes them work again. */
	for (pin = 0; st == UDI_OK && pin < PINS; pin++)
		if (edges & 0x80000000UL >> pin)
			gio_platform_event(p, pin);
	udi_intr_event_rdy(UDI_MCB(gcb, udi_intr_event_cb_t));
}

static void
gpio_interrupt(gio_platform_t *p, udi_intr_event_cb_t *cb)
{
	udi_ubit32_t watched = ((ppc_soc_t *)p)->u.gpio.watched;

	/* Without a client the mask stays. */
	if (watched == 0) {
		udi_intr_event_rdy(cb);
		return;
	}
	*(udi_ubit32_t *)UDI_GCB(cb)->scratch = watched;
	udi_pio_trans(collected, UDI_GCB(cb), p->regs, L_COLLECT, NULL, NULL);
}

static void
gpio_forget(gio_platform_t *p)
{
	((ppc_soc_t *)p)->u.gpio.watched = 0;
}

const gio_platform_kind_t qoriq_gpio = {
	"fsl,qoriq-gpio", GPIO_GIO_TYPE,
	reg_list, NELEM(reg_list), UDI_PIO_BIG_ENDIAN, REG_SIZE, M_WORDS * 4,
	intr_list, NELEM(intr_list), FALSE, TRUE, L_QUIET,
	gpio_probe, gpio_start, gpio_io_done, gpio_interrupt, NULL, gpio_forget
};
