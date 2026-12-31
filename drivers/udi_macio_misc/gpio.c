/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GPIO cell of KeyLargo and its relatives: a byte for each of 35 pins, with
 * the shared operations (../common/gpio/gpio_gio.h). Pins 0 to 17 are the
 * "external interrupts" of the chip, 18 to 34 the others.
 *
 * The first 18 have an interrupt each at the interrupt controller, not here.
 * It belongs to the device behind the pin, such as the PMU on pin 1, whose
 * driver attaches it. So there is no operation for edges.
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
#include "macio_misc.h"

#define PINS		35
#define PIN(n)		(0x08 + (n))	/* the eight bytes before are not used */
#define  PIN_DATA	0x01		/* level of an output */
#define  PIN_LEVEL	0x02		/* of the pin, read only */
#define  PIN_OUTPUT	0x04
#define REG_SIZE	PIN(PINS)

/* The memory block */
#define M_COUNT		0	/* L_CHANGE: how many of these */
#define M_CHANGES	1
/* 4 bytes for a change of one pin: its register, the bits to keep, the bits
 * to set, 0. L_READ: a byte for each pin */
#define M_BYTES		(4 + 4 * 32)

#define L_READ		1
#define L_CHANGE	2

static udi_pio_trans_t reg_list[] = {
	LABEL(L_READ),
	IMM(R0, PIN(0)), IMM(R1, 0), IMM(R2, PINS), IMM(R3, 1),
	LABEL(10),
	IN_AT(R4, B1, R0), STORE_AT(R1, B1, R4),
	ADD(R0, R3), ADD(R1, R3),
	SUB(R2, R3), SKIPZ(R2), BR(10),
	ENDI(0),

	LABEL(L_CHANGE),
	LOAD(R2, M_COUNT), IMM(R1, M_CHANGES * 4), IMM(R3, 1), IMM(R0, 0), IMM(R5, 0),
	LABEL(11),
	SKIPNZ(R2), ENDI(0),
	LOAD_AT(R0, B1, R1), ADD(R1, R3),
	ANDI(R0, 0xFF), IN_AT(R4, B1, R0),
	LOAD_AT(R5, B1, R1), ADD(R1, R3), AND(R4, R5),
	LOAD_AT(R5, B1, R1), ADD(R1, R3), OR(R4, R5),
	OUT_AT(R4, B1, R0),
	ADD(R1, R3), SUB(R2, R3), BR(11)
};

static void
gpio_probe(gio_platform_t *p)
{
	gio_platform_io(p, L_READ);
}

/* One more change for L_CHANGE */
static void
change(gio_platform_t *p, udi_ubit32_t pin, udi_ubit8_t keep, udi_ubit8_t set)
{
	udi_ubit8_t *b = (udi_ubit8_t *)&p->mem[M_CHANGES + p->mem[M_COUNT]++];

	b[0] = (udi_ubit8_t)PIN(pin);
	b[1] = (udi_ubit8_t)(keep & ~PIN_LEVEL);
	b[2] = set;
	b[3] = 0;
}

/* Those that go low are first. */
static udi_status_t
write_pins(gio_platform_t *p, udi_ubit32_t bank)
{
	udi_ubit32_t mask = gio_platform_word(p, 0), levels = gio_platform_word(p, 4);
	udi_ubit32_t b, high;

	if (bank == 1 && mask >> (PINS - 32) != 0)
		return UDI_STAT_NOT_UNDERSTOOD;
	for (high = 0; high < 2; high++)
		for (b = 0; b < 32; b++)
			if ((mask >> b & 1) && (levels >> b & 1) == high)
				change(p, 32 * bank + b, (udi_ubit8_t)~PIN_DATA,
				       (udi_ubit8_t)(high ? PIN_DATA : 0));
	return UDI_OK;
}

static udi_status_t
set_function(gio_platform_t *p, udi_ubit32_t pin, udi_ubit32_t function)
{
	switch (function) {
	case GPIO_GIO_INPUT:
		change(p, pin, (udi_ubit8_t)~PIN_OUTPUT, 0);
		return UDI_OK;
	case GPIO_GIO_OUTPUT:
	case GPIO_GIO_OUTPUT | GPIO_GIO_HIGH:
		/* One write, so the pin has its level from the start. */
		change(p, pin, (udi_ubit8_t)~PIN_DATA,
		       (udi_ubit8_t)(PIN_OUTPUT |
				     (function & GPIO_GIO_HIGH ? PIN_DATA : 0)));
		return UDI_OK;
	default:
		return UDI_STAT_NOT_UNDERSTOOD;
	}
}

static void
gpio_start(gio_platform_t *p)
{
	const udi_gio_rw_params_t *params = gio_platform_params(p);
	udi_size_t len = gio_platform_length(p);
	udi_ubit32_t n = params->offset_lo, arg = params->offset_hi;
	udi_status_t st = UDI_STAT_NOT_UNDERSTOOD;
	udi_index_t label = L_CHANGE;

	p->mem[M_COUNT] = 0;
	switch (p->gio.req->op) {
	case GPIO_GIO_OP_LEVELS:
		if (n < 2 && arg == 0 && len == 4)
			st = UDI_OK;
		label = L_READ;
		break;
	case GPIO_GIO_OP_WRITE:
		if (n < 2 && arg == 0 && len == 8)
			st = write_pins(p, n);
		break;
	case GPIO_GIO_OP_FUNCTION:
		if (n < PINS && arg == 0 && len == 4)
			st = UDI_OK;
		label = L_READ;
		break;
	case GPIO_GIO_OP_SET_FUNCTION:
		if (n < PINS && len == 0)
			st = set_function(p, n, arg);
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
	const udi_ubit8_t *pins = (const udi_ubit8_t *)p->mem;
	const udi_gio_rw_params_t *params;
	udi_ubit32_t i, value = 0;

	(void)result;
	if (p->gio.req == NULL) {	/* the probe */
		for (i = 0; i < PINS && pins[i] == 0xFF; i++)
			;
		p->gio.size_lo = PINS;
		gio_platform_probed(p, st != UDI_OK || i == PINS ? "nothing there" : NULL);
		return;
	}
	if (st != UDI_OK) {
		gio_platform_done(p, UDI_STAT_HW_PROBLEM);
		return;
	}
	params = gio_platform_params(p);
	switch (p->gio.req->op) {
	case GPIO_GIO_OP_LEVELS:
		for (i = 0; i < 32 && 32 * params->offset_lo + i < PINS; i++)
			if (pins[32 * params->offset_lo + i] & PIN_LEVEL)
				value |= 1UL << i;
		gio_platform_reply_word(p, value);
		return;
	case GPIO_GIO_OP_FUNCTION:
		gio_platform_reply_word(p, pins[params->offset_lo] & PIN_OUTPUT ?
					   GPIO_GIO_OUTPUT : GPIO_GIO_INPUT);
		return;
	default:
		gio_platform_done(p, UDI_OK);
		return;
	}
}

const gio_platform_kind_t macio_gpio = {
	"mac-io-gpio", GPIO_GIO_TYPE,
	reg_list, NELEM(reg_list), UDI_PIO_LITTLE_ENDIAN, REG_SIZE, M_BYTES,
	NULL, 0, FALSE, FALSE, 0,
	gpio_probe, gpio_start, gpio_io_done, NULL, NULL, NULL
};
