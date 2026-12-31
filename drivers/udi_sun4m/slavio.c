/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * What is left of the slave I/O chip of sun4m (NCR89C105, STP2001): the lines and LEDs
 * of auxiliary I/O register 1, and power and reset. And the standby register of the
 * APC, a chip of the SPARCstation 4 and 5.
 */
#include "sun4m.h"
#include "sun4m_gio.h"
#include "../common/gpio/gpio_gio.h"
#include "../udi_syscon_power/syscon_power_gio.h"

#define L_PROBE		1

/* ---- auxiliary I/O -------------------------------------------------------------------- */

/* Register set 0: 8 bits. Set 1, if there is one: 16 bits, the diagnostic LEDs of the
 * SPARCserver 600MP. */
#define AUX1_OUT	0x0D		/* LED, monitor/mouse and link test */
#define AUX1_IN		0x20		/* density */
/* Bit 1 ends a transfer of the floppy controller. The driver never sets it. NCR
 * says that bits 6 and 7 do nothing. NetBSD and Linux always set them. */
#define AUX1_ALWAYS	0xC0
#define AUX1_PINS	((udi_ubit32_t)(AUX1_OUT | AUX1_IN))

#define W_MASK		0		/* of bits to change, */
#define W_VALUE		1		/* and what to */
#define W_LEVELS	2		/* what they are now */

#define L_LEVELS	2
#define L_WRITE		3

#define CHANGE(always)	\
	LOAD(R1, W_VALUE), LOAD(R2, W_MASK),			\
	XOR(R1, R0), { UDI_PIO_AND + R1, B4, R2 }, XOR(R0, R1),	\
	ORI(R0, always)

static udi_pio_trans_t aux1_list[] = {
	LABEL(L_PROBE), LABEL(L_LEVELS),
	IMM(R0, 0), IN(R0, B1, 0),
	STORE(W_LEVELS, R0),
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B1, 1 }, SKIPNZ(R1), ENDI(1),
	ENDI(0),

	LABEL(L_WRITE),
	IMM(R0, 0), IN(R0, B1, 0),
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B1, 1 }, SKIPNZ(R1), ENDI(1),
	ANDI(R0, AUX1_OUT),
	CHANGE(AUX1_ALWAYS), OUT(R0, B1, 0),
	ENDI(0)
};

/* All LEDs may be on, so all ones say nothing here. */
static udi_pio_trans_t leds_list[] = {
	LABEL(L_LEVELS),
	IMM(R0, 0), IN(R0, B2, 0),
	STORE(W_LEVELS, R0),
	ENDI(0),

	LABEL(L_WRITE),
	IMM(R0, 0), IN(R0, B2, 0),
	CHANGE(0), OUT(R0, B2, 0),
	ENDI(0)
};

static const sun4m_set_t *
auxio_set(sun4m_t *s, udi_ubit8_t i)
{
	static const sun4m_set_t aux1 = { 1, aux1_list, NELEM(aux1_list) };
	static const sun4m_set_t leds = { 2, leds_list, NELEM(leds_list) };

	(void)s;
	return i == 0 ? &aux1 : i == 1 ? &leds : NULL;
}

static udi_ubit32_t
pins(sun4m_t *s)
{
	return AUX1_PINS | (s->n_sets > 1 ? 0xFFFF0000UL : 0);
}

static void
auxio_probed(sun4m_t *s)
{
	if (!s->ok) {
		sun4m_refuse(s, "no such register", UDI_STAT_CANNOT_BIND);
		return;
	}
	s->size = s->n_sets > 1 ? 32 : 6;
	sun4m_done(s);
}

static void
auxio_probe(sun4m_t *s)
{
	sun4m_pio(s, 0, L_PROBE, auxio_probed);
}

/* The levels of all pins, or the answer to FUNCTION */
static void
auxio_word(sun4m_t *s, udi_ubit32_t v)
{
	sun4m_put32(s->reply, v);
	sun4m_reply(s, 4);
}

static void
have_leds(sun4m_t *s)
{
	if (!s->ok)
		sun4m_answer(s, UDI_STAT_HW_PROBLEM);
	else
		auxio_word(s, sun4m_words(s)[W_LEVELS] << 16 | s->u.word);
}

static void
have_aux1(sun4m_t *s)
{
	if (!s->ok) {
		sun4m_answer(s, UDI_STAT_HW_PROBLEM);
		return;
	}
	s->u.word = sun4m_words(s)[W_LEVELS] & AUX1_PINS;
	if (s->n_sets > 1)
		sun4m_pio(s, 1, L_LEVELS, have_leds);
	else
		auxio_word(s, s->u.word);
}

static void
leds_written(sun4m_t *s)
{
	sun4m_answer(s, s->ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

/* The words have the lower pins, then the LEDs. */
static void
aux1_written(sun4m_t *s)
{
	udi_ubit32_t *w = sun4m_words(s);

	w[W_MASK] >>= 16;
	w[W_VALUE] >>= 16;
	if (s->ok && w[W_MASK] != 0)
		sun4m_pio(s, 1, L_WRITE, leds_written);
	else
		leds_written(s);
}

static void
write_pins(sun4m_t *s, udi_ubit32_t mask, udi_ubit32_t value)
{
	udi_ubit32_t *w = sun4m_words(s);

	w[W_MASK] = mask;
	w[W_VALUE] = value;
	s->ok = TRUE;
	if (mask & 0xFFFF)
		sun4m_pio(s, 0, L_WRITE, aux1_written);
	else
		aux1_written(s);
}

static void
auxio_request(sun4m_t *s)
{
	const udi_gio_rw_params_t *p = sun4m_params(s);
	udi_ubit32_t outputs = pins(s) & ~(udi_ubit32_t)AUX1_IN, pin = 0;
	udi_size_t need;
	udi_ubit8_t bytes[8];

	switch (s->req->op) {
	case GPIO_GIO_OP_LEVELS:
		need = 4;
		break;
	case GPIO_GIO_OP_WRITE:
		need = 8;
		break;
	case GPIO_GIO_OP_FUNCTION:
	case GPIO_GIO_OP_SET_FUNCTION:
		need = s->req->op == GPIO_GIO_OP_FUNCTION ? 4 : 0;
		if (p->offset_lo < 32)
			pin = 1UL << p->offset_lo & pins(s);
		break;
	default:
		sun4m_answer(s, UDI_STAT_NOT_SUPPORTED);
		return;
	}
	if (sun4m_length(s) != need) {
		sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
		return;
	}
	switch (s->req->op) {
	case GPIO_GIO_OP_LEVELS:
		if (p->offset_lo != 0 || p->offset_hi != 0)
			break;
		sun4m_pio(s, 0, L_LEVELS, have_aux1);
		return;
	case GPIO_GIO_OP_WRITE:
		udi_buf_read(s->req->data_buf, 0, 8, bytes);
		if (p->offset_lo != 0 || p->offset_hi != 0 ||
		    sun4m_get32(bytes) & ~outputs)
			break;
		write_pins(s, sun4m_get32(bytes), sun4m_get32(bytes + 4));
		return;
	case GPIO_GIO_OP_FUNCTION:
		if (pin == 0 || p->offset_hi != 0)
			break;
		auxio_word(s, pin & outputs ? GPIO_GIO_OUTPUT : GPIO_GIO_INPUT);
		return;
	default:			/* the only function that the pin has */
		if (pin == AUX1_IN && p->offset_hi == GPIO_GIO_INPUT) {
			sun4m_answer(s, UDI_OK);
			return;
		}
		if ((pin & outputs) == 0 ||
		    (p->offset_hi & ~(udi_ubit32_t)GPIO_GIO_HIGH) != GPIO_GIO_OUTPUT)
			break;
		write_pins(s, pin, p->offset_hi & GPIO_GIO_HIGH ? pin : 0);
		return;
	}
	sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
}

const sun4m_kind_t sun4m_auxio = {
	"sun4m-auxio", GPIO_GIO_TYPE, "auxiliary I/O", 1, NULL, 0, 0,
	auxio_set, NULL, auxio_probe, NULL, NULL, NULL, auxio_request, NULL, NULL
};

/* ---- power and reset -------------------------------------------------------------------- */

/* Register set 0: auxiliary I/O register 2, 8 bits. */
#define AUX2_OFF	0x01
#define AUX2_CLEAR	0x02		/* 1: forget the failure */
#define AUX2_FAILING	0x20
#define AUX2_ZERO	0xD0		/* read as zero */
/* Set 1, if there is one: system control, 32 bits. */
#define SYSTEM_RESET	0x01
/* Set 2, if there is one: configuration, 8 bits. */
#define CONFIG_DETECT	0x08		/* power failures */

#define CONTROL_SET	1
#define CONFIG_SET	2

#define W_CONFIG	0

#define L_OFF		2
#define L_RESET		2
#define L_DETECT	2
#define L_RESTORE	3

static udi_pio_trans_t aux2_list[] = {
	LABEL(L_PROBE),
	IMM(R0, 0), IN(R0, B1, 0), ANDI(R0, AUX2_ZERO), SKIPZ(R0), ENDI(1),
	ENDI(0),

	LABEL(L_OFF),
	IMM(R0, AUX2_OFF), OUT(R0, B1, 0),
	ENDI(0)
};

static udi_pio_trans_t control_list[] = {
	LABEL(L_PROBE),
	IN(R0, B4, 0), IF_ALL_ONES(R0, R1), ENDI(1),
	ENDI(0),

	LABEL(L_RESET),
	IMM(R0, SYSTEM_RESET), OUT(R0, B4, 0),
	ENDI(0)
};

static udi_pio_trans_t config_list[] = {
	LABEL(L_PROBE),
	IMM(R0, 0), IN(R0, B1, 0), STORE(W_CONFIG, R0),
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B1, 1 }, SKIPNZ(R1), ENDI(1),
	ENDI(0),

	LABEL(L_DETECT),
	IN(R0, B1, 0), ORI(R0, CONFIG_DETECT), OUT(R0, B1, 0),
	ENDI(0),

	/* only the bit that the driver has changed */
	LABEL(L_RESTORE),
	IN(R0, B1, 0), ANDI(R0, 0xFF & ~CONFIG_DETECT),
	LOAD(R1, W_CONFIG), ANDI(R1, CONFIG_DETECT),
	{ UDI_PIO_OR + R0, B4, R1 }, OUT(R0, B1, 0),
	ENDI(0)
};

/* The power stays on: a write of CLEAR without OFF. */
static udi_pio_trans_t power_intr_list[] = {
	INTR_LABELS,
	LABEL(3),
	IMM(R0, 0), IN(R0, B1, 0),
	MOV(R1, R0), ANDI(R1, AUX2_ZERO), SKIPZ(R1), BR(9),
	MOV(R1, R0), ANDI(R1, AUX2_FAILING), SKIPNZ(R1), BR(9),
	IMM(R0, AUX2_CLEAR), OUT(R0, B1, 0),
	INTR_END
};

static const sun4m_set_t *
power_set(sun4m_t *s, udi_ubit8_t i)
{
	static const sun4m_set_t aux2 = { 1, aux2_list, NELEM(aux2_list) };
	static const sun4m_set_t control = { 4, control_list, NELEM(control_list) };
	static const sun4m_set_t config = { 1, config_list, NELEM(config_list) };

	(void)s;
	return i == 0 ? &aux2 : i == CONTROL_SET ? &control :
		i == CONFIG_SET ? &config : NULL;
}

/* Only a machine with a configuration register can tell about failures. */
static udi_ubit8_t
power_interrupts(sun4m_t *s)
{
	return s->n_sets > CONFIG_SET;
}

static void
power_probed(sun4m_t *s)
{
	if (!s->ok) {
		sun4m_refuse(s, "no such register", UDI_STAT_CANNOT_BIND);
		return;
	}
	if (++s->i < s->n_sets) {
		sun4m_pio(s, s->i, L_PROBE, power_probed);
		return;
	}
	if (s->n_sets > CONFIG_SET)
		s->u.word = sun4m_words(s)[W_CONFIG];
	sun4m_done(s);
}

static void
power_probe(sun4m_t *s)
{
	s->i = 0;
	sun4m_pio(s, 0, L_PROBE, power_probed);
}

static void
power_start(sun4m_t *s)
{
	if (s->n_sets > CONFIG_SET)
		sun4m_pio(s, CONFIG_SET, L_DETECT, sun4m_done);
	else
		sun4m_done(s);
}

static void
power_finish(sun4m_t *s)
{
	if (!s->started || s->n_sets <= CONFIG_SET) {
		sun4m_done(s);
		return;
	}
	sun4m_words(s)[W_CONFIG] = s->u.word;
	sun4m_pio(s, CONFIG_SET, L_RESTORE, sun4m_done);
}

static void
power_intr(sun4m_t *s, udi_ubit8_t i, const udi_ubit32_t *word)
{
	(void)i;
	(void)word;
	sun4m_event(s, SUN4M_POWER_EVENT_FAILING);
}

static void
still_running(sun4m_t *s)
{
	sun4m_answer(s, UDI_STAT_NOT_RESPONDING);
}

static void
power_written(sun4m_t *s)
{
	if (s->ok)
		sun4m_wait(s, 1, still_running);
	else
		sun4m_answer(s, UDI_STAT_HW_PROBLEM);
}

static void
power_request(sun4m_t *s)
{
	udi_boolean_t reset = s->req->op == POWER_GIO_OP_RESET;

	if (!(reset && s->n_sets > CONTROL_SET) && s->req->op != POWER_GIO_OP_OFF)
		sun4m_answer(s, UDI_STAT_NOT_SUPPORTED);
	else if (sun4m_params(s)->offset_lo != 0 || sun4m_params(s)->offset_hi != 0 ||
		 sun4m_length(s) != 0)
		sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
	else if (reset)
		sun4m_pio(s, CONTROL_SET, L_RESET, power_written);
	else
		sun4m_pio(s, 0, L_OFF, power_written);
}

const sun4m_kind_t sun4m_power = {
	"sun4m-power", POWER_GIO_TYPE, "power control", 1, power_intr_list,
	NELEM(power_intr_list), 0, power_set, power_interrupts, power_probe, power_start,
	power_finish, NULL, power_request, NULL, power_intr
};

/* ---- standby ------------------------------------------------------------------------------- */

/* 8 bits */
#define APC_STANDBY	0x01

#define L_STANDBY	2

static udi_pio_trans_t apc_list[] = {
	LABEL(L_PROBE),
	IMM(R0, 0), IN(R0, B1, 0),
	{ UDI_PIO_ADD_IMM + R0, B1, 1 }, SKIPNZ(R0), ENDI(1),
	ENDI(0),

	/* The CPU stops at the write. */
	LABEL(L_STANDBY),
	IMM(R0, 0), IN(R0, B1, 0),
	MOV(R1, R0), { UDI_PIO_ADD_IMM + R1, B1, 1 }, SKIPNZ(R1), ENDI(1),
	ORI(R0, APC_STANDBY), OUT(R0, B1, 0),
	ENDI(0)
};

static const sun4m_set_t *
apc_set(sun4m_t *s, udi_ubit8_t i)
{
	static const sun4m_set_t only = { 1, apc_list, NELEM(apc_list) };

	(void)s;
	return i == 0 ? &only : NULL;
}

static void
apc_probed(sun4m_t *s)
{
	if (s->ok)
		sun4m_done(s);
	else
		sun4m_refuse(s, "no such register", UDI_STAT_CANNOT_BIND);
}

static void
apc_probe(sun4m_t *s)
{
	sun4m_pio(s, 0, L_PROBE, apc_probed);
}

static void
written(sun4m_t *s)
{
	sun4m_answer(s, s->ok ? UDI_OK : UDI_STAT_HW_PROBLEM);
}

static void
apc_request(sun4m_t *s)
{
	if (s->req->op != SUN4M_APC_STANDBY)
		sun4m_answer(s, UDI_STAT_NOT_SUPPORTED);
	else if (sun4m_params(s)->offset_lo != 0 || sun4m_params(s)->offset_hi != 0 ||
		 sun4m_length(s) != 0)
		sun4m_answer(s, UDI_STAT_NOT_UNDERSTOOD);
	else
		sun4m_pio(s, 0, L_STANDBY, written);
}

const sun4m_kind_t sun4m_apc = {
	"sun4m-apc", SUN4M_APC_TYPE, "CPU standby", 1, NULL, 0, 0,
	apc_set, NULL, apc_probe, NULL, NULL, NULL, apc_request, NULL, NULL
};
