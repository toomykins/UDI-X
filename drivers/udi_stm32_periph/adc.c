/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * One of the analog-to-digital converters of the STM32F2 and F4, with the
 * operations of ../common/adc/adc_gio.h. A request makes one conversion of one
 * channel. It takes some 500 cycles of the ADC's clock because the driver
 * samples as long as it can: it does not know what drives the input. A timer
 * waits for that. The interrupt is shared by all converters and not used.
 *
 * The clock divider and the switches for the temperature sensor, the reference
 * and the battery are in registers for all converters together, which belong
 * to the firmware. plat_clock_frequency is the clock behind that divider.
 */
#include "periph.h"
#include "../common/adc/adc_gio.h"

/* Registers (RM0090, 13.13), 32 bits only. */
#define R_SR		0x00		/* write 0 to clear */
#define  SR_EOC		0x02
#define  SR_STRT	0x10		/* a conversion has started */
#define  SR_ZERO_SHIFT	6		/* the bits from here on are 0 */
#define R_CR1		0x04
#define  CR1_RES_SHIFT	24		/* 0: 12 bits, then 2 less each */
#define R_CR2		0x08
#define  CR2_ADON	0x0001
#define  CR2_SWSTART_16	0x4000		/* bit 30, 0 again once it has started */
#define R_SMPR1		0x0C
#define R_SMPR2		0x10
#define R_SQR1		0x2C		/* 0: one conversion */
#define R_SQR3		0x34		/* its channel */
#define R_DR		0x4C
#define REG_SIZE	0x50

#define CHANNELS	19
#define CYCLES		500		/* 480 to sample, 12 to convert, and some */
#define CLOCK_MIN	100000UL
#define TEST		0x155		/* for SQR3 */
#define STRIKES		5

#define M_CR1		0
#define M_CHANNEL	1
#define M_VALUE		2
#define M_STATUS	3

#define L_START		3
#define L_COLLECT	4

/* results of L_COLLECT, besides the common ones */
#define NO_FLAGS	16

#define SHL(r, n)	{ UDI_PIO_SHIFT_LEFT + (r), B4, (n) }
/* R0 has SR. */
#define CHECK_SR	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 }, \
			SHR(R1, SR_ZERO_SHIFT), SKIPZ(R1), ENDI(PIO_ABSENT)

static udi_pio_trans_t adc_regs[] = {
	LABEL(L_PROBE),
	IN(R0, R_SR), CHECK_SR,
	OUTI(R_CR2, 0), OUTI(R_CR1, 0), OUTI(R_SR, 0),
	OUTI(R_SQR3, TEST), IN(R0, R_SQR3), ADDI(R0, 0x10000L - TEST),
	SKIPZ(R0), ENDI(PIO_ABSENT),
	OUTI(R_SQR3, 0),
	ENDI(PIO_OK),

	/* Off, it uses no power and stops a conversion. */
	LABEL(L_QUIET),
	OUTI(R_CR2, 0), OUTI(R_SR, 0),
	ENDI(PIO_OK),

	LABEL(L_START),
	IN(R0, R_SR), CHECK_SR,
	LOAD(R2, M_CR1), OUT(R2, R_CR1),
	IMM(R2, 0x07FF), SHL(R2, 16), ORI(R2, 0xFFFF), OUT(R2, R_SMPR1),
	IMM(R2, 0x3FFF), SHL(R2, 16), ORI(R2, 0xFFFF), OUT(R2, R_SMPR2),
	OUTI(R_SQR1, 0), LOAD(R2, M_CHANNEL), OUT(R2, R_SQR3),
	/* It needs 3 us to wake up. */
	OUTI(R_CR2, CR2_ADON), IN(R0, R_CR2), DELAY(4),
	OUTI(R_SR, 0),
	IMM(R2, CR2_SWSTART_16), SHL(R2, 16), ORI(R2, CR2_ADON), OUT(R2, R_CR2),
	ENDI(PIO_OK),

	/* CR2 comes first. The other way round, a conversion that starts between
	 * the two reads would show neither SWSTART nor STRT. */
	LABEL(L_COLLECT),
	IN(R2, R_CR2),
	IN(R0, R_SR), STORE(M_STATUS, R0), CHECK_SR,
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R1, B4, R0 },
	ANDI(R1, SR_EOC), SKIPNZ(R1), BR(10),
	IN(R1, R_DR), STORE(M_VALUE, R1),
	ENDI(PIO_OK),
	/* The conversion has started or is still to start: wait. */
	LABEL(10),
	ANDI(R0, SR_STRT), SKIPZ(R0), ENDI(PIO_WAIT),
	{ UDI_PIO_STORE + UDI_PIO_DIRECT + R0, B4, R2 },
	SHR(R0, 16), ANDI(R0, CR2_SWSTART_16), SKIPZ(R0), ENDI(PIO_WAIT),
	/* Neither, although the converter is on. The chip cannot be in this
	 * state, as STRT goes on when SWSTART goes off. QEMU is: its converter has
	 * no flags, and the result is there. */
	ANDI(R2, CR2_ADON), SKIPNZ(R2), ENDI(PIO_ERROR),
	IN(R1, R_DR), STORE(M_VALUE, R1),
	ENDI(NO_FLAGS)
};

enum { ADC_START, ADC_COLLECT, ADC_OFF };	/* step */

static udi_boolean_t
attr_next(periph_t *p)
{
	udi_strcpy(p->attr_name, "adc_vref_millivolts");
	return !p->adc.asked;
}

static const char *
attr_got(periph_t *p, udi_instance_attr_type_t type, udi_size_t len)
{
	if (type == UDI_ATTR_UBIT32 && len == 4)
		p->adc.vref_mv = UDI_ATTR32_GET((udi_ubit8_t *)p->attr);
	p->adc.asked = TRUE;
	return NULL;
}

static const char *
configured(periph_t *p)
{
	return p->clock < CLOCK_MIN ? "clock frequency unknown" : NULL;
}

static void
wait(periph_t *p)
{
	/* the time of a conversion, rounded up */
	periph_after(p, CYCLES * 1000UL / (p->clock / 1000) + 1);
}

static udi_status_t
start(periph_t *p)
{
	adc_t *a = &p->adc;
	udi_ubit32_t channel, bits;

	if (PARAMS(p) == NULL)
		return UDI_STAT_NOT_UNDERSTOOD;
	channel = PARAMS(p)->offset_lo;
	bits = PARAMS(p)->offset_hi;
	switch (p->g.req->op) {
	case ADC_GIO_OP_LIMITS:
		if (channel != 0 || bits != 0 || DATA_LEN(p) != ADC_GIO_LIMITS_SIZE)
			return UDI_STAT_NOT_UNDERSTOOD;
		put32(p->reply, 12);
		put32(p->reply + 4, 1UL << 11 | 1UL << 9 | 1UL << 7 | 1UL << 5);
		put32(p->reply + 8, a->vref_mv);
		periph_reply(p, ADC_GIO_LIMITS_SIZE);
		return UDI_OK;
	case ADC_GIO_OP_READ:
		break;
	default:
		return UDI_STAT_NOT_SUPPORTED;
	}
	if (bits == 0)
		bits = 12;
	if (channel >= CHANNELS || bits < 6 || bits > 12 || bits % 2 != 0 ||
	    DATA_LEN(p) != ADC_GIO_READ_SIZE)
		return UDI_STAT_NOT_UNDERSTOOD;
	a->bits = bits;
	a->strikes = 0;
	a->step = ADC_START;
	p->mem[M_CR1] = (12 - bits) / 2 << CR1_RES_SHIFT;
	p->mem[M_CHANNEL] = channel;
	periph_io(p, p->regs, L_START);
	return UDI_OK;
}

static void
expired(periph_t *p)
{
	p->adc.step = ADC_COLLECT;
	periph_io(p, p->regs, L_COLLECT);
}

/* The converter goes off after each request, whatever came of it. */
static void
end(periph_t *p, udi_status_t st)
{
	p->adc.result = st;
	p->adc.step = ADC_OFF;
	periph_io(p, p->regs, L_QUIET);
}

static void
ran(periph_t *p, udi_ubit16_t result)
{
	adc_t *a = &p->adc;

	if (a->step == ADC_OFF) {
		if (a->result != UDI_OK) {
			periph_done(p, a->result);
			return;
		}
		put32(p->reply, p->mem[M_VALUE]);
		periph_reply(p, ADC_GIO_READ_SIZE);
		return;
	}
	if (result == PIO_ABSENT || result == PIO_ERROR) {
		udi_debug_printf("stm32 adc: %s\n", result == PIO_ABSENT ?
				 "the registers are gone" : "it has gone off");
		end(p, result == PIO_ABSENT ? UDI_STAT_NOT_RESPONDING : UDI_STAT_HW_PROBLEM);
		return;
	}
	if (a->step == ADC_START) {
		wait(p);
		return;
	}
	if (result == PIO_WAIT) {
		if (++a->strikes < STRIKES) {
			wait(p);
			return;
		}
		udi_debug_printf("stm32 adc: no end of conversion, status %x\n",
				 (unsigned)p->mem[M_STATUS]);
		end(p, UDI_STAT_TIMEOUT);
		return;
	}
	if (result == NO_FLAGS && !a->no_flags) {
		udi_debug_printf("stm32 adc: no status flags, as in QEMU\n");
		a->no_flags = TRUE;
	}
	if (p->mem[M_VALUE] >> a->bits != 0) {
		udi_debug_printf("stm32 adc: %x is not a result of %u bits\n",
				 (unsigned)p->mem[M_VALUE], (unsigned)a->bits);
		end(p, UDI_STAT_HW_PROBLEM);
		return;
	}
	end(p, UDI_OK);
}

const kind_t adc_kind = {
	"st,stm32f4-adc", ADC_GIO_TYPE, adc_regs, NELEM(adc_regs), REG_SIZE, CHANNELS,
	attr_next, attr_got, configured,
	NULL, 0, 0, NULL,
	NULL, 0, 0, NULL,
	start, ran, expired, NULL, NULL, NULL
};
