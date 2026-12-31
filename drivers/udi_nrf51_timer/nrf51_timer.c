/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_nrf51_timer/nrf51_timer.c -- the registers of the TIMER of
 * Nordic's nRF51. Everything else is ../common/timer/timer_core.c. See
 * PROVENANCE.md.
 *
 * The counter counts up from 0. When it arrives at CC[0] the hardware itself
 * clears or stops it. The counter cannot be read, only captured in CC[1].
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/timer/timer_gio.h"
#include "../common/timer/timer_core.h"
#include "../common/timer/timer_pio.h"

/* A task runs when 1 is written to it. */
#define START		0x000
#define STOP		0x004
#define CLEAR		0x00C
#define SHUTDOWN	0x010		/* saves the power that STOP does not */
#define CAPTURE1	0x044		/* CC[1] = the counter */
#define COMPARE0	0x140		/* the counter was at CC[0]. Write 0 to clear */
#define SHORTS		0x200		/* what COMPARE0 causes: */
#define  COMPARE0_CLEAR	0x0001
#define  COMPARE0_STOP	0x0100
#define INTENSET	0x304		/* interrupts, a 1 enables */
#define INTENCLR	0x308		/* or disables */
#define  INT_SHIFT	16		/* COMPARE0 */
#define MODE		0x504		/* 0: counts the clock */
#define BITMODE		0x508
#define  BITS_32	3
#define PRESCALER	0x510		/* n: divides by 2^n */
#define CC0		0x540
#define CC1		0x544
#define REG_SIZE	0x548

#define CLOCK		16000000UL
#define DIVISOR_MAX	512
#define WORD_PRESCALER	TIMER_S_EXTRA

/* A counter of 16 bits, TIMER1 or TIMER2 of the real chip, starts again within
 * this time, us. */
#define PAST_16_BITS	4200

/* An absent device reads as all ones. */
#define CHECK		IN(R0, COMPARE0), SKIPNNEG(R0), ENDI(TIMER_ABSENT)
#define INT_BIT(r)	IMM(r, 1), SHL(r, INT_SHIFT)
#define HALT		OUTI(STOP, 1), OUTI(SHUTDOWN, 1), INT_BIT(R1), \
			OUT(R1, INTENCLR), OUTI(COMPARE0, 0)
/* The mode and the width may only change while it is off. */
#define SET_UP		OUTI(MODE, 0), OUTI(BITMODE, BITS_32)
#define COUNTER(r)	OUTI(CAPTURE1, 1), IN(r, CC1)

static udi_pio_trans_t regs[] = {
	LABEL(TIMER_L_IDENT),
	IN(R0, COMPARE0), ANDI(R0, 0xFFFE), SKIPZ(R0), ENDI(TIMER_ABSENT),
	ENDI(0),

	LABEL(TIMER_L_PROBE),
	CHECK, HALT, SET_UP,
	OUTI(SHORTS, 0), OUTI(PRESCALER, 0),
	PATTERN(R2), OUT(R2, CC0), IN(R1, CC0), XOR(R1, R2),
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	OUTI(CLEAR, 1), OUTI(START, 1),
	COUNTER(R1), DELAY(PAST_16_BITS), COUNTER(R2),
	OUTI(STOP, 1), OUTI(SHUTDOWN, 1), OUTI(CLEAR, 1),
	XOR(R1, R2), SKIPNZ(R1), ENDI(TIMER_NO_CLOCK),
	{ UDI_PIO_SHIFT_RIGHT + R2, B4, 16 }, SKIPNZ(R2), ENDI(TIMER_ABSENT),
	ENDI(0),

	LABEL(TIMER_L_START),
	CHECK, HALT, SET_UP,
	LOAD(R1, WORD_PRESCALER), OUT(R1, PRESCALER),
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, SHORTS),
	LOAD(R1, TIMER_S_LOAD), OUT(R1, CC0),
	OUTI(CLEAR, 1), OUTI(COMPARE0, 0),
	INT_BIT(R1), OUT(R1, INTENSET),
	OUTI(START, 1),
	ENDI(0),

	LABEL(TIMER_L_STOP),
	CHECK, HALT,
	ENDI(0),

	/* If the flag is set the second value of the counter comes after it, if
	 * not the first value came before it. */
	LABEL(TIMER_L_READ),
	COUNTER(R2),
	CHECK,
	ANDI(R0, 1), SKIPNZ(R0), BR(10),
	COUNTER(R2),
	LABEL(10),
	STORE(TIMER_S_FLAG, R0), STORE(TIMER_S_COUNT, R2),
	ENDI(0)
};

static udi_pio_trans_t intr[] = {
	TIMER_INTR_ARM,
	IN(R0, COMPARE0), SKIPNNEG(R0), BR(9),
	SKIPNZ(R0), BR(9),
	IN(R1, INTENSET), INT_BIT(R2), AND(R1, R2), SKIPNZ(R1), BR(9),
	OUTI(COMPARE0, 0),
	ENDI(1),
	TIMER_INTR_UNCLAIMED
};

static udi_ubit32_t
divisor(udi_ubit32_t least)
{
	udi_ubit32_t n = 1;

	while (n < least)
		n <<= 1;
	return n;
}

static void
set(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode)
{
	udi_ubit32_t n = 0;

	(void)hw;
	while (1UL << n < run->divisor)
		n++;
	run->first = 0;
	run->last = run->ticks;
	run->word[TIMER_S_CONTROL] =
		mode == TIMER_GIO_ONCE ? COMPARE0_STOP : COMPARE0_CLEAR;
	run->word[TIMER_S_LOAD] = run->ticks;
	run->word[WORD_PRESCALER] = n;
}

udi_boolean_t
timer_find(const char *compatible, udi_ubit32_t clock, timer_hw_t *hw)
{
	(void)compatible;		/* the manifest matches only one */
	hw->what = "udi_nrf51_timer";
	hw->regs = regs;
	hw->n_regs = sizeof regs / sizeof regs[0];
	hw->intr = intr;
	hw->n_intr = sizeof intr / sizeof intr[0];
	hw->size = REG_SIZE;
	hw->timers = 1;
	hw->clock = CLOCK;
	hw->divisor = divisor;
	hw->divisor_max = DIVISOR_MAX;
	hw->set = set;
	/* The chip has only this clock, and its device tree need not tell it. */
	return clock == 0 || clock == CLOCK;
}
