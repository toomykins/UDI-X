/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sp804/sp804.c -- the registers of the Arm Dual-Timer Module
 * (SP804). Everything else is ../common/timer/timer_core.c. The two timers are
 * alike and share the interrupt TIMINTC. See PROVENANCE.md.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/timer/timer_gio.h"
#include "../common/timer/timer_core.h"
#include "../common/timer/timer_pio.h"

#define T_LOAD		0x00		/* a write also loads the counter */
#define T_VALUE		0x04		/* counts down */
#define T_CONTROL	0x08
#define  C_ENABLE	0x80
#define  C_PERIODIC	0x40		/* 0: free-running */
#define  C_INTR		0x20
#define  C_PRESCALE_16	0x04
#define  C_PRESCALE_256	0x08
#define  C_32BIT	0x02
#define  C_ONESHOT	0x01
#define T_INTCLR	0x0C		/* any write clears the interrupt */
#define T_RIS		0x10
#define T_MIS		0x14
#define SECOND		0x20		/* the registers of the second timer */
#define PERIPH_ID0	0xFE0
#define PCELL_ID0	0xFF0
#define REG_SIZE	0x1000

/* An absent device reads as all ones. Bit 31 of RIS is reserved. */
#define CHECK		IN(R0, T_RIS), SKIPNNEG(R0), ENDI(TIMER_ABSENT)
#define STOP		OUTI(T_CONTROL, 0), OUTI(T_INTCLR, 1)
#define ID_IS(reg, mask, v) \
	IN(R0, reg), ANDI(R0, mask), IMM(R1, v), XOR(R0, R1), SKIPZ(R0), ENDI(TIMER_ABSENT)

static udi_pio_trans_t regs[] = {
	/* Part 0x804 by Arm (0x41), any revision */
	LABEL(TIMER_L_IDENT),
	ID_IS(PERIPH_ID0, 0xFF, 0x04), ID_IS(PERIPH_ID0 + 4, 0xFF, 0x18),
	ID_IS(PERIPH_ID0 + 8, 0x0F, 0x04),
	ID_IS(PCELL_ID0, 0xFF, 0x0D), ID_IS(PCELL_ID0 + 4, 0xFF, 0xF0),
	ID_IS(PCELL_ID0 + 8, 0xFF, 0x05), ID_IS(PCELL_ID0 + 12, 0xFF, 0xB1),
	ENDI(0),

	/* Free-running without an interrupt, to see whether it counts */
	LABEL(TIMER_L_PROBE),
	CHECK, STOP,
	OUTI(T_CONTROL, C_32BIT),
	PATTERN(R2), OUT(R2, T_LOAD), IN(R1, T_LOAD), XOR(R1, R2),
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	OUTI(T_CONTROL, C_32BIT | C_ENABLE),
	IN(R1, T_VALUE), DELAY(TIMER_PROBE_US), IN(R2, T_VALUE), XOR(R1, R2),
	STOP,
	SKIPNZ(R1), ENDI(TIMER_NO_CLOCK),
	ENDI(0),

	/* The mode and the prescaler must not change while the timer is on. */
	LABEL(TIMER_L_START),
	CHECK, STOP,
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, T_CONTROL),
	LOAD(R2, TIMER_S_LOAD), OUT(R2, T_LOAD),
	ORI(R1, C_ENABLE), OUT(R1, T_CONTROL),
	ENDI(0),

	LABEL(TIMER_L_STOP),
	CHECK, STOP,
	ENDI(0),

	/* If the flag is set the second value of the counter comes after it, if
	 * not the first value came before it. */
	LABEL(TIMER_L_READ),
	IN(R2, T_VALUE),
	CHECK,
	ANDI(R0, 1),
	SKIPZ(R0), IN(R2, T_VALUE),
	STORE(TIMER_S_FLAG, R0), STORE(TIMER_S_COUNT, R2),
	ENDI(0)
};

static udi_pio_trans_t intr[] = {
	TIMER_INTR_ARM,
	IMM(R2, 0),
	IN(R0, T_MIS), SKIPNNEG(R0), BR(9),
	ANDI(R0, 1), SKIPNZ(R0), BR(10),
	OUTI(T_INTCLR, 1), ORI(R2, 1),
	LABEL(10),
	IN(R0, SECOND + T_MIS), ANDI(R0, 1), SKIPNZ(R0), BR(11),
	OUTI(SECOND + T_INTCLR, 1), ORI(R2, 2),
	LABEL(11),
	SKIPNZ(R2), BR(9),
	ENDR(R2),
	TIMER_INTR_UNCLAIMED
};

static udi_ubit32_t
divisor(udi_ubit32_t least)
{
	return least <= 1 ? 1 : least <= 16 ? 16 : 256;
}

static void
set(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode)
{
	(void)hw;
	run->word[TIMER_S_CONTROL] = C_32BIT | C_INTR |
		(mode == TIMER_GIO_ONCE ? C_ONESHOT : C_PERIODIC) |
		(run->divisor == 256 ? C_PRESCALE_256 :
		 run->divisor == 16 ? C_PRESCALE_16 : 0);
	run->word[TIMER_S_LOAD] = run->ticks;
	run->word[TIMER_S_EXTRA] = 0;
	run->first = run->ticks;
	run->last = 0;
}

udi_boolean_t
timer_find(const char *compatible, udi_ubit32_t clock, timer_hw_t *hw)
{
	(void)compatible;		/* the manifest matches only one */
	hw->what = "udi_sp804";
	hw->regs = regs;
	hw->n_regs = sizeof regs / sizeof regs[0];
	hw->intr = intr;
	hw->n_intr = sizeof intr / sizeof intr[0];
	hw->size = REG_SIZE;
	hw->stride = SECOND;
	hw->timers = 2;
	hw->clock = clock;
	hw->divisor = divisor;
	hw->divisor_max = 256;
	hw->set = set;
	return clock != 0;
}
