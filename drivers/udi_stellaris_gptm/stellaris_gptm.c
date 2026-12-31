/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_stellaris_gptm/stellaris_gptm.c -- the registers of a
 * General-Purpose Timer Module of the Stellaris LM3S microcontrollers. Everything
 * else is ../common/timer/timer_core.c. A module has two timers of 16 bits, which
 * work here as one of 32. See PROVENANCE.md.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/timer/timer_gio.h"
#include "../common/timer/timer_core.h"
#include "../common/timer/timer_pio.h"

#define T_CFG		0x00
#define  CFG_32BIT	0
#define  CFG_BITS	3
#define T_TAMR		0x04
#define  MODE_ONCE	1
#define  MODE_PERIODIC	2
#define T_CTL		0x0C
#define  CTL_ENABLE	0x01
#define T_IMR		0x18
#define T_RIS		0x1C
#define T_MIS		0x20
#define T_ICR		0x24
#define  INT_TIMEOUT	0x01
#define  INT_ALL	0x070F
#define T_TAILR		0x28		/* counts from here to 0, then starts again */
#define T_TAR		0x48		/* the counter. Not in QEMU: 0 */
#define REG_SIZE	0x50

/* An absent device reads as all ones. Bit 31 of RIS is reserved. */
#define CHECK		IN(R0, T_RIS), SKIPNNEG(R0), ENDI(TIMER_ABSENT)
#define STOP		OUTI(T_CTL, 0), OUTI(T_IMR, 0), OUTI(T_ICR, INT_ALL)

static udi_pio_trans_t regs[] = {
	/* There is no identification. */
	LABEL(TIMER_L_IDENT),
	IN(R0, T_CFG), MOV(R1, R0), { UDI_PIO_SHIFT_RIGHT + R1, B4, CFG_BITS },
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	ENDI(0),

	/* It runs without an interrupt, to see whether it counts. A counter that
	 * is always 0 is that of QEMU, which works but cannot be read. */
	LABEL(TIMER_L_PROBE),
	CHECK, STOP,
	OUTI(T_CFG, CFG_32BIT), OUTI(T_TAMR, MODE_PERIODIC),
	PATTERN(R2), OUT(R2, T_TAILR), IN(R1, T_TAILR), XOR(R1, R2),
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	OUTI(T_CTL, CTL_ENABLE),
	IN(R1, T_TAR), DELAY(TIMER_PROBE_US), IN(R2, T_TAR),
	STOP,
	MOV(R0, R1), { UDI_PIO_OR + R0, B4, R2 }, SKIPNZ(R0), ENDI(0),
	XOR(R1, R2), SKIPNZ(R1), ENDI(TIMER_NO_CLOCK),
	ENDI(0),

	LABEL(TIMER_L_START),
	CHECK, STOP,
	OUTI(T_CFG, CFG_32BIT),
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, T_TAMR),
	LOAD(R1, TIMER_S_LOAD), OUT(R1, T_TAILR),
	OUTI(T_IMR, INT_TIMEOUT),
	OUTI(T_CTL, CTL_ENABLE),
	ENDI(0),

	LABEL(TIMER_L_STOP),
	CHECK, STOP,
	ENDI(0),

	/* If the flag is set the second value of the counter comes after it, if
	 * not the first value came before it. */
	LABEL(TIMER_L_READ),
	IN(R2, T_TAR),
	CHECK,
	ANDI(R0, INT_TIMEOUT),
	SKIPZ(R0), IN(R2, T_TAR),
	STORE(TIMER_S_FLAG, R0), STORE(TIMER_S_COUNT, R2),
	ENDI(0)
};

static udi_pio_trans_t intr[] = {
	TIMER_INTR_ARM,
	IN(R0, T_MIS), SKIPNNEG(R0), BR(9),
	ANDI(R0, INT_TIMEOUT), SKIPNZ(R0), BR(9),
	OUTI(T_ICR, INT_TIMEOUT),
	ENDI(1),
	TIMER_INTR_UNCLAIMED
};

/* There is a prescaler for 16 bits only. */
static udi_ubit32_t
divisor(udi_ubit32_t least)
{
	(void)least;
	return 1;
}

static void
set(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode)
{
	(void)hw;
	/* From the load to 0 and one tick more to start again. */
	run->word[TIMER_S_LOAD] = run->first = run->ticks - 1;
	run->word[TIMER_S_CONTROL] = mode == TIMER_GIO_ONCE ? MODE_ONCE : MODE_PERIODIC;
	run->word[TIMER_S_EXTRA] = 0;
	run->last = 0;
}

udi_boolean_t
timer_find(const char *compatible, udi_ubit32_t clock, timer_hw_t *hw)
{
	(void)compatible;		/* the manifest matches only one */
	hw->what = "udi_stellaris_gptm";
	hw->regs = regs;
	hw->n_regs = sizeof regs / sizeof regs[0];
	hw->intr = intr;
	hw->n_intr = sizeof intr / sizeof intr[0];
	hw->size = REG_SIZE;
	hw->stride = REG_SIZE;
	hw->timers = 1;
	hw->clock = clock;
	hw->divisor = divisor;
	hw->divisor_max = 1;
	hw->set = set;
	return clock != 0;
}
