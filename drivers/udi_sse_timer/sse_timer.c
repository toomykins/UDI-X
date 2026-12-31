/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_sse_timer/sse_timer.c -- the registers of the system timer in
 * Arm's SSE-300 and SSE-123 subsystems. Everything else is
 * ../common/timer/timer_core.c. See PROVENANCE.md.
 *
 * The timer compares with the system counter, which other devices use too and
 * which has to run already (udi_sse_counter). The driver uses the automatic
 * increment: at each expiry the hardware adds RELOAD to the value it waits for. The
 * core gets the distance to that value, which counts down like the counter of
 * other timers.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/timer/timer_gio.h"
#include "../common/timer/timer_core.h"
#include "../common/timer/timer_pio.h"

#define CNTPCT_LO	0x00		/* the system counter */
#define CTL		0x2C
#define  CTL_ENABLE	0x1		/* 2 masks the interrupt */
#define  CTL_STATUS	0x4
#define AIVAL_LO	0x40		/* the next expiry */
#define AIVAL_RELOAD	0x48
#define AIVAL_CTL	0x4C
#define  AIVAL_ENABLE	0x1
#define  AIVAL_CLR	0x2		/* set by an expiry, write 0 to clear */
#define CFG		0x50
#define  CFG_AIVAL	0xF		/* 1: it has the automatic increment */
#define PERIPH_ID0	0xFE0
#define PCELL_ID0	0xFF0
#define REG_SIZE	0x1000

/* An absent device reads as all ones. Bit 31 of CTL is reserved. */
#define CHECK		IN(R0, CTL), SKIPNNEG(R0), ENDI(TIMER_ABSENT)
#define STOP		OUTI(CTL, 0), OUTI(AIVAL_CTL, 0)
#define ID_IS(reg, mask, v) \
	IN(R0, reg), ANDI(R0, mask), IMM(R1, v), XOR(R0, R1), SKIPZ(R0), ENDI(TIMER_ABSENT)
#define SUB(r, s)	{ UDI_PIO_SUB + (r), B4, (s) }

static udi_pio_trans_t regs[] = {
	/* Part 0x0B7 by Arm (JEP106 code 0x3B), any revision */
	LABEL(TIMER_L_IDENT),
	ID_IS(PERIPH_ID0, 0xFF, 0xB7), ID_IS(PERIPH_ID0 + 4, 0xFF, 0xB0),
	ID_IS(PERIPH_ID0 + 8, 0x0F, 0x0B),
	ID_IS(PCELL_ID0, 0xFF, 0x0D), ID_IS(PCELL_ID0 + 4, 0xFF, 0xF0),
	ID_IS(PCELL_ID0 + 8, 0xFF, 0x05), ID_IS(PCELL_ID0 + 12, 0xFF, 0xB1),
	ID_IS(CFG, CFG_AIVAL, 1),
	ENDI(0),

	LABEL(TIMER_L_PROBE),
	CHECK, STOP,
	PATTERN(R2), OUT(R2, AIVAL_RELOAD), IN(R1, AIVAL_RELOAD), XOR(R1, R2),
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	IN(R1, CNTPCT_LO), DELAY(TIMER_PROBE_US), IN(R2, CNTPCT_LO), XOR(R1, R2),
	SKIPNZ(R1), ENDI(TIMER_NO_CLOCK),
	ENDI(0),

	LABEL(TIMER_L_START),
	CHECK, STOP,
	LOAD(R1, TIMER_S_LOAD), OUT(R1, AIVAL_RELOAD),
	OUTI(AIVAL_CTL, AIVAL_ENABLE),
	OUTI(CTL, CTL_ENABLE),
	ENDI(0),

	LABEL(TIMER_L_STOP),
	CHECK, STOP,
	ENDI(0),

	/* The value to wait for and the counter have to be of the same period, and
	 * of the one that the flag belongs to. */
	LABEL(TIMER_L_READ),
	IN(R4, AIVAL_LO), IN(R2, CNTPCT_LO),
	IN(R1, AIVAL_LO), XOR(R4, R1), SKIPZ(R4), IN(R2, CNTPCT_LO),
	CHECK,
	ANDI(R0, CTL_STATUS),
	SKIPNZ(R0), BR(10),
	IN(R1, AIVAL_LO), IN(R2, CNTPCT_LO),
	LABEL(10),
	SUB(R1, R2),
	STORE(TIMER_S_FLAG, R0), STORE(TIMER_S_COUNT, R1),
	ENDI(0)
};

static udi_pio_trans_t intr[] = {
	TIMER_INTR_ARM,
	IN(R0, CTL), SKIPNNEG(R0), BR(9),
	ANDI(R0, CTL_STATUS), SKIPNZ(R0), BR(9),
	OUTI(AIVAL_CTL, AIVAL_ENABLE),		/* and not AIVAL_CLR */
	ENDI(1),
	TIMER_INTR_UNCLAIMED
};

static udi_ubit32_t
divisor(udi_ubit32_t least)
{
	(void)least;
	return 1;
}

/* With TIMER_GIO_ONCE the core stops it after the first expiry. */
static void
set(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode)
{
	(void)hw;
	(void)mode;
	run->word[TIMER_S_CONTROL] = run->word[TIMER_S_EXTRA] = 0;
	run->word[TIMER_S_LOAD] = run->ticks;
	run->first = run->ticks;
	run->last = 0;
}

udi_boolean_t
timer_find(const char *compatible, udi_ubit32_t clock, timer_hw_t *hw)
{
	(void)compatible;		/* the manifest matches only one */
	hw->what = "udi_sse_timer";
	hw->regs = regs;
	hw->n_regs = sizeof regs / sizeof regs[0];
	hw->intr = intr;
	hw->n_intr = sizeof intr / sizeof intr[0];
	hw->size = REG_SIZE;
	hw->timers = 1;
	hw->clock = clock;
	hw->divisor = divisor;
	hw->divisor_max = 1;
	hw->set = set;
	return clock != 0;
}
