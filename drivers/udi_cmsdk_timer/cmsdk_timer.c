/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_cmsdk_timer/cmsdk_timer.c -- the registers of the two timers in
 * Arm's Cortex-M System Design Kit: the APB timer, one counter, and the APB
 * dual timer, a relative of the SP804. Everything else is
 * ../common/timer/timer_core.c. See PROVENANCE.md.
 *
 * Both count down to 0, stay there for a tick and then start at the reload
 * value. So the first run begins at the number of ticks, and the reload value
 * is one less.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/timer/timer_gio.h"
#include "../common/timer/timer_core.h"
#include "../common/timer/timer_pio.h"

/* APB timer */
#define T_CTRL		0x00
#define  T_ENABLE	0x1	/* bits 1 and 2 choose the pin EXTIN */
#define  T_INTR		0x8
#define T_VALUE		0x04
#define T_RELOAD	0x08	/* a write also loads the counter */
#define T_INTSTATUS	0x0C	/* write 1 to clear */

/* APB dual timer */
#define D_LOAD		0x00	/* a write also loads the counter */
#define D_VALUE		0x04
#define D_CONTROL	0x08
#define  D_ENABLE	0x80
#define  D_PERIODIC	0x40
#define  D_INTR		0x20
#define  D_PRESCALE_16	0x04
#define  D_PRESCALE_256	0x08
#define  D_32BIT	0x02
#define  D_ONESHOT	0x01
#define D_INTCLR	0x0C	/* any write clears the interrupt */
#define D_RIS		0x10
#define D_MIS		0x14
#define D_BGLOAD	0x18	/* D_LOAD that leaves the counter alone */
#define D_SECOND	0x20	/* the registers of the second timer */

/* both */
#define PERIPH_ID0	0xFE0
#define PCELL_ID0	0xFF0
#define REG_SIZE	0x1000

/* An absent device reads as all ones. Bit 31 of both registers is reserved. */
#define CHECK(status)	IN(R0, status), SKIPNNEG(R0), ENDI(TIMER_ABSENT)
#define ID_IS(reg, mask, v) \
	IN(R0, reg), ANDI(R0, mask), IMM(R1, v), XOR(R0, R1), SKIPZ(R0), ENDI(TIMER_ABSENT)
/* Part 0x8xx by Arm (JEP106 code 0x3B), any revision */
#define IDENT(part) \
	LABEL(TIMER_L_IDENT), \
	ID_IS(PERIPH_ID0, 0xFF, part), ID_IS(PERIPH_ID0 + 4, 0xFF, 0xB8), \
	ID_IS(PERIPH_ID0 + 8, 0x0F, 0x0B), \
	ID_IS(PCELL_ID0, 0xFF, 0x0D), ID_IS(PCELL_ID0 + 4, 0xFF, 0xF0), \
	ID_IS(PCELL_ID0 + 8, 0xFF, 0x05), ID_IS(PCELL_ID0 + 12, 0xFF, 0xB1), \
	ENDI(0)
/* If the flag is set the second value of the counter comes after it, if not
 * the first value came before it. */
#define READ(status, value) \
	LABEL(TIMER_L_READ), \
	IN(R2, value), \
	CHECK(status), \
	ANDI(R0, 1), \
	SKIPZ(R0), IN(R2, value), \
	STORE(TIMER_S_FLAG, R0), STORE(TIMER_S_COUNT, R2), \
	ENDI(0)

#define T_STOP		OUTI(T_CTRL, 0), OUTI(T_INTSTATUS, 1)

static udi_pio_trans_t single_regs[] = {
	IDENT(0x22),

	LABEL(TIMER_L_PROBE),
	CHECK(T_INTSTATUS), T_STOP,
	PATTERN(R2), OUT(R2, T_RELOAD), IN(R1, T_RELOAD), XOR(R1, R2),
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	OUTI(T_CTRL, T_ENABLE),
	IN(R1, T_VALUE), DELAY(TIMER_PROBE_US), IN(R2, T_VALUE), XOR(R1, R2),
	T_STOP,
	SKIPNZ(R1), ENDI(TIMER_NO_CLOCK),
	ENDI(0),

	LABEL(TIMER_L_START),
	CHECK(T_INTSTATUS), T_STOP,
	LOAD(R1, TIMER_S_EXTRA), OUT(R1, T_RELOAD),
	LOAD(R1, TIMER_S_LOAD), OUT(R1, T_VALUE),
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, T_CTRL),
	ENDI(0),

	LABEL(TIMER_L_STOP),
	CHECK(T_INTSTATUS), T_STOP,
	ENDI(0),

	READ(T_INTSTATUS, T_VALUE)
};

static udi_pio_trans_t single_intr[] = {
	TIMER_INTR_ARM,
	IN(R0, T_INTSTATUS), SKIPNNEG(R0), BR(9),
	ANDI(R0, 1), SKIPNZ(R0), BR(9),
	OUT(R0, T_INTSTATUS),
	ENDI(1),
	TIMER_INTR_UNCLAIMED
};

#define D_STOP		OUTI(D_CONTROL, 0), OUTI(D_INTCLR, 1)

static udi_pio_trans_t dual_regs[] = {
	IDENT(0x23),

	/* Free-running without an interrupt, to see whether it counts */
	LABEL(TIMER_L_PROBE),
	CHECK(D_RIS), D_STOP,
	OUTI(D_CONTROL, D_32BIT),
	PATTERN(R2), OUT(R2, D_LOAD), IN(R1, D_LOAD), XOR(R1, R2),
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	OUTI(D_CONTROL, D_32BIT | D_ENABLE),
	IN(R1, D_VALUE), DELAY(TIMER_PROBE_US), IN(R2, D_VALUE), XOR(R1, R2),
	D_STOP,
	SKIPNZ(R1), ENDI(TIMER_NO_CLOCK),
	ENDI(0),

	/* The mode and the prescaler must not change while the timer is on. */
	LABEL(TIMER_L_START),
	CHECK(D_RIS), D_STOP,
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, D_CONTROL),
	LOAD(R2, TIMER_S_LOAD), OUT(R2, D_LOAD),
	LOAD(R2, TIMER_S_EXTRA), OUT(R2, D_BGLOAD),
	ORI(R1, D_ENABLE), OUT(R1, D_CONTROL),
	ENDI(0),

	LABEL(TIMER_L_STOP),
	CHECK(D_RIS), D_STOP,
	ENDI(0),

	READ(D_RIS, D_VALUE)
};

static udi_pio_trans_t dual_intr[] = {
	TIMER_INTR_ARM,
	IMM(R2, 0),
	IN(R0, D_MIS), SKIPNNEG(R0), BR(9),
	ANDI(R0, 1), SKIPNZ(R0), BR(10),
	OUTI(D_INTCLR, 1), ORI(R2, 1),
	LABEL(10),
	IN(R0, D_SECOND + D_MIS), ANDI(R0, 1), SKIPNZ(R0), BR(11),
	OUTI(D_SECOND + D_INTCLR, 1), ORI(R2, 2),
	LABEL(11),
	SKIPNZ(R2), BR(9),
	ENDR(R2),
	TIMER_INTR_UNCLAIMED
};

#define NELEM(a)	(sizeof (a) / sizeof ((a)[0]))

static udi_ubit32_t
single_divisor(udi_ubit32_t least)
{
	(void)least;
	return 1;
}

static udi_ubit32_t
dual_divisor(udi_ubit32_t least)
{
	return least <= 1 ? 1 : least <= 16 ? 16 : 256;
}

static void
set_counter(timer_run_t *run)
{
	run->word[TIMER_S_LOAD] = run->ticks;
	run->word[TIMER_S_EXTRA] = run->ticks - 1;
	run->first = run->ticks;
	run->last = 0;
}

/* It has no way to run once. The core stops it after the first expiry. */
static void
single_set(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode)
{
	(void)hw;
	(void)mode;
	run->word[TIMER_S_CONTROL] = T_INTR | T_ENABLE;
	set_counter(run);
}

static void
dual_set(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode)
{
	(void)hw;
	run->word[TIMER_S_CONTROL] = D_32BIT | D_INTR | D_PERIODIC |
		(mode == TIMER_GIO_ONCE ? D_ONESHOT : 0) |
		(run->divisor == 256 ? D_PRESCALE_256 :
		 run->divisor == 16 ? D_PRESCALE_16 : 0);
	set_counter(run);
}

udi_boolean_t
timer_find(const char *compatible, udi_ubit32_t clock, timer_hw_t *hw)
{
	hw->size = REG_SIZE;
	hw->clock = clock;
	if (udi_strcmp(compatible, "arm,cmsdk-dtimer") == 0) {
		hw->what = "udi_cmsdk_timer (dual)";
		hw->regs = dual_regs;
		hw->n_regs = NELEM(dual_regs);
		hw->intr = dual_intr;
		hw->n_intr = NELEM(dual_intr);
		hw->stride = D_SECOND;
		hw->timers = 2;
		hw->divisor = dual_divisor;
		hw->divisor_max = 256;
		hw->set = dual_set;
	} else {			/* the manifest has only these */
		hw->what = "udi_cmsdk_timer";
		hw->regs = single_regs;
		hw->n_regs = NELEM(single_regs);
		hw->intr = single_intr;
		hw->n_intr = NELEM(single_intr);
		hw->timers = 1;
		hw->divisor = single_divisor;
		hw->divisor_max = 1;
		hw->set = single_set;
	}
	return clock != 0;
}
