/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_imx_timer/imx_timer.c -- the registers of two timers of the i.MX
 * processors, the General Purpose Timer (GPT) from the i.MX31 on and the
 * Enhanced Periodic Interrupt Timer (EPIT). Everything else is
 * ../common/timer/timer_core.c. See PROVENANCE.md.
 *
 * Neither can stop by itself. A timer that is to run once is stopped by the
 * core after its interrupt. Until then the counter goes on through its 32
 * bits, so it cannot expire a second time.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "../common/timer/timer_gio.h"
#include "../common/timer/timer_core.h"
#include "../common/timer/timer_pio.h"

/* GPT. It counts up. */
#define G_CR		0x00
#define  G_CR_EN	0x0001
#define  G_CR_ENMOD	0x0002		/* counts from 0 when it is enabled */
#define  G_CR_WAITEN	0x0008		/* also counts while the CPU waits */
#define  G_CR_SOURCE(n)	((udi_ubit32_t)(n) << 6)
#define  G_CR_FRR	0x0200		/* 0: starts again when it is at OCR1 */
#define  G_CR_24MEN	0x0400		/* i.MX7: lets the crystal's clock in */
#define  G_CR_SWR	0x8000
#define G_PR		0x04		/* divides by PR + 1 */
#define G_SR		0x08		/* write 1 to clear. Bits 6 to 31 are 0 */
#define  G_SR_ALL	0x3F
#define  G_OF1		0x01		/* the counter was at OCR1. In SR and IR */
#define G_IR		0x0C
#define G_OCR1		0x10
#define G_CNT		0x24
#define G_SIZE		0x28
#define G_WORD_PR	TIMER_S_EXTRA

/* EPIT. It counts down. */
#define E_CR		0x00
#define  E_CR_EN	0x00000001UL
#define  E_CR_ENMOD	0x00000002UL	/* counts from the start when enabled */
#define  E_CR_OCIEN	0x00000004UL	/* interrupt at the compare value */
#define  E_CR_RLD	0x00000008UL	/* starts at LR, not at 0xFFFFFFFF */
#define  E_CR_PRE(n)	((udi_ubit32_t)((n) - 1) << 4)	/* divides by n */
#define  E_CR_WAITEN	0x00080000UL
#define  E_CR_SOURCE(n)	((udi_ubit32_t)(n) << 24)
#define E_SR		0x04		/* write 1 to clear. Bits 1 to 31 are 0 */
#define E_LR		0x08
#define E_CMP		0x0C
#define E_CNT		0x10
#define E_SIZE		0x14

#define DIVISOR_MAX	4096
/* Both: the clock that the CCM makes for the timers, ipg_clk_highfreq */
#define SOURCE_CCM	2
/* GPT: the 24 MHz crystal, on the i.MX6Q divided by 8 */
#define SOURCE_CRYSTAL	5

#define RESET_US	100

/* An absent device reads as all ones. */
#define CHECK(sr)	IN(R0, sr), SKIPNNEG(R0), ENDI(TIMER_ABSENT)
/* Wait until the bit in R3 is gone from CR. The label is for the loop. */
#define WAIT_RESET(cr, label) \
	IMM(R4, RESET_US), \
	LABEL(label), \
	IN(R1, cr), AND(R1, R3), SKIPNZ(R1), BR((label) + 1), \
	DELAY(1), ADDI(R4, 0xFFFF), SKIPZ(R4), BR(label), \
	ENDI(TIMER_ABSENT), \
	LABEL((label) + 1)

/* The clock source may only change while the timer is off. */
#define G_STOP		IN(R1, G_CR), MOV(R3, R1), ANDI(R3, G_CR_EN), XOR(R1, R3), \
			OUT(R1, G_CR), OUTI(G_IR, 0), OUTI(G_SR, G_SR_ALL)

static udi_pio_trans_t gpt_regs[] = {
	LABEL(TIMER_L_IDENT),
	IN(R0, G_SR), ANDI(R0, 0xFFFF & ~G_SR_ALL), SKIPZ(R0), ENDI(TIMER_ABSENT),
	ENDI(0),

	LABEL(TIMER_L_PROBE),
	CHECK(G_SR), G_STOP,
	OUTI(G_CR, 0), OUTI(G_CR, G_CR_SWR), WAIT_RESET(G_CR, 10),
	PATTERN(R2), OUT(R2, G_OCR1), IN(R1, G_OCR1), XOR(R1, R2),
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, G_CR), ORI(R1, G_CR_EN), OUT(R1, G_CR),
	IN(R1, G_CNT), DELAY(TIMER_PROBE_US), IN(R2, G_CNT), XOR(R2, R1),
	G_STOP,
	SKIPNZ(R2), ENDI(TIMER_NO_CLOCK),
	ENDI(0),

	LABEL(TIMER_L_START),
	CHECK(G_SR), G_STOP,
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, G_CR),
	LOAD(R2, G_WORD_PR), OUT(R2, G_PR),
	LOAD(R2, TIMER_S_LOAD), OUT(R2, G_OCR1),
	OUTI(G_IR, G_OF1),
	ORI(R1, G_CR_EN), OUT(R1, G_CR),
	ENDI(0),

	LABEL(TIMER_L_STOP),
	CHECK(G_SR), G_STOP,
	ENDI(0),

	/* If the flag is set the second value of the counter comes after it, if
	 * not the first value came before it. */
	LABEL(TIMER_L_READ),
	IN(R2, G_CNT),
	CHECK(G_SR),
	ANDI(R0, G_OF1),
	SKIPZ(R0), IN(R2, G_CNT),
	STORE(TIMER_S_FLAG, R0), STORE(TIMER_S_COUNT, R2),
	ENDI(0)
};

static udi_pio_trans_t gpt_intr[] = {
	TIMER_INTR_ARM,
	IN(R0, G_SR), SKIPNNEG(R0), BR(9),
	IN(R1, G_IR), AND(R0, R1), ANDI(R0, G_OF1), SKIPNZ(R0), BR(9),
	OUT(R0, G_SR),
	ENDI(1),
	TIMER_INTR_UNCLAIMED
};

#define E_STOP		OUTI(E_CR, 0), OUTI(E_SR, 1)

static udi_pio_trans_t epit_regs[] = {
	LABEL(TIMER_L_IDENT),
	IN(R0, E_SR), ANDI(R0, 0xFFFE), SKIPZ(R0), ENDI(TIMER_ABSENT),
	ENDI(0),

	LABEL(TIMER_L_PROBE),
	CHECK(E_SR), E_STOP,
	IMM(R3, 1), SHL(R3, 16), OUT(R3, E_CR), WAIT_RESET(E_CR, 10),
	PATTERN(R2), OUT(R2, E_LR), IN(R1, E_LR), XOR(R1, R2),
	SKIPZ(R1), ENDI(TIMER_ABSENT),
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, E_CR), ORI(R1, E_CR_EN), OUT(R1, E_CR),
	IN(R1, E_CNT), DELAY(TIMER_PROBE_US), IN(R2, E_CNT), XOR(R2, R1),
	E_STOP,
	SKIPNZ(R2), ENDI(TIMER_NO_CLOCK),
	ENDI(0),

	LABEL(TIMER_L_START),
	CHECK(E_SR), E_STOP,
	LOAD(R1, TIMER_S_CONTROL), OUT(R1, E_CR),
	LOAD(R2, TIMER_S_LOAD), OUT(R2, E_LR),
	LOAD(R2, TIMER_S_EXTRA), OUT(R2, E_CMP),
	OUTI(E_SR, 1),
	ORI(R1, E_CR_EN), OUT(R1, E_CR),
	ENDI(0),

	LABEL(TIMER_L_STOP),
	CHECK(E_SR), E_STOP,
	ENDI(0),

	LABEL(TIMER_L_READ),
	IN(R2, E_CNT),
	CHECK(E_SR),
	ANDI(R0, 1),
	SKIPZ(R0), IN(R2, E_CNT),
	STORE(TIMER_S_FLAG, R0), STORE(TIMER_S_COUNT, R2),
	ENDI(0)
};

static udi_pio_trans_t epit_intr[] = {
	TIMER_INTR_ARM,
	IN(R0, E_SR), SKIPNNEG(R0), BR(9),
	ANDI(R0, 1), SKIPNZ(R0), BR(9),
	IN(R1, E_CR), ANDI(R1, E_CR_OCIEN), SKIPNZ(R1), BR(9),
	OUT(R0, E_SR),
	ENDI(1),
	TIMER_INTR_UNCLAIMED
};

static udi_ubit32_t
divisor(udi_ubit32_t least)
{
	return least;
}

static void
set_gpt(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode)
{
	udi_boolean_t once = mode == TIMER_GIO_ONCE;

	run->first = 0;
	run->last = once ? run->ticks : run->ticks - 1;
	run->word[TIMER_S_CONTROL] = hw->control | (once ? G_CR_FRR : 0);
	run->word[TIMER_S_LOAD] = run->last;
	run->word[G_WORD_PR] = run->divisor - 1;
}

static void
set_epit(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode)
{
	udi_boolean_t once = mode == TIMER_GIO_ONCE;

	run->first = once ? 0xFFFFFFFFUL : run->ticks - 1;
	run->last = once ? 0xFFFFFFFFUL - run->ticks : 0;
	run->word[TIMER_S_CONTROL] = hw->control | E_CR_OCIEN | E_CR_PRE(run->divisor) |
		(once ? 0 : E_CR_RLD);
	run->word[TIMER_S_LOAD] = run->first;
	run->word[TIMER_S_EXTRA] = run->last;
}

/* crystal is the rate of SOURCE_CRYSTAL, 0 if the GPT does not have it. It
 * serves if the platform does not tell the rate of the CCM's clock. */
static const struct {
	const char	*compatible;
	udi_boolean_t	epit;
	udi_ubit32_t	crystal;
	udi_ubit32_t	crystal_control;
} models[] = {
	{ "fsl,imx25-gpt", FALSE, 0, 0 },
	{ "fsl,imx31-gpt", FALSE, 0, 0 },
	{ "fsl,imx6q-gpt", FALSE, 3000000UL, 0 },
	{ "fsl,imx6ul-gpt", FALSE, 0, 0 },
	{ "fsl,imx7d-gpt", FALSE, 24000000UL, G_CR_24MEN },
	{ "fsl,imx25-epit", TRUE, 0, 0 },
	{ "fsl,imx31-epit", TRUE, 0, 0 },
	{ "fsl,imx6q-epit", TRUE, 0, 0 },
	{ "fsl,imx6ul-epit", TRUE, 0, 0 }
};

udi_boolean_t
timer_find(const char *compatible, udi_ubit32_t clock, timer_hw_t *hw)
{
	udi_ubit8_t i;

	for (i = 0; udi_strcmp(compatible, models[i].compatible) != 0; )
		if (++i == sizeof models / sizeof models[0])
			return FALSE;
	hw->timers = 1;
	hw->clock = clock;
	hw->divisor = divisor;
	hw->divisor_max = DIVISOR_MAX;
	if (models[i].epit) {
		hw->what = "udi_imx_timer (EPIT)";
		hw->regs = epit_regs;
		hw->n_regs = sizeof epit_regs / sizeof epit_regs[0];
		hw->intr = epit_intr;
		hw->n_intr = sizeof epit_intr / sizeof epit_intr[0];
		hw->size = E_SIZE;
		hw->control = E_CR_ENMOD | E_CR_WAITEN | E_CR_SOURCE(SOURCE_CCM);
		hw->set = set_epit;
	} else {
		hw->what = "udi_imx_timer (GPT)";
		hw->regs = gpt_regs;
		hw->n_regs = sizeof gpt_regs / sizeof gpt_regs[0];
		hw->intr = gpt_intr;
		hw->n_intr = sizeof gpt_intr / sizeof gpt_intr[0];
		hw->size = G_SIZE;
		hw->control = G_CR_ENMOD | G_CR_WAITEN | G_CR_SOURCE(SOURCE_CCM);
		if (clock == 0) {
			hw->clock = models[i].crystal;
			hw->control = G_CR_ENMOD | G_CR_WAITEN |
				G_CR_SOURCE(SOURCE_CRYSTAL) | models[i].crystal_control;
		}
		hw->set = set_gpt;
	}
	return hw->clock != 0;
}
