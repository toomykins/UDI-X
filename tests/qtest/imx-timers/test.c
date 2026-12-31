/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* udi_imx_timer on the GPTs of the i.MX25, i.MX31, i.MX6Q, i.MX6UL and i.MX7D
 * and the EPITs of the first four. The checks are in checks/timer.h. */
#include <udi.h>
#include "checks/timer.h"

/* What the clock tree of each model gives the timers after a reset, Hz */
#define MX25_CLOCK	33249280
#define MX31_CLOCK	38999040
#define MX6_CLOCK	66000000
#define MX6UL_CLOCK	49500000
#define MX6_CRYSTAL	3000000		/* 24 MHz, divided by 8 */
#define MX7_CRYSTAL	24000000

/* GPT */
#define G_CR	0x00
#define G_PR	0x04
#define G_SR	0x08
#define G_IR	0x0c
#define G_OCR1	0x10
#define G_CNT	0x24
/* EPIT */
#define E_CR	0x00
#define E_SR	0x04
#define E_LR	0x08
#define E_CMP	0x0c
#define E_CNT	0x10

static uint32_t reg(uint64_t address) { return (uint32_t)qt_read(address, 4, QT_LITTLE); }

/* source: CR's CLKSRC. The model does not keep the i.MX7's bit 10. */
static bool gpt_is(uint64_t base, unsigned source, unsigned mode, uint32_t ticks, unsigned divisor)
{
	bool once = mode == TIMER_GIO_ONCE;

	if (!ticks)
		return !(reg(base + G_CR) & 1) && !reg(base + G_IR);
	return reg(base + G_CR) == (source << 6 | 0x0b | (once ? 0x200 : 0)) && reg(base + G_IR) == 1 &&
	       reg(base + G_PR) == divisor - 1 && reg(base + G_OCR1) == ticks - !once;
}
static bool gpt_ccm(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	return gpt_is(base, 2, mode, ticks, divisor);
}
static bool gpt_crystal(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	return gpt_is(base, 5, mode, ticks, divisor);
}
static uint32_t gpt_counter(uint32_t ticks, uint32_t after) { (void)ticks; return after - 1; }

static bool epit_is(uint64_t base, unsigned mode, uint32_t ticks, unsigned divisor)
{
	bool once = mode == TIMER_GIO_ONCE;

	if (!ticks)
		return !(reg(base + E_CR) & 5);
	return reg(base + E_CR) == (0x02080007 | (divisor - 1) << 4 | (once ? 0 : 8)) &&
	       reg(base + E_LR) == (once ? 0xffffffff : ticks - 1) && reg(base + E_CMP) == (once ? 0xffffffff - ticks : 0);
}
static uint32_t epit_counter(uint32_t ticks, uint32_t after) { return ticks - after; }

/* The same bit in both */
static void restart(uint64_t base) { qt_write(base, 4, QT_LITTLE, reg(base) | 1); }

#define GPT(rate, is) { .driver = "imx_timer", .timers = 1, .hz = rate, .any_divisor = 4096, .short_by = 1, \
	.status = G_SR, .load = G_OCR1, .count = G_CNT, .is_set = is, .counter = gpt_counter, .restart = restart }
#define EPIT(rate) { .driver = "imx_timer", .timers = 1, .hz = rate, .any_divisor = 4096, .short_by = 1, \
	.status = E_SR, .load = E_LR, .count = E_CNT, .is_set = epit_is, .counter = epit_counter, .restart = restart }

/* ---- boards -------------------------------------------------------------------- */

#define BOARD(id, machine_, controller)							\
	static const struct qt_board id = {						\
		.name = machine_, .qemu = "arm", .machine = machine_,			\
		.intercept = { .path = "/machine/soc/" controller } }
BOARD(imx25, "imx25-pdk", "avic");
BOARD(kzm, "kzm", "avic");
BOARD(sabrelite, "sabrelite", "a9mpcore/gic");
BOARD(mcimx6ul, "mcimx6ul-evk", "a7mpcore/gic");
BOARD(mcimx7d, "mcimx7d-sabre", "a7mpcore/gic");

#define NODE(id, address, irq, ...)							\
	.name = id, .compatible = { __VA_ARGS__ },					\
	.regs = { { .base = address, .size = 0x4000, .widths = 4 } }, .irqs = { irq }
#define CLOCK(rate)	.attrs = { QT_U32("plat_clock_frequency", rate) }

#define MX25_GPT(n, a, i)	{ NODE(n, a, QT_LINE(i), "fsl,imx25-gpt", "fsl,imx31-gpt"), CLOCK(MX25_CLOCK) }
static const struct qt_device mx25_gpt[] = {
	MX25_GPT("gpt1", 0x53f90000, 54), MX25_GPT("gpt2", 0x53f8c000, 53),
	MX25_GPT("gpt3", 0x53f88000, 29), MX25_GPT("gpt4", 0x53f84000, 1),
};
static const struct qt_device mx25_epit[] = {
	{ NODE("epit1", 0x53f94000, QT_LINE(28), "fsl,imx25-epit"), CLOCK(MX25_CLOCK) },
	{ NODE("epit2", 0x53f98000, QT_LINE(27), "fsl,imx25-epit"), CLOCK(MX25_CLOCK) },
};
static const struct qt_device mx31_gpt = { NODE("gpt", 0x53f90000, QT_LINE(29), "fsl,imx31-gpt"), CLOCK(MX31_CLOCK) };
static const struct qt_device mx31_epit[] = {
	{ NODE("epit1", 0x53f94000, QT_LINE(28), "fsl,imx31-epit"), CLOCK(MX31_CLOCK) },
	{ NODE("epit2", 0x53f98000, QT_LINE(27), "fsl,imx31-epit"), CLOCK(MX31_CLOCK) },
};
static const struct qt_device mx6_gpt = { NODE("gpt", 0x02098000, QT_LINE(55), "fsl,imx6q-gpt", "fsl,imx31-gpt"), CLOCK(MX6_CLOCK) };
static const struct qt_device mx6_crystal = { NODE("gpt", 0x02098000, QT_LINE(55), "fsl,imx6q-gpt", "fsl,imx31-gpt") };
static const struct qt_device mx6_epit[] = {
	{ NODE("epit1", 0x020d0000, QT_LINE(56), "fsl,imx6q-epit"), CLOCK(MX6_CLOCK) },
	{ NODE("epit2", 0x020d4000, QT_LINE(57), "fsl,imx6q-epit"), CLOCK(MX6_CLOCK) },
};
static const struct qt_device mx6ul_gpt[] = {
	{ NODE("gpt1", 0x02098000, QT_LINE(55), "fsl,imx6ul-gpt", "fsl,imx6sx-gpt"), CLOCK(MX6UL_CLOCK) },
	{ NODE("gpt2", 0x020e8000, QT_LINE(109), "fsl,imx6ul-gpt", "fsl,imx6sx-gpt"), CLOCK(MX6UL_CLOCK) },
};
static const struct qt_device mx6ul_epit[] = {
	{ NODE("epit1", 0x020d0000, QT_LINE(56), "fsl,imx6ul-epit"), CLOCK(MX6UL_CLOCK) },
	{ NODE("epit2", 0x020d4000, QT_LINE(57), "fsl,imx6ul-epit"), CLOCK(MX6UL_CLOCK) },
};
#define MX7_GPT(n, a, i)	{ NODE(n, a, QT_LINE(i), "fsl,imx7d-gpt", "fsl,imx6dl-gpt") }
static const struct qt_device mx7_gpt[] = {
	MX7_GPT("gpt1", 0x302d0000, 55), MX7_GPT("gpt2", 0x302e0000, 54),
	MX7_GPT("gpt3", 0x302f0000, 53), MX7_GPT("gpt4", 0x30300000, 52),
};

/* ---- cases ----------------------------------------------------------------------- */

static const struct timer_hw mx25_gpt_hw = GPT(MX25_CLOCK, gpt_ccm), mx25_epit_hw = EPIT(MX25_CLOCK),
	mx31_gpt_hw = GPT(MX31_CLOCK, gpt_ccm), mx31_epit_hw = EPIT(MX31_CLOCK),
	mx6_gpt_hw = GPT(MX6_CLOCK, gpt_ccm), mx6_epit_hw = EPIT(MX6_CLOCK),
	mx6_crystal_hw = GPT(MX6_CRYSTAL, gpt_crystal),
	mx6ul_gpt_hw = GPT(MX6UL_CLOCK, gpt_ccm), mx6ul_epit_hw = EPIT(MX6UL_CLOCK),
	mx7_gpt_hw = GPT(MX7_CRYSTAL, gpt_crystal);

#define RUN(name, hw, units) static void name(void) { timer_hw = &hw; timer_all(units); }
RUN(run_mx25_gpt, mx25_gpt_hw, 4)
RUN(run_mx25_epit, mx25_epit_hw, 2)
RUN(run_mx31_gpt, mx31_gpt_hw, 1)
RUN(run_mx31_epit, mx31_epit_hw, 2)
RUN(run_mx6_gpt, mx6_gpt_hw, 1)
RUN(run_mx6_epit, mx6_epit_hw, 2)
RUN(run_mx6_crystal, mx6_crystal_hw, 1)
RUN(run_mx6ul_gpt, mx6ul_gpt_hw, 2)
RUN(run_mx6ul_epit, mx6ul_epit_hw, 2)
RUN(run_mx7_gpt, mx7_gpt_hw, 4)

#define LONG(name, hw) static void name(void) { timer_hw = &hw; if (timer_bound(1)) timer_long(0, 0); }
LONG(run_gpt_long, mx31_gpt_hw)
LONG(run_epit_long, mx6_epit_hw)
LONG(run_crystal_long, mx7_gpt_hw)

/* A GPT and an EPIT, which are different devices of one driver */
static void run_together(void)
{
	timer_hw = &mx6_gpt_hw;
	if (timer_bound(2))
		timer_together(0, 0, 1, 0);
}

static struct qt_device fickle_gpt = { NODE("gpt", 0x02098000, QT_LINE(55), "fsl,imx6q-gpt", "fsl,imx31-gpt"), CLOCK(MX6_CLOCK) };
static void run_gpt_gone(void)
{
	timer_hw = &mx6_gpt_hw;
	timer_gone(&fickle_gpt, "fsl,imx21-gpt");
	qt_inject("gpt", 0, G_CR, 0x8000, ~0u);
	qt_check(timer_absent(), "not bound: the reset has no end");
	qt_inject("gpt", 0, G_CR, 0, 0);
	/* Without a rate only the crystal is left, and this chip's has none here. */
	fickle_gpt.attrs[0].name = "clock";
	fickle_gpt.compatible[0] = "fsl,imx6ul-gpt";
	qt_check(timer_absent(), "not bound: no clock");
}

static struct qt_device fickle_epit = { NODE("epit1", 0x020d0000, QT_LINE(56), "fsl,imx6q-epit"), CLOCK(MX6_CLOCK) };
static void run_epit_gone(void)
{
	timer_hw = &mx6_epit_hw;
	timer_gone(&fickle_epit, "fsl,vf610-pit");
	qt_inject("epit1", 0, E_CR, 0x10000, ~0u);
	qt_check(timer_absent(), "not bound: the reset has no end");
	qt_inject("epit1", 0, E_CR, 0, 0);
	fickle_epit.attrs[0].name = "clock";
	qt_check(timer_absent(), "not bound: no clock");
}

/* QEMU's i.MX7 does not have the clock that the CCM makes for the GPT. */
static const struct qt_device mx7_ccm = {
	NODE("gpt1", 0x302d0000, QT_LINE(55), "fsl,imx7d-gpt", "fsl,imx6dl-gpt"), CLOCK(24000000)
};
static void run_dead_clock(void)
{
	qt_check(!qt_bound("imx_timer") && !mk_gio_units(), "a timer without a clock is refused");
	qt_check(!(reg(0x302d0000) & 1), "and off");
}

static bool gpt_line(void) { return timer_or_foreign(qt_line_level(55)); }
static bool epit_line(void) { return timer_or_foreign(qt_line_level(56)); }
static const struct qt_device shared_gpt = { NODE("gpt", 0x02098000, QT_ASSERTED(gpt_line), "fsl,imx6q-gpt", "fsl,imx31-gpt"), CLOCK(MX6_CLOCK) };
static const struct qt_device shared_epit = {
	NODE("epit1", 0x020d0000, QT_ASSERTED(epit_line), "fsl,imx6q-epit"), CLOCK(MX6_CLOCK)
};
static void run_shared_gpt(void) { timer_hw = &mx6_gpt_hw; timer_shared(); }
static void run_shared_epit(void) { timer_hw = &mx6_epit_hw; timer_shared(); }

#define CASE(name_, board_, run_, step, ...) { .name = name_, .board = &board_, .devices = QT_DEVICES(__VA_ARGS__), \
	.run = run_, .max_step_us = step }
#define DAY_STEP	100000000

const struct qt_case qt_cases[] = {
	CASE("imx25-gpt", imx25, run_mx25_gpt, 50, &mx25_gpt[0], &mx25_gpt[1], &mx25_gpt[2], &mx25_gpt[3]),
	CASE("imx25-epit", imx25, run_mx25_epit, 50, &mx25_epit[0], &mx25_epit[1]),
	CASE("imx31-gpt", kzm, run_mx31_gpt, 50, &mx31_gpt),
	CASE("imx31-epit", kzm, run_mx31_epit, 50, &mx31_epit[0], &mx31_epit[1]),
	CASE("imx6-gpt", sabrelite, run_mx6_gpt, 50, &mx6_gpt),
	CASE("imx6-gpt-crystal", sabrelite, run_mx6_crystal, 50, &mx6_crystal),
	CASE("imx6-epit", sabrelite, run_mx6_epit, 50, &mx6_epit[0], &mx6_epit[1]),
	CASE("imx6ul-gpt", mcimx6ul, run_mx6ul_gpt, 50, &mx6ul_gpt[0], &mx6ul_gpt[1]),
	CASE("imx6ul-epit", mcimx6ul, run_mx6ul_epit, 50, &mx6ul_epit[0], &mx6ul_epit[1]),
	CASE("imx7-gpt", mcimx7d, run_mx7_gpt, 50, &mx7_gpt[0], &mx7_gpt[1], &mx7_gpt[2], &mx7_gpt[3]),
	CASE("gpt-long", kzm, run_gpt_long, DAY_STEP, &mx31_gpt),
	CASE("epit-long", sabrelite, run_epit_long, DAY_STEP, &mx6_epit[0]),
	CASE("crystal-long", mcimx7d, run_crystal_long, DAY_STEP, &mx7_gpt[0]),
	CASE("together", sabrelite, run_together, 50, &mx6_gpt, &mx6_epit[0]),
	CASE("gpt-shared", sabrelite, run_shared_gpt, 50, &shared_gpt),
	CASE("epit-shared", sabrelite, run_shared_epit, 50, &shared_epit),
	CASE("gpt-gone", sabrelite, run_gpt_gone, 0, &fickle_gpt),
	CASE("epit-gone", sabrelite, run_epit_gone, 0, &fickle_epit),
	{ .name = "dead-clock", .board = &mcimx7d, .devices = QT_DEVICES(&mx7_ccm), .run = run_dead_clock,
	  .guest_errors = "the model of the i.MX7's CCM lacks the clock on purpose" },
	{0}
};
