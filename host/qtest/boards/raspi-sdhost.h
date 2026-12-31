/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The SDHOST controller of three Raspberry Pis. QEMU puts the card on the SDHCI
 * controller first. Its GPIO model moves the card here when pins 48 to 53 all
 * have alternate function 0, so .setup does what the firmware does. The
 * interrupt controller has only named inputs, which qtest does not intercept.
 * So the boards intercept the output of this controller. The core clock is that of
 * the boards' device trees and firmware: 250 MHz.
 */
#ifndef QT_RASPI_SDHOST_H
#define QT_RASPI_SDHOST_H
#include <stdio.h>
#include <string.h>
#include "qtest.h"
#include "bcm2835_sdhost_reg.h"

#define BCM2835_PERIPHERALS	0x20000000
#define BCM2836_PERIPHERALS	0x3f000000	/* and of the BCM2837 */
#define GPIO_OFFSET		0x200000
#define SDHOST_OFFSET		0x202000
#define GPIO_ALT0		4u

static uint64_t peripherals(void)
{
	return strcmp(qt_case->board->machine, "raspi0") ? BCM2836_PERIPHERALS : BCM2835_PERIPHERALS;
}

/* Give pins first to last a function. 10 pins share a register. */
static void pins(unsigned first, unsigned last, unsigned function)
{
	unsigned pin, shift;
	uint64_t address;
	uint32_t v;

	for (pin = first; pin <= last; pin++) {
		address = peripherals() + GPIO_OFFSET + pin / 10 * 4;
		shift = pin % 10 * 3;
		v = (uint32_t)qt_read(address, 4, QT_LITTLE) & ~(7u << shift);
		qt_write(address, 4, QT_LITTLE, v | function << shift);
	}
}

static void route_card(void)
{
	if (!qt_fault("wrong-pins"))
		pins(48, 53, GPIO_ALT0);
}

static uint32_t reg(uint32_t offset)
{
	return (uint32_t)qt_read(peripherals() + SDHOST_OFFSET + offset, 4, QT_LITTLE);
}

#define SDHOST(peripherals)	.name = "sdhost", .compatible = { "brcm,bcm2835-sdhost" }, \
				.regs = { { .base = (peripherals) + SDHOST_OFFSET, .size = 0x100, .widths = 4 } }
#define SDHOST_CLOCK(hz)	.attrs = { QT_U32("plat_clock_frequency", hz) }
#define SDHOST_BOARD(m, target)	.name = m, .qemu = target, .machine = m, \
				.intercept = { .path = "/machine/soc/peripherals/sdhost", .output = "sysbus-irq" }

static const struct qt_device bcm2836_sdhost = {
	SDHOST(BCM2836_PERIPHERALS), SDHOST_CLOCK(250000000), .irqs = { QT_LINE(0) },
};
/* No driver of this controller uses DMA, so no RAM is shared. */
static const struct qt_board raspi2b = { SDHOST_BOARD("raspi2b", "arm"), .setup = route_card };

/*
 * The handler of udi_bcm2835_sdhost reads SDHCFG, which the model takes for a
 * bad offset. This checks that the model has complained about nothing else.
 */
#define HCFG_READS	"the interrupt handler reads SDHCFG, which the model does not return"
static void only_hcfg_reads(void)
{
	FILE *f = fopen(qt_path("guest-errors.log"), "r");
	char line[256];
	unsigned other = 0;

	while (f && fgets(line, sizeof line, f)) {
		if (strcmp(line, "bcm2835_sdhost_read: Bad offset 38\n")) {
			other++;
			qt_log("model: %s", line);
		}
	}
	qt_check(f && !other, "the model complains about reads of SDHCFG only");
	if (f)
		fclose(f);
}
#endif
