/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The SPI SD card slots of an Arm and a RISC-V board, for tests/qtest/spi-sd
 * and spi-sd-slot. */
#ifndef SPISD_BOARDS_H
#define SPISD_BOARDS_H
#include "boards/lm3s6965evb.h"
#include "boards/sifive_u.h"

#define MHZ	1000000u

/* Of the PL022, from ARM DDI 0194H */
#define DR	0x08			/* one byte from the card for each read */
#define SR	0x0c

/* The PL022 of lm3s6965evb with only the card, whose select is pin D0. */
#define SSI0(...) { \
	.name = "ssi0", .compatible = { "arm,pl022", "arm,primecell" }, \
	.regs = { { .base = LM3S_SSI0, .size = 0x1000 }, \
		  { .base = LM3S_GPIO_D + LM3S_GPIO_PIN(0), .size = 4, .widths = 4 } }, \
	.irqs = { QT_LINE(7) }, \
	.attrs = { QT_STRING("spi_cs0_compatible", "mmc-spi-slot"), QT_U32("spi_cs0_on", 0), \
		   QT_U32("spi_cs0_off", 1), __VA_ARGS__ } }

static const struct qt_device lm3s_card = SSI0(QT_U32("plat_clock_frequency", 50 * MHZ),
					       QT_U32("spi_cs0_max_hz", 12 * MHZ + MHZ / 2));

/* The chip select, from the pin or from what the SiFive controller is told:
 * 2 holds it. After a transfer without a hold it goes by itself. */
#define SIFIVE_CSMODE	0x18
#define SIFIVE_TXDATA	0x48
static bool selected(void)
{
	if (qt_case->board == &sifive_u)
		return qt_read(FU540_QSPI2 + SIFIVE_CSMODE, 4, QT_LITTLE) == 2;
	return !qt_read(LM3S_GPIO_D + LM3S_GPIO_PIN(0), 4, QT_LITTLE);
}

/* The next bytes from the card. The driver gets these instead of the real
 * ones, which the controller reads all the same. lm3s6965evb only. */
#define CARD_SAYS(value, count)		qt_inject("ssi0", 0, DR, value, count)
#define THEN_SAYS(value, count)		qt_inject_also("ssi0", 0, DR, value, count)
#endif
