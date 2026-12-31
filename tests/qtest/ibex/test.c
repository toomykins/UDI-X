/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The cases for QEMU's opentitan and shakti_c machines. Each kind of device has
 * a file of its own. */
#include "ibex.h"

#define UART(name_, board_, function, ...) { .name = name_, .board = &board_, .links = { "line" }, .run = function, \
	.args = QT_LIST("-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"), \
	.devices = QT_DEVICES(__VA_ARGS__) }

#define TIMER(name_, function, ...) { .name = name_, .board = &opentitan, .run = function, \
	.intercept = { "/machine/soc/timer", "sysbus-irq" }, .devices = QT_DEVICES(__VA_ARGS__) }
#define TIMER_1MHZ(name_, function, ...) { .name = name_, .board = &opentitan, .run = function, \
	.intercept = { "/machine/soc/timer", "sysbus-irq" }, .devices = QT_DEVICES(__VA_ARGS__), \
	.args = QT_LIST("-global", "ibex-timer.timebase-freq=1000000") }

/* The controller, with a flash chip of 1 MiB on its bus. */
#define FLASH	"-drive", "if=none,id=image,format=raw,file={dir}/flash.img", "-device", "m25p80,id=flash,drive=image,bus=ssi"
#define SPI(name_, function, ...) { .name = name_, .board = &opentitan, .run = function, .prepare = spi_image, \
	.args = QT_LIST(FLASH), .devices = QT_DEVICES(__VA_ARGS__) }

const struct qt_case qt_cases[] = {
	UART("uart", opentitan, uart_opentitan, &opentitan_uart),
	UART("uart-errors", opentitan, uart_errors, &opentitan_uart),
	UART("uart-polled", opentitan, uart_polled, &uart_bare),
	UART("uart-choice", opentitan, uart_choice, &uart_clockless, &uart_slow, &uart_cut, &opentitan_uart),
	UART("shakti", shakti_c, uart_shakti, &shakti_uart),
	UART("shakti-wired", shakti_c, uart_shakti, &shakti_wired),
	TIMER("timer", timer_run, &opentitan_timer),
	TIMER_1MHZ("timer-1mhz", timer_run, &timer_fast),
	TIMER_1MHZ("timer-errors", timer_errors, &timer_fast),
	{ .name = "timer-wrap", .board = &opentitan, .intercept = { "/machine/soc/timer", "sysbus-irq" }, .run = timer_wrap,
	  .devices = QT_DEVICES(&opentitan_timer), .max_step_us = 1000000000 },
	TIMER("timer-choice", timer_choice, &timer_short, &timer_deaf, &timer_slow, &opentitan_timer),
	SPI("spi", spi_flash_chip, &spi_model),
	SPI("spi-hardware", spi_flash_chip, &spi_hardware),
	SPI("spi-refused", spi_refused, &spi_model),
	SPI("spi-errors", spi_errors, &spi_model),
	SPI("spi-hardware-errors", spi_errors, &spi_hardware),
	SPI("spi-unbind", spi_unbind, &spi_model),
	SPI("spi-choice", spi_choice, &spi_probed),
	SPI("spi-both", spi_both, &opentitan_spi0, &opentitan_spi1),
	{0}
};
