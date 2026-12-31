/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The cases for SiFive's devices. Each device has a file of its own. */
#include "sifive.h"

#define SERIAL0	"-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"
#define SERIAL1	"-chardev", "socket,id=line,fd={link:line}", "-serial", "null", "-serial", "chardev:line"

/* The levels of the GPIO pins. QEMU gives the controller's lines to the SoC. */
#define PINS	{ "/machine/soc", "unnamed-gpio-out" }

const struct qt_case qt_cases[] = {
	{ .name = "u-uart0", .board = &sifive_u, .devices = QT_DEVICES(&fu540_uart0), .links = { "line" },
	  .args = QT_LIST(SERIAL0), .run = uart_run },
	{ .name = "u-uart1", .board = &sifive_u, .devices = QT_DEVICES(&fu540_uart1), .links = { "line" },
	  .args = QT_LIST(SERIAL1), .run = uart_run },
	{ .name = "e-uart0", .board = &sifive_e, .devices = QT_DEVICES(&fe310_uart0), .links = { "line" },
	  .args = QT_LIST(SERIAL0), .run = uart_run },
	{ .name = "e-uart1", .board = &sifive_e, .devices = QT_DEVICES(&fe310_uart1), .links = { "line" },
	  .args = QT_LIST(SERIAL1), .run = uart_run },
	{ .name = "uart-polled", .board = &sifive_e, .devices = QT_DEVICES(&uart_bare), .links = { "line" },
	  .args = QT_LIST(SERIAL0), .run = uart_polled },
	{ .name = "uart-choice", .board = &sifive_e, .links = { "line" }, .args = QT_LIST(SERIAL0), .run = uart_choice,
	  .devices = QT_DEVICES(&uart_slow, &uart_clockless, &uart_cut, &fe310_uart0) },
	{ .name = "u-gpio", .board = &sifive_u, .devices = QT_DEVICES(&fu540_gpio), .intercept = PINS, .run = gpio_pins },
	{ .name = "e-gpio", .board = &sifive_e, .devices = QT_DEVICES(&fe310_gpio), .intercept = PINS, .run = gpio_pins },
	{ .name = "u-inputs", .board = &sifive_u, .devices = QT_DEVICES(&fu540_gpio), .run = gpio_inputs },
	{ .name = "e-inputs", .board = &sifive_e, .devices = QT_DEVICES(&fe310_gpio), .run = gpio_inputs },
	{ .name = "gpio-inflight", .board = &sifive_u, .devices = QT_DEVICES(&fu540_gpio, &gpio_cut, &gpio_wide),
	  .intercept = PINS, .run = gpio_inflight },
	{0}
};
