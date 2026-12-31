/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The cases for SiFive's devices. Each device has a file of its own. */
#include "sifive.h"

#define SERIAL0	"-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"
#define SERIAL1	"-chardev", "socket,id=line,fd={link:line}", "-serial", "null", "-serial", "chardev:line"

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
	{0}
};
