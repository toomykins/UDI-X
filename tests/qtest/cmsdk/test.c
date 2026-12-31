/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The cases for Arm's CMSDK and the MPS2 and MPS3 boards. Each kind of device
 * has a file of its own. */
#include "cmsdk.h"

/* The test is at the far end of the UART. NULL keeps the ones before it quiet. */
#define LINE	"-chardev", "socket,id=line,fd={link:line}"
#define NONE	"-serial", "null"
#define HERE	"-serial", "chardev:line"
#define UART(case_, board_, device, ...) { .name = case_, .board = &board_, .devices = QT_DEVICES(&device), \
	.links = { "line" }, .args = QT_LIST(LINE, __VA_ARGS__), .run = uart_run }

const struct qt_case qt_cases[] = {
	UART("an385-uart0", mps2_an385, an385_uart0, HERE),
	UART("an385-uart3", mps2_an385, an385_uart3, NONE, NONE, NONE, HERE),
	UART("an511-uart3", mps2_an511, an511_uart3, NONE, NONE, NONE, HERE),
	UART("an505-uart0", mps2_an505, an505_uart0, HERE),
	UART("an505-uart2", mps2_an505, an505_uart2, NONE, NONE, HERE),
	UART("an547-uart5", mps3_an547, an547_uart5, NONE, NONE, NONE, NONE, NONE, HERE),
	{ .name = "uart-polled", .board = &mps2_an385, .devices = QT_DEVICES(&uart_bare), .links = { "line" },
	  .args = QT_LIST(LINE, HERE), .run = uart_polled },
	{ .name = "uart-choice", .board = &mps2_an385, .links = { "line" }, .args = QT_LIST(LINE, HERE),
	  .run = uart_choice, .devices = QT_DEVICES(&uart_slow, &uart_clockless, &uart_other, &uart_cut, &an385_uart0) },
	{0}
};
