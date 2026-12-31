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

#define FINE	.max_step_us = 50	/* for the checks of times */
#define TIMER(case_, board_, device, how, ...) \
	{ .name = case_, .board = &board_, .devices = QT_DEVICES(&device), .run = timer_run##how, __VA_ARGS__ }
#define WATCHDOG(case_, board_, device, how, ...) \
	{ .name = case_, .board = &board_, .devices = QT_DEVICES(&device), .run = wdt_##how, __VA_ARGS__ }

/* The system timers need the counter. Secure firmware starts it, unless the
 * driver of the counter is to do so. */
static void counting(void)
{
	mps2_nonsecure();
	qt_write(AN547_COUNTER, 4, QT_LITTLE, 1);
}
static const struct qt_board mps3_an547_counting = {
	.name = "mps3-an547", .qemu = "arm", .machine = "mps3-an547",
	.intercept = { .path = "/machine/iotkit/cluster0/armv7m0" },
	.setup = counting,
};

#define REFUSES .guest_errors = "the test asks for a clock that the board does not have"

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

	{ .name = "an385-timers", .board = &mps2_an385, .devices = QT_DEVICES(&an385_timer0, &an385_timer1), .run = timer_run, FINE },
	TIMER("an385-dualtimer", mps2_an385, an385_dualtimer, , FINE),
	TIMER("an505-timer0", mps2_an505, an505_timer0, , FINE),
	TIMER("an505-dualtimer", mps2_an505, an505_dualtimer, , FINE),
	{ .name = "an547-timers", .board = &mps3_an547_counting, .devices = QT_DEVICES(&an547_timer0, &an547_timer2),
	  .run = timer_run, FINE },
	TIMER("timer-long", mps2_an385, an385_timer0, _long, .max_step_us = 100000),
	TIMER("dualtimer-long", mps2_an385, an385_dualtimer, _long, .max_step_us = 10000000),
	TIMER("ssetimer-long", mps3_an547_counting, an547_timer0, _long, .max_step_us = 100000),
	TIMER("timer-shared", mps2_an385, shared_timer, _shared, FINE),
	TIMER("dualtimer-shared", mps2_an385, shared_dualtimer, _shared, FINE),
	TIMER("ssetimer-shared", mps3_an547_counting, shared_ssetimer, _shared, FINE),
	TIMER("timer-gone", mps2_an385, fickle_timer, _gone, 0),
	TIMER("dualtimer-gone", mps2_an385, fickle_dualtimer, _gone, 0),
	TIMER("ssetimer-gone", mps3_an547_counting, fickle_ssetimer, _gone, 0),
	{ .name = "counter", .board = &mps3_an547, .devices = QT_DEVICES(&an547_timer0, &an547_counter), .run = counter_run, FINE },

	WATCHDOG("an385-watchdog", mps2_an385, an385_watchdog, run, .max_step_us = 1000),
	WATCHDOG("an505-watchdog", mps2_an505, an505_watchdog, run, .max_step_us = 1000),
	WATCHDOG("lm3s-watchdog", lm3s6965evb, lm3s_watchdog, run, .max_step_us = 1000),
	WATCHDOG("an385-watchdog-reset", mps2_an385, an385_watchdog, reset, .max_step_us = 1000),
	WATCHDOG("lm3s-watchdog-reset", lm3s6965evb, lm3s_watchdog, reset, .max_step_us = 1000),
	WATCHDOG("watchdog-errors", mps2_an385, fickle_watchdog, errors, .max_step_us = 1000),
	WATCHDOG("lm3s-watchdog-timer", lm3s6965evb, lm3s_watchdog, locked_timer, .max_step_us = 1000),

	{ .name = "an385-fpga", .board = &mps2_an385, .devices = QT_DEVICES(&an385_fpga[0], &an385_fpga[1]), .run = fpga_run, REFUSES },
	{ .name = "an505-fpga", .board = &mps2_an505, .devices = QT_DEVICES(&an505_fpga[0], &an505_fpga[1]), .run = fpga_run, REFUSES },
	{ .name = "an547-fpga", .board = &mps3_an547, .devices = QT_DEVICES(&an547_fpga[0], &an547_fpga[1]), .run = fpga_run, REFUSES },
	{ .name = "fpga-clockless", .board = &mps2_an385, .devices = QT_DEVICES(&fpga_clockless), .run = fpga_run_clockless },
	{0}
};
