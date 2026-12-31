/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The cases for the nRF51's devices. Each device has a file of its own. */
#include "nrf51.h"

/* The levels of the GPIO pins. QEMU gives the port's lines to the SoC. */
#define PINS	{ "/machine/nrf51", "unnamed-gpio-out" }

#define FLASH	"-device", "loader,file={dir}/flash.bin,addr=0,force-raw=on"
#define LINE	"-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"

const struct qt_case qt_cases[] = {
	{ .name = "gpio", .board = &microbit, .devices = QT_DEVICES(&microbit_gpio), .intercept = PINS, .run = gpio_pins },
	{ .name = "gpio-inputs", .board = &microbit, .devices = QT_DEVICES(&microbit_gpio), .run = gpio_inputs },
	{ .name = "gpio-inflight", .board = &microbit, .intercept = PINS, .run = gpio_inflight,
	  .devices = QT_DEVICES(&microbit_gpio, &gpio_cut, &gpio_wide, &gpio_small) },
	{ .name = "timer", .board = &microbit, .run = timer_run, .max_step_us = 50,
	  .devices = QT_DEVICES(&microbit_timer[0], &microbit_timer[1], &microbit_timer[2]) },
	{ .name = "timer-long", .board = &microbit, .devices = QT_DEVICES(&microbit_timer[0]), .run = timer_days,
	  .max_step_us = 100000000 },
	{ .name = "timer-together", .board = &microbit, .devices = QT_DEVICES(&microbit_timer[0], &microbit_timer[2]),
	  .run = timer_pair, .max_step_us = 50 },
	{ .name = "timer-shared", .board = &microbit, .devices = QT_DEVICES(&timer_on_shared_line), .run = timer_line,
	  .max_step_us = 50 },
	{ .name = "timer-choice", .board = &microbit, .devices = QT_DEVICES(&timer_fickle), .run = timer_choice },
	{ .name = "rng", .board = &microbit, .devices = QT_DEVICES(&microbit_rng), .run = rng_run,
	  .args = QT_LIST("-seed", "0x1234567") },
	{ .name = "rng-errors", .board = &microbit, .devices = QT_DEVICES(&microbit_rng), .run = rng_errors,
	  .args = QT_LIST("-seed", "0x1234567") },
	{ .name = "rng-queue", .board = &microbit, .devices = QT_DEVICES(&microbit_rng), .run = rng_queue,
	  .args = QT_LIST("-seed", "0x1234567") },
	{ .name = "rng-choice", .board = &microbit, .devices = QT_DEVICES(&rng_cut, &rng_deaf, &microbit_rng),
	  .run = rng_choice },
	{ .name = "twi", .board = &microbit, .devices = QT_DEVICES(&microbit_twi), .run = twi_board },
	{ .name = "twi-bus", .board = &microbit, .devices = QT_DEVICES(&twi_soft), .run = twi_bus },
	{ .name = "twi-errors", .board = &microbit, .devices = QT_DEVICES(&twi_soft), .run = twi_errors },
	{ .name = "twi-choice", .board = &twi_reset_board, .run = twi_choice,
	  .devices = QT_DEVICES(&twi_cut, &twi_one_pin, &twi_same_pin, &twi_no_pin, &twi_firmware) },
	{ .name = "nvm", .board = &microbit, .devices = QT_DEVICES(&microbit_flash), .prepare = nvm_image, .run = nvm_run,
	  .args = QT_LIST(FLASH) },
	{ .name = "nvm-errors", .board = &microbit, .devices = QT_DEVICES(&microbit_flash), .prepare = nvm_image,
	  .run = nvm_errors, .args = QT_LIST(FLASH) },
	{ .name = "nvm-choice", .board = &microbit, .devices = QT_DEVICES(&nvm_bare, &nvm_half, &nvm_short),
	  .run = nvm_choice },
	{ .name = "uart", .board = &microbit, .devices = QT_DEVICES(&microbit_uart), .links = { "line" }, .run = uart_run,
	  .args = QT_LIST(LINE) },
	{ .name = "uart-polled", .board = &microbit, .devices = QT_DEVICES(&uart_deaf), .links = { "line" },
	  .run = uart_polled, .args = QT_LIST(LINE) },
	{ .name = "uart-choice", .board = &microbit, .devices = QT_DEVICES(&uart_fickle), .links = { "line" },
	  .run = uart_choice, .args = QT_LIST(LINE) },
	{ .name = "uart-line", .board = &uart_firmware_board, .devices = QT_DEVICES(&uart_soft), .run = uart_line,
	  .max_step_us = 40 },
	{0}
};
