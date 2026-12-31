/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The cases for SiFive's devices. Each device has a file of its own. */
#include "sifive.h"

#define SERIAL0	"-chardev", "socket,id=line,fd={link:line}", "-serial", "chardev:line"
#define SERIAL1	"-chardev", "socket,id=line,fd={link:line}", "-serial", "null", "-serial", "chardev:line"

/* The levels of the GPIO pins. QEMU gives the controller's lines to the SoC. */
#define PINS	{ "/machine/soc", "unnamed-gpio-out" }

/* The lines of one SPI controller: its interrupt and its chip select. */
#define CARD	"-drive", "if=sd,format=raw,file={dir}/card.img"
#define FLASH	"-drive", "if=mtd,format=raw,file={dir}/flash.img"
#define ALONE(function, device) { .name = "spi-" #function, .board = &sifive_u, .devices = QT_DEVICES(device), \
	.intercept = { "/machine/soc/spi0", "sysbus-irq" }, .prepare = spi_flash_image, .run = spi_##function, \
	.args = QT_LIST(FLASH) }

/* The model gives the PWM's outputs to its interrupt lines. */
#define PWM(case_, n, function, ...) { .name = case_, .board = &sifive_u, .run = function, \
	.devices = QT_DEVICES(__VA_ARGS__), .intercept = { "/machine/soc/pwm" #n, "sysbus-irq" } }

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
	{ .name = "u-sdcard", .board = &sifive_u, .devices = QT_DEVICES(&fu540_qspi2), .prepare = spi_card_image,
	  .args = QT_LIST(CARD), .run = spi_card },
	{ .name = "u-flash", .board = &sifive_u, .devices = QT_DEVICES(&fu540_qspi0), .prepare = spi_flash_image,
	  .args = QT_LIST(FLASH), .run = spi_flash_chip },
	ALONE(refused, &spi_flash), ALONE(errors, &spi_flash), ALONE(probe, &spi_probed), ALONE(unbind, &spi_flash),
	PWM("u-pwm0", 0, pwm_run, &fu540_pwm0), PWM("u-pwm1", 1, pwm_run, &fu540_pwm1),
	PWM("pwm-errors", 0, pwm_errors, &fu540_pwm0),
	PWM("pwm-choice", 0, pwm_choice, &pwm_cut, &pwm_slow, &pwm_fast, &fu540_pwm0),
	{ .name = "u-pdma", .board = &sifive_u, .devices = QT_DEVICES(&pdma_u), .run = pdma_copy },
	{ .name = "m-pdma", .board = &microchip_icicle_kit, .devices = QT_DEVICES(&pdma_icicle), .run = pdma_copy },
	{ .name = "pdma-errors", .board = &sifive_u, .devices = QT_DEVICES(&pdma_u), .run = pdma_errors,
	  .max_step_us = 10000 },
	{ .name = "pdma-choice", .board = &sifive_u, .run = pdma_choice,
	  .devices = QT_DEVICES(&pdma_cut, &pdma_deaf, &pdma_blind, &pdma_u) },
	{ .name = "e-aon", .board = &sifive_e, .devices = QT_DEVICES(&fe310_aon), .run = wdt_run, .max_step_us = 10000 },
	{ .name = "aon-reset", .board = &sifive_e, .devices = QT_DEVICES(&aon_fast), .run = wdt_reset },
	{ .name = "aon-errors", .board = &sifive_e, .devices = QT_DEVICES(&fe310_aon), .run = wdt_errors },
	{ .name = "aon-suspend", .board = &sifive_e, .devices = QT_DEVICES(&fe310_aon), .run = wdt_suspend,
	  .max_step_us = 10000 },
	{ .name = "aon-choice", .board = &sifive_e, .run = wdt_choice, .devices = QT_DEVICES(&aon_cut, &aon_slow, &fe310_aon) },
	{ .name = "u-otp", .board = &sifive_u, .devices = QT_DEVICES(&fu540_otp), .prepare = otp_prepare, .run = otp_run,
	  .args = QT_LIST("-machine", "serial=3736126625", "-drive", "if=pflash,format=raw,file={dir}/otp.img") },
	{ .name = "otp-blank", .board = &sifive_u, .devices = QT_DEVICES(&fu540_otp), .run = otp_blank },
	{ .name = "otp-errors", .board = &sifive_u, .devices = QT_DEVICES(&fu540_otp), .run = otp_errors },
	{ .name = "otp-choice", .board = &sifive_u, .devices = QT_DEVICES(&otp_cut), .run = otp_choice },
	/* Writes appear in the log for guest errors. The cases look for real ones. */
#define TRACED	.args = QT_LIST("-trace", "memory_region_ops_write"), .guest_errors = "they are the trace of writes"
	{ .name = "u-prci", .board = &sifive_u, .devices = QT_DEVICES(&fu540_prci), .run = prci_u, TRACED },
	{ .name = "e-prci", .board = &sifive_e, .devices = QT_DEVICES(&fe310_prci), .run = prci_e, TRACED },
	{ .name = "prci-choice", .board = &sifive_u, .devices = QT_DEVICES(&prci_cut, &prci_slow), .run = prci_choice },
	{0}
};
