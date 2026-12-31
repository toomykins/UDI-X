/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef SIFIVE_TEST_H
#define SIFIVE_TEST_H
#include "boards/sifive_u.h"
#include "boards/sifive_e.h"
#include "boards/microchip-icicle-kit.h"

/* The first device of the case, and one of its registers. */
#define DEVICE		(qt_case->devices[0])
#define REG(offset)	((uint32_t)qt_read(DEVICE->regs[0].base + (offset), 4, QT_LITTLE))
#define POKE(offset, value)	qt_write(DEVICE->regs[0].base + (offset), 4, QT_LITTLE, value)

/* uart.c */
void uart_run(void), uart_polled(void), uart_choice(void);
extern const struct qt_device uart_bare, uart_slow, uart_clockless, uart_cut;

/* gpio.c */
void gpio_pins(void), gpio_inputs(void), gpio_inflight(void);
extern const struct qt_device gpio_cut, gpio_wide;

/* spi.c */
void spi_card_image(void), spi_flash_image(void);
void spi_card(void), spi_flash_chip(void), spi_refused(void), spi_errors(void), spi_probe(void), spi_unbind(void);
extern const struct qt_device spi_flash;
extern struct qt_device spi_probed;

/* pwm.c */
void pwm_run(void), pwm_errors(void), pwm_choice(void);
extern const struct qt_device pwm_cut, pwm_slow, pwm_fast;

/* pdma.c */
void pdma_copy(void), pdma_errors(void), pdma_choice(void);
extern const struct qt_device pdma_u, pdma_icicle, pdma_cut, pdma_deaf, pdma_blind;

/* otp.c */
#define OTP_SERIAL	0xdeb0c4a1u
void otp_prepare(void), otp_run(void), otp_blank(void), otp_errors(void), otp_choice(void);
extern const struct qt_device otp_cut;

/* prci.c */
void prci_u(void), prci_e(void), prci_choice(void);
extern const struct qt_device prci_cut, prci_slow;

/* wdt.c */
void wdt_run(void), wdt_reset(void), wdt_errors(void), wdt_suspend(void), wdt_choice(void);
extern const struct qt_device aon_fast, aon_cut, aon_slow;
#endif
