/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef NRF51_TEST_H
#define NRF51_TEST_H
#include "boards/microbit.h"

/* The first device of the case, and one of its registers. */
#define DEVICE		(qt_case->devices[0])
#define REG(offset)	((uint32_t)qt_read(DEVICE->regs[0].base + (offset), 4, QT_LITTLE))
#define POKE(offset, value)	qt_write(DEVICE->regs[0].base + (offset), 4, QT_LITTLE, value)

/* gpio.c */
void gpio_pins(void), gpio_inputs(void), gpio_inflight(void);
extern const struct qt_device gpio_watched, gpio_cut, gpio_wide, gpio_small;

/* timer.c */
void timer_run(void), timer_days(void), timer_pair(void), timer_choice(void), timer_line(void);
extern struct qt_device timer_fickle;
extern const struct qt_device timer_on_shared_line;

/* rng.c */
void rng_run(void), rng_errors(void), rng_queue(void), rng_choice(void);
extern const struct qt_device rng_cut, rng_deaf, rng_watched;

/* twi.c */
void twi_board(void), twi_bus(void), twi_errors(void), twi_choice(void);
extern const struct qt_device twi_soft, twi_cut, twi_one_pin, twi_same_pin, twi_no_pin, twi_firmware;
extern const struct qt_board twi_reset_board;

/* nvm.c */
void nvm_image(void);
void nvm_run(void), nvm_errors(void), nvm_choice(void);
extern const struct qt_device nvm_watched, nvm_bare, nvm_half, nvm_short;

/* uart.c */
void uart_run(void), uart_polled(void), uart_choice(void), uart_line(void);
extern const struct qt_device uart_deaf, uart_soft;
extern struct qt_device uart_fickle;
extern const struct qt_board uart_firmware_board;
#endif
