/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef SIFIVE_TEST_H
#define SIFIVE_TEST_H
#include "boards/sifive_u.h"
#include "boards/sifive_e.h"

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
#endif
