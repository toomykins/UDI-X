/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef IBEX_TEST_H
#define IBEX_TEST_H
#include "boards/opentitan.h"
#include "boards/shakti_c.h"

/* The first device of the case, and one of its registers. */
#define DEVICE		(qt_case->devices[0])
#define REG(offset)	((uint32_t)qt_read(DEVICE->regs[0].base + (offset), 4, QT_LITTLE))
#define POKE(offset, value)	qt_write(DEVICE->regs[0].base + (offset), 4, QT_LITTLE, value)

/* uart.c */
void uart_opentitan(void), uart_shakti(void), uart_errors(void), uart_polled(void), uart_choice(void);
extern const struct qt_device uart_bare, uart_clockless, uart_slow, uart_cut, shakti_wired;

/* timer.c */
void timer_run(void), timer_errors(void), timer_wrap(void), timer_choice(void);
extern const struct qt_device timer_fast, timer_short, timer_deaf, timer_slow;

/* spi.c */
void spi_image(void);
void spi_flash_chip(void), spi_refused(void), spi_errors(void), spi_unbind(void), spi_choice(void), spi_both(void);
extern const struct qt_device spi_model, spi_hardware;
extern struct qt_device spi_probed;
#endif
