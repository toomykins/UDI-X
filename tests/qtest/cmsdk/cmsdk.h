/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef CMSDK_TEST_H
#define CMSDK_TEST_H
#include "boards/mps2.h"
#include "boards/lm3s6965evb.h"

/* The first device of the case, and one of its registers. */
#define DEVICE		(qt_case->devices[0])
#define REG(offset)	((uint32_t)qt_read(DEVICE->regs[0].base + (offset), 4, QT_LITTLE))
#define POKE(offset, value)	qt_write(DEVICE->regs[0].base + (offset), 4, QT_LITTLE, value)

/* uart.c */
void uart_run(void), uart_polled(void), uart_choice(void);
extern const struct qt_device an385_uart0, an385_uart3, an511_uart3, an505_uart0, an505_uart2, an547_uart5;
extern const struct qt_device uart_bare, uart_slow, uart_clockless, uart_other, uart_cut;
#endif
