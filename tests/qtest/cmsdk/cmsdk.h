/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef CMSDK_TEST_H
#define CMSDK_TEST_H
#include <string.h>
#include "boards/mps2.h"
#include "boards/lm3s6965evb.h"

/* The first device of the case, and one of its registers. */
#define DEVICE		(qt_case->devices[0])
#define REG(offset)	((uint32_t)qt_read(DEVICE->regs[0].base + (offset), 4, QT_LITTLE))
#define POKE(offset, value)	qt_write(DEVICE->regs[0].base + (offset), 4, QT_LITTLE, value)

/* The board of the case, by its QEMU name. */
#define ON(machine)	(!strcmp(qt_case->board->name, machine))

/* uart.c */
void uart_run(void), uart_polled(void), uart_choice(void);
extern const struct qt_device an385_uart0, an385_uart3, an511_uart3, an505_uart0, an505_uart2, an547_uart5;
extern const struct qt_device uart_bare, uart_slow, uart_clockless, uart_other, uart_cut;

/* timers.c */
void timer_run(void), timer_run_long(void), timer_run_shared(void), timer_run_gone(void);
extern const struct qt_device an385_timer0, an385_timer1, an385_dualtimer, an505_timer0, an505_dualtimer, an547_timer0,
	an547_timer2, shared_timer, shared_dualtimer, shared_ssetimer;
extern struct qt_device fickle_timer, fickle_dualtimer, fickle_ssetimer;

/* counter.c */
void counter_run(void);
extern const struct qt_device an547_counter;

/* wdt.c */
void wdt_run(void), wdt_reset(void), wdt_errors(void), wdt_locked_timer(void);
extern const struct qt_device an385_watchdog, an505_watchdog, lm3s_watchdog;
extern struct qt_device fickle_watchdog;

/* fpga.c */
void fpga_run(void), fpga_run_clockless(void);
extern const struct qt_device an385_fpga[2], an505_fpga[2], an547_fpga[2], fpga_clockless;
#endif
