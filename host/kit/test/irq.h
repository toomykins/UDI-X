/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef IRQ_H
#define IRQ_H

/* Turn interrupts on, with a tick of so many microseconds (0: none, at most 54000). */
void irq_start(unsigned microseconds);
uint64_t tick_time(void);		/* ticks counted by the handler, in microseconds */
int irq_serial_on(void);
extern volatile unsigned serial_interrupts;

#endif
