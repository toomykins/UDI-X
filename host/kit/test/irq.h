/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */
#ifndef IRQ_H
#define IRQ_H

/* Turn interrupts on, with a tick of so many microseconds (0: none, at most 54000). */
void irq_start(unsigned microseconds);
uint64_t tick_time(void);		/* ticks counted by the handler, in microseconds */
void irq_mask(unsigned irq, int off);
int irq_halt(void);			/* until an interrupt. 0: there was one just now */
extern volatile unsigned irq_count[16];	/* of the devices */
extern int irq_silent;			/* a mistake: the handler does not call kit_irq() */

#endif
