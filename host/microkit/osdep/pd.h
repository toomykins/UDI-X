/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What a program in a protection domain (PD) of this host gets. No header of
 * Microkit or UDI is needed for it. */
#ifndef PD_H
#define PD_H

/* ---- log.c: every PD ---- */

/* The kernel's own output goes to the UART that a driver may have, and the release
 * kernel has none. So a PD's log is a region of memory that the host reads
 * through QEMU's monitor. Conversions: %u %lu %x %lx %s %%. */
void pd_say(const char *format, ...) __attribute__((format(printf, 1, 2)));
void pd_log(const char *text, unsigned long size);
/* Log it and stop this PD with a fault. */
void pd_panic(const char *format, ...) __attribute__((format(printf, 1, 2), noreturn));

/* ---- time.c: every PD ---- */
unsigned long pd_counter(void);
unsigned long pd_counter_hz(void);
unsigned long pd_ms(void);		/* since the counter was 0 */

/* ---- loop.c: PDs that are one program with waits in it ---- */

/* The program. It runs on a stack of its own and does not return. */
void pd_main(void);

/* Let Microkit wait for the next notification: from another PD, from an interrupt,
 * or from the timer PD at the time `until' (pd_ms). It can be any of them, so look
 * at everything before the next wait. */
#define PD_FOREVER	(~0UL)
void pd_wait(unsigned long until);

/* 1 if this channel had a notification since the last call. For interrupts: with
 * another PD the state of the shared memory says what to do. */
int pd_take(unsigned channel);

void pd_notify(unsigned channel);	/* the PD at the other end */
void pd_irq_ack(unsigned channel);	/* let the interrupt come again */

int pd_in_init(void);		/* 1 until init() has returned to Microkit */
unsigned pd_timer_wakeups(void);	/* notifications from the timer PD */
unsigned long pd_stack_used(void);	/* most bytes in use so far */

#endif
