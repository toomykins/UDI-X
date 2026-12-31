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

/* ---- restart.c: PDs with a second stack. It does nothing without a supervisor ---- */

void pd_save(void);		/* the variables, for a restart. loop.c calls it */
int pd_restarted(void);		/* 1 if this is not the first start */
void pd_alive(void);		/* tell the supervisor, once, that the PD does its work */

/* The places at which the test can stop a PD: the count-th time that it passes one
 * of them, a write to an address without memory stops it. The supervisor orders the
 * stop (restart.h). There are none if PD_STOPS is not defined. */
enum pd_place {
	PD_ANY,				/* whichever comes first */
	PD_REGISTER_READ, PD_REGISTER_WRITE, PD_REGISTER_WRITTEN,
	PD_ALLOC, PD_FREE,
	PD_INTERRUPT, PD_INTERRUPT_DONE,	/* before and after the driver has seen it */
	PD_IDLE,			/* about to wait, often for the device */
	PD_TAKING, PD_TAKEN,		/* blk_sddf.c: about the list of taken requests */
	PD_ANSWERING, PD_ANSWERED, PD_SHOWN,	/* and about an answer */
	PD_PLACES
};
#ifdef PD_STOPS
void pd_point(enum pd_place place);
#else
#define pd_point(place)	((void)0)
#endif

#endif
