/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The timer PD. Microkit has no timers, but its kernels for AArch64 let user code
 * program the CPU's physical timer. There is one, so it needs one owner. That is only
 * an agreement: the kernel lets every PD program it, so any PD can stop our wake-ups.
 *
 * A PD calls with a time in ms (pd_ms). It gets one notification at that time or
 * a little later. A new call replaces the time of the last one.
 */
#include <microkit.h>
#include "pd.h"

unsigned long pd_timer_irq;		/* the channel, set by Microkit's tool */

static unsigned long due[MICROKIT_MAX_CHANNELS];	/* in ms, 0: none */

static void
program(void)
{
	unsigned long next = PD_FOREVER, hz = pd_counter_hz();
	unsigned i;

	for (i = 0; i < MICROKIT_MAX_CHANNELS; i++)
		if (due[i] != 0 && due[i] < next)
			next = due[i];
	if (next == PD_FOREVER) {
		__asm__ __volatile__("msr cntp_ctl_el0, xzr; isb");
		return;
	}
	/* Rounded up: when the interrupt comes, pd_ms() has reached the time. */
	next = (next * hz + 999) / 1000;
	__asm__ __volatile__("msr cntp_cval_el0, %0; msr cntp_ctl_el0, %1; isb"
			     :: "r"(next), "r"(1UL));
}

void
init(void)
{
	pd_say("timer: the counter runs at %lu Hz\n", pd_counter_hz());
	program();
}

microkit_msginfo
protected(microkit_channel channel, microkit_msginfo info)
{
	unsigned long until = microkit_mr_get(0);

	(void)info;
#ifdef FAULT_TIMER			/* the test must notice a timer that is dead */
	until = PD_FOREVER;
#endif
	/* No PD can ask for a time so far away that program() overflows. */
	if (until < ~0UL / pd_counter_hz() - 1)
		due[channel] = until != 0 ? until : 1;
	program();
	return microkit_msginfo_new(0, 0);
}

void
notified(microkit_channel channel)
{
	unsigned long now = pd_ms();
	unsigned i;

	if (channel != pd_timer_irq)
		return;
	for (i = 0; i < MICROKIT_MAX_CHANNELS; i++)
		if (due[i] != 0 && due[i] <= now) {
			due[i] = 0;
			microkit_notify(i);
		}
	program();			/* this also takes the interrupt away */
	microkit_irq_ack(channel);
}
