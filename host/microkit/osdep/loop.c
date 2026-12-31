/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The second stack.
 *
 * Microkit calls init() once and notified() for each notification, and delivers
 * nothing before they return. The UDI environment waits in the middle of a call,
 * for example until a driver is bound, and needs interrupts meanwhile. So the
 * program of a PD, pd_main(), has a stack of its own. pd_wait() switches back to
 * the stack on which Microkit called us, and init() or notified() returns. The next
 * notification switches to the program again, in the middle of its wait.
 *
 * There is one thread, so nothing here needs a lock.
 */
#include <microkit.h>
#include "pd.h"

#define FRAME		12		/* words that switch.S saves */
#define FRAME_LR	1
#define UNUSED		0x5afe57ac5afe57acUL

void pd_switch(void **save, void *to);

/* Microkit's tool sets these from the system description. */
unsigned long *pd_stack;
unsigned long pd_stack_size;
unsigned long pd_ch_timer = ~0UL;	/* stays if the PD has no timer */

static void *program, *microkit;	/* the stack pointer of who is not running */
static unsigned long pending;		/* a bit for each channel */
static unsigned long armed = PD_FOREVER;	/* when the timer PD will notify us */
static unsigned timer_wakeups;
static int init_returned;

static void
start(void)
{
	pd_main();
	pd_panic("pd_main() returned");
}

void
init(void)
{
	unsigned long words, i;

	pd_save();
	words = pd_stack_size / sizeof *pd_stack;
	for (i = 0; i < words; i++)
		pd_stack[i] = UNUSED;
	program = &pd_stack[words - FRAME];
	for (i = words - FRAME; i < words; i++)
		pd_stack[i] = 0;
	pd_stack[words - FRAME + FRAME_LR] = (unsigned long)start;
	pd_switch(&microkit, program);
	init_returned = 1;
}

void
notified(microkit_channel channel)
{
	if (channel == pd_ch_timer) {
		armed = PD_FOREVER;
		timer_wakeups++;
	}
	pending |= 1UL << channel;
	pd_switch(&microkit, program);
}

void
pd_wait(unsigned long until)
{
	/* An earlier wake-up that is no longer needed does no harm. */
	if (until < armed) {
		if (pd_ch_timer == ~0UL)
			pd_panic("a wait with a time, and no timer");
		armed = until;
		microkit_mr_set(0, until);
		(void)microkit_ppcall((microkit_channel)pd_ch_timer, microkit_msginfo_new(0, 1));
	}
	/* Nothing can have come since the program last ran: seL4 keeps what comes
	 * meanwhile until Microkit's loop asks for it. */
	pd_switch(&program, microkit);
}

int
pd_take(unsigned channel)
{
	unsigned long bit = 1UL << channel;
	int was = (pending & bit) != 0;

	pending &= ~bit;
	return was;
}

void pd_notify(unsigned channel) { microkit_notify(channel); }
void pd_irq_ack(unsigned channel) { microkit_irq_ack(channel); }
int pd_in_init(void) { return !init_returned; }
unsigned pd_timer_wakeups(void) { return timer_wakeups; }

unsigned long
pd_stack_used(void)
{
	unsigned long words = pd_stack_size / sizeof *pd_stack, i;

	for (i = 0; i < words && pd_stack[i] == UNUSED; i++)
		;
	return (words - i) * sizeof *pd_stack;
}
