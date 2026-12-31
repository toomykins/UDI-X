/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * A PD that can be restarted after a fault.
 *
 * Microkit only sets the program counter of the PD. Its variables stay as they were
 * at the fault, and clearing them is not enough: Microkit's tool has stored addresses
 * and channels in some. So at the first start, before anything has changed, the PD
 * gives a copy of its variables to its supervisor. The supervisor keeps it where the
 * PD can only read, so that a stray write cannot spoil it, and also keeps the
 * registers that the PD began with. After a fault it lets the PD begin at restart(),
 * with these registers and so with an empty stack.
 *
 * All other memory of the PD is as it was at the fault. The heap (osdep.c) and the
 * second stack (loop.c) are set up again by the code that owns them. A device may
 * still use the DMA region, see dma.c. The code itself is mapped read-only. Microkit
 * acknowledges every interrupt after init(), also one that came before the fault.
 */
#include <stddef.h>
#include <microkit.h>
#include "pd.h"
#include "restart.h"

/* Microkit's tool sets these in a PD that has a supervisor. */
const unsigned long *pd_saved;
unsigned long pd_saved_size;
unsigned long pd_saved_channel = ~0UL;
const struct restart_life *pd_life;	/* only in the test */

/* The PD's variables, from microkit.ld: a segment of its own, in whole words */
extern unsigned long __init_array_start[], _bss_end[];
#define WORDS	(((unsigned long)_bss_end - (unsigned long)__init_array_start + 7) / 8)

void _start(void) __attribute__((noreturn));	/* of Microkit */

static int restarted, alive;

/* The supervisor makes the PD begin here. No variable has a useful value yet. */
static void __attribute__((noreturn))
restart(const unsigned long *saved)
{
#ifndef FAULT_DATA			/* the test must notice variables from before */
	volatile unsigned long *to = __init_array_start;
	unsigned long i;

	for (i = 0; i < WORDS; i++)
		to[i] = saved[i];
#endif
	(void)saved;
	/* The compiler does not know that the loop wrote to this variable too. */
	__asm__ __volatile__("" ::: "memory");
	restarted = 1;
	_start();
}

/* init() calls this before anything else. */
void
pd_save(void)
{
	const volatile unsigned long *from = __init_array_start;
	unsigned long at, n, i;

	if (pd_saved == NULL || restarted)
		return;
	if (WORDS > pd_saved_size / sizeof *from)
		pd_panic("%lu bytes of variables, and room for %lu", WORDS * sizeof *from,
			 pd_saved_size);
	for (at = 0; at < WORDS; at += n) {
		n = WORDS - at < RESTART_WORDS ? WORDS - at : RESTART_WORDS;
		microkit_mr_set(0, at);
		for (i = 0; i < n; i++)
			microkit_mr_set((seL4_Uint8)(1 + i), from[at + i]);
		(void)microkit_ppcall((microkit_channel)pd_saved_channel,
				      microkit_msginfo_new(RESTART_SAVE, (seL4_Uint16)(1 + n)));
	}
	microkit_mr_set(0, (unsigned long)restart);
	microkit_mr_set(1, (unsigned long)pd_saved);
	(void)microkit_ppcall((microkit_channel)pd_saved_channel,
			      microkit_msginfo_new(RESTART_SAVED, 2));
}

int pd_restarted(void) { return restarted; }

void
pd_alive(void)
{
	if (!alive && pd_saved != NULL)
		pd_notify((unsigned)pd_saved_channel);
	alive = 1;
}

#ifdef PD_STOPS
void
pd_point(enum pd_place place)
{
	static unsigned passed[PD_PLACES];

	if (pd_life == NULL)
		return;
	passed[PD_ANY]++;
	passed[place]++;
	if (pd_life->count != 0 && passed[pd_life->place] == pd_life->count)
		*(volatile unsigned long *)(RESTART_BAD + 8 * (unsigned long)place) = 0;
}
#endif
