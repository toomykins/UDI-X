/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/common/timer/timer_core.h -- what a driver for a timer of the
 * platform bus gives to the core.
 *
 * A driver package is timer_core.c, the whole udi_gio provider of
 * timer_gio.h, and one front end, which knows the registers. The front end
 * defines timer_find() and two trans lists. Its manifest needs these numbers:
 *
 *   meta 1 udi_bridge
 *   meta 2 udi_gio
 *   parent_bind_ops 1 0 1 1
 *   child_bind_ops 2 0 2
 *
 * It suits devices with one or more counters of up to 32 bits that share one
 * interrupt. Each counts a clock behind a prescaler.
 */
#ifndef TIMER_CORE_H
#define TIMER_CORE_H

#define TIMER_CORE_MAX	2		/* timers of a device */

/*
 * The list for the registers. It is mapped once for each timer, from that
 * timer's registers to the end of the device, so all its offsets are those of
 * the first timer. Each label ends with 0, or with one of the results. The
 * scratch space holds 32-bit words.
 */
#define TIMER_L_IDENT	1	/* is it the device? First timer only, no writes */
#define TIMER_L_PROBE	2	/* stop the timer and test its registers and clock.
				 * TIMER_S_CONTROL: timer_hw_t's control */
#define TIMER_L_START	3	/* stop it, clear its flag and start it as word[]
				 * says, with the interrupt on */
#define TIMER_L_STOP	4	/* stop it and clear its flag */
#define TIMER_L_READ	5	/* returns TIMER_S_FLAG, not 0 if an expiry is not
				 * acknowledged yet, and TIMER_S_COUNT */
#define TIMER_ABSENT	1	/* nothing answers, or something else */
#define TIMER_NO_CLOCK	2	/* PROBE: it does not count */

#define TIMER_S_CONTROL	0
#define TIMER_S_LOAD	1
#define TIMER_S_EXTRA	2
#define TIMER_S_FLAG	0
#define TIMER_S_COUNT	1
#define TIMER_S_WORDS	3

/* How long PROBE waits for the counter to move, us. The slowest clock that the
 * core takes ticks TIMER_PROBE_US times. */
#define TIMER_PROBE_US	20
#define TIMER_CLOCK_MIN	1000000UL
#define TIMER_CLOCK_MAX	1000000000UL

/*
 * The list for the interrupt starts with TIMER_INTR_ARM and ends with
 * TIMER_INTR_UNCLAIMED, to which it branches with label 9 if none of the
 * timers has asked. Otherwise it clears the flags it has seen and ends with
 * their mask, bit 0 for the first timer.
 */
#define TIMER_INTR_ARM \
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, UDI_INTR_NO_EVENT }, \
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R1, UDI_PIO_2BYTE, 0 },		\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_R0 }, \
	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 },				\
	{ UDI_PIO_LABEL, 0, 1 }, { UDI_PIO_LABEL, 0, 2 }, { UDI_PIO_LABEL, 0, 3 }
#define TIMER_INTR_UNCLAIMED \
	{ UDI_PIO_LABEL, 0, 9 },					\
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R0, UDI_PIO_2BYTE, UDI_INTR_UNCLAIMED }, \
	{ UDI_PIO_LOAD_IMM + UDI_PIO_R1, UDI_PIO_2BYTE, 0 },		\
	{ UDI_PIO_STORE + UDI_PIO_SCRATCH + UDI_PIO_R1, UDI_PIO_1BYTE, UDI_PIO_R0 }, \
	{ UDI_PIO_END_IMM, UDI_PIO_2BYTE, 0 }

/* One START. The core fills in the first two, set() the rest. */
typedef struct {
	udi_ubit32_t	ticks;		/* in the period */
	udi_ubit32_t	divisor;	/* clocks in a tick */
	udi_ubit32_t	word[TIMER_S_WORDS];
	udi_ubit32_t	first, last;	/* the counter starts at first, up or down,
					 * and sets the flag when it is last */
} timer_run_t;

typedef struct timer_hw timer_hw_t;
struct timer_hw {
	const char	*what;		/* for messages */
	udi_pio_trans_t	*regs, *intr;
	udi_ubit16_t	n_regs, n_intr;
	udi_ubit32_t	size;		/* of the register set, bytes */
	udi_ubit32_t	stride;		/* from one timer to the next */
	udi_ubit8_t	timers;
	udi_ubit32_t	clock;		/* before the prescaler, Hz */
	udi_ubit32_t	control;	/* for the front end: bits to choose the clock */
	/* The smallest divisor that is not below least. Only called with a least
	 * that is not above divisor_max. */
	udi_ubit32_t	(*divisor)(udi_ubit32_t least);
	udi_ubit32_t	divisor_max;
	/* mode is TIMER_GIO_ONCE or TIMER_GIO_REPEAT. */
	void		(*set)(const timer_hw_t *hw, timer_run_t *run, udi_ubit32_t mode);
};

/*
 * Describe the device with this name in *hw, which is all 0. clock is its
 * plat_clock_frequency, or 0 if it has none. FALSE: no such device, or its
 * clock is unknown.
 */
udi_boolean_t timer_find(const char *compatible, udi_ubit32_t clock, timer_hw_t *hw);

#endif
