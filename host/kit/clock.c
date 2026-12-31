/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The time. host_time_us() is the only clock of the kit, and here is what notices that it
 * stands still or goes back. The CPU's own counter can serve as that function. */
#include "kit.h"

/* Long division, as a 32-bit kernel may not have the compiler's library for it. */
uint64_t
kit_divide(uint64_t value, uint32_t by, uint32_t *rest)
{
	uint64_t result = 0, r = 0;
	int bit;

	if (value >> 32 == 0) {
		*rest = (uint32_t)value % by;
		return (uint32_t)value / by;
	}
	for (bit = 63; bit >= 0; bit--) {
		r = r << 1 | (value >> bit & 1);
		if (r >= by) {
			r -= by;
			result |= (uint64_t)1 << bit;
		}
	}
	*rest = (uint32_t)r;
	return result;
}

/* ---- the kernel's clock ---- */

#define SECOND	1000000U
/* So many cycles without a step are over a second on any CPU of today. */
#define MANY_CYCLES	((uint64_t)8 << 30)
#define MANY_PASSES	50000000UL	/* where there is no counter */

static uint64_t latest;			/* the highest time so far */
static uint64_t cycles, last_count;	/* since the clock's last step */
static unsigned long passes;

uint64_t
kit_now(void)
{
	static int warned;
	uint64_t now = host_time_us();

	if (now < latest) {
		if (latest - now > SECOND)
			kit_stop("host_time_us() went back from %s to %s. It must never do that.\n"
				 "  A counter of 32 bits starts again at 0 after 71 minutes: use uint64_t.",
				 kit_number(latest), kit_number(now));
		if (!warned)
			kit_print(KIT_SAYS "host_time_us() went back a little, from %s to %s. The kit "
				  "uses the higher one.\n", kit_number(latest), kit_number(now));
		warned = 1;
		return latest;
	}
	if (now != latest) {
		latest = now;
		cycles = 0;
		passes = 0;
	}
	return now;
}

static int
has_counter(void)
{
	static int has = -1;

	if (has < 0)
		has = cpu_has_counter();
	return has;
}

void
kit_watch_clock(void)
{
	uint64_t count, step;

	if (kit_has_time())
		(void)kit_now();		/* may set both counts to 0 */
	if (has_counter()) {
		count = cpu_counter();
		step = passes++ == 0 ? 0 : count - last_count;
		last_count = count;
		/* A virtual machine can sleep for longer than that between two passes. */
		cycles += step < (1U << 26) ? step : 1U << 26;
		if (cycles < MANY_CYCLES)
			return;
	} else if (++passes < MANY_PASSES) {
		return;
	}
	if (!kit_has_time()) {
		const char *busy = kit_binding();

		kit_stop("%s waits for its device, and nothing happens.\n"
			 "  Without host_time_us() nobody can tell for how long. See stage 2 in udikit.h.",
			 busy ? busy : "a driver");
	}
	kit_stop("the clock stands still: host_time_us() has said %s for a long time.\n  %s",
		 kit_number(latest), cpu_interrupts() == 0 ?
		 "Interrupts are off now, so it cannot count timer interrupts. Read a counter of the\n"
		 "  hardware instead: see kit_cpu_clock_us() in udikit.h." :
		 "If it counts timer interrupts: do they arrive, and does the handler acknowledge them?");
}

/* ---- the CPU's counter ---- */

#if defined(__riscv)

uint64_t
kit_cpu_clock_us(unsigned long hz)
{
	uint32_t rest;
	uint64_t seconds;

	if (hz == 0)
		kit_stop("kit_cpu_clock_us() needs the timebase-frequency of the device tree on RISC-V.\n"
			 "  In QEMU's virt machine it is 10000000.");
	seconds = kit_divide(cpu_time(), (uint32_t)hz, &rest);
	return seconds * SECOND + kit_divide((uint64_t)rest * SECOND, (uint32_t)hz, &rest);
}

uint64_t kit_reference_us(void) { return 0; }

#else

/* The counter's steps in a millisecond, or 0 if that cannot be found out */
#ifdef __aarch64__
static uint32_t
counts_per_ms(void)
{
	uint32_t rest;

	return (uint32_t)kit_divide(cpu_counter_hz(), 1000, &rest);
}
#else
/* Channel 2 of the 8254 counts down at 1193182 Hz, and bit 5 of port 0x61 says when it is
 * at 0. That needs no interrupt. The speaker, which has the same channel, stays silent. */
#define PIT_10_MS	11932U
static uint32_t
counts_per_ms(void)
{
	uint64_t best = 0, start, now;
	uint8_t port61 = cpu_in8(0x61);
	uint32_t rest;
	int i, over;

	if (!has_counter())
		return 0;
	/* Anything that disturbs a measurement makes it longer, as the counter is read before the
	 * start and after the end. So the shortest is right. */
	for (i = 0; i < 5; i++) {
		cpu_out8(0x61, (uint8_t)((port61 & ~2) | 1));
		cpu_out8(0x43, 0xB0);			/* channel 2, 16 bits, count once */
		start = cpu_counter();
		cpu_out8(0x42, PIT_10_MS & 0xFF);
		cpu_out8(0x42, PIT_10_MS >> 8);
		/* It has 10 ms to go. If the bit is set already, there is no such timer, and the
		 * port reads as all ones. Or we were held up for so long: then try again. */
		if (cpu_in8(0x61) & 0x20)
			continue;
		do {
			over = cpu_in8(0x61) & 0x20;
			now = cpu_counter();
			if (now - start > MANY_CYCLES)
				return 0;		/* this machine has no such timer */
		} while (!over);
		if (best == 0 || now - start < best)
			best = now - start;
	}
	cpu_out8(0x61, port61);
	return (uint32_t)kit_divide(best, 10, &rest);
}
#endif

static uint32_t per_ms;
static uint64_t first_count;

static int
start_counter(void)
{
	if (per_ms == 0) {
		per_ms = counts_per_ms();
		first_count = cpu_counter();
	}
	return per_ms != 0;
}

static uint64_t
counter_us(void)
{
	uint32_t rest;
	uint64_t ms = kit_divide(cpu_counter() - first_count, per_ms, &rest);

	return ms * 1000 + kit_divide((uint64_t)rest * 1000, per_ms, &rest);
}

uint64_t
kit_cpu_clock_us(unsigned long hz)
{
	(void)hz;
	if (!start_counter())
		kit_stop("kit_cpu_clock_us() does not work here: the CPU has no counter, or its speed\n"
			 "  could not be measured. Use another timer in host_time_us().");
	return counter_us();
}

uint64_t
kit_reference_us(void)
{
	return start_counter() ? counter_us() + 1 : 0;
}

#endif
