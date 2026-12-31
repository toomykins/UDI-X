/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the kit needs from the processor. A new one needs an entry here, and nothing
 * else in the kit is in assembler. */
#ifndef KIT_CPU_H
#define KIT_CPU_H

#if defined(__x86_64__) || defined(__i386__)
#define KIT_PORTS 1

static inline void cpu_out8(uint16_t port, uint8_t v)
{ __asm__ __volatile__("outb %0, %1" : : "a"(v), "Nd"(port)); }
static inline void cpu_out16(uint16_t port, uint16_t v)
{ __asm__ __volatile__("outw %0, %1" : : "a"(v), "Nd"(port)); }
static inline void cpu_out32(uint16_t port, uint32_t v)
{ __asm__ __volatile__("outl %0, %1" : : "a"(v), "Nd"(port)); }
static inline uint8_t cpu_in8(uint16_t port)
{ uint8_t v; __asm__ __volatile__("inb %1, %0" : "=a"(v) : "Nd"(port)); return v; }
static inline uint16_t cpu_in16(uint16_t port)
{ uint16_t v; __asm__ __volatile__("inw %1, %0" : "=a"(v) : "Nd"(port)); return v; }
static inline uint32_t cpu_in32(uint16_t port)
{ uint32_t v; __asm__ __volatile__("inl %1, %0" : "=a"(v) : "Nd"(port)); return v; }

/* A locked instruction orders everything, also on a CPU without mfence. */
static inline void cpu_fence(void)
{
#ifdef __x86_64__
	__asm__ __volatile__("mfence" : : : "memory");
#else
	__asm__ __volatile__("lock; addl $0, (%%esp)" : : : "memory", "cc");
#endif
}
/* Uncached accesses are ordered among themselves. */
static inline void cpu_register_barrier(void) { __asm__ __volatile__("" : : : "memory"); }
static inline void cpu_pause(void) { __asm__ __volatile__("pause" : : : "memory"); }

/* 1: interrupts are on, 0: off, -1: cannot tell */
static inline int cpu_interrupts(void)
{
	unsigned long flags;

	__asm__ __volatile__("pushf; pop %0" : "=r"(flags) : : "memory");
	return flags >> 9 & 1;
}

/* Halt until an interrupt, unless `came' says that there was one. 1: it halted. The CPU takes
 * no interrupt between sti and the instruction after it. */
static inline int cpu_halt_unless(int (*came)(void))
{
	__asm__ __volatile__("cli" : : : "memory");
	if (came()) {
		__asm__ __volatile__("sti" : : : "memory");
		return 0;
	}
	__asm__ __volatile__("sti; hlt" : : : "memory");
	return 1;
}

/* 1: there is a counter that always runs. CPUs before the Pentium have none. */
static inline int cpu_has_counter(void)
{
#ifdef __i386__
	unsigned long before, after;
	uint32_t a = 1, d;

	/* A CPU without cpuid does not let bit 21 of the flags change. */
	__asm__ __volatile__("pushf; pop %0; mov %0, %1; xor $0x200000, %1; push %1; popf;"
			     "pushf; pop %1; push %0; popf"
			     : "=&r"(before), "=&r"(after) : : "cc");
	if (!((before ^ after) & 0x200000))
		return 0;
	__asm__ __volatile__("push %%ebx; cpuid; pop %%ebx" : "+a"(a), "=d"(d) : : "ecx");
	return d >> 4 & 1;
#else
	return 1;
#endif
}
static inline uint64_t cpu_counter(void)
{
	uint32_t low, high;

	__asm__ __volatile__("rdtsc" : "=a"(low), "=d"(high));
	return (uint64_t)high << 32 | low;
}

#elif defined(__aarch64__)
#define KIT_PORTS 0

static inline void cpu_fence(void) { __asm__ __volatile__("dsb sy" : : : "memory"); }
static inline void cpu_register_barrier(void) { cpu_fence(); }
static inline void cpu_pause(void) { __asm__ __volatile__("yield" : : : "memory"); }
static inline int cpu_interrupts(void)
{
	unsigned long daif;

	__asm__ __volatile__("mrs %0, daif" : "=r"(daif));
	return !(daif >> 7 & 1);
}
/* Not written yet, as nobody could try it. The CPU stays busy. */
static inline int cpu_halt_unless(int (*came)(void)) { (void)came; return 0; }
static inline int cpu_has_counter(void) { return 1; }
static inline uint64_t cpu_counter(void)
{
	uint64_t v;

	__asm__ __volatile__("isb; mrs %0, cntvct_el0" : "=r"(v));
	return v;
}
static inline uint64_t cpu_counter_hz(void)
{
	uint64_t v;

	__asm__ __volatile__("mrs %0, cntfrq_el0" : "=r"(v));
	return v;
}

#elif defined(__riscv)
#define KIT_PORTS 0

static inline void cpu_fence(void) { __asm__ __volatile__("fence iorw, iorw" : : : "memory"); }
static inline void cpu_register_barrier(void) { cpu_fence(); }
static inline void cpu_pause(void) { __asm__ __volatile__("nop" : : : "memory"); }
/* Whether sstatus or mstatus counts depends on the mode, which a program cannot read. */
static inline int cpu_interrupts(void) { return -1; }
/* For the same reason. The CPU stays busy. */
static inline int cpu_halt_unless(int (*came)(void)) { (void)came; return 0; }
static inline uint64_t cpu_time(void)
{
#if __riscv_xlen == 64
	uint64_t v;

	__asm__ __volatile__("rdtime %0" : "=r"(v));
	return v;
#else
	uint32_t high, low, again;

	do {
		__asm__ __volatile__("rdtimeh %0; rdtime %1; rdtimeh %2"
				     : "=&r"(high), "=&r"(low), "=&r"(again));
	} while (high != again);
	return (uint64_t)high << 32 | low;
#endif
}
/* The kernel must allow rdtime in some modes. So use it only where it was asked for. */
static inline int cpu_has_counter(void) { return 0; }
static inline uint64_t cpu_counter(void) { return 0; }

#else
#error "host/kit/cpu.h does not know this processor yet"
#endif

#endif
