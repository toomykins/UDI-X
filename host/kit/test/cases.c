/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * One kernel for each mistake that somebody makes who fills in the template, and for each
 * shortcut that is replaced. run.py builds this file with -DCASE_name and knows what the
 * kit must print. Everything that a case does not touch is right.
 */
#include "../udikit.h"
#include "../example/pc.h"
#include "irq.h"

#define ALIGNED(n) __attribute__((aligned(n)))
static unsigned char heap[1024 * 1024] ALIGNED(4096);
static unsigned char spare[256 * 1024] ALIGNED(4096);

static __attribute__((unused)) void
say(const char *text, unsigned long n)
{
	char digits[24], *p = digits + 23;

	*p = 0;
	do
		*--p = (char)('0' + n % 10);
	while ((n /= 10) != 0);
	print(text);
	print(p);
	print("\n");
}

/* ---- the functions of the kernel ---- */

#ifndef CASE_no_write
void
host_write(const char *text, size_t size)
{
	char one[2] = { 0, 0 };

	while (size--) {
		one[0] = *text++;
		print(one);
	}
}
#endif

#if defined(CASE_stop_returns)
void host_stop(void) { print("test: host_stop returns\n"); }
#elif !defined(CASE_no_stop)
void host_stop(void) { end(1); }
#endif

#if defined(CASE_no_clock) || defined(CASE_no_clock_check) || defined(CASE_no_clock_run)
/* nothing */
#elif defined(CASE_misspelt_clock)
uint64_t host_time_usec(void) { return kit_cpu_clock_us(0); }
#elif defined(CASE_clock_stands) || defined(CASE_clock_stands_check) || defined(CASE_clock_stands_run)
uint64_t host_time_us(void) { return 1234567; }
#elif defined(CASE_clock_stops_later)
uint64_t
host_time_us(void)
{
	uint64_t now = kit_cpu_clock_us(0);

	return now < 300000 ? now : 300000;
}
#elif defined(CASE_clock_ms)
uint64_t host_time_us(void) { return kit_cpu_clock_us(0) / 1024; }
#elif defined(CASE_clock_ns)
uint64_t host_time_us(void) { return kit_cpu_clock_us(0) * 1000; }
#elif defined(CASE_clock_32_bits)
uint64_t host_time_us(void) { return (uint32_t)(kit_cpu_clock_us(0) + 0xFFFE0000U); }
#elif defined(CASE_clock_goes_back)
uint64_t
host_time_us(void)
{
	static unsigned turn;

	return kit_cpu_clock_us(0) + 100 - (turn++ % 16 == 0 ? 90 : 0);
}
#elif defined(CASE_ticks_off) || defined(CASE_ticks_no_handler) || defined(CASE_ticks)
uint64_t host_time_us(void) { return tick_time(); }
#elif defined(CASE_call_from_host)
uint64_t
host_time_us(void)
{
	kit_poll();
	return kit_cpu_clock_us(0);
}
#else
uint64_t host_time_us(void) { return kit_cpu_clock_us(0); }
#endif

#if defined(CASE_map_null)
void *host_map(uint64_t physical, size_t size) { (void)physical; (void)size; return NULL; }
#elif defined(CASE_map_page)
void *
host_map(uint64_t physical, size_t size)
{
	(void)size;
	return (char *)(uintptr_t)physical + 16;
}
#elif defined(CASE_map_far)		/* as in the guide */
void *
host_map(uint64_t physical, size_t size)
{
	return physical + size > 0x100000000 ? NULL : (void *)(uintptr_t)physical;
}
#elif !defined(CASE_no_map)
void *host_map(uint64_t physical, size_t size) { (void)size; return (void *)(uintptr_t)physical; }
#endif

#if defined(CASE_more_null)
void *host_more_memory(size_t size, size_t *got) { (void)size; (void)got; return NULL; }
#elif defined(CASE_more_unaligned)
void *host_more_memory(size_t size, size_t *got) { *got = size; return spare + 8; }
#elif defined(CASE_more_too_little)
void *host_more_memory(size_t size, size_t *got) { *got = size / 2; return spare; }
#elif defined(CASE_more_no_size)
void *host_more_memory(size_t size, size_t *got) { (void)size; (void)got; return spare; }
#elif defined(CASE_more_twice)
void *host_more_memory(size_t size, size_t *got) { *got = size; return spare; }
#elif defined(CASE_more_ends)		/* there is enough for the start, and then none */
static int no_more;
void *
host_more_memory(size_t size, size_t *got)
{
	static size_t used;
	void *p = heap + 512 * 1024 + used;

	size = (size + 15) & ~(size_t)15;
	if (no_more || used + size > 512 * 1024)
		return NULL;
	used += size;
	*got = size;
	return p;
}
#elif defined(CASE_more)
static unsigned more_calls;
void *
host_more_memory(size_t size, size_t *got)
{
	static size_t used;
	void *p = heap + 512 * 1024 + used;

	size = (size + 15) & ~(size_t)15;
	if (used + size > 512 * 1024)
		return NULL;
	used += size;
	*got = size;
	more_calls++;
	return p;
}
#endif

static __attribute__((unused)) uint32_t
in32(uint16_t port)
{
	uint32_t v;

	__asm__ __volatile__("inl %1, %0" : "=a"(v) : "Nd"(port));
	return v;
}

static __attribute__((unused)) void
out32(uint16_t port, uint32_t v)
{
	__asm__ __volatile__("outl %0, %1" : : "a"(v), "Nd"(port));
}

/* PCI configuration space of a slot on bus 0, past the kit. `at' is a multiple of 4. */
static __attribute__((unused)) uint32_t
config(unsigned slot, unsigned at)
{
	out32(0xCF8, 0x80000000U | slot << 11 | at);
	return in32(0xCFC);
}

static __attribute__((unused)) void
set_config(unsigned slot, unsigned at, uint32_t v)
{
	out32(0xCF8, 0x80000000U | slot << 11 | at);
	out32(0xCFC, v);
}

#if defined(CASE_pci_zero) || defined(CASE_pci_width) || defined(CASE_pci_address) || \
	defined(CASE_pci_half) || defined(CASE_pci_own)

static unsigned pci_calls;

uint32_t
host_pci_read(unsigned address, unsigned offset, unsigned width)
{
	uint32_t v;

	pci_calls++;
#ifdef CASE_pci_address
	address = 0;
#endif
	out32(0xCF8, 0x80000000U | address << 8 | (offset & 0xFC));
	v = in32(0xCFC);
#ifdef CASE_pci_zero
	if (v == 0xFFFFFFFFU)
		return 0;
#endif
#ifndef CASE_pci_width
	v >>= 8 * (offset & 3);
	v &= 0xFFFFFFFFU >> (32 - 8 * width);
#else
	(void)width;
#endif
	return v;
}

#ifndef CASE_pci_half
void
host_pci_write(unsigned address, unsigned offset, unsigned width, uint32_t value)
{
	unsigned shift = 8 * (offset & 3);
	uint32_t mask = 0xFFFFFFFFU >> (32 - 8 * width) << shift;

	if (address == 0)			/* the bridge to the CPU and its memory */
		print("test: FAIL: a write to the host bridge\n");
	out32(0xCF8, 0x80000000U | address << 8 | (offset & 0xFC));
	out32(0xCFC, (in32(0xCFC) & ~mask) | (value << shift & mask));
}
#endif
#endif

#ifdef CASE_interrupts
int
host_irq_on(unsigned irq, int level)
{
	if (irq != 3 || level)
		return 0;
	irq_mask(irq, 0);
	return 1;
}
void host_irq_off(unsigned irq) { say("test: host_irq_off ", irq); }
#endif

/* It says yes, and then no interrupt gets to the kit. Or, in the last three, all is well for
 * the first one, for all of them, or for as long as the handler masks them. */
#if defined(CASE_irq_silent) || defined(CASE_irq_cli) || defined(CASE_irq_masked) || \
	defined(CASE_irq_some) || defined(CASE_irq_good) || defined(CASE_irq_unmasked)
#define DEVICE_IRQS
int
host_irq_on(unsigned irq, int level)
{
	if (level != 1)				/* these are all PCI devices */
		say("test: FAIL: a PCI interrupt with level ", (unsigned long)level);
#ifdef CASE_irq_masked
	(void)irq;
#else
#ifdef CASE_irq_some
	if (irq != 10)
		return 0;
#endif
	irq_mask(irq, 0);
#endif
	return 1;
}
void host_irq_off(unsigned irq) { irq_mask(irq, 1); }
#endif

/* The CPU halts with a tick of 100 Hz. The kernel can say that wrongly. */
#if defined(CASE_halt_zero)
void host_idle(uint64_t until) { kit_cpu_halt(until, 0); }
#elif defined(CASE_halt_unit)
void host_idle(uint64_t until) { kit_cpu_halt(until, 10); }
#elif defined(CASE_halt_polled)
void host_idle(uint64_t until) { kit_cpu_halt(until, 10000); }
#endif

/* An interrupt of COM2 comes just before each halt. The CPU must not halt then. */
#if defined(CASE_halt_waits)
static unsigned long halts, slept;
int host_irq_on(unsigned irq, int level) { (void)irq; (void)level; return 1; }
void host_irq_off(unsigned irq) { (void)irq; }
void
host_idle(uint64_t until)
{
	uint64_t now;

	if (until < host_time_us() + 10000)
		return;
	kit_irq(3);
	now = host_time_us();
	kit_cpu_halt(until, 10000);
	halts++;
	slept += (unsigned long)(host_time_us() - now);
}
#endif

#if defined(CASE_idle) || defined(CASE_idle_loop)
static unsigned long idle_calls, idle_wrong;
void
host_idle(uint64_t until)
{
	uint64_t now = host_time_us();

	idle_calls++;
	if (until + 1000 < now || until > now + 1000000)
		idle_wrong++;
	while (host_time_us() < until)
		__asm__ __volatile__("pause");
}
#endif

/* ---- the kernel ---- */

static void
add_port(uint16_t port, unsigned size, unsigned ports, uint16_t device)
{
	struct kit_device d = { .vendor = 0x5043, .device = device, .irq = { 3 } };

	d.reg[0].base = port;
	d.reg[0].size = size;
	d.reg[0].ports = (uint8_t)ports;
	kit_add_device(&d);
}

extern char stack_top[], _bss_end[], _bss_start[];
static int here = 1;			/* in .data, before the kit's */

void
kernel_main(void)
{
	size_t size = sizeof heap;
	void *memory = heap;
	int failed = 0;

	(void)size, (void)memory, (void)failed, (void)here, (void)spare, (void)add_port;
	print("test: begin\n");

	/* what goes wrong before or in kit_start() */
#ifdef CASE_bss
	for (char *p = stack_top; p < _bss_end; p++)
		*(volatile char *)p = (char)0xA5;
#endif
#ifdef CASE_data
	for (volatile char *p = (char *)(&here + 1); p < _bss_start; p++)
		*p = 0;
#endif
#ifdef CASE_before_start
	kit_poll();
#endif
#ifdef CASE_memory_null
	memory = NULL;
#endif
#ifdef CASE_memory_small
	size = 4096;
#endif
#ifdef CASE_memory_unaligned
	memory = heap + 4;
	size -= 4;
#endif
#ifdef CASE_memory_stack
	memory = (void *)(((uintptr_t)&size & ~(uintptr_t)15) - 2048);	/* the calls below are there */
#endif
#ifdef CASE_memory_kernel
	memory = (void *)0x100000;		/* where the kernel is, up to its stack */
	size = ((uintptr_t)stack_top - 16384 - (uintptr_t)memory) & ~(size_t)15;
#endif
#ifdef CASE_memory_no_ram
	memory = (void *)0x20000000;		/* QEMU has 64 MiB */
#endif
#if defined(CASE_more_null) || defined(CASE_more_unaligned) || defined(CASE_more_too_little) || \
	defined(CASE_more_no_size) || defined(CASE_more_twice) || defined(CASE_more) || defined(CASE_heap_full) || \
	defined(CASE_more_ends)
	size = 128 * 1024;
#endif
#ifdef CASE_dma_null
	kit_dma_memory(NULL, 0, 4096);
#endif
#ifdef CASE_ecam
	kit_pci_ecam(0xB0000000, 256);		/* where the firmware of QEMU's q35 puts it */
#endif
#ifdef CASE_ecam_empty
	kit_pci_ecam(0xC0000000, 1);		/* nothing is there */
#endif
#ifdef CASE_ecam_unaligned
	kit_pci_ecam(0xB0001000, 256);
#endif
#ifdef CASE_dma_unaligned
	kit_dma_memory(spare + 16, (uintptr_t)spare + 4096, 65536);
#endif
#ifdef CASE_dma_small
	kit_dma_memory(spare, (uintptr_t)spare, 4096);
#endif
#ifdef CASE_dma_in_heap
	kit_dma_memory(heap + 65536, (uintptr_t)heap + 65536, 65536);
#endif
#ifdef CASE_dma
	kit_dma_memory(spare, (uintptr_t)spare, sizeof spare);
#endif
#ifdef CASE_dma_wrong				/* the bus address is that of other memory */
	kit_dma_memory(spare, 0x2000000, sizeof spare);
#endif
#ifdef CASE_dma_high				/* or of none: a kernel's own address, say */
	kit_dma_memory(spare, 0x80000000, sizeof spare);
#endif
#ifdef CASE_device_empty
	add_port(0x2F8, 0, 1, 0x0501);
#endif
#ifdef CASE_device_short
	add_port(0x2F8, 4, 1, 0x0501);
#endif
#ifdef CASE_device_twice
	add_port(0x2F8, 8, 1, 0x0501);
	add_port(0x2F8, 8, 1, 0x0501);
#endif
#ifdef CASE_device_wrong
	add_port(0x2E8, 8, 1, 0x0501);		/* nothing is there */
#endif
#ifdef CASE_device_unknown
	add_port(0x2F8, 8, 1, 0x0502);		/* the port is there, but it has another number */
#endif
#ifdef CASE_device_high
	{
		struct kit_device d = { .vendor = 0x5043, .device = 0x0501,
					.reg = { { .base = 0xFE000000, .size = 8, .ports = 1 } } };
		kit_add_device(&d);
	}
#endif
#ifdef CASE_stuck
	add_port(0x300, 8, 1, 0x0999);
#endif
#ifdef CASE_registers				/* the device is memory, with 11 22 33 44 at 16 and at 48 */
	static unsigned char device[96] ALIGNED(8);
	uint64_t start_time;

	for (unsigned i = 0; i < 4; i++)
		device[16 + i] = device[48 + i] = (unsigned char)(0x11 * (i + 1));
	{
		struct kit_device d = { .vendor = 0x5043, .device = 0x0996,
					.reg = { { .base = (uintptr_t)device, .size = sizeof device } } };
		kit_add_device(&d);
	}
	start_time = host_time_us();
#endif
#ifdef CASE_stuck_interrupt
	add_port(0x300, 8, 1, 0x0997);
#endif
#ifdef CASE_stuck_timer
	add_port(0x300, 8, 1, 0x0998);
#endif
#ifdef WITH_PORT
	add_port(0x2F8, 8, 1, 0x0501);
#endif
#ifdef CASE_interrupts
	irq_start(0);
#endif
#if defined(CASE_ticks) || defined(CASE_ticks_off)
	irq_start(10000);
#endif
#if defined(CASE_ticks_no_handler)
	irq_start(0);				/* interrupts are on, but the tick is not */
#endif
#ifdef DEVICE_IRQS
	irq_start(0);
#endif
#if defined(CASE_halt_zero) || defined(CASE_halt_unit) || defined(CASE_halt_polled) || defined(CASE_halt_waits)
	irq_start(10000);
#endif
#ifdef CASE_irq_silent
	irq_silent = 1;
#endif
#ifdef CASE_irq_unmasked
	irq_unmasked = 1;
#endif
#if defined(CASE_ticks_off) || defined(CASE_irq_cli)
	__asm__ __volatile__("cli");
#endif
#ifdef CASE_dma_choice				/* only the last one is right for this card */
	kit_dma_memory(spare, 0x200000000, 65536);
	kit_dma_memory(spare + 65536, (uintptr_t)spare + 65536, 4096);
	kit_dma_memory(spare + 131072, (uintptr_t)spare + 131072, 131072);
#endif
#ifdef CASE_map_far				/* the registers of slot 8 are above 4 GiB now */
	set_config(8, 0x10, 0);
	set_config(8, 0x14, 8);
#endif
#ifdef CASE_irq_some				/* both devices may not pull their line, or both may */
	set_config(5, 4, config(5, 4) | 0x400);
	set_config(7, 4, config(7, 4) & ~0x400U);
#endif
#ifdef CASE_pci_left				/* slot 2 has no driver, and slot 6 has one */
	static uint32_t before[2][16];
	unsigned slot, at;

	for (slot = 0; slot < 2; slot++)
		for (at = 0; at < 16; at++)
			before[slot][at] = config(slot ? 6 : 2, 4 * at);
#endif
	kit_start(memory, size);

	/* what goes wrong later */
#ifdef CASE_start_twice
	kit_start(spare, sizeof spare);
#endif
#ifdef CASE_device_late
	add_port(0x2F8, 8, 1, 0x0501);
#endif
#ifdef CASE_heap_damaged
	/* Write over the head of each free block, as something that runs past its end does. */
	for (unsigned long *p = (unsigned long *)heap; p < (unsigned long *)(heap + sizeof heap); p++)
		if (*p == 0x46524545)			/* FREE in heap.c */
			*p = 0xEEEEEEEE;
#endif
#if defined(CASE_clock_stands_run) || defined(CASE_no_clock_run) || defined(CASE_clock_stops_later) || \
	defined(CASE_call_from_host)
	kit_run(1000);
#endif
#ifdef CASE_two_seconds
	print("test: two seconds begin\n");
	kit_run(2000);
	print("test: two seconds end\n");
#endif
#if defined(CASE_halt_zero) || defined(CASE_halt_unit) || defined(CASE_halt_polled)
	kit_run(500);
#endif
#ifdef CASE_halt_waits
	kit_run(500);
	say("test: halts ", halts);
	say("test: us in each ", slept / (halts != 0 ? halts : 1));
#endif
#ifdef CASE_idle_loop
	{
		static const char text[100];
		uint64_t until = host_time_us() + 200000;
		unsigned long before, loops = 0;

		/* kit_poll() must never wait, and kit_idle() must when nothing happens */
		before = idle_calls;
		while (host_time_us() < until)
			(void)kit_poll();
		say("test: host_idle calls of kit_poll ", idle_calls - before);
		before = idle_calls;
		for (until = host_time_us() + 200000; host_time_us() < until; loops++)
			kit_idle();
		say("test: loops ", loops);
		say("test: host_idle calls of kit_idle ", idle_calls - before);
		/* The write made work, so the kernel gets a turn first. */
		if (kit_serial_write(0, text, sizeof text) != sizeof text)
			failed = 1;
		before = idle_calls;
		kit_idle();
		say("test: host_idle calls after a write ", idle_calls - before);
	}
#endif
#ifdef CASE_poll
	{
		unsigned long rounds = 0;
		uint64_t until = host_time_us() + 100000;

		while (host_time_us() < until) {
			(void)kit_poll();
			rounds++;
		}
		say("test: rounds ", rounds);
	}
#endif
#ifdef CHECK
	failed = kit_check(CHECK);
#endif
#ifdef CASE_irq_some
	if ((config(5, 4) & 0x400) != 0 || (config(7, 4) & 0x400) == 0)
		print("test: FAIL: bit 10 of the command registers\n");
#endif
#ifdef CASE_pci_left
	for (slot = 0; slot < 2; slot++)
		for (at = 0; at < 16; at++)
			if (config(slot ? 6 : 2, 4 * at) != before[slot][at] && !(slot == 1 && at == 1))
				say("test: FAIL: PCI configuration space changed at ", 1000 * slot + 4 * at);
	if ((config(6, 4) & 7) != 7)		/* ports, memory and DMA: this driver uses all three */
		say("test: FAIL: the command register of the card is ", config(6, 4) & 0xFFFF);
#endif
#ifdef CASE_more_ends
	no_more = 1;
	(void)kit_disk_read(0, 0, 128, heap + 256 * 1024);	/* that needs a piece of 64 KiB */
#endif
#ifdef CASE_serial				/* past the kit: which speed does the port have? */
	{
		static const unsigned speeds[] = { 9600, 115200, 38400 };
		static const char text[] = "What the kernel wrote just before its end. It is longer than the 16 bytes that "
					   "the port keeps itself, and nothing of it may be missing.";

		for (unsigned i = 0; i < 3; i++) {
			if (kit_serial_speed(0, speeds[i]) != 0)
				failed = 1;
			out8(0x2FB, in8(0x2FB) | 0x80);
			say("test: divisor ", in8(0x2F8) | (unsigned)in8(0x2F9) << 8);
			out8(0x2FB, in8(0x2FB) & 0x7F);
		}
		if (kit_serial_speed(0, 0) != KIT_BAD || kit_serial_speed(0, 230400) != KIT_BAD)
			print("test: FAIL: a speed that no PC has\n");
		if (kit_serial_write(0, text, sizeof text - 1) != sizeof text - 1)
			failed = 1;
	}
#endif
#ifdef CASE_idle				/* the shortest of these five is not disturbed */
	for (int i = 0; i < 4; i++)
		failed += kit_check(2);
#endif
#ifdef CASE_registers				/* four accesses with 25 ms before each, and 100 ms */
	say("test: us ", (unsigned long)(host_time_us() - start_time));
	for (unsigned at = 0; at < 64; at++) {
		static const unsigned char wanted[] = {
			1, 0, 1, 2, 1, 2, 3, 4, 1, 2, 3, 4, 5, 6, 7, 8, 0x11, 0x22, 0x33, 0x44, 0x11, 0x11,
			0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
			1, 0, 2, 1, 4, 3, 2, 1, 8, 7, 6, 5, 4, 3, 2, 1, 0x11, 0x22, 0x33, 0x44, 0x44, 0x22,
			0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
		};
		if (device[at] != wanted[at])
			say("test: FAIL: the register at ", at);
	}
#endif
#ifdef CASE_interrupts
	say("test: serial interrupts ", irq_count[3]);
#endif
#ifdef CASE_more
	say("test: host_more_memory calls ", more_calls);
#endif
#ifdef CASE_pci_own
	say("test: host_pci_read calls ", pci_calls);
#endif
#ifdef CASE_stack
	{
		const char *p = (char *)((uintptr_t)stack_top - 16384);	/* it was 0 at the start */

		while (*p == 0)
			p++;
		say("test: bytes of stack used ", (unsigned long)(stack_top - p));
	}
#endif
#if defined(CASE_idle) || defined(CASE_idle_loop)
	say("test: host_idle calls ", idle_calls);
	say("test: wrong times ", idle_wrong);
#endif
	print("test: end\n");
	end(failed != 0);
}
