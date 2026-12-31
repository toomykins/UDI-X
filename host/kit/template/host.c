/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Copy this file into your kernel and fill it in, one stage after the other. udikit.h has
 * the full contract of each function, and ../GUIDE.md explains the stages.
 * ../example/main.c is a filled in version for a PC.
 *
 * Only host_write() is needed to begin. Every other function is switched off with `#if 0'.
 * While it is off, the kit uses a default. Change the 0 to 1 when you write yours. The
 * first line that the kit prints lists the defaults in use: if a function of yours is in
 * there, it is not linked, or its name is spelt differently.
 *
 * None of these functions may call a kit_* function, except those with kit_cpu_.
 */
#include "udikit.h"

/* ==== Stage 1: memory and output =====================================================
 *
 * In your kernel, once it can print and has memory:
 *
 *	static unsigned char heap[1024 * 1024] __attribute__((aligned(16)));
 *	kit_start(heap, sizeof heap);
 *	kit_check(1);
 *
 * You should see: KIT 1 PASS
 */

/* Print `size' bytes. There is no 0 at the end, so do not use %s. A line ends in \n. */
void
host_write(const char *text, size_t size)
{
#error "Stage 1: print the bytes here with your own output function, then remove this line"
}

/* The kit has printed why it cannot go on. Do not return. Your panic function is right.
 * Default: an endless loop. */
#if 0
void
host_stop(void)
{
	for (;;)
		;
}
#endif

/* ==== Stage 2: time ==================================================================
 *
 * Add kit_check(2) to your kernel. You should see: KIT 2 PASS
 */

/* Microseconds since any moment. It never goes back and never starts again at 0, so it
 * has 64 bits. It must go on while interrupts are off, unless they are on whenever you
 * call the kit. This line does it on a PC. On RISC-V, give it the timebase-frequency.
 * Default: the kit stops when a driver first wants the time. */
#if 0
uint64_t
host_time_us(void)
{
	return kit_cpu_clock_us(0);
}
#endif

/* ==== Stage 3: a serial port ==========================================================
 *
 * Add udi_uart16550 to the build command. On a PC, before kit_start():
 *
 *	static const struct kit_device com2 = {
 *		.vendor = 0x5043, .device = 0x0501,
 *		.reg = { { .base = 0x2F8, .size = 8, .ports = 1 } },
 *		.irq = { 3 },
 *	};
 *	kit_add_device(&com2);
 *
 * After it, kit_check(3). QEMU needs a second option -serial. You should see: KIT 3 PASS.
 * Nothing else is to be written, but if the port's registers are in memory, host_map() of
 * stage 4 is needed here already.
 */

/* ==== Stage 4: PCI ====================================================================
 *
 * Add kit_check(4). You should see your PCI devices, and KIT 4 PASS.
 */

/* Make `size' bytes of device registers at a physical address usable, and return where they
 * are. The address need not be at the start of a page: then what you return is not either.
 * Return NULL if you cannot. This is right if your kernel sees the first 4 GiB at their
 * physical addresses. On a PC an ordinary map will do. Elsewhere it must be one for devices,
 * not cached: see udikit.h.
 * Default: the kit stops and says which device wanted what. */
#if 0
void *
host_map(uint64_t physical, size_t size)
{
	if (physical + size > 0x100000000)
		return NULL;
	return (void *)(uintptr_t)physical;
}
#endif

/* PCI configuration space, if you have functions for it. `address' is
 * bus << 8 | device << 3 | function. A read returns `width' (1, 2 or 4) bytes in the
 * lowest bits, and all ones if no device is there. Write both or none.
 * Default: a PC's ports, or the memory that kit_pci_ecam() names. */
#if 0
uint32_t
host_pci_read(unsigned address, unsigned offset, unsigned width)
{
	(void)address;
	(void)offset;
	return 0xFFFFFFFFU >> (32 - 8 * width);
}

void
host_pci_write(unsigned address, unsigned offset, unsigned width, uint32_t value)
{
	(void)address;
	(void)offset;
	(void)width;
	(void)value;
}
#endif

/* ==== Stage 5: a disk =================================================================
 *
 * Add udi_vioblk, udi_ahci or udi_nvme to the build command. Before kit_start():
 *
 *	static unsigned char dma[1024 * 1024] __attribute__((aligned(4096)));
 *	kit_dma_memory(dma, (uintptr_t)dma, sizeof dma);
 *
 * The second argument is the address that a device uses for this memory, which is the
 * physical one on a PC. Translate it if your kernel is mapped elsewhere.
 * After kit_start(), kit_check(5). You should see: KIT 5 PASS
 */

/* ==== Stage 6: a network card =========================================================
 *
 * Add udi_em, udi_rtl8139 or udi_vionet to the build command, and kit_check(6) to your
 * kernel. You should see: KIT 6 PASS, if QEMU has -netdev user.
 */

/* ==== Later ===========================================================================
 *
 * The kit works without these. Each one replaces a shortcut, and each can be written alone.
 */

/* More memory for the heap when kit_start()'s is full: at least `size' bytes, aligned to
 * 16, that nobody else uses. Say in *got how many. Return NULL if there is none.
 * Default: NULL, and then the kit stops with "the heap is full". */
#if 0
void *
host_more_memory(size_t size, size_t *got)
{
	(void)size;
	*got = 0;
	return NULL;
}
#endif

/* Nothing to do before the time `until'. Run something else, or halt the CPU. You may return
 * early. On x86 this line halts it whenever that is safe. The number is the time between two
 * of your timer interrupts in microseconds, here for 100 Hz. The timer must already run.
 * In your idle loop call kit_idle(), as kit_poll() never comes here.
 * Default: return at once, so the kit keeps the CPU busy while it waits. */
#if 0
void
host_idle(uint64_t until)
{
	kit_cpu_halt(until, 10000);
}
#endif

/* Let interrupt `irq' through, now and again after each one. Your handler must mask it,
 * acknowledge it and call kit_irq(irq), all with interrupts off. Return 1, or 0 if this one
 * is not delivered. So you can begin with one of them.
 * Default: 0, and the kit asks the devices again and again. */
#if 0
int
host_irq_on(unsigned irq, int level)
{
	(void)irq;
	(void)level;
	return 0;
}

/* No driver uses `irq' any more. Mask it. */
void
host_irq_off(unsigned irq)
{
	(void)irq;
}
#endif
