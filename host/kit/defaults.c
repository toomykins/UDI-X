/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What happens if the kernel leaves out a function of udikit.h. Each default works, or it
 * stops with a message that names the function. host_write() has none on purpose: the
 * linker then says that it is missing. */
#include "kit.h"

#define DEFAULT(result, name, arguments, own) \
	extern result name arguments __attribute__((weak, alias(#own)))

DEFAULT(void, host_stop, (void), kit_no_stop);
DEFAULT(void *, host_more_memory, (size_t, size_t *), kit_no_memory);
DEFAULT(uint64_t, host_time_us, (void), kit_no_time);
DEFAULT(void, host_idle, (uint64_t), kit_no_idle);
DEFAULT(void *, host_map, (uint64_t, size_t), kit_no_map);
DEFAULT(uint32_t, host_pci_read, (unsigned, unsigned, unsigned), kit_own_pci_read);
DEFAULT(void, host_pci_write, (unsigned, unsigned, unsigned, uint32_t), kit_own_pci_write);
DEFAULT(int, host_irq_on, (unsigned, int), kit_no_irq_on);
DEFAULT(void, host_irq_off, (unsigned), kit_no_irq_off);

void
kit_no_stop(void)
{
	for (;;)
		cpu_pause();
}

void *
kit_no_memory(size_t size, size_t *got)
{
	(void)size;
	(void)got;
	return NULL;
}

uint64_t
kit_no_time(void)
{
	const char *busy = kit_binding();

	kit_stop("host_time_us() is missing, and %s needs the time.\n"
		 "  Write that function in your kernel: see stage 2 in udikit.h.",
		 busy ? busy : "this call");
}

void kit_no_idle(uint64_t until) { (void)until; }

/* registers.c stops before it comes to this. */
void *
kit_no_map(uint64_t physical, size_t size)
{
	(void)physical;
	(void)size;
	return NULL;
}

int
kit_no_irq_on(unsigned irq, int level)
{
	(void)irq;
	(void)level;
	return 0;
}

void kit_no_irq_off(unsigned irq) { (void)irq; }

/* ---- PCI configuration space: kit_pci_ecam()'s memory, or else a PC's ports ---- */

#define BUS_SIZE	(1UL << 20)
static struct { uint64_t physical; unsigned buses; char *mapped[256]; } ecam;

void
kit_pci_ecam(uint64_t physical, unsigned buses)
{
	if (physical == 0 || (physical & (BUS_SIZE - 1)) != 0 || buses == 0 || buses > 256)
		kit_stop("kit_pci_ecam(%s, %u): the address must be that of bus 0, a multiple of 1 MiB,\n"
			 "  and there are 1 to 256 buses.", kit_address(physical), (udi_ubit32_t)buses);
	ecam.physical = physical;
	ecam.buses = buses;
}

int
kit_pci_reachable(void)
{
	return KIT_PORTS || ecam.buses != 0 || !KIT_MISSING(host_pci_read, kit_own_pci_read);
}

uint64_t
kit_pci_ecam_in_use(void)
{
	return KIT_MISSING(host_pci_read, kit_own_pci_read) ? ecam.physical : 0;
}

unsigned
kit_pci_buses(void)
{
	return ecam.buses != 0 ? ecam.buses : 256;
}

static volatile void *
ecam_register(unsigned address, unsigned offset)
{
	unsigned bus = address >> 8;

	if (bus >= ecam.buses || offset >= 4096)
		return NULL;
	if (ecam.mapped[bus] == NULL)
		ecam.mapped[bus] = kit_map(NULL, ecam.physical + (uint64_t)bus * BUS_SIZE, BUS_SIZE);
	return ecam.mapped[bus] + ((address & 0xFF) << 12) + offset;
}

uint32_t
kit_own_pci_read(unsigned address, unsigned offset, unsigned width)
{
	const uint32_t nothing = 0xFFFFFFFFU >> (32 - 8 * width);

	if (ecam.buses != 0) {
		volatile void *p = ecam_register(address, offset);

		return p == NULL ? nothing : width == 1 ? *(volatile uint8_t *)p :
		       width == 2 ? *(volatile uint16_t *)p : *(volatile uint32_t *)p;
	}
#if KIT_PORTS
	if (offset < 256) {
		uint16_t port = (uint16_t)(0xCFC + (offset & 3));

		cpu_out32(0xCF8, 0x80000000U | address << 8 | (offset & 0xFC));
		return width == 1 ? cpu_in8(port) : width == 2 ? cpu_in16(port) : cpu_in32(port);
	}
#endif
	return nothing;
}

void
kit_own_pci_write(unsigned address, unsigned offset, unsigned width, uint32_t value)
{
	if (ecam.buses != 0) {
		volatile void *p = ecam_register(address, offset);

		if (p == NULL)
			return;
		if (width == 1)
			*(volatile uint8_t *)p = (uint8_t)value;
		else if (width == 2)
			*(volatile uint16_t *)p = (uint16_t)value;
		else
			*(volatile uint32_t *)p = value;
		cpu_register_barrier();
		return;
	}
#if KIT_PORTS
	if (offset < 256) {
		uint16_t port = (uint16_t)(0xCFC + (offset & 3));

		cpu_out32(0xCF8, 0x80000000U | address << 8 | (offset & 0xFC));
		if (width == 1)
			cpu_out8(port, (uint8_t)value);
		else if (width == 2)
			cpu_out16(port, (uint16_t)value);
		else
			cpu_out32(port, value);
	}
#endif
}
