/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* kit_start(), and the rules that hold for every call of the kit. */
#include "kit.h"

#define STARTED	0x4B495421U
static unsigned started;
static const char *running;		/* the kit_* function that is on the stack */

/* Boot code that does not clear .bss, or a loader that leaves out .data, breaks things
 * long after it. These two say it at once. */
static unsigned char zeros[256];
static volatile unsigned magic = STARTED;

void
kit_check_variables(void)
{
	unsigned i;

	if (magic != STARTED)
		kit_stop("the kit's variables do not have their values. Your kernel's .data section was\n"
			 "  not loaded, or something wrote over it.");
	for (i = 0; i < sizeof zeros; i++)
		if (((volatile unsigned char *)zeros)[i] != 0)
			break;
	if (i < sizeof zeros || (started != 0 && started != STARTED))
		kit_stop("the kit's variables are not 0 at the start. Your boot code must clear the .bss\n"
			 "  section of your kernel, all of it, before it calls C.");
}

void
kit_enter(const char *function)
{
	if (started != STARTED)
		kit_stop("%s() was called before kit_start().", function);
	if (running != NULL)
		kit_stop("%s() was called while %s() was still running.\n"
			 "  Only one at a time: not from an interrupt handler, not from a host_* function,\n"
			 "  and with several threads, take a lock around every kit_* call.",
			 function, running);
	running = function;
}

void kit_leave(void) { running = NULL; }

void
kit_print_defaults(void)
{
	int none = 1;

#define SAY(name, own)	if (KIT_MISSING(name, own)) { kit_print(" " #name); none = 0; }
	kit_print(", defaults:");
	SAY(host_stop, kit_no_stop)
	SAY(host_more_memory, kit_no_memory)
	SAY(host_time_us, kit_no_time)
	SAY(host_idle, kit_no_idle)
	SAY(host_map, kit_no_map)
	SAY(host_pci_read, kit_own_pci_read)
	SAY(host_pci_write, kit_own_pci_write)
	SAY(host_irq_on, kit_no_irq_on)
	SAY(host_irq_off, kit_no_irq_off)
	kit_print(none ? " none\n" : "\n");
	if (KIT_MISSING(host_pci_read, kit_own_pci_read) !=
	    KIT_MISSING(host_pci_write, kit_own_pci_write))
		kit_stop("host_pci_read() and host_pci_write() belong together: write both or none.");
}

unsigned
kit_start(void *memory, size_t size)
{
	const struct kit_known *d;
	unsigned with_driver = 0;

	kit_check_variables();
	if (started == STARTED)
		kit_stop("kit_start() was called twice.");
	started = STARTED;
	kit_enter("kit_start");
	kit_print(KIT_SAYS "heap %s KiB", kit_number(size >> 10));
	kit_print_defaults();
	kit_heap_start(memory, size);
	kit_find_devices();
	kit_dma_start();
	_udi_alloc_init();
	_udi_MA_init();
	kit_load_modules();
	for (d = kit_devices; d != NULL; d = d->next)
		if (d->vendor != KIT_TEST_VENDOR && kit_driver_of(d) != NULL)
			with_driver++;
	kit_print(KIT_SAYS "started, %u devices with a driver, %s KiB of the heap in use\n",
		  (udi_ubit32_t)with_driver, kit_number((kit_heap_used() + 1023) >> 10));
	kit_leave();
	return with_driver;
}
