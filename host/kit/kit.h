/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* What the kit's files share. Kernels use udikit.h only. */
#ifndef KIT_H
#define KIT_H

#include <udi_env.h>
#include "udikit.h"
#include "cpu.h"

/* messages.c. These understand udi_snprintf's formats: %u and %x are 32 bits. */
#define KIT_SAYS "udi-x kit: "
void kit_print(const char *format, ...);
void kit_stop(const char *format, ...) __attribute__((noreturn));
const char *kit_number(uint64_t value);		/* in decimal, the last four stay valid */
const char *kit_address(uint64_t value);	/* the same, in hexadecimal */

/* Every kit_* call but kit_irq() begins and ends with these. */
void kit_enter(const char *function);
void kit_leave(void);
void kit_check_variables(void);

/* defaults.c: the functions that stand in for missing ones of the kernel */
void kit_no_stop(void);
void *kit_no_memory(size_t size, size_t *got);
uint64_t kit_no_time(void);
void kit_no_idle(uint64_t until);
void *kit_no_map(uint64_t physical, size_t size);
uint32_t kit_own_pci_read(unsigned address, unsigned offset, unsigned width);
void kit_own_pci_write(unsigned address, unsigned offset, unsigned width, uint32_t value);
int kit_no_irq_on(unsigned irq, int level);
void kit_no_irq_off(unsigned irq);
/* Is the kernel's function missing, so that this one stands in for it? To a compiler, two names
 * are two functions, and clang takes `==' to be false without looking. So hide one address. */
#define KIT_MISSING(name, own)	(kit_hidden((uintptr_t)(name)) == (uintptr_t)(own))
static inline uintptr_t
kit_hidden(uintptr_t address)
{
	__asm__("" : "+r" (address));
	return address;
}
#define kit_has_time()	(!KIT_MISSING(host_time_us, kit_no_time))
void kit_print_defaults(void);
int kit_pci_reachable(void);		/* there is some way to configuration space */
uint64_t kit_pci_ecam_in_use(void);	/* its address, or 0 */
unsigned kit_pci_buses(void);

/* clock.c */
uint64_t kit_divide(uint64_t value, uint32_t by, uint32_t *rest);
uint64_t kit_now(void);			/* host_time_us(), checked */
void kit_watch_clock(void);		/* call it in every loop that waits for time */
uint64_t kit_reference_us(void);	/* the CPU's counter, or 0 */

/* heap.c */
void kit_heap_start(void *memory, size_t size);
void *kit_alloc(size_t size);		/* cleared, and stops if there is none */
void kit_free(void *memory);
void kit_check_memory(const char *from, void *memory, size_t size, unsigned align);
size_t kit_heap_used(void), kit_heap_most(void), kit_heap_size(void);
int kit_alloc_work(void);		/* 0: nothing done */
void kit_heap_give_up(void);		/* stops if a driver waits for memory */

/* loop.c. A wait is: kit_wait_begin(what); while (!done) kit_wait_turn(); */
int kit_pass(void);			/* one round of work, 0: there was none */
void kit_wait_begin(const char *what);
void kit_wait_turn(void);
int kit_wait_pass(void);		/* kit_wait_turn() in two parts, for the mappers */
void kit_wait_idle(void);

/* serial.c, disk.c and net.c, for the check */
int kit_serial_linked(void), kit_disk_linked(void), kit_net_linked(void);
const char *kit_net_driver(int card);

/* pci.c: the devices, of PCI and of kit_add_device() */
struct kit_known {
	struct kit_known *next;
	unsigned place;			/* bus << 8 | device << 3 | function, or KIT_ADDED + n */
	uint16_t vendor, device, subsystem_vendor, subsystem;
	uint8_t class_code, subclass, interface, revision;
	struct {
		uint64_t base, size;
		int ports, prefetchable;
	} reg[6];
	uint8_t irq[4];			/* 0: none */
};
#define KIT_ADDED	0x10000U
#define KIT_TEST_VENDOR	0x4b58		/* udi_ramdisk's made-up device */
#define KIT_TEST_DEVICE	0x0b10
#define kit_is_pci(d)	((d)->place < KIT_ADDED)
extern struct kit_known *kit_devices;
void kit_find_devices(void);
unsigned kit_functions(void);		/* how many PCI has */
void kit_pci_set(const struct kit_known *d, unsigned bits, unsigned clear);	/* its command register */
const char *kit_name_of(const struct kit_known *d);

/* registers.c */
void *kit_map(const struct kit_known *d, uint64_t physical, uint64_t size);
struct kit_known *kit_device_of(struct _udi_dev_node *node);

/* interrupts.c */
int kit_run_interrupts(void);
int kit_attached(void), kit_polled(void);	/* how many devices */
int kit_find_lost_interrupts(void);		/* when nothing goes on: 1 if there was one */
void kit_name_silent_interrupt(const struct kit_known *d);	/* after it was in use */
int kit_interrupt_waits(void);			/* for the next kit_pass() */

/* modules.c */
void kit_load_modules(void);
const char *kit_binding(void);			/* the module that is being started */
const char *kit_driver_of(const struct kit_known *d);
const char *kit_parent_of(const char *client);	/* the driver that a client is bound to */
/* The PCI device behind the n-th child that a client is bound to, or NULL */
const struct kit_known *kit_device_behind(const char *client, int n);
/* A driver of this interface that had a device and did not accept it, or NULL */
const char *kit_refused(const char *interface);

/* timer_module.c: a UDI driver without a device, for the check of stage 2 */
void kit_timer_start(unsigned milliseconds);
int kit_timer_done(void);

/* dma.c */
void kit_dma_start(void);
int kit_dma_has(uintptr_t start, uintptr_t end);	/* some of this memory */
size_t kit_dma_used(void), kit_dma_size(void);

#endif
