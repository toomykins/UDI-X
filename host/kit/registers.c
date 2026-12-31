/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The registers of devices: in memory, at I/O ports and in PCI configuration space.
 * env/common runs the drivers' register lists. This is what touches the device. */
#include "kit.h"

void osdep_pio_fence(void) { cpu_fence(); }

/* Only for short waits, which a driver has inside a register list */
void
osdep_pio_delay(udi_ubit32_t usec)
{
	uint64_t end = kit_now() + usec;

	/* Now can be the end of a microsecond, so wait for one more. */
	while (kit_now() <= end)
		kit_watch_clock();
}

/* ---- memory ---- */

struct mapping { struct mapping *next; uint64_t physical, size; char *address; };

void *
kit_map(const struct kit_known *d, uint64_t physical, uint64_t size)
{
	static struct mapping *mappings;
	struct mapping *m;
	void *address;

	for (m = mappings; m != NULL; m = m->next)
		if (physical >= m->physical && physical - m->physical <= m->size &&
		    size <= m->size - (physical - m->physical))
			return m->address + (size_t)(physical - m->physical);
	if (KIT_MISSING(host_map, kit_no_map))
		kit_stop("host_map() is missing. %s has %s bytes of registers at %s.\n"
			 "  Write that function in your kernel: see stage 4 in udikit.h.",
			 kit_name_of(d), kit_number(size), kit_address(physical));
	address = host_map(physical, (size_t)size);
	if (address == NULL)
		kit_stop("host_map(%s, %s) returned NULL. %s has its registers there.",
			 kit_address(physical), kit_number(size), kit_name_of(d));
	if (((uintptr_t)address & 0xFFF) != (physical & 0xFFF))
		kit_stop("host_map(%s, %s) returned %s. The last three digits must be the same:\n"
			 "  the kit asks for an address, not for a page.", kit_address(physical),
			 kit_number(size), kit_address((uintptr_t)address));
	m = kit_alloc(sizeof *m);
	m->physical = physical;
	m->size = size;
	m->address = address;
	m->next = mappings;
	mappings = m;
	return address;
}

/* ---- one access of up to 32 bytes, in the device's order: little-endian ---- */

typedef void access_t(const osdep_pio_t *where, udi_ubit32_t offset, udi_ubit8_t *b,
		      udi_size_t size, int write);

static uint32_t
get(const udi_ubit8_t *b, udi_size_t size)
{
	uint32_t v = 0;

	while (size--)
		v = v << 8 | b[size];
	return v;
}

static void
put(udi_ubit8_t *b, udi_size_t size, uint32_t v)
{
	for (; size--; v >>= 8)
		*b++ = (udi_ubit8_t)v;
}

static void
in_memory(const osdep_pio_t *where, udi_ubit32_t offset, udi_ubit8_t *b, udi_size_t size, int write)
{
	uintptr_t a = where->address + offset;
	udi_size_t i;

	cpu_register_barrier();
	if (size == 1) {
		if (write)
			*(volatile uint8_t *)a = b[0];
		else
			b[0] = *(volatile uint8_t *)a;
	} else if (size == 2) {
		if (write)
			*(volatile uint16_t *)a = (uint16_t)get(b, 2);
		else
			put(b, 2, *(volatile uint16_t *)a);
	} else if (size == 8 && sizeof(long) == 8 && (a & 7) == 0) {
		/* In one piece: some registers do not take two halves. */
		uint64_t v;

		if (write) {
			v = get(b, 4) | (uint64_t)get(b + 4, 4) << 32;
			*(volatile uint64_t *)a = v;
		} else {
			v = *(volatile uint64_t *)a;
			put(b, 4, (uint32_t)v);
			put(b + 4, 4, (uint32_t)(v >> 32));
		}
	} else {
		for (i = 0; i < size; i += 4) {
			if (write)
				*(volatile uint32_t *)(a + i) = get(b + i, 4);
			else
				put(b + i, 4, *(volatile uint32_t *)(a + i));
		}
	}
	cpu_register_barrier();
}

#if KIT_PORTS
static void
at_ports(const osdep_pio_t *where, udi_ubit32_t offset, udi_ubit8_t *b, udi_size_t size, int write)
{
	udi_size_t i, width = size < 4 ? size : 4;

	for (i = 0; i < size; i += width) {
		uint16_t port = (uint16_t)(where->address + offset + i);

		if (write) {
			uint32_t v = get(b + i, width);

			if (width == 1)
				cpu_out8(port, (uint8_t)v);
			else if (width == 2)
				cpu_out16(port, (uint16_t)v);
			else
				cpu_out32(port, v);
		} else {
			put(b + i, width, width == 1 ? cpu_in8(port) :
			    width == 2 ? cpu_in16(port) : cpu_in32(port));
		}
	}
}
#endif

static void
in_configuration(const osdep_pio_t *where, udi_ubit32_t offset, udi_ubit8_t *b, udi_size_t size,
		 int write)
{
	udi_size_t i, width = size < 4 ? size : 4;
	unsigned at = (unsigned)where->address + offset;

	for (i = 0; i < size; i += width) {
		if (write)
			host_pci_write(where->place, at + (unsigned)i, (unsigned)width, get(b + i, width));
		else
			put(b + i, width, host_pci_read(where->place, at + (unsigned)i, (unsigned)width));
	}
}

/* ---- what the interpreter of the register lists calls ---- */

static void
turn_around(udi_ubit8_t *b, udi_size_t size)
{
	udi_size_t i;

	for (i = 0; i < size / 2; i++) {
		udi_ubit8_t t = b[i];

		b[i] = b[size - 1 - i];
		b[size - 1 - i] = t;
	}
}

static void
transfer(access_t *access, int wide, int write, udi_ubit32_t offset, void *data, udi_size_t size,
	 _udi_pio_handle_t *pio)
{
	udi_ubit8_t b[32];

	_OSDEP_ASSERT(size <= pio->length && offset <= pio->length - size);
	if (pio->pace)
		osdep_pio_delay(pio->pace);
	if (write) {
		udi_memcpy(b, data, size);
		if (pio->flags & _UDI_PIO_DO_SWAP)
			turn_around(b, size);
		access(&pio->pio_osinfo, offset, b, size, 1);
		return;
	}
	access(&pio->pio_osinfo, offset, b, size, 0);
	if (pio->flags & _UDI_PIO_DO_SWAP)
		turn_around(b, size);
	if (wide && size <= sizeof(_OSDEP_PIO_LONGEST_UTYPE)) {
		/* the interpreter wants a whole register of its own */
		_OSDEP_PIO_LONGEST_UTYPE v = 0;
		udi_size_t i;

		for (i = size; i-- > 0;)
			v = v << 8 | b[i];
		*(_OSDEP_PIO_LONGEST_UTYPE *)data = v;
	} else {
		udi_memcpy(data, b, size);
	}
}

#define OPERATIONS(space)								\
static void space##_wide(udi_ubit32_t o, void *d, udi_size_t s, _udi_pio_handle_t *p)	\
	{ transfer(space, 1, 0, o, d, s, p); }						\
static void space##_read(udi_ubit32_t o, void *d, udi_size_t s, _udi_pio_handle_t *p)	\
	{ transfer(space, 0, 0, o, d, s, p); }						\
static void space##_write(udi_ubit32_t o, void *d, udi_size_t s, _udi_pio_handle_t *p)	\
	{ transfer(space, 0, 1, o, d, s, p); }						\
static _udi_pops_t space##_operations = {						\
	{ { space##_wide, space##_wide, space##_wide, space##_wide, space##_wide, space##_wide }, \
	  { space##_write, space##_write, space##_write, space##_write, space##_write, space##_write } }, \
	{ { space##_read, space##_read, space##_read, space##_read, space##_read, space##_read }, \
	  { space##_write, space##_write, space##_write, space##_write, space##_write, space##_write } } }

OPERATIONS(in_memory);
OPERATIONS(in_configuration);
#if KIT_PORTS
OPERATIONS(at_ports);
#endif

/* udi_pio_map(). The register set is one of the device's six, or configuration space. The
 * kit turns the device's answers and its DMA on, as no UDI driver may do that itself. */
void
osdep_pio_map(void *handle, struct _udi_dev_node *node)
{
	_udi_pio_handle_t *pio = handle;
	struct kit_known *d = kit_device_of(node);
	udi_ubit32_t set = pio->regset_idx;

	_OSDEP_ASSERT(d != NULL && "a driver asks for registers, but its parent is no device");
	pio->pio_osinfo.place = d->place;
	if (set == UDI_PCI_CONFIG_SPACE && kit_is_pci(d)) {
		_OSDEP_ASSERT(pio->length <= 4096 && pio->offset <= 4096 - pio->length);
		pio->pio_osinfo.address = pio->offset;
		pio->address_type = _UDI_PIO_CFG_SPACE;
		pio->pio_ops = &in_configuration_operations;
		return;
	}
	if (set > UDI_PCI_BAR_5 || d->reg[set].size == 0)
		kit_stop("the driver of %s wants register set %u, which the device does not have.%s",
			 kit_name_of(d), set, kit_is_pci(d) ? "" :
			 "\n  Look at reg[] in what your kernel gave to kit_add_device().");
	if (pio->length > d->reg[set].size || pio->offset > d->reg[set].size - pio->length)
		kit_stop("the driver of %s wants %u bytes at %u of register set %u, which has only %s.%s",
			 kit_name_of(d), (udi_ubit32_t)pio->length, (udi_ubit32_t)pio->offset, set,
			 kit_number(d->reg[set].size), kit_is_pci(d) ? "" :
			 "\n  Look at reg[] in what your kernel gave to kit_add_device().");
	if (d->reg[set].base == 0)
		kit_stop("%s has no address for its register set %u: no firmware gave it one.",
			 kit_name_of(d), set);
	if (kit_is_pci(d))
		kit_pci_set(d, 4U | (d->reg[set].ports ? 1U : 2U), 0);
#if KIT_PORTS
	if (d->reg[set].ports) {
		pio->pio_osinfo.address = (unsigned long)d->reg[set].base + pio->offset;
		pio->address_type = _UDI_PIO_IO_SPACE;
		pio->pio_ops = &at_ports_operations;
		return;
	}
#else
	if (d->reg[set].ports)
		kit_stop("%s has its registers at I/O ports, and this processor has none.", kit_name_of(d));
#endif
	pio->pio_osinfo.address = (unsigned long)kit_map(d, d->reg[set].base, d->reg[set].size) + pio->offset;
	pio->address_type = _UDI_PIO_MEM_SPACE;
	pio->pio_ops = &in_memory_operations;
}
