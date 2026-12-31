/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The devices: a scan of PCI, those of kit_add_device(), and the bus mapper's view of
 * both. A device that the kernel adds is a child of the bus with a made-up place. */
#include "kit.h"
#include "udi_bridgeP.h"

struct kit_known *kit_devices;
static struct kit_known *last;
static unsigned added, functions;

/* ---- devices that the kernel names ---- */

#define MAX_ADDED	16
static struct kit_known from_kernel[MAX_ADDED + 1];	/* before kit_start() there is no heap */

static void
append(struct kit_known *d)
{
	if (last == NULL)
		kit_devices = d;
	else
		last->next = d;
	last = d;
}

static struct kit_known *
add(unsigned vendor, unsigned device)
{
	struct kit_known *d = &from_kernel[added];

	d->place = KIT_ADDED + added++;
	d->vendor = d->subsystem_vendor = (uint16_t)vendor;
	d->device = d->subsystem = (uint16_t)device;
	append(d);
	return d;
}

void
kit_add_device(const struct kit_device *from)
{
	struct kit_known *d;
	const struct kit_known *other;
	const char *wrong = NULL;
	unsigned i, k;
	int any = 0;

	kit_check_variables();
	if (from == NULL)
		kit_stop("kit_add_device(NULL)");
	if (kit_heap_size() != 0)
		kit_stop("kit_add_device() must be called before kit_start().");
	if (added == MAX_ADDED)
		kit_stop("kit_add_device(): the kit has room for %u devices.", (udi_ubit32_t)MAX_ADDED);
	for (i = 0; i < 6; i++) {
		uint64_t base = from->reg[i].base;

		if (from->reg[i].size == 0)
			continue;
		any = 1;
		if (from->reg[i].ports && !KIT_PORTS)
			wrong = "this processor has no I/O ports. Set `ports' to 0";
		else if (from->reg[i].ports && base + from->reg[i].size > 0x10000)
			wrong = "I/O ports go up to 0xffff. Set `ports' to 0 for registers in memory";
		else if (!from->reg[i].ports && base == 0)
			wrong = "its registers are at address 0";
		for (other = kit_devices; other != NULL; other = other->next)
			for (k = 0; k < 6; k++)
				if (other->reg[k].size != 0 && !other->reg[k].ports == !from->reg[i].ports &&
				    base < other->reg[k].base + other->reg[k].size &&
				    other->reg[k].base < base + from->reg[i].size)
					wrong = "another device has the same registers";
	}
	if (!any)
		wrong = "it has no registers: every reg[].size is 0";
	if (wrong != NULL)
		kit_stop("kit_add_device(), device %x:%x: %s.", (udi_ubit32_t)from->vendor,
			 (udi_ubit32_t)from->device, wrong);
	d = add(from->vendor, from->device);
	for (i = 0; i < 6; i++) {
		d->reg[i].base = from->reg[i].base;
		d->reg[i].size = from->reg[i].size;
		d->reg[i].ports = from->reg[i].ports;
	}
	for (i = 0; i < 4; i++)
		d->irq[i] = from->irq[i];
}

const char *
kit_name_of(const struct kit_known *d)
{
	static char text[80];
	unsigned i;

	if (d == NULL)
		return "PCI configuration space";
	if (kit_is_pci(d)) {
		udi_snprintf(text, sizeof text, "PCI %02x:%02x.%x (%04x:%04x)",
			     (udi_ubit32_t)(d->place >> 8), (udi_ubit32_t)(d->place >> 3 & 31),
			     (udi_ubit32_t)(d->place & 7), (udi_ubit32_t)d->vendor,
			     (udi_ubit32_t)d->device);
		return text;
	}
	for (i = 0; i < 5 && d->reg[i].size == 0; i++)
		;
	udi_snprintf(text, sizeof text, "the added device %04x:%04x at %s %s", (udi_ubit32_t)d->vendor,
		     (udi_ubit32_t)d->device, d->reg[i].ports ? "port" : "address",
		     kit_address(d->reg[i].base));
	return text;
}

/* ---- the scan ---- */

unsigned kit_functions(void) { return functions; }

void
kit_pci_set(const struct kit_known *d, unsigned bits, unsigned clear)
{
	uint32_t old = host_pci_read(d->place, 4, 2), new = (old & ~clear) | bits;

	if (new != old)
		host_pci_write(d->place, 4, 2, new);
}

static void
wrong_ecam(uint32_t id)
{
	kit_stop("PCI configuration space is not at %s, the address that kit_pci_ecam() got:\n"
		 "  a device there has the number %s.", kit_address(kit_pci_ecam_in_use()),
		 kit_address(id));
}

/* A function of the kernel can be wrong in a way that makes every device look odd. */
static void
check_reads(unsigned address, uint32_t id)
{
	unsigned i;

	if ((id & 0xFFFF) == 0 && kit_pci_ecam_in_use() != 0)
		wrong_ecam(id);
	if ((id & 0xFFFF) == 0)
		kit_stop("host_pci_read(%s, 0, 4) returned %s. If no device is there, it must return\n"
			 "  0xffffffff, and no device has the vendor 0.", kit_address(address),
			 kit_address(id));
	for (i = 0; i < 4; i++) {
		uint32_t b = host_pci_read(address, i, 1), w = host_pci_read(address, i & 2, 2);

		if (b != (id >> 8 * i & 0xFF) || w != (id >> 8 * (i & 2) & 0xFFFF))
			kit_stop("host_pci_read() does not fit together at address %s: 4 bytes at 0 are %s,\n"
				 "  but the byte at %u is %s and the 2 bytes at %u are %s. A read of 1 or 2 bytes\n"
				 "  must return only those, in the lowest bits.", kit_address(address),
				 kit_address(id), (udi_ubit32_t)i, kit_address(b), (udi_ubit32_t)(i & 2),
				 kit_address(w));
	}
}

/* Each address register says how many of its bits can be set. */
static void
find_registers(struct kit_known *d)
{
	uint32_t command = host_pci_read(d->place, 4, 2);
	unsigned i, offset;

	host_pci_write(d->place, 4, 2, command & ~3U);	/* nothing answers meanwhile */
	for (i = 0; i < 6; i++) {
		uint32_t old, mask, high, high_mask;
		uint64_t size;
		unsigned n = i;

		offset = 0x10 + 4 * i;
		old = host_pci_read(d->place, offset, 4);
		host_pci_write(d->place, offset, 4, 0xFFFFFFFFU);
		mask = host_pci_read(d->place, offset, 4);
		host_pci_write(d->place, offset, 4, old);
		if (mask == 0 || mask == 0xFFFFFFFFU)
			continue;
		if (old & 1) {
			d->reg[n].ports = 1;
			d->reg[n].base = old & ~3U;
			d->reg[n].size = (~(mask & ~3U) + 1) & 0xFFFF;
			continue;
		}
		d->reg[n].prefetchable = old >> 3 & 1;
		d->reg[n].base = old & ~0xFU;
		size = 0xFFFFFFFF00000000U | (mask & ~0xFU);
		if ((old >> 1 & 3) == 2 && i < 5) {	/* 64 bits: the next one is the high half */
			offset += 4;
			high = host_pci_read(d->place, offset, 4);
			host_pci_write(d->place, offset, 4, 0xFFFFFFFFU);
			high_mask = host_pci_read(d->place, offset, 4);
			host_pci_write(d->place, offset, 4, high);
			d->reg[n].base |= (uint64_t)high << 32;
			size = (uint64_t)high_mask << 32 | (mask & ~0xFU);
			i++;
		}
		d->reg[n].size = ~size + 1;
	}
	host_pci_write(d->place, 4, 2, command);
}

static void
scan(void)
{
	unsigned bus, slot, function, address, buses = kit_pci_buses();
	uint32_t first = host_pci_read(0, 0, 4);

	for (slot = 1; slot < 32 && host_pci_read(slot << 3, 0, 4) == first; slot++)
		;
	if (slot == 32 && first != 0xFFFFFFFFU && kit_pci_ecam_in_use() != 0)
		wrong_ecam(first);
	if (slot == 32 && first != 0xFFFFFFFFU)
		kit_stop("host_pci_read() returns the same device, %s, for each of the first 32 places.\n"
			 "  Does it use `address'? It is bus << 8 | device << 3 | function.",
			 kit_address(first));

	for (bus = 0; bus < buses; bus++)
		for (slot = 0; slot < 32; slot++)
			for (function = 0; function < 8; function++) {
				uint32_t id, value;
				struct kit_known *d;
				int header;

				address = bus << 8 | slot << 3 | function;
				id = host_pci_read(address, 0, 4);
				if ((id & 0xFFFF) == 0xFFFF) {
					if (function == 0)
						break;
					continue;
				}
				check_reads(address, id);
				d = kit_alloc(sizeof *d);
				d->place = address;
				d->vendor = (uint16_t)id;
				d->device = (uint16_t)(id >> 16);
				value = host_pci_read(address, 8, 4);
				d->revision = (uint8_t)value;
				d->interface = (uint8_t)(value >> 8);
				d->subclass = (uint8_t)(value >> 16);
				d->class_code = (uint8_t)(value >> 24);
				value = host_pci_read(address, 0x2C, 4);
				d->subsystem_vendor = (uint16_t)value;
				d->subsystem = (uint16_t)(value >> 16);
				if (host_pci_read(address, 0x3D, 1) != 0)
					d->irq[0] = (uint8_t)host_pci_read(address, 0x3C, 1);
				if (d->irq[0] == 0xFF)
					d->irq[0] = 0;	/* not connected */
				header = (int)host_pci_read(address, 0x0E, 1);
				/* Nobody drives the bridge to the CPU, and memory may be behind it. So
				 * it is never switched off. */
				if ((header & 0x7F) == 0 && (d->class_code != 6 || d->subclass != 0))
					find_registers(d);
				append(d);
				functions++;
				if (function == 0 && !(header & 0x80))
					break;
			}
}

void
kit_find_devices(void)
{
	(void)add(KIT_TEST_VENDOR, KIT_TEST_DEVICE);
	if (kit_pci_reachable())
		scan();
}

/* ---- the bus mapper asks for one after the other ---- */

udi_boolean_t
osdep_enumerate_pci(bridge_mapper_child_data_t *child, udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	static struct kit_known *next;
	struct kit_known *d;

	(void)cb;
	if (level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
		next = kit_devices;
	else if (level != UDI_ENUMERATE_NEXT)
		return FALSE;
	if ((d = next) == NULL)
		return FALSE;
	next = d->next;
	child->pci_vendor_id = d->vendor;
	child->pci_device_id = d->device;
	child->pci_revision_id = d->revision;
	child->pci_prog_if = d->interface;
	child->pci_sub_class = d->subclass;
	child->pci_base_class = d->class_code;
	child->pci_subsystem_vendor_id = d->subsystem_vendor;
	child->pci_subsystem_id = d->subsystem;
	child->pci_unit_address = d->place;
	child->pci_slot = d->place >> 3 & 31;
	child->osinfo.device = d;
	return TRUE;
}

/* The device of a node, or NULL if a driver made the node */
struct kit_known *
kit_device_of(struct _udi_dev_node *node)
{
	struct kit_known *d = node->node_osinfo.device;
	udi_queue_t *e, *next;

	if (d != NULL)
		return d;
	UDI_QUEUE_FOREACH(&node->attribute_list, e, next) {
		_udi_node_attr_entry_t *a = (_udi_node_attr_entry_t *)e;

		if (a->value_size == 4 && udi_strcmp(a->name, "pci_unit_address") == 0)
			for (d = kit_devices; d != NULL; d = d->next)
				if (d->place == UDI_ATTR32_GET((udi_ubit8_t *)a->value))
					return node->node_osinfo.device = d;
	}
	return NULL;
}
