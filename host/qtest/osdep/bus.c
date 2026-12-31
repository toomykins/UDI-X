/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The two buses: the platform devices the test describes, and PCI functions
 * found through the board's host bridge. PCI has no firmware here, so this
 * file also numbers the buses and assigns the BARs.
 */
#include <stdio.h>
#include <string.h>
#include "host.h"

#define MAX_CHILDREN 32
#define MAX_FUNCTIONS 16

static struct qt_child children[MAX_CHILDREN];
static unsigned long interrupts[MAX_CHILDREN];
static unsigned n_children;
static struct qt_pci_function functions[MAX_FUNCTIONS];
static unsigned n_functions;
static bool irqs_held;

static struct {
	const struct qt_child *child;
	unsigned regset, count, skip;
	uint32_t offset, value;
} injections[8];
static unsigned latest;				/* the injection that was added last */
#define N_INJECTIONS (sizeof injections / sizeof *injections)

/* ---- configuration space ------------------------------------------------- */

uint32_t qt_ecam_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width)
{
	return (uint32_t)qt_read(h->config + ((uint64_t)bdf << 12 | off), width, QT_LITTLE);
}

void qt_ecam_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v)
{
	qt_write(h->config + ((uint64_t)bdf << 12 | off), width, QT_LITTLE, v);
}

uint32_t qt_linear_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width)
{
	return (uint32_t)qt_read(h->config + (bdf << 8 | off), width, QT_LITTLE);
}

void qt_linear_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v)
{
	qt_write(h->config + (bdf << 8 | off), width, QT_LITTLE, v);
}

static uint32_t pair_address(unsigned bdf, unsigned off)
{
	return 0x80000000u | bdf << 8 | (off & 0xfc);
}

uint32_t qt_pair_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width)
{
	qt_write(h->config, 4, QT_LITTLE, pair_address(bdf, off));
	return (uint32_t)qt_read(h->data + (off & 3), width, QT_LITTLE);
}

void qt_pair_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v)
{
	qt_write(h->config, 4, QT_LITTLE, pair_address(bdf, off));
	qt_write(h->data + (off & 3), width, QT_LITTLE, v);
}

uint32_t qt_port_pair_read(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width)
{
	qt_out((unsigned)h->config, 4, pair_address(bdf, off));
	return qt_in((unsigned)h->data + (off & 3), width);
}

void qt_port_pair_write(const struct qt_pci_host *h, unsigned bdf, unsigned off, unsigned width, uint32_t v)
{
	qt_out((unsigned)h->config, 4, pair_address(bdf, off));
	qt_out((unsigned)h->data + (off & 3), width, v);
}

uint32_t qt_pci_read(unsigned bdf, unsigned off, unsigned width)
{
	return BOARD->pci->read(BOARD->pci, bdf, off, width);
}

void qt_pci_write(unsigned bdf, unsigned off, unsigned width, uint32_t value)
{
	BOARD->pci->write(BOARD->pci, bdf, off, width, value);
}

/* ---- PCI enumeration ------------------------------------------------------------ */

static uint64_t next_mem, next_io;
static unsigned last_bus;

/* The next free address of a window, or 0 for a BAR that does not fit. That is
 * fatal only if a driver maps it. */
static uint64_t assign(uint64_t *next, const struct qt_window *w, uint64_t size)
{
	uint64_t at = (*next + size - 1) & ~(size - 1);

	if (at + size > w->bus + w->size)
		return 0;
	*next = at + size;
	return at;
}

static void size_bars(struct qt_pci_function *f)
{
	const struct qt_pci_host *h = BOARD->pci;
	unsigned i;

	for (i = 0; i < 6; i++) {
		unsigned off = 0x10 + 4 * i, at = i;
		uint32_t old = qt_pci_read(f->bdf, off, 4), low, high = 0xffffffff;
		uint64_t size;
		bool io = old & 1, wide = !io && (old & 6) == 4;

		qt_pci_write(f->bdf, off, 4, 0xffffffff);
		low = qt_pci_read(f->bdf, off, 4);
		if (wide) {
			qt_pci_write(f->bdf, off + 4, 4, 0xffffffff);
			high = qt_pci_read(f->bdf, off + 4, 4);
			i++;
		}
		low &= io ? 0xfffffffcu : 0xfffffff0u;
		if (!low && (!wide || !high))
			continue;
		if (io)
			low |= 0xffff0000u;	/* the upper half may read as zero */
		size = ~((uint64_t)high << 32 | low) + 1;
		f->bar[at].size = size;
		f->bar[at].io = io;
		f->bar[at].base = io ? assign(&next_io, &h->io, size) : assign(&next_mem, &h->mem, size);
		if (!f->bar[at].base)
			printf("pci: no room for BAR %u, 0x%llx bytes\n", at, (unsigned long long)size);
		qt_pci_write(f->bdf, off, 4, (uint32_t)f->bar[at].base);
		if (wide)
			qt_pci_write(f->bdf, off + 4, 4, (uint32_t)(f->bar[at].base >> 32));
	}
}

static void scan_bus(unsigned bus, unsigned root_slot);

/* A PCI bridge: number the bus behind it, scan that, then open the windows to
 * what was assigned there. */
static void scan_bridge(unsigned bdf, unsigned root_slot)
{
	const struct qt_pci_host *h = BOARD->pci;
	uint64_t mem = next_mem = (next_mem + 0xfffff) & ~0xfffffull;
	uint64_t io = next_io = (next_io + 0xfff) & ~0xfffull;
	unsigned bus = ++last_bus;

	qt_pci_write(bdf, 0x18, 4, bdf >> 8 | bus << 8 | 0xff0000);
	scan_bus(bus, root_slot);
	qt_pci_write(bdf, 0x1a, 1, last_bus);
	next_mem = (next_mem + 0xfffff) & ~0xfffffull;
	next_io = (next_io + 0xfff) & ~0xfffull;
	/* limit < base closes a window */
	qt_pci_write(bdf, 0x20, 4, next_mem == mem ? 0x0000fff0 :
		     (uint32_t)(mem >> 16 & 0xfff0) | (uint32_t)((next_mem - 1) & 0xfff00000));
	qt_pci_write(bdf, 0x24, 4, 0x0000fff0);
	if (h->io.size) {
		qt_pci_write(bdf, 0x1c, 2, next_io == io ? 0x00f0 :
			     (uint32_t)(io >> 8 & 0xf0) | (uint32_t)((next_io - 1) & 0xf000));
		qt_pci_write(bdf, 0x30, 4, (uint32_t)(io >> 16) | (uint32_t)((next_io - 1) & 0xffff0000));
	}
	qt_pci_write(bdf, 0x04, 2, 7);
}

static void scan_function(unsigned bdf, unsigned root_slot)
{
	struct qt_pci_function *f = &functions[n_functions];
	uint32_t class = qt_pci_read(bdf, 0x08, 4);
	int line;

	if ((qt_pci_read(bdf, 0x0e, 1) & 0x7f) == 1) {
		scan_bridge(bdf, root_slot);
		return;
	}
	if (class >> 16 == 0x0600)
		return;				/* the host bridge itself */
	if (n_functions == MAX_FUNCTIONS)
		qt_fatal("more than %d PCI functions", MAX_FUNCTIONS);
	n_functions++;
	f->bdf = bdf;
	f->vendor = (uint16_t)qt_pci_read(bdf, 0x00, 2);
	f->device = (uint16_t)qt_pci_read(bdf, 0x02, 2);
	f->class = (uint8_t)(class >> 24);
	f->subclass = (uint8_t)(class >> 16);
	f->interface = (uint8_t)(class >> 8);
	f->revision = (uint8_t)class;
	f->subvendor = (uint16_t)qt_pci_read(bdf, 0x2c, 2);
	f->subdevice = (uint16_t)qt_pci_read(bdf, 0x2e, 2);
	f->pin = (uint8_t)qt_pci_read(bdf, 0x3d, 1);
	size_bars(f);
	if (f->pin && f->pin <= 4 && BOARD->pci->line) {
		line = BOARD->pci->line(root_slot, f->pin);
		if (line >= 0)
			f->irq = (struct qt_irq)QT_LINE((unsigned)line);
	} else if (f->pin) {
		f->irq.kind = QT_IRQ_REGISTER;	/* see qt_irq_asserted */
	}
	printf("pci: %02x:%02x.%x %04x:%04x class %02x%02x%02x\n", bdf >> 8, bdf >> 3 & 31, bdf & 7,
	       f->vendor, f->device, f->class, f->subclass, f->interface);
}

static void scan_bus(unsigned bus, unsigned root_slot)
{
	unsigned slot, fn;

	for (slot = 0; slot < 32; slot++)
		for (fn = 0; fn < 8; fn++) {
			unsigned bdf = bus << 8 | slot << 3 | fn;
			uint32_t id = qt_pci_read(bdf, 0, 2);

			if (id != 0xffff && id != 0)
				scan_function(bdf, bus ? root_slot : slot);
			else if (!fn)
				break;
			if (!fn && !(qt_pci_read(bdf, 0x0e, 1) & 0x80))
				break;
		}
}

/* ---- children --------------------------------------------------------------------- */

static struct qt_child *add_child(void)
{
	if (n_children == MAX_CHILDREN)
		qt_fatal("more than %d devices", MAX_CHILDREN);
	return &children[n_children++];
}

void qt_bus_start(void)
{
	const struct qt_device *const *d;
	unsigned i;

	for (d = qt_case->devices; d && *d; d++)
		add_child()->device = *d;
	if (!BOARD->pci)
		return;
	next_mem = BOARD->pci->mem.bus;
	next_io = BOARD->pci->io.bus;
	scan_bus(0, 0);
	for (i = 0; i < n_functions; i++)
		add_child()->function = &functions[i];
}

const struct qt_child *qt_child(unsigned index)
{
	return index < n_children ? &children[index] : NULL;
}

const char *qt_child_name(const struct qt_child *c)
{
	static char name[16];

	if (c->device)
		return c->device->name;
	snprintf(name, sizeof name, "%02x:%02x.%x", c->function->bdf >> 8, c->function->bdf >> 3 & 31,
		 c->function->bdf & 7);
	return name;
}

static const struct qt_child *named(const char *name)
{
	unsigned i;

	for (i = 0; i < n_children; i++)
		if (!strcmp(qt_child_name(&children[i]), name))
			return &children[i];
	qt_fatal("no device %s", name);
}

int64_t qt_child_dma_offset(const struct qt_child *c)
{
	return c->function ? BOARD->pci->dma_offset : BOARD->dma_offset;
}

int qt_map(const struct qt_child *c, unsigned regset, struct qt_mapping *m)
{
	const struct qt_pci_host *h = BOARD->pci;

	memset(m, 0, sizeof *m);
	m->child = c;
	m->regset = regset;
	if (c->device) {
		if (regset < QT_MAX_REGS)
			m->range = c->device->regs[regset];
		else if (regset >= 16 && regset < 16 + QT_MAX_PORTS)
			m->range = c->device->ports[regset - 16];
		m->port = regset >= 16;
	} else if (regset == 255) {		/* UDI_PCI_CONFIG_SPACE */
		m->config = true;
		m->range.size = 256;
	} else if (regset < 6 && c->function->bar[regset].size) {
		const struct qt_window *w = c->function->bar[regset].io ? &h->io : &h->mem;
		uint32_t command = qt_pci_read(c->function->bdf, 4, 2);

		if (!c->function->bar[regset].base)
			qt_fatal("BAR %u of %s did not fit the PCI window", regset, qt_child_name(c));

		/* Drivers leave the command register to the bus. */
		command |= 4 | (c->function->bar[regset].io ? 1 : 2);
		qt_pci_write(c->function->bdf, 4, 2, command);
		m->port = c->function->bar[regset].io && h->io_ports;
		m->range.base = w->cpu + (c->function->bar[regset].base - w->bus);
		m->range.size = (uint32_t)c->function->bar[regset].size;
	}
	return m->range.size ? 0 : -1;
}

static void reverse(uint8_t *bytes, unsigned width)
{
	unsigned i;

	for (i = 0; i < width / 2; i++) {
		uint8_t t = bytes[i];

		bytes[i] = bytes[width - 1 - i];
		bytes[width - 1 - i] = t;
	}
}

void qt_mapped_access(const struct qt_mapping *m, uint32_t offset, uint8_t *bytes, unsigned width, bool write)
{
	unsigned i;

	if (m->range.widths && !(m->range.widths & width))
		qt_fatal("%s: %u-byte %s at register set %u offset 0x%x, which the device does not take",
			 qt_child_name(m->child), width, write ? "write" : "read", m->regset, offset);
	if (m->config) {
		uint32_t v = 0;

		if (write) {
			for (i = 0; i < width; i++)
				v |= (uint32_t)bytes[i] << 8 * i;
			qt_pci_write(m->child->function->bdf, offset, width, v);
			return;
		}
		v = qt_pci_read(m->child->function->bdf, offset, width);
		for (i = 0; i < width; i++)
			bytes[i] = (uint8_t)(v >> 8 * i);
		return;
	}
	if (m->range.extra && write)
		m->range.extra(offset, bytes, width, true);
	if (m->range.swapped && write)
		reverse(bytes, width);
	qt_bus_access(m->range.base + offset, m->port, bytes, width, write);
	if (m->range.swapped && !write)
		reverse(bytes, width);
	if (m->range.extra && !write)
		m->range.extra(offset, bytes, width, false);
}

/* ---- injected reads ---------------------------------------------------------------- */

void qt_inject(const char *device, unsigned regset, uint32_t offset, uint32_t value, unsigned count)
{
	memset(injections, 0, sizeof injections);
	qt_inject_also(device, regset, offset, value, count);
}

void qt_inject_also(const char *device, unsigned regset, uint32_t offset, uint32_t value, unsigned count)
{
	unsigned i;

	for (i = 0; injections[i].count; i++)
		if (i == N_INJECTIONS - 1)
			qt_fatal("too many injections");
	injections[i].child = named(device);
	injections[i].regset = regset;
	injections[i].offset = offset;
	injections[i].value = value;
	injections[i].count = count;
	injections[i].skip = 0;
	latest = i;
}

void qt_inject_skip(unsigned reads) { injections[latest].skip = reads; }

unsigned qt_injections_left(void)
{
	unsigned i, n = 0;

	for (i = 0; i < N_INJECTIONS; i++)
		n += injections[i].count;
	return n;
}

bool qt_injected(const struct qt_mapping *m, uint32_t offset, uint32_t *value)
{
	unsigned i;

	for (i = 0; i < N_INJECTIONS; i++)
		if (injections[i].count && m->child == injections[i].child && m->regset == injections[i].regset &&
		    offset == injections[i].offset) {
			if (injections[i].skip) {
				injections[i].skip--;
				return false;
			}
			injections[i].count--;
			*value = injections[i].value;
			return true;
		}
	return false;
}

/* ---- recorded writes --------------------------------------------------------------- */

static struct {
	const struct qt_child *child;
	unsigned regset;
	uint32_t offset;
	uint8_t *bytes;
	size_t size, count;
} record;

void qt_record(const char *device, unsigned regset, uint32_t offset, uint8_t *bytes, size_t size)
{
	record.child = named(device);
	record.regset = regset;
	record.offset = offset;
	record.bytes = bytes;
	record.size = size;
	record.count = 0;
}

size_t qt_recorded(void)
{
	record.child = NULL;
	return record.count;
}

void qt_written(const struct qt_mapping *m, uint32_t offset, uint8_t low)
{
	if (record.child == NULL || m->child != record.child || m->regset != record.regset || offset != record.offset)
		return;
	if (record.count < record.size)
		record.bytes[record.count] = low;
	record.count++;
}

/* ---- interrupts ---------------------------------------------------------------------- */

const struct qt_irq *qt_child_irq(const struct qt_child *c, unsigned index)
{
	const struct qt_irq *irq = NULL;

	if (c->device && index < QT_MAX_IRQS)
		irq = &c->device->irqs[index];
	else if (c->function && index == 0)
		irq = &c->function->irq;
	return irq && irq->kind != QT_IRQ_NONE ? irq : NULL;
}

bool qt_irq_asserted(const struct qt_child *c, const struct qt_irq *irq)
{
	if (irqs_held || qt_fault("no-interrupts"))
		return false;
	switch (irq->kind) {
	case QT_IRQ_LINE:
		return irq->edge ? qt_line_edge(irq->line) : qt_line_level(irq->line);
	case QT_IRQ_REGISTER:
		if (c->function)		/* pending, and INTx not disabled */
			return qt_pci_read(c->function->bdf, 6, 2) & 8 &&
			       !(qt_pci_read(c->function->bdf, 4, 2) & 0x400);
		return qt_read(irq->reg, 4, irq->order) & irq->mask;
	case QT_IRQ_FUNCTION:
		return irq->asserted();
	default:
		return false;
	}
}

void qt_hold_interrupts(bool hold) { irqs_held = hold; }
void qt_count_interrupt(const struct qt_child *c) { interrupts[c - children]++; }

unsigned long qt_interrupts(const char *device)
{
	unsigned long n = 0;
	unsigned i;

	if (device)
		return interrupts[named(device) - children];
	for (i = 0; i < n_children; i++)
		n += interrupts[i];
	return n;
}
