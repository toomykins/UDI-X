/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The environment's physical I/O on a QEMU process: register access, DMA
 * memory, interrupts and the children of the two bus mappers.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <udi_env.h>
#include "host.h"
#include "udi_bridgeP.h"
#include "udi_platform_osdep.h"

/* ---- enumeration ---------------------------------------------------------------- */

static unsigned next_device, next_function;

static bool restart(udi_ubit8_t level, unsigned *next)
{
	if (level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
		*next = 0;
	else if (level != UDI_ENUMERATE_NEXT)
		return false;
	return true;
}

udi_boolean_t osdep_enumerate_pci(bridge_mapper_child_data_t *data, udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	const struct qt_child *c;
	const struct qt_pci_function *f;

	(void)cb;
	if (!restart(level, &next_function))
		return FALSE;
	do {
		if ((c = qt_child(next_function++)) == NULL)
			return FALSE;
	} while (!c->function);
	f = c->function;
	data->pci_vendor_id = f->vendor;
	data->pci_device_id = f->device;
	data->pci_revision_id = f->revision;
	data->pci_base_class = f->class;
	data->pci_sub_class = f->subclass;
	data->pci_prog_if = f->interface;
	data->pci_subsystem_vendor_id = f->subvendor;
	data->pci_subsystem_id = f->subdevice;
	data->pci_unit_address = f->bdf;
	data->pci_slot = f->bdf >> 3 & 31;
	data->osinfo.child = c;
	return TRUE;
}

struct attrs {
	udi_instance_attr_list_t *list;
	udi_ubit32_t n, max;
};

static void add(struct attrs *a, const char *name, udi_ubit8_t type, const void *value, size_t size)
{
	udi_instance_attr_list_t *e = &a->list[a->n];

	if (a->n == a->max || strlen(name) >= sizeof e->attr_name || size > sizeof e->attr_value)
		qt_fatal("attribute %s does not fit", name);
	memset(e, 0, sizeof *e);
	strcpy(e->attr_name, name);
	memcpy(e->attr_value, value, size);
	e->attr_type = type;
	e->attr_length = (udi_ubit8_t)size;
	a->n++;
}

static void add_string(struct attrs *a, const char *name, const char *value)
{
	add(a, name, UDI_ATTR_STRING, value, strlen(value) + 1);
}

static void add_u32(struct attrs *a, const char *name, udi_ubit32_t value)
{
	udi_ubit8_t b[4];

	UDI_ATTR32_SET(b, value);
	add(a, name, UDI_ATTR_UBIT32, b, 4);
}

static void add_bool(struct attrs *a, const char *name, udi_ubit8_t value)
{
	add(a, name, UDI_ATTR_BOOLEAN, &value, 1);
}

/* The attributes of udi_x_platform.h, section A, as a device tree would
 * give them. */
udi_ubit32_t udi_plat_osdep_enumerate(udi_ubit8_t level, _OSDEP_BRIDGE_CHILD_DATA_T *osinfo,
				      udi_instance_attr_list_t *list, udi_ubit32_t max)
{
	struct attrs a = { NULL, 0, 0 };
	const struct qt_child *c;
	const struct qt_device *d;
	const struct qt_attr *x;
	udi_ubit8_t base[8];
	char name[32];
	unsigned i, n;

	a.list = list;
	a.max = max;
	if (!restart(level, &next_device))
		return 0;
	do {
		if ((c = qt_child(next_device++)) == NULL)
			return 0;
	} while (!c->device);
	osinfo->child = c;
	d = c->device;
	add_string(&a, "bus_type", UDI_X_PLAT_BUS_TYPE);
	add_string(&a, UDI_X_PLAT_A_FIRMWARE, "dt");
	for (n = 0; n < 8 && d->compatible[n]; n++) {
		snprintf(name, sizeof name, n ? UDI_X_PLAT_A_COMPATIBLE_N : UDI_X_PLAT_A_COMPATIBLE, n);
		add_string(&a, name, d->compatible[n]);
	}
	if (n)
		add_string(&a, "identifier", d->compatible[0]);
	add_u32(&a, UDI_X_PLAT_A_NCOMPATIBLE, n);
	add_string(&a, "address_locator", d->name);
	add_string(&a, "physical_locator", d->name);
	for (n = 0; n < QT_MAX_REGS && d->regs[n].size; n++) {
		if (n >= UDI_X_PLAT_MAX_REG)
			continue;		/* counted, not described */
		snprintf(name, sizeof name, UDI_X_PLAT_A_REG_SIZE, n);
		add_u32(&a, name, d->regs[n].size);
		snprintf(name, sizeof name, UDI_X_PLAT_A_REG_BASE, n);
		UDI_ATTR32_SET(base, (udi_ubit32_t)d->regs[n].base);
		UDI_ATTR32_SET(base + 4, (udi_ubit32_t)(d->regs[n].base >> 32));
		add(&a, name, UDI_ATTR_ARRAY8, base, 8);
	}
	add_u32(&a, UDI_X_PLAT_A_NREG, n);
	for (n = 0; n < QT_MAX_PORTS && d->ports[n].size; n++)
		;
	if (n)
		add_u32(&a, UDI_X_PLAT_A_NIO, n);
	for (n = 0; n < QT_MAX_IRQS && d->irqs[n].kind != QT_IRQ_NONE; n++)
		;
	add_u32(&a, UDI_X_PLAT_A_NIRQ, n);
	add_bool(&a, UDI_X_PLAT_A_DMA_COHERENT, 1);
	add_bool(&a, UDI_X_PLAT_A_RES_READY, 1);
	for (i = 0, x = d->attrs; i < QT_MAX_ATTRS && x->name; i++, x++)
		switch (x->type) {
		case QT_ATTR_STRING: add(&a, x->name, UDI_ATTR_STRING, x->data, x->size); break;
		case QT_ATTR_U32: add_u32(&a, x->name, x->value); break;
		case QT_ATTR_BOOL: add_bool(&a, x->name, x->value != 0); break;
		case QT_ATTR_BYTES: add(&a, x->name, UDI_ATTR_ARRAY8, x->data, x->size); break;
		}
	return a.n;
}

/* The hardware behind a node, found by its locator the first time. */
const struct qt_child *qt_node_child(struct _udi_dev_node *node)
{
	const struct qt_child *c;
	udi_queue_t *e, *t;
	unsigned i;

	if (node->node_osinfo.child)
		return node->node_osinfo.child;
	UDI_QUEUE_FOREACH(&node->attribute_list, e, t) {
		_udi_node_attr_entry_t *a = (_udi_node_attr_entry_t *)e;
		bool pci = !strcmp(a->name, "pci_unit_address");

		if (!pci && strcmp(a->name, "address_locator"))
			continue;
		for (i = 0; (c = qt_child(i)) != NULL; i++)
			if (pci ? c->function && c->function->bdf == UDI_ATTR32_GET((udi_ubit8_t *)a->value)
				: c->device && !strcmp(c->device->name, (char *)a->value))
				return node->node_osinfo.child = c;
	}
	return NULL;
}

/* ---- PIO ------------------------------------------------------------------------------ */

/*
 * env/common interprets the transaction lists and calls these to reach the
 * device. Byte order is decided here and in qt_bus_access. That function
 * works on the bytes at increasing addresses, whatever the target. The
 * driver has said whether its device is little- or big-endian. This process
 * is little-endian, so a big-endian device's bytes are reversed.
 */
static struct qt_mapping *mappings;

static void access(udi_ubit32_t offset, void *data, udi_size_t size, _udi_pio_handle_t *pio, bool write, bool extend)
{
	const struct qt_mapping *m = pio->pio_osinfo.mapping;
	udi_ubit8_t raw[32], value[32];
	udi_ubit32_t injected;
	udi_size_t i, k, unit = size;

	if (offset > pio->length || size > pio->length - offset)
		qt_fatal("%s: a %lu-byte access at offset 0x%x of register set %u, mapped for 0x%lx bytes",
			 qt_child_name(m->child), (unsigned long)size, offset, m->regset,
			 (unsigned long)pio->length);
	if (pio->pace)
		osdep_pio_delay(pio->pace);
	/* Larger items go in the pieces a 32-bit bus would use, unless the
	 * device is said to take 8 bytes. */
	if (unit > 8 || (unit == 8 && !(m->range.widths & 8)))
		unit = m->range.widths & 8 ? 8 : 4;
	if (write) {
		memcpy(value, data, size);
		qt_written(m, pio->offset + offset, value[0]);
		for (i = 0; i < size; i++)
			raw[i] = value[pio->flags & _UDI_PIO_DO_SWAP ? size - 1 - i : i];
	}
	for (k = 0; k < size; k += unit)
		qt_mapped_access(m, pio->offset + offset + (udi_ubit32_t)k, raw + k, (unsigned)unit, write);
	if (write)
		return;
	for (i = 0; i < size; i++)
		value[i] = raw[pio->flags & _UDI_PIO_DO_SWAP ? size - 1 - i : i];
	if (size <= 4 && qt_injected(m, pio->offset + offset, &injected))
		memcpy(value, &injected, size);
	if (extend && size < sizeof(_OSDEP_PIO_LONGEST_UTYPE)) {	/* to one interpreter word */
		memset(value + size, 0, sizeof(_OSDEP_PIO_LONGEST_UTYPE) - size);
		size = sizeof(_OSDEP_PIO_LONGEST_UTYPE);
	}
	memcpy(data, value, size);
}

static void read_word(udi_ubit32_t o, void *d, udi_size_t n, _udi_pio_handle_t *p) { access(o, d, n, p, false, true); }
static void read_data(udi_ubit32_t o, void *d, udi_size_t n, _udi_pio_handle_t *p) { access(o, d, n, p, false, false); }
static void write_any(udi_ubit32_t o, void *d, udi_size_t n, _udi_pio_handle_t *p) { access(o, d, n, p, true, false); }

#define SIX(f) { f, f, f, f, f, f }
static _udi_pops_t pops = {
	{ SIX(read_word), SIX(write_any) },
	{ SIX(read_data), SIX(write_any) }
};

void osdep_pio_map(void *handle, struct _udi_dev_node *node)
{
	_udi_pio_handle_t *pio = handle;
	const struct qt_child *c = qt_node_child(node);
	struct qt_mapping *m = malloc(sizeof *m);

	if (c == NULL || m == NULL)
		qt_fatal("udi_pio_map in a driver that is not on a bus");
	if (qt_map(c, pio->regset_idx, m))
		qt_fatal("%s has no register set %u", qt_child_name(c), pio->regset_idx);
	if (pio->offset > m->range.size || pio->length > m->range.size - pio->offset)
		qt_fatal("%s: register set %u has 0x%x bytes, the driver maps 0x%lx at 0x%lx", qt_child_name(c),
			 pio->regset_idx, m->range.size, (unsigned long)pio->length, (unsigned long)pio->offset);
	m->next = mappings;
	mappings = m;
	pio->pio_osinfo.mapping = m;
	pio->address_type = m->config ? _UDI_PIO_CFG_SPACE : m->port ? _UDI_PIO_IO_SPACE : _UDI_PIO_MEM_SPACE;
	pio->pio_ops = &pops;
}

void osdep_pio_unmap(void *handle)
{
	_udi_pio_handle_t *pio = handle;
	struct qt_mapping **p;

	for (p = &mappings; *p != pio->pio_osinfo.mapping; p = &(*p)->next)
		;
	*p = (*p)->next;
	free(pio->pio_osinfo.mapping);
}

void osdep_pio_delay(udi_ubit32_t usec) { qt_clock_step(usec * 1000ull); }

/* ---- DMA memory --------------------------------------------------------------------------- */

/*
 * Blocks in the guest RAM that QEMU and this process share. Everything
 * outside a live block holds FREE. A device or a driver that writes before,
 * behind or after the life of a block changes that, and the next allocation
 * there or the check at the end of the run finds it. Allocation goes round
 * the arena, so freed memory stays under this watch for long.
 */
#define FREE	0xdd
#define GAP	64
struct block {
	struct block *next;
	udi_ubit8_t *data;
	size_t size;
	const struct qt_child *owner;
};
static struct block *blocks;		/* by address */
static udi_ubit8_t *arena, *cursor;
static size_t arena_size;
static uint64_t arena_base;

void qt_dma_start(void)
{
	const struct qt_board *b = BOARD;

	if (!b->ram_size)
		return;
	arena_base = b->dma_size ? b->dma_base : b->ram_base + (16 << 20);
	arena_size = b->dma_size ? b->dma_size : 16 << 20;
	arena = cursor = qt_ram(arena_base, arena_size);
	memcpy(arena, "RAM?", 4);
	if (qt_read(arena_base, 4, QT_LITTLE) != 0x3f4d4152)
		qt_fatal("the RAM of %s is not shared: see private_ram", b->name);
	memset(arena, FREE, arena_size);
}

static uint64_t bus_address(const void *p, const struct qt_child *c)
{
	return arena_base + (uint64_t)((const udi_ubit8_t *)p - arena) + (uint64_t)qt_child_dma_offset(c);
}

static void expect_free(const udi_ubit8_t *from, const udi_ubit8_t *to, const char *when)
{
	const udi_ubit8_t *p;

	for (p = from; p < to; p++)
		if (*p != FREE)
			qt_fatal("%s: DMA memory at RAM address 0x%llx was written while not allocated", when,
				 (unsigned long long)(arena_base + (uint64_t)(p - arena)));
}

static udi_ubit8_t *place(size_t size, size_t align, udi_ubit8_t *from, struct block ***link)
{
	struct block **p;
	udi_ubit8_t *at = from;

	for (p = &blocks;; p = &(*p)->next) {
		size_t off = (size_t)(at - arena) + GAP;

		off = (off + align - 1) & ~(align - 1);
		*link = p;
		if (off + size + GAP > arena_size)
			return NULL;
		if (*p == NULL || arena + off + size + GAP <= (*p)->data)
			return arena + off;
		if ((*p)->data + (*p)->size > at)
			at = (*p)->data + (*p)->size;
	}
}

static void *dma_alloc(struct _udi_dma_handle *dma, size_t size, size_t align)
{
	struct block **link, *b;
	udi_ubit8_t *p;
	size_t natural = 32;

	if (!arena)
		qt_fatal("board %s has no shared RAM for DMA", BOARD->name);
	/* Small blocks do not cross a page. */
	while (natural < size && natural < 4096)
		natural <<= 1;
	if (align < natural)
		align = natural;
	if ((p = place(size, align, cursor, &link)) == NULL && (p = place(size, align, arena, &link)) == NULL)
		qt_fatal("no DMA memory for %lu bytes", (unsigned long)size);
	expect_free(p - GAP, p + size + GAP, "allocation");
	cursor = p + size;
	b = malloc(sizeof *b);
	if (b == NULL)
		qt_fatal("out of memory");
	b->next = *link;
	b->data = p;
	b->size = size;
	b->owner = qt_node_child(dma->dmah_region->reg_node);
	*link = b;
	memset(p, 0xa5, size);
	return p;
}

static void dma_free(void *p)
{
	struct block **link, *b;

	if (p == NULL)
		return;
	for (link = &blocks; (b = *link) != NULL && b->data != p; link = &b->next)
		;
	if (b == NULL)
		qt_fatal("free of DMA memory that is not allocated");
	memset(b->data, FREE, b->size);
	*link = b->next;
	free(b);
}

void qt_dma_check(const char *when)
{
	const udi_ubit8_t *from = arena;
	struct block *b;

	if (!arena)
		return;
	for (b = blocks; b; b = b->next) {
		expect_free(from, b->data, when);
		from = b->data + b->size;
	}
	expect_free(from, arena + arena_size, when);
}

unsigned long qt_dma_in_use(void)
{
	unsigned long n = 0;
	struct block *b;

	for (b = blocks; b; b = b->next)
		n += b->size;
	return n;
}

/* ---- DMA mappings ----------------------------------------------------------------------------- */

#define LIMIT(dma, id) _UDI_CONSTRAINT_VAL((dma)->dma_constraints->attributes, (id))

static void need_address_bits(uint64_t last, udi_ubit32_t bits)
{
	if (bits < 64 && last >> bits)
		qt_fatal("a device limited to %u address bits cannot reach 0x%llx: set the board's dma_base", bits,
			 (unsigned long long)last);
}

udi_status_t osdep_dma_prepare(struct _udi_dma_handle *dma)
{
	osdep_dma_t *os = &dma->dma_osinfo;
	udi_ubit32_t bits = LIMIT(dma, UDI_DMA_ELEMENT_LENGTH_BITS);

	os->bounce = os->elements = NULL;
	os->align = (udi_size_t)1 << LIMIT(dma, UDI_DMA_ELEMENT_ALIGNMENT_BITS);
	os->max_element = bits == 0 || bits >= 32 ? 0 : (udi_size_t)1 << bits;
	return UDI_OK;
}

static udi_ubit32_t swap32(udi_ubit32_t v, udi_boolean_t swap)
{
	return swap ? UDI_ENDIAN_SWAP_32(v) : v;
}

/* One element per max_element bytes of a contiguous block. Only the list
 * that the device reads itself (DMA_MAPPED) can be in the other byte order. */
static udi_status_t build_list(struct _udi_dma_handle *dma, void *data, udi_size_t size)
{
	osdep_dma_t *os = &dma->dma_osinfo;
	udi_scgth_t *list = &dma->dma_scgth;
	const struct qt_child *c = qt_node_child(dma->dmah_region->reg_node);
	udi_size_t most = os->max_element ? os->max_element : size ? size : 1;
	udi_size_t n = size ? (size + most - 1) / most : 1, i, bytes;
	udi_ubit32_t limit = LIMIT(dma, UDI_DMA_SCGTH_MAX_ELEMENTS);
	udi_boolean_t swap, wide;
	uint64_t bus = bus_address(data, c), at;

	if ((limit && n > limit) || n > 0xffff)
		return UDI_STAT_NOT_SUPPORTED;		/* no partial mappings */
	need_address_bits(bus + size, LIMIT(dma, UDI_DMA_DATA_ADDRESSABLE_BITS));
	if (list->scgth_format & UDI_SCGTH_32 && (bus + size) >> 32 == 0)
		list->scgth_format &= (udi_ubit8_t)~UDI_SCGTH_64;
	else
		list->scgth_format &= (udi_ubit8_t)~UDI_SCGTH_32;
	if (list->scgth_format & UDI_SCGTH_DRIVER_MAPPED)
		list->scgth_format &= (udi_ubit8_t)~UDI_SCGTH_DMA_MAPPED;
	wide = (list->scgth_format & UDI_SCGTH_64) != 0;
	swap = (list->scgth_format & UDI_SCGTH_DMA_MAPPED) && list->scgth_must_swap;
	list->scgth_must_swap = swap;
	bytes = n * (wide ? sizeof(udi_scgth_element_64_t) : sizeof(udi_scgth_element_32_t));
	os->elements = dma_alloc(dma, bytes, (size_t)1 << LIMIT(dma, UDI_DMA_SCGTH_ALIGNMENT_BITS));
	memset(os->elements, 0, bytes);
	for (i = 0; i < n; i++) {
		udi_ubit32_t len = (udi_ubit32_t)(size - i * most < most ? size - i * most : most);

		at = bus + i * most;
		if (wide) {
			udi_scgth_element_64_t *e = (udi_scgth_element_64_t *)os->elements + i;
			udi_ubit32_t lo = swap32((udi_ubit32_t)at, swap), hi = swap32((udi_ubit32_t)(at >> 32), swap);

			e->block_busaddr.first_32 = swap ? hi : lo;
			e->block_busaddr.second_32 = swap ? lo : hi;
			e->block_length = swap32(len, swap);
		} else {
			udi_scgth_element_32_t *e = (udi_scgth_element_32_t *)os->elements + i;

			e->block_busaddr = swap32((udi_ubit32_t)at, swap);
			e->block_length = swap32(len, swap);
		}
	}
	list->scgth_num_elements = (udi_ubit16_t)n;
	dma->dma_scgth_size = bytes;
	if (wide)
		list->scgth_elements.el64p = os->elements;
	else
		list->scgth_elements.el32p = os->elements;
	if (!(list->scgth_format & UDI_SCGTH_DMA_MAPPED)) {
		if (wide)
			list->scgth_first_segment.el64 = *list->scgth_elements.el64p;
		else
			list->scgth_first_segment.el32 = *list->scgth_elements.el32p;
		return UDI_OK;
	}
	/* The first segment of a list for the device describes the list. */
	at = bus_address(os->elements, c);
	need_address_bits(at + bytes, LIMIT(dma, UDI_DMA_SCGTH_ADDRESSABLE_BITS));
	if (wide) {
		list->scgth_first_segment.el64.block_busaddr.first_32 = (udi_ubit32_t)at;
		list->scgth_first_segment.el64.block_busaddr.second_32 = (udi_ubit32_t)(at >> 32);
		list->scgth_first_segment.el64.block_length = (udi_ubit32_t)bytes;
	} else {
		list->scgth_first_segment.el32.block_busaddr = (udi_ubit32_t)at;
		list->scgth_first_segment.el32.block_length = (udi_ubit32_t)bytes;
	}
	return UDI_OK;
}

void *osdep_dma_mem_alloc(struct _udi_dma_handle *dma, udi_size_t size, int flags)
{
	void *mem = dma_alloc(dma, size, dma->dma_osinfo.align);

	if (build_list(dma, mem, size) != UDI_OK)
		qt_fatal("udi_dma_mem_alloc of %lu bytes needs more elements than the constraints allow",
			 (unsigned long)size);
	if (!(flags & UDI_MEM_NOZERO))
		memset(mem, 0, size);
	return mem;
}

void osdep_dma_mem_free(struct _udi_dma_handle *dma)
{
	dma_free(dma->dma_mem);
	dma->dma_mem = NULL;
}

void osdep_dma_scgth_free(struct _udi_dma_handle *dma)
{
	dma_free(dma->dma_osinfo.elements);
	dma->dma_osinfo.elements = NULL;
	dma->dma_scgth.scgth_num_elements = 0;
	dma->dma_scgth_size = 0;
}

/* Buffers live in the heap, so each mapping copies through guest RAM. */
udi_boolean_t osdep_dma_buf_map(struct _udi_dma_handle *dma, struct _udi_alloc_marshal *request, int wait)
{
	osdep_dma_t *os = &dma->dma_osinfo;
	udi_size_t size = dma->dma_maplen;
	udi_status_t status;
	void *copy;

	(void)wait;
	copy = dma_alloc(dma, size, os->align);
	if (dma->dma_buf_flags & UDI_DMA_OUT)
		udi_buf_read((udi_buf_t *)dma->dma_buf, dma->dma_buf_base, size, copy);
	status = build_list(dma, copy, size);
	if (status != UDI_OK) {
		dma_free(copy);
	} else {
		os->bounce = copy;
		dma->dma_buf_offset = dma->dma_buf_base + size;
	}
	request->_u.dma_buf_map_result.scgth = &dma->dma_scgth;
	request->_u.dma_buf_map_result.complete = status == UDI_OK;
	request->_u.dma_buf_map_result.status = status;
	request->_u.dma_buf_map_request.state = 255;
	return TRUE;
}

static udi_size_t backed(const _udi_buf_t *buf)
{
	const _udi_buf_dataseg_t *s;
	udi_size_t n = 0;

	for (s = buf->buf_contents; s != NULL; s = s->bd_next)
		if (s->bd_start != NULL)
			n += (udi_size_t)(s->bd_end - s->bd_start);
	return n;
}

static void free_data(void *context, udi_ubit8_t *data, udi_size_t size)
{
	(void)context;
	(void)size;
	free(data);
}
static _udi_xbops_t heap_ops = { free_data, NULL, NULL };

extern void _udi_mem_overwrite_buf(const void *src, udi_size_t src_len, _udi_buf_t *dst, udi_size_t dst_off,
				   udi_size_t dst_len);

void osdep_dma_buf_unmap(struct _udi_dma_handle *dma)
{
	osdep_dma_t *os = &dma->dma_osinfo;
	_udi_buf_t *buf = dma->dma_buf;
	udi_size_t base = dma->dma_buf_base, n = 0, zero = 0;

	if (os->bounce == NULL)
		return;
	if (dma->dma_buf_flags & UDI_DMA_IN && buf->buf.buf_size > base) {
		n = buf->buf.buf_size - base;
		if (n > dma->dma_maplen)
			n = dma->dma_maplen;
	}
	if (n && backed(buf) < base + n) {
		/* A receive buffer of which only the size is reserved. */
		void *data = osdep_mem_alloc(n, UDI_MEM_NOZERO, UDI_WAITOK);

		if (base)
			qt_fatal("DMA into the middle of a buffer without memory");
		memcpy(data, os->bounce, n);
		_udi_buf_write_sync(data, n, n, buf, &base, &zero, &heap_ops, NULL);
	} else if (n) {
		_udi_mem_overwrite_buf(os->bounce, n, buf, base, n);
	}
	dma_free(os->bounce);
	os->bounce = NULL;
}

void osdep_dma_buf_map_discard(struct _udi_alloc_marshal *request)
{
	_udi_dma_handle_t *dma = request->_u.dma_buf_map_result.dmah;

	dma_free(dma->dma_osinfo.bounce);
	dma->dma_osinfo.bounce = NULL;
	osdep_dma_scgth_free(dma);
}

/* ---- interrupts ----------------------------------------------------------------------------------- */

#define HANDLERS 32
#define STORM 100000
static struct {
	int (*isr)(void *);
	void *context;
	const struct qt_child *child;
	const struct qt_irq *irq;
} handlers[HANDLERS];

udi_status_t osdep_register_isr(int (*isr)(void *), udi_cb_t *gcb, void *context, void *child, void *attachment)
{
	const struct qt_child *c = ((osdep_bridge_child_t *)child)->child;
	const struct qt_irq *irq = qt_child_irq(c, UDI_MCB(gcb, udi_intr_attach_cb_t)->interrupt_idx);
	int i;

	if (irq == NULL)
		return UDI_STAT_RESOURCE_UNAVAIL;
	if (irq->kind == QT_IRQ_LINE)
		qt_line_check(irq->line, qt_child_name(c));
	for (i = 0; i < HANDLERS && handlers[i].isr; i++)
		;
	if (i == HANDLERS)
		qt_fatal("more than %d interrupt handlers", HANDLERS);
	handlers[i].isr = isr;
	handlers[i].context = context;
	handlers[i].child = c;
	handlers[i].irq = irq;
	((osdep_intr_t *)attachment)->slot = i;
	return UDI_OK;
}

udi_status_t osdep_unregister_isr(void *attachment)
{
	handlers[((osdep_intr_t *)attachment)->slot].isr = NULL;
	return UDI_OK;
}

void *osdep_isr_context(void *slot) { return handlers[*(int *)slot].context; }

void qt_child_holds(const struct qt_child *c, unsigned *maps, unsigned *isrs, unsigned long *dma)
{
	const struct qt_mapping *m;
	const struct block *b;
	unsigned i;

	*maps = *isrs = 0;
	*dma = 0;
	for (m = mappings; m; m = m->next)
		*maps += m->child == c;
	for (i = 0; i < HANDLERS; i++)
		*isrs += handlers[i].isr && handlers[i].child == c;
	for (b = blocks; b; b = b->next)
		if (b->owner == c)
			*dma += b->size;
}

int osdep_in_isr;
static unsigned long unclaimed;

unsigned long qt_unclaimed(void)
{
	unsigned long n = unclaimed;

	unclaimed = 0;
	return n;
}

/* Whether two handlers wait for the same interrupt. */
static bool shared(int a, int b)
{
	return handlers[a].isr && handlers[b].isr &&
	       (handlers[a].irq == handlers[b].irq ||
		(handlers[a].irq->kind == QT_IRQ_LINE && handlers[b].irq->kind == QT_IRQ_LINE &&
		 handlers[a].irq->line == handlers[b].irq->line));
}

/* Every handler of an asserted interrupt runs, as on a shared line. One that
 * stays asserted runs again in the next pass. One that no handler claims
 * would be switched off by a real system. An edge does not count: the driver
 * may have served its device before the edge is delivered. */
int qt_run_isrs(void)
{
	static unsigned long calls;
	static uint64_t since;
	enum { SILENT, REFUSED, CLAIMED } answer[HANDLERS] = { SILENT };
	int i, k, did = 0, result;

	if (since != qt_now()) {
		since = qt_now();
		calls = 0;
	}
	for (i = 0; i < HANDLERS; i++) {
		if (!handlers[i].isr || !qt_irq_asserted(handlers[i].child, handlers[i].irq))
			continue;
		if (++calls > STORM)
			qt_fatal("%s: its interrupt is never cleared", qt_child_name(handlers[i].child));
		osdep_in_isr = 1;
		result = handlers[i].isr(&i);
		osdep_in_isr = 0;
		if (result & UDI_INTR_UNCLAIMED) {
			answer[i] = handlers[i].irq->edge ? SILENT : REFUSED;
			continue;
		}
		answer[i] = CLAIMED;
		qt_count_interrupt(handlers[i].child);
		did = 1;
	}
	for (i = 0; i < HANDLERS; i++) {
		if (answer[i] != REFUSED)
			continue;
		for (k = 0; k < HANDLERS && !(answer[k] == CLAIMED && shared(i, k)); k++)
			;
		unclaimed += k == HANDLERS;
	}
	return did;
}
