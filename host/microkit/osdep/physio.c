/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The hardware side of the environment in a protection domain: the devices, their
 * registers and their interrupts. The system description gives a PD its registers,
 * its interrupts and a device tree that lists only its devices. Based on mk_physio.c
 * and mk_platform.c in ../../minikernel/osdep.
 */
#include <udi_env.h>
#include "udi_platform_osdep.h"
#include "plat_dt.h"
#include "pd.h"
#include "osdep.h"

/* ---- devices ----------------------------------------------------------------- */

#define DEVICES		8
#define REGSETS		4
#define IRQS		4

/* Microkit's tool sets these from the system description. */
const void *pd_dt;
unsigned long pd_dt_size;

static struct {
	char path[UDI_MAX_ATTR_SIZE];		/* physical_locator */
	unsigned long base[REGSETS], size[REGSETS];	/* physical */
	unsigned irq[IRQS];			/* 0: none that we can use */
} devices[DEVICES];

static unsigned long
wide(fdt_u64 v)
{
	return (unsigned long)v.hi << 32 | v.lo;
}

/* The number that an interrupt has at Arm's interrupt controller */
static unsigned
irq_number(int node, int i)
{
	fdt_u32 cell[4];
	int controller;

	if (fdt_irq(pd_dt, node, i, &controller, cell, 4) != 3 || cell[0] > 1)
		return 0;
	return cell[1] + (cell[0] == 0 ? 32 : 16);
}

udi_ubit32_t
udi_plat_osdep_enumerate(udi_ubit8_t level, _OSDEP_BRIDGE_CHILD_DATA_T *child,
			 udi_instance_attr_list_t *attrs, udi_ubit32_t max)
{
	static int node, depth, next;
	plat_dt_opts_t opts;
	fdt_u64 base, size;
	udi_ubit32_t n, i;
	int k;

	if (level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN) {
		if (fdt_check(pd_dt, (fdt_u32)pd_dt_size) != 0)
			pd_panic("no device tree");
		node = -1;
		next = 0;
	} else if (level != UDI_ENUMERATE_NEXT) {
		return 0;
	}
	do
		node = fdt_next_node(pd_dt, node, &depth);
	while (node >= 0 && !(plat_dt_candidate(pd_dt, node) && fdt_hasprop(pd_dt, node, "reg")));
	if (node < 0)
		return 0;
	if (next == DEVICES)
		pd_panic("more than %u devices", (unsigned)DEVICES);
	for (k = 0; k < REGSETS; k++) {
		devices[next].size[k] = 0;
		if (fdt_reg(pd_dt, node, k, &base, &size) == 0) {
			devices[next].base[k] = wide(base);
			devices[next].size[k] = wide(size);
		}
	}
	for (k = 0; k < IRQS; k++)
		devices[next].irq[k] = irq_number(node, k);
	opts.coherent_default = 0;
	opts.clock_rate = NULL;
	n = plat_dt_attrs(pd_dt, node, attrs, max, &opts);
	for (i = 0; i < n; i++)
		if (udi_strcmp(attrs[i].attr_name, "physical_locator") == 0)
			udi_strncpy(devices[next].path, (char *)attrs[i].attr_value,
				    UDI_MAX_ATTR_SIZE - 1);
	child->device = next++;
	return n;
}

/* The device of a node, found by its path in the device tree */
static int
device_of(_udi_dev_node_t *node)
{
	udi_queue_t *e, *t;
	_udi_node_attr_entry_t *a;
	int i;

	if (node->node_osinfo.device >= 0)
		return node->node_osinfo.device;
	UDI_QUEUE_FOREACH(&node->attribute_list, e, t) {
		a = (_udi_node_attr_entry_t *)e;
		if (udi_strcmp(a->name, "physical_locator") != 0)
			continue;
		for (i = 0; i < DEVICES; i++)
			if (udi_strcmp(devices[i].path, (char *)a->value) == 0)
				return node->node_osinfo.device = i;
	}
	pd_panic("a register mapping for something that is not on the bus");
}

/* ---- registers --------------------------------------------------------------- */

void
osdep_pio_fence(void)
{
	__asm__ __volatile__("dsb sy" ::: "memory");
}

void
osdep_pio_delay(udi_ubit32_t usec)
{
	unsigned long start = pd_counter();
	unsigned long wait = ((unsigned long)usec * pd_counter_hz() + 999999) / 1000000;

	while (pd_counter() - start < wait)
		;
}

/* `size' bytes at a register, as the little-endian bytes b. Larger pieces than 8
 * bytes, and 8 bytes that are not aligned, take several accesses of 4 bytes. */
static void
mmio(unsigned long address, udi_ubit8_t *b, udi_size_t size, int write)
{
	udi_size_t width = size <= 4 ? size : size == 8 && address % 8 == 0 ? 8 : 4, at, i;
	unsigned long v;
#ifdef FAULT_RESET			/* the driver resets a virtio device, and believes it */
	static int believed;

	if (address % 0x200 == 0x70 && size == 4) {
		if (write)
			believed = (b[0] | b[1] | b[2] | b[3]) == 0;
		if (believed) {
			udi_memset(b, 0, size);
			return;
		}
	}
#endif

	for (at = 0; at < size; at += width, address += width, b += width) {
		v = 0;
		if (write) {
			for (i = width; i-- > 0;)
				v = v << 8 | b[i];
			switch (width) {
			case 1: *(volatile udi_ubit8_t *)address = (udi_ubit8_t)v; break;
			case 2: *(volatile udi_ubit16_t *)address = (udi_ubit16_t)v; break;
			case 4: *(volatile udi_ubit32_t *)address = (udi_ubit32_t)v; break;
			default: *(volatile unsigned long *)address = v; break;
			}
			continue;
		}
		switch (width) {
		case 1: v = *(volatile udi_ubit8_t *)address; break;
		case 2: v = *(volatile udi_ubit16_t *)address; break;
		case 4: v = *(volatile udi_ubit32_t *)address; break;
		default: v = *(volatile unsigned long *)address; break;
		}
		for (i = 0; i < width; i++, v >>= 8)
			b[i] = (udi_ubit8_t)v;
	}
}

static void
swap(udi_ubit8_t *b, udi_size_t size)
{
	udi_size_t i;
	udi_ubit8_t t;

	for (i = 0; i < size / 2; i++) {
		t = b[i];
		b[i] = b[size - 1 - i];
		b[size - 1 - i] = t;
	}
}

/* No access may leave the mapping. */
static void
check(_udi_pio_handle_t *pio, udi_ubit32_t offset, udi_size_t size)
{
	_OSDEP_ASSERT(size <= 32 && size <= pio->length && offset <= pio->length - size);
	if (pio->pace)
		osdep_pio_delay(pio->pace);
}

static void
in(udi_ubit32_t offset, void *data, udi_size_t size, _udi_pio_handle_t *pio)
{
	udi_ubit8_t b[32];

	check(pio, offset, size);
	pd_point(PD_REGISTER_READ);
	osdep_pio_fence();
	mmio(pio->pio_osinfo.address + offset, b, size, 0);
	osdep_pio_fence();
	if (pio->flags & _UDI_PIO_DO_SWAP)
		swap(b, size);
	udi_memcpy(data, b, size);
}

/* Into a register of the interpreter, which must be zero above the value */
static void
in_wide(udi_ubit32_t offset, void *data, udi_size_t size, _udi_pio_handle_t *pio)
{
	if (size < sizeof (_OSDEP_PIO_LONGEST_UTYPE))
		*(_OSDEP_PIO_LONGEST_UTYPE *)data = 0;
	in(offset, data, size, pio);
}

static void
out(udi_ubit32_t offset, void *data, udi_size_t size, _udi_pio_handle_t *pio)
{
	udi_ubit8_t b[32];

	check(pio, offset, size);
	udi_memcpy(b, data, size);
	if (pio->flags & _UDI_PIO_DO_SWAP)
		swap(b, size);
	pd_point(PD_REGISTER_WRITE);
	osdep_pio_fence();
	mmio(pio->pio_osinfo.address + offset, b, size, 1);
	osdep_pio_fence();
	pd_point(PD_REGISTER_WRITTEN);
}

static _udi_pops_t pops = {
	{ { in_wide, in_wide, in_wide, in_wide, in_wide, in_wide },
	  { out, out, out, out, out, out } },
	{ { in, in, in, in, in, in },
	  { out, out, out, out, out, out } }
};

/* The PD's page tables already have the registers. Only look up where. */
void
osdep_pio_map(void *handle, struct _udi_dev_node *node)
{
	_udi_pio_handle_t *pio = handle;
	int device = device_of(node);
	udi_ubit32_t set = pio->regset_idx;
	const struct pd_registers *r;
	unsigned long base;

	_OSDEP_ASSERT(set < REGSETS && pio->length <= devices[device].size[set] &&
		      pio->offset <= devices[device].size[set] - pio->length);
	base = devices[device].base[set] + pio->offset;
	for (r = pd_registers; r < pd_registers + pd_nregisters; r++)
		if (base >= r->physical && base - r->physical < r->size &&
		    pio->length <= r->size - (base - r->physical)) {
			pio->pio_osinfo.address = r->address + (base - r->physical);
			pio->address_type = _UDI_PIO_MEM_SPACE;
			pio->pio_ops = &pops;
			return;
		}
	pd_panic("this PD has no registers at %lx", base);
}

/* ---- interrupts ---------------------------------------------------------------- */

/* seL4 masks an interrupt when it notifies us, until pd_irq_ack(). While no driver
 * has it, it stays masked. Several drivers may share one. */
#define ISRS	16
static struct {
	int (*isr)(void *);
	void *context;
	unsigned irq;			/* index in pd_interrupts */
} isrs[ISRS];
static unsigned long masked;		/* a bit for each of pd_interrupts */
static unsigned delivered, unclaimed;

udi_status_t
osdep_register_isr(int (*isr)(void *), udi_cb_t *gcb, void *context, void *child, void *attachment)
{
	udi_index_t which = UDI_MCB(gcb, udi_intr_attach_cb_t)->interrupt_idx;
	int device = ((osdep_bridge_child_t *)child)->device, slot;
	unsigned irq;

	if (which >= IRQS || devices[device].irq[which] == 0)
		return UDI_STAT_RESOURCE_UNAVAIL;
	for (irq = 0; irq < pd_ninterrupts; irq++)
		if (pd_interrupts[irq].number == devices[device].irq[which])
			break;
	for (slot = 0; slot < ISRS && isrs[slot].isr != NULL; slot++)
		;
	if (irq == pd_ninterrupts || slot == ISRS)
		return UDI_STAT_RESOURCE_UNAVAIL;
	isrs[slot].isr = isr;
	isrs[slot].context = context;
	isrs[slot].irq = irq;
	((osdep_intr_t *)attachment)->slot = slot;
	if (masked & 1UL << irq) {
		masked &= ~(1UL << irq);
		pd_irq_ack(pd_interrupts[irq].channel);
	}
	return UDI_OK;
}

udi_status_t
osdep_unregister_isr(void *attachment)
{
	isrs[((osdep_intr_t *)attachment)->slot].isr = NULL;
	return UDI_OK;
}

void *osdep_isr_context(void *slot) { return isrs[*(int *)slot].context; }
unsigned osdep_interrupts(void) { return delivered; }
unsigned osdep_unclaimed(void) { return unclaimed; }

int
osdep_run_isrs(void)
{
	unsigned irq;
	int slot, handlers, claimed, did = 0;

	for (irq = 0; irq < pd_ninterrupts; irq++) {
		if (!pd_take(pd_interrupts[irq].channel))
			continue;
		did = 1;
		delivered++;
		handlers = claimed = 0;
		pd_point(PD_INTERRUPT);
		for (slot = 0; slot < ISRS; slot++)
			if (isrs[slot].isr != NULL && isrs[slot].irq == irq) {
				handlers++;
				if (!(isrs[slot].isr(&slot) & UDI_INTR_UNCLAIMED))
					claimed++;
			}
		pd_point(PD_INTERRUPT_DONE);
		if (claimed == 0)
			unclaimed++;
		if (handlers == 0)
			masked |= 1UL << irq;
		else
			pd_irq_ack(pd_interrupts[irq].channel);
	}
	return did;
}
