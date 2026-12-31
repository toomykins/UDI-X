/*
 * host/minikernel/osdep/mk_physio.c -- the minikernel's UDI osdep,
 * physical I/O: (d) PIO back-end, (e) DMA, (f) interrupts, (g) PCI
 * enumeration for the common bridge mapper.
 *
 * Copyright (c) 2026 the UDI-X port authors.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include <udi_env.h>
#include "mk.h"
#include "mk_udi.h"
#include "udi_bridgeP.h"		/* mapper/common/bridge */

void
osdep_pio_fence(void)
{
#ifdef MK_VIRT
	mk_io_fence();
#else
	__asm__ __volatile__("mfence" ::: "memory");
#endif
}

void
osdep_pio_delay(udi_ubit32_t usec)
{
	mk_udelay(usec);
}

/* =============================================== (g) enumeration === */
/*
 * The kernel scanned PCI once at boot; report every function, in order.
 * The bridge mapper turns each into a child node with pci_* attributes,
 * and the MA binds whichever linked driver's `device` lines match.
 */
static int enum_next;

udi_boolean_t
osdep_enumerate_pci_device(bridge_mapper_child_data_t *cd,
			   udi_enumerate_cb_t *cb, udi_ubit8_t level)
{
	const mk_pci_dev_t *d;

	(void)cb;
	if (level == UDI_ENUMERATE_START || level == UDI_ENUMERATE_START_RESCAN)
		enum_next = 0;
	else if (level != UDI_ENUMERATE_NEXT)
		return FALSE;
	if ((d = mk_pci_dev(enum_next)) == NULL)
		return FALSE;
	enum_next++;
	cd->pci_vendor_id = d->vendor;
	cd->pci_device_id = d->device;
	/* pci-testdev in slot 6 selects a software provider. It does
	 * no I/O against the marker device. */
	if (d->bdf == 6 * 8 && mk_ramdisk_boot()) {
		cd->pci_vendor_id = 0x4b58;
		cd->pci_device_id = 0x0b10;
	}
	cd->pci_revision_id = d->rev;
	cd->pci_prog_if = d->progif;
	cd->pci_sub_class = d->sub;
	cd->pci_base_class = d->cls;
	cd->pci_subsystem_vendor_id = d->svid;
	cd->pci_subsystem_id = d->sid;
	cd->pci_unit_address = d->bdf;
	cd->pci_slot = (d->bdf >> 3) & 0x1F;
	cd->osinfo.bdf = d->bdf;
	return TRUE;
}

/* Which device a node is: a PCI function by its pci_unit_address enumeration
 * attribute, a device of the board by its path in the device tree. */
int
mk_udi_node_bdf(_udi_dev_node_t *node)
{
	udi_queue_t *e, *t;
#ifdef MK_VIRT
	int place;
#endif

	if (node->node_osinfo.known)
		return (int)node->node_osinfo.bdf;
	UDI_QUEUE_FOREACH(&node->attribute_list, e, t) {
		_udi_node_attr_entry_t *a = (_udi_node_attr_entry_t *)e;

		if (a->value_size == 4 &&
		    udi_strcmp(a->name, "pci_unit_address") == 0) {
			node->node_osinfo.bdf =
				UDI_ATTR32_GET((udi_ubit8_t *)a->value);
			node->node_osinfo.known = 1;
			return (int)node->node_osinfo.bdf;
		}
#ifdef MK_VIRT
		if (((char *)a->value)[0] == '/' &&
		    udi_strcmp(a->name, "physical_locator") == 0 &&
		    (place = mk_plat_place((char *)a->value)) >= 0) {
			node->node_osinfo.bdf = (unsigned int)place;
			node->node_osinfo.known = 1;
			return place;
		}
#endif
	}
	return -1;
}

/* =============================================== (d) PIO =========== */
/*
 * env/common's trans-list interpreter does everything but touch the
 * device.  One raw accessor per space moves `size` bytes (little-endian
 * byte image) at `off` within the mapping; the pops below adapt it to the
 * interpreter's std/dir conventions.
 */
typedef void raw_t(_udi_pio_handle_t *, udi_ubit32_t, udi_ubit8_t *, udi_size_t, int wr);

static void
mmio_barrier(void)
{
#ifdef MK_VIRT
	mk_io_fence();
#else
	/* Uncached x86 MMIO is ordered. */
	__asm__ __volatile__("" ::: "memory");
#endif
}

static void
mmio_raw(_udi_pio_handle_t *pio, udi_ubit32_t off, udi_ubit8_t *b,
	 udi_size_t size, int wr)
{
	unsigned long a = pio->pio_osinfo.addr + off;
	udi_size_t i;

	mmio_barrier();
	if (size == 1) {
		if (wr) *(volatile udi_ubit8_t *)a = b[0];
		else b[0] = *(volatile udi_ubit8_t *)a;
	} else if (size == 2) {
		if (wr) *(volatile udi_ubit16_t *)a = (udi_ubit16_t)(b[0] | b[1] << 8);
		else { udi_ubit16_t v = *(volatile udi_ubit16_t *)a;
		       b[0] = (udi_ubit8_t)v; b[1] = (udi_ubit8_t)(v >> 8); }
	} else if (size == 8 && (a & 7) == 0) {
		/* One access: some registers do not take two halves. */
		mk_u64 v = 0;

		if (wr) {
			for (i = 8; i-- > 0;)
				v = v << 8 | b[i];
			*(volatile mk_u64 *)a = v;
		} else {
			v = *(volatile mk_u64 *)a;
			for (i = 0; i < 8; i++, v >>= 8)
				b[i] = (udi_ubit8_t)v;
		}
	} else for (i = 0; i < size; i += 4) {	/* up to 32 bytes: 4-byte pieces */
		if (wr) *(volatile udi_ubit32_t *)(a + i) = (udi_ubit32_t)b[i] |
			(udi_ubit32_t)b[i + 1] << 8 | (udi_ubit32_t)b[i + 2] << 16 |
			(udi_ubit32_t)b[i + 3] << 24;
		else { udi_ubit32_t v = *(volatile udi_ubit32_t *)(a + i);
		       b[i] = (udi_ubit8_t)v; b[i + 1] = (udi_ubit8_t)(v >> 8);
		       b[i + 2] = (udi_ubit8_t)(v >> 16); b[i + 3] = (udi_ubit8_t)(v >> 24); }
	}
	mmio_barrier();
}

/* I/O ports and config space: whole accesses up to 4 bytes at a time. */
static udi_ubit32_t
get32(const udi_ubit8_t *b, udi_size_t w)
{
	udi_ubit32_t v = 0;

	while (w--)
		v = v << 8 | b[w];
	return v;
}

static void
put32(udi_ubit8_t *b, udi_size_t w, udi_ubit32_t v)
{
	udi_size_t i;

	for (i = 0; i < w; i++, v >>= 8)
		b[i] = (udi_ubit8_t)v;
}

static void
port_raw(_udi_pio_handle_t *pio, udi_ubit32_t off, udi_ubit8_t *b,
	 udi_size_t size, int wr)
{
	udi_size_t i, w = size < 4 ? size : 4;

	for (i = 0; i < size; i += w) {
		mk_u16 p = (mk_u16)(pio->pio_osinfo.addr + off + i);

		if (wr) {
			udi_ubit32_t v = get32(b + i, w);

			if (w == 1) mk_outb(p, (mk_u8)v);
			else if (w == 2) mk_outw(p, (mk_u16)v);
			else mk_outl(p, v);
		} else {
			put32(b + i, w, w == 1 ? mk_inb(p) : w == 2 ? mk_inw(p) : mk_inl(p));
		}
	}
}

static void
cfg_raw(_udi_pio_handle_t *pio, udi_ubit32_t off, udi_ubit8_t *b,
	udi_size_t size, int wr)
{
	udi_size_t i, w = size < 4 ? size : 4;
	mk_u32 where = (mk_u32)(pio->pio_osinfo.addr + off);

	for (i = 0; i < size; i += w) {
		if (wr)
			mk_pci_write(pio->pio_osinfo.bdf, where + (mk_u32)i,
				     (mk_u32)w, get32(b + i, w));
		else
			put32(b + i, w, mk_pci_read(pio->pio_osinfo.bdf,
						     where + (mk_u32)i, (mk_u32)w));
	}
}

static void
swap(udi_ubit8_t *b, udi_size_t n)
{
	udi_size_t i;

	for (i = 0; i < n / 2; i++) {
		udi_ubit8_t t = b[i];
		b[i] = b[n - 1 - i];
		b[n - 1 - i] = t;
	}
}

/* The mapping's bounds are the line a trans list must not cross. */
static void
access(raw_t *raw, int std, int wr, udi_ubit32_t off, void *data,
       udi_size_t size, _udi_pio_handle_t *pio)
{
	udi_ubit8_t b[32];

	_OSDEP_ASSERT(size <= pio->length && off <= pio->length - size);
	if (pio->pace)
		mk_udelay(pio->pace);
	if (wr) {
		udi_memcpy(b, data, size);
		if (pio->flags & _UDI_PIO_DO_SWAP)
			swap(b, size);
		raw(pio, off, b, size, 1);
		return;
	}
	raw(pio, off, b, size, 0);
	if (pio->flags & _UDI_PIO_DO_SWAP)
		swap(b, size);
	if (std && size <= sizeof (_OSDEP_PIO_LONGEST_UTYPE)) {
		/* std reads zero-extend into one interpreter word */
		_OSDEP_PIO_LONGEST_UTYPE w = 0;
		udi_size_t i;

		for (i = size; i-- > 0;)
			w = w << 8 | b[i];
		*(_OSDEP_PIO_LONGEST_UTYPE *)data = w;
	} else {
		udi_memcpy(data, b, size);
	}
}

#define POPS(sp)							\
static void sp##_std(udi_ubit32_t o, void *d, udi_size_t s, _udi_pio_handle_t *p) \
	{ access(sp##_raw, 1, 0, o, d, s, p); }				\
static void sp##_dir(udi_ubit32_t o, void *d, udi_size_t s, _udi_pio_handle_t *p) \
	{ access(sp##_raw, 0, 0, o, d, s, p); }				\
static void sp##_wr(udi_ubit32_t o, void *d, udi_size_t s, _udi_pio_handle_t *p) \
	{ access(sp##_raw, 0, 1, o, d, s, p); }				\
static _udi_pops_t sp##_pops = {					\
	{ { sp##_std, sp##_std, sp##_std, sp##_std, sp##_std, sp##_std }, \
	  { sp##_wr, sp##_wr, sp##_wr, sp##_wr, sp##_wr, sp##_wr } },	\
	{ { sp##_dir, sp##_dir, sp##_dir, sp##_dir, sp##_dir, sp##_dir }, \
	  { sp##_wr, sp##_wr, sp##_wr, sp##_wr, sp##_wr, sp##_wr } } };

/* The register set MK_ISA_DMA_REGS: offsets 0x00 to 0x0F are the 8237 of
 * channels 0 to 3, 0x10 to 0x1F the page registers and 0x20 to 0x3F the 8237
 * of channels 4 to 7. */
static void
isadma_raw(_udi_pio_handle_t *pio, udi_ubit32_t off, udi_ubit8_t *b,
	   udi_size_t size, int wr)
{
	udi_ubit32_t base = off & 0x20 ? 0xC0 - 0x20 : off & 0x10 ? 0x80 - 0x10 : 0;

	_OSDEP_ASSERT(size == 1 && "the 8237 has byte registers");
	port_raw(pio, base + off, b, size, wr);
}

/* The register set MK_ISA_CALL_REGS: EAX, EBX, ECX, EDX, ESI and EDI for one
 * IN instruction on the device's port, which a write to offset 0x18 executes.
 * The driver has no say in the port. Trans lists never interrupt each other,
 * so one copy of the registers is enough. */
#define CALL_LENGTH	0x1C

static void
regcall_raw(_udi_pio_handle_t *pio, udi_ubit32_t off, udi_ubit8_t *b,
	    udi_size_t size, int wr)
{
	static mk_u32 r[CALL_LENGTH / 4 - 1];

	_OSDEP_ASSERT(size == 4 && off % 4 == 0 && "these are 32-bit registers");
	off = (off + (udi_ubit32_t)pio->offset) / 4;
	if (off < sizeof r / sizeof r[0]) {
		if (wr)
			r[off] = get32(b, 4);
		else
			put32(b, 4, r[off]);
		return;
	}
	_OSDEP_ASSERT(wr && "the call register is write-only");
#ifdef __x86_64__
	r[3] = (r[3] & 0xFFFF0000U) | (mk_u16)pio->pio_osinfo.addr;
	__asm__ __volatile__("inl %%dx, %%eax"
			     : "+a"(r[0]), "+b"(r[1]), "+c"(r[2]),
			       "+d"(r[3]), "+S"(r[4]), "+D"(r[5])
			     : : "memory", "cc");
#endif
}

POPS(mmio)
POPS(port)
POPS(cfg)
POPS(isadma)
POPS(regcall)

/*
 * An IDE channel in compatibility mode has no BARs of its own: it decodes
 * the ISA ports and interrupts on ISA line 14 or 15.
 */
static int
ide_compat(const mk_pci_dev_t *d, udi_ubit32_t channel)
{
	return d->cls == 1 && d->sub == 1 && !(d->progif & (1U << (2 * channel)));
}

/*
 * udi_pio_map: regset UDI_PCI_CONFIG_SPACE or BAR 0-5 of the node's
 * function.  The PCI binding owns the command register (drivers never
 * write it): turn on the BAR's decode and bus mastering here.  BARs 0-3 of
 * a compatibility mode IDE function are its ISA command and control ports.
 * On the platform bus the register sets are the device tree's `reg' entries.
 */
static void
map_memory(_udi_pio_handle_t *pio, mk_u64 base, mk_u64 size)
{
	void *va = mk_mmio_map(base, size);

	/* The flash of the AArch64 board is at address 0. */
	_OSDEP_ASSERT((va != NULL || base == 0) && "no memory for MMIO page tables");
	pio->pio_osinfo.addr = (unsigned long)va + pio->offset;
	pio->address_type = _UDI_PIO_MEM_SPACE;
	pio->pio_ops = &mmio_pops;
}

void
osdep_get_pio_mapping(void *handle, struct _udi_dev_node *node)
{
	_udi_pio_handle_t *pio = handle;
	int bdf = mk_udi_node_bdf(node);
	const mk_pci_dev_t *d = bdf < 0 ? NULL : mk_pci_find((mk_u32)bdf);
	const mk_plat_dev_t *p = bdf < 0 ? NULL : mk_plat_find((mk_u32)bdf);
	udi_ubit32_t r = pio->regset_idx;
	mk_u64 base, size;
	mk_u32 cmd;
	int io;

	if (p != NULL) {
		_OSDEP_ASSERT(r < MK_PLAT_REGS);
		_OSDEP_ASSERT(pio->length <= p->reg[r].size &&
			      pio->offset <= p->reg[r].size - pio->length);
		map_memory(pio, p->reg[r].base, p->reg[r].size);
		return;
	}
	_OSDEP_ASSERT(d != NULL && "PIO map on a node that no bus enumerated");
	pio->pio_osinfo.bdf = d->bdf;
	if (r == MK_ISA_DMA_REGS) {
		_OSDEP_ASSERT(d->isa != NULL && d->isa->dma != 0);
		_OSDEP_ASSERT(pio->length <= 0x40 && pio->offset <= 0x40 - pio->length);
		pio->pio_osinfo.addr = 0;
		pio->address_type = _UDI_PIO_IO_SPACE;
		pio->pio_ops = &isadma_pops;
		return;
	}
	if (r == MK_ISA_CALL_REGS) {
		_OSDEP_ASSERT(d->isa != NULL && d->isa->regcall && d->bar[0].io);
		_OSDEP_ASSERT(pio->length <= CALL_LENGTH &&
			      pio->offset <= CALL_LENGTH - pio->length);
		pio->pio_osinfo.addr = (unsigned long)d->bar[0].base;
		pio->address_type = _UDI_PIO_IO_SPACE;
		pio->pio_ops = &regcall_pops;
		return;
	}
	if (r == UDI_PCI_CONFIG_SPACE) {
		_OSDEP_ASSERT(d->isa == NULL);
		/* From 256 on it is PCI Express's extended space. Reads there
		 * return all ones if the machine has none. */
		_OSDEP_ASSERT(pio->length <= 4096 &&
			      pio->offset <= 4096 - pio->length);
		pio->pio_osinfo.addr = pio->offset;
		pio->address_type = _UDI_PIO_CFG_SPACE;
		pio->pio_ops = &cfg_pops;
		return;
	}
	_OSDEP_ASSERT(r <= UDI_PCI_BAR_5);
	if (r <= UDI_PCI_BAR_3 && ide_compat(d, r / 2)) {
		static const mk_u16 ports[4] = { 0x1F0, 0x3F6, 0x170, 0x376 };

		base = ports[r];
		size = r & 1 ? 1 : 8;
		io = 1;
	} else {
		base = d->bar[r].base;
		size = d->bar[r].size;
		io = d->bar[r].io;
	}
	_OSDEP_ASSERT(size != 0);
	_OSDEP_ASSERT(pio->length <= size && pio->offset <= size - pio->length);
	if (d->isa == NULL) {
		cmd = mk_pci_read(d->bdf, 0x04, 2);
		cmd |= 0x4 | (io ? 0x1 : 0x2);		/* master + decode */
		mk_pci_write(d->bdf, 0x04, 2, cmd);
	}
	if (io) {
		pio->pio_osinfo.addr = (unsigned long)(base + pio->offset);
		pio->address_type = _UDI_PIO_IO_SPACE;
		pio->pio_ops = &port_pops;
	} else {
		map_memory(pio, base, size);
	}
}

/* =============================================== (e) DMA =========== */
/*
 * RAM is identity mapped and every heap block is physically contiguous,
 * so a bus address is a pointer.  udi_dma_mem_alloc: one heap block.
 * udi_dma_buf_map: bounce the buffer range into one heap block (copy in
 * for DMA_OUT); unmap copies back for DMA_IN, or, when the udi_buf has no
 * memory there yet (an Rx buffer that is only reserved), gives it the
 * bounce block itself.  Elements are split at ELEMENT_LENGTH_BITS, and at
 * the boundaries that ADDR_FIXED_BITS sets (64 KiB for an ISA DMA page).
 * On x86-64 the heap has a part within reach of 24-bit ISA DMA (mk_osdep.c).
 */
#define CVAL(dmah, id) _UDI_CONSTRAINT_VAL((dmah)->dma_constraints->attributes, (id))

extern void _udi_mem_overwrite_buf(const void *src, udi_size_t src_len,
				   _udi_buf_t *dst, udi_size_t dst_off,
				   udi_size_t dst_len);

/* The first address that is out of reach, or 0: everything is within it. */
static udi_size_t
reach(udi_ubit32_t bits)
{
	return bits == 0 || bits >= 32 ? 0 : (udi_size_t)1 << bits;
}

udi_status_t
osdep_dma_prepare(struct _udi_dma_handle *dmah)
{
	osdep_dma_t *os = &dmah->dma_osinfo;
	udi_ubit32_t el = CVAL(dmah, UDI_DMA_ELEMENT_LENGTH_BITS);
	udi_ubit32_t fixed = CVAL(dmah, UDI_DMA_ADDR_FIXED_BITS);
	udi_ubit32_t type = CVAL(dmah, UDI_DMA_ADDR_FIXED_TYPE);
	os->bounce = os->elems = NULL;
	os->align = (udi_size_t)1 << CVAL(dmah, UDI_DMA_ELEMENT_ALIGNMENT_BITS);
	os->max_elem = (el == 0 || el >= 32) ? 0 : (udi_size_t)1 << el;
	/* A step smaller than the alignment would misalign elements 2.. */
	if (os->max_elem != 0 && os->max_elem < os->align)
		os->max_elem = 0;	/* caught by the element-count check */
	os->limit = reach(CVAL(dmah, UDI_DMA_DATA_ADDRESSABLE_BITS));
	os->boundary = fixed == 0 || fixed >= 32 ? 0 : (udi_size_t)1 << fixed;
	os->one_list = type == UDI_DMA_FIXED_LIST;
	if (os->boundary != 0 && (os->max_elem == 0 || os->max_elem > os->boundary))
		os->max_elem = os->boundary;
	/*
	 * env/common ignores this hook's status (udi_dma.c), so an
	 * unsatisfiable constraint must stop here, loudly.
	 */
	if (!mk_heap_reaches(os->limit) ||
	    !mk_heap_reaches(reach(CVAL(dmah, UDI_DMA_SCGTH_ADDRESSABLE_BITS))) ||
	    (os->boundary != 0 && (type == UDI_DMA_FIXED_VALUE || os->boundary < os->align)) ||
	    !(CVAL(dmah, UDI_DMA_SCGTH_FORMAT) & (UDI_SCGTH_32 | UDI_SCGTH_64)))
		mk_panic("udi: DMA constraints this host cannot meet "
			 "(address bits, fixed bits, or no list format)");
	return UDI_OK;
}

/*
 * Align small objects to the next power of two so they never cross a
 * page boundary. Larger objects are page aligned. With a boundary, that
 * applies up to its size, and build_scgth() splits what is longer there.
 */
static void *
dma_block(osdep_dma_t *os, udi_size_t len)
{
	udi_size_t a = 32, max = os->boundary > MK_PAGE ? os->boundary : MK_PAGE;

	if (os->boundary != 0 && os->one_list && len > os->boundary)
		return NULL;
	while (a < len && a < max)
		a <<= 1;
	return mk_heap_alloc_below(len ? len : 1, a > os->align ? a : os->align,
				   os->limit);
}

static void heap_xfree(void *c, udi_ubit8_t *p, udi_size_t n) { (void)c; (void)n; mk_heap_free(p); }
static _udi_xbops_t heap_xbops = { heap_xfree, NULL, NULL };

/*
 * env/common copies the driver's SCGTH_FORMAT constraint into the list
 * as is (after prepare).  Report exactly what is built: 32-bit elements
 * when allowed, one of DMA_/DRIVER_MAPPED.  Byte-swapped (big-endian)
 * DMA_MAPPED lists are not supported.
 */
static void
narrow_format(udi_scgth_t *sg)
{
	if (sg->scgth_format & UDI_SCGTH_32)
		sg->scgth_format &= ~UDI_SCGTH_64;
	if (sg->scgth_format & UDI_SCGTH_DRIVER_MAPPED)
		sg->scgth_format &= ~UDI_SCGTH_DMA_MAPPED;
	if (sg->scgth_must_swap)
		mk_panic("udi: byte-swapped DMA_MAPPED scatter/gather lists are not supported");
}

static udi_status_t
build_scgth(struct _udi_dma_handle *dmah, void *va, udi_size_t len)
{
	osdep_dma_t *os = &dmah->dma_osinfo;
	udi_scgth_t *sg = &dmah->dma_scgth;
	int is64 = (narrow_format(sg), (sg->scgth_format & UDI_SCGTH_64) != 0);
	udi_size_t esize = is64 ? sizeof (udi_scgth_element_64_t)
				: sizeof (udi_scgth_element_32_t);
	udi_size_t step = os->max_elem ? os->max_elem : (len ? len : 1);
	udi_size_t n = len ? (len + step - 1) / step : 1, i;
	udi_ubit32_t salign = CVAL(dmah, UDI_DMA_SCGTH_ALIGNMENT_BITS);
	udi_ubit32_t maxn = CVAL(dmah, UDI_DMA_SCGTH_MAX_ELEMENTS);	/* 0: any */

	/* No partial maps: a range needing more elements is refused. */
	if ((maxn != 0 && n > maxn) || n > 0xFFFF)
		return UDI_STAT_NOT_SUPPORTED;
	_OSDEP_ASSERT(os->elems == NULL);
	os->elems = mk_heap_alloc_below(n * esize, (udi_size_t)1 << salign,
					reach(CVAL(dmah, UDI_DMA_SCGTH_ADDRESSABLE_BITS)));
	if (os->elems == NULL)
		return UDI_STAT_RESOURCE_UNAVAIL;
	udi_memset(os->elems, 0, n * esize);
	for (i = 0; i < n; i++) {
		unsigned long bus = (unsigned long)va + i * step;
		udi_ubit32_t l = (udi_ubit32_t)(len - i * step < step ? len - i * step : step);

		if (is64) {
			udi_scgth_element_64_t *e = (udi_scgth_element_64_t *)os->elems + i;

			e->block_busaddr.first_32 = (udi_ubit32_t)bus;
			e->block_busaddr.second_32 = (udi_ubit32_t)(bus >> 16 >> 16);
			e->block_length = l;
		} else {
			udi_scgth_element_32_t *e = (udi_scgth_element_32_t *)os->elems + i;

			e->block_busaddr = (udi_ubit32_t)bus;
			e->block_length = l;
		}
	}
	if (is64)
		sg->scgth_elements.el64p = os->elems;
	else
		sg->scgth_elements.el32p = os->elems;
	sg->scgth_num_elements = (udi_ubit16_t)n;
	dmah->dma_scgth_size = n * esize;
	/* DMA_MAPPED: the first segment describes the list itself. */
	if (sg->scgth_format & UDI_SCGTH_DMA_MAPPED) {
		unsigned long lbus = (unsigned long)os->elems;

		if (is64) {
			sg->scgth_first_segment.el64.block_busaddr.first_32 = (udi_ubit32_t)lbus;
			sg->scgth_first_segment.el64.block_busaddr.second_32 = 0;
			sg->scgth_first_segment.el64.block_length = (udi_ubit32_t)(n * esize);
			sg->scgth_first_segment.el64.el_reserved = 0;
		} else {
			sg->scgth_first_segment.el32.block_busaddr = (udi_ubit32_t)lbus;
			sg->scgth_first_segment.el32.block_length = (udi_ubit32_t)(n * esize);
		}
	} else if (is64) {
		sg->scgth_first_segment.el64 = *sg->scgth_elements.el64p;
	} else {
		sg->scgth_first_segment.el32 = *sg->scgth_elements.el32p;
	}
	return UDI_OK;
}

void *
osdep_dma_mem_alloc(struct _udi_dma_handle *dmah, udi_size_t size, int flags)
{
	void *mem = dma_block(&dmah->dma_osinfo, size);

	/* a WAITOK path in env/common: never NULL (R5) */
	if (mem == NULL)
		mk_panic("udi: DMA memory exhausted (%lu bytes)", (unsigned long)size);
	if (build_scgth(dmah, mem, size) != UDI_OK)
		mk_panic("udi: udi_dma_mem_alloc of %lu bytes needs more elements "
			 "than the driver's constraints allow", (unsigned long)size);
	if (!(flags & UDI_MEM_NOZERO))
		udi_memset(mem, 0, size);
	return mem;
}

void
osdep_dma_mem_free(struct _udi_dma_handle *dmah)
{
	mk_heap_free(dmah->dma_mem);
	dmah->dma_mem = NULL;
}

void
osdep_dma_scgth_free(struct _udi_dma_handle *dmah)
{
	mk_heap_free(dmah->dma_osinfo.elems);
	dmah->dma_osinfo.elems = NULL;
	dmah->dma_scgth.scgth_num_elements = 0;
	dmah->dma_scgth_size = 0;
}

/* Synchronous: the map completes (or fails) on the first call. */
udi_boolean_t
osdep_dma_buf_map(struct _udi_dma_handle *dmah,
		  struct _udi_alloc_marshal *allocm, int waitflag)
{
	osdep_dma_t *os = &dmah->dma_osinfo;
	udi_size_t len = dmah->dma_maplen;
	udi_status_t st = UDI_OK;
	void *b;

	_OSDEP_ASSERT(os->bounce == NULL);
	if ((b = dma_block(os, len)) == NULL) {
		if (waitflag == UDI_NOWAIT)
			return FALSE;		/* the alloc daemon retries */
		st = UDI_STAT_RESOURCE_UNAVAIL;
	} else {
		if (dmah->dma_buf_flags & UDI_DMA_OUT)
			udi_buf_read((udi_buf_t *)dmah->dma_buf,
				     dmah->dma_buf_base, len, b);
		else
			udi_memset(b, 0, len);
		if ((st = build_scgth(dmah, b, len)) != UDI_OK) {
			mk_heap_free(b);
		} else {
			os->bounce = b;
			dmah->dma_buf_offset = dmah->dma_buf_base + len;
		}
	}
	allocm->_u.dma_buf_map_result.scgth = &dmah->dma_scgth;
	allocm->_u.dma_buf_map_result.complete = (st == UDI_OK);
	allocm->_u.dma_buf_map_result.status = st;
	allocm->_u.dma_buf_map_request.state = 255;
	return TRUE;
}

static udi_size_t
buf_backed(_udi_buf_t *buf)		/* bytes with real memory behind them */
{
	_udi_buf_dataseg_t *s;
	udi_size_t n = 0;

	for (s = buf->buf_contents; s != NULL; s = s->bd_next)
		if (s->bd_start != NULL)
			n += s->bd_end - s->bd_start;
	return n;
}

void
osdep_dma_buf_unmap(struct _udi_dma_handle *dmah)
{
	osdep_dma_t *os = &dmah->dma_osinfo;
	_udi_buf_t *buf = dmah->dma_buf;
	udi_size_t base = dmah->dma_buf_base, n, zero = 0;

	if (os->bounce == NULL)
		return;
	if (dmah->dma_buf_flags & UDI_DMA_IN) {
		osdep_pio_fence();
		n = buf->buf.buf_size > base ? buf->buf.buf_size - base : 0;
		if (n > dmah->dma_maplen)
			n = dmah->dma_maplen;
		if (buf_backed(buf) < base + n) {
			/* reserved only: hand the bounce block over */
			_OSDEP_ASSERT(base == 0 && "DMA_IN at an offset into a short buf");
			_udi_buf_write_sync(os->bounce, dmah->dma_maplen, n, buf,
					    &base, &zero, &heap_xbops, NULL);
			os->bounce = NULL;
			return;
		}
		if (n != 0)
			_udi_mem_overwrite_buf(os->bounce, n, buf, base, n);
	}
	mk_heap_free(os->bounce);
	os->bounce = NULL;
}

void
osdep_dma_buf_map_discard(struct _udi_alloc_marshal *allocm)
{
	_udi_dma_handle_t *dmah = allocm->_u.dma_buf_map_result.dmah;

	mk_heap_free(dmah->dma_osinfo.bounce);
	dmah->dma_osinfo.bounce = NULL;
	osdep_dma_scgth_free(dmah);
}

/* =============================================== (f) interrupts ==== */
/*
 * The kernel masks a claimed line and flags it; mk_udi_run_isrs (from
 * the main loop) runs every ISR on the line -- the bridge mapper's,
 * which runs the driver's preprocessing trans list, which clears the
 * device's interrupt -- then unmasks it.  Lines may be shared.  An IDE
 * function with both channels in compatibility mode has two lines.
 */
#define NISR	64
static struct {
	int	used;
	mk_u32	lines;			/* bit per line */
	int	(*isr)(void *);
	void	*ctx;
} isrs[NISR];

udi_status_t
osdep_register_isr(int (*isr)(void *), udi_cb_t *gcb, void *ctx,
		   void *enum_osinfo, void *attach_osinfo)
{
	mk_u32 bdf = ((osdep_bridge_child_t *)enum_osinfo)->bdf;
	const mk_pci_dev_t *d = mk_pci_find(bdf);
	const mk_plat_dev_t *p = mk_plat_find(bdf);
	udi_index_t idx = UDI_MCB(gcb, udi_intr_attach_cb_t)->interrupt_idx;
	mk_u32 lines;
	int i, line, level;

	if (p != NULL) {
		if (idx >= MK_PLAT_IRQS || p->irq[idx] == 0)
			return UDI_STAT_RESOURCE_UNAVAIL;
		lines = 1U << p->irq[idx];
		level = !(p->edge >> idx & 1);
	} else if (d == NULL || idx >= MK_ISA_IRQS) {
		return UDI_STAT_RESOURCE_UNAVAIL;
	} else if (ide_compat(d, 0) && ide_compat(d, 1)) {
		if (idx != 0)
			return UDI_STAT_RESOURCE_UNAVAIL;
		lines = 1U << 14 | 1U << 15;
		level = 0;
	} else {
		line = d->isa != NULL ? d->isa->irq[idx] : idx == 0 ? d->irq : 0;
		if (line == 0 || line >= MK_IRQ_LINES)
			return UDI_STAT_RESOURCE_UNAVAIL;
		lines = 1U << line;
		level = d->isa == NULL;
	}
	for (i = 0; i < NISR && isrs[i].used; i++)
		;
	if (i == NISR)
		return UDI_STAT_RESOURCE_UNAVAIL;
	isrs[i].used = 1;
	isrs[i].lines = lines;
	isrs[i].isr = isr;
	isrs[i].ctx = ctx;
	((osdep_intr_t *)attach_osinfo)->slot = i;
	for (line = 1; line < MK_IRQ_LINES; line++)
		if (lines & (1U << line))
			mk_irq_claim(line, level);
	return UDI_OK;
}

udi_status_t
osdep_unregister_isr(int (*isr)(void *), udi_cb_t *gcb, void *ctx,
		     void *enum_osinfo, void *attach_osinfo)
{
	int i = ((osdep_intr_t *)attach_osinfo)->slot, j, line;

	(void)isr; (void)gcb; (void)ctx; (void)enum_osinfo;
	_OSDEP_ASSERT(i >= 0 && i < NISR && isrs[i].used);
	isrs[i].used = 0;
	for (line = 1; line < MK_IRQ_LINES; line++) {
		if (!(isrs[i].lines & (1U << line)))
			continue;
		for (j = 0; j < NISR; j++)
			if (isrs[j].used && (isrs[j].lines & (1U << line)))
				break;		/* still shared */
		if (j == NISR)
			mk_irq_release(line);
	}
	return UDI_OK;
}

/* The ISR argument is a pointer to its slot number. */
void *
osdep_get_isr_context(void *arg)
{
	return isrs[*(int *)arg].ctx;
}

int
mk_udi_run_isrs(void)
{
	mk_u32 lines = mk_irq_take();
	int line, i, did = 0;

	for (line = 0; lines; line++, lines >>= 1) {
		if (!(lines & 1))
			continue;
		for (i = 0; i < NISR; i++)
			if (isrs[i].used && (isrs[i].lines & (1U << line))) {
				int slot = i;

				if (!(isrs[i].isr(&slot) & UDI_INTR_UNCLAIMED))
					did = 1;
			}
		mk_irq_unmask(line);
	}
	return did;
}
