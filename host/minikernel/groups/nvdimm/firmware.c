/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* The part of a host with ACPI: find the NFIT and make the device ACPI0012 with
 * the register sets that udi_nvdimm wants. The minikernel has no ACPI, and
 * QEMU's device tree does not mention NVDIMMs. Offsets are those of ACPI 6.5. */
#include "firmware.h"
#ifdef MK_VIRT
#include "fdt.h"
#endif

mk_u8 *nfit;
mk_u32 nfit_size;
struct memory nvdimm[5];
int nvdimms;

static mk_u64
le(const mk_u8 *p, int bytes)
{
	mk_u64 v = 0;

	while (bytes-- > 0)
		v = v << 8 | p[bytes];
	return v;
}

/* Follow the root pointer to the NFIT. All addresses in the tables count from
 * `base'. */
static void
find_nfit(mk_u8 *base, const mk_u8 *rsdp)
{
	int wide = rsdp[15] >= 2;			/* an XSDT */
	mk_u8 *root = base + (wide ? le(rsdp + 24, 8) : le(rsdp + 16, 4)), *t;
	mk_u32 at, size = (mk_u32)le(root + 4, 4);

	if (memcmp(root, wide ? "XSDT" : "RSDT", 4) != 0)
		mk_panic("nvdimm: no %cSDT", wide ? 'X' : 'R');
	for (at = 36; at < size; at += wide ? 8 : 4) {
		t = base + le(root + at, wide ? 8 : 4);
		if (memcmp(t, "NFIT", 4) == 0) {
			nfit = t;
			nfit_size = (mk_u32)le(t + 4, 4);
			return;
		}
	}
	mk_panic("nvdimm: no NFIT");
}

/* The ranges of type persistent memory, whose UUID begins with 66F0D379. */
static void
find_ranges(void)
{
	mk_u32 at;

	for (at = 40; at < nfit_size; at += (mk_u32)le(nfit + at + 2, 2)) {
		if (le(nfit + at, 2) != 0 || le(nfit + at + 16, 4) != 0x66F0D379)
			continue;
		if (nvdimms == 5)
			mk_panic("nvdimm: too many ranges");
		nvdimm[nvdimms].base = le(nfit + at + 32, 8);
		nvdimm[nvdimms].size = le(nfit + at + 40, 8);
		mk_printf("nvdimm range %d: %lx+%lx\n", nvdimms, nvdimm[nvdimms].base,
			  nvdimm[nvdimms].size);
		nvdimms++;
	}
}

#ifndef MK_VIRT

/* SeaBIOS has put the tables into memory. test.c declares the device in the
 * kernel's table of PC devices, which has no room for addresses above 4 GiB:
 * they go directly into the entry that came of it. */
void
publish_nvdimms(void)
{
	mk_pci_dev_t *d = 0;
	mk_u8 *p;
	int i;

	for (p = (mk_u8 *)0xE0000; memcmp(p, "RSD PTR ", 8) != 0; p += 16)
		if (p == (mk_u8 *)0xFFFF0)
			mk_panic("nvdimm: no ACPI");
	find_nfit(0, p);
	find_ranges();
	for (i = 0; i < mk_pci_count(); i++)
		if (mk_pci_dev(i)->vendor == MK_ISA_VENDOR &&
		    mk_pci_dev(i)->device == NVDIMM_ACPI_ID)
			d = (mk_pci_dev_t *)mk_pci_dev(i);
	if (!d)
		mk_panic("nvdimm: test.c does not declare the device");
	d->bar[0].base = (mk_uptr)nfit;
	d->bar[0].size = nfit_size;
	for (i = 0; i < nvdimms; i++) {
		d->bar[i + 1].base = nvdimm[i].base;
		d->bar[i + 1].size = nvdimm[i].size;
	}
}

#else

/* Without firmware the tables are still in fw_cfg, and nobody has computed
 * the checksums or turned the offsets in them into addresses. */
static mk_u8 tables[1UL << 18], rsdp[36];

static mk_u32
fw_be(int bytes)
{
	mk_u32 v = 0;

	for (; bytes > 0; bytes--) {
		v = v << 8 | REG8(VIRT_FW_CFG);
		mk_io_fence();
	}
	return v;
}

static void
fw_select(unsigned item)
{
	mk_io_fence();
	REG16(VIRT_FW_CFG + 8) = (mk_u16)(item >> 8 | item << 8);
	mk_io_fence();
}

static void
fw_file(const char *name, mk_u8 *to, mk_u32 room)
{
	mk_u32 count, size, i;
	unsigned item;
	char s[56];

	fw_select(0x19);			/* the directory */
	for (count = fw_be(4); count; count--) {
		size = fw_be(4);
		item = fw_be(2);
		(void)fw_be(2);
		for (i = 0; i < sizeof s; i++)
			s[i] = (char)fw_be(1);
		s[55] = 0;
		if (fdt_strcmp(s, name) != 0)
			continue;
		if (size > room)
			mk_panic("nvdimm: %s has %u bytes", name, size);
		fw_select(item);
		for (i = 0; i < size; i++)
			to[i] = (mk_u8)fw_be(1);
		return;
	}
	mk_panic("nvdimm: no file %s", name);
}

static mk_u32
be32(const mk_u8 *p)
{
	return (mk_u32)p[0] << 24 | (mk_u32)p[1] << 16 | (mk_u32)p[2] << 8 | p[3];
}

static mk_u8 *
put32(mk_u8 *p, mk_u32 v)
{
	p[0] = (mk_u8)(v >> 24);
	p[1] = (mk_u8)(v >> 16);
	p[2] = (mk_u8)(v >> 8);
	p[3] = (mk_u8)v;
	return p + 4;
}

/* The offset of a name in the tree's block of strings. */
static mk_u32
string(const mk_u8 *tree, const char *name)
{
	const char *s = (const char *)tree + be32(tree + 12);
	mk_u32 at, size = be32(tree + 32);

	for (at = 0; at < size; at += (mk_u32)strlen(s + at) + 1)
		if (fdt_strcmp(s + at, name) == 0)
			return at;
	mk_panic("nvdimm: no property %s in the device tree", name);
}

/* Add the node as the last child of the root. The kernel has not looked at
 * the tree yet. The linker script leaves 2 MiB for it. */
static void
add_node(mk_u8 *tree)
{
	static const char name[12] = "acpi-nvdimm", id[12] = "ACPI0012";
	mk_u32 compatible = string(tree, "compatible"), reg = string(tree, "reg");
	mk_u32 off = be32(tree + 8), size = be32(tree + 36), strings = be32(tree + 12);
	mk_u32 total = strings + be32(tree + 32), regs = 16 * (mk_u32)(nvdimms + 1);
	mk_u32 more = 4 + 12 + 12 + 12 + 12 + regs + 4;
	mk_u8 *p = tree + off + size - 8;	/* the end of the root, the end */
	int i;

	if (be32(p) != 2 || be32(p + 4) != 9 || strings < off + size ||
	    total + more > (1U << 21))
		mk_panic("nvdimm: unexpected layout of the device tree");
	memmove(p + more, p, tree + total - p);
	p = put32(p, 1);			/* begin node */
	memcpy(p, name, sizeof name);
	p = put32(p + sizeof name, 3);		/* property */
	p = put32(p, sizeof "ACPI0012");
	p = put32(p, compatible);
	memcpy(p, id, sizeof id);
	p = put32(p + sizeof id, 3);
	p = put32(p, regs);
	p = put32(p, reg);
	p = put32(p, (mk_u32)((mk_uptr)nfit >> 32));	/* two cells each */
	p = put32(p, (mk_u32)(mk_uptr)nfit);
	p = put32(p, 0);
	p = put32(p, nfit_size);
	for (i = 0; i < nvdimms; i++) {
		p = put32(p, (mk_u32)(nvdimm[i].base >> 32));
		p = put32(p, (mk_u32)nvdimm[i].base);
		p = put32(p, (mk_u32)(nvdimm[i].size >> 32));
		p = put32(p, (mk_u32)nvdimm[i].size);
	}
	(void)put32(p, 2);			/* end node */
	(void)put32(tree + 36, size + more);
	(void)put32(tree + 12, strings + more);
	if (be32(tree + 4) < total + more)
		(void)put32(tree + 4, total + more);
}

void
publish_nvdimms(void)
{
	mk_u8 sum = 0;
	mk_u32 i;

	fw_file("etc/acpi/rsdp", rsdp, sizeof rsdp);
	fw_file("etc/acpi/tables", tables, sizeof tables);
	find_nfit(tables, rsdp);
	for (i = 0; i < nfit_size; i++)
		sum = (mk_u8)(sum + nfit[i]);
	nfit[9] = (mk_u8)(nfit[9] - sum);
	find_ranges();
	add_node((mk_u8 *)VIRT_RAM);
}

#endif
