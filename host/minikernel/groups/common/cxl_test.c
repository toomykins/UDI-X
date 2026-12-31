/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* See cxl_test.h. */
#define UDI_VERSION	0x101
#define UDI_GIO_VERSION	0x101
#include <udi_env.h>
#include "cxl_test.h"

mk_u64
cxl_get(const mk_u8 *p, int bytes)
{
	mk_u64 v = 0;

	while (bytes-- > 0)
		v = v << 8 | p[bytes];
	return v;
}

void
cxl_put(mk_u8 *p, mk_u64 v, int bytes)
{
	for (; bytes-- > 0; v >>= 8)
		*p++ = (mk_u8)v;
}

void
cxl_fill(mk_u8 *p, mk_u32 seed, unsigned long len)
{
	unsigned long i;

	for (i = 0; i < len; i++)
		p[i] = mk_pattern(seed, (mk_u32)i);
}

int
cxl_variant(const char *name)
{
	return strlen(name) == strlen(mk_variant()) &&
	       memcmp(name, mk_variant(), strlen(name)) == 0;
}

int
cxl_unit(mk_u64 serial)
{
	mk_u8 b[CXLMEM_INFO_SIZE];
	int k;

	for (k = 0; k < mk_gio_units(); k++)
		if (mk_gio(k, CXLMEM_OP_INFO, 0, b, sizeof b, MS) == UDI_OK &&
		    cxl_get(b + CXLMEM_INFO_SERIAL, 8) == serial)
			return k;
	return -1;
}

unsigned
cxl_do(int unit, unsigned op, unsigned long offset)
{
	return mk_gio(unit, op, offset, 0, 0, MS);
}

long
cxl_ask(int unit, unsigned op, unsigned long offset, void *buf, unsigned long len)
{
	mk_u64 end = mk_ticks + MS;
	unsigned long actual;
	unsigned st;

	memset(buf, 0xEE, len);
	if (mk_gio_start(unit, 0, op, offset, buf, len) != 0)
		return mk_fail("op %x not sent", op) - 1;
	while (!mk_gio_done(unit, 0, &st, &actual)) {
		if (mk_ticks > end)
			return mk_fail("op %x: no answer", op) - 1;
		mk_udi_run(1);
	}
	if (st != UDI_OK || actual > len)
		return mk_fail("op %x: status %x, %lu bytes", op, st, actual) - 1;
	return (long)actual;
}

int
cxl_event(int unit, unsigned before, unsigned code, unsigned long ms)
{
	mk_u64 end = mk_ticks + ms;
	unsigned last = 0;

	while (mk_gio_events(unit, &last) == before) {
		if (mk_ticks > end)
			return mk_fail("no event %u", code);
		mk_udi_run(1);
	}
	return last == code || mk_fail("event %u instead of %u", last, code);
}

unsigned
cxl_map(int unit, const cxl_map_t *m)
{
	mk_u8 b[CXLMEM_MAP_SIZE];

	cxl_put(b + CXLMEM_MAP_BASE, m->base, 8);
	cxl_put(b + CXLMEM_MAP_BYTES, m->bytes, 8);
	cxl_put(b + CXLMEM_MAP_DPA, m->dpa, 8);
	cxl_put(b + CXLMEM_MAP_WAYS, m->ways, 4);
	cxl_put(b + CXLMEM_MAP_GRANULARITY, m->granularity, 4);
	return mk_gio(unit, CXLMEM_OP_MAP, 0, b, sizeof b, MS);
}

int
cxl_decoder(int unit, unsigned n, const cxl_map_t *m)
{
	mk_u8 b[CXLMEM_MAP_SIZE];
	static const cxl_map_t none;
	unsigned st = mk_gio(unit, CXLMEM_OP_DECODER, n, b, sizeof b, MS);

	if (m == 0)
		m = &none;
	if (st != UDI_OK || cxl_get(b + CXLMEM_MAP_BASE, 8) != m->base ||
	    cxl_get(b + CXLMEM_MAP_BYTES, 8) != m->bytes ||
	    cxl_get(b + CXLMEM_MAP_DPA, 8) != m->dpa ||
	    cxl_get(b + CXLMEM_MAP_WAYS, 4) != m->ways ||
	    cxl_get(b + CXLMEM_MAP_GRANULARITY, 4) != m->granularity)
		return mk_fail("decoder %u: status %x, %lx+%lx from %lx, %lu ways of %lu", n,
			       st, cxl_get(b, 8), cxl_get(b + 8, 8), cxl_get(b + 16, 8),
			       cxl_get(b + 24, 4), cxl_get(b + 28, 4));
	return 1;
}

volatile mk_u32 *
cxl_component(mk_u64 base, unsigned id)
{
	volatile mk_u32 *r = (volatile mk_u32 *)mk_mmio_map(base + 0x1000, 0x1000);
	unsigned i;

	for (i = 1; i <= r[0] >> 24; i++)
		if ((r[i] & 0xFFFF) == id)
			return r + (r[i] >> 20) / 4;
	mk_panic("cxl: no capability %u at %lx", id, base);
}

mk_u32
cxl_control(const mk_pci_dev_t *dev)
{
	mk_u32 at;

	for (at = 0x100; at != 0; at = mk_pci_read(dev->bdf, at, 4) >> 20)
		if (mk_pci_read(dev->bdf, at + 4, 2) == 0x1E98 &&
		    mk_pci_read(dev->bdf, at + 8, 2) == 0)
			return at + 0x0C;
	mk_panic("cxl: no DVSEC for devices");
}

int
cxl_is_quiet(const mk_pci_dev_t *dev)
{
	volatile mk_u32 *ras = cxl_component(dev->bar[0].base, 2);
	volatile mk_u32 *hdm = cxl_component(dev->bar[0].base, 5);
	mk_u32 ctrl = mk_pci_read(dev->bdf, cxl_control(dev), 2);
	unsigned i;

	if (ctrl == 0 || (ctrl & 4))
		return mk_fail("device control is %x", ctrl);
	if (ras[1] != 0x1CFFF || ras[4] != 0x7F)
		return mk_fail("error masks are %x, %x", ras[1], ras[4]);
	if (hdm[1] & 2)
		return mk_fail("the decoders are on");
	for (i = 0; i < 4; i++)
		if ((hdm[4 + 8 * i + 4] & 0x600) || hdm[4 + 8 * i + 2] || hdm[4 + 8 * i + 3])
			return mk_fail("decoder %u is in use", i);
	return 1;
}

int
cxl_unload(void)
{
	_udi_MA_destroy_driver_by_name("udi_cxlmem");
	mk_udi_run(20);
	return (!mk_bound("udi_cxlmem") && !mk_bound("giomap")) || mk_fail("not unloaded");
}

static int
load_module(const char *name, int units)
{
	unsigned st = mk_load(name);

	mk_udi_run(50);
	return (st == UDI_OK && mk_gio_units() == units) ||
	       mk_fail("load %s: status %x, %d units", name, st, mk_gio_units());
}

int
cxl_load(int units)
{
	return load_module("udi_cxlmem", units);
}

int
cxl_reload(int units)
{
	return cxl_unload() && cxl_load(units);
}

int
cxl_new_clients(int units)
{
	_udi_MA_destroy_driver_by_name("giomap");
	mk_udi_run(20);
	if (mk_gio_units() != 0 || mk_bound("udi_cxlmem") != units)
		return mk_fail("%d clients and %d devices without clients", mk_gio_units(),
			       mk_bound("udi_cxlmem"));
	return load_module("giomap", units);
}
