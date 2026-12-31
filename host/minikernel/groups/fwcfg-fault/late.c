/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * QEMU's device finishes DMA at once and never fails a read. This is the
 * unchanged driver with a step between it and the environment. While test.c
 * sets fwcfg_hold, DMA does not start: the driver sees its descriptor
 * unchanged. The device gets it when the driver looks again afterwards, or if
 * it has given up, just before the bus is unbound. fwcfg_fault changes other
 * things that the driver sees.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include <udi_pci.h>
#include "fault.h"

static void late_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb,
		       udi_pio_handle_t handle, udi_index_t label, udi_buf_t *buf,
		       void *mem);
static void late_map(udi_pio_map_call_t *callback, udi_cb_t *gcb,
		     udi_ubit32_t regset, udi_ubit32_t offset, udi_ubit32_t length,
		     udi_pio_trans_t *list, udi_ubit16_t n, udi_ubit16_t attributes,
		     udi_ubit32_t pace, udi_index_t domain);
static void late_timer(udi_timer_expired_call_t *callback, udi_cb_t *gcb,
		       udi_time_t interval);
static void late_constraints(udi_dma_constraints_attr_set_call_t *callback,
			     udi_cb_t *gcb, udi_dma_constraints_t constraints,
			     const udi_dma_constraints_attr_spec_t *attrs,
			     udi_ubit16_t n, udi_ubit8_t flags);
static void late_mem(udi_dma_mem_alloc_call_t *callback, udi_cb_t *gcb,
		     udi_dma_constraints_t constraints, udi_ubit8_t flags,
		     udi_ubit16_t n, udi_size_t size, udi_size_t gap);
static void late_bus_bind(udi_bus_bind_cb_t *cb);
static void late_bus_unbind(udi_bus_bind_cb_t *cb);
#define udi_pio_trans late_trans
#define udi_pio_map late_map
#define udi_timer_start late_timer
#define udi_dma_constraints_attr_set late_constraints
#define udi_dma_mem_alloc late_mem
#define udi_bus_bind_req late_bus_bind
#define udi_bus_unbind_req late_bus_unbind
#include "fwcfg.c"
#undef udi_pio_trans
#undef udi_pio_map
#undef udi_timer_start
#undef udi_dma_constraints_attr_set
#undef udi_dma_mem_alloc
#undef udi_bus_bind_req
#undef udi_bus_unbind_req

static udi_boolean_t held;		/* a descriptor that the device has not seen */
static udi_boolean_t of_dma;		/* the trans list that runs: its handle */
static udi_index_t what;		/* and its label */

/* The list has run. Change its results, or fail it. */
static udi_status_t
spoil(rdata_t *rd, udi_status_t st)
{
	int f = fwcfg_fault;
	udi_ubit32_t i;

	if (!of_dma && what == L_PROBE) {
		if (f == F_SIGNATURE)
			rd->data[3] ^= 1;
		return f == F_PROBE_IO ? UDI_STAT_HW_PROBLEM : st;
	}
	if (of_dma && what == L_SIGNATURE) {
		if (f == F_DMA_SIGNATURE || f == F_REGS_IO)
			rd->mem[M_KEY] = rd->mem[M_SKIP] = 0xFFFFFFFFUL;
		return st;
	}
	if (f == (of_dma ? F_KICK_IO : F_REGS_IO))
		return UDI_STAT_HW_PROBLEM;
	if (rd->a_key != KEY_DIRECTORY)
		return st;
	if (f == F_COUNT && rd->a_off == 0)
		udi_memset(rd->data, 0xFF, DIR_HEADER);
	if (f == F_KEYS && rd->a_off != 0)
		for (i = 0; i < rd->a_len; i += DIR_ENTRY)
			rd->data[i + DIR_KEY] |= KEY_WRITE >> 8;
	return st;
}

static void
late_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	pio_done(gcb, buf, spoil(gcb->context, st), result);
}

static void
late_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb, udi_pio_handle_t handle,
	   udi_index_t label, udi_buf_t *buf, void *mem)
{
	rdata_t *rd = gcb->context;

	udi_assert(callback == pio_done && !held);
	of_dma = handle == rd->dma_regs;
	what = label;
	if (of_dma && label == L_KICK) {
		if (fwcfg_fault == F_ERROR || fwcfg_fault == F_DIRECTORY) {
			put_be32(rd->area.va + D_CONTROL, CTL_ERROR);
			callback(gcb, buf, UDI_OK, 0);
			return;
		}
		if (fwcfg_hold) {
			held = TRUE;
			callback(gcb, buf, UDI_OK, 0);
			return;
		}
	}
	udi_pio_trans(late_done, gcb, handle, label, buf, mem);
}

/* The driver waits a millisecond before it looks again. */
static void
late_timer(udi_timer_expired_call_t *callback, udi_cb_t *gcb, udi_time_t interval)
{
	rdata_t *rd = gcb->context;

	if (held && fwcfg_hold > 0)
		fwcfg_hold--;
	if (held && !fwcfg_hold) {
		held = FALSE;
		udi_pio_trans(late_done, gcb, rd->dma_regs, L_KICK, NULL, rd->mem);
	} else
		udi_timer_start(callback, gcb, interval);
}

static void
late_ended(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	rdata_t *rd = gcb->context;

	(void)buf;
	(void)result;
	if (st == UDI_OK && be32(rd->area.va + D_CONTROL) == 0)
		fwcfg_late_ends++;
	udi_bus_unbind_req(UDI_MCB(gcb, udi_bus_bind_cb_t));
}

static void
late_bus_unbind(udi_bus_bind_cb_t *cb)
{
	rdata_t *rd = UDI_GCB(cb)->context;

	if (!held) {
		udi_bus_unbind_req(cb);
		return;
	}
	held = FALSE;
	udi_pio_trans(late_ended, UDI_GCB(cb), rd->dma_regs, L_KICK, NULL, rd->mem);
}

static void
late_map(udi_pio_map_call_t *callback, udi_cb_t *gcb, udi_ubit32_t regset,
	 udi_ubit32_t offset, udi_ubit32_t length, udi_pio_trans_t *list, udi_ubit16_t n,
	 udi_ubit16_t attributes, udi_ubit32_t pace, udi_index_t domain)
{
	if (fwcfg_fault == (list == dma_list ? F_MAP_DMA : F_MAP_REGS))
		callback(gcb, UDI_NULL_PIO_HANDLE);
	else
		udi_pio_map(callback, gcb, regset, offset, length, list, n, attributes,
			    pace, domain);
}

static void
late_constraints(udi_dma_constraints_attr_set_call_t *callback, udi_cb_t *gcb,
		 udi_dma_constraints_t constraints,
		 const udi_dma_constraints_attr_spec_t *attrs, udi_ubit16_t n,
		 udi_ubit8_t flags)
{
	if (fwcfg_fault == F_CONSTRAINTS)
		callback(gcb, UDI_NULL_DMA_CONSTRAINTS, UDI_STAT_NOT_SUPPORTED);
	else
		udi_dma_constraints_attr_set(callback, gcb, constraints, attrs, n, flags);
}

static void
late_got_mem(udi_cb_t *gcb, udi_dma_handle_t h, void *mem, udi_size_t gap,
	     udi_boolean_t single, udi_scgth_t *sg, udi_boolean_t must_swap)
{
	got_dma(gcb, h, mem, gap, single && fwcfg_fault != F_MEMORY, sg, must_swap);
}

static void
late_mem(udi_dma_mem_alloc_call_t *callback, udi_cb_t *gcb,
	 udi_dma_constraints_t constraints, udi_ubit8_t flags, udi_ubit16_t n,
	 udi_size_t size, udi_size_t gap)
{
	udi_assert(callback == got_dma);
	udi_dma_mem_alloc(late_got_mem, gcb, constraints, flags, n, size, gap);
}

/* The bus never hears of a bind that it refuses. */
static void
late_bus_bind(udi_bus_bind_cb_t *cb)
{
	if (fwcfg_fault == F_BUS)
		bus_bind_ack(cb, UDI_NULL_DMA_CONSTRAINTS, 0, UDI_STAT_CANNOT_BIND);
	else
		udi_bus_bind_req(cb);
}
