/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * QEMU's device is never busy when the guest looks, and never fails. This is
 * the unchanged driver with a step between it and the environment. While
 * test.c sets erst_hold, the first operation does not end: the driver sees the
 * busy bit from then on. erst_fault changes other things that it sees.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>
#include "fault.h"

static void held_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb,
		       udi_pio_handle_t handle, udi_index_t label, udi_buf_t *buf,
		       void *mem);
static void held_map(udi_pio_map_call_t *callback, udi_cb_t *gcb,
		     udi_ubit32_t regset, udi_ubit32_t offset, udi_ubit32_t length,
		     udi_pio_trans_t *list, udi_ubit16_t n, udi_ubit16_t attributes,
		     udi_ubit32_t pace, udi_index_t domain);
static void held_bus_bind(udi_bus_bind_cb_t *cb);
#define udi_pio_trans held_trans
#define udi_pio_map held_map
#define udi_bus_bind_req held_bus_bind
#include "erst.c"
#undef udi_pio_trans
#undef udi_pio_map
#undef udi_bus_bind_req

/* The trans list that ran is `what'. Change its results, or fail it. */
static udi_status_t
spoil(rdata_t *rd, int what, udi_status_t st)
{
	static const udi_ubit8_t fails[] = {	/* from F_READY_IO on */
		READY, PUT, EXECUTE, GET, SCAN
	};
	udi_ubit32_t *w = rd->mem, i;
	int f = erst_fault;

	if ((f == F_BARS_IO && what == SIZE_BARS) || (f == F_PROBE_IO && what == PROBE) ||
	    (f >= F_READY_IO && f <= F_SCAN_IO && what == fails[f - F_READY_IO]))
		return UDI_STAT_HW_PROBLEM;
	switch (what) {
	case SIZE_BARS:
		if (f == F_BAR0_NONE)
			w[M_SIZES] = 0;
		else if (f == F_BAR1_64BIT)
			w[M_SIZES + 1] |= 4;
		else if (f == F_BAR1_SMALL)
			w[M_SIZES + 1] = 0xFFFFF800UL;
		break;
	case PROBE:
		if (f == F_SILENT)
			for (i = M_ECHO; i < M_BEGIN; i++)
				w[i] = ONES;
		else if (f == F_SIZE_ODD)
			w[M_LENGTH] = 6144;
		else if (f == F_SIZE_SMALL)
			w[M_LENGTH] = 2048;
		else if (f == F_SIZE_OVER_BAR)
			w[M_LENGTH] = 2 * rd->record_size;
		else if (f == F_SIZE_HIGH)
			w[M_LENGTH + 1] = 1;
		else if (f == F_NVRAM)
			w[M_ATTR] |= ATTR_NVRAM;
		break;
	case EXECUTE:
		if (f == F_STATUS_FAILED)
			w[M_STATUS] = 3;
		else if (f == F_STATUS_ONES)
			w[M_STATUS] = ONES;
		break;
	case GET:
		if (rd->at != 0)
			break;
		if (f == F_LENGTH_SMALL)
			w[M_DATA + REC_LENGTH / 4] = ERST_RECORD_MIN - 1;
		else if (f == F_LENGTH_OVER)
			w[M_DATA + REC_LENGTH / 4] = rd->record_size + 1;
		else if (f == F_LENGTH_ONES)
			w[M_DATA + REC_LENGTH / 4] = ONES;
		break;
	case REWIND:
	case SCAN:
		if (f == F_LIST_ENDLESS || (f == F_LIST_ZERO && what == SCAN))
			for (i = 0; i < 2 * w[M_NUMBER]; i++)
				w[M_DATA + i] = f == F_LIST_ENDLESS;
		break;
	}
	return st;
}

static void
held_done(udi_cb_t *gcb, udi_buf_t *buf, udi_status_t st, udi_ubit16_t result)
{
	static udi_boolean_t held;
	rdata_t *rd = gcb->context;

	if (!erst_hold)
		held = FALSE;
	else if (rd->io == EXECUTE)
		held = TRUE;
	if (held)
		rd->mem[M_BUSY] |= BUSY;
	st = spoil(rd, rd->io, st);
	io_done(gcb, buf, st, result);
}

static void
held_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb, udi_pio_handle_t handle,
	   udi_index_t label, udi_buf_t *buf, void *mem)
{
	udi_assert(callback == io_done);
	udi_pio_trans(held_done, gcb, handle, label, buf, mem);
}

static void
held_map(udi_pio_map_call_t *callback, udi_cb_t *gcb, udi_ubit32_t regset,
	 udi_ubit32_t offset, udi_ubit32_t length, udi_pio_trans_t *list, udi_ubit16_t n,
	 udi_ubit16_t attributes, udi_ubit32_t pace, udi_index_t domain)
{
	if ((erst_fault == F_MAP_CONFIG && list == cfg_list) ||
	    (erst_fault == F_MAP_REGS && list == reg_list) ||
	    (erst_fault == F_MAP_BUFFER && list == buffer_list))
		callback(gcb, UDI_NULL_PIO_HANDLE);
	else
		udi_pio_map(callback, gcb, regset, offset, length, list, n, attributes,
			    pace, domain);
}

/* The bus never hears of a bind that it refuses. */
static void
held_bus_bind(udi_bus_bind_cb_t *cb)
{
	if (erst_fault == F_BUS)
		bus_bind_ack(cb, UDI_NULL_DMA_CONSTRAINTS, 0, UDI_STAT_CANNOT_BIND);
	else
		udi_bus_bind_req(cb);
}
