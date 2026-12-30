/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * QEMU's device is never busy when the guest looks. This is the unchanged
 * driver with one step in between. While test.c sets erst_hold, the first
 * operation does not end: the driver sees the busy bit from then on.
 */
#define UDI_VERSION		0x101
#define UDI_PHYSIO_VERSION	0x101
#define UDI_PCI_VERSION		0x101
#define UDI_GIO_VERSION		0x101
#include <udi.h>
#include <udi_physio.h>

static void held_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb,
		       udi_pio_handle_t handle, udi_index_t label, udi_buf_t *buf,
		       void *mem);
#define udi_pio_trans held_trans
#include "erst.c"
#undef udi_pio_trans

extern int erst_hold;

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
	io_done(gcb, buf, st, result);
}

static void
held_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb, udi_pio_handle_t handle,
	   udi_index_t label, udi_buf_t *buf, void *mem)
{
	udi_assert(callback == io_done);
	udi_pio_trans(held_done, gcb, handle, label, buf, mem);
}
