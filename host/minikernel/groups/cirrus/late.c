/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Register scripts that take time. This environment runs a PIO trans list
 * before udi_pio_trans() returns, so the driver would never have more than one
 * request, and an unbind would never find one. Another environment may answer
 * later. build.sh lets the driver call this function instead, and the
 * "deferred" boot makes it wait for a timer first.
 */
#define UDI_VERSION	0x101
#define UDI_PHYSIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>
#include "group.h"
#include "late.h"

int cirrus_late, cirrus_late_hold;
unsigned cirrus_late_count;

/* The driver runs one script at a time. */
static struct {
	udi_cb_t	*gcb;		/* NULL: none waits */
	udi_pio_trans_call_t *callback;
	udi_pio_handle_t handle;
	udi_index_t	start;
	udi_buf_t	*buf;
	void		*mem;
} late;

void cirrus_late_pio_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb,
			   udi_pio_handle_t handle, udi_index_t start,
			   udi_buf_t *buf, void *mem);

static void now(udi_cb_t *gcb);

static void
wait_1ms(udi_cb_t *gcb)
{
	udi_time_t t;

	t.seconds = 0;
	t.nanoseconds = 1000000UL;
	udi_timer_start(now, gcb, t);
}

static void
now(udi_cb_t *gcb)
{
	if (cirrus_late_hold) {
		wait_1ms(gcb);
		return;
	}
	late.gcb = NULL;
	udi_pio_trans(late.callback, gcb, late.handle, late.start, late.buf, late.mem);
}

void
cirrus_late_pio_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb,
		      udi_pio_handle_t handle, udi_index_t start,
		      udi_buf_t *buf, void *mem)
{
	if (late.gcb != NULL)
		mk_fail("the driver started a script while another one was waiting");
	if (!cirrus_late || late.gcb != NULL) {
		udi_pio_trans(callback, gcb, handle, start, buf, mem);
		return;
	}
	late.gcb = gcb;
	late.callback = callback;
	late.handle = handle;
	late.start = start;
	late.buf = buf;
	late.mem = mem;
	cirrus_late_count++;
	wait_1ms(gcb);
}
