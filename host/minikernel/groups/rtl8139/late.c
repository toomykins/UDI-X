/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Register scripts that take time. This environment runs a PIO trans list
 * before udi_pio_trans() returns, and QEMU's chip resets within one register
 * write. So in the ordinary boot nothing happens between the start and the
 * end of a script. An environment may answer later, and a real reset takes
 * a while. build.sh lets the driver call late_pio_trans() instead. In the
 * "deferred" variant it waits for a timer first.
 */
#define UDI_VERSION	0x101
#define UDI_PHYSIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>
#include "group.h"
#include "late.h"

static struct late {
	udi_cb_t	*gcb;		/* NULL: free */
	udi_pio_trans_call_t *callback;
	udi_pio_handle_t handle;
	udi_index_t	start;
	udi_buf_t	*buf;
	void		*mem;
} late[8];				/* two cards with three engines */

unsigned late_ms;
int late_waiting;

void late_pio_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb,
		    udi_pio_handle_t handle, udi_index_t start, udi_buf_t *buf,
		    void *mem);

static void
late_now(udi_cb_t *gcb)
{
	struct late *l = late, copy;

	while (l->gcb != gcb)
		l++;
	copy = *l;
	l->gcb = NULL;
	late_waiting--;
	udi_pio_trans(copy.callback, gcb, copy.handle, copy.start, copy.buf, copy.mem);
}

void
late_pio_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb,
	       udi_pio_handle_t handle, udi_index_t start, udi_buf_t *buf, void *mem)
{
	struct late *l = late;
	udi_time_t t;

	if (late_ms == 0) {
		udi_pio_trans(callback, gcb, handle, start, buf, mem);
		return;
	}
	while (l->gcb != NULL)
		if (++l == late + sizeof late / sizeof late[0]) {
			mk_fail("late: too many register scripts at once");
			udi_pio_trans(callback, gcb, handle, start, buf, mem);
			return;
		}
	l->gcb = gcb;
	l->callback = callback;
	l->handle = handle;
	l->start = start;
	l->buf = buf;
	l->mem = mem;
	late_waiting++;
	t.seconds = 0;
	t.nanoseconds = late_ms * 1000000UL;
	udi_timer_start(late_now, gcb, t);
}
