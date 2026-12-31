/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * PIO that takes time and can fail. In this host udi_pio_trans() runs the list
 * and calls back before it returns, so that a request is always over before the
 * next one arrives. An environment may as well answer later. build.sh lets the
 * driver call slow_pio_trans() instead, which does so if the test asks for it.
 */
#define UDI_VERSION	0x101
#define UDI_PHYSIO_VERSION 0x101
#include <udi.h>
#include <udi_physio.h>
#include "group.h"
#include "slow.h"

static struct slow {
	udi_cb_t	*gcb;		/* NULL: free */
	udi_pio_trans_call_t *callback;
	udi_pio_handle_t handle;
	udi_index_t	start;
	udi_buf_t	*buf;
	void		*mem;
	int		fails;
} slow[5];				/* one for each disk */

unsigned slow_ms, slow_fault, slow_count;

void slow_pio_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb,
		    udi_pio_handle_t handle, udi_index_t start, udi_buf_t *buf,
		    void *mem);

static void
run(const struct slow *s)
{
	if (s->fails)
		s->callback(s->gcb, s->buf, UDI_STAT_HW_PROBLEM, 0);
	else
		udi_pio_trans(s->callback, s->gcb, s->handle, s->start, s->buf, s->mem);
}

static void
timeout(udi_cb_t *gcb)
{
	struct slow *s = slow, copy;

	while (s->gcb != gcb)
		s++;
	copy = *s;
	s->gcb = NULL;
	run(&copy);
}

void
slow_pio_trans(udi_pio_trans_call_t *callback, udi_cb_t *gcb, udi_pio_handle_t handle,
	       udi_index_t start, udi_buf_t *buf, void *mem)
{
	struct slow now, *s = slow;
	udi_time_t t;

	now.gcb = gcb;
	now.callback = callback;
	now.handle = handle;
	now.start = start;
	now.buf = buf;
	now.mem = mem;
	now.fails = slow_fault == 1;
	if (slow_fault != 0)
		slow_fault--;
	slow_count++;
	if (slow_ms == 0) {
		run(&now);
		return;
	}
	while (s->gcb != NULL)
		if (++s == slow + sizeof slow / sizeof slow[0]) {
			mk_fail("slow: a disk has started two lists at once");
			run(&now);
			return;
		}
	*s = now;
	t.seconds = 0;
	t.nanoseconds = slow_ms * 1000000UL;
	udi_timer_start(timeout, gcb, t);
}
