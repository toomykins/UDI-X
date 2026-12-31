/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * Events for a driver with a single udi_gio child that uses gio_children.h.
 * GIO_EVENTS_OPS(...) takes the place of GIO_CHILDREN_OPS(...) in its init
 * table. There is one event control block. While the client keeps it, further
 * events with the same code become one.
 *
 * At unbind the queue is emptied, the event comes back, and the driver may
 * switch its hardware off before the client hears that it is unbound.
 */
#ifndef GIO_EVENTS_H
#define GIO_EVENTS_H

#include "gio_children.h"

typedef struct {
	/* Set by the driver before it enumerates children. */
	udi_index_t	cb_idx;		/* of a udi_gio_event_cb_t */

	udi_gio_event_cb_t *cb;		/* NULL: unbound, or the client has it */
	udi_ubit32_t	due;		/* a bit for each code */
	udi_gio_bind_cb_t *unbind;
	udi_boolean_t	stopping;
} gio_events_t;

/* ---- the driver calls ------------------------------------------------------- */

/* Tell the client, if there is one. The code is 0 to 31. */
void gio_events_send(gio_events_t *e, udi_ubit8_t code);

/* First in gio_children_start(). TRUE: the client leaves and the request was
 * answered. */
udi_boolean_t gio_events_refuse(gio_events_t *e, gio_children_t *g);

/* After each call of gio_children_done() from outside gio_children_start(). */
void gio_events_settle(void *rdata);

/* Instead of gio_children_reply(), with the same rules. The answer may have to
 * wait for memory, so gio_events_settle() is part of it. */
void gio_events_reply(void *rdata, const void *bytes, udi_size_t size,
		      udi_buf_path_t path);

/* The end of gio_events_quiet(). */
void gio_events_stopped(void *rdata);

/* ---- the driver provides ------------------------------------------------------ */

gio_events_t *gio_events_of(void *rdata);

/* No request is left and none will come. Switch off what the client has
 * started, then call gio_events_stopped(). */
void gio_events_quiet(void *rdata);

/* ---- init table ------------------------------------------------------------------ */

extern udi_gio_provider_ops_t gio_events_ops;

#define GIO_EVENTS_OPS(ops_idx, meta_idx, flags) \
	{ ops_idx, meta_idx, UDI_GIO_PROVIDER_OPS_NUM, sizeof (gio_child_chan_t), \
	  (udi_ops_vector_t *)&gio_events_ops, flags }

#endif
