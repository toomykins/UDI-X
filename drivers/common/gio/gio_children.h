/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The upper half of a driver with one or more udi_gio children that share one
 * piece of hardware: bind, a queue for each child, one request served at a
 * time, unbind. Compiled into each driver that uses it.
 *
 * The driver has one region, with a gio_children_t in its data and an array
 * of gio_child_t. Its enumeration returns children with IDs from 0 and
 * GIO_CHILDREN_OPS(...) in its init table serves them.
 */
#ifndef GIO_CHILDREN_H
#define GIO_CHILDREN_H

#define GIO_CHILDREN_QUEUE	8	/* requests waiting, for each child */
#define GIO_CHILDREN_ANY	0xFFFFFFFFUL

typedef struct {
	void		*rdata;		/* udi_child_chan_context_t */
	udi_ubit32_t	child_ID;
} gio_child_chan_t;

typedef struct {
	udi_boolean_t	bound;
	udi_gio_bind_cb_t *unbind;	/* waits for the request being served */
	udi_gio_xfer_cb_t *q[GIO_CHILDREN_QUEUE];
	udi_ubit8_t	q_head, q_n;
} gio_child_t;

typedef struct {
	/* Set by the driver before it enumerates children. */
	gio_child_t	*child;
	udi_ubit32_t	n;
	udi_ubit32_t	size_lo, size_hi;	/* for bind_ack */
	udi_boolean_t	open;		/* take binds and requests */

	/* The request being served. The driver may change data_buf. NULL: none */
	udi_gio_xfer_cb_t *req;
	udi_ubit32_t	from;		/* its child, or the last one */
	/* Serve only this child for now, or GIO_CHILDREN_ANY, which the driver
	 * sets at first. Goes back to that when the child unbinds. */
	udi_ubit32_t	only;

	udi_boolean_t	looping;	/* private */
} gio_children_t;

/* ---- the driver calls ------------------------------------------------------- */

/* The request has ended. This starts the next one. */
void gio_children_done(gio_children_t *g, udi_status_t st);

/* The same with UDI_OK after replacing what is in data_buf. The bytes must
 * stay where they are until the driver is called again. */
void gio_children_reply(gio_children_t *g, const void *bytes, udi_size_t size,
			udi_buf_path_t path);

/* ---- the driver provides ------------------------------------------------------ */

gio_children_t *gio_children_of(void *rdata);

/* Serve g->req. May call gio_children_done() before it returns. */
void gio_children_start(void *rdata);

/* ---- init table ------------------------------------------------------------------ */

extern udi_gio_provider_ops_t gio_children_ops;

#define GIO_CHILDREN_OPS(ops_idx, meta_idx, flags) \
	{ ops_idx, meta_idx, UDI_GIO_PROVIDER_OPS_NUM, sizeof (gio_child_chan_t), \
	  (udi_ops_vector_t *)&gio_children_ops, flags }

/* Fill in one attribute of an enumerated child and return the next. */
udi_instance_attr_list_t *gio_children_string(udi_instance_attr_list_t *a,
					      const char *name, const char *value);
udi_instance_attr_list_t *gio_children_ubit32(udi_instance_attr_list_t *a,
					      const char *name, udi_ubit32_t value);
udi_instance_attr_list_t *gio_children_true(udi_instance_attr_list_t *a,
					    const char *name);

#endif
