/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The frame of a driver for small devices on the platform bus
 * (udi_x_platform.h), each with one register set and one udi_gio child: bind,
 * register mapping, interrupts, one register transaction and one request at a
 * time, events, unbind. Compiled into each driver that uses it, with
 * gio_children.c.
 *
 * The driver has one region, whose data begins with a gio_platform_t. It
 * defines the kinds of device it knows and GIO_PLATFORM_DRIVER(rdata_t).
 */
#ifndef GIO_PLATFORM_H
#define GIO_PLATFORM_H
#include "gio_children.h"

#define GIO_PLATFORM_LINES	5	/* interrupts of a device */
#define GIO_PLATFORM_INTR_WORDS	4	/* scratch space of an interrupt event */

typedef struct gio_platform gio_platform_t;

typedef struct {
	const char	*compatible;	/* in any place of the device's list */
	const char	*gio_type;
	udi_pio_trans_t	*list;		/* starts at labels 1 to 7 */
	udi_ubit16_t	n_list;
	udi_ubit16_t	pio_attr;	/* byte order */
	udi_ubit32_t	reg_size;	/* bytes the device must have at least */
	udi_ubit16_t	mem_size;	/* p->mem, in bytes. 0: none */

	udi_pio_trans_t	*intr_list;	/* NULL: the driver takes no interrupts */
	udi_ubit16_t	n_intr_list;
	udi_boolean_t	need_intr;	/* else the device may lack its own */
	udi_boolean_t	events;		/* the child gets udi_gio_event_ind */
	/* The list that turns off what the client has turned on, without
	 * scratch space or memory. 0: nothing to do. */
	udi_index_t	quiet;

	/* The registers are mapped. End with gio_platform_probed(). */
	void (*probe)(gio_platform_t *p);
	/* Serve p->gio.req and end with gio_platform_done() or _reply(). */
	void (*start)(gio_platform_t *p);
	void (*io_done)(gio_platform_t *p, udi_status_t st, udi_ubit16_t result);
	/* The driver returns cb with udi_intr_event_rdy(). */
	void (*interrupt)(gio_platform_t *p, udi_intr_event_cb_t *cb);
	void (*expired)(gio_platform_t *p);
	/* The client goes. No request is left. NULL: no state to forget */
	void (*forget)(gio_platform_t *p);
} gio_platform_kind_t;

struct gio_platform {
	udi_init_context_t init_context;	/* first */
	const gio_platform_kind_t *kind;
	gio_children_t	gio;
	gio_child_t	child;

	/* The driver may use these. */
	udi_ubit32_t	*mem;		/* for the PIO lists */
	udi_ubit32_t	reg_size;
	udi_ubit32_t	clock_hz;	/* 0: the node does not say */
	udi_ubit8_t	n_lines;	/* interrupts the device has */
	udi_ubit8_t	n_name;		/* place of kind->compatible in the list, 0: first */
	udi_pio_handle_t regs;

	/* private */
	udi_channel_event_cb_t *bound_cb;	/* until the bind completes */
	udi_bus_bind_cb_t *bus_cb;		/* NULL: not bound */
	udi_cb_t	*io_gcb, *timer_gcb;
	udi_boolean_t	io_busy, timer_on, running;
	udi_pio_handle_t intr_regs;		/* until the bridge takes it over */
	udi_channel_t	intr_channel[GIO_PLATFORM_LINES];
	udi_ubit8_t	n_attached, n_intr_cbs;
	udi_ubit8_t	attr[UDI_MAX_ATTR_SIZE];
	udi_ubit8_t	word[4];		/* of gio_platform_reply_word() */
	udi_gio_event_cb_t *event_cb;		/* NULL: the client has it */
	udi_ubit32_t	events;			/* codes to report */
	udi_ubit8_t	last_event;
	udi_gio_bind_cb_t *child_unbind;	/* waits for the request and the event */
	udi_boolean_t	quieting;		/* and then for kind->quiet */
	udi_ubit32_t	n_intr;
	udi_mgmt_cb_t	*unbind;
};

/* ---- the driver defines ------------------------------------------------------- */

extern const gio_platform_kind_t *const gio_platform_kinds[];	/* ended by NULL */
extern const char gio_platform_name[];		/* for messages */

/* ---- the driver calls ------------------------------------------------------------ */

/* The end of probe(). problem is NULL if the device can be used. */
void gio_platform_probed(gio_platform_t *p, const char *problem);

/* Run a list with p->mem, which must stay as it is until io_done(). */
void gio_platform_io(gio_platform_t *p, udi_index_t label);

/* One timer. expired() is called unless it is stopped before. */
void gio_platform_timer(gio_platform_t *p, udi_ubit32_t us);
void gio_platform_timer_stop(gio_platform_t *p);

/* The request has ended. Its successor may start before these return. The
 * bytes of a reply must stay where they are until start() is called again. */
void gio_platform_done(gio_platform_t *p, udi_status_t st);
void gio_platform_reply(gio_platform_t *p, const void *bytes, udi_size_t size);
void gio_platform_reply_word(gio_platform_t *p, udi_ubit32_t value);	/* little-endian */

/* Report an event with a code below 32. While the client keeps the last one,
 * several of one code become one. */
void gio_platform_event(gio_platform_t *p, udi_ubit8_t code);
void gio_platform_drop_event(gio_platform_t *p, udi_ubit8_t code);

/* The parts of a request */
#define gio_platform_params(p)	((const udi_gio_rw_params_t *)(p)->gio.req->tr_params)
udi_size_t gio_platform_length(gio_platform_t *p);
udi_ubit32_t gio_platform_word(gio_platform_t *p, udi_size_t offset);

/* ---- init table --------------------------------------------------------------------- */

extern udi_mgmt_ops_t gio_platform_mgmt_ops;
extern const udi_ubit8_t gio_platform_op_flags[];
extern udi_ops_init_t gio_platform_ops_init[];
extern udi_cb_init_t gio_platform_cb_init[];
extern udi_gcb_init_t gio_platform_gcb_init[];

/* udiprops.txt has meta 1 udi_bridge, meta 2 udi_gio, parent_bind_ops 1 0 1 1
 * and child_bind_ops 2 0 2. */
#define GIO_PLATFORM_DRIVER(rdata_t) \
	static udi_primary_init_t primary_init = { \
		&gio_platform_mgmt_ops, gio_platform_op_flags, 0, 2, sizeof (rdata_t), 0, 0 \
	}; \
	udi_init_t udi_init_info = { \
		&primary_init, NULL, gio_platform_ops_init, gio_platform_cb_init, \
		gio_platform_gcb_init, NULL \
	}

#endif
