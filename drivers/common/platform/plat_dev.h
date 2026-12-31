/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The lower half of a driver for a small device on the platform bus: bind,
 * attributes, one register set, at most one interrupt, unbind. The driver has
 * one region, whose data begins with a plat_dev_t. Its udiprops.txt says
 *
 *   meta 1 udi_bridge
 *   parent_bind_ops 1 0 1 1
 *
 * and its init tables have PLAT_DEV_OPS and PLAT_DEV_CBS. It is compiled into
 * each driver that uses it.
 */
#ifndef PLAT_DEV_H
#define PLAT_DEV_H

/* These indices are taken. The driver's own start after them. */
#define PLAT_META		1
#define PLAT_OPS_BUS		1
#define PLAT_OPS_INTR		2
#define PLAT_CB_BUS		1
#define PLAT_CB_ATTACH		2
#define PLAT_CB_EVENT		3
#define PLAT_CB_DETACH		4

#define PLAT_DEV_EVENTS		2	/* interrupt event control blocks */

/* What a driver needs for one kind of device. */
typedef struct {
	udi_pio_trans_t	*regs;		/* its labels are the driver's */
	udi_ubit16_t	n_regs;
	udi_ubit32_t	size;		/* bytes of register set 0 to map */
	/* Preprocessing of the interrupt, NULL: not used. The device may still
	 * have none: see plat_dev_t.n_irq. */
	udi_pio_trans_t	*intr;
	udi_ubit16_t	n_intr;
	udi_size_t	mem_size;	/* for the lists in regs */
} plat_dev_kind_t;

typedef struct {
	udi_init_context_t init_context;

	/* for the driver, valid from plat_dev_kind() on */
	char		compatible[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t	clock;		/* Hz, 0: not known */
	udi_ubit32_t	n_irq;
	udi_index_t	irq;		/* which one: plat_dev_kind() may change it */
	/* and from plat_dev_ready() on */
	void		*mem;
	udi_buf_path_t	path;
	udi_dma_constraints_t constraints;	/* of the bus, for a driver that does DMA */
	udi_boolean_t	busy;		/* registers are accessed, or a wait runs */
	udi_ubit32_t	interrupts;

	/* private */
	const plat_dev_kind_t *kind;
	udi_channel_event_cb_t *bound_cb;
	udi_bus_bind_cb_t *bus_cb;	/* NULL: not bound */
	udi_pio_handle_t regs;
	udi_pio_handle_t intr_regs;	/* until the bridge takes it over */
	udi_channel_t	intr_channel;
	udi_boolean_t	intr_attached;
	udi_ubit8_t	n_event_cbs;
	udi_boolean_t	have_path;
	udi_boolean_t	waiting;
	udi_mgmt_cb_t	*unbind;
	udi_ubit8_t	attr[4];	/* a ubit32 as attributes have it */
} plat_dev_t;

/* ---- the driver calls ------------------------------------------------------- */

/* The device was looked at. With UDI_OK the interrupt is attached next, and then
 * the bind ends. After a failure an unbind follows. */
void plat_dev_bound(plat_dev_t *d, udi_status_t st);

/* Run the list in kind->regs from this label, with d->mem. One at a time, and
 * not during a wait. plat_dev_done() follows. */
void plat_dev_io(plat_dev_t *d, udi_index_t label);

/* Call plat_dev_done() with UDI_OK and 0 after so many milliseconds. */
void plat_dev_wait(plat_dev_t *d, udi_ubit32_t ms);

/* For UDI_DMGMT_UNBIND. Frees everything here, then acknowledges cb. The driver is
 * not called again. */
void plat_dev_release(plat_dev_t *d, udi_mgmt_cb_t *cb);

/* ---- the driver provides ------------------------------------------------------ */

/* The attributes are known. NULL refuses the device. */
const plat_dev_kind_t *plat_dev_kind(plat_dev_t *d);

/* The registers are mapped: look for the device, then call plat_dev_bound(). */
void plat_dev_ready(plat_dev_t *d);

/* The list has ended, with the status and the result of udi_pio_trans(), or the
 * wait has. */
void plat_dev_done(plat_dev_t *d, udi_status_t st, udi_ubit16_t result);

/* An interrupt, with the result of its preprocessing. */
void plat_dev_intr(plat_dev_t *d, udi_ubit16_t result);

/* ---- init tables ---------------------------------------------------------------- */

extern udi_bus_device_ops_t plat_dev_bus_ops;
extern udi_intr_handler_ops_t plat_dev_intr_ops;

#define PLAT_DEV_OPS(flags) \
	{ PLAT_OPS_BUS, PLAT_META, UDI_BUS_DEVICE_OPS_NUM, 0, \
	  (udi_ops_vector_t *)&plat_dev_bus_ops, flags }, \
	{ PLAT_OPS_INTR, PLAT_META, UDI_BUS_INTR_HANDLER_OPS_NUM, 0, \
	  (udi_ops_vector_t *)&plat_dev_intr_ops, flags }
#define PLAT_DEV_CBS \
	{ PLAT_CB_BUS, PLAT_META, UDI_BUS_BIND_CB_NUM, 0, 0, NULL }, \
	{ PLAT_CB_ATTACH, PLAT_META, UDI_BUS_INTR_ATTACH_CB_NUM, 0, 0, NULL }, \
	{ PLAT_CB_EVENT, PLAT_META, UDI_BUS_INTR_EVENT_CB_NUM, 8, 0, NULL }, \
	{ PLAT_CB_DETACH, PLAT_META, UDI_BUS_INTR_DETACH_CB_NUM, 0, 0, NULL }

#endif
