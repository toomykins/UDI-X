/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The lower half of a driver for one slave on an I2C bus (i2c_slave.h): bind,
 * transfers, unbind. The driver has one region, whose data begins with an
 * i2c_client_t. Its udiprops.txt says
 *
 *   meta 1 udi_gio
 *   parent_bind_ops 1 0 1 1
 *
 * and its init tables have I2C_CLIENT_OPS and I2C_CLIENT_CBS. It is compiled
 * into each driver that uses it.
 */
#ifndef I2C_CLIENT_H
#define I2C_CLIENT_H

#include "i2c_gio.h"
#include "i2c_slave.h"

/* These indices are taken. The driver's own start after them. */
#define I2C_META	1
#define I2C_OPS		1
#define I2C_CB_BIND	1
#define I2C_CB_XFER	2

#define I2C_CLIENT_TRIES 3
#define I2C_CLIENT_NO_ADDRESS 0xFFFFFFFFUL

typedef struct {
	udi_init_context_t init_context;

	/* for the driver, valid from i2c_client_ready() on */
	char		compatible[UDI_MAX_ATTR_SIZE];
	udi_ubit32_t	address;	/* or I2C_CLIENT_NO_ADDRESS: a bus */
	udi_boolean_t	read_only;
	udi_ubit32_t	max;		/* the longest transfer */
	udi_buf_path_t	path;
	udi_gio_bind_cb_t *bind;	/* also to allocate with. NULL: unbound */
	udi_boolean_t	busy;		/* a transfer runs */
	/* Set by the driver: what is sent, then what has been received. */
	udi_ubit8_t	*bytes;
	udi_buf_t	*buf;		/* that of i2c_client_forward() */

	/* private */
	udi_channel_event_cb_t *bound_cb;
	udi_mgmt_cb_t	*unbind;
	udi_gio_xfer_cb_t *xfer;
	udi_boolean_t	have_path;
	udi_ubit8_t	attr[4];	/* a ubit32 as attributes have it */
	udi_ubit32_t	xfer_address, n_out, n_in;
	udi_boolean_t	forwarding;
	udi_ubit8_t	tries;
} i2c_client_t;

/* ---- the driver calls ------------------------------------------------------- */

/* The bind has ended. After a failure an unbind follows. */
void i2c_client_bound(i2c_client_t *c, udi_status_t st);

/* Write n_out bytes and read n_in bytes. One at a time. The address may have
 * the flags of i2c_gio.h and i2c_slave.h. If another master wins the bus the
 * transfer is repeated, up to I2C_CLIENT_TRIES times in all. */
void i2c_client_start(i2c_client_t *c, udi_ubit32_t address, udi_ubit32_t n_out,
		      udi_ubit32_t n_in);

/* Send a transfer of somebody else as it is. buf, which may be NULL, comes back
 * in c->buf. Nothing is copied or repeated. */
void i2c_client_forward(i2c_client_t *c, udi_ubit32_t address, udi_ubit32_t n_out,
			udi_buf_t *buf);

/* Call i2c_client_done() after so many milliseconds. Not during a transfer. */
void i2c_client_wait(i2c_client_t *c, udi_ubit32_t ms);

/* For UDI_DMGMT_UNBIND, when no transfer runs and the driver has freed what
 * it has allocated. Unbinds from the bus and acknowledges cb. */
void i2c_client_release(i2c_client_t *c, udi_mgmt_cb_t *cb);

/* ---- the driver provides ------------------------------------------------------ */

/* Bound to the bus: look for the device, then call i2c_client_bound(). */
void i2c_client_ready(i2c_client_t *c);

/* The transfer has ended, with a status of i2c_gio.h, or the wait. */
void i2c_client_done(i2c_client_t *c, udi_status_t st);

/* ---- init tables ---------------------------------------------------------------- */

extern udi_gio_client_ops_t i2c_client_ops;
extern udi_layout_t i2c_client_layout[];

#define I2C_CLIENT_OPS(flags) \
	{ I2C_OPS, I2C_META, UDI_GIO_CLIENT_OPS_NUM, 0, \
	  (udi_ops_vector_t *)&i2c_client_ops, flags }
#define I2C_CLIENT_CBS \
	{ I2C_CB_BIND, I2C_META, UDI_GIO_BIND_CB_NUM, 0, 0, NULL }, \
	{ I2C_CB_XFER, I2C_META, UDI_GIO_XFER_CB_NUM, 0, \
	  sizeof (udi_gio_rw_params_t), i2c_client_layout }

#endif
