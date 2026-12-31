/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * One slave on an I2C bus as a udi_gio provider. Version 0.9, DRAFT.
 *
 * An I2C controller driver has one child, the whole bus (i2c_gio.h).
 * udi_i2cbus is the client of that child and has a child of its own for each
 * slave, so that every chip gets its own driver and all of them share the bus.
 *
 * THE CHILD has the attributes
 *
 *   gio_type         string   "i2c_slave"
 *   compatible       string   the chip's device tree name, "ti,tmp105"
 *   i2c_address      ubit32   its 7-bit address, the lowest if it has several
 *   read_only        boolean  the board wants its content left alone. Absent
 *                             if not
 *   address_locator  string   the address as two hex digits
 *
 * and a client's udiprops.txt matches the first two:
 *
 *   parent_bind_ops 1 0 1 1
 *   device 101 1 gio_type string i2c_slave compatible string ti,tmp105
 *
 * THE OPERATION is I2C_GIO_OP_XFER with the rules of i2c_gio.h and these:
 *
 * - A request may go to any address but those of the other children, for some
 *   chips answer to several. NOT_UNDERSTOOD is the answer for the others.
 * - Each child may have I2C_GIO_QUEUE requests waiting. The children take
 *   turns, one transfer each.
 * - I2C_SLAVE_HOLD in offset_lo keeps the bus for this child after the
 *   transfer, whatever its status. Requests of other children wait. The hold
 *   ends with this child's first transfer without the flag, which it must
 *   send soon, or when it unbinds. While it lasts the child may use every
 *   address. This is for bus multiplexers, behind which addresses can repeat.
 * - I2C_SLAVE_HOLD_FAILED keeps the bus in the same way, but only if the
 *   transfer fails. So the last one of a hold can be repeated.
 *
 * THE DESCRIPTION. I2C cannot say who is there. The firmware's tables can, and
 * have the slaves below their controller. The host passes them on as sibling
 * group attributes of the controller's node, which the controller's driver
 * need not know about. N counts from 0 without a gap, up to I2C_SLAVE_MAX:
 *
 *   ^i2c_slave<N>    string   "<compatible>@<place>", or with ",ro" after
 *                             it for read_only
 *
 * The place is the address in hex, "ti,tmp105@48". For a slave behind
 * multiplexers it begins with the way there, "ti,tmp105@70.3.48": the address
 * of the multiplexer, its channel, and so on. A multiplexer needs an entry of
 * its own, "nxp,pca9548@70". Its node gets the entries behind it, without
 * their first part. Its driver has a child for each channel, with
 *
 *   gio_type         string   "i2c", with the operation of i2c_gio.h
 *   i2c_channel      ubit32   the channel, from 0
 *
 * and udi_i2cbus binds to each of these like to a controller's bus.
 */
#ifndef I2C_SLAVE_H
#define I2C_SLAVE_H

#define I2C_SLAVE_VERSION	0x090

#define I2C_SLAVE_TYPE	"i2c_slave"	/* the gio_type attribute */
#define I2C_SLAVE_MAX	16		/* entries for a controller */

/* in offset_lo */
#define I2C_SLAVE_HOLD	0x00100000UL
#define I2C_SLAVE_HOLD_FAILED 0x00200000UL

#endif
