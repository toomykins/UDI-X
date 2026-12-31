/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * SPI controllers that make only whole flash commands, as udi_gio providers:
 * what differs from spi_flash_gio.h. Version 0.9, DRAFT.
 *
 * Such a controller takes a command byte, address bytes and data from
 * registers and moves the chip select by itself, so a hold cannot be real.
 * Its driver sets SPI_LIM_F_COMMAND together with SPI_LIM_F_HALF and works as
 * follows. A client that sends a command with one or more SENDs and takes the
 * answer with one RECEIVE does not notice.
 *
 *   SPI_GIO_OP_SEND with SPI_GIO_HOLD is only remembered. The bytes go out
 *     with the request that ends the hold, and so does an error.
 *   SPI_GIO_OP_RECEIVE needs something to have been sent, and cannot itself
 *     hold. The device may be clocked for more bytes than were asked for.
 *   If the client unbinds during a hold, the device never sees the bytes.
 *
 * UDI_STAT_NOT_SUPPORTED also means that the controller cannot make this
 * command. Each driver says in its PROVENANCE.md what it can do.
 */
#ifndef SPI_COMMAND_GIO_H
#define SPI_COMMAND_GIO_H
#include "spi_flash_gio.h"

#define SPI_COMMAND_GIO_VERSION	0x090

/* One more of SPI_LIM_FLAGS */
#define SPI_LIM_F_COMMAND	0x10000000UL

#endif
