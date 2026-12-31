/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * SPI controllers made for flash chips, as udi_gio providers: what they offer
 * in addition to spi_gio.h, and what they cannot do. Version 0.9, DRAFT.
 *
 * Such a controller shares its data lines between the directions, or makes
 * whole flash commands by itself. The flags in the SPI_LIM_FLAGS word of the
 * answer to SPI_GIO_OP_LIMITS tell a client:
 *
 *   SPI_LIM_F_HALF   One direction at a time. SPI_GIO_OP_XFER with data is
 *                    UDI_STAT_NOT_SUPPORTED. Without data it still moves the
 *                    chip select.
 *   SPI_LIM_F_FLASH  SPI_GIO_OP_READ_FLASH works.
 *
 * SPI_GIO_OP_SEND clocks data_buf out. What arrives meanwhile is lost, and
 * data_buf comes back as it was. SPI_GIO_OP_RECEIVE fills data_buf with what
 * arrives. What is sent meanwhile is unspecified. Everything else is as for
 * SPI_GIO_OP_XFER in spi_gio.h: tr_params, holds, limits and answers. A command
 * with an answer is a SEND with SPI_GIO_HOLD and then a RECEIVE without.
 *
 * SPI_GIO_OP_READ_FLASH fills data_buf from a flash chip in the way that is
 * fastest here, such as a window onto memory or DMA. It has the effect of
 * these on one line in mode 0: the chip select becomes active; a command
 * byte, 3 or 4 address bytes with the highest first, and dummy bytes go out;
 * data_buf is filled; the chip select becomes idle. The controller may split
 * it into several commands and read some bytes before and after. If the chip
 * itself has to be told to take 4 address bytes, that is the client's
 * business. The request cannot be made under a hold.
 *
 *   tr_params   udi_gio_rw_params_t
 *     offset_lo   the address in the chip
 *     offset_hi   SPI_FLASH_READ(command, dummies, kHz), with SPI_FLASH_ADDR4
 *                 for 4 address bytes. 0 kHz stands for spi_cs<N>_max_hz
 *
 * UDI_STAT_NOT_UNDERSTOOD also means here: no command, or an address that
 * needs more bytes. The other answers are those of a transfer.
 */
#ifndef SPI_FLASH_GIO_H
#define SPI_FLASH_GIO_H
#include "spi_gio.h"

#define SPI_FLASH_GIO_VERSION	0x090

#define SPI_GIO_OP_SEND		((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_WRITE)
#define SPI_GIO_OP_RECEIVE	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ)
#define SPI_GIO_OP_READ_FLASH	((UDI_GIO_OP_CUSTOM + 4) | UDI_GIO_DIR_READ)

/* More of SPI_LIM_FLAGS */
#define SPI_LIM_F_HALF		0x40000000UL
#define SPI_LIM_F_FLASH		0x20000000UL

/* offset_hi of SPI_GIO_OP_READ_FLASH */
#define SPI_FLASH_READ(command, dummies, khz) \
	((udi_ubit32_t)(command) | (udi_ubit32_t)(dummies) << 8 | \
	 (udi_ubit32_t)(khz) << 12)
#define SPI_FLASH_ADDR4		0x00000800UL
#define SPI_FLASH_COMMAND(hi)	((hi) & 0xFF)
#define SPI_FLASH_DUMMIES(hi)	((hi) >> 8 & 7)		/* bytes, 0 to 7 */
#define SPI_FLASH_KHZ(hi)	((hi) >> 12)		/* 20 bits */

#endif
