/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * SPI controllers as udi_gio providers. Version 0.9, DRAFT.
 *
 * Every controller driver offers the same operations, so a client works with
 * all of them.
 *
 * BINDING. A controller has one udi_gio child per chip select, so a client is
 * the driver of one SPI device and shares the bus with the others without
 * knowing them. The child's attributes are
 *
 *   gio_type         string  "spi"
 *   compatible       string  the SPI device's device tree name, such as
 *                            "jedec,spi-nor". Absent if nobody knows it
 *   spi_cs           ubit32  the chip select, from 0
 *   address_locator  string  the same in decimal
 *
 * and a client's udiprops.txt matches the first two:
 *
 *   parent_bind_ops 1 0 1 1
 *   device 101 1 gio_type string spi compatible string jedec,spi-nor
 *
 * SPI has no way to ask who is there. The controller driver learns it from
 * attributes that its own parent took from the firmware's tables:
 *
 *   spi_num_cs          ubit32  chip selects, 1 if absent
 *   spi_cs<N>_compatible string  the device at chip select N
 *   spi_cs<N>_max_hz    ubit32  its fastest clock ("spi-max-frequency")
 *
 * bind_ack reports the longest data_buf in bytes.
 *
 * SPI_GIO_OP_XFER sends data_buf and replaces it with what arrives at the
 * same time, byte for byte. The chip select is active from before the first
 * clock until after the last.
 *
 *   tr_params   udi_gio_rw_params_t, as for UDI_GIO_OP_READ
 *     offset_lo   mode, word size and flags, below
 *     offset_hi   the clock in Hz. The driver uses the fastest that it can
 *                 make, is not above this and not above spi_cs<N>_max_hz.
 *                 0 stands for the latter, if that is known
 *
 * A word is 8 bits unless SPI_GIO_WORD() says otherwise, and goes out with
 * its highest bit first. Words of 9 to 16 bits take two bytes in data_buf,
 * the high one first, and longer ones four. Smaller words are right-aligned.
 * Unused bits are ignored on the way out and 0 on the way in.
 *
 * SPI_GIO_HOLD leaves the chip select active after a successful transfer, for
 * a command and an answer whose length is not known beforehand. Until the
 * hold ends, requests of other children wait, so do not keep it. All
 * requests under one hold use the same mode, word size and clock. It ends
 * with a transfer without this flag, with one that fails, and at unbind. An
 * empty or missing data_buf moves only the chip select.
 *
 * SPI_GIO_NO_CS clocks data with every chip select idle, as SD cards want it
 * before their first command.
 *
 * SPI_GIO_LOOP connects the controller's output to its input. No chip select
 * becomes active, unless SPI_LIM_F_GAPS says that the controller drives it by
 * itself. This tests the controller.
 *
 * SPI_GIO_DATA is for a device that has, beside its chip select, a pin which
 * tells data from commands, as many display controllers do. The pin says
 * "data" for the whole transfer with this flag and "command" without. Few
 * controllers know such a pin: the others refuse the flag as an unknown bit,
 * and SPI_LIM_FLAGS has it where it works for this child.
 *
 * SPI_GIO_OP_LIMITS fills a data_buf of SPI_LIMITS_SIZE bytes with 32-bit
 * little-endian words, SPI_LIM_xxx. tr_params is not used.
 *
 * The answer is udi_gio_xfer_ack, or udi_gio_xfer_nak with
 *   UDI_STAT_NOT_UNDERSTOOD  unknown bits, contradicting flags, a clock that
 *                            is 0 or below the lowest, data_buf too long, of
 *                            the wrong size or not whole words, or a change
 *                            of settings under a hold
 *   UDI_STAT_NOT_SUPPORTED   another operation, or a mode, word size or flag
 *                            that this controller cannot do
 *   UDI_STAT_TIMEOUT         the transfer stopped making progress
 *   UDI_STAT_HW_PROBLEM      the controller failed or lost data
 *   UDI_STAT_NOT_RESPONDING  the controller is gone
 *   UDI_STAT_BUSY            SPI_GIO_QUEUE requests of this child wait
 *   UDI_STAT_TERMINATED      the client was unbound
 * NOT_UNDERSTOOD, NOT_SUPPORTED and BUSY come before anything reaches the bus
 * and do not end a hold. After the others an unknown part of the data has
 * been sent. A device that is absent is not an error: SPI cannot tell, and
 * the data is all ones or all zeroes.
 *
 * A child's requests run one at a time and in order. Nothing is retried.
 *
 * Not in this version: more than one data line, lowest bit first, three-wire
 * SPI, and flash controllers' windows onto memory. The other bits of
 * offset_lo are for them and must be 0.
 */
#ifndef SPI_GIO_H
#define SPI_GIO_H

#define SPI_GIO_VERSION	0x090

#define SPI_GIO_TYPE	"spi"		/* the gio_type attribute */

#define SPI_GIO_OP_XFER	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define SPI_GIO_OP_LIMITS ((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)

/* offset_lo. The two lowest bits are the usual mode number, 0 to 3. */
#define SPI_GIO_CPHA	0x00000001UL	/* sample on the second clock edge */
#define SPI_GIO_CPOL	0x00000002UL	/* the clock is high when idle */
#define SPI_GIO_HOLD	0x00000010UL
#define SPI_GIO_NO_CS	0x00000020UL
#define SPI_GIO_LOOP	0x00000040UL
#define SPI_GIO_WORD(bits)	((udi_ubit32_t)(bits) << 8)	/* 1 to 32 */
#define SPI_GIO_WORD_OF(lo)	((lo) >> 8 & 0x3F)		/* 0: 8 */
#define SPI_GIO_KNOWN	0x00003F73UL
/* Not in SPI_GIO_KNOWN: only for a controller that has the pin. */
#define SPI_GIO_DATA	0x00010000UL

/* Offsets in the answer to SPI_GIO_OP_LIMITS */
#define SPI_LIM_FLAGS	0	/* the offset_lo bits, without the word size,
				 * that work here, and SPI_LIM_F_xxx */
#define SPI_LIM_LENGTH	4	/* the longest data_buf, as in bind_ack */
#define SPI_LIM_MIN_HZ	8
#define SPI_LIM_MAX_HZ	12	/* of controller and device together */
#define SPI_LIM_WORDS	16	/* bit N - 1: words of N bits work */
#define SPI_LIM_CS	20	/* the child's chip select */
#define SPI_LIMITS_SIZE	24

/* The controller drives the chip select by itself and may make it idle
 * between two words. Few devices accept that. */
#define SPI_LIM_F_GAPS	0x80000000UL

#define SPI_GIO_QUEUE	8		/* of each child */

#endif
