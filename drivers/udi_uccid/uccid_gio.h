/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_uccid, for its clients. Version 0.9,
 * DRAFT. The child's gio_type attribute is "ccid". It is a smart card reader
 * with one slot.
 *
 * bind_ack reports size 0. READ and WRITE are refused: all operations are
 * custom. tr_params has the udi_gio_rw_params_t layout and is used by
 * UCCID_OP_EXCHANGE only. For an operation that returns something, the size of
 * data_buf is the room for it. The answer replaces the whole buffer. Words are
 * 32-bit little-endian.
 *
 * Requests are carried out in order, one at a time. A request is answered by
 * udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED    another operation, or the reader lacks it
 *   UDI_STAT_NOT_UNDERSTOOD   a data_buf or request_length of the wrong size,
 *                             or the reader refuses a parameter
 *   UDI_STAT_INVALID_STATE    POWER_ON: there is no card. Others: no card has
 *                             been powered on since the last change
 *   UDI_STAT_ABORTED          the card was removed or lost its power. It may
 *                             have carried out the command
 *   UDI_STAT_TIMEOUT          no answer in time. The same applies. Power the
 *                             card on again to have it in a known state
 *   UDI_STAT_BUSY             UCCID_QUEUE requests are already waiting
 *   UDI_STAT_DATA_OVERRUN     the answer did not fit into data_buf or was
 *                             longer than UCCID_MAX_TPDU
 *   UDI_STAT_HW_PROBLEM       the reader reports another error, see STATUS
 *   UDI_STAT_NOT_RESPONDING   the reader has gone or does not work any more
 *   UDI_STAT_TERMINATED       the client was unbound
 * The contents of data_buf are undefined then.
 *
 * Event UCCID_EVENT_SLOT says that a card was inserted or removed, or that the
 * reader has gone. STATUS tells which. Changes in quick succession may give
 * one event. A reader can take 255 ms to report a change. If the report of
 * an insertion comes after a POWER_ON, the card has to be powered on again:
 * the driver cannot know that it is still the same one.
 */
#ifndef UCCID_GIO_H
#define UCCID_GIO_H

#define UCCID_GIO_VERSION	0x090

#define UCCID_QUEUE		8
#define UCCID_EVENT_SLOT	1

/*
 * INFO: what the reader says about itself, UCCID_INFO_SIZE bytes. Word 0 is
 * UCCID_GIO_VERSION. The others are fields of the CCID class descriptor:
 *   1 bcdCCID		2 bVoltageSupport	3 dwProtocols
 *   4 dwDefaultClock	5 dwMaximumClock (kHz)	6 dwDataRate
 *   7 dwMaxDataRate (bit/s)			8 dwFeatures
 */
#define UCCID_OP_INFO		((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define UCCID_INFO_WORDS	9
#define UCCID_INFO_SIZE		(4 * UCCID_INFO_WORDS)

/*
 * STATUS: UCCID_STATUS_SIZE bytes, from what the reader has reported so far.
 *   word 0  UCCID_ABSENT, UCCID_PRESENT or UCCID_ACTIVE (powered on by this
 *           client)
 *   word 1  the number of reported changes since the driver was bound
 *   word 2  bError of the last command that the reader failed
 */
#define UCCID_OP_STATUS		((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)
#define UCCID_STATUS_SIZE	12
#define UCCID_ABSENT		0
#define UCCID_PRESENT		1
#define UCCID_ACTIVE		2

/* POWER_ON: resets the card and returns its answer to reset (ATR). */
#define UCCID_OP_POWER_ON	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_READ)
#define UCCID_MAX_ATR		33

/* POWER_OFF: no data_buf. The driver also does this when a client unbinds. */
#define UCCID_OP_POWER_OFF	(UDI_GIO_OP_CUSTOM + 3)

/*
 * PARAMETERS: how the reader talks to the active card. One byte with the
 * protocol, then the reader's structure for it: 5 bytes for T=0, 7 for T=1.
 */
#define UCCID_OP_PARAMETERS	((UDI_GIO_OP_CUSTOM + 4) | UDI_GIO_DIR_READ)
#define UCCID_MAX_PARAMETERS	8

/*
 * EXCHANGE: sends a TPDU (ISO 7816-3) to the active card and returns the
 * card's. data_buf starts with the command. For T=0 this is CLA INS P1 P2, P3
 * and the data to send, and the answer is the received data, SW1 and SW2.
 * GET RESPONSE after 61xx and repeating after 6Cxx are up to the client. The
 * driver never repeats a command.
 */
#define UCCID_OP_EXCHANGE	((UDI_GIO_OP_CUSTOM + 5) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define UCCID_MAX_TPDU		260

typedef struct {
	udi_ubit32_t	request_length;	/* bytes of data_buf to send */
	udi_ubit32_t	timeout_ms;	/* for all of it, including extensions
					 * that the card asks for.
					 * 0: UCCID_DEFAULT_MS */
} uccid_gio_params_t;

#define UCCID_DEFAULT_MS	10000
#define UCCID_MAX_MS		300000	/* longer ones are cut to this */

#endif
