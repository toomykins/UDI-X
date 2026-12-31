/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_opl2, for its clients. Version 0.9,
 * DRAFT. The child has the attribute gio_type = OPL2_GIO_TYPE.
 *
 * The chip has nine voices, 0 to 8, of two operators each. It makes the sound
 * from its registers, so there are no samples to send. A client loads a patch
 * into a voice and then switches notes on and off. OPL2_OP_REGS reaches the
 * rest: vibrato and tremolo depth, and the rhythm instruments in register
 * 0xBD.
 *
 * tr_params is a udi_gio_rw_params_t for all operations:
 *
 *   operation          offset_lo         offset_hi  data_buf
 *   OPL2_OP_NOTE_ON    frequency in mHz  voice      none
 *   OPL2_OP_NOTE_OFF   0                 voice      none
 *   OPL2_OP_PATCH      0                 voice      OPL2_PATCH_SIZE bytes
 *   OPL2_OP_REGS       0                 0          1 to OPL2_REGS_MAX pairs of
 *                                                   register and value
 *   OPL2_OP_RESET      0                 0          none
 *
 * NOTE_ON starts the attack again if the voice is sounding. The chip
 * multiplies the frequency by the MULT field of each operator, 1 for the
 * nominal pitch. The driver takes the nearest of the chip's frequencies: 0.24 %
 * off at OPL2_FREQ_MIN, 0.1 % from 25 Hz up. NOTE_OFF starts the release.
 *
 * A patch has the registers 0x20, 0x40, 0x60, 0x80 and 0xE0, each for the
 * modulator and then the carrier, and 0xC0 at last. This is the order in the
 * common SBI instrument files.
 *
 * REGS takes the registers of the YM3812 except for its timers, which are the
 * driver's, 2 to 4, and the test bits in register 1.
 *
 * RESET silences the chip at once and clears all patches. Waveforms can be
 * selected (register 1, bit 5). It is also the state after a bind. An unbind
 * of the client resets too.
 *
 * Requests are done in their order and answered when the chip has the values,
 * by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_NOT_UNDERSTOOD  no such voice or register, a frequency out of
 *                            range or a data_buf of the wrong size
 *   UDI_STAT_BUSY            8 requests are already waiting
 *   UDI_STAT_HW_PROBLEM      the registers could not be reached
 *   UDI_STAT_TERMINATED      the client was unbound
 * After the first three nothing has changed.
 */
#ifndef OPL2_GIO_H
#define OPL2_GIO_H

#define OPL2_GIO_VERSION	0x090
#define OPL2_GIO_TYPE		"opl2"

#define OPL2_OP_NOTE_ON		(UDI_GIO_OP_CUSTOM + 0)
#define OPL2_OP_NOTE_OFF	(UDI_GIO_OP_CUSTOM + 1)
#define OPL2_OP_PATCH		((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_WRITE)
#define OPL2_OP_REGS		((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_WRITE)
#define OPL2_OP_RESET		(UDI_GIO_OP_CUSTOM + 4)

#define OPL2_VOICES		9
#define OPL2_PATCH_SIZE		11
#define OPL2_REGS_MAX		64
#define OPL2_FREQ_MIN		10000UL
#define OPL2_FREQ_MAX		6208000UL

#endif
