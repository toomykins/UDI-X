/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The system registers of Arm's development boards as a udi_gio provider.
 * Version 0.9, DRAFT.
 *
 * The driver has one child, with the attribute gio_type "arm_sysreg". A board
 * can have several such blocks, each with other features. All words in data_buf
 * are little-endian and have 32 bits. tr_params is udi_gio_rw_params_t, as for
 * UDI_GIO_OP_READ, and what the table leaves out is 0.
 *
 *   operation                offset_lo      offset_hi   data_buf
 *   SYSREG_GIO_OP_INFO                                  returns 5 words
 *   SYSREG_GIO_OP_STATE                                 returns 3 words
 *   SYSREG_GIO_OP_SET_LEDS   mask           on or off
 *   SYSREG_GIO_OP_FLAGS      bank                       returns 1 word
 *   SYSREG_GIO_OP_SET_FLAGS  bank                       2 words: mask, new bits
 *   SYSREG_GIO_OP_COUNTER                               returns 2 words
 *   SYSREG_GIO_OP_VALUE      SYSREG_GIO_ID              returns 1 word
 *   SYSREG_GIO_OP_SET_VALUE  SYSREG_GIO_ID  new value
 *   SYSREG_GIO_OP_RESET
 *   SYSREG_GIO_OP_OFF
 *
 * INFO    features (SYSREG_GIO_HAS_...), the ID register of the board, the one
 *         of the processor, the number of LEDs, the number of switches. On MPS2
 *         and MPS3 the second ID is AID, the FPGA image's
 * STATE   the LEDs, a bit for each, the switches, and SYSREG_GIO_CARD_... and
 *         SYSREG_GIO_BUTTON(...), pressed
 * FLAGS   32 bits for software. Those of bank 1 survive a reset. The boards'
 *         boot code reads the address for further processors from bank 0.
 * COUNTER a counter that never stops, and its frequency in Hz, 0 if below 1
 * VALUE   one of the quantities below. What a number stands for is in the
 *         manual of the board. A clock has the nearest frequency that the
 *         hardware can make: read it back. Other hardware may depend on it, the
 *         processor too.
 *
 * RESET and OFF stop the machine at once, so there is no answer that means
 * success: write back caches and stop DMA before. If the machine still runs
 * after a second, the answer is UDI_STAT_NOT_RESPONDING.
 *
 * The event SYSREG_GIO_EVENT_CARD says that a memory card was put in.
 *
 * Requests run one at a time. The failures are
 *   UDI_STAT_NOT_UNDERSTOOD  a wrong parameter or size, or a value that the
 *                            board does not have
 *   UDI_STAT_NOT_SUPPORTED   an operation that this block does not have, or a
 *                            quantity that is only to be read
 *   UDI_STAT_BUSY            too many requests are waiting, or other software
 *                            uses the board's configuration controller
 *   UDI_STAT_TIMEOUT         the configuration controller does not answer
 *   UDI_STAT_HW_PROBLEM      a register does not do as it is told
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 */
#ifndef SYSREG_GIO_H
#define SYSREG_GIO_H

#define SYSREG_GIO_VERSION	0x090

#define SYSREG_GIO_TYPE		"arm_sysreg"	/* the gio_type attribute */

#define SYSREG_GIO_OP_INFO	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ)
#define SYSREG_GIO_OP_STATE	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ)
#define SYSREG_GIO_OP_SET_LEDS	(UDI_GIO_OP_CUSTOM + 2)
#define SYSREG_GIO_OP_FLAGS	((UDI_GIO_OP_CUSTOM + 3) | UDI_GIO_DIR_READ)
#define SYSREG_GIO_OP_SET_FLAGS	((UDI_GIO_OP_CUSTOM + 4) | UDI_GIO_DIR_WRITE)
#define SYSREG_GIO_OP_COUNTER	((UDI_GIO_OP_CUSTOM + 5) | UDI_GIO_DIR_READ)
#define SYSREG_GIO_OP_VALUE	((UDI_GIO_OP_CUSTOM + 6) | UDI_GIO_DIR_READ)
#define SYSREG_GIO_OP_SET_VALUE	(UDI_GIO_OP_CUSTOM + 7)
#define SYSREG_GIO_OP_RESET	(UDI_GIO_OP_CUSTOM + 8)
#define SYSREG_GIO_OP_OFF	(UDI_GIO_OP_CUSTOM + 9)

#define SYSREG_GIO_INFO_SIZE	20

/* Features: which operations there are, and which fields of STATE */
#define SYSREG_GIO_HAS_LEDS	0x01
#define SYSREG_GIO_HAS_SWITCHES	0x02
#define SYSREG_GIO_HAS_FLAGS	0x04
#define SYSREG_GIO_HAS_COUNTER	0x08
#define SYSREG_GIO_HAS_VALUES	0x10
#define SYSREG_GIO_HAS_RESET	0x20
#define SYSREG_GIO_HAS_OFF	0x40
#define SYSREG_GIO_HAS_CARD	0x80	/* SYSREG_GIO_CARD_IN is right */
#define SYSREG_GIO_HAS_EVENTS	0x100
#define SYSREG_GIO_HAS_BUTTONS	0x200	/* two */

/* STATE */
#define SYSREG_GIO_CARD_IN	0x1
#define SYSREG_GIO_CARD_LOCKED	0x2	/* its switch forbids writing */
#define SYSREG_GIO_BUTTON(n)	(0x100UL << (n))

#define SYSREG_GIO_EVENT_CARD	0	/* event_code */

/* A quantity, where it is, and its number, 0 to 0xFFF */
#define SYSREG_GIO_ID(what, site, n) \
	((udi_ubit32_t)(what) << 16 | (udi_ubit32_t)(site) << 12 | (udi_ubit32_t)(n))
#define SYSREG_GIO_CLOCK	1	/* Hz */
#define SYSREG_GIO_VOLTAGE	2	/* uV */
#define SYSREG_GIO_CURRENT	3	/* uA */
#define SYSREG_GIO_TEMPERATURE	4	/* millionths of a degree Celsius */
#define SYSREG_GIO_VIDEO_SITE	7	/* whose picture is on the connector */
#define SYSREG_GIO_VIDEO_MODE	11	/* 0 to 4: VGA, SVGA, XGA, SXGA, UXGA */
#define SYSREG_GIO_POWER	12	/* uW */
/* Sites. Only Versatile Express has more than 0. */
#define SYSREG_GIO_BOARD	0
#define SYSREG_GIO_DAUGHTER1	1
#define SYSREG_GIO_DAUGHTER2	2

/* Clocks of an Integrator core module */
#define SYSREG_GIO_CM_AUX	0	/* the only one that can be set */
#define SYSREG_GIO_CM_CORE	1
#define SYSREG_GIO_CM_MEMORY	2

#endif
