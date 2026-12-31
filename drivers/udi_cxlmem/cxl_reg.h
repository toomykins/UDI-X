/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Registers and mailbox commands of CXL devices. The numbers in comments are
 * sections of the CXL 3.1 specification. */
#ifndef CXL_REG_H
#define CXL_REG_H

/* PCI class codes, above the revision */
#define CLASS_CODE		0x08
#define CLASS_MEMORY		0x050210UL	/* 8.1.12.1 */
#define CLASS_SWITCH		0x0C0B00UL	/* 7.2.9 */

/* PCI Express extended capabilities */
#define EXT_CAPS		0x100
#define  EXT_ID(h)		((h) & 0xFFFF)
#define  EXT_NEXT(h)		((h) >> 20 & 0xFFC)
#define EXT_ID_SERIAL		0x0003	/* +4: low, +8: high half */
#define EXT_ID_DVSEC		0x0023	/* +4: vendor, +8: ID */
#define  DVSEC_VENDOR(h)	((h) & 0xFFFF)
#define  DVSEC_LENGTH(h)	((h) >> 20)
#define DVSEC_CXL		0x1E98

/* 8.1.3: DVSEC 0, for devices */
#define DVSEC_DEVICE		0
#define DEVICE_CTRL		0x0C	/* 16 bits, status above it */
#define  CTRL_MEM_ENABLE	0x0004
#define DEVICE_LOCK		0x14	/* 16 bits */
#define  LOCK_CONFIG		0x0001

/* 8.1.9: DVSEC 8, where the register blocks are */
#define DVSEC_LOCATOR		8
#define LOCATOR_FIRST		0x0C	/* two words for each block */
#define  LOCATOR_BAR(lo)	((lo) & 7)
#define  LOCATOR_ID(lo)		((lo) >> 8 & 0xFF)
#define  LOCATOR_OFFSET(lo)	((lo) & 0xFFFF0000UL)
#define BLOCK_COMPONENT		1
#define BLOCK_DEVICE		3

/* 8.2.4: the CXL.cache and CXL.mem registers, in the component block */
#define COMPONENT_CACHEMEM	0x1000
#define COMPONENT_SIZE		0x1000
#define  CAP_ID(h)		((h) & 0xFFFF)
#define  CAP_POINTER(h)		((h) >> 20)
#define  CAP_ENTRIES(h)		((h) >> 24)	/* in the first word */
#define CAP_ID_CXL		1
#define CAP_ID_RAS		2
#define CAP_ID_HDM		5

/* 8.2.4.17: RAS */
#define RAS_UNCORRECTABLE	0x00
#define RAS_MASK		0x04	/* uncorrectable errors not to report */
#define  RAS_MASK_ALL		0x1CFFFUL
#define RAS_CORRECTABLE		0x0C
#define RAS_CORRECTABLE_MASK	0x10
#define  RAS_CORRECTABLE_ALL	0x7F
#define RAS_CONTROL		0x14
#define  RAS_FIRST(c)		((c) & 0x3F)
#define RAS_HEADER		0x18	/* 64 bytes */
#define RAS_SIZE		0x58

/* 8.2.4.20: HDM decoders */
#define HDM_CAPABILITY		0x00
#define  HDM_COUNT(c)		((c) & 0xF)	/* 0: one, n: 2n */
#define  HDM_INTERLEAVE_LOW	0x100	/* by address bits 8 to 11 */
#define  HDM_INTERLEAVE_HIGH	0x200	/* by address bits 12 to 14 */
#define HDM_CONTROL		0x04
#define  HDM_ENABLE		0x2
#define HDM_DECODER(n)		(0x10 + 0x20 * (n))
#define HDM_BASE		0x00	/* these four are 32 bits each */
#define HDM_SIZE		0x08
#define HDM_CTRL		0x10
#define  HDM_COMMIT		0x0200
#define  HDM_COMMITTED		0x0400
#define  HDM_ERROR		0x0800
#define  HDM_HOST_ONLY		0x1000	/* coherency is the host's alone */
#define HDM_SKIP		0x14

/* 8.2.8: device registers */
#define DEVICE_CAPS_SIZE	0x100
#define DEVICE_CAPS(h1)		((h1) & 0xFFFF)	/* of the second word */
#define DEVICE_CAP(n)		(0x10 * (n))	/* from 1: ID, offset, length */
#define DEVICE_ID_STATUS	0x0001
#define DEVICE_ID_MAILBOX	0x0002
#define DEVICE_ID_MEMORY	0x4000

/* 8.2.8.5.1: memory device status */
#define MEMORY_FATAL		0x01
#define MEMORY_HALTED		0x02
#define MEMORY_MAILBOX_READY	0x10

/* 8.2.8.4: mailbox */
#define MBOX_CAP		0x00
#define  MBOX_PAYLOAD_SHIFT(c)	((c) & 0x1F)
#define MBOX_CTRL		0x04
#define  MBOX_DOORBELL		0x1
#define MBOX_COMMAND		0x08	/* 64 bits, written at once */
#define MBOX_STATUS		0x10	/* 64 bits */
#define MBOX_BACKGROUND		0x18	/* 64 bits */
#define  BACKGROUND_PERCENT(lo)	((lo) >> 16 & 0x7F)
#define MBOX_PAYLOAD		0x20

/* 8.2.9: commands */
#define CMD_IDENTIFY		0x0001
#define  IDENTIFY_SERIAL	8
#define  IDENTIFY_SIZE		18
#define CMD_GET_EVENTS		0x0100
#define CMD_CLEAR_EVENTS	0x0101
#define CMD_GET_TIME		0x0300
#define CMD_SET_TIME		0x0301
#define CMD_IDENTIFY_MEMORY	0x4000
#define  MEMORY_FIRMWARE	0x00
#define  MEMORY_TOTAL		0x10	/* these three in units of 256 MiB */
#define  MEMORY_VOLATILE	0x18
#define  MEMORY_PERSISTENT	0x20
#define  MEMORY_LSA		0x38
#define  MEMORY_SIZE		0x43	/* CXL 2.0. Later ones have more */
#define CMD_PARTITIONS		0x4100
#define  PARTITION_VOLATILE	0	/* 256 MiB */
#define  PARTITION_PERSISTENT	8
#define  PARTITION_SIZE		0x20
#define CMD_GET_LSA		0x4102
#define CMD_SET_LSA		0x4103
#define CMD_POISON_LIST		0x4300
#define CMD_POISON_INJECT	0x4301
#define CMD_POISON_CLEAR	0x4302
#define CMD_SANITIZE		0x4400
#define CMD_SWITCH		0x5100
#define CMD_PORTS		0x5101

/* table 8-34: return codes */
#define RET_SUCCESS		0x00
#define RET_BACKGROUND		0x01
#define RET_INVALID_INPUT	0x02
#define RET_UNSUPPORTED		0x03
#define RET_RETRY		0x05
#define RET_BUSY		0x06
#define RET_MEDIA_DISABLED	0x07
#define RET_INVALID_HANDLE	0x0E
#define RET_INVALID_ADDRESS	0x0F
#define RET_POISON_LIMIT	0x10
#define RET_WRONG_MAILBOX	0x15
#define RET_INVALID_LENGTH	0x16

#endif
