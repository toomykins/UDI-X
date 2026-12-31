/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * drivers/udi_qxl/qxl_hw.h -- the QXL device interface as far as the driver
 * uses it. PROVENANCE.md names the sources. Every structure is packed and
 * little-endian, so it is described by byte offsets.
 */
#ifndef QXL_HW_H
#define QXL_HW_H

/* PCI configuration */
#define CFG_COMMAND	0x04
#define  CMD_INTX_OFF	0x0400
#define CFG_STATUS	0x06
#define  STS_INTX	0x0008
#define CFG_REVISION	0x08		/* low byte */
#define CFG_BAR0	0x10
#define REV_MIN		3		/* the first with asynchronous commands */
#define REV_MONITORS	4		/* the first with monitor configurations */

/* BAR 0 is the RAM, BAR 1 more memory (not used), BAR 2 the ROM and BAR 3 the
 * I/O ports. A write to a port is a command. */
#define ROM_SIZE	8192
#define PAGE		4096UL

#define IO_SIZE		32
#define IO_NOTIFY_CMD		0
#define IO_UPDATE_IRQ		3	/* INTx = pending & mask */
#define IO_NOTIFY_OOM		4	/* give released commands back */
#define IO_RESET		5
#define IO_UPDATE_AREA_ASYNC	16
#define IO_MEMSLOT_ADD_ASYNC	17	/* value: the slot */
#define IO_CREATE_PRIMARY_ASYNC	18
#define IO_DESTROY_PRIMARY_ASYNC 19
#define IO_MONITORS_CONFIG_ASYNC 24

/* the ROM header */
#define ROM_MAGIC		0
#define  ROM_MAGIC_VALUE	0x4F525851UL	/* "QXRO" */
#define ROM_MODES_OFFSET	24
#define ROM_NUM_PAGES		28
#define ROM_PAGES_OFFSET	32
#define ROM_DRAW_AREA_OFFSET	36
#define ROM_SURFACE0_SIZE	40	/* the largest primary surface */
#define ROM_RAM_HEADER_OFFSET	44
#define ROM_SLOTS_START		64	/* bytes from here */
#define ROM_SLOTS_END		65
#define ROM_SLOT_GEN_BITS	66
#define ROM_SLOT_ID_BITS	67
#define ROM_SLOT_GENERATION	68
#define ROM_MONITORS		132	/* what the remote client asks for */
#define  MON_COUNT		0	/* 16 bits */
#define  MON_TOP		4	/* the first head: a rectangle */
#define  MON_LEFT		8
#define  MON_BOTTOM		12
#define  MON_RIGHT		16
#define  MON_READ		20
#define ROM_HEADER_READ		(ROM_MONITORS + MON_READ)

/* the mode list: a count and entries */
#define MODE_SIZE		32
#define MODE_WIDTH		4
#define MODE_HEIGHT		8
#define MODE_BITS		12
#define MODE_ORIENTATION	28

/* the RAM header */
#define RAM_MAGIC		0
#define  RAM_MAGIC_VALUE	0x41525851UL	/* "QXRA" */
#define RAM_INT_PENDING		4
#define RAM_INT_MASK		8
#define  INT_DISPLAY		0x01	/* a ring moved to where we asked */
#define  INT_IO_CMD		0x04	/* an asynchronous command is done */
#define  INT_ERROR		0x08	/* the device ignores us until a reset */
#define  INT_MONITORS		0x20	/* ROM_MONITORS changed */
#define RAM_CMD_RING		4108
#define RAM_RELEASE_RING	5172
#define RAM_UPDATE_AREA		5256	/* a rectangle and a surface */
#define RAM_MEM_SLOT		5276	/* start and end, 64 bits each */
#define RAM_CREATE_SURFACE	5292
#define RAM_MONITORS_CONFIG	5340	/* 64 bits: where it is */
#define RAM_HEADER_SIZE		5412

/* a ring: these and then the items */
#define RING_NUM_ITEMS		0
#define RING_PROD		4
#define RING_NOTIFY_ON_PROD	8
#define RING_CONS		12
#define RING_ITEMS		20
#define CMD_RING_SIZE		32	/* of 16 bytes: address, type, padding */
#define RELEASE_RING_SIZE	8	/* of 8 bytes: an identifier */
#define CMD_DRAW		1

/* a rectangle */
#define RECT_TOP		0
#define RECT_LEFT		4
#define RECT_BOTTOM		8
#define RECT_RIGHT		12
#define RECT_SIZE		16

/* the argument of IO_CREATE_PRIMARY_ASYNC */
#define SURF_WIDTH		0
#define SURF_HEIGHT		4
#define SURF_STRIDE		8
#define SURF_FORMAT		12
#define  SURF_FMT_XRGB8888	32
#define SURF_MEM		32	/* 64 bits */
#define SURF_SIZE		40

/* the argument of IO_MONITORS_CONFIG_ASYNC, with one head */
#define MC_COUNT		0
#define MC_MAX			2
#define MC_HEAD_WIDTH		12
#define MC_HEAD_HEIGHT		16
#define MC_SIZE			32

/* a drawing command */
#define DR_RELEASE		0	/* 64 bits: ours, later the next one's */
#define DR_SURFACE		8
#define DR_EFFECT		12
#define  EFFECT_OPAQUE		1
#define DR_TYPE			13
#define  DRAW_FILL		1
#define  DRAW_COPY		3
#define DR_BBOX			31
#define DR_SURFACES_DEST	63	/* three, -1 for none */
#define DR_U			123
#define DR_COPY_IMAGE		(DR_U + 0)
#define DR_COPY_AREA		(DR_U + 8)
#define DR_COPY_ROP		(DR_U + 24)
#define DR_FILL_BRUSH		(DR_U + 0)	/* type, colour */
#define  BRUSH_SOLID		1
#define DR_FILL_ROP		(DR_U + 20)
#define  ROP_PUT		8
#define DR_SIZE			192	/* rounded up */

/* an image that is a bitmap in the RAM */
#define IM_ID			0	/* 64 bits */
#define  IMAGE_DONT_CACHE	3
#define IM_WIDTH		10
#define IM_HEIGHT		14
#define IM_FORMAT		18
#define  BITMAP_32BIT		8
#define IM_FLAGS		19
#define  BITMAP_DIRECT		1	/* the pixels are in one piece */
#define  BITMAP_UNSTABLE	2	/* and may change later */
#define  BITMAP_TOP_DOWN	4
#define IM_X			20
#define IM_Y			24
#define IM_STRIDE		28
#define IM_DATA			40	/* 64 bits */
#define IM_SIZE			48

#endif
