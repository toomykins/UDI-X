/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operations of drivers/udi_vioballoon, for its clients. Version 0.9,
 * DRAFT.
 *
 * The child's gio_type attribute is "balloon". The host asks for a balloon of
 * a certain size, the target. The driver allocates pages and gives them to
 * the host (inflate), or takes them back and frees them (deflate). It moves
 * only pages that it allocated itself, and only when its client says so: how
 * much memory the system can spare is the client's business. The balloon
 * outlives the client. It is emptied when the driver is unbound.
 *
 * All numbers are little-endian. A page has BALLOON_PAGE bytes. tr_params has
 * the udi_gio_rw_params_t layout and only READ looks at it.
 *
 * UDI_GIO_OP_READ returns bytes of the state, which is BALLOON_STATE_SIZE
 * long, as bind_ack reports. The target is read from the device each time.
 *
 * BALLOON_OP_INFLATE and BALLOON_OP_DEFLATE take a 32-bit number of pages and
 * replace it by the number that was moved. That can be less, even 0:
 *   - The balloon never grows beyond the target. It shrinks below the target
 *     only with BALLOON_F_BELOW_TARGET, which is for a system short of memory.
 *   - The system had no more memory.
 *
 * BALLOON_OP_STATS hands memory statistics to the host: up to
 * BALLOON_STATS_MAX entries of BALLOON_STAT_SIZE bytes, a 16-bit tag and a
 * 64-bit value. VIRTIO 1.2 section 5.5.6.4 lists the tags. Always send the
 * same set. The host fetches them one by one: the operation is refused with
 * UDI_STAT_BUSY unless BALLOON_F_STATS_WANTED is set. It is set after the
 * bind, and again each time the host asks for new values.
 *
 * udi_gio_event_ind has a mask of BALLOON_EV_* in event_code. Several changes
 * may arrive as one event. Changes before the bind are not reported.
 *
 * Requests are executed in order. One is answered by udi_gio_xfer_ack or by
 * udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   an operation not listed here, or statistics for
 *                            a device without them
 *   UDI_STAT_NOT_UNDERSTOOD  a wrong length, or outside the state
 *   UDI_STAT_BUSY            BALLOON_QUEUE requests are already waiting, or
 *                            see BALLOON_OP_STATS
 *   UDI_STAT_TIMEOUT         no answer from the device for BALLOON_TIMEOUT
 *                            seconds. Some of the pages may have been moved
 *   UDI_STAT_HW_PROBLEM      the device has failed, or still owes the answer
 *                            to a request that timed out
 *   UDI_STAT_NOT_RESPONDING  the device is gone
 *   UDI_STAT_TERMINATED      the client or the driver was unbound
 */
#ifndef BALLOON_GIO_H
#define BALLOON_GIO_H

#define BALLOON_GIO_VERSION	0x090

#define BALLOON_PAGE		4096
#define BALLOON_QUEUE		8
#define BALLOON_TIMEOUT		2

/* the state: three 32-bit words at these offsets */
#define BALLOON_STATE_TARGET	0	/* pages that the host wants */
#define BALLOON_STATE_ACTUAL	4	/* pages in the balloon */
#define BALLOON_STATE_FLAGS	8
#define  BALLOON_F_STATS	0x1	/* the device takes statistics */
#define  BALLOON_F_STATS_WANTED	0x2	/* it waits for some */
#define  BALLOON_F_BELOW_TARGET	0x4	/* deflating below the target is allowed */
#define BALLOON_STATE_SIZE	12

#define BALLOON_STAT_SIZE	10
#define BALLOON_STATS_MAX	32

#define BALLOON_OP_INFLATE \
	((UDI_GIO_OP_CUSTOM + 0) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define BALLOON_OP_DEFLATE \
	((UDI_GIO_OP_CUSTOM + 1) | UDI_GIO_DIR_READ | UDI_GIO_DIR_WRITE)
#define BALLOON_OP_STATS	((UDI_GIO_OP_CUSTOM + 2) | UDI_GIO_DIR_WRITE)

#define BALLOON_EV_TARGET	0x1	/* the target has changed */
#define BALLOON_EV_STATS	0x2	/* the host asks for statistics */

#endif
