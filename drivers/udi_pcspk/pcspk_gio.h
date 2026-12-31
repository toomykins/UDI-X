/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/*
 * The GIO operation of drivers/udi_pcspk, for its clients. Version 0.9,
 * DRAFT. The child has the attribute gio_type = PCSPK_GIO_TYPE.
 *
 * PCSPK_OP_TONE sounds a square wave. tr_params is a udi_gio_rw_params_t:
 *   offset_lo	the frequency in millihertz, or 0 for silence
 *   offset_hi	how long in milliseconds, or 0: until the next request
 * There is no data_buf, and bind_ack reports size 0. The timer divides
 * 1193181.8 Hz by a whole number, and the driver takes the nearest one. That
 * is 0.02 % off at 440 Hz at most, and 0.9 % at the upper limit.
 *
 * There is one tone at a time, and a new request takes over at once. With a
 * time the answer comes when it is over and the speaker is silent again, so a
 * client plays a melody by sending the next note then. Without one it comes
 * when the tone has started.
 *
 * A request is answered by udi_gio_xfer_ack or by udi_gio_xfer_nak with
 *   UDI_STAT_NOT_SUPPORTED   another operation
 *   UDI_STAT_NOT_UNDERSTOOD  a frequency out of range, or a data_buf
 *   UDI_STAT_ABORTED         a new request came before the time was over, or
 *                            before the tone had started
 *   UDI_STAT_HW_PROBLEM      the timer or the speaker port does not respond
 *   UDI_STAT_TERMINATED      the client was unbound
 * After the first two nothing has changed. An unbind silences the speaker.
 */
#ifndef PCSPK_GIO_H
#define PCSPK_GIO_H

#define PCSPK_GIO_VERSION	0x090
#define PCSPK_GIO_TYPE		"pcspk"

#define PCSPK_OP_TONE		(UDI_GIO_OP_CUSTOM + 0)

#define PCSPK_FREQ_MIN		18207UL		/* the longest count */
#define PCSPK_FREQ_MAX		20000000UL

#endif
