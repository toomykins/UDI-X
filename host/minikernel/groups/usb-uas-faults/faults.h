/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* Faults between udi_uas and udi_usbd. A command with one of these in its
 * control byte, which QEMU's disks ignore, sets it off. Each happens once. */
#ifndef UAS_FAULTS_H
#define UAS_FAULTS_H

enum {
	F_NONE,
	F_TMF_REFUSED,		/* the next task management function is one that
				 * the device does not have */
	F_TMF_REFUSED_TWICE,	/* and the one after it. Then F_PLUG follows,
				 * because no command gets here any more */
	F_TMF_SILENT,		/* the next RESPONSE IU is unreadable */
	F_SENSE_TAG,		/* the next SENSE IU has an unknown tag, */
	F_SENSE_LENGTH,		/* claims 65535 bytes of sense data, */
	F_SENSE_RESPONSE,	/* or is a RESPONSE: overlapped tag */
	F_STATUS_TIMEOUT,	/* the next status transfer runs out of time */
	F_COMMAND_ERROR,	/* the bus driver does not take this command, */
	F_COMMAND_STALL,	/* or the device does not know the IU */
	F_DATA_ERROR,		/* the bus driver does not take the data transfer */
	F_PLUG			/* The next device has two pipes on one endpoint.
				 * The one after it reports 536870910 units. */
};

#endif
