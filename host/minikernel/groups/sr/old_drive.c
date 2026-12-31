/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026 the UDI-X port authors. */

/* build.sh compiles udi_sr so that it calls sr_test_io_req() instead of
 * udi_scsi_io_req(). In the boot usb-old the drive or its adapter knows no MMC
 * command that udi_sr can do without: QEMU's drive has them all, and udi_umass
 * passes them. The other boots get every command as udi_sr sent it. */
#define UDI_VERSION		0x101
#define UDI_SCSI_VERSION	0x101
#include <udi.h>
#include <udi_scsi.h>
#include "group.h"

#undef udi_scsi_io_req
udi_scsi_io_req_op_t udi_scsi_io_req;
void sr_test_io_req(udi_scsi_io_cb_t *cb);

#define NO_SUCH_OPCODE	0xC0	/* for a vendor; udi_umass refuses it */

void
sr_test_io_req(udi_scsi_io_cb_t *cb)
{
	if (udi_strcmp(mk_variant(), "usb-old") == 0)
		switch (cb->cdb_ptr[0]) {
		case 0x43:	/* READ TOC/PMA/ATIP */
		case 0x46:	/* GET CONFIGURATION */
		case 0x4A:	/* GET EVENT STATUS NOTIFICATION */
			cb->cdb_ptr[0] = NO_SUCH_OPCODE;
			break;
		}
	udi_scsi_io_req(cb);
}
