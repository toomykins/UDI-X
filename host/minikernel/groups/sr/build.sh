# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# udi_sr as it is, but its commands go through old_drive.c.
drv sr "$D/udi_sr/sr.c $G/old_drive.c" -std=c90 -pedantic -Wextra "-I$T/meta/blk" "-I$HERE/kernel" -Dudi_init_info=sr_init_info -Dudi_scsi_io_req=sr_test_io_req
module "$D/udi_sr/udiprops.txt:sr_init_info"
gio_client cdrom_tray
# The shared block client has one request and one thread of control. This one
# keeps many reads in flight and returns the driver's own status.
guest cdblk.c -std=c90 "-I$T/meta/blk" -Dudi_init_info=cdblk_init_info
module cdblk.txt:cdblk_init_info
guest test.c "-I$T/meta/blk" "-I$D/udi_sr"
