# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# udi_uas as it is, but its transfers and its look at the answers go through
# faults.c.
drv uas_faults "$D/udi_uas/uas.c $G/faults.c" -std=c90 -pedantic -Wextra -I$T/meta/usbdi "-I$G" -Dudi_init_info=uas_faults_init_info -Dudi_usbdi_xfer_req=uas_fault_xfer_req -Dudi_buf_read=uas_fault_buf_read
# before the adapter driver, which hands out its units as soon as it is loaded
module pd.txt:uas_faults_pd_init_info
module "$D/udi_uas/udiprops.txt:uas_faults_init_info"
guest ../usb-uas/pd.c -std=c90 -Dudi_init_info=uas_faults_pd_init_info
guest test.c "-I$HERE/groups/usb-uas" "-I$T/mapper/common/disk" -DSCSIMAP_ARM -DSCSIMAP_PASSTHRU
