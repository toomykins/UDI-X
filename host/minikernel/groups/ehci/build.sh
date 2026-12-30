# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Shares the storage build that permits writes, and the USB checks, with uhci.
drv umass_rw "$D/udi_umass/umass.c" -std=c90 -pedantic -DUMASS_ALLOW_WRITES -I$T/meta/usbdi \
  -Dudi_init_info=umass_rw_init_info
module "$D/udi_umass/udiprops.txt:umass_rw_init_info"
guest "test.c $HERE/groups/uhci/usb.c" "-I$HERE/groups/uhci" "-I$T/mapper/common/disk" \
  -DSCSIMAP_PASSTHRU
