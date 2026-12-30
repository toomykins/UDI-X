# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The storage driver refuses writes by default. This build permits them, as
# all disks here are scratch images, so that bulk OUT carries real data.
drv umass_rw "$D/udi_umass/umass.c" -std=c90 -pedantic -DUMASS_ALLOW_WRITES -I$T/meta/usbdi \
  -Dudi_init_info=umass_rw_init_info
module "$D/udi_umass/udiprops.txt:umass_rw_init_info"
guest "test.c usb.c" "-I$T/mapper/common/disk" -DSCSIMAP_PASSTHRU
