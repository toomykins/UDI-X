# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The ordinary udi_umass refuses writes. This one is for the disposable images.
drv umass_rw "$D/udi_umass/umass.c" -std=c90 -pedantic -DUMASS_ALLOW_WRITES -I$T/meta/usbdi -Dudi_init_info=umass_rw_init_info
# before the adapter driver, which hands out its units as soon as it is loaded
module pd.txt:bot_pd_init_info
module "$D/udi_umass/udiprops.txt:umass_rw_init_info"
guest ../usb-uas/pd.c -std=c90 -Dudi_init_info=bot_pd_init_info
guest test.c "-I$HERE/groups/usb-uas" "-I$T/mapper/common/disk" -DSCSIMAP_ARM -DSCSIMAP_PASSTHRU
