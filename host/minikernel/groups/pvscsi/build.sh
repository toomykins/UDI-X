# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv pvscsi "$D/udi_pvscsi/pvscsi.c" -std=c90 -pedantic -Wextra -Dudi_init_info=pvscsi_init_info
# before the adapter driver, which hands out its targets as soon as it is loaded
module pd.txt:pvscsi_pd_init_info
module "$D/udi_pvscsi/udiprops.txt:pvscsi_init_info"
guest pd.c -std=c90 -Dudi_init_info=pvscsi_pd_init_info
guest test.c "-I$T/mapper/common/disk" -DSCSIMAP_ARM -DSCSIMAP_PASSTHRU
