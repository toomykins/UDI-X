# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv uas "$D/udi_uas/uas.c" -std=c90 -pedantic -Wextra -I$T/meta/usbdi -Dudi_init_info=uas_init_info
# before the adapter driver, which hands out its units as soon as it is loaded
module pd.txt:uas_pd_init_info
module "$D/udi_uas/udiprops.txt:uas_init_info"
guest pd.c -std=c90 -Dudi_init_info=uas_pd_init_info
guest test.c "-I$T/mapper/common/disk" -DSCSIMAP_ARM -DSCSIMAP_PASSTHRU
