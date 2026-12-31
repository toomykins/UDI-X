# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv ufs "$D/udi_ufs/ufs.c" -std=c90 -pedantic -Wextra -Dudi_init_info=ufs_init_info
# before the controller's driver, which hands out its units as soon as it is loaded
module pd.txt:ufs_pd_init_info
module "$D/udi_ufs/udiprops.txt:ufs_init_info"
guest pd.c -std=c90 -Dudi_init_info=ufs_pd_init_info
guest test.c "-I$T/mapper/common/disk" -DSCSIMAP_ARM -DSCSIMAP_PASSTHRU
