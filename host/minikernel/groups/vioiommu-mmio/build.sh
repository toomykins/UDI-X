# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The guest code is that of the group vioiommu.
drv vioiommu "$VIO/virtio.c $D/udi_vioiommu/vioiommu.c" -std=c90 -pedantic -Wextra -I$VIO \
  -Dudi_init_info=vioiommu_init_info
module "$D/udi_vioiommu/udiprops.txt:vioiommu_init_info"
gio_client iommu
guest "$HERE/groups/vioiommu/test.c" "-I$D/udi_vioiommu" -DIOMMU_MMIO
